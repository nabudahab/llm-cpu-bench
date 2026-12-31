`timescale 1ns/1ps
`include "coherence_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"

// mirrored_ram with one, two and three tiles on a 10 ns clock. Every tile
// loads each cycle and sends random stores, fills and lock sequences to a few
// words at both ends of RAM; the memory port reads and writes the same words.
// The model keeps the accepted stores in one global order and applies them to
// each copy when that copy reports a write.
// Checks: load and fill data, landing and observation of every store in order
// on every copy, exclusive acceptance under lock, memory port data and
// errors, debug reads, and the simulation helpers.
// Run: make sim configs/tandem.toml BENCH=mirrored_ram_tb
module mirrored_ram_tb;
    logic [2:0] done;
    for (genvar trial = 0; trial < 3; trial++) begin : trials
        mirrored_ram_trial #(.NUM_HARTS(trial + 1), .SEED(trial + 1)) check (.done(done[trial]));
    end
    initial begin
        wait (&done);
        $display("PASS mirrored_ram_tb");
        $finish;
    end
endmodule

// One RAM with NUM_HARTS tiles, CYCLES of random traffic, then a debug scan.
module mirrored_ram_trial import coherence_pkg::*; import memory_bus_pkg::*; #(
    parameter int NUM_HARTS = 1,
    parameter int SEED = 1,
    parameter int CYCLES = 20000
) (
    output logic done
);
    localparam int WORDS = soc_config_pkg::RAM_BYTES / 8;
    localparam int SPOTS = 8; // distinct words that all traffic shares
    typedef struct {
        int source; // NUM_HARTS is the memory port
        int word;
        beat_t data;
        byte_mask_t mask;
    } store_t;

    logic clk = 0;
    logic n_rst = 0;
    always #5 begin
        clk = !clk;
    end
    memory_port_if port ();
    coherent_bus_if mirrors [NUM_HARTS] ();
    logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr = '0;
    logic [31:0] dbg_data;
    mirror_request_t [NUM_HARTS-1:0] tile;
    mirror_response_t [NUM_HARTS-1:0] response;
    for (genvar h = 0; h < NUM_HARTS; h++) begin : connections
        assign mirrors[h].mirror_request = tile[h];
        assign response[h] = mirrors[h].mirror_response;
    end
    mirrored_ram #(.NUM_HARTS(NUM_HARTS)) DUT (
        .clk(clk), .n_rst(n_rst), .ramif(port), .mirrors(mirrors), .dbg_addr(dbg_addr),
        .dbg_write(1'b0), .dbg_data_in('0), .dbg_data_out(dbg_data)
    );

    function automatic int spot_word(input int spot);
        return spot < SPOTS / 2 ? spot : WORDS - SPOTS + spot;
    endfunction

    function automatic int spot_of(input cache_beat_address_t address);
        int word;
        word = int'({3'b000, address}) - int'(memory_map_pkg::RAM_BASE >> 3);
        return word < SPOTS / 2 ? word : word - (WORDS - SPOTS);
    endfunction

    function automatic cache_beat_address_t beat_address(input int word);
        logic [31:0] address;
        address = memory_map_pkg::RAM_BASE + 32'(8 * word);
        return address[31:3];
    endfunction

    function automatic beat_t merge(input beat_t old, input beat_t data, input byte_mask_t mask);
        beat_t result;
        for (int b = 0; b < 8; b++) begin
            result[8*b +: 8] = mask[b] ? data[8*b +: 8] : old[8*b +: 8];
        end
        return result;
    endfunction

    store_t order [$];           // every accepted store
    int applied [NUM_HARTS];     // stores that copy h holds
    beat_t copy [NUM_HARTS][SPOTS];
    beat_t load_expected [NUM_HARTS];
    logic load_known [NUM_HARTS];
    localparam int PAST = 8;     // fills return within this many cycles
    beat_t past [NUM_HARTS][PAST][SPOTS]; // content of each copy in recent cycles
    int fill_spots [NUM_HARTS][PAST];     // accepted fills by request number
    int fill_cycles [NUM_HARTS][PAST];
    int fills_sent [NUM_HARTS];
    int fills_received [NUM_HARTS];
    int now;
    int accepted_at_lock [NUM_HARTS];
    int lock_cycles [NUM_HARTS];
    logic [NUM_HARTS-1:0] store_taken; // the edge that check_edge last saw accepted the request
    logic [NUM_HARTS-1:0] fill_taken;
    logic [NUM_HARTS-1:0] was_locked;
    logic [NUM_HARTS-1:0] lock_before = '0;
    int covered [4]; // stores, fills, lock sequences, memory port transfers

    task automatic fail(input string message, input int hart);
        $fatal(1, "NUM_HARTS=%0d hart %0d at %0t: %s", NUM_HARTS, hart, $time, message);
    endtask

    // Sampled just before each rising edge, when every signal has settled.
    task automatic check_edge();
        store_t entry;
        int grants;
        grants = 0;
        for (int h = 0; h < NUM_HARTS; h++) begin
            store_taken[h] = response[h].store_ready;
            fill_taken[h] = response[h].fill_ready;
            was_locked[h] = response[h].locked;
        end
        for (int h = 0; h < NUM_HARTS; h++) begin
            if (load_known[h] && response[h].load_data !== load_expected[h]) begin
                fail($sformatf("load returned %h, expected %h", response[h].load_data, load_expected[h]), h);
            end
            load_expected[h] = copy[h][spot_of(tile[h].load_address)];
            load_known[h] = 1'b1;
            if (response[h].store_landing || response[h].observed_write) begin
                if (applied[h] >= order.size()) begin
                    fail("a copy writes without an accepted store", h);
                end
                entry = order[applied[h]];
                applied[h]++;
                if (response[h].store_landing != (entry.source == h) || response[h].observed_write != (entry.source != h) ||
                    response[h].observed_address[14:3] != 12'(entry.word) || response[h].observed_mask != entry.mask) begin
                    fail("a copy writes the wrong store", h);
                end
                copy[h][entry.word < SPOTS / 2 ? entry.word : entry.word - (WORDS - SPOTS)] =
                    merge(copy[h][entry.word < SPOTS / 2 ? entry.word : entry.word - (WORDS - SPOTS)], entry.data, entry.mask);
            end
            for (int spot = 0; spot < SPOTS; spot++) begin
                past[h][now%PAST][spot] = copy[h][spot];
            end
            if (response[h].fill_data_valid) begin
                logic found;
                int request;
                found = 1'b0;
                request = fills_received[h] % PAST;
                if (fills_received[h] == fills_sent[h]) begin
                    fail("fill data without a request", h);
                end
                if (now - fill_cycles[h][request] >= PAST) begin
                    fail("fill data returns too late to check", h);
                end
                for (int i = fill_cycles[h][request]; i <= now; i++) begin
                    found |= past[h][i%PAST][fill_spots[h][request]] === response[h].fill_data;
                end
                if (!found) begin
                    fail("fill data matches no content since its request", h);
                end
                fills_received[h]++;
                covered[1]++;
            end
            if (tile[h].fill_valid && response[h].fill_ready) begin
                fill_spots[h][fills_sent[h]%PAST] = spot_of(tile[h].fill_address);
                fill_cycles[h][fills_sent[h]%PAST] = now;
                fills_sent[h]++;
            end
            if (!tile[h].lock) begin
                // locked may stay high in the first cycle without lock.
                if (response[h].locked && !lock_before[h]) begin
                    fail("locked without a request", h);
                end
                accepted_at_lock[h] = -1;
            end
            else if (response[h].locked) begin
                if (accepted_at_lock[h] < 0) begin
                    accepted_at_lock[h] = order.size();
                    covered[2]++;
                    for (int other = 0; other < NUM_HARTS; other++) begin
                        for (int i = applied[other]; i < order.size(); i++) begin
                            if (order[i].source != h) begin
                                fail("locked before an earlier store reached every copy", h);
                            end
                        end
                    end
                end
                for (int i = accepted_at_lock[h]; i < order.size(); i++) begin
                    if (order[i].source != h) begin
                        fail("another requester's store entered a locked sequence", h);
                    end
                end
            end
            else begin
                accepted_at_lock[h] = -1;
            end
        end
        for (int h = 0; h < NUM_HARTS; h++) begin
            if (tile[h].store_valid && response[h].store_ready) begin
                entry.source = h;
                entry.word = spot_word(spot_of(tile[h].store_address));
                entry.data = tile[h].store_data;
                entry.mask = tile[h].store_mask;
                order.push_back(entry);
                grants++;
                covered[0]++;
            end
        end
        // The memory port's accepted store has no signal of its own.
        if (DUT.grant[NUM_HARTS]) begin
            entry.source = NUM_HARTS;
            entry.word = int'(port.address[28:3]);
            entry.data = port.write_data;
            entry.mask = port.byte_enable;
            order.push_back(entry);
            grants++;
        end
        if (grants > 1) begin
            fail("two stores accepted on one edge", 0);
        end
        for (int h = 0; h < NUM_HARTS; h++) begin
            lock_before[h] = tile[h].lock;
        end
        now++;
    endtask

    int unsigned state;
    function automatic int unsigned random();
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return state;
    endfunction

    task automatic drive();
        for (int h = 0; h < NUM_HARTS; h++) begin
            tile[h].load_address = beat_address(spot_word(int'(random() % SPOTS)));
            if (!tile[h].store_valid || store_taken[h]) begin
                tile[h].store_valid = random() % 4 != 0;
                tile[h].store_address = beat_address(spot_word(int'(random() % SPOTS)));
                tile[h].store_data = {random(), random()};
                tile[h].store_mask = 8'(random());
            end
            if (!tile[h].fill_valid || fill_taken[h]) begin
                tile[h].fill_valid = random() % 4 == 0;
                tile[h].fill_address = beat_address(spot_word(int'(random() % SPOTS)));
            end
            if (!tile[h].lock) begin
                tile[h].lock = random() % 32 == 0;
                lock_cycles[h] = 2 + int'(random() % 8);
            end
            else if (was_locked[h]) begin
                lock_cycles[h]--;
                if (lock_cycles[h] == 0) begin
                    tile[h].lock = 1'b0;
                end
            end
        end
    endtask

    logic traffic = 0;
    logic port_done = 0;
    initial begin : tiles
        state = 32'(SEED) * 32'h9e3779b9;
        done = 1'b0;
        now = 0;
        tile = '0;
        store_taken = '0;
        fill_taken = '0;
        was_locked = '0;
        for (int h = 0; h < NUM_HARTS; h++) begin
            applied[h] = 0;
            fills_sent[h] = 0;
            fills_received[h] = 0;
            load_known[h] = 1'b0;
            accepted_at_lock[h] = -1;
        end
        #1;
        for (int s = 0; s < SPOTS; s++) begin
            DUT.poke_word(2 * spot_word(s), 32'(s));
            DUT.poke_word(2 * spot_word(s) + 1, ~32'(s));
            for (int h = 0; h < NUM_HARTS; h++) begin
                copy[h][s] = {~32'(s), 32'(s)};
                tile[h].load_address = beat_address(0);
            end
        end
        repeat (3) begin
            @(negedge clk);
        end
        n_rst = 1;
        traffic = 1;
        for (int cycle = 0; cycle < CYCLES; cycle++) begin
            @(posedge clk);
            #1;
            drive();
            #7;
            check_edge();
        end
        traffic = 0;
        // Let the last requests finish, then compare the debug view and the helper.
        for (int cycle = 0; cycle < 100 || !port_done; cycle++) begin
            @(posedge clk);
            #1;
            for (int h = 0; h < NUM_HARTS; h++) begin
                tile[h].store_valid = tile[h].store_valid && !store_taken[h];
                tile[h].fill_valid = tile[h].fill_valid && !fill_taken[h];
                tile[h].lock = 1'b0;
            end
            #7;
            check_edge();
        end
        for (int s = 0; s < 2 * SPOTS; s++) begin
            logic [31:0] expected;
            expected = 32'(copy[0][s/2] >> (32 * (s % 2)));
            dbg_addr = soc_config_pkg::RAM_DEBUG_ADDR_W'(2 * spot_word(s / 2) + s % 2);
            repeat (8) begin
                @(negedge clk);
            end
            if (dbg_data !== expected || DUT.inspect_word(2 * spot_word(s / 2) + s % 2) !== expected) begin
                fail($sformatf("debug word %0d reads %h, expected %h", s, dbg_data, expected), 0);
            end
        end
        for (int kind = 0; kind < 4; kind++) begin
            if (covered[kind] == 0) begin
                fail($sformatf("traffic kind %0d never occurred", kind), 0);
            end
        end
        done = 1'b1;
    end

    // Memory port: a write must be in copy 0 when it completes.
    initial begin : memory_port
        port.valid = 1'b0;
        port.operation = MEMORY_READ;
        port.address = '0;
        port.write_data = '0;
        port.byte_enable = '0;
        wait (traffic);
        while (traffic) begin
            int spot;
            repeat (int'($urandom_range(20))) begin
                @(posedge clk);
            #1;
            end
            spot = int'($urandom_range(SPOTS - 1));
            port.valid = 1'b1;
            port.address = memory_map_pkg::RAM_BASE + 32'(8 * spot_word(spot));
            port.operation = $urandom_range(1) == 1 ? MEMORY_WRITE : MEMORY_READ;
            port.write_data = {$urandom(), $urandom()};
            port.byte_enable = 8'($urandom());
            if ($urandom_range(15) == 0) begin
                port.address = memory_map_pkg::RAM_BASE + soc_config_pkg::RAM_BYTES;
            end
            do begin
                @(negedge clk);
            end
            while (!port.complete);
            if (port.error != (port.address - memory_map_pkg::RAM_BASE >= soc_config_pkg::RAM_BYTES)) begin
                fail("memory port error does not match its address", NUM_HARTS);
            end
            covered[3]++;
            @(posedge clk);
            #1;
            port.valid = 1'b0;
            @(posedge clk);
            #1;
        end
        port_done = 1'b1;
    end
endmodule
