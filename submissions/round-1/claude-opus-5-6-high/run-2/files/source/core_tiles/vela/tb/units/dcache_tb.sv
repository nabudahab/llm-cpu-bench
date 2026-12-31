`timescale 1ns/1ps
`include "soc_config_pkg.vh"

// dcache with its dcache_ram on a 100 MHz clock. The bench plays the core: a load or
// store enters X1 in most cycles, stores announce themselves in X2, X3 and X4, and X4
// writes only for a store that hit. Fills begin with X1 to X4 empty. Invalidations of
// random lines come at any time and stand for writes by other harts. Nine lines at three
// indices and three tags carry the traffic, so lines displace each other. The model holds
// RAM, the line that owns each index and its cached copy.
// Checks: x2_hit exactly; x2_word and x2_beat of every hit, with stores one to three
// stages ahead forwarded; replay_data in place of cache data; a read in the cycle of an
// invalidation sees the line; fill_busy; a fill that meets invalidations installs in the
// next free cycle, or never if its line is invalidated, its data goes away or RETRIES
// cycles pass; and an empty cache after reset.
// Run: make sim source/core_tiles/vela/core.toml BENCH=dcache_tb
module dcache_tb;
    localparam int LINES = soc_config_pkg::RAM_BYTES / 32;
    localparam int INDICES = 1024;
    localparam int RETRIES = 8; // further cycles in which a blocked fill can still install
    localparam logic [31:5] FIRST_LINE = 27'h4000000; // 32'h80000000 / 32

    typedef struct {
        bit valid;
        bit is_store;
        logic [31:0] address;
        logic [63:0] data;
        logic [7:0] mask;
        bit replay;
        logic [63:0] replay_data;
        bit hit;              // predicted in X1
        logic [63:0] beat;    // predicted read data of a hit
    } access_t;

    logic clk = 1'b0;
    logic rst = 1'b1;
    logic busy;
    logic [31:0] x1_address = '0;
    logic x2_hit;
    logic [31:0] x2_word;
    logic [63:0] x2_beat;
    logic x2_replay = 1'b0;
    logic [63:0] replay_data = '0;
    logic x2_store = 1'b0;
    logic x3_store = 1'b0;
    logic [31:3] x3_address = '0;
    logic [63:0] x3_store_data = '0;
    logic [7:0] x3_store_mask = '0;
    logic x4_store = 1'b0;
    logic [31:3] x4_address = '0;
    logic [63:0] x4_store_data = '0;
    logic [7:0] x4_store_mask = '0;
    logic fill = 1'b0;
    logic [31:5] fill_line = '0;
    logic [255:0] fill_data = '0;
    logic fill_data_changes = 1'b0;
    logic fill_busy;
    logic invalidate = 1'b0;
    logic [31:5] invalidate_line = '0;

    access_t x1;
    access_t x2;
    access_t x3;
    access_t x4;
    logic [255:0] memory [LINES];
    logic [255:0] copy [INDICES];
    int owner [INDICES];  // line number, or -1
    int waiting = -1;     // line number of a fill that is not installed yet, or -1
    int waited;           // cycles since that fill was presented

    int hits = 0;
    int misses = 0;
    int replays = 0;
    int forwards [4];     // hits by the distance of the youngest store to the same beat
    int late_installs = 0;
    int dropped_fills = 0;

    dcache DUT (
        .clk(clk), .rst(rst), .busy(busy), .x1_address(x1_address), .x2_hit(x2_hit), .x2_word(x2_word),
        .x2_beat(x2_beat), .x2_replay(x2_replay), .replay_data(replay_data), .x2_store(x2_store),
        .x3_store(x3_store), .x3_address(x3_address), .x3_store_data(x3_store_data),
        .x3_store_mask(x3_store_mask), .x4_store(x4_store), .x4_address(x4_address),
        .x4_store_data(x4_store_data), .x4_store_mask(x4_store_mask), .fill(fill), .fill_line(fill_line),
        .fill_data(fill_data), .fill_data_changes(fill_data_changes), .fill_busy(fill_busy),
        .invalidate(invalidate), .invalidate_line(invalidate_line)
    );
    always #5 clk = !clk;

    function automatic logic [255:0] random_line();
        return {$urandom, $urandom, $urandom, $urandom, $urandom, $urandom, $urandom, $urandom};
    endfunction

    // Tags 0, 1 and the last one with indices 0, 1 and the last one.
    function automatic int pick_line();
        int tag;
        int index;
        tag = $urandom_range(2);
        index = $urandom_range(2);
        return (tag == 2 ? LINES - INDICES : tag * INDICES) + (index == 2 ? INDICES - 1 : index);
    endfunction

    function automatic access_t pick_access(input bit valid);
        access_t access;
        int line;
        line = pick_line();
        // Three accesses in four go to a cached line, if the index has one.
        if ($urandom_range(3) != 0 && owner[line % INDICES] >= 0) begin
            line = owner[line % INDICES];
        end
        access.valid = valid;
        access.is_store = valid && $urandom_range(1) != 0;
        access.address = {FIRST_LINE + 27'(line), 5'($urandom)};
        access.data = {$urandom, $urandom};
        case ($urandom_range(3))
            0: begin
                access.mask = 8'h01 << access.address[2:0];
            end

            1: begin
                access.mask = 8'h0f << {access.address[2], 2'b00};
            end

            2: begin
                access.mask = 8'hff;
            end

            default: begin
                access.mask = 8'($urandom);
            end
        endcase
        access.replay = valid && !access.is_store && $urandom_range(15) == 0;
        access.replay_data = {$urandom, $urandom};
        access.hit = 1'b0;
        access.beat = '0;
        return access;
    endfunction

    function automatic logic [255:0] merge(input logic [255:0] line, input access_t store);
        logic [255:0] value;
        value = line;
        for (int lane = 0; lane < 8; lane++) begin
            if (store.mask[lane]) begin
                value[64*store.address[4:3] + 8*lane +: 8] = store.data[8*lane +: 8];
            end
        end
        return value;
    endfunction

    function automatic bit meets(input access_t store, input access_t load);
        return store.valid && store.is_store && store.address[31:3] == load.address[31:3];
    endfunction

    // Checks the access in X2 against the prediction made in X1.
    task automatic check_read();
        logic [63:0] beat;
        logic [31:0] word;
        assert (x2_hit === x2.hit)
            else begin
                $fatal(1, "%0t: address %h hit %b, expected %b", $time, x2.address, x2_hit, x2.hit);
            end
        beat = x2.replay ? x2.replay_data : x2.beat;
        word = x2.address[2] ? beat[63:32] : beat[31:0];
        if (!x2.is_store && (x2.hit || x2.replay)) begin
            assert (x2_beat === beat && x2_word === word)
                else begin
                    $fatal(1, "%0t: address %h replay %b: beat %h word %h, expected %h %h", $time, x2.address,
                        x2.replay, x2_beat, x2_word, beat, word);
                end
        end
        hits += 32'(x2.hit);
        misses += 32'(!x2.hit);
        replays += 32'(x2.replay);
        if (x2.hit && !x2.is_store && !x2.replay) begin
            if (meets(x3, x2)) begin
                forwards[1]++;
            end
            else if (meets(x4, x2)) begin
                forwards[2]++;
            end
        end
    endtask

    // Applies what the coming rising edge does to the model: first the read or store in
    // X1, then the fill, then the invalidation.
    task automatic update_model();
        int line;
        int index;
        bit lost;
        if (x1.valid) begin
            line = int'(x1.address[31:5] - FIRST_LINE);
            index = line % INDICES;
            x1.hit = owner[index] == line;
            x1.beat = copy[index][64*x1.address[4:3] +: 64];
            if (x1.is_store) begin
                memory[line] = merge(memory[line], x1);
                copy[index] = x1.hit ? merge(copy[index], x1) : copy[index];
            end
            else if (x1.hit && !x1.replay && !meets(x2, x1) && !meets(x3, x1) && meets(x4, x1)) begin
                forwards[3]++;
            end
        end
        if (waiting >= 0 && !invalidate) begin
            owner[waiting % INDICES] = waiting;
            copy[waiting % INDICES] = fill_data;
            late_installs += 32'(waited != 0);
            waiting = -1;
        end
        if (invalidate) begin
            line = int'(invalidate_line - FIRST_LINE);
            if (owner[line % INDICES] == line) begin
                owner[line % INDICES] = -1;
            end
            memory[line] = random_line();
            lost = waiting == line || fill_data_changes || waited == RETRIES;
            dropped_fills += 32'(waiting >= 0 && lost);
            waiting = lost ? -1 : waiting;
        end
        waited++;
    endtask

    // One cycle that begins after a rising edge. victim is the line number to invalidate,
    // or -1; filled is the line number to fill, or -1.
    task automatic cycle(input bit operate, input int victim, input int filled, input bit data_changes);
        @(posedge clk);
        #1;
        x4 = x3;
        x3 = x2;
        x2 = x1;
        x1 = pick_access(operate);
        x1_address = x1.address;
        x2_store = x2.is_store;
        x2_replay = x2.replay;
        replay_data = x2.replay_data;
        x3_store = x3.is_store;
        x3_address = x3.address[31:3];
        x3_store_data = x3.data;
        x3_store_mask = x3.mask;
        x4_store = x4.is_store && x4.hit;
        x4_address = x4.address[31:3];
        x4_store_data = x4.data;
        x4_store_mask = x4.mask;
        invalidate = victim >= 0;
        invalidate_line = FIRST_LINE + 27'(victim >= 0 ? victim : pick_line());
        fill = filled >= 0;
        fill_line = FIRST_LINE + 27'(filled >= 0 ? filled : pick_line());
        if (filled >= 0) begin
            fill_data = memory[filled];
            waiting = filled;
            waited = 0;
        end
        else if (waiting < 0) begin
            fill_data = random_line();
        end
        fill_data_changes = data_changes;
        #1;
        assert (fill_busy === (waiting >= 0 && invalidate))
            else begin
                $fatal(1, "%0t: fill_busy %b with line %0d waiting and invalidate %b", $time, fill_busy, waiting,
                    invalidate);
            end
        if (x2.valid) begin
            check_read();
        end
        update_model();
    endtask

    task automatic traffic(input int cycles);
        repeat (cycles) begin
            cycle($urandom_range(7) != 0, $urandom_range(7) == 0 ? pick_line() : -1, -1, 1'($urandom));
        end
    endtask

    // Fills a line whose first blocked cycles meet invalidations. X1 to X4 empty first.
    task automatic refill(input int line, input int blocked, input bit disturb);
        int victim;
        repeat (3) begin
            cycle(1'b0, disturb && $urandom_range(3) == 0 ? pick_line() : -1, -1, 1'b0);
        end
        for (int i = 0; i <= blocked; i++) begin
            do begin
                victim = pick_line();
            end
            while (victim == line && !(disturb && $urandom_range(1) != 0));
            cycle(1'b0, i < blocked ? victim : -1, i == 0 ? line : -1, disturb && $urandom_range(7) == 0);
        end
    endtask

    task automatic reset();
        int cycles;
        repeat (4) begin
            cycle(1'b0, -1, -1, 1'b0);
        end
        rst = 1'b1;
        cycle(1'b0, -1, -1, 1'b0);
        rst = 1'b0;
        for (int index = 0; index < INDICES; index++) begin
            owner[index] = -1;
        end
        cycles = 0;
        do begin
            cycle(1'b0, -1, -1, 1'b0);
            cycles++;
            assert (cycles < 2 * INDICES)
                else begin
                    $fatal(1, "busy %0d cycles after reset", cycles);
                end
        end
        while (busy);
    endtask

    initial begin
        for (int line = 0; line < LINES; line++) begin
            memory[line] = random_line();
        end
        for (int index = 0; index < INDICES; index++) begin
            owner[index] = -1;
            copy[index] = '0;
        end
        x1 = pick_access(1'b0);
        x2 = x1;
        x3 = x1;
        x4 = x1;
        reset();

        repeat (3) begin
            repeat (4000) begin
                refill(pick_line(), $urandom_range(3) != 0 ? 0 : $urandom_range(RETRIES + 2), 1'b1);
                traffic($urandom_range(20));
            end
            // One blocked cycle at every distance from the previous fill.
            for (int distance = 0; distance < 20; distance++) begin
                refill(0, 0, 1'b0);
                repeat (distance) begin
                    cycle(1'b0, -1, -1, 1'b0);
                end
                refill(INDICES + 1, 1, 1'b0);
                assert (owner[1] == INDICES + 1)
                    else begin
                        $fatal(1, "the model lost a fill");
                    end
                traffic(20);
            end
            reset();
        end
        traffic(200);
        assert (hits > 10000 && misses > 10000 && replays > 1000 && forwards[1] > 100 && forwards[2] > 100 &&
            forwards[3] > 100 && late_installs > 100 && dropped_fills > 100)
            else begin
                $fatal(1, "stimulus missed a case: %0d %0d %0d %p %0d %0d", hits, misses, replays, forwards,
                    late_installs, dropped_fills);
            end
        $display("dcache_tb: %0d hits, %0d misses, %0d late installs, %0d dropped fills", hits, misses,
            late_installs, dropped_fills);
        $display("PASS: dcache_tb");
        $finish;
    end
endmodule
