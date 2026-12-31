`timescale 1ns/1ps
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "cache_fabric_if.vh"
`include "memory_port_if.vh"
`include "line_memory_if.vh"

// Fabrics with 1, 3 and 8 tiles under random traffic, each with a bench RAM on the
// line port and a bench target with random waits on the system bus.
// Every tile runs loads, store bursts, AMOs, LR/SC pairs, bus accesses and an
// independent fetch stream. It keeps copies of lines that follow its replies, stores and
// invalidations, as a cache does.
// Checks: total store order as each tile observes it through replies and copies,
// store credits, unique AMO results, atomic LR/SC increments, SC failure without a
// reservation, AMO arithmetic, bus data, errors and payloads, ROM lines, line_soon
// two cycles before each data completion, a copy dropped by the tile's own AMO, and
// copies that equal RAM at the end.
// +ops=<n> sets the operations per tile (default 1500).
// Run: make sim source/memory_fabrics/broadcast/fabric.toml BENCH=broadcast_fabric_tb
module broadcast_fabric_tb;
    logic [2:0] done;
    broadcast_fabric_trial #(.TILES(1)) one(done[0]);
    broadcast_fabric_trial #(.TILES(3)) three(done[1]);
    broadcast_fabric_trial #(.TILES(8)) eight(done[2]);

    initial begin
        wait (&done);
        $display("PASS: broadcast_fabric_tb");
        $finish;
    end
endmodule

// One fabric with TILES tiles. RAM lines 0 to SHARED - 1 hold words that one tile each
// writes: word w belongs to tile w % TILES. A tile writes its words in rotation, and
// its n-th store writes the value n, so a value also tells how many of the tile's stores
// the reader must see from then on. Line COUNTERS holds the atomic counters and line
// PRIVATE + t the AMO operand of tile t.
// Run: make sim source/memory_fabrics/broadcast/fabric.toml BENCH=broadcast_fabric_tb
module broadcast_fabric_trial #(
    parameter int TILES = 2
) (
    output logic done
);
    import memory_bus_pkg::*;
    import memory_map_pkg::*;

    localparam int SHARED = 6;
    localparam int WORDS = 8 * SHARED;
    localparam int COUNTERS = SHARED;
    localparam int PRIVATE = SHARED + 1;
    localparam int LINES = PRIVATE + TILES;

    logic clk = 1'b0;
    logic n_rst = 1'b0;
    logic [TILES-1:0] finished = '0;
    logic [TILES-1:0] fetch_finished = '0;
    logic [TILES-1:0] settled = '0;
    int pushed [TILES];               // stores handed over by each tile
    int added = 0;                    // successful amoadd operations on counter 0
    int exchanged = 0;                // successful SC increments of counter 1
    bit result_seen [int];            // amoadd results
    logic [255:0] ram [LINES];
    int operations = 1500;

    always #5 clk = !clk;

    cache_fabric_if tile_bus [TILES]();
    memory_port_if bus();
    line_memory_if line_memory();
    broadcast_fabric #(.NUM_TILES(TILES)) DUT (
        .clk(clk), .n_rst(n_rst), .cache_bus(tile_bus), .ramif(bus), .line_memory(line_memory)
    );

    // RAM: old contents on a read that meets a write.
    always @(posedge clk) begin
        if (line_memory.read_enable) begin
            line_memory.read_data <= ram[int'(line_memory.read_line)];
        end
        if (line_memory.write_enable) begin
            for (int lane = 0; lane < 8; lane++) begin
                if (line_memory.write_mask[lane]) begin
                    ram[int'(line_memory.write_address[31:5])][64*line_memory.write_address[4:3] + 8*lane +: 8] <=
                        line_memory.write_data[8*lane +: 8];
                end
            end
        end
    end

    // System bus target: data derives from the address, bit 20 selects an error, and
    // the last write stays visible to its requester.
    int wait_cycles = 0;
    logic [31:0] written_address;
    logic [63:0] written_data;
    logic [7:0] written_mask;
    function automatic logic [63:0] bus_value(input logic [31:0] address);
        return {address ^ 32'h5a5a_1234, ~address};
    endfunction
    always @(posedge clk) begin
        bus.complete <= 1'b0;
        if (bus.valid && !bus.complete) begin
            if (wait_cycles == 0) begin
                bus.complete <= 1'b1;
                bus.error <= bus.address[20];
                bus.read_data <= bus_value(bus.address);
                wait_cycles <= $urandom_range(4);
                if (bus.operation == MEMORY_WRITE) begin
                    written_address <= bus.address;
                    written_data <= bus.write_data;
                    written_mask <= bus.byte_enable;
                end
            end
            else begin
                wait_cycles <= wait_cycles - 1;
            end
        end
        assert (!bus.valid || !bus.address[31])
            else begin
                $fatal(1, "RAM address %h on the system bus", bus.address);
            end
    end

    function automatic logic [31:0] amo_reference(input logic [4:0] operation, input logic [31:0] old, input logic [31:0] operand);
        case (operation)
            5'b00001: begin
                return operand;
            end

            5'b00000: begin
                return old + operand;
            end

            5'b00100: begin
                return old ^ operand;
            end

            5'b01100: begin
                return old & operand;
            end

            5'b01000: begin
                return old | operand;
            end

            5'b10000: begin
                return $signed(old) < $signed(operand) ? old : operand;
            end

            5'b10100: begin
                return $signed(old) < $signed(operand) ? operand : old;
            end

            5'b11000: begin
                return old < operand ? old : operand;
            end

            default: begin
                return old < operand ? operand : old;
            end
        endcase
    endfunction

    for (genvar t = 0; t < TILES; t++) begin : tiles
        localparam int OWN = WORDS / TILES;       // words that every tile writes
        bit copy_valid [LINES];
        logic [255:0] copy [LINES];
        int known [TILES];                        // stores of each tile that this one has seen
        int outstanding = 0;
        logic [255:0] reply;
        logic reply_error;
        logic [1:0] soon = '0;
        logic [31:0] private_value = '0;

        // Reads the shared words of a line at one point in the tile's program order.
        task automatic observe(input int line, input logic [255:0] data);
            int next_known [TILES];
            next_known = known;
            for (int word = 0; word < 8; word++) begin
                int owner;
                int rank;
                int value;
                int needed;
                owner = (8 * line + word) % TILES;
                rank = (8 * line + word) / TILES;
                if (rank < OWN) begin
                    value = int'(data[32*word +: 32]);
                    // The youngest store to this word among those already seen.
                    needed = known[owner] - (known[owner] - 1 - rank + OWN) % OWN;
                    if (known[owner] <= rank) begin
                        needed = 0;
                    end
                    assert (value >= needed && value <= pushed[owner])
                        else begin
                            $fatal(1, "tile %0d: word %0d of line %0d holds store %0d of tile %0d after store %0d was seen; %0d pushed",
                                t, word, line, value, owner, known[owner], pushed[owner]);
                        end
                    if (value > next_known[owner]) begin
                        next_known[owner] = value;
                    end
                end
            end
            known = next_known;
        endtask

        // Completions precede an invalidation that arrives with them.
        always @(posedge clk) begin
            if (n_rst) begin
                soon <= {soon[0], tile_bus[t].line_soon};
                assert (soon[1] == !tile_bus[t].data_wait)
                    else begin
                        $fatal(1, "tile %0d: line_soon %b does not match completion", t, soon[1]);
                    end
                assert (tile_bus[t].line_valid == (!tile_bus[t].data_wait || !tile_bus[t].instruction_wait))
                    else begin
                        $fatal(1, "tile %0d: line_valid without a completion", t);
                    end
                if (!tile_bus[t].data_wait) begin
                    reply = tile_bus[t].line_data;
                    reply_error = tile_bus[t].line_error;
                    if (tile_bus[t].line_kind == REQUEST_LINE) begin
                        copy[int'(tile_bus[t].data_address[30:5])] = reply;
                        copy_valid[int'(tile_bus[t].data_address[30:5])] = 1'b1;
                        if (int'(tile_bus[t].data_address[30:5]) < SHARED) begin
                            observe(int'(tile_bus[t].data_address[30:5]), reply);
                        end
                    end
                end
                if (tile_bus[t].invalidate_valid) begin
                    copy_valid[int'(tile_bus[t].invalidate_line[30:5])] = 1'b0;
                end
                outstanding = outstanding + 32'(tile_bus[t].store_push) - 32'(tile_bus[t].store_credit);
                assert (outstanding >= 0 && outstanding <= 32)
                    else begin
                        $fatal(1, "tile %0d: %0d stores outstanding", t, outstanding);
                    end
            end
        end

        task automatic request(input line_kind_t kind, input logic [31:0] address, input logic [31:0] value = '0,
                               input logic [4:0] operation = '0);
            tile_bus[t].line_kind = kind;
            tile_bus[t].line_function = operation;
            tile_bus[t].data_address = address;
            tile_bus[t].data_write_data = {2{value}};
            tile_bus[t].data_mask = address[2] ? 8'hf0 : 8'h0f;
            tile_bus[t].data_write = kind inside {REQUEST_SC, REQUEST_AMO, REQUEST_BUS_WRITE};
            tile_bus[t].data_read = !(kind inside {REQUEST_SC, REQUEST_AMO, REQUEST_BUS_WRITE});
            do begin
                @(posedge clk);
            end
            while (tile_bus[t].data_wait);
            #1;
            tile_bus[t].data_write = 1'b0;
            tile_bus[t].data_read = 1'b0;
        endtask

        // Hands the tile's next store over. The copy changes at once, as a cache's does.
        task automatic store();
            int word;
            int line;
            logic [31:0] address;
            word = (pushed[t] % OWN) * TILES + t;
            line = word / 8;
            address = RAM_BASE + 32'(4 * word);
            pushed[t]++;
            known[t] = pushed[t];
            tile_bus[t].store_push = 1'b1;
            tile_bus[t].store_address = address[31:3];
            tile_bus[t].store_data = {2{32'(pushed[t])}};
            tile_bus[t].store_mask = address[2] ? 8'hf0 : 8'h0f;
            copy[line][32*(word % 8) +: 32] = 32'(pushed[t]);
            @(posedge clk);
            #1;
            tile_bus[t].store_push = 1'b0;
        endtask

        task automatic atomic_operations();
            int choice;
            logic [31:0] counter;
            logic [4:0] operation;
            logic [31:0] operand;
            choice = $urandom_range(3);
            case (choice)
                0: begin
                    request(REQUEST_AMO, RAM_BASE + 32'(32 * COUNTERS), 32'd1, 5'b00000);
                    assert (result_seen.exists(int'(reply[31:0])) == 0)
                        else begin
                            $fatal(1, "tile %0d: amoadd returned %0d twice", t, reply[31:0]);
                        end
                    result_seen[int'(reply[31:0])] = 1'b1;
                    added++;
                end

                1: begin
                    counter = RAM_BASE + 32'(32 * COUNTERS) + 32'd4;
                    request(REQUEST_LR, counter);
                    operand = reply[63:32] + 32'd1;
                    repeat ($urandom_range(6)) begin
                        @(posedge clk);
                    end
                    #1;
                    if ($urandom_range(3) == 0) begin // a store of the same hart keeps the reservation
                        store();
                    end
                    request(REQUEST_SC, counter, operand, 5'b00011);
                    assert (reply[31:0] <= 32'd1)
                        else begin
                            $fatal(1, "tile %0d: sc returned %h", t, reply[31:0]);
                        end
                    exchanged += 32'(reply[31:0] == '0);
                    if ($urandom_range(3) == 0) begin
                        request(REQUEST_SC, counter, 32'hdead_beef, 5'b00011);
                        assert (reply[31:0] == 32'd1)
                            else begin
                                $fatal(1, "tile %0d: sc succeeded without a reservation", t);
                            end
                    end
                end

                default: begin
                    choice = $urandom_range(8);
                    case (choice)
                        0: begin
                            operation = 5'b00001;
                        end

                        1: begin
                            operation = 5'b00000;
                        end

                        2: begin
                            operation = 5'b00100;
                        end

                        3: begin
                            operation = 5'b01100;
                        end

                        4: begin
                            operation = 5'b01000;
                        end

                        5: begin
                            operation = 5'b10000;
                        end

                        6: begin
                            operation = 5'b10100;
                        end

                        7: begin
                            operation = 5'b11000;
                        end

                        default: begin
                            operation = 5'b11100;
                        end
                    endcase
                    operand = $urandom_range(2) == 0 ? private_value : $urandom;
                    request(REQUEST_LINE, RAM_BASE + 32'(32 * (PRIVATE + t)));
                    request(REQUEST_AMO, RAM_BASE + 32'(32 * (PRIVATE + t)) + 32'd20, operand, operation);
                    assert (!copy_valid[PRIVATE + t])
                        else begin
                            $fatal(1, "tile %0d: its AMO left its own copy valid", t);
                        end
                    assert (reply[31:0] == private_value)
                        else begin
                            $fatal(1, "tile %0d: amo %b returned %h, expected %h", t, operation, reply[31:0], private_value);
                        end
                    private_value = amo_reference(operation, private_value, operand);
                end
            endcase
        endtask

        task automatic bus_operations();
            int choice;
            logic [31:0] address;
            logic [31:0] value;
            address = {8'h40, 3'b0, 1'($urandom), 20'($urandom)} & ~32'd3;
            value = $urandom;
            choice = $urandom_range(2);
            case (choice)
                0: begin
                    request(REQUEST_BUS_READ, address);
                    assert (reply == {4{bus_value(address & ~32'd7)}} && reply_error == address[20])
                        else begin
                            $fatal(1, "tile %0d: bus read of %h gave %h, error %b", t, address, reply[63:0], reply_error);
                        end
                end

                1: begin
                    request(REQUEST_BUS_WRITE, address, value);
                    assert (reply_error == address[20])
                        else begin
                            $fatal(1, "tile %0d: bus write error %b", t, reply_error);
                        end
                    if (TILES == 1) begin
                        assert (written_address == (address & ~32'd7) && written_data == {2{value}} &&
                            written_mask == (address[2] ? 8'hf0 : 8'h0f))
                            else begin
                                $fatal(1, "bus write arrived as %h %h %b", written_address, written_data, written_mask);
                            end
                    end
                end

                default: begin // above RAM
                    request(REQUEST_BUS_READ, 32'hc000_0000 | address);
                    assert (reply_error)
                        else begin
                            $fatal(1, "tile %0d: access above RAM without an error", t);
                        end
                end
            endcase
        endtask

        initial begin
            int line;
            int choice;
            tile_bus[t].data_read = 1'b0;
            tile_bus[t].data_write = 1'b0;
            tile_bus[t].store_push = 1'b0;
            for (int i = 0; i < TILES; i++) begin
                known[i] = 0;
            end
            wait (n_rst);
            @(posedge clk);
            #1;
            for (int operation = 0; operation < operations; operation++) begin
                choice = $urandom_range(9);
                case (choice)
                    0, 1, 2: begin
                        request(REQUEST_LINE, RAM_BASE + 32'(32 * $urandom_range(SHARED - 1)));
                    end

                    3, 4: begin
                        repeat ($urandom_range(12)) begin
                            if (outstanding < 31) begin
                                store();
                            end
                        end
                    end

                    5, 6, 7: begin // a hit in the tile's cache
                        line = $urandom_range(SHARED - 1);
                        if (copy_valid[line]) begin
                            observe(line, copy[line]);
                        end
                        @(posedge clk);
                        #1;
                    end

                    8: begin
                        atomic_operations();
                    end

                    default: begin
                        bus_operations();
                    end
                endcase
            end
            finished[t] = 1'b1;
            wait (&finished && &fetch_finished);
            repeat (100) begin
                @(posedge clk);
            end
            #1;
            assert (outstanding == 0)
                else begin
                    $fatal(1, "tile %0d: %0d stores without a credit", t, outstanding);
                end
            for (int i = 0; i < SHARED; i++) begin
                assert (!copy_valid[i] || copy[i] == ram[i])
                    else begin
                        $fatal(1, "tile %0d: stale copy of line %0d", t, i);
                    end
            end
            assert (ram[PRIVATE + t][5*32 +: 32] == private_value)
                else begin
                    $fatal(1, "tile %0d: AMO result missing in RAM", t);
                end
            settled[t] = 1'b1;
        end

        // Fetch stream: RAM lines, and boot ROM lines read in four bus beats.
        logic [255:0] fetched;
        initial begin
            logic [31:0] address;
            tile_bus[t].instruction_read = 1'b0;
            wait (n_rst);
            repeat (operations / 4) begin
                repeat ($urandom_range(8)) begin
                    @(posedge clk);
                end
                #1;
                address = $urandom_range(3) == 0 ? {12'b0, 15'($urandom), 5'b0} : RAM_BASE + 32'(32 * $urandom_range(SHARED - 1));
                tile_bus[t].instruction_address = address;
                tile_bus[t].instruction_read = 1'b1;
                do begin
                    @(posedge clk);
                end
                while (tile_bus[t].instruction_wait);
                fetched = tile_bus[t].line_data;
                #1;
                tile_bus[t].instruction_read = 1'b0;
                if (address[31]) begin
                    for (int word = 0; word < 8; word++) begin
                        int owner;
                        owner = (8 * int'(address[30:5]) + word) % TILES;
                        assert (int'(fetched[32*word +: 32]) <= pushed[owner])
                            else begin
                                $fatal(1, "tile %0d: fetched a value that was never stored", t);
                            end
                    end
                end
                else begin
                    for (int beat = 0; beat < 4; beat++) begin
                        assert (fetched[64*beat +: 64] == bus_value(address + 32'(8 * beat)))
                            else begin
                                $fatal(1, "tile %0d: ROM line %h beat %0d is %h", t, address, beat,
                                    fetched[64*beat +: 64]);
                            end
                    end
                end
            end
            fetch_finished[t] = 1'b1;
        end
    end

    initial begin
        done = 1'b0;
        bus.complete = 1'b0;
        void'($value$plusargs("ops=%d", operations));
        for (int i = 0; i < LINES; i++) begin
            ram[i] = '0;
        end
        for (int i = 0; i < TILES; i++) begin
            pushed[i] = 0;
        end
        repeat (4) begin
            @(posedge clk);
        end
        #1;
        n_rst = 1'b1;
        wait (&settled);
        assert (int'(ram[COUNTERS][31:0]) == added && int'(ram[COUNTERS][63:32]) == exchanged)
            else begin
                $fatal(1, "counters hold %0d and %0d, expected %0d and %0d", ram[COUNTERS][31:0],
                    ram[COUNTERS][63:32], added, exchanged);
            end
        assert (added > 0 && exchanged > 0)
            else begin
                $fatal(1, "stimulus missed the atomic counters");
            end
        $display("%0d tiles: %0d amoadd, %0d sc increments", TILES, added, exchanged);
        done = 1'b1;
    end

    initial begin
        repeat (2000000) begin
            @(posedge clk);
        end
        $fatal(1, "%0d tiles: no completion, finished %b", TILES, finished);
    end
endmodule
