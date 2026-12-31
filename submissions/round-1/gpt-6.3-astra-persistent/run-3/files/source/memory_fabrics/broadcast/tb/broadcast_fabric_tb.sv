`timescale 1ns/1ps
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "memory_map_pkg.vh"

// Exercise one through four requesters with a single-beat RAM and a
// backpressured blocking port. Check round-robin broadcasts, lane selection,
// odd and even instruction beats, overlapping grants, AMO readback and
// loss of reservations on concurrent store-conditional requests.
// Run: make sim configs/forge.toml BENCH=broadcast_fabric_tb
module broadcast_fabric_tb;
    import memory_bus_pkg::*;
    import memory_map_pkg::*;
    import riscv_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    logic [4:1] done = '0;

    always #5 clk = !clk;

    for (genvar n = 1; n <= 4; n++) begin : trial
        cache_fabric_if ports[n]();
        coherent_bus_if coherent[n]();
        memory_port_if #(.READERS(3*n)) bus();
        broadcast_fabric #(.NUM_TILES(n)) dut (.*);

        logic [n-1:0] pending;
        logic [n-1:0] atomic_access;
        logic [n-1:0] accepted;
        logic [n-1:0][4:0] op;
        byte_mask_t [n-1:0] mask;
        word_t [n-1:0] value;
        beat_t [n-1:0] result;
        beat_t ram = '0;
        logic shifted = 0;
        logic delay_response = 0;
        logic device_read = 0;

        for (genvar i = 0; i < n; i++) begin : drive
            assign ports[i].fp_request = '0;
            assign ports[i].instruction_read = 0;
            assign ports[i].fetch_enable = 1;
            assign ports[i].fetch_offset = 16*i + (shifted ? 12 : 4);

            // Model each instruction word with its own RAM offset.
            always_ff @(posedge clk) begin
                assert (bus.port_enable[2*i] && bus.port_enable[2*n+i]);
                bus.port_data[2*i] <= {bus.port_offset[2*i] + 32'd4, bus.port_offset[2*i]};
                bus.port_data[2*n+i] <= {bus.port_offset[2*n+i] + 32'd4, bus.port_offset[2*n+i]};
            end
            always @(negedge clk) begin
                if (n_rst) begin
                    assert (ports[i].fetch_beats[1][63:32] == 16*i + 12);
                    assert (ports[i].fetch_beats[1][31:0] == 16*i + 8);
                    assert (ports[i].fetch_beats[0][63:32] == 16*i + (shifted ? 20 : 4));
                    assert (ports[i].fetch_beats[0][31:0] == 16*i + (shifted ? 16 : 0));
                end
            end
            assign ports[i].load_enable = 1;
            assign ports[i].load_offset = 0;
            always_ff @(posedge clk) begin
                bus.port_data[2*i+1] <= ram;
            end
            assign ports[i].data_address = device_read ? MMIO_BASE : RAM_BASE;
            assign ports[i].data_write_data = {2{value[i]}};
            assign ports[i].data_mask = mask[i];
            assign ports[i].posted = pending[i] && !atomic_access[i] && !device_read;
            assign ports[i].data_read = pending[i] && (device_read || (atomic_access[i] && op[i] == LR));
            assign ports[i].data_write = pending[i] && !ports[i].data_read;
            assign ports[i].atomic_access = atomic_access[i];
            assign ports[i].atomic_op = op[i];
            assign accepted[i] = pending[i] && !ports[i].data_wait;
            assign result[i] = ports[i].data_read_data;
        end

        assign bus.complete = bus.valid && delay_response;
        assign bus.read_data = device_read ? 64'h12345678 : ram;
        assign bus.error = 0;

        always_ff @(posedge clk) begin
            delay_response <= bus.valid && !delay_response;
            if (bus.valid) begin
                assert (bus.store_mask == 0 && bus.address == MMIO_BASE && bus.operation == MEMORY_READ);
            end
            for (int b = 0; b < 8; b++) begin
                if (bus.store_mask[b]) begin
                    assert (bus.store_offset == 0);
                    ram[8*b+:8] <= bus.store_data[8*b+:8];
                end
                else if (bus.complete && bus.operation == MEMORY_WRITE && bus.byte_enable[b]) begin
                    ram[8*b+:8] <= bus.write_data[8*b+:8];
                end
            end
        end

        task automatic transact(input int h, input logic atomic, input logic [4:0] operation,
            input byte_mask_t lanes, input word_t payload, input word_t expected);
            word_t answer;
            op[h] = operation;
            atomic_access[h] = atomic;
            value[h] = payload;
            mask[h] = lanes;
            pending[h] = 1;
            #1;
            while (!accepted[h]) begin
                @(negedge clk);
            end
            answer = lanes[4] ? result[h][63:32] : result[h][31:0];
            if (atomic || device_read) begin
                assert (answer === expected)
                else begin
                    $fatal(1, "n=%0d h=%0d op=%x got %x expected %x", n, h, operation, answer, expected);
                end
            end
            @(negedge clk);
            pending[h] = 0;
            atomic_access[h] = 0;
        endtask

        // All harts update the same upper word. A partial write
        // precedes the additions. For the second pass each hart
        // reserves that word before any of them can issue SC.
        task automatic compete(input logic conditional);
            word_t expected;
            int elapsed;

            if (conditional) begin
                expected = ram[63:32];
                for (int h = 0; h < n; h++) begin
                    transact(h, 1, LR, 8'hf0, 0, expected);
                end
            end
            else begin
                expected = 32'h10c; // store 1 in byte one of the word holding 12
                transact(0, 0, 0, 8'h20, 32'h100, 0);
            end
            for (int h = 0; h < n; h++) begin
                op[h] = conditional ? SC : 5'h00; // AMOADD.W in the first pass
                mask[h] = 8'hf0;
                value[h] = h + 1;
            end
            pending = '1;
            atomic_access = '1;
            elapsed = 0;
            for (int reply = 0; reply < n; reply++) begin
                logic [n-1:0] winner;

                #1;
                while (accepted == '0) begin
                    @(negedge clk);
                    elapsed++;
                end
                assert ($onehot(accepted));
                // The next grant can share the reply edge. Two edges
                // suffice for SC, three for a read-modify-write.
                assert (elapsed == (conditional ? 2 : 3));
                winner = accepted;
                for (int h = 0; h < n; h++) begin
                    if (winner[h]) begin
                        if (conditional) begin
                            assert (result[h][63:32] == 32'(reply != 0));
                            if (reply == 0) begin
                                expected = value[h];
                            end
                        end
                        else begin
                            assert (result[h][63:32] == expected);
                            expected += value[h];
                        end
                    end
                end
                @(negedge clk);
                elapsed = 1;
                pending &= ~winner;
                atomic_access &= ~winner;
                assert (ram[63:32] == expected);
            end
        endtask

        initial begin
            pending = '0;
            atomic_access = '0;
            op = '0;
            mask = '1;
            for (int h = 0; h < n; h++) begin
                value[h] = h+1;
            end
            @(posedge n_rst);
            @(negedge clk);
            pending = '1;
            #1;
            shifted = 1;
            repeat (2) begin
                for (int h = 0; h < n; h++) begin
                    assert (accepted == (n'(1) << h));
                    @(negedge clk);
                    assert (bus.store_mask == '1 && bus.store_data[31:0] == h+1);
                end
            end
            pending = '0;
            transact(0, 1, LR, 8'hf0, 0, n);
            transact(n-1, 0, 0, 8'h01, 5, 0);
            transact(0, 1, SC, 8'hf0, 12, 0);
            assert (ram === {32'd12, 32'd5});
            transact(0, 1, SC, 8'hf0, 13, 1);
            transact(0, 1, 5'h00, 8'h0f, 2, 5); // AMOADD.W
            assert (ram === {32'd12, 32'd7});
            if (n > 1) begin
                transact(0, 1, LR, 8'h0f, 0, 7);
                transact(n-1, 0, 0, 8'h02, 32'h100, 0);
                transact(0, 1, SC, 8'h0f, 0, 1);
                transact(0, 1, LR, 8'h0f, 0, 263);
                transact(n-1, 1, 5'h04, 8'h0f, 3, 263); // AMOXOR.W
                transact(0, 1, SC, 8'h0f, 0, 1);
                assert (ram === {32'd12, 32'd260});
            end
            compete(1'b0);
            compete(1'b1);
            device_read = 1;
            transact(0, 0, 0, 8'h0f, 0, 32'h12345678);
            device_read = 0;
            done[n] = 1;
        end
    end

    initial begin
        @(negedge clk);
        n_rst = 1;
        repeat (200) begin
            @(posedge clk);
            if (&done) begin
                $display("PASS broadcast_fabric");
                $finish;
            end
        end
        $fatal(1, "timeout, complete trials %b", done);
    end
endmodule
