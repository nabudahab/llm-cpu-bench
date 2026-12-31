`timescale 1ns/1ps
`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"

// Directed verification of fast_ram (LAT=1): single-cycle write commit,
// sequential read-prefetch hits, non-sequential miss recovery, write
// invalidation of prefetch, last-beat non-wraparound, MEMORY_INVALID reject,
// reset clearing prefetch, and debug-port read/write.
// Run: make sim source/soc/memory/fast_bram.toml BENCH=fast_ram_tb.sv
module fast_ram_tb;
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    localparam int RAM_BYTES = soc_config_pkg::RAM_BYTES;
    localparam int BEAT_DEPTH = RAM_BYTES / BEAT_BYTES;

    logic clk = 1'b0;
    logic n_rst = 1'b0;
    always #5 clk = !clk;

    memory_port_if ramif();
    logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr = '0;
    logic dbg_write = 1'b0;
    logic [31:0] dbg_data_in = '0;
    logic [31:0] dbg_data_out;

    fast_ram #(.LAT(1), .MEM_INIT_FILE("")) dut (
        .clk(clk),
        .n_rst(n_rst),
        .ramif(ramif),
        .dbg_addr(dbg_addr),
        .dbg_write(dbg_write),
        .dbg_data_in(dbg_data_in),
        .dbg_data_out(dbg_data_out)
    );

    int checks = 0;

    task automatic write_beat(input int beat_idx, input beat_t data, input byte_mask_t mask = 8'hFF);
        int cycles;
        cycles = 0;
        @(negedge clk);
        ramif.valid = 1'b1;
        ramif.operation = MEMORY_WRITE;
        ramif.address = word_t'(beat_idx * 8);
        ramif.byte_enable = mask;
        ramif.write_data = data;
        while (1) begin
            @(posedge clk);
            #1;
            cycles++;
            if (ramif.complete) begin
                assert (!ramif.error) else $fatal(1, "Unexpected write error at beat %0d", beat_idx);
                assert (cycles == 1) else $fatal(1, "Expected 1-edge LAT=1 write, got %0d", cycles);
                break;
            end
        end
        @(negedge clk);
        ramif.valid = 1'b0;
        ramif.operation = MEMORY_INVALID;
        checks++;
    endtask

    task automatic read_beat(input int beat_idx, input beat_t expected, input int expected_cycles);
        int cycles;
        cycles = 0;
        @(negedge clk);
        ramif.valid = 1'b1;
        ramif.operation = MEMORY_READ;
        ramif.address = word_t'(beat_idx * 8);
        ramif.byte_enable = 8'hFF;
        ramif.write_data = '0;
        while (1) begin
            #1;
            cycles++;
            if (ramif.complete) begin
                assert (!ramif.error) else $fatal(1, "Unexpected read error at beat %0d", beat_idx);
                assert (ramif.read_data === expected)
                else $fatal(1, "Read mismatch beat %0d: got %016x expected %016x",
                    beat_idx, ramif.read_data, expected);
                if (expected_cycles > 0) begin
                    assert (cycles == expected_cycles)
                    else $fatal(1, "Read latency beat %0d: got %0d expected %0d",
                        beat_idx, cycles, expected_cycles);
                end
                @(posedge clk);
                break;
            end
            @(posedge clk);
            @(negedge clk);
        end
        @(negedge clk);
        ramif.valid = 1'b0;
        checks++;
    endtask

    initial begin
        ramif.valid = 1'b0;
        ramif.operation = MEMORY_INVALID;
        ramif.address = '0;
        ramif.byte_enable = '0;
        ramif.write_data = '0;

        repeat (3) @(posedge clk);
        // Debug write during reset.
        @(negedge clk);
        dbg_addr = '0;
        dbg_data_in = 32'hDEAD_BEEF;
        dbg_write = 1'b1;
        @(posedge clk);
        @(negedge clk);
        dbg_write = 1'b0;
        @(posedge clk);
        #1;
        assert (dbg_data_out === 32'hDEAD_BEEF)
        else $fatal(1, "Debug readback mismatch: got %08x", dbg_data_out);
        checks++;

        // Release reset and allow reset synchronizer to settle.
        @(negedge clk);
        n_rst = 1'b1;
        repeat (4) @(posedge clk);

        // Seed sequential beats.
        for (int i = 0; i < 8; i++) begin
            write_beat(i, 64'hA000_0000_0000_0000 + 64'(i) * 64'h0101_0101_0101_0101);
        end

        // Burst read: beat 0 misses prefetch (2 cycles), beats 1..7 hit prefetch (1 cycle each).
        read_beat(0, 64'hA000_0000_0000_0000, 2);
        for (int i = 1; i < 8; i++) begin
            read_beat(i, 64'hA000_0000_0000_0000 + 64'(i) * 64'h0101_0101_0101_0101, 1);
        end

        // Non-sequential read misses prefetch (2 cycles) and arms beat 3.
        read_beat(2, 64'hA000_0000_0000_0000 + 64'd2 * 64'h0101_0101_0101_0101, 2);
        // Write to beat 3 must invalidate prefetch and commit cleanly.
        write_beat(3, 64'hCAFE_BABE_1234_5678);
        read_beat(3, 64'hCAFE_BABE_1234_5678, 2);
        // Partial byte-lane write.
        write_beat(3, 64'h0000_0000_0000_FF00, 8'h02);
        read_beat(3, 64'hCAFE_BABE_1234_FF78, 2);

        // Last-beat boundary must not wrap prefetch to beat 0.
        write_beat(BEAT_DEPTH - 1, 64'hFEED_FACE_8765_4321);
        write_beat(0, 64'h1122_3344_5566_7788);
        read_beat(BEAT_DEPTH - 1, 64'hFEED_FACE_8765_4321, 2);
        read_beat(0, 64'h1122_3344_5566_7788, 2);

        // Reset invalidates prefetch buffer.
        read_beat(1, 64'hA000_0000_0000_0000 + 64'h0101_0101_0101_0101, 1);
        @(negedge clk);
        n_rst = 1'b0;
        repeat (2) @(posedge clk);
        @(negedge clk);
        n_rst = 1'b1;
        repeat (4) @(posedge clk);
        read_beat(2, 64'hA000_0000_0000_0000 + 64'd2 * 64'h0101_0101_0101_0101, 2);

        // Invalid operation rejects with error.
        @(negedge clk);
        ramif.valid = 1'b1;
        ramif.operation = MEMORY_INVALID;
        ramif.address = 32'h0;
        @(posedge clk);
        #1;
        assert (ramif.complete && ramif.error)
        else $fatal(1, "Expected reject error for MEMORY_INVALID");
        checks++;

        $display("PASS: %0d fast_ram checks", checks);
        $finish;
    end

    initial begin
        #100000;
        $fatal(1, "fast_ram_tb timeout");
    end
endmodule
