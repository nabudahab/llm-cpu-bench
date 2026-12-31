`timescale 1ns/1ps
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "memory_map_pkg.vh"

// Scripted nonallocating requesters exercise read-before-write, masked
// forwarding, stale previews, consecutive invalidations and lock handoff.
// A two-beat RAM model accepts synchronous reads and one masked write.
// Run: make sim configs/bench.toml BENCH=parallel_bus_tb
module parallel_bus_tb;
    import coherence_pkg::*;
    import memory_bus_pkg::*;
    import memory_map_pkg::*;

    logic clk;
    logic n_rst;
    cache_fabric_if cache_bus[2]();
    coherent_bus_if coherent[2]();
    memory_port_if #(.READERS(2)) ramif();
    beat_t memory[2];
    logic [1:0] reads;
    logic [1:0] writes;
    logic [1:0] locks;
    logic [1:0] preview_other;
    beat_t [1:0] words;
    byte_mask_t [1:0] masks;

    parallel_bus #(.NUM_TILES(2)) dut(.*);

    always #5 clk = !clk;

    for (genvar i = 0; i < 2; i++) begin : requesters
        assign cache_bus[i].data_address = RAM_BASE;
        assign cache_bus[i].data_preview = RAM_BASE + (preview_other[i] ? 8 : 0);
        assign cache_bus[i].data_read = reads[i];
        assign cache_bus[i].data_write = writes[i];
        assign cache_bus[i].data_write_data = words[i];
        assign cache_bus[i].data_mask = masks[i];
        assign cache_bus[i].instruction_read = 1'b0;
        assign cache_bus[i].instruction_address = '0;
        assign coherent[i].lock = locks[i];
        assign coherent[i].lock_address = RAM_BASE;
        assign coherent[i].request = COHERENT_NONE;
        assign coherent[i].snoop_line = '0;
        assign coherent[i].snoop_response = SNOOP_MISS;

        always_ff @(posedge clk) begin
            ramif.loads[i] <= memory[ramif.load_address[i][3]];
        end
    end

    assign ramif.read_data = '0;
    assign ramif.complete = 1'b0;
    assign ramif.error = 1'b0;
    always_ff @(posedge clk) begin
        if (!n_rst) begin
            memory[0] <= '0;
            memory[1] <= '1;
        end
        else begin
            for (int i = 0; i < BEAT_BYTES; i++) begin
                if (ramif.store_mask[i]) begin
                    memory[ramif.store_address[3]][8*i +: 8] <= ramif.store_data[8*i +: 8];
                end
            end
        end
    end

    task automatic expect_load(input beat_t expected);
        #1;
        if (cache_bus[1].data_wait || cache_bus[1].data_read_data !== expected) begin
            $fatal(1, "Expected %h, got %h wait=%b", expected,
                cache_bus[1].data_read_data, cache_bus[1].data_wait);
        end
    endtask

    initial begin
        n_rst = 1'b0;
        reads = '0;
        writes = '0;
        locks = '0;
        preview_other = '0;
        words[0] = 64'h123456789abcdef0;
        words[1] = '1;
        masks[0] = 8'h81;
        masks[1] = '1;
        repeat (2) @(negedge clk);
        n_rst = 1'b1;
        @(negedge clk);

        writes = 2'b01;
        reads = 2'b10;
        expect_load('0);
        if (cache_bus[0].data_wait) begin
            $fatal(1, "Uncontested store delayed");
        end
        @(negedge clk);

        // A second store overlaps the retry. The first one's two bytes
        // must reach the retry even though RAM reads the old contents.
        masks[0] = 8'h18;
        #1;
        if (!cache_bus[1].data_wait || cache_bus[0].data_wait ||
                coherent[1].snoop_command != SNOOP_INVALIDATE) begin
            $fatal(1, "Expected preview conflict and peer invalidation");
        end
        @(negedge clk);
        writes = '0;
        expect_load(64'h12000000000000f0);
        if (ramif.store_mask !== 8'h18) begin
            $fatal(1, "Second mask %h expected 18, drove %h", ramif.store_mask, cache_bus[0].data_mask);
        end
        if (coherent[1].snoop_command != SNOOP_INVALIDATE) begin
            $fatal(1, "Missing second invalidation");
        end
        preview_other[1] = 1'b1;
        @(negedge clk);

        #1;
        if (!cache_bus[1].data_wait) begin
            $fatal(1, "Accepted a preview from another beat");
        end
        preview_other = '0;
        @(negedge clk);
        expect_load(64'h120000789a0000f0);
        @(negedge clk);

        reads = '0;
        locks = 2'b01;
        @(negedge clk);
        locks = '1;
        writes = 2'b01;
        #1;
        if (coherent[0].lock_wait || !coherent[1].lock_wait || cache_bus[0].data_wait) begin
            $fatal(1, "Lock failed to protect writer");
        end
        @(negedge clk);
        writes = '0;
        locks = 2'b10;
        repeat (3) @(negedge clk);
        if (coherent[1].lock_wait || !coherent[0].lock_wait) begin
            $fatal(1, "Waiting lock did not acquire the grant");
        end
        $display("PASS parallel_bus_tb");
        $finish;
    end
endmodule
