`timescale 1ns/1ps
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_map_pkg.vh"

// Compare posted writes with a FIFO model under randomized backpressure.
// Exercise a full queue, store merging during pop, disjoint and aliasing loads,
// the read-before-write boundary, atomic qualifiers and MMIO error responses.
// Run: make sim configs/forge.toml BENCH=stream_data_tb
module stream_data_tb;
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import memory_map_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    logic advance;
    word_t probe_address = RAM_BASE + 80;
    byte_mask_t probe_lanes = 8'h0f;
    beat_t probe_data;
    logic request = 0;
    logic ram;
    logic store;
    logic atomic_access = 0;
    logic [4:0] atomic_op = 0;
    word_t address;
    byte_mask_t lanes;
    beat_t data;
    logic ready;
    logic error;
    beat_t read_data;
    beat_t blocking_data;
    logic drained;
    cache_fabric_if fabric();
    coherent_bus_if coherent();
    stream_data dut (.*);
    always #5 clk = !clk;

    assign advance = !request || ready;
    assign fabric.load_pair = 64'hfedcba9876543210; // distinct byte lanes

    // Model the queue in drain order. Vary the grant and the arriving
    // byte independently. Hold each offered write until the port accepts it.
    task automatic check_queue();
        word_t addresses[4];
        byte_mask_t masks[4];
        beat_t beats[4];
        int depth;
        int tail_index;
        int merge_on_pop;
        logic granted;
        logic accepted;
        logic combine;

        depth = 0;
        merge_on_pop = 0;
        ram = 1;
        store = 1;
        request = 0;
        for (int step = 0; step < 2056; step++) begin
            // The last eight edges drain a full queue and a held request.
            fabric.data_wait = step < 2048 && $urandom_range(5) < 3;
            tail_index = depth == 0 ? 0 : depth-1;
            if (!request && step < 2048 && $urandom_range(4) != 0) begin
                request = 1;
                if (depth > 0 && $urandom_range(1) != 0) begin
                    address = addresses[tail_index];
                end
                else begin
                    address = RAM_BASE + 8*$urandom_range(7);
                end
                lanes = 8'd1 << $urandom_range(7);
                data = {$urandom, $urandom};
            end

            #1;
            assert (fabric.posted == (depth != 0));
            if (depth != 0) begin
                assert (fabric.data_write && fabric.data_address == addresses[0]);
                assert (fabric.data_mask == masks[0]);
                for (int lane = 0; lane < 8; lane++) begin
                    if (masks[0][lane]) begin
                        assert (fabric.data_write_data[8*lane +: 8] === beats[0][8*lane +: 8]);
                    end
                end
            end
            if (request) begin
                assert (ready == (depth < 4));
            end

            granted = depth > 0 && !fabric.data_wait;
            accepted = request && ready;
            combine = depth > 1 && addresses[tail_index] == address &&
                (lanes & masks[tail_index]) == '0;
            if (accepted && combine) begin
                masks[tail_index] |= lanes;
                for (int lane = 0; lane < 8; lane++) begin
                    if (lanes[lane]) begin
                        beats[tail_index][8*lane +: 8] = data[8*lane +: 8];
                    end
                end
                if (granted && depth == 3) begin
                    merge_on_pop++;
                end
            end
            else if (accepted) begin
                addresses[depth] = address;
                masks[depth] = lanes;
                beats[depth] = data;
                depth++;
            end
            if (granted) begin
                depth--;
                for (int index = 0; index < depth; index++) begin
                    addresses[index] = addresses[index+1];
                    masks[index] = masks[index+1];
                    beats[index] = beats[index+1];
                end
            end
            @(negedge clk);
            if (accepted) begin
                request = 0;
            end
        end
        assert (merge_on_pop != 0 && depth == 0 && drained);
    endtask

    // A byte load in the same beat as a queued store can proceed
    // unless it needs the stored byte. Check the grant and write edges
    // with a held read while the speculative probe points elsewhere.
    task automatic check_bytes();
        for (int i = 0; i < 8; i++) begin
            fabric.data_wait = 1;
            ram = 1;
            request = 1;
            store = 1;
            address = RAM_BASE + i;
            lanes = 8'd1 << i;
            data = {8{8'(i)}};
            probe_address = RAM_BASE + (i ^ 1);
            probe_lanes = 8'd1 << (i ^ 1);
            @(negedge clk);
            store = 0;
            address = probe_address;
            lanes = probe_lanes;
            probe_address = RAM_BASE + i;
            probe_lanes = 8'd1 << i;
            #1;
            assert (ready && fabric.posted);
            @(negedge clk);
            address = probe_address;
            lanes = probe_lanes;
            probe_address = RAM_BASE + 8;
            probe_lanes = '1;
            fabric.data_wait = 0;
            #1;
            assert (!ready && fabric.posted);
            @(negedge clk);
            assert (!ready && !drained);
            @(negedge clk);
            assert (!ready && drained);
            @(negedge clk);
            assert (ready && drained);
        end
        request = 0;
        @(negedge clk);
    endtask

    initial begin
        fabric.data_wait = 1;
        fabric.data_error = 0;
        @(negedge clk);
        n_rst = 1;
        assert (drained && fabric.load_enable && fabric.load_offset == 80);
        assert (probe_data === fabric.load_pair);
        request = 1;
        ram = 1;
        store = 1;
        lanes = 8'h0f;
        for (int i = 0; i < 4; i++) begin
            address = RAM_BASE + 8*i;
            data = 64'(i);
            #1;
            assert (ready);
            @(negedge clk);
        end
        address = RAM_BASE + 32;
        data = 4;
        #1;
        assert (!ready && !drained && fabric.posted && fabric.data_write_data == 0);
        fabric.data_wait = 0;
        @(negedge clk);
        // The tail enters as the second head leaves.
        assert (ready && fabric.data_write_data == 1);
        @(negedge clk);
        store = 0;
        address = RAM_BASE + 80;
        probe_address = RAM_BASE + 32;
        #1;
        assert (ready && read_data === fabric.load_pair);
        assert (fabric.data_write_data == 2);
        @(negedge clk);
        address = RAM_BASE + 32;
        #1;
        assert (!ready && fabric.data_write_data == 3);
        @(negedge clk);
        assert (!ready && fabric.data_write_data == 4);
        @(negedge clk);
        assert (!ready && !drained && !fabric.posted);
        @(negedge clk);
        // The probe on the write edge observes the old word.
        assert (!ready && drained);
        @(negedge clk);
        assert (ready && !error && read_data === fabric.load_pair);
        @(negedge clk);

        // A load immediately following a store probes before
        // the preceding store reaches the queue.
        store = 1;
        address = RAM_BASE + 48;
        data = 64'h5c;
        probe_address = address;
        @(negedge clk);
        store = 0;
        #1;
        assert (!ready && fabric.posted);
        @(negedge clk);
        assert (!ready && !drained);
        @(negedge clk);
        assert (!ready && drained);
        @(negedge clk);
        assert (ready);
        @(negedge clk);

        // A held head stays stable. Combine the two halves behind it
        // on the grant edge, then keep an overlapping byte separate.
        fabric.data_wait = 1;
        store = 1;
        address = RAM_BASE;
        data = 64'h5a;
        @(negedge clk);
        address = RAM_BASE + 8;
        data = 64'hdeadbeef;
        @(negedge clk);
        assert (fabric.posted && fabric.data_write_data == 'h5a && fabric.data_mask == 'h0f);
        fabric.data_wait = 0;
        address = RAM_BASE + 12;
        lanes = 8'hf0;
        data = 64'h01234567_00000000;
        @(negedge clk);
        assert (fabric.data_address == RAM_BASE + 8 && fabric.data_mask == '1);
        assert (fabric.data_write_data == 64'h01234567_deadbeef);
        lanes = 8'h10;
        data = 64'h000000aa_00000000;
        @(negedge clk);
        assert (fabric.data_mask == 'h10 && fabric.data_write_data == data);
        request = 0;
        repeat (3) @(negedge clk);
        assert (!fabric.posted && drained);

        request = 1;
        store = 0;
        lanes = 8'h0f;
        address = RAM_BASE + 32;
        atomic_access = 1;
        atomic_op = LR;
        fabric.data_wait = 1;
        @(negedge clk);
        assert (!ready && fabric.data_read && fabric.atomic_access && fabric.atomic_op == LR);
        assert (fabric.load_enable && fabric.load_offset == 32);
        fabric.data_read_data = 42;
        fabric.data_wait = 0;
        @(negedge clk);
        assert (ready && !error && read_data == 42 && blocking_data === read_data);
        assert (probe_data === fabric.load_pair);
        @(negedge clk);

        ram = 0;
        atomic_access = 0;
        address = MMIO_BASE;
        fabric.data_wait = 1;
        repeat (3) @(negedge clk);
        assert (!ready && fabric.data_read && !fabric.atomic_access);
        assert (fabric.data_address == MMIO_BASE && fabric.data_mask == lanes);
        fabric.data_error = 1;
        fabric.data_wait = 0;
        @(negedge clk);
        assert (ready && error);
        request = 0;
        @(negedge clk);
        assert (!error && drained);
        check_bytes();
        check_queue();
        $display("PASS stream_data");
        $finish;
    end
endmodule
