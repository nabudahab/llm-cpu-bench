`timescale 1ns/1ps
`include "coherent_bus_if.vh"
`include "cache_fabric_if.vh"
`include "memory_map_pkg.vh"

// Present one parallel load, a sequence of contended stores and
// atomics, and blocked device reads and writes. Drive the two replies
// independently. Check store replacement and drain, channel selection,
// delayed word and doubleword payloads, independent loads on grants,
// lanes and fault timing.
// Run: make sim source/caches/swift/data.toml BENCH=parallel_access_tb.sv
module parallel_access_tb;
    import riscv_pkg::*;
    import coherence_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    logic [31:0] lookahead_address;
    logic next_store = 0;
    logic valid = 0;
    logic in_ram;
    logic store;
    logic atomic;
    logic [4:0] operation;
    logic [31:0] address;
    logic [63:0] write_data;
    logic defer_data = 0;
    logic [63:0] response_data;
    logic [7:0] lanes;
    logic ready;
    logic posted;
    logic fault;
    logic sc_failed;
    logic [63:0] read_data;
    cache_fabric_if cache_bus();
    coherent_bus_if coherent();

    always #5 clk = !clk;

    parallel_access dut (.*);

    // Fill under contention, replace at full rate, then try a load,
    // an atomic read, a device write and a reset on successive trials.
    task automatic fill(input int trial);
        parallel_request_t expected;
        next_store = 1;
        lookahead_address = memory_map_pkg::RAM_BASE;
        @(negedge clk);
        address = lookahead_address;
        in_ram = 1;
        valid = 1;
        atomic = 0;
        store = 1;
        operation = 0;
        write_data = {$urandom(), $urandom()};
        lanes = 8'h01;
        expected = {valid, atomic, operation, address, write_data, lanes};
        #1;
        if (!ready || posted || coherent.parallel_request !== expected || !coherent.next_store) begin
            $fatal(1, "Empty buffer did not accept a contended store");
        end
        @(negedge clk);
        for (int i = 0; i < 7; i++) begin
            address++;
            write_data = {$urandom(), $urandom()};
            lanes <<= 1;
            repeat (i % 3) begin
                #1;
                if (ready || !posted || coherent.parallel_request !== expected || !coherent.next_store) begin
                    $fatal(1, "Contended replacement %0d changed the request", i);
                end
                @(negedge clk);
            end
            next_store = 0;
            coherent.parallel_reply.grant = 1;
            #1;
            if (!ready || !posted || coherent.parallel_request !== expected || !coherent.next_store) begin
                $fatal(1, "Grant lost replacement %0d", i);
            end
            expected = {valid, atomic, operation, address, write_data, lanes};
            @(negedge clk);
            coherent.parallel_reply.grant = 0;
        end

        store = trial == 2;
        atomic = trial == 1;
        operation = LR;
        in_ram = trial != 2;
        address = in_ram ? memory_map_pkg::RAM_BASE : 32'h1000;
        lookahead_address = address;
        lanes = 8'h0f;
        cache_bus.data_wait = 0;
        valid = trial != 3;
        #1;
        if (!posted || !coherent.next_store || coherent.parallel_request !== expected ||
            ready || fault || cache_bus.data_read || cache_bus.data_write) begin
            $fatal(1, "Younger request passed a buffered store in trial %0d", trial);
        end
        if (trial == 3) begin
            n_rst = 0;
            #1;
            if (posted || coherent.parallel_request.valid) begin
                $fatal(1, "Reset left a store pending");
            end
            @(negedge clk);
            n_rst = 1;
        end
        else begin
            @(negedge clk);
            coherent.parallel_reply.grant = 1;
            #1;
            if (ready || fault || coherent.parallel_request !== expected ||
                cache_bus.data_read || cache_bus.data_write || coherent.next_store != atomic) begin
                $fatal(1, "Grant passed to younger access in trial %0d", trial);
            end
            @(negedge clk);
            #1;
            if (posted || !ready || fault != store || cache_bus.data_write != store ||
                coherent.parallel_request.valid != atomic) begin
                $fatal(1, "Younger access did not complete after drain in trial %0d", trial);
            end
            @(negedge clk);
            coherent.parallel_reply.grant = 0;
            valid = 0;
        end
    endtask

    // A grant on the address edge cannot consume the previous result.
    // Hold the word across changing responses and replace it with a
    // doubleword on the grant edge. Then try a delayed device write.
    task automatic delayed_stores;
        parallel_request_t expected;
        in_ram = 1;
        valid = 1;
        atomic = 0;
        store = 1;
        defer_data = 1;
        lanes = 8'hf0;
        operation = 0;
        address = memory_map_pkg::RAM_BASE + 4;
        write_data = {$urandom(), $urandom()};
        coherent.parallel_reply.grant = 1;
        #1;
        if (!ready || posted || coherent.parallel_request.valid || !coherent.next_store) begin
            $fatal(1, "Grant consumed a word before its data");
        end
        @(negedge clk);
        response_data = {$urandom(), $urandom()};
        expected = {valid, atomic, operation, address, {2{response_data[31:0]}}, lanes};
        coherent.parallel_reply.grant = 0;
        valid = 0;
        defer_data = 0;
        repeat (3) begin
            #1;
            if (!posted || coherent.parallel_request !== expected || !coherent.next_store) begin
                $fatal(1, "Lost arriving data during contention");
            end
            @(negedge clk);
            response_data = {$urandom(), $urandom()};
        end
        address = memory_map_pkg::RAM_BASE + 8;
        valid = 1;
        lanes = 8'hff;
        defer_data = 1;
        coherent.parallel_reply.grant = 1;
        #1;
        if (!posted || !ready || coherent.parallel_request !== expected || !coherent.next_store) begin
            $fatal(1, "Lost delayed replacement");
        end
        @(negedge clk);
        response_data = {$urandom(), $urandom()};
        expected = {valid, atomic, operation, address, response_data, lanes};
        defer_data = 0;
        valid = 0;
        #1;
        if (!posted || coherent.parallel_request !== expected || coherent.next_store) begin
            $fatal(1, "Wrong doubleword on bypass");
        end
        @(negedge clk);
        coherent.parallel_reply.grant = 0;
        address = 0;
        in_ram = 0;
        valid = 1;
        defer_data = 1;
        cache_bus.data_wait = 0;
        cache_bus.data_error = 0;
        #1;
        if (posted || ready || cache_bus.data_write || coherent.parallel_request.valid) begin
            $fatal(1, "Device saw an incomplete write");
        end
        @(negedge clk);
        defer_data = 0;
        response_data = {$urandom(), $urandom()};
        write_data = response_data;
        #1;
        if (!ready || !cache_bus.data_write || cache_bus.data_write_data !== response_data) begin
            $fatal(1, "Device missed delayed write");
        end
        @(negedge clk);
        valid = 0;
    endtask

    // A posted store holds a younger load until the grant. Only a
    // different low beat index also releases the load on that edge.
    task automatic following_load(input word_t distance, input logic concurrent);
        in_ram = 1;
        valid = 1;
        atomic = 0;
        store = 1;
        address = memory_map_pkg::RAM_BASE;
        lookahead_address = address + distance;
        write_data = {$urandom(), $urandom()};
        lanes = 8'hff;
        coherent.parallel_reply.grant = 0;
        @(negedge clk);
        address = lookahead_address;
        store = 0;
        #1;
        if (ready || !posted || !coherent.parallel_request.valid) begin
            $fatal(1, "Load passed an ungranted store");
        end
        @(negedge clk);
        coherent.parallel_reply.grant = 1;
        #1;
        if (ready !== concurrent || fault || read_data !== coherent.parallel_reply.data) begin
            $fatal(1, "Load distance %0d returned ready %b expected %b", distance, ready, concurrent);
        end
        @(negedge clk);
        coherent.parallel_reply.grant = 0;
        valid = !concurrent;
        #1;
        if (!ready || posted) begin
            $fatal(1, "Store failed to drain");
        end
        @(negedge clk);
        valid = 0;
    endtask

    task automatic contend(input logic [4:0] fn, input logic fail);
        parallel_request_t expected;
        next_store = 1;
        lookahead_address = memory_map_pkg::RAM_BASE + 4;
        @(negedge clk);
        address = lookahead_address;
        lookahead_address = memory_map_pkg::RAM_BASE;
        in_ram = 1;
        atomic = 1;
        store = fn != LR;
        operation = fn;
        lanes = 8'hf0;
        valid = 1;
        write_data = {$urandom(), $urandom()};
        expected = {valid, atomic, operation, address, write_data, lanes};
        for (int i = 0; i < 4; i++) begin
            coherent.parallel_reply.grant = i == 3;
            coherent.parallel_reply.sc_failed = fail;
            next_store = !coherent.parallel_reply.grant;
            #1;
            if (coherent.parallel_request !== expected || coherent.lookahead_address !== lookahead_address ||
                coherent.next_store !== next_store || cache_bus.data_read || cache_bus.data_write ||
                ready !== coherent.parallel_reply.grant || fault || sc_failed !== fail) begin
                $fatal(1, "Incorrect parallel request or reply for operation %b, cycle %0d", fn, i);
            end
            @(negedge clk);
        end
        coherent.parallel_reply.grant = 0;
        valid = 0;
    endtask

    initial begin
        cache_bus.data_wait = 1;
        cache_bus.data_error = 1;
        cache_bus.data_read_data = {$urandom(), $urandom()};
        coherent.parallel_reply = '0;
        coherent.parallel_reply.data = {$urandom(), $urandom()};
        @(negedge clk);
        n_rst = 1;
        in_ram = 1;
        atomic = 0;
        store = 0;
        lookahead_address = memory_map_pkg::RAM_BASE;
        @(negedge clk);
        address = lookahead_address;
        lanes = '1;
        valid = 1;
        #1;
        if (!ready || fault || read_data !== coherent.parallel_reply.data || coherent.parallel_request.valid ||
            cache_bus.data_read || cache_bus.data_write) begin
            $fatal(1, "Parallel load did not use the independent read port");
        end
        @(negedge clk);
        valid = 0;
        for (int trial = 0; trial < 4; trial++) begin
            fill(trial);
        end
        delayed_stores();
        following_load(0, 0);
        following_load(4, 0);
        following_load(8, 1);
        following_load(56, 1);
        following_load(64, 0);
        contend(LR, 0);
        contend(SC, 1);
        contend(SC, 0);
        contend(0, 0); // AMOADD.W
        for (int trial = 0; trial < 4; trial++) begin
            valid = 1;
            atomic = 0;
            store = trial[0];
            in_ram = 0;
            address = 32'h1004; // upper word of the model device beat
            cache_bus.data_wait = 1;
            cache_bus.data_error = 1;
            #1;
            if (ready || fault || cache_bus.data_read == store || cache_bus.data_write != store ||
                cache_bus.data_address != address - 4 || cache_bus.data_mask != lanes ||
                cache_bus.data_write_data !== write_data || coherent.parallel_request.valid) begin
                $fatal(1, "Wrong blocking request or premature response");
            end
            @(negedge clk);
            cache_bus.data_wait = 0;
            cache_bus.data_error = trial[1];
            #1;
            if (!ready || fault != trial[1] || read_data !== cache_bus.data_read_data) begin
                $fatal(1, "Lost device response");
            end
            @(negedge clk);
            valid = 0;
        end
        $display("PASS parallel_access_tb");
        $finish;
    end
endmodule
