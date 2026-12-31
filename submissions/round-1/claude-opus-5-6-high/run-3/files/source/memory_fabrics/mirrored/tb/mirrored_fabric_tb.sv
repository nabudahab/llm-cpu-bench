`timescale 1ns/1ps
`include "memory_bus_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"

// mirrored_fabric with one and three tiles on a 10 ns clock. Both channels of
// every tile issue random beats against a memory model that answers after 0
// to 5 cycles; its data and error are functions of the address.
// Checks: each beat reaches the target once with its own operation, address,
// data and mask, the answer returns to its channel only, and no channel waits
// for more than one beat of every other channel.
// Run: make sim configs/tandem.toml BENCH=mirrored_fabric_tb
module mirrored_fabric_tb;
    logic [1:0] done;
    mirrored_fabric_trial #(.NUM_TILES(1)) one (.done(done[0]));
    mirrored_fabric_trial #(.NUM_TILES(3)) three (.done(done[1]));
    initial begin
        wait (&done);
        $display("PASS mirrored_fabric_tb");
        $finish;
    end
endmodule

module mirrored_fabric_trial import memory_bus_pkg::*; #(
    parameter int NUM_TILES = 1,
    parameter int BEATS = 400 // per channel
) (
    output logic done
);
    localparam int CHANNELS = 2 * NUM_TILES; // even: instruction, odd: data
    logic clk = 0;
    logic n_rst = 0;
    always #5 begin
        clk = !clk;
    end
    cache_fabric_if cache_bus [NUM_TILES] ();
    coherent_bus_if coherent [NUM_TILES] ();
    memory_port_if ramif ();
    mirrored_fabric #(.NUM_TILES(NUM_TILES)) DUT (
        .clk(clk), .n_rst(n_rst), .cache_bus(cache_bus), .coherent(coherent), .ramif(ramif)
    );

    function automatic beat_t contents(input logic [31:0] address);
        return {address ^ 32'h5a5a5a5a, ~address};
    endfunction

    int served;                 // beats the target has completed
    int finished [CHANNELS];
    logic [CHANNELS-1:0] channel_done;
    assign done = &channel_done;

    // One outstanding beat per channel; bits 11:8 of its address name the channel.
    for (genvar t = 0; t < NUM_TILES; t++) begin : tiles
        initial begin : instruction
            channel_done[2*t] = 1'b0;
            finished[2*t] = 0;
            cache_bus[t].instruction_read = 1'b0;
            cache_bus[t].instruction_address = '0;
            wait (n_rst);
            for (int beat = 0; beat < BEATS; beat++) begin
                int start;
                repeat (int'($urandom_range(3))) begin
                    @(posedge clk);
                end
                #1;
                cache_bus[t].instruction_address = {20'($urandom()), 4'(2 * t), 5'($urandom()), 3'b000};
                cache_bus[t].instruction_read = 1'b1;
                start = served;
                do begin
                    @(negedge clk);
                end
                while (cache_bus[t].instruction_wait);
                check(2 * t, cache_bus[t].instruction_address, 1'b0, cache_bus[t].instruction_data,
                    cache_bus[t].instruction_error, start);
                @(posedge clk);
                #1;
                cache_bus[t].instruction_read = 1'b0;
            end
            channel_done[2*t] = 1'b1;
        end

        initial begin : data
            channel_done[2*t+1] = 1'b0;
            finished[2*t+1] = 0;
            cache_bus[t].data_read = 1'b0;
            cache_bus[t].data_write = 1'b0;
            cache_bus[t].data_address = '0;
            cache_bus[t].data_write_data = '0;
            cache_bus[t].data_mask = '0;
            wait (n_rst);
            for (int beat = 0; beat < BEATS; beat++) begin
                int start;
                logic write;
                repeat (int'($urandom_range(3))) begin
                    @(posedge clk);
                end
                #1;
                write = $urandom_range(1) == 1;
                cache_bus[t].data_address = {20'($urandom()), 4'(2 * t + 1), 5'($urandom()), 3'b000};
                cache_bus[t].data_write_data = {$urandom(), $urandom()};
                cache_bus[t].data_mask = 8'($urandom());
                cache_bus[t].data_read = !write;
                cache_bus[t].data_write = write;
                start = served;
                do begin
                    @(negedge clk);
                end
                while (cache_bus[t].data_wait);
                check(2 * t + 1, cache_bus[t].data_address, write, cache_bus[t].data_read_data,
                    cache_bus[t].data_error, start);
                @(posedge clk);
                #1;
                cache_bus[t].data_read = 1'b0;
                cache_bus[t].data_write = 1'b0;
            end
            channel_done[2*t+1] = 1'b1;
        end

        // The target sees the requesting channel's operation, data and mask.
        always @(negedge clk) begin
            if (n_rst && ramif.valid && ramif.address[11:8] == 4'(2 * t)) begin
                assert (ramif.operation == MEMORY_FETCH && ramif.address == cache_bus[t].instruction_address &&
                    ramif.byte_enable == '1)
                else begin
                    $fatal(1, "tile %0d: fetch beat differs at the target", t);
                end
            end
            if (n_rst && ramif.valid && ramif.address[11:8] == 4'(2 * t + 1)) begin
                assert (ramif.operation == (cache_bus[t].data_write ? MEMORY_WRITE : MEMORY_READ) &&
                    ramif.address == cache_bus[t].data_address && ramif.byte_enable == cache_bus[t].data_mask &&
                    (!cache_bus[t].data_write || ramif.write_data == cache_bus[t].data_write_data))
                else begin
                    $fatal(1, "tile %0d: data beat differs at the target", t);
                end
            end
        end
    end

    task automatic check(
        input int channel, input logic [31:0] address, input logic write, input beat_t data, input logic error,
        input int start
    );
        finished[channel]++;
        assert (error == address[31] && (write || data == contents(address)))
        else begin
            $fatal(1, "channel %0d: wrong answer for %h", channel, address);
        end
        // One beat may be under way when the request rises.
        assert (served - start <= CHANNELS + 1)
        else begin
            $fatal(1, "channel %0d waited for %0d beats", channel, served - start);
        end
    endtask

    initial begin : target
        ramif.complete = 1'b0;
        ramif.error = 1'b0;
        ramif.read_data = '0;
        served = 0;
        repeat (3) begin
            @(negedge clk);
        end
        n_rst = 1;
        forever begin
            @(posedge clk);
            #1;
            if (ramif.valid) begin
                repeat (int'($urandom_range(5))) begin
                    @(posedge clk);
                    #1;
                end
                ramif.complete = 1'b1;
                ramif.error = ramif.address[31];
                ramif.read_data = contents(ramif.address);
                @(posedge clk);
                #1;
                served++;
                ramif.complete = 1'b0;
                ramif.read_data = 'x;
                @(posedge clk);
            end
        end
    end

    initial begin
        #2000000;
        $fatal(1, "beats remain after 200000 cycles");
    end
endmodule
