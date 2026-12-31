`timescale 1ns/1ps

// Simulation model of line_ram_storage with 8192 lines and with 16384 on a 100 MHz
// clock, checked against an array of beats. Reads and writes share clock edges under
// random byte masks and keep to a few lines in every part of the RAM, so they meet often.
// Checks: read data one edge later, byte masks, old contents when a read meets a write,
// and an output that holds without a read.
// Run: make sim source/soc/memory/line_bram.toml BENCH=line_ram_storage_tb
module line_ram_storage_tb;
    logic clk = 1'b0;
    logic [1:0] finished;
    always #5 clk = !clk;

    line_ram_storage_trial #(.LINES(8192)) one_bank (.clk(clk), .finished(finished[0]));
    line_ram_storage_trial #(.LINES(16384)) two_banks (.clk(clk), .finished(finished[1]));

    initial begin
        wait (finished == 2'b11);
        $display("PASS: line_ram_storage_tb");
        $finish;
    end

    initial begin
        #1000000;
        $fatal(1, "timeout");
    end
endmodule

// One storage and its model.
module line_ram_storage_trial #(
    parameter int LINES = 8192
) (
    input logic clk,
    output logic finished
);
    localparam int LINE_W = $clog2(LINES);
    localparam int USED = 16; // lines, spread evenly over the RAM

    logic read_enable = 1'b0;
    logic [LINE_W-1:0] read_line = '0;
    logic [255:0] read_data;
    logic [7:0] write_mask = '0;
    logic [LINE_W+1:0] write_beat = '0;
    logic [63:0] write_data = '0;
    logic [63:0] model [4*LINES];
    logic [255:0] expected;

    line_ram_storage #(.LINES(LINES)) DUT (
        .clk(clk), .read_enable(read_enable), .read_line(read_line), .read_data(read_data),
        .write_mask(write_mask), .write_beat(write_beat), .write_data(write_data)
    );

    function automatic logic [LINE_W-1:0] used_line(input int number);
        return LINE_W'(number * (LINES / USED + 1) % LINES);
    endfunction

    initial begin
        finished = 1'b0;
        for (int beat = 0; beat < 4 * USED; beat++) begin
            @(negedge clk);
            write_mask = '1;
            write_beat = {used_line(beat / 4), 2'(beat)};
            write_data = {$urandom, $urandom};
            model[write_beat] = write_data;
        end
        for (int cycle = 0; cycle < 20000; cycle++) begin
            @(negedge clk);
            if (cycle > 1) begin
                assert (read_data === expected)
                    else begin
                        $fatal(1, "%0d lines: line %0d is %h, expected %h", LINES, read_line, read_data, expected);
                    end
            end
            read_enable = cycle == 0 || $urandom_range(3) != 0;
            read_line = used_line($urandom_range(USED - 1));
            write_mask = 8'($urandom);
            write_beat = {$urandom_range(1) == 1 ? read_line : used_line($urandom_range(USED - 1)), 2'($urandom)};
            write_data = {$urandom, $urandom};
            if (read_enable) begin
                expected = {model[{read_line, 2'd3}], model[{read_line, 2'd2}], model[{read_line, 2'd1}],
                    model[{read_line, 2'd0}]};
            end
            for (int lane = 0; lane < 8; lane++) begin
                if (write_mask[lane]) begin
                    model[write_beat][8*lane +: 8] = write_data[8*lane +: 8];
                end
            end
        end
        finished = 1'b1;
    end
endmodule
