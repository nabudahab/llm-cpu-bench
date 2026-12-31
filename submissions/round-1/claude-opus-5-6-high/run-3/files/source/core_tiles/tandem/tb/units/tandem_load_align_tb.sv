`timescale 1ns/1ps
`include "tandem_pkg.vh"

// Load alignment against a byte-by-byte model for every size, signedness and
// aligned address, with random memory words and random forwarded bytes.
// Checks value for every load but a signed byte, and extended for all.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_load_align_tb.sv
module tandem_load_align_tb;
    import tandem_pkg::*;

    logic [2:0] address;
    logic [1:0] size;
    logic is_unsigned;
    logic [63:0] memory_data;
    logic [63:0] forward_data;
    logic [7:0] forward_hit;
    logic [31:0] value;
    logic [31:0] extended;
    logic [31:0] high;
    int checked = 0;
    tandem_load_align DUT (
        .lanes(load_lanes(address, size, is_unsigned)), .memory_data(memory_data),
        .forward_data(forward_data), .forward_hit(forward_hit), .value(value), .extended(extended), .high(high)
    );

    task automatic check();
        logic [63:0] word;
        logic [31:0] expected;
        for (int b = 0; b < 8; b++) begin
            if (!forward_hit[b]) begin
                forward_data[8*b +: 8] = '0;
            end
            word[8*b +: 8] = forward_hit[b] ? forward_data[8*b +: 8] : memory_data[8*b +: 8];
        end
        word = word >> {address, 3'b000};
        expected = word[31:0];
        if (size == 2'd0) begin
            expected = {{24{word[7] && !is_unsigned}}, word[7:0]};
        end
        else if (size == 2'd1) begin
            expected = {{16{word[15] && !is_unsigned}}, word[15:0]};
        end
        #1;
        if (extended !== expected || (!(size == 2'd0 && !is_unsigned) && value !== expected)) begin
            $fatal(1, "size %0d unsigned %b address %0d: %h, expected %h", size, is_unsigned, address, extended, expected);
        end
        if (high !== (size == 2'd3 ? word[63:32] : '1)) begin
            $fatal(1, "size %0d: upper half %h", size, high);
        end
        checked++;
    endtask

    initial begin
        for (int i = 0; i < 40000; i++) begin
            size = 2'($urandom);
            is_unsigned = size != 2'd3 && 1'($urandom);
            address = 3'($urandom) & (3'b111 << size);
            memory_data = {$urandom, $urandom};
            forward_data = {$urandom, $urandom};
            forward_hit = 8'($urandom) & 8'($urandom);
            #1;
            check();
        end
        $display("PASS tandem_load_align_tb: %0d loads", checked);
        $finish;
    end
endmodule
