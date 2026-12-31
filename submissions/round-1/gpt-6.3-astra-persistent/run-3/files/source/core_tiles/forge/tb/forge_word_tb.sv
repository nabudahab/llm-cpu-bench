`timescale 1ns/1ps
`include "forge_fp_pkg.vh"

// Drive unpacked finite values at half units and both word boundaries.
// Check signed and unsigned limits, rounding, subnormals, infinities
// and NaNs with their NV and NX flags after two edges.
// Run: make sim configs/forge.toml BENCH=forge_word_tb
module forge_word_tb;
    import forge_fp_pkg::*;

    localparam logic [4:0] NV = 5'b10000;
    localparam logic [4:0] NX = 5'b00001;
    localparam logic [52:0] ONE = 53'd1 << 52; // hidden bit of a normal operand
    logic clk = 0;
    number_t operand;
    logic unsigned_word;
    logic [2:0] mode;
    logic [31:0] result;
    logic [4:0] flags;
    forge_word dut (.*);
    always #5 clk = !clk;

    task automatic check(input logic [31:0] word_value, input logic [4:0] exceptions);
        repeat (2) @(negedge clk);
        assert (result === word_value && flags === exceptions)
        else begin
            $fatal(1, "Expected %h flags %b, got %h flags %b", word_value, exceptions, result, flags);
        end
    endtask

    initial begin
        operand = '0;
        unsigned_word = 0;
        mode = 0; // RNE
        operand.fraction = ONE;
        operand.exponent = -1;
        check(0, NX); // +0.5
        operand.fraction[0] = 1;
        check(1, NX);
        operand.fraction = ONE;
        operand.sign_bit = 1;
        mode = 4; // RMM
        check(-1, NX);
        unsigned_word = 1;
        check(0, NV);
        mode = 1; // RTZ
        check(0, NX);

        operand = '0;
        operand.subnormal = 1;
        operand.exponent = -1022;
        operand.fraction = 1;
        mode = 3; // RUP
        check(1, NX);
        operand.sign_bit = 1;
        check(0, NX);
        mode = 2; // RDN
        check(0, NV);
        unsigned_word = 0;
        check(-1, NX);
        operand.zero = 1;
        operand.subnormal = 0;
        operand.fraction = '0;
        check(0, 0);

        operand = '0;
        operand.exponent = 31;
        operand.fraction = ONE;
        mode = 0;
        check(32'h7fffffff, NV); // +2^31
        operand.sign_bit = 1;
        check(32'h80000000, 0);
        operand.fraction[20] = 1;
        check(32'h80000000, NX); // tie just below -2^31
        operand.fraction[0] = 1;
        check(32'h80000000, NV);
        operand.sign_bit = 0;
        operand.exponent = 30;
        operand.fraction = '1;
        check(32'h7fffffff, NV); // rounds up to +2^31
        mode = 1;
        check(32'h7fffffff, NX);
        unsigned_word = 1;
        operand.exponent = 31;
        check(32'hffffffff, NX);
        mode = 0;
        check(32'hffffffff, NV);
        operand.fraction[20:0] = 0;
        check(32'hffffffff, 0);
        operand.exponent = 32;
        check(32'hffffffff, NV);

        operand = '0;
        operand.sign_bit = 1;
        operand.infinite = 1;
        check(0, NV);
        operand.infinite = 0;
        operand.nan = 1;
        check(32'hffffffff, NV); // NaNs use the positive limit
        $display("PASS forge_word");
        $finish;
    end
endmodule
