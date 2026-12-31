`timescale 1ns/1ps

// Present exact significands and exponents around rounding boundaries.
// Check boxed single, double and integer results together with NX, UF, OF
// and NV. Each input stays stable for the five-stage rounding latency.
// Run: make sim configs/forge.toml BENCH=forge_round_tb
module forge_round_tb;
    logic clk = 0;
    logic [109:0] magnitude;
    logic signed [12:0] top_exp;
    logic negative;
    logic single_precision;
    logic to_integer;
    logic unsigned_word;
    logic [2:0] mode;
    logic [63:0] result;
    logic [4:0] flags;
    forge_round dut (.*);
    always #5 clk = !clk;

    localparam logic [109:0] ONE = 110'd1 << 109;
    localparam logic [109:0] SINGLE_HALF_ULP = ONE >> 24;
    localparam logic [109:0] DOUBLE_HALF_ULP = ONE >> 53;
    localparam logic [4:0] NX = 1;
    localparam logic [4:0] UF = 2;
    localparam logic [4:0] OF = 4;
    localparam logic [4:0] NV = 16;

    task automatic check(
        input logic [109:0] bits,
        input logic signed [12:0] exponent,
        input logic sign_bit,
        input logic [2:0] rounding,
        input logic [63:0] value,
        input logic [4:0] exceptions
    );
        magnitude = bits;
        top_exp = exponent;
        negative = sign_bit;
        mode = rounding;
        repeat (5) @(negedge clk);
        assert (result === value && flags === exceptions)
        else begin
            $fatal(1, "exp=%0d mode=%0d expected %h flags %h, got %h flags %h",
                exponent, rounding, value, exceptions, result, flags);
        end
    endtask

    initial begin
        single_precision = 1;
        to_integer = 0;
        unsigned_word = 0;
        // Halfway above 1, RNE chooses even and RMM chooses away from zero.
        check(ONE | SINGLE_HALF_ULP, 0, 0, 0, 64'hffffffff3f800000, NX);
        check(ONE | SINGLE_HALF_ULP, 0, 0, 4, 64'hffffffff3f800001, NX);
        check(ONE | SINGLE_HALF_ULP | 1, 0, 1, 0, 64'hffffffffbf800001, NX);
        // Half the least subnormal rounds to zero or the least subnormal.
        check(ONE, -150, 0, 0, 64'hffffffff00000000, UF | NX);
        check(ONE, -150, 1, 2, 64'hffffffff80000001, UF | NX);
        check(ONE, -149, 0, 0, 64'hffffffff00000001, 0);
        // A right shift past the full significand leaves only a sticky bit.
        check(ONE, -240, 0, 3, 64'hffffffff00000001, UF | NX);
        check(ONE, 128, 0, 0, 64'hffffffff7f800000, OF | NX);
        check(ONE, 128, 1, 1, 64'hffffffffff7fffff, OF | NX);
        single_precision = 0;
        check(ONE | DOUBLE_HALF_ULP, 0, 0, 0, 64'h3ff0000000000000, NX);
        check(ONE | DOUBLE_HALF_ULP, 0, 0, 3, 64'h3ff0000000000001, NX);
        check(ONE, -1074, 0, 0, 1, 0); // least double subnormal
        check(ONE, 1024, 1, 0, 64'hfff0000000000000, OF | NX);
        // Signed limits differ by one. An invalid conversion suppresses NX.
        to_integer = 1;
        check(ONE, 31, 1, 0, 64'h80000000, 0);
        check(ONE, 31, 0, 0, 64'h7fffffff, NV);
        unsigned_word = 1;
        check(ONE, -1, 1, 0, 0, NX);
        check(ONE, -1, 1, 2, 0, NV);
        check(ONE | 1, 32, 0, 1, 64'hffffffff, NV);
        $display("PASS forge_round");
        $finish;
    end
endmodule
