`timescale 1ns/1ps
`include "forge_fp_pkg.vh"

// Check the two-, three-, four- and six-edge paths. Cover fused cancellation,
// both tie directions, signed zero, exponent gaps, the NX flag and
// deferral of wide products, subnormals and exponent boundaries.
// Run: make sim configs/forge.toml BENCH=forge_fast_tb
module forge_fast_tb;
    import forge_fp_pkg::*;

    logic clk = 0;
    logic [63:0] issue_a;
    logic [63:0] issue_b;
    logic [63:0] issue_c;
    logic issue_single;
    logic issue_fused;
    logic single_precision;
    logic multiply;
    number_t a;
    number_t b;
    number_t c;
    logic usable_next;
    logic [63:0] result;
    logic inexact;
    logic single_next;
    logic [31:0] single_result;
    logic single_inexact;
    logic rapid_next;
    logic [63:0] rapid_result;
    logic rapid_inexact;
    logic two_cycle_next;
    logic [31:0] two_cycle_result;
    logic two_cycle_inexact;
    forge_fast dut (.*);
    always #5 clk = !clk;

    function automatic number_t power(input int exponent, input logic sign_bit = 0);
        number_t value;
        value = '0;
        value.exponent = exponent_t'(exponent);
        value.fraction[52] = 1'b1;
        value.sign_bit = sign_bit;
        return value;
    endfunction

    // Fused issue uses three registers. For addition issue_b holds C,
    // while the unpacked B term supplies the multiplier identity.
    function automatic logic [63:0] packed_bits(input number_t n);
        logic [7:0] exponent_s;
        logic [10:0] exponent_d;

        exponent_s = n.fraction[52] ? 8'(n.exponent + 13'sd127) : '0;
        exponent_d = n.fraction[52] ? 11'(n.exponent + 13'sd1023) : '0;
        if (single_precision) begin
            return {32'hffffffff, n.sign_bit, exponent_s, n.fraction[51:29]};
        end
        return {n.sign_bit, exponent_d, n.fraction[51:0]};
    endfunction

    assign issue_single = single_precision;
    assign issue_fused = multiply;
    assign issue_a = packed_bits(a);
    assign issue_b = packed_bits(multiply ? b : c);
    assign issue_c = packed_bits(c);

    task automatic check(
        input logic [63:0] expected,
        input logic nx,
        input logic valid = 1,
        input logic use_single = 0,
        input logic rapid = 0,
        input logic two_cycles = 0
    );
        logic usable;
        @(negedge clk);
        assert (two_cycle_next === two_cycles);
        @(negedge clk);
        if (two_cycles) begin
            assert ({two_cycle_inexact, two_cycle_result} === {nx, expected[31:0]});
        end
        assert (rapid_next === rapid);
        @(negedge clk);
        if (rapid) begin
            assert ({rapid_inexact, rapid_result} === {nx, expected});
        end
        assert (single_next === use_single);
        @(negedge clk);
        if (use_single) begin
            assert ({single_inexact, single_result} === {nx, expected[31:0]});
        end
        @(negedge clk);
        usable = usable_next;
        @(negedge clk);
        assert (usable === valid && (!valid || (expected === result && nx === inexact)))
        else begin
            $fatal(1, "Expected %h NX=%b usable=%b, got %h NX=%b usable=%b",
                expected, nx, valid, result, inexact, usable);
        end
    endtask

    initial begin
        single_precision = 1;
        multiply = 1;
        // (1 + 2^-23)(1 - 2^-23) - 1 = -2^-46.
        a = power(0);
        a.fraction[29] = 1;
        b = power(-1);
        b.fraction[51:30] = '1;
        c = power(0, 1);
        check(64'hffffffffa8800000, 0);

        a = power(0);
        a.fraction[51] = 1;
        b = a;
        c = power(0);
        check(64'hffffffff40500000, 0, 1, 1); // 1.5 * 1.5 + 1
        c = power(1);
        check(64'hffffffff40880000, 0, 1, 1, 1); // 1.5 * 1.5 + 2
        c = power(2, 1);
        check(64'hffffffffbfe00000, 0, 1, 1); // close subtraction
        c = power(3, 1);
        check(64'hffffffffc0b80000, 0, 1, 1, 1); // 1.5 * 1.5 - 8
        a = power(0);
        b = a;
        c = power(24, 1);
        check(64'hffffffffcb7fffff, 0, 1, 1, 1);
        c = power(25, 1);
        check(64'hffffffffcc000000, 1, 1, 1, 1);

        a = power(0);
        b = a;
        c = power(0, 1);
        check(64'hffffffff00000000, 0, 1, 1); // exact cancellation
        a.fraction[47] = 1;
        check(64'hffffffff3d000000, 0, 1, 1); // 2^-5 needs the last available shift
        a.fraction[47] = 0;
        a.fraction[46] = 1;
        check(64'hffffffff3c800000, 0); // 2^-6 uses the full normalizer

        // An assumed leading one on the multiply port must disappear
        // when either register turns out to contain a zero.
        a = '0;
        a.zero = 1;
        b = power(115);
        c = power(-1);
        check(64'hffffffff3f000000, 0, 1, 1, 1);
        b = a;
        a = power(-33);
        c = power(-9, 1);
        check(64'hffffffffbb000000, 0, 1, 1, 1);

        c = '0;
        c.zero = 1;
        a = power(2, 1);
        b = power(-2);
        check(64'hffffffffbf800000, 0, 1, 1, 1, 1);
        a.fraction[51] = 1;
        b.fraction[51] = 1;
        check(64'hffffffffc0100000, 0, 1, 1, 1, 1); // -1.5 * 1.5
        b.fraction[29] = 1;
        check(64'hffffffffc0100001, 1, 1, 1, 1, 1);

        // Halfway products on both sides of the normalization cutoff.
        a = power(0);
        a.fraction[40] = 1;
        b = a;
        check(64'hffffffff3f801000, 1, 1, 1, 1, 1);
        b.fraction[41] = 1;
        check(64'hffffffff3f802002, 1, 1, 1, 1, 1);
        a.fraction[51:29] = 23'h400002;
        b.fraction[51:29] = 23'h400000;
        check(64'hffffffff40100002, 1, 1, 1, 1, 1);
        a.fraction[51:29] = 23'h400006;
        check(64'hffffffff40100004, 1, 1, 1, 1, 1);

        // (1 + 2^-23)(2 - 2^-22) rounds across the exponent boundary.
        a.fraction[51:29] = 1;
        b.fraction[51:29] = 23'h7ffffe;
        check(64'hffffffff40000000, 1, 1, 1, 1, 1);
        // A product just above half an ulp moves the larger addend
        // one place in either direction. At gap 26 it only sets NX.
        a = power(0);
        a.fraction[29] = 1;
        b = a;
        c = power(24);
        c.fraction[51] = 1;
        check(64'hffffffff4bc00001, 1, 1, 1, 1, 1);
        c.sign_bit = 1;
        check(64'hffffffffcbbfffff, 1, 1, 1, 1, 1);
        c.exponent = 26;
        check(64'hffffffffccc00000, 1, 1, 1, 1, 1);
        // Both rounding directions tie at an even addend or move
        // an odd one by one place. Reducing the gap makes it exact.
        a = power(0);
        b = a;
        c.exponent = 24;
        check(64'hffffffffcbc00000, 1, 1, 1, 1, 1);
        c.fraction[29] = 1;
        check(64'hffffffffcbc00000, 1, 1, 1, 1, 1);
        c.sign_bit = 0;
        check(64'hffffffff4bc00002, 1, 1, 1, 1, 1);
        c.exponent = 23;
        check(64'hffffffff4b400002, 0, 1, 1, 1, 1);
        c = '0;
        c.zero = 1;
        a = power(126);
        b = power(0);
        check(64'hffffffff7e800000, 0, 1, 0, 0, 1);

        multiply = 0;
        a = power(0);
        b = power(0);
        c = power(-24);
        check(64'hffffffff3f800000, 1, 1, 1, 1, 1); // halfway above 1
        a.fraction[29] = 1;
        check(64'hffffffff3f800002, 1, 1, 1, 1, 1); // halfway above the next float

        // Equal operands cancel to +0. The nearest float below
        // one places the first significant bit 24 positions down.
        a = power(0);
        c = power(0, 1);
        check(64'hffffffff00000000, 0, 1, 1, 1, 1);
        c = power(-1, 1);
        c.fraction[51:29] = '1;
        check(64'hffffffff33800000, 0, 1, 0, 1, 1);
        a = power(-1);
        a.fraction[51:29] = '1;
        c = power(0, 1);
        check(64'hffffffffb3800000, 0, 1, 0, 1, 1);

        // Each difference sits halfway below 1.25 or its neighbor.
        a = power(0);
        a.fraction[51:50] = 2'b11;
        c = power(-1, 1);
        c.fraction[29] = 1;
        check(64'hffffffff3fa00000, 1, 1, 1, 1, 1);
        c.fraction[30] = 1;
        check(64'hffffffff3f9ffffe, 1, 1, 1, 1, 1);

        // The same cancellation reaches the least normal value
        // at exponent -102 and a subnormal one step below that.
        a = power(-102);
        c = power(-103, 1);
        c.fraction[51:29] = '1;
        check(64'hffffffff00800000, 0, 1, 0, 1, 1);
        a = power(-103);
        c = power(-104, 1);
        c.fraction[51:29] = '1;
        check('0, 0, 0);

        // Immediately below one the spacing halves. Exercise both ties,
        // an exact result between them and the reversed subtraction.
        a = power(0);
        c = power(-25, 1);
        check(64'hffffffff3f800000, 1, 1, 1, 1, 1);
        c = power(-24, 1);
        check(64'hffffffff3f7fffff, 0, 1, 1, 1, 1);
        c.fraction[51] = 1;
        check(64'hffffffff3f7ffffe, 1, 1, 1, 1, 1);
        a = power(-2);
        c = power(0, 1);
        check(64'hffffffffbf400000, 0, 1, 1, 1, 1);

        // Crossing the last quarter bit changes an exact tie into a
        // round up. Test saturation of the shift with a far addend.
        a = power(0);
        c = power(-24);
        c.fraction[29] = 1;
        check(64'hffffffff3f800001, 1, 1, 1, 1, 1);
        a = power(-100);
        c = power(0);
        check(64'hffffffff3f800000, 1, 1, 1, 1, 1);
        a = '0;
        a.zero = 1;
        check(64'hffffffff3f800000, 0, 1, 1, 1, 1);

        // A rounding carry and a significand carry both raise the exponent.
        a = power(0);
        a.fraction[51:29] = '1;
        c = power(-24);
        check(64'hffffffff40000000, 1, 1, 1, 1, 1);
        a = power(0);
        a.fraction[51] = 1;
        c = a;
        check(64'hffffffff40400000, 0, 1, 1, 1, 1);

        single_precision = 0;
        a = power(0);
        c = power(-53);
        check(64'h3ff0000000000000, 1, 1, 0, 1);
        a.fraction[0] = 1;
        check(64'h3ff0000000000002, 1, 1, 0, 1);
        c = power(-500, 1);
        check(64'h3ff0000000000001, 1, 1, 0, 1); // jam a small negative tail
        a = power(0);
        c = power(-53, 1);
        check(64'h3fefffffffffffff, 0, 1, 0, 1);
        c = power(0, 1);
        check(0, 0);
        a = '0;
        a.zero = 1;
        a.sign_bit = 1;
        c = a;
        check(64'h8000000000000000, 0); // -0 plus -0

        multiply = 1;
        a = power(0);
        b = power(1);
        check('0, 0, 0); // double multiplication
        single_precision = 1;
        a = power(126);
        check('0, 0, 0); // top exponent can round to infinity
        a = power(-126);
        b = power(-1);
        check('0, 0, 0); // tiny product
        b = power(100);
        a.subnormal = 1;
        a.fraction = 1 << 51;
        check('0, 0, 0);
        $display("PASS forge_fast");
        $finish;
    end
endmodule
