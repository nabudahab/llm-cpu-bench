`timescale 1ns/1ps
`include "forge_fp_pkg.vh"

// Exercise the wide adder and product shortcut in both output formats.
// Check the selection cycle, RNE ties, discarded tails of both signs,
// signed zero and fallback to full alignment or normalization.
// Run: make sim configs/forge.toml BENCH=forge_double_tb
module forge_double_tb;
    import forge_fp_pkg::*;

    localparam logic [105:0] P_ONE = 106'd1 << 104;
    localparam logic [52:0] C_ONE = 53'd1 << 52;
    localparam logic [105:0] HALF_ULP = 106'd1 << 51; // half the binary64 spacing at 1
    logic clk = 0;
    logic [105:0] product;
    logic normalized;
    logic single_precision = 0;
    logic [52:0] fraction_c;
    logic sign_product;
    logic sign_c;
    logic larger_c;
    exponent_t exponent;
    logic [6:0] distance;
    logic use_product = 0;
    logic product_next;
    logic usable_next;
    logic [63:0] result;
    logic inexact;
    forge_double dut (.*);
    always #5 clk = !clk;

    task automatic check(input logic [63:0] expected, input logic nx, input logic valid = 1);
        logic usable;
        repeat (2) @(negedge clk);
        usable = usable_next;
        @(negedge clk);
        assert (usable === valid && (!valid || (result === expected && inexact === nx)))
        else begin
            $fatal(1, "Expected %h NX=%b usable=%b, got %h NX=%b usable=%b",
                expected, nx, valid, result, inexact, usable);
        end
    endtask

    task automatic check_product(input logic [63:0] expected, input logic nx);
        #1;
        assert (product_next);
        use_product = 1;
        @(negedge clk);
        use_product = 0;
        assert ({result, inexact} === {expected, nx});
    endtask

    initial begin
        normalized = 1;
        product = P_ONE;
        fraction_c = C_ONE;
        exponent = 0;
        sign_product = 0;
        sign_c = 0;
        larger_c = 0;
        distance = 0;
        check(64'h4000000000000000, 0); // 1 + 1
        sign_c = 1;
        sign_product = 1;
        check(64'hc000000000000000, 0);
        sign_product = 0;
        check(0, 0);
        product = P_ONE | (106'd1 << 99);
        check(64'h3fa0000000000000, 0); // 2^-5 after cancellation
        product = P_ONE | (106'd1 << 98);
        check(0, 0, 0); // 2^-6
        product = P_ONE;
        fraction_c = C_ONE | (53'd1 << 51);
        check(64'hbfe0000000000000, 0); // 1 - 1.5

        product = 0;
        fraction_c = 0;
        sign_product = 1;
        check(64'h8000000000000000, 0);
        sign_product = 0;
        sign_c = 0;
        product = P_ONE | HALF_ULP;
        check(64'h3ff0000000000000, 1);
        product[0] = 1;
        check(64'h3ff0000000000001, 1); // bit below sticky breaks the tie
        product = P_ONE | (3 * HALF_ULP);
        check(64'h3ff0000000000002, 1);
        product = (P_ONE << 1) - HALF_ULP;
        check(64'h4000000000000000, 1); // carry into exponent

        product = P_ONE;
        fraction_c = C_ONE;
        distance = 9;
        check(64'h3ff0080000000000, 0);
        fraction_c[0] = 1;
        product[0] = 1;
        check(64'h3ff0080000000000, 1);
        distance = 10;
        check(0, 0, 0); // adjacent to an exact result with two discarded tails
        product[47] = 1;
        check(64'h3ff0040000000000, 1); // clear of the rounding boundaries
        sign_c = 1;
        check(64'h3feff80000000000, 1);
        sign_c = 0;

        // At a much wider gap, the sign of C can only break an exact tie.
        product = P_ONE | HALF_ULP;
        distance = 105;
        #1;
        assert (!product_next);
        distance = 106;
        check_product(64'h3ff0000000000001, 1);
        sign_c = 1;
        check_product(64'h3ff0000000000000, 1);
        fraction_c = 0;
        distance = 0;
        check_product(64'h3ff0000000000000, 1);
        product = P_ONE << 1;
        check_product(64'h4000000000000000, 0);
        sign_c = 0;
        product = P_ONE | 1;

        fraction_c = C_ONE;
        larger_c = 1;
        distance = 53;
        check(64'h3ff0000000000001, 1);
        sign_product = 1;
        distance = 110;
        check(64'h3ff0000000000000, 1); // tiny negative tail

        exponent = 1021;
        check(0, 0, 0);
        exponent = -1018;
        check(0, 0, 0);
        exponent = 0;
        normalized = 0;
        check(0, 0, 0);

        // Binary32 uses the upper 24 places of the same product.
        single_precision = 1;
        normalized = 1;
        distance = 0;
        larger_c = 0;
        fraction_c = 0;
        sign_product = 0;
        product = P_ONE | (106'd1 << 80);
        check_product(64'hffffffff3f800000, 1);
        check(64'hffffffff3f800000, 1);
        product[81] = 1;
        check_product(64'hffffffff3f800002, 1);
        product[81] = 0;
        product[0] = 1;
        check_product(64'hffffffff3f800001, 1);
        check(64'hffffffff3f800001, 1);

        product = P_ONE;
        sign_c = 1;
        fraction_c = C_ONE;
        distance = 1;
        check(64'hffffffff3f000000, 0); // 1 - 1/2
        exponent = -122;
        check(0, 0, 0);
        exponent = 0;
        sign_product = 1;
        product = 0;
        fraction_c = 0;
        check(64'hffffffff80000000, 0); // -0 + -0

        $display("PASS forge_double");
        $finish;
    end
endmodule
