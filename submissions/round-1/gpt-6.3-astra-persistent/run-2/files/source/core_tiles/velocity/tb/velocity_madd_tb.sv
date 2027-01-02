`include "velocity_float_pkg.vh"

// Send three consecutive normalized triples to the fused pipeline.
// Check exact products, cancellation signs and the leading bit of a
// small difference before rounding.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_madd_tb
module velocity_madd_tb;
    import velocity_float_pkg::*;
    logic clk = 0;
    logic n_rst = 0;
    localparam significand_t UNIT = 53'd1 << 52;
    localparam logic [55:0] NORMAL = 56'd1 << 55;
    logic valid = 0;
    control_t op = '0;
    number_t x = '0;
    number_t y = '0;
    number_t z = '0;
    logic done;
    logic [105:0] product;
    normalized_t result;

    velocity_madd dut (.*);
    always #5 clk = !clk;

    function automatic number_t finite_number(
        input significand_t sig, input exponent_t exp, input logic sign
    );
        number_t term;
        term = '0;
        term.sign = sign;
        term.exp = exp;
        term.sig = sig;
        return term;
    endfunction

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        op.wide = 1;
        valid = 1;
        // 1.5 * 1.5 - 2 = 0.25 exactly.
        x = finite_number(UNIT + (UNIT >> 1), 0, 0);
        y = x;
        z = finite_number(UNIT, 1, 1);
        op.rd = 1;
        @(negedge clk);
        // 1 * 1 - 1 is +0 under RNE and -0 under RDN.
        x = finite_number(UNIT, 0, 0);
        y = x;
        z = finite_number(UNIT, 0, 1);
        op.rd = 2;
        @(negedge clk);
        op.rd = 3;
        op.rm = RDN;
        @(negedge clk);
        valid = 0;
        @(negedge clk);
        assert (product == (106'd9 << 102)); // units at bit 104
        repeat (4) begin
            assert (!done);
            @(negedge clk);
        end
        assert (!done);
        @(negedge clk);
        assert (done && result.op.rd == 1 && !result.sign);
        assert (result.exp == -2 && result.fraction == NORMAL);
        @(negedge clk);
        assert (done && result.op.rd == 2 && !result.sign && result.fraction == 0);
        @(negedge clk);
        assert (done && result.op.rd == 3 && result.sign && result.fraction == 0);
        @(negedge clk);
        assert (!done);
        $display("PASS velocity_madd_tb");
        $finish;
    end
endmodule
