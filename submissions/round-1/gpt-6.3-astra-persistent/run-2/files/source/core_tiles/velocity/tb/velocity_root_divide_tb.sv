`include "velocity_float_pkg.vh"

// Compare both divider radices at both precisions. Use exact powers
// and normalized fractions to check exponent correction, digit count
// and sticky bits, including a square root with an odd exponent.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_root_divide_tb
module velocity_root_divide_tb;
    import velocity_float_pkg::*;
    logic clk = 0;
    logic n_rst = 0;
    localparam significand_t UNIT = 53'd1 << 52;
    localparam logic [55:0] NORMAL = 56'd1 << 55;
    logic start = 0;
    logic square_root;
    control_t op = '0;
    exponent_t ax;
    exponent_t bx;
    significand_t a;
    significand_t b;
    logic [1:0] done;
    normalized_t result[2];

    // Trial zero uses two-bit digits. Trial one divides three bits at a time.
    for (genvar i = 0; i < 2; i++) begin : trials
        velocity_root_divide #(.RADIX8(i != 0)) dut (
            .done(done[i]), .result(result[i]), .*
        );
    end
    always #5 clk = !clk;

    task automatic check(input exponent_t exponent, input logic [55:0] fraction, input logic exact);
        int length;
        start = 1;
        @(negedge clk);
        start = 0;
        for (int step = 1; step <= (op.wide ? 28 : 13); step++) begin
            @(negedge clk);
            for (int i = 0; i < 2; i++) begin
                // Generate 55 or 26 bits, rounded up to a whole digit.
                if (i == 1 && !square_root) begin
                    length = op.wide ? 19 : 9;
                end
                else begin
                    length = op.wide ? 28 : 13;
                end
                assert (done[i] == (step == length));
                if (done[i]) begin
                    assert (result[i].op == op && result[i].exp == exponent);
                    if (exact) begin
                        assert (result[i].fraction == fraction);
                    end
                    else begin
                        assert (result[i].fraction[55:52] == fraction[55:52] && result[i].fraction[0]);
                    end
                end
            end
        end
    endtask

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        for (int wide = 0; wide <= 1; wide++) begin
            op.wide = wide != 0;
            square_root = 0;
            ax = -3;
            bx = 2;
            a = UNIT + (UNIT >> 1);
            b = UNIT;
            check(-5, NORMAL + (NORMAL >> 1), 1);
            // A quotient of two thirds normalizes to 1.0101... in binary.
            a = UNIT;
            b = UNIT + (UNIT >> 1);
            check(-6, 56'ha0_0000_0000_0000, 0);
            square_root = 1;
            ax = 1;
            a = UNIT + (UNIT >> 3); // sqrt(1.125 * 2) = 1.5
            check(0, NORMAL + (NORMAL >> 1), 1);
            ax = -4;
            a = UNIT;
            check(-2, NORMAL, 1);
        end
        $display("PASS velocity_root_divide_tb");
        $finish;
    end
endmodule
