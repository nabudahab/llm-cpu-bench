`include "riscv_pkg.vh"

// Four signed partial products share a clk with the core. Memory captures
// the execute operands on advance. While memory waits, the operands
// stay in place and older partials drain through response. Low is
// available in memory. High follows in response. Pipeline validity
// lives in the core.
module swift_product (
    input logic clk,
    input logic advance,
    input riscv_pkg::word_t a,
    input riscv_pkg::word_t b,
    input logic [1:0] operation,
    output riscv_pkg::word_t low,
    output riscv_pkg::word_t high
);
    logic signed [16:0] al;
    logic signed [16:0] ah;
    logic signed [16:0] bl;
    logic signed [16:0] bh;
    logic signed [33:0] low_low;
    logic signed [33:0] high_low;
    logic signed [33:0] low_high;
    logic signed [33:0] ll;
    logic signed [33:0] hl;
    logic signed [33:0] lh;
    logic signed [33:0] hh;
    logic [15:0] sums;
    logic [14:0] carries;
    logic signed [34:0] cross_sum;
    logic [63:0] product;

    // Low digits are unsigned. MULH sign-extends both high digits,
    // MULHSU just rs1. The low word is independent of these sign bits.
    always_ff @(posedge clk) begin
        if (advance) begin
            al <= {1'b0, a[15:0]};
            bl <= {1'b0, b[15:0]};
            ah <= {operation != 2'b11 && a[31], a[31:16]};
            bh <= {operation == 2'b01 && b[31], b[31:16]};
        end
        ll <= low_low;
        hl <= high_low;
        lh <= low_high;
        hh <= ah * bh;
    end

    // The low word needs only a 16-bit sum. Forward it before the
    // full signed cross term and the carry into the high word are ready.
    assign low_low = al * bl;
    assign high_low = ah * bl;
    assign low_high = al * bh;
    assign low[15:0] = low_low[15:0];
    // Compress three partial products in LUTs. A single carry chain after
    // this step keeps the low word off a second DSP's adder path.
    assign sums = low_low[31:16] ^ high_low[15:0] ^ low_high[15:0];
    assign carries = (low_low[30:16] & high_low[14:0]) |
        (low_low[30:16] & low_high[14:0]) | (high_low[14:0] & low_high[14:0]);
    assign low[31:16] = sums + {carries, 1'b0};

    assign cross_sum = hl + lh;
    assign product = {hh[31:0], ll[31:0]} + {{13{cross_sum[34]}}, cross_sum, 16'b0};
    assign high = product[63:32];
endmodule
