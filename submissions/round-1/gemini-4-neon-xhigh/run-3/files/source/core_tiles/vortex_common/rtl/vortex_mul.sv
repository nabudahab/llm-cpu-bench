`include "vortex_pkg.vh"

// 2-cycle pipelined 32x32->64 RV32M multiplier (1-cycle initiation interval).
// Uses explicit 17x17 signed/unsigned decomposition so Vivado maps cleanly to
// 4 DSP48E1 slices with internal MREG + PREG pipelining for 200+ MHz on Artix-7:
//   Stage 0->1: 4 partial products registered inside DSP48E1 M/P registers
//   Stage 1->2: 64-bit accumulation and half selection.
module vortex_mul (
    input  logic               clk,
    input  logic               n_rst,
    input  logic               in_valid,
    input  vortex_pkg::mul_op_t op,
    input  logic [31:0]        a,
    input  logic [31:0]        b,
    output logic               out_valid,
    output logic [31:0]        result
);
    import vortex_pkg::*;

    logic a_signed;
    logic b_signed;
    logic [16:0] a_lo;
    logic signed [16:0] a_hi;
    logic [16:0] b_lo;
    logic signed [16:0] b_hi;

    assign a_signed = (op == MUL_HIGH_SS) || (op == MUL_HIGH_SU);
    assign b_signed = (op == MUL_HIGH_SS);

    // Split 33-bit signed operand into unsigned low 16 bits and signed high 17 bits:
    //   X = (X_hi << 16) + X_lo, where X_lo in [0, 65535], X_hi = {sgn & X[31], X[31:16]}.
    assign a_lo = {1'b0, a[15:0]};
    assign a_hi = $signed({a_signed & a[31], a[31:16]});
    assign b_lo = {1'b0, b[15:0]};
    assign b_hi = $signed({b_signed & b[31], b[31:16]});

    // Stage 1: registered DSP48E1 partial products
    logic [31:0]        p_ll_r;
    logic signed [33:0] p_lh_r;
    logic signed [33:0] p_hl_r;
    logic signed [33:0] p_hh_r;
    logic               high_r;
    logic               v1_r;

    // Stage 2: final 64-bit result
    logic [31:0] res_r;
    logic        v2_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            v1_r   <= 1'b0;
            high_r <= 1'b0;
            p_ll_r <= '0;
            p_lh_r <= '0;
            p_hl_r <= '0;
            p_hh_r <= '0;
            v2_r   <= 1'b0;
            res_r  <= '0;
        end
        else begin
            v1_r <= in_valid;
            if (in_valid) begin
                high_r <= op != MUL_LOW;
                p_ll_r <= a[15:0] * b[15:0];
                p_lh_r <= $signed(a_lo) * b_hi;
                p_hl_r <= a_hi * $signed(b_lo);
                p_hh_r <= a_hi * b_hi;
            end

            v2_r <= v1_r;
            if (v1_r) begin
                logic signed [65:0] prod;
                prod = $signed({34'd0, p_ll_r}) +
                       ($signed({{16{p_lh_r[33]}}, p_lh_r, 16'd0})) +
                       ($signed({{16{p_hl_r[33]}}, p_hl_r, 16'd0})) +
                       ($signed({p_hh_r, 32'd0}));
                res_r <= high_r ? prod[63:32] : prod[31:0];
            end
        end
    end

    assign out_valid = v2_r;
    assign result    = res_r;
endmodule
