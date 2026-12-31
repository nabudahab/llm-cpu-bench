`ifndef NOVA_MUL_SV
`define NOVA_MUL_SV
`include "nova_pkg.vh"

// 2-cycle pipelined 32x32 -> 64-bit signed/unsigned multiplier (MUL, MULH, MULHSU, MULHU).
// Decomposed into four 17x17 signed sub-products so Vivado maps cleanly to DSP48E1 slices
// with internal pipeline registers for >250 MHz timing on Artix-7.
module nova_mul (
    input  logic                  clk,
    input  logic                  n_rst,
    input  logic                  valid_in,
    input  nova_pkg::nova_mul_op_t op_in,
    input  logic [31:0]           op_a,
    input  logic [31:0]           op_b,
    output logic                  valid_out,
    output logic [31:0]           result
);
    import nova_pkg::*;

    logic a_signed;
    logic b_signed;
    assign a_signed = (op_in == NMUL_HSS) || (op_in == NMUL_HSU);
    assign b_signed = (op_in == NMUL_HSS);

    // Split 33-bit signed operands into 16-bit unsigned low + 17-bit signed high.
    logic signed [16:0] a_lo;
    logic signed [16:0] a_hi;
    logic signed [16:0] b_lo;
    logic signed [16:0] b_hi;

    assign a_lo = $signed({1'b0, op_a[15:0]});
    assign a_hi = $signed({a_signed ? op_a[31] : 1'b0, op_a[31:16]});
    assign b_lo = $signed({1'b0, op_b[15:0]});
    assign b_hi = $signed({b_signed ? op_b[31] : 1'b0, op_b[31:16]});

    // Stage 1: registered DSP48E1 partial products (17x17 -> 34-bit signed).
    logic               s1_valid;
    nova_mul_op_t       s1_op;
    logic signed [33:0] p_ll;
    logic signed [33:0] p_lh;
    logic signed [33:0] p_hl;
    logic signed [33:0] p_hh;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid <= 1'b0;
            s1_op    <= NMUL_LOW;
            p_ll     <= '0;
            p_lh     <= '0;
            p_hl     <= '0;
            p_hh     <= '0;
        end
        else begin
            s1_valid <= valid_in;
            if (valid_in) begin
                s1_op <= op_in;
                p_ll  <= a_lo * b_lo;
                p_lh  <= a_lo * b_hi;
                p_hl  <= a_hi * b_lo;
                p_hh  <= a_hi * b_hi;
            end
        end
    end

    // Stage 2: combine partial products and select low or high 32 bits.
    logic signed [65:0] prod;
    assign prod = {{32{p_ll[33]}}, p_ll} +
                  ({{16{p_lh[33]}}, p_lh, 16'd0}) +
                  ({{16{p_hl[33]}}, p_hl, 16'd0}) +
                  ({p_hh, 32'd0});

    assign valid_out = s1_valid;
    assign result    = (s1_op == NMUL_LOW) ? prod[31:0] : prod[63:32];
endmodule
`endif
