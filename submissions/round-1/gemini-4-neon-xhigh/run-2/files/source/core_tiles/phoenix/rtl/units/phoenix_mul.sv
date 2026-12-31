`ifndef PHOENIX_MUL_SV
`define PHOENIX_MUL_SV
`include "phoenix_pkg.vh"

// Two-cycle (REG_INPUT=0) or three-cycle (REG_INPUT=1, DSP48E1 AREG/BREG)
// fully pipelined RV32M multiplier structured for Series-7 DSP48E1.
module phoenix_mul #(
    parameter int TAG_W     = 8,
    parameter bit REG_INPUT = 1'b0
) (
    input  logic                   clk,
    input  logic                   n_rst,
    input  logic                   flush,
    input  logic                   valid_in,
    input  phoenix_pkg::mul_op_t   op_in,
    input  logic [31:0]            a_in,
    input  logic [31:0]            b_in,
    input  logic [TAG_W-1:0]       tag_in,
    output logic                   valid_out,
    output logic [31:0]            result_out,
    output logic [TAG_W-1:0]       tag_out
);
    import phoenix_pkg::*;

    logic a_signed;
    logic b_signed;
    assign a_signed = (op_in == MUL_MULH || op_in == MUL_MULHSU);
    assign b_signed = (op_in == MUL_MULH);

    // Split into unsigned 16-bit low limb and signed 17-bit high limb.
    logic [16:0]        a_lo_c;
    logic signed [16:0] a_hi_c;
    logic [16:0]        b_lo_c;
    logic signed [16:0] b_hi_c;

    assign a_lo_c = {1'b0, a_in[15:0]};
    assign a_hi_c = {a_signed & a_in[31], a_in[31:16]};
    assign b_lo_c = {1'b0, b_in[15:0]};
    assign b_hi_c = {b_signed & b_in[31], b_in[31:16]};

    logic               m_valid;
    logic               m_high;
    logic [TAG_W-1:0]   m_tag;
    logic [16:0]        a_lo;
    logic signed [16:0] a_hi;
    logic [16:0]        b_lo;
    logic signed [16:0] b_hi;

    if (REG_INPUT) begin : gen_reg_in
        logic               s0_valid;
        logic               s0_high;
        logic [TAG_W-1:0]   s0_tag;
        logic [16:0]        s0_a_lo;
        logic signed [16:0] s0_a_hi;
        logic [16:0]        s0_b_lo;
        logic signed [16:0] s0_b_hi;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                s0_valid <= 1'b0;
                s0_high  <= 1'b0;
                s0_tag   <= '0;
                s0_a_lo  <= '0;
                s0_a_hi  <= '0;
                s0_b_lo  <= '0;
                s0_b_hi  <= '0;
            end
            else begin
                s0_valid <= valid_in && !flush;
                s0_high  <= (op_in != MUL_MUL);
                s0_tag   <= tag_in;
                // Async reset keeps s0_* as local Slice FFs beside the RF/bypass
                // while p_ll..p_hh still absorb into DSP48E1 MREGs.
                s0_a_lo  <= a_lo_c;
                s0_a_hi  <= a_hi_c;
                s0_b_lo  <= b_lo_c;
                s0_b_hi  <= b_hi_c;
            end
        end

        assign m_valid = s0_valid;
        assign m_high  = s0_high;
        assign m_tag   = s0_tag;
        assign a_lo    = s0_a_lo;
        assign a_hi    = s0_a_hi;
        assign b_lo    = s0_b_lo;
        assign b_hi    = s0_b_hi;
    end
    else begin : gen_comb_in
        assign m_valid = valid_in;
        assign m_high  = (op_in != MUL_MUL);
        assign m_tag   = tag_in;
        assign a_lo    = a_lo_c;
        assign a_hi    = a_hi_c;
        assign b_lo    = b_lo_c;
        assign b_hi    = b_hi_c;
    end

    // Stage 1 registered partial products (4x DSP48E1 MREG).
    logic               s1_valid;
    logic               s1_high;
    logic [TAG_W-1:0]   s1_tag;
    logic signed [33:0] p_ll;
    logic signed [33:0] p_lh;
    logic signed [33:0] p_hl;
    logic signed [33:0] p_hh;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid <= 1'b0;
            s1_high  <= 1'b0;
            s1_tag   <= '0;
        end
        else begin
            s1_valid <= m_valid && !flush;
            s1_high  <= m_high;
            s1_tag   <= m_tag;
        end
    end

    // Datapath partial products have no async reset so Vivado absorbs them into DSP48E1 MREG.
    always_ff @(posedge clk) begin
        p_ll <= $signed(a_lo) * $signed(b_lo);
        p_lh <= $signed(a_lo) * b_hi;
        p_hl <= a_hi * $signed(b_lo);
        p_hh <= a_hi * b_hi;
    end

    // Stage 2: combine partial products and register output.
    logic signed [65:0] product;
    assign product = {{32{p_ll[33]}}, p_ll} +
                     ({{32{p_lh[33]}}, p_lh} << 16) +
                     ({{32{p_hl[33]}}, p_hl} << 16) +
                     ({{32{p_hh[33]}}, p_hh} << 32);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            valid_out  <= 1'b0;
            result_out <= '0;
            tag_out    <= '0;
        end
        else begin
            valid_out  <= s1_valid && !flush;
            result_out <= s1_high ? product[63:32] : product[31:0];
            tag_out    <= s1_tag;
        end
    end
endmodule
`endif
