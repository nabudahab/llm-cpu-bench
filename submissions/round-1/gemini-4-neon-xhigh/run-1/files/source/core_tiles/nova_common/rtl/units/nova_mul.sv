`include "nova_pkg.vh"

// Two-cycle pipelined 32x32->64 integer and carry-less multiplier
// (MUL, MULH, MULHSU, MULHU, CLMUL, CLMULH, CLMULR).
// Integer multiply splits into 4 17x17 DSP48E1 partial products + 3:2 CSA final add;
// carry-less multiply splits into two 16-term 48-bit XOR halves in Stage 1 + final XOR in Stage 2.
module nova_mul #(
    parameter int TAG_W = 8
) (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              flush,
    input  logic              in_valid,
    input  nova_pkg::md_op_t  in_op,
    input  logic [31:0]       in_a,
    input  logic [31:0]       in_b,
    input  logic [TAG_W-1:0]  in_tag,
    output logic              out_valid,
    output logic [31:0]       out_result,
    output logic [TAG_W-1:0]  out_tag
);
    import nova_pkg::*;

    logic               a_signed;
    logic               b_signed;
    logic signed [16:0] a_lo;
    logic signed [16:0] a_hi;
    logic signed [16:0] b_lo;
    logic signed [16:0] b_hi;

    assign a_signed = (in_op == MD_MULH) || (in_op == MD_MULHSU);
    assign b_signed = (in_op == MD_MULH);

    assign a_lo = {1'b0, in_a[15:0]};
    assign a_hi = {a_signed ? in_a[31] : 1'b0, in_a[31:16]};
    assign b_lo = {1'b0, in_b[15:0]};
    assign b_hi = {b_signed ? in_b[31] : 1'b0, in_b[31:16]};

    // Split 32-term carry-less multiply into two 16-term 48-bit XOR halves (~3 LUT levels)
    logic [47:0] cl_lo_comb;
    logic [47:0] cl_hi_comb;
    always_comb begin
        cl_lo_comb = 48'd0;
        cl_hi_comb = 48'd0;
        for (int i = 0; i < 16; i++) begin
            if (in_b[i]) begin
                cl_lo_comb = cl_lo_comb ^ ({16'd0, in_a} << i);
            end
            if (in_b[16 + i]) begin
                cl_hi_comb = cl_hi_comb ^ ({16'd0, in_a} << i);
            end
        end
    end

    // Stage 1 registers: 4 signed 17x17 -> 34-bit partial products (4 DSP48E1s) + clmul halves
    logic               s1_valid;
    md_op_t             s1_op;
    logic [TAG_W-1:0]   s1_tag;
    logic [47:0]        s1_cl_lo;
    logic [47:0]        s1_cl_hi;
    (* use_dsp = "yes" *) logic signed [33:0] p_ll;
    (* use_dsp = "yes" *) logic signed [33:0] p_lh;
    (* use_dsp = "yes" *) logic signed [33:0] p_hl;
    (* use_dsp = "yes" *) logic signed [33:0] p_hh;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid <= 1'b0;
            s1_op    <= MD_MUL;
            s1_tag   <= '0;
        end
        else if (flush) begin
            s1_valid <= 1'b0;
        end
        else begin
            s1_valid <= in_valid;
            s1_op    <= in_op;
            s1_tag   <= in_tag;
        end
    end

    // No async reset or CE on DSP product / clmul registers so Vivado packs DSP48E1 PREG cleanly.
    always_ff @(posedge clk) begin
        p_ll     <= a_lo * b_lo;
        p_lh     <= a_lo * b_hi;
        p_hl     <= a_hi * b_lo;
        p_hh     <= a_hi * b_hi;
        s1_cl_lo <= cl_lo_comb;
        s1_cl_hi <= cl_hi_comb;
    end

    // Stage 2: 3:2 CSA + single 48-bit carry-propagate add for integer multiply
    logic [47:0] t0;
    logic [47:0] t1;
    logic [47:0] t2;
    logic [47:0] csa_s;
    logic [47:0] csa_maj;
    logic [47:0] csa_c;
    logic [47:0] hi_sum;
    logic [63:0] full_prod;
    logic [63:0] cl_full;

    // p_ll = unsigned 16x16 <= 0xfffe_0001 (bits [33:32] always 0); p_hh << 16 occupies [47:16]
    assign t0        = {p_hh[31:0], p_ll[31:16]};
    assign t1        = {{14{p_lh[33]}}, p_lh};
    assign t2        = {{14{p_hl[33]}}, p_hl};
    assign csa_s     = t0 ^ t1 ^ t2;
    assign csa_maj   = (t0 & t1) | (t0 & t2) | (t1 & t2);
    assign csa_c     = {csa_maj[46:0], 1'b0};
    assign hi_sum    = csa_s + csa_c;
    assign full_prod = {hi_sum, p_ll[15:0]};
    assign cl_full   = {16'd0, s1_cl_lo} ^ {s1_cl_hi, 16'd0};

    logic [31:0] res_mux;
    always_comb begin
        case (s1_op)
            MD_MUL:    res_mux = full_prod[31:0];
            MD_CLMUL:  res_mux = cl_full[31:0];
            MD_CLMULH: res_mux = cl_full[63:32];
            MD_CLMULR: res_mux = cl_full[62:31];
            default:   res_mux = full_prod[63:32];
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            out_valid  <= 1'b0;
            out_result <= 32'd0;
            out_tag    <= '0;
        end
        else if (flush) begin
            out_valid <= 1'b0;
        end
        else begin
            out_valid  <= s1_valid;
            out_result <= res_mux;
            out_tag    <= s1_tag;
        end
    end
endmodule
