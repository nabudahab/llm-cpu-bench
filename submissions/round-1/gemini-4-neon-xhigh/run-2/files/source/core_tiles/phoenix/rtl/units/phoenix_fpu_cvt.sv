`ifndef PHOENIX_FPU_CVT_SV
`define PHOENIX_FPU_CVT_SV
`include "phoenix_pkg.vh"
`include "phoenix_fpu_pkg.vh"

// Four-cycle pipelined FP conversion and Zfa round unit:
// FCVT.{W,WU}.{S,D}, FCVT.{S,D}.{W,WU}, FCVT.S.D, FCVT.D.S,
// Zfa FROUND.{S,D}, FROUNDNX.{S,D}, FCVTMOD.W.D.
// Stage 0 unpacks FP and computes int->FP CLZ; Stage 1 runs the 55-bit right-shifter
// and int->FP left-shift; Stage 2 computes rounding sums and left-shift;
// Stage 3 runs overflow/exponent checks, sign negation, and final pack.
module phoenix_fpu_cvt #(
    parameter int TAG_W = 8
) (
    input  logic                  clk,
    input  logic                  n_rst,
    input  logic                  flush,
    input  logic                  valid_in,
    input  phoenix_pkg::fpu_op_t  op_in,
    input  phoenix_pkg::fpu_sub_t sub_in,
    input  logic                  is_double_in,
    input  logic [2:0]            rm_in,
    input  logic [63:0]           a_in,      // FP rs1 or int rs1 in [31:0]
    input  logic [TAG_W-1:0]      tag_in,
    output logic                  valid_out,
    output logic [63:0]           result_out,
    output logic [4:0]            fflags_out,
    output logic [TAG_W-1:0]      tag_out
);
    import phoenix_pkg::*;
    import phoenix_fpu_pkg::*;

    // Shared 55-bit logarithmic right-shifter with exact sticky accumulation.
    function automatic logic [55:0] rshift55_sticky(
        input logic [54:0] in55,
        input logic [5:0]  sh
    );
        logic [54:0] v;
        logic        s;
        v = in55;
        s = 1'b0;
        if (sh[0]) begin s |= v[0];       v = {1'b0,  v[54:1]};  end
        if (sh[1]) begin s |= |v[1:0];    v = {2'b0,  v[54:2]};  end
        if (sh[2]) begin s |= |v[3:0];    v = {4'b0,  v[54:4]};  end
        if (sh[3]) begin s |= |v[7:0];    v = {8'b0,  v[54:8]};  end
        if (sh[4]) begin s |= |v[15:0];   v = {16'b0, v[54:16]}; end
        if (sh[5]) begin s |= |v[31:0];   v = {32'b0, v[54:32]}; end
        return {v, s};
    endfunction

    // =========================================================================
    // Stage 0a -> Stage 0b: Pre-unpack FP + Int-to-FP CLZ, then Normalize FP
    // =========================================================================
    logic               src_double_0;
    fp_preunpack_t      pre_0;
    logic               i2f_sign_0;
    logic [31:0]        i2f_mag_0;
    logic               i2f_zero_0;
    logic [5:0]         i2f_lz_0;
    logic signed [13:0] i2f_exp_0;

    always_comb begin
        logic is_signed_i2f_0;

        if (op_in == FPU_FCVT_S_D) begin
            src_double_0 = 1'b1;
        end
        else if (op_in == FPU_FCVT_D_S) begin
            src_double_0 = 1'b0;
        end
        else begin
            src_double_0 = is_double_in;
        end

        pre_0 = fp_preunpack(a_in, src_double_0);

        is_signed_i2f_0 = (op_in == FPU_FCVT_F_W);
        i2f_sign_0      = is_signed_i2f_0 && a_in[31];
        i2f_mag_0       = i2f_sign_0 ? (~a_in[31:0] + 32'd1) : a_in[31:0];
        i2f_zero_0      = (i2f_mag_0 == 32'd0);
        i2f_lz_0        = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (i2f_mag_0[i]) begin
                i2f_lz_0 = 6'(31 - i);
            end
        end
        i2f_exp_0 = 14'sd31 - 14'($signed({8'b0, i2f_lz_0}));
    end

    // Stage 0a pipeline registers (separates subnormal CLZ from 53-bit shift)
    logic               s0a_valid;
    fpu_op_t            s0a_op;
    fpu_sub_t           s0a_sub;
    logic               s0a_double;
    logic [2:0]         s0a_rm;
    fp_preunpack_t      s0a_pre;
    logic               s0a_i2f_sign;
    logic               s0a_i2f_zero;
    logic [31:0]        s0a_i2f_mag;
    logic [4:0]         s0a_i2f_lz;
    logic signed [13:0] s0a_i2f_exp;
    logic [TAG_W-1:0]   s0a_tag;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0a_valid <= 1'b0;
        end
        else begin
            s0a_valid <= valid_in && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s0a_op       <= op_in;
        s0a_sub      <= sub_in;
        s0a_double   <= is_double_in;
        s0a_rm       <= rm_in;
        s0a_pre      <= pre_0;
        s0a_i2f_sign <= i2f_sign_0;
        s0a_i2f_zero <= i2f_zero_0;
        s0a_i2f_mag  <= i2f_mag_0;
        s0a_i2f_lz   <= i2f_lz_0[4:0];
        s0a_i2f_exp  <= i2f_exp_0;
        s0a_tag      <= tag_in;
    end

    fp_unpacked_t u_0b;
    assign u_0b = fp_finish_unpack(s0a_pre);

    // Stage 0b pipeline registers (separates subnormal shift from 55-bit right-shift)
    logic               s0b_valid;
    fpu_op_t            s0b_op;
    fpu_sub_t           s0b_sub;
    logic               s0b_double;
    logic [2:0]         s0b_rm;
    fp_unpacked_t       s0b_u;
    logic               s0b_i2f_sign;
    logic               s0b_i2f_zero;
    logic [31:0]        s0b_i2f_mag;
    logic [4:0]         s0b_i2f_lz;
    logic signed [13:0] s0b_i2f_exp;
    logic [TAG_W-1:0]   s0b_tag;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0b_valid <= 1'b0;
        end
        else begin
            s0b_valid <= s0a_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s0b_op       <= s0a_op;
        s0b_sub      <= s0a_sub;
        s0b_double   <= s0a_double;
        s0b_rm       <= s0a_rm;
        s0b_u        <= u_0b;
        s0b_i2f_sign <= s0a_i2f_sign;
        s0b_i2f_zero <= s0a_i2f_zero;
        s0b_i2f_mag  <= s0a_i2f_mag;
        s0b_i2f_lz   <= s0a_i2f_lz;
        s0b_i2f_exp  <= s0a_i2f_exp;
        s0b_tag      <= s0a_tag;
    end

    // =========================================================================
    // Stage 1: Int-to-FP Shift & 55-bit Right-Shift
    // =========================================================================
    logic [31:0] i2f_norm_1;
    logic [5:0]  rsh_amt_1;
    logic [55:0] rsh_out_1;

    always_comb begin
        i2f_norm_1 = s0b_i2f_mag << s0b_i2f_lz;

        if (s0b_op == FPU_FCVT_S_D) begin
            if (s0b_u.exp >= -14'sd126) begin
                rsh_amt_1 = 6'd0;
            end
            else if (s0b_u.exp <= -14'sd181) begin
                rsh_amt_1 = 6'd55;
            end
            else begin
                rsh_amt_1 = 6'(-14'sd126 - s0b_u.exp);
            end
        end
        else if (s0b_u.exp < -14'sd2) begin
            rsh_amt_1 = 6'd55;
        end
        else if (s0b_u.exp >= 14'sd52) begin
            rsh_amt_1 = 6'd0;
        end
        else begin
            rsh_amt_1 = 6'(14'sd52 - s0b_u.exp);
        end
        rsh_out_1 = rshift55_sticky({s0b_u.mant, 2'b00}, rsh_amt_1);
    end

    // Stage 2 pipeline registers
    logic               s1_valid;
    fpu_op_t            s1_op;
    fpu_sub_t           s1_sub;
    logic               s1_double;
    logic [2:0]         s1_rm;
    fp_unpacked_t       s1_u;
    logic               s1_i2f_sign;
    logic               s1_i2f_zero;
    logic [31:0]        s1_i2f_norm;
    logic signed [13:0] s1_i2f_exp;
    logic [5:0]         s1_rsh_amt;
    logic [52:0]        s1_rsh_int53;
    logic               s1_rsh_g;
    logic               s1_rsh_r;
    logic               s1_rsh_s;
    logic [TAG_W-1:0]   s1_tag;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid <= 1'b0;
        end
        else begin
            s1_valid <= s0b_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s1_op        <= s0b_op;
        s1_sub       <= s0b_sub;
        s1_double    <= s0b_double;
        s1_rm        <= s0b_rm;
        s1_u         <= s0b_u;
        s1_i2f_sign  <= s0b_i2f_sign;
        s1_i2f_zero  <= s0b_i2f_zero;
        s1_i2f_norm  <= i2f_norm_1;
        s1_i2f_exp   <= s0b_i2f_exp;
        s1_rsh_amt   <= rsh_amt_1;
        s1_rsh_int53 <= rsh_out_1[55:3];
        s1_rsh_g     <= rsh_out_1[2];
        s1_rsh_r     <= rsh_out_1[1];
        s1_rsh_s     <= rsh_out_1[0];
        s1_tag       <= s0b_tag;
    end

    // =========================================================================
    // Stage 2: Parallel Rounding Sums & 54-bit Left-Shift
    // =========================================================================
    logic               s2_rnd_inc_c;
    logic [53:0]        s2_rounded54_c;
    logic [53:0]        s2_lsh_out_c;
    logic               s2_sp_is_sub_c;
    logic               s2_sp_sign_c;
    logic signed [13:0] s2_sp_exp_c;
    logic               s2_sp_inexact_c;
    logic [24:0]        s2_sp_sum25_c;
    logic               s2_sp_max_fin_c;
    logic               s2_sp_unb_norm_c;

    always_comb begin
        logic        is_int_to_fp;
        logic        is_fp_to_int;
        logic        is_fcvtmod;
        logic        is_fround;
        logic        rnd_lsb;
        logic        rnd_g;
        logic        rnd_r;
        logic        rnd_s;
        logic [53:0] lsh_in;
        logic [5:0]  lsh_amt;
        logic [23:0] sp_base24;
        logic        sp_lsb;
        logic        sp_g;
        logic        sp_r;
        logic        sp_s;
        logic        sp_inc;

        is_int_to_fp = (s1_op == FPU_FCVT_F_W || s1_op == FPU_FCVT_F_WU);
        is_fp_to_int = (s1_op == FPU_FCVT_W_F || s1_op == FPU_FCVT_WU_F);
        is_fcvtmod   = (s1_op == FPU_FROUND && s1_sub == FPU_SUB_FCVTMOD);
        is_fround    = (s1_op == FPU_FROUND && s1_sub != FPU_SUB_FCVTMOD);

        if (is_fp_to_int && s1_u.exp < -14'sd2) begin
            rnd_lsb = 1'b0;
            rnd_g   = 1'b0;
            rnd_r   = 1'b0;
            rnd_s   = 1'b1;
        end
        else if (is_fround && s1_u.exp < 14'sd0) begin
            rnd_lsb = 1'b0;
            rnd_g   = (s1_u.exp == -14'sd1);
            rnd_r   = (s1_u.exp == -14'sd1) ? s1_u.mant[51] : 1'b0;
            rnd_s   = (s1_u.exp == -14'sd1) ? (|s1_u.mant[50:0]) : 1'b1;
        end
        else begin
            rnd_lsb = s1_rsh_int53[0];
            rnd_g   = s1_rsh_g;
            rnd_r   = s1_rsh_r;
            rnd_s   = s1_rsh_s;
        end
        s2_rnd_inc_c   = ieee_round_inc(s1_rm, s1_u.sign, rnd_lsb, rnd_g, rnd_r, rnd_s);
        s2_rounded54_c = {1'b0, s1_rsh_int53} + {53'd0, s2_rnd_inc_c};

        if (is_fcvtmod) begin
            lsh_in  = {22'd0, s1_u.mant[31:0]};
            lsh_amt = {1'b0, 5'(s1_u.exp - 14'sd52)};
        end
        else begin
            lsh_in  = s2_rounded54_c;
            lsh_amt = s1_rsh_amt;
        end
        s2_lsh_out_c = lsh_in << lsh_amt;

        s2_sp_is_sub_c = !is_int_to_fp && (s1_u.exp < -14'sd126);
        s2_sp_sign_c   = is_int_to_fp ? s1_i2f_sign : s1_u.sign;
        s2_sp_exp_c    = is_int_to_fp ? s1_i2f_exp  : s1_u.exp;
        if (is_int_to_fp) begin
            sp_base24 = s1_i2f_norm[31:8];
            sp_lsb    = s1_i2f_norm[8];
            sp_g      = s1_i2f_norm[7];
            sp_r      = s1_i2f_norm[6];
            sp_s      = |s1_i2f_norm[5:0];
        end
        else if (s2_sp_is_sub_c) begin
            sp_base24 = {1'b0, s1_rsh_int53[51:29]};
            sp_lsb    = s1_rsh_int53[29];
            sp_g      = s1_rsh_int53[28];
            sp_r      = s1_rsh_int53[27];
            sp_s      = (|s1_rsh_int53[26:0]) | s1_rsh_g | s1_rsh_r | s1_rsh_s;
        end
        else begin
            sp_base24 = s1_u.mant[52:29];
            sp_lsb    = s1_u.mant[29];
            sp_g      = s1_u.mant[28];
            sp_r      = s1_u.mant[27];
            sp_s      = |s1_u.mant[26:0];
        end

        sp_inc           = ieee_round_inc(s1_rm, s2_sp_sign_c, sp_lsb, sp_g, sp_r, sp_s);
        s2_sp_inexact_c  = sp_g | sp_r | sp_s;
        s2_sp_sum25_c    = {1'b0, sp_base24} + {24'd0, sp_inc};
        s2_sp_max_fin_c  = (s1_rm == 3'b001) || (s1_rm == 3'b010 && !s2_sp_sign_c) || (s1_rm == 3'b011 && s2_sp_sign_c);
        s2_sp_unb_norm_c = (s1_u.exp == -14'sd127) && (&s1_u.mant[52:29]) &&
                           ieee_round_inc(s1_rm, s1_u.sign, s1_u.mant[29], s1_u.mant[28], s1_u.mant[27], |s1_u.mant[26:0]);
    end

    // Stage 3 pipeline registers (cuts rounding adders from overflow/negate/pack)
    logic               s2_valid;
    fpu_op_t            s2_op;
    fpu_sub_t           s2_sub;
    logic               s2_double;
    fp_unpacked_t       s2_u;
    logic               s2_i2f_sign;
    logic               s2_i2f_zero;
    logic [31:0]        s2_i2f_norm;
    logic signed [13:0] s2_i2f_exp;
    logic [52:0]        s2_rsh_int53;
    logic               s2_rsh_inexact;
    logic               s2_rnd_inc;
    logic [53:0]        s2_rounded54;
    logic [53:0]        s2_lsh_out;
    logic               s2_sp_is_sub;
    logic               s2_sp_sign;
    logic signed [13:0] s2_sp_exp;
    logic               s2_sp_inexact;
    logic [24:0]        s2_sp_sum25;
    logic               s2_sp_max_fin;
    logic               s2_sp_unb_norm;
    logic [TAG_W-1:0]   s2_tag;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_valid <= 1'b0;
        end
        else begin
            s2_valid <= s1_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s2_op          <= s1_op;
        s2_sub         <= s1_sub;
        s2_double      <= s1_double;
        s2_u           <= s1_u;
        s2_i2f_sign    <= s1_i2f_sign;
        s2_i2f_zero    <= s1_i2f_zero;
        s2_i2f_norm    <= s1_i2f_norm;
        s2_i2f_exp     <= s1_i2f_exp;
        s2_rsh_int53   <= s1_rsh_int53;
        s2_rsh_inexact <= s1_rsh_g | s1_rsh_r | s1_rsh_s;
        s2_rnd_inc     <= s2_rnd_inc_c;
        s2_rounded54   <= s2_rounded54_c;
        s2_lsh_out     <= s2_lsh_out_c;
        s2_sp_is_sub   <= s2_sp_is_sub_c;
        s2_sp_sign     <= s2_sp_sign_c;
        s2_sp_exp      <= s2_sp_exp_c;
        s2_sp_inexact  <= s2_sp_inexact_c;
        s2_sp_sum25    <= s2_sp_sum25_c;
        s2_sp_max_fin  <= s2_sp_max_fin_c;
        s2_sp_unb_norm <= s2_sp_unb_norm_c;
        s2_tag         <= s1_tag;
    end

    // =========================================================================
    // Stage 3: Overflow/Exponent Check, Sign Negation, and Final Result Pack
    // =========================================================================
    logic [63:0] rdata_1;
    logic [4:0]  rflags_1;

    always_comb begin
        logic               is_int_to_fp;
        logic               is_fp_to_int;
        logic               is_fcvtmod;
        logic               is_fround;
        logic               is_unsigned_f2i;
        logic               report_nx;
        logic signed [13:0] max_frac_exp;

        logic signed [13:0] sp_exp_r;
        logic signed [13:0] d_biased;
        logic signed [13:0] s_biased;
        fp_result_t         rp_res;

        logic [31:0]        max_pos;
        logic [31:0]        min_val;
        logic [33:0]        f2i_mag;
        logic               f2i_overflow;
        logic               f2i_inexact;
        logic [31:0]        mag32;
        logic [31:0]        signed32;
        logic               mod_oor;
        logic               mod_frac;
        logic signed [13:0] out_exp;
        logic signed [13:0] e_biased;
        logic [63:0]        canon_nan;

        is_int_to_fp    = (s2_op == FPU_FCVT_F_W || s2_op == FPU_FCVT_F_WU);
        is_fp_to_int    = (s2_op == FPU_FCVT_W_F || s2_op == FPU_FCVT_WU_F);
        is_fcvtmod      = (s2_op == FPU_FROUND && s2_sub == FPU_SUB_FCVTMOD);
        is_fround       = (s2_op == FPU_FROUND && s2_sub != FPU_SUB_FCVTMOD);
        is_unsigned_f2i = (s2_op == FPU_FCVT_WU_F);
        report_nx       = (s2_sub == FPU_SUB_FROUNDNX);
        max_frac_exp    = s2_double ? 14'sd52 : 14'sd23;
        canon_nan       = s2_double ? CANON_QNAN_D : {32'hffff_ffff, CANON_QNAN_S};

        sp_exp_r = s2_sp_exp + (s2_sp_sum25[24] ? 14'sd1 : 14'sd0);
        rp_res   = '0;
        d_biased = s2_i2f_exp + 14'sd1023;
        s_biased = sp_exp_r + 14'sd127;
        if (is_int_to_fp && s2_double) begin
            rp_res.data   = {s2_i2f_sign, d_biased[10:0], s2_i2f_norm[30:0], 21'd0};
            rp_res.fflags = 5'd0;
        end
        else if (s2_sp_is_sub) begin
            if (s2_sp_sum25[23]) begin
                rp_res.data = {32'hffff_ffff, s2_sp_sign, 8'd1, 23'd0};
            end
            else begin
                rp_res.data = {32'hffff_ffff, s2_sp_sign, 8'd0, s2_sp_sum25[22:0]};
            end
            rp_res.fflags[FFLAG_NX] = s2_sp_inexact;
            rp_res.fflags[FFLAG_UF] = s2_sp_inexact && !s2_sp_unb_norm;
        end
        else if (sp_exp_r > 14'sd127) begin
            rp_res.data = {32'hffff_ffff, s2_sp_max_fin ? {s2_sp_sign, 8'hfe, 23'h7f_ffff}
                                                        : {s2_sp_sign, 8'hff, 23'd0}};
            rp_res.fflags[FFLAG_OF] = 1'b1;
            rp_res.fflags[FFLAG_NX] = 1'b1;
        end
        else begin
            rp_res.data             = {32'hffff_ffff, s2_sp_sign, s_biased[7:0],
                                       s2_sp_sum25[24] ? s2_sp_sum25[23:1] : s2_sp_sum25[22:0]};
            rp_res.fflags[FFLAG_NX] = s2_sp_inexact;
        end

        // Final result selection
        rdata_1      = 64'd0;
        rflags_1     = 5'd0;
        max_pos      = is_unsigned_f2i ? 32'hffff_ffff : 32'h7fff_ffff;
        min_val      = is_unsigned_f2i ? 32'h0000_0000 : 32'h8000_0000;
        f2i_mag      = '0;
        f2i_overflow = 1'b0;
        f2i_inexact  = 1'b0;
        mag32        = '0;
        signed32     = '0;
        mod_oor      = 1'b0;
        mod_frac     = 1'b0;
        out_exp      = '0;
        e_biased     = '0;

        if (is_int_to_fp) begin
            if (s2_i2f_zero) begin
                rdata_1  = s2_double ? 64'd0 : 64'hffff_ffff_0000_0000;
                rflags_1 = 5'd0;
            end
            else begin
                rdata_1  = rp_res.data;
                rflags_1 = rp_res.fflags;
            end
        end
        else if (is_fp_to_int) begin
            if (s2_u.is_nan) begin
                rdata_1            = {32'd0, max_pos};
                rflags_1[FFLAG_NV] = 1'b1;
            end
            else if (s2_u.is_inf) begin
                rdata_1            = {32'd0, s2_u.sign ? min_val : max_pos};
                rflags_1[FFLAG_NV] = 1'b1;
            end
            else if (s2_u.is_zero) begin
                rdata_1  = 64'd0;
                rflags_1 = 5'd0;
            end
            else begin
                if (s2_u.exp >= 14'sd33) begin
                    f2i_mag      = 34'h2_0000_0000;
                    f2i_overflow = 1'b1;
                    f2i_inexact  = 1'b0;
                end
                else if (s2_u.exp < -14'sd2) begin
                    f2i_mag      = {33'd0, s2_rnd_inc};
                    f2i_overflow = 1'b0;
                    f2i_inexact  = 1'b1;
                end
                else begin
                    f2i_mag      = s2_rounded54[33:0];
                    f2i_overflow = 1'b0;
                    f2i_inexact  = s2_rsh_inexact;
                end

                if (is_unsigned_f2i) begin
                    if (f2i_overflow || (s2_u.sign && f2i_mag != 34'd0) || (!s2_u.sign && f2i_mag > 34'h0_ffff_ffff)) begin
                        rdata_1            = {32'd0, s2_u.sign ? min_val : max_pos};
                        rflags_1[FFLAG_NV] = 1'b1;
                    end
                    else begin
                        rdata_1            = {32'd0, f2i_mag[31:0]};
                        rflags_1[FFLAG_NX] = f2i_inexact;
                    end
                end
                else begin
                    if (f2i_overflow || (s2_u.sign && f2i_mag > 34'h0_8000_0000) || (!s2_u.sign && f2i_mag > 34'h0_7fff_ffff)) begin
                        rdata_1            = {32'd0, s2_u.sign ? min_val : max_pos};
                        rflags_1[FFLAG_NV] = 1'b1;
                    end
                    else begin
                        signed32           = s2_u.sign ? (~f2i_mag[31:0] + 32'd1) : f2i_mag[31:0];
                        rdata_1            = {32'd0, signed32};
                        rflags_1[FFLAG_NX] = f2i_inexact;
                    end
                end
            end
        end
        else if (s2_op == FPU_FCVT_S_D) begin
            if (s2_u.is_nan) begin
                rdata_1            = {32'hffff_ffff, CANON_QNAN_S};
                rflags_1[FFLAG_NV] = s2_u.is_snan;
            end
            else if (s2_u.is_inf) begin
                rdata_1 = {32'hffff_ffff, s2_u.sign, 8'hff, 23'd0};
            end
            else if (s2_u.is_zero) begin
                rdata_1 = {32'hffff_ffff, s2_u.sign, 31'd0};
            end
            else begin
                rdata_1  = rp_res.data;
                rflags_1 = rp_res.fflags;
            end
        end
        else if (s2_op == FPU_FCVT_D_S) begin
            if (s2_u.is_nan) begin
                rdata_1            = CANON_QNAN_D;
                rflags_1[FFLAG_NV] = s2_u.is_snan;
            end
            else if (s2_u.is_inf) begin
                rdata_1 = {s2_u.sign, 11'h7ff, 52'd0};
            end
            else if (s2_u.is_zero) begin
                rdata_1 = {s2_u.sign, 63'd0};
            end
            else begin
                e_biased = s2_u.exp + 14'sd1023;
                rdata_1  = {s2_u.sign, e_biased[10:0], s2_u.mant[51:0]};
            end
        end
        else if (is_fcvtmod) begin
            if (s2_u.is_nan || s2_u.is_inf || s2_u.exp >= 14'sd84) begin
                rflags_1[FFLAG_NV] = 1'b1;
            end
            else if (s2_u.is_zero) begin
                rdata_1  = 64'd0;
                rflags_1 = 5'd0;
            end
            else if (s2_u.exp < 14'sd0) begin
                rflags_1[FFLAG_NX] = 1'b1;
            end
            else begin
                if (s2_u.exp <= 14'sd52) begin
                    mag32    = s2_rsh_int53[31:0];
                    mod_frac = s2_rsh_inexact;
                    mod_oor  = s2_u.sign ? (s2_rsh_int53 > 53'h0000_0000_8000_0000)
                                         : (s2_rsh_int53 > 53'h0000_0000_7fff_ffff);
                end
                else begin
                    mag32    = s2_lsh_out[31:0];
                    mod_frac = 1'b0;
                    mod_oor  = 1'b1;
                end
                signed32 = s2_u.sign ? (~mag32 + 32'd1) : mag32;
                rdata_1  = {32'd0, signed32};
                if (mod_oor) begin
                    rflags_1[FFLAG_NV] = 1'b1;
                end
                else begin
                    rflags_1[FFLAG_NX] = mod_frac;
                end
            end
        end
        else if (is_fround) begin
            if (s2_u.is_nan) begin
                rdata_1            = canon_nan;
                rflags_1[FFLAG_NV] = s2_u.is_snan;
            end
            else if (s2_u.is_inf || s2_u.is_zero || s2_u.exp >= max_frac_exp) begin
                rdata_1 = s2_u.raw_norm;
            end
            else if (s2_u.exp < 14'sd0) begin
                if (s2_rnd_inc) begin
                    rdata_1 = s2_double ? {s2_u.sign, 11'd1023, 52'd0}
                                        : {32'hffff_ffff, s2_u.sign, 8'd127, 23'd0};
                end
                else begin
                    rdata_1 = s2_double ? {s2_u.sign, 63'd0}
                                        : {32'hffff_ffff, s2_u.sign, 31'd0};
                end
                rflags_1[FFLAG_NX] = report_nx;
            end
            else begin
                if (s2_lsh_out[53]) begin
                    out_exp  = s2_u.exp + 14'sd1;
                    e_biased = out_exp + (s2_double ? 14'sd1023 : 14'sd127);
                    rdata_1  = s2_double ? {s2_u.sign, e_biased[10:0], s2_lsh_out[52:1]}
                                         : {32'hffff_ffff, s2_u.sign, e_biased[7:0], s2_lsh_out[52:30]};
                end
                else begin
                    out_exp  = s2_u.exp;
                    e_biased = out_exp + (s2_double ? 14'sd1023 : 14'sd127);
                    rdata_1  = s2_double ? {s2_u.sign, e_biased[10:0], s2_lsh_out[51:0]}
                                         : {32'hffff_ffff, s2_u.sign, e_biased[7:0], s2_lsh_out[51:29]};
                end
                rflags_1[FFLAG_NX] = report_nx && s2_rsh_inexact;
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            valid_out  <= 1'b0;
            result_out <= '0;
            fflags_out <= '0;
            tag_out    <= '0;
        end
        else begin
            valid_out  <= s2_valid && !flush;
            result_out <= rdata_1;
            fflags_out <= rflags_1;
            tag_out    <= s2_tag;
        end
    end
endmodule
`endif
