`include "nova_pkg.vh"

// Four-cycle pipelined IEEE-754 floating-point conversion and rounding unit:
// FCVT.{W,WU}.{S,D}, FCVT.{S,D}.{W,WU}, FCVT.S.D, FCVT.D.S,
// FROUND.{S,D}, FROUNDNX.{S,D}, FCVTMOD.W.D (Zfa).
// Stage 0 registers inputs to isolate upstream forwarding muxes.
// Stage 0b unpacks operands, computes shift amounts and 32-bit CLZ.
// Stage 1 performs the shared 54-bit right shift or 32-bit left shift and
// prepares rounding inputs. Stage 2 computes rounding, applies the single
// shared 54-bit increment adder, and packs outputs.
module nova_fpu_cvt #(
    parameter int TAG_W = 8
) (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              flush,
    input  logic              in_valid,
    input  nova_pkg::fpu_op_t in_op,
    input  logic              in_double,
    input  logic [2:0]        in_rm,
    input  logic [63:0]       in_fs1,
    input  logic [31:0]       in_rs1,
    input  logic [TAG_W-1:0]  in_tag,
    (* max_fanout = 16 *) output logic       out_valid,
    output logic [63:0]                      out_fp,
    output logic [31:0]                      out_int,
    output logic [4:0]                       out_fflags,
    (* max_fanout = 16 *) output logic [TAG_W-1:0] out_tag
);
    import nova_pkg::*;

    function automatic logic round_inc(
        input logic [2:0] rm,
        input logic       sign,
        input logic       lsb,
        input logic       round_bit,
        input logic       sticky
    );
        case (rm)
            RM_RNE:  return round_bit && (sticky || lsb);
            RM_RTZ:  return 1'b0;
            RM_RDN:  return sign && (round_bit || sticky);
            RM_RUP:  return !sign && (round_bit || sticky);
            RM_RMM:  return round_bit;
            default: return 1'b0;
        endcase
    endfunction

    // Balanced 2-level tree CLZ for 32-bit unsigned nonzero inputs.
    function automatic logic [4:0] clz32(input logic [31:0] val);
        logic [3:0] grp_nz;
        logic [1:0] grp_idx;
        logic [7:0] sel_byte;
        logic [2:0] bit_lz;

        grp_nz[3] = |val[31:24];
        grp_nz[2] = |val[23:16];
        grp_nz[1] = |val[15:8];
        grp_nz[0] = |val[7:0];

        if (grp_nz[3]) begin
            grp_idx  = 2'd0;
            sel_byte = val[31:24];
        end
        else if (grp_nz[2]) begin
            grp_idx  = 2'd1;
            sel_byte = val[23:16];
        end
        else if (grp_nz[1]) begin
            grp_idx  = 2'd2;
            sel_byte = val[15:8];
        end
        else begin
            grp_idx  = 2'd3;
            sel_byte = val[7:0];
        end

        if (sel_byte[7])      bit_lz = 3'd0;
        else if (sel_byte[6]) bit_lz = 3'd1;
        else if (sel_byte[5]) bit_lz = 3'd2;
        else if (sel_byte[4]) bit_lz = 3'd3;
        else if (sel_byte[3]) bit_lz = 3'd4;
        else if (sel_byte[2]) bit_lz = 3'd5;
        else if (sel_byte[1]) bit_lz = 3'd6;
        else                  bit_lz = 3'd7;

        return {grp_idx, bit_lz};
    endfunction

    // Stage 0: input register (decouples upstream bypass muxes from unpack/shift)
    logic              s0_valid;
    (* max_fanout = 16 *) fpu_op_t s0_op;
    logic              s0_double;
    logic              s0_is_signed_i2f_r;
    logic              s0_is_d_s_r;
    logic [2:0]        s0_rm;
    (* equivalent_register_removal = "no" *) logic [63:0] s0_fs1;
    (* max_fanout = 16 *) logic [31:0] s0_rs1;
    logic [TAG_W-1:0]  s0_tag;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0_valid           <= 1'b0;
            s0_op              <= FPU_FCVT_W_F;
            s0_double          <= 1'b0;
            s0_is_signed_i2f_r <= 1'b0;
            s0_is_d_s_r        <= 1'b0;
            s0_rm              <= RM_RNE;
            s0_fs1             <= 64'd0;
            s0_rs1             <= 32'd0;
            s0_tag             <= '0;
        end
        else if (flush) begin
            s0_valid <= 1'b0;
        end
        else begin
            s0_valid           <= in_valid;
            s0_op              <= in_op;
            s0_double          <= in_double;
            s0_is_signed_i2f_r <= (in_op == FPU_FCVT_F_W);
            s0_is_d_s_r        <= (in_op == FPU_FCVT_D_S);
            s0_rm              <= in_rm;
            s0_fs1             <= in_fs1;
            s0_rs1             <= in_rs1;
            s0_tag             <= in_tag;
        end
    end

    // Stage 0 -> Stage 0b: unpack, classification, shift amounts, and 32-bit CLZ
    logic        src_is_d;
    logic [31:0] s0_unboxed;
    logic        f_sign;
    logic [10:0] f_exp;
    logic [51:0] f_frac;
    logic        f_exp_all1;
    logic        f_exp_zero;
    logic        f_frac_zero;
    logic        f_nan;
    logic        f_snan;
    logic        f_inf;
    logic        f_zero;
    logic signed [12:0] f_unbiased_e;
    logic signed [12:0] sd_e32;
    logic [52:0] f_sig;
    logic [5:0]  rsh_m1_c;
    logic [5:0]  fround_lsb_pos_c;
    logic        i2f_sgn_c;
    logic [31:0] i2f_mag_c;
    logic [31:0] lsh_in_c;
    logic [4:0]  lsh_amt_c;
    logic [4:0]  clz_lz_c;

    always_comb begin
        logic        box_ok;
        logic [10:0] d_exp;
        logic [7:0]  s_exp;
        logic        d_exp_zero;
        logic        s_exp_zero;
        logic [5:0]  exp_lo6;
        logic        exp_zero_raw;
        logic [31:0] clz_in;
        logic [31:0] clz_raw_in;
        logic [4:0]  clz_raw_lz;
        logic        i2f_neg_pow2_gt1;

        src_is_d     = (s0_op == FPU_FCVT_S_D || s0_op == FPU_FCVTMOD) ? 1'b1 :
                       (s0_op == FPU_FCVT_D_S) ? 1'b0 : s0_double;
        box_ok       = (s0_fs1[63:32] == 32'hffff_ffff);
        s0_unboxed   = box_ok ? s0_fs1[31:0] : FP32_QNAN;
        d_exp        = s0_fs1[62:52];
        s_exp        = s0_fs1[30:23];
        d_exp_zero   = (d_exp == 11'd0);
        s_exp_zero   = (s_exp == 8'd0);
        exp_lo6      = src_is_d ? d_exp[5:0] : s_exp[5:0];
        exp_zero_raw = src_is_d ? d_exp_zero : s_exp_zero;

        // Compute exponent offsets, shift amounts, and CLZ directly from s0_fs1 in parallel
        // with box_ok (unboxed single-precision inputs set f_nan=1 and bypass all shift paths).
        if (src_is_d) begin
            f_sign       = s0_fs1[63];
            f_exp        = d_exp;
            f_frac       = s0_fs1[51:0];
            f_exp_all1   = (d_exp == 11'h7ff);
            f_exp_zero   = d_exp_zero;
            f_frac_zero  = (s0_fs1[51:0] == 52'd0);
            f_nan        = f_exp_all1 && !f_frac_zero;
            f_snan       = f_nan && !s0_fs1[51];
            f_unbiased_e = d_exp_zero ? -13'sd1022 : ($signed({2'b0, d_exp}) - 13'sd1023);
            f_sig        = {!d_exp_zero, s0_fs1[51:0]};
        end
        else begin
            f_sign       = box_ok ? s0_fs1[31] : 1'b0;
            f_exp        = box_ok ? {3'b0, s_exp} : 11'h0ff;
            f_frac       = box_ok ? {s0_fs1[22:0], 29'd0} : {23'h40_0000, 29'd0};
            f_exp_all1   = !box_ok || (s_exp == 8'hff);
            f_exp_zero   = box_ok && s_exp_zero;
            f_frac_zero  = box_ok && (s0_fs1[22:0] == 23'd0);
            f_nan        = !box_ok || ((s_exp == 8'hff) && (s0_fs1[22:0] != 23'd0));
            f_snan       = box_ok && (s_exp == 8'hff) && (s0_fs1[22:0] != 23'd0) && !s0_fs1[22];
            f_unbiased_e = s_exp_zero ? -13'sd126 : ($signed({5'b0, s_exp}) - 13'sd127);
            f_sig        = {!s_exp_zero, s0_fs1[22:0], 29'd0};
        end

        f_inf            = f_exp_all1 && f_frac_zero;
        f_zero           = f_exp_zero && f_frac_zero;
        sd_e32           = d_exp_zero ? -13'sd895 : ($signed({2'b0, d_exp}) - 13'sd896);
        fround_lsb_pos_c = exp_zero_raw ? 6'd50 : (6'd51 - exp_lo6);
        if (s0_op == FPU_FCVT_S_D) begin
            rsh_m1_c = d_exp_zero ? 6'd28 : (6'd29 - d_exp[5:0]);
        end
        else begin
            rsh_m1_c = exp_zero_raw ? 6'd49 : (6'd50 - exp_lo6);
        end

        i2f_sgn_c        = s0_is_signed_i2f_r && s0_rs1[31];
        i2f_mag_c        = i2f_sgn_c ? (32'd0 - s0_rs1) : s0_rs1;
        clz_in           = s0_is_d_s_r ? {s0_fs1[22:0], 9'd0} : i2f_mag_c;
        // Exact CLZ(-x) without serializing the 32-bit negation carry chain before clz32:
        // for negative x, clz(-x) == clz(~x) unless x == -2^k (k >= 1), where x has no 0->1
        // transition and x[0] == 0, giving clz(-x) == clz(~x) - 1.
        clz_raw_in       = s0_is_d_s_r ? {s0_fs1[22:0], 9'd0} : (i2f_sgn_c ? ~s0_rs1 : s0_rs1);
        clz_raw_lz       = clz32(clz_raw_in);
        i2f_neg_pow2_gt1 = !s0_is_d_s_r && i2f_sgn_c && !s0_rs1[0] &&
                           !(|((~s0_rs1[31:1]) & s0_rs1[30:0]));
        clz_lz_c         = clz_raw_lz - {4'd0, i2f_neg_pow2_gt1};

        if (s0_op == FPU_FCVTMOD) begin
            lsh_in_c  = f_sig[31:0];
            lsh_amt_c = d_exp[4:0] - 5'd19;
        end
        else begin
            lsh_in_c  = clz_in;
            lsh_amt_c = clz_lz_c;
        end
    end

    // Stage 0b registers (isolates unpack/CLZ/shift-amount from 54b/32b shifters!)
    logic              s0b_valid;
    (* max_fanout = 16 *) fpu_op_t s0b_op;
    (* max_fanout = 16 *) logic    s0b_double;
    logic [2:0]        s0b_rm;
    logic [TAG_W-1:0]  s0b_tag;
    logic [63:0]       s0b_fs1;
    logic [31:0]       s0b_unboxed;
    logic              s0b_f_sign;
    logic [10:0]       s0b_f_exp;
    logic [51:0]       s0b_f_frac;
    logic              s0b_f_exp_zero;
    logic              s0b_f_frac_zero;
    logic              s0b_f_nan;
    logic              s0b_f_snan;
    logic              s0b_f_inf;
    logic              s0b_f_zero;
    logic signed [12:0] s0b_unbiased_e;
    logic signed [12:0] s0b_sd_e32;
    logic [52:0]       s0b_f_sig;
    logic [5:0]        s0b_rsh_m1;
    logic [5:0]        s0b_fround_lsb_pos;
    logic              s0b_i2f_sgn;
    logic              s0b_i2f_zero;
    logic [31:0]       s0b_lsh_in;
    logic [4:0]        s0b_lsh_amt;
    logic [4:0]        s0b_clz_lz;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0b_valid          <= 1'b0;
            s0b_op             <= FPU_FCVT_W_F;
            s0b_double         <= 1'b0;
            s0b_rm             <= RM_RNE;
            s0b_tag            <= '0;
            s0b_fs1            <= 64'd0;
            s0b_unboxed        <= 32'd0;
            s0b_f_sign         <= 1'b0;
            s0b_f_exp          <= 11'd0;
            s0b_f_frac         <= 52'd0;
            s0b_f_exp_zero     <= 1'b0;
            s0b_f_frac_zero    <= 1'b0;
            s0b_f_nan          <= 1'b0;
            s0b_f_snan         <= 1'b0;
            s0b_f_inf          <= 1'b0;
            s0b_f_zero         <= 1'b0;
            s0b_unbiased_e     <= 13'sd0;
            s0b_sd_e32         <= 13'sd0;
            s0b_f_sig          <= 53'd0;
            s0b_rsh_m1         <= 6'd0;
            s0b_fround_lsb_pos <= 6'd0;
            s0b_i2f_sgn        <= 1'b0;
            s0b_i2f_zero       <= 1'b0;
            s0b_lsh_in         <= 32'd0;
            s0b_lsh_amt        <= 5'd0;
            s0b_clz_lz         <= 5'd0;
        end
        else if (flush) begin
            s0b_valid <= 1'b0;
        end
        else begin
            s0b_valid          <= s0_valid;
            s0b_op             <= s0_op;
            s0b_double         <= s0_double;
            s0b_rm             <= s0_rm;
            s0b_tag            <= s0_tag;
            s0b_fs1            <= s0_fs1;
            s0b_unboxed        <= s0_unboxed;
            s0b_f_sign         <= f_sign;
            s0b_f_exp          <= f_exp;
            s0b_f_frac         <= f_frac;
            s0b_f_exp_zero     <= f_exp_zero;
            s0b_f_frac_zero    <= f_frac_zero;
            s0b_f_nan          <= f_nan;
            s0b_f_snan         <= f_snan;
            s0b_f_inf          <= f_inf;
            s0b_f_zero         <= f_zero;
            s0b_unbiased_e     <= f_unbiased_e;
            s0b_sd_e32         <= sd_e32;
            s0b_f_sig          <= f_sig;
            s0b_rsh_m1         <= rsh_m1_c;
            s0b_fround_lsb_pos <= fround_lsb_pos_c;
            s0b_i2f_sgn        <= i2f_sgn_c;
            s0b_i2f_zero       <= (s0_rs1 == 32'd0);
            s0b_lsh_in         <= lsh_in_c;
            s0b_lsh_amt        <= lsh_amt_c;
            s0b_clz_lz         <= clz_lz_c;
        end
    end

    // Stage 1: shared 54-bit right shifter, 32-bit left shifter & mux into Stage 2
    logic [53:0] sh1;
    logic [52:0] sh_q;
    logic        sh_rb;
    logic        sh_sb;
    logic [52:0] fround_trunc_sig;
    logic [53:0] fround_inc_vec;
    logic [31:0] lsh_out;

    always_comb begin
        logic [52:0] sb_mask;

        sh1   = {1'b0, s0b_f_sig} >> s0b_rsh_m1;
        sh_q  = sh1[53:1];
        sh_rb = sh1[0];

        for (int i = 0; i < 53; i++) begin
            sb_mask[i]          = (6'(i) < s0b_rsh_m1);
            fround_trunc_sig[i] = (6'(i) >= s0b_fround_lsb_pos) ? s0b_f_sig[i] : 1'b0;
        end
        sh_sb = |(s0b_f_sig & sb_mask);

        fround_inc_vec = 54'd0;
        for (int i = 0; i < 54; i++) begin
            fround_inc_vec[i] = (6'(i) == s0b_fround_lsb_pos);
        end

        lsh_out = s0b_lsh_in << s0b_lsh_amt;
    end

    // Stage 1 mux into compact Stage 2 inputs
    logic        c1_direct;
    logic [63:0] c1_direct_fp;
    logic [31:0] c1_direct_int;
    logic [4:0]  c1_direct_flags;
    logic        c1_sign;
    logic [52:0] c1_base;
    logic [53:0] c1_inc_vec;
    logic        c1_lsb;
    logic        c1_rb;
    logic        c1_sb;
    logic signed [12:0] c1_exp;
    logic        c1_sd_subnorm;
    logic        c1_sd_e32_zero;
    logic        c1_sd_u_all1;
    logic        c1_sd_u_lsb;
    logic        c1_sd_u_rb;
    logic        c1_sd_u_sb;
    logic        c1_fround_lt0;

    always_comb begin
        logic               is_u;
        logic [52:0]        q;
        logic               frac_nz;
        logic               oor;
        logic [10:0]        e64;
        logic signed [12:0] fbits;

        is_u            = (s0b_op == FPU_FCVT_WU_F);
        q               = 53'd0;
        frac_nz         = 1'b0;
        oor             = 1'b0;
        e64             = 11'd0;
        fbits           = s0b_double ? 13'sd52 : 13'sd23;
        c1_direct       = 1'b0;
        c1_direct_fp    = 64'd0;
        c1_direct_int   = 32'd0;
        c1_direct_flags = 5'd0;
        c1_sign         = s0b_f_sign;
        c1_base         = 53'd0;
        c1_inc_vec      = 54'd1;
        c1_lsb          = 1'b0;
        c1_rb           = 1'b0;
        c1_sb           = 1'b0;
        c1_exp          = 13'sd0;
        c1_sd_subnorm   = 1'b0;
        c1_sd_e32_zero  = 1'b0;
        c1_sd_u_all1    = 1'b0;
        c1_sd_u_lsb     = 1'b0;
        c1_sd_u_rb      = 1'b0;
        c1_sd_u_sb      = 1'b0;
        c1_fround_lt0   = 1'b0;

        case (s0b_op)
            FPU_FCVT_W_F, FPU_FCVT_WU_F: begin
                if (s0b_f_nan) begin
                    c1_direct       = 1'b1;
                    c1_direct_int   = is_u ? 32'hffff_ffff : 32'h7fff_ffff;
                    c1_direct_flags = 5'b10000;
                end
                else if (s0b_f_inf || s0b_unbiased_e >= 13'sd32) begin
                    c1_direct       = 1'b1;
                    if (is_u) begin
                        c1_direct_int = s0b_f_sign ? 32'd0 : 32'hffff_ffff;
                    end
                    else begin
                        c1_direct_int = s0b_f_sign ? 32'h8000_0000 : 32'h7fff_ffff;
                    end
                    c1_direct_flags = 5'b10000;
                end
                else if (s0b_f_zero) begin
                    c1_direct       = 1'b1;
                    c1_direct_int   = 32'd0;
                    c1_direct_flags = 5'd0;
                end
                else if (s0b_unbiased_e < -13'sd1) begin
                    c1_base = 53'd0;
                    c1_lsb  = 1'b0;
                    c1_rb   = 1'b0;
                    c1_sb   = 1'b1;
                end
                else if (s0b_unbiased_e == -13'sd1) begin
                    c1_base = 53'd0;
                    c1_lsb  = 1'b0;
                    c1_rb   = s0b_f_sig[52];
                    c1_sb   = |s0b_f_sig[51:0];
                end
                else begin
                    c1_base = {21'd0, sh_q[31:0]};
                    c1_lsb  = sh_q[0];
                    c1_rb   = sh_rb;
                    c1_sb   = sh_sb;
                end
            end

            FPU_FCVTMOD: begin
                c1_direct = 1'b1;
                if (s0b_f_nan || s0b_f_inf) begin
                    c1_direct_int   = 32'd0;
                    c1_direct_flags = 5'b10000;
                end
                else if (s0b_f_zero) begin
                    c1_direct_int   = 32'd0;
                    c1_direct_flags = 5'd0;
                end
                else if (s0b_unbiased_e < 13'sd0) begin
                    c1_direct_int   = 32'd0;
                    c1_direct_flags = 5'b00001;
                end
                else if (s0b_unbiased_e >= 13'sd84) begin
                    c1_direct_int   = 32'd0;
                    c1_direct_flags = 5'b10000;
                end
                else if (s0b_unbiased_e <= 13'sd52) begin
                    if (s0b_unbiased_e == 13'sd52) begin
                        q       = s0b_f_sig;
                        frac_nz = 1'b0;
                    end
                    else begin
                        q       = sh_q;
                        frac_nz = sh_rb || sh_sb;
                    end
                    oor             = (!s0b_f_sign && (s0b_unbiased_e >= 13'sd31)) ||
                                      (s0b_f_sign && ((s0b_unbiased_e >= 13'sd32) ||
                                                      ((s0b_unbiased_e == 13'sd31) && (|s0b_f_frac[51:21]))));
                    c1_direct       = 1'b0;
                    c1_base         = {21'd0, q[31:0]};
                    c1_direct_flags = oor ? 5'b10000 : {4'd0, frac_nz};
                end
                else begin
                    c1_direct       = 1'b0;
                    c1_base         = {21'd0, lsh_out};
                    c1_direct_flags = 5'b10000;
                end
            end

            FPU_FCVT_F_W, FPU_FCVT_F_WU: begin
                c1_sign = s0b_i2f_sgn;
                if (s0b_i2f_zero) begin
                    c1_direct       = 1'b1;
                    c1_direct_fp    = s0b_double ? 64'd0 : {32'hffff_ffff, 32'd0};
                    c1_direct_flags = 5'd0;
                end
                else if (s0b_double) begin
                    e64             = 11'd1054 - {6'd0, s0b_clz_lz};
                    c1_direct       = 1'b1;
                    c1_direct_fp    = {s0b_i2f_sgn, e64, lsh_out[30:0], 21'd0};
                    c1_direct_flags = 5'd0;
                end
                else begin
                    c1_exp  = 13'sd158 - $signed({8'd0, s0b_clz_lz});
                    c1_base = {30'd0, lsh_out[30:8]};
                    c1_lsb  = lsh_out[8];
                    c1_rb   = lsh_out[7];
                    c1_sb   = |lsh_out[6:0];
                end
            end

            FPU_FCVT_D_S: begin
                c1_direct = 1'b1;
                if (s0b_f_nan) begin
                    c1_direct_fp    = FP64_QNAN;
                    c1_direct_flags = {s0b_f_snan, 4'd0};
                end
                else if (s0b_f_inf) begin
                    c1_direct_fp    = {s0b_f_sign, 11'h7ff, 52'd0};
                    c1_direct_flags = 5'd0;
                end
                else if (s0b_f_zero) begin
                    c1_direct_fp    = {s0b_f_sign, 63'd0};
                    c1_direct_flags = 5'd0;
                end
                else if (s0b_f_exp_zero) begin
                    e64             = 11'd896 - {6'd0, s0b_clz_lz};
                    c1_direct_fp    = {s0b_f_sign, e64, lsh_out[30:8], 29'd0};
                    c1_direct_flags = 5'd0;
                end
                else begin
                    e64             = {3'd0, s0b_unboxed[30:23]} + 11'd896;
                    c1_direct_fp    = {s0b_f_sign, e64, s0b_unboxed[22:0], 29'd0};
                    c1_direct_flags = 5'd0;
                end
            end

            FPU_FCVT_S_D: begin
                if (s0b_f_nan) begin
                    c1_direct       = 1'b1;
                    c1_direct_fp    = {32'hffff_ffff, FP32_QNAN};
                    c1_direct_flags = {s0b_f_snan, 4'd0};
                end
                else if (s0b_f_inf) begin
                    c1_direct       = 1'b1;
                    c1_direct_fp    = {32'hffff_ffff, s0b_f_sign, 8'hff, 23'd0};
                    c1_direct_flags = 5'd0;
                end
                else if (s0b_f_zero) begin
                    c1_direct       = 1'b1;
                    c1_direct_fp    = {32'hffff_ffff, s0b_f_sign, 31'd0};
                    c1_direct_flags = 5'd0;
                end
                else if (s0b_sd_e32 >= 13'sd1) begin
                    c1_exp        = s0b_sd_e32;
                    c1_base       = {30'd0, s0b_f_frac[51:29]};
                    c1_lsb        = s0b_f_frac[29];
                    c1_rb         = s0b_f_frac[28];
                    c1_sb         = |s0b_f_frac[27:0];
                    c1_sd_subnorm = 1'b0;
                end
                else begin
                    c1_sd_subnorm  = 1'b1;
                    c1_sd_e32_zero = (s0b_sd_e32 == 13'sd0);
                    c1_sd_u_all1   = (s0b_f_frac[51:29] == 23'h7f_ffff);
                    c1_sd_u_lsb    = s0b_f_frac[29];
                    c1_sd_u_rb     = s0b_f_frac[28];
                    c1_sd_u_sb     = |s0b_f_frac[27:0];
                    if (s0b_sd_e32 < -13'sd24) begin
                        c1_base = 53'd0;
                        c1_lsb  = 1'b0;
                        c1_rb   = 1'b0;
                        c1_sb   = 1'b1;
                    end
                    else begin
                        c1_base = {29'd0, sh_q[23:0]};
                        c1_lsb  = sh_q[0];
                        c1_rb   = sh_rb;
                        c1_sb   = sh_sb;
                    end
                end
            end

            FPU_FROUND, FPU_FROUNDNX: begin
                if (s0b_f_nan) begin
                    c1_direct       = 1'b1;
                    c1_direct_fp    = s0b_double ? FP64_QNAN : {32'hffff_ffff, FP32_QNAN};
                    c1_direct_flags = {s0b_f_snan, 4'd0};
                end
                else if (s0b_f_inf || s0b_f_zero || s0b_unbiased_e >= fbits) begin
                    c1_direct       = 1'b1;
                    c1_direct_fp    = s0b_double ? s0b_fs1 : {32'hffff_ffff, s0b_unboxed};
                    c1_direct_flags = 5'd0;
                end
                else if (s0b_unbiased_e < 13'sd0) begin
                    c1_fround_lt0 = 1'b1;
                    c1_lsb        = 1'b0;
                    c1_rb         = (s0b_unbiased_e == -13'sd1);
                    c1_sb         = (s0b_unbiased_e < -13'sd1) || !s0b_f_frac_zero;
                end
                else begin
                    c1_exp     = {2'b0, s0b_f_exp};
                    c1_base    = fround_trunc_sig;
                    c1_inc_vec = fround_inc_vec;
                    c1_lsb     = sh_q[0];
                    c1_rb      = sh_rb;
                    c1_sb      = sh_sb;
                end
            end

            default: begin
                c1_direct = 1'b1;
            end
        endcase
    end

    // Stage 1 -> Stage 2 pipeline registers
    logic              s1_valid;
    fpu_op_t           s1_op;
    logic              s1_double;
    logic [2:0]        s1_rm;
    logic [TAG_W-1:0]  s1_tag;
    logic              s1_direct;
    logic [63:0]       s1_direct_fp;
    logic [31:0]       s1_direct_int;
    logic [4:0]        s1_direct_flags;
    logic              s1_sign;
    logic [52:0]       s1_base;
    logic [53:0]       s1_inc_vec;
    logic              s1_lsb;
    logic              s1_rb;
    logic              s1_sb;
    logic signed [12:0] s1_exp;
    logic              s1_sd_subnorm;
    logic              s1_sd_e32_zero;
    logic              s1_sd_u_all1;
    logic              s1_sd_u_lsb;
    logic              s1_sd_u_rb;
    logic              s1_sd_u_sb;
    logic              s1_fround_lt0;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid        <= 1'b0;
            s1_op           <= FPU_FCVT_W_F;
            s1_double       <= 1'b0;
            s1_rm           <= RM_RNE;
            s1_tag          <= '0;
            s1_direct       <= 1'b0;
            s1_direct_fp    <= 64'd0;
            s1_direct_int   <= 32'd0;
            s1_direct_flags <= 5'd0;
            s1_sign         <= 1'b0;
            s1_base         <= 53'd0;
            s1_inc_vec      <= 54'd0;
            s1_lsb          <= 1'b0;
            s1_rb           <= 1'b0;
            s1_sb           <= 1'b0;
            s1_exp          <= 13'sd0;
            s1_sd_subnorm   <= 1'b0;
            s1_sd_e32_zero  <= 1'b0;
            s1_sd_u_all1    <= 1'b0;
            s1_sd_u_lsb     <= 1'b0;
            s1_sd_u_rb      <= 1'b0;
            s1_sd_u_sb      <= 1'b0;
            s1_fround_lt0   <= 1'b0;
        end
        else if (flush) begin
            s1_valid <= 1'b0;
        end
        else begin
            s1_valid        <= s0b_valid;
            s1_op           <= s0b_op;
            s1_double       <= s0b_double;
            s1_rm           <= s0b_rm;
            s1_tag          <= s0b_tag;
            s1_direct       <= c1_direct;
            s1_direct_fp    <= c1_direct_fp;
            s1_direct_int   <= c1_direct_int;
            s1_direct_flags <= c1_direct_flags;
            s1_sign         <= c1_sign;
            s1_base         <= c1_base;
            s1_inc_vec      <= c1_inc_vec;
            s1_lsb          <= c1_lsb;
            s1_rb           <= c1_rb;
            s1_sb           <= c1_sb;
            s1_exp          <= c1_exp;
            s1_sd_subnorm   <= c1_sd_subnorm;
            s1_sd_e32_zero  <= c1_sd_e32_zero;
            s1_sd_u_all1    <= c1_sd_u_all1;
            s1_sd_u_lsb     <= c1_sd_u_lsb;
            s1_sd_u_rb      <= c1_sd_u_rb;
            s1_sd_u_sb      <= c1_sd_u_sb;
            s1_fround_lt0   <= c1_fround_lt0;
        end
    end

    // Stage 2: round_inc + single shared 54-bit increment adder (split from negate/pack for >180 MHz)
    logic        c2_inc;
    logic        c2_inx;
    logic [53:0] c2_sum;
    logic        c2_to_max;
    logic        c2_u_tiny;

    always_comb begin
        logic u_inc;
        c2_inc    = round_inc(s1_rm, s1_sign, s1_lsb, s1_rb, s1_sb);
        c2_inx    = s1_rb || s1_sb;
        c2_sum    = {1'b0, s1_base} + (c2_inc ? s1_inc_vec : 54'd0);
        c2_to_max = (s1_rm == RM_RTZ) ||
                    (s1_rm == RM_RDN && !s1_sign) ||
                    (s1_rm == RM_RUP && s1_sign);
        u_inc     = round_inc(s1_rm, s1_sign, s1_sd_u_lsb, s1_sd_u_rb, s1_sd_u_sb);
        c2_u_tiny = !s1_sd_e32_zero || !(s1_sd_u_all1 && u_inc);
    end

    logic               s2_valid;
    fpu_op_t            s2_op;
    logic               s2_double;
    logic [TAG_W-1:0]   s2_tag;
    logic               s2_direct;
    logic [63:0]        s2_direct_fp;
    logic [31:0]        s2_direct_int;
    logic [4:0]         s2_direct_flags;
    logic               s2_sign;
    logic [31:0]        s2_base_lo;
    logic [53:0]        s2_sum;
    logic               s2_inc;
    logic               s2_inx;
    logic signed [12:0] s2_exp;
    logic               s2_sd_subnorm;
    logic               s2_to_max;
    logic               s2_u_tiny;
    logic               s2_fround_lt0;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_valid <= 1'b0;
        end
        else if (flush) begin
            s2_valid <= 1'b0;
        end
        else begin
            s2_valid <= s1_valid;
        end
    end

    always_ff @(posedge clk) begin
        s2_op           <= s1_op;
        s2_double       <= s1_double;
        s2_tag          <= s1_tag;
        s2_direct       <= s1_direct;
        s2_direct_fp    <= s1_direct_fp;
        s2_direct_int   <= s1_direct_int;
        s2_direct_flags <= s1_direct_flags;
        s2_sign         <= s1_sign;
        s2_base_lo      <= s1_base[31:0];
        s2_sum          <= c2_sum;
        s2_inc          <= c2_inc;
        s2_inx          <= c2_inx;
        s2_exp          <= s1_exp;
        s2_sd_subnorm   <= s1_sd_subnorm;
        s2_to_max       <= c2_to_max;
        s2_u_tiny       <= c2_u_tiny;
        s2_fround_lt0   <= s1_fround_lt0;
    end

    // Stage 3: exponent carry, signed negate, overflow/underflow pack
    logic [63:0] s3_fp;
    logic [31:0] s3_int;
    logic [4:0]  s3_flags;

    always_comb begin
        logic               is_u;
        logic [32:0]        rmag;
        logic [7:0]         e_out8;
        logic signed [12:0] er;
        logic               set_nx;
        logic               carry;
        logic [10:0]        e_out11;
        logic [51:0]        m_out;

        s3_fp    = 64'd0;
        s3_int   = 32'd0;
        s3_flags = 5'd0;

        is_u    = (s2_op == FPU_FCVT_WU_F);
        rmag    = s2_sum[32:0];
        e_out8  = s2_exp[7:0] + {7'd0, s2_sum[23]};
        er      = s2_exp + {12'd0, s2_sum[23]};
        set_nx  = (s2_op == FPU_FROUNDNX);
        carry   = s2_sum[53];
        e_out11 = s2_exp[10:0] + {10'd0, carry};
        m_out   = carry ? 52'd0 : s2_sum[51:0];

        if (s2_direct) begin
            s3_fp    = s2_direct_fp;
            s3_int   = s2_direct_int;
            s3_flags = s2_direct_flags;
        end
        else begin
            case (s2_op)
                FPU_FCVT_W_F, FPU_FCVT_WU_F: begin
                    if (is_u) begin
                        if (s2_sign) begin
                            if (rmag != 33'd0) begin
                                s3_int   = 32'd0;
                                s3_flags = 5'b10000;
                            end
                            else begin
                                s3_int   = 32'd0;
                                s3_flags = {4'd0, s2_inx};
                            end
                        end
                        else if (rmag[32]) begin
                            s3_int   = 32'hffff_ffff;
                            s3_flags = 5'b10000;
                        end
                        else begin
                            s3_int   = rmag[31:0];
                            s3_flags = {4'd0, s2_inx};
                        end
                    end
                    else begin
                        if (!s2_sign) begin
                            if (rmag > 33'h0_7fff_ffff) begin
                                s3_int   = 32'h7fff_ffff;
                                s3_flags = 5'b10000;
                            end
                            else begin
                                s3_int   = rmag[31:0];
                                s3_flags = {4'd0, s2_inx};
                            end
                        end
                        else begin
                            if (rmag > 33'h0_8000_0000) begin
                                s3_int   = 32'h8000_0000;
                                s3_flags = 5'b10000;
                            end
                            else begin
                                s3_int   = 32'd0 - rmag[31:0];
                                s3_flags = {4'd0, s2_inx};
                            end
                        end
                    end
                end

                FPU_FCVTMOD: begin
                    s3_int   = s2_sign ? (32'd0 - s2_base_lo) : s2_base_lo;
                    s3_flags = s2_direct_flags;
                end

                FPU_FCVT_F_W, FPU_FCVT_F_WU: begin
                    s3_fp    = {32'hffff_ffff, s2_sign, e_out8, s2_sum[22:0]};
                    s3_flags = {4'd0, s2_inx};
                end

                FPU_FCVT_S_D: begin
                    if (!s2_sd_subnorm) begin
                        if (er >= 13'sd255) begin
                            s3_fp    = s2_to_max ? {32'hffff_ffff, s2_sign, 8'hfe, 23'h7f_ffff}
                                                 : {32'hffff_ffff, s2_sign, 8'hff, 23'd0};
                            s3_flags = 5'b00101;
                        end
                        else begin
                            s3_fp    = {32'hffff_ffff, s2_sign, er[7:0], s2_sum[22:0]};
                            s3_flags = {4'd0, s2_inx};
                        end
                    end
                    else begin
                        if (s2_sum[23]) begin
                            s3_fp    = {32'hffff_ffff, s2_sign, 8'd1, 23'd0};
                            s3_flags = {3'd0, s2_inx && s2_u_tiny, s2_inx};
                        end
                        else begin
                            s3_fp    = {32'hffff_ffff, s2_sign, 8'd0, s2_sum[22:0]};
                            s3_flags = {3'd0, s2_inx, s2_inx};
                        end
                    end
                end

                FPU_FROUND, FPU_FROUNDNX: begin
                    if (s2_fround_lt0) begin
                        if (s2_inc) begin
                            s3_fp = s2_double ? {s2_sign, 11'd1023, 52'd0}
                                              : {32'hffff_ffff, s2_sign, 8'd127, 23'd0};
                        end
                        else begin
                            s3_fp = s2_double ? {s2_sign, 63'd0}
                                              : {32'hffff_ffff, s2_sign, 31'd0};
                        end
                        s3_flags = {4'd0, set_nx};
                    end
                    else begin
                        if (s2_double) begin
                            s3_fp = {s2_sign, e_out11, m_out};
                        end
                        else begin
                            s3_fp = {32'hffff_ffff, s2_sign, e_out11[7:0], m_out[51:29]};
                        end
                        s3_flags = {4'd0, set_nx && s2_inx};
                    end
                end

                default: begin
                end
            endcase
        end
    end

    // Stage 3 output register
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            out_valid <= 1'b0;
        end
        else if (flush) begin
            out_valid <= 1'b0;
        end
        else begin
            out_valid <= s2_valid;
        end
    end

    always_ff @(posedge clk) begin
        out_fp     <= s3_fp;
        out_int    <= s3_int;
        out_fflags <= s3_flags;
        out_tag    <= s2_tag;
    end
endmodule
