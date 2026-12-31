`include "vortex_pkg.vh"

// 3-cycle pipelined FP conversion and rounding unit for RV32FD + Zfa:
// FCVT.{W,WU}.{S,D}, FCVT.{S,D}.{W,WU}, FCVT.S.D, FCVT.D.S,
// FROUND.{S,D}, FROUNDNX.{S,D}, FCVTMOD.W.D.
// Stage 0->1: unpack, classify, exponent decode, integer abs & CLZ;
// Stage 1->2: barrel shifts, fraction masks, guard/sticky extraction;
// Stage 2->3: IEEE rounding, range-check/clamp, pack and emit flags.
module vortex_fpu_cvt (
    input  logic                   clk,
    input  logic                   n_rst,
    input  logic                   in_valid,
    input  vortex_pkg::fpu_subop_t op,
    input  logic                   fp_double,
    input  logic [2:0]             rm,
    input  logic [63:0]            fs1,
    input  logic [31:0]            rs1_int,
    output logic                   out_valid,
    output logic [63:0]            fp_result,
    output logic [31:0]            int_result,
    output logic [4:0]             fflags
);
    import vortex_pkg::*;

    function automatic logic ieee_round_up(
        input logic       sign,
        input logic       lsb,
        input logic       guard,
        input logic       sticky,
        input logic [2:0] mode
    );
        case (mode)
            RM_RNE:  return guard && (lsb || sticky);
            RM_RTZ:  return 1'b0;
            RM_RDN:  return sign && (guard || sticky);
            RM_RUP:  return !sign && (guard || sticky);
            RM_RMM:  return guard;
            default: return 1'b0;
        endcase
    endfunction

    // =========================================================================
    // Stage 0 -> Stage 1: Unpack, classify, integer abs & CLZ
    // =========================================================================
    logic [31:0] int_abs_c;
    logic        int_sgn_c;
    logic [5:0]  int_lz_c;
    logic [4:0]  f32_lz_c;
    logic [31:0] f32_unboxed_c;
    logic        src_dbl_c;
    logic        sgn_c;
    logic        is_zero_c;
    logic        is_inf_c;
    logic        is_nan_c;
    logic        is_snan_c;
    logic signed [12:0] uexp_c;
    logic [52:0] mant_c;

    assign f32_unboxed_c = unbox_f32(fs1);
    assign int_sgn_c     = (op == FPU_CVT_SW || op == FPU_CVT_DW) && rs1_int[31];
    assign int_abs_c     = int_sgn_c ? (~rs1_int + 32'd1) : rs1_int;

    always_comb begin
        int_lz_c = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (int_abs_c[i]) begin
                int_lz_c = 6'(31 - i);
            end
        end

        f32_lz_c = 5'd23;
        for (int i = 0; i < 23; i++) begin
            if (f32_unboxed_c[i]) begin
                f32_lz_c = 5'(22 - i);
            end
        end

        src_dbl_c = (op == FPU_CVT_WD) || (op == FPU_CVT_WUD) ||
                    (op == FPU_CVT_SD) || (op == FPU_CVTMOD) ||
                    ((op == FPU_ROUND || op == FPU_ROUNDNX) && fp_double);

        if (src_dbl_c) begin
            sgn_c     = fs1[63];
            is_zero_c = (fs1[62:0] == 63'd0);
            is_inf_c  = (fs1[62:52] == 11'h7ff) && (fs1[51:0] == 52'd0);
            is_nan_c  = (fs1[62:52] == 11'h7ff) && (fs1[51:0] != 52'd0);
            is_snan_c = is_nan_c && !fs1[51];
            uexp_c    = (fs1[62:52] == 11'd0) ? -13'sd1022 : (13'({2'b00, fs1[62:52]}) - 13'sd1023);
            mant_c    = {fs1[62:52] != 11'd0, fs1[51:0]};
        end
        else begin
            sgn_c     = f32_unboxed_c[31];
            is_zero_c = (f32_unboxed_c[30:0] == 31'd0);
            is_inf_c  = (f32_unboxed_c[30:23] == 8'hff) && (f32_unboxed_c[22:0] == 23'd0);
            is_nan_c  = (f32_unboxed_c[30:23] == 8'hff) && (f32_unboxed_c[22:0] != 23'd0);
            is_snan_c = is_nan_c && !f32_unboxed_c[22];
            uexp_c    = (f32_unboxed_c[30:23] == 8'd0) ? -13'sd126 : (13'({5'd0, f32_unboxed_c[30:23]}) - 13'sd127);
            mant_c    = {f32_unboxed_c[30:23] != 8'd0, f32_unboxed_c[22:0], 29'd0};
        end
    end

    // Stage 1 registers
    logic               v1_r;
    fpu_subop_t         op1_r;
    logic               dbl1_r;
    logic [2:0]         rm1_r;
    logic [63:0]        fs1_r;
    logic [31:0]        int_abs1_r;
    logic               int_sgn1_r;
    logic [5:0]         int_lz1_r;
    logic [4:0]         f32_lz1_r;
    logic [31:0]        f32_unboxed1_r;
    logic               sgn1_r;
    logic               is_zero1_r;
    logic               is_inf1_r;
    logic               is_nan1_r;
    logic               is_snan1_r;
    logic signed [12:0] uexp1_r;
    logic [52:0]        mant1_r;

    // =========================================================================
    // Stage 1 -> Stage 2: Barrel shifters, masks, guard/sticky extraction
    // =========================================================================
    logic               s2_fast_done_c;
    logic [63:0]        s2_fast_fp_c;
    logic [31:0]        s2_fast_int_c;
    logic [4:0]         s2_fast_flg_c;

    logic               s2_sgn_c;
    logic               s2_guard_c;
    logic               s2_sticky_c;
    logic               s2_lsb_c;
    logic [32:0]        s2_int_mag_c;
    logic [31:0]        s2_norm32_c;
    logic [7:0]         s2_exp_s_c;
    logic signed [12:0] s2_b_exp_s_c;
    logic               s2_sd_sub_c;
    logic [23:0]        s2_sd_sig_c;
    logic               s2_sd_unb_rnd_c;
    logic               s2_sd_all1_c;
    logic [62:0]        s2_rnd_base_c;
    logic [62:0]        s2_rnd_inc_c;
    logic               s2_rnd_inexact_c;
    logic               s2_cvtmod_ovf_c;

    always_comb begin
        logic [85:0] shifted;
        logic [22:0] norm_f23;
        logic [10:0] exp_d;
        logic signed [12:0] b_exp_s, rsh_s;
        logic [4:0]  rsh5, frac_bits_s, lsh5;
        logic [5:0]  frac_bits_d, rsh6;
        logic [54:0] sig_ext, sub_shifted;
        logic        sub_sticky_drop;
        logic [51:0] frac_mask_d, frac_low_d;
        logic [22:0] frac_mask_s, frac_low_s;
        logic [52:0] int_part53, lsh_part53;
        logic        is_unsigned;

        s2_fast_done_c   = 1'b0;
        s2_fast_fp_c     = 64'd0;
        s2_fast_int_c    = 32'd0;
        s2_fast_flg_c    = 5'd0;
        s2_sgn_c         = sgn1_r;
        s2_guard_c       = 1'b0;
        s2_sticky_c      = 1'b0;
        s2_lsb_c         = 1'b0;
        s2_int_mag_c     = 33'd0;
        s2_norm32_c      = 32'd0;
        s2_exp_s_c       = 8'd0;
        s2_b_exp_s_c     = 13'sd0;
        s2_sd_sub_c      = 1'b0;
        s2_sd_sig_c      = 24'd0;
        s2_sd_unb_rnd_c  = 1'b0;
        s2_sd_all1_c     = 1'b0;
        s2_rnd_base_c    = 63'd0;
        s2_rnd_inc_c     = 63'd0;
        s2_rnd_inexact_c = 1'b0;
        s2_cvtmod_ovf_c  = 1'b0;

        shifted         = '0;
        norm_f23        = '0;
        exp_d           = '0;
        b_exp_s         = '0;
        rsh_s           = '0;
        rsh5            = '0;
        frac_bits_s     = '0;
        lsh5            = '0;
        frac_bits_d     = '0;
        rsh6            = '0;
        sig_ext         = '0;
        sub_shifted     = '0;
        sub_sticky_drop = 1'b0;
        frac_mask_d     = '0;
        frac_low_d      = '0;
        frac_mask_s     = '0;
        frac_low_s      = '0;
        int_part53      = '0;
        lsh_part53      = '0;
        is_unsigned     = 1'b0;

        case (op1_r)
            FPU_CVT_WS, FPU_CVT_WUS, FPU_CVT_WD, FPU_CVT_WUD: begin
                is_unsigned = (op1_r == FPU_CVT_WUS || op1_r == FPU_CVT_WUD);
                if (is_nan1_r) begin
                    s2_fast_done_c          = 1'b1;
                    s2_fast_flg_c[FFLAG_NV] = 1'b1;
                    s2_fast_int_c           = is_unsigned ? 32'hffff_ffff : 32'h7fff_ffff;
                end
                else if (is_inf1_r || uexp1_r >= 13'sd32) begin
                    s2_fast_done_c          = 1'b1;
                    s2_fast_flg_c[FFLAG_NV] = 1'b1;
                    if (is_unsigned) begin
                        s2_fast_int_c = sgn1_r ? 32'h0000_0000 : 32'hffff_ffff;
                    end
                    else begin
                        s2_fast_int_c = sgn1_r ? 32'h8000_0000 : 32'h7fff_ffff;
                    end
                end
                else if (is_zero1_r) begin
                    s2_fast_done_c = 1'b1;
                    s2_fast_int_c  = 32'd0;
                end
                else begin
                    if (uexp1_r < -13'sd1) begin
                        s2_int_mag_c = 33'd0;
                        s2_guard_c   = 1'b0;
                        s2_sticky_c  = 1'b1;
                    end
                    else if (uexp1_r == -13'sd1) begin
                        s2_int_mag_c = 33'd0;
                        s2_guard_c   = mant1_r[52];
                        s2_sticky_c  = |mant1_r[51:0];
                    end
                    else begin
                        shifted      = ({33'd0, mant1_r} << (uexp1_r[4:0] + 6'd1));
                        s2_int_mag_c = shifted[85:53];
                        s2_guard_c   = shifted[52];
                        s2_sticky_c  = |shifted[51:0];
                    end
                    s2_lsb_c = s2_int_mag_c[0];
                end
            end

            FPU_CVT_SW, FPU_CVT_SWU: begin
                s2_sgn_c = int_sgn1_r;
                if (int_abs1_r == 32'd0) begin
                    s2_fast_done_c = 1'b1;
                    s2_fast_fp_c   = box_f32(32'd0);
                end
                else begin
                    s2_norm32_c = int_abs1_r << int_lz1_r[4:0];
                    s2_exp_s_c  = 8'd158 - {2'b00, int_lz1_r};
                    s2_lsb_c    = s2_norm32_c[8];
                    s2_guard_c  = s2_norm32_c[7];
                    s2_sticky_c = |s2_norm32_c[6:0];
                end
            end

            FPU_CVT_DW, FPU_CVT_DWU: begin
                s2_fast_done_c = 1'b1;
                if (int_abs1_r == 32'd0) begin
                    s2_fast_fp_c = 64'd0;
                end
                else begin
                    s2_norm32_c  = int_abs1_r << int_lz1_r[4:0];
                    exp_d        = 11'd1054 - {5'd0, int_lz1_r};
                    s2_fast_fp_c = {int_sgn1_r, exp_d, s2_norm32_c[30:0], 21'd0};
                end
            end

            FPU_CVT_DS: begin
                s2_fast_done_c = 1'b1;
                if (is_nan1_r) begin
                    s2_fast_fp_c            = CANON_QNAN_D;
                    s2_fast_flg_c[FFLAG_NV] = is_snan1_r;
                end
                else if (is_inf1_r) begin
                    s2_fast_fp_c = {sgn1_r, 11'h7ff, 52'd0};
                end
                else if (is_zero1_r) begin
                    s2_fast_fp_c = {sgn1_r, 63'd0};
                end
                else if (f32_unboxed1_r[30:23] == 8'd0) begin
                    norm_f23     = f32_unboxed1_r[22:0] << (f32_lz1_r + 5'd1);
                    exp_d        = 11'd896 - {6'd0, f32_lz1_r};
                    s2_fast_fp_c = {sgn1_r, exp_d, norm_f23, 29'd0};
                end
                else begin
                    s2_fast_fp_c = {sgn1_r, 11'({3'd0, f32_unboxed1_r[30:23]}) + 11'd896, f32_unboxed1_r[22:0], 29'd0};
                end
            end

            FPU_CVT_SD: begin
                if (is_nan1_r) begin
                    s2_fast_done_c          = 1'b1;
                    s2_fast_fp_c            = box_f32(CANON_QNAN_S);
                    s2_fast_flg_c[FFLAG_NV] = is_snan1_r;
                end
                else if (is_inf1_r) begin
                    s2_fast_done_c = 1'b1;
                    s2_fast_fp_c   = box_f32({sgn1_r, 8'hff, 23'd0});
                end
                else if (is_zero1_r) begin
                    s2_fast_done_c = 1'b1;
                    s2_fast_fp_c   = box_f32({sgn1_r, 31'd0});
                end
                else begin
                    b_exp_s      = 13'({2'b00, fs1_r[62:52]}) - 13'sd896;
                    s2_b_exp_s_c = b_exp_s;
                    if (b_exp_s <= 13'sd0) begin
                        s2_sd_sub_c     = 1'b1;
                        s2_sd_unb_rnd_c = ieee_round_up(sgn1_r, fs1_r[29], fs1_r[28], |fs1_r[27:0], rm1_r);
                        s2_sd_all1_c    = (fs1_r[51:29] == 23'h7fffff);
                        if (b_exp_s < -13'sd24) begin
                            rsh5            = 5'd25;
                            sub_shifted     = 55'd0;
                            sub_sticky_drop = 1'b1;
                        end
                        else begin
                            rsh_s           = 13'sd1 - b_exp_s;
                            rsh5            = rsh_s[4:0];
                            sig_ext         = {1'b1, fs1_r[51:0], 2'b00};
                            sub_shifted     = sig_ext >> rsh5;
                            sub_sticky_drop = |(sig_ext & ((55'd1 << rsh5) - 55'd1));
                        end
                        s2_sd_sig_c = sub_shifted[54:31];
                        s2_lsb_c    = sub_shifted[31];
                        s2_guard_c  = sub_shifted[30];
                        s2_sticky_c = (|sub_shifted[29:0]) || sub_sticky_drop;
                    end
                    else begin
                        s2_sd_sub_c = 1'b0;
                        s2_sd_sig_c = {1'b1, fs1_r[51:29]};
                        s2_lsb_c    = fs1_r[29];
                        s2_guard_c  = fs1_r[28];
                        s2_sticky_c = |fs1_r[27:0];
                    end
                end
            end

            FPU_ROUND, FPU_ROUNDNX: begin
                if (dbl1_r) begin
                    if (is_nan1_r) begin
                        s2_fast_done_c          = 1'b1;
                        s2_fast_fp_c            = CANON_QNAN_D;
                        s2_fast_flg_c[FFLAG_NV] = is_snan1_r;
                    end
                    else if (is_inf1_r || is_zero1_r || uexp1_r >= 13'sd52) begin
                        s2_fast_done_c = 1'b1;
                        s2_fast_fp_c   = fs1_r;
                    end
                    else if (uexp1_r < 13'sd0) begin
                        s2_lsb_c         = 1'b0;
                        s2_guard_c       = (uexp1_r == -13'sd1);
                        s2_sticky_c      = (uexp1_r < -13'sd1) || (fs1_r[51:0] != 52'd0);
                        s2_rnd_base_c    = 63'd0;
                        s2_rnd_inc_c     = {11'd1023, 52'd0};
                        s2_rnd_inexact_c = 1'b1;
                    end
                    else begin
                        frac_bits_d      = 6'd52 - uexp1_r[5:0];
                        frac_mask_d      = (52'd1 << frac_bits_d) - 52'd1;
                        frac_low_d       = fs1_r[51:0] & frac_mask_d;
                        s2_lsb_c         = (frac_bits_d == 6'd52) ? 1'b1 : fs1_r[frac_bits_d];
                        s2_guard_c       = fs1_r[frac_bits_d - 6'd1];
                        s2_sticky_c      = (frac_bits_d > 6'd1) &&
                                           |(fs1_r[51:0] & ((52'd1 << (frac_bits_d - 6'd1)) - 52'd1));
                        s2_rnd_inexact_c = (frac_low_d != 52'd0);
                        s2_rnd_base_c    = {fs1_r[62:52], fs1_r[51:0] & ~frac_mask_d};
                        s2_rnd_inc_c     = (63'd1 << frac_bits_d);
                    end
                end
                else begin
                    if (is_nan1_r) begin
                        s2_fast_done_c          = 1'b1;
                        s2_fast_fp_c            = box_f32(CANON_QNAN_S);
                        s2_fast_flg_c[FFLAG_NV] = is_snan1_r;
                    end
                    else if (is_inf1_r || is_zero1_r || uexp1_r >= 13'sd23) begin
                        s2_fast_done_c = 1'b1;
                        s2_fast_fp_c   = box_f32(f32_unboxed1_r);
                    end
                    else if (uexp1_r < 13'sd0) begin
                        s2_lsb_c         = 1'b0;
                        s2_guard_c       = (uexp1_r == -13'sd1);
                        s2_sticky_c      = (uexp1_r < -13'sd1) || (f32_unboxed1_r[22:0] != 23'd0);
                        s2_rnd_base_c    = 63'd0;
                        s2_rnd_inc_c     = {32'd0, 8'd127, 23'd0};
                        s2_rnd_inexact_c = 1'b1;
                    end
                    else begin
                        frac_bits_s      = 5'd23 - uexp1_r[4:0];
                        frac_mask_s      = (23'd1 << frac_bits_s) - 23'd1;
                        frac_low_s       = f32_unboxed1_r[22:0] & frac_mask_s;
                        s2_lsb_c         = (frac_bits_s == 5'd23) ? 1'b1 : f32_unboxed1_r[frac_bits_s];
                        s2_guard_c       = f32_unboxed1_r[frac_bits_s - 5'd1];
                        s2_sticky_c      = (frac_bits_s > 5'd1) &&
                                           |(f32_unboxed1_r[22:0] & ((23'd1 << (frac_bits_s - 5'd1)) - 23'd1));
                        s2_rnd_inexact_c = (frac_low_s != 23'd0);
                        s2_rnd_base_c    = {32'd0, f32_unboxed1_r[30:23], f32_unboxed1_r[22:0] & ~frac_mask_s};
                        s2_rnd_inc_c     = {32'd0, (31'd1 << frac_bits_s)};
                    end
                end
            end

            FPU_CVTMOD: begin
                if (is_nan1_r || is_inf1_r) begin
                    s2_fast_done_c          = 1'b1;
                    s2_fast_int_c           = 32'd0;
                    s2_fast_flg_c[FFLAG_NV] = 1'b1;
                end
                else if (is_zero1_r) begin
                    s2_fast_done_c = 1'b1;
                    s2_fast_int_c  = 32'd0;
                end
                else begin
                    if (uexp1_r < 13'sd0) begin
                        s2_int_mag_c     = 33'd0;
                        s2_rnd_inexact_c = 1'b1;
                        s2_cvtmod_ovf_c  = 1'b0;
                    end
                    else if (uexp1_r <= 13'sd52) begin
                        rsh6             = 6'd52 - uexp1_r[5:0];
                        int_part53       = mant1_r >> rsh6;
                        s2_int_mag_c     = {1'b0, int_part53[31:0]};
                        s2_rnd_inexact_c = |(mant1_r & ((53'd1 << rsh6) - 53'd1));
                        s2_cvtmod_ovf_c  = (!sgn1_r && int_part53 >= 53'h0000_0000_8000_0000) ||
                                           ( sgn1_r && int_part53 >  53'h0000_0000_8000_0000);
                    end
                    else if (uexp1_r <= 13'sd83) begin
                        lsh5             = 5'(uexp1_r - 13'sd52);
                        lsh_part53       = mant1_r << lsh5;
                        s2_int_mag_c     = {1'b0, lsh_part53[31:0]};
                        s2_rnd_inexact_c = 1'b0;
                        s2_cvtmod_ovf_c  = 1'b1;
                    end
                    else begin
                        s2_int_mag_c     = 33'd0;
                        s2_rnd_inexact_c = 1'b0;
                        s2_cvtmod_ovf_c  = 1'b1;
                    end
                end
            end

            default: begin
            end
        endcase
    end

    // Stage 2 registers
    logic               v2_r;
    fpu_subop_t         op2_r;
    logic               dbl2_r;
    logic [2:0]         rm2_r;
    logic               s2_fast_done_r;
    logic [63:0]        s2_fast_fp_r;
    logic [31:0]        s2_fast_int_r;
    logic [4:0]         s2_fast_flg_r;
    logic               s2_sgn_r;
    logic               s2_guard_r;
    logic               s2_sticky_r;
    logic               s2_lsb_r;
    logic [32:0]        s2_int_mag_r;
    logic [31:0]        s2_norm32_r;
    logic [7:0]         s2_exp_s_r;
    logic signed [12:0] s2_b_exp_s_r;
    logic               s2_sd_sub_r;
    logic [23:0]        s2_sd_sig_r;
    logic               s2_sd_unb_rnd_r;
    logic               s2_sd_all1_r;
    logic [62:0]        s2_rnd_base_r;
    logic [62:0]        s2_rnd_inc_r;
    logic               s2_rnd_inexact_r;
    logic               s2_cvtmod_ovf_r;

    // =========================================================================
    // Stage 2 -> Stage 3: Rounding, range-check/clamp, pack & flags
    // =========================================================================
    logic [63:0] fp3_c;
    logic [31:0] int3_c;
    logic [4:0]  flg3_c;

    always_comb begin
        logic               rnd_up;
        logic               inexact;
        logic               is_unsigned;
        logic               out_of_range;
        logic               tiny_after;
        logic [32:0]        mag_rnd;
        logic [24:0]        mant_r25;
        logic [24:0]        sub_rnd_s;
        logic [24:0]        norm_rnd_s;
        logic signed [12:0] fin_exp_s;
        logic [62:0]        sum63;
        logic [30:0]        sum31;

        fp3_c        = 64'd0;
        int3_c       = 32'd0;
        flg3_c       = 5'd0;
        rnd_up       = ieee_round_up(s2_sgn_r, s2_lsb_r, s2_guard_r, s2_sticky_r, rm2_r);
        inexact      = s2_guard_r || s2_sticky_r;
        is_unsigned  = 1'b0;
        out_of_range = 1'b0;
        tiny_after   = 1'b0;
        mag_rnd      = 33'd0;
        mant_r25     = 25'd0;
        sub_rnd_s    = 25'd0;
        norm_rnd_s   = 25'd0;
        fin_exp_s    = 13'sd0;
        sum63        = 63'd0;
        sum31        = 31'd0;

        if (s2_fast_done_r) begin
            fp3_c  = s2_fast_fp_r;
            int3_c = s2_fast_int_r;
            flg3_c = s2_fast_flg_r;
        end
        else begin
            case (op2_r)
                FPU_CVT_WS, FPU_CVT_WUS, FPU_CVT_WD, FPU_CVT_WUD: begin
                    is_unsigned = (op2_r == FPU_CVT_WUS || op2_r == FPU_CVT_WUD);
                    mag_rnd     = s2_int_mag_r + {32'd0, rnd_up};
                    if (is_unsigned) begin
                        out_of_range = (s2_sgn_r && mag_rnd != 33'd0) || (!s2_sgn_r && mag_rnd[32]);
                        if (out_of_range) begin
                            flg3_c[FFLAG_NV] = 1'b1;
                            int3_c           = s2_sgn_r ? 32'h0000_0000 : 32'hffff_ffff;
                        end
                        else begin
                            flg3_c[FFLAG_NX] = inexact;
                            int3_c           = mag_rnd[31:0];
                        end
                    end
                    else begin
                        out_of_range = (!s2_sgn_r && mag_rnd >= 33'h0_8000_0000) ||
                                       ( s2_sgn_r && mag_rnd >  33'h0_8000_0000);
                        if (out_of_range) begin
                            flg3_c[FFLAG_NV] = 1'b1;
                            int3_c           = s2_sgn_r ? 32'h8000_0000 : 32'h7fff_ffff;
                        end
                        else begin
                            flg3_c[FFLAG_NX] = inexact;
                            int3_c           = s2_sgn_r ? (~mag_rnd[31:0] + 32'd1) : mag_rnd[31:0];
                        end
                    end
                end

                FPU_CVT_SW, FPU_CVT_SWU: begin
                    mant_r25 = {1'b0, s2_norm32_r[31:8]} + {24'd0, rnd_up};
                    if (mant_r25[24]) begin
                        fp3_c = box_f32({s2_sgn_r, s2_exp_s_r + 8'd1, mant_r25[23:1]});
                    end
                    else begin
                        fp3_c = box_f32({s2_sgn_r, s2_exp_s_r, mant_r25[22:0]});
                    end
                    flg3_c[FFLAG_NX] = inexact;
                end

                FPU_CVT_SD: begin
                    if (s2_sd_sub_r) begin
                        sub_rnd_s  = {1'b0, s2_sd_sig_r} + {24'd0, rnd_up};
                        tiny_after = (s2_b_exp_s_r < 13'sd0) || !(s2_sd_all1_r && s2_sd_unb_rnd_r);
                        if (sub_rnd_s[23]) begin
                            fp3_c = box_f32({s2_sgn_r, 8'd1, 23'd0});
                        end
                        else begin
                            fp3_c = box_f32({s2_sgn_r, 8'd0, sub_rnd_s[22:0]});
                        end
                        flg3_c[FFLAG_NX] = inexact;
                        flg3_c[FFLAG_UF] = inexact && tiny_after;
                    end
                    else begin
                        norm_rnd_s = {1'b0, s2_sd_sig_r} + {24'd0, rnd_up};
                        fin_exp_s  = s2_b_exp_s_r + {12'd0, norm_rnd_s[24]};
                        if (fin_exp_s >= 13'sd255) begin
                            flg3_c[FFLAG_OF] = 1'b1;
                            flg3_c[FFLAG_NX] = 1'b1;
                            if (rm2_r == RM_RTZ || (rm2_r == RM_RDN && !s2_sgn_r) || (rm2_r == RM_RUP && s2_sgn_r)) begin
                                fp3_c = box_f32({s2_sgn_r, 8'hfe, 23'h7fffff});
                            end
                            else begin
                                fp3_c = box_f32({s2_sgn_r, 8'hff, 23'd0});
                            end
                        end
                        else begin
                            flg3_c[FFLAG_NX] = inexact;
                            fp3_c            = box_f32({s2_sgn_r, fin_exp_s[7:0],
                                                        norm_rnd_s[24] ? norm_rnd_s[23:1] : norm_rnd_s[22:0]});
                        end
                    end
                end

                FPU_ROUND, FPU_ROUNDNX: begin
                    if (dbl2_r) begin
                        sum63 = s2_rnd_base_r + (rnd_up ? s2_rnd_inc_r : 63'd0);
                        fp3_c = {s2_sgn_r, sum63};
                    end
                    else begin
                        sum31 = s2_rnd_base_r[30:0] + (rnd_up ? s2_rnd_inc_r[30:0] : 31'd0);
                        fp3_c = box_f32({s2_sgn_r, sum31});
                    end
                    flg3_c[FFLAG_NX] = (op2_r == FPU_ROUNDNX) && s2_rnd_inexact_r;
                end

                FPU_CVTMOD: begin
                    int3_c           = s2_sgn_r ? (~s2_int_mag_r[31:0] + 32'd1) : s2_int_mag_r[31:0];
                    flg3_c[FFLAG_NV] = s2_cvtmod_ovf_r;
                    flg3_c[FFLAG_NX] = !s2_cvtmod_ovf_r && s2_rnd_inexact_r;
                end

                default: begin
                end
            endcase
        end
    end

    // Stage 3 registers
    logic        v3_r;
    logic [63:0] fp3_r;
    logic [31:0] int3_r;
    logic [4:0]  flg3_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            v1_r             <= 1'b0;
            op1_r            <= FPU_CVT_WS;
            dbl1_r           <= 1'b0;
            rm1_r            <= 3'd0;
            fs1_r            <= '0;
            int_abs1_r       <= '0;
            int_sgn1_r       <= 1'b0;
            int_lz1_r        <= '0;
            f32_lz1_r        <= '0;
            f32_unboxed1_r   <= '0;
            sgn1_r           <= 1'b0;
            is_zero1_r       <= 1'b0;
            is_inf1_r        <= 1'b0;
            is_nan1_r        <= 1'b0;
            is_snan1_r       <= 1'b0;
            uexp1_r          <= '0;
            mant1_r          <= '0;
            v2_r             <= 1'b0;
            op2_r            <= FPU_CVT_WS;
            dbl2_r           <= 1'b0;
            rm2_r            <= 3'd0;
            s2_fast_done_r   <= 1'b0;
            s2_fast_fp_r     <= '0;
            s2_fast_int_r    <= '0;
            s2_fast_flg_r    <= '0;
            s2_sgn_r         <= 1'b0;
            s2_guard_r       <= 1'b0;
            s2_sticky_r      <= 1'b0;
            s2_lsb_r         <= 1'b0;
            s2_int_mag_r     <= '0;
            s2_norm32_r      <= '0;
            s2_exp_s_r       <= '0;
            s2_b_exp_s_r     <= '0;
            s2_sd_sub_r      <= 1'b0;
            s2_sd_sig_r      <= '0;
            s2_sd_unb_rnd_r  <= 1'b0;
            s2_sd_all1_r     <= 1'b0;
            s2_rnd_base_r    <= '0;
            s2_rnd_inc_r     <= '0;
            s2_rnd_inexact_r <= 1'b0;
            s2_cvtmod_ovf_r  <= 1'b0;
            v3_r             <= 1'b0;
            fp3_r            <= '0;
            int3_r           <= '0;
            flg3_r           <= '0;
        end
        else begin
            v1_r <= in_valid;
            if (in_valid) begin
                op1_r          <= op;
                dbl1_r         <= fp_double;
                rm1_r          <= rm;
                fs1_r          <= fs1;
                int_abs1_r     <= int_abs_c;
                int_sgn1_r     <= int_sgn_c;
                int_lz1_r      <= int_lz_c;
                f32_lz1_r      <= f32_lz_c;
                f32_unboxed1_r <= f32_unboxed_c;
                sgn1_r         <= sgn_c;
                is_zero1_r     <= is_zero_c;
                is_inf1_r      <= is_inf_c;
                is_nan1_r      <= is_nan_c;
                is_snan1_r     <= is_snan_c;
                uexp1_r        <= uexp_c;
                mant1_r        <= mant_c;
            end

            v2_r <= v1_r;
            if (v1_r) begin
                op2_r            <= op1_r;
                dbl2_r           <= dbl1_r;
                rm2_r            <= rm1_r;
                s2_fast_done_r   <= s2_fast_done_c;
                s2_fast_fp_r     <= s2_fast_fp_c;
                s2_fast_int_r    <= s2_fast_int_c;
                s2_fast_flg_r    <= s2_fast_flg_c;
                s2_sgn_r         <= s2_sgn_c;
                s2_guard_r       <= s2_guard_c;
                s2_sticky_r      <= s2_sticky_c;
                s2_lsb_r         <= s2_lsb_c;
                s2_int_mag_r     <= s2_int_mag_c;
                s2_norm32_r      <= s2_norm32_c;
                s2_exp_s_r       <= s2_exp_s_c;
                s2_b_exp_s_r     <= s2_b_exp_s_c;
                s2_sd_sub_r      <= s2_sd_sub_c;
                s2_sd_sig_r      <= s2_sd_sig_c;
                s2_sd_unb_rnd_r  <= s2_sd_unb_rnd_c;
                s2_sd_all1_r     <= s2_sd_all1_c;
                s2_rnd_base_r    <= s2_rnd_base_c;
                s2_rnd_inc_r     <= s2_rnd_inc_c;
                s2_rnd_inexact_r <= s2_rnd_inexact_c;
                s2_cvtmod_ovf_r  <= s2_cvtmod_ovf_c;
            end

            v3_r <= v2_r;
            if (v2_r) begin
                fp3_r  <= fp3_c;
                int3_r <= int3_c;
                flg3_r <= flg3_c;
            end
        end
    end

    assign out_valid  = v3_r;
    assign fp_result  = fp3_r;
    assign int_result = int3_r;
    assign fflags     = flg3_r;
endmodule
