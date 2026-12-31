`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Complete IEEE-754 RV32F + RV32D Floating-Point Unit for Vortex.
//
// Pipelined for high Artix-7 Fmax (>160 MHz) with compact LUT footprint:
//   - Shared Unpack front-end (S0 -> U1): unpacks NaN-boxed .S or .D inputs
//     using hierarchical binary-tree LZC into registered U1 operands.
//   - Fast / Convert sub-unit (U1 -> FAST -> OUT, 3 cycles): FSGNJ/N/X,
//     FMIN/FMAX, FEQ/FLT/FLE, FCLASS, FMV.X.W, FMV.W.X, FCVT.*.
//   - Unified 6-cycle pipelined FMA (U1 -> S1 -> S2 -> S3 -> S4 -> OUT,
//     1 op/cycle throughput): S1 uses 9 independent DSP48E1 PREG=1 partial
//     products in parallel with C alignment; S2 sums the 9 products via a
//     2-level tree; S3 performs 164-bit add/sub; S4 runs hierarchical tree
//     LZC164 + 164-bit normalize shift; OUT runs the single shared rounder.
//   - Non-blocking iterative FDIV (radix-4 with precomputed 3*den) and FSQRT
//     (1-bit/cycle restoring), feeding the same shared rounder into OUT.
//   - Outputs (valid_out, rd_out, rd_fp_out, result_out, fflags_out) are
//     registered in OUT so core E1 bypass sees zero combinational FPU delay.
module vortex_fpu (
    input  logic                     clk,
    input  logic                     n_rst,
    input  logic                     flush,

    input  logic                     valid_in,
    output logic                     ready_in,
    input  core_uarch_pkg::fpu_op_t  op_in,
    input  logic                     is_double_in,
    input  logic [2:0]               rm_in,
    input  logic [4:0]               rd_in,
    input  logic                     rd_fp_in,
    input  logic [63:0]              fa_in,    // rs1 (FP only; never muxed with int bypass)
    input  logic [31:0]              int_a_in, // rs1 (int, for FMV.W.X and FCVT.S/D.W/WU)
    input  logic [63:0]              fb_in,    // rs2 (FP)
    input  logic [63:0]              fc_in,    // rs3 (FP, for FMA)

    output logic                     busy,    // Any FPU op in flight (including OUT)
    output logic                     fma_wb_next_valid,
    output logic [4:0]               fma_wb_next_rd,
    output logic                     valid_out,
    output logic [4:0]               rd_out,
    output logic                     rd_fp_out,
    output logic [63:0]              result_out,
    output logic [4:0]               fflags_out
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    localparam logic [31:0] QNAN_S = 32'h7fc0_0000;
    localparam logic [63:0] QNAN_D = 64'h7ff8_0000_0000_0000;

    typedef enum logic [1:0] {
        KIND_FAST = 2'd0,
        KIND_FMA  = 2'd1,
        KIND_DIV  = 2'd2
    } fpu_kind_t;

    // -------------------------------------------------------------------------
    // Hierarchical binary-tree LZCs, staged shifters, unpacker and IEEE rounder
    // -------------------------------------------------------------------------
    typedef struct packed {
        logic       nz;
        logic [3:0] cnt;
    } lzc16_t;

    function automatic lzc16_t lzc16(input logic [15:0] v);
        lzc16_t r;
        logic [3:0] g_nz;
        logic [1:0] g_cnt [4];
        for (int g = 0; g < 4; g++) begin
            logic [3:0] nib;
            nib = v[g * 4 +: 4];
            g_nz[g] = |nib;
            if (nib[3]) begin
                g_cnt[g] = 2'd0;
            end
            else if (nib[2]) begin
                g_cnt[g] = 2'd1;
            end
            else if (nib[1]) begin
                g_cnt[g] = 2'd2;
            end
            else begin
                g_cnt[g] = 2'd3;
            end
        end
        r.nz = |g_nz;
        if (g_nz[3]) begin
            r.cnt = {2'd0, g_cnt[3]};
        end
        else if (g_nz[2]) begin
            r.cnt = {2'd1, g_cnt[2]};
        end
        else if (g_nz[1]) begin
            r.cnt = {2'd2, g_cnt[1]};
        end
        else begin
            r.cnt = {2'd3, g_cnt[0]};
        end
        return r;
    endfunction

    function automatic logic [5:0] lzc32(input logic [31:0] v);
        lzc16_t hi, lo;
        hi = lzc16(v[31:16]);
        lo = lzc16(v[15:0]);
        if (hi.nz) begin
            return {2'b00, hi.cnt};
        end
        else if (lo.nz) begin
            return {2'b01, lo.cnt};
        end
        else begin
            return 6'd32;
        end
    endfunction

    function automatic logic [5:0] lzc53(input logic [52:0] v);
        lzc16_t c3, c2, c1, c0;
        // Pack 53 bits MSB-aligned into 64 bits: [52:37], [36:21], [20:5], {[4:0], 11'b0}.
        c3 = lzc16(v[52:37]);
        c2 = lzc16(v[36:21]);
        c1 = lzc16(v[20:5]);
        c0 = lzc16({v[4:0], 11'b0});
        if (c3.nz) begin
            return {2'd0, c3.cnt};
        end
        else if (c2.nz) begin
            return {2'd1, c2.cnt};
        end
        else if (c1.nz) begin
            return {2'd2, c1.cnt};
        end
        else if (c0.nz) begin
            return {2'd3, c0.cnt};
        end
        else begin
            return 6'd53;
        end
    endfunction

    function automatic logic [7:0] lzc164(input logic [163:0] v);
        lzc16_t c [11];
        logic [175:0] pad;
        pad = {v, 12'b0};
        for (int i = 0; i < 11; i++) begin
            c[i] = lzc16(pad[175 - i * 16 -: 16]);
        end
        if (c[0].nz) begin
            return {4'd0, c[0].cnt};
        end
        else if (c[1].nz) begin
            return {4'd1, c[1].cnt};
        end
        else if (c[2].nz) begin
            return {4'd2, c[2].cnt};
        end
        else if (c[3].nz) begin
            return {4'd3, c[3].cnt};
        end
        else if (c[4].nz) begin
            return {4'd4, c[4].cnt};
        end
        else if (c[5].nz) begin
            return {4'd5, c[5].cnt};
        end
        else if (c[6].nz) begin
            return {4'd6, c[6].cnt};
        end
        else if (c[7].nz) begin
            return {4'd7, c[7].cnt};
        end
        else if (c[8].nz) begin
            return {4'd8, c[8].cnt};
        end
        else if (c[9].nz) begin
            return {4'd9, c[9].cnt};
        end
        else if (c[10].nz) begin
            return {4'd10, c[10].cnt};
        end
        else begin
            return 8'd164;
        end
    endfunction

    typedef struct packed {
        logic               sign;
        logic signed [12:0] exp;      // Unbiased exponent for normalized mantissa
        logic [52:0]        mant;     // Normalized 53-bit significand (bit 52 = 1 if nonzero)
        logic               is_zero;
        logic               is_sub;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
        logic               is_qnan;
    } fp_unpacked_t;

    // Unpack a 64-bit FP register as either .D or NaN-boxed .S.
    // Normalizes subnormals so mant[52]==1 for all finite nonzero values.
    function automatic fp_unpacked_t unpack_fp(input logic [63:0] raw, input logic is_d);
        fp_unpacked_t u;
        logic [31:0] s_bits;
        logic [10:0] raw_exp;
        logic [51:0] raw_frac;
        logic [52:0] raw_mant;
        logic [5:0]  lz;
        u = '0;
        if (is_d) begin
            u.sign   = raw[63];
            raw_exp  = raw[62:52];
            raw_frac = raw[51:0];
            if (raw_exp == 11'h7ff) begin
                if (raw_frac == 52'b0) begin
                    u.is_inf = 1'b1;
                end
                else begin
                    u.is_nan  = 1'b1;
                    u.is_qnan = raw_frac[51];
                    u.is_snan = !raw_frac[51];
                end
            end
            else if (raw_exp == 11'h000) begin
                if (raw_frac == 52'b0) begin
                    u.is_zero = 1'b1;
                    u.exp = -13'sd1022;
                end
                else begin
                    u.is_sub = 1'b1;
                    raw_mant = {1'b0, raw_frac};
                    lz = lzc53(raw_mant);
                    u.mant = raw_mant << lz;
                    u.exp  = -13'sd1022 - $signed({7'b0, lz});
                end
            end
            else begin
                u.mant = {1'b1, raw_frac};
                u.exp  = $signed({2'b0, raw_exp}) - 13'sd1023;
            end
        end
        else begin
            s_bits = (&raw[63:32]) ? raw[31:0] : QNAN_S;
            u.sign = s_bits[31];
            if (s_bits[30:23] == 8'hff) begin
                if (s_bits[22:0] == 23'b0) begin
                    u.is_inf = 1'b1;
                end
                else begin
                    u.is_nan  = 1'b1;
                    u.is_qnan = s_bits[22];
                    u.is_snan = !s_bits[22];
                end
            end
            else if (s_bits[30:23] == 8'h00) begin
                if (s_bits[22:0] == 23'b0) begin
                    u.is_zero = 1'b1;
                    u.exp = -13'sd126;
                end
                else begin
                    u.is_sub = 1'b1;
                    raw_mant = {1'b0, s_bits[22:0], 29'b0};
                    lz = lzc53(raw_mant);
                    u.mant = raw_mant << lz;
                    u.exp  = -13'sd126 - $signed({7'b0, lz});
                end
            end
            else begin
                u.mant = {1'b1, s_bits[22:0], 29'b0};
                u.exp  = $signed({5'b0, s_bits[30:23]}) - 13'sd127;
            end
        end
        return u;
    endfunction

    function automatic logic round_inc(
        input logic       sign,
        input logic       lsb,
        input logic       g,
        input logic       r,
        input logic       st,
        input logic [2:0] rm
    );
        logic any_rem;
        any_rem = g | r | st;
        case (rm)
            RM_RNE:  return g && (r || st || lsb);
            RM_RTZ:  return 1'b0;
            RM_RDN:  return sign && any_rem;
            RM_RUP:  return !sign && any_rem;
            RM_RMM:  return g;
            default: return 1'b0;
        endcase
    endfunction

    typedef struct packed {
        logic [54:0] data;
        logic        sticky;
    } rsh55_t;

    // Compact staged right-shifter returning both shifted value and sticky OR.
    function automatic rsh55_t rshift55_sticky(input logic [54:0] v, input logic [5:0] sh);
        rsh55_t res;
        logic [54:0] d;
        logic        s;
        d = v;
        s = 1'b0;
        if (sh[5]) begin
            s = s | (|d[31:0]);
            d = {32'b0, d[54:32]};
        end
        if (sh[4]) begin
            s = s | (|d[15:0]);
            d = {16'b0, d[54:16]};
        end
        if (sh[3]) begin
            s = s | (|d[7:0]);
            d = {8'b0, d[54:8]};
        end
        if (sh[2]) begin
            s = s | (|d[3:0]);
            d = {4'b0, d[54:4]};
        end
        if (sh[1]) begin
            s = s | (|d[1:0]);
            d = {2'b0, d[54:2]};
        end
        if (sh[0]) begin
            s = s | d[0];
            d = {1'b0, d[54:1]};
        end
        res.data   = d;
        res.sticky = s;
        return res;
    endfunction

    typedef struct packed {
        logic [63:0] result;
        logic [4:0]  fflags;
    } fp_round_out_t;

    // Exact IEEE-754 rounder + packer (after-rounding tininess detection).
    function automatic fp_round_out_t ieee_round_pack(
        input logic               sign,
        input logic signed [12:0] exp,
        input logic [54:0]        mant55,   // [54:2]=53b mant, [1]=guard, [0]=round
        input logic               sticky_in,
        input logic               is_d,
        input logic [2:0]         rm
    );
        fp_round_out_t out;
        logic signed [12:0] emin;
        logic signed [12:0] emax;
        logic signed [12:0] bias;
        logic               unb_inc;
        logic               tiny_after_round;
        logic signed [12:0] sub_shift;
        logic [54:0]        work_mant;
        logic               work_st;
        logic               lsb, g, r, st;
        logic               inexact;
        logic               inc;
        logic [53:0]        rounded_m;
        logic signed [12:0] final_exp;
        logic [52:0]        final_m;
        logic               ovf_to_max;

        out = '0;
        emin = is_d ? -13'sd1022 : -13'sd126;
        emax = is_d ?  13'sd1023 :  13'sd127;
        bias = is_d ?  13'sd1023 :  13'sd127;

        if (is_d) begin
            unb_inc = round_inc(sign, mant55[2], mant55[1], mant55[0], sticky_in, rm);
            tiny_after_round = (exp < (emin - 13'sd1)) ||
                               ((exp == (emin - 13'sd1)) && !((&mant55[54:2]) && unb_inc));
        end
        else begin
            logic s_g, s_r, s_st;
            s_g  = mant55[30];
            s_r  = mant55[29];
            s_st = (|mant55[28:0]) | sticky_in;
            unb_inc = round_inc(sign, mant55[31], s_g, s_r, s_st, rm);
            tiny_after_round = (exp < (emin - 13'sd1)) ||
                               ((exp == (emin - 13'sd1)) && !((&mant55[54:31]) && unb_inc));
        end

        sub_shift = emin - exp;
        if (exp < emin) begin
            if (sub_shift >= 13'sd56) begin
                work_mant = 55'b0;
                work_st   = (|mant55) | sticky_in;
            end
            else begin
                rsh55_t rs;
                rs = rshift55_sticky(mant55, sub_shift[5:0]);
                work_mant = rs.data;
                work_st   = rs.sticky | sticky_in;
            end
            final_exp = emin;
        end
        else begin
            work_mant = mant55;
            work_st   = sticky_in;
            final_exp = exp;
        end

        if (is_d) begin
            lsb = work_mant[2];
            g   = work_mant[1];
            r   = work_mant[0];
            st  = work_st;
            inexact = g | r | st;
            inc = round_inc(sign, lsb, g, r, st, rm);
            rounded_m = {1'b0, work_mant[54:2]} + {53'b0, inc};
            if (rounded_m[53]) begin
                final_m   = rounded_m[53:1];
                final_exp = final_exp + 13'sd1;
            end
            else begin
                final_m = rounded_m[52:0];
            end
        end
        else begin
            lsb = work_mant[31];
            g   = work_mant[30];
            r   = work_mant[29];
            st  = (|work_mant[28:0]) | work_st;
            inexact = g | r | st;
            inc = round_inc(sign, lsb, g, r, st, rm);
            rounded_m = {30'b0, work_mant[54:31]} + {53'b0, inc};
            if (rounded_m[24]) begin
                final_m   = {rounded_m[24:1], 29'b0};
                final_exp = final_exp + 13'sd1;
            end
            else begin
                final_m = {rounded_m[23:0], 29'b0};
            end
        end

        ovf_to_max = (rm == RM_RTZ) || (rm == RM_RDN && !sign) || (rm == RM_RUP && sign);

        if (final_exp > emax) begin
            out.fflags = 5'b00101; // OF | NX
            if (is_d) begin
                out.result = ovf_to_max ? {sign, 11'h7fe, 52'hffff_ffff_ffff_f}
                                        : {sign, 11'h7ff, 52'b0};
            end
            else begin
                out.result = ovf_to_max ? {32'hffff_ffff, sign, 8'hfe, 23'h7f_ffff}
                                        : {32'hffff_ffff, sign, 8'hff, 23'b0};
            end
        end
        else if (final_m[52] == 1'b0) begin
            out.fflags = {3'b0, (tiny_after_round && inexact), inexact};
            if (is_d) begin
                out.result = {sign, 11'h000, final_m[51:0]};
            end
            else begin
                out.result = {32'hffff_ffff, sign, 8'h00, final_m[51:29]};
            end
        end
        else begin
            logic signed [12:0] biased_e;
            biased_e = final_exp + bias;
            out.fflags = {3'b0, (tiny_after_round && inexact), inexact};
            if (is_d) begin
                out.result = {sign, biased_e[10:0], final_m[51:0]};
            end
            else begin
                out.result = {32'hffff_ffff, sign, biased_e[7:0], final_m[51:29]};
            end
        end
        return out;
    endfunction

    // -------------------------------------------------------------------------
    // Stage 0: Raw input capture -> U0 registers -> Unpack -> U1 registers
    // Registering raw inputs in U0 keeps unpack_fp (lzc53 + 53-bit shift)
    // completely isolated inside the FPU from core E1 routing.
    // -------------------------------------------------------------------------
    logic is_fma_in;
    logic is_div_in;
    fpu_kind_t kind_in;

    assign is_fma_in = op_in inside {
        FPU_ADD, FPU_SUB, FPU_MUL, FPU_FMADD, FPU_FMSUB, FPU_FNMSUB, FPU_FNMADD
    };
    assign is_div_in = op_in inside {FPU_DIV, FPU_SQRT};
    assign kind_in   = is_fma_in ? KIND_FMA : (is_div_in ? KIND_DIV : KIND_FAST);

    // U0 raw input capture registers (pure FFs directly at FPU boundary).
    logic        u0_v;
    fpu_kind_t   u0_kind;
    fpu_op_t     u0_op;
    logic        u0_d;
    logic [2:0]  u0_rm;
    logic [4:0]  u0_rd;
    logic        u0_rdfp;
    logic [63:0] u0_fa, u0_fb, u0_fc;
    logic [31:0] u0_int_a;

    fp_unpacked_t ua_in, ub_in, uc_in;
    logic unpack_a_is_d;
    assign unpack_a_is_d = (u0_op == FPU_CVT_S_D) ? 1'b1 :
                           (u0_op == FPU_CVT_D_S) ? 1'b0 : u0_d;
    assign ua_in = unpack_fp(u0_fa, unpack_a_is_d);
    assign ub_in = unpack_fp(u0_fb, u0_d);
    assign uc_in = unpack_fp(u0_fc, u0_d);

    // U1 registers (pure FFs feeding Fast, FMA S1, and DIV/SQRT setup).
    logic         u1_v;
    fpu_kind_t    u1_kind;
    fpu_op_t      u1_op;
    logic         u1_d;
    logic [2:0]   u1_rm;
    logic [4:0]   u1_rd;
    logic         u1_rdfp;
    fp_unpacked_t u1_a, u1_b, u1_c;
    logic [63:0]  u1_fa, u1_fb;
    logic [31:0]  u1_int_a;

    // =========================================================================
    // SUB-UNIT 1: Fast / Convert Path (U1 -> fast_r -> RND1/RND2 -> OUT)
    // =========================================================================
    logic               fast_v_r;
    logic [4:0]         fast_rd_r;
    logic               fast_rdfp_r;
    logic [63:0]        fast_res_r;
    logic [4:0]         fast_flg_r;
    logic               fast_need_rnd_r;
    logic               fast_cvt_int_r;
    logic               fast_rnd_sign_r;
    logic signed [12:0] fast_rnd_exp_r;
    logic [54:0]        fast_rnd_mant55_r;
    logic               fast_rnd_d_r;
    logic [2:0]         fast_rnd_rm_r;

    logic [63:0]        fast_res_comb;
    logic [4:0]         fast_flg_comb;
    logic               fast_need_rnd_comb;
    logic               fast_cvt_int_comb;
    logic               fast_rnd_sign_comb;
    logic signed [12:0] fast_rnd_exp_comb;
    logic [54:0]        fast_rnd_mant55_comb;
    logic               fast_rnd_d_comb;
    logic [2:0]         fast_rnd_rm_comb;

    always_comb begin : fast_path_comb
        logic [31:0] a32, b32;
        logic        a_lt_b, a_eq_b, any_nan, any_snan;
        logic        mag_eq, mag_lt;
        logic [63:0] qnan_out;
        logic [63:0] a_boxed, b_boxed;
        logic        pick_neg, pick_a;
        logic [9:0]  cls;
        logic        is_signed, neg;
        logic [31:0] mag, norm32;
        logic [5:0]  lz;
        logic        is_unsigned;
        logic [31:0] sat_pos, sat_neg;
        logic        g, r_bit, st;
        logic [31:0] mag32;
        logic signed [12:0] rsh;
        logic signed [12:0] biased_e;
        rsh55_t      rs_i;

        fast_res_comb        = 64'b0;
        fast_flg_comb        = 5'b0;
        fast_need_rnd_comb   = 1'b0;
        fast_cvt_int_comb    = 1'b0;
        fast_rnd_sign_comb   = 1'b0;
        fast_rnd_exp_comb    = 13'sd0;
        fast_rnd_mant55_comb = 55'b0;
        fast_rnd_d_comb      = 1'b0;
        fast_rnd_rm_comb     = 3'b0;
        mag_eq               = 1'b0;
        mag_lt               = 1'b0;
        pick_neg             = 1'b0;
        pick_a               = 1'b0;
        cls                  = 10'b0;
        is_signed            = 1'b0;
        neg                  = 1'b0;
        mag                  = 32'b0;
        norm32               = 32'b0;
        lz                   = 6'b0;
        is_unsigned          = 1'b0;
        sat_pos              = 32'b0;
        sat_neg              = 32'b0;
        g                    = 1'b0;
        r_bit                = 1'b0;
        st                   = 1'b0;
        mag32                = 32'b0;
        rsh                  = 13'sd0;
        biased_e             = 13'sd0;
        rs_i                 = '0;

        a32 = (&u1_fa[63:32]) ? u1_fa[31:0] : QNAN_S;
        b32 = (&u1_fb[63:32]) ? u1_fb[31:0] : QNAN_S;
        a_boxed = u1_d ? u1_fa : {32'hffff_ffff, a32};
        b_boxed = u1_d ? u1_fb : {32'hffff_ffff, b32};
        qnan_out = u1_d ? QNAN_D : {32'hffff_ffff, QNAN_S};

        any_nan  = u1_a.is_nan || u1_b.is_nan;
        any_snan = u1_a.is_snan || u1_b.is_snan;

        if (u1_a.is_zero && u1_b.is_zero) begin
            a_eq_b = 1'b1;
            a_lt_b = 1'b0;
        end
        else if (u1_a.sign != u1_b.sign) begin
            a_eq_b = 1'b0;
            a_lt_b = u1_a.sign;
        end
        else begin
            if (u1_d) begin
                mag_eq = (u1_fa[62:0] == u1_fb[62:0]);
                mag_lt = (u1_fa[62:0] <  u1_fb[62:0]);
            end
            else begin
                mag_eq = (a32[30:0] == b32[30:0]);
                mag_lt = (a32[30:0] <  b32[30:0]);
            end
            a_eq_b = mag_eq;
            a_lt_b = u1_a.sign ? (!mag_lt && !mag_eq) : mag_lt;
        end

        case (u1_op)
            FPU_SGNJ: begin
                if (u1_d) begin
                    fast_res_comb = {u1_fb[63], u1_fa[62:0]};
                end
                else begin
                    fast_res_comb = {32'hffff_ffff, b32[31], a32[30:0]};
                end
            end

            FPU_SGNJN: begin
                if (u1_d) begin
                    fast_res_comb = {~u1_fb[63], u1_fa[62:0]};
                end
                else begin
                    fast_res_comb = {32'hffff_ffff, ~b32[31], a32[30:0]};
                end
            end

            FPU_SGNJX: begin
                if (u1_d) begin
                    fast_res_comb = {u1_fa[63] ^ u1_fb[63], u1_fa[62:0]};
                end
                else begin
                    fast_res_comb = {32'hffff_ffff, a32[31] ^ b32[31], a32[30:0]};
                end
            end

            FPU_MIN, FPU_MAX: begin
                fast_flg_comb = {any_snan, 4'b0};
                if (u1_a.is_nan && u1_b.is_nan) begin
                    fast_res_comb = qnan_out;
                end
                else if (u1_a.is_nan) begin
                    fast_res_comb = b_boxed;
                end
                else if (u1_b.is_nan) begin
                    fast_res_comb = a_boxed;
                end
                else if (u1_a.is_zero && u1_b.is_zero) begin
                    pick_neg = (u1_op == FPU_MIN) ? (u1_a.sign || u1_b.sign)
                                                  : (u1_a.sign && u1_b.sign);
                    fast_res_comb = u1_d ? {pick_neg, 63'b0}
                                         : {32'hffff_ffff, pick_neg, 31'b0};
                end
                else begin
                    pick_a = (u1_op == FPU_MIN) ? a_lt_b : !a_lt_b;
                    fast_res_comb = pick_a ? a_boxed : b_boxed;
                end
            end

            FPU_FEQ: begin
                fast_flg_comb = {any_snan, 4'b0};
                fast_res_comb = {63'b0, (!any_nan && a_eq_b)};
            end

            FPU_FLT: begin
                fast_flg_comb = {any_nan, 4'b0};
                fast_res_comb = {63'b0, (!any_nan && a_lt_b)};
            end

            FPU_FLE: begin
                fast_flg_comb = {any_nan, 4'b0};
                fast_res_comb = {63'b0, (!any_nan && (a_lt_b || a_eq_b))};
            end

            FPU_FCLASS: begin
                if (u1_a.is_snan) begin
                    cls[8] = 1'b1;
                end
                else if (u1_a.is_qnan) begin
                    cls[9] = 1'b1;
                end
                else if (u1_a.is_inf) begin
                    cls[u1_a.sign ? 0 : 7] = 1'b1;
                end
                else if (u1_a.is_zero) begin
                    cls[u1_a.sign ? 3 : 4] = 1'b1;
                end
                else if (u1_a.is_sub) begin
                    cls[u1_a.sign ? 2 : 5] = 1'b1;
                end
                else begin
                    cls[u1_a.sign ? 1 : 6] = 1'b1;
                end
                fast_res_comb = {54'b0, cls};
            end

            FPU_MV_X_W: begin
                fast_res_comb = {32'b0, u1_fa[31:0]};
            end

            FPU_MV_W_X: begin
                fast_res_comb = {32'hffff_ffff, u1_int_a};
            end

            FPU_CVT_F_W, FPU_CVT_F_WU: begin
                is_signed = (u1_op == FPU_CVT_F_W);
                neg = is_signed && u1_int_a[31];
                mag = neg ? (-u1_int_a) : u1_int_a;
                if (mag == 32'b0) begin
                    fast_res_comb = u1_d ? 64'b0 : {32'hffff_ffff, 32'b0};
                    fast_flg_comb = 5'b0;
                end
                else begin
                    lz = lzc32(mag);
                    norm32 = mag << lz;
                    fast_need_rnd_comb   = 1'b1;
                    fast_rnd_sign_comb   = neg;
                    fast_rnd_exp_comb    = 13'sd31 - $signed({7'b0, lz});
                    fast_rnd_mant55_comb = {norm32, 23'b0};
                    fast_rnd_d_comb      = u1_d;
                    fast_rnd_rm_comb     = u1_rm;
                end
            end

            FPU_CVT_W_F, FPU_CVT_WU_F: begin
                // Stage 1 (U1 -> fast_r): special cases or mantissa right-shift + sticky.
                // Stage 2 (fast_r -> r1_r): rounding, parallel negate, and saturation.
                is_unsigned = (u1_op == FPU_CVT_WU_F);
                sat_pos = is_unsigned ? 32'hffff_ffff : 32'h7fff_ffff;
                sat_neg = is_unsigned ? 32'h0000_0000 : 32'h8000_0000;

                if (u1_a.is_nan) begin
                    fast_res_comb = {32'b0, sat_pos};
                    fast_flg_comb = 5'b10000;
                end
                else if (u1_a.is_inf) begin
                    fast_res_comb = {32'b0, u1_a.sign ? sat_neg : sat_pos};
                    fast_flg_comb = 5'b10000;
                end
                else if (u1_a.is_zero) begin
                    fast_res_comb = 64'b0;
                    fast_flg_comb = 5'b0;
                end
                else if (u1_a.exp >= 13'sd32) begin
                    fast_res_comb = {32'b0, u1_a.sign ? sat_neg : sat_pos};
                    fast_flg_comb = 5'b10000;
                end
                else begin
                    rsh = 13'sd31 - u1_a.exp;
                    if (rsh >= 13'sd34) begin
                        mag32 = 32'b0;
                        g     = 1'b0;
                        r_bit = 1'b0;
                        st    = 1'b1;
                    end
                    else begin
                        rs_i  = rshift55_sticky({u1_a.mant, 2'b0}, rsh[5:0]);
                        mag32 = rs_i.data[54:23];
                        g     = rs_i.data[22];
                        r_bit = rs_i.data[21];
                        st    = (|rs_i.data[20:0]) | rs_i.sticky;
                    end
                    fast_cvt_int_comb          = 1'b1;
                    fast_res_comb              = {32'b0, mag32};
                    fast_rnd_sign_comb         = u1_a.sign;
                    fast_rnd_d_comb            = is_unsigned;
                    fast_rnd_rm_comb           = u1_rm;
                    fast_rnd_mant55_comb[2:0]  = {g, r_bit, st};
                end
            end

            FPU_CVT_S_D: begin
                if (u1_a.is_nan) begin
                    fast_res_comb = {32'hffff_ffff, QNAN_S};
                    fast_flg_comb = {u1_a.is_snan, 4'b0};
                end
                else if (u1_a.is_inf) begin
                    fast_res_comb = {32'hffff_ffff, u1_a.sign, 8'hff, 23'b0};
                end
                else if (u1_a.is_zero) begin
                    fast_res_comb = {32'hffff_ffff, u1_a.sign, 31'b0};
                end
                else begin
                    fast_need_rnd_comb   = 1'b1;
                    fast_rnd_sign_comb   = u1_a.sign;
                    fast_rnd_exp_comb    = u1_a.exp;
                    fast_rnd_mant55_comb = {u1_a.mant, 2'b0};
                    fast_rnd_d_comb      = 1'b0;
                    fast_rnd_rm_comb     = u1_rm;
                end
            end

            FPU_CVT_D_S: begin
                if (u1_a.is_nan) begin
                    fast_res_comb = QNAN_D;
                    fast_flg_comb = {u1_a.is_snan, 4'b0};
                end
                else if (u1_a.is_inf) begin
                    fast_res_comb = {u1_a.sign, 11'h7ff, 52'b0};
                end
                else if (u1_a.is_zero) begin
                    fast_res_comb = {u1_a.sign, 63'b0};
                end
                else begin
                    biased_e = u1_a.exp + 13'sd1023;
                    fast_res_comb = {u1_a.sign, biased_e[10:0], u1_a.mant[51:0]};
                end
            end

            default: begin
                fast_res_comb = 64'b0;
                fast_flg_comb = 5'b0;
            end
        endcase
    end

    // =========================================================================
    // SUB-UNIT 2: Unified Pipelined FMA (U1 -> S1 -> S2 -> S3 -> S4 -> OUT)
    // =========================================================================
    fp_unpacked_t fma_a, fma_b, fma_c;
    logic         fma_prod_sign, fma_c_sign;
    logic         fma_special;
    logic [63:0]  fma_spec_res;
    logic [4:0]   fma_spec_flg;

    always_comb begin : fma_u1_prep
        fp_unpacked_t one_u, zero_u;
        logic         prod_nan, prod_inf, prod_zero, c_nan, c_inf;
        logic         any_snan, mul_invalid, add_invalid;
        logic [63:0]  qnan_v;
        logic         zsign;

        one_u = '0;
        one_u.exp  = 13'sd0;
        one_u.mant = {1'b1, 52'b0};

        zero_u = '0;
        zero_u.is_zero = 1'b1;
        zero_u.exp     = u1_d ? -13'sd1022 : -13'sd126;

        fma_a = u1_a;
        fma_b = u1_b;
        fma_c = u1_c;
        fma_prod_sign = u1_a.sign ^ u1_b.sign;
        fma_c_sign    = u1_c.sign;

        case (u1_op)
            FPU_ADD: begin
                fma_b = one_u;
                fma_c = u1_b;
                fma_prod_sign = u1_a.sign;
                fma_c_sign    = u1_b.sign;
            end

            FPU_SUB: begin
                fma_b = one_u;
                fma_c = u1_b;
                fma_prod_sign = u1_a.sign;
                fma_c_sign    = !u1_b.sign;
            end

            FPU_MUL: begin
                fma_c = zero_u;
                fma_prod_sign = u1_a.sign ^ u1_b.sign;
                fma_c_sign    = fma_prod_sign;
            end

            FPU_FMADD: begin
                fma_prod_sign = u1_a.sign ^ u1_b.sign;
                fma_c_sign    = u1_c.sign;
            end

            FPU_FMSUB: begin
                fma_prod_sign = u1_a.sign ^ u1_b.sign;
                fma_c_sign    = !u1_c.sign;
            end

            FPU_FNMSUB: begin
                fma_prod_sign = !(u1_a.sign ^ u1_b.sign);
                fma_c_sign    = u1_c.sign;
            end

            FPU_FNMADD: begin
                fma_prod_sign = !(u1_a.sign ^ u1_b.sign);
                fma_c_sign    = !u1_c.sign;
            end

            default: begin
            end
        endcase

        qnan_v = u1_d ? QNAN_D : {32'hffff_ffff, QNAN_S};
        zsign = 1'b0;
        any_snan = fma_a.is_snan || fma_b.is_snan || fma_c.is_snan;
        mul_invalid = (fma_a.is_inf && fma_b.is_zero) || (fma_a.is_zero && fma_b.is_inf);
        prod_nan  = fma_a.is_nan || fma_b.is_nan || mul_invalid;
        prod_inf  = !prod_nan && (fma_a.is_inf || fma_b.is_inf);
        prod_zero = !prod_nan && !prod_inf && (fma_a.is_zero || fma_b.is_zero);
        c_nan     = fma_c.is_nan;
        c_inf     = !c_nan && fma_c.is_inf;
        add_invalid = prod_inf && c_inf && (fma_prod_sign != fma_c_sign);

        fma_special  = 1'b0;
        fma_spec_res = 64'b0;
        fma_spec_flg = 5'b0;

        if (prod_nan || c_nan || add_invalid) begin
            fma_special  = 1'b1;
            fma_spec_res = qnan_v;
            fma_spec_flg = {(any_snan || mul_invalid || add_invalid), 4'b0};
        end
        else if (prod_inf) begin
            fma_special  = 1'b1;
            fma_spec_res = u1_d ? {fma_prod_sign, 11'h7ff, 52'b0}
                                : {32'hffff_ffff, fma_prod_sign, 8'hff, 23'b0};
        end
        else if (c_inf) begin
            fma_special  = 1'b1;
            fma_spec_res = u1_d ? {fma_c_sign, 11'h7ff, 52'b0}
                                : {32'hffff_ffff, fma_c_sign, 8'hff, 23'b0};
        end
        else if (prod_zero && fma_c.is_zero) begin
            fma_special = 1'b1;
            if (u1_op == FPU_MUL) begin
                zsign = fma_prod_sign;
            end
            else if (fma_prod_sign == fma_c_sign) begin
                zsign = fma_prod_sign;
            end
            else begin
                zsign = (u1_rm == RM_RDN);
            end
            fma_spec_res = u1_d ? {zsign, 63'b0} : {32'hffff_ffff, zsign, 31'b0};
        end
    end

    // Split 53-bit mantissas into three 18/18/17-bit chunks for DSP48E1 slices.
    // Keep u1_a chunks as fabric wires so Vivado does not pull u1_a into DSP48E1 AREG.
    (* keep = "true" *) wire [17:0] u1_a0 = fma_a.mant[17:0];
    (* keep = "true" *) wire [17:0] u1_a1 = fma_a.mant[35:18];
    (* keep = "true" *) wire [16:0] u1_a2 = fma_a.mant[52:36];
    wire [17:0] u1_b0 = fma_b.mant[17:0];
    wire [17:0] u1_b1 = fma_b.mant[35:18];
    wire [16:0] u1_b2 = fma_b.mant[52:36];

    // C-alignment runs in parallel with the 9 DSP48E1 partial products in U1 -> S1.
    logic [162:0]       u1_c_aligned_comb;
    logic               u1_c_sticky_comb;
    logic               u1_c_dom_comb;
    logic signed [12:0] u1_base_exp_comb;

    always_comb begin : fma_u1_calign
        logic signed [12:0] pexp;
        logic signed [12:0] sh;
        logic [162:0]       c_top;
        rsh55_t             rs_c;
        logic [5:0]         st_sh;
        logic               pzero;

        pexp  = fma_a.exp + fma_b.exp;
        pzero = fma_a.is_zero || fma_b.is_zero;
        c_top = {fma_c.mant, 110'b0};
        sh    = 13'sd0;
        rs_c  = '0;
        st_sh = 6'b0;

        u1_c_aligned_comb = 163'b0;
        u1_c_sticky_comb  = 1'b0;
        u1_c_dom_comb     = 1'b0;
        u1_base_exp_comb  = pexp + 13'sd56;

        if (fma_c.is_zero) begin
            u1_c_aligned_comb = 163'b0;
            u1_c_sticky_comb  = 1'b0;
        end
        else if (pzero) begin
            u1_c_dom_comb     = 1'b1;
            u1_c_aligned_comb = c_top;
            u1_base_exp_comb  = fma_c.exp;
        end
        else begin
            sh = (pexp + 13'sd56) - fma_c.exp;
            if (sh < 13'sd0) begin
                u1_c_dom_comb     = 1'b1;
                u1_c_aligned_comb = c_top;
                u1_base_exp_comb  = fma_c.exp;
            end
            else if (sh >= 13'sd163) begin
                u1_c_aligned_comb = 163'b0;
                u1_c_sticky_comb  = 1'b1;
            end
            else begin
                u1_c_aligned_comb = c_top >> sh[7:0];
                if (sh > 13'sd110) begin
                    st_sh = 6'(sh - 13'sd110);
                    rs_c  = rshift55_sticky({2'b0, fma_c.mant}, st_sh);
                    u1_c_sticky_comb = rs_c.sticky;
                end
                else begin
                    u1_c_sticky_comb = 1'b0;
                end
            end
        end
    end

    // FMA Stage 1 registers (DSP48E1 PREG=1 partial products + aligned C).
    logic               s1_v;
    logic               s1_d;
    logic [2:0]         s1_rm;
    logic [4:0]         s1_rd;
    logic               s1_spec;
    logic [63:0]        s1_spec_res;
    logic [4:0]         s1_spec_flg;
    logic               s1_psign, s1_csign;
    logic               s1_pzero;
    logic [35:0]        s1_p00, s1_p01, s1_p10, s1_p11;
    logic [34:0]        s1_p02, s1_p20, s1_p12, s1_p21;
    logic [33:0]        s1_p22;
    logic [162:0]       s1_c_aligned;
    logic               s1_c_sticky;
    logic               s1_c_dominates;
    logic signed [12:0] s1_base_exp;

    // FMA Stage 2 registers (summed 106-bit product + aligned C).
    logic               s2_v;
    logic               s2_d;
    logic [2:0]         s2_rm;
    logic [4:0]         s2_rd;
    logic               s2_spec;
    logic [63:0]        s2_spec_res;
    logic [4:0]         s2_spec_flg;
    logic               s2_psign, s2_csign;
    logic               s2_pzero;
    logic [105:0]       s2_prod;
    logic [162:0]       s2_c_aligned;
    logic               s2_c_sticky;
    logic               s2_c_dominates;
    logic signed [12:0] s2_base_exp;

    // FMA Stage 3 registers (164-bit magnitude sum, before LZC + normalize).
    logic               s3_v;
    logic               s3_d;
    logic [2:0]         s3_rm;
    logic [4:0]         s3_rd;
    logic               s3_spec;
    logic [63:0]        s3_spec_res;
    logic [4:0]         s3_spec_flg;
    logic [163:0]       s3_abs_sum;
    logic               s3_sign;
    logic               s3_sticky;
    logic               s3_sum_zero;
    logic signed [12:0] s3_base_exp;

    // FMA Stage 3b registers (registered LZC164 before 164-bit normalize shift).
    logic               s3b_v;
    logic               s3b_d;
    logic [2:0]         s3b_rm;
    logic [4:0]         s3b_rd;
    logic               s3b_spec;
    logic [63:0]        s3b_spec_res;
    logic [4:0]         s3b_spec_flg;
    logic [163:0]       s3b_abs_sum;
    logic [7:0]         s3b_lz;
    logic               s3b_sign;
    logic               s3b_sticky;
    logic               s3b_sum_zero;
    logic signed [12:0] s3b_base_exp;

    // FMA Stage 4 registers (normalized 55-bit mantissa ready for shared rounder).
    logic               s4_v;
    logic               s4_d;
    logic [2:0]         s4_rm;
    logic [4:0]         s4_rd;
    logic               s4_need_rnd;
    logic               s4_sign;
    logic signed [12:0] s4_exp;
    logic [54:0]        s4_mant55;
    logic               s4_st;
    logic [63:0]        s4_spec_res;
    logic [4:0]         s4_spec_flg;

    // Stage S1 -> S2: compact 2-level sum of the 9 DSP partial products.
    logic [105:0] s1_prod_full;
    always_comb begin : fma_s1_to_s2
        logic [36:0] sum_18;
        logic [37:0] sum_36;
        logic [35:0] sum_54;
        logic [105:0] term_even;
        logic [105:0] term_odd;

        sum_18    = {1'b0, s1_p01} + {1'b0, s1_p10};
        sum_36    = {2'b0, s1_p11} + {3'b0, s1_p02} + {3'b0, s1_p20};
        sum_54    = {1'b0, s1_p12} + {1'b0, s1_p21};

        // p22 is at [105:72] and p00 is at [35:0] (disjoint).
        term_even = {s1_p22, 36'b0, s1_p00} + {32'b0, sum_36, 36'b0};
        // sum_54 is at [89:54] and sum_18 is at [54:18] (overlap only bit 54).
        term_odd  = {16'b0, sum_54, 54'b0} + {51'b0, sum_18, 18'b0};
        s1_prod_full = term_even + term_odd;
    end

    // Stage S2 -> S3: 2-way 54-bit Carry-Select 164-bit Add/Sub (max 56-bit
    // carry chain = 14 CARRY4 slices). Exploits op_p[163:108] == 0.
    logic [163:0] s2_abs_sum_comb;
    logic         s2_res_sign_comb;
    logic         s2_res_sticky_comb;
    logic         s2_sum_zero_comb;

    always_comb begin : fma_s2_to_s3
        logic         eff_sub;
        logic [163:0] op_p, op_c;
        logic [53:0]  p_lo, p_mid;
        logic [53:0]  c_lo, c_mid;
        logic [55:0]  c_hi, c_hi_inc, c_hi_dec;
        logic         c_hi_nz, c_lo_z, c_mid_z;
        logic [54:0]  add_lo, add_m0, add_m1;
        logic [53:0]  add_mid;
        logic         add_c108;
        logic [55:0]  add_hi;
        logic [54:0]  pc_lo, pc_m0, pc_m1;
        logic [53:0]  pc_mid;
        logic         pc_b108, pc_neg, pc_lo_z, pc_m0_z, pc_m1_z, pc_zero;
        logic [54:0]  cp_lo, cp_m0, cp_m1;
        logic [53:0]  cp_mid;
        logic         cp_b108;
        logic [55:0]  cp_hi;
        logic [53:0]  dec_lo, dec_mid;
        logic [55:0]  dec_hi;
        logic         p_sticky, c_sticky;

        eff_sub            = (s2_psign != s2_csign);
        op_p               = {56'b0, (s2_pzero ? 106'b0 : s2_prod), 2'b0};
        op_c               = {1'b0, s2_c_aligned};
        p_lo               = op_p[53:0];
        p_mid              = op_p[107:54];
        c_lo               = op_c[53:0];
        c_mid              = op_c[107:54];
        c_hi               = op_c[163:108];
        c_hi_nz            = |c_hi;
        c_lo_z             = (c_lo == 54'b0);
        c_mid_z            = (c_mid == 54'b0);
        c_hi_inc           = c_hi + 56'd1;
        c_hi_dec           = c_hi - 56'd1;
        p_sticky           = !s2_pzero;
        c_sticky           = s2_c_sticky;

        // Parallel 54-bit carry-select chunks for add, p-c, c-p, and c-1.
        add_lo   = {1'b0, p_lo}  + {1'b0, c_lo};
        add_m0   = {1'b0, p_mid} + {1'b0, c_mid};
        add_m1   = {1'b0, p_mid} + {1'b0, c_mid} + 55'd1;
        add_mid  = add_lo[54] ? add_m1[53:0] : add_m0[53:0];
        add_c108 = add_lo[54] ? add_m1[54]   : add_m0[54];
        add_hi   = add_c108 ? c_hi_inc : c_hi;

        pc_lo    = {1'b0, p_lo}  - {1'b0, c_lo}  - {54'b0, c_sticky};
        pc_m0    = {1'b0, p_mid} - {1'b0, c_mid};
        pc_m1    = {1'b0, p_mid} - {1'b0, c_mid} - 55'd1;
        pc_mid   = pc_lo[54] ? pc_m1[53:0] : pc_m0[53:0];
        pc_b108  = pc_lo[54] ? pc_m1[54]   : pc_m0[54];
        pc_neg   = c_hi_nz || pc_b108;
        pc_lo_z  = (pc_lo[53:0] == 54'b0);
        pc_m0_z  = (pc_m0[53:0] == 54'b0);
        pc_m1_z  = (pc_m1[53:0] == 54'b0);
        pc_zero  = !pc_neg && pc_lo_z && (pc_lo[54] ? pc_m1_z : pc_m0_z) && !c_sticky;

        cp_lo    = {1'b0, c_lo}  - {1'b0, p_lo};
        cp_m0    = {1'b0, c_mid} - {1'b0, p_mid};
        cp_m1    = {1'b0, c_mid} - {1'b0, p_mid} - 55'd1;
        cp_mid   = cp_lo[54] ? cp_m1[53:0] : cp_m0[53:0];
        cp_b108  = cp_lo[54] ? cp_m1[54]   : cp_m0[54];
        cp_hi    = cp_b108 ? c_hi_dec : c_hi;

        dec_lo   = c_lo - 54'd1;
        dec_mid  = c_lo_z ? (c_mid - 54'd1) : c_mid;
        dec_hi   = (c_lo_z && c_mid_z) ? c_hi_dec : c_hi;

        s2_abs_sum_comb    = 164'b0;
        s2_res_sign_comb   = s2_psign;
        s2_res_sticky_comb = 1'b0;
        s2_sum_zero_comb   = 1'b0;

        if (s2_c_dominates) begin
            if (eff_sub && p_sticky) begin
                s2_abs_sum_comb    = {dec_hi, dec_mid, dec_lo};
                s2_res_sign_comb   = s2_csign;
                s2_res_sticky_comb = 1'b1;
            end
            else begin
                s2_abs_sum_comb    = op_c;
                s2_res_sign_comb   = s2_csign;
                s2_res_sticky_comb = p_sticky;
            end
        end
        else begin
            if (!eff_sub) begin
                s2_abs_sum_comb    = {add_hi, add_mid, add_lo[53:0]};
                s2_res_sign_comb   = s2_psign;
                s2_res_sticky_comb = c_sticky;
            end
            else if (!pc_neg) begin
                s2_abs_sum_comb    = {56'b0, pc_mid, pc_lo[53:0]};
                s2_res_sticky_comb = c_sticky;
                if (pc_zero) begin
                    s2_sum_zero_comb = 1'b1;
                    s2_res_sign_comb = (s2_rm == RM_RDN);
                end
                else begin
                    s2_res_sign_comb = s2_psign;
                end
            end
            else begin
                s2_abs_sum_comb    = {cp_hi, cp_mid, cp_lo[53:0]};
                s2_res_sign_comb   = s2_csign;
                s2_res_sticky_comb = c_sticky;
            end
        end
    end

    // Stage S3 -> S3b: hierarchical binary-tree LZC164 only.
    logic [7:0] s3_lz_comb;
    assign s3_lz_comb = lzc164(s3_abs_sum);

    // Stage S3b -> S4: 164-bit normalize left shift + sticky OR from registered s3b_lz.
    logic               s3b_need_rnd_comb;
    logic               s3b_sign_comb;
    logic signed [12:0] s3b_exp_comb;
    logic [54:0]        s3b_mant55_comb;
    logic               s3b_st_comb;
    logic [63:0]        s3b_spec_res_comb;
    logic [4:0]         s3b_spec_flg_comb;

    always_comb begin : fma_s3b_to_s4
        logic [163:0] norm_sum;

        norm_sum          = s3b_abs_sum << s3b_lz;
        s3b_need_rnd_comb = 1'b0;
        s3b_sign_comb     = s3b_sign;
        s3b_exp_comb      = 13'sd0;
        s3b_mant55_comb   = 55'b0;
        s3b_st_comb       = 1'b0;
        s3b_spec_res_comb = 64'b0;
        s3b_spec_flg_comb = 5'b0;

        if (s3b_spec) begin
            s3b_spec_res_comb = s3b_spec_res;
            s3b_spec_flg_comb = s3b_spec_flg;
        end
        else if (s3b_sum_zero) begin
            s3b_spec_res_comb = s3b_d ? {s3b_sign, 63'b0} : {32'hffff_ffff, s3b_sign, 31'b0};
            s3b_spec_flg_comb = 5'b0;
        end
        else begin
            s3b_need_rnd_comb = 1'b1;
            s3b_sign_comb     = s3b_sign;
            s3b_exp_comb      = (s3b_base_exp + 13'sd1) - $signed({5'b0, s3b_lz});
            s3b_mant55_comb   = norm_sum[163:109];
            s3b_st_comb       = (|norm_sum[108:0]) | s3b_sticky;
        end
    end

    // =========================================================================
    // SUB-UNIT 3: Iterative FDIV (Radix-4 with precomputed 3*den) & FSQRT
    // =========================================================================
    typedef enum logic [1:0] {DIV_IDLE, DIV_RUN, SQRT_RUN, DIV_ROUND} div_st_t;
    div_st_t            div_st;
    logic               div_d_r;
    logic [2:0]         div_rm_r;
    logic [4:0]         div_rd_r;
    logic               div_sign_r;
    logic signed [12:0] div_exp_r;
    logic               div_spec_r;
    logic [63:0]        div_spec_res_r;
    logic [4:0]         div_spec_flg_r;
    logic [5:0]         div_cnt_r;

    logic [56:0] div_rem_r;
    logic [55:0] div_den_r;
    logic [58:0] div_den3_r; // Precomputed 3 * div_den_r for single-adder radix-4 step
    logic [55:0] div_quo_r;

    logic [111:0] sqrt_rad_r;
    logic [55:0]  sqrt_rem_r;
    logic [55:0]  sqrt_root_r;

    logic [54:0] div_rnd_mant55;
    logic        div_rnd_st;
    assign div_rnd_mant55 = div_d_r ? div_quo_r[54:0] : {div_quo_r[25:0], 29'b0};
    assign div_rnd_st     = (div_rem_r != 57'b0);

    // =========================================================================
    // Two-Stage Shared IEEE-754 Rounder (RND1 -> RND2 -> Registered OUT)
    //   RND1: 3-way merge + tininess + subnormal shift (rshift55_sticky) -> r1_*_r
    //   RND2: round_inc + 53-bit increment + overflow/pack -> out_*_r
    // =========================================================================
    logic               r1_v_r;
    logic [4:0]         r1_rd_r;
    logic               r1_rdfp_r;
    logic               r1_need_rnd_r;
    logic [63:0]        r1_spec_res_r;
    logic [4:0]         r1_spec_flg_r;
    logic               r1_sign_r;
    logic               r1_d_r;
    logic [2:0]         r1_rm_r;
    logic               r1_tiny_r;
    logic [54:0]        r1_work_mant_r;
    logic               r1_work_st_r;
    logic               r1_d_lo_ones_r;
    logic               r1_d_hi_ones_r;
    logic               r1_s_all_ones_r;
    logic signed [12:0] r1_final_exp_r;

    logic        out_v_r;
    logic [4:0]  out_rd_r;
    logic        out_rdfp_r;
    logic [63:0] out_res_r;
    logic [4:0]  out_flg_r;

    logic fma_rnd_v;
    logic fast_rnd_v;
    logic div_rnd_v;

    assign fma_rnd_v  = s4_v;
    assign fast_rnd_v = fast_v_r;
    assign div_rnd_v  = (div_st == DIV_ROUND) && !fma_rnd_v && !fast_rnd_v;

    // A Fast op accepted at cycle t reaches fast_v_r at t+3 (U0 -> U1 -> fast_r);
    // an FMA in s2_v at cycle t reaches s4_v at t+3 (s2 -> s3 -> s3b -> s4).
    // Blocking fast_can_issue on s2_v guarantees zero collision on RND1.
    logic fast_can_issue;
    logic fma_can_issue;
    logic div_can_issue;
    assign fast_can_issue = !s2_v;
    assign fma_can_issue  = 1'b1;
    assign div_can_issue  = (div_st == DIV_IDLE) &&
                            !(u0_v && (u0_kind == KIND_DIV)) &&
                            !(u1_v && (u1_kind == KIND_DIV));

    assign ready_in = is_fma_in ? fma_can_issue :
                      is_div_in ? div_can_issue : fast_can_issue;

    assign busy = u0_v || u1_v || fast_v_r || s1_v || s2_v || s3_v || s3b_v || s4_v ||
                  (div_st != DIV_IDLE) || r1_v_r || out_v_r;

    // Early FP wakeup: any FP op currently in RND2 (r1_v_r) will appear on
    // registered valid_out/result_out on the next cycle for E1 bypass.
    assign fma_wb_next_valid = r1_v_r && r1_rdfp_r;
    assign fma_wb_next_rd    = r1_rd_r;

    logic issue_fire;
    assign issue_fire = valid_in && ready_in && !flush;

    // Stage RND1 combinational logic.
    logic               r1_v_comb;
    logic [4:0]         r1_rd_comb;
    logic               r1_rdfp_comb;
    logic               r1_need_rnd_comb;
    logic [63:0]        r1_spec_res_comb;
    logic [4:0]         r1_spec_flg_comb;
    logic               r1_sign_comb;
    logic               r1_d_comb;
    logic [2:0]         r1_rm_comb;
    logic               r1_tiny_comb;
    logic [54:0]        r1_work_mant_comb;
    logic               r1_work_st_comb;
    logic signed [12:0] r1_final_exp_comb;

    always_comb begin : shared_rnd1_stage
        logic               rnd_sign;
        logic signed [12:0] rnd_exp;
        logic [54:0]        rnd_mant55;
        logic               rnd_st;
        logic               rnd_d;
        logic [2:0]         rnd_rm;
        logic signed [12:0] emin;
        logic               unb_inc;
        logic               s_g, s_r, s_st;
        logic signed [12:0] sub_shift;
        rsh55_t             rs;
        logic [31:0]        ci_mag;
        logic               ci_g, ci_r, ci_st, ci_inexact, ci_inc, ci_inv;
        logic [32:0]        ci_pos;
        logic [31:0]        ci_neg, ci_res;

        s_g        = 1'b0;
        s_r        = 1'b0;
        s_st       = 1'b0;
        rs         = '0;
        ci_mag     = 32'b0;
        ci_g       = 1'b0;
        ci_r       = 1'b0;
        ci_st      = 1'b0;
        ci_inexact = 1'b0;
        ci_inc     = 1'b0;
        ci_inv     = 1'b0;
        ci_pos     = 33'b0;
        ci_neg     = 32'b0;
        ci_res     = 32'b0;

        if (fma_rnd_v) begin
            rnd_sign         = s4_sign;
            rnd_exp          = s4_exp;
            rnd_mant55       = s4_mant55;
            rnd_st           = s4_st;
            rnd_d            = s4_d;
            rnd_rm           = s4_rm;
            r1_v_comb        = 1'b1;
            r1_rd_comb       = s4_rd;
            r1_rdfp_comb     = 1'b1;
            r1_need_rnd_comb = s4_need_rnd;
            r1_spec_res_comb = s4_spec_res;
            r1_spec_flg_comb = s4_spec_flg;
        end
        else if (fast_rnd_v) begin
            rnd_sign         = fast_rnd_sign_r;
            rnd_exp          = fast_rnd_exp_r;
            rnd_mant55       = fast_rnd_mant55_r;
            rnd_st           = 1'b0;
            rnd_d            = fast_rnd_d_r;
            rnd_rm           = fast_rnd_rm_r;
            r1_v_comb        = 1'b1;
            r1_rd_comb       = fast_rd_r;
            r1_rdfp_comb     = fast_rdfp_r;
            r1_need_rnd_comb = fast_need_rnd_r;
            if (fast_cvt_int_r) begin
                // Stage 2 of FCVT.W/WU.S/D: round + parallel negate + saturate.
                ci_mag     = fast_res_r[31:0];
                ci_g       = fast_rnd_mant55_r[2];
                ci_r       = fast_rnd_mant55_r[1];
                ci_st      = fast_rnd_mant55_r[0];
                ci_inexact = ci_g | ci_r | ci_st;
                ci_inc     = round_inc(fast_rnd_sign_r, ci_mag[0], ci_g, ci_r, ci_st, fast_rnd_rm_r);
                ci_pos     = {1'b0, ci_mag} + {32'b0, ci_inc};
                ci_neg     = (~ci_mag) + (ci_inc ? 32'd0 : 32'd1);
                if (fast_rnd_d_r) begin
                    if (fast_rnd_sign_r) begin
                        if (ci_pos != 33'b0) begin
                            ci_res     = 32'h0000_0000;
                            ci_inv     = 1'b1;
                            ci_inexact = 1'b0;
                        end
                        else begin
                            ci_res = 32'b0;
                        end
                    end
                    else if (ci_pos[32]) begin
                        ci_res     = 32'hffff_ffff;
                        ci_inv     = 1'b1;
                        ci_inexact = 1'b0;
                    end
                    else begin
                        ci_res = ci_pos[31:0];
                    end
                end
                else begin
                    if (fast_rnd_sign_r) begin
                        if (ci_pos > 33'h0_8000_0000) begin
                            ci_res     = 32'h8000_0000;
                            ci_inv     = 1'b1;
                            ci_inexact = 1'b0;
                        end
                        else begin
                            ci_res = ci_neg;
                        end
                    end
                    else begin
                        if (ci_pos > 33'h0_7fff_ffff) begin
                            ci_res     = 32'h7fff_ffff;
                            ci_inv     = 1'b1;
                            ci_inexact = 1'b0;
                        end
                        else begin
                            ci_res = ci_pos[31:0];
                        end
                    end
                end
                r1_spec_res_comb = {32'b0, ci_res};
                r1_spec_flg_comb = {ci_inv, 3'b0, (ci_inexact && !ci_inv)};
            end
            else begin
                r1_spec_res_comb = fast_res_r;
                r1_spec_flg_comb = fast_flg_r;
            end
        end
        else begin
            rnd_sign         = div_sign_r;
            rnd_exp          = div_exp_r;
            rnd_mant55       = div_rnd_mant55;
            rnd_st           = div_rnd_st;
            rnd_d            = div_d_r;
            rnd_rm           = div_rm_r;
            r1_v_comb        = div_rnd_v;
            r1_rd_comb       = div_rd_r;
            r1_rdfp_comb     = 1'b1;
            r1_need_rnd_comb = !div_spec_r;
            r1_spec_res_comb = div_spec_res_r;
            r1_spec_flg_comb = div_spec_flg_r;
        end

        r1_sign_comb = rnd_sign;
        r1_d_comb    = rnd_d;
        r1_rm_comb   = rnd_rm;

        emin = rnd_d ? -13'sd1022 : -13'sd126;

        if (rnd_d) begin
            unb_inc = round_inc(rnd_sign, rnd_mant55[2], rnd_mant55[1], rnd_mant55[0], rnd_st, rnd_rm);
            r1_tiny_comb = (rnd_exp < (emin - 13'sd1)) ||
                           ((rnd_exp == (emin - 13'sd1)) && !((&rnd_mant55[54:2]) && unb_inc));
        end
        else begin
            s_g  = rnd_mant55[30];
            s_r  = rnd_mant55[29];
            s_st = (|rnd_mant55[28:0]) | rnd_st;
            unb_inc = round_inc(rnd_sign, rnd_mant55[31], s_g, s_r, s_st, rnd_rm);
            r1_tiny_comb = (rnd_exp < (emin - 13'sd1)) ||
                           ((rnd_exp == (emin - 13'sd1)) && !((&rnd_mant55[54:31]) && unb_inc));
        end

        sub_shift = emin - rnd_exp;
        rs = '0;
        if (rnd_exp < emin) begin
            if (sub_shift >= 13'sd56) begin
                r1_work_mant_comb = 55'b0;
                r1_work_st_comb   = (|rnd_mant55) | rnd_st;
            end
            else begin
                rs = rshift55_sticky(rnd_mant55, sub_shift[5:0]);
                r1_work_mant_comb = rs.data;
                r1_work_st_comb   = rs.sticky | rnd_st;
            end
            r1_final_exp_comb = emin;
        end
        else begin
            r1_work_mant_comb = rnd_mant55;
            r1_work_st_comb   = rnd_st;
            r1_final_exp_comb = rnd_exp;
        end
        // Pre-fold single-precision sticky tail bits [28:0] in RND1 so RND2
        // has no 29-bit OR tree ahead of round_inc / mantissa increment.
        if (!rnd_d) begin
            r1_work_st_comb = r1_work_st_comb | (|r1_work_mant_comb[28:0]);
        end
    end

    // Stage RND2 combinational logic (purely from r1_*_r FFs -> out_*_r FFs).
    logic [63:0] out_res_comb;
    logic [4:0]  out_flg_comb;

    always_comb begin : shared_rnd2_stage
        logic signed [12:0] emax;
        logic signed [12:0] bias;
        logic               lsb, g, r, st;
        logic               inexact;
        logic               inc;
        logic [53:0]        rounded_m;
        logic signed [12:0] final_exp;
        logic [52:0]        final_m;
        logic               ovf_to_max;
        logic signed [12:0] biased_e;
        logic [63:0]        rnd_res;
        logic [4:0]         rnd_flg;
        logic               d_lo_ones, d_hi_ones, d_hi_inc, d_ovf;
        logic [25:0]        d_lo_sum;
        logic [26:0]        d_hi_sum;
        logic               s_ovf;
        logic [23:0]        s_sum;

        emax      = r1_d_r ? 13'sd1023 : 13'sd127;
        bias      = r1_d_r ? 13'sd1023 : 13'sd127;
        final_exp = r1_final_exp_r;
        biased_e  = 13'sd0;
        d_lo_ones = 1'b0;
        d_hi_ones = 1'b0;
        d_hi_inc  = 1'b0;
        d_ovf     = 1'b0;
        d_lo_sum  = 26'b0;
        d_hi_sum  = 27'b0;
        s_ovf     = 1'b0;
        s_sum     = 24'b0;

        if (r1_d_r) begin
            lsb       = r1_work_mant_r[2];
            g         = r1_work_mant_r[1];
            r         = r1_work_mant_r[0];
            st        = r1_work_st_r;
            inexact   = g | r | st;
            inc       = round_inc(r1_sign_r, lsb, g, r, st, r1_rm_r);
            // Split 53-bit increment using RND1-precomputed all-ones flags so
            // low 26-bit add, high 27-bit add, and exponent+1 all run in parallel.
            d_lo_ones = r1_d_lo_ones_r;
            d_hi_ones = r1_d_hi_ones_r;
            d_hi_inc  = inc && d_lo_ones;
            d_ovf     = d_hi_inc && d_hi_ones;
            d_lo_sum  = r1_work_mant_r[27:2] + {25'b0, inc};
            d_hi_sum  = r1_work_mant_r[54:28] + {26'b0, d_hi_inc};
            rounded_m = {d_ovf, d_hi_sum, d_lo_sum};
            if (d_ovf) begin
                final_m   = rounded_m[53:1];
                final_exp = r1_final_exp_r + 13'sd1;
            end
            else begin
                final_m = rounded_m[52:0];
            end
        end
        else begin
            lsb       = r1_work_mant_r[31];
            g         = r1_work_mant_r[30];
            r         = r1_work_mant_r[29];
            st        = r1_work_st_r;
            inexact   = g | r | st;
            inc       = round_inc(r1_sign_r, lsb, g, r, st, r1_rm_r);
            s_ovf     = inc && r1_s_all_ones_r;
            s_sum     = r1_work_mant_r[54:31] + {23'b0, inc};
            rounded_m = {29'b0, s_ovf, s_sum};
            if (s_ovf) begin
                final_m   = {rounded_m[24:1], 29'b0};
                final_exp = r1_final_exp_r + 13'sd1;
            end
            else begin
                final_m = {rounded_m[23:0], 29'b0};
            end
        end

        ovf_to_max = (r1_rm_r == RM_RTZ) || (r1_rm_r == RM_RDN && !r1_sign_r) || (r1_rm_r == RM_RUP && r1_sign_r);

        if (final_exp > emax) begin
            rnd_flg = 5'b00101; // OF | NX
            if (r1_d_r) begin
                rnd_res = ovf_to_max ? {r1_sign_r, 11'h7fe, 52'hffff_ffff_ffff_f}
                                     : {r1_sign_r, 11'h7ff, 52'b0};
            end
            else begin
                rnd_res = ovf_to_max ? {32'hffff_ffff, r1_sign_r, 8'hfe, 23'h7f_ffff}
                                     : {32'hffff_ffff, r1_sign_r, 8'hff, 23'b0};
            end
        end
        else if (final_m[52] == 1'b0) begin
            rnd_flg = {3'b0, (r1_tiny_r && inexact), inexact};
            if (r1_d_r) begin
                rnd_res = {r1_sign_r, 11'h000, final_m[51:0]};
            end
            else begin
                rnd_res = {32'hffff_ffff, r1_sign_r, 8'h00, final_m[51:29]};
            end
        end
        else begin
            biased_e = final_exp + bias;
            rnd_flg  = {3'b0, (r1_tiny_r && inexact), inexact};
            if (r1_d_r) begin
                rnd_res = {r1_sign_r, biased_e[10:0], final_m[51:0]};
            end
            else begin
                rnd_res = {32'hffff_ffff, r1_sign_r, biased_e[7:0], final_m[51:29]};
            end
        end

        out_res_comb = r1_need_rnd_r ? rnd_res : r1_spec_res_r;
        out_flg_comb = r1_need_rnd_r ? rnd_flg : r1_spec_flg_r;
    end

    assign valid_out  = out_v_r;
    assign rd_out     = out_rd_r;
    assign rd_fp_out  = out_rdfp_r;
    assign result_out = out_res_r;
    assign fflags_out = out_flg_r;

    // -------------------------------------------------------------------------
    // Sequential control registers (with async reset)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge n_rst) begin : ctrl_regs
        if (!n_rst) begin
            u0_v     <= 1'b0;
            u0_kind  <= KIND_FAST;
            u1_v     <= 1'b0;
            u1_kind  <= KIND_FAST;
            fast_v_r <= 1'b0;
            s1_v     <= 1'b0;
            s2_v     <= 1'b0;
            s3_v     <= 1'b0;
            s3b_v    <= 1'b0;
            s4_v     <= 1'b0;
            r1_v_r   <= 1'b0;
            out_v_r  <= 1'b0;
            div_st   <= DIV_IDLE;
        end
        else if (flush) begin
            u0_v     <= 1'b0;
            u1_v     <= 1'b0;
            fast_v_r <= 1'b0;
            s1_v     <= 1'b0;
            s2_v     <= 1'b0;
            s3_v     <= 1'b0;
            s3b_v    <= 1'b0;
            s4_v     <= 1'b0;
            r1_v_r   <= 1'b0;
            out_v_r  <= 1'b0;
            div_st   <= DIV_IDLE;
        end
        else begin
            u0_v <= issue_fire;
            if (issue_fire) begin
                u0_kind <= kind_in;
            end

            u1_v    <= u0_v;
            u1_kind <= u0_kind;

            fast_v_r <= u1_v && (u1_kind == KIND_FAST);
            s1_v     <= u1_v && (u1_kind == KIND_FMA);
            s2_v     <= s1_v;
            s3_v     <= s2_v;
            s3b_v    <= s3_v;
            s4_v     <= s3b_v;
            r1_v_r   <= r1_v_comb;
            out_v_r  <= r1_v_r;

            case (div_st)
                DIV_IDLE: begin
                    if (u1_v && (u1_kind == KIND_DIV)) begin
                        if (u1_op == FPU_DIV) begin
                            if (u1_a.is_nan || u1_b.is_nan || u1_a.is_inf || u1_b.is_zero ||
                                u1_a.is_zero || u1_b.is_inf) begin
                                div_st <= DIV_ROUND;
                            end
                            else begin
                                div_st <= DIV_RUN;
                            end
                        end
                        else begin
                            if (u1_a.is_nan || u1_a.is_zero || u1_a.sign || u1_a.is_inf) begin
                                div_st <= DIV_ROUND;
                            end
                            else begin
                                div_st <= SQRT_RUN;
                            end
                        end
                    end
                end

                DIV_RUN: begin
                    if (div_cnt_r == 6'd1) begin
                        div_st <= DIV_ROUND;
                    end
                end

                SQRT_RUN: begin
                    if (div_cnt_r == 6'd1) begin
                        div_st <= DIV_ROUND;
                    end
                end

                DIV_ROUND: begin
                    if (div_rnd_v) begin
                        div_st <= DIV_IDLE;
                    end
                end

                default: begin
                    div_st <= DIV_IDLE;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Sequential datapath registers (no async reset; unconditional U1 capture
    // eliminates high-fanout issue_fire on U1 and DSP48E1 RSTA pins).
    // -------------------------------------------------------------------------
    always_ff @(posedge clk) begin : data_regs
        // Raw input capture stage U0 (unconditional; u0_v gates validity).
        u0_op    <= op_in;
        u0_d     <= is_double_in;
        u0_rm    <= rm_in;
        u0_rd    <= rd_in;
        u0_rdfp  <= rd_fp_in;
        u0_fa    <= fa_in;
        u0_fb    <= fb_in;
        u0_fc    <= fc_in;
        u0_int_a <= int_a_in;

        // Unpack stage U1 (from local U0 FFs; u1_v gates validity).
        u1_op    <= u0_op;
        u1_d     <= u0_d;
        u1_rm    <= u0_rm;
        u1_rd    <= u0_rd;
        u1_rdfp  <= u0_rdfp;
        u1_a     <= ua_in;
        u1_b     <= ub_in;
        u1_c     <= uc_in;
        u1_fa    <= u0_fa;
        u1_fb    <= u0_fb;
        u1_int_a <= u0_int_a;

        // Fast path register.
        if (u1_v && (u1_kind == KIND_FAST)) begin
            fast_rd_r         <= u1_rd;
            fast_rdfp_r       <= u1_rdfp;
            fast_res_r        <= fast_res_comb;
            fast_flg_r        <= fast_flg_comb;
            fast_need_rnd_r   <= fast_need_rnd_comb;
            fast_cvt_int_r    <= fast_cvt_int_comb;
            fast_rnd_sign_r   <= fast_rnd_sign_comb;
            fast_rnd_exp_r    <= fast_rnd_exp_comb;
            fast_rnd_mant55_r <= fast_rnd_mant55_comb;
            fast_rnd_d_r      <= fast_rnd_d_comb;
            fast_rnd_rm_r     <= fast_rnd_rm_comb;
        end

        // Unconditional DSP48E1 PREG=1 partial products (s1_v gates validity).
        s1_p00 <= u1_a0 * u1_b0;
        s1_p01 <= u1_a0 * u1_b1;
        s1_p10 <= u1_a1 * u1_b0;
        s1_p11 <= u1_a1 * u1_b1;
        s1_p02 <= u1_a0 * u1_b2;
        s1_p20 <= u1_a2 * u1_b0;
        s1_p12 <= u1_a1 * u1_b2;
        s1_p21 <= u1_a2 * u1_b1;
        s1_p22 <= u1_a2 * u1_b2;

        // FMA Stage U1 -> S1 metadata & aligned C.
        if (u1_v && (u1_kind == KIND_FMA)) begin
            s1_d           <= u1_d;
            s1_rm          <= u1_rm;
            s1_rd          <= u1_rd;
            s1_spec        <= fma_special;
            s1_spec_res    <= fma_spec_res;
            s1_spec_flg    <= fma_spec_flg;
            s1_psign       <= fma_prod_sign;
            s1_csign       <= fma_c_sign;
            s1_pzero       <= fma_a.is_zero || fma_b.is_zero;
            s1_c_aligned   <= u1_c_aligned_comb;
            s1_c_sticky    <= u1_c_sticky_comb;
            s1_c_dominates <= u1_c_dom_comb;
            s1_base_exp    <= u1_base_exp_comb;
        end

        // FMA Stage S1 -> S2.
        if (s1_v) begin
            s2_d           <= s1_d;
            s2_rm          <= s1_rm;
            s2_rd          <= s1_rd;
            s2_spec        <= s1_spec;
            s2_spec_res    <= s1_spec_res;
            s2_spec_flg    <= s1_spec_flg;
            s2_psign       <= s1_psign;
            s2_csign       <= s1_csign;
            s2_pzero       <= s1_pzero;
            s2_prod        <= s1_prod_full;
            s2_c_aligned   <= s1_c_aligned;
            s2_c_sticky    <= s1_c_sticky;
            s2_c_dominates <= s1_c_dominates;
            s2_base_exp    <= s1_base_exp;
        end

        // FMA Stage S2 -> S3.
        if (s2_v) begin
            s3_d        <= s2_d;
            s3_rm       <= s2_rm;
            s3_rd       <= s2_rd;
            s3_spec     <= s2_spec;
            s3_spec_res <= s2_spec_res;
            s3_spec_flg <= s2_spec_flg;
            s3_abs_sum  <= s2_abs_sum_comb;
            s3_sign     <= s2_res_sign_comb;
            s3_sticky   <= s2_res_sticky_comb;
            s3_sum_zero <= s2_sum_zero_comb;
            s3_base_exp <= s2_base_exp;
        end

        // FMA Stage S3 -> S3b (register LZC164 output before 164-bit left shift).
        if (s3_v) begin
            s3b_d        <= s3_d;
            s3b_rm       <= s3_rm;
            s3b_rd       <= s3_rd;
            s3b_spec     <= s3_spec;
            s3b_spec_res <= s3_spec_res;
            s3b_spec_flg <= s3_spec_flg;
            s3b_abs_sum  <= s3_abs_sum;
            s3b_lz       <= s3_lz_comb;
            s3b_sign     <= s3_sign;
            s3b_sticky   <= s3_sticky;
            s3b_sum_zero <= s3_sum_zero;
            s3b_base_exp <= s3_base_exp;
        end

        // FMA Stage S3b -> S4.
        if (s3b_v) begin
            s4_d        <= s3b_d;
            s4_rm       <= s3b_rm;
            s4_rd       <= s3b_rd;
            s4_need_rnd <= s3b_need_rnd_comb;
            s4_sign     <= s3b_sign_comb;
            s4_exp      <= s3b_exp_comb;
            s4_mant55   <= s3b_mant55_comb;
            s4_st       <= s3b_st_comb;
            s4_spec_res <= s3b_spec_res_comb;
            s4_spec_flg <= s3b_spec_flg_comb;
        end

        // Shared rounder stage RND1 -> RND2 registers.
        if (r1_v_comb) begin
            r1_rd_r        <= r1_rd_comb;
            r1_rdfp_r      <= r1_rdfp_comb;
            r1_need_rnd_r  <= r1_need_rnd_comb;
            r1_spec_res_r  <= r1_spec_res_comb;
            r1_spec_flg_r  <= r1_spec_flg_comb;
            r1_sign_r      <= r1_sign_comb;
            r1_d_r         <= r1_d_comb;
            r1_rm_r        <= r1_rm_comb;
            r1_tiny_r      <= r1_tiny_comb;
            r1_work_mant_r  <= r1_work_mant_comb;
            r1_work_st_r    <= r1_work_st_comb;
            r1_d_lo_ones_r  <= &r1_work_mant_comb[27:2];
            r1_d_hi_ones_r  <= &r1_work_mant_comb[54:28];
            r1_s_all_ones_r <= &r1_work_mant_comb[54:31];
            r1_final_exp_r  <= r1_final_exp_comb;
        end

        // Registered FPU output stage (RND2 -> OUT).
        if (r1_v_r) begin
            out_rd_r   <= r1_rd_r;
            out_rdfp_r <= r1_rdfp_r;
            out_res_r  <= out_res_comb;
            out_flg_r  <= out_flg_comb;
        end

        // Iterative FDIV / FSQRT datapath.
        case (div_st)
            DIV_IDLE: begin
                if (u1_v && (u1_kind == KIND_DIV)) begin
                    logic [63:0] qnan_v;
                    qnan_v = u1_d ? QNAN_D : {32'hffff_ffff, QNAN_S};
                    div_d_r        <= u1_d;
                    div_rm_r       <= u1_rm;
                    div_rd_r       <= u1_rd;
                    div_spec_r     <= 1'b0;
                    div_spec_res_r <= 64'b0;
                    div_spec_flg_r <= 5'b0;

                    if (u1_op == FPU_DIV) begin
                        logic res_s;
                        res_s = u1_a.sign ^ u1_b.sign;
                        div_sign_r <= res_s;
                        if (u1_a.is_nan || u1_b.is_nan) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= qnan_v;
                            div_spec_flg_r <= {(u1_a.is_snan || u1_b.is_snan), 4'b0};
                        end
                        else if ((u1_a.is_inf && u1_b.is_inf) || (u1_a.is_zero && u1_b.is_zero)) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= qnan_v;
                            div_spec_flg_r <= 5'b10000;
                        end
                        else if (u1_a.is_inf) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= u1_d ? {res_s, 11'h7ff, 52'b0}
                                                   : {32'hffff_ffff, res_s, 8'hff, 23'b0};
                        end
                        else if (u1_b.is_zero) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= u1_d ? {res_s, 11'h7ff, 52'b0}
                                                   : {32'hffff_ffff, res_s, 8'hff, 23'b0};
                            div_spec_flg_r <= 5'b01000;
                        end
                        else if (u1_a.is_zero || u1_b.is_inf) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= u1_d ? {res_s, 63'b0}
                                                   : {32'hffff_ffff, res_s, 31'b0};
                        end
                        else begin
                            logic [54:0] num0, den0;
                            den0 = {2'b0, u1_b.mant};
                            if (u1_a.mant < u1_b.mant) begin
                                num0 = {1'b0, u1_a.mant, 1'b0};
                                div_exp_r <= (u1_a.exp - u1_b.exp) - 13'sd1;
                            end
                            else begin
                                num0 = {2'b0, u1_a.mant};
                                div_exp_r <= u1_a.exp - u1_b.exp;
                            end
                            div_den_r  <= {1'b0, den0};
                            div_den3_r <= {3'b0, den0, 1'b0} + {4'b0, den0};
                            div_rem_r  <= {2'b0, num0 - den0};
                            div_quo_r  <= 56'd1;
                            div_cnt_r  <= u1_d ? 6'd27 : 6'd13;
                        end
                    end
                    else begin
                        div_sign_r <= u1_a.sign;
                        if (u1_a.is_nan) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= qnan_v;
                            div_spec_flg_r <= {u1_a.is_snan, 4'b0};
                        end
                        else if (u1_a.is_zero) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= u1_d ? {u1_a.sign, 63'b0}
                                                   : {32'hffff_ffff, u1_a.sign, 31'b0};
                        end
                        else if (u1_a.sign) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= qnan_v;
                            div_spec_flg_r <= 5'b10000;
                        end
                        else if (u1_a.is_inf) begin
                            div_spec_r     <= 1'b1;
                            div_spec_res_r <= u1_d ? {1'b0, 11'h7ff, 52'b0}
                                                   : {32'hffff_ffff, 1'b0, 8'hff, 23'b0};
                        end
                        else begin
                            logic signed [12:0] e_even;
                            if (u1_a.exp[0]) begin
                                sqrt_rad_r <= {u1_a.mant, 59'b0};
                                e_even = u1_a.exp - 13'sd1;
                            end
                            else begin
                                sqrt_rad_r <= {1'b0, u1_a.mant, 58'b0};
                                e_even = u1_a.exp;
                            end
                            div_exp_r   <= e_even >>> 1;
                            sqrt_rem_r  <= 56'b0;
                            sqrt_root_r <= 56'b0;
                            div_cnt_r   <= u1_d ? 6'd55 : 6'd26;
                        end
                    end
                end
            end

            DIV_RUN: begin
                logic [58:0] p;
                logic [58:0] d1, d2, d3;
                logic [58:0] s1, s2, s3;
                logic [1:0]  dig;
                logic [56:0] nrem;
                p  = {div_rem_r, 2'b00};
                d1 = {3'b0, div_den_r};
                d2 = {2'b0, div_den_r, 1'b0};
                d3 = div_den3_r;
                s1 = p - d1;
                s2 = p - d2;
                s3 = p - d3;
                if (!s3[58]) begin
                    dig  = 2'd3;
                    nrem = s3[56:0];
                end
                else if (!s2[58]) begin
                    dig  = 2'd2;
                    nrem = s2[56:0];
                end
                else if (!s1[58]) begin
                    dig  = 2'd1;
                    nrem = s1[56:0];
                end
                else begin
                    dig  = 2'd0;
                    nrem = p[56:0];
                end

                if (div_cnt_r == 6'd1) begin
                    if (div_d_r) begin
                        div_quo_r <= {div_quo_r[53:0], dig};
                        div_rem_r <= nrem;
                    end
                    else begin
                        div_quo_r <= {30'b0, div_quo_r[24:0], dig[1]};
                        div_rem_r <= nrem | {56'b0, dig[0]};
                    end
                end
                else begin
                    div_quo_r <= {div_quo_r[53:0], dig};
                    div_rem_r <= nrem;
                    div_cnt_r <= div_cnt_r - 6'd1;
                end
            end

            SQRT_RUN: begin
                logic [57:0] trial_rem;
                logic [57:0] test_sub;
                logic [57:0] diff;
                trial_rem = {sqrt_rem_r, sqrt_rad_r[111:110]};
                test_sub  = {sqrt_root_r, 2'b01};
                diff      = trial_rem - test_sub;
                sqrt_rad_r <= {sqrt_rad_r[109:0], 2'b00};
                if (!diff[57]) begin
                    sqrt_rem_r  <= diff[55:0];
                    sqrt_root_r <= {sqrt_root_r[54:0], 1'b1};
                end
                else begin
                    sqrt_rem_r  <= trial_rem[55:0];
                    sqrt_root_r <= {sqrt_root_r[54:0], 1'b0};
                end

                if (div_cnt_r == 6'd1) begin
                    div_quo_r <= !diff[57] ? {sqrt_root_r[54:0], 1'b1} : {sqrt_root_r[54:0], 1'b0};
                    div_rem_r <= !diff[57] ? {1'b0, diff[55:0]} : {1'b0, trial_rem[55:0]};
                end
                else begin
                    div_cnt_r <= div_cnt_r - 6'd1;
                end
            end

            default: begin
            end
        endcase
    end
endmodule
