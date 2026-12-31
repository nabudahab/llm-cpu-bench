`ifndef APEX_FPU_SV
`define APEX_FPU_SV
`include "core_uarch_pkg.vh"

// IEEE-754-2008 compliant single- (F) and double-precision (D) FPU for Prism-Apex.
// Supports NaN-boxing, canonical qNaNs, subnormals, all 5 rounding modes, tininess
// after rounding, and exact fflags (NV, DZ, OF, UF, NX).
//
// Latencies (all inputs are registered in FP_IDLE before any arithmetic):
//   - Fast ops (fsgnj, fmin/fmax, fcmp, fclass, fmv, fcvt.*): 2 cycles
//   - FADD / FSUB / FMUL (SP & DP): 6 cycles; FMA: 8 cycles (27x27 partial prods + split align/add/norm/round)
//   - FDIV / FSQRT: 1 cycle input reg + iterative exact restoring engine -> shared rounder
module apex_fpu #(
    parameter bit HAS_D = 1'b1
) (
    input  logic                         clk,
    input  logic                         n_rst,
    input  logic                         start,
    input  core_uarch_pkg::apex_fpu_op_t op,
    input  logic                         is_dp,    // 1 = double-precision, 0 = single-precision
    input  logic [2:0]                   rm,       // effective rounding mode (already resolved DYN)
    input  logic [63:0]                  rs1_f,    // raw 64-bit FP reg (or zero-ext int for fmv/fcvt.x.w)
    input  logic [63:0]                  rs2_f,
    input  logic [63:0]                  rs3_f,
    input  logic [31:0]                  rs1_i,    // integer rs1 for fmv.w.x / fcvt.{s,d}.{w,wu}
    output logic                         busy,
    output logic                         done,
    output logic [63:0]                  f_result, // NaN-boxed for SP results
    output logic [31:0]                  i_result, // integer result for fmv.x.w/fcmp/fclass/fcvt.w
    output logic [4:0]                   fflags    // {NV, DZ, OF, UF, NX}
);
    import core_uarch_pkg::*;

    localparam logic [31:0] QNAN_S = 32'h7FC00000;
    localparam logic [63:0] QNAN_D = 64'h7FF8000000000000;

    // Rounding mode encodings
    localparam logic [2:0] RM_RNE = 3'b000;
    localparam logic [2:0] RM_RTZ = 3'b001;
    localparam logic [2:0] RM_RDN = 3'b010;
    localparam logic [2:0] RM_RUP = 3'b011;
    localparam logic [2:0] RM_RMM = 3'b100;

    // Unboxed SP helper: non-NaN-boxed SP reads as canonical qNaN
    function automatic logic [31:0] unbox_s(input logic [63:0] v);
        return (v[63:32] == 32'hFFFFFFFF) ? v[31:0] : QNAN_S;
    endfunction

    function automatic logic [63:0] box_s(input logic [31:0] v);
        return {32'hFFFFFFFF, v};
    endfunction

    function automatic logic is_snan_s(input logic [31:0] v);
        return (v[30:23] == 8'hFF) && (v[22:0] != 23'd0) && !v[22];
    endfunction

    function automatic logic is_qnan_s(input logic [31:0] v);
        return (v[30:23] == 8'hFF) && v[22];
    endfunction

    function automatic logic is_nan_s(input logic [31:0] v);
        return (v[30:23] == 8'hFF) && (v[22:0] != 23'd0);
    endfunction

    function automatic logic is_inf_s(input logic [31:0] v);
        return (v[30:23] == 8'hFF) && (v[22:0] == 23'd0);
    endfunction

    function automatic logic is_zero_s(input logic [31:0] v);
        return (v[30:0] == 31'd0);
    endfunction

    function automatic logic is_snan_d(input logic [63:0] v);
        return (v[62:52] == 11'h7FF) && (v[51:0] != 52'd0) && !v[51];
    endfunction

    function automatic logic is_nan_d(input logic [63:0] v);
        return (v[62:52] == 11'h7FF) && (v[51:0] != 52'd0);
    endfunction

    function automatic logic is_inf_d(input logic [63:0] v);
        return (v[62:52] == 11'h7FF) && (v[51:0] == 52'd0);
    endfunction

    function automatic logic is_zero_d(input logic [63:0] v);
        return (v[62:0] == 63'd0);
    endfunction

    function automatic logic [5:0] clz53(input logic [52:0] x);
        logic [5:0] n;
        logic [52:0] y;
        n = 6'd0;
        y = x;
        if (y == 53'd0) begin
            return 6'd53;
        end
        if (y[52:21] == 32'd0) begin
            n = n + 6'd32;
            y = y << 32;
        end
        if (y[52:37] == 16'd0) begin
            n = n + 6'd16;
            y = y << 16;
        end
        if (y[52:45] == 8'd0) begin
            n = n + 6'd8;
            y = y << 8;
        end
        if (y[52:49] == 4'd0) begin
            n = n + 6'd4;
            y = y << 4;
        end
        if (y[52:51] == 2'd0) begin
            n = n + 6'd2;
            y = y << 2;
        end
        if (!y[52]) begin
            n = n + 6'd1;
        end
        return n;
    endfunction

    function automatic logic [7:0] clz164(input logic [163:0] x);
        logic [7:0] n;
        logic [163:0] y;
        n = 8'd0;
        y = x;
        if (y == 164'd0) begin
            return 8'd164;
        end
        if (y[163:36] == 128'd0) begin
            n = n + 8'd128;
            y = y << 128;
        end
        if (y[163:100] == 64'd0) begin
            n = n + 8'd64;
            y = y << 64;
        end
        if (y[163:132] == 32'd0) begin
            n = n + 8'd32;
            y = y << 32;
        end
        if (y[163:148] == 16'd0) begin
            n = n + 8'd16;
            y = y << 16;
        end
        if (y[163:156] == 8'd0) begin
            n = n + 8'd8;
            y = y << 8;
        end
        if (y[163:160] == 4'd0) begin
            n = n + 8'd4;
            y = y << 4;
        end
        if (y[163:162] == 2'd0) begin
            n = n + 8'd2;
            y = y << 2;
        end
        if (!y[163]) begin
            n = n + 8'd1;
        end
        return n;
    endfunction

    function automatic logic sticky_drop26(input logic [25:0] x, input int unsigned sh);
        if (sh == 0) begin
            return 1'b0;
        end
        else if (sh >= 26) begin
            return (x != 26'd0);
        end
        else begin
            return ((x << (26 - sh)) != 26'd0);
        end
    endfunction

    function automatic logic sticky_drop53(input logic [52:0] x, input int unsigned sh);
        if (sh == 0) begin
            return 1'b0;
        end
        else if (sh >= 53) begin
            return (x != 53'd0);
        end
        else begin
            return ((x << (53 - sh)) != 53'd0);
        end
    endfunction

    function automatic logic sticky_drop55(input logic [54:0] x, input int unsigned sh);
        if (sh == 0) begin
            return 1'b0;
        end
        else if (sh >= 55) begin
            return (x != 55'd0);
        end
        else begin
            return ((x << (55 - sh)) != 55'd0);
        end
    endfunction

    function automatic logic sticky_drop164(input logic [163:0] x, input int unsigned sh);
        if (sh == 0) begin
            return 1'b0;
        end
        else if (sh >= 164) begin
            return (x != 164'd0);
        end
        else begin
            return ((x << (164 - sh)) != 164'd0);
        end
    endfunction

    // Rounding increment decision per IEEE-754-2008
    function automatic logic round_inc(
        input logic       sign,
        input logic       lsb,
        input logic       g,
        input logic       r,
        input logic       s,
        input logic [2:0] mode
    );
        logic inexact;
        inexact = g | r | s;
        case (mode)
            RM_RNE:  return g & (r | s | lsb);
            RM_RTZ:  return 1'b0;
            RM_RDN:  return sign & inexact;
            RM_RUP:  return ~sign & inexact;
            RM_RMM:  return g;
            default: return 1'b0;
        endcase
    endfunction

    // IEEE-754 packer + rounder with tininess-after-rounding.
    // Input: normalized significand sig_in = {1'b1, frac[MW-1:0], G, R} (55 bits, MSB=54 for DP; left-aligned
    // for SP when is_d=0, i.e. sig_in[54]=1, sig_in[53:31]=frac23, sig_in[30]=G, sig_in[29]=R, or use separate!)
    // Keeping explicit separate SP/DP pack functions avoids any bit-indexing mistakes.
    function automatic logic [68:0] round_pack_s(
        input logic        sign,
        input logic signed [13:0] exp_in, // biased exponent (1..254 normal)
        input logic [25:0] sig_in,        // {hidden, frac[22:0], G, R}
        input logic        sticky_in,
        input logic [2:0]  mode
    );
        logic [25:0] s_sig;
        logic        s_stk;
        logic        is_sub;
        logic        tiny_after;
        logic        inc_sub;
        logic        inc_nrm;
        logic [24:0] rounded;
        logic signed [13:0] exp_o;
        logic        inexact;
        logic        of_flag;
        logic        uf_flag;
        logic [31:0] res;
        logic [4:0]  flg;

        s_sig      = sig_in;
        s_stk      = sticky_in;
        is_sub     = (exp_in <= 14'sd0);
        tiny_after = 1'b0;
        of_flag    = 1'b0;
        uf_flag    = 1'b0;
        exp_o      = exp_in;

        if (is_sub) begin
            int unsigned sh;
            logic [25:0] shifted;
            logic        lost;
            logic [24:0] norm_rnd;

            // Check tininess AFTER rounding at unbounded exponent (only possible to round up to 2^E_MIN at exp_in == 0).
            inc_nrm  = round_inc(sign, sig_in[2], sig_in[1], sig_in[0], sticky_in, mode);
            norm_rnd = {1'b0, sig_in[25:2]} + {24'd0, inc_nrm};
            tiny_after = (exp_in < 14'sd0) || ((exp_in == 14'sd0) && !norm_rnd[24]);

            sh = int'(14'sd1 - exp_in);
            if (sh >= 27) begin
                shifted = 26'd0;
                lost    = (sig_in != 26'd0) || sticky_in;
            end
            else begin
                shifted = sig_in >> sh;
                lost    = sticky_in || sticky_drop26(sig_in, sh);
            end
            s_sig   = shifted;
            s_stk   = lost;
            inexact = s_sig[1] | s_sig[0] | s_stk;
            inc_sub = round_inc(sign, s_sig[2], s_sig[1], s_sig[0], s_stk, mode);
            rounded = {1'b0, s_sig[25:2]} + {24'd0, inc_sub};
            if (rounded[23]) begin
                res = {sign, 8'd1, rounded[22:0]};
            end
            else begin
                res = {sign, 8'd0, rounded[22:0]};
            end
            uf_flag = tiny_after & inexact;
            flg     = {1'b0, 1'b0, 1'b0, uf_flag, inexact};
        end
        else begin
            inexact = s_sig[1] | s_sig[0] | s_stk;
            inc_nrm = round_inc(sign, s_sig[2], s_sig[1], s_sig[0], s_stk, mode);
            rounded = {1'b0, s_sig[25:2]} + {24'd0, inc_nrm};
            if (rounded[24]) begin
                exp_o = exp_in + 14'sd1;
            end
            if (exp_o >= 14'sd255) begin
                of_flag = 1'b1;
                inexact = 1'b1;
                if (mode == RM_RNE || mode == RM_RMM ||
                    (mode == RM_RDN && sign) || (mode == RM_RUP && !sign)) begin
                    res = {sign, 8'hFF, 23'd0};
                end
                else begin
                    res = {sign, 8'hFE, 23'h7FFFFF};
                end
            end
            else begin
                res = {sign, exp_o[7:0], rounded[22:0]};
            end
            flg = {1'b0, 1'b0, of_flag, 1'b0, inexact};
        end
        return {box_s(res), flg};
    endfunction

    function automatic logic [68:0] round_pack_d(
        input logic        sign,
        input logic signed [14:0] exp_in, // biased exponent (1..2046 normal)
        input logic [54:0] sig_in,        // {hidden, frac[51:0], G, R}
        input logic        sticky_in,
        input logic [2:0]  mode
    );
        logic [54:0] s_sig;
        logic        s_stk;
        logic        is_sub;
        logic        tiny_after;
        logic        inc_sub;
        logic        inc_nrm;
        logic [53:0] rounded;
        logic signed [14:0] exp_o;
        logic        inexact;
        logic        of_flag;
        logic        uf_flag;
        logic [63:0] res;
        logic [4:0]  flg;

        s_sig      = sig_in;
        s_stk      = sticky_in;
        is_sub     = (exp_in <= 15'sd0);
        tiny_after = 1'b0;
        of_flag    = 1'b0;
        uf_flag    = 1'b0;
        exp_o      = exp_in;

        if (is_sub) begin
            int unsigned sh;
            logic [54:0] shifted;
            logic        lost;
            logic [53:0] norm_rnd;

            inc_nrm    = round_inc(sign, sig_in[2], sig_in[1], sig_in[0], sticky_in, mode);
            norm_rnd   = {1'b0, sig_in[54:2]} + {53'd0, inc_nrm};
            tiny_after = (exp_in < 15'sd0) || ((exp_in == 15'sd0) && !norm_rnd[53]);

            sh = int'(15'sd1 - exp_in);
            if (sh >= 56) begin
                shifted = 55'd0;
                lost    = (sig_in != 55'd0) || sticky_in;
            end
            else begin
                shifted = sig_in >> sh;
                lost    = sticky_in || sticky_drop55(sig_in, sh);
            end
            s_sig   = shifted;
            s_stk   = lost;
            inexact = s_sig[1] | s_sig[0] | s_stk;
            inc_sub = round_inc(sign, s_sig[2], s_sig[1], s_sig[0], s_stk, mode);
            rounded = {1'b0, s_sig[54:2]} + {53'd0, inc_sub};
            if (rounded[52]) begin
                res = {sign, 11'd1, rounded[51:0]};
            end
            else begin
                res = {sign, 11'd0, rounded[51:0]};
            end
            uf_flag = tiny_after & inexact;
            flg     = {1'b0, 1'b0, 1'b0, uf_flag, inexact};
        end
        else begin
            inexact = s_sig[1] | s_sig[0] | s_stk;
            inc_nrm = round_inc(sign, s_sig[2], s_sig[1], s_sig[0], s_stk, mode);
            rounded = {1'b0, s_sig[54:2]} + {53'd0, inc_nrm};
            if (rounded[53]) begin
                exp_o = exp_in + 15'sd1;
            end
            if (exp_o >= 15'sd2047) begin
                of_flag = 1'b1;
                inexact = 1'b1;
                if (mode == RM_RNE || mode == RM_RMM ||
                    (mode == RM_RDN && sign) || (mode == RM_RUP && !sign)) begin
                    res = {sign, 11'h7FF, 52'd0};
                end
                else begin
                    res = {sign, 11'h7FE, 52'hFFFFFFFFFFFFF};
                end
            end
            else begin
                res = {sign, exp_o[10:0], rounded[51:0]};
            end
            flg = {1'b0, 1'b0, of_flag, 1'b0, inexact};
        end
        return {res, flg};
    endfunction

    // =========================================================================
    // Unified FSM covering Fast, 4-stage FMA, and iterative FDIV/FSQRT
    // =========================================================================
    // Unified FSM covering Fast, pipelined FMA, and iterative FDIV/FSQRT.
    // Every heavy arithmetic step sits in its own registered stage so Vivado meets high Fmax.
    typedef enum logic [3:0] {
        FP_IDLE,
        FP_EXEC_IN,  // registered inputs -> fast op, DIV/SQRT setup, or FMA setup
        FP_FMA_S1,   // 4x partial products (27x27/27x26/26x26 -> DSP48E1 PREG)
        FP_FMA_S1B,  // sum partial products -> p_full_r (FMUL skips align/add to S3)
        FP_FMA_S2,   // align barrel shift & sticky computation
        FP_FMA_ADD,  // 164-bit compare + add/sub -> sum_mag_r
        FP_FMA_S3,   // sum registered -> clz164
        FP_FMA_S3B,  // lz registered -> normalize shift & sticky
        FP_FMA_SUB,  // subnormal right-shift & sticky -> rnd_*_r
        FP_FMA_RND,  // round increment, add & overflow pack
        FP_CVT_RND,  // CVT_WF/WUF shifted magnitude/GRS registered -> round & saturate
        FP_PACK_S,   // CVT_SD / CVT_FW(SP) unpacked -> round_pack_s
        FP_DS_SETUP, // DIV/SQRT unpacked -> special check & init
        FP_DIV_RUN,
        FP_SQRT_RUN
    } fp_state_t;
    fp_state_t state;

    // Latched operation parameters and raw operands (breaks forwarding -> FPU path)
    apex_fpu_op_t op_r;
    logic         dp_r;
    logic [2:0]   rm_r;
    logic [63:0]  in_rs1_f_r;
    logic [63:0]  in_rs2_f_r;
    logic [63:0]  in_rs3_f_r;
    logic [31:0]  in_rs1_i_r;

    // Unpacked operands for FMA / DIV / SQRT (unified 53-bit significand, 15-bit signed biased exp)
    logic        a_s_r, b_s_r, c_s_r;
    logic signed [14:0] a_e_r, b_e_r, c_e_r;
    logic [52:0] a_m_r, b_m_r, c_m_r;
    logic        fma_special_r;
    logic [63:0] fma_spec_res_r;
    logic [4:0]  fma_spec_flg_r;
    logic        fma_c_is_zero_r;
    logic        fma_p_is_zero_r;
    logic        fma_p_sign_r;
    logic        fma_c_sign_r;

    // FMA stage 1 -> stage 1B (registered partial products avoid 9-DSP cascade)
    (* use_dsp = "yes" *) logic [53:0] p_ll_r;
    (* use_dsp = "yes" *) logic [52:0] p_lh_r;
    (* use_dsp = "yes" *) logic [52:0] p_hl_r;
    (* use_dsp = "yes" *) logic [51:0] p_hh_r;

    // FMA stage 1B -> stage 2 (product register)
    logic [105:0]       p_full_r;
    logic signed [14:0] p_exp_r;
    logic signed [14:0] c_exp_s1_r;
    logic [52:0]        c_man_s1_r;

    // FMA stage 2 -> ADD (aligned operand registers)
    logic [163:0]       aln_p_r;
    logic [163:0]       aln_c_r;
    logic               aln_p_stk_r;
    logic               aln_c_stk_r;
    logic signed [14:0] aln_exp_r;

    // FMA ADD -> stage 3 (sum register)
    logic         sum_sign_r;
    logic [163:0] sum_mag_r;
    logic         sum_stk_r;
    logic signed [14:0] sum_exp_r;
    logic         sum_exact_zero_r;

    // FMA stage 3 -> output (normalized significand register)
    logic         norm_sign_r;
    logic signed [14:0] norm_exp_r;
    logic [54:0]  norm_sig_r;
    logic         norm_stk_r;

    // DIV / SQRT iterative state
    logic         ds_sign_r;
    logic signed [14:0] ds_exp_r;
    logic [110:0] ds_rem_r;     // remainder for restoring div/sqrt
    logic [110:0] ds_den_r;     // divisor / trial root accumulator
    logic [54:0]  ds_quo_r;     // quotient / root bits
    logic [6:0]   ds_cnt_r;     // iterations left (SP=26, DP=55)

    // Helper: unpack SP or DP into (is_nan, is_snan, is_inf, is_zero, sign, exp_biased, norm_man53)
    // Note: normalized mantissa has implicit 1 at bit [52] (for both SP and DP: SP shifted left by 29).
    task automatic unpack_any(
        input  logic [63:0] raw,
        input  logic        is_d,
        output logic        is_nan,
        output logic        is_snan,
        output logic        is_inf,
        output logic        is_zero,
        output logic        sign,
        output logic signed [14:0] exp_b,
        output logic [52:0] man
    );
        if (is_d) begin
            logic [10:0] e;
            logic [51:0] f;
            sign    = raw[63];
            e       = raw[62:52];
            f       = raw[51:0];
            is_nan  = (e == 11'h7FF) && (f != 52'd0);
            is_snan = is_nan && !f[51];
            is_inf  = (e == 11'h7FF) && (f == 52'd0);
            is_zero = (e == 11'd0)   && (f == 52'd0);
            if (e == 11'd0) begin
                if (f == 52'd0) begin
                    exp_b = 15'sd0;
                    man   = 53'd0;
                end
                else begin
                    logic [5:0] lz;
                    lz    = clz53({1'b0, f});
                    exp_b = 15'sd1 - signed'({9'd0, lz});
                    man   = {1'b0, f} << lz;
                end
            end
            else begin
                exp_b = signed'({4'd0, e});
                man   = {1'b1, f};
            end
        end
        else begin
            logic [31:0] v;
            logic [7:0]  e;
            logic [22:0] f;
            v       = unbox_s(raw);
            sign    = v[31];
            e       = v[30:23];
            f       = v[22:0];
            is_nan  = (e == 8'hFF) && (f != 23'd0);
            is_snan = is_nan && !f[22];
            is_inf  = (e == 8'hFF) && (f == 23'd0);
            is_zero = (e == 8'd0)  && (f == 23'd0);
            if (e == 8'd0) begin
                if (f == 23'd0) begin
                    exp_b = 15'sd0;
                    man   = 53'd0;
                end
                else begin
                    logic [5:0] lz;
                    lz    = clz53({1'b0, f, 29'd0});
                    exp_b = 15'sd1 - signed'({9'd0, lz});
                    man   = {1'b0, f, 29'd0} << lz;
                end
            end
            else begin
                exp_b = signed'({7'd0, e});
                man   = {1'b1, f, 29'd0};
            end
        end
    endtask

    // =========================================================================
    // Fast combinational path (computed from registered inputs in FP_EXEC_IN)
    // =========================================================================
    logic        fast_op;
    logic [63:0] fast_fres;
    logic [31:0] fast_ires;
    logic [4:0]  fast_flg;

    // CVT_WF / CVT_WUF stage-1 combinational outputs (registered into FP_CVT_RND)
    logic        cvt_op;
    logic        cvt_special;
    logic [31:0] cvt_spec_ires;
    logic [4:0]  cvt_spec_flg;
    logic        cvt_sign;
    logic        cvt_unsigned;
    logic [33:0] cvt_mag;
    logic        cvt_g;
    logic        cvt_r;
    logic        cvt_s;

    // Registered CVT_WF / CVT_WUF pipeline state
    logic        cvt_special_r;
    logic [31:0] cvt_spec_ires_r;
    logic [4:0]  cvt_spec_flg_r;
    logic        cvt_sign_r;
    logic        cvt_unsigned_r;
    logic [33:0] cvt_mag_r;
    logic        cvt_g_r;
    logic        cvt_r_r;
    logic        cvt_s_r;

    // FP_PACK_S combinational & registered inputs (CVT_SD and SP CVT_FW/FWU)
    logic               pk_op;
    logic               pk_sign;
    logic signed [13:0] pk_exp;
    logic [25:0]        pk_sig;
    logic               pk_stk;
    logic               pk_sign_r;
    logic signed [13:0] pk_exp_r;
    logic [25:0]        pk_sig_r;
    logic               pk_stk_r;

    // FMA normalize stage-3 -> 3B registered shift amount
    logic [7:0]         norm_lz_r;

    // Registered subnormal-aligned payload for FP_FMA_RND
    logic               rnd_is_sub_r;
    logic               rnd_tiny_r;
    logic [54:0]        rnd_sig_r;
    logic               rnd_stk_r;

    // DIV / SQRT unpack flags registered into FP_DS_SETUP
    logic               ds_an_r, ds_asn_r, ds_ai_r, ds_az_r;
    logic               ds_bn_r, ds_bsn_r, ds_bi_r, ds_bz_r;

    always_comb begin
        logic        an, asn, ai, az, as, bn, bsn, bi, bz, bs;
        logic signed [14:0] ae, be, unb_exp;
        logic [52:0] am, bm;
        logic [31:0] u1, u2;
        logic        sbit, is_sub, a_lt_b, pick_a, mag_lt, eq, lt;
        logic        is_unsigned, g, r, s, inc, nv, nx, stk_s, raw_sub;
        logic [33:0] int_mag;
        logic [32:0] mag_rnd;
        logic [31:0] mag, norm;
        logic [5:0]  lz;
        logic [68:0] pk;
        logic [51:0] frac;
        logic [10:0] exp_d;
        logic signed [13:0] exp_s;
        logic [25:0] sig_s;
        int          sh;

        an = 1'b0; asn = 1'b0; ai = 1'b0; az = 1'b0; as = 1'b0;
        bn = 1'b0; bsn = 1'b0; bi = 1'b0; bz = 1'b0; bs = 1'b0;
        ae = '0; be = '0; unb_exp = '0;
        am = '0; bm = '0;
        u1 = '0; u2 = '0;
        sbit = 1'b0; is_sub = 1'b0; a_lt_b = 1'b0; pick_a = 1'b0; mag_lt = 1'b0; eq = 1'b0; lt = 1'b0;
        is_unsigned = 1'b0; g = 1'b0; r = 1'b0; s = 1'b0; inc = 1'b0; nv = 1'b0; nx = 1'b0; stk_s = 1'b0; raw_sub = 1'b0;
        int_mag = '0; mag_rnd = '0; mag = '0; norm = '0; lz = '0; pk = '0;
        frac = '0; exp_d = '0; exp_s = '0; sig_s = '0; sh = 0;

        fast_op       = 1'b0;
        fast_fres     = 64'd0;
        fast_ires     = 32'd0;
        fast_flg      = 5'd0;
        cvt_op        = 1'b0;
        cvt_special   = 1'b0;
        cvt_spec_ires = 32'd0;
        cvt_spec_flg  = 5'd0;
        cvt_sign      = 1'b0;
        cvt_unsigned  = 1'b0;
        cvt_mag       = 34'd0;
        cvt_g         = 1'b0;
        cvt_r         = 1'b0;
        cvt_s         = 1'b0;
        pk_op         = 1'b0;
        pk_sign       = 1'b0;
        pk_exp        = 14'sd0;
        pk_sig        = 26'd0;
        pk_stk        = 1'b0;

        case (op_r)
            FPU_SGNJ, FPU_SGNJN, FPU_SGNJX: begin
                fast_op = 1'b1;
                if (dp_r) begin
                    sbit = (op_r == FPU_SGNJ)  ? in_rs2_f_r[63] :
                           (op_r == FPU_SGNJN) ? ~in_rs2_f_r[63] :
                                                 (in_rs1_f_r[63] ^ in_rs2_f_r[63]);
                    fast_fres = {sbit, in_rs1_f_r[62:0]};
                end
                else begin
                    u1   = unbox_s(in_rs1_f_r);
                    u2   = unbox_s(in_rs2_f_r);
                    sbit = (op_r == FPU_SGNJ)  ? u2[31] :
                           (op_r == FPU_SGNJN) ? ~u2[31] :
                                                 (u1[31] ^ u2[31]);
                    fast_fres = box_s({sbit, u1[30:0]});
                end
            end

            FPU_MV_XW: begin
                fast_op   = 1'b1;
                fast_ires = in_rs1_f_r[31:0]; // No NaN unboxing per spec
            end

            FPU_MV_WX: begin
                fast_op   = 1'b1;
                fast_fres = box_s(in_rs1_i_r);
            end

            FPU_CLASS: begin
                fast_op = 1'b1;
                unpack_any(in_rs1_f_r, dp_r, an, asn, ai, az, as, ae, am);
                u1     = unbox_s(in_rs1_f_r);
                is_sub = dp_r ? (in_rs1_f_r[62:52] == 11'd0 && !az) :
                                (u1[30:23] == 8'd0 && !az);
                if (an) begin
                    fast_ires = asn ? 32'h100 : 32'h200;
                end
                else if (ai) begin
                    fast_ires = as ? 32'h001 : 32'h080;
                end
                else if (az) begin
                    fast_ires = as ? 32'h008 : 32'h010;
                end
                else if (is_sub) begin
                    fast_ires = as ? 32'h004 : 32'h020;
                end
                else begin
                    fast_ires = as ? 32'h002 : 32'h040;
                end
            end

            FPU_MIN, FPU_MAX: begin
                fast_op = 1'b1;
                unpack_any(in_rs1_f_r, dp_r, an, asn, ai, az, as, ae, am);
                unpack_any(in_rs2_f_r, dp_r, bn, bsn, bi, bz, bs, be, bm);
                fast_flg = {(asn | bsn), 4'd0};
                if (an && bn) begin
                    fast_fres = dp_r ? QNAN_D : box_s(QNAN_S);
                end
                else if (an) begin
                    fast_fres = dp_r ? in_rs2_f_r : box_s(unbox_s(in_rs2_f_r));
                end
                else if (bn) begin
                    fast_fres = dp_r ? in_rs1_f_r : box_s(unbox_s(in_rs1_f_r));
                end
                else begin
                    if (az && bz) begin
                        a_lt_b = as && !bs; // -0.0 < +0.0
                    end
                    else if (as != bs) begin
                        a_lt_b = as;
                    end
                    else begin
                        if (dp_r) begin
                            mag_lt = in_rs1_f_r[62:0] < in_rs2_f_r[62:0];
                        end
                        else begin
                            u1     = unbox_s(in_rs1_f_r);
                            u2     = unbox_s(in_rs2_f_r);
                            mag_lt = u1[30:0] < u2[30:0];
                        end
                        a_lt_b = as ? !mag_lt : mag_lt;
                    end
                    pick_a = (op_r == FPU_MIN) ? a_lt_b : !a_lt_b;
                    if (az && bz) begin
                        fast_fres = dp_r ? {((op_r == FPU_MIN) ? (as | bs) : (as & bs)), 63'd0}
                                         : box_s({((op_r == FPU_MIN) ? (as | bs) : (as & bs)), 31'd0});
                    end
                    else begin
                        fast_fres = pick_a ? (dp_r ? in_rs1_f_r : box_s(unbox_s(in_rs1_f_r)))
                                           : (dp_r ? in_rs2_f_r : box_s(unbox_s(in_rs2_f_r)));
                    end
                end
            end

            FPU_FEQ, FPU_FLT, FPU_FLE: begin
                fast_op = 1'b1;
                unpack_any(in_rs1_f_r, dp_r, an, asn, ai, az, as, ae, am);
                unpack_any(in_rs2_f_r, dp_r, bn, bsn, bi, bz, bs, be, bm);
                if (op_r == FPU_FEQ) begin
                    fast_flg = {(asn | bsn), 4'd0};
                end
                else begin
                    fast_flg = {(an | bn), 4'd0};
                end
                if (an || bn) begin
                    fast_ires = 32'd0;
                end
                else begin
                    if (az && bz) begin
                        eq = 1'b1;
                        lt = 1'b0;
                    end
                    else if (dp_r) begin
                        eq = (in_rs1_f_r == in_rs2_f_r);
                        if (as != bs) begin
                            lt = as;
                        end
                        else begin
                            lt = as ? (in_rs1_f_r[62:0] > in_rs2_f_r[62:0]) : (in_rs1_f_r[62:0] < in_rs2_f_r[62:0]);
                        end
                    end
                    else begin
                        u1 = unbox_s(in_rs1_f_r);
                        u2 = unbox_s(in_rs2_f_r);
                        eq = (u1 == u2);
                        if (as != bs) begin
                            lt = as;
                        end
                        else begin
                            lt = as ? (u1[30:0] > u2[30:0]) : (u1[30:0] < u2[30:0]);
                        end
                    end
                    fast_ires = (op_r == FPU_FEQ) ? {31'd0, eq} :
                                (op_r == FPU_FLT) ? {31'd0, lt} :
                                                    {31'd0, (lt | eq)};
                end
            end

            FPU_CVT_WF, FPU_CVT_WUF: begin
                // Bypass unpack_any/clz53: subnormals always have |x| < 1.0 (int_mag = 0, sticky = frac != 0).
                // Rounding and overflow saturation execute in FP_CVT_RND to break the sticky->round->fflags path.
                cvt_op       = 1'b1;
                is_unsigned  = (op_r == FPU_CVT_WUF);
                cvt_unsigned = is_unsigned;
                raw_sub      = 1'b0;
                if (dp_r) begin
                    as      = in_rs1_f_r[63];
                    an      = (in_rs1_f_r[62:52] == 11'h7FF) && (in_rs1_f_r[51:0] != 52'd0);
                    ai      = (in_rs1_f_r[62:52] == 11'h7FF) && (in_rs1_f_r[51:0] == 52'd0);
                    az      = (in_rs1_f_r[62:0]  == 63'd0);
                    raw_sub = (in_rs1_f_r[62:52] == 11'd0) && !az;
                    ae      = signed'({4'd0, in_rs1_f_r[62:52]});
                    am      = {1'b1, in_rs1_f_r[51:0]};
                    unb_exp = ae - 15'sd1023;
                end
                else begin
                    u1      = unbox_s(in_rs1_f_r);
                    as      = u1[31];
                    an      = (u1[30:23] == 8'hFF) && (u1[22:0] != 23'd0);
                    ai      = (u1[30:23] == 8'hFF) && (u1[22:0] == 23'd0);
                    az      = (u1[30:0]  == 31'd0);
                    raw_sub = (u1[30:23] == 8'd0) && !az;
                    ae      = signed'({7'd0, u1[30:23]});
                    am      = {1'b1, u1[22:0], 29'd0};
                    unb_exp = ae - 15'sd127;
                end
                cvt_sign = as;

                if (an) begin
                    cvt_special   = 1'b1;
                    cvt_spec_ires = is_unsigned ? 32'hFFFFFFFF : 32'h7FFFFFFF;
                    cvt_spec_flg  = 5'b10000;
                end
                else if (ai) begin
                    cvt_special   = 1'b1;
                    cvt_spec_ires = is_unsigned ? (as ? 32'd0 : 32'hFFFFFFFF)
                                                : (as ? 32'h80000000 : 32'h7FFFFFFF);
                    cvt_spec_flg  = 5'b10000;
                end
                else if (az) begin
                    cvt_special   = 1'b1;
                    cvt_spec_ires = 32'd0;
                    cvt_spec_flg  = 5'd0;
                end
                else if (raw_sub) begin
                    cvt_mag = 34'd0;
                    cvt_g   = 1'b0;
                    cvt_r   = 1'b0;
                    cvt_s   = 1'b1;
                end
                else if (unb_exp > 15'sd32) begin
                    cvt_special   = 1'b1;
                    cvt_spec_ires = is_unsigned ? (as ? 32'd0 : 32'hFFFFFFFF)
                                                : (as ? 32'h80000000 : 32'h7FFFFFFF);
                    cvt_spec_flg  = 5'b10000;
                end
                else begin
                    if (unb_exp >= 15'sd0) begin
                        sh = 52 - int'(unb_exp);
                        if (sh >= 2) begin
                            cvt_mag = 34'(am >> sh);
                            cvt_g   = am[sh - 1];
                            cvt_r   = am[sh - 2];
                            cvt_s   = sticky_drop53(am, sh - 2);
                        end
                        else if (sh == 1) begin
                            cvt_mag = 34'(am >> 1);
                            cvt_g   = am[0];
                            cvt_r   = 1'b0;
                            cvt_s   = 1'b0;
                        end
                        else begin
                            cvt_mag = 34'(am << (-sh));
                            cvt_g   = 1'b0;
                            cvt_r   = 1'b0;
                            cvt_s   = 1'b0;
                        end
                    end
                    else begin
                        cvt_mag = 34'd0;
                        if (unb_exp == -15'sd1) begin
                            cvt_g = 1'b1;
                            cvt_r = am[51];
                            cvt_s = (am[50:0] != 51'd0);
                        end
                        else if (unb_exp == -15'sd2) begin
                            cvt_g = 1'b0;
                            cvt_r = 1'b1;
                            cvt_s = (am[51:0] != 52'd0);
                        end
                        else begin
                            cvt_g = 1'b0;
                            cvt_r = 1'b0;
                            cvt_s = 1'b1;
                        end
                    end
                end
            end

            FPU_CVT_FW, FPU_CVT_FWU: begin
                fast_op = 1'b1;
                if (op_r == FPU_CVT_FW) begin
                    as  = in_rs1_i_r[31];
                    mag = as ? (~in_rs1_i_r + 32'd1) : in_rs1_i_r;
                end
                else begin
                    as  = 1'b0;
                    mag = in_rs1_i_r;
                end
                if (mag == 32'd0) begin
                    fast_fres = dp_r ? 64'd0 : box_s(32'd0);
                    fast_flg  = 5'd0;
                end
                else begin
                    lz   = clz32(mag);
                    norm = mag << lz;
                    if (dp_r) begin
                        exp_d     = 11'd1023 + 11'd31 - {5'd0, lz};
                        frac      = {norm[30:0], 21'd0};
                        fast_fres = {as, exp_d, frac};
                        fast_flg  = 5'd0;
                    end
                    else begin
                        pk_op   = 1'b1;
                        pk_sign = as;
                        pk_exp  = 14'sd127 + 14'sd31 - signed'({8'd0, lz});
                        pk_sig  = norm[31:6];
                        pk_stk  = (norm[5:0] != 6'd0);
                        fast_op = 1'b0;
                    end
                end
            end

            FPU_CVT_SD: begin
                // Bypass unpack_any/clz53: DP subnormals always underflow SP (exp = -200 forces full sticky shift).
                as      = in_rs1_f_r[63];
                an      = (in_rs1_f_r[62:52] == 11'h7FF) && (in_rs1_f_r[51:0] != 52'd0);
                asn     = an && !in_rs1_f_r[51];
                ai      = (in_rs1_f_r[62:52] == 11'h7FF) && (in_rs1_f_r[51:0] == 52'd0);
                az      = (in_rs1_f_r[62:0]  == 63'd0);
                raw_sub = (in_rs1_f_r[62:52] == 11'd0) && !az;
                ae      = signed'({4'd0, in_rs1_f_r[62:52]});
                if (an) begin
                    fast_op   = 1'b1;
                    fast_fres = box_s(QNAN_S);
                    fast_flg  = {asn, 4'd0};
                end
                else if (ai) begin
                    fast_op   = 1'b1;
                    fast_fres = box_s({as, 8'hFF, 23'd0});
                end
                else if (az) begin
                    fast_op   = 1'b1;
                    fast_fres = box_s({as, 31'd0});
                end
                else if (raw_sub) begin
                    pk_op   = 1'b1;
                    pk_sign = as;
                    pk_exp  = -14'sd200;
                    pk_sig  = 26'd0;
                    pk_stk  = 1'b1;
                end
                else begin
                    pk_op   = 1'b1;
                    pk_sign = as;
                    pk_exp  = 14'(ae - 15'sd1023 + 15'sd127);
                    pk_sig  = {1'b1, in_rs1_f_r[51:27]};
                    pk_stk  = (in_rs1_f_r[26:0] != 27'd0);
                end
            end

            FPU_CVT_DS: begin
                fast_op = 1'b1;
                unpack_any(in_rs1_f_r, 1'b0, an, asn, ai, az, as, ae, am);
                if (an) begin
                    fast_fres = QNAN_D;
                    fast_flg  = {asn, 4'd0};
                end
                else if (ai) begin
                    fast_fres = {as, 11'h7FF, 52'd0};
                end
                else if (az) begin
                    fast_fres = {as, 63'd0};
                end
                else begin
                    exp_d     = 11'(ae - 15'sd127 + 15'sd1023);
                    fast_fres = {as, exp_d, am[51:0]};
                    fast_flg  = 5'd0;
                end
            end

            default: fast_op = 1'b0;
        endcase
    end

    // =========================================================================
    // FMA alignment & normalization combinational logic
    // =========================================================================
    // Stage 2: align p_full_r (106 bits) and c_man_s1_r (53 bits) inside 164-bit accumulator.
    // Stage ADD: 164-bit compare + add/sub (separate cycle removes align->add carry chain).
    logic [163:0]       s2_p_aligned, s2_c_aligned;
    logic               s2_p_stk, s2_c_stk;
    logic signed [14:0] s2_exp;

    always_comb begin
        logic signed [14:0] e_diff;
        logic [163:0] p_base;
        logic [163:0] c_base;
        logic         p_stk_loc;
        logic         c_stk_loc;
        logic [163:0] p_sh;
        logic [163:0] c_sh;
        int unsigned  sh;

        e_diff       = '0;
        p_sh         = '0;
        c_sh         = '0;
        sh           = 0;
        p_base       = {3'd0, p_full_r, 55'd0};    // bit 159 = 2^0, bit 160 = 2^1
        c_base       = {4'd0, c_man_s1_r, 107'd0}; // bit 159 = 2^0
        p_stk_loc    = 1'b0;
        c_stk_loc    = 1'b0;
        s2_exp       = p_exp_r;
        s2_p_aligned = 164'd0;
        s2_c_aligned = 164'd0;
        s2_p_stk     = 1'b0;
        s2_c_stk     = 1'b0;

        if (fma_p_is_zero_r && fma_c_is_zero_r) begin
            s2_exp = p_exp_r;
        end
        else if (fma_p_is_zero_r) begin
            s2_c_aligned = c_base;
            s2_exp       = c_exp_s1_r;
        end
        else if (fma_c_is_zero_r) begin
            s2_p_aligned = p_base;
            s2_exp       = p_exp_r;
        end
        else begin
            e_diff = p_exp_r - c_exp_s1_r;
            if (e_diff >= 15'sd0) begin
                sh     = int'(e_diff);
                s2_exp = p_exp_r;
                p_sh   = p_base;
                if (sh >= 164) begin
                    c_sh      = 164'd0;
                    c_stk_loc = (c_base != 164'd0);
                end
                else begin
                    c_sh      = c_base >> sh;
                    c_stk_loc = sticky_drop164(c_base, sh);
                end
            end
            else begin
                sh     = int'(-e_diff);
                s2_exp = c_exp_s1_r;
                c_sh   = c_base;
                if (sh >= 164) begin
                    p_sh      = 164'd0;
                    p_stk_loc = (p_base != 164'd0);
                end
                else begin
                    p_sh      = p_base >> sh;
                    p_stk_loc = sticky_drop164(p_base, sh);
                end
            end
            s2_p_aligned = p_sh;
            s2_c_aligned = c_sh;
            s2_p_stk     = p_stk_loc;
            s2_c_stk     = c_stk_loc;
        end
    end

    logic [163:0] add_sum_mag;
    logic         add_sum_stk;
    logic         add_sum_sign;
    logic         add_exact_zero;

    always_comb begin
        logic p_gt_c;
        p_gt_c         = 1'b0;
        add_sum_mag    = 164'd0;
        add_sum_stk    = 1'b0;
        add_sum_sign   = 1'b0;
        add_exact_zero = 1'b0;

        if (fma_p_is_zero_r && fma_c_is_zero_r) begin
            add_sum_sign   = (fma_p_sign_r == fma_c_sign_r) ? fma_p_sign_r : (rm_r == RM_RDN);
            add_exact_zero = 1'b1;
        end
        else if (fma_p_is_zero_r) begin
            add_sum_mag  = aln_c_r;
            add_sum_sign = fma_c_sign_r;
        end
        else if (fma_c_is_zero_r) begin
            add_sum_mag  = aln_p_r;
            add_sum_sign = fma_p_sign_r;
        end
        else if (fma_p_sign_r == fma_c_sign_r) begin
            add_sum_mag  = aln_p_r + aln_c_r;
            add_sum_stk  = aln_p_stk_r | aln_c_stk_r;
            add_sum_sign = fma_p_sign_r;
        end
        else begin
            p_gt_c = (aln_p_r > aln_c_r) || ((aln_p_r == aln_c_r) && (aln_p_stk_r && !aln_c_stk_r));
            if (aln_p_r == aln_c_r && aln_p_stk_r == aln_c_stk_r) begin
                add_sum_mag    = 164'd0;
                add_sum_stk    = 1'b0;
                add_sum_sign   = (rm_r == RM_RDN);
                add_exact_zero = 1'b1;
            end
            else if (p_gt_c) begin
                add_sum_mag  = aln_p_r - aln_c_r - {163'd0, (!aln_p_stk_r && aln_c_stk_r)};
                add_sum_stk  = aln_p_stk_r | aln_c_stk_r;
                add_sum_sign = fma_p_sign_r;
            end
            else begin
                add_sum_mag  = aln_c_r - aln_p_r - {163'd0, (!aln_c_stk_r && aln_p_stk_r)};
                add_sum_stk  = aln_p_stk_r | aln_c_stk_r;
                add_sum_sign = fma_c_sign_r;
            end
        end
    end

    // Stage 3B: shift sum_mag_r by registered norm_lz_r (bit 159 is 2^0 before shift)
    logic [54:0]        s3_sig;
    logic               s3_stk;
    logic signed [14:0] s3_exp;
    always_comb begin
        logic [163:0] nrm;
        nrm    = sum_mag_r << norm_lz_r;
        // Original bit 159 moved to bit 163 when norm_lz_r == 4
        s3_exp = sum_exp_r + 15'sd4 - signed'({7'd0, norm_lz_r});
        if (dp_r) begin
            s3_sig = nrm[163:109]; // 55 bits: {hidden, frac52, G, R}
            s3_stk = sum_stk_r | (nrm[108:0] != 109'd0);
        end
        else begin
            // SP: 26 bits {hidden, frac23, G, R} placed at s3_sig[25:0]
            s3_sig = {29'd0, nrm[163:138]};
            s3_stk = sum_stk_r | (nrm[137:0] != 138'd0);
        end
    end

    // =========================================================================
    // Sequential FSM
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state           <= FP_IDLE;
            done            <= 1'b0;
            f_result        <= 64'd0;
            i_result        <= 32'd0;
            fflags          <= 5'd0;
            op_r            <= FPU_ADD;
            dp_r            <= 1'b0;
            rm_r            <= 3'd0;
            in_rs1_f_r      <= 64'd0;
            in_rs2_f_r      <= 64'd0;
            in_rs3_f_r      <= 64'd0;
            in_rs1_i_r      <= 32'd0;
            a_s_r           <= 1'b0;
            b_s_r           <= 1'b0;
            c_s_r           <= 1'b0;
            a_e_r           <= 15'sd0;
            b_e_r           <= 15'sd0;
            c_e_r           <= 15'sd0;
            a_m_r           <= 53'd0;
            b_m_r           <= 53'd0;
            c_m_r           <= 53'd0;
            fma_special_r   <= 1'b0;
            fma_spec_res_r  <= 64'd0;
            fma_spec_flg_r  <= 5'd0;
            fma_c_is_zero_r <= 1'b0;
            fma_p_is_zero_r <= 1'b0;
            fma_p_sign_r    <= 1'b0;
            fma_c_sign_r    <= 1'b0;
            p_ll_r          <= 54'd0;
            p_lh_r          <= 53'd0;
            p_hl_r          <= 53'd0;
            p_hh_r          <= 52'd0;
            p_full_r        <= 106'd0;
            p_exp_r         <= 15'sd0;
            c_exp_s1_r      <= 15'sd0;
            c_man_s1_r      <= 53'd0;
            aln_p_r         <= 164'd0;
            aln_c_r         <= 164'd0;
            aln_p_stk_r     <= 1'b0;
            aln_c_stk_r     <= 1'b0;
            aln_exp_r       <= 15'sd0;
            sum_sign_r      <= 1'b0;
            sum_mag_r       <= 164'd0;
            sum_stk_r       <= 1'b0;
            sum_exp_r       <= 15'sd0;
            sum_exact_zero_r <= 1'b0;
            norm_sign_r     <= 1'b0;
            norm_exp_r      <= 15'sd0;
            norm_sig_r      <= 55'd0;
            norm_stk_r      <= 1'b0;
            cvt_special_r   <= 1'b0;
            cvt_spec_ires_r <= 32'd0;
            cvt_spec_flg_r  <= 5'd0;
            cvt_sign_r      <= 1'b0;
            cvt_unsigned_r  <= 1'b0;
            cvt_mag_r       <= 34'd0;
            cvt_g_r         <= 1'b0;
            cvt_r_r         <= 1'b0;
            cvt_s_r         <= 1'b0;
            pk_sign_r       <= 1'b0;
            pk_exp_r        <= 14'sd0;
            pk_sig_r        <= 26'd0;
            pk_stk_r        <= 1'b0;
            norm_lz_r       <= 8'd0;
            rnd_is_sub_r    <= 1'b0;
            rnd_tiny_r      <= 1'b0;
            rnd_sig_r       <= 55'd0;
            rnd_stk_r       <= 1'b0;
            ds_an_r         <= 1'b0;
            ds_asn_r        <= 1'b0;
            ds_ai_r         <= 1'b0;
            ds_az_r         <= 1'b0;
            ds_bn_r         <= 1'b0;
            ds_bsn_r        <= 1'b0;
            ds_bi_r         <= 1'b0;
            ds_bz_r         <= 1'b0;
            ds_sign_r       <= 1'b0;
            ds_exp_r        <= 15'sd0;
            ds_rem_r        <= 111'd0;
            ds_den_r        <= 111'd0;
            ds_quo_r        <= 55'd0;
            ds_cnt_r        <= 7'd0;
        end
        else begin
            done <= 1'b0;

            case (state)
                FP_IDLE: begin
                    if (start) begin
                        op_r       <= op;
                        dp_r       <= is_dp;
                        rm_r       <= rm;
                        in_rs1_f_r <= rs1_f;
                        in_rs2_f_r <= rs2_f;
                        in_rs3_f_r <= rs3_f;
                        in_rs1_i_r <= rs1_i;
                        state      <= FP_EXEC_IN;
                    end
                end

                FP_EXEC_IN: begin
                    if (fast_op) begin
                        f_result <= fast_fres;
                        i_result <= fast_ires;
                        fflags   <= fast_flg;
                        done     <= 1'b1;
                        state    <= FP_IDLE;
                    end
                    else if (cvt_op) begin
                        cvt_special_r   <= cvt_special;
                        cvt_spec_ires_r <= cvt_spec_ires;
                        cvt_spec_flg_r  <= cvt_spec_flg;
                        cvt_sign_r      <= cvt_sign;
                        cvt_unsigned_r  <= cvt_unsigned;
                        cvt_mag_r       <= cvt_mag;
                        cvt_g_r         <= cvt_g;
                        cvt_r_r         <= cvt_r;
                        cvt_s_r         <= cvt_s;
                        state           <= FP_CVT_RND;
                    end
                    else if (pk_op) begin
                        pk_sign_r <= pk_sign;
                        pk_exp_r  <= pk_exp;
                        pk_sig_r  <= pk_sig;
                        pk_stk_r  <= pk_stk;
                        state     <= FP_PACK_S;
                    end
                    else if (op_r == FPU_DIV || op_r == FPU_SQRT) begin
                        logic an, asn, ai, az, as, bn, bsn, bi, bz, bs;
                        logic signed [14:0] ae, be;
                        logic [52:0] am, bm;
                        unpack_any(in_rs1_f_r, dp_r, an, asn, ai, az, as, ae, am);
                        unpack_any(in_rs2_f_r, dp_r, bn, bsn, bi, bz, bs, be, bm);
                        a_s_r    <= as;
                        a_e_r    <= ae;
                        a_m_r    <= am;
                        b_s_r    <= bs;
                        b_e_r    <= be;
                        b_m_r    <= bm;
                        ds_an_r  <= an;
                        ds_asn_r <= asn;
                        ds_ai_r  <= ai;
                        ds_az_r  <= az;
                        ds_bn_r  <= bn;
                        ds_bsn_r <= bsn;
                        ds_bi_r  <= bi;
                        ds_bz_r  <= bz;
                        state    <= FP_DS_SETUP;
                    end
                    else begin
                        // Unpack raw registered operands directly (no op_r mux before clz53/shift).
                        logic r1n, r1sn, r1i, r1z, r1s;
                        logic r2n, r2sn, r2i, r2z, r2s;
                        logic r3n, r3sn, r3i, r3z, r3s;
                        logic signed [14:0] r1e, r2e, r3e;
                        logic [52:0] r1m, r2m, r3m;
                        logic an, asn, ai, az, as;
                        logic bn, bsn, bi, bz, bs;
                        logic cn, csn, ci, cz, cs;
                        logic signed [14:0] ae, be, ce;
                        logic [52:0] am, bm, cm;
                        logic p_sign, c_sign;
                        logic p_nan, p_inf, p_zero;
                        logic inv_op;

                        unpack_any(in_rs1_f_r, dp_r, r1n, r1sn, r1i, r1z, r1s, r1e, r1m);
                        unpack_any(in_rs2_f_r, dp_r, r2n, r2sn, r2i, r2z, r2s, r2e, r2m);
                        unpack_any(in_rs3_f_r, dp_r, r3n, r3sn, r3i, r3z, r3s, r3e, r3m);

                        an  = r1n;  asn = r1sn; ai  = r1i;  az  = r1z;  as  = r1s;  ae  = r1e;  am  = r1m;
                        case (op_r)
                            FPU_ADD, FPU_SUB: begin
                                bn  = 1'b0; bsn = 1'b0; bi  = 1'b0; bz  = 1'b0; bs  = 1'b0;
                                be  = dp_r ? 15'sd1023 : 15'sd127;
                                bm  = {1'b1, 52'd0};
                                cn  = r2n;  csn = r2sn; ci  = r2i;  cz  = r2z;
                                cs  = (op_r == FPU_SUB) ? ~r2s : r2s;
                                ce  = r2e;  cm  = r2m;
                            end

                            FPU_MUL: begin
                                bn  = r2n;  bsn = r2sn; bi  = r2i;  bz  = r2z;  bs  = r2s;  be  = r2e;  bm  = r2m;
                                cn  = 1'b0; csn = 1'b0; ci  = 1'b0; cz  = 1'b1; cs  = r1s ^ r2s;
                                ce  = 15'sd0; cm = 53'd0;
                            end

                            default: begin
                                bn  = r2n;  bsn = r2sn; bi  = r2i;  bz  = r2z;  bs  = r2s;  be  = r2e;  bm  = r2m;
                                cn  = r3n;  csn = r3sn; ci  = r3i;  cz  = r3z;  cs  = r3s;  ce  = r3e;  cm  = r3m;
                            end
                        endcase

                        p_sign = as ^ bs;
                        c_sign = cs;
                        if (op_r == FPU_FMSUB) begin
                            c_sign = ~cs;
                        end
                        else if (op_r == FPU_FNMADD) begin
                            p_sign = ~p_sign;
                            c_sign = ~cs;
                        end
                        else if (op_r == FPU_FNMSUB) begin
                            p_sign = ~p_sign;
                        end

                        inv_op = (ai && bz) || (az && bi);
                        p_nan  = an || bn || inv_op;
                        p_inf  = !p_nan && (ai || bi);
                        p_zero = !p_nan && !p_inf && (az || bz);

                        if (p_nan || cn || (p_inf && ci && (p_sign != c_sign))) begin
                            f_result <= dp_r ? QNAN_D : box_s(QNAN_S);
                            fflags   <= {(asn | bsn | csn | inv_op | (p_inf && ci && (p_sign != c_sign))), 4'd0};
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else if (p_inf || ci) begin
                            logic inf_s;
                            inf_s    = p_inf ? p_sign : c_sign;
                            f_result <= dp_r ? {inf_s, 11'h7FF, 52'd0} : box_s({inf_s, 8'hFF, 23'd0});
                            fflags   <= 5'd0;
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else begin
                            fma_p_sign_r    <= p_sign;
                            fma_c_sign_r    <= c_sign;
                            fma_p_is_zero_r <= p_zero;
                            fma_c_is_zero_r <= cz;
                            a_e_r           <= ae;
                            b_e_r           <= be;
                            c_e_r           <= ce;
                            a_m_r           <= am;
                            b_m_r           <= bm;
                            c_m_r           <= cm;
                            // Assign ADD/SUB registers straight from unpacked r1/r2 (off the op_r mux).
                            p_full_r   <= {1'b0, r1m, 52'd0};
                            p_exp_r    <= r1e;
                            c_exp_s1_r <= r2e;
                            c_man_s1_r <= r2m;
                            if (op_r == FPU_ADD || op_r == FPU_SUB) begin
                                state <= FP_FMA_S2;
                            end
                            else begin
                                state <= FP_FMA_S1;
                            end
                        end
                    end
                end

                // Stage 1: Split 53x53 multiply into 4 independent DSP-sized partial products.
                FP_FMA_S1: begin
                    logic [26:0] a_lo, b_lo;
                    logic [25:0] a_hi, b_hi;
                    a_lo   = a_m_r[26:0];
                    a_hi   = a_m_r[52:27];
                    b_lo   = b_m_r[26:0];
                    b_hi   = b_m_r[52:27];
                    p_ll_r <= a_lo * b_lo;
                    p_lh_r <= a_lo * b_hi;
                    p_hl_r <= a_hi * b_lo;
                    p_hh_r <= a_hi * b_hi;
                    state  <= FP_FMA_S1B;
                end

                // Stage 1B: Sum partial products (FMUL skips align/add stage directly to S3).
                FP_FMA_S1B: begin
                    logic signed [14:0] bias;
                    logic [105:0]       prod;
                    bias = dp_r ? 15'sd1023 : 15'sd127;
                    prod = 106'(p_ll_r) + (106'(p_lh_r) << 27) + (106'(p_hl_r) << 27) + (106'(p_hh_r) << 54);
                    if (op_r == FPU_MUL) begin
                        sum_sign_r       <= fma_p_sign_r;
                        sum_mag_r        <= fma_p_is_zero_r ? 164'd0 : {3'd0, prod, 55'd0};
                        sum_stk_r        <= 1'b0;
                        sum_exp_r        <= a_e_r + b_e_r - bias;
                        sum_exact_zero_r <= fma_p_is_zero_r;
                        state            <= FP_FMA_S3;
                    end
                    else begin
                        p_full_r   <= prod;
                        p_exp_r    <= a_e_r + b_e_r - bias;
                        c_exp_s1_r <= c_e_r;
                        c_man_s1_r <= c_m_r;
                        state      <= FP_FMA_S2;
                    end
                end

                // Stage 2: Barrel-shift alignment & sticky bit computation
                FP_FMA_S2: begin
                    aln_p_r     <= s2_p_aligned;
                    aln_c_r     <= s2_c_aligned;
                    aln_p_stk_r <= s2_p_stk;
                    aln_c_stk_r <= s2_c_stk;
                    aln_exp_r   <= s2_exp;
                    state       <= FP_FMA_ADD;
                end

                // Stage ADD: 164-bit compare & add/sub
                FP_FMA_ADD: begin
                    sum_sign_r       <= add_sum_sign;
                    sum_mag_r        <= add_sum_mag;
                    sum_stk_r        <= add_sum_stk;
                    sum_exp_r        <= aln_exp_r;
                    sum_exact_zero_r <= add_exact_zero;
                    state            <= FP_FMA_S3;
                end

                // Stage 3: leading-zero count (registered to split clz164 from 164-bit shift)
                FP_FMA_S3: begin
                    if (sum_exact_zero_r || sum_mag_r == 164'd0) begin
                        f_result <= dp_r ? {sum_sign_r, 63'd0} : box_s({sum_sign_r, 31'd0});
                        fflags   <= 5'd0;
                        done     <= 1'b1;
                        state    <= FP_IDLE;
                    end
                    else begin
                        norm_lz_r <= clz164(sum_mag_r);
                        state     <= FP_FMA_S3B;
                    end
                end

                // Stage 3B: normalize shift & sticky
                FP_FMA_S3B: begin
                    norm_sign_r <= sum_sign_r;
                    norm_exp_r  <= s3_exp;
                    norm_sig_r  <= s3_sig;
                    norm_stk_r  <= s3_stk;
                    state       <= FP_FMA_SUB;
                end

                // Subnormal right-shift & sticky stage (splits sticky_drop from round add/pack)
                FP_FMA_SUB: begin
                    if (dp_r) begin
                        logic        is_sub_d;
                        logic        inc_nrm_d;
                        logic [53:0] norm_rnd_d;
                        logic        tiny_d;
                        int unsigned sh_d;
                        logic [54:0] shifted_d;
                        logic        lost_d;
                        is_sub_d = (norm_exp_r <= 15'sd0);
                        if (is_sub_d) begin
                            inc_nrm_d  = round_inc(norm_sign_r, norm_sig_r[2], norm_sig_r[1], norm_sig_r[0], norm_stk_r, rm_r);
                            norm_rnd_d = {1'b0, norm_sig_r[54:2]} + {53'd0, inc_nrm_d};
                            tiny_d     = (norm_exp_r < 15'sd0) || ((norm_exp_r == 15'sd0) && !norm_rnd_d[53]);
                            sh_d       = int'(15'sd1 - norm_exp_r);
                            if (sh_d >= 56) begin
                                shifted_d = 55'd0;
                                lost_d    = (norm_sig_r != 55'd0) || norm_stk_r;
                            end
                            else begin
                                shifted_d = norm_sig_r >> sh_d;
                                lost_d    = norm_stk_r || sticky_drop55(norm_sig_r, sh_d);
                            end
                            rnd_is_sub_r <= 1'b1;
                            rnd_tiny_r   <= tiny_d;
                            rnd_sig_r    <= shifted_d;
                            rnd_stk_r    <= lost_d;
                        end
                        else begin
                            rnd_is_sub_r <= 1'b0;
                            rnd_tiny_r   <= 1'b0;
                            rnd_sig_r    <= norm_sig_r;
                            rnd_stk_r    <= norm_stk_r;
                        end
                    end
                    else begin
                        logic signed [13:0] exp_s;
                        logic        is_sub_s;
                        logic        inc_nrm_s;
                        logic [24:0] norm_rnd_s;
                        logic        tiny_s;
                        int unsigned sh_s;
                        logic [25:0] shifted_s;
                        logic        lost_s;
                        exp_s    = 14'(norm_exp_r);
                        is_sub_s = (exp_s <= 14'sd0);
                        if (is_sub_s) begin
                            inc_nrm_s  = round_inc(norm_sign_r, norm_sig_r[2], norm_sig_r[1], norm_sig_r[0], norm_stk_r, rm_r);
                            norm_rnd_s = {1'b0, norm_sig_r[25:2]} + {24'd0, inc_nrm_s};
                            tiny_s     = (exp_s < 14'sd0) || ((exp_s == 14'sd0) && !norm_rnd_s[24]);
                            sh_s       = int'(14'sd1 - exp_s);
                            if (sh_s >= 27) begin
                                shifted_s = 26'd0;
                                lost_s    = (norm_sig_r[25:0] != 26'd0) || norm_stk_r;
                            end
                            else begin
                                shifted_s = norm_sig_r[25:0] >> sh_s;
                                lost_s    = norm_stk_r || sticky_drop26(norm_sig_r[25:0], sh_s);
                            end
                            rnd_is_sub_r <= 1'b1;
                            rnd_tiny_r   <= tiny_s;
                            rnd_sig_r    <= {29'd0, shifted_s};
                            rnd_stk_r    <= lost_s;
                        end
                        else begin
                            rnd_is_sub_r <= 1'b0;
                            rnd_tiny_r   <= 1'b0;
                            rnd_sig_r    <= {29'd0, norm_sig_r[25:0]};
                            rnd_stk_r    <= norm_stk_r;
                        end
                    end
                    state <= FP_FMA_RND;
                end

                // Stage 4: Round increment, add & overflow pack
                FP_FMA_RND: begin
                    logic        inexact_r;
                    logic        inc_r;
                    logic        of_r;
                    logic        uf_r;
                    inexact_r = rnd_sig_r[1] | rnd_sig_r[0] | rnd_stk_r;
                    inc_r     = round_inc(norm_sign_r, rnd_sig_r[2], rnd_sig_r[1], rnd_sig_r[0], rnd_stk_r, rm_r);
                    of_r      = 1'b0;
                    uf_r      = 1'b0;
                    if (dp_r) begin
                        logic [53:0]        rounded_d;
                        logic signed [14:0] exp_o_d;
                        logic [63:0]        res_d;
                        rounded_d = {1'b0, rnd_sig_r[54:2]} + {53'd0, inc_r};
                        if (rnd_is_sub_r) begin
                            if (rounded_d[52]) begin
                                res_d = {norm_sign_r, 11'd1, rounded_d[51:0]};
                            end
                            else begin
                                res_d = {norm_sign_r, 11'd0, rounded_d[51:0]};
                            end
                            uf_r  = rnd_tiny_r & inexact_r;
                            fflags <= {1'b0, 1'b0, 1'b0, uf_r, inexact_r};
                        end
                        else begin
                            exp_o_d = rounded_d[53] ? (norm_exp_r + 15'sd1) : norm_exp_r;
                            if (exp_o_d >= 15'sd2047) begin
                                of_r      = 1'b1;
                                inexact_r = 1'b1;
                                if (rm_r == RM_RNE || rm_r == RM_RMM ||
                                    (rm_r == RM_RDN && norm_sign_r) || (rm_r == RM_RUP && !norm_sign_r)) begin
                                    res_d = {norm_sign_r, 11'h7FF, 52'd0};
                                end
                                else begin
                                    res_d = {norm_sign_r, 11'h7FE, 52'hFFFFFFFFFFFFF};
                                end
                            end
                            else begin
                                res_d = {norm_sign_r, exp_o_d[10:0], rounded_d[51:0]};
                            end
                            fflags <= {1'b0, 1'b0, of_r, 1'b0, inexact_r};
                        end
                        f_result <= res_d;
                    end
                    else begin
                        logic [24:0]        rounded_s;
                        logic signed [13:0] exp_o_s;
                        logic [31:0]        res_s;
                        rounded_s = {1'b0, rnd_sig_r[25:2]} + {24'd0, inc_r};
                        if (rnd_is_sub_r) begin
                            if (rounded_s[23]) begin
                                res_s = {norm_sign_r, 8'd1, rounded_s[22:0]};
                            end
                            else begin
                                res_s = {norm_sign_r, 8'd0, rounded_s[22:0]};
                            end
                            uf_r  = rnd_tiny_r & inexact_r;
                            fflags <= {1'b0, 1'b0, 1'b0, uf_r, inexact_r};
                        end
                        else begin
                            exp_o_s = rounded_s[24] ? (14'(norm_exp_r) + 14'sd1) : 14'(norm_exp_r);
                            if (exp_o_s >= 14'sd255) begin
                                of_r      = 1'b1;
                                inexact_r = 1'b1;
                                if (rm_r == RM_RNE || rm_r == RM_RMM ||
                                    (rm_r == RM_RDN && norm_sign_r) || (rm_r == RM_RUP && !norm_sign_r)) begin
                                    res_s = {norm_sign_r, 8'hFF, 23'd0};
                                end
                                else begin
                                    res_s = {norm_sign_r, 8'hFE, 23'h7FFFFF};
                                end
                            end
                            else begin
                                res_s = {norm_sign_r, exp_o_s[7:0], rounded_s[22:0]};
                            end
                            fflags <= {1'b0, 1'b0, of_r, 1'b0, inexact_r};
                        end
                        f_result <= box_s(res_s);
                    end
                    done  <= 1'b1;
                    state <= FP_IDLE;
                end

                // CVT_WF / CVT_WUF stage 2: round, saturate, negate
                FP_CVT_RND: begin
                    logic        inc_c;
                    logic [32:0] mag_rnd_c;
                    logic        nv_c;
                    logic        nx_c;
                    logic [31:0] res_c;
                    if (cvt_special_r) begin
                        res_c = cvt_spec_ires_r;
                        nv_c  = cvt_spec_flg_r[4];
                        nx_c  = cvt_spec_flg_r[0];
                    end
                    else begin
                        inc_c     = round_inc(cvt_sign_r, cvt_mag_r[0], cvt_g_r, cvt_r_r, cvt_s_r, rm_r);
                        mag_rnd_c = cvt_mag_r[32:0] + {32'd0, inc_c};
                        nv_c      = 1'b0;
                        nx_c      = cvt_g_r | cvt_r_r | cvt_s_r;
                        if (cvt_unsigned_r) begin
                            if (cvt_sign_r && mag_rnd_c != 33'd0) begin
                                nv_c  = 1'b1;
                                nx_c  = 1'b0;
                                res_c = 32'd0;
                            end
                            else if (mag_rnd_c > 33'h0FFFFFFFF) begin
                                nv_c  = 1'b1;
                                nx_c  = 1'b0;
                                res_c = 32'hFFFFFFFF;
                            end
                            else begin
                                res_c = mag_rnd_c[31:0];
                            end
                        end
                        else begin
                            if (!cvt_sign_r && mag_rnd_c > 33'h07FFFFFFF) begin
                                nv_c  = 1'b1;
                                nx_c  = 1'b0;
                                res_c = 32'h7FFFFFFF;
                            end
                            else if (cvt_sign_r && mag_rnd_c > 33'h080000000) begin
                                nv_c  = 1'b1;
                                nx_c  = 1'b0;
                                res_c = 32'h80000000;
                            end
                            else begin
                                res_c = cvt_sign_r ? (~mag_rnd_c[31:0] + 32'd1) : mag_rnd_c[31:0];
                            end
                        end
                    end
                    i_result <= res_c;
                    fflags   <= {nv_c, 3'b000, nx_c};
                    done     <= 1'b1;
                    state    <= FP_IDLE;
                end

                // Single-precision round & pack stage for CVT_SD and SP CVT_FW/FWU
                FP_PACK_S: begin
                    logic [68:0] pk_s;
                    pk_s     = round_pack_s(pk_sign_r, pk_exp_r, pk_sig_r, pk_stk_r, rm_r);
                    f_result <= pk_s[68:5];
                    fflags   <= pk_s[4:0];
                    done     <= 1'b1;
                    state    <= FP_IDLE;
                end

                // DIV / SQRT setup stage (operands already unpacked into a_*_r / b_*_r)
                FP_DS_SETUP: begin
                    if (op_r == FPU_DIV) begin
                        if (ds_an_r || ds_bn_r) begin
                            f_result <= dp_r ? QNAN_D : box_s(QNAN_S);
                            fflags   <= {(ds_asn_r | ds_bsn_r), 4'd0};
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else if ((ds_az_r && ds_bz_r) || (ds_ai_r && ds_bi_r)) begin
                            f_result <= dp_r ? QNAN_D : box_s(QNAN_S);
                            fflags   <= 5'b10000;
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else if (ds_bz_r) begin
                            f_result <= dp_r ? {(a_s_r ^ b_s_r), 11'h7FF, 52'd0}
                                             : box_s({(a_s_r ^ b_s_r), 8'hFF, 23'd0});
                            fflags   <= 5'b01000;
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else if (ds_ai_r || ds_az_r || ds_bi_r) begin
                            f_result <= dp_r ? {(a_s_r ^ b_s_r), (ds_ai_r ? 11'h7FF : 11'd0), 52'd0}
                                             : box_s({(a_s_r ^ b_s_r), (ds_ai_r ? 8'hFF : 8'd0), 23'd0});
                            fflags   <= 5'd0;
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else begin
                            logic signed [14:0] bias;
                            logic               q0;
                            bias      = dp_r ? 15'sd1023 : 15'sd127;
                            ds_sign_r <= a_s_r ^ b_s_r;
                            q0        = (a_m_r >= b_m_r);
                            ds_exp_r  <= a_e_r - b_e_r + bias - (q0 ? 15'sd0 : 15'sd1);
                            if (q0) begin
                                ds_rem_r <= {56'd0, ({1'b0, a_m_r} - {1'b0, b_m_r}), 1'b0};
                            end
                            else begin
                                ds_rem_r <= {56'd0, ({a_m_r, 1'b0} - {1'b0, b_m_r}), 1'b0};
                            end
                            ds_den_r <= {58'd0, b_m_r};
                            ds_quo_r <= 55'd1;
                            ds_cnt_r <= dp_r ? 7'd54 : 7'd25;
                            state    <= FP_DIV_RUN;
                        end
                    end
                    else begin
                        if (ds_an_r) begin
                            f_result <= dp_r ? QNAN_D : box_s(QNAN_S);
                            fflags   <= {ds_asn_r, 4'd0};
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else if (ds_az_r) begin
                            f_result <= dp_r ? {a_s_r, 63'd0} : box_s({a_s_r, 31'd0});
                            fflags   <= 5'd0;
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else if (a_s_r) begin
                            f_result <= dp_r ? QNAN_D : box_s(QNAN_S);
                            fflags   <= 5'b10000;
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else if (ds_ai_r) begin
                            f_result <= dp_r ? {1'b0, 11'h7FF, 52'd0} : box_s({1'b0, 8'hFF, 23'd0});
                            fflags   <= 5'd0;
                            done     <= 1'b1;
                            state    <= FP_IDLE;
                        end
                        else begin
                            logic signed [14:0] bias;
                            logic signed [14:0] e_unb;
                            logic [54:0]        rad;
                            bias  = dp_r ? 15'sd1023 : 15'sd127;
                            e_unb = a_e_r - bias;
                            if (e_unb[0]) begin
                                rad      = {1'b0, a_m_r, 1'b0};
                                ds_exp_r <= ((e_unb - 15'sd1) >>> 1) + bias;
                            end
                            else begin
                                rad      = {2'b00, a_m_r};
                                ds_exp_r <= (e_unb >>> 1) + bias;
                            end
                            ds_sign_r <= 1'b0;
                            ds_rem_r  <= {108'd0, rad[54:52]} - 111'd1;
                            ds_den_r  <= {rad[51:0], 59'd0};
                            ds_quo_r  <= 55'd1;
                            ds_cnt_r  <= dp_r ? 7'd54 : 7'd25;
                            state     <= FP_SQRT_RUN;
                        end
                    end
                end

                // Restoring binary division (1 bit/cycle, exact sticky remainder)
                FP_DIV_RUN: begin
                    logic        qbit;
                    logic [110:0] next_rem;
                    qbit     = (ds_rem_r >= ds_den_r);
                    next_rem = qbit ? (ds_rem_r - ds_den_r) : ds_rem_r;
                    ds_quo_r <= {ds_quo_r[53:0], qbit};
                    if (ds_cnt_r == 7'd1) begin
                        // Reuse FP_FMA_RND for final rounding to break ds_rem_r -> round_pack -> f_result.
                        norm_sign_r <= ds_sign_r;
                        norm_exp_r  <= ds_exp_r;
                        norm_sig_r  <= {ds_quo_r[53:0], qbit};
                        norm_stk_r  <= (next_rem != 111'd0);
                        state       <= FP_FMA_SUB;
                    end
                    else begin
                        ds_rem_r <= next_rem << 1;
                        ds_cnt_r <= ds_cnt_r - 7'd1;
                    end
                end

                // Digit-by-digit non-negative restoring square root (1 bit/cycle, exact sticky remainder)
                FP_SQRT_RUN: begin
                    logic [110:0] rem_in;
                    logic [110:0] trial;
                    logic         qbit;
                    logic [110:0] next_rem;
                    rem_in   = (ds_rem_r << 2) | {109'd0, ds_den_r[110:109]};
                    trial    = {54'd0, ds_quo_r, 2'b01};
                    qbit     = (rem_in >= trial);
                    next_rem = qbit ? (rem_in - trial) : rem_in;
                    ds_quo_r <= {ds_quo_r[53:0], qbit};
                    ds_den_r <= ds_den_r << 2;
                    if (ds_cnt_r == 7'd1) begin
                        norm_sign_r <= 1'b0;
                        norm_exp_r  <= ds_exp_r;
                        norm_sig_r  <= {ds_quo_r[53:0], qbit};
                        norm_stk_r  <= (next_rem != 111'd0);
                        state       <= FP_FMA_SUB;
                    end
                    else begin
                        ds_rem_r <= next_rem;
                        ds_cnt_r <= ds_cnt_r - 7'd1;
                    end
                end

                default: state <= FP_IDLE;
            endcase
        end
    end

    assign busy = (state != FP_IDLE) || (start && !done);
endmodule
`endif
