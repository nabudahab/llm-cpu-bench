`ifndef APEX_FPU_FMA_SV
`define APEX_FPU_FMA_SV
`include "core_uarch_pkg.vh"

// 5-stage pipelined unified IEEE-754 Single (F) and Double (D) FMA unit.
// Executes FMADD, FMSUB, FNMSUB, FNMADD, FADD, FSUB and FMUL with 1 op/cycle
// throughput, exact single rounding, all five rounding modes, subnormals and
// tininess detected after rounding.
//
// Pipeline stages:
//   S0 -> S1: Unpack, NaN-unbox SP, subnormal normalization, special-case detection,
//             27x27 partial-product split (maps cleanly to DSP48E1 slices).
//   S1 -> S2: Recombine 106-bit product P, compute alignment shift for C, align C.
//   S2 -> S3: 163-bit magnitude add/sub with exact sticky bit and sign resolution.
//   S3 -> S4: Leading-zero count, normalization / subnormal right shift -> mant+G+R+S.
//   S4 -> S5: IEEE-754 rounding, post-round overflow/underflow, pack & NaN-box.
module apex_fpu_fma #(
    parameter int TAG_W = 8
) (
    input  logic                    clk,
    input  logic                    n_rst,
    input  logic                    flush,
    input  logic                    req_valid,
    input  core_uarch_pkg::fpu_op_t req_op,
    input  logic                    req_double,
    input  logic [2:0]              req_rm,     // resolved rounding mode 0..4
    input  logic [63:0]             req_a,
    input  logic [63:0]             req_b,
    input  logic [63:0]             req_c,
    input  logic [TAG_W-1:0]        req_tag,
    output logic                    resp_valid,
    output logic [63:0]             resp_data,
    output logic [4:0]              resp_fflags,
    output logic [TAG_W-1:0]        resp_tag
);
    import core_uarch_pkg::*;

    localparam logic [31:0] CANON_NAN_S = 32'h7fc0_0000;
    localparam logic [63:0] CANON_NAN_D = 64'h7ff8_0000_0000_0000;

    // -------------------------------------------------------------------------
    // Stage 0 (combinational): Unpack A, B, C into unified double-width format
    // -------------------------------------------------------------------------
    // Unpack helper: returns sign, unbiased exponent, normalized 53-bit significand
    // (bit 52 == 1 whenever nonzero), and special flags.
    typedef struct packed {
        logic               sign;
        logic signed [12:0] exp;
        logic [52:0]        sig;
        logic               is_zero;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
    } unpacked_t;

    function automatic logic [5:0] lzc52(input logic [51:0] v);
        logic [12:0] nz;
        logic [1:0]  sub [13];
        logic [3:0]  hi;
        for (int n = 0; n < 13; n++) begin
            logic [3:0] nib;
            nib    = v[51 - n*4 -: 4];
            nz[n]  = |nib;
            sub[n] = nib[3] ? 2'd0 : (nib[2] ? 2'd1 : (nib[1] ? 2'd2 : 2'd3));
        end
        hi = nz[0]  ? 4'd0  : (nz[1]  ? 4'd1  : (nz[2]  ? 4'd2  : (nz[3]  ? 4'd3  :
            (nz[4]  ? 4'd4  : (nz[5]  ? 4'd5  : (nz[6]  ? 4'd6  : (nz[7]  ? 4'd7  :
            (nz[8]  ? 4'd8  : (nz[9]  ? 4'd9  : (nz[10] ? 4'd10 : (nz[11] ? 4'd11 : 4'd12)))))))))));
        return {hi, sub[hi]};
    endfunction

    function automatic logic [5:0] lzc23(input logic [22:0] v);
        logic [23:0] p;
        logic [5:0]  nz;
        logic [1:0]  sub [6];
        logic [2:0]  hi;
        p = {v, 1'b0};
        for (int n = 0; n < 6; n++) begin
            logic [3:0] nib;
            nib    = p[23 - n*4 -: 4];
            nz[n]  = |nib;
            sub[n] = nib[3] ? 2'd0 : (nib[2] ? 2'd1 : (nib[1] ? 2'd2 : 2'd3));
        end
        hi = nz[0] ? 3'd0 : (nz[1] ? 3'd1 : (nz[2] ? 3'd2 : (nz[3] ? 3'd3 : (nz[4] ? 3'd4 : 3'd5))));
        return {1'b0, hi, sub[hi]};
    endfunction

    typedef struct packed {
        logic               sign;
        logic signed [12:0] exp;
        logic [52:0]        sig_raw;
        logic [5:0]         lz;
        logic               is_sub;
        logic               is_zero;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
    } pre_unpacked_t;

    function automatic pre_unpacked_t pre_unpack_fp(input logic [63:0] raw, input logic dbl);
        pre_unpacked_t u;
        logic [31:0] sp;
        logic [10:0] e_raw;
        logic [51:0] f_raw;

        u = '0;
        if (dbl) begin
            u.sign    = raw[63];
            e_raw     = raw[62:52];
            f_raw     = raw[51:0];
            u.is_nan  = (e_raw == 11'h7ff) && (f_raw != 52'd0);
            u.is_snan = u.is_nan && !f_raw[51];
            u.is_inf  = (e_raw == 11'h7ff) && (f_raw == 52'd0);
            u.is_zero = (e_raw == 11'd0) && (f_raw == 52'd0);
            if (e_raw != 11'd0) begin
                u.exp     = $signed({2'b0, e_raw}) - 13'sd1023;
                u.sig_raw = {1'b1, f_raw};
            end
            else if (f_raw != 52'd0) begin
                u.is_sub  = 1'b1;
                u.lz      = lzc52(f_raw);
                u.exp     = -13'sd1022 - $signed({7'b0, u.lz}) - 13'sd1;
                u.sig_raw = {f_raw, 1'b0};
            end
        end
        else begin
            sp        = unbox_sp(raw);
            u.sign    = sp[31];
            u.is_nan  = (sp[30:23] == 8'hff) && (sp[22:0] != 23'd0);
            u.is_snan = u.is_nan && !sp[22];
            u.is_inf  = (sp[30:23] == 8'hff) && (sp[22:0] == 23'd0);
            u.is_zero = (sp[30:23] == 8'd0) && (sp[22:0] == 23'd0);
            if (sp[30:23] != 8'd0) begin
                u.exp     = $signed({5'b0, sp[30:23]}) - 13'sd127;
                u.sig_raw = {1'b1, sp[22:0], 29'b0};
            end
            else if (sp[22:0] != 23'd0) begin
                u.is_sub  = 1'b1;
                u.lz      = lzc23(sp[22:0]);
                u.exp     = -13'sd126 - $signed({7'b0, u.lz}) - 13'sd1;
                u.sig_raw = {sp[22:0], 30'b0};
            end
        end
        return u;
    endfunction

    function automatic unpacked_t finish_unpack_fp(input pre_unpacked_t p);
        unpacked_t u;
        u.sign    = p.sign;
        u.exp     = p.exp;
        u.sig     = p.is_sub ? (p.sig_raw << p.lz) : p.sig_raw;
        u.is_zero = p.is_zero;
        u.is_inf  = p.is_inf;
        u.is_nan  = p.is_nan;
        u.is_snan = p.is_snan;
        return u;
    endfunction

    // Stage IN: Register raw inputs; Stage 0a: LZC & classification; Stage 0: barrel shift & specials.
    logic             in_valid;
    fpu_op_t          in_op;
    logic             in_double;
    logic [2:0]       in_rm;
    logic [63:0]      in_a;
    logic [63:0]      in_b;
    logic [63:0]      in_c;
    logic [TAG_W-1:0] in_tag;

    logic             s0a_valid;
    fpu_op_t          s0a_op;
    logic             s0a_double;
    logic [2:0]       s0a_rm;
    logic [TAG_W-1:0] s0a_tag;
    pre_unpacked_t    s0a_pa;
    pre_unpacked_t    s0a_pb;
    pre_unpacked_t    s0a_pc;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            in_valid   <= 1'b0;
            in_op      <= FPU_FADD;
            in_double  <= 1'b0;
            in_rm      <= 3'd0;
            in_a       <= 64'd0;
            in_b       <= 64'd0;
            in_c       <= 64'd0;
            in_tag     <= '0;
            s0a_valid  <= 1'b0;
            s0a_op     <= FPU_FADD;
            s0a_double <= 1'b0;
            s0a_rm     <= 3'd0;
            s0a_tag    <= '0;
            s0a_pa     <= '0;
            s0a_pb     <= '0;
            s0a_pc     <= '0;
        end
        else if (flush) begin
            in_valid  <= 1'b0;
            s0a_valid <= 1'b0;
        end
        else begin
            in_valid   <= req_valid;
            in_op      <= req_op;
            in_double  <= req_double;
            in_rm      <= req_rm;
            in_a       <= req_a;
            in_b       <= req_b;
            in_c       <= req_c;
            in_tag     <= req_tag;

            s0a_valid  <= in_valid;
            s0a_op     <= in_op;
            s0a_double <= in_double;
            s0a_rm     <= in_rm;
            s0a_tag    <= in_tag;
            s0a_pa     <= pre_unpack_fp(in_a, in_double);
            s0a_pb     <= pre_unpack_fp(in_b, in_double);
            s0a_pc     <= pre_unpack_fp(in_c, in_double);
        end
    end

    unpacked_t ua_in;
    unpacked_t ub_in;
    unpacked_t uc_in;
    unpacked_t ua;
    unpacked_t ub;
    unpacked_t uc;
    logic      prod_sign_0;
    logic      c_sign_0;
    logic      spec_valid_0;
    logic [63:0] spec_val_0;
    logic [4:0]  spec_flags_0;

    logic      mul_invalid_0;
    logic      any_snan_0;
    logic      any_nan_0;
    logic      prod_inf_0;
    logic      prod_zero_0;
    logic      z_sign_0;

    always_comb begin
        ua_in = finish_unpack_fp(s0a_pa);
        ub_in = finish_unpack_fp(s0a_pb);
        uc_in = finish_unpack_fp(s0a_pc);

        ua = ua_in;
        ub = ub_in;
        uc = uc_in;

        // Map FADD, FSUB and FMUL onto unified A*B + C.
        if (s0a_op == FPU_FADD || s0a_op == FPU_FSUB) begin
            ub      = '0;
            ub.sign = 1'b0;
            ub.exp  = 13'sd0;
            ub.sig  = {1'b1, 52'd0};
            uc      = ub_in;
        end
        else if (s0a_op == FPU_FMUL) begin
            uc         = '0;
            uc.sign    = ua_in.sign ^ ub_in.sign;
            uc.is_zero = 1'b1;
        end

        prod_sign_0 = ua.sign ^ ub.sign;
        c_sign_0    = uc.sign;

        case (s0a_op)
            FPU_FMSUB, FPU_FSUB: begin
                c_sign_0 = ~c_sign_0;
            end
            FPU_FNMSUB: begin
                prod_sign_0 = ~prod_sign_0;
            end
            FPU_FNMADD: begin
                prod_sign_0 = ~prod_sign_0;
                c_sign_0    = ~c_sign_0;
            end
            default: begin
            end
        endcase

        spec_valid_0  = 1'b0;
        spec_val_0    = 64'd0;
        spec_flags_0  = 5'b00000;
        mul_invalid_0 = (ua.is_zero && ub.is_inf) || (ua.is_inf && ub.is_zero);
        any_snan_0    = ua.is_snan || ub.is_snan || uc.is_snan;
        any_nan_0     = ua.is_nan  || ub.is_nan  || uc.is_nan;
        prod_inf_0    = (ua.is_inf || ub.is_inf) && !mul_invalid_0;
        prod_zero_0   = (ua.is_zero || ub.is_zero) && !mul_invalid_0;
        z_sign_0      = (prod_sign_0 == c_sign_0) ? prod_sign_0 : (s0a_rm == 3'd2);

        if (any_nan_0 || mul_invalid_0) begin
            spec_valid_0    = 1'b1;
            spec_val_0      = s0a_double ? CANON_NAN_D : box_sp(CANON_NAN_S);
            spec_flags_0[4] = any_snan_0 || mul_invalid_0;
        end
        else if (prod_inf_0 && uc.is_inf) begin
            spec_valid_0 = 1'b1;
            if (prod_sign_0 != c_sign_0) begin
                spec_val_0      = s0a_double ? CANON_NAN_D : box_sp(CANON_NAN_S);
                spec_flags_0[4] = 1'b1;
            end
            else begin
                spec_val_0 = s0a_double ? {prod_sign_0, 11'h7ff, 52'd0}
                                        : box_sp({prod_sign_0, 8'hff, 23'd0});
            end
        end
        else if (prod_inf_0) begin
            spec_valid_0 = 1'b1;
            spec_val_0   = s0a_double ? {prod_sign_0, 11'h7ff, 52'd0}
                                      : box_sp({prod_sign_0, 8'hff, 23'd0});
        end
        else if (uc.is_inf) begin
            spec_valid_0 = 1'b1;
            spec_val_0   = s0a_double ? {c_sign_0, 11'h7ff, 52'd0}
                                      : box_sp({c_sign_0, 8'hff, 23'd0});
        end
        else if (prod_zero_0 && uc.is_zero) begin
            spec_valid_0 = 1'b1;
            spec_val_0   = s0a_double ? {z_sign_0, 63'd0} : box_sp({z_sign_0, 31'd0});
        end
    end

    // -------------------------------------------------------------------------
    // Stage 0 -> Stage 0b: Register unpacked operands before 27x27 DSP multiply
    // (cuts unpack_fp + DSP48E1 cascade critical path in half).
    // -------------------------------------------------------------------------
    logic               s0_valid;
    logic               s0_double;
    logic [2:0]         s0_rm;
    logic [TAG_W-1:0]   s0_tag;
    logic               s0_spec_valid;
    logic [63:0]        s0_spec_val;
    logic [4:0]         s0_spec_flags;
    logic               s0_prod_sign;
    logic               s0_prod_zero;
    logic signed [12:0] s0_prod_exp;
    logic               s0_c_sign;
    logic               s0_c_zero;
    logic signed [12:0] s0_c_exp;
    logic [52:0]        s0_c_sig;
    logic [52:0]        s0_ua_sig;
    logic [52:0]        s0_ub_sig;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0_valid      <= 1'b0;
            s0_double     <= 1'b0;
            s0_rm         <= 3'd0;
            s0_tag        <= '0;
            s0_spec_valid <= 1'b0;
            s0_spec_val   <= 64'd0;
            s0_spec_flags <= 5'd0;
            s0_prod_sign  <= 1'b0;
            s0_prod_zero  <= 1'b0;
            s0_prod_exp   <= 13'sd0;
            s0_c_sign     <= 1'b0;
            s0_c_zero     <= 1'b0;
            s0_c_exp      <= 13'sd0;
            s0_c_sig      <= 53'd0;
            s0_ua_sig     <= 53'd0;
            s0_ub_sig     <= 53'd0;
        end
        else if (flush) begin
            s0_valid <= 1'b0;
        end
        else begin
            s0_valid      <= s0a_valid;
            s0_double     <= s0a_double;
            s0_rm         <= s0a_rm;
            s0_tag        <= s0a_tag;
            s0_spec_valid <= spec_valid_0;
            s0_spec_val   <= spec_val_0;
            s0_spec_flags <= spec_flags_0;
            s0_prod_sign  <= prod_sign_0;
            s0_prod_zero  <= ua.is_zero || ub.is_zero;
            s0_prod_exp   <= ua.exp + ub.exp;
            s0_c_sign     <= c_sign_0;
            s0_c_zero     <= uc.is_zero;
            s0_c_exp      <= uc.exp;
            s0_c_sig      <= uc.sig;
            s0_ua_sig     <= ua.sig;
            s0_ub_sig     <= ub.sig;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 1 Registers: 27x27 tiled partial products for DSP48E1 inference
    // 53-bit significand = {hi[25:0] (26 bits), lo[26:0] (27 bits)}
    // -------------------------------------------------------------------------
    logic               s1_valid;
    logic               s1_double;
    logic [2:0]         s1_rm;
    logic [TAG_W-1:0]   s1_tag;
    logic               s1_spec_valid;
    logic [63:0]        s1_spec_val;
    logic [4:0]         s1_spec_flags;
    logic               s1_prod_sign;
    logic               s1_prod_zero;
    logic signed [12:0] s1_prod_exp;
    logic               s1_c_sign;
    logic               s1_c_zero;
    logic signed [12:0] s1_c_exp;
    logic [52:0]        s1_c_sig;
    logic [53:0]        s1_pp_ll;
    logic [52:0]        s1_pp_lh;
    logic [52:0]        s1_pp_hl;
    logic [51:0]        s1_pp_hh;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid      <= 1'b0;
            s1_double     <= 1'b0;
            s1_rm         <= 3'd0;
            s1_tag        <= '0;
            s1_spec_valid <= 1'b0;
            s1_spec_val   <= 64'd0;
            s1_spec_flags <= 5'd0;
            s1_prod_sign  <= 1'b0;
            s1_prod_zero  <= 1'b0;
            s1_prod_exp   <= 13'sd0;
            s1_c_sign     <= 1'b0;
            s1_c_zero     <= 1'b0;
            s1_c_exp      <= 13'sd0;
            s1_c_sig      <= 53'd0;
        end
        else if (flush) begin
            s1_valid <= 1'b0;
        end
        else begin
            s1_valid      <= s0_valid;
            s1_double     <= s0_double;
            s1_rm         <= s0_rm;
            s1_tag        <= s0_tag;
            s1_spec_valid <= s0_spec_valid;
            s1_spec_val   <= s0_spec_val;
            s1_spec_flags <= s0_spec_flags;
            s1_prod_sign  <= s0_prod_sign;
            s1_prod_zero  <= s0_prod_zero;
            s1_prod_exp   <= s0_prod_exp;
            s1_c_sign     <= s0_c_sign;
            s1_c_zero     <= s0_c_zero;
            s1_c_exp      <= s0_c_exp;
            s1_c_sig      <= s0_c_sig;
        end
    end

    // No async reset on partial-product registers so Vivado absorbs PREG into DSP48E1.
    always_ff @(posedge clk) begin
        s1_pp_ll <= s0_ua_sig[26:0]  * s0_ub_sig[26:0];
        s1_pp_lh <= s0_ua_sig[26:0]  * s0_ub_sig[52:27];
        s1_pp_hl <= s0_ua_sig[52:27] * s0_ub_sig[26:0];
        s1_pp_hh <= s0_ua_sig[52:27] * s0_ub_sig[52:27];
    end

    // -------------------------------------------------------------------------
    // Stage 1 -> Stage 2: Recombine 106-bit product & align P and C
    //
    // Unified alignment grid of 163 bits [162:0] + 1 sticky bit:
    //   Let anchor exponent E_base be the MSB weight of the larger term.
    //   We place the larger term at bit [161] (leaving bit [162] for carry-out).
    //   In 106-bit product P: P = sig_a * sig_b in [2^104, 2^106), so bit 105 has
    //   weight 2^(prod_exp + 1) and bit 104 has weight 2^(prod_exp).
    //   Normalize P by 0 or 1 bit so p_sig[105] == 1 with exponent p_exp:
    //     if P[105]: p_exp = s1_prod_exp + 1, p_sig = P
    //     else:      p_exp = s1_prod_exp,     p_sig = P << 1
    //   And C has c_sig = {s1_c_sig, 53'd0} (106 bits, bit 105 == 1) with exponent s1_c_exp.
    //   Now BOTH p_sig and c_sig are normalized 106-bit numbers with bit 105 == 1!
    //   Grid width: 162 bits [161:0] holds top 162 bits (106 bits + 56 guard bits),
    //   plus a sticky bit for everything shifted past bit 0.
    //   Wait: max useful shift for exact single-rounding FMA with 53-bit significand:
    //     If C > P, C is at [161:109] (53 bits); P can start as far right as bit 0
    //     (shift up to 108+ bits — we have 162 - 53 = 109 bits below C's LSB, which
    //     covers 106-bit P plus guard/round/sticky!).
    //     Let's use 164 bits [163:0] (top 163 bits + carry bit 163, larger at [162:57])
    //     Wait: if larger is at [162:57] (106 bits), there are 57 bits [56:0] below bit 57.
    //     Wait: if C is larger, C's 53 bits are at [162:110], so there are 110 bits [109:0]
    //     below C's LSB! Even if P is shifted by 55 bits, all 106 bits of P sit in [107:2]!
    //     And if P is larger, P's 106 bits are at [162:57], and C's 53 bits shifted by up to
    //     109 bits fit in [53:1] — wait: if P - C cancels up to 1 bit, we only need 54 bits
    //     below P's bit 109 (since P's final rounded result only has 53 bits, bits below
    //     bit 162-55=107 are already sticky unless P and C have exp diff <= 1!).
    //     With 163-bit mantissa [162:0] (larger placed at [161:56]), we have:
    //       - bit 162: overflow carry bit
    //       - [161:56]: 106 bits of the larger operand (bit 161 = weight 2^base_exp)
    //       - [55:0]: 56 extra low bits + sticky bit!
    //     That gives 162 bits total precision before sticky, which is MORE than the
    //     3*53 + 2 = 161 bits proven sufficient for exact IEEE-754 double FMA!
    // -------------------------------------------------------------------------
    // Stage 1 -> Stage 1a: Recombine 106-bit product P from DSP partial products.
    logic               s1a_valid;
    logic               s1a_double;
    logic [2:0]         s1a_rm;
    logic [TAG_W-1:0]   s1a_tag;
    logic               s1a_spec_valid;
    logic [63:0]        s1a_spec_val;
    logic [4:0]         s1a_spec_flags;
    logic               s1a_prod_sign;
    logic               s1a_prod_zero;
    logic signed [12:0] s1a_prod_exp;
    logic               s1a_c_sign;
    logic               s1a_c_zero;
    logic signed [12:0] s1a_c_exp;
    logic [52:0]        s1a_c_sig;
    logic [105:0]       s1a_p_raw;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1a_valid      <= 1'b0;
            s1a_double     <= 1'b0;
            s1a_rm         <= 3'd0;
            s1a_tag        <= '0;
            s1a_spec_valid <= 1'b0;
            s1a_spec_val   <= 64'd0;
            s1a_spec_flags <= 5'd0;
            s1a_prod_sign  <= 1'b0;
            s1a_prod_zero  <= 1'b0;
            s1a_prod_exp   <= 13'sd0;
            s1a_c_sign     <= 1'b0;
            s1a_c_zero     <= 1'b0;
            s1a_c_exp      <= 13'sd0;
            s1a_c_sig      <= 53'd0;
            s1a_p_raw      <= 106'd0;
        end
        else if (flush) begin
            s1a_valid <= 1'b0;
        end
        else begin
            s1a_valid      <= s1_valid;
            s1a_double     <= s1_double;
            s1a_rm         <= s1_rm;
            s1a_tag        <= s1_tag;
            s1a_spec_valid <= s1_spec_valid;
            s1a_spec_val   <= s1_spec_val;
            s1a_spec_flags <= s1_spec_flags;
            s1a_prod_sign  <= s1_prod_sign;
            s1a_prod_zero  <= s1_prod_zero;
            s1a_prod_exp   <= s1_prod_exp;
            s1a_c_sign     <= s1_c_sign;
            s1a_c_zero     <= s1_c_zero;
            s1a_c_exp      <= s1_c_exp;
            s1a_c_sig      <= s1_c_sig;
            s1a_p_raw      <= {s1_pp_hh, 54'd0} + ({53'd0, s1_pp_lh} << 27) +
                              ({53'd0, s1_pp_hl} << 27) + {52'd0, s1_pp_ll};
        end
    end

    // Stage 1a -> Stage 1b: Normalize P & compare exponents/magnitudes.
    // Stage 1b -> Stage 2: 162-bit sticky right-shift alignment.
    logic [105:0] p_norm;
    logic signed [12:0] p_exp;
    logic [105:0] c_norm;
    logic signed [12:0] c_exp;

    logic               p_is_larger;
    logic signed [12:0] base_exp_1;
    logic [12:0]        exp_diff_mag;
    logic [161:0]       big_op_1;
    logic [161:0]       small_src_1;
    logic               big_sign_1;
    logic               eff_sub_1;

    // Shared sticky right-shift helpers (1 barrel shifter instead of >> and <<).
    function automatic logic [162:0] rsh_sticky_162(input logic [161:0] v, input logic [7:0] sh);
        logic [161:0] x;
        logic         st;
        x  = v;
        st = 1'b0;
        if (sh[7]) begin st = st | (|x[127:0]); x = {128'd0, x[161:128]}; end
        if (sh[6]) begin st = st | (|x[63:0]);  x = {64'd0,  x[161:64]};  end
        if (sh[5]) begin st = st | (|x[31:0]);  x = {32'd0,  x[161:32]};  end
        if (sh[4]) begin st = st | (|x[15:0]);  x = {16'd0,  x[161:16]};  end
        if (sh[3]) begin st = st | (|x[7:0]);   x = {8'd0,   x[161:8]};   end
        if (sh[2]) begin st = st | (|x[3:0]);   x = {4'd0,   x[161:4]};   end
        if (sh[1]) begin st = st | (|x[1:0]);   x = {2'd0,   x[161:2]};   end
        if (sh[0]) begin st = st | x[0];        x = {1'b0,   x[161:1]};   end
        return {st, x};
    endfunction

    function automatic logic [55:0] rsh_sticky_55(input logic [54:0] v, input logic [5:0] sh);
        logic [54:0] x;
        logic        st;
        x  = v;
        st = 1'b0;
        if (sh[5]) begin st = st | (|x[31:0]); x = {32'd0, x[54:32]}; end
        if (sh[4]) begin st = st | (|x[15:0]); x = {16'd0, x[54:16]}; end
        if (sh[3]) begin st = st | (|x[7:0]);  x = {8'd0,  x[54:8]};  end
        if (sh[2]) begin st = st | (|x[3:0]);  x = {4'd0,  x[54:4]};  end
        if (sh[1]) begin st = st | (|x[1:0]);  x = {2'd0,  x[54:2]};  end
        if (sh[0]) begin st = st | x[0];       x = {1'b0,  x[54:1]};  end
        return {st, x};
    endfunction

    always_comb begin
        if (s1a_prod_zero) begin
            p_norm = 106'd0;
            p_exp  = -13'sd4000;
        end
        else if (s1a_p_raw[105]) begin
            p_norm = s1a_p_raw;
            p_exp  = s1a_prod_exp + 13'sd1;
        end
        else begin
            p_norm = {s1a_p_raw[104:0], 1'b0};
            p_exp  = s1a_prod_exp;
        end

        if (s1a_c_zero) begin
            c_norm = 106'd0;
            c_exp  = -13'sd4000;
        end
        else begin
            c_norm = {s1a_c_sig, 53'd0};
            c_exp  = s1a_c_exp;
        end

        if (s1a_c_zero) begin
            p_is_larger = 1'b1;
        end
        else if (s1a_prod_zero) begin
            p_is_larger = 1'b0;
        end
        else if (p_exp != c_exp) begin
            p_is_larger = (p_exp > c_exp);
        end
        else begin
            p_is_larger = (p_norm >= c_norm);
        end

        if (p_is_larger) begin
            base_exp_1   = p_exp;
            exp_diff_mag = s1a_c_zero ? 13'd200 : 13'(p_exp - c_exp);
            big_op_1     = {p_norm, 56'd0};
            small_src_1  = {c_norm, 56'd0};
            big_sign_1   = s1a_prod_sign;
        end
        else begin
            base_exp_1   = c_exp;
            exp_diff_mag = s1a_prod_zero ? 13'd200 : 13'(c_exp - p_exp);
            big_op_1     = {c_norm, 56'd0};
            small_src_1  = {p_norm, 56'd0};
            big_sign_1   = s1a_c_sign;
        end

        eff_sub_1 = (s1a_prod_sign != s1a_c_sign) && !s1a_prod_zero && !s1a_c_zero;
    end

    // Stage 1b Registers (between product combine/compare and 162-bit alignment shift).
    logic               s1b_valid;
    logic               s1b_double;
    logic [2:0]         s1b_rm;
    logic [TAG_W-1:0]   s1b_tag;
    logic               s1b_spec_valid;
    logic [63:0]        s1b_spec_val;
    logic [4:0]         s1b_spec_flags;
    logic signed [12:0] s1b_base_exp;
    logic               s1b_big_sign;
    logic               s1b_eff_sub;
    logic [161:0]       s1b_big_op;
    logic [161:0]       s1b_small_src;
    logic [7:0]         s1b_sh;
    logic               s1b_sh_ge_162;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1b_valid      <= 1'b0;
            s1b_double     <= 1'b0;
            s1b_rm         <= 3'd0;
            s1b_tag        <= '0;
            s1b_spec_valid <= 1'b0;
            s1b_spec_val   <= 64'd0;
            s1b_spec_flags <= 5'd0;
            s1b_base_exp   <= 13'sd0;
            s1b_big_sign   <= 1'b0;
            s1b_eff_sub    <= 1'b0;
            s1b_big_op     <= 162'd0;
            s1b_small_src  <= 162'd0;
            s1b_sh         <= 8'd0;
            s1b_sh_ge_162  <= 1'b0;
        end
        else if (flush) begin
            s1b_valid <= 1'b0;
        end
        else begin
            s1b_valid      <= s1a_valid;
            s1b_double     <= s1a_double;
            s1b_rm         <= s1a_rm;
            s1b_tag        <= s1a_tag;
            s1b_spec_valid <= s1a_spec_valid;
            s1b_spec_val   <= s1a_spec_val;
            s1b_spec_flags <= s1a_spec_flags;
            s1b_base_exp   <= base_exp_1;
            s1b_big_sign   <= big_sign_1;
            s1b_eff_sub    <= eff_sub_1;
            s1b_big_op     <= big_op_1;
            s1b_small_src  <= small_src_1;
            s1b_sh         <= exp_diff_mag[7:0];
            s1b_sh_ge_162  <= (exp_diff_mag >= 13'd162);
        end
    end

    logic [162:0] rsh1_res;
    logic [161:0] small_aligned_1;
    logic         small_sticky_1;

    always_comb begin
        rsh1_res = rsh_sticky_162(s1b_small_src, s1b_sh);
        if (s1b_sh_ge_162) begin
            small_aligned_1 = 162'd0;
            small_sticky_1  = (s1b_small_src != 162'd0);
        end
        else begin
            small_aligned_1 = rsh1_res[161:0];
            small_sticky_1  = rsh1_res[162];
        end
    end

    // Stage 2 Registers
    logic               s2_valid;
    logic               s2_double;
    logic [2:0]         s2_rm;
    logic [TAG_W-1:0]   s2_tag;
    logic               s2_spec_valid;
    logic [63:0]        s2_spec_val;
    logic [4:0]         s2_spec_flags;
    logic signed [12:0] s2_base_exp;
    logic               s2_big_sign;
    logic               s2_eff_sub;
    logic [161:0]       s2_big_op;
    logic [161:0]       s2_small_aligned;
    logic               s2_small_sticky;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_valid         <= 1'b0;
            s2_double        <= 1'b0;
            s2_rm            <= 3'd0;
            s2_tag           <= '0;
            s2_spec_valid    <= 1'b0;
            s2_spec_val      <= 64'd0;
            s2_spec_flags    <= 5'd0;
            s2_base_exp      <= 13'sd0;
            s2_big_sign      <= 1'b0;
            s2_eff_sub       <= 1'b0;
            s2_big_op        <= 162'd0;
            s2_small_aligned <= 162'd0;
            s2_small_sticky  <= 1'b0;
        end
        else if (flush) begin
            s2_valid <= 1'b0;
        end
        else begin
            s2_valid         <= s1b_valid;
            s2_double        <= s1b_double;
            s2_rm            <= s1b_rm;
            s2_tag           <= s1b_tag;
            s2_spec_valid    <= s1b_spec_valid;
            s2_spec_val      <= s1b_spec_val;
            s2_spec_flags    <= s1b_spec_flags;
            s2_base_exp      <= s1b_base_exp;
            s2_big_sign      <= s1b_big_sign;
            s2_eff_sub       <= s1b_eff_sub;
            s2_big_op        <= s1b_big_op;
            s2_small_aligned <= small_aligned_1;
            s2_small_sticky  <= small_sticky_1;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 2 -> Stage 3: 163-bit magnitude add / subtract
    // Since s2_big_op >= s2_small_aligned (strictly > if s2_small_sticky==1):
    //   Addition:    {1'b0, big} + {1'b0, small}, sticky = s2_small_sticky
    //   Subtraction: {1'b0, big} - {1'b0, small} - s2_small_sticky, sticky = s2_small_sticky
    // -------------------------------------------------------------------------
    logic [162:0] sum_2;
    logic         sticky_2;
    logic         exact_zero_2;
    logic         res_sign_2;

    always_comb begin
        if (s2_eff_sub) begin
            sum_2 = {1'b0, s2_big_op} - {1'b0, s2_small_aligned} - {162'd0, s2_small_sticky};
        end
        else begin
            sum_2 = {1'b0, s2_big_op} + {1'b0, s2_small_aligned};
        end
        sticky_2     = s2_small_sticky;
        exact_zero_2 = (sum_2 == 163'd0) && !sticky_2;
        // Exact cancellation yields -0.0 in RDN and +0.0 in all other rounding modes.
        res_sign_2   = exact_zero_2 ? (s2_rm == 3'd2) : s2_big_sign;
    end

    // Stage 3 Registers
    logic               s3_valid;
    logic               s3_double;
    logic [2:0]         s3_rm;
    logic [TAG_W-1:0]   s3_tag;
    logic               s3_spec_valid;
    logic [63:0]        s3_spec_val;
    logic [4:0]         s3_spec_flags;
    logic signed [12:0] s3_base_exp;
    logic               s3_sign;
    logic               s3_exact_zero;
    logic [162:0]       s3_sum;
    logic               s3_sticky;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s3_valid      <= 1'b0;
            s3_double     <= 1'b0;
            s3_rm         <= 3'd0;
            s3_tag        <= '0;
            s3_spec_valid <= 1'b0;
            s3_spec_val   <= 64'd0;
            s3_spec_flags <= 5'd0;
            s3_base_exp   <= 13'sd0;
            s3_sign       <= 1'b0;
            s3_exact_zero <= 1'b0;
            s3_sum        <= 163'd0;
            s3_sticky     <= 1'b0;
        end
        else if (flush) begin
            s3_valid <= 1'b0;
        end
        else begin
            s3_valid      <= s2_valid;
            s3_double     <= s2_double;
            s3_rm         <= s2_rm;
            s3_tag        <= s2_tag;
            s3_spec_valid <= s2_spec_valid;
            s3_spec_val   <= s2_spec_val;
            s3_spec_flags <= s2_spec_flags;
            s3_base_exp   <= s2_base_exp;
            s3_sign       <= res_sign_2;
            s3_exact_zero <= exact_zero_2;
            s3_sum        <= sum_2;
            s3_sticky     <= sticky_2;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 3 -> Stage 3a: Hierarchical 163-bit LZC + Exponent Adjust
    // Stage 3a -> Stage 3b: 163-bit Normalize Shift + Sticky Reduction
    // Stage 3b -> Stage 4: 55-bit Subnormal Shift -> (exp, mant, G, S)
    // -------------------------------------------------------------------------
    // 11 parallel 16-bit chunk encoders (bits 162..0 zero-padded to 176 bits).
    logic [7:0]         lzc_3;
    logic signed [12:0] norm_exp_3;
    logic               any_nz_3;

    always_comb begin
        logic [175:0] padded;
        logic [10:0]  chunk_nz;
        logic [3:0]   chunk_lzc [11];
        logic [3:0]   lead_chunk;
        logic [3:0]   lead_sub;

        padded = {s3_sum, 13'd0};
        for (int c = 0; c < 11; c++) begin
            logic [15:0] w;
            w = padded[175 - c*16 -: 16];
            chunk_nz[c]  = |w;
            chunk_lzc[c] = 4'd0;
            for (int b = 0; b < 16; b++) begin
                if (w[b]) begin
                    chunk_lzc[c] = 4'(15 - b);
                end
            end
        end

        lead_chunk = 4'd11;
        lead_sub   = 4'd0;
        for (int c = 10; c >= 0; c--) begin
            if (chunk_nz[c]) begin
                lead_chunk = 4'(c);
                lead_sub   = chunk_lzc[c];
            end
        end

        lzc_3      = (lead_chunk == 4'd11) ? 8'd163 : {lead_chunk, lead_sub};
        norm_exp_3 = s3_base_exp + 13'sd1 - $signed({5'b0, lzc_3});
        any_nz_3   = (|chunk_nz) || s3_sticky;
    end

    // Stage 3a Registers (separates 163-bit LZC from 163-bit barrel shift + sticky OR).
    logic               s3a_valid;
    logic               s3a_double;
    logic [2:0]         s3a_rm;
    logic [TAG_W-1:0]   s3a_tag;
    logic               s3a_spec_valid;
    logic [63:0]        s3a_spec_val;
    logic [4:0]         s3a_spec_flags;
    logic               s3a_sign;
    logic               s3a_exact_zero;
    logic signed [12:0] s3a_norm_exp;
    logic [7:0]         s3a_lzc;
    logic [162:0]       s3a_sum;
    logic               s3a_sticky;
    logic               s3a_any_nz;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s3a_valid      <= 1'b0;
            s3a_double     <= 1'b0;
            s3a_rm         <= 3'd0;
            s3a_tag        <= '0;
            s3a_spec_valid <= 1'b0;
            s3a_spec_val   <= 64'd0;
            s3a_spec_flags <= 5'd0;
            s3a_sign       <= 1'b0;
            s3a_exact_zero <= 1'b0;
            s3a_norm_exp   <= 13'sd0;
            s3a_lzc        <= 8'd0;
            s3a_sum        <= 163'd0;
            s3a_sticky     <= 1'b0;
            s3a_any_nz     <= 1'b0;
        end
        else if (flush) begin
            s3a_valid <= 1'b0;
        end
        else begin
            s3a_valid      <= s3_valid;
            s3a_double     <= s3_double;
            s3a_rm         <= s3_rm;
            s3a_tag        <= s3_tag;
            s3a_spec_valid <= s3_spec_valid;
            s3a_spec_val   <= s3_spec_val;
            s3a_spec_flags <= s3_spec_flags;
            s3a_sign       <= s3_sign;
            s3a_exact_zero <= s3_exact_zero;
            s3a_norm_exp   <= norm_exp_3;
            s3a_lzc        <= lzc_3;
            s3a_sum        <= s3_sum;
            s3a_sticky     <= s3_sticky;
            s3a_any_nz     <= any_nz_3;
        end
    end

    logic [162:0] norm_sum_3a;
    assign norm_sum_3a = s3a_sum << s3a_lzc;

    // Stage 3b Registers (cuts 163b left shift from 55b subnormal right shift).
    logic               s3b_valid;
    logic               s3b_double;
    logic [2:0]         s3b_rm;
    logic [TAG_W-1:0]   s3b_tag;
    logic               s3b_spec_valid;
    logic [63:0]        s3b_spec_val;
    logic [4:0]         s3b_spec_flags;
    logic               s3b_sign;
    logic               s3b_exact_zero;
    logic signed [12:0] s3b_norm_exp;
    logic [53:0]        s3b_top54;      // norm_sum_3a[162:109]
    logic               s3b_lo_sticky;  // (|norm_sum_3a[108:0]) || s3a_sticky
    logic               s3b_sp_sticky;  // (|norm_sum_3a[137:0]) || s3a_sticky
    logic               s3b_any_nz;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s3b_valid      <= 1'b0;
            s3b_double     <= 1'b0;
            s3b_rm         <= 3'd0;
            s3b_tag        <= '0;
            s3b_spec_valid <= 1'b0;
            s3b_spec_val   <= 64'd0;
            s3b_spec_flags <= 5'd0;
            s3b_sign       <= 1'b0;
            s3b_exact_zero <= 1'b0;
            s3b_norm_exp   <= 13'sd0;
            s3b_top54      <= 54'd0;
            s3b_lo_sticky  <= 1'b0;
            s3b_sp_sticky  <= 1'b0;
            s3b_any_nz     <= 1'b0;
        end
        else if (flush) begin
            s3b_valid <= 1'b0;
        end
        else begin
            s3b_valid      <= s3a_valid;
            s3b_double     <= s3a_double;
            s3b_rm         <= s3a_rm;
            s3b_tag        <= s3a_tag;
            s3b_spec_valid <= s3a_spec_valid;
            s3b_spec_val   <= s3a_spec_val;
            s3b_spec_flags <= s3a_spec_flags;
            s3b_sign       <= s3a_sign;
            s3b_exact_zero <= s3a_exact_zero;
            s3b_norm_exp   <= s3a_norm_exp;
            s3b_top54      <= norm_sum_3a[162:109];
            s3b_lo_sticky  <= (|norm_sum_3a[108:0]) || s3a_sticky;
            s3b_sp_sticky  <= (|norm_sum_3a[137:0]) || s3a_sticky;
            s3b_any_nz     <= s3a_any_nz;
        end
    end

    logic signed [12:0] biased_exp_3;
    logic [52:0]        pre_mant_3;
    logic               pre_guard_3;
    logic               pre_sticky_3;
    logic               pre_is_sub_3;
    logic               pre_unb_round_3;
    logic               pre_unb_sticky_3;

    logic [12:0]        rsh_full_3;
    logic [5:0]         rsh_3;
    logic [54:0]        sub_in_3;
    logic [55:0]        sub_out_3;

    always_comb begin
        pre_mant_3       = 53'd0;
        pre_guard_3      = 1'b0;
        pre_sticky_3     = 1'b0;
        pre_is_sub_3     = 1'b0;
        pre_unb_round_3  = 1'b0;
        pre_unb_sticky_3 = 1'b0;

        sub_in_3     = {s3b_top54, s3b_lo_sticky};
        biased_exp_3 = s3b_norm_exp + (s3b_double ? 13'sd1023 : 13'sd127);
        rsh_full_3   = 13'sd1 - biased_exp_3;
        rsh_3        = rsh_full_3[5:0];
        sub_out_3    = rsh_sticky_55(sub_in_3, rsh_3);

        if (s3b_double) begin
            pre_unb_round_3  = s3b_top54[0];
            pre_unb_sticky_3 = s3b_lo_sticky;
            if (biased_exp_3 <= 13'sd0) begin
                pre_is_sub_3 = 1'b1;
                if (rsh_full_3 >= 13'sd55) begin
                    pre_mant_3   = 53'd0;
                    pre_guard_3  = 1'b0;
                    pre_sticky_3 = s3b_any_nz;
                end
                else begin
                    pre_mant_3   = sub_out_3[54:2];
                    pre_guard_3  = sub_out_3[1];
                    pre_sticky_3 = sub_out_3[0] || sub_out_3[55];
                end
            end
            else begin
                pre_mant_3   = s3b_top54[53:1];
                pre_guard_3  = s3b_top54[0];
                pre_sticky_3 = s3b_lo_sticky;
            end
        end
        else begin
            pre_unb_round_3  = s3b_top54[29];
            pre_unb_sticky_3 = s3b_sp_sticky;
            if (biased_exp_3 <= 13'sd0) begin
                pre_is_sub_3 = 1'b1;
                if (rsh_full_3 >= 13'sd26) begin
                    pre_mant_3   = 53'd0;
                    pre_guard_3  = 1'b0;
                    pre_sticky_3 = s3b_any_nz;
                end
                else begin
                    pre_mant_3   = {29'd0, sub_out_3[54:31]};
                    pre_guard_3  = sub_out_3[30];
                    pre_sticky_3 = (|sub_out_3[29:0]) || sub_out_3[55];
                end
            end
            else begin
                pre_mant_3   = {29'd0, s3b_top54[53:30]};
                pre_guard_3  = s3b_top54[29];
                pre_sticky_3 = s3b_sp_sticky;
            end
        end
    end

    // Stage 4 Registers
    logic               s4_valid;
    logic               s4_double;
    logic [2:0]         s4_rm;
    logic [TAG_W-1:0]   s4_tag;
    logic               s4_spec_valid;
    logic [63:0]        s4_spec_val;
    logic [4:0]         s4_spec_flags;
    logic               s4_sign;
    logic               s4_exact_zero;
    logic signed [12:0] s4_biased_exp;
    logic [52:0]        s4_mant;
    logic               s4_guard;
    logic               s4_sticky;
    logic               s4_is_sub;
    logic               s4_unb_round;
    logic               s4_unb_sticky;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s4_valid      <= 1'b0;
            s4_double     <= 1'b0;
            s4_rm         <= 3'd0;
            s4_tag        <= '0;
            s4_spec_valid <= 1'b0;
            s4_spec_val   <= 64'd0;
            s4_spec_flags <= 5'd0;
            s4_sign       <= 1'b0;
            s4_exact_zero <= 1'b0;
            s4_biased_exp <= 13'sd0;
            s4_mant       <= 53'd0;
            s4_guard      <= 1'b0;
            s4_sticky     <= 1'b0;
            s4_is_sub     <= 1'b0;
            s4_unb_round  <= 1'b0;
            s4_unb_sticky <= 1'b0;
        end
        else if (flush) begin
            s4_valid <= 1'b0;
        end
        else begin
            s4_valid      <= s3b_valid;
            s4_double     <= s3b_double;
            s4_rm         <= s3b_rm;
            s4_tag        <= s3b_tag;
            s4_spec_valid <= s3b_spec_valid;
            s4_spec_val   <= s3b_spec_val;
            s4_spec_flags <= s3b_spec_flags;
            s4_sign       <= s3b_sign;
            s4_exact_zero <= s3b_exact_zero;
            s4_biased_exp <= biased_exp_3;
            s4_mant       <= pre_mant_3;
            s4_guard      <= pre_guard_3;
            s4_sticky     <= pre_sticky_3;
            s4_is_sub     <= pre_is_sub_3;
            s4_unb_round  <= pre_unb_round_3;
            s4_unb_sticky <= pre_unb_sticky_3;
        end
    end

    // -------------------------------------------------------------------------
    // Stage 4 -> Stage 5: IEEE-754 Rounding, Overflow/Underflow & Packing
    // -------------------------------------------------------------------------
    logic [63:0]        final_data_4;
    logic [4:0]         final_flags_4;
    logic               inc_4;
    logic               unb_inc_4;
    logic               unb_inexact_4;
    logic               unb_hits_normal_4;
    logic               inexact_4;
    logic               to_inf_4;
    logic [53:0]        rounded_4;
    logic signed [12:0] out_exp_4;

    always_comb begin
        final_data_4      = 64'd0;
        final_flags_4     = 5'd0;
        inexact_4         = s4_guard || s4_sticky;
        unb_inexact_4     = s4_unb_round || s4_unb_sticky;
        inc_4             = 1'b0;
        unb_inc_4         = 1'b0;
        unb_hits_normal_4 = 1'b0;
        to_inf_4          = (s4_rm == 3'd0) || (s4_rm == 3'd4) ||
                            (s4_rm == 3'd2 && s4_sign) || (s4_rm == 3'd3 && !s4_sign);
        out_exp_4         = 13'sd0;

        case (s4_rm)
            3'd0: begin
                inc_4     = s4_guard && (s4_sticky || s4_mant[0]);
                unb_inc_4 = s4_unb_round;
            end
            3'd1: begin
                inc_4     = 1'b0;
                unb_inc_4 = 1'b0;
            end
            3'd2: begin
                inc_4     = s4_sign && inexact_4;
                unb_inc_4 = s4_sign && unb_inexact_4;
            end
            3'd3: begin
                inc_4     = !s4_sign && inexact_4;
                unb_inc_4 = !s4_sign && unb_inexact_4;
            end
            3'd4: begin
                inc_4     = s4_guard;
                unb_inc_4 = s4_unb_round;
            end
            default: begin
                inc_4     = 1'b0;
                unb_inc_4 = 1'b0;
            end
        endcase
        rounded_4 = {1'b0, s4_mant} + {53'd0, inc_4};

        if (s4_spec_valid) begin
            final_data_4  = s4_spec_val;
            final_flags_4 = s4_spec_flags;
        end
        else if (s4_exact_zero) begin
            final_data_4  = s4_double ? {s4_sign, 63'd0} : box_sp({s4_sign, 31'd0});
            final_flags_4 = 5'd0;
        end
        else if (s4_double) begin
            unb_hits_normal_4 = (s4_biased_exp == 13'sd0) && (&s4_mant[51:0]) && s4_guard && unb_inc_4;
            if (s4_is_sub) begin
                if (rounded_4[52]) begin
                    final_data_4     = {s4_sign, 11'd1, 52'd0};
                    final_flags_4[1] = inexact_4 && !unb_hits_normal_4;
                    final_flags_4[0] = inexact_4;
                end
                else begin
                    final_data_4     = {s4_sign, 11'd0, rounded_4[51:0]};
                    final_flags_4[1] = inexact_4;
                    final_flags_4[0] = inexact_4;
                end
            end
            else begin
                out_exp_4 = rounded_4[53] ? (s4_biased_exp + 13'sd1) : s4_biased_exp;
                if (out_exp_4 >= 13'sd2047) begin
                    final_data_4     = to_inf_4 ? {s4_sign, 11'h7ff, 52'd0}
                                                : {s4_sign, 11'h7fe, 52'hf_ffff_ffff_ffff};
                    final_flags_4[2] = 1'b1;
                    final_flags_4[0] = 1'b1;
                end
                else begin
                    final_data_4     = {s4_sign, out_exp_4[10:0], rounded_4[53] ? rounded_4[52:1] : rounded_4[51:0]};
                    final_flags_4[0] = inexact_4;
                end
            end
        end
        else begin
            unb_hits_normal_4 = (s4_biased_exp == 13'sd0) && (&s4_mant[22:0]) && s4_guard && unb_inc_4;
            if (s4_is_sub) begin
                if (rounded_4[23]) begin
                    final_data_4     = box_sp({s4_sign, 8'd1, 23'd0});
                    final_flags_4[1] = inexact_4 && !unb_hits_normal_4;
                    final_flags_4[0] = inexact_4;
                end
                else begin
                    final_data_4     = box_sp({s4_sign, 8'd0, rounded_4[22:0]});
                    final_flags_4[1] = inexact_4;
                    final_flags_4[0] = inexact_4;
                end
            end
            else begin
                out_exp_4 = rounded_4[24] ? (s4_biased_exp + 13'sd1) : s4_biased_exp;
                if (out_exp_4 >= 13'sd255) begin
                    final_data_4     = box_sp(to_inf_4 ? {s4_sign, 8'hff, 23'd0}
                                                       : {s4_sign, 8'hfe, 23'h7fffff});
                    final_flags_4[2] = 1'b1;
                    final_flags_4[0] = 1'b1;
                end
                else begin
                    final_data_4     = box_sp({s4_sign, out_exp_4[7:0], rounded_4[24] ? rounded_4[23:1] : rounded_4[22:0]});
                    final_flags_4[0] = inexact_4;
                end
            end
        end
    end

    // Stage 5 Output Registers
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            resp_valid  <= 1'b0;
            resp_data   <= 64'd0;
            resp_fflags <= 5'd0;
            resp_tag    <= '0;
        end
        else if (flush) begin
            resp_valid <= 1'b0;
        end
        else begin
            resp_valid  <= s4_valid;
            resp_data   <= final_data_4;
            resp_fflags <= final_flags_4;
            resp_tag    <= s4_tag;
        end
    end
endmodule
`endif
