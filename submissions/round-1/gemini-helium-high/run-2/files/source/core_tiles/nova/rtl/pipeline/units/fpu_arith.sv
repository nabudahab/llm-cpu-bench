`ifndef NOVA_FPU_ARITH
`define NOVA_FPU_ARITH

// Parameterized IEEE-754 arithmetic engine for RV32F (EW=8, MW=23) and
// RV32D (EW=11, MW=52). Supports all 5 RISC-V rounding modes (RNE, RTZ, RDN,
// RUP, RMM), full subnormal handling, tininess-after-rounding underflow flags,
// exact FMA single rounding, and exact radix-2 FDIV/FSQRT sticky bits.
//
// All rounding shares one S_ROUND state (one round_pack instance).
// When COMPACT=0 (F32): single-cycle barrel right shift & fast tree LZC/left
//   shift inside the 5-stage FMA pipeline.
// When COMPACT=1 (F64): iterative 16-bit chunk alignment/normalization and
//   iterative 8-bit subnormal shift, eliminating wide barrel shifters and trees.
module fpu_arith #(
    parameter int EW = 8,
    parameter int MW = 23,
    parameter bit COMPACT = 1'b0,
    parameter int FLEN = 1 + EW + MW
) (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              start,
    input  logic              kill,
    input  logic [4:0]        op,
    input  logic [2:0]        rm,
    input  logic [FLEN-1:0]   in_a,
    input  logic [FLEN-1:0]   in_b,
    input  logic [FLEN-1:0]   in_c,
    input  logic [31:0]       in_int,
    output logic              busy,
    output logic              done,
    output logic [FLEN-1:0]   fp_out,
    output logic [31:0]       int_out,
    output logic [4:0]        fflags,
    output logic              tiny_ok,
    output logic [FLEN-1:0]   tiny_fp,
    output logic [31:0]       tiny_int,
    output logic [4:0]        tiny_flags
);
    /* verilator no_inline_module */
    localparam logic [4:0]
        FOP_FADD     = 5'd0,
        FOP_FSUB     = 5'd1,
        FOP_FMUL     = 5'd2,
        FOP_FMADD    = 5'd3,
        FOP_FMSUB    = 5'd4,
        FOP_FNMSUB   = 5'd5,
        FOP_FNMADD   = 5'd6,
        FOP_FDIV     = 5'd7,
        FOP_FSQRT    = 5'd8,
        FOP_FSGNJ    = 5'd9,
        FOP_FSGNJN   = 5'd10,
        FOP_FSGNJX   = 5'd11,
        FOP_FMIN     = 5'd12,
        FOP_FMAX     = 5'd13,
        FOP_FEQ      = 5'd14,
        FOP_FLT      = 5'd15,
        FOP_FLE      = 5'd16,
        FOP_FCLASS   = 5'd17,
        FOP_FCVT_W   = 5'd18,
        FOP_FCVT_WU  = 5'd19,
        FOP_FCVT_FW  = 5'd20,
        FOP_FCVT_FWU = 5'd21;

    localparam logic [2:0]
        RM_RNE = 3'b000,
        RM_RTZ = 3'b001,
        RM_RDN = 3'b010,
        RM_RUP = 3'b011,
        RM_RMM = 3'b100;

    localparam int PREC = MW + 1;
    localparam int BIAS = (1 << (EW - 1)) - 1;
    localparam int EMAX = BIAS;
    localparam int EMIN = 1 - BIAS;
    localparam int EXP_MAX_BIASED = (1 << EW) - 1;
    localparam int EXP_W = EW + 3;
    localparam int BIG_W = 3 * PREC + 5; // 77 (F), 164 (D)
    localparam int BIG_M = BIG_W - 1;
    localparam int LZC_BIG_W = $clog2(BIG_W + 1);
    localparam int LZC_P_W   = $clog2(PREC + 1);
    localparam int LZC_I_W   = 6;
    localparam logic [FLEN-1:0] QNAN    = {1'b0, {EW{1'b1}}, 1'b1, {(MW - 1){1'b0}}};
    localparam logic [FLEN-1:0] FP_ONE  = {1'b0, {1'b0, {(EW - 1){1'b1}}}, {MW{1'b0}}};
    localparam logic [FLEN-1:0] FP_ZERO = {FLEN{1'b0}};

    function automatic logic [FLEN-1:0] make_inf(input logic s);
        return {s, {EW{1'b1}}, {MW{1'b0}}};
    endfunction

    function automatic logic [FLEN-1:0] make_max(input logic s);
        return {s, {{(EW - 1){1'b1}}, 1'b0}, {MW{1'b1}}};
    endfunction

    function automatic logic [FLEN-1:0] make_zero(input logic s);
        return {s, {(FLEN - 1){1'b0}}};
    endfunction

    function automatic logic round_inc(
        input logic       sign,
        input logic       lsb,
        input logic       g,
        input logic       r,
        input logic       st,
        input logic [2:0] mode
    );
        logic rs;
        rs = r | st;
        case (mode)
            RM_RNE:  return g && (rs || lsb);
            RM_RTZ:  return 1'b0;
            RM_RDN:  return sign && (g || rs);
            RM_RUP:  return (!sign) && (g || rs);
            RM_RMM:  return g;
            default: return 1'b0;
        endcase
    endfunction

    function automatic logic [BIG_W:0] rshift_sticky(
        input logic [BIG_W-1:0] val,
        input logic signed [EXP_W-1:0] sh
    );
        logic [BIG_W-1:0] v;
        logic st;
        v  = val;
        st = 1'b0;
        if (sh <= 0) begin
            return {val, 1'b0};
        end
        if (sh >= $signed(EXP_W'(BIG_W))) begin
            return {{BIG_W{1'b0}}, |val};
        end
        for (int b = 0; b < LZC_BIG_W; b++) begin
            if (sh[b]) begin
                st = st | (|(v & ((BIG_W'(1) << (1 << b)) - BIG_W'(1))));
                v  = v >> (1 << b);
            end
        end
        return {v, st};
    endfunction

    function automatic logic [LZC_BIG_W-1:0] fast_lzc(input logic [BIG_W-1:0] val);
        logic [255:0] x;
        logic [7:0] cnt;
        x = 256'd0;
        x[255 -: BIG_W] = val;
        cnt = 8'd0;
        if (!(|x[255:128])) begin cnt[7] = 1'b1; x = x << 128; end
        if (!(|x[255:192])) begin cnt[6] = 1'b1; x = x << 64;  end
        if (!(|x[255:224])) begin cnt[5] = 1'b1; x = x << 32;  end
        if (!(|x[255:240])) begin cnt[4] = 1'b1; x = x << 16;  end
        if (!(|x[255:248])) begin cnt[3] = 1'b1; x = x << 8;   end
        if (!(|x[255:252])) begin cnt[2] = 1'b1; x = x << 4;   end
        if (!(|x[255:254])) begin cnt[1] = 1'b1; x = x << 2;   end
        if (!x[255])        begin cnt[0] = 1'b1;               end
        return cnt[LZC_BIG_W-1:0];
    endfunction

    function automatic logic [3:0] lzc16(input logic [15:0] val);
        logic [15:0] x;
        logic [3:0] cnt;
        x = val;
        cnt = 4'd0;
        if (!(|x[15:8]))  begin cnt[3] = 1'b1; x = x << 8; end
        if (!(|x[15:12])) begin cnt[2] = 1'b1; x = x << 4; end
        if (!(|x[15:14])) begin cnt[1] = 1'b1; x = x << 2; end
        if (!x[15])       begin cnt[0] = 1'b1;             end
        return cnt;
    endfunction

    typedef struct packed {
        logic                    sign;
        logic signed [EXP_W-1:0] exp;
        logic [PREC-1:0]         sig;
        logic                    is_zero;
        logic                    is_sub;
        logic                    is_inf;
        logic                    is_nan;
        logic                    is_snan;
        logic                    is_qnan;
    } unpacked_t;

    function automatic unpacked_t unpack_fp(input logic [FLEN-1:0] v);
        unpacked_t u;
        logic [EW-1:0] er;
        logic [MW-1:0] fr;
        logic [LZC_P_W-1:0] lz;
        u.sign    = v[FLEN-1];
        er        = v[FLEN-2 : MW];
        fr        = v[MW-1 : 0];
        u.is_zero = (er == '0) && (fr == '0);
        u.is_sub  = (er == '0) && (fr != '0);
        u.is_inf  = (er == EXP_MAX_BIASED[EW-1:0]) && (fr == '0);
        u.is_nan  = (er == EXP_MAX_BIASED[EW-1:0]) && (fr != '0);
        u.is_snan = u.is_nan && !fr[MW-1];
        u.is_qnan = u.is_nan &&  fr[MW-1];
        lz = '0;
        for (int i = 0; i < MW; i++) begin
            if (fr[i]) begin
                lz = LZC_P_W'(MW - 1 - i);
            end
        end
        if (u.is_sub) begin
            u.sig = {1'b0, fr} << (lz + 1'b1);
            u.exp = $signed(EXP_W'(1 - BIAS)) - $signed({1'b0, lz}) - $signed(EXP_W'(1));
        end
        else begin
            u.sig = {1'b1, fr};
            u.exp = $signed({3'b000, er}) - $signed(EXP_W'(BIAS));
        end
        return u;
    endfunction

    typedef struct packed {
        logic [FLEN-1:0] val;
        logic [4:0]      flags;
    } round_out_t;

    function automatic round_out_t round_pack_norm(
        input logic                    sign,
        input logic signed [EXP_W-1:0] exp_in,
        input logic [PREC+1:0]         sig_in,
        input logic                    st_in,
        input logic [2:0]              mode
    );
        round_out_t res;
        logic inc_unb;
        logic [PREC:0] rounded_unb;
        logic signed [EXP_W-1:0] exp_unb_rnd;
        logic inexact_norm;
        logic overflow;
        logic [EW-1:0] biased_e;
        logic [MW-1:0] out_f;

        res.val      = make_zero(sign);
        res.flags    = 5'b0;
        inc_unb      = round_inc(sign, sig_in[2], sig_in[1], sig_in[0], st_in, mode);
        rounded_unb  = {1'b0, sig_in[PREC+1:2]} + {{PREC{1'b0}}, inc_unb};
        exp_unb_rnd  = exp_in + (rounded_unb[PREC] ? EXP_W'(1) : EXP_W'(0));
        inexact_norm = sig_in[1] | sig_in[0] | st_in;
        overflow     = (exp_unb_rnd > $signed(EXP_W'(EMAX)));
        biased_e     = '0;
        out_f        = '0;

        if (overflow) begin
            res.flags = 5'b00101;
            if (mode == RM_RNE || mode == RM_RMM || (mode == RM_RUP && !sign) || (mode == RM_RDN && sign)) begin
                res.val = make_inf(sign);
            end
            else begin
                res.val = make_max(sign);
            end
        end
        else begin
            biased_e  = EW'(exp_unb_rnd + $signed(EXP_W'(BIAS)));
            out_f     = rounded_unb[PREC] ? rounded_unb[MW:1] : rounded_unb[MW-1:0];
            res.val   = {sign, biased_e, out_f};
            res.flags = {4'b0, inexact_norm};
        end
        return res;
    endfunction

    // ---------- Combinational fast ops ----------
    // Share exactly 3 unpack_fp instances across fast ops, FMA, DIV and SQRT.
    unpacked_t ua_c, ub_c, uc_c;
    assign ua_c = unpack_fp(in_a);
    assign ub_c = unpack_fp(in_b);
    assign uc_c = unpack_fp(in_c);

    logic [FLEN-1:0]         fast_fp;
    logic [31:0]             fast_int;
    logic [4:0]              fast_flags;
    logic                    fcvt_fw_sign;
    logic signed [EXP_W-1:0] fcvt_fw_exp;
    logic [PREC+1:0]         fcvt_fw_sig;
    logic                    fcvt_fw_st;
    logic                    fcvt_fw_zero;

    always_comb begin : fast_ops
        logic is_max, a_lt_b, eq_mag, eq_cmp, lt_cmp;
        logic [9:0] cls;
        logic is_uns, st_c, inc_c, inexact_c, oob, s_i;
        logic [63:0] int_ext;
        logic [33:0] mag_rnd;
        logic signed [EXP_W-1:0] target_msb, rshift;
        logic [PREC-1:0] shifted_right, rmask;
        logic [31:0] mag_i, norm_i;
        logic [LZC_I_W-1:0] lz_i;

        fast_fp       = FP_ZERO;
        fast_int      = 32'd0;
        fast_flags    = 5'd0;
        fcvt_fw_sign  = 1'b0;
        fcvt_fw_exp   = '0;
        fcvt_fw_sig   = '0;
        fcvt_fw_st    = 1'b0;
        fcvt_fw_zero  = 1'b1;
        is_max        = 1'b0;
        a_lt_b        = 1'b0;
        eq_mag        = 1'b0;
        eq_cmp        = 1'b0;
        lt_cmp        = 1'b0;
        cls           = 10'd0;
        is_uns        = 1'b0;
        int_ext       = 64'd0;
        st_c          = 1'b0;
        inc_c         = 1'b0;
        mag_rnd       = 34'd0;
        inexact_c     = 1'b0;
        oob           = 1'b0;
        target_msb    = '0;
        rshift        = '0;
        shifted_right = '0;
        rmask         = '0;
        s_i           = 1'b0;
        mag_i         = 32'd0;
        lz_i          = '0;
        norm_i        = 32'd0;

        case (op)
            FOP_FSGNJ:  fast_fp = {in_b[FLEN-1], in_a[FLEN-2:0]};
            FOP_FSGNJN: fast_fp = {~in_b[FLEN-1], in_a[FLEN-2:0]};
            FOP_FSGNJX: fast_fp = {in_a[FLEN-1] ^ in_b[FLEN-1], in_a[FLEN-2:0]};

            FOP_FMIN, FOP_FMAX: begin
                is_max     = (op == FOP_FMAX);
                fast_flags = {ua_c.is_snan || ub_c.is_snan, 4'b0};
                if (ua_c.is_nan && ub_c.is_nan) begin
                    fast_fp = QNAN;
                end
                else if (ua_c.is_nan) begin
                    fast_fp = in_b;
                end
                else if (ub_c.is_nan) begin
                    fast_fp = in_a;
                end
                else if (ua_c.is_zero && ub_c.is_zero) begin
                    fast_fp = is_max ? ((ua_c.sign && ub_c.sign) ? in_a : make_zero(1'b0))
                                     : ((ua_c.sign || ub_c.sign) ? make_zero(1'b1) : in_a);
                end
                else begin
                    eq_mag = (in_a[FLEN-2:0] == in_b[FLEN-2:0]);
                    if (ua_c.sign != ub_c.sign) begin
                        a_lt_b = ua_c.sign;
                    end
                    else if (ua_c.sign) begin
                        a_lt_b = !eq_mag && (in_a[FLEN-2:0] > in_b[FLEN-2:0]);
                    end
                    else begin
                        a_lt_b = in_a[FLEN-2:0] < in_b[FLEN-2:0];
                    end
                    fast_fp = (is_max ? !a_lt_b : a_lt_b) ? in_a : in_b;
                end
            end

            FOP_FEQ: begin
                if (ua_c.is_nan || ub_c.is_nan) begin
                    fast_int   = 32'd0;
                    fast_flags = {ua_c.is_snan || ub_c.is_snan, 4'b0};
                end
                else begin
                    fast_int = {31'd0, (ua_c.is_zero && ub_c.is_zero) || (in_a == in_b)};
                end
            end

            FOP_FLT, FOP_FLE: begin
                if (ua_c.is_nan || ub_c.is_nan) begin
                    fast_int   = 32'd0;
                    fast_flags = 5'b10000;
                end
                else begin
                    eq_cmp = (ua_c.is_zero && ub_c.is_zero) || (in_a == in_b);
                    if (ua_c.sign != ub_c.sign) begin
                        lt_cmp = ua_c.sign && !(ua_c.is_zero && ub_c.is_zero);
                    end
                    else if (ua_c.sign) begin
                        lt_cmp = in_a[FLEN-2:0] > in_b[FLEN-2:0];
                    end
                    else begin
                        lt_cmp = in_a[FLEN-2:0] < in_b[FLEN-2:0];
                    end
                    fast_int = {31'd0, (op == FOP_FLE) ? (lt_cmp || eq_cmp) : lt_cmp};
                end
            end

            FOP_FCLASS: begin
                cls[0] = ua_c.is_inf  &&  ua_c.sign;
                cls[1] = !ua_c.is_inf && !ua_c.is_nan && !ua_c.is_zero && !ua_c.is_sub &&  ua_c.sign;
                cls[2] = ua_c.is_sub  &&  ua_c.sign;
                cls[3] = ua_c.is_zero &&  ua_c.sign;
                cls[4] = ua_c.is_zero && !ua_c.sign;
                cls[5] = ua_c.is_sub  && !ua_c.sign;
                cls[6] = !ua_c.is_inf && !ua_c.is_nan && !ua_c.is_zero && !ua_c.is_sub && !ua_c.sign;
                cls[7] = ua_c.is_inf  && !ua_c.sign;
                cls[8] = ua_c.is_snan;
                cls[9] = ua_c.is_qnan;
                fast_int = {22'd0, cls};
            end

            FOP_FCVT_W, FOP_FCVT_WU: begin
                is_uns = (op == FOP_FCVT_WU);
                if (ua_c.is_nan) begin
                    fast_int   = is_uns ? 32'hFFFF_FFFF : 32'h7FFF_FFFF;
                    fast_flags = 5'b10000;
                end
                else if (ua_c.is_inf || ua_c.exp >= $signed(EXP_W'(32))) begin
                    fast_int   = is_uns ? (ua_c.sign ? 32'h0000_0000 : 32'hFFFF_FFFF)
                                        : (ua_c.sign ? 32'h8000_0000 : 32'h7FFF_FFFF);
                    fast_flags = 5'b10000;
                end
                else if (ua_c.is_zero) begin
                    fast_int   = 32'd0;
                    fast_flags = 5'd0;
                end
                else begin
                    if (ua_c.exp < $signed(EXP_W'(-2))) begin
                        int_ext = 64'd0;
                        st_c    = 1'b1;
                    end
                    else begin
                        target_msb = ua_c.exp + $signed(EXP_W'(2));
                        if (target_msb >= $signed(EXP_W'(PREC - 1))) begin
                            int_ext = 64'(ua_c.sig) << (target_msb - $signed(EXP_W'(PREC - 1)));
                            st_c    = 1'b0;
                        end
                        else begin
                            rshift        = $signed(EXP_W'(PREC - 1)) - target_msb;
                            shifted_right = ua_c.sig >> rshift;
                            rmask         = ({PREC{1'b1}} >> (PREC - rshift));
                            int_ext       = 64'(shifted_right);
                            st_c          = |(ua_c.sig & rmask);
                        end
                    end
                    inc_c     = round_inc(ua_c.sign, int_ext[2], int_ext[1], int_ext[0], st_c, rm);
                    mag_rnd   = int_ext[35:2] + 34'(inc_c);
                    inexact_c = int_ext[1] | int_ext[0] | st_c;
                    oob       = 1'b0;
                    if (is_uns) begin
                        if (ua_c.sign && mag_rnd != 34'd0) begin
                            fast_int = 32'h0000_0000; oob = 1'b1;
                        end
                        else if (mag_rnd > 34'h0_FFFF_FFFF) begin
                            fast_int = 32'hFFFF_FFFF; oob = 1'b1;
                        end
                        else begin
                            fast_int = mag_rnd[31:0];
                        end
                    end
                    else begin
                        if (ua_c.sign) begin
                            if (mag_rnd > 34'h0_8000_0000) begin
                                fast_int = 32'h8000_0000; oob = 1'b1;
                            end
                            else begin
                                fast_int = 32'd0 - mag_rnd[31:0];
                            end
                        end
                        else begin
                            if (mag_rnd > 34'h0_7FFF_FFFF) begin
                                fast_int = 32'h7FFF_FFFF; oob = 1'b1;
                            end
                            else begin
                                fast_int = mag_rnd[31:0];
                            end
                        end
                    end
                    fast_flags = oob ? 5'b10000 : {4'b0, inexact_c};
                end
            end

            FOP_FCVT_FW, FOP_FCVT_FWU: begin
                s_i   = (op == FOP_FCVT_FW) && in_int[31];
                mag_i = s_i ? (32'd0 - in_int) : in_int;
                if (mag_i == 32'd0) begin
                    fcvt_fw_zero = 1'b1;
                end
                else begin
                    fcvt_fw_zero = 1'b0;
                    fcvt_fw_sign = s_i;
                    for (int i = 0; i < 32; i++) begin
                        if (mag_i[i]) begin
                            lz_i = LZC_I_W'(31 - i);
                        end
                    end
                    norm_i      = mag_i << lz_i;
                    fcvt_fw_exp = $signed(EXP_W'(31)) - $signed({{(EXP_W-LZC_I_W){1'b0}}, lz_i});
                    if (PREC + 2 >= 32) begin
                        fcvt_fw_sig = (PREC+2)'(norm_i) << (PREC + 2 - 32);
                        fcvt_fw_st  = 1'b0;
                    end
                    else begin
                        fcvt_fw_sig = (PREC+2)'(norm_i >> (32 - (PREC + 2)));
                        fcvt_fw_st  = |(norm_i & ((32'd1 << (32 - (PREC + 2))) - 32'd1));
                    end
                end
            end

            default: ;
        endcase
    end

    // ---------- Shared Multi-cycle State Machine ----------
    typedef enum logic [3:0] {
        S_IDLE,
        S_FMA_MUL,   // COMPACT=0: 24x24 mul; COMPACT=1: 27x27 partial products
        S_FMA_MUL2,  // COMPACT=1: combine 53x53 partial products
        S_FMA_SHIFT, // Barrel (COMPACT=0) or 16-bit/cycle (COMPACT=1) right shift
        S_FMA_ADD,   // Single 2-input add/sub
        S_FMA_LZC,   // COMPACT=0: register fast_lzc before barrel shift
        S_FMA_NORM,  // Tree LZC (COMPACT=0) or 16-bit/cycle (COMPACT=1) left norm
        S_ROUND,     // Single shared round_pack + iterative subnormal shift
        S_CVT_W1,    // FCVT.{W,WU} stage 1: shift
        S_CVT_W2,    // FCVT.{W,WU} stage 2: round + clamp
        S_CVT_FW,    // FCVT.{S,D}.{W,WU} stage 1: abs + LZC + normalize
        S_DIV_INIT,  // Register unpacked operands before DIV compare/exp setup
        S_SQRT_INIT, // Register unpacked operand before SQRT setup
        S_DIV,
        S_SQRT
    } fpu_state_t;

    fpu_state_t state;
    logic [2:0] rm_r;

    // Registered inputs for FCVT.{W,WU}, FCVT.{S,D}.{W,WU}, and COMPACT=1 53x53 mul
    logic                    cvtw_uns_r;
    logic                    cvtw_sign_r;
    logic signed [EXP_W-1:0] cvtw_exp_r;
    logic [PREC-1:0]         cvtw_sig_r;
    logic                    cvtw_nan_r;
    logic                    cvtw_inf_r;
    logic                    cvtw_zero_r;
    logic [63:0]             cvtw_ext_r;
    logic                    cvtw_st_r;
    logic                    cvtfw_uns_r;
    logic [31:0]             cvtfw_in_r;
    logic [PREC-1:0]         mul_a_r;
    logic [PREC-1:0]         mul_b_r;
    localparam int MLO_W = (PREC + 1) / 2;
    localparam int MHI_W = PREC - MLO_W;
    logic [2*MLO_W-1:0]      mul_pp0_r;
    logic [MHI_W+MLO_W-1:0]  mul_pp1_r;
    logic [MLO_W+MHI_W-1:0]  mul_pp2_r;
    logic [2*MHI_W-1:0]      mul_pp3_r;
    unpacked_t               ds_ua_r;
    unpacked_t               ds_ub_r;

    // Stage 1 -> S_FMA_SHIFT
    logic                    fma_special_r;
    logic                    fma_is_mul_r;
    logic [FLEN-1:0]         fma_special_val_r;
    logic [4:0]              fma_special_flags_r;
    logic                    fma_sp_r;
    logic                    fma_sc_r;
    logic                    fma_c_zero_r;
    logic                    fma_p_zero_r;
    logic signed [EXP_W-1:0] fma_pe_r;
    logic signed [EXP_W-1:0] fma_ce_r;
    logic [2*PREC-1:0]       fma_psig_r;
    logic [PREC-1:0]         fma_csig_r;

    // COMPACT alignment scratch registers
    logic                    sh_init_r;
    logic                    sh_c_dom_r;
    logic [BIG_W-1:0]        sh_val_r;
    logic [BIG_W-1:0]        sh_fix_r;
    logic                    sh_st_r;
    logic signed [EXP_W-1:0] sh_amt_r;

    // S_FMA_SHIFT -> S_FMA_ADD
    logic                    sh_sp_r;
    logic                    sh_sc_r;
    logic signed [EXP_W-1:0] sh_ea_r;
    logic [BIG_W-1:0]        sh_p_r;
    logic [BIG_W-1:0]        sh_c_r;
    logic                    sh_pst_r;
    logic                    sh_cst_r;

    // S_FMA_ADD -> S_FMA_NORM
    logic                    add_zero_r;
    logic                    add_carry_r;
    logic                    add_neg_r;
    logic                    add_sign_r;
    logic                    add_st_r;
    logic signed [EXP_W-1:0] add_ea_r;
    logic [BIG_W:0]          add_sum_r;
    logic                    norm_init_r;
    logic [BIG_W-1:0]        norm_mag_r;
    logic [LZC_BIG_W-1:0]    f32_lz_r;

    // Shared S_ROUND registers
    logic                    rnd_zero_r;
    logic                    rnd_sign_r;
    logic                    rnd_st_r;
    logic                    rnd_sub_active_r;
    logic                    rnd_tiny_r;
    logic signed [EXP_W-1:0] rnd_exp_r;
    logic [PREC+2:0]         rnd_sig_r; // {sig_in[PREC+1:0], st_in} for subnormal shift

    // DIV / SQRT registers
    localparam int DIV_STEPS = PREC + 2;
    localparam int DIV_CNT_W = $clog2(DIV_STEPS + 1);
    localparam int SQ_W      = 2 * (PREC + 2);
    logic [DIV_CNT_W-1:0]    iter_cnt;
    logic                    ds_sign;
    logic signed [EXP_W-1:0] ds_exp;
    logic [PREC+3:0]         div_rem;
    logic [PREC+3:0]         div_dvs;
    logic [PREC+2:0]         div_quo;
    logic [SQ_W-1:0]         sq_rad;
    logic [PREC+4:0]         sq_rem;
    logic [PREC+2:0]         sq_root;

    logic is_fma_op;
    logic is_div_op;
    logic is_sqrt_op;
    logic is_fcvt_w_op;
    logic is_fcvt_fw_op;
    logic is_fast_op;
    assign is_fma_op     = (op <= FOP_FNMADD);
    assign is_div_op     = (op == FOP_FDIV);
    assign is_sqrt_op    = (op == FOP_FSQRT);
    assign is_fcvt_w_op  = (op == FOP_FCVT_W || op == FOP_FCVT_WU);
    assign is_fcvt_fw_op = (op == FOP_FCVT_FW || op == FOP_FCVT_FWU);
    assign is_fast_op    = (op >= FOP_FSGNJ && op <= FOP_FCLASS);

    logic [FLEN-1:0] s1_a;
    logic [FLEN-1:0] s1_b;
    logic [FLEN-1:0] s1_c;
    logic s1_neg_p;
    logic s1_neg_c;
    always_comb begin
        s1_a     = in_a;
        s1_b     = in_b;
        s1_c     = in_c;
        s1_neg_p = 1'b0;
        s1_neg_c = 1'b0;
        case (op)
            FOP_FADD:   begin s1_b = FP_ONE; s1_c = in_b; end
            FOP_FSUB:   begin s1_b = FP_ONE; s1_c = in_b; s1_neg_c = 1'b1; end
            FOP_FMUL:   begin s1_c = make_zero(in_a[FLEN-1] ^ in_b[FLEN-1]); end
            FOP_FMADD:  begin end
            FOP_FMSUB:  begin s1_neg_c = 1'b1; end
            FOP_FNMSUB: begin s1_neg_p = 1'b1; end
            FOP_FNMADD: begin s1_neg_p = 1'b1; s1_neg_c = 1'b1; end
            default:    begin end
        endcase
    end

    unpacked_t fp_one_u;
    assign fp_one_u = '{sign: 1'b0, exp: '0, sig: {1'b1, {MW{1'b0}}}, is_zero: 1'b0, is_sub: 1'b0, is_inf: 1'b0, is_nan: 1'b0, is_snan: 1'b0, is_qnan: 1'b0};
    unpacked_t fp_zero_u;
    assign fp_zero_u = '{sign: (in_a[FLEN-1] ^ in_b[FLEN-1]), exp: '0, sig: '0, is_zero: 1'b1, is_sub: 1'b0, is_inf: 1'b0, is_nan: 1'b0, is_snan: 1'b0, is_qnan: 1'b0};
    unpacked_t s1_ua;
    unpacked_t s1_ub;
    unpacked_t s1_uc;
    assign s1_ua = ua_c;
    assign s1_ub = (op == FOP_FADD || op == FOP_FSUB) ? fp_one_u : ub_c;
    assign s1_uc = (op == FOP_FADD || op == FOP_FSUB) ? ub_c
                 : (op == FOP_FMUL) ? fp_zero_u
                 : uc_c;
    logic s1_sp;
    logic s1_sc;
    assign s1_sp = s1_ua.sign ^ s1_ub.sign ^ s1_neg_p;
    assign s1_sc = s1_uc.sign ^ s1_neg_c;
    logic [2*PREC-1:0] s1_prod;
    assign s1_prod = s1_ua.sig * s1_ub.sig;

    // Fast alignment combinational (used only when COMPACT=0)
    logic signed [EXP_W-1:0] sh_ea_fast;
    logic [BIG_W-1:0] sh_p_fast;
    logic [BIG_W-1:0] sh_c_fast;
    logic sh_pst_fast;
    logic sh_cst_fast;
    generate
        if (!COMPACT) begin : gen_fast_shift
            always_comb begin
                logic c_dom;
                logic [BIG_W-1:0] sh_src;
                logic signed [EXP_W-1:0] sh_amt;
                logic [BIG_W:0] sh_res;

                sh_ea_fast  = '0;
                sh_p_fast   = '0;
                sh_c_fast   = '0;
                sh_pst_fast = 1'b0;
                sh_cst_fast = 1'b0;
                sh_src      = '0;
                sh_amt      = '0;
                sh_res      = '0;
                c_dom       = !fma_c_zero_r && (fma_ce_r > (fma_pe_r + $signed(EXP_W'(2))));

                if (c_dom) begin
                    sh_ea_fast  = fma_ce_r;
                    sh_src      = {fma_psig_r, {(BIG_W - 2 * PREC){1'b0}}};
                    sh_amt      = fma_ce_r - (fma_pe_r + $signed(EXP_W'(1)));
                    sh_res      = rshift_sticky(sh_src, sh_amt);
                    sh_p_fast   = sh_res[BIG_W:1];
                    sh_pst_fast = sh_res[0];
                    sh_c_fast   = {fma_csig_r, {(BIG_W - PREC){1'b0}}};
                    sh_cst_fast = 1'b0;
                end
                else begin
                    sh_ea_fast  = fma_pe_r + $signed(EXP_W'(3));
                    sh_p_fast   = {2'b00, fma_psig_r, {(BIG_W - 2 * PREC - 2){1'b0}}};
                    sh_pst_fast = 1'b0;
                    if (fma_c_zero_r) begin
                        sh_c_fast   = '0;
                        sh_cst_fast = 1'b0;
                    end
                    else begin
                        sh_src      = {fma_csig_r, {(BIG_W - PREC){1'b0}}};
                        sh_amt      = sh_ea_fast - fma_ce_r;
                        sh_res      = rshift_sticky(sh_src, sh_amt);
                        sh_c_fast   = sh_res[BIG_W:1];
                        sh_cst_fast = sh_res[0];
                    end
                end
            end
        end
        else begin : gen_no_fast_shift
            assign sh_ea_fast  = '0;
            assign sh_p_fast   = '0;
            assign sh_c_fast   = '0;
            assign sh_pst_fast = 1'b0;
            assign sh_cst_fast = 1'b0;
        end
    endgenerate

    // Dedicated combinational fast path strictly for 1-cycle non-rounding ops
    // (FSGNJ/N/X, FMIN/MAX, FEQ/FLT/FLE, FCLASS), isolated from FCVT_W shifters.
    logic [FLEN-1:0] tiny_fp_w;
    logic [31:0]     tiny_int_w;
    logic [4:0]      tiny_flags_w;

    always_comb begin : tiny_ops
        logic is_max, a_lt_b, eq_mag, eq_cmp, lt_cmp;
        logic [9:0] cls;

        tiny_fp_w    = FP_ZERO;
        tiny_int_w   = 32'd0;
        tiny_flags_w = 5'd0;
        is_max       = 1'b0;
        a_lt_b       = 1'b0;
        eq_mag       = 1'b0;
        eq_cmp       = 1'b0;
        lt_cmp       = 1'b0;
        cls          = 10'd0;

        case (op)
            FOP_FSGNJ:  tiny_fp_w = {in_b[FLEN-1], in_a[FLEN-2:0]};
            FOP_FSGNJN: tiny_fp_w = {~in_b[FLEN-1], in_a[FLEN-2:0]};
            FOP_FSGNJX: tiny_fp_w = {in_a[FLEN-1] ^ in_b[FLEN-1], in_a[FLEN-2:0]};

            FOP_FMIN, FOP_FMAX: begin
                is_max       = (op == FOP_FMAX);
                tiny_flags_w = {ua_c.is_snan || ub_c.is_snan, 4'b0};
                if (ua_c.is_nan && ub_c.is_nan) begin
                    tiny_fp_w = QNAN;
                end
                else if (ua_c.is_nan) begin
                    tiny_fp_w = in_b;
                end
                else if (ub_c.is_nan) begin
                    tiny_fp_w = in_a;
                end
                else if (ua_c.is_zero && ub_c.is_zero) begin
                    tiny_fp_w = is_max ? ((ua_c.sign && ub_c.sign) ? in_a : make_zero(1'b0))
                                       : ((ua_c.sign || ub_c.sign) ? make_zero(1'b1) : in_a);
                end
                else begin
                    eq_mag = (in_a[FLEN-2:0] == in_b[FLEN-2:0]);
                    if (ua_c.sign != ub_c.sign) begin
                        a_lt_b = ua_c.sign;
                    end
                    else if (ua_c.sign) begin
                        a_lt_b = !eq_mag && (in_a[FLEN-2:0] > in_b[FLEN-2:0]);
                    end
                    else begin
                        a_lt_b = in_a[FLEN-2:0] < in_b[FLEN-2:0];
                    end
                    tiny_fp_w = (is_max ? !a_lt_b : a_lt_b) ? in_a : in_b;
                end
            end

            FOP_FEQ: begin
                if (ua_c.is_nan || ub_c.is_nan) begin
                    tiny_int_w   = 32'd0;
                    tiny_flags_w = {ua_c.is_snan || ub_c.is_snan, 4'b0};
                end
                else begin
                    tiny_int_w = {31'd0, (ua_c.is_zero && ub_c.is_zero) || (in_a == in_b)};
                end
            end

            FOP_FLT, FOP_FLE: begin
                if (ua_c.is_nan || ub_c.is_nan) begin
                    tiny_int_w   = 32'd0;
                    tiny_flags_w = 5'b10000;
                end
                else begin
                    eq_cmp = (ua_c.is_zero && ub_c.is_zero) || (in_a == in_b);
                    if (ua_c.sign != ub_c.sign) begin
                        lt_cmp = ua_c.sign && !(ua_c.is_zero && ub_c.is_zero);
                    end
                    else if (ua_c.sign) begin
                        lt_cmp = in_a[FLEN-2:0] > in_b[FLEN-2:0];
                    end
                    else begin
                        lt_cmp = in_a[FLEN-2:0] < in_b[FLEN-2:0];
                    end
                    tiny_int_w = {31'd0, (op == FOP_FLE) ? (lt_cmp || eq_cmp) : lt_cmp};
                end
            end

            FOP_FCLASS: begin
                cls[0] = ua_c.is_inf  &&  ua_c.sign;
                cls[1] = !ua_c.is_inf && !ua_c.is_nan && !ua_c.is_zero && !ua_c.is_sub &&  ua_c.sign;
                cls[2] = ua_c.is_sub  &&  ua_c.sign;
                cls[3] = ua_c.is_zero &&  ua_c.sign;
                cls[4] = ua_c.is_zero && !ua_c.sign;
                cls[5] = ua_c.is_sub  && !ua_c.sign;
                cls[6] = !ua_c.is_inf && !ua_c.is_nan && !ua_c.is_zero && !ua_c.is_sub && !ua_c.sign;
                cls[7] = ua_c.is_inf  && !ua_c.sign;
                cls[8] = ua_c.is_snan;
                cls[9] = ua_c.is_qnan;
                tiny_int_w = {22'd0, cls};
            end

            default: begin
            end
        endcase
    end

    // Register tiny ops (FSGNJ..FCLASS) through S_IDLE to keep the FPU off
    // the EX->exmem_boundary combinational critical path.
    assign tiny_ok    = 1'b0;
    assign tiny_fp    = tiny_fp_w;
    assign tiny_int   = tiny_int_w;
    assign tiny_flags = tiny_flags_w;

    // Stage S_FMA_ADD combinational (always fed from registered S_FMA_SHIFT outputs).
    logic [BIG_W-1:0] add_p_in;
    logic [BIG_W-1:0] add_c_in;
    logic             add_pst_in;
    logic             add_cst_in;
    logic             add_sp_in;
    logic             add_sc_in;
    logic signed [EXP_W-1:0] add_ea_in;
    assign add_p_in   = sh_p_r;
    assign add_c_in   = sh_c_r;
    assign add_pst_in = sh_pst_r;
    assign add_cst_in = sh_cst_r;
    assign add_sp_in  = sh_sp_r;
    assign add_sc_in  = sh_sc_r;
    assign add_ea_in  = sh_ea_r;

    logic [BIG_W:0]   add_val_n;
    logic             add_eff_sub;
    logic             add_carry_n;
    logic             add_zero_n;
    logic             add_sign_n;
    logic             add_st_n;
    logic [BIG_W+1:0] diff_full_w;
    logic [BIG_W+1:0] diff_rev_w;
    assign add_eff_sub = (add_sp_in != add_sc_in);
    assign diff_full_w = {1'b0, add_p_in, add_pst_in} - {1'b0, add_c_in, add_cst_in};
    assign diff_rev_w  = {1'b0, add_c_in, add_cst_in} - {1'b0, add_p_in, add_pst_in};
    always_comb begin
        logic [BIG_W:0] sum_full;
        sum_full    = {1'b0, add_p_in} + {1'b0, add_c_in};
        add_val_n   = '0;
        add_carry_n = 1'b0;
        add_zero_n  = 1'b0;
        add_sign_n  = add_sp_in;
        add_st_n    = add_pst_in | add_cst_in;

        if (!add_eff_sub) begin
            add_val_n   = sum_full;
            add_carry_n = sum_full[BIG_W];
            add_sign_n  = add_sp_in;
        end
        else begin
            if (add_p_in == add_c_in && add_pst_in == add_cst_in) begin
                add_zero_n = 1'b1;
                add_sign_n = (rm_r == RM_RDN);
                add_st_n   = 1'b0;
            end
            else if (diff_full_w[BIG_W+1]) begin
                add_val_n  = {1'b0, diff_rev_w[BIG_W:1]};
                add_sign_n = add_sc_in;
            end
            else begin
                add_val_n  = {1'b0, diff_full_w[BIG_W:1]};
                add_sign_n = add_sp_in;
            end
        end
    end

    // Fast normalize combinational (used only when COMPACT=0)
    logic                    nm_zero_fast;
    logic                    nm_sign_fast;
    logic                    nm_st_fast;
    logic signed [EXP_W-1:0] nm_exp_fast;
    logic [PREC+1:0]         nm_sig_fast;
    generate
        if (!COMPACT) begin : gen_fast_norm
            always_comb begin
                logic [BIG_W:0]   mag_full;
                logic [BIG_W-1:0] mag;
                logic [BIG_W-1:0] shifted_top;
                logic [BIG_W-1:0] norm_mag;
                logic [LZC_BIG_W-1:0] lz;

                nm_zero_fast = add_zero_r;
                nm_sign_fast = add_sign_r;
                nm_exp_fast  = add_ea_r;
                nm_sig_fast  = '0;
                nm_st_fast   = 1'b0;
                mag_full     = '0;
                mag          = '0;
                shifted_top  = '0;
                norm_mag     = '0;
                lz           = '0;

                if (!add_zero_r) begin
                    if (add_carry_r) begin
                        shifted_top = add_sum_r[BIG_W:1];
                        nm_exp_fast = add_ea_r + $signed(EXP_W'(1));
                        nm_sig_fast = shifted_top[BIG_M -: (PREC + 2)];
                        nm_st_fast  = add_st_r | add_sum_r[0] | (|shifted_top[BIG_W - PREC - 3 : 0]);
                    end
                    else begin
                        if (add_neg_r) begin
                            mag_full = add_sum_r + {{BIG_W{1'b0}}, 1'b1};
                            mag      = mag_full[BIG_W:1];
                        end
                        else begin
                            mag = add_sum_r[BIG_W-1:0];
                        end
                        lz          = fast_lzc(mag);
                        norm_mag    = mag << lz;
                        nm_exp_fast = add_ea_r - $signed({{(EXP_W - LZC_BIG_W){1'b0}}, lz});
                        nm_sig_fast = norm_mag[BIG_M -: (PREC + 2)];
                        nm_st_fast  = add_st_r | (|norm_mag[BIG_W - PREC - 3 : 0]);
                    end
                end
            end
        end
        else begin : gen_no_fast_norm
            assign nm_zero_fast = 1'b0;
            assign nm_sign_fast = 1'b0;
            assign nm_exp_fast  = '0;
            assign nm_sig_fast  = '0;
            assign nm_st_fast   = 1'b0;
        end
    endgenerate

    // Single shared normal rounding instance for S_ROUND
    round_out_t rnd_norm_ro;
    assign rnd_norm_ro = round_pack_norm(rnd_sign_r, rnd_exp_r, rnd_sig_r[PREC+2:1], rnd_sig_r[0], rm_r);

    // Tininess-after-rounding helper for subnormal S_ROUND entry
    logic                    rnd_inc_unb_w;
    logic [PREC:0]           rnd_unb_sum_w;
    logic signed [EXP_W-1:0] rnd_unb_exp_w;
    assign rnd_inc_unb_w = round_inc(rnd_sign_r, rnd_sig_r[3], rnd_sig_r[2], rnd_sig_r[1], rnd_sig_r[0], rm_r);
    assign rnd_unb_sum_w = {1'b0, rnd_sig_r[PREC+2:3]} + {{PREC{1'b0}}, rnd_inc_unb_w};
    assign rnd_unb_exp_w = rnd_exp_r + (rnd_unb_sum_w[PREC] ? EXP_W'(1) : EXP_W'(0));

    // Subnormal iterative shift step (8 bits per cycle or final 0..7)
    logic signed [EXP_W-1:0] sub_rem_shift;
    logic [PREC+2:0]         sub_next_val;
    logic                    sub_next_st;
    assign sub_rem_shift = $signed(EXP_W'(EMIN)) - rnd_exp_r;
    always_comb begin
        logic [2:0] sm;
        logic [PREC+2:0] sv;
        logic ss;
        sm = sub_rem_shift[2:0];
        sv = rnd_sig_r;
        ss = rnd_st_r;
        if (sub_rem_shift >= $signed(EXP_W'(PREC + 3))) begin
            sub_next_val = '0;
            sub_next_st  = rnd_st_r | (|rnd_sig_r);
        end
        else if (sub_rem_shift >= $signed(EXP_W'(8))) begin
            sub_next_val = rnd_sig_r >> 8;
            sub_next_st  = rnd_st_r | (|rnd_sig_r[7:0]);
        end
        else begin
            if (sm[2]) begin ss = ss | (|sv[3:0]); sv = sv >> 4; end
            if (sm[1]) begin ss = ss | (|sv[1:0]); sv = sv >> 2; end
            if (sm[0]) begin ss = ss | sv[0];      sv = sv >> 1; end
            sub_next_val = sv;
            sub_next_st  = ss;
        end
    end

    // DIV / SQRT combinational step
    logic div_qbit;
    logic [PREC+3:0] div_rem_next;
    assign div_qbit     = (div_rem >= div_dvs);
    assign div_rem_next = div_qbit ? (div_rem - div_dvs) : div_rem;

    logic [PREC+4:0] sq_cur_rem;
    logic [PREC+4:0] sq_trial;
    logic [PREC+4:0] sq_rem_next;
    logic sq_qbit;
    assign sq_cur_rem  = {sq_rem[PREC+2:0], sq_rad[SQ_W-1 : SQ_W-2]};
    assign sq_trial    = {sq_root, 2'b01};
    assign sq_qbit     = (sq_cur_rem >= sq_trial);
    assign sq_rem_next = sq_qbit ? (sq_cur_rem - sq_trial) : sq_cur_rem;

    assign busy = (state != S_IDLE);

    // COMPACT 16-bit right shift helper for S_FMA_SHIFT
    logic [BIG_W-1:0] c_rsh_val;
    logic             c_rsh_st;
    always_comb begin
        logic [3:0] sm;
        logic [BIG_W-1:0] v;
        logic st;
        sm = sh_amt_r[3:0];
        v  = sh_val_r;
        st = sh_st_r;
        if (sh_amt_r >= $signed(EXP_W'(BIG_W))) begin
            c_rsh_val = '0;
            c_rsh_st  = st | (|v);
        end
        else if (sh_amt_r >= $signed(EXP_W'(16))) begin
            c_rsh_val = v >> 16;
            c_rsh_st  = st | (|v[15:0]);
        end
        else begin
            if (sm[3]) begin st = st | (|v[7:0]); v = v >> 8; end
            if (sm[2]) begin st = st | (|v[3:0]); v = v >> 4; end
            if (sm[1]) begin st = st | (|v[1:0]); v = v >> 2; end
            if (sm[0]) begin st = st | v[0];      v = v >> 1; end
            c_rsh_val = v;
            c_rsh_st  = st;
        end
    end

    // COMPACT 16-bit left shift helper for S_FMA_NORM
    logic [3:0] c_norm_lz;
    assign c_norm_lz = lzc16(norm_mag_r[BIG_M -: 16]);
    logic [BIG_W-1:0] c_norm_shifted;
    assign c_norm_shifted = norm_mag_r << c_norm_lz;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state               <= S_IDLE;
            rm_r                <= '0;
            cvtw_uns_r          <= 1'b0;
            cvtw_sign_r         <= 1'b0;
            cvtw_exp_r          <= '0;
            cvtw_sig_r          <= '0;
            cvtw_nan_r          <= 1'b0;
            cvtw_inf_r          <= 1'b0;
            cvtw_zero_r         <= 1'b0;
            cvtw_ext_r          <= '0;
            cvtw_st_r           <= 1'b0;
            cvtfw_uns_r         <= 1'b0;
            cvtfw_in_r          <= '0;
            mul_a_r             <= '0;
            mul_b_r             <= '0;
            mul_pp0_r           <= '0;
            mul_pp1_r           <= '0;
            mul_pp2_r           <= '0;
            mul_pp3_r           <= '0;
            ds_ua_r             <= '0;
            ds_ub_r             <= '0;
            done                <= 1'b0;
            fp_out              <= '0;
            int_out             <= '0;
            fflags              <= '0;
            fma_special_r       <= 1'b0;
            fma_is_mul_r        <= 1'b0;
            fma_special_val_r   <= '0;
            fma_special_flags_r <= '0;
            fma_sp_r            <= 1'b0;
            fma_sc_r            <= 1'b0;
            fma_c_zero_r        <= 1'b0;
            fma_p_zero_r        <= 1'b0;
            fma_pe_r            <= '0;
            fma_ce_r            <= '0;
            fma_psig_r          <= '0;
            fma_csig_r          <= '0;
            sh_init_r           <= 1'b0;
            sh_c_dom_r          <= 1'b0;
            sh_val_r            <= '0;
            sh_fix_r            <= '0;
            sh_st_r             <= 1'b0;
            sh_amt_r            <= '0;
            sh_sp_r             <= 1'b0;
            sh_sc_r             <= 1'b0;
            sh_ea_r             <= '0;
            sh_p_r              <= '0;
            sh_c_r              <= '0;
            sh_pst_r            <= 1'b0;
            sh_cst_r            <= 1'b0;
            add_zero_r          <= 1'b0;
            add_carry_r         <= 1'b0;
            add_neg_r           <= 1'b0;
            add_sign_r          <= 1'b0;
            add_st_r            <= 1'b0;
            add_ea_r            <= '0;
            add_sum_r           <= '0;
            norm_init_r         <= 1'b0;
            norm_mag_r          <= '0;
            f32_lz_r            <= '0;
            rnd_zero_r          <= 1'b0;
            rnd_sign_r          <= 1'b0;
            rnd_st_r            <= 1'b0;
            rnd_sub_active_r    <= 1'b0;
            rnd_tiny_r          <= 1'b0;
            rnd_exp_r           <= '0;
            rnd_sig_r           <= '0;
            iter_cnt            <= '0;
            ds_sign             <= 1'b0;
            ds_exp              <= '0;
            div_rem             <= '0;
            div_dvs             <= '0;
            div_quo             <= '0;
            sq_rad              <= '0;
            sq_rem              <= '0;
            sq_root             <= '0;
        end
        else if (kill) begin
            state            <= S_IDLE;
            done             <= 1'b0;
            rnd_sub_active_r <= 1'b0;
        end
        else begin
            done <= 1'b0;
            case (state)
                S_IDLE: begin
                    if (start) begin
                        rm_r <= rm;
                        if (is_fast_op) begin
                            done    <= 1'b1;
                            fp_out  <= tiny_fp_w;
                            int_out <= tiny_int_w;
                            fflags  <= tiny_flags_w;
                        end
                        else if (is_fcvt_w_op) begin
                            cvtw_uns_r  <= (op == FOP_FCVT_WU);
                            cvtw_sign_r <= ua_c.sign;
                            cvtw_exp_r  <= ua_c.exp;
                            cvtw_sig_r  <= ua_c.sig;
                            cvtw_nan_r  <= ua_c.is_nan;
                            cvtw_inf_r  <= ua_c.is_inf;
                            cvtw_zero_r <= ua_c.is_zero;
                            state       <= S_CVT_W1;
                        end
                        else if (is_fcvt_fw_op) begin
                            cvtfw_uns_r <= (op == FOP_FCVT_FWU);
                            cvtfw_in_r  <= in_int;
                            state       <= S_CVT_FW;
                        end
                        else if (is_fma_op) begin
                            fma_special_r       <= 1'b0;
            fma_is_mul_r        <= 1'b0;
                            fma_special_val_r   <= QNAN;
                            fma_special_flags_r <= 5'd0;
                            if (s1_ua.is_snan || s1_ub.is_snan || s1_uc.is_snan) begin
                                fma_special_r       <= 1'b1;
                                fma_special_val_r   <= QNAN;
                                fma_special_flags_r <= 5'b10000;
                            end
                            else if ((s1_ua.is_inf && s1_ub.is_zero) || (s1_ua.is_zero && s1_ub.is_inf)) begin
                                fma_special_r       <= 1'b1;
                                fma_special_val_r   <= QNAN;
                                fma_special_flags_r <= 5'b10000;
                            end
                            else if (s1_ua.is_nan || s1_ub.is_nan || s1_uc.is_nan) begin
                                fma_special_r       <= 1'b1;
                                fma_special_val_r   <= QNAN;
                                fma_special_flags_r <= 5'd0;
                            end
                            else if (s1_ua.is_inf || s1_ub.is_inf) begin
                                fma_special_r <= 1'b1;
                                if (s1_uc.is_inf && (s1_sp != s1_sc)) begin
                                    fma_special_val_r   <= QNAN;
                                    fma_special_flags_r <= 5'b10000;
                                end
                                else begin
                                    fma_special_val_r   <= make_inf(s1_sp);
                                    fma_special_flags_r <= 5'd0;
                                end
                            end
                            else if (s1_uc.is_inf) begin
                                fma_special_r       <= 1'b1;
                                fma_special_val_r   <= make_inf(s1_sc);
                                fma_special_flags_r <= 5'd0;
                            end
                            fma_sp_r     <= s1_sp;
                            fma_sc_r     <= s1_sc;
                            fma_is_mul_r <= (op == FOP_FMUL);
                            fma_p_zero_r <= s1_ua.is_zero || s1_ub.is_zero;
                            fma_c_zero_r <= s1_uc.is_zero;
                            fma_pe_r     <= s1_ua.exp + s1_ub.exp;
                            fma_ce_r     <= s1_uc.exp;
                            fma_csig_r   <= s1_uc.sig;
                            if (op == FOP_FADD || op == FOP_FSUB) begin
                                // s1_ub is 1.0 (exp=0, sig=2^(PREC-1)), so skip S_FMA_MUL.
                                fma_psig_r <= {1'b0, s1_ua.sig, {(PREC - 1){1'b0}}};
                                sh_init_r  <= 1'b1;
                                state      <= S_FMA_SHIFT;
                            end
                            else begin
                                mul_a_r <= s1_ua.sig;
                                mul_b_r <= s1_ub.sig;
                                state   <= S_FMA_MUL;
                            end
                        end
                        else if (is_div_op) begin
                            ds_ua_r <= ua_c;
                            ds_ub_r <= ub_c;
                            state   <= S_DIV_INIT;
                        end
                        else if (is_sqrt_op) begin
                            ds_ua_r <= ua_c;
                            state   <= S_SQRT_INIT;
                        end
                    end
                end

                S_DIV_INIT: begin
                    if (ds_ua_r.is_snan || ds_ub_r.is_snan) begin
                        done <= 1'b1; fp_out <= QNAN; fflags <= 5'b10000; state <= S_IDLE;
                    end
                    else if (ds_ua_r.is_nan || ds_ub_r.is_nan) begin
                        done <= 1'b1; fp_out <= QNAN; fflags <= 5'd0; state <= S_IDLE;
                    end
                    else if ((ds_ua_r.is_inf && ds_ub_r.is_inf) || (ds_ua_r.is_zero && ds_ub_r.is_zero)) begin
                        done <= 1'b1; fp_out <= QNAN; fflags <= 5'b10000; state <= S_IDLE;
                    end
                    else if (ds_ua_r.is_inf) begin
                        done <= 1'b1; fp_out <= make_inf(ds_ua_r.sign ^ ds_ub_r.sign); fflags <= 5'd0; state <= S_IDLE;
                    end
                    else if (ds_ub_r.is_zero) begin
                        done <= 1'b1; fp_out <= make_inf(ds_ua_r.sign ^ ds_ub_r.sign); fflags <= 5'b01000; state <= S_IDLE;
                    end
                    else if (ds_ua_r.is_zero || ds_ub_r.is_inf) begin
                        done <= 1'b1; fp_out <= make_zero(ds_ua_r.sign ^ ds_ub_r.sign); fflags <= 5'd0; state <= S_IDLE;
                    end
                    else begin
                        ds_sign <= ds_ua_r.sign ^ ds_ub_r.sign;
                        if (ds_ua_r.sig >= ds_ub_r.sig) begin
                            div_rem <= {4'b0, ds_ua_r.sig};
                            ds_exp  <= ds_ua_r.exp - ds_ub_r.exp;
                        end
                        else begin
                            div_rem <= {3'b0, ds_ua_r.sig, 1'b0};
                            ds_exp  <= ds_ua_r.exp - ds_ub_r.exp - $signed(EXP_W'(1));
                        end
                        div_dvs  <= {4'b0, ds_ub_r.sig};
                        div_quo  <= '0;
                        iter_cnt <= DIV_CNT_W'(DIV_STEPS);
                        state    <= S_DIV;
                    end
                end

                S_SQRT_INIT: begin
                    if (ds_ua_r.is_snan) begin
                        done <= 1'b1; fp_out <= QNAN; fflags <= 5'b10000; state <= S_IDLE;
                    end
                    else if (ds_ua_r.is_nan) begin
                        done <= 1'b1; fp_out <= QNAN; fflags <= 5'd0; state <= S_IDLE;
                    end
                    else if (ds_ua_r.is_zero) begin
                        done <= 1'b1; fp_out <= make_zero(ds_ua_r.sign); fflags <= 5'd0; state <= S_IDLE;
                    end
                    else if (ds_ua_r.sign) begin
                        done <= 1'b1; fp_out <= QNAN; fflags <= 5'b10000; state <= S_IDLE;
                    end
                    else if (ds_ua_r.is_inf) begin
                        done <= 1'b1; fp_out <= make_inf(1'b0); fflags <= 5'd0; state <= S_IDLE;
                    end
                    else begin
                        if (ds_ua_r.exp[0]) begin
                            sq_rad <= {ds_ua_r.sig, {(SQ_W - PREC){1'b0}}};
                            ds_exp <= (ds_ua_r.exp - $signed(EXP_W'(1))) >>> 1;
                        end
                        else begin
                            sq_rad <= {1'b0, ds_ua_r.sig, {(SQ_W - PREC - 1){1'b0}}};
                            ds_exp <= ds_ua_r.exp >>> 1;
                        end
                        sq_rem   <= '0;
                        sq_root  <= '0;
                        iter_cnt <= DIV_CNT_W'(DIV_STEPS);
                        state    <= S_SQRT;
                    end
                end

                S_FMA_MUL: begin
                    if (COMPACT) begin
                        mul_pp0_r <= mul_a_r[MLO_W-1:0]     * mul_b_r[MLO_W-1:0];
                        mul_pp1_r <= mul_a_r[PREC-1:MLO_W]  * mul_b_r[MLO_W-1:0];
                        mul_pp2_r <= mul_a_r[MLO_W-1:0]     * mul_b_r[PREC-1:MLO_W];
                        mul_pp3_r <= mul_a_r[PREC-1:MLO_W]  * mul_b_r[PREC-1:MLO_W];
                        state     <= S_FMA_MUL2;
                    end
                    else begin
                        fma_psig_r <= mul_a_r * mul_b_r;
                        sh_init_r  <= 1'b1;
                        state      <= S_FMA_SHIFT;
                    end
                end

                S_FMA_MUL2: begin
                    fma_psig_r <= {mul_pp3_r, mul_pp0_r}
                                + ({{(2*PREC - (MHI_W + MLO_W) - MLO_W){1'b0}}, mul_pp1_r, {MLO_W{1'b0}}})
                                + ({{(2*PREC - (MLO_W + MHI_W) - MLO_W){1'b0}}, mul_pp2_r, {MLO_W{1'b0}}});
                    sh_init_r  <= 1'b1;
                    state      <= S_FMA_SHIFT;
                end

                S_CVT_W1: begin
                    if (cvtw_nan_r) begin
                        done    <= 1'b1;
                        int_out <= cvtw_uns_r ? 32'hFFFF_FFFF : 32'h7FFF_FFFF;
                        fflags  <= 5'b10000;
                        state   <= S_IDLE;
                    end
                    else if (cvtw_inf_r || cvtw_exp_r >= $signed(EXP_W'(32))) begin
                        done    <= 1'b1;
                        int_out <= cvtw_uns_r ? (cvtw_sign_r ? 32'h0000_0000 : 32'hFFFF_FFFF)
                                              : (cvtw_sign_r ? 32'h8000_0000 : 32'h7FFF_FFFF);
                        fflags  <= 5'b10000;
                        state   <= S_IDLE;
                    end
                    else if (cvtw_zero_r) begin
                        done    <= 1'b1;
                        int_out <= 32'd0;
                        fflags  <= 5'd0;
                        state   <= S_IDLE;
                    end
                    else begin
                        logic signed [EXP_W-1:0] target_msb_w;
                        logic signed [EXP_W-1:0] rshift_w;
                        logic [PREC-1:0] shifted_right_w;
                        logic [PREC-1:0] rmask_w;
                        if (cvtw_exp_r < $signed(EXP_W'(-2))) begin
                            cvtw_ext_r <= 64'd0;
                            cvtw_st_r  <= 1'b1;
                        end
                        else begin
                            target_msb_w = cvtw_exp_r + $signed(EXP_W'(2));
                            if (target_msb_w >= $signed(EXP_W'(PREC - 1))) begin
                                cvtw_ext_r <= 64'(cvtw_sig_r) << (target_msb_w - $signed(EXP_W'(PREC - 1)));
                                cvtw_st_r  <= 1'b0;
                            end
                            else begin
                                rshift_w        = $signed(EXP_W'(PREC - 1)) - target_msb_w;
                                shifted_right_w = cvtw_sig_r >> rshift_w;
                                rmask_w         = ({PREC{1'b1}} >> (PREC - rshift_w));
                                cvtw_ext_r      <= 64'(shifted_right_w);
                                cvtw_st_r       <= |(cvtw_sig_r & rmask_w);
                            end
                        end
                        state <= S_CVT_W2;
                    end
                end

                S_CVT_W2: begin
                    logic inc_w;
                    logic [33:0] mag_rnd_w;
                    logic inexact_w;
                    logic oob_w;
                    logic [31:0] res_w;
                    inc_w     = round_inc(cvtw_sign_r, cvtw_ext_r[2], cvtw_ext_r[1], cvtw_ext_r[0], cvtw_st_r, rm_r);
                    mag_rnd_w = cvtw_ext_r[35:2] + 34'(inc_w);
                    inexact_w = cvtw_ext_r[1] | cvtw_ext_r[0] | cvtw_st_r;
                    oob_w     = 1'b0;
                    if (cvtw_uns_r) begin
                        if (cvtw_sign_r && mag_rnd_w != 34'd0) begin
                            res_w = 32'h0000_0000;
                            oob_w = 1'b1;
                        end
                        else if (mag_rnd_w > 34'h0_FFFF_FFFF) begin
                            res_w = 32'hFFFF_FFFF;
                            oob_w = 1'b1;
                        end
                        else begin
                            res_w = mag_rnd_w[31:0];
                        end
                    end
                    else begin
                        if (cvtw_sign_r) begin
                            if (mag_rnd_w > 34'h0_8000_0000) begin
                                res_w = 32'h8000_0000;
                                oob_w = 1'b1;
                            end
                            else begin
                                res_w = 32'd0 - mag_rnd_w[31:0];
                            end
                        end
                        else begin
                            if (mag_rnd_w > 34'h0_7FFF_FFFF) begin
                                res_w = 32'h7FFF_FFFF;
                                oob_w = 1'b1;
                            end
                            else begin
                                res_w = mag_rnd_w[31:0];
                            end
                        end
                    end
                    done    <= 1'b1;
                    int_out <= res_w;
                    fflags  <= oob_w ? 5'b10000 : {4'b0, inexact_w};
                    state   <= S_IDLE;
                end

                S_CVT_FW: begin
                    logic s_fw;
                    logic [31:0] mag_fw;
                    logic [31:0] norm_fw;
                    logic [LZC_I_W-1:0] lz_fw;
                    s_fw   = !cvtfw_uns_r && cvtfw_in_r[31];
                    mag_fw = s_fw ? (32'd0 - cvtfw_in_r) : cvtfw_in_r;
                    lz_fw  = '0;
                    if (mag_fw == 32'd0) begin
                        done   <= 1'b1;
                        fp_out <= make_zero(1'b0);
                        fflags <= 5'd0;
                        state  <= S_IDLE;
                    end
                    else begin
                        for (int i = 0; i < 32; i++) begin
                            if (mag_fw[i]) begin
                                lz_fw = LZC_I_W'(31 - i);
                            end
                        end
                        norm_fw          = mag_fw << lz_fw;
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= s_fw;
                        rnd_exp_r        <= $signed(EXP_W'(31)) - $signed({{(EXP_W-LZC_I_W){1'b0}}, lz_fw});
                        if (PREC + 2 >= 32) begin
                            rnd_sig_r <= {(PREC+2)'(norm_fw) << (PREC + 2 - 32), 1'b0};
                        end
                        else begin
                            rnd_sig_r <= {(PREC+2)'(norm_fw >> (32 - (PREC + 2))),
                                          |(norm_fw & ((32'd1 << (32 - (PREC + 2))) - 32'd1))};
                        end
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                end

                S_FMA_SHIFT: begin
                    if (sh_init_r && fma_special_r) begin
                        done   <= 1'b1;
                        fp_out <= fma_special_val_r;
                        fflags <= fma_special_flags_r;
                        state  <= S_IDLE;
                    end
                    else if (sh_init_r && fma_p_zero_r && fma_c_zero_r) begin
                        rnd_zero_r       <= 1'b1;
                        rnd_sign_r       <= (fma_sp_r == fma_sc_r) ? fma_sp_r : (rm_r == RM_RDN);
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                    else if (sh_init_r && fma_p_zero_r) begin
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= fma_sc_r;
                        rnd_exp_r        <= fma_ce_r;
                        rnd_sig_r        <= {fma_csig_r, 3'b000};
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                    else if (sh_init_r && fma_is_mul_r && (fma_pe_r >= $signed(EXP_W'(EMIN)))) begin
                        // Normalized product skips alignment/add/LZC/norm straight to S_ROUND.
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= fma_sp_r;
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        if (fma_psig_r[2*PREC-1]) begin
                            rnd_exp_r <= fma_pe_r + $signed(EXP_W'(1));
                            rnd_sig_r <= {fma_psig_r[2*PREC-1 -: (PREC + 2)], |fma_psig_r[PREC-3 : 0]};
                        end
                        else begin
                            rnd_exp_r <= fma_pe_r;
                            rnd_sig_r <= {fma_psig_r[2*PREC-2 -: (PREC + 2)], |fma_psig_r[PREC-4 : 0]};
                        end
                        state <= S_ROUND;
                    end
                    else if (!COMPACT) begin
                        // Register barrel-shift result before S_FMA_ADD.
                        sh_sp_r  <= fma_sp_r;
                        sh_sc_r  <= fma_sc_r;
                        sh_ea_r  <= sh_ea_fast;
                        sh_p_r   <= sh_p_fast;
                        sh_c_r   <= sh_c_fast;
                        sh_pst_r <= sh_pst_fast;
                        sh_cst_r <= sh_cst_fast;
                        state    <= S_FMA_ADD;
                    end
                    else if (sh_init_r) begin
                        sh_init_r <= 1'b0;
                        sh_sp_r   <= fma_sp_r;
                        sh_sc_r   <= fma_sc_r;
                        sh_st_r   <= 1'b0;
                        if (!fma_c_zero_r && (fma_ce_r > (fma_pe_r + $signed(EXP_W'(2))))) begin
                            sh_c_dom_r <= 1'b1;
                            sh_ea_r    <= fma_ce_r;
                            sh_val_r   <= {fma_psig_r, {(BIG_W - 2 * PREC){1'b0}}};
                            sh_fix_r   <= {fma_csig_r, {(BIG_W - PREC){1'b0}}};
                            sh_amt_r   <= fma_ce_r - (fma_pe_r + $signed(EXP_W'(1)));
                        end
                        else begin
                            sh_c_dom_r <= 1'b0;
                            sh_ea_r    <= fma_pe_r + $signed(EXP_W'(3));
                            sh_fix_r   <= {2'b00, fma_psig_r, {(BIG_W - 2 * PREC - 2){1'b0}}};
                            if (fma_c_zero_r) begin
                                sh_val_r <= '0;
                                sh_amt_r <= '0;
                            end
                            else begin
                                sh_val_r <= {fma_csig_r, {(BIG_W - PREC){1'b0}}};
                                sh_amt_r <= (fma_pe_r + $signed(EXP_W'(3))) - fma_ce_r;
                            end
                        end
                    end
                    else begin
                        sh_val_r <= c_rsh_val;
                        sh_st_r  <= c_rsh_st;
                        if (sh_amt_r >= $signed(EXP_W'(BIG_W)) || sh_amt_r < $signed(EXP_W'(16))) begin
                            if (sh_c_dom_r) begin
                                sh_p_r   <= c_rsh_val;
                                sh_pst_r <= c_rsh_st;
                                sh_c_r   <= sh_fix_r;
                                sh_cst_r <= 1'b0;
                            end
                            else begin
                                sh_p_r   <= sh_fix_r;
                                sh_pst_r <= 1'b0;
                                sh_c_r   <= c_rsh_val;
                                sh_cst_r <= c_rsh_st;
                            end
                            state <= S_FMA_ADD;
                        end
                        else begin
                            sh_amt_r <= sh_amt_r - $signed(EXP_W'(16));
                        end
                    end
                end

                S_FMA_ADD: begin
                    add_zero_r  <= add_zero_n;
                    add_carry_r <= add_carry_n;
                    add_neg_r   <= 1'b0;
                    add_sign_r  <= add_sign_n;
                    add_st_r    <= add_st_n;
                    add_ea_r    <= sh_ea_r;
                    add_sum_r   <= add_val_n;
                    norm_init_r <= 1'b1;
                    state       <= (!COMPACT) ? S_FMA_LZC : S_FMA_NORM;
                end

                S_FMA_LZC: begin
                    if (add_zero_r) begin
                        done   <= 1'b1;
                        fp_out <= make_zero(add_sign_r);
                        fflags <= 5'd0;
                        state  <= S_IDLE;
                    end
                    else if (add_carry_r) begin
                        logic [BIG_W-1:0] top_v_l;
                        top_v_l          = add_sum_r[BIG_W:1];
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= add_sign_r;
                        rnd_exp_r        <= add_ea_r + $signed(EXP_W'(1));
                        rnd_sig_r        <= {top_v_l[BIG_M -: (PREC + 2)],
                                             add_st_r | add_sum_r[0] | (|top_v_l[BIG_W - PREC - 3 : 0])};
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                    else begin
                        norm_mag_r <= add_sum_r[BIG_W-1:0];
                        f32_lz_r   <= fast_lzc(add_sum_r[BIG_W-1:0]);
                        state      <= S_FMA_NORM;
                    end
                end

                S_FMA_NORM: begin
                    if (!COMPACT) begin
                        logic [BIG_W-1:0] shifted_f32;
                        shifted_f32      = norm_mag_r << f32_lz_r;
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= add_sign_r;
                        rnd_exp_r        <= add_ea_r - $signed({{(EXP_W - LZC_BIG_W){1'b0}}, f32_lz_r});
                        rnd_sig_r        <= {shifted_f32[BIG_M -: (PREC + 2)],
                                             add_st_r | (|shifted_f32[BIG_W - PREC - 3 : 0])};
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                    else if (add_zero_r) begin
                        rnd_zero_r       <= 1'b1;
                        rnd_sign_r       <= add_sign_r;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                    else if (add_carry_r) begin
                        logic [BIG_W-1:0] top_v;
                        top_v = add_sum_r[BIG_W:1];
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= add_sign_r;
                        rnd_exp_r        <= add_ea_r + $signed(EXP_W'(1));
                        rnd_sig_r        <= {top_v[BIG_M -: (PREC + 2)],
                                             add_st_r | add_sum_r[0] | (|top_v[BIG_W - PREC - 3 : 0])};
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                    else if (norm_init_r) begin
                        logic [BIG_W:0] mag_full;
                        norm_init_r <= 1'b0;
                        if (add_neg_r) begin
                            mag_full   = add_sum_r + {{BIG_W{1'b0}}, 1'b1};
                            norm_mag_r <= mag_full[BIG_W:1];
                        end
                        else begin
                            norm_mag_r <= add_sum_r[BIG_W-1:0];
                        end
                    end
                    else if (norm_mag_r[BIG_M -: 16] == 16'd0 && norm_mag_r != '0) begin
                        norm_mag_r <= norm_mag_r << 16;
                        add_ea_r   <= add_ea_r - $signed(EXP_W'(16));
                    end
                    else begin
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= add_sign_r;
                        rnd_exp_r        <= add_ea_r - $signed({{(EXP_W - 4){1'b0}}, c_norm_lz});
                        rnd_sig_r        <= {c_norm_shifted[BIG_M -: (PREC + 2)],
                                             add_st_r | (|c_norm_shifted[BIG_W - PREC - 3 : 0])};
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                end

                S_DIV: begin
                    div_quo <= {div_quo[PREC+1:0], div_qbit};
                    if (iter_cnt == DIV_CNT_W'(1)) begin
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= ds_sign;
                        rnd_exp_r        <= ds_exp;
                        rnd_sig_r        <= {div_quo[PREC:0], div_qbit, (div_rem_next != '0)};
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                    else begin
                        div_rem  <= div_rem_next << 1;
                        iter_cnt <= iter_cnt - 1'b1;
                    end
                end

                S_SQRT: begin
                    sq_rad  <= sq_rad << 2;
                    sq_rem  <= sq_rem_next;
                    sq_root <= {sq_root[PREC+1:0], sq_qbit};
                    if (iter_cnt == DIV_CNT_W'(1)) begin
                        rnd_zero_r       <= 1'b0;
                        rnd_sign_r       <= 1'b0;
                        rnd_exp_r        <= ds_exp;
                        rnd_sig_r        <= {sq_root[PREC:0], sq_qbit, (sq_rem_next != '0)};
                        rnd_st_r         <= 1'b0;
                        rnd_sub_active_r <= 1'b0;
                        state            <= S_ROUND;
                    end
                    else begin
                        iter_cnt <= iter_cnt - 1'b1;
                    end
                end

                S_ROUND: begin
                    if (rnd_zero_r) begin
                        done   <= 1'b1;
                        fp_out <= make_zero(rnd_sign_r);
                        fflags <= 5'd0;
                        state  <= S_IDLE;
                    end
                    else if (!rnd_sub_active_r && rnd_exp_r >= $signed(EXP_W'(EMIN))) begin
                        done   <= 1'b1;
                        fp_out <= rnd_norm_ro.val;
                        fflags <= rnd_norm_ro.flags;
                        state  <= S_IDLE;
                    end
                    else if (!rnd_sub_active_r) begin
                        // Latch tininess-after-rounding before subnormal shift
                        rnd_tiny_r       <= (rnd_unb_exp_w < $signed(EXP_W'(EMIN)));
                        rnd_sub_active_r <= 1'b1;
                        rnd_st_r         <= 1'b0;
                    end
                    else begin
                        rnd_sig_r <= sub_next_val;
                        rnd_st_r  <= sub_next_st;
                        if (sub_rem_shift >= $signed(EXP_W'(PREC + 3)) || sub_rem_shift < $signed(EXP_W'(8))) begin
                            logic final_st;
                            logic inc_sub;
                            logic [PREC:0] rounded_sub;
                            logic inexact_sub;
                            final_st    = sub_next_st | sub_next_val[0];
                            inc_sub     = round_inc(rnd_sign_r, sub_next_val[3], sub_next_val[2], sub_next_val[1], final_st, rm_r);
                            rounded_sub = {1'b0, sub_next_val[PREC+2:3]} + {{PREC{1'b0}}, inc_sub};
                            inexact_sub = sub_next_val[2] | sub_next_val[1] | final_st;
                            done        <= 1'b1;
                            fp_out      <= rounded_sub[PREC-1]
                                ? {rnd_sign_r, EW'(1), {MW{1'b0}}}
                                : {rnd_sign_r, {EW{1'b0}}, rounded_sub[MW-1:0]};
                            fflags      <= {3'b0, (rnd_tiny_r && inexact_sub), inexact_sub};
                            rnd_sub_active_r <= 1'b0;
                            state       <= S_IDLE;
                        end
                        else begin
                            rnd_exp_r <= rnd_exp_r + $signed(EXP_W'(8));
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end
endmodule
`endif
