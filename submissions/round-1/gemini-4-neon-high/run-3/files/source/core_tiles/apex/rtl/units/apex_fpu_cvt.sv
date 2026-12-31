`ifndef APEX_FPU_CVT_SV
`define APEX_FPU_CVT_SV
`include "core_uarch_pkg.vh"

// 4-cycle pipelined IEEE-754 floating-point converter:
//   FCVT.W.S/D, FCVT.WU.S/D, FCVT.S/D.W, FCVT.S/D.WU, FCVT.S.D, FCVT.D.S.
// Implements all five RISC-V rounding modes with tininess detected after rounding.
// Pipeline:
//   S0 -> S1:  Input register capture
//   S1 -> S1b: Unpack, special-case detection, balanced LZC / shift-amount calculation
//   S1b -> S2: Barrel shift (right sticky or left normalize)
//   S2 -> S3:  Rounding, overflow/underflow saturation, pack & NaN-box
module apex_fpu_cvt #(
    parameter int TAG_W = 8
) (
    input  logic                    clk,
    input  logic                    n_rst,
    input  logic                    flush,
    input  logic                    req_valid,
    input  core_uarch_pkg::fpu_op_t req_op,
    input  logic                    req_double,
    input  logic [2:0]              req_rm,     // resolved rounding mode 0..4
    input  logic [63:0]             req_fp_a,
    input  logic [31:0]             req_int_a,
    input  logic [TAG_W-1:0]        req_tag,
    output logic                    resp_valid,
    output logic                    resp_to_fp,
    output logic [63:0]             resp_fp_data,
    output logic [31:0]             resp_int_data,
    output logic [4:0]              resp_fflags,
    output logic [TAG_W-1:0]        resp_tag
);
    import core_uarch_pkg::*;

    typedef struct packed {
        logic               spec;
        logic               to_fp;
        logic [63:0]        spec_fp;
        logic [31:0]        spec_int;
        logic [4:0]         spec_flags;
        fpu_op_t            op;
        logic               dbl;
        logic [2:0]         rm;
        logic               sign;
        logic               is_unsigned;
        logic               is_sub;
        logic               unb_hits;
        logic               do_rsh;
        logic               do_lsh;
        logic [5:0]         sh_amt;
        logic [54:0]        sh_in;
        logic signed [12:0] exp;
        logic [32:0]        mag;
        logic               guard;
        logic               sticky;
    } cvt_s1b_t;

    // Intermediate packet between Stage 1b (barrel shift) and Stage 2 (round+pack).
    typedef struct packed {
        logic               spec;
        logic               to_fp;
        logic [63:0]        spec_fp;
        logic [31:0]        spec_int;
        logic [4:0]         spec_flags;
        fpu_op_t            op;
        logic               dbl;
        logic [2:0]         rm;
        logic               sign;
        logic               is_unsigned;
        logic               is_sub;
        logic               unb_hits;
        logic signed [12:0] exp;
        logic [32:0]        mag;     // 33-bit int_mag for W/WU.F, or 24-bit mant_s in [23:0]
        logic               guard;
        logic               sticky;
    } cvt_mid_t;

    typedef struct packed {
        logic        to_fp;
        logic [63:0] fp_data;
        logic [31:0] int_data;
        logic [4:0]  fflags;
    } cvt_res_t;

    function automatic logic [4:0] lzc32(input logic [31:0] v);
        logic [7:0] nz;
        logic [1:0] sub [8];
        logic [2:0] hi;
        for (int n = 0; n < 8; n++) begin
            logic [3:0] nib;
            nib    = v[31 - n*4 -: 4];
            nz[n]  = |nib;
            sub[n] = nib[3] ? 2'd0 : (nib[2] ? 2'd1 : (nib[1] ? 2'd2 : 2'd3));
        end
        hi = nz[0] ? 3'd0 : (nz[1] ? 3'd1 : (nz[2] ? 3'd2 : (nz[3] ? 3'd3 :
            (nz[4] ? 3'd4 : (nz[5] ? 3'd5 : (nz[6] ? 3'd6 : 3'd7))))));
        return {hi, sub[hi]};
    endfunction

    function automatic logic [4:0] lzc23(input logic [22:0] v);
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
        return {hi, sub[hi]};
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

    function automatic logic round_inc(
        input logic [2:0] rm,
        input logic       sign,
        input logic       lsb,
        input logic       guard,
        input logic       sticky
    );
        case (rm)
            3'd0:    return guard && (sticky || lsb);
            3'd1:    return 1'b0;
            3'd2:    return sign && (guard || sticky);
            3'd3:    return !sign && (guard || sticky);
            3'd4:    return guard;
            default: return 1'b0;
        endcase
    endfunction

    // Stage 1 -> Stage 1b: Unpack, detect specials, compute shift amounts / LZC.
    function automatic cvt_s1b_t eval_cvt_s1a(
        input fpu_op_t     op,
        input logic        dbl,
        input logic [2:0]  rm,
        input logic [63:0] fp_a,
        input logic [31:0] int_a
    );
        cvt_s1b_t m;
        m     = '0;
        m.op  = op;
        m.dbl = dbl;
        m.rm  = rm;

        case (op)
            FPU_FCVT_W_F, FPU_FCVT_WU_F: begin
                logic        is_unsigned;
                logic [31:0] sp;
                logic        sign;
                logic [10:0] exp_raw;
                logic [51:0] frac_raw;
                logic        is_nan;
                logic        is_inf;
                logic        is_zero;
                logic signed [12:0] exp_unbiased;
                logic [52:0] sig;

                is_unsigned   = (op == FPU_FCVT_WU_F);
                m.is_unsigned = is_unsigned;
                sp            = unbox_sp(fp_a);

                if (dbl) begin
                    sign         = fp_a[63];
                    exp_raw      = fp_a[62:52];
                    frac_raw     = fp_a[51:0];
                    is_nan       = (exp_raw == 11'h7ff) && (frac_raw != 52'd0);
                    is_inf       = (exp_raw == 11'h7ff) && (frac_raw == 52'd0);
                    is_zero      = (exp_raw == 11'd0) && (frac_raw == 52'd0);
                    exp_unbiased = (exp_raw == 11'd0) ? -13'sd1022 : ($signed({2'b0, exp_raw}) - 13'sd1023);
                    sig          = {(exp_raw != 11'd0), frac_raw};
                end
                else begin
                    sign         = sp[31];
                    exp_raw      = {3'b0, sp[30:23]};
                    frac_raw     = {sp[22:0], 29'b0};
                    is_nan       = (sp[30:23] == 8'hff) && (sp[22:0] != 23'd0);
                    is_inf       = (sp[30:23] == 8'hff) && (sp[22:0] == 23'd0);
                    is_zero      = (sp[30:23] == 8'd0) && (sp[22:0] == 23'd0);
                    exp_unbiased = (sp[30:23] == 8'd0) ? -13'sd126 : ($signed({5'b0, sp[30:23]}) - 13'sd127);
                    sig          = {(sp[30:23] != 8'd0), sp[22:0], 29'b0};
                end

                m.sign = sign;
                if (is_nan) begin
                    m.spec          = 1'b1;
                    m.spec_flags[4] = 1'b1;
                    m.spec_int      = is_unsigned ? 32'hffff_ffff : 32'h7fff_ffff;
                end
                else if (is_inf || exp_unbiased >= 13'sd32) begin
                    m.spec          = 1'b1;
                    m.spec_flags[4] = 1'b1;
                    if (is_unsigned) begin
                        m.spec_int = sign ? 32'h0000_0000 : 32'hffff_ffff;
                    end
                    else begin
                        m.spec_int = sign ? 32'h8000_0000 : 32'h7fff_ffff;
                    end
                end
                else if (is_zero) begin
                    m.spec     = 1'b1;
                    m.spec_int = 32'd0;
                end
                else if (exp_unbiased < -13'sd1) begin
                    m.mag    = 33'd0;
                    m.guard  = 1'b0;
                    m.sticky = (sig != 53'd0);
                end
                else if (exp_unbiased == -13'sd1) begin
                    m.mag    = 33'd0;
                    m.guard  = sig[52];
                    m.sticky = (sig[51:0] != 52'd0);
                end
                else begin
                    m.do_rsh = 1'b1;
                    // Single subtract: 52 - (exp_raw - bias) = (52 + bias) - exp_raw.
                    m.sh_amt = dbl ? 6'(11'd1075 - exp_raw) : 6'(11'd179 - exp_raw);
                    m.sh_in  = {sig, 2'b00};
                end
            end

            FPU_FCVT_F_W, FPU_FCVT_F_WU: begin
                logic        is_unsigned;
                logic        sign;
                logic [31:0] mag;
                logic [4:0]  lz;

                m.to_fp     = 1'b1;
                is_unsigned = (op == FPU_FCVT_F_WU);
                sign        = !is_unsigned && int_a[31];
                mag         = sign ? (~int_a + 32'd1) : int_a;
                m.sign      = sign;

                if (mag == 32'd0) begin
                    m.spec    = 1'b1;
                    m.spec_fp = dbl ? 64'd0 : box_sp(32'd0);
                end
                else begin
                    lz       = lzc32(mag);
                    m.do_lsh = 1'b1;
                    m.sh_amt = {1'b0, lz};
                    m.sh_in  = {23'd0, mag};
                    m.exp    = dbl ? (13'sd1054 - $signed({8'd0, lz}))
                                   : (13'sd158  - $signed({8'd0, lz}));
                end
            end

            FPU_FCVT_D_S: begin
                logic [31:0] sp;
                logic        sign;
                logic [7:0]  exp_s;
                logic [22:0] frac_s;
                logic [4:0]  lz;
                logic [10:0] exp_d;

                m.to_fp = 1'b1;
                sp      = unbox_sp(fp_a);
                sign    = sp[31];
                exp_s   = sp[30:23];
                frac_s  = sp[22:0];
                m.sign  = sign;

                if (exp_s == 8'hff) begin
                    m.spec = 1'b1;
                    if (frac_s != 23'd0) begin
                        m.spec_flags[4] = !frac_s[22];
                        m.spec_fp       = 64'h7ff8_0000_0000_0000;
                    end
                    else begin
                        m.spec_fp = {sign, 11'h7ff, 52'd0};
                    end
                end
                else if (exp_s == 8'd0) begin
                    if (frac_s == 23'd0) begin
                        m.spec    = 1'b1;
                        m.spec_fp = {sign, 63'd0};
                    end
                    else begin
                        lz       = lzc23(frac_s);
                        m.do_lsh = 1'b1;
                        m.sh_amt = {1'b0, lz} + 6'd1;
                        m.sh_in  = {32'd0, frac_s};
                        m.exp    = 13'sd896 - $signed({8'd0, lz});
                    end
                end
                else begin
                    m.spec    = 1'b1;
                    exp_d     = {3'd0, exp_s} + 11'd896;
                    m.spec_fp = {sign, exp_d, frac_s, 29'd0};
                end
            end

            FPU_FCVT_S_D: begin
                logic               sign;
                logic [10:0]        exp_d;
                logic [51:0]        frac_d;
                logic signed [12:0] exp_s_raw;
                logic [52:0]        sig_d;
                logic [12:0]        rsh_full;

                m.to_fp = 1'b1;
                sign    = fp_a[63];
                exp_d   = fp_a[62:52];
                frac_d  = fp_a[51:0];
                m.sign  = sign;

                if (exp_d == 11'h7ff) begin
                    m.spec = 1'b1;
                    if (frac_d != 52'd0) begin
                        m.spec_flags[4] = !frac_d[51];
                        m.spec_fp       = box_sp(32'h7fc0_0000);
                    end
                    else begin
                        m.spec_fp = box_sp({sign, 8'hff, 23'd0});
                    end
                end
                else if (exp_d == 11'd0 && frac_d == 52'd0) begin
                    m.spec    = 1'b1;
                    m.spec_fp = box_sp({sign, 31'd0});
                end
                else begin
                    exp_s_raw = $signed({2'b0, exp_d}) - 13'sd896;
                    sig_d     = {(exp_d != 11'd0), frac_d};
                    m.exp     = exp_s_raw;

                    if (exp_s_raw <= 13'sd0) begin
                        m.is_sub   = 1'b1;
                        m.unb_hits = (exp_s_raw == 13'sd0) && (&sig_d[52:29]) &&
                                     round_inc(rm, sign, 1'b1, sig_d[28], |sig_d[27:0]);
                        // Single subtract: 1 - (exp_d - 896) = 897 - exp_d.
                        rsh_full   = 13'sd897 - $signed({2'b0, exp_d});
                        if (rsh_full >= 13'sd26) begin
                            m.mag    = 33'd0;
                            m.guard  = 1'b0;
                            m.sticky = (sig_d != 53'd0);
                        end
                        else begin
                            m.do_rsh = 1'b1;
                            m.sh_amt = rsh_full[5:0];
                            m.sh_in  = {sig_d, 2'b00};
                        end
                    end
                    else begin
                        m.mag    = {9'd0, sig_d[52:29]};
                        m.guard  = sig_d[28];
                        m.sticky = |sig_d[27:0];
                    end
                end
            end

            default: begin
            end
        endcase
        return m;
    endfunction

    // Stage 1b -> Stage 2: Execute barrel shift & sticky reduction.
    function automatic cvt_mid_t eval_cvt_s1b(input cvt_s1b_t a);
        cvt_mid_t    m;
        logic [55:0] sh_res;
        logic [31:0] norm32;
        logic [22:0] norm23;

        m             = '0;
        m.spec        = a.spec;
        m.to_fp       = a.to_fp;
        m.spec_fp     = a.spec_fp;
        m.spec_int    = a.spec_int;
        m.spec_flags  = a.spec_flags;
        m.op          = a.op;
        m.dbl         = a.dbl;
        m.rm          = a.rm;
        m.sign        = a.sign;
        m.is_unsigned = a.is_unsigned;
        m.is_sub      = a.is_sub;
        m.unb_hits    = a.unb_hits;
        m.exp         = a.exp;
        m.mag         = a.mag;
        m.guard       = a.guard;
        m.sticky      = a.sticky;

        if (a.do_rsh) begin
            sh_res = rsh_sticky_55(a.sh_in, a.sh_amt);
            if (a.op == FPU_FCVT_S_D) begin
                m.mag    = {9'd0, sh_res[54:31]};
                m.guard  = sh_res[30];
                m.sticky = (|sh_res[29:0]) || sh_res[55];
            end
            else begin
                m.mag    = sh_res[34:2];
                m.guard  = sh_res[1];
                m.sticky = sh_res[0] || sh_res[55];
            end
        end
        else if (a.do_lsh) begin
            if (a.op == FPU_FCVT_D_S) begin
                norm23    = a.sh_in[22:0] << a.sh_amt[4:0];
                m.spec    = 1'b1;
                m.spec_fp = {a.sign, a.exp[10:0], norm23, 29'd0};
            end
            else begin
                norm32 = a.sh_in[31:0] << a.sh_amt[4:0];
                if (a.dbl) begin
                    m.spec    = 1'b1;
                    m.spec_fp = {a.sign, a.exp[10:0], norm32[30:0], 21'd0};
                end
                else begin
                    m.mag    = {9'd0, 1'b1, norm32[30:8]};
                    m.guard  = norm32[7];
                    m.sticky = |norm32[6:0];
                end
            end
        end
        return m;
    endfunction

    // Stage 2 -> Stage 3: Rounding, saturation/overflow, and packing.
    function automatic cvt_res_t eval_cvt_s2(input cvt_mid_t m);
        cvt_res_t r;
        logic               inc;
        logic               inexact;
        logic [33:0]        rounded_i;
        logic               overflow;
        logic [24:0]        rounded_s;
        logic signed [12:0] final_exp;
        logic               to_inf;

        r       = '0;
        r.to_fp = m.to_fp;

        if (m.spec) begin
            r.fp_data  = m.spec_fp;
            r.int_data = m.spec_int;
            r.fflags   = m.spec_flags;
            return r;
        end

        inc     = round_inc(m.rm, m.sign, m.mag[0], m.guard, m.sticky);
        inexact = m.guard || m.sticky;

        if (!m.to_fp) begin
            rounded_i = {1'b0, m.mag} + {33'd0, inc};
            overflow  = 1'b0;
            if (m.is_unsigned) begin
                if (m.sign) begin
                    if (rounded_i != 34'd0) begin
                        overflow   = 1'b1;
                        r.int_data = 32'h0000_0000;
                    end
                    else begin
                        r.int_data = 32'h0000_0000;
                    end
                end
                else if (rounded_i[33:32] != 2'b00) begin
                    overflow   = 1'b1;
                    r.int_data = 32'hffff_ffff;
                end
                else begin
                    r.int_data = rounded_i[31:0];
                end
            end
            else begin
                if (m.sign) begin
                    if (rounded_i > 34'h0_8000_0000) begin
                        overflow   = 1'b1;
                        r.int_data = 32'h8000_0000;
                    end
                    else begin
                        r.int_data = (~rounded_i[31:0]) + 32'd1;
                    end
                end
                else if (rounded_i > 34'h0_7fff_ffff) begin
                    overflow   = 1'b1;
                    r.int_data = 32'h7fff_ffff;
                end
                else begin
                    r.int_data = rounded_i[31:0];
                end
            end

            if (overflow) begin
                r.fflags[4] = 1'b1;
            end
            else begin
                r.fflags[0] = inexact;
            end
        end
        else begin
            rounded_s = {1'b0, m.mag[23:0]} + {24'd0, inc};
            if (m.is_sub) begin
                if (rounded_s[23]) begin
                    r.fp_data   = box_sp({m.sign, 8'd1, 23'd0});
                    r.fflags[1] = inexact && !m.unb_hits;
                    r.fflags[0] = inexact;
                end
                else begin
                    r.fp_data   = box_sp({m.sign, 8'd0, rounded_s[22:0]});
                    r.fflags[1] = inexact;
                    r.fflags[0] = inexact;
                end
            end
            else begin
                final_exp = rounded_s[24] ? (m.exp + 13'sd1) : m.exp;
                if (final_exp >= 13'sd255) begin
                    to_inf      = (m.rm == 3'd0) || (m.rm == 3'd4) ||
                                  (m.rm == 3'd2 && m.sign) || (m.rm == 3'd3 && !m.sign);
                    r.fp_data   = box_sp(to_inf ? {m.sign, 8'hff, 23'd0}
                                                : {m.sign, 8'hfe, 23'h7fffff});
                    r.fflags[2] = 1'b1;
                    r.fflags[0] = 1'b1;
                end
                else begin
                    r.fp_data   = box_sp({m.sign, final_exp[7:0], rounded_s[24] ? rounded_s[23:1] : rounded_s[22:0]});
                    r.fflags[0] = inexact;
                end
            end
        end
        return r;
    endfunction

    logic             s1_valid;
    fpu_op_t          s1_op;
    logic             s1_double;
    logic [2:0]       s1_rm;
    logic [63:0]      s1_fp_a;
    logic [31:0]      s1_int_a;
    logic [TAG_W-1:0] s1_tag;

    logic             s1b_valid;
    cvt_s1b_t         s1b_pkt;
    logic [TAG_W-1:0] s1b_tag;

    logic             s2_valid;
    cvt_mid_t         s2_mid;
    logic [TAG_W-1:0] s2_tag;

    logic             s3_valid;
    cvt_res_t         s3_res;
    logic [TAG_W-1:0] s3_tag;

    cvt_s1b_t c_s1b;
    cvt_mid_t c_mid;
    cvt_res_t c_res;
    assign c_s1b = eval_cvt_s1a(s1_op, s1_double, s1_rm, s1_fp_a, s1_int_a);
    assign c_mid = eval_cvt_s1b(s1b_pkt);
    assign c_res = eval_cvt_s2(s2_mid);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid  <= 1'b0;
            s1_op     <= FPU_FCVT_W_F;
            s1_double <= 1'b0;
            s1_rm     <= 3'd0;
            s1_fp_a   <= 64'd0;
            s1_int_a  <= 32'd0;
            s1_tag    <= '0;
            s1b_valid <= 1'b0;
            s1b_pkt   <= '0;
            s1b_tag   <= '0;
            s2_valid  <= 1'b0;
            s2_mid    <= '0;
            s2_tag    <= '0;
            s3_valid  <= 1'b0;
            s3_res    <= '0;
            s3_tag    <= '0;
        end
        else if (flush) begin
            s1_valid  <= 1'b0;
            s1b_valid <= 1'b0;
            s2_valid  <= 1'b0;
            s3_valid  <= 1'b0;
        end
        else begin
            s1_valid  <= req_valid;
            s1_op     <= req_op;
            s1_double <= req_double;
            s1_rm     <= req_rm;
            s1_fp_a   <= req_fp_a;
            s1_int_a  <= req_int_a;
            s1_tag    <= req_tag;

            s1b_valid <= s1_valid;
            s1b_pkt   <= c_s1b;
            s1b_tag   <= s1_tag;

            s2_valid  <= s1b_valid;
            s2_mid    <= c_mid;
            s2_tag    <= s1b_tag;

            s3_valid  <= s2_valid;
            s3_res    <= c_res;
            s3_tag    <= s2_tag;
        end
    end

    assign resp_valid    = s3_valid;
    assign resp_to_fp    = s3_res.to_fp;
    assign resp_fp_data  = s3_res.fp_data;
    assign resp_int_data = s3_res.int_data;
    assign resp_fflags   = s3_res.fflags;
    assign resp_tag      = s3_tag;
endmodule
`endif
