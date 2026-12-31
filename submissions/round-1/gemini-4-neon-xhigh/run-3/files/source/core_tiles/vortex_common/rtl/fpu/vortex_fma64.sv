`include "vortex_pkg.vh"

// 5-cycle pipelined IEEE-754-2008 double-precision FMA/FADD/FSUB/FMUL unit
// (1-cycle initiation interval, 9 DSP48E1s in 3x3 18-bit tiling, 200 MHz target):
//   Stage 0->1: Classify, subnormal normalize, 9x (18x18) partial products.
//   Stage 1->2: Assemble 106-bit product + align C on 163-bit grid.
//   Stage 2->3: 163-bit signed add/subtract (with exact sticky borrow).
//   Stage 3->4: 164-bit CLZ + left-shift normalization.
//   Stage 4->5: Subnormal right-shift, IEEE-754 round (all 5 modes),
//               after-rounding UF check, overflow/special pack.
module vortex_fma64 (
    input  logic                clk,
    input  logic                n_rst,
    input  logic                in_valid,
    input  vortex_pkg::fma_op_t op,
    input  logic [2:0]          rm,
    input  logic [63:0]         fs1,
    input  logic [63:0]         fs2,
    input  logic [63:0]         fs3,
    output logic                out_valid,
    output logic [63:0]         fp_result,
    output logic [4:0]          fflags
);
    import vortex_pkg::*;

    localparam int M = 53;
    localparam int W = 3 * M + 4; // 163 bits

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

    function automatic logic [5:0] clz52(input logic [51:0] v);
        logic [5:0] r;
        r = 6'd52;
        for (int i = 0; i < 52; i++) begin
            if (v[i]) begin
                r = 6'(51 - i);
            end
        end
        return r;
    endfunction

    // ---- Stage 0 combinational: operand mapping, classify, normalize, 3x3 18-bit mul ----
    logic [63:0] a_raw, b_raw, c_raw;
    logic        a_sgn, b_sgn, c_sgn;
    logic [10:0] a_exp, b_exp, c_exp;
    logic [51:0] a_frc, b_frc, c_frc;

    always_comb begin
        case (op)
            FMA_ADD: begin
                a_raw = fs1;
                b_raw = 64'h3ff0_0000_0000_0000; // +1.0
                c_raw = fs2;
            end
            FMA_SUB: begin
                a_raw = fs1;
                b_raw = 64'h3ff0_0000_0000_0000; // +1.0
                c_raw = {~fs2[63], fs2[62:0]};
            end
            FMA_MUL: begin
                a_raw = fs1;
                b_raw = fs2;
                c_raw = {fs1[63] ^ fs2[63], 63'd0};
            end
            FMA_MADD: begin
                a_raw = fs1;
                b_raw = fs2;
                c_raw = fs3;
            end
            FMA_MSUB: begin
                a_raw = fs1;
                b_raw = fs2;
                c_raw = {~fs3[63], fs3[62:0]};
            end
            FMA_NMSUB: begin
                a_raw = {~fs1[63], fs1[62:0]};
                b_raw = fs2;
                c_raw = fs3;
            end
            FMA_NMADD: begin
                a_raw = {~fs1[63], fs1[62:0]};
                b_raw = fs2;
                c_raw = {~fs3[63], fs3[62:0]};
            end
            default: begin
                a_raw = fs1;
                b_raw = fs2;
                c_raw = fs3;
            end
        endcase
    end

    assign a_sgn = a_raw[63]; assign a_exp = a_raw[62:52]; assign a_frc = a_raw[51:0];
    assign b_sgn = b_raw[63]; assign b_exp = b_raw[62:52]; assign b_frc = b_raw[51:0];
    assign c_sgn = c_raw[63]; assign c_exp = c_raw[62:52]; assign c_frc = c_raw[51:0];

    logic a_zero, b_zero, c_zero;
    logic a_inf,  b_inf,  c_inf;
    logic a_nan,  b_nan,  c_nan;
    logic a_snan, b_snan, c_snan;
    logic p_sgn;

    assign a_zero = (a_exp == 11'd0) && (a_frc == 52'd0);
    assign b_zero = (b_exp == 11'd0) && (b_frc == 52'd0);
    assign c_zero = (c_exp == 11'd0) && (c_frc == 52'd0);
    assign a_inf  = (a_exp == 11'h7ff) && (a_frc == 52'd0);
    assign b_inf  = (b_exp == 11'h7ff) && (b_frc == 52'd0);
    assign c_inf  = (c_exp == 11'h7ff) && (c_frc == 52'd0);
    assign a_nan  = (a_exp == 11'h7ff) && (a_frc != 52'd0);
    assign b_nan  = (b_exp == 11'h7ff) && (b_frc != 52'd0);
    assign c_nan  = (c_exp == 11'h7ff) && (c_frc != 52'd0);
    assign a_snan = a_nan && !a_frc[51];
    assign b_snan = b_nan && !b_frc[51];
    assign c_snan = c_nan && !c_frc[51];
    assign p_sgn  = a_sgn ^ b_sgn;

    logic        sp_valid_c;
    logic [63:0] sp_res_c;
    logic [4:0]  sp_flg_c;

    always_comb begin
        logic nv_zero_inf;
        sp_valid_c  = 1'b0;
        sp_res_c    = 64'd0;
        sp_flg_c    = 5'd0;
        nv_zero_inf = (a_zero && b_inf) || (a_inf && b_zero);

        if (a_nan || b_nan || c_nan || nv_zero_inf) begin
            sp_valid_c         = 1'b1;
            sp_res_c           = CANON_QNAN_D;
            sp_flg_c[FFLAG_NV] = a_snan || b_snan || c_snan || nv_zero_inf;
        end
        else if ((a_inf || b_inf) && c_inf && (p_sgn != c_sgn)) begin
            sp_valid_c         = 1'b1;
            sp_res_c           = CANON_QNAN_D;
            sp_flg_c[FFLAG_NV] = 1'b1;
        end
        else if (a_inf || b_inf) begin
            sp_valid_c = 1'b1;
            sp_res_c   = {p_sgn, 11'h7ff, 52'd0};
        end
        else if (c_inf) begin
            sp_valid_c = 1'b1;
            sp_res_c   = {c_sgn, 11'h7ff, 52'd0};
        end
        else if ((a_zero || b_zero) && c_zero) begin
            sp_valid_c = 1'b1;
            sp_res_c   = {(p_sgn == c_sgn) ? p_sgn : (rm == RM_RDN), 63'd0};
        end
        else if (a_zero || b_zero) begin
            sp_valid_c = 1'b1;
            sp_res_c   = c_raw;
        end
    end

    logic [5:0]         lz_a, lz_b, lz_c;
    logic [52:0]        ma, mb, mc;
    logic signed [13:0] ea, eb, ec, ep;

    assign lz_a = clz52(a_frc);
    assign lz_b = clz52(b_frc);
    assign lz_c = clz52(c_frc);

    assign ma = (a_exp == 11'd0) ? ({a_frc, 1'b0} << lz_a) : {1'b1, a_frc};
    assign mb = (b_exp == 11'd0) ? ({b_frc, 1'b0} << lz_b) : {1'b1, b_frc};
    assign mc = (c_exp == 11'd0) ? ({c_frc, 1'b0} << lz_c) : {1'b1, c_frc};

    assign ea = (a_exp == 11'd0) ? (-14'sd1023 - 14'({8'd0, lz_a})) : (14'({3'd0, a_exp}) - 14'sd1023);
    assign eb = (b_exp == 11'd0) ? (-14'sd1023 - 14'({8'd0, lz_b})) : (14'({3'd0, b_exp}) - 14'sd1023);
    assign ec = (c_exp == 11'd0) ? (-14'sd1023 - 14'({8'd0, lz_c})) : (14'({3'd0, c_exp}) - 14'sd1023);
    assign ep = ea + eb;

    // ---- Stage 0 registers (isolates CLZ + 53b subnormal shift from 9x DSP48E1) ----
    logic               v0_r, sp0_r, p_sgn0_r, c_sgn0_r, c_zero0_r, eff_sub0_r;
    logic [63:0]        sp_res0_r;
    logic [4:0]         sp_flg0_r;
    logic [2:0]         rm0_r;
    logic [52:0]        ma0_r, mb0_r, mc0_r;
    logic signed [13:0] ep0_r, ec0_r;

    // 53x53 split into 3x3 unsigned 18-bit chunks (9 DSP48E1 slices directly from ma0_r/mb0_r!)
    logic [17:0] a0, a1, a2, b0, b1, b2;
    assign a0 = ma0_r[17:0];
    assign a1 = ma0_r[35:18];
    assign a2 = {1'b0, ma0_r[52:36]};
    assign b0 = mb0_r[17:0];
    assign b1 = mb0_r[35:18];
    assign b2 = {1'b0, mb0_r[52:36]};

    // ---- Stage 1 registers ----
    logic               v1_r, sp1_r, p_sgn1_r, c_sgn1_r, c_zero1_r, eff_sub1_r;
    logic [63:0]        sp_res1_r;
    logic [4:0]         sp_flg1_r;
    logic [2:0]         rm1_r;
    logic [52:0]        mc1_r;
    logic signed [13:0] ep1_r, ec1_r;
    logic [35:0]        pp00_r, pp01_r, pp02_r, pp10_r, pp11_r, pp12_r, pp20_r, pp21_r, pp22_r;

    // ---- Stage 1 combinational: assemble 106-bit product & align C on 163-bit grid ----
    logic [105:0]       prod1_c;
    logic signed [13:0] shift1_c;
    logic               c_dom1_c;
    logic [W-1:0]       c_grid1_c;
    logic               c_sticky1_c;
    logic signed [13:0] exp_top1_c;

    always_comb begin
        logic [37:0]  d1, d2, d3;
        logic [W-1:0] c_top;
        logic [7:0]   sh;

        d1 = {2'b00, pp01_r} + {2'b00, pp10_r};
        d2 = {2'b00, pp02_r} + {2'b00, pp11_r} + {2'b00, pp20_r};
        d3 = {2'b00, pp12_r} + {2'b00, pp21_r};
        c_top = '0;
        sh    = '0;

        prod1_c = {70'd0, pp00_r}
                + {50'd0, d1, 18'd0}
                + {32'd0, d2, 36'd0}
                + {14'd0, d3, 54'd0}
                + {pp22_r[33:0], 72'd0};

        // Grid bit W-1 (162) has weight ep + 56 in normal mode (shift = ep + 56 - ec)
        shift1_c    = (ep1_r + 14'sd56) - ec1_r;
        c_dom1_c    = 1'b0;
        c_grid1_c   = '0;
        c_sticky1_c = 1'b0;
        exp_top1_c  = ep1_r + 14'sd57;

        if (c_zero1_r) begin
            c_grid1_c   = '0;
            c_sticky1_c = 1'b0;
        end
        else if (shift1_c <= 14'sd0) begin
            c_dom1_c    = 1'b1;
            c_grid1_c   = {mc1_r, {(W-M){1'b0}}};
            c_sticky1_c = 1'b1;
            exp_top1_c  = ec1_r + 14'sd1;
        end
        else if (shift1_c >= 14'sd163) begin
            c_grid1_c   = '0;
            c_sticky1_c = 1'b1;
        end
        else begin
            sh          = shift1_c[7:0];
            c_top       = {mc1_r, {(W-M){1'b0}}};
            c_grid1_c   = c_top >> sh;
            c_sticky1_c = (sh > 8'd110) ? |(mc1_r & ((53'd1 << (sh - 8'd110)) - 53'd1)) : 1'b0;
        end
    end

    // ---- Stage 2 registers ----
    logic               v2_r, sp2_r, p_sgn2_r, c_sgn2_r, eff_sub2_r, c_dom2_r;
    logic [63:0]        sp_res2_r;
    logic [4:0]         sp_flg2_r;
    logic [2:0]         rm2_r;
    logic [105:0]       prod2_r;
    logic [W-1:0]       c_grid2_r;
    logic               c_sticky2_r;
    logic signed [13:0] exp_top2_r;

    // ---- Stage 2 combinational: parallel 163-bit signed add/subtract ----
    logic [W:0] abs_sum2_c;
    logic       sum_sticky2_c;
    logic       res_sgn2_c;
    logic       exact_zero2_c;

    always_comb begin
        logic [W-1:0] p_grid;
        logic [W+1:0] diff_pm;
        logic [W+1:0] diff_mp;
        logic [W+1:0] diff_cdom;
        p_grid        = c_dom2_r ? {W{1'b0}} : {55'd0, prod2_r, 2'b00};
        diff_pm       = {1'b0, p_grid, 1'b0} - {1'b0, c_grid2_r, c_sticky2_r};
        diff_mp       = {1'b0, c_grid2_r, c_sticky2_r} - {1'b0, p_grid, 1'b0};
        diff_cdom     = {1'b0, c_grid2_r, 1'b0} - {{(W+1){1'b0}}, 1'b1};
        abs_sum2_c    = '0;
        sum_sticky2_c = 1'b0;
        res_sgn2_c    = p_sgn2_r;
        exact_zero2_c = 1'b0;

        if (c_dom2_r) begin
            res_sgn2_c = c_sgn2_r;
            if (eff_sub2_r) begin
                abs_sum2_c    = diff_cdom[W+1:1];
                sum_sticky2_c = diff_cdom[0];
            end
            else begin
                abs_sum2_c    = {1'b0, c_grid2_r};
                sum_sticky2_c = 1'b1;
            end
        end
        else if (!eff_sub2_r) begin
            abs_sum2_c    = {1'b0, p_grid} + {1'b0, c_grid2_r};
            sum_sticky2_c = c_sticky2_r;
            res_sgn2_c    = p_sgn2_r;
        end
        else begin
            if (diff_pm == {(W+2){1'b0}}) begin
                exact_zero2_c = 1'b1;
                res_sgn2_c    = (rm2_r == RM_RDN);
            end
            else if (!diff_pm[W+1]) begin
                abs_sum2_c    = diff_pm[W+1:1];
                sum_sticky2_c = diff_pm[0];
                res_sgn2_c    = p_sgn2_r;
            end
            else begin
                abs_sum2_c    = diff_mp[W+1:1];
                sum_sticky2_c = diff_mp[0];
                res_sgn2_c    = c_sgn2_r;
            end
        end
    end

    // ---- Stage 3 registers ----
    logic               v3_r, sp3_r, res_sgn3_r, exact_zero3_r, sum_sticky3_r;
    logic [63:0]        sp_res3_r;
    logic [4:0]         sp_flg3_r;
    logic [2:0]         rm3_r;
    logic [W:0]         abs_sum3_r;
    logic signed [13:0] exp_top3_r;

    // ---- Stage 3 combinational: 164-bit CLZ ONLY ----
    logic [7:0]         clz3_c;
    logic signed [13:0] b_exp3_c;

    always_comb begin
        clz3_c = 8'(W + 1);
        for (int i = 0; i <= W; i++) begin
            if (abs_sum3_r[i]) begin
                clz3_c = 8'(W - i);
            end
        end
        b_exp3_c = exp_top3_r - 14'({6'd0, clz3_c}) + 14'sd1023;
    end

    // ---- Stage 3b registers (isolates 164-bit CLZ from 164-bit barrel left-shift) ----
    logic               v3b_r, sp3b_r, res_sgn3b_r, exact_zero3b_r, sum_sticky3b_r;
    logic [63:0]        sp_res3b_r;
    logic [4:0]         sp_flg3b_r;
    logic [2:0]         rm3b_r;
    logic [W:0]         abs_sum3b_r;
    logic [7:0]         clz3b_r;
    logic signed [13:0] b_exp3b_r;

    logic [W:0]         norm3b_c;
    assign norm3b_c = abs_sum3b_r << clz3b_r;

    // ---- Stage 4 registers ----
    logic               v4_r, sp4_r, res_sgn4_r, exact_zero4_r;
    logic [63:0]        sp_res4_r;
    logic [4:0]         sp_flg4_r;
    logic [2:0]         rm4_r;
    logic [52:0]        sig4_r;
    logic               g4_r, st4_r;
    logic signed [13:0] b_exp4_r;

    // ---- Stage 4a combinational: subnormal right-shift & sticky ONLY ----
    logic        is_sub4a_c;
    logic [52:0] sig4a_c;
    logic        g4a_c;
    logic        st4a_c;
    logic        tiny4a_c;

    always_comb begin
        logic [5:0]         rsh;
        logic signed [13:0] rsh_s;
        logic [54:0]        sub_in;
        logic [54:0]        sub_out;
        logic               sub_drop;
        logic               unb_rnd_up;

        rsh        = '0;
        rsh_s      = '0;
        sub_in     = '0;
        sub_out    = '0;
        sub_drop   = 1'b0;
        unb_rnd_up = 1'b0;
        is_sub4a_c = 1'b0;
        sig4a_c    = sig4_r;
        g4a_c      = g4_r;
        st4a_c     = st4_r;
        tiny4a_c   = 1'b0;

        if (!sp4_r && !exact_zero4_r && (b_exp4_r <= 14'sd0)) begin
            is_sub4a_c = 1'b1;
            unb_rnd_up = ieee_round_up(res_sgn4_r, sig4_r[0], g4_r, st4_r, rm4_r);

            if (b_exp4_r < -14'sd53) begin
                rsh      = 6'd54;
                sub_out  = 55'd0;
                sub_drop = 1'b1;
            end
            else begin
                rsh_s    = 14'sd1 - b_exp4_r;
                rsh      = rsh_s[5:0];
                sub_in   = {sig4_r, g4_r, st4_r};
                sub_out  = sub_in >> rsh;
                sub_drop = |(sub_in & ((55'd1 << rsh) - 55'd1));
            end

            sig4a_c  = sub_out[54:2];
            g4a_c    = sub_out[1];
            st4a_c   = sub_out[0] || sub_drop || st4_r;
            tiny4a_c = (b_exp4_r < 14'sd0) || !(sig4_r == 53'h1f_ffff_ffff_ffff && unb_rnd_up);
        end
    end

    // ---- Stage 4b registers (isolates 55-bit subnormal shift/sticky + pre-decoded carry/ovf from 52-bit round/pack) ----
    logic               v4b_r, sp4b_r, res_sgn4b_r, exact_zero4b_r, is_sub4b_r, tiny4b_r;
    logic               sig_all1_4b_r, sub_all1_4b_r, exp_ge2047_4b_r, exp_eq2046_4b_r;
    logic [63:0]        sp_res4b_r;
    logic [4:0]         sp_flg4b_r;
    logic [2:0]         rm4b_r;
    logic [52:0]        sig4b_r;
    logic               g4b_r, st4b_r;
    logic signed [13:0] b_exp4b_r;
    logic [10:0]        b_exp_p1_4b_r;

    // ---- Stage 4b combinational: parallel round & pack (0 chained carry from 53-bit inc to exp/ovf!) ----
    logic [63:0] fin_res4b_c;
    logic [4:0]  fin_flg4b_c;

    always_comb begin
        logic        inexact;
        logic        rnd_up;
        logic [51:0] rnd_frac;
        logic        sig_carry;
        logic        sub_carry;
        logic        is_ovf;
        logic [10:0] norm_exp;

        fin_res4b_c = 64'd0;
        fin_flg4b_c = 5'd0;
        inexact     = g4b_r || st4b_r;
        rnd_up      = ieee_round_up(res_sgn4b_r, sig4b_r[0], g4b_r, st4b_r, rm4b_r);
        rnd_frac    = sig4b_r[51:0] + {51'd0, rnd_up};
        sig_carry   = sig_all1_4b_r && rnd_up;
        sub_carry   = sig4b_r[52] || (sub_all1_4b_r && rnd_up);
        is_ovf      = exp_ge2047_4b_r || (exp_eq2046_4b_r && sig_carry);
        norm_exp    = sig_carry ? b_exp_p1_4b_r : b_exp4b_r[10:0];

        if (sp4b_r) begin
            fin_res4b_c = sp_res4b_r;
            fin_flg4b_c = sp_flg4b_r;
        end
        else if (exact_zero4b_r) begin
            fin_res4b_c = {res_sgn4b_r, 63'd0};
            fin_flg4b_c = 5'd0;
        end
        else if (is_sub4b_r) begin
            if (sub_carry) begin
                fin_res4b_c = {res_sgn4b_r, 11'd1, 52'd0};
            end
            else begin
                fin_res4b_c = {res_sgn4b_r, 11'd0, rnd_frac};
            end
            fin_flg4b_c[FFLAG_NX] = inexact;
            fin_flg4b_c[FFLAG_UF] = inexact && tiny4b_r;
        end
        else begin
            if (is_ovf) begin
                fin_flg4b_c[FFLAG_OF] = 1'b1;
                fin_flg4b_c[FFLAG_NX] = 1'b1;
                if (rm4b_r == RM_RTZ || (rm4b_r == RM_RDN && !res_sgn4b_r) || (rm4b_r == RM_RUP && res_sgn4b_r)) begin
                    fin_res4b_c = {res_sgn4b_r, 11'h7fe, 52'hf_ffff_ffff_ffff};
                end
                else begin
                    fin_res4b_c = {res_sgn4b_r, 11'h7ff, 52'd0};
                end
            end
            else begin
                fin_flg4b_c[FFLAG_NX] = inexact;
                fin_res4b_c = {res_sgn4b_r, norm_exp, sig_carry ? 52'd0 : rnd_frac};
            end
        end
    end

    // ---- Stage 5 output registers ----
    logic        v5_r;
    logic [63:0] res5_r;
    logic [4:0]  flg5_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            v0_r <= 1'b0; sp0_r <= 1'b0; p_sgn0_r <= 1'b0; c_sgn0_r <= 1'b0;
            c_zero0_r <= 1'b0; eff_sub0_r <= 1'b0;
            sp_res0_r <= '0; sp_flg0_r <= '0; rm0_r <= '0;
            ma0_r <= '0; mb0_r <= '0; mc0_r <= '0; ep0_r <= '0; ec0_r <= '0;
            v1_r <= 1'b0; sp1_r <= 1'b0; p_sgn1_r <= 1'b0; c_sgn1_r <= 1'b0;
            c_zero1_r <= 1'b0; eff_sub1_r <= 1'b0;
            sp_res1_r <= '0; sp_flg1_r <= '0; rm1_r <= '0;
            mc1_r <= '0; ep1_r <= '0; ec1_r <= '0;
            pp00_r <= '0; pp01_r <= '0; pp02_r <= '0;
            pp10_r <= '0; pp11_r <= '0; pp12_r <= '0;
            pp20_r <= '0; pp21_r <= '0; pp22_r <= '0;
            v2_r <= 1'b0; sp2_r <= 1'b0; p_sgn2_r <= 1'b0; c_sgn2_r <= 1'b0;
            eff_sub2_r <= 1'b0; c_dom2_r <= 1'b0;
            sp_res2_r <= '0; sp_flg2_r <= '0; rm2_r <= '0;
            prod2_r <= '0; c_grid2_r <= '0; c_sticky2_r <= 1'b0; exp_top2_r <= '0;
            v3_r <= 1'b0; sp3_r <= 1'b0; res_sgn3_r <= 1'b0; exact_zero3_r <= 1'b0; sum_sticky3_r <= 1'b0;
            sp_res3_r <= '0; sp_flg3_r <= '0; rm3_r <= '0; abs_sum3_r <= '0; exp_top3_r <= '0;
            v3b_r <= 1'b0; sp3b_r <= 1'b0; res_sgn3b_r <= 1'b0; exact_zero3b_r <= 1'b0; sum_sticky3b_r <= 1'b0;
            sp_res3b_r <= '0; sp_flg3b_r <= '0; rm3b_r <= '0; abs_sum3b_r <= '0; clz3b_r <= '0; b_exp3b_r <= '0;
            v4_r <= 1'b0; sp4_r <= 1'b0; res_sgn4_r <= 1'b0; exact_zero4_r <= 1'b0;
            sp_res4_r <= '0; sp_flg4_r <= '0; rm4_r <= '0;
            sig4_r <= '0; g4_r <= 1'b0; st4_r <= 1'b0; b_exp4_r <= '0;
            v4b_r <= 1'b0; sp4b_r <= 1'b0; res_sgn4b_r <= 1'b0; exact_zero4b_r <= 1'b0;
            is_sub4b_r <= 1'b0; tiny4b_r <= 1'b0;
            sig_all1_4b_r <= 1'b0; sub_all1_4b_r <= 1'b0; exp_ge2047_4b_r <= 1'b0; exp_eq2046_4b_r <= 1'b0;
            sp_res4b_r <= '0; sp_flg4b_r <= '0; rm4b_r <= '0;
            sig4b_r <= '0; g4b_r <= 1'b0; st4b_r <= 1'b0; b_exp4b_r <= '0; b_exp_p1_4b_r <= '0;
            v5_r <= 1'b0; res5_r <= '0; flg5_r <= '0;
        end
        else begin
            v0_r <= in_valid;
            if (in_valid) begin
                sp0_r      <= sp_valid_c;
                sp_res0_r  <= sp_res_c;
                sp_flg0_r  <= sp_flg_c;
                rm0_r      <= rm;
                p_sgn0_r   <= p_sgn;
                c_sgn0_r   <= c_sgn;
                c_zero0_r  <= c_zero;
                eff_sub0_r <= (p_sgn != c_sgn) && !c_zero;
                ma0_r      <= ma;
                mb0_r      <= mb;
                mc0_r      <= mc;
                ep0_r      <= ep;
                ec0_r      <= ec;
            end

            v1_r <= v0_r;
            if (v0_r) begin
                sp1_r      <= sp0_r;
                sp_res1_r  <= sp_res0_r;
                sp_flg1_r  <= sp_flg0_r;
                rm1_r      <= rm0_r;
                p_sgn1_r   <= p_sgn0_r;
                c_sgn1_r   <= c_sgn0_r;
                c_zero1_r  <= c_zero0_r;
                eff_sub1_r <= eff_sub0_r;
                mc1_r      <= mc0_r;
                ep1_r      <= ep0_r;
                ec1_r      <= ec0_r;
                pp00_r     <= a0 * b0;
                pp01_r     <= a0 * b1;
                pp02_r     <= a0 * b2;
                pp10_r     <= a1 * b0;
                pp11_r     <= a1 * b1;
                pp12_r     <= a1 * b2;
                pp20_r     <= a2 * b0;
                pp21_r     <= a2 * b1;
                pp22_r     <= a2 * b2;
            end

            v2_r <= v1_r;
            if (v1_r) begin
                sp2_r       <= sp1_r;
                sp_res2_r   <= sp_res1_r;
                sp_flg2_r   <= sp_flg1_r;
                rm2_r       <= rm1_r;
                p_sgn2_r    <= p_sgn1_r;
                c_sgn2_r    <= c_sgn1_r;
                eff_sub2_r  <= eff_sub1_r;
                c_dom2_r    <= c_dom1_c;
                prod2_r     <= prod1_c;
                c_grid2_r   <= c_grid1_c;
                c_sticky2_r <= c_sticky1_c;
                exp_top2_r  <= exp_top1_c;
            end

            v3_r <= v2_r;
            if (v2_r) begin
                sp3_r         <= sp2_r;
                sp_res3_r     <= sp_res2_r;
                sp_flg3_r     <= sp_flg2_r;
                rm3_r         <= rm2_r;
                res_sgn3_r    <= res_sgn2_c;
                exact_zero3_r <= exact_zero2_c;
                abs_sum3_r    <= abs_sum2_c;
                sum_sticky3_r <= sum_sticky2_c;
                exp_top3_r    <= exp_top2_r;
            end

            v3b_r <= v3_r;
            if (v3_r) begin
                sp3b_r         <= sp3_r;
                sp_res3b_r     <= sp_res3_r;
                sp_flg3b_r     <= sp_flg3_r;
                rm3b_r         <= rm3_r;
                res_sgn3b_r    <= res_sgn3_r;
                exact_zero3b_r <= exact_zero3_r;
                abs_sum3b_r    <= abs_sum3_r;
                sum_sticky3b_r <= sum_sticky3_r;
                clz3b_r        <= clz3_c;
                b_exp3b_r      <= b_exp3_c;
            end

            v4_r <= v3b_r;
            if (v3b_r) begin
                sp4_r         <= sp3b_r;
                sp_res4_r     <= sp_res3b_r;
                sp_flg4_r     <= sp_flg3b_r;
                rm4_r         <= rm3b_r;
                res_sgn4_r    <= res_sgn3b_r;
                exact_zero4_r <= exact_zero3b_r;
                sig4_r        <= norm3b_c[W -: M];
                g4_r          <= norm3b_c[W - M];
                st4_r         <= (|norm3b_c[W - M - 1 : 0]) || sum_sticky3b_r;
                b_exp4_r      <= b_exp3b_r;
            end

            v4b_r <= v4_r;
            if (v4_r) begin
                sp4b_r          <= sp4_r;
                sp_res4b_r      <= sp_res4_r;
                sp_flg4b_r      <= sp_flg4_r;
                rm4b_r          <= rm4_r;
                res_sgn4b_r     <= res_sgn4_r;
                exact_zero4b_r  <= exact_zero4_r;
                is_sub4b_r      <= is_sub4a_c;
                tiny4b_r        <= tiny4a_c;
                sig_all1_4b_r   <= (&sig4a_c);
                sub_all1_4b_r   <= (&sig4a_c[51:0]);
                exp_ge2047_4b_r <= (b_exp4_r >= 14'sd2047);
                exp_eq2046_4b_r <= (b_exp4_r == 14'sd2046);
                sig4b_r         <= sig4a_c;
                g4b_r           <= g4a_c;
                st4b_r          <= st4a_c;
                b_exp4b_r       <= b_exp4_r;
                b_exp_p1_4b_r   <= b_exp4_r[10:0] + 11'd1;
            end

            v5_r <= v4b_r;
            if (v4b_r) begin
                res5_r <= fin_res4b_c;
                flg5_r <= fin_flg4b_c;
            end
        end
    end

    assign out_valid = v5_r;
    assign fp_result = res5_r;
    assign fflags    = flg5_r;
endmodule
