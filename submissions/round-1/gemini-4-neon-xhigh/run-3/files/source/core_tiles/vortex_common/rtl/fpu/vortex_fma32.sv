`include "vortex_pkg.vh"

// 4-cycle pipelined IEEE-754-2008 single-precision FMA/FADD/FSUB/FMUL unit
// (1-cycle initiation interval, 2 DSP48E1s, 180+ MHz target on Artix-7):
//   Stage 0->1: Unbox, classify special cases, subnormal normalize, exponent/shift.
//   Stage 1->2: 24x24 DSP mul and C alignment shift.
//   Stage 2->3: Parallel 76-bit signed add/subtract (with exact sticky borrow) + CLZ.
//   Stage 3->4: Normalize, subnormal right-shift, IEEE-754 round (all 5 modes),
//               after-rounding UF check, overflow/special pack and NaN-boxing.
module vortex_fma32 (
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

    localparam int M = 24;
    localparam int W = 3 * M + 4; // 76 bits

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

    function automatic logic [4:0] clz23(input logic [22:0] v);
        logic [4:0] r;
        r = 5'd23;
        for (int i = 0; i < 23; i++) begin
            if (v[i]) begin
                r = 5'(22 - i);
            end
        end
        return r;
    endfunction

    // ---- Stage 0 combinational: operand mapping, classify, normalize, mul, align ----
    logic [31:0] a_raw, b_raw, c_raw;
    logic        a_sgn, b_sgn, c_sgn;
    logic [7:0]  a_exp, b_exp, c_exp;
    logic [22:0] a_frc, b_frc, c_frc;

    always_comb begin
        logic [31:0] s1, s2, s3;
        s1 = unbox_f32(fs1);
        s2 = unbox_f32(fs2);
        s3 = unbox_f32(fs3);

        case (op)
            FMA_ADD: begin
                a_raw = s1;
                b_raw = 32'h3f80_0000; // +1.0
                c_raw = s2;
            end
            FMA_SUB: begin
                a_raw = s1;
                b_raw = 32'h3f80_0000; // +1.0
                c_raw = {~s2[31], s2[30:0]};
            end
            FMA_MUL: begin
                a_raw = s1;
                b_raw = s2;
                c_raw = {s1[31] ^ s2[31], 31'd0}; // same-sign 0.0
            end
            FMA_MADD: begin
                a_raw = s1;
                b_raw = s2;
                c_raw = s3;
            end
            FMA_MSUB: begin
                a_raw = s1;
                b_raw = s2;
                c_raw = {~s3[31], s3[30:0]};
            end
            FMA_NMSUB: begin
                a_raw = {~s1[31], s1[30:0]};
                b_raw = s2;
                c_raw = s3;
            end
            FMA_NMADD: begin
                a_raw = {~s1[31], s1[30:0]};
                b_raw = s2;
                c_raw = {~s3[31], s3[30:0]};
            end
            default: begin
                a_raw = s1;
                b_raw = s2;
                c_raw = s3;
            end
        endcase
    end

    assign a_sgn = a_raw[31]; assign a_exp = a_raw[30:23]; assign a_frc = a_raw[22:0];
    assign b_sgn = b_raw[31]; assign b_exp = b_raw[30:23]; assign b_frc = b_raw[22:0];
    assign c_sgn = c_raw[31]; assign c_exp = c_raw[30:23]; assign c_frc = c_raw[22:0];

    logic a_zero, b_zero, c_zero;
    logic a_inf,  b_inf,  c_inf;
    logic a_nan,  b_nan,  c_nan;
    logic a_snan, b_snan, c_snan;
    logic p_sgn;

    assign a_zero = (a_exp == 8'd0) && (a_frc == 23'd0);
    assign b_zero = (b_exp == 8'd0) && (b_frc == 23'd0);
    assign c_zero = (c_exp == 8'd0) && (c_frc == 23'd0);
    assign a_inf  = (a_exp == 8'hff) && (a_frc == 23'd0);
    assign b_inf  = (b_exp == 8'hff) && (b_frc == 23'd0);
    assign c_inf  = (c_exp == 8'hff) && (c_frc == 23'd0);
    assign a_nan  = (a_exp == 8'hff) && (a_frc != 23'd0);
    assign b_nan  = (b_exp == 8'hff) && (b_frc != 23'd0);
    assign c_nan  = (c_exp == 8'hff) && (c_frc != 23'd0);
    assign a_snan = a_nan && !a_frc[22];
    assign b_snan = b_nan && !b_frc[22];
    assign c_snan = c_nan && !c_frc[22];
    assign p_sgn  = a_sgn ^ b_sgn;

    // Special-case bypass resolution
    logic        sp_valid_c;
    logic [31:0] sp_res_c;
    logic [4:0]  sp_flg_c;

    always_comb begin
        logic nv_zero_inf;
        sp_valid_c  = 1'b0;
        sp_res_c    = 32'd0;
        sp_flg_c    = 5'd0;
        nv_zero_inf = (a_zero && b_inf) || (a_inf && b_zero);

        if (a_nan || b_nan || c_nan || nv_zero_inf) begin
            sp_valid_c         = 1'b1;
            sp_res_c           = CANON_QNAN_S;
            sp_flg_c[FFLAG_NV] = a_snan || b_snan || c_snan || nv_zero_inf;
        end
        else if ((a_inf || b_inf) && c_inf && (p_sgn != c_sgn)) begin
            sp_valid_c         = 1'b1;
            sp_res_c           = CANON_QNAN_S;
            sp_flg_c[FFLAG_NV] = 1'b1;
        end
        else if (a_inf || b_inf) begin
            sp_valid_c = 1'b1;
            sp_res_c   = {p_sgn, 8'hff, 23'd0};
        end
        else if (c_inf) begin
            sp_valid_c = 1'b1;
            sp_res_c   = {c_sgn, 8'hff, 23'd0};
        end
        else if ((a_zero || b_zero) && c_zero) begin
            sp_valid_c = 1'b1;
            sp_res_c   = {(p_sgn == c_sgn) ? p_sgn : (rm == RM_RDN), 31'd0};
        end
        else if (a_zero || b_zero) begin
            sp_valid_c = 1'b1;
            sp_res_c   = c_raw;
        end
    end

    // Normalize A, B, C (handles subnormals)
    logic [4:0]         lz_a, lz_b, lz_c;
    logic [23:0]        ma, mb, mc;
    logic signed [10:0] ea, eb, ec, ep;

    assign lz_a = clz23(a_frc);
    assign lz_b = clz23(b_frc);
    assign lz_c = clz23(c_frc);

    assign ma = (a_exp == 8'd0) ? ({a_frc, 1'b0} << lz_a) : {1'b1, a_frc};
    assign mb = (b_exp == 8'd0) ? ({b_frc, 1'b0} << lz_b) : {1'b1, b_frc};
    assign mc = (c_exp == 8'd0) ? ({c_frc, 1'b0} << lz_c) : {1'b1, c_frc};

    assign ea = (a_exp == 8'd0) ? (-11'sd127 - 11'({6'd0, lz_a})) : (11'({3'd0, a_exp}) - 11'sd127);
    assign eb = (b_exp == 8'd0) ? (-11'sd127 - 11'({6'd0, lz_b})) : (11'({3'd0, b_exp}) - 11'sd127);
    assign ec = (c_exp == 8'd0) ? (-11'sd127 - 11'({6'd0, lz_c})) : (11'({3'd0, c_exp}) - 11'sd127);
    assign ep = ea + eb;

    // ---- Stage 0 registers (isolates unpack/CLZ/normalize from DSP mul + C shift) ----
    logic               v0_r;
    logic               sp0_r;
    logic [31:0]        sp_res0_r;
    logic [4:0]         sp_flg0_r;
    logic [2:0]         rm0_r;
    logic               p_sgn0_r;
    logic               c_sgn0_r;
    logic               c_zero0_r;
    logic               eff_sub0_r;
    logic [23:0]        ma0_r, mb0_r, mc0_r;
    logic signed [10:0] ep0_r, ec0_r, shift0_r;

    // ---- Stage 1 combinational: 24x24 DSP mul & C alignment shift ----
    logic [47:0]        prod_c;
    logic               c_dom_c;
    logic [W-1:0]       c_grid_c;
    logic               c_sticky_c;
    logic signed [10:0] exp_top_c;

    assign prod_c = ma0_r * mb0_r;

    always_comb begin
        logic [W-1:0] c_top;
        logic [6:0]   sh;
        c_dom_c    = 1'b0;
        c_grid_c   = '0;
        c_sticky_c = 1'b0;
        exp_top_c  = ep0_r + 11'sd28; // weight of bit W (76) of (W+1)-bit sum
        c_top      = '0;
        sh         = '0;

        if (c_zero0_r) begin
            c_grid_c   = '0;
            c_sticky_c = 1'b0;
        end
        else if (shift0_r <= 11'sd0) begin
            // C dominates completely: P is strictly below C's round bit (contributes sticky=1)
            c_dom_c    = 1'b1;
            c_grid_c   = {mc0_r, {(W-M){1'b0}}};
            c_sticky_c = 1'b1; // P != 0
            exp_top_c  = ec0_r + 11'sd1;
        end
        else if (shift0_r >= 11'sd76) begin
            c_grid_c   = '0;
            c_sticky_c = 1'b1;
        end
        else begin
            sh         = shift0_r[6:0];
            c_top      = {mc0_r, {(W-M){1'b0}}};
            c_grid_c   = c_top >> sh;
            c_sticky_c = (sh > 7'd52) ? |(mc0_r & ((24'd1 << (sh - 7'd52)) - 24'd1)) : 1'b0;
        end
    end

    // ---- Stage 1 registers ----
    logic               v1_r;
    logic               sp1_r;
    logic [31:0]        sp_res1_r;
    logic [4:0]         sp_flg1_r;
    logic [2:0]         rm1_r;
    logic               p_sgn1_r;
    logic               c_sgn1_r;
    logic               eff_sub1_r;
    logic               c_dom1_r;
    logic [47:0]        prod1_r;
    logic [W-1:0]       c_grid1_r;
    logic               c_sticky1_r;
    logic signed [10:0] exp_top1_r;

    // ---- Stage 1a combinational: 76-bit signed add/sub ONLY ----
    logic [W:0]   abs_sum1_c;
    logic         sum_sticky1_c;
    logic         res_sgn1_c;
    logic         exact_zero1_c;

    always_comb begin
        logic [W-1:0] p_grid;
        logic [W+1:0] diff_pm;
        logic [W+1:0] diff_mp;
        logic [W+1:0] diff_cdom;
        p_grid        = c_dom1_r ? {W{1'b0}} : {26'd0, prod1_r, 2'b00};
        diff_pm       = {1'b0, p_grid, 1'b0} - {1'b0, c_grid1_r, c_sticky1_r};
        diff_mp       = {1'b0, c_grid1_r, c_sticky1_r} - {1'b0, p_grid, 1'b0};
        diff_cdom     = {1'b0, c_grid1_r, 1'b0} - {{(W+1){1'b0}}, 1'b1};
        abs_sum1_c    = '0;
        sum_sticky1_c = 1'b0;
        res_sgn1_c    = p_sgn1_r;
        exact_zero1_c = 1'b0;

        if (c_dom1_r) begin
            res_sgn1_c = c_sgn1_r;
            if (eff_sub1_r) begin
                abs_sum1_c    = diff_cdom[W+1:1];
                sum_sticky1_c = diff_cdom[0];
            end
            else begin
                abs_sum1_c    = {1'b0, c_grid1_r};
                sum_sticky1_c = 1'b1;
            end
        end
        else if (!eff_sub1_r) begin
            abs_sum1_c    = {1'b0, p_grid} + {1'b0, c_grid1_r};
            sum_sticky1_c = c_sticky1_r;
            res_sgn1_c    = p_sgn1_r;
        end
        else begin
            if (diff_pm == {(W+2){1'b0}}) begin
                exact_zero1_c = 1'b1;
                res_sgn1_c    = (rm1_r == RM_RDN);
            end
            else if (!diff_pm[W+1]) begin
                abs_sum1_c    = diff_pm[W+1:1];
                sum_sticky1_c = diff_pm[0];
                res_sgn1_c    = p_sgn1_r;
            end
            else begin
                abs_sum1_c    = diff_mp[W+1:1];
                sum_sticky1_c = diff_mp[0];
                res_sgn1_c    = c_sgn1_r;
            end
        end
    end

    // ---- Stage 1b registers (isolates 77-bit signed add/sub from 77-bit CLZ!) ----
    logic               v1b_r;
    logic               sp1b_r;
    logic [31:0]        sp_res1b_r;
    logic [4:0]         sp_flg1b_r;
    logic [2:0]         rm1b_r;
    logic               res_sgn1b_r;
    logic               exact_zero1b_r;
    logic [W:0]         abs_sum1b_r;
    logic               sum_sticky1b_r;
    logic signed [10:0] exp_top1b_r;

    // ---- Stage 1b combinational: 77-bit CLZ ONLY ----
    logic [6:0]   clz1b_c;

    always_comb begin
        clz1b_c = 7'(W + 1);
        for (int i = 0; i <= W; i++) begin
            if (abs_sum1b_r[i]) begin
                clz1b_c = 7'(W - i);
            end
        end
    end

    // ---- Stage 2 registers ----
    logic               v2_r;
    logic               sp2_r;
    logic [31:0]        sp_res2_r;
    logic [4:0]         sp_flg2_r;
    logic [2:0]         rm2_r;
    logic               res_sgn2_r;
    logic               exact_zero2_r;
    logic [W:0]         abs_sum2_r;
    logic               sum_sticky2_r;
    logic [6:0]         clz2_r;
    logic signed [10:0] exp_top2_r;

    // ---- Stage 2a combinational: 77-bit LZC normalize shift + sticky + exponent flags ----
    logic [23:0]        sig2a_c;
    logic               g2a_c;
    logic               st2a_c;
    logic signed [10:0] bexp2a_c;
    logic [4:0]         rsh2a_c;

    always_comb begin
        logic [W:0]         norm;
        logic signed [10:0] rsh_s;
        norm     = abs_sum2_r << clz2_r;
        bexp2a_c = exp_top2_r - 11'({4'd0, clz2_r}) + 11'sd127;
        rsh_s    = 11'sd1 - bexp2a_c;
        rsh2a_c  = rsh_s[4:0];
        sig2a_c  = norm[W -: M];
        g2a_c    = norm[W - M];
        st2a_c   = (|norm[W - M - 1 : 0]) || sum_sticky2_r;
    end

    // ---- Stage 2b registers (isolates 77-bit normalize from subnormal shift & round/pack) ----
    logic               v2b_r;
    logic               sp2b_r;
    logic [31:0]        sp_res2b_r;
    logic [4:0]         sp_flg2b_r;
    logic [2:0]         rm2b_r;
    logic               res_sgn2b_r;
    logic               exact_zero2b_r;
    logic [23:0]        sig2b_r;
    logic               g2b_r;
    logic               st2b_r;
    logic [7:0]         bexp2b_r;
    logic               is_sub2b_r;
    logic               is_tiny_rsh2b_r;
    logic [4:0]         rsh2b_r;
    logic               exp_lt0_2b_r;
    logic               exp_ge255_2b_r;
    logic               exp_eq254_2b_r;
    logic [7:0]         exp_p1_2b_r;
    logic               sig_all1_2b_r;

    // ---- Stage 2b combinational: parallel sticky barrel-shift, round, pack ----
    logic [31:0] fin_res2b_c;
    logic [4:0]  fin_flg2b_c;

    always_comb begin
        logic        rnd_up;
        logic        inexact;
        logic [25:0] s0, s1, s2, s3, s4;
        logic        d0, d1, d2, d3;
        logic [25:0] sub_out;
        logic        sub_drop;
        logic        sub_g;
        logic        sub_st;
        logic [24:0] sub_rnd;
        logic        unb_rnd_up;
        logic        tiny_after;
        logic [24:0] norm_rnd;
        logic        norm_carry;
        logic        norm_ovf;
        logic [7:0]  fin_exp8;

        fin_res2b_c = 32'd0;
        fin_flg2b_c = 5'd0;
        rnd_up      = 1'b0;
        inexact     = 1'b0;
        s0          = {sig2b_r, g2b_r, st2b_r};
        d0          = rsh2b_r[0] && s0[0];
        s1          = rsh2b_r[0] ? {1'b0, s0[25:1]} : s0;
        d1          = d0 || (rsh2b_r[1] && (|s1[1:0]));
        s2          = rsh2b_r[1] ? {2'd0, s1[25:2]} : s1;
        d2          = d1 || (rsh2b_r[2] && (|s2[3:0]));
        s3          = rsh2b_r[2] ? {4'd0, s2[25:4]} : s2;
        d3          = d2 || (rsh2b_r[3] && (|s3[7:0]));
        s4          = rsh2b_r[3] ? {8'd0, s3[25:8]} : s3;
        sub_drop    = is_tiny_rsh2b_r ? 1'b1 : (d3 || (rsh2b_r[4] && (|s4[15:0])));
        sub_out     = is_tiny_rsh2b_r ? 26'd0 : (rsh2b_r[4] ? {16'd0, s4[25:16]} : s4);
        sub_g       = 1'b0;
        sub_st      = 1'b0;
        sub_rnd     = '0;
        unb_rnd_up  = 1'b0;
        tiny_after  = 1'b0;
        norm_rnd    = '0;
        norm_carry  = 1'b0;
        norm_ovf    = 1'b0;
        fin_exp8    = 8'd0;

        if (sp2b_r) begin
            fin_res2b_c = sp_res2b_r;
            fin_flg2b_c = sp_flg2b_r;
        end
        else if (exact_zero2b_r) begin
            fin_res2b_c = {res_sgn2b_r, 31'd0};
            fin_flg2b_c = 5'd0;
        end
        else if (is_sub2b_r) begin
            unb_rnd_up = ieee_round_up(res_sgn2b_r, sig2b_r[0], g2b_r, st2b_r, rm2b_r);
            sub_g      = sub_out[1];
            sub_st     = sub_out[0] || sub_drop || st2b_r;
            inexact    = sub_g || sub_st;
            rnd_up     = ieee_round_up(res_sgn2b_r, sub_out[2], sub_g, sub_st, rm2b_r);
            sub_rnd    = {1'b0, sub_out[25:2]} + {24'd0, rnd_up};

            tiny_after = exp_lt0_2b_r || !(sig_all1_2b_r && unb_rnd_up);

            if (sub_rnd[23]) begin
                fin_res2b_c = {res_sgn2b_r, 8'd1, 23'd0};
            end
            else begin
                fin_res2b_c = {res_sgn2b_r, 8'd0, sub_rnd[22:0]};
            end
            fin_flg2b_c[FFLAG_NX] = inexact;
            fin_flg2b_c[FFLAG_UF] = inexact && tiny_after;
        end
        else begin
            inexact    = g2b_r || st2b_r;
            rnd_up     = ieee_round_up(res_sgn2b_r, sig2b_r[0], g2b_r, st2b_r, rm2b_r);
            norm_rnd   = {1'b0, sig2b_r} + {24'd0, rnd_up};
            norm_carry = sig_all1_2b_r && rnd_up;
            norm_ovf   = exp_ge255_2b_r || (exp_eq254_2b_r && norm_carry);
            fin_exp8   = norm_carry ? exp_p1_2b_r : bexp2b_r;

            if (norm_ovf) begin
                fin_flg2b_c[FFLAG_OF] = 1'b1;
                fin_flg2b_c[FFLAG_NX] = 1'b1;
                if (rm2b_r == RM_RTZ || (rm2b_r == RM_RDN && !res_sgn2b_r) || (rm2b_r == RM_RUP && res_sgn2b_r)) begin
                    fin_res2b_c = {res_sgn2b_r, 8'hfe, 23'h7fffff};
                end
                else begin
                    fin_res2b_c = {res_sgn2b_r, 8'hff, 23'd0};
                end
            end
            else begin
                fin_flg2b_c[FFLAG_NX] = inexact;
                fin_res2b_c = {res_sgn2b_r, fin_exp8, norm_carry ? 23'd0 : norm_rnd[22:0]};
            end
        end
    end

    // ---- Stage 3 output registers ----
    logic        v3_r;
    logic [31:0] res3_r;
    logic [4:0]  flg3_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            v0_r           <= 1'b0;
            sp0_r          <= 1'b0;
            sp_res0_r      <= '0;
            sp_flg0_r      <= '0;
            rm0_r          <= '0;
            p_sgn0_r       <= 1'b0;
            c_sgn0_r       <= 1'b0;
            c_zero0_r      <= 1'b0;
            eff_sub0_r     <= 1'b0;
            ma0_r          <= '0;
            mb0_r          <= '0;
            mc0_r          <= '0;
            ep0_r          <= '0;
            ec0_r          <= '0;
            shift0_r       <= '0;
            v1_r           <= 1'b0;
            sp1_r          <= 1'b0;
            sp_res1_r      <= '0;
            sp_flg1_r      <= '0;
            rm1_r          <= '0;
            p_sgn1_r       <= 1'b0;
            c_sgn1_r       <= 1'b0;
            eff_sub1_r     <= 1'b0;
            c_dom1_r       <= 1'b0;
            prod1_r        <= '0;
            c_grid1_r      <= '0;
            c_sticky1_r    <= 1'b0;
            exp_top1_r     <= '0;
            v1b_r          <= 1'b0;
            sp1b_r         <= 1'b0;
            sp_res1b_r     <= '0;
            sp_flg1b_r     <= '0;
            rm1b_r         <= '0;
            res_sgn1b_r    <= 1'b0;
            exact_zero1b_r <= 1'b0;
            abs_sum1b_r    <= '0;
            sum_sticky1b_r <= 1'b0;
            exp_top1b_r    <= '0;
            v2_r           <= 1'b0;
            sp2_r          <= 1'b0;
            sp_res2_r      <= '0;
            sp_flg2_r      <= '0;
            rm2_r          <= '0;
            res_sgn2_r     <= 1'b0;
            exact_zero2_r  <= 1'b0;
            abs_sum2_r     <= '0;
            sum_sticky2_r  <= 1'b0;
            clz2_r         <= '0;
            exp_top2_r     <= '0;
            v2b_r          <= 1'b0;
            sp2b_r         <= 1'b0;
            sp_res2b_r     <= '0;
            sp_flg2b_r     <= '0;
            rm2b_r         <= '0;
            res_sgn2b_r    <= 1'b0;
            exact_zero2b_r <= 1'b0;
            sig2b_r         <= '0;
            g2b_r           <= 1'b0;
            st2b_r          <= 1'b0;
            bexp2b_r        <= '0;
            is_sub2b_r      <= 1'b0;
            is_tiny_rsh2b_r <= 1'b0;
            rsh2b_r         <= '0;
            exp_lt0_2b_r    <= 1'b0;
            exp_ge255_2b_r  <= 1'b0;
            exp_eq254_2b_r  <= 1'b0;
            exp_p1_2b_r     <= '0;
            sig_all1_2b_r   <= 1'b0;
            v3_r            <= 1'b0;
            res3_r         <= '0;
            flg3_r         <= '0;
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
                shift0_r   <= (ep + 11'sd27) - ec;
            end

            v1_r <= v0_r;
            if (v0_r) begin
                sp1_r       <= sp0_r;
                sp_res1_r   <= sp_res0_r;
                sp_flg1_r   <= sp_flg0_r;
                rm1_r       <= rm0_r;
                p_sgn1_r    <= p_sgn0_r;
                c_sgn1_r    <= c_sgn0_r;
                eff_sub1_r  <= eff_sub0_r;
                c_dom1_r    <= c_dom_c;
                prod1_r     <= prod_c;
                c_grid1_r   <= c_grid_c;
                c_sticky1_r <= c_sticky_c;
                exp_top1_r  <= exp_top_c;
            end

            v1b_r <= v1_r;
            if (v1_r) begin
                sp1b_r         <= sp1_r;
                sp_res1b_r     <= sp_res1_r;
                sp_flg1b_r     <= sp_flg1_r;
                rm1b_r         <= rm1_r;
                res_sgn1b_r    <= res_sgn1_c;
                exact_zero1b_r <= exact_zero1_c;
                abs_sum1b_r    <= abs_sum1_c;
                sum_sticky1b_r <= sum_sticky1_c;
                exp_top1b_r    <= exp_top1_r;
            end

            v2_r <= v1b_r;
            if (v1b_r) begin
                sp2_r         <= sp1b_r;
                sp_res2_r     <= sp_res1b_r;
                sp_flg2_r     <= sp_flg1b_r;
                rm2_r         <= rm1b_r;
                res_sgn2_r    <= res_sgn1b_r;
                exact_zero2_r <= exact_zero1b_r;
                abs_sum2_r    <= abs_sum1b_r;
                sum_sticky2_r <= sum_sticky1b_r;
                clz2_r        <= clz1b_c;
                exp_top2_r    <= exp_top1b_r;
            end

            v2b_r <= v2_r;
            if (v2_r) begin
                sp2b_r         <= sp2_r;
                sp_res2b_r     <= sp_res2_r;
                sp_flg2b_r     <= sp_flg2_r;
                rm2b_r         <= rm2_r;
                res_sgn2b_r    <= res_sgn2_r;
                exact_zero2b_r <= exact_zero2_r;
                sig2b_r         <= sig2a_c;
                g2b_r           <= g2a_c;
                st2b_r          <= st2a_c;
                bexp2b_r        <= bexp2a_c[7:0];
                is_sub2b_r      <= (bexp2a_c <= 11'sd0);
                is_tiny_rsh2b_r <= (bexp2a_c < -11'sd24);
                rsh2b_r         <= rsh2a_c;
                exp_lt0_2b_r    <= (bexp2a_c < 11'sd0);
                exp_ge255_2b_r  <= (bexp2a_c >= 11'sd255);
                exp_eq254_2b_r  <= (bexp2a_c == 11'sd254);
                exp_p1_2b_r     <= bexp2a_c[7:0] + 8'd1;
                sig_all1_2b_r   <= (sig2a_c == 24'hff_ffff);
            end

            v3_r <= v2b_r;
            if (v2b_r) begin
                res3_r <= fin_res2b_c;
                flg3_r <= fin_flg2b_c;
            end
        end
    end

    assign out_valid = v3_r;
    assign fp_result = box_f32(res3_r);
    assign fflags    = flg3_r;
endmodule
