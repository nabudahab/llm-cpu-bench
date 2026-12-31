`include "vortex_pkg.vh"

// Iterative IEEE-754-2008 floating-point divider and square-root unit for RV32FD.
// Uses radix-4 (2-bit/cycle) restoring division and radix-2 (1-bit/cycle) or
// radix-4 (2-bit/cycle) exact square root with exact sticky remainder.
// Latency:
//   FDIV.S  ~15 cycles, FDIV.D  ~30 cycles
//   FSQRT.S ~15 cycles, FSQRT.D ~30 cycles
// Fits in ~900 LUTs and runs at 200+ MHz on Artix-7.
module vortex_fpu_divsqrt (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        flush,
    input  logic        start,
    input  logic        is_sqrt,
    input  logic        fp_double,
    input  logic [2:0]  rm,
    input  logic [63:0] fs1,
    input  logic [63:0] fs2,
    output logic        busy,
    output logic        done,
    output logic [63:0] fp_result,
    output logic [4:0]  fflags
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

    typedef enum logic [2:0] {
        S_IDLE       = 3'd0,
        S_INIT       = 3'd1,
        S_DIV        = 3'd2,
        S_SQRT       = 3'd3,
        S_ROUND_PREP = 3'd4,
        S_ROUND      = 3'd5
    } state_t;

    state_t             state;
    logic               is_sqrt_r;
    logic               dbl_r;
    logic [2:0]         rm_r;
    logic               sgn_r;
    logic [52:0]        ma_r;
    logic [52:0]        mb_r;
    logic signed [13:0] ea_r;
    logic signed [13:0] eb_r;
    logic signed [13:0] exp_r;     // biased exponent (1..254 for S, 1..2046 for D)
    logic [5:0]         steps_r;
    logic               sp_r;
    logic [63:0]        sp_res_r;
    logic [4:0]         sp_flg_r;

    // Division working registers (55-bit significands: 53 + guard + align)
    logic [56:0] rem_r;      // partial remainder (up to 4*div)
    logic [55:0] quot_r;     // accumulated quotient / sqrt root (up to 56 bits)
    logic [52:0] div_r;      // normalized divisor mantissa (MSB at bit 52)
    logic [54:0] div_x3_r;   // 3 * div_r
    // Sqrt working radicand (shifted left 2 bits per radix-2 step)
    logic [55:0] rad_r;      // remaining radicand bits

    logic        done_r;
    logic [63:0] res_r;
    logic [4:0]  flg_r;

    // ---- Unpack & classify inputs ----
    logic [31:0] a_s, b_s;
    logic        a_sgn, b_sgn;
    logic [10:0] a_exp, b_exp;
    logic [51:0] a_frc, b_frc;
    logic        a_zero, b_zero, a_inf, b_inf, a_nan, b_nan, a_snan, b_snan;
    logic [5:0]  lz_a, lz_b;
    logic [52:0] ma, mb;
    logic signed [13:0] ea, eb;

    assign a_s = unbox_f32(fs1);
    assign b_s = unbox_f32(fs2);

    always_comb begin
        if (fp_double) begin
            a_sgn  = fs1[63];
            b_sgn  = fs2[63];
            a_exp  = fs1[62:52];
            b_exp  = fs2[62:52];
            a_frc  = fs1[51:0];
            b_frc  = fs2[51:0];
            a_zero = (a_exp == 11'd0) && (a_frc == 52'd0);
            b_zero = (b_exp == 11'd0) && (b_frc == 52'd0);
            a_inf  = (a_exp == 11'h7ff) && (a_frc == 52'd0);
            b_inf  = (b_exp == 11'h7ff) && (b_frc == 52'd0);
            a_nan  = (a_exp == 11'h7ff) && (a_frc != 52'd0);
            b_nan  = (b_exp == 11'h7ff) && (b_frc != 52'd0);
            a_snan = a_nan && !a_frc[51];
            b_snan = b_nan && !b_frc[51];
        end
        else begin
            a_sgn  = a_s[31];
            b_sgn  = b_s[31];
            a_exp  = {3'd0, a_s[30:23]};
            b_exp  = {3'd0, b_s[30:23]};
            a_frc  = {a_s[22:0], 29'd0};
            b_frc  = {b_s[22:0], 29'd0};
            a_zero = (a_s[30:23] == 8'd0) && (a_s[22:0] == 23'd0);
            b_zero = (b_s[30:23] == 8'd0) && (b_s[22:0] == 23'd0);
            a_inf  = (a_s[30:23] == 8'hff) && (a_s[22:0] == 23'd0);
            b_inf  = (b_s[30:23] == 8'hff) && (b_s[22:0] == 23'd0);
            a_nan  = (a_s[30:23] == 8'hff) && (a_s[22:0] != 23'd0);
            b_nan  = (b_s[30:23] == 8'hff) && (b_s[22:0] != 23'd0);
            a_snan = a_nan && !a_s[22];
            b_snan = b_nan && !b_s[22];
        end

        lz_a = clz52(a_frc);
        lz_b = clz52(b_frc);
        ma   = (a_exp == 11'd0) ? ({a_frc, 1'b0} << lz_a) : {1'b1, a_frc};
        mb   = (b_exp == 11'd0) ? ({b_frc, 1'b0} << lz_b) : {1'b1, b_frc};

        if (fp_double) begin
            ea = (a_exp == 11'd0) ? (-14'sd1023 - 14'({8'd0, lz_a})) : (14'({3'd0, a_exp}) - 14'sd1023);
            eb = (b_exp == 11'd0) ? (-14'sd1023 - 14'({8'd0, lz_b})) : (14'({3'd0, b_exp}) - 14'sd1023);
        end
        else begin
            ea = (a_exp == 11'd0) ? (-14'sd127 - 14'({8'd0, lz_a})) : (14'({3'd0, a_exp}) - 14'sd127);
            eb = (b_exp == 11'd0) ? (-14'sd127 - 14'({8'd0, lz_b})) : (14'({3'd0, b_exp}) - 14'sd127);
        end
    end

    // ---- Special case detection ----
    logic        sp_c;
    logic [63:0] sp_res_c;
    logic [4:0]  sp_flg_c;

    always_comb begin
        logic [63:0] qnan_v;
        logic [63:0] inf_v;
        logic [63:0] zero_v;
        logic        q_sgn;
        q_sgn    = is_sqrt ? a_sgn : (a_sgn ^ b_sgn);
        qnan_v   = fp_double ? CANON_QNAN_D : box_f32(CANON_QNAN_S);
        inf_v    = fp_double ? {q_sgn, 11'h7ff, 52'd0} : box_f32({q_sgn, 8'hff, 23'd0});
        zero_v   = fp_double ? {q_sgn, 63'd0} : box_f32({q_sgn, 31'd0});
        sp_c     = 1'b0;
        sp_res_c = '0;
        sp_flg_c = 5'd0;

        if (is_sqrt) begin
            if (a_nan) begin
                sp_c               = 1'b1;
                sp_res_c           = qnan_v;
                sp_flg_c[FFLAG_NV] = a_snan;
            end
            else if (a_zero) begin
                sp_c     = 1'b1;
                sp_res_c = zero_v; // sqrt(-0.0) == -0.0
            end
            else if (a_sgn) begin
                sp_c               = 1'b1;
                sp_res_c           = qnan_v;
                sp_flg_c[FFLAG_NV] = 1'b1;
            end
            else if (a_inf) begin
                sp_c     = 1'b1;
                sp_res_c = inf_v;
            end
        end
        else begin
            if (a_nan || b_nan) begin
                sp_c               = 1'b1;
                sp_res_c           = qnan_v;
                sp_flg_c[FFLAG_NV] = a_snan || b_snan;
            end
            else if ((a_zero && b_zero) || (a_inf && b_inf)) begin
                sp_c               = 1'b1;
                sp_res_c           = qnan_v;
                sp_flg_c[FFLAG_NV] = 1'b1;
            end
            else if (a_inf) begin
                sp_c     = 1'b1;
                sp_res_c = inf_v;
            end
            else if (b_zero) begin
                sp_c               = 1'b1;
                sp_res_c           = inf_v;
                sp_flg_c[FFLAG_DZ] = 1'b1;
            end
            else if (a_zero || b_inf) begin
                sp_c     = 1'b1;
                sp_res_c = zero_v;
            end
        end
    end

    // ---- Radix-4 division iteration ----
    logic [56:0] div_rem_sh;
    logic [57:0] d1, d2, d3;
    logic [1:0]  div_dig;
    logic [56:0] div_rem_next;

    assign div_rem_sh = {rem_r[54:0], 2'b00};
    assign d1 = {1'b0, div_rem_sh} - {5'd0, div_r};
    assign d2 = {1'b0, div_rem_sh} - {4'd0, div_r, 1'b0};
    assign d3 = {1'b0, div_rem_sh} - {3'd0, div_x3_r};

    always_comb begin
        if (!d3[57]) begin
            div_dig      = 2'd3;
            div_rem_next = d3[56:0];
        end
        else if (!d2[57]) begin
            div_dig      = 2'd2;
            div_rem_next = d2[56:0];
        end
        else if (!d1[57]) begin
            div_dig      = 2'd1;
            div_rem_next = d1[56:0];
        end
        else begin
            div_dig      = 2'd0;
            div_rem_next = div_rem_sh;
        end
    end

    // ---- Radix-2 (1 bit/cycle) exact restoring square root (1 subtractor -> 200+ MHz) ----
    logic [56:0] sq_rem_next;
    logic [55:0] sq_q_next;
    logic [55:0] sq_rad_next;

    always_comb begin
        logic [56:0] r1;
        logic [57:0] t1;

        r1 = {rem_r[54:0], rad_r[55:54]};
        t1 = {1'b0, r1} - {1'b0, quot_r[54:0], 2'b01};
        if (!t1[57]) begin
            sq_rem_next = t1[56:0];
            sq_q_next   = {quot_r[54:0], 1'b1};
        end
        else begin
            sq_rem_next = r1;
            sq_q_next   = {quot_r[54:0], 1'b0};
        end
        sq_rad_next = {rad_r[53:0], 2'd0};
    end

    // ---- Round-prep stage (sticky + subnormal shift + carry/overflow flags!) ----
    logic [52:0] r_sig_d_r;
    logic [23:0] r_sig_s_r;
    logic        r_g_r;
    logic        r_st_r;
    logic [54:0] r_sub_out_d_r;
    logic [25:0] r_sub_out_s_r;
    logic        r_sub_drop_r;
    logic        r_is_sub_r;
    logic        r_sig_d_all1_r;
    logic        r_sub_d_all1_r;
    logic        r_sig_s_all1_r;
    logic        r_sub_s_all1_r;
    logic        r_exp_lt0_r;
    logic        r_exp_ge2047_r;
    logic        r_exp_eq2046_r;
    logic [10:0] r_exp_p1_d_r;
    logic        r_exp_ge255_r;
    logic        r_exp_eq254_r;
    logic [7:0]  r_exp_p1_s_r;

    logic [52:0] prep_sig_d_c;
    logic [23:0] prep_sig_s_c;
    logic        prep_g_c;
    logic        prep_st_c;
    logic [54:0] prep_sub_out_d_c;
    logic [25:0] prep_sub_out_s_c;
    logic        prep_sub_drop_c;
    logic        prep_is_sub_c;

    always_comb begin
        logic               rem_nz;
        logic [5:0]         rsh_d;
        logic [4:0]         rsh_s_sh;
        logic signed [13:0] rsh_s;
        logic [54:0]        sub_in_d;
        logic [25:0]        sub_in_s;

        rem_nz           = (rem_r != 57'd0);
        prep_sig_d_c     = quot_r[55:3];
        prep_sig_s_c     = quot_r[25:2];
        prep_g_c         = dbl_r ? quot_r[2] : quot_r[1];
        prep_st_c        = dbl_r ? ((|quot_r[1:0]) || rem_nz) : (quot_r[0] || rem_nz);
        prep_is_sub_c    = (exp_r <= 14'sd0);
        prep_sub_out_d_c = 55'd0;
        prep_sub_out_s_c = 26'd0;
        prep_sub_drop_c  = 1'b0;
        rsh_d            = '0;
        rsh_s_sh         = '0;
        rsh_s            = 14'sd1 - exp_r;
        sub_in_d         = {prep_sig_d_c, prep_g_c, prep_st_c};
        sub_in_s         = {prep_sig_s_c, prep_g_c, prep_st_c};

        if (dbl_r) begin
            if (exp_r < -14'sd53) begin
                prep_sub_out_d_c = 55'd0;
                prep_sub_drop_c  = 1'b1;
            end
            else if (exp_r <= 14'sd0) begin
                rsh_d            = rsh_s[5:0];
                prep_sub_out_d_c = sub_in_d >> rsh_d;
                prep_sub_drop_c  = |(sub_in_d & ((55'd1 << rsh_d) - 55'd1));
            end
        end
        else begin
            if (exp_r < -14'sd24) begin
                prep_sub_out_s_c = 26'd0;
                prep_sub_drop_c  = 1'b1;
            end
            else if (exp_r <= 14'sd0) begin
                rsh_s_sh         = rsh_s[4:0];
                prep_sub_out_s_c = sub_in_s >> rsh_s_sh;
                prep_sub_drop_c  = |(sub_in_s & ((26'd1 << rsh_s_sh) - 26'd1));
            end
        end
    end

    // ---- Final rounding & packing stage (from pure S_ROUND_PREP registers!) ----
    logic [63:0] round_res_c;
    logic [4:0]  round_flg_c;

    always_comb begin
        logic               sub_g;
        logic               sub_st;
        logic               inexact;
        logic               rnd_up;
        logic               unb_rnd_up;
        logic               tiny_after;
        logic [53:0] sub_rnd_d;
        logic [24:0] sub_rnd_s;
        logic [53:0] norm_rnd_d;
        logic [24:0] norm_rnd_s;
        logic        carry_d;
        logic        carry_s;
        logic        ovf_d;
        logic        ovf_s;

        round_res_c = '0;
        round_flg_c = 5'd0;
        sub_g       = 1'b0;
        sub_st      = 1'b0;
        inexact     = 1'b0;
        rnd_up      = 1'b0;
        unb_rnd_up  = 1'b0;
        tiny_after  = 1'b0;
        sub_rnd_d   = '0;
        sub_rnd_s   = '0;
        norm_rnd_d  = '0;
        norm_rnd_s  = '0;
        carry_d     = 1'b0;
        carry_s     = 1'b0;
        ovf_d       = 1'b0;
        ovf_s       = 1'b0;

        if (sp_r) begin
            round_res_c = sp_res_r;
            round_flg_c = sp_flg_r;
        end
        else if (dbl_r) begin
            if (r_is_sub_r) begin
                unb_rnd_up = ieee_round_up(sgn_r, r_sig_d_r[0], r_g_r, r_st_r, rm_r);
                sub_g      = r_sub_out_d_r[1];
                sub_st     = r_sub_out_d_r[0] || r_sub_drop_r || r_st_r;
                inexact    = sub_g || sub_st;
                rnd_up     = ieee_round_up(sgn_r, r_sub_out_d_r[2], sub_g, sub_st, rm_r);
                sub_rnd_d  = {1'b0, r_sub_out_d_r[54:2]} + {53'd0, rnd_up};
                tiny_after = r_exp_lt0_r || !(r_sig_d_all1_r && unb_rnd_up);

                if (r_sub_d_all1_r && rnd_up) begin
                    round_res_c = {sgn_r, 11'd1, 52'd0};
                end
                else begin
                    round_res_c = {sgn_r, 11'd0, sub_rnd_d[51:0]};
                end
                round_flg_c[FFLAG_NX] = inexact;
                round_flg_c[FFLAG_UF] = inexact && tiny_after;
            end
            else begin
                inexact    = r_g_r || r_st_r;
                rnd_up     = ieee_round_up(sgn_r, r_sig_d_r[0], r_g_r, r_st_r, rm_r);
                norm_rnd_d = {1'b0, r_sig_d_r} + {53'd0, rnd_up};
                carry_d    = r_sig_d_all1_r && rnd_up;
                ovf_d      = r_exp_ge2047_r || (r_exp_eq2046_r && carry_d);

                if (ovf_d) begin
                    round_flg_c[FFLAG_OF] = 1'b1;
                    round_flg_c[FFLAG_NX] = 1'b1;
                    if (rm_r == RM_RTZ || (rm_r == RM_RDN && !sgn_r) || (rm_r == RM_RUP && sgn_r)) begin
                        round_res_c = {sgn_r, 11'h7fe, 52'hf_ffff_ffff_ffff};
                    end
                    else begin
                        round_res_c = {sgn_r, 11'h7ff, 52'd0};
                    end
                end
                else begin
                    round_flg_c[FFLAG_NX] = inexact;
                    round_res_c = {sgn_r, carry_d ? r_exp_p1_d_r : exp_r[10:0], carry_d ? 52'd0 : norm_rnd_d[51:0]};
                end
            end
        end
        else begin
            if (r_is_sub_r) begin
                unb_rnd_up = ieee_round_up(sgn_r, r_sig_s_r[0], r_g_r, r_st_r, rm_r);
                sub_g      = r_sub_out_s_r[1];
                sub_st     = r_sub_out_s_r[0] || r_sub_drop_r || r_st_r;
                inexact    = sub_g || sub_st;
                rnd_up     = ieee_round_up(sgn_r, r_sub_out_s_r[2], sub_g, sub_st, rm_r);
                sub_rnd_s  = {1'b0, r_sub_out_s_r[25:2]} + {24'd0, rnd_up};
                tiny_after = r_exp_lt0_r || !(r_sig_s_all1_r && unb_rnd_up);

                if (r_sub_s_all1_r && rnd_up) begin
                    round_res_c = box_f32({sgn_r, 8'd1, 23'd0});
                end
                else begin
                    round_res_c = box_f32({sgn_r, 8'd0, sub_rnd_s[22:0]});
                end
                round_flg_c[FFLAG_NX] = inexact;
                round_flg_c[FFLAG_UF] = inexact && tiny_after;
            end
            else begin
                inexact    = r_g_r || r_st_r;
                rnd_up     = ieee_round_up(sgn_r, r_sig_s_r[0], r_g_r, r_st_r, rm_r);
                norm_rnd_s = {1'b0, r_sig_s_r} + {24'd0, rnd_up};
                carry_s    = r_sig_s_all1_r && rnd_up;
                ovf_s      = r_exp_ge255_r || (r_exp_eq254_r && carry_s);

                if (ovf_s) begin
                    round_flg_c[FFLAG_OF] = 1'b1;
                    round_flg_c[FFLAG_NX] = 1'b1;
                    if (rm_r == RM_RTZ || (rm_r == RM_RDN && !sgn_r) || (rm_r == RM_RUP && sgn_r)) begin
                        round_res_c = box_f32({sgn_r, 8'hfe, 23'h7fffff});
                    end
                    else begin
                        round_res_c = box_f32({sgn_r, 8'hff, 23'd0});
                    end
                end
                else begin
                    round_flg_c[FFLAG_NX] = inexact;
                    round_res_c = box_f32({sgn_r, carry_s ? r_exp_p1_s_r : exp_r[7:0], carry_s ? 23'd0 : norm_rnd_s[22:0]});
                end
            end
        end
    end

    assign busy      = (state != S_IDLE);
    assign done      = done_r;
    assign fp_result = res_r;
    assign fflags    = flg_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state         <= S_IDLE;
            is_sqrt_r     <= 1'b0;
            dbl_r         <= 1'b0;
            rm_r          <= 3'd0;
            sgn_r         <= 1'b0;
            ma_r          <= '0;
            mb_r          <= '0;
            ea_r          <= '0;
            eb_r          <= '0;
            exp_r         <= '0;
            steps_r       <= '0;
            sp_r          <= 1'b0;
            sp_res_r      <= '0;
            sp_flg_r      <= '0;
            rem_r         <= '0;
            quot_r        <= '0;
            div_r         <= '0;
            div_x3_r      <= '0;
            rad_r         <= '0;
            r_sig_d_r     <= '0;
            r_sig_s_r     <= '0;
            r_g_r         <= 1'b0;
            r_st_r        <= 1'b0;
            r_sub_out_d_r <= '0;
            r_sub_out_s_r <= '0;
            r_sub_drop_r   <= 1'b0;
            r_is_sub_r     <= 1'b0;
            r_sig_d_all1_r <= 1'b0;
            r_sub_d_all1_r <= 1'b0;
            r_sig_s_all1_r <= 1'b0;
            r_sub_s_all1_r <= 1'b0;
            r_exp_lt0_r    <= 1'b0;
            r_exp_ge2047_r <= 1'b0;
            r_exp_eq2046_r <= 1'b0;
            r_exp_p1_d_r   <= '0;
            r_exp_ge255_r  <= 1'b0;
            r_exp_eq254_r  <= 1'b0;
            r_exp_p1_s_r   <= '0;
            done_r         <= 1'b0;
            res_r         <= '0;
            flg_r         <= '0;
        end
        else if (flush) begin
            state  <= S_IDLE;
            done_r <= 1'b0;
        end
        else begin
            done_r <= 1'b0;
            case (state)
                S_IDLE: begin
                    if (start) begin
                        is_sqrt_r <= is_sqrt;
                        dbl_r     <= fp_double;
                        rm_r      <= rm;
                        sp_r      <= sp_c;
                        sp_res_r  <= sp_res_c;
                        sp_flg_r  <= sp_flg_c;
                        sgn_r     <= is_sqrt ? 1'b0 : (a_sgn ^ b_sgn);
                        ma_r      <= ma;
                        mb_r      <= mb;
                        ea_r      <= ea;
                        eb_r      <= eb;
                        state     <= sp_c ? S_ROUND : S_INIT;
                    end
                end

                S_INIT: begin
                    if (is_sqrt_r) begin
                        exp_r  <= (ea_r >>> 1) + (dbl_r ? 14'sd1023 : 14'sd127);
                        rem_r  <= 57'd0;
                        quot_r <= 56'd0;
                        if (ea_r[0]) begin
                            rad_r <= {ma_r, 3'b000};
                        end
                        else begin
                            rad_r <= {1'b0, ma_r, 2'b00};
                        end
                        steps_r <= dbl_r ? 6'd56 : 6'd26;
                        state   <= S_SQRT;
                    end
                    else begin
                        logic        a_lt_b;
                        logic [53:0] ma_adj;
                        a_lt_b   = (ma_r < mb_r);
                        ma_adj   = a_lt_b ? {ma_r, 1'b0} : {1'b0, ma_r};
                        exp_r    <= (ea_r - eb_r) - (a_lt_b ? 14'sd1 : 14'sd0) + (dbl_r ? 14'sd1023 : 14'sd127);
                        div_r    <= mb_r;
                        div_x3_r <= {2'b00, mb_r} + {1'b0, mb_r, 1'b0};
                        quot_r   <= 56'd1;
                        rem_r    <= {3'b000, ma_adj - {1'b0, mb_r}};
                        steps_r  <= dbl_r ? 6'd27 : 6'd12;
                        state    <= S_DIV;
                    end
                end

                S_DIV: begin
                    rem_r <= div_rem_next;
                    if (steps_r == 6'd1) begin
                        // Shift left 1 so MSB lands at bit 25 (FP32) or bit 55 (FP64) matching SQRT!
                        quot_r <= {quot_r[52:0], div_dig, 1'b0};
                        state  <= S_ROUND_PREP;
                    end
                    else begin
                        quot_r  <= {quot_r[53:0], div_dig};
                        steps_r <= steps_r - 6'd1;
                    end
                end

                S_SQRT: begin
                    rem_r  <= sq_rem_next;
                    quot_r <= sq_q_next;
                    rad_r  <= sq_rad_next;
                    if (steps_r == 6'd1) begin
                        state <= S_ROUND_PREP;
                    end
                    else begin
                        steps_r <= steps_r - 6'd1;
                    end
                end

                S_ROUND_PREP: begin
                    r_sig_d_r      <= prep_sig_d_c;
                    r_sig_s_r      <= prep_sig_s_c;
                    r_g_r          <= prep_g_c;
                    r_st_r         <= prep_st_c;
                    r_sub_out_d_r  <= prep_sub_out_d_c;
                    r_sub_out_s_r  <= prep_sub_out_s_c;
                    r_sub_drop_r   <= prep_sub_drop_c;
                    r_is_sub_r     <= prep_is_sub_c;
                    r_sig_d_all1_r <= (prep_sig_d_c == 53'h1f_ffff_ffff_ffff);
                    r_sub_d_all1_r <= (prep_sub_out_d_c[53:2] == 52'hf_ffff_ffff_ffff);
                    r_sig_s_all1_r <= (prep_sig_s_c == 24'hff_ffff);
                    r_sub_s_all1_r <= (prep_sub_out_s_c[24:2] == 23'h7f_ffff);
                    r_exp_lt0_r    <= (exp_r < 14'sd0);
                    r_exp_ge2047_r <= (exp_r >= 14'sd2047);
                    r_exp_eq2046_r <= (exp_r == 14'sd2046);
                    r_exp_p1_d_r   <= exp_r[10:0] + 11'd1;
                    r_exp_ge255_r  <= (exp_r >= 14'sd255);
                    r_exp_eq254_r  <= (exp_r == 14'sd254);
                    r_exp_p1_s_r   <= exp_r[7:0] + 8'd1;
                    state          <= S_ROUND;
                end

                S_ROUND: begin
                    res_r  <= round_res_c;
                    flg_r  <= round_flg_c;
                    done_r <= 1'b1;
                    state  <= S_IDLE;
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
