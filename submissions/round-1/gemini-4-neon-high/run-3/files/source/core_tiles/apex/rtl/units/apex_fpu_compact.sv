`ifndef APEX_FPU_COMPACT_SV
`define APEX_FPU_COMPACT_SV
`include "core_uarch_pkg.vh"

// Compact iterative IEEE-754 Single (F) and Double (D) FPU for worker cores.
// Executes all multi-cycle FP instructions (FMADD, FMSUB, FNMSUB, FNMADD, FADD,
// FSUB, FMUL, FDIV, FSQRT, FCVT.W/WU.S/D, FCVT.S/D.W/WU, FCVT.S.D, FCVT.D.S)
// using one shared unpacker, one 27x27 tiled DSP multiplier, one iterative
// 16/4/1 shifter, one radix-2 div/sqrt subtractor, and one IEEE-754 rounder
// with tininess detected after rounding.
module apex_fpu_compact #(
    parameter int TAG_W = 8
) (
    input  logic                    clk,
    input  logic                    n_rst,
    input  logic                    flush,
    input  logic                    req_valid,
    output logic                    req_ready,
    input  core_uarch_pkg::fpu_op_t req_op,
    input  logic                    req_double,
    input  logic [2:0]              req_rm,     // resolved rounding mode 0..4
    input  logic [63:0]             req_a,
    input  logic [63:0]             req_b,
    input  logic [63:0]             req_c,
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

    localparam logic [31:0] CANON_NAN_S = 32'h7fc0_0000;
    localparam logic [63:0] CANON_NAN_D = 64'h7ff8_0000_0000_0000;

    typedef enum logic [4:0] {
        S_IDLE,
        S_UNPACK_B,
        S_UNPACK_C,
        S_DISPATCH,
        S_MUL0,
        S_MUL1,
        S_MUL2,
        S_MUL3,
        S_MUL4,
        S_ALIGN_PREP,
        S_SHIFT_R,
        S_ADD,
        S_NORM,
        S_SUB_PREP,
        S_DIVSQRT,
        S_ROUND,
        S_DONE
    } state_t;

    typedef struct packed {
        logic               sign;
        logic signed [12:0] exp;
        logic [52:0]        sig;
        logic               is_zero;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
    } unpacked_t;

    // Single shared unpacker for both SP and DP operands.
    function automatic unpacked_t unpack_fp(input logic [63:0] raw, input logic dbl);
        unpacked_t u;
        logic [31:0] sp;
        logic [10:0] e_raw;
        logic [51:0] f_raw;
        logic [5:0]  lz;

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
                u.exp = $signed({2'b0, e_raw}) - 13'sd1023;
                u.sig = {1'b1, f_raw};
            end
            else if (f_raw != 52'd0) begin
                lz = 6'd51;
                for (int i = 0; i < 52; i++) begin
                    if (f_raw[i]) begin
                        lz = 6'(51 - i);
                    end
                end
                u.exp = -13'sd1022 - $signed({7'b0, lz}) - 13'sd1;
                u.sig = {f_raw, 1'b0} << lz;
            end
        end
        else begin
            sp        = unbox_sp(raw);
            u.sign    = sp[31];
            e_raw     = {3'b0, sp[30:23]};
            f_raw     = {sp[22:0], 29'b0};
            u.is_nan  = (sp[30:23] == 8'hff) && (sp[22:0] != 23'd0);
            u.is_snan = u.is_nan && !sp[22];
            u.is_inf  = (sp[30:23] == 8'hff) && (sp[22:0] == 23'd0);
            u.is_zero = (sp[30:23] == 8'd0) && (sp[22:0] == 23'd0);
            if (sp[30:23] != 8'd0) begin
                u.exp = $signed({5'b0, sp[30:23]}) - 13'sd127;
                u.sig = {1'b1, sp[22:0], 29'b0};
            end
            else if (sp[22:0] != 23'd0) begin
                lz = 6'd22;
                for (int i = 0; i < 23; i++) begin
                    if (sp[i]) begin
                        lz = 6'(22 - i);
                    end
                end
                u.exp = -13'sd126 - $signed({7'b0, lz}) - 13'sd1;
                u.sig = ({sp[22:0], 1'b0} << lz) << 29;
            end
        end
        return u;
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

    state_t             state;
    fpu_op_t            op_r;
    logic               in_dbl_r;
    logic               out_dbl_r;
    logic               to_fp_r;
    logic [2:0]         rm_r;
    logic [TAG_W-1:0]   tag_r;

    logic [63:0]        raw_b_r;
    logic [63:0]        raw_c_r;

    unpacked_t          ua_r;
    unpacked_t          ub_r;
    unpacked_t          uc_r;

    // Shared datapath registers.
    logic               prod_sign_r;
    logic               c_sign_r;
    logic               prod_zero_r;
    logic               c_zero_r;
    logic signed [12:0] prod_exp_r;
    logic [105:0]       prod_acc_r;

    logic [161:0]       big_r;
    logic [162:0]       sh_reg;
    logic               sticky_r;
    logic [7:0]         sh_cnt_r;
    logic [1:0]         sh_next_r; // 0: S_ADD, 1: S_DONE (FP), 2: S_DONE (INT)

    logic               sign_r;
    logic signed [12:0] exp_r;
    logic               eff_sub_r;
    logic               is_sub_r;
    logic               unb_hits_r;
    logic               exact_zero_r;

    // Special / precomputed outputs.
    logic               spec_r;
    logic [63:0]        spec_fp_r;
    logic [31:0]        spec_int_r;
    logic [4:0]         spec_flags_r;

    // Shared radix-2 div/sqrt registers.
    logic               ds_is_sqrt_r;
    logic [55:0]        rem_r;
    logic [54:0]        div_r;
    logic [55:0]        quot_r;
    logic [55:0]        rad_r;
    logic [5:0]         steps_r;

    // Single 27x27 multiplier registered without async reset for DSP48E1 PREG absorption.
    logic [26:0]        mul_a_in;
    logic [26:0]        mul_b_in;
    logic [53:0]        mul_pp_r;

    always_comb begin
        mul_a_in = 27'd0;
        mul_b_in = 27'd0;
        case (state)
            S_MUL0: begin
                mul_a_in = ua_r.sig[26:0];
                mul_b_in = ub_r.sig[26:0];
            end
            S_MUL1: begin
                mul_a_in = ua_r.sig[26:0];
                mul_b_in = {1'b0, ub_r.sig[52:27]};
            end
            S_MUL2: begin
                mul_a_in = {1'b0, ua_r.sig[52:27]};
                mul_b_in = ub_r.sig[26:0];
            end
            S_MUL3: begin
                mul_a_in = {1'b0, ua_r.sig[52:27]};
                mul_b_in = {1'b0, ub_r.sig[52:27]};
            end
            default: begin
            end
        endcase
    end

    always_ff @(posedge clk) begin
        mul_pp_r <= mul_a_in * mul_b_in;
    end

    // Shared unpacker mux.
    logic [63:0] unpack_raw_in;
    logic        unpack_dbl_in;
    unpacked_t   unpacked_cur;

    always_comb begin
        if (state == S_IDLE) begin
            unpack_raw_in = req_a;
            unpack_dbl_in = (req_op == FPU_FCVT_S_D) ? 1'b1
                          : (req_op == FPU_FCVT_D_S) ? 1'b0 : req_double;
        end
        else if (state == S_UNPACK_B) begin
            unpack_raw_in = raw_b_r;
            unpack_dbl_in = in_dbl_r;
        end
        else begin
            unpack_raw_in = raw_c_r;
            unpack_dbl_in = in_dbl_r;
        end
        unpacked_cur = unpack_fp(unpack_raw_in, unpack_dbl_in);
    end

    // Shared radix-2 div/sqrt subtractor.
    logic [57:0] ds_lhs;
    logic [57:0] ds_rhs;
    logic [57:0] ds_diff;
    logic        ds_bit;
    logic [55:0] ds_next_rem;

    assign ds_lhs      = ds_is_sqrt_r ? {rem_r, rad_r[55:54]} : {1'b0, rem_r, 1'b0};
    assign ds_rhs      = ds_is_sqrt_r ? {quot_r, 2'b01}       : {3'b000, div_r};
    assign ds_diff     = ds_lhs - ds_rhs;
    assign ds_bit      = !ds_diff[57];
    assign ds_next_rem = ds_bit ? ds_diff[55:0] : ds_lhs[55:0];

    // Combinational FMA add/sub in S_ADD.
    logic [162:0] add_sum;
    logic         add_exact_zero;

    always_comb begin
        if (eff_sub_r) begin
            add_sum = {1'b0, big_r} - sh_reg - {162'd0, sticky_r};
        end
        else begin
            add_sum = {1'b0, big_r} + sh_reg;
        end
        add_exact_zero = (add_sum == 163'd0) && !sticky_r;
    end

    // Pipelined rounding (S_ROUND -> S_DONE) breaks 138-bit sticky OR + 54-bit
    // round adder + exponent overflow + pack across two balanced cycles.
    logic [31:0]        p_int_mag_r;
    logic               p_int_guard_r;
    logic               p_int_sticky_r;
    logic signed [12:0] p_biased_exp_r;
    logic [52:0]        p_mant_r;
    logic               p_guard_r;
    logic               p_sticky_r;

    logic [31:0]        s_int_mag_c;
    logic               s_int_guard_c;
    logic               s_int_sticky_c;
    logic signed [12:0] s_biased_exp_c;
    logic [52:0]        s_mant_c;
    logic               s_guard_c;
    logic               s_sticky_c;

    assign s_int_mag_c    = sh_reg[162:131];
    assign s_int_guard_c  = sh_reg[130];
    assign s_int_sticky_c = (|sh_reg[129:0]) || sticky_r;
    assign s_biased_exp_c = exp_r + (out_dbl_r ? 13'sd1023 : 13'sd127);
    assign s_mant_c       = out_dbl_r ? sh_reg[162:110] : {29'd0, sh_reg[162:139]};
    assign s_guard_c      = out_dbl_r ? sh_reg[109] : sh_reg[138];
    assign s_sticky_c     = (out_dbl_r ? (|sh_reg[108:0]) : (|sh_reg[137:0])) || sticky_r;

    logic [63:0]        final_fp_data;
    logic [31:0]        final_int_data;
    logic [4:0]         final_flags;
    logic               r_is_unsigned;
    logic               r_int_inc;
    logic [32:0]        r_rounded_mag;
    logic               r_overflow;
    logic               r_inexact;
    logic               r_inc;
    logic               r_to_inf;
    logic [53:0]        r_rounded;
    logic signed [12:0] r_out_exp;

    always_comb begin
        final_fp_data  = 64'd0;
        final_int_data = 32'd0;
        final_flags    = 5'd0;
        r_is_unsigned  = (op_r == FPU_FCVT_WU_F);
        r_int_inc      = round_inc(rm_r, sign_r, p_int_mag_r[0], p_int_guard_r, p_int_sticky_r);
        r_rounded_mag  = {1'b0, p_int_mag_r} + {32'd0, r_int_inc};
        r_overflow     = 1'b0;
        r_inexact      = p_guard_r || p_sticky_r;
        r_inc          = round_inc(rm_r, sign_r, p_mant_r[0], p_guard_r, p_sticky_r);
        r_to_inf       = (rm_r == 3'd0) || (rm_r == 3'd4) ||
                         (rm_r == 3'd2 && sign_r) || (rm_r == 3'd3 && !sign_r);
        r_rounded      = {1'b0, p_mant_r} + {53'd0, r_inc};
        r_out_exp      = 13'sd0;

        if (spec_r) begin
            final_fp_data  = spec_fp_r;
            final_int_data = spec_int_r;
            final_flags    = spec_flags_r;
        end
        else if (!to_fp_r) begin
            if (r_is_unsigned) begin
                if (sign_r) begin
                    if (r_rounded_mag != 33'd0) begin
                        r_overflow     = 1'b1;
                        final_int_data = 32'h0000_0000;
                    end
                    else begin
                        final_int_data = 32'h0000_0000;
                    end
                end
                else if (r_rounded_mag[32]) begin
                    r_overflow     = 1'b1;
                    final_int_data = 32'hffff_ffff;
                end
                else begin
                    final_int_data = r_rounded_mag[31:0];
                end
            end
            else begin
                if (sign_r) begin
                    if (r_rounded_mag > 33'h0_8000_0000) begin
                        r_overflow     = 1'b1;
                        final_int_data = 32'h8000_0000;
                    end
                    else begin
                        final_int_data = (~r_rounded_mag[31:0]) + 32'd1;
                    end
                end
                else if (r_rounded_mag > 33'h0_7fff_ffff) begin
                    r_overflow     = 1'b1;
                    final_int_data = 32'h7fff_ffff;
                end
                else begin
                    final_int_data = r_rounded_mag[31:0];
                end
            end

            if (r_overflow) begin
                final_flags[4] = 1'b1;
            end
            else begin
                final_flags[0] = p_int_guard_r || p_int_sticky_r;
            end
        end
        else if (exact_zero_r) begin
            final_fp_data = out_dbl_r ? {sign_r, 63'd0} : box_sp({sign_r, 31'd0});
            final_flags   = 5'd0;
        end
        else if (out_dbl_r) begin
            if (is_sub_r) begin
                if (r_rounded[52]) begin
                    final_fp_data  = {sign_r, 11'd1, 52'd0};
                    final_flags[1] = r_inexact && !unb_hits_r;
                    final_flags[0] = r_inexact;
                end
                else begin
                    final_fp_data  = {sign_r, 11'd0, r_rounded[51:0]};
                    final_flags[1] = r_inexact;
                    final_flags[0] = r_inexact;
                end
            end
            else begin
                r_out_exp = r_rounded[53] ? (p_biased_exp_r + 13'sd1) : p_biased_exp_r;
                if (r_out_exp >= 13'sd2047) begin
                    final_fp_data  = r_to_inf ? {sign_r, 11'h7ff, 52'd0}
                                              : {sign_r, 11'h7fe, 52'hf_ffff_ffff_ffff};
                    final_flags[2] = 1'b1;
                    final_flags[0] = 1'b1;
                end
                else begin
                    final_fp_data  = {sign_r, r_out_exp[10:0], r_rounded[53] ? r_rounded[52:1] : r_rounded[51:0]};
                    final_flags[0] = r_inexact;
                end
            end
        end
        else begin
            if (is_sub_r) begin
                if (r_rounded[23]) begin
                    final_fp_data  = box_sp({sign_r, 8'd1, 23'd0});
                    final_flags[1] = r_inexact && !unb_hits_r;
                    final_flags[0] = r_inexact;
                end
                else begin
                    final_fp_data  = box_sp({sign_r, 8'd0, r_rounded[22:0]});
                    final_flags[1] = r_inexact;
                    final_flags[0] = r_inexact;
                end
            end
            else begin
                r_out_exp = r_rounded[24] ? (p_biased_exp_r + 13'sd1) : p_biased_exp_r;
                if (r_out_exp >= 13'sd255) begin
                    final_fp_data  = box_sp(r_to_inf ? {sign_r, 8'hff, 23'd0}
                                                     : {sign_r, 8'hfe, 23'h7fffff});
                    final_flags[2] = 1'b1;
                    final_flags[0] = 1'b1;
                end
                else begin
                    final_fp_data  = box_sp({sign_r, r_out_exp[7:0], r_rounded[24] ? r_rounded[23:1] : r_rounded[22:0]});
                    final_flags[0] = r_inexact;
                end
            end
        end
    end

    // Registered outputs cut rounding/packing cleanly off the FP RF writeback path.
    logic               resp_valid_r;
    logic               resp_to_fp_r;
    logic [63:0]        resp_fp_r;
    logic [31:0]        resp_int_r;
    logic [4:0]         resp_flags_r;
    logic [TAG_W-1:0]   resp_tag_r;

    assign req_ready     = (state == S_IDLE) && !resp_valid_r;
    assign resp_valid    = resp_valid_r;
    assign resp_to_fp    = resp_to_fp_r;
    assign resp_fp_data  = resp_fp_r;
    assign resp_int_data = resp_int_r;
    assign resp_fflags   = resp_flags_r;
    assign resp_tag      = resp_tag_r;

    // -------------------------------------------------------------------------
    // Main Iterative Control FSM
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state        <= S_IDLE;
            op_r         <= FPU_FADD;
            in_dbl_r     <= 1'b0;
            out_dbl_r    <= 1'b0;
            to_fp_r      <= 1'b1;
            rm_r         <= 3'd0;
            tag_r        <= '0;
            raw_b_r      <= 64'd0;
            raw_c_r      <= 64'd0;
            ua_r         <= '0;
            ub_r         <= '0;
            uc_r         <= '0;
            prod_sign_r  <= 1'b0;
            c_sign_r     <= 1'b0;
            prod_zero_r  <= 1'b0;
            c_zero_r     <= 1'b0;
            prod_exp_r   <= 13'sd0;
            prod_acc_r   <= 106'd0;
            big_r        <= 162'd0;
            sh_reg       <= 163'd0;
            p_int_mag_r    <= 32'd0;
            p_int_guard_r  <= 1'b0;
            p_int_sticky_r <= 1'b0;
            p_biased_exp_r <= 13'sd0;
            p_mant_r       <= 53'd0;
            p_guard_r      <= 1'b0;
            p_sticky_r     <= 1'b0;
            sticky_r     <= 1'b0;
            sh_cnt_r     <= 8'd0;
            sh_next_r    <= 2'd0;
            sign_r       <= 1'b0;
            exp_r        <= 13'sd0;
            eff_sub_r    <= 1'b0;
            is_sub_r     <= 1'b0;
            unb_hits_r   <= 1'b0;
            exact_zero_r <= 1'b0;
            spec_r       <= 1'b0;
            spec_fp_r    <= 64'd0;
            spec_int_r   <= 32'd0;
            spec_flags_r <= 5'd0;
            ds_is_sqrt_r <= 1'b0;
            rem_r        <= 56'd0;
            div_r        <= 55'd0;
            quot_r       <= 56'd0;
            rad_r        <= 56'd0;
            steps_r      <= 6'd0;
            resp_valid_r <= 1'b0;
            resp_to_fp_r <= 1'b1;
            resp_fp_r    <= 64'd0;
            resp_int_r   <= 32'd0;
            resp_flags_r <= 5'd0;
            resp_tag_r   <= '0;
        end
        else if (flush) begin
            state        <= S_IDLE;
            resp_valid_r <= 1'b0;
        end
        else begin
            resp_valid_r <= 1'b0;
            case (state)
                S_IDLE: begin
                    if (req_valid) begin
                        op_r         <= req_op;
                        in_dbl_r     <= req_double;
                        out_dbl_r    <= (req_op == FPU_FCVT_S_D) ? 1'b0
                                      : (req_op == FPU_FCVT_D_S) ? 1'b1 : req_double;
                        to_fp_r      <= !(req_op inside {FPU_FCVT_W_F, FPU_FCVT_WU_F});
                        rm_r         <= req_rm;
                        tag_r        <= req_tag;
                        raw_b_r      <= req_b;
                        raw_c_r      <= req_c;
                        ua_r         <= unpacked_cur;
                        ub_r         <= '0;
                        uc_r         <= '0;
                        spec_r       <= 1'b0;
                        spec_fp_r    <= 64'd0;
                        spec_int_r   <= 32'd0;
                        spec_flags_r <= 5'd0;
                        exact_zero_r <= 1'b0;
                        is_sub_r     <= 1'b0;
                        unb_hits_r   <= 1'b0;
                        sticky_r     <= 1'b0;

                        if (req_op inside {FPU_FCVT_F_W, FPU_FCVT_F_WU}) begin
                            logic        is_u;
                            logic        s;
                            logic [31:0] mag;
                            is_u = (req_op == FPU_FCVT_F_WU);
                            s    = !is_u && req_int_a[31];
                            mag  = s ? (~req_int_a + 32'd1) : req_int_a;
                            sign_r <= s;
                            if (mag == 32'd0) begin
                                exact_zero_r <= 1'b1;
                                state        <= S_DONE;
                            end
                            else begin
                                sh_reg <= {mag, 131'd0};
                                exp_r  <= 13'sd31;
                                state  <= S_NORM;
                            end
                        end
                        else if (req_op inside {FPU_FSQRT, FPU_FCVT_W_F, FPU_FCVT_WU_F, FPU_FCVT_S_D, FPU_FCVT_D_S}) begin
                            state <= S_DISPATCH;
                        end
                        else begin
                            state <= S_UNPACK_B;
                        end
                    end
                end

                S_UNPACK_B: begin
                    ub_r <= unpacked_cur;
                    if (op_r inside {FPU_FMADD, FPU_FMSUB, FPU_FNMSUB, FPU_FNMADD}) begin
                        state <= S_UNPACK_C;
                    end
                    else begin
                        state <= S_DISPATCH;
                    end
                end

                S_UNPACK_C: begin
                    uc_r  <= unpacked_cur;
                    state <= S_DISPATCH;
                end

                S_DISPATCH: begin
                    case (op_r)
                        FPU_FCVT_W_F, FPU_FCVT_WU_F: begin
                            logic is_u;
                            is_u   = (op_r == FPU_FCVT_WU_F);
                            sign_r <= ua_r.sign;
                            if (ua_r.is_nan) begin
                                spec_r          <= 1'b1;
                                spec_flags_r[4] <= 1'b1;
                                spec_int_r      <= is_u ? 32'hffff_ffff : 32'h7fff_ffff;
                                state           <= S_DONE;
                            end
                            else if (ua_r.is_inf || ua_r.exp >= 13'sd32) begin
                                spec_r          <= 1'b1;
                                spec_flags_r[4] <= 1'b1;
                                if (is_u) begin
                                    spec_int_r <= ua_r.sign ? 32'h0000_0000 : 32'hffff_ffff;
                                end
                                else begin
                                    spec_int_r <= ua_r.sign ? 32'h8000_0000 : 32'h7fff_ffff;
                                end
                                state <= S_DONE;
                            end
                            else if (ua_r.is_zero) begin
                                spec_r     <= 1'b1;
                                spec_int_r <= 32'd0;
                                state      <= S_DONE;
                            end
                            else if (ua_r.exp < -13'sd1) begin
                                sh_reg   <= 163'd0;
                                sticky_r <= 1'b1;
                                state    <= S_ROUND;
                            end
                            else begin
                                logic [12:0] rsh_i;
                                rsh_i     = 13'(13'sd31 - ua_r.exp);
                                sh_reg    <= {ua_r.sig, 110'd0};
                                sticky_r  <= 1'b0;
                                sh_cnt_r  <= rsh_i[7:0];
                                sh_next_r <= 2'd2;
                                state     <= (rsh_i == 13'd0) ? S_ROUND : S_SHIFT_R;
                            end
                        end

                        FPU_FCVT_S_D, FPU_FCVT_D_S: begin
                            sign_r <= ua_r.sign;
                            if (ua_r.is_nan) begin
                                spec_r          <= 1'b1;
                                spec_flags_r[4] <= ua_r.is_snan;
                                spec_fp_r       <= out_dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                                state           <= S_DONE;
                            end
                            else if (ua_r.is_inf) begin
                                spec_r    <= 1'b1;
                                spec_fp_r <= out_dbl_r ? {ua_r.sign, 11'h7ff, 52'd0}
                                                       : box_sp({ua_r.sign, 8'hff, 23'd0});
                                state     <= S_DONE;
                            end
                            else if (ua_r.is_zero) begin
                                exact_zero_r <= 1'b1;
                                state        <= S_DONE;
                            end
                            else begin
                                sh_reg   <= {ua_r.sig, 110'd0};
                                sticky_r <= 1'b0;
                                exp_r    <= ua_r.exp;
                                state    <= S_SUB_PREP;
                            end
                        end

                        FPU_FDIV: begin
                            logic q_sign;
                            q_sign = ua_r.sign ^ ub_r.sign;
                            sign_r <= q_sign;
                            if (ua_r.is_nan || ub_r.is_nan) begin
                                spec_r          <= 1'b1;
                                spec_fp_r       <= out_dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                                spec_flags_r[4] <= ua_r.is_snan || ub_r.is_snan;
                                state           <= S_DONE;
                            end
                            else if ((ua_r.is_zero && ub_r.is_zero) || (ua_r.is_inf && ub_r.is_inf)) begin
                                spec_r          <= 1'b1;
                                spec_fp_r       <= out_dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                                spec_flags_r[4] <= 1'b1;
                                state           <= S_DONE;
                            end
                            else if (ub_r.is_zero) begin
                                spec_r          <= 1'b1;
                                spec_fp_r       <= out_dbl_r ? {q_sign, 11'h7ff, 52'd0}
                                                             : box_sp({q_sign, 8'hff, 23'd0});
                                spec_flags_r[3] <= 1'b1;
                                state           <= S_DONE;
                            end
                            else if (ua_r.is_inf) begin
                                spec_r    <= 1'b1;
                                spec_fp_r <= out_dbl_r ? {q_sign, 11'h7ff, 52'd0}
                                                       : box_sp({q_sign, 8'hff, 23'd0});
                                state     <= S_DONE;
                            end
                            else if (ua_r.is_zero || ub_r.is_inf) begin
                                exact_zero_r <= 1'b1;
                                state        <= S_DONE;
                            end
                            else begin
                                logic [54:0] num0;
                                logic [54:0] den0;
                                den0 = {2'b00, ub_r.sig};
                                if (ua_r.sig < ub_r.sig) begin
                                    num0  = {1'b0, ua_r.sig, 1'b0};
                                    exp_r <= ua_r.exp - ub_r.exp - 13'sd1;
                                end
                                else begin
                                    num0  = {2'b00, ua_r.sig};
                                    exp_r <= ua_r.exp - ub_r.exp;
                                end
                                ds_is_sqrt_r <= 1'b0;
                                div_r        <= den0;
                                rem_r        <= {1'b0, (num0 - den0)};
                                quot_r       <= 56'd1;
                                steps_r      <= out_dbl_r ? 6'd54 : 6'd25;
                                state        <= S_DIVSQRT;
                            end
                        end

                        FPU_FSQRT: begin
                            sign_r <= ua_r.sign;
                            if (ua_r.is_nan) begin
                                spec_r          <= 1'b1;
                                spec_fp_r       <= out_dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                                spec_flags_r[4] <= ua_r.is_snan;
                                state           <= S_DONE;
                            end
                            else if (ua_r.is_zero) begin
                                exact_zero_r <= 1'b1;
                                state        <= S_DONE;
                            end
                            else if (ua_r.sign) begin
                                spec_r          <= 1'b1;
                                spec_fp_r       <= out_dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                                spec_flags_r[4] <= 1'b1;
                                state           <= S_DONE;
                            end
                            else if (ua_r.is_inf) begin
                                spec_r    <= 1'b1;
                                spec_fp_r <= out_dbl_r ? {1'b0, 11'h7ff, 52'd0}
                                                       : box_sp({1'b0, 8'hff, 23'd0});
                                state     <= S_DONE;
                            end
                            else begin
                                ds_is_sqrt_r <= 1'b1;
                                exp_r        <= ua_r.exp >>> 1;
                                rad_r        <= ua_r.exp[0] ? {ua_r.sig, 3'b000} : {1'b0, ua_r.sig, 2'b00};
                                rem_r        <= 56'd0;
                                quot_r       <= 56'd0;
                                steps_r      <= out_dbl_r ? 6'd55 : 6'd26;
                                state        <= S_DIVSQRT;
                            end
                        end

                        default: begin
                            // FMA / FADD / FSUB / FMUL mapped onto A*B + C.
                            unpacked_t a_eff;
                            unpacked_t b_eff;
                            unpacked_t c_eff;
                            logic      ps;
                            logic      cs;
                            logic      mul_inv;
                            logic      any_snan;
                            logic      any_nan;
                            logic      p_inf;
                            logic      p_zero;
                            logic      z_sign;

                            a_eff = ua_r;
                            b_eff = ub_r;
                            c_eff = uc_r;

                            if (op_r == FPU_FADD || op_r == FPU_FSUB) begin
                                b_eff      = '0;
                                b_eff.sig  = {1'b1, 52'd0};
                                c_eff      = ub_r;
                            end
                            else if (op_r == FPU_FMUL) begin
                                c_eff         = '0;
                                c_eff.sign    = ua_r.sign ^ ub_r.sign;
                                c_eff.is_zero = 1'b1;
                            end

                            ps = a_eff.sign ^ b_eff.sign;
                            cs = c_eff.sign;
                            case (op_r)
                                FPU_FMSUB, FPU_FSUB: cs = ~cs;
                                FPU_FNMSUB:          ps = ~ps;
                                FPU_FNMADD: begin
                                    ps = ~ps;
                                    cs = ~cs;
                                end
                                default: begin
                                end
                            endcase

                            mul_inv  = (a_eff.is_zero && b_eff.is_inf) || (a_eff.is_inf && b_eff.is_zero);
                            any_snan = a_eff.is_snan || b_eff.is_snan || c_eff.is_snan;
                            any_nan  = a_eff.is_nan  || b_eff.is_nan  || c_eff.is_nan;
                            p_inf    = (a_eff.is_inf || b_eff.is_inf) && !mul_inv;
                            p_zero   = (a_eff.is_zero || b_eff.is_zero) && !mul_inv;
                            z_sign   = (ps == cs) ? ps : (rm_r == 3'd2);

                            prod_sign_r <= ps;
                            c_sign_r    <= cs;
                            prod_zero_r <= a_eff.is_zero || b_eff.is_zero;
                            c_zero_r    <= c_eff.is_zero;
                            prod_exp_r  <= a_eff.exp + b_eff.exp;
                            uc_r        <= c_eff;

                            if (any_nan || mul_inv) begin
                                spec_r          <= 1'b1;
                                spec_fp_r       <= out_dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                                spec_flags_r[4] <= any_snan || mul_inv;
                                state           <= S_DONE;
                            end
                            else if (p_inf && c_eff.is_inf) begin
                                spec_r <= 1'b1;
                                if (ps != cs) begin
                                    spec_fp_r       <= out_dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                                    spec_flags_r[4] <= 1'b1;
                                end
                                else begin
                                    spec_fp_r <= out_dbl_r ? {ps, 11'h7ff, 52'd0}
                                                           : box_sp({ps, 8'hff, 23'd0});
                                end
                                state <= S_DONE;
                            end
                            else if (p_inf) begin
                                spec_r    <= 1'b1;
                                spec_fp_r <= out_dbl_r ? {ps, 11'h7ff, 52'd0}
                                                       : box_sp({ps, 8'hff, 23'd0});
                                state     <= S_DONE;
                            end
                            else if (c_eff.is_inf) begin
                                spec_r    <= 1'b1;
                                spec_fp_r <= out_dbl_r ? {cs, 11'h7ff, 52'd0}
                                                       : box_sp({cs, 8'hff, 23'd0});
                                state     <= S_DONE;
                            end
                            else if (p_zero && c_eff.is_zero) begin
                                sign_r       <= z_sign;
                                exact_zero_r <= 1'b1;
                                state        <= S_DONE;
                            end
                            else if (op_r == FPU_FADD || op_r == FPU_FSUB) begin
                                // Bypass 53x53 multiplier for FADD/FSUB: prod = {1'b0, ua.sig, 52'd0}.
                                prod_acc_r <= {1'b0, a_eff.sig, 52'd0};
                                state      <= S_ALIGN_PREP;
                            end
                            else if (p_zero) begin
                                prod_acc_r <= 106'd0;
                                state      <= S_ALIGN_PREP;
                            end
                            else begin
                                prod_acc_r <= 106'd0;
                                state      <= S_MUL0;
                            end
                        end
                    endcase
                end

                // 4-cycle 27x27 tiled multiply -> 106-bit product in prod_acc_r.
                S_MUL0: begin
                    state <= S_MUL1;
                end

                S_MUL1: begin
                    prod_acc_r <= {52'd0, mul_pp_r};
                    state      <= S_MUL2;
                end

                S_MUL2: begin
                    prod_acc_r <= prod_acc_r + ({52'd0, mul_pp_r} << 27);
                    state      <= S_MUL3;
                end

                S_MUL3: begin
                    prod_acc_r <= prod_acc_r + ({52'd0, mul_pp_r} << 27);
                    state      <= S_MUL4;
                end

                S_MUL4: begin
                    prod_acc_r <= prod_acc_r + ({mul_pp_r[51:0], 54'd0});
                    state      <= S_ALIGN_PREP;
                end

                S_ALIGN_PREP: begin
                    logic [105:0]       p_norm;
                    logic signed [12:0] p_exp;
                    logic [105:0]       c_norm;
                    logic signed [12:0] c_exp;
                    logic               p_larger;
                    logic [12:0]        diff_mag;
                    logic [105:0]       small_norm;

                    if (prod_zero_r) begin
                        p_norm = 106'd0;
                        p_exp  = -13'sd4000;
                    end
                    else if (prod_acc_r[105]) begin
                        p_norm = prod_acc_r;
                        p_exp  = prod_exp_r + 13'sd1;
                    end
                    else begin
                        p_norm = {prod_acc_r[104:0], 1'b0};
                        p_exp  = prod_exp_r;
                    end

                    if (c_zero_r) begin
                        c_norm = 106'd0;
                        c_exp  = -13'sd4000;
                    end
                    else begin
                        c_norm = {uc_r.sig, 53'd0};
                        c_exp  = uc_r.exp;
                    end

                    if (c_zero_r) begin
                        p_larger = 1'b1;
                    end
                    else if (prod_zero_r) begin
                        p_larger = 1'b0;
                    end
                    else if (p_exp != c_exp) begin
                        p_larger = (p_exp > c_exp);
                    end
                    else begin
                        p_larger = (p_norm >= c_norm);
                    end

                    if (p_larger) begin
                        exp_r      <= p_exp;
                        sign_r     <= prod_sign_r;
                        big_r      <= {p_norm, 56'd0};
                        small_norm  = c_norm;
                        diff_mag    = c_zero_r ? 13'd200 : 13'(p_exp - c_exp);
                    end
                    else begin
                        exp_r      <= c_exp;
                        sign_r     <= c_sign_r;
                        big_r      <= {c_norm, 56'd0};
                        small_norm  = p_norm;
                        diff_mag    = prod_zero_r ? 13'd200 : 13'(c_exp - p_exp);
                    end

                    eff_sub_r <= (prod_sign_r != c_sign_r) && !prod_zero_r && !c_zero_r;
                    sh_next_r <= 2'd0;

                    if (diff_mag >= 13'd162) begin
                        sh_reg   <= 163'd0;
                        sticky_r <= (small_norm != 106'd0);
                        state    <= S_ADD;
                    end
                    else if (diff_mag == 13'd0) begin
                        sh_reg   <= {1'b0, small_norm, 56'd0};
                        sticky_r <= 1'b0;
                        state    <= S_ADD;
                    end
                    else begin
                        sh_reg   <= {1'b0, small_norm, 56'd0};
                        sticky_r <= 1'b0;
                        sh_cnt_r <= diff_mag[7:0];
                        state    <= S_SHIFT_R;
                    end
                end

                // Shared iterative 16/4/1 sticky right-shifter (alignment, subnormals, FCVT.W.F).
                S_SHIFT_R: begin
                    if (sh_cnt_r >= 8'd16) begin
                        sticky_r <= sticky_r || (|sh_reg[15:0]);
                        sh_reg   <= {16'd0, sh_reg[162:16]};
                        sh_cnt_r <= sh_cnt_r - 8'd16;
                        if (sh_cnt_r == 8'd16) begin
                            state <= (sh_next_r == 2'd0) ? S_ADD : S_ROUND;
                        end
                    end
                    else if (sh_cnt_r >= 8'd4) begin
                        sticky_r <= sticky_r || (|sh_reg[3:0]);
                        sh_reg   <= {4'd0, sh_reg[162:4]};
                        sh_cnt_r <= sh_cnt_r - 8'd4;
                        if (sh_cnt_r == 8'd4) begin
                            state <= (sh_next_r == 2'd0) ? S_ADD : S_ROUND;
                        end
                    end
                    else begin
                        sticky_r <= sticky_r || sh_reg[0];
                        sh_reg   <= {1'b0, sh_reg[162:1]};
                        sh_cnt_r <= sh_cnt_r - 8'd1;
                        if (sh_cnt_r == 8'd1) begin
                            state <= (sh_next_r == 2'd0) ? S_ADD : S_ROUND;
                        end
                    end
                end

                S_ADD: begin
                    if (add_exact_zero) begin
                        exact_zero_r <= 1'b1;
                        sign_r       <= (rm_r == 3'd2);
                        state        <= S_DONE;
                    end
                    else begin
                        sh_reg <= add_sum;
                        exp_r  <= exp_r + 13'sd1;
                        state  <= S_NORM;
                    end
                end

                // Shared iterative 16/4/1 normalizer (replaces 163-bit LZC + barrel left-shifter).
                S_NORM: begin
                    if (sh_reg[162]) begin
                        state <= S_SUB_PREP;
                    end
                    else if (sh_reg[162:147] == 16'd0) begin
                        sh_reg <= {sh_reg[146:0], 16'd0};
                        exp_r  <= exp_r - 13'sd16;
                    end
                    else if (sh_reg[162:159] == 4'd0) begin
                        sh_reg <= {sh_reg[158:0], 4'd0};
                        exp_r  <= exp_r - 13'sd4;
                    end
                    else begin
                        sh_reg <= {sh_reg[161:0], 1'b0};
                        exp_r  <= exp_r - 13'sd1;
                    end
                end

                S_SUB_PREP: begin
                    logic signed [12:0] biased_e;
                    logic [12:0]        rsh_f;
                    logic               unb_all_ones;
                    logic               unb_r;
                    logic               unb_s;
                    logic               unb_inc;

                    biased_e = exp_r + (out_dbl_r ? 13'sd1023 : 13'sd127);
                    rsh_f    = 13'sd1 - biased_e;

                    if (out_dbl_r) begin
                        unb_all_ones = &sh_reg[162:110];
                        unb_r        = sh_reg[109];
                        unb_s        = (|sh_reg[108:0]) || sticky_r;
                    end
                    else begin
                        unb_all_ones = &sh_reg[162:139];
                        unb_r        = sh_reg[138];
                        unb_s        = (|sh_reg[137:0]) || sticky_r;
                    end
                    unb_inc = round_inc(rm_r, sign_r, 1'b1, unb_r, unb_s);

                    if (biased_e <= 13'sd0) begin
                        is_sub_r   <= 1'b1;
                        unb_hits_r <= (biased_e == 13'sd0) && unb_all_ones && unb_inc;
                        sh_next_r  <= 2'd1;
                        if (rsh_f >= (out_dbl_r ? 13'sd55 : 13'sd26)) begin
                            sh_reg   <= 163'd0;
                            sticky_r <= 1'b1;
                            state    <= S_ROUND;
                        end
                        else begin
                            sh_cnt_r <= rsh_f[7:0];
                            state    <= S_SHIFT_R;
                        end
                    end
                    else begin
                        is_sub_r   <= 1'b0;
                        unb_hits_r <= 1'b0;
                        state      <= S_ROUND;
                    end
                end

                S_DIVSQRT: begin
                    logic [55:0] next_q;
                    next_q = {quot_r[54:0], ds_bit};
                    rem_r  <= ds_next_rem;
                    quot_r <= next_q;
                    if (ds_is_sqrt_r) begin
                        rad_r <= {rad_r[53:0], 2'b00};
                    end
                    if (steps_r == 6'd1) begin
                        sh_reg   <= out_dbl_r ? {next_q[54:0], 108'd0} : {next_q[25:0], 137'd0};
                        sticky_r <= (ds_next_rem != 56'd0);
                        state    <= S_SUB_PREP;
                    end
                    else begin
                        steps_r <= steps_r - 6'd1;
                    end
                end

                S_ROUND: begin
                    p_int_mag_r    <= s_int_mag_c;
                    p_int_guard_r  <= s_int_guard_c;
                    p_int_sticky_r <= s_int_sticky_c;
                    p_biased_exp_r <= s_biased_exp_c;
                    p_mant_r       <= s_mant_c;
                    p_guard_r      <= s_guard_c;
                    p_sticky_r     <= s_sticky_c;
                    state          <= S_DONE;
                end

                S_DONE: begin
                    resp_valid_r <= 1'b1;
                    resp_to_fp_r <= to_fp_r;
                    resp_fp_r    <= final_fp_data;
                    resp_int_r   <= final_int_data;
                    resp_flags_r <= final_flags;
                    resp_tag_r   <= tag_r;
                    state        <= S_IDLE;
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
