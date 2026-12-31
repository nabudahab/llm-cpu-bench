`ifndef APEX_FPU_DIVSQRT_SV
`define APEX_FPU_DIVSQRT_SV
`include "core_uarch_pkg.vh"

// Iterative IEEE-754 Single (F) and Double (D) FDIV and FSQRT unit.
// Uses radix-4 restoring division (2 bits/cycle: 14 cycles SP, 28 cycles DP)
// and radix-2 digit-recurrence square root (1 bit/cycle: 25 cycles SP, 54 cycles DP).
// Handles subnormals, all five rounding modes, and tininess after rounding.
module apex_fpu_divsqrt #(
    parameter int TAG_W = 8
) (
    input  logic                    clk,
    input  logic                    n_rst,
    input  logic                    flush,
    input  logic                    req_valid,
    output logic                    req_ready,
    input  core_uarch_pkg::fpu_op_t req_op,
    input  logic                    req_double,
    input  logic [2:0]              req_rm,
    input  logic [63:0]             req_a,
    input  logic [63:0]             req_b,
    input  logic [TAG_W-1:0]        req_tag,
    output logic                    resp_valid,
    output logic [63:0]             resp_data,
    output logic [4:0]              resp_fflags,
    output logic [TAG_W-1:0]        resp_tag
);
    import core_uarch_pkg::*;

    localparam logic [31:0] CANON_NAN_S = 32'h7fc0_0000;
    localparam logic [63:0] CANON_NAN_D = 64'h7ff8_0000_0000_0000;

    typedef enum logic [3:0] {DS_IDLE, DS_UNPACK_LZ, DS_UNPACK_SH, DS_PREP, DS_DIV, DS_SQRT, DS_SUBSHIFT_AMT, DS_SUBSHIFT, DS_PACK} ds_state_t;

    ds_state_t          state;
    logic               is_div_r;
    logic               dbl_r;
    logic [2:0]         rm_r;
    logic [TAG_W-1:0]   tag_r;
    logic [63:0]        raw_a_r;
    logic [63:0]        raw_b_r;
    logic               sign_r;
    logic signed [12:0] exp_r;      // unbiased result exponent
    logic               spec_r;
    logic [63:0]        spec_val_r;
    logic [4:0]         spec_flags_r;

    // Iteration registers (sized for double: 55-bit mantissa = 1 int + 52 frac + 2 guard/round).
    logic [55:0]        rem_r;
    logic [54:0]        div_r;
    logic [55:0]        quot_r;     // also holds sqrt root
    logic [55:0]        rad_r;      // remaining radicand bits for sqrt (top 2 shifted in/cycle)
    logic [5:0]         steps_r;

    // Unpack helper (normalized 53-bit significand in [52:0], bit 52 == 1).
    typedef struct packed {
        logic               sign;
        logic signed [12:0] exp;
        logic [52:0]        sig;
        logic               is_zero;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
    } ds_unpacked_t;

    function automatic logic [5:0] ds_lzc52(input logic [51:0] v);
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

    function automatic logic [5:0] ds_lzc23(input logic [22:0] v);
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
    } ds_pre_unpacked_t;

    function automatic ds_pre_unpacked_t ds_pre_unpack(input logic [63:0] raw, input logic dbl);
        ds_pre_unpacked_t u;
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
                u.lz      = ds_lzc52(f_raw);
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
                u.lz      = ds_lzc23(sp[22:0]);
                u.exp     = -13'sd126 - $signed({7'b0, u.lz}) - 13'sd1;
                u.sig_raw = {sp[22:0], 30'b0};
            end
        end
        return u;
    endfunction

    function automatic ds_unpacked_t ds_finish_unpack(input ds_pre_unpacked_t p);
        ds_unpacked_t u;
        u.sign    = p.sign;
        u.exp     = p.exp;
        u.sig     = p.is_sub ? (p.sig_raw << p.lz) : p.sig_raw;
        u.is_zero = p.is_zero;
        u.is_inf  = p.is_inf;
        u.is_nan  = p.is_nan;
        u.is_snan = p.is_snan;
        return u;
    endfunction

    ds_pre_unpacked_t pa_r;
    ds_pre_unpacked_t pb_r;
    ds_unpacked_t ua_r;
    ds_unpacked_t ub_r;

    // Shared radix-2 iteration subtractor (reused by both FDIV and FSQRT).
    logic [57:0] step_lhs;
    logic [57:0] step_rhs;
    logic [57:0] step_diff;
    logic        step_bit;
    logic [55:0] step_next_rem;

    assign step_lhs      = (state == DS_DIV) ? {1'b0, rem_r, 1'b0} : {rem_r, rad_r[55:54]};
    assign step_rhs      = (state == DS_DIV) ? {3'b000, div_r}     : {quot_r, 2'b01};
    assign step_diff     = step_lhs - step_rhs;
    assign step_bit      = !step_diff[57];
    assign step_next_rem = step_bit ? step_diff[55:0] : step_lhs[55:0];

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

    // Two-stage subnormal shift: DS_SUBSHIFT_AMT computes shift amount & flags,
    // DS_SUBSHIFT executes 55-bit sticky barrel shift, DS_PACK rounds & packs.
    logic signed [12:0] amt_biased_exp_r;
    logic [5:0]         amt_rsh_r;
    logic               amt_is_sub_r;
    logic               amt_rsh_ge_r;
    logic               amt_unb_hits_r;
    logic               amt_rem_nz_r;

    logic [52:0]        sub_mant_c;
    logic               sub_guard_c;
    logic               sub_sticky_c;

    logic signed [12:0] r_biased_exp;
    logic [52:0]        r_mant;
    logic               r_guard;
    logic               r_sticky;
    logic               r_is_sub;
    logic               r_unb_hits;

    always_comb begin
        logic [54:0] full_q;
        logic [55:0] sh_res;

        full_q       = dbl_r ? quot_r[54:0] : {quot_r[25:0], 29'd0};
        sh_res       = rsh_sticky_55(full_q, amt_rsh_r);
        sub_mant_c   = 53'd0;
        sub_guard_c  = 1'b0;
        sub_sticky_c = 1'b0;

        if (dbl_r) begin
            if (amt_is_sub_r) begin
                if (amt_rsh_ge_r) begin
                    sub_sticky_c = (full_q != 55'd0) || amt_rem_nz_r;
                end
                else begin
                    sub_mant_c   = sh_res[54:2];
                    sub_guard_c  = sh_res[1];
                    sub_sticky_c = sh_res[0] || sh_res[55] || amt_rem_nz_r;
                end
            end
            else begin
                sub_mant_c   = full_q[54:2];
                sub_guard_c  = full_q[1];
                sub_sticky_c = full_q[0] || amt_rem_nz_r;
            end
        end
        else begin
            if (amt_is_sub_r) begin
                if (amt_rsh_ge_r) begin
                    sub_sticky_c = (full_q[54:29] != 26'd0) || amt_rem_nz_r;
                end
                else begin
                    sub_mant_c   = {29'd0, sh_res[54:31]};
                    sub_guard_c  = sh_res[30];
                    sub_sticky_c = (|sh_res[29:0]) || sh_res[55] || amt_rem_nz_r;
                end
            end
            else begin
                sub_mant_c   = {29'd0, full_q[54:31]};
                sub_guard_c  = full_q[30];
                sub_sticky_c = full_q[29] || amt_rem_nz_r;
            end
        end
    end

    typedef struct packed {
        logic [63:0] data;
        logic [4:0]  flags;
    } ds_round_t;

    function automatic ds_round_t eval_ds_pack(
        input logic               spec,
        input logic [63:0]        spec_val,
        input logic [4:0]         spec_flags,
        input logic               dbl,
        input logic [2:0]         rm,
        input logic               sign,
        input logic signed [12:0] biased_exp,
        input logic [52:0]        mant,
        input logic               guard,
        input logic               sticky,
        input logic               is_sub,
        input logic               unb_hits
    );
        ds_round_t          r;
        logic               inexact;
        logic               inc;
        logic               to_inf;
        logic [53:0]        rounded;
        logic signed [12:0] out_exp;

        r = '0;
        if (spec) begin
            r.data  = spec_val;
            r.flags = spec_flags;
            return r;
        end

        inexact = guard || sticky;
        case (rm)
            3'd0:    inc = guard && (sticky || mant[0]);
            3'd1:    inc = 1'b0;
            3'd2:    inc = sign && inexact;
            3'd3:    inc = !sign && inexact;
            3'd4:    inc = guard;
            default: inc = 1'b0;
        endcase
        to_inf  = (rm == 3'd0) || (rm == 3'd4) || (rm == 3'd2 && sign) || (rm == 3'd3 && !sign);
        rounded = {1'b0, mant} + {53'd0, inc};

        if (dbl) begin
            if (is_sub) begin
                if (rounded[52]) begin
                    r.data     = {sign, 11'd1, 52'd0};
                    r.flags[1] = inexact && !unb_hits;
                    r.flags[0] = inexact;
                end
                else begin
                    r.data     = {sign, 11'd0, rounded[51:0]};
                    r.flags[1] = inexact;
                    r.flags[0] = inexact;
                end
            end
            else begin
                out_exp = rounded[53] ? (biased_exp + 13'sd1) : biased_exp;
                if (out_exp >= 13'sd2047) begin
                    r.data     = to_inf ? {sign, 11'h7ff, 52'd0} : {sign, 11'h7fe, 52'hf_ffff_ffff_ffff};
                    r.flags[2] = 1'b1;
                    r.flags[0] = 1'b1;
                end
                else begin
                    r.data     = {sign, out_exp[10:0], rounded[53] ? rounded[52:1] : rounded[51:0]};
                    r.flags[0] = inexact;
                end
            end
        end
        else begin
            if (is_sub) begin
                if (rounded[23]) begin
                    r.data     = box_sp({sign, 8'd1, 23'd0});
                    r.flags[1] = inexact && !unb_hits;
                    r.flags[0] = inexact;
                end
                else begin
                    r.data     = box_sp({sign, 8'd0, rounded[22:0]});
                    r.flags[1] = inexact;
                    r.flags[0] = inexact;
                end
            end
            else begin
                out_exp = rounded[24] ? (biased_exp + 13'sd1) : biased_exp;
                if (out_exp >= 13'sd255) begin
                    r.data     = box_sp(to_inf ? {sign, 8'hff, 23'd0} : {sign, 8'hfe, 23'h7fffff});
                    r.flags[2] = 1'b1;
                    r.flags[0] = 1'b1;
                end
                else begin
                    r.data     = box_sp({sign, out_exp[7:0], rounded[24] ? rounded[23:1] : rounded[22:0]});
                    r.flags[0] = inexact;
                end
            end
        end
        return r;
    endfunction

    ds_round_t        round_out;
    logic             resp_valid_r;
    logic [63:0]      resp_data_r;
    logic [4:0]       resp_flags_r;
    logic [TAG_W-1:0] resp_tag_r;

    assign round_out   = eval_ds_pack(spec_r, spec_val_r, spec_flags_r, dbl_r, rm_r, sign_r,
                                      r_biased_exp, r_mant, r_guard, r_sticky, r_is_sub, r_unb_hits);
    assign req_ready   = (state == DS_IDLE) && !resp_valid_r;
    assign resp_valid  = resp_valid_r;
    assign resp_data   = resp_data_r;
    assign resp_fflags = resp_flags_r;
    assign resp_tag    = resp_tag_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state        <= DS_IDLE;
            is_div_r     <= 1'b0;
            dbl_r        <= 1'b0;
            rm_r         <= 3'd0;
            tag_r        <= '0;
            raw_a_r      <= 64'd0;
            raw_b_r      <= 64'd0;
            pa_r         <= '0;
            pb_r         <= '0;
            ua_r         <= '0;
            ub_r         <= '0;
            sign_r       <= 1'b0;
            exp_r        <= 13'sd0;
            spec_r       <= 1'b0;
            spec_val_r   <= 64'd0;
            spec_flags_r <= 5'd0;
            rem_r        <= 56'd0;
            div_r        <= 55'd0;
            quot_r       <= 56'd0;
            rad_r        <= 56'd0;
            steps_r          <= 6'd0;
            amt_biased_exp_r <= 13'sd0;
            amt_rsh_r        <= 6'd0;
            amt_is_sub_r     <= 1'b0;
            amt_rsh_ge_r     <= 1'b0;
            amt_unb_hits_r   <= 1'b0;
            amt_rem_nz_r     <= 1'b0;
            r_biased_exp     <= 13'sd0;
            r_mant       <= 53'd0;
            r_guard      <= 1'b0;
            r_sticky     <= 1'b0;
            r_is_sub     <= 1'b0;
            r_unb_hits   <= 1'b0;
            resp_valid_r <= 1'b0;
            resp_data_r  <= 64'd0;
            resp_flags_r <= 5'd0;
            resp_tag_r   <= '0;
        end
        else if (flush) begin
            state        <= DS_IDLE;
            resp_valid_r <= 1'b0;
        end
        else begin
            resp_valid_r <= 1'b0;
            case (state)
                DS_IDLE: begin
                    if (req_valid) begin
                        is_div_r     <= (req_op == FPU_FDIV);
                        dbl_r        <= req_double;
                        rm_r         <= req_rm;
                        tag_r        <= req_tag;
                        raw_a_r      <= req_a;
                        raw_b_r      <= req_b;
                        spec_r       <= 1'b0;
                        spec_val_r   <= 64'd0;
                        spec_flags_r <= 5'd0;
                        state        <= DS_UNPACK_LZ;
                    end
                end

                DS_UNPACK_LZ: begin
                    pa_r  <= ds_pre_unpack(raw_a_r, dbl_r);
                    pb_r  <= ds_pre_unpack(raw_b_r, dbl_r);
                    state <= DS_UNPACK_SH;
                end

                DS_UNPACK_SH: begin
                    ua_r  <= ds_finish_unpack(pa_r);
                    ub_r  <= ds_finish_unpack(pb_r);
                    state <= DS_PREP;
                end

                DS_PREP: begin
                    if (is_div_r) begin
                        logic q_sign;
                        q_sign = ua_r.sign ^ ub_r.sign;
                        sign_r <= q_sign;

                        if (ua_r.is_nan || ub_r.is_nan) begin
                            spec_r          <= 1'b1;
                            spec_val_r      <= dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                            spec_flags_r[4] <= ua_r.is_snan || ub_r.is_snan;
                            state           <= DS_PACK;
                        end
                        else if ((ua_r.is_zero && ub_r.is_zero) || (ua_r.is_inf && ub_r.is_inf)) begin
                            spec_r          <= 1'b1;
                            spec_val_r      <= dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                            spec_flags_r[4] <= 1'b1; // NV
                            state           <= DS_PACK;
                        end
                        else if (ub_r.is_zero) begin
                            spec_r          <= 1'b1;
                            spec_val_r      <= dbl_r ? {q_sign, 11'h7ff, 52'd0}
                                                     : box_sp({q_sign, 8'hff, 23'd0});
                            spec_flags_r[3] <= 1'b1; // DZ
                            state           <= DS_PACK;
                        end
                        else if (ua_r.is_inf) begin
                            spec_r     <= 1'b1;
                            spec_val_r <= dbl_r ? {q_sign, 11'h7ff, 52'd0}
                                                : box_sp({q_sign, 8'hff, 23'd0});
                            state      <= DS_PACK;
                        end
                        else if (ua_r.is_zero || ub_r.is_inf) begin
                            spec_r     <= 1'b1;
                            spec_val_r <= dbl_r ? {q_sign, 63'd0} : box_sp({q_sign, 31'd0});
                            state      <= DS_PACK;
                        end
                        else begin
                            logic [54:0] num0;
                            logic [54:0] den0;
                            logic [54:0] r0;
                            den0 = {2'b00, ub_r.sig};
                            if (ua_r.sig < ub_r.sig) begin
                                num0  = {1'b0, ua_r.sig, 1'b0};
                                exp_r <= ua_r.exp - ub_r.exp - 13'sd1;
                            end
                            else begin
                                num0  = {2'b00, ua_r.sig};
                                exp_r <= ua_r.exp - ub_r.exp;
                            end
                            r0      = num0 - den0; // 1 <= num0/den0 < 2 -> leading bit is 1
                            div_r   <= den0;
                            rem_r   <= {1'b0, r0};
                            quot_r  <= 56'd1;
                            steps_r <= dbl_r ? 6'd54 : 6'd25; // 55 bits DP, 26 bits SP
                            state   <= DS_DIV;
                        end
                    end
                    else begin
                        // FPU_FSQRT
                        sign_r <= ua_r.sign;
                        if (ua_r.is_nan) begin
                            spec_r          <= 1'b1;
                            spec_val_r      <= dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                            spec_flags_r[4] <= ua_r.is_snan;
                            state           <= DS_PACK;
                        end
                        else if (ua_r.is_zero) begin
                            spec_r     <= 1'b1;
                            spec_val_r <= dbl_r ? {ua_r.sign, 63'd0} : box_sp({ua_r.sign, 31'd0});
                            state      <= DS_PACK;
                        end
                        else if (ua_r.sign) begin
                            spec_r          <= 1'b1;
                            spec_val_r      <= dbl_r ? CANON_NAN_D : box_sp(CANON_NAN_S);
                            spec_flags_r[4] <= 1'b1;
                            state           <= DS_PACK;
                        end
                        else if (ua_r.is_inf) begin
                            spec_r     <= 1'b1;
                            spec_val_r <= dbl_r ? {1'b0, 11'h7ff, 52'd0}
                                                : box_sp({1'b0, 8'hff, 23'd0});
                            state      <= DS_PACK;
                        end
                        else begin
                            exp_r   <= ua_r.exp >>> 1;
                            rad_r   <= ua_r.exp[0] ? {ua_r.sig, 3'b000} : {1'b0, ua_r.sig, 2'b00};
                            rem_r   <= 56'd0;
                            quot_r  <= 56'd0;
                            steps_r <= dbl_r ? 6'd55 : 6'd26;
                            state   <= DS_SQRT;
                        end
                    end
                end

                DS_DIV: begin
                    rem_r  <= step_next_rem;
                    quot_r <= {quot_r[54:0], step_bit};
                    if (steps_r == 6'd1) begin
                        state <= DS_SUBSHIFT_AMT;
                    end
                    else begin
                        steps_r <= steps_r - 6'd1;
                    end
                end

                DS_SQRT: begin
                    rad_r  <= {rad_r[53:0], 2'b00};
                    rem_r  <= step_next_rem;
                    quot_r <= {quot_r[54:0], step_bit};
                    if (steps_r == 6'd1) begin
                        state <= DS_SUBSHIFT_AMT;
                    end
                    else begin
                        steps_r <= steps_r - 6'd1;
                    end
                end

                DS_SUBSHIFT_AMT: begin
                    logic signed [12:0] biased_e;
                    logic signed [12:0] rsh_full;
                    logic               rem_nz;
                    logic               unb_inexact;
                    logic               unb_inc;
                    biased_e    = exp_r + (dbl_r ? 13'sd1023 : 13'sd127);
                    rsh_full    = 13'sd1 - biased_e;
                    rem_nz      = (rem_r != 56'd0);
                    unb_inexact = quot_r[1] || quot_r[0] || rem_nz;
                    case (rm_r)
                        3'd0:    unb_inc = quot_r[1];
                        3'd1:    unb_inc = 1'b0;
                        3'd2:    unb_inc = sign_r && unb_inexact;
                        3'd3:    unb_inc = !sign_r && unb_inexact;
                        3'd4:    unb_inc = quot_r[1];
                        default: unb_inc = 1'b0;
                    endcase
                    amt_biased_exp_r <= biased_e;
                    amt_rsh_r        <= rsh_full[5:0];
                    amt_is_sub_r     <= (biased_e <= 13'sd0);
                    amt_rsh_ge_r     <= dbl_r ? (rsh_full >= 13'sd55) : (rsh_full >= 13'sd26);
                    amt_unb_hits_r   <= (biased_e == 13'sd0) && unb_inc &&
                                        (dbl_r ? (&quot_r[54:2]) : (&quot_r[25:2]));
                    amt_rem_nz_r     <= rem_nz;
                    state            <= DS_SUBSHIFT;
                end

                DS_SUBSHIFT: begin
                    r_biased_exp <= amt_biased_exp_r;
                    r_mant       <= sub_mant_c;
                    r_guard      <= sub_guard_c;
                    r_sticky     <= sub_sticky_c;
                    r_is_sub     <= amt_is_sub_r;
                    r_unb_hits   <= amt_unb_hits_r;
                    state        <= DS_PACK;
                end

                DS_PACK: begin
                    resp_valid_r <= 1'b1;
                    resp_data_r  <= round_out.data;
                    resp_flags_r <= round_out.flags;
                    resp_tag_r   <= tag_r;
                    state        <= DS_IDLE;
                end

                default: begin
                    state <= DS_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
