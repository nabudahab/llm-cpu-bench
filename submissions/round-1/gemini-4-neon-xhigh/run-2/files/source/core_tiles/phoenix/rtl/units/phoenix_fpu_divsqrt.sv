`ifndef PHOENIX_FPU_DIVSQRT_SV
`define PHOENIX_FPU_DIVSQRT_SV
`include "phoenix_pkg.vh"
`include "phoenix_fpu_pkg.vh"

// Compact non-blocking Radix-2 restoring IEEE-754 single/double FDIV and FSQRT.
// Registers raw operands on valid_in (FS_PREP) to isolate unpack/CLZ/subtractor
// timing from issue/dispatch, then shares one 58-bit restoring subtractor and
// one fp_round_pack (~1.2k LUTs, <5 ns critical path).
module phoenix_fpu_divsqrt #(
    parameter int TAG_W = 8
) (
    input  logic                  clk,
    input  logic                  n_rst,
    input  logic                  flush,
    input  logic                  valid_in,
    input  logic                  is_sqrt_in,
    input  logic                  is_double_in,
    input  logic [2:0]            rm_in,
    input  logic [63:0]           a_in,
    input  logic [63:0]           b_in,
    input  logic [TAG_W-1:0]      tag_in,
    output logic                  busy,
    output logic                  valid_out,
    output logic [63:0]           result_out,
    output logic [4:0]            fflags_out,
    output logic [TAG_W-1:0]      tag_out
);
    import phoenix_pkg::*;
    import phoenix_fpu_pkg::*;

    typedef enum logic [2:0] {
        FS_IDLE    = 3'd0,
        FS_UNPACK1 = 3'd1,
        FS_UNPACK2 = 3'd2,
        FS_PREP    = 3'd3,
        FS_RUN     = 3'd4,
        FS_SHIFT   = 3'd5,
        FS_ROUND1  = 3'd6,
        FS_ROUND2  = 3'd7
    } state_t;

    state_t             state;
    logic               is_double;
    logic               is_sqrt;
    logic [2:0]         rm;
    logic [63:0]        a_r;
    logic [63:0]        b_r;
    fp_preunpack_t      pa_r;
    fp_preunpack_t      pb_r;
    fp_unpacked_t       ua_r;
    fp_unpacked_t       ub_r;
    logic               res_sign;
    logic signed [13:0] res_exp;
    logic [TAG_W-1:0]   saved_tag;
    logic               sp_valid;
    logic [63:0]        sp_data;
    logic [4:0]         sp_flags;
    logic [5:0]         iter;

    // Shared iterative datapath registers (div and sqrt never run concurrently).
    logic [57:0]        rem_r;
    logic [55:0]        quot_r;
    logic [53:0]        den_rad_r;

    // Registered pre-shifted rounding inputs (splits FS_SHIFT -> FS_ROUND1 -> FS_ROUND2).
    logic               rnd_sub_r;
    logic [54:0]        rnd_sig55_r;
    logic               rnd_stky_r;
    logic               rnd_unb_r;
    logic [53:0]        r2_mant_r;
    logic               r2_inexact_r;

    // Two-stage unpack: FS_UNPACK1 computes CLZ + flags into pa_r/pb_r;
    // FS_UNPACK2 applies subnormal shift and checks special cases.
    fp_preunpack_t pa_0, pb_0;
    fp_unpacked_t  ua, ub;
    assign pa_0 = fp_preunpack(a_r, is_double);
    assign pb_0 = fp_preunpack(b_r, is_double);
    assign ua   = fp_finish_unpack(pa_r);
    assign ub   = fp_finish_unpack(pb_r);

    logic        sp_v0;
    logic [63:0] sp_d0;
    logic [4:0]  sp_f0;

    always_comb begin
        logic [63:0] canon_nan;
        logic        qsign;
        sp_v0     = 1'b0;
        sp_d0     = 64'd0;
        sp_f0     = 5'd0;
        canon_nan = is_double ? CANON_QNAN_D : {32'hffff_ffff, CANON_QNAN_S};
        qsign     = ua.sign ^ ub.sign;

        if (is_sqrt) begin
            if (ua.is_nan) begin
                sp_v0           = 1'b1;
                sp_d0           = canon_nan;
                sp_f0[FFLAG_NV] = ua.is_snan;
            end
            else if (ua.is_zero) begin
                sp_v0 = 1'b1;
                sp_d0 = is_double ? {ua.sign, 63'd0} : {32'hffff_ffff, ua.sign, 31'd0};
            end
            else if (ua.sign) begin
                sp_v0           = 1'b1;
                sp_d0           = canon_nan;
                sp_f0[FFLAG_NV] = 1'b1;
            end
            else if (ua.is_inf) begin
                sp_v0 = 1'b1;
                sp_d0 = is_double ? {1'b0, 11'h7ff, 52'd0} : {32'hffff_ffff, 1'b0, 8'hff, 23'd0};
            end
        end
        else begin
            if (ua.is_nan || ub.is_nan) begin
                sp_v0           = 1'b1;
                sp_d0           = canon_nan;
                sp_f0[FFLAG_NV] = ua.is_snan || ub.is_snan;
            end
            else if ((ua.is_zero && ub.is_zero) || (ua.is_inf && ub.is_inf)) begin
                sp_v0           = 1'b1;
                sp_d0           = canon_nan;
                sp_f0[FFLAG_NV] = 1'b1;
            end
            else if (ub.is_zero) begin
                sp_v0           = 1'b1;
                sp_d0           = is_double ? {qsign, 11'h7ff, 52'd0}
                                            : {32'hffff_ffff, qsign, 8'hff, 23'd0};
                sp_f0[FFLAG_DZ] = !ua.is_inf;
            end
            else if (ua.is_inf) begin
                sp_v0 = 1'b1;
                sp_d0 = is_double ? {qsign, 11'h7ff, 52'd0}
                                  : {32'hffff_ffff, qsign, 8'hff, 23'd0};
            end
            else if (ua.is_zero || ub.is_inf) begin
                sp_v0 = 1'b1;
                sp_d0 = is_double ? {qsign, 63'd0} : {32'hffff_ffff, qsign, 31'd0};
            end
        end
    end

    // Single shared Radix-2 restoring step (59-bit subtractor).
    logic [57:0] rem_next;
    logic [55:0] quot_next;
    always_comb begin
        logic [57:0] lhs;
        logic [57:0] rhs;
        logic [58:0] sub;
        if (is_sqrt) begin
            lhs = {rem_r[55:0], den_rad_r[53:52]};
            rhs = {quot_r[55:0], 2'b01};
        end
        else begin
            lhs = {1'b0, rem_r[55:0], 1'b0};
            rhs = {4'b0, den_rad_r};
        end
        sub = {1'b0, lhs} - {1'b0, rhs};
        if (!sub[58]) begin
            rem_next  = sub[57:0];
            quot_next = {quot_r[54:0], 1'b1};
        end
        else begin
            rem_next  = lhs;
            quot_next = {quot_r[54:0], 1'b0};
        end
    end

    // Stage FS_SHIFT: subnormal right-shift + unbounded tininess check.
    logic        sh_is_sub;
    logic [54:0] sh_sig55;
    logic        sh_stky;
    logic        sh_unb;

    always_comb begin
        logic signed [13:0] emin;
        logic signed [13:0] shift_s;
        logic [6:0]         shift_amt;
        logic [54:0]        raw_sig;
        logic               raw_stky;
        logic [54:0]        v;
        logic               s;
        logic               u_inc;

        emin     = is_double ? -14'sd1022 : -14'sd126;
        if (is_double) begin
            raw_sig  = quot_r[55:1];
            raw_stky = quot_r[0] | (rem_r != 58'd0);
        end
        else begin
            raw_sig  = {quot_r[27:0], 27'd0};
            raw_stky = (rem_r != 58'd0);
        end

        sh_is_sub = (res_exp < emin);
        shift_s   = emin - res_exp;
        shift_amt = (shift_s >= 14'sd56) ? 7'd56 : shift_s[6:0];

        v = raw_sig;
        s = raw_stky;
        if (sh_is_sub) begin
            if (shift_amt >= 7'd55) begin
                v = 55'd0;
                s = (|raw_sig) | raw_stky;
            end
            else begin
                if (shift_amt[0]) begin s |= v[0];       v = {1'b0,  v[54:1]};  end
                if (shift_amt[1]) begin s |= |v[1:0];    v = {2'b0,  v[54:2]};  end
                if (shift_amt[2]) begin s |= |v[3:0];    v = {4'b0,  v[54:4]};  end
                if (shift_amt[3]) begin s |= |v[7:0];    v = {8'b0,  v[54:8]};  end
                if (shift_amt[4]) begin s |= |v[15:0];   v = {16'b0, v[54:16]}; end
                if (shift_amt[5]) begin s |= |v[31:0];   v = {32'b0, v[54:32]}; end
            end
        end
        sh_sig55 = v;
        sh_stky  = s;

        sh_unb = 1'b0;
        u_inc  = 1'b0;
        if (res_exp == emin - 14'sd1) begin
            if (is_double) begin
                u_inc  = ieee_round_inc(rm, res_sign, raw_sig[2], raw_sig[1], raw_sig[0], raw_stky);
                sh_unb = (&raw_sig[54:2]) && u_inc;
            end
            else begin
                u_inc  = ieee_round_inc(rm, res_sign, raw_sig[31], raw_sig[30], raw_sig[29], (|raw_sig[28:0]) | raw_stky);
                sh_unb = (&raw_sig[54:31]) && u_inc;
            end
        end
    end

    // Stage FS_ROUND1: sticky reduction + 54-bit rounding incrementer.
    logic [53:0] r1_mant_inc;
    logic        r1_inexact;

    always_comb begin
        logic        lsb, guard, rbit, stky, inc;
        logic [53:0] mant_base;

        if (is_double) begin
            lsb       = rnd_sig55_r[2];
            guard     = rnd_sig55_r[1];
            rbit      = rnd_sig55_r[0];
            stky      = rnd_stky_r;
            mant_base = {1'b0, rnd_sub_r ? {1'b0, rnd_sig55_r[53:2]} : rnd_sig55_r[54:2]};
        end
        else begin
            lsb       = rnd_sig55_r[31];
            guard     = rnd_sig55_r[30];
            rbit      = rnd_sig55_r[29];
            stky      = (|rnd_sig55_r[28:0]) | rnd_stky_r;
            mant_base = {30'b0, rnd_sub_r ? {1'b0, rnd_sig55_r[53:31]} : rnd_sig55_r[54:31]};
        end

        inc         = ieee_round_inc(rm, res_sign, lsb, guard, rbit, stky);
        r1_inexact  = guard | rbit | stky;
        r1_mant_inc = mant_base + {53'b0, inc};
    end

    // Stage FS_ROUND2: exponent bump + overflow/underflow/pack from registered r2_*_r.
    logic [63:0] round_data;
    logic [4:0]  round_flags;
    always_comb begin
        logic signed [13:0] emax;
        logic signed [13:0] bias;
        logic signed [13:0] exp_r;
        logic signed [13:0] e_biased;
        logic               max_fin;
        logic [53:0]        mant_r;

        emax        = is_double ? 14'sd1023 : 14'sd127;
        bias        = is_double ? 14'sd1023 : 14'sd127;
        exp_r       = res_exp;
        e_biased    = '0;
        mant_r      = r2_mant_r;
        round_data  = 64'd0;
        round_flags = 5'd0;
        max_fin     = (rm == 3'b001) || (rm == 3'b010 && !res_sign) || (rm == 3'b011 && res_sign);

        if (sp_valid) begin
            round_data  = sp_data;
            round_flags = sp_flags;
        end
        else if (rnd_sub_r) begin
            if (is_double) begin
                round_data = mant_r[52] ? {res_sign, 11'd1, 52'd0}
                                        : {res_sign, 11'd0, mant_r[51:0]};
            end
            else begin
                round_data = mant_r[23] ? {32'hffff_ffff, res_sign, 8'd1, 23'd0}
                                        : {32'hffff_ffff, res_sign, 8'd0, mant_r[22:0]};
            end
            round_flags[FFLAG_NX] = r2_inexact_r;
            round_flags[FFLAG_UF] = r2_inexact_r && !rnd_unb_r;
        end
        else begin
            if (is_double ? mant_r[53] : mant_r[24]) begin
                exp_r  = res_exp + 14'sd1;
                mant_r = {1'b0, mant_r[53:1]};
            end
            if (exp_r > emax) begin
                round_flags[FFLAG_OF] = 1'b1;
                round_flags[FFLAG_NX] = 1'b1;
                if (is_double) begin
                    round_data = max_fin ? {res_sign, 11'h7fe, 52'hffff_ffff_ffff_f}
                                         : {res_sign, 11'h7ff, 52'd0};
                end
                else begin
                    round_data = {32'hffff_ffff, max_fin ? {res_sign, 8'hfe, 23'h7f_ffff}
                                                         : {res_sign, 8'hff, 23'd0}};
                end
            end
            else begin
                e_biased = exp_r + bias;
                round_flags[FFLAG_NX] = r2_inexact_r;
                if (is_double) begin
                    round_data = {res_sign, e_biased[10:0], mant_r[51:0]};
                end
                else begin
                    round_data = {32'hffff_ffff, res_sign, e_biased[7:0], mant_r[22:0]};
                end
            end
        end
    end

    logic               out_valid_r;
    logic [63:0]        out_data_r;
    logic [4:0]         out_flags_r;
    logic [TAG_W-1:0]   out_tag_r;

    assign busy       = (state != FS_IDLE);
    assign valid_out  = out_valid_r && !flush;
    assign result_out = out_data_r;
    assign fflags_out = out_flags_r;
    assign tag_out    = out_tag_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state       <= FS_IDLE;
            is_double   <= 1'b0;
            is_sqrt     <= 1'b0;
            rm          <= '0;
            a_r         <= 64'd0;
            b_r         <= 64'd0;
            res_sign    <= 1'b0;
            res_exp     <= '0;
            saved_tag   <= '0;
            sp_valid    <= 1'b0;
            sp_data     <= '0;
            sp_flags    <= '0;
            iter        <= '0;
            rem_r       <= '0;
            quot_r      <= '0;
            den_rad_r   <= '0;
            out_valid_r <= 1'b0;
            out_data_r  <= 64'd0;
            out_flags_r <= 5'd0;
            out_tag_r   <= '0;
        end
        else if (flush) begin
            state       <= FS_IDLE;
            out_valid_r <= 1'b0;
        end
        else begin
            out_valid_r <= 1'b0;
            case (state)
                FS_IDLE: begin
                    if (valid_in) begin
                        is_double <= is_double_in;
                        is_sqrt   <= is_sqrt_in;
                        rm        <= rm_in;
                        a_r       <= a_in;
                        b_r       <= b_in;
                        saved_tag <= tag_in;
                        state     <= FS_UNPACK1;
                    end
                end

                FS_UNPACK1: begin
                    pa_r  <= pa_0;
                    pb_r  <= pb_0;
                    state <= FS_UNPACK2;
                end

                FS_UNPACK2: begin
                    ua_r     <= ua;
                    ub_r     <= ub;
                    sp_valid <= sp_v0;
                    sp_data  <= sp_d0;
                    sp_flags <= sp_f0;
                    if (sp_v0) begin
                        state <= FS_ROUND2;
                    end
                    else begin
                        state <= FS_PREP;
                    end
                end

                FS_PREP: begin
                    if (is_sqrt) begin
                        logic signed [13:0] e_adj;
                        e_adj     = ua_r.exp[0] ? (ua_r.exp - 14'sd1) : ua_r.exp;
                        res_sign  <= 1'b0;
                        res_exp   <= e_adj >>> 1;
                        den_rad_r <= ua_r.exp[0] ? {ua_r.mant, 1'b0} : {1'b0, ua_r.mant};
                        rem_r     <= 58'd0;
                        quot_r    <= 56'd0;
                        iter      <= is_double ? 6'd56 : 6'd28;
                        state     <= FS_RUN;
                    end
                    else begin
                        logic        lt;
                        logic [55:0] num_s;
                        logic [55:0] den_s;
                        lt        = (ua_r.mant < ub_r.mant);
                        num_s     = lt ? {2'b0, ua_r.mant, 1'b0} : {3'b0, ua_r.mant};
                        den_s     = {3'b0, ub_r.mant};
                        res_sign  <= ua_r.sign ^ ub_r.sign;
                        res_exp   <= ua_r.exp - ub_r.exp - (lt ? 14'sd1 : 14'sd0);
                        den_rad_r <= {1'b0, ub_r.mant};
                        rem_r     <= {2'b0, num_s - den_s};
                        quot_r    <= 56'd1;
                        iter      <= is_double ? 6'd54 : 6'd26;
                        state     <= FS_RUN;
                    end
                end

                FS_RUN: begin
                    rem_r  <= rem_next;
                    quot_r <= quot_next;
                    if (is_sqrt) begin
                        den_rad_r <= {den_rad_r[51:0], 2'b00};
                    end
                    if (iter == 6'd1) begin
                        if (!is_sqrt) begin
                            quot_r <= {quot_next[54:0], 1'b0};
                        end
                        state <= FS_SHIFT;
                    end
                    else begin
                        iter <= iter - 6'd1;
                    end
                end

                FS_SHIFT: begin
                    rnd_sub_r   <= sh_is_sub;
                    rnd_sig55_r <= sh_sig55;
                    rnd_stky_r  <= sh_stky;
                    rnd_unb_r   <= sh_unb;
                    state       <= FS_ROUND1;
                end

                FS_ROUND1: begin
                    r2_mant_r    <= r1_mant_inc;
                    r2_inexact_r <= r1_inexact;
                    state        <= FS_ROUND2;
                end

                FS_ROUND2: begin
                    out_valid_r <= 1'b1;
                    out_data_r  <= round_data;
                    out_flags_r <= round_flags;
                    out_tag_r   <= saved_tag;
                    state       <= FS_IDLE;
                end

                default: begin
                    state <= FS_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
