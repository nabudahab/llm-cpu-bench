`ifndef NOVA_FPU_DIVSQRT_SV
`define NOVA_FPU_DIVSQRT_SV
`include "nova_pkg.vh"

// Iterative radix-2 IEEE-754 FDIV and FSQRT unit for F and D.
// Registers raw inputs (DS_UNPACK -> DS_PREP) and outputs (DS_PACK -> DS_DONE)
// so every stage stays well under 6 ns on Artix-7.
// Exact sticky bit from final remainder, all 5 rounding modes, NaN-boxing,
// and tininess-after-rounding.
module nova_fpu_divsqrt (
    input  logic                   clk,
    input  logic                   n_rst,
    input  logic                   flush,
    input  logic                   start,
    input  logic                   is_sqrt,
    input  logic                   fp_double,
    input  logic [2:0]             rm,
    input  logic [63:0]            rs1,
    input  logic [63:0]            rs2,
    output logic                   busy,
    output logic                   done,
    output logic [63:0]            result,
    output logic [4:0]             fflags
);
    import nova_pkg::*;

    function automatic logic round_inc(
        input logic [2:0] mode,
        input logic       sign,
        input logic       lsb,
        input logic       guard,
        input logic       sticky
    );
        case (mode)
            RM_RNE: begin
                return guard && (sticky || lsb);
            end

            RM_RTZ: begin
                return 1'b0;
            end

            RM_RDN: begin
                return sign && (guard || sticky);
            end

            RM_RUP: begin
                return !sign && (guard || sticky);
            end

            RM_RMM: begin
                return guard;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    typedef struct packed {
        logic               sign;
        logic signed [12:0] exp;
        logic [52:0]        sig;
        logic               is_zero;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
    } fp_u_t;

    function automatic fp_u_t unpack(input logic [63:0] raw, input logic is_d);
        fp_u_t u;
        u = '0;
        if (is_d) begin
            logic [10:0] e;
            logic [51:0] f;
            logic [5:0]  lz;
            u.sign    = raw[63];
            e         = raw[62:52];
            f         = raw[51:0];
            u.is_zero = (e == 11'd0) && (f == 52'd0);
            u.is_inf  = (e == 11'h7ff) && (f == 52'd0);
            u.is_nan  = (e == 11'h7ff) && (f != 52'd0);
            u.is_snan = u.is_nan && !f[51];
            if (e != 11'd0) begin
                u.exp = {2'b0, e} - 13'sd1023;
                u.sig = {1'b1, f};
            end
            else if (!u.is_zero) begin
                lz = 6'd0;
                for (int i = 0; i < 52; i++) begin
                    if (f[i]) begin
                        lz = 6'(51 - i);
                    end
                end
                u.exp = -13'sd1022 - {7'd0, lz} - 13'sd1;
                u.sig = {1'b0, f} << (lz + 6'd1);
            end
        end
        else begin
            logic [31:0] s;
            logic [7:0]  e;
            logic [22:0] f;
            logic [4:0]  lz;
            s         = (&raw[63:32]) ? raw[31:0] : CANONICAL_QNAN_S;
            u.sign    = s[31];
            e         = s[30:23];
            f         = s[22:0];
            u.is_zero = (e == 8'd0) && (f == 23'd0);
            u.is_inf  = (e == 8'hff) && (f == 23'd0);
            u.is_nan  = (e == 8'hff) && (f != 23'd0);
            u.is_snan = u.is_nan && !f[22];
            if (e != 8'd0) begin
                u.exp = {5'b0, e} - 13'sd127;
                u.sig = {1'b1, f, 29'd0};
            end
            else if (!u.is_zero) begin
                lz = 5'd0;
                for (int i = 0; i < 23; i++) begin
                    if (f[i]) begin
                        lz = 5'(22 - i);
                    end
                end
                u.exp = -13'sd126 - {8'd0, lz} - 13'sd1;
                u.sig = ({1'b0, f, 29'd0}) << (lz + 5'd1);
            end
        end
        return u;
    endfunction

    typedef enum logic [3:0] {
        DS_IDLE,
        DS_UNPACK,
        DS_PREP,
        DS_DIV,
        DS_SQRT,
        DS_SHIFT,
        DS_PACK,
        DS_SPECIAL,
        DS_DONE
    } ds_state_t;
    ds_state_t state;

    logic [63:0]        rs1_r;
    logic [63:0]        rs2_r;
    fp_u_t              ua_r;
    fp_u_t              ub_r;
    logic               is_double_r;
    logic               is_sqrt_r;
    logic [2:0]         rm_r;
    logic               res_sign_r;
    logic signed [12:0] res_exp_r;
    logic [63:0]        special_res_r;
    logic [4:0]         special_flags_r;
    logic [54:0]        pk_sig_r;
    logic               pk_lost_r;
    logic               pk_subnorm_r;
    logic [63:0]        out_res_r;
    logic [4:0]         out_flags_r;

    // Division state: 56-bit remainder, 56-bit divisor, 56-bit quotient.
    logic [55:0] div_rem;
    logic [55:0] div_den;
    logic [55:0] div_quot;
    logic [5:0]  iters;

    // Square root state (digit-by-digit restoring, 1 bit per cycle):
    // radicand in 112-bit shift register, root in 56 bits, remainder in 58 bits.
    logic [111:0] sq_rad;
    logic [57:0]  sq_rem;
    logic [55:0]  sq_root;

    // One restoring division step per clock cycle (single 57-bit subtractor).
    logic [56:0] d_rem1, d_sub1;
    logic        d_q1;
    logic [55:0] d_r1;

    always_comb begin
        d_rem1 = {div_rem, 1'b0};
        d_sub1 = d_rem1 - {1'b0, div_den};
        d_q1   = !d_sub1[56];
        d_r1   = d_q1 ? d_sub1[55:0] : d_rem1[55:0];
    end

    // One restoring square-root step per clock cycle (single 60-bit subtractor).
    logic [59:0] s_rem1, s_trial1, s_sub1;
    logic        s_q1;
    logic [57:0] s_r1;
    logic [55:0] s_root1;

    always_comb begin
        s_rem1   = {sq_rem, sq_rad[111:110]};
        s_trial1 = {2'b00, sq_root, 2'b01};
        s_sub1   = s_rem1 - s_trial1;
        s_q1     = !s_sub1[59];
        s_r1     = s_q1 ? s_sub1[57:0] : s_rem1[57:0];
        s_root1  = {sq_root[54:0], s_q1};
    end

    // Forward declaration for registered pack output.
    typedef struct packed {
        logic [63:0] res;
        logic [4:0]  flags;
    } ds_pack_t;
    ds_pack_t ds_out;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state           <= DS_IDLE;
            rs1_r           <= 64'd0;
            rs2_r           <= 64'd0;
            ua_r            <= '0;
            ub_r            <= '0;
            is_double_r     <= 1'b0;
            is_sqrt_r       <= 1'b0;
            rm_r            <= 3'd0;
            res_sign_r      <= 1'b0;
            res_exp_r       <= 13'sd0;
            special_res_r   <= 64'd0;
            special_flags_r <= 5'd0;
            pk_sig_r        <= 55'd0;
            pk_lost_r       <= 1'b0;
            pk_subnorm_r    <= 1'b0;
            out_res_r       <= 64'd0;
            out_flags_r     <= 5'd0;
            div_rem         <= 56'd0;
            div_den         <= 56'd0;
            div_quot        <= 56'd0;
            sq_rad          <= 112'd0;
            sq_rem          <= 58'd0;
            sq_root         <= 56'd0;
            iters           <= 6'd0;
        end
        else if (flush) begin
            state <= DS_IDLE;
        end
        else begin
            case (state)
                DS_IDLE: begin
                    if (start) begin
                        rs1_r       <= rs1;
                        rs2_r       <= rs2;
                        is_double_r <= fp_double;
                        is_sqrt_r   <= is_sqrt;
                        rm_r        <= rm;
                        state       <= DS_UNPACK;
                    end
                end

                DS_UNPACK: begin
                    ua_r  <= unpack(rs1_r, is_double_r);
                    ub_r  <= unpack(rs2_r, is_double_r);
                    state <= DS_PREP;
                end

                DS_PREP: begin
                    logic [63:0] qnan;
                    qnan            = is_double_r ? CANONICAL_QNAN_D : {32'hffff_ffff, CANONICAL_QNAN_S};
                    special_flags_r <= 5'd0;

                    if (is_sqrt_r) begin
                        if (ua_r.is_nan) begin
                            state                     <= DS_SPECIAL;
                            special_res_r             <= qnan;
                            special_flags_r[FFLAG_NV] <= ua_r.is_snan;
                        end
                        else if (ua_r.is_zero) begin
                            state         <= DS_SPECIAL;
                            special_res_r <= is_double_r ? {ua_r.sign, 63'd0}
                                                         : {32'hffff_ffff, ua_r.sign, 31'd0};
                        end
                        else if (ua_r.sign) begin
                            state                     <= DS_SPECIAL;
                            special_res_r             <= qnan;
                            special_flags_r[FFLAG_NV] <= 1'b1;
                        end
                        else if (ua_r.is_inf) begin
                            state         <= DS_SPECIAL;
                            special_res_r <= is_double_r ? {1'b0, 11'h7ff, 52'd0}
                                                         : {32'hffff_ffff, 1'b0, 8'hff, 23'd0};
                        end
                        else begin
                            logic               odd_e;
                            logic signed [12:0] even_e;
                            odd_e      = ua_r.exp[0];
                            even_e     = ua_r.exp - {12'd0, odd_e};
                            res_sign_r <= 1'b0;
                            res_exp_r  <= even_e >>> 1;
                            sq_rad     <= odd_e ? {ua_r.sig, 59'd0} : {1'b0, ua_r.sig, 58'd0};
                            sq_rem     <= 58'd0;
                            sq_root    <= 56'd0;
                            iters      <= is_double_r ? 6'd54 : 6'd26;
                            state      <= DS_SQRT;
                        end
                    end
                    else begin
                        logic qsign;
                        qsign = ua_r.sign ^ ub_r.sign;
                        if (ua_r.is_nan || ub_r.is_nan) begin
                            state                     <= DS_SPECIAL;
                            special_res_r             <= qnan;
                            special_flags_r[FFLAG_NV] <= ua_r.is_snan || ub_r.is_snan;
                        end
                        else if ((ua_r.is_zero && ub_r.is_zero) || (ua_r.is_inf && ub_r.is_inf)) begin
                            state                     <= DS_SPECIAL;
                            special_res_r             <= qnan;
                            special_flags_r[FFLAG_NV] <= 1'b1;
                        end
                        else if (ub_r.is_zero) begin
                            state                     <= DS_SPECIAL;
                            special_res_r             <= is_double_r ? {qsign, 11'h7ff, 52'd0}
                                                                     : {32'hffff_ffff, qsign, 8'hff, 23'd0};
                            special_flags_r[FFLAG_DZ] <= 1'b1;
                        end
                        else if (ua_r.is_inf) begin
                            state         <= DS_SPECIAL;
                            special_res_r <= is_double_r ? {qsign, 11'h7ff, 52'd0}
                                                         : {32'hffff_ffff, qsign, 8'hff, 23'd0};
                        end
                        else if (ua_r.is_zero || ub_r.is_inf) begin
                            state         <= DS_SPECIAL;
                            special_res_r <= is_double_r ? {qsign, 63'd0}
                                                         : {32'hffff_ffff, qsign, 31'd0};
                        end
                        else begin
                            logic need_shift;
                            need_shift = (ua_r.sig < ub_r.sig);
                            res_sign_r <= qsign;
                            res_exp_r  <= ua_r.exp - ub_r.exp - {12'd0, need_shift};
                            div_rem    <= need_shift ? ({2'b0, ua_r.sig, 1'b0} - {3'b0, ub_r.sig})
                                                     : ({3'b0, ua_r.sig} - {3'b0, ub_r.sig});
                            div_den    <= {3'b0, ub_r.sig};
                            div_quot   <= 56'd1;
                            iters      <= is_double_r ? 6'd54 : 6'd26;
                            state      <= DS_DIV;
                        end
                    end
                end

                DS_DIV: begin
                    div_rem  <= d_r1;
                    div_quot <= {div_quot[54:0], d_q1};
                    if (iters == 6'd1) begin
                        state <= DS_SHIFT;
                    end
                    else begin
                        iters <= iters - 6'd1;
                    end
                end

                DS_SQRT: begin
                    sq_rad  <= {sq_rad[109:0], 2'b00};
                    sq_rem  <= s_r1;
                    sq_root <= s_root1;
                    if (iters == 6'd1) begin
                        state <= DS_SHIFT;
                    end
                    else begin
                        iters <= iters - 6'd1;
                    end
                end

                DS_SHIFT: begin
                    logic        rem_nz;
                    logic [54:0] sig_grs;
                    logic [54:0] mask55;
                    logic [25:0] sig26;
                    logic [25:0] mask26;
                    logic [12:0] rshift;

                    rem_nz = is_sqrt_r ? (sq_rem != 58'd0) : (div_rem != 56'd0);
                    if (is_double_r) begin
                        sig_grs = is_sqrt_r
                            ? {sq_root[53:1], sq_root[0], rem_nz}
                            : {div_quot[54:2], div_quot[1], div_quot[0] || rem_nz};
                        if (res_exp_r < -13'sd1022) begin
                            rshift       = 13'(-13'sd1022 - res_exp_r);
                            pk_subnorm_r <= 1'b1;
                            if (rshift >= 13'd55) begin
                                pk_sig_r  <= 55'd0;
                                pk_lost_r <= 1'b1;
                            end
                            else begin
                                mask55    = (55'd1 << rshift[5:0]) - 55'd1;
                                pk_sig_r  <= sig_grs >> rshift[5:0];
                                pk_lost_r <= |(sig_grs & mask55);
                            end
                        end
                        else begin
                            pk_subnorm_r <= 1'b0;
                            pk_sig_r     <= sig_grs;
                            pk_lost_r    <= 1'b0;
                        end
                    end
                    else begin
                        sig26 = is_sqrt_r
                            ? {sq_root[25:2], sq_root[1], sq_root[0] || rem_nz}
                            : {div_quot[26:3], div_quot[2], (|div_quot[1:0]) || rem_nz};
                        if (res_exp_r < -13'sd126) begin
                            rshift       = 13'(-13'sd126 - res_exp_r);
                            pk_subnorm_r <= 1'b1;
                            if (rshift >= 13'd26) begin
                                pk_sig_r  <= 55'd0;
                                pk_lost_r <= 1'b1;
                            end
                            else begin
                                mask26    = (26'd1 << rshift[4:0]) - 26'd1;
                                pk_sig_r  <= {29'd0, sig26 >> rshift[4:0]};
                                pk_lost_r <= |(sig26 & mask26);
                            end
                        end
                        else begin
                            pk_subnorm_r <= 1'b0;
                            pk_sig_r     <= {29'd0, sig26};
                            pk_lost_r    <= 1'b0;
                        end
                    end
                    state <= DS_PACK;
                end

                DS_PACK, DS_SPECIAL: begin
                    out_res_r   <= ds_out.res;
                    out_flags_r <= ds_out.flags;
                    state       <= DS_DONE;
                end

                DS_DONE: begin
                    state <= DS_IDLE;
                end

                default: begin
                    state <= DS_IDLE;
                end
            endcase
        end
    end

    // Pack stage: round pre-shifted significand and assemble IEEE-754 output.
    function automatic ds_pack_t pack_divsqrt(
        input ds_state_t          st,
        input logic               is_dbl,
        input logic [2:0]         mode,
        input logic               sign,
        input logic signed [12:0] exp,
        input logic [63:0]        spec_res,
        input logic [4:0]         spec_flags,
        input logic [54:0]        pk_sig,
        input logic               pk_lost,
        input logic               pk_subnorm
    );
        ds_pack_t           p;
        logic               round_to_max, guard, sticky, inc, inexact;
        logic [53:0]        rounded54;
        logic [52:0]        rounded53;
        logic [24:0]        rounded25;
        logic [23:0]        rounded24;
        logic signed [12:0] final_e;
        logic [10:0]        biased_ed;
        logic [7:0]         biased_es;

        p            = '0;
        round_to_max = (mode == RM_RTZ) || (mode == RM_RDN && !sign) || (mode == RM_RUP && sign);
        guard        = pk_sig[1];
        sticky       = pk_sig[0] || pk_lost;
        inexact      = guard || sticky;
        inc          = round_inc(mode, sign, pk_sig[2], guard, sticky);
        rounded54    = 54'd0;
        rounded53    = 53'd0;
        rounded25    = 25'd0;
        rounded24    = 24'd0;
        final_e      = 13'sd0;
        biased_ed    = 11'd0;
        biased_es    = 8'd0;

        if (st == DS_SPECIAL) begin
            p.res   = spec_res;
            p.flags = spec_flags;
        end
        else if (st == DS_PACK) begin
            if (is_dbl) begin
                if (exp > 13'sd1023) begin
                    p.res             = {sign, round_to_max ? 63'h7fef_ffff_ffff_ffff : 63'h7ff0_0000_0000_0000};
                    p.flags[FFLAG_OF] = 1'b1;
                    p.flags[FFLAG_NX] = 1'b1;
                end
                else if (!pk_subnorm) begin
                    rounded54 = {1'b0, pk_sig[54:2]} + {53'd0, inc};
                    final_e   = rounded54[53] ? (exp + 13'sd1) : exp;
                    if (final_e > 13'sd1023) begin
                        p.res             = {sign, round_to_max ? 63'h7fef_ffff_ffff_ffff : 63'h7ff0_0000_0000_0000};
                        p.flags[FFLAG_OF] = 1'b1;
                        p.flags[FFLAG_NX] = 1'b1;
                    end
                    else begin
                        biased_ed         = 11'(final_e + 13'sd1023);
                        p.res             = {sign, biased_ed, rounded54[53] ? rounded54[52:1] : rounded54[51:0]};
                        p.flags[FFLAG_NX] = inexact;
                    end
                end
                else begin
                    rounded53 = {1'b0, pk_sig[53:2]} + {52'd0, inc};
                    if (rounded53[52]) begin
                        p.res             = {sign, 11'd1, 52'd0};
                        p.flags[FFLAG_NX] = inexact;
                    end
                    else begin
                        p.res             = {sign, 11'd0, rounded53[51:0]};
                        p.flags[FFLAG_NX] = inexact;
                        p.flags[FFLAG_UF] = inexact;
                    end
                end
            end
            else begin
                if (exp > 13'sd127) begin
                    p.res             = {32'hffff_ffff, sign, round_to_max ? 31'h7f7f_ffff : 31'h7f80_0000};
                    p.flags[FFLAG_OF] = 1'b1;
                    p.flags[FFLAG_NX] = 1'b1;
                end
                else if (!pk_subnorm) begin
                    rounded25 = {1'b0, pk_sig[25:2]} + {24'd0, inc};
                    final_e   = rounded25[24] ? (exp + 13'sd1) : exp;
                    if (final_e > 13'sd127) begin
                        p.res             = {32'hffff_ffff, sign, round_to_max ? 31'h7f7f_ffff : 31'h7f80_0000};
                        p.flags[FFLAG_OF] = 1'b1;
                        p.flags[FFLAG_NX] = 1'b1;
                    end
                    else begin
                        biased_es         = 8'(final_e + 13'sd127);
                        p.res             = {32'hffff_ffff, sign, biased_es,
                                             rounded25[24] ? rounded25[23:1] : rounded25[22:0]};
                        p.flags[FFLAG_NX] = inexact;
                    end
                end
                else begin
                    rounded24 = {1'b0, pk_sig[24:2]} + {23'd0, inc};
                    if (rounded24[23]) begin
                        p.res             = {32'hffff_ffff, sign, 8'd1, 23'd0};
                        p.flags[FFLAG_NX] = inexact;
                    end
                    else begin
                        p.res             = {32'hffff_ffff, sign, 8'd0, rounded24[22:0]};
                        p.flags[FFLAG_NX] = inexact;
                        p.flags[FFLAG_UF] = inexact;
                    end
                end
            end
        end
        return p;
    endfunction

    assign ds_out = pack_divsqrt(state, is_double_r, rm_r, res_sign_r, res_exp_r,
                                 special_res_r, special_flags_r, pk_sig_r, pk_lost_r, pk_subnorm_r);
    assign busy   = (state != DS_IDLE);
    assign done   = (state == DS_DONE);
    assign result = out_res_r;
    assign fflags = out_flags_r;
endmodule
`endif
