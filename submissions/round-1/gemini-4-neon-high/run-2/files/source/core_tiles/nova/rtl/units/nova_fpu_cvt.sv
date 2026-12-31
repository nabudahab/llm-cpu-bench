`ifndef NOVA_FPU_CVT_SV
`define NOVA_FPU_CVT_SV
`include "nova_pkg.vh"

// 2-cycle pipelined IEEE-754 conversion unit for F and D:
// FCVT.W.S/D, FCVT.WU.S/D, FCVT.S/D.W, FCVT.S/D.WU, FCVT.S.D, FCVT.D.S.
// Implements all 5 rounding modes, exact saturation, NaN-boxing, and tininess-after-rounding.
module nova_fpu_cvt (
    input  logic                   clk,
    input  logic                   n_rst,
    input  logic                   flush,
    input  logic                   valid_in,
    input  nova_pkg::nova_fpu_op_t fpu_op,
    input  logic                   fp_double,
    input  logic [2:0]             rm,
    input  logic [63:0]            rs1_fp,
    input  logic [31:0]            rs1_int,
    output logic                   valid_out,
    output logic [63:0]            fp_result,
    output logic [31:0]            int_result,
    output logic [4:0]             fflags
);
    import nova_pkg::*;

    function automatic logic round_inc(
        input logic [2:0] mode,
        input logic       sign,
        input logic       lsb,
        input logic       guard,
        input logic       round_sticky
    );
        case (mode)
            RM_RNE: begin
                return guard && (round_sticky || lsb);
            end

            RM_RTZ: begin
                return 1'b0;
            end

            RM_RDN: begin
                return sign && (guard || round_sticky);
            end

            RM_RUP: begin
                return !sign && (guard || round_sticky);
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
    } cvt_unpack_t;

    function automatic cvt_unpack_t unpack_input(
        input nova_fpu_op_t op,
        input logic         is_dbl,
        input logic [63:0]  fval,
        input logic [31:0]  ival
    );
        cvt_unpack_t u;
        logic [31:0] mag;
        logic [5:0]  lz;
        logic [10:0] ed;
        logic [51:0] fd;
        logic [31:0] sv;
        logic [7:0]  es;
        logic [22:0] fs;
        u   = '0;
        mag = 32'd0;
        lz  = 6'd0;
        ed  = 11'd0;
        fd  = 52'd0;
        sv  = 32'd0;
        es  = 8'd0;
        fs  = 23'd0;

        if (op == NFPU_FCVT_F_W || op == NFPU_FCVT_F_WU) begin
            u.sign    = (op == NFPU_FCVT_F_W) && ival[31];
            mag       = u.sign ? (32'd0 - ival) : ival;
            u.is_zero = (mag == 32'd0);
            for (int i = 0; i < 32; i++) begin
                if (mag[i]) begin
                    lz = 6'(31 - i);
                end
            end
            u.exp = 13'sd31 - {7'd0, lz};
            u.sig = {mag << lz[4:0], 21'd0};
        end
        else if ((op == NFPU_FCVT_S_D) || (is_dbl && (op == NFPU_FCVT_W_F || op == NFPU_FCVT_WU_F))) begin
            u.sign    = fval[63];
            ed        = fval[62:52];
            fd        = fval[51:0];
            u.is_zero = (ed == 11'd0) && (fd == 52'd0);
            u.is_inf  = (ed == 11'h7ff) && (fd == 52'd0);
            u.is_nan  = (ed == 11'h7ff) && (fd != 52'd0);
            u.is_snan = u.is_nan && !fd[51];
            if (ed != 11'd0) begin
                u.exp = {2'b0, ed} - 13'sd1023;
                u.sig = {1'b1, fd};
            end
            else if (!u.is_zero) begin
                for (int i = 0; i < 52; i++) begin
                    if (fd[i]) begin
                        lz = 6'(51 - i);
                    end
                end
                u.exp = -13'sd1022 - {7'd0, lz} - 13'sd1;
                u.sig = {1'b0, fd} << (lz + 6'd1);
            end
        end
        else begin
            sv        = (&fval[63:32]) ? fval[31:0] : CANONICAL_QNAN_S;
            u.sign    = sv[31];
            es        = sv[30:23];
            fs        = sv[22:0];
            u.is_zero = (es == 8'd0) && (fs == 23'd0);
            u.is_inf  = (es == 8'hff) && (fs == 23'd0);
            u.is_nan  = (es == 8'hff) && (fs != 23'd0);
            u.is_snan = u.is_nan && !fs[22];
            if (es != 8'd0) begin
                u.exp = {5'b0, es} - 13'sd127;
                u.sig = {1'b1, fs, 29'd0};
            end
            else if (!u.is_zero) begin
                for (int i = 0; i < 23; i++) begin
                    if (fs[i]) begin
                        lz = 6'(22 - i);
                    end
                end
                u.exp = -13'sd126 - {7'd0, lz} - 13'sd1;
                u.sig = ({1'b0, fs, 29'd0}) << (lz[4:0] + 5'd1);
            end
        end
        return u;
    endfunction

    typedef struct packed {
        logic [63:0] fp_res;
        logic [31:0] int_res;
        logic [4:0]  flags;
    } cvt_out_t;

    function automatic cvt_out_t round_and_pack(
        input nova_fpu_op_t       op,
        input logic               is_dbl,
        input logic [2:0]         mode,
        input cvt_unpack_t        u
    );
        cvt_out_t o;
        logic        is_unsigned;
        logic [85:0] shifted86;
        logic [33:0] int_mag, rounded_mag;
        logic        guard, sticky, inc, inexact, round_to_max, lost_sticky;
        logic [24:0] rounded25;
        logic [23:0] rounded24;
        logic [10:0] biased_ed;
        logic [7:0]  biased_es;
        logic signed [12:0] final_e;
        logic [12:0] rshift;
        logic [53:0] aligned54;
        logic [52:0] mask53;

        o            = '0;
        is_unsigned  = 1'b0;
        shifted86    = 86'd0;
        int_mag      = 34'd0;
        rounded_mag  = 34'd0;
        guard        = 1'b0;
        sticky       = 1'b0;
        inc          = 1'b0;
        inexact      = 1'b0;
        round_to_max = (mode == RM_RTZ) || (mode == RM_RDN && !u.sign) || (mode == RM_RUP && u.sign);
        lost_sticky  = 1'b0;
        rounded25    = 25'd0;
        rounded24    = 24'd0;
        biased_ed    = 11'd0;
        biased_es    = 8'd0;
        final_e      = 13'sd0;
        rshift       = 13'd0;
        aligned54    = 54'd0;
        mask53       = 53'd0;

        case (op)
            NFPU_FCVT_W_F, NFPU_FCVT_WU_F: begin
                is_unsigned = (op == NFPU_FCVT_WU_F);
                if (u.is_nan) begin
                    o.int_res         = is_unsigned ? 32'hffff_ffff : 32'h7fff_ffff;
                    o.flags[FFLAG_NV] = 1'b1;
                end
                else if (u.is_inf || u.exp > 13'sd32) begin
                    o.int_res = u.sign
                        ? (is_unsigned ? 32'h0000_0000 : 32'h8000_0000)
                        : (is_unsigned ? 32'hffff_ffff : 32'h7fff_ffff);
                    o.flags[FFLAG_NV] = 1'b1;
                end
                else if (u.is_zero) begin
                    o.int_res = 32'd0;
                end
                else begin
                    if (u.exp >= 13'sd0) begin
                        shifted86 = {33'd0, u.sig} << u.exp[5:0];
                        int_mag   = shifted86[85:52];
                        guard     = shifted86[51];
                        sticky    = |shifted86[50:0];
                    end
                    else if (u.exp == -13'sd1) begin
                        int_mag = 34'd0;
                        guard   = u.sig[52];
                        sticky  = |u.sig[51:0];
                    end
                    else begin
                        int_mag = 34'd0;
                        guard   = 1'b0;
                        sticky  = 1'b1;
                    end
                    inexact     = guard || sticky;
                    inc         = round_inc(mode, u.sign, int_mag[0], guard, sticky);
                    rounded_mag = int_mag + {33'd0, inc};

                    if (is_unsigned) begin
                        if (u.sign && rounded_mag != 34'd0) begin
                            o.int_res         = 32'h0000_0000;
                            o.flags[FFLAG_NV] = 1'b1;
                        end
                        else if (!u.sign && rounded_mag > 34'h0_ffff_ffff) begin
                            o.int_res         = 32'hffff_ffff;
                            o.flags[FFLAG_NV] = 1'b1;
                        end
                        else begin
                            o.int_res         = rounded_mag[31:0];
                            o.flags[FFLAG_NX] = inexact;
                        end
                    end
                    else begin
                        if (u.sign) begin
                            if (rounded_mag > 34'h0_8000_0000) begin
                                o.int_res         = 32'h8000_0000;
                                o.flags[FFLAG_NV] = 1'b1;
                            end
                            else begin
                                o.int_res         = (32'd0 - rounded_mag[31:0]);
                                o.flags[FFLAG_NX] = inexact;
                            end
                        end
                        else begin
                            if (rounded_mag > 34'h0_7fff_ffff) begin
                                o.int_res         = 32'h7fff_ffff;
                                o.flags[FFLAG_NV] = 1'b1;
                            end
                            else begin
                                o.int_res         = rounded_mag[31:0];
                                o.flags[FFLAG_NX] = inexact;
                            end
                        end
                    end
                end
            end

            NFPU_FCVT_F_W, NFPU_FCVT_F_WU: begin
                if (u.is_zero) begin
                    o.fp_res = is_dbl ? 64'd0 : {32'hffff_ffff, 32'd0};
                end
                else if (is_dbl) begin
                    biased_ed = 11'(u.exp + 13'sd1023);
                    o.fp_res  = {u.sign, biased_ed, u.sig[51:0]};
                end
                else begin
                    guard     = u.sig[28];
                    sticky    = |u.sig[27:0];
                    inc       = round_inc(mode, u.sign, u.sig[29], guard, sticky);
                    rounded25 = {1'b0, u.sig[52:29]} + {24'd0, inc};
                    if (rounded25[24]) begin
                        biased_es = 8'(u.exp + 13'sd128);
                        o.fp_res  = {32'hffff_ffff, u.sign, biased_es, rounded25[23:1]};
                    end
                    else begin
                        biased_es = 8'(u.exp + 13'sd127);
                        o.fp_res  = {32'hffff_ffff, u.sign, biased_es, rounded25[22:0]};
                    end
                    o.flags[FFLAG_NX] = guard || sticky;
                end
            end

            NFPU_FCVT_D_S: begin
                if (u.is_nan) begin
                    o.fp_res          = CANONICAL_QNAN_D;
                    o.flags[FFLAG_NV] = u.is_snan;
                end
                else if (u.is_inf) begin
                    o.fp_res = {u.sign, 11'h7ff, 52'd0};
                end
                else if (u.is_zero) begin
                    o.fp_res = {u.sign, 63'd0};
                end
                else begin
                    biased_ed = 11'(u.exp + 13'sd1023);
                    o.fp_res  = {u.sign, biased_ed, u.sig[51:0]};
                end
            end

            NFPU_FCVT_S_D: begin
                if (u.is_nan) begin
                    o.fp_res          = {32'hffff_ffff, CANONICAL_QNAN_S};
                    o.flags[FFLAG_NV] = u.is_snan;
                end
                else if (u.is_inf) begin
                    o.fp_res = {32'hffff_ffff, u.sign, 8'hff, 23'd0};
                end
                else if (u.is_zero) begin
                    o.fp_res = {32'hffff_ffff, u.sign, 31'd0};
                end
                else if (u.exp > 13'sd127) begin
                    o.fp_res          = {32'hffff_ffff, u.sign, round_to_max ? 31'h7f7f_ffff : 31'h7f80_0000};
                    o.flags[FFLAG_OF] = 1'b1;
                    o.flags[FFLAG_NX] = 1'b1;
                end
                else if (u.exp >= -13'sd126) begin
                    guard     = u.sig[28];
                    sticky    = |u.sig[27:0];
                    inc       = round_inc(mode, u.sign, u.sig[29], guard, sticky);
                    rounded25 = {1'b0, u.sig[52:29]} + {24'd0, inc};
                    final_e   = rounded25[24] ? (u.exp + 13'sd1) : u.exp;
                    if (final_e > 13'sd127) begin
                        o.fp_res          = {32'hffff_ffff, u.sign, round_to_max ? 31'h7f7f_ffff : 31'h7f80_0000};
                        o.flags[FFLAG_OF] = 1'b1;
                        o.flags[FFLAG_NX] = 1'b1;
                    end
                    else begin
                        biased_es         = 8'(final_e + 13'sd127);
                        o.fp_res          = {32'hffff_ffff, u.sign, biased_es,
                                             rounded25[24] ? rounded25[23:1] : rounded25[22:0]};
                        o.flags[FFLAG_NX] = guard || sticky;
                    end
                end
                else begin
                    rshift = 13'(-13'sd126 - u.exp);
                    if (rshift >= 13'd26) begin
                        aligned54   = 54'd0;
                        lost_sticky = 1'b1;
                    end
                    else begin
                        aligned54   = {1'b0, u.sig} >> rshift[4:0];
                        mask53      = (53'd1 << rshift[4:0]) - 53'd1;
                        lost_sticky = |(u.sig & mask53);
                    end
                    guard     = aligned54[28];
                    sticky    = (|aligned54[27:0]) || lost_sticky;
                    inexact   = guard || sticky;
                    inc       = round_inc(mode, u.sign, aligned54[29], guard, sticky);
                    rounded24 = {1'b0, aligned54[51:29]} + {23'd0, inc};
                    if (rounded24[23]) begin
                        o.fp_res          = {32'hffff_ffff, u.sign, 8'd1, 23'd0};
                        o.flags[FFLAG_NX] = inexact;
                    end
                    else begin
                        o.fp_res          = {32'hffff_ffff, u.sign, 8'd0, rounded24[22:0]};
                        o.flags[FFLAG_NX] = inexact;
                        o.flags[FFLAG_UF] = inexact;
                    end
                end
            end

            default: begin
            end
        endcase
        return o;
    endfunction

    // Stage 0: Register raw inputs (breaks PRF/bypass from unpack CLZ).
    logic         s0_valid;
    nova_fpu_op_t s0_op;
    logic         s0_double;
    logic [2:0]   s0_rm;
    logic [63:0]  s0_rs1_fp;
    logic [31:0]  s0_rs1_int;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0_valid   <= 1'b0;
            s0_op      <= NFPU_NONE;
            s0_double  <= 1'b0;
            s0_rm      <= 3'd0;
            s0_rs1_fp  <= 64'd0;
            s0_rs1_int <= 32'd0;
        end
        else if (flush) begin
            s0_valid <= 1'b0;
        end
        else begin
            s0_valid <= valid_in;
            if (valid_in) begin
                s0_op      <= fpu_op;
                s0_double  <= fp_double;
                s0_rm      <= rm;
                s0_rs1_fp  <= rs1_fp;
                s0_rs1_int <= rs1_int;
            end
        end
    end

    cvt_unpack_t s0_u;
    assign s0_u = unpack_input(s0_op, s0_double, s0_rs1_fp, s0_rs1_int);

    // Stage 1: Register unpacked operand.
    logic         s1_valid;
    nova_fpu_op_t s1_op;
    logic         s1_double;
    logic [2:0]   s1_rm;
    cvt_unpack_t  s1_u;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid  <= 1'b0;
            s1_op     <= NFPU_NONE;
            s1_double <= 1'b0;
            s1_rm     <= 3'd0;
            s1_u      <= '0;
        end
        else if (flush) begin
            s1_valid <= 1'b0;
        end
        else begin
            s1_valid <= s0_valid;
            if (s0_valid) begin
                s1_op     <= s0_op;
                s1_double <= s0_double;
                s1_rm     <= s0_rm;
                s1_u      <= s0_u;
            end
        end
    end

    // Stage 1b: Pre-shift / align significand -> Register (breaks barrel shifters from rounding/flags).
    logic         s1b_valid;
    nova_fpu_op_t s1b_op;
    logic         s1b_double;
    logic [2:0]   s1b_rm;
    cvt_unpack_t  s1b_u;
    logic [33:0]  s1b_int_mag;
    logic         s1b_int_guard;
    logic         s1b_int_sticky;
    logic [53:0]  s1b_sd_aligned;
    logic         s1b_sd_lost;
    logic         s1b_sd_subnorm;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1b_valid      <= 1'b0;
            s1b_op         <= NFPU_NONE;
            s1b_double     <= 1'b0;
            s1b_rm         <= 3'd0;
            s1b_u          <= '0;
            s1b_int_mag    <= 34'd0;
            s1b_int_guard  <= 1'b0;
            s1b_int_sticky <= 1'b0;
            s1b_sd_aligned <= 54'd0;
            s1b_sd_lost    <= 1'b0;
            s1b_sd_subnorm <= 1'b0;
        end
        else if (flush) begin
            s1b_valid <= 1'b0;
        end
        else begin
            s1b_valid <= s1_valid;
            if (s1_valid) begin
                logic [85:0] shifted86;
                logic [12:0] rshift;
                logic [52:0] mask53;

                s1b_op     <= s1_op;
                s1b_double <= s1_double;
                s1b_rm     <= s1_rm;
                s1b_u      <= s1_u;

                // Pre-shift for FCVT.W/WU.F
                if (s1_u.exp >= 13'sd0) begin
                    shifted86       = {33'd0, s1_u.sig} << s1_u.exp[5:0];
                    s1b_int_mag    <= shifted86[85:52];
                    s1b_int_guard  <= shifted86[51];
                    s1b_int_sticky <= |shifted86[50:0];
                end
                else if (s1_u.exp == -13'sd1) begin
                    s1b_int_mag    <= 34'd0;
                    s1b_int_guard  <= s1_u.sig[52];
                    s1b_int_sticky <= |s1_u.sig[51:0];
                end
                else begin
                    s1b_int_mag    <= 34'd0;
                    s1b_int_guard  <= 1'b0;
                    s1b_int_sticky <= 1'b1;
                end

                // Pre-shift for subnormal FCVT.S.D
                if (s1_u.exp < -13'sd126) begin
                    rshift          = 13'(-13'sd126 - s1_u.exp);
                    s1b_sd_subnorm <= 1'b1;
                    if (rshift >= 13'd26) begin
                        s1b_sd_aligned <= 54'd0;
                        s1b_sd_lost    <= 1'b1;
                    end
                    else begin
                        mask53          = (53'd1 << rshift[4:0]) - 53'd1;
                        s1b_sd_aligned <= {1'b0, s1_u.sig} >> rshift[4:0];
                        s1b_sd_lost    <= |(s1_u.sig & mask53);
                    end
                end
                else begin
                    s1b_sd_subnorm <= 1'b0;
                    s1b_sd_aligned <= {1'b0, s1_u.sig};
                    s1b_sd_lost    <= 1'b0;
                end
            end
        end
    end

    // Stage 2: Round/pack into registered outputs (4-cycle total pipelined latency).
    cvt_out_t    s1b_out;
    logic        s2_valid;
    logic [63:0] s2_fp_res;
    logic [31:0] s2_int_res;
    logic [4:0]  s2_fflags;

    always_comb begin
        logic        is_unsigned;
        logic [33:0] rounded_mag;
        logic        guard, sticky, inc, inexact, round_to_max;
        logic [24:0] rounded25;
        logic [23:0] rounded24;
        logic [10:0] biased_ed;
        logic [7:0]  biased_es;
        logic signed [12:0] final_e;

        s1b_out      = '0;
        is_unsigned  = (s1b_op == NFPU_FCVT_WU_F);
        rounded_mag  = 34'd0;
        guard        = 1'b0;
        sticky       = 1'b0;
        inc          = 1'b0;
        inexact      = 1'b0;
        round_to_max = (s1b_rm == RM_RTZ) || (s1b_rm == RM_RDN && !s1b_u.sign) || (s1b_rm == RM_RUP && s1b_u.sign);
        rounded25    = 25'd0;
        rounded24    = 24'd0;
        biased_ed    = 11'd0;
        biased_es    = 8'd0;
        final_e      = 13'sd0;

        case (s1b_op)
            NFPU_FCVT_W_F, NFPU_FCVT_WU_F: begin
                if (s1b_u.is_nan) begin
                    s1b_out.int_res         = is_unsigned ? 32'hffff_ffff : 32'h7fff_ffff;
                    s1b_out.flags[FFLAG_NV] = 1'b1;
                end
                else if (s1b_u.is_inf || s1b_u.exp > 13'sd32) begin
                    s1b_out.int_res = s1b_u.sign
                        ? (is_unsigned ? 32'h0000_0000 : 32'h8000_0000)
                        : (is_unsigned ? 32'hffff_ffff : 32'h7fff_ffff);
                    s1b_out.flags[FFLAG_NV] = 1'b1;
                end
                else if (s1b_u.is_zero) begin
                    s1b_out.int_res = 32'd0;
                end
                else begin
                    inexact     = s1b_int_guard || s1b_int_sticky;
                    inc         = round_inc(s1b_rm, s1b_u.sign, s1b_int_mag[0], s1b_int_guard, s1b_int_sticky);
                    rounded_mag = s1b_int_mag + {33'd0, inc};

                    if (is_unsigned) begin
                        if (s1b_u.sign && rounded_mag != 34'd0) begin
                            s1b_out.int_res         = 32'h0000_0000;
                            s1b_out.flags[FFLAG_NV] = 1'b1;
                        end
                        else if (!s1b_u.sign && rounded_mag > 34'h0_ffff_ffff) begin
                            s1b_out.int_res         = 32'hffff_ffff;
                            s1b_out.flags[FFLAG_NV] = 1'b1;
                        end
                        else begin
                            s1b_out.int_res         = rounded_mag[31:0];
                            s1b_out.flags[FFLAG_NX] = inexact;
                        end
                    end
                    else begin
                        if (s1b_u.sign) begin
                            if (rounded_mag > 34'h0_8000_0000) begin
                                s1b_out.int_res         = 32'h8000_0000;
                                s1b_out.flags[FFLAG_NV] = 1'b1;
                            end
                            else begin
                                s1b_out.int_res         = (32'd0 - rounded_mag[31:0]);
                                s1b_out.flags[FFLAG_NX] = inexact;
                            end
                        end
                        else begin
                            if (rounded_mag > 34'h0_7fff_ffff) begin
                                s1b_out.int_res         = 32'h7fff_ffff;
                                s1b_out.flags[FFLAG_NV] = 1'b1;
                            end
                            else begin
                                s1b_out.int_res         = rounded_mag[31:0];
                                s1b_out.flags[FFLAG_NX] = inexact;
                            end
                        end
                    end
                end
            end

            NFPU_FCVT_F_W, NFPU_FCVT_F_WU: begin
                if (s1b_u.is_zero) begin
                    s1b_out.fp_res = s1b_double ? 64'd0 : {32'hffff_ffff, 32'd0};
                end
                else if (s1b_double) begin
                    biased_ed      = 11'(s1b_u.exp + 13'sd1023);
                    s1b_out.fp_res = {s1b_u.sign, biased_ed, s1b_u.sig[51:0]};
                end
                else begin
                    guard     = s1b_u.sig[28];
                    sticky    = |s1b_u.sig[27:0];
                    inc       = round_inc(s1b_rm, s1b_u.sign, s1b_u.sig[29], guard, sticky);
                    rounded25 = {1'b0, s1b_u.sig[52:29]} + {24'd0, inc};
                    if (rounded25[24]) begin
                        biased_es      = 8'(s1b_u.exp + 13'sd128);
                        s1b_out.fp_res = {32'hffff_ffff, s1b_u.sign, biased_es, rounded25[23:1]};
                    end
                    else begin
                        biased_es      = 8'(s1b_u.exp + 13'sd127);
                        s1b_out.fp_res = {32'hffff_ffff, s1b_u.sign, biased_es, rounded25[22:0]};
                    end
                    s1b_out.flags[FFLAG_NX] = guard || sticky;
                end
            end

            NFPU_FCVT_D_S: begin
                if (s1b_u.is_nan) begin
                    s1b_out.fp_res          = CANONICAL_QNAN_D;
                    s1b_out.flags[FFLAG_NV] = s1b_u.is_snan;
                end
                else if (s1b_u.is_inf) begin
                    s1b_out.fp_res = {s1b_u.sign, 11'h7ff, 52'd0};
                end
                else if (s1b_u.is_zero) begin
                    s1b_out.fp_res = {s1b_u.sign, 63'd0};
                end
                else begin
                    biased_ed      = 11'(s1b_u.exp + 13'sd1023);
                    s1b_out.fp_res = {s1b_u.sign, biased_ed, s1b_u.sig[51:0]};
                end
            end

            NFPU_FCVT_S_D: begin
                if (s1b_u.is_nan) begin
                    s1b_out.fp_res          = {32'hffff_ffff, CANONICAL_QNAN_S};
                    s1b_out.flags[FFLAG_NV] = s1b_u.is_snan;
                end
                else if (s1b_u.is_inf) begin
                    s1b_out.fp_res = {32'hffff_ffff, s1b_u.sign, 8'hff, 23'd0};
                end
                else if (s1b_u.is_zero) begin
                    s1b_out.fp_res = {32'hffff_ffff, s1b_u.sign, 31'd0};
                end
                else if (s1b_u.exp > 13'sd127) begin
                    s1b_out.fp_res          = {32'hffff_ffff, s1b_u.sign, round_to_max ? 31'h7f7f_ffff : 31'h7f80_0000};
                    s1b_out.flags[FFLAG_OF] = 1'b1;
                    s1b_out.flags[FFLAG_NX] = 1'b1;
                end
                else if (!s1b_sd_subnorm) begin
                    guard     = s1b_u.sig[28];
                    sticky    = |s1b_u.sig[27:0];
                    inc       = round_inc(s1b_rm, s1b_u.sign, s1b_u.sig[29], guard, sticky);
                    rounded25 = {1'b0, s1b_u.sig[52:29]} + {24'd0, inc};
                    final_e   = rounded25[24] ? (s1b_u.exp + 13'sd1) : s1b_u.exp;
                    if (final_e > 13'sd127) begin
                        s1b_out.fp_res          = {32'hffff_ffff, s1b_u.sign, round_to_max ? 31'h7f7f_ffff : 31'h7f80_0000};
                        s1b_out.flags[FFLAG_OF] = 1'b1;
                        s1b_out.flags[FFLAG_NX] = 1'b1;
                    end
                    else begin
                        biased_es               = 8'(final_e + 13'sd127);
                        s1b_out.fp_res          = {32'hffff_ffff, s1b_u.sign, biased_es,
                                                   rounded25[24] ? rounded25[23:1] : rounded25[22:0]};
                        s1b_out.flags[FFLAG_NX] = guard || sticky;
                    end
                end
                else begin
                    guard     = s1b_sd_aligned[28];
                    sticky    = (|s1b_sd_aligned[27:0]) || s1b_sd_lost;
                    inexact   = guard || sticky;
                    inc       = round_inc(s1b_rm, s1b_u.sign, s1b_sd_aligned[29], guard, sticky);
                    rounded24 = {1'b0, s1b_sd_aligned[51:29]} + {23'd0, inc};
                    if (rounded24[23]) begin
                        s1b_out.fp_res          = {32'hffff_ffff, s1b_u.sign, 8'd1, 23'd0};
                        s1b_out.flags[FFLAG_NX] = inexact;
                    end
                    else begin
                        s1b_out.fp_res          = {32'hffff_ffff, s1b_u.sign, 8'd0, rounded24[22:0]};
                        s1b_out.flags[FFLAG_NX] = inexact;
                        s1b_out.flags[FFLAG_UF] = inexact;
                    end
                end
            end

            default: begin
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_valid   <= 1'b0;
            s2_fp_res  <= 64'd0;
            s2_int_res <= 32'd0;
            s2_fflags  <= 5'd0;
        end
        else if (flush) begin
            s2_valid <= 1'b0;
        end
        else begin
            s2_valid <= s1b_valid;
            if (s1b_valid) begin
                s2_fp_res  <= s1b_out.fp_res;
                s2_int_res <= s1b_out.int_res;
                s2_fflags  <= s1b_out.flags;
            end
        end
    end

    assign valid_out  = s2_valid;
    assign fp_result  = s2_fp_res;
    assign int_result = s2_int_res;
    assign fflags     = s2_fflags;
endmodule
`endif
