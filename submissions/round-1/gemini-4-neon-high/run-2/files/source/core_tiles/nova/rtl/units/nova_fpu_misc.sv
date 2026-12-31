`ifndef NOVA_FPU_MISC_SV
`define NOVA_FPU_MISC_SV
`include "nova_pkg.vh"

// Single-cycle combinational IEEE-754 misc/compare/move unit for F and D:
// FSGNJ, FSGNJN, FSGNJX, FMIN, FMAX, FEQ, FLT, FLE, FCLASS, FMV.X.W, FMV.W.X.
// Applies RISC-V NaN-boxing on all single-precision inputs except FMV.X.W.
module nova_fpu_misc (
    input  nova_pkg::nova_fpu_op_t fpu_op,
    input  logic                   fp_double,
    input  logic [63:0]            rs1_fp,
    input  logic [63:0]            rs2_fp,
    input  logic [31:0]            rs1_int,
    output logic [63:0]            fp_result,
    output logic [31:0]            int_result,
    output logic [4:0]             fflags
);
    import nova_pkg::*;

    // NaN-boxing check for single-precision inputs.
    logic        a_boxed;
    logic        b_boxed;
    logic [31:0] a_s;
    logic [31:0] b_s;
    logic [63:0] a_d;
    logic [63:0] b_d;

    assign a_boxed = &rs1_fp[63:32];
    assign b_boxed = &rs2_fp[63:32];
    assign a_s     = a_boxed ? rs1_fp[31:0] : CANONICAL_QNAN_S;
    assign b_s     = b_boxed ? rs2_fp[31:0] : CANONICAL_QNAN_S;
    assign a_d     = rs1_fp;
    assign b_d     = rs2_fp;

    // Classification helpers for A and B in active precision.
    logic        a_sign, b_sign;
    logic [10:0] a_exp, b_exp;
    logic [51:0] a_frac, b_frac;
    logic        a_exp_zero, b_exp_zero;
    logic        a_exp_all1, b_exp_all1;
    logic        a_frac_zero, b_frac_zero;
    logic        a_is_zero, b_is_zero;
    logic        a_is_subnorm, b_is_subnorm;
    logic        a_is_inf, b_is_inf;
    logic        a_is_nan, b_is_nan;
    logic        a_is_snan, b_is_snan;
    logic        a_is_qnan, b_is_qnan;

    always_comb begin
        if (fp_double) begin
            a_sign      = a_d[63];
            a_exp       = a_d[62:52];
            a_frac      = a_d[51:0];
            a_exp_zero  = (a_exp == 11'd0);
            a_exp_all1  = (a_exp == 11'h7ff);
            a_frac_zero = (a_frac == 52'd0);
            a_is_snan   = a_exp_all1 && !a_frac_zero && !a_d[51];

            b_sign      = b_d[63];
            b_exp       = b_d[62:52];
            b_frac      = b_d[51:0];
            b_exp_zero  = (b_exp == 11'd0);
            b_exp_all1  = (b_exp == 11'h7ff);
            b_frac_zero = (b_frac == 52'd0);
            b_is_snan   = b_exp_all1 && !b_frac_zero && !b_d[51];
        end
        else begin
            a_sign      = a_s[31];
            a_exp       = {3'b0, a_s[30:23]};
            a_frac      = {a_s[22:0], 29'd0};
            a_exp_zero  = (a_s[30:23] == 8'd0);
            a_exp_all1  = (a_s[30:23] == 8'hff);
            a_frac_zero = (a_s[22:0] == 23'd0);
            a_is_snan   = a_exp_all1 && !a_frac_zero && !a_s[22];

            b_sign      = b_s[31];
            b_exp       = {3'b0, b_s[30:23]};
            b_frac      = {b_s[22:0], 29'd0};
            b_exp_zero  = (b_s[30:23] == 8'd0);
            b_exp_all1  = (b_s[30:23] == 8'hff);
            b_frac_zero = (b_s[22:0] == 23'd0);
            b_is_snan   = b_exp_all1 && !b_frac_zero && !b_s[22];
        end

        a_is_zero    = a_exp_zero && a_frac_zero;
        a_is_subnorm = a_exp_zero && !a_frac_zero;
        a_is_inf     = a_exp_all1 && a_frac_zero;
        a_is_nan     = a_exp_all1 && !a_frac_zero;
        a_is_qnan    = a_is_nan && !a_is_snan;

        b_is_zero    = b_exp_zero && b_frac_zero;
        b_is_subnorm = b_exp_zero && !b_frac_zero;
        b_is_inf     = b_exp_all1 && b_frac_zero;
        b_is_nan     = b_exp_all1 && !b_frac_zero;
        b_is_qnan    = b_is_nan && !b_is_snan;
    end

    // Magnitude comparison for non-NaN operands (63-bit unsigned exp+frac).
    logic [62:0] a_mag;
    logic [62:0] b_mag;
    logic        both_zero;
    logic        a_eq_b;
    logic        a_lt_b;

    assign a_mag     = {a_exp, a_frac};
    assign b_mag     = {b_exp, b_frac};
    assign both_zero = a_is_zero && b_is_zero;
    assign a_eq_b    = both_zero || ((a_sign == b_sign) && (a_mag == b_mag));

    always_comb begin
        if (both_zero) begin
            a_lt_b = 1'b0;
        end
        else if (a_sign != b_sign) begin
            a_lt_b = a_sign; // negative < positive
        end
        else if (a_sign) begin
            a_lt_b = (a_mag > b_mag); // both negative: larger mag is smaller
        end
        else begin
            a_lt_b = (a_mag < b_mag); // both positive
        end
    end

    // FMIN/FMAX order treats -0.0 as strictly less than +0.0.
    logic a_lt_b_minmax;
    assign a_lt_b_minmax = both_zero ? (a_sign && !b_sign) : a_lt_b;

    // FCLASS 10-bit bitmask.
    logic [9:0] fclass_mask;
    assign fclass_mask = {
        a_is_qnan,
        a_is_snan,
        !a_sign && a_is_inf,
        !a_sign && !a_exp_zero && !a_exp_all1,
        !a_sign && a_is_subnorm,
        !a_sign && a_is_zero,
        a_sign  && a_is_zero,
        a_sign  && a_is_subnorm,
        a_sign  && !a_exp_zero && !a_exp_all1,
        a_sign  && a_is_inf
    };

    // Sign-injection sign bit.
    logic sgnj_sign;
    always_comb begin
        case (fpu_op)
            NFPU_FSGNJ: begin
                sgnj_sign = b_sign;
            end

            NFPU_FSGNJN: begin
                sgnj_sign = ~b_sign;
            end

            default: begin
                sgnj_sign = a_sign ^ b_sign;
            end
        endcase
    end

    always_comb begin
        logic pick_a;
        pick_a     = 1'b0;
        fp_result  = 64'd0;
        int_result = 32'd0;
        fflags     = 5'd0;

        case (fpu_op)
            NFPU_FSGNJ, NFPU_FSGNJN, NFPU_FSGNJX: begin
                if (fp_double) begin
                    fp_result = {sgnj_sign, a_d[62:0]};
                end
                else begin
                    fp_result = {32'hffff_ffff, sgnj_sign, a_s[30:0]};
                end
            end

            NFPU_FMIN, NFPU_FMAX: begin
                fflags[FFLAG_NV] = a_is_snan || b_is_snan;
                if (a_is_nan && b_is_nan) begin
                    fp_result = fp_double ? CANONICAL_QNAN_D : {32'hffff_ffff, CANONICAL_QNAN_S};
                end
                else if (a_is_nan) begin
                    fp_result = fp_double ? b_d : {32'hffff_ffff, b_s};
                end
                else if (b_is_nan) begin
                    fp_result = fp_double ? a_d : {32'hffff_ffff, a_s};
                end
                else begin
                    pick_a = (fpu_op == NFPU_FMIN) ? a_lt_b_minmax : !a_lt_b_minmax;
                    fp_result = fp_double ? (pick_a ? a_d : b_d) : {32'hffff_ffff, pick_a ? a_s : b_s};
                end
            end

            NFPU_FEQ: begin
                fflags[FFLAG_NV] = a_is_snan || b_is_snan;
                int_result = {31'd0, !(a_is_nan || b_is_nan) && a_eq_b};
            end

            NFPU_FLT: begin
                fflags[FFLAG_NV] = a_is_nan || b_is_nan;
                int_result = {31'd0, !(a_is_nan || b_is_nan) && a_lt_b};
            end

            NFPU_FLE: begin
                fflags[FFLAG_NV] = a_is_nan || b_is_nan;
                int_result = {31'd0, !(a_is_nan || b_is_nan) && (a_lt_b || a_eq_b)};
            end

            NFPU_FCLASS: begin
                int_result = {22'd0, fclass_mask};
            end

            NFPU_FMV_X_W: begin
                // FMV.X.W ignores NaN-boxing and copies raw low 32 bits.
                int_result = rs1_fp[31:0];
            end

            NFPU_FMV_W_X: begin
                fp_result = {32'hffff_ffff, rs1_int};
            end

            default: begin
            end
        endcase
    end
endmodule
`endif
