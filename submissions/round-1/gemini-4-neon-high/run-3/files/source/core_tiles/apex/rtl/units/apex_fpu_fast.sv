`ifndef APEX_FPU_FAST_SV
`define APEX_FPU_FAST_SV
`include "core_uarch_pkg.vh"

// Single-cycle combinational FP operations: FSGNJ/N/X, FMIN/FMAX, FEQ/FLT/FLE,
// FCLASS, FMV.X.W and FMV.W.X for both single (F) and double (D) precision.
module apex_fpu_fast (
    input  core_uarch_pkg::fpu_op_t op,
    input  logic                    is_double,
    input  logic [63:0]             a_raw,
    input  logic [63:0]             b_raw,
    input  logic [31:0]             int_a,
    output logic [63:0]             fp_result,
    output logic [31:0]             int_result,
    output logic [4:0]              fflags // {NV, DZ, OF, UF, NX}
);
    import core_uarch_pkg::*;

    localparam logic [31:0] CANON_NAN_S = 32'h7fc0_0000;
    localparam logic [63:0] CANON_NAN_D = 64'h7ff8_0000_0000_0000;

    // Single-precision NaN-box checks run in parallel with magnitude compare.
    logic        a_box_ok;
    logic        b_box_ok;
    logic [31:0] a_s;
    logic [31:0] b_s;
    assign a_box_ok = (&a_raw[63:32]);
    assign b_box_ok = (&b_raw[63:32]);
    assign a_s      = a_box_ok ? a_raw[31:0] : CANON_NAN_S;
    assign b_s      = b_box_ok ? b_raw[31:0] : CANON_NAN_S;

    // Unified raw fields (skip box-check mux before the 63-bit magnitude compare;
    // an improperly boxed SP operand forces a_is_nan/b_is_nan so lt_val/eq_val are unused).
    logic        a_sign;
    logic        b_sign;
    logic [10:0] a_exp;
    logic [10:0] b_exp;
    logic [51:0] a_frac;
    logic [51:0] b_frac;
    logic        a_exp_all1;
    logic        b_exp_all1;
    logic        a_exp_zero;
    logic        b_exp_zero;
    logic        a_frac_zero;
    logic        b_frac_zero;
    logic        a_is_nan;
    logic        b_is_nan;
    logic        a_is_snan;
    logic        b_is_snan;
    logic        a_is_qnan;
    logic        a_is_inf;
    logic        a_is_zero;
    logic        b_is_zero;
    logic        a_is_sub;

    always_comb begin
        if (is_double) begin
            a_sign     = a_raw[63];
            b_sign     = b_raw[63];
            a_exp      = a_raw[62:52];
            b_exp      = b_raw[62:52];
            a_frac     = a_raw[51:0];
            b_frac     = b_raw[51:0];
            a_exp_all1 = (a_raw[62:52] == 11'h7ff);
            b_exp_all1 = (b_raw[62:52] == 11'h7ff);
        end
        else begin
            a_sign     = a_raw[31];
            b_sign     = b_raw[31];
            a_exp      = {3'b0, a_raw[30:23]};
            b_exp      = {3'b0, b_raw[30:23]};
            a_frac     = {a_raw[22:0], 29'b0};
            b_frac     = {b_raw[22:0], 29'b0};
            a_exp_all1 = (a_raw[30:23] == 8'hff);
            b_exp_all1 = (b_raw[30:23] == 8'hff);
        end

        a_exp_zero  = (a_exp == 11'd0);
        b_exp_zero  = (b_exp == 11'd0);
        a_frac_zero = (a_frac == 52'd0);
        b_frac_zero = (b_frac == 52'd0);

        a_is_nan  = (!is_double && !a_box_ok) || (a_exp_all1 && !a_frac_zero);
        b_is_nan  = (!is_double && !b_box_ok) || (b_exp_all1 && !b_frac_zero);
        a_is_snan = (is_double || a_box_ok) && (a_exp_all1 && !a_frac_zero) && !a_frac[51];
        b_is_snan = (is_double || b_box_ok) && (b_exp_all1 && !b_frac_zero) && !b_frac[51];
        a_is_qnan = (!is_double && !a_box_ok) || (a_exp_all1 && !a_frac_zero && a_frac[51]);
        a_is_inf  = (is_double || a_box_ok) && a_exp_all1 && a_frac_zero;
        a_is_zero = (is_double || a_box_ok) && a_exp_zero && a_frac_zero;
        b_is_zero = (is_double || b_box_ok) && b_exp_zero && b_frac_zero;
        a_is_sub  = (is_double || a_box_ok) && a_exp_zero && !a_frac_zero;
    end

    // Magnitude / total ordering comparison (valid when neither is NaN).
    logic [62:0] a_mag;
    logic [62:0] b_mag;
    logic        both_zero;
    logic        eq_val;
    logic        lt_val;

    assign a_mag     = {a_exp, a_frac};
    assign b_mag     = {b_exp, b_frac};
    assign both_zero = a_is_zero && b_is_zero;
    assign eq_val    = both_zero || ((a_sign == b_sign) && (a_mag == b_mag));

    always_comb begin
        if (both_zero) begin
            lt_val = 1'b0;
        end
        else if (a_sign != b_sign) begin
            lt_val = a_sign; // negative < positive
        end
        else if (a_sign) begin
            lt_val = (a_mag > b_mag); // both negative: larger mag is smaller
        end
        else begin
            lt_val = (a_mag < b_mag);
        end
    end

    // FCLASS bitmask.
    logic       a_is_norm;
    logic [9:0] fclass_mask;
    assign a_is_norm = (is_double || a_box_ok) && !a_exp_all1 && !a_exp_zero;
    assign fclass_mask = {
        a_is_qnan,                               // bit 9: qNaN
        a_is_snan,                               // bit 8: sNaN
        !a_sign && a_is_inf,                     // bit 7: +inf
        !a_sign && a_is_norm,                    // bit 6: +normal
        !a_sign && a_is_sub,                     // bit 5: +subnormal
        !a_sign && a_is_zero,                    // bit 4: +0
        a_sign  && a_is_zero,                    // bit 3: -0
        a_sign  && a_is_sub,                     // bit 2: -subnormal
        a_sign  && a_is_norm,                    // bit 1: -normal
        a_sign  && a_is_inf                      // bit 0: -inf
    };

    always_comb begin
        fp_result  = 64'd0;
        int_result = 32'd0;
        fflags     = 5'b00000;

        case (op)
            FPU_FSGNJ: begin
                if (is_double) begin
                    fp_result = {b_raw[63], a_raw[62:0]};
                end
                else begin
                    fp_result = box_sp({b_s[31], a_s[30:0]});
                end
            end

            FPU_FSGNJN: begin
                if (is_double) begin
                    fp_result = {~b_raw[63], a_raw[62:0]};
                end
                else begin
                    fp_result = box_sp({~b_s[31], a_s[30:0]});
                end
            end

            FPU_FSGNJX: begin
                if (is_double) begin
                    fp_result = {a_raw[63] ^ b_raw[63], a_raw[62:0]};
                end
                else begin
                    fp_result = box_sp({a_s[31] ^ b_s[31], a_s[30:0]});
                end
            end

            FPU_FMIN: begin
                fflags[4] = a_is_snan || b_is_snan;
                if (a_is_nan && b_is_nan) begin
                    fp_result = is_double ? CANON_NAN_D : box_sp(CANON_NAN_S);
                end
                else if (a_is_nan) begin
                    fp_result = is_double ? b_raw : box_sp(b_s);
                end
                else if (b_is_nan) begin
                    fp_result = is_double ? a_raw : box_sp(a_s);
                end
                else if (both_zero) begin
                    // FMIN(-0.0, +0.0) = -0.0
                    fp_result = is_double ? {a_sign | b_sign, 63'd0} : box_sp({a_sign | b_sign, 31'd0});
                end
                else begin
                    fp_result = lt_val ? (is_double ? a_raw : box_sp(a_s))
                                       : (is_double ? b_raw : box_sp(b_s));
                end
            end

            FPU_FMAX: begin
                fflags[4] = a_is_snan || b_is_snan;
                if (a_is_nan && b_is_nan) begin
                    fp_result = is_double ? CANON_NAN_D : box_sp(CANON_NAN_S);
                end
                else if (a_is_nan) begin
                    fp_result = is_double ? b_raw : box_sp(b_s);
                end
                else if (b_is_nan) begin
                    fp_result = is_double ? a_raw : box_sp(a_s);
                end
                else if (both_zero) begin
                    // FMAX(-0.0, +0.0) = +0.0
                    fp_result = is_double ? {a_sign & b_sign, 63'd0} : box_sp({a_sign & b_sign, 31'd0});
                end
                else begin
                    fp_result = lt_val ? (is_double ? b_raw : box_sp(b_s))
                                       : (is_double ? a_raw : box_sp(a_s));
                end
            end

            FPU_FEQ: begin
                fflags[4]  = a_is_snan || b_is_snan;
                int_result = {31'd0, !(a_is_nan || b_is_nan) && eq_val};
            end

            FPU_FLT: begin
                fflags[4]  = a_is_nan || b_is_nan;
                int_result = {31'd0, !(a_is_nan || b_is_nan) && lt_val};
            end

            FPU_FLE: begin
                fflags[4]  = a_is_nan || b_is_nan;
                int_result = {31'd0, !(a_is_nan || b_is_nan) && (lt_val || eq_val)};
            end

            FPU_FCLASS: begin
                int_result = {22'd0, fclass_mask};
            end

            FPU_FMV_X_W: begin
                // FMV.X.W transfers raw low 32 bits without NaN-box check.
                int_result = a_raw[31:0];
            end

            FPU_FMV_W_X: begin
                fp_result = box_sp(int_a);
            end

            default: begin
            end
        endcase
    end
endmodule
`endif
