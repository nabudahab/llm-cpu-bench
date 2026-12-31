`include "tandem_pkg.vh"

// Sign injection, minimum/maximum, comparison, classification, register moves
// and conversion to integers. Operands are presented in stage 1. first_integer
// is valid during stage 2; float_result, converted and flags during stage 3.
module fpu_misc import tandem_pkg::*; (
    input logic clk,
    input fp_op_t op,
    input logic double_format,
    input logic is_unsigned,
    input logic [2:0] rounding,
    input logic [63:0] a,       // raw register contents
    input logic [63:0] b,
    input logic [31:0] integer_a,
    input logic a_sign,
    input logic [12:0] a_exponent,
    input logic [52:0] a_mantissa,
    input logic a_nan, a_signaling, a_infinity, a_zero,
    input logic b_sign,
    input logic [12:0] b_exponent,
    input logic [52:0] b_mantissa,
    input logic b_nan, b_signaling, b_zero,
    output logic [63:0] float_result,
    output logic float_boxed,         // bits 63:32 of float_result are all ones
    output logic [31:0] first_integer, // comparison, class or move to an x register
    output logic [31:0] converted,
    output logic [4:0] flags
);
    // A single operand that is not NaN-boxed counts as the canonical NaN.
    logic [31:0] single_a;
    logic [31:0] single_b;
    assign single_a = &a[63:32] ? a[31:0] : 32'h7fc00000;
    assign single_b = &b[63:32] ? b[31:0] : 32'h7fc00000;

    // Sign-magnitude order. In unpacked form one comparator serves both formats;
    // the leading significand bit orders subnormal below normal numbers.
    logic magnitude_less;
    logic magnitude_equal;
    logic less;
    logic equal;
    always_comb begin
        magnitude_less = {a_exponent, a_mantissa} < {b_exponent, b_mantissa};
        magnitude_equal = {a_exponent, a_mantissa} == {b_exponent, b_mantissa};
        equal = (magnitude_equal && a_sign == b_sign) || (a_zero && b_zero);
        if (a_sign != b_sign) begin
            less = a_sign;
        end
        else begin
            less = a_sign ? !magnitude_less && !magnitude_equal : magnitude_less;
        end
    end

    logic any_nan;
    logic any_signaling;
    assign any_nan = a_nan || b_nan;
    assign any_signaling = a_signaling || b_signaling;

    // ---- Stage 1: comparison facts and the coarse part of the conversion shift ----
    fp_op_t op_q;
    logic double_q;
    logic [63:0] a_q;
    logic [63:0] b_q;
    logic [31:0] integer_q;
    logic less_q;
    logic equal_q;
    logic any_nan_q;
    logic any_signaling_q;
    logic a_nan_q;
    logic b_nan_q;
    logic [9:0] class_q;
    logic subnormal;
    logic ordinary; // neither NaN, infinity nor zero
    assign ordinary = !a_nan && !a_infinity && !a_zero;
    assign subnormal = ordinary && !a_mantissa[52];
    always_ff @(posedge clk) begin
        op_q <= op;
        double_q <= double_format;
        a_q <= double_format ? a : {32'hffffffff, single_a};
        b_q <= double_format ? b : {32'hffffffff, single_b};
        // FP_MV_XF copies the low bits whatever the upper half holds.
        if (op == FP_MV_XF) begin
            a_q <= a;
        end
        integer_q <= integer_a;
        less_q <= less;
        equal_q <= equal;
        any_nan_q <= any_nan;
        any_signaling_q <= any_signaling;
        a_nan_q <= a_nan;
        b_nan_q <= b_nan;
        class_q[0] <= a_infinity && a_sign;
        class_q[1] <= ordinary && !subnormal && a_sign;
        class_q[2] <= subnormal && a_sign;
        class_q[3] <= a_zero && a_sign;
        class_q[4] <= a_zero && !a_sign;
        class_q[5] <= subnormal && !a_sign;
        class_q[6] <= ordinary && !subnormal && !a_sign;
        class_q[7] <= a_infinity && !a_sign;
        class_q[8] <= a_signaling;
        class_q[9] <= a_nan && !a_signaling;
    end

    // The conversion shifts right until weight 2^31 reaches the top bit.
    logic signed [13:0] distance;
    logic [54:0] coarse;
    logic [54:0] coarse_q;
    logic lost;
    logic lost_q;
    logic [3:0] fine_q;
    logic saturate_q;
    logic a_sign_q;
    logic unsigned_q;
    logic [2:0] rounding_q;
    assign distance = 14'sd1054 - $signed({1'b0, a_exponent});
    always_comb begin
        coarse = {a_mantissa, 2'b00};
        lost = 1'b0;
        if (distance >= 14'sd64) begin
            coarse = '0;
            lost = |a_mantissa;
        end
        else if (distance[5:4] == 2'd3) begin
            coarse = {48'b0, a_mantissa[52:46]};
            lost = |a_mantissa[45:0];
        end
        else if (distance[5:4] == 2'd2) begin
            coarse = {32'b0, a_mantissa[52:30]};
            lost = |a_mantissa[29:0];
        end
        else if (distance[5:4] == 2'd1) begin
            coarse = {16'b0, a_mantissa[52:14]};
            lost = |a_mantissa[13:0];
        end
    end
    always_ff @(posedge clk) begin
        coarse_q <= coarse;
        lost_q <= lost;
        fine_q <= distance[3:0];
        saturate_q <= a_nan || a_infinity || distance < 0;
        a_sign_q <= a_sign;
        unsigned_q <= is_unsigned;
        rounding_q <= rounding;
    end

    // ---- Stage 2: results other than conversions; fine shift ----
    logic [63:0] first_float;
    logic [4:0] first_flags;
    always_comb begin
        logic pick_a;
        logic sign;
        first_flags = '0;
        first_integer = '0;
        case (op_q)
            FP_LE: begin
                first_integer[0] = !any_nan_q && (less_q || equal_q);
                first_flags[4] = any_nan_q;
            end

            FP_LT: begin
                first_integer[0] = !any_nan_q && less_q && !equal_q;
                first_flags[4] = any_nan_q;
            end

            FP_EQ: begin
                first_integer[0] = !any_nan_q && equal_q;
                first_flags[4] = any_signaling_q;
            end

            FP_CLASS: begin
                first_integer[9:0] = class_q;
            end

            default: begin // FP_MV_XF
                first_integer = a_q[31:0];
            end
        endcase

        pick_a = !a_nan_q && (b_nan_q || (op_q == FP_MIN) == less_q);
        case (op_q)
            FP_SGNJ: begin
                sign = double_q ? b_q[63] : b_q[31];
            end

            FP_SGNJN: begin
                sign = double_q ? !b_q[63] : !b_q[31];
            end

            default: begin
                sign = double_q ? a_q[63] ^ b_q[63] : a_q[31] ^ b_q[31];
            end
        endcase
        case (op_q)
            FP_MV_FX: begin
                first_float = {32'hffffffff, integer_q};
            end

            FP_MIN, FP_MAX: begin
                first_flags[4] = any_signaling_q;
                if (a_nan_q && b_nan_q) begin
                    first_float = double_q ? 64'h7ff8000000000000 : 64'hffffffff7fc00000;
                end
                else begin
                    first_float = pick_a ? a_q : b_q;
                end
            end

            default: begin // sign injection
                first_float = a_q;
                if (double_q) begin
                    first_float[63] = sign;
                end
                else begin
                    first_float[31] = sign;
                end
            end
        endcase
    end

    // The integer part in bits 34:3, the guard bit, then two bits that
    // collect the sticky value.
    logic [34:0] shifted;
    always_comb begin
        logic [54:0] value;
        logic [54:0] dropped;
        value = coarse_q >> fine_q;
        dropped = coarse_q & ~({55{1'b1}} << fine_q);
        shifted = {value[54:21], |value[20:0] | (|dropped) | lost_q};
    end

    // ---- Stage 3: round the conversion ----
    logic convert;
    logic [31:0] magnitude;
    logic guard;
    logic sticky;
    logic negative;
    logic target_unsigned;
    logic saturate;
    logic saturate_high;
    logic [2:0] mode;
    logic [4:0] converted_flags;
    logic [4:0] first_flags_q;
    always_ff @(posedge clk) begin
        float_result <= first_float;
        float_boxed <= &first_float[63:32];
        first_flags_q <= first_flags;
        convert <= op_q == FP_CVT_IF;
        magnitude <= shifted[34:3];
        guard <= shifted[2];
        sticky <= |shifted[1:0];
        negative <= a_sign_q && !a_nan_q;
        target_unsigned <= unsigned_q;
        saturate <= saturate_q;
        saturate_high <= a_nan_q || !a_sign_q;
        mode <= rounding_q;
    end
    always_comb begin
        logic up;
        logic invalid;
        case (mode)
            3'd0: begin
                up = guard && (sticky || magnitude[0]);
            end

            3'd2: begin
                up = negative && (guard || sticky);
            end

            3'd3: begin
                up = !negative && (guard || sticky);
            end

            3'd4: begin
                up = guard;
            end

            default: begin
                up = 1'b0;
            end
        endcase
        if (target_unsigned) begin
            invalid = negative ? magnitude != '0 || up : &magnitude && up;
        end
        else begin
            invalid = negative ? magnitude[31] && (|magnitude[30:0] || up) : magnitude[31] || (&magnitude[30:0] && up);
        end
        invalid = invalid || saturate;
        // -(m + up) = ~m + !up
        converted = (magnitude ^ {32{negative}}) + {31'b0, negative ^ up};
        if (invalid) begin
            if (target_unsigned) begin
                converted = {32{saturate_high}};
            end
            else begin
                converted = {!saturate_high, {31{saturate_high}}};
            end
        end
        converted_flags = {invalid, 3'b000, !invalid && (guard || sticky)};
    end
    assign flags = convert ? converted_flags : first_flags_q;
endmodule
