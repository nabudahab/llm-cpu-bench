// Three-stage floating-point unit for sign injection, min/max, compares, classify,
// moves and conversions to integer. Operands enter in stage 1; result and flags are
// combinational from stage 3 registers, two edges later. Integer results occupy
// result[31:0].
module fmisc (
    input logic clk,
    input logic [4:0] funct5,     // instruction[31:27]
    input logic [2:0] funct3,
    input logic [2:0] rounding,   // resolved mode, used by conversions
    input logic is_double,
    input logic is_unsigned,      // fcvt.wu
    input logic [63:0] operand_a,
    input logic [63:0] operand_b,
    input logic [31:0] operand_integer,
    output logic [63:0] result,   // of everything but conversions
    output logic [31:0] converted,
    output logic [4:0] flags
);
    localparam logic [4:0] SIGN_INJECT = 5'h04;
    localparam logic [4:0] MIN_MAX = 5'h05;
    localparam logic [4:0] COMPARE = 5'h14;
    localparam logic [4:0] TO_INTEGER = 5'h18;
    localparam logic [4:0] MOVE_TO_INTEGER = 5'h1c;

    // Stage 1: unpack and compare. S values are widened to {value, 32'b0} for the
    // magnitude compare.
    logic [63:0] a;
    logic [63:0] b;
    logic a_exponent_ones;
    logic a_exponent_zero;
    logic a_fraction_zero;
    logic a_quiet_bit;
    logic a_nan;
    logic b_nan;
    logic b_quiet_bit;
    logic [63:0] canonical_nan;
    logic [10:0] a_exponent;
    logic signed [12:0] distance; // 31 - unbiased exponent
    always_comb begin
        canonical_nan = is_double ? 64'h7ff8000000000000 : 64'hffffffff7fc00000;
        a = (is_double || &operand_a[63:32]) ? operand_a : canonical_nan;
        b = (is_double || &operand_b[63:32]) ? operand_b : canonical_nan;
        a_exponent_ones = is_double ? &a[62:52] : &a[30:23];
        a_exponent_zero = is_double ? a[62:52] == '0 : a[30:23] == '0;
        a_fraction_zero = is_double ? a[51:0] == '0 : a[22:0] == '0;
        a_quiet_bit = is_double ? a[51] : a[22];
        a_nan = a_exponent_ones && !a_fraction_zero;
        b_nan = is_double ? &b[62:52] && b[51:0] != '0 : &b[30:23] && b[22:0] != '0;
        b_quiet_bit = is_double ? b[51] : b[22];
        a_exponent = is_double ? a[62:52] : {a[30], {3{!a[30]}}, a[29:23]};
        distance = 13'sd1054 - 13'(a_exponent);
    end

    logic [63:0] s2_a;
    logic [63:0] s2_b;
    logic s2_magnitude_less;
    logic s2_magnitude_equal;
    logic s2_a_sign;
    logic s2_b_sign;
    logic s2_both_zero;
    logic s2_a_nan;
    logic s2_b_nan;
    logic s2_signaling;
    logic [9:0] s2_class;
    logic [4:0] s2_funct5;
    logic [2:0] s2_funct3;
    logic [2:0] s2_rounding;
    logic s2_is_double;
    logic s2_is_unsigned;
    logic [31:0] s2_integer;
    logic [63:0] s2_canonical_nan;
    logic [52:0] s2_mantissa;
    logic [5:0] s2_shift;
    logic s2_too_large;
    logic s2_infinite;
    always_ff @(posedge clk) begin
        s2_a <= a;
        s2_b <= b;
        s2_magnitude_less <= (is_double ? a[62:0] : {a[30:0], 32'b0}) < (is_double ? b[62:0] : {b[30:0], 32'b0});
        s2_magnitude_equal <= (is_double ? a[62:0] : {a[30:0], 32'b0}) == (is_double ? b[62:0] : {b[30:0], 32'b0});
        s2_a_sign <= is_double ? a[63] : a[31];
        s2_b_sign <= is_double ? b[63] : b[31];
        s2_both_zero <= is_double ? (a[62:0] | b[62:0]) == '0 : (a[30:0] | b[30:0]) == '0;
        s2_a_nan <= a_nan;
        s2_b_nan <= b_nan;
        s2_signaling <= (a_nan && !a_quiet_bit) || (b_nan && !b_quiet_bit);
        s2_class[0] <= a_exponent_ones && a_fraction_zero;
        s2_class[1] <= !a_exponent_ones && !a_exponent_zero;
        s2_class[2] <= a_exponent_zero && !a_fraction_zero;
        s2_class[3] <= a_exponent_zero && a_fraction_zero;
        s2_class[8] <= a_nan && !a_quiet_bit;
        s2_class[9] <= a_nan && a_quiet_bit;
        s2_class[7:4] <= '0;
        s2_funct5 <= funct5;
        s2_funct3 <= funct3;
        s2_rounding <= rounding;
        s2_is_double <= is_double;
        s2_is_unsigned <= is_unsigned;
        s2_integer <= funct5 == MOVE_TO_INTEGER ? operand_a[31:0] : operand_integer;
        s2_canonical_nan <= canonical_nan;
        s2_mantissa <= {!a_exponent_zero, is_double ? a[51:0] : {a[22:0], 29'b0}};
        s2_shift <= distance > 13'sd33 ? 6'd33 : distance[5:0];
        s2_too_large <= distance < 0 || a_exponent_ones;
        s2_infinite <= a_exponent_ones;
    end

    // Stage 2: finish everything except conversions, whose mantissa is shifted so
    // that bit 85 weighs 2^31.
    logic less;
    logic equal;
    logic pick_a;
    logic sign;
    logic [85:0] shifted;
    logic [63:0] s3_result;
    logic s3_invalid;
    logic s3_convert;
    logic s3_negative;
    logic s3_is_unsigned;
    logic s3_too_large;
    logic [31:0] s3_bits;       // the magnitude, inverted for a negative value
    logic s3_half;              // the discarded bit that weighs one half
    logic s3_sticky;            // any discarded bit below it
    logic [2:0] s3_rounding;
    logic s3_odd;               // magnitude bit 0
    logic s3_top;               // magnitude bit 31
    logic s3_rest_nonzero;      // any magnitude bit below 31
    logic s3_rest_ones;
    logic negative;
    logic sticky;
    logic [63:0] other_result;
    logic other_invalid;
    always_comb begin
        less = s2_a_sign != s2_b_sign ? s2_a_sign && !s2_both_zero :
            s2_a_sign ? !s2_magnitude_less && !s2_magnitude_equal : s2_magnitude_less;
        equal = s2_both_zero || (s2_a_sign == s2_b_sign && s2_magnitude_equal);
        // fmin and fmax order -0 below +0.
        pick_a = s2_b_nan || (!s2_a_nan &&
            ((s2_a_sign != s2_b_sign ? s2_a_sign : less || equal) ^ s2_funct3[0]));
        sign = s2_funct3[1] ? s2_a_sign ^ s2_b_sign : s2_funct3[0] ? !s2_b_sign : s2_b_sign;
        shifted = {s2_mantissa, 33'b0} >> s2_shift;
        negative = s2_a_sign && !s2_a_nan;
        // Mantissa bit i reaches bit 33 + i - s2_shift, and those below 53 are sticky.
        sticky = 1'b0;
        for (int i = 0; i < 53; i++) begin
            sticky |= s2_mantissa[i] && 7'(i) < 7'd20 + 7'(s2_shift);
        end
        other_result = '0;
        other_invalid = 1'b0;
        case (s2_funct5)
            SIGN_INJECT: begin
                other_result = s2_is_double ? {sign, s2_a[62:0]} : {32'hffffffff, sign, s2_a[30:0]};
            end

            MIN_MAX: begin
                other_result = (s2_a_nan && s2_b_nan) ? s2_canonical_nan : pick_a ? s2_a : s2_b;
                other_invalid = s2_signaling;
            end

            COMPARE: begin
                other_result[0] = !s2_a_nan && !s2_b_nan &&
                    (s2_funct3[1] ? equal : less || (!s2_funct3[0] && equal));
                other_invalid = s2_funct3[1] ? s2_signaling : s2_a_nan || s2_b_nan;
            end

            MOVE_TO_INTEGER: begin
                // fmv.x.w copies the low half without a boxing check.
                other_result[31:0] = !s2_funct3[0] ? s2_integer :
                    {22'b0, s2_class[9:8], !s2_a_sign && s2_class[0], !s2_a_sign && s2_class[1],
                    !s2_a_sign && s2_class[2], !s2_a_sign && s2_class[3], s2_a_sign && s2_class[3],
                    s2_a_sign && s2_class[2], s2_a_sign && s2_class[1], s2_a_sign && s2_class[0]};
            end

            TO_INTEGER: begin // the value that an out-of-range conversion returns
                other_result[31:0] = s2_is_unsigned ? {32{!negative}} : {negative, {31{!negative}}};
            end

            default: begin // fmv.w.x
                other_result = {32'hffffffff, s2_integer};
            end
        endcase
    end
    always_ff @(posedge clk) begin
        s3_result <= other_result;
        s3_invalid <= other_invalid;
        s3_convert <= s2_funct5 == TO_INTEGER;
        s3_negative <= negative;
        s3_is_unsigned <= s2_is_unsigned;
        s3_too_large <= s2_too_large;
        // -(m + 1) equals ~m, so one increment serves both signs.
        s3_bits <= shifted[85:54] ^ {32{negative}};
        s3_half <= shifted[53];
        s3_sticky <= sticky;
        s3_rounding <= s2_rounding;
        s3_odd <= shifted[54];
        s3_top <= shifted[85];
        s3_rest_nonzero <= |shifted[84:54];
        s3_rest_ones <= &shifted[84:54];
    end

    // Stage 3: round and saturate conversions.
    logic [31:0] integer_value;
    logic out_of_range;
    logic round_up;
    always_comb begin
        case (s3_rounding)
            3'd0: begin
                round_up = s3_half && (s3_sticky || s3_odd);
            end

            3'd2: begin
                round_up = s3_negative && (s3_half || s3_sticky);
            end

            3'd3: begin
                round_up = !s3_negative && (s3_half || s3_sticky);
            end

            3'd4: begin
                round_up = s3_half;
            end

            default: begin
                round_up = 1'b0;
            end
        endcase
        integer_value = s3_bits + 32'(s3_negative ^ round_up);
        if (s3_is_unsigned) begin
            out_of_range = s3_too_large || (s3_top && s3_rest_ones && round_up) ||
                (s3_negative && (s3_top || s3_rest_nonzero || round_up));
        end
        else if (s3_negative) begin
            out_of_range = s3_too_large || (s3_top && (s3_rest_nonzero || round_up));
        end
        else begin
            out_of_range = s3_too_large || s3_top || (s3_rest_ones && round_up);
        end
        result = s3_result;
        flags = {s3_invalid, 4'b0};
        converted = out_of_range ? s3_result[31:0] : integer_value;
        if (s3_convert) begin
            flags = {out_of_range, 3'b0, !out_of_range && (s3_half || s3_sticky)};
        end
    end
endmodule
