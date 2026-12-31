`include "tandem_pkg.vh"

// Iterative divider and square root for both formats. One operation at a time.
//
// start presents unpacked operands while ready is high. done holds the unrounded result until taken; fpu_fma rounds it.
// Each iteration produces 14 result bits: a digit is the leading remainder
// bits times an approximate reciprocal, and the exact remainder is then
//   W' = 2^14 W - digit * M,  M = divisor, or 2 S + digit for a square root S.
// Digits are signed and may be off by a little more than one, which the next
// digit absorbs. Two iterations serve single and four serve double precision.
// A last comparison with M gives the exact floor and sticky bit.
// Fixed-point values have 56 fraction bits.
module fpu_divider import tandem_pkg::*; (
    input logic clk,
    input logic n_rst,
    input logic start,
    output logic ready,
    input logic square_root,
    input logic double_format,
    input logic [2:0] rounding,
    input logic [4:0] rd,
    input logic a_sign,
    input logic [12:0] a_exponent,
    input logic [52:0] a_mantissa,
    input logic a_nan, a_signaling, a_infinity, a_zero,
    input logic b_sign,
    input logic [12:0] b_exponent,
    input logic [52:0] b_mantissa,
    input logic b_nan, b_signaling, b_infinity, b_zero,

    output logic done,
    input logic taken,
    output logic [4:0] done_rd,
    output logic done_double,
    output logic [2:0] done_rounding,
    output logic done_sign,
    output logic signed [12:0] done_exponent,
    output logic [55:0] done_mantissa,
    output logic done_special,
    output logic [63:0] done_result,
    output logic [4:0] done_flags
);
    typedef enum logic [3:0] {
        IDLE,
        NORMALIZE, // shift subnormal operands left one bit per cycle; read the reciprocal table
        LOOKUP,    // table output register
        INTERPOLATE, // product for the linear correction
        ESTIMATE,  // reciprocal
        DIGIT,     // leading W * reciprocal
        MULTIPLIER, // square root only: form M
        MULTIPLY,  // digit * M, three partial products
        SUBTRACT,  // next remainder and result
        COMPARE,   // remainder against 0 and M
        CORRECT,   // floor and sticky bit
        DONE
    } state_t;
    state_t state;

    logic root;
    logic is_double;
    logic signed [12:0] x_exponent;
    logic signed [12:0] d_exponent;
    logic [52:0] x_mantissa;
    logic [52:0] d_mantissa;
    logic [1:0] iteration;
    assign ready = state == IDLE;

    // ---- Special operands ----
    logic special;
    logic [63:0] special_result;
    logic [4:0] special_flags;
    always_comb begin
        logic sign;
        logic invalid;
        logic divide_by_zero;
        logic is_nan;
        logic is_infinity;
        logic is_zero;
        invalid = 1'b0;
        divide_by_zero = 1'b0;
        if (square_root) begin
            sign = a_sign;
            is_nan = a_nan || (a_sign && !a_zero);
            invalid = a_signaling || (a_sign && !a_zero && !a_nan);
            is_infinity = a_infinity && !a_sign;
            is_zero = a_zero;
        end
        else begin
            sign = a_sign ^ b_sign;
            is_nan = a_nan || b_nan || (a_infinity && b_infinity) || (a_zero && b_zero);
            invalid = a_signaling || b_signaling || (!a_nan && !b_nan &&
                ((a_infinity && b_infinity) || (a_zero && b_zero)));
            is_infinity = a_infinity || b_zero;
            divide_by_zero = !is_nan && b_zero && !a_infinity;
            is_zero = a_zero || b_infinity;
        end
        special = is_nan || is_infinity || is_zero;
        special_flags = {invalid, divide_by_zero, 3'b000};
        if (is_nan) begin
            special_result = double_format ? 64'h7ff8000000000000 : 64'hffffffff7fc00000;
        end
        else if (is_infinity) begin
            special_result = double_format ? {sign, 11'h7ff, 52'b0} : {32'hffffffff, sign, 8'hff, 23'b0};
        end
        else begin
            special_result = double_format ? {sign, 63'b0} : {32'hffffffff, sign, 31'b0};
        end
    end

    // ---- Reciprocal: piecewise-linear 1/d (entries 0-255, d in [1,2)) and
    // 1/sqrt(x) (256-383 for x in [1,2), 384-511 for x in [2,4)) ----
    // An entry holds the value at the segment's start and the drop across the
    // segment, both in units of 2^-20.
    function automatic logic [63:0] integer_root(input logic [63:0] value);
        logic [63:0] root_value;
        root_value = '0;
        for (int b = 31; b >= 0; b--) begin
            logic [63:0] trial;
            trial = root_value | (64'd1 << b);
            if (trial * trial <= value) begin
                root_value = trial;
            end
        end
        return root_value;
    endfunction

    // 1/sqrt(n / 2^7) in units of 2^-20: sqrt(2^47 / n).
    function automatic logic [20:0] inverse_root(input int n);
        logic [63:0] value;
        value = integer_root((64'd1 << 47) / 64'(n));
        return value[20:0];
    endfunction

    (* rom_style = "block" *) logic [35:0] rom [512];
    initial begin
        for (int i = 0; i < 256; i++) begin
            logic [20:0] first;
            logic [20:0] last;
            first = 21'((1 << 28) / (256 + i));
            last = 21'((1 << 28) / (257 + i));
            rom[i] = {first, 15'(first - last)};
        end
        for (int i = 0; i < 128; i++) begin
            logic [20:0] first;
            logic [20:0] last;
            first = inverse_root(128 + i);
            last = inverse_root(129 + i);
            rom[256 + i] = {first, 15'(first - last)};
            first = inverse_root(256 + 2 * i);
            last = inverse_root(258 + 2 * i);
            rom[384 + i] = {first, 15'(first - last)};
        end
    end

    logic root_odd; // radicand is in [2,4)
    logic [8:0] rom_address;
    logic [35:0] table_read;
    logic [35:0] entry;
    logic [9:0] delta;
    assign root_odd = !x_exponent[0]; // odd unbiased exponent
    assign rom_address = root ? {1'b1, root_odd, x_mantissa[51:45]} : {1'b0, d_mantissa[51:44]};
    logic [24:0] drop;
    always_ff @(posedge clk) begin
        table_read <= rom[rom_address];
        entry <= table_read;
        drop <= entry[14:0] * delta;
        delta <= root ? x_mantissa[44:35] : d_mantissa[43:34];
    end
    logic [20:0] approximation;
    logic [16:0] reciprocal;
    assign approximation = entry[35:15] - 21'(drop[24:10]);

    // ---- Remainder and result ----
    logic signed [61:0] w;
    logic [57:0] quotient; // 56 fraction bits
    logic [58:0] m;
    logic signed [17:0] digit;
    logic signed [42:0] scaled;
    (* use_dsp = "yes" *) logic signed [42:0] low_product;
    (* use_dsp = "yes" *) logic signed [42:0] middle_product;
    (* use_dsp = "yes" *) logic signed [42:0] high_product;
    logic [57:0] placed_digit; // digit at its weight in the result
    logic [57:0] unit; // one unit of the last digit
    // After the first digit a square root divides by 2 S.
    assign digit = root && iteration != 2'd0 ? 18'(scaled >>> 23) : 18'(scaled >>> 22);
    always_comb begin
        logic signed [57:0] wide;
        wide = 58'(digit);
        case (iteration)
            2'd0: begin
                placed_digit = wide <<< 42;
            end

            2'd1: begin
                placed_digit = wide <<< 28;
            end

            2'd2: begin
                placed_digit = wide <<< 14;
            end

            default: begin
                placed_digit = wide;
            end
        endcase
        unit = is_double ? 58'd1 : 58'd1 << 28;
    end
    logic signed [61:0] next_w;
    assign next_w = (w <<< 14) - (62'(low_product) + (62'(middle_product) <<< 24) + (62'(high_product) <<< 48));

    logic remainder_negative;
    logic remainder_zero;
    logic signed [61:0] excess; // remainder minus M
    logic [57:0] floor_value;
    logic sticky;
    always_comb begin
        if (remainder_negative) begin
            floor_value = quotient - unit;
            sticky = 1'b1;
        end
        else if (excess[61]) begin
            floor_value = quotient;
            sticky = !remainder_zero;
        end
        else begin
            floor_value = quotient + unit;
            sticky = excess != '0;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
        end
        else begin
            case (state)
                IDLE: begin
                    if (start) begin
                        state <= special ? DONE : NORMALIZE;
                    end
                end

                NORMALIZE: begin
                    if (x_mantissa[52] && d_mantissa[52]) begin
                        state <= LOOKUP;
                    end
                end

                LOOKUP: begin
                    state <= INTERPOLATE;
                end

                INTERPOLATE: begin
                    state <= ESTIMATE;
                end

                ESTIMATE: begin
                    state <= DIGIT;
                end

                DIGIT: begin
                    state <= root ? MULTIPLIER : MULTIPLY;
                end

                MULTIPLIER: begin
                    state <= MULTIPLY;
                end

                MULTIPLY: begin
                    state <= SUBTRACT;
                end

                SUBTRACT: begin
                    state <= iteration == (is_double ? 2'd3 : 2'd1) ? COMPARE : DIGIT;
                end

                COMPARE: begin
                    state <= CORRECT;
                end

                CORRECT: begin
                    state <= DONE;
                end

                DONE: begin
                    if (taken) begin
                        state <= IDLE;
                    end
                end

                default: begin
                    state <= IDLE;
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                root <= square_root;
                is_double <= double_format;
                x_exponent <= $signed(a_exponent);
                x_mantissa <= a_mantissa;
                d_exponent <= $signed(b_exponent);
                d_mantissa <= square_root ? {1'b1, 52'b0} : b_mantissa;
                iteration <= 2'd0;
                quotient <= '0;
                done_rd <= rd;
                done_rounding <= rounding;
                done_sign <= !square_root && (a_sign ^ b_sign);
                done_special <= special;
                done_result <= special_result;
                done_flags <= special_flags;
            end

            NORMALIZE: begin
                if (!x_mantissa[52]) begin
                    x_mantissa <= x_mantissa << 1;
                    x_exponent <= x_exponent - 13'sd1;
                end
                if (!d_mantissa[52]) begin
                    d_mantissa <= d_mantissa << 1;
                    d_exponent <= d_exponent - 13'sd1;
                end
                // The radicand is x or 2x so that its exponent is even.
                w <= root && root_odd ? {4'b0, x_mantissa, 5'b0} : {5'b0, x_mantissa, 4'b0};
                m <= {2'b0, d_mantissa, 4'b0};
                done_exponent <= root ? (x_exponent + 13'sd1023 - 13'(root_odd)) >>> 1 :
                    x_exponent - d_exponent + 13'sd1023;
            end

            ESTIMATE: begin
                reciprocal <= approximation[20] ? '1 : approximation[19:3];
            end

            DIGIT: begin
                scaled <= $signed(w[61:37]) * $signed({1'b0, reciprocal});
            end

            MULTIPLIER: begin
                m <= {quotient, 1'b0} + {placed_digit[57], placed_digit};
            end

            MULTIPLY: begin
                low_product <= digit * $signed({1'b0, m[23:0]});
                middle_product <= digit * $signed({1'b0, m[47:24]});
                high_product <= digit * $signed({14'b0, m[58:48]});
            end

            SUBTRACT: begin
                w <= next_w;
                quotient <= quotient + placed_digit;
                iteration <= iteration + 2'd1;
            end

            COMPARE: begin
                remainder_negative <= w[61];
                remainder_zero <= w == '0;
                // (S + unit)^2 exceeds S^2 by 2 S + unit in the remainder's scale.
                excess <= w - (root ? 62'({quotient, 1'b0}) + 62'(unit) : 62'(m));
            end

            CORRECT: begin
                done_mantissa <= {floor_value[56:2], |floor_value[1:0] | sticky};
            end

            default: begin
                ;
            end
        endcase
    end
    assign done = state == DONE;
    assign done_double = is_double;
endmodule
