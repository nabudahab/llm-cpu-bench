// Fused multiply-add pipeline for the S and D formats: fadd, fsub, fmul, the fused
// operations and conversions to floating point. Operands enter in F1, one cycle after
// their control inputs, and result is combinational from F6 registers, five edges later; flags
// follow one edge after result. The pipeline never stalls and carries no valid bit;
// the core tracks occupancy.
//
// The exact sum is formed in a frame of bits 160:-3: the product occupies bits 105:0
// and the addend is shifted right from bits 160:108. The bits below the product hold
// the rounding information of a product with a subnormal factor. Exponents use the D
// bias, and bit 160 of the frame has the weight 2^(frame_exponent - 1023). When the
// addend is the larger operand by 56 binades the frame follows the addend and the
// product contributes only to rounding.
module fma (
    input logic clk,
    // Control, one cycle ahead of the operands.
    input logic [4:0] next_funct5,   // instruction[31:27] when !next_is_fused
    input logic next_is_fused,
    input logic [1:0] next_fused_op, // fmadd, fmsub, fnmsub, fnmadd
    input logic next_is_double,      // destination format
    input logic next_is_unsigned,    // fcvt from wu
    input logic [2:0] rounding,      // resolved mode, with the operands
    input logic [63:0] operand_a,
    input logic [63:0] operand_b,
    input logic [63:0] operand_c,
    input logic [31:0] operand_integer,
    output logic [63:0] result,
    output logic [4:0] flags      // NV, DZ, OF, UF, NX
);
    typedef struct packed {
        logic sign;
        logic [10:0] exponent;    // 1 for D zeros and subnormals, 897 for S
        logic [52:0] mantissa;
        logic is_zero;
        logic is_inf;
        logic is_nan;
        logic is_signaling;
    } number_t;

    function automatic number_t unpack(input logic [63:0] value, input logic double_format);
        number_t n;
        logic boxed;
        logic exponent_zero;
        logic exponent_ones;
        logic fraction_zero;
        boxed = double_format || &value[63:32];
        exponent_zero = double_format ? value[62:52] == '0 : value[30:23] == '0;
        exponent_ones = double_format ? &value[62:52] : &value[30:23];
        fraction_zero = double_format ? value[51:0] == '0 : value[22:0] == '0;
        n.sign = double_format ? value[63] : value[31];
        n.exponent = double_format ? {value[62:53], value[52] || exponent_zero} :
            {value[30], {3{!value[30]}}, value[29:24], value[23] || exponent_zero};
        n.mantissa = double_format ? {!exponent_zero, value[51:0]} : {!exponent_zero, value[22:0], 29'b0};
        n.is_zero = exponent_zero && fraction_zero && boxed;
        n.is_inf = exponent_ones && fraction_zero && boxed;
        n.is_nan = (exponent_ones && !fraction_zero) || !boxed;
        n.is_signaling = exponent_ones && !fraction_zero && boxed && !(double_format ? value[51] : value[22]);
        return n;
    endfunction

    // F1: unpack, compute exponents and form partial products.
    number_t a;
    number_t b;
    number_t c;
    logic is_fused;
    logic is_unsigned;
    logic is_double;
    logic is_add;
    logic is_convert_integer;
    logic by_one;               // the product is a, not a * b
    (* keep = "true" *) logic by_one_b;             // copy of by_one for the multiplier's operands
    logic no_addend;
    logic source_double;
    (* keep = "true" *) logic source_double_a;      // copy of source_double for the multiplier's operands
    (* keep = "true" *) logic is_double_b;
    logic negate_product;
    logic negate_addend;
    logic integer_negative;
    logic product_sign;
    logic addend_sign;
    logic product_zero;
    logic signed [13:0] product_exponent;
    // Right shift that moves the addend's top bit from bit 160 to its place: the sum of
    // the exponents of a and b minus that of c minus 967, reduced to two terms.
    localparam logic [13:0] SHIFT_OFFSET = -14'sd966;
    logic [13:0] shift_save_1;
    logic [13:0] shift_carry_1;
    logic [13:0] shift_save_2;
    logic [13:0] shift_carry_2;
    logic [13:0] exponent_a;
    logic [13:0] exponent_b;
    logic [13:0] exponent_c;

    always_ff @(posedge clk) begin
        logic adds;
        logic converts_float;
        logic converts_integer;
        adds = !next_is_fused && next_funct5[4:1] == 4'b0000;
        converts_float = !next_is_fused && next_funct5 == 5'h08;
        converts_integer = !next_is_fused && next_funct5 == 5'h1a;
        is_fused <= next_is_fused;
        is_double <= next_is_double;
        is_double_b <= next_is_double;
        is_unsigned <= next_is_unsigned;
        is_add <= adds;
        is_convert_integer <= converts_integer;
        by_one <= adds || converts_float || converts_integer;
        by_one_b <= adds || converts_float || converts_integer;
        no_addend <= !next_is_fused && !adds;
        source_double <= next_is_double ^ converts_float;
        source_double_a <= next_is_double ^ converts_float;
        negate_product <= next_is_fused && next_fused_op[1];
        negate_addend <= next_is_fused ? next_fused_op[0] : next_funct5[0];
    end

    always_comb begin
        a = unpack(operand_a, source_double);
        b = unpack(operand_b, is_double);
        c = unpack(is_add ? operand_b : operand_c, is_double);
        integer_negative = !is_unsigned && operand_integer[31];

        if (by_one) begin
            b = '0;
            b.exponent = 11'd1023;
            b.mantissa = {1'b1, 52'b0};
        end
        if (is_convert_integer) begin // a product of 1 completes the negation of the addend
            a = '0;
            a.exponent = 11'd1023;
            a.mantissa = {integer_negative, 52'b0};
            a.is_zero = !integer_negative;
        end
        product_sign = a.sign ^ b.sign ^ negate_product;
        addend_sign = c.sign ^ negate_addend;
        if (is_convert_integer) begin // the addend's lowest mantissa bit weighs 1
            c = '0;
            c.exponent = 11'd1075;
            c.mantissa = {21'b0, operand_integer ^ {32{integer_negative}}};
            addend_sign = integer_negative;
            product_sign = integer_negative;
        end
        else if (no_addend) begin // add a zero of the product's sign
            c = '0;
            c.exponent = is_double ? 11'd1 : 11'd897;
            c.is_zero = 1'b1;
            addend_sign = product_sign;
        end
        product_zero = a.is_zero || b.is_zero;
        exponent_a = 14'(a.exponent);
        exponent_b = 14'(b.exponent);
        exponent_c = ~14'(c.exponent);
        product_exponent = exponent_a + exponent_b - 14'sd1023;
        shift_save_1 = exponent_a ^ exponent_b ^ SHIFT_OFFSET;
        shift_carry_1 = {(exponent_a & exponent_b) | (SHIFT_OFFSET & (exponent_a | exponent_b))} << 1;
        shift_save_2 = shift_save_1 ^ shift_carry_1 ^ exponent_c;
        shift_carry_2 = {(shift_save_1 & shift_carry_1) | (exponent_c & (shift_save_1 | shift_carry_1))} << 1;
    end

    typedef struct packed {
        logic is_double;
        logic [2:0] rounding;
        logic product_sign;
        logic addend_sign;
        logic subtract;
        logic is_nan;
        logic is_invalid;
        logic is_inf;
        logic inf_sign;
    } control_t;

    control_t f1_control;
    control_t f2_control;
    control_t f3_control;
    control_t f4_control;
    control_t f5_control;
    control_t f6_control;
    logic product_inf;
    logic product_invalid;
    logic sum_invalid;
    always_comb begin
        product_inf = a.is_inf || b.is_inf;
        product_invalid = (a.is_inf && b.is_zero) || (a.is_zero && b.is_inf);
        sum_invalid = product_inf && c.is_inf && product_sign != addend_sign && !a.is_nan && !b.is_nan;
        f1_control.is_double = is_double;
        f1_control.rounding = rounding;
        f1_control.product_sign = product_sign;
        f1_control.addend_sign = addend_sign;
        f1_control.subtract = product_sign != addend_sign;
        f1_control.is_invalid = product_invalid || sum_invalid ||
            a.is_signaling || b.is_signaling || c.is_signaling;
        f1_control.is_nan = a.is_nan || b.is_nan || c.is_nan || product_invalid || sum_invalid;
        f1_control.is_inf = product_inf || c.is_inf;
        f1_control.inf_sign = product_inf ? product_sign : addend_sign;
    end

    // Partial products of 24-bit and 17-bit digits, each one DSP48E1 multiplier.
    logic [2:0][23:0] digit_a;
    logic [3:0][16:0] digit_b;
    (* use_dsp = "yes" *) logic [40:0] partial [3][4];
    logic signed [13:0] f2_shift;
    logic f2_product_zero;
    logic signed [13:0] f2_product_exponent;
    logic [10:0] f2_addend_exponent;
    logic [52:0] f2_addend;
    always_comb begin
        number_t factor_a;
        number_t factor_b;
        factor_a = unpack(operand_a, source_double_a);
        factor_b = unpack(operand_b, is_double_b);
        digit_a = {19'b0, factor_a.mantissa};
        digit_b = {15'b0, factor_b.mantissa};
        if (is_convert_integer) begin
            digit_a = {19'b0, integer_negative, 52'b0};
        end
        if (by_one_b) begin
            digit_b = {15'b0, 1'b1, 52'b0};
        end
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < 3; i++) begin
            for (int j = 0; j < 4; j++) begin
                partial[i][j] <= digit_a[i] * digit_b[j];
            end
        end
        f2_control <= f1_control;
        f2_shift <= shift_save_2 + shift_carry_2;
        f2_product_zero <= product_zero;
        f2_product_exponent <= product_exponent;
        f2_addend_exponent <= c.exponent;
        f2_addend <= c.mantissa;
    end

    // F2: align the addend and add the partial products into two terms. Digits at
    // 24i + 17j that do not overlap share a row.
    logic addend_frame;     // the frame follows the addend, which stays in place
    logic addend_below;     // the whole addend lies below the frame
    logic [216:0] shifted;
    logic [216:0] aligned;
    logic [5:0][106:0] row;
    logic [106:0] f3_product_a;
    logic [106:0] f3_product_b;
    logic [160:-3] f3_addend;
    logic [52:0] f3_shifted_out;
    logic signed [13:0] f3_frame_exponent;
    always_comb begin
        addend_frame = f2_product_zero || f2_shift <= 0;
        addend_below = f2_shift > 14'sd164;
        shifted = {f2_addend, 164'b0} >> f2_shift[7:0];
        aligned = addend_frame ? {f2_addend, 164'b0} : addend_below ? {164'b0, f2_addend} : shifted;
        row[0] = {25'(partial[2][2]), partial[1][1], partial[0][0]};
        row[1] = {8'(partial[2][3]), partial[1][2], partial[0][1], 17'b0};
        row[2] = 107'({partial[2][1], partial[1][0]}) << 24;
        row[3] = 107'({partial[1][3], partial[0][2]}) << 34;
        row[4] = 107'(partial[2][0]) << 48;
        row[5] = 107'(partial[0][3]) << 51;
    end
    always_ff @(posedge clk) begin
        f3_control <= f2_control;
        f3_product_a <= row[0] + row[1] + row[2];
        f3_product_b <= row[3] + row[4] + row[5];
        f3_addend <= aligned[216:53] ^ {164{f2_control.subtract}};
        f3_shifted_out <= aligned[52:0];
        f3_frame_exponent <= addend_frame ? 14'(f2_addend_exponent) : f2_product_exponent + 14'sd56;
    end

    // F3: add in three segments, each with carry-in 0 and 1. In parallel, anticipate the
    // sum's leading zeros from the two terms: the first set bit of leading marks
    // the leading one of the magnitude or the position above it. A bit set at room,
    // the left shift that brings the smallest normal exponent to bit 160, limits the
    // count.
    logic [160:-3] aligned_a;
    logic [160:-3] aligned_b;
    logic [161:-4] save;
    logic [161:-4] carry;
    logic [161:-4] differ;
    logic [161:-4] both;
    logic [161:-4] neither;
    logic [160:-3] leading;
    logic [57:0] low [2];
    logic [54:0] middle [2];
    logic [52:0] high [2];
    logic signed [13:0] room;
    logic [163:0] marker;       // index 0 is bit 160
    logic [40:0] digit_nonzero;
    logic [40:0][1:0] digit_zeros;
    logic [57:0] f4_low [2];
    logic [54:0] f4_middle [2];
    logic [52:0] f4_high [2];
    logic f4_high_ones;         // a carry into the high segment leaves the frame
    logic [40:0] f4_digit_nonzero;
    logic [40:0][1:0] f4_digit_zeros;
    logic f4_sticky;
    logic [7:0] f4_room;
    logic [12:0] f4_exponent;      // exponent field if no shift follows
    logic [12:0] f4_exponent_less; // one less
    always_comb begin
        aligned_a = {54'b0, f3_product_a, 3'b0};
        aligned_b = {54'b0, f3_product_b, 3'b0};
        // Bit 161 extends the sign of the inverted addend. Bit -4 only serves the
        // anticipation: a differing pair there accounts for the final increment.
        save = {f3_control.subtract, f3_addend ^ aligned_a ^ aligned_b, 1'b1};
        carry = {(aligned_a & aligned_b) | (f3_addend & (aligned_a ^ aligned_b)), 2'b00};
        for (int i = 0; i < 2; i++) begin
            low[i] = 58'(save[53:-3]) + 58'(carry[53:-3]) + 58'(i);
            middle[i] = 55'(save[107:54]) + 55'(carry[107:54]) + 55'(i);
            // carry is zero above bit 108 except for the addend's own bits.
            high[i] = save[160:108] + carry[160:108] + 53'(i);
        end

        differ = save ^ carry;
        both = save & carry;
        neither = ~save & ~carry;
        for (int i = -3; i <= 160; i++) begin
            leading[i] = differ[i+1] ? (both[i] && !neither[i-1]) || (neither[i] && !both[i-1]) :
                (neither[i] && !neither[i-1]) || (both[i] && !both[i-1]);
        end
        if (!differ[161] && !neither[160]) begin
            leading[160] = 1'b1;
        end

        room = f3_frame_exponent - (f3_control.is_double ? 14'sd1 : 14'sd897);
        for (int i = 0; i < 164; i++) begin
            marker[i] = room[13] ? i == 0 : room == 14'(i);
        end
        for (int digit = 0; digit < 41; digit++) begin
            logic [3:0] group;
            for (int i = 0; i < 4; i++) begin
                group[i] = leading[160 - 4 * digit - i] || marker[4 * digit + i];
            end
            digit_nonzero[digit] = |group;
            digit_zeros[digit] = group[0] ? 2'd0 : group[1] ? 2'd1 : group[2] ? 2'd2 : 2'd3;
        end
    end
    always_ff @(posedge clk) begin
        f4_control <= f3_control;
        f4_low <= low;
        f4_middle <= middle;
        f4_high <= high;
        f4_high_ones <= &(save[160:108] | carry[160:108]);
        f4_digit_nonzero <= digit_nonzero;
        f4_digit_zeros <= digit_zeros;
        f4_sticky <= |f3_shifted_out;
        f4_room <= room[13] ? 8'd0 : |room[12:8] ? 8'd255 : room[7:0];
        f4_exponent <= 13'(f3_frame_exponent - (f3_control.is_double ? 14'sd0 : 14'sd896));
        f4_exponent_less <= 13'(f3_frame_exponent - (f3_control.is_double ? 14'sd1 : 14'sd897));
    end

    // F4: select the sum, which is product + addend, or for a subtraction
    // product - addend when it is not negative and addend - product otherwise. For a
    // subtraction the inverted addend has ones above the product, so a carry out of
    // bit 160 means product >= addend.
    logic [1:0] low_carry;      // carry out of each segment for total carry-in 0 and 1
    logic [1:0] middle_carry;
    logic use_increment;
    logic invert;
    logic middle_select;
    logic high_select;
    logic [160:-3] sum;
    logic [5:0] zero_digits;
    logic [160:-3] f5_sum;
    logic [7:0] f5_shift;
    logic f5_sticky;
    logic f5_sign;
    logic [7:0] f5_room;
    logic [12:0] f5_exponent;
    logic [12:0] f5_exponent_less;
    leading_zeros #(.WIDTH(41)) count_digits (.value({<<{f4_digit_nonzero}}), .count(zero_digits));
    always_comb begin
        low_carry = {f4_low[1][57], f4_low[0][57]};
        for (int i = 0; i < 2; i++) begin
            middle_carry[i] = f4_middle[low_carry[i]][54];
        end
        // Shifted-out addend bits already borrow the final increment.
        use_increment = f4_control.subtract && !f4_sticky && middle_carry[1] && f4_high_ones;
        invert = f4_control.subtract && !f4_sticky && !(middle_carry[1] && f4_high_ones);
        middle_select = use_increment ? low_carry[1] : low_carry[0];
        high_select = use_increment ? middle_carry[1] : middle_carry[0];
        sum = {f4_high[high_select], f4_middle[middle_select][53:0], f4_low[use_increment][56:0]} ^ {164{invert}};
    end
    always_ff @(posedge clk) begin
        f5_control <= f4_control;
        f5_sum <= sum;
        f5_shift <= {zero_digits, f4_digit_zeros[zero_digits]};
        f5_sticky <= f4_sticky;
        f5_sign <= invert ? f4_control.addend_sign : f4_control.product_sign;
        f5_room <= f4_room;
        f5_exponent <= f4_exponent;
        f5_exponent_less <= f4_exponent_less;
    end

    // F5: normalize. One more shift corrects the anticipated count unless the exponent
    // is already the smallest. The bits that no shift can bring to bit 105 (D) or 134 (S)
    // only matter as a sticky bit, which comes from the unshifted sum.
    typedef struct packed {
        logic exponent;         // every exponent bit above the lowest
        logic exponent_last;
        logic quiet;            // the top fraction bit
        logic fraction;         // the other fraction bits
        logic sign;
    } constant_t;
    typedef enum logic [1:0] {ROUND_DOWN, ROUND_EVEN, ROUND_AWAY, ROUND_HALF_AWAY} direction_t;
    logic [160:-3] coarse;
    logic correct;
    logic [163:0] stays;        // stays[n]: n >= f5_shift
    logic below_double;
    logic below_single;
    logic to_infinity;
    logic zero_sign;
    logic [160:105] f6_value;
    logic f6_below;             // a bit under the guard's successor is set
    logic f6_sign;
    logic f6_nonzero;
    logic [12:0] f6_exponent;
    direction_t f6_direction;
    logic f6_special;
    constant_t f6_special_value;
    constant_t f6_zero_value;
    constant_t f6_overflow_value;
    always_comb begin
        coarse = f5_sum << f5_shift;
        correct = !coarse[160] && f5_shift != f5_room;
        for (int i = 0; i < 164; i++) begin
            stays[i] = 8'(i) >= f5_shift;
        end
        below_double = f5_sticky;
        below_single = f5_sticky;
        for (int i = -3; i <= 105; i++) begin
            below_double |= f5_sum[i] && stays[105-i];
        end
        for (int i = -3; i <= 134; i++) begin
            below_single |= f5_sum[i] && stays[134-i];
        end
        to_infinity = f5_control.rounding == 3'd0 || f5_control.rounding == 3'd4 ||
            (f5_control.rounding == 3'd2 && f5_sign) || (f5_control.rounding == 3'd3 && !f5_sign);
        zero_sign = f5_control.subtract ? f5_control.rounding == 3'd2 : f5_control.product_sign;
    end
    always_ff @(posedge clk) begin
        f6_control <= f5_control;
        f6_value <= correct ? coarse[159:104] : coarse[160:105];
        f6_exponent <= (correct ? f5_exponent_less : f5_exponent) - 13'(f5_shift);
        f6_below <= f5_control.is_double ? below_double : below_single;
        f6_nonzero <= f5_sum != '0 || f5_sticky;
        f6_sign <= f5_sign;
        case (f5_control.rounding)
            3'd0: begin
                f6_direction <= ROUND_EVEN;
            end

            3'd2: begin
                f6_direction <= f5_sign ? ROUND_AWAY : ROUND_DOWN;
            end

            3'd3: begin
                f6_direction <= f5_sign ? ROUND_DOWN : ROUND_AWAY;
            end

            3'd4: begin
                f6_direction <= ROUND_HALF_AWAY;
            end

            default: begin
                f6_direction <= ROUND_DOWN;
            end
        endcase
        f6_special <= f5_control.is_nan || f5_control.is_inf;
        f6_special_value <= '{exponent: 1'b1, exponent_last: 1'b1, quiet: f5_control.is_nan, fraction: 1'b0,
            sign: !f5_control.is_nan && f5_control.inf_sign};
        f6_zero_value <= '{exponent: 1'b0, exponent_last: 1'b0, quiet: 1'b0, fraction: 1'b0, sign: zero_sign};
        // An overflow gives infinity or the largest finite number.
        f6_overflow_value <= '{exponent: 1'b1, exponent_last: to_infinity, quiet: !to_infinity,
            fraction: !to_infinity, sign: f5_sign};
    end

    // F6: round and pack. The S fields use the D layout, with ones under the fraction that
    // pass an increment on. An increment that carries out of the largest exponent gives
    // the infinity that these rounding modes require.
    logic guard;
    logic rest;
    logic last;
    logic round_up;
    logic exponent_high;
    logic replace;
    constant_t replacement;
    logic [62:0] kept;          // {exponent field, fraction}
    (* keep = "true" *) logic [62:0] kept_plus; // selected late, so not merged with the increment
    logic [62:0] rounded;
    logic sign;

    function automatic logic rounds_up(input direction_t direction, input logic odd, input logic half, input logic lower);
        case (direction)
            ROUND_EVEN: begin
                return half && (lower || odd);
            end

            ROUND_AWAY: begin
                return half || lower;
            end

            ROUND_HALF_AWAY: begin
                return half;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    always_comb begin
        guard = f6_control.is_double ? f6_value[107] : f6_value[136];
        last = f6_control.is_double ? f6_value[108] : f6_value[137];
        rest = f6_below || (f6_control.is_double ? f6_value[106] : f6_value[135]);
        round_up = rounds_up(f6_direction, last, guard, rest);

        kept = {f6_exponent[10:0] & {11{f6_value[160]}}, f6_value[159:137],
            f6_control.is_double ? f6_value[136:108] : {29{1'b1}}};
        kept_plus = kept + 63'd1;
        exponent_high = f6_value[160] && (f6_control.is_double ?
            |f6_exponent[12:11] || &f6_exponent[10:0] : |f6_exponent[12:8] || &f6_exponent[7:0]);
        replace = f6_special || !f6_nonzero || exponent_high;
        replacement = f6_special ? f6_special_value : !f6_nonzero ? f6_zero_value : f6_overflow_value;
        rounded = replace ? {{10{replacement.exponent}}, replacement.exponent_last, replacement.quiet,
            {51{replacement.fraction}}} : round_up ? kept_plus : kept;
        sign = replace ? replacement.sign : f6_sign;
        result = f6_control.is_double ? {sign, rounded} : {32'hffffffff, sign, rounded[59:29]};
    end

    // F7: exception flags. Tininess is detected after rounding: a value one binade
    // below the normal range is not tiny if rounding it with an unbounded exponent
    // carries out.
    logic rounds_to_normal;
    logic f7_invalid;
    logic f7_finite;
    logic f7_exponent_high;
    logic f7_exponent_ones;
    logic f7_tiny;
    logic f7_inexact;
    logic overflow;
    assign rounds_to_normal = (f6_control.is_double ? &f6_value[159:107] : &f6_value[159:136]) &&
        rounds_up(f6_direction, 1'b1, f6_control.is_double ? f6_value[106] : f6_value[135], f6_below);
    always_ff @(posedge clk) begin
        f7_invalid <= f6_control.is_nan && f6_control.is_invalid;
        f7_finite <= !f6_special && f6_nonzero;
        f7_exponent_high <= exponent_high;
        f7_exponent_ones <= f6_control.is_double ? &rounded[62:52] : &rounded[59:52];
        f7_tiny <= !f6_value[160] && !rounds_to_normal;
        f7_inexact <= guard || rest;
    end
    assign overflow = f7_finite && (f7_exponent_high || f7_exponent_ones);
    assign flags = {f7_invalid, 1'b0, overflow, f7_finite && !overflow && f7_tiny && f7_inexact,
        overflow || (f7_finite && f7_inexact)};
endmodule
