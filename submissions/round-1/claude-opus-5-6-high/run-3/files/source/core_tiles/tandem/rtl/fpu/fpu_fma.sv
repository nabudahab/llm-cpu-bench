`include "tandem_pkg.vh"

// Fused multiply-add pipe for single and double precision: add, subtract,
// multiply, the four fused operations, format conversion, integer-to-float
// conversion and the final rounding of the divider. Fully pipelined.
//
// valid presents an operation with unpacked a and b in stage 1, and its addend
// c as a register value of the format c_double selects.
// The result leaves registered five stages after valid rises.
//   1 multiply                          4 normalize
//   2 compress product, align c         5 round and pack
//   3 add, anticipate the leading one
//
// inject replaces the operation that would enter stage 2: the divider supplies
// a 56-bit significand (sticky in bit 0) as c with a zero product. Raise
// inject_valid only in a cycle where stage 1 holds no operation.
//
// Every operand is treated in double format. Subnormal significands stay
// unnormalized with the minimum exponent of their format; the frame below is
// wide enough that no significant bit is lost.
module fpu_fma import tandem_pkg::*; (
    input logic clk,
    input logic valid,
    input fp_op_t op,
    input logic double_format,
    input logic [2:0] rounding,
    input logic a_sign,
    input logic [12:0] a_exponent, // biased double exponent, at least 1
    input logic [52:0] a_mantissa,
    input logic a_nan, a_signaling, a_infinity, a_zero,
    input logic b_sign,
    input logic [12:0] b_exponent,
    input logic [52:0] b_mantissa,
    input logic b_nan, b_signaling, b_infinity, b_zero,
    input logic [63:0] c_value,
    input float_facts_t c_facts, // float_facts(c_value)
    input logic c_double,
    input logic integer_negative,
    input logic [31:0] integer_magnitude,

    input logic inject_valid,
    input logic inject_double,
    input logic [2:0] inject_rounding,
    input logic inject_sign,
    input logic signed [12:0] inject_exponent,
    input logic [55:0] inject_mantissa,
    input logic inject_special,         // result and flags below replace the rounded value
    input logic [63:0] inject_result,
    input logic [4:0] inject_flags,

    output logic [63:0] result,
    output logic [4:0] flags // NV DZ OF UF NX
);
    // Fixed-point frame of the sum: the product takes 106 bits above PRODUCT_LSB,
    // c starts at the top, 55 bits above the product's leading bit. Bit 0 is
    // sticky. The bits between keep the guard bits exact when a subnormal
    // factor leaves the product's upper half empty.
    localparam int PRODUCT_LSB = 4;
    localparam int FRAME = 161 + PRODUCT_LSB;

    localparam logic [63:0] NAN_DOUBLE = 64'h7ff8000000000000;
    localparam logic [63:0] NAN_SINGLE = 64'hffffffff7fc00000;

    // ---- Stage 1: exponent sum, partial products, special operands ----
    logic fused;
    logic product_used;  // the product is a*b
    logic sum_only;      // a + c with b = 1
    logic subtract_c;
    logic negate_product;
    assign fused = op inside {FP_MADD, FP_MSUB, FP_NMSUB, FP_NMADD};
    assign sum_only = op inside {FP_ADD, FP_SUB};
    assign product_used = fused || op == FP_MUL || sum_only;
    assign subtract_c = op inside {FP_SUB, FP_MSUB, FP_NMADD};
    assign negate_product = op inside {FP_NMSUB, FP_NMADD};

    // Partial products of 24-bit pieces of a and 17-bit pieces of b. The input
    // registers are the caller's stage registers, so each multiplier infers
    // its output register.
    logic [23:0] a_piece [3];
    logic [16:0] b_piece [4];
    (* use_dsp = "yes" *) logic [40:0] partial [3][4];
    assign a_piece[0] = a_mantissa[23:0];
    assign a_piece[1] = a_mantissa[47:24];
    assign a_piece[2] = {19'b0, a_mantissa[52:48]};
    assign b_piece[0] = b_mantissa[16:0];
    assign b_piece[1] = b_mantissa[33:17];
    assign b_piece[2] = b_mantissa[50:34];
    assign b_piece[3] = {15'b0, b_mantissa[52:51]};
    for (genvar i = 0; i < 3; i++) begin : a_parts
        for (genvar j = 0; j < 4; j++) begin : b_parts
            always_ff @(posedge clk) begin
                partial[i][j] <= a_piece[i] * b_piece[j];
            end
        end
    end

    typedef struct packed {
        logic double_format;
        logic [2:0] rounding;
        logic special;
        logic [63:0] special_result;
        logic [4:0] special_flags;
        logic zero_sign; // sign of an exact zero result
    } common_t;

    logic s1_sign_product;
    logic s1_sign_c;
    assign s1_sign_product = a_sign ^ (!sum_only && b_sign) ^ negate_product;
    assign s1_sign_c = c_sign ^ subtract_c;

    // c arrives late in the stage: its sign and significand in double format.
    logic c_sign;
    logic [52:0] c_mantissa;
    always_comb begin
        if (c_double) begin
            c_sign = c_value[63];
            c_mantissa = {!c_facts.double_small, c_value[51:0]};
        end
        else begin
            c_sign = c_value[31] && c_facts.boxed;
            c_mantissa = {!c_facts.single_small, c_value[22:0], 29'b0};
        end
    end

    // The smallest exponent of the result format in double bias.
    function automatic logic signed [13:0] minimum_exponent(input logic is_double);
        return is_double ? 14'sd1 : 14'sd897;
    endfunction

    // Exponent of the top frame bit for a product at the bottom of the frame.
    logic signed [13:0] s1_product_top;
    always_comb begin
        // A zero product sits below every addend, whatever its exponent says.
        if (product_used && !inject_valid && !a_zero && (sum_only || !b_zero)) begin
            // b = 1.0 has the biased exponent 1023.
            s1_product_top = $signed({1'b0, a_exponent}) - 14'sd967 +
                (sum_only ? 14'sd1023 : $signed({1'b0, b_exponent}));
        end
        else begin
            s1_product_top = minimum_exponent(inject_valid ? inject_double : double_format);
        end
    end

    // The exponent of whatever takes c's place in the sum. One select ahead of
    // the subtraction for the distance keeps the late c's path short.
    typedef enum logic [1:0] {C_DOUBLE, C_SINGLE, C_CONSTANT, C_INJECTED} c_source_t;
    c_source_t s1_c_source;
    logic signed [13:0] s1_c_constant;
    logic signed [13:0] s1_c_exponent;
    // 1054 = 1023 + 31: the top bit of an integer weighs 2^31.
    assign s1_c_constant = op == FP_CVT_FI ? 14'sd1054 : minimum_exponent(double_format);
    always_comb begin
        if (inject_valid) begin
            s1_c_source = C_INJECTED;
        end
        else if (op inside {FP_CVT_FI, FP_MUL}) begin
            s1_c_source = C_CONSTANT;
        end
        else if (c_double) begin
            s1_c_source = C_DOUBLE;
        end
        else begin
            s1_c_source = C_SINGLE;
        end
        case (s1_c_source)
            C_DOUBLE: begin
                s1_c_exponent = {3'b000, c_value[62:53], c_value[52] | c_facts.double_small};
            end

            C_SINGLE: begin
                // 896 + exponent field: 896 = 1023 - 127 has bits 9:7 set.
                s1_c_exponent = {3'b000, c_value[30], {3{!c_value[30]}}, c_value[29:24], c_value[23] | c_facts.single_small};
            end

            C_CONSTANT: begin
                s1_c_exponent = s1_c_constant;
            end

            default: begin
                s1_c_exponent = 14'(inject_exponent);
            end
        endcase
    end

    // Facts about special operands, combined in stage 2 because c arrives late.
    typedef struct packed {
        logic inject;            // an injected result supplies special and its value
        logic product_nan;
        logic product_invalid;
        logic product_infinity;
        logic use_c;
        float_class_t c;
        logic own_zero_sign;     // an exact zero keeps the sign of its single operand
    } operands_t;

    logic s2_valid_product;
    operands_t s2_operands;
    common_t s2_injected;
    logic s2_sign_product;
    logic s2_sign_c;
    logic signed [13:0] s2_product_top;
    logic signed [13:0] s2_c_exponent;
    (* max_fanout = 80 *) logic signed [13:0] s2_distance; // s2_product_top - s2_c_exponent
    logic [55:0] s2_c;
    always_ff @(posedge clk) begin
        s2_valid_product <= product_used && valid;
        s2_sign_product <= s1_sign_product;
        s2_sign_c <= s1_sign_c;
        s2_product_top <= s1_product_top;
        s2_c_exponent <= s1_c_exponent;
        s2_distance <= s1_product_top - s1_c_exponent;
        s2_c <= {c_mantissa, 3'b000};
        s2_injected <= '0;
        s2_injected.double_format <= double_format;
        s2_injected.rounding <= rounding;
        s2_operands.inject <= 1'b0;
        s2_operands.product_nan <= product_used && (a_nan || (!sum_only && b_nan));
        s2_operands.product_invalid <= product_used && (a_signaling || (!sum_only &&
            (b_signaling || (a_infinity && b_zero) || (a_zero && b_infinity))));
        s2_operands.product_infinity <= product_used && (a_infinity || (!sum_only && b_infinity));
        s2_operands.use_c <= op != FP_MUL && op != FP_CVT_FI;
        s2_operands.c <= float_class(c_value, c_facts, c_double);
        s2_operands.own_zero_sign <= op == FP_CVT_FI;
        if (op == FP_CVT_FI) begin
            s2_sign_c <= integer_negative;
            s2_sign_product <= integer_negative;
            s2_c <= {integer_magnitude, 24'b0};
        end
        else if (op == FP_MUL) begin
            s2_c <= '0;
            s2_sign_c <= s1_sign_product;
        end
        else if (op == FP_CVT_FF) begin
            s2_sign_product <= c_sign;
            s2_sign_c <= c_sign;
        end
        if (inject_valid) begin
            s2_valid_product <= 1'b0;
            s2_operands.inject <= 1'b1;
            s2_sign_product <= inject_sign;
            s2_sign_c <= inject_sign;
            s2_c <= inject_mantissa;
            s2_injected.double_format <= inject_double;
            s2_injected.rounding <= inject_rounding;
            s2_injected.special <= inject_special;
            s2_injected.special_result <= inject_result;
            s2_injected.special_flags <= inject_flags;
            s2_injected.zero_sign <= inject_sign;
        end
    end

    common_t s2_common;
    always_comb begin
        logic with_c_nan;
        logic with_c_signaling;
        logic with_c_infinity;
        logic invalid;
        logic infinity;
        logic infinity_sign;
        with_c_nan = s2_operands.use_c && float_nan(s2_operands.c);
        with_c_signaling = s2_operands.use_c && float_signaling(s2_operands.c);
        with_c_infinity = s2_operands.use_c && float_infinity(s2_operands.c);
        invalid = s2_operands.product_invalid || with_c_signaling ||
            (!s2_operands.product_nan && !with_c_nan && s2_operands.product_infinity && with_c_infinity &&
            s2_sign_product != s2_sign_c);
        infinity = s2_operands.product_infinity || with_c_infinity;
        infinity_sign = s2_operands.product_infinity ? s2_sign_product : s2_sign_c;
        s2_common = s2_injected;
        if (!s2_operands.inject) begin
            s2_common.special = s2_operands.product_nan || with_c_nan || invalid || infinity;
            s2_common.special_flags = {invalid, 4'b0000};
            if (s2_operands.product_nan || with_c_nan || invalid) begin
                s2_common.special_result = s2_injected.double_format ? NAN_DOUBLE : NAN_SINGLE;
            end
            else begin
                s2_common.special_result = s2_injected.double_format ? {infinity_sign, 11'h7ff, 52'b0} :
                    {32'hffffffff, infinity_sign, 8'hff, 23'b0};
            end
            // x + (-x) is +0 except when rounding down. A product and a
            // conversion have equal signs on both sides and keep them.
            if (s2_operands.own_zero_sign) begin
                s2_common.zero_sign = 1'b0;
            end
            else begin
                s2_common.zero_sign = s2_sign_product == s2_sign_c ? s2_sign_product : s2_injected.rounding == 3'd2;
            end
        end
    end

    // ---- Stage 2: compress the product to two rows; align c ----
    logic [105:0] rows [6];
    always_comb begin
        // Nonoverlapping partial products share a row; [i][j] weighs 2^(24i+17j).
        rows[0] = {2'b00, partial[2][2][21:0], partial[1][1], partial[0][0]};
        rows[1] = {partial[2][3][6:0], partial[1][2], partial[0][1], 17'b0};
        rows[2] = {19'b0, partial[2][1][21:0], partial[1][0], 24'b0};
        rows[3] = {5'b0, partial[1][3][25:0], partial[0][2], 34'b0};
        rows[4] = {29'b0, partial[0][3][25:0], 51'b0};
        rows[5] = {36'b0, partial[2][0][21:0], 48'b0};
    end

    function automatic logic [105:0] carry_row(input logic [105:0] x, input logic [105:0] y, input logic [105:0] z);
        logic [105:0] majority;
        majority = (x & y) | (x & z) | (y & z);
        return {majority[104:0], 1'b0};
    endfunction

    logic [105:0] level1 [4];
    logic [105:0] level2 [3];
    logic [105:0] product_sum;
    logic [105:0] product_carry;
    assign level1[0] = rows[0] ^ rows[1] ^ rows[2];
    assign level1[1] = carry_row(rows[0], rows[1], rows[2]);
    assign level1[2] = rows[3] ^ rows[4] ^ rows[5];
    assign level1[3] = carry_row(rows[3], rows[4], rows[5]);
    assign level2[0] = level1[0] ^ level1[1] ^ level1[2];
    assign level2[1] = carry_row(level1[0], level1[1], level1[2]);
    assign level2[2] = level1[3];
    assign product_sum = level2[0] ^ level2[1] ^ level2[2];
    assign product_carry = carry_row(level2[0], level2[1], level2[2]);

    // c starts at the top of the frame and moves right by the
    // exponent difference. A c that would start higher stays there and fixes
    // the exponent; the product then only decides rounding.
    logic s2_c_high;    // c starts above the top
    logic s2_c_below;   // c lies entirely below the frame, further than the shifter reaches
    logic [FRAME-1:0] s2_aligned;
    assign s2_c_high = s2_distance[13];
    assign s2_c_below = !s2_distance[13] && s2_distance[12:8] != '0;
    always_comb begin
        logic [FRAME-1:0] value;
        logic sticky;
        value = {s2_c, {(FRAME-56){1'b0}}};
        sticky = 1'b0;
        // Radix-4 right shift, low digits of the distance first; bits that leave
        // the frame set the sticky bit.
        for (int step = 0; step <= 6; step += 2) begin
            logic [FRAME-1:0] moved;
            logic lost;
            moved = value;
            lost = 1'b0;
            for (int digit = 1; digit < 4; digit++) begin
                if (s2_distance[step +: 2] == 2'(digit)) begin
                    if ((digit << step) >= FRAME) begin
                        moved = '0;
                        lost = |value;
                    end
                    else begin
                        moved = value >> (digit << step);
                        lost = |(value & ~({FRAME{1'b1}} << (digit << step)));
                    end
                end
            end
            value = moved;
            sticky = sticky | lost;
        end
        if (s2_c_high) begin
            s2_aligned = {s2_c, {(FRAME-56){1'b0}}};
        end
        else if (s2_c_below) begin
            s2_aligned = '0;
            s2_aligned[0] = |s2_c;
        end
        else begin
            s2_aligned = value;
            s2_aligned[0] = value[0] | sticky;
        end
    end

    // A subtraction adds the inverted c. The row pair spans the whole frame.
    logic [FRAME-1:0] s2_addend;
    logic [FRAME-1:0] s2_product_sum;
    logic [FRAME-1:0] s2_product_carry;
    assign s2_addend = s2_sign_product != s2_sign_c ? ~s2_aligned : s2_aligned;
    assign s2_product_sum = {{(FRAME-106-PRODUCT_LSB){1'b0}}, product_sum, {PRODUCT_LSB{1'b0}}} & {FRAME{s2_valid_product}};
    assign s2_product_carry = {{(FRAME-106-PRODUCT_LSB){1'b0}}, product_carry, {PRODUCT_LSB{1'b0}}} & {FRAME{s2_valid_product}};

    logic [FRAME-1:0] s3_sum;
    logic [FRAME-1:0] s3_carry; // weighs one bit more than its index
    logic s3_subtract;
    logic s3_sign_product;
    logic signed [13:0] s3_top;
    logic [7:0] s3_last;      // place of the marker, if s3_limited
    logic s3_limited;         // the marker lies within the places
    logic signed [13:0] s2_last;
    // The top frame bit is place 1, and a leading one there needs no shift.
    assign s2_last = (s2_c_high ? s2_c_exponent : s2_product_top) - (s2_common.double_format ? 14'sd0 : 14'sd896);
    common_t s3_common;
    always_ff @(posedge clk) begin
        s3_sum <= s2_product_sum ^ s2_product_carry ^ s2_addend;
        s3_carry <= (s2_product_sum & s2_product_carry) | (s2_product_sum & s2_addend) |
            (s2_product_carry & s2_addend);
        s3_subtract <= s2_sign_product != s2_sign_c;
        s3_sign_product <= s2_sign_product;
        s3_top <= s2_c_high ? s2_c_exponent : s2_product_top;
        s3_last <= s2_last[7:0];
        s3_limited <= s2_last[13:8] == '0;
        s3_common <= s2_common;
    end

    // ---- Stage 3: magnitude of product +/- c ----
    // For a subtraction, product + ~c + 1 is the difference when the product is
    // larger; otherwise the inverted sum without the 1 is. The carry out of the
    // top tells which. Each segment adds with and without a carry-in; one lookup
    // per bit then selects. The product and its carries end below LOW_W, so the
    // top segment only increments.
    localparam int LOW_SEGMENTS = 3;
    localparam int SEGMENT_W = 37;
    localparam int LOW_W = LOW_SEGMENTS * SEGMENT_W; // 111: product bits, PRODUCT_LSB and one carry
    localparam int SUM_W = FRAME + 3; // three bits above the frame repeat the sign of a subtraction
    logic [SUM_W-1:0] add_x;
    logic [SUM_W-1:0] add_y;
    logic [SUM_W-1:0] sum0;
    logic [SUM_W-1:0] sum1;
    logic [LOW_SEGMENTS-1:0] generate_carry;
    logic [LOW_SEGMENTS-1:0] propagate_carry;
    logic top_ones;
    assign add_x = {{3{s3_subtract}}, s3_sum};
    assign add_y = {2'b00, s3_carry, 1'b0};
    for (genvar k = 0; k < LOW_SEGMENTS; k++) begin : segments
        logic [SEGMENT_W:0] with0;
        logic [SEGMENT_W+1:0] with1; // [0] only passes the carry-in, which keeps one carry chain
        assign with0 = {1'b0, add_x[k*SEGMENT_W +: SEGMENT_W]} + {1'b0, add_y[k*SEGMENT_W +: SEGMENT_W]};
        assign with1 = {1'b0, add_x[k*SEGMENT_W +: SEGMENT_W], 1'b1} + {1'b0, add_y[k*SEGMENT_W +: SEGMENT_W], 1'b1};
        assign sum0[k*SEGMENT_W +: SEGMENT_W] = with0[SEGMENT_W-1:0];
        assign sum1[k*SEGMENT_W +: SEGMENT_W] = with1[SEGMENT_W:1];
        assign generate_carry[k] = with0[SEGMENT_W];
        assign propagate_carry[k] = with1[SEGMENT_W+1];
    end
    assign sum0[SUM_W-1:LOW_W] = add_x[SUM_W-1:LOW_W];
    assign sum1[SUM_W-1:LOW_W] = add_x[SUM_W-1:LOW_W] + (SUM_W-LOW_W)'(1);
    assign top_ones = &add_x[SUM_W-1:LOW_W];

    logic wrap; // the product is larger in a subtraction: its carry out returns to bit 0
    logic [LOW_SEGMENTS:0] carry_in;   // into each segment, without the returning carry
    logic [LOW_SEGMENTS:0] carry_wrap; // the returning carry reaches the segment
    logic [FRAME-1:0] s3_magnitude;
    always_comb begin
        carry_in = '0;
        carry_wrap = (LOW_SEGMENTS+1)'(1);
        for (int k = 0; k < LOW_SEGMENTS; k++) begin
            carry_in[k+1] = generate_carry[k] | (propagate_carry[k] & carry_in[k]);
            carry_wrap[k+1] = propagate_carry[k] & carry_wrap[k];
        end
        // The carry out exists only when the low segments carry by themselves.
        carry_wrap[LOW_SEGMENTS] = 1'b0;
        wrap = top_ones & carry_in[LOW_SEGMENTS];
        for (int bit_index = 0; bit_index < FRAME; bit_index++) begin
            int k;
            k = bit_index < LOW_W ? bit_index / SEGMENT_W : LOW_SEGMENTS;
            s3_magnitude[bit_index] = (carry_in[k] || (carry_wrap[k] && wrap) ? sum1[bit_index] : sum0[bit_index]) ^
                (s3_subtract && !wrap);
        end
    end

    // The leading one is anticipated from the two addends, beside the addition.
    // starts[p] marks p, counted from one bit above the frame, as the place
    // where the sum's sign bits seem to end. With the first mark at p, the
    // leading one of the magnitude is at p - 1, p or p + 1 (p - 1 only when the
    // returning carry ripples up to it).
    // Subnormal results limit the normalizing shift: a marker at the largest
    // shift that keeps the exponent representable joins the marks.
    localparam int PLACES = 176; // FRAME + 2, padded to 16-bit groups
    logic [PLACES-1:0] starts;   // [PLACES-1] is place 0
    always_comb begin
        logic [SUM_W:0] kill;    // both addend bits are 0; [0] stands for the bit below the sum
        logic [SUM_W:0] both;    // both are 1
        logic change;
        kill = {~(add_x | add_y), 1'b1};
        both = {add_x & add_y, 1'b0};
        starts = '0;
        for (int i = 0; i <= FRAME; i++) begin
            change = add_x[i+1] ^ add_y[i+1];
            starts[PLACES-1-(FRAME-i)] = change ? (both[i+1] && !kill[i]) || (kill[i+1] && !both[i]) :
                (kill[i+1] && !kill[i]) || (both[i+1] && !both[i]);
        end
        starts[PLACES-1-(FRAME+1)] = 1'b1;
    end

    function automatic logic [2:0] first_of_four(input logic [3:0] bits); // {none, position from the top}
        logic [2:0] position;
        position[2] = bits == '0;
        position[1] = !bits[3] && !bits[2];
        position[0] = !bits[3] && (bits[2] || !bits[1]);
        return position;
    endfunction

    logic [2:0] nibble [PLACES/4];
    logic [15:0] group_empty;
    logic [3:0] group_position [16];
    logic [7:0] s3_place; // of the first mark
    for (genvar n = 0; n < PLACES / 4; n++) begin : nibbles
        logic holds_marker;
        assign holds_marker = s3_limited && s3_last[7:2] == 6'(n);
        assign nibble[n] = first_of_four(starts[PLACES-1-4*n -: 4] | ({4{holds_marker}} & (4'b1000 >> s3_last[1:0])));
    end
    for (genvar g = 0; g < 16; g++) begin : place_groups
        if (g < PLACES / 16) begin : used
            logic [2:0] first;
            assign first = first_of_four({!nibble[4*g][2], !nibble[4*g+1][2], !nibble[4*g+2][2], !nibble[4*g+3][2]});
            assign group_empty[g] = first[2];
            assign group_position[g] = {first[1:0], nibble[4*g+32'(first[1:0])][1:0]};
        end
        else begin : unused
            assign group_empty[g] = 1'b0;
            assign group_position[g] = '0;
        end
    end
    always_comb begin
        logic [2:0] quarter [4];
        logic [3:0] in_quarter [4];
        logic [2:0] first;
        for (int q = 0; q < 4; q++) begin
            quarter[q] = first_of_four({!group_empty[4*q], !group_empty[4*q+1], !group_empty[4*q+2], !group_empty[4*q+3]});
            in_quarter[q] = group_position[4*q+32'(quarter[q][1:0])];
        end
        first = first_of_four({!quarter[0][2], !quarter[1][2], !quarter[2][2], !quarter[3][2]});
        s3_place = {first[1:0], quarter[first[1:0]][1:0], in_quarter[first[1:0]]};
    end

    logic [FRAME-1:0] s4_value;
    (* max_fanout = 60 *) logic [7:0] s4_shift;
    logic s4_sign;
    logic signed [13:0] s4_exponent; // of the result if its leading one is two bits above the frame
    logic [7:0] s4_last;
    logic s4_limited;
    common_t s4_common;
    always_ff @(posedge clk) begin
        s4_value <= s3_magnitude;
        s4_shift <= s3_place;
        s4_sign <= s3_sign_product ^ (s3_subtract && !wrap);
        // 896 = 1023 - 127 changes to the single-precision bias.
        s4_exponent <= s3_top + (s3_common.double_format ? 14'sd2 : -14'sd894);
        s4_last <= s3_last;
        s4_limited <= s3_limited;
        s4_common <= s3_common;
    end

    // ---- Stage 4: normalize; the top bit becomes the leading bit ----
    // With two zero bits above the frame, a shift by the anticipated place puts
    // the leading one on one of the top three bits. extra moves it to the top,
    // but not past the marker.
    localparam int SHIFTED = FRAME + 2;
    logic [55:0] s4_high;       // leading 53 bits, guard, second guard, first sticky bit
    logic [8:0] s4_low_nonzero; // OR of 16-bit groups below; [8:7]: bits that extra may leave there
    logic [1:0] extra;
    always_comb begin
        logic [SHIFTED-1:0] shifted;
        shifted = {2'b00, s4_value};
        // The coarse steps come last: their low bits only feed the sticky OR.
        for (int step = 0; step <= 6; step += 2) begin
            logic [SHIFTED-1:0] moved;
            moved = shifted;
            for (int digit = 1; digit < 4; digit++) begin
                if (s4_shift[step +: 2] == 2'(digit) && (digit << step) < SHIFTED) begin
                    moved = shifted << (digit << step);
                end
            end
            shifted = moved;
        end
        if (shifted[SHIFTED-1]) begin
            extra = 2'd0;
        end
        else if (shifted[SHIFTED-2] || (s4_limited && s4_last == s4_shift)) begin
            extra = 2'd1;
        end
        else begin
            extra = 2'd2;
        end
        case (extra)
            2'd0: begin
                s4_high = shifted[SHIFTED-1 -: 56];
            end

            2'd1: begin
                s4_high = shifted[SHIFTED-2 -: 56];
            end

            default: begin
                s4_high = shifted[SHIFTED-3 -: 56];
            end
        endcase
        for (int g = 0; g < 7; g++) begin
            s4_low_nonzero[g] = 1'b0;
            for (int b = 0; b < 16; b++) begin
                if (16*g + b < SHIFTED - 58) begin
                    s4_low_nonzero[g] = s4_low_nonzero[g] | shifted[16*g + b];
                end
            end
        end
        s4_low_nonzero[7] = shifted[SHIFTED-58] && extra != 2'd2;
        s4_low_nonzero[8] = shifted[SHIFTED-57] && extra == 2'd0;
    end

    logic [55:0] s5_high;
    logic [8:0] s5_low_nonzero;
    logic s5_sign;
    logic signed [13:0] s5_exponent;
    common_t s5_common;
    always_ff @(posedge clk) begin
        s5_high <= s4_high;
        s5_low_nonzero <= s4_low_nonzero;
        s5_sign <= s4_sign;
        case (extra)
            2'd0: begin
                s5_exponent <= s4_exponent - 14'(s4_shift);
            end

            2'd1: begin
                s5_exponent <= s4_exponent - 14'(s4_shift) - 14'sd1;
            end

            default: begin
                s5_exponent <= s4_exponent - 14'(s4_shift) - 14'sd2;
            end
        endcase
        s5_common <= s4_common;
    end

    // ---- Stage 5: round and pack ----
    function automatic logic round_up(input logic [2:0] mode, input logic sign, input logic odd,
                                      input logic guard, input logic sticky);
        case (mode)
            3'd0: begin // nearest, ties to even
                return guard && (sticky || odd);
            end

            3'd2: begin // down
                return sign && (guard || sticky);
            end

            3'd3: begin // up
                return !sign && (guard || sticky);
            end

            3'd4: begin // nearest, ties away from zero
                return guard;
            end

            default: begin // toward zero
                return 1'b0;
            end
        endcase
    endfunction

    // The packed value and its successor are formed side by side; the rounding
    // decision picks one. A carry out of the significand moves into the
    // exponent field by itself. A clear leading bit means the shift stopped at
    // the marker, so the value is subnormal and its exponent field is zero.
    logic is_double;
    logic s5_subnormal;
    logic s5_zero;
    logic guard;
    logic second;  // bit below the guard bit
    logic sticky;  // bits below second
    logic odd;
    logic up;
    logic inexact;
    logic [63:0] packed_value;
    logic [63:0] packed_next;
    logic overflow_value;
    logic overflow_next;
    logic all_ones;
    logic tiny;
    logic to_infinity;
    logic overflow;
    logic replace;
    logic [63:0] replacement;
    assign is_double = s5_common.double_format;
    assign s5_subnormal = !s5_high[55];
    assign s5_zero = s5_subnormal && !(|s5_high[54:0]) && !(|s5_low_nonzero);
    always_comb begin
        if (is_double) begin
            packed_value = {s5_sign, s5_exponent[10:0] & {11{s5_high[55]}}, s5_high[54:3]};
            odd = s5_high[3];
            guard = s5_high[2];
            second = s5_high[1];
            sticky = s5_high[0] | (|s5_low_nonzero);
            all_ones = &s5_high[54:3];
        end
        else begin
            packed_value = {32'hffffffff, s5_sign, s5_exponent[7:0] & {8{s5_high[55]}}, s5_high[54:32]};
            odd = s5_high[32];
            guard = s5_high[31];
            second = s5_high[30];
            sticky = (|s5_high[29:0]) | (|s5_low_nonzero);
            all_ones = &s5_high[54:32];
        end
        packed_next = packed_value + 64'd1;
        up = round_up(s5_common.rounding, s5_sign, odd, guard, second | sticky);
        inexact = guard | second | sticky;
        overflow_value = !s5_subnormal && s5_exponent >= (is_double ? 14'sd2047 : 14'sd255);
        overflow_next = overflow_value ||
            (!s5_subnormal && all_ones && s5_exponent == (is_double ? 14'sd2046 : 14'sd254));
        overflow = up ? overflow_next : overflow_value;
        // Tininess is judged after rounding to full precision with unbounded
        // exponent: only an all-ones significand that also rounds up there
        // reaches the smallest normal number.
        tiny = s5_subnormal && !(all_ones && guard &&
            round_up(s5_common.rounding, s5_sign, 1'b1, second, sticky));
        to_infinity = s5_common.rounding == 3'd0 || s5_common.rounding == 3'd4 ||
            (s5_common.rounding == 3'd2 && s5_sign) || (s5_common.rounding == 3'd3 && !s5_sign);
        replace = s5_common.special || s5_zero || overflow;
        if (s5_common.special) begin
            replacement = s5_common.special_result;
        end
        else if (s5_zero) begin
            replacement = is_double ? {s5_common.zero_sign, 63'b0} : {32'hffffffff, s5_common.zero_sign, 31'b0};
        end
        else if (is_double) begin
            replacement = {s5_sign, 10'h3ff, to_infinity, {52{!to_infinity}}};
        end
        else begin
            replacement = {32'hffffffff, s5_sign, 7'h7f, to_infinity, {23{!to_infinity}}};
        end
    end

    always_ff @(posedge clk) begin
        if (replace) begin
            result <= replacement;
        end
        else begin
            result <= up ? {is_double ? packed_next[63:32] : 32'hffffffff, packed_next[31:0]} : packed_value;
        end
        if (s5_common.special) begin
            flags <= s5_common.special_flags;
        end
        else begin
            flags <= {2'b00, overflow, tiny && inexact, inexact || overflow};
        end
    end
endmodule
