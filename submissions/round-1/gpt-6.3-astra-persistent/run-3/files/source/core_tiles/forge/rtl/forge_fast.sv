`include "forge_fp_pkg.vh"

// Short RNE path for A*B+C in single precision or A+C in either precision.
// Present the register bits and issue format at edge one. At edge two
// present unpacked finite terms with the requested signs. For addition
// B is +1 and C is the second source. A high usable_next after
// the fifth edge schedules the boxed result and NX on the sixth edge.
// For binary32 addition and multiplication, including FMA, single_next
// after edge three qualifies single_result and single_inexact on edge four.
// Some binary32 products and fused sums, binary32 sums including close
// cancellation, and binary64 sums with limited cancellation can finish at edge three.
// Use rapid_next after edge two to select rapid_result and rapid_inexact.
// For binary32 sums, products and fused operations with a dominant
// addend, two_cycle_next after edge one qualifies two_cycle_result and
// two_cycle_inexact after edge two. With multiply low use only for A+C.
// Other cases use the full-width arithmetic pipeline.
module forge_fast (
    input logic clk,
    input logic [63:0] issue_a,
    input logic [63:0] issue_b,
    input logic [63:0] issue_c,
    input logic issue_single,
    input logic issue_fused,
    input logic single_precision,
    input logic multiply,
    input forge_fp_pkg::number_t a,
    input forge_fp_pkg::number_t b,
    input forge_fp_pkg::number_t c,
    output logic usable_next,
    output logic [63:0] result,
    output logic inexact,
    output logic single_next,
    output logic [31:0] single_result,
    output logic single_inexact,
    output logic rapid_next,
    output logic [63:0] rapid_result,
    output logic rapid_inexact,
    output logic two_cycle_next,
    output logic [31:0] two_cycle_result,
    output logic two_cycle_inexact
);
    import forge_fp_pkg::*;

    // Before alignment, bit 55 has weight one. The low three bits make
    // close cancellation exact even for the full 53-bit addition.
    typedef logic [56:0] term_t;

    logic [39:0] low;
    logic [31:0] high;
    logic [47:0] product;
    logic product_zero;
    logic product_sign;
    exponent_t product_exponent;
    logic eligible;

    // On the issue edge the register file already has the fraction
    // bits. Assume implicit ones here. The unpacked terms suppress
    // zero products and exclude subnormal operands before use.
    logic [23:0] factor;
    assign factor = {1'b1, issue_a[22:0]};
    always_ff @(posedge clk) begin
        low <= factor * issue_b[15:0];
        high <= factor * {1'b1, issue_b[22:16]};
    end

    // Only fused operations and additions align two nonzero operands.
    // Binary32 FMA contributes one extra bias of 127 from multiplication.
    // Compute both subtraction orders before the alignment shifters.
    exponent_t a_s;
    exponent_t b_s;
    exponent_t c_s;
    exponent_t a_d;
    exponent_t b_d;
    exponent_t gap_c;
    exponent_t gap_p;
    assign a_s = exponent_t'({5'b0, issue_a[30:23]});
    assign b_s = exponent_t'({5'b0, issue_b[30:23]});
    assign c_s = exponent_t'({5'b0, issue_c[30:23]});
    assign a_d = exponent_t'({2'b0, issue_a[62:52]});
    assign b_d = exponent_t'({2'b0, issue_b[62:52]});

    always_ff @(posedge clk) begin
        if (issue_fused) begin
            gap_c <= a_s + b_s - c_s - 13'sd127;
            gap_p <= c_s - a_s - b_s + 13'sd127;
        end
        else if (issue_single) begin
            gap_c <= a_s - b_s;
            gap_p <= b_s - a_s;
        end
        else begin
            gap_c <= a_d - b_d;
            gap_p <= b_d - a_d;
        end
    end

    assign product = {8'b0, low} + {high, 16'b0};
    assign product_zero = a.zero || b.zero;
    assign product_sign = a.sign_bit ^ b.sign_bit;
    assign product_exponent = a.exponent + b.exponent;
    assign eligible = (single_precision || !multiply) && !a.subnormal && !b.subnormal && !c.subnormal;

    // Jam all discarded bits into bit zero. Even a distant addend
    // can move a halfway case in either direction.
    function automatic term_t align(
        input term_t bits,
        input exponent_t gap,
        input logic keep
    );
        logic [5:0] amount;
        term_t shifted;
        term_t discarded;
        amount = |gap[11:6] ? 6'd63 : gap[5:0];
        if (keep || gap[12]) begin
            amount = 0;
        end
        shifted = bits >> amount;
        discarded = ~({57{1'b1}} << amount);
        shifted[0] |= |(bits & discarded);
        return shifted;
    endfunction

    // An ordinary binary32 addition keeps two extra places for a
    // possible left shift. The lowest set bit identifies the largest
    // alignment shift which discards only zeros.
    typedef logic [4:0] offset_t;
    function automatic offset_t alignment(input logic [7:0] source, input logic [7:0] other);
        logic [8:0] gap;
        gap = {1'b0, other} - {1'b0, source};
        if (gap[8]) begin
            return 0;
        end
        return |gap[7:5] ? 5'd31 : gap[4:0];
    endfunction

    function automatic offset_t low_bit(input logic [22:0] fraction);
        logic [25:0] bits;
        logic [25:0] isolated;
        offset_t index;
        bits = {1'b1, fraction, 2'b0};
        isolated = bits & -bits;
        index = 0;
        for (int i = 2; i < 26; i++) begin
            index |= isolated[i] ? offset_t'(i) : '0;
        end
        return index;
    endfunction

    // Only normal operands and zero reach this path. An exponent of
    // zero suppresses both the implicit leading bit and the residue.
    offset_t right_a;
    offset_t right_c;
    offset_t last_a;
    offset_t last_c;
    logic [25:0] digits_a;
    logic [25:0] digits_c;
    always_ff @(posedge clk) begin
        right_a <= alignment(issue_a[30:23], issue_b[30:23]);
        right_c <= alignment(issue_b[30:23], issue_a[30:23]);
        last_a <= low_bit(issue_a[22:0]);
        last_c <= low_bit(issue_b[22:0]);
        digits_a <= {|issue_a[30:23], issue_a[22:0], 2'b0};
        digits_c <= {|issue_b[30:23], issue_b[22:0], 2'b0};
    end

    logic tail_a;
    logic tail_c;
    term_t aligned_a;
    term_t aligned_c;
    logic [7:0] add_maximum;
    logic short_product;
    logic short_sum;
    logic add_subtract;
    logic [63:0] add_bits[3];
    logic add_inexact[3];
    assign tail_a = digits_a[25] && right_a > last_a;
    assign tail_c = digits_c[25] && right_c > last_c;
    assign aligned_a = {1'b0, digits_a >> right_a, 29'b0, tail_a};
    assign aligned_c = {1'b0, digits_c >> right_c, 29'b0, tail_c};
    // Keep binary32 exponents biased through rounding. Classify the
    // raw issue operands in parallel with the alignment counts so
    // scheduling a two-cycle result bypasses the shared unpacker.
    typedef struct packed {
        logic normal;
        logic zero;
        logic [7:0] biased;
    } single_t;

    function automatic single_t classify_single(input logic [63:0] bits);
        single_t term;
        logic boxed;

        boxed = &bits[63:32];
        term.biased = bits[30:23];
        term.normal = boxed && |term.biased && !(&term.biased);
        term.zero = boxed && bits[30:0] == 0;
        return term;
    endfunction

    single_t first_source;
    single_t second_source;
    single_t addend;
    logic [22:0] addend_fraction;
    logic fused;
    logic product_only_input;
    logic regular_factors;
    logic regular_sum;

    always_ff @(posedge clk) begin
        first_source <= classify_single(issue_a);
        second_source <= classify_single(issue_b);
        addend <= classify_single(issue_c);
        addend_fraction <= issue_c[22:0];
        fused <= issue_fused;
    end

    assign add_maximum = gap_c[12] ? second_source.biased : first_source.biased;
    assign product_only_input = !fused || addend.zero;
    assign regular_factors = first_source.normal && second_source.normal;
    assign regular_sum = (first_source.normal || first_source.zero) &&
        (second_source.normal || second_source.zero);
    assign add_subtract = a.sign_bit ^ c.sign_bit;

    // With a zero addend and two finite normal binary32 factors the
    // product needs either zero or one right shift. Round both cases
    // during partial product addition. Bits 22 and 23 respectively
    // have weight half an ulp. The low 16 bits bypass the adder.
    logic [8:0] exponent_sum;
    logic [31:0] rounded_one;
    logic [31:0] rounded_two;
    logic tail_one;
    logic tail_two;
    logic [22:0] fraction_one;
    logic [22:0] fraction_two;
    logic [7:0] exponent_one;
    logic [7:0] exponent_two;
    always_ff @(posedge clk) begin
        exponent_sum <= {1'b0, issue_a[30:23]} + {1'b0, issue_b[30:23]};
    end

    assign rounded_one = {8'b0, low[39:16]} + high + 32'd64;
    assign rounded_two = {8'b0, low[39:16]} + high + 32'd128;
    assign tail_one = |product[21:0];
    assign tail_two = |product[22:0];
    // Each adder rounds halfway cases up. Clear the last bit on
    // an exact tie to select the even neighbor.
    assign fraction_one = {rounded_one[29:8], rounded_one[7] && (!product[22] || tail_one)};
    assign fraction_two = {rounded_two[30:9], rounded_two[8] && (!product[23] || tail_two)};
    assign exponent_one = exponent_sum[7:0] - 8'd127;
    assign exponent_two = exponent_sum[7:0] - 8'd126;

    // Removing one bias of 127 leaves a normal exponent in [1,253].
    // Even the largest pair of significands rounds strictly below four.
    assign short_product = single_precision && multiply && regular_factors && product_only_input &&
        exponent_sum >= 9'd128 && exponent_sum <= 9'd380;
    // With unlike signs, require two places between the leading bits.
    // A result in [1/2,4) can normalize one place in either direction.
    assign short_sum = single_precision && !multiply && regular_sum &&
        add_maximum >= 2 && add_maximum <= 253 &&
        (!add_subtract || gap_c >= 2 || gap_p >= 2);

    // For a gap d, the magnitude of the product is less than
    // 4 * 2^-d in C's bin. Check the distance from C to the lower
    // boundary on subtraction or to the last float on addition.
    // One set bit suffices to keep the result in the same bin.
    logic opposite;
    logic [7:0] margin;
    logic bounded;
    logic distant;
    logic short_fused;
    logic [23:0] aligned_product;
    logic [23:0] correction;
    logic [22:0] fused_fraction;
    assign opposite = product_sign ^ c.sign_bit;
    assign margin = opposite ? addend_fraction[22:15] : ~addend_fraction[22:15];
    always_comb begin
        bounded = 1'b0;
        for (int i = 0; i < 8; i++) begin
            bounded |= margin[7-i] && gap_p >= exponent_t'(3+i);
        end
    end

    // Bit 22+d of the 48-bit product is the guard relative to C.
    // The least set bit of a product is the sum of its factors'
    // trailing zero counts. Each low_bit index includes two places
    // of padding, so compare that sum against 26+d. At d >= 26
    // every product is below half a unit.
    logic [5:0] guard_index;
    logic [5:0] least_bit;
    logic tie;
    logic lost;
    assign guard_index = 6'd26 + {1'b0, gap_p[4:0]};
    assign least_bit = {1'b0, last_a} + {1'b0, last_c};
    assign distant = gap_p >= 26;
    assign tie = !distant && least_bit == guard_index;
    assign lost = distant || least_bit <= guard_index;
    assign short_fused = multiply && single_precision && fused && bounded && regular_factors && addend.normal;
    assign aligned_product = 24'(product[47:22] >> gap_p[4:0]);
    // Complementing the increment and guard subtracts the rounded
    // increment. Ties choose the larger magnitude first in either
    // direction, then clear its last bit to pick the even neighbor.
    logic [22:0] adjusted;
    assign correction = aligned_product ^ {24{opposite}};
    assign adjusted = addend_fraction + correction[23:1] + 23'(correction[0] || tie);
    assign fused_fraction = {adjusted[22:1], adjusted[0] && !tie};
    // With a gap of at most one, a single extra bit keeps both
    // significands exact. The leading one of the larger input is at
    // bit 24. A biased exponent of 25 allows all 24 left shifts
    // without crossing into subnormals.
    logic [24:0] close_left;
    logic [24:0] close_right;
    logic [25:0] close_difference;
    logic [24:0] close_magnitude;
    logic [7:0] close_exponent;
    logic close_negative;
    logic close_sum;
    // Only gaps -1, 0 and +1 qualify. Subtract the low two exponent
    // bits modulo four to distinguish those cases on the issue edge.
    // The full gaps validate that choice on the following edge.
    logic [1:0] relative;
    logic reverse_difference;
    assign relative = issue_a[24:23] - issue_b[24:23];
    assign close_left = relative[1] ? {2'b01, issue_a[22:0]} : {1'b1, issue_a[22:0], 1'b0};
    assign close_right = relative == 1 ? {2'b01, issue_b[22:0]} : {1'b1, issue_b[22:0], 1'b0};
    assign close_difference = {1'b0, close_left} - {1'b0, close_right};
    always_ff @(posedge clk) begin
        close_exponent <= relative[1] ? issue_b[30:23] : issue_a[30:23];
        close_magnitude <= close_difference[25] ? close_right - close_left : close_difference[24:0];
        reverse_difference <= close_difference[25];
    end

    assign close_negative = a.sign_bit ^ reverse_difference;
    assign close_sum = single_precision && !multiply && regular_factors && add_subtract &&
        gap_c <= 1 && gap_p <= 1 && close_exponent >= 25;

    // A difference below one normalizes exactly. At or above one
    // the magnitude is strictly below 1.5 and a discarded one is
    // always halfway. Increment only an odd significand.
    logic [4:0] close_shift;
    logic [24:0] close_aligned;
    logic [22:0] close_rounded;
    logic [7:0] close_biased;
    logic [31:0] close_result;
    assign close_shift = 5'(leading({close_magnitude, 87'b0}));
    assign close_aligned = close_magnitude << close_shift;
    assign close_biased = close_exponent - 8'(close_shift);
    assign close_rounded = close_magnitude[23:1] + 23'(&close_magnitude[1:0]);
    assign close_result = close_magnitude == 0 ? '0 :
        {close_negative, close_biased, close_magnitude[24] ? close_rounded : close_aligned[23:1]};

    logic close_pending;
    assign two_cycle_next = short_product || short_sum || short_fused || close_sum;
    always_ff @(posedge clk) begin
        close_pending <= close_sum;
        if (close_sum) begin
            two_cycle_result <= close_result;
            two_cycle_inexact <= close_magnitude[24] && close_magnitude[0];
        end
        else if (!multiply) begin
            two_cycle_result <= add_bits[2][31:0];
            two_cycle_inexact <= add_inexact[2];
        end
        else if (!product_only_input) begin
            two_cycle_result <= {c.sign_bit, addend.biased, distant ? addend_fraction : fused_fraction};
            two_cycle_inexact <= lost;
        end
        // Include a carry from a value just below two in the upper bin.
        else if (rounded_one[31]) begin
            two_cycle_result <= {product_sign, exponent_two, fraction_two};
            two_cycle_inexact <= product[23] || tail_two;
        end
        else begin
            two_cycle_result <= {product_sign, exponent_one, fraction_one};
            two_cycle_inexact <= tail_two;
        end
    end

    term_t first;
    term_t second;
    term_t scaled_product;
    logic subtract_c;
    exponent_t maximum;
    logic negative_product;
    logic normal_inputs;
    logic single_inputs;
    logic product_only;
    logic short_add;
    logic c_above;
    assign scaled_product = multiply ? {product, 9'b0} : {1'b0, a.fraction, 3'b0};
    always_ff @(posedge clk) begin
        first <= product_zero ? '0 : align(scaled_product, gap_p, c.zero);
        second <= align({1'b0, c.fraction, 3'b0}, gap_c, product_zero);
        subtract_c <= product_sign ^ c.sign_bit;
        negative_product <= product_sign;
        maximum <= !c.zero && (product_zero || gap_c[12]) ? c.exponent : product_exponent;
        normal_inputs <= eligible;
        single_inputs <= single_precision;
        product_only <= !product_zero && c.zero;
        c_above <= product_zero || gap_c[12];
        // For fused sums keep C unshifted so only the product can
        // contribute a tail. Its significand before alignment can be
        // nearly four. One place to the right bounds it below two,
        // three places below one half even with a rounding residue.
        short_add <= !c.zero && (product_zero ||
            (!multiply && (product_sign == c.sign_bit || gap_c >= 2 || gap_p >= 2)) ||
            (multiply && single_precision && gap_p >= 1 && (product_sign == c.sign_bit || gap_p >= 3)));
    end

    // A product of two normalized factors lies in [1,4). With a zero
    // addend the top bit selects one of two rounding positions and the
    // sign is known. Reserve room for both normalization and a carry.
    logic [23:0] product_bits;
    logic product_tail;
    logic product_up;
    logic [7:0] product_biased;
    assign product_bits = first[56] ? first[55:32] : first[54:31];
    assign product_tail = |first[30:0] || (first[56] && first[31]);
    assign product_up = product_bits[0] && (product_bits[1] || product_tail);
    assign product_biased = 8'(maximum) + (first[56] ? 8'd128 : 8'd127);

    // At most one term has a tail. Its residue, in units of the last
    // retained bit, determines rounding for either subtraction order.
    // With an exponent gap of at least two the difference exceeds 1/2,
    // so it can lose at most one leading bit. Closer differences use
    // the full cancellation path.
    // Index two uses the unpacked single-precision operands to return
    // sums one edge sooner. Indices zero and one also accept a product.
    for (genvar format = 0; format < 3; format++) begin : rounded_add
        localparam int PRECISION = format == 1 ? 53 : 24;
        localparam int EXPONENT = format == 1 ? 11 : 8;
        // Format 2 uses raw binary32 exponents with their bias included.
        localparam int BIAS = format == 2 ? 0 : (1 << (EXPONENT-1)) - 1;
        term_t left;
        term_t right;
        logic second_larger;
        logic subtract;
        logic negative_first;
        exponent_t top_exponent;
        assign left = format == 2 ? aligned_a : first;
        assign right = format == 2 ? aligned_c : second;
        assign second_larger = format == 2 ? gap_c[12] : c_above;
        assign subtract = format == 2 ? add_subtract : subtract_c;
        assign negative_first = format == 2 ? a.sign_bit : negative_product;
        assign top_exponent = format == 2 ? exponent_t'({5'b0, add_maximum}) : maximum;
        typedef logic [PRECISION-1:0] mantissa_t;
        typedef logic [PRECISION-2:0] fraction_t;
        typedef logic [EXPONENT-1:0] biased_t;
        mantissa_t x;
        mantissa_t y;
        logic half_bit;
        logic quarter_bit;
        logic tail;
        logic residue;
        biased_t centered;
        biased_t upper;
        biased_t lower;
        assign x = left[55 -: PRECISION];
        assign y = right[55 -: PRECISION];
        assign half_bit = left[55-PRECISION] || right[55-PRECISION];
        assign quarter_bit = left[54-PRECISION] || right[54-PRECISION];
        assign tail = |left[53-PRECISION:0] || |right[53-PRECISION:0];
        assign residue = half_bit || quarter_bit || tail;
        assign centered = biased_t'(top_exponent) + biased_t'(BIAS);
        assign upper = biased_t'(top_exponent) + biased_t'(BIAS+1);
        assign lower = biased_t'(top_exponent) + biased_t'(BIAS-1);

        // Form the rounded and truncated candidates in parallel. On
        // carry-out, the low sum bit becomes the guard bit.
        logic [PRECISION:0] sum;
        logic [PRECISION:0] increment;
        logic up;
        logic carry_up;
        logic rise;
        fraction_t plus_fraction;
        assign sum = {1'b0, x} + {1'b0, y};
        assign increment = {1'b0, x} + {1'b0, y} + 1'b1;
        assign up = half_bit && (quarter_bit || tail || sum[0]);
        assign carry_up = sum[0] && (sum[1] || residue);
        assign rise = sum[PRECISION] || (up && increment[PRECISION]);
        always_comb begin
            if (sum[PRECISION]) begin
                plus_fraction = carry_up ? increment[PRECISION-1:1] : sum[PRECISION-1:1];
            end
            else begin
                plus_fraction = up ? increment[PRECISION-2:0] : sum[PRECISION-2:0];
            end
        end

        // For distance D between truncated significands, the reverse
        // difference gives D-1 by bitwise complement. The exact magnitude
        // is D minus the residue. After a left shift choose 2D, 2D-1 or
        // 2D-2 at the quarter and three-quarter boundaries. Ties go even.
        mantissa_t forward;
        mantissa_t reverse;
        mantissa_t distance;
        mantissa_t decrement;
        logic round_down;
        logic below_quarter;
        logic one_unit;
        logic fall;
        fraction_t minus_fraction;
        assign forward = x - y;
        assign reverse = y - x;
        assign distance = second_larger ? reverse : forward;
        assign decrement = second_larger ? ~forward : ~reverse;
        assign round_down = half_bit && (quarter_bit || tail || distance[0]);
        assign below_quarter = !half_bit && !(quarter_bit && tail);
        assign one_unit = !below_quarter && !(half_bit && quarter_bit);
        assign fall = !distance[PRECISION-1] || (!decrement[PRECISION-1] && !below_quarter);
        always_comb begin
            if (fall) begin
                minus_fraction = below_quarter ? {distance[PRECISION-3:0], 1'b0} :
                    {decrement[PRECISION-3:0], one_unit};
            end
            else begin
                minus_fraction = round_down ? decrement[PRECISION-2:0] : distance[PRECISION-2:0];
            end
        end

        logic sign_bit;
        biased_t exponent;
        fraction_t fraction;
        assign sign_bit = negative_first ^ (subtract && second_larger);
        always_comb begin
            if (subtract) begin
                exponent = fall ? lower : centered;
                fraction = minus_fraction;
                add_inexact[format] = quarter_bit || tail || (half_bit && !fall);
            end
            else begin
                exponent = rise ? upper : centered;
                fraction = plus_fraction;
                add_inexact[format] = residue || (sum[PRECISION] && sum[0]);
            end
        end
        if (format != 1) begin : boxed
            assign add_bits[format] = {32'hffffffff, sign_bit, exponent, fraction};
        end
        else begin : wide
            assign add_bits[format] = {sign_bit, exponent, fraction};
        end
    end

    // Extra exponent headroom covers normalization in both directions
    // and keeps overflow and tininess in the general rounding pipeline.
    assign rapid_next = close_pending || (normal_inputs && ((single_inputs && product_only &&
        maximum >= -126 && maximum <= 124) || (short_add && (single_inputs ?
        (maximum >= -125 && maximum <= 124) : (maximum >= -1021 && maximum <= 1020)))));
    always_ff @(posedge clk) begin
        // The two-cycle slot can belong to an older operation.
        // Carry the close difference into the next response slot too.
        if (close_pending) begin
            rapid_result <= {32'hffffffff, two_cycle_result};
            rapid_inexact <= two_cycle_inexact;
        end
        else if (product_only) begin
            rapid_result[63:31] <= {32'hffffffff, negative_product};
            rapid_result[30:0] <= {product_biased, product_bits[23:1]} + 31'(product_up);
            rapid_inexact <= product_bits[0] || product_tail;
        end
        else begin
            rapid_result <= single_inputs ? add_bits[0] : add_bits[1];
            rapid_inexact <= single_inputs ? add_inexact[0] : add_inexact[1];
        end
    end

    logic [57:0] difference;
    logic [57:0] magnitude;
    logic [7:0] top_biased;
    logic negative_sum;
    logic within_range;
    exponent_t maximum_sum;
    logic eligible_sum;
    logic single_sum;
    assign difference = {1'b0, first} - {1'b0, second};

    always_ff @(posedge clk) begin
        // Leading positions 50 through 57 span maximum-5 through maximum+2.
        // Leave room for both a normal result and a rounding carry.
        within_range <= normal_inputs && single_inputs && maximum >= -121 && maximum <= 124;
        top_biased <= 8'(maximum + 13'sd129); // binary32 bias 127 plus two high positions
        maximum_sum <= maximum + 13'sd2;
        eligible_sum <= normal_inputs;
        single_sum <= single_inputs;
        if (subtract_c) begin
            magnitude <= difference[57] ? {1'b0, second} - {1'b0, first} : difference;
            negative_sum <= difference != 0 && (negative_product ^ difference[57]);
        end
        else begin
            magnitude <= {1'b0, first} + {1'b0, second};
            negative_sum <= negative_product;
        end
    end

    // Cancellation needing more than seven left shifts uses the full
    // normalizer below. Bits below position 26 can only affect sticky.
    logic [2:0] shift_count;
    logic [31:0] top_bits;
    logic [7:0] single_exponent;
    logic sticky;
    logic round_up;
    always_comb begin
        shift_count = 0;
        for (int i = 0; i < 8; i++) begin
            if (magnitude[50+i]) begin
                shift_count = 3'(7-i);
            end
        end
    end
    assign single_next = within_range && (|magnitude[57:50] || magnitude == 0);
    assign top_bits = magnitude[57:26] << shift_count;
    assign sticky = |magnitude[25:0] || |top_bits[6:0];
    assign round_up = top_bits[7] && (top_bits[8] || sticky);
    assign single_exponent = top_biased - 8'(shift_count);
    always_ff @(posedge clk) begin
        single_result[31] <= negative_sum;
        single_result[30:0] <= magnitude == 0 ? '0 :
            {single_exponent, top_bits[30:8]} + 31'(round_up);
        single_inexact <= top_bits[7] || sticky;
    end

    // Register the leading count before the wide exponent range test.
    // Shift whole nibbles here and share the fine shift with rounding.
    logic [6:0] count;
    logic [57:0] unshifted;
    exponent_t top;
    logic eligible_wide;
    logic single_wide;
    logic negative_wide;
    always_ff @(posedge clk) begin
        count <= leading({magnitude, 54'b0});
        unshifted <= magnitude;
        top <= maximum_sum;
        eligible_wide <= eligible_sum;
        single_wide <= single_sum;
        negative_wide <= negative_sum;
    end

    logic [57:0] coarse;
    logic [1:0] fine;
    exponent_t unbiased;
    logic [57:0] normalized;
    logic zero;
    logic negative;
    logic format_s;
    logic [10:0] biased;
    assign normalized = coarse << fine;
    assign unbiased = top - exponent_t'({6'b0, count});

    // Leave overflow (including a carry at the top exponent) and tininess
    // to the full rounder. Exact zero preserves the sign of a same-sign sum.
    always_ff @(posedge clk) begin
        coarse <= unshifted << {count[5:2], 2'b0};
        fine <= count[1:0];
        zero <= unshifted == '0;
        negative <= negative_wide;
        format_s <= single_wide;
        if (single_wide) begin
            biased <= 11'(unbiased + 13'sd127);
            usable_next <= eligible_wide &&
                (unshifted == '0 || (unbiased >= -126 && unbiased < 127));
        end
        else begin
            biased <= 11'(unbiased + 13'sd1023);
            usable_next <= eligible_wide &&
                (unshifted == '0 || (unbiased >= -1022 && unbiased < 1023));
        end
    end

    // Increment across the fraction/exponent boundary when rounding
    // carries out of the last retained bit. A tie rounds to an even LSB.
    logic up_s;
    logic up_d;
    assign up_s = normalized[33] && (normalized[34] || |normalized[32:0]);
    assign up_d = normalized[4] && (normalized[5] || |normalized[3:0]);
    always_ff @(posedge clk) begin
        if (format_s) begin
            result[63:31] <= {32'hffffffff, negative};
            result[30:0] <= zero ? '0 : {biased[7:0], normalized[56:34]} + 31'(up_s);
            inexact <= |normalized[33:0];
        end
        else begin
            result[63] <= negative;
            result[62:0] <= zero ? '0 : {biased, normalized[56:5]} + 63'(up_d);
            inexact <= |normalized[4:0];
        end
    end
endmodule
