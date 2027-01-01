// Pipelined binary64 arithmetic on rising clk. Start accepts a legal
// instruction, its operands and frm. Complete presents the result, flags
// and destination five edges later for addition and subtraction, seven
// edges later for products and fused operations. The issuer reserves
// that output edge before asserting start. Asynchronous low n_rst drops
// all operations in flight.
// With start and forward_result, complete must be high. Each source
// matching destination takes this edge's result instead of its f input.
module swift_double (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic forward_result,
    input logic [31:0] instruction,
    input logic [2:0] dynamic_mode,
    input logic [63:0] f1,
    input logic [63:0] f2,
    input logic [63:0] f3,
    output logic complete,
    output logic [4:0] destination,
    output logic [63:0] result,
    output logic [4:0] flags
);
    typedef struct packed {
        logic sign;
        logic [10:0] field;
        logic [52:0] fraction;
        logic zero;
        logic infinity;
        logic nan;
        logic signaling;
    } number_t;

    typedef struct packed {
        logic [2:0] mode;
        logic opposite;
        logic zero_sign;
        logic infinite;
        logic inf_sign;
        logic invalid;
        logic nan;
    } controls_t;

    typedef struct packed {
        controls_t control;
        logic [52:0] addend;
        logic exchange;
        logic [6:0] distance;
        logic [11:0] common_field;
        logic first_sign;
    } alignment_t;

    // Subnormals have the scale of exponent field 1 and a clear
    // implicit bit. Leaving them in this form avoids a preshift.
    function automatic number_t unpack_double(input logic [63:0] bits);
        logic [10:0] field;
        number_t value;
        field = bits[62:52];
        value.sign = bits[63];
        value.field = field == 0 ? 11'd1 : field;
        value.fraction = {field != 0, bits[51:0]};
        value.zero = bits[62:0] == '0;
        value.infinity = &field && bits[51:0] == 0;
        value.nan = &field && bits[51:0] != 0;
        value.signaling = value.nan && !bits[51];
        return value;
    endfunction

    logic fused;
    logic sum_only;
    logic mul_only;
    logic [6:0] valid;
    logic [4:0] rd[7];
    logic fast_sum;
    assign fused = !instruction[4];
    assign sum_only = !fused && !instruction[28];
    assign mul_only = !fused && instruction[28];

    // A sum skips two registers in the product tree. Reserving its
    // result edge also reserves its merge into the alignment stage.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            valid <= '0;
            fast_sum <= 1'b0;
        end
        else begin
            valid <= {valid[5:2], valid[1] || (start && sum_only), valid[0], start && !sum_only};
            fast_sum <= start && sum_only;
        end
    end
    always_ff @(posedge clk) begin
        rd[0] <= instruction[11:7];
        for (int i = 1; i < 7; i++) begin
            rd[i] <= rd[i-1];
        end
        if (start && sum_only) begin
            rd[2] <= instruction[11:7];
        end
    end
    assign complete = valid[6];
    assign destination = rd[6];

    number_t a;
    number_t b;
    number_t c;
    logic [2:0] mode;
    logic negate;
    logic subtract;
    logic product_only;
    logic [63:0] addend_bits;
    number_t returning;
    logic replace_a;
    logic replace_b;
    logic replace_c;

    assign addend_bits = fused ? f3 : f2;
    assign replace_a = forward_result && instruction[19:15] == destination;
    assign replace_b = forward_result && !sum_only && instruction[24:20] == destination;
    assign replace_c = forward_result && !mul_only &&
        (fused ? instruction[31:27] : instruction[24:20]) == destination;

    // Addition uses a unit multiplier. Multiplication takes an addend
    // of signed zero so the sign of a zero product survives.
    always_ff @(posedge clk) begin
        a <= replace_a ? returning : unpack_double(f1);
        b <= replace_b ? returning : unpack_double(sum_only ? 64'h3ff0_0000_0000_0000 : f2);
        c <= replace_c ? returning : unpack_double(mul_only ? 64'b0 : addend_bits);
        mode <= instruction[14:12] == 7 ? dynamic_mode : instruction[14:12];
        negate <= fused && instruction[3];
        subtract <= fused ? instruction[2] : instruction[27];
        product_only <= mul_only;
    end

    logic product_sign;
    logic addend_sign;
    logic product_infinite;
    logic invalid;
    assign product_sign = a.sign ^ b.sign ^ negate;
    assign addend_sign = product_only ? product_sign : c.sign ^ subtract;
    assign product_infinite = (a.infinity && !b.nan) || (b.infinity && !a.nan);
    assign invalid = a.signaling || b.signaling || c.signaling ||
        (a.infinity && b.zero) || (b.infinity && a.zero) ||
        (product_infinite && c.infinity && product_sign != addend_sign);

    // Keep the exponent biased by 1023 until rounding. A zero product
    // defers to the addend. The addend field supplies a floor of 1 even
    // when both factors in a product are subnormal.
    logic signed [12:0] product_field;
    logic signed [12:0] addend_field;
    logic signed [12:0] difference;
    logic [12:0] distance;
    alignment_t input_fields;
    alignment_t fields[1:3];
    controls_t control[4:6];

    assign product_field = a.zero || b.zero ? 13'sd0 :
        $signed({2'b0, a.field}) + $signed({2'b0, b.field}) - 13'sd1023;
    assign addend_field = $signed({2'b0, c.field});
    assign difference = product_field - addend_field;
    assign distance = difference[12] ? $unsigned(-difference) : $unsigned(difference);

    always_comb begin
        input_fields.addend = c.fraction;
        input_fields.exchange = difference[12];
        input_fields.first_sign = difference[12] ? addend_sign : product_sign;
        input_fields.distance = |distance[12:7] ? '1 : distance[6:0];
        input_fields.common_field = difference[12] ? addend_field[11:0] : product_field[11:0];
        input_fields.control.mode = mode;
        input_fields.control.opposite = product_sign != addend_sign;
        input_fields.control.zero_sign = product_sign == addend_sign ? product_sign : mode == 2;
        input_fields.control.infinite = product_infinite || c.infinity;
        input_fields.control.inf_sign = product_infinite ? product_sign : addend_sign;
        input_fields.control.invalid = invalid;
        input_fields.control.nan = invalid || a.nan || b.nan || c.nan;
    end
    always_ff @(posedge clk) begin
        fields[1] <= input_fields;
        fields[2] <= fields[1];
        fields[3] <= fast_sum ? input_fields : fields[2];
        control[4] <= fields[3].control;
        for (int i = 5; i < 7; i++) begin
            control[i] <= control[i-1];
        end
    end

    // Four radix-2^17 digits fit the positive range of a signed
    // DSP multiplier. Even and odd columns separately have disjoint
    // bits, so a single carry chain sums each 53-by-17 row.
    logic [67:0] significand_a;
    logic [67:0] significand_b;
    logic [69:0] product_row[4];
    logic [105:0] product;
    assign significand_a = {15'b0, a.fraction};
    assign significand_b = {15'b0, b.fraction};
    for (genvar i = 0; i < 4; i++) begin : rows
        logic [33:0] partial[4];
        for (genvar j = 0; j < 4; j++) begin : columns
            always_ff @(posedge clk) begin
                partial[j] <= significand_a[17*j+:17] * significand_b[17*i+:17];
            end
        end
        always_ff @(posedge clk) begin
            product_row[i] <= {2'b0, partial[2], partial[0]} +
                {partial[3][18:0], partial[1], 17'b0};
        end
    end

    // Compress the four rows before propagating any carry. Only two
    // multiplier bits remain in the fourth digit, so that row occupies
    // 55 bits starting at bit 51.
    typedef logic [105:0] product_t;
    product_t row[4];
    product_t partial_sum;
    product_t partial_carry;
    product_t final_sum;
    product_t final_carry;

    function automatic product_t carries(input product_t x, input product_t y, input product_t z);
        return ((x & y) | (y & z) | (x & z)) << 1;
    endfunction

    assign row[0] = {36'b0, product_row[0]};
    assign row[1] = {19'b0, product_row[1], 17'b0};
    assign row[2] = {2'b0, product_row[2], 34'b0};
    assign row[3] = {product_row[3][54:0], 51'b0};
    assign partial_sum = row[0] ^ row[1] ^ row[2];
    assign partial_carry = carries(row[0], row[1], row[2]);
    assign final_sum = partial_sum ^ partial_carry ^ row[3];
    assign final_carry = carries(partial_sum, partial_carry, row[3]);

    always_ff @(posedge clk) begin
        if (fast_sum) begin
            product <= {1'b0, a.fraction, 52'b0};
        end
        else begin
            product <= final_sum + final_carry;
        end
    end

    // Bit 109 is the units place. A normal times even the smallest
    // subnormal leads at bit 57 or higher. Keeping five low places
    // below the product protects rounding through cancellation.
    function automatic logic [110:0] align(input logic [110:0] value, input logic [6:0] amount);
        logic [237:0] moved;
        moved = {value, 127'b0} >> amount;
        return {moved[237:128], |moved[127:0]};
    endfunction

    logic [110:0] term_p;
    logic [110:0] term_c;
    logic [110:0] main_term;
    logic [110:0] shifted;
    logic main_sign;
    logic [11:0] aligned_field;
    assign term_p = {product, 5'b0};
    assign term_c = {1'b0, fields[3].addend, 57'b0};
    always_ff @(posedge clk) begin
        main_term <= fields[3].exchange ? term_c : term_p;
        shifted <= align(fields[3].exchange ? term_p : term_c, fields[3].distance);
        main_sign <= fields[3].first_sign;
        aligned_field <= fields[3].common_field;
    end

    // Exponents alone cannot order the magnitudes of the aligned
    // terms. The borrow selects the sign and the positive difference.
    logic [112:0] sum;
    logic [111:0] reverse;
    logic [111:0] total;
    logic negative;
    logic [11:0] sum_field;
    logic [111:0] limit_bit;
    assign sum = {2'b0, main_term} + ({2'b0, shifted} ^ {113{control[4].opposite}}) +
        113'(control[4].opposite);
    assign reverse = {1'b0, shifted} - {1'b0, main_term};
    always_ff @(posedge clk) begin
        total <= sum[112] ? reverse : sum[111:0];
        negative <= main_sign ^ sum[112];
        sum_field <= aligned_field;
        // Bit 109 is the units place. Two carry positions permit a
        // shift of at most aligned_field + 1 before reaching the
        // minimum exponent. The marker falls off the right end if
        // even the lowest product bit normalizes above that limit.
        limit_bit <= {1'b1, 111'b0} >> (aligned_field + 1'b1);
    end

    // Select the first nonempty byte and count within it in parallel.
    function automatic logic [6:0] leading(input logic [111:0] value);
        logic [6:0] count;
        logic [2:0] within_byte;
        count = 0;
        for (int group = 0; group < 14; group++) begin
            within_byte = 0;
            for (int offset = 0; offset < 8; offset++) begin
                if (value[group*8 + offset]) begin
                    within_byte = 3'(7 - offset);
                end
            end
            if (|value[group*8 +: 8]) begin
                count = {4'(13 - group), within_byte};
            end
        end
        return count;
    endfunction

    logic [6:0] zeros;
    logic [1:0] fine;
    logic [111:0] partial;
    logic [111:0] fraction;
    logic signed [12:0] exponent;
    logic sign;
    logic zero;

    // Including the marker in the search caps the shift without a
    // comparison after the count. Only the unmodified magnitude
    // enters the shifter and zero test. Finish the low two bits of
    // the shift during rounding.
    assign zeros = leading(total | limit_bit);
    always_ff @(posedge clk) begin
        partial <= total << {zeros[6:2], 2'b00};
        fine <= zeros[1:0];
        // The two carry positions offset the exponent bias of 1023.
        exponent <= 13'(sum_field) - 13'(zeros) - 13'd1021;
        sign <= negative;
        zero <= total == 0;
    end
    assign fraction = partial << fine;

    // If a subnormal rounds up even at full precision, the unbounded
    // result is normal. Its guard sits one bit below the subnormal guard.
    logic nearest;
    logic away;
    logic promotes;
    logic tiny;
    logic [63:0] rounded;
    logic [4:0] rounded_flags;
    assign nearest = control[6].mode == 0 || control[6].mode == 4;
    assign away = (control[6].mode == 2 && sign) || (control[6].mode == 3 && !sign);
    assign promotes = &fraction[110:58] && ((nearest && fraction[57]) || (away && |fraction[57:0]));
    assign tiny = !fraction[111] && !promotes;

    logic rounds_zero;
    logic rounds_infinite;
    logic implicit_bit;
    swift_fp_round rounder (
        .wide(1'b1), .mode(control[6].mode), .sign(sign), .exponent(exponent),
        .magnitude({fraction[111:57], |fraction[56:0]}), .tiny(tiny), .result(rounded), .flags(rounded_flags),
        .rounds_zero(rounds_zero), .rounds_infinite(rounds_infinite), .implicit_bit(implicit_bit)
    );

    always_comb begin
        result = rounded;
        flags = rounded_flags;
        if (control[6].nan) begin
            result = 64'h7ff8_0000_0000_0000;
            flags = {control[6].invalid, 4'b0};
        end
        else if (control[6].infinite) begin
            result = {control[6].inf_sign, 63'h7ff0_0000_0000_0000};
            flags = '0;
        end
        else if (zero) begin
            result = {control[6].zero_sign, 63'b0};
            flags = '0;
        end
    end

    // An exact cancellation overrides the exponent of the normalized
    // path. Every arithmetic NaN is quiet, including an invalid result.
    assign returning.sign = result[63];
    assign returning.nan = control[6].nan;
    assign returning.signaling = 1'b0;
    assign returning.infinity = !control[6].nan && (control[6].infinite || (!zero && rounds_infinite));
    assign returning.zero = !control[6].nan && !control[6].infinite && (zero || rounds_zero);
    assign returning.fraction = {implicit_bit && !zero, result[51:0]};
    assign returning.field = implicit_bit && !zero ? result[62:52] : 11'd1;
endmodule
