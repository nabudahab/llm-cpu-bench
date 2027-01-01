// Pipelined binary32 add, subtract, multiply and fused multiply-add.
// Each rising clk edge with start accepts a legal instruction, its boxed
// operands and current frm. Complete marks the edge four cycles later to
// capture destination, result and flags. For add or subtract, short_add
// selects a three-cycle result. Reserve its completion edge before start
// so an older four-cycle operation cannot use the same write port.
// Asynchronous active-low n_rst cancels every operation in flight.
// Forward_result selects this edge's completion for matching sources.
// Forward_early selects the result due one cycle later. On a start,
// assert at most one and only with complete or early_valid respectively.
// When early_valid is high, early_value equals the next completion's
// low word. Only the completion publishes accrued flags.
module swift_single (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic short_add,
    input logic forward_result,
    input logic forward_early,
    output logic early_valid,
    output logic [31:0] early_value,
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
        logic [7:0] field;
        logic [23:0] fraction;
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

    // Keep the exponent biased by 127 until rounding. Subnormals share
    // exponent field 1 with normals, with zero in the implicit bit.
    function automatic number_t unpack_single(input logic [63:0] operand);
        logic [31:0] bits;
        logic [7:0] field;
        number_t value;
        bits = &operand[63:32] ? operand[31:0] : 32'h7fc0_0000;
        field = bits[30:23];
        value.sign = bits[31];
        value.field = field == 0 ? 8'd1 : field;
        value.fraction = {field != 0, bits[22:0]};
        value.zero = bits[30:0] == '0;
        value.infinity = &field && bits[22:0] == 0;
        value.nan = &field && bits[22:0] != 0;
        value.signaling = value.nan && !bits[22];
        return value;
    endfunction

    logic [3:0] valid;
    logic [4:0] rd[4];
    controls_t control[1:3];
    controls_t incoming;
    logic direct_add; // In the operand registers, bypassing the multiplier.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            valid <= '0;
            direct_add <= 1'b0;
        end
        else begin
            valid <= {valid[2], valid[1] || direct_add, valid[0], start && !short_add};
            direct_add <= start && short_add;
        end
    end
    assign complete = valid[3];
    assign destination = rd[3];

    always_ff @(posedge clk) begin
        rd[0] <= instruction[11:7];
        rd[1] <= rd[0];
        rd[2] <= direct_add ? rd[0] : rd[1];
        rd[3] <= rd[2];
        control[1] <= incoming;
        control[2] <= direct_add ? incoming : control[1];
        control[3] <= control[2];
    end

    // Express add and subtract as a * 1 + c. For multiplication the
    // addend is a zero of the same sign as the product, even for -0.
    logic fused;
    logic sum_only;
    logic mul_only;
    logic [2:0] mode;
    logic [63:0] addend_bits;
    logic negate;
    logic subtract;
    number_t a;
    number_t b;
    number_t c;
    number_t returning;
    number_t early;
    logic use_a;
    logic use_b;
    logic use_c;
    logic replace_a;
    logic replace_b;
    logic replace_c;

    assign fused = !instruction[4];
    assign sum_only = !fused && !instruction[28];
    assign mul_only = !fused && instruction[28];
    assign addend_bits = fused ? f3 : f2;

`ifndef SYNTHESIS
    always @(posedge clk or negedge n_rst) begin
        if (n_rst && direct_add && valid[1]) begin
            $fatal(1, "Single add and product share a completion");
        end
        if (n_rst && start && short_add && !sum_only) begin
            $fatal(1, "Short path requires addition or subtraction");
        end
    end
`endif
    assign replace_a = forward_result && instruction[19:15] == destination;
    assign replace_b = forward_result && !sum_only && instruction[24:20] == destination;
    assign replace_c = forward_result && !mul_only &&
        (fused ? instruction[31:27] : instruction[24:20]) == destination;

    assign use_a = forward_early && instruction[19:15] == rd[2];
    assign use_b = forward_early && !sum_only && instruction[24:20] == rd[2];
    assign use_c = forward_early && !mul_only &&
        (fused ? instruction[31:27] : instruction[24:20]) == rd[2];

    always_ff @(posedge clk) begin
        if (use_a) begin
            a <= early;
        end
        else begin
            a <= replace_a ? returning : unpack_single(f1);
        end
        if (use_b) begin
            b <= early;
        end
        else begin
            b <= replace_b ? returning : unpack_single(sum_only ? 64'hffff_ffff_3f80_0000 : f2);
        end
        if (use_c) begin
            c <= early;
        end
        else begin
            c <= replace_c ? returning : unpack_single(mul_only ? 64'hffff_ffff_0000_0000 : addend_bits);
        end
        mode <= instruction[14:12] == 7 ? dynamic_mode : instruction[14:12];
        negate <= fused && instruction[3];
        subtract <= fused ? instruction[2] : instruction[27];
    end

    // The sign of an exact zero from opposite terms follows round-down.
    // Infinity times zero signals invalid even with a quiet NaN addend.
    logic multiply_only;
    logic product_sign;
    logic addend_sign;
    logic product_infinite;
    logic invalid;
    always_ff @(posedge clk) begin
        multiply_only <= mul_only;
    end
    assign product_sign = a.sign ^ b.sign ^ negate;
    assign addend_sign = multiply_only ? product_sign : c.sign ^ subtract;
    assign product_infinite = (a.infinity && !b.nan) || (b.infinity && !a.nan);
    assign invalid = a.signaling || b.signaling || c.signaling ||
        (a.infinity && b.zero) || (b.infinity && a.zero) ||
        (product_infinite && c.infinity && product_sign != addend_sign);

    assign incoming.mode = mode;
    assign incoming.opposite = product_sign != addend_sign;
    assign incoming.zero_sign = product_sign == addend_sign ? product_sign : mode == 2;
    assign incoming.infinite = product_infinite || c.infinity;
    assign incoming.inf_sign = product_infinite ? product_sign : addend_sign;
    assign incoming.invalid = invalid;
    assign incoming.nan = invalid || a.nan || b.nan || c.nan;

    // A zero product contributes no exponent. With c.field >= 1, the
    // common exponent automatically has a floor at the subnormal scale.
    logic [47:0] product;
    logic [23:0] addend;
    logic signed [9:0] product_field;
    logic signed [9:0] addend_field;
    logic signed [9:0] difference;
    logic [9:0] distance;
    logic [5:0] shift_product;
    logic [5:0] shift_addend;
    logic [5:0] last_product_bit;
    logic [5:0] last_addend_bit;
    logic first_sign;
    logic [8:0] common_field[1:2];

    assign product_field = a.zero || b.zero ? 10'sd0 :
        $signed({2'b0, a.field}) + $signed({2'b0, b.field}) - 10'sd127;
    assign addend_field = $signed({2'b0, c.field});
    assign difference = product_field - addend_field;
    assign distance = difference[9] ? $unsigned(-difference) : $unsigned(difference);

    // The product's trailing zero count is the sum of the input counts.
    // Compute it beside the multiplier so the borrow can start without
    // waiting for a barrel shift and an OR reduction.
    function automatic logic [4:0] trailing(input logic [23:0] value);
        logic [23:0] isolated;
        logic [4:0] count;
        isolated = value & -value;
        count = 0;
        for (int bit_index = 0; bit_index < 24; bit_index++) begin
            count |= {5{isolated[bit_index]}} & 5'(bit_index);
        end
        return count;
    endfunction

    // Bit 51 is the units place. Keep five bits below the product
    // through cancellation. Bit zero collects the tail including any
    // ones shifted out. A shift of 63 leaves just this sticky bit.
    // For a zero term select no shift so its tail stays clear.
    logic [5:0] shift;
    assign shift = |distance[9:6] ? 6'd63 : distance[5:0];
    always_ff @(posedge clk) begin
        product <= a.fraction * b.fraction;
        addend <= c.fraction;
        first_sign <= product_sign;
        shift_product <= difference[9] && !a.zero && !b.zero ? shift : 0;
        shift_addend <= !difference[9] && !c.zero ? shift : 0;
        last_product_bit <= trailing(a.fraction) + trailing(b.fraction) + 6'd5;
        last_addend_bit <= trailing(c.fraction) + 6'd28;
        common_field[1] <= difference[9] ? addend_field[8:0] : product_field[8:0];
    end

    // At most one term shifts. The other has a zero tail, so the
    // magnitude has a nonzero tail exactly when either input does.
    // Subtracting the shifted term borrows one from the integer part
    // if its tail is nonzero. Evaluate both signs in parallel.
    logic [51:0] left;
    logic [51:0] right;
    logic product_tail;
    logic addend_tail;
    logic [53:0] sum;
    logic [52:0] reverse;
    logic [53:0] total;
    logic negative;

    assign left = {product, 4'b0} >> shift_product;
    assign right = {1'b0, addend, 27'b0} >> shift_addend;
    assign product_tail = shift_product >= last_product_bit;
    assign addend_tail = shift_addend >= last_addend_bit;
    assign sum = {2'b0, left} + ({2'b0, right} ^ {54{control[1].opposite}}) +
        54'(control[1].opposite && !addend_tail);
    assign reverse = {1'b0, right} + ~{1'b0, left} + 53'(!product_tail);
    // Addition without a product can align both 24-bit significands
    // in the first stage. A shift up to three places is exact. With a
    // larger exponent gap, subtraction can cancel at most one leading
    // bit, leaving guard and round positions above the discarded tail.
    // Try both directions in parallel with the magnitude comparison.
    logic larger_c;
    logic [7:0] add_exponent;
    logic [7:0] distance_a;
    logic [7:0] distance_c;
    logic [4:0] shift_a;
    logic [4:0] shift_c;
    logic [27:0] unshifted_a;
    logic [27:0] unshifted_c;
    logic [27:0] aligned_a;
    logic [27:0] aligned_c;
    logic lost_a;
    logic lost_c;
    logic [27:0] sum_a;
    logic [27:0] sum_c;
    logic [53:0] add_total;
    assign larger_c = {c.field, c.fraction} > {a.field, a.fraction};
    assign add_exponent = c.field > a.field ? c.field : a.field;
    assign distance_a = c.field - a.field;
    assign distance_c = a.field - c.field;
    assign shift_a = |distance_a[7:5] ? 5'd31 : distance_a[4:0];
    assign shift_c = |distance_c[7:5] ? 5'd31 : distance_c[4:0];
    assign unshifted_a = {1'b0, a.fraction, 3'b0};
    assign unshifted_c = {1'b0, c.fraction, 3'b0};
    assign aligned_a = unshifted_a >> shift_a;
    assign aligned_c = unshifted_c >> shift_c;
    assign lost_a = !a.zero && shift_a > trailing(a.fraction) + 5'd3;
    assign lost_c = !c.zero && shift_c > trailing(c.fraction) + 5'd3;
    assign sum_a = unshifted_a + (aligned_c ^ {28{incoming.opposite}}) +
        28'(incoming.opposite && !lost_c);
    assign sum_c = unshifted_c + (aligned_a ^ {28{incoming.opposite}}) +
        28'(incoming.opposite && !lost_a);
    // Place the hidden bit at position 51, as on the product path.
    assign add_total = larger_c ? {1'b0, sum_c, 24'b0, lost_a} : {1'b0, sum_a, 24'b0, lost_c};
    always_ff @(posedge clk) begin
        if (direct_add) begin
            total <= add_total;
            negative <= larger_c ? addend_sign : product_sign;
            common_field[2] <= {1'b0, add_exponent};
        end
        else begin
            total <= {sum[53] ? reverse : sum[52:0], product_tail || addend_tail};
            negative <= first_sign ^ sum[53];
            common_field[2] <= common_field[1];
        end
    end

    // A normal result with its leading bit in the top nibble can
    // bypass the long normalizer. Its biased exponent is common_field
    // plus two, minus zero to three shifts, plus at most one carry.
    // The interval 2..251 therefore keeps the rounded exponent in
    // 1..254. Other values take the complete normalization path.
    logic middle_range;
    logic [30:0] candidates[4];
    logic [1:0] position;
    logic round_out;
    always_ff @(posedge clk) begin
        if (direct_add) begin
            middle_range <= !incoming.nan && !incoming.infinite && add_exponent >= 2 && add_exponent <= 251;
        end
        else begin
            middle_range <= !control[1].nan && !control[1].infinite &&
                common_field[1] >= 2 && common_field[1] <= 251;
        end
    end
    assign early_valid = valid[2] && middle_range && |total[53:50];
    assign position = {!(|total[53:52]), !total[53] && (total[52] || !total[51])};
    assign round_out = (control[2].mode == 2 && negative) || (control[2].mode == 3 && !negative);

    // For each possible leading position, evaluate rounding and the
    // exponent carry beside the data selection. The bits below the
    // guard include the sticky bit from alignment.
    for (genvar skip = 0; skip < 4; skip++) begin : short_shift
        localparam int LOW = 30 - skip; // 24 significant bits ending at LOW
        logic [22:0] fraction_bits;
        logic guard_bit;
        logic tail;
        logic increment;
        logic [7:0] field;
        logic [7:0] higher;
        logic carry;
        assign fraction_bits = total[LOW +: 23];
        assign guard_bit = total[LOW-1];
        assign tail = |total[LOW-2:0];
        assign increment = (control[2].mode == 0 && guard_bit && (tail || fraction_bits[0])) ||
            (control[2].mode == 4 && guard_bit) || (round_out && (guard_bit || tail));
        assign field = common_field[2][7:0] + 8'(2 - skip);
        assign higher = common_field[2][7:0] + 8'(3 - skip);
        assign carry = increment && &fraction_bits;
        assign candidates[skip] = {carry ? higher : field, increment ? fraction_bits + 1'b1 : fraction_bits};
    end
    assign early_value = {negative, candidates[position]};
    always_comb begin
        early = '0;
        early.sign = negative;
        early.field = early_value[30:23];
        early.fraction = {1'b1, early_value[22:0]};
    end

    // Count the empty high bytes before selecting the first set bit
    // within one byte. Padding the low end preserves the leading count.
    function automatic logic [5:0] leading(input logic [53:0] value);
        logic [55:0] padded;
        logic [5:0] count;
        logic [2:0] within_byte;
        padded = {value, 2'b0};
        count = 0;
        for (int group = 0; group < 7; group++) begin
            within_byte = 0;
            for (int offset = 0; offset < 8; offset++) begin
                if (padded[group*8 + offset]) begin
                    within_byte = 3'(7 - offset);
                end
            end
            if (|padded[group*8 +: 8]) begin
                count = {3'(6 - group), within_byte};
            end
        end
        return count;
    endfunction

    // The highest possible carry sits two bits above the units place.
    // Stop the left shift at biased exponent 1, allowing a gradual result.
    logic [5:0] zeros;
    logic [8:0] allowance;
    logic [3:0] coarse;
    logic [1:0] fine;
    logic [53:0] partial;
    logic [53:0] fraction;
    logic signed [12:0] exponent;
    logic sign;
    logic zero;

    // Move whole nibbles using only the high bits of the count. While
    // this shifter runs, decide the exponent and the last two shift bits.
    // The rounding stage then selects among four aligned inputs.
    assign zeros = leading(total);
    assign allowance = common_field[2] + 1'b1;
    assign coarse = allowance[8:2] < 7'(zeros[5:2]) ? allowance[5:2] : zeros[5:2];
    always_ff @(posedge clk) begin
        partial <= total << {coarse, 2'b00};
        fine <= allowance < 9'(zeros) ? allowance[1:0] : zeros[1:0];
        // The binary point is two carry positions below the top.
        // Subnormal results stay at the minimum exponent of -126.
        exponent <= allowance < 9'(zeros) ? -13'sd126 :
            13'(common_field[2]) - 13'(zeros) - 13'd125;
        sign <= negative;
        zero <= total == 0;
    end
    assign fraction = partial << fine;

    // Test tininess after rounding with unlimited exponent range. A
    // number just below the normal range can round up across the boundary
    // at full precision. Its unbounded guard is one bit lower.
    logic nearest;
    logic away;
    logic promotes;
    logic tiny;
    logic [63:0] rounded;
    logic [4:0] rounded_flags;
    assign nearest = control[3].mode == 0 || control[3].mode == 4;
    assign away = (control[3].mode == 2 && sign) || (control[3].mode == 3 && !sign);
    assign promotes = &fraction[52:29] && ((nearest && fraction[28]) || (away && |fraction[28:0]));
    assign tiny = !fraction[53] && !promotes;

    logic rounds_zero;
    logic rounds_infinite;
    logic implicit_bit;
    swift_fp_round rounder (
        .wide(1'b0), .mode(control[3].mode), .sign(sign), .exponent(exponent),
        .magnitude({fraction, 2'b0}), .tiny(tiny), .result(rounded), .flags(rounded_flags),
        .rounds_zero(rounds_zero), .rounds_infinite(rounds_infinite), .implicit_bit(implicit_bit)
    );

    always_comb begin
        result = rounded;
        flags = rounded_flags;
        if (control[3].nan) begin
            result = 64'hffff_ffff_7fc0_0000;
            flags = {control[3].invalid, 4'b0};
        end
        else if (control[3].infinite) begin
            result = {32'hffff_ffff, control[3].inf_sign, 31'h7f80_0000};
            flags = '0;
        end
        else if (zero) begin
            result = {32'hffff_ffff, control[3].zero_sign, 31'b0};
            flags = '0;
        end
    end

    // An exact cancellation overrides the exponent of the normalized
    // path. Every arithmetic NaN is quiet, including an invalid result.
    assign returning.sign = result[31];
    assign returning.nan = control[3].nan;
    assign returning.signaling = 1'b0;
    assign returning.infinity = !control[3].nan && (control[3].infinite || (!zero && rounds_infinite));
    assign returning.zero = !control[3].nan && !control[3].infinite && (zero || rounds_zero);
    assign returning.fraction = {implicit_bit && !zero, result[22:0]};
    assign returning.field = implicit_bit && !zero ? result[30:23] : 8'd1;
endmodule
