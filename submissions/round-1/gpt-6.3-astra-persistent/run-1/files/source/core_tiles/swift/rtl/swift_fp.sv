// Floating-point legality checks and blocking operations. Illegal describes
// candidate, the OP-FP or fused word in execute. The independent request
// port uses instruction in memory. Assert request only for words outside the
// add, subtract, multiply and fused pipelines. Hold instruction and
// operands from request through the rising clk edge with ready.
// Moves, comparisons and sign injection complete on the first edge.
// An illegal request also completes. Discard its result and flags.
// The integer result occupies result[31:0]. Single-precision results
// are NaN-boxed. Flags accrue only when the caller commits the operation.
// Active-low asynchronous n_rst cancels any instruction in flight.
module swift_fp (
    input logic clk,
    input logic n_rst,
    input logic request,
    input logic [31:0] candidate,
    input logic [31:0] instruction,
    input logic [2:0] dynamic_mode,
    input logic [31:0] integer_source,
    input logic [63:0] f1,
    input logic [63:0] f2,
    output logic illegal,
    output logic ready,
    output logic [63:0] result,
    output logic [4:0] flags
);
    // OP-FP funct5 values. MADD groups the four fused opcodes with
    // independent product and addend signs.
    typedef enum logic [4:0] {
        ADD = 0, SUB = 1, MUL = 2, DIV = 3,
        SIGN = 4, MINMAX = 5, CONVERT = 8, SQRT = 11,
        COMPARE = 20, TO_INT = 24, FROM_INT = 26,
        MOVE_OUT = 28, MOVE_IN = 30, MADD = 31
    } function_t;
    typedef logic signed [12:0] exponent_t;
    typedef logic [52:0] fraction_t;
    typedef logic [109:0] extended_t;
    typedef struct packed {
        logic sign;
        exponent_t exponent;
        fraction_t fraction;
        logic zero;
        logic subnormal;
        logic infinite;
        logic nan;
        logic signaling;
    } number_t;

    localparam logic [63:0] SINGLE_NAN = 64'hffff_ffff_7fc0_0000;
    localparam logic [63:0] DOUBLE_NAN = 64'h7ff8_0000_0000_0000;
    localparam logic [4:0] INVALID = 5'b10000;
    localparam logic [4:0] DIVIDE_ZERO = 5'b01000;

    function_t operation;
    logic wide;
    logic [2:0] mode;
    logic [2:0] variant;
    logic unsigned_int;
    logic fused;
    logic single_source;
    logic [63:0] bits_a;
    logic [63:0] bits_b;
    logic [63:0] raw_a;
    logic [63:0] raw_b;
    number_t a;
    number_t b;

    assign wide = instruction[25];
    assign variant = instruction[14:12];
    assign unsigned_int = instruction[20];
    assign mode = variant == 7 ? dynamic_mode : variant;
    assign fused = !instruction[4];
    assign operation = fused ? MADD : function_t'(instruction[31:27]);
    assign single_source = operation == CONVERT ? wide : !wide;

    // A dynamic rounding mode is legal only if frm selects a defined mode.
    // Format changes name the source format in rs2.
    function automatic logic invalid_encoding(input logic [31:0] bits);
        function_t kind;
        logic [2:0] field;
        logic [2:0] effective;
        logic is_fused;
        logic bad;

        field = bits[14:12];
        effective = field == 7 ? dynamic_mode : field;
        is_fused = !bits[4];
        kind = is_fused ? MADD : function_t'(bits[31:27]);
        bad = bits[26];
        case (kind)
            ADD, SUB, MUL, DIV: begin
                bad |= effective > 4;
            end

            MADD: begin
                bad |= !is_fused || effective > 4;
            end

            SIGN, COMPARE: begin
                bad |= field > 2;
            end

            MINMAX: begin
                bad |= field > 1;
            end

            CONVERT: begin
                bad |= bits[24:20] != {4'b0, !bits[25]} || effective > 4;
            end

            SQRT: begin
                bad |= bits[24:20] != 0 || effective > 4;
            end

            TO_INT, FROM_INT: begin
                bad |= bits[24:21] != 0 || effective > 4;
            end

            MOVE_OUT: begin
                bad |= bits[24:20] != 0 || field > 1 || (bits[25] && field == 0);
            end

            MOVE_IN: begin
                bad |= bits[24:20] != 0 || field != 0 || bits[25];
            end

            default: begin
                bad = 1'b1;
            end
        endcase
        return bad;
    endfunction

    assign illegal = invalid_encoding(candidate);

    function automatic logic [63:0] unbox(input logic [63:0] bits, input logic single_precision);
        return single_precision && !(&bits[63:32]) ? SINGLE_NAN : bits;
    endfunction
    assign bits_a = unbox(f1, single_source);
    assign bits_b = unbox(f2, !wide);

    // MIN and MAX choose between the two unboxed words after CLASSIFY
    // has both operands available in registers.
    always_ff @(posedge clk) begin
        raw_a <= bits_a;
        raw_b <= bits_b;
    end

    // Both formats share a binary point immediately below bit 52. The
    // minimum exponent applies to both subnormals and the first normal bin.
    function automatic number_t unpack_fp(input logic [63:0] bits, input logic fp64);
        number_t n;
        logic [10:0] field;
        logic special;
        logic nonzero;
        field = fp64 ? bits[62:52] : {3'b0, bits[30:23]};
        special = fp64 ? &field : &field[7:0];
        n.sign = fp64 ? bits[63] : bits[31];
        n.fraction = {field != 0, fp64 ? bits[51:0] : {bits[22:0], 29'b0}};
        nonzero = |n.fraction[51:0];
        n.zero = field == 0 && !nonzero;
        n.subnormal = field == 0 && nonzero;
        n.infinite = special && !nonzero;
        n.nan = special && nonzero;
        n.signaling = n.nan && !n.fraction[51];
        n.exponent = (field == 0 ? 13'sd1 : exponent_t'(field)) - (fp64 ? 13'sd1023 : 13'sd127);
        return n;
    endfunction

    function automatic number_t unpack_integer(input logic [31:0] bits, input logic as_unsigned);
        number_t n;
        logic [31:0] magnitude;
        n = '0;
        n.sign = bits[31] && !as_unsigned;
        magnitude = n.sign ? -bits : bits;
        n.fraction = {magnitude, 21'b0};
        n.exponent = 31;
        n.zero = bits == 0;
        return n;
    endfunction

    function automatic logic [9:0] classify(input number_t n);
        logic ordinary;
        ordinary = !n.infinite && !n.nan && !n.zero && !n.subnormal;
        return {n.nan && !n.signaling, n.signaling, n.infinite && !n.sign, ordinary && !n.sign,
            n.subnormal && !n.sign, n.zero && !n.sign, n.zero && n.sign,
            n.subnormal && n.sign, ordinary && n.sign, n.infinite && n.sign};
    endfunction

    // Compare magnitudes on the original encoding. Signed zeros compare
    // equal, but minimum prefers -0 and maximum prefers +0.
    logic [62:0] key_a;
    logic [62:0] key_b;
    logic less;
    logic choose_a;
    logic first_sign;
    logic second_sign;
    logic selected_sign;
    logic [63:0] canonical;
    logic [63:0] special_value;
    logic [4:0] special_flags;
    logic special;
    logic arithmetic_nan;
    logic arithmetic_signaling;

    assign key_a = wide ? raw_a[62:0] : {32'b0, raw_a[30:0]};
    assign key_b = wide ? raw_b[62:0] : {32'b0, raw_b[30:0]};
    // Signed zero ties favor -0 for MIN and +0 for MAX. A tie
    // between words of the same sign can take either copy.
    assign less = a.sign ^ ((a.sign == b.sign) && key_a < key_b);
    assign choose_a = b.nan || (!a.nan && (less ^ variant[0]));

    // FEQ, FLT and FLE use the raw words. On an ordered pair of
    // singles both upper halves are all ones. Equal signs therefore
    // let both formats share the same unsigned magnitude comparison.
    // An unboxed operand contributes a quiet NaN.
    function automatic logic [1:0] nan_kind(input logic [63:0] bits);
        logic boxed;
        logic single_nan;
        logic double_nan;
        boxed = &bits[63:32];
        single_nan = &bits[30:23] && |bits[22:0];
        double_nan = &bits[62:52] && |bits[51:0];
        if (wide) begin
            return {double_nan && !bits[51], double_nan};
        end
        return {boxed && single_nan && !bits[22], !boxed || single_nan};
    endfunction

    logic signaling;
    logic unordered;
    logic high_less;
    logic high_equal;
    logic low_less;
    logic same_sign;
    logic left_negative;
    logic both_zero;
    logic equal_value;
    logic ordered_less;
    logic relation;
    assign {signaling, unordered} = nan_kind(f1) | nan_kind(f2);
    assign high_less = f1[63:32] < f2[63:32];
    assign high_equal = f1[63:32] == f2[63:32];
    assign low_less = f1[31:0] < f2[31:0];
    assign same_sign = wide ? f1[63] == f2[63] : f1[31] == f2[31];
    assign left_negative = wide ? f1[63] : f1[31];
    assign both_zero = (f1[30:0] | f2[30:0]) == 0 && (!wide || (f1[62:31] | f2[62:31]) == 0);
    assign equal_value = both_zero || f1 == f2;
    assign ordered_less = left_negative ^ (same_sign && (high_less || (high_equal && low_less)));
    assign relation = variant[1] ? equal_value : (equal_value ? !variant[0] : ordered_less);
    assign first_sign = wide ? bits_a[63] : bits_a[31];
    assign second_sign = wide ? bits_b[63] : bits_b[31];
    assign selected_sign = variant[1] ? first_sign ^ second_sign : second_sign ^ variant[0];
    assign canonical = wide ? DOUBLE_NAN : SINGLE_NAN;
    assign arithmetic_nan = a.nan || (operation == DIV && b.nan);
    assign arithmetic_signaling = a.signaling || (operation == DIV && b.signaling);

    function automatic logic [63:0] infinity(input logic negative);
        return wide ? {negative, 63'h7ff0_0000_0000_0000} : {32'hffff_ffff, negative, 31'h7f80_0000};
    endfunction

    function automatic logic [63:0] zero_value(input logic negative);
        return wide ? {negative, 63'b0} : {32'hffff_ffff, negative, 31'b0};
    endfunction

    // Floating NaNs take priority over divide and root edge cases.
    // Integer conversion applies its own saturation and invalid rules.
    always_comb begin
        special = 1'b1;
        special_flags = '0;
        special_value = canonical;
        case (operation)
            MOVE_OUT: begin
                special_value = {54'b0, classify(a)}; // FCLASS
            end

            MINMAX: begin
                special_flags[4] = a.signaling || b.signaling;
                if (!(a.nan && b.nan)) begin
                    special_value = choose_a ? raw_a : raw_b;
                end
            end

            TO_INT: begin
                special = 1'b0;
            end

            default: begin
                if (arithmetic_nan) begin
                    special_flags[4] = arithmetic_signaling;
                end
                else if (operation == DIV) begin
                    if ((a.infinite && b.infinite) || (a.zero && b.zero)) begin
                        special_flags = INVALID;
                    end
                    else if (a.infinite || b.zero) begin
                        special_value = infinity(a.sign ^ b.sign);
                        special_flags = a.infinite ? '0 : DIVIDE_ZERO;
                    end
                    else if (a.zero || b.infinite) begin
                        special_value = zero_value(a.sign ^ b.sign);
                    end
                    else begin
                        special = 1'b0;
                    end
                end
                else if (operation == SQRT && a.sign && !a.zero) begin
                    special_flags = INVALID;
                end
                else if (a.infinite) begin
                    special_value = infinity(a.sign);
                end
                else if (a.zero) begin
                    special_value = zero_value(a.sign);
                end
                else begin
                    special = 1'b0;
                end
            end
        endcase
    end

    // Count in groups of eight so that one priority chain covers the
    // nonempty groups and the other covers bits within a byte.
    function automatic logic [2:0] first_bit(input logic [7:0] bits);
        logic [2:0] position;
        position = 0;
        for (int i = 0; i < 8; i++) begin
            if (bits[i]) begin
                position = 3'(7-i);
            end
        end
        return position;
    endfunction

    function automatic logic [5:0] leading(input fraction_t value);
        logic [55:0] padded;
        logic [5:0] count;
        padded = {value, 3'b0};
        count = 0;
        for (int i = 0; i < 7; i++) begin
            if (|padded[8*i+:8]) begin
                count = {3'(6-i), first_bit(padded[8*i+:8])};
            end
        end
        return count;
    endfunction

    function automatic number_t normalized(input number_t n, input logic [5:0] distance);
        number_t shifted;
        shifted = n;
        shifted.fraction = n.fraction << distance;
        shifted.exponent = n.exponent - exponent_t'(distance);
        shifted.subnormal = 1'b0;
        return shifted;
    endfunction

    // Jam discards into the least significant bit, preserving whether the
    // exact magnitude lies above or below a rounding boundary.
    function automatic logic [55:0] shift_right(input logic [55:0] source, input logic [5:0] distance);
        logic [55:0] shifted;
        logic [55:0] discarded;
        shifted = source >> distance;
        discarded = source & ~({56{1'b1}} << distance);
        shifted[0] |= |discarded;
        return shifted;
    endfunction

    logic [5:0] distance_a;
    logic [5:0] distance_b;
    logic needs_shift;
    assign needs_shift = a.subnormal || (operation == DIV && b.subnormal);

    // Both recurrences start with a normalized leading one. Each
    // step selects the largest of three trial subtractions that fits.
    // For a dividend remainder R the next digit k leaves 4R - k*b.
    // For a partial root r, bringing down four bits and appending k
    // removes (4r + k)^2 - (4r)^2 = 8kr + k^2.
    logic [54:0] digits;
    logic [55:0] remainder;
    extended_t radicand;
    extended_t scaled_input;
    logic [4:0] iterations;
    logic [57:0] incoming;
    logic [57:0] trial_one;
    logic [57:0] trial_two;
    logic [57:0] trial_three;
    logic [58:0] first_diff;
    logic [58:0] second_diff;
    logic [58:0] third_diff;
    logic [53:0] numerator;
    logic below;
    logic sticky;
    logic [1:0] digit;
    logic [55:0] residual;
    logic [56:0] factor;
    logic [56:0] next_factor;
    logic [54:0] lower;
    logic [54:0] upper;

    assign below = a.fraction < b.fraction;
    assign numerator = below ? {a.fraction, 1'b0} : {1'b0, a.fraction};
    assign scaled_input = {1'b0, a.fraction, 56'b0} << a.exponent[0];
    assign sticky = |remainder || (operation == SQRT && |radicand);

    // Before the last step r has at most 53 bits. Factor holds 3b
    // for division or 3r + 1 for square root, so the third trial
    // needs only wiring. Compute both possible carries in parallel.
    assign incoming = operation == DIV ? {3'b0, remainder[52:0], 2'b0} : {remainder[53:0], radicand[109:106]};
    assign trial_one = operation == DIV ? {5'b0, b.fraction} : {2'b0, digits[52:0], 3'b001};
    assign trial_two = operation == DIV ? {4'b0, b.fraction, 1'b0} : {1'b0, digits[52:0], 4'b0100};
    assign trial_three = operation == DIV ? {1'b0, factor} : {factor[54:0], 3'b001};
    assign first_diff = {1'b0, incoming} - {1'b0, trial_one};
    assign second_diff = {1'b0, incoming} - {1'b0, trial_two};
    assign third_diff = {1'b0, incoming} - {1'b0, trial_three};
    assign lower = factor[54:0] - 1'b1;
    assign upper = factor[54:0] + 1'b1;

    // For square root the next factor is 4*factor + 3k - 3.
    always_comb begin
        if (!third_diff[58]) begin
            digit = 3;
            residual = third_diff[55:0];
            next_factor = {upper, 2'b10};
        end
        else if (!second_diff[58]) begin
            digit = 2;
            residual = second_diff[55:0];
            next_factor = {factor[54:0], 2'b11};
        end
        else if (!first_diff[58]) begin
            digit = 1;
            residual = first_diff[55:0];
            next_factor = {factor[54:0], 2'b00};
        end
        else begin
            digit = 0;
            residual = incoming[55:0];
            next_factor = {lower, 2'b01};
        end
    end

    // For conversions to integer, put the units digit at bit 3. Apply the
    // rounding mode before checking the signed or unsigned range. A small
    // negative number can round to an unsigned zero without invalid.
    logic [55:0] fixed_point;
    logic [5:0] fixed_shift;
    logic discarded_bits;
    logic round_integer;
    logic [31:0] truncated;
    logic unsigned_result;
    logic [2:0] rounding;
    logic range_limit;
    logic out_of_range;
    logic [31:0] integer_limit;
    logic [31:0] integer_value;
    // All conversions pass through CLASSIFY. Capture their rounding
    // controls before the final carry chains and the core result mux.
    always_ff @(posedge clk) begin
        rounding <= mode;
        unsigned_result <= unsigned_int;
    end
    assign fixed_shift = a.exponent < -13'sd3 ? 6'd56 : 6'(13'sd52 - a.exponent);
    assign discarded_bits = |fixed_point[2:0];
    assign truncated = fixed_point[34:3];
    assign round_integer = (rounding == 0 && fixed_point[2] && (truncated[0] || |fixed_point[1:0])) ||
        (rounding == 4 && fixed_point[2]) || (rounding == 3 && !a.sign && discarded_bits) ||
        (rounding == 2 && a.sign && discarded_bits);

    // Only the boundary value can overflow on a rounding increment.
    // Test the truncated magnitude in parallel with forming the result.
    always_comb begin
        if (unsigned_result) begin
            range_limit = a.sign ? |truncated || round_integer : &truncated && round_integer;
        end
        else if (a.sign) begin
            range_limit = truncated[31] && (|truncated[30:0] || round_integer);
        end
        else begin
            range_limit = truncated[31] || (&truncated[30:0] && round_integer);
        end
    end
    assign out_of_range = a.nan || a.infinite || a.exponent > 31 || range_limit;
    assign integer_limit = a.sign && !a.nan ? (unsigned_result ? 32'b0 : 32'h8000_0000) :
        (unsigned_result ? 32'hffff_ffff : 32'h7fff_ffff);
    // Fold two's-complement negation into the rounding increment.
    assign integer_value = (truncated ^ {32{a.sign}}) + {31'b0, a.sign ^ round_integer};

    // A number half a bin below the minimum exponent can round into
    // the normal range before the exponent bound is imposed. Test that
    // carry for tininess independently of the packed subnormal result.
    logic sign;
    exponent_t exponent;
    exponent_t minimum;
    logic [55:0] magnitude;
    logic [5:0] denormal_shift;
    logic pre_carry;
    logic tiny;
    logic [63:0] rounded;
    logic [4:0] rounded_flags;
    assign minimum = wide ? -13'sd1022 : -13'sd126;
    assign denormal_shift = exponent < minimum - 13'sd55 ? 6'd56 : 6'(minimum - exponent);
    assign pre_carry = (wide ? &magnitude[55:3] : &magnitude[55:32]) &&
        (((rounding == 0 || rounding == 4) && (wide ? magnitude[2] : magnitude[31])) ||
         (((rounding == 2 && sign) || (rounding == 3 && !sign)) &&
            (wide ? |magnitude[2:0] : |magnitude[31:0])));
    logic rounds_zero;
    logic rounds_infinite;
    logic implicit_bit;
    swift_fp_round rounder (
        .wide(wide), .mode(rounding), .sign(sign), .exponent(exponent),
        .magnitude(magnitude), .tiny(tiny), .result(rounded), .flags(rounded_flags),
        .rounds_zero(rounds_zero), .rounds_infinite(rounds_infinite), .implicit_bit(implicit_bit)
    );

    // CLASSIFY handles MIN/MAX, FCLASS and exceptional operands. NORMALIZE
    // puts the leading bit of a nonzero integer or subnormal in place for
    // conversion. DIV and SQRT normalize subnormal inputs in SHIFT_INPUTS
    // and iterate to the round bit. PACK rounds once for all finite results.
    typedef enum logic [3:0] {
        IDLE, CLASSIFY, SHIFT_INPUTS, START, NORMALIZE, DIGIT, RESIDUE, BOUND, PACK, INTEGER, DONE
    } state_t;
    state_t state;
    logic canceled;
    logic direct;
    logic classified;
    logic [63:0] exceptional_value;
    logic [4:0] exceptional_flags;

    // Finish at the edge where the value enters the core's response
    // stage. DONE returns a saved exceptional result or an illegal encoding.
    assign direct = operation inside {SIGN, MOVE_IN, COMPARE} || (operation == MOVE_OUT && variant == 0);
    assign classified = operation inside {MINMAX, MOVE_OUT};
    assign ready = !canceled && (state inside {DONE, PACK, INTEGER} ||
        (state == CLASSIFY && classified) || (state == IDLE && request && direct));
    always_comb begin
        result = exceptional_value;
        flags = exceptional_flags;
        case (state)
            IDLE: begin
                flags = '0;
                if (operation == COMPARE) begin
                    flags[4] = signaling || (!variant[1] && unordered);
                    result = {63'b0, !unordered && relation};
                end
                else if (operation == SIGN) begin
                    result = wide ? {selected_sign, bits_a[62:0]} :
                        {32'hffff_ffff, selected_sign, bits_a[30:0]};
                end
                else begin
                    // FMV.X.W transfers the raw low bits even for an unboxed input.
                    result = operation == MOVE_IN ? {32'hffff_ffff, integer_source} : {32'b0, f1[31:0]};
                end
            end

            CLASSIFY: begin
                result = special_value;
                flags = special_flags;
            end

            PACK: begin
                result = rounded;
                flags = rounded_flags;
            end

            INTEGER: begin
                result = {32'b0, out_of_range ? integer_limit : integer_value};
                flags = out_of_range ? INVALID : {4'b0, discarded_bits};
            end

            default: begin
            end
        endcase
    end

    // Stretch a reset through the next edge so only the control state
    // needs clearing. The wide datapaths can use synchronous enables.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            canceled <= 1'b1;
        end
        else begin
            canceled <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (canceled) begin
            state <= IDLE;
        end
        else begin
            case (state)
                IDLE: begin
                    // Hold an invalid arithmetic request for one cycle
                    // so the format checks stay off the core stall path.
                    if (request && !direct && invalid_encoding(instruction)) begin
                        state <= DONE;
                    end
                    else if (request && !direct) begin
                        a <= operation == FROM_INT ? unpack_integer(integer_source, unsigned_int) :
                            unpack_fp(bits_a, !single_source);
                        b <= unpack_fp(bits_b, wide);
                        tiny <= 1'b0;
                        state <= CLASSIFY;
                    end
                end

                CLASSIFY: begin
                    if (classified) begin
                        state <= IDLE;
                    end
                    else if (special) begin
                        exceptional_flags <= special_flags;
                        exceptional_value <= special_value;
                        state <= DONE;
                    end
                    else if (operation == TO_INT) begin
                        fixed_point <= shift_right({a.fraction, 3'b0}, fixed_shift);
                        state <= INTEGER;
                    end
                    else if (operation == CONVERT && !a.subnormal) begin
                        // A normal source already has its leading bit
                        // in place. All three rounding bits start clear.
                        magnitude <= {a.fraction, 3'b0};
                        exponent <= a.exponent;
                        sign <= a.sign;
                        state <= a.exponent < minimum ? BOUND : PACK;
                    end
                    else if (operation == CONVERT || operation == FROM_INT) begin
                        distance_a <= leading(a.fraction);
                        state <= NORMALIZE;
                    end
                    else if (needs_shift) begin
                        distance_a <= leading(a.fraction);
                        distance_b <= leading(b.fraction);
                        state <= SHIFT_INPUTS;
                    end
                    else begin
                        state <= START;
                    end
                end

                NORMALIZE: begin
                    magnitude <= {a.fraction << distance_a, 3'b0};
                    exponent <= a.exponent - exponent_t'(distance_a);
                    sign <= a.sign;
                    // Only narrowing a double can go below the minimum.
                    state <= !wide && operation == CONVERT ? BOUND : PACK;
                end

                SHIFT_INPUTS: begin
                    a <= normalized(a, distance_a);
                    b <= normalized(b, distance_b);
                    state <= START;
                end

                START: begin
                    digits <= 1;
                    // Two bits per step give 54 trailing bits for
                    // double and 26 for single, including guard and
                    // round. Single folds one extra bit into sticky.
                    iterations <= wide ? 27 : 13;
                    state <= DIGIT;
                    if (operation == DIV) begin
                        remainder <= {2'b0, numerator} - {3'b0, b.fraction};
                        factor <= {4'b0, b.fraction} + {3'b0, b.fraction, 1'b0};
                        sign <= a.sign ^ b.sign;
                        exponent <= a.exponent - b.exponent - exponent_t'(below);
                        // Dividing by a power of two leaves the
                        // significand intact even for a subnormal input.
                        if (b.fraction[51:0] == 0) begin
                            magnitude <= {a.fraction, 3'b0};
                            state <= BOUND;
                        end
                    end
                    else begin
                        // The scaled radicand is in [1,4). Remove the
                        // square of its leading root bit immediately.
                        remainder <= {54'b0, scaled_input[109:108]} - 1'b1;
                        factor <= 4; // 3r + 1 with r = 1
                        sign <= 0;
                        exponent <= a.exponent >>> 1;
                        radicand <= scaled_input << 2;
                    end
                end

                DIGIT: begin
                    if (operation == SQRT) begin
                        radicand <= radicand << 4;
                        factor <= next_factor;
                    end
                    digits <= {digits[52:0], digit};
                    remainder <= residual;
                    iterations <= iterations - 1'b1;
                    if (iterations == 1) begin
                        state <= RESIDUE;
                    end
                end

                RESIDUE: begin
                    magnitude <= wide ? {digits, sticky} : {digits[26:1], digits[0] || sticky, 29'b0};
                    state <= exponent < minimum ? BOUND : PACK;
                end

                BOUND: begin
                    if (exponent < minimum) begin
                        magnitude <= shift_right(magnitude, denormal_shift);
                        exponent <= minimum;
                        tiny <= exponent < minimum - 1 || !pre_carry;
                    end
                    state <= PACK;
                end

                // PACK, INTEGER and DONE return a final value on this edge.
                default: begin
                    state <= IDLE;
                end
            endcase
        end
    end
endmodule
