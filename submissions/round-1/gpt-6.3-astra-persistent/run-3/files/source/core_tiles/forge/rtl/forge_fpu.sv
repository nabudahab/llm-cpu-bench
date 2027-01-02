`include "riscv_pkg.vh"
`include "forge_fp_pkg.vh"

// Pipelined RV32F/D execution unit. Issue a legal operation with its
// resolved rounding mode on valid && ready. Comparisons, FMV.X.W and
// FCLASS return on early in the cycle following issue. Conversion to a
// word takes three edges and holds ready low until early. Floating-point
// destinations arrive in order on complete. SHORTCUTS enables extra
// rounding paths for common round-to-nearest-even operations.
// Accept both channels on each rising clk edge, combining their flags
// when both fire. Divide and square root stop issue until
// their significands enter normalization. Asynchronous n_rst empties work.
module forge_fpu #(
    parameter bit SHORTCUTS = 1'b1
) (
    input logic clk,
    input logic n_rst,
    input logic valid,
    output logic ready,
    input riscv_pkg::word_t instruction,
    input logic [2:0] rounding,
    input logic [63:0] operand_a,
    input logic [63:0] operand_b,
    input logic [63:0] operand_c,
    input riscv_pkg::word_t integer_a,
    output logic early,
    output riscv_pkg::word_t early_result,
    output logic [4:0] early_flags,
    output logic complete,
    output riscv_pkg::regidx_t destination,
    output logic [63:0] result,
    output logic [4:0] flags
);
    import riscv_pkg::*;

    // OP-FP funct5 values. Fused instructions use separate major opcodes.
    localparam logic [4:0] FADD = 5'h00;
    localparam logic [4:0] FSUB = 5'h01;
    localparam logic [4:0] FMUL = 5'h02;
    localparam logic [4:0] FDIV = 5'h03;
    localparam logic [4:0] FSGNJ = 5'h04;
    localparam logic [4:0] FMINMAX = 5'h05;
    localparam logic [4:0] CONVERT_FORMAT = 5'h08;
    localparam logic [4:0] FSQRT = 5'h0b;
    localparam logic [4:0] COMPARE = 5'h14;
    localparam logic [4:0] TO_INTEGER = 5'h18;
    localparam logic [4:0] FROM_INTEGER = 5'h1a;
    localparam logic [4:0] MOVE_OR_CLASSIFY = 5'h1c;
    localparam logic [4:0] MOVE_FROM_INTEGER = 5'h1e;
    localparam logic [63:0] NAN_S = 64'hffffffff7fc00000;
    localparam logic [63:0] NAN_D = 64'h7ff8000000000000;

    typedef logic [63:0] fp_t;
    typedef forge_fp_pkg::exponent_t exponent_t;
    typedef forge_fp_pkg::number_t number_t;
    typedef struct packed {
        logic is_single;
        logic [2:0] rm;
        regidx_t rd;
        logic bypass; // special value or an operation without rounding
        fp_t data;
        logic [4:0] flags;
    } info_t;
    typedef struct packed {
        number_t a;
        number_t b;
        number_t c;
        logic [5:0] a_shift;
        logic [5:0] b_shift;
        logic [5:0] c_shift;
        logic divide;
        logic root;
        logic widen; // exact conversion to binary64
        logic narrow; // a single result needs rounding
        info_t info;
    } operands_t;
    typedef struct packed {
        exponent_t exponent; // exponent at bit 107 of the aligned sum
        logic sign_product;
        logic sign_c;
        logic c_larger;
        logic [6:0] distance;
        logic [52:0] fraction_c;
        info_t info;
    } product_t;
    typedef struct packed {
        info_t info;
        exponent_t exponent;
        logic sign_main;
        logic subtract;
    } align_t;

    // Test the box, exponent and fraction in parallel. An unboxed
    // binary32 operand acts as a positive quiet NaN. Its arithmetic
    // payload is immaterial because special values bypass rounding.
    function automatic number_t unpack(input fp_t bits, input logic is_single);
        number_t n;
        logic bad_box;
        logic zero_exponent;
        logic all_ones;
        logic has_fraction;
        logic [51:0] fraction;
        bad_box = is_single && !(&bits[63:32]);
        if (is_single) begin
            n.sign_bit = bits[31] && !bad_box;
            zero_exponent = bits[30:23] == 0;
            all_ones = &bits[30:23];
            has_fraction = |bits[22:0];
            fraction = {bits[22:0], 29'b0};
            n.exponent = zero_exponent ? -13'sd126 : exponent_t'({5'b0, bits[30:23]}) - 13'sd127;
        end
        else begin
            n.sign_bit = bits[63];
            zero_exponent = bits[62:52] == 0;
            all_ones = &bits[62:52];
            has_fraction = |bits[51:0];
            fraction = bits[51:0];
            n.exponent = zero_exponent ? -13'sd1022 : exponent_t'({2'b0, bits[62:52]}) - 13'sd1023;
        end
        n.zero = !bad_box && zero_exponent && !has_fraction;
        n.subnormal = !bad_box && zero_exponent && has_fraction;
        n.infinite = !bad_box && all_ones && !has_fraction;
        n.nan = bad_box || (all_ones && has_fraction);
        n.signaling = !bad_box && all_ones && has_fraction && !fraction[51];
        n.fraction = {!zero_exponent, fraction};
        return n;
    endfunction

    function automatic number_t from_word(input word_t magnitude, input logic negative_value);
        number_t n;
        n = '0;
        n.sign_bit = negative_value;
        n.zero = magnitude == 0;
        n.fraction = {magnitude, 21'b0};
        n.exponent = 31;
        return n;
    endfunction

    function automatic number_t normalize(input number_t n, input logic [5:0] count);
        number_t v;
        v = n;
        v.fraction = n.fraction << count;
        v.exponent = n.exponent - exponent_t'({7'b0, count});
        return v;
    endfunction

    function automatic fp_t infinity(input logic sign_bit, input logic is_single);
        return is_single ? {32'hffffffff, sign_bit, 31'h7f800000} :
            {sign_bit, 63'h7ff0000000000000};
    endfunction

    function automatic fp_t zero_value(input logic sign_bit, input logic is_single);
        return is_single ? {32'hffffffff, sign_bit, 31'b0} : {sign_bit, 63'b0};
    endfunction

    function automatic logic [9:0] classify(input number_t n);
        logic normal;
        normal = !(n.zero || n.subnormal || n.infinite || n.nan);
        return {
            n.nan && !n.signaling, n.signaling,
            n.infinite && !n.sign_bit, normal && !n.sign_bit,
            n.subnormal && !n.sign_bit, n.zero && !n.sign_bit,
            n.zero && n.sign_bit, n.subnormal && n.sign_bit,
            normal && n.sign_bit, n.infinite && n.sign_bit
        };
    endfunction

    logic launch;
    logic launching_division;
    logic busy;
    logic fraction_done;
    logic u_valid;
    word_t u_insn;
    logic [2:0] u_rm;
    fp_t u_a;
    fp_t u_b;
    fp_t u_c;
    word_t u_integer;
    word_t u_magnitude;
    logic u_fused;
    logic u_single;
    logic u_source_single;
    logic [4:0] u_op;
    logic [2:0] u_kind;

    // Reserve the integer response port for a conversion. The busy
    // cycles keep a younger comparison from finishing at the same time.
    logic u_to_word;
    logic pending_word;
    logic word_valid;
    logic immediate;
    word_t converted;
    logic [4:0] conversion_flags;
    assign u_to_word = u_valid && !u_fused && u_op == TO_INTEGER;
    assign ready = !busy && !u_to_word && !pending_word;
    assign launch = valid && ready;
    assign launching_division = instruction[6:0] == 7'h53 && instruction[31:27] inside {FDIV, FSQRT};
    assign u_single = !u_insn[25];
    assign u_op = u_insn[31:27];
    assign u_kind = u_insn[14:12];

    // A divide or root owns the pipeline through its handoff to
    // rounding. Its operands and tag can then be replaced together.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            busy <= 1'b0;
            u_valid <= 1'b0;
            pending_word <= 1'b0;
            word_valid <= 1'b0;
        end
        else begin
            u_valid <= launch;
            pending_word <= u_to_word;
            word_valid <= pending_word;
            if (launch && launching_division) begin
                busy <= 1'b1;
            end
            else if (fraction_done) begin
                busy <= 1'b0;
            end
        end
    end

    always_ff @(posedge clk) begin
        u_fused <= instruction[6:0] != 7'h53;
        u_source_single <= instruction[6:0] == 7'h53 && instruction[31:27] == CONVERT_FORMAT ?
            instruction[25] : !instruction[25];
        u_insn <= instruction;
        u_rm <= rounding;
        u_a <= operand_a;
        u_b <= operand_b;
        u_c <= operand_c;
        u_integer <= integer_a;
        u_magnitude <= integer_a[31] && !instruction[20] ? -integer_a : integer_a;
    end

    logic [30:0] injected_magnitude;
    number_t a;
    number_t b;
    number_t c;
    number_t one;
    number_t signed_zero;
    operands_t arguments;
    operands_t raw;
    operands_t norm;
    logic raw_valid;
    logic norm_valid;

    assign a = unpack(u_a, u_source_single);
    assign b = unpack(u_b, u_single);
    assign c = unpack(u_c, u_single);
    assign injected_magnitude = &u_a[63:32] ? u_a[30:0] : NAN_S[30:0];
    assign one = unpack(64'h3ff0000000000000, 1'b0); // +1.0
    assign signed_zero = unpack(zero_value(a.sign_bit, 1'b0), 1'b0);

    // Map add and conversions to A*1+C. For multiplication and conversions
    // use a zero addend of the product's sign to preserve negative zero.
    always_comb begin
        arguments = '0;
        arguments.a = a;
        arguments.b = one;
        arguments.c = signed_zero;
        arguments.info.rm = u_rm;
        arguments.info.rd = u_insn[11:7];
        arguments.info.is_single = u_single;
        arguments.widen = !u_fused && !u_single && u_op inside {FROM_INTEGER, CONVERT_FORMAT};
        arguments.narrow = !u_fused && u_single && u_op inside {FROM_INTEGER, CONVERT_FORMAT};
        if (u_fused) begin
            arguments.a.sign_bit = a.sign_bit ^ u_insn[3];
            arguments.b = b;
            arguments.c = c;
            arguments.c.sign_bit = c.sign_bit ^ u_insn[2];
        end
        else begin
            case (u_op)
                FADD, FSUB: begin
                    arguments.c = b;
                    arguments.c.sign_bit = b.sign_bit ^ (u_op == FSUB);
                end

                FMUL, FDIV: begin
                    arguments.b = b;
                    arguments.c.sign_bit = a.sign_bit ^ b.sign_bit;
                    arguments.divide = u_op == FDIV;
                end

                FSQRT: begin
                    arguments.root = 1'b1;
                end

                FROM_INTEGER: begin
                    arguments.a = from_word(u_magnitude, u_integer[31] && !u_insn[20]);
                    arguments.c.sign_bit = arguments.a.sign_bit;
                end

                default: begin
                    // Comparisons, bit operations and moves bypass arithmetic.
                end
            endcase
        end
        arguments.a_shift = 6'(forge_fp_pkg::leading({arguments.a.fraction, 59'b0}));
        arguments.b_shift = 6'(forge_fp_pkg::leading({arguments.b.fraction, 59'b0}));
        arguments.c_shift = 6'(forge_fp_pkg::leading({arguments.c.fraction, 59'b0}));
    end

    // Compare the magnitudes directly. Both zeros compare equal, while
    // min/max breaks the tie in favor of negative/positive zero.
    logic negative_a;
    logic negative_b;
    logic smaller;
    logic both_zero;
    logic compare_equal;
    logic compare_less;
    logic any_nan;
    logic either_signaling;
    logic [62:0] abs_a;
    logic [62:0] abs_b;
    logic selected_sign;
    logic choose_a;
    info_t non_arithmetic;
    info_t special;
    // Compare signs directly while classifying the boxes. With matching
    // signs, boxed singles agree in their upper 33 bits. Only two zeros
    // can be equal despite different signs. NaNs override the ordering
    // for both the predicate and min/max.
    assign negative_a = u_single ? u_a[31] : u_a[63];
    assign negative_b = u_single ? u_b[31] : u_b[63];
    assign abs_a = u_a[62:0];
    assign abs_b = u_b[62:0];
    assign smaller = negative_a != negative_b ? negative_a :
        (negative_a ? abs_a > abs_b : abs_a < abs_b);
    assign both_zero = a.zero && b.zero;
    assign compare_equal = !any_nan && u_kind != 1 && (both_zero || u_a == u_b);
    assign compare_less = !any_nan && u_kind != 2 && !both_zero && smaller;
    assign any_nan = a.nan || b.nan;
    assign either_signaling = a.signaling || b.signaling;
    assign choose_a = b.nan || (!a.nan && (smaller ^ u_kind[0]));

    always_comb begin
        case (u_kind)
            3'd0: begin // FSGNJ
                selected_sign = b.sign_bit;
            end

            3'd1: begin // FSGNJN
                selected_sign = !b.sign_bit;
            end

            default: begin // FSGNJX
                selected_sign = a.sign_bit ^ b.sign_bit;
            end
        endcase

        non_arithmetic = arguments.info;
        non_arithmetic.bypass = !u_fused;
        case (u_op)
            FSGNJ: begin
                non_arithmetic.data = u_single ?
                    {32'hffffffff, selected_sign, injected_magnitude} : {selected_sign, u_a[62:0]};
            end

            FMINMAX: begin
                non_arithmetic.flags[4] = either_signaling;
                // If either input is numeric, only a numeric one wins.
                non_arithmetic.data = choose_a ? u_a : u_b;
                if (a.nan && b.nan) begin
                    non_arithmetic.data = u_single ? NAN_S : NAN_D;
                end
            end

            MOVE_FROM_INTEGER: begin
                non_arithmetic.data = {32'hffffffff, u_integer};
            end

            default: begin
                non_arithmetic.bypass = 1'b0;
            end
        endcase
        if (u_fused) begin
            non_arithmetic = arguments.info;
        end
    end

    // The hart holds the integer destination until this response. Keep
    // the long pipeline free to write an older floating-point destination.
    logic direct_response;
    logic two_cycle_response;
    logic two_cycle_usable_next;
    logic two_cycle_op;
    logic [31:0] two_cycle_data;
    logic two_cycle_inexact;
    logic short_usable_next;
    logic next_norm;
    logic convert_now;
    logic [63:0] short_data;
    logic short_inexact;
    logic short_response;
    logic single_usable_next;
    logic [31:0] single_data;
    logic single_inexact;
    logic single_next;
    logic single_response;
    logic [1:0] single_arithmetic;
    logic rapid_usable_next;
    logic rapid_next;
    logic [63:0] rapid_data;
    logic double_add;
    logic rapid_inexact;
    logic rapid_response;
    forge_word word_unit (
        .clk, .operand(a), .unsigned_word(u_insn[20]), .mode(u_rm),
        .result(converted), .flags(conversion_flags)
    );
    assign immediate = u_valid && !u_fused && u_op inside {COMPARE, MOVE_OR_CLASSIFY};
    assign early = immediate || word_valid;
    always_comb begin
        early_result = '0;
        early_flags = '0;
        if (word_valid) begin
            early_result = converted;
            early_flags = conversion_flags;
        end
        else if (u_op == COMPARE) begin
            early_flags[4] = either_signaling || (u_kind != 2 && any_nan);
            // FLE tests both predicates. FLT (1) and FEQ (2) each
            // suppress the other predicate during comparison.
            early_result[0] = compare_less || compare_equal;
        end
        else begin
            // FMV.X.W transports the original bits even when unboxed.
            early_result = u_kind[0] ? word_t'(classify(a)) : u_a[31:0];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            raw_valid <= 1'b0;
            norm_valid <= 1'b0;
        end
        else begin
            raw_valid <= u_valid && !immediate && !u_to_word;
            norm_valid <= next_norm && !convert_now && !rapid_next;
        end
    end

    always_ff @(posedge clk) begin
        raw <= arguments;
        raw.info <= non_arithmetic;
        norm <= raw;
        norm.info <= special;
        norm.a <= normalize(raw.a, raw.a_shift);
        norm.b <= normalize(raw.b, raw.b_shift);
        norm.c <= normalize(raw.c, raw.c_shift);
    end

    if (SHORTCUTS) begin : fast_path
        // Start the fractional multiply and exponent comparison on the
        // issue edge. The unboxed operands follow on the next edge.
        forge_fast fast_unit (
            .clk, .issue_a(operand_a), .issue_b(operand_b), .issue_c(operand_c),
            .issue_single(!instruction[25]), .issue_fused(instruction[6:0] != 7'h53),
            .single_precision(u_single), .multiply(u_fused || u_op == FMUL),
            .a(arguments.a), .b(arguments.b), .c(arguments.c),
            .usable_next(short_usable_next), .result(short_data), .inexact(short_inexact),
            .single_next(single_usable_next), .single_result(single_data), .single_inexact,
            .rapid_next(rapid_usable_next), .rapid_result(rapid_data), .rapid_inexact,
            .two_cycle_next(two_cycle_usable_next), .two_cycle_result(two_cycle_data), .two_cycle_inexact
        );
    end
    else begin : full_fast
        assign short_usable_next = '0;
        assign short_data = '0;
        assign short_inexact = '0;
        assign single_usable_next = '0;
        assign single_data = '0;
        assign single_inexact = '0;
        assign rapid_usable_next = '0;
        assign rapid_data = '0;
        assign rapid_inexact = '0;
        assign two_cycle_usable_next = '0;
        assign two_cycle_data = '0;
        assign two_cycle_inexact = '0;
    end

    // Only binary32 arithmetic has two 24-bit factors on this path.
    // Conversions can supply wider significands even for a single result.
    always_ff @(posedge clk) begin
        double_add <= !u_single && !u_fused && u_op inside {FADD, FSUB};
        single_arithmetic <= {single_arithmetic[0],
            u_single && (u_fused || u_op inside {FADD, FSUB, FMUL})};
    end

    logic invalid_product;
    logic product_inf;
    logic product_sign;
    logic invalid_sum;
    logic invalid_quotient;
    logic invalid_root;
    logic invalid;
    logic nan_result;
    number_t widened;
    logic [10:0] biased_double;

    // Every nonzero finite binary32 number and every RV32 integer
    // becomes a normal binary64 value with no discarded bits.
    assign widened = normalize(raw.a, raw.a_shift);
    assign biased_double = widened.zero ? '0 : 11'(widened.exponent + 13'sd1023);

    // A normal single result can discard the low 29 fraction bits
    // directly. Leave underflow and the top exponent (possible overflow
    // on rounding) to the general rounder. Zero keeps the source sign.
    logic convert_short;
    logic [7:0] biased_single;
    logic convert_up;
    logic convert_inexact;
    logic convert_tail;
    logic [31:0] convert_bits;
    logic [31:0] convert_rounded;
    // Words enter with exponent 31, and only binary64 normals and
    // zeros can enter this range from the floating-point register file.
    // In particular this excludes infinities and both kinds of NaN.
    assign convert_short = raw.narrow && (raw.a.zero ||
        (raw.a.exponent >= -126 && raw.a.exponent <= 126));
    assign biased_single = widened.zero ? '0 : 8'(widened.exponent) + 8'd127;
    // A binary64 normal needs no left shift. An integer has 21 low
    // zeros, leaving only seven places below the guard to test.
    assign convert_tail = |raw.a.fraction[20:0] || |(raw.a.fraction[27:21] << raw.a_shift);
    assign convert_inexact = widened.fraction[28] || convert_tail;
    assign convert_bits = {widened.sign_bit, biased_single, widened.fraction[51:29]};
    assign convert_rounded = convert_up ? convert_bits + 32'd1 : convert_bits;
    always_comb begin
        case (raw.info.rm)
            3'd0: begin // RNE
                convert_up = widened.fraction[28] && (widened.fraction[29] || convert_tail);
            end

            3'd2: begin // RDN
                convert_up = widened.sign_bit && convert_inexact;
            end

            3'd3: begin // RUP
                convert_up = !widened.sign_bit && convert_inexact;
            end

            3'd4: begin // RMM
                convert_up = widened.fraction[28];
            end

            default: begin // RTZ
                convert_up = 1'b0;
            end
        endcase
    end

    assign invalid_product = (raw.a.infinite && raw.b.zero) || (raw.a.zero && raw.b.infinite);
    assign product_inf = (raw.a.infinite || raw.b.infinite) && !(raw.a.nan || raw.b.nan);
    assign product_sign = raw.a.sign_bit ^ raw.b.sign_bit;
    assign invalid_sum = product_inf && raw.c.infinite && product_sign != raw.c.sign_bit;
    assign invalid_quotient = (raw.a.zero && raw.b.zero) || (raw.a.infinite && raw.b.infinite);
    assign invalid_root = raw.root && raw.a.sign_bit && !raw.a.zero && !raw.a.nan;
    assign invalid = raw.a.signaling || raw.b.signaling || raw.c.signaling || invalid_root ||
        (raw.divide ? invalid_quotient : (invalid_product || invalid_sum));
    assign nan_result = invalid || raw.a.nan || raw.b.nan || raw.c.nan;

    always_comb begin
        special = raw.info;
        if (convert_short) begin
            special.bypass = 1'b1;
            special.data = {32'hffffffff, convert_rounded};
            special.flags[0] = convert_inexact;
        end
        else if (!raw.info.bypass) begin
            if (nan_result) begin
                special.bypass = 1'b1;
                special.data = raw.info.is_single ? NAN_S : NAN_D;
                special.flags[4] = invalid;
            end
            else if (raw.divide || raw.root) begin
                if (raw.a.infinite || raw.b.zero) begin
                    special.bypass = 1'b1;
                    special.data = infinity(product_sign, raw.info.is_single);
                    special.flags[3] = raw.b.zero && !raw.a.infinite;
                end
                else if (raw.a.zero || raw.b.infinite) begin
                    special.bypass = 1'b1;
                    special.data = zero_value(product_sign, raw.info.is_single);
                end
            end
            else if (product_inf || raw.c.infinite) begin
                special.bypass = 1'b1;
                special.data = infinity(product_inf ? product_sign : raw.c.sign_bit, raw.info.is_single);
            end
            else if (raw.widen) begin
                special.bypass = 1'b1;
                special.data = {widened.sign_bit, biased_double, widened.fraction[51:0]};
            end
        end
    end

    logic start_fraction;
    logic [55:0] quotient;
    logic residual;
    info_t fraction_info;
    exponent_t fraction_exponent;
    logic fraction_sign;

    // For normal inputs, start the recurrence directly from the
    // unpacker. All launches use norm to prepare the response tag,
    // exponent and special cases, well before the first completion.
    logic unpacked_launch;
    logic already_started;
    logic normalized_launch;
    logic fraction_available;
    logic hold_fraction;
    logic product_waiting;
    assign unpacked_launch = u_valid && !u_fused && a.fraction[52] &&
        (u_op == FSQRT || (u_op == FDIV && b.fraction[52]));
    always_ff @(posedge clk) begin
        if (u_valid) begin
            already_started <= unpacked_launch;
        end
    end

    assign start_fraction = norm_valid && (norm.divide || norm.root);
    assign normalized_launch = start_fraction && !already_started;
    forge_fraction fraction_unit (
        .clk, .n_rst, .start(unpacked_launch || normalized_launch),
        .square_root(unpacked_launch ? u_op == FSQRT : norm.root),
        .odd(unpacked_launch ? a.exponent[0] : norm.a.exponent[0]),
        .single_precision(unpacked_launch ? u_single : norm.info.is_single),
        .a(unpacked_launch ? a.fraction : norm.a.fraction),
        .b(unpacked_launch ? b.fraction : norm.b.fraction),
        .done(fraction_available), .result(quotient), .sticky(residual)
    );

    always_ff @(posedge clk) begin
        if (start_fraction) begin
            fraction_info <= norm.info;
            fraction_sign <= norm.a.sign_bit ^ norm.b.sign_bit;
            if (norm.root) begin
                fraction_exponent <= $signed(norm.a.exponent) >>> 1;
            end
            else begin
                fraction_exponent <= norm.a.exponent - norm.b.exponent;
            end
        end
    end

    // A normalized quotient is in [1/2,2), a root in [1,2).
    // Away from underflow and overflow, one shift and an increment
    // across the fraction boundary implement RNE in either precision.
    logic normalize_valid;
    logic [3:0] rounding_valid;
    logic fraction_short;
    logic fraction_response;
    logic [55:0] fraction_bits;
    logic [10:0] fraction_biased;
    logic fraction_guard;
    logic fraction_tail;
    logic fraction_up;
    logic fraction_inexact;
    fp_t fraction_truncated;
    fp_t fraction_data;
    // With an older rounding result outstanding the quotient stays in
    // order by going through the same pipeline.
    assign fraction_short = fraction_done && !normalize_valid && !(|rounding_valid) &&
        !fraction_info.bypass && fraction_info.rm == 0 &&
        (fraction_info.is_single ? (fraction_exponent >= -125 && fraction_exponent <= 126) :
        (fraction_exponent >= -1021 && fraction_exponent <= 1022));
    assign fraction_bits = quotient[55] ? quotient : quotient << 1;
    assign fraction_biased = 11'(fraction_exponent) + (fraction_info.is_single ? 11'd127 : 11'd1023)
        - 11'(!quotient[55]);
    assign fraction_guard = fraction_info.is_single ? fraction_bits[31] : fraction_bits[2];
    assign fraction_tail = residual || (fraction_info.is_single ? |fraction_bits[30:0] : |fraction_bits[1:0]);
    assign fraction_truncated = fraction_info.is_single ?
        {32'hffffffff, fraction_sign, fraction_biased[7:0], fraction_bits[54:32]} :
        {fraction_sign, fraction_biased, fraction_bits[54:3]};
    assign fraction_up = fraction_guard && (fraction_tail || fraction_truncated[0]);

    always_ff @(posedge clk) begin
        fraction_data <= fraction_truncated + 64'(fraction_up);
        fraction_inexact <= fraction_tail || fraction_guard;
    end

    logic [105:0] product;
    product_t description;
    product_t pipeline[4];
    logic [3:0] product_valid;
    exponent_t product_exponent;
    exponent_t delta;
    exponent_t separation;
    logic zero_product;
    logic larger_c;

    // Start with the unpacked fractions. Normalizing the exact product
    // is equivalent to shifting the factors independently because their
    // combined leading count cannot shift a one past bit 105.
    logic [105:0] immediate_product;
    logic [105:0] unshifted_product;
    logic [105:0] coarse_product;
    logic [6:0] norm_shift;
    logic [6:0] shift_zero;
    logic [6:0] shift_one;
    logic [3:0] shift_fine;
    // Fit C beside the exact product for common binary64 fused sums.
    // The product binary point is at bit 104 and C has 52 fractional
    // bits. The left shift is thus Ec - Ea - Eb + 52, or 1075 plus
    // the difference of the three biased exponents (bias 1023).
    logic [11:0] exponent_sum;
    logic [12:0] c_shift;
    logic [117:0] fused_total;
    logic fused_range;
    logic [10:0] fused_base;
    logic normal_inputs;
    logic [5:0] initial_shift;
    logic has_addend;
    logic subtract_c;
    logic [52:0] third;
    logic [117:0] unused_total;
    logic [105:0] unused_product;
    assign exponent_sum = 12'(u_a[62:52]) + 12'(u_b[62:52]);
    assign c_shift = 13'd1075 + 13'(u_c[62:52]) - 13'(exponent_sum);
    assign normal_inputs = !u_single && u_a[62:52] != 0 && u_b[62:52] != 0 &&
        (u_fused ? (u_c[62:52] != 0 && c_shift[12:6] == 0) : u_op == FMUL);
    forge_product multiplier (
        .clk, .a(arguments.a.fraction), .b(arguments.b.fraction), .c('0),
        .shift('0), .subtract(1'b0), .product(immediate_product), .total(unused_total)
    );

    // Start the normal binary64 product on the issue edge. Only the
    // low six bits enter the shifter. Check the full shift after issue
    // and let the special-value path absorb infinities and NaNs.
    // Opcode bit 4 distinguishes OP-FP from the four fused opcodes.
    assign initial_shift = 6'(1075) + operand_c[57:52] - operand_a[57:52] - operand_b[57:52];
    assign has_addend = !instruction[4];
    assign third = {has_addend, {52{has_addend}} & operand_c[51:0]};
    assign subtract_c = has_addend &&
        (operand_a[63] ^ operand_b[63] ^ operand_c[63] ^ instruction[3] ^ instruction[2]);
    forge_product issue_multiplier (
        .clk, .a({1'b1, operand_a[51:0]}), .b({1'b1, operand_b[51:0]}), .c(third),
        .shift(initial_shift), .subtract(subtract_c), .product(unused_product), .total(fused_total)
    );

    // The leading bit may fall anywhere from bit 101 through bit 116.
    // Leave room for three places of cancellation or twelve places of
    // growth plus rounding. The product exponent Ea+Eb must stay in
    // [-1019,1010], corresponding to biased input sums [1027,3056].
    always_ff @(posedge clk) begin
        fused_range <= normal_inputs && exponent_sum >= 1027 && exponent_sum <= 3056;
        fused_base <= 11'(exponent_sum - 12'd1026); // bias of 1023 plus three places below bit 104
    end

    // Encode the leading bit within four nibbles in parallel. Its
    // index above bit 101 gives both the exponent offset and the
    // number of extra low bits to discard.
    function automatic logic [1:0] highest(input logic [3:0] digits);
        return {|digits[3:2], digits[3] || (!digits[2] && digits[1])};
    endfunction

    logic complement;
    logic [116:48] absolute_bits;
    logic [3:0] occupied;
    logic [1:0] position[4];
    logic [1:0] group_index;
    logic [3:0] fused_index;
    logic [52:0] aligned_sum;
    logic [10:0] fused_exponent;
    logic fused_usable;
    logic fused_up;
    logic fused_inexact;
    fp_t fused_truncated;
    fp_t fused_data;
    assign complement = fused_total[117];
    assign absolute_bits = fused_total[116:48] ^ {69{complement}};
    for (genvar i = 0; i < 4; i++) begin : locate_leading
        assign occupied[i] = |absolute_bits[101+4*i +: 4];
        assign position[i] = highest(absolute_bits[101+4*i +: 4]);
    end
    assign group_index = highest(occupied);
    assign fused_index = {group_index, position[group_index]};
    logic fast_fused_usable;
    logic fast_fused_inexact;
    fp_t fast_fused_data;
    logic fast_fused_next;
    logic fast_fused_response;
    logic issue_usable;
    logic issue_inexact;
    fp_t issue_data;
    assign fast_fused_usable = SHORTCUTS && fused_range && |occupied;

    // Bit 48 is the guard when the leading bit is at 101. For a
    // negative difference the complement is one unit below the
    // magnitude. A zero guard with all ones below it is then halfway,
    // and a discarded field of all ones gives an exact carry.
    // Reduce the low bits before complementing to detect either case.
    logic [15:0] residue;
    logic tail;
    logic guard;
    logic last_bit;
    for (genvar i = 0; i < 16; i++) begin : discard
        assign residue[i] = |fused_total[47+i:0];
    end
    assign aligned_sum = 53'(absolute_bits[115:48] >> fused_index);
    assign guard = aligned_sum[0];
    assign last_bit = aligned_sum[1];
    assign tail = residue[fused_index];
    assign fused_exponent = fused_base + 11'(fused_index);
    assign fused_up = complement ? guard || (last_bit && !tail) : guard && (last_bit || tail);
    assign fused_truncated = {raw.a.sign_bit ^ raw.b.sign_bit ^ complement, fused_exponent, aligned_sum[52:1]};

    // Hold copies for two later writeback opportunities. Only the
    // oldest live operation can claim the port on any of these edges.
    always_ff @(posedge clk) begin
        fast_fused_data <= fused_up ? fused_truncated + 64'd1 : fused_truncated;
        fast_fused_inexact <= tail || (guard ^ complement);
        issue_data <= fast_fused_data;
        issue_inexact <= fast_fused_inexact;
        issue_usable <= fast_fused_usable;
        fused_data <= issue_data;
        fused_inexact <= issue_inexact;
        fused_usable <= issue_usable;
    end

    always_ff @(posedge clk) begin
        // The short path takes the unshifted product alongside
        // pipeline[0]. The full path delays it to match shift_one.
        unshifted_product <= immediate_product;
        norm_shift <= 7'(raw.a_shift) + 7'(raw.b_shift);
        shift_zero <= norm_shift;
        shift_one <= shift_zero;
        coarse_product <= unshifted_product << {shift_one[6:4], 4'b0};
        shift_fine <= shift_one[3:0];
        product <= coarse_product << shift_fine;
    end

    // The product has 104 fractional bits. Its exponent refers to bit 104
    // even when bit 105 is set. Zero operands cannot set the alignment.
    always_comb begin
        product_exponent = norm.a.exponent + norm.b.exponent;
        delta = product_exponent - norm.c.exponent;
        separation = delta[12] ? -delta : delta;
        zero_product = norm.a.zero || norm.b.zero;
        larger_c = !norm.c.zero && (zero_product || delta[12]);
        description.exponent = larger_c ? norm.c.exponent : product_exponent;
        description.c_larger = larger_c;
        description.sign_product = norm.a.sign_bit ^ norm.b.sign_bit;
        description.sign_c = norm.c.sign_bit;
        description.distance = separation > 109 ? 7'd110 : separation[6:0];
        description.fraction_c = norm.c.fraction;
        description.info = norm.info;
    end

    always_ff @(posedge clk) begin
        pipeline[0] <= description;
        for (int i = 1; i < 4; i++) begin
            pipeline[i] <= pipeline[i-1];
        end
    end

    // Bit 107 has weight one. Three trailing bits below the exact product
    // keep close subtractions exact even if C has the larger exponent.
    // For wider gaps the jammed low bit records the direction of the tail.
    typedef logic [109:0] accumulator_t;
    function automatic accumulator_t shift_jam(
        input accumulator_t bits,
        input logic [6:0] amount
    );
        accumulator_t value;
        logic sticky;
        value = bits;
        sticky = 1'b0;
        for (int i = 0; i < 7; i++) begin
            if (amount[i]) begin
                sticky |= |(value << (110 - (1 << i)));
                value = value >> (1 << i);
            end
        end
        value[0] |= sticky;
        return value;
    endfunction

    product_t last;
    accumulator_t p_bits;
    accumulator_t c_bits;
    accumulator_t a_main;
    accumulator_t a_tail;
    accumulator_t s_main;
    accumulator_t s_tail;
    logic [6:0] distance;
    align_t a_info;
    align_t s_info;
    align_t t_info;
    logic [110:0] total;
    logic a_valid;
    logic s_valid;
    logic t_valid;

    // The normal product reaches this path two edges before the
    // variable shift finishes. Keep the full computation live until
    // the short path has a safe rounding decision and a free port.
    logic double_product_usable;
    logic double_product;
    logic double_usable_next;
    logic double_inexact;
    fp_t double_data;
    logic double_next;
    logic short_next;
    logic double_response;
    logic fused_response;
    logic issue_response;
    logic issue_next;
    forge_double double_unit (
        .clk, .product(immediate_product), .normalized(shift_zero == 0),
        .single_precision(pipeline[0].info.is_single),
        .fraction_c(pipeline[0].fraction_c), .sign_product(pipeline[0].sign_product),
        .sign_c(pipeline[0].sign_c), .larger_c(pipeline[0].c_larger),
        .exponent(pipeline[0].exponent), .distance(pipeline[0].distance),
        .product_next(double_product_usable), .use_product(double_product),
        .usable_next(double_usable_next), .result(double_data), .inexact(double_inexact)
    );

    assign last = pipeline[3];
    assign p_bits = {1'b0, product, 3'b0};
    assign c_bits = {2'b0, last.fraction_c, 55'b0};

    always_ff @(posedge clk) begin
        a_main <= last.c_larger ? c_bits : p_bits;
        a_tail <= last.c_larger ? p_bits : c_bits;
        distance <= last.distance;
        a_info.info <= last.info;
        a_info.exponent <= last.exponent;
        a_info.sign_main <= last.c_larger ? last.sign_c : last.sign_product;
        a_info.subtract <= last.sign_product ^ last.sign_c;

        s_main <= a_main;
        s_tail <= shift_jam(a_tail, distance);
        s_info <= a_info;

        total <= {1'b0, s_main} + ({1'b0, s_tail} ^ {111{s_info.subtract}}) + 111'(s_info.subtract);
        t_info <= s_info;
    end

    accumulator_t magnitude;
    logic negative;
    info_t normalize_info;
    exponent_t top_exponent;
    info_t rounding_info[4];
    fp_t rounded;
    logic [4:0] exceptions;

    // Keep issue stopped and leave the quotient in the recurrence
    // unit until every older product has entered normalization.
    assign product_waiting = |product_valid || a_valid || s_valid || t_valid;
    assign fraction_done = (fraction_available || hold_fraction) && !product_waiting;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            hold_fraction <= 1'b0;
        end
        else begin
            hold_fraction <= (fraction_available || hold_fraction) && product_waiting;
        end
    end

    // Conversions outside the normal range can enter the rounding
    // pipeline once every older operation has reached it. Under
    // contention they keep their position in the product pipeline.
    assign convert_now = next_norm && raw.narrow && !special.bypass &&
        !norm_valid && !(|product_valid) && !a_valid && !s_valid && !t_valid && !fraction_done;

    always_ff @(posedge clk) begin
        if (fraction_done) begin
            magnitude <= {2'b0, quotient, 51'b0, residual};
            negative <= fraction_sign;
            top_exponent <= fraction_exponent + 13'sd2;
            normalize_info <= fraction_info;
        end
        else if (convert_now) begin
            magnitude <= {raw.a.fraction, 57'b0};
            negative <= raw.a.sign_bit;
            top_exponent <= raw.a.exponent;
            normalize_info <= special;
        end
        else begin
            magnitude <= total[110] ? -total[109:0] : total[109:0];
            negative <= t_info.sign_main ^ total[110];
            if (t_info.subtract && total == 0) begin
                negative <= t_info.info.rm == 2; // exact cancellation under RDN yields -0
            end
            top_exponent <= t_info.exponent + 13'sd2;
            normalize_info <= t_info.info;
        end
        rounding_info[0] <= normalize_info;
        for (int i = 1; i < 4; i++) begin
            rounding_info[i] <= rounding_info[i-1];
        end
    end

    forge_round round_result (
        .clk, .magnitude, .top_exp(top_exponent), .negative,
        .single_precision(normalize_info.is_single), .to_integer(1'b0),
        .unsigned_word(1'b0), .mode(normalize_info.rm),
        .result(rounded), .flags(exceptions)
    );

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            product_valid <= '0;
            a_valid <= 1'b0;
            s_valid <= 1'b0;
            t_valid <= 1'b0;
            normalize_valid <= 1'b0;
            rounding_valid <= '0;
        end
        else begin
            product_valid <= {product_valid[2] && !double_next, product_valid[1] && !short_next,
                product_valid[0] && !double_product, norm_valid && !start_fraction && !single_next};
            a_valid <= product_valid[3];
            s_valid <= a_valid;
            t_valid <= s_valid;
            normalize_valid <= t_valid || (fraction_done && !fraction_short) || convert_now;
            rounding_valid <= {rounding_valid[2:0], normalize_valid};
        end
    end

    // Choose the response one cycle ahead. A shortcut can claim the
    // write port only if every older operation will have left its path.
    // Suppress its token at the next stage to prevent a second response.
    logic after_product_empty;
    logic suffix_empty_next;
    logic direct_next;
    logic norm_empty_next;
    assign next_norm = raw_valid && !direct_response && !two_cycle_response;
    assign after_product_empty = !(|rounding_valid[3:0]) && !normalize_valid &&
        !fraction_done && !t_valid && !s_valid && !a_valid;
    assign suffix_empty_next = after_product_empty && !product_valid[3];
    assign double_next = product_valid[2] && suffix_empty_next && double_usable_next &&
        !pipeline[2].info.bypass && pipeline[2].info.rm == 0;
    assign short_next = product_valid[1] && !product_valid[2] && suffix_empty_next &&
        (pipeline[1].info.bypass || (short_usable_next && pipeline[1].info.rm == 0));
    assign double_product = product_valid[0] && !(|product_valid[2:1]) && suffix_empty_next &&
        (double_product_usable || fused_usable) && !pipeline[0].info.bypass && pipeline[0].info.rm == 0;
    assign issue_next = norm_valid && !(|product_valid[2:0]) && suffix_empty_next &&
        issue_usable && !norm.info.bypass && norm.info.rm == 0;
    assign single_next = norm_valid && !(|product_valid[2:0]) && suffix_empty_next &&
        (issue_next || norm.widen || (norm.narrow && norm.info.bypass) || (single_arithmetic[1] && (norm.info.bypass ||
        (single_usable_next && norm.info.rm == 0))));
    assign norm_empty_next = !norm_valid && !(|product_valid[2:0]) && suffix_empty_next;
    assign fast_fused_next = next_norm && norm_empty_next && fast_fused_usable &&
        !special.bypass && raw.info.rm == 0;
    assign rapid_next = fast_fused_next || (next_norm && norm_empty_next &&
        (raw.widen || (raw.narrow && special.bypass) ||
        ((single_arithmetic[0] || double_add) &&
        (special.bypass || (rapid_usable_next && raw.info.rm == 0)))));
    assign two_cycle_op = u_fused || u_op inside {FADD, FSUB, FMUL};
    assign direct_next = u_valid && !next_norm && norm_empty_next &&
        (non_arithmetic.bypass || (two_cycle_op && two_cycle_usable_next && u_rm == 0));

    // The issuing instruction may consume this value on the forwarding
    // edge. Register a one-hot choice of the result instead of decoding
    // the rounding or bypass decision on the next multiplier inputs.
    logic bypass_rapid;
    logic bypass_single;
    logic bypass_short;
    logic bypass_full;
    logic bypass_response;
    logic rounded_response;
    fp_t bypass_data;
    logic [4:0] bypass_flags;
    assign bypass_rapid = rapid_next && special.bypass;
    assign bypass_single = single_next && norm.info.bypass;
    assign bypass_short = short_next && pipeline[1].info.bypass;
    assign bypass_full = rounding_valid[3] && rounding_info[3].bypass;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            complete <= 1'b0;
            double_response <= 1'b0;
            fused_response <= 1'b0;
            issue_response <= 1'b0;
            fast_fused_response <= 1'b0;
            fraction_response <= 1'b0;
            short_response <= 1'b0;
            single_response <= 1'b0;
            rapid_response <= 1'b0;
            direct_response <= 1'b0;
            two_cycle_response <= 1'b0;
            bypass_response <= 1'b0;
            rounded_response <= 1'b0;
        end
        else begin
            fraction_response <= fraction_short;
            complete <= rounding_valid[3] || fraction_short || double_next || short_next || double_product ||
                single_next || rapid_next || direct_next;
            rapid_response <= rapid_next && !special.bypass && !fast_fused_next;
            fast_fused_response <= fast_fused_next;
            double_response <= double_next || (double_product && !fused_usable);
            fused_response <= double_product && fused_usable;
            issue_response <= issue_next;
            single_response <= single_next && !norm.info.bypass && !issue_next;
            short_response <= short_next && !pipeline[1].info.bypass;
            direct_response <= direct_next && non_arithmetic.bypass;
            two_cycle_response <= direct_next && !non_arithmetic.bypass;
            bypass_response <= bypass_rapid || bypass_single || bypass_short || bypass_full;
            rounded_response <= rounding_valid[3] && !rounding_info[3].bypass;
        end
    end

    always_ff @(posedge clk) begin
        destination <= ({5{fraction_short}} & fraction_info.rd) |
            ({5{rounding_valid[3]}} & rounding_info[3].rd) |
            ({5{double_next}} & pipeline[2].info.rd) | ({5{short_next}} & pipeline[1].info.rd) |
            ({5{double_product}} & pipeline[0].info.rd) |
            ({5{single_next}} & norm.info.rd) | ({5{rapid_next}} & raw.info.rd) |
            ({5{direct_next}} & non_arithmetic.rd);
        bypass_data <= ({64{bypass_rapid}} & special.data) | ({64{bypass_single}} & norm.info.data) |
            ({64{bypass_short}} & pipeline[1].info.data) | ({64{bypass_full}} & rounding_info[3].data);
        bypass_flags <= ({5{bypass_rapid}} & special.flags) | ({5{bypass_single}} & norm.info.flags) |
            ({5{bypass_short}} & pipeline[1].info.flags) | ({5{bypass_full}} & rounding_info[3].flags);
    end

    // A dependent multiply can consume result on the same edge.
    // Keep groups of three one-hot sources so each bit takes one
    // LUT6 per group and a final four-input OR.
    (* keep = "true" *) fp_t long_result;
    (* keep = "true" *) fp_t direct_result;
    (* keep = "true" *) fp_t product_result;
    (* keep = "true" *) fp_t fast_result;

    assign long_result = ({64{rounded_response}} & rounded) |
        ({64{fraction_response}} & fraction_data) | ({64{bypass_response}} & bypass_data);
    assign direct_result = ({64{direct_response}} & raw.info.data) |
        ({64{double_response}} & double_data) | ({64{short_response}} & short_data);
    assign product_result = ({64{fast_fused_response}} & fast_fused_data) |
        ({64{fused_response}} & fused_data) | ({64{issue_response}} & issue_data);
    assign fast_result = ({64{single_response}} & {32'hffffffff, single_data}) |
        ({64{two_cycle_response}} & {32'hffffffff, two_cycle_data}) |
        ({64{rapid_response}} & rapid_data);
    assign result = long_result | direct_result | product_result | fast_result;
    assign flags = ({5{rounded_response}} & exceptions) |
        ({5{bypass_response}} & bypass_flags) | ({5{direct_response}} & raw.info.flags) |
        {4'b0, (fraction_response && fraction_inexact) ||
            (fast_fused_response && fast_fused_inexact) ||
            (fused_response && fused_inexact) || (issue_response && issue_inexact) ||
            (double_response && double_inexact) || (short_response && short_inexact) ||
            (single_response && single_inexact) || (rapid_response && rapid_inexact) ||
            (two_cycle_response && two_cycle_inexact)};

`ifndef SYNTHESIS
    always_ff @(posedge clk) begin
        if (n_rst) begin
            assert (!word_valid || !immediate);
            assert (!norm_valid || !norm.widen || norm.info.bypass);
            assert (!(convert_now && rapid_next));
            if (fraction_done) begin
                assert (!t_valid && !s_valid && !a_valid && !(|product_valid));
                assert (fraction_info.bypass || |quotient[55:54]);
            end
            assert ($onehot({!complete, fraction_response, rounded_response, bypass_response, direct_response,
                two_cycle_response, double_response, fast_fused_response, fused_response, issue_response, short_response,
                single_response, rapid_response}));
            assert ($onehot0({rounding_valid[3], fraction_short, double_next, short_next, double_product,
                single_next, rapid_next, direct_next}));
        end
    end
`endif
endmodule
