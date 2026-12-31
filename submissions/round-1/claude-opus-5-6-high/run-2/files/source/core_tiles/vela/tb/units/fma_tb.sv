`timescale 1ns/1ps

// fma on a 100 MHz clock with a new operation every cycle, so seven overlap. Stimulus: all
// pairs of special operands, special and random integers, then random operations of every
// kind in both formats and the five rounding modes. Random operands favor sums that cancel,
// addends placed across the whole alignment range, results near both ends of the exponent
// range, runs of equal fraction bits, and S values without NaN boxing. Inputs that an
// operation does not use carry random values. The reference adds product and addend as
// wide integers and rounds once.
// Checks result five edges after the operands, which follow the control inputs by one
// cycle, and flags one edge later.
// Run: make sim source/core_tiles/vela/core.toml BENCH=fma_tb
module fma_tb;
    typedef enum int {
        FMADD, FMSUB, FNMSUB, FNMADD, // in the order of next_fused_op
        FADD, FSUB, FMUL, FCVT_FORMAT, FCVT_W, FCVT_WU
    } operation_t;

    localparam logic [4:0] INVALID = 5'b10000;
    localparam logic [4:0] OVERFLOW = 5'b00100;
    localparam logic [4:0] UNDERFLOW = 5'b00010;
    localparam logic [4:0] INEXACT = 5'b00001;

    // Largest distance between the lowest bits of product and addend in the reference. At
    // this one the lower term is below 2^-94 of the higher term's lowest bit, so its size
    // no longer affects rounding.
    localparam int REACH = 200;
    typedef logic [383:0] magnitude_t;

    // A finite value is mantissa * 2^exponent.
    typedef struct {
        logic sign;
        bit is_nan;
        bit is_signaling;
        bit is_inf;
        bit is_zero;
        logic [52:0] mantissa;
        int exponent;
    } number_t;

    typedef struct {
        bit valid;
        operation_t operation;
        logic is_double;        // destination format
        logic [2:0] rounding;
        logic [63:0] a;
        logic [63:0] b;
        logic [63:0] c;
        logic [31:0] source;
        logic [63:0] result;
        logic [4:0] flags;
    } expected_t;

    logic clk = 1'b0;
    logic [4:0] next_funct5 = '0;
    logic next_is_fused = 1'b0;
    logic [1:0] next_fused_op = '0;
    logic next_is_double = 1'b0;
    logic next_is_unsigned = 1'b0;
    logic [2:0] rounding = '0;
    logic [63:0] operand_a = '0;
    logic [63:0] operand_b = '0;
    logic [63:0] operand_c = '0;
    logic [31:0] operand_integer = '0;
    logic [63:0] result;
    logic [4:0] flags;
    expected_t stage [8]; // by cycles since the control inputs: result is due in 6, flags in 7
    int checked = 0;
    int flag_counts [5];
    int cancellations = 0;
    int rounded_to_normal = 0;

    fma DUT (
        .clk(clk), .next_funct5(next_funct5), .next_is_fused(next_is_fused), .next_fused_op(next_fused_op),
        .next_is_double(next_is_double), .next_is_unsigned(next_is_unsigned), .rounding(rounding),
        .operand_a(operand_a), .operand_b(operand_b), .operand_c(operand_c),
        .operand_integer(operand_integer), .result(result), .flags(flags)
    );
    always #5 clk = !clk;

    function automatic number_t decode(input logic [63:0] bits, input logic is_double);
        number_t n;
        int field;
        logic [51:0] fraction;
        bit boxed;
        boxed = is_double || bits[63:32] == 32'hffffffff;
        field = is_double ? int'(bits[62:52]) : int'(bits[30:23]);
        fraction = is_double ? bits[51:0] : 52'(bits[22:0]);
        n.sign = is_double ? bits[63] : bits[31];
        n.is_nan = !boxed || (field == (is_double ? 2047 : 255) && fraction != '0);
        n.is_signaling = boxed && n.is_nan && !(is_double ? fraction[51] : fraction[22]);
        n.is_inf = !n.is_nan && field == (is_double ? 2047 : 255);
        n.is_zero = !n.is_nan && field == 0 && fraction == '0;
        n.mantissa = 53'(fraction) + (field == 0 ? 53'd0 : is_double ? 53'd1 << 52 : 53'd1 << 23);
        n.exponent = (field == 0 ? 1 : field) - (is_double ? 1075 : 150);
        return n;
    endfunction

    function automatic logic [63:0] encode(
        input logic sign,
        input int field,
        input logic [51:0] fraction,
        input logic is_double
    );
        return is_double ? {sign, 11'(field), fraction} : {32'hffffffff, sign, 8'(field), fraction[22:0]};
    endfunction

    function automatic logic [63:0] infinity(input logic sign, input logic is_double);
        return encode(sign, is_double ? 2047 : 255, '0, is_double);
    endfunction

    function automatic logic [63:0] canonical_nan(input logic is_double);
        return is_double ? 64'h7ff8000000000000 : 64'hffffffff7fc00000;
    endfunction

    // Rounds magnitude / 2^shift to an integer, for a positive shift. Returns {integer, inexact}.
    function automatic logic [54:0] round_at(
        input logic sign,
        input magnitude_t magnitude,
        input int shift,
        input logic [2:0] mode
    );
        magnitude_t kept;
        magnitude_t discarded;
        magnitude_t half;
        bit up;
        kept = magnitude >> shift;
        discarded = magnitude - (kept << shift);
        half = magnitude_t'(1) << (shift - 1);
        case (mode)
            3'd0: begin
                up = discarded > half || (discarded == half && kept[0]);
            end

            3'd2: begin
                up = sign && discarded != '0;
            end

            3'd3: begin
                up = !sign && discarded != '0;
            end

            3'd4: begin
                up = discarded >= half;
            end

            default: begin
                up = 1'b0;
            end
        endcase
        return {54'(kept) + 54'(up), discarded != '0};
    endfunction

    // Rounds a nonzero magnitude * 2^lowest to the format. Returns {flags, bits}.
    function automatic logic [68:0] round(
        input logic sign,
        input magnitude_t magnitude,
        input int lowest,
        input logic is_double,
        input logic [2:0] mode
    );
        int precision;
        int smallest;     // exponents of the smallest and the largest normal binade
        int largest;
        int top;          // position of the leading one
        int exponent;     // of the value, then of its rounded form
        int unit;         // exponent of the last place
        logic [53:0] significand;
        logic [53:0] unbounded;
        logic inexact;
        logic unused;
        bit tiny;
        bit away;
        precision = is_double ? 53 : 24;
        smallest = is_double ? -1022 : -126;
        largest = is_double ? 1023 : 127;
        top = $clog2(magnitude + magnitude_t'(1)) - 1;
        exponent = lowest + top;
        // Tininess is judged after rounding with an unbounded exponent range.
        {unbounded, unused} = round_at(sign, magnitude, top - precision + 1, mode);
        tiny = exponent < smallest - 1 || (exponent == smallest - 1 && unbounded != 54'd1 << precision);
        unit = (exponent < smallest ? smallest : exponent) - precision + 1;
        // Two places above the leading one, a longer shift changes nothing.
        {significand, inexact} = round_at(sign, magnitude, unit - lowest > top + 2 ? top + 2 : unit - lowest, mode);
        if (significand == 54'd1 << precision) begin
            significand = significand >> 1;
            unit++;
        end
        exponent = unit + precision - 1;
        if (exponent > largest) begin
            away = mode == 3'd0 || mode == 3'd4 || mode == (sign ? 3'd2 : 3'd3);
            return {OVERFLOW | INEXACT, away ? infinity(sign, is_double) :
                encode(sign, is_double ? 2046 : 254, '1, is_double)};
        end
        // A significand below the hidden bit is subnormal and has a zero exponent field.
        return {(tiny && inexact) ? UNDERFLOW | INEXACT : inexact ? INEXACT : 5'b0,
            encode(sign, significand < 54'd1 << (precision - 1) ? 0 : exponent + largest, 52'(significand),
            is_double)};
    endfunction

    // Returns {flags, bits} of product_a * product_b + addend, or of the product alone.
    function automatic logic [68:0] reference_sum(
        input number_t a,
        input number_t b,
        input number_t c,
        input bit has_addend,
        input logic is_double,
        input logic [2:0] mode
    );
        logic sign;
        bit invalid;
        magnitude_t product;
        magnitude_t addend;
        magnitude_t sum;
        int product_exponent;
        int addend_exponent;
        int lowest;
        sign = a.sign ^ b.sign;
        invalid = a.is_signaling || b.is_signaling || (has_addend && c.is_signaling) ||
            (a.is_inf && b.is_zero) || (a.is_zero && b.is_inf);
        if (invalid || a.is_nan || b.is_nan || (has_addend && c.is_nan)) begin
            return {invalid ? INVALID : 5'b0, canonical_nan(is_double)};
        end
        if (a.is_inf || b.is_inf) begin
            return (has_addend && c.is_inf && c.sign != sign) ? {INVALID, canonical_nan(is_double)} :
                {5'b0, infinity(sign, is_double)};
        end
        if (has_addend && c.is_inf) begin
            return {5'b0, infinity(c.sign, is_double)};
        end
        product_exponent = a.exponent + b.exponent;
        addend_exponent = has_addend ? c.exponent : product_exponent;
        if (a.is_zero || b.is_zero) begin
            product_exponent = addend_exponent;
        end
        else if (!has_addend || c.is_zero) begin
            addend_exponent = product_exponent;
        end
        else if (product_exponent < addend_exponent - REACH) begin
            product_exponent = addend_exponent - REACH;
        end
        else if (addend_exponent < product_exponent - REACH) begin
            addend_exponent = product_exponent - REACH;
        end
        lowest = product_exponent < addend_exponent ? product_exponent : addend_exponent;
        product = magnitude_t'(106'(a.mantissa) * 106'(b.mantissa)) << (product_exponent - lowest);
        addend = has_addend ? magnitude_t'(c.mantissa) << (addend_exponent - lowest) : '0;
        if (has_addend && c.sign != sign) begin
            if (product == addend) begin // also two zeros of opposite signs
                return {5'b0, encode(mode == 3'd2, 0, '0, is_double)};
            end
            sum = product > addend ? product - addend : addend - product;
            sign = product > addend ? sign : c.sign;
        end
        else begin
            sum = product + addend;
        end
        if (sum == '0) begin
            return {5'b0, encode(sign, 0, '0, is_double)};
        end
        // round needs a positive shift, which a sum of few bits gets from zeros below it.
        return round(sign, sum << 54, lowest - 54, is_double, mode);
    endfunction

    // Returns the operation with its result and flags filled in.
    function automatic expected_t predict(input expected_t operation);
        expected_t e;
        number_t a;
        number_t b;
        number_t c;
        number_t one;
        logic negative;
        logic [31:0] magnitude;
        e = operation;
        one = decode(64'h3ff0000000000000, 1'b1);
        a = decode(e.a, e.is_double ^ (e.operation == FCVT_FORMAT));
        b = decode(e.b, e.is_double);
        c = decode(e.c, e.is_double);
        case (e.operation)
            FMADD, FMSUB, FNMSUB, FNMADD: begin
                a.sign ^= e.operation == FNMSUB || e.operation == FNMADD;
                c.sign ^= e.operation == FMSUB || e.operation == FNMADD;
                {e.flags, e.result} = reference_sum(a, b, c, 1'b1, e.is_double, e.rounding);
            end

            FADD, FSUB: begin
                b.sign ^= e.operation == FSUB;
                {e.flags, e.result} = reference_sum(a, one, b, 1'b1, e.is_double, e.rounding);
            end

            FMUL: begin
                {e.flags, e.result} = reference_sum(a, b, one, 1'b0, e.is_double, e.rounding);
            end

            FCVT_FORMAT: begin
                {e.flags, e.result} = reference_sum(a, one, one, 1'b0, e.is_double, e.rounding);
            end

            default: begin // FCVT_W, FCVT_WU
                negative = e.operation == FCVT_W && e.source[31];
                magnitude = negative ? -e.source : e.source;
                a = one;
                a.sign = negative;
                a.is_zero = magnitude == '0;
                a.mantissa = 53'(magnitude);
                a.exponent = 0;
                {e.flags, e.result} = reference_sum(a, one, one, 1'b0, e.is_double, e.rounding);
            end
        endcase
        return e;
    endfunction

    task automatic fail(input expected_t e, input string what, input logic [63:0] observed);
        $fatal(1, "%s double %b mode %0d a %h b %h c %h integer %h: %s %h, expected %h flags %b",
            e.operation.name(), e.is_double, e.rounding, e.a, e.b, e.c, e.source, what, observed, e.result,
            e.flags);
    endtask

    // Checks what is due, drives the operands of the operation started before, and the
    // control inputs of a new one.
    task automatic start(input expected_t operation);
        @(negedge clk);
        for (int i = 7; i > 0; i--) begin
            stage[i] = stage[i-1];
        end
        stage[0] = predict(operation);
        stage[0].valid = 1'b1;
        if (stage[6].valid) begin
            assert (result === stage[6].result)
                else begin
                    fail(stage[6], "result", result);
                end
        end
        if (stage[7].valid) begin
            assert (flags === stage[7].flags)
                else begin
                    fail(stage[7], "flags", 64'(flags));
                end
            checked++;
            for (int i = 0; i < 5; i++) begin
                flag_counts[i] += 32'(flags[i]);
            end
            cancellations += 32'(stage[7].operation <= FSUB && stage[7].result[62:0] == '0 &&
                stage[7].flags == '0 && stage[7].a[62:0] != '0);
            // The smallest normal number, inexact without underflow
            rounded_to_normal += 32'(stage[7].flags == INEXACT &&
                stage[7].result[62:0] == (stage[7].is_double ? 63'h0010000000000000 : 63'h7fffffff00800000));
        end
        rounding = stage[1].rounding;
        operand_a = stage[1].a;
        operand_b = stage[1].b;
        operand_c = stage[1].c;
        operand_integer = stage[1].source;
        next_is_fused = operation.operation <= FNMADD;
        next_fused_op = next_is_fused ? 2'(operation.operation) : 2'($urandom);
        next_is_double = operation.is_double;
        next_is_unsigned = operation.operation == FCVT_WU ? 1'b1 :
            operation.operation == FCVT_W ? 1'b0 : 1'($urandom);
        case (operation.operation)
            FADD: begin
                next_funct5 = 5'h00;
            end

            FSUB: begin
                next_funct5 = 5'h01;
            end

            FMUL: begin
                next_funct5 = 5'h02;
            end

            FCVT_FORMAT: begin
                next_funct5 = 5'h08;
            end

            FCVT_W, FCVT_WU: begin
                next_funct5 = 5'h1a;
            end

            default: begin // the register number of c
                next_funct5 = 5'($urandom);
            end
        endcase
    endtask

    // Random, constant, short, long runs of ones, and one-hot fractions.
    function automatic logic [51:0] random_fraction(input logic is_double);
        logic [51:0] value;
        int width;
        int position;
        width = is_double ? 52 : 23;
        value = 52'({$urandom, $urandom});
        position = $urandom_range(width);
        case ($urandom_range(7))
            0: begin
                value = '0;
            end

            1: begin
                value = '1;
            end

            2: begin
                value = value << position;
            end

            3: begin
                value = ~(value << position);
            end

            4: begin
                value = 52'd1 << position;
            end

            default: begin
            end
        endcase
        return value & ((52'd1 << width) - 52'd1);
    endfunction

    // A number whose exponent field is limited to the format's range.
    function automatic logic [63:0] random_number(input logic is_double, input int field);
        logic [63:0] bits;
        int largest;
        largest = is_double ? 2047 : 255;
        bits = encode(1'($urandom), field < 0 ? 0 : field > largest ? largest : field, random_fraction(is_double),
            is_double);
        if (!is_double && $urandom_range(127) == 0) begin
            bits[63:32] = $urandom;
        end
        return bits;
    endfunction

    function automatic logic [31:0] random_integer();
        logic [31:0] value;
        value = $urandom >> $urandom_range(31);
        case ($urandom_range(3))
            0: begin
                return -value;
            end

            1: begin
                return ~(32'hffffffff >> $urandom_range(31)) + 32'($urandom_range(2)) - 32'd1;
            end

            default: begin
                return value;
            end
        endcase
    endfunction

    // Magnitudes in S and D: zero, smallest and largest subnormal, two smallest normals,
    // neighbors of one, two and three, largest finite, infinity, signaling and quiet NaN.
    localparam int SPECIAL_COUNT = 14;
    localparam logic [30:0] SPECIAL_S [SPECIAL_COUNT] = '{
        31'h00000000, 31'h00000001, 31'h007fffff, 31'h00800000, 31'h00800001, 31'h3f7fffff, 31'h3f800000,
        31'h3f800001, 31'h40000000, 31'h40400000, 31'h7f7fffff, 31'h7f800000, 31'h7f800001, 31'h7fc00000
    };
    localparam logic [62:0] SPECIAL_D [SPECIAL_COUNT] = '{
        63'h0000000000000000, 63'h0000000000000001, 63'h000fffffffffffff, 63'h0010000000000000,
        63'h0010000000000001, 63'h3fefffffffffffff, 63'h3ff0000000000000, 63'h3ff0000000000001,
        63'h4000000000000000, 63'h4008000000000000, 63'h7fefffffffffffff, 63'h7ff0000000000000,
        63'h7ff0000000000001, 63'h7ff8000000000000
    };

    function automatic logic [63:0] special(input int index, input logic is_double);
        logic sign;
        sign = index >= SPECIAL_COUNT;
        return is_double ? {sign, SPECIAL_D[index % SPECIAL_COUNT]} :
            {32'hffffffff, sign, SPECIAL_S[index % SPECIAL_COUNT]};
    endfunction

    function automatic expected_t random_operation(input operation_t operation);
        expected_t e;
        expected_t product;
        logic source_double;
        int largest;
        int bias;
        int precision;
        int field_a;
        int field_b;
        int field_c;
        e.valid = 1'b1;
        e.operation = operation;
        e.is_double = 1'($urandom);
        e.rounding = 3'($urandom_range(4));
        e.source = random_integer();
        source_double = e.is_double ^ (operation == FCVT_FORMAT);
        largest = source_double ? 2047 : 255;
        bias = largest / 2;
        precision = source_double ? 53 : 24;
        // Exponents of the product: anywhere, near one, near the smallest numbers, near overflow
        field_a = $urandom_range(largest);
        case ($urandom_range(3))
            0: begin
                field_b = $urandom_range(largest);
            end

            1: begin
                field_b = 2 * bias - field_a + int'($urandom_range(8)) - 4;
            end

            2: begin
                field_a = $urandom_range(bias);
                field_b = bias - field_a + int'($urandom_range(8)) - int'($urandom_range(2 * precision));
            end

            default: begin
                field_a = bias + $urandom_range(bias);
                field_b = 3 * bias - field_a + int'($urandom_range(4)) - 2;
            end
        endcase
        // The addend's exponent relative to the product's, or for a sum to a's
        field_c = field_a + (operation <= FNMADD ? field_b - bias : 0);
        case ($urandom_range(3))
            0: begin
                field_c = field_c + int'($urandom_range(4 * precision)) - 2 * precision;
            end

            1: begin
                field_c = field_c + int'($urandom_range(4)) - 2;
            end

            2: begin
                field_c = $urandom_range(3); // near the smallest normal number
            end

            default: begin
                field_c = $urandom_range(largest);
            end
        endcase
        if (operation == FADD || operation == FSUB) begin
            field_b = field_c;
        end
        if (operation == FCVT_FORMAT && source_double && $urandom_range(3) != 0) begin
            field_a = 1023 + int'($urandom_range(300)) - 160; // the range of S
        end
        e.a = random_number(source_double, field_a);
        e.b = random_number(e.is_double, field_b);
        e.c = random_number(e.is_double, field_c);
        if ($urandom_range(15) == 0) begin
            e.a = special($urandom_range(2 * SPECIAL_COUNT - 1), source_double);
        end
        if ($urandom_range(15) == 0) begin
            e.b = special($urandom_range(2 * SPECIAL_COUNT - 1), e.is_double);
        end
        if ($urandom_range(15) == 0) begin
            e.c = special($urandom_range(2 * SPECIAL_COUNT - 1), e.is_double);
        end
        // Cancellation: an addend next to the rounded product, or equal and nearly equal terms
        if ($urandom_range(5) == 0) begin
            product = e;
            product.operation = FMUL;
            product = predict(product);
            e.c = product.result ^ 64'($urandom_range(3));
            e.c = e.is_double ? {1'($urandom), e.c[62:0]} : {e.c[63:32], 1'($urandom), e.c[30:0]};
            if (operation == FADD || operation == FSUB) begin
                e.b = e.a ^ 64'($urandom_range(3));
                e.b = e.is_double ? {1'($urandom), e.b[62:0]} : {e.b[63:32], 1'($urandom), e.b[30:0]};
            end
        end
        return e;
    endfunction

    initial begin
        expected_t e;
        for (int operation = 32'(FMADD); operation <= 32'(FCVT_FORMAT); operation++) begin
            for (int i = 0; i < 2 * SPECIAL_COUNT; i++) begin
                for (int j = 0; j < 2 * SPECIAL_COUNT; j++) begin
                    e = random_operation(operation_t'(operation));
                    e.a = special(i, e.is_double ^ (e.operation == FCVT_FORMAT));
                    e.b = special(j, e.is_double);
                    e.c = special($urandom_range(2 * SPECIAL_COUNT - 1), e.is_double);
                    start(e);
                end
            end
        end
        for (int bit_index = 0; bit_index < 32; bit_index++) begin
            for (int offset = -1; offset <= 1; offset++) begin
                for (int kind = 0; kind < 20; kind++) begin
                    e = random_operation(1'(kind / 10) ? FCVT_W : FCVT_WU);
                    e.source = (32'd1 << bit_index) + 32'(offset);
                    e.is_double = 1'(kind);
                    e.rounding = 3'((kind / 2) % 5);
                    start(e);
                end
            end
        end
        repeat (600000) begin
            start(random_operation(operation_t'($urandom_range(32'(FCVT_WU)))));
        end
        repeat (8) begin
            start(random_operation(FMUL)); // brings out the last results
        end
        // DZ is bit 3, which no operation here sets.
        assert (checked > 600000 && flag_counts[4] > 1000 && flag_counts[3] == 0 && flag_counts[2] > 1000 &&
            flag_counts[1] > 1000 && flag_counts[0] > 1000 && cancellations > 100 && rounded_to_normal > 20)
            else begin
                $fatal(1, "stimulus missed a case: %0d %p %0d %0d", checked, flag_counts, cancellations,
                    rounded_to_normal);
            end
        $display("fma_tb: %0d results, %0d exact cancellations, %0d rounded to the smallest normal number", checked,
            cancellations, rounded_to_normal);
        $display("PASS: fma_tb");
        $finish;
    end
endmodule
