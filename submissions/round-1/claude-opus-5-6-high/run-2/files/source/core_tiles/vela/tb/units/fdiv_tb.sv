`timescale 1ns/1ps

// fdiv on a 100 MHz clock. Stimulus: all pairs of special operands in both formats and the
// five rounding modes, then random operands that favor results near the ends of the
// exponent range, short and long runs of fraction bits, squares and their neighbors, and
// S values without NaN boxing. take is delayed at random, and while the unit is occupied
// its operand inputs change and start pulses. References are exact: an integer quotient or
// root of the scaled mantissas with its remainder, rounded once.
// Checks: result and flags; busy from start to take; done one edge after finishing, and
// without it only for special results; done and result stable until take;
// and an idle unit after take, cancel and reset.
// Run: make sim source/core_tiles/vela/core.toml BENCH=fdiv_tb
module fdiv_tb;
    localparam logic [4:0] INVALID = 5'b10000;
    localparam logic [4:0] DIVIDE_BY_ZERO = 5'b01000;
    localparam logic [4:0] OVERFLOW = 5'b00100;
    localparam logic [4:0] UNDERFLOW = 5'b00010;
    localparam logic [4:0] INEXACT = 5'b00001;

    // Edges to done: 52 to normalize, 56 to iterate, 57 to denormalize, 10 for other states.
    localparam int LATENCY_LIMIT = 175;

    typedef logic [191:0] magnitude_t;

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

    logic clk = 1'b0;
    logic rst = 1'b1;
    logic start = 1'b0;
    logic is_sqrt = 1'b0;
    logic is_double = 1'b0;
    logic [2:0] rounding = '0;
    logic [63:0] operand_a = '0;
    logic [63:0] operand_b = '0;
    logic cancel = 1'b0;
    logic take = 1'b0;
    logic busy;
    logic finishing;
    logic done;
    logic [63:0] result;
    logic [4:0] flags;
    int flag_counts [5];
    int announcements = 0;      // results that finishing preceded

    fdiv DUT (
        .clk(clk), .rst(rst), .start(start), .is_sqrt(is_sqrt), .is_double(is_double), .rounding(rounding),
        .operand_a(operand_a), .operand_b(operand_b), .cancel(cancel), .take(take), .busy(busy),
        .finishing(finishing), .done(done),
        .result(result), .flags(flags)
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

    // The quotient has at least 67 bits, and the bit below it stands for a remainder.
    function automatic logic [68:0] reference_quotient(
        input logic [63:0] a_bits,
        input logic [63:0] b_bits,
        input logic double_format,
        input logic [2:0] mode
    );
        number_t a;
        number_t b;
        logic sign;
        magnitude_t dividend;
        magnitude_t quotient;
        a = decode(a_bits, double_format);
        b = decode(b_bits, double_format);
        sign = a.sign ^ b.sign;
        if (a.is_nan || b.is_nan) begin
            return {(a.is_signaling || b.is_signaling) ? INVALID : 5'b0, canonical_nan(double_format)};
        end
        if ((a.is_inf && b.is_inf) || (a.is_zero && b.is_zero)) begin
            return {INVALID, canonical_nan(double_format)};
        end
        if (a.is_inf || b.is_zero) begin
            return {a.is_inf ? 5'b0 : DIVIDE_BY_ZERO, infinity(sign, double_format)};
        end
        if (a.is_zero || b.is_inf) begin
            return {5'b0, encode(sign, 0, '0, double_format)};
        end
        dividend = magnitude_t'(a.mantissa) << 120;
        quotient = dividend / magnitude_t'(b.mantissa);
        return round(sign, {quotient[190:0], quotient * magnitude_t'(b.mantissa) != dividend},
            a.exponent - b.exponent - 121, double_format, mode);
    endfunction

    // The root has 58 bits or more, and the bit below it stands for a remainder.
    function automatic logic [68:0] reference_root(
        input logic [63:0] a_bits,
        input logic double_format,
        input logic [2:0] mode
    );
        number_t a;
        int exponent;
        magnitude_t radicand;
        magnitude_t root;
        a = decode(a_bits, double_format);
        if (a.is_nan || (a.sign && !a.is_zero)) begin
            return {(a.is_signaling || !a.is_nan) ? INVALID : 5'b0, canonical_nan(double_format)};
        end
        if (a.is_zero || a.is_inf) begin
            return {5'b0, a_bits};
        end
        radicand = magnitude_t'(a.mantissa);
        exponent = a.exponent;
        while (radicand < magnitude_t'(1) << 114 || exponent % 2 != 0) begin
            radicand = radicand << 1;
            exponent--;
        end
        // An estimate, one Newton step, and a search for the largest root that fits
        root = magnitude_t'(longint'($sqrt(real'(radicand[127:64])) * (2.0 ** 32)));
        root = (root + radicand / root) >> 1;
        while (root * root > radicand) begin
            root--;
        end
        while ((root + magnitude_t'(1)) * (root + magnitude_t'(1)) <= radicand) begin
            root++;
        end
        return round(1'b0, {root[190:0], root * root != radicand}, exponent / 2 - 1, double_format, mode);
    endfunction

    // The inputs carry another operation, whose start the occupied unit ignores.
    task automatic disturb();
        start = 1'($urandom);
        is_sqrt = 1'($urandom);
        is_double = 1'($urandom);
        rounding = 3'($urandom_range(4));
        operand_a = {$urandom, $urandom};
        operand_b = {$urandom, $urandom};
    endtask

    task automatic launch(
        input logic square_root,
        input logic double_format,
        input logic [2:0] mode,
        input logic [63:0] a,
        input logic [63:0] b
    );
        @(negedge clk);
        assert (!busy && !done)
            else begin
                $fatal(1, "busy %b done %b in an idle unit", busy, done);
            end
        start = 1'b1;
        is_sqrt = square_root;
        is_double = double_format;
        rounding = mode;
        operand_a = a;
        operand_b = b;
    endtask

    task automatic operate(
        input logic square_root,
        input logic double_format,
        input logic [2:0] mode,
        input logic [63:0] a,
        input logic [63:0] b,
        input int delay
    );
        logic [68:0] expected;
        int edges;
        logic announced;
        expected = square_root ? reference_root(a, double_format, mode) :
            reference_quotient(a, b, double_format, mode);
        launch(square_root, double_format, mode, a, b);
        edges = 0;
        do begin
            announced = finishing;
            @(negedge clk);
            disturb();
            edges++;
            assert (busy && edges <= LATENCY_LIMIT)
                else begin
                    $fatal(1, "sqrt %b double %b a %h b %h: busy %b after %0d edges", square_root, double_format,
                        a, b, busy, edges);
                end
        end
        while (!done && !announced);
        assert (done && !finishing)
            else begin
                $fatal(1, "sqrt %b a %h b %h: finishing %b came before done %b", square_root, a, b, announced, done);
            end
        announcements += 32'(announced);
        for (int cycle = 0; cycle <= delay; cycle++) begin
            assert (busy && done && {flags, result} === expected)
                else begin
                    $fatal(1, "sqrt %b double %b mode %0d a %h b %h: done %b %h flags %b, expected %h flags %b",
                        square_root, double_format, mode, a, b, done, result, flags, expected[63:0],
                        expected[68:64]);
                end
            if (cycle < delay) begin
                @(negedge clk);
                disturb();
            end
        end
        for (int i = 0; i < 5; i++) begin
            flag_counts[i] += 32'(flags[i]);
        end
        take = 1'b1;
        start = 1'b0;
        @(posedge clk);
        #1;
        take = 1'b0;
        assert (!busy && !done)
            else begin
                $fatal(1, "busy %b done %b after take", busy, done);
            end
    endtask

    // Ends an operation after some edges with cancel or reset. The unit then stays idle.
    task automatic abandon(input int edges, input bit by_reset);
        launch(1'($urandom), 1'b1, 3'd0, 64'h4008000000000000, 64'h3ff8000000000001);
        repeat (edges) begin
            @(negedge clk);
            start = 1'b0;
        end
        cancel = !by_reset;
        rst = by_reset;
        @(negedge clk);
        cancel = 1'b0;
        rst = 1'b0;
        start = 1'b0;
        repeat (70) begin
            assert (!busy && !done)
                else begin
                    $fatal(1, "busy %b done %b after %s at edge %0d", busy, done, by_reset ? "reset" : "cancel",
                        edges);
                end
            @(negedge clk);
        end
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

    function automatic logic [63:0] random_number(input logic double_format, input int field);
        logic [63:0] bits;
        int largest;
        largest = double_format ? 2047 : 255;
        bits = encode(1'($urandom), field < 0 ? 0 : field > largest ? largest : field, random_fraction(double_format),
            double_format);
        if (!double_format && $urandom_range(63) == 0) begin
            bits[63:32] = $urandom;
        end
        return bits;
    endfunction

    task automatic random_division(input logic double_format, input logic [2:0] mode, input int delay);
        int largest;
        int bias;
        int field_b;
        int distance; // of the exponent fields
        largest = double_format ? 2047 : 255;
        bias = largest / 2;
        field_b = $urandom_range(largest);
        case ($urandom_range(3))
            0: begin // results around the smallest normal number and below
                field_b = bias + $urandom_range(bias);
                distance = 4 - bias - $urandom_range(double_format ? 62 : 33);
            end

            1: begin // results around the largest finite number
                field_b = $urandom_range(bias);
                distance = bias + 2 - $urandom_range(4);
            end

            2: begin
                distance = $urandom_range(6) - 3;
            end

            default: begin
                distance = $urandom_range(2 * largest) - largest;
            end
        endcase
        operate(1'b0, double_format, mode, random_number(double_format, field_b + distance),
            random_number(double_format, field_b), delay);
    endtask

    task automatic random_root(input logic double_format, input logic [2:0] mode, input int delay);
        logic [63:0] a;
        longint square;
        int largest;
        largest = double_format ? 2047 : 255;
        a = random_number(double_format, $urandom_range(7) == 0 ? 0 : $urandom_range(largest));
        if ($urandom_range(7) != 0) begin
            a = double_format ? {1'b0, a[62:0]} : {a[63:32], 1'b0, a[30:0]};
        end
        // Squares of integers that fit in the format, and the values next to them
        if ($urandom_range(3) == 0) begin
            square = longint'($urandom_range(double_format ? 67108863 : 4095, 1));
            square = square * square;
            a = 64'(round(1'b0, magnitude_t'(square) << 64, 2 * $urandom_range(20) - 84, double_format, 3'd1));
            a = a + 64'($urandom_range(2)) - 64'd1;
        end
        operate(1'b1, double_format, mode, a, {$urandom, $urandom}, delay);
    endtask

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

    initial begin
        int delay;
        repeat (2) begin
            @(negedge clk);
        end
        rst = 1'b0;
        for (int format = 0; format < 2; format++) begin
            for (int mode = 0; mode < 5; mode++) begin
                for (int i = 0; i < 2 * SPECIAL_COUNT; i++) begin
                    operate(1'b1, 1'(format), 3'(mode), special(i, 1'(format)), {$urandom, $urandom}, 0);
                    for (int j = 0; j < 2 * SPECIAL_COUNT; j++) begin
                        operate(1'b0, 1'(format), 3'(mode), special(i, 1'(format)), special(j, 1'(format)), 0);
                    end
                end
            end
        end
        for (int edges = 0; edges < 72; edges++) begin
            for (int by_reset = 0; by_reset < 2; by_reset++) begin
                abandon(edges, 1'(by_reset));
                random_division(1'b1, 3'd0, 0);
            end
        end
        repeat (80000) begin
            delay = $urandom_range(3) == 0 ? $urandom_range(3) : 0;
            random_division(1'($urandom), 3'($urandom_range(4)), delay);
            random_root(1'($urandom), 3'($urandom_range(4)), delay);
        end
        for (int i = 0; i < 5; i++) begin
            assert (flag_counts[i] > 100)
                else begin
                    $fatal(1, "flag %0d set %0d times", i, flag_counts[i]);
                end
        end
        assert (announcements > 100000)
            else begin
                $fatal(1, "finishing preceded only %0d results", announcements);
            end
        $display("PASS: fdiv_tb");
        $finish;
    end
endmodule
