`timescale 1ns/1ps

// fmisc on a 100 MHz clock with a new operation every cycle, so each result overlaps two
// others. Stimulus: all pairs of special operands in both formats and every operation, then
// random operands that favor special exponents, exponents of 32-bit integers, long runs of
// equal fraction bits, nearly equal pairs and S values without NaN boxing. References:
// comparisons use real arithmetic, and conversions split the exact value into integer and
// fraction. Checks result, or converted for a conversion to integer, and flags two edges
// after the operands, in the five rounding modes.
// Run: make sim source/core_tiles/vela/core.toml BENCH=fmisc_tb
module fmisc_tb;
    typedef enum int {
        FSGNJ, FSGNJN, FSGNJX, FMIN, FMAX, FLE, FLT, FEQ, FCVT_W, FCVT_WU, FMV_X_W, FCLASS, FMV_W_X
    } operation_t;
    localparam int OPERATIONS = 32'(FMV_W_X) + 1;

    localparam logic [4:0] INVALID = 5'b10000;
    localparam logic [4:0] INEXACT = 5'b00001;

    // A finite value is mantissa * 2^exponent.
    typedef struct {
        logic sign;
        bit is_nan;
        bit is_signaling;
        bit is_inf;
        bit is_zero;
        bit is_subnormal;
        logic [52:0] mantissa;
        int exponent;
    } number_t;

    typedef struct {
        bit valid;
        operation_t operation;
        logic is_double;
        logic [2:0] rounding;
        logic [63:0] a;
        logic [63:0] b;
        logic [31:0] source;
        logic [63:0] result;
        logic [4:0] flags;
    } expected_t;

    logic clk = 1'b0;
    logic [4:0] funct5 = '0;
    logic [2:0] funct3 = '0;
    logic [2:0] rounding = '0;
    logic is_double = 1'b0;
    logic is_unsigned = 1'b0;
    logic [63:0] operand_a = '0;
    logic [63:0] operand_b = '0;
    logic [31:0] operand_integer = '0;
    logic [63:0] result;
    logic [31:0] converted;
    logic [4:0] flags;
    expected_t stage [2]; // [1] is due
    int checked = 0;
    int inexact_conversions = 0;

    fmisc DUT (
        .clk(clk), .funct5(funct5), .funct3(funct3), .rounding(rounding), .is_double(is_double),
        .is_unsigned(is_unsigned), .operand_a(operand_a), .operand_b(operand_b),
        .operand_integer(operand_integer), .result(result), .converted(converted), .flags(flags)
    );
    always #5 clk = !clk;

    function automatic logic [63:0] canonical_nan(input logic double_format);
        return double_format ? 64'h7ff8000000000000 : 64'hffffffff7fc00000;
    endfunction

    // An S operand whose upper half is not all ones reads as the canonical NaN.
    function automatic logic [63:0] unbox(input logic [63:0] bits, input logic double_format);
        return (double_format || bits[63:32] == 32'hffffffff) ? bits : canonical_nan(1'b0);
    endfunction

    function automatic number_t decode(input logic [63:0] raw, input logic double_format);
        number_t n;
        logic [63:0] bits;
        int field;
        logic [51:0] fraction;
        bits = unbox(raw, double_format);
        field = double_format ? int'(bits[62:52]) : int'(bits[30:23]);
        fraction = double_format ? bits[51:0] : 52'(bits[22:0]);
        n.sign = double_format ? bits[63] : bits[31];
        n.is_nan = field == (double_format ? 2047 : 255) && fraction != '0;
        n.is_signaling = n.is_nan && !(double_format ? fraction[51] : fraction[22]);
        n.is_inf = field == (double_format ? 2047 : 255) && fraction == '0;
        n.is_zero = field == 0 && fraction == '0;
        n.is_subnormal = field == 0 && fraction != '0;
        n.mantissa = 53'(fraction) + (field == 0 ? 53'd0 : double_format ? 53'd1 << 52 : 53'd1 << 23);
        n.exponent = (field == 0 ? 1 : field) - (double_format ? 1075 : 150);
        return n;
    endfunction

    function automatic real value_of(input number_t n);
        real magnitude;
        magnitude = n.is_inf ? $bitstoreal(64'h7ff0000000000000) : real'(n.mantissa) * (2.0 ** n.exponent);
        return n.sign ? -magnitude : magnitude;
    endfunction

    // Returns {flags, integer}.
    function automatic logic [36:0] reference_conversion(
        input number_t n,
        input logic to_unsigned,
        input logic [2:0] mode
    );
        logic signed [127:0] lowest;
        logic signed [127:0] highest;
        logic signed [127:0] magnitude;
        logic [127:0] fraction;
        logic [127:0] half;
        logic signed [127:0] rounded;
        int shift;
        bit up;
        lowest = to_unsigned ? 128'sd0 : -(128'sd1 <<< 31);
        highest = to_unsigned ? (128'sd1 <<< 32) - 128'sd1 : (128'sd1 <<< 31) - 128'sd1;
        if (n.is_nan || (!n.sign && (n.is_inf || n.exponent > 40))) begin
            return {INVALID, highest[31:0]};
        end
        if (n.is_inf || n.exponent > 40) begin
            return {INVALID, lowest[31:0]};
        end
        // Sixty fraction bits put any smaller value strictly between 0 and one half.
        shift = n.exponent >= 0 ? 0 : n.exponent < -60 ? 60 : -n.exponent;
        magnitude = n.exponent > 0 ? 128'(n.mantissa) << n.exponent : 128'(n.mantissa) >> shift;
        fraction = n.exponent > 0 ? '0 : 128'(n.mantissa) - (magnitude << shift);
        half = (128'd1 << shift) >> 1;
        case (mode)
            3'd0: begin
                up = fraction != '0 && (fraction > half || (fraction == half && magnitude[0]));
            end

            3'd2: begin
                up = fraction != '0 && n.sign;
            end

            3'd3: begin
                up = fraction != '0 && !n.sign;
            end

            3'd4: begin
                up = fraction != '0 && fraction >= half;
            end

            default: begin
                up = 1'b0;
            end
        endcase
        rounded = magnitude + 128'(up);
        rounded = n.sign ? -rounded : rounded;
        if (rounded < lowest) begin
            return {INVALID, lowest[31:0]};
        end
        if (rounded > highest) begin
            return {INVALID, highest[31:0]};
        end
        return {fraction != '0 ? INEXACT : 5'b0, rounded[31:0]};
    endfunction

    function automatic logic [31:0] reference_class(input number_t n);
        if (n.is_nan) begin
            return n.is_signaling ? 32'h100 : 32'h200;
        end
        if (n.is_inf) begin
            return n.sign ? 32'h001 : 32'h080;
        end
        if (n.is_zero) begin
            return n.sign ? 32'h008 : 32'h010;
        end
        if (n.is_subnormal) begin
            return n.sign ? 32'h004 : 32'h020;
        end
        return n.sign ? 32'h002 : 32'h040;
    endfunction

    function automatic logic [63:0] with_sign(input logic [63:0] bits, input logic sign, input logic double_format);
        return double_format ? {sign, bits[62:0]} : {bits[63:32], sign, bits[30:0]};
    endfunction

    // Returns the operation with its result and flags filled in.
    function automatic expected_t predict(input expected_t operation);
        expected_t e;
        number_t a;
        number_t b;
        logic [63:0] a_bits;
        logic [63:0] b_bits;
        bit any_nan;
        bit any_signaling;
        bit a_first;
        e = operation;
        a_bits = unbox(e.a, e.is_double);
        b_bits = unbox(e.b, e.is_double);
        a = decode(e.a, e.is_double);
        b = decode(e.b, e.is_double);
        any_nan = a.is_nan || b.is_nan;
        any_signaling = a.is_signaling || b.is_signaling;
        e.result = '0;
        e.flags = '0;
        case (e.operation)
            FSGNJ: begin
                e.result = with_sign(a_bits, b.sign, e.is_double);
            end

            FSGNJN: begin
                e.result = with_sign(a_bits, !b.sign, e.is_double);
            end

            FSGNJX: begin
                e.result = with_sign(a_bits, a.sign ^ b.sign, e.is_double);
            end

            FMIN, FMAX: begin
                e.flags = any_signaling ? INVALID : '0;
                a_first = (a.is_zero && b.is_zero) ? a.sign : value_of(a) < value_of(b);
                if (a.is_nan && b.is_nan) begin
                    e.result = canonical_nan(e.is_double);
                end
                else if (any_nan) begin
                    e.result = a.is_nan ? b_bits : a_bits;
                end
                else begin
                    e.result = a_first == (e.operation == FMIN) ? a_bits : b_bits;
                end
            end

            FLE: begin
                e.result = 64'(!any_nan && value_of(a) <= value_of(b));
                e.flags = any_nan ? INVALID : '0;
            end

            FLT: begin
                e.result = 64'(!any_nan && value_of(a) < value_of(b));
                e.flags = any_nan ? INVALID : '0;
            end

            FEQ: begin
                e.result = 64'(!any_nan && value_of(a) == value_of(b));
                e.flags = any_signaling ? INVALID : '0;
            end

            FCVT_W, FCVT_WU: begin
                {e.flags, e.result[31:0]} = reference_conversion(a, e.operation == FCVT_WU, e.rounding);
            end

            FMV_X_W: begin
                e.result = 64'(e.a[31:0]);
            end

            FCLASS: begin
                e.result = 64'(reference_class(a));
            end

            default: begin // FMV_W_X
                e.result = {32'hffffffff, e.source};
            end
        endcase
        return e;
    endfunction

    function automatic logic [4:0] funct5_of(input operation_t operation);
        case (operation)
            FSGNJ, FSGNJN, FSGNJX: begin
                return 5'h04;
            end

            FMIN, FMAX: begin
                return 5'h05;
            end

            FLE, FLT, FEQ: begin
                return 5'h14;
            end

            FCVT_W, FCVT_WU: begin
                return 5'h18;
            end

            FMV_X_W, FCLASS: begin
                return 5'h1c;
            end

            default: begin // FMV_W_X
                return 5'h1e;
            end
        endcase
    endfunction

    // Conversions carry the rounding mode in funct3 of the instruction.
    function automatic logic [2:0] funct3_of(input operation_t operation, input logic [2:0] mode);
        case (operation)
            FSGNJN, FMAX, FLT, FCLASS: begin
                return 3'd1;
            end

            FSGNJX, FEQ: begin
                return 3'd2;
            end

            FCVT_W, FCVT_WU: begin
                return mode;
            end

            default: begin
                return 3'd0;
            end
        endcase
    endfunction

    task automatic check_due();
        logic [63:0] observed;
        bit is_conversion;
        bit is_integer;
        is_conversion = stage[1].operation inside {FCVT_W, FCVT_WU};
        is_integer = stage[1].operation inside {FLE, FLT, FEQ, FMV_X_W, FCLASS};
        observed = is_conversion ? 64'(converted) : is_integer ? 64'(result[31:0]) : result;
        assert (observed === stage[1].result && flags === stage[1].flags)
            else begin
                $fatal(1, "%s double %b mode %0d a %h b %h integer %h: %h flags %b, expected %h flags %b",
                    stage[1].operation.name(), stage[1].is_double, stage[1].rounding, stage[1].a, stage[1].b,
                    stage[1].source, observed, flags, stage[1].result, stage[1].flags);
            end
        checked++;
        inexact_conversions += 32'(is_conversion && flags == INEXACT);
    endtask

    // Checks the operation that is due and starts another one.
    task automatic start(
        input operation_t operation,
        input logic double_format,
        input logic [2:0] mode,
        input logic [63:0] a,
        input logic [63:0] b
    );
        @(negedge clk);
        if (stage[1].valid) begin
            check_due();
        end
        stage[1] = stage[0];
        stage[0].valid = 1'b1;
        stage[0].operation = operation;
        stage[0].is_double = double_format && !(operation inside {FMV_X_W, FMV_W_X});
        stage[0].rounding = mode;
        stage[0].a = a;
        stage[0].b = b;
        stage[0].source = $urandom;
        stage[0] = predict(stage[0]);
        funct5 = funct5_of(operation);
        funct3 = funct3_of(operation, mode);
        rounding = mode;
        is_double = stage[0].is_double;
        is_unsigned = operation == FCVT_WU;
        operand_a = a;
        operand_b = b;
        operand_integer = stage[0].source;
    endtask

    function automatic logic [51:0] random_fraction(input int width);
        logic [51:0] value;
        int position;
        value = 52'({$urandom, $urandom});
        position = $urandom_range(width);
        case ($urandom_range(6))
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

    function automatic logic [63:0] random_number(input logic double_format);
        int largest;
        int bias;
        int field;
        logic [63:0] bits;
        largest = double_format ? 2047 : 255;
        bias = double_format ? 1023 : 127;
        case ($urandom_range(9))
            0: begin
                field = 0;
            end

            1: begin
                field = largest;
            end

            2: begin
                field = largest - 1 - $urandom_range(1);
            end

            3: begin
                field = $urandom_range(largest);
            end

            4: begin
                field = bias + 30 + $urandom_range(2); // around 2^31 and 2^32
            end

            default: begin
                field = bias - 3 + $urandom_range(36);
            end
        endcase
        if (double_format) begin
            bits = {1'($urandom), 11'(field), random_fraction(52)};
        end
        else begin
            bits = {32'hffffffff, 1'($urandom), 8'(field), 23'(random_fraction(23))};
            if ($urandom_range(31) == 0) begin
                bits[63:32] = 32'hffffffff ^ (32'd1 << $urandom_range(31));
            end
        end
        return bits;
    endfunction

    localparam int SPECIAL_COUNT = 18;
    // Magnitudes in S and D: zero, smallest and largest subnormal, smallest normal, halves,
    // one, neighbors of 2^31 and 2^32, largest finite, infinity, signaling and quiet NaN.
    localparam logic [30:0] SPECIAL_S [SPECIAL_COUNT] = '{
        31'h00000000, 31'h00000001, 31'h007fffff, 31'h00800000, 31'h3effffff, 31'h3f000000, 31'h3f800000,
        31'h3fc00000, 31'h40200000, 31'h4effffff, 31'h4f000000, 31'h4f7fffff, 31'h4f800000, 31'h7f7fffff,
        31'h7f800000, 31'h7f800001, 31'h7fbfffff, 31'h7fc00000
    };
    localparam logic [62:0] SPECIAL_D [SPECIAL_COUNT] = '{
        63'h0000000000000000, 63'h0000000000000001, 63'h000fffffffffffff, 63'h0010000000000000,
        63'h3fdfffffffffffff, 63'h3fe0000000000000, 63'h3ff0000000000000, 63'h41dfffffffc00000,
        63'h41dfffffffe00000, 63'h41dfffffffdfffff, 63'h41e0000000000000, 63'h41e0000000100000,
        63'h41efffffffe00000, 63'h41effffffff00000, 63'h7fefffffffffffff, 63'h7ff0000000000000,
        63'h7ff0000000000001, 63'h7ff8000000000000
    };

    function automatic logic [63:0] special(input int index, input logic double_format);
        logic sign;
        sign = index >= SPECIAL_COUNT;
        return double_format ? {sign, SPECIAL_D[index % SPECIAL_COUNT]} :
            {32'hffffffff, sign, SPECIAL_S[index % SPECIAL_COUNT]};
    endfunction

    initial begin
        logic [63:0] a;
        logic [63:0] b;
        logic double_format;
        for (int operation = 0; operation < OPERATIONS; operation++) begin
            for (int format = 0; format < 2; format++) begin
                for (int i = 0; i < 2 * SPECIAL_COUNT; i++) begin
                    for (int j = 0; j < 2 * SPECIAL_COUNT; j++) begin
                        start(operation_t'(operation), 1'(format), 3'(j % 5), special(i, 1'(format)),
                            special(j, 1'(format)));
                    end
                end
            end
        end
        repeat (400000) begin
            double_format = 1'($urandom);
            a = random_number(double_format);
            case ($urandom_range(5))
                0: begin
                    b = a;
                end

                1: begin
                    b = a ^ 64'd1;
                end

                2: begin
                    b = with_sign(a, 1'($urandom), double_format);
                end

                default: begin
                    b = random_number(double_format);
                end
            endcase
            start(operation_t'($urandom_range(OPERATIONS - 1)), double_format, 3'($urandom_range(4)), a, b);
        end
        repeat (2) begin
            start(FMV_W_X, 1'b0, 3'd0, '0, '0); // brings out the last two results
        end
        assert (checked > 400000 && inexact_conversions > 5000)
            else begin
                $fatal(1, "only %0d results and %0d inexact conversions", checked, inexact_conversions);
            end
        $display("PASS: fmisc_tb");
        $finish;
    end
endmodule
