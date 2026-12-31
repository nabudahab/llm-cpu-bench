// Iterative S and D division (two quotient bits per cycle) and square root (one bit
// per cycle). start loads the operands while the unit is idle. done rises with
// result and flags valid and stays high until take or cancel, which return the unit
// to idle.
module fdiv (
    input logic clk,
    input logic rst,
    input logic start,
    input logic is_sqrt,
    input logic is_double,
    input logic [2:0] rounding, // resolved mode
    input logic [63:0] operand_a,
    input logic [63:0] operand_b,
    input logic cancel,
    input logic take,
    output logic busy,          // high from start until take or cancel
    output logic finishing,     // done rises with the next edge; stays low for special results
    output logic done,
    output logic [63:0] result,
    output logic [4:0] flags
);
    typedef enum logic [3:0] {
        IDLE,
        UNPACK,     // detect special operands
        NORMALIZE,  // shift subnormal operands left
        PREPARE,
        ITERATE,
        ALIGN,      // move an S quotient to the top of the register
        DENORMALIZE, // shift a subnormal quotient right
        ROUND,      // decide the increment
        PACK,
        DONE
    } state_t;
    state_t state;

    logic sqrt_op;
    logic double_op;
    logic [2:0] mode;
    logic [63:0] raw_a;
    logic [63:0] raw_b;

    logic sign;
    logic signed [12:0] exponent_a;
    logic signed [12:0] exponent_b;
    logic signed [12:0] exponent;
    logic [52:0] mantissa_a;
    logic [52:0] mantissa_b;
    logic a_not_less;
    logic [53:0] divisor;      // 2b when a >= b, so that the quotient is in [0.5, 1)
    logic [55:0] radicand;     // two integer bits, consumed from the top
    logic [57:0] remainder;    // below the divisor, or at most twice the partial root
    logic [55:0] quotient;     // quotient or root; the leading one ends in bit 55
    logic [55:0] triple;
    logic [5:0] steps;
    logic sticky;

    logic a_nan;
    logic b_nan;
    logic a_inf;
    logic b_inf;
    logic a_zero;
    logic b_zero;
    logic signaling;
    logic sign_a;
    logic sign_b;
    logic exponent_a_zero;
    logic exponent_b_zero;
    logic [63:0] nan_value;
    always_comb begin
        logic boxed_a;
        logic boxed_b;
        logic ones_a;
        logic ones_b;
        logic fraction_a_zero;
        logic fraction_b_zero;
        boxed_a = double_op || &raw_a[63:32];
        boxed_b = double_op || &raw_b[63:32];
        exponent_a_zero = double_op ? raw_a[62:52] == '0 : raw_a[30:23] == '0;
        exponent_b_zero = double_op ? raw_b[62:52] == '0 : raw_b[30:23] == '0;
        ones_a = double_op ? &raw_a[62:52] : &raw_a[30:23];
        ones_b = double_op ? &raw_b[62:52] : &raw_b[30:23];
        fraction_a_zero = double_op ? raw_a[51:0] == '0 : raw_a[22:0] == '0;
        fraction_b_zero = double_op ? raw_b[51:0] == '0 : raw_b[22:0] == '0;
        sign_a = boxed_a && (double_op ? raw_a[63] : raw_a[31]);
        sign_b = boxed_b && (double_op ? raw_b[63] : raw_b[31]);
        a_nan = !boxed_a || (ones_a && !fraction_a_zero);
        b_nan = !sqrt_op && (!boxed_b || (ones_b && !fraction_b_zero));
        a_inf = boxed_a && ones_a && fraction_a_zero;
        b_inf = !sqrt_op && boxed_b && ones_b && fraction_b_zero;
        a_zero = boxed_a && exponent_a_zero && fraction_a_zero;
        b_zero = !sqrt_op && boxed_b && exponent_b_zero && fraction_b_zero;
        signaling = (boxed_a && ones_a && !fraction_a_zero && !(double_op ? raw_a[51] : raw_a[22])) ||
            (!sqrt_op && boxed_b && ones_b && !fraction_b_zero && !(double_op ? raw_b[51] : raw_b[22]));
        nan_value = double_op ? 64'h7ff8000000000000 : 64'hffffffff7fc00000;
    end

    // Division step: compare 4r with d, 2d and 3d and append two bits. Root step:
    // subtract 4q + 1 from 4r plus the next two radicand bits and append one bit.
    logic [57:0] shifted;
    logic [58:0] less_one;
    logic [58:0] less_two;
    logic [58:0] less_three;
    logic [57:0] root_shifted;
    logic [58:0] minuend;
    logic [58:0] subtrahend;
    always_comb begin
        shifted = {remainder[55:0], 2'b00};
        root_shifted = {remainder[55:0], radicand[55:54]};
        minuend = {1'b0, sqrt_op ? root_shifted : shifted};
        subtrahend = {1'b0, sqrt_op ? {quotient, 2'b01} : 58'(divisor)};
        less_one = minuend - subtrahend;
        less_two = {1'b0, shifted} - {4'b0, divisor, 1'b0};
        less_three = {1'b0, shifted} - {3'b0, triple};
    end

    // Rounding of the 56-bit quotient, whose top bit is the leading one unless the
    // result is subnormal.
    logic guard;
    logic rest;
    logic last;
    logic round_up;
    logic [63:0] kept;
    logic [63:0] rounded;
    logic signed [12:0] smallest;
    logic overflow;
    logic to_inf;
    logic normal_after_rounding;
    logic below_guard;
    logic below_rest;
    logic round_up_q;
    logic normal_after_rounding_q;
    logic exponent_high;
    logic exponent_high_q;
    logic largest_q;             // the largest finite magnitude
    logic inexact_q;
    logic [63:0] kept_q;
    function automatic logic rounds_up(input logic [2:0] rounding_mode, input logic negative, input logic odd,
                                       input logic half, input logic lower);
        case (rounding_mode)
            3'd0: begin
                return half && (lower || odd);
            end

            3'd2: begin
                return negative && (half || lower);
            end

            3'd3: begin
                return !negative && (half || lower);
            end

            3'd4: begin
                return half;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction
    always_comb begin
        smallest = double_op ? 13'sd1 : 13'sd897;
        guard = double_op ? quotient[2] : quotient[31];
        rest = sticky || (double_op ? |quotient[1:0] : |quotient[30:0]);
        last = double_op ? quotient[3] : quotient[32];
        round_up = rounds_up(mode, sign, last, guard, rest);
        kept = {quotient[55] ? 12'(exponent - (double_op ? 13'sd0 : 13'sd896)) : 12'd0,
            quotient[54:32], double_op ? quotient[31:3] : 29'b0};
        exponent_high = quotient[55] && exponent >= (double_op ? 13'sd2047 : 13'sd1151);
        // The S fraction ends in ones that pass the increment on.
        rounded = {kept_q[63:29], double_op ? kept_q[28:0] : {29{1'b1}}} + 64'(round_up_q);
        // An increment that carries out of the largest exponent packs as infinity.
        overflow = exponent_high_q || (largest_q && round_up_q);
        to_inf = mode == 3'd0 || mode == 3'd4 || (mode == 3'd2 && sign) || (mode == 3'd3 && !sign);
        // As in fma.sv, tininess is judged after rounding with an unbounded exponent.
        below_guard = double_op ? quotient[1] : quotient[30];
        below_rest = sticky || (double_op ? quotient[0] : |quotient[29:0]);
        normal_after_rounding = (double_op ? &quotient[54:2] : &quotient[54:31]) &&
            rounds_up(mode, sign, 1'b1, below_guard, below_rest);
    end

    assign busy = state != IDLE;
    assign finishing = state == PACK;
    assign done = state == DONE;
    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                sqrt_op <= is_sqrt;
                double_op <= is_double;
                mode <= rounding;
                raw_a <= operand_a;
                raw_b <= operand_b;
                if (start) begin
                    state <= UNPACK;
                end
            end

            UNPACK: begin
                sign <= sqrt_op ? 1'b0 : sign_a ^ sign_b;
                mantissa_a <= {!exponent_a_zero, double_op ? raw_a[51:0] : {raw_a[22:0], 29'b0}};
                mantissa_b <= {!exponent_b_zero, double_op ? raw_b[51:0] : {raw_b[22:0], 29'b0}};
                exponent_a <= double_op ? 13'({raw_a[62:53], raw_a[52] || exponent_a_zero}) :
                    13'({raw_a[30:24], raw_a[23] || exponent_a_zero}) + 13'sd896;
                exponent_b <= double_op ? 13'({raw_b[62:53], raw_b[52] || exponent_b_zero}) :
                    13'({raw_b[30:24], raw_b[23] || exponent_b_zero}) + 13'sd896;
                flags <= '0;
                state <= DONE;
                if (a_nan || b_nan) begin
                    result <= nan_value;
                    flags[4] <= signaling;
                end
                else if ((sqrt_op && sign_a && !a_zero) || (a_inf && b_inf) || (a_zero && b_zero)) begin
                    result <= nan_value;
                    flags[4] <= 1'b1;
                end
                else if (a_inf || b_zero) begin // infinity, or division by zero
                    result <= double_op ? {sign_a ^ (sign_b && !sqrt_op), 63'h7ff0000000000000} :
                        {32'hffffffff, sign_a ^ (sign_b && !sqrt_op), 31'h7f800000};
                    flags[3] <= b_zero && !a_inf;
                end
                else if (a_zero || b_inf) begin
                    result <= double_op ? {sign_a ^ (sign_b && !sqrt_op), 63'b0} :
                        {32'hffffffff, sign_a ^ (sign_b && !sqrt_op), 31'b0};
                end
                else begin
                    state <= NORMALIZE;
                end
            end

            NORMALIZE: begin
                if (!mantissa_a[52]) begin
                    mantissa_a <= mantissa_a << 1;
                    exponent_a <= exponent_a - 13'sd1;
                end
                if (!mantissa_b[52] && !sqrt_op) begin
                    mantissa_b <= mantissa_b << 1;
                    exponent_b <= exponent_b - 13'sd1;
                end
                a_not_less <= mantissa_a >= mantissa_b;
                if (mantissa_a[52] && (mantissa_b[52] || sqrt_op)) begin
                    state <= PREPARE;
                end
            end

            PREPARE: begin
                quotient <= '0;
                sticky <= 1'b0;
                divisor <= a_not_less ? {mantissa_b, 1'b0} : {1'b0, mantissa_b};
                triple <= a_not_less ? {2'b0, mantissa_b, 1'b0} + {1'b0, mantissa_b, 2'b0} :
                    {3'b0, mantissa_b} + {2'b0, mantissa_b, 1'b0};
                if (sqrt_op) begin
                    // An odd unbiased exponent (even exponent_a) doubles the radicand.
                    exponent <= (exponent_a + 13'sd1023) >>> 1;
                    radicand <= exponent_a[0] ? {1'b0, mantissa_a, 2'b0} : {mantissa_a, 3'b0};
                    remainder <= '0;
                    steps <= double_op ? 6'd56 : 6'd26;
                end
                else begin
                    exponent <= exponent_a - exponent_b + (a_not_less ? 13'sd1023 : 13'sd1022);
                    remainder <= 58'(mantissa_a);
                    steps <= double_op ? 6'd28 : 6'd13;
                end
                state <= ITERATE;
            end

            ITERATE: begin
                steps <= steps - 6'd1;
                radicand <= {radicand[53:0], 2'b00};
                if (sqrt_op) begin
                    remainder <= less_one[58] ? root_shifted : less_one[57:0];
                    quotient <= {quotient[54:0], !less_one[58]};
                end
                else if (!less_three[58]) begin
                    remainder <= less_three[57:0];
                    quotient <= {quotient[53:0], 2'b11};
                end
                else if (!less_two[58]) begin
                    remainder <= less_two[57:0];
                    quotient <= {quotient[53:0], 2'b10};
                end
                else if (!less_one[58]) begin
                    remainder <= less_one[57:0];
                    quotient <= {quotient[53:0], 2'b01};
                end
                else begin
                    remainder <= shifted;
                    quotient <= {quotient[53:0], 2'b00};
                end
                if (steps == 6'd1) begin
                    state <= ALIGN;
                end
            end

            ALIGN: begin
                if (!double_op) begin
                    quotient <= {quotient[25:0], 30'b0};
                end
                sticky <= remainder != '0;
                state <= DENORMALIZE;
            end

            DENORMALIZE: begin
                if (exponent >= smallest) begin
                    state <= ROUND;
                end
                else if (smallest - exponent > 13'sd56) begin
                    quotient <= '0;
                    sticky <= 1'b1;
                    exponent <= smallest;
                end
                else begin
                    quotient <= quotient >> 1;
                    sticky <= sticky || quotient[0];
                    exponent <= exponent + 13'sd1;
                end
            end

            ROUND: begin
                round_up_q <= round_up;
                kept_q <= kept;
                normal_after_rounding_q <= normal_after_rounding;
                exponent_high_q <= exponent_high;
                largest_q <= double_op ? &kept[51:0] && &kept[62:53] && !kept[52] : &kept[51:29] && &kept[59:53] && !kept[52];
                inexact_q <= guard || rest;
                state <= PACK;
            end

            PACK: begin
                flags[1] <= !quotient[55] && !normal_after_rounding_q && inexact_q;
                flags[0] <= inexact_q;
                if (overflow) begin
                    flags[2] <= 1'b1;
                    flags[0] <= 1'b1;
                end
                if (exponent_high_q) begin
                    result <= double_op ? {sign, to_inf ? 63'h7ff0000000000000 : 63'h7fefffffffffffff} :
                        {32'hffffffff, sign, to_inf ? 31'h7f800000 : 31'h7f7fffff};
                end
                else begin
                    result <= double_op ? {sign, rounded[62:0]} : {32'hffffffff, sign, rounded[59:29]};
                end
                state <= DONE;
            end

            DONE: begin
            end

            default: begin
                state <= IDLE;
            end
        endcase
        if (cancel || take || rst) begin
            state <= IDLE;
        end
    end
endmodule
