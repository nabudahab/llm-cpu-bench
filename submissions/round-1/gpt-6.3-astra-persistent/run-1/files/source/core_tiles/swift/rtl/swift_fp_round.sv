// Round a finite magnitude to binary32 or binary64. Exponent is unbiased.
// Bit 55 is the implicit bit, followed by the fraction and guard, round
// and sticky bits. The caller shifts tiny inputs to the minimum exponent
// and supplies tininess after rounding with an unbounded exponent.
module swift_fp_round (
    input logic wide,
    input logic sign,
    input logic signed [12:0] exponent,
    input logic [55:0] magnitude,
    input logic tiny,
    input logic [2:0] mode,
    output logic [63:0] result,
    output logic [4:0] flags,
    output logic rounds_zero,
    output logic rounds_infinite,
    output logic implicit_bit
);
    logic [52:0] integral;
    logic guard_bit;
    logic tail;
    logic inexact;
    logic increment;
    logic away;
    logic [52:0] increased;
    logic [52:0] rounded;
    logic signed [12:0] biased;
    logic signed [12:0] next_exponent;
    logic signed [12:0] maximum;
    logic carry;
    logic overflow;
    logic normal;
    logic [10:0] field;

    // Place the retained fraction at the low end of one incrementer.
    // A single-precision input discards 29 more bits than a double.
    assign integral = wide ? magnitude[55:3] : {29'b0, magnitude[55:32]};
    assign guard_bit = wide ? magnitude[2] : magnitude[31];
    assign tail = wide ? |magnitude[1:0] : |magnitude[30:0];
    assign inexact = guard_bit || tail;
    assign away = (mode == 2 && sign) || (mode == 3 && !sign);
    assign increment = (mode == 0 && guard_bit && (tail || integral[0])) ||
        (mode == 4 && guard_bit) || (away && inexact);
    // The carry chains run independently of the guard and sticky tests.
    assign increased = integral + 1'b1;
    assign rounded = increment ? increased : integral;
    assign maximum = wide ? 13'sd1023 : 13'sd127;
    assign carry = increment && (wide ? &integral : &integral[23:0]);
    assign biased = exponent + maximum;
    assign next_exponent = exponent + (wide ? 13'sd1024 : 13'sd128);
    assign normal = wide ? integral[52] || (increment && &integral[51:0]) :
        integral[23] || (increment && &integral[22:0]);
    always_comb begin
        field = '0;
        if (normal) begin
            field = carry ? next_exponent[10:0] : biased[10:0];
        end
    end
    assign overflow = exponent > maximum || (exponent == maximum && carry);

    // Classify in parallel with rounding for arithmetic feedback.
    // A carry to the next exponent keeps the implicit bit set.
    assign rounds_zero = integral == 0 && !increment && !overflow;
    assign rounds_infinite = overflow && (mode == 0 || mode == 4 || away);
    assign implicit_bit = normal || overflow;

    // Carry into the implicit bit promotes a subnormal to the least
    // normal value. Overflow rounds toward infinity or the finite bound.
    always_comb begin
        flags = {3'b0, tiny && inexact, inexact};
        result = wide ? {sign, field, rounded[51:0]} :
            {32'hffff_ffff, sign, field[7:0], rounded[22:0]};
        if (overflow) begin
            flags = 5'b00101; // OF and NX
            if (rounds_infinite) begin
                result = wide ? {sign, 63'h7ff0_0000_0000_0000} : {32'hffff_ffff, sign, 31'h7f80_0000};
            end
            else begin
                result = wide ? {sign, 63'h7fef_ffff_ffff_ffff} : {32'hffff_ffff, sign, 31'h7f7f_ffff};
            end
        end
    end
endmodule
