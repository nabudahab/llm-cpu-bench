`include "velocity_float_pkg.vh"

// Final IEEE rounding for F, D and 32-bit integer destinations. Input bit 55
// carries weight 2^exp. Round once after any shift into the subnormal range.
// One result per clk, three register stages. Asynchronous low n_rst discards
// in-flight results. destination, to_int and flags qualify complete.
// A read scheduled one edge after release_fp gets release_rd through
// writeback forwarding on the completion edge, three cycles after release.
module velocity_round (
    input logic clk,
    input logic n_rst,
    input logic valid,
    input velocity_float_pkg::normalized_t number,
    output logic release_fp,
    output logic [4:0] release_rd,
    output logic complete,
    output logic [4:0] destination,
    output logic to_int,
    output logic [63:0] result,
    output logic [4:0] flags
);
    import velocity_float_pkg::*;
    typedef struct packed {
        control_t op;
        logic sign;
        logic tiny;
        logic overflow;
        logic [10:0] exponent;
    } format_t;
    format_t first;
    format_t second;
    logic [1:0] occupied;
    exponent_t minimum;
    exponent_t maximum;
    exponent_t shift;
    logic [5:0] amount;
    logic [55:0] fraction;
    logic [55:0] shifted;
    logic [55:0] discarded;
    logic [55:0] aligned;
    logic carry_in;
    logic inexact;
    logic round_carry;
    logic nonzero;
    logic overflow;
    logic saturate;
    logic magnitude_large;
    logic [31:0] integer_value;
    logic [31:0] limit;
    logic [63:0] float_value;
    logic [63:0] selected;
    flags_t exceptions;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            occupied <= '0;
            complete <= 0;
        end
        else begin
            occupied <= {occupied[0], valid};
            complete <= occupied[1];
        end
    end

    assign release_fp = valid && !number.op.to_int;
    assign release_rd = number.op.rd;
    assign minimum = number.op.wide ? -13'sd1022 : -13'sd126;
    assign maximum = number.op.wide ? 13'sd1023 : 13'sd127;
    assign nonzero = |number.fraction;
    always_comb begin
        // Align the last retained bit at bit 3. Single precision drops
        // another 29 bits, integers place the units bit there directly.
        if (number.op.to_int) begin
            shift = 13'sd52 - number.exp;
        end
        else begin
            shift = number.op.wide ? 0 : 29;
            if (number.exp < minimum) begin
                shift = shift + (minimum - number.exp);
            end
        end
        // Tininess after rounding uses unbounded exponent range. The last
        // binade below the minimum normal can round up out of that range.
        if (number.op.wide) begin
            round_carry = (&number.fraction[55:3]) &&
                increment(number.op.rm, number.sign, number.fraction[3],
                    number.fraction[2], |number.fraction[1:0]);
        end
        else begin
            round_carry = (&number.fraction[55:32]) &&
                increment(number.op.rm, number.sign, number.fraction[32],
                    number.fraction[31], |number.fraction[30:0]);
        end
    end

    always_ff @(posedge clk) begin
        first.op <= number.op;
        first.sign <= number.sign;
        first.tiny <= number.exp < minimum && !(number.exp == minimum - 13'sd1 && round_carry);
        if (number.op.to_int) begin
            first.overflow <= nonzero && number.exp > 31;
        end
        else begin
            first.overflow <= nonzero && (number.exp > maximum || (number.exp == maximum && round_carry));
        end
        // Leave room to add the implicit leading bit to the stored exponent.
        if (number.exp < minimum || !nonzero) begin
            first.exponent <= 0;
        end
        else begin
            first.exponent <= 11'(number.exp - minimum);
        end
        fraction <= number.fraction;
        amount <= |shift[12:6] ? 6'd56 : shift[5:0];
    end

    assign shifted = fraction >> amount;
    assign discarded = fraction & ~(56'hff_ffff_ffff_ffff << amount);
    always_ff @(posedge clk) begin
        second <= first;
        aligned <= {shifted[55:1], shifted[0] || (|discarded)};
    end

    assign carry_in = increment(second.op.rm, second.sign, aligned[3], aligned[2], |aligned[1:0]);
    assign inexact = |aligned[2:0];

    // Test the endpoint before incrementing. At the negative signed limit,
    // 2^31 is still representable. An unsigned negative must round to zero.
    always_comb begin
        if (second.op.unsigned_int) begin
            if (second.sign) begin
                magnitude_large = |aligned[55:3] || carry_in;
            end
            else begin
                magnitude_large = |aligned[55:35] || (carry_in && (&aligned[34:3]));
            end
            limit = second.op.sign ? 32'd0 : 32'hffff_ffff;
        end
        else begin
            if (second.sign) begin
                magnitude_large = |aligned[55:35] || (aligned[34] && ((|aligned[33:3]) || carry_in));
            end
            else begin
                magnitude_large = |aligned[55:34] || (carry_in && (&aligned[33:3]));
            end
            limit = second.op.sign ? 32'h8000_0000 : 32'h7fff_ffff;
        end
    end

    // Negate and round in one carry chain. The floating formats use
    // their hidden bit to add one to the stored exponent at the same time.
    assign integer_value = (aligned[34:3] ^ {32{second.sign}}) + 32'(second.sign != carry_in);
    assign overflow = second.overflow || magnitude_large;
    assign saturate = second.op.rm == RTZ || (second.op.rm == RDN && !second.sign) ||
        (second.op.rm == RUP && second.sign);
    always_comb begin
        if (second.op.wide) begin
            float_value = {second.sign, {second.exponent, 52'd0} + {10'd0, aligned[55:3]} + 63'(carry_in)};
        end
        else begin
            float_value = {32'hffff_ffff, second.sign,
                {second.exponent[7:0], 23'd0} + {7'd0, aligned[26:3]} + 31'(carry_in)};
        end
    end

    always_comb begin
        selected = float_value;
        exceptions = '0;
        if (second.op.to_int) begin
            // Invalid conversion clips and raises NV in place of NX.
            if (second.op.special == INVALID_INT || overflow) begin
                selected = {32'd0, limit};
                exceptions = NV;
            end
            else begin
                selected = {32'd0, integer_value};
                exceptions[0] = inexact;
            end
        end
        else if (second.op.special != FINITE) begin
            exceptions = {second.op.invalid, second.op.div_zero, 3'b000};
            case (second.op.special)
                INFINITY_VALUE: begin
                    selected = infinity(second.op.wide, second.op.sign);
                end

                ZERO_VALUE: begin
                    selected = zero(second.op.wide, second.op.sign);
                end

                default: begin
                    selected = canonical(second.op.wide);
                end
            endcase
        end
        else if (second.overflow) begin
            exceptions = 5'b00101; // OF and NX
            if (saturate) begin
                selected = infinity(second.op.wide, second.sign) - 1'b1;
            end
            else begin
                selected = infinity(second.op.wide, second.sign);
            end
        end
        else begin
            exceptions[1] = second.tiny && inexact;
            exceptions[0] = inexact;
        end
    end

    always_ff @(posedge clk) begin
        destination <= second.op.rd;
        to_int <= second.op.to_int;
        result <= selected;
        flags <= exceptions;
    end
endmodule
