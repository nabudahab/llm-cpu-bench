`include "forge_fp_pkg.vh"

// Shared RISC-V normalization, rounding and integer conversion. The caller
// pipelines tags and specials through the same five rising clk edges. The
// top bit has unbiased exponent top_exp. Bit zero includes lost bits.
// Round once, including any shift into the subnormal or integer range.
module forge_round (
    input logic clk,
    input logic [109:0] magnitude,
    input logic signed [12:0] top_exp,
    input logic negative,
    input logic single_precision,
    input logic to_integer,
    input logic unsigned_word,
    input logic [2:0] mode,
    output logic [63:0] result,
    output logic [4:0] flags
);
    typedef logic signed [12:0] exponent_t;
    typedef struct packed {
        logic sign_bit;
        logic is_single;
        logic integer_op;
        logic unsigned_op;
        logic [2:0] rm;
    } control_t;

    localparam exponent_t SINGLE_MIN = -126;
    localparam exponent_t DOUBLE_MIN = -1022;

    // Shift right, merging every discarded one into the sticky bit.
    function automatic logic [55:0] shift_jam(input logic [55:0] bits, input logic [5:0] count);
        logic [55:0] value;
        logic sticky;
        value = bits;
        sticky = 1'b0;
        for (int i = 0; i < 6; i++) begin
            if (count[i]) begin
                sticky |= |(value << (56 - (1 << i)));
                value = value >> (1 << i);
            end
        end
        value[0] |= sticky;
        return value;
    endfunction

    function automatic logic increment(
        input control_t control,
        input logic low,
        input logic guard,
        input logic rest
    );
        case (control.rm)
            3'd0: begin // nearest, ties to even
                return guard && (low || rest);
            end

            3'd2: begin // toward minus infinity
                return control.sign_bit && (guard || rest);
            end

            3'd3: begin // toward plus infinity
                return !control.sign_bit && (guard || rest);
            end

            3'd4: begin // nearest, ties away from zero
                return guard;
            end

            default: begin // toward zero
                return 1'b0;
            end
        endcase
    endfunction

    control_t n;
    exponent_t n_exponent;
    exponent_t n_top;
    exponent_t n_offset;
    exponent_t n_distance;
    logic [109:0] n_bits;
    logic [6:0] n_shift;
    logic [109:0] normalized;
    logic [6:0] distance;
    logic n_zero;

    assign distance = forge_fp_pkg::leading({magnitude, 2'b0});
    assign normalized = n_bits << n_shift;
    assign n_exponent = n_top - exponent_t'({6'b0, n_shift});
    assign n_distance = n_offset + exponent_t'({6'b0, n_shift});

    always_ff @(posedge clk) begin
        n <= {negative, single_precision, to_integer, unsigned_word, mode};
        n_bits <= magnitude;
        n_shift <= distance;
        n_zero <= magnitude == 0;
        n_top <= top_exp;
        n_offset <= (to_integer ? 13'sd31 : (single_precision ? SINGLE_MIN : DOUBLE_MIN)) - top_exp;
    end

    control_t s;
    exponent_t s_exponent;
    logic [55:0] s_bits;
    logic [5:0] s_shift;
    logic s_below;
    logic s_edge;
    logic s_zero;
    logic s_tiny;
    logic s_recovers;

    always_ff @(posedge clk) begin
        s <= n;
        s_bits <= {normalized[109:55], |normalized[54:0]};
        s_exponent <= n_exponent;
        s_below <= n_distance > 0;
        s_edge <= n_distance == 1;
        s_zero <= n_zero;
        if (n_distance <= 0) begin
            s_shift <= '0;
        end
        else if (n_distance >= 56) begin
            s_shift <= 56;
        end
        else begin
            s_shift <= n_distance[5:0];
        end
    end

    // Tininess after rounding uses an unbounded exponent for this test.
    // Just below the normal range, rounding can carry across the boundary.
    always_comb begin
        if (s.is_single) begin
            s_recovers = &s_bits[55:32] && increment(s, 1'b1, s_bits[31], |s_bits[30:0]);
        end
        else begin
            s_recovers = &s_bits[55:3] && increment(s, 1'b1, s_bits[2], |s_bits[1:0]);
        end
        s_tiny = s_below && !(s_edge && s_recovers);
    end

    control_t r;
    logic [55:0] r_bits;
    exponent_t r_exponent;
    logic r_below;
    logic r_tiny;
    logic r_zero;
    logic [52:0] significand;
    logic guard_bit;
    logic trailing;
    logic round_up;

    always_ff @(posedge clk) begin
        r <= s;
        r_bits <= shift_jam(s_bits, s_shift);
        r_exponent <= s_exponent;
        r_below <= s_below;
        r_tiny <= s_tiny;
        r_zero <= s_zero;
    end

    always_comb begin
        if (r.integer_op) begin
            significand = 53'(r_bits[55:24]);
            guard_bit = r_bits[23];
            trailing = |r_bits[22:0];
        end
        else if (r.is_single) begin
            significand = 53'(r_bits[55:32]);
            guard_bit = r_bits[31];
            trailing = |r_bits[30:0];
        end
        else begin
            significand = r_bits[55:3];
            guard_bit = r_bits[2];
            trailing = |r_bits[1:0];
        end
        round_up = increment(r, significand[0], guard_bit, trailing);
    end

    control_t p;
    logic [53:0] rounded;
    logic [10:0] base;
    logic below;
    logic inexact;
    logic tiny;
    logic too_large;
    logic at_limit;
    logic infinity;
    exponent_t maximum;

    assign maximum = r.integer_op ? 13'sd31 : (r.is_single ? 13'sd127 : 13'sd1023);

    always_ff @(posedge clk) begin
        p <= r;
        rounded <= {1'b0, significand} + 54'(round_up);
        below <= r_below || r_zero;
        base <= r_exponent[10:0] + (r.is_single ? 11'd127 : 11'd1023);
        inexact <= guard_bit || trailing;
        tiny <= r_tiny;
        too_large <= !r_zero && r_exponent > maximum;
        at_limit <= !r_zero && r_exponent == maximum;
        infinity <= r.rm == 0 || r.rm == 4 || (r.rm == 2 && r.sign_bit) ||
            (r.rm == 3 && !r.sign_bit);
    end

    logic carry;
    logic normal;
    logic [10:0] biased;
    logic overflow;
    logic invalid;
    logic [31:0] limit;
    logic [31:0] word_result;
    always_comb begin
        carry = p.is_single ? rounded[24] : rounded[53];
        normal = p.is_single ? rounded[23] : rounded[52];
        biased = below ? 11'(normal) : base + 11'(carry);
        overflow = too_large || (at_limit && carry);
        if (p.unsigned_op) begin
            limit = p.sign_bit ? 32'h00000000 : 32'hffffffff;
        end
        else begin
            limit = p.sign_bit ? 32'h80000000 : 32'h7fffffff;
        end
        invalid = too_large || rounded[32:0] > {1'b0, limit};
        word_result = p.sign_bit ? -rounded[31:0] : rounded[31:0];
    end

    // Suppress NX on an invalid integer conversion. A floating overflow
    // always sets NX, including when directed rounding selects max finite.
    always_ff @(posedge clk) begin
        if (p.integer_op) begin
            flags <= {invalid, 3'b0, !invalid && inexact};
            result <= {32'b0, invalid ? limit : word_result};
        end
        else if (overflow) begin
            flags <= 5'b00101; // OF | NX
            if (p.is_single) begin
                result <= {32'hffffffff, p.sign_bit, infinity ? 31'h7f800000 : 31'h7f7fffff};
            end
            else begin
                result <= {p.sign_bit, infinity ? 63'h7ff0000000000000 : 63'h7fefffffffffffff};
            end
        end
        else begin
            flags <= {3'b0, tiny && inexact, inexact};
            if (p.is_single) begin
                result <= {32'hffffffff, p.sign_bit, biased[7:0], rounded[22:0]};
            end
            else begin
                result <= {p.sign_bit, biased, rounded[51:0]};
            end
        end
    end
endmodule
