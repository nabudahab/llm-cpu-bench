`include "fpu_pkg.vh"

// Combinational rounding of one unrounded result to single or double.
// packed_value is the register encoding, NaN-boxed for single; number is the
// same value as fp_num_t, for forwarding to an operation of the same format.
// Both the truncated and the incremented significand are formed before the
// rounding decision selects one of them.
module fp_rounder (
    input fpu_pkg::fp_raw_t raw,
    input logic is_double,
    input fpu_pkg::fp_round_t rm,
    input logic exact, // pass exact_value and exact_number instead of rounding
    input logic [63:0] exact_value, // zero unless exact
    input fpu_pkg::fp_num_t exact_number, // zero unless exact
    output logic [63:0] packed_value,
    output fpu_pkg::fp_num_t number,
    output logic [4:0] flags // NV DZ OF UF NX
);
    import fpu_pkg::*;

    typedef enum logic [1:0] {
        TAKE_KEPT,
        TAKE_NEXT,
        TAKE_ZERO,
        TAKE_ONES
    } take_t;

    logic last;
    logic guard;
    logic inexact;
    logic round_up;
    always_comb begin
        last = is_double ? raw.m[0] : raw.m[29];
        guard = is_double ? raw.g : raw.m[28];
        inexact = guard || raw.s;
        case (rm)
            RNE: begin
                round_up = guard && (raw.s || last);
            end

            RDN: begin
                round_up = raw.sign && inexact;
            end

            RUP: begin
                round_up = !raw.sign && inexact;
            end

            RMM: begin
                round_up = guard;
            end

            default: begin
                round_up = 1'b0;
            end
        endcase
    end

    logic [53:0] next; // next[53] is the carry out, which leaves next[51:0] zero
    logic carries;
    logic [12:0] e_next;
    logic [12:0] e_max;
    logic overflow_kept;
    logic overflow_next;
    logic overflow;
    logic to_infinity; // direction of an overflowed result
    logic special;
    logic normal; // the rounded significand has its integer bit
    logic is_zero;
    take_t take;
    take_t take_low; // for the bits below single's last place
    take_t take_e;
    always_comb begin
        // Ones below single's last place carry the increment up to it.
        next = {1'b0, raw.m[52:29], raw.m[28:0] | {29{!is_double}}} + 54'd1;
        carries = &raw.m[52:29] && (!is_double || &raw.m[28:0]);
        e_next = raw.e + 13'd1;
        e_max = is_double ? EMAX_D : EMAX_S;
        overflow_kept = $signed(raw.e) > $signed(e_max);
        overflow_next = overflow_kept || (carries && raw.e == e_max);
        overflow = round_up ? overflow_next : overflow_kept;
        to_infinity = rm == RNE || rm == RMM || (rm == RUP && !raw.sign) || (rm == RDN && raw.sign);
        special = raw.nan || raw.inf;
        normal = raw.m[52] || (round_up && next[52]);
        is_zero = !special && raw.m[52:29] == '0 && (!is_double || raw.m[28:0] == '0) && !round_up;

        if (special || exact) begin
            take = TAKE_ZERO;
        end
        else if (overflow) begin
            take = to_infinity ? TAKE_ZERO : TAKE_ONES;
        end
        else begin
            take = round_up ? TAKE_NEXT : TAKE_KEPT;
        end
        take_low = is_double ? take : TAKE_ZERO;
        if (exact) begin
            take_e = TAKE_ZERO;
        end
        else if (special || overflow) begin
            take_e = TAKE_ONES;
        end
        else begin
            take_e = round_up && carries ? TAKE_NEXT : TAKE_KEPT;
        end
    end

    function automatic logic choose(input take_t from, input logic kept, input logic incremented);
        case (from)
            TAKE_KEPT: begin
                return kept;
            end

            TAKE_NEXT: begin
                return incremented;
            end

            TAKE_ZERO: begin
                return 1'b0;
            end

            default: begin
                return 1'b1;
            end
        endcase
    endfunction

    logic infinite;
    logic [12:0] e_special; // exponent of an infinity, a NaN or the largest finite value
    logic [51:0] kept_field; // fraction field positions of the packed format
    logic [51:0] next_field;
    logic [10:0] e_field;
    logic [7:0] single_e;
    assign infinite = !raw.nan && (raw.inf || (overflow && to_infinity));
    always_comb begin
        e_special = e_max + 13'(special || to_infinity);
        for (int i = 0; i < 13; i++) begin
            number.e[i] = (take_e == TAKE_ONES ? e_special[i] : choose(take_e, raw.e[i], e_next[i])) | exact_number.e[i];
        end
        for (int i = 0; i < 52; i++) begin
            number.m[i] = choose(i < 29 ? take_low : take, raw.m[i], next[i]) | exact_number.m[i];
        end
        number.m[52] = (!exact && (normal || infinite || overflow)) || exact_number.m[52];
        number.sign = exact ? exact_number.sign : raw.sign && !raw.nan;
        number.zero = exact ? exact_number.zero : is_zero;
        number.inf = exact ? exact_number.inf : infinite;
        number.nan = exact ? exact_number.nan : raw.nan;
        number.snan = exact_number.snan;
    end

    always_comb begin
        kept_field = is_double ? raw.m[51:0] : {29'b0, raw.m[51:29]};
        next_field = is_double ? next[51:0] : {29'b0, next[51:29]};
        single_e = {number.e[10], number.e[6:0]}; // rebias by 896 = 7 * 128
        packed_value = exact_value;
        for (int i = 0; i < 52; i++) begin
            packed_value[i] = choose(take, kept_field[i], next_field[i]) | exact_value[i];
        end
        e_field = number.e[10:0] & {11{normal || special || overflow}};
        if (!exact) begin
            packed_value[63:52] = {number.sign, e_field};
        end
        if (!is_double && !exact) begin
            packed_value[63:32] = '1;
            packed_value[31:23] = {number.sign, single_e & {8{normal || special || overflow}}};
        end
        if (raw.nan && !exact) begin
            packed_value = is_double ? NAN_D : NAN_S;
        end
    end

    always_comb begin
        flags = '0;
        flags[4] = raw.nv;
        flags[3] = raw.dz;
        flags[2] = overflow && !special;
        // RISC-V detects tininess after rounding, as if the exponent were unbounded.
        flags[1] = !raw.m[52] && inexact && !raw.not_tiny && !special;
        flags[0] = (inexact || overflow) && !special;
    end
endmodule
