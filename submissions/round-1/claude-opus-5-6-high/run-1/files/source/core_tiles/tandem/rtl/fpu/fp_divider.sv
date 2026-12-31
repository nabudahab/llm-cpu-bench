`include "fpu_pkg.vh"

// Iterative division and square root. start samples the operands; done rises
// with the unrounded result and both hold until release_result. cancel
// abandons the operation at any time. Each iteration retires two result bits:
// normal operands take 28 (double) or 14 (single) iterations to divide, and 27
// or 13 for a root, whose iterations take two cycles. Subnormal operands and
// results add one cycle per place.
module fp_divider (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic cancel,
    input logic release_result,
    input logic is_sqrt,
    input logic is_double,
    input fpu_pkg::fp_round_t rm,
    input fpu_pkg::fp_num_t a,
    input fpu_pkg::fp_num_t b, // ignored for a square root
    output logic done,
    output fpu_pkg::fp_raw_t result
);
    import fpu_pkg::*;

    typedef enum logic [3:0] {
        IDLE,
        NORMALIZE, // shift subnormal operands
        SETUP,
        TRIPLE, // form the multiple for digit 3; a root repeats this for each digit
        ITERATE,
        COLLECT,
        DENORMALIZE, // shift a result below EMIN
        FINISH
    } state_t;

    state_t state;
    logic root;
    logic double_result;
    fp_round_t round_mode;
    logic sign;
    logic signed [13:0] e_a;
    logic signed [13:0] e_b;
    logic signed [13:0] e;
    logic [52:0] m_a;
    logic [52:0] m_b;
    logic special_inf;
    logic special_nan;
    logic special_zero;
    logic nv;
    logic dz;
    logic [4:0] steps; // iterations left after this one

    // Radix-4 restoring step in units of a double's last place. Division
    // subtracts digit * 4 * divisor. A root Q extended by a digit of weight
    // unit subtracts digit * (2Q + digit * unit); base holds 2Q, whose lowest
    // set bit lies above every multiple of unit used here, so OR adds them. unit
    // stays zero during a division. The remainder stays below base + unit.
    logic [55:0] remainder;
    logic [55:0] base;
    logic [52:0] unit;
    logic [55:0] quotient;
    logic [57:0] minuend;
    logic [57:0] once;
    logic [57:0] twice;
    logic [57:0] triple;
    logic [57:0] otherwise; // remainder source for digit 0, and outside iterations
    logic [58:0] less_1;
    logic [58:0] less_2;
    logic [58:0] less_3;
    logic [1:0] digit;
    logic [55:0] start_value; // initial remainder
    logic [55:0] low_choice; // for digits 0 and 1
    logic [55:0] high_choice; // for digits 2 and 3
    logic [55:0] next_remainder;
    assign start_value = root && !e_a[0] ? {2'b0, m_a, 1'b0} : {3'b0, m_a};
    always_comb begin
        minuend = {remainder, 2'b00};
        once = {2'b0, base} | {5'b0, unit};
        twice = {1'b0, base, 1'b0} | {3'b0, unit, 2'b00};
        less_1 = {1'b0, minuend} - {1'b0, once};
        less_2 = {1'b0, minuend} - {1'b0, twice};
        less_3 = {1'b0, minuend} - {1'b0, triple};
        digit[1] = !less_2[58];
        digit[0] = less_2[58] ? !less_1[58] : !less_3[58];

        // The selects reach the multiplexer without passing through digit.
        otherwise = state == ITERATE ? minuend : {2'b0, start_value};
        low_choice = less_1[58] || state != ITERATE ? otherwise[55:0] : less_1[55:0];
        high_choice = less_3[58] ? less_2[55:0] : less_3[55:0];
        next_remainder = less_2[58] || state != ITERATE ? low_choice : high_choice;
    end

    logic [52:0] m;
    logic g;
    logic g2; // the place below g
    logic s;
    logic signed [13:0] lowest;
    logic signed [13:0] below; // places the result lies below EMIN
    assign lowest = double_result ? 14'sd1 : 14'sd897;

    // With unbounded exponent range the significand gains one place, so g
    // becomes its last place and g2 its guard.
    logic ones; // every kept place below m[52] and g are set
    logic carries;
    assign ones = double_result ? &{m[51:0], g} : &m[51:28];
    always_comb begin
        logic guard_bit;
        logic sticky_bit;
        guard_bit = double_result ? g2 : m[27];
        sticky_bit = double_result ? s : (|m[26:0] || g || g2 || s);
        case (round_mode)
            RNE, RMM: begin
                carries = guard_bit;
            end

            RDN: begin
                carries = sign && (guard_bit || sticky_bit);
            end

            RUP: begin
                carries = !sign && (guard_bit || sticky_bit);
            end

            default: begin
                carries = 1'b0;
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
            done <= 1'b0;
        end
        else if (cancel) begin
            state <= IDLE;
            done <= 1'b0;
        end
        else begin
            case (state)
                IDLE: begin
                    if (start) begin
                        state <= NORMALIZE;
                    end
                end

                NORMALIZE: begin
                    if (special_inf || special_nan || special_zero) begin
                        state <= FINISH;
                        done <= 1'b1;
                    end
                    else if (m_a[52] && (root || m_b[52])) begin
                        state <= SETUP;
                    end
                end

                SETUP: begin
                    state <= TRIPLE;
                end

                TRIPLE: begin
                    state <= ITERATE;
                end

                ITERATE: begin
                    if (steps == '0) begin
                        state <= COLLECT;
                    end
                    else if (root) begin
                        state <= TRIPLE;
                    end
                end

                COLLECT: begin
                    state <= DENORMALIZE;
                end

                DENORMALIZE: begin
                    if (below <= 0) begin
                        state <= FINISH;
                        done <= 1'b1;
                    end
                end

                default: begin
                    if (release_result) begin
                        state <= IDLE;
                        done <= 1'b0;
                    end
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                root <= is_sqrt;
                double_result <= is_double;
                round_mode <= rm;
                m_a <= a.m;
                m_b <= b.m;
                e_a <= {1'b0, a.e};
                e_b <= {1'b0, b.e};
                dz <= 1'b0;
                if (is_sqrt) begin
                    sign <= a.sign && a.zero;
                    special_nan <= a.nan || (a.sign && !a.zero);
                    special_inf <= a.inf && !a.sign;
                    special_zero <= a.zero;
                    nv <= a.snan || (a.sign && !a.zero && !a.nan);
                end
                else begin
                    sign <= a.sign ^ b.sign;
                    special_nan <= a.nan || b.nan || (a.inf && b.inf) || (a.zero && b.zero);
                    special_inf <= a.inf || b.zero;
                    special_zero <= a.zero || b.inf;
                    nv <= a.snan || b.snan ||
                        (!a.nan && !b.nan && ((a.inf && b.inf) || (a.zero && b.zero)));
                    dz <= b.zero && !a.zero && !a.inf && !a.nan;
                end
            end

            NORMALIZE: begin
                if (!m_a[52]) begin
                    m_a <= m_a << 1;
                    e_a <= e_a - 14'sd1;
                end
                if (!m_b[52]) begin
                    m_b <= m_b << 1;
                    e_b <= e_b - 14'sd1;
                end
            end

            SETUP: begin
                remainder <= next_remainder;
                quotient <= '0;
                if (root) begin
                    // Quarter of a radicand between 4 and 16. An odd unbiased
                    // exponent leaves its factor of two in the radicand.
                    e <= (e_a + 14'sd1023) >>> 1;
                    base <= '0;
                    unit <= {1'b1, 52'b0};
                    steps <= double_result ? 5'd26 : 5'd12;
                end
                else begin
                    e <= e_a - e_b + 14'sd1023;
                    base <= {1'b0, m_b, 2'b00};
                    unit <= '0;
                    steps <= double_result ? 5'd27 : 5'd13;
                end
            end

            ITERATE: begin
                remainder <= next_remainder;
                base <= base | ({3'b0, unit} << 1 & {56{digit[0]}}) | ({3'b0, unit} << 2 & {56{digit[1]}});
                unit <= unit >> 2;
                // Single digits enter 28 places higher, which aligns both formats.
                quotient <= {quotient[53:0], digit & {2{double_result}}};
                if (!double_result) begin
                    quotient[29:28] <= digit;
                end
                steps <= steps - 5'd1;
                below <= lowest - e;
            end

            TRIPLE: begin
                triple <= once + ({1'b0, base, 1'b0} | {2'b0, unit, 3'b000});
            end

            COLLECT: begin
                s <= remainder != '0;
                if (root) begin
                    // The root's integer bit is at 53 of base / 2.
                    m <= base[54:2];
                    g <= base[1];
                    g2 <= 1'b0;
                end
                else if (quotient[54]) begin
                    m <= quotient[54:2];
                    g <= quotient[1];
                    g2 <= quotient[0];
                end
                else begin
                    m <= quotient[53:1];
                    g <= quotient[0];
                    g2 <= 1'b0;
                    e <= e - 14'sd1;
                    below <= below + 14'sd1;
                end
            end

            DENORMALIZE: begin
                if (below > 0) begin
                    e <= lowest;
                    below <= below - 14'sd1;
                    if (below > 14'sd60) begin
                        // Everything ends below the sticky place.
                        m <= '0;
                        g <= 1'b0;
                        g2 <= 1'b0;
                        s <= 1'b1;
                        below <= '0;
                    end
                    else begin
                        {m, g, g2} <= {1'b0, m, g};
                        s <= s || g2;
                    end
                end
            end

            default: begin
            end
        endcase
    end

    always_comb begin
        result.sign = sign;
        result.e = e[12:0];
        result.m = m;
        result.g = g;
        result.s = s || g2 || (!double_result && (g || |m[27:0]));
        result.not_tiny = ones && carries;
        result.inf = special_inf && !special_nan;
        result.nan = special_nan;
        result.nv = nv;
        result.dz = dz;
        if (special_zero) begin
            result.e = EMIN_D;
            result.m = '0;
            result.g = 1'b0;
            result.s = 1'b0;
        end
    end
endmodule
