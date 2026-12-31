`include "fpu_pkg.vh"

// Iterative fused multiply-add on one 110-bit adder and one right shifter.
// It also computes the products and narrowing conversions that fp_multiplier
// and fp_adder decline, as a * b + 0 with a zero that has the product's sign.
//
// Pulse start in stage 3 of fp_multiplier with its exact product and the
// addend. done rises with the unrounded result, about 13 cycles later, and
// both hold until release_result. cancel abandons the operation at any time.
module fp_fused (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic cancel,
    input logic release_result,
    input logic is_double,
    input fpu_pkg::fp_round_t rm,
    input logic [105:0] product,
    input logic product_sign, // of a * b before negate_product
    input logic product_inf,
    input logic product_nan,
    input logic product_nv,
    input logic signed [12:0] product_e, // exponent of product[104]
    input logic product_zero, // overrides product
    input logic negate_product,
    input logic negate_addend,
    input fpu_pkg::fp_num_t addend,
    input logic addend_unboxed, // addend is a NaN instead
    output logic done,
    output fpu_pkg::fp_raw_t result
);
    import fpu_pkg::*;

    // The frame's top bit has weight 2**e. The term with the larger exponent,
    // the anchor, starts one place below it, and the other term shifts right by
    // the difference. A sum that cancels more than one place has exponents so
    // close that no bit of either term leaves the frame.
    localparam int W = 110;
    localparam int H = W / 2; // the adder takes one half per cycle

    typedef enum logic [3:0] {
        IDLE,
        POSITION, // normalize the product, then find the exponent difference
        ORDER, // choose the anchor
        ALIGN, // coarse, then fine shift of the other term
        ALIGN_FINE,
        ADD_LOW,
        ADD_HIGH,
        NEGATE_LOW,
        NEGATE_HIGH,
        COUNT,
        LIMIT, // keep the exponent at or above EMIN
        SHIFT, // coarse, then fine shift to that exponent
        SHIFT_FINE,
        COLLECT,
        FINISH
    } state_t;

    state_t state;
    logic double_result;
    fp_round_t round_mode;
    logic p_sign;
    logic p_inf;
    logic p_nan;
    logic [105:0] p; // the anchor from ALIGN on
    logic p_zero;
    logic signed [14:0] p_e;
    fp_num_t c;
    logic c_unboxed;
    logic c_sign;
    logic nv;
    logic special;
    logic special_nan;

    logic [W-1:0] x;
    logic [H-1:0] low_sum;
    logic carry;
    logic lost; // nonzero bits fell below the frame
    logic p_anchors;
    logic subtract;
    logic invert; // the adder complements x
    logic negating;
    logic sign;
    logic signed [14:0] difference; // exponent of p[105] minus the addend's
    logic signed [14:0] opposite; // -difference
    logic negative; // ADD_HIGH left a negative difference
    logic signed [14:0] e;
    logic signed [14:0] room; // places the exponent can fall before reaching EMIN
    logic [6:0] amount;
    logic [6:0] zeros;
    logic zero_result;

    function automatic logic [6:0] saturate(input logic signed [14:0] distance);
        return |distance[14:7] ? 7'd127 : distance[6:0];
    endfunction

    // Shared right shifter, coarse steps in one cycle and fine steps in the
    // next. A left shift reverses the coarse input and the fine output. Each
    // step collects the bits it drops.
    typedef enum logic [1:0] {
        FROM_COARSE,
        FROM_FINE,
        FROM_FINE_REVERSED,
        FROM_SUM
    } source_t;

    source_t x_source; // decoded one state ahead
    logic aligning; // the coarse input is the term to align
    logic reverse_in;
    logic [W-1:0] x_reversed;
    logic [W-1:0] shift_in;
    logic [W-1:0] by_32;
    logic [W-1:0] by_8;
    logic [W-1:0] by_2;
    logic [W-1:0] by_1;
    logic [W-1:0] by_1_reversed;
    logic coarse_lost;
    logic fine_lost;
    for (genvar i = 0; i < W; i++) begin : reverse
        assign x_reversed[i] = x[W-1-i];
        assign by_1_reversed[i] = by_1[W-1-i];
    end
    always_comb begin
        if (aligning) begin
            shift_in = p_anchors ? {1'b0, c.m, 56'b0} : {1'b0, p, 3'b000};
        end
        else begin
            shift_in = reverse_in ? x_reversed : x;
        end
        by_32 = shift_in >> {amount[6:5], 5'b0};
        by_8 = by_32 >> {amount[4:3], 3'b0};
        coarse_lost = |(shift_in[95:0] & ~({96{1'b1}} << {amount[6:5], 5'b0})) ||
            |(by_32[23:0] & ~({24{1'b1}} << {amount[4:3], 3'b0}));
        by_2 = x >> {amount[2:1], 1'b0};
        by_1 = by_2 >> amount[0];
        fine_lost = |(x[5:0] & ~({6{1'b1}} << {amount[2:1], 1'b0})) || (by_2[0] && amount[0]);
    end

    // Subtraction computes anchor - x, less one when x lost bits, so that lost
    // stays a positive remainder. A negative difference is complemented in a
    // second pass.
    logic [W-1:0] term_p;
    logic [W-1:0] term_x;
    logic [H:0] sum_low;
    logic [H:0] sum_high;
    assign term_p = negating ? '0 : {1'b0, p, 3'b000};
    assign term_x = x ^ {W{invert}};
    assign sum_low = {1'b0, term_p[H-1:0]} + {1'b0, term_x[H-1:0]} + (H+1)'(carry);
    assign sum_high = {1'b0, term_p[W-1:H]} + {1'b0, term_x[W-1:H]} + (H+1)'(carry);

    leading_zeros #(.WIDTH(W)) count_zeros (.value(x), .count(zeros));

    logic signed [14:0] lowest;
    assign lowest = double_result ? 15'sd1 : 15'sd897;

    logic ones;
    logic guard_bit;
    logic sticky_bit;
    logic carries;
    logic sticky_wide;
    logic sticky_single;
    always_comb begin
        // With unbounded exponent range the significand gains one place.
        ones = double_result ? &x[W-2:W-54] : &x[W-2:W-25];
        guard_bit = double_result ? x[W-55] : x[W-26];
        sticky_wide = lost || |x[W-55:0];
        sticky_single = sticky_wide || |x[W-27:W-54];
        sticky_bit = double_result ? lost || |x[W-56:0] : sticky_single;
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
                        state <= POSITION;
                    end
                end

                POSITION: begin
                    if (p_zero || p_nan || p[105:104] != '0) begin
                        state <= ORDER;
                    end
                end

                ORDER: begin
                    if (special) begin
                        state <= FINISH;
                        done <= 1'b1;
                    end
                    else begin
                        state <= ALIGN;
                    end
                end

                ADD_HIGH: begin
                    state <= COUNT;
                end

                COUNT: begin
                    state <= negative ? NEGATE_LOW : LIMIT;
                end

                COLLECT: begin
                    state <= FINISH;
                    done <= 1'b1;
                end

                FINISH: begin
                    if (release_result) begin
                        state <= IDLE;
                        done <= 1'b0;
                    end
                end

                default: begin
                    state <= state_t'(state + 4'd1);
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                double_result <= is_double;
                round_mode <= rm;
                p_sign <= product_sign ^ negate_product;
                p_inf <= product_inf;
                p_nan <= product_nan;
                nv <= product_nv;
                p <= product;
                p_zero <= product_zero;
                p_e <= 15'(product_e);
                c <= addend;
                c_sign <= addend.sign ^ negate_addend;
                c_unboxed <= addend_unboxed;
                negating <= 1'b0;
                aligning <= 1'b1;
                reverse_in <= 1'b0;
            end

            POSITION: begin
                if (p_zero) begin
                    p <= '0;
                end
                else if (p[105:104] == '0) begin
                    p <= p << 1;
                    p_e <= p_e - 15'sd1;
                end
                difference <= p_e + 15'sd1 - $signed({2'b0, c.e});
                subtract <= p_sign ^ c_sign;
                opposite <= $signed({2'b0, c.e}) - p_e - 15'sd1;
                nv <= nv || (!c_unboxed && (c.snan || (p_inf && c.inf && (p_sign ^ c_sign) && !p_nan && !c.nan)));
                special <= p_inf || p_nan || c.inf || c.nan || c_unboxed;
                special_nan <= p_nan || c.nan || c_unboxed || (p_inf && c.inf && (p_sign ^ c_sign));
            end

            ORDER: begin
                p_anchors <= c.zero || (!p_zero && difference >= 0);
                amount <= difference[14] ? saturate(opposite) : saturate(difference);
                result.sign <= p_inf ? p_sign : c_sign;
            end

            ALIGN: begin
                lost <= coarse_lost;
                invert <= subtract;
                e <= (p_anchors ? p_e : $signed({2'b0, c.e}) - 15'sd1) + 15'sd2;
                sign <= p_anchors ? p_sign : c_sign;
                if (!p_anchors) begin
                    p <= {c.m, 53'b0};
                end
            end

            ALIGN_FINE: begin
                aligning <= 1'b0;
                lost <= lost || fine_lost;
                carry <= subtract && !lost && !fine_lost;
            end

            ADD_LOW, NEGATE_LOW: begin
                low_sum <= sum_low[H-1:0];
                carry <= sum_low[H];
            end

            ADD_HIGH, NEGATE_HIGH: begin
                sign <= sign ^ negating;
                // No carry out of a subtraction means a negative difference.
                negative <= subtract && !negating && !sum_high[H];
                negating <= 1'b1;
                invert <= 1'b1;
                carry <= !lost;
                room <= e - lowest;
            end

            COUNT: begin
                amount <= zeros;
            end

            LIMIT: begin
                zero_result <= amount == 7'(W) && !lost;
                if ($signed({8'b0, amount}) > room) begin
                    e <= lowest;
                    amount <= saturate(room[14] ? -room : room);
                    reverse_in <= !room[14];
                end
                else begin
                    e <= e - $signed({8'b0, amount});
                    reverse_in <= 1'b1;
                end
            end

            SHIFT: begin
                lost <= lost || (!reverse_in && coarse_lost);
            end

            SHIFT_FINE: begin
                lost <= lost || (!reverse_in && fine_lost);
            end

            COLLECT: begin
                result.m <= x[W-1:W-53];
                result.g <= x[W-54];
                result.s <= double_result ? sticky_wide : sticky_single || x[W-26];
                result.not_tiny <= ones && carries;
                result.e <= zero_result ? EMIN_D : e[12:0];
                if (zero_result) begin
                    // An exact zero is positive, or negative when rounding down,
                    // unless both terms had the same sign.
                    result.sign <= subtract ? round_mode == RDN : p_sign;
                end
                else begin
                    result.sign <= sign;
                end
            end

            default: begin
            end
        endcase
        if (state inside {ALIGN, ALIGN_FINE, ADD_HIGH, NEGATE_HIGH, SHIFT, SHIFT_FINE}) begin
            case (x_source)
                FROM_COARSE: begin
                    x <= by_8;
                end

                FROM_FINE: begin
                    x <= by_1;
                end

                FROM_FINE_REVERSED: begin
                    x <= by_1_reversed;
                end

                default: begin
                    x <= {sum_high[H-1:0], low_sum};
                end
            endcase
        end
        case (state)
            ALIGN: begin
                x_source <= FROM_FINE;
            end

            ALIGN_FINE: begin
                x_source <= FROM_SUM;
            end

            SHIFT: begin
                x_source <= reverse_in ? FROM_FINE_REVERSED : FROM_FINE;
            end

            IDLE, LIMIT: begin
                x_source <= FROM_COARSE;
            end

            default: begin
            end
        endcase
        result.inf <= special && !special_nan;
        result.nan <= special_nan;
        result.nv <= nv;
        result.dz <= 1'b0;
    end
endmodule
