`include "riscv_pkg.vh"

// RV32M divider. Each operation skips leading zero nibbles.
// STEP consumes four bits per clk edge or two with COMPACT.
// Prepare captures both operands at the rising clk edge. In the next
// cycle assert request and hold it through done, or discard the operation.
// Sample done and result only with request. Prepare can coincide
// with the preceding response. Kind is funct3[1:0].
// Asynchronous low n_rst abandons work and invalidates both cached results.
module forge_divider #(
    parameter bit COMPACT = 1'b0
) (
    input logic clk,
    input logic n_rst,
    input logic prepare,
    input logic request,
    input logic [1:0] kind,
    input riscv_pkg::word_t dividend,
    input riscv_pkg::word_t divisor,
    output logic done,
    output riscv_pkg::word_t result
);
    import riscv_pkg::*;

    // IDLE can return a cached result, handle division by zero or start a
    // new calculation. STEP appends a digit per edge. FINISH publishes both
    // magnitudes so a following operation can use either of them.
    typedef enum logic [1:0] {IDLE, STEP, FINISH} state_t;
    state_t state;
    localparam int BITS = COMPACT ? 2 : 4;
    localparam int RADIX = 1 << BITS;
    localparam int NIBBLES = 32 / 4;
    localparam int PARTIAL_BITS = 32 + BITS;
    word_t prior_a;
    word_t prior_b;
    logic prior_unsigned;
    logic prior_valid;
    word_t raw_a;
    word_t raw_b;
    logic unsigned_op;
    logic remainder_op;
    logic negative_a;
    logic negative_b;
    logic negate;
    logic quick;
    logic prepared;
    logic zero;
    logic unit_magnitude;
    logic negative_unit;
    logic small_unsigned;
    logic at_least_one;
    logic at_least_two;
    word_t minus_three;
    logic reuse;
    logic is_unit;
    logic below_four;
    word_t numerator;
    word_t denominator;
    word_t residual;
    word_t quotient;
    logic [3:0] remaining; // digits after the current one
    word_t magnitude;

    assign negative_a = !kind[0] && dividend[31];
    assign negative_b = !kind[0] && divisor[31];
    // For nonnegative inputs the comparisons can use the X operands
    // directly. Recognize both signed unit divisors before alignment.
    assign is_unit = divisor == 1 || (!kind[0] && divisor == '1);
    assign below_four = !negative_a && !negative_b && (dividend >> 2) < divisor;
    assign reuse = prior_valid && kind[0] == prior_unsigned &&
        dividend == prior_a && divisor == prior_b;
    always_ff @(posedge clk) begin
        if (prepare) begin
            raw_a <= dividend;
            raw_b <= divisor;
            unsigned_op <= kind[0];
            remainder_op <= kind[1];
            numerator <= negative_a ? -dividend : dividend;
            denominator <= negative_b ? -divisor : divisor;
            negate <= kind[1] ? negative_a : negative_a ^ negative_b;
            quick <= divisor == '0 || is_unit || below_four || reuse;
            zero <= divisor == '0;
            unit_magnitude <= is_unit;
            negative_unit <= negative_b;
            small_unsigned <= below_four;
            at_least_one <= dividend >= divisor;
            at_least_two <= (dividend >> 1) >= divisor;
        end
    end

    // Modular negation also gives the specified INT_MIN / -1 result.
    assign magnitude = remainder_op ? residual : quotient[31:0];
    // Announce a bypass from the captured operands independently of
    // request. A trap can discard it without delaying M's stall decision.
    assign done = state == FINISH || (prepared && quick);

    // For 2D <= A < 4D the divisor is at most 2^31 - 1. The
    // difference A - 3D lies in [-D,D), so its sign fits in bit 31
    // even when 3D alone exceeds a word.
    assign minus_three = raw_a - raw_b - (raw_b << 1);
    always_comb begin
        if (zero) begin
            result = remainder_op ? raw_a : '1;
        end
        else if (unit_magnitude) begin
            result = remainder_op ? '0 : (negative_unit ? -raw_a : raw_a);
        end
        else if (small_unsigned) begin
            if (!at_least_two) begin
                result = remainder_op ? (at_least_one ? raw_a - raw_b : raw_a) : {31'b0, at_least_one};
            end
            else if (minus_three[31]) begin
                result = remainder_op ? raw_a - (raw_b << 1) : 32'd2;
            end
            else begin
                result = remainder_op ? minus_three : 32'd3;
            end
        end
        else begin
            result = negate ? -magnitude : magnitude;
        end
    end

    logic small_result;
    word_t prefix;
    word_t tail;
    logic [3:0] count;
    logic [NIBBLES:0] fits;

    // Keep the largest prefix below D. All skipped quotient nibbles
    // are zero. Each remaining nibble takes one or two steps.
    assign small_result = (numerator >> 1) < denominator;
    assign fits[0] = 1'b0;
    for (genvar i = 1; i <= NIBBLES; i++) begin : initial_fit
        assign fits[i] = (numerator >> (4*i)) < denominator;
    end

    always_comb begin
        prefix = '0;
        tail = '0;
        count = '0;
        for (int i = 1; i <= NIBBLES; i++) begin
            if (fits[i] && !fits[i-1]) begin
                prefix |= numerator >> (4*i);
                tail |= numerator << (32-4*i);
                count |= 4'((4*i)/BITS-1);
            end
        end
    end

    // The partial dividend and every multiple fit PARTIAL_BITS
    // since the old residual is below D. The extra subtraction bit
    // indicates borrow. Adjacent borrows select one digit and residual.
    logic [PARTIAL_BITS-1:0] multiple[1:RADIX-1];
    logic [PARTIAL_BITS-1:0] partial;
    logic [PARTIAL_BITS:0] difference[RADIX];
    logic [RADIX:0] borrow;
    word_t next_residual;
    logic [BITS-1:0] digit;

    assign partial = {residual, quotient[31 -: BITS]};
    assign difference[0] = {1'b0, partial};
    assign borrow[0] = 1'b0;
    assign borrow[RADIX] = 1'b1;
    for (genvar i = 1; i < RADIX; i++) begin : subtractions
        assign difference[i] = {1'b0, partial} - {1'b0, multiple[i]};
        assign borrow[i] = difference[i][PARTIAL_BITS];
    end

    always_comb begin
        digit = '0;
        next_residual = '0;
        for (int i = 0; i < RADIX; i++) begin
            if (borrow[i+1] && !borrow[i]) begin
                digit |= BITS'(i);
                next_residual |= difference[i][31:0];
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
            prior_valid <= 1'b0;
            prepared <= 1'b0;
        end
        else begin
            prepared <= prepare;
            case (state)
                IDLE: begin
                    if (request && !quick) begin
                        state <= small_result ? FINISH : STEP;
                        // The key changes only for an accepted calculation.
                        // It is available to prepare on the FINISH edge.
                        prior_valid <= 1'b1;
                    end
                end

                STEP: begin
                    if (remaining == '0) begin
                        state <= FINISH;
                    end
                end

                default: begin
                    state <= IDLE;
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (state == IDLE && request && !quick) begin
            prior_a <= raw_a;
            prior_b <= raw_b;
            prior_unsigned <= unsigned_op;
            // Form all thresholds during alignment to leave just one
            // subtraction and the residual selector on the feedback path.
            for (int i = 1; i < RADIX; i++) begin
                multiple[i] <= PARTIAL_BITS'(i) * PARTIAL_BITS'(denominator);
            end
            remaining <= count;
            if (small_result) begin
                quotient <= 32'(numerator >= denominator);
                residual <= numerator < denominator ? numerator : numerator - denominator;
            end
            else begin
                quotient <= tail;
                residual <= prefix;
            end
        end
        else if (state == STEP) begin
            quotient <= {quotient[31-BITS:0], digit};
            residual <= next_residual;
            remaining <= remaining - 1'b1;
        end
    end
endmodule
