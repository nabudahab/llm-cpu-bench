`include "riscv_pkg.vh"

// RV32M divider. COMPACT uses two bits per step and a fixed alignment.
// The full divider skips leading zero digits in radix eight.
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
    localparam int BITS = COMPACT ? 2 : 3;
    localparam int RADIX = 1 << BITS;
    localparam int DIGITS = (32 + BITS - 1) / BITS;
    localparam int WIDTH = BITS * DIGITS;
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
    logic quotient_one;
    logic reuse;
    logic is_unit;
    logic below_two;
    word_t numerator;
    word_t denominator;
    word_t residual;
    logic [WIDTH-1:0] quotient;
    logic [3:0] remaining; // digits after the current one
    word_t magnitude;

    assign negative_a = !kind[0] && dividend[31];
    assign negative_b = !kind[0] && divisor[31];
    // For nonnegative inputs the comparisons can use the X operands
    // directly. Recognize both signed unit divisors before alignment.
    assign is_unit = divisor == 1 || (!kind[0] && divisor == '1);
    assign below_two = !negative_a && !negative_b && (dividend >> 1) < divisor;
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
            quick <= divisor == '0 || is_unit || below_two || reuse;
            zero <= divisor == '0;
            unit_magnitude <= is_unit;
            negative_unit <= negative_b;
            small_unsigned <= below_two;
            quotient_one <= dividend >= divisor;
        end
    end

    // Modular negation also gives the specified INT_MIN / -1 result.
    assign magnitude = remainder_op ? residual : quotient[31:0];
    // Announce a bypass from the captured operands independently of
    // request. A trap can discard it without delaying M's stall decision.
    assign done = state == FINISH || (prepared && quick);
    always_comb begin
        if (zero) begin
            result = remainder_op ? raw_a : '1;
        end
        else if (unit_magnitude) begin
            result = remainder_op ? '0 : (negative_unit ? -raw_a : raw_a);
        end
        else if (small_unsigned) begin
            result = remainder_op ? (quotient_one ? raw_a - raw_b : raw_a) : {31'b0, quotient_one};
        end
        else begin
            result = negate ? -magnitude : magnitude;
        end
    end

    logic small_result;
    word_t prefix;
    logic [WIDTH-1:0] tail;
    logic [3:0] count;

    if (COMPACT) begin : fixed_alignment
        // Feed all digits through STEP to save the prefix shifter.
        assign small_result = 1'b0;
        assign prefix = '0;
        assign tail = numerator;
        assign count = 4'(DIGITS-1);
    end
    else begin : align
        // Choose the shortest tail leaving a residual below D. The omitted
        // digits are zero. A magnitude of zero or one can skip STEP.
        logic [DIGITS:0] fits;
        assign small_result = (numerator >> 1) < denominator;
        assign fits[0] = 1'b0;
        for (genvar i = 1; i <= DIGITS; i++) begin : initial_fit
            assign fits[i] = (numerator >> (BITS*i)) < denominator;
        end

        always_comb begin
            prefix = '0;
            tail = '0;
            count = '0;
            for (int i = 1; i <= DIGITS; i++) begin
                if (fits[i] && !fits[i-1]) begin
                    prefix |= numerator >> (BITS*i);
                    tail |= WIDTH'(numerator) << (WIDTH-BITS*i);
                    count |= 4'(i-1);
                end
            end
        end
    end

    // The partial dividend stays below RADIX times the divisor.
    // At the largest radix that product fits 35 bits. Bit 35 indicates
    // borrow. Adjacent borrows select exactly one digit and residual.
    logic [34:0] triple;
    logic [34:0] five;
    logic [34:0] seven;
    logic [35:0] partial;
    logic [35:0] difference[8];
    logic [RADIX:0] borrow;
    word_t next_residual;
    logic [BITS-1:0] digit;
    assign partial = 36'({residual, quotient[WIDTH-1 -: BITS]});
    assign difference[0] = partial;
    assign difference[1] = partial - {4'b0, denominator};
    assign difference[2] = partial - {3'b0, denominator, 1'b0};
    assign difference[3] = partial - {1'b0, triple};
    assign difference[4] = partial - {2'b0, denominator, 2'b0};
    assign difference[5] = partial - {1'b0, five};
    assign difference[6] = partial - {triple, 1'b0};
    assign difference[7] = partial - {1'b0, seven};
    assign borrow[RADIX] = 1'b1;
    for (genvar i = 0; i < RADIX; i++) begin : subtractions
        assign borrow[i] = difference[i][35];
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
            triple <= {3'b0, denominator} + {2'b0, denominator, 1'b0};
            five <= {3'b0, denominator} + {1'b0, denominator, 2'b0};
            seven <= {denominator, 3'b0} - {3'b0, denominator};
            remaining <= count;
            if (small_result) begin
                quotient <= WIDTH'(numerator >= denominator);
                residual <= numerator < denominator ? numerator : numerator - denominator;
            end
            else begin
                quotient <= tail;
                residual <= prefix;
            end
        end
        else if (state == STEP) begin
            quotient <= {quotient[WIDTH-BITS-1:0], digit};
            residual <= next_residual;
            remaining <= remaining - 1'b1;
        end
    end
endmodule
