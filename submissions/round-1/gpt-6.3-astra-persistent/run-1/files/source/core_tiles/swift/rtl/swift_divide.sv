`include "riscv_pkg.vh"

// Radix-four integer division. Hold request and both operands through
// the rising edge with ready. Active-low asynchronous n_rst cancels work.
// operation is DIV/DIVU/REM/REMU funct3[1:0].
module swift_divide (
    input logic clk,
    input logic n_rst,
    input logic request,
    input logic [1:0] operation,
    input riscv_pkg::word_t a,
    input riscv_pkg::word_t b,
    output logic ready,
    output riscv_pkg::word_t result
);
    import riscv_pkg::*;
    typedef enum logic [1:0] {CAPTURE, DIVIDE, FINISH} state_t;
    state_t state;
    logic [3:0] remaining;
    word_t quotient;
    word_t remainder;
    word_t divisor;
    logic negate;
    logic negative_a;
    logic negative_b;
    word_t magnitude;
    logic [33:0] partial;
    logic [34:0] one;
    logic [34:0] two;
    logic [34:0] three;
    word_t prior_a;
    word_t prior_b;
    logic prior_unsigned;
    logic reusable;
    logic match;
    logic first;
    logic quotient_zero;
    logic fits_four;
    logic fits_twelve;
    logic fits_twenty;

    assign negative_a = !operation[0] && a[31];
    assign negative_b = !operation[0] && b[31];
    assign magnitude = operation[1] ? remainder : quotient;
    assign result = negate ? -magnitude : magnitude;
    assign ready = state == FINISH;

    // The partial remainder is less than four divisors. Each difference
    // has one extra bit to distinguish a borrow from a fitting digit.
    assign partial = {remainder, quotient[31:30]};
    assign one = {1'b0, partial} - {3'b0, divisor};
    assign two = {1'b0, partial} - {2'b0, divisor, 1'b0};
    assign three = {1'b0, partial} - ({3'b0, divisor} + {2'b0, divisor, 1'b0});

    // Initially the quotient register holds the dividend magnitude.
    // If its upper 32-k bits are less than the divisor, all skipped
    // quotient digits are zero. The same prefix is the remainder after
    // skipping those digits. Test three even widths in parallel.
    assign first = remaining == 15;
    assign quotient_zero = quotient < divisor;
    assign fits_four = (quotient >> 4) < divisor;
    assign fits_twelve = (quotient >> 12) < divisor;
    assign fits_twenty = (quotient >> 20) < divisor;

    // Retain both magnitudes for a following DIV/REM pair. CAPTURE
    // becomes reachable again only after both results are complete.
    // Recompute the sign because quotient and remainder differ here.
    assign match = reusable && operation[0] == prior_unsigned && a == prior_a && b == prior_b;
    always_ff @(posedge clk) begin
        if (state == CAPTURE && request) begin
            prior_a <= a;
            prior_b <= b;
            prior_unsigned <= operation[0];
        end
    end

    // CAPTURE takes magnitudes, DIVIDE produces two quotient bits per
    // iteration and FINISH applies the sign to the selected result.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= CAPTURE;
            quotient <= '0;
            remainder <= '0;
            divisor <= '0;
            negate <= 1'b0;
            remaining <= '0;
            reusable <= 1'b0;
        end
        else begin
            case (state)
                CAPTURE: begin
                    if (request) begin
                        reusable <= 1'b1;
                        negate <= operation[1] ? negative_a : negative_a ^ negative_b;
                        if (b == 0) begin
                            quotient <= '1;
                            remainder <= a;
                            negate <= 1'b0;
                            state <= FINISH;
                        end
                        else if (match) begin
                            state <= FINISH;
                        end
                        else begin
                            quotient <= negative_a ? -a : a;
                            remainder <= 0;
                            divisor <= negative_b ? -b : b;
                            remaining <= 15; // 16 groups of two bits, including the last at zero.
                            // A divisor of magnitude one leaves the
                            // dividend magnitude and zero remainder.
                            state <= b == 1 || (negative_b && &b) ? FINISH : DIVIDE;
                        end
                    end
                end

                DIVIDE: begin
                    // After a skip, remaining counts the radix-four
                    // steps after the next one, k/2 - 1.
                    remaining <= remaining - 1'b1;
                    if (first && quotient_zero) begin
                        quotient <= 0;
                        remainder <= quotient;
                        state <= FINISH;
                    end
                    else if (first && fits_four) begin
                        {remainder, quotient} <= {32'b0, quotient} << 28;
                        remaining <= 1;
                    end
                    else if (first && fits_twelve) begin
                        {remainder, quotient} <= {32'b0, quotient} << 20;
                        remaining <= 5;
                    end
                    else if (first && fits_twenty) begin
                        {remainder, quotient} <= {32'b0, quotient} << 12;
                        remaining <= 9;
                    end
                    else if (!three[34]) begin
                        remainder <= three[31:0];
                        quotient <= {quotient[29:0], 2'd3};
                    end
                    else if (!two[34]) begin
                        remainder <= two[31:0];
                        quotient <= {quotient[29:0], 2'd2};
                    end
                    else if (!one[34]) begin
                        remainder <= one[31:0];
                        quotient <= {quotient[29:0], 2'd1};
                    end
                    else begin
                        remainder <= partial[31:0];
                        quotient <= {quotient[29:0], 2'd0};
                    end
                    if (remaining == 0) begin
                        state <= FINISH;
                    end
                end

                default: begin
                    state <= CAPTURE;
                end
            endcase
        end
    end
endmodule
