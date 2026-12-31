// Radix-4 restoring divider for DIV, DIVU, REM and REMU. Pulse start with the
// operands; done rises when result is ready and holds until the next start.
// The dividend's and divisor's leading zeros set the number of iterations: a
// quotient of n significant bits takes about n/2 + 4 cycles.
module divider (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic is_signed,
    input logic is_remainder,
    input logic [31:0] dividend,
    input logic [31:0] divisor,
    output logic done,
    output logic [31:0] result
);
    typedef enum logic [2:0] {
        IDLE,
        COUNT, // measure both magnitudes
        ALIGN, // skip the quotient digits that must be zero
        ITERATE,
        FINISH
    } state_t;

    state_t state;
    logic remainder_wanted;
    logic negate_quotient;
    logic negate_remainder;
    logic by_zero;
    logic [31:0] numerator; // bits not yet brought down, left-aligned
    logic [31:0] denominator;
    logic [33:0] remainder;
    logic [31:0] quotient;
    logic [4:0] zeros_n;
    logic [4:0] zeros_d;
    logic [4:0] zeros_n_q;
    logic [4:0] zeros_d_q;
    logic [3:0] steps; // iterations left after this one

    leading_zeros #(.WIDTH(32)) count_numerator (.value(numerator), .count(zeros_n));
    leading_zeros #(.WIDTH(32)) count_denominator (.value(denominator), .count(zeros_d));

    logic [33:0] minuend;
    logic [34:0] less_1;
    logic [34:0] less_2;
    logic [34:0] less_3;
    logic [1:0] digit;
    logic [33:0] next_remainder;
    always_comb begin
        minuend = {remainder[31:0], numerator[31:30]};
        less_1 = {1'b0, minuend} - {3'b0, denominator};
        less_2 = {1'b0, minuend} - {2'b0, denominator, 1'b0};
        less_3 = {1'b0, minuend} - {2'b0, denominator, 1'b0} - {3'b0, denominator};
        if (!less_2[34]) begin
            digit = {1'b1, !less_3[34]};
        end
        else begin
            digit = {1'b0, !less_1[34]};
        end
        case (digit)
            2'd0: begin
                next_remainder = minuend;
            end

            2'd1: begin
                next_remainder = less_1[33:0];
            end

            2'd2: begin
                next_remainder = less_2[33:0];
            end

            default: begin
                next_remainder = less_3[33:0];
            end
        endcase
    end

    // Skipping 2 * skip dividend bits is safe while they stay below the divisor.
    logic [3:0] skip;
    assign skip = zeros_n_q[4:1];

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
        end
        else if (start) begin
            state <= COUNT;
        end
        else begin
            case (state)
                COUNT: begin
                    state <= ALIGN;
                end

                ALIGN: begin
                    state <= by_zero || zeros_n_q > zeros_d_q ? FINISH : ITERATE;
                end

                ITERATE: begin
                    if (steps == '0) begin
                        state <= FINISH;
                    end
                end

                default: begin
                end
            endcase
        end
    end

    // The first iterations bring down the divisor's width of dividend bits at
    // once: they cannot produce a nonzero digit.
    logic [31:0] aligned;
    logic [3:0] width_skip; // two-bit groups below the divisor's top bit
    assign aligned = numerator << {skip, 1'b0};
    assign width_skip = 4'(5'd31 - zeros_d_q) >> 1;
    logic [63:0] split;
    assign split = {32'b0, aligned} << {width_skip, 1'b0};

    always_ff @(posedge clk) begin
        if (start) begin
            remainder_wanted <= is_remainder;
            negate_quotient <= is_signed && (dividend[31] ^ divisor[31]) && divisor != '0;
            negate_remainder <= is_signed && dividend[31];
            by_zero <= divisor == '0;
            numerator <= is_signed && dividend[31] ? -dividend : dividend;
            denominator <= is_signed && divisor[31] ? -divisor : divisor;
        end
        else begin
            case (state)
                COUNT: begin
                    zeros_n_q <= zeros_n;
                    zeros_d_q <= zeros_d;
                    quotient <= '0;
                end

                ALIGN: begin
                    if (by_zero) begin
                        quotient <= '1;
                        remainder <= {2'b0, numerator};
                    end
                    else if (zeros_n_q > zeros_d_q) begin
                        remainder <= {2'b0, numerator};
                    end
                    else begin
                        numerator <= split[31:0];
                        remainder <= {2'b0, split[63:32]};
                        steps <= 4'd15 - skip - width_skip;
                    end
                end

                ITERATE: begin
                    numerator <= numerator << 2;
                    remainder <= next_remainder;
                    quotient <= {quotient[29:0], digit};
                    steps <= steps - 4'd1;
                end

                default: begin
                end
            endcase
        end
    end

    logic [31:0] magnitude;
    logic negate;
    always_comb begin
        magnitude = remainder_wanted ? remainder[31:0] : quotient;
        negate = remainder_wanted ? negate_remainder : negate_quotient;
        result = negate ? -magnitude : magnitude;
        done = state == FINISH;
    end
endmodule
