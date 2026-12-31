// Iterative integer divider: two quotient bits per cycle after skipping the
// dividend's leading zeros. start samples the operands while ready is high;
// done holds the result until taken. operation is funct3[1:0]: bit 0 selects
// unsigned, bit 1 the remainder. Division by zero and overflow return the
// values the ISA defines.
module tandem_divider (
    input logic clk,
    input logic n_rst,
    input logic start,
    output logic ready,
    input logic [1:0] operation,
    input logic [4:0] rd,
    input logic [31:0] a,
    input logic [31:0] b,
    output logic done,
    input logic taken,
    output logic [4:0] done_rd,
    output logic [31:0] result
);
    typedef enum logic [2:0] {
        IDLE,
        NEGATE, // magnitudes
        ALIGN,  // move the dividend's leading one to the top, by pairs of bits
        STEP,
        FINISH, // signs
        DONE
    } state_t;
    state_t state;
    logic want_remainder;
    logic is_signed;
    logic a_sign;
    logic b_sign;
    logic negative;
    logic [31:0] quotient; // dividend bits leave at the top, quotient bits enter below
    logic [31:0] divisor;
    logic [33:0] triple;   // 3 * divisor
    logic [31:0] remainder;
    logic [3:0] steps;     // iterations left after this one
    logic [3:0] skip;      // pairs of leading zeros
    assign ready = state == IDLE;
    assign done = state == DONE;

    always_comb begin
        skip = 4'd15;
        for (int pair = 0; pair < 16; pair++) begin
            if (|quotient[2*pair +: 2]) begin
                skip = 4'(15 - pair);
            end
        end
    end

    logic [33:0] partial;
    logic [34:0] minus1;
    logic [34:0] minus2;
    logic [34:0] minus3;
    logic [1:0] digit;
    logic [31:0] next_remainder;
    assign partial = {remainder, quotient[31:30]};
    assign minus1 = {1'b0, partial} - {3'b0, divisor};
    assign minus2 = {1'b0, partial} - {2'b0, divisor, 1'b0};
    assign minus3 = {1'b0, partial} - {1'b0, triple};
    always_comb begin
        if (!minus3[34]) begin
            digit = 2'd3;
            next_remainder = minus3[31:0];
        end
        else if (!minus2[34]) begin
            digit = 2'd2;
            next_remainder = minus2[31:0];
        end
        else if (!minus1[34]) begin
            digit = 2'd1;
            next_remainder = minus1[31:0];
        end
        else begin
            digit = 2'd0;
            next_remainder = partial[31:0];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
        end
        else begin
            case (state)
                IDLE: begin
                    if (start) begin
                        state <= NEGATE;
                    end
                end

                NEGATE: begin
                    state <= ALIGN;
                end

                ALIGN: begin
                    state <= STEP;
                end

                STEP: begin
                    if (steps == 4'd0) begin
                        state <= FINISH;
                    end
                end

                FINISH: begin
                    state <= DONE;
                end

                default: begin
                    if (taken) begin
                        state <= IDLE;
                    end
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                want_remainder <= operation[1];
                is_signed <= !operation[0];
                done_rd <= rd;
                quotient <= a;
                divisor <= b;
                a_sign <= !operation[0] && a[31];
                b_sign <= !operation[0] && b[31];
            end

            NEGATE: begin
                if (a_sign) begin
                    quotient <= -quotient;
                end
                if (b_sign) begin
                    divisor <= -divisor;
                end
                // A zero divisor yields an all-ones quotient whatever the signs.
                negative <= want_remainder ? a_sign : (a_sign ^ b_sign) && divisor != '0;
                remainder <= '0;
            end

            ALIGN: begin
                // A zero divisor needs all sixteen steps for its all-ones quotient.
                if (divisor == '0) begin
                    steps <= 4'd15;
                end
                else begin
                    quotient <= quotient << {skip, 1'b0};
                    steps <= 4'd15 - skip;
                end
                triple <= {2'b0, divisor} + {1'b0, divisor, 1'b0};
            end

            STEP: begin
                remainder <= next_remainder;
                quotient <= {quotient[29:0], digit};
                steps <= steps - 4'd1;
            end

            FINISH: begin
                result <= ((want_remainder ? remainder : quotient) ^ {32{negative}}) + 32'(negative);
            end

            default: begin
                ;
            end
        endcase
    end
endmodule
