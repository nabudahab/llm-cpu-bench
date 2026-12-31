// Iterative 32-bit divider, two quotient bits per cycle after skipping the
// dividend's leading zeros. start loads the operands while the unit is idle. done
// rises with result valid and stays high until take or cancel, which return the
// unit to idle.
module divider (
    input logic clk,
    input logic rst,
    input logic start,
    input logic [1:0] funct3,   // div, divu, rem, remu
    input logic [31:0] a,
    input logic [31:0] b,
    input logic cancel,
    input logic take,
    output logic finishing,     // done rises with the next edge
    output logic done,
    output logic [31:0] result
);
    typedef enum logic [2:0] {IDLE, NEGATE, ALIGN, ITERATE, FINISH, DONE} state_t;
    state_t state;
    logic is_signed;
    logic is_remainder;
    logic negate_quotient;
    logic negate_remainder;
    logic [31:0] dividend;     // unread bits at the top, quotient bits at the bottom
    logic [31:0] divisor;
    logic [33:0] triple;
    logic [31:0] remainder;
    logic [3:0] steps;         // iterations left after this one
    logic [5:0] zeros;
    logic [33:0] shifted;
    logic [34:0] less_one;
    logic [34:0] less_two;
    logic [34:0] less_three;

    leading_zeros #(.WIDTH(32)) count_zeros (.value(dividend), .count(zeros));
    always_comb begin
        shifted = {remainder, dividend[31:30]};
        less_one = {1'b0, shifted} - {3'b0, divisor};
        less_two = {1'b0, shifted} - {2'b0, divisor, 1'b0};
        less_three = {1'b0, shifted} - {1'b0, triple};
    end

    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                dividend <= a;
                divisor <= b;
                is_signed <= !funct3[0];
                is_remainder <= funct3[1];
                if (start) begin
                    state <= NEGATE;
                end
            end

            NEGATE: begin
                // A zero divisor gives a quotient of all ones, whatever the signs.
                negate_quotient <= is_signed && dividend[31] != divisor[31] && divisor != '0;
                negate_remainder <= is_signed && dividend[31];
                if (is_signed && dividend[31]) begin
                    dividend <= -dividend;
                end
                if (is_signed && divisor[31]) begin
                    divisor <= -divisor;
                end
                state <= ALIGN;
            end

            ALIGN: begin
                triple <= {2'b0, divisor} + {1'b0, divisor, 1'b0};
                remainder <= '0;
                // A zero divisor needs all sixteen steps to fill the quotient with ones.
                steps <= divisor == '0 ? 4'd15 : zeros[5] ? 4'd0 : 4'd15 - zeros[4:1];
                if (divisor != '0) begin
                    dividend <= dividend << {zeros[4:1] & {4{!zeros[5]}}, 1'b0};
                end
                state <= ITERATE;
            end

            ITERATE: begin
                steps <= steps - 4'd1;
                if (!less_three[34]) begin
                    remainder <= less_three[31:0];
                    dividend <= {dividend[29:0], 2'b11};
                end
                else if (!less_two[34]) begin
                    remainder <= less_two[31:0];
                    dividend <= {dividend[29:0], 2'b10};
                end
                else if (!less_one[34]) begin
                    remainder <= less_one[31:0];
                    dividend <= {dividend[29:0], 2'b01};
                end
                else begin
                    remainder <= shifted[31:0];
                    dividend <= {dividend[29:0], 2'b00};
                end
                if (steps == 4'd0) begin
                    state <= FINISH;
                end
            end

            FINISH: begin
                if (is_remainder) begin
                    result <= negate_remainder ? -remainder : remainder;
                end
                else begin
                    result <= negate_quotient ? -dividend : dividend;
                end
                state <= DONE;
            end

            default: begin
                if (take) begin
                    state <= IDLE;
                end
            end
        endcase
        if (rst || cancel) begin
            state <= IDLE;
        end
    end
    assign finishing = state == FINISH;
    assign done = state == DONE;
endmodule
