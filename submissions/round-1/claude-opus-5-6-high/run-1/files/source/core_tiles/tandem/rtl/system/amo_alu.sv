// Combinational value that an AMO stores. operation is funct7[6:2].
module amo_alu (
    input logic [4:0] operation,
    input logic [31:0] memory, // value read
    input logic [31:0] operand,
    output logic [31:0] result
);
    logic less;
    assign less = {memory[31] ^ !operation[3], memory[30:0]} < {operand[31] ^ !operation[3], operand[30:0]};
    always_comb begin
        case (operation)
            5'b00000: begin
                result = memory + operand;
            end

            5'b00100: begin
                result = memory ^ operand;
            end

            5'b01000: begin
                result = memory | operand;
            end

            5'b01100: begin
                result = memory & operand;
            end

            5'b10000, 5'b11000: begin // AMOMIN, AMOMINU
                result = less ? memory : operand;
            end

            5'b10100, 5'b11100: begin // AMOMAX, AMOMAXU
                result = less ? operand : memory;
            end

            default: begin // AMOSWAP, SC
                result = operand;
            end
        endcase
    end
endmodule
