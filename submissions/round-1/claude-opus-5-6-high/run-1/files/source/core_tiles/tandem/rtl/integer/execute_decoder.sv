`include "tandem_pkg.vh"

// Combinational controls and immediates of one legal instruction. immediate is
// operand b of the ALU, including the link address of a jump; offset is the
// displacement of a load, store or JALR; branch_offset that of a branch or JAL.
module execute_decoder (
    input logic [31:0] instruction,
    input logic [31:2] link, // address of the next sequential instruction
    output tandem_pkg::execute_t control,
    output logic [31:0] immediate,
    output logic [11:0] offset,
    output logic [31:0] branch_offset
);
    import tandem_pkg::*;

    logic [6:0] opcode;
    logic [2:0] funct3;
    logic [6:0] funct7;
    logic is_register; // OP, as opposed to OP-IMM
    logic zbb_unary;
    assign opcode = instruction[6:0];
    assign funct3 = instruction[14:12];
    assign funct7 = instruction[31:25];
    assign is_register = opcode[5];
    assign zbb_unary = !is_register && funct3 == 3'd1 && funct7 == 7'b0110000;

    execute_t decoded; // without the fields that repeat others
    always_comb begin
        decoded = '0;
        decoded.alu.select = ALU_ADD;
        decoded.alu.misc = MISC_SLT;
        decoded.slow_op = MULDIV_MUL;
        decoded.size = funct3[1:0];
        decoded.is_unsigned = funct3[2];
        decoded.compare_signed = !funct3[1];
        case (opcode)
            7'b0110111: begin // LUI
                decoded.alu.select = ALU_LOGIC;
                decoded.alu.logic_op = LOGIC_B;
                decoded.b_is_immediate = 1'b1;
            end

            7'b0010111: begin // AUIPC
                decoded.a_is_pc = 1'b1;
                decoded.b_is_immediate = 1'b1;
            end

            7'b1101111, 7'b1100111: begin // JAL, JALR
                decoded.alu.select = ALU_LOGIC;
                decoded.alu.logic_op = LOGIC_B;
                decoded.b_is_immediate = 1'b1;
                decoded.jump = 1'b1;
                decoded.jump_register = !instruction[3];
            end

            7'b1100011: begin // branches
                decoded.branch = 1'b1;
            end

            7'b0000011, 7'b0000111: begin // loads
                decoded.load = 1'b1;
                decoded.float = opcode[2];
            end

            7'b0100011, 7'b0100111: begin // stores
                decoded.store = 1'b1;
                decoded.float = opcode[2];
            end

            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111, 7'b1010011: begin
                decoded.float = 1'b1;
            end

            default: begin // OP, OP-IMM
                decoded.b_is_immediate = !is_register;
                case (funct3)
                    3'd0: begin
                        decoded.alu.select = ALU_ADD;
                        decoded.alu.subtract = is_register && funct7[5];
                    end

                    3'd1: begin
                        decoded.alu.select = ALU_SHIFT;
                        decoded.alu.shift_left = 1'b1;
                        decoded.alu.rotate = funct7[5];
                    end

                    3'd5: begin
                        decoded.alu.select = ALU_SHIFT;
                        decoded.alu.shift_arithmetic = funct7[5];
                        decoded.alu.rotate = funct7[4];
                    end

                    3'd2, 3'd3: begin
                        decoded.alu.select = ALU_MISC;
                        decoded.alu.misc = MISC_SLT;
                        decoded.compare_signed = !funct3[0];
                    end

                    3'd4: begin
                        decoded.alu.select = ALU_LOGIC;
                        decoded.alu.logic_op = LOGIC_XOR;
                    end

                    3'd6: begin
                        decoded.alu.select = ALU_LOGIC;
                        decoded.alu.logic_op = LOGIC_OR;
                    end

                    default: begin
                        decoded.alu.select = ALU_LOGIC;
                        decoded.alu.logic_op = LOGIC_AND;
                    end
                endcase

                if (zbb_unary) begin
                    decoded.alu.select = ALU_MISC;
                    decoded.alu.misc = instruction[20] ? MISC_SEXT_H : MISC_SEXT_B;
                    decoded.is_slow = !instruction[22];
                    case (instruction[21:20])
                        2'd0: begin
                            decoded.slow_op = MULDIV_CLZ;
                        end

                        2'd1: begin
                            decoded.slow_op = MULDIV_CTZ;
                        end

                        default: begin
                            decoded.slow_op = MULDIV_CPOP;
                        end
                    endcase
                end
                else if (funct3[1:0] == 2'd1 && funct7 inside {7'b0010100, 7'b0100100, 7'b0110100}) begin
                    if (funct3[2] && funct7 == 7'b0100100) begin // BEXT
                        decoded.alu.shift_arithmetic = 1'b0;
                        decoded.alu.extract = 1'b1;
                    end
                    else if (!funct3[2]) begin // BSET, BCLR, BINV
                        decoded.alu.select = ALU_LOGIC;
                        decoded.alu.single_bit = 1'b1;
                        decoded.alu.invert_b = funct7 == 7'b0100100;
                        case (funct7[6:4])
                            3'b001: begin
                                decoded.alu.logic_op = LOGIC_OR;
                            end

                            3'b010: begin
                                decoded.alu.logic_op = LOGIC_AND;
                            end

                            default: begin
                                decoded.alu.logic_op = LOGIC_XOR;
                            end
                        endcase
                    end
                    else if (!is_register) begin // ORC.B (0x287) and REV8 (0x698)
                        decoded.alu.select = ALU_MISC;
                        decoded.alu.misc = funct7[5] ? MISC_REV8 : MISC_ORC_B;
                    end
                end
                else if (is_register) begin
                    case (funct7)
                        7'b0000001: begin
                            decoded.is_slow = 1'b1;
                            decoded.slow_op = slow_op_t'(funct3);
                        end

                        7'b0010000: begin // SHnADD
                            decoded.alu.select = ALU_ADD;
                            decoded.alu.subtract = 1'b0;
                            decoded.alu.scale = funct3[2:1];
                        end

                        7'b0100000: begin
                            decoded.alu.invert_b = 1'b1; // ANDN, ORN, XNOR
                        end

                        7'b0000101: begin
                            decoded.alu.select = ALU_MISC;
                            decoded.min_max = 1'b1;
                            decoded.maximum = funct3[1];
                            decoded.compare_signed = !funct3[0];
                        end

                        7'b0000100: begin
                            decoded.alu.select = ALU_MISC;
                            decoded.alu.misc = MISC_ZEXT_H;
                        end

                        7'b0000111: begin
                            decoded.alu.select = ALU_MISC;
                            decoded.alu.misc = funct3[1] ? MISC_CZERO_NEZ : MISC_CZERO_EQZ;
                        end

                        default: begin
                        end
                    endcase
                end
            end
        endcase
    end

    always_comb begin
        case (opcode)
            7'b0110111, 7'b0010111: begin
                immediate = {instruction[31:12], 12'b0};
            end

            7'b1101111, 7'b1100111: begin
                immediate = {link, 2'b00};
            end

            default: begin
                immediate = {{20{instruction[31]}}, instruction[31:20]};
            end
        endcase
        offset = instruction[5] && !instruction[6] ? {instruction[31:25], instruction[11:7]} : instruction[31:20];
        if (instruction[3]) begin // JAL
            branch_offset = {{12{instruction[31]}}, instruction[19:12], instruction[20], instruction[30:21], 1'b0};
        end
        else begin
            branch_offset = {{20{instruction[31]}}, instruction[7], instruction[30:25], instruction[11:8], 1'b0};
        end
    end
    always_comb begin
        control = decoded;
        control.alu.add = decoded.alu.select == ALU_ADD;
        control.alu.shift = decoded.alu.select == ALU_SHIFT;
        control.alu.shift_all = decoded.alu.select == ALU_SHIFT && !decoded.alu.extract;
    end
endmodule
