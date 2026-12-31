`ifndef ALU
`define ALU
`include "core_uarch_pkg.vh"

`include "alu_if.vh"

// Combinational RV32 integer ALU implementing alu_if.vh.
module alu (
    alu_if.alu aluif
);
    import core_uarch_pkg::*;
    import riscv_pkg::word_t;

    logic signed_less;
    logic unsigned_less;
    word_t bitmanip_result;

    assign unsigned_less = aluif.port_a < aluif.port_b;
    assign signed_less = aluif.port_a[31] != aluif.port_b[31] ? aluif.port_a[31] : unsigned_less;

    if (ZBB_EXTENSION) begin : basic_bitmanip
        word_t leading_input;
        word_t remaining_bits;
        logic [4:0] count;
        logic [4:0] rotate_right;
        logic [63:0] rotation;
        logic [15:0][1:0] pairs;
        logic [7:0][2:0] nibbles;
        logic [3:0][3:0] bytes;
        logic [1:0][4:0] halves;
        logic [5:0] population;
        word_t or_combine;

        // Reversal lets CTZ use the same binary search as CLZ. Each step
        // discards an all-zero high half and appends its size to the count.
        for (genvar bit_index = 0; bit_index < 32; bit_index++) begin : zero_search_input
            assign leading_input[bit_index] = aluif.op == ALU_CTZ
                ? aluif.port_a[31 - bit_index] : aluif.port_a[bit_index];
        end
        always_comb begin : count_zeros
            remaining_bits = leading_input;
            for (int group = 4; group >= 0; group--) begin
                count[group] = (remaining_bits >> (32 - (1 << group))) == '0;
                if (count[group]) begin
                    remaining_bits = remaining_bits << (1 << group);
                end
            end
        end

        // Each node counts a group twice the width of its children.
        for (genvar index = 0; index < 16; index++) begin : count_pairs
            assign pairs[index] = 2'(aluif.port_a[2 * index]) + 2'(aluif.port_a[2 * index + 1]);
        end
        for (genvar index = 0; index < 8; index++) begin : count_nibbles
            assign nibbles[index] = 3'(pairs[2 * index]) + 3'(pairs[2 * index + 1]);
        end
        for (genvar index = 0; index < 4; index++) begin : count_bytes
            assign bytes[index] = 4'(nibbles[2 * index]) + 4'(nibbles[2 * index + 1]);
            assign or_combine[8 * index +: 8] = {8{|aluif.port_a[8 * index +: 8]}};
        end
        for (genvar index = 0; index < 2; index++) begin : count_halves
            assign halves[index] = 5'(bytes[2 * index]) + 5'(bytes[2 * index + 1]);
        end
        assign population = 6'(halves[0]) + 6'(halves[1]);

        // The five-bit negation gives a right rotation by the equivalent
        // amount modulo 32. Doubling the word supplies the wrapped bits.
        assign rotate_right = aluif.op == ALU_ROL ? -aluif.port_b[4:0] : aluif.port_b[4:0];
        assign rotation = {aluif.port_a, aluif.port_a} >> rotate_right;

        always_comb begin : select_bitmanip_result
            case (aluif.op)
                ALU_ANDN: begin
                    bitmanip_result = aluif.port_a & ~aluif.port_b;
                end

                ALU_ORN: begin
                    bitmanip_result = aluif.port_a | ~aluif.port_b;
                end

                ALU_XNOR: begin
                    bitmanip_result = aluif.port_a ~^ aluif.port_b;
                end

                ALU_CLZ, ALU_CTZ: begin
                    bitmanip_result = aluif.port_a == '0 ? 32'd32 : word_t'(count);
                end

                ALU_CPOP: begin
                    bitmanip_result = word_t'(population);
                end

                ALU_MIN: begin
                    bitmanip_result = signed_less ? aluif.port_a : aluif.port_b;
                end

                ALU_MINU: begin
                    bitmanip_result = unsigned_less ? aluif.port_a : aluif.port_b;
                end

                ALU_MAX: begin
                    bitmanip_result = signed_less ? aluif.port_b : aluif.port_a;
                end

                ALU_MAXU: begin
                    bitmanip_result = unsigned_less ? aluif.port_b : aluif.port_a;
                end

                ALU_SEXTB: begin
                    bitmanip_result = {{24{aluif.port_a[7]}}, aluif.port_a[7:0]};
                end

                ALU_SEXTH: begin
                    bitmanip_result = {{16{aluif.port_a[15]}}, aluif.port_a[15:0]};
                end

                ALU_ZEXTH: begin
                    bitmanip_result = {16'b0, aluif.port_a[15:0]};
                end

                ALU_ROL, ALU_ROR: begin
                    bitmanip_result = rotation[31:0];
                end

                ALU_ORCB: begin
                    bitmanip_result = or_combine;
                end

                ALU_REV8: begin
                    bitmanip_result = {aluif.port_a[7:0], aluif.port_a[15:8],
                        aluif.port_a[23:16], aluif.port_a[31:24]};
                end

                default: begin
                    bitmanip_result = '0;
                end
            endcase
        end
    end
    else begin : without_basic_bitmanip
        assign bitmanip_result = '0;
    end

    always_comb begin
        case (aluif.op)
            ALU_SLL: begin
                aluif.port_out = aluif.port_a << aluif.port_b[4:0];
            end

            ALU_SRL: begin
                aluif.port_out = aluif.port_a >> aluif.port_b[4:0];
            end

            // Unsigned operands require explicit sign fill for arithmetic shift.
            ALU_SRA: begin
                aluif.port_out = (aluif.port_a >> aluif.port_b[4:0]) | ({32{aluif.port_a[31]}} << (32 - aluif.port_b[4:0]));
            end

            ALU_ADD: begin
                aluif.port_out = aluif.port_a + aluif.port_b;
            end

            ALU_SUB: begin
                aluif.port_out = aluif.port_a + ~aluif.port_b + 1;
            end

            ALU_AND: begin
                aluif.port_out = aluif.port_a & aluif.port_b;
            end

            ALU_OR: begin
                aluif.port_out = aluif.port_a | aluif.port_b;
            end

            ALU_XOR: begin
                aluif.port_out = aluif.port_a ^ aluif.port_b;
            end

            ALU_SLT: begin
                aluif.port_out = word_t'(signed_less);
            end

            ALU_SLTU: begin
                aluif.port_out = word_t'(unsigned_less);
            end

            ALU_SH1ADD: begin
                aluif.port_out = ZBA_EXTENSION ? (aluif.port_a << 1) + aluif.port_b : '0;
            end

            ALU_SH2ADD: begin
                aluif.port_out = ZBA_EXTENSION ? (aluif.port_a << 2) + aluif.port_b : '0;
            end

            ALU_SH3ADD: begin
                aluif.port_out = ZBA_EXTENSION ? (aluif.port_a << 3) + aluif.port_b : '0;
            end

            default: begin
                aluif.port_out = bitmanip_result;
            end
        endcase
    end

endmodule
`endif
