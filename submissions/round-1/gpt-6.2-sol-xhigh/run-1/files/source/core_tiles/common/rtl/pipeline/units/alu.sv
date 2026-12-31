`ifndef ALU
`define ALU
`include "core_uarch_pkg.vh"

`include "alu_if.vh"

// Combinational RV32 integer ALU implementing alu_if.vh.
module alu (
    alu_if.alu aluif
);
    import core_uarch_pkg::*;
    import riscv_pkg::*;

    logic unsigned_less;
    logic signed_less;
    assign unsigned_less = aluif.port_a < aluif.port_b;
    assign signed_less = aluif.port_a[31] != aluif.port_b[31] ? aluif.port_a[31] : unsigned_less;

    word_t shift_add_result;
    if (ZBA_EXTENSION) begin : shift_add
        word_t scaled;
        assign scaled = ({32{aluif.op == ALU_SH1ADD}} & (aluif.port_a << 1)) |
                        ({32{aluif.op == ALU_SH2ADD}} & (aluif.port_a << 2)) |
                        ({32{aluif.op == ALU_SH3ADD}} & (aluif.port_a << 3));
        assign shift_add_result = aluif.port_b + scaled;
    end
    else begin : no_shift_add
        assign shift_add_result = '0;
    end

    // Identify the first nonzero half at each level, from 16 bits down to 1.
    function automatic logic [5:0] leading_zeros(input word_t bits);
        word_t probe;
        logic [4:0] count;
        probe = bits;
        for (int level = 4; level >= 0; level--) begin
            count[level] = (probe >> (32 - (1 << level))) == '0;
            if (count[level]) begin
                probe = probe << (1 << level);
            end
        end
        return bits == '0 ? 6'd32 : {1'b0, count};
    endfunction

    word_t rotated;
    word_t combined_bytes;
    logic [5:0] zero_count;
    if (ZBB_EXTENSION) begin : bit_operations
        word_t reversed_bits;
        logic [4:0] right_amount;
        word_t count_operand;
        assign right_amount = aluif.op == ALU_ROL ? -aluif.port_b[4:0] : aluif.port_b[4:0];
        assign rotated = 32'({aluif.port_a, aluif.port_a} >> right_amount);
        assign count_operand = aluif.op == ALU_CTZ ? reversed_bits : aluif.port_a;
        assign zero_count = leading_zeros(count_operand);
        for (genvar bit_idx = 0; bit_idx < 32; bit_idx++) begin : reverse
            assign reversed_bits[bit_idx] = aluif.port_a[31-bit_idx];
        end
        for (genvar byte_idx = 0; byte_idx < 4; byte_idx++) begin : combine
            assign combined_bytes[8*byte_idx +: 8] = {8{|aluif.port_a[8*byte_idx +: 8]}};
        end
    end
    else begin : no_bit_operations
        assign rotated = '0;
        assign combined_bytes = '0;
        assign zero_count = '0;
    end

    always_comb begin
        case (aluif.op)
            ALU_SLL: begin
                aluif.port_out = aluif.port_a << aluif.port_b[4:0];
            end

            ALU_SRL: begin
                aluif.port_out = aluif.port_a >> aluif.port_b[4:0];
            end

            ALU_SRA: begin
                aluif.port_out = $signed(aluif.port_a) >>> aluif.port_b[4:0];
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
                aluif.port_out = {31'b0, signed_less};
            end

            ALU_SLTU: begin
                aluif.port_out = {31'b0, unsigned_less};
            end

            ALU_SH1ADD, ALU_SH2ADD, ALU_SH3ADD: begin
                aluif.port_out = shift_add_result;
            end

            ALU_ANDN: begin
                aluif.port_out = ZBB_EXTENSION ? aluif.port_a & ~aluif.port_b : '0;
            end

            ALU_ORN: begin
                aluif.port_out = ZBB_EXTENSION ? aluif.port_a | ~aluif.port_b : '0;
            end

            ALU_XNOR: begin
                aluif.port_out = ZBB_EXTENSION ? ~(aluif.port_a ^ aluif.port_b) : '0;
            end

            ALU_MIN: begin
                aluif.port_out = ZBB_EXTENSION ? (signed_less ? aluif.port_a : aluif.port_b) : '0;
            end

            ALU_MINU: begin
                aluif.port_out = ZBB_EXTENSION ? (unsigned_less ? aluif.port_a : aluif.port_b) : '0;
            end

            ALU_MAX: begin
                aluif.port_out = ZBB_EXTENSION ? (signed_less ? aluif.port_b : aluif.port_a) : '0;
            end

            ALU_MAXU: begin
                aluif.port_out = ZBB_EXTENSION ? (unsigned_less ? aluif.port_b : aluif.port_a) : '0;
            end

            ALU_ROL, ALU_ROR: begin
                aluif.port_out = rotated;
            end

            ALU_CLZ, ALU_CTZ: begin
                aluif.port_out = {26'b0, zero_count};
            end

            ALU_CPOP: begin
                aluif.port_out = ZBB_EXTENSION ? 32'($countones(aluif.port_a)) : '0;
            end

            ALU_SEXT_B: begin
                aluif.port_out = ZBB_EXTENSION ? {{24{aluif.port_a[7]}}, aluif.port_a[7:0]} : '0;
            end

            ALU_SEXT_H: begin
                aluif.port_out = ZBB_EXTENSION ? {{16{aluif.port_a[15]}}, aluif.port_a[15:0]} : '0;
            end

            ALU_ZEXT_H: begin
                aluif.port_out = ZBB_EXTENSION ? {16'b0, aluif.port_a[15:0]} : '0;
            end

            ALU_ORC_B: begin
                aluif.port_out = combined_bytes;
            end

            ALU_REV8: begin
                aluif.port_out = ZBB_EXTENSION ?
                    {aluif.port_a[7:0], aluif.port_a[15:8], aluif.port_a[23:16], aluif.port_a[31:24]} : '0;
            end

            default: begin
                aluif.port_out = 32'b0;
            end
        endcase
    end

endmodule
`endif
