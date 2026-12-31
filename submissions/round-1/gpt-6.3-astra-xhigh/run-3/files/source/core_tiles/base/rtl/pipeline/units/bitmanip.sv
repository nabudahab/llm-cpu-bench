`ifndef BITMANIP_SV
`define BITMANIP_SV
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// RV32 B and Zicond. EX drives a one-hot op, rs1 and rs2 (or the immediate)
// and takes result combinationally except for CLZ, CTZ and CPOP. For those,
// load_enable captures byte counts on the rising clk edge. MEM takes count_result,
// held until the next capture. EX/MEM occupancy qualifies the unreset registers.
module bitmanip
    import riscv_pkg::*;
    import core_uarch_pkg::*;
(
    input logic clk,
    input logic load_enable,
    input bitop_t op,
    input word_t operand_a,
    input word_t operand_b,
    output word_t result,
    output word_t count_result
);
    // Each shift is wiring. Select before the adder so all scales share it.
    word_t scaled;
    assign scaled = ({32{op[BM_SH1ADD]}} & (operand_a << 1)) |
                    ({32{op[BM_SH2ADD]}} & (operand_a << 2)) |
                    ({32{op[BM_SH3ADD]}} & (operand_a << 3));

    // Flipping the sign bit maps signed order onto unsigned order.
    logic signed_order;
    logic less;
    assign signed_order = op[BM_MIN] || op[BM_MAX];
    assign less = {operand_a[31] ^ signed_order, operand_a[30:0]} <
                  {operand_b[31] ^ signed_order, operand_b[30:0]};

    // Duplicate the word so a zero rotation and a wrap use the same slice.
    logic [4:0] index;
    logic [63:0] rotate_left;
    logic [63:0] rotate_right;
    word_t mask;
    word_t byte_nonzero;
    assign index = operand_b[4:0];
    assign rotate_left = {operand_a, operand_a} << index;
    assign rotate_right = {operand_a, operand_a} >> index;
    assign mask = 32'd1 << index;
    for (genvar lane = 0; lane < 4; lane++) begin : or_combine
        assign byte_nonzero[8*lane +: 8] = {8{|operand_a[8*lane +: 8]}};
    end

    always_comb begin
        unique case (1'b1)
            op[BM_SH1ADD], op[BM_SH2ADD], op[BM_SH3ADD]: begin
                result = scaled + operand_b;
            end

            op[BM_ANDN]: begin
                result = operand_a & ~operand_b;
            end

            op[BM_ORN]: begin
                result = operand_a | ~operand_b;
            end

            op[BM_XNOR]: begin
                result = ~(operand_a ^ operand_b);
            end

            op[BM_MIN], op[BM_MINU]: begin
                result = less ? operand_a : operand_b;
            end

            op[BM_MAX], op[BM_MAXU]: begin
                result = less ? operand_b : operand_a;
            end

            op[BM_SEXTB]: begin
                result = {{24{operand_a[7]}}, operand_a[7:0]};
            end

            op[BM_SEXTH]: begin
                result = {{16{operand_a[15]}}, operand_a[15:0]};
            end

            op[BM_ZEXTH]: begin
                result = {16'd0, operand_a[15:0]};
            end

            op[BM_ROL]: begin
                result = rotate_left[63:32];
            end

            op[BM_ROR]: begin
                result = rotate_right[31:0];
            end

            op[BM_ORCB]: begin
                result = byte_nonzero;
            end

            op[BM_REV8]: begin
                result = {operand_a[7:0], operand_a[15:8], operand_a[23:16], operand_a[31:24]};
            end

            op[BM_BCLR]: begin
                result = operand_a & ~mask;
            end

            op[BM_BEXT]: begin
                result = {31'd0, rotate_right[0]};
            end

            op[BM_BINV]: begin
                result = operand_a ^ mask;
            end

            op[BM_BSET]: begin
                result = operand_a | mask;
            end

            op[BM_CZERO_EQZ]: begin
                result = |operand_b ? operand_a : '0;
            end

            op[BM_CZERO_NEZ]: begin
                result = |operand_b ? '0 : operand_a;
            end

            default: begin
                result = '0;
            end
        endcase
    end

    function automatic logic [2:0] population(input logic [3:0] nibble);
        return 3'(nibble[0]) + 3'(nibble[1]) + 3'(nibble[2]) + 3'(nibble[3]);
    endfunction

    // Return 8 for an empty byte. Bit 3 then marks a whole byte to skip.
    function automatic logic [3:0] trailing_zeros(input logic [7:0] bits);
        casez (bits)
            8'b???????1: begin
                return 4'd0;
            end

            8'b??????10: begin
                return 4'd1;
            end

            8'b?????100: begin
                return 4'd2;
            end

            8'b????1000: begin
                return 4'd3;
            end

            8'b???10000: begin
                return 4'd4;
            end

            8'b??100000: begin
                return 4'd5;
            end

            8'b?1000000: begin
                return 4'd6;
            end

            8'b10000000: begin
                return 4'd7;
            end

            default: begin
                return 4'd8;
            end
        endcase
    endfunction

    // Reversing the bit order lets CLZ share CTZ's byte priority tree.
    word_t ordered;
    logic [3:0][3:0] counts;
    logic sum_counts;
    for (genvar i = 0; i < 32; i++) begin : count_order
        assign ordered[i] = op[BM_CLZ] ? operand_a[31-i] : operand_a[i];
    end

    always_ff @(posedge clk) begin
        if (load_enable) begin
            sum_counts <= op[BM_CPOP];
            for (int i = 0; i < 4; i++) begin
                if (op[BM_CPOP]) begin
                    counts[i] <= 4'(population(operand_a[8*i +: 4])) +
                                 4'(population(operand_a[8*i+4 +: 4]));
                end
                else begin
                    counts[i] <= trailing_zeros(ordered[8*i +: 8]);
                end
            end
        end
    end

    // MEM combines the four partial counts. The final byte can contribute
    // all eight bits, giving CLZ(0) and CTZ(0) their full-width result.
    always_comb begin
        if (sum_counts) begin
            count_result = (word_t'(counts[0]) + word_t'(counts[1])) +
                           (word_t'(counts[2]) + word_t'(counts[3]));
        end
        else if (!counts[0][3]) begin
            count_result = word_t'(counts[0]);
        end
        else if (!counts[1][3]) begin
            count_result = 32'd8 + word_t'(counts[1]);
        end
        else if (!counts[2][3]) begin
            count_result = 32'd16 + word_t'(counts[2]);
        end
        else begin
            count_result = 32'd24 + word_t'(counts[3]);
        end
    end
endmodule
`endif
