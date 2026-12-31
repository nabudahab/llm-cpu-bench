`ifndef BASE_BITMANIP
`define BASE_BITMANIP
`include "core_uarch_pkg.vh"

// Combinational Zba and Zbb execution on the forwarded EX operands.
// For RORI, the caller supplies the immediate in rs2. Rotates use its low five bits.
module bitmanip (
    input core_uarch_pkg::bitmanip_op_t op,
    input riscv_pkg::word_t rs1,
    input riscv_pkg::word_t rs2,
    output riscv_pkg::word_t result
);
    import core_uarch_pkg::*;
    import riscv_pkg::*;

    word_t scaled_address;
    word_t address_sum;
    always_comb begin
        case (op)
            SH1ADD: begin
                scaled_address = rs1 << 1;
            end

            SH2ADD: begin
                scaled_address = rs1 << 2;
            end

            default: begin
                scaled_address = rs1 << 3;
            end
        endcase
    end
    assign address_sum = rs2 + scaled_address;

    // Reverse CTZ's input so both zero counts use the same priority tree.
    word_t leading_input;
    logic [15:0] leading_half;
    logic [7:0] leading_quarter;
    logic [3:0] leading_nibble;
    logic [1:0] leading_pair;
    logic skip_half;
    logic skip_quarter;
    logic skip_nibble;
    logic skip_pair;
    logic [15:0][1:0] count_pairs;
    logic [7:0][2:0] count_nibbles;
    logic [3:0][3:0] count_bytes;
    logic [1:0][4:0] count_halves;
    logic [5:0] count_all;
    logic [4:0] right_shift;
    logic [63:0] repeated_bits;
    word_t rotated;
    logic unsigned_less;
    logic signed_less;
    word_t byte_nonzero;

    for (genvar bit_index = 0; bit_index < 32; bit_index++) begin : zero_count_input
        assign leading_input[bit_index] = op == CTZ ? rs1[31-bit_index] : rs1[bit_index];
    end
    assign skip_half = leading_input[31:16] == '0;
    assign leading_half = skip_half ? leading_input[15:0] : leading_input[31:16];
    assign skip_quarter = leading_half[15:8] == '0;
    assign leading_quarter = skip_quarter ? leading_half[7:0] : leading_half[15:8];
    assign skip_nibble = leading_quarter[7:4] == '0;
    assign leading_nibble = skip_nibble ? leading_quarter[3:0] : leading_quarter[7:4];
    assign skip_pair = leading_nibble[3:2] == '0;
    assign leading_pair = skip_pair ? leading_nibble[1:0] : leading_nibble[3:2];

    // Each sum has room for all bits in its slice to be set.
    for (genvar pair = 0; pair < 16; pair++) begin : population_pairs
        assign count_pairs[pair] = 2'(rs1[2*pair]) + 2'(rs1[2*pair+1]);
    end
    for (genvar nibble = 0; nibble < 8; nibble++) begin : population_nibbles
        assign count_nibbles[nibble] = 3'(count_pairs[2*nibble]) + 3'(count_pairs[2*nibble+1]);
    end
    for (genvar byte_index = 0; byte_index < 4; byte_index++) begin : population_bytes
        assign count_bytes[byte_index] = 4'(count_nibbles[2*byte_index]) + 4'(count_nibbles[2*byte_index+1]);
        assign byte_nonzero[8*byte_index +: 8] = {8{|rs1[8*byte_index +: 8]}};
    end
    for (genvar half = 0; half < 2; half++) begin : population_halves
        assign count_halves[half] = 5'(count_bytes[2*half]) + 5'(count_bytes[2*half+1]);
    end
    assign count_all = 6'(count_halves[0]) + 6'(count_halves[1]);

    assign right_shift = op == ROL ? -rs2[4:0] : rs2[4:0];
    assign repeated_bits = {rs1, rs1} >> right_shift;
    assign rotated = repeated_bits[31:0];
    assign unsigned_less = rs1 < rs2;
    assign signed_less = rs1[31] != rs2[31] ? rs1[31] : unsigned_less;

    always_comb begin
        case (op)
            SH1ADD, SH2ADD, SH3ADD: begin
                result = address_sum;
            end

            ANDN: begin
                result = rs1 & ~rs2;
            end

            ORN: begin
                result = rs1 | ~rs2;
            end

            XNOR: begin
                result = rs1 ~^ rs2;
            end

            CLZ, CTZ: begin
                result = rs1 == '0 ? 32'd32 :
                    word_t'({skip_half, skip_quarter, skip_nibble, skip_pair, !leading_pair[1]});
            end

            CPOP: begin
                result = word_t'(count_all);
            end

            MIN: begin
                result = signed_less ? rs1 : rs2;
            end

            MINU: begin
                result = unsigned_less ? rs1 : rs2;
            end

            MAX: begin
                result = signed_less ? rs2 : rs1;
            end

            MAXU: begin
                result = unsigned_less ? rs2 : rs1;
            end

            SEXT_B: begin
                result = {{24{rs1[7]}}, rs1[7:0]};
            end

            SEXT_H: begin
                result = {{16{rs1[15]}}, rs1[15:0]};
            end

            ZEXT_H: begin
                result = {16'b0, rs1[15:0]};
            end

            ROL, ROR: begin
                result = rotated;
            end

            ORC_B: begin
                result = byte_nonzero;
            end

            REV8: begin
                result = {rs1[7:0], rs1[15:8], rs1[23:16], rs1[31:24]};
            end

            default: begin
                result = '0;
            end
        endcase
    end
endmodule
`endif
