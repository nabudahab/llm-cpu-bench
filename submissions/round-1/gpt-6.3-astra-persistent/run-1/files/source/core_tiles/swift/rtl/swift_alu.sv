`include "core_uarch_pkg.vh"

// One combinational execution lane. Supply an immediate in source_b
// for immediate ALU operations. Memory operations use the byte address
// and unshifted register. Jumps select their target here. Conditional
// branches supply both candidates to the memory-stage comparator.
// Supply the low five distance bits in rotation. Complement them for
// SLL and ROL. For Zbs, rotation is the bit index.
module swift_alu (
    input core_uarch_pkg::decoded_t d,
    input riscv_pkg::word_t source_a,
    input riscv_pkg::word_t source_b,
    input logic [4:0] rotation,
    output core_uarch_pkg::execution_t result
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    word_t address;
    word_t next_pc;
    word_t relative;
    word_t target;
    assign address = source_a + d.imm;
    assign next_pc = d.fetch.pc + 4;
    assign relative = d.fetch.pc + d.imm;
    // JALR clears bit zero before the word alignment check.
    assign target = d.indirect ? {address[31:1], 1'b0} : relative;
    assign result.next_pc = d.jump ? target : next_pc;
    assign result.target = target;
    assign result.taken = d.jump;
    assign result.operand = source_b;
    assign result.address = address;

    // Each pair of operand bits selects one truth table entry. An
    // inactive logical unit has all four entries clear.
    logic [3:0] truth;
    word_t logical;
    assign truth[0] = d.op inside {OP_ORN, OP_XNOR};
    assign truth[1] = d.op inside {OP_OR, OP_XOR};
    assign truth[2] = d.op inside {OP_OR, OP_XOR, OP_ANDN, OP_ORN};
    assign truth[3] = d.op inside {OP_AND, OP_OR, OP_ORN, OP_XNOR};
    for (genvar bit_index = 0; bit_index < 32; bit_index++) begin : gates
        assign logical[bit_index] = truth[{source_a[bit_index], source_b[bit_index]}];
    end

    word_t first;
    word_t sum;
    logic [32:0] difference;
    logic less;
    logic add;
    always_comb begin
        case (d.op)
            OP_SH1ADD: begin
                first = source_a << 1;
            end

            OP_SH2ADD: begin
                first = source_a << 2;
            end

            OP_SH3ADD: begin
                first = source_a << 3;
            end

            default: begin
                first = source_a;
            end
        endcase
    end
    assign add = (d.op == OP_ADD && !d.pc_relative) ||
        d.op inside {OP_SH1ADD, OP_SH2ADD, OP_SH3ADD};
    assign sum = first + source_b;
    // The unsigned borrow reverses for unlike signs in a signed compare.
    assign difference = {1'b0, source_a} - {1'b0, source_b};
    assign less = difference[32] ^ (d.op == OP_SLT && source_a[31] != source_b[31]);

    // The barrel produces 33 bits. For a left shift by k, bits
    // 32:1 include one extra step right, giving 32-k in total.
    // Move the wrap mask by the same step before complementing it.
    logic [32:0] span;
    word_t rotated;
    word_t low;
    word_t keep;
    word_t sign_fill;
    assign span = 33'({source_a, source_a} >> rotation);
    assign rotated = d.op inside {OP_SLL, OP_ROL} ? span[32:1] : span[31:0];
    assign low = 32'hffff_ffff >> rotation;
    assign sign_fill = ~low & {32{source_a[31] && d.op == OP_SRA}};
    always_comb begin
        case (d.op)
            OP_SLL: begin
                keep = {1'b1, ~low[31:1]};
            end

            OP_SRL, OP_SRA: begin
                keep = low;
            end

            OP_ROL, OP_ROR: begin
                keep = '1;
            end

            OP_BEXT: begin
                keep = 32'd1;
            end

            default: begin
                keep = '0;
            end
        endcase
    end

    word_t bit_mask;
    word_t updated;
    assign bit_mask = 32'b1 << rotation;
    assign updated = (source_a & {32{d.op inside {OP_BSET, OP_BCLR, OP_BINV}}} &
        (~bit_mask | {32{d.op == OP_BINV}})) ^
        (bit_mask & {32{d.op inside {OP_BSET, OP_BINV}}});

    word_t or_bytes;
    word_t reversed;
    logic pass_a;
    for (genvar byte_index = 0; byte_index < 4; byte_index++) begin : bytes
        assign or_bytes[8*byte_index +: 8] = {8{|source_a[8*byte_index +: 8]}};
        assign reversed[8*byte_index +: 8] = source_a[8*(3-byte_index) +: 8];
    end
    assign pass_a = (d.op == OP_CZERO_EQZ && source_b != 0) ||
        (d.op == OP_CZERO_NEZ && source_b == 0);

    // Each operation contributes in one group. Leave the long carry
    // and rotation paths independent of the short byte operations.
    word_t bytes_result;
    word_t links;
    assign bytes_result = (or_bytes & {32{d.op == OP_ORCB}}) |
        (reversed & {32{d.op == OP_REV8}}) |
        ({{24{source_a[7]}}, source_a[7:0]} & {32{d.op == OP_SEXTB}}) |
        ({{16{source_a[15]}}, source_a[15:0]} & {32{d.op == OP_SEXTH}}) |
        ({16'b0, source_a[15:0]} & {32{d.op == OP_ZEXTH}});
    assign links = (next_pc & {32{d.op == OP_LINK}}) |
        (relative & {32{d.op == OP_ADD && d.pc_relative}});
    assign result.value = logical | updated | bytes_result | links |
        (source_a & {32{pass_a}}) |
        {31'b0, less && d.op inside {OP_SLT, OP_SLTU}} |
        (difference[31:0] & {32{d.op == OP_SUB}}) |
        (sum & {32{add}}) | (rotated & keep) | sign_fill;
endmodule
