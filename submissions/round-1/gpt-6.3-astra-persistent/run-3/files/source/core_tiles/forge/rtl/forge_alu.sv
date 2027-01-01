`include "core_uarch_pkg.vh"

// Combinational integer lane for decode_t.simple. The caller substitutes
// PC and immediate operands. With PRIMARY clear, the caller selects
// operations from auxiliary_alu() and supplies an immediate shift count.
// TAIL uses the subset in tail_alu(). Bit counts use a separate path through M.
// The primary lane returns two mutually exclusive words. Capture both
// and OR them in the next stage to keep the scaled adder and comparison
// off the shifter's output path. Each other lane returns one word.
module forge_alu #(
    parameter bit PRIMARY = 1'b1,
    parameter bit TAIL = 1'b0
) (
    input core_uarch_pkg::operation_t op,
    input riscv_pkg::word_t a,
    input riscv_pkg::word_t b,
    input logic [4:0] shift_count,
    output riscv_pkg::word_t [PRIMARY:0] value
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic left;
    word_t or_bytes;
    word_t reversed;
    word_t interleaved;
    word_t separated;
    logic [32:0] shifted;
    word_t ordinary;
    word_t shift_result;
    word_t on_less;
    word_t on_greater_equal;
    word_t conditional;
    word_t scaled;
    word_t indexed;
    logic use_scale;
    logic signed_compare;
    logic [32:0] difference;
    word_t shift_mask;
    word_t left_mask;
    word_t sign_fill;
    word_t wrap_right;
    logic [4:0] distance;
    word_t special;
    logic less;

    // Bias signed operands into unsigned order. The subtractor's
    // borrow selects the smaller operand. Both MIN and MAX have
    // their candidate words ready before the borrow arrives.
    assign signed_compare = !TAIL && op inside {OP_MIN, OP_MAX, OP_SLT};
    assign difference = {1'b0, a[31] ^ signed_compare, a[30:0]} -
        {1'b0, b[31] ^ signed_compare, b[30:0]};
    assign less = difference[32];
    assign on_less = ({32{op inside {OP_MIN, OP_MINU}}} & a) |
        ({32{op inside {OP_MAX, OP_MAXU}}} & b) | {31'b0, op inside {OP_SLT, OP_SLTU}};
    assign on_greater_equal = ({32{op inside {OP_MAX, OP_MAXU}}} & a) |
        ({32{op inside {OP_MIN, OP_MINU}}} & b);
    assign conditional = {32{(op == OP_CZEQ && |b) || (op == OP_CZNE && !(|b))}} & a;
    // Gate both terms before the carry chain. With no scale
    // selected the indexed adder contributes zero to the result.
    assign scaled = ({32{op == OP_SH1ADD}} & (a << 1)) |
        ({32{op == OP_SH2ADD}} & (a << 2)) | ({32{op == OP_SH3ADD}} & (a << 3));
    assign use_scale = op inside {OP_SH1ADD, OP_SH2ADD, OP_SH3ADD};
    assign indexed = scaled + ({32{use_scale}} & b);

    for (genvar n = 0; n < 4; n++) begin : combine_bytes
        assign or_bytes[n*8 +: 8] = {8{|a[n*8 +: 8]}};
    end
    for (genvar n = 0; n < 16; n++) begin : bit_pairs
        assign interleaved[2*n] = a[n];
        assign interleaved[2*n+1] = a[n+16];
        assign separated[n] = a[2*n];
        assign separated[n+16] = a[2*n+1];
    end
    for (genvar n = 0; n < 32; n++) begin : reverse_in_bytes
        assign reversed[n] = a[n ^ 7];
    end

    // Left by k is right by 32-k. Complementing the five count bits
    // gives 31-k, so take bits 32..1 of the shifted pair on that path.
    assign left = op == OP_SLL || (PRIMARY && !TAIL && op == OP_ROL);
    assign distance = shift_count ^ {5{left}};
    assign shifted = 33'({a, a} >> distance);

    // Logical shifts discard bits that wrap. An arithmetic shift
    // copies the sign into those positions. BEXT selects only bit 0.
    assign wrap_right[0] = 1'b0;
    for (genvar i = 1; i < 32; i++) begin : right_edge
        assign wrap_right[i] = shift_count > 5'(31 - i);
    end
    for (genvar i = 0; i < 32; i++) begin : wrap_mask
        assign sign_fill[i] = op == OP_SRA && a[31] && wrap_right[i];
        assign left_mask[i] = (PRIMARY && !TAIL && op == OP_ROL) || (op == OP_SLL && !wrap_right[31-i]);
        assign shift_mask[i] = op == OP_ROR ||
            (op inside {OP_SRL, OP_SRA} && !wrap_right[i]) ||
            (op == OP_BEXT && i == 0);
    end

    always_comb begin
        case (op)
            OP_PACK: begin
                special = TAIL ? '0 : {b[15:0], a[15:0]};
            end

            OP_PACKH: begin
                special = TAIL ? '0 : {16'b0, b[7:0], a[7:0]};
            end

            OP_ZIP: begin
                special = TAIL ? '0 : interleaved;
            end

            OP_UNZIP: begin
                special = TAIL ? '0 : separated;
            end

            OP_BREV8: begin
                special = TAIL ? '0 : reversed;
            end

            OP_REV8: begin
                special = TAIL ? '0 : {a[7:0], a[15:8], a[23:16], a[31:24]};
            end

            OP_ORCB: begin
                special = PRIMARY && !TAIL ? or_bytes : '0;
            end

            OP_SEXTB: begin
                special = {{24{a[7]}}, a[7:0]};
            end

            OP_SEXTH: begin
                special = {{16{a[15]}}, a[15:0]};
            end

            OP_ZEXTH: begin
                special = {16'b0, a[15:0]};
            end

            default: begin
                special = '0;
            end
        endcase
    end

    // Bit operations substitute a one-hot mask for b. The truth
    // table covers both single-bit changes and whole-word logic.
    logic [3:0] truth;
    word_t logic_result;
    logic select_bit;
    assign select_bit = PRIMARY && !TAIL && op inside {OP_BINV, OP_BCLR, OP_BSET};
    assign truth = logic_values(op);
    for (genvar i = 0; i < 32; i++) begin : logic_bit
        logic second;
        assign second = select_bit ? b[4:0] == 5'(i) : b[i];
        assign logic_result[i] = truth[{a[i], second}];
    end

    assign ordinary = ({32{op == OP_ADD}} & (a + b)) |
        ({32{op == OP_SUB}} & difference[31:0]) | logic_result | special;

    assign shift_result = (shifted[31:0] & shift_mask) | (shifted[32:1] & left_mask) | sign_fill;
    word_t compared;
    assign compared = TAIL ? '0 : (indexed | (less ? on_less : on_greater_equal));
    if (PRIMARY) begin : split_result
        assign value[0] = ordinary | shift_result;
        assign value[1] = compared | (TAIL ? '0 : conditional);
    end
    else begin : single_result
        assign value[0] = ordinary | shift_result | compared;
    end
endmodule
