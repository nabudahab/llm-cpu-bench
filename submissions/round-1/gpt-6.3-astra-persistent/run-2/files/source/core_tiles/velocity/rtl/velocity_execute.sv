`include "core_uarch_pkg.vh"

// One combinational issue lane. The registered source index selects the
// youngest still-live writer. The PC check also catches stale predictions
// for a non-branch after code replacement.
module velocity_execute (
    input core_uarch_pkg::execute_t x,
    input logic [31:0] m0,
    input logic [31:0] m1,
    input logic [31:0] m2,
    input logic [31:0] m3,
    input logic [31:0] h0,
    input logic [31:0] w0,
    output core_uarch_pkg::result_t result
);
    import core_uarch_pkg::*;

    value_t a;
    value_t b;
    value_t mask;
    value_t scaled;
    value_t arithmetic;
    value_t boolean_word;
    value_t bit_change;
    value_t formatted;
    value_t interleaved;
    value_t deinterleaved;
    value_t comparison;
    logic pass;
    value_t sequential;
    value_t sum;
    value_t target;
    value_t or_bytes;
    logic less;
    logic below;
    logic choose_first;
    logic equal;
    logic condition;
    logic taken;
    logic target_match;
    logic [4:0] amount;
    value_t shift_input;
    value_t fill;
    value_t shifted;
    value_t shift_result;

    assign a = bypass(x.a, m0, m1, m2, m3, h0, w0);
    assign b = bypass(x.b, m0, m1, m2, m3, h0, w0);
    assign sequential = x.d.pc + 4;
    assign sum = a + x.d.imm;
    assign target = x.d.indirect ? {sum[31:1], 1'b0} : x.relative;
    // JALR masks bit zero after addition. Either precomputed base can
    // produce the predicted PC. Check both in parallel with the adder.
    assign target_match = x.d.indirect ? (a == x.even_base || a == x.odd_base) :
        x.relative == x.d.guess;
    assign less = $signed(a) < $signed(b);
    assign below = a < b;
    assign equal = a == b;
    // MIN[U] and MAX[U] share the branch comparison. Bit 12 selects
    // the unsigned order and bit 13 reverses the selection for MAX.
    assign choose_first = (x.d.insn[12] ? below : less) ^ x.d.insn[13];
    assign amount = b[4:0];
    assign mask = 32'b1 << amount;
    // Reversing the operand on both sides of a right barrel shifter
    // implements left shifts and rotates without a second barrel.
    assign fill = x.mode.rotate ? shift_input : {32{x.mode.extend_sign && a[31]}};
    assign shifted = 32'({fill, shift_input} >> amount);
    for (genvar i = 0; i < 32; i++) begin : shift_bits
        assign shift_input[i] = x.mode.left ? a[31-i] : a[i];
        assign shift_result[i] = (x.mode.left && shifted[31-i]) || (x.mode.right && shifted[i]);
    end

    // ZIP interleaves the low and high halves, low bit first.
    // UNZIP routes the even and odd bit positions back to those halves.
    for (genvar i = 0; i < 16; i++) begin : layout
        assign interleaved[2*i] = a[i];
        assign interleaved[2*i+1] = a[i+16];
        assign deinterleaved[i] = a[2*i];
        assign deinterleaved[i+16] = a[2*i+1];
    end

    for (genvar i = 0; i < 4; i++) begin : byte_test
        assign or_bytes[8*i +: 8] = {8{|a[8*i +: 8]}};
    end

    always_comb begin
        case (x.d.insn[14:13])
            2'b10: begin
                condition = less;
            end

            2'b11: begin
                condition = below;
            end

            default: begin
                condition = equal;
            end
        endcase
    end
    assign taken = x.d.jump || (x.d.branch && (condition ^ x.d.insn[12]));

    // Fold scale and subtract into a single carry chain per lane.
    assign scaled = a << x.mode.scale;
    assign arithmetic = scaled + (b ^ {32{x.mode.subtract}}) + 32'(x.mode.subtract);
    assign pass = (x.d.op == CZERO_EQZ && b != 0) || (x.d.op == CZERO_NEZ && b == 0);

    for (genvar i = 0; i < 32; i++) begin : boolean_bits
        assign boolean_word[i] = x.mode.truth[{a[i], b[i]}];
    end

    always_comb begin
        case (x.d.op)
            BSET: begin
                bit_change = a | mask;
            end

            BCLR: begin
                bit_change = a & ~mask;
            end

            BINV: begin
                bit_change = a ^ mask;
            end

            default: begin
                bit_change = 0;
            end
        endcase
    end

    always_comb begin
        case (x.d.op)
            SEXT_B: begin
                formatted = {{24{a[7]}}, a[7:0]};
            end

            SEXT_H: begin
                formatted = {{16{a[15]}}, a[15:0]};
            end

            ZEXT_H: begin
                formatted = {16'b0, a[15:0]};
            end

            ORC_B: begin
                formatted = or_bytes;
            end

            REV8: begin
                formatted = {a[7:0], a[15:8], a[23:16], a[31:24]};
            end

            BREV8: begin
                formatted = reverse_bits_in_bytes(a);
            end

            ZIP: begin
                formatted = interleaved;
            end

            UNZIP: begin
                formatted = deinterleaved;
            end

            PACK: begin
                formatted = {b[15:0], a[15:0]};
            end

            PACKH: begin
                formatted = {16'd0, b[7:0], a[7:0]};
            end

            LINK: begin
                formatted = sequential;
            end

            default: begin
                formatted = 0;
            end
        endcase
    end
    assign comparison = {31'b0, (x.d.op == SLT && less) || (x.d.op == SLTU && below) ||
        (x.d.op == BEXT && shifted[0])};

    always_comb begin
        result = '0;
        result.d = x.d;
        result.a = a;
        result.b = b;
        result.address = sum;
        result.target = target;
        result.taken = taken;
        // Select target or fall-through from the registered comparison
        // in M to keep its fanout independent of the address width.
        result.sequential = sequential;
        result.miss = taken != x.d.predicted || (taken && !target_match);
        result.result = boolean_word | formatted | bit_change | comparison |
            ({32{pass}} & a) | ({32{x.mode.use_adder}} & arithmetic) | shift_result;
        if (x.mode.extremum) begin
            result.result = choose_first ? a : b;
        end
    end
endmodule
