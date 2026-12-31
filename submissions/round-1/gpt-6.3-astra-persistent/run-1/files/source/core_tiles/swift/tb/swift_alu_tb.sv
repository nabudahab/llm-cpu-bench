`timescale 1ns/1ps
`include "core_uarch_pkg.vh"

// Combinational lane with decoded controls. Sweep all shift distances,
// bit operations, signed and unsigned boundaries, byte positions and
// links. Check the separate target and address including wraparound.
// Run: make sim configs/swift.toml BENCH=swift_alu_tb.sv
module swift_alu_tb;
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    decoded_t d;
    word_t source_a;
    word_t source_b;
    logic [4:0] amount;
    logic [4:0] rotation;
    execution_t result;

    swift_alu dut (.*);

    task automatic evaluate(input aluop_t op, input word_t expected);
        word_t target;
        d.op = op;
        rotation = op inside {OP_SLL, OP_ROL} ? ~amount : amount;
        target = d.indirect ? (source_a + d.imm) & ~32'd1 : d.fetch.pc + d.imm;
        #1;
        if (result.value !== expected || result.address !== source_a + d.imm || result.target !== target ||
            result.next_pc !== (d.jump ? target : d.fetch.pc + 4) || result.taken !== d.jump) begin
            $fatal(1, "%s %h %h shift %0d gives %h target %h expected %h target %h",
                op.name(), source_a, source_b, amount, result.value, result.target, expected, target);
        end
    endtask

    task automatic exercise(input word_t a, input word_t b, input int distance);
        word_t combined;
        source_a = a;
        source_b = b;
        amount = distance[4:0];
        d = '0;
        d.fetch.pc = $urandom() & ~32'd3;
        d.imm = $urandom();
        for (int i = 0; i < 4; i++) begin
            combined[i*8 +: 8] = a[i*8 +: 8] == 0 ? '0 : '1;
        end
        evaluate(OP_ADD, a + b);
        evaluate(OP_SUB, a - b);
        evaluate(OP_AND, a & b);
        evaluate(OP_OR, a | b);
        evaluate(OP_XOR, a ^ b);
        evaluate(OP_SLT, 32'($signed(a) < $signed(b)));
        evaluate(OP_SLTU, 32'(a < b));
        evaluate(OP_SLL, a << distance);
        evaluate(OP_SRL, a >> distance);
        evaluate(OP_SRA, $signed(a) >>> distance);
        evaluate(OP_ROL, (a << distance) | (a >> (32 - distance)));
        evaluate(OP_ROR, (a >> distance) | (a << (32 - distance)));
        evaluate(OP_ANDN, a & ~b);
        evaluate(OP_ORN, a | ~b);
        evaluate(OP_XNOR, ~(a ^ b));
        evaluate(OP_SH1ADD, a * 2 + b);
        evaluate(OP_SH2ADD, a * 4 + b);
        evaluate(OP_SH3ADD, a * 8 + b);
        evaluate(OP_SEXTB, 32'($signed(a[7:0])));
        evaluate(OP_SEXTH, 32'($signed(a[15:0])));
        evaluate(OP_ZEXTH, 32'(a[15:0]));
        evaluate(OP_ORCB, combined);
        evaluate(OP_REV8, {<<8{a}});
        evaluate(OP_BSET, a | (1 << distance));
        evaluate(OP_BCLR, a & ~(1 << distance));
        evaluate(OP_BINV, a ^ (1 << distance));
        evaluate(OP_BEXT, 32'(a[distance]));
        evaluate(OP_CZERO_EQZ, b == 0 ? 0 : a);
        evaluate(OP_CZERO_NEZ, b == 0 ? a : 0);
        d.pc_relative = 1;
        evaluate(OP_ADD, d.fetch.pc + d.imm);
        d.jump = 1;
        evaluate(OP_LINK, d.fetch.pc + 4);
        d.indirect = 1;
        evaluate(OP_LINK, d.fetch.pc + 4);
    endtask

    initial begin
        for (int bits = 0; bits < 32; bits++) begin
            exercise(32'h8000_0000, 0, bits);
            exercise(1 << bits, '1, bits);
            repeat (40) begin
                exercise($urandom(), $urandom(), bits);
            end
        end
        $display("PASS swift_alu_tb");
        $finish;
    end
endmodule
