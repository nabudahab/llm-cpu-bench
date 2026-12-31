`timescale 1ns/1ps
`include "core_uarch_pkg.vh"

// Drive an independent refill while expanding the preceding instruction.
// Round-trip signed immediates in all base formats and check the two
// source indices. Apply stale predictions, faults and reserved RV32 forms.
// Run: make sim configs/swift.toml BENCH=swift_decode_tb.sv
module swift_decode_tb;
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    word_t bits;
    predecode_t insert;
    fetch_t fetch;
    predecode_t stored;
    decoded_t decoded;

    swift_decode dut (.*);

    task automatic fill(input word_t instruction);
        bits = instruction;
        #1;
        stored = insert;
        fetch = '0;
        fetch.instruction = instruction;
        bits = ~instruction;
        #1;
    endtask

    task automatic check(input word_t offset, input regidx_t rd, input regidx_t a, input regidx_t b);
        if (decoded.illegal || decoded.fetch !== fetch || decoded.imm !== offset ||
            {decoded.rd, decoded.rs1, decoded.rs2} !== {rd, a, b}) begin
            $fatal(1, "Decode %h immediate %h regs %0d,%0d,%0d expected %h %0d,%0d,%0d",
                fetch.instruction, decoded.imm, decoded.rd, decoded.rs1, decoded.rs2, offset, rd, a, b);
        end
    endtask

    task automatic reserved(input word_t instruction);
        fill(instruction);
        if (!decoded.illegal || decoded.first || decoded.second || decoded.ordinary_memory || decoded.control) begin
            $fatal(1, "Reserved word %h eligible for a pair", instruction);
        end
    endtask

    initial begin
        repeat (4096) begin
            word_t value;
            regidx_t a;
            regidx_t b;
            regidx_t rd;
            value = $urandom();
            a = 5'($urandom());
            b = 5'($urandom());
            rd = 5'($urandom());
            fill({value[11:0], a, ADDI, rd, ITYPE});
            check(32'($signed(value[11:0])), rd, a, 0);
            if (!decoded.base_add || !decoded.simple || !decoded.immediate) begin
                $fatal(1, "Missing ADDI controls");
            end
            fetch.predicted = 1;
            #1;
            if (decoded.first || decoded.simple || !decoded.second) begin
                $fatal(1, "Stale prediction did not terminate a pair");
            end
            fill({value[11:5], b, a, SW, value[4:0], STYPE});
            check(32'($signed(value[11:0])), 0, a, b);
            if (!decoded.store || !decoded.ordinary_memory) begin
                $fatal(1, "Expected an ordinary store");
            end
            fetch.fault = 1;
            #1;
            if (decoded.first || decoded.second || decoded.ordinary_memory) begin
                $fatal(1, "A faulting fetch can issue a paired store");
            end
            fill({value[12], value[10:5], b, a, BLTU, value[4:1], value[11], BTYPE});
            check(32'($signed({value[12:1], 1'b0})), 0, a, b);
            if (!decoded.control || !decoded.branch || decoded.second == value[1]) begin
                $fatal(1, "Incorrect branch displacement alignment");
            end
            fill({value[20], value[10:1], value[11], value[19:12], rd, JAL});
            check(32'($signed({value[20:1], 1'b0})), rd, 0, 0);
            if (!decoded.jump || decoded.indirect || decoded.second == value[1]) begin
                $fatal(1, "Incorrect JAL displacement alignment");
            end
            fill({value[31:12], rd, AUIPC});
            check({value[31:12], 12'b0}, rd, 0, 0);
            if (!decoded.pc_relative || decoded.base_add) begin
                $fatal(1, "Incorrect AUIPC base");
            end
            fill({LR, value[1:0], 5'd0, a, LW, rd, AMO});
            check(0, rd, a, 0);
            if (!decoded.atomic || !decoded.load || decoded.store || decoded.first || decoded.second) begin
                $fatal(1, "Incorrect LR.W controls");
            end
        end
        reserved(32'hffff_ffff); // unimplemented opcode
        reserved({LR, 2'b00, 5'd1, 5'd2, LW, 5'd3, AMO}); // LR.W with rs2 nonzero
        reserved({12'd0, 5'd2, 3'd3, 5'd1, LOAD}); // LD in RV32
        reserved({12'd32, 5'd2, SLLI, 5'd1, ITYPE}); // SLLI with shamt[5] set
        reserved({12'd0, 5'd2, 3'd1, 5'd1, JALR}); // reserved JALR funct3
        $display("PASS swift_decode_tb");
        $finish;
    end
endmodule
