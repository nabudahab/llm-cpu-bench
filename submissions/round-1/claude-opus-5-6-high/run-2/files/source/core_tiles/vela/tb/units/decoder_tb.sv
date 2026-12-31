`timescale 1ns/1ps
`include "core_uarch_pkg.vh"

// Combinational decoder with HART_ID = 3. One hand-encoded instruction per operation, with
// its assembly beside it, is decoded and compared with the operands and traits listed in
// its row, then with its operation and immediate. A sweep over opcode, funct3, funct7 and
// the rs2 field compares stops with is_legal, a list of the instruction patterns of
// RV32IMAFD, Zba, Zbb, Zbs, Zicsr, Zifencei and the machine-mode instructions. Checks also
// that a failed fetch takes precedence over any instruction.
// Run: make sim source/core_tiles/vela/core.toml BENCH=decoder_tb
module decoder_tb;
    import core_uarch_pkg::*;

    localparam int HART_ID = 3;

    logic [31:0] instruction;
    logic fetch_fault;
    uop_t uop;
    logic stops;
    int legal_count = 0;

    decoder #(.HART_ID(HART_ID)) DUT (
        .instruction(instruction), .fetch_fault(fetch_fault), .uop(uop), .stops(stops)
    );

    function automatic bit has(input string letters, input byte letter);
        for (int i = 0; i < letters.len(); i++) begin
            if (letters[i] == letter) begin
                return 1'b1;
            end
        end
        return 1'b0;
    endfunction

    task automatic check_bit(input string name, input logic observed, input logic expected);
        assert (observed === expected)
            else begin
                $fatal(1, "%h: %s is %b, expected %b", instruction, name, observed, expected);
            end
    endtask

    // Decodes a legal instruction. Letters absent from a string name fields that are zero.
    // operands: d and D integer and floating-point destination, 1 and 2 integer sources,
    //   x y z floating-point sources, p the PC as a, i the immediate as b.
    // traits: l can_be_late, a early_a, b early_b, e result_early, q result_quick,
    //   w result_word, s result_slow, c is_control, j is_jal, t target_misaligned, k is_call,
    //   r is_return, f is_fp, o is_fp_arithmetic, m uses_rounding, n is_fp_memory, u is_fused.
    task automatic check(
        input logic [31:0] encoding,
        input unit_t unit,
        input string operands,
        input string traits
    );
        instruction = encoding;
        fetch_fault = 1'b0;
        #1;
        check_bit("stops", stops, 1'b0);
        assert (uop.unit === unit)
            else begin
                $fatal(1, "%h: unit %s, expected %s", instruction, uop.unit.name(), unit.name());
            end
        check_bit("writes_int", uop.writes_int, has(operands, "d"));
        check_bit("writes_fp", uop.writes_fp, has(operands, "D"));
        // A source that is x0 can count as read.
        check_bit("reads_a", uop.reads_a && encoding[19:15] != 0, has(operands, "1") && encoding[19:15] != 0);
        check_bit("reads_b", uop.reads_b && encoding[24:20] != 0, has(operands, "2") && encoding[24:20] != 0);
        check_bit("reads_fa", uop.reads_fa, has(operands, "x"));
        check_bit("reads_fb", uop.reads_fb, has(operands, "y"));
        check_bit("reads_fc", uop.reads_fc, has(operands, "z"));
        check_bit("a_is_pc", uop.a_is_pc, has(operands, "p"));
        check_bit("b_is_imm", uop.b_is_imm, has(operands, "i"));
        check_bit("can_be_late", uop.can_be_late, has(traits, "l"));
        check_bit("early_a", uop.early_a && encoding[19:15] != 0, has(traits, "a") && encoding[19:15] != 0);
        check_bit("early_b", uop.early_b && encoding[24:20] != 0, has(traits, "b") && encoding[24:20] != 0);
        check_bit("result_early", uop.result_early, has(traits, "e"));
        check_bit("result_quick", uop.result_quick, has(traits, "q"));
        check_bit("result_word", uop.result_word, has(traits, "w"));
        check_bit("result_slow", uop.result_slow, has(traits, "s"));
        check_bit("is_control", uop.is_control, has(traits, "c"));
        check_bit("is_jal", uop.is_jal, has(traits, "j"));
        check_bit("target_misaligned", uop.target_misaligned, has(traits, "t"));
        check_bit("is_call", uop.is_call, has(traits, "k"));
        check_bit("is_return", uop.is_return, has(traits, "r"));
        check_bit("is_fp", uop.is_fp, has(traits, "f"));
        check_bit("is_fp_arithmetic", uop.is_fp_arithmetic, has(traits, "o"));
        check_bit("uses_rounding", uop.uses_rounding, has(traits, "m"));
        check_bit("is_fp_memory", uop.is_fp_memory, has(traits, "n"));
        check_bit("is_fused", uop.is_fused, has(traits, "u"));
        // An integer source that is not read names x0.
        assert (uop.rd === encoding[11:7] && uop.rs1 === (uop.reads_a ? encoding[19:15] : 5'd0) &&
            uop.rs2 === (uop.reads_b ? encoding[24:20] : 5'd0) && uop.fs1 === encoding[19:15] &&
            uop.fs2 === encoding[24:20] && uop.fs3 === encoding[31:27] && uop.funct3 === encoding[14:12])
            else begin
                $fatal(1, "%h: rd %0d rs1 %0d rs2 %0d fs1 %0d fs2 %0d fs3 %0d funct3 %0d", instruction, uop.rd,
                    uop.rs1, uop.rs2, uop.fs1, uop.fs2, uop.fs3, uop.funct3);
            end
    endtask

    // The tasks below check further fields of the instruction decoded last.
    task automatic check_immediate(input logic [31:0] expected);
        assert (uop.imm === expected)
            else begin
                $fatal(1, "%h: immediate %h, expected %h", instruction, uop.imm, expected);
            end
    endtask

    // The ALU uses the low five bits of b as a shift amount or bit index.
    task automatic check_shift_amount(input logic [4:0] expected);
        assert (uop.imm[4:0] === expected)
            else begin
                $fatal(1, "%h: shift amount %0d, expected %0d", instruction, uop.imm[4:0], expected);
            end
    endtask

    task automatic check_alu(
        input logic [31:0] encoding,
        input string operands,
        input alu_op_t operation, // group, is_slt, fn, sub, is_unsigned
        input logic quick
    );
        check(encoding, UNIT_ALU, operands, quick ? "leq" : "le");
        assert (uop.alu === operation)
            else begin
                $fatal(1, "%h: ALU operation %p, expected %p", instruction, uop.alu, operation);
            end
    endtask

    task automatic check_branch(input logic [31:0] offset, input logic is_unsigned);
        check_immediate(offset);
        check_bit("alu.is_unsigned", uop.alu.is_unsigned, is_unsigned);
    endtask

    // The multiplier takes funct5[4] as is_count and funct5[1:0] as count_op.
    task automatic check_funct5(input logic [4:0] expected);
        assert (uop.funct5 === expected)
            else begin
                $fatal(1, "%h: funct5 %h, expected %h", instruction, uop.funct5, expected);
            end
    endtask

    task automatic check_memory(input memory_op_t operation, input logic [31:0] offset);
        check_immediate(offset);
        assert (uop.memory_op === operation)
            else begin
                $fatal(1, "%h: memory operation %s, expected %s", instruction, uop.memory_op.name(),
                    operation.name());
            end
    endtask

    task automatic check_double(input logic is_double);
        check_bit("is_double", uop.is_double, is_double);
        check_funct5(instruction[31:27]);
    endtask

    task automatic check_float(input logic is_double, input logic [1:0] operation);
        check_bit("is_double", uop.is_double, is_double);
        assert (uop.fma_op === operation)
            else begin
                $fatal(1, "%h: fma_op %0d, expected %0d", instruction, uop.fma_op, operation);
            end
    endtask

    task automatic check_system(input system_op_t operation);
        assert (uop.system_op === operation)
            else begin
                $fatal(1, "%h: system operation %s, expected %s", instruction, uop.system_op.name(),
                    operation.name());
            end
    endtask

    task automatic check_integer();
        check_alu(32'hfedcb537, "di", '{ALU_ADD, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // lui a0, 0xfedcb
        check_immediate(32'hfedcb000);
        check_alu(32'h12345517, "dpi", '{ALU_ADD, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // auipc a0, 0x12345
        check_immediate(32'h12345000);
        check_alu(32'h80058513, "d1i", '{ALU_ADD, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // addi a0, a1, -2048
        check_immediate(-2048);
        check_alu(32'h7ff58513, "d1i", '{ALU_ADD, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // addi a0, a1, 2047
        check_immediate(2047);
        check_alu(32'hffb5a513, "d1i", '{ALU_OTHER, 1'b1, 3'd0, 1'b0, 1'b0}, 1'b0); // slti a0, a1, -5
        check_immediate(-5);
        check_alu(32'h0015b513, "d1i", '{ALU_OTHER, 1'b1, 3'd0, 1'b0, 1'b1}, 1'b0); // sltiu a0, a1, 1
        check_immediate(1);
        check_alu(32'hfff5c513, "d1i", '{ALU_LOGIC, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // xori a0, a1, -1
        check_immediate(-1);
        check_alu(32'h5555e513, "d1i", '{ALU_LOGIC, 1'b0, 3'd1, 1'b0, 1'b0}, 1'b1); // ori a0, a1, 1365
        check_immediate(1365);
        check_alu(32'h0ff5f513, "d1i", '{ALU_LOGIC, 1'b0, 3'd2, 1'b0, 1'b0}, 1'b1); // andi a0, a1, 255
        check_immediate(255);
        check_alu(32'h01f59513, "d1i", '{ALU_SHIFT, 1'b0, 3'd1, 1'b0, 1'b0}, 1'b0); // slli a0, a1, 31
        check_shift_amount(31);
        check_alu(32'h0075d513, "d1i", '{ALU_SHIFT, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b0); // srli a0, a1, 7
        check_shift_amount(7);
        check_alu(32'h4105d513, "d1i", '{ALU_SHIFT, 1'b0, 3'd4, 1'b0, 1'b0}, 1'b0); // srai a0, a1, 16
        check_shift_amount(16);
        check_alu(32'h00c58533, "d12", '{ALU_ADD, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // add a0, a1, a2
        check_alu(32'h40c58533, "d12", '{ALU_ADD, 1'b0, 3'd0, 1'b1, 1'b0}, 1'b1); // sub a0, a1, a2
        check_alu(32'h00c59533, "d12", '{ALU_SHIFT, 1'b0, 3'd1, 1'b0, 1'b0}, 1'b0); // sll a0, a1, a2
        check_alu(32'h00c5a533, "d12", '{ALU_OTHER, 1'b1, 3'd0, 1'b0, 1'b0}, 1'b0); // slt a0, a1, a2
        check_alu(32'h00c5b533, "d12", '{ALU_OTHER, 1'b1, 3'd0, 1'b0, 1'b1}, 1'b0); // sltu a0, a1, a2
        check_alu(32'h00c5c533, "d12", '{ALU_LOGIC, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // xor a0, a1, a2
        check_alu(32'h00c5d533, "d12", '{ALU_SHIFT, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b0); // srl a0, a1, a2
        check_alu(32'h40c5d533, "d12", '{ALU_SHIFT, 1'b0, 3'd4, 1'b0, 1'b0}, 1'b0); // sra a0, a1, a2
        check_alu(32'h00c5e533, "d12", '{ALU_LOGIC, 1'b0, 3'd1, 1'b0, 1'b0}, 1'b1); // or a0, a1, a2
        check_alu(32'h00c5f533, "d12", '{ALU_LOGIC, 1'b0, 3'd2, 1'b0, 1'b0}, 1'b1); // and a0, a1, a2
        check_alu(32'h00c58033, "12", '{ALU_ADD, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // add zero, a1, a2
    endtask

    task automatic check_bit_manipulation();
        check_alu(32'h20c5a533, "d12", '{ALU_ADD, 1'b0, 3'd1, 1'b0, 1'b0}, 1'b1); // sh1add a0, a1, a2
        check_alu(32'h20c5c533, "d12", '{ALU_ADD, 1'b0, 3'd2, 1'b0, 1'b0}, 1'b1); // sh2add a0, a1, a2
        check_alu(32'h20c5e533, "d12", '{ALU_ADD, 1'b0, 3'd3, 1'b0, 1'b0}, 1'b1); // sh3add a0, a1, a2
        check_alu(32'h40c5f533, "d12", '{ALU_LOGIC, 1'b0, 3'd2, 1'b1, 1'b0}, 1'b1); // andn a0, a1, a2
        check_alu(32'h40c5e533, "d12", '{ALU_LOGIC, 1'b0, 3'd1, 1'b1, 1'b0}, 1'b1); // orn a0, a1, a2
        check_alu(32'h40c5c533, "d12", '{ALU_LOGIC, 1'b0, 3'd0, 1'b1, 1'b0}, 1'b1); // xnor a0, a1, a2
        check_alu(32'h0ac5c533, "d12", '{ALU_LOGIC, 1'b0, 3'd3, 1'b0, 1'b0}, 1'b0); // min a0, a1, a2
        check_alu(32'h0ac5d533, "d12", '{ALU_LOGIC, 1'b0, 3'd3, 1'b0, 1'b1}, 1'b0); // minu a0, a1, a2
        check_alu(32'h0ac5e533, "d12", '{ALU_LOGIC, 1'b0, 3'd7, 1'b0, 1'b0}, 1'b0); // max a0, a1, a2
        check_alu(32'h0ac5f533, "d12", '{ALU_LOGIC, 1'b0, 3'd7, 1'b0, 1'b1}, 1'b0); // maxu a0, a1, a2
        check_alu(32'h60c59533, "d12", '{ALU_SHIFT, 1'b0, 3'd3, 1'b0, 1'b0}, 1'b0); // rol a0, a1, a2
        check_alu(32'h60c5d533, "d12", '{ALU_SHIFT, 1'b0, 3'd2, 1'b0, 1'b0}, 1'b0); // ror a0, a1, a2
        check_alu(32'h28c59533, "d12", '{ALU_LOGIC, 1'b0, 3'd5, 1'b0, 1'b0}, 1'b0); // bset a0, a1, a2
        check_alu(32'h48c59533, "d12", '{ALU_LOGIC, 1'b0, 3'd6, 1'b1, 1'b0}, 1'b0); // bclr a0, a1, a2
        check_alu(32'h68c59533, "d12", '{ALU_LOGIC, 1'b0, 3'd4, 1'b0, 1'b0}, 1'b0); // binv a0, a1, a2
        check_alu(32'h48c5d533, "d12", '{ALU_SHIFT, 1'b0, 3'd6, 1'b0, 1'b0}, 1'b0); // bext a0, a1, a2
        check_alu(32'h61f5d513, "d1i", '{ALU_SHIFT, 1'b0, 3'd2, 1'b0, 1'b0}, 1'b0); // rori a0, a1, 31
        check_shift_amount(31);
        check_alu(32'h28059513, "d1i", '{ALU_LOGIC, 1'b0, 3'd5, 1'b0, 1'b0}, 1'b0); // bseti a0, a1, 0
        check_shift_amount(0);
        check_alu(32'h49f59513, "d1i", '{ALU_LOGIC, 1'b0, 3'd6, 1'b1, 1'b0}, 1'b0); // bclri a0, a1, 31
        check_shift_amount(31);
        check_alu(32'h69059513, "d1i", '{ALU_LOGIC, 1'b0, 3'd4, 1'b0, 1'b0}, 1'b0); // binvi a0, a1, 16
        check_shift_amount(16);
        check_alu(32'h4855d513, "d1i", '{ALU_SHIFT, 1'b0, 3'd6, 1'b0, 1'b0}, 1'b0); // bexti a0, a1, 5
        check_shift_amount(5);
        check_alu(32'h0805c533, "d1", '{ALU_OTHER, 1'b0, 3'd2, 1'b0, 1'b0}, 1'b1); // zext.h a0, a1
        check_alu(32'h60459513, "d1i", '{ALU_OTHER, 1'b0, 3'd0, 1'b0, 1'b0}, 1'b1); // sext.b a0, a1
        check_alu(32'h60559513, "d1i", '{ALU_OTHER, 1'b0, 3'd1, 1'b0, 1'b0}, 1'b1); // sext.h a0, a1
        check_alu(32'h6985d513, "d1i", '{ALU_OTHER, 1'b0, 3'd3, 1'b0, 1'b0}, 1'b1); // rev8 a0, a1
        check_alu(32'h2875d513, "d1i", '{ALU_OTHER, 1'b0, 3'd4, 1'b0, 1'b0}, 1'b1); // orc.b a0, a1
        check(32'h60059513, UNIT_MULTIPLY, "d1i", "a"); // clz a0, a1
        check_funct5(5'h10);
        check(32'h60159513, UNIT_MULTIPLY, "d1i", "a"); // ctz a0, a1
        check_funct5(5'h11);
        check(32'h60259513, UNIT_MULTIPLY, "d1i", "a"); // cpop a0, a1
        check_funct5(5'h12);
    endtask

    task automatic check_multiplication_and_division();
        check(32'h02c58533, UNIT_MULTIPLY, "d12", "ab"); // mul a0, a1, a2
        check_funct5(5'h00);
        check(32'h02c59533, UNIT_MULTIPLY, "d12", "ab"); // mulh a0, a1, a2
        check_funct5(5'h00);
        check(32'h02c5a533, UNIT_MULTIPLY, "d12", "ab"); // mulhsu a0, a1, a2
        check_funct5(5'h00);
        check(32'h02c5b533, UNIT_MULTIPLY, "d12", "ab"); // mulhu a0, a1, a2
        check_funct5(5'h00);
        check(32'h02c5c533, UNIT_DIVIDE, "d12", "ab"); // div a0, a1, a2
        check(32'h02c5d533, UNIT_DIVIDE, "d12", "ab"); // divu a0, a1, a2
        check(32'h02c5e533, UNIT_DIVIDE, "d12", "ab"); // rem a0, a1, a2
        check(32'h02c5f533, UNIT_DIVIDE, "d12", "ab"); // remu a0, a1, a2
    endtask

    task automatic check_control_transfer();
        check(32'h80c58063, UNIT_BRANCH, "12", "leqc"); // beq a1, a2, .-4096
        check_branch(-4096, 1'b0);
        check(32'h80c59063, UNIT_BRANCH, "12", "leqc"); // bne a1, a2, .-4096
        check_branch(-4096, 1'b0);
        check(32'h80c5c063, UNIT_BRANCH, "12", "leqc"); // blt a1, a2, .-4096
        check_branch(-4096, 1'b0);
        check(32'h80c5d063, UNIT_BRANCH, "12", "leqc"); // bge a1, a2, .-4096
        check_branch(-4096, 1'b0);
        check(32'h80c5e063, UNIT_BRANCH, "12", "leqc"); // bltu a1, a2, .-4096
        check_branch(-4096, 1'b1);
        check(32'h80c5f063, UNIT_BRANCH, "12", "leqc"); // bgeu a1, a2, .-4096
        check_branch(-4096, 1'b1);
        check(32'h00c58363, UNIT_BRANCH, "12", "leqct"); // beq a1, a2, .+6
        check_branch(6, 1'b0);
        check(32'h7ec58ee3, UNIT_BRANCH, "12", "leqc"); // beq a1, a2, .+4092
        check_branch(4092, 1'b0);
        check(32'h800000ef, UNIT_BRANCH, "dp", "leqcjk"); // jal ra, .-1048576
        check_immediate(-1048576);
        check(32'h7fdff2ef, UNIT_BRANCH, "dp", "leqcjk"); // jal t0, .+1048572
        check_immediate(1048572);
        check(32'h0010006f, UNIT_BRANCH, "p", "leqcj"); // jal zero, .+2048
        check_immediate(2048);
        check(32'h0060056f, UNIT_BRANCH, "dp", "leqcjt"); // jal a0, .+6
        check_immediate(6);
        check(32'hffc580e7, UNIT_JALR, "d1", "ack"); // jalr ra, -4(a1)
        check_immediate(-4);
        check(32'h00008067, UNIT_JALR, "1", "acr"); // jalr zero, 0(ra)
        check_immediate(0);
        check(32'h00028067, UNIT_JALR, "1", "acr"); // jalr zero, 0(t0)
        check_immediate(0);
        check(32'h00858067, UNIT_JALR, "1", "ac"); // jalr zero, 8(a1)
        check_immediate(8);
        check(32'h000280e7, UNIT_JALR, "d1", "ack"); // jalr ra, 0(t0)
        check_immediate(0);
    endtask

    task automatic check_memory_access();
        check(32'hffd58503, UNIT_MEMORY, "d1", "a"); // lb a0, -3(a1)
        check_memory(MEM_LOAD, -3);
        check(32'hffd59503, UNIT_MEMORY, "d1", "a"); // lh a0, -3(a1)
        check_memory(MEM_LOAD, -3);
        check(32'hffd5a503, UNIT_MEMORY, "d1", "aw"); // lw a0, -3(a1)
        check_memory(MEM_LOAD, -3);
        check(32'hffd5c503, UNIT_MEMORY, "d1", "a"); // lbu a0, -3(a1)
        check_memory(MEM_LOAD, -3);
        check(32'hffd5d503, UNIT_MEMORY, "d1", "a"); // lhu a0, -3(a1)
        check_memory(MEM_LOAD, -3);
        check(32'h80c580a3, UNIT_MEMORY, "12", "a"); // sb a2, -2047(a1)
        check_memory(MEM_STORE, -2047);
        check(32'h80c590a3, UNIT_MEMORY, "12", "a"); // sh a2, -2047(a1)
        check_memory(MEM_STORE, -2047);
        check(32'h80c5a0a3, UNIT_MEMORY, "12", "a"); // sw a2, -2047(a1)
        check_memory(MEM_STORE, -2047);
        check(32'h7fe5a507, UNIT_MEMORY, "D1", "awfn"); // flw fa0, 2046(a1)
        check_memory(MEM_LOAD, 2046);
        check(32'h0085b507, UNIT_MEMORY, "D1", "afn"); // fld fa0, 8(a1)
        check_memory(MEM_LOAD, 8);
        check(32'hfec5ac27, UNIT_MEMORY, "1y", "afn"); // fsw fa2, -8(a1)
        check_memory(MEM_STORE, -8);
        check(32'hfec5bc27, UNIT_MEMORY, "1y", "afn"); // fsd fa2, -8(a1)
        check_memory(MEM_STORE, -8);
        check(32'h1005a52f, UNIT_MEMORY, "d1", "aw"); // lr.w a0, (a1)
        check_memory(MEM_LR, 0);
        check(32'h1ec5a52f, UNIT_MEMORY, "d12", "abw"); // sc.w.aqrl a0, a2, (a1)
        check_memory(MEM_SC, 0);
        check(32'h08c5a52f, UNIT_MEMORY, "d12", "abw"); // amoswap.w a0, a2, (a1)
        check_memory(MEM_AMO, 0);
        check(32'h00c5a52f, UNIT_MEMORY, "d12", "abw"); // amoadd.w a0, a2, (a1)
        check_memory(MEM_AMO, 0);
        check(32'h20c5a52f, UNIT_MEMORY, "d12", "abw"); // amoxor.w a0, a2, (a1)
        check_memory(MEM_AMO, 0);
        check(32'h60c5a52f, UNIT_MEMORY, "d12", "abw"); // amoand.w a0, a2, (a1)
        check_memory(MEM_AMO, 0);
        check(32'h44c5a52f, UNIT_MEMORY, "d12", "abw"); // amoor.w.aq a0, a2, (a1)
        check_memory(MEM_AMO, 0);
        check(32'h80c5a52f, UNIT_MEMORY, "d12", "abw"); // amomin.w a0, a2, (a1)
        check_memory(MEM_AMO, 0);
        check(32'ha0c5a52f, UNIT_MEMORY, "d12", "abw"); // amomax.w a0, a2, (a1)
        check_memory(MEM_AMO, 0);
        check(32'hc0c5a52f, UNIT_MEMORY, "d12", "abw"); // amominu.w a0, a2, (a1)
        check_memory(MEM_AMO, 0);
        check(32'he0c5a52f, UNIT_MEMORY, "d12", "abw"); // amomaxu.w a0, a2, (a1)
        check_memory(MEM_AMO, 0);
    endtask

    task automatic check_floating_point();
        check(32'h68c5f543, UNIT_FMA, "Dxyz", "fomu"); // fmadd.s fa0, fa1, fa2, fa3
        check_float(1'b0, 2'd0);
        check(32'h6ac5f543, UNIT_FMA, "Dxyz", "fomu"); // fmadd.d fa0, fa1, fa2, fa3
        check_float(1'b1, 2'd0);
        check(32'h68c5f547, UNIT_FMA, "Dxyz", "fomu"); // fmsub.s fa0, fa1, fa2, fa3
        check_float(1'b0, 2'd1);
        check(32'h6ac5f547, UNIT_FMA, "Dxyz", "fomu"); // fmsub.d fa0, fa1, fa2, fa3
        check_float(1'b1, 2'd1);
        check(32'h68c5f54b, UNIT_FMA, "Dxyz", "fomu"); // fnmsub.s fa0, fa1, fa2, fa3
        check_float(1'b0, 2'd2);
        check(32'h6ac5f54b, UNIT_FMA, "Dxyz", "fomu"); // fnmsub.d fa0, fa1, fa2, fa3
        check_float(1'b1, 2'd2);
        check(32'h68c5f54f, UNIT_FMA, "Dxyz", "fomu"); // fnmadd.s fa0, fa1, fa2, fa3
        check_float(1'b0, 2'd3);
        check(32'h6ac5f54f, UNIT_FMA, "Dxyz", "fomu"); // fnmadd.d fa0, fa1, fa2, fa3
        check_float(1'b1, 2'd3);
        check(32'h00c5f553, UNIT_FMA, "Dxy", "fom"); // fadd.s fa0, fa1, fa2, dyn
        check_double(1'b0);
        check(32'h08c59553, UNIT_FMA, "Dxy", "fom"); // fsub.s fa0, fa1, fa2, rtz
        check_double(1'b0);
        check(32'h10c5f553, UNIT_FMA, "Dxy", "fom"); // fmul.s fa0, fa1, fa2, dyn
        check_double(1'b0);
        check(32'h18c5f553, UNIT_FDIV, "Dxy", "fom"); // fdiv.s fa0, fa1, fa2, dyn
        check_double(1'b0);
        check(32'h5805c553, UNIT_FDIV, "Dx", "fom"); // fsqrt.s fa0, fa1, rmm
        check_double(1'b0);
        check(32'h20c58553, UNIT_FMISC, "Dxy", "fo"); // fsgnj.s fa0, fa1, fa2
        check_double(1'b0);
        check(32'h20c59553, UNIT_FMISC, "Dxy", "fo"); // fsgnjn.s fa0, fa1, fa2
        check_double(1'b0);
        check(32'h20c5a553, UNIT_FMISC, "Dxy", "fo"); // fsgnjx.s fa0, fa1, fa2
        check_double(1'b0);
        check(32'h28c58553, UNIT_FMISC, "Dxy", "fo"); // fmin.s fa0, fa1, fa2
        check_double(1'b0);
        check(32'h28c59553, UNIT_FMISC, "Dxy", "fo"); // fmax.s fa0, fa1, fa2
        check_double(1'b0);
        check(32'ha0c5a553, UNIT_FMISC, "dxy", "fo"); // feq.s a0, fa1, fa2
        check_double(1'b0);
        check(32'ha0c59553, UNIT_FMISC, "dxy", "fo"); // flt.s a0, fa1, fa2
        check_double(1'b0);
        check(32'ha0c58553, UNIT_FMISC, "dxy", "fo"); // fle.s a0, fa1, fa2
        check_double(1'b0);
        check(32'hc0059553, UNIT_FMISC, "dx", "foms"); // fcvt.w.s a0, fa1, rtz
        check_double(1'b0);
        check(32'hc0159553, UNIT_FMISC, "dx", "foms"); // fcvt.wu.s a0, fa1, rtz
        check_double(1'b0);
        check(32'hd005f553, UNIT_FMA, "D1", "afom"); // fcvt.s.w fa0, a1
        check_double(1'b0);
        check(32'hd015f553, UNIT_FMA, "D1", "afom"); // fcvt.s.wu fa0, a1
        check_double(1'b0);
        check(32'he0059553, UNIT_FMISC, "dx", "fo"); // fclass.s a0, fa1
        check_double(1'b0);
        check(32'h02c5f553, UNIT_FMA, "Dxy", "fom"); // fadd.d fa0, fa1, fa2, dyn
        check_double(1'b1);
        check(32'h0ac59553, UNIT_FMA, "Dxy", "fom"); // fsub.d fa0, fa1, fa2, rtz
        check_double(1'b1);
        check(32'h12c5f553, UNIT_FMA, "Dxy", "fom"); // fmul.d fa0, fa1, fa2, dyn
        check_double(1'b1);
        check(32'h1ac5f553, UNIT_FDIV, "Dxy", "fom"); // fdiv.d fa0, fa1, fa2, dyn
        check_double(1'b1);
        check(32'h5a05c553, UNIT_FDIV, "Dx", "fom"); // fsqrt.d fa0, fa1, rmm
        check_double(1'b1);
        check(32'h22c58553, UNIT_FMISC, "Dxy", "fo"); // fsgnj.d fa0, fa1, fa2
        check_double(1'b1);
        check(32'h22c59553, UNIT_FMISC, "Dxy", "fo"); // fsgnjn.d fa0, fa1, fa2
        check_double(1'b1);
        check(32'h22c5a553, UNIT_FMISC, "Dxy", "fo"); // fsgnjx.d fa0, fa1, fa2
        check_double(1'b1);
        check(32'h2ac58553, UNIT_FMISC, "Dxy", "fo"); // fmin.d fa0, fa1, fa2
        check_double(1'b1);
        check(32'h2ac59553, UNIT_FMISC, "Dxy", "fo"); // fmax.d fa0, fa1, fa2
        check_double(1'b1);
        check(32'ha2c5a553, UNIT_FMISC, "dxy", "fo"); // feq.d a0, fa1, fa2
        check_double(1'b1);
        check(32'ha2c59553, UNIT_FMISC, "dxy", "fo"); // flt.d a0, fa1, fa2
        check_double(1'b1);
        check(32'ha2c58553, UNIT_FMISC, "dxy", "fo"); // fle.d a0, fa1, fa2
        check_double(1'b1);
        check(32'hc2059553, UNIT_FMISC, "dx", "foms"); // fcvt.w.d a0, fa1, rtz
        check_double(1'b1);
        check(32'hc2159553, UNIT_FMISC, "dx", "foms"); // fcvt.wu.d a0, fa1, rtz
        check_double(1'b1);
        check(32'hd2058553, UNIT_FMA, "D1", "afom"); // fcvt.d.w fa0, a1
        check_double(1'b1);
        check(32'hd2158553, UNIT_FMA, "D1", "afom"); // fcvt.d.wu fa0, a1
        check_double(1'b1);
        check(32'he2059553, UNIT_FMISC, "dx", "fo"); // fclass.d a0, fa1
        check_double(1'b1);
        check(32'h4015f553, UNIT_FMA, "Dx", "fom"); // fcvt.s.d fa0, fa1
        check_double(1'b0);
        check(32'h42058553, UNIT_FMA, "Dx", "fom"); // fcvt.d.s fa0, fa1
        check_double(1'b1);
        check(32'he0058553, UNIT_FMISC, "dx", "fo"); // fmv.x.w a0, fa1
        check_double(1'b0);
        check(32'hf0058553, UNIT_FMISC, "D1", "afo"); // fmv.w.x fa0, a1
        check_double(1'b0);
    endtask

    task automatic check_system_instructions();
        check(32'h0ff0000f, UNIT_SYSTEM, "", ""); // fence
        check_system(SYS_FENCE);
        check(32'h0120000f, UNIT_SYSTEM, "", ""); // fence w, r
        check_system(SYS_FENCE);
        check(32'h0480000f, UNIT_SYSTEM, "", ""); // fence o, i
        check_system(SYS_FENCE);
        check(32'h8330000f, UNIT_SYSTEM, "", ""); // fence.tso
        check_system(SYS_FENCE);
        check(32'h0230000f, UNIT_ALU, "i", "leq"); // fence r, rw
        check(32'h0310000f, UNIT_ALU, "i", "leq"); // fence rw, w
        check(32'h08f0000f, UNIT_ALU, "i", "leq"); // fence i, iorw
        check(32'h0110000f, UNIT_ALU, "i", "leq"); // fence w, w
        check(32'h0000100f, UNIT_SYSTEM, "", ""); // fence.i
        check_system(SYS_FENCE_I);
        check(32'h00000073, UNIT_SYSTEM, "", ""); // ecall
        check_system(SYS_ECALL);
        check(32'h00100073, UNIT_SYSTEM, "", ""); // ebreak
        check_system(SYS_EBREAK);
        check(32'h30200073, UNIT_SYSTEM, "", ""); // mret
        check_system(SYS_MRET);
        check(32'h10500073, UNIT_SYSTEM, "", ""); // wfi
        check_system(SYS_WFI);
        check(32'h30059573, UNIT_SYSTEM, "d1", "a"); // csrrw a0, mstatus, a1
        check_system(SYS_CSR);
        check(32'h3005a573, UNIT_SYSTEM, "d1", "a"); // csrrs a0, mstatus, a1
        check_system(SYS_CSR);
        check(32'h3005b573, UNIT_SYSTEM, "d1", "a"); // csrrc a0, mstatus, a1
        check_system(SYS_CSR);
        check(32'h340fd573, UNIT_SYSTEM, "d", ""); // csrrwi a0, mscratch, 31
        check_system(SYS_CSR);
        check(32'h340fe573, UNIT_SYSTEM, "d", ""); // csrrsi a0, mscratch, 31
        check_system(SYS_CSR);
        check(32'h340ff573, UNIT_SYSTEM, "d", ""); // csrrci a0, mscratch, 31
        check_system(SYS_CSR);
        check(32'hf145a573, UNIT_SYSTEM, "d1", "a"); // csrrs a0, mhartid, a1
        check_system(SYS_CSR);
        check(32'hf1401073, UNIT_SYSTEM, "1", "a"); // csrrw zero, mhartid, zero
        check_system(SYS_CSR);
        check(32'hf1402573, UNIT_ALU, "di", "leq"); // csrr a0, mhartid
        check_immediate(HART_ID);
        check(32'hf1402073, UNIT_ALU, "i", "leq"); // csrr zero, mhartid
    endtask

    task automatic check_illegal(input logic [31:0] encoding);
        instruction = encoding;
        fetch_fault = 1'b0;
        #1;
        check_bit("stops", stops, 1'b1);
        check_system(SYS_ILLEGAL);
    endtask

    task automatic check_illegal_encodings();
        check_illegal(32'h00000000);
        check_illegal(32'hffffffff);
        check_illegal(32'h00004501); // c.li a0, 0 in the low half
        check_illegal(32'h02059513); // slli a0, a1, 32
        check_illegal(32'h0005b503); // ld a0, 0(a1)
        check_illegal(32'h0005e503); // lwu a0, 0(a1)
        check_illegal(32'h00c5b023); // sd a2, 0(a1)
        check_illegal(32'h0005851b); // addiw a0, a1, 0
        check_illegal(32'h00c5853b); // addw a0, a1, a2
        check_illegal(32'h0005a063); // branch with funct3 2
        check_illegal(32'h00059567); // jalr with funct3 1
        check_illegal(32'h10c5a52f); // lr.w a0, (a1) with rs2 = a2
        check_illegal(32'h00c5b52f); // amoadd.d a0, a2, (a1)
        check_illegal(32'h28c5a52f); // amocas.w a0, a2, (a1)
        check_illegal(32'h0ac59533); // clmul a0, a1, a2
        check_illegal(32'h08c5c533); // pack a0, a1, a2
        check_illegal(32'h60359513); // clz group with rs2 field 3
        check_illegal(32'h00c5d553); // fadd.s with rounding mode 5
        check_illegal(32'h04c5f553); // fadd.h fa0, fa1, fa2
        check_illegal(32'h4005f553); // fcvt.s.s fa0, fa1
        check_illegal(32'he2058553); // fmv.x.d a0, fa1
        check_illegal(32'hc025f553); // fcvt.l.s a0, fa1
        check_illegal(32'h0005c007); // flq ft0, 0(a1)
        check_illegal(32'h10200073); // sret
        check_illegal(32'h12000073); // sfence.vma
        check_illegal(32'h00200073); // uret
        check_illegal(32'h300000f3); // mstatus address with funct3 0
        check_illegal(32'h30054573); // funct3 4
        check_illegal(32'h0000200f); // cbo.inval (zero)
    endtask

    // A pattern has 32 digits: funct7 or funct5 and format, rs2, rs1, funct3, rd, opcode.
    function automatic bit is_legal(input logic [31:0] encoding);
        bit rounding_ok;
        rounding_ok = encoding[14:12] != 3'd5 && encoding[14:12] != 3'd6;
        casez (encoding)
            32'b???????_?????_?????_???_?????_0110111, // lui
            32'b???????_?????_?????_???_?????_0010111, // auipc
            32'b???????_?????_?????_???_?????_1101111, // jal
            32'b???????_?????_?????_000_?????_1100111, // jalr
            32'b???????_?????_?????_00?_?????_1100011, // beq, bne
            32'b???????_?????_?????_1??_?????_1100011, // blt, bge, bltu, bgeu
            32'b???????_?????_?????_00?_?????_0000011, // lb, lh
            32'b???????_?????_?????_010_?????_0000011, // lw
            32'b???????_?????_?????_10?_?????_0000011, // lbu, lhu
            32'b???????_?????_?????_00?_?????_0100011, // sb, sh
            32'b???????_?????_?????_010_?????_0100011, // sw
            32'b???????_?????_?????_01?_?????_0000111, // flw, fld
            32'b???????_?????_?????_01?_?????_0100111, // fsw, fsd
            32'b???????_?????_?????_00?_?????_0001111: begin // fence, fence.i
                return 1'b1;
            end

            32'b???????_?????_?????_000_?????_0010011, // addi
            32'b???????_?????_?????_01?_?????_0010011, // slti, sltiu
            32'b???????_?????_?????_1?0_?????_0010011, // xori, ori
            32'b???????_?????_?????_111_?????_0010011, // andi
            32'b0000000_?????_?????_?01_?????_0010011, // slli, srli
            32'b0100000_?????_?????_101_?????_0010011, // srai
            32'b0010100_?????_?????_001_?????_0010011, // bseti
            32'b0100100_?????_?????_?01_?????_0010011, // bclri, bexti
            32'b0110100_?????_?????_001_?????_0010011, // binvi
            32'b0110000_?????_?????_101_?????_0010011, // rori
            32'b0110000_0000?_?????_001_?????_0010011, // clz, ctz
            32'b0110000_00010_?????_001_?????_0010011, // cpop
            32'b0110000_0010?_?????_001_?????_0010011, // sext.b, sext.h
            32'b0110100_11000_?????_101_?????_0010011, // rev8
            32'b0010100_00111_?????_101_?????_0010011: begin // orc.b
                return 1'b1;
            end

            32'b0000000_?????_?????_???_?????_0110011, // add, sll, slt, sltu, xor, srl, or, and
            32'b0000001_?????_?????_???_?????_0110011, // mul to remu
            32'b0100000_?????_?????_000_?????_0110011, // sub
            32'b0100000_?????_?????_10?_?????_0110011, // xnor, sra
            32'b0100000_?????_?????_11?_?????_0110011, // orn, andn
            32'b0010000_?????_?????_010_?????_0110011, // sh1add
            32'b0010000_?????_?????_1?0_?????_0110011, // sh2add, sh3add
            32'b0000101_?????_?????_1??_?????_0110011, // min, minu, max, maxu
            32'b0000100_00000_?????_100_?????_0110011, // zext.h
            32'b0110000_?????_?????_?01_?????_0110011, // rol, ror
            32'b0010100_?????_?????_001_?????_0110011, // bset
            32'b0100100_?????_?????_?01_?????_0110011, // bclr, bext
            32'b0110100_?????_?????_001_?????_0110011: begin // binv
                return 1'b1;
            end

            32'b00010??_00000_?????_010_?????_0101111, // lr.w
            32'b00011??_?????_?????_010_?????_0101111, // sc.w
            32'b0000???_?????_?????_010_?????_0101111, // amoadd.w, amoswap.w
            32'b0?100??_?????_?????_010_?????_0101111, // amoxor.w, amoand.w
            32'b01000??_?????_?????_010_?????_0101111, // amoor.w
            32'b1??00??_?????_?????_010_?????_0101111: begin // amomin.w to amomaxu.w
                return 1'b1;
            end

            32'b?????0?_?????_?????_???_?????_100??11, // fmadd, fmsub, fnmsub, fnmadd
            32'b0000?0?_?????_?????_???_?????_1010011, // fadd, fsub
            32'b000100?_?????_?????_???_?????_1010011, // fmul
            32'b000110?_?????_?????_???_?????_1010011, // fdiv
            32'b010110?_00000_?????_???_?????_1010011, // fsqrt
            32'b0100000_00001_?????_???_?????_1010011, // fcvt.s.d
            32'b0100001_00000_?????_???_?????_1010011, // fcvt.d.s
            32'b110?00?_0000?_?????_???_?????_1010011: begin // fcvt.w, fcvt.wu, and back
                return rounding_ok;
            end

            32'b001000?_?????_?????_00?_?????_1010011, // fsgnj, fsgnjn
            32'b001000?_?????_?????_010_?????_1010011, // fsgnjx
            32'b001010?_?????_?????_00?_?????_1010011, // fmin, fmax
            32'b101000?_?????_?????_00?_?????_1010011, // fle, flt
            32'b101000?_?????_?????_010_?????_1010011, // feq
            32'b111000?_00000_?????_001_?????_1010011, // fclass
            32'b1110000_00000_?????_000_?????_1010011, // fmv.x.w
            32'b1111000_00000_?????_000_?????_1010011: begin // fmv.w.x
                return 1'b1;
            end

            32'b0000000_00000_00000_000_00000_1110011, // ecall
            32'b0000000_00001_00000_000_00000_1110011, // ebreak
            32'b0011000_00010_00000_000_00000_1110011, // mret
            32'b0001000_00101_00000_000_00000_1110011, // wfi
            32'b???????_?????_?????_?01_?????_1110011, // csrrw, csrrwi
            32'b???????_?????_?????_?1?_?????_1110011: begin // csrrs, csrrc, csrrsi, csrrci
                return 1'b1;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    task automatic check_legality(input logic [31:0] encoding);
        bit legal;
        instruction = encoding;
        #1;
        legal = is_legal(encoding);
        legal_count += 32'(legal);
        assert (stops === !legal && (legal || uop.system_op === SYS_ILLEGAL))
            else begin
                $fatal(1, "%h: stops %b, system operation %s, expected legal %b", encoding, stops,
                    uop.system_op.name(), legal);
            end
    endtask

    // All values of funct7, rs2, funct3 and the opcode, with zero and with random rs1 and rd.
    task automatic check_all_encodings();
        fetch_fault = 1'b0;
        for (int opcode = 0; opcode < 128; opcode++) begin
            for (int fields = 0; fields < 32768; fields++) begin
                check_legality({fields[14:3], 5'd0, fields[2:0], 5'd0, opcode[6:0]});
                if (opcode[1:0] == 2'b11) begin
                    check_legality({fields[14:3], 5'($urandom), fields[2:0], 5'($urandom), opcode[6:0]});
                end
            end
        end
        assert (legal_count > 100000)
            else begin
                $fatal(1, "only %0d legal instructions", legal_count);
            end
    endtask

    task automatic check_fetch_fault();
        repeat (1000) begin
            instruction = $urandom_range(1) != 0 ? $urandom : 32'h00c58533; // add a0, a1, a2
            fetch_fault = 1'b1;
            #1;
            check_bit("stops", stops, 1'b1);
            check_system(SYS_FETCH_FAULT);
        end
    endtask

    initial begin
        check_integer();
        check_bit_manipulation();
        check_multiplication_and_division();
        check_control_transfer();
        check_memory_access();
        check_floating_point();
        check_system_instructions();
        check_illegal_encodings();
        check_all_encodings();
        check_fetch_fault();
        $display("PASS: decoder_tb");
        $finish;
    end
endmodule
