`timescale 1ns/1ps
`include "tandem_pkg.vh"

// Decoder behind tandem_predecoder: the slow operation that each condition
// selects and their priority; the fields of memory, transfer, multiply and
// floating-point instructions; and that no operation for slow_unit carries a
// flag that would also start it in the pipeline. tandem_alu_tb covers ALU control.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_decoder_tb.sv
module tandem_decoder_tb;
    import tandem_pkg::*;

    logic [31:0] instruction;
    predecoded_t predecoded;
    logic fault = 1'b0;
    logic predicted = 1'b0;
    logic interrupt = 1'b0;
    logic fp_off = 1'b0;
    logic [2:0] frm = 3'd2;
    fetched_t fetched;
    uop_t uop;
    int checked = 0;
    localparam cpc_t PC = 17'h10100;
    tandem_predecoder predecoder (.instruction(instruction), .address(PC), .predecoded(predecoded));
    always_comb begin
        fetched = '0;
        fetched.instruction = instruction;
        fetched.predecoded = predecoded;
        fetched.pc = PC;
        fetched.fault = fault;
        fetched.predicted = predicted;
        fetched.btb_hit = predicted;
    end
    tandem_decoder DUT (.fetched(fetched), .interrupt(interrupt), .fp_off(fp_off), .frm(frm), .uop(uop));

    task automatic expect_slow(input logic [31:0] word, input slow_t code);
        instruction = word;
        #1;
        if (uop.slow !== code) begin
            $fatal(1, "%h selects %s, expected %s", word, uop.slow.name(), code.name());
        end
        if (code != SLOW_NONE && (!uop.lane0 || uop.lane1 || uop.load || uop.store || uop.branch || uop.jump || uop.fp ||
            uop.fp_misc || uop.fp_div || uop.mul || uop.div || uop.count || uop.imm !== word)) begin
            $fatal(1, "%h for slow_unit also starts in the pipeline", word);
        end
        checked++;
    endtask

    task automatic present(input logic [31:0] word);
        instruction = word;
        #1;
    endtask

    task automatic require(input logic condition, input string what);
        if (!condition) begin
            $fatal(1, "%h: %s", instruction, what);
        end
        checked++;
    endtask

    initial begin
        expect_slow(32'h00000013, SLOW_NONE);
        expect_slow(32'h00000000, SLOW_ILLEGAL);
        expect_slow(32'h00000073, SLOW_ECALL);
        expect_slow(32'h00100073, SLOW_EBREAK);
        expect_slow(32'h30200073, SLOW_MRET);
        expect_slow(32'h10500073, SLOW_WFI);
        expect_slow(32'h30001073, SLOW_CSR);
        expect_slow(32'h0330000f, SLOW_FENCE);
        expect_slow(32'h0110000f, SLOW_NONE);  // fence w,w: stores leave in order
        expect_slow(32'h0000100f, SLOW_FENCE_I);
        expect_slow(32'h0000202f, SLOW_ATOMIC);
        expect_slow(32'h0020006f, SLOW_FAR_BRANCH);  // jal +2
        expect_slow(32'h00000163, SLOW_FAR_BRANCH);  // beq +2
        expect_slow(32'h00002163, SLOW_ILLEGAL);     // no such condition
        expect_slow(32'h02007053, SLOW_NONE);        // fadd.d, dynamic rounding
        frm = 3'd5;
        expect_slow(32'h02007053, SLOW_ILLEGAL);
        expect_slow(32'h02000053, SLOW_NONE);        // static rounding
        expect_slow(32'h20002053, SLOW_NONE);        // fsgnjx.s does not round
        frm = 3'd2;
        fp_off = 1'b1;
        expect_slow(32'h02007053, SLOW_ILLEGAL);
        expect_slow(32'h00002007, SLOW_ILLEGAL);     // flw
        expect_slow(32'h00002027, SLOW_ILLEGAL);     // fsw
        expect_slow(32'h02007043, SLOW_ILLEGAL);     // fmadd.d
        expect_slow(32'h00002003, SLOW_NONE);        // lw
        fp_off = 1'b0;
        predicted = 1'b1;
        expect_slow(32'h00000013, SLOW_REPLAY);
        expect_slow(32'h02000033, SLOW_REPLAY);
        expect_slow(32'h00000463, SLOW_NONE);
        expect_slow(32'h0080006f, SLOW_NONE);
        fault = 1'b1;
        expect_slow(32'h02000033, SLOW_FETCH_FAULT);
        interrupt = 1'b1;
        expect_slow(32'h02004033, SLOW_INTERRUPT);   // div
        expect_slow(32'h1a007053, SLOW_INTERRUPT);   // fdiv.d
        fault = 1'b0;
        predicted = 1'b0;
        interrupt = 1'b0;

        present(32'hfea48ea3); // sb x10, -3(x9)
        require(uop.store && uop.lane0 && uop.size == 2'd0 && uop.imm == -32'd3, "sb fields");
        require(uop.rs1 == 6'd9 && uop.rs2 == 6'd10 && uop.late2 && !uop.late1 && !uop.write, "sb operands");
        present(32'h0104b607); // fld f12, 16(x9)
        require(uop.load && uop.size == 2'd3 && uop.imm == 32'd16 && uop.rd == 6'd44 && uop.write, "fld fields");
        present(32'hfea48ee3); // beq x9, x10, -4
        require(uop.branch && uop.lane1 && uop.target == PC - 1'b1 && uop.kind == KIND_BRANCH, "beq fields");
        present(32'h010000ef); // jal x1, 16
        require(uop.jump && !uop.jalr && uop.kind == KIND_CALL && uop.target == PC + 17'd4, "call fields");
        require(uop.imm == 32'h80000404 && uop.alu_result && uop.write, "link value");
        present(32'h00008067); // ret
        require(uop.jump && uop.jalr && uop.kind == KIND_RETURN && !uop.write && uop.use1, "return fields");
        present(32'h00001617); // auipc x12, 1
        require(uop.imm == 32'h80001400 && uop.b_imm && !uop.use1, "auipc value");
        present(32'h02a4b633); // mulhu x12, x9, x10
        require(uop.mul && uop.mul_op == 2'd3 && uop.lane1 && !uop.late1 && !uop.late2, "mulhu fields");
        present(32'h5aa4f643); // fmadd.d f12, f9, f10, f11
        require(uop.fp && !uop.fp_misc && uop.fpc.op == FP_MADD && uop.fpc.rounding == 3'd2, "fmadd.d fields");
        require(uop.rs1 == 6'd41 && uop.rs2 == 6'd42 && uop.rs3 == 6'd43 && uop.use3, "fmadd.d operands");
        present(32'h0aa4f653); // fsub.d f12, f9, f10
        require(uop.fpc.op == FP_SUB && uop.rs3 == 6'd42 && uop.use3 && !uop.use2, "fsub.d operands");
        present(32'hc2049053); // fcvt.w.d x0, f9
        require(uop.fp_misc && uop.fpc.op == FP_CVT_IF && !uop.write && uop.rs1 == 6'd41, "fcvt.w.d to x0");
        $display("PASS tandem_decoder_tb: %0d checks", checked);
        $finish;
    end
endmodule
