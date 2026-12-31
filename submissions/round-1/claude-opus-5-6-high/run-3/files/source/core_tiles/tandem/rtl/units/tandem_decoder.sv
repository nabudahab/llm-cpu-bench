`include "tandem_pkg.vh"

// Combinational decoder from one fetched instruction to a uop_t. Legality and
// the fields that decide when the instruction can issue come from
// tandem_predecoder.
//
// Hold fp_off high while mstatus.FS is Off, and frm at the current dynamic
// rounding mode; both change only with a pipeline flush. interrupt replaces
// the instruction by SLOW_INTERRUPT at the same pc.
module tandem_decoder import tandem_pkg::*; (
    input fetched_t fetched,
    input logic interrupt,
    input logic fp_off,
    input logic [2:0] frm,
    output uop_t uop
);
    logic [31:0] instruction;
    predecoded_t predecoded;
    logic [6:0] opcode;
    logic [2:0] funct3;
    logic [6:0] funct7;
    logic [31:0] pc;
    logic [31:0] immediate_i;
    logic [31:0] immediate_s;
    assign instruction = fetched.instruction;
    assign predecoded = fetched.predecoded;
    assign opcode = instruction[6:0];
    assign funct3 = instruction[14:12];
    assign funct7 = instruction[31:25];
    assign pc = full_pc(fetched.pc);
    assign immediate_i = {{20{instruction[31]}}, instruction[31:20]};
    assign immediate_s = {{20{instruction[31]}}, instruction[31:25], instruction[11:7]};

    // One adder forms branch and jal targets and auipc results.
    logic [31:0] relative_offset;
    logic [31:0] relative;
    always_comb begin
        if (!opcode[2]) begin // branch
            relative_offset = {{20{instruction[31]}}, instruction[7], instruction[30:25], instruction[11:8], 1'b0};
        end
        else if (opcode[3]) begin // jal
            relative_offset = {{12{instruction[31]}}, instruction[19:12], instruction[20], instruction[30:21], 1'b0};
        end
        else begin // auipc
            relative_offset = {instruction[31:12], 12'b0};
        end
        relative = pc + relative_offset;
    end

    // Conditions that keep a legal instruction from executing.
    logic is_float;
    logic is_transfer;
    logic bad_rounding;
    logic blocked;
    slow_t blocked_code;
    assign is_float = opcode[6:5] == 2'b10 || opcode[6:2] == OP_FP_LOAD[6:2] || opcode[6:2] == OP_FP_STORE[6:2];
    assign is_transfer = opcode[6:4] == 3'b110;
    assign bad_rounding = predecoded.lane1 && predecoded.special && funct3 == 3'd7 && frm > 3'd4;
    assign blocked = interrupt || fetched.fault || (fetched.predicted && !is_transfer) || (is_float && fp_off) ||
        bad_rounding;
    always_comb begin
        if (interrupt) begin
            blocked_code = SLOW_INTERRUPT;
        end
        else if (fetched.fault) begin
            blocked_code = SLOW_FETCH_FAULT;
        end
        else if (fetched.predicted && !is_transfer) begin
            // The branch target buffer took this instruction for a transfer.
            blocked_code = SLOW_REPLAY;
        end
        else begin
            blocked_code = SLOW_ILLEGAL;
        end
    end

    logic links; // rd is a link register
    logic returns; // rs1 is a link register
    assign links = instruction[11:7] == 5'd1 || instruction[11:7] == 5'd5;
    assign returns = instruction[19:15] == 5'd1 || instruction[19:15] == 5'd5;

    always_comb begin
        uop = '0;
        uop.pc = fetched.pc;
        uop.instruction = fetched.fault ? '0 : instruction;
        uop.imm = immediate_i;
        uop.rs1 = {float_rs1(instruction), instruction[19:15]};
        uop.rs2 = {float_rs2(instruction), instruction[24:20]};
        uop.rs3 = {1'b1, instruction[31:27]};
        uop.rd = {float_rd(instruction), instruction[11:7]};
        // A blocked instruction may keep use and write: waiting for operands is
        // harmless, and slow_unit discards its result.
        uop.use1 = predecoded.use1;
        uop.use2 = predecoded.use2;
        uop.use3 = predecoded.use3;
        uop.write = predecoded.write;
        uop.late1 = predecoded.late && !predecoded.lane0;
        uop.late2 = predecoded.late;
        uop.lane0 = predecoded.lane0 || blocked;
        uop.lane1 = predecoded.lane1 && !blocked;
        uop.condition = funct3;
        uop.target = {relative[31], relative[PC_W:2]};
        uop.mul_op = funct3[1:0];
        uop.size = funct3[1:0];
        uop.load_unsigned = funct3[2];
        uop.predicted = fetched.predicted;
        uop.predicted_target = fetched.predicted_target;
        uop.btb_hit = fetched.btb_hit;
        uop.counter = fetched.counter;
        uop.history = fetched.history;
        uop.ras = fetched.ras;
        uop.fpc.double_format = instruction[25];
        uop.fpc.source_double = !instruction[25];
        uop.fpc.rounding = funct3 == 3'd7 ? frm : funct3;
        uop.fpc.is_unsigned = instruction[20];

        case (opcode)
            OP_LUI, OP_AUIPC: begin
                uop.alu_result = 1'b1;
                uop.b_imm = 1'b1;
                uop.imm = opcode[5] ? {instruction[31:12], 12'b0} : relative;
                uop.alu.sub_op = 3'd3;
                uop.alu.result = RES_LOGIC;
            end

            OP_JAL, OP_JALR: begin
                uop.alu_result = 1'b1;
                uop.b_imm = 1'b1;
                uop.imm = pc + 32'd4;
                uop.alu.sub_op = 3'd3;
                uop.alu.result = RES_LOGIC;
                uop.jump = 1'b1;
                uop.jalr = !opcode[3];
                uop.kind = links ? KIND_CALL : KIND_JUMP;
                if (!opcode[3]) begin
                    uop.target = {5'b0, instruction[31:20]};
                    if (returns && !links) begin
                        uop.kind = KIND_RETURN;
                    end
                end
            end

            OP_BRANCH: begin
                uop.branch = 1'b1;
                uop.kind = KIND_BRANCH;
            end

            OP_LOAD, OP_FP_LOAD: begin
                uop.load = 1'b1;
            end

            OP_STORE, OP_FP_STORE: begin
                uop.imm = immediate_s;
                uop.store = 1'b1;
            end

            OP_IMMEDIATE, OP_REGISTER: begin
                uop.b_imm = !opcode[5];
                uop.alu_result = 1'b1;
                case (funct3)
                    3'd0: begin // add, sub
                        uop.alu.result = RES_ADD;
                        uop.alu.subtract = opcode[5] && funct7[5];
                    end

                    3'd2, 3'd3: begin // slt, sltu
                        uop.alu.result = RES_COMPARE;
                        uop.alu.is_unsigned = funct3[0];
                    end

                    3'd4, 3'd6, 3'd7: begin // xor, or, and
                        uop.alu.result = RES_LOGIC;
                        uop.alu.sub_op = funct3 == 3'd4 ? 3'd2 : funct3 == 3'd6 ? 3'd1 : 3'd0;
                        uop.alu.invert_b = opcode[5] && funct7[5];
                    end

                    default: begin // shifts
                        uop.alu.result = RES_SHIFT;
                        uop.alu.left = !funct3[2];
                        uop.alu.arithmetic = funct7[5];
                    end
                endcase
                // Zbs shares its encodings between immediate and register forms.
                if ((funct3 == 3'd1 || funct3 == 3'd5) && funct7 == 7'h24) begin
                    if (funct3[2]) begin // bext
                        uop.alu.arithmetic = 1'b0;
                        uop.alu.single_bit = 1'b1;
                    end
                    else begin // bclr
                        uop.alu.result = RES_LOGIC;
                        uop.alu.sub_op = 3'd0;
                        uop.alu.one_hot_b = 1'b1;
                        uop.alu.invert_b = 1'b1;
                    end
                end
                if (funct3 == 3'd1 && (funct7 == 7'h34 || funct7 == 7'h14)) begin // binv, bset
                    uop.alu.result = RES_LOGIC;
                    uop.alu.sub_op = funct7[5] ? 3'd2 : 3'd1;
                    uop.alu.one_hot_b = 1'b1;
                end
                if (funct7 == 7'h30 && (funct3 == 3'd5 || (funct3 == 3'd1 && opcode[5]))) begin // rori, ror, rol
                    uop.alu.arithmetic = 1'b0;
                    uop.alu.rotate = 1'b1;
                end
                if (!opcode[5]) begin
                    if (funct3 == 3'd1 && funct7 == 7'h30) begin
                        if (instruction[22]) begin // sext.b, sext.h
                            uop.alu.result = RES_EXTEND;
                            uop.alu.sub_op = {2'b00, instruction[20]};
                        end
                        else begin // clz, ctz, cpop
                            uop.count = 1'b1;
                            uop.mul_op = instruction[21:20];
                            uop.alu_result = 1'b0;
                        end
                    end
                    if (funct3 == 3'd5 && (instruction[31:20] == 12'h698 || instruction[31:20] == 12'h287)) begin
                        uop.alu.result = RES_EXTEND;
                        uop.alu.sub_op = instruction[30] ? 3'd3 : 3'd4; // rev8, orc.b
                    end
                end
                else begin
                    if (funct7 == 7'h01) begin
                        uop.alu_result = 1'b0;
                        uop.mul = !funct3[2];
                        uop.div = funct3[2];
                    end
                    if (funct7 == 7'h10) begin // sh1add, sh2add, sh3add
                        uop.alu.result = RES_ADD;
                        uop.alu.pre_shift = funct3[2:1];
                    end
                    if (funct7 == 7'h05) begin // min, minu, max, maxu
                        uop.alu.result = RES_SELECT;
                        uop.alu.sub_op = {2'b00, funct3[1]};
                        uop.alu.is_unsigned = funct3[0];
                    end
                    if (funct7 == 7'h07) begin // czero.eqz, czero.nez
                        uop.alu.result = RES_SELECT;
                        uop.alu.sub_op = {2'b01, funct3[1]};
                    end
                    if (funct7 == 7'h04) begin // zext.h
                        uop.alu.result = RES_EXTEND;
                        uop.alu.sub_op = 3'd2;
                    end
                end
            end

            OP_FENCE: begin
                // tandem_predecoder gives lane 0 to the fences that have work.
                if (predecoded.lane0) begin
                    uop.slow = funct3[0] ? SLOW_FENCE_I : SLOW_FENCE;
                end
            end

            OP_SYSTEM: begin
                if (funct3 != 3'd0) begin
                    uop.slow = SLOW_CSR;
                end
                else if (instruction[29]) begin
                    uop.slow = SLOW_MRET;
                end
                else if (instruction[22]) begin
                    uop.slow = SLOW_WFI;
                end
                else if (instruction[20]) begin
                    uop.slow = SLOW_EBREAK;
                end
                else begin
                    uop.slow = SLOW_ECALL;
                end
            end

            OP_ATOMIC: begin
                uop.slow = SLOW_ATOMIC;
            end

            OP_MADD, OP_MSUB, OP_NMSUB, OP_NMADD: begin
                uop.fp = 1'b1;
                case (opcode[3:2])
                    2'd0: begin
                        uop.fpc.op = FP_MADD;
                    end

                    2'd1: begin
                        uop.fpc.op = FP_MSUB;
                    end

                    2'd2: begin
                        uop.fpc.op = FP_NMSUB;
                    end

                    default: begin
                        uop.fpc.op = FP_NMADD;
                    end
                endcase
            end

            OP_FP: begin
                uop.fp = 1'b1;
                case (instruction[31:27])
                    5'h00, 5'h01: begin // add, sub: a * 1 + c
                        uop.fpc.op = instruction[27] ? FP_SUB : FP_ADD;
                        uop.rs3 = {1'b1, instruction[24:20]};
                    end

                    5'h02: begin
                        uop.fpc.op = FP_MUL;
                    end

                    5'h03: begin
                        uop.fpc.op = FP_DIV;
                        uop.fp_div = 1'b1;
                    end

                    5'h0b: begin
                        uop.fpc.op = FP_SQRT;
                        uop.fp_div = 1'b1;
                    end

                    5'h04: begin
                        uop.fpc.op = funct3[1] ? FP_SGNJX : funct3[0] ? FP_SGNJN : FP_SGNJ;
                        uop.fp_misc = 1'b1;
                    end

                    5'h05: begin
                        uop.fpc.op = funct3[0] ? FP_MAX : FP_MIN;
                        uop.fp_misc = 1'b1;
                    end

                    5'h08: begin // between formats: the operand is the addend
                        uop.fpc.op = FP_CVT_FF;
                        uop.rs3 = {1'b1, instruction[19:15]};
                    end

                    5'h14: begin
                        uop.fpc.op = funct3[1] ? FP_EQ : funct3[0] ? FP_LT : FP_LE;
                        uop.fp_misc = 1'b1;
                    end

                    5'h18: begin
                        uop.fpc.op = FP_CVT_IF;
                        uop.fp_misc = 1'b1;
                    end

                    5'h1a: begin
                        uop.fpc.op = FP_CVT_FI;
                    end

                    5'h1c: begin // fmv.x.w, fclass
                        uop.fpc.op = funct3[0] ? FP_CLASS : FP_MV_XF;
                        uop.fp_misc = 1'b1;
                    end

                    default: begin // fmv.w.x
                        uop.fpc.op = FP_MV_FX;
                        uop.fp_misc = 1'b1;
                    end
                endcase
            end

            default: begin
                uop.slow = SLOW_ILLEGAL;
            end
        endcase

        if (predecoded.lane0 && predecoded.special) begin
            // funct3 of 2 or 3 names no branch; any other marked branch and
            // every marked jal has an unreachable target.
            uop.slow = opcode == OP_JAL || (opcode == OP_BRANCH && funct3[2:1] != 2'b01) ? SLOW_FAR_BRANCH : SLOW_ILLEGAL;
        end
        if (blocked) begin
            uop.slow = blocked_code;
        end
        if (uop.slow != SLOW_NONE) begin
            uop.imm = instruction;
            uop.load = 1'b0;
            uop.store = 1'b0;
            uop.branch = 1'b0;
            uop.jump = 1'b0;
            uop.fp = 1'b0;
            uop.fp_misc = 1'b0;
            uop.fp_div = 1'b0;
            uop.mul = 1'b0;
            uop.count = 1'b0;
            uop.div = 1'b0;
        end
    end
endmodule
