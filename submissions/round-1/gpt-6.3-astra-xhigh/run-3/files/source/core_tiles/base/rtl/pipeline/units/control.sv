`ifndef CONTROL
`define CONTROL

`include "trap_causes_pkg.vh"
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "control_if.vh"

// Combinational RV32 instruction decode through control_if.vh. Unsupported
// encodings raise a decode exception and clear controls, as do CSR
// instructions naming an address outside csr_implemented or writing a
// read-only CSR. M_EXTENSION enables multiply and divide together;
// A_EXTENSION enables LR.W, SC.W and the word AMOs.
// E_EXTENSION rejects upper integer operands while preserving immediate fields.
module control #(
    parameter bit M_EXTENSION = core_uarch_pkg::M_EXTENSION
) (
    control_if.c cif
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;
    import datapath_packets_pkg::*;

    if (M_EXTENSION != core_uarch_pkg::M_EXTENSION) begin : inconsistent_uarch
        $error("Decode parameters are derived from core_uarch_pkg; edit that package instead");
    end

    // OP and OP-IMM share the rotate-right and single-bit function fields.
    // Unary operations fix all twelve upper bits, including the rs2 field.
    bitop_t bit_op;
    always_comb begin : decode_bit_operations
        logic reg_op;
        logic imm_op;
        logic [9:0] function_code;
        logic [14:0] unary_code;
        reg_op = cif.instruction.r.opcode == RTYPE;
        imm_op = cif.instruction.r.opcode == ITYPE;
        function_code = {cif.instruction.r.funct7, cif.instruction.r.funct3};
        unary_code = {cif.instruction.i.imm, cif.instruction.i.funct3};

        bit_op = '0;
        if (ZBA_EXTENSION && reg_op) begin
            bit_op[BM_SH1ADD] = function_code == {7'h10, 3'h2};
            bit_op[BM_SH2ADD] = function_code == {7'h10, 3'h4};
            bit_op[BM_SH3ADD] = function_code == {7'h10, 3'h6};
        end

        if (ZBB_EXTENSION && reg_op) begin
            bit_op[BM_XNOR] = function_code == {7'h20, 3'h4};
            bit_op[BM_ORN] = function_code == {7'h20, 3'h6};
            bit_op[BM_ANDN] = function_code == {7'h20, 3'h7};
            bit_op[BM_MIN] = function_code == {7'h05, 3'h4};
            bit_op[BM_MINU] = function_code == {7'h05, 3'h5};
            bit_op[BM_MAX] = function_code == {7'h05, 3'h6};
            bit_op[BM_MAXU] = function_code == {7'h05, 3'h7};
            bit_op[BM_ROL] = function_code == {7'h30, 3'h1};
            bit_op[BM_ZEXTH] = unary_code == {12'h080, 3'h4};
        end
        if (ZBB_EXTENSION && imm_op) begin
            bit_op[BM_CLZ] = unary_code == {12'h600, 3'h1};
            bit_op[BM_CTZ] = unary_code == {12'h601, 3'h1};
            bit_op[BM_CPOP] = unary_code == {12'h602, 3'h1};
            bit_op[BM_SEXTB] = unary_code == {12'h604, 3'h1};
            bit_op[BM_SEXTH] = unary_code == {12'h605, 3'h1};
            bit_op[BM_ORCB] = unary_code == {12'h287, 3'h5};
            bit_op[BM_REV8] = unary_code == {12'h698, 3'h5};
        end
        if (ZBB_EXTENSION && (reg_op || imm_op)) begin
            bit_op[BM_ROR] = function_code == {7'h30, 3'h5};
        end

        if (ZBS_EXTENSION && (reg_op || imm_op)) begin
            bit_op[BM_BCLR] = function_code == {7'h24, 3'h1};
            bit_op[BM_BEXT] = function_code == {7'h24, 3'h5};
            bit_op[BM_BINV] = function_code == {7'h34, 3'h1};
            bit_op[BM_BSET] = function_code == {7'h14, 3'h1};
        end

        if (ZICOND_EXTENSION && reg_op) begin
            bit_op[BM_CZERO_EQZ] = function_code == {7'h07, 3'h5};
            bit_op[BM_CZERO_NEZ] = function_code == {7'h07, 3'h7};
        end
    end

    logic illegal_instruction; // Each recognized encoding explicitly clears the default fault.
    always_comb begin
        // Zero is the disabled value of every control, including fields added
        // to decode_control_t later.
        cif.control = '0;
        illegal_instruction = 1'b1;
        cif.exception_valid = 1'b0;
        cif.exception_cause = '0;
        cif.exception_mtval = '0;
        cif.control.alu.register_a = 1'b1;
        cif.control.writeback.source = R_IMMEDIATE;
        case (cif.instruction.r.opcode)
            RTYPE: begin
                cif.control.read_rs2 = 1'b1;
                cif.control.read_rs1 = 1'b1;
                cif.control.writeback.source = ALU_OUT;
                cif.control.writeback.write = 1'b1;
                case (cif.instruction.r.funct3)
                    SLL: begin
                        cif.control.alu.op = ALU_SLL;
                        illegal_instruction = cif.instruction.r.funct7 != 7'h00;
                    end

                    SRL_SRA: begin
                        cif.control.alu.op = (cif.instruction.r.funct7 == SRA) ? ALU_SRA : ALU_SRL;
                        illegal_instruction = !(cif.instruction.r.funct7 inside {7'h00, 7'h20});
                    end

                    ADD_SUB: begin
                        cif.control.alu.op = (cif.instruction.r.funct7 == ADD) ? ALU_ADD : ALU_SUB;
                        illegal_instruction = !(cif.instruction.r.funct7 inside {7'h00, 7'h20});
                    end

                    AND: begin
                        cif.control.alu.op = ALU_AND;
                        illegal_instruction = cif.instruction.r.funct7 != 7'h00;
                    end

                    OR: begin
                        cif.control.alu.op = ALU_OR;
                        illegal_instruction = cif.instruction.r.funct7 != 7'h00;
                    end

                    XOR: begin
                        cif.control.alu.op = ALU_XOR;
                        illegal_instruction = cif.instruction.r.funct7 != 7'h00;
                    end

                    SLT: begin
                        cif.control.alu.op = ALU_SLT;
                        illegal_instruction = cif.instruction.r.funct7 != 7'h00;
                    end

                    SLTU: begin
                        cif.control.alu.op = ALU_SLTU;
                        illegal_instruction = cif.instruction.r.funct7 != 7'h00;
                    end

                    default: begin
                        ;
                    end
                endcase

                // M-extension funct3[2] selects divide versus multiply;
                // M_EXTENSION enables the full group.
                if (cif.instruction.r.funct7 == MULDIV) begin
                    if (cif.instruction.r.funct3[2]) begin
                        cif.control.divide = divop_t'(cif.instruction.r.funct3[1:0]);
                        cif.control.writeback.source = DIV_OUT;
                        illegal_instruction = !M_EXTENSION;
                    end
                    else begin
                        cif.control.multiply = mulop_t'(cif.instruction.r.funct3[1:0]);
                        cif.control.writeback.source = MUL_OUT;
                        illegal_instruction = !M_EXTENSION;
                    end
                end
            end

            ITYPE: begin
                cif.control.read_rs1 = 1'b1;
                cif.control.alu.immediate_b = 1'b1;
                cif.control.writeback.source = ALU_OUT;
                cif.control.writeback.write = 1'b1;
                case (cif.instruction.i.funct3)
                    ADDI: begin
                        cif.control.alu.op = ALU_ADD;
                        illegal_instruction = 1'b0;
                    end

                    XORI: begin
                        cif.control.alu.op = ALU_XOR;
                        illegal_instruction = 1'b0;
                    end

                    ORI: begin
                        cif.control.alu.op = ALU_OR;
                        illegal_instruction = 1'b0;
                    end

                    ANDI: begin
                        cif.control.alu.op = ALU_AND;
                        illegal_instruction = 1'b0;
                    end

                    SLLI: begin
                        cif.control.alu.op = ALU_SLL;
                        illegal_instruction = cif.instruction.r.funct7 != 7'h00;
                    end

                    SRLI_SRAI: begin
                        cif.control.alu.op = cif.instruction.i.imm[10] ? ALU_SRA : ALU_SRL;
                        illegal_instruction = !(cif.instruction.r.funct7 inside {7'h00, 7'h20});
                    end

                    SLTI: begin
                        cif.control.alu.op = ALU_SLT;
                        illegal_instruction = 1'b0;
                    end

                    SLTIU: begin
                        cif.control.alu.op = ALU_SLTU;
                        illegal_instruction = 1'b0;
                    end

                    default: begin
                        ;
                    end
                endcase
            end

            LOAD: begin
                cif.control.memory.read = 1'b1;
                cif.control.memory.unsigned_load = cif.instruction.i.funct3 inside {LBU, LHU};
                case (cif.instruction.i.funct3)
                    LB, LBU: begin
                        cif.control.memory.size = ACCESS_BYTE;
                        illegal_instruction = 1'b0;
                    end

                    LH, LHU: begin
                        cif.control.memory.size = ACCESS_HALF;
                        illegal_instruction = 1'b0;
                    end

                    LW: begin
                        illegal_instruction = 1'b0;
                    end

                    default: begin
                        ;
                    end
                endcase
                cif.control.read_rs1 = 1'b1;
                cif.control.alu.immediate_b = 1'b1;
                cif.control.writeback.source = MEM_DATA;
                cif.control.writeback.write = 1'b1;
                cif.control.alu.op = ALU_ADD;
            end

            JALR: begin
                illegal_instruction = cif.instruction.raw[14:12] != 3'b000;
                cif.control.branch.unconditional = 1'b1;
                cif.control.is_jalr = 1'b1;
                cif.control.read_rs1 = 1'b1;
                cif.control.alu.immediate_b = 1'b1;
                cif.control.writeback.source = RETURN_ADDRESS;
                cif.control.writeback.write = 1'b1;
                cif.control.alu.op = ALU_ADD;
            end

            STYPE: begin
                case (cif.instruction.s.funct3)
                    SB: begin
                        cif.control.memory.size = ACCESS_BYTE;
                        illegal_instruction = 1'b0;
                    end

                    SH: begin
                        cif.control.memory.size = ACCESS_HALF;
                        illegal_instruction = 1'b0;
                    end

                    SW: begin
                        illegal_instruction = 1'b0;
                    end

                    default: begin
                        ;
                    end
                endcase
                cif.control.read_rs2 = 1'b1;
                cif.control.read_rs1 = 1'b1;
                cif.control.alu.immediate_b = 1'b1;
                cif.control.memory.write = 1'b1;
                cif.control.writeback.source = ALU_OUT;
                cif.control.alu.op = ALU_ADD;
            end

            BTYPE: begin
                case (cif.instruction.b.funct3)
                    BEQ, BNE: begin
                        cif.control.branch.kind = CMP_EQ;
                        illegal_instruction = 1'b0;
                    end

                    BLT, BGE: begin
                        cif.control.branch.kind = CMP_SLT;
                        illegal_instruction = 1'b0;
                    end

                    BLTU, BGEU: begin
                        cif.control.branch.kind = CMP_ULT;
                        illegal_instruction = 1'b0;
                    end

                    // funct3 010 and 011 are reserved and keep the default
                    // illegal flag.
                    default: begin
                        ;
                    end
                endcase
                cif.control.branch.invert = cif.control.branch.kind != CMP_NONE &&
                    cif.instruction.b.funct3[0];
                cif.control.read_rs2 = 1'b1;
                cif.control.read_rs1 = 1'b1;
                cif.control.alu.immediate_b = 1'b1;
                cif.control.writeback.source = ALU_OUT;
                cif.control.alu.register_a = 1'b0;
                cif.control.alu.op = ALU_ADD;
            end

            JAL: begin
                illegal_instruction = 1'b0;
                cif.control.branch.unconditional = 1'b1;
                cif.control.alu.immediate_b = 1'b1;
                cif.control.writeback.source = RETURN_ADDRESS;
                cif.control.writeback.write = 1'b1;
                cif.control.alu.register_a = 1'b0;
                cif.control.alu.op = ALU_ADD;
            end

            LUI: begin
                illegal_instruction = 1'b0;
                cif.control.alu.immediate_b = 1'bx;
                cif.control.writeback.source = R_IMMEDIATE;
                cif.control.writeback.write = 1'b1;
                cif.control.alu.register_a = 1'bx;
                cif.control.alu.op = aluop_t'(4'bx);
            end

            AUIPC: begin
                illegal_instruction = 1'b0;
                cif.control.alu.immediate_b = 1'b1;
                cif.control.writeback.source = ALU_OUT;
                cif.control.writeback.write = 1'b1;
                cif.control.alu.register_a = 1'b0;
                cif.control.alu.op = ALU_ADD;
            end

            // CSR source field is either a GPR index or zimm. CSRRW with rd=x0
            // suppresses the read; CSRRS/CSRRC with a zero source suppress writes.
            // EX computes the replacement from forwarded old CSR data.
            SYSTEM: begin
                cif.control.writeback.source = CSR;
                case (cif.instruction.system.funct3)
                    CSRRW, CSRRWI: begin
                        illegal_instruction = 1'b0;
                        cif.control.csr.read = |cif.instruction.system.rd;
                        cif.control.writeback.write = |cif.instruction.system.rd;
                        cif.control.csr.write = 1'b1;
                        cif.control.csr.immediate = (cif.instruction.system.funct3 == CSRRWI);
                        cif.control.read_rs1 = !cif.control.csr.immediate;
                        cif.control.csr.op = CSR_WRITE;
                    end

                    CSRRS, CSRRSI: begin
                        illegal_instruction = 1'b0;
                        cif.control.csr.read = 1'b1;
                        cif.control.writeback.write = |cif.instruction.system.rd;
                        cif.control.csr.write = |cif.instruction.system.rs1;
                        cif.control.csr.immediate = (cif.instruction.system.funct3 == CSRRSI);
                        cif.control.read_rs1 = !cif.control.csr.immediate;
                        cif.control.csr.op = CSR_SET;
                    end

                    CSRRC, CSRRCI: begin
                        illegal_instruction = 1'b0;
                        cif.control.csr.read = 1'b1;
                        cif.control.writeback.write = |cif.instruction.system.rd;
                        cif.control.csr.write = |cif.instruction.system.rs1;
                        cif.control.csr.immediate = (cif.instruction.system.funct3 == CSRRCI);
                        cif.control.read_rs1 = !cif.control.csr.immediate;
                        cif.control.csr.op = CSR_CLEAR;
                    end

                    PRIV: begin
                        case (cif.instruction.raw)
                            // ecall, from machine mode
                            32'h00000073: begin
                                illegal_instruction = 1'b0;
                                cif.exception_valid = 1'b1;
                                cif.exception_cause = trap_causes_pkg::ENVIRONMENT_CALL[7:0];
                                cif.exception_mtval = 32'b0;
                            end

                            // ebreak
                            32'h00100073: begin
                                illegal_instruction = 1'b0;
                                cif.exception_valid = 1'b1;
                                cif.exception_cause = trap_causes_pkg::BREAKPOINT[7:0];
                                cif.exception_mtval = 32'b0;
                            end

                            // mret; the datapath completes it from EX.
                            32'h30200073: begin
                                illegal_instruction = 1'b0;
                                cif.control.mret = 1'b1;
                            end

                            // wfi; the datapath lets older work finish and
                            // sleeps until an enabled interrupt is pending.
                            32'h10500073: begin
                                illegal_instruction = 1'b0;
                                cif.control.wfi = 1'b1;
                            end

                            default: begin
                                ;
                            end
                        endcase
                    end

                    default: begin
                        ;
                    end
                endcase

                // CSR legality: the address must exist, and only a read may
                // name a read-only address (bits [11:10] = 2'b11).
                if (cif.instruction.system.funct3 != PRIV &&
                    (!csr_implemented(cif.instruction.system.csr) ||
                    (cif.control.csr.write && cif.instruction.system.csr[11:10] == 2'b11))) begin
                    illegal_instruction = 1'b1;
                end
            end

            // Word atomics (funct3 010). The address is rs1: imm_gen gives
            // this opcode a zero immediate. aq/rl get no decode. An AMO or SC
            // raises the D-cache line lock, which a cache grants only with its
            // store queue empty, so it runs after every older store reaches
            // its line and before any younger access (datapath.sv). LR is an
            // ordinary read: it can complete while older stores to other
            // lines still wait in a store queue.
            AMO: begin
                if (A_EXTENSION && cif.instruction.raw[14:12] == 3'b010) begin
                    illegal_instruction = 1'b0;
                    cif.control.read_rs1 = 1'b1;
                    cif.control.alu.immediate_b = 1'b1;
                    cif.control.alu.op = ALU_ADD;
                    cif.control.memory.atomic = 1'b1;
                    cif.control.writeback.source = MEM_DATA;
                    cif.control.writeback.write = 1'b1;
                    // funct5 is instruction bits 31:27; bits 26:25 are aq/rl.
                    case (cif.instruction.raw[31:27])
                        // LR.W; its rs2 field must be zero.
                        5'h02: begin
                            cif.control.memory.read = 1'b1;
                            illegal_instruction = cif.instruction.raw[24:20] != 5'b0;
                        end

                        // SC.W writes rs2; rd receives 0 on success, 1 on failure.
                        5'h03: begin
                            cif.control.read_rs2 = 1'b1;
                            cif.control.memory.write = 1'b1;
                        end

                        default: begin
                            cif.control.read_rs2 = 1'b1;
                            cif.control.memory.read = 1'b1;
                            cif.control.memory.write = 1'b1;
                            case (cif.instruction.raw[31:27])
                                5'h01: begin
                                    cif.control.memory.amo = AMO_SWAP;
                                end

                                5'h00: begin
                                    cif.control.memory.amo = AMO_ADD;
                                end

                                5'h04: begin
                                    cif.control.memory.amo = AMO_XOR;
                                end

                                5'h0c: begin
                                    cif.control.memory.amo = AMO_AND;
                                end

                                5'h08: begin
                                    cif.control.memory.amo = AMO_OR;
                                end

                                5'h10: begin
                                    cif.control.memory.amo = AMO_MIN;
                                end

                                5'h14: begin
                                    cif.control.memory.amo = AMO_MAX;
                                end

                                5'h18: begin
                                    cif.control.memory.amo = AMO_MINU;
                                end

                                5'h1c: begin
                                    cif.control.memory.amo = AMO_MAXU;
                                end

                                // Reserved funct5 values keep the illegal flag.
                                default: begin
                                    illegal_instruction = 1'b1;
                                end
                            endcase
                        end
                    endcase
                end
            end

            // FENCE (funct3 000) issues a background clean. FENCE.I (001)
            // also invalidates the I-cache before refetch. Neither encoding
            // consumes rs1 or writes rd.
            7'b0001111: begin
                if (cif.instruction.i.funct3 inside {3'b000, 3'b001}) begin
                    illegal_instruction = 1'b0;
                    cif.control.fence = 1'b1;
                    cif.control.fence_i = cif.instruction.i.funct3 == 3'b001;
                end
            end

            // Unrecognized opcodes keep the default illegal flag.
            default: begin
                ;
            end
        endcase

        // These encodings inherit the integer opcode's operand and write
        // controls. ZEXT.H uses the OP encoding with rs2 fixed to x0.
        if (|bit_op) begin
            illegal_instruction = 1'b0;
            cif.control.bit_op = bit_op;
            cif.control.read_rs2 = cif.instruction.r.opcode == RTYPE && !bit_op[BM_ZEXTH];
            cif.control.writeback.source = bit_op[BM_CLZ] || bit_op[BM_CTZ] || bit_op[BM_CPOP]
                ? COUNT_OUT : BIT_OUT;
        end

        if (E_EXTENSION &&
            ((cif.control.read_rs1 && cif.instruction.r.rs1[4]) ||
            (cif.control.read_rs2 && cif.instruction.r.rs2[4]) ||
            (cif.control.writeback.write && cif.instruction.r.rd[4]))) begin
            illegal_instruction = 1'b1;
        end

        if (illegal_instruction) begin
            cif.exception_valid = 1'b1;
            cif.exception_cause = trap_causes_pkg::ILLEGAL_INSTRUCTION[7:0];
            cif.exception_mtval = cif.instruction.raw;
        end

        // A faulting instruction must not retain ordinary architectural effects.
        if (cif.exception_valid) begin
            cif.control = '0;
        end
        // Only EX results for nonzero destinations can bypass from MEM.
        cif.control.writeback.mem_forwardable = cif.control.writeback.write &&
            !completes_in_mem(cif.control.writeback.source) && cif.instruction.r.rd != '0;
    end
endmodule
`endif
