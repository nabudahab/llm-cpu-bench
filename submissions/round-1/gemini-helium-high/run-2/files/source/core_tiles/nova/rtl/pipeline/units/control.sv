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
                else if (cif.instruction.r.funct7 == 7'b0010000 && B_EXTENSION) begin
                    case (cif.instruction.r.funct3)
                        3'b010: begin cif.control.bm_op = BM_SH1ADD; illegal_instruction = 1'b0; end
                        3'b100: begin cif.control.bm_op = BM_SH2ADD; illegal_instruction = 1'b0; end
                        3'b110: begin cif.control.bm_op = BM_SH3ADD; illegal_instruction = 1'b0; end
                        default: ;
                    endcase
                end
                else if (cif.instruction.r.funct7 == 7'b0100000 && B_EXTENSION) begin
                    case (cif.instruction.r.funct3)
                        3'b111: begin cif.control.bm_op = BM_ANDN; illegal_instruction = 1'b0; end
                        3'b110: begin cif.control.bm_op = BM_ORN;  illegal_instruction = 1'b0; end
                        3'b100: begin cif.control.bm_op = BM_XNOR; illegal_instruction = 1'b0; end
                        default: ;
                    endcase
                end
                else if (cif.instruction.r.funct7 == 7'b0000101) begin
                    case (cif.instruction.r.funct3)
                        3'b100: if (B_EXTENSION) begin cif.control.bm_op = BM_MIN;    illegal_instruction = 1'b0; end
                        3'b101: if (B_EXTENSION) begin cif.control.bm_op = BM_MINU;   illegal_instruction = 1'b0; end
                        3'b110: if (B_EXTENSION) begin cif.control.bm_op = BM_MAX;    illegal_instruction = 1'b0; end
                        3'b111: if (B_EXTENSION) begin cif.control.bm_op = BM_MAXU;   illegal_instruction = 1'b0; end
                        3'b001: if (ZBC_EXTENSION) begin cif.control.bm_op = BM_CLMUL;  illegal_instruction = 1'b0; end
                        3'b010: if (ZBC_EXTENSION) begin cif.control.bm_op = BM_CLMULR; illegal_instruction = 1'b0; end
                        3'b011: if (ZBC_EXTENSION) begin cif.control.bm_op = BM_CLMULH; illegal_instruction = 1'b0; end
                        default: ;
                    endcase
                end
                else if (cif.instruction.r.funct7 == 7'b0000100 && cif.instruction.r.funct3 == 3'b100 &&
                    cif.instruction.r.rs2 == 5'd0 && B_EXTENSION) begin
                    cif.control.bm_op = BM_ZEXTH;
                    illegal_instruction = 1'b0;
                end
                else if (cif.instruction.r.funct7 == 7'b0110000 && B_EXTENSION) begin
                    case (cif.instruction.r.funct3)
                        3'b001: begin cif.control.bm_op = BM_ROL; illegal_instruction = 1'b0; end
                        3'b101: begin cif.control.bm_op = BM_ROR; illegal_instruction = 1'b0; end
                        default: ;
                    endcase
                end
                else if (cif.instruction.r.funct7 == 7'b0100100 && B_EXTENSION) begin
                    case (cif.instruction.r.funct3)
                        3'b001: begin cif.control.bm_op = BM_BCLR; illegal_instruction = 1'b0; end
                        3'b101: begin cif.control.bm_op = BM_BEXT; illegal_instruction = 1'b0; end
                        default: ;
                    endcase
                end
                else if (cif.instruction.r.funct7 == 7'b0110100 && cif.instruction.r.funct3 == 3'b001 && B_EXTENSION) begin
                    cif.control.bm_op = BM_BINV;
                    illegal_instruction = 1'b0;
                end
                else if (cif.instruction.r.funct7 == 7'b0010100 && cif.instruction.r.funct3 == 3'b001 && B_EXTENSION) begin
                    cif.control.bm_op = BM_BSET;
                    illegal_instruction = 1'b0;
                end
                else if (cif.instruction.r.funct7 == 7'b0000111 && ZICOND_EXTENSION) begin
                    case (cif.instruction.r.funct3)
                        3'b101: begin cif.control.bm_op = BM_CZERO_EQZ; illegal_instruction = 1'b0; end
                        3'b111: begin cif.control.bm_op = BM_CZERO_NEZ; illegal_instruction = 1'b0; end
                        default: ;
                    endcase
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
                        if (B_EXTENSION) begin
                            case (cif.instruction.raw[31:20])
                                12'h600: begin cif.control.bm_op = BM_CLZ;   illegal_instruction = 1'b0; end
                                12'h601: begin cif.control.bm_op = BM_CTZ;   illegal_instruction = 1'b0; end
                                12'h602: begin cif.control.bm_op = BM_CPOP;  illegal_instruction = 1'b0; end
                                12'h604: begin cif.control.bm_op = BM_SEXTB; illegal_instruction = 1'b0; end
                                12'h605: begin cif.control.bm_op = BM_SEXTH; illegal_instruction = 1'b0; end
                                default: begin
                                    if (cif.instruction.r.funct7 == 7'b0100100) begin
                                        cif.control.bm_op = BM_BCLR; illegal_instruction = 1'b0;
                                    end
                                    else if (cif.instruction.r.funct7 == 7'b0110100) begin
                                        cif.control.bm_op = BM_BINV; illegal_instruction = 1'b0;
                                    end
                                    else if (cif.instruction.r.funct7 == 7'b0010100) begin
                                        cif.control.bm_op = BM_BSET; illegal_instruction = 1'b0;
                                    end
                                end
                            endcase
                        end
                    end

                    SRLI_SRAI: begin
                        cif.control.alu.op = cif.instruction.i.imm[10] ? ALU_SRA : ALU_SRL;
                        illegal_instruction = !(cif.instruction.r.funct7 inside {7'h00, 7'h20});
                        if (B_EXTENSION) begin
                            if (cif.instruction.raw[31:20] == 12'h287) begin
                                cif.control.bm_op = BM_ORCB; illegal_instruction = 1'b0;
                            end
                            else if (cif.instruction.raw[31:20] == 12'h698) begin
                                cif.control.bm_op = BM_REV8; illegal_instruction = 1'b0;
                            end
                            else if (cif.instruction.r.funct7 == 7'b0110000) begin
                                cif.control.bm_op = BM_ROR;  illegal_instruction = 1'b0;
                            end
                            else if (cif.instruction.r.funct7 == 7'b0100100) begin
                                cif.control.bm_op = BM_BEXT; illegal_instruction = 1'b0;
                            end
                        end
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

            // LOAD_FP: FLW (funct3=010), FLD (funct3=011)
            7'b0000111: begin
                if ((F_EXTENSION && cif.instruction.i.funct3 == 3'b010) ||
                    (D_EXTENSION && cif.instruction.i.funct3 == 3'b011)) begin
                    illegal_instruction = 1'b0;
                    cif.control.read_rs1 = 1'b1;
                    cif.control.alu.immediate_b = 1'b1;
                    cif.control.alu.op = ALU_ADD;
                    cif.control.memory.read = 1'b1;
                    cif.control.memory.size = ACCESS_WORD;
                    cif.control.fp.valid = 1'b1;
                    cif.control.fp.load_fp = 1'b1;
                    cif.control.fp.writes_fp = 1'b1;
                    cif.control.fp.is_double = (cif.instruction.i.funct3 == 3'b011);
                end
            end

            // STORE_FP: FSW (funct3=010), FSD (funct3=011)
            7'b0100111: begin
                if ((F_EXTENSION && cif.instruction.s.funct3 == 3'b010) ||
                    (D_EXTENSION && cif.instruction.s.funct3 == 3'b011)) begin
                    illegal_instruction = 1'b0;
                    cif.control.read_rs1 = 1'b1;
                    cif.control.alu.immediate_b = 1'b1;
                    cif.control.alu.op = ALU_ADD;
                    cif.control.memory.write = 1'b1;
                    cif.control.memory.size = ACCESS_WORD;
                    cif.control.fp.valid = 1'b1;
                    cif.control.fp.store_fp = 1'b1;
                    cif.control.fp.reads_rs2_fp = 1'b1;
                    cif.control.fp.is_double = (cif.instruction.s.funct3 == 3'b011);
                end
            end

            // FMADD/FMSUB/FNMSUB/FNMADD
            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin
                logic [1:0] fmt;
                fmt = cif.instruction.raw[26:25];
                if ((fmt == 2'b00 && F_EXTENSION) || (fmt == 2'b01 && D_EXTENSION)) begin
                    illegal_instruction = 1'b0;
                    cif.control.fp.valid = 1'b1;
                    cif.control.fp.is_double = (fmt == 2'b01);
                    cif.control.fp.writes_fp = 1'b1;
                    cif.control.fp.reads_rs1_fp = 1'b1;
                    cif.control.fp.reads_rs2_fp = 1'b1;
                    cif.control.fp.reads_rs3_fp = 1'b1;
                    cif.control.fp.has_rm = 1'b1;
                    cif.control.fp.rm = cif.instruction.raw[14:12];
                    case (cif.instruction.r.opcode)
                        7'b1000011: cif.control.fp.op = 5'd3; // FOP_FMADD
                        7'b1000111: cif.control.fp.op = 5'd4; // FOP_FMSUB
                        7'b1001011: cif.control.fp.op = 5'd5; // FOP_FNMSUB
                        default:    cif.control.fp.op = 5'd6; // FOP_FNMADD
                    endcase
                end
            end

            // OP_FP
            7'b1010011: begin
                logic [1:0] fmt;
                logic [4:0] f5;
                logic [2:0] f3;
                logic [4:0] rs2f;
                logic fmt_ok;
                fmt    = cif.instruction.raw[26:25];
                f5     = cif.instruction.raw[31:27];
                f3     = cif.instruction.raw[14:12];
                rs2f   = cif.instruction.raw[24:20];
                fmt_ok = (fmt == 2'b00 && F_EXTENSION) || (fmt == 2'b01 && D_EXTENSION);

                cif.control.fp.is_double = (fmt == 2'b01);
                cif.control.fp.rm        = f3;

                if (fmt_ok) begin
                    case (f5)
                        5'b00000: begin // FADD
                            illegal_instruction = 1'b0;
                            cif.control.fp.valid = 1'b1;
                            cif.control.fp.writes_fp = 1'b1;
                            cif.control.fp.reads_rs1_fp = 1'b1;
                            cif.control.fp.reads_rs2_fp = 1'b1;
                            cif.control.fp.has_rm = 1'b1;
                            cif.control.fp.op = 5'd0;
                        end
                        5'b00001: begin // FSUB
                            illegal_instruction = 1'b0;
                            cif.control.fp.valid = 1'b1;
                            cif.control.fp.writes_fp = 1'b1;
                            cif.control.fp.reads_rs1_fp = 1'b1;
                            cif.control.fp.reads_rs2_fp = 1'b1;
                            cif.control.fp.has_rm = 1'b1;
                            cif.control.fp.op = 5'd1;
                        end
                        5'b00010: begin // FMUL
                            illegal_instruction = 1'b0;
                            cif.control.fp.valid = 1'b1;
                            cif.control.fp.writes_fp = 1'b1;
                            cif.control.fp.reads_rs1_fp = 1'b1;
                            cif.control.fp.reads_rs2_fp = 1'b1;
                            cif.control.fp.has_rm = 1'b1;
                            cif.control.fp.op = 5'd2;
                        end
                        5'b00011: begin // FDIV
                            illegal_instruction = 1'b0;
                            cif.control.fp.valid = 1'b1;
                            cif.control.fp.writes_fp = 1'b1;
                            cif.control.fp.reads_rs1_fp = 1'b1;
                            cif.control.fp.reads_rs2_fp = 1'b1;
                            cif.control.fp.has_rm = 1'b1;
                            cif.control.fp.op = 5'd7;
                        end
                        5'b01011: begin // FSQRT
                            if (rs2f == 5'd0) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.writes_fp = 1'b1;
                                cif.control.fp.reads_rs1_fp = 1'b1;
                                cif.control.fp.has_rm = 1'b1;
                                cif.control.fp.op = 5'd8;
                            end
                        end
                        5'b00100: begin // FSGNJ/N/X
                            if (f3 inside {3'b000, 3'b001, 3'b010}) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.writes_fp = 1'b1;
                                cif.control.fp.reads_rs1_fp = 1'b1;
                                cif.control.fp.reads_rs2_fp = 1'b1;
                                cif.control.fp.op = (f3 == 3'b000) ? 5'd9 : ((f3 == 3'b001) ? 5'd10 : 5'd11);
                            end
                        end
                        5'b00101: begin // FMIN/FMAX
                            if (f3 inside {3'b000, 3'b001}) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.writes_fp = 1'b1;
                                cif.control.fp.reads_rs1_fp = 1'b1;
                                cif.control.fp.reads_rs2_fp = 1'b1;
                                cif.control.fp.op = (f3 == 3'b000) ? 5'd12 : 5'd13;
                            end
                        end
                        5'b01000: begin // FCVT.S.D / FCVT.D.S
                            if (D_EXTENSION && ((fmt == 2'b00 && rs2f == 5'd1) || (fmt == 2'b01 && rs2f == 5'd0))) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.is_cvt_sd = 1'b1;
                                cif.control.fp.writes_fp = 1'b1;
                                cif.control.fp.reads_rs1_fp = 1'b1;
                                cif.control.fp.has_rm = 1'b1;
                            end
                        end
                        5'b10100: begin // FLE/FLT/FEQ
                            if (f3 inside {3'b000, 3'b001, 3'b010}) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.writes_int = 1'b1;
                                cif.control.fp.reads_rs1_fp = 1'b1;
                                cif.control.fp.reads_rs2_fp = 1'b1;
                                cif.control.writeback.write = 1'b1;
                                cif.control.writeback.source = ALU_OUT;
                                cif.control.fp.op = (f3 == 3'b010) ? 5'd14 : ((f3 == 3'b001) ? 5'd15 : 5'd16);
                            end
                        end
                        5'b11000: begin // FCVT.W.{S,D} / FCVT.WU.{S,D}
                            if (rs2f inside {5'd0, 5'd1}) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.writes_int = 1'b1;
                                cif.control.fp.reads_rs1_fp = 1'b1;
                                cif.control.fp.has_rm = 1'b1;
                                cif.control.writeback.write = 1'b1;
                                cif.control.writeback.source = ALU_OUT;
                                cif.control.fp.op = (rs2f == 5'd0) ? 5'd18 : 5'd19;
                            end
                        end
                        5'b11010: begin // FCVT.{S,D}.W / FCVT.{S,D}.WU
                            if (rs2f inside {5'd0, 5'd1}) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.writes_fp = 1'b1;
                                cif.control.fp.has_rm = 1'b1;
                                cif.control.read_rs1 = 1'b1;
                                cif.control.fp.op = (rs2f == 5'd0) ? 5'd20 : 5'd21;
                            end
                        end
                        5'b11100: begin // FMV.X.W (fmt=0, f3=0) / FCLASS.{S,D} (f3=1)
                            if (rs2f == 5'd0 && (f3 == 3'b001 || (f3 == 3'b000 && fmt == 2'b00))) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.writes_int = 1'b1;
                                cif.control.fp.reads_rs1_fp = 1'b1;
                                cif.control.writeback.write = 1'b1;
                                cif.control.writeback.source = ALU_OUT;
                                cif.control.fp.is_mv_x_w = (f3 == 3'b000);
                                cif.control.fp.op = 5'd17; // FOP_FCLASS
                            end
                        end
                        5'b11110: begin // FMV.W.X (fmt=0, rs2=0, f3=0)
                            if (fmt == 2'b00 && rs2f == 5'd0 && f3 == 3'b000) begin
                                illegal_instruction = 1'b0;
                                cif.control.fp.valid = 1'b1;
                                cif.control.fp.writes_fp = 1'b1;
                                cif.control.fp.is_mv_w_x = 1'b1;
                                cif.control.read_rs1 = 1'b1;
                            end
                        end
                        default: ;
                    endcase
                end
            end

            // Unrecognized opcodes keep the default illegal flag.
            default: begin
                ;
            end
        endcase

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
        // Only completed EX values can bypass from MEM. Loads and divides
        // complete in MEM and wait for WB; multiplies forward from MEM when
        // MEM_MUL_FWD is enabled. x0 creates no bypass producer even when
        // decode requests writeback.
        cif.control.writeback.mem_forwardable = cif.control.writeback.write &&
            (cif.control.writeback.source != MEM_DATA) &&
            (cif.control.writeback.source != DIV_OUT) &&
            (MEM_MUL_FWD || cif.control.writeback.source != MUL_OUT) &&
            cif.instruction.r.rd != '0;
    end
endmodule
`endif
