`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Combinational RV32IMAFDB_Zicsr_Zifencei_Zbc_Zicond instruction decoder.
// Validates every opcode, function field, rounding mode, CSR legality and
// mstatus.FS gating; unrecognized or disabled encodings set uop.illegal.
module vortex_decode (
    input  riscv_pkg::word_t          instr,
    input  logic [1:0]                mstatus_fs,
    input  logic [2:0]                frm_csr,
    output core_uarch_pkg::decoded_uop_t uop
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic [6:0] opcode;
    logic [4:0] rd;
    logic [2:0] funct3;
    logic [4:0] rs1;
    logic [4:0] rs2;
    logic [4:0] rs3;
    logic [6:0] funct7;
    logic [4:0] funct5;
    logic [1:0] fmt;
    logic [11:0] csr_addr;

    assign opcode   = instr[6:0];
    assign rd       = instr[11:7];
    assign funct3   = instr[14:12];
    assign rs1      = instr[19:15];
    assign rs2      = instr[24:20];
    assign rs3      = instr[31:27];
    assign funct7   = instr[31:25];
    assign funct5   = instr[31:27];
    assign fmt      = instr[26:25];
    assign csr_addr = instr[31:20];

    word_t imm_i;
    word_t imm_s;
    word_t imm_b;
    word_t imm_u;
    word_t imm_j;

    assign imm_i = {{20{instr[31]}}, instr[31:20]};
    assign imm_s = {{20{instr[31]}}, instr[31:25], instr[11:7]};
    assign imm_b = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0};
    assign imm_u = {instr[31:12], 12'b0};
    assign imm_j = {{11{instr[31]}}, instr[31], instr[19:12], instr[20], instr[30:21], 1'b0};

    logic fp_enabled;
    logic [2:0] eff_rm;
    logic rm_valid;

    assign fp_enabled = (mstatus_fs != 2'b00);
    assign eff_rm = (funct3 == RM_DYN) ? frm_csr : funct3;
    assign rm_valid = (funct3 <= 3'b100) || (funct3 == RM_DYN && frm_csr <= 3'b100);

    always_comb begin
        uop = '0;
        uop.fu = FU_ALU;
        uop.alu_op = ALU_ADD;
        uop.rs1 = rs1;
        uop.rs2 = rs2;
        uop.rs3 = rs3;
        uop.rd = rd;
        uop.csr_addr = csr_addr;
        uop.fp_rm = eff_rm;
        uop.illegal = 1'b1;

        case (opcode)
            LUI: begin
                uop.illegal = 1'b0;
                uop.fu = FU_ALU;
                uop.alu_op = ALU_PASS_B;
                uop.use_imm = 1'b1;
                uop.imm = imm_u;
                uop.rd_write = (rd != 5'd0);
            end

            AUIPC: begin
                uop.illegal = 1'b0;
                uop.fu = FU_ALU;
                uop.alu_op = ALU_ADD;
                uop.use_pc = 1'b1;
                uop.use_imm = 1'b1;
                uop.imm = imm_u;
                uop.rd_write = (rd != 5'd0);
            end

            JAL: begin
                uop.illegal = 1'b0;
                uop.fu = FU_BRANCH;
                uop.br_op = BR_JAL;
                uop.imm = imm_j;
                uop.rd_write = (rd != 5'd0);
            end

            JALR: begin
                if (funct3 == 3'b000) begin
                    uop.illegal = 1'b0;
                    uop.fu = FU_BRANCH;
                    uop.br_op = BR_JALR;
                    uop.rs1_used = 1'b1;
                    uop.imm = imm_i;
                    uop.rd_write = (rd != 5'd0);
                end
            end

            BTYPE: begin
                uop.fu = FU_BRANCH;
                uop.rs1_used = 1'b1;
                uop.rs2_used = 1'b1;
                uop.imm = imm_b;
                case (funct3)
                    BEQ: begin
                        uop.br_op = BR_EQ;
                        uop.illegal = 1'b0;
                    end

                    BNE: begin
                        uop.br_op = BR_NE;
                        uop.illegal = 1'b0;
                    end

                    BLT: begin
                        uop.br_op = BR_LT;
                        uop.illegal = 1'b0;
                    end

                    BGE: begin
                        uop.br_op = BR_GE;
                        uop.illegal = 1'b0;
                    end

                    BLTU: begin
                        uop.br_op = BR_LTU;
                        uop.illegal = 1'b0;
                    end

                    BGEU: begin
                        uop.br_op = BR_GEU;
                        uop.illegal = 1'b0;
                    end

                    default: begin
                    end
                endcase
            end

            LOAD: begin
                uop.fu = FU_LSU;
                uop.mem_read = 1'b1;
                uop.rs1_used = 1'b1;
                uop.imm = imm_i;
                uop.rd_write = (rd != 5'd0);
                uop.mem_unsigned = funct3[2];
                case (funct3)
                    LB, LBU: begin
                        uop.mem_size = MEM_BYTE;
                        uop.illegal = 1'b0;
                    end

                    LH, LHU: begin
                        uop.mem_size = MEM_HALF;
                        uop.illegal = 1'b0;
                    end

                    LW: begin
                        uop.mem_size = MEM_WORD;
                        uop.illegal = 1'b0;
                    end

                    default: begin
                    end
                endcase
            end

            STYPE: begin
                uop.fu = FU_LSU;
                uop.mem_write = 1'b1;
                uop.rs1_used = 1'b1;
                uop.rs2_used = 1'b1;
                uop.imm = imm_s;
                case (funct3)
                    SB: begin
                        uop.mem_size = MEM_BYTE;
                        uop.illegal = 1'b0;
                    end

                    SH: begin
                        uop.mem_size = MEM_HALF;
                        uop.illegal = 1'b0;
                    end

                    SW: begin
                        uop.mem_size = MEM_WORD;
                        uop.illegal = 1'b0;
                    end

                    default: begin
                    end
                endcase
            end

            ITYPE: begin
                uop.fu = FU_ALU;
                uop.rs1_used = 1'b1;
                uop.use_imm = 1'b1;
                uop.imm = imm_i;
                uop.rd_write = (rd != 5'd0);
                case (funct3)
                    ADDI: begin
                        uop.alu_op = ALU_ADD;
                        uop.illegal = 1'b0;
                    end

                    SLTI: begin
                        uop.alu_op = ALU_SLT;
                        uop.illegal = 1'b0;
                    end

                    SLTIU: begin
                        uop.alu_op = ALU_SLTU;
                        uop.illegal = 1'b0;
                    end

                    XORI: begin
                        uop.alu_op = ALU_XOR;
                        uop.illegal = 1'b0;
                    end

                    ORI: begin
                        uop.alu_op = ALU_OR;
                        uop.illegal = 1'b0;
                    end

                    ANDI: begin
                        uop.alu_op = ALU_AND;
                        uop.illegal = 1'b0;
                    end

                    SLLI: begin
                        case (funct7)
                            7'b0000000: begin
                                uop.alu_op = ALU_SLL;
                                uop.illegal = 1'b0;
                            end

                            7'b0010100: begin
                                uop.alu_op = ALU_BSET;
                                uop.illegal = 1'b0;
                            end

                            7'b0100100: begin
                                uop.alu_op = ALU_BCLR;
                                uop.illegal = 1'b0;
                            end

                            7'b0110100: begin
                                uop.alu_op = ALU_BINV;
                                uop.illegal = 1'b0;
                            end

                            7'b0110000: begin
                                case (rs2)
                                    5'b00000: begin
                                        uop.alu_op = ALU_CLZ;
                                        uop.illegal = 1'b0;
                                    end

                                    5'b00001: begin
                                        uop.alu_op = ALU_CTZ;
                                        uop.illegal = 1'b0;
                                    end

                                    5'b00010: begin
                                        uop.alu_op = ALU_CPOP;
                                        uop.illegal = 1'b0;
                                    end

                                    5'b00100: begin
                                        uop.alu_op = ALU_SEXT_B;
                                        uop.illegal = 1'b0;
                                    end

                                    5'b00101: begin
                                        uop.alu_op = ALU_SEXT_H;
                                        uop.illegal = 1'b0;
                                    end

                                    default: begin
                                    end
                                endcase
                            end

                            default: begin
                            end
                        endcase
                    end

                    SRLI_SRAI: begin
                        case (funct7)
                            7'b0000000: begin
                                uop.alu_op = ALU_SRL;
                                uop.illegal = 1'b0;
                            end

                            7'b0100000: begin
                                uop.alu_op = ALU_SRA;
                                uop.illegal = 1'b0;
                            end

                            7'b0110000: begin
                                uop.alu_op = ALU_ROR;
                                uop.illegal = 1'b0;
                            end

                            7'b0100100: begin
                                uop.alu_op = ALU_BEXT;
                                uop.illegal = 1'b0;
                            end

                            7'b0010100: begin
                                if (rs2 == 5'b00111) begin
                                    uop.alu_op = ALU_ORC_B;
                                    uop.illegal = 1'b0;
                                end
                            end

                            7'b0110100: begin
                                if (rs2 == 5'b11000) begin
                                    uop.alu_op = ALU_REV8;
                                    uop.illegal = 1'b0;
                                end
                            end

                            default: begin
                            end
                        endcase
                    end

                    default: begin
                    end
                endcase
            end

            RTYPE: begin
                uop.fu = FU_ALU;
                uop.rs1_used = 1'b1;
                uop.rs2_used = 1'b1;
                uop.rd_write = (rd != 5'd0);
                case (funct7)
                    7'b0000000: begin
                        uop.illegal = 1'b0;
                        case (funct3)
                            ADD_SUB: uop.alu_op = ALU_ADD;
                            SLL:     uop.alu_op = ALU_SLL;
                            SLT:     uop.alu_op = ALU_SLT;
                            SLTU:    uop.alu_op = ALU_SLTU;
                            XOR:     uop.alu_op = ALU_XOR;
                            SRL_SRA: uop.alu_op = ALU_SRL;
                            OR:      uop.alu_op = ALU_OR;
                            AND:     uop.alu_op = ALU_AND;
                        endcase
                    end

                    7'b0100000: begin
                        case (funct3)
                            3'b000: begin
                                uop.alu_op = ALU_SUB;
                                uop.illegal = 1'b0;
                            end

                            3'b100: begin
                                uop.alu_op = ALU_XNOR;
                                uop.illegal = 1'b0;
                            end

                            3'b101: begin
                                uop.alu_op = ALU_SRA;
                                uop.illegal = 1'b0;
                            end

                            3'b110: begin
                                uop.alu_op = ALU_ORN;
                                uop.illegal = 1'b0;
                            end

                            3'b111: begin
                                uop.alu_op = ALU_ANDN;
                                uop.illegal = 1'b0;
                            end

                            default: begin
                            end
                        endcase
                    end

                    7'b0000001: begin
                        uop.illegal = 1'b0;
                        if (funct3[2]) begin
                            uop.fu = FU_DIV;
                            uop.div_op = div_op_t'(funct3[1:0]);
                        end
                        else begin
                            uop.fu = FU_MUL;
                            uop.mul_op = mul_op_t'({1'b0, funct3[1:0]});
                        end
                    end

                    7'b0000101: begin
                        case (funct3)
                            3'b001: begin
                                uop.fu = FU_MUL;
                                uop.mul_op = MUL_CLMUL;
                                uop.illegal = 1'b0;
                            end

                            3'b010: begin
                                uop.fu = FU_MUL;
                                uop.mul_op = MUL_CLMULR;
                                uop.illegal = 1'b0;
                            end

                            3'b011: begin
                                uop.fu = FU_MUL;
                                uop.mul_op = MUL_CLMULH;
                                uop.illegal = 1'b0;
                            end

                            3'b100: begin
                                uop.alu_op = ALU_MIN;
                                uop.illegal = 1'b0;
                            end

                            3'b101: begin
                                uop.alu_op = ALU_MINU;
                                uop.illegal = 1'b0;
                            end

                            3'b110: begin
                                uop.alu_op = ALU_MAX;
                                uop.illegal = 1'b0;
                            end

                            3'b111: begin
                                uop.alu_op = ALU_MAXU;
                                uop.illegal = 1'b0;
                            end

                            default: begin
                            end
                        endcase
                    end

                    7'b0010000: begin
                        case (funct3)
                            3'b010: begin
                                uop.alu_op = ALU_SH1ADD;
                                uop.illegal = 1'b0;
                            end

                            3'b100: begin
                                uop.alu_op = ALU_SH2ADD;
                                uop.illegal = 1'b0;
                            end

                            3'b110: begin
                                uop.alu_op = ALU_SH3ADD;
                                uop.illegal = 1'b0;
                            end

                            default: begin
                            end
                        endcase
                    end

                    7'b0000100: begin
                        if (funct3 == 3'b100 && rs2 == 5'b00000) begin
                            uop.rs2_used = 1'b0;
                            uop.alu_op = ALU_ZEXT_H;
                            uop.illegal = 1'b0;
                        end
                    end

                    7'b0110000: begin
                        if (funct3 == 3'b001) begin
                            uop.alu_op = ALU_ROL;
                            uop.illegal = 1'b0;
                        end
                        else if (funct3 == 3'b101) begin
                            uop.alu_op = ALU_ROR;
                            uop.illegal = 1'b0;
                        end
                    end

                    7'b0010100: begin
                        if (funct3 == 3'b001) begin
                            uop.alu_op = ALU_BSET;
                            uop.illegal = 1'b0;
                        end
                    end

                    7'b0100100: begin
                        if (funct3 == 3'b001) begin
                            uop.alu_op = ALU_BCLR;
                            uop.illegal = 1'b0;
                        end
                        else if (funct3 == 3'b101) begin
                            uop.alu_op = ALU_BEXT;
                            uop.illegal = 1'b0;
                        end
                    end

                    7'b0110100: begin
                        if (funct3 == 3'b001) begin
                            uop.alu_op = ALU_BINV;
                            uop.illegal = 1'b0;
                        end
                    end

                    7'b0000111: begin
                        if (funct3 == 3'b101) begin
                            uop.alu_op = ALU_CZERO_EQZ;
                            uop.illegal = 1'b0;
                        end
                        else if (funct3 == 3'b111) begin
                            uop.alu_op = ALU_CZERO_NEZ;
                            uop.illegal = 1'b0;
                        end
                    end

                    default: begin
                    end
                endcase
            end

            OP_MISC_MEM: begin
                if (funct3 == 3'b000) begin
                    uop.illegal = 1'b0;
                    // PAUSE hint (0x0100000f) and memory-only fences (no I/O bits in pred/succ)
                    // need no D-cache writeback on an in-order blocking coherent MESI LSU.
                    // Fences with pred/succ I/O bits (e.g. fence iorw, iorw) flush dirty lines.
                    if ((instr == 32'h0100_000f) || !(instr[27] || instr[26] || instr[23] || instr[22])) begin
                        uop.fu = FU_ALU;
                        uop.alu_op = ALU_ADD;
                    end
                    else begin
                        uop.fu = FU_SYS;
                        uop.is_fence = 1'b1;
                        uop.is_serializing = 1'b1;
                    end
                end
                else if (funct3 == 3'b001) begin
                    uop.illegal = 1'b0;
                    uop.fu = FU_SYS;
                    uop.is_fence = 1'b1;
                    uop.is_fence_i = 1'b1;
                    uop.is_serializing = 1'b1;
                end
            end

            SYSTEM: begin
                uop.fu = FU_SYS;
                uop.is_serializing = 1'b1;
                case (funct3)
                    PRIV: begin
                        case (instr)
                            32'h00000073: begin
                                uop.illegal = 1'b0;
                                uop.is_ecall = 1'b1;
                            end

                            32'h00100073: begin
                                uop.illegal = 1'b0;
                                uop.is_ebreak = 1'b1;
                            end

                            32'h30200073: begin
                                uop.illegal = 1'b0;
                                uop.is_mret = 1'b1;
                            end

                            32'h10500073: begin
                                uop.illegal = 1'b0;
                                uop.is_wfi = 1'b1;
                            end

                            default: begin
                            end
                        endcase
                    end

                    CSRRW, CSRRWI, CSRRS, CSRRSI, CSRRC, CSRRCI: begin
                        logic is_imm;
                        logic is_rw;
                        logic do_write;
                        logic is_fp_csr;
                        is_imm = funct3[2];
                        is_rw = (funct3[1:0] == 2'b01);
                        do_write = is_rw || (rs1 != 5'd0);
                        is_fp_csr = csr_addr inside {CSR_FFLAGS, CSR_FRM, CSR_FCSR};
                        if (csr_implemented(csr_addr) &&
                            !(do_write && csr_addr[11:10] == 2'b11) &&
                            (!is_fp_csr || fp_enabled)) begin
                            uop.illegal = 1'b0;
                            uop.csr_read = (!is_rw) || (rd != 5'd0);
                            uop.csr_write = do_write;
                            uop.csr_imm = is_imm;
                            uop.rs1_used = !is_imm;
                            uop.rd_write = (rd != 5'd0);
                            uop.imm = {27'b0, rs1};
                            case (funct3[1:0])
                                2'b01: uop.csr_op = CSR_WRITE;
                                2'b10: uop.csr_op = CSR_SET;
                                2'b11: uop.csr_op = CSR_CLEAR;
                                default: uop.csr_op = CSR_NONE;
                            endcase
                        end
                    end

                    default: begin
                    end
                endcase
            end

            AMO: begin
                if (funct3 == 3'b010) begin
                    uop.fu = FU_LSU;
                    uop.mem_size = MEM_WORD;
                    uop.rs1_used = 1'b1;
                    uop.rd_write = (rd != 5'd0);
                    uop.is_serializing = 1'b1;
                    case (funct5)
                        5'h02: begin
                            if (rs2 == 5'd0) begin
                                uop.amo_op = AMO_LR;
                                uop.mem_read = 1'b1;
                                uop.illegal = 1'b0;
                            end
                        end

                        5'h03: begin
                            uop.amo_op = AMO_SC;
                            uop.rs2_used = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h01: begin
                            uop.amo_op = AMO_SWAP;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h00: begin
                            uop.amo_op = AMO_ADD;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h04: begin
                            uop.amo_op = AMO_XOR;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h0c: begin
                            uop.amo_op = AMO_AND;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h08: begin
                            uop.amo_op = AMO_OR;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h10: begin
                            uop.amo_op = AMO_MIN;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h14: begin
                            uop.amo_op = AMO_MAX;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h18: begin
                            uop.amo_op = AMO_MINU;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        5'h1c: begin
                            uop.amo_op = AMO_MAXU;
                            uop.rs2_used = 1'b1;
                            uop.mem_read = 1'b1;
                            uop.mem_write = 1'b1;
                            uop.illegal = 1'b0;
                        end

                        default: begin
                        end
                    endcase
                end
            end

            OP_LOAD_FP: begin
                if (fp_enabled && (funct3 == 3'b010 || funct3 == 3'b011)) begin
                    uop.illegal = 1'b0;
                    uop.fu = FU_LSU;
                    uop.mem_read = 1'b1;
                    uop.mem_fp = 1'b1;
                    uop.fp_double = (funct3 == 3'b011);
                    uop.mem_size = (funct3 == 3'b011) ? MEM_DOUBLE : MEM_WORD;
                    uop.rs1_used = 1'b1;
                    uop.rd_write = 1'b1;
                    uop.rd_fp = 1'b1;
                    uop.imm = imm_i;
                end
            end

            OP_STORE_FP: begin
                if (fp_enabled && (funct3 == 3'b010 || funct3 == 3'b011)) begin
                    uop.illegal = 1'b0;
                    uop.fu = FU_LSU;
                    uop.mem_write = 1'b1;
                    uop.mem_fp = 1'b1;
                    uop.fp_double = (funct3 == 3'b011);
                    uop.mem_size = (funct3 == 3'b011) ? MEM_DOUBLE : MEM_WORD;
                    uop.rs1_used = 1'b1;
                    uop.rs2_fp = 1'b1;
                    uop.imm = imm_s;
                end
            end

            OP_MADD, OP_MSUB, OP_NMSUB, OP_NMADD: begin
                if (fp_enabled && (fmt == 2'b00 || fmt == 2'b01) && rm_valid) begin
                    uop.illegal = 1'b0;
                    uop.fu = FU_FPU;
                    uop.fp_double = (fmt == 2'b01);
                    uop.rs1_fp = 1'b1;
                    uop.rs2_fp = 1'b1;
                    uop.rs3_fp = 1'b1;
                    uop.rd_write = 1'b1;
                    uop.rd_fp = 1'b1;
                    case (opcode)
                        OP_MADD:  uop.fpu_op = FPU_FMADD;
                        OP_MSUB:  uop.fpu_op = FPU_FMSUB;
                        OP_NMSUB: uop.fpu_op = FPU_FNMSUB;
                        default:  uop.fpu_op = FPU_FNMADD;
                    endcase
                end
            end

            OP_FP: begin
                if (fp_enabled && (fmt == 2'b00 || fmt == 2'b01)) begin
                    uop.fu = FU_FPU;
                    uop.fp_double = (fmt == 2'b01);
                    case (funct5)
                        5'b00000: begin
                            if (rm_valid) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = FPU_ADD;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                            end
                        end

                        5'b00001: begin
                            if (rm_valid) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = FPU_SUB;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                            end
                        end

                        5'b00010: begin
                            if (rm_valid) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = FPU_MUL;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                            end
                        end

                        5'b00011: begin
                            if (rm_valid) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = FPU_DIV;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                            end
                        end

                        5'b01011: begin
                            if (rm_valid && rs2 == 5'd0) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = FPU_SQRT;
                                uop.rs1_fp = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                            end
                        end

                        5'b00100: begin
                            if (funct3 <= 3'b010) begin
                                uop.illegal = 1'b0;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                                case (funct3)
                                    3'b000: uop.fpu_op = FPU_SGNJ;
                                    3'b001: uop.fpu_op = FPU_SGNJN;
                                    default: uop.fpu_op = FPU_SGNJX;
                                endcase
                            end
                        end

                        5'b00101: begin
                            if (funct3 <= 3'b001) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = funct3[0] ? FPU_MAX : FPU_MIN;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                            end
                        end

                        5'b01000: begin
                            if (rm_valid) begin
                                if (fmt == 2'b00 && rs2 == 5'b00001) begin
                                    uop.illegal = 1'b0;
                                    uop.fpu_op = FPU_CVT_S_D;
                                    uop.rs1_fp = 1'b1;
                                    uop.rd_write = 1'b1;
                                    uop.rd_fp = 1'b1;
                                end
                                else if (fmt == 2'b01 && rs2 == 5'b00000) begin
                                    uop.illegal = 1'b0;
                                    uop.fpu_op = FPU_CVT_D_S;
                                    uop.rs1_fp = 1'b1;
                                    uop.rd_write = 1'b1;
                                    uop.rd_fp = 1'b1;
                                end
                            end
                        end

                        5'b10100: begin
                            if (funct3 <= 3'b010) begin
                                uop.illegal = 1'b0;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_write = (rd != 5'd0);
                                uop.rd_fp = 1'b0;
                                case (funct3)
                                    3'b000: uop.fpu_op = FPU_FLE;
                                    3'b001: uop.fpu_op = FPU_FLT;
                                    default: uop.fpu_op = FPU_FEQ;
                                endcase
                            end
                        end

                        5'b11000: begin
                            if (rm_valid && rs2 <= 5'b00001) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = rs2[0] ? FPU_CVT_WU_F : FPU_CVT_W_F;
                                uop.rs1_fp = 1'b1;
                                uop.rd_write = (rd != 5'd0);
                                uop.rd_fp = 1'b0;
                            end
                        end

                        5'b11010: begin
                            if (rm_valid && rs2 <= 5'b00001) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = rs2[0] ? FPU_CVT_F_WU : FPU_CVT_F_W;
                                uop.rs1_used = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                            end
                        end

                        5'b11100: begin
                            if (rs2 == 5'd0 && funct3 == 3'b000 && fmt == 2'b00) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = FPU_MV_X_W;
                                uop.rs1_fp = 1'b1;
                                uop.rd_write = (rd != 5'd0);
                                uop.rd_fp = 1'b0;
                            end
                            else if (rs2 == 5'd0 && funct3 == 3'b001) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = FPU_FCLASS;
                                uop.rs1_fp = 1'b1;
                                uop.rd_write = (rd != 5'd0);
                                uop.rd_fp = 1'b0;
                            end
                        end

                        5'b11110: begin
                            if (rs2 == 5'd0 && funct3 == 3'b000 && fmt == 2'b00) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op = FPU_MV_W_X;
                                uop.rs1_used = 1'b1;
                                uop.rd_write = 1'b1;
                                uop.rd_fp = 1'b1;
                            end
                        end

                        default: begin
                        end
                    endcase
                end
            end

            default: begin
            end
        endcase

        if (uop.illegal) begin
            uop = '0;
            uop.illegal = 1'b1;
            uop.fu = FU_SYS;
            uop.is_serializing = 1'b1;
        end
    end
endmodule
