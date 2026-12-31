`include "nova_pkg.vh"

// Complete RV32IMAFDC + Zba + Zbb + Zbc + Zbkb + Zbs + Zcb + Zfa + Zicond +
// Zicsr + Zifencei instruction decoder. Takes an already-expanded 32-bit word
// (from nova_decomp when is_compressed=1) plus current mstatus.FS and fcsr.frm
// to enforce FP enablement and rounding-mode legality cleanly at decode.
module nova_decode (
    input  logic [31:0]      instr,
    input  logic             is_compressed,
    input  logic             decomp_illegal,
    input  logic             fs_off,      // mstatus.FS == 2'b00
    input  logic [2:0]       fcsr_frm,
    output nova_pkg::nova_uop_t uop
);
    import nova_pkg::*;

    logic [6:0] opcode;
    logic [4:0] rd;
    logic [2:0] funct3;
    logic [4:0] rs1;
    logic [4:0] rs2;
    logic [6:0] funct7;
    logic [4:0] rs3;
    logic [1:0] fmt;

    assign opcode = instr[6:0];
    assign rd     = instr[11:7];
    assign funct3 = instr[14:12];
    assign rs1    = instr[19:15];
    assign rs2    = instr[24:20];
    assign funct7 = instr[31:25];
    assign rs3    = instr[31:27];
    assign fmt    = instr[26:25];

    logic [31:0] imm_i;
    logic [31:0] imm_s;
    logic [31:0] imm_b;
    logic [31:0] imm_u;
    logic [31:0] imm_j;

    assign imm_i = {{20{instr[31]}}, instr[31:20]};
    assign imm_s = {{20{instr[31]}}, instr[31:25], instr[11:7]};
    assign imm_b = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0};
    assign imm_u = {instr[31:12], 12'd0};
    assign imm_j = {{11{instr[31]}}, instr[31], instr[19:12], instr[20], instr[30:21], 1'b0};

    logic [2:0] eff_rm;
    logic       rm_illegal;

    assign eff_rm = (funct3 == RM_DYN) ? fcsr_frm : funct3;
    assign rm_illegal = (funct3 == 3'b101) || (funct3 == 3'b110) ||
                        ((funct3 == RM_DYN) && (fcsr_frm >= 3'd5));

    always_comb begin
        uop = '0;
        uop.is_compressed = is_compressed;
        uop.rd = rd;
        uop.rs1 = rs1;
        uop.rs2 = rs2;
        uop.rs3 = rs3;
        uop.csr_addr = instr[31:20];
        uop.fp_rm = eff_rm;
        uop.fu = FU_ALU;
        uop.alu_op = ALU_ADD;

        if (decomp_illegal) begin
            uop.illegal = 1'b1;
        end
        else begin
            case (opcode)
                7'b0110111: begin
                    // LUI
                    uop.fu = FU_ALU;
                    uop.alu_op = ALU_LUI;
                    uop.use_imm = 1'b1;
                    uop.imm = imm_u;
                    uop.rd_we = (rd != 5'd0);
                end

                7'b0010111: begin
                    // AUIPC
                    uop.fu = FU_ALU;
                    uop.alu_op = ALU_ADD;
                    uop.use_pc = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm = imm_u;
                    uop.rd_we = (rd != 5'd0);
                end

                7'b1101111: begin
                    // JAL
                    uop.fu = FU_BRANCH;
                    uop.br_op = BR_JAL;
                    uop.is_jump = 1'b1;
                    uop.use_pc = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm = imm_j;
                    uop.rd_we = (rd != 5'd0);
                end

                7'b1100111: begin
                    // JALR
                    if (funct3 != 3'b000) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fu = FU_BRANCH;
                        uop.br_op = BR_JALR;
                        uop.is_jump = 1'b1;
                        uop.rs1_used = 1'b1;
                        uop.use_imm = 1'b1;
                        uop.imm = imm_i;
                        uop.rd_we = (rd != 5'd0);
                    end
                end

                7'b1100011: begin
                    // Conditional branches
                    uop.fu = FU_BRANCH;
                    uop.is_branch = 1'b1;
                    uop.rs1_used = 1'b1;
                    uop.rs2_used = 1'b1;
                    uop.imm = imm_b;
                    case (funct3)
                        3'b000: begin
                            uop.br_op = BR_BEQ;
                        end

                        3'b001: begin
                            uop.br_op = BR_BNE;
                        end

                        3'b100: begin
                            uop.br_op = BR_BLT;
                        end

                        3'b101: begin
                            uop.br_op = BR_BGE;
                        end

                        3'b110: begin
                            uop.br_op = BR_BLTU;
                        end

                        3'b111: begin
                            uop.br_op = BR_BGEU;
                        end

                        default: begin
                            uop.illegal = 1'b1;
                        end
                    endcase
                end

                7'b0000011: begin
                    // Integer loads
                    uop.fu = FU_LSU;
                    uop.is_load = 1'b1;
                    uop.rs1_used = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm = imm_i;
                    uop.rd_we = (rd != 5'd0);
                    case (funct3)
                        3'b000: begin
                            uop.lsu_op = LSU_LB;
                        end

                        3'b001: begin
                            uop.lsu_op = LSU_LH;
                        end

                        3'b010: begin
                            uop.lsu_op = LSU_LW;
                        end

                        3'b100: begin
                            uop.lsu_op = LSU_LBU;
                        end

                        3'b101: begin
                            uop.lsu_op = LSU_LHU;
                        end

                        default: begin
                            uop.illegal = 1'b1;
                        end
                    endcase
                end

                7'b0000111: begin
                    // Floating-point loads: FLW, FLD
                    uop.is_fp_insn = 1'b1;
                    uop.fu = FU_LSU;
                    uop.is_load = 1'b1;
                    uop.rs1_used = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm = imm_i;
                    uop.rd_is_fp = 1'b1;
                    uop.rd_we = 1'b1;
                    if (fs_off) begin
                        uop.illegal = 1'b1;
                    end
                    else if (funct3 == 3'b010) begin
                        uop.lsu_op = LSU_FLW;
                        uop.fp_double = 1'b0;
                    end
                    else if (funct3 == 3'b011) begin
                        uop.lsu_op = LSU_FLD;
                        uop.fp_double = 1'b1;
                    end
                    else begin
                        uop.illegal = 1'b1;
                    end
                end

                7'b0100011: begin
                    // Integer stores
                    uop.fu = FU_LSU;
                    uop.is_store = 1'b1;
                    uop.rs1_used = 1'b1;
                    uop.rs2_used = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm = imm_s;
                    case (funct3)
                        3'b000: begin
                            uop.lsu_op = LSU_SB;
                        end

                        3'b001: begin
                            uop.lsu_op = LSU_SH;
                        end

                        3'b010: begin
                            uop.lsu_op = LSU_SW;
                        end

                        default: begin
                            uop.illegal = 1'b1;
                        end
                    endcase
                end

                7'b0100111: begin
                    // Floating-point stores: FSW, FSD
                    uop.is_fp_insn = 1'b1;
                    uop.fu = FU_LSU;
                    uop.is_store = 1'b1;
                    uop.rs1_used = 1'b1;
                    uop.rs2_used = 1'b1;
                    uop.rs2_is_fp = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm = imm_s;
                    if (fs_off) begin
                        uop.illegal = 1'b1;
                    end
                    else if (funct3 == 3'b010) begin
                        uop.lsu_op = LSU_FSW;
                        uop.fp_double = 1'b0;
                    end
                    else if (funct3 == 3'b011) begin
                        uop.lsu_op = LSU_FSD;
                        uop.fp_double = 1'b1;
                    end
                    else begin
                        uop.illegal = 1'b1;
                    end
                end

                7'b0010011: begin
                    // OP-IMM (RV32I + Zbb + Zbs + Zbkb)
                    uop.fu = FU_ALU;
                    uop.rs1_used = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm = imm_i;
                    uop.rd_we = (rd != 5'd0);
                    case (funct3)
                        3'b000: begin
                            uop.alu_op = ALU_ADD;
                        end

                        3'b010: begin
                            uop.alu_op = ALU_SLT;
                        end

                        3'b011: begin
                            uop.alu_op = ALU_SLTU;
                        end

                        3'b100: begin
                            uop.alu_op = ALU_XOR;
                        end

                        3'b110: begin
                            uop.alu_op = ALU_OR;
                        end

                        3'b111: begin
                            uop.alu_op = ALU_AND;
                        end

                        3'b001: begin
                            case (funct7)
                                7'b0000000: begin
                                    uop.alu_op = ALU_SLL;
                                end

                                7'b0010100: begin
                                    // BSETI (Zbs)
                                    uop.alu_op = ALU_BSET;
                                end

                                7'b0100100: begin
                                    // BCLRI (Zbs)
                                    uop.alu_op = ALU_BCLR;
                                end

                                7'b0110100: begin
                                    // BINVI (Zbs)
                                    uop.alu_op = ALU_BINV;
                                end

                                7'b0000100: begin
                                    // ZIP (Zbkb, rs2 == 5'b01111)
                                    if (rs2 == 5'b01111) begin
                                        uop.alu_op = ALU_ZIP;
                                    end
                                    else begin
                                        uop.illegal = 1'b1;
                                    end
                                end

                                7'b0110000: begin
                                    // Zbb unary ops: CLZ, CTZ, CPOP, SEXT.B, SEXT.H
                                    case (rs2)
                                        5'b00000: begin
                                            uop.alu_op = ALU_CLZ;
                                        end

                                        5'b00001: begin
                                            uop.alu_op = ALU_CTZ;
                                        end

                                        5'b00010: begin
                                            uop.alu_op = ALU_CPOP;
                                        end

                                        5'b00100: begin
                                            uop.alu_op = ALU_SEXT_B;
                                        end

                                        5'b00101: begin
                                            uop.alu_op = ALU_SEXT_H;
                                        end

                                        default: begin
                                            uop.illegal = 1'b1;
                                        end
                                    endcase
                                end

                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end

                        3'b101: begin
                            case (funct7)
                                7'b0000000: begin
                                    uop.alu_op = ALU_SRL;
                                end

                                7'b0100000: begin
                                    uop.alu_op = ALU_SRA;
                                end

                                7'b0110000: begin
                                    // RORI (Zbb)
                                    uop.alu_op = ALU_ROR;
                                end

                                7'b0100100: begin
                                    // BEXTI (Zbs)
                                    uop.alu_op = ALU_BEXT;
                                end

                                7'b0010100: begin
                                    // ORC.B (Zbb, rs2 == 5'b00111)
                                    if (rs2 == 5'b00111) begin
                                        uop.alu_op = ALU_ORC_B;
                                    end
                                    else begin
                                        uop.illegal = 1'b1;
                                    end
                                end

                                7'b0110100: begin
                                    // REV8 (RV32: rs2 == 5'b11000) / BREV8 (Zbkb: rs2 == 5'b00111)
                                    if (rs2 == 5'b11000) begin
                                        uop.alu_op = ALU_REV8;
                                    end
                                    else if (rs2 == 5'b00111) begin
                                        uop.alu_op = ALU_BREV8;
                                    end
                                    else begin
                                        uop.illegal = 1'b1;
                                    end
                                end

                                7'b0000100: begin
                                    // UNZIP (Zbkb, rs2 == 5'b01111)
                                    if (rs2 == 5'b01111) begin
                                        uop.alu_op = ALU_UNZIP;
                                    end
                                    else begin
                                        uop.illegal = 1'b1;
                                    end
                                end

                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end
                    endcase
                end

                7'b0110011: begin
                    // OP (RV32I + M + Zba + Zbb + Zbc + Zbkb + Zbs + Zicond)
                    uop.rs1_used = 1'b1;
                    uop.rs2_used = 1'b1;
                    uop.rd_we = (rd != 5'd0);
                    case (funct7)
                        7'b0000000: begin
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b000: begin
                                    uop.alu_op = ALU_ADD;
                                end

                                3'b001: begin
                                    uop.alu_op = ALU_SLL;
                                end

                                3'b010: begin
                                    uop.alu_op = ALU_SLT;
                                end

                                3'b011: begin
                                    uop.alu_op = ALU_SLTU;
                                end

                                3'b100: begin
                                    uop.alu_op = ALU_XOR;
                                end

                                3'b101: begin
                                    uop.alu_op = ALU_SRL;
                                end

                                3'b110: begin
                                    uop.alu_op = ALU_OR;
                                end

                                3'b111: begin
                                    uop.alu_op = ALU_AND;
                                end
                            endcase
                        end

                        7'b0100000: begin
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b000: begin
                                    uop.alu_op = ALU_SUB;
                                end

                                3'b100: begin
                                    // XNOR (Zbb)
                                    uop.alu_op = ALU_XNOR;
                                end

                                3'b101: begin
                                    uop.alu_op = ALU_SRA;
                                end

                                3'b110: begin
                                    // ORN (Zbb)
                                    uop.alu_op = ALU_ORN;
                                end

                                3'b111: begin
                                    // ANDN (Zbb)
                                    uop.alu_op = ALU_ANDN;
                                end

                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end

                        7'b0000001: begin
                            // M extension
                            if (!funct3[2]) begin
                                uop.fu = FU_MUL;
                                uop.md_op = md_op_t'(funct3);
                            end
                            else begin
                                uop.fu = FU_DIV;
                                uop.md_op = md_op_t'(funct3);
                            end
                        end

                        7'b0010000: begin
                            // Zba: SH1ADD, SH2ADD, SH3ADD
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b010: begin
                                    uop.alu_op = ALU_SH1ADD;
                                end

                                3'b100: begin
                                    uop.alu_op = ALU_SH2ADD;
                                end

                                3'b110: begin
                                    uop.alu_op = ALU_SH3ADD;
                                end

                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end

                        7'b0000101: begin
                            // Zbc (CLMUL/CLMULR/CLMULH -> 2-cyc MUL) + Zbb (MIN/MINU/MAX/MAXU -> ALU)
                            case (funct3)
                                3'b001: begin
                                    uop.fu    = FU_MUL;
                                    uop.md_op = MD_CLMUL;
                                end

                                3'b010: begin
                                    uop.fu    = FU_MUL;
                                    uop.md_op = MD_CLMULR;
                                end

                                3'b011: begin
                                    uop.fu    = FU_MUL;
                                    uop.md_op = MD_CLMULH;
                                end

                                3'b100: begin
                                    uop.fu     = FU_ALU;
                                    uop.alu_op = ALU_MIN;
                                end

                                3'b101: begin
                                    uop.fu     = FU_ALU;
                                    uop.alu_op = ALU_MINU;
                                end

                                3'b110: begin
                                    uop.fu     = FU_ALU;
                                    uop.alu_op = ALU_MAX;
                                end

                                3'b111: begin
                                    uop.fu     = FU_ALU;
                                    uop.alu_op = ALU_MAXU;
                                end

                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end

                        7'b0000100: begin
                            // Zbkb PACK / PACKH (note: ZEXT.H is PACK with rs2 == 0)
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b100) begin
                                uop.alu_op = ALU_PACK;
                            end
                            else if (funct3 == 3'b111) begin
                                uop.alu_op = ALU_PACKH;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0110000: begin
                            // Zbb ROL / ROR
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b001) begin
                                uop.alu_op = ALU_ROL;
                            end
                            else if (funct3 == 3'b101) begin
                                uop.alu_op = ALU_ROR;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0010100: begin
                            // Zbs BSET
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b001) begin
                                uop.alu_op = ALU_BSET;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0100100: begin
                            // Zbs BCLR / BEXT
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b001) begin
                                uop.alu_op = ALU_BCLR;
                            end
                            else if (funct3 == 3'b101) begin
                                uop.alu_op = ALU_BEXT;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0110100: begin
                            // Zbs BINV
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b001) begin
                                uop.alu_op = ALU_BINV;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0000111: begin
                            // Zicond: CZERO.EQZ (funct3=101), CZERO.NEZ (funct3=111)
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b101) begin
                                uop.alu_op = ALU_CZERO_EQZ;
                            end
                            else if (funct3 == 3'b111) begin
                                uop.alu_op = ALU_CZERO_NEZ;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        default: begin
                            uop.illegal = 1'b1;
                        end
                    endcase
                end

                7'b0101111: begin
                    // A extension (LR.W, SC.W, AMO*.W)
                    uop.fu = FU_LSU;
                    uop.is_atomic = 1'b1;
                    uop.serializing = 1'b1;
                    uop.rs1_used = 1'b1;
                    uop.rd_we = (rd != 5'd0);
                    if (funct3 != 3'b010) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        case (funct7[6:2])
                            5'b00010: begin
                                // LR.W requires rs2 == 0
                                if (rs2 != 5'd0) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.lsu_op = LSU_LR;
                                    uop.is_load = 1'b1;
                                end
                            end

                            5'b00011: begin
                                // SC.W
                                uop.lsu_op = LSU_SC;
                                uop.rs2_used = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b00001: begin
                                uop.lsu_op = LSU_AMOSWAP;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b00000: begin
                                uop.lsu_op = LSU_AMOADD;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b00100: begin
                                uop.lsu_op = LSU_AMOXOR;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b01100: begin
                                uop.lsu_op = LSU_AMOAND;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b01000: begin
                                uop.lsu_op = LSU_AMOOR;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b10000: begin
                                uop.lsu_op = LSU_AMOMIN;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b10100: begin
                                uop.lsu_op = LSU_AMOMAX;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b11000: begin
                                uop.lsu_op = LSU_AMOMINU;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            5'b11100: begin
                                uop.lsu_op = LSU_AMOMAXU;
                                uop.rs2_used = 1'b1;
                                uop.is_load = 1'b1;
                                uop.is_store = 1'b1;
                            end

                            default: begin
                                uop.illegal = 1'b1;
                            end
                        endcase
                    end
                end

                7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin
                    // FMADD, FMSUB, FNMSUB, FNMADD (.S and .D)
                    uop.is_fp_insn = 1'b1;
                    uop.fu = FU_FP_FMA;
                    uop.fp_uses_rm = 1'b1;
                    uop.rs1_used = 1'b1;
                    uop.rs1_is_fp = 1'b1;
                    uop.rs2_used = 1'b1;
                    uop.rs2_is_fp = 1'b1;
                    uop.rs3_used = 1'b1;
                    uop.rd_is_fp = 1'b1;
                    uop.rd_we = 1'b1;
                    uop.fp_double = (fmt == 2'b01);
                    if (fs_off || rm_illegal || !(fmt == 2'b00 || fmt == 2'b01)) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        case (opcode)
                            7'b1000011: begin
                                uop.fpu_op = FPU_FMADD;
                            end

                            7'b1000111: begin
                                uop.fpu_op = FPU_FMSUB;
                            end

                            7'b1001011: begin
                                uop.fpu_op = FPU_FNMSUB;
                            end

                            default: begin
                                uop.fpu_op = FPU_FNMADD;
                            end
                        endcase
                    end
                end

                7'b1010011: begin
                    // OP-FP (RV32FD + Zfa)
                    uop.is_fp_insn = 1'b1;
                    uop.fp_double = (fmt == 2'b01);
                    if (fs_off || !(fmt == 2'b00 || fmt == 2'b01)) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        case (funct7[6:2])
                            5'b00000: begin
                                // FADD
                                uop.fu = FU_FP_FMA;
                                uop.fpu_op = FPU_FADD;
                                uop.fp_uses_rm = 1'b1;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rs2_used = 1'b1;
                                uop.rs2_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                if (rm_illegal) begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b00001: begin
                                // FSUB
                                uop.fu = FU_FP_FMA;
                                uop.fpu_op = FPU_FSUB;
                                uop.fp_uses_rm = 1'b1;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rs2_used = 1'b1;
                                uop.rs2_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                if (rm_illegal) begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b00010: begin
                                // FMUL
                                uop.fu = FU_FP_FMA;
                                uop.fpu_op = FPU_FMUL;
                                uop.fp_uses_rm = 1'b1;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rs2_used = 1'b1;
                                uop.rs2_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                if (rm_illegal) begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b00011: begin
                                // FDIV
                                uop.fu = FU_FP_DIV;
                                uop.fpu_op = FPU_FDIV;
                                uop.fp_uses_rm = 1'b1;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rs2_used = 1'b1;
                                uop.rs2_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                if (rm_illegal) begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b01011: begin
                                // FSQRT (requires rs2 == 0)
                                uop.fu = FU_FP_DIV;
                                uop.fpu_op = FPU_FSQRT;
                                uop.fp_uses_rm = 1'b1;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                if (rs2 != 5'd0 || rm_illegal) begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b00100: begin
                                // FSGNJ, FSGNJN, FSGNJX
                                uop.fu = FU_FP_FAST;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rs2_used = 1'b1;
                                uop.rs2_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                case (funct3)
                                    3'b000: begin
                                        uop.fpu_op = FPU_FSGNJ;
                                    end

                                    3'b001: begin
                                        uop.fpu_op = FPU_FSGNJN;
                                    end

                                    3'b010: begin
                                        uop.fpu_op = FPU_FSGNJX;
                                    end

                                    default: begin
                                        uop.illegal = 1'b1;
                                    end
                                endcase
                            end

                            5'b00101: begin
                                // FMIN, FMAX, FMINM (Zfa), FMAXM (Zfa)
                                uop.fu = FU_FP_FAST;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rs2_used = 1'b1;
                                uop.rs2_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                case (funct3)
                                    3'b000: begin
                                        uop.fpu_op = FPU_FMIN;
                                    end

                                    3'b001: begin
                                        uop.fpu_op = FPU_FMAX;
                                    end

                                    3'b010: begin
                                        uop.fpu_op = FPU_FMINM;
                                    end

                                    3'b011: begin
                                        uop.fpu_op = FPU_FMAXM;
                                    end

                                    default: begin
                                        uop.illegal = 1'b1;
                                    end
                                endcase
                            end

                            5'b01000: begin
                                // FCVT.S.D, FCVT.D.S, FROUND.S/D (Zfa), FROUNDNX.S/D (Zfa)
                                uop.fu = FU_FP_CVT;
                                uop.fp_uses_rm = 1'b1;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                if (rm_illegal) begin
                                    uop.illegal = 1'b1;
                                end
                                else if (fmt == 2'b00 && rs2 == 5'b00001) begin
                                    // FCVT.S.D
                                    uop.fpu_op = FPU_FCVT_S_D;
                                    uop.fp_double = 1'b0;
                                end
                                else if (fmt == 2'b01 && rs2 == 5'b00000) begin
                                    // FCVT.D.S
                                    uop.fpu_op = FPU_FCVT_D_S;
                                    uop.fp_double = 1'b1;
                                end
                                else if (rs2 == 5'b00100) begin
                                    // FROUND.S / FROUND.D
                                    uop.fpu_op = FPU_FROUND;
                                end
                                else if (rs2 == 5'b00101) begin
                                    // FROUNDNX.S / FROUNDNX.D
                                    uop.fpu_op = FPU_FROUNDNX;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b10100: begin
                                // FEQ, FLT, FLE, FLTQ (Zfa), FLEQ (Zfa)
                                uop.fu = FU_FP_FAST;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rs2_used = 1'b1;
                                uop.rs2_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b0;
                                uop.rd_we = (rd != 5'd0);
                                case (funct3)
                                    3'b010: begin
                                        uop.fpu_op = FPU_FEQ;
                                    end

                                    3'b001: begin
                                        uop.fpu_op = FPU_FLT;
                                    end

                                    3'b000: begin
                                        uop.fpu_op = FPU_FLE;
                                    end

                                    3'b101: begin
                                        uop.fpu_op = FPU_FLTQ;
                                    end

                                    3'b100: begin
                                        uop.fpu_op = FPU_FLEQ;
                                    end

                                    default: begin
                                        uop.illegal = 1'b1;
                                    end
                                endcase
                            end

                            5'b11000: begin
                                // FCVT.W.{S,D}, FCVT.WU.{S,D}, FCVTMOD.W.D (Zfa)
                                uop.fu = FU_FP_CVT;
                                uop.fp_uses_rm = 1'b1;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b0;
                                uop.rd_we = (rd != 5'd0);
                                if (rs2 == 5'b00000) begin
                                    uop.fpu_op = FPU_FCVT_W_F;
                                    if (rm_illegal) begin
                                        uop.illegal = 1'b1;
                                    end
                                end
                                else if (rs2 == 5'b00001) begin
                                    uop.fpu_op = FPU_FCVT_WU_F;
                                    if (rm_illegal) begin
                                        uop.illegal = 1'b1;
                                    end
                                end
                                else if (fmt == 2'b01 && rs2 == 5'b01000) begin
                                    // FCVTMOD.W.D requires static rm == RTZ (3'b001)
                                    uop.fpu_op = FPU_FCVTMOD;
                                    if (funct3 != RM_RTZ) begin
                                        uop.illegal = 1'b1;
                                    end
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b11010: begin
                                // FCVT.{S,D}.W, FCVT.{S,D}.WU
                                uop.fu = FU_FP_CVT;
                                uop.fp_uses_rm = 1'b1;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b0;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                if (rm_illegal) begin
                                    uop.illegal = 1'b1;
                                end
                                else if (rs2 == 5'b00000) begin
                                    uop.fpu_op = FPU_FCVT_F_W;
                                end
                                else if (rs2 == 5'b00001) begin
                                    uop.fpu_op = FPU_FCVT_F_WU;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b11100: begin
                                // FMV.X.W, FCLASS.{S,D}, FMVH.X.D (Zfa)
                                uop.fu = FU_FP_FAST;
                                uop.rs1_used = 1'b1;
                                uop.rs1_is_fp = 1'b1;
                                uop.rd_is_fp = 1'b0;
                                uop.rd_we = (rd != 5'd0);
                                if (fmt == 2'b00 && rs2 == 5'b00000 && funct3 == 3'b000) begin
                                    uop.fpu_op = FPU_FMV_X_W;
                                end
                                else if (fmt == 2'b01 && rs2 == 5'b00001 && funct3 == 3'b000) begin
                                    uop.fpu_op = FPU_FMVH_X_D;
                                end
                                else if (rs2 == 5'b00000 && funct3 == 3'b001) begin
                                    uop.fpu_op = FPU_FCLASS;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b11110: begin
                                // FMV.W.X, FLI.{S,D} (Zfa)
                                uop.fu = FU_FP_FAST;
                                uop.rd_is_fp = 1'b1;
                                uop.rd_we = 1'b1;
                                if (fmt == 2'b00 && rs2 == 5'b00000 && funct3 == 3'b000) begin
                                    uop.fpu_op = FPU_FMV_W_X;
                                    uop.rs1_used = 1'b1;
                                    uop.rs1_is_fp = 1'b0;
                                end
                                else if (rs2 == 5'b00001 && funct3 == 3'b000) begin
                                    // FLI.S / FLI.D: rs1 encodes 5-bit constant index
                                    uop.fpu_op = FPU_FLI;
                                    uop.imm = {27'd0, rs1};
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b10110: begin
                                // FMVP.D.X (Zfa, RV32): funct7 = 7'b1011001, funct3 = 3'b000
                                uop.fu = FU_FP_FAST;
                                if (fmt == 2'b01 && funct3 == 3'b000) begin
                                    uop.fpu_op = FPU_FMVP_D_X;
                                    uop.rs1_used = 1'b1;
                                    uop.rs1_is_fp = 1'b0;
                                    uop.rs2_used = 1'b1;
                                    uop.rs2_is_fp = 1'b0;
                                    uop.rd_is_fp = 1'b1;
                                    uop.rd_we = 1'b1;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            default: begin
                                uop.illegal = 1'b1;
                            end
                        endcase
                    end
                end

                7'b0001111: begin
                    // MISC-MEM: FENCE, FENCE.TSO, PAUSE (HINT), FENCE.I
                    if (funct3 == 3'b000) begin
                        // PAUSE (0x0100000f) is a HINT (NOP); all other FENCE encodings fence memory
                        if (instr == 32'h0100_000f) begin
                            uop.fu = FU_ALU;
                            uop.alu_op = ALU_ADD;
                        end
                        else begin
                            uop.fu = FU_SYSTEM;
                            uop.sys_op = SYS_FENCE;
                            uop.serializing = 1'b1;
                        end
                    end
                    else if (funct3 == 3'b001) begin
                        // FENCE.I (Zifencei)
                        uop.fu = FU_SYSTEM;
                        uop.sys_op = SYS_FENCE_I;
                        uop.serializing = 1'b1;
                    end
                    else begin
                        uop.illegal = 1'b1;
                    end
                end

                7'b1110011: begin
                    // SYSTEM: ECALL, EBREAK, MRET, WFI, CSR*
                    uop.serializing = 1'b1;
                    case (funct3)
                        3'b000: begin
                            uop.fu = FU_SYSTEM;
                            if (instr == 32'h0000_0073) begin
                                uop.sys_op = SYS_ECALL;
                            end
                            else if (instr == 32'h0010_0073) begin
                                uop.sys_op = SYS_EBREAK;
                            end
                            else if (instr == 32'h3020_0073) begin
                                uop.sys_op = SYS_MRET;
                            end
                            else if (instr == 32'h1050_0073) begin
                                uop.sys_op = SYS_WFI;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        3'b001: begin
                            uop.fu = FU_CSR;
                            uop.sys_op = SYS_CSRRW;
                            uop.rs1_used = 1'b1;
                            uop.rd_we = (rd != 5'd0);
                        end

                        3'b010: begin
                            uop.fu = FU_CSR;
                            uop.sys_op = SYS_CSRRS;
                            uop.rs1_used = 1'b1;
                            uop.rd_we = (rd != 5'd0);
                        end

                        3'b011: begin
                            uop.fu = FU_CSR;
                            uop.sys_op = SYS_CSRRC;
                            uop.rs1_used = 1'b1;
                            uop.rd_we = (rd != 5'd0);
                        end

                        3'b101: begin
                            uop.fu = FU_CSR;
                            uop.sys_op = SYS_CSRRWI;
                            uop.use_imm = 1'b1;
                            uop.imm = {27'd0, rs1};
                            uop.rd_we = (rd != 5'd0);
                        end

                        3'b110: begin
                            uop.fu = FU_CSR;
                            uop.sys_op = SYS_CSRRSI;
                            uop.use_imm = 1'b1;
                            uop.imm = {27'd0, rs1};
                            uop.rd_we = (rd != 5'd0);
                        end

                        3'b111: begin
                            uop.fu = FU_CSR;
                            uop.sys_op = SYS_CSRRCI;
                            uop.use_imm = 1'b1;
                            uop.imm = {27'd0, rs1};
                            uop.rd_we = (rd != 5'd0);
                        end

                        default: begin
                            uop.illegal = 1'b1;
                        end
                    endcase
                end

                default: begin
                    uop.illegal = 1'b1;
                end
            endcase
        end

        if (uop.illegal) begin
            uop.rd_we = 1'b0;
            uop.is_load = 1'b0;
            uop.is_store = 1'b0;
            uop.is_atomic = 1'b0;
            uop.is_branch = 1'b0;
            uop.is_jump = 1'b0;
            uop.serializing = 1'b1;
        end
    end
endmodule
