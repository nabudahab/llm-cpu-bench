`ifndef NOVA_DECODE_SV
`define NOVA_DECODE_SV
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "nova_pkg.vh"

// Combinational 32-bit decoder for RV32IMAFDCB_Zbc_Zbkb_Zicond_Zicsr_Zifencei.
// Accepts already-expanded 32-bit instructions (from nova_decompress for 16-bit
// parcels). Checks mstatus.FS and dynamic frm legality for FP instructions.
module nova_decode (
    input  logic [31:0]      instr,
    input  logic             decomp_illegal,
    input  logic [1:0]       mstatus_fs,
    input  logic [2:0]       frm,
    output nova_pkg::nova_uop_t uop
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;
    import nova_pkg::*;

    logic [6:0]  opcode;
    logic [2:0]  funct3;
    logic [6:0]  funct7;
    logic [4:0]  funct5;
    logic [1:0]  fmt;
    logic [4:0]  rd;
    logic [4:0]  rs1;
    logic [4:0]  rs2;
    logic [4:0]  rs3;
    logic [11:0] csr_addr;

    assign opcode   = instr[6:0];
    assign rd       = instr[11:7];
    assign funct3   = instr[14:12];
    assign rs1      = instr[19:15];
    assign rs2      = instr[24:20];
    assign funct7   = instr[31:25];
    assign funct5   = instr[31:27];
    assign fmt      = instr[26:25];
    assign rs3      = instr[31:27];
    assign csr_addr = instr[31:20];

    // Standard immediate formats.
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

    // Valid rounding mode check: 0..4 explicit, or 7 (dynamic) with frm in 0..4.
    logic rm_valid;
    assign rm_valid = (funct3 <= 3'd4) || (funct3 == RM_DYN && frm <= 3'd4);

    logic fs_enabled;
    assign fs_enabled = (mstatus_fs != 2'b00);

    always_comb begin
        uop = '0;
        uop.rs1 = rs1;
        uop.rs2 = rs2;
        uop.rs3 = rs3;
        uop.rd  = rd;
        uop.csr_addr = csr_addr;
        uop.fp_rm = (funct3 == RM_DYN) ? frm : funct3;

        if (decomp_illegal) begin
            uop.illegal = 1'b1;
        end
        else begin
            case (opcode)
                LUI: begin
                    uop.fu      = FU_ALU;
                    uop.alu_op  = NALU_LUI;
                    uop.use_imm = 1'b1;
                    uop.rd_en   = 1'b1;
                    uop.imm     = imm_u;
                end

                AUIPC: begin
                    uop.fu      = FU_ALU;
                    uop.alu_op  = NALU_ADD;
                    uop.use_pc  = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.rd_en   = 1'b1;
                    uop.imm     = imm_u;
                end

                JAL: begin
                    uop.fu     = FU_BRANCH;
                    uop.br_op  = BR_JAL;
                    uop.use_pc = 1'b1;
                    uop.rd_en  = 1'b1;
                    uop.imm    = imm_j;
                end

                JALR: begin
                    if (funct3 != 3'b000) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fu     = FU_BRANCH;
                        uop.br_op  = BR_JALR;
                        uop.rs1_en = 1'b1;
                        uop.rd_en  = 1'b1;
                        uop.imm    = imm_i;
                    end
                end

                BTYPE: begin
                    uop.fu     = FU_BRANCH;
                    uop.rs1_en = 1'b1;
                    uop.rs2_en = 1'b1;
                    uop.imm    = imm_b;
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

                LOAD: begin
                    uop.fu       = FU_LSU;
                    uop.mem_load = 1'b1;
                    uop.rs1_en   = 1'b1;
                    uop.rd_en    = 1'b1;
                    uop.imm      = imm_i;
                    case (funct3)
                        3'b000: begin
                            uop.mem_size = MEM_BYTE;
                        end

                        3'b001: begin
                            uop.mem_size = MEM_HALF;
                        end

                        3'b010: begin
                            uop.mem_size = MEM_WORD;
                        end

                        3'b100: begin
                            uop.mem_size     = MEM_BYTE;
                            uop.mem_unsigned = 1'b1;
                        end

                        3'b101: begin
                            uop.mem_size     = MEM_HALF;
                            uop.mem_unsigned = 1'b1;
                        end

                        default: begin
                            uop.illegal = 1'b1;
                        end
                    endcase
                end

                OP_LOAD_FP: begin
                    uop.fu         = FU_LSU;
                    uop.mem_load   = 1'b1;
                    uop.is_fp_inst = 1'b1;
                    uop.rs1_en     = 1'b1;
                    uop.rd_en      = 1'b1;
                    uop.rd_fp      = 1'b1;
                    uop.imm        = imm_i;
                    if (!fs_enabled) begin
                        uop.illegal = 1'b1;
                    end
                    else if (funct3 == 3'b010) begin
                        uop.mem_size  = MEM_WORD;
                        uop.fp_double = 1'b0;
                    end
                    else if (funct3 == 3'b011) begin
                        uop.mem_size  = MEM_DOUBLE;
                        uop.fp_double = 1'b1;
                    end
                    else begin
                        uop.illegal = 1'b1;
                    end
                end

                STYPE: begin
                    uop.fu        = FU_LSU;
                    uop.mem_store = 1'b1;
                    uop.rs1_en    = 1'b1;
                    uop.rs2_en    = 1'b1;
                    uop.imm       = imm_s;
                    case (funct3)
                        3'b000: begin
                            uop.mem_size = MEM_BYTE;
                        end

                        3'b001: begin
                            uop.mem_size = MEM_HALF;
                        end

                        3'b010: begin
                            uop.mem_size = MEM_WORD;
                        end

                        default: begin
                            uop.illegal = 1'b1;
                        end
                    endcase
                end

                OP_STORE_FP: begin
                    uop.fu         = FU_LSU;
                    uop.mem_store  = 1'b1;
                    uop.is_fp_inst = 1'b1;
                    uop.rs1_en     = 1'b1;
                    uop.rs2_en     = 1'b1;
                    uop.rs2_fp     = 1'b1;
                    uop.imm        = imm_s;
                    if (!fs_enabled) begin
                        uop.illegal = 1'b1;
                    end
                    else if (funct3 == 3'b010) begin
                        uop.mem_size  = MEM_WORD;
                        uop.fp_double = 1'b0;
                    end
                    else if (funct3 == 3'b011) begin
                        uop.mem_size  = MEM_DOUBLE;
                        uop.fp_double = 1'b1;
                    end
                    else begin
                        uop.illegal = 1'b1;
                    end
                end

                ITYPE: begin
                    uop.fu      = FU_ALU;
                    uop.rs1_en  = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.rd_en   = 1'b1;
                    uop.imm     = imm_i;
                    case (funct3)
                        3'b000: begin
                            uop.alu_op = NALU_ADD;
                        end

                        3'b010: begin
                            uop.alu_op = NALU_SLT;
                        end

                        3'b011: begin
                            uop.alu_op = NALU_SLTU;
                        end

                        3'b100: begin
                            uop.alu_op = NALU_XOR;
                        end

                        3'b110: begin
                            uop.alu_op = NALU_OR;
                        end

                        3'b111: begin
                            uop.alu_op = NALU_AND;
                        end

                        3'b001: begin
                            // SLLI, BSETI, BCLRI, BINVI, CLZ, CTZ, CPOP, SEXT.B, SEXT.H, ZIP
                            case (funct7)
                                7'b0000000: begin
                                    uop.alu_op = NALU_SLL;
                                end

                                7'b0010100: begin
                                    uop.alu_op = NALU_BSET;
                                end

                                7'b0100100: begin
                                    uop.alu_op = NALU_BCLR;
                                end

                                7'b0110100: begin
                                    uop.alu_op = NALU_BINV;
                                end

                                7'b0110000: begin
                                    case (rs2)
                                        5'b00000: begin
                                            uop.alu_op = NALU_CLZ;
                                        end

                                        5'b00001: begin
                                            uop.alu_op = NALU_CTZ;
                                        end

                                        5'b00010: begin
                                            uop.alu_op = NALU_CPOP;
                                        end

                                        5'b00100: begin
                                            uop.alu_op = NALU_SEXT_B;
                                        end

                                        5'b00101: begin
                                            uop.alu_op = NALU_SEXT_H;
                                        end

                                        default: begin
                                            uop.illegal = 1'b1;
                                        end
                                    endcase
                                end

                                7'b0000100: begin // ZIP (Zbkb, RV32)
                                    if (rs2 == 5'b01111) begin
                                        uop.alu_op = NALU_ZIP;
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

                        3'b101: begin
                            // SRLI, SRAI, BEXTI, RORI, ORC.B, REV8, BREV8, UNZIP
                            case (funct7)
                                7'b0000000: begin
                                    uop.alu_op = NALU_SRL;
                                end

                                7'b0100000: begin
                                    uop.alu_op = NALU_SRA;
                                end

                                7'b0100100: begin
                                    uop.alu_op = NALU_BEXT;
                                end

                                7'b0110000: begin
                                    uop.alu_op = NALU_ROR;
                                end

                                7'b0010100: begin
                                    if (rs2 == 5'b00111) begin
                                        uop.alu_op = NALU_ORC_B;
                                    end
                                    else begin
                                        uop.illegal = 1'b1;
                                    end
                                end

                                7'b0110100: begin
                                    if (rs2 == 5'b11000) begin
                                        uop.alu_op = NALU_REV8;
                                    end
                                    else if (rs2 == 5'b00111) begin
                                        uop.alu_op = NALU_BREV8;
                                    end
                                    else begin
                                        uop.illegal = 1'b1;
                                    end
                                end

                                7'b0000100: begin // UNZIP (Zbkb, RV32)
                                    if (rs2 == 5'b01111) begin
                                        uop.alu_op = NALU_UNZIP;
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

                RTYPE: begin
                    uop.rs1_en = 1'b1;
                    uop.rs2_en = 1'b1;
                    uop.rd_en  = 1'b1;
                    case (funct7)
                        7'b0000000: begin
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b000: begin
                                    uop.alu_op = NALU_ADD;
                                end

                                3'b001: begin
                                    uop.alu_op = NALU_SLL;
                                end

                                3'b010: begin
                                    uop.alu_op = NALU_SLT;
                                end

                                3'b011: begin
                                    uop.alu_op = NALU_SLTU;
                                end

                                3'b100: begin
                                    uop.alu_op = NALU_XOR;
                                end

                                3'b101: begin
                                    uop.alu_op = NALU_SRL;
                                end

                                3'b110: begin
                                    uop.alu_op = NALU_OR;
                                end

                                3'b111: begin
                                    uop.alu_op = NALU_AND;
                                end
                            endcase
                        end

                        7'b0100000: begin
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b000: begin
                                    uop.alu_op = NALU_SUB;
                                end

                                3'b100: begin
                                    uop.alu_op = NALU_XNOR;
                                end

                                3'b101: begin
                                    uop.alu_op = NALU_SRA;
                                end

                                3'b110: begin
                                    uop.alu_op = NALU_ORN;
                                end

                                3'b111: begin
                                    uop.alu_op = NALU_ANDN;
                                end

                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end

                        7'b0000001: begin // M extension
                            if (!funct3[2]) begin
                                uop.fu     = FU_MUL;
                                uop.mul_op = nova_mul_op_t'(funct3[1:0]);
                            end
                            else begin
                                uop.fu     = FU_DIV;
                                uop.div_op = nova_div_op_t'(funct3[1:0]);
                            end
                        end

                        7'b0000101: begin // Zbb MIN/MAX + Zbc CLMUL
                            case (funct3)
                                3'b001: begin
                                    uop.fu       = FU_CLMUL;
                                    uop.clmul_op = NCLMUL_LOW;
                                end

                                3'b010: begin
                                    uop.fu       = FU_CLMUL;
                                    uop.clmul_op = NCLMUL_REV;
                                end

                                3'b011: begin
                                    uop.fu       = FU_CLMUL;
                                    uop.clmul_op = NCLMUL_HIGH;
                                end

                                3'b100: begin
                                    uop.fu     = FU_ALU;
                                    uop.alu_op = NALU_MIN;
                                end

                                3'b101: begin
                                    uop.fu     = FU_ALU;
                                    uop.alu_op = NALU_MINU;
                                end

                                3'b110: begin
                                    uop.fu     = FU_ALU;
                                    uop.alu_op = NALU_MAX;
                                end

                                3'b111: begin
                                    uop.fu     = FU_ALU;
                                    uop.alu_op = NALU_MAXU;
                                end

                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end

                        7'b0010000: begin // Zba SH1ADD/SH2ADD/SH3ADD
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b010: begin
                                    uop.alu_op = NALU_SH1ADD;
                                end

                                3'b100: begin
                                    uop.alu_op = NALU_SH2ADD;
                                end

                                3'b110: begin
                                    uop.alu_op = NALU_SH3ADD;
                                end

                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end

                        7'b0000100: begin // Zbb ZEXT.H / Zbkb PACK & PACKH (RV32)
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b100) begin
                                // On RV32, PACK with rs2==x0 is identical to ZEXT.H!
                                uop.alu_op = NALU_PACK;
                            end
                            else if (funct3 == 3'b111) begin
                                uop.alu_op = NALU_PACKH;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0110000: begin // Zbb/Zbkb ROL/ROR
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b001) begin
                                uop.alu_op = NALU_ROL;
                            end
                            else if (funct3 == 3'b101) begin
                                uop.alu_op = NALU_ROR;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0010100: begin // Zbs BSET
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b001) begin
                                uop.alu_op = NALU_BSET;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0100100: begin // Zbs BCLR / BEXT
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b001) begin
                                uop.alu_op = NALU_BCLR;
                            end
                            else if (funct3 == 3'b101) begin
                                uop.alu_op = NALU_BEXT;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0110100: begin // Zbs BINV
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b001) begin
                                uop.alu_op = NALU_BINV;
                            end
                            else begin
                                uop.illegal = 1'b1;
                            end
                        end

                        7'b0000111: begin // Zicond CZERO.EQZ / CZERO.NEZ
                            uop.fu = FU_ALU;
                            if (funct3 == 3'b101) begin
                                uop.alu_op = NALU_CZERO_EQ;
                            end
                            else if (funct3 == 3'b111) begin
                                uop.alu_op = NALU_CZERO_NE;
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

                AMO: begin
                    if (funct3 != 3'b010) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fu       = FU_LSU;
                        uop.mem_size = MEM_WORD;
                        uop.rs1_en   = 1'b1;
                        uop.rd_en    = 1'b1;
                        case (funct5)
                            5'b00010: begin // LR.W
                                if (rs2 != 5'd0) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.amo_op   = NAMO_LR;
                                    uop.mem_load = 1'b1;
                                end
                            end

                            5'b00011: begin // SC.W
                                uop.amo_op    = NAMO_SC;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b00001: begin
                                uop.amo_op    = NAMO_SWAP;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b00000: begin
                                uop.amo_op    = NAMO_ADD;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b00100: begin
                                uop.amo_op    = NAMO_XOR;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b01100: begin
                                uop.amo_op    = NAMO_AND;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b01000: begin
                                uop.amo_op    = NAMO_OR;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b10000: begin
                                uop.amo_op    = NAMO_MIN;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b10100: begin
                                uop.amo_op    = NAMO_MAX;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b11000: begin
                                uop.amo_op    = NAMO_MINU;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            5'b11100: begin
                                uop.amo_op    = NAMO_MAXU;
                                uop.mem_load  = 1'b1;
                                uop.mem_store = 1'b1;
                                uop.rs2_en    = 1'b1;
                            end

                            default: begin
                                uop.illegal = 1'b1;
                            end
                        endcase
                    end
                end

                OP_FMADD, OP_FMSUB, OP_FNMSUB, OP_FNMADD: begin
                    uop.fu         = FU_FPU;
                    uop.is_fp_inst = 1'b1;
                    uop.rs1_en     = 1'b1;
                    uop.rs2_en     = 1'b1;
                    uop.rs3_en     = 1'b1;
                    uop.rs1_fp     = 1'b1;
                    uop.rs2_fp     = 1'b1;
                    uop.rd_en      = 1'b1;
                    uop.rd_fp      = 1'b1;
                    if (!fs_enabled || !rm_valid || !(fmt inside {2'b00, 2'b01})) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fp_double = fmt[0];
                        case (opcode)
                            OP_FMADD: begin
                                uop.fpu_op = NFPU_FMADD;
                            end

                            OP_FMSUB: begin
                                uop.fpu_op = NFPU_FMSUB;
                            end

                            OP_FNMSUB: begin
                                uop.fpu_op = NFPU_FNMSUB;
                            end

                            default: begin
                                uop.fpu_op = NFPU_FNMADD;
                            end
                        endcase
                    end
                end

                OP_OP_FP: begin
                    uop.fu         = FU_FPU;
                    uop.is_fp_inst = 1'b1;
                    if (!fs_enabled || !(fmt inside {2'b00, 2'b01})) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fp_double = fmt[0];
                        case (funct5)
                            5'b00000: begin // FADD
                                if (!rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fpu_op = NFPU_FADD;
                                    uop.rs1_en = 1'b1;
                                    uop.rs2_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rs2_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
                                end
                            end

                            5'b00001: begin // FSUB
                                if (!rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fpu_op = NFPU_FSUB;
                                    uop.rs1_en = 1'b1;
                                    uop.rs2_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rs2_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
                                end
                            end

                            5'b00010: begin // FMUL
                                if (!rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fpu_op = NFPU_FMUL;
                                    uop.rs1_en = 1'b1;
                                    uop.rs2_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rs2_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
                                end
                            end

                            5'b00011: begin // FDIV
                                if (!rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fpu_op = NFPU_FDIV;
                                    uop.rs1_en = 1'b1;
                                    uop.rs2_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rs2_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
                                end
                            end

                            5'b01011: begin // FSQRT
                                if (!rm_valid || rs2 != 5'd0) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fpu_op = NFPU_FSQRT;
                                    uop.rs1_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
                                end
                            end

                            5'b00100: begin // FSGNJ / FSGNJN / FSGNJX
                                uop.rs1_en = 1'b1;
                                uop.rs2_en = 1'b1;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_en  = 1'b1;
                                uop.rd_fp  = 1'b1;
                                case (funct3)
                                    3'b000: begin
                                        uop.fpu_op = NFPU_FSGNJ;
                                    end

                                    3'b001: begin
                                        uop.fpu_op = NFPU_FSGNJN;
                                    end

                                    3'b010: begin
                                        uop.fpu_op = NFPU_FSGNJX;
                                    end

                                    default: begin
                                        uop.illegal = 1'b1;
                                    end
                                endcase
                            end

                            5'b00101: begin // FMIN / FMAX
                                uop.rs1_en = 1'b1;
                                uop.rs2_en = 1'b1;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_en  = 1'b1;
                                uop.rd_fp  = 1'b1;
                                if (funct3 == 3'b000) begin
                                    uop.fpu_op = NFPU_FMIN;
                                end
                                else if (funct3 == 3'b001) begin
                                    uop.fpu_op = NFPU_FMAX;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b01000: begin // FCVT.S.D / FCVT.D.S
                                if (!rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else if (fmt == 2'b00 && rs2 == 5'b00001) begin // FCVT.S.D
                                    uop.fpu_op = NFPU_FCVT_S_D;
                                    uop.rs1_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
                                end
                                else if (fmt == 2'b01 && rs2 == 5'b00000) begin // FCVT.D.S
                                    uop.fpu_op = NFPU_FCVT_D_S;
                                    uop.rs1_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b10100: begin // FEQ / FLT / FLE
                                uop.rs1_en = 1'b1;
                                uop.rs2_en = 1'b1;
                                uop.rs1_fp = 1'b1;
                                uop.rs2_fp = 1'b1;
                                uop.rd_en  = 1'b1;
                                uop.rd_fp  = 1'b0;
                                case (funct3)
                                    3'b000: begin
                                        uop.fpu_op = NFPU_FLE;
                                    end

                                    3'b001: begin
                                        uop.fpu_op = NFPU_FLT;
                                    end

                                    3'b010: begin
                                        uop.fpu_op = NFPU_FEQ;
                                    end

                                    default: begin
                                        uop.illegal = 1'b1;
                                    end
                                endcase
                            end

                            5'b11000: begin // FCVT.W.S/D, FCVT.WU.S/D
                                if (!rm_valid || !(rs2 inside {5'b00000, 5'b00001})) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fpu_op = rs2[0] ? NFPU_FCVT_WU_F : NFPU_FCVT_W_F;
                                    uop.rs1_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b0;
                                end
                            end

                            5'b11010: begin // FCVT.S/D.W, FCVT.S/D.WU
                                if (!rm_valid || !(rs2 inside {5'b00000, 5'b00001})) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fpu_op = rs2[0] ? NFPU_FCVT_F_WU : NFPU_FCVT_F_W;
                                    uop.rs1_en = 1'b1;
                                    uop.rs1_fp = 1'b0;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
                                end
                            end

                            5'b11100: begin // FMV.X.W (fmt=0, f3=0) / FCLASS (f3=1)
                                if (rs2 != 5'd0) begin
                                    uop.illegal = 1'b1;
                                end
                                else if (funct3 == 3'b000 && fmt == 2'b00) begin
                                    uop.fpu_op = NFPU_FMV_X_W;
                                    uop.rs1_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b0;
                                end
                                else if (funct3 == 3'b001) begin
                                    uop.fpu_op = NFPU_FCLASS;
                                    uop.rs1_en = 1'b1;
                                    uop.rs1_fp = 1'b1;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b0;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b11110: begin // FMV.W.X (fmt=0, f3=0)
                                if (rs2 == 5'd0 && funct3 == 3'b000 && fmt == 2'b00) begin
                                    uop.fpu_op = NFPU_FMV_W_X;
                                    uop.rs1_en = 1'b1;
                                    uop.rs1_fp = 1'b0;
                                    uop.rd_en  = 1'b1;
                                    uop.rd_fp  = 1'b1;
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

                OP_MISC_MEM: begin
                    uop.fu = FU_SYSTEM;
                    if (funct3 == 3'b000) begin // FENCE / FENCE.TSO / PAUSE
                        uop.sys_op = NSYS_FENCE;
                    end
                    else if (funct3 == 3'b001 && rs1 == 5'd0 && rd == 5'd0 && instr[31:20] == 12'd0) begin
                        uop.sys_op = NSYS_FENCE_I;
                    end
                    else begin
                        uop.illegal = 1'b1;
                    end
                end

                SYSTEM: begin
                    if (funct3 == 3'b000) begin
                        uop.fu = FU_SYSTEM;
                        case (instr)
                            32'h0000_0073: begin
                                uop.sys_op = NSYS_ECALL;
                            end

                            32'h0010_0073: begin
                                uop.sys_op = NSYS_EBREAK;
                            end

                            32'h3020_0073: begin
                                uop.sys_op = NSYS_MRET;
                            end

                            32'h1050_0073: begin
                                uop.sys_op = NSYS_WFI;
                            end

                            default: begin
                                uop.illegal = 1'b1;
                            end
                        endcase
                    end
                    else if (funct3[1:0] != 2'b00) begin
                        // CSR instructions
                        logic is_write;
                        logic is_readonly;
                        is_write    = (funct3[1:0] == 2'b01) || (rs1 != 5'd0);
                        is_readonly = (csr_addr[11:10] == 2'b11);
                        if (!csr_implemented(csr_addr) || (is_write && is_readonly) ||
                            (csr_is_fp(csr_addr) && !fs_enabled)) begin
                            uop.illegal = 1'b1;
                        end
                        else begin
                            uop.fu         = FU_CSR;
                            uop.csr_op     = nova_csr_op_t'(funct3[1:0]);
                            uop.csr_imm    = funct3[2];
                            uop.is_fp_inst = csr_is_fp(csr_addr);
                            uop.rs1_en     = !funct3[2];
                            uop.rd_en      = 1'b1;
                            uop.imm        = {27'd0, rs1};
                        end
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
endmodule
`endif
