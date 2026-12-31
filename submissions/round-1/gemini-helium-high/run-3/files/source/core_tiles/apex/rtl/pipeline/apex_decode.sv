`include "apex_pkg.vh"

// Combinational RV32IMAFD + Zba + Zbb + Zbs + Zicond + Zicsr + Zifencei decoder.
// Checks mstatus.FS and dynamic frm legality; produces illegal=1 for any
// unknown encoding or disabled FP instruction.
module apex_decode (
    input  logic [31:0]   inst,
    input  logic          fs_enabled,
    input  logic [2:0]    frm_csr,
    output apex_pkg::uop_t uop
);
    import apex_pkg::*;
    import apex_fpu_pkg::*;

    wire [6:0] opcode = inst[6:0];
    wire [4:0] rd     = inst[11:7];
    wire [2:0] funct3 = inst[14:12];
    wire [4:0] rs1    = inst[19:15];
    wire [4:0] rs2    = inst[24:20];
    wire [4:0] rs3    = inst[31:27];
    wire [6:0] funct7 = inst[31:25];
    wire [1:0] fmt    = inst[26:25];
    wire [4:0] funct5 = inst[31:27];

    wire [31:0] imm_i = {{20{inst[31]}}, inst[31:20]};
    wire [31:0] imm_s = {{20{inst[31]}}, inst[31:25], inst[11:7]};
    wire [31:0] imm_b = {{19{inst[31]}}, inst[31], inst[7], inst[30:25], inst[11:8], 1'b0};
    wire [31:0] imm_u = {inst[31:12], 12'd0};
    wire [31:0] imm_j = {{11{inst[31]}}, inst[31], inst[19:12], inst[20], inst[30:21], 1'b0};

    // Resolve rounding mode and check legality (5, 6 illegal; 7 uses frm_csr which must be <= 4)
    wire [2:0] rm_resolved = (funct3 == RM_DYN) ? frm_csr : funct3;
    wire       rm_legal    = (rm_resolved <= 3'd4);

    always_comb begin
        uop = '0;
        uop.valid   = 1'b1;
        uop.illegal = 1'b1;
        uop.raw     = inst;
        uop.rs1     = rs1;
        uop.rs2     = rs2;
        uop.rs3     = rs3;
        uop.rd      = rd;
        uop.fpu_rm  = rm_resolved;
        uop.csr_addr = inst[31:20];

        if (inst[1:0] != 2'b11) begin
            uop.illegal = 1'b1;
        end
        else begin
            case (opcode)
                OP_LUI: begin
                    uop.illegal   = 1'b0;
                    uop.unit      = UNIT_ALU;
                    uop.alu_op    = ALU_PASS_B;
                    uop.use_imm_b = 1'b1;
                    uop.imm       = imm_u;
                    uop.writes_rd = 1'b1;
                end

                OP_AUIPC: begin
                    uop.illegal   = 1'b0;
                    uop.unit      = UNIT_ALU;
                    uop.alu_op    = ALU_ADD;
                    uop.use_pc_a  = 1'b1;
                    uop.use_imm_b = 1'b1;
                    uop.imm       = imm_u;
                    uop.writes_rd = 1'b1;
                end

                OP_JAL: begin
                    uop.illegal   = 1'b0;
                    uop.unit      = UNIT_BR;
                    uop.br_op     = BR_JAL;
                    uop.imm       = imm_j;
                    uop.writes_rd = 1'b1;
                end

                OP_JALR: begin
                    if (funct3 == 3'b000) begin
                        uop.illegal   = 1'b0;
                        uop.unit      = UNIT_BR;
                        uop.br_op     = BR_JAL;
                        uop.is_jalr   = 1'b1;
                        uop.uses_rs1  = 1'b1;
                        uop.imm       = imm_i;
                        uop.writes_rd = 1'b1;
                    end
                end

                OP_BRANCH: begin
                    uop.unit     = UNIT_BR;
                    uop.uses_rs1 = 1'b1;
                    uop.uses_rs2 = 1'b1;
                    uop.imm      = imm_b;
                    case (funct3)
                        3'b000: begin uop.illegal = 1'b0; uop.br_op = BR_EQ;  end
                        3'b001: begin uop.illegal = 1'b0; uop.br_op = BR_NE;  end
                        3'b100: begin uop.illegal = 1'b0; uop.br_op = BR_LT;  end
                        3'b101: begin uop.illegal = 1'b0; uop.br_op = BR_GE;  end
                        3'b110: begin uop.illegal = 1'b0; uop.br_op = BR_LTU; end
                        3'b111: begin uop.illegal = 1'b0; uop.br_op = BR_GEU; end
                        default: uop.illegal = 1'b1;
                    endcase
                end

                OP_LOAD: begin
                    uop.unit      = UNIT_LOAD;
                    uop.uses_rs1  = 1'b1;
                    uop.use_imm_b = 1'b1;
                    uop.imm       = imm_i;
                    uop.writes_rd = 1'b1;
                    case (funct3)
                        3'b000: begin uop.illegal = 1'b0; uop.mem_size = MEM_BYTE;  end
                        3'b001: begin uop.illegal = 1'b0; uop.mem_size = MEM_HALF;  end
                        3'b010: begin uop.illegal = 1'b0; uop.mem_size = MEM_WORD;  end
                        3'b100: begin uop.illegal = 1'b0; uop.mem_size = MEM_UBYTE; end
                        3'b101: begin uop.illegal = 1'b0; uop.mem_size = MEM_UHALF; end
                        default: uop.illegal = 1'b1;
                    endcase
                end

                OP_STORE: begin
                    uop.unit      = UNIT_STR;
                    uop.uses_rs1  = 1'b1;
                    uop.uses_rs2  = 1'b1;
                    uop.use_imm_b = 1'b1;
                    uop.imm       = imm_s;
                    case (funct3)
                        3'b000: begin uop.illegal = 1'b0; uop.mem_size = MEM_BYTE; end
                        3'b001: begin uop.illegal = 1'b0; uop.mem_size = MEM_HALF; end
                        3'b010: begin uop.illegal = 1'b0; uop.mem_size = MEM_WORD; end
                        default: uop.illegal = 1'b1;
                    endcase
                end

                OP_LOAD_FP: begin
                    if (fs_enabled && (funct3 == 3'b010 || funct3 == 3'b011)) begin
                        uop.illegal       = 1'b0;
                        uop.unit          = UNIT_LOAD;
                        uop.mem_fp        = 1'b1;
                        uop.mem_size      = (funct3 == 3'b011) ? MEM_DOUBLE : MEM_WORD;
                        uop.fpu_double    = (funct3 == 3'b011);
                        uop.uses_rs1      = 1'b1;
                        uop.use_imm_b     = 1'b1;
                        uop.imm           = imm_i;
                        uop.fpu_writes_fd = 1'b1;
                    end
                end

                OP_STORE_FP: begin
                    if (fs_enabled && (funct3 == 3'b010 || funct3 == 3'b011)) begin
                        uop.illegal      = 1'b0;
                        uop.unit         = UNIT_STR;
                        uop.mem_fp       = 1'b1;
                        uop.mem_size     = (funct3 == 3'b011) ? MEM_DOUBLE : MEM_WORD;
                        uop.fpu_double   = (funct3 == 3'b011);
                        uop.uses_rs1     = 1'b1;
                        uop.fpu_uses_fs2 = 1'b1;
                        uop.use_imm_b    = 1'b1;
                        uop.imm          = imm_s;
                    end
                end

                OP_OP_IMM: begin
                    uop.unit      = UNIT_ALU;
                    uop.uses_rs1  = 1'b1;
                    uop.use_imm_b = 1'b1;
                    uop.imm       = imm_i;
                    uop.writes_rd = 1'b1;
                    case (funct3)
                        3'b000: begin uop.illegal = 1'b0; uop.alu_op = ALU_ADD;  end
                        3'b010: begin uop.illegal = 1'b0; uop.alu_op = ALU_SLT;  end
                        3'b011: begin uop.illegal = 1'b0; uop.alu_op = ALU_SLTU; end
                        3'b100: begin uop.illegal = 1'b0; uop.alu_op = ALU_XOR;  end
                        3'b110: begin uop.illegal = 1'b0; uop.alu_op = ALU_OR;   end
                        3'b111: begin uop.illegal = 1'b0; uop.alu_op = ALU_AND;  end
                        3'b001: begin
                            uop.imm = {27'd0, rs2};
                            if (funct7 == 7'b0000000) begin uop.illegal = 1'b0; uop.alu_op = ALU_SLL;  end
                            else if (funct7 == 7'b0010100) begin uop.illegal = 1'b0; uop.alu_op = ALU_BSET; end // bseti
                            else if (funct7 == 7'b0100100) begin uop.illegal = 1'b0; uop.alu_op = ALU_BCLR; end // bclri
                            else if (funct7 == 7'b0110100) begin uop.illegal = 1'b0; uop.alu_op = ALU_BINV; end // binvi
                            else if (funct7 == 7'b0110000) begin
                                case (rs2)
                                    5'b00000: begin uop.illegal = 1'b0; uop.alu_op = ALU_CLZ;    end
                                    5'b00001: begin uop.illegal = 1'b0; uop.alu_op = ALU_CTZ;    end
                                    5'b00010: begin uop.illegal = 1'b0; uop.alu_op = ALU_CPOP;   end
                                    5'b00100: begin uop.illegal = 1'b0; uop.alu_op = ALU_SEXT_B; end
                                    5'b00101: begin uop.illegal = 1'b0; uop.alu_op = ALU_SEXT_H; end
                                    default: uop.illegal = 1'b1;
                                endcase
                            end
                        end
                        3'b101: begin
                            uop.imm = {27'd0, rs2};
                            if (funct7 == 7'b0000000) begin uop.illegal = 1'b0; uop.alu_op = ALU_SRL;  end
                            else if (funct7 == 7'b0100000) begin uop.illegal = 1'b0; uop.alu_op = ALU_SRA;  end
                            else if (funct7 == 7'b0110000) begin uop.illegal = 1'b0; uop.alu_op = ALU_ROR;  end // rori
                            else if (funct7 == 7'b0100100) begin uop.illegal = 1'b0; uop.alu_op = ALU_BEXT; end // bexti
                            else if (inst[31:20] == 12'h287) begin uop.illegal = 1'b0; uop.alu_op = ALU_ORC_B; end
                            else if (inst[31:20] == 12'h698) begin uop.illegal = 1'b0; uop.alu_op = ALU_REV8;  end
                        end
                        default: uop.illegal = 1'b1;
                    endcase
                end

                OP_OP: begin
                    uop.uses_rs1  = 1'b1;
                    uop.uses_rs2  = 1'b1;
                    uop.writes_rd = 1'b1;
                    uop.unit      = UNIT_ALU;
                    case (funct7)
                        7'b0000000: begin
                            case (funct3)
                                3'b000: begin uop.illegal = 1'b0; uop.alu_op = ALU_ADD;  end
                                3'b001: begin uop.illegal = 1'b0; uop.alu_op = ALU_SLL;  end
                                3'b010: begin uop.illegal = 1'b0; uop.alu_op = ALU_SLT;  end
                                3'b011: begin uop.illegal = 1'b0; uop.alu_op = ALU_SLTU; end
                                3'b100: begin uop.illegal = 1'b0; uop.alu_op = ALU_XOR;  end
                                3'b101: begin uop.illegal = 1'b0; uop.alu_op = ALU_SRL;  end
                                3'b110: begin uop.illegal = 1'b0; uop.alu_op = ALU_OR;   end
                                3'b111: begin uop.illegal = 1'b0; uop.alu_op = ALU_AND;  end
                            endcase
                        end
                        7'b0100000: begin
                            case (funct3)
                                3'b000: begin uop.illegal = 1'b0; uop.alu_op = ALU_SUB;  end
                                3'b100: begin uop.illegal = 1'b0; uop.alu_op = ALU_XNOR; end
                                3'b101: begin uop.illegal = 1'b0; uop.alu_op = ALU_SRA;  end
                                3'b110: begin uop.illegal = 1'b0; uop.alu_op = ALU_ORN;  end
                                3'b111: begin uop.illegal = 1'b0; uop.alu_op = ALU_ANDN; end
                                default: uop.illegal = 1'b1;
                            endcase
                        end
                        7'b0000001: begin
                            // M extension
                            case (funct3)
                                3'b000: begin uop.illegal = 1'b0; uop.unit = UNIT_MUL; uop.mul_op = MUL_MUL;    end
                                3'b001: begin uop.illegal = 1'b0; uop.unit = UNIT_MUL; uop.mul_op = MUL_MULH;   end
                                3'b010: begin uop.illegal = 1'b0; uop.unit = UNIT_MUL; uop.mul_op = MUL_MULHSU; end
                                3'b011: begin uop.illegal = 1'b0; uop.unit = UNIT_MUL; uop.mul_op = MUL_MULHU;  end
                                3'b100: begin uop.illegal = 1'b0; uop.unit = UNIT_DIV; uop.div_op = DIV_DIV;    end
                                3'b101: begin uop.illegal = 1'b0; uop.unit = UNIT_DIV; uop.div_op = DIV_DIVU;   end
                                3'b110: begin uop.illegal = 1'b0; uop.unit = UNIT_DIV; uop.div_op = DIV_REM;    end
                                3'b111: begin uop.illegal = 1'b0; uop.unit = UNIT_DIV; uop.div_op = DIV_REMU;   end
                            endcase
                        end
                        7'b0010000: begin
                            // Zba
                            case (funct3)
                                3'b010: begin uop.illegal = 1'b0; uop.alu_op = ALU_SH1ADD; end
                                3'b100: begin uop.illegal = 1'b0; uop.alu_op = ALU_SH2ADD; end
                                3'b110: begin uop.illegal = 1'b0; uop.alu_op = ALU_SH3ADD; end
                                default: uop.illegal = 1'b1;
                            endcase
                        end
                        7'b0000100: begin
                            // zext.h (RV32: rs2 == 0, funct3 == 100)
                            if (funct3 == 3'b100 && rs2 == 5'd0) begin
                                uop.illegal  = 1'b0;
                                uop.uses_rs2 = 1'b0;
                                uop.alu_op   = ALU_ZEXT_H;
                            end
                        end
                        7'b0000101: begin
                            // Zbb min/max
                            case (funct3)
                                3'b100: begin uop.illegal = 1'b0; uop.alu_op = ALU_MIN;  end
                                3'b101: begin uop.illegal = 1'b0; uop.alu_op = ALU_MINU; end
                                3'b110: begin uop.illegal = 1'b0; uop.alu_op = ALU_MAX;  end
                                3'b111: begin uop.illegal = 1'b0; uop.alu_op = ALU_MAXU; end
                                default: uop.illegal = 1'b1;
                            endcase
                        end
                        7'b0000111: begin
                            // Zicond
                            case (funct3)
                                3'b101: begin uop.illegal = 1'b0; uop.alu_op = ALU_CZERO_EQZ; end
                                3'b111: begin uop.illegal = 1'b0; uop.alu_op = ALU_CZERO_NEZ; end
                                default: uop.illegal = 1'b1;
                            endcase
                        end
                        7'b0110000: begin
                            case (funct3)
                                3'b001: begin uop.illegal = 1'b0; uop.alu_op = ALU_ROL; end
                                3'b101: begin uop.illegal = 1'b0; uop.alu_op = ALU_ROR; end
                                default: uop.illegal = 1'b1;
                            endcase
                        end
                        7'b0010100: begin
                            if (funct3 == 3'b001) begin uop.illegal = 1'b0; uop.alu_op = ALU_BSET; end
                        end
                        7'b0100100: begin
                            if (funct3 == 3'b001) begin uop.illegal = 1'b0; uop.alu_op = ALU_BCLR; end
                            else if (funct3 == 3'b101) begin uop.illegal = 1'b0; uop.alu_op = ALU_BEXT; end
                        end
                        7'b0110100: begin
                            if (funct3 == 3'b001) begin uop.illegal = 1'b0; uop.alu_op = ALU_BINV; end
                        end
                        default: uop.illegal = 1'b1;
                    endcase
                end

                OP_AMO: begin
                    if (funct3 == 3'b010) begin
                        uop.unit      = UNIT_AMO;
                        uop.mem_size  = MEM_WORD;
                        uop.uses_rs1  = 1'b1;
                        uop.writes_rd = 1'b1;
                        case (funct5)
                            5'b00010: begin
                                if (rs2 == 5'd0) begin uop.illegal = 1'b0; uop.amo_op = AMO_LR; end
                            end
                            5'b00011: begin uop.illegal = 1'b0; uop.amo_op = AMO_SC;   uop.uses_rs2 = 1'b1; end
                            5'b00001: begin uop.illegal = 1'b0; uop.amo_op = AMO_SWAP; uop.uses_rs2 = 1'b1; end
                            5'b00000: begin uop.illegal = 1'b0; uop.amo_op = AMO_ADD;  uop.uses_rs2 = 1'b1; end
                            5'b00100: begin uop.illegal = 1'b0; uop.amo_op = AMO_XOR;  uop.uses_rs2 = 1'b1; end
                            5'b01100: begin uop.illegal = 1'b0; uop.amo_op = AMO_AND;  uop.uses_rs2 = 1'b1; end
                            5'b01000: begin uop.illegal = 1'b0; uop.amo_op = AMO_OR;   uop.uses_rs2 = 1'b1; end
                            5'b10000: begin uop.illegal = 1'b0; uop.amo_op = AMO_MIN;  uop.uses_rs2 = 1'b1; end
                            5'b10100: begin uop.illegal = 1'b0; uop.amo_op = AMO_MAX;  uop.uses_rs2 = 1'b1; end
                            5'b11000: begin uop.illegal = 1'b0; uop.amo_op = AMO_MINU; uop.uses_rs2 = 1'b1; end
                            5'b11100: begin uop.illegal = 1'b0; uop.amo_op = AMO_MAXU; uop.uses_rs2 = 1'b1; end
                            default: uop.illegal = 1'b1;
                        endcase
                    end
                end

                OP_MISC_MEM: begin
                    case (funct3)
                        3'b000: begin uop.illegal = 1'b0; uop.unit = UNIT_SYS; uop.sys_op = SYS_FENCE;  end
                        3'b001: begin uop.illegal = 1'b0; uop.unit = UNIT_SYS; uop.sys_op = SYS_FENCEI; end
                        default: uop.illegal = 1'b1;
                    endcase
                end

                OP_SYSTEM: begin
                    uop.unit = UNIT_SYS;
                    if (funct3 == 3'b000) begin
                        if (inst[31:7] == 25'd0) begin uop.illegal = 1'b0; uop.sys_op = SYS_ECALL;  end
                        else if (inst == 32'h0010_0073) begin uop.illegal = 1'b0; uop.sys_op = SYS_EBREAK; end
                        else if (inst == 32'h3020_0073) begin uop.illegal = 1'b0; uop.sys_op = SYS_MRET;   end
                        else if (inst == 32'h1050_0073) begin uop.illegal = 1'b0; uop.sys_op = SYS_WFI;    end
                    end
                    else if (funct3 inside {3'b001, 3'b010, 3'b011, 3'b101, 3'b110, 3'b111}) begin
                        uop.illegal   = 1'b0;
                        uop.sys_op    = SYS_CSR;
                        uop.writes_rd = 1'b1;
                        uop.csr_imm   = funct3[2];
                        uop.uses_rs1  = !funct3[2];
                        case (funct3[1:0])
                            2'b01: uop.csr_op = CSR_RW;
                            2'b10: uop.csr_op = CSR_RS;
                            2'b11: uop.csr_op = CSR_RC;
                            default: uop.illegal = 1'b1;
                        endcase
                    end
                end

                OP_MADD, OP_MSUB, OP_NMSUB, OP_NMADD: begin
                    if (fs_enabled && (fmt == 2'b00 || fmt == 2'b01) && rm_legal) begin
                        uop.illegal       = 1'b0;
                        uop.unit          = UNIT_FPU;
                        uop.fpu_double    = fmt[0];
                        uop.fpu_uses_fs1  = 1'b1;
                        uop.fpu_uses_fs2  = 1'b1;
                        uop.fpu_uses_fs3  = 1'b1;
                        uop.fpu_writes_fd = 1'b1;
                        case (opcode)
                            OP_MADD:  uop.fpu_op = FOP_FMADD;
                            OP_MSUB:  uop.fpu_op = FOP_FMSUB;
                            OP_NMSUB: uop.fpu_op = FOP_FNMSUB;
                            OP_NMADD: uop.fpu_op = FOP_FNMADD;
                            default:  uop.fpu_op = FOP_NONE;
                        endcase
                    end
                end

                OP_OP_FP: begin
                    if (fs_enabled && (fmt == 2'b00 || fmt == 2'b01)) begin
                        uop.unit       = UNIT_FPU;
                        uop.fpu_double = fmt[0];
                        case (funct5)
                            5'b00000: if (rm_legal) begin
                                uop.illegal = 1'b0; uop.fpu_op = FOP_FADD;
                                uop.fpu_uses_fs1 = 1'b1; uop.fpu_uses_fs2 = 1'b1; uop.fpu_writes_fd = 1'b1;
                            end
                            5'b00001: if (rm_legal) begin
                                uop.illegal = 1'b0; uop.fpu_op = FOP_FSUB;
                                uop.fpu_uses_fs1 = 1'b1; uop.fpu_uses_fs2 = 1'b1; uop.fpu_writes_fd = 1'b1;
                            end
                            5'b00010: if (rm_legal) begin
                                uop.illegal = 1'b0; uop.fpu_op = FOP_FMUL;
                                uop.fpu_uses_fs1 = 1'b1; uop.fpu_uses_fs2 = 1'b1; uop.fpu_writes_fd = 1'b1;
                            end
                            5'b00011: if (rm_legal) begin
                                uop.illegal = 1'b0; uop.fpu_op = FOP_FDIV;
                                uop.fpu_uses_fs1 = 1'b1; uop.fpu_uses_fs2 = 1'b1; uop.fpu_writes_fd = 1'b1;
                            end
                            5'b01011: if (rm_legal && rs2 == 5'd0) begin
                                uop.illegal = 1'b0; uop.fpu_op = FOP_FSQRT;
                                uop.fpu_uses_fs1 = 1'b1; uop.fpu_writes_fd = 1'b1;
                            end
                            5'b00100: begin
                                uop.fpu_uses_fs1 = 1'b1; uop.fpu_uses_fs2 = 1'b1; uop.fpu_writes_fd = 1'b1;
                                case (funct3)
                                    3'b000: begin uop.illegal = 1'b0; uop.fpu_op = FOP_FSGNJ;  end
                                    3'b001: begin uop.illegal = 1'b0; uop.fpu_op = FOP_FSGNJN; end
                                    3'b010: begin uop.illegal = 1'b0; uop.fpu_op = FOP_FSGNJX; end
                                    default: uop.illegal = 1'b1;
                                endcase
                            end
                            5'b00101: begin
                                uop.fpu_uses_fs1 = 1'b1; uop.fpu_uses_fs2 = 1'b1; uop.fpu_writes_fd = 1'b1;
                                case (funct3)
                                    3'b000: begin uop.illegal = 1'b0; uop.fpu_op = FOP_FMIN; end
                                    3'b001: begin uop.illegal = 1'b0; uop.fpu_op = FOP_FMAX; end
                                    default: uop.illegal = 1'b1;
                                endcase
                            end
                            5'b01000: if (rm_legal) begin
                                // fcvt.s.d (fmt=0, rs2=1) or fcvt.d.s (fmt=1, rs2=0)
                                if (fmt == 2'b00 && rs2 == 5'd1) begin
                                    uop.illegal = 1'b0; uop.fpu_op = FOP_FCVT_S_D;
                                    uop.fpu_uses_fs1 = 1'b1; uop.fpu_writes_fd = 1'b1;
                                end
                                else if (fmt == 2'b01 && rs2 == 5'd0) begin
                                    uop.illegal = 1'b0; uop.fpu_op = FOP_FCVT_D_S;
                                    uop.fpu_uses_fs1 = 1'b1; uop.fpu_writes_fd = 1'b1;
                                end
                            end
                            5'b10100: begin
                                uop.fpu_uses_fs1 = 1'b1; uop.fpu_uses_fs2 = 1'b1;
                                uop.fpu_writes_rd = 1'b1; uop.writes_rd = 1'b1;
                                case (funct3)
                                    3'b010: begin uop.illegal = 1'b0; uop.fpu_op = FOP_FEQ; end
                                    3'b001: begin uop.illegal = 1'b0; uop.fpu_op = FOP_FLT; end
                                    3'b000: begin uop.illegal = 1'b0; uop.fpu_op = FOP_FLE; end
                                    default: uop.illegal = 1'b1;
                                endcase
                            end
                            5'b11000: if (rm_legal && (rs2 == 5'd0 || rs2 == 5'd1)) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op  = rs2[0] ? FOP_FCVT_WU_F : FOP_FCVT_W_F;
                                uop.fpu_uses_fs1 = 1'b1;
                                uop.fpu_writes_rd = 1'b1; uop.writes_rd = 1'b1;
                            end
                            5'b11010: if (rm_legal && (rs2 == 5'd0 || rs2 == 5'd1)) begin
                                uop.illegal = 1'b0;
                                uop.fpu_op  = rs2[0] ? FOP_FCVT_F_WU : FOP_FCVT_F_W;
                                uop.uses_rs1 = 1'b1;
                                uop.fpu_writes_fd = 1'b1;
                            end
                            5'b11100: if (rs2 == 5'd0) begin
                                uop.fpu_uses_fs1 = 1'b1;
                                uop.fpu_writes_rd = 1'b1; uop.writes_rd = 1'b1;
                                if (fmt == 2'b00 && funct3 == 3'b000) begin
                                    uop.illegal = 1'b0; uop.fpu_op = FOP_FMV_X_W;
                                end
                                else if (funct3 == 3'b001) begin
                                    uop.illegal = 1'b0; uop.fpu_op = FOP_FCLASS;
                                end
                            end
                            5'b11110: if (fmt == 2'b00 && rs2 == 5'd0 && funct3 == 3'b000) begin
                                uop.illegal = 1'b0; uop.fpu_op = FOP_FMV_W_X;
                                uop.uses_rs1 = 1'b1;
                                uop.fpu_writes_fd = 1'b1;
                            end
                            default: uop.illegal = 1'b1;
                        endcase
                    end
                end

                default: uop.illegal = 1'b1;
            endcase
        end
    end
endmodule
