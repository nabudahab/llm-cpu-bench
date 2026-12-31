`ifndef APEX_DECODE_SV
`define APEX_DECODE_SV
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Combinational decoder for canonical 32-bit RV32I + M + A + Zba/Zbb/Zbc/Zbs + Zicond + Zicsr + Zifencei.
module apex_decode (
    input  logic [31:0]                inst,
    input  logic                       is_comp,
    input  logic                       comp_illegal,
    output core_uarch_pkg::apex_ctrl_t ctrl,
    output logic [31:0]                imm
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic [6:0]  opcode;
    logic [2:0]  funct3;
    logic [6:0]  funct7;
    logic [4:0]  rs1;
    logic [4:0]  rs2;
    logic [4:0]  rd;
    logic [11:0] imm12;
    logic [31:0] imm_i;
    logic [31:0] imm_s;
    logic [31:0] imm_b;
    logic [31:0] imm_u;
    logic [31:0] imm_j;

    assign opcode = inst[6:0];
    assign rd     = inst[11:7];
    assign funct3 = inst[14:12];
    assign rs1    = inst[19:15];
    assign rs2    = inst[24:20];
    assign funct7 = inst[31:25];
    assign imm12  = inst[31:20];

    assign imm_i = {{20{inst[31]}}, inst[31:20]};
    assign imm_s = {{20{inst[31]}}, inst[31:25], inst[11:7]};
    assign imm_b = {{19{inst[31]}}, inst[31], inst[7], inst[30:25], inst[11:8], 1'b0};
    assign imm_u = {inst[31:12], 12'd0};
    assign imm_j = {{11{inst[31]}}, inst[31], inst[19:12], inst[20], inst[30:21], 1'b0};

    always_comb begin
        ctrl          = '0;
        ctrl.fu       = FU_ALU;
        ctrl.alu_op   = ALU_ADD;
        ctrl.mdu_op   = MDU_MUL;
        ctrl.amo_op   = AMO_NONE;
        ctrl.wb_sel   = WB_ALU;
        ctrl.br_type  = BR_NONE;
        ctrl.sys_op   = SYS_NONE;
        ctrl.funct3   = funct3;
        ctrl.rs1      = rs1;
        ctrl.rs2      = rs2;
        ctrl.rs3      = inst[31:27];
        ctrl.rd       = rd;
        ctrl.is_comp  = is_comp;
        ctrl.illegal  = comp_illegal;
        imm           = imm_i;

        if (!comp_illegal) begin
            case (opcode)
                // LUI
                7'b0110111: begin
                    ctrl.fu      = FU_ALU;
                    ctrl.alu_op  = ALU_PASS_B;
                    ctrl.op_b_imm = 1'b1;
                    ctrl.rd_wen  = (rd != 5'd0);
                    imm          = imm_u;
                end

                // AUIPC
                7'b0010111: begin
                    ctrl.fu      = FU_ALU;
                    ctrl.alu_op  = ALU_ADD;
                    ctrl.op_a_pc = 1'b1;
                    ctrl.op_b_imm = 1'b1;
                    ctrl.rd_wen  = (rd != 5'd0);
                    imm          = imm_u;
                end

                // JAL
                7'b1101111: begin
                    ctrl.fu      = FU_BRANCH;
                    ctrl.br_type = BR_JAL;
                    ctrl.wb_sel  = WB_PC;
                    ctrl.rd_wen  = (rd != 5'd0);
                    imm          = imm_j;
                end

                // JALR
                7'b1100111: begin
                    if (funct3 == 3'b000) begin
                        ctrl.fu       = FU_BRANCH;
                        ctrl.br_type  = BR_JALR;
                        ctrl.wb_sel   = WB_PC;
                        ctrl.uses_rs1 = 1'b1;
                        ctrl.rd_wen   = (rd != 5'd0);
                        imm           = imm_i;
                    end
                    else begin
                        ctrl.illegal = 1'b1;
                    end
                end

                // BRANCH
                7'b1100011: begin
                    if (funct3 == 3'b010 || funct3 == 3'b011) begin
                        ctrl.illegal = 1'b1;
                    end
                    else begin
                        ctrl.fu       = FU_BRANCH;
                        ctrl.br_type  = BR_COND;
                        ctrl.uses_rs1 = 1'b1;
                        ctrl.uses_rs2 = 1'b1;
                        imm           = imm_b;
                    end
                end

                // LOAD
                7'b0000011: begin
                    if (funct3 inside {3'b000, 3'b001, 3'b010, 3'b100, 3'b101}) begin
                        ctrl.fu       = FU_LOAD;
                        ctrl.wb_sel   = WB_MEM;
                        ctrl.uses_rs1 = 1'b1;
                        ctrl.op_b_imm = 1'b1;
                        ctrl.rd_wen   = (rd != 5'd0);
                        imm           = imm_i;
                    end
                    else begin
                        ctrl.illegal = 1'b1;
                    end
                end

                // STORE
                7'b0100011: begin
                    if (funct3 inside {3'b000, 3'b001, 3'b010}) begin
                        ctrl.fu       = FU_STORE;
                        ctrl.uses_rs1 = 1'b1;
                        ctrl.uses_rs2 = 1'b1;
                        ctrl.op_b_imm = 1'b1;
                        imm           = imm_s;
                    end
                    else begin
                        ctrl.illegal = 1'b1;
                    end
                end

                // OP-IMM (I + Zbb + Zbs)
                7'b0010011: begin
                    ctrl.fu       = FU_ALU;
                    ctrl.uses_rs1 = 1'b1;
                    ctrl.op_b_imm = 1'b1;
                    ctrl.rd_wen   = (rd != 5'd0);
                    imm           = imm_i;

                    case (funct3)
                        3'b000: ctrl.alu_op = ALU_ADD;
                        3'b010: ctrl.alu_op = ALU_SLT;
                        3'b011: ctrl.alu_op = ALU_SLTU;
                        3'b100: ctrl.alu_op = ALU_XOR;
                        3'b110: ctrl.alu_op = ALU_OR;
                        3'b111: ctrl.alu_op = ALU_AND;

                        3'b001: begin
                            imm = {27'd0, rs2};
                            if (funct7 == 7'b0000000) begin
                                ctrl.alu_op = ALU_SLL;
                            end
                            else if (ZBS_EXTENSION && funct7 == 7'b0010100) begin
                                ctrl.alu_op = ALU_BSET;
                            end
                            else if (ZBS_EXTENSION && funct7 == 7'b0100100) begin
                                ctrl.alu_op = ALU_BCLR;
                            end
                            else if (ZBS_EXTENSION && funct7 == 7'b0110100) begin
                                ctrl.alu_op = ALU_BINV;
                            end
                            else if (ZBB_EXTENSION && imm12 == 12'b0110000_00000) begin
                                ctrl.alu_op = ALU_CLZ;
                            end
                            else if (ZBB_EXTENSION && imm12 == 12'b0110000_00001) begin
                                ctrl.alu_op = ALU_CTZ;
                            end
                            else if (ZBB_EXTENSION && imm12 == 12'b0110000_00010) begin
                                ctrl.alu_op = ALU_CPOP;
                            end
                            else if (ZBB_EXTENSION && imm12 == 12'b0110000_00100) begin
                                ctrl.alu_op = ALU_SEXTB;
                            end
                            else if (ZBB_EXTENSION && imm12 == 12'b0110000_00101) begin
                                ctrl.alu_op = ALU_SEXTH;
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        3'b101: begin
                            imm = {27'd0, rs2};
                            if (funct7 == 7'b0000000) begin
                                ctrl.alu_op = ALU_SRL;
                            end
                            else if (funct7 == 7'b0100000) begin
                                ctrl.alu_op = ALU_SRA;
                            end
                            else if (ZBB_EXTENSION && funct7 == 7'b0110000) begin
                                ctrl.alu_op = ALU_ROR;
                            end
                            else if (ZBS_EXTENSION && funct7 == 7'b0100100) begin
                                ctrl.alu_op = ALU_BEXT;
                            end
                            else if (ZBB_EXTENSION && imm12 == 12'b0010100_00111) begin
                                ctrl.alu_op = ALU_ORCB;
                            end
                            else if (ZBB_EXTENSION && imm12 == 12'b0110100_11000) begin
                                ctrl.alu_op = ALU_REV8;
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        default: ctrl.illegal = 1'b1;
                    endcase
                end

                // OP (I + M + Zba + Zbb + Zbc + Zbs + Zicond)
                7'b0110011: begin
                    ctrl.fu       = FU_ALU;
                    ctrl.uses_rs1 = 1'b1;
                    ctrl.uses_rs2 = 1'b1;
                    ctrl.rd_wen   = (rd != 5'd0);

                    case (funct7)
                        7'b0000000: begin
                            case (funct3)
                                3'b000: ctrl.alu_op = ALU_ADD;
                                3'b001: ctrl.alu_op = ALU_SLL;
                                3'b010: ctrl.alu_op = ALU_SLT;
                                3'b011: ctrl.alu_op = ALU_SLTU;
                                3'b100: ctrl.alu_op = ALU_XOR;
                                3'b101: ctrl.alu_op = ALU_SRL;
                                3'b110: ctrl.alu_op = ALU_OR;
                                3'b111: ctrl.alu_op = ALU_AND;
                            endcase
                        end

                        7'b0100000: begin
                            case (funct3)
                                3'b000: ctrl.alu_op = ALU_SUB;
                                3'b101: ctrl.alu_op = ALU_SRA;
                                3'b100: if (ZBB_EXTENSION) ctrl.alu_op = ALU_XNOR; else ctrl.illegal = 1'b1;
                                3'b110: if (ZBB_EXTENSION) ctrl.alu_op = ALU_ORN;  else ctrl.illegal = 1'b1;
                                3'b111: if (ZBB_EXTENSION) ctrl.alu_op = ALU_ANDN; else ctrl.illegal = 1'b1;
                                default: ctrl.illegal = 1'b1;
                            endcase
                        end

                        // M extension
                        7'b0000001: begin
                            if (M_EXTENSION) begin
                                ctrl.fu     = FU_MDU;
                                ctrl.wb_sel = WB_MDU;
                                ctrl.mdu_op = apex_mdu_op_t'({1'b0, funct3});
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        // Zba
                        7'b0010000: begin
                            if (ZBA_EXTENSION) begin
                                case (funct3)
                                    3'b010:  ctrl.alu_op = ALU_SH1ADD;
                                    3'b100:  ctrl.alu_op = ALU_SH2ADD;
                                    3'b110:  ctrl.alu_op = ALU_SH3ADD;
                                    default: ctrl.illegal = 1'b1;
                                endcase
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        // Zbb zext.h (RV32)
                        7'b0000100: begin
                            if (ZBB_EXTENSION && funct3 == 3'b100 && rs2 == 5'd0) begin
                                ctrl.alu_op   = ALU_ZEXTH;
                                ctrl.uses_rs2 = 1'b0;
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        // Zbb min/max + Zbc clmul
                        7'b0000101: begin
                            case (funct3)
                                3'b001: if (ZBC_EXTENSION) begin ctrl.fu = FU_MDU; ctrl.wb_sel = WB_MDU; ctrl.mdu_op = MDU_CLMUL;  end else ctrl.illegal = 1'b1;
                                3'b010: if (ZBC_EXTENSION) begin ctrl.fu = FU_MDU; ctrl.wb_sel = WB_MDU; ctrl.mdu_op = MDU_CLMULR; end else ctrl.illegal = 1'b1;
                                3'b011: if (ZBC_EXTENSION) begin ctrl.fu = FU_MDU; ctrl.wb_sel = WB_MDU; ctrl.mdu_op = MDU_CLMULH; end else ctrl.illegal = 1'b1;
                                3'b100: if (ZBB_EXTENSION) ctrl.alu_op = ALU_MIN;  else ctrl.illegal = 1'b1;
                                3'b101: if (ZBB_EXTENSION) ctrl.alu_op = ALU_MINU; else ctrl.illegal = 1'b1;
                                3'b110: if (ZBB_EXTENSION) ctrl.alu_op = ALU_MAX;  else ctrl.illegal = 1'b1;
                                3'b111: if (ZBB_EXTENSION) ctrl.alu_op = ALU_MAXU; else ctrl.illegal = 1'b1;
                                default: ctrl.illegal = 1'b1;
                            endcase
                        end

                        // Zbb rol/ror
                        7'b0110000: begin
                            if (ZBB_EXTENSION && funct3 == 3'b001) begin
                                ctrl.alu_op = ALU_ROL;
                            end
                            else if (ZBB_EXTENSION && funct3 == 3'b101) begin
                                ctrl.alu_op = ALU_ROR;
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        // Zbs bset
                        7'b0010100: begin
                            if (ZBS_EXTENSION && funct3 == 3'b001) begin
                                ctrl.alu_op = ALU_BSET;
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        // Zbs bclr / bext
                        7'b0100100: begin
                            if (ZBS_EXTENSION && funct3 == 3'b001) begin
                                ctrl.alu_op = ALU_BCLR;
                            end
                            else if (ZBS_EXTENSION && funct3 == 3'b101) begin
                                ctrl.alu_op = ALU_BEXT;
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        // Zbs binv
                        7'b0110100: begin
                            if (ZBS_EXTENSION && funct3 == 3'b001) begin
                                ctrl.alu_op = ALU_BINV;
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        // Zicond
                        7'b0000111: begin
                            if (ZICOND_EXTENSION && funct3 == 3'b101) begin
                                ctrl.alu_op = ALU_CZERO_EQ;
                            end
                            else if (ZICOND_EXTENSION && funct3 == 3'b111) begin
                                ctrl.alu_op = ALU_CZERO_NE;
                            end
                            else begin
                                ctrl.illegal = 1'b1;
                            end
                        end

                        default: ctrl.illegal = 1'b1;
                    endcase
                end

                // MISC-MEM (FENCE / FENCE.I)
                7'b0001111: begin
                    case (funct3)
                        3'b000: begin
                            ctrl.fu     = FU_SYS;
                            ctrl.sys_op = SYS_FENCE;
                        end

                        3'b001: begin
                            ctrl.fu     = FU_SYS;
                            ctrl.sys_op = SYS_FENCEI;
                        end

                        default: ctrl.illegal = 1'b1;
                    endcase
                end

                // AMO (A extension)
                7'b0101111: begin
                    if (A_EXTENSION && funct3 == 3'b010) begin
                        ctrl.fu       = FU_AMO;
                        ctrl.wb_sel   = WB_AMO;
                        ctrl.uses_rs1 = 1'b1;
                        ctrl.rd_wen   = (rd != 5'd0);
                        case (inst[31:27])
                            5'b00010: begin // LR.W
                                if (rs2 == 5'd0) begin
                                    ctrl.amo_op = AMO_LR;
                                end
                                else begin
                                    ctrl.illegal = 1'b1;
                                end
                            end

                            5'b00011: begin ctrl.amo_op = AMO_SC;   ctrl.uses_rs2 = 1'b1; end
                            5'b00001: begin ctrl.amo_op = AMO_SWAP; ctrl.uses_rs2 = 1'b1; end
                            5'b00000: begin ctrl.amo_op = AMO_ADD;  ctrl.uses_rs2 = 1'b1; end
                            5'b00100: begin ctrl.amo_op = AMO_XOR;  ctrl.uses_rs2 = 1'b1; end
                            5'b01100: begin ctrl.amo_op = AMO_AND;  ctrl.uses_rs2 = 1'b1; end
                            5'b01000: begin ctrl.amo_op = AMO_OR;   ctrl.uses_rs2 = 1'b1; end
                            5'b10000: begin ctrl.amo_op = AMO_MIN;  ctrl.uses_rs2 = 1'b1; end
                            5'b10100: begin ctrl.amo_op = AMO_MAX;  ctrl.uses_rs2 = 1'b1; end
                            5'b11000: begin ctrl.amo_op = AMO_MINU; ctrl.uses_rs2 = 1'b1; end
                            5'b11100: begin ctrl.amo_op = AMO_MAXU; ctrl.uses_rs2 = 1'b1; end
                            default:  ctrl.illegal = 1'b1;
                        endcase
                    end
                    else begin
                        ctrl.illegal = 1'b1;
                    end
                end

                // LOAD-FP (FLW / FLD)
                7'b0000111: begin
                    if (F_EXTENSION && funct3 == 3'b010) begin
                        ctrl.fu       = FU_FLOAD;
                        ctrl.wb_sel   = WB_FMEM;
                        ctrl.uses_rs1 = 1'b1;
                        ctrl.op_b_imm = 1'b1;
                        ctrl.frd_wen  = 1'b1;
                        ctrl.is_fp    = 1'b1;
                        ctrl.is_dp    = 1'b0;
                        imm           = imm_i;
                    end
                    else if (D_EXTENSION && funct3 == 3'b011) begin
                        ctrl.fu       = FU_FLOAD;
                        ctrl.wb_sel   = WB_FMEM;
                        ctrl.uses_rs1 = 1'b1;
                        ctrl.op_b_imm = 1'b1;
                        ctrl.frd_wen  = 1'b1;
                        ctrl.is_fp    = 1'b1;
                        ctrl.is_dp    = 1'b1;
                        imm           = imm_i;
                    end
                    else begin
                        ctrl.illegal = 1'b1;
                    end
                end

                // STORE-FP (FSW / FSD)
                7'b0100111: begin
                    if (F_EXTENSION && funct3 == 3'b010) begin
                        ctrl.fu        = FU_FSTORE;
                        ctrl.uses_rs1  = 1'b1;
                        ctrl.uses_frs2 = 1'b1;
                        ctrl.op_b_imm  = 1'b1;
                        ctrl.is_fp     = 1'b1;
                        ctrl.is_dp     = 1'b0;
                        imm            = imm_s;
                    end
                    else if (D_EXTENSION && funct3 == 3'b011) begin
                        ctrl.fu        = FU_FSTORE;
                        ctrl.uses_rs1  = 1'b1;
                        ctrl.uses_frs2 = 1'b1;
                        ctrl.op_b_imm  = 1'b1;
                        ctrl.is_fp     = 1'b1;
                        ctrl.is_dp     = 1'b1;
                        imm            = imm_s;
                    end
                    else begin
                        ctrl.illegal = 1'b1;
                    end
                end

                // FMADD / FMSUB / FNMSUB / FNMADD
                7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin
                    logic fmt_s, fmt_d;
                    fmt_s = (inst[26:25] == 2'b00) && F_EXTENSION;
                    fmt_d = (inst[26:25] == 2'b01) && D_EXTENSION;
                    if ((fmt_s || fmt_d) && !(funct3 inside {3'b101, 3'b110})) begin
                        ctrl.fu         = FU_FPU;
                        ctrl.wb_sel     = WB_FPU;
                        ctrl.uses_frs1  = 1'b1;
                        ctrl.uses_frs2  = 1'b1;
                        ctrl.uses_frs3  = 1'b1;
                        ctrl.frd_wen    = 1'b1;
                        ctrl.is_fp      = 1'b1;
                        ctrl.is_dp      = fmt_d;
                        ctrl.fp_uses_rm = 1'b1;
                        case (opcode[3:2])
                            2'b00:   ctrl.fpu_op = FPU_FMADD;
                            2'b01:   ctrl.fpu_op = FPU_FMSUB;
                            2'b10:   ctrl.fpu_op = FPU_FNMSUB;
                            default: ctrl.fpu_op = FPU_FNMADD;
                        endcase
                    end
                    else begin
                        ctrl.illegal = 1'b1;
                    end
                end

                // OP-FP
                7'b1010011: begin
                    logic fmt_s, fmt_d;
                    logic rm_ok;
                    fmt_s = (inst[26:25] == 2'b00) && F_EXTENSION;
                    fmt_d = (inst[26:25] == 2'b01) && D_EXTENSION;
                    rm_ok = !(funct3 inside {3'b101, 3'b110});
                    if (fmt_s || fmt_d) begin
                        ctrl.fu    = FU_FPU;
                        ctrl.is_fp = 1'b1;
                        ctrl.is_dp = fmt_d;
                        case (inst[31:27])
                            5'b00000: if (rm_ok) begin ctrl.fpu_op = FPU_ADD; ctrl.wb_sel = WB_FPU; ctrl.uses_frs1 = 1'b1; ctrl.uses_frs2 = 1'b1; ctrl.frd_wen = 1'b1; ctrl.fp_uses_rm = 1'b1; end else ctrl.illegal = 1'b1;
                            5'b00001: if (rm_ok) begin ctrl.fpu_op = FPU_SUB; ctrl.wb_sel = WB_FPU; ctrl.uses_frs1 = 1'b1; ctrl.uses_frs2 = 1'b1; ctrl.frd_wen = 1'b1; ctrl.fp_uses_rm = 1'b1; end else ctrl.illegal = 1'b1;
                            5'b00010: if (rm_ok) begin ctrl.fpu_op = FPU_MUL; ctrl.wb_sel = WB_FPU; ctrl.uses_frs1 = 1'b1; ctrl.uses_frs2 = 1'b1; ctrl.frd_wen = 1'b1; ctrl.fp_uses_rm = 1'b1; end else ctrl.illegal = 1'b1;
                            5'b00011: if (rm_ok) begin ctrl.fpu_op = FPU_DIV; ctrl.wb_sel = WB_FPU; ctrl.uses_frs1 = 1'b1; ctrl.uses_frs2 = 1'b1; ctrl.frd_wen = 1'b1; ctrl.fp_uses_rm = 1'b1; end else ctrl.illegal = 1'b1;
                            5'b01011: if (rm_ok && rs2 == 5'd0) begin ctrl.fpu_op = FPU_SQRT; ctrl.wb_sel = WB_FPU; ctrl.uses_frs1 = 1'b1; ctrl.frd_wen = 1'b1; ctrl.fp_uses_rm = 1'b1; end else ctrl.illegal = 1'b1;

                            5'b00100: begin
                                ctrl.wb_sel    = WB_FPU;
                                ctrl.uses_frs1 = 1'b1;
                                ctrl.uses_frs2 = 1'b1;
                                ctrl.frd_wen   = 1'b1;
                                case (funct3)
                                    3'b000:  ctrl.fpu_op = FPU_SGNJ;
                                    3'b001:  ctrl.fpu_op = FPU_SGNJN;
                                    3'b010:  ctrl.fpu_op = FPU_SGNJX;
                                    default: ctrl.illegal = 1'b1;
                                endcase
                            end

                            5'b00101: begin
                                ctrl.wb_sel    = WB_FPU;
                                ctrl.uses_frs1 = 1'b1;
                                ctrl.uses_frs2 = 1'b1;
                                ctrl.frd_wen   = 1'b1;
                                case (funct3)
                                    3'b000:  ctrl.fpu_op = FPU_MIN;
                                    3'b001:  ctrl.fpu_op = FPU_MAX;
                                    default: ctrl.illegal = 1'b1;
                                endcase
                            end

                            5'b01000: begin
                                if (D_EXTENSION && rm_ok && fmt_s && rs2 == 5'd1) begin
                                    ctrl.fpu_op     = FPU_CVT_SD;
                                    ctrl.wb_sel     = WB_FPU;
                                    ctrl.uses_frs1  = 1'b1;
                                    ctrl.frd_wen    = 1'b1;
                                    ctrl.fp_uses_rm = 1'b1;
                                end
                                else if (D_EXTENSION && rm_ok && fmt_d && rs2 == 5'd0) begin
                                    ctrl.fpu_op     = FPU_CVT_DS;
                                    ctrl.wb_sel     = WB_FPU;
                                    ctrl.uses_frs1  = 1'b1;
                                    ctrl.frd_wen    = 1'b1;
                                    ctrl.fp_uses_rm = 1'b1;
                                end
                                else begin
                                    ctrl.illegal = 1'b1;
                                end
                            end

                            5'b10100: begin
                                ctrl.wb_sel    = WB_FPU;
                                ctrl.uses_frs1 = 1'b1;
                                ctrl.uses_frs2 = 1'b1;
                                ctrl.rd_wen    = (rd != 5'd0);
                                case (funct3)
                                    3'b000:  ctrl.fpu_op = FPU_FLE;
                                    3'b001:  ctrl.fpu_op = FPU_FLT;
                                    3'b010:  ctrl.fpu_op = FPU_FEQ;
                                    default: ctrl.illegal = 1'b1;
                                endcase
                            end

                            5'b11000: begin
                                if (rm_ok && (rs2 == 5'd0 || rs2 == 5'd1)) begin
                                    ctrl.fpu_op     = (rs2 == 5'd0) ? FPU_CVT_WF : FPU_CVT_WUF;
                                    ctrl.wb_sel     = WB_FPU;
                                    ctrl.uses_frs1  = 1'b1;
                                    ctrl.rd_wen     = (rd != 5'd0);
                                    ctrl.fp_uses_rm = 1'b1;
                                end
                                else begin
                                    ctrl.illegal = 1'b1;
                                end
                            end

                            5'b11010: begin
                                if (rm_ok && (rs2 == 5'd0 || rs2 == 5'd1)) begin
                                    ctrl.fpu_op     = (rs2 == 5'd0) ? FPU_CVT_FW : FPU_CVT_FWU;
                                    ctrl.wb_sel     = WB_FPU;
                                    ctrl.uses_rs1   = 1'b1;
                                    ctrl.frd_wen    = 1'b1;
                                    ctrl.fp_uses_rm = 1'b1;
                                end
                                else begin
                                    ctrl.illegal = 1'b1;
                                end
                            end

                            5'b11100: begin
                                if (funct3 == 3'b000 && rs2 == 5'd0 && fmt_s) begin
                                    ctrl.fpu_op    = FPU_MV_XW;
                                    ctrl.wb_sel    = WB_FPU;
                                    ctrl.uses_frs1 = 1'b1;
                                    ctrl.rd_wen    = (rd != 5'd0);
                                end
                                else if (funct3 == 3'b001 && rs2 == 5'd0) begin
                                    ctrl.fpu_op    = FPU_CLASS;
                                    ctrl.wb_sel    = WB_FPU;
                                    ctrl.uses_frs1 = 1'b1;
                                    ctrl.rd_wen    = (rd != 5'd0);
                                end
                                else begin
                                    ctrl.illegal = 1'b1;
                                end
                            end

                            5'b11110: begin
                                if (funct3 == 3'b000 && rs2 == 5'd0 && fmt_s) begin
                                    ctrl.fpu_op   = FPU_MV_WX;
                                    ctrl.wb_sel   = WB_FPU;
                                    ctrl.uses_rs1 = 1'b1;
                                    ctrl.frd_wen  = 1'b1;
                                end
                                else begin
                                    ctrl.illegal = 1'b1;
                                end
                            end

                            default: ctrl.illegal = 1'b1;
                        endcase
                    end
                    else begin
                        ctrl.illegal = 1'b1;
                    end
                end

                // SYSTEM (CSR / ECALL / EBREAK / MRET / WFI)
                7'b1110011: begin
                    case (funct3)
                        3'b000: begin
                            case (inst[31:7])
                                25'h0000000: begin ctrl.fu = FU_SYS; ctrl.is_ecall  = 1'b1; end
                                25'h0002000: begin ctrl.fu = FU_SYS; ctrl.is_ebreak = 1'b1; end
                                25'h0604000: begin ctrl.fu = FU_SYS; ctrl.is_mret   = 1'b1; end
                                25'h020A000: begin ctrl.fu = FU_SYS; ctrl.sys_op    = SYS_WFI; end
                                default:     ctrl.illegal = 1'b1;
                            endcase
                        end

                        3'b001, 3'b010, 3'b011: begin
                            ctrl.fu       = FU_CSR;
                            ctrl.wb_sel   = WB_CSR;
                            ctrl.uses_rs1 = 1'b1;
                            ctrl.csr_op   = funct3[1:0] - 2'd1; // 00=W, 01=S, 10=C
                            ctrl.rd_wen   = (rd != 5'd0);
                            imm           = {20'd0, imm12};
                        end

                        3'b101, 3'b110, 3'b111: begin
                            ctrl.fu       = FU_CSR;
                            ctrl.wb_sel   = WB_CSR;
                            ctrl.csr_imm  = 1'b1;
                            ctrl.csr_op   = funct3[1:0] - 2'd1; // 00=W, 01=S, 10=C
                            ctrl.rd_wen   = (rd != 5'd0);
                            imm           = {20'd0, imm12};
                        end

                        default: ctrl.illegal = 1'b1;
                    endcase
                end

                default: ctrl.illegal = 1'b1;
            endcase
        end
    end
endmodule
`endif
