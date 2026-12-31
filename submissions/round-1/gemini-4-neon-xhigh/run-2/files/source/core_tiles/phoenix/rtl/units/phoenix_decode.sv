`ifndef PHOENIX_DECODE_SV
`define PHOENIX_DECODE_SV
`include "phoenix_pkg.vh"

// Combinational RV32IMAFDCB + Zicsr + Zifencei + Zicond + Zcb + Zfa decoder.
// Accepts an expanded 32-bit instruction plus compressed metadata and current
// FP CSR state (fs_enabled, frm) to check FP legality and resolve rounding mode.
module phoenix_decode (
    input  logic        valid_in,
    input  logic [31:0] instr32,
    input  logic [31:0] raw_instr,
    input  logic        is_compressed,
    input  logic        decompress_illegal,
    input  logic        fs_enabled,
    input  logic [2:0]  frm,
    output phoenix_pkg::decoded_op_t op
);
    import phoenix_pkg::*;

    logic [6:0] opcode;
    logic [4:0] rd;
    logic [2:0] funct3;
    logic [4:0] rs1;
    logic [4:0] rs2;
    logic [4:0] rs3;
    logic [6:0] funct7;
    logic [1:0] fmt;

    assign opcode = instr32[6:0];
    assign rd     = instr32[11:7];
    assign funct3 = instr32[14:12];
    assign rs1    = instr32[19:15];
    assign rs2    = instr32[24:20];
    assign rs3    = instr32[31:27];
    assign funct7 = instr32[31:25];
    assign fmt    = instr32[26:25];

    logic [31:0] imm_i;
    logic [31:0] imm_s;
    logic [31:0] imm_b;
    logic [31:0] imm_u;
    logic [31:0] imm_j;

    assign imm_i = {{20{instr32[31]}}, instr32[31:20]};
    assign imm_s = {{20{instr32[31]}}, instr32[31:25], instr32[11:7]};
    assign imm_b = {{19{instr32[31]}}, instr32[31], instr32[7], instr32[30:25], instr32[11:8], 1'b0};
    assign imm_u = {instr32[31:12], 12'b0};
    assign imm_j = {{11{instr32[31]}}, instr32[31], instr32[19:12], instr32[20], instr32[30:21], 1'b0};

    logic [2:0] eff_rm;
    logic       rm_valid;
    assign eff_rm   = (funct3 == 3'b111) ? frm : funct3;
    assign rm_valid = (funct3 <= 3'b100) || (funct3 == 3'b111 && frm <= 3'b100);

    logic is_double_fmt;
    logic fmt_valid;
    assign is_double_fmt = (fmt == 2'b01);
    assign fmt_valid     = (fmt == 2'b00 || fmt == 2'b01);

    always_comb begin
        op = '0;
        op.valid         = valid_in;
        op.is_compressed = is_compressed;
        op.raw_instr     = raw_instr;
        op.rs1           = rs1;
        op.rs2           = rs2;
        op.rs3           = rs3;
        op.rd            = rd;
        op.csr_addr      = instr32[31:20];
        op.fpu_double    = is_double_fmt;
        op.fpu_rm        = eff_rm;

        if (!valid_in) begin
            op.illegal = 1'b0;
        end
        else if (decompress_illegal) begin
            op.illegal = 1'b1;
        end
        else begin
            case (opcode)
                // LUI
                7'b0110111: begin
                    op.fu       = FU_ALU;
                    op.alu_op   = ALU_LUI;
                    op.use_imm  = 1'b1;
                    op.imm      = imm_u;
                    op.rd_write = (rd != 5'd0);
                end

                // AUIPC
                7'b0010111: begin
                    op.fu       = FU_ALU;
                    op.alu_op   = ALU_AUIPC;
                    op.use_imm  = 1'b1;
                    op.imm      = imm_u;
                    op.rd_write = (rd != 5'd0);
                end

                // JAL
                7'b1101111: begin
                    op.fu        = FU_BRANCH;
                    op.branch_op = BR_JAL;
                    op.use_imm   = 1'b1;
                    op.imm       = imm_j;
                    op.rd_write  = (rd != 5'd0);
                end

                // JALR
                7'b1100111: begin
                    if (funct3 != 3'b000) begin
                        op.illegal = 1'b1;
                    end
                    else begin
                        op.fu        = FU_BRANCH;
                        op.branch_op = BR_JALR;
                        op.use_rs1   = 1'b1;
                        op.use_imm   = 1'b1;
                        op.imm       = imm_i;
                        op.rd_write  = (rd != 5'd0);
                    end
                end

                // Conditional branches
                7'b1100011: begin
                    op.fu      = FU_BRANCH;
                    op.use_rs1 = 1'b1;
                    op.use_rs2 = 1'b1;
                    op.imm     = imm_b;
                    case (funct3)
                        3'b000: begin
                            op.branch_op = BR_BEQ;
                        end

                        3'b001: begin
                            op.branch_op = BR_BNE;
                        end

                        3'b100: begin
                            op.branch_op = BR_BLT;
                        end

                        3'b101: begin
                            op.branch_op = BR_BGE;
                        end

                        3'b110: begin
                            op.branch_op = BR_BLTU;
                        end

                        3'b111: begin
                            op.branch_op = BR_BGEU;
                        end

                        default: begin
                            op.illegal = 1'b1;
                        end
                    endcase
                end

                // Integer loads
                7'b0000011: begin
                    op.fu       = FU_LSU;
                    op.use_rs1  = 1'b1;
                    op.use_imm  = 1'b1;
                    op.imm      = imm_i;
                    op.is_load  = 1'b1;
                    op.rd_write = (rd != 5'd0);
                    case (funct3)
                        3'b000: begin
                            op.lsu_op = LSU_LB;
                        end

                        3'b001: begin
                            op.lsu_op = LSU_LH;
                        end

                        3'b010: begin
                            op.lsu_op = LSU_LW;
                        end

                        3'b100: begin
                            op.lsu_op = LSU_LBU;
                        end

                        3'b101: begin
                            op.lsu_op = LSU_LHU;
                        end

                        default: begin
                            op.illegal = 1'b1;
                        end
                    endcase
                end

                // FP loads (FLW, FLD)
                7'b0000111: begin
                    if (!fs_enabled) begin
                        op.illegal = 1'b1;
                    end
                    else if (funct3 == 3'b010) begin
                        op.fu       = FU_LSU;
                        op.lsu_op   = LSU_FLW;
                        op.use_rs1  = 1'b1;
                        op.use_imm  = 1'b1;
                        op.imm      = imm_i;
                        op.is_load  = 1'b1;
                        op.rd_write = 1'b1;
                        op.rd_fp    = 1'b1;
                    end
                    else if (funct3 == 3'b011) begin
                        op.fu       = FU_LSU;
                        op.lsu_op   = LSU_FLD;
                        op.use_rs1  = 1'b1;
                        op.use_imm  = 1'b1;
                        op.imm      = imm_i;
                        op.is_load  = 1'b1;
                        op.rd_write = 1'b1;
                        op.rd_fp    = 1'b1;
                    end
                    else begin
                        op.illegal = 1'b1;
                    end
                end

                // Integer stores
                7'b0100011: begin
                    op.fu       = FU_LSU;
                    op.use_rs1  = 1'b1;
                    op.use_rs2  = 1'b1;
                    op.use_imm  = 1'b1;
                    op.imm      = imm_s;
                    op.is_store = 1'b1;
                    case (funct3)
                        3'b000: begin
                            op.lsu_op = LSU_SB;
                        end

                        3'b001: begin
                            op.lsu_op = LSU_SH;
                        end

                        3'b010: begin
                            op.lsu_op = LSU_SW;
                        end

                        default: begin
                            op.illegal = 1'b1;
                        end
                    endcase
                end

                // FP stores (FSW, FSD)
                7'b0100111: begin
                    if (!fs_enabled) begin
                        op.illegal = 1'b1;
                    end
                    else if (funct3 == 3'b010) begin
                        op.fu       = FU_LSU;
                        op.lsu_op   = LSU_FSW;
                        op.use_rs1  = 1'b1;
                        op.use_rs2  = 1'b1;
                        op.rs2_fp   = 1'b1;
                        op.use_imm  = 1'b1;
                        op.imm      = imm_s;
                        op.is_store = 1'b1;
                    end
                    else if (funct3 == 3'b011) begin
                        op.fu       = FU_LSU;
                        op.lsu_op   = LSU_FSD;
                        op.use_rs1  = 1'b1;
                        op.use_rs2  = 1'b1;
                        op.rs2_fp   = 1'b1;
                        op.use_imm  = 1'b1;
                        op.imm      = imm_s;
                        op.is_store = 1'b1;
                    end
                    else begin
                        op.illegal = 1'b1;
                    end
                end

                // OP-IMM (I + Zbb + Zbs)
                7'b0010011: begin
                    op.fu       = FU_ALU;
                    op.use_rs1  = 1'b1;
                    op.use_imm  = 1'b1;
                    op.imm      = imm_i;
                    op.rd_write = (rd != 5'd0);
                    case (funct3)
                        3'b000: begin
                            op.alu_op = ALU_ADD;
                        end

                        3'b010: begin
                            op.alu_op = ALU_SLT;
                        end

                        3'b011: begin
                            op.alu_op = ALU_SLTU;
                        end

                        3'b100: begin
                            op.alu_op = ALU_XOR;
                        end

                        3'b110: begin
                            op.alu_op = ALU_OR;
                        end

                        3'b111: begin
                            op.alu_op = ALU_AND;
                        end

                        3'b001: begin
                            case (funct7)
                                7'b0000000: begin // SLLI
                                    op.alu_op = ALU_SLL;
                                end

                                7'b0010100: begin // BSETI
                                    op.alu_op = ALU_BSET;
                                end

                                7'b0100100: begin // BCLRI
                                    op.alu_op = ALU_BCLR;
                                end

                                7'b0110100: begin // BINVI
                                    op.alu_op = ALU_BINV;
                                end

                                7'b0110000: begin // CLZ / CTZ / CPOP / SEXT.B / SEXT.H
                                    case (rs2)
                                        5'b00000: begin
                                            op.alu_op = ALU_CLZ;
                                        end

                                        5'b00001: begin
                                            op.alu_op = ALU_CTZ;
                                        end

                                        5'b00010: begin
                                            op.alu_op = ALU_CPOP;
                                        end

                                        5'b00100: begin
                                            op.alu_op = ALU_SEXT_B;
                                        end

                                        5'b00101: begin
                                            op.alu_op = ALU_SEXT_H;
                                        end

                                        default: begin
                                            op.illegal = 1'b1;
                                        end
                                    endcase
                                end

                                default: begin
                                    op.illegal = 1'b1;
                                end
                            endcase
                        end

                        3'b101: begin
                            case (funct7)
                                7'b0000000: begin // SRLI
                                    op.alu_op = ALU_SRL;
                                end

                                7'b0100000: begin // SRAI
                                    op.alu_op = ALU_SRA;
                                end

                                7'b0110000: begin // RORI
                                    op.alu_op = ALU_ROR;
                                end

                                7'b0100100: begin // BEXTI
                                    op.alu_op = ALU_BEXT;
                                end

                                7'b0010100: begin // ORC.B (rs2 == 7)
                                    if (rs2 == 5'b00111) begin
                                        op.alu_op = ALU_ORC_B;
                                    end
                                    else begin
                                        op.illegal = 1'b1;
                                    end
                                end

                                7'b0110100: begin // REV8 (RV32: rs2 == 24)
                                    if (rs2 == 5'b11000) begin
                                        op.alu_op = ALU_REV8;
                                    end
                                    else begin
                                        op.illegal = 1'b1;
                                    end
                                end

                                default: begin
                                    op.illegal = 1'b1;
                                end
                            endcase
                        end
                    endcase
                end

                // OP (I + M + Zba + Zbb + Zbs + Zicond)
                7'b0110011: begin
                    op.use_rs1  = 1'b1;
                    op.use_rs2  = 1'b1;
                    op.rd_write = (rd != 5'd0);
                    if (funct7 == 7'b0000001) begin
                        if (!funct3[2]) begin
                            op.fu     = FU_MUL;
                            op.mul_op = mul_op_t'(funct3[1:0]);
                        end
                        else begin
                            op.fu     = FU_DIV;
                            op.div_op = div_op_t'(funct3[1:0]);
                        end
                    end
                    else begin
                        op.fu = FU_ALU;
                        case ({funct7, funct3})
                            {7'b0000000, 3'b000}: op.alu_op = ALU_ADD;
                            {7'b0100000, 3'b000}: op.alu_op = ALU_SUB;
                            {7'b0000000, 3'b001}: op.alu_op = ALU_SLL;
                            {7'b0000000, 3'b010}: op.alu_op = ALU_SLT;
                            {7'b0000000, 3'b011}: op.alu_op = ALU_SLTU;
                            {7'b0000000, 3'b100}: op.alu_op = ALU_XOR;
                            {7'b0000000, 3'b101}: op.alu_op = ALU_SRL;
                            {7'b0100000, 3'b101}: op.alu_op = ALU_SRA;
                            {7'b0000000, 3'b110}: op.alu_op = ALU_OR;
                            {7'b0000000, 3'b111}: op.alu_op = ALU_AND;
                            // Zba
                            {7'b0010000, 3'b010}: op.alu_op = ALU_SH1ADD;
                            {7'b0010000, 3'b100}: op.alu_op = ALU_SH2ADD;
                            {7'b0010000, 3'b110}: op.alu_op = ALU_SH3ADD;
                            // Zbb
                            {7'b0100000, 3'b111}: op.alu_op = ALU_ANDN;
                            {7'b0100000, 3'b110}: op.alu_op = ALU_ORN;
                            {7'b0100000, 3'b100}: op.alu_op = ALU_XNOR;
                            {7'b0000101, 3'b110}: op.alu_op = ALU_MAX;
                            {7'b0000101, 3'b111}: op.alu_op = ALU_MAXU;
                            {7'b0000101, 3'b100}: op.alu_op = ALU_MIN;
                            {7'b0000101, 3'b101}: op.alu_op = ALU_MINU;
                            {7'b0110000, 3'b001}: op.alu_op = ALU_ROL;
                            {7'b0110000, 3'b101}: op.alu_op = ALU_ROR;
                            {7'b0000100, 3'b100}: begin // ZEXT.H (RV32: rs2 must be 0)
                                if (rs2 == 5'd0) begin
                                    op.alu_op  = ALU_ZEXT_H;
                                    op.use_rs2 = 1'b0;
                                end
                                else begin
                                    op.illegal = 1'b1;
                                end
                            end
                            // Zbs
                            {7'b0100100, 3'b001}: op.alu_op = ALU_BCLR;
                            {7'b0100100, 3'b101}: op.alu_op = ALU_BEXT;
                            {7'b0110100, 3'b001}: op.alu_op = ALU_BINV;
                            {7'b0010100, 3'b001}: op.alu_op = ALU_BSET;
                            // Zicond
                            {7'b0000111, 3'b101}: op.alu_op = ALU_CZERO_EQZ;
                            {7'b0000111, 3'b111}: op.alu_op = ALU_CZERO_NEZ;
                            default: begin
                                op.illegal = 1'b1;
                            end
                        endcase
                    end
                end

                // MISC-MEM (FENCE, PAUSE, FENCE.I)
                7'b0001111: begin
                    if (funct3 == 3'b000) begin
                        if (instr32 == 32'h0100_000f) begin // PAUSE hint
                            op.fu          = FU_CSR_SYS;
                            op.sys_op      = SYS_PAUSE;
                            op.serializing = 1'b1;
                        end
                        else begin
                            op.fu          = FU_LSU;
                            op.lsu_op      = LSU_FENCE;
                            op.imm         = {24'd0, instr32[27:20]};
                            op.serializing = 1'b1;
                        end
                    end
                    else if (funct3 == 3'b001) begin
                        op.fu          = FU_LSU;
                        op.lsu_op      = LSU_FENCE_I;
                        op.serializing = 1'b1;
                    end
                    else begin
                        op.illegal = 1'b1;
                    end
                end

                // AMO (RV32A)
                7'b0101111: begin
                    if (funct3 != 3'b010) begin
                        op.illegal = 1'b1;
                    end
                    else begin
                        op.fu       = FU_LSU;
                        op.use_rs1  = 1'b1;
                        op.rd_write = (rd != 5'd0);
                        case (funct7[6:2])
                            5'b00010: begin // LR.W
                                if (rs2 != 5'd0) begin
                                    op.illegal = 1'b1;
                                end
                                else begin
                                    op.lsu_op  = LSU_LR_W;
                                    op.is_load = 1'b1;
                                end
                            end

                            5'b00011: begin // SC.W
                                op.lsu_op   = LSU_SC_W;
                                op.use_rs2  = 1'b1;
                                op.is_store = 1'b1;
                            end

                            5'b00001: begin op.lsu_op = LSU_AMOSWAP; op.use_rs2 = 1'b1; op.is_amo = 1'b1; end
                            5'b00000: begin op.lsu_op = LSU_AMOADD;  op.use_rs2 = 1'b1; op.is_amo = 1'b1; end
                            5'b00100: begin op.lsu_op = LSU_AMOXOR;  op.use_rs2 = 1'b1; op.is_amo = 1'b1; end
                            5'b01100: begin op.lsu_op = LSU_AMOAND;  op.use_rs2 = 1'b1; op.is_amo = 1'b1; end
                            5'b01000: begin op.lsu_op = LSU_AMOOR;   op.use_rs2 = 1'b1; op.is_amo = 1'b1; end
                            5'b10000: begin op.lsu_op = LSU_AMOMIN;  op.use_rs2 = 1'b1; op.is_amo = 1'b1; end
                            5'b10100: begin op.lsu_op = LSU_AMOMAX;  op.use_rs2 = 1'b1; op.is_amo = 1'b1; end
                            5'b11000: begin op.lsu_op = LSU_AMOMINU; op.use_rs2 = 1'b1; op.is_amo = 1'b1; end
                            5'b11100: begin op.lsu_op = LSU_AMOMAXU; op.use_rs2 = 1'b1; op.is_amo = 1'b1; end

                            default: begin
                                op.illegal = 1'b1;
                            end
                        endcase
                    end
                end

                // FMA family: FMADD, FMSUB, FNMSUB, FNMADD
                7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin
                    if (!fs_enabled || !fmt_valid || !rm_valid) begin
                        op.illegal = 1'b1;
                    end
                    else begin
                        op.fu       = FU_FPU_FMA;
                        op.use_rs1  = 1'b1;
                        op.use_rs2  = 1'b1;
                        op.use_rs3  = 1'b1;
                        op.rs1_fp   = 1'b1;
                        op.rs2_fp   = 1'b1;
                        op.rs3_fp   = 1'b1;
                        op.rd_write = 1'b1;
                        op.rd_fp    = 1'b1;
                        case (opcode)
                            7'b1000011: op.fpu_op = FPU_FMADD;
                            7'b1000111: op.fpu_op = FPU_FMSUB;
                            7'b1001011: op.fpu_op = FPU_FNMSUB;
                            default:    op.fpu_op = FPU_FNMADD;
                        endcase
                    end
                end

                // OP-FP (F + D + Zfa)
                7'b1010011: begin
                    if (!fs_enabled || !fmt_valid) begin
                        op.illegal = 1'b1;
                    end
                    else begin
                        case (funct7[6:2])
                            // FADD, FSUB, FMUL
                            5'b00000, 5'b00001, 5'b00010: begin
                                if (!rm_valid) begin
                                    op.illegal = 1'b1;
                                end
                                else begin
                                    op.fu       = FU_FPU_FMA;
                                    op.use_rs1  = 1'b1;
                                    op.use_rs2  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rs2_fp   = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                    op.fpu_op   = (funct7[6:2] == 5'b00000) ? FPU_FADD :
                                                  (funct7[6:2] == 5'b00001) ? FPU_FSUB : FPU_FMUL;
                                end
                            end

                            // FDIV
                            5'b00011: begin
                                if (!rm_valid) begin
                                    op.illegal = 1'b1;
                                end
                                else begin
                                    op.fu       = FU_FPU_DIV;
                                    op.fpu_sub  = FPU_SUB_FDIV;
                                    op.use_rs1  = 1'b1;
                                    op.use_rs2  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rs2_fp   = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                            end

                            // FSQRT
                            5'b01011: begin
                                if (rs2 != 5'd0 || !rm_valid) begin
                                    op.illegal = 1'b1;
                                end
                                else begin
                                    op.fu       = FU_FPU_DIV;
                                    op.fpu_sub  = FPU_SUB_FSQRT;
                                    op.use_rs1  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                            end

                            // FSGNJ / FSGNJN / FSGNJX
                            5'b00100: begin
                                if (funct3 > 3'b010) begin
                                    op.illegal = 1'b1;
                                end
                                else begin
                                    op.fu       = FU_FPU_FAST;
                                    op.use_rs1  = 1'b1;
                                    op.use_rs2  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rs2_fp   = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                    op.fpu_op   = (funct3 == 3'b000) ? FPU_FSGNJ :
                                                  (funct3 == 3'b001) ? FPU_FSGNJN : FPU_FSGNJX;
                                end
                            end

                            // FMIN / FMAX / Zfa FMINM / FMAXM
                            5'b00101: begin
                                op.fu       = FU_FPU_FAST;
                                op.use_rs1  = 1'b1;
                                op.use_rs2  = 1'b1;
                                op.rs1_fp   = 1'b1;
                                op.rs2_fp   = 1'b1;
                                op.rd_write = 1'b1;
                                op.rd_fp    = 1'b1;
                                case (funct3)
                                    3'b000: op.fpu_op = FPU_FMIN;
                                    3'b001: op.fpu_op = FPU_FMAX;
                                    3'b010: op.fpu_op = FPU_FMINM;
                                    3'b011: op.fpu_op = FPU_FMAXM;
                                    default: op.illegal = 1'b1;
                                endcase
                            end

                            // FCVT.S.D, FCVT.D.S, Zfa FROUND, FROUNDNX
                            5'b01000: begin
                                if (!rm_valid) begin
                                    op.illegal = 1'b1;
                                end
                                else if (!is_double_fmt && rs2 == 5'b00001) begin // FCVT.S.D
                                    op.fu       = FU_FPU_CVT;
                                    op.fpu_op   = FPU_FCVT_S_D;
                                    op.use_rs1  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                                else if (is_double_fmt && rs2 == 5'b00000) begin // FCVT.D.S
                                    op.fu       = FU_FPU_CVT;
                                    op.fpu_op   = FPU_FCVT_D_S;
                                    op.use_rs1  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                                else if (rs2 == 5'b00100) begin // Zfa FROUND.S / FROUND.D
                                    op.fu       = FU_FPU_CVT;
                                    op.fpu_op   = FPU_FROUND;
                                    op.fpu_sub  = FPU_SUB_FROUND;
                                    op.use_rs1  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                                else if (rs2 == 5'b00101) begin // Zfa FROUNDNX.S / FROUNDNX.D
                                    op.fu       = FU_FPU_CVT;
                                    op.fpu_op   = FPU_FROUND;
                                    op.fpu_sub  = FPU_SUB_FROUNDNX;
                                    op.use_rs1  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                                else begin
                                    op.illegal = 1'b1;
                                end
                            end

                            // Zfa FMVP.D.X (funct7 == 1011001, funct3 == 000)
                            5'b10110: begin
                                if (is_double_fmt && funct3 == 3'b000) begin
                                    op.fu       = FU_FPU_FAST;
                                    op.fpu_op   = FPU_FMVP_D_X;
                                    op.use_rs1  = 1'b1;
                                    op.use_rs2  = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                                else begin
                                    op.illegal = 1'b1;
                                end
                            end

                            // FEQ, FLT, FLE, Zfa FLTQ, FLEQ
                            5'b10100: begin
                                op.fu       = FU_FPU_FAST;
                                op.use_rs1  = 1'b1;
                                op.use_rs2  = 1'b1;
                                op.rs1_fp   = 1'b1;
                                op.rs2_fp   = 1'b1;
                                op.rd_write = (rd != 5'd0);
                                case (funct3)
                                    3'b010: op.fpu_op = FPU_FEQ;
                                    3'b001: op.fpu_op = FPU_FLT;
                                    3'b000: op.fpu_op = FPU_FLE;
                                    3'b101: op.fpu_op = FPU_FLTQ;
                                    3'b100: op.fpu_op = FPU_FLEQ;
                                    default: op.illegal = 1'b1;
                                endcase
                            end

                            // FCVT.W.S/D, FCVT.WU.S/D, Zfa FCVTMOD.W.D
                            5'b11000: begin
                                if (rs2 == 5'b00000 && rm_valid) begin
                                    op.fu       = FU_FPU_CVT;
                                    op.fpu_op   = FPU_FCVT_W_F;
                                    op.use_rs1  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rd_write = (rd != 5'd0);
                                end
                                else if (rs2 == 5'b00001 && rm_valid) begin
                                    op.fu       = FU_FPU_CVT;
                                    op.fpu_op   = FPU_FCVT_WU_F;
                                    op.use_rs1  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rd_write = (rd != 5'd0);
                                end
                                else if (is_double_fmt && rs2 == 5'b01000 && funct3 == 3'b001) begin
                                    // Zfa FCVTMOD.W.D requires static rm == RTZ (001).
                                    op.fu       = FU_FPU_CVT;
                                    op.fpu_op   = FPU_FROUND;
                                    op.fpu_sub  = FPU_SUB_FCVTMOD;
                                    op.use_rs1  = 1'b1;
                                    op.rs1_fp   = 1'b1;
                                    op.rd_write = (rd != 5'd0);
                                end
                                else begin
                                    op.illegal = 1'b1;
                                end
                            end

                            // FCVT.S/D.W, FCVT.S/D.WU
                            5'b11010: begin
                                if ((rs2 == 5'b00000 || rs2 == 5'b00001) && rm_valid) begin
                                    op.fu       = FU_FPU_CVT;
                                    op.fpu_op   = (rs2 == 5'b00000) ? FPU_FCVT_F_W : FPU_FCVT_F_WU;
                                    op.use_rs1  = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                                else begin
                                    op.illegal = 1'b1;
                                end
                            end

                            // FMV.X.W, FCLASS.S/D, Zfa FMVH.X.D
                            5'b11100: begin
                                op.fu       = FU_FPU_FAST;
                                op.use_rs1  = 1'b1;
                                op.rs1_fp   = 1'b1;
                                op.rd_write = (rd != 5'd0);
                                if (!is_double_fmt && rs2 == 5'b00000 && funct3 == 3'b000) begin
                                    op.fpu_op = FPU_FMV_X_W;
                                end
                                else if (is_double_fmt && rs2 == 5'b00001 && funct3 == 3'b000) begin
                                    op.fpu_op = FPU_FMVH_X_D;
                                end
                                else if (rs2 == 5'b00000 && funct3 == 3'b001) begin
                                    op.fpu_op = FPU_FCLASS;
                                end
                                else begin
                                    op.illegal = 1'b1;
                                end
                            end

                            // FMV.W.X, Zfa FLI.S/D
                            5'b11110: begin
                                if (!is_double_fmt && rs2 == 5'b00000 && funct3 == 3'b000) begin
                                    op.fu       = FU_FPU_FAST;
                                    op.fpu_op   = FPU_FMV_W_X;
                                    op.use_rs1  = 1'b1;
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                                else if (rs2 == 5'b00001 && funct3 == 3'b000) begin
                                    op.fu       = FU_FPU_FAST;
                                    op.fpu_op   = FPU_FLI;
                                    op.imm      = {27'b0, rs1};
                                    op.rd_write = 1'b1;
                                    op.rd_fp    = 1'b1;
                                end
                                else begin
                                    op.illegal = 1'b1;
                                end
                            end

                            default: begin
                                op.illegal = 1'b1;
                            end
                        endcase
                    end
                end

                // SYSTEM (CSR, ECALL, EBREAK, MRET, WFI)
                7'b1110011: begin
                    op.fu          = FU_CSR_SYS;
                    op.serializing = 1'b1;
                    if (funct3 == 3'b000) begin
                        case (instr32)
                            32'h0000_0073: op.sys_op = SYS_ECALL;
                            32'h0010_0073: op.sys_op = SYS_EBREAK;
                            32'h3020_0073: op.sys_op = SYS_MRET;
                            32'h1050_0073: op.sys_op = SYS_WFI;
                            default:       op.illegal = 1'b1;
                        endcase
                    end
                    else if (funct3 == 3'b100) begin
                        op.illegal = 1'b1;
                    end
                    else begin
                        logic csr_write_attempt;
                        logic csr_readonly;
                        csr_write_attempt = (funct3[1:0] == 2'b01) || (rs1 != 5'd0);
                        csr_readonly      = (instr32[31:30] == 2'b11);
                        if (!csr_implemented(instr32[31:20]) ||
                            (csr_write_attempt && csr_readonly) ||
                            (csr_is_fp(instr32[31:20]) && !fs_enabled)) begin
                            op.illegal = 1'b1;
                        end
                        else begin
                            op.rd_write = (rd != 5'd0);
                            op.use_rs1  = !funct3[2];
                            op.use_imm  = funct3[2];
                            op.imm      = {27'b0, rs1};
                            case (funct3)
                                3'b001: op.sys_op = SYS_CSRRW;
                                3'b010: op.sys_op = SYS_CSRRS;
                                3'b011: op.sys_op = SYS_CSRRC;
                                3'b101: op.sys_op = SYS_CSRRWI;
                                3'b110: op.sys_op = SYS_CSRRSI;
                                default: op.sys_op = SYS_CSRRCI;
                            endcase
                        end
                    end
                end

                default: begin
                    op.illegal = 1'b1;
                end
            endcase
        end

        // Clear side effects on illegal instructions.
        if (op.illegal) begin
            op.rd_write = 1'b0;
            op.rd_fp    = 1'b0;
            op.is_load  = 1'b0;
            op.is_store = 1'b0;
            op.is_amo   = 1'b0;
        end
    end
endmodule
`endif
