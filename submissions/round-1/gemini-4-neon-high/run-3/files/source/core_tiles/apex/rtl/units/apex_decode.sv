`ifndef APEX_DECODE_SV
`define APEX_DECODE_SV
`include "core_uarch_pkg.vh"

// Combinational decoder for RV32IMAFDCB + Zicond + Zbc + Zicsr + Zifencei.
// Accepts an already-expanded 32-bit instruction alongside compressed metadata
// and the current mstatus.FS and fcsr.frm state so FP enable and dynamic
// rounding-mode legality are checked accurately.
module apex_decode (
    input  logic        valid_in,
    input  logic [31:0] instr,
    input  logic [31:0] raw_instr,
    input  logic        is_compressed,
    input  logic        rvc_illegal,
    input  logic [1:0]  mstatus_fs,
    input  logic [2:0]  fcsr_frm,
    output core_uarch_pkg::decoded_uop_t uop
);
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
    logic       fp_enabled;
    logic       rm_valid;

    assign opcode     = instr[6:0];
    assign rd         = instr[11:7];
    assign funct3     = instr[14:12];
    assign rs1        = instr[19:15];
    assign rs2        = instr[24:20];
    assign rs3        = instr[31:27];
    assign funct7     = instr[31:25];
    assign funct5     = instr[31:27];
    assign fmt        = instr[26:25];
    assign fp_enabled = (mstatus_fs != 2'b00);
    // Rounding mode 0..4 are static valid; 7 selects dynamic frm (valid if frm <= 4).
    assign rm_valid   = (funct3 <= 3'd4) || (funct3 == 3'd7 && fcsr_frm <= 3'd4);

    // Standard RISC-V immediate formats.
    logic [31:0] imm_i;
    logic [31:0] imm_s;
    logic [31:0] imm_b;
    logic [31:0] imm_u;
    logic [31:0] imm_j;

    assign imm_i = {{20{instr[31]}}, instr[31:20]};
    assign imm_s = {{20{instr[31]}}, instr[31:25], instr[11:7]};
    assign imm_b = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0};
    assign imm_u = {instr[31:12], 12'b0};
    assign imm_j = {{11{instr[31]}}, instr[31], instr[19:12], instr[20], instr[30:21], 1'b0};

    logic        csr_is_write;
    logic        csr_ro;
    logic        csr_fp;

    assign csr_is_write = (funct3[1:0] == 2'b01) || (rs1 != 5'd0);
    assign csr_ro       = (instr[31:30] == 2'b11);
    assign csr_fp       = (instr[31:20] == 12'h001) ||
                          (instr[31:20] == 12'h002) ||
                          (instr[31:20] == 12'h003);

    always_comb begin
        uop               = '0;
        uop.valid         = valid_in;
        uop.is_compressed = is_compressed;
        uop.raw_instr     = raw_instr;
        uop.rs1           = rs1;
        uop.rs2           = rs2;
        uop.rs3           = rs3;
        uop.rd            = rd;
        uop.csr_addr      = instr[31:20];
        uop.fp_rm         = funct3;
        uop.aq            = instr[26];
        uop.rl            = instr[25];

        if (!valid_in) begin
            uop.illegal = 1'b0;
        end
        else if (rvc_illegal) begin
            uop.illegal = 1'b1;
        end
        else begin
            case (opcode)
                7'b0110111: begin
                    // LUI
                    uop.fu          = FU_ALU;
                    uop.alu_op      = ALU_LUI;
                    uop.uses_imm    = 1'b1;
                    uop.op1_is_zero = 1'b1;
                    uop.imm         = imm_u;
                    uop.rd_write    = (rd != 5'd0);
                end

                7'b0010111: begin
                    // AUIPC
                    uop.fu        = FU_ALU;
                    uop.alu_op    = ALU_ADD;
                    uop.uses_imm  = 1'b1;
                    uop.op1_is_pc = 1'b1;
                    uop.imm       = imm_u;
                    uop.rd_write  = (rd != 5'd0);
                end

                7'b1101111: begin
                    // JAL
                    uop.fu        = FU_BRANCH;
                    uop.br_op     = BR_JAL;
                    uop.imm       = imm_j;
                    uop.rd_write  = (rd != 5'd0);
                end

                7'b1100111: begin
                    // JALR
                    if (funct3 != 3'b000) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fu       = FU_BRANCH;
                        uop.br_op    = BR_JALR;
                        uop.imm      = imm_i;
                        uop.rs1_used = 1'b1;
                        uop.rd_write = (rd != 5'd0);
                    end
                end

                7'b1100011: begin
                    // Conditional branches
                    uop.fu       = FU_BRANCH;
                    uop.imm      = imm_b;
                    uop.rs1_used = 1'b1;
                    uop.rs2_used = 1'b1;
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
                    uop.fu       = FU_LOAD;
                    uop.imm      = imm_i;
                    uop.rs1_used = 1'b1;
                    uop.rd_write = (rd != 5'd0);
                    case (funct3)
                        3'b000: begin
                            uop.mem_size = MEM_B;
                        end
                        3'b001: begin
                            uop.mem_size = MEM_H;
                        end
                        3'b010: begin
                            uop.mem_size = MEM_W;
                        end
                        3'b100: begin
                            uop.mem_size = MEM_BU;
                        end
                        3'b101: begin
                            uop.mem_size = MEM_HU;
                        end
                        default: begin
                            uop.illegal  = 1'b1;
                            uop.rd_write = 1'b0;
                        end
                    endcase
                end

                7'b0100011: begin
                    // Integer stores
                    uop.fu       = FU_STORE;
                    uop.imm      = imm_s;
                    uop.rs1_used = 1'b1;
                    uop.rs2_used = 1'b1;
                    case (funct3)
                        3'b000: begin
                            uop.mem_size = MEM_B;
                        end
                        3'b001: begin
                            uop.mem_size = MEM_H;
                        end
                        3'b010: begin
                            uop.mem_size = MEM_W;
                        end
                        default: begin
                            uop.illegal = 1'b1;
                        end
                    endcase
                end

                7'b0010011: begin
                    // OP-IMM (RV32I + Zbb + Zbs)
                    uop.fu       = FU_ALU;
                    uop.uses_imm = 1'b1;
                    uop.imm      = imm_i;
                    uop.rs1_used = 1'b1;
                    uop.rd_write = (rd != 5'd0);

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
                                    uop.alu_op = ALU_BSET; // BSETI
                                end
                                7'b0100100: begin
                                    uop.alu_op = ALU_BCLR; // BCLRI
                                end
                                7'b0110100: begin
                                    uop.alu_op = ALU_BINV; // BINVI
                                end
                                7'b0110000: begin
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
                                            uop.alu_op = ALU_SEXTB;
                                        end
                                        5'b00101: begin
                                            uop.alu_op = ALU_SEXTH;
                                        end
                                        default: begin
                                            uop.illegal  = 1'b1;
                                            uop.rd_write = 1'b0;
                                        end
                                    endcase
                                end
                                default: begin
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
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
                                    uop.alu_op = ALU_ROR; // RORI
                                end
                                7'b0100100: begin
                                    uop.alu_op = ALU_BEXT; // BEXTI
                                end
                                7'b0010100: begin
                                    if (rs2 == 5'b00111) begin
                                        uop.alu_op = ALU_ORCB;
                                    end
                                    else begin
                                        uop.illegal  = 1'b1;
                                        uop.rd_write = 1'b0;
                                    end
                                end
                                7'b0110100: begin
                                    if (rs2 == 5'b11000) begin
                                        uop.alu_op = ALU_REV8; // RV32 REV8
                                    end
                                    else begin
                                        uop.illegal  = 1'b1;
                                        uop.rd_write = 1'b0;
                                    end
                                end
                                default: begin
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
                                end
                            endcase
                        end
                    endcase
                end

                7'b0110011: begin
                    // OP (RV32I + M + Zba + Zbb + Zbs + Zbc + Zicond)
                    uop.rs1_used = 1'b1;
                    uop.rs2_used = 1'b1;
                    uop.rd_write = (rd != 5'd0);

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
                                    uop.alu_op = ALU_XNOR;
                                end
                                3'b101: begin
                                    uop.alu_op = ALU_SRA;
                                end
                                3'b110: begin
                                    uop.alu_op = ALU_ORN;
                                end
                                3'b111: begin
                                    uop.alu_op = ALU_ANDN;
                                end
                                default: begin
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
                                end
                            endcase
                        end

                        7'b0000001: begin
                            // M extension
                            if (!funct3[2]) begin
                                uop.fu = FU_MUL;
                            end
                            else begin
                                uop.fu = FU_DIV;
                            end
                            uop.muldiv_op = muldiv_op_t'({1'b0, funct3});
                        end

                        7'b0010000: begin
                            // Zba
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
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
                                end
                            endcase
                        end

                        7'b0000100: begin
                            // Zbb RV32 ZEXT.H
                            if (funct3 == 3'b100 && rs2 == 5'd0) begin
                                uop.fu       = FU_ALU;
                                uop.alu_op   = ALU_ZEXTH;
                                uop.rs2_used = 1'b0;
                            end
                            else begin
                                uop.illegal  = 1'b1;
                                uop.rd_write = 1'b0;
                            end
                        end

                        7'b0000101: begin
                            // Zbc (CLMUL/CLMULR/CLMULH -> 2-cycle multiplier) + Zbb (MIN/MINU/MAX/MAXU -> ALU)
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b001: begin
                                    uop.fu        = FU_MUL;
                                    uop.muldiv_op = MD_CLMUL;
                                end
                                3'b010: begin
                                    uop.fu        = FU_MUL;
                                    uop.muldiv_op = MD_CLMULR;
                                end
                                3'b011: begin
                                    uop.fu        = FU_MUL;
                                    uop.muldiv_op = MD_CLMULH;
                                end
                                3'b100: begin
                                    uop.alu_op = ALU_MIN;
                                end
                                3'b101: begin
                                    uop.alu_op = ALU_MINU;
                                end
                                3'b110: begin
                                    uop.alu_op = ALU_MAX;
                                end
                                3'b111: begin
                                    uop.alu_op = ALU_MAXU;
                                end
                                default: begin
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
                                end
                            endcase
                        end

                        7'b0000111: begin
                            // Zicond
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b101: begin
                                    uop.alu_op = ALU_CZERO_EQZ;
                                end
                                3'b111: begin
                                    uop.alu_op = ALU_CZERO_NEZ;
                                end
                                default: begin
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
                                end
                            endcase
                        end

                        7'b0010100: begin
                            // Zbs BSET
                            if (funct3 == 3'b001) begin
                                uop.fu     = FU_ALU;
                                uop.alu_op = ALU_BSET;
                            end
                            else begin
                                uop.illegal  = 1'b1;
                                uop.rd_write = 1'b0;
                            end
                        end

                        7'b0100100: begin
                            // Zbs BCLR / BEXT
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b001: begin
                                    uop.alu_op = ALU_BCLR;
                                end
                                3'b101: begin
                                    uop.alu_op = ALU_BEXT;
                                end
                                default: begin
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
                                end
                            endcase
                        end

                        7'b0110000: begin
                            // Zbb ROL / ROR
                            uop.fu = FU_ALU;
                            case (funct3)
                                3'b001: begin
                                    uop.alu_op = ALU_ROL;
                                end
                                3'b101: begin
                                    uop.alu_op = ALU_ROR;
                                end
                                default: begin
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
                                end
                            endcase
                        end

                        7'b0110100: begin
                            // Zbs BINV
                            if (funct3 == 3'b001) begin
                                uop.fu     = FU_ALU;
                                uop.alu_op = ALU_BINV;
                            end
                            else begin
                                uop.illegal  = 1'b1;
                                uop.rd_write = 1'b0;
                            end
                        end

                        default: begin
                            uop.illegal  = 1'b1;
                            uop.rd_write = 1'b0;
                        end
                    endcase
                end

                7'b0001111: begin
                    // MISC-MEM: FENCE and FENCE.I
                    uop.fu = FU_SYS;
                    if (funct3 == 3'b000) begin
                        // FENCE with I/O pred or succ bits cleans dirty D-cache lines to RAM
                        // for reset/DMA/ROM visibility; memory-only FENCE relies on MESI coherence.
                        uop.sys_op = ((instr[27:26] != 2'b00) || (instr[23:22] != 2'b00))
                                   ? SYS_FENCE_IO : SYS_FENCE;
                    end
                    else if (funct3 == 3'b001) begin
                        uop.sys_op = SYS_FENCE_I;
                    end
                    else begin
                        uop.illegal = 1'b1;
                    end
                end

                7'b0101111: begin
                    // A extension (LR.W, SC.W, AMO*.W)
                    if (funct3 != 3'b010) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fu       = FU_ATOMIC;
                        uop.mem_size = MEM_W;
                        uop.rs1_used = 1'b1;
                        uop.rd_write = (rd != 5'd0);
                        case (funct5)
                            5'b00010: begin
                                if (rs2 != 5'd0) begin
                                    uop.illegal  = 1'b1;
                                    uop.rd_write = 1'b0;
                                end
                                else begin
                                    uop.amo_op = AMO_LR;
                                end
                            end
                            5'b00011: begin
                                uop.amo_op   = AMO_SC;
                                uop.rs2_used = 1'b1;
                            end
                            5'b00001: begin
                                uop.amo_op   = AMO_SWAP;
                                uop.rs2_used = 1'b1;
                            end
                            5'b00000: begin
                                uop.amo_op   = AMO_ADD;
                                uop.rs2_used = 1'b1;
                            end
                            5'b00100: begin
                                uop.amo_op   = AMO_XOR;
                                uop.rs2_used = 1'b1;
                            end
                            5'b01100: begin
                                uop.amo_op   = AMO_AND;
                                uop.rs2_used = 1'b1;
                            end
                            5'b01000: begin
                                uop.amo_op   = AMO_OR;
                                uop.rs2_used = 1'b1;
                            end
                            5'b10000: begin
                                uop.amo_op   = AMO_MIN;
                                uop.rs2_used = 1'b1;
                            end
                            5'b10100: begin
                                uop.amo_op   = AMO_MAX;
                                uop.rs2_used = 1'b1;
                            end
                            5'b11000: begin
                                uop.amo_op   = AMO_MINU;
                                uop.rs2_used = 1'b1;
                            end
                            5'b11100: begin
                                uop.amo_op   = AMO_MAXU;
                                uop.rs2_used = 1'b1;
                            end
                            default: begin
                                uop.illegal  = 1'b1;
                                uop.rd_write = 1'b0;
                            end
                        endcase
                    end
                end

                7'b1110011: begin
                    // SYSTEM: ECALL, EBREAK, MRET, WFI, CSR*
                    uop.fu = FU_SYS;
                    if (funct3 == 3'b000) begin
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
                    else if (funct3 == 3'b100) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        if (!csr_implemented(instr[31:20]) || (csr_ro && csr_is_write) ||
                                (csr_fp && !fp_enabled)) begin
                            uop.illegal = 1'b1;
                        end
                        else begin
                            uop.rd_write = (rd != 5'd0);
                            uop.rs1_used = !funct3[2];
                            uop.imm      = {27'd0, rs1};
                            case (funct3)
                                3'b001: begin
                                    uop.sys_op = SYS_CSRRW;
                                end
                                3'b010: begin
                                    uop.sys_op = SYS_CSRRS;
                                end
                                3'b011: begin
                                    uop.sys_op = SYS_CSRRC;
                                end
                                3'b101: begin
                                    uop.sys_op = SYS_CSRRWI;
                                end
                                3'b110: begin
                                    uop.sys_op = SYS_CSRRSI;
                                end
                                3'b111: begin
                                    uop.sys_op = SYS_CSRRCI;
                                end
                                default: begin
                                    uop.illegal = 1'b1;
                                end
                            endcase
                        end
                    end
                end

                7'b0000111: begin
                    // LOAD-FP: FLW / FLD
                    if (!fp_enabled || !(funct3 inside {3'b010, 3'b011})) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fu        = FU_LOAD;
                        uop.imm       = imm_i;
                        uop.rs1_used  = 1'b1;
                        uop.rd_write  = 1'b1;
                        uop.rd_is_fp  = 1'b1;
                        uop.fp_double = (funct3 == 3'b011);
                        uop.mem_size  = (funct3 == 3'b011) ? MEM_D : MEM_W;
                    end
                end

                7'b0100111: begin
                    // STORE-FP: FSW / FSD
                    if (!fp_enabled || !(funct3 inside {3'b010, 3'b011})) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fu        = FU_STORE;
                        uop.imm       = imm_s;
                        uop.rs1_used  = 1'b1;
                        uop.rs2_used  = 1'b1;
                        uop.rs2_is_fp = 1'b1;
                        uop.fp_double = (funct3 == 3'b011);
                        uop.mem_size  = (funct3 == 3'b011) ? MEM_D : MEM_W;
                    end
                end

                7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin
                    // FMA: FMADD, FMSUB, FNMSUB, FNMADD (S and D)
                    if (!fp_enabled || fmt[1] || !rm_valid) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fu        = FU_FPU_FMA;
                        uop.fp_double = fmt[0];
                        uop.rs1_used  = 1'b1;
                        uop.rs2_used  = 1'b1;
                        uop.rs3_used  = 1'b1;
                        uop.rs1_is_fp = 1'b1;
                        uop.rs2_is_fp = 1'b1;
                        uop.rd_write  = 1'b1;
                        uop.rd_is_fp  = 1'b1;
                        case (opcode[3:2])
                            2'b00: begin
                                uop.fpu_op = FPU_FMADD;
                            end
                            2'b01: begin
                                uop.fpu_op = FPU_FMSUB;
                            end
                            2'b10: begin
                                uop.fpu_op = FPU_FNMSUB;
                            end
                            2'b11: begin
                                uop.fpu_op = FPU_FNMADD;
                            end
                        endcase
                    end
                end

                7'b1010011: begin
                    // OP-FP (F and D)
                    if (!fp_enabled || fmt[1]) begin
                        uop.illegal = 1'b1;
                    end
                    else begin
                        uop.fp_double = fmt[0];
                        case (funct5)
                            5'b00000, 5'b00001, 5'b00010: begin
                                // FADD, FSUB, FMUL
                                if (!rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fu        = FU_FPU_FMA;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs2_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rs2_is_fp = 1'b1;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
                                    if (funct5 == 5'b00000) begin
                                        uop.fpu_op = FPU_FADD;
                                    end
                                    else if (funct5 == 5'b00001) begin
                                        uop.fpu_op = FPU_FSUB;
                                    end
                                    else begin
                                        uop.fpu_op = FPU_FMUL;
                                    end
                                end
                            end

                            5'b00011: begin
                                // FDIV
                                if (!rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fu        = FU_FPU_DIV;
                                    uop.fpu_op    = FPU_FDIV;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs2_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rs2_is_fp = 1'b1;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
                                end
                            end

                            5'b01011: begin
                                // FSQRT
                                if (rs2 != 5'd0 || !rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fu        = FU_FPU_DIV;
                                    uop.fpu_op    = FPU_FSQRT;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
                                end
                            end

                            5'b00100: begin
                                // FSGNJ / FSGNJN / FSGNJX
                                if (funct3 > 3'd2) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fu        = FU_FPU_FAST;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs2_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rs2_is_fp = 1'b1;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
                                    if (funct3 == 3'd0) begin
                                        uop.fpu_op = FPU_FSGNJ;
                                    end
                                    else if (funct3 == 3'd1) begin
                                        uop.fpu_op = FPU_FSGNJN;
                                    end
                                    else begin
                                        uop.fpu_op = FPU_FSGNJX;
                                    end
                                end
                            end

                            5'b00101: begin
                                // FMIN / FMAX
                                if (funct3 > 3'd1) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fu        = FU_FPU_FAST;
                                    uop.fpu_op    = funct3[0] ? FPU_FMAX : FPU_FMIN;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs2_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rs2_is_fp = 1'b1;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
                                end
                            end

                            5'b01000: begin
                                // FCVT.S.D (fmt=00, rs2=00001) and FCVT.D.S (fmt=01, rs2=00000)
                                if (!rm_valid) begin
                                    uop.illegal = 1'b1;
                                end
                                else if (!fmt[0] && rs2 == 5'd1) begin
                                    uop.fu        = FU_FPU_CVT;
                                    uop.fpu_op    = FPU_FCVT_S_D;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
                                end
                                else if (fmt[0] && rs2 == 5'd0) begin
                                    uop.fu        = FU_FPU_CVT;
                                    uop.fpu_op    = FPU_FCVT_D_S;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b10100: begin
                                // FLE / FLT / FEQ -> INT rd
                                if (funct3 > 3'd2) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fu        = FU_FPU_FAST;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs2_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rs2_is_fp = 1'b1;
                                    uop.rd_write  = (rd != 5'd0);
                                    uop.rd_is_fp  = 1'b0;
                                    if (funct3 == 3'd0) begin
                                        uop.fpu_op = FPU_FLE;
                                    end
                                    else if (funct3 == 3'd1) begin
                                        uop.fpu_op = FPU_FLT;
                                    end
                                    else begin
                                        uop.fpu_op = FPU_FEQ;
                                    end
                                end
                            end

                            5'b11000: begin
                                // FCVT.W.S/D, FCVT.WU.S/D -> INT rd
                                if (!rm_valid || rs2 > 5'd1) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fu        = FU_FPU_CVT;
                                    uop.fpu_op    = rs2[0] ? FPU_FCVT_WU_F : FPU_FCVT_W_F;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rd_write  = (rd != 5'd0);
                                    uop.rd_is_fp  = 1'b0;
                                end
                            end

                            5'b11010: begin
                                // FCVT.S/D.W, FCVT.S/D.WU -> FP rd
                                if (!rm_valid || rs2 > 5'd1) begin
                                    uop.illegal = 1'b1;
                                end
                                else begin
                                    uop.fu        = FU_FPU_CVT;
                                    uop.fpu_op    = rs2[0] ? FPU_FCVT_F_WU : FPU_FCVT_F_W;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b0;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
                                end
                            end

                            5'b11100: begin
                                // FMV.X.W (fmt=00, rm=000) and FCLASS.S/D (rm=001)
                                if (rs2 != 5'd0) begin
                                    uop.illegal = 1'b1;
                                end
                                else if (!fmt[0] && funct3 == 3'b000) begin
                                    uop.fu        = FU_FPU_FAST;
                                    uop.fpu_op    = FPU_FMV_X_W;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rd_write  = (rd != 5'd0);
                                    uop.rd_is_fp  = 1'b0;
                                end
                                else if (funct3 == 3'b001) begin
                                    uop.fu        = FU_FPU_FAST;
                                    uop.fpu_op    = FPU_FCLASS;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b1;
                                    uop.rd_write  = (rd != 5'd0);
                                    uop.rd_is_fp  = 1'b0;
                                end
                                else begin
                                    uop.illegal = 1'b1;
                                end
                            end

                            5'b11110: begin
                                // FMV.W.X (fmt=00, rs2=0, rm=000)
                                if (!fmt[0] && rs2 == 5'd0 && funct3 == 3'b000) begin
                                    uop.fu        = FU_FPU_FAST;
                                    uop.fpu_op    = FPU_FMV_W_X;
                                    uop.rs1_used  = 1'b1;
                                    uop.rs1_is_fp = 1'b0;
                                    uop.rd_write  = 1'b1;
                                    uop.rd_is_fp  = 1'b1;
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

                default: begin
                    uop.illegal = 1'b1;
                end
            endcase
        end

        // Suppress register effects on illegal instructions.
        if (uop.illegal) begin
            uop.rd_write = 1'b0;
            uop.rs1_used = 1'b0;
            uop.rs2_used = 1'b0;
            uop.rs3_used = 1'b0;
        end
    end
endmodule
`endif
