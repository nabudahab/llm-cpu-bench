`include "vortex_pkg.vh"

// Full RV32IMAFDC_Zicsr_Zifencei_Zba_Zbb_Zbc_Zbs_Zbkb_Zicond_Zfa_Zcb_Zihintpause
// instruction decoder. Accepts a 32-bit instruction (already expanded from C/Zcb
// when is_compressed=1) together with c_illegal, mstatus_fs and frm.
// Checks FP enable (mstatus.FS != 0) and rounding-mode legality; illegal traps
// suppress all side effects.
module vortex_decode (
    input  logic [31:0]      inst,
    input  logic             is_compressed,
    input  logic             c_illegal,
    input  logic [1:0]       mstatus_fs,
    input  logic [2:0]       frm,
    output vortex_pkg::uop_t uop
);
    import vortex_pkg::*;

    logic [6:0]  opcode;
    logic [4:0]  rd;
    logic [2:0]  f3;
    logic [4:0]  rs1;
    logic [4:0]  rs2;
    logic [4:0]  rs3;
    logic [6:0]  f7;
    logic [11:0] imm_i_raw;
    logic [31:0] imm_i;
    logic [31:0] imm_s;
    logic [31:0] imm_b;
    logic [31:0] imm_u;
    logic [31:0] imm_j;
    logic        fp_enabled;
    logic [2:0]  eff_rm;
    logic        rm_illegal;

    assign opcode    = inst[6:0];
    assign rd        = inst[11:7];
    assign f3        = inst[14:12];
    assign rs1       = inst[19:15];
    assign rs2       = inst[24:20];
    assign rs3       = inst[31:27];
    assign f7        = inst[31:25];
    assign imm_i_raw = inst[31:20];

    assign imm_i = {{20{inst[31]}}, inst[31:20]};
    assign imm_s = {{20{inst[31]}}, inst[31:25], inst[11:7]};
    assign imm_b = {{19{inst[31]}}, inst[31], inst[7], inst[30:25], inst[11:8], 1'b0};
    assign imm_u = {inst[31:12], 12'd0};
    assign imm_j = {{11{inst[31]}}, inst[31], inst[19:12], inst[20], inst[30:21], 1'b0};

    assign fp_enabled = mstatus_fs != 2'b00;
    assign eff_rm     = (f3 == RM_DYN) ? frm : f3;
    assign rm_illegal = (f3 == 3'b101) || (f3 == 3'b110) ||
                        ((f3 == RM_DYN) && (frm >= 3'b101));

    always_comb begin
        uop               = '0;
        uop.illegal       = 1'b1;
        uop.is_compressed = is_compressed;
        uop.rs1           = rs1;
        uop.rs2           = rs2;
        uop.rs3           = rs3;
        uop.rd            = rd;
        uop.fp_rm         = eff_rm;
        uop.csr_addr      = imm_i_raw;

        if (!c_illegal && inst[1:0] == 2'b11) begin
            case (opcode)
                7'b0110111: begin
                    // LUI
                    uop.illegal = 1'b0;
                    uop.unit    = EU_ALU;
                    uop.alu_op  = ALU_LUI;
                    uop.use_imm = 1'b1;
                    uop.imm     = imm_u;
                    uop.rd_wr   = rd != 5'd0;
                end

                7'b0010111: begin
                    // AUIPC
                    uop.illegal = 1'b0;
                    uop.unit    = EU_ALU;
                    uop.alu_op  = ALU_ADD;
                    uop.op_a_pc = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm     = imm_u;
                    uop.rd_wr   = rd != 5'd0;
                end

                7'b1101111: begin
                    // JAL
                    uop.illegal = 1'b0;
                    uop.unit    = EU_BR;
                    uop.br_op   = BR_JAL;
                    uop.imm     = imm_j;
                    uop.rd_wr   = rd != 5'd0;
                end

                7'b1100111: begin
                    // JALR
                    if (f3 == 3'b000) begin
                        uop.illegal = 1'b0;
                        uop.unit    = EU_BR;
                        uop.br_op   = BR_JALR;
                        uop.use_rs1 = 1'b1;
                        uop.imm     = imm_i;
                        uop.rd_wr   = rd != 5'd0;
                    end
                end

                7'b1100011: begin
                    // Branches
                    uop.unit    = EU_BR;
                    uop.use_rs1 = 1'b1;
                    uop.use_rs2 = 1'b1;
                    uop.imm     = imm_b;
                    case (f3)
                        3'b000: begin uop.br_op = BR_BEQ;  uop.illegal = 1'b0; end
                        3'b001: begin uop.br_op = BR_BNE;  uop.illegal = 1'b0; end
                        3'b100: begin uop.br_op = BR_BLT;  uop.illegal = 1'b0; end
                        3'b101: begin uop.br_op = BR_BGE;  uop.illegal = 1'b0; end
                        3'b110: begin uop.br_op = BR_BLTU; uop.illegal = 1'b0; end
                        3'b111: begin uop.br_op = BR_BGEU; uop.illegal = 1'b0; end
                        default: begin end
                    endcase
                end

                7'b0000011: begin
                    // Integer Loads
                    uop.unit    = EU_LSU;
                    uop.lsu_op  = LSU_LOAD;
                    uop.use_rs1 = 1'b1;
                    uop.imm     = imm_i;
                    uop.rd_wr   = rd != 5'd0;
                    case (f3)
                        3'b000: begin uop.lsu_size = SIZE_B; uop.lsu_unsigned = 1'b0; uop.illegal = 1'b0; end
                        3'b001: begin uop.lsu_size = SIZE_H; uop.lsu_unsigned = 1'b0; uop.illegal = 1'b0; end
                        3'b010: begin uop.lsu_size = SIZE_W; uop.lsu_unsigned = 1'b0; uop.illegal = 1'b0; end
                        3'b100: begin uop.lsu_size = SIZE_B; uop.lsu_unsigned = 1'b1; uop.illegal = 1'b0; end
                        3'b101: begin uop.lsu_size = SIZE_H; uop.lsu_unsigned = 1'b1; uop.illegal = 1'b0; end
                        default: begin end
                    endcase
                end

                7'b0100011: begin
                    // Integer Stores
                    uop.unit    = EU_LSU;
                    uop.lsu_op  = LSU_STORE;
                    uop.use_rs1 = 1'b1;
                    uop.use_rs2 = 1'b1;
                    uop.imm     = imm_s;
                    case (f3)
                        3'b000: begin uop.lsu_size = SIZE_B; uop.illegal = 1'b0; end
                        3'b001: begin uop.lsu_size = SIZE_H; uop.illegal = 1'b0; end
                        3'b010: begin uop.lsu_size = SIZE_W; uop.illegal = 1'b0; end
                        default: begin end
                    endcase
                end

                7'b0010011: begin
                    // OP-IMM (I + Zbb + Zbs + Zbkb)
                    uop.unit    = EU_ALU;
                    uop.use_rs1 = 1'b1;
                    uop.use_imm = 1'b1;
                    uop.imm     = imm_i;
                    uop.rd_wr   = rd != 5'd0;
                    case (f3)
                        3'b000: begin uop.alu_op = ALU_ADD;  uop.illegal = 1'b0; end
                        3'b010: begin uop.alu_op = ALU_SLT;  uop.illegal = 1'b0; end
                        3'b011: begin uop.alu_op = ALU_SLTU; uop.illegal = 1'b0; end
                        3'b100: begin uop.alu_op = ALU_XOR;  uop.illegal = 1'b0; end
                        3'b110: begin uop.alu_op = ALU_OR;   uop.illegal = 1'b0; end
                        3'b111: begin uop.alu_op = ALU_AND;  uop.illegal = 1'b0; end

                        3'b001: begin
                            case (f7)
                                7'b0000000: begin uop.alu_op = ALU_SLL;  uop.illegal = 1'b0; end
                                7'b0010100: begin uop.alu_op = ALU_BSET; uop.illegal = 1'b0; end
                                7'b0100100: begin uop.alu_op = ALU_BCLR; uop.illegal = 1'b0; end
                                7'b0110100: begin uop.alu_op = ALU_BINV; uop.illegal = 1'b0; end
                                7'b0000100: begin
                                    if (rs2 == 5'b01111) begin
                                        uop.alu_op  = ALU_ZIP;
                                        uop.illegal = 1'b0;
                                    end
                                end
                                7'b0110000: begin
                                    case (rs2)
                                        5'b00000: begin uop.alu_op = ALU_CLZ;    uop.illegal = 1'b0; end
                                        5'b00001: begin uop.alu_op = ALU_CTZ;    uop.illegal = 1'b0; end
                                        5'b00010: begin uop.alu_op = ALU_CPOP;   uop.illegal = 1'b0; end
                                        5'b00100: begin uop.alu_op = ALU_SEXT_B; uop.illegal = 1'b0; end
                                        5'b00101: begin uop.alu_op = ALU_SEXT_H; uop.illegal = 1'b0; end
                                        default: begin end
                                    endcase
                                end
                                default: begin end
                            endcase
                        end

                        3'b101: begin
                            case (f7)
                                7'b0000000: begin uop.alu_op = ALU_SRL;  uop.illegal = 1'b0; end
                                7'b0100000: begin uop.alu_op = ALU_SRA;  uop.illegal = 1'b0; end
                                7'b0110000: begin uop.alu_op = ALU_ROR;  uop.illegal = 1'b0; end
                                7'b0100100: begin uop.alu_op = ALU_BEXT; uop.illegal = 1'b0; end
                                7'b0010100: begin
                                    if (rs2 == 5'b00111) begin
                                        uop.alu_op  = ALU_ORC_B;
                                        uop.illegal = 1'b0;
                                    end
                                end
                                7'b0110100: begin
                                    if (rs2 == 5'b11000) begin
                                        uop.alu_op  = ALU_REV8;
                                        uop.illegal = 1'b0;
                                    end
                                    else if (rs2 == 5'b00111) begin
                                        uop.alu_op  = ALU_BREV8;
                                        uop.illegal = 1'b0;
                                    end
                                end
                                7'b0000100: begin
                                    if (rs2 == 5'b01111) begin
                                        uop.alu_op  = ALU_UNZIP;
                                        uop.illegal = 1'b0;
                                    end
                                end
                                default: begin end
                            endcase
                        end
                    endcase
                end

                7'b0110011: begin
                    // OP (I + M + Zba + Zbb + Zbc + Zbs + Zbkb + Zicond)
                    uop.use_rs1 = 1'b1;
                    uop.use_rs2 = 1'b1;
                    uop.rd_wr   = rd != 5'd0;
                    case (f7)
                        7'b0000000: begin
                            uop.unit    = EU_ALU;
                            uop.illegal = 1'b0;
                            case (f3)
                                3'b000: begin uop.alu_op = ALU_ADD;  end
                                3'b001: begin uop.alu_op = ALU_SLL;  end
                                3'b010: begin uop.alu_op = ALU_SLT;  end
                                3'b011: begin uop.alu_op = ALU_SLTU; end
                                3'b100: begin uop.alu_op = ALU_XOR;  end
                                3'b101: begin uop.alu_op = ALU_SRL;  end
                                3'b110: begin uop.alu_op = ALU_OR;   end
                                3'b111: begin uop.alu_op = ALU_AND;  end
                            endcase
                        end

                        7'b0100000: begin
                            uop.unit = EU_ALU;
                            case (f3)
                                3'b000: begin uop.alu_op = ALU_SUB;  uop.illegal = 1'b0; end
                                3'b100: begin uop.alu_op = ALU_XNOR; uop.illegal = 1'b0; end
                                3'b101: begin uop.alu_op = ALU_SRA;  uop.illegal = 1'b0; end
                                3'b110: begin uop.alu_op = ALU_ORN;  uop.illegal = 1'b0; end
                                3'b111: begin uop.alu_op = ALU_ANDN; uop.illegal = 1'b0; end
                                default: begin end
                            endcase
                        end

                        7'b0000001: begin
                            // RV32M
                            uop.illegal = 1'b0;
                            if (!f3[2]) begin
                                uop.unit   = EU_MUL;
                                uop.mul_op = mul_op_t'(f3[1:0]);
                            end
                            else begin
                                uop.unit   = EU_DIV;
                                uop.div_op = div_op_t'(f3[1:0]);
                            end
                        end

                        7'b0010000: begin
                            // Zba
                            uop.unit = EU_ALU;
                            case (f3)
                                3'b010: begin uop.alu_op = ALU_SH1ADD; uop.illegal = 1'b0; end
                                3'b100: begin uop.alu_op = ALU_SH2ADD; uop.illegal = 1'b0; end
                                3'b110: begin uop.alu_op = ALU_SH3ADD; uop.illegal = 1'b0; end
                                default: begin end
                            endcase
                        end

                        7'b0000101: begin
                            // Zbb MIN/MAX and Zbc CLMUL/CLMULR/CLMULH
                            case (f3)
                                3'b001: begin uop.unit = EU_CLMUL; uop.clmul_op = CLMUL_LO; uop.illegal = 1'b0; end
                                3'b010: begin uop.unit = EU_CLMUL; uop.clmul_op = CLMUL_R;  uop.illegal = 1'b0; end
                                3'b011: begin uop.unit = EU_CLMUL; uop.clmul_op = CLMUL_HI; uop.illegal = 1'b0; end
                                3'b100: begin uop.unit = EU_ALU;   uop.alu_op   = ALU_MIN;  uop.illegal = 1'b0; end
                                3'b101: begin uop.unit = EU_ALU;   uop.alu_op   = ALU_MINU; uop.illegal = 1'b0; end
                                3'b110: begin uop.unit = EU_ALU;   uop.alu_op   = ALU_MAX;  uop.illegal = 1'b0; end
                                3'b111: begin uop.unit = EU_ALU;   uop.alu_op   = ALU_MAXU; uop.illegal = 1'b0; end
                                default: begin end
                            endcase
                        end

                        7'b0110000: begin
                            // Zbb ROL/ROR
                            uop.unit = EU_ALU;
                            if (f3 == 3'b001) begin
                                uop.alu_op  = ALU_ROL;
                                uop.illegal = 1'b0;
                            end
                            else if (f3 == 3'b101) begin
                                uop.alu_op  = ALU_ROR;
                                uop.illegal = 1'b0;
                            end
                        end

                        7'b0000100: begin
                            // Zbkb PACK (also Zbb ZEXT.H when rs2=0) and PACKH
                            uop.unit = EU_ALU;
                            if (f3 == 3'b100) begin
                                uop.alu_op  = ALU_PACK;
                                uop.illegal = 1'b0;
                            end
                            else if (f3 == 3'b111) begin
                                uop.alu_op  = ALU_PACKH;
                                uop.illegal = 1'b0;
                            end
                        end

                        7'b0010100: begin
                            // Zbs BSET
                            if (f3 == 3'b001) begin
                                uop.unit    = EU_ALU;
                                uop.alu_op  = ALU_BSET;
                                uop.illegal = 1'b0;
                            end
                        end

                        7'b0100100: begin
                            // Zbs BCLR / BEXT
                            uop.unit = EU_ALU;
                            if (f3 == 3'b001) begin
                                uop.alu_op  = ALU_BCLR;
                                uop.illegal = 1'b0;
                            end
                            else if (f3 == 3'b101) begin
                                uop.alu_op  = ALU_BEXT;
                                uop.illegal = 1'b0;
                            end
                        end

                        7'b0110100: begin
                            // Zbs BINV
                            if (f3 == 3'b001) begin
                                uop.unit    = EU_ALU;
                                uop.alu_op  = ALU_BINV;
                                uop.illegal = 1'b0;
                            end
                        end

                        7'b0000111: begin
                            // Zicond CZERO.EQZ / CZERO.NEZ
                            uop.unit = EU_ALU;
                            if (f3 == 3'b101) begin
                                uop.alu_op  = ALU_CZERO_EQZ;
                                uop.illegal = 1'b0;
                            end
                            else if (f3 == 3'b111) begin
                                uop.alu_op  = ALU_CZERO_NEZ;
                                uop.illegal = 1'b0;
                            end
                        end

                        default: begin end
                    endcase
                end

                7'b0001111: begin
                    // MISC-MEM: FENCE (incl. PAUSE) and FENCE.I
                    uop.unit = EU_SYS;
                    if (f3 == 3'b000) begin
                        uop.illegal = 1'b0;
                        if (inst == 32'h0100_000f) begin
                            uop.sys_op = SYS_PAUSE;
                        end
                        else begin
                            uop.sys_op = SYS_FENCE;
                            uop.imm    = {24'd0, inst[27:20]};
                        end
                    end
                    else if (f3 == 3'b001) begin
                        uop.illegal = 1'b0;
                        uop.sys_op  = SYS_FENCE_I;
                    end
                end

                7'b0101111: begin
                    // RV32A Atomics (f3 == 010)
                    if (f3 == 3'b010) begin
                        uop.unit     = EU_LSU;
                        uop.lsu_size = SIZE_W;
                        uop.use_rs1  = 1'b1;
                        uop.rd_wr    = rd != 5'd0;
                        case (inst[31:27])
                            5'b00010: begin
                                if (rs2 == 5'd0) begin
                                    uop.lsu_op  = LSU_LR;
                                    uop.illegal = 1'b0;
                                end
                            end
                            5'b00011: begin uop.lsu_op = LSU_SC;  uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b00001: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_SWAP; uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b00000: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_ADD;  uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b00100: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_XOR;  uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b01100: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_AND;  uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b01000: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_OR;   uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b10000: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_MIN;  uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b10100: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_MAX;  uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b11000: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_MINU; uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            5'b11100: begin uop.lsu_op = LSU_AMO; uop.amo_op = AMO_MAXU; uop.use_rs2 = 1'b1; uop.illegal = 1'b0; end
                            default: begin end
                        endcase
                    end
                end

                7'b1110011: begin
                    // SYSTEM
                    case (f3)
                        3'b000: begin
                            uop.unit = EU_SYS;
                            if (inst == 32'h0000_0073) begin
                                uop.sys_op  = SYS_ECALL;
                                uop.illegal = 1'b0;
                            end
                            else if (inst == 32'h0010_0073) begin
                                uop.sys_op  = SYS_EBREAK;
                                uop.illegal = 1'b0;
                            end
                            else if (inst == 32'h3020_0073) begin
                                uop.sys_op  = SYS_MRET;
                                uop.illegal = 1'b0;
                            end
                            else if (inst == 32'h1050_0073) begin
                                uop.sys_op  = SYS_WFI;
                                uop.illegal = 1'b0;
                            end
                        end

                        3'b001, 3'b010, 3'b011, 3'b101, 3'b110, 3'b111: begin
                            uop.unit     = EU_CSR;
                            uop.csr_imm  = f3[2];
                            uop.use_rs1  = !f3[2];
                            uop.imm      = {27'd0, rs1};
                            uop.rd_wr    = rd != 5'd0;
                            uop.illegal  = 1'b0;
                            case (f3[1:0])
                                2'b01: begin uop.sys_op = SYS_CSRRW; end
                                2'b10: begin uop.sys_op = SYS_CSRRS; end
                                2'b11: begin uop.sys_op = SYS_CSRRC; end
                                default: begin uop.illegal = 1'b1; end
                            endcase
                            // FP CSRs (fflags=0x001, frm=0x002, fcsr=0x003) require mstatus.FS != 0.
                            if (imm_i_raw inside {12'h001, 12'h002, 12'h003}) begin
                                uop.is_fp_op = 1'b1;
                                if (!fp_enabled) begin
                                    uop.illegal = 1'b1;
                                end
                            end
                        end

                        default: begin end
                    endcase
                end

                7'b0000111: begin
                    // FLW / FLD
                    if (fp_enabled && (f3 == 3'b010 || f3 == 3'b011)) begin
                        uop.illegal     = 1'b0;
                        uop.is_fp_op    = 1'b1;
                        uop.modifies_fp = 1'b1;
                        uop.unit        = EU_LSU;
                        uop.lsu_op      = LSU_LOAD;
                        uop.lsu_size    = (f3 == 3'b011) ? SIZE_D : SIZE_W;
                        uop.fp_double   = (f3 == 3'b011);
                        uop.use_rs1     = 1'b1;
                        uop.imm         = imm_i;
                        uop.rd_wr       = 1'b1;
                        uop.rd_fp       = 1'b1;
                    end
                end

                7'b0100111: begin
                    // FSW / FSD
                    if (fp_enabled && (f3 == 3'b010 || f3 == 3'b011)) begin
                        uop.illegal   = 1'b0;
                        uop.is_fp_op  = 1'b1;
                        uop.unit      = EU_LSU;
                        uop.lsu_op    = LSU_STORE;
                        uop.lsu_size  = (f3 == 3'b011) ? SIZE_D : SIZE_W;
                        uop.fp_double = (f3 == 3'b011);
                        uop.use_rs1   = 1'b1;
                        uop.use_rs2   = 1'b1;
                        uop.rs2_fp    = 1'b1;
                        uop.imm       = imm_s;
                    end
                end

                7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin
                    // FMADD / FMSUB / FNMSUB / FNMADD (.S / .D)
                    if (fp_enabled && !rm_illegal && (inst[26:25] == 2'b00 || inst[26:25] == 2'b01)) begin
                        uop.illegal     = 1'b0;
                        uop.is_fp_op    = 1'b1;
                        uop.modifies_fp = 1'b1;
                        uop.fp_double   = inst[25];
                        uop.unit        = inst[25] ? EU_FPU_FMA64 : EU_FPU_FMA32;
                        uop.use_rs1     = 1'b1;
                        uop.use_rs2     = 1'b1;
                        uop.use_rs3     = 1'b1;
                        uop.rs1_fp      = 1'b1;
                        uop.rs2_fp      = 1'b1;
                        uop.rs3_fp      = 1'b1;
                        uop.rd_wr       = 1'b1;
                        uop.rd_fp       = 1'b1;
                        case (opcode[3:2])
                            2'b00: begin uop.fma_op = FMA_MADD;  end
                            2'b01: begin uop.fma_op = FMA_MSUB;  end
                            2'b10: begin uop.fma_op = FMA_NMSUB; end
                            2'b11: begin uop.fma_op = FMA_NMADD; end
                        endcase
                    end
                end

                7'b1010011: begin
                    // OP-FP (F + D + Zfa)
                    if (fp_enabled && (inst[26:25] == 2'b00 || inst[26:25] == 2'b01)) begin
                        uop.is_fp_op  = 1'b1;
                        uop.fp_double = inst[25];
                        case (inst[31:27])
                            5'b00000, 5'b00001, 5'b00010: begin
                                // FADD / FSUB / FMUL
                                if (!rm_illegal) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = inst[25] ? EU_FPU_FMA64 : EU_FPU_FMA32;
                                    uop.fma_op      = (inst[28:27] == 2'b00) ? FMA_ADD :
                                                      (inst[28:27] == 2'b01) ? FMA_SUB : FMA_MUL;
                                    uop.use_rs1     = 1'b1;
                                    uop.use_rs2     = 1'b1;
                                    uop.rs1_fp      = 1'b1;
                                    uop.rs2_fp      = 1'b1;
                                    uop.rd_wr       = 1'b1;
                                    uop.rd_fp       = 1'b1;
                                end
                            end

                            5'b00011: begin
                                // FDIV
                                if (!rm_illegal) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = EU_FPU_DIVSQRT;
                                    uop.fma_op      = FMA_ADD; // 0 = FDIV
                                    uop.use_rs1     = 1'b1;
                                    uop.use_rs2     = 1'b1;
                                    uop.rs1_fp      = 1'b1;
                                    uop.rs2_fp      = 1'b1;
                                    uop.rd_wr       = 1'b1;
                                    uop.rd_fp       = 1'b1;
                                end
                            end

                            5'b01011: begin
                                // FSQRT
                                if (!rm_illegal && rs2 == 5'd0) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = EU_FPU_DIVSQRT;
                                    uop.fma_op      = FMA_SQRT;
                                    uop.use_rs1     = 1'b1;
                                    uop.rs1_fp      = 1'b1;
                                    uop.rd_wr       = 1'b1;
                                    uop.rd_fp       = 1'b1;
                                end
                            end

                            5'b00100: begin
                                // FSGNJ / FSGNJN / FSGNJX
                                if (f3 <= 3'b010) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = EU_FPU_MISC;
                                    uop.fpu_op      = (f3 == 3'b000) ? FPU_SGNJ :
                                                      (f3 == 3'b001) ? FPU_SGNJN : FPU_SGNJX;
                                    uop.use_rs1     = 1'b1;
                                    uop.use_rs2     = 1'b1;
                                    uop.rs1_fp      = 1'b1;
                                    uop.rs2_fp      = 1'b1;
                                    uop.rd_wr       = 1'b1;
                                    uop.rd_fp       = 1'b1;
                                end
                            end

                            5'b00101: begin
                                // FMIN / FMAX (f3=000/001) and Zfa FMINM / FMAXM (f3=010/011)
                                if (f3 <= 3'b011) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = EU_FPU_MISC;
                                    case (f3[1:0])
                                        2'b00: begin uop.fpu_op = FPU_MIN;  end
                                        2'b01: begin uop.fpu_op = FPU_MAX;  end
                                        2'b10: begin uop.fpu_op = FPU_MINM; end
                                        2'b11: begin uop.fpu_op = FPU_MAXM; end
                                    endcase
                                    uop.use_rs1     = 1'b1;
                                    uop.use_rs2     = 1'b1;
                                    uop.rs1_fp      = 1'b1;
                                    uop.rs2_fp      = 1'b1;
                                    uop.rd_wr       = 1'b1;
                                    uop.rd_fp       = 1'b1;
                                end
                            end

                            5'b01000: begin
                                // FCVT.S.D, FCVT.D.S, Zfa FROUND.{S,D}, Zfa FROUNDNX.{S,D}
                                if (!rm_illegal) begin
                                    if (!inst[25] && rs2 == 5'b00001) begin
                                        // FCVT.S.D
                                        uop.illegal     = 1'b0;
                                        uop.modifies_fp = 1'b1;
                                        uop.unit        = EU_FPU_CVT;
                                        uop.fpu_op      = FPU_CVT_SD;
                                        uop.use_rs1     = 1'b1;
                                        uop.rs1_fp      = 1'b1;
                                        uop.rd_wr       = 1'b1;
                                        uop.rd_fp       = 1'b1;
                                    end
                                    else if (inst[25] && rs2 == 5'b00000) begin
                                        // FCVT.D.S
                                        uop.illegal     = 1'b0;
                                        uop.modifies_fp = 1'b1;
                                        uop.unit        = EU_FPU_CVT;
                                        uop.fpu_op      = FPU_CVT_DS;
                                        uop.use_rs1     = 1'b1;
                                        uop.rs1_fp      = 1'b1;
                                        uop.rd_wr       = 1'b1;
                                        uop.rd_fp       = 1'b1;
                                    end
                                    else if (rs2 == 5'b00100 || rs2 == 5'b00101) begin
                                        // Zfa FROUND.{S,D} / FROUNDNX.{S,D}
                                        uop.illegal     = 1'b0;
                                        uop.modifies_fp = 1'b1;
                                        uop.unit        = EU_FPU_CVT;
                                        uop.fpu_op      = rs2[0] ? FPU_ROUNDNX : FPU_ROUND;
                                        uop.use_rs1     = 1'b1;
                                        uop.rs1_fp      = 1'b1;
                                        uop.rd_wr       = 1'b1;
                                        uop.rd_fp       = 1'b1;
                                    end
                                end
                            end

                            5'b10100: begin
                                // FLE/FLT/FEQ and Zfa FLEQ/FLTQ
                                if (f3 inside {3'b000, 3'b001, 3'b010, 3'b100, 3'b101}) begin
                                    uop.illegal = 1'b0;
                                    uop.unit    = EU_FPU_MISC;
                                    case (f3)
                                        3'b000: begin uop.fpu_op = FPU_FLE;  end
                                        3'b001: begin uop.fpu_op = FPU_FLT;  end
                                        3'b010: begin uop.fpu_op = FPU_FEQ;  end
                                        3'b100: begin uop.fpu_op = FPU_FLEQ; end
                                        3'b101: begin uop.fpu_op = FPU_FLTQ; end
                                        default: begin end
                                    endcase
                                    uop.use_rs1 = 1'b1;
                                    uop.use_rs2 = 1'b1;
                                    uop.rs1_fp  = 1'b1;
                                    uop.rs2_fp  = 1'b1;
                                    uop.rd_wr   = rd != 5'd0;
                                    uop.rd_fp   = 1'b0;
                                end
                            end

                            5'b10110: begin
                                // Zfa FMVP.D.X (inst[26:25] == 2'b01, f3 == 000)
                                if (inst[25] && f3 == 3'b000) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = EU_FPU_MISC;
                                    uop.fpu_op      = FPU_MVP_DX;
                                    uop.use_rs1     = 1'b1;
                                    uop.use_rs2     = 1'b1;
                                    uop.rs1_fp      = 1'b0;
                                    uop.rs2_fp      = 1'b0;
                                    uop.rd_wr       = 1'b1;
                                    uop.rd_fp       = 1'b1;
                                end
                            end

                            5'b11000: begin
                                // FCVT.W.{S,D}, FCVT.WU.{S,D}, Zfa FCVTMOD.W.D
                                if (!rm_illegal && (rs2 == 5'b00000 || rs2 == 5'b00001)) begin
                                    uop.illegal = 1'b0;
                                    uop.unit    = EU_FPU_CVT;
                                    if (!inst[25]) begin
                                        uop.fpu_op = rs2[0] ? FPU_CVT_WUS : FPU_CVT_WS;
                                    end
                                    else begin
                                        uop.fpu_op = rs2[0] ? FPU_CVT_WUD : FPU_CVT_WD;
                                    end
                                    uop.use_rs1 = 1'b1;
                                    uop.rs1_fp  = 1'b1;
                                    uop.rd_wr   = rd != 5'd0;
                                    uop.rd_fp   = 1'b0;
                                end
                                else if (inst[25] && rs2 == 5'b01000 && f3 == 3'b001) begin
                                    // Zfa FCVTMOD.W.D (must have rm == RTZ == 001)
                                    uop.illegal = 1'b0;
                                    uop.unit    = EU_FPU_CVT;
                                    uop.fpu_op  = FPU_CVTMOD;
                                    uop.use_rs1 = 1'b1;
                                    uop.rs1_fp  = 1'b1;
                                    uop.rd_wr   = rd != 5'd0;
                                    uop.rd_fp   = 1'b0;
                                end
                            end

                            5'b11010: begin
                                // FCVT.{S,D}.W, FCVT.{S,D}.WU
                                if (!rm_illegal && (rs2 == 5'b00000 || rs2 == 5'b00001)) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = EU_FPU_CVT;
                                    if (!inst[25]) begin
                                        uop.fpu_op = rs2[0] ? FPU_CVT_SWU : FPU_CVT_SW;
                                    end
                                    else begin
                                        uop.fpu_op = rs2[0] ? FPU_CVT_DWU : FPU_CVT_DW;
                                    end
                                    uop.use_rs1 = 1'b1;
                                    uop.rs1_fp  = 1'b0;
                                    uop.rd_wr   = 1'b1;
                                    uop.rd_fp   = 1'b1;
                                end
                            end

                            5'b11100: begin
                                // FMV.X.W (fmt=00, rs2=0, f3=0), FCLASS.{S,D} (rs2=0, f3=1),
                                // Zfa FMVH.X.D (fmt=01, rs2=1, f3=0)
                                if (rs2 == 5'b00000 && f3 == 3'b001) begin
                                    uop.illegal = 1'b0;
                                    uop.unit    = EU_FPU_MISC;
                                    uop.fpu_op  = FPU_CLASS;
                                    uop.use_rs1 = 1'b1;
                                    uop.rs1_fp  = 1'b1;
                                    uop.rd_wr   = rd != 5'd0;
                                    uop.rd_fp   = 1'b0;
                                end
                                else if (!inst[25] && rs2 == 5'b00000 && f3 == 3'b000) begin
                                    uop.illegal = 1'b0;
                                    uop.unit    = EU_FPU_MISC;
                                    uop.fpu_op  = FPU_MV_XW;
                                    uop.use_rs1 = 1'b1;
                                    uop.rs1_fp  = 1'b1;
                                    uop.rd_wr   = rd != 5'd0;
                                    uop.rd_fp   = 1'b0;
                                end
                                else if (inst[25] && rs2 == 5'b00001 && f3 == 3'b000) begin
                                    uop.illegal = 1'b0;
                                    uop.unit    = EU_FPU_MISC;
                                    uop.fpu_op  = FPU_MVH_XD;
                                    uop.use_rs1 = 1'b1;
                                    uop.rs1_fp  = 1'b1;
                                    uop.rd_wr   = rd != 5'd0;
                                    uop.rd_fp   = 1'b0;
                                end
                            end

                            5'b11110: begin
                                // FMV.W.X (fmt=00, rs2=0, f3=0) and Zfa FLI.{S,D} (rs2=1, f3=0)
                                if (!inst[25] && rs2 == 5'b00000 && f3 == 3'b000) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = EU_FPU_MISC;
                                    uop.fpu_op      = FPU_MV_WX;
                                    uop.use_rs1     = 1'b1;
                                    uop.rs1_fp      = 1'b0;
                                    uop.rd_wr       = 1'b1;
                                    uop.rd_fp       = 1'b1;
                                end
                                else if (rs2 == 5'b00001 && f3 == 3'b000) begin
                                    uop.illegal     = 1'b0;
                                    uop.modifies_fp = 1'b1;
                                    uop.unit        = EU_FPU_MISC;
                                    uop.fpu_op      = FPU_FLI;
                                    uop.imm         = {27'd0, rs1}; // 5-bit FLI table index
                                    uop.rd_wr       = 1'b1;
                                    uop.rd_fp       = 1'b1;
                                end
                            end

                            default: begin end
                        endcase
                    end
                end

                default: begin end
            endcase
        end
    end
endmodule
