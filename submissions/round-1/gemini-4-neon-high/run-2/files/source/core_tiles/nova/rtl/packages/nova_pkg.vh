`ifndef NOVA_PKG_VH
`define NOVA_PKG_VH
`include "riscv_pkg.vh"

// Internal micro-op encodings and shared types for Nova cores and execution units.
package nova_pkg;
    import riscv_pkg::*;

    // Major RV32 opcodes not in riscv_pkg::opcode_t.
    localparam logic [6:0] OP_MISC_MEM = 7'b0001111;
    localparam logic [6:0] OP_LOAD_FP  = 7'b0000111;
    localparam logic [6:0] OP_STORE_FP = 7'b0100111;
    localparam logic [6:0] OP_FMADD    = 7'b1000011;
    localparam logic [6:0] OP_FMSUB    = 7'b1000111;
    localparam logic [6:0] OP_FNMSUB   = 7'b1001011;
    localparam logic [6:0] OP_FNMADD   = 7'b1001111;
    localparam logic [6:0] OP_OP_FP    = 7'b1010011;

    // Execution unit class for dispatch/issue routing.
    typedef enum logic [3:0] {
        FU_ALU    = 4'd0,
        FU_BRANCH = 4'd1,
        FU_MUL    = 4'd2,
        FU_DIV    = 4'd3,
        FU_CLMUL  = 4'd4,
        FU_LSU    = 4'd5,
        FU_FPU    = 4'd6,
        FU_CSR    = 4'd7,
        FU_SYSTEM = 4'd8
    } fu_type_t;

    // Integer ALU and Bitmanip (Zba, Zbb, Zbs, Zbkb, Zicond) operation codes.
    typedef enum logic [5:0] {
        NALU_ADD      = 6'd0,
        NALU_SUB      = 6'd1,
        NALU_SLL      = 6'd2,
        NALU_SLT      = 6'd3,
        NALU_SLTU     = 6'd4,
        NALU_XOR      = 6'd5,
        NALU_SRL      = 6'd6,
        NALU_SRA      = 6'd7,
        NALU_OR       = 6'd8,
        NALU_AND      = 6'd9,
        NALU_LUI      = 6'd10,
        // Zba
        NALU_SH1ADD   = 6'd11,
        NALU_SH2ADD   = 6'd12,
        NALU_SH3ADD   = 6'd13,
        // Zbb + Zbkb
        NALU_ANDN     = 6'd14,
        NALU_ORN      = 6'd15,
        NALU_XNOR     = 6'd16,
        NALU_CLZ      = 6'd17,
        NALU_CTZ      = 6'd18,
        NALU_CPOP     = 6'd19,
        NALU_MAX      = 6'd20,
        NALU_MAXU     = 6'd21,
        NALU_MIN      = 6'd22,
        NALU_MINU     = 6'd23,
        NALU_SEXT_B   = 6'd24,
        NALU_SEXT_H   = 6'd25,
        NALU_ZEXT_H   = 6'd26,
        NALU_ROL      = 6'd27,
        NALU_ROR      = 6'd28,
        NALU_ORC_B    = 6'd29,
        NALU_REV8     = 6'd30,
        NALU_PACK     = 6'd31,
        NALU_PACKH    = 6'd32,
        NALU_BREV8    = 6'd33,
        NALU_ZIP      = 6'd34,
        NALU_UNZIP    = 6'd35,
        // Zbs
        NALU_BCLR     = 6'd36,
        NALU_BEXT     = 6'd37,
        NALU_BINV     = 6'd38,
        NALU_BSET     = 6'd39,
        // Zicond
        NALU_CZERO_EQ = 6'd40,
        NALU_CZERO_NE = 6'd41
    } nova_alu_op_t;

    // Branch / Jump kind.
    typedef enum logic [3:0] {
        BR_NONE = 4'd0,
        BR_BEQ  = 4'd1,
        BR_BNE  = 4'd2,
        BR_BLT  = 4'd3,
        BR_BGE  = 4'd4,
        BR_BLTU = 4'd5,
        BR_BGEU = 4'd6,
        BR_JAL  = 4'd7,
        BR_JALR = 4'd8
    } nova_br_op_t;

    // Multiply/Divide/Carry-less Multiply operations.
    typedef enum logic [1:0] {
        NMUL_LOW  = 2'b00,
        NMUL_HSS  = 2'b01,
        NMUL_HSU  = 2'b10,
        NMUL_HUU  = 2'b11
    } nova_mul_op_t;

    typedef enum logic [1:0] {
        NDIV_DIV  = 2'b00,
        NDIV_DIVU = 2'b01,
        NDIV_REM  = 2'b10,
        NDIV_REMU = 2'b11
    } nova_div_op_t;

    typedef enum logic [1:0] {
        NCLMUL_LOW  = 2'b01,
        NCLMUL_REV  = 2'b10,
        NCLMUL_HIGH = 2'b11
    } nova_clmul_op_t;

    // Memory access size: 1, 2, 4, or 8 bytes (for FLD/FSD).
    typedef enum logic [1:0] {
        MEM_BYTE   = 2'd0,
        MEM_HALF   = 2'd1,
        MEM_WORD   = 2'd2,
        MEM_DOUBLE = 2'd3
    } nova_mem_size_t;

    // AMO operation kind.
    typedef enum logic [3:0] {
        NAMO_NONE = 4'd0,
        NAMO_LR   = 4'd1,
        NAMO_SC   = 4'd2,
        NAMO_SWAP = 4'd3,
        NAMO_ADD  = 4'd4,
        NAMO_XOR  = 4'd5,
        NAMO_AND  = 4'd6,
        NAMO_OR   = 4'd7,
        NAMO_MIN  = 4'd8,
        NAMO_MAX  = 4'd9,
        NAMO_MINU = 4'd10,
        NAMO_MAXU = 4'd11
    } nova_amo_op_t;

    // Floating-point operation codes (F and D).
    typedef enum logic [4:0] {
        NFPU_NONE     = 5'd0,
        NFPU_FADD     = 5'd1,
        NFPU_FSUB     = 5'd2,
        NFPU_FMUL     = 5'd3,
        NFPU_FMADD    = 5'd4,
        NFPU_FMSUB    = 5'd5,
        NFPU_FNMSUB   = 5'd6,
        NFPU_FNMADD   = 5'd7,
        NFPU_FDIV     = 5'd8,
        NFPU_FSQRT    = 5'd9,
        NFPU_FSGNJ    = 5'd10,
        NFPU_FSGNJN   = 5'd11,
        NFPU_FSGNJX   = 5'd12,
        NFPU_FMIN     = 5'd13,
        NFPU_FMAX     = 5'd14,
        NFPU_FEQ      = 5'd15,
        NFPU_FLT      = 5'd16,
        NFPU_FLE      = 5'd17,
        NFPU_FCLASS   = 5'd18,
        NFPU_FMV_X_W  = 5'd19,
        NFPU_FMV_W_X  = 5'd20,
        NFPU_FCVT_W_F = 5'd21, // FP -> signed int32
        NFPU_FCVT_WU_F= 5'd22, // FP -> unsigned uint32
        NFPU_FCVT_F_W = 5'd23, // signed int32 -> FP
        NFPU_FCVT_F_WU= 5'd24, // unsigned uint32 -> FP
        NFPU_FCVT_S_D = 5'd25, // double -> float
        NFPU_FCVT_D_S = 5'd26  // float -> double
    } nova_fpu_op_t;

    // CSR operation.
    typedef enum logic [1:0] {
        NCSR_NONE  = 2'd0,
        NCSR_RW    = 2'd1,
        NCSR_RS    = 2'd2,
        NCSR_RC    = 2'd3
    } nova_csr_op_t;

    // System instruction kind.
    typedef enum logic [2:0] {
        NSYS_NONE    = 3'd0,
        NSYS_ECALL   = 3'd1,
        NSYS_EBREAK  = 3'd2,
        NSYS_MRET    = 3'd3,
        NSYS_WFI     = 3'd4,
        NSYS_FENCE   = 3'd5,
        NSYS_FENCE_I = 3'd6
    } nova_sys_op_t;

    // Complete decoded micro-op.
    typedef struct packed {
        logic          illegal;
        fu_type_t      fu;
        nova_alu_op_t  alu_op;
        nova_br_op_t   br_op;
        nova_mul_op_t  mul_op;
        nova_div_op_t  div_op;
        nova_clmul_op_t clmul_op;
        nova_mem_size_t mem_size;
        logic          mem_load;
        logic          mem_store;
        logic          mem_unsigned;
        nova_amo_op_t  amo_op;
        nova_fpu_op_t  fpu_op;
        logic          fp_double;   // 1 = D (64-bit), 0 = S (32-bit)
        logic [2:0]    fp_rm;       // Rounding mode (7 = dynamic from frm)
        logic          is_fp_inst;  // Requires mstatus.FS != 0
        nova_csr_op_t  csr_op;
        logic          csr_imm;
        csridx_t       csr_addr;
        nova_sys_op_t  sys_op;
        logic          use_pc;      // ALU op A is PC (AUIPC, JAL)
        logic          use_imm;     // ALU op B is imm
        logic          rs1_en;
        logic          rs2_en;
        logic          rs3_en;      // FP FMA third source
        logic          rs1_fp;
        logic          rs2_fp;
        logic          rd_en;
        logic          rd_fp;
        regidx_t       rs1;
        regidx_t       rs2;
        regidx_t       rs3;
        regidx_t       rd;
        word_t         imm;
    } nova_uop_t;

    // IEEE-754 canonical quiet NaNs.
    localparam logic [31:0] CANONICAL_QNAN_S = 32'h7fc0_0000;
    localparam logic [63:0] CANONICAL_QNAN_D = 64'h7ff8_0000_0000_0000;

    // Rounding mode encodings.
    localparam logic [2:0] RM_RNE = 3'b000;
    localparam logic [2:0] RM_RTZ = 3'b001;
    localparam logic [2:0] RM_RDN = 3'b010;
    localparam logic [2:0] RM_RUP = 3'b011;
    localparam logic [2:0] RM_RMM = 3'b100;
    localparam logic [2:0] RM_DYN = 3'b111;

    // Floating-point exception flag bit positions in fflags[4:0].
    localparam int FFLAG_NX = 0; // Inexact
    localparam int FFLAG_UF = 1; // Underflow
    localparam int FFLAG_OF = 2; // Overflow
    localparam int FFLAG_DZ = 3; // Divide by zero
    localparam int FFLAG_NV = 4; // Invalid operation

    // Branch prediction metadata carried from Fetch to Execute.
    typedef struct packed {
        logic  predicted_taken;
        word_t predicted_target;
        logic  is_call;
        logic  is_ret;
        logic [11:0] ghr_snapshot;
    } nova_bp_info_t;
endpackage
`endif
