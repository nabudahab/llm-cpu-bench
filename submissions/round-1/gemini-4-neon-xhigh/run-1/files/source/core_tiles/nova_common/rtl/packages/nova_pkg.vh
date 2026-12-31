`ifndef NOVA_PKG_VH
`define NOVA_PKG_VH

package nova_pkg;
    // Target ISA: RV32IMAFDC + Zba + Zbb + Zbc + Zbkb + Zbs + Zcb + Zfa + Zicond + Zicsr + Zifencei
    // MISA bits: A(0), C(2), D(3), F(5), I(8), M(12) -> 26'h000112d
    localparam logic [25:0] NOVA_MISA_EXT = 26'h000112d;
    localparam string NOVA_ISA_MARCH = "rv32imafdc_zba_zbb_zbc_zbkb_zbs_zcb_zfa_zicond_zicsr_zifencei";

    // Canonical IEEE-754 quiet NaNs
    localparam logic [31:0] FP32_QNAN = 32'h7fc0_0000;
    localparam logic [63:0] FP64_QNAN = 64'h7ff8_0000_0000_0000;

    // Execution unit categories for superscalar / OoO dispatch
    typedef enum logic [3:0] {
        FU_ALU      = 4'd0,
        FU_BRANCH   = 4'd1,
        FU_LSU      = 4'd2,
        FU_MUL      = 4'd3,
        FU_DIV      = 4'd4,
        FU_FP_FAST  = 4'd5,
        FU_FP_CVT   = 4'd6,
        FU_FP_FMA   = 4'd7,
        FU_FP_DIV   = 4'd8,
        FU_CSR      = 4'd9,
        FU_SYSTEM   = 4'd10
    } fu_kind_t;

    // Integer ALU operations (RV32I + Zba + Zbb + Zbc + Zbs + Zbkb + Zicond)
    typedef enum logic [5:0] {
        ALU_ADD     = 6'd0,
        ALU_SUB     = 6'd1,
        ALU_SLL     = 6'd2,
        ALU_SLT     = 6'd3,
        ALU_SLTU    = 6'd4,
        ALU_XOR     = 6'd5,
        ALU_SRL     = 6'd6,
        ALU_SRA     = 6'd7,
        ALU_OR      = 6'd8,
        ALU_AND     = 6'd9,
        ALU_LUI     = 6'd10,
        // Zba
        ALU_SH1ADD  = 6'd11,
        ALU_SH2ADD  = 6'd12,
        ALU_SH3ADD  = 6'd13,
        // Zbb
        ALU_ANDN    = 6'd14,
        ALU_ORN     = 6'd15,
        ALU_XNOR    = 6'd16,
        ALU_CLZ     = 6'd17,
        ALU_CTZ     = 6'd18,
        ALU_CPOP    = 6'd19,
        ALU_MAX     = 6'd20,
        ALU_MAXU    = 6'd21,
        ALU_MIN     = 6'd22,
        ALU_MINU    = 6'd23,
        ALU_SEXT_B  = 6'd24,
        ALU_SEXT_H  = 6'd25,
        ALU_ZEXT_H  = 6'd26,
        ALU_ROL     = 6'd27,
        ALU_ROR     = 6'd28,
        ALU_ORC_B   = 6'd29,
        ALU_REV8    = 6'd30,
        // Zbs
        ALU_BCLR    = 6'd31,
        ALU_BEXT    = 6'd32,
        ALU_BINV    = 6'd33,
        ALU_BSET    = 6'd34,
        // Zbc
        ALU_CLMUL   = 6'd35,
        ALU_CLMULH  = 6'd36,
        ALU_CLMULR  = 6'd37,
        // Zbkb
        ALU_PACK    = 6'd38,
        ALU_PACKH   = 6'd39,
        ALU_BREV8   = 6'd40,
        ALU_ZIP     = 6'd41,
        ALU_UNZIP   = 6'd42,
        // Zicond
        ALU_CZERO_EQZ = 6'd43,
        ALU_CZERO_NEZ = 6'd44
    } alu_op_t;

    // Branch / Jump operations
    typedef enum logic [3:0] {
        BR_NONE     = 4'd0,
        BR_BEQ      = 4'd1,
        BR_BNE      = 4'd2,
        BR_BLT      = 4'd3,
        BR_BGE      = 4'd4,
        BR_BLTU     = 4'd5,
        BR_BGEU     = 4'd6,
        BR_JAL      = 4'd7,
        BR_JALR     = 4'd8
    } br_op_t;

    // Multiply / Divide / Carry-less Multiply operations
    typedef enum logic [3:0] {
        MD_MUL      = 4'd0,
        MD_MULH     = 4'd1,
        MD_MULHSU   = 4'd2,
        MD_MULHU    = 4'd3,
        MD_DIV      = 4'd4,
        MD_DIVU     = 4'd5,
        MD_REM      = 4'd6,
        MD_REMU     = 4'd7,
        MD_CLMUL    = 4'd8,
        MD_CLMULH   = 4'd9,
        MD_CLMULR   = 4'd10
    } md_op_t;

    // Memory / Atomic operations
    typedef enum logic [4:0] {
        LSU_LB      = 5'd0,
        LSU_LH      = 5'd1,
        LSU_LW      = 5'd2,
        LSU_LBU     = 5'd3,
        LSU_LHU     = 5'd4,
        LSU_FLW     = 5'd5,
        LSU_FLD     = 5'd6,
        LSU_SB      = 5'd7,
        LSU_SH      = 5'd8,
        LSU_SW      = 5'd9,
        LSU_FSW     = 5'd10,
        LSU_FSD     = 5'd11,
        LSU_LR      = 5'd12,
        LSU_SC      = 5'd13,
        LSU_AMOSWAP = 5'd14,
        LSU_AMOADD  = 5'd15,
        LSU_AMOXOR  = 5'd16,
        LSU_AMOAND  = 5'd17,
        LSU_AMOOR   = 5'd18,
        LSU_AMOMIN  = 5'd19,
        LSU_AMOMAX  = 5'd20,
        LSU_AMOMINU = 5'd21,
        LSU_AMOMAXU = 5'd22
    } lsu_op_t;

    // Floating-point operations (RV32FD + Zfa)
    typedef enum logic [5:0] {
        // FMA unit (fully pipelined)
        FPU_FMADD    = 6'd0,
        FPU_FMSUB    = 6'd1,
        FPU_FNMSUB   = 6'd2,
        FPU_FNMADD   = 6'd3,
        FPU_FADD     = 6'd4,
        FPU_FSUB     = 6'd5,
        FPU_FMUL     = 6'd6,
        // Div/Sqrt unit
        FPU_FDIV     = 6'd7,
        FPU_FSQRT    = 6'd8,
        // Fast 1-cycle unit
        FPU_FSGNJ    = 6'd9,
        FPU_FSGNJN   = 6'd10,
        FPU_FSGNJX   = 6'd11,
        FPU_FMIN     = 6'd12,
        FPU_FMAX     = 6'd13,
        FPU_FMINM    = 6'd14,
        FPU_FMAXM    = 6'd15,
        FPU_FEQ      = 6'd16,
        FPU_FLT      = 6'd17,
        FPU_FLE      = 6'd18,
        FPU_FLTQ     = 6'd19,
        FPU_FLEQ     = 6'd20,
        FPU_FCLASS   = 6'd21,
        FPU_FMV_X_W  = 6'd22,
        FPU_FMV_W_X  = 6'd23,
        FPU_FMVH_X_D = 6'd24,
        FPU_FMVP_D_X = 6'd25,
        FPU_FLI      = 6'd26,
        // Convert / Round unit
        FPU_FCVT_W_F  = 6'd27,
        FPU_FCVT_WU_F = 6'd28,
        FPU_FCVT_F_W  = 6'd29,
        FPU_FCVT_F_WU = 6'd30,
        FPU_FCVT_S_D  = 6'd31,
        FPU_FCVT_D_S  = 6'd32,
        FPU_FROUND    = 6'd33,
        FPU_FROUNDNX  = 6'd34,
        FPU_FCVTMOD   = 6'd35
    } fpu_op_t;

    // CSR / System operations
    typedef enum logic [3:0] {
        SYS_NONE     = 4'd0,
        SYS_CSRRW    = 4'd1,
        SYS_CSRRS    = 4'd2,
        SYS_CSRRC    = 4'd3,
        SYS_CSRRWI   = 4'd4,
        SYS_CSRRSI   = 4'd5,
        SYS_CSRRCI   = 4'd6,
        SYS_ECALL    = 4'd7,
        SYS_EBREAK   = 4'd8,
        SYS_MRET     = 4'd9,
        SYS_WFI      = 4'd10,
        SYS_FENCE    = 4'd11,
        SYS_FENCE_I  = 4'd12
    } sys_op_t;

    // Rounding mode encodings
    localparam logic [2:0] RM_RNE = 3'b000;
    localparam logic [2:0] RM_RTZ = 3'b001;
    localparam logic [2:0] RM_RDN = 3'b010;
    localparam logic [2:0] RM_RUP = 3'b011;
    localparam logic [2:0] RM_RMM = 3'b100;
    localparam logic [2:0] RM_DYN = 3'b111;

    // Decoded micro-op shared between nova_lite and nova_big.
    // Keep 32-bit fields at the LSB (word-aligned) for optimal codegen.
    typedef struct packed {
        logic        illegal;
        logic        is_compressed;
        logic        is_fp_insn;     // Requires mstatus.FS != 0 (includes FP loads/stores & FP ops)
        logic        serializing;    // Wait for older ops / drain (CSR, FENCE, FENCE.I, SYSTEM, AMO/LR/SC)
        fu_kind_t    fu;
        alu_op_t     alu_op;
        br_op_t      br_op;
        md_op_t      md_op;
        lsu_op_t     lsu_op;
        fpu_op_t     fpu_op;
        sys_op_t     sys_op;
        logic        fp_double;      // 1 = double precision (.D), 0 = single precision (.S)
        logic        fp_uses_rm;     // 1 = validate rounding mode (inst[14:12] or frm)
        logic [2:0]  fp_rm;          // Encoded rounding mode
        logic        use_pc;         // ALU src A = PC (AUIPC, JAL)
        logic        use_imm;        // ALU src B = imm
        logic        rd_is_fp;       // Destination is FP register
        logic        rd_we;          // Writes rd (integer if !rd_is_fp and rd != 0; FP if rd_is_fp)
        logic [4:0]  rd;
        logic        rs1_used;
        logic        rs1_is_fp;
        logic [4:0]  rs1;
        logic        rs2_used;
        logic        rs2_is_fp;
        logic [4:0]  rs2;
        logic        rs3_used;       // Always FP (FMADD/FMSUB/FNMSUB/FNMADD)
        logic [4:0]  rs3;
        logic [11:0] csr_addr;
        logic        is_load;
        logic        is_store;
        logic        is_atomic;
        logic        is_branch;
        logic        is_jump;
        logic [31:0] imm;            // Bits [31:0] word-aligned
    } nova_uop_t;

    // Trap causes (matching Prism trap_causes_pkg)
    localparam logic [31:0] CAUSE_INSN_MISALIGNED   = 32'd0;
    localparam logic [31:0] CAUSE_INSN_ACCESS_FAULT = 32'd1;
    localparam logic [31:0] CAUSE_ILLEGAL_INSN      = 32'd2;
    localparam logic [31:0] CAUSE_BREAKPOINT        = 32'd3;
    localparam logic [31:0] CAUSE_LOAD_MISALIGNED   = 32'd4;
    localparam logic [31:0] CAUSE_LOAD_ACCESS_FAULT = 32'd5;
    localparam logic [31:0] CAUSE_STORE_MISALIGNED  = 32'd6;
    localparam logic [31:0] CAUSE_STORE_ACCESS_FAULT= 32'd7;
    localparam logic [31:0] CAUSE_ECALL_M           = 32'd11;
    localparam logic [31:0] CAUSE_IRQ_SOFTWARE      = 32'h8000_0003;
    localparam logic [31:0] CAUSE_IRQ_TIMER         = 32'h8000_0007;
    localparam logic [31:0] CAUSE_IRQ_EXTERNAL      = 32'h8000_000b;
    localparam logic [31:0] CAUSE_IRQ_WB_ERROR      = 32'h8000_0010;
endpackage
`endif
