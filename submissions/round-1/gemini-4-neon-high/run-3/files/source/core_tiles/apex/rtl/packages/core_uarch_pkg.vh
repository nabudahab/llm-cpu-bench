`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "riscv_pkg.vh"
`include "core_memory_pkg.vh"
`include "core_config.vh"

// Apex microarchitecture package: RV32IMAFDCB + Zicond + Zbc + Zicsr + Zifencei.
// Declares the ISA constants consumed by Prism's build system and internal
// micro-operation types shared by the Apex decode, execute and pipeline modules.
package core_uarch_pkg;
    import riscv_pkg::*;

    // MISA bits: A(0), B(1), C(2), D(3), F(5), I(8), M(12).
    localparam logic [25:0] ISA_EXTENSIONS =
        (26'd1 << 0)  | // A
        (26'd1 << 1)  | // B
        (26'd1 << 2)  | // C
        (26'd1 << 3)  | // D
        (26'd1 << 5)  | // F
        (26'd1 << 8)  | // I
        (26'd1 << 12);  // M

    localparam string ISA_MARCH = "rv32imafdcb_zicsr_zifencei_zicond_zbc";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam int RESERVATION_BYTES = 32;
    localparam int PC_ZERO_BITS = 1;
    localparam int ISSUE_LANES = 2;

    // Cache geometry parameters for Apex private BRAM caches (32-byte lines).
    localparam int ICACHE_SETS      = `PRISM_CORE_ICACHE_SETS;
    localparam int ICACHE_WAYS      = `PRISM_CORE_ICACHE_WAYS;
    localparam int DCACHE_SETS      = `PRISM_CORE_DCACHE_SETS;
    localparam int DCACHE_WAYS      = `PRISM_CORE_DCACHE_WAYS;
    localparam int STORE_BUF_DEPTH  = `PRISM_CORE_STORE_BUF_DEPTH;
    localparam int BTB_ENTRIES      = `PRISM_CORE_BTB_ENTRIES;
    localparam int GSHARE_ENTRIES   = `PRISM_CORE_GSHARE_ENTRIES;
    localparam int RAS_DEPTH        = 16;

    // Execution unit functional groups.
    typedef enum logic [3:0] {
        FU_ALU,     // Single-cycle integer ALU + Zba/Zbb/Zbs/Zicond/Zbc
        FU_BRANCH,  // Conditional branches, JAL, JALR
        FU_LOAD,    // Integer and FP loads (LB/LH/LW/LBU/LHU/FLW/FLD)
        FU_STORE,   // Integer and FP stores (SB/SH/SW/FSW/FSD)
        FU_ATOMIC,  // LR.W, SC.W, AMO*.W
        FU_MUL,     // Pipelined 2-cycle DSP multiplier
        FU_DIV,     // Iterative radix-4 divider
        FU_FPU_FAST,// 1-cycle FP: FSGNJ, FMV, FCLASS, FCMP, FMIN/FMAX
        FU_FPU_FMA, // Pipelined FMA/FADD/FSUB/FMUL
        FU_FPU_CVT, // 2-cycle FP conversions
        FU_FPU_DIV, // Iterative FDIV / FSQRT
        FU_SYS      // CSR, FENCE, FENCE.I, ECALL, EBREAK, MRET, WFI
    } fu_t;

    // Unified integer ALU operation selector (RV32I + Zba + Zbb + Zbs + Zicond + Zbc).
    typedef enum logic [5:0] {
        ALU_ADD,
        ALU_SUB,
        ALU_SLL,
        ALU_SLT,
        ALU_SLTU,
        ALU_XOR,
        ALU_SRL,
        ALU_SRA,
        ALU_OR,
        ALU_AND,
        ALU_LUI,
        // Zba
        ALU_SH1ADD,
        ALU_SH2ADD,
        ALU_SH3ADD,
        // Zbb
        ALU_ANDN,
        ALU_ORN,
        ALU_XNOR,
        ALU_CLZ,
        ALU_CTZ,
        ALU_CPOP,
        ALU_MAX,
        ALU_MAXU,
        ALU_MIN,
        ALU_MINU,
        ALU_SEXTB,
        ALU_SEXTH,
        ALU_ZEXTH,
        ALU_ROL,
        ALU_ROR,
        ALU_ORCB,
        ALU_REV8,
        // Zbs
        ALU_BCLR,
        ALU_BEXT,
        ALU_BINV,
        ALU_BSET,
        // Zicond
        ALU_CZERO_EQZ,
        ALU_CZERO_NEZ
    } alu_op_t;

    typedef enum logic [2:0] {
        BR_BEQ,
        BR_BNE,
        BR_BLT,
        BR_BGE,
        BR_BLTU,
        BR_BGEU,
        BR_JAL,
        BR_JALR
    } br_op_t;

    typedef enum logic [2:0] {
        MEM_B,
        MEM_H,
        MEM_W,
        MEM_D,
        MEM_BU,
        MEM_HU
    } mem_size_t;

    typedef enum logic [3:0] {
        AMO_LR,
        AMO_SC,
        AMO_SWAP,
        AMO_ADD,
        AMO_XOR,
        AMO_AND,
        AMO_OR,
        AMO_MIN,
        AMO_MAX,
        AMO_MINU,
        AMO_MAXU
    } amo_op_t;

    typedef enum logic [3:0] {
        MD_MUL,
        MD_MULH,
        MD_MULHSU,
        MD_MULHU,
        MD_DIV,
        MD_DIVU,
        MD_REM,
        MD_REMU,
        MD_CLMUL,
        MD_CLMULH,
        MD_CLMULR
    } muldiv_op_t;

    typedef enum logic [4:0] {
        FPU_FMADD,
        FPU_FMSUB,
        FPU_FNMSUB,
        FPU_FNMADD,
        FPU_FADD,
        FPU_FSUB,
        FPU_FMUL,
        FPU_FDIV,
        FPU_FSQRT,
        FPU_FSGNJ,
        FPU_FSGNJN,
        FPU_FSGNJX,
        FPU_FMIN,
        FPU_FMAX,
        FPU_FEQ,
        FPU_FLT,
        FPU_FLE,
        FPU_FCLASS,
        FPU_FMV_X_W,
        FPU_FMV_W_X,
        FPU_FCVT_W_F,
        FPU_FCVT_WU_F,
        FPU_FCVT_F_W,
        FPU_FCVT_F_WU,
        FPU_FCVT_S_D,
        FPU_FCVT_D_S
    } fpu_op_t;

    typedef enum logic [3:0] {
        SYS_NONE,
        SYS_CSRRW,
        SYS_CSRRS,
        SYS_CSRRC,
        SYS_CSRRWI,
        SYS_CSRRSI,
        SYS_CSRRCI,
        SYS_FENCE,
        SYS_FENCE_IO,
        SYS_FENCE_I,
        SYS_ECALL,
        SYS_EBREAK,
        SYS_MRET,
        SYS_WFI
    } sys_op_t;

    // Decoded micro-operation produced by apex_decode.
    typedef struct packed {
        logic        valid;
        logic        illegal;
        logic        is_compressed;
        logic [31:0] raw_instr;     // Original 16-bit (zero-extended) or 32-bit encoding
        fu_t         fu;
        alu_op_t     alu_op;
        br_op_t      br_op;
        mem_size_t   mem_size;
        amo_op_t     amo_op;
        muldiv_op_t  muldiv_op;
        fpu_op_t     fpu_op;
        sys_op_t     sys_op;
        logic        fp_double;     // 1 = double-precision (D), 0 = single-precision (S)
        logic [2:0]  fp_rm;         // Instruction rounding mode field (7 = dynamic frm)
        logic        uses_imm;
        logic        op1_is_pc;
        logic        op1_is_zero;
        logic [31:0] imm;
        logic [11:0] csr_addr;
        logic        rs1_used;
        logic        rs2_used;
        logic        rs3_used;
        logic        rs1_is_fp;
        logic        rs2_is_fp;
        logic        rd_write;
        logic        rd_is_fp;
        logic [4:0]  rs1;
        logic [4:0]  rs2;
        logic [4:0]  rs3;
        logic [4:0]  rd;
        logic        aq;
        logic        rl;
    } decoded_uop_t;

    // IEEE-754 single-precision NaN-boxing helpers for 64-bit FP registers.
    function automatic logic is_nan_boxed(input logic [63:0] val);
        return &val[63:32];
    endfunction

    function automatic logic [31:0] unbox_sp(input logic [63:0] val);
        return is_nan_boxed(val) ? val[31:0] : 32'h7fc00000;
    endfunction

    function automatic logic [63:0] box_sp(input logic [31:0] val);
        return {32'hffffffff, val};
    endfunction

    // CSR address legality check (M-mode + FP fcsr/frm/fflags + unpriv counters).
    function automatic logic csr_implemented(input logic [11:0] addr);
        case (addr)
            12'h001, 12'h002, 12'h003,                   // fflags, frm, fcsr
            12'h300, 12'h301, 12'h304, 12'h305, 12'h306, // mstatus, misa, mie, mtvec, mcounteren
            12'h30A, 12'h310, 12'h31A, 12'h320,          // menvcfg, mstatush, menvcfgh, mcountinhibit
            12'h340, 12'h341, 12'h342, 12'h343, 12'h344, // mscratch, mepc, mcause, mtval, mip
            12'h7C0,                                     // mwberr (Prism writeback error)
            12'hB00, 12'hB02, 12'hB80, 12'hB82,          // mcycle(h), minstret(h)
            12'hC00, 12'hC02, 12'hC80, 12'hC82,          // cycle(h), instret(h)
            12'hF11, 12'hF12, 12'hF13, 12'hF14, 12'hF15: // mvendorid, marchid, mimpid, mhartid, mconfigptr
                return 1'b1;
            default:
                return 1'b0;
        endcase
    endfunction
endpackage
`endif
