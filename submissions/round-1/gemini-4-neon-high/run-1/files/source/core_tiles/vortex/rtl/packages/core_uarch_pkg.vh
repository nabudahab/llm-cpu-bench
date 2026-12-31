`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH

`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "core_config.vh"

// Microarchitecture constants, ISA metadata and internal instruction packets
// for the Vortex RV32IMAFDB_Zicsr_Zifencei_Zbc_Zicond core.
package core_uarch_pkg;
    import riscv_pkg::*;

    parameter int SUPER_ISSUE = `PRISM_CORE_SUPER_ISSUE;
    parameter int ICACHE_SETS = `PRISM_CORE_ICACHE_SETS;
    parameter int ICACHE_WAYS = `PRISM_CORE_ICACHE_WAYS;
    parameter int DCACHE_SETS = `PRISM_CORE_DCACHE_SETS;
    parameter int DCACHE_WAYS = `PRISM_CORE_DCACHE_WAYS;
    parameter int BTB_ENTRIES = `PRISM_CORE_BTB_ENTRIES;
    parameter int BHT_ENTRIES = `PRISM_CORE_BHT_ENTRIES;
    parameter int STORE_BUF_SIZE = `PRISM_CORE_STORE_BUF_SIZE;
    parameter int RESERVATION_BYTES = `PRISM_CORE_RESERVATION_BYTES;

    // MISA bits: A=0, B=1, D=3, F=5, I=8, M=12.
    localparam logic [25:0] ISA_EXTENSIONS =
        (26'd1 << 0) | (26'd1 << 1) | (26'd1 << 3) | (26'd1 << 5) |
        (26'd1 << 8) | (26'd1 << 12);
    localparam string ISA_MARCH = "rv32imafdb_zicsr_zifencei_zbc_zicond";
    localparam string ISA_CUSTOM_EXTENSIONS = "";

    // Additional RV32 major opcodes beyond riscv_pkg::opcode_t.
    localparam logic [6:0] OP_MISC_MEM = 7'b0001111;
    localparam logic [6:0] OP_LOAD_FP  = 7'b0000111;
    localparam logic [6:0] OP_STORE_FP = 7'b0100111;
    localparam logic [6:0] OP_MADD     = 7'b1000011;
    localparam logic [6:0] OP_MSUB     = 7'b1000111;
    localparam logic [6:0] OP_NMSUB    = 7'b1001011;
    localparam logic [6:0] OP_NMADD    = 7'b1001111;
    localparam logic [6:0] OP_FP       = 7'b1010011;

    // FP CSR addresses.
    localparam csridx_t CSR_FFLAGS = 12'h001;
    localparam csridx_t CSR_FRM    = 12'h002;
    localparam csridx_t CSR_FCSR   = 12'h003;

    // Execution unit class for issue/dispatch.
    typedef enum logic [2:0] {
        FU_ALU    = 3'd0,
        FU_BRANCH = 3'd1,
        FU_LSU    = 3'd2,
        FU_MUL    = 3'd3,
        FU_DIV    = 3'd4,
        FU_FPU    = 3'd5,
        FU_SYS    = 3'd6
    } fu_t;

    // Single-cycle integer ALU operations (RV32I + Zba + Zbb + Zbs + Zicond).
    typedef enum logic [5:0] {
        ALU_ADD      = 6'd0,
        ALU_SUB      = 6'd1,
        ALU_SLL      = 6'd2,
        ALU_SRL      = 6'd3,
        ALU_SRA      = 6'd4,
        ALU_SLT      = 6'd5,
        ALU_SLTU     = 6'd6,
        ALU_AND      = 6'd7,
        ALU_OR       = 6'd8,
        ALU_XOR      = 6'd9,
        ALU_PASS_B   = 6'd10,
        ALU_SH1ADD   = 6'd11,
        ALU_SH2ADD   = 6'd12,
        ALU_SH3ADD   = 6'd13,
        ALU_ANDN     = 6'd14,
        ALU_ORN      = 6'd15,
        ALU_XNOR     = 6'd16,
        ALU_MAX      = 6'd17,
        ALU_MAXU     = 6'd18,
        ALU_MIN      = 6'd19,
        ALU_MINU     = 6'd20,
        ALU_SEXT_B   = 6'd21,
        ALU_SEXT_H   = 6'd22,
        ALU_ZEXT_H   = 6'd23,
        ALU_ROL      = 6'd24,
        ALU_ROR      = 6'd25,
        ALU_ORC_B    = 6'd26,
        ALU_REV8     = 6'd27,
        ALU_CLZ      = 6'd28,
        ALU_CTZ      = 6'd29,
        ALU_CPOP     = 6'd30,
        ALU_BSET     = 6'd31,
        ALU_BCLR     = 6'd32,
        ALU_BINV     = 6'd33,
        ALU_BEXT     = 6'd34,
        ALU_CZERO_EQZ = 6'd35,
        ALU_CZERO_NEZ = 6'd36
    } alu_op_t;

    // Pipelined 2-cycle multiply / carryless multiply operations.
    typedef enum logic [2:0] {
        MUL_LOW    = 3'd0, // MUL
        MUL_HSS    = 3'd1, // MULH
        MUL_HSU    = 3'd2, // MULHSU
        MUL_HUU    = 3'd3, // MULHU
        MUL_CLMUL  = 3'd4, // CLMUL
        MUL_CLMULH = 3'd5, // CLMULH
        MUL_CLMULR = 3'd6  // CLMULR
    } mul_op_t;

    // Divider operations (matches funct3[1:0]).
    typedef enum logic [1:0] {
        DIV_S  = 2'b00,
        DIV_U  = 2'b01,
        REM_S  = 2'b10,
        REM_U  = 2'b11
    } div_op_t;

    // Branch / jump types.
    typedef enum logic [3:0] {
        BR_NONE = 4'd0,
        BR_EQ   = 4'd1,
        BR_NE   = 4'd2,
        BR_LT   = 4'd3,
        BR_GE   = 4'd4,
        BR_LTU  = 4'd5,
        BR_GEU  = 4'd6,
        BR_JAL  = 4'd7,
        BR_JALR = 4'd8
    } br_op_t;

    // Memory access sizes.
    typedef enum logic [1:0] {
        MEM_BYTE   = 2'd0,
        MEM_HALF   = 2'd1,
        MEM_WORD   = 2'd2,
        MEM_DOUBLE = 2'd3
    } mem_size_t;

    // Atomic operations.
    typedef enum logic [3:0] {
        AMO_NONE = 4'd0,
        AMO_LR   = 4'd1,
        AMO_SC   = 4'd2,
        AMO_SWAP = 4'd3,
        AMO_ADD  = 4'd4,
        AMO_XOR  = 4'd5,
        AMO_AND  = 4'd6,
        AMO_OR   = 4'd7,
        AMO_MIN  = 4'd8,
        AMO_MAX  = 4'd9,
        AMO_MINU = 4'd10,
        AMO_MAXU = 4'd11
    } amo_op_t;

    // CSR operations.
    typedef enum logic [1:0] {
        CSR_NONE  = 2'd0,
        CSR_WRITE = 2'd1,
        CSR_SET   = 2'd2,
        CSR_CLEAR = 2'd3
    } csr_op_t;

    // Floating-point operations (is_double selects F vs D).
    typedef enum logic [4:0] {
        FPU_NONE      = 5'd0,
        FPU_ADD       = 5'd1,
        FPU_SUB       = 5'd2,
        FPU_MUL       = 5'd3,
        FPU_FMADD     = 5'd4,
        FPU_FMSUB     = 5'd5,
        FPU_FNMSUB    = 5'd6,
        FPU_FNMADD    = 5'd7,
        FPU_DIV       = 5'd8,
        FPU_SQRT      = 5'd9,
        FPU_SGNJ      = 5'd10,
        FPU_SGNJN     = 5'd11,
        FPU_SGNJX     = 5'd12,
        FPU_MIN       = 5'd13,
        FPU_MAX       = 5'd14,
        FPU_FEQ       = 5'd15,
        FPU_FLT       = 5'd16,
        FPU_FLE       = 5'd17,
        FPU_FCLASS    = 5'd18,
        FPU_MV_X_W    = 5'd19,
        FPU_MV_W_X    = 5'd20,
        FPU_CVT_W_F   = 5'd21, // fcvt.w.{s,d}
        FPU_CVT_WU_F  = 5'd22, // fcvt.wu.{s,d}
        FPU_CVT_F_W   = 5'd23, // fcvt.{s,d}.w
        FPU_CVT_F_WU  = 5'd24, // fcvt.{s,d}.wu
        FPU_CVT_S_D   = 5'd25, // fcvt.s.d
        FPU_CVT_D_S   = 5'd26  // fcvt.d.s
    } fpu_op_t;

    // IEEE-754 rounding modes.
    localparam logic [2:0] RM_RNE = 3'b000;
    localparam logic [2:0] RM_RTZ = 3'b001;
    localparam logic [2:0] RM_RDN = 3'b010;
    localparam logic [2:0] RM_RUP = 3'b011;
    localparam logic [2:0] RM_RMM = 3'b100;
    localparam logic [2:0] RM_DYN = 3'b111;

    // Decoded micro-operation produced by vortex_decode.
    typedef struct packed {
        fu_t        fu;
        alu_op_t    alu_op;
        mul_op_t    mul_op;
        div_op_t    div_op;
        br_op_t     br_op;
        fpu_op_t    fpu_op;
        amo_op_t    amo_op;
        csr_op_t    csr_op;
        mem_size_t  mem_size;
        logic       mem_read;
        logic       mem_write;
        logic       mem_unsigned;
        logic       mem_fp;
        logic       fp_double;
        logic [2:0] fp_rm;
        logic       use_imm;
        logic       use_pc;
        logic       rs1_used;
        logic       rs2_used;
        logic       rs1_fp;
        logic       rs2_fp;
        logic       rs3_fp;
        logic       rd_write;
        logic       rd_fp;
        logic [4:0] rs1;
        logic [4:0] rs2;
        logic [4:0] rs3;
        logic [4:0] rd;
        word_t      imm;
        csridx_t    csr_addr;
        logic       csr_read;
        logic       csr_write;
        logic       csr_imm;
        logic       is_fence;
        logic       is_fence_i;
        logic       is_mret;
        logic       is_wfi;
        logic       is_ecall;
        logic       is_ebreak;
        logic       is_serializing;
        logic       illegal;
    } decoded_uop_t;

    // Branch predictor metadata carried from fetch to execute.
    typedef struct packed {
        logic        pred_taken;
        word_t       pred_target;
        logic [9:0]  ghr;
        logic [2:0]  ras_tos;
        logic        btb_hit;
    } bpred_meta_t;

    // Check whether a CSR address is implemented in Vortex.
    function automatic logic csr_implemented(input csridx_t address);
        case (address)
            CSR_FFLAGS, CSR_FRM, CSR_FCSR,
            CSR_MSTATUS, CSR_MISA, CSR_MIE, CSR_MTVEC, CSR_MSTATUSH,
            CSR_MSCRATCH, CSR_MEPC, CSR_MCAUSE, CSR_MTVAL, CSR_MIP,
            CSR_MCYCLE, CSR_MINSTRET, CSR_MCYCLEH, CSR_MINSTRETH,
            CSR_MHARTID, CSR_MWBERR,
            12'h306, 12'h30A, 12'h31A, 12'h320, // mcounteren, menvcfg(h), mcountinhibit
            12'hC00, 12'hC02, 12'hC80, 12'hC82, // cycle, instret and high halves
            12'hF11, 12'hF12, 12'hF13, 12'hF15: begin // mvendorid, marchid, mimpid, mconfigptr
                return 1'b1;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction

endpackage
`endif
