`ifndef APEX_PKG_VH
`define APEX_PKG_VH

`include "apex_fpu_pkg.vh"

package apex_pkg;
    // RV32 major opcodes
    localparam logic [6:0] OP_LOAD     = 7'b0000011;
    localparam logic [6:0] OP_LOAD_FP  = 7'b0000111;
    localparam logic [6:0] OP_MISC_MEM = 7'b0001111;
    localparam logic [6:0] OP_OP_IMM   = 7'b0010011;
    localparam logic [6:0] OP_AUIPC    = 7'b0010111;
    localparam logic [6:0] OP_STORE    = 7'b0100011;
    localparam logic [6:0] OP_STORE_FP = 7'b0100111;
    localparam logic [6:0] OP_AMO      = 7'b0101111;
    localparam logic [6:0] OP_OP       = 7'b0110011;
    localparam logic [6:0] OP_LUI      = 7'b0110111;
    localparam logic [6:0] OP_MADD     = 7'b1000011;
    localparam logic [6:0] OP_MSUB     = 7'b1000111;
    localparam logic [6:0] OP_NMSUB    = 7'b1001011;
    localparam logic [6:0] OP_NMADD    = 7'b1001111;
    localparam logic [6:0] OP_OP_FP    = 7'b1010011;
    localparam logic [6:0] OP_BRANCH   = 7'b1100011;
    localparam logic [6:0] OP_JALR     = 7'b1100111;
    localparam logic [6:0] OP_JAL      = 7'b1101111;
    localparam logic [6:0] OP_SYSTEM   = 7'b1110011;

    // ALU ops (RV32I + Zba + Zbb + Zbs + Zicond)
    typedef enum logic [5:0] {
        ALU_ADD    = 6'd0,
        ALU_SUB    = 6'd1,
        ALU_SLL    = 6'd2,
        ALU_SLT    = 6'd3,
        ALU_SLTU   = 6'd4,
        ALU_XOR    = 6'd5,
        ALU_SRL    = 6'd6,
        ALU_SRA    = 6'd7,
        ALU_OR     = 6'd8,
        ALU_AND    = 6'd9,
        // Zba
        ALU_SH1ADD = 6'd10,
        ALU_SH2ADD = 6'd11,
        ALU_SH3ADD = 6'd12,
        // Zbb
        ALU_ANDN   = 6'd13,
        ALU_ORN    = 6'd14,
        ALU_XNOR   = 6'd15,
        ALU_CLZ    = 6'd16,
        ALU_CTZ    = 6'd17,
        ALU_CPOP   = 6'd18,
        ALU_MAX    = 6'd19,
        ALU_MAXU   = 6'd20,
        ALU_MIN    = 6'd21,
        ALU_MINU   = 6'd22,
        ALU_SEXT_B = 6'd23,
        ALU_SEXT_H = 6'd24,
        ALU_ZEXT_H = 6'd25,
        ALU_ROL    = 6'd26,
        ALU_ROR    = 6'd27,
        ALU_ORC_B  = 6'd28,
        ALU_REV8   = 6'd29,
        // Zbs
        ALU_BCLR   = 6'd30,
        ALU_BEXT   = 6'd31,
        ALU_BINV   = 6'd32,
        ALU_BSET   = 6'd33,
        // Zicond
        ALU_CZERO_EQZ = 6'd34,
        ALU_CZERO_NEZ = 6'd35,
        // Pass-through B (LUI)
        ALU_PASS_B = 6'd36
    } alu_op_t;

    typedef enum logic [2:0] {
        BR_NONE = 3'd0,
        BR_EQ   = 3'd1,
        BR_NE   = 3'd2,
        BR_LT   = 3'd3,
        BR_GE   = 3'd4,
        BR_LTU  = 3'd5,
        BR_GEU  = 3'd6,
        BR_JAL  = 3'd7
    } br_op_t;

    typedef enum logic [2:0] {
        MEM_BYTE   = 3'd0,
        MEM_HALF   = 3'd1,
        MEM_WORD   = 3'd2,
        MEM_DOUBLE = 3'd3,
        MEM_UBYTE  = 3'd4,
        MEM_UHALF  = 3'd5
    } mem_size_t;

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

    typedef enum logic [2:0] {
        MUL_NONE   = 3'd0,
        MUL_MUL    = 3'd1,
        MUL_MULH   = 3'd2,
        MUL_MULHSU = 3'd3,
        MUL_MULHU  = 3'd4
    } mul_op_t;

    typedef enum logic [2:0] {
        DIV_NONE = 3'd0,
        DIV_DIV  = 3'd1,
        DIV_DIVU = 3'd2,
        DIV_REM  = 3'd3,
        DIV_REMU = 3'd4
    } div_op_t;

    typedef enum logic [2:0] {
        SYS_NONE   = 3'd0,
        SYS_CSR    = 3'd1,
        SYS_ECALL  = 3'd2,
        SYS_EBREAK = 3'd3,
        SYS_MRET   = 3'd4,
        SYS_WFI    = 3'd5,
        SYS_FENCE  = 3'd6,
        SYS_FENCEI = 3'd7
    } sys_op_t;

    typedef enum logic [1:0] {
        CSR_RW = 2'd0,
        CSR_RS = 2'd1,
        CSR_RC = 2'd2
    } csr_op_t;

    typedef enum logic [3:0] {
        UNIT_ALU  = 4'd0,
        UNIT_BR   = 4'd1,
        UNIT_LOAD = 4'd2,
        UNIT_STR  = 4'd3,
        UNIT_AMO  = 4'd4,
        UNIT_MUL  = 4'd5,
        UNIT_DIV  = 4'd6,
        UNIT_SYS  = 4'd7,
        UNIT_FPU  = 4'd8
    } unit_t;

    typedef struct packed {
        logic       valid;
        logic       illegal;
        logic [31:0] raw;
        unit_t      unit;
        alu_op_t    alu_op;
        br_op_t     br_op;
        logic       is_jalr;
        mem_size_t  mem_size;
        logic       mem_fp;      // FLW/FLD/FSW/FSD
        amo_op_t    amo_op;
        mul_op_t    mul_op;
        div_op_t    div_op;
        sys_op_t    sys_op;
        csr_op_t    csr_op;
        logic       csr_imm;
        logic [11:0] csr_addr;
        apex_fpu_pkg::fpu_op_t fpu_op;
        logic       fpu_double;
        logic [2:0] fpu_rm;
        logic       fpu_uses_fs1;
        logic       fpu_uses_fs2;
        logic       fpu_uses_fs3;
        logic       fpu_writes_fd;
        logic       fpu_writes_rd;
        logic [4:0] rs1;
        logic [4:0] rs2;
        logic [4:0] rs3;
        logic [4:0] rd;
        logic       uses_rs1;
        logic       uses_rs2;
        logic       writes_rd;
        logic       use_pc_a;
        logic       use_imm_b;
        logic [31:0] imm;
    } uop_t;
endpackage

`endif
