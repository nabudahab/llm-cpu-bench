`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "riscv_pkg.vh"
`include "core_memory_pkg.vh"
`include "core_config.vh"

// Architecture package for Prism-Apex (RV32IMAC + Zba/Zbb/Zbc/Zbs + Zicond + Zicsr + Zifencei,
// with optional F/D extensions enabled through core.toml).
package core_uarch_pkg;
    import riscv_pkg::*;

    parameter bit E_EXTENSION      = `PRISM_ISA_E;
    parameter bit M_EXTENSION      = `PRISM_ISA_M;
    parameter bit A_EXTENSION      = `PRISM_ISA_A;
    parameter bit C_EXTENSION      = `PRISM_ISA_C;
    parameter bit F_EXTENSION      = `PRISM_ISA_F;
    parameter bit D_EXTENSION      = `PRISM_ISA_D;
    parameter bit ZBA_EXTENSION    = `PRISM_ISA_ZBA;
    parameter bit ZBB_EXTENSION    = `PRISM_ISA_ZBB;
    parameter bit ZBC_EXTENSION    = `PRISM_ISA_ZBC;
    parameter bit ZBS_EXTENSION    = `PRISM_ISA_ZBS;
    parameter bit ZICOND_EXTENSION = `PRISM_ISA_ZICOND;

    parameter int RESERVATION_BYTES = `PRISM_CORE_RESERVATION_BYTES;

    localparam logic [25:0] ISA_EXTENSIONS =
        (26'(A_EXTENSION) << 0)  |
        (26'(C_EXTENSION) << 2)  |
        (26'(D_EXTENSION) << 3)  |
        (E_EXTENSION ? (26'd1 << 4) : (26'd1 << 8)) |
        (26'(F_EXTENSION) << 5)  |
        (26'(M_EXTENSION) << 12);

    localparam string ISA_MARCH = {
        "rv32",
        E_EXTENSION      ? "e"       : "i",
        M_EXTENSION      ? "m"       : "",
        A_EXTENSION      ? "a"       : "",
        F_EXTENSION      ? "f"       : "",
        D_EXTENSION      ? "d"       : "",
        C_EXTENSION      ? "c"       : "",
        "_zicsr_zifencei",
        ZBA_EXTENSION    ? "_zba"    : "",
        ZBB_EXTENSION    ? "_zbb"    : "",
        ZBC_EXTENSION    ? "_zbc"    : "",
        ZBS_EXTENSION    ? "_zbs"    : "",
        ZICOND_EXTENSION ? "_zicond" : ""
    };
    localparam string ISA_CUSTOM_EXTENSIONS = "";

    localparam int PC_ZERO_BITS = C_EXTENSION ? 1 : 2;
    localparam int LINE_BYTES   = 16; // 16-byte cache lines (2 x 64-bit beats)
    localparam int LINE_OFF_W   = $clog2(LINE_BYTES);
    localparam int LINE_BEATS   = LINE_BYTES / 8;

    // CSR addresses used by Apex
    localparam csridx_t CSR_FFLAGS     = 12'h001;
    localparam csridx_t CSR_FRM        = 12'h002;
    localparam csridx_t CSR_FCSR       = 12'h003;
    localparam csridx_t CSR_MCOUNTEREN = 12'h306;
    localparam csridx_t CSR_MENVCFG    = 12'h30A;
    localparam csridx_t CSR_MENVCFGH   = 12'h31A;
    localparam csridx_t CSR_MCOUNTINH  = 12'h320;
    localparam csridx_t CSR_CYCLE      = 12'hC00;
    localparam csridx_t CSR_TIME       = 12'hC01;
    localparam csridx_t CSR_INSTRET    = 12'hC02;
    localparam csridx_t CSR_CYCLEH     = 12'hC80;
    localparam csridx_t CSR_TIMEH      = 12'hC81;
    localparam csridx_t CSR_INSTRETH   = 12'hC82;
    localparam csridx_t CSR_MVENDORID  = 12'hF11;
    localparam csridx_t CSR_MARCHID    = 12'hF12;
    localparam csridx_t CSR_MIMPID     = 12'hF13;
    localparam csridx_t CSR_MCONFIGPTR = 12'hF15;

    // ALU operations covering RV32I + Zba + Zbb + Zbs + Zicond.
    typedef enum logic [5:0] {
        ALU_ADD      = 6'd0,
        ALU_SUB      = 6'd1,
        ALU_SLL      = 6'd2,
        ALU_SRL      = 6'd3,
        ALU_SRA      = 6'd4,
        ALU_SLT      = 6'd5,
        ALU_SLTU     = 6'd6,
        ALU_XOR      = 6'd7,
        ALU_OR       = 6'd8,
        ALU_AND      = 6'd9,
        ALU_PASS_B   = 6'd10, // LUI
        // Zba
        ALU_SH1ADD   = 6'd16,
        ALU_SH2ADD   = 6'd17,
        ALU_SH3ADD   = 6'd18,
        // Zbb
        ALU_ANDN     = 6'd20,
        ALU_ORN      = 6'd21,
        ALU_XNOR     = 6'd22,
        ALU_MIN      = 6'd23,
        ALU_MINU     = 6'd24,
        ALU_MAX      = 6'd25,
        ALU_MAXU     = 6'd26,
        ALU_ROL      = 6'd27,
        ALU_ROR      = 6'd28,
        ALU_SEXTB    = 6'd29,
        ALU_SEXTH    = 6'd30,
        ALU_ZEXTH    = 6'd31,
        ALU_CLZ      = 6'd32,
        ALU_CTZ      = 6'd33,
        ALU_CPOP     = 6'd34,
        ALU_ORCB     = 6'd35,
        ALU_REV8     = 6'd36,
        // Zbs
        ALU_BSET     = 6'd40,
        ALU_BCLR     = 6'd41,
        ALU_BINV     = 6'd42,
        ALU_BEXT     = 6'd43,
        // Zicond
        ALU_CZERO_EQ = 6'd48,
        ALU_CZERO_NE = 6'd49
    } apex_alu_op_t;

    // Multiply/divide/clmul operations
    typedef enum logic [3:0] {
        MDU_MUL    = 4'd0,
        MDU_MULH   = 4'd1,
        MDU_MULHSU = 4'd2,
        MDU_MULHU  = 4'd3,
        MDU_DIV    = 4'd4,
        MDU_DIVU   = 4'd5,
        MDU_REM    = 4'd6,
        MDU_REMU   = 4'd7,
        MDU_CLMUL  = 4'd8,
        MDU_CLMULH = 4'd9,
        MDU_CLMULR = 4'd10
    } apex_mdu_op_t;

    // Atomic operations matching apex_ram commit arbiter encoding.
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
    } apex_amo_op_t;

    // Floating-point operations (RV32F + RV32D).
    typedef enum logic [4:0] {
        FPU_ADD     = 5'd0,
        FPU_SUB     = 5'd1,
        FPU_MUL     = 5'd2,
        FPU_DIV     = 5'd3,
        FPU_SQRT    = 5'd4,
        FPU_FMADD   = 5'd5,
        FPU_FMSUB   = 5'd6,
        FPU_FNMSUB  = 5'd7,
        FPU_FNMADD  = 5'd8,
        FPU_SGNJ    = 5'd9,
        FPU_SGNJN   = 5'd10,
        FPU_SGNJX   = 5'd11,
        FPU_MIN     = 5'd12,
        FPU_MAX     = 5'd13,
        FPU_FEQ     = 5'd14,
        FPU_FLT     = 5'd15,
        FPU_FLE     = 5'd16,
        FPU_CLASS   = 5'd17,
        FPU_MV_XW   = 5'd18,
        FPU_MV_WX   = 5'd19,
        FPU_CVT_WF  = 5'd20,
        FPU_CVT_WUF = 5'd21,
        FPU_CVT_FW  = 5'd22,
        FPU_CVT_FWU = 5'd23,
        FPU_CVT_SD  = 5'd24,
        FPU_CVT_DS  = 5'd25
    } apex_fpu_op_t;

    // Execution unit class
    typedef enum logic [3:0] {
        FU_ALU    = 4'd0,
        FU_BRANCH = 4'd1,
        FU_LOAD   = 4'd2,
        FU_STORE  = 4'd3,
        FU_MDU    = 4'd4,
        FU_AMO    = 4'd5,
        FU_CSR    = 4'd6,
        FU_SYS    = 4'd7,
        FU_FPU    = 4'd8,
        FU_FLOAD  = 4'd9,
        FU_FSTORE = 4'd10
    } apex_fu_t;

    typedef enum logic [2:0] {
        WB_ALU  = 3'd0,
        WB_MEM  = 3'd1,
        WB_PC   = 3'd2,
        WB_MDU  = 3'd3,
        WB_CSR  = 3'd4,
        WB_AMO  = 3'd5,
        WB_FPU  = 3'd6,
        WB_FMEM = 3'd7
    } apex_wb_sel_t;

    typedef enum logic [1:0] {
        SYS_NONE   = 2'd0,
        SYS_FENCE  = 2'd1,
        SYS_FENCEI = 2'd2,
        SYS_WFI    = 2'd3
    } apex_sys_op_t;

    typedef enum logic [2:0] {
        BR_NONE = 3'd0,
        BR_COND = 3'd1,
        BR_JAL  = 3'd2,
        BR_JALR = 3'd3
    } apex_br_type_t;

    typedef struct packed {
        logic       valid;
        logic       is_interrupt;
        logic [4:0] cause;
        word_t      tval;
    } apex_exc_t;

    // Global commit bus commands sent to apex_ram.
    typedef enum logic [1:0] {
        COMMIT_IDLE   = 2'd0,
        COMMIT_WRITE  = 2'd1,
        COMMIT_ATOMIC = 2'd2
    } apex_commit_cmd_t;

    // Decoded control bundle passed from D -> X -> M -> W.
    typedef struct packed {
        apex_fu_t      fu;
        apex_alu_op_t  alu_op;
        apex_mdu_op_t  mdu_op;
        apex_amo_op_t  amo_op;
        apex_fpu_op_t  fpu_op;
        apex_wb_sel_t  wb_sel;
        apex_br_type_t br_type;
        apex_sys_op_t  sys_op;
        logic [2:0]    funct3;
        logic [4:0]    rs1;
        logic [4:0]    rs2;
        logic [4:0]    rs3;
        logic [4:0]    rd;
        logic          uses_rs1;
        logic          uses_rs2;
        logic          uses_frs1;
        logic          uses_frs2;
        logic          uses_frs3;
        logic          rd_wen;
        logic          frd_wen;
        logic          is_fp;     // requires mstatus.FS != 0
        logic          is_dp;     // double-precision FP op or FLD/FSD
        logic          fp_uses_rm;
        logic          op_a_pc;   // ALU operand A = PC
        logic          op_b_imm;  // ALU operand B = imm
        logic          is_mret;
        logic          is_ecall;
        logic          is_ebreak;
        logic          csr_imm;
        logic [1:0]    csr_op;    // 00=W, 01=S, 10=C
        logic          is_comp;   // original instruction was 16-bit
        logic          illegal;
    } apex_ctrl_t;

    // Branch predictor constants
    localparam int BTB_BITS = 8; // 256 entries default
    localparam int GHR_BITS = 10; // 1024-entry gshare default
    localparam int RAS_DEPTH = 8;

    // Helper: leading zeros for 32-bit word
    function automatic logic [5:0] clz32(input logic [31:0] x);
        logic [5:0] n;
        logic [31:0] y;
        n = 6'd0;
        y = x;
        if (y == 32'd0) begin
            return 6'd32;
        end
        if (y[31:16] == 16'd0) begin
            n = n + 6'd16;
            y = y << 16;
        end
        if (y[31:24] == 8'd0) begin
            n = n + 6'd8;
            y = y << 8;
        end
        if (y[31:28] == 4'd0) begin
            n = n + 6'd4;
            y = y << 4;
        end
        if (y[31:30] == 2'd0) begin
            n = n + 6'd2;
            y = y << 2;
        end
        if (y[31] == 1'b0) begin
            n = n + 6'd1;
        end
        return n;
    endfunction

    // Helper: trailing zeros for 32-bit word
    function automatic logic [5:0] ctz32(input logic [31:0] x);
        logic [31:0] rev;
        for (int i = 0; i < 32; i++) begin
            rev[i] = x[31 - i];
        end
        return clz32(rev);
    endfunction

    // Helper: popcount for 32-bit word
    function automatic logic [5:0] cpop32(input logic [31:0] x);
        logic [5:0] c;
        c = 6'd0;
        for (int i = 0; i < 32; i++) begin
            c = c + {5'd0, x[i]};
        end
        return c;
    endfunction
endpackage
`endif
