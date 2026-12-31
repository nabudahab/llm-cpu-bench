`ifndef VORTEX_PKG_VH
`define VORTEX_PKG_VH

// Shared ISA encodings, decoded micro-op packet and execution enums for Vortex cores.
package vortex_pkg;
    typedef enum logic [3:0] {
        EU_ALU          = 4'd0,
        EU_BR           = 4'd1,
        EU_MUL          = 4'd2,
        EU_DIV          = 4'd3,
        EU_CLMUL        = 4'd4,
        EU_LSU          = 4'd5,
        EU_FPU_MISC     = 4'd6,
        EU_FPU_CVT      = 4'd7,
        EU_FPU_FMA32    = 4'd8,
        EU_FPU_FMA64    = 4'd9,
        EU_FPU_DIVSQRT  = 4'd10,
        EU_CSR          = 4'd11,
        EU_SYS          = 4'd12
    } exec_unit_t;

    // Integer + Zba + Zbb + Zbs + Zbkb + Zicond ALU operations.
    typedef enum logic [5:0] {
        ALU_ADD         = 6'd0,
        ALU_SUB         = 6'd1,
        ALU_SLL         = 6'd2,
        ALU_SLT         = 6'd3,
        ALU_SLTU        = 6'd4,
        ALU_XOR         = 6'd5,
        ALU_SRL         = 6'd6,
        ALU_SRA         = 6'd7,
        ALU_OR          = 6'd8,
        ALU_AND         = 6'd9,
        ALU_LUI         = 6'd10,
        // Zba
        ALU_SH1ADD      = 6'd11,
        ALU_SH2ADD      = 6'd12,
        ALU_SH3ADD      = 6'd13,
        // Zbb
        ALU_ANDN        = 6'd14,
        ALU_ORN         = 6'd15,
        ALU_XNOR        = 6'd16,
        ALU_CLZ         = 6'd17,
        ALU_CTZ         = 6'd18,
        ALU_CPOP        = 6'd19,
        ALU_MAX         = 6'd20,
        ALU_MAXU        = 6'd21,
        ALU_MIN         = 6'd22,
        ALU_MINU        = 6'd23,
        ALU_SEXT_B      = 6'd24,
        ALU_SEXT_H      = 6'd25,
        ALU_ROL         = 6'd26,
        ALU_ROR         = 6'd27,
        ALU_ORC_B       = 6'd28,
        ALU_REV8        = 6'd29,
        // Zbs
        ALU_BCLR        = 6'd30,
        ALU_BEXT        = 6'd31,
        ALU_BINV        = 6'd32,
        ALU_BSET        = 6'd33,
        // Zbkb (PACK with rs2=x0 also implements Zbb ZEXT.H on RV32)
        ALU_PACK        = 6'd34,
        ALU_PACKH       = 6'd35,
        ALU_BREV8       = 6'd36,
        ALU_ZIP         = 6'd37,
        ALU_UNZIP       = 6'd38,
        // Zicond
        ALU_CZERO_EQZ   = 6'd39,
        ALU_CZERO_NEZ   = 6'd40
    } alu_op_t;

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
    } br_op_t;

    typedef enum logic [1:0] {
        MUL_LOW     = 2'b00,
        MUL_HIGH_SS = 2'b01,
        MUL_HIGH_SU = 2'b10,
        MUL_HIGH_UU = 2'b11
    } mul_op_t;

    typedef enum logic [1:0] {
        DIV_SIGNED   = 2'b00,
        DIV_UNSIGNED = 2'b01,
        REM_SIGNED   = 2'b10,
        REM_UNSIGNED = 2'b11
    } div_op_t;

    typedef enum logic [1:0] {
        CLMUL_LO = 2'b00,
        CLMUL_R  = 2'b01,
        CLMUL_HI = 2'b10
    } clmul_op_t;

    typedef enum logic [2:0] {
        LSU_LOAD  = 3'd0,
        LSU_STORE = 3'd1,
        LSU_LR    = 3'd2,
        LSU_SC    = 3'd3,
        LSU_AMO   = 3'd4
    } lsu_op_t;

    typedef enum logic [1:0] {
        SIZE_B = 2'd0,
        SIZE_H = 2'd1,
        SIZE_W = 2'd2,
        SIZE_D = 2'd3
    } lsu_size_t;

    typedef enum logic [3:0] {
        AMO_SWAP = 4'd0,
        AMO_ADD  = 4'd1,
        AMO_XOR  = 4'd2,
        AMO_AND  = 4'd3,
        AMO_OR   = 4'd4,
        AMO_MIN  = 4'd5,
        AMO_MAX  = 4'd6,
        AMO_MINU = 4'd7,
        AMO_MAXU = 4'd8
    } amo_op_t;

    typedef enum logic [4:0] {
        // FPU misc (1-cycle)
        FPU_SGNJ     = 5'd0,
        FPU_SGNJN    = 5'd1,
        FPU_SGNJX    = 5'd2,
        FPU_MIN      = 5'd3,
        FPU_MAX      = 5'd4,
        FPU_MINM     = 5'd5,  // Zfa
        FPU_MAXM     = 5'd6,  // Zfa
        FPU_FEQ      = 5'd7,
        FPU_FLT      = 5'd8,
        FPU_FLE      = 5'd9,
        FPU_FLTQ     = 5'd10, // Zfa
        FPU_FLEQ     = 5'd11, // Zfa
        FPU_CLASS    = 5'd12,
        FPU_MV_XW    = 5'd13,
        FPU_MV_WX    = 5'd14,
        FPU_MVH_XD   = 5'd15, // Zfa
        FPU_MVP_DX   = 5'd16, // Zfa
        FPU_FLI      = 5'd17, // Zfa
        // FPU convert (2-cycle)
        FPU_CVT_WS   = 5'd18,
        FPU_CVT_WUS  = 5'd19,
        FPU_CVT_WD   = 5'd20,
        FPU_CVT_WUD  = 5'd21,
        FPU_CVT_SW   = 5'd22,
        FPU_CVT_SWU  = 5'd23,
        FPU_CVT_DW   = 5'd24,
        FPU_CVT_DWU  = 5'd25,
        FPU_CVT_SD   = 5'd26,
        FPU_CVT_DS   = 5'd27,
        FPU_ROUND    = 5'd28, // Zfa FROUND
        FPU_ROUNDNX  = 5'd29, // Zfa FROUNDNX
        FPU_CVTMOD   = 5'd30  // Zfa FCVTMOD.W.D
    } fpu_subop_t;

    // FMA / DivSqrt sub-operations (separate compact enum).
    typedef enum logic [2:0] {
        FMA_ADD    = 3'd0,
        FMA_SUB    = 3'd1,
        FMA_MUL    = 3'd2,
        FMA_MADD   = 3'd3,
        FMA_MSUB   = 3'd4,
        FMA_NMSUB  = 3'd5,
        FMA_NMADD  = 3'd6,
        FMA_SQRT   = 3'd7  // used with EU_FPU_DIVSQRT (0=FDIV, 7=FSQRT)
    } fma_op_t;

    typedef enum logic [3:0] {
        SYS_NONE    = 4'd0,
        SYS_FENCE   = 4'd1,
        SYS_FENCE_I = 4'd2,
        SYS_PAUSE   = 4'd3,
        SYS_ECALL   = 4'd4,
        SYS_EBREAK  = 4'd5,
        SYS_MRET    = 4'd6,
        SYS_WFI     = 4'd7,
        SYS_CSRRW   = 4'd8,
        SYS_CSRRS   = 4'd9,
        SYS_CSRRC   = 4'd10
    } sys_op_t;

    // IEEE-754 rounding modes.
    localparam logic [2:0] RM_RNE = 3'b000;
    localparam logic [2:0] RM_RTZ = 3'b001;
    localparam logic [2:0] RM_RDN = 3'b010;
    localparam logic [2:0] RM_RUP = 3'b011;
    localparam logic [2:0] RM_RMM = 3'b100;
    localparam logic [2:0] RM_DYN = 3'b111;

    // IEEE-754 exception flags: [4]=NV, [3]=DZ, [2]=OF, [1]=UF, [0]=NX.
    localparam int FFLAG_NX = 0;
    localparam int FFLAG_UF = 1;
    localparam int FFLAG_OF = 2;
    localparam int FFLAG_DZ = 3;
    localparam int FFLAG_NV = 4;

    localparam logic [31:0] CANON_QNAN_S = 32'h7fc00000;
    localparam logic [63:0] CANON_QNAN_D = 64'h7ff8000000000000;

    typedef struct packed {
        logic        illegal;
        logic        is_compressed;
        logic        is_fp_op;      // requires mstatus.FS != 0
        logic        modifies_fp;   // sets mstatus.FS = Dirty
        exec_unit_t  unit;
        alu_op_t     alu_op;
        br_op_t      br_op;
        mul_op_t     mul_op;
        div_op_t     div_op;
        clmul_op_t   clmul_op;
        lsu_op_t     lsu_op;
        lsu_size_t   lsu_size;
        logic        lsu_unsigned;
        amo_op_t     amo_op;
        fpu_subop_t  fpu_op;
        fma_op_t     fma_op;
        logic        fp_double;
        logic [2:0]  fp_rm;         // resolved rounding mode (0..4)
        sys_op_t     sys_op;
        logic [4:0]  rs1;
        logic [4:0]  rs2;
        logic [4:0]  rs3;
        logic [4:0]  rd;
        logic        use_rs1;
        logic        use_rs2;
        logic        use_rs3;
        logic        rs1_fp;
        logic        rs2_fp;
        logic        rs3_fp;
        logic        rd_wr;
        logic        rd_fp;
        logic        use_imm;
        logic        op_a_pc;
        logic [31:0] imm;
        logic [11:0] csr_addr;
        logic        csr_imm;
    } uop_t;

    // Helper: check NaN-boxing of an FP32 value stored in a 64-bit FP register.
    function automatic logic [31:0] unbox_f32(input logic [63:0] val);
        if (val[63:32] == 32'hffff_ffff) begin
            return val[31:0];
        end
        else begin
            return CANON_QNAN_S;
        end
    endfunction

    function automatic logic [63:0] box_f32(input logic [31:0] val);
        return {32'hffff_ffff, val};
    endfunction
endpackage
`endif
