`ifndef PHOENIX_PKG_VH
`define PHOENIX_PKG_VH
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"

// Shared instruction decode, functional-unit and CSR types for Phoenix cores.
package phoenix_pkg;
    import riscv_pkg::*;

    // Functional unit classification.
    typedef enum logic [3:0] {
        FU_ALU      = 4'd0,
        FU_BRANCH   = 4'd1,
        FU_MUL      = 4'd2,
        FU_DIV      = 4'd3,
        FU_LSU      = 4'd4,
        FU_FPU_FAST = 4'd5,
        FU_FPU_FMA  = 4'd6,
        FU_FPU_CVT  = 4'd7,
        FU_FPU_DIV  = 4'd8,
        FU_CSR_SYS  = 4'd9
    } fu_t;

    // Integer ALU + B (Zba/Zbb/Zbs) + Zicond operation codes.
    // Adder/compare ops occupy 0..15 with direct control bits:
    //   op[3]       = is_sub (1 for SUB/SLT/SLTU/MIN/MAX/MINU/MAXU)
    //   !op[3]&op[2]= special add_a selected by op[1:0] (0=pc, 1..3=a<<1..3)
    //   op[1]       = is_max (for MIN/MAX/MINU/MAXU; 0 for SLT/SLTU)
    //   op[0]       = is_signed (for SLT/MIN/MAX; 0 for SLTU/MINU/MAXU)
    // Shift/rotate ops occupy 16..23 (op[5:3] == 3'b010) with direct control bits:
    //   op[2]       = is_left (1 for SLL/ROL)
    //   op[1]       = is_rot  (1 for ROL/ROR)
    //   op[0]       = is_sra  (1 for SRA)
    typedef enum logic [5:0] {
        // Adder ops (is_sub = 0)
        ALU_ADD       = 6'd0,
        ALU_AUIPC     = 6'd4,
        ALU_SH1ADD    = 6'd5,
        ALU_SH2ADD    = 6'd6,
        ALU_SH3ADD    = 6'd7,
        // Subtractor / compare ops (is_sub = 1)
        ALU_SLTU      = 6'd8,
        ALU_SLT       = 6'd9,
        ALU_SUB       = 6'd10,
        ALU_MINU      = 6'd12,
        ALU_MIN       = 6'd13,
        ALU_MAXU      = 6'd14,
        ALU_MAX       = 6'd15,
        // Shift / rotate ops (op[5:3] == 3'b010)
        ALU_SRL       = 6'd16,
        ALU_SRA       = 6'd17,
        ALU_ROR       = 6'd18,
        ALU_SLL       = 6'd20,
        ALU_ROL       = 6'd22,
        // Other non-adder ops
        ALU_LUI       = 6'd24,
        ALU_XOR       = 6'd25,
        ALU_OR        = 6'd26,
        ALU_AND       = 6'd27,
        ALU_ANDN      = 6'd28,
        ALU_ORN       = 6'd29,
        ALU_XNOR      = 6'd30,
        ALU_CLZ       = 6'd31,
        ALU_CTZ       = 6'd32,
        ALU_CPOP      = 6'd33,
        ALU_SEXT_B    = 6'd34,
        ALU_SEXT_H    = 6'd35,
        ALU_ZEXT_H    = 6'd36,
        ALU_ORC_B     = 6'd37,
        ALU_REV8      = 6'd38,
        ALU_BCLR      = 6'd39,
        ALU_BEXT      = 6'd40,
        ALU_BINV      = 6'd41,
        ALU_BSET      = 6'd42,
        ALU_CZERO_EQZ = 6'd43,
        ALU_CZERO_NEZ = 6'd44
    } alu_op_t;

    // Branch / jump types.
    typedef enum logic [3:0] {
        BR_BEQ  = 4'd0,
        BR_BNE  = 4'd1,
        BR_BLT  = 4'd2,
        BR_BGE  = 4'd3,
        BR_BLTU = 4'd4,
        BR_BGEU = 4'd5,
        BR_JAL  = 4'd6,
        BR_JALR = 4'd7
    } branch_op_t;

    // Multiply / divide ops match funct3[1:0].
    typedef enum logic [1:0] {
        MUL_MUL    = 2'b00,
        MUL_MULH   = 2'b01,
        MUL_MULHSU = 2'b10,
        MUL_MULHU  = 2'b11
    } mul_op_t;

    typedef enum logic [1:0] {
        DIV_DIV  = 2'b00,
        DIV_DIVU = 2'b01,
        DIV_REM  = 2'b10,
        DIV_REMU = 2'b11
    } div_op_t;

    // LSU memory access operations.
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
        LSU_LR_W    = 5'd12,
        LSU_SC_W    = 5'd13,
        LSU_AMOSWAP = 5'd14,
        LSU_AMOADD  = 5'd15,
        LSU_AMOXOR  = 5'd16,
        LSU_AMOAND  = 5'd17,
        LSU_AMOOR   = 5'd18,
        LSU_AMOMIN  = 5'd19,
        LSU_AMOMAX  = 5'd20,
        LSU_AMOMINU = 5'd21,
        LSU_AMOMAXU = 5'd22,
        LSU_FENCE   = 5'd23,
        LSU_FENCE_I = 5'd24
    } lsu_op_t;

    // FPU operations across fast, FMA, convert and div/sqrt units.
    typedef enum logic [4:0] {
        // Fast unit
        FPU_FSGNJ    = 5'd0,
        FPU_FSGNJN   = 5'd1,
        FPU_FSGNJX   = 5'd2,
        FPU_FMIN     = 5'd3,
        FPU_FMAX     = 5'd4,
        FPU_FMINM    = 5'd5,  // Zfa
        FPU_FMAXM    = 5'd6,  // Zfa
        FPU_FEQ      = 5'd7,
        FPU_FLT      = 5'd8,
        FPU_FLE      = 5'd9,
        FPU_FLTQ     = 5'd10, // Zfa
        FPU_FLEQ     = 5'd11, // Zfa
        FPU_FCLASS   = 5'd12,
        FPU_FMV_X_W  = 5'd13,
        FPU_FMV_W_X  = 5'd14,
        FPU_FMVH_X_D = 5'd15, // Zfa
        FPU_FMVP_D_X = 5'd16, // Zfa
        FPU_FLI      = 5'd17, // Zfa
        // FMA unit
        FPU_FADD     = 5'd18,
        FPU_FSUB     = 5'd19,
        FPU_FMUL     = 5'd20,
        FPU_FMADD    = 5'd21,
        FPU_FMSUB    = 5'd22,
        FPU_FNMSUB   = 5'd23,
        FPU_FNMADD   = 5'd24,
        // Convert / round unit
        FPU_FCVT_W_F  = 5'd25, // float/double -> signed int32
        FPU_FCVT_WU_F = 5'd26, // float/double -> unsigned int32
        FPU_FCVT_F_W  = 5'd27, // signed int32 -> float/double
        FPU_FCVT_F_WU = 5'd28, // unsigned int32 -> float/double
        FPU_FCVT_S_D  = 5'd29, // double -> float
        FPU_FCVT_D_S  = 5'd30, // float -> double
        FPU_FROUND    = 5'd31  // Zfa (sub-mode selects FROUND/FROUNDNX/FCVTMOD/FDIV/FSQRT)
    } fpu_op_t;

    // Extended FPU sub-operation for FPU_FROUND / FPU_DIV units.
    typedef enum logic [2:0] {
        FPU_SUB_FROUND    = 3'd0,
        FPU_SUB_FROUNDNX  = 3'd1,
        FPU_SUB_FCVTMOD   = 3'd2,
        FPU_SUB_FDIV      = 3'd3,
        FPU_SUB_FSQRT     = 3'd4
    } fpu_sub_t;

    // CSR / system operations.
    typedef enum logic [3:0] {
        SYS_CSRRW  = 4'd0,
        SYS_CSRRS  = 4'd1,
        SYS_CSRRC  = 4'd2,
        SYS_CSRRWI = 4'd3,
        SYS_CSRRSI = 4'd4,
        SYS_CSRRCI = 4'd5,
        SYS_ECALL  = 4'd6,
        SYS_EBREAK = 4'd7,
        SYS_MRET   = 4'd8,
        SYS_WFI    = 4'd9,
        SYS_PAUSE  = 4'd10
    } sys_op_t;

    // Complete decoded micro-op passed from Decode into Issue / Rename.
    typedef struct packed {
        logic       valid;
        logic       illegal;
        logic       is_compressed;
        logic [31:0] raw_instr; // Original 16-bit (zero-extended) or 32-bit encoding
        fu_t        fu;
        alu_op_t    alu_op;
        branch_op_t branch_op;
        mul_op_t    mul_op;
        div_op_t    div_op;
        lsu_op_t    lsu_op;
        fpu_op_t    fpu_op;
        fpu_sub_t   fpu_sub;
        sys_op_t    sys_op;
        logic       fpu_double;   // 1 = double (D), 0 = single (F)
        logic [2:0] fpu_rm;       // Effective rounding mode (already resolved against frm)
        logic [4:0] rs1;
        logic [4:0] rs2;
        logic [4:0] rs3;
        logic [4:0] rd;
        logic       use_rs1;
        logic       use_rs2;
        logic       use_rs3;
        logic       use_imm;
        logic       rs1_fp;
        logic       rs2_fp;
        logic       rs3_fp;
        logic       rd_write;
        logic       rd_fp;
        logic [31:0] imm;
        logic [11:0] csr_addr;
        logic       is_load;
        logic       is_store;
        logic       is_amo;
        logic       serializing;  // CSR/MRET/WFI/FENCE/FENCE.I/ECALL/EBREAK
    } decoded_op_t;

    // Branch predictor lookup result carried with each fetched instruction.
    typedef struct packed {
        logic        pred_hit;
        logic        pred_taken;
        logic [31:0] pred_target;
        logic [17:0] ghr_snapshot;
        logic [3:0]  ras_tos;
        logic [1:0]  tage_prov;
        logic [1:0]  pred_ctr;
        logic        is_call;
        logic        is_ret;
    } bp_info_t;

    // Branch resolution feedback from EX to BPU.
    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic        is_cond;
        logic        is_call;
        logic        is_ret;
        logic        is_indir;
        logic        taken;
        logic        pred_hit;
        logic        pred_taken;
        logic [31:0] target;
        logic [31:0] next_seq_pc;
        logic        mispredict;
        logic [17:0] ghr_snapshot;
        logic [3:0]  ras_tos;
        logic [1:0]  tage_prov;
        logic [1:0]  pred_ctr;
    } bp_update_t;

    // Standard CSR addresses including FP CSRs (prefixed PCSR_ to avoid riscv_pkg enum collision).
    localparam logic [11:0] PCSR_FFLAGS        = 12'h001;
    localparam logic [11:0] PCSR_FRM           = 12'h002;
    localparam logic [11:0] PCSR_FCSR          = 12'h003;
    localparam logic [11:0] PCSR_MSTATUS       = 12'h300;
    localparam logic [11:0] PCSR_MISA          = 12'h301;
    localparam logic [11:0] PCSR_MIE           = 12'h304;
    localparam logic [11:0] PCSR_MTVEC         = 12'h305;
    localparam logic [11:0] PCSR_MCOUNTEREN    = 12'h306;
    localparam logic [11:0] PCSR_MENVCFG       = 12'h30A;
    localparam logic [11:0] PCSR_MSTATUSH      = 12'h310;
    localparam logic [11:0] PCSR_MENVCFGH      = 12'h31A;
    localparam logic [11:0] PCSR_MCOUNTINHIBIT = 12'h320;
    localparam logic [11:0] PCSR_MSCRATCH      = 12'h340;
    localparam logic [11:0] PCSR_MEPC          = 12'h341;
    localparam logic [11:0] PCSR_MCAUSE        = 12'h342;
    localparam logic [11:0] PCSR_MTVAL         = 12'h343;
    localparam logic [11:0] PCSR_MIP           = 12'h344;
    localparam logic [11:0] PCSR_MWBERR        = 12'h7C0;
    localparam logic [11:0] PCSR_MCYCLE        = 12'hB00;
    localparam logic [11:0] PCSR_MINSTRET      = 12'hB02;
    localparam logic [11:0] PCSR_MCYCLEH       = 12'hB80;
    localparam logic [11:0] PCSR_MINSTRETH     = 12'hB82;
    localparam logic [11:0] PCSR_CYCLE         = 12'hC00;
    localparam logic [11:0] PCSR_INSTRET       = 12'hC02;
    localparam logic [11:0] PCSR_CYCLEH        = 12'hC80;
    localparam logic [11:0] PCSR_INSTRETH      = 12'hC82;
    localparam logic [11:0] PCSR_MVENDORID     = 12'hF11;
    localparam logic [11:0] PCSR_MARCHID       = 12'hF12;
    localparam logic [11:0] PCSR_MIMPID        = 12'hF13;
    localparam logic [11:0] PCSR_MHARTID       = 12'hF14;
    localparam logic [11:0] PCSR_MCONFIGPTR    = 12'hF15;

    // FP exception flag bit positions in fflags / fcsr[4:0].
    localparam int FFLAG_NX = 0;
    localparam int FFLAG_UF = 1;
    localparam int FFLAG_OF = 2;
    localparam int FFLAG_DZ = 3;
    localparam int FFLAG_NV = 4;

    // Canonical IEEE-754 quiet NaNs (single is NaN-boxed in 64 bits).
    localparam logic [31:0] CANON_QNAN_S = 32'h7fc0_0000;
    localparam logic [63:0] CANON_QNAN_D = 64'h7ff8_0000_0000_0000;

    // MSTATUS field bit positions.
    localparam int PMSTATUS_MIE_BIT  = 3;
    localparam int PMSTATUS_MPIE_BIT = 7;
    localparam int PMSTATUS_MPP_LSB  = 11;
    localparam int PMSTATUS_FS_LSB   = 13;
    localparam int PMSTATUS_SD_BIT   = 31;

    function automatic logic csr_is_fp(input logic [11:0] addr);
        return addr == PCSR_FFLAGS || addr == PCSR_FRM || addr == PCSR_FCSR;
    endfunction

    function automatic logic csr_implemented(input logic [11:0] addr);
        case (addr)
            PCSR_FFLAGS, PCSR_FRM, PCSR_FCSR,
            PCSR_MSTATUS, PCSR_MISA, PCSR_MIE, PCSR_MTVEC, PCSR_MCOUNTEREN,
            PCSR_MENVCFG, PCSR_MSTATUSH, PCSR_MENVCFGH, PCSR_MCOUNTINHIBIT,
            PCSR_MSCRATCH, PCSR_MEPC, PCSR_MCAUSE, PCSR_MTVAL, PCSR_MIP,
            PCSR_MWBERR,
            PCSR_MCYCLE, PCSR_MINSTRET, PCSR_MCYCLEH, PCSR_MINSTRETH,
            PCSR_CYCLE, PCSR_INSTRET, PCSR_CYCLEH, PCSR_INSTRETH,
            PCSR_MVENDORID, PCSR_MARCHID, PCSR_MIMPID, PCSR_MHARTID, PCSR_MCONFIGPTR: begin
                return 1'b1;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    function automatic logic is_load_op(input lsu_op_t op);
        return op inside {LSU_LB, LSU_LH, LSU_LW, LSU_LBU, LSU_LHU, LSU_FLW, LSU_FLD, LSU_LR_W};
    endfunction

    function automatic logic is_store_op(input lsu_op_t op);
        return op inside {LSU_SB, LSU_SH, LSU_SW, LSU_FSW, LSU_FSD, LSU_SC_W};
    endfunction

    function automatic logic is_amo_op(input lsu_op_t op);
        return op inside {LSU_AMOSWAP, LSU_AMOADD, LSU_AMOXOR, LSU_AMOAND,
                          LSU_AMOOR, LSU_AMOMIN, LSU_AMOMAX, LSU_AMOMINU, LSU_AMOMAXU};
    endfunction
endpackage
`endif
