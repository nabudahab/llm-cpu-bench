`ifndef VORTEX_O_PKG_VH
`define VORTEX_O_PKG_VH
`include "vortex_pkg.vh"

// Microarchitectural parameters and internal packet types for Vortex-O
// (2-wide Out-of-Order Superscalar RV32IMAFDC+B+Zbc+Zbkb+Zicond+Zfa+Zcb).
package vortex_o_pkg;
    import vortex_pkg::*;

    localparam int ROB_SIZE  = 32;
    localparam int ROB_W     = 5;
    localparam int PRF_SIZE  = 64;
    localparam int PRF_W     = 6;
    localparam int IIQ_SIZE  = 12;
    localparam int IIQ_W     = 4;
    localparam int FIQ_SIZE  = 8;
    localparam int FIQ_W     = 3;
    localparam int LQ_SIZE   = 8;
    localparam int LQ_W      = 3;
    localparam int SQ_SIZE   = 8;
    localparam int SQ_W      = 3;
    localparam int CKPT_NUM  = 4;
    localparam int CKPT_W    = 2;
    localparam int GHR_W     = 18;

    typedef struct packed {
        logic               valid;
        logic [31:0]        pc;
        logic [31:0]        raw_inst;
        logic               is_comp;
        logic [2:0]         inst_len;
        logic               fetch_err;
        logic [31:0]        fetch_err_addr;
        logic               pred_taken;
        logic [31:0]        pred_target;
        logic [GHR_W-1:0]   bpu_ghr;
        logic [3:0]         bpu_ras_tos;
        logic [1:0]         bpu_provider; // 0=base, 1=T1, 2=T2
        logic               bpu_alt_pred;
    } fetch_slot_t;

    // Pre-decoded 1-bit Rename/Dispatch classification flags (computed in ID before Rename FIFO!)
    typedef struct packed {
        logic is_serial;
        logic is_p0_only;
        logic is_p1_only;
        logic is_alu;
        logic is_fiq;
        logic is_lq;
        logic is_sq;
        logic need_ckpt;
        logic alloc_int;
        logic alloc_fp;
    } rn_cls_t;

    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        logic               has_ckpt;
        logic [CKPT_W-1:0]  ckpt_id;
        logic [31:0]        pc;
        logic [2:0]         inst_len;
        exec_unit_t         unit;
        alu_op_t            alu_op;
        br_op_t             br_op;
        mul_op_t            mul_op;
        div_op_t            div_op;
        clmul_op_t          clmul_op;
        logic               use_imm;
        logic               op_a_pc;
        logic [31:0]        imm;
        logic               use_rs1;
        logic               use_rs2;
        logic [PRF_W-1:0]   prs1;
        logic [PRF_W-1:0]   prs2;
        logic               rs1_rdy;
        logic               rs2_rdy;
        logic               rd_wr;
        logic [PRF_W-1:0]   prd;
        logic               p0_only; // BR must run on Pipe 0
        logic               p1_only; // MUL/CLMUL/DIV must run on Pipe 1
    } iiq_entry_t;

    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        exec_unit_t         unit;
        fpu_subop_t         fpu_op;
        fma_op_t            fma_op;
        logic               fp_double;
        logic [2:0]         fp_rm;
        logic [4:0]         fli_idx;
        logic               use_rs1;
        logic               use_rs2;
        logic               use_rs3;
        logic               rs1_fp;
        logic               rs2_fp;
        logic [PRF_W-1:0]   prs1;
        logic [PRF_W-1:0]   prs2;
        logic [PRF_W-1:0]   prs3;
        logic               rs1_rdy;
        logic               rs2_rdy;
        logic               rs3_rdy;
        logic               rd_wr;
        logic               rd_fp;
        logic [PRF_W-1:0]   prd;
    } fiq_entry_t;

    typedef struct packed {
        logic               valid;
        logic               agu_picked;
        logic               std_picked;
        logic               addr_valid;
        logic               issued;
        logic               done;
        logic [ROB_W-1:0]   rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        logic [SQ_W:0]      sq_color;      // Snapshot of sq_tail at dispatch (for winning fwd merge)
        logic [SQ_SIZE-1:0] sq_older_mask; // Static bitmap of older SQ slots
        logic [LQ_SIZE-1:0] lq_older_mask; // Static bitmap of older LQ slots
        logic [SQ_SIZE-1:0] sq_dw_match;   // Precomputed AGU-time RAM DW match against SQ slots
        logic [SQ_SIZE-1:0] sq_fwd_cover;  // Precomputed AGU-time DW match & store covers all load bytes
        logic [LQ_SIZE-1:0] lq_line_match; // Precomputed AGU-time RAM 32B line match against LQ slots
        lsu_op_t            lsu_op;        // LSU_LOAD, LSU_LR, LSU_AMO
        lsu_size_t          lsu_size;
        logic               lsu_unsigned;
        amo_op_t            amo_op;
        logic [31:0]        imm;
        logic [PRF_W-1:0]   prs1;
        logic               rs1_rdy;
        logic               use_rs2;     // For AMO
        logic [PRF_W-1:0]   prs2;
        logic               rs2_rdy;
        logic               rd_wr;
        logic               rd_fp;
        logic [PRF_W-1:0]   prd;
        logic [31:0]        addr;
        logic [7:0]         dw_mask;
        logic               amo_data_valid;
        logic [31:0]        amo_wdata;
        logic               is_ram;
        logic               is_nonspec;
        logic               misaligned;
    } lq_entry_t;

    typedef struct packed {
        logic               valid;
        logic               agu_picked;
        logic               std_picked;
        logic               addr_valid;
        logic               data_valid;
        logic               committed;   // ROB committed -> waiting to drain to D$
        logic [ROB_W-1:0]   rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        lsu_op_t            lsu_op;      // LSU_STORE or LSU_SC
        lsu_size_t          lsu_size;
        logic [31:0]        imm;
        logic [PRF_W-1:0]   prs1;
        logic               rs1_rdy;
        logic               rs2_fp;
        logic [PRF_W-1:0]   prs2;
        logic               rs2_rdy;
        logic               rd_wr;       // For SC
        logic [PRF_W-1:0]   prd;
        logic [31:0]        addr;
        logic [7:0]         dw_mask;
        logic [63:0]        wdata;       // Replicated to 64b DW lanes on capture
        logic               is_ram;
        logic               misaligned;
    } sq_entry_t;

    typedef struct packed {
        logic               valid;
        logic               done;
        logic [31:0]        pc;
        logic [2:0]         inst_len;
`ifndef SYNTHESIS
        logic [31:0]        raw_inst;
        logic [31:0]        pc_after;
`endif
        logic               is_serial;   // Serial op metadata lives in 1-entry serial_meta_r
        logic               rd_wr;
        logic               rd_fp;
        logic [4:0]         rd_arch;
        logic [PRF_W-1:0]   prd;
        logic [PRF_W-1:0]   old_prd;
        logic               modifies_fp;
        logic               fp_fflags_we;
        logic [4:0]         fflags;
        logic               is_store;    // Has SQ entry at sq_idx
        logic [SQ_W-1:0]    sq_idx;
        logic               is_load;     // Has LQ entry at lq_idx
        logic [LQ_W-1:0]    lq_idx;
        logic               is_trap;
        logic [3:0]         trap_cause;  // Synchronous M-mode exception causes (1..11)
`ifndef SYNTHESIS
        // Simulation retirement trace metadata
        logic               mem_completed;
        logic [31:0]        mem_addr;
        logic [3:0]         mem_rmask;
        logic [3:0]         mem_wmask;
        logic [31:0]        mem_rval;
        logic [31:0]        mem_wval;
`endif
    } rob_entry_t;
endpackage
`endif
