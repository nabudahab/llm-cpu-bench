`ifndef NOVA_OOO_CORE_SV
`define NOVA_OOO_CORE_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "trap_causes_pkg.vh"
`include "memory_map_pkg.vh"
`include "coherence_pkg.vh"
`include "core_uarch_pkg.vh"
`include "datapath_report_pkg.vh"
`include "nova_pkg.vh"
`include "nova_icache_if.vh"
`include "nova_dcache_if.vh"

// 2-wide Out-of-Order Superscalar RV32IMAFDCB_Zbc_Zbkb_Zcb_Zicond_Zicsr_Zifencei core.
//
// Microarchitecture:
//  - Frontend: nova_fetch2 (F0 BTB/GShare/RAS zero-bubble predictor, 2x64b line
//    buffer, 8-entry Fetch Queue) -> 2x nova_decompress + 2x nova_decode.
//  - Rename/Dispatch (2-wide): 64x32 Int PRF (3W8R LVT LUTRAM) + 64x64 FP PRF
//    (2W4R LVT LUTRAM), Frontend RAT + Committed RRAT, circular Free Lists,
//    4 Branch Checkpoints for 1-cycle mispredict recovery, 32-entry ROB.
//  - Distributed Issue Queues:
//      * ALU/Branch IQ (12 entries, 2-issue/cycle, 0-bubble IS-stage wakeup ->
//        1-cycle back-to-back ALU latency with zero EX->EX bypass muxes).
//      * MDU/FPU IQ (8 entries, 1-issue/cycle to pipelined 2-cycle MUL/CLMUL,
//        4-cycle FMA, 2-cycle CVT, 1-cycle MISC, non-blocking DIV and FDIV/FSQRT).
//      * LSU IQ (8 entries, 1-issue/cycle) + 8-entry Store Queue with exact
//        byte-level Store-to-Load Forwarding (STLF) and non-speculative MMIO.
//  - Commit (2-wide): in-order ROB head commit, precise traps/IRQs, and
//    serialized ROB-head execution for CSR/FENCE/FENCE.I/WFI/MRET/LR/SC/AMO.
module nova_ooo_core #(
    parameter logic [31:0] PC_INIT    = 32'd0,
    parameter logic [31:0] HART_ID    = 32'd0,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS
) (
    input  logic clk,
    input  logic n_rst,
    nova_icache_if.hart icache,
    nova_dcache_if.hart dcache,
    input  logic soft_irq,
    input  logic timer_irq,
    input  logic external_irq,
    output datapath_report_pkg::retirement_t retired,
    output logic halted
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import trap_causes_pkg::*;
    import core_uarch_pkg::*;
    import datapath_report_pkg::*;
    import nova_pkg::*;

    localparam int ROB_W       = $clog2(ROB_SIZE);
    localparam int PRF_SIZE    = 64;
    localparam int PRF_W       = 6;
    localparam int FL_SIZE     = 32;
    localparam int FL_W        = 5;
    localparam int ALU_IQ_SIZE = 8;
    localparam int MDU_IQ_SIZE = 8;
    localparam int LSU_IQ_SIZE = 8;
    localparam int SQ_SIZE     = 8;
    localparam int SQ_W        = 3;
    localparam int NUM_CHK     = 4;
    localparam int CHK_W       = 2;

    // =========================================================================
    // Simulation-only +FINISH_ON_WFI detection
    // =========================================================================
    logic wfi_sleeping;
    logic wfi_sim_stop;
    logic sim_halted;
    word_t csr_mie;

`ifndef SYNTHESIS
    bit finish_on_wfi;
    initial finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    assign wfi_sim_stop = finish_on_wfi && wfi_sleeping && !(|csr_mie);
`else
    assign wfi_sim_stop = 1'b0;
`endif

    // =========================================================================
    // Forward Control Declarations
    // =========================================================================
    logic               full_flush;
    word_t              full_flush_pc;
    logic               full_flush_fence_i;
    logic               br_mispred;
    logic [CHK_W-1:0]   br_mispred_id;
    word_t              br_mispred_pc;
    logic [11:0]        br_mispred_ghr;
    logic [2:0]         br_mispred_ras_tos;
    logic               br_mispred_is_call;
    logic               br_mispred_is_ret;
    logic [30:0]        br_mispred_ret_pc;
    logic               br_resolve_ok;
    logic [CHK_W-1:0]   br_resolve_id;

    logic               bpu_upd_valid;
    word_t              bpu_upd_pc;
    word_t              bpu_upd_target;
    logic               bpu_upd_taken;
    logic               bpu_upd_is_cond;
    logic               bpu_upd_is_call;
    logic               bpu_upd_is_ret;
    logic               bpu_upd_is_comp;
    logic [11:0]        bpu_upd_ghr;

    logic               frontend_hold;

    // =========================================================================
    // CSR File
    // =========================================================================
    csridx_t    csr_raddr;
    word_t      csr_rdata;
    logic       csr_we;
    csridx_t    csr_waddr;
    word_t      csr_wdata;
    logic       csr_fp_dirty;
    logic       csr_fflags_we;
    logic [4:0] csr_fflags_in;
    logic       csr_trap_enter;
    word_t      csr_trap_pc;
    word_t      csr_trap_cause;
    word_t      csr_trap_val;
    logic       csr_mret_enter;
    logic [2:0] csr_retire_cnt;
    word_t      csr_mstatus;
    word_t      csr_mip;
    word_t      csr_mtvec;
    word_t      csr_mepc;
    logic [2:0] csr_frm;
    logic [1:0] csr_fs;
    logic       csr_irq_global;
    logic       csr_irq_any;
    word_t      csr_irq_cause;

    nova_csr #(.HART_ID(HART_ID), .EXTENSIONS(EXTENSIONS)) u_csr (
        .clk(clk),
        .n_rst(n_rst),
        .read_addr(csr_raddr),
        .read_data(csr_rdata),
        .write_en(csr_we),
        .write_addr(csr_waddr),
        .write_data(csr_wdata),
        .fp_dirty_set(csr_fp_dirty),
        .fflags_we(csr_fflags_we),
        .fflags_in(csr_fflags_in),
        .trap_enter(csr_trap_enter),
        .trap_pc(csr_trap_pc),
        .trap_cause(csr_trap_cause),
        .trap_val(csr_trap_val),
        .mret_enter(csr_mret_enter),
        .retire_count(csr_retire_cnt),
        .soft_irq(soft_irq),
        .timer_irq(timer_irq),
        .external_irq(external_irq),
        .wb_err_pulse(dcache.writeback_failed),
        .wb_err_line(dcache.writeback_failed_line),
        .mstatus_out(csr_mstatus),
        .mie_out(csr_mie),
        .mip_out(csr_mip),
        .mtvec_out(csr_mtvec),
        .mepc_out(csr_mepc),
        .frm_out(csr_frm),
        .fs_out(csr_fs),
        .irq_pending_global(csr_irq_global),
        .irq_pending_any(csr_irq_any),
        .irq_cause(csr_irq_cause)
    );

    // =========================================================================
    // 2-Wide Frontend: Fetch + F0 BPU + 8-Entry FQ + 2x Decompress/Decode
    // =========================================================================
    logic        fq0_valid, fq1_valid;
    word_t       fq0_pc, fq1_pc;
    word_t       fq0_seq_pc, fq1_seq_pc;
    logic [31:0] fq0_raw, fq1_raw;
    logic        fq0_is_comp, fq1_is_comp;
    logic        fq0_fault, fq1_fault;
    word_t       fq0_mtval, fq1_mtval;
    logic        fq0_pred_taken, fq1_pred_taken;
    word_t       fq0_pred_target, fq1_pred_target;
    logic [11:0] fq0_pred_ghr, fq1_pred_ghr;
    logic [2:0]  fq0_pred_ras_tos, fq1_pred_ras_tos;
    logic [1:0]  fq_pop_count;

    logic        fetch_redir_valid;
    word_t       fetch_redir_pc;
    logic        fetch_redir_fence_i;
    logic [11:0] fetch_redir_ghr;
    logic [2:0]  fetch_redir_ras_tos;
    logic        fetch_redir_is_call;
    logic        fetch_redir_is_ret;
    logic [30:0] fetch_redir_ret_pc;

    assign fetch_redir_valid   = full_flush || br_mispred;
    assign fetch_redir_pc      = full_flush ? full_flush_pc      : br_mispred_pc;
    assign fetch_redir_fence_i = full_flush && full_flush_fence_i;
    assign fetch_redir_ghr     = full_flush ? 12'd0              : br_mispred_ghr;
    assign fetch_redir_ras_tos = full_flush ? 3'd0               : br_mispred_ras_tos;
    assign fetch_redir_is_call = !full_flush && br_mispred_is_call;
    assign fetch_redir_is_ret  = !full_flush && br_mispred_is_ret;
    assign fetch_redir_ret_pc  = br_mispred_ret_pc;

    nova_fetch2 #(
        .PC_INIT(PC_INIT),
        .BTB_INDEX_W(BTB_INDEX_W),
        .PHT_INDEX_W(BHT_INDEX_W),
        .RAS_DEPTH(RAS_DEPTH)
    ) u_fetch (
        .clk(clk),
        .n_rst(n_rst),
        .frontend_hold(frontend_hold),
        .icache(icache),
        .redirect_valid(fetch_redir_valid),
        .redirect_pc(fetch_redir_pc),
        .redirect_fence_i(fetch_redir_fence_i),
        .redirect_ghr(fetch_redir_ghr),
        .redirect_ras_tos(fetch_redir_ras_tos),
        .redirect_is_call(fetch_redir_is_call),
        .redirect_is_ret(fetch_redir_is_ret),
        .redirect_call_ret_pc(fetch_redir_ret_pc),
        .bpu_upd_valid(bpu_upd_valid),
        .bpu_upd_pc(bpu_upd_pc),
        .bpu_upd_target(bpu_upd_target),
        .bpu_upd_taken(bpu_upd_taken),
        .bpu_upd_is_cond(bpu_upd_is_cond),
        .bpu_upd_is_call(bpu_upd_is_call),
        .bpu_upd_is_ret(bpu_upd_is_ret),
        .bpu_upd_is_comp(bpu_upd_is_comp),
        .bpu_upd_ghr(bpu_upd_ghr),
        .out0_valid(fq0_valid),
        .out0_pc(fq0_pc),
        .out0_seq_pc(fq0_seq_pc),
        .out0_raw_instr(fq0_raw),
        .out0_is_comp(fq0_is_comp),
        .out0_fault(fq0_fault),
        .out0_fault_mtval(fq0_mtval),
        .out0_pred_taken(fq0_pred_taken),
        .out0_pred_target(fq0_pred_target),
        .out0_pred_ghr(fq0_pred_ghr),
        .out0_pred_ras_tos(fq0_pred_ras_tos),
        .out1_valid(fq1_valid),
        .out1_pc(fq1_pc),
        .out1_seq_pc(fq1_seq_pc),
        .out1_raw_instr(fq1_raw),
        .out1_is_comp(fq1_is_comp),
        .out1_fault(fq1_fault),
        .out1_fault_mtval(fq1_mtval),
        .out1_pred_taken(fq1_pred_taken),
        .out1_pred_target(fq1_pred_target),
        .out1_pred_ghr(fq1_pred_ghr),
        .out1_pred_ras_tos(fq1_pred_ras_tos),
        .pop_count(fq_pop_count)
    );

    // 2-wide Decompress + Decode -> Registered ID/Rename Buffer (id0_r, id1_r)
    logic [31:0] dec0_i32_c, dec1_i32_c;
    logic        dec0_ill_c, dec1_ill_c;
    nova_decompress u_decomp0 (.parcel(fq0_raw[15:0]), .instr32(dec0_i32_c), .illegal(dec0_ill_c));
    nova_decompress u_decomp1 (.parcel(fq1_raw[15:0]), .instr32(dec1_i32_c), .illegal(dec1_ill_c));

    nova_uop_t dec0_uop_c, dec1_uop_c;
    nova_decode u_decode0 (
        .instr(fq0_is_comp ? dec0_i32_c : fq0_raw),
        .decomp_illegal(fq0_is_comp && dec0_ill_c),
        .mstatus_fs(csr_fs),
        .frm(csr_frm),
        .uop(dec0_uop_c)
    );
    nova_decode u_decode1 (
        .instr(fq1_is_comp ? dec1_i32_c : fq1_raw),
        .decomp_illegal(fq1_is_comp && dec1_ill_c),
        .mstatus_fs(csr_fs),
        .frm(csr_frm),
        .uop(dec1_uop_c)
    );

    typedef struct packed {
        logic        valid;
        word_t       pc;
        word_t       seq_pc;
        logic [31:0] raw_instr;
        logic        is_comp;
        logic        fault;
        word_t       fault_mtval;
        logic        pred_taken;
        word_t       pred_target;
        logic [11:0] pred_ghr;
        logic [2:0]  pred_ras_tos;
        nova_uop_t   uop;
    } id_entry_t;

    id_entry_t id0_r, id1_r;
    id_entry_t id0_in, id1_in;

    assign id0_in = '{
        valid:        fq0_valid,
        pc:           fq0_pc,
        seq_pc:       fq0_seq_pc,
        raw_instr:    fq0_raw,
        is_comp:      fq0_is_comp,
        fault:        fq0_fault,
        fault_mtval:  fq0_mtval,
        pred_taken:   fq0_pred_taken,
        pred_target:  fq0_pred_target,
        pred_ghr:     fq0_pred_ghr,
        pred_ras_tos: fq0_pred_ras_tos,
        uop:          dec0_uop_c
    };
    assign id1_in = '{
        valid:        fq1_valid,
        pc:           fq1_pc,
        seq_pc:       fq1_seq_pc,
        raw_instr:    fq1_raw,
        is_comp:      fq1_is_comp,
        fault:        fq1_fault,
        fault_mtval:  fq1_mtval,
        pred_taken:   fq1_pred_taken,
        pred_target:  fq1_pred_target,
        pred_ghr:     fq1_pred_ghr,
        pred_ras_tos: fq1_pred_ras_tos,
        uop:          dec1_uop_c
    };

    // =========================================================================
    // Rename / Dispatch State: RAT, RRAT, Free Lists, Ready Bits, Checkpoints
    // =========================================================================
    logic [PRF_W-1:0] int_rat  [0:31];
    logic [PRF_W-1:0] int_rrat [0:31];
    logic [PRF_W-1:0] fp_rat   [0:31];
    logic [PRF_W-1:0] fp_rrat  [0:31];

    logic [PRF_W-1:0] int_fl [0:FL_SIZE-1];
    logic [FL_W:0]    int_fl_head;
    logic [FL_W:0]    int_fl_commit_head;
    logic [FL_W:0]    int_fl_tail;

    logic [PRF_W-1:0] fp_fl [0:FL_SIZE-1];
    logic [FL_W:0]    fp_fl_head;
    logic [FL_W:0]    fp_fl_commit_head;
    logic [FL_W:0]    fp_fl_tail;

    logic [PRF_SIZE-1:0] int_ready;
    logic [PRF_SIZE-1:0] fp_ready;

    // 4 Branch Checkpoints
    logic [NUM_CHK-1:0] chk_valid;
    logic [PRF_W-1:0]   chk_int_rat    [0:NUM_CHK-1][0:31];
    logic [PRF_W-1:0]   chk_fp_rat     [0:NUM_CHK-1][0:31];
    logic [FL_W:0]      chk_int_fl_hd  [0:NUM_CHK-1];
    logic [FL_W:0]      chk_fp_fl_hd   [0:NUM_CHK-1];
    logic [SQ_W:0]      chk_sq_tail    [0:NUM_CHK-1];
    logic [ROB_W:0]     chk_rob_tail   [0:NUM_CHK-1];
    logic [NUM_CHK-1:0] chk_older_mask [0:NUM_CHK-1];

    // =========================================================================
    // Reorder Buffer (32 Entries)
    // =========================================================================
    typedef struct packed {
        logic        valid;
        logic        done;
        logic        fault;
        logic [3:0]  fault_cause;
        word_t       fault_mtval;
        word_t       pc;
        logic        is_comp;
        logic        rd_en;
        logic        rd_fp;
        regidx_t     arch_rd;
        logic [PRF_W-1:0] prd;
        logic [PRF_W-1:0] old_prd;
        logic        fflags_we;
        logic [4:0]  fflags;
        logic        is_store;
        logic        is_serial;
        logic [SQ_W-1:0] sq_idx;
        logic        sq_buffered; // 1 if store is buffered in SQ (RAM); 0 if non-speculative MMIO/fault
        logic [NUM_CHK-1:0] br_mask;
`ifndef SYNTHESIS
        word_t       pc_after;
        logic [31:0] raw_instr;
        logic        sim_mem_done;
        word_t       sim_mem_addr;
        logic [3:0]  sim_mem_rmask;
`endif
    } rob_entry_t;

    rob_entry_t    rob [0:ROB_SIZE-1];
    logic [ROB_W:0] rob_head;
    logic [ROB_W:0] rob_tail;
    logic [ROB_W:0] rob_count;
    logic           rob_empty;

    assign rob_count = rob_tail - rob_head;
    assign rob_empty = (rob_count == '0);

    // Serializing op metadata (only one serial op can ever be in flight at a time!)
    nova_uop_t        ser_uop;
    logic [PRF_W-1:0] ser_prs1;
    logic [PRF_W-1:0] ser_prs2;
    logic [PRF_W-1:0] ser_prd;
    logic [ROB_W-1:0] ser_rob_idx;
    logic             ser_fence_rw;
    logic             ser_fault_r;
    logic             ser_active;

    // =========================================================================
    // Store Queue (8 Entries)
    // =========================================================================
    typedef struct packed {
        logic           addr_valid;
        logic           is_buffered;
        word_t          addr;
        logic [63:0]    wdata;
        byte_mask_t     mask;
        nova_mem_size_t size;
    } sq_entry_t;

    sq_entry_t     sq [0:SQ_SIZE-1];
    logic [SQ_W:0] sq_head;
    logic [SQ_W:0] sq_commit;
    logic [SQ_W:0] sq_tail;
    logic [SQ_W:0] sq_count;
    logic          sq_empty;
    logic          sq_has_committed;

    assign sq_count         = sq_tail - sq_head;
    assign sq_empty         = (sq_head == sq_tail);
    assign sq_has_committed = (sq_head != sq_commit);

    // =========================================================================
    // Physical Register Files (LVT LUTRAM)
    // =========================================================================
    logic [3:0]             int_prf_wen;
    logic [3:0][PRF_W-1:0]  int_prf_waddr;
    logic [3:0][31:0]       int_prf_wdata;
    logic [7:0][PRF_W-1:0]  int_prf_raddr;
    logic [7:0][31:0]       int_prf_rdata;

    nova_prf_lvt #(
        .DEPTH(PRF_SIZE),
        .WIDTH(32),
        .WPORTS(4),
        .RPORTS(8),
        .ZERO_REG0(1'b1)
    ) u_int_prf (
        .clk(clk),
        .n_rst(n_rst),
        .wen(int_prf_wen),
        .waddr(int_prf_waddr),
        .wdata(int_prf_wdata),
        .raddr(int_prf_raddr),
        .rdata(int_prf_rdata)
    );

    logic [1:0]             fp_prf_wen;
    logic [1:0][PRF_W-1:0]  fp_prf_waddr;
    logic [1:0][63:0]       fp_prf_wdata;
    logic [3:0][PRF_W-1:0]  fp_prf_raddr;
    logic [3:0][63:0]       fp_prf_rdata;

    nova_prf_lvt #(
        .DEPTH(PRF_SIZE),
        .WIDTH(64),
        .WPORTS(2),
        .RPORTS(4),
        .ZERO_REG0(1'b0)
    ) u_fp_prf (
        .clk(clk),
        .n_rst(n_rst),
        .wen(fp_prf_wen),
        .waddr(fp_prf_waddr),
        .wdata(fp_prf_wdata),
        .raddr(fp_prf_raddr),
        .rdata(fp_prf_rdata)
    );

    // =========================================================================
    // Distributed Issue Queues: ALU (12), MDU/FPU (8), LSU (8)
    // =========================================================================
    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [NUM_CHK-1:0] br_mask;
        logic [CHK_W-1:0]   br_id;
        logic               is_br;
        logic               force_mispred;
        word_t              pc;
        logic               is_comp;
        logic               pred_taken;
        word_t              pred_target;
        logic [11:0]        pred_ghr;
        logic [2:0]         pred_ras_tos;
        logic               is_cond;
        logic               is_call;
        logic               is_ret;
        nova_alu_op_t       alu_op;
        nova_br_op_t        br_op;
        logic               use_pc;
        logic               use_imm;
        word_t              imm;
        logic               rs1_en;
        logic [PRF_W-1:0]   prs1;
        logic               rs1_rdy;
        logic               rs2_en;
        logic [PRF_W-1:0]   prs2;
        logic               rs2_rdy;
        logic               rd_en;
        logic [PRF_W-1:0]   prd;
    } alu_iq_t;

    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [NUM_CHK-1:0] br_mask;
        fu_type_t           fu;
        nova_mul_op_t       mul_op;
        nova_clmul_op_t     clmul_op;
        nova_div_op_t       div_op;
        nova_fpu_op_t       fpu_op;
        logic               fp_double;
        logic [2:0]         fp_rm;
        logic               rs1_en;
        logic               rs1_fp;
        logic [PRF_W-1:0]   prs1;
        logic               rs1_rdy;
        logic               rs2_en;
        logic               rs2_fp;
        logic [PRF_W-1:0]   prs2;
        logic               rs2_rdy;
        logic               rs3_en;
        logic [PRF_W-1:0]   prs3;
        logic               rs3_rdy;
        logic               rd_en;
        logic               rd_fp;
        logic [PRF_W-1:0]   prd;
    } mdu_iq_t;

    typedef struct packed {
        logic               valid;
        logic               need_head;
        logic [ROB_W-1:0]   rob_idx;
        logic [NUM_CHK-1:0] br_mask;
        logic [SQ_W:0]      sq_snap;   // Stores: own sq_tail; Loads: sq_tail at dispatch
        logic               mem_load;
        logic               mem_store;
        nova_mem_size_t     mem_size;
        logic               mem_unsigned;
        logic               fp_double;
        word_t              imm;
        logic               rs1_en;
        logic [PRF_W-1:0]   prs1;
        logic               rs1_rdy;
        logic               rs2_en;
        logic               rs2_fp;
        logic [PRF_W-1:0]   prs2;
        logic               rs2_rdy;
        logic               rd_en;
        logic               rd_fp;
        logic [PRF_W-1:0]   prd;
    } lsu_iq_t;

    alu_iq_t alu_iq [0:ALU_IQ_SIZE-1];
    mdu_iq_t mdu_iq [0:MDU_IQ_SIZE-1];
    lsu_iq_t lsu_iq [0:LSU_IQ_SIZE-1];

    // =========================================================================
    // Wakeup Bus Signals (IS-Stage ALU0/ALU1 + Early LSU/MDU/FPU + Pure-FF Bypass)
    // =========================================================================
    logic                 alu0_is_wake;
    logic [PRF_W-1:0]     alu0_is_prd;
    logic                 alu1_is_wake;
    logic [PRF_W-1:0]     alu1_is_prd;
    logic                 lsu_int_early_wake;
    logic [PRF_W-1:0]     lsu_int_early_prd;
    logic                 lsu_fp_early_wake;
    logic [PRF_W-1:0]     lsu_fp_early_prd;
    logic                 mdu_int_early_wake;
    logic [PRF_W-1:0]     mdu_int_early_prd;
    logic                 mdu_fp_early_wake;
    logic [PRF_W-1:0]     mdu_fp_early_prd;

    // Fast 3-LUT rotating priority picker for 8-entry IQs (replaces deep 5-bit age tournament tree).
    logic [2:0] iq_rr_ptr;
    function automatic logic [3:0] pick_rr8(
        input logic [7:0] v,
        input logic [2:0] base
    );
        logic       win_v;
        logic [2:0] win_i;
        win_v = 1'b0;
        win_i = 3'd0;
        for (int k = 7; k >= 0; k--) begin
            logic [2:0] idx;
            idx = base + 3'(k);
            if (v[idx]) begin
                win_v = 1'b1;
                win_i = idx;
            end
        end
        return {win_v, win_i};
    endfunction

    // Bypass LSU/MDU/FPU writeback registers directly into EX operand reads (pure-FF sources).
    logic             ser_wb_int_v;
    logic             byp_lsu_int_v;
    logic [PRF_W-1:0] byp_lsu_int_prd;
    logic [31:0]      byp_lsu_int_val;
    logic             byp_mdu_int_v;
    logic [PRF_W-1:0] byp_mdu_int_prd;
    logic [31:0]      byp_mdu_int_val;
    logic             byp_lsu_fp_v;
    logic [PRF_W-1:0] byp_lsu_fp_prd;
    logic [63:0]      byp_lsu_fp_val;
    logic             byp_mdu_fp_v;
    logic [PRF_W-1:0] byp_mdu_fp_prd;
    logic [63:0]      byp_mdu_fp_val;

    // 6-bus tag wakeup for resident IQ entries (replaces 56x 64:1 muxes!).
    function automatic logic int_tag_wake(input logic [PRF_W-1:0] p);
        return (alu0_is_wake       && (alu0_is_prd       == p)) ||
               (alu1_is_wake       && (alu1_is_prd       == p)) ||
               (lsu_int_early_wake && (lsu_int_early_prd == p)) ||
               (mdu_int_early_wake && (mdu_int_early_prd == p)) ||
               (byp_lsu_int_v      && (byp_lsu_int_prd   == p)) ||
               (byp_mdu_int_v      && (byp_mdu_int_prd   == p));
    endfunction

    function automatic logic fp_tag_wake(input logic [PRF_W-1:0] p);
        return (lsu_fp_early_wake && (lsu_fp_early_prd == p)) ||
               (mdu_fp_early_wake && (mdu_fp_early_prd == p)) ||
               (byp_lsu_fp_v      && (byp_lsu_fp_prd   == p)) ||
               (byp_mdu_fp_v      && (byp_mdu_fp_prd   == p));
    endfunction

    // ALU0/ALU1 WB stage registers (pure-FF inputs into u_int_prf write ports 0 & 1 and 1-cycle EX bypass).
    logic             alu0_wb_valid;
    logic [PRF_W-1:0] alu0_wb_prd;
    logic [31:0]      alu0_wb_val;
    logic             alu1_wb_valid;
    logic [PRF_W-1:0] alu1_wb_prd;
    logic [31:0]      alu1_wb_val;

    // Pipeline stage declarations needed by int_disp_rdy.
    alu_iq_t          alu0_rf, alu1_rf;
    alu_iq_t          alu0_ex, alu1_ex;

    function automatic logic [31:0] alu_wb_byp(input logic [PRF_W-1:0] prs, input logic [31:0] base_val);
        if (prs == 6'd0) begin
            return 32'd0;
        end
        else if (alu0_wb_valid && (alu0_wb_prd == prs)) begin
            return alu0_wb_val;
        end
        else if (alu1_wb_valid && (alu1_wb_prd == prs)) begin
            return alu1_wb_val;
        end
        else begin
            return base_val;
        end
    endfunction

    function automatic logic int_disp_rdy(input logic [PRF_W-1:0] p);
        return (p == 6'd0) || int_ready[p] || int_tag_wake(p) ||
               (alu0_rf.valid && alu0_rf.rd_en && (alu0_rf.prd == p)) ||
               (alu1_rf.valid && alu1_rf.rd_en && (alu1_rf.prd == p)) ||
               (alu0_ex.valid && alu0_ex.rd_en && (alu0_ex.prd == p)) ||
               (alu1_ex.valid && alu1_ex.rd_en && (alu1_ex.prd == p)) ||
               (alu0_wb_valid && (alu0_wb_prd == p)) ||
               (alu1_wb_valid && (alu1_wb_prd == p));
    endfunction

    function automatic logic fp_disp_rdy(input logic [PRF_W-1:0] p);
        return fp_ready[p] || fp_tag_wake(p);
    endfunction

    // Pure PRF read values: all wakeup paths update iq.rs*_rdy at edge T->T+1, select at T+1,
    // and enter EX at T+1->T+2, by which time the producer has already written the PRF.
    logic [7:0][31:0] int_prf_val;
    logic [3:0][63:0] fp_prf_val;

    always_comb begin
        for (int r = 0; r < 8; r++) begin
            int_prf_val[r] = (int_prf_raddr[r] == 6'd0) ? 32'd0 : int_prf_rdata[r];
        end

        for (int r = 0; r < 4; r++) begin
            fp_prf_val[r] = fp_prf_rdata[r];
        end
    end

    // =========================================================================
    // Helper: Classify IQ Target & Serializing Ops
    // =========================================================================
    function automatic logic is_serial_uop(input nova_uop_t u, input logic fetch_fault);
        if (fetch_fault || u.illegal) begin
            return 1'b1;
        end
        if (u.fu == FU_CSR || u.fu == FU_SYSTEM) begin
            return 1'b1;
        end
        if (u.fu == FU_LSU && u.amo_op != NAMO_NONE) begin
            return 1'b1;
        end
        return 1'b0;
    endfunction

    function automatic logic is_mdu_fpu_fu(input fu_type_t fu);
        return (fu == FU_MUL) || (fu == FU_CLMUL) || (fu == FU_DIV) || (fu == FU_FPU);
    endfunction

    // =========================================================================
    // Free Slot Finders for IQs and Branch Checkpoints
    // =========================================================================
    logic             alu_free0_v, alu_free1_v;
    logic [2:0]       alu_free0_idx, alu_free1_idx;
    logic             mdu_free0_v, mdu_free1_v;
    logic [2:0]       mdu_free0_idx, mdu_free1_idx;
    logic             lsu_free0_v, lsu_free1_v;
    logic [2:0]       lsu_free0_idx, lsu_free1_idx;
    logic             chk_free_v;
    logic [CHK_W-1:0] chk_free_idx;

    always_comb begin
        alu_free0_v   = 1'b0;
        alu_free0_idx = 4'd0;
        alu_free1_v   = 1'b0;
        alu_free1_idx = 4'd0;
        for (int i = 0; i < ALU_IQ_SIZE; i++) begin
            if (!alu_iq[i].valid) begin
                if (!alu_free0_v) begin
                    alu_free0_v   = 1'b1;
                    alu_free0_idx = 3'(i);
                end
                else if (!alu_free1_v) begin
                    alu_free1_v   = 1'b1;
                    alu_free1_idx = 3'(i);
                end
            end
        end

        mdu_free0_v   = 1'b0;
        mdu_free0_idx = 3'd0;
        mdu_free1_v   = 1'b0;
        mdu_free1_idx = 3'd0;
        for (int i = 0; i < MDU_IQ_SIZE; i++) begin
            if (!mdu_iq[i].valid) begin
                if (!mdu_free0_v) begin
                    mdu_free0_v   = 1'b1;
                    mdu_free0_idx = 3'(i);
                end
                else if (!mdu_free1_v) begin
                    mdu_free1_v   = 1'b1;
                    mdu_free1_idx = 3'(i);
                end
            end
        end

        lsu_free0_v   = 1'b0;
        lsu_free0_idx = 3'd0;
        lsu_free1_v   = 1'b0;
        lsu_free1_idx = 3'd0;
        for (int i = 0; i < LSU_IQ_SIZE; i++) begin
            if (!lsu_iq[i].valid) begin
                if (!lsu_free0_v) begin
                    lsu_free0_v   = 1'b1;
                    lsu_free0_idx = 3'(i);
                end
                else if (!lsu_free1_v) begin
                    lsu_free1_v   = 1'b1;
                    lsu_free1_idx = 3'(i);
                end
            end
        end

        chk_free_v   = 1'b0;
        chk_free_idx = '0;
        for (int i = NUM_CHK - 1; i >= 0; i--) begin
            if (!chk_valid[i]) begin
                chk_free_v   = 1'b1;
                chk_free_idx = CHK_W'(i);
            end
        end
    end

    // =========================================================================
    // 2-Wide Rename & Dispatch Combinational Logic
    // =========================================================================
    // Since PRF_SIZE = 64 (32 arch + 32 free) and ROB_SIZE = 32, int_fl_free and
    // fp_fl_free are always >= rob_free (checked by simulation assertion below).
    logic       sys_blocking;
    logic       rob_has1, rob_has2;
    logic       sq_has1,  sq_has2;

    assign rob_has1 = !rob_count[ROB_W];
    assign rob_has2 = !rob_count[ROB_W] && !(&rob_count[ROB_W-1:0]);
    assign sq_has1  = !sq_count[SQ_W];
    assign sq_has2  = !sq_count[SQ_W] && !(&sq_count[SQ_W-1:0]);

    logic s0_serial, s1_serial;
    logic s0_is_br,  s1_is_br;
    logic s0_phantom, s1_phantom;
    logic s0_to_alu, s1_to_alu;
    logic s0_to_mdu, s1_to_mdu;
    logic s0_to_lsu, s1_to_lsu;
    logic s0_need_int_rd, s1_need_int_rd;
    logic s0_need_fp_rd,  s1_need_fp_rd;
    logic s0_is_store,    s1_is_store;

    assign s0_serial      = is_serial_uop(id0_r.uop, id0_r.fault);
    assign s1_serial      = is_serial_uop(id1_r.uop, id1_r.fault);
    assign s0_phantom     = !s0_serial && id0_r.pred_taken && (id0_r.uop.fu != FU_BRANCH);
    assign s1_phantom     = !s1_serial && id1_r.pred_taken && (id1_r.uop.fu != FU_BRANCH);
    assign s0_is_br       = !s0_serial && ((id0_r.uop.fu == FU_BRANCH) || s0_phantom);
    assign s1_is_br       = !s1_serial && ((id1_r.uop.fu == FU_BRANCH) || s1_phantom);
    assign s0_to_alu      = !s0_serial && ((id0_r.uop.fu == FU_ALU) || s0_is_br);
    assign s1_to_alu      = !s1_serial && ((id1_r.uop.fu == FU_ALU) || s1_is_br);
    assign s0_to_mdu      = !s0_serial && !s0_phantom && is_mdu_fpu_fu(id0_r.uop.fu);
    assign s1_to_mdu      = !s1_serial && !s1_phantom && is_mdu_fpu_fu(id1_r.uop.fu);
    assign s0_to_lsu      = !s0_serial && !s0_phantom && (id0_r.uop.fu == FU_LSU);
    assign s1_to_lsu      = !s1_serial && !s1_phantom && (id1_r.uop.fu == FU_LSU);
    assign s0_need_int_rd = !id0_r.fault && !id0_r.uop.illegal && id0_r.uop.rd_en && !id0_r.uop.rd_fp && (id0_r.uop.rd != 5'd0);
    assign s1_need_int_rd = !id1_r.fault && !id1_r.uop.illegal && id1_r.uop.rd_en && !id1_r.uop.rd_fp && (id1_r.uop.rd != 5'd0);
    assign s0_need_fp_rd  = !id0_r.fault && !id0_r.uop.illegal && id0_r.uop.rd_en &&  id0_r.uop.rd_fp;
    assign s1_need_fp_rd  = !id1_r.fault && !id1_r.uop.illegal && id1_r.uop.rd_en &&  id1_r.uop.rd_fp;
    assign s0_is_store    = s0_to_lsu && id0_r.uop.mem_store;
    assign s1_is_store    = s1_to_lsu && id1_r.uop.mem_store;

    logic disp0_ok;
    logic disp1_ok;

    always_comb begin
        logic r0_rob, r0_int, r0_fp, r0_iq, r0_sq, r0_chk;
        logic r1_rob, r1_int, r1_fp, r1_iq, r1_sq, r1_chk;

        disp0_ok = 1'b0;
        disp1_ok = 1'b0;
        r0_rob   = 1'b0;
        r0_int   = 1'b0;
        r0_fp    = 1'b0;
        r0_iq    = 1'b0;
        r0_sq    = 1'b0;
        r0_chk   = 1'b0;
        r1_rob   = 1'b0;
        r1_int   = 1'b0;
        r1_fp    = 1'b0;
        r1_iq    = 1'b0;
        r1_sq    = 1'b0;
        r1_chk   = 1'b0;

        if (id0_r.valid && !sys_blocking && !ser_active) begin
            if (s0_serial) begin
                // Serializing ops wait for ROB and SQ to drain completely.
                if (rob_empty && sq_empty) begin
                    disp0_ok = 1'b1;
                end
            end
            else begin
                r0_rob = rob_has1;
                r0_iq  = (s0_to_alu ? alu_free0_v :
                          s0_to_mdu ? mdu_free0_v :
                          s0_to_lsu ? lsu_free0_v : 1'b1);
                r0_sq  = !s0_is_store || sq_has1;
                r0_chk = !s0_is_br    || chk_free_v;
                disp0_ok = r0_rob && r0_iq && r0_sq && r0_chk;
            end
        end

        // Slot 1 dual-dispatches if Slot 0 is normal, not predicted taken, and at most 1 branch.
        if (disp0_ok && id1_r.valid && !s0_serial && !s1_serial && !s0_phantom && !s1_phantom &&
            !id0_r.pred_taken && !(s0_is_br && s1_is_br)) begin
            r1_rob = rob_has2;
            r1_iq  = (s1_to_alu ? (s0_to_alu ? alu_free1_v : alu_free0_v) :
                      s1_to_mdu ? (s0_to_mdu ? mdu_free1_v : mdu_free0_v) :
                      s1_to_lsu ? (s0_to_lsu ? lsu_free1_v : lsu_free0_v) : 1'b1);
            r1_sq  = !s1_is_store || (s0_is_store ? sq_has2 : sq_has1);
            r1_chk = !s1_is_br    || chk_free_v;
            disp1_ok = r1_rob && r1_iq && r1_sq && r1_chk;
        end
    end

    logic id_empty_after;
    logic id_one_after;
    logic id_shift_1to0;
    assign id_empty_after = !id0_r.valid || disp1_ok || (disp0_ok && !id1_r.valid);
    assign id_one_after   = (id0_r.valid && !id1_r.valid && !disp0_ok) ||
                            (id0_r.valid &&  id1_r.valid &&  disp0_ok && !disp1_ok);
    assign id_shift_1to0  = id0_r.valid && id1_r.valid && disp0_ok && !disp1_ok;

    always_comb begin
        fq_pop_count = 2'd0;
        if (!fetch_redir_valid) begin
            if (id_empty_after) begin
                fq_pop_count = (fq0_valid && fq1_valid) ? 2'd2 : (fq0_valid ? 2'd1 : 2'd0);
            end
            else if (id_one_after) begin
                fq_pop_count = fq0_valid ? 2'd1 : 2'd0;
            end
        end
    end

    // Physical register allocations & intra-pair rename bypass for Slot 0 and Slot 1.
    logic [PRF_W-1:0] d0_prs1, d0_prs2, d0_prs3, d0_prd, d0_old_prd;
    logic [PRF_W-1:0] d1_prs1, d1_prs2, d1_prs3, d1_prd, d1_old_prd;
    logic [ROB_W-1:0] d0_rob_idx, d1_rob_idx;
    logic [SQ_W:0]    d0_sq_snap, d1_sq_snap;

    assign d0_rob_idx = rob_tail[ROB_W-1:0];
    assign d1_rob_idx = rob_tail[ROB_W-1:0] + ROB_W'(1);
    assign d0_sq_snap = sq_tail;
    assign d1_sq_snap = sq_tail + (s0_is_store ? 4'd1 : 4'd0);

    assign d0_prs1    = id0_r.uop.rs1_fp ? fp_rat[id0_r.uop.rs1] : int_rat[id0_r.uop.rs1];
    assign d0_prs2    = id0_r.uop.rs2_fp ? fp_rat[id0_r.uop.rs2] : int_rat[id0_r.uop.rs2];
    assign d0_prs3    = fp_rat[id0_r.uop.rs3];
    assign d0_prd     = s0_need_int_rd ? int_fl[int_fl_head[FL_W-1:0]] :
                        s0_need_fp_rd  ? fp_fl[fp_fl_head[FL_W-1:0]]   : 6'd0;
    assign d0_old_prd = s0_need_int_rd ? int_rat[id0_r.uop.rd] :
                        s0_need_fp_rd  ? fp_rat[id0_r.uop.rd]  : 6'd0;

    // Slot 1 RAT-only sources (decoupled from fp_fl_head / int_fl_head for *_disp_rdy!).
    logic [PRF_W-1:0] d1_rat_prs1, d1_rat_prs2, d1_rat_prs3;
    assign d1_rat_prs1 = id1_r.uop.rs1_fp ? fp_rat[id1_r.uop.rs1] : int_rat[id1_r.uop.rs1];
    assign d1_rat_prs2 = id1_r.uop.rs2_fp ? fp_rat[id1_r.uop.rs2] : int_rat[id1_r.uop.rs2];
    assign d1_rat_prs3 = fp_rat[id1_r.uop.rs3];

    // Slot 1 sources check Slot 0's new destination tag first.
    assign d1_prs1 = id1_r.uop.rs1_fp
        ? ((s0_need_fp_rd  && id0_r.uop.rd == id1_r.uop.rs1) ? d0_prd : d1_rat_prs1)
        : ((s0_need_int_rd && id0_r.uop.rd == id1_r.uop.rs1) ? d0_prd : d1_rat_prs1);
    assign d1_prs2 = id1_r.uop.rs2_fp
        ? ((s0_need_fp_rd  && id0_r.uop.rd == id1_r.uop.rs2) ? d0_prd : d1_rat_prs2)
        : ((s0_need_int_rd && id0_r.uop.rd == id1_r.uop.rs2) ? d0_prd : d1_rat_prs2);
    assign d1_prs3 = (s0_need_fp_rd && id0_r.uop.rd == id1_r.uop.rs3) ? d0_prd : d1_rat_prs3;

    logic [FL_W-1:0] d1_int_fl_idx;
    logic [FL_W-1:0] d1_fp_fl_idx;
    assign d1_int_fl_idx = int_fl_head[FL_W-1:0] + (s0_need_int_rd ? FL_W'(1) : FL_W'(0));
    assign d1_fp_fl_idx  = fp_fl_head[FL_W-1:0]  + (s0_need_fp_rd  ? FL_W'(1) : FL_W'(0));

    assign d1_prd = s1_need_int_rd ? int_fl[d1_int_fl_idx] :
                    s1_need_fp_rd  ? fp_fl[d1_fp_fl_idx]   : 6'd0;
    assign d1_old_prd = s1_need_int_rd
        ? ((s0_need_int_rd && id0_r.uop.rd == id1_r.uop.rd) ? d0_prd : int_rat[id1_r.uop.rd])
        : s1_need_fp_rd
            ? ((s0_need_fp_rd && id0_r.uop.rd == id1_r.uop.rd) ? d0_prd : fp_rat[id1_r.uop.rd])
            : 6'd0;

    // Effective active branch mask after any same-cycle resolution.
    logic [NUM_CHK-1:0] eff_chk_mask;
    always_comb begin
        eff_chk_mask = chk_valid;
        if (br_resolve_ok) begin
            eff_chk_mask[br_resolve_id] = 1'b0;
        end
    end

    // =========================================================================
    // Execution Pipeline 1: ALU0 (+ Branch Resolution) & ALU1 (IS -> RF -> EX -> WB)
    // =========================================================================
    logic       alu0_sel_v, alu1_sel_v;
    logic [2:0] alu0_sel_idx, alu1_sel_idx;
    logic [31:0] alu0_op1_r, alu0_op2_r;
    logic [31:0] alu1_op1_r, alu1_op2_r;

    // Fast parallel 2-wide ALU selection (pure FF inputs; flush/mispred gated at EX FF!).
    always_comb begin
        logic [ALU_IQ_SIZE-1:0] rdy;
        logic [ALU_IQ_SIZE-1:0] rdy_br;
        logic [ALU_IQ_SIZE-1:0] rdy_nb;
        logic                   br_v, nb0_v, nb1_v;
        logic [2:0]             br_idx, nb0_idx, nb1_idx;

        br_v    = 1'b0;
        br_idx  = 3'd0;
        nb0_v   = 1'b0;
        nb0_idx = 3'd0;
        nb1_v   = 1'b0;
        nb1_idx = 3'd0;

        for (int i = 0; i < ALU_IQ_SIZE; i++) begin
            rdy[i]    = alu_iq[i].valid && alu_iq[i].rs1_rdy && alu_iq[i].rs2_rdy;
            rdy_br[i] = rdy[i] &&  alu_iq[i].is_br;
            rdy_nb[i] = rdy[i] && !alu_iq[i].is_br;
        end

        for (int i = ALU_IQ_SIZE - 1; i >= 0; i--) begin
            if (rdy_br[i]) begin
                br_v   = 1'b1;
                br_idx = 3'(i);
            end
            if (rdy_nb[i]) begin
                nb0_v   = 1'b1;
                nb0_idx = 3'(i);
            end
        end

        for (int i = 0; i < ALU_IQ_SIZE; i++) begin
            if (rdy_nb[i]) begin
                nb1_v   = 1'b1;
                nb1_idx = 3'(i);
            end
        end

        alu0_sel_v   = br_v || nb0_v;
        alu0_sel_idx = br_v ? br_idx : nb0_idx;
        alu1_sel_v   = nb1_v && (!alu0_sel_v || (nb1_idx != alu0_sel_idx));
        alu1_sel_idx = nb1_idx;
    end

    // IS-stage wakeup: ALU0 and ALU1 are guaranteed 1-cycle, so dependents can select next cycle!
    assign alu0_is_wake = alu0_sel_v && alu_iq[alu0_sel_idx].rd_en && (alu_iq[alu0_sel_idx].prd != 6'd0);
    assign alu0_is_prd  = alu_iq[alu0_sel_idx].prd;
    assign alu1_is_wake = alu1_sel_v && alu_iq[alu1_sel_idx].rd_en && (alu_iq[alu1_sel_idx].prd != 6'd0);
    assign alu1_is_prd  = alu_iq[alu1_sel_idx].prd;

    // Connect Integer PRF Read Ports 0..3 to ALU0 and ALU1 RF stages (breaks PRF LVT -> ALU!).
    assign int_prf_raddr[0] = alu0_rf.prs1;
    assign int_prf_raddr[1] = alu0_rf.prs2;
    assign int_prf_raddr[2] = alu1_rf.prs1;
    assign int_prf_raddr[3] = alu1_rf.prs2;

    logic [31:0] alu0_ex_rs1, alu0_ex_rs2;
    logic [31:0] alu1_ex_rs1, alu1_ex_rs2;
    assign alu0_ex_rs1 = alu_wb_byp(alu0_ex.prs1, alu0_op1_r);
    assign alu0_ex_rs2 = alu_wb_byp(alu0_ex.prs2, alu0_op2_r);
    assign alu1_ex_rs1 = alu_wb_byp(alu1_ex.prs1, alu1_op1_r);
    assign alu1_ex_rs2 = alu_wb_byp(alu1_ex.prs2, alu1_op2_r);

    logic [31:0] alu0_res, alu1_res;
    logic        alu0_br_taken;

    nova_alu u_alu0 (
        .alu_op(alu0_ex.alu_op),
        .br_op(alu0_ex.br_op),
        .op_a(alu0_ex.use_pc  ? alu0_ex.pc  : alu0_ex_rs1),
        .op_b(alu0_ex.use_imm ? alu0_ex.imm : alu0_ex_rs2),
        .result(alu0_res),
        .branch_taken(alu0_br_taken)
    );

    nova_alu u_alu1 (
        .alu_op(alu1_ex.alu_op),
        .br_op(BR_NONE),
        .op_a(alu1_ex.use_pc  ? alu1_ex.pc  : alu1_ex_rs1),
        .op_b(alu1_ex.use_imm ? alu1_ex.imm : alu1_ex_rs2),
        .result(alu1_res),
        .branch_taken()
    );

    // Branch resolution: compute in ALU0 EX and register into br_res_r so
    // br_mispred / br_resolve_ok / BPU updates launch from pure flip-flops.
    typedef struct packed {
        logic               valid;
        logic               wrong;
        logic               force_mispred;
        logic [ROB_W-1:0]   rob_idx;
        logic [CHK_W-1:0]   br_id;
        word_t              pc;
        word_t              actual_target;
        logic               actual_taken;
        logic               is_cond;
        logic               is_call;
        logic               is_ret;
        logic               is_comp;
        logic [11:0]        pred_ghr;
        logic [2:0]         pred_ras_tos;
        logic [30:0]        ret_pc;
    } br_res_t;

    br_res_t br_res_r;

    logic  alu0_ex_live;
    word_t alu0_ex_seq_pc;
    word_t alu0_jalr_sum;
    word_t alu0_actual_target;
    logic  alu0_actual_taken;
    logic  alu0_br_exec;
    logic  alu0_br_wrong;

    assign alu0_ex_live       = alu0_ex.valid && !full_flush &&
                                !(br_mispred && alu0_ex.br_mask[br_mispred_id]);
    assign alu0_ex_seq_pc     = alu0_ex.pc + (alu0_ex.is_comp ? 32'd2 : 32'd4);
    assign alu0_jalr_sum      = alu0_ex_rs1 + alu0_ex.imm;
    assign alu0_actual_taken  = alu0_ex.force_mispred ? 1'b0 : alu0_br_taken;
    assign alu0_actual_target = !alu0_actual_taken ? alu0_ex_seq_pc :
                                (alu0_ex.br_op == BR_JALR) ? {alu0_jalr_sum[31:1], 1'b0} :
                                (alu0_ex.pc + alu0_ex.imm);
    assign alu0_br_exec       = alu0_ex_live && alu0_ex.is_br;
    assign alu0_br_wrong      = alu0_br_exec &&
                                ((alu0_actual_taken != alu0_ex.pred_taken) ||
                                 (alu0_actual_target != alu0_ex.pred_target));

    // Pure-FF branch resolution signals (decoupled from rob_head/full_flush; full_flush
    // always takes priority in recovery/redirect blocks).
    assign br_mispred         = br_res_r.valid && br_res_r.wrong;
    assign br_mispred_id      = br_res_r.br_id;
    assign br_mispred_pc      = br_res_r.actual_target;
    assign br_mispred_ghr     = br_res_r.is_cond ? {br_res_r.pred_ghr[10:0], br_res_r.actual_taken} : br_res_r.pred_ghr;
    assign br_mispred_ras_tos = br_res_r.pred_ras_tos;
    assign br_mispred_is_call = br_res_r.is_call && br_res_r.actual_taken;
    assign br_mispred_is_ret  = br_res_r.is_ret  && br_res_r.actual_taken;
    assign br_mispred_ret_pc  = br_res_r.ret_pc;
    assign br_resolve_ok      = br_res_r.valid && !br_res_r.wrong;
    assign br_resolve_id      = br_res_r.br_id;

    // BPU training update on every real branch resolution
    assign bpu_upd_valid   = br_res_r.valid && !br_res_r.force_mispred;
    assign bpu_upd_pc      = br_res_r.pc;
    assign bpu_upd_target  = br_res_r.actual_target;
    assign bpu_upd_taken   = br_res_r.actual_taken;
    assign bpu_upd_is_cond = br_res_r.is_cond;
    assign bpu_upd_is_call = br_res_r.is_call;
    assign bpu_upd_is_ret  = br_res_r.is_ret;
    assign bpu_upd_is_comp = br_res_r.is_comp;
    assign bpu_upd_ghr     = br_res_r.pred_ghr;

    // Write registered ALU0 & ALU1 WB results into Int PRF Ports 0 & 1 (pure-FF sources!).
    assign int_prf_wen[0]   = alu0_wb_valid;
    assign int_prf_waddr[0] = alu0_wb_prd;
    assign int_prf_wdata[0] = alu0_wb_val;

    assign int_prf_wen[1]   = alu1_wb_valid;
    assign int_prf_waddr[1] = alu1_wb_prd;
    assign int_prf_wdata[1] = alu1_wb_val;

    // =========================================================================
    // Execution Pipeline 2: MDU (MUL/CLMUL/DIV) & Pipelined FPU (IS -> RF -> EX)
    // =========================================================================
    logic        mdu_sel_v;
    logic [2:0]  mdu_sel_idx;
    mdu_iq_t     mdu_rf;
    mdu_iq_t     mdu_ex;
    logic [31:0] mdu_int1_r, mdu_int2_r;
    logic [63:0] mdu_fp1_r, mdu_fp2_r, mdu_fp3_r;

    logic div_busy, div_done;
    logic [31:0] div_res;
    logic mul_done, clmul_done;
    logic [31:0] mul_res, clmul_res;
    logic fpu_ds_busy;
    logic fpu_misc_v, fpu_cvt_v, fpu_fma_v, fpu_ds_v;
    logic [63:0] fpu_misc_fp, fpu_cvt_fp, fpu_fma_fp, fpu_ds_fp;
    logic [31:0] fpu_misc_int, fpu_cvt_int;
    logic [4:0]  fpu_misc_ff, fpu_cvt_ff, fpu_fma_ff, fpu_ds_ff;

    // Track in-flight metadata tags through MUL(1), CLMUL(1), DIV, FPU MISC(2)/CVT(4)/FMA(8)/DS
    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [PRF_W-1:0]   prd;
        logic               rd_en;
        logic               rd_fp;
        logic [NUM_CHK-1:0] br_mask;
    } pipe_tag_t;

    pipe_tag_t mul_p1;
    pipe_tag_t clm_p1;
    pipe_tag_t div_act;
    pipe_tag_t fmisc_p1, fmisc_p2;
    pipe_tag_t fcvt_p1, fcvt_p2, fcvt_p3, fcvt_p4;
    pipe_tag_t ffma_p1, ffma_p2, ffma_p3, ffma_p4, ffma_p5, ffma_p6, ffma_p7, ffma_p8;
    pipe_tag_t fds_act;

    // Output skid buffers for MDU/FPU -> shared Int WB2 and FP WB0 so no result is ever dropped!
    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [PRF_W-1:0]   prd;
        logic               rd_en;
        logic               rd_fp;
        logic [63:0]        val;
        logic               fflags_we;
        logic [4:0]         fflags;
        logic [NUM_CHK-1:0] br_mask;
    } wb_skid_t;

    wb_skid_t skid_mul, skid_clm, skid_div, skid_fmisc, skid_fcvt, skid_ffma, skid_fds;

    always_comb begin
        logic [7:0] elig;
        logic [3:0] pick;
        logic       unit_ok;

        elig    = 8'd0;
        unit_ok = 1'b0;
        for (int i = 0; i < MDU_IQ_SIZE; i++) begin
            unit_ok = 1'b1;
            if (mdu_iq[i].fu == FU_DIV &&
                (div_busy || div_act.valid || skid_div.valid ||
                 (mdu_rf.valid && mdu_rf.fu == FU_DIV) ||
                 (mdu_ex.valid && mdu_ex.fu == FU_DIV))) begin
                unit_ok = 1'b0;
            end
            if (mdu_iq[i].fu == FU_FPU && (mdu_iq[i].fpu_op inside {NFPU_FDIV, NFPU_FSQRT}) &&
                (fpu_ds_busy || fds_act.valid || skid_fds.valid ||
                 (mdu_rf.valid && mdu_rf.fu == FU_FPU && (mdu_rf.fpu_op inside {NFPU_FDIV, NFPU_FSQRT})) ||
                 (mdu_ex.valid && mdu_ex.fu == FU_FPU && (mdu_ex.fpu_op inside {NFPU_FDIV, NFPU_FSQRT})))) begin
                unit_ok = 1'b0;
            end
            if (mdu_iq[i].fu == FU_FPU &&
                (mdu_iq[i].fpu_op inside {NFPU_FCVT_W_F, NFPU_FCVT_WU_F, NFPU_FCVT_F_W, NFPU_FCVT_F_WU, NFPU_FCVT_S_D, NFPU_FCVT_D_S}) &&
                (fcvt_p1.valid || fcvt_p2.valid || fcvt_p3.valid || fcvt_p4.valid || skid_fcvt.valid ||
                 (mdu_rf.valid && mdu_rf.fu == FU_FPU &&
                  (mdu_rf.fpu_op inside {NFPU_FCVT_W_F, NFPU_FCVT_WU_F, NFPU_FCVT_F_W, NFPU_FCVT_F_WU, NFPU_FCVT_S_D, NFPU_FCVT_D_S})) ||
                 (mdu_ex.valid && mdu_ex.fu == FU_FPU &&
                  (mdu_ex.fpu_op inside {NFPU_FCVT_W_F, NFPU_FCVT_WU_F, NFPU_FCVT_F_W, NFPU_FCVT_F_WU, NFPU_FCVT_S_D, NFPU_FCVT_D_S})))) begin
                unit_ok = 1'b0;
            end
            if (mdu_iq[i].fu == FU_FPU &&
                (mdu_iq[i].fpu_op inside {NFPU_FSGNJ, NFPU_FSGNJN, NFPU_FSGNJX, NFPU_FMIN, NFPU_FMAX, NFPU_FEQ, NFPU_FLT, NFPU_FLE, NFPU_FCLASS, NFPU_FMV_X_W, NFPU_FMV_W_X}) &&
                (fmisc_p1.valid || fmisc_p2.valid || skid_fmisc.valid ||
                 (mdu_rf.valid && mdu_rf.fu == FU_FPU &&
                  (mdu_rf.fpu_op inside {NFPU_FSGNJ, NFPU_FSGNJN, NFPU_FSGNJX, NFPU_FMIN, NFPU_FMAX, NFPU_FEQ, NFPU_FLT, NFPU_FLE, NFPU_FCLASS, NFPU_FMV_X_W, NFPU_FMV_W_X})) ||
                 (mdu_ex.valid && mdu_ex.fu == FU_FPU &&
                  (mdu_ex.fpu_op inside {NFPU_FSGNJ, NFPU_FSGNJN, NFPU_FSGNJX, NFPU_FMIN, NFPU_FMAX, NFPU_FEQ, NFPU_FLT, NFPU_FLE, NFPU_FCLASS, NFPU_FMV_X_W, NFPU_FMV_W_X})))) begin
                unit_ok = 1'b0;
            end

            elig[i] = mdu_iq[i].valid && mdu_iq[i].rs1_rdy && mdu_iq[i].rs2_rdy && mdu_iq[i].rs3_rdy && unit_ok;
        end
        pick        = pick_rr8(elig, iq_rr_ptr);
        mdu_sel_v   = pick[3];
        mdu_sel_idx = pick[2:0];
    end

    // Connect PRF Read Ports to MDU/FPU RF stage
    assign int_prf_raddr[4] = mdu_rf.prs1;
    assign int_prf_raddr[5] = mdu_rf.prs2;
    assign fp_prf_raddr[0]  = mdu_rf.prs1;
    assign fp_prf_raddr[1]  = mdu_rf.prs2;
    assign fp_prf_raddr[2]  = mdu_rf.prs3;

    logic [31:0] mdu_ex_int1, mdu_ex_int2;
    assign mdu_ex_int1 = alu_wb_byp(mdu_ex.prs1, mdu_int1_r);
    assign mdu_ex_int2 = alu_wb_byp(mdu_ex.prs2, mdu_int2_r);

    logic mdu_ex_live;
    assign mdu_ex_live = mdu_ex.valid && !full_flush && !(br_mispred && mdu_ex.br_mask[br_mispred_id]);

    logic mdu_mul_fire, mdu_clm_fire, mdu_div_fire, mdu_fpu_fire;
    assign mdu_mul_fire = mdu_ex_live && (mdu_ex.fu == FU_MUL);
    assign mdu_clm_fire = mdu_ex_live && (mdu_ex.fu == FU_CLMUL);
    assign mdu_div_fire = mdu_ex_live && (mdu_ex.fu == FU_DIV);
    assign mdu_fpu_fire = mdu_ex_live && (mdu_ex.fu == FU_FPU);

    logic kill_div_unit;
    logic kill_fds_unit;
    assign kill_div_unit = full_flush || (br_mispred && div_act.valid && div_act.br_mask[br_mispred_id]);
    assign kill_fds_unit = full_flush || (br_mispred && fds_act.valid && fds_act.br_mask[br_mispred_id]);

    nova_mul u_mul (
        .clk(clk), .n_rst(n_rst),
        .valid_in(mdu_mul_fire), .op_in(mdu_ex.mul_op),
        .op_a(mdu_ex_int1), .op_b(mdu_ex_int2),
        .valid_out(mul_done), .result(mul_res)
    );

    nova_clmul u_clmul (
        .clk(clk), .n_rst(n_rst),
        .valid_in(mdu_clm_fire), .op_in(mdu_ex.clmul_op),
        .op_a(mdu_ex_int1), .op_b(mdu_ex_int2),
        .valid_out(clmul_done), .result(clmul_res)
    );

    nova_div u_div (
        .clk(clk), .n_rst(n_rst), .flush(kill_div_unit),
        .start(mdu_div_fire), .op_in(mdu_ex.div_op),
        .dividend(mdu_ex_int1), .divisor(mdu_ex_int2),
        .busy(div_busy), .done(div_done), .result(div_res)
    );

    nova_fpu #(.TAG_W(1)) u_fpu (
        .clk(clk), .n_rst(n_rst), .flush(full_flush),
        .req_valid(mdu_fpu_fire), .req_tag(1'b0), .req_op(mdu_ex.fpu_op),
        .req_double(mdu_ex.fp_double), .req_rm(mdu_ex.fp_rm),
        .req_rs1_fp(mdu_fp1_r), .req_rs2_fp(mdu_fp2_r), .req_rs3_fp(mdu_fp3_r),
        .req_rs1_int(mdu_ex_int1), .divsqrt_busy(fpu_ds_busy),
        .misc_valid(fpu_misc_v), .misc_tag(), .misc_fp_res(fpu_misc_fp), .misc_int_res(fpu_misc_int), .misc_fflags(fpu_misc_ff),
        .cvt_valid(fpu_cvt_v), .cvt_tag(), .cvt_fp_res(fpu_cvt_fp), .cvt_int_res(fpu_cvt_int), .cvt_fflags(fpu_cvt_ff),
        .fma_valid(fpu_fma_v), .fma_tag(), .fma_fp_res(fpu_fma_fp), .fma_fflags(fpu_fma_ff),
        .ds_valid(fpu_ds_v), .ds_tag(), .ds_fp_res(fpu_ds_fp), .ds_fflags(fpu_ds_ff)
    );

    // Early wakeup for highest-priority fixed-latency MDU/FPU ops (MUL and FMA) guaranteed
    // to win PRF writeback on the next cycle.
    always_comb begin
        mdu_int_early_wake = 1'b0;
        mdu_int_early_prd  = 6'd0;
        mdu_fp_early_wake  = 1'b0;
        mdu_fp_early_prd   = 6'd0;

        if (mul_done && mul_p1.valid && mul_p1.rd_en && (mul_p1.prd != 6'd0) &&
            !(br_mispred && mul_p1.br_mask[br_mispred_id])) begin
            mdu_int_early_wake = 1'b1;
            mdu_int_early_prd  = mul_p1.prd;
        end

        if (fpu_fma_v && ffma_p8.valid && ffma_p8.rd_en &&
            !(br_mispred && ffma_p8.br_mask[br_mispred_id])) begin
            mdu_fp_early_wake = 1'b1;
            mdu_fp_early_prd  = ffma_p8.prd;
        end
    end

    // Helper to kill/clear branch bits on a pipe_tag_t
    function automatic pipe_tag_t upd_ptag(input pipe_tag_t t, input logic ff, input logic mp, input logic [CHK_W-1:0] mid, input logic ok, input logic [CHK_W-1:0] oid);
        pipe_tag_t o;
        o = t;
        if (ff || (mp && t.br_mask[mid])) begin
            o.valid = 1'b0;
        end
        else if (ok) begin
            o.br_mask[oid] = 1'b0;
        end
        return o;
    endfunction

    function automatic wb_skid_t upd_skid(input wb_skid_t s, input logic ff, input logic mp, input logic [CHK_W-1:0] mid, input logic ok, input logic [CHK_W-1:0] oid);
        wb_skid_t o;
        o = s;
        if (ff || (mp && s.br_mask[mid])) begin
            o.valid = 1'b0;
        end
        else if (ok) begin
            o.br_mask[oid] = 1'b0;
        end
        return o;
    endfunction

    // =========================================================================
    // Execution Pipeline 3: 2-Stage Pipelined LSU (AG -> D0 STLF/M0 -> M1)
    // =========================================================================
    typedef struct packed {
        logic               valid;
        logic [2:0]         iq_idx;
        logic [ROB_W-1:0]   rob_idx;
        logic [NUM_CHK-1:0] br_mask;
        logic [SQ_W:0]      sq_snap;
        logic               mem_load;
        logic               mem_store;
        nova_mem_size_t     mem_size;
        logic               mem_unsigned;
        logic               fp_double;
        logic               rd_en;
        logic               rd_fp;
        logic [PRF_W-1:0]   prd;
        word_t              addr;
        logic [63:0]        wdata;
        byte_mask_t         bmask;
        logic               in_ram;
        logic               misaligned;
    } lsu_d0_t;

    logic        lsu_sel_v;
    logic [2:0]  lsu_sel_idx;
    lsu_iq_t     lsu_rf;
    logic [2:0]  lsu_rf_iq_idx;
    lsu_iq_t     lsu_ag;
    logic [2:0]  lsu_ag_iq_idx;
    logic [31:0] lsu_int1_r, lsu_int2_r;
    logic [63:0] lsu_fp2_r;
    lsu_d0_t     lsu_d0;
    logic        lsu_d0_need_head_bounce;

    // M1 tracking for D-cache load or committed SQ drain or uncached store
    typedef enum logic [1:0] {
        LM1_IDLE,
        LM1_LOAD,
        LM1_SQ_STORE,
        LM1_MMIO_STORE
    } lsu_m1_kind_t;

    lsu_m1_kind_t       lsu_m1_kind;
    logic               lsu_m1_killed;
    logic [ROB_W-1:0]   lsu_m1_rob;
    logic [PRF_W-1:0]   lsu_m1_prd;
    logic               lsu_m1_rd_en;
    logic               lsu_m1_rd_fp;
    nova_mem_size_t     lsu_m1_size;
    logic               lsu_m1_unsigned;
    logic               lsu_m1_fp_double;
    word_t              lsu_m1_addr;
    logic [NUM_CHK-1:0] lsu_m1_br_mask;

    // Registered STLF M1 pipeline stage (breaks STLF CAM -> 64b extract -> format_load_val -> lsu_wb_val)
    logic               stlf_m1_valid;
    logic [63:0]        stlf_m1_beat;
    logic [2:0]         stlf_m1_off;
    logic [ROB_W-1:0]   stlf_m1_rob;
    logic [PRF_W-1:0]   stlf_m1_prd;
    logic               stlf_m1_rd_en;
    logic               stlf_m1_rd_fp;
    nova_mem_size_t     stlf_m1_size;
    logic               stlf_m1_unsigned;
    logic               stlf_m1_fp_double;
    logic [NUM_CHK-1:0] stlf_m1_br_mask;

    // Registered LSU writeback (from STLF M1 OR D-cache M1 load response)
    logic               lsu_wb_valid;
    logic               lsu_wb_fault;
    word_t              lsu_wb_fault_cause;
    word_t              lsu_wb_fault_mtval;
    logic [ROB_W-1:0]   lsu_wb_rob;
    logic [PRF_W-1:0]   lsu_wb_prd;
    logic               lsu_wb_rd_en;
    logic               lsu_wb_rd_fp;
    logic [63:0]        lsu_wb_val;
    logic [NUM_CHK-1:0] lsu_wb_br_mask;

    // Connect PRF Read Ports to LSU RF stage (also shared with Serial engine during SER_READ!)
    assign int_prf_raddr[6] = (ser_state == SER_READ) ? ser_prs1 : lsu_rf.prs1;
    assign int_prf_raddr[7] = (ser_state == SER_READ) ? ser_prs2 : lsu_rf.prs2;
    assign fp_prf_raddr[3]  = lsu_rf.prs2;

    // LSU selection runs purely from FFs with ROB-head priority + rotating round-robin (3 LUT levels!).
    always_comb begin
        logic [7:0] elig;
        logic [7:0] elig_head;
        logic [3:0] pick;
        logic       is_head;
        logic       head_ok;

        elig      = 8'd0;
        elig_head = 8'd0;
        is_head   = 1'b0;
        head_ok   = 1'b0;
        for (int i = 0; i < LSU_IQ_SIZE; i++) begin
            is_head      = (lsu_iq[i].rob_idx == rob_head[ROB_W-1:0]);
            head_ok      = !lsu_iq[i].need_head || is_head;
            elig[i]      = lsu_iq[i].valid && lsu_iq[i].rs1_rdy && lsu_iq[i].rs2_rdy && head_ok &&
                           !(lsu_rf.valid && 3'(i) == lsu_rf_iq_idx) &&
                           !(lsu_ag.valid && 3'(i) == lsu_ag_iq_idx) &&
                           !(lsu_d0.valid && 3'(i) == lsu_d0.iq_idx);
            elig_head[i] = elig[i] && is_head;
        end
        pick        = (|elig_head) ? pick_rr8(elig_head, 3'd0) : pick_rr8(elig, iq_rr_ptr);
        lsu_sel_v   = pick[3];
        lsu_sel_idx = pick[2:0];
    end

    // Pure-FF early wakeup for STLF M1 hits only; D-cache M1 loads wake dependents via
    // registered lsu_wb (int_prf_wen[3] / fp_prf_wen[1]), breaking tag_ram_core -> IQ wakeup.
    logic stlf_m1_ok;
    assign stlf_m1_ok         = stlf_m1_valid && !(br_mispred && stlf_m1_br_mask[br_mispred_id]);
    assign lsu_int_early_wake = stlf_m1_ok && stlf_m1_rd_en && !stlf_m1_rd_fp && (stlf_m1_prd != 6'd0);
    assign lsu_int_early_prd  = stlf_m1_prd;
    assign lsu_fp_early_wake  = stlf_m1_ok && stlf_m1_rd_en && stlf_m1_rd_fp;
    assign lsu_fp_early_prd   = stlf_m1_prd;

    // Stage 1 (LSU AG): Pure-FF Operands (+ ALU WB bypass), Effective Address, Alignment, Region Decode
    logic        lsu_rf_live;
    logic        lsu_ag_live;
    logic [31:0] lsu_ag_op1;
    logic [31:0] lsu_ag_op2;
    word_t       lsu_ag_addr;
    logic        lsu_ag_misaligned;
    logic        lsu_ag_in_ram;
    byte_mask_t  lsu_ag_bmask;
    logic [63:0] lsu_ag_wdata;

    assign lsu_rf_live   = lsu_rf.valid && !full_flush && !(br_mispred && lsu_rf.br_mask[br_mispred_id]);
    assign lsu_ag_live   = lsu_ag.valid && !full_flush && !(br_mispred && lsu_ag.br_mask[br_mispred_id]);
    assign lsu_ag_op1    = alu_wb_byp(lsu_ag.prs1, lsu_int1_r);
    assign lsu_ag_op2    = alu_wb_byp(lsu_ag.prs2, lsu_int2_r);
    assign lsu_ag_addr   = lsu_ag_op1 + lsu_ag.imm;
    assign lsu_ag_in_ram = memory_map_pkg::is_reservable(lsu_ag_addr);
    assign lsu_ag_wdata  = lsu_ag.rs2_fp ? lsu_fp2_r : {32'd0, lsu_ag_op2};

    always_comb begin
        case (lsu_ag.mem_size)
            MEM_BYTE: begin
                lsu_ag_misaligned = 1'b0;
                lsu_ag_bmask      = 8'h01 << lsu_ag_addr[2:0];
            end

            MEM_HALF: begin
                lsu_ag_misaligned = lsu_ag_addr[0];
                lsu_ag_bmask      = 8'h03 << lsu_ag_addr[2:0];
            end

            MEM_WORD: begin
                lsu_ag_misaligned = |lsu_ag_addr[1:0];
                lsu_ag_bmask      = 8'h0f << lsu_ag_addr[2:0];
            end

            default: begin
                lsu_ag_misaligned = |lsu_ag_addr[2:0];
                lsu_ag_bmask      = 8'hff;
            end
        endcase
    end

    // Stage 2 (LSU D0): Exact byte-level STLF CAM, SQ Buffer Write, & D-cache M0 Issue (pure-FF inputs!)
    logic lsu_d0_live;
    assign lsu_d0_live = lsu_d0.valid && !full_flush && !(br_mispred && lsu_d0.br_mask[br_mispred_id]);

    // Parallel fixed-index STLF CAM: compares all 8 SQ slots directly from FFs (no dynamic
    // sq[sq_head + off] mux before comparators) and forwards from the youngest overlapping entry
    // when it covers every byte of the load; multi-entry partial overlaps bounce and drain SQ.
    logic        stlf_unknown_addr;
    logic        stlf_hit_any;
    logic        stlf_full_hit;
    logic [63:0] stlf_fwd_beat;

    always_comb begin
        logic [SQ_W:0]       older_cnt;
        logic [SQ_SIZE-1:0]  unk_vec;
        logic [SQ_SIZE-1:0]  ov_vec;
        logic [SQ_SIZE-1:0]  cov_vec;
        logic [SQ_SIZE-1:0]  ov_age;
        logic [SQ_W-1:0]     win_age;
        logic [SQ_W-1:0]     win_idx;

        older_cnt = lsu_d0.sq_snap - sq_head;
        unk_vec   = '0;
        ov_vec    = '0;
        cov_vec   = '0;
        ov_age    = '0;
        win_age   = '0;

        for (int i = 0; i < SQ_SIZE; i++) begin
            logic [SQ_W-1:0] rel_age;
            logic            is_older;
            rel_age  = SQ_W'(i) - sq_head[SQ_W-1:0];
            is_older = ({1'b0, rel_age} < older_cnt);
            cov_vec[i] = ((sq[i].mask & lsu_d0.bmask) == lsu_d0.bmask);
            if (is_older) begin
                if (!sq[i].addr_valid) begin
                    unk_vec[i] = 1'b1;
                end
                else if ((sq[i].addr[31:3] == lsu_d0.addr[31:3]) && (|(sq[i].mask & lsu_d0.bmask))) begin
                    ov_vec[i] = 1'b1;
                end
            end
        end

        for (int k = 0; k < SQ_SIZE; k++) begin
            logic [SQ_W-1:0] idx;
            idx       = sq_head[SQ_W-1:0] + SQ_W'(k);
            ov_age[k] = ov_vec[idx];
            if (ov_age[k]) begin
                win_age = SQ_W'(k);
            end
        end

        win_idx           = sq_head[SQ_W-1:0] + win_age;
        stlf_unknown_addr = |unk_vec;
        stlf_hit_any      = |ov_vec;
        stlf_full_hit     = stlf_hit_any && cov_vec[win_idx];
        // sq[].wdata is stored pre-aligned to the 64-bit beat, eliminating the read-time left shifter.
        stlf_fwd_beat     = sq[win_idx].wdata;
    end

    // Helper: format load data (byte/half sign/zero extend or FP NaN-boxing)
    function automatic logic [63:0] format_load_val(
        input logic [63:0]    raw_rdata,
        input nova_mem_size_t sz,
        input logic           is_uns,
        input logic           is_fp,
        input logic           is_dbl
    );
        if (is_fp) begin
            return is_dbl ? raw_rdata : {32'hffff_ffff, raw_rdata[31:0]};
        end
        case (sz)
            MEM_BYTE: begin
                return {32'd0, is_uns ? {24'd0, raw_rdata[7:0]} : {{24{raw_rdata[7]}}, raw_rdata[7:0]}};
            end

            MEM_HALF: begin
                return {32'd0, is_uns ? {16'd0, raw_rdata[15:0]} : {{16{raw_rdata[15]}}, raw_rdata[15:0]}};
            end

            default: begin
                return {32'd0, raw_rdata[31:0]};
            end
        endcase
    endfunction

    logic [63:0] stlf_m1_extracted;
    assign stlf_m1_extracted = stlf_m1_beat >> (6'd8 * {3'd0, stlf_m1_off});

    // Determine whether LSU D0 completes immediately, stalls, or wants D-cache.
    logic lsu_m1_busy;
    assign lsu_m1_busy = (lsu_m1_kind != LM1_IDLE) && !(dcache.resp_valid || dcache.resp_fault);

    logic lsu_d0_is_head;
    assign lsu_d0_is_head = (lsu_d0.rob_idx == rob_head[ROB_W-1:0]);

    logic lsu_d0_store_buf_fire;   // RAM store -> buffered into SQ in 1 cycle
    logic lsu_d0_stlf_fire;        // Load -> forwarded from SQ in 1 cycle
    logic lsu_d0_fault_fire;       // Misaligned load/store -> fault in 1 cycle
    logic lsu_d0_wants_dc_load;    // Load wants D-cache
    logic lsu_d0_wants_dc_mmio_st; // Uncached/out-of-RAM store wants D-cache at ROB head

    always_comb begin
        lsu_d0_fault_fire       = 1'b0;
        lsu_d0_store_buf_fire   = 1'b0;
        lsu_d0_stlf_fire        = 1'b0;
        lsu_d0_wants_dc_load    = 1'b0;
        lsu_d0_wants_dc_mmio_st = 1'b0;

        if (lsu_d0_live) begin
            if (lsu_d0.misaligned) begin
                lsu_d0_fault_fire = 1'b1;
            end
            else if (lsu_d0.mem_store) begin
                if (lsu_d0.in_ram) begin
                    lsu_d0_store_buf_fire = 1'b1;
                end
                else if (lsu_d0_is_head && !sq_has_committed) begin
                    // Non-speculative MMIO/out-of-RAM store executes once all older committed stores drain.
                    lsu_d0_wants_dc_mmio_st = 1'b1;
                end
            end
            else begin
                // Load
                if (!lsu_d0.in_ram) begin
                    // Non-speculative MMIO/ROM/out-of-RAM load waits for ROB head & older stores drained.
                    if (lsu_d0_is_head && !sq_has_committed) begin
                        lsu_d0_wants_dc_load = 1'b1;
                    end
                end
                else if (!stlf_unknown_addr) begin
                    if (stlf_full_hit) begin
                        lsu_d0_stlf_fire = !stlf_m1_valid && (lsu_m1_kind != LM1_LOAD);
                    end
                    else if (!stlf_hit_any) begin
                        lsu_d0_wants_dc_load = 1'b1;
                    end
                end
            end
        end
    end

    // Serial engine D-cache control wires (active only when rob_empty / ser_active at rob_head)
    logic           ser_dc_req_valid;
    logic           ser_dc_req_write;
    nova_mem_size_t ser_dc_req_size;
    word_t          ser_dc_req_addr;
    logic [63:0]    ser_dc_req_wdata;
    logic           ser_dc_lock;
    word_t          ser_dc_lock_addr;

    // M0 arbitration uses pure-FF m0_sq_head and omits !lsu_m1_busy so dcache.resp_valid
    // never feeds back into dcache.req_valid / req_addr (dcache.req_ready is already 0
    // whenever an M1 op is missing, faulting in DC_RESPOND, or blocked by a snoop).
    logic [SQ_W:0] m0_sq_head;
    logic          m0_sq_has_committed;

    assign m0_sq_head          = (lsu_m1_kind == LM1_SQ_STORE) ? (sq_head + 4'd1) : sq_head;
    assign m0_sq_has_committed = (m0_sq_head != sq_commit);

    // Arbitrate D-cache M0 port between Serial engine, Committed SQ Drain, LSU Load, and MMIO Store.
    // sq_drain_prioritized is pure-FF (never depends on STLF CAM, full_flush, or br_mispred),
    // keeping dcache.req_addr -> valid_mem[m0_idx] -> m1_state_r off the STLF critical path.
    logic sq_stlf_drain_r;
    logic sq_drain_prioritized;
    logic dc_issue_sq_store;
    logic dc_issue_load;
    logic dc_issue_mmio_store;

    assign sq_drain_prioritized = m0_sq_has_committed &&
                                  ((sq_count >= 4'd3) || !lsu_d0.valid || lsu_d0.mem_store ||
                                   !lsu_d0.in_ram || ser_active || sq_stlf_drain_r);

    assign dc_issue_sq_store   = !ser_dc_req_valid && m0_sq_has_committed && sq_drain_prioritized;
    assign dc_issue_load       = !ser_dc_req_valid && !dc_issue_sq_store && lsu_d0_wants_dc_load;
    assign dc_issue_mmio_store = !ser_dc_req_valid && !dc_issue_sq_store && !dc_issue_load && lsu_d0_wants_dc_mmio_st;

    always_comb begin
        dcache.req_valid = ser_dc_req_valid || dc_issue_sq_store || dc_issue_load || dc_issue_mmio_store;
        dcache.lock      = ser_dc_lock;
        dcache.lock_addr = ser_dc_lock_addr;

        if (ser_dc_req_valid) begin
            dcache.req_write = ser_dc_req_write;
            dcache.req_size  = ser_dc_req_size;
            dcache.req_addr  = ser_dc_req_addr;
            dcache.req_wdata = ser_dc_req_wdata;
        end
        else if (dc_issue_sq_store) begin
            dcache.req_write = 1'b1;
            dcache.req_size  = sq[m0_sq_head[SQ_W-1:0]].size;
            dcache.req_addr  = sq[m0_sq_head[SQ_W-1:0]].addr;
            dcache.req_wdata = sq[m0_sq_head[SQ_W-1:0]].wdata >>
                               (6'd8 * {3'd0, sq[m0_sq_head[SQ_W-1:0]].addr[2:0]});
        end
        else begin
            dcache.req_write = lsu_d0.mem_store;
            dcache.req_size  = lsu_d0.mem_size;
            dcache.req_addr  = lsu_d0.addr;
            dcache.req_wdata = lsu_d0.wdata;
        end
    end

    logic lsu_d0_fire;
    assign lsu_d0_fire             = lsu_d0_fault_fire || lsu_d0_store_buf_fire || lsu_d0_stlf_fire ||
                                     ((dc_issue_load || dc_issue_mmio_store) && dcache.req_ready);
    assign lsu_d0_need_head_bounce = lsu_d0_live && !lsu_d0.misaligned && !lsu_d0.in_ram && !lsu_d0_is_head;

    // =========================================================================
    // Writeback Arbitration: Shared Int Port 2 & FP Port 0/1
    // =========================================================================
    logic [PRF_W-1:0] ser_wb_int_prd;
    logic [31:0]      ser_wb_int_val;

    // Int Port 2 arbitration: Serial > LSU Int Load > MUL > CLMUL > DIV > FCVT_INT > FMISC_INT
    logic take_lsu_int, take_mul, take_clm, take_div, take_fcvt_int, take_fmisc_int;
    logic             wb2_valid;
    logic [ROB_W-1:0] wb2_rob;
    logic [PRF_W-1:0] wb2_prd;
    logic             wb2_rd_en;
    logic [31:0]      wb2_val;
    logic             wb2_ff_we;
    logic [4:0]       wb2_ff;

    always_comb begin
        take_mul       = 1'b0;
        take_clm       = 1'b0;
        take_div       = 1'b0;
        take_fcvt_int  = 1'b0;
        take_fmisc_int = 1'b0;
        wb2_valid      = 1'b0;
        wb2_rob        = '0;
        wb2_prd        = '0;
        wb2_rd_en      = 1'b0;
        wb2_val        = 32'd0;
        wb2_ff_we      = 1'b0;
        wb2_ff         = 5'd0;

        if (ser_wb_int_v) begin
            wb2_valid = 1'b1;
            wb2_rob   = ser_rob_idx;
            wb2_prd   = ser_wb_int_prd;
            wb2_rd_en = (ser_wb_int_prd != 6'd0);
            wb2_val   = ser_wb_int_val;
        end
        else if (skid_mul.valid) begin
            take_mul  = 1'b1;
            wb2_valid = 1'b1;
            wb2_rob   = skid_mul.rob_idx;
            wb2_prd   = skid_mul.prd;
            wb2_rd_en = skid_mul.rd_en;
            wb2_val   = skid_mul.val[31:0];
        end
        else if (skid_clm.valid) begin
            take_clm  = 1'b1;
            wb2_valid = 1'b1;
            wb2_rob   = skid_clm.rob_idx;
            wb2_prd   = skid_clm.prd;
            wb2_rd_en = skid_clm.rd_en;
            wb2_val   = skid_clm.val[31:0];
        end
        else if (skid_fmisc.valid && !skid_fmisc.rd_fp) begin
            take_fmisc_int = 1'b1;
            wb2_valid      = 1'b1;
            wb2_rob        = skid_fmisc.rob_idx;
            wb2_prd        = skid_fmisc.prd;
            wb2_rd_en      = skid_fmisc.rd_en;
            wb2_val        = skid_fmisc.val[31:0];
            wb2_ff_we      = skid_fmisc.fflags_we;
            wb2_ff         = skid_fmisc.fflags;
        end
        else if (skid_fcvt.valid && !skid_fcvt.rd_fp) begin
            take_fcvt_int = 1'b1;
            wb2_valid     = 1'b1;
            wb2_rob       = skid_fcvt.rob_idx;
            wb2_prd       = skid_fcvt.prd;
            wb2_rd_en     = skid_fcvt.rd_en;
            wb2_val       = skid_fcvt.val[31:0];
            wb2_ff_we     = skid_fcvt.fflags_we;
            wb2_ff        = skid_fcvt.fflags;
        end
        else if (skid_div.valid) begin
            take_div  = 1'b1;
            wb2_valid = 1'b1;
            wb2_rob   = skid_div.rob_idx;
            wb2_prd   = skid_div.prd;
            wb2_rd_en = skid_div.rd_en;
            wb2_val   = skid_div.val[31:0];
        end
    end

    assign int_prf_wen[2]   = wb2_valid && wb2_rd_en && (wb2_prd != 6'd0);
    assign int_prf_waddr[2] = wb2_prd;
    assign int_prf_wdata[2] = wb2_val;

    // Int Port 3: Dedicated LSU Integer Load writeback (pure-FF PRF WE).
    assign take_lsu_int     = lsu_wb_valid && !lsu_wb_fault && !lsu_wb_rd_fp;
    assign int_prf_wen[3]   = take_lsu_int && lsu_wb_rd_en && (lsu_wb_prd != 6'd0);
    assign int_prf_waddr[3] = lsu_wb_prd;
    assign int_prf_wdata[3] = lsu_wb_val[31:0];

    // FP Port 0 arbitration: FMA > FCVT_FP > FMISC_FP > FDS
    logic take_ffma, take_fcvt_fp, take_fmisc_fp, take_fds;
    logic             fp0_valid;
    logic [ROB_W-1:0] fp0_rob;
    logic [PRF_W-1:0] fp0_prd;
    logic             fp0_rd_en;
    logic [63:0]      fp0_val;
    logic             fp0_ff_we;
    logic [4:0]       fp0_ff;

    always_comb begin
        take_ffma     = 1'b0;
        take_fcvt_fp  = 1'b0;
        take_fmisc_fp = 1'b0;
        take_fds      = 1'b0;
        fp0_valid     = 1'b0;
        fp0_rob       = '0;
        fp0_prd       = '0;
        fp0_rd_en     = 1'b0;
        fp0_val       = 64'd0;
        fp0_ff_we     = 1'b0;
        fp0_ff        = 5'd0;

        if (skid_ffma.valid) begin
            take_ffma = 1'b1;
            fp0_valid = 1'b1;
            fp0_rob   = skid_ffma.rob_idx;
            fp0_prd   = skid_ffma.prd;
            fp0_rd_en = skid_ffma.rd_en;
            fp0_val   = skid_ffma.val;
            fp0_ff_we = skid_ffma.fflags_we;
            fp0_ff    = skid_ffma.fflags;
        end
        else if (skid_fcvt.valid && skid_fcvt.rd_fp) begin
            take_fcvt_fp = 1'b1;
            fp0_valid    = 1'b1;
            fp0_rob      = skid_fcvt.rob_idx;
            fp0_prd      = skid_fcvt.prd;
            fp0_rd_en    = skid_fcvt.rd_en;
            fp0_val      = skid_fcvt.val;
            fp0_ff_we    = skid_fcvt.fflags_we;
            fp0_ff       = skid_fcvt.fflags;
        end
        else if (skid_fmisc.valid && skid_fmisc.rd_fp) begin
            take_fmisc_fp = 1'b1;
            fp0_valid     = 1'b1;
            fp0_rob       = skid_fmisc.rob_idx;
            fp0_prd       = skid_fmisc.prd;
            fp0_rd_en     = skid_fmisc.rd_en;
            fp0_val       = skid_fmisc.val;
            fp0_ff_we     = skid_fmisc.fflags_we;
            fp0_ff        = skid_fmisc.fflags;
        end
        else if (skid_fds.valid) begin
            take_fds  = 1'b1;
            fp0_valid = 1'b1;
            fp0_rob   = skid_fds.rob_idx;
            fp0_prd   = skid_fds.prd;
            fp0_rd_en = skid_fds.rd_en;
            fp0_val   = skid_fds.val;
            fp0_ff_we = skid_fds.fflags_we;
            fp0_ff    = skid_fds.fflags;
        end
    end

    assign fp_prf_wen[0]   = fp0_valid && fp0_rd_en;
    assign fp_prf_waddr[0] = fp0_prd;
    assign fp_prf_wdata[0] = fp0_val;

    // FP Port 1: LSU FP Load (pure-FF PRF WE).
    logic take_lsu_fp;
    assign take_lsu_fp     = lsu_wb_valid && !lsu_wb_fault && lsu_wb_rd_fp;
    assign fp_prf_wen[1]   = take_lsu_fp && lsu_wb_rd_en;
    assign fp_prf_waddr[1] = lsu_wb_prd;
    assign fp_prf_wdata[1] = lsu_wb_val;

    // Pure-FF bypass feeds for EX operand reads (independent of br_mispred).
    assign byp_lsu_int_v   = lsu_wb_valid && !lsu_wb_fault && !lsu_wb_rd_fp && lsu_wb_rd_en && (lsu_wb_prd != 6'd0);
    assign byp_lsu_int_prd = lsu_wb_prd;
    assign byp_lsu_int_val = lsu_wb_val[31:0];

    assign byp_lsu_fp_v    = lsu_wb_valid && !lsu_wb_fault && lsu_wb_rd_fp && lsu_wb_rd_en;
    assign byp_lsu_fp_prd  = lsu_wb_prd;
    assign byp_lsu_fp_val  = lsu_wb_val;

    always_comb begin
        byp_mdu_int_v   = 1'b0;
        byp_mdu_int_prd = 6'd0;
        byp_mdu_int_val = 32'd0;
        if (skid_mul.valid && skid_mul.rd_en && (skid_mul.prd != 6'd0)) begin
            byp_mdu_int_v   = 1'b1;
            byp_mdu_int_prd = skid_mul.prd;
            byp_mdu_int_val = skid_mul.val[31:0];
        end
        else if (skid_clm.valid && skid_clm.rd_en && (skid_clm.prd != 6'd0)) begin
            byp_mdu_int_v   = 1'b1;
            byp_mdu_int_prd = skid_clm.prd;
            byp_mdu_int_val = skid_clm.val[31:0];
        end
        else if (skid_fmisc.valid && !skid_fmisc.rd_fp && skid_fmisc.rd_en && (skid_fmisc.prd != 6'd0)) begin
            byp_mdu_int_v   = 1'b1;
            byp_mdu_int_prd = skid_fmisc.prd;
            byp_mdu_int_val = skid_fmisc.val[31:0];
        end
        else if (skid_fcvt.valid && !skid_fcvt.rd_fp && skid_fcvt.rd_en && (skid_fcvt.prd != 6'd0)) begin
            byp_mdu_int_v   = 1'b1;
            byp_mdu_int_prd = skid_fcvt.prd;
            byp_mdu_int_val = skid_fcvt.val[31:0];
        end
        else if (skid_div.valid && skid_div.rd_en && (skid_div.prd != 6'd0)) begin
            byp_mdu_int_v   = 1'b1;
            byp_mdu_int_prd = skid_div.prd;
            byp_mdu_int_val = skid_div.val[31:0];
        end

        byp_mdu_fp_v   = 1'b0;
        byp_mdu_fp_prd = 6'd0;
        byp_mdu_fp_val = 64'd0;
        if (skid_ffma.valid && skid_ffma.rd_en) begin
            byp_mdu_fp_v   = 1'b1;
            byp_mdu_fp_prd = skid_ffma.prd;
            byp_mdu_fp_val = skid_ffma.val;
        end
        else if (skid_fcvt.valid && skid_fcvt.rd_fp && skid_fcvt.rd_en) begin
            byp_mdu_fp_v   = 1'b1;
            byp_mdu_fp_prd = skid_fcvt.prd;
            byp_mdu_fp_val = skid_fcvt.val;
        end
        else if (skid_fmisc.valid && skid_fmisc.rd_fp && skid_fmisc.rd_en) begin
            byp_mdu_fp_v   = 1'b1;
            byp_mdu_fp_prd = skid_fmisc.prd;
            byp_mdu_fp_val = skid_fmisc.val;
        end
        else if (skid_fds.valid && skid_fds.rd_en) begin
            byp_mdu_fp_v   = 1'b1;
            byp_mdu_fp_prd = skid_fds.prd;
            byp_mdu_fp_val = skid_fds.val;
        end
    end

    // =========================================================================
    // Serialized ROB-Head Execution Engine (CSR, FENCE, FENCE.I, WFI, MRET, LR/SC/AMO)
    // =========================================================================
    typedef enum logic [4:0] {
        SER_IDLE,
        SER_READ,
        SER_EXEC,
        SER_FENCE_SQ,
        SER_FENCE_CLEAN,
        SER_FENCEI_CLEAN,
        SER_FENCEI_INV,
        SER_WFI_SLEEP,
        SER_HALT_FLUSH,
        SER_LR_REQ,
        SER_LR_WAIT,
        SER_AMO_LOCK,
        SER_AMO_READ,
        SER_AMO_COMP,
        SER_AMO_WREQ,
        SER_AMO_WWAIT,
        SER_WB
    } ser_state_t;

    ser_state_t ser_state;
    word_t      ser_rs1_val;
    word_t      ser_rs2_val;
    logic       ser_csr_wrote;
    word_t      wfi_resume_pc;

    // LR/SC reservation tracker
    localparam int RES_SHIFT = $clog2(RESERVATION_BYTES);
    logic                res_valid;
    logic [31:RES_SHIFT] res_addr;
    logic                res_match;

    word_t       ser_amo_addr;
    logic [31:0] ser_amo_old;
    logic [31:0] ser_amo_new;
    logic [31:0] ser_amo_live_w;

    assign ser_amo_addr = ser_rs1_val;
    assign res_match    = res_valid && (res_addr == ser_amo_addr[31:RES_SHIFT]);

    nova_amo u_amo (
        .amo_op(ser_uop.amo_op),
        .mem_val(ser_amo_old),
        .rs2_val(ser_rs2_val),
        .write_val(ser_amo_live_w)
    );

    // CSR read/write values during SER_EXEC
    assign csr_raddr = ser_uop.csr_addr;
    word_t ser_csr_op;
    word_t ser_csr_wdata_c;
    logic  ser_csr_we_c;
    assign ser_csr_op = ser_uop.csr_imm ? ser_uop.imm : ser_rs1_val;

    always_comb begin
        ser_csr_we_c    = 1'b0;
        ser_csr_wdata_c = csr_rdata;
        if (ser_uop.fu == FU_CSR) begin
            case (ser_uop.csr_op)
                NCSR_RW: begin
                    ser_csr_we_c    = 1'b1;
                    ser_csr_wdata_c = ser_csr_op;
                end

                NCSR_RS: begin
                    ser_csr_we_c    = (ser_uop.rs1 != 5'd0);
                    ser_csr_wdata_c = csr_rdata | ser_csr_op;
                end

                NCSR_RC: begin
                    ser_csr_we_c    = (ser_uop.rs1 != 5'd0);
                    ser_csr_wdata_c = csr_rdata & ~ser_csr_op;
                end

                default: begin
                end
            endcase
        end
    end

    // Drive D-cache & I-cache maintenance signals from serial FSM
    assign dcache.drain_sq   = (ser_state == SER_FENCE_SQ);
    assign dcache.clean      = (ser_state == SER_FENCEI_CLEAN) || (ser_state == SER_FENCE_CLEAN);
    assign icache.invalidate = (ser_state == SER_FENCEI_INV);
    assign dcache.halt       = (ser_state == SER_HALT_FLUSH);
    assign wfi_sleeping      = (ser_state == SER_WFI_SLEEP);
    assign sim_halted        = (ser_state == SER_HALT_FLUSH);
    assign halted            = sim_halted;
    assign sys_blocking      = (ser_state != SER_IDLE);
    assign frontend_hold     = (ser_state != SER_IDLE) || ser_active;

    // Serial D-cache request mux for LR/SC/AMO
    always_comb begin
        ser_dc_req_valid = 1'b0;
        ser_dc_req_write = 1'b0;
        ser_dc_req_size  = MEM_WORD;
        ser_dc_req_addr  = ser_amo_addr;
        ser_dc_req_wdata = {32'd0, ser_rs2_val};
        ser_dc_lock      = 1'b0;
        ser_dc_lock_addr = ser_amo_addr;

        case (ser_state)
            SER_LR_REQ: begin
                ser_dc_req_valid = 1'b1;
                ser_dc_req_write = 1'b0;
            end

            SER_AMO_LOCK: begin
                ser_dc_lock = 1'b1;
                if (!dcache.lock_wait) begin
                    if (ser_uop.amo_op == NAMO_SC) begin
                        if (res_match) begin
                            ser_dc_req_valid = 1'b1;
                            ser_dc_req_write = 1'b1;
                            ser_dc_req_wdata = {32'd0, ser_rs2_val};
                        end
                    end
                    else begin
                        ser_dc_req_valid = 1'b1;
                        ser_dc_req_write = 1'b0;
                    end
                end
            end

            SER_AMO_READ, SER_AMO_COMP: begin
                ser_dc_lock = 1'b1;
            end

            SER_AMO_WREQ: begin
                ser_dc_lock      = 1'b1;
                ser_dc_req_valid = 1'b1;
                ser_dc_req_write = 1'b1;
                ser_dc_req_wdata = {32'd0, ser_amo_new};
            end

            SER_AMO_WWAIT: begin
                ser_dc_lock = 1'b1;
            end

            default: begin
            end
        endcase
    end

    // =========================================================================
    // 2-Wide ROB Head Commit, Precise Traps, and Interrupts
    // =========================================================================
    logic [ROB_W-1:0] rhead0, rhead1;
    assign rhead0 = rob_head[ROB_W-1:0];
    assign rhead1 = rob_head[ROB_W-1:0] + ROB_W'(1);

    rob_entry_t h0, h1;
    assign h0 = rob[rhead0];
    assign h1 = rob[rhead1];

    logic take_irq_rob;
    logic take_irq_wake;
    logic wfi_wake_norm;
    logic take_sync_trap;
    logic commit0;
    logic commit1;
    logic ser_commit_mret;
    logic ser_commit_fencei;
    logic ser_commit_wfi;

    // Wait for committed SQ stores? No, SQ stores are already committed and stay intact on flush!
    assign take_irq_wake  = (ser_state == SER_WFI_SLEEP) && csr_irq_global;
    assign wfi_wake_norm  = (ser_state == SER_WFI_SLEEP) && csr_irq_any && !csr_irq_global;
    assign take_irq_rob   = (ser_state == SER_IDLE) && !rob_empty && h0.valid &&
                            !ser_active && !(h0.is_serial && h0.done) && csr_irq_global;
    assign take_sync_trap = (ser_state == SER_IDLE) && !rob_empty && h0.valid && h0.done && h0.fault &&
                            !take_irq_rob;

    assign commit0 = (ser_state == SER_IDLE) && !rob_empty && h0.valid && h0.done && !h0.fault && !take_irq_rob;
    assign commit1 = commit0 && (rob_count >= 6'd2) && h1.valid && h1.done && !h1.fault &&
                     !h0.is_serial && !h1.is_serial && (!h1.is_store || h1.sq_buffered);

    // CSR updates on commit / trap / MRET
    logic ser_csr_commit_we;
    assign ser_csr_commit_we = (ser_state == SER_EXEC) && ser_active && !ser_fault_r &&
                               (ser_uop.fu == FU_CSR) && ser_csr_we_c;

    logic ser_retire_direct;
    assign ser_retire_direct = ser_commit_mret || ser_commit_fencei || ser_commit_wfi;

    assign csr_we         = ser_csr_commit_we;
    assign csr_waddr      = ser_uop.csr_addr;
    assign csr_wdata      = ser_csr_wdata_c;
    assign csr_fp_dirty   = (commit0 && h0.rd_en && h0.rd_fp) || (commit1 && h1.rd_en && h1.rd_fp);
    assign csr_fflags_we  = (commit0 && h0.fflags_we) || (commit1 && h1.fflags_we);
    assign csr_fflags_in  = (commit0 && h0.fflags_we ? h0.fflags : 5'd0) |
                            (commit1 && h1.fflags_we ? h1.fflags : 5'd0);
    assign csr_trap_enter = take_sync_trap || take_irq_rob || take_irq_wake;
    assign csr_trap_pc    = take_irq_wake ? wfi_resume_pc : h0.pc;
    word_t h0_seq_pc;
    assign h0_seq_pc      = h0.pc + (h0.is_comp ? 32'd2 : 32'd4);

    assign csr_trap_cause = take_sync_trap ? {28'd0, h0.fault_cause} : csr_irq_cause;
    assign csr_trap_val   = take_sync_trap ? h0.fault_mtval : 32'd0;
    assign csr_mret_enter = ser_commit_mret;
    assign csr_retire_cnt = commit1 ? 3'd2 : ((commit0 || ser_retire_direct) ? 3'd1 : 3'd0);

    logic ser_csr_flush;
    assign ser_csr_flush      = commit0 && ser_csr_wrote;
    assign full_flush         = csr_trap_enter || ser_commit_mret || ser_commit_fencei || wfi_wake_norm || ser_csr_flush;
    assign full_flush_fence_i = ser_commit_fencei;
    assign full_flush_pc      = csr_trap_enter    ? csr_mtvec     :
                                ser_commit_mret   ? csr_mepc      :
                                wfi_wake_norm     ? wfi_resume_pc : h0_seq_pc;

    // Serial engine combinational completions (drive Int WB2 and ROB done!)
    logic        ser_finish_ok;
    logic        ser_finish_fault;
    word_t       ser_finish_cause;
    word_t       ser_finish_mtval;

    always_comb begin
        ser_wb_int_v      = 1'b0;
        ser_wb_int_prd    = ser_prd;
        ser_wb_int_val    = 32'd0;
        ser_finish_ok     = 1'b0;
        ser_finish_fault  = 1'b0;
        ser_finish_cause  = 32'd0;
        ser_finish_mtval  = 32'd0;
        ser_commit_mret   = 1'b0;
        ser_commit_fencei = 1'b0;
        ser_commit_wfi    = 1'b0;

        case (ser_state)
            SER_EXEC: begin
                if (ser_active) begin
                    if (ser_fault_r) begin
                        ser_finish_ok = 1'b1; // Fault already recorded at dispatch; retire into trap!
                    end
                    else if (ser_uop.fu == FU_CSR) begin
                        ser_wb_int_v   = ser_uop.rd_en && !ser_uop.rd_fp;
                        ser_wb_int_val = csr_rdata;
                        ser_finish_ok  = 1'b1;
                    end
                    else if (ser_uop.fu == FU_SYSTEM) begin
                        if (ser_uop.sys_op == NSYS_MRET) begin
                            ser_finish_ok   = 1'b1;
                            ser_commit_mret = 1'b1;
                        end
                        else if (ser_uop.sys_op == NSYS_WFI) begin
                            ser_finish_ok  = 1'b1;
                            ser_commit_wfi = 1'b1;
                        end
                    end
                    else if (ser_uop.fu == FU_LSU) begin
                        if (|ser_amo_addr[1:0]) begin
                            ser_finish_fault = 1'b1;
                            ser_finish_cause = (ser_uop.amo_op == NAMO_LR) ? LOAD_MISALIGNED : STORE_MISALIGNED;
                            ser_finish_mtval = ser_amo_addr;
                        end
                        else if ((ser_uop.amo_op != NAMO_SC || res_valid) &&
                                 !memory_map_pkg::is_reservable(ser_amo_addr)) begin
                            ser_finish_fault = 1'b1;
                            ser_finish_cause = (ser_uop.amo_op == NAMO_LR) ? LOAD_ACCESS_FAULT : STORE_ACCESS_FAULT;
                            ser_finish_mtval = ser_amo_addr;
                        end
                    end
                end
            end

            SER_FENCE_SQ: begin
                if (dcache.drain_sq_done) begin
                    ser_finish_ok = 1'b1;
                end
            end

            SER_FENCE_CLEAN: begin
                if (dcache.clean_done) begin
                    ser_finish_ok = 1'b1;
                end
            end

            SER_FENCEI_INV: begin
                if (icache.invalidate_done) begin
                    ser_finish_ok     = 1'b1;
                    ser_commit_fencei = 1'b1;
                end
            end

            SER_LR_WAIT: begin
                if (dcache.resp_fault) begin
                    ser_finish_fault = 1'b1;
                    ser_finish_cause = LOAD_ACCESS_FAULT;
                    ser_finish_mtval = ser_amo_addr;
                end
            end

            SER_AMO_LOCK: begin
                // SC reservation failure transitions to SER_WB to register writeback off lock_wait.
            end

            SER_AMO_READ: begin
                if (dcache.resp_fault) begin
                    ser_finish_fault = 1'b1;
                    ser_finish_cause = STORE_ACCESS_FAULT;
                    ser_finish_mtval = ser_amo_addr;
                end
            end

            SER_AMO_WWAIT: begin
                if (dcache.resp_fault) begin
                    ser_finish_fault = 1'b1;
                    ser_finish_cause = STORE_ACCESS_FAULT;
                    ser_finish_mtval = ser_amo_addr;
                end
            end

            SER_WB: begin
                ser_wb_int_v   = ser_uop.rd_en;
                ser_wb_int_val = ser_amo_old;
                ser_finish_ok  = 1'b1;
            end

            default: begin
            end
        endcase
    end

    // =========================================================================
    // Main Sequential State Updates
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int r = 0; r < 32; r++) begin
                int_rat[r]  <= PRF_W'(r);
                int_rrat[r] <= PRF_W'(r);
                fp_rat[r]   <= PRF_W'(r);
                fp_rrat[r]  <= PRF_W'(r);
            end
            for (int i = 0; i < FL_SIZE; i++) begin
                int_fl[i] <= PRF_W'(32 + i);
                fp_fl[i]  <= PRF_W'(32 + i);
            end
            int_fl_head        <= '0;
            int_fl_commit_head <= '0;
            int_fl_tail        <= (FL_W + 1)'(FL_SIZE);
            fp_fl_head         <= '0;
            fp_fl_commit_head  <= '0;
            fp_fl_tail         <= (FL_W + 1)'(FL_SIZE);
            int_ready          <= 64'h0000_0000_ffff_ffff;
            fp_ready           <= 64'h0000_0000_ffff_ffff;
            chk_valid          <= '0;
            rob_head           <= '0;
            rob_tail           <= '0;
            for (int i = 0; i < ROB_SIZE; i++) begin
                rob[i] <= '0;
            end
            sq_head   <= '0;
            sq_commit <= '0;
            sq_tail   <= '0;
            for (int i = 0; i < SQ_SIZE; i++) begin
                sq[i] <= '0;
            end
            for (int i = 0; i < ALU_IQ_SIZE; i++) begin
                alu_iq[i] <= '0;
            end
            for (int i = 0; i < MDU_IQ_SIZE; i++) begin
                mdu_iq[i] <= '0;
            end
            for (int i = 0; i < LSU_IQ_SIZE; i++) begin
                lsu_iq[i] <= '0;
            end
            alu0_rf       <= '0;
            alu1_rf       <= '0;
            alu0_ex       <= '0;
            alu1_ex       <= '0;
            alu0_op1_r    <= 32'd0;
            alu0_op2_r    <= 32'd0;
            alu1_op1_r    <= 32'd0;
            alu1_op2_r    <= 32'd0;
            alu0_wb_valid <= 1'b0;
            alu0_wb_prd   <= 6'd0;
            alu0_wb_val   <= 32'd0;
            alu1_wb_valid <= 1'b0;
            alu1_wb_prd   <= 6'd0;
            alu1_wb_val   <= 32'd0;
            br_res_r      <= '0;
            mdu_rf        <= '0;
            mdu_ex        <= '0;
            mdu_int1_r    <= 32'd0;
            mdu_int2_r    <= 32'd0;
            mdu_fp1_r     <= 64'd0;
            mdu_fp2_r     <= 64'd0;
            mdu_fp3_r     <= 64'd0;
            lsu_rf        <= '0;
            lsu_rf_iq_idx <= 3'd0;
            lsu_ag        <= '0;
            lsu_ag_iq_idx <= 3'd0;
            lsu_int1_r    <= 32'd0;
            lsu_int2_r    <= 32'd0;
            lsu_fp2_r     <= 64'd0;
            lsu_d0        <= '0;
            mul_p1        <= '0;
            clm_p1        <= '0;
            div_act       <= '0;
            fmisc_p1      <= '0;
            fmisc_p2      <= '0;
            fcvt_p1       <= '0;
            fcvt_p2       <= '0;
            fcvt_p3       <= '0;
            fcvt_p4       <= '0;
            iq_rr_ptr     <= 3'd0;
            ffma_p1       <= '0;
            ffma_p2       <= '0;
            ffma_p3       <= '0;
            ffma_p4       <= '0;
            ffma_p5       <= '0;
            ffma_p6       <= '0;
            ffma_p7       <= '0;
            ffma_p8       <= '0;
            fds_act       <= '0;
            sq_stlf_drain_r <= 1'b0;
            skid_mul      <= '0;
            skid_clm      <= '0;
            skid_div      <= '0;
            skid_fmisc    <= '0;
            skid_fcvt     <= '0;
            skid_ffma     <= '0;
            skid_fds      <= '0;
            lsu_m1_kind   <= LM1_IDLE;
            lsu_m1_killed <= 1'b0;
            lsu_m1_rob    <= '0;
            lsu_m1_prd    <= '0;
            lsu_m1_rd_en  <= 1'b0;
            lsu_m1_rd_fp  <= 1'b0;
            lsu_m1_size   <= MEM_WORD;
            lsu_m1_unsigned  <= 1'b0;
            lsu_m1_fp_double <= 1'b0;
            lsu_m1_addr      <= 32'd0;
            lsu_m1_br_mask   <= '0;
            stlf_m1_valid    <= 1'b0;
            stlf_m1_beat     <= 64'd0;
            stlf_m1_off      <= 3'd0;
            stlf_m1_rob      <= '0;
            stlf_m1_prd      <= '0;
            stlf_m1_rd_en    <= 1'b0;
            stlf_m1_rd_fp    <= 1'b0;
            stlf_m1_size     <= MEM_WORD;
            stlf_m1_unsigned <= 1'b0;
            stlf_m1_fp_double <= 1'b0;
            stlf_m1_br_mask  <= '0;
            lsu_wb_valid     <= 1'b0;
            lsu_wb_fault     <= 1'b0;
            lsu_wb_fault_cause <= 32'd0;
            lsu_wb_fault_mtval <= 32'd0;
            lsu_wb_rob       <= '0;
            lsu_wb_prd       <= '0;
            lsu_wb_rd_en     <= 1'b0;
            lsu_wb_rd_fp     <= 1'b0;
            lsu_wb_val       <= 64'd0;
            lsu_wb_br_mask   <= '0;
            id0_r            <= '0;
            id1_r            <= '0;
            ser_state        <= SER_IDLE;
            ser_active       <= 1'b0;
            ser_uop          <= '0;
            ser_prs1         <= '0;
            ser_prs2         <= '0;
            ser_prd          <= '0;
            ser_rob_idx      <= '0;
            ser_fence_rw     <= 1'b0;
            ser_fault_r      <= 1'b0;
            ser_rs1_val      <= 32'd0;
            ser_rs2_val      <= 32'd0;
            ser_csr_wrote    <= 1'b0;
            ser_amo_old      <= 32'd0;
            ser_amo_new      <= 32'd0;
            wfi_resume_pc    <= 32'd0;
            res_valid        <= 1'b0;
            res_addr         <= '0;
        end
        else begin
            // -----------------------------------------------------------------
            // 0. Decode -> Rename Pipeline Buffer Update (id0_r, id1_r)
            // Keep payload registers independent of fetch_redir_valid / fq_valid zero-muxes.
            // -----------------------------------------------------------------
            if (id_empty_after) begin
                id0_r       <= id0_in;
                id0_r.valid <= fq0_valid;
                id1_r       <= id1_in;
                id1_r.valid <= fq0_valid && fq1_valid;
            end
            else if (id_one_after) begin
                if (id_shift_1to0) begin
                    id0_r <= id1_r;
                end
                id1_r       <= id0_in;
                id1_r.valid <= fq0_valid;
            end
            if (fetch_redir_valid) begin
                id0_r.valid <= 1'b0;
                id1_r.valid <= 1'b0;
            end
`ifndef SYNTHESIS
            if (((int_fl_tail - int_fl_head) < ((ROB_W + 1)'(ROB_SIZE) - rob_count)) ||
                ((fp_fl_tail  - fp_fl_head)  < ((ROB_W + 1)'(ROB_SIZE) - rob_count))) begin
                $fatal(1, "nova_ooo_core: free list count fell below ROB free count");
            end
`endif

            // -----------------------------------------------------------------
            // 1. LR/SC Reservation Tracking
            // -----------------------------------------------------------------
            if (dcache.snooped && res_valid &&
                (dcache.snooped_addr[31:coherence_pkg::LINE_OFFSET_W] ==
                 res_addr[31:coherence_pkg::LINE_OFFSET_W])) begin
                res_valid <= 1'b0;
            end
            if (ser_state == SER_LR_WAIT && dcache.resp_valid) begin
                res_valid <= 1'b1;
                res_addr  <= ser_amo_addr[31:RES_SHIFT];
            end
            if (csr_trap_enter || ser_commit_mret ||
                (ser_state == SER_EXEC && ser_finish_fault &&
                 ser_uop.fu == FU_LSU && ser_uop.amo_op == NAMO_SC) ||
                (ser_state == SER_WB && ser_uop.fu == FU_LSU && ser_uop.amo_op == NAMO_SC) ||
                (ser_state == SER_AMO_LOCK && !dcache.lock_wait && ser_uop.amo_op == NAMO_SC &&
                 (!res_match || dcache.req_ready))) begin
                res_valid <= 1'b0;
            end

            // -----------------------------------------------------------------
            // 2. Physical Register Ready Vector Updates
            // -----------------------------------------------------------------
            if (int_prf_wen[0]) begin
                int_ready[int_prf_waddr[0]] <= 1'b1;
            end
            if (int_prf_wen[1]) begin
                int_ready[int_prf_waddr[1]] <= 1'b1;
            end
            if (int_prf_wen[2]) begin
                int_ready[int_prf_waddr[2]] <= 1'b1;
            end
            if (int_prf_wen[3]) begin
                int_ready[int_prf_waddr[3]] <= 1'b1;
            end
            if (fp_prf_wen[0]) begin
                fp_ready[fp_prf_waddr[0]] <= 1'b1;
            end
            if (fp_prf_wen[1]) begin
                fp_ready[fp_prf_waddr[1]] <= 1'b1;
            end
            int_ready[0] <= 1'b1;

            // Clear lsu_wb once accepted by PRF writeback (or flushed) BEFORE new M1/STLF capture.
            if (lsu_wb_valid) begin
                if (full_flush || (br_mispred && lsu_wb_br_mask[br_mispred_id]) ||
                    take_lsu_int || take_lsu_fp) begin
                    lsu_wb_valid <= 1'b0;
                end
                else if (br_resolve_ok) begin
                    lsu_wb_br_mask[br_resolve_id] <= 1'b0;
                end
            end

            // -----------------------------------------------------------------
            // 3. Committed Store Queue Drain & LSU M1 Completion
            // -----------------------------------------------------------------
            if (lsu_m1_kind != LM1_IDLE && (dcache.resp_valid || dcache.resp_fault)) begin
                if (lsu_m1_kind == LM1_SQ_STORE) begin
                    sq_head <= sq_head + 4'd1;
                end
                else if (lsu_m1_kind == LM1_MMIO_STORE) begin
                    if (!lsu_m1_killed && !full_flush) begin
                        rob[lsu_m1_rob].done <= 1'b1;
                        if (dcache.resp_fault) begin
                            rob[lsu_m1_rob].fault       <= 1'b1;
                            rob[lsu_m1_rob].fault_cause <= STORE_ACCESS_FAULT[3:0];
                            rob[lsu_m1_rob].fault_mtval <= lsu_m1_addr;
                        end
                    end
                end
                else if (lsu_m1_kind == LM1_LOAD) begin
                    if (!lsu_m1_killed && !full_flush && !(br_mispred && lsu_m1_br_mask[br_mispred_id])) begin
                        lsu_wb_valid       <= 1'b1;
                        lsu_wb_fault       <= dcache.resp_fault;
                        lsu_wb_fault_cause <= LOAD_ACCESS_FAULT;
                        lsu_wb_fault_mtval <= lsu_m1_addr;
                        lsu_wb_rob         <= lsu_m1_rob;
                        lsu_wb_prd         <= lsu_m1_prd;
                        lsu_wb_rd_en       <= lsu_m1_rd_en;
                        lsu_wb_rd_fp       <= lsu_m1_rd_fp;
                        lsu_wb_val         <= format_load_val(dcache.resp_rdata, lsu_m1_size,
                                                              lsu_m1_unsigned, lsu_m1_rd_fp, lsu_m1_fp_double);
                        lsu_wb_br_mask     <= br_resolve_ok
                            ? (lsu_m1_br_mask & ~(4'd1 << br_resolve_id))
                            : lsu_m1_br_mask;
                        if (dcache.resp_fault) begin
                            rob[lsu_m1_rob].done        <= 1'b1;
                            rob[lsu_m1_rob].fault       <= 1'b1;
                            rob[lsu_m1_rob].fault_cause <= LOAD_ACCESS_FAULT[3:0];
                            rob[lsu_m1_rob].fault_mtval <= lsu_m1_addr;
                            lsu_wb_valid                <= 1'b0;
                        end
`ifndef SYNTHESIS
                        else begin
                            rob[lsu_m1_rob].sim_mem_done  <= 1'b1;
                            rob[lsu_m1_rob].sim_mem_addr  <= lsu_m1_addr;
                            rob[lsu_m1_rob].sim_mem_rmask <= 4'hf;
                        end
`endif
                    end
                end
                lsu_m1_kind   <= LM1_IDLE;
                lsu_m1_killed <= 1'b0;
            end
            else if (lsu_m1_kind == LM1_LOAD) begin
                if (full_flush || (br_mispred && lsu_m1_br_mask[br_mispred_id])) begin
                    lsu_m1_killed <= 1'b1;
                end
                else if (br_resolve_ok) begin
                    lsu_m1_br_mask[br_resolve_id] <= 1'b0;
                end
            end

            // Track partial-STLF bounce so SQ drains on the next cycle without putting STLF CAM on req_addr.
            if (lsu_d0_live && lsu_d0.mem_load && stlf_hit_any && !stlf_full_hit && sq_has_committed) begin
                sq_stlf_drain_r <= 1'b1;
            end
            else if (!sq_has_committed || (dc_issue_sq_store && dcache.req_ready)) begin
                sq_stlf_drain_r <= 1'b0;
            end

            // Launch new D-cache M1 op
            if (dc_issue_sq_store && dcache.req_ready) begin
                lsu_m1_kind   <= LM1_SQ_STORE;
                lsu_m1_killed <= 1'b0;
            end
            else if (dc_issue_load && dcache.req_ready) begin
                lsu_m1_kind      <= LM1_LOAD;
                lsu_m1_killed    <= 1'b0;
                lsu_m1_rob       <= lsu_d0.rob_idx;
                lsu_m1_prd       <= lsu_d0.prd;
                lsu_m1_rd_en     <= lsu_d0.rd_en;
                lsu_m1_rd_fp     <= lsu_d0.rd_fp;
                lsu_m1_size      <= lsu_d0.mem_size;
                lsu_m1_unsigned  <= lsu_d0.mem_unsigned;
                lsu_m1_fp_double <= lsu_d0.fp_double;
                lsu_m1_addr      <= lsu_d0.addr;
                lsu_m1_br_mask   <= br_resolve_ok
                    ? (lsu_d0.br_mask & ~(4'd1 << br_resolve_id))
                    : lsu_d0.br_mask;
            end
            else if (dc_issue_mmio_store && dcache.req_ready) begin
                lsu_m1_kind    <= LM1_MMIO_STORE;
                lsu_m1_killed  <= 1'b0;
                lsu_m1_rob     <= lsu_d0.rob_idx;
                lsu_m1_addr    <= lsu_d0.addr;
                lsu_m1_br_mask <= '0;
            end

            // Complete registered STLF M1 stage -> lsu_wb (cannot collide with LM1_LOAD).
            stlf_m1_valid <= 1'b0;
            if (stlf_m1_valid && !full_flush && !(br_mispred && stlf_m1_br_mask[br_mispred_id])) begin
                lsu_wb_valid   <= 1'b1;
                lsu_wb_fault   <= 1'b0;
                lsu_wb_rob     <= stlf_m1_rob;
                lsu_wb_prd     <= stlf_m1_prd;
                lsu_wb_rd_en   <= stlf_m1_rd_en;
                lsu_wb_rd_fp   <= stlf_m1_rd_fp;
                lsu_wb_val     <= format_load_val(stlf_m1_extracted, stlf_m1_size,
                                                  stlf_m1_unsigned, stlf_m1_rd_fp, stlf_m1_fp_double);
                lsu_wb_br_mask <= br_resolve_ok
                    ? (stlf_m1_br_mask & ~(4'd1 << br_resolve_id))
                    : stlf_m1_br_mask;
            end

            // LSU D0 completions: fault, SQ buffer store, STLF hit -> STLF M1
            if (lsu_d0_fault_fire) begin
                rob[lsu_d0.rob_idx].done        <= 1'b1;
                rob[lsu_d0.rob_idx].fault       <= 1'b1;
                rob[lsu_d0.rob_idx].fault_cause <= lsu_d0.mem_store ? STORE_MISALIGNED[3:0] : LOAD_MISALIGNED[3:0];
                rob[lsu_d0.rob_idx].fault_mtval <= lsu_d0.addr;
            end
            else if (lsu_d0_store_buf_fire) begin
                logic [SQ_W-1:0] sidx;
                sidx = lsu_d0.sq_snap[SQ_W-1:0];
                sq[sidx].addr_valid        <= 1'b1;
                sq[sidx].is_buffered       <= 1'b1;
                sq[sidx].addr              <= lsu_d0.addr;
                sq[sidx].wdata             <= lsu_d0.wdata << (6'd8 * {3'd0, lsu_d0.addr[2:0]});
                sq[sidx].mask              <= lsu_d0.bmask;
                sq[sidx].size              <= lsu_d0.mem_size;
                rob[lsu_d0.rob_idx].done        <= 1'b1;
                rob[lsu_d0.rob_idx].sq_buffered <= 1'b1;
            end
            else if (lsu_d0_stlf_fire) begin
                stlf_m1_valid     <= 1'b1;
                stlf_m1_beat      <= stlf_fwd_beat;
                stlf_m1_off       <= lsu_d0.addr[2:0];
                stlf_m1_rob       <= lsu_d0.rob_idx;
                stlf_m1_prd       <= lsu_d0.prd;
                stlf_m1_rd_en     <= lsu_d0.rd_en;
                stlf_m1_rd_fp     <= lsu_d0.rd_fp;
                stlf_m1_size      <= lsu_d0.mem_size;
                stlf_m1_unsigned  <= lsu_d0.mem_unsigned;
                stlf_m1_fp_double <= lsu_d0.fp_double;
                stlf_m1_br_mask   <= br_resolve_ok
                    ? (lsu_d0.br_mask & ~(4'd1 << br_resolve_id))
                    : lsu_d0.br_mask;
            end

            // -----------------------------------------------------------------
            // 4. ALU0/ALU1 WB Registers & ROB Completions
            // -----------------------------------------------------------------
            alu0_wb_valid <= alu0_ex.valid && !(br_mispred && alu0_ex.br_mask[br_mispred_id]) &&
                             alu0_ex.rd_en && (alu0_ex.prd != 6'd0);
            alu0_wb_prd   <= alu0_ex.prd;
            alu0_wb_val   <= (alu0_ex.is_br && !alu0_ex.force_mispred) ? alu0_ex_seq_pc : alu0_res;

            alu1_wb_valid <= alu1_ex.valid && !(br_mispred && alu1_ex.br_mask[br_mispred_id]) &&
                             alu1_ex.rd_en && (alu1_ex.prd != 6'd0);
            alu1_wb_prd   <= alu1_ex.prd;
            alu1_wb_val   <= alu1_res;

            if (alu0_br_exec) begin
                br_res_r <= '{
                    valid:         1'b1,
                    wrong:         alu0_br_wrong,
                    force_mispred: alu0_ex.force_mispred,
                    rob_idx:       alu0_ex.rob_idx,
                    br_id:         alu0_ex.br_id,
                    pc:            alu0_ex.pc,
                    actual_target: alu0_actual_target,
                    actual_taken:  alu0_actual_taken,
                    is_cond:       alu0_ex.is_cond,
                    is_call:       alu0_ex.is_call,
                    is_ret:        alu0_ex.is_ret,
                    is_comp:       alu0_ex.is_comp,
                    pred_ghr:      alu0_ex.pred_ghr,
                    pred_ras_tos:  alu0_ex.pred_ras_tos,
                    ret_pc:        alu0_ex_seq_pc[31:1]
                };
            end
            else begin
                br_res_r.valid <= 1'b0;
            end

            if (alu0_ex_live && !alu0_ex.is_br) begin
                rob[alu0_ex.rob_idx].done     <= 1'b1;
`ifndef SYNTHESIS
                rob[alu0_ex.rob_idx].pc_after <= alu0_ex_seq_pc;
`endif
            end
            if (br_res_r.valid && !full_flush) begin
                rob[br_res_r.rob_idx].done     <= 1'b1;
`ifndef SYNTHESIS
                rob[br_res_r.rob_idx].pc_after <= br_res_r.actual_target;
`endif
            end
            if (alu1_ex.valid && !full_flush && !(br_mispred && alu1_ex.br_mask[br_mispred_id])) begin
                rob[alu1_ex.rob_idx].done     <= 1'b1;
`ifndef SYNTHESIS
                rob[alu1_ex.rob_idx].pc_after <= alu1_ex.pc + (alu1_ex.is_comp ? 32'd2 : 32'd4);
`endif
            end
            if (!full_flush && wb2_valid && !ser_wb_int_v) begin
                rob[wb2_rob].done      <= 1'b1;
                rob[wb2_rob].fflags_we <= wb2_ff_we;
                rob[wb2_rob].fflags    <= wb2_ff;
            end
            if (!full_flush && fp0_valid) begin
                rob[fp0_rob].done      <= 1'b1;
                rob[fp0_rob].fflags_we <= fp0_ff_we;
                rob[fp0_rob].fflags    <= fp0_ff;
            end
            if (take_lsu_int || take_lsu_fp) begin
                rob[lsu_wb_rob].done <= 1'b1;
            end

            // -----------------------------------------------------------------
            // 5. MDU/FPU Pipeline Tag Shift Registers & Skid Buffers
            // -----------------------------------------------------------------
            mul_p1 <= '{valid: mdu_mul_fire, rob_idx: mdu_ex.rob_idx, prd: mdu_ex.prd,
                        rd_en: mdu_ex.rd_en, rd_fp: 1'b0,
                        br_mask: br_resolve_ok ? (mdu_ex.br_mask & ~(4'd1 << br_resolve_id)) : mdu_ex.br_mask};

            clm_p1 <= '{valid: mdu_clm_fire, rob_idx: mdu_ex.rob_idx, prd: mdu_ex.prd,
                        rd_en: mdu_ex.rd_en, rd_fp: 1'b0,
                        br_mask: br_resolve_ok ? (mdu_ex.br_mask & ~(4'd1 << br_resolve_id)) : mdu_ex.br_mask};

            if (kill_div_unit || (div_act.valid && div_done)) begin
                div_act.valid <= 1'b0;
            end
            else if (mdu_div_fire) begin
                div_act <= '{valid: 1'b1, rob_idx: mdu_ex.rob_idx, prd: mdu_ex.prd,
                             rd_en: mdu_ex.rd_en, rd_fp: 1'b0,
                             br_mask: br_resolve_ok ? (mdu_ex.br_mask & ~(4'd1 << br_resolve_id)) : mdu_ex.br_mask};
            end
            else if (br_resolve_ok) begin
                div_act.br_mask[br_resolve_id] <= 1'b0;
            end

            fmisc_p1 <= '{valid: mdu_fpu_fire && (mdu_ex.fpu_op inside {NFPU_FSGNJ, NFPU_FSGNJN, NFPU_FSGNJX, NFPU_FMIN, NFPU_FMAX, NFPU_FEQ, NFPU_FLT, NFPU_FLE, NFPU_FCLASS, NFPU_FMV_X_W, NFPU_FMV_W_X}),
                          rob_idx: mdu_ex.rob_idx, prd: mdu_ex.prd, rd_en: mdu_ex.rd_en, rd_fp: mdu_ex.rd_fp,
                          br_mask: br_resolve_ok ? (mdu_ex.br_mask & ~(4'd1 << br_resolve_id)) : mdu_ex.br_mask};
            fmisc_p2 <= upd_ptag(fmisc_p1, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);

            fcvt_p1 <= '{valid: mdu_fpu_fire && (mdu_ex.fpu_op inside {NFPU_FCVT_W_F, NFPU_FCVT_WU_F, NFPU_FCVT_F_W, NFPU_FCVT_F_WU, NFPU_FCVT_S_D, NFPU_FCVT_D_S}),
                         rob_idx: mdu_ex.rob_idx, prd: mdu_ex.prd, rd_en: mdu_ex.rd_en, rd_fp: mdu_ex.rd_fp,
                         br_mask: br_resolve_ok ? (mdu_ex.br_mask & ~(4'd1 << br_resolve_id)) : mdu_ex.br_mask};
            iq_rr_ptr <= iq_rr_ptr + 3'd1;
            fcvt_p2 <= upd_ptag(fcvt_p1, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            fcvt_p3 <= upd_ptag(fcvt_p2, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            fcvt_p4 <= upd_ptag(fcvt_p3, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);

            ffma_p1 <= '{valid: mdu_fpu_fire && (mdu_ex.fpu_op inside {NFPU_FADD, NFPU_FSUB, NFPU_FMUL, NFPU_FMADD, NFPU_FMSUB, NFPU_FNMSUB, NFPU_FNMADD}),
                         rob_idx: mdu_ex.rob_idx, prd: mdu_ex.prd, rd_en: mdu_ex.rd_en, rd_fp: 1'b1,
                         br_mask: br_resolve_ok ? (mdu_ex.br_mask & ~(4'd1 << br_resolve_id)) : mdu_ex.br_mask};
            ffma_p2 <= upd_ptag(ffma_p1, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            ffma_p3 <= upd_ptag(ffma_p2, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            ffma_p4 <= upd_ptag(ffma_p3, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            ffma_p5 <= upd_ptag(ffma_p4, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            ffma_p6 <= upd_ptag(ffma_p5, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            ffma_p7 <= upd_ptag(ffma_p6, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            ffma_p8 <= upd_ptag(ffma_p7, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);

            if (kill_fds_unit || (fds_act.valid && fpu_ds_v)) begin
                fds_act.valid <= 1'b0;
            end
            else if (mdu_fpu_fire && (mdu_ex.fpu_op inside {NFPU_FDIV, NFPU_FSQRT})) begin
                fds_act <= '{valid: 1'b1, rob_idx: mdu_ex.rob_idx, prd: mdu_ex.prd,
                             rd_en: mdu_ex.rd_en, rd_fp: 1'b1,
                             br_mask: br_resolve_ok ? (mdu_ex.br_mask & ~(4'd1 << br_resolve_id)) : mdu_ex.br_mask};
            end
            else if (br_resolve_ok) begin
                fds_act.br_mask[br_resolve_id] <= 1'b0;
            end

            // Skid buffer captures & drains
            if (mul_done && mul_p1.valid && !full_flush && !(br_mispred && mul_p1.br_mask[br_mispred_id])) begin
                skid_mul <= '{valid: 1'b1, rob_idx: mul_p1.rob_idx, prd: mul_p1.prd, rd_en: mul_p1.rd_en,
                              rd_fp: 1'b0, val: {32'd0, mul_res}, fflags_we: 1'b0, fflags: 5'd0,
                              br_mask: br_resolve_ok ? (mul_p1.br_mask & ~(4'd1 << br_resolve_id)) : mul_p1.br_mask};
            end
            else if (take_mul) begin
                skid_mul.valid <= 1'b0;
            end
            else begin
                skid_mul <= upd_skid(skid_mul, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            end

            if (clmul_done && clm_p1.valid && !full_flush && !(br_mispred && clm_p1.br_mask[br_mispred_id])) begin
                skid_clm <= '{valid: 1'b1, rob_idx: clm_p1.rob_idx, prd: clm_p1.prd, rd_en: clm_p1.rd_en,
                              rd_fp: 1'b0, val: {32'd0, clmul_res}, fflags_we: 1'b0, fflags: 5'd0,
                              br_mask: br_resolve_ok ? (clm_p1.br_mask & ~(4'd1 << br_resolve_id)) : clm_p1.br_mask};
            end
            else if (take_clm) begin
                skid_clm.valid <= 1'b0;
            end
            else begin
                skid_clm <= upd_skid(skid_clm, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            end

            if (div_done && div_act.valid && !kill_div_unit) begin
                skid_div <= '{valid: 1'b1, rob_idx: div_act.rob_idx, prd: div_act.prd, rd_en: div_act.rd_en,
                              rd_fp: 1'b0, val: {32'd0, div_res}, fflags_we: 1'b0, fflags: 5'd0,
                              br_mask: br_resolve_ok ? (div_act.br_mask & ~(4'd1 << br_resolve_id)) : div_act.br_mask};
            end
            else if (take_div) begin
                skid_div.valid <= 1'b0;
            end
            else begin
                skid_div <= upd_skid(skid_div, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            end

            if (fpu_misc_v && fmisc_p2.valid && !full_flush && !(br_mispred && fmisc_p2.br_mask[br_mispred_id])) begin
                skid_fmisc <= '{valid: 1'b1, rob_idx: fmisc_p2.rob_idx, prd: fmisc_p2.prd, rd_en: fmisc_p2.rd_en,
                                rd_fp: fmisc_p2.rd_fp,
                                val: fmisc_p2.rd_fp ? fpu_misc_fp : {32'd0, fpu_misc_int},
                                fflags_we: 1'b1, fflags: fpu_misc_ff,
                                br_mask: br_resolve_ok ? (fmisc_p2.br_mask & ~(4'd1 << br_resolve_id)) : fmisc_p2.br_mask};
            end
            else if (take_fmisc_fp || take_fmisc_int) begin
                skid_fmisc.valid <= 1'b0;
            end
            else begin
                skid_fmisc <= upd_skid(skid_fmisc, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            end

            if (fpu_cvt_v && fcvt_p4.valid && !full_flush && !(br_mispred && fcvt_p4.br_mask[br_mispred_id])) begin
                skid_fcvt <= '{valid: 1'b1, rob_idx: fcvt_p4.rob_idx, prd: fcvt_p4.prd, rd_en: fcvt_p4.rd_en,
                               rd_fp: fcvt_p4.rd_fp,
                               val: fcvt_p4.rd_fp ? fpu_cvt_fp : {32'd0, fpu_cvt_int},
                               fflags_we: 1'b1, fflags: fpu_cvt_ff,
                               br_mask: br_resolve_ok ? (fcvt_p4.br_mask & ~(4'd1 << br_resolve_id)) : fcvt_p4.br_mask};
            end
            else if (take_fcvt_fp || take_fcvt_int) begin
                skid_fcvt.valid <= 1'b0;
            end
            else begin
                skid_fcvt <= upd_skid(skid_fcvt, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            end

            if (fpu_fma_v && ffma_p8.valid && !full_flush && !(br_mispred && ffma_p8.br_mask[br_mispred_id])) begin
                skid_ffma <= '{valid: 1'b1, rob_idx: ffma_p8.rob_idx, prd: ffma_p8.prd, rd_en: ffma_p8.rd_en,
                               rd_fp: 1'b1, val: fpu_fma_fp, fflags_we: 1'b1, fflags: fpu_fma_ff,
                               br_mask: br_resolve_ok ? (ffma_p8.br_mask & ~(4'd1 << br_resolve_id)) : ffma_p8.br_mask};
            end
            else if (take_ffma) begin
                skid_ffma.valid <= 1'b0;
            end
            else begin
                skid_ffma <= upd_skid(skid_ffma, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            end

            if (fpu_ds_v && fds_act.valid && !kill_fds_unit) begin
                skid_fds <= '{valid: 1'b1, rob_idx: fds_act.rob_idx, prd: fds_act.prd, rd_en: fds_act.rd_en,
                              rd_fp: 1'b1, val: fpu_ds_fp, fflags_we: 1'b1, fflags: fpu_ds_ff,
                              br_mask: br_resolve_ok ? (fds_act.br_mask & ~(4'd1 << br_resolve_id)) : fds_act.br_mask};
            end
            else if (take_fds) begin
                skid_fds.valid <= 1'b0;
            end
            else begin
                skid_fds <= upd_skid(skid_fds, full_flush, br_mispred, br_mispred_id, br_resolve_ok, br_resolve_id);
            end

            // -----------------------------------------------------------------
            // 6. Issue Queue Selection -> RF Registers -> EX Registers + Wakeup Updates
            // -----------------------------------------------------------------
            // Stage RF -> EX: latch PRF read values (+ ALU WB bypass) into EX operand FFs
            if (alu0_rf.valid && !full_flush && !(br_mispred && alu0_rf.br_mask[br_mispred_id])) begin
                alu0_ex       <= alu0_rf;
                alu0_ex.valid <= 1'b1;
                alu0_op1_r    <= alu_wb_byp(alu0_rf.prs1, int_prf_val[0]);
                alu0_op2_r    <= alu_wb_byp(alu0_rf.prs2, int_prf_val[1]);
                if (br_resolve_ok) begin
                    alu0_ex.br_mask[br_resolve_id] <= 1'b0;
                end
            end
            else begin
                alu0_ex.valid <= 1'b0;
            end

            if (alu1_rf.valid && !full_flush && !(br_mispred && alu1_rf.br_mask[br_mispred_id])) begin
                alu1_ex       <= alu1_rf;
                alu1_ex.valid <= 1'b1;
                alu1_op1_r    <= alu_wb_byp(alu1_rf.prs1, int_prf_val[2]);
                alu1_op2_r    <= alu_wb_byp(alu1_rf.prs2, int_prf_val[3]);
                if (br_resolve_ok) begin
                    alu1_ex.br_mask[br_resolve_id] <= 1'b0;
                end
            end
            else begin
                alu1_ex.valid <= 1'b0;
            end

            if (mdu_rf.valid && !full_flush && !(br_mispred && mdu_rf.br_mask[br_mispred_id])) begin
                mdu_ex       <= mdu_rf;
                mdu_ex.valid <= 1'b1;
                mdu_int1_r   <= alu_wb_byp(mdu_rf.prs1, int_prf_val[4]);
                mdu_int2_r   <= alu_wb_byp(mdu_rf.prs2, int_prf_val[5]);
                mdu_fp1_r    <= fp_prf_val[0];
                mdu_fp2_r    <= fp_prf_val[1];
                mdu_fp3_r    <= fp_prf_val[2];
                if (br_resolve_ok) begin
                    mdu_ex.br_mask[br_resolve_id] <= 1'b0;
                end
            end
            else begin
                mdu_ex.valid <= 1'b0;
            end

            // Stage IS -> RF: advance newly selected ALU0, ALU1, MDU ops into RF stage
            if (alu0_sel_v && !full_flush && !(br_mispred && alu_iq[alu0_sel_idx].br_mask[br_mispred_id])) begin
                alu0_rf       <= alu_iq[alu0_sel_idx];
                alu0_rf.valid <= 1'b1;
                if (br_resolve_ok) begin
                    alu0_rf.br_mask[br_resolve_id] <= 1'b0;
                end
            end
            else begin
                alu0_rf.valid <= 1'b0;
            end

            if (alu1_sel_v && !full_flush && !(br_mispred && alu_iq[alu1_sel_idx].br_mask[br_mispred_id])) begin
                alu1_rf       <= alu_iq[alu1_sel_idx];
                alu1_rf.valid <= 1'b1;
                if (br_resolve_ok) begin
                    alu1_rf.br_mask[br_resolve_id] <= 1'b0;
                end
            end
            else begin
                alu1_rf.valid <= 1'b0;
            end

            if (mdu_sel_v && !full_flush && !(br_mispred && mdu_iq[mdu_sel_idx].br_mask[br_mispred_id])) begin
                mdu_rf       <= mdu_iq[mdu_sel_idx];
                mdu_rf.valid <= 1'b1;
                if (br_resolve_ok) begin
                    mdu_rf.br_mask[br_resolve_id] <= 1'b0;
                end
            end
            else begin
                mdu_rf.valid <= 1'b0;
            end

            // Non-stalling 3-Stage LSU Pipeline Advance: lsu_iq -> lsu_rf -> lsu_ag -> lsu_d0.
            // Any non-firing op in lsu_d0 stays in lsu_iq and re-issues, eliminating STLF/D-cache
            // backpressure into lsu_ag and lsu_rf.
            if (full_flush) begin
                lsu_d0.valid <= 1'b0;
                lsu_ag.valid <= 1'b0;
                lsu_rf.valid <= 1'b0;
            end
            else begin
                // lsu_ag -> lsu_d0
                if (lsu_ag_live) begin
                    lsu_d0 <= '{
                        valid:        1'b1,
                        iq_idx:       lsu_ag_iq_idx,
                        rob_idx:      lsu_ag.rob_idx,
                        br_mask:      br_resolve_ok ? (lsu_ag.br_mask & ~(4'd1 << br_resolve_id)) : lsu_ag.br_mask,
                        sq_snap:      lsu_ag.sq_snap,
                        mem_load:     lsu_ag.mem_load,
                        mem_store:    lsu_ag.mem_store,
                        mem_size:     lsu_ag.mem_size,
                        mem_unsigned: lsu_ag.mem_unsigned,
                        fp_double:    lsu_ag.fp_double,
                        rd_en:        lsu_ag.rd_en,
                        rd_fp:        lsu_ag.rd_fp,
                        prd:          lsu_ag.prd,
                        addr:         lsu_ag_addr,
                        wdata:        lsu_ag_wdata,
                        bmask:        lsu_ag_bmask,
                        in_ram:       lsu_ag_in_ram,
                        misaligned:   lsu_ag_misaligned
                    };
                end
                else begin
                    lsu_d0.valid <= 1'b0;
                end

                // lsu_rf -> lsu_ag
                if (lsu_rf_live) begin
                    lsu_ag        <= lsu_rf;
                    lsu_ag.valid  <= 1'b1;
                    lsu_ag_iq_idx <= lsu_rf_iq_idx;
                    lsu_int1_r    <= alu_wb_byp(lsu_rf.prs1, int_prf_val[6]);
                    lsu_int2_r    <= alu_wb_byp(lsu_rf.prs2, int_prf_val[7]);
                    lsu_fp2_r     <= fp_prf_val[3];
                    if (br_resolve_ok) begin
                        lsu_ag.br_mask[br_resolve_id] <= 1'b0;
                    end
                end
                else begin
                    lsu_ag.valid <= 1'b0;
                end

                // lsu_iq -> lsu_rf
                if (lsu_sel_v && !(br_mispred && lsu_iq[lsu_sel_idx].br_mask[br_mispred_id])) begin
                    lsu_rf        <= lsu_iq[lsu_sel_idx];
                    lsu_rf.valid  <= 1'b1;
                    lsu_rf_iq_idx <= lsu_sel_idx;
                    if (br_resolve_ok) begin
                        lsu_rf.br_mask[br_resolve_id] <= 1'b0;
                    end
                end
                else begin
                    lsu_rf.valid <= 1'b0;
                end
            end

            // Update existing IQ entries (6-bus tag wakeup, dequeue selected, squash)
            for (int i = 0; i < ALU_IQ_SIZE; i++) begin
                if (full_flush || (alu0_sel_v && 3'(i) == alu0_sel_idx) ||
                    (alu1_sel_v && 3'(i) == alu1_sel_idx) ||
                    (br_mispred && alu_iq[i].valid && alu_iq[i].br_mask[br_mispred_id])) begin
                    alu_iq[i].valid <= 1'b0;
                end
                else if (alu_iq[i].valid) begin
                    if (br_resolve_ok) begin
                        alu_iq[i].br_mask[br_resolve_id] <= 1'b0;
                    end
                    if (int_tag_wake(alu_iq[i].prs1)) begin
                        alu_iq[i].rs1_rdy <= 1'b1;
                    end
                    if (int_tag_wake(alu_iq[i].prs2)) begin
                        alu_iq[i].rs2_rdy <= 1'b1;
                    end
                end
            end

            for (int i = 0; i < MDU_IQ_SIZE; i++) begin
                if (full_flush || (mdu_sel_v && 3'(i) == mdu_sel_idx) ||
                    (br_mispred && mdu_iq[i].valid && mdu_iq[i].br_mask[br_mispred_id])) begin
                    mdu_iq[i].valid <= 1'b0;
                end
                else if (mdu_iq[i].valid) begin
                    if (br_resolve_ok) begin
                        mdu_iq[i].br_mask[br_resolve_id] <= 1'b0;
                    end
                    if (mdu_iq[i].rs1_fp ? fp_tag_wake(mdu_iq[i].prs1) : int_tag_wake(mdu_iq[i].prs1)) begin
                        mdu_iq[i].rs1_rdy <= 1'b1;
                    end
                    if (mdu_iq[i].rs2_fp ? fp_tag_wake(mdu_iq[i].prs2) : int_tag_wake(mdu_iq[i].prs2)) begin
                        mdu_iq[i].rs2_rdy <= 1'b1;
                    end
                    if (fp_tag_wake(mdu_iq[i].prs3)) begin
                        mdu_iq[i].rs3_rdy <= 1'b1;
                    end
                end
            end

            for (int i = 0; i < LSU_IQ_SIZE; i++) begin
                // Update wakeup/br_mask/need_head independently of lsu_d0_fire so STLF CAM
                // never drives rs1_rdy / rs2_rdy D inputs.
                if (lsu_iq[i].valid) begin
                    if (lsu_d0_need_head_bounce && 3'(i) == lsu_d0.iq_idx) begin
                        lsu_iq[i].need_head <= 1'b1;
                    end
                    if (br_resolve_ok) begin
                        lsu_iq[i].br_mask[br_resolve_id] <= 1'b0;
                    end
                    if (int_tag_wake(lsu_iq[i].prs1)) begin
                        lsu_iq[i].rs1_rdy <= 1'b1;
                    end
                    if (lsu_iq[i].rs2_fp ? fp_tag_wake(lsu_iq[i].prs2) : int_tag_wake(lsu_iq[i].prs2)) begin
                        lsu_iq[i].rs2_rdy <= 1'b1;
                    end
                end
                if (full_flush || (lsu_d0_live && lsu_d0_fire && 3'(i) == lsu_d0.iq_idx) ||
                    (br_mispred && lsu_iq[i].valid && lsu_iq[i].br_mask[br_mispred_id])) begin
                    lsu_iq[i].valid <= 1'b0;
                end
            end

            // -----------------------------------------------------------------
            // 7. Serialized ROB-Head FSM
            // -----------------------------------------------------------------
            if (ser_finish_ok) begin
                rob[ser_rob_idx].done <= 1'b1;
                ser_active            <= 1'b0;
            end
            else if (ser_finish_fault) begin
                rob[ser_rob_idx].done        <= 1'b1;
                rob[ser_rob_idx].fault       <= 1'b1;
                rob[ser_rob_idx].fault_cause <= ser_finish_cause[3:0];
                rob[ser_rob_idx].fault_mtval <= ser_finish_mtval;
                ser_active                   <= 1'b0;
            end

            if (ser_csr_commit_we) begin
                ser_csr_wrote <= 1'b1;
            end
            else if (commit0 || full_flush) begin
                ser_csr_wrote <= 1'b0;
            end

            case (ser_state)
                SER_IDLE: begin
                    // Serial op enters SER_READ when dispatched (see Dispatch section below).
                end

                SER_READ: begin
                    ser_rs1_val <= alu_wb_byp(ser_prs1, int_prf_val[6]);
                    ser_rs2_val <= alu_wb_byp(ser_prs2, int_prf_val[7]);
                    ser_state   <= SER_EXEC;
                end

                SER_EXEC: begin
                    if (ser_finish_ok || ser_finish_fault) begin
                        if (ser_commit_wfi) begin
                            wfi_resume_pc          <= rob[ser_rob_idx].pc + (rob[ser_rob_idx].is_comp ? 32'd2 : 32'd4);
                            rob[ser_rob_idx].valid <= 1'b0;
                            rob_head               <= rob_head + 6'd1;
                            ser_state              <= SER_WFI_SLEEP;
                        end
                        else begin
                            ser_state <= SER_IDLE;
                        end
                    end
                    else if (ser_active && !ser_fault_r) begin
                        if (ser_uop.fu == FU_SYSTEM && ser_uop.sys_op == NSYS_FENCE) begin
                            if (ser_fence_rw) begin
                                ser_state <= SER_FENCE_CLEAN;
                            end
                            else begin
                                ser_state <= SER_FENCE_SQ;
                            end
                        end
                        else if (ser_uop.fu == FU_SYSTEM && ser_uop.sys_op == NSYS_FENCE_I) begin
                            ser_state <= SER_FENCEI_CLEAN;
                        end
                        else if (ser_uop.fu == FU_LSU && ser_uop.amo_op == NAMO_LR) begin
                            ser_state <= SER_LR_REQ;
                        end
                        else if (ser_uop.fu == FU_LSU && ser_uop.amo_op == NAMO_SC && (!res_valid || !res_match)) begin
                            // Failed SC.W retires via registered SER_WB so res_addr never drives int_ready.
                            ser_amo_old <= 32'd1;
                            ser_state   <= SER_WB;
                        end
                        else if (ser_uop.fu == FU_LSU && ser_uop.amo_op != NAMO_NONE) begin
                            ser_state <= SER_AMO_LOCK;
                        end
                    end
                end

                SER_LR_REQ: begin
                    if (dcache.req_ready) begin
                        ser_state <= SER_LR_WAIT;
                    end
                end

                SER_FENCE_SQ: begin
                    if (dcache.drain_sq_done) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_FENCE_CLEAN: begin
                    if (dcache.clean_done) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_FENCEI_CLEAN: begin
                    if (dcache.clean_done) begin
                        ser_state <= SER_FENCEI_INV;
                    end
                end

                SER_FENCEI_INV: begin
                    if (icache.invalidate_done) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_WFI_SLEEP: begin
                    if (wfi_sim_stop && rob_empty && sq_empty) begin
                        ser_state <= SER_HALT_FLUSH;
                    end
                    else if (take_irq_wake || wfi_wake_norm) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_HALT_FLUSH: begin
                    // Terminal simulation halt state
                end

                SER_LR_WAIT: begin
                    if (dcache.resp_valid) begin
                        ser_amo_old <= dcache.resp_rdata[31:0];
                        ser_state   <= SER_WB;
                    end
                    else if (dcache.resp_fault) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_AMO_LOCK: begin
                    if (!dcache.lock_wait) begin
                        if (ser_uop.amo_op == NAMO_SC) begin
                            if (!res_match) begin
                                ser_amo_old <= 32'd1;
                                ser_state   <= SER_WB;
                            end
                            else if (dcache.req_ready) begin
                                ser_state <= SER_AMO_WWAIT;
                            end
                        end
                        else if (dcache.req_ready) begin
                            ser_state <= SER_AMO_READ;
                        end
                    end
                end

                SER_AMO_READ: begin
                    if (dcache.resp_valid) begin
                        ser_amo_old <= dcache.resp_rdata[31:0];
                        ser_state   <= SER_AMO_COMP;
                    end
                    else if (dcache.resp_fault) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_AMO_COMP: begin
                    ser_amo_new <= ser_amo_live_w;
                    ser_state   <= SER_AMO_WREQ;
                end

                SER_AMO_WREQ: begin
                    if (dcache.req_ready) begin
                        ser_state <= SER_AMO_WWAIT;
                    end
                end

                SER_AMO_WWAIT: begin
                    if (dcache.resp_valid) begin
                        if (ser_uop.amo_op == NAMO_SC) begin
                            ser_amo_old <= 32'd0;
                        end
                        ser_state <= SER_WB;
                    end
                    else if (dcache.resp_fault) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_WB: begin
                    ser_state <= SER_IDLE;
                end

                default: begin
                    ser_state <= SER_IDLE;
                end
            endcase

            // -----------------------------------------------------------------
            // 8. 2-Wide ROB Commit (updates RRAT, Free Lists, SQ commit ptr)
            // -----------------------------------------------------------------
            if (commit0) begin
                logic [FL_W:0] n_ifl_ch, n_ifl_tl;
                logic [FL_W:0] n_ffl_ch, n_ffl_tl;
                logic [SQ_W:0] n_sq_c;

                n_ifl_ch = int_fl_commit_head;
                n_ifl_tl = int_fl_tail;
                n_ffl_ch = fp_fl_commit_head;
                n_ffl_tl = fp_fl_tail;
                n_sq_c   = sq_commit;

                rob[rhead0].valid <= 1'b0;
                if (h0.rd_en && !h0.rd_fp && h0.arch_rd != 5'd0) begin
                    int_rrat[h0.arch_rd]     <= h0.prd;
                    int_fl[n_ifl_tl[FL_W-1:0]] <= h0.old_prd;
                    n_ifl_ch = n_ifl_ch + 6'd1;
                    n_ifl_tl = n_ifl_tl + 6'd1;
                end
                else if (h0.rd_en && h0.rd_fp) begin
                    fp_rrat[h0.arch_rd]      <= h0.prd;
                    fp_fl[n_ffl_tl[FL_W-1:0]] <= h0.old_prd;
                    n_ffl_ch = n_ffl_ch + 6'd1;
                    n_ffl_tl = n_ffl_tl + 6'd1;
                end
                if (h0.is_store) begin
                    if (h0.sq_buffered) begin
                        n_sq_c = n_sq_c + 4'd1;
                    end
                    else begin
                        // Uncached/MMIO store already completed directly on D-cache; release its SQ slot!
                        sq_head <= sq_head + 4'd1;
                        n_sq_c   = n_sq_c + 4'd1;
                    end
                end

                if (commit1) begin
                    rob[rhead1].valid <= 1'b0;
                    if (h1.rd_en && !h1.rd_fp && h1.arch_rd != 5'd0) begin
                        int_rrat[h1.arch_rd]       <= h1.prd;
                        int_fl[n_ifl_tl[FL_W-1:0]] <= h1.old_prd;
                        n_ifl_ch = n_ifl_ch + 6'd1;
                        n_ifl_tl = n_ifl_tl + 6'd1;
                    end
                    else if (h1.rd_en && h1.rd_fp) begin
                        fp_rrat[h1.arch_rd]        <= h1.prd;
                        fp_fl[n_ffl_tl[FL_W-1:0]]  <= h1.old_prd;
                        n_ffl_ch = n_ffl_ch + 6'd1;
                        n_ffl_tl = n_ffl_tl + 6'd1;
                    end
                    if (h1.is_store) begin
                        n_sq_c = n_sq_c + 4'd1;
                    end
                end

                int_fl_commit_head <= n_ifl_ch;
                int_fl_tail        <= n_ifl_tl;
                fp_fl_commit_head  <= n_ffl_ch;
                fp_fl_tail         <= n_ffl_tl;
                sq_commit          <= n_sq_c;
                rob_head           <= rob_head + (commit1 ? 6'd2 : 6'd1);
            end

            // -----------------------------------------------------------------
            // 9. Recovery (Full Flush OR Branch Mispredict) vs 2-Wide Dispatch
            // -----------------------------------------------------------------
            if (br_resolve_ok) begin
                chk_valid[br_resolve_id] <= 1'b0;
                for (int c = 0; c < NUM_CHK; c++) begin
                    chk_older_mask[c][br_resolve_id] <= 1'b0;
                end
                for (int i = 0; i < ROB_SIZE; i++) begin
                    rob[i].br_mask[br_resolve_id] <= 1'b0;
                end
            end

            if (full_flush) begin
                // Restore Frontend RAT and Free List heads from committed state (including any same-cycle commit0!).
                logic [FL_W:0] flush_ifl_ch, flush_ffl_ch;
                logic [SQ_W:0] flush_sq_c;
                flush_ifl_ch = int_fl_commit_head;
                flush_ffl_ch = fp_fl_commit_head;
                flush_sq_c   = sq_commit;

                for (int r = 0; r < 32; r++) begin
                    int_rat[r] <= int_rrat[r];
                    fp_rat[r]  <= fp_rrat[r];
                end
                if (commit0) begin
                    if (h0.rd_en && !h0.rd_fp && h0.arch_rd != 5'd0) begin
                        int_rat[h0.arch_rd] <= h0.prd;
                        flush_ifl_ch = flush_ifl_ch + 6'd1;
                    end
                    else if (h0.rd_en && h0.rd_fp) begin
                        fp_rat[h0.arch_rd] <= h0.prd;
                        flush_ffl_ch = flush_ffl_ch + 6'd1;
                    end
                    if (h0.is_store) begin
                        flush_sq_c = flush_sq_c + 4'd1;
                    end
                end
                int_fl_head <= flush_ifl_ch;
                fp_fl_head  <= flush_ffl_ch;
                int_ready   <= '1;
                fp_ready    <= '1;
                chk_valid   <= '0;
                rob_head    <= '0;
                rob_tail    <= '0;
                sq_tail     <= flush_sq_c;
                ser_active  <= 1'b0;
                for (int i = 0; i < ROB_SIZE; i++) begin
                    rob[i].valid <= 1'b0;
                end
            end
            else if (br_mispred) begin
                // 1-cycle Branch Checkpoint restore!
                for (int r = 0; r < 32; r++) begin
                    int_rat[r] <= chk_int_rat[br_mispred_id][r];
                    fp_rat[r]  <= chk_fp_rat[br_mispred_id][r];
                end
                int_fl_head <= chk_int_fl_hd[br_mispred_id];
                fp_fl_head  <= chk_fp_fl_hd[br_mispred_id];
                sq_tail     <= chk_sq_tail[br_mispred_id];
                rob_tail    <= chk_rob_tail[br_mispred_id];
                chk_valid   <= chk_older_mask[br_mispred_id];
                for (int i = 0; i < ROB_SIZE; i++) begin
                    if (rob[i].valid && rob[i].br_mask[br_mispred_id]) begin
                        rob[i].valid <= 1'b0;
                    end
                end
            end
            else if (disp0_ok) begin
                // 2-wide Dispatch into ROB, RAT, Free Lists, SQ, Checkpoints, and IQs!
                logic [NUM_CHK-1:0] mask0, mask1;
                logic [FL_W:0]      ifl_after0, ffl_after0;
                logic [SQ_W:0]      sq_after0;
                logic [ROB_W:0]     rob_after0;

                mask0      = eff_chk_mask;
                mask1      = s0_is_br ? (eff_chk_mask | (4'd1 << chk_free_idx)) : eff_chk_mask;
                ifl_after0 = int_fl_head + (s0_need_int_rd ? 6'd1 : 6'd0);
                ffl_after0 = fp_fl_head  + (s0_need_fp_rd  ? 6'd1 : 6'd0);
                sq_after0  = sq_tail     + (s0_is_store    ? 4'd1 : 4'd0);
                rob_after0 = rob_tail    + 6'd1;

                // Slot 0 ROB entry
                rob[d0_rob_idx]             <= '0;
                rob[d0_rob_idx].valid       <= 1'b1;
                rob[d0_rob_idx].done        <= 1'b0;
                rob[d0_rob_idx].pc          <= id0_r.pc;
                rob[d0_rob_idx].is_comp     <= id0_r.is_comp;
`ifndef SYNTHESIS
                rob[d0_rob_idx].pc_after    <= id0_r.seq_pc;
                rob[d0_rob_idx].raw_instr   <= id0_r.raw_instr;
`endif
                rob[d0_rob_idx].rd_en       <= s0_need_int_rd || s0_need_fp_rd;
                rob[d0_rob_idx].rd_fp       <= s0_need_fp_rd;
                rob[d0_rob_idx].arch_rd     <= id0_r.uop.rd;
                rob[d0_rob_idx].prd         <= d0_prd;
                rob[d0_rob_idx].old_prd     <= d0_old_prd;
                rob[d0_rob_idx].is_store    <= s0_is_store;
                rob[d0_rob_idx].is_serial   <= s0_serial;
                rob[d0_rob_idx].sq_idx      <= d0_sq_snap[SQ_W-1:0];
                rob[d0_rob_idx].sq_buffered <= 1'b0;
                rob[d0_rob_idx].br_mask     <= mask0;

                if (id0_r.fault) begin
                    rob[d0_rob_idx].fault       <= 1'b1;
                    rob[d0_rob_idx].fault_cause <= INSTRUCTION_ACCESS_FAULT[3:0];
                    rob[d0_rob_idx].fault_mtval <= id0_r.fault_mtval;
                end
                else if (id0_r.uop.illegal) begin
                    rob[d0_rob_idx].fault       <= 1'b1;
                    rob[d0_rob_idx].fault_cause <= ILLEGAL_INSTRUCTION[3:0];
                    rob[d0_rob_idx].fault_mtval <= id0_r.raw_instr;
                end
                else if (id0_r.uop.fu == FU_SYSTEM && id0_r.uop.sys_op == NSYS_ECALL) begin
                    rob[d0_rob_idx].fault       <= 1'b1;
                    rob[d0_rob_idx].fault_cause <= ENVIRONMENT_CALL[3:0];
                    rob[d0_rob_idx].fault_mtval <= 32'd0;
                end
                else if (id0_r.uop.fu == FU_SYSTEM && id0_r.uop.sys_op == NSYS_EBREAK) begin
                    rob[d0_rob_idx].fault       <= 1'b1;
                    rob[d0_rob_idx].fault_cause <= BREAKPOINT[3:0];
                    rob[d0_rob_idx].fault_mtval <= 32'd0;
                end

                // Slot 0 RAT + Ready clear + SQ allocation
                if (s0_need_int_rd) begin
                    int_rat[id0_r.uop.rd] <= d0_prd;
                    int_ready[d0_prd]     <= 1'b0;
                end
                if (s0_need_fp_rd) begin
                    fp_rat[id0_r.uop.rd] <= d0_prd;
                    fp_ready[d0_prd]     <= 1'b0;
                end
                if (s0_is_store) begin
                    sq[d0_sq_snap[SQ_W-1:0]].addr_valid  <= 1'b0;
                    sq[d0_sq_snap[SQ_W-1:0]].is_buffered <= 1'b0;
                end

                // Slot 0 Branch Checkpoint (captures post-Slot-0 state!)
                if (s0_is_br) begin
                    chk_valid[chk_free_idx]      <= 1'b1;
                    chk_older_mask[chk_free_idx] <= eff_chk_mask;
                    chk_int_fl_hd[chk_free_idx]  <= ifl_after0;
                    chk_fp_fl_hd[chk_free_idx]   <= ffl_after0;
                    chk_sq_tail[chk_free_idx]    <= sq_after0;
                    chk_rob_tail[chk_free_idx]   <= rob_after0;
                    for (int r = 0; r < 32; r++) begin
                        chk_int_rat[chk_free_idx][r] <= (s0_need_int_rd && id0_r.uop.rd == 5'(r)) ? d0_prd : int_rat[r];
                        chk_fp_rat[chk_free_idx][r]  <= (s0_need_fp_rd  && id0_r.uop.rd == 5'(r)) ? d0_prd : fp_rat[r];
                    end
                end

                // Slot 0 Target Dispatch
                if (s0_serial) begin
                    ser_active   <= 1'b1;
                    ser_state    <= SER_READ;
                    ser_uop      <= id0_r.uop;
                    ser_prs1     <= d0_prs1;
                    ser_prs2     <= d0_prs2;
                    ser_prd      <= d0_prd;
                    ser_rob_idx  <= d0_rob_idx;
                    ser_fence_rw <= id0_r.raw_instr[26];
                    ser_fault_r  <= id0_r.fault || id0_r.uop.illegal ||
                                    (id0_r.uop.fu == FU_SYSTEM &&
                                     (id0_r.uop.sys_op == NSYS_ECALL || id0_r.uop.sys_op == NSYS_EBREAK));
                end
                else if (s0_to_alu) begin
                    alu_iq[alu_free0_idx] <= '{
                        valid: 1'b1, rob_idx: d0_rob_idx, br_mask: mask0, br_id: chk_free_idx,
                        is_br: s0_is_br, force_mispred: s0_phantom,
                        pc: id0_r.pc, is_comp: id0_r.is_comp,
                        pred_taken: id0_r.pred_taken, pred_target: id0_r.pred_target,
                        pred_ghr: id0_r.pred_ghr, pred_ras_tos: id0_r.pred_ras_tos,
                        is_cond: (id0_r.uop.fu == FU_BRANCH) && (id0_r.uop.br_op inside {BR_BEQ, BR_BNE, BR_BLT, BR_BGE, BR_BLTU, BR_BGEU}),
                        is_call: (id0_r.uop.fu == FU_BRANCH) && (id0_r.uop.br_op inside {BR_JAL, BR_JALR}) && (id0_r.uop.rd == 5'd1 || id0_r.uop.rd == 5'd5),
                        is_ret:  (id0_r.uop.fu == FU_BRANCH) && (id0_r.uop.br_op == BR_JALR) && (id0_r.uop.rs1 == 5'd1 || id0_r.uop.rs1 == 5'd5) && (id0_r.uop.rd != id0_r.uop.rs1),
                        alu_op: id0_r.uop.alu_op, br_op: id0_r.uop.br_op,
                        use_pc: id0_r.uop.use_pc, use_imm: id0_r.uop.use_imm, imm: id0_r.uop.imm,
                        rs1_en: id0_r.uop.rs1_en, prs1: d0_prs1,
                        rs1_rdy: !id0_r.uop.rs1_en || int_disp_rdy(d0_prs1),
                        rs2_en: id0_r.uop.rs2_en, prs2: d0_prs2,
                        rs2_rdy: !id0_r.uop.rs2_en || int_disp_rdy(d0_prs2),
                        rd_en: s0_need_int_rd, prd: d0_prd
                    };
                end
                else if (s0_to_mdu) begin
                    mdu_iq[mdu_free0_idx] <= '{
                        valid: 1'b1, rob_idx: d0_rob_idx, br_mask: mask0,
                        fu: id0_r.uop.fu, mul_op: id0_r.uop.mul_op, clmul_op: id0_r.uop.clmul_op,
                        div_op: id0_r.uop.div_op, fpu_op: id0_r.uop.fpu_op,
                        fp_double: id0_r.uop.fp_double, fp_rm: id0_r.uop.fp_rm,
                        rs1_en: id0_r.uop.rs1_en, rs1_fp: id0_r.uop.rs1_fp, prs1: d0_prs1,
                        rs1_rdy: !id0_r.uop.rs1_en || (id0_r.uop.rs1_fp ? fp_disp_rdy(d0_prs1) : int_disp_rdy(d0_prs1)),
                        rs2_en: id0_r.uop.rs2_en, rs2_fp: id0_r.uop.rs2_fp, prs2: d0_prs2,
                        rs2_rdy: !id0_r.uop.rs2_en || (id0_r.uop.rs2_fp ? fp_disp_rdy(d0_prs2) : int_disp_rdy(d0_prs2)),
                        rs3_en: id0_r.uop.rs3_en, prs3: d0_prs3,
                        rs3_rdy: !id0_r.uop.rs3_en || fp_disp_rdy(d0_prs3),
                        rd_en: s0_need_int_rd || s0_need_fp_rd, rd_fp: s0_need_fp_rd, prd: d0_prd
                    };
                end
                else if (s0_to_lsu) begin
                    lsu_iq[lsu_free0_idx] <= '{
                        valid: 1'b1, need_head: 1'b0, rob_idx: d0_rob_idx, br_mask: mask0, sq_snap: d0_sq_snap,
                        mem_load: id0_r.uop.mem_load, mem_store: id0_r.uop.mem_store,
                        mem_size: id0_r.uop.mem_size, mem_unsigned: id0_r.uop.mem_unsigned,
                        fp_double: id0_r.uop.fp_double, imm: id0_r.uop.imm,
                        rs1_en: id0_r.uop.rs1_en, prs1: d0_prs1,
                        rs1_rdy: !id0_r.uop.rs1_en || int_disp_rdy(d0_prs1),
                        rs2_en: id0_r.uop.rs2_en, rs2_fp: id0_r.uop.rs2_fp, prs2: d0_prs2,
                        rs2_rdy: !id0_r.uop.rs2_en || (id0_r.uop.rs2_fp ? fp_disp_rdy(d0_prs2) : int_disp_rdy(d0_prs2)),
                        rd_en: s0_need_int_rd || s0_need_fp_rd, rd_fp: s0_need_fp_rd, prd: d0_prd
                    };
                end

                // Slot 1 Dual-Dispatch
                if (disp1_ok) begin
                    logic [FL_W:0]  ifl_after1, ffl_after1;
                    logic [SQ_W:0]  sq_after1;
                    logic [ROB_W:0] rob_after1;
                    logic [2:0]     s1_alu_idx;
                    logic [2:0]     s1_mdu_idx;
                    logic [2:0]     s1_lsu_idx;
                    logic           d1_r1_from_s0, d1_r2_from_s0, d1_r3_from_s0;

                    ifl_after1    = ifl_after0 + (s1_need_int_rd ? 6'd1 : 6'd0);
                    ffl_after1    = ffl_after0 + (s1_need_fp_rd  ? 6'd1 : 6'd0);
                    sq_after1     = sq_after0  + (s1_is_store    ? 4'd1 : 4'd0);
                    rob_after1    = rob_after0 + 6'd1;
                    s1_alu_idx    = s0_to_alu ? alu_free1_idx : alu_free0_idx;
                    s1_mdu_idx    = s0_to_mdu ? mdu_free1_idx : mdu_free0_idx;
                    s1_lsu_idx    = s0_to_lsu ? lsu_free1_idx : lsu_free0_idx;
                    d1_r1_from_s0 = id1_r.uop.rs1_fp ? (s0_need_fp_rd  && id0_r.uop.rd == id1_r.uop.rs1)
                                                     : (s0_need_int_rd && id0_r.uop.rd == id1_r.uop.rs1);
                    d1_r2_from_s0 = id1_r.uop.rs2_fp ? (s0_need_fp_rd  && id0_r.uop.rd == id1_r.uop.rs2)
                                                     : (s0_need_int_rd && id0_r.uop.rd == id1_r.uop.rs2);
                    d1_r3_from_s0 = s0_need_fp_rd && (id0_r.uop.rd == id1_r.uop.rs3);

                    rob[d1_rob_idx]             <= '0;
                    rob[d1_rob_idx].valid       <= 1'b1;
                    rob[d1_rob_idx].done        <= 1'b0;
                    rob[d1_rob_idx].pc          <= id1_r.pc;
                    rob[d1_rob_idx].is_comp     <= id1_r.is_comp;
`ifndef SYNTHESIS
                    rob[d1_rob_idx].pc_after    <= id1_r.seq_pc;
                    rob[d1_rob_idx].raw_instr   <= id1_r.raw_instr;
`endif
                    rob[d1_rob_idx].rd_en       <= s1_need_int_rd || s1_need_fp_rd;
                    rob[d1_rob_idx].rd_fp       <= s1_need_fp_rd;
                    rob[d1_rob_idx].arch_rd     <= id1_r.uop.rd;
                    rob[d1_rob_idx].prd         <= d1_prd;
                    rob[d1_rob_idx].old_prd     <= d1_old_prd;
                    rob[d1_rob_idx].is_store    <= s1_is_store;
                    rob[d1_rob_idx].is_serial   <= 1'b0;
                    rob[d1_rob_idx].sq_idx      <= d1_sq_snap[SQ_W-1:0];
                    rob[d1_rob_idx].sq_buffered <= 1'b0;
                    rob[d1_rob_idx].br_mask     <= mask1;

                    if (s1_need_int_rd) begin
                        int_rat[id1_r.uop.rd] <= d1_prd;
                        int_ready[d1_prd]     <= 1'b0;
                    end
                    if (s1_need_fp_rd) begin
                        fp_rat[id1_r.uop.rd] <= d1_prd;
                        fp_ready[d1_prd]     <= 1'b0;
                    end
                    if (s1_is_store) begin
                        sq[d1_sq_snap[SQ_W-1:0]].addr_valid  <= 1'b0;
                        sq[d1_sq_snap[SQ_W-1:0]].is_buffered <= 1'b0;
                    end

                    if (s1_is_br) begin
                        chk_valid[chk_free_idx]      <= 1'b1;
                        chk_older_mask[chk_free_idx] <= mask1;
                        chk_int_fl_hd[chk_free_idx]  <= ifl_after1;
                        chk_fp_fl_hd[chk_free_idx]   <= ffl_after1;
                        chk_sq_tail[chk_free_idx]    <= sq_after1;
                        chk_rob_tail[chk_free_idx]   <= rob_after1;
                        for (int r = 0; r < 32; r++) begin
                            logic [PRF_W-1:0] ir, fr;
                            ir = (s0_need_int_rd && id0_r.uop.rd == 5'(r)) ? d0_prd : int_rat[r];
                            fr = (s0_need_fp_rd  && id0_r.uop.rd == 5'(r)) ? d0_prd : fp_rat[r];
                            chk_int_rat[chk_free_idx][r] <= (s1_need_int_rd && id1_r.uop.rd == 5'(r)) ? d1_prd : ir;
                            chk_fp_rat[chk_free_idx][r]  <= (s1_need_fp_rd  && id1_r.uop.rd == 5'(r)) ? d1_prd : fr;
                        end
                    end

                    if (s1_to_alu) begin
                        alu_iq[s1_alu_idx] <= '{
                            valid: 1'b1, rob_idx: d1_rob_idx, br_mask: mask1, br_id: chk_free_idx,
                            is_br: s1_is_br, force_mispred: 1'b0,
                            pc: id1_r.pc, is_comp: id1_r.is_comp,
                            pred_taken: id1_r.pred_taken, pred_target: id1_r.pred_target,
                            pred_ghr: id1_r.pred_ghr, pred_ras_tos: id1_r.pred_ras_tos,
                            is_cond: (id1_r.uop.fu == FU_BRANCH) && (id1_r.uop.br_op inside {BR_BEQ, BR_BNE, BR_BLT, BR_BGE, BR_BLTU, BR_BGEU}),
                            is_call: (id1_r.uop.fu == FU_BRANCH) && (id1_r.uop.br_op inside {BR_JAL, BR_JALR}) && (id1_r.uop.rd == 5'd1 || id1_r.uop.rd == 5'd5),
                            is_ret:  (id1_r.uop.fu == FU_BRANCH) && (id1_r.uop.br_op == BR_JALR) && (id1_r.uop.rs1 == 5'd1 || id1_r.uop.rs1 == 5'd5) && (id1_r.uop.rd != id1_r.uop.rs1),
                            alu_op: id1_r.uop.alu_op, br_op: id1_r.uop.br_op,
                            use_pc: id1_r.uop.use_pc, use_imm: id1_r.uop.use_imm, imm: id1_r.uop.imm,
                            rs1_en: id1_r.uop.rs1_en, prs1: d1_prs1,
                            rs1_rdy: !id1_r.uop.rs1_en || (!d1_r1_from_s0 && int_disp_rdy(d1_rat_prs1)),
                            rs2_en: id1_r.uop.rs2_en, prs2: d1_prs2,
                            rs2_rdy: !id1_r.uop.rs2_en || (!d1_r2_from_s0 && int_disp_rdy(d1_rat_prs2)),
                            rd_en: s1_need_int_rd, prd: d1_prd
                        };
                    end
                    else if (s1_to_mdu) begin
                        mdu_iq[s1_mdu_idx] <= '{
                            valid: 1'b1, rob_idx: d1_rob_idx, br_mask: mask1,
                            fu: id1_r.uop.fu, mul_op: id1_r.uop.mul_op, clmul_op: id1_r.uop.clmul_op,
                            div_op: id1_r.uop.div_op, fpu_op: id1_r.uop.fpu_op,
                            fp_double: id1_r.uop.fp_double, fp_rm: id1_r.uop.fp_rm,
                            rs1_en: id1_r.uop.rs1_en, rs1_fp: id1_r.uop.rs1_fp, prs1: d1_prs1,
                            rs1_rdy: !id1_r.uop.rs1_en || (!d1_r1_from_s0 && (id1_r.uop.rs1_fp ? fp_disp_rdy(d1_rat_prs1) : int_disp_rdy(d1_rat_prs1))),
                            rs2_en: id1_r.uop.rs2_en, rs2_fp: id1_r.uop.rs2_fp, prs2: d1_prs2,
                            rs2_rdy: !id1_r.uop.rs2_en || (!d1_r2_from_s0 && (id1_r.uop.rs2_fp ? fp_disp_rdy(d1_rat_prs2) : int_disp_rdy(d1_rat_prs2))),
                            rs3_en: id1_r.uop.rs3_en, prs3: d1_prs3,
                            rs3_rdy: !id1_r.uop.rs3_en || (!d1_r3_from_s0 && fp_disp_rdy(d1_rat_prs3)),
                            rd_en: s1_need_int_rd || s1_need_fp_rd, rd_fp: s1_need_fp_rd, prd: d1_prd
                        };
                    end
                    else if (s1_to_lsu) begin
                        lsu_iq[s1_lsu_idx] <= '{
                            valid: 1'b1, need_head: 1'b0, rob_idx: d1_rob_idx, br_mask: mask1, sq_snap: d1_sq_snap,
                            mem_load: id1_r.uop.mem_load, mem_store: id1_r.uop.mem_store,
                            mem_size: id1_r.uop.mem_size, mem_unsigned: id1_r.uop.mem_unsigned,
                            fp_double: id1_r.uop.fp_double, imm: id1_r.uop.imm,
                            rs1_en: id1_r.uop.rs1_en, prs1: d1_prs1,
                            rs1_rdy: !id1_r.uop.rs1_en || (!d1_r1_from_s0 && int_disp_rdy(d1_rat_prs1)),
                            rs2_en: id1_r.uop.rs2_en, rs2_fp: id1_r.uop.rs2_fp, prs2: d1_prs2,
                            rs2_rdy: !id1_r.uop.rs2_en || (!d1_r2_from_s0 && (id1_r.uop.rs2_fp ? fp_disp_rdy(d1_rat_prs2) : int_disp_rdy(d1_rat_prs2))),
                            rd_en: s1_need_int_rd || s1_need_fp_rd, rd_fp: s1_need_fp_rd, prd: d1_prd
                        };
                    end

                    int_fl_head <= ifl_after1;
                    fp_fl_head  <= ffl_after1;
                    sq_tail     <= sq_after1;
                    rob_tail    <= rob_after1;
                end
                else begin
                    int_fl_head <= ifl_after0;
                    fp_fl_head  <= ffl_after0;
                    sq_tail     <= sq_after0;
                    rob_tail    <= rob_after0;
                end
            end
        end
    end

    // =========================================================================
    // Retirement Reporting (for Prism simulation harnesses)
    // =========================================================================
    logic [63:0] retire_order;
    logic        retire_stopped;

    always_ff @(posedge clk or negedge n_rst) begin
        retirement_t rec;
        if (!n_rst) begin
            retired        <= '0;
            retire_order   <= 64'd0;
            retire_stopped <= 1'b0;
        end
        else begin
            retired <= '0;
            if ((commit0 || ser_retire_direct) && !retire_stopped) begin
                logic term;
`ifndef SYNTHESIS
                term = finish_on_wfi && ser_commit_wfi && !(|csr_mie);
`else
                term = 1'b0;
`endif
                rec             = '0;
                rec.valid       = 1'b1;
                rec.order       = retire_order;
                rec.pc          = h0.pc;
`ifndef SYNTHESIS
                rec.instruction = h0.raw_instr;
                rec.pc_after    = ser_commit_mret ? csr_mepc : (ser_retire_direct ? h0_seq_pc : h0.pc_after);
                rec.memory_completed = h0.sim_mem_done;
                rec.memory_address   = h0.sim_mem_done ? h0.sim_mem_addr : 32'd0;
                rec.read_mask        = h0.sim_mem_done ? h0.sim_mem_rmask : 4'd0;
`else
                rec.instruction = 32'd0;
                rec.pc_after    = 32'd0;
`endif
                rec.halt             = term;
                retired         <= rec;
                retire_order    <= retire_order + 64'd1;
                retire_stopped  <= term;
            end
            else if (csr_trap_enter && !retire_stopped) begin
                rec             = '0;
                rec.valid       = 1'b1;
                rec.order       = retire_order;
                rec.pc          = csr_trap_pc;
`ifndef SYNTHESIS
                rec.instruction = (take_sync_trap && h0.fault_cause != INSTRUCTION_ACCESS_FAULT[3:0]) ? h0.raw_instr : 32'd0;
                rec.pc_after    = csr_mtvec;
`else
                rec.instruction = 32'd0;
                rec.pc_after    = 32'd0;
`endif
                rec.trap        = 1'b1;
                rec.cause       = csr_trap_cause;
                retired         <= rec;
                retire_order    <= retire_order + 64'd1;
            end
        end
    end
endmodule
`endif
