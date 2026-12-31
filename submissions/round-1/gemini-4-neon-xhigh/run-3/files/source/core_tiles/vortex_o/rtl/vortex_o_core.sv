`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "datapath_report_pkg.vh"
`include "vortex_pkg.vh"
`include "vortex_o_pkg.vh"

// Vortex-O: 2-wide Out-of-Order Superscalar RV32IMAFDC + Zicsr + Zifencei +
// Zba + Zbb + Zbc + Zbs + Zbkb + Zicond + Zfa + Zcb + Zihintpause core for Hart 0.
//
// Execution Pipes (4 parallel):
//   Pipe 0 : ALU0 (1-cyc) + Branch/Jump resolution (1-cyc checkpoint recovery)
//   Pipe 1 : ALU1 (1-cyc) + CLMUL (2-cyc) + MUL (2-cyc pipelined) + DIV (Radix-4)
//   Pipe 2 : Out-of-Order LSU (8-entry LQ + 8-entry SQ, Store-to-Load Forwarding,
//            64 KiB 4-way True Dual-Port MESI L1 D$)
//   Pipe 3 : Pipelined FPU (1-cyc Misc, 2-cyc Cvt, 3-cyc FMA32, 5-cyc FMA64, DivSqrt)
//
// Key Structures:
//   - 2-wide TAGE-lite + 128-entry 2-way BTB + 16-entry RAS (vortex_o_frontend)
//   - 64-entry Int PRF (3W6R LVT RAM64M) + 64-entry FP PRF (2W4R LVT RAM64M)
//   - 4-entry Speculative Branch Checkpoints (1-cycle mispredict recovery)
//   - 12-entry Int IQ (dual select + 1-cycle ALU wakeup) + 8-entry FP IQ
//   - 32-entry 2-wide Commit ROB + Serialized ROB-head CSR/SYS/Traps/Interrupts/WFI
module vortex_o_core #(
    parameter logic [31:0] RESET_PC   = 32'h0000_0000,
    parameter logic [31:0] HART_ID    = 32'd0,
    parameter logic [25:0] EXTENSIONS = 26'h000112d
) (
    input  logic        clk,
    input  logic        n_rst,

    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,

    // L1 I-cache interface
    output logic        ic_req_valid,
    output logic [31:0] ic_req_pc,
    output logic        ic_stall,
    output logic        ic_flush,
    output logic        ic_inv_all,
    input  logic        ic_req_ready,
    input  logic        ic_resp_valid,
    input  logic [31:0] ic_resp_pc,
    input  logic [127:0] ic_resp_data,
    input  logic [3:0]  ic_resp_halfwords,
    input  logic        ic_resp_err,

    // L1 D-cache interface
    output logic                    dc_req_valid,
    output vortex_pkg::lsu_op_t     dc_req_op,
    output vortex_pkg::lsu_size_t   dc_req_size,
    output logic                    dc_req_unsigned,
    output vortex_pkg::amo_op_t     dc_req_amo_op,
    output logic [31:0]             dc_req_addr,
    output logic [63:0]             dc_req_wdata,
    output logic                    dc_fence,
    output logic                    dc_fence_clean,
    output logic                    dc_halt,
    output logic                    dc_lr_clear,
    input  logic                    dc_req_ready,
    input  logic                    dc_resp_valid,
    input  logic [63:0]             dc_resp_rdata,
    input  logic                    dc_resp_error,
    input  logic                    dc_fence_done,

    // Direct zero-latency cluster-shared FPU channel (CVT, FMA32, FMA64, DIVSQRT)
    output logic                    fpu_req_valid,
    output logic                    fpu_req_flush,
    output logic                    fpu_req_fdiv_reserve,
    output logic [2:0]              fpu_req_kind,
    output logic [4:0]              fpu_req_subop,
    output logic                    fpu_req_double,
    output logic [2:0]              fpu_req_rm,
    output logic [63:0]             fpu_req_fs1,
    output logic [63:0]             fpu_req_fs2,
    output logic [63:0]             fpu_req_fs3,
    output logic [31:0]             fpu_req_rs1,
    input  logic [63:0]             fpu_cvt_fp,
    input  logic [31:0]             fpu_cvt_int,
    input  logic [4:0]              fpu_cvt_fflags,
    input  logic [63:0]             fpu_f32_fp,
    input  logic [4:0]              fpu_f32_fflags,
    input  logic [63:0]             fpu_f64_fp,
    input  logic [4:0]              fpu_f64_fflags,
    input  logic                    fpu_fdiv_busy,
    input  logic                    fpu_fdiv_done,
    input  logic [63:0]             fpu_fdiv_fp,
    input  logic [4:0]              fpu_fdiv_fflags,

    output logic                        halted,
    output datapath_report_pkg::retirement_t retired
);
    import riscv_pkg::*;
    import trap_causes_pkg::*;
    import datapath_report_pkg::*;
    import vortex_pkg::*;
    import vortex_o_pkg::*;

    // ---- +FINISH_ON_WFI simulation opt-in ----
    logic finish_on_wfi;
`ifndef SYNTHESIS
    bit sim_finish_on_wfi;
    initial begin
        sim_finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    end
    assign finish_on_wfi = sim_finish_on_wfi;
`else
    assign finish_on_wfi = 1'b0;
`endif

    // ---- Core Sleep / Halt State ----
    logic        halted_r;
    logic        wfi_sleep_r;
    logic [31:0] wfi_resume_pc_r;
    logic        h0_nonspec_done_r;

    assign halted  = halted_r;
    assign dc_halt = halted_r;

    // ---- CSR File ----
    logic [11:0] csr_addr;
    logic        csr_write_req;
    logic [31:0] csr_wdata;
    logic [31:0] csr_rdata;
    logic        csr_illegal;
    logic        csr_fp_dirty_set;
    logic        csr_fp_fflags_we;
    logic [4:0]  csr_fp_fflags_or;
    logic        csr_trap_enter;
    logic [31:0] csr_trap_pc;
    logic [31:0] csr_trap_cause;
    logic [31:0] csr_trap_val;
    logic        csr_mret_exec;
    logic [1:0]  csr_retire_count;

    logic [1:0]  mstatus_fs;
    logic [2:0]  frm_out;
    logic        mstatus_mie;
    logic [31:0] mie_out;
    logic [31:0] mip_out;
    logic [31:0] mtvec_out;
    logic [31:0] mepc_out;
    logic        irq_pending;
    logic        irq_pending_r;
    logic [31:0] irq_cause;
    logic        wfi_wakeup;

    vortex_csr #(
        .HART_ID    (HART_ID),
        .EXTENSIONS (EXTENSIONS)
    ) u_csr (
        .clk            (clk),
        .n_rst          (n_rst),
        .csr_addr       (csr_addr),
        .csr_write_req  (csr_write_req),
        .csr_wdata      (csr_wdata),
        .csr_rdata      (csr_rdata),
        .csr_illegal    (csr_illegal),
        .fp_dirty_set   (csr_fp_dirty_set),
        .fp_fflags_we   (csr_fp_fflags_we),
        .fp_fflags_or   (csr_fp_fflags_or),
        .trap_enter     (csr_trap_enter),
        .trap_pc        (csr_trap_pc),
        .trap_cause     (csr_trap_cause),
        .trap_val       (csr_trap_val),
        .mret_exec      (csr_mret_exec),
        .retire_count   (csr_retire_count),
        .soft_irq       (soft_irq),
        .timer_irq      (timer_irq),
        .external_irq   (external_irq),
        .wb_error_pulse (1'b0),
        .wb_error_line  (32'd0),
        .mstatus_fs     (mstatus_fs),
        .frm_out        (frm_out),
        .mstatus_mie    (mstatus_mie),
        .mie_out        (mie_out),
        .mip_out        (mip_out),
        .mtvec_out      (mtvec_out),
        .mepc_out       (mepc_out),
        .irq_pending    (irq_pending),
        .irq_cause      (irq_cause),
        .wfi_wakeup     (wfi_wakeup)
    );

    // =========================================================================
    // Global Redirect / Flush / Branch Resolution Signals
    // Registered flush_all_r isolates Commit/CSR/D$-fence from 120+ flush sinks.
    // =========================================================================
    logic               flush_all_r;
    logic [31:0]        flush_pc_r;
    logic               flush_inv_ic_r;
    logic               dc_fence_done_r;
    logic               dc_fence_r;
    logic               dc_fence_clean_r;
    logic               dc_lr_clear_r;
    logic               serial_csr_go_r;
    logic               serial_csr_illegal_r;
    logic [31:0]        serial_csr_src_r;
    logic [31:0]        serial_csr_rdata_r;
    logic [1:0]         csr_retire_count_r;
    logic               csr_fp_dirty_set_r;
    logic               csr_fp_fflags_we_r;
    logic [4:0]         csr_fp_fflags_or_r;
    logic               commit_flush_req;
    logic [31:0]        commit_flush_pc;
    logic               flush_all;
    logic [31:0]        flush_all_pc;

    assign flush_all    = flush_all_r;
    assign flush_all_pc = flush_pc_r;
    assign ic_inv_all   = flush_inv_ic_r;

    logic               br_resolve_valid;
    logic               br_resolve_ok;
    logic               br_resolve_misp;
    logic [CKPT_W-1:0]  br_resolve_ckpt;
    logic [31:0]        br_resolve_pc;
    logic               br_resolve_is_cond;
    logic               br_resolve_is_jalr;
    logic               br_resolve_taken;
    logic [31:0]        br_resolve_target;
    logic [GHR_W-1:0]   br_resolve_ghr;
    logic [1:0]         br_resolve_prov;
    logic               br_resolve_alt;
    logic [3:0]         br_recover_ras_tos;

    logic               backend_redirect;
    logic [31:0]        backend_redirect_pc;

    assign backend_redirect    = flush_all || br_resolve_misp;
    assign backend_redirect_pc = flush_all ? flush_all_pc : br_resolve_target;

    // =========================================================================
    // 1. 2-Wide Frontend (IF + TAGE BPU + 2-Wide ID)
    // =========================================================================
    fetch_slot_t rn_slot [2];
    uop_t        rn_uop [2];
    rn_cls_t     rn_cls [2];
    logic [1:0]  rn_consume_cnt;

    vortex_o_frontend #(
        .RESET_PC (RESET_PC)
    ) u_fe (
        .clk                 (clk),
        .n_rst               (n_rst),
        .halted              (halted_r),
        .wfi_sleep           (wfi_sleep_r),
        .ic_inv_all          (ic_inv_all),
        .backend_redirect    (backend_redirect),
        .backend_redirect_pc (backend_redirect_pc),
        .flush_all           (flush_all),
        .mstatus_fs          (mstatus_fs),
        .frm_out             (frm_out),
        .bpu_upd_valid       (br_resolve_valid),
        .bpu_upd_is_cond     (br_resolve_is_cond),
        .bpu_upd_is_jalr     (br_resolve_is_jalr),
        .bpu_upd_pc          (br_resolve_pc),
        .bpu_upd_taken       (br_resolve_taken),
        .bpu_upd_target      (br_resolve_target),
        .bpu_upd_ghr         (br_resolve_ghr),
        .bpu_upd_provider    (br_resolve_prov),
        .bpu_upd_alt_pred    (br_resolve_alt),
        .bpu_upd_mispredict  (br_resolve_misp),
        .bpu_recover_ras_tos (br_recover_ras_tos),
        .ic_req_valid        (ic_req_valid),
        .ic_req_pc           (ic_req_pc),
        .ic_stall            (ic_stall),
        .ic_flush            (ic_flush),
        .ic_req_ready        (ic_req_ready),
        .ic_resp_valid       (ic_resp_valid),
        .ic_resp_pc          (ic_resp_pc),
        .ic_resp_data        (ic_resp_data),
        .ic_resp_halfwords   (ic_resp_halfwords),
        .ic_resp_err         (ic_resp_err),
        .rn_slot             (rn_slot),
        .rn_uop              (rn_uop),
        .rn_cls              (rn_cls),
        .rn_consume_cnt      (rn_consume_cnt)
    );

    // =========================================================================
    // 2. Rename Tables, Circular Freelists, 4-Entry Branch Checkpoints, ROB
    // =========================================================================
    // Speculative & Architectural RATs (32 x 6-bit)
    logic [31:0][PRF_W-1:0] int_srat;
    logic [31:0][PRF_W-1:0] int_arat;
    logic [31:0][PRF_W-1:0] fp_srat;
    logic [31:0][PRF_W-1:0] fp_arat;

    // Circular 64-entry Int & FP Freelists (fl_tail - commit_head == 32 ALWAYS!)
    logic [PRF_SIZE-1:0][PRF_W-1:0] int_fl;
    logic [PRF_W:0]                 int_fl_shead; // Speculative alloc head
    logic [PRF_W:0]                 int_fl_chead; // Committed alloc head
    logic [PRF_W:0]                 int_fl_tail;  // Committed free tail

    logic [PRF_SIZE-1:0][PRF_W-1:0] fp_fl;
    logic [PRF_W:0]                 fp_fl_shead;
    logic [PRF_W:0]                 fp_fl_chead;
    logic [PRF_W:0]                 fp_fl_tail;

    // PRF Ready Bitmaps (1 = value has been written to PRF)
    logic [PRF_SIZE-1:0] iprf_rdy;
    logic [PRF_SIZE-1:0] fprf_rdy;

    // Speculative Branch Checkpoints (also hold branch BPU metadata instead of duplicating in IIQ!)
    typedef struct packed {
        logic                   valid;
        logic [31:0][PRF_W-1:0] int_rat;
        logic [31:0][PRF_W-1:0] fp_rat;
        logic [PRF_W:0]         int_fl_shead;
        logic [PRF_W:0]         fp_fl_shead;
        logic [ROB_W:0]         rob_tail;
        logic [LQ_W:0]          lq_tail;
        logic [SQ_W:0]          sq_tail;
        logic [3:0]             ras_tos;
        logic [CKPT_NUM-1:0]    br_mask;
        logic                   pred_taken;
        logic [31:0]            pred_target;
        logic [GHR_W-1:0]       bpu_ghr;
        logic [1:0]             bpu_provider;
        logic                   bpu_alt_pred;
    } ckpt_t;

    ckpt_t               ckpts [CKPT_NUM];
    logic [CKPT_NUM-1:0] ckpt_valid_r;
    logic [CKPT_NUM-1:0] cur_br_mask_r;

    // 1-Entry Serial Instruction Metadata (CSR / SYS / FetchErr / Illegal — avoids 32x duplication in ROB!)
    typedef struct packed {
        logic                valid;
        logic [CKPT_NUM-1:0] br_mask;
        logic [31:0]         raw_inst;
        exec_unit_t          unit;
        sys_op_t             sys_op;
        logic [11:0]         csr_addr;
        logic                csr_imm;
        logic [4:0]          rs1_arch;
        logic [PRF_W-1:0]    prs1;
        logic                rd_wr;
        logic [PRF_W-1:0]    prd;
        logic [7:0]          imm;
        logic [31:0]         trap_val;
        // Pre-decoded 1-bit commit flags (isolates ROB commit from unit/sys_op/imm compares!)
        logic                is_csr;
        logic                is_fence;
        logic                is_fence_i;
        logic                is_fence_clean;
        logic                is_mret;
        logic                is_wfi;
        logic                is_ecall;
        logic                is_ebreak;
        logic                is_csr_flush_addr;
    } serial_meta_t;

    serial_meta_t        serial_meta_r;

    // 1-Entry Oldest LSU Trap Value (avoids 32x32-bit trap_val array in ROB!)
    logic                lsu_trap_valid_r;
    logic [ROB_W-1:0]    lsu_trap_rob_r;
    logic [31:0]         lsu_trap_val_r;

    // 32-Entry Reorder Buffer + One-Hot Head Trackers
    rob_entry_t          rob [ROB_SIZE];
    logic [ROB_W:0]      rob_head_r;
    logic [ROB_W:0]      rob_tail_r;
    logic [ROB_SIZE-1:0] rob_head_oh_r;
    logic [ROB_SIZE-1:0] rob_head1_oh_r;
    logic [ROB_W:0]      rob_used;
    logic [ROB_W:0]      rob_free_cnt;
    logic                rob_free_ge1_r, rob_free_ge2_r;
    logic                int_fl_ge1_r, int_fl_ge2_r;
    logic                fp_fl_ge1_r, fp_fl_ge2_r;
    assign rob_used     = rob_tail_r - rob_head_r;
    assign rob_free_cnt = (ROB_W+1)'(ROB_SIZE) - rob_used;

    // 1-Cycle Pipelined Freelist Return (decouples rob[h0/h1] from 64-entry int_fl/fp_fl CE!)
    logic             free_int0_v_r, free_int1_v_r;
    logic [PRF_W-1:0] free_int0_p_r, free_int1_p_r;
    logic             free_fp0_v_r,  free_fp1_v_r;
    logic [PRF_W-1:0] free_fp0_p_r,  free_fp1_p_r;

    // Split Issue Queues: 6-entry IIQ0 (Pipe 0: ALU/BR) + 6-entry IIQ1 (Pipe 1: ALU/MUL/DIV/CLMUL)
    localparam int IIQ0_SIZE = 6;
    localparam int IIQ0_W    = 3;
    localparam int IIQ1_SIZE = 6;
    localparam int IIQ1_W    = 3;

    iiq_entry_t          iiq0 [IIQ0_SIZE];
    iiq_entry_t          iiq1 [IIQ1_SIZE];
    logic                iiq_rr_r;
    logic                iiq_steer_q1_r; // Pre-registered occupancy-balance hint (0 popcount in Rename!)
    fiq_entry_t          fiq [FIQ_SIZE];

    // LSU interface wires
    logic [1:0]          disp_lq_en;
    lq_entry_t           disp_lq_in [2];
    logic [1:0]          disp_sq_en;
    sq_entry_t           disp_sq_in [2];
    logic [LQ_W:0]       lq_free_cnt;
    logic [SQ_W:0]       sq_free_cnt;
    logic                lq_free_ge1;
    logic                lq_free_ge2;
    logic                sq_free_ge1;
    logic                sq_free_ge2;
    logic [LQ_W:0]       lq_tail_cur;
    logic [SQ_W:0]       sq_tail_cur;
    logic                sq_empty;
    logic                sq_has_committed;
    logic                lsu_nonspec_busy;
    logic                lsu_dc_busy;

    logic [1:0]          commit_lq_pop;
    logic [1:0]          commit_sq_mark;
    logic [SQ_W-1:0]     commit_sq_idx [2];
    logic [ROB_W-1:0]    commit_rob_idx [2];

    // PRF wires
    logic [2:0]          iprf_we;
    logic [PRF_W-1:0]    iprf_waddr [3];
    logic [31:0]         iprf_wdata [3];
    logic [PRF_W-1:0]    iprf_raddr [8];
    logic [31:0]         iprf_rdata [8];

    logic [1:0]          fprf_we;
    logic [PRF_W-1:0]    fprf_waddr [2];
    logic [63:0]         fprf_wdata [2];
    logic [PRF_W-1:0]    fprf_raddr [4];
    logic [63:0]         fprf_rdata [4];

    vortex_o_iprf u_iprf (
        .clk   (clk),
        .we    (iprf_we),
        .waddr (iprf_waddr),
        .wdata (iprf_wdata),
        .raddr (iprf_raddr),
        .rdata (iprf_rdata)
    );

    vortex_o_fprf u_fprf (
        .clk   (clk),
        .we    (fprf_we),
        .waddr (fprf_waddr),
        .wdata (fprf_wdata),
        .raddr (fprf_raddr),
        .rdata (fprf_rdata)
    );

    // =========================================================================
    // 3. Execution Pipes (Pipe 0, Pipe 1, Pipe 2 LSU, Pipe 3 FPU)
    // =========================================================================
    // ---- Pipe 0: ALU0 + BR (IS -> RR0 -> EX0 -> WB0 with 0-bubble EX->EX bypass) ----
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
        logic               use_imm;
        logic               op_a_pc;
        logic [31:0]        imm;
        logic [PRF_W-1:0]   prs1;
        logic [PRF_W-1:0]   prs2;
        logic               rd_wr;
        logic [PRF_W-1:0]   prd;
    } rr0_t;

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
        logic               use_imm;
        logic               op_a_pc;
        logic [31:0]        imm;
        logic [31:0]        rs1_val;
        logic [31:0]        rs2_val;
        logic               rd_wr;
        logic [PRF_W-1:0]   prd;
    } ex0_t;

    // ---- Pipe 1: ALU1 + CLMUL + MUL + DIV (IS -> RR1 -> EX1 -> WB1/MC) ----
    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        exec_unit_t         unit;
        alu_op_t            alu_op;
        mul_op_t            mul_op;
        div_op_t            div_op;
        clmul_op_t          clmul_op;
        logic               use_imm;
        logic               op_a_pc;
        logic [31:0]        pc;
        logic [31:0]        imm;
        logic [PRF_W-1:0]   prs1;
        logic [PRF_W-1:0]   prs2;
        logic               rd_wr;
        logic [PRF_W-1:0]   prd;
    } rr1_t;

    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        exec_unit_t         unit;
        alu_op_t            alu_op;
        mul_op_t            mul_op;
        div_op_t            div_op;
        clmul_op_t          clmul_op;
        logic               use_imm;
        logic               op_a_pc;
        logic [31:0]        pc;
        logic [31:0]        imm;
        logic [31:0]        rs1_val;
        logic [31:0]        rs2_val;
        logic               rd_wr;
        logic [PRF_W-1:0]   prd;
    } ex1_t;

    typedef struct packed {
        logic                valid;
        logic [ROB_W-1:0]    rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        logic                rd_wr;
        logic [PRF_W-1:0]    prd;
    } pipe_tag_t;

    typedef struct packed {
        logic                valid;
        logic                is_br;
        logic [ROB_W-1:0]    rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        logic                rd_wr;
        logic [PRF_W-1:0]    prd;
        logic [31:0]         data;
    } wb_pipe_t;

    rr0_t      rr0_r;
    ex0_t      ex0_r;
    wb_pipe_t  wb0_r;
    rr1_t      rr1_r;
    ex1_t      ex1_r;
    wb_pipe_t  wb1_r;
    pipe_tag_t clmul_s1_r;
    pipe_tag_t mul_s1_r, mul_s2_r;
    pipe_tag_t div_tag_r;
    logic      div_hold_valid_r;
    pipe_tag_t div_hold_tag_r;
    logic [31:0] div_hold_res_r;

    // ---- Pipe 3: FPU (IS -> FRR -> shared FPU directly / FEX -> local u_fmisc) ----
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
        logic               rs1_fp;
        logic               rs2_fp;
        logic [PRF_W-1:0]   prs1;
        logic [PRF_W-1:0]   prs2;
        logic [PRF_W-1:0]   prs3;
        logic               rd_wr;
        logic               rd_fp;
        logic [PRF_W-1:0]   prd;
    } frr_t;

    typedef struct packed {
        logic               valid;
        logic [ROB_W-1:0]   rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        fpu_subop_t         fpu_op;
        logic               fp_double;
        logic [4:0]         fli_idx;
        logic [63:0]        fs1;
        logic [63:0]        fs2;
        logic [31:0]        rs1_int;
        logic [31:0]        rs2_int;
        logic               rd_wr;
        logic               rd_fp;
        logic [PRF_W-1:0]   prd;
    } fex_t;

    typedef struct packed {
        logic                valid;
        logic [ROB_W-1:0]    rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        logic                rd_wr;
        logic                rd_fp;
        logic [PRF_W-1:0]    prd;
    } fpipe_tag_t;

    typedef struct packed {
        logic                valid;
        logic [ROB_W-1:0]    rob_idx;
        logic [CKPT_NUM-1:0] br_mask;
        logic                rd_wr;
        logic                rd_fp;
        logic [PRF_W-1:0]    prd;
        logic [63:0]         fp_res;
        logic [31:0]         int_res;
        logic [4:0]          flg;
    } fmisc_s1_t;

    // 1-cycle registered branch resolution stage (isolates EX0 branch compare from
    // mispredict kill fanout across core, LSU, frontend, and shared FPU!)
    typedef struct packed {
        logic                valid;
        logic                ok;
        logic                misp;
        logic [ROB_W-1:0]    rob_idx;
        logic [CKPT_W-1:0]   ckpt_id;
        logic [31:0]         pc;
        logic                is_cond;
        logic                is_jalr;
        logic                taken;
        logic [31:0]         target;
        logic [GHR_W-1:0]    ghr;
        logic [1:0]          prov;
        logic                alt;
        logic [3:0]          ras_tos;
    } br_res_t;

    br_res_t     br_res_r;

    frr_t        frr_r;
    fex_t        fex_r;
    fmisc_s1_t   fmisc_s1_r;
    fpipe_tag_t  cvt_s1_r, cvt_s2_r, cvt_s3_r, cvt_s4_r;
    fpipe_tag_t  fma32_s1_r, fma32_s2_r, fma32_s3_r, fma32_s4_r, fma32_s5_r, fma32_s6_r, fma32_s7_r;
    fpipe_tag_t  fma64_s1_r, fma64_s2_r, fma64_s3_r, fma64_s4_r;
    fpipe_tag_t  fma64_s5_r, fma64_s6_r, fma64_s7_r, fma64_s8_r, fma64_s9_r;
    fpipe_tag_t  fdiv_tag_r;
    logic        fdiv_hold_valid_r;
    fpipe_tag_t  fdiv_hold_tag_r;
    logic [63:0] fdiv_hold_res_r;
    logic [4:0]  fdiv_hold_flg_r;

    // 1-entry holding reg when FPU produces an Int result on same cycle as LSU int WB!
    logic        fpu_int_hold_valid_r;
    fpipe_tag_t  fpu_int_hold_tag_r;
    logic [31:0] fpu_int_hold_res_r;
    logic [4:0]  fpu_int_hold_flg_r;

    // Writeback port reservation shift registers (prevent multi-cycle WB collisions!)
    logic [2:0]  p1_wb_sched_r;
    logic [9:0]  fp_wb_sched_r; // bit k = FP WP1 busy k cycles from IS

    // ---- Pipe 0 & Pipe 1 Live Signals ----
    logic rr0_live;
    logic rr1_live;
    logic ex0_live;
    logic ex1_live;
    logic ex1_alu_live;
    logic wb0_live;
    logic wb1_live;

    assign rr0_live     = rr0_r.valid && !flush_all && !(br_resolve_misp && rr0_r.br_mask[br_resolve_ckpt]);
    assign rr1_live     = rr1_r.valid && !flush_all && !(br_resolve_misp && rr1_r.br_mask[br_resolve_ckpt]);
    assign ex0_live     = ex0_r.valid && !flush_all && !(br_resolve_misp && ex0_r.br_mask[br_resolve_ckpt]);
    assign ex1_live     = ex1_r.valid && !flush_all && !(br_resolve_misp && ex1_r.br_mask[br_resolve_ckpt]);
    assign ex1_alu_live = ex1_live && (ex1_r.unit == EU_ALU);
    assign wb0_live     = wb0_r.valid && !flush_all;
    assign wb1_live     = wb1_r.valid && !flush_all;

    // ---- Pipe 0 Execution (from pure FFs ex0_r.rs1_val / rs2_val!) ----
    logic [31:0] ex0_alu_res;
    logic [31:0] ex0_res;
    logic        ex0_br_taken;
    logic [31:0] ex0_br_target;
    logic [31:0] ex0_next_pc;
    logic        ex0_mispredict;

    assign iprf_raddr[0] = rr0_r.prs1;
    assign iprf_raddr[1] = rr0_r.prs2;

    vortex_alu u_alu0 (
        .op     (ex0_r.alu_op),
        .a      (ex0_r.op_a_pc ? ex0_r.pc : ex0_r.rs1_val),
        .b      (ex0_r.use_imm ? ex0_r.imm : ex0_r.rs2_val),
        .result (ex0_alu_res)
    );

    vortex_branch u_br0 (
        .op      (ex0_r.br_op),
        .pc      (ex0_r.pc),
        .rs1_val (ex0_r.rs1_val),
        .rs2_val (ex0_r.rs2_val),
        .imm     (ex0_r.imm),
        .taken   (ex0_br_taken),
        .target  (ex0_br_target)
    );

    assign ex0_next_pc    = ex0_br_taken ? ex0_br_target : (ex0_r.pc + {29'd0, ex0_r.inst_len});
    assign ex0_mispredict = (ex0_br_taken != ckpts[ex0_r.ckpt_id].pred_taken) ||
                            (ex0_br_taken && (ex0_next_pc != ckpts[ex0_r.ckpt_id].pred_target));
    assign ex0_res        = (ex0_r.unit == EU_BR) ? (ex0_r.pc + {29'd0, ex0_r.inst_len}) : ex0_alu_res;

    assign br_resolve_valid   = br_res_r.valid && !flush_all;
    assign br_resolve_ok      = br_res_r.ok    && !flush_all;
    assign br_resolve_misp    = br_res_r.misp  && !flush_all;
    assign br_resolve_ckpt    = br_res_r.ckpt_id;
    assign br_resolve_pc      = br_res_r.pc;
    assign br_resolve_is_cond = br_res_r.is_cond;
    assign br_resolve_is_jalr = br_res_r.is_jalr;
    assign br_resolve_taken   = br_res_r.taken;
    assign br_resolve_target  = br_res_r.target;
    assign br_resolve_ghr     = br_res_r.ghr;
    assign br_resolve_prov    = br_res_r.prov;
    assign br_resolve_alt     = br_res_r.alt;
    assign br_recover_ras_tos = br_res_r.ras_tos;

    // ---- Pipe 1 Execution (ALU1, CLMUL, MUL, DIV from pure FFs ex1_r.rs1_val / rs2_val!) ----
    logic [31:0] ex1_alu_res;
    logic        clmul_valid;
    logic [31:0] clmul_res;
    logic        mul_valid;
    logic [31:0] mul_res;
    logic        div_busy, div_done;
    logic [31:0] div_res;

    assign iprf_raddr[2] = rr1_r.prs1;
    assign iprf_raddr[3] = rr1_r.prs2;

    vortex_alu u_alu1 (
        .op     (ex1_r.alu_op),
        .a      (ex1_r.op_a_pc ? ex1_r.pc : ex1_r.rs1_val),
        .b      (ex1_r.use_imm ? ex1_r.imm : ex1_r.rs2_val),
        .result (ex1_alu_res)
    );

    vortex_clmul u_clmul (
        .clk       (clk),
        .n_rst     (n_rst),
        .in_valid  (ex1_live && (ex1_r.unit == EU_CLMUL)),
        .op        (ex1_r.clmul_op),
        .a         (ex1_r.rs1_val),
        .b         (ex1_r.rs2_val),
        .out_valid (clmul_valid),
        .result    (clmul_res)
    );

    vortex_mul u_mul (
        .clk       (clk),
        .n_rst     (n_rst),
        .in_valid  (ex1_live && (ex1_r.unit == EU_MUL)),
        .op        (ex1_r.mul_op),
        .a         (ex1_r.rs1_val),
        .b         (ex1_r.rs2_val),
        .out_valid (mul_valid),
        .result    (mul_res)
    );

    logic div_kill_now;
    assign div_kill_now = flush_all || (br_resolve_misp && div_tag_r.valid && div_tag_r.br_mask[br_resolve_ckpt]);

    vortex_div u_div (
        .clk    (clk),
        .n_rst  (n_rst),
        .flush  (div_kill_now),
        .start  (ex1_live && (ex1_r.unit == EU_DIV)),
        .op     (ex1_r.div_op),
        .a      (ex1_r.rs1_val),
        .b      (ex1_r.rs2_val),
        .busy   (div_busy),
        .done   (div_done),
        .result (div_res)
    );

    // Pipe 1 Writeback Arbiter (all 4 sources are pure FFs; DIV always lands in div_hold_r!)
    logic        p1_wb_valid;
    pipe_tag_t   p1_wb_tag;
    logic [31:0] p1_wb_data;
    logic        p1_takes_div_hold;

    always_comb begin
        p1_wb_valid       = 1'b0;
        p1_wb_tag         = '0;
        p1_wb_data        = 32'd0;
        p1_takes_div_hold = 1'b0;

        if (!flush_all) begin
            if (mul_s2_r.valid) begin
                p1_wb_valid = 1'b1;
                p1_wb_tag   = mul_s2_r;
                p1_wb_data  = mul_res;
            end
            else if (clmul_s1_r.valid) begin
                p1_wb_valid = 1'b1;
                p1_wb_tag   = clmul_s1_r;
                p1_wb_data  = clmul_res;
            end
            else if (wb1_live) begin
                p1_wb_valid       = 1'b1;
                p1_wb_tag.valid   = 1'b1;
                p1_wb_tag.rob_idx = wb1_r.rob_idx;
                p1_wb_tag.br_mask = wb1_r.br_mask;
                p1_wb_tag.rd_wr   = wb1_r.rd_wr;
                p1_wb_tag.prd     = wb1_r.prd;
                p1_wb_data        = wb1_r.data;
            end
            else if (div_hold_valid_r) begin
                p1_wb_valid       = 1'b1;
                p1_wb_tag         = div_hold_tag_r;
                p1_wb_data        = div_hold_res_r;
                p1_takes_div_hold = 1'b1;
            end
        end
    end

    // ---- RR-Stage Bypass Network (EX0/EX1 0-bubble + WB0/WB1/WB2 -> EX0/EX1 FFs) ----
    function automatic logic [31:0] rr_bypass(
        input logic [PRF_W-1:0] prs,
        input logic [31:0]      prf_val
    );
        if (prs == 6'd0) begin
            return 32'd0;
        end
        else if (ex0_live && ex0_r.rd_wr && (ex0_r.prd == prs)) begin
            return ex0_res;
        end
        else if (ex1_alu_live && ex1_r.rd_wr && (ex1_r.prd == prs)) begin
            return ex1_alu_res;
        end
        else if (iprf_we[0] && (iprf_waddr[0] == prs)) begin
            return iprf_wdata[0];
        end
        else if (iprf_we[1] && (iprf_waddr[1] == prs)) begin
            return iprf_wdata[1];
        end
        else if (iprf_we[2] && (iprf_waddr[2] == prs)) begin
            return iprf_wdata[2];
        end
        else if (fpu_int_hold_valid_r && !flush_all && fpu_int_hold_tag_r.rd_wr && (fpu_int_hold_tag_r.prd == prs)) begin
            return fpu_int_hold_res_r;
        end
        else begin
            return prf_val;
        end
    endfunction

    logic [31:0] rr0_rs1_val, rr0_rs2_val;
    logic [31:0] rr1_rs1_val, rr1_rs2_val;

    assign rr0_rs1_val = rr_bypass(rr0_r.prs1, iprf_rdata[0]);
    assign rr0_rs2_val = rr_bypass(rr0_r.prs2, iprf_rdata[1]);
    assign rr1_rs1_val = rr_bypass(rr1_r.prs1, iprf_rdata[2]);
    assign rr1_rs2_val = rr_bypass(rr1_r.prs2, iprf_rdata[3]);

    // ---- Pipe 3 Execution (IS -> FRR RF-Read -> FEX pure FFs -> Misc / Shared FPU) ----
    logic        frr_live;
    logic        fex_live;
    logic        frr_needs_iprf6;
    logic [PRF_W-1:0] lsu_agu_raddr;
    logic [PRF_W-1:0] lsu_std_iraddr;

    assign fprf_raddr[0]   = frr_r.prs1;
    assign fprf_raddr[1]   = frr_r.prs2;
    assign fprf_raddr[2]   = frr_r.prs3;

    // Port 4 is dedicated to LSU AGU; Port 5 is dedicated to LSU store data;
    // Port 6 is shared between FRR int rs1 and CSR rs1; Port 7 is dedicated to FRR FMVP.D.X rs2.
    assign frr_live        = frr_r.valid && !flush_all && !(br_resolve_misp && frr_r.br_mask[br_resolve_ckpt]);
    assign fex_live        = fex_r.valid && !flush_all && !(br_resolve_misp && fex_r.br_mask[br_resolve_ckpt]);
    assign frr_needs_iprf6 = frr_r.valid && !frr_r.rs1_fp && ((frr_r.unit == EU_FPU_MISC) || (frr_r.unit == EU_FPU_CVT));

    assign iprf_raddr[4] = lsu_agu_raddr;
    assign iprf_raddr[5] = lsu_std_iraddr;
    assign iprf_raddr[6] = frr_needs_iprf6 ? frr_r.prs1 : serial_meta_r.prs1;
    assign iprf_raddr[7] = frr_r.prs2;

    logic [63:0] fmisc_fp;
    logic [31:0] fmisc_int;
    logic [4:0]  fmisc_flg;
    logic [63:0] cvt_fp;
    logic [31:0] cvt_int;
    logic [4:0]  cvt_flg;
    logic [63:0] fma32_fp;
    logic [4:0]  fma32_flg;
    logic [63:0] fma64_fp;
    logic [4:0]  fma64_flg;
    logic        fdiv_busy;
    logic        fdiv_done;
    logic [63:0] fdiv_fp;
    logic [4:0]  fdiv_flg;

    // Local FPU Misc operates on pure FFs fex_r (decoupled from FPRF/IPRF LVT reads!)
    vortex_fpu_misc u_fmisc (
        .op         (fex_r.fpu_op),
        .fp_double  (fex_r.fp_double),
        .fs1        (fex_r.fs1),
        .fs2        (fex_r.fs2),
        .rs1_int    (fex_r.rs1_int),
        .rs2_int    (fex_r.rs2_int),
        .fli_idx    (fex_r.fli_idx),
        .fp_result  (fmisc_fp),
        .int_result (fmisc_int),
        .fflags     (fmisc_flg)
    );

    logic fdiv_kill_now;
    assign fdiv_kill_now = flush_all || (br_resolve_misp && fdiv_tag_r.valid && fdiv_tag_r.br_mask[br_resolve_ckpt]);

    // Shared FPU (CVT/FMA32/FMA64/DIVSQRT) launches directly from FRR into u_shared_fpu's
    // f0_*_r input register stage (no double-registering!); local u_fmisc uses fex_r.
    always_comb begin
        fpu_req_valid  = 1'b0;
        fpu_req_kind   = 3'd0;
        fpu_req_subop  = 5'd0;
        if (frr_live) begin
            case (frr_r.unit)
                EU_FPU_CVT: begin
                    fpu_req_valid = 1'b1;
                    fpu_req_kind  = 3'd0;
                    fpu_req_subop = 5'(frr_r.fpu_op);
                end

                EU_FPU_FMA32: begin
                    fpu_req_valid = 1'b1;
                    fpu_req_kind  = 3'd1;
                    fpu_req_subop = {2'd0, frr_r.fma_op};
                end

                EU_FPU_FMA64: begin
                    fpu_req_valid = 1'b1;
                    fpu_req_kind  = 3'd2;
                    fpu_req_subop = {2'd0, frr_r.fma_op};
                end

                EU_FPU_DIVSQRT: begin
                    fpu_req_valid = 1'b1;
                    fpu_req_kind  = 3'd3;
                    fpu_req_subop = {4'd0, (frr_r.fma_op == FMA_SQRT)};
                end

                default: begin
                end
            endcase
        end
    end

    assign fpu_req_flush  = fdiv_kill_now;
    assign fpu_req_double = frr_r.fp_double;
    assign fpu_req_rm     = frr_r.fp_rm;
    assign fpu_req_fs1    = fprf_rdata[0];
    assign fpu_req_fs2    = fprf_rdata[1];
    assign fpu_req_fs3    = fprf_rdata[2];
    assign fpu_req_rs1    = iprf_rdata[6];

    assign cvt_fp         = fpu_cvt_fp;
    assign cvt_int        = fpu_cvt_int;
    assign cvt_flg        = fpu_cvt_fflags;
    assign fma32_fp       = fpu_f32_fp;
    assign fma32_flg      = fpu_f32_fflags;
    assign fma64_fp       = fpu_f64_fp;
    assign fma64_flg      = fpu_f64_fflags;
    assign fdiv_busy      = fpu_fdiv_busy;
    assign fdiv_done      = fpu_fdiv_done;
    assign fdiv_fp        = fpu_fdiv_fp;
    assign fdiv_flg       = fpu_fdiv_fflags;

    // Pipe 3 FP-destination Writeback Arbiter (FDIV always lands in fdiv_hold_r!)
    logic        fp_wb_valid;
    fpipe_tag_t  fp_wb_tag;
    logic [63:0] fp_wb_data;
    logic [4:0]  fp_wb_flg;
    logic        fp_takes_fdiv_hold;

    always_comb begin
        fp_wb_valid        = 1'b0;
        fp_wb_tag          = '0;
        fp_wb_data         = 64'd0;
        fp_wb_flg          = 5'd0;
        fp_takes_fdiv_hold = 1'b0;

        if (!flush_all) begin
            if (fma64_s9_r.valid) begin
                fp_wb_valid = 1'b1;
                fp_wb_tag   = fma64_s9_r;
                fp_wb_data  = fma64_fp;
                fp_wb_flg   = fma64_flg;
            end
            else if (fma32_s7_r.valid) begin
                fp_wb_valid = 1'b1;
                fp_wb_tag   = fma32_s7_r;
                fp_wb_data  = fma32_fp;
                fp_wb_flg   = fma32_flg;
            end
            else if (cvt_s4_r.valid && cvt_s4_r.rd_fp) begin
                fp_wb_valid = 1'b1;
                fp_wb_tag   = cvt_s4_r;
                fp_wb_data  = cvt_fp;
                fp_wb_flg   = cvt_flg;
            end
            else if (fmisc_s1_r.valid && fmisc_s1_r.rd_fp) begin
                fp_wb_valid       = 1'b1;
                fp_wb_tag.valid   = 1'b1;
                fp_wb_tag.rob_idx = fmisc_s1_r.rob_idx;
                fp_wb_tag.br_mask = fmisc_s1_r.br_mask;
                fp_wb_tag.rd_wr   = fmisc_s1_r.rd_wr;
                fp_wb_tag.rd_fp   = 1'b1;
                fp_wb_tag.prd     = fmisc_s1_r.prd;
                fp_wb_data        = fmisc_s1_r.fp_res;
                fp_wb_flg         = fmisc_s1_r.flg;
            end
            else if (fdiv_hold_valid_r) begin
                fp_wb_valid        = 1'b1;
                fp_wb_tag          = fdiv_hold_tag_r;
                fp_wb_data         = fdiv_hold_res_r;
                fp_wb_flg          = fdiv_hold_flg_r;
                fp_takes_fdiv_hold = 1'b1;
            end
        end
    end

    // Pipe 3 Int-destination result (always lands in fpu_int_hold_r -> cuts fmisc_s1/cvt_s4 off WP2 & IQs!)
    logic        fpu_int_live_valid;
    fpipe_tag_t  fpu_int_live_tag;
    logic [31:0] fpu_int_live_data;
    logic [4:0]  fpu_int_live_flg;

    always_comb begin
        fpu_int_live_valid = 1'b0;
        fpu_int_live_tag   = '0;
        fpu_int_live_data  = 32'd0;
        fpu_int_live_flg   = 5'd0;
        if (!flush_all) begin
            if (cvt_s4_r.valid && !cvt_s4_r.rd_fp && !(br_resolve_misp && cvt_s4_r.br_mask[br_resolve_ckpt])) begin
                fpu_int_live_valid = 1'b1;
                fpu_int_live_tag   = cvt_s4_r;
                fpu_int_live_data  = cvt_int;
                fpu_int_live_flg   = cvt_flg;
            end
            else if (fmisc_s1_r.valid && !fmisc_s1_r.rd_fp && !(br_resolve_misp && fmisc_s1_r.br_mask[br_resolve_ckpt])) begin
                fpu_int_live_valid       = 1'b1;
                fpu_int_live_tag.valid   = 1'b1;
                fpu_int_live_tag.rob_idx = fmisc_s1_r.rob_idx;
                fpu_int_live_tag.br_mask = fmisc_s1_r.br_mask;
                fpu_int_live_tag.rd_wr   = fmisc_s1_r.rd_wr;
                fpu_int_live_tag.rd_fp   = 1'b0;
                fpu_int_live_tag.prd     = fmisc_s1_r.prd;
                fpu_int_live_data        = fmisc_s1_r.int_res;
                fpu_int_live_flg         = fmisc_s1_r.flg;
            end
        end
    end

    // ---- Pipe 2: Out-of-Order LSU Instance ----
    logic               lsu_wb_valid;
    logic               lsu_wb_rf_valid;
    logic               lsu_early_int_v;
    logic               lsu_early_fp_v;
    logic [PRF_W-1:0]   lsu_early_prd;
    logic [ROB_W-1:0]   lsu_wb_rob_idx;
    logic               lsu_wb_rd_wr;
    logic               lsu_wb_rd_fp;
    logic [PRF_W-1:0]   lsu_wb_prd;
    logic [31:0]        lsu_wb_int_data;
    logic [63:0]        lsu_wb_fp_data;
    logic               lsu_wb_is_trap;
    logic [31:0]        lsu_wb_trap_cause;
    logic [31:0]        lsu_wb_trap_val;
    logic               lsu_wb_mem_comp;
    logic [31:0]        lsu_wb_mem_addr;
    logic [3:0]         lsu_wb_mem_rmask;
    logic [3:0]         lsu_wb_mem_wmask;
    logic [31:0]        lsu_wb_mem_rval;
    logic [31:0]        lsu_wb_mem_wval;

    logic               st_done_valid;
    logic [ROB_W-1:0]   st_done_rob_idx;
    logic               st_done_is_trap;
    logic [31:0]        st_done_trap_cause;
    logic [31:0]        st_done_trap_val;
    logic [31:0]        st_done_addr;
    logic [3:0]         st_done_wmask;
    logic [31:0]        st_done_wval;

    // Wakeup signals for LSU: [0..2]=PRF writes, [3..4]=EX0/EX1 ALU early (AGU rs1 only); [5]=unused
    logic [5:0]         lsu_iwake_v;
    logic [PRF_W-1:0]   lsu_iwake_t [6];
    logic [2:0]         lsu_fwake_v;
    logic [PRF_W-1:0]   lsu_fwake_t [3];

    assign lsu_iwake_v[0] = iprf_we[0];
    assign lsu_iwake_v[1] = iprf_we[1];
    assign lsu_iwake_v[2] = iprf_we[2];
    assign lsu_iwake_v[3] = ex0_live && (ex0_r.unit == EU_ALU) && ex0_r.rd_wr && (ex0_r.prd != 6'd0);
    assign lsu_iwake_v[4] = ex1_live && (ex1_r.unit == EU_ALU) && ex1_r.rd_wr && (ex1_r.prd != 6'd0);
    assign lsu_iwake_v[5] = 1'b0;
    assign lsu_iwake_t[0] = iprf_waddr[0];
    assign lsu_iwake_t[1] = iprf_waddr[1];
    assign lsu_iwake_t[2] = iprf_waddr[2];
    assign lsu_iwake_t[3] = ex0_r.prd;
    assign lsu_iwake_t[4] = ex1_r.prd;
    assign lsu_iwake_t[5] = '0;
    assign lsu_fwake_v    = {1'b0, fprf_we};
    assign lsu_fwake_t[0] = fprf_waddr[0];
    assign lsu_fwake_t[1] = fprf_waddr[1];
    assign lsu_fwake_t[2] = '0;

    // Pure-FF WB0/WB1 bypass into LSU AGU RF read (saves 1 cycle on ALU -> Load/Store address;
    // store data reads directly from PRF with zero bypass mux!)
    logic [31:0] lsu_agu_rdata_byp;
    assign lsu_agu_rdata_byp =
        (wb0_live && wb0_r.rd_wr && (wb0_r.prd != 6'd0) && (wb0_r.prd == lsu_agu_raddr)) ? wb0_r.data :
        (wb1_live && wb1_r.rd_wr && (wb1_r.prd != 6'd0) && (wb1_r.prd == lsu_agu_raddr)) ? wb1_r.data :
        iprf_rdata[4];

    logic [PRF_W-1:0] lsu_std_fraddr;
    assign fprf_raddr[3] = lsu_std_fraddr;

    vortex_o_lsu u_lsu (
        .clk                (clk),
        .n_rst              (n_rst),
        .disp_lq_en         (disp_lq_en),
        .disp_lq_in         (disp_lq_in),
        .disp_sq_en         (disp_sq_en),
        .disp_sq_in         (disp_sq_in),
        .lq_free_cnt        (lq_free_cnt),
        .sq_free_cnt        (sq_free_cnt),
        .lq_free_ge1        (lq_free_ge1),
        .lq_free_ge2        (lq_free_ge2),
        .sq_free_ge1        (sq_free_ge1),
        .sq_free_ge2        (sq_free_ge2),
        .lq_tail_out        (lq_tail_cur),
        .sq_tail_out        (sq_tail_cur),
        .int_wake_valid     (lsu_iwake_v),
        .int_wake_tag       (lsu_iwake_t),
        .fp_wake_valid      (lsu_fwake_v),
        .fp_wake_tag        (lsu_fwake_t),
        .agu_block          (1'b0),
        .std_int_block      (1'b0),
        .fast_wb_block      (serial_csr_go_r),
        .agu_iprf_raddr     (lsu_agu_raddr),
        .agu_iprf_rdata     (lsu_agu_rdata_byp),
        .std_iprf_raddr     (lsu_std_iraddr),
        .std_iprf_rdata     (iprf_rdata[5]),
        .std_fprf_raddr     (lsu_std_fraddr),
        .std_fprf_rdata     (fprf_rdata[3]),
        .rob_head           (rob_head_r[ROB_W-1:0]),
        .block_nonspec      (irq_pending_r),
        .commit_lq_pop      (commit_lq_pop),
        .commit_sq_mark     (commit_sq_mark),
        .commit_sq_idx      (commit_sq_idx),
        .commit_rob_idx     (commit_rob_idx),
        .sq_empty           (sq_empty),
        .sq_has_committed   (sq_has_committed),
        .dc_nonspec_busy    (lsu_nonspec_busy),
        .dc_busy_out        (lsu_dc_busy),
        .br_ok              (br_resolve_ok),
        .br_ok_ckpt         (br_resolve_ckpt),
        .br_misp            (br_resolve_misp),
        .br_misp_ckpt       (br_resolve_ckpt),
        .recover_lq_tail    (ckpts[br_resolve_ckpt].lq_tail),
        .recover_sq_tail    (ckpts[br_resolve_ckpt].sq_tail),
        .flush_all          (flush_all),
        .wb_valid           (lsu_wb_valid),
        .wb_rf_valid        (lsu_wb_rf_valid),
        .wb_early_int_valid (lsu_early_int_v),
        .wb_early_fp_valid  (lsu_early_fp_v),
        .wb_early_prd       (lsu_early_prd),
        .wb_rob_idx         (lsu_wb_rob_idx),
        .wb_rd_wr           (lsu_wb_rd_wr),
        .wb_rd_fp           (lsu_wb_rd_fp),
        .wb_prd             (lsu_wb_prd),
        .wb_int_data        (lsu_wb_int_data),
        .wb_fp_data         (lsu_wb_fp_data),
        .wb_is_trap         (lsu_wb_is_trap),
        .wb_trap_cause      (lsu_wb_trap_cause),
        .wb_trap_val        (lsu_wb_trap_val),
        .wb_mem_comp        (lsu_wb_mem_comp),
        .wb_mem_addr        (lsu_wb_mem_addr),
        .wb_mem_rmask       (lsu_wb_mem_rmask),
        .wb_mem_wmask       (lsu_wb_mem_wmask),
        .wb_mem_rval        (lsu_wb_mem_rval),
        .wb_mem_wval        (lsu_wb_mem_wval),
        .st_done_valid      (st_done_valid),
        .st_done_rob_idx    (st_done_rob_idx),
        .st_done_is_trap    (st_done_is_trap),
        .st_done_trap_cause (st_done_trap_cause),
        .st_done_trap_val   (st_done_trap_val),
        .st_done_addr       (st_done_addr),
        .st_done_wmask      (st_done_wmask),
        .st_done_wval       (st_done_wval),
        .dc_req_valid       (dc_req_valid),
        .dc_req_op          (dc_req_op),
        .dc_req_size        (dc_req_size),
        .dc_req_unsigned    (dc_req_unsigned),
        .dc_req_amo_op      (dc_req_amo_op),
        .dc_req_addr        (dc_req_addr),
        .dc_req_wdata       (dc_req_wdata),
        .dc_req_ready       (dc_req_ready),
        .dc_resp_valid      (dc_resp_valid),
        .dc_resp_rdata      (dc_resp_rdata),
        .dc_resp_error      (dc_resp_error)
    );

    // =========================================================================
    // 4. PRF Writeback Port Muxes (Int WP0/WP1/WP2, FP WP0/WP1)
    // =========================================================================
    // WP2 Arbitration: Serial CSR commit > LSU Int Load/SC/AMO > FPU Int hold > FPU Int live
    logic        serial_csr_wb_valid;
    logic [PRF_W-1:0] serial_csr_wb_prd;
    logic [31:0] serial_csr_wb_data;

    logic        wp2_takes_lsu;
    logic        wp2_takes_fpu_hold;
    logic        wp2_takes_fpu_live;
    logic        fpu_int_wb_done;
    fpipe_tag_t  fpu_int_wb_tag;
    logic [4:0]  fpu_int_wb_flg;

    always_comb begin
        wp2_takes_lsu      = 1'b0;
        wp2_takes_fpu_hold = 1'b0;
        wp2_takes_fpu_live = 1'b0;
        fpu_int_wb_done    = 1'b0;
        fpu_int_wb_tag     = '0;
        fpu_int_wb_flg     = 5'd0;

        // Int WP0: Pipe 0 (WB0 pure FF -> u_iprf/bank0)
        iprf_we[0]    = wb0_live && wb0_r.rd_wr && (wb0_r.prd != 6'd0);
        iprf_waddr[0] = wb0_r.prd;
        iprf_wdata[0] = wb0_r.data;

        // Int WP1: Pipe 1 (ALU1 / CLMUL / MUL / DIV)
        iprf_we[1]    = p1_wb_valid && p1_wb_tag.rd_wr && (p1_wb_tag.prd != 6'd0);
        iprf_waddr[1] = p1_wb_tag.prd;
        iprf_wdata[1] = p1_wb_data;

        // Int WP2: CSR / LSU Int / FPU Int
        iprf_we[2]    = 1'b0;
        iprf_waddr[2] = 6'd0;
        iprf_wdata[2] = 32'd0;

        if (serial_csr_wb_valid) begin
            iprf_we[2]    = (serial_csr_wb_prd != 6'd0);
            iprf_waddr[2] = serial_csr_wb_prd;
            iprf_wdata[2] = serial_csr_wb_data;
        end
        else if (lsu_wb_rf_valid && lsu_wb_rd_wr && !lsu_wb_rd_fp) begin
            wp2_takes_lsu = 1'b1;
            iprf_we[2]    = (lsu_wb_prd != 6'd0);
            iprf_waddr[2] = lsu_wb_prd;
            iprf_wdata[2] = lsu_wb_int_data;
        end
        else if (fpu_int_hold_valid_r && !flush_all) begin
            wp2_takes_fpu_hold = 1'b1;
            fpu_int_wb_done    = 1'b1;
            fpu_int_wb_tag     = fpu_int_hold_tag_r;
            fpu_int_wb_flg     = fpu_int_hold_flg_r;
            iprf_we[2]         = fpu_int_hold_tag_r.rd_wr && (fpu_int_hold_tag_r.prd != 6'd0);
            iprf_waddr[2]      = fpu_int_hold_tag_r.prd;
            iprf_wdata[2]      = fpu_int_hold_res_r;
        end

        // FP WP0: LSU FP Load (pure-FF lsu_wb_rf_valid severs br_misp/br_mask from wakeup!)
        fprf_we[0]    = lsu_wb_rf_valid && lsu_wb_rd_wr && lsu_wb_rd_fp;
        fprf_waddr[0] = lsu_wb_prd;
        fprf_wdata[0] = lsu_wb_fp_data;

        // FP WP1: FPU Pipe 3
        fprf_we[1]    = fp_wb_valid && fp_wb_tag.rd_wr && fp_wb_tag.rd_fp;
        fprf_waddr[1] = fp_wb_tag.prd;
        fprf_wdata[1] = fp_wb_data;
    end

    // =========================================================================
    // 5. Issue Queue Select (Independent Parallel IIQ0 + IIQ1 + FIQ) + Fast Wakeup
    // =========================================================================
    logic              sel_p0_hit;
    logic [IIQ0_W-1:0] sel_p0_idx;
    logic              sel_p1_hit;
    logic [IIQ1_W-1:0] sel_p1_idx;
    logic              sel_fp_hit;
    logic [FIQ_W-1:0]  sel_fp_idx;

    always_comb begin
        sel_p0_hit = 1'b0;
        sel_p0_idx = '0;
        sel_p1_hit = 1'b0;
        sel_p1_idx = '0;
        sel_fp_hit = 1'b0;
        sel_fp_idx = '0;

        // Pipe 0: independent 6-entry IIQ0 scan (0 dependency on sel_p1 or br_resolve_misp!)
        for (int i = 0; i < IIQ0_SIZE; i++) begin
            if (!sel_p0_hit && iiq0[i].valid && iiq0[i].rs1_rdy && iiq0[i].rs2_rdy) begin
                sel_p0_hit = 1'b1;
                sel_p0_idx = IIQ0_W'(i);
            end
        end

        // Pipe 1: independent 6-entry IIQ1 scan in parallel with Pipe 0!
        for (int i = 0; i < IIQ1_SIZE; i++) begin
            logic can_p1;
            can_p1 = 1'b0;
            if (iiq1[i].valid && iiq1[i].rs1_rdy && iiq1[i].rs2_rdy) begin
                case (iiq1[i].unit)
                    EU_ALU:   begin can_p1 = !p1_wb_sched_r[0]; end
                    EU_CLMUL: begin can_p1 = !p1_wb_sched_r[0]; end
                    EU_MUL:   begin can_p1 = !p1_wb_sched_r[1]; end
                    EU_DIV:   begin can_p1 = !div_tag_r.valid && !div_hold_valid_r && !div_busy &&
                                             !(rr1_r.valid && (rr1_r.unit == EU_DIV)) &&
                                             !(ex1_r.valid && (ex1_r.unit == EU_DIV)); end
                    default:  begin can_p1 = 1'b0; end
                endcase
            end
            if (!sel_p1_hit && can_p1) begin
                sel_p1_hit = 1'b1;
                sel_p1_idx = IIQ1_W'(i);
            end
        end

        // Pipe 3 (FPU): lowest-index ready FIQ entry respecting fp_wb_sched_r & fpu_int_busy!
        for (int i = 0; i < FIQ_SIZE; i++) begin
            logic can_fp;
            logic fpu_int_busy;
            fpu_int_busy = fpu_int_hold_valid_r ||
                           (frr_r.valid && !frr_r.rd_fp && (frr_r.unit inside {EU_FPU_MISC, EU_FPU_CVT})) ||
                           (fex_r.valid && !fex_r.rd_fp) ||
                           (fmisc_s1_r.valid && !fmisc_s1_r.rd_fp) ||
                           (cvt_s1_r.valid && !cvt_s1_r.rd_fp) ||
                           (cvt_s2_r.valid && !cvt_s2_r.rd_fp) ||
                           (cvt_s3_r.valid && !cvt_s3_r.rd_fp) ||
                           (cvt_s4_r.valid && !cvt_s4_r.rd_fp);
            can_fp = 1'b0;
            if (fiq[i].valid && fiq[i].rs1_rdy && fiq[i].rs2_rdy && fiq[i].rs3_rdy &&
                !(br_resolve_misp && fiq[i].br_mask[br_resolve_ckpt])) begin
                case (fiq[i].unit)
                    EU_FPU_MISC: begin
                        can_fp = fiq[i].rd_fp ? !fp_wb_sched_r[2] : !fpu_int_busy;
                    end
                    EU_FPU_CVT: begin
                        can_fp = fiq[i].rd_fp ? !fp_wb_sched_r[4] : !fpu_int_busy;
                    end
                    EU_FPU_FMA32: begin
                        can_fp = !fp_wb_sched_r[7];
                    end
                    EU_FPU_FMA64: begin
                        can_fp = !fp_wb_sched_r[9];
                    end
                    EU_FPU_DIVSQRT: begin
                        can_fp = !fdiv_tag_r.valid && !fdiv_hold_valid_r && !fdiv_busy &&
                                 !(frr_r.valid && (frr_r.unit == EU_FPU_DIVSQRT));
                    end
                    default: begin
                        can_fp = 1'b0;
                    end
                endcase
            end
            if (!sel_fp_hit && can_fp) begin
                sel_fp_hit = 1'b1;
                sel_fp_idx = FIQ_W'(i);
            end
        end
    end

    // Worker DIVSQRT arbitration is handled cleanly via w_fdiv_want -> clients[0].fdiv_busy.
    assign fpu_req_fdiv_reserve = 1'b0;

    // Fast IQ Wakeup Buses (early wakeup for 0-bubble EX->EX ALU0/ALU1/CLMUL/MUL, FPU->Int & FPU!)
    logic [7:0]       iq_iwake_v;
    logic [PRF_W-1:0] iq_iwake_t [8];
    logic [5:0]       iq_fwake_v;
    logic [PRF_W-1:0] iq_fwake_t [6];

    always_comb begin
        logic fex_int_wake;
        logic cvt_int_wake;
        fex_int_wake = fex_live && fex_r.rd_wr && !fex_r.rd_fp && (fex_r.prd != 6'd0);
        cvt_int_wake = cvt_s3_r.valid && cvt_s3_r.rd_wr && !cvt_s3_r.rd_fp && (cvt_s3_r.prd != 6'd0);

        // Int IQ wakeups:
        // [0..2]: actual PRF writes (covers LSU, DIV, FPU_INT, CSR, FIQ int-src, plus safety net!)
        iq_iwake_v[0] = iprf_we[0]; iq_iwake_t[0] = iprf_waddr[0];
        iq_iwake_v[1] = iprf_we[1]; iq_iwake_t[1] = iprf_waddr[1];
        iq_iwake_v[2] = iprf_we[2]; iq_iwake_t[2] = iprf_waddr[2];
        // [3]: Pipe 0 speculative 1-cycle wakeup (6:1 mux from IIQ0)
        iq_iwake_v[3] = sel_p0_hit && iiq0[sel_p0_idx].rd_wr && (iiq0[sel_p0_idx].prd != 6'd0);
        iq_iwake_t[3] = iiq0[sel_p0_idx].prd;
        // [4]: Pipe 1 speculative 1-cycle wakeup (parallel 6:1 mux from IIQ1)
        iq_iwake_v[4] = sel_p1_hit && (iiq1[sel_p1_idx].unit == EU_ALU) && iiq1[sel_p1_idx].rd_wr && (iiq1[sel_p1_idx].prd != 6'd0);
        iq_iwake_t[4] = iiq1[sel_p1_idx].prd;
        // [5]: MUL early wakeup on EX1 -> dependent in RR bypasses WB1 (mul_s2_r) 2 cycles later!
        iq_iwake_v[5] = ex1_live && (ex1_r.unit == EU_MUL) && ex1_r.rd_wr && (ex1_r.prd != 6'd0);
        iq_iwake_t[5] = ex1_r.prd;
        // [6]: CLMUL early wakeup on RR1 -> dependent in RR bypasses WB1 (clmul_s1_r) 2 cycles later!
        iq_iwake_v[6] = rr1_live && (rr1_r.unit == EU_CLMUL) && rr1_r.rd_wr && (rr1_r.prd != 6'd0);
        iq_iwake_t[6] = rr1_r.prd;
        // [7]: FPU->Int early wakeup (fex_r/cvt_s3_r -> dependent in RR bypasses pure-FF fpu_int_hold_r, -2 cycles!)
        iq_iwake_v[7] = fex_int_wake || cvt_int_wake;
        iq_iwake_t[7] = fex_int_wake ? fex_r.prd : cvt_s3_r.prd;

        // FP IQ wakeups (fire 1 cycle before FPRF write -> dependent enters FRR on WB cycle, reads FPRF next cycle!)
        iq_fwake_v[0] = fprf_we[0]; iq_fwake_t[0] = fprf_waddr[0];
        iq_fwake_v[1] = fprf_we[1]; iq_fwake_t[1] = fprf_waddr[1];
        iq_fwake_v[2] = fex_live && fex_r.rd_wr && fex_r.rd_fp;
        iq_fwake_t[2] = fex_r.prd;
        iq_fwake_v[3] = cvt_s3_r.valid && cvt_s3_r.rd_wr && cvt_s3_r.rd_fp;
        iq_fwake_t[3] = cvt_s3_r.prd;
        iq_fwake_v[4] = fma32_s6_r.valid && fma32_s6_r.rd_wr;
        iq_fwake_t[4] = fma32_s6_r.prd;
        iq_fwake_v[5] = fma64_s8_r.valid && fma64_s8_r.rd_wr;
        iq_fwake_t[5] = fma64_s8_r.prd;
    end

    // =========================================================================
    // 6. 2-Wide Rename & Dispatch Logic
    // =========================================================================
    // Free slot finders in IIQ0 (6), IIQ1 (6), & FIQ (6)
    logic              iiq0_free0_v, iiq0_free1_v;
    logic [IIQ0_W-1:0] iiq0_free0_i, iiq0_free1_i;
    logic              iiq1_free0_v, iiq1_free1_v;
    logic [IIQ1_W-1:0] iiq1_free0_i, iiq1_free1_i;
    logic              fiq_free0_v, fiq_free1_v;
    logic [FIQ_W-1:0]  fiq_free0_i, fiq_free1_i;
    logic              ckpt_free_v;
    logic [CKPT_W-1:0] ckpt_free_i;

    always_comb begin
        iiq0_free0_v = 1'b0; iiq0_free0_i = '0;
        iiq0_free1_v = 1'b0; iiq0_free1_i = '0;
        for (int i = 0; i < IIQ0_SIZE; i++) begin
            if (!iiq0_free0_v && !iiq0[i].valid) begin
                iiq0_free0_v = 1'b1;
                iiq0_free0_i = IIQ0_W'(i);
            end
        end
        for (int i = IIQ0_SIZE - 1; i >= 0; i--) begin
            if (!iiq0_free1_v && !iiq0[i].valid && (!iiq0_free0_v || (IIQ0_W'(i) != iiq0_free0_i))) begin
                iiq0_free1_v = 1'b1;
                iiq0_free1_i = IIQ0_W'(i);
            end
        end

        iiq1_free0_v = 1'b0; iiq1_free0_i = '0;
        iiq1_free1_v = 1'b0; iiq1_free1_i = '0;
        for (int i = 0; i < IIQ1_SIZE; i++) begin
            if (!iiq1_free0_v && !iiq1[i].valid) begin
                iiq1_free0_v = 1'b1;
                iiq1_free0_i = IIQ1_W'(i);
            end
        end
        for (int i = IIQ1_SIZE - 1; i >= 0; i--) begin
            if (!iiq1_free1_v && !iiq1[i].valid && (!iiq1_free0_v || (IIQ1_W'(i) != iiq1_free0_i))) begin
                iiq1_free1_v = 1'b1;
                iiq1_free1_i = IIQ1_W'(i);
            end
        end

        fiq_free0_v = 1'b0; fiq_free0_i = '0;
        fiq_free1_v = 1'b0; fiq_free1_i = '0;
        for (int i = 0; i < FIQ_SIZE; i++) begin
            if (!fiq_free0_v && !fiq[i].valid) begin
                fiq_free0_v = 1'b1;
                fiq_free0_i = FIQ_W'(i);
            end
        end
        for (int i = FIQ_SIZE - 1; i >= 0; i--) begin
            if (!fiq_free1_v && !fiq[i].valid && (!fiq_free0_v || (FIQ_W'(i) != fiq_free0_i))) begin
                fiq_free1_v = 1'b1;
                fiq_free1_i = FIQ_W'(i);
            end
        end

        ckpt_free_v = 1'b0; ckpt_free_i = '0;
        for (int c = 0; c < CKPT_NUM; c++) begin
            if (!ckpt_free_v && !ckpt_valid_r[c]) begin
                ckpt_free_v = 1'b1;
                ckpt_free_i = CKPT_W'(c);
            end
        end
    end

    // Pre-decoded pure-FF classification flags from Rename head (0 uop decode in Rename!)
    logic [1:0] rn_is_serial;
    logic [1:0] rn_is_p0_only;
    logic [1:0] rn_is_p1_only;
    logic [1:0] rn_is_alu;
    logic [1:0] rn_to_iiq0;
    logic [1:0] rn_to_iiq1;
    logic [1:0] rn_is_fiq;
    logic [1:0] rn_is_lq;
    logic [1:0] rn_is_sq;
    logic [1:0] rn_need_ckpt;
    logic [1:0] rn_alloc_int;
    logic [1:0] rn_alloc_fp;

    logic [PRF_W:0] int_fl_free_cnt;
    logic [PRF_W:0] fp_fl_free_cnt;
    assign int_fl_free_cnt = int_fl_tail - int_fl_shead;
    assign fp_fl_free_cnt  = fp_fl_tail  - fp_fl_shead;

    logic [2:0] iiq0_occ, iiq1_occ;
    always_comb begin
        iiq0_occ = 3'd0;
        iiq1_occ = 3'd0;
        for (int i = 0; i < IIQ0_SIZE; i++) begin
            iiq0_occ = iiq0_occ + {2'd0, iiq0[i].valid};
        end
        for (int i = 0; i < IIQ1_SIZE; i++) begin
            iiq1_occ = iiq1_occ + {2'd0, iiq1[i].valid};
        end
    end

    always_comb begin
        for (int k = 0; k < 2; k++) begin
            rn_is_serial[k]  = rn_cls[k].is_serial;
            rn_is_p0_only[k] = rn_cls[k].is_p0_only;
            rn_is_p1_only[k] = rn_cls[k].is_p1_only;
            rn_is_alu[k]     = rn_cls[k].is_alu;
            rn_is_fiq[k]     = rn_cls[k].is_fiq;
            rn_is_lq[k]      = rn_cls[k].is_lq;
            rn_is_sq[k]      = rn_cls[k].is_sq;
            rn_need_ckpt[k]  = rn_cls[k].need_ckpt;
            rn_alloc_int[k]  = rn_cls[k].alloc_int;
            rn_alloc_fp[k]   = rn_cls[k].alloc_fp;
        end

        // Pure-FF ALU steering using pre-registered iiq_steer_q1_r + rn_cls (0 iiq0/1_free in steering!)
        rn_to_iiq0 = 2'b00;
        rn_to_iiq1 = 2'b00;
        if (rn_is_p0_only[0]) begin
            rn_to_iiq0[0] = 1'b1;
        end
        else if (rn_is_p1_only[0]) begin
            rn_to_iiq1[0] = 1'b1;
        end
        else if (rn_is_alu[0]) begin
            if (rn_slot[1].valid && rn_is_p0_only[1]) begin
                rn_to_iiq1[0] = 1'b1;
            end
            else if (rn_slot[1].valid && rn_is_p1_only[1]) begin
                rn_to_iiq0[0] = 1'b1;
            end
            else if (iiq_steer_q1_r) begin
                rn_to_iiq1[0] = 1'b1;
            end
            else begin
                rn_to_iiq0[0] = 1'b1;
            end
        end

        // Steer Slot 1 to the complementary queue when Slot 0 is also an IIQ op
        if (rn_is_p0_only[1]) begin
            rn_to_iiq0[1] = 1'b1;
        end
        else if (rn_is_p1_only[1]) begin
            rn_to_iiq1[1] = 1'b1;
        end
        else if (rn_is_alu[1]) begin
            if (rn_to_iiq0[0]) begin
                rn_to_iiq1[1] = 1'b1;
            end
            else if (rn_to_iiq1[0]) begin
                rn_to_iiq0[1] = 1'b1;
            end
            else if (iiq_steer_q1_r) begin
                rn_to_iiq1[1] = 1'b1;
            end
            else begin
                rn_to_iiq0[1] = 1'b1;
            end
        end
    end

    // Decide how many slots (0, 1, or 2) can dispatch this cycle!
    // Block ALL younger dispatch while serial_meta_r.valid is set (enforces strict RVWMO
    // FENCE / FENCE.I / CSR / MRET / WFI ordering — zero younger speculative loads past FENCE!).
    logic disp0_ok;
    logic disp1_ok;

    always_comb begin
        logic iiq0_ok, iiq1_ok, fiq_ok, ckpt_ok;
        logic ifl_ok, ffl_ok, lq_ok, sq_ok;
        iiq0_ok  = 1'b0;
        iiq1_ok  = 1'b0;
        fiq_ok   = 1'b0;
        ckpt_ok  = 1'b0;
        ifl_ok   = 1'b0;
        ffl_ok   = 1'b0;
        lq_ok    = 1'b0;
        sq_ok    = 1'b0;
        disp0_ok = 1'b0;
        disp1_ok = 1'b0;

        if (!backend_redirect && !halted_r && !wfi_sleep_r && !serial_meta_r.valid && rn_slot[0].valid) begin
            if (rob_free_ge1_r &&
                (!rn_alloc_int[0] || int_fl_ge1_r) &&
                (!rn_alloc_fp[0]  || fp_fl_ge1_r) &&
                (!rn_to_iiq0[0]   || iiq0_free0_v) &&
                (!rn_to_iiq1[0]   || iiq1_free0_v) &&
                (!rn_is_fiq[0]    || fiq_free0_v) &&
                (!rn_is_lq[0]     || lq_free_ge1) &&
                (!rn_is_sq[0]     || sq_free_ge1) &&
                (!rn_need_ckpt[0] || ckpt_free_v)) begin
                disp0_ok = 1'b1;
            end
        end

        // Slot 1 dispatches alongside Slot 0 unless either is serial or BOTH need checkpoints!
        if (disp0_ok && rn_slot[1].valid && !rn_is_serial[0] && !rn_is_serial[1] &&
            !(rn_need_ckpt[0] && rn_need_ckpt[1])) begin
            ifl_ok  = !rn_alloc_int[1] || (rn_alloc_int[0] ? int_fl_ge2_r : int_fl_ge1_r);
            ffl_ok  = !rn_alloc_fp[1]  || (rn_alloc_fp[0]  ? fp_fl_ge2_r  : fp_fl_ge1_r);
            lq_ok   = !rn_is_lq[1]     || (rn_is_lq[0]     ? lq_free_ge2  : lq_free_ge1);
            sq_ok   = !rn_is_sq[1]     || (rn_is_sq[0]     ? sq_free_ge2  : sq_free_ge1);
            iiq0_ok = !rn_to_iiq0[1]   || (rn_to_iiq0[0]   ? iiq0_free1_v : iiq0_free0_v);
            iiq1_ok = !rn_to_iiq1[1]   || (rn_to_iiq1[0]   ? iiq1_free1_v : iiq1_free0_v);
            fiq_ok  = !rn_is_fiq[1]    || (rn_is_fiq[0]    ? fiq_free1_v  : fiq_free0_v);
            ckpt_ok = !rn_need_ckpt[1] || ckpt_free_v;

            if (rob_free_ge2_r && ifl_ok && ffl_ok && iiq0_ok && iiq1_ok && fiq_ok && ckpt_ok && lq_ok && sq_ok) begin
                disp1_ok = 1'b1;
            end
        end
    end

    assign rn_consume_cnt = disp1_ok ? 2'd2 : (disp0_ok ? 2'd1 : 2'd0);

    // ---- Rename Mapping & Intra-Group Bypass (Slot 0 -> Slot 1) ----
    logic [PRF_W-1:0] d_prs1 [2], d_prs2 [2], d_prs3 [2];
    logic [1:0]       d_rs1_rdy, d_rs2_rdy, d_rs3_rdy;
    logic [PRF_W-1:0] d_int_prd [2], d_fp_prd [2];
    logic [PRF_W-1:0] d_prd [2], d_old_prd [2];
    logic [ROB_W-1:0] d_rob_idx [2];
    logic [LQ_W-1:0]  d_lq_idx [2];
    logic [SQ_W-1:0]  d_sq_idx [2];
    logic [SQ_W:0]    d_sq_color [2];
    logic [CKPT_NUM-1:0] d_br_mask [2];

    function automatic logic is_int_rdy_now(
        input logic [PRF_W-1:0] p,
        input logic [PRF_SIZE-1:0] rdy_map,
        input logic [2:0] we,
        input logic [PRF_W-1:0] wa [3]
    );
        if (p == 6'd0) return 1'b1;
        if (rdy_map[p]) return 1'b1;
        if (we[0] && (wa[0] == p)) return 1'b1;
        if (we[1] && (wa[1] == p)) return 1'b1;
        if (we[2] && (wa[2] == p)) return 1'b1;
        return 1'b0;
    endfunction

    function automatic logic is_fp_rdy_now(
        input logic [PRF_W-1:0] p,
        input logic [PRF_SIZE-1:0] rdy_map,
        input logic [1:0] we,
        input logic [PRF_W-1:0] wa [2]
    );
        if (rdy_map[p]) return 1'b1;
        if (we[0] && (wa[0] == p)) return 1'b1;
        if (we[1] && (wa[1] == p)) return 1'b1;
        return 1'b0;
    endfunction

    always_comb begin
        logic [PRF_W-1:0] int_shead_p1, fp_shead_p1;
        logic [PRF_W-1:0] int_fl_s0, int_fl_s1;
        logic [PRF_W-1:0] fp_fl_s0, fp_fl_s1;
        logic [PRF_W-1:0] p0_int_alloc, p1_int_alloc;
        logic [PRF_W-1:0] p0_fp_alloc, p1_fp_alloc;
        logic [CKPT_NUM-1:0] base_bmask;

        base_bmask   = cur_br_mask_r;
        if (br_resolve_ok) begin
            base_bmask[br_resolve_ckpt] = 1'b0;
        end

        int_shead_p1 = int_fl_shead[PRF_W-1:0] + PRF_W'(1);
        fp_shead_p1  = fp_fl_shead[PRF_W-1:0] + PRF_W'(1);
        int_fl_s0    = int_fl[int_fl_shead[PRF_W-1:0]];
        int_fl_s1    = int_fl[int_shead_p1];
        fp_fl_s0     = fp_fl[fp_fl_shead[PRF_W-1:0]];
        fp_fl_s1     = fp_fl[fp_shead_p1];
        p0_int_alloc = int_fl_s0;
        p1_int_alloc = rn_alloc_int[0] ? int_fl_s1 : int_fl_s0;
        p0_fp_alloc  = fp_fl_s0;
        p1_fp_alloc  = rn_alloc_fp[0] ? fp_fl_s1 : fp_fl_s0;

        d_int_prd[0] = p0_int_alloc;
        d_int_prd[1] = p1_int_alloc;
        d_fp_prd[0]  = p0_fp_alloc;
        d_fp_prd[1]  = p1_fp_alloc;

        // Slot 0 rename (parallel Int/FP RAT->rdy lookup avoids 2:1 mux before 64:1 rdy!)
        d_rob_idx[0]  = rob_tail_r[ROB_W-1:0];
        d_lq_idx[0]   = lq_tail_cur[LQ_W-1:0];
        d_sq_idx[0]   = sq_tail_cur[SQ_W-1:0];
        d_sq_color[0] = sq_tail_cur;
        d_br_mask[0]  = base_bmask;

        d_prs1[0]    = rn_uop[0].rs1_fp ? fp_srat[rn_uop[0].rs1] : int_srat[rn_uop[0].rs1];
        d_prs2[0]    = rn_uop[0].rs2_fp ? fp_srat[rn_uop[0].rs2] : int_srat[rn_uop[0].rs2];
        d_prs3[0]    = fp_srat[rn_uop[0].rs3];
        d_rs1_rdy[0] = !rn_uop[0].use_rs1 ? 1'b1 :
                       (rn_uop[0].rs1_fp ? is_fp_rdy_now(fp_srat[rn_uop[0].rs1], fprf_rdy, fprf_we, fprf_waddr)
                                         : is_int_rdy_now(int_srat[rn_uop[0].rs1], iprf_rdy, iprf_we, iprf_waddr));
        d_rs2_rdy[0] = !rn_uop[0].use_rs2 ? 1'b1 :
                       (rn_uop[0].rs2_fp ? is_fp_rdy_now(fp_srat[rn_uop[0].rs2], fprf_rdy, fprf_we, fprf_waddr)
                                         : is_int_rdy_now(int_srat[rn_uop[0].rs2], iprf_rdy, iprf_we, iprf_waddr));
        d_rs3_rdy[0] = !rn_uop[0].use_rs3 ? 1'b1 :
                       is_fp_rdy_now(fp_srat[rn_uop[0].rs3], fprf_rdy, fprf_we, fprf_waddr);

        d_prd[0]     = rn_alloc_int[0] ? p0_int_alloc : (rn_alloc_fp[0] ? p0_fp_alloc : 6'd0);
        d_old_prd[0] = rn_alloc_int[0] ? int_srat[rn_uop[0].rd] : (rn_alloc_fp[0] ? fp_srat[rn_uop[0].rd] : 6'd0);

        // Slot 1 rename (with intra-group bypass from Slot 0!)
        d_rob_idx[1]  = ROB_W'(rob_tail_r + (ROB_W+1)'(1));
        d_lq_idx[1]   = LQ_W'(lq_tail_cur + (LQ_W+1)'(rn_is_lq[0] ? 1 : 0));
        d_sq_idx[1]   = SQ_W'(sq_tail_cur + (SQ_W+1)'(rn_is_sq[0] ? 1 : 0));
        d_sq_color[1] = sq_tail_cur + (SQ_W+1)'(rn_is_sq[0] ? 1 : 0);
        d_br_mask[1]  = base_bmask | (rn_need_ckpt[0] ? (CKPT_NUM'(1) << ckpt_free_i) : '0);

        d_prs1[1]    = rn_uop[1].rs1_fp ? fp_srat[rn_uop[1].rs1] : int_srat[rn_uop[1].rs1];
        d_prs2[1]    = rn_uop[1].rs2_fp ? fp_srat[rn_uop[1].rs2] : int_srat[rn_uop[1].rs2];
        d_prs3[1]    = fp_srat[rn_uop[1].rs3];
        d_rs1_rdy[1] = !rn_uop[1].use_rs1 ? 1'b1 :
                       (rn_uop[1].rs1_fp ? is_fp_rdy_now(fp_srat[rn_uop[1].rs1], fprf_rdy, fprf_we, fprf_waddr)
                                         : is_int_rdy_now(int_srat[rn_uop[1].rs1], iprf_rdy, iprf_we, iprf_waddr));
        d_rs2_rdy[1] = !rn_uop[1].use_rs2 ? 1'b1 :
                       (rn_uop[1].rs2_fp ? is_fp_rdy_now(fp_srat[rn_uop[1].rs2], fprf_rdy, fprf_we, fprf_waddr)
                                         : is_int_rdy_now(int_srat[rn_uop[1].rs2], iprf_rdy, iprf_we, iprf_waddr));
        d_rs3_rdy[1] = !rn_uop[1].use_rs3 ? 1'b1 :
                       is_fp_rdy_now(fp_srat[rn_uop[1].rs3], fprf_rdy, fprf_we, fprf_waddr);

        if (rn_alloc_int[0]) begin
            if (rn_uop[1].use_rs1 && !rn_uop[1].rs1_fp && (rn_uop[1].rs1 == rn_uop[0].rd)) begin
                d_prs1[1]    = p0_int_alloc;
                d_rs1_rdy[1] = 1'b0;
            end
            if (rn_uop[1].use_rs2 && !rn_uop[1].rs2_fp && (rn_uop[1].rs2 == rn_uop[0].rd)) begin
                d_prs2[1]    = p0_int_alloc;
                d_rs2_rdy[1] = 1'b0;
            end
        end
        if (rn_alloc_fp[0]) begin
            if (rn_uop[1].use_rs1 && rn_uop[1].rs1_fp && (rn_uop[1].rs1 == rn_uop[0].rd)) begin
                d_prs1[1]    = p0_fp_alloc;
                d_rs1_rdy[1] = 1'b0;
            end
            if (rn_uop[1].use_rs2 && rn_uop[1].rs2_fp && (rn_uop[1].rs2 == rn_uop[0].rd)) begin
                d_prs2[1]    = p0_fp_alloc;
                d_rs2_rdy[1] = 1'b0;
            end
            if (rn_uop[1].use_rs3 && (rn_uop[1].rs3 == rn_uop[0].rd)) begin
                d_prs3[1]    = p0_fp_alloc;
                d_rs3_rdy[1] = 1'b0;
            end
        end

        d_prd[1] = rn_alloc_int[1] ? p1_int_alloc : (rn_alloc_fp[1] ? p1_fp_alloc : 6'd0);
        if (rn_alloc_int[1]) begin
            d_old_prd[1] = (rn_alloc_int[0] && (rn_uop[1].rd == rn_uop[0].rd)) ? p0_int_alloc : int_srat[rn_uop[1].rd];
        end
        else if (rn_alloc_fp[1]) begin
            d_old_prd[1] = (rn_alloc_fp[0] && (rn_uop[1].rd == rn_uop[0].rd)) ? p0_fp_alloc : fp_srat[rn_uop[1].rd];
        end
        else begin
            d_old_prd[1] = 6'd0;
        end
    end

    // Drive LSU Dispatch Entries directly by slot index (0=Slot 0, 1=Slot 1 — zero 2:1 slot mux!)
    always_comb begin
        disp_lq_en[0] = disp0_ok && rn_is_lq[0];
        disp_lq_en[1] = disp1_ok && rn_is_lq[1];
        disp_sq_en[0] = disp0_ok && rn_is_sq[0];
        disp_sq_en[1] = disp1_ok && rn_is_sq[1];

        for (int k = 0; k < 2; k++) begin
            disp_lq_in[k]              = '0;
            disp_lq_in[k].valid        = 1'b1;
            disp_lq_in[k].rob_idx      = d_rob_idx[k];
            disp_lq_in[k].br_mask      = d_br_mask[k];
            disp_lq_in[k].sq_color     = d_sq_color[k];
            disp_lq_in[k].lsu_op       = rn_uop[k].lsu_op;
            disp_lq_in[k].lsu_size     = rn_uop[k].lsu_size;
            disp_lq_in[k].lsu_unsigned = rn_uop[k].lsu_unsigned;
            disp_lq_in[k].amo_op       = rn_uop[k].amo_op;
            disp_lq_in[k].imm          = rn_uop[k].imm;
            disp_lq_in[k].prs1         = d_prs1[k];
            disp_lq_in[k].rs1_rdy      = d_rs1_rdy[k];
            disp_lq_in[k].use_rs2      = (rn_uop[k].lsu_op == LSU_AMO);
            disp_lq_in[k].prs2         = d_prs2[k];
            disp_lq_in[k].rs2_rdy      = d_rs2_rdy[k];
            disp_lq_in[k].rd_wr        = rn_uop[k].rd_wr;
            disp_lq_in[k].rd_fp        = rn_uop[k].rd_fp;
            disp_lq_in[k].prd          = d_prd[k];

            disp_sq_in[k]          = '0;
            disp_sq_in[k].valid    = 1'b1;
            disp_sq_in[k].rob_idx  = d_rob_idx[k];
            disp_sq_in[k].br_mask  = d_br_mask[k];
            disp_sq_in[k].lsu_op   = rn_uop[k].lsu_op;
            disp_sq_in[k].lsu_size = rn_uop[k].lsu_size;
            disp_sq_in[k].imm      = rn_uop[k].imm;
            disp_sq_in[k].prs1     = d_prs1[k];
            disp_sq_in[k].rs1_rdy  = d_rs1_rdy[k];
            disp_sq_in[k].rs2_fp   = rn_uop[k].rs2_fp;
            disp_sq_in[k].prs2     = d_prs2[k];
            disp_sq_in[k].rs2_rdy  = d_rs2_rdy[k];
            disp_sq_in[k].rd_wr    = rn_uop[k].rd_wr;
            disp_sq_in[k].prd      = d_prd[k];
        end
    end

    // =========================================================================
    // 7. 2-Wide ROB Commit + Serialized Execution + Traps / Interrupts / WFI
    // =========================================================================
    logic [ROB_W-1:0] h0_idx, h1_idx;
    rob_entry_t       h0, h1;
    assign h0_idx = rob_head_r[ROB_W-1:0];
    assign h1_idx = ROB_W'(rob_head_r + (ROB_W+1)'(1));
    assign h0     = rob[h0_idx];
    assign h1     = rob[h1_idx];

    // Interrupt taken cleanly at ROB head when no committed stores are pending in SQ
    logic rob_irq_take;
    logic wfi_wake_irq;
    logic wfi_wake_resume;

    assign wfi_wake_irq    = !flush_all_r && wfi_sleep_r && !halted_r && irq_pending_r && !sq_has_committed && !lsu_nonspec_busy;
    assign wfi_wake_resume = !flush_all_r && wfi_sleep_r && !halted_r && wfi_wakeup && !irq_pending_r && !sq_has_committed && !lsu_nonspec_busy;
    assign rob_irq_take    = !flush_all_r && !serial_csr_go_r && !wfi_sleep_r && !halted_r && h0.valid && irq_pending_r && !sq_has_committed && !lsu_nonspec_busy && !h0_nonspec_done_r;

    // Serialized op at ROB head using pre-decoded 1-bit flags in serial_meta_r!
    logic h0_serial_ready;
    logic h0_is_csr;
    logic h0_is_fence;
    logic h0_is_fence_i;
    logic h0_is_mret;
    logic h0_is_wfi;
    logic h0_is_ecall;
    logic h0_is_ebreak;
    logic h0_wfi_halt;

    assign h0_serial_ready = !flush_all_r && !wfi_sleep_r && !halted_r && !rob_irq_take && h0.valid && h0.is_serial && !sq_has_committed && !lsu_dc_busy;
    assign h0_is_csr       = h0_serial_ready && !h0.is_trap && serial_meta_r.is_csr;
    assign h0_is_fence     = h0_serial_ready && !h0.is_trap && serial_meta_r.is_fence;
    assign h0_is_fence_i   = h0_serial_ready && !h0.is_trap && serial_meta_r.is_fence_i;
    assign h0_is_mret      = h0_serial_ready && !h0.is_trap && serial_meta_r.is_mret;
    assign h0_is_wfi       = h0_serial_ready && !h0.is_trap && serial_meta_r.is_wfi;
    assign h0_is_ecall     = h0_serial_ready && !h0.is_trap && serial_meta_r.is_ecall;
    assign h0_is_ebreak    = h0_serial_ready && !h0.is_trap && serial_meta_r.is_ebreak;

    // CSR execution at ROB head (2-cycle registered launch via serial_csr_go_r + serial_csr_src_r
    // isolates IPRF read from u_csr write paths!)
    logic        serial_csr_fire;
    logic        h0_csr_do_wr;
    logic [31:0] h0_csr_src;
    logic [31:0] h0_csr_new;

    assign serial_csr_fire   = serial_csr_go_r && !lsu_wb_rf_valid;
    assign h0_csr_do_wr      = serial_csr_fire && ((serial_meta_r.sys_op == SYS_CSRRW) || (serial_meta_r.rs1_arch != 5'd0));
    assign h0_csr_src        = serial_csr_src_r;
    assign csr_addr          = serial_meta_r.csr_addr;
    assign csr_write_req     = h0_csr_do_wr;

    always_comb begin
        case (serial_meta_r.sys_op)
            SYS_CSRRW: begin h0_csr_new = h0_csr_src; end
            SYS_CSRRS: begin h0_csr_new = serial_csr_rdata_r | h0_csr_src; end
            SYS_CSRRC: begin h0_csr_new = serial_csr_rdata_r & ~h0_csr_src; end
            default:   begin h0_csr_new = serial_csr_rdata_r; end
        endcase
    end
    assign csr_wdata = h0_csr_new;

    assign serial_csr_wb_valid = serial_csr_fire && !serial_csr_illegal_r && serial_meta_r.rd_wr;
    assign serial_csr_wb_prd   = serial_meta_r.prd;
    assign serial_csr_wb_data  = serial_csr_rdata_r;

    assign dc_fence       = dc_fence_r;
    assign dc_fence_clean = dc_fence_clean_r;
    assign h0_wfi_halt    = h0_is_wfi && finish_on_wfi && (mie_out == 32'd0) && !wfi_wakeup;

    // Commit Slot 0 & Slot 1 decisions (normal 2-wide commit runs directly in parallel
    // with serial/trap logic, cutting serial decode off rob[i].valid!)
    logic        c0_normal;
    logic        c0_trap;
    logic        c0_serial_done;
    logic        c1_normal;
    logic [31:0] c0_trap_pc;
    logic [31:0] c0_trap_cause;
    logic [31:0] c0_trap_val;
    logic [31:0] c0_trap_inst;

    assign c0_normal = !flush_all_r && !wfi_sleep_r && !halted_r && !rob_irq_take &&
                       h0.valid && !h0.is_serial && h0.done && !h0.is_trap;
    assign c1_normal = c0_normal && !irq_pending_r && (rob_used >= (ROB_W+1)'(2)) &&
                       h1.valid && !h1.is_serial && h1.done && !h1.is_trap;

    always_comb begin
        c0_trap          = 1'b0;
        c0_serial_done   = 1'b0;
        c0_trap_pc       = h0.pc;
        c0_trap_cause    = {28'd0, h0.trap_cause};
        c0_trap_val      = h0.is_serial ? serial_meta_r.trap_val : lsu_trap_val_r;
`ifndef SYNTHESIS
        c0_trap_inst     = h0.raw_inst;
`else
        c0_trap_inst     = 32'd0;
`endif
        commit_flush_req = 1'b0;
        commit_flush_pc  = RESET_PC;

        if (wfi_wake_irq) begin
            c0_trap          = 1'b1;
            c0_trap_pc       = wfi_resume_pc_r;
            c0_trap_cause    = irq_cause;
            c0_trap_val      = 32'd0;
            c0_trap_inst     = 32'd0;
            commit_flush_req = 1'b1;
            commit_flush_pc  = mtvec_out;
        end
        else if (wfi_wake_resume) begin
            commit_flush_req = 1'b1;
            commit_flush_pc  = wfi_resume_pc_r;
        end
        else if (rob_irq_take) begin
            c0_trap          = 1'b1;
            c0_trap_pc       = h0.pc;
            c0_trap_cause    = irq_cause;
            c0_trap_val      = 32'd0;
            c0_trap_inst     = 32'd0;
            commit_flush_req = 1'b1;
            commit_flush_pc  = mtvec_out;
        end
        else if (!flush_all_r && h0.valid && !wfi_sleep_r && !halted_r) begin
            if (h0.is_serial) begin
                if (serial_csr_fire) begin
                    if (serial_csr_illegal_r) begin
                        c0_trap          = 1'b1;
                        c0_trap_pc       = h0.pc;
                        c0_trap_cause    = ILLEGAL_INSTRUCTION;
                        c0_trap_val      = serial_meta_r.raw_inst;
                        c0_trap_inst     = serial_meta_r.raw_inst;
                        commit_flush_req = 1'b1;
                        commit_flush_pc  = mtvec_out;
                    end
                    else begin
                        c0_serial_done = 1'b1;
                        if (h0_csr_do_wr && serial_meta_r.is_csr_flush_addr) begin
                            commit_flush_req = 1'b1;
                            commit_flush_pc  = h0.pc + {29'd0, h0.inst_len};
                        end
                    end
                end
                else if (h0_serial_ready && !serial_csr_go_r) begin
                    if (h0.is_trap) begin
                        c0_trap          = 1'b1;
                        c0_trap_pc       = h0.pc;
                        c0_trap_cause    = {28'd0, h0.trap_cause};
                        c0_trap_val      = serial_meta_r.trap_val;
                        c0_trap_inst     = ({28'd0, h0.trap_cause} == INSTRUCTION_ACCESS_FAULT) ? 32'd0 : serial_meta_r.raw_inst;
                        commit_flush_req = 1'b1;
                        commit_flush_pc  = mtvec_out;
                    end
                    else if (h0_is_ecall) begin
                        c0_trap          = 1'b1;
                        c0_trap_pc       = h0.pc;
                        c0_trap_cause    = ENVIRONMENT_CALL;
                        c0_trap_val      = 32'd0;
                        c0_trap_inst     = serial_meta_r.raw_inst;
                        commit_flush_req = 1'b1;
                        commit_flush_pc  = mtvec_out;
                    end
                    else if (h0_is_ebreak) begin
                        c0_trap          = 1'b1;
                        c0_trap_pc       = h0.pc;
                        c0_trap_cause    = BREAKPOINT;
                        c0_trap_val      = h0.pc;
                        c0_trap_inst     = serial_meta_r.raw_inst;
                        commit_flush_req = 1'b1;
                        commit_flush_pc  = mtvec_out;
                    end
                    else if (h0_is_mret) begin
                        c0_serial_done   = 1'b1;
                        commit_flush_req = 1'b1;
                        commit_flush_pc  = mepc_out;
                    end
                    else if (h0_is_fence) begin
                        if (dc_fence_done_r) begin
                            c0_serial_done = 1'b1;
                        end
                    end
                    else if (h0_is_fence_i) begin
                        if (dc_fence_done_r) begin
                            c0_serial_done   = 1'b1;
                            commit_flush_req = 1'b1;
                            commit_flush_pc  = h0.pc + {29'd0, h0.inst_len};
                        end
                    end
                    else if (h0_is_wfi) begin
                        c0_serial_done   = 1'b1;
                        commit_flush_req = 1'b1;
                        commit_flush_pc  = h0.pc + {29'd0, h0.inst_len};
                    end
                    else if (h0_is_csr) begin
                        // Cycle 0: launch serial_csr_go_r -> executes cleanly via serial_csr_fire next cycle
                    end
                    else begin
                        // SYS_PAUSE / NOP
                        c0_serial_done = 1'b1;
                    end
                end
            end
            else if (h0.done && h0.is_trap) begin
                c0_trap          = 1'b1;
                c0_trap_pc       = h0.pc;
                c0_trap_cause    = {28'd0, h0.trap_cause};
                c0_trap_val      = lsu_trap_val_r;
`ifndef SYNTHESIS
                c0_trap_inst     = h0.raw_inst;
`else
                c0_trap_inst     = 32'd0;
`endif
                commit_flush_req = 1'b1;
                commit_flush_pc  = mtvec_out;
            end
        end
    end

    logic c0_retires;
    assign c0_retires = c0_normal || c0_serial_done;

    // CSR Commit Connections (FP dirty & fflags pipelined 1 cycle like retire_count,
    // guaranteed visible in u_csr before any subsequent CSR read via 2-cycle serial_csr_go_r!)
    assign csr_trap_enter   = c0_trap;
    assign csr_trap_pc      = c0_trap_pc;
    assign csr_trap_cause   = c0_trap_cause;
    assign csr_trap_val     = c0_trap_val;
    assign csr_mret_exec    = h0_is_mret && c0_serial_done;
    assign dc_lr_clear      = dc_lr_clear_r;
    assign csr_fp_dirty_set = csr_fp_dirty_set_r;
    assign csr_fp_fflags_we = csr_fp_fflags_we_r;
    assign csr_fp_fflags_or = csr_fp_fflags_or_r;
    assign csr_retire_count = csr_retire_count_r;

    // LSU Commit Connections
    assign commit_lq_pop[0]  = c0_normal && h0.is_load;
    assign commit_lq_pop[1]  = c1_normal && h1.is_load;
    assign commit_sq_mark[0] = c0_normal && h0.is_store;
    assign commit_sq_mark[1] = c1_normal && h1.is_store;
    assign commit_sq_idx[0]  = h0.sq_idx;
    assign commit_sq_idx[1]  = h1.sq_idx;
    assign commit_rob_idx[0] = h0_idx;
    assign commit_rob_idx[1] = h1_idx;

    // =========================================================================
    // 8. Main Sequential State Updates (RAT, Freelist, Checkpoints, ROB, IQs, Pipes)
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int r = 0; r < 32; r++) begin
                int_srat[r] <= PRF_W'(r);
                int_arat[r] <= PRF_W'(r);
                fp_srat[r]  <= PRF_W'(r);
                fp_arat[r]  <= PRF_W'(r);
            end
            for (int i = 0; i < PRF_SIZE; i++) begin
                int_fl[i] <= PRF_W'((i < 32) ? (32 + i) : 0);
                fp_fl[i]  <= PRF_W'((i < 32) ? (32 + i) : 0);
            end
            int_fl_shead <= 7'd0;
            int_fl_chead <= 7'd0;
            int_fl_tail  <= 7'd32;
            fp_fl_shead  <= 7'd0;
            fp_fl_chead  <= 7'd0;
            fp_fl_tail   <= 7'd32;
            iprf_rdy     <= {32'h0000_0000, 32'hffff_ffff};
            fprf_rdy     <= {32'h0000_0000, 32'hffff_ffff};

            cur_br_mask_r <= '0;
            ckpt_valid_r  <= '0;
            for (int c = 0; c < CKPT_NUM; c++) begin ckpts[c] <= '0; end

            rob_head_r     <= '0;
            rob_tail_r     <= '0;
            rob_free_ge1_r <= 1'b1;
            rob_free_ge2_r <= 1'b1;
            int_fl_ge1_r   <= 1'b1;
            int_fl_ge2_r   <= 1'b1;
            fp_fl_ge1_r    <= 1'b1;
            fp_fl_ge2_r    <= 1'b1;
            rob_head_oh_r  <= {{(ROB_SIZE-1){1'b0}}, 1'b1};
            rob_head1_oh_r <= {{(ROB_SIZE-2){1'b0}}, 2'b10};
            free_int0_v_r <= 1'b0; free_int0_p_r <= '0;
            free_int1_v_r <= 1'b0; free_int1_p_r <= '0;
            free_fp0_v_r  <= 1'b0; free_fp0_p_r  <= '0;
            free_fp1_v_r  <= 1'b0; free_fp1_p_r  <= '0;
            for (int i = 0; i < ROB_SIZE; i++) begin rob[i] <= '0; end
            for (int i = 0; i < IIQ0_SIZE; i++) begin iiq0[i] <= '0; end
            for (int i = 0; i < IIQ1_SIZE; i++) begin iiq1[i] <= '0; end
            iiq_rr_r       <= 1'b0;
            iiq_steer_q1_r <= 1'b0;
            for (int i = 0; i < FIQ_SIZE; i++) begin fiq[i] <= '0; end

            rr0_r                <= '0;
            ex0_r                <= '0;
            wb0_r                <= '0;
            rr1_r                <= '0;
            ex1_r                <= '0;
            wb1_r                <= '0;
            clmul_s1_r           <= '0;
            mul_s1_r             <= '0;
            mul_s2_r             <= '0;
            div_tag_r            <= '0;
            div_hold_valid_r     <= 1'b0;
            div_hold_tag_r       <= '0;
            div_hold_res_r       <= 32'd0;
            br_res_r             <= '0;
            frr_r                <= '0;
            fex_r                <= '0;
            fmisc_s1_r           <= '0;
            cvt_s1_r             <= '0;
            cvt_s2_r             <= '0;
            cvt_s3_r             <= '0;
            cvt_s4_r             <= '0;
            fma32_s1_r           <= '0;
            fma32_s2_r           <= '0;
            fma32_s3_r           <= '0;
            fma32_s4_r           <= '0;
            fma32_s5_r           <= '0;
            fma32_s6_r           <= '0;
            fma32_s7_r           <= '0;
            fma64_s1_r           <= '0;
            fma64_s2_r           <= '0;
            fma64_s3_r           <= '0;
            fma64_s4_r           <= '0;
            fma64_s5_r           <= '0;
            fma64_s6_r           <= '0;
            fma64_s7_r           <= '0;
            fma64_s8_r           <= '0;
            fma64_s9_r           <= '0;
            fdiv_tag_r           <= '0;
            fdiv_hold_valid_r    <= 1'b0;
            fdiv_hold_tag_r      <= '0;
            fdiv_hold_res_r      <= 64'd0;
            fdiv_hold_flg_r      <= 5'd0;
            fpu_int_hold_valid_r <= 1'b0;
            fpu_int_hold_tag_r   <= '0;
            fpu_int_hold_res_r   <= 32'd0;
            fpu_int_hold_flg_r   <= 5'd0;
            p1_wb_sched_r        <= 3'd0;
            fp_wb_sched_r        <= 10'd0;

            halted_r          <= 1'b0;
            wfi_sleep_r       <= 1'b0;
            wfi_resume_pc_r   <= RESET_PC;
            h0_nonspec_done_r <= 1'b0;
            flush_all_r        <= 1'b0;
            flush_pc_r         <= RESET_PC;
            flush_inv_ic_r     <= 1'b0;
            irq_pending_r      <= 1'b0;
            dc_fence_done_r    <= 1'b0;
            dc_fence_r         <= 1'b0;
            dc_fence_clean_r   <= 1'b0;
            dc_lr_clear_r      <= 1'b0;
            serial_csr_go_r      <= 1'b0;
            serial_csr_illegal_r <= 1'b0;
            serial_csr_src_r     <= 32'd0;
            serial_csr_rdata_r   <= 32'd0;
            csr_retire_count_r <= 2'd0;
            csr_fp_dirty_set_r <= 1'b0;
            csr_fp_fflags_we_r <= 1'b0;
            csr_fp_fflags_or_r <= 5'd0;
            serial_meta_r      <= '0;
            lsu_trap_valid_r <= 1'b0;
            lsu_trap_rob_r   <= '0;
            lsu_trap_val_r   <= 32'd0;
        end
        else begin
            logic [PRF_W:0] n_int_chead, n_int_tail, n_int_shead;
            logic [PRF_W:0] n_fp_chead, n_fp_tail, n_fp_shead;
            logic [ROB_W:0] n_rob_head, n_rob_tail;
            logic [31:0][PRF_W-1:0] n_int_arat, n_fp_arat;
            logic [31:0][PRF_W-1:0] n_int_srat, n_fp_srat;
            logic                   n_lsu_trap_v;
            logic [ROB_W-1:0]       n_lsu_trap_rob;
            logic [31:0]            n_lsu_trap_val;

            n_int_chead = int_fl_chead;
            n_int_tail  = int_fl_tail;
            n_int_shead = int_fl_shead;
            n_fp_chead  = fp_fl_chead;
            n_fp_tail   = fp_fl_tail;
            n_fp_shead  = fp_fl_shead;
            n_rob_head  = rob_head_r;
            n_rob_tail  = rob_tail_r;
            n_int_arat  = int_arat;
            n_fp_arat   = fp_arat;
            n_int_srat  = int_srat;
            n_fp_srat   = fp_srat;

            // ---- A. Registered Flush, IRQ, D$-Control, Serial-CSR, Sleep & Halt Transitions ----
            flush_all_r        <= commit_flush_req;
            flush_pc_r         <= commit_flush_pc;
            flush_inv_ic_r     <= h0_is_fence_i && dc_fence_done_r;
            irq_pending_r      <= irq_pending;
            dc_lr_clear_r      <= c0_trap || csr_mret_exec;
            csr_retire_count_r <= (c0_retires ? 2'd1 : 2'd0) + (c1_normal ? 2'd1 : 2'd0);
            csr_fp_dirty_set_r <= (c0_normal && h0.modifies_fp) || (c1_normal && h1.modifies_fp);
            csr_fp_fflags_we_r <= (c0_normal && h0.fp_fflags_we) || (c1_normal && h1.fp_fflags_we);
            csr_fp_fflags_or_r <= ((c0_normal && h0.fp_fflags_we) ? h0.fflags : 5'd0) |
                                  ((c1_normal && h1.fp_fflags_we) ? h1.fflags : 5'd0);
            // Pre-register occupancy balance hint for next cycle's Rename ALU steering
            iiq_steer_q1_r <= (iiq1_occ < iiq0_occ) || ((iiq0_occ == iiq1_occ) && iiq_rr_r);

            if (flush_all_r || commit_flush_req || c0_serial_done) begin
                dc_fence_r       <= 1'b0;
                dc_fence_clean_r <= 1'b0;
                dc_fence_done_r  <= 1'b0;
            end
            else begin
                dc_fence_r       <= (h0_is_fence || h0_is_fence_i) && !dc_fence_done_r;
                dc_fence_clean_r <= h0_is_fence && serial_meta_r.is_fence_clean && !dc_fence_done_r;
                dc_fence_done_r  <= dc_fence_r && dc_fence_done;
            end
            if (flush_all_r || commit_flush_req || c0_serial_done || c0_trap) begin
                serial_csr_go_r      <= 1'b0;
                serial_csr_illegal_r <= 1'b0;
            end
            else if (h0_is_csr && !serial_csr_go_r && !frr_needs_iprf6 && !csr_fp_fflags_we_r && !csr_fp_dirty_set_r) begin
                serial_csr_go_r      <= 1'b1;
                serial_csr_illegal_r <= csr_illegal ||
                    (((serial_meta_r.sys_op == SYS_CSRRW) || (serial_meta_r.rs1_arch != 5'd0)) &&
                     (serial_meta_r.csr_addr[11:10] == 2'b11));
                serial_csr_src_r     <= serial_meta_r.csr_imm ? {24'd0, serial_meta_r.imm} : iprf_rdata[6];
                serial_csr_rdata_r   <= csr_rdata;
            end

            if (flush_all || c0_retires) begin
                h0_nonspec_done_r <= 1'b0;
            end
            else if (lsu_nonspec_busy && lsu_wb_valid && (lsu_wb_rob_idx == rob_head_r[ROB_W-1:0])) begin
                h0_nonspec_done_r <= 1'b1;
            end

            if (h0_wfi_halt) begin
                halted_r    <= 1'b1;
                wfi_sleep_r <= 1'b0;
            end
            else if (h0_is_wfi && c0_serial_done && !wfi_wakeup) begin
                wfi_sleep_r     <= 1'b1;
                wfi_resume_pc_r <= h0.pc + {29'd0, h0.inst_len};
            end
            else if (wfi_wake_irq || wfi_wake_resume) begin
                wfi_sleep_r <= 1'b0;
            end

            // ---- B. Update PRF Ready Bits on Writeback ----
            for (int w = 0; w < 3; w++) begin
                if (iprf_we[w]) begin iprf_rdy[iprf_waddr[w]] <= 1'b1; end
            end
            for (int w = 0; w < 2; w++) begin
                if (fprf_we[w]) begin fprf_rdy[fprf_waddr[w]] <= 1'b1; end
            end

            // ---- C. ROB Completion Writes (Pipe 0, Branch Res, Pipe 1, Pipe 2 LSU, Store Done, Pipe 3 FPU) ----
            if (wb0_live && !wb0_r.is_br) begin
                rob[wb0_r.rob_idx].done <= 1'b1;
            end
            if (br_resolve_valid) begin
                rob[br_res_r.rob_idx].done <= 1'b1;
`ifndef SYNTHESIS
                rob[br_res_r.rob_idx].pc_after <= br_res_r.target;
`endif
            end
            if (p1_wb_valid) begin
                rob[p1_wb_tag.rob_idx].done <= 1'b1;
            end
            if (lsu_wb_valid) begin
                rob[lsu_wb_rob_idx].done          <= 1'b1;
                rob[lsu_wb_rob_idx].is_trap       <= lsu_wb_is_trap;
                rob[lsu_wb_rob_idx].trap_cause    <= lsu_wb_trap_cause[3:0];
`ifndef SYNTHESIS
                rob[lsu_wb_rob_idx].mem_completed <= lsu_wb_mem_comp;
                rob[lsu_wb_rob_idx].mem_addr      <= lsu_wb_mem_addr;
                rob[lsu_wb_rob_idx].mem_rmask     <= lsu_wb_mem_rmask;
                rob[lsu_wb_rob_idx].mem_wmask     <= lsu_wb_mem_wmask;
                rob[lsu_wb_rob_idx].mem_rval      <= lsu_wb_mem_rval;
                rob[lsu_wb_rob_idx].mem_wval      <= lsu_wb_mem_wval;
`endif
            end
            if (st_done_valid) begin
                rob[st_done_rob_idx].done          <= 1'b1;
                rob[st_done_rob_idx].is_trap       <= st_done_is_trap;
                rob[st_done_rob_idx].trap_cause    <= st_done_trap_cause[3:0];
`ifndef SYNTHESIS
                rob[st_done_rob_idx].mem_completed <= !st_done_is_trap;
                rob[st_done_rob_idx].mem_addr      <= st_done_addr;
                rob[st_done_rob_idx].mem_wmask     <= st_done_wmask;
                rob[st_done_rob_idx].mem_wval      <= st_done_wval;
`endif
            end

            // Track oldest LSU trap address in a single 32-bit register
            n_lsu_trap_v   = lsu_trap_valid_r;
            n_lsu_trap_rob = lsu_trap_rob_r;
            n_lsu_trap_val = lsu_trap_val_r;
            if (lsu_wb_valid && lsu_wb_is_trap) begin
                if (!n_lsu_trap_v || ((lsu_wb_rob_idx - rob_head_r[ROB_W-1:0]) < (n_lsu_trap_rob - rob_head_r[ROB_W-1:0]))) begin
                    n_lsu_trap_v   = 1'b1;
                    n_lsu_trap_rob = lsu_wb_rob_idx;
                    n_lsu_trap_val = lsu_wb_trap_val;
                end
            end
            if (st_done_valid && st_done_is_trap) begin
                if (!n_lsu_trap_v || ((st_done_rob_idx - rob_head_r[ROB_W-1:0]) < (n_lsu_trap_rob - rob_head_r[ROB_W-1:0]))) begin
                    n_lsu_trap_v   = 1'b1;
                    n_lsu_trap_rob = st_done_rob_idx;
                    n_lsu_trap_val = st_done_trap_val;
                end
            end
            lsu_trap_valid_r <= n_lsu_trap_v;
            lsu_trap_rob_r   <= n_lsu_trap_rob;
            lsu_trap_val_r   <= n_lsu_trap_val;
            if (fp_wb_valid) begin
                rob[fp_wb_tag.rob_idx].done         <= 1'b1;
                rob[fp_wb_tag.rob_idx].fp_fflags_we <= 1'b1;
                rob[fp_wb_tag.rob_idx].fflags       <= fp_wb_flg;
            end
            if (fpu_int_wb_done) begin
                rob[fpu_int_wb_tag.rob_idx].done         <= 1'b1;
                rob[fpu_int_wb_tag.rob_idx].fp_fflags_we <= 1'b1;
                rob[fpu_int_wb_tag.rob_idx].fflags       <= fpu_int_wb_flg;
            end

            // ---- D0. Unconditional Pipelined Freelist Return (from previous cycle's commit!) ----
            if (free_int0_v_r) begin
                int_fl[n_int_tail[PRF_W-1:0]] <= free_int0_p_r;
                n_int_tail                     = n_int_tail + (PRF_W+1)'(1);
            end
            if (free_int1_v_r) begin
                int_fl[n_int_tail[PRF_W-1:0]] <= free_int1_p_r;
                n_int_tail                     = n_int_tail + (PRF_W+1)'(1);
            end
            if (free_fp0_v_r) begin
                fp_fl[n_fp_tail[PRF_W-1:0]] <= free_fp0_p_r;
                n_fp_tail                    = n_fp_tail + (PRF_W+1)'(1);
            end
            if (free_fp1_v_r) begin
                fp_fl[n_fp_tail[PRF_W-1:0]] <= free_fp1_p_r;
                n_fp_tail                    = n_fp_tail + (PRF_W+1)'(1);
            end

            // ---- D. 2-Wide ROB Commit (Updates Arch RAT & Latches old_prd for Freelist Return) ----
            free_int0_v_r <= 1'b0;
            free_int1_v_r <= 1'b0;
            free_fp0_v_r  <= 1'b0;
            free_fp1_v_r  <= 1'b0;
            for (int i = 0; i < ROB_SIZE; i++) begin
                if ((c0_retires && rob_head_oh_r[i]) || (c1_normal && rob_head1_oh_r[i])) begin
                    rob[i].valid <= 1'b0;
                end
            end
            if (c0_retires) begin
                n_rob_head = n_rob_head + (ROB_W+1)'(1);
            end
            // Only normal ops and non-illegal CSRs write rd (cuts fence/mret/wfi off ARAT CE!)
            if (c0_normal || (serial_csr_fire && !serial_csr_illegal_r)) begin
                if (h0.rd_wr && !h0.rd_fp && (h0.rd_arch != 5'd0)) begin
                    n_int_arat[h0.rd_arch] = h0.prd;
                    free_int0_v_r         <= 1'b1;
                    free_int0_p_r         <= h0.old_prd;
                    n_int_chead            = n_int_chead + (PRF_W+1)'(1);
                end
                else if (h0.rd_wr && h0.rd_fp) begin
                    n_fp_arat[h0.rd_arch] = h0.prd;
                    free_fp0_v_r         <= 1'b1;
                    free_fp0_p_r         <= h0.old_prd;
                    n_fp_chead            = n_fp_chead + (PRF_W+1)'(1);
                end
            end
            if (c1_normal) begin
                n_rob_head = n_rob_head + (ROB_W+1)'(1);
                if (h1.rd_wr && !h1.rd_fp && (h1.rd_arch != 5'd0)) begin
                    n_int_arat[h1.rd_arch] = h1.prd;
                    free_int1_v_r         <= 1'b1;
                    free_int1_p_r         <= h1.old_prd;
                    n_int_chead            = n_int_chead + (PRF_W+1)'(1);
                end
                else if (h1.rd_wr && h1.rd_fp) begin
                    n_fp_arat[h1.rd_arch] = h1.prd;
                    free_fp1_v_r         <= 1'b1;
                    free_fp1_p_r         <= h1.old_prd;
                    n_fp_chead            = n_fp_chead + (PRF_W+1)'(1);
                end
            end
            if (c1_normal) begin
                rob_head_oh_r  <= {rob_head_oh_r[ROB_SIZE-3:0],  rob_head_oh_r[ROB_SIZE-1:ROB_SIZE-2]};
                rob_head1_oh_r <= {rob_head1_oh_r[ROB_SIZE-3:0], rob_head1_oh_r[ROB_SIZE-1:ROB_SIZE-2]};
            end
            else if (c0_retires) begin
                rob_head_oh_r  <= {rob_head_oh_r[ROB_SIZE-2:0],  rob_head_oh_r[ROB_SIZE-1]};
                rob_head1_oh_r <= {rob_head1_oh_r[ROB_SIZE-2:0], rob_head1_oh_r[ROB_SIZE-1]};
            end

            // ---- E. Branch Correct Resolution (Free Checkpoint & Clear Mask Bit) ----
            if (br_resolve_ok && !flush_all) begin
                ckpts[br_resolve_ckpt].valid       <= 1'b0;
                ckpt_valid_r[br_resolve_ckpt]      <= 1'b0;
                cur_br_mask_r[br_resolve_ckpt]     <= 1'b0;
                for (int c = 0; c < CKPT_NUM; c++) begin
                    ckpts[c].br_mask[br_resolve_ckpt] <= 1'b0;
                end
            end

            // ---- F. Execution Pipeline Progression (or Flush/Mispredict Kill) ----
            if (flush_all) begin
                br_res_r.valid       <= 1'b0;
                br_res_r.ok          <= 1'b0;
                br_res_r.misp        <= 1'b0;
                rr0_r.valid          <= 1'b0;
                ex0_r.valid          <= 1'b0;
                wb0_r.valid          <= 1'b0;
                rr1_r.valid          <= 1'b0;
                ex1_r.valid          <= 1'b0;
                wb1_r.valid          <= 1'b0;
                clmul_s1_r.valid     <= 1'b0;
                mul_s1_r.valid       <= 1'b0;
                mul_s2_r.valid       <= 1'b0;
                div_tag_r.valid      <= 1'b0;
                div_hold_valid_r     <= 1'b0;
                frr_r.valid          <= 1'b0;
                fex_r.valid          <= 1'b0;
                fmisc_s1_r.valid     <= 1'b0;
                cvt_s1_r.valid       <= 1'b0;
                cvt_s2_r.valid       <= 1'b0;
                cvt_s3_r.valid       <= 1'b0;
                cvt_s4_r.valid       <= 1'b0;
                fma32_s1_r.valid     <= 1'b0;
                fma32_s2_r.valid     <= 1'b0;
                fma32_s3_r.valid     <= 1'b0;
                fma32_s4_r.valid     <= 1'b0;
                fma32_s5_r.valid     <= 1'b0;
                fma32_s6_r.valid     <= 1'b0;
                fma32_s7_r.valid     <= 1'b0;
                fma64_s1_r.valid     <= 1'b0;
                fma64_s2_r.valid     <= 1'b0;
                fma64_s3_r.valid     <= 1'b0;
                fma64_s4_r.valid     <= 1'b0;
                fma64_s5_r.valid     <= 1'b0;
                fma64_s6_r.valid     <= 1'b0;
                fma64_s7_r.valid     <= 1'b0;
                fma64_s8_r.valid     <= 1'b0;
                fma64_s9_r.valid     <= 1'b0;
                fdiv_tag_r.valid     <= 1'b0;
                fdiv_hold_valid_r    <= 1'b0;
                fpu_int_hold_valid_r <= 1'b0;
                p1_wb_sched_r        <= 3'd0;
                fp_wb_sched_r        <= 10'd0;
            end
            else begin
                // Advance writeback reservation shift registers
                logic [2:0] n_p1_sched;
                logic [9:0] n_fp_sched;
                n_p1_sched = {1'b0, p1_wb_sched_r[2:1]};
                n_fp_sched = {1'b0, fp_wb_sched_r[9:1]};

                // Registered Branch Resolution Stage (EX0 -> br_res_r)
                if (ex0_live && (ex0_r.unit == EU_BR)) begin
                    br_res_r.valid   <= 1'b1;
                    br_res_r.ok      <= !ex0_mispredict && ex0_r.has_ckpt;
                    br_res_r.misp    <= ex0_mispredict && ex0_r.has_ckpt;
                    br_res_r.rob_idx <= ex0_r.rob_idx;
                    br_res_r.ckpt_id <= ex0_r.ckpt_id;
                    br_res_r.pc      <= ex0_r.pc;
                    br_res_r.is_cond <= (ex0_r.br_op inside {BR_BEQ, BR_BNE, BR_BLT, BR_BGE, BR_BLTU, BR_BGEU});
                    br_res_r.is_jalr <= (ex0_r.br_op == BR_JALR);
                    br_res_r.taken   <= ex0_br_taken;
                    br_res_r.target  <= ex0_next_pc;
                    br_res_r.ghr     <= ckpts[ex0_r.ckpt_id].bpu_ghr;
                    br_res_r.prov    <= ckpts[ex0_r.ckpt_id].bpu_provider;
                    br_res_r.alt     <= ckpts[ex0_r.ckpt_id].bpu_alt_pred;
                    br_res_r.ras_tos <= ckpts[ex0_r.ckpt_id].ras_tos;
                end
                else begin
                    br_res_r.valid <= 1'b0;
                    br_res_r.ok    <= 1'b0;
                    br_res_r.misp  <= 1'b0;
                end

                // Pipe 0 IS (IIQ0) -> RR0 -> EX0 -> WB0
                if (sel_p0_hit && !(br_resolve_misp && iiq0[sel_p0_idx].br_mask[br_resolve_ckpt])) begin
                    rr0_r.valid    <= 1'b1;
                    rr0_r.rob_idx  <= iiq0[sel_p0_idx].rob_idx;
                    rr0_r.br_mask  <= iiq0[sel_p0_idx].br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                    rr0_r.has_ckpt <= iiq0[sel_p0_idx].has_ckpt;
                    rr0_r.ckpt_id  <= iiq0[sel_p0_idx].ckpt_id;
                    rr0_r.pc       <= iiq0[sel_p0_idx].pc;
                    rr0_r.inst_len <= iiq0[sel_p0_idx].inst_len;
                    rr0_r.unit     <= iiq0[sel_p0_idx].unit;
                    rr0_r.alu_op   <= iiq0[sel_p0_idx].alu_op;
                    rr0_r.br_op    <= iiq0[sel_p0_idx].br_op;
                    rr0_r.use_imm  <= iiq0[sel_p0_idx].use_imm;
                    rr0_r.op_a_pc  <= iiq0[sel_p0_idx].op_a_pc;
                    rr0_r.imm      <= iiq0[sel_p0_idx].imm;
                    rr0_r.prs1     <= iiq0[sel_p0_idx].prs1;
                    rr0_r.prs2     <= iiq0[sel_p0_idx].prs2;
                    rr0_r.rd_wr    <= iiq0[sel_p0_idx].rd_wr;
                    rr0_r.prd      <= iiq0[sel_p0_idx].prd;
                end
                else begin
                    rr0_r.valid <= 1'b0;
                end

                ex0_r.valid    <= rr0_live;
                ex0_r.rob_idx  <= rr0_r.rob_idx;
                ex0_r.br_mask  <= rr0_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                ex0_r.has_ckpt <= rr0_r.has_ckpt;
                ex0_r.ckpt_id  <= rr0_r.ckpt_id;
                ex0_r.pc       <= rr0_r.pc;
                ex0_r.inst_len <= rr0_r.inst_len;
                ex0_r.unit     <= rr0_r.unit;
                ex0_r.alu_op   <= rr0_r.alu_op;
                ex0_r.br_op    <= rr0_r.br_op;
                ex0_r.use_imm  <= rr0_r.use_imm;
                ex0_r.op_a_pc  <= rr0_r.op_a_pc;
                ex0_r.imm      <= rr0_r.imm;
                ex0_r.rs1_val  <= rr0_rs1_val;
                ex0_r.rs2_val  <= rr0_rs2_val;
                ex0_r.rd_wr    <= rr0_r.rd_wr;
                ex0_r.prd      <= rr0_r.prd;

                wb0_r.valid    <= ex0_live;
                wb0_r.is_br    <= (ex0_r.unit == EU_BR);
                wb0_r.rob_idx  <= ex0_r.rob_idx;
                wb0_r.br_mask  <= ex0_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                wb0_r.rd_wr    <= ex0_r.rd_wr;
                wb0_r.prd      <= ex0_r.prd;
                wb0_r.data     <= ex0_res;

                // Pipe 1 IS (IIQ1) -> RR1 -> EX1 -> WB1
                if (sel_p1_hit && !(br_resolve_misp && iiq1[sel_p1_idx].br_mask[br_resolve_ckpt])) begin
                    rr1_r.valid    <= 1'b1;
                    rr1_r.rob_idx  <= iiq1[sel_p1_idx].rob_idx;
                    rr1_r.br_mask  <= iiq1[sel_p1_idx].br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                    rr1_r.unit     <= iiq1[sel_p1_idx].unit;
                    rr1_r.alu_op   <= iiq1[sel_p1_idx].alu_op;
                    rr1_r.mul_op   <= iiq1[sel_p1_idx].mul_op;
                    rr1_r.div_op   <= iiq1[sel_p1_idx].div_op;
                    rr1_r.clmul_op <= iiq1[sel_p1_idx].clmul_op;
                    rr1_r.use_imm  <= iiq1[sel_p1_idx].use_imm;
                    rr1_r.op_a_pc  <= iiq1[sel_p1_idx].op_a_pc;
                    rr1_r.pc       <= iiq1[sel_p1_idx].pc;
                    rr1_r.imm      <= iiq1[sel_p1_idx].imm;
                    rr1_r.prs1     <= iiq1[sel_p1_idx].prs1;
                    rr1_r.prs2     <= iiq1[sel_p1_idx].prs2;
                    rr1_r.rd_wr    <= iiq1[sel_p1_idx].rd_wr;
                    rr1_r.prd      <= iiq1[sel_p1_idx].prd;
                    if (iiq1[sel_p1_idx].unit == EU_MUL) begin n_p1_sched[0] = 1'b1; end
                end
                else begin
                    rr1_r.valid <= 1'b0;
                end

                ex1_r.valid    <= rr1_live;
                ex1_r.rob_idx  <= rr1_r.rob_idx;
                ex1_r.br_mask  <= rr1_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                ex1_r.unit     <= rr1_r.unit;
                ex1_r.alu_op   <= rr1_r.alu_op;
                ex1_r.mul_op   <= rr1_r.mul_op;
                ex1_r.div_op   <= rr1_r.div_op;
                ex1_r.clmul_op <= rr1_r.clmul_op;
                ex1_r.use_imm  <= rr1_r.use_imm;
                ex1_r.op_a_pc  <= rr1_r.op_a_pc;
                ex1_r.pc       <= rr1_r.pc;
                ex1_r.imm      <= rr1_r.imm;
                ex1_r.rs1_val  <= rr1_rs1_val;
                ex1_r.rs2_val  <= rr1_rs2_val;
                ex1_r.rd_wr    <= rr1_r.rd_wr;
                ex1_r.prd      <= rr1_r.prd;

                wb1_r.valid    <= ex1_alu_live;
                wb1_r.is_br    <= 1'b0;
                wb1_r.rob_idx  <= ex1_r.rob_idx;
                wb1_r.br_mask  <= ex1_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                wb1_r.rd_wr    <= ex1_r.rd_wr;
                wb1_r.prd      <= ex1_r.prd;
                wb1_r.data     <= ex1_alu_res;

                // Pipe 1 multi-cycle stage tags
                clmul_s1_r.valid   <= ex1_live && (ex1_r.unit == EU_CLMUL);
                clmul_s1_r.rob_idx <= ex1_r.rob_idx;
                clmul_s1_r.br_mask <= ex1_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                clmul_s1_r.rd_wr   <= ex1_r.rd_wr;
                clmul_s1_r.prd     <= ex1_r.prd;

                mul_s1_r.valid   <= ex1_live && (ex1_r.unit == EU_MUL);
                mul_s1_r.rob_idx <= ex1_r.rob_idx;
                mul_s1_r.br_mask <= ex1_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                mul_s1_r.rd_wr   <= ex1_r.rd_wr;
                mul_s1_r.prd     <= ex1_r.prd;

                mul_s2_r         <= mul_s1_r;
                if (br_resolve_misp && mul_s1_r.br_mask[br_resolve_ckpt]) begin mul_s2_r.valid <= 1'b0; end
                if (br_resolve_ok) begin mul_s2_r.br_mask[br_resolve_ckpt] <= 1'b0; end

                // DIV tag & registered holding reg (always lands in div_hold_r -> removes div_done from WB!)
                if (div_kill_now) begin
                    div_tag_r.valid <= 1'b0;
                end
                else if (ex1_live && (ex1_r.unit == EU_DIV)) begin
                    div_tag_r.valid   <= 1'b1;
                    div_tag_r.rob_idx <= ex1_r.rob_idx;
                    div_tag_r.br_mask <= ex1_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                    div_tag_r.rd_wr   <= ex1_r.rd_wr;
                    div_tag_r.prd     <= ex1_r.prd;
                end
                else if (div_tag_r.valid && div_done) begin
                    div_tag_r.valid  <= 1'b0;
                    div_hold_valid_r <= 1'b1;
                    div_hold_tag_r   <= div_tag_r;
                    if (br_resolve_ok) begin div_hold_tag_r.br_mask[br_resolve_ckpt] <= 1'b0; end
                    div_hold_res_r   <= div_res;
                end
                else if (div_tag_r.valid && br_resolve_ok) begin
                    div_tag_r.br_mask[br_resolve_ckpt] <= 1'b0;
                end

                if (p1_takes_div_hold || (br_resolve_misp && div_hold_valid_r && div_hold_tag_r.br_mask[br_resolve_ckpt])) begin
                    div_hold_valid_r <= 1'b0;
                end
                else if (div_hold_valid_r && br_resolve_ok) begin
                    div_hold_tag_r.br_mask[br_resolve_ckpt] <= 1'b0;
                end

                // Pipe 3 (FPU) IS -> FRR (launches CVT/FMA32/FMA64/DIVSQRT straight to u_shared_fpu;
                // local u_fmisc uses fex_r!)
                if (sel_fp_hit) begin
                    frr_r.valid     <= 1'b1;
                    frr_r.rob_idx   <= fiq[sel_fp_idx].rob_idx;
                    frr_r.br_mask   <= fiq[sel_fp_idx].br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                    frr_r.unit      <= fiq[sel_fp_idx].unit;
                    frr_r.fpu_op    <= fiq[sel_fp_idx].fpu_op;
                    frr_r.fma_op    <= fiq[sel_fp_idx].fma_op;
                    frr_r.fp_double <= fiq[sel_fp_idx].fp_double;
                    frr_r.fp_rm     <= fiq[sel_fp_idx].fp_rm;
                    frr_r.fli_idx   <= fiq[sel_fp_idx].fli_idx;
                    frr_r.rs1_fp    <= fiq[sel_fp_idx].rs1_fp;
                    frr_r.rs2_fp    <= fiq[sel_fp_idx].rs2_fp;
                    frr_r.prs1      <= fiq[sel_fp_idx].prs1;
                    frr_r.prs2      <= fiq[sel_fp_idx].prs2;
                    frr_r.prs3      <= fiq[sel_fp_idx].prs3;
                    frr_r.rd_wr     <= fiq[sel_fp_idx].rd_wr;
                    frr_r.rd_fp     <= fiq[sel_fp_idx].rd_fp;
                    frr_r.prd       <= fiq[sel_fp_idx].prd;
                    if ((fiq[sel_fp_idx].unit == EU_FPU_MISC) && fiq[sel_fp_idx].rd_fp) begin n_fp_sched[1] = 1'b1; end
                    if ((fiq[sel_fp_idx].unit == EU_FPU_CVT) && fiq[sel_fp_idx].rd_fp)  begin n_fp_sched[3] = 1'b1; end
                    if (fiq[sel_fp_idx].unit == EU_FPU_FMA32)                           begin n_fp_sched[6] = 1'b1; end
                    if (fiq[sel_fp_idx].unit == EU_FPU_FMA64)                           begin n_fp_sched[8] = 1'b1; end
                end
                else begin
                    frr_r.valid <= 1'b0;
                end

                // Local u_fmisc operand capture (FRR -> FEX -> fmisc_s1_r)
                fex_r.valid     <= frr_live && (frr_r.unit == EU_FPU_MISC);
                fex_r.rob_idx   <= frr_r.rob_idx;
                fex_r.br_mask   <= frr_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                fex_r.fpu_op    <= frr_r.fpu_op;
                fex_r.fp_double <= frr_r.fp_double;
                fex_r.fli_idx   <= frr_r.fli_idx;
                fex_r.fs1       <= fprf_rdata[0];
                fex_r.fs2       <= fprf_rdata[1];
                fex_r.rs1_int   <= iprf_rdata[6];
                fex_r.rs2_int   <= iprf_rdata[7];
                fex_r.rd_wr     <= frr_r.rd_wr;
                fex_r.rd_fp     <= frr_r.rd_fp;
                fex_r.prd       <= frr_r.prd;

                // FPU pipeline tags (MISC=1 from fex_r; CVT=4, FMA32=7, FMA64=9 from frr_r)
                fmisc_s1_r.valid   <= fex_live;
                fmisc_s1_r.rob_idx <= fex_r.rob_idx;
                fmisc_s1_r.br_mask <= fex_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                fmisc_s1_r.rd_wr   <= fex_r.rd_wr;
                fmisc_s1_r.rd_fp   <= fex_r.rd_fp;
                fmisc_s1_r.prd     <= fex_r.prd;
                fmisc_s1_r.fp_res  <= fmisc_fp;
                fmisc_s1_r.int_res <= fmisc_int;
                fmisc_s1_r.flg     <= fmisc_flg;

                cvt_s1_r.valid   <= frr_live && (frr_r.unit == EU_FPU_CVT);
                cvt_s1_r.rob_idx <= frr_r.rob_idx;
                cvt_s1_r.br_mask <= frr_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                cvt_s1_r.rd_wr   <= frr_r.rd_wr;
                cvt_s1_r.rd_fp   <= frr_r.rd_fp;
                cvt_s1_r.prd     <= frr_r.prd;

                cvt_s2_r         <= cvt_s1_r;
                cvt_s3_r         <= cvt_s2_r;
                cvt_s4_r         <= cvt_s3_r;
                if (br_resolve_misp && cvt_s1_r.br_mask[br_resolve_ckpt]) begin cvt_s2_r.valid <= 1'b0; end
                if (br_resolve_misp && cvt_s2_r.br_mask[br_resolve_ckpt]) begin cvt_s3_r.valid <= 1'b0; end
                if (br_resolve_misp && cvt_s3_r.br_mask[br_resolve_ckpt]) begin cvt_s4_r.valid <= 1'b0; end
                if (br_resolve_ok) begin
                    cvt_s2_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    cvt_s3_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    cvt_s4_r.br_mask[br_resolve_ckpt] <= 1'b0;
                end

                fma32_s1_r.valid   <= frr_live && (frr_r.unit == EU_FPU_FMA32);
                fma32_s1_r.rob_idx <= frr_r.rob_idx;
                fma32_s1_r.br_mask <= frr_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                fma32_s1_r.rd_wr   <= frr_r.rd_wr;
                fma32_s1_r.rd_fp   <= 1'b1;
                fma32_s1_r.prd     <= frr_r.prd;

                fma32_s2_r <= fma32_s1_r;
                fma32_s3_r <= fma32_s2_r;
                fma32_s4_r <= fma32_s3_r;
                fma32_s5_r <= fma32_s4_r;
                fma32_s6_r <= fma32_s5_r;
                fma32_s7_r <= fma32_s6_r;
                if (br_resolve_misp && fma32_s1_r.br_mask[br_resolve_ckpt]) begin fma32_s2_r.valid <= 1'b0; end
                if (br_resolve_misp && fma32_s2_r.br_mask[br_resolve_ckpt]) begin fma32_s3_r.valid <= 1'b0; end
                if (br_resolve_misp && fma32_s3_r.br_mask[br_resolve_ckpt]) begin fma32_s4_r.valid <= 1'b0; end
                if (br_resolve_misp && fma32_s4_r.br_mask[br_resolve_ckpt]) begin fma32_s5_r.valid <= 1'b0; end
                if (br_resolve_misp && fma32_s5_r.br_mask[br_resolve_ckpt]) begin fma32_s6_r.valid <= 1'b0; end
                if (br_resolve_misp && fma32_s6_r.br_mask[br_resolve_ckpt]) begin fma32_s7_r.valid <= 1'b0; end
                if (br_resolve_ok) begin
                    fma32_s2_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma32_s3_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma32_s4_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma32_s5_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma32_s6_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma32_s7_r.br_mask[br_resolve_ckpt] <= 1'b0;
                end

                fma64_s1_r.valid   <= frr_live && (frr_r.unit == EU_FPU_FMA64);
                fma64_s1_r.rob_idx <= frr_r.rob_idx;
                fma64_s1_r.br_mask <= frr_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                fma64_s1_r.rd_wr   <= frr_r.rd_wr;
                fma64_s1_r.rd_fp   <= 1'b1;
                fma64_s1_r.prd     <= frr_r.prd;

                fma64_s2_r <= fma64_s1_r;
                fma64_s3_r <= fma64_s2_r;
                fma64_s4_r <= fma64_s3_r;
                fma64_s5_r <= fma64_s4_r;
                fma64_s6_r <= fma64_s5_r;
                fma64_s7_r <= fma64_s6_r;
                fma64_s8_r <= fma64_s7_r;
                fma64_s9_r <= fma64_s8_r;
                if (br_resolve_misp && fma64_s1_r.br_mask[br_resolve_ckpt]) begin fma64_s2_r.valid <= 1'b0; end
                if (br_resolve_misp && fma64_s2_r.br_mask[br_resolve_ckpt]) begin fma64_s3_r.valid <= 1'b0; end
                if (br_resolve_misp && fma64_s3_r.br_mask[br_resolve_ckpt]) begin fma64_s4_r.valid <= 1'b0; end
                if (br_resolve_misp && fma64_s4_r.br_mask[br_resolve_ckpt]) begin fma64_s5_r.valid <= 1'b0; end
                if (br_resolve_misp && fma64_s5_r.br_mask[br_resolve_ckpt]) begin fma64_s6_r.valid <= 1'b0; end
                if (br_resolve_misp && fma64_s6_r.br_mask[br_resolve_ckpt]) begin fma64_s7_r.valid <= 1'b0; end
                if (br_resolve_misp && fma64_s7_r.br_mask[br_resolve_ckpt]) begin fma64_s8_r.valid <= 1'b0; end
                if (br_resolve_misp && fma64_s8_r.br_mask[br_resolve_ckpt]) begin fma64_s9_r.valid <= 1'b0; end
                if (br_resolve_ok) begin
                    fma64_s2_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma64_s3_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma64_s4_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma64_s5_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma64_s6_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma64_s7_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma64_s8_r.br_mask[br_resolve_ckpt] <= 1'b0;
                    fma64_s9_r.br_mask[br_resolve_ckpt] <= 1'b0;
                end

                // FPU DivSqrt tag & registered hold (launches from FRR, always lands in fdiv_hold_r!)
                if (fdiv_kill_now) begin
                    fdiv_tag_r.valid <= 1'b0;
                end
                else if (frr_live && (frr_r.unit == EU_FPU_DIVSQRT)) begin
                    fdiv_tag_r.valid   <= 1'b1;
                    fdiv_tag_r.rob_idx <= frr_r.rob_idx;
                    fdiv_tag_r.br_mask <= frr_r.br_mask & ~(br_resolve_ok ? (CKPT_NUM'(1) << br_resolve_ckpt) : '0);
                    fdiv_tag_r.rd_wr   <= frr_r.rd_wr;
                    fdiv_tag_r.rd_fp   <= 1'b1;
                    fdiv_tag_r.prd     <= frr_r.prd;
                end
                else if (fdiv_tag_r.valid && fdiv_done) begin
                    fdiv_tag_r.valid  <= 1'b0;
                    fdiv_hold_valid_r <= 1'b1;
                    fdiv_hold_tag_r   <= fdiv_tag_r;
                    if (br_resolve_ok) begin fdiv_hold_tag_r.br_mask[br_resolve_ckpt] <= 1'b0; end
                    fdiv_hold_res_r   <= fdiv_fp;
                    fdiv_hold_flg_r   <= fdiv_flg;
                end
                else if (fdiv_tag_r.valid && br_resolve_ok) begin
                    fdiv_tag_r.br_mask[br_resolve_ckpt] <= 1'b0;
                end

                if (fp_takes_fdiv_hold || (br_resolve_misp && fdiv_hold_valid_r && fdiv_hold_tag_r.br_mask[br_resolve_ckpt])) begin
                    fdiv_hold_valid_r <= 1'b0;
                end
                else if (fdiv_hold_valid_r && br_resolve_ok) begin
                    fdiv_hold_tag_r.br_mask[br_resolve_ckpt] <= 1'b0;
                end

                // FPU Int-result holding reg (always captures fpu_int_live_valid -> 0 fmisc/cvt on WP2!)
                if (fpu_int_live_valid) begin
                    fpu_int_hold_valid_r <= 1'b1;
                    fpu_int_hold_tag_r   <= fpu_int_live_tag;
                    if (br_resolve_ok) begin fpu_int_hold_tag_r.br_mask[br_resolve_ckpt] <= 1'b0; end
                    fpu_int_hold_res_r   <= fpu_int_live_data;
                    fpu_int_hold_flg_r   <= fpu_int_live_flg;
                end
                else if (wp2_takes_fpu_hold || (br_resolve_misp && fpu_int_hold_valid_r && fpu_int_hold_tag_r.br_mask[br_resolve_ckpt])) begin
                    fpu_int_hold_valid_r <= 1'b0;
                end
                else if (fpu_int_hold_valid_r && br_resolve_ok) begin
                    fpu_int_hold_tag_r.br_mask[br_resolve_ckpt] <= 1'b0;
                end

                p1_wb_sched_r <= n_p1_sched;
                fp_wb_sched_r <= n_fp_sched;
            end

            // ---- G. Issue Queue Wakeup, Removal, Kill, and Dispatch ----
            for (int i = 0; i < IIQ0_SIZE; i++) begin
                if (iiq0[i].valid) begin
                    for (int w = 0; w < 8; w++) begin
                        if (iq_iwake_v[w] && (iq_iwake_t[w] != 6'd0)) begin
                            if (iiq0[i].prs1 == iq_iwake_t[w]) begin iiq0[i].rs1_rdy <= 1'b1; end
                            if (iiq0[i].prs2 == iq_iwake_t[w]) begin iiq0[i].rs2_rdy <= 1'b1; end
                        end
                    end
                    if (br_resolve_ok) begin iiq0[i].br_mask[br_resolve_ckpt] <= 1'b0; end
                    if (flush_all ||
                        (br_resolve_misp && iiq0[i].br_mask[br_resolve_ckpt]) ||
                        (sel_p0_hit && (IIQ0_W'(i) == sel_p0_idx))) begin
                        iiq0[i].valid <= 1'b0;
                    end
                end
            end

            for (int i = 0; i < IIQ1_SIZE; i++) begin
                if (iiq1[i].valid) begin
                    for (int w = 0; w < 8; w++) begin
                        if (iq_iwake_v[w] && (iq_iwake_t[w] != 6'd0)) begin
                            if (iiq1[i].prs1 == iq_iwake_t[w]) begin iiq1[i].rs1_rdy <= 1'b1; end
                            if (iiq1[i].prs2 == iq_iwake_t[w]) begin iiq1[i].rs2_rdy <= 1'b1; end
                        end
                    end
                    if (br_resolve_ok) begin iiq1[i].br_mask[br_resolve_ckpt] <= 1'b0; end
                    if (flush_all ||
                        (br_resolve_misp && iiq1[i].br_mask[br_resolve_ckpt]) ||
                        (sel_p1_hit && (IIQ1_W'(i) == sel_p1_idx))) begin
                        iiq1[i].valid <= 1'b0;
                    end
                end
            end

            for (int i = 0; i < FIQ_SIZE; i++) begin
                if (fiq[i].valid) begin
                    for (int w = 0; w < 3; w++) begin
                        if (iq_iwake_v[w] && (iq_iwake_t[w] != 6'd0)) begin
                            if (!fiq[i].rs1_fp && (fiq[i].prs1 == iq_iwake_t[w])) begin fiq[i].rs1_rdy <= 1'b1; end
                            if (!fiq[i].rs2_fp && (fiq[i].prs2 == iq_iwake_t[w])) begin fiq[i].rs2_rdy <= 1'b1; end
                        end
                    end
                    for (int w = 0; w < 6; w++) begin
                        if (iq_fwake_v[w]) begin
                            if (fiq[i].rs1_fp && (fiq[i].prs1 == iq_fwake_t[w])) begin fiq[i].rs1_rdy <= 1'b1; end
                            if (fiq[i].rs2_fp && (fiq[i].prs2 == iq_fwake_t[w])) begin fiq[i].rs2_rdy <= 1'b1; end
                            if (fiq[i].prs3 == iq_fwake_t[w])                    begin fiq[i].rs3_rdy <= 1'b1; end
                        end
                    end
                    if (br_resolve_ok) begin fiq[i].br_mask[br_resolve_ckpt] <= 1'b0; end
                    if (flush_all ||
                        (br_resolve_misp && fiq[i].br_mask[br_resolve_ckpt]) ||
                        (sel_fp_hit && (FIQ_W'(i) == sel_fp_idx))) begin
                        fiq[i].valid <= 1'b0;
                    end
                end
            end

            // Clear serial_meta_r unconditionally on serial commit (even if a younger branch mispredicts on this edge!)
            if (c0_serial_done) begin
                serial_meta_r.valid <= 1'b0;
            end
            else if (serial_meta_r.valid && br_resolve_ok) begin
                serial_meta_r.br_mask[br_resolve_ckpt] <= 1'b0;
            end

            // ---- H. Flush All vs Branch Mispredict Recovery vs 2-Wide Dispatch ----
            if (flush_all) begin
                // c0_retires and c1_normal are guaranteed 0 when flush_all==1; restore directly from pure FFs!
                n_rob_tail  = rob_head_r;
                n_int_shead = int_fl_chead;
                n_fp_shead  = fp_fl_chead;
                n_int_srat  = int_arat;
                n_fp_srat   = fp_arat;
                cur_br_mask_r    <= '0;
                ckpt_valid_r     <= '0;
                serial_meta_r.valid <= 1'b0;
                lsu_trap_valid_r <= 1'b0;
                for (int c = 0; c < CKPT_NUM; c++) begin ckpts[c].valid <= 1'b0; end
                for (int i = 0; i < ROB_SIZE; i++) begin rob[i].valid <= 1'b0; end
            end
            else if (br_resolve_misp) begin
                // 1-cycle recovery from checkpoint br_resolve_ckpt!
                n_rob_tail  = ckpts[br_resolve_ckpt].rob_tail;
                n_int_shead = ckpts[br_resolve_ckpt].int_fl_shead;
                n_fp_shead  = ckpts[br_resolve_ckpt].fp_fl_shead;
                n_int_srat  = ckpts[br_resolve_ckpt].int_rat;
                n_fp_srat   = ckpts[br_resolve_ckpt].fp_rat;
                cur_br_mask_r <= ckpts[br_resolve_ckpt].br_mask;
                if (serial_meta_r.valid && serial_meta_r.br_mask[br_resolve_ckpt]) begin
                    serial_meta_r.valid <= 1'b0;
                end
                if (!((lsu_wb_valid && lsu_wb_is_trap) || (st_done_valid && st_done_is_trap)) &&
                    lsu_trap_valid_r && ({1'b0, lsu_trap_rob_r - rob_head_r[ROB_W-1:0]} >= (n_rob_tail - rob_head_r))) begin
                    lsu_trap_valid_r <= 1'b0;
                end
                for (int c = 0; c < CKPT_NUM; c++) begin
                    if ((CKPT_W'(c) == br_resolve_ckpt) || ckpts[c].br_mask[br_resolve_ckpt]) begin
                        ckpts[c].valid  <= 1'b0;
                        ckpt_valid_r[c] <= 1'b0;
                    end
                end
                // Clear ROB entries younger than recovered rob_tail (uses rob_head_r FF, decoupled from commit!)
                for (int i = 0; i < ROB_SIZE; i++) begin
                    logic [ROB_W:0] age_i, age_rec;
                    age_i   = {1'b0, ROB_W'(i) - rob_head_r[ROB_W-1:0]};
                    age_rec = n_rob_tail - rob_head_r;
                    if (age_i >= age_rec) begin
                        rob[i].valid <= 1'b0;
                    end
                end
            end
            else begin
                logic [CKPT_NUM-1:0] n_bmask;

                // Normal 2-Wide Dispatch!
                n_bmask = cur_br_mask_r;
                if (br_resolve_ok) begin n_bmask[br_resolve_ckpt] = 1'b0; end

                for (int k = 0; k < 2; k++) begin
                    if ((k == 0 && disp0_ok) || (k == 1 && disp1_ok)) begin
                        logic [ROB_W-1:0] ridx;
                        ridx = d_rob_idx[k];

                        // Update Speculative RAT & Freelists & PRF Ready (domain-isolated prd!)
                        if (rn_alloc_int[k]) begin
                            n_int_srat[rn_uop[k].rd] = d_int_prd[k];
                            n_int_shead              = n_int_shead + (PRF_W+1)'(1);
                            iprf_rdy[d_int_prd[k]]  <= 1'b0;
                        end
                        else if (rn_alloc_fp[k]) begin
                            n_fp_srat[rn_uop[k].rd] = d_fp_prd[k];
                            n_fp_shead              = n_fp_shead + (PRF_W+1)'(1);
                            fprf_rdy[d_fp_prd[k]]  <= 1'b0;
                        end

                        // Allocate ROB entry (omit fflags[4:0] zeroing — gated by fp_fflags_we, cutting disp CE!)
                        rob[ridx].valid        <= 1'b1;
                        rob[ridx].done         <= rn_is_serial[k];
                        rob[ridx].pc           <= rn_slot[k].pc;
                        rob[ridx].inst_len     <= rn_slot[k].inst_len;
`ifndef SYNTHESIS
                        rob[ridx].raw_inst     <= rn_slot[k].raw_inst;
                        rob[ridx].pc_after     <= rn_slot[k].pc + {29'd0, rn_slot[k].inst_len};
                        rob[ridx].mem_completed <= 1'b0;
                        rob[ridx].mem_addr      <= 32'd0;
                        rob[ridx].mem_rmask     <= 4'd0;
                        rob[ridx].mem_wmask     <= 4'd0;
                        rob[ridx].mem_rval      <= 32'd0;
                        rob[ridx].mem_wval      <= 32'd0;
`endif
                        rob[ridx].is_serial    <= rn_is_serial[k];
                        rob[ridx].rd_wr        <= rn_alloc_int[k] || rn_alloc_fp[k];
                        rob[ridx].rd_fp        <= rn_alloc_fp[k];
                        rob[ridx].rd_arch      <= rn_uop[k].rd;
                        rob[ridx].prd          <= d_prd[k];
                        rob[ridx].old_prd      <= d_old_prd[k];
                        rob[ridx].modifies_fp  <= rn_uop[k].modifies_fp;
                        rob[ridx].fp_fflags_we <= 1'b0;
                        rob[ridx].is_store     <= rn_is_sq[k];
                        rob[ridx].sq_idx       <= d_sq_idx[k];
                        rob[ridx].is_load      <= rn_is_lq[k];
                        rob[ridx].lq_idx       <= d_lq_idx[k];
                        rob[ridx].is_trap      <= rn_slot[k].fetch_err || rn_uop[k].illegal;
                        rob[ridx].trap_cause   <= rn_slot[k].fetch_err
                                                  ? INSTRUCTION_ACCESS_FAULT[3:0]
                                                  : ILLEGAL_INSTRUCTION[3:0];
                        if (rn_is_serial[k]) begin
                            serial_meta_r.valid             <= 1'b1;
                            serial_meta_r.br_mask           <= d_br_mask[k];
                            serial_meta_r.raw_inst          <= rn_slot[k].raw_inst;
                            serial_meta_r.unit              <= rn_uop[k].unit;
                            serial_meta_r.sys_op            <= rn_uop[k].sys_op;
                            serial_meta_r.csr_addr          <= rn_uop[k].csr_addr;
                            serial_meta_r.csr_imm           <= rn_uop[k].csr_imm;
                            serial_meta_r.rs1_arch          <= rn_uop[k].rs1;
                            serial_meta_r.prs1              <= d_prs1[k];
                            serial_meta_r.rd_wr             <= rn_alloc_int[k] || rn_alloc_fp[k];
                            serial_meta_r.prd               <= d_prd[k];
                            serial_meta_r.imm               <= rn_uop[k].imm[7:0];
                            serial_meta_r.trap_val          <= rn_slot[k].fetch_err
                                                               ? rn_slot[k].fetch_err_addr : rn_slot[k].raw_inst;
                            serial_meta_r.is_csr            <= (rn_uop[k].unit == EU_CSR);
                            serial_meta_r.is_fence          <= (rn_uop[k].unit == EU_SYS) && (rn_uop[k].sys_op == SYS_FENCE);
                            serial_meta_r.is_fence_i        <= (rn_uop[k].unit == EU_SYS) && (rn_uop[k].sys_op == SYS_FENCE_I);
                            serial_meta_r.is_fence_clean    <= (rn_uop[k].unit == EU_SYS) && (rn_uop[k].sys_op == SYS_FENCE) &&
                                                               (rn_uop[k].imm[7:0] == 8'hff);
                            serial_meta_r.is_mret           <= (rn_uop[k].unit == EU_SYS) && (rn_uop[k].sys_op == SYS_MRET);
                            serial_meta_r.is_wfi            <= (rn_uop[k].unit == EU_SYS) && (rn_uop[k].sys_op == SYS_WFI);
                            serial_meta_r.is_ecall          <= (rn_uop[k].unit == EU_SYS) && (rn_uop[k].sys_op == SYS_ECALL);
                            serial_meta_r.is_ebreak         <= (rn_uop[k].unit == EU_SYS) && (rn_uop[k].sys_op == SYS_EBREAK);
                            serial_meta_r.is_csr_flush_addr <= (rn_uop[k].csr_addr inside {CSR_MSTATUS, 12'h002, 12'h003});
                        end
                        n_rob_tail = n_rob_tail + (ROB_W+1)'(1);

                        // Allocate Speculative Branch Checkpoint (snapshot POST this branch's own link write!)
                        if (rn_need_ckpt[k]) begin
                            ckpts[ckpt_free_i].valid        <= 1'b1;
                            ckpt_valid_r[ckpt_free_i]       <= 1'b1;
                            ckpts[ckpt_free_i].int_rat      <= n_int_srat;
                            ckpts[ckpt_free_i].fp_rat       <= n_fp_srat;
                            ckpts[ckpt_free_i].int_fl_shead <= n_int_shead;
                            ckpts[ckpt_free_i].fp_fl_shead  <= n_fp_shead;
                            ckpts[ckpt_free_i].rob_tail     <= n_rob_tail;
                            ckpts[ckpt_free_i].lq_tail      <= lq_tail_cur + (LQ_W+1)'((k == 1 && rn_is_lq[0]) ? 1 : 0);
                            ckpts[ckpt_free_i].sq_tail      <= sq_tail_cur + (SQ_W+1)'((k == 1 && rn_is_sq[0]) ? 1 : 0);
                            ckpts[ckpt_free_i].ras_tos      <= rn_slot[k].bpu_ras_tos;
                            ckpts[ckpt_free_i].br_mask      <= n_bmask;
                            ckpts[ckpt_free_i].pred_taken   <= rn_slot[k].pred_taken;
                            ckpts[ckpt_free_i].pred_target  <= rn_slot[k].pred_target;
                            ckpts[ckpt_free_i].bpu_ghr      <= rn_slot[k].bpu_ghr;
                            ckpts[ckpt_free_i].bpu_provider <= rn_slot[k].bpu_provider;
                            ckpts[ckpt_free_i].bpu_alt_pred <= rn_slot[k].bpu_alt_pred;
                            n_bmask[ckpt_free_i]             = 1'b1;
                        end

                        // Insert into IIQ0 (Pipe 0) or IIQ1 (Pipe 1)
                        if (rn_to_iiq0[k]) begin
                            logic [IIQ0_W-1:0] qi0;
                            qi0 = (k == 0) ? iiq0_free0_i : (rn_to_iiq0[0] ? iiq0_free1_i : iiq0_free0_i);
                            iiq0[qi0].valid    <= 1'b1;
                            iiq0[qi0].rob_idx  <= ridx;
                            iiq0[qi0].br_mask  <= d_br_mask[k];
                            iiq0[qi0].has_ckpt <= rn_need_ckpt[k];
                            iiq0[qi0].ckpt_id  <= ckpt_free_i;
                            iiq0[qi0].pc       <= rn_slot[k].pc;
                            iiq0[qi0].inst_len <= rn_slot[k].inst_len;
                            iiq0[qi0].unit     <= rn_uop[k].unit;
                            iiq0[qi0].alu_op   <= rn_uop[k].alu_op;
                            iiq0[qi0].br_op    <= rn_uop[k].br_op;
                            iiq0[qi0].mul_op   <= rn_uop[k].mul_op;
                            iiq0[qi0].div_op   <= rn_uop[k].div_op;
                            iiq0[qi0].clmul_op <= rn_uop[k].clmul_op;
                            iiq0[qi0].use_imm  <= rn_uop[k].use_imm;
                            iiq0[qi0].op_a_pc  <= rn_uop[k].op_a_pc;
                            iiq0[qi0].imm      <= rn_uop[k].imm;
                            iiq0[qi0].use_rs1  <= rn_uop[k].use_rs1;
                            iiq0[qi0].use_rs2  <= rn_uop[k].use_rs2;
                            iiq0[qi0].prs1     <= d_prs1[k];
                            iiq0[qi0].prs2     <= d_prs2[k];
                            iiq0[qi0].rs1_rdy  <= d_rs1_rdy[k];
                            iiq0[qi0].rs2_rdy  <= d_rs2_rdy[k];
                            iiq0[qi0].rd_wr    <= rn_alloc_int[k];
                            iiq0[qi0].prd      <= d_int_prd[k];
                            iiq0[qi0].p0_only  <= (rn_uop[k].unit == EU_BR);
                            iiq0[qi0].p1_only  <= 1'b0;
                        end
                        if (rn_to_iiq1[k]) begin
                            logic [IIQ1_W-1:0] qi1;
                            qi1 = (k == 0) ? iiq1_free0_i : (rn_to_iiq1[0] ? iiq1_free1_i : iiq1_free0_i);
                            iiq1[qi1].valid    <= 1'b1;
                            iiq1[qi1].rob_idx  <= ridx;
                            iiq1[qi1].br_mask  <= d_br_mask[k];
                            iiq1[qi1].has_ckpt <= 1'b0;
                            iiq1[qi1].ckpt_id  <= '0;
                            iiq1[qi1].pc       <= rn_slot[k].pc;
                            iiq1[qi1].inst_len <= rn_slot[k].inst_len;
                            iiq1[qi1].unit     <= rn_uop[k].unit;
                            iiq1[qi1].alu_op   <= rn_uop[k].alu_op;
                            iiq1[qi1].br_op    <= rn_uop[k].br_op;
                            iiq1[qi1].mul_op   <= rn_uop[k].mul_op;
                            iiq1[qi1].div_op   <= rn_uop[k].div_op;
                            iiq1[qi1].clmul_op <= rn_uop[k].clmul_op;
                            iiq1[qi1].use_imm  <= rn_uop[k].use_imm;
                            iiq1[qi1].op_a_pc  <= rn_uop[k].op_a_pc;
                            iiq1[qi1].imm      <= rn_uop[k].imm;
                            iiq1[qi1].use_rs1  <= rn_uop[k].use_rs1;
                            iiq1[qi1].use_rs2  <= rn_uop[k].use_rs2;
                            iiq1[qi1].prs1     <= d_prs1[k];
                            iiq1[qi1].prs2     <= d_prs2[k];
                            iiq1[qi1].rs1_rdy  <= d_rs1_rdy[k];
                            iiq1[qi1].rs2_rdy  <= d_rs2_rdy[k];
                            iiq1[qi1].rd_wr    <= rn_alloc_int[k];
                            iiq1[qi1].prd      <= d_int_prd[k];
                            iiq1[qi1].p0_only  <= 1'b0;
                            iiq1[qi1].p1_only  <= (rn_uop[k].unit inside {EU_MUL, EU_DIV, EU_CLMUL});
                        end

                        // Insert into FIQ
                        if (rn_is_fiq[k]) begin
                            logic [FIQ_W-1:0] fi;
                            fi = (k == 0) ? fiq_free0_i : (rn_is_fiq[0] ? fiq_free1_i : fiq_free0_i);
                            fiq[fi].valid     <= 1'b1;
                            fiq[fi].rob_idx   <= ridx;
                            fiq[fi].br_mask   <= d_br_mask[k];
                            fiq[fi].unit      <= rn_uop[k].unit;
                            fiq[fi].fpu_op    <= rn_uop[k].fpu_op;
                            fiq[fi].fma_op    <= rn_uop[k].fma_op;
                            fiq[fi].fp_double <= rn_uop[k].fp_double;
                            fiq[fi].fp_rm     <= rn_uop[k].fp_rm;
                            fiq[fi].fli_idx   <= rn_uop[k].rs1;
                            fiq[fi].use_rs1   <= rn_uop[k].use_rs1;
                            fiq[fi].use_rs2   <= rn_uop[k].use_rs2;
                            fiq[fi].use_rs3   <= rn_uop[k].use_rs3;
                            fiq[fi].rs1_fp    <= rn_uop[k].rs1_fp;
                            fiq[fi].rs2_fp    <= rn_uop[k].rs2_fp;
                            fiq[fi].prs1      <= d_prs1[k];
                            fiq[fi].prs2      <= d_prs2[k];
                            fiq[fi].prs3      <= d_prs3[k];
                            fiq[fi].rs1_rdy   <= d_rs1_rdy[k];
                            fiq[fi].rs2_rdy   <= d_rs2_rdy[k];
                            fiq[fi].rs3_rdy   <= d_rs3_rdy[k];
                            fiq[fi].rd_wr     <= rn_alloc_int[k] || rn_alloc_fp[k];
                            fiq[fi].rd_fp     <= rn_alloc_fp[k];
                            fiq[fi].prd       <= d_prd[k];
                        end
                    end
                end
                cur_br_mask_r <= n_bmask;
                if ((disp0_ok && rn_is_alu[0]) ^ (disp1_ok && rn_is_alu[1])) begin
                    iiq_rr_r <= ~iiq_rr_r;
                end
            end

            int_fl_chead   <= n_int_chead;
            int_fl_tail    <= n_int_tail;
            int_fl_shead   <= n_int_shead;
            fp_fl_chead    <= n_fp_chead;
            fp_fl_tail     <= n_fp_tail;
            fp_fl_shead    <= n_fp_shead;
            rob_head_r     <= n_rob_head;
            rob_tail_r     <= n_rob_tail;
            // Pure-FF conservative resource thresholds (headroom >= 2 covers max 2-wide dispatch,
            // completely severing ckpts/disp/commit from rob_free/int_fl/fp_fl flags!)
            rob_free_ge1_r <= ((rob_tail_r - rob_head_r) <= (ROB_W+1)'(ROB_SIZE - 3));
            rob_free_ge2_r <= ((rob_tail_r - rob_head_r) <= (ROB_W+1)'(ROB_SIZE - 4));
            int_fl_ge1_r   <= ((int_fl_tail - int_fl_shead) >= (PRF_W+1)'(3));
            int_fl_ge2_r   <= ((int_fl_tail - int_fl_shead) >= (PRF_W+1)'(4));
            fp_fl_ge1_r    <= ((fp_fl_tail  - fp_fl_shead)  >= (PRF_W+1)'(3));
            fp_fl_ge2_r    <= ((fp_fl_tail  - fp_fl_shead)  >= (PRF_W+1)'(4));
            int_arat       <= n_int_arat;
            fp_arat        <= n_fp_arat;
            int_srat       <= n_int_srat;
            fp_srat        <= n_fp_srat;
        end
    end

    // =========================================================================
    // 9. Simulation-Only In-Order Retirement Stream Serializer (0 FPGA Cost!)
    // =========================================================================
`ifndef SYNTHESIS
    // Shadow architectural integer register file purely for retirement_t.rd_value
    logic [31:0] sim_prf_shadow [PRF_SIZE];
    localparam int SIM_FIFO_SZ = 16384;
    retirement_t sim_fifo [SIM_FIFO_SZ];
    int unsigned sim_fifo_head;
    int unsigned sim_fifo_tail;
    logic [63:0] sim_ret_order;
    retirement_t sim_ret_out;

    assign retired = sim_ret_out;

    initial begin
        for (int i = 0; i < PRF_SIZE; i++) begin sim_prf_shadow[i] = 32'd0; end
        sim_fifo_head = 0;
        sim_fifo_tail = 0;
        sim_ret_order = 64'd0;
        sim_ret_out   = '0;
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sim_fifo_head <= 0;
            sim_fifo_tail <= 0;
            sim_ret_order <= 64'd0;
            sim_ret_out   <= '0;
        end
        else begin
            int unsigned n_tail;
            int unsigned n_head;
            logic [63:0] n_ord;

            // Track live Int PRF values for exact retirement_t.rd_value logging
            for (int w = 0; w < 3; w++) begin
                if (iprf_we[w] && (iprf_waddr[w] != 6'd0)) begin
                    sim_prf_shadow[iprf_waddr[w]] <= iprf_wdata[w];
                end
            end

            n_tail = sim_fifo_tail;
            n_head = sim_fifo_head;
            n_ord  = sim_ret_order;

            // Push Slot 0 commit or trap
            if (c0_trap) begin
                retirement_t r;
                r             = '0;
                r.valid       = 1'b1;
                r.order       = n_ord;
                r.pc          = c0_trap_pc;
                r.instruction = c0_trap_inst;
                r.pc_after    = mtvec_out;
                r.trap        = 1'b1;
                r.cause       = c0_trap_cause;
                sim_fifo[n_tail % SIM_FIFO_SZ] <= r;
                n_tail = n_tail + 1;
                n_ord  = n_ord + 64'd1;
            end
            else if (c0_retires) begin
                retirement_t r;
                logic [31:0] rdv;
                r                  = '0;
                r.valid            = 1'b1;
                r.order            = n_ord;
                r.pc               = h0.pc;
                r.instruction      = h0.raw_inst;
                r.pc_after         = (h0_is_mret && c0_serial_done) ? mepc_out : h0.pc_after;
                r.halt             = h0_wfi_halt;
                r.rd_write         = h0.rd_wr && !h0.rd_fp && (h0.rd_arch != 5'd0);
                r.rd               = r.rd_write ? h0.rd_arch : 5'd0;
                rdv                = (serial_csr_wb_valid && (serial_csr_wb_prd == h0.prd))
                                     ? serial_csr_wb_data : sim_prf_shadow[h0.prd];
                r.rd_value         = r.rd_write ? rdv : 32'd0;
                r.memory_completed = h0.mem_completed;
                r.memory_address   = h0.mem_addr;
                r.read_mask        = h0.mem_rmask;
                r.write_mask       = h0.mem_wmask;
                r.read_value       = h0.mem_rval;
                r.write_value      = h0.mem_wval;
                sim_fifo[n_tail % SIM_FIFO_SZ] <= r;
                n_tail = n_tail + 1;
                n_ord  = n_ord + 64'd1;
            end

            // Push Slot 1 commit (when 2-wide!)
            if (c1_normal) begin
                retirement_t r;
                r                  = '0;
                r.valid            = 1'b1;
                r.order            = n_ord;
                r.pc               = h1.pc;
                r.instruction      = h1.raw_inst;
                r.pc_after         = h1.pc_after;
                r.rd_write         = h1.rd_wr && !h1.rd_fp && (h1.rd_arch != 5'd0);
                r.rd               = r.rd_write ? h1.rd_arch : 5'd0;
                r.rd_value         = r.rd_write ? sim_prf_shadow[h1.prd] : 32'd0;
                r.memory_completed = h1.mem_completed;
                r.memory_address   = h1.mem_addr;
                r.read_mask        = h1.mem_rmask;
                r.write_mask       = h1.mem_wmask;
                r.read_value       = h1.mem_rval;
                r.write_value      = h1.mem_wval;
                sim_fifo[n_tail % SIM_FIFO_SZ] <= r;
                n_tail = n_tail + 1;
                n_ord  = n_ord + 64'd1;
            end

            // Pop 1 record per cycle to report.retired[0]
            if (n_head != sim_fifo_tail) begin
                sim_ret_out <= sim_fifo[n_head % SIM_FIFO_SZ];
                n_head       = n_head + 1;
            end
            else begin
                sim_ret_out <= '0;
            end

            sim_fifo_head <= n_head;
            sim_fifo_tail <= n_tail;
            sim_ret_order <= n_ord;
        end
    end
`else
    assign retired = '0;
`endif
endmodule
