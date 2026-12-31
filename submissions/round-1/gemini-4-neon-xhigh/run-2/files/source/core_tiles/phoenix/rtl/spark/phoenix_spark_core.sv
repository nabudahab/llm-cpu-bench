`ifndef PHOENIX_SPARK_CORE_SV
`define PHOENIX_SPARK_CORE_SV
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "datapath_report_pkg.vh"
`include "datapath_report_if.vh"
`include "core_uarch_pkg.vh"
`include "phoenix_pkg.vh"

// Spark-2W: 2-wide in-order superscalar RV32IMAFDCB + Zicsr + Zifencei +
// Zicond + Zcb + Zfa processor core with non-blocking scoreboard.
//
// Pipeline:
//   F1: PC generation, 64-bit I-cache lookup, BRAM TAGE/BTB/RAS lookup
//   F2: I-cache response -> 16-entry halfword Fetch Queue (handles RVC straddling)
//   D1: 2-wide parcel extraction + RVC decompress -> 2-slot dec_q
//   D2: 2-wide decode -> circular Issue Buffer (is_q[0..3], decoupled from IS)
//   IS: 2-wide scoreboard hazard check, LVT LUTRAM Int/FP RF read + bypass
//   E1: Dedicated ALU0 (e1_0), ALU1 (e1_1), Branch (e1_br), LSU (e1_lsu) lanes;
//       MUL, DIV, FPU units launched directly from IS
//   E2: ALU0/ALU1/BR writeback, async completion for LSU / MUL / DIV / FPU
module phoenix_spark_core #(
    parameter logic [31:0] HART_ID    = 32'd0,
    parameter logic [31:0] RESET_PC   = 32'd0,
    parameter int          BTB_BITS   = 9,
    parameter int          BASE_BITS  = 11,
    parameter int          TAG_BITS   = 10,
    parameter int          RAS_DEPTH  = 16,
    parameter bit          DUAL_ISSUE = 1'b1,
    parameter bit          SHARED_FPU = 1'b0,
    parameter bit          DIV_RADIX2 = 1'b0,
    parameter bit          SIMPLE_BPU = 1'b0
) (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,
    output logic        ic_req_valid,
    output logic [31:0] ic_req_pc,
    output logic        ic_kill_req,
    output logic        ic_invalidate,
    input  logic        ic_busy,
    input  logic        ic_resp_valid,
    input  logic        ic_resp_hit,
    input  logic [63:0] ic_resp_data,
    input  logic        ic_resp_error,
    output logic                 dc_req_valid,
    output phoenix_pkg::lsu_op_t dc_req_op,
    output logic [31:0]          dc_req_addr,
    output logic [63:0]          dc_req_wdata,
    output logic                 dc_clear_res,
    output logic                 dc_halt_flush,
    output logic                 dc_clean_req,
    input  logic                 dc_req_ready,
    input  logic                 dc_resp_valid,
    input  logic [63:0]          dc_resp_rdata,
    input  logic                 dc_resp_error,
    input  logic                 dc_sb_empty,
    input  logic                 dc_clean_done,
    input  logic                 dc_wb_error,
    output logic                 fpu_req_valid,
    output logic [2:0]           fpu_req_unit,
    output logic [4:0]           fpu_req_op,
    output logic [2:0]           fpu_req_sub,
    output logic                 fpu_req_dbl,
    output logic [2:0]           fpu_req_rm,
    output logic [63:0]          fpu_req_a,
    output logic [63:0]          fpu_req_b,
    output logic [63:0]          fpu_req_c,
    output logic [10:0]          fpu_req_tag,
    input  logic                 fpu_req_ready,
    input  logic                 fpu_resp_valid,
    input  logic [63:0]          fpu_resp_data,
    input  logic [4:0]           fpu_resp_fflags,
    input  logic [10:0]          fpu_resp_tag,
    output logic                 halted,
    datapath_report_if.producer  report
);
    import riscv_pkg::*;
    import trap_causes_pkg::*;
    import datapath_report_pkg::*;
    import phoenix_pkg::*;

    localparam int FQ_DEPTH = 16;
    localparam int FQ_W     = 4;
    localparam int IS_DEPTH = DUAL_ISSUE ? 4 : 2;
    localparam int IS_W     = DUAL_ISSUE ? 2 : 1;
    localparam int INT_NR   = DUAL_ISSUE ? 4 : 2;
    localparam int FP_NR    = DUAL_ISSUE ? 4 : 3;
    localparam int SIM_Q_N  = 32;
    localparam int SIM_Q_W  = 5;
    localparam int TAG_W    = 11; // {is_fp(1), rd(5), sim_id(5)}

    // =========================================================================
    // Global Control / Redirect / Flush / Halt Signals
    // =========================================================================
    logic        frontend_flush;
    logic [31:0] redirect_pc;
    logic        br_mispredict;
    logic [31:0] br_correct_pc;
    bp_update_t  bpu_upd;

    logic        trap_take;
    logic [31:0] trap_pc;
    logic [31:0] trap_cause;
    logic [31:0] trap_tval;
    logic [31:0] trap_raw_instr;
    logic        mret_take;

    logic        wfi_sleeping;
    logic [31:0] wfi_pc;
    logic [31:0] wfi_next_pc;
    logic [31:0] wfi_raw_instr;
    logic        halted_r;
    logic        finish_on_wfi;

`ifndef SYNTHESIS
    initial finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
`else
    assign finish_on_wfi = 1'b0;
`endif

    assign halted        = halted_r;
    assign dc_halt_flush = halted_r;

    // =========================================================================
    // CSR File Instance
    // =========================================================================
    logic        csr_req_valid;
    logic        csr_write_en;
    logic [11:0] csr_addr;
    sys_op_t     csr_op;
    logic [31:0] csr_src_val;
    logic [31:0] csr_wdata;
    logic [4:0]  csr_rs1_idx;
    logic [31:0] csr_rdata;
    logic        fpu_fflags_we;
    logic [4:0]  fpu_fflags_or;
    logic        fpu_dirty_set;
    logic [1:0]  retire_inc;
    logic [1:0]  retire_inc_r;
    logic        fs_enabled;
    logic [2:0]  frm_val;
    logic [31:0] mstatus_val;
    logic [31:0] mtvec_val;
    logic [31:0] mepc_val;
    logic [31:0] mie_val;
    logic [31:0] mip_val;
    logic        irq_pending;
    logic [31:0] irq_cause;
    logic        wfi_wake;

    always_comb begin
        logic is_write_op;
        is_write_op  = (csr_op == SYS_CSRRW || csr_op == SYS_CSRRWI || csr_rs1_idx != 5'd0);
        csr_write_en = csr_req_valid && is_write_op;
        case (csr_op)
            SYS_CSRRW, SYS_CSRRWI: begin
                csr_wdata = csr_src_val;
            end

            SYS_CSRRS, SYS_CSRRSI: begin
                csr_wdata = csr_rdata | csr_src_val;
            end

            SYS_CSRRC, SYS_CSRRCI: begin
                csr_wdata = csr_rdata & ~csr_src_val;
            end

            default: begin
                csr_wdata = csr_rdata;
            end
        endcase
    end

    phoenix_csr #(.HART_ID(HART_ID)) u_csr (
        .clk            (clk),
        .n_rst          (n_rst),
        .read_addr      (csr_addr),
        .read_data      (csr_rdata),
        .write_en       (csr_write_en),
        .write_addr     (csr_addr),
        .write_data     (csr_wdata),
        .fp_flags_we    (fpu_fflags_we),
        .fp_flags_set   (fpu_fflags_or),
        .fp_dirty_set   (fpu_dirty_set),
        .retire_count   (retire_inc_r),
        .trap_enter     (trap_take),
        .trap_pc        (trap_pc),
        .trap_cause     (trap_cause),
        .trap_val       (trap_tval),
        .mret_exec      (mret_take),
        .wb_err_valid   (dc_wb_error),
        .wb_err_line    (32'd0),
        .soft_irq       (soft_irq),
        .timer_irq      (timer_irq),
        .external_irq   (external_irq),
        .mstatus_out    (mstatus_val),
        .mtvec_out      (mtvec_val),
        .mepc_out       (mepc_val),
        .mie_out        (mie_val),
        .mip_out        (mip_val),
        .fs_enabled_out (fs_enabled),
        .frm_out        (frm_val),
        .irq_pending_out(irq_pending),
        .irq_cause_out  (irq_cause),
        .wfi_wake_out   (wfi_wake)
    );

    // =========================================================================
    // Branch Prediction Unit (F1 -> F2)
    // =========================================================================
    logic        bpu_lookup_en;
    logic [31:0] bpu_lookup_pc;
    logic        bpu_pred_hit;
    logic        bpu_pred_taken;
    logic [1:0]  bpu_pred_hw;
    logic [31:0] bpu_pred_target;
    bp_info_t    bpu_pred_info;

    phoenix_bpu #(
        .BTB_BITS  (BTB_BITS),
        .BASE_BITS (BASE_BITS),
        .TAG_BITS  (TAG_BITS),
        .RAS_DEPTH (RAS_DEPTH),
        .SIMPLE_BPU(SIMPLE_BPU)
    ) u_bpu (
        .clk        (clk),
        .n_rst      (n_rst),
        .invalidate (ic_invalidate),
        .lookup_en  (bpu_lookup_en),
        .lookup_pc  (bpu_lookup_pc),
        .pred_hit   (bpu_pred_hit),
        .pred_taken (bpu_pred_taken),
        .pred_br_hw (bpu_pred_hw),
        .pred_target(bpu_pred_target),
        .pred_info  (bpu_pred_info),
        .upd        (bpu_upd)
    );

    // =========================================================================
    // F1 -> F2 -> 16-Entry Halfword Fetch Queue
    // =========================================================================
    typedef struct packed {
        logic [15:0] hw;
        logic [30:0] pc_hi; // pc[31:1]
        logic        err;
        logic        bp_valid;
        bp_info_t    bp_info;
    } fq_entry_t;

    fq_entry_t          fq [0:FQ_DEPTH-1];
    logic [FQ_W-1:0]    fq_head;
    logic [FQ_W-1:0]    fq_tail;
    logic [FQ_W:0]      fq_count;

    logic [31:0]        fetch_pc;
    logic               f2_pending;
    logic [31:0]        f2_pc;
    logic               f2_discard;
    logic               f2_bp_latched;
    logic               f2_bp_hit_r;
    logic               f2_bp_taken_r;
    logic [1:0]         f2_bp_hw_r;
    logic [31:0]        f2_bp_target_r;
    bp_info_t           f2_bp_info_r;
    logic               f2_straddle_pend;
    logic [31:0]        f2_straddle_tgt;

    logic               f2_use_bp_hit;
    logic               f2_use_bp_taken;
    logic [1:0]         f2_use_bp_hw;
    logic [31:0]        f2_use_bp_target;
    bp_info_t           f2_use_bp_info;

    assign f2_use_bp_hit    = f2_bp_latched ? f2_bp_hit_r    : bpu_pred_hit;
    assign f2_use_bp_taken  = f2_bp_latched ? f2_bp_taken_r  : bpu_pred_taken;
    assign f2_use_bp_hw     = f2_bp_latched ? f2_bp_hw_r     : bpu_pred_hw;
    assign f2_use_bp_target = f2_bp_latched ? f2_bp_target_r : bpu_pred_target;
    assign f2_use_bp_info   = f2_bp_latched ? f2_bp_info_r   : bpu_pred_info;

    // D1 pop count (0..4 halfwords), driven purely from FQ and dec_q/is_q counts.
    logic [2:0] fq_pop_cnt;

    // F2 push computation from ic_resp_data (decoupled from frontend_flush so fq
    // storage FFs never carry a flush reset pin; push counts for taken vs not-taken
    // are precomputed in parallel so TAGE pred_taken only drives the final 2:1 mux).
    logic        f2_push_valid;
    logic [2:0]  f2_push_cnt_nt;
    logic [2:0]  f2_push_cnt_tk;
    logic        f2_use_tk_cnt;
    fq_entry_t   f2_push_items [0:3];
    logic        f2_bpu_redirect;
    logic [31:0] f2_bpu_redir_pc;
    logic        f2_enter_straddle;

    always_comb begin
        logic [1:0]  start_hw;
        logic [1:0]  tk_end_hw;
        logic [15:0] hws [0:3];
        logic        br_is_32;
        logic        hw3_is_32;
        logic [1:0]  idx_hw;

        idx_hw            = 2'd0;
        f2_push_valid     = f2_pending && ic_resp_valid && !f2_discard && !wfi_sleeping && !halted_r;
        f2_bpu_redirect   = 1'b0;
        f2_bpu_redir_pc   = 32'd0;
        f2_enter_straddle = 1'b0;
        for (int i = 0; i < 4; i++) begin
            f2_push_items[i] = '0;
            hws[i]           = ic_resp_data[16*i +: 16];
        end

        start_hw  = f2_pc[2:1];
        br_is_32  = (hws[f2_use_bp_hw][1:0] == 2'b11);
        hw3_is_32 = (hws[3][1:0] == 2'b11);
        if (!br_is_32) begin
            tk_end_hw = f2_use_bp_hw;
        end
        else if (f2_use_bp_hw != 2'd3) begin
            tk_end_hw = f2_use_bp_hw + 2'd1;
        end
        else begin
            tk_end_hw = 2'd3;
        end

        f2_push_cnt_nt = f2_straddle_pend ? 3'd1 : (3'(2'd3 - start_hw) + 3'd1);
        f2_push_cnt_tk = f2_straddle_pend ? 3'd1 : (3'(tk_end_hw - start_hw) + 3'd1);
        f2_use_tk_cnt  = !f2_straddle_pend && !ic_resp_error && f2_use_bp_taken && (f2_use_bp_hw >= start_hw);

        // Compute fq write items unconditionally (outside f2_push_valid) so fq FFs
        // never synthesize a synchronous /R reset pin driven by ic_resp_valid.
        for (int i = 0; i < 4; i++) begin
            idx_hw = (f2_straddle_pend && i == 0) ? 2'd0 : (start_hw + 2'(i));
            f2_push_items[i].hw       = hws[idx_hw];
            f2_push_items[i].pc_hi    = {f2_pc[31:3], idx_hw};
            f2_push_items[i].err      = ic_resp_error;
            f2_push_items[i].bp_valid = !f2_straddle_pend && !ic_resp_error && f2_use_bp_hit && (idx_hw == f2_use_bp_hw);
            f2_push_items[i].bp_info  = f2_use_bp_info;
            if (SIMPLE_BPU) begin
                f2_push_items[i].bp_info.ghr_snapshot = '0;
                f2_push_items[i].bp_info.ras_tos      = '0;
                f2_push_items[i].bp_info.tage_prov    = '0;
            end
        end

        if (f2_push_valid) begin
            if (f2_straddle_pend) begin
                f2_bpu_redirect = 1'b1;
                f2_bpu_redir_pc = f2_straddle_tgt;
            end
            else if (f2_use_tk_cnt) begin
                if (!hw3_is_32 || f2_use_bp_hw != 2'd3) begin
                    f2_bpu_redirect = 1'b1;
                    f2_bpu_redir_pc = f2_use_bp_target;
                end
                else begin
                    f2_enter_straddle = 1'b1;
                end
            end
        end
    end

    // Issue F1 purely from registered state (decouples inst_cache BRAM ENBWREN
    // completely from ic_resp_valid, f2_bpu_redirect, and frontend_flush;
    // ic_kill_req squashes only the single s2_req_valid FF on a flush).
    logic f1_can_fetch;
    assign f1_can_fetch = !wfi_sleeping && !halted_r && !ic_busy &&
                          (!fq_count[4] && !fq_count[3]);

    assign ic_req_valid  = f1_can_fetch;
    assign ic_req_pc     = {fetch_pc[31:3], 3'b000};
    assign ic_kill_req   = frontend_flush;
    assign bpu_lookup_en = f1_can_fetch;
    assign bpu_lookup_pc = fetch_pc;

    // =========================================================================
    // D1 Stage: 2-Wide Parcel Extraction + RVC Decompress -> dec_q[0..1]
    // =========================================================================
    fq_entry_t fq0;
    fq_entry_t fq1;
    fq_entry_t fq2;
    fq_entry_t fq3;
    assign fq0 = fq[fq_head];
    assign fq1 = fq[fq_head + FQ_W'(1)];
    assign fq2 = DUAL_ISSUE ? fq[fq_head + FQ_W'(2)] : '0;
    assign fq3 = DUAL_ISSUE ? fq[fq_head + FQ_W'(3)] : '0;

    logic        d0_avail;
    logic        d1_avail;
    logic        d0_is_c;
    logic        d1_is_c;
    logic        d0_fault;
    logic        d1_fault;
    logic [31:0] d0_pc;
    logic [31:0] d1_pc;
    logic [31:0] d0_fault_addr;
    logic [31:0] d1_fault_addr;
    logic [15:0] d0_parcel;
    logic [15:0] d1_parcel;
    logic [31:0] d0_raw;
    logic [31:0] d1_raw;
    logic [31:0] d0_exp32;
    logic [31:0] d1_exp32;
    logic        d0_c_ill;
    logic        d1_c_ill;
    bp_info_t    d0_bp;
    bp_info_t    d1_bp;
    logic [1:0]  d0_hw_len;
    logic [1:0]  d1_hw_len;

    always_comb begin
        fq_entry_t     e_a;
        fq_entry_t     e_b;
        logic [FQ_W:0] rem;

        e_a           = '0;
        e_b           = '0;
        rem           = '0;
        d0_avail      = 1'b0;
        d0_is_c       = 1'b0;
        d0_fault      = 1'b0;
        d0_pc         = {fq0.pc_hi, 1'b0};
        d0_fault_addr = d0_pc;
        d0_parcel     = fq0.hw;
        d0_raw        = 32'd0;
        d0_bp         = fq0.bp_valid ? fq0.bp_info : '0;
        d0_hw_len     = 2'd0;

        if (fq_count >= (FQ_W+1)'(1)) begin
            if (fq0.err) begin
                d0_avail      = 1'b1;
                d0_fault      = 1'b1;
                d0_fault_addr = d0_pc;
                d0_hw_len     = 2'd1;
            end
            else if (fq0.hw[1:0] != 2'b11) begin
                d0_avail  = 1'b1;
                d0_is_c   = 1'b1;
                d0_raw    = {16'd0, fq0.hw};
                d0_hw_len = 2'd1;
            end
            else if (fq_count >= (FQ_W+1)'(2)) begin
                d0_avail  = 1'b1;
                d0_is_c   = 1'b0;
                d0_hw_len = 2'd2;
                if (fq1.err) begin
                    d0_fault      = 1'b1;
                    d0_fault_addr = d0_pc + 32'd2;
                end
                else begin
                    d0_raw = {fq1.hw, fq0.hw};
                end
                if (!fq0.bp_valid && fq1.bp_valid && fq1.bp_info.pred_taken) begin
                    d0_bp             = fq1.bp_info;
                    d0_bp.pred_taken  = 1'b1;
                    d0_bp.pred_target = ~d0_pc;
                end
            end
        end

        d1_avail      = 1'b0;
        d1_is_c       = 1'b0;
        d1_fault      = 1'b0;
        d1_pc         = 32'd0;
        d1_fault_addr = 32'd0;
        d1_parcel     = 16'd0;
        d1_raw        = 32'd0;
        d1_bp         = '0;
        d1_hw_len     = 2'd0;

        if (DUAL_ISSUE && d0_avail && !d0_fault && !d0_bp.pred_taken) begin
            e_a       = (d0_hw_len == 2'd1) ? fq1 : fq2;
            e_b       = (d0_hw_len == 2'd1) ? fq2 : fq3;
            rem       = fq_count - (FQ_W+1)'(d0_hw_len);
            d1_pc     = {e_a.pc_hi, 1'b0};
            d1_parcel = e_a.hw;
            d1_bp     = e_a.bp_valid ? e_a.bp_info : '0;
            if (rem >= (FQ_W+1)'(1)) begin
                if (e_a.err) begin
                    d1_avail      = 1'b1;
                    d1_fault      = 1'b1;
                    d1_fault_addr = d1_pc;
                    d1_hw_len     = 2'd1;
                end
                else if (e_a.hw[1:0] != 2'b11) begin
                    d1_avail  = 1'b1;
                    d1_is_c   = 1'b1;
                    d1_raw    = {16'd0, e_a.hw};
                    d1_hw_len = 2'd1;
                end
                else if (rem >= (FQ_W+1)'(2)) begin
                    d1_avail  = 1'b1;
                    d1_is_c   = 1'b0;
                    d1_hw_len = 2'd2;
                    if (e_b.err) begin
                        d1_fault      = 1'b1;
                        d1_fault_addr = d1_pc + 32'd2;
                    end
                    else begin
                        d1_raw = {e_b.hw, e_a.hw};
                    end
                    if (!e_a.bp_valid && e_b.bp_valid && e_b.bp_info.pred_taken) begin
                        d1_bp             = e_b.bp_info;
                        d1_bp.pred_taken  = 1'b1;
                        d1_bp.pred_target = ~d1_pc;
                    end
                end
            end
        end
    end

    phoenix_decompress u_decomp0 (.parcel(d0_parcel), .instr32(d0_exp32), .illegal(d0_c_ill));

    if (DUAL_ISSUE) begin : gen_decomp1
        phoenix_decompress u_decomp1 (.parcel(d1_parcel), .instr32(d1_exp32), .illegal(d1_c_ill));
    end
    else begin : gen_no_decomp1
        assign d1_exp32 = 32'd0;
        assign d1_c_ill = 1'b0;
    end

    // D1 -> D2 pipeline register (dec_q[0..1], non-reset payload + resettable valid bits).
    typedef struct packed {
        logic        fault;
        logic        is_c;
        logic        c_ill;
        logic [31:0] pc;
        logic [31:0] fault_addr;
        logic [31:0] instr32;
        logic [31:0] raw_instr;
        bp_info_t    bp;
    } dec_slot_t;

    dec_slot_t  dec_q [0:1];
    logic [1:0] dec_q_v;
    dec_slot_t  d1_out0;
    dec_slot_t  d1_out1;

    always_comb begin
        d1_out0.fault      = d0_fault;
        d1_out0.is_c       = d0_is_c;
        d1_out0.c_ill      = d0_is_c && d0_c_ill;
        d1_out0.pc         = d0_pc;
        d1_out0.fault_addr = d0_fault_addr;
        d1_out0.instr32    = d0_is_c ? d0_exp32 : d0_raw;
        d1_out0.raw_instr  = d0_raw;
        d1_out0.bp         = d0_bp;

        d1_out1.fault      = d1_fault;
        d1_out1.is_c       = d1_is_c;
        d1_out1.c_ill      = d1_is_c && d1_c_ill;
        d1_out1.pc         = d1_pc;
        d1_out1.fault_addr = d1_fault_addr;
        d1_out1.instr32    = d1_is_c ? d1_exp32 : d1_raw;
        d1_out1.raw_instr  = d1_raw;
        d1_out1.bp         = d1_bp;
    end

    // =========================================================================
    // D2 Stage: 2-Wide Decode -> Circular Issue Buffer (is_q[0..IS_DEPTH-1])
    // =========================================================================
    decoded_op_t d2_op0;
    decoded_op_t d2_op1;

    phoenix_decode u_dec0 (
        .valid_in          (dec_q_v[0] && !dec_q[0].fault),
        .instr32           (dec_q[0].instr32),
        .raw_instr         (dec_q[0].raw_instr),
        .is_compressed     (dec_q[0].is_c),
        .decompress_illegal(dec_q[0].c_ill),
        .fs_enabled        (fs_enabled),
        .frm               (frm_val),
        .op                (d2_op0)
    );

    if (DUAL_ISSUE) begin : gen_dec1
        phoenix_decode u_dec1 (
            .valid_in          (dec_q_v[1] && !dec_q[1].fault),
            .instr32           (dec_q[1].instr32),
            .raw_instr         (dec_q[1].raw_instr),
            .is_compressed     (dec_q[1].is_c),
            .decompress_illegal(dec_q[1].c_ill),
            .fs_enabled        (fs_enabled),
            .frm               (frm_val),
            .op                (d2_op1)
        );
    end
    else begin : gen_no_dec1
        assign d2_op1 = '0;
    end

    typedef struct packed {
        logic        valid;
        logic        fetch_fault;
        logic [31:0] pc;
        logic [31:0] fault_addr;
        decoded_op_t op;
        bp_info_t    bp;
    } is_slot_t;

    is_slot_t          is_q [0:IS_DEPTH-1];
    logic [IS_W:0]     is_count;
    is_slot_t          d2_slot0;
    is_slot_t          d2_slot1;

    always_comb begin
        d2_slot0             = '0;
        d2_slot0.valid       = 1'b1;
        d2_slot0.fetch_fault = dec_q[0].fault;
        d2_slot0.pc          = dec_q[0].pc;
        d2_slot0.fault_addr  = dec_q[0].fault_addr;
        d2_slot0.op          = d2_op0;
        d2_slot0.bp          = dec_q[0].bp;

        d2_slot1             = '0;
        d2_slot1.valid       = 1'b1;
        d2_slot1.fetch_fault = dec_q[1].fault;
        d2_slot1.pc          = dec_q[1].pc;
        d2_slot1.fault_addr  = dec_q[1].fault_addr;
        d2_slot1.op          = d2_op1;
        d2_slot1.bp          = dec_q[1].bp;
    end

    // Pure-FF push/pull handshakes decouple FQ, D1, and D2 completely from IS/E1/dcache.
    logic       d2_can_push;
    logic [1:0] d2_push_cnt;
    logic       d1_can_pull;
    logic [1:0] d1_next_v;

    assign d2_can_push = DUAL_ISSUE ? (is_count <= (IS_W+1)'(2)) : (is_count <= (IS_W+1)'(1));
    assign d2_push_cnt = (d2_can_push && !wfi_sleeping && !halted_r && dec_q_v[0])
                       ? ((DUAL_ISSUE && dec_q_v[1]) ? 2'd2 : 2'd1)
                       : 2'd0;
    assign d1_can_pull = (!dec_q_v[0] || d2_can_push) && !wfi_sleeping && !halted_r;

    always_comb begin
        fq_pop_cnt = 3'd0;
        d1_next_v  = dec_q_v;
        if (d1_can_pull) begin
            if (DUAL_ISSUE && d0_avail && d1_avail) begin
                fq_pop_cnt = {1'b0, d0_hw_len} + {1'b0, d1_hw_len};
                d1_next_v  = 2'b11;
            end
            else if (d0_avail) begin
                fq_pop_cnt = {1'b0, d0_hw_len};
                d1_next_v  = 2'b01;
            end
            else begin
                fq_pop_cnt = 3'd0;
                d1_next_v  = 2'b00;
            end
        end
    end

    // =========================================================================
    // Register Files (LVT Distributed LUTRAM: Int 4R3W/2R3W, FP 4R2W/3R2W)
    // =========================================================================
    logic [INT_NR-1:0][4:0]  int_raddr;
    logic [INT_NR-1:0][31:0] int_rdata;
    logic [2:0]              int_wen;
    logic [2:0][4:0]         int_waddr;
    logic [2:0][31:0]        int_wdata;

    phoenix_regfile_lvt #(
        .N_REGS (32),
        .DATA_W (32),
        .N_READ (INT_NR),
        .N_WRITE(3),
        .X0_ZERO(1'b1)
    ) u_int_rf (
        .clk  (clk),
        .n_rst(n_rst),
        .raddr(int_raddr),
        .rdata(int_rdata),
        .wen  (int_wen),
        .waddr(int_waddr),
        .wdata(int_wdata)
    );

    logic [FP_NR-1:0][4:0]  fp_raddr;
    logic [FP_NR-1:0][63:0] fp_rdata;
    logic [1:0]             fp_wen;
    logic [1:0][4:0]        fp_waddr;
    logic [1:0][63:0]       fp_wdata;

    phoenix_regfile_lvt #(
        .N_REGS (32),
        .DATA_W (64),
        .N_READ (FP_NR),
        .N_WRITE(2),
        .X0_ZERO(1'b0)
    ) u_fp_rf (
        .clk  (clk),
        .n_rst(n_rst),
        .raddr(fp_raddr),
        .rdata(fp_rdata),
        .wen  (fp_wen),
        .waddr(fp_waddr),
        .wdata(fp_wdata)
    );

    // =========================================================================
    // Dedicated E1 Execution Lanes (ALU0, ALU1, Branch, LSU)
    // =========================================================================
    typedef struct packed {
        logic [31:0]        pc;
        logic [31:0]        next_seq_pc;
        alu_op_t            alu_op;
        logic               use_imm;
        logic [31:0]        imm;
        logic               rd_write;
        logic [4:0]         rd;
        logic               pred_taken;
        logic [31:0]        rs1_i;
        logic [31:0]        rs2_i;
        logic [SIM_Q_W-1:0] sim_id;
    } e1_alu_t;

    typedef struct packed {
        logic               from_l1;
        logic [31:0]        pc;
        logic [31:0]        next_seq_pc;
        branch_op_t         branch_op;
        logic [31:0]        imm;
        logic [4:0]         rs1;
        logic [4:0]         rd;
        logic               rd_write;
        logic [31:0]        rs1_i;
        logic [31:0]        rs2_i;
        bp_info_t           bp;
        logic [SIM_Q_W-1:0] sim_id;
    } e1_br_t;

    typedef struct packed {
        logic               from_l1;
        logic               is_atom;
        lsu_op_t            lsu_op;
        logic [1:0]         align_sz; // 0=byte, 1=half, 2=word, 3=double
        logic [31:0]        pc;
        logic [31:0]        next_seq_pc;
        logic [31:0]        imm;      // pre-zeroed for LR/SC/AMO
        logic [31:0]        rs1_i;
        logic [63:0]        wdata;    // pre-muxed integer/FP store data
        logic [31:0]        raw_instr;
        logic [31:0]        trap_cause;
        logic               rd_write;
        logic               rd_fp;
        logic [4:0]         rd;
        logic               pred_taken;
        logic [SIM_Q_W-1:0] sim_id;
    } e1_lsu_t;

    // Resettable valid flags + non-reset payloads keep issue0/issue1 fanout tiny.
    logic    e1_0_v;
    logic    e1_1_v;
    logic    e1_br_v;
    logic    e1_lsu_v;
    logic    e1_lsu_paired_l1;
    e1_alu_t e1_0_p;
    e1_alu_t e1_1_p;
    e1_br_t  e1_br_p;
    e1_lsu_t e1_lsu_p;

    // E2 integer writeback registers (from E1 ALU0/BR0/CSR and E1 ALU1/BR1).
    logic               e2_0_valid;
    logic               e2_0_rd_we;
    logic [4:0]         e2_0_rd;
    logic [31:0]        e2_0_val;
    logic [SIM_Q_W-1:0] e2_0_sim_id;

    logic               e2_1_valid;
    logic               e2_1_rd_we;
    logic [4:0]         e2_1_rd;
    logic [31:0]        e2_1_val;
    logic [SIM_Q_W-1:0] e2_1_sim_id;

    // Dual ALUs (combinational in E1, driven directly from e1_0_p / e1_1_p FFs).
    logic [31:0] alu0_res;
    logic [31:0] alu1_res;

    phoenix_alu u_alu0 (
        .op    (e1_0_p.alu_op),
        .a     (e1_0_p.rs1_i),
        .b     (e1_0_p.use_imm ? e1_0_p.imm : e1_0_p.rs2_i),
        .pc    (e1_0_p.pc),
        .result(alu0_res)
    );

    if (DUAL_ISSUE) begin : gen_alu1
        phoenix_alu u_alu1 (
            .op    (e1_1_p.alu_op),
            .a     (e1_1_p.rs1_i),
            .b     (e1_1_p.use_imm ? e1_1_p.imm : e1_1_p.rs2_i),
            .pc    (e1_1_p.pc),
            .result(alu1_res)
        );
    end
    else begin : gen_no_alu1
        assign alu1_res = 32'd0;
    end

    // LSU E1 stall (pure FF: e1_lsu_v, lsu_out_valid, dc_req_ready).
    logic lsu_out_valid;
    logic lsu_out_blocking;
    logic lsu_bus_trap_r;
    logic lsu_e1_stall;
    logic e1_1_held;

    assign lsu_e1_stall = e1_lsu_v && (lsu_out_valid || !dc_req_ready);
    assign e1_1_held    = DUAL_ISSUE && e1_1_v && e1_lsu_v && e1_lsu_paired_l1 && lsu_e1_stall;

    // Branch / Jump unit (driven directly from dedicated e1_br_p FFs).
    logic        br_taken;
    logic [31:0] br_target;
    logic        br_is_cond;
    logic        br_is_call;
    logic        br_is_ret;
    logic        br_is_indir;

    always_comb begin
        logic        false_btb_0;
        logic        false_btb_lsu0;
        logic        false_btb_1;
        logic        false_btb_lsu1;
        logic [31:0] tgt_a;
        logic [31:0] tgt_b;
        logic [31:0] tgt_c;
        logic [31:0] tgt_diff;
        logic        br_tgt_mismatch;

        br_taken    = 1'b0;
        br_is_cond  = 1'b0;
        br_is_indir = 1'b0;
        br_target   = e1_br_p.pc + e1_br_p.imm;

        case (e1_br_p.branch_op)
            BR_BEQ:  begin br_is_cond = 1'b1; br_taken = (e1_br_p.rs1_i == e1_br_p.rs2_i); end
            BR_BNE:  begin br_is_cond = 1'b1; br_taken = (e1_br_p.rs1_i != e1_br_p.rs2_i); end
            BR_BLT:  begin br_is_cond = 1'b1; br_taken = ($signed(e1_br_p.rs1_i) <  $signed(e1_br_p.rs2_i)); end
            BR_BGE:  begin br_is_cond = 1'b1; br_taken = ($signed(e1_br_p.rs1_i) >= $signed(e1_br_p.rs2_i)); end
            BR_BLTU: begin br_is_cond = 1'b1; br_taken = (e1_br_p.rs1_i <  e1_br_p.rs2_i); end
            BR_BGEU: begin br_is_cond = 1'b1; br_taken = (e1_br_p.rs1_i >= e1_br_p.rs2_i); end
            BR_JAL:  begin br_taken = 1'b1; end
            BR_JALR: begin br_taken = 1'b1; br_is_indir = 1'b1; br_target = (e1_br_p.rs1_i + e1_br_p.imm) & 32'hffff_fffe; end
            default: begin end
        endcase

        // Carry-free A + B == C check (with bit 0 masked for JALR) keeps the
        // 32-bit target adder off br_mispredict -> issue -> int_pend.
        tgt_a       = br_is_indir ? e1_br_p.rs1_i : e1_br_p.pc;
        tgt_b       = e1_br_p.imm;
        tgt_c       = e1_br_p.bp.pred_target;
        tgt_diff[0] = br_is_indir ? tgt_c[0] : ((tgt_a[0] ^ tgt_b[0]) != tgt_c[0]);
        tgt_diff[1] = (tgt_a[1] ^ tgt_b[1] ^ tgt_c[1]) != (tgt_a[0] & tgt_b[0]);
        for (int b = 2; b < 32; b++) begin
            logic prev_cout;
            prev_cout   = (tgt_a[b-1] == tgt_b[b-1]) ? tgt_a[b-1] : ~tgt_c[b-1];
            tgt_diff[b] = (tgt_a[b] ^ tgt_b[b] ^ tgt_c[b]) != prev_cout;
        end
        br_tgt_mismatch = |tgt_diff;

        br_is_call = !br_is_cond && (e1_br_p.rd == 5'd1 || e1_br_p.rd == 5'd5);
        br_is_ret  = br_is_indir && (e1_br_p.rs1 == 5'd1 || e1_br_p.rs1 == 5'd5) &&
                     (e1_br_p.rd != e1_br_p.rs1);

        // Catch false-positive BTB hits on non-branch instructions in program order.
        false_btb_0    = e1_0_v && e1_0_p.pred_taken;
        false_btb_lsu0 = e1_lsu_v && !e1_lsu_p.from_l1 && !lsu_e1_stall && e1_lsu_p.pred_taken;
        false_btb_1    = DUAL_ISSUE && e1_1_v && !e1_1_held && e1_1_p.pred_taken;
        false_btb_lsu1 = DUAL_ISSUE && e1_lsu_v && e1_lsu_p.from_l1 && !lsu_e1_stall && e1_lsu_p.pred_taken;

        if (false_btb_0) begin
            br_correct_pc = e1_0_p.next_seq_pc;
            br_mispredict = 1'b1;
        end
        else if (false_btb_lsu0) begin
            br_correct_pc = e1_lsu_p.next_seq_pc;
            br_mispredict = 1'b1;
        end
        else if (false_btb_1) begin
            br_correct_pc = e1_1_p.next_seq_pc;
            br_mispredict = 1'b1;
        end
        else if (false_btb_lsu1) begin
            br_correct_pc = e1_lsu_p.next_seq_pc;
            br_mispredict = 1'b1;
        end
        else begin
            br_correct_pc = br_taken ? br_target : e1_br_p.next_seq_pc;
            br_mispredict = e1_br_v &&
                            ((br_taken != e1_br_p.bp.pred_taken) ||
                             (br_taken && br_tgt_mismatch));
        end

        bpu_upd              = '0;
        bpu_upd.valid        = e1_br_v;
        bpu_upd.pc           = e1_br_p.pc;
        bpu_upd.is_cond      = br_is_cond;
        bpu_upd.is_call      = br_is_call;
        bpu_upd.is_ret       = br_is_ret;
        bpu_upd.is_indir     = br_is_indir;
        bpu_upd.taken        = br_taken;
        bpu_upd.pred_hit     = e1_br_p.bp.pred_hit;
        bpu_upd.pred_taken   = e1_br_p.bp.pred_taken;
        bpu_upd.target       = br_target;
        bpu_upd.next_seq_pc  = e1_br_p.next_seq_pc;
        bpu_upd.mispredict   = br_mispredict;
        bpu_upd.ghr_snapshot = e1_br_p.bp.ghr_snapshot;
        bpu_upd.ras_tos      = e1_br_p.bp.ras_tos;
        bpu_upd.tage_prov    = e1_br_p.bp.tage_prov;
        bpu_upd.pred_ctr     = e1_br_p.bp.pred_ctr;
    end

    // LSU AGU + Alignment Check (driven directly from dedicated e1_lsu_p FFs).
    logic [31:0]        lsu_e1_addr;
    logic               lsu_e1_misalign;
    (* keep = "true" *) logic lsu_e1_trap;
    logic               lsu_e1_uncached_or_atom;
    logic               lsu_e1_squash_l1;

    lsu_op_t            lsu_out_op;
    logic [31:0]        lsu_out_pc;
    logic [31:0]        lsu_out_addr;
    logic [31:0]        lsu_out_raw;
    logic               lsu_out_rd_we;
    logic               lsu_out_rd_fp;
    logic [4:0]         lsu_out_rd;
    logic [31:0]        lsu_out_wdata32;
    logic [SIM_Q_W-1:0] lsu_out_sim_id;

    function automatic logic addr_is_ram(input logic [31:0] a);
        return (a - memory_map_pkg::RAM_BASE) < soc_config_pkg::RAM_BYTES;
    endfunction

    always_comb begin
        // e1_lsu_p.imm is pre-zeroed for LR/SC/AMO so CARRY4 starts directly at FF.
        lsu_e1_addr = e1_lsu_p.rs1_i + e1_lsu_p.imm;

        case (e1_lsu_p.align_sz)
            2'd1: begin
                lsu_e1_misalign = lsu_e1_addr[0];
            end

            2'd2: begin
                lsu_e1_misalign = |lsu_e1_addr[1:0];
            end

            2'd3: begin
                lsu_e1_misalign = |lsu_e1_addr[2:0];
            end

            default: begin
                lsu_e1_misalign = 1'b0;
            end
        endcase

        lsu_e1_trap             = e1_lsu_v && !lsu_e1_stall && !lsu_bus_trap_r && lsu_e1_misalign;
        lsu_e1_uncached_or_atom = e1_lsu_p.is_atom || !addr_is_ram(lsu_e1_addr);
        lsu_e1_squash_l1        = DUAL_ISSUE && e1_lsu_v && e1_lsu_paired_l1 && !lsu_e1_stall &&
                                  !lsu_e1_trap && lsu_e1_uncached_or_atom && e1_1_v;

        // Wait for !lsu_out_valid before sending to dcache (keeps req_ready pure-FF).
        dc_req_valid = e1_lsu_v && !lsu_out_valid && !lsu_bus_trap_r && !lsu_e1_misalign;
        dc_req_op    = e1_lsu_p.lsu_op;
        dc_req_addr  = lsu_e1_addr;
        dc_req_wdata = e1_lsu_p.wdata;
    end

    // Registered uncached/atomic bus access fault (decouples data_cache from trap_take).
    logic        lsu_bus_trap;
    logic [31:0] lsu_bus_trap_cause;
    assign lsu_bus_trap       = lsu_bus_trap_r;
    assign lsu_bus_trap_cause = (is_store_op(lsu_out_op) || is_amo_op(lsu_out_op))
                              ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;

    // -------------------------------------------------------------------------
    // Multi-Cycle Execution Units (Launched directly from IS on issue!)
    // -------------------------------------------------------------------------
    logic             mul_in_v;
    mul_op_t          mul_in_op;
    logic [31:0]      mul_in_a;
    logic [31:0]      mul_in_b;
    logic [TAG_W-1:0] mul_in_tag;
    logic             mul_out_v;
    logic [31:0]      mul_out_res;
    logic [TAG_W-1:0] mul_out_tag;

    phoenix_mul #(.TAG_W(TAG_W), .REG_INPUT(1'b1)) u_mul (
        .clk       (clk),
        .n_rst     (n_rst),
        .flush     (1'b0),
        .valid_in  (mul_in_v),
        .op_in     (mul_in_op),
        .a_in      (mul_in_a),
        .b_in      (mul_in_b),
        .tag_in    (mul_in_tag),
        .valid_out (mul_out_v),
        .result_out(mul_out_res),
        .tag_out   (mul_out_tag)
    );

    logic             div_in_v;
    logic             div_busy;
    logic             div_out_v;
    logic [31:0]      div_out_res;
    logic [TAG_W-1:0] div_out_tag;

    logic             ffast_in_v;
    logic             ffast_out_v;
    logic [63:0]      ffast_out_res;
    logic [4:0]       ffast_out_fl;
    logic [TAG_W-1:0] ffast_out_tag;

    logic             ffma_in_v;
    logic             ffma_out_v;
    logic [63:0]      ffma_out_res;
    logic [4:0]       ffma_out_fl;
    logic [TAG_W-1:0] ffma_out_tag;

    logic             fcvt_in_v;
    logic             fcvt_out_v;
    logic [63:0]      fcvt_out_res;
    logic [4:0]       fcvt_out_fl;
    logic [TAG_W-1:0] fcvt_out_tag;

    logic             fdiv_in_v;
    logic             fdiv_busy;
    logic             fdiv_out_v;
    logic [63:0]      fdiv_out_res;
    logic [4:0]       fdiv_out_fl;
    logic [TAG_W-1:0] fdiv_out_tag;

    // Registered local FPU+DIV input stage (active when SHARED_FPU=0; decouples
    // all local FPU/DIV unpack/compare/DSP paths completely from IS/RF read).
    logic             lfpu_div_v_r;
    logic             lfpu_fast_v_r;
    logic             lfpu_fma_v_r;
    logic             lfpu_cvt_v_r;
    logic             lfpu_fdiv_v_r;
    logic [4:0]       lfpu_op_r;
    logic [2:0]       lfpu_sub_r;
    logic             lfpu_dbl_r;
    logic [2:0]       lfpu_rm_r;
    logic [63:0]      lfpu_a_r;
    logic [63:0]      lfpu_b_r;
    logic [63:0]      lfpu_c_r;
    logic [TAG_W-1:0] lfpu_tag_r;

    // Shared FPU+DIV offload request/response registers (active when SHARED_FPU=1).
    logic             sfpu_req_v_r;
    logic [2:0]       sfpu_req_unit_r;
    logic [4:0]       sfpu_req_op_r;
    logic [2:0]       sfpu_req_sub_r;
    logic             sfpu_req_dbl_r;
    logic [2:0]       sfpu_req_rm_r;
    logic [63:0]      sfpu_req_a_r;
    logic [63:0]      sfpu_req_b_r;
    logic [63:0]      sfpu_req_c_r;
    logic [TAG_W-1:0] sfpu_req_tag_r;

    // Registered pool response decouples fabric FPU pool routing from tile logic;
    // prevent cross-tile register merging so each tile keeps a local copy.
    (* equivalent_register_removal = "no" *) logic             sfpu_resp_v_r;
    (* equivalent_register_removal = "no" *) logic [63:0]      sfpu_resp_data_r;
    (* equivalent_register_removal = "no" *) logic [4:0]       sfpu_resp_fflags_r;
    (* equivalent_register_removal = "no" *) logic [TAG_W-1:0] sfpu_resp_tag_r;

    logic [3:0]       sfpu_inflight_cnt;
    logic [2:0]       sfpu_int_inflight;
    logic             sfpu_launch;
    logic             sfpu_launch_is_fp;
    logic             sfpu_can_accept;
    logic             sfpu_resp_v;
    logic             sfpu_resp_is_fp;

    // Pre-muxed candidate payload for shared FPU (decoupled from issue0/issue1).
    logic [2:0]       sfpu_cand_unit;
    logic [4:0]       sfpu_cand_op;
    logic [2:0]       sfpu_cand_sub;
    logic             sfpu_cand_dbl;
    logic [2:0]       sfpu_cand_rm;
    logic [63:0]      sfpu_cand_a;
    logic [63:0]      sfpu_cand_b;
    logic [63:0]      sfpu_cand_c;
    logic [TAG_W-1:0] sfpu_cand_tag;

    assign sfpu_can_accept = !sfpu_req_v_r && (sfpu_inflight_cnt < 4'd8);
    assign sfpu_resp_v     = SHARED_FPU && sfpu_resp_v_r;
    assign sfpu_resp_is_fp = sfpu_resp_tag_r[TAG_W-1];

    if (!SHARED_FPU) begin : gen_local_fpu
        phoenix_div #(.TAG_W(TAG_W), .RADIX2(DIV_RADIX2)) u_div (
            .clk       (clk),
            .n_rst     (n_rst),
            .flush     (1'b0),
            .valid_in  (lfpu_div_v_r),
            .op_in     (div_op_t'(lfpu_sub_r[1:0])),
            .a_in      (lfpu_a_r[31:0]),
            .b_in      (lfpu_b_r[31:0]),
            .tag_in    (lfpu_tag_r),
            .busy      (div_busy),
            .valid_out (div_out_v),
            .result_out(div_out_res),
            .tag_out   (div_out_tag)
        );

        phoenix_fpu_fast #(.TAG_W(TAG_W)) u_fpu_fast (
            .clk         (clk),
            .n_rst       (n_rst),
            .flush       (1'b0),
            .valid_in    (lfpu_fast_v_r),
            .op_in       (fpu_op_t'(lfpu_op_r)),
            .is_double_in(lfpu_dbl_r),
            .a_in        (lfpu_a_r),
            .b_in        (lfpu_b_r),
            .imm5_in     (lfpu_c_r[4:0]),
            .tag_in      (lfpu_tag_r),
            .valid_out   (ffast_out_v),
            .result_out  (ffast_out_res),
            .fflags_out  (ffast_out_fl),
            .tag_out     (ffast_out_tag)
        );

        phoenix_fpu_fma #(.TAG_W(TAG_W)) u_fpu_fma (
            .clk         (clk),
            .n_rst       (n_rst),
            .flush       (1'b0),
            .valid_in    (lfpu_fma_v_r),
            .op_in       (fpu_op_t'(lfpu_op_r)),
            .is_double_in(lfpu_dbl_r),
            .rm_in       (lfpu_rm_r),
            .a_in        (lfpu_a_r),
            .b_in        (lfpu_b_r),
            .c_in        (lfpu_c_r),
            .tag_in      (lfpu_tag_r),
            .valid_out   (ffma_out_v),
            .result_out  (ffma_out_res),
            .fflags_out  (ffma_out_fl),
            .tag_out     (ffma_out_tag)
        );

        phoenix_fpu_cvt #(.TAG_W(TAG_W)) u_fpu_cvt (
            .clk         (clk),
            .n_rst       (n_rst),
            .flush       (1'b0),
            .valid_in    (lfpu_cvt_v_r),
            .op_in       (fpu_op_t'(lfpu_op_r)),
            .sub_in      (fpu_sub_t'(lfpu_sub_r)),
            .is_double_in(lfpu_dbl_r),
            .rm_in       (lfpu_rm_r),
            .a_in        (lfpu_a_r),
            .tag_in      (lfpu_tag_r),
            .valid_out   (fcvt_out_v),
            .result_out  (fcvt_out_res),
            .fflags_out  (fcvt_out_fl),
            .tag_out     (fcvt_out_tag)
        );

        phoenix_fpu_divsqrt #(.TAG_W(TAG_W)) u_fpu_divsqrt (
            .clk         (clk),
            .n_rst       (n_rst),
            .flush       (1'b0),
            .valid_in    (lfpu_fdiv_v_r),
            .is_sqrt_in  (fpu_sub_t'(lfpu_sub_r) == FPU_SUB_FSQRT),
            .is_double_in(lfpu_dbl_r),
            .rm_in       (lfpu_rm_r),
            .a_in        (lfpu_a_r),
            .b_in        (lfpu_b_r),
            .tag_in      (lfpu_tag_r),
            .busy        (fdiv_busy),
            .valid_out   (fdiv_out_v),
            .result_out  (fdiv_out_res),
            .fflags_out  (fdiv_out_fl),
            .tag_out     (fdiv_out_tag)
        );

        assign fpu_req_valid = 1'b0;
        assign fpu_req_unit  = 3'd0;
        assign fpu_req_op    = 5'd0;
        assign fpu_req_sub   = 3'd0;
        assign fpu_req_dbl   = 1'b0;
        assign fpu_req_rm    = 3'd0;
        assign fpu_req_a     = 64'd0;
        assign fpu_req_b     = 64'd0;
        assign fpu_req_c     = 64'd0;
        assign fpu_req_tag   = 11'd0;
    end
    else begin : gen_shared_fpu
        assign div_busy      = 1'b0;
        assign div_out_v     = 1'b0;
        assign div_out_res   = 32'd0;
        assign div_out_tag   = '0;
        assign ffast_out_v   = 1'b0;
        assign ffast_out_res = 64'd0;
        assign ffast_out_fl  = 5'd0;
        assign ffast_out_tag = '0;
        assign ffma_out_v    = 1'b0;
        assign ffma_out_res  = 64'd0;
        assign ffma_out_fl   = 5'd0;
        assign ffma_out_tag  = '0;
        assign fcvt_out_v    = 1'b0;
        assign fcvt_out_res  = 64'd0;
        assign fcvt_out_fl   = 5'd0;
        assign fcvt_out_tag  = '0;
        assign fdiv_busy     = 1'b0;
        assign fdiv_out_v    = 1'b0;
        assign fdiv_out_res  = 64'd0;
        assign fdiv_out_fl   = 5'd0;
        assign fdiv_out_tag  = '0;

        assign fpu_req_valid = sfpu_req_v_r;
        assign fpu_req_unit  = sfpu_req_unit_r;
        assign fpu_req_op    = sfpu_req_op_r;
        assign fpu_req_sub   = sfpu_req_sub_r;
        assign fpu_req_dbl   = sfpu_req_dbl_r;
        assign fpu_req_rm    = sfpu_req_rm_r;
        assign fpu_req_a     = sfpu_req_a_r;
        assign fpu_req_b     = sfpu_req_b_r;
        assign fpu_req_c     = sfpu_req_c_r;
        assign fpu_req_tag   = sfpu_req_tag_r;
    end

    // =========================================================================
    // Writeback Scheduling, Holding Buffers, and RF Write Port Assignment
    // =========================================================================
    logic             div_hold_v;
    logic [31:0]      div_hold_res;
    logic [TAG_W-1:0] div_hold_tag;

    logic             fdiv_hold_v;
    logic [63:0]      fdiv_hold_res;
    logic [4:0]       fdiv_hold_fl;
    logic [TAG_W-1:0] fdiv_hold_tag;

    logic             ffast_hold_v;
    logic [63:0]      ffast_hold_res;
    logic [TAG_W-1:0] ffast_hold_tag;

    logic [10:0] fp_wb_sched;
    logic [5:0]  int_p2_sched;
    logic [31:0] int_pend;
    logic [31:0] fp_pend;
    logic [3:0]  fpu_inflight_cnt;

    logic        lsu_wb_v_r;
    logic        lsu_wb_fp_r;
    logic [4:0]  lsu_wb_rd_r;
    logic [63:0] lsu_wb_data_r;

    logic all_inflight_empty;
    assign all_inflight_empty = !e1_0_v && !e1_1_v && !e1_br_v && !e1_lsu_v &&
                                !e2_0_valid && !e2_1_valid &&
                                !lsu_out_valid && !lsu_bus_trap_r && !lsu_wb_v_r &&
                                !div_busy && !div_hold_v &&
                                !fdiv_busy && !fdiv_hold_v &&
                                !lfpu_div_v_r && !lfpu_fast_v_r && !lfpu_fma_v_r &&
                                !lfpu_cvt_v_r && !lfpu_fdiv_v_r &&
                                !sfpu_req_v_r && (sfpu_inflight_cnt == 4'd0) &&
                                !ffast_hold_v && !sfpu_resp_v &&
                                (retire_inc_r == 2'd0) && (int_p2_sched == 6'd0) &&
                                (int_pend == 32'd0) && (fp_pend == 32'd0) &&
                                (fpu_inflight_cnt == 4'd0) &&
                                !mul_out_v && !ffast_out_v && !ffma_out_v && !fcvt_out_v &&
                                !div_out_v && !fdiv_out_v;

    logic        csr_wb_en;
    logic [4:0]  csr_wb_rd;
    logic [31:0] csr_wb_val;

    logic lsu_wb_int_v;
    logic lsu_wb_fp_v;
    logic ffast_is_fp;
    logic fcvt_is_fp;
    logic p1_take_sfpu;
    logic p1_take_mul;
    logic p1_take_fcvt;
    logic p1_take_ffast;
    logic p2_take_lsu;
    logic p2_take_div;
    logic p2_take_div_hold;
    logic fp1_take_sfpu;
    logic fp1_take_ffast_hold;
    logic fp1_take_fma;
    logic fp1_take_cvt;
    logic fp1_take_fast;
    logic fp1_take_div;
    logic fp1_take_div_hold;

    assign ffast_is_fp = ffast_out_tag[TAG_W-1];
    assign fcvt_is_fp  = fcvt_out_tag[TAG_W-1];

    assign lsu_wb_int_v = lsu_out_valid && dc_resp_valid && !dc_resp_error && lsu_out_rd_we && !lsu_out_rd_fp;
    assign lsu_wb_fp_v  = lsu_out_valid && dc_resp_valid && !dc_resp_error && lsu_out_rd_we && lsu_out_rd_fp;

    assign p1_take_sfpu  = sfpu_resp_v && !sfpu_resp_is_fp;
    assign p1_take_mul   = !p1_take_sfpu && mul_out_v;
    assign p1_take_fcvt  = !p1_take_sfpu && fcvt_out_v && !fcvt_is_fp;
    assign p1_take_ffast = !p1_take_sfpu && ffast_out_v && !ffast_is_fp;

    assign p2_take_lsu      = lsu_wb_v_r && !lsu_wb_fp_r;
    assign p2_take_div_hold = !p2_take_lsu && div_hold_v;
    assign p2_take_div      = !p2_take_lsu && !div_hold_v && div_out_v;

    assign fp1_take_sfpu       = sfpu_resp_v && sfpu_resp_is_fp;
    assign fp1_take_ffast_hold = !fp1_take_sfpu && ffast_hold_v;
    assign fp1_take_fma        = !fp1_take_sfpu && !fp1_take_ffast_hold && ffma_out_v;
    assign fp1_take_cvt        = !fp1_take_sfpu && !fp1_take_ffast_hold && !fp1_take_fma && fcvt_out_v && fcvt_is_fp;
    assign fp1_take_fast       = !fp1_take_sfpu && !fp1_take_ffast_hold && !fp1_take_fma && !fp1_take_cvt && ffast_out_v && ffast_is_fp;
    assign fp1_take_div_hold   = !fp1_take_sfpu && !fp1_take_ffast_hold && !fp1_take_fma && !fp1_take_cvt && !fp1_take_fast && fdiv_hold_v;
    assign fp1_take_div        = !fp1_take_sfpu && !fp1_take_ffast_hold && !fp1_take_fma && !fp1_take_cvt && !fp1_take_fast && !fdiv_hold_v && fdiv_out_v;

    always_comb begin
        int_wen   = 3'b000;
        int_waddr = '0;
        int_wdata = '0;

        if (e2_0_valid && e2_0_rd_we && e2_0_rd != 5'd0) begin
            int_wen[0]   = 1'b1;
            int_waddr[0] = e2_0_rd;
            int_wdata[0] = e2_0_val;
        end

        if (p1_take_sfpu && sfpu_resp_tag_r[9:5] != 5'd0) begin
            int_wen[1]   = 1'b1;
            int_waddr[1] = sfpu_resp_tag_r[9:5];
            int_wdata[1] = sfpu_resp_data_r[31:0];
        end
        else if (e2_1_valid && e2_1_rd_we && e2_1_rd != 5'd0) begin
            int_wen[1]   = 1'b1;
            int_waddr[1] = e2_1_rd;
            int_wdata[1] = e2_1_val;
        end
        else if (p1_take_mul && mul_out_tag[9:5] != 5'd0) begin
            int_wen[1]   = 1'b1;
            int_waddr[1] = mul_out_tag[9:5];
            int_wdata[1] = mul_out_res;
        end
        else if (p1_take_fcvt && fcvt_out_tag[9:5] != 5'd0) begin
            int_wen[1]   = 1'b1;
            int_waddr[1] = fcvt_out_tag[9:5];
            int_wdata[1] = fcvt_out_res[31:0];
        end
        else if (p1_take_ffast && ffast_out_tag[9:5] != 5'd0) begin
            int_wen[1]   = 1'b1;
            int_waddr[1] = ffast_out_tag[9:5];
            int_wdata[1] = ffast_out_res[31:0];
        end

        if (p2_take_lsu && lsu_wb_rd_r != 5'd0) begin
            int_wen[2]   = 1'b1;
            int_waddr[2] = lsu_wb_rd_r;
            int_wdata[2] = lsu_wb_data_r[31:0];
        end
        else if (p2_take_div_hold && div_hold_tag[9:5] != 5'd0) begin
            int_wen[2]   = 1'b1;
            int_waddr[2] = div_hold_tag[9:5];
            int_wdata[2] = div_hold_res;
        end
        else if (p2_take_div && div_out_tag[9:5] != 5'd0) begin
            int_wen[2]   = 1'b1;
            int_waddr[2] = div_out_tag[9:5];
            int_wdata[2] = div_out_res;
        end

        fp_wen   = 2'b00;
        fp_waddr = '0;
        fp_wdata = '0;

        if (lsu_wb_v_r && lsu_wb_fp_r) begin
            fp_wen[0]   = 1'b1;
            fp_waddr[0] = lsu_wb_rd_r;
            fp_wdata[0] = lsu_wb_data_r;
        end

        if (fp1_take_sfpu) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = sfpu_resp_tag_r[9:5];
            fp_wdata[1] = sfpu_resp_data_r;
        end
        else if (fp1_take_ffast_hold) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = ffast_hold_tag[9:5];
            fp_wdata[1] = ffast_hold_res;
        end
        else if (fp1_take_fma) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = ffma_out_tag[9:5];
            fp_wdata[1] = ffma_out_res;
        end
        else if (fp1_take_cvt) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = fcvt_out_tag[9:5];
            fp_wdata[1] = fcvt_out_res;
        end
        else if (fp1_take_fast) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = ffast_out_tag[9:5];
            fp_wdata[1] = ffast_out_res;
        end
        else if (fp1_take_div_hold) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = fdiv_hold_tag[9:5];
            fp_wdata[1] = fdiv_hold_res;
        end
        else if (fp1_take_div) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = fdiv_out_tag[9:5];
            fp_wdata[1] = fdiv_out_res;
        end
    end

    always_comb begin
        fpu_fflags_or = 5'd0;
        fpu_fflags_we = 1'b0;
        if (ffast_out_v) begin fpu_fflags_or |= ffast_out_fl;       fpu_fflags_we = 1'b1; end
        if (ffma_out_v)  begin fpu_fflags_or |= ffma_out_fl;        fpu_fflags_we = 1'b1; end
        if (fcvt_out_v)  begin fpu_fflags_or |= fcvt_out_fl;        fpu_fflags_we = 1'b1; end
        if (fdiv_out_v)  begin fpu_fflags_or |= fdiv_out_fl;        fpu_fflags_we = 1'b1; end
        if (sfpu_resp_v) begin fpu_fflags_or |= sfpu_resp_fflags_r; fpu_fflags_we = 1'b1; end
        fpu_dirty_set = fp_wen[0] || fp_wen[1] || (fpu_fflags_we && (fpu_fflags_or != 5'd0));
    end

    // =========================================================================
    // IS Stage: Register Read, Live Bypass (from E1 + WB), Scoreboard & Issue
    // =========================================================================
    is_slot_t s0;
    is_slot_t s1;

    always_comb begin
        s0       = is_q[0];
        s0.valid = (is_count != '0);
        if (DUAL_ISSUE) begin
            s1       = is_q[1];
            s1.valid = (is_count >= (IS_W+1)'(2));
        end
        else begin
            s1 = '0;
        end
    end

    logic s1_uses_2fp;
    assign s1_uses_2fp = s1.op.use_rs1 && s1.op.rs1_fp && s1.op.use_rs2 && s1.op.rs2_fp;

    assign int_raddr[0] = s0.op.rs1;
    assign int_raddr[1] = s0.op.rs2;
    assign fp_raddr[0]  = s0.op.rs1;
    assign fp_raddr[1]  = s0.op.rs2;
    assign fp_raddr[2]  = DUAL_ISSUE ? (s0.op.use_rs3 ? s0.op.rs3 : s1.op.rs1) : s0.op.rs3;

    // E1 bypass detection for 1-cycle ALU and JAL/JALR link results.
    // Pre-muxes pure-FF JAL/JALR link vs RF so alu0_res/alu1_res only pass
    // through a single LUT5 per bit.
    logic        e1_0_fwd_v;
    logic        e1_1_fwd_v;
    logic [4:0]  e1_0_fwd_rd;
    logic [4:0]  e1_1_fwd_rd;

    assign e1_0_fwd_v  = (e1_0_v && e1_0_p.rd_write && (e1_0_p.rd != 5'd0)) ||
                         (e1_br_v && !e1_br_p.from_l1 && e1_br_p.rd_write && (e1_br_p.rd != 5'd0));
    assign e1_0_fwd_rd = e1_0_v ? e1_0_p.rd : e1_br_p.rd;

    assign e1_1_fwd_v  = DUAL_ISSUE &&
                         ((e1_1_v && e1_1_p.rd_write && (e1_1_p.rd != 5'd0)) ||
                          (e1_br_v && e1_br_p.from_l1 && e1_br_p.rd_write && (e1_br_p.rd != 5'd0)));
    assign e1_1_fwd_rd = e1_1_v ? e1_1_p.rd : e1_br_p.rd;

    function automatic logic [31:0] bypass_int(input logic [4:0] r, input logic [31:0] rf_v);
        logic        hit_1;
        logic        hit_0;
        logic        sel_alu1;
        logic        sel_alu0;
        logic [31:0] base_val;

        hit_1    = e1_1_fwd_v && (e1_1_fwd_rd == r);
        hit_0    = e1_0_fwd_v && (e1_0_fwd_rd == r);
        sel_alu1 = hit_1 && e1_1_v;
        sel_alu0 = !hit_1 && hit_0 && e1_0_v;
        base_val = (hit_1 || hit_0) ? e1_br_p.next_seq_pc : rf_v;
        return sel_alu1 ? alu1_res : (sel_alu0 ? alu0_res : base_val);
    endfunction

    logic [31:0] s0_rs1_i;
    logic [31:0] s0_rs2_i;
    logic [31:0] s1_rs1_i;
    logic [31:0] s1_rs2_i;
    logic [63:0] s0_rs1_f;
    logic [63:0] s0_rs2_f;
    logic [63:0] s0_rs3_f;
    logic [63:0] s1_rs1_f;
    logic [63:0] s1_rs2_f;

    assign s0_rs1_i = bypass_int(s0.op.rs1, int_rdata[0]);
    assign s0_rs2_i = bypass_int(s0.op.rs2, int_rdata[1]);
    assign s0_rs1_f = fp_rdata[0];
    assign s0_rs2_f = fp_rdata[1];
    assign s0_rs3_f = fp_rdata[2];

    if (DUAL_ISSUE) begin : gen_rf_lane1
        assign int_raddr[2] = s1.op.rs1;
        assign int_raddr[3] = s1.op.rs2;
        assign fp_raddr[3]  = s1.op.rs2_fp ? s1.op.rs2 : s1.op.rs1;
        assign s1_rs1_i     = bypass_int(s1.op.rs1, int_rdata[2]);
        assign s1_rs2_i     = bypass_int(s1.op.rs2, int_rdata[3]);
        assign s1_rs1_f     = s0.op.use_rs3 ? fp_rdata[3] : fp_rdata[2];
        assign s1_rs2_f     = fp_rdata[3];
    end
    else begin : gen_no_rf_lane1
        assign s1_rs1_i = 32'd0;
        assign s1_rs2_i = 32'd0;
        assign s1_rs1_f = 64'd0;
        assign s1_rs2_f = 64'd0;
    end

    // Scoreboard register readiness: read pure-FF int_pend/fp_pend in parallel
    // with 5-bit compares against LSU/MUL/local-FP writebacks (keeps full wakeup
    // IPC without putting a 32-bit cleared vector ahead of the 32:1 mux).
    function automatic logic op_regs_ready(
        input decoded_op_t op,
        input logic [31:0] ipend,
        input logic [31:0] fpend,
        input logic        lsu_i_v,
        input logic        lsu_f_v,
        input logic [4:0]  lsu_rd,
        input logic        mul_i_v,
        input logic [4:0]  mul_rd,
        input logic        fp1_f_v,
        input logic [4:0]  fp1_rd
    );
        logic r1_busy;
        logic r2_busy;
        logic r3_busy;
        logic rd_busy;
        r1_busy = op.use_rs1 && (op.rs1_fp
            ? (fpend[op.rs1] && !(lsu_f_v && (lsu_rd == op.rs1)) && !(fp1_f_v && (fp1_rd == op.rs1)))
            : (ipend[op.rs1] && !(lsu_i_v && (lsu_rd == op.rs1)) && !(mul_i_v && (mul_rd == op.rs1))));
        r2_busy = op.use_rs2 && (op.rs2_fp
            ? (fpend[op.rs2] && !(lsu_f_v && (lsu_rd == op.rs2)) && !(fp1_f_v && (fp1_rd == op.rs2)))
            : (ipend[op.rs2] && !(lsu_i_v && (lsu_rd == op.rs2)) && !(mul_i_v && (mul_rd == op.rs2))));
        r3_busy = op.use_rs3 && (fpend[op.rs3] && !(lsu_f_v && (lsu_rd == op.rs3)) && !(fp1_f_v && (fp1_rd == op.rs3)));
        rd_busy = op.rd_write && (op.rd_fp
            ? (fpend[op.rd]  && !(lsu_f_v && (lsu_rd == op.rd))  && !(fp1_f_v && (fp1_rd == op.rd)))
            : (ipend[op.rd]  && !(lsu_i_v && (lsu_rd == op.rd))  && !(mul_i_v && (mul_rd == op.rd))));
        return !(r1_busy || r2_busy || r3_busy || rd_busy);
    endfunction

    function automatic logic op_unit_ready(
        input decoded_op_t op,
        input logic        is_lane1,
        input logic        lsu_busy_in,
        input logic        div_busy_in,
        input logic        fdiv_busy_in,
        input logic [10:0] fp_sched,
        input logic [5:0]  int_sched,
        input logic        sfpu_ok_in,
        input logic        sfpu_int_idle,
        input logic        int_p1_idle
    );
        case (op.fu)
            FU_ALU:      return is_lane1 ? !(op.rd_write && (int_sched[1] || !sfpu_int_idle)) : 1'b1;
            FU_BRANCH:   return 1'b1;
            FU_LSU:      return !lsu_busy_in;
            FU_MUL:      return !int_sched[2] && (!SHARED_FPU || sfpu_int_idle);
            FU_DIV:      return SHARED_FPU ? (sfpu_ok_in && int_p1_idle) : !div_busy_in;
            FU_FPU_FAST: return SHARED_FPU
                              ? (sfpu_ok_in && (op.rd_fp || int_p1_idle))
                              : (op.rd_fp ? !fp_sched[1] : !int_sched[1]);
            FU_FPU_CVT:  return SHARED_FPU
                              ? (sfpu_ok_in && (op.rd_fp || int_p1_idle))
                              : (op.rd_fp ? !fp_sched[5] : !int_sched[5]);
            FU_FPU_FMA:  return SHARED_FPU ? sfpu_ok_in : !fp_sched[10];
            FU_FPU_DIV:  return SHARED_FPU ? sfpu_ok_in : !fdiv_busy_in;
            default:     return 1'b0;
        endcase
    endfunction

    logic lsu_blocking_stall;
    assign lsu_blocking_stall = lsu_e1_stall || lsu_bus_trap_r ||
                                (e1_lsu_v && lsu_e1_uncached_or_atom) ||
                                (lsu_out_valid && lsu_out_blocking);

    logic        issue0;
    logic        issue1;
    logic        retire_serial0;
    logic        csr_flush_fe;
    logic        fencei_fire;
    logic        dc_clean_req_next;
    logic        dc_clean_req_r;
    logic        take_irq_now;
    logic        take_wfi_sleep;
    logic        wake_from_wfi;
    logic        halt_on_wfi;
    logic [31:0] s0_next_seq_pc;
    logic [31:0] s1_next_seq_pc;
    logic        lsu_busy_for_is;
    logic        s0_is_sfpu;
    logic        s1_is_sfpu;
    logic        s0_is_mc;
    logic        s1_is_mc;
    logic        mc_btb_flush;
    logic [31:0] mc_btb_pc;
    logic        mc_btb_flush_r;
    logic [31:0] mc_btb_pc_r;

    assign s0_next_seq_pc  = s0.pc + (s0.op.is_compressed ? 32'd2 : 32'd4);
    assign s1_next_seq_pc  = s1.pc + (s1.op.is_compressed ? 32'd2 : 32'd4);
    // Pure-FF LSU occupancy: a second load enters e1_lsu while the first is in DC_LOAD_CHK.
    assign lsu_busy_for_is = e1_lsu_v;

    assign s0_is_sfpu = (s0.op.fu == FU_DIV || s0.op.fu == FU_FPU_FAST || s0.op.fu == FU_FPU_FMA ||
                         s0.op.fu == FU_FPU_CVT || s0.op.fu == FU_FPU_DIV);
    assign s1_is_sfpu = (s1.op.fu == FU_DIV || s1.op.fu == FU_FPU_FAST || s1.op.fu == FU_FPU_FMA ||
                         s1.op.fu == FU_FPU_CVT || s1.op.fu == FU_FPU_DIV);
    assign s0_is_mc   = (s0.op.fu == FU_MUL) || s0_is_sfpu;
    assign s1_is_mc   = (s1.op.fu == FU_MUL) || s1_is_sfpu;

    logic [SIM_Q_W-1:0] sim_head;
    logic [SIM_Q_W-1:0] sim_tail;
    logic [SIM_Q_W:0]   sim_count;
    logic               sim_q_full_1;
    logic               sim_q_full_2;
`ifndef SYNTHESIS
    assign sim_q_full_1 = (sim_count >= (SIM_Q_W+1)'(SIM_Q_N - 1));
    assign sim_q_full_2 = (sim_count >= (SIM_Q_W+1)'(SIM_Q_N - 2));
`else
    assign sim_q_full_1 = 1'b0;
    assign sim_q_full_2 = 1'b0;
`endif

    // Registered clean_req keeps phoenix_dcache.req_ready strictly pure-FF.
    assign dc_clean_req_next = s0.valid && !halted_r && !wfi_sleeping && !irq_pending &&
                               !s0.fetch_fault && !s0.op.illegal && s0.op.serializing &&
                               (s0.op.fu == FU_LSU) && (s0.op.lsu_op == LSU_FENCE) &&
                               (s0.op.imm[7:6] != 2'b00 || s0.op.imm[3:2] != 2'b00) &&
                               all_inflight_empty && dc_sb_empty && !dc_clean_done;
    assign dc_clean_req      = dc_clean_req_r;

    assign fencei_fire = s0.valid && !halted_r && !wfi_sleeping && !irq_pending &&
                         !s0.fetch_fault && !s0.op.illegal && s0.op.serializing &&
                         (s0.op.fu == FU_LSU) && (s0.op.lsu_op == LSU_FENCE_I) &&
                         all_inflight_empty && dc_sb_empty;

    // Precompute Lane 0 and Lane 1 issue eligibility in parallel so issue1
    // adds only one final AND level beyond issue0.
    logic lsu_wb_i_v;
    logic lsu_wb_f_v;
    logic mul_wb_i_v;
    logic [4:0] mul_wb_i_rd;
    logic fp1_loc_f_v;
    logic [4:0] fp1_loc_f_rd;
    (* keep = "true" *) logic l0_cand_ok;
    (* keep = "true" *) logic l1_static_ok;
    (* keep = "true" *) logic l1_dyn_ok;
    (* keep = "true" *) logic l1_cand_ok;

    assign lsu_wb_i_v   = lsu_wb_v_r && !lsu_wb_fp_r;
    assign lsu_wb_f_v   = lsu_wb_v_r && lsu_wb_fp_r;
    assign mul_wb_i_v   = p1_take_mul;
    assign mul_wb_i_rd  = mul_out_tag[9:5];
    assign fp1_loc_f_v  = !SHARED_FPU && (fp1_take_fma || fp1_take_cvt || fp1_take_fast);
    assign fp1_loc_f_rd = fp1_take_fma ? ffma_out_tag[9:5]
                        : (fp1_take_cvt ? fcvt_out_tag[9:5] : ffast_out_tag[9:5]);

    always_comb begin
        logic raw_01;
        logic waw_01;
        logic l0_writes;
        logic struct_clash;
        logic fp_rport_clash;
        logic s0_sfpu_int;
        logic s1_sfpu_int;
        logic div_busy_eff;
        logic fdiv_busy_eff;
        logic int_p1_idle_eff;

        raw_01          = 1'b0;
        waw_01          = 1'b0;
        l0_writes       = 1'b0;
        struct_clash    = 1'b0;
        fp_rport_clash  = 1'b0;
        s0_sfpu_int     = 1'b0;
        s1_sfpu_int     = 1'b0;
        div_busy_eff    = div_busy || lfpu_div_v_r || div_hold_v;
        fdiv_busy_eff   = fdiv_busy || lfpu_fdiv_v_r || fdiv_hold_v;
        int_p1_idle_eff = (int_p2_sched == 6'd0) && !mul_out_v && !ffast_out_v;

        l0_cand_ok = op_regs_ready(s0.op, int_pend, fp_pend, lsu_wb_i_v, lsu_wb_f_v, lsu_wb_rd_r,
                                   mul_wb_i_v, mul_wb_i_rd, fp1_loc_f_v, fp1_loc_f_rd) &&
                     op_unit_ready(s0.op, 1'b0, lsu_busy_for_is, div_busy_eff,
                                   fdiv_busy_eff, fp_wb_sched, int_p2_sched,
                                   sfpu_can_accept, (sfpu_int_inflight == 3'd0), int_p1_idle_eff);
        if (s0.op.fu == FU_LSU && (s0.op.is_amo || s0.op.lsu_op == LSU_LR_W || s0.op.lsu_op == LSU_SC_W)) begin
            if (lsu_out_valid) begin
                l0_cand_ok = 1'b0;
            end
        end

        l1_static_ok = 1'b0;
        l1_dyn_ok    = 1'b0;
        if (DUAL_ISSUE && s1.valid && !s1.fetch_fault && !s1.op.illegal && !s1.op.serializing && !sim_q_full_2 &&
            !(s0_is_mc && s0.bp.pred_taken) &&
            s0.op.fu != FU_BRANCH &&
            !(s0.op.fu == FU_LSU && (s0.op.is_amo || s0.op.lsu_op == LSU_LR_W || s0.op.lsu_op == LSU_SC_W)) &&
            !(s1.op.fu == FU_LSU && (s1.op.is_amo || s1.op.lsu_op == LSU_LR_W || s1.op.lsu_op == LSU_SC_W))) begin
            l0_writes = s0.op.rd_write && (s0.op.rd_fp || s0.op.rd != 5'd0);
            raw_01    = l0_writes && (
                (s1.op.use_rs1 && (s1.op.rs1_fp == s0.op.rd_fp) && (s1.op.rs1 == s0.op.rd)) ||
                (s1.op.use_rs2 && (s1.op.rs2_fp == s0.op.rd_fp) && (s1.op.rs2 == s0.op.rd)) ||
                (s1.op.use_rs3 && s0.op.rd_fp && (s1.op.rs3 == s0.op.rd))
            );
            waw_01         = l0_writes && s1.op.rd_write && (s1.op.rd_fp == s0.op.rd_fp) && (s1.op.rd == s0.op.rd);
            fp_rport_clash = (s0.op.use_rs3 && s1_uses_2fp) || s1.op.use_rs3;

            struct_clash = 1'b0;
            if (s0.op.fu == FU_LSU && s1.op.fu != FU_ALU) struct_clash = 1'b1;
            if (s1.op.fu == FU_LSU && s0.op.fu == FU_LSU) struct_clash = 1'b1;
            if (s1.op.fu == FU_MUL && s0.op.fu == FU_MUL) struct_clash = 1'b1;
            if (s0_is_sfpu && s1_is_sfpu)                 struct_clash = 1'b1;

            if (SHARED_FPU) begin
                s0_sfpu_int = s0_is_sfpu && !s0.op.rd_fp;
                s1_sfpu_int = s1_is_sfpu && !s1.op.rd_fp;
                if (s0_sfpu_int && ((s1.op.fu == FU_ALU && s1.op.rd_write) || s1.op.fu == FU_MUL)) struct_clash = 1'b1;
                if (s1_sfpu_int && (s0.op.fu == FU_MUL)) struct_clash = 1'b1;
            end
            else begin
                // Local FPU_FAST (int dest) and Lane 1 ALU/BR both write int port 1 at L=2.
                if (s0.op.fu == FU_FPU_FAST && !s0.op.rd_fp &&
                    (s1.op.fu == FU_ALU || s1.op.fu == FU_BRANCH) && s1.op.rd_write) begin
                    struct_clash = 1'b1;
                end
            end

            l1_static_ok = !raw_01 && !waw_01 && !fp_rport_clash && !struct_clash;
        end

        l1_dyn_ok  = op_regs_ready(s1.op, int_pend, fp_pend, lsu_wb_i_v, lsu_wb_f_v, lsu_wb_rd_r,
                                   mul_wb_i_v, mul_wb_i_rd, fp1_loc_f_v, fp1_loc_f_rd) &&
                     op_unit_ready(s1.op, 1'b1, lsu_busy_for_is, div_busy_eff,
                                   fdiv_busy_eff, fp_wb_sched, int_p2_sched,
                                   sfpu_can_accept, (sfpu_int_inflight == 3'd0), int_p1_idle_eff);
        l1_cand_ok = l1_static_ok && l1_dyn_ok;
    end

    always_comb begin
        issue0         = 1'b0;
        issue1         = 1'b0;
        retire_serial0 = 1'b0;
        csr_req_valid  = 1'b0;
        csr_addr       = s0.op.csr_addr;
        csr_op         = s0.op.sys_op;
        csr_src_val    = s0.op.use_imm ? s0.op.imm : int_rdata[0];
        csr_rs1_idx    = s0.op.rs1;
        csr_wb_en      = 1'b0;
        csr_wb_rd      = s0.op.rd;
        csr_wb_val     = csr_rdata;
        csr_flush_fe   = 1'b0;

        trap_take      = 1'b0;
        trap_pc        = 32'd0;
        trap_cause     = 32'd0;
        trap_tval      = 32'd0;
        trap_raw_instr = 32'd0;
        mret_take      = 1'b0;
        dc_clear_res   = 1'b0;

        take_irq_now   = 1'b0;
        take_wfi_sleep = 1'b0;
        wake_from_wfi  = 1'b0;
        halt_on_wfi    = 1'b0;

        if (lsu_bus_trap) begin
            trap_take      = 1'b1;
            trap_pc        = lsu_out_pc;
            trap_cause     = lsu_bus_trap_cause;
            trap_tval      = lsu_out_addr;
            trap_raw_instr = lsu_out_raw;
            dc_clear_res   = 1'b1;
        end
        else if (lsu_e1_trap) begin
            trap_take      = 1'b1;
            trap_pc        = e1_lsu_p.pc;
            trap_cause     = e1_lsu_p.trap_cause;
            trap_tval      = lsu_e1_addr;
            trap_raw_instr = e1_lsu_p.raw_instr;
            dc_clear_res   = 1'b1;
        end
        else if (wfi_sleeping) begin
            if (!halted_r) begin
                if (wfi_wake) begin
                    wake_from_wfi = 1'b1;
                end
                else if (finish_on_wfi && all_inflight_empty && (mie_val == 32'd0)) begin
                    halt_on_wfi = 1'b1;
                end
            end
        end
        else if (irq_pending && !halted_r) begin
            if (all_inflight_empty && s0.valid) begin
                take_irq_now   = 1'b1;
                trap_take      = 1'b1;
                trap_pc        = s0.pc;
                trap_cause     = irq_cause;
                trap_tval      = 32'd0;
                trap_raw_instr = 32'd0;
                dc_clear_res   = 1'b1;
            end
        end
        else if (s0.valid && !halted_r && !sim_q_full_1 && (s0.fetch_fault || s0.op.illegal || s0.op.serializing)) begin
            if (all_inflight_empty) begin
                if (s0.fetch_fault || s0.op.illegal) begin
                    trap_take      = 1'b1;
                    trap_pc        = s0.pc;
                    trap_cause     = s0.fetch_fault ? INSTRUCTION_ACCESS_FAULT : ILLEGAL_INSTRUCTION;
                    trap_tval      = s0.fetch_fault ? s0.fault_addr : s0.op.raw_instr;
                    trap_raw_instr = s0.fetch_fault ? 32'd0 : s0.op.raw_instr;
                    dc_clear_res   = 1'b1;
                end
                else if (s0.op.fu == FU_CSR_SYS && s0.op.sys_op == SYS_PAUSE) begin
                    retire_serial0 = 1'b1;
                    csr_flush_fe   = s0.bp.pred_taken;
                end
                else if (s0.op.fu == FU_LSU && s0.op.lsu_op == LSU_FENCE) begin
                    if (dc_sb_empty) begin
                        if (s0.op.imm[7:6] != 2'b00 || s0.op.imm[3:2] != 2'b00) begin
                            if (dc_clean_done) begin
                                retire_serial0 = 1'b1;
                                csr_flush_fe   = s0.bp.pred_taken;
                            end
                        end
                        else begin
                            retire_serial0 = 1'b1;
                            csr_flush_fe   = s0.bp.pred_taken;
                        end
                    end
                end
                else if (s0.op.fu == FU_LSU && s0.op.lsu_op == LSU_FENCE_I) begin
                    if (dc_sb_empty) begin
                        retire_serial0 = 1'b1;
                    end
                end
                else if (s0.op.fu == FU_CSR_SYS) begin
                    case (s0.op.sys_op)
                        SYS_ECALL: begin
                            trap_take      = 1'b1;
                            trap_pc        = s0.pc;
                            trap_cause     = ENVIRONMENT_CALL;
                            trap_tval      = 32'd0;
                            trap_raw_instr = s0.op.raw_instr;
                            dc_clear_res   = 1'b1;
                        end

                        SYS_EBREAK: begin
                            trap_take      = 1'b1;
                            trap_pc        = s0.pc;
                            trap_cause     = BREAKPOINT;
                            trap_tval      = s0.pc;
                            trap_raw_instr = s0.op.raw_instr;
                            dc_clear_res   = 1'b1;
                        end

                        SYS_MRET: begin
                            mret_take      = 1'b1;
                            dc_clear_res   = 1'b1;
                            retire_serial0 = 1'b1;
                        end

                        SYS_WFI: begin
                            if (wfi_wake) begin
                                retire_serial0 = 1'b1;
                            end
                            else begin
                                take_wfi_sleep = 1'b1;
                            end
                        end

                        default: begin
                            csr_req_valid  = 1'b1;
                            csr_wb_en      = s0.op.rd_write;
                            retire_serial0 = 1'b1;
                            if (s0.bp.pred_taken ||
                                (csr_write_en &&
                                 (s0.op.csr_addr == PCSR_MSTATUS || s0.op.csr_addr == PCSR_FRM ||
                                  s0.op.csr_addr == PCSR_FCSR))) begin
                                csr_flush_fe = 1'b1;
                            end
                        end
                    endcase
                end
            end
        end
        else if (mc_btb_flush_r) begin
            // Registered false-BTB-hit flush on a multi-cycle op; hold issue for 1 cycle.
        end
        else if (s0.valid && !halted_r && !br_mispredict && !lsu_blocking_stall && !sim_q_full_1) begin
            issue0 = l0_cand_ok;
            issue1 = l0_cand_ok && l1_cand_ok;
        end
    end

    assign mc_btb_flush = (issue0 && s0_is_mc && s0.bp.pred_taken) ||
                          (DUAL_ISSUE && issue1 && s1_is_mc && s1.bp.pred_taken);
    assign mc_btb_pc    = (s0_is_mc && s0.bp.pred_taken) ? s0_next_seq_pc : s1_next_seq_pc;

    // Pre-mux candidate payloads for E1 lanes, MUL, and Shared FPU without issue0/issue1.
    logic [SIM_Q_W-1:0] sim_id_0;
    logic [SIM_Q_W-1:0] sim_id_1;
    assign sim_id_0 = sim_tail;
    assign sim_id_1 = sim_tail + SIM_Q_W'(1);

    e1_alu_t e1_0_cand;
    e1_alu_t e1_1_cand;
    e1_br_t  e1_br_cand;
    e1_lsu_t e1_lsu_cand;

    always_comb begin
        logic        br_use_l0;
        is_slot_t    br_s;
        logic        lsu_use_l0;
        is_slot_t    lsu_s;
        logic        lsu_atom;
        logic [31:0] lsu_rs1;
        logic [31:0] lsu_rs2_i;
        logic [63:0] lsu_rs2_f;
        logic        sfpu_use_l0;
        is_slot_t    sfpu_s;
        logic [31:0] sfpu_rs1_i;
        logic [31:0] sfpu_rs2_i;
        logic [63:0] sfpu_rs1_f;
        logic [63:0] sfpu_rs2_f;
        logic [63:0] sfpu_rs3_f;
        logic [SIM_Q_W-1:0] sfpu_sid;

        // ALU0 candidate (Lane 0)
        e1_0_cand.pc          = s0.pc;
        e1_0_cand.next_seq_pc = s0_next_seq_pc;
        e1_0_cand.alu_op      = s0.op.alu_op;
        e1_0_cand.use_imm     = s0.op.use_imm;
        e1_0_cand.imm         = s0.op.imm;
        e1_0_cand.rd_write    = s0.op.rd_write && !s0.op.rd_fp;
        e1_0_cand.rd          = s0.op.rd;
        e1_0_cand.pred_taken  = s0.bp.pred_taken;
        e1_0_cand.rs1_i       = s0_rs1_i;
        e1_0_cand.rs2_i       = s0_rs2_i;
        e1_0_cand.sim_id      = sim_id_0;

        // ALU1 candidate (Lane 1)
        e1_1_cand.pc          = s1.pc;
        e1_1_cand.next_seq_pc = s1_next_seq_pc;
        e1_1_cand.alu_op      = s1.op.alu_op;
        e1_1_cand.use_imm     = s1.op.use_imm;
        e1_1_cand.imm         = s1.op.imm;
        e1_1_cand.rd_write    = s1.op.rd_write && !s1.op.rd_fp;
        e1_1_cand.rd          = s1.op.rd;
        e1_1_cand.pred_taken  = s1.bp.pred_taken;
        e1_1_cand.rs1_i       = s1_rs1_i;
        e1_1_cand.rs2_i       = s1_rs2_i;
        e1_1_cand.sim_id      = sim_id_1;

        // Branch candidate (Lane 0 or Lane 1)
        br_use_l0               = !DUAL_ISSUE || (s0.op.fu == FU_BRANCH);
        br_s                    = br_use_l0 ? s0 : s1;
        e1_br_cand.from_l1      = !br_use_l0;
        e1_br_cand.pc           = br_s.pc;
        e1_br_cand.next_seq_pc  = br_use_l0 ? s0_next_seq_pc : s1_next_seq_pc;
        e1_br_cand.branch_op    = br_s.op.branch_op;
        e1_br_cand.imm          = br_s.op.imm;
        e1_br_cand.rs1          = br_s.op.rs1;
        e1_br_cand.rd           = br_s.op.rd;
        e1_br_cand.rd_write     = br_s.op.rd_write && !br_s.op.rd_fp;
        e1_br_cand.rs1_i        = br_use_l0 ? s0_rs1_i : s1_rs1_i;
        e1_br_cand.rs2_i        = br_use_l0 ? s0_rs2_i : s1_rs2_i;
        e1_br_cand.bp           = br_s.bp;
        e1_br_cand.sim_id       = br_use_l0 ? sim_id_0 : sim_id_1;

        // LSU candidate (Lane 0 or Lane 1)
        lsu_use_l0              = !DUAL_ISSUE || (s0.op.fu == FU_LSU);
        lsu_s                   = lsu_use_l0 ? s0 : s1;
        lsu_rs1                 = lsu_use_l0 ? s0_rs1_i : s1_rs1_i;
        lsu_rs2_i               = lsu_use_l0 ? s0_rs2_i : s1_rs2_i;
        lsu_rs2_f               = lsu_use_l0 ? s0_rs2_f : s1_rs2_f;
        lsu_atom                = lsu_s.op.is_amo || (lsu_s.op.lsu_op == LSU_LR_W) || (lsu_s.op.lsu_op == LSU_SC_W);
        e1_lsu_cand.from_l1     = !lsu_use_l0;
        e1_lsu_cand.is_atom     = lsu_atom;
        e1_lsu_cand.lsu_op      = lsu_s.op.lsu_op;
        e1_lsu_cand.pc          = lsu_s.pc;
        e1_lsu_cand.next_seq_pc = lsu_use_l0 ? s0_next_seq_pc : s1_next_seq_pc;
        e1_lsu_cand.imm         = lsu_atom ? 32'd0 : lsu_s.op.imm;
        e1_lsu_cand.rs1_i       = lsu_rs1;
        e1_lsu_cand.wdata       = (lsu_s.op.lsu_op == LSU_FSW || lsu_s.op.lsu_op == LSU_FSD)
                                ? lsu_rs2_f : {32'd0, lsu_rs2_i};
        e1_lsu_cand.raw_instr   = lsu_s.op.raw_instr;
        e1_lsu_cand.trap_cause  = (lsu_s.op.is_store || lsu_s.op.is_amo)
                                ? STORE_MISALIGNED : LOAD_MISALIGNED;
        e1_lsu_cand.rd_write    = lsu_s.op.rd_write;
        e1_lsu_cand.rd_fp       = lsu_s.op.rd_fp;
        e1_lsu_cand.rd          = lsu_s.op.rd;
        e1_lsu_cand.pred_taken  = lsu_s.bp.pred_taken;
        e1_lsu_cand.sim_id      = lsu_use_l0 ? sim_id_0 : sim_id_1;
        case (lsu_s.op.lsu_op)
            LSU_LH, LSU_LHU, LSU_SH: begin
                e1_lsu_cand.align_sz = 2'd1;
            end

            LSU_LW, LSU_FLW, LSU_SW, LSU_FSW, LSU_LR_W, LSU_SC_W,
            LSU_AMOSWAP, LSU_AMOADD, LSU_AMOXOR, LSU_AMOAND, LSU_AMOOR,
            LSU_AMOMIN, LSU_AMOMAX, LSU_AMOMINU, LSU_AMOMAXU: begin
                e1_lsu_cand.align_sz = 2'd2;
            end

            LSU_FLD, LSU_FSD: begin
                e1_lsu_cand.align_sz = 2'd3;
            end

            default: begin
                e1_lsu_cand.align_sz = 2'd0;
            end
        endcase

        // Shared FPU candidate (Lane 0 or Lane 1, independent of issue0/issue1)
        sfpu_use_l0 = !DUAL_ISSUE || s0_is_sfpu;
        sfpu_s      = sfpu_use_l0 ? s0 : s1;
        sfpu_rs1_i  = sfpu_use_l0 ? s0_rs1_i : s1_rs1_i;
        sfpu_rs2_i  = sfpu_use_l0 ? s0_rs2_i : s1_rs2_i;
        sfpu_rs1_f  = sfpu_use_l0 ? s0_rs1_f : s1_rs1_f;
        sfpu_rs2_f  = sfpu_use_l0 ? s0_rs2_f : s1_rs2_f;
        sfpu_rs3_f  = sfpu_use_l0 ? s0_rs3_f : 64'd0;
        sfpu_sid    = sfpu_use_l0 ? sim_id_0 : sim_id_1;

        case (sfpu_s.op.fu)
            FU_FPU_FMA:  sfpu_cand_unit = 3'd0;
            FU_FPU_CVT:  sfpu_cand_unit = 3'd1;
            FU_FPU_DIV:  sfpu_cand_unit = 3'd2;
            FU_FPU_FAST: sfpu_cand_unit = 3'd3;
            default:     sfpu_cand_unit = 3'd4;
        endcase
        sfpu_cand_op  = (sfpu_s.op.fu == FU_FPU_FMA || sfpu_s.op.fu == FU_FPU_CVT || sfpu_s.op.fu == FU_FPU_FAST)
                      ? sfpu_s.op.fpu_op : FPU_FROUND;
        sfpu_cand_sub = (sfpu_s.op.fu == FU_FPU_CVT) ? sfpu_s.op.fpu_sub
                      : ((sfpu_s.op.fu == FU_FPU_DIV) ? ((sfpu_s.op.fpu_sub == FPU_SUB_FSQRT) ? FPU_SUB_FSQRT : FPU_SUB_FDIV)
                                                      : {1'b0, sfpu_s.op.div_op});
        sfpu_cand_dbl = sfpu_s.op.fpu_double;
        sfpu_cand_rm  = sfpu_s.op.fpu_rm;
        sfpu_cand_a   = sfpu_s.op.rs1_fp ? sfpu_rs1_f : {32'd0, sfpu_rs1_i};
        sfpu_cand_b   = sfpu_s.op.rs2_fp ? sfpu_rs2_f : {32'd0, sfpu_rs2_i};
        sfpu_cand_c   = (sfpu_s.op.fu == FU_FPU_FMA) ? sfpu_rs3_f : {59'd0, sfpu_s.op.rs1};
        sfpu_cand_tag = {(sfpu_s.op.fu == FU_DIV) ? 1'b0 : sfpu_s.op.rd_fp, sfpu_s.op.rd, sfpu_sid};
    end

    // Launch enables for MUL, Shared FPU, and local multi-cycle units.
    assign sfpu_launch       = SHARED_FPU && ((issue0 && s0_is_sfpu) || (DUAL_ISSUE && issue1 && s1_is_sfpu));
    assign sfpu_launch_is_fp = sfpu_cand_tag[TAG_W-1];

    always_comb begin
        logic mul_use_l0;

        mul_use_l0  = !DUAL_ISSUE || (s0.op.fu == FU_MUL);

        mul_in_v    = (issue0 && s0.op.fu == FU_MUL) || (DUAL_ISSUE && issue1 && s1.op.fu == FU_MUL);
        mul_in_op   = mul_use_l0 ? s0.op.mul_op : s1.op.mul_op;
        mul_in_a    = mul_use_l0 ? s0_rs1_i     : s1_rs1_i;
        mul_in_b    = mul_use_l0 ? s0_rs2_i     : s1_rs2_i;
        mul_in_tag  = {1'b0, mul_use_l0 ? s0.op.rd : s1.op.rd, mul_use_l0 ? sim_id_0 : sim_id_1};

        div_in_v    = !SHARED_FPU && ((issue0 && s0.op.fu == FU_DIV)      || (DUAL_ISSUE && issue1 && s1.op.fu == FU_DIV));
        ffast_in_v  = !SHARED_FPU && ((issue0 && s0.op.fu == FU_FPU_FAST) || (DUAL_ISSUE && issue1 && s1.op.fu == FU_FPU_FAST));
        ffma_in_v   = !SHARED_FPU && ((issue0 && s0.op.fu == FU_FPU_FMA)  || (DUAL_ISSUE && issue1 && s1.op.fu == FU_FPU_FMA));
        fcvt_in_v   = !SHARED_FPU && ((issue0 && s0.op.fu == FU_FPU_CVT)  || (DUAL_ISSUE && issue1 && s1.op.fu == FU_FPU_CVT));
        fdiv_in_v   = !SHARED_FPU && ((issue0 && s0.op.fu == FU_FPU_DIV)  || (DUAL_ISSUE && issue1 && s1.op.fu == FU_FPU_DIV));
    end

    // Compute vectored IRQ target purely from CSR FFs so synchronous exceptions
    // (including lsu_e1_trap) bypass the mtvec adder completely.
    logic [31:0] exc_vector_pc;
    logic [31:0] irq_vector_pc;
    logic [31:0] trap_vector_pc;
    logic [31:0] non_trap_redir_pc;
    logic        non_trap_flush;

    assign exc_vector_pc  = {mtvec_val[31:2], 2'b00};
    assign irq_vector_pc  = (mtvec_val[1:0] == 2'b01)
                          ? ({mtvec_val[31:2], 2'b00} + {24'd0, irq_cause[5:0], 2'b00})
                          : {mtvec_val[31:2], 2'b00};
    assign trap_vector_pc = take_irq_now ? irq_vector_pc : exc_vector_pc;

    assign ic_invalidate = fencei_fire;

    always_comb begin
        non_trap_flush    = 1'b0;
        non_trap_redir_pc = 32'd0;

        if (lsu_e1_squash_l1) begin
            non_trap_flush    = 1'b1;
            non_trap_redir_pc = e1_1_p.pc;
        end
        else if (br_mispredict) begin
            non_trap_flush    = 1'b1;
            non_trap_redir_pc = br_correct_pc;
        end
        else if (mret_take) begin
            non_trap_flush    = 1'b1;
            non_trap_redir_pc = mepc_val;
        end
        else if (fencei_fire || csr_flush_fe) begin
            non_trap_flush    = 1'b1;
            non_trap_redir_pc = s0_next_seq_pc;
        end
        else if (mc_btb_flush_r) begin
            non_trap_flush    = 1'b1;
            non_trap_redir_pc = mc_btb_pc_r;
        end
        else if (wake_from_wfi) begin
            non_trap_flush    = 1'b1;
            non_trap_redir_pc = wfi_next_pc;
        end
        else if (take_wfi_sleep) begin
            non_trap_flush    = 1'b1;
            non_trap_redir_pc = s0_next_seq_pc;
        end

        frontend_flush = trap_take || non_trap_flush;
        redirect_pc    = trap_take ? trap_vector_pc : non_trap_redir_pc;
    end

    logic [1:0] is_consume;
    assign is_consume = (issue0 && issue1) ? 2'd2 : ((issue0 || retire_serial0) ? 2'd1 : 2'd0);

    // Speculative consume count for shift-down is_q[0..3] payload only.
    // Excludes br_mispredict, lsu_e1_trap, and lsu_bus_trap (all assert
    // frontend_flush and clear is_count <= 0, making is_q payload don't-care).
    (* keep = "true" *) logic [1:0] is_consume_spec;

    always_comb begin
        logic serial_path;
        logic spec_serial_retire;
        logic spec_issue0;
        logic spec_issue1;

        serial_path        = s0.fetch_fault || s0.op.illegal || s0.op.serializing;
        spec_serial_retire = !wfi_sleeping && !irq_pending && !halted_r && s0.valid &&
                             !sim_q_full_1 && serial_path && all_inflight_empty &&
                             !s0.fetch_fault && !s0.op.illegal && (
                                 (s0.op.fu == FU_CSR_SYS && (s0.op.sys_op != SYS_WFI || wfi_wake)) ||
                                 (s0.op.fu == FU_LSU && s0.op.lsu_op == LSU_FENCE && dc_sb_empty &&
                                  ((s0.op.imm[7:6] == 2'b00 && s0.op.imm[3:2] == 2'b00) || dc_clean_done))
                             );
        spec_issue0        = !wfi_sleeping && !irq_pending && !halted_r && !mc_btb_flush_r &&
                             !lsu_blocking_stall && !sim_q_full_1 && s0.valid && !serial_path &&
                             l0_cand_ok;
        spec_issue1        = spec_issue0 && l1_cand_ok;
        is_consume_spec    = (spec_issue0 && spec_issue1) ? 2'd2
                           : ((spec_issue0 || spec_serial_retire) ? 2'd1 : 2'd0);
    end

    // Architectural minstret count (non-trapping instructions committed this cycle).
    always_comb begin
        logic [1:0] rc;
        rc = 2'd0;
        if (retire_serial0 || wake_from_wfi || halt_on_wfi) begin
            rc = rc + 2'd1;
        end
        else begin
            if (issue0 && s0.op.fu != FU_LSU) begin
                rc = rc + 2'd1;
            end
            if (issue1 && s1.op.fu != FU_LSU && s0.op.fu != FU_LSU) begin
                rc = rc + 2'd1;
            end
        end
        if (lsu_out_valid && dc_resp_valid && !dc_resp_error) begin
            rc = rc + 2'd1;
        end
        if (DUAL_ISSUE && e1_1_v && e1_lsu_v && e1_lsu_paired_l1 &&
            !lsu_e1_trap && !lsu_e1_stall && !lsu_e1_squash_l1) begin
            rc = rc + 2'd1;
        end
        retire_inc = rc;
    end

    // Precompute taken vs not-taken FQ pointer/count sums so TAGE pred_taken
    // (f2_use_tk_cnt) only drives a single 2:1 mux instead of re-entering the adder.
    (* keep = "true" *) logic [FQ_W-1:0] fq_tail_nt;
    (* keep = "true" *) logic [FQ_W-1:0] fq_tail_tk;
    (* keep = "true" *) logic [FQ_W:0]   fq_count_nt;
    (* keep = "true" *) logic [FQ_W:0]   fq_count_tk;

    assign fq_tail_nt  = fq_tail  + FQ_W'(f2_push_valid ? f2_push_cnt_nt : 3'd0);
    assign fq_tail_tk  = fq_tail  + FQ_W'(f2_push_valid ? f2_push_cnt_tk : 3'd0);
    assign fq_count_nt = fq_count + (FQ_W+1)'(f2_push_valid ? f2_push_cnt_nt : 3'd0) - (FQ_W+1)'(fq_pop_cnt);
    assign fq_count_tk = fq_count + (FQ_W+1)'(f2_push_valid ? f2_push_cnt_tk : 3'd0) - (FQ_W+1)'(fq_pop_cnt);

    // =========================================================================
    // Main Resettable Control Sequential Update
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fetch_pc          <= RESET_PC;
            f2_pending        <= 1'b0;
            f2_pc             <= RESET_PC;
            f2_discard        <= 1'b0;
            f2_bp_latched     <= 1'b0;
            f2_straddle_pend  <= 1'b0;
            fq_head           <= '0;
            fq_tail           <= '0;
            fq_count          <= '0;
            dec_q_v           <= 2'b00;
            is_count          <= '0;
            e1_0_v            <= 1'b0;
            e1_1_v            <= 1'b0;
            e1_br_v           <= 1'b0;
            e1_lsu_v          <= 1'b0;
            e1_lsu_paired_l1  <= 1'b0;
            e2_0_valid        <= 1'b0;
            e2_0_rd_we        <= 1'b0;
            e2_1_valid        <= 1'b0;
            e2_1_rd_we        <= 1'b0;
            lsu_out_valid     <= 1'b0;
            lsu_out_blocking  <= 1'b0;
            lsu_bus_trap_r    <= 1'b0;
            lsu_wb_v_r        <= 1'b0;
            div_hold_v        <= 1'b0;
            fdiv_hold_v       <= 1'b0;
            ffast_hold_v      <= 1'b0;
            lfpu_div_v_r      <= 1'b0;
            lfpu_fast_v_r     <= 1'b0;
            lfpu_fma_v_r      <= 1'b0;
            lfpu_cvt_v_r      <= 1'b0;
            lfpu_fdiv_v_r     <= 1'b0;
            sfpu_req_v_r      <= 1'b0;
            sfpu_resp_v_r     <= 1'b0;
            sfpu_inflight_cnt <= 4'd0;
            sfpu_int_inflight <= 3'd0;
            fp_wb_sched       <= 11'd0;
            int_p2_sched      <= 6'd0;
            retire_inc_r      <= 2'd0;
            int_pend          <= 32'd0;
            fp_pend           <= 32'd0;
            fpu_inflight_cnt  <= 4'd0;
            dc_clean_req_r    <= 1'b0;
            mc_btb_flush_r    <= 1'b0;
            wfi_sleeping      <= 1'b0;
            halted_r          <= 1'b0;
        end
        else begin
            retire_inc_r   <= (csr_write_en && (csr_addr == PCSR_MINSTRET || csr_addr == PCSR_MINSTRETH))
                            ? 2'd0 : retire_inc;
            dc_clean_req_r <= dc_clean_req_next;
            mc_btb_flush_r <= mc_btb_flush;

            // WFI / Halt State
            if (take_wfi_sleep) begin
                wfi_sleeping <= 1'b1;
            end
            else if (wake_from_wfi) begin
                wfi_sleeping <= 1'b0;
            end
            if (halt_on_wfi) begin
                halted_r <= 1'b1;
            end

            // Frontend Control: F1, F2, FQ pointers, dec_q_v, is_q pointers
            if (frontend_flush) begin
                fetch_pc         <= redirect_pc;
                fq_head          <= '0;
                fq_tail          <= '0;
                fq_count         <= '0;
                dec_q_v          <= 2'b00;
                is_count         <= '0;
                f2_straddle_pend <= 1'b0;
                f2_bp_latched    <= 1'b0;
                if (f2_pending && !ic_resp_valid) begin
                    f2_discard <= 1'b1;
                end
                else begin
                    f2_pending <= 1'b0;
                    f2_discard <= 1'b0;
                end
            end
            else begin
                fq_tail  <= f2_use_tk_cnt ? fq_tail_tk  : fq_tail_nt;
                fq_head  <= fq_head + FQ_W'(fq_pop_cnt);
                fq_count <= f2_use_tk_cnt ? fq_count_tk : fq_count_nt;

                if (f2_pending && ic_resp_valid) begin
                    f2_bp_latched <= 1'b0;
                    if (f2_bpu_redirect) begin
                        fetch_pc         <= f2_bpu_redir_pc;
                        f2_straddle_pend <= 1'b0;
                        if (f1_can_fetch) begin
                            f2_pending <= 1'b1;
                            f2_discard <= 1'b1;
                        end
                        else begin
                            f2_pending <= 1'b0;
                            f2_discard <= 1'b0;
                        end
                    end
                    else if (f2_enter_straddle) begin
                        f2_discard       <= 1'b0;
                        f2_straddle_pend <= 1'b1;
                        if (f1_can_fetch) begin
                            f2_pending <= 1'b1;
                            f2_pc      <= fetch_pc;
                            fetch_pc   <= {fetch_pc[31:3] + 29'd1, 3'b000};
                        end
                        else begin
                            f2_pending <= 1'b0;
                        end
                    end
                    else if (f1_can_fetch) begin
                        f2_discard <= 1'b0;
                        f2_pending <= 1'b1;
                        f2_pc      <= fetch_pc;
                        fetch_pc   <= {fetch_pc[31:3] + 29'd1, 3'b000};
                    end
                    else begin
                        f2_discard <= 1'b0;
                        f2_pending <= 1'b0;
                    end
                end
                else if (f2_pending && !ic_resp_valid) begin
                    if (!f2_bp_latched) begin
                        f2_bp_latched <= 1'b1;
                    end
                end
                else if (f1_can_fetch) begin
                    f2_pending    <= 1'b1;
                    f2_pc         <= fetch_pc;
                    f2_discard    <= 1'b0;
                    f2_bp_latched <= 1'b0;
                    fetch_pc      <= {fetch_pc[31:3] + 29'd1, 3'b000};
                end

                dec_q_v  <= d1_next_v;
                is_count <= is_count + (IS_W+1)'(d2_push_cnt) - (IS_W+1)'(is_consume);
            end

            // Dedicated E1 Valid Bits
            if (lsu_e1_trap || lsu_bus_trap) begin
                e1_0_v           <= 1'b0;
                e1_1_v           <= 1'b0;
                e1_br_v          <= 1'b0;
                e1_lsu_v         <= 1'b0;
                e1_lsu_paired_l1 <= 1'b0;
            end
            else if (lsu_e1_stall) begin
                e1_0_v           <= 1'b0;
                e1_br_v          <= 1'b0;
                e1_1_v           <= e1_1_held;
                e1_lsu_v         <= 1'b1;
                e1_lsu_paired_l1 <= e1_lsu_paired_l1;
            end
            else begin
                e1_0_v           <= issue0 && (s0.op.fu == FU_ALU);
                e1_1_v           <= DUAL_ISSUE && issue1 && (s1.op.fu == FU_ALU);
                e1_br_v          <= (issue0 && (s0.op.fu == FU_BRANCH)) ||
                                    (DUAL_ISSUE && issue1 && (s1.op.fu == FU_BRANCH));
                e1_lsu_v         <= (issue0 && (s0.op.fu == FU_LSU)) ||
                                    (DUAL_ISSUE && issue1 && (s1.op.fu == FU_LSU));
                e1_lsu_paired_l1 <= DUAL_ISSUE && issue0 && (s0.op.fu == FU_LSU) && issue1;
            end

            // E2 Valid / Write-Enable Bits
            if (csr_wb_en) begin
                e2_0_valid <= 1'b1;
                e2_0_rd_we <= (csr_wb_rd != 5'd0);
            end
            else if (e1_0_v && !lsu_bus_trap) begin
                e2_0_valid <= 1'b1;
                e2_0_rd_we <= e1_0_p.rd_write;
            end
            else if (e1_br_v && !e1_br_p.from_l1 && !lsu_bus_trap) begin
                e2_0_valid <= 1'b1;
                e2_0_rd_we <= e1_br_p.rd_write;
            end
            else begin
                e2_0_valid <= 1'b0;
                e2_0_rd_we <= 1'b0;
            end

            if (DUAL_ISSUE && e1_1_v && !e1_1_held && !lsu_e1_trap && !lsu_e1_squash_l1 && !lsu_bus_trap) begin
                e2_1_valid <= 1'b1;
                e2_1_rd_we <= e1_1_p.rd_write;
            end
            else if (DUAL_ISSUE && e1_br_v && e1_br_p.from_l1 && !lsu_bus_trap) begin
                e2_1_valid <= 1'b1;
                e2_1_rd_we <= e1_br_p.rd_write;
            end
            else begin
                e2_1_valid <= 1'b0;
                e2_1_rd_we <= 1'b0;
            end

            if (lsu_bus_trap_r) begin
                lsu_bus_trap_r <= 1'b0;
            end
            else if (lsu_out_valid && dc_resp_valid && dc_resp_error) begin
                lsu_bus_trap_r <= 1'b1;
            end

            // Outstanding LSU Control
            if (dc_req_valid && dc_req_ready) begin
                lsu_out_valid    <= 1'b1;
                lsu_out_blocking <= lsu_e1_uncached_or_atom;
            end
            else if (lsu_out_valid && dc_resp_valid) begin
                lsu_out_valid <= 1'b0;
            end

            // Holding Buffer Control
            if (div_out_v && !p2_take_div) begin
                div_hold_v <= 1'b1;
            end
            else if (p2_take_div_hold) begin
                div_hold_v <= 1'b0;
            end

            if (fdiv_out_v && !fp1_take_div) begin
                fdiv_hold_v <= 1'b1;
            end
            else if (fp1_take_div_hold) begin
                fdiv_hold_v <= 1'b0;
            end

            if (SHARED_FPU) begin
                ffast_hold_v  <= 1'b0;
                sfpu_resp_v_r <= fpu_resp_valid;

                if (sfpu_launch) begin
                    sfpu_req_v_r <= 1'b1;
                end
                else if (sfpu_req_v_r && fpu_req_ready) begin
                    sfpu_req_v_r <= 1'b0;
                end

                sfpu_inflight_cnt <= sfpu_inflight_cnt + 4'(sfpu_launch) - 4'(sfpu_resp_v);
                sfpu_int_inflight <= sfpu_int_inflight
                                   + 3'(sfpu_launch && !sfpu_launch_is_fp)
                                   - 3'(sfpu_resp_v && !sfpu_resp_is_fp);
            end
            else begin
                lfpu_div_v_r  <= div_in_v;
                lfpu_fast_v_r <= ffast_in_v;
                lfpu_fma_v_r  <= ffma_in_v;
                lfpu_cvt_v_r  <= fcvt_in_v;
                lfpu_fdiv_v_r <= fdiv_in_v;
            end

            // Writeback Schedule Shift Registers & Scoreboard Pending Bits
            begin
                logic [10:0] n_fp_sched;
                logic [5:0]  n_ip2_sched;
                logic [31:0] n_ipend;
                logic [31:0] n_fpend;
                logic [3:0]  fpu_add;
                logic [3:0]  fpu_sub;

                n_fp_sched  = {1'b0, fp_wb_sched[10:1]};
                n_ip2_sched = {1'b0, int_p2_sched[5:1]};

                if (!SHARED_FPU && ffma_in_v)                        n_fp_sched[9]  = 1'b1;
                if (!SHARED_FPU && fcvt_in_v && sfpu_cand_tag[10])   n_fp_sched[4]  = 1'b1;
                if (!SHARED_FPU && ffast_in_v && sfpu_cand_tag[10])  n_fp_sched[0]  = 1'b1;

                if (mul_in_v)                                        n_ip2_sched[1] = 1'b1;
                if (!SHARED_FPU && fcvt_in_v && !sfpu_cand_tag[10])  n_ip2_sched[4] = 1'b1;
                if (!SHARED_FPU && ffast_in_v && !sfpu_cand_tag[10]) n_ip2_sched[0] = 1'b1;
                if (issue1 && (s1.op.fu == FU_ALU || s1.op.fu == FU_BRANCH) && s1.op.rd_write) begin
                    n_ip2_sched[0] = 1'b1;
                end

                fp_wb_sched  <= n_fp_sched;
                int_p2_sched <= n_ip2_sched;

                lsu_wb_v_r <= (lsu_wb_int_v || lsu_wb_fp_v);

                n_ipend = int_pend;
                n_fpend = fp_pend;
                if (p1_take_sfpu)  n_ipend[sfpu_resp_tag_r[9:5]] = 1'b0;
                if (p1_take_mul)   n_ipend[mul_out_tag[9:5]]     = 1'b0;
                if (p1_take_fcvt)  n_ipend[fcvt_out_tag[9:5]]    = 1'b0;
                if (p1_take_ffast) n_ipend[ffast_out_tag[9:5]]   = 1'b0;
                if (int_wen[2])    n_ipend[int_waddr[2]]         = 1'b0;
                if (fp_wen[0])     n_fpend[fp_waddr[0]]          = 1'b0;
                if (fp_wen[1])     n_fpend[fp_waddr[1]]          = 1'b0;

                if (lsu_e1_trap && e1_lsu_p.rd_write) begin
                    if (e1_lsu_p.rd_fp) n_fpend[e1_lsu_p.rd] = 1'b0;
                    else                n_ipend[e1_lsu_p.rd] = 1'b0;
                end
                if (lsu_bus_trap && lsu_out_rd_we) begin
                    if (lsu_out_rd_fp) n_fpend[lsu_out_rd] = 1'b0;
                    else               n_ipend[lsu_out_rd] = 1'b0;
                end

                if (issue0 && s0.op.rd_write && (s0.op.fu != FU_ALU && s0.op.fu != FU_BRANCH)) begin
                    if (s0.op.rd_fp) n_fpend[s0.op.rd] = 1'b1;
                    else             n_ipend[s0.op.rd] = 1'b1;
                end
                if (issue1 && s1.op.rd_write && (s1.op.fu != FU_ALU && s1.op.fu != FU_BRANCH)) begin
                    if (s1.op.rd_fp) n_fpend[s1.op.rd] = 1'b1;
                    else             n_ipend[s1.op.rd] = 1'b1;
                end
                n_ipend[0] = 1'b0;
                int_pend  <= n_ipend;
                fp_pend   <= n_fpend;

                if (SHARED_FPU) begin
                    fpu_add = 4'(sfpu_launch);
                    fpu_sub = 4'(sfpu_resp_v);
                end
                else begin
                    fpu_add = 4'(lfpu_fast_v_r || lfpu_fma_v_r || lfpu_cvt_v_r || lfpu_fdiv_v_r);
                    fpu_sub = 4'(ffast_out_v) + 4'(ffma_out_v) + 4'(fcvt_out_v) + 4'(fdiv_out_v);
                end
                fpu_inflight_cnt <= fpu_inflight_cnt + fpu_add - fpu_sub;
            end
        end
    end

    // =========================================================================
    // Non-Reset Payload Registers (zero async reset fanout, minimal CE muxing)
    // =========================================================================
    always_ff @(posedge clk) begin
        // Fetch Queue storage: always write all 4 slots (fq_count <= 11 guarantees
        // >= 5 free slots, removing f2_push_cnt and frontend_flush from fq FFs).
        if (f2_push_valid) begin
            for (int i = 0; i < 4; i++) begin
                fq[fq_tail + FQ_W'(i)] <= f2_push_items[i];
            end
        end

        // Latch BPU prediction on I$ stall outside frontend_flush (f2_bp_latched
        // clears on flush, keeping is_head/trap_take off f2_bp_info_r CE).
        if (f2_pending && !ic_resp_valid && !f2_bp_latched) begin
            f2_bp_hit_r    <= bpu_pred_hit;
            f2_bp_taken_r  <= bpu_pred_taken;
            f2_bp_hw_r     <= bpu_pred_hw;
            f2_bp_target_r <= bpu_pred_target;
            f2_bp_info_r   <= bpu_pred_info;
        end

        if (f2_enter_straddle) begin
            f2_straddle_tgt <= f2_use_bp_target;
        end

        mc_btb_pc_r <= mc_btb_pc;

        // D1 -> D2 dec_q payload
        if (d1_can_pull) begin
            dec_q[0] <= d1_out0;
            if (DUAL_ISSUE) begin
                dec_q[1] <= d1_out1;
            end
        end

        // Shift-down issue buffer: is_q[0] is always s0 and is_q[1] is always s1,
        // eliminating the 4:1 is_head read mux ahead of u_int_rf/u_fp_rf/u_csr.
        // Precompute per-slot write enables and next values for c=0/1/2 from FF
        // counts so is_consume_spec only selects a single final mux/CE level.
        for (int k = 0; k < IS_DEPTH; k++) begin
            logic     en_c0, en_c1, en_c2;
            is_slot_t d_c0,  d_c1,  d_c2;

            en_c0 = 1'b0;
            d_c0  = d2_slot0;
            if (d2_push_cnt != 2'd0 && (IS_W+1)'(k) == is_count) begin
                en_c0 = 1'b1;
                d_c0  = d2_slot0;
            end
            else if (DUAL_ISSUE && d2_push_cnt == 2'd2 && (IS_W+1)'(k) == (is_count + (IS_W+1)'(1))) begin
                en_c0 = 1'b1;
                d_c0  = d2_slot1;
            end

            en_c1 = 1'b0;
            d_c1  = ((k + 1) < IS_DEPTH) ? is_q[k + 1] : d2_slot0;
            if (((k + 1) < IS_DEPTH) && ((IS_W+1)'(k + 1) < is_count)) begin
                en_c1 = 1'b1;
                d_c1  = is_q[k + 1];
            end
            else if (d2_push_cnt != 2'd0 && (IS_W+1)'(k + 1) == is_count) begin
                en_c1 = 1'b1;
                d_c1  = d2_slot0;
            end
            else if (DUAL_ISSUE && d2_push_cnt == 2'd2 && (IS_W+1)'(k) == is_count) begin
                en_c1 = 1'b1;
                d_c1  = d2_slot1;
            end

            en_c2 = 1'b0;
            d_c2  = ((k + 2) < IS_DEPTH) ? is_q[k + 2] : d2_slot0;
            if (DUAL_ISSUE) begin
                if (((k + 2) < IS_DEPTH) && ((IS_W+1)'(k + 2) < is_count)) begin
                    en_c2 = 1'b1;
                    d_c2  = is_q[k + 2];
                end
                else if (d2_push_cnt != 2'd0 && (IS_W+1)'(k + 2) == is_count) begin
                    en_c2 = 1'b1;
                    d_c2  = d2_slot0;
                end
                else if (d2_push_cnt == 2'd2 && (IS_W+1)'(k + 1) == is_count) begin
                    en_c2 = 1'b1;
                    d_c2  = d2_slot1;
                end
            end

            case (is_consume_spec)
                2'd0: begin
                    if (en_c0) is_q[k] <= d_c0;
                end
                2'd1: begin
                    if (en_c1) is_q[k] <= d_c1;
                end
                default: begin
                    if (en_c2) is_q[k] <= d_c2;
                end
            endcase
        end

        // WFI metadata
        if (take_wfi_sleep) begin
            wfi_pc        <= s0.pc;
            wfi_next_pc   <= s0_next_seq_pc;
            wfi_raw_instr <= s0.op.raw_instr;
        end

        // E1 lane payloads (completely decoupled from issue0/issue1!)
        e1_0_p  <= e1_0_cand;
        e1_br_p <= e1_br_cand;
        if (DUAL_ISSUE && !e1_1_held) begin
            e1_1_p <= e1_1_cand;
        end
        if (!lsu_e1_stall) begin
            e1_lsu_p <= e1_lsu_cand;
        end

        // E2 writeback payloads
        if (csr_wb_en) begin
            e2_0_rd     <= csr_wb_rd;
            e2_0_val    <= csr_wb_val;
            e2_0_sim_id <= sim_id_0;
        end
        else if (e1_0_v) begin
            e2_0_rd     <= e1_0_p.rd;
            e2_0_val    <= alu0_res;
            e2_0_sim_id <= e1_0_p.sim_id;
        end
        else begin
            e2_0_rd     <= e1_br_p.rd;
            e2_0_val    <= e1_br_p.next_seq_pc;
            e2_0_sim_id <= e1_br_p.sim_id;
        end

        if (DUAL_ISSUE) begin
            if (e1_1_v) begin
                e2_1_rd     <= e1_1_p.rd;
                e2_1_val    <= alu1_res;
                e2_1_sim_id <= e1_1_p.sim_id;
            end
            else begin
                e2_1_rd     <= e1_br_p.rd;
                e2_1_val    <= e1_br_p.next_seq_pc;
                e2_1_sim_id <= e1_br_p.sim_id;
            end
        end

        // Outstanding LSU payload
        if (dc_req_valid && dc_req_ready) begin
            lsu_out_op      <= e1_lsu_p.lsu_op;
            lsu_out_pc      <= e1_lsu_p.pc;
            lsu_out_addr    <= lsu_e1_addr;
            lsu_out_raw     <= e1_lsu_p.raw_instr;
            lsu_out_rd_we   <= e1_lsu_p.rd_write;
            lsu_out_rd_fp   <= e1_lsu_p.rd_fp;
            lsu_out_rd      <= e1_lsu_p.rd;
            lsu_out_wdata32 <= e1_lsu_p.wdata[31:0];
            lsu_out_sim_id  <= e1_lsu_p.sim_id;
        end

        // LSU writeback payload
        if (lsu_wb_int_v || lsu_wb_fp_v) begin
            lsu_wb_fp_r   <= lsu_wb_fp_v;
            lsu_wb_rd_r   <= lsu_out_rd;
            lsu_wb_data_r <= dc_resp_rdata;
        end

        // Holding buffer payloads
        if (div_out_v && !p2_take_div) begin
            div_hold_res <= div_out_res;
            div_hold_tag <= div_out_tag;
        end

        if (fdiv_out_v && !fp1_take_div) begin
            fdiv_hold_res <= fdiv_out_res;
            fdiv_hold_fl  <= fdiv_out_fl;
            fdiv_hold_tag <= fdiv_out_tag;
        end

        // Shared or Local FPU request/response payloads (completely decoupled from issue0/issue1!)
        if (SHARED_FPU) begin
            if (!sfpu_req_v_r) begin
                sfpu_req_unit_r <= sfpu_cand_unit;
                sfpu_req_op_r   <= sfpu_cand_op;
                sfpu_req_sub_r  <= sfpu_cand_sub;
                sfpu_req_dbl_r  <= sfpu_cand_dbl;
                sfpu_req_rm_r   <= sfpu_cand_rm;
                sfpu_req_a_r    <= sfpu_cand_a;
                sfpu_req_b_r    <= sfpu_cand_b;
                sfpu_req_c_r    <= sfpu_cand_c;
                sfpu_req_tag_r  <= sfpu_cand_tag;
            end
            sfpu_resp_data_r   <= fpu_resp_data;
            sfpu_resp_fflags_r <= fpu_resp_fflags;
            sfpu_resp_tag_r    <= fpu_resp_tag;
        end
        else begin
            lfpu_op_r  <= sfpu_cand_op;
            lfpu_sub_r <= sfpu_cand_sub;
            lfpu_dbl_r <= sfpu_cand_dbl;
            lfpu_rm_r  <= sfpu_cand_rm;
            lfpu_a_r   <= sfpu_cand_a;
            lfpu_b_r   <= sfpu_cand_b;
            lfpu_c_r   <= sfpu_cand_c;
            lfpu_tag_r <= sfpu_cand_tag;
        end
    end

    // =========================================================================
    // Simulation-Only Architectural In-Order Retirement Reporter (0 LUTs in synth!)
    // =========================================================================
`ifndef SYNTHESIS
    typedef struct packed {
        logic        valid;
        logic        done;
        logic        squashed;
        logic [31:0] pc;
        logic [31:0] instruction;
        logic [31:0] pc_after;
        logic        trap;
        logic [31:0] cause;
        logic        rd_write;
        logic [4:0]  rd;
        logic [31:0] rd_value;
        logic        mem_done;
        logic [31:0] mem_addr;
        logic [3:0]  read_mask;
        logic [3:0]  write_mask;
        logic [31:0] read_value;
        logic [31:0] write_value;
        logic        halt;
    } sim_entry_t;

    sim_entry_t  sim_q [0:SIM_Q_N-1];
    logic [63:0] sim_order;
    retirement_t rep_out [0:1];
    logic        sim_halted_pub;

    function automatic logic [3:0] sim_word_mask(input lsu_op_t op, input logic [1:0] boff);
        case (op)
            LSU_LB, LSU_LBU, LSU_SB: return 4'b0001 << boff;
            LSU_LH, LSU_LHU, LSU_SH: return 4'b0011 << boff;
            default:                 return 4'b1111;
        endcase
    endfunction

    always_ff @(negedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int lane = 0; lane < $size(report.retired); lane++) begin
                report.retired[lane] <= '0;
            end
        end
        else begin
            for (int lane = 0; lane < $size(report.retired); lane++) begin
                if (lane < 2) begin
                    report.retired[lane] <= rep_out[lane];
                end
                else begin
                    report.retired[lane] <= '0;
                end
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sim_head       <= '0;
            sim_tail       <= '0;
            sim_count      <= '0;
            sim_order      <= 64'd0;
            sim_halted_pub <= 1'b0;
            rep_out[0]     <= '0;
            rep_out[1]     <= '0;
            for (int i = 0; i < SIM_Q_N; i++) begin
                sim_q[i] <= '0;
            end
        end
        else begin
            logic [SIM_Q_W-1:0] n_head;
            logic [SIM_Q_W-1:0] n_tail;
            logic [SIM_Q_W:0]   n_cnt;
            logic [63:0]        n_ord;
            int                 max_lanes;

            n_head     = sim_head;
            n_tail     = sim_tail;
            n_cnt      = sim_count;
            n_ord      = sim_order;
            max_lanes  = ($size(report.retired) < 2) ? $size(report.retired) : 2;
            rep_out[0] <= '0;
            rep_out[1] <= '0;

            // 1. Allocate entries at IS / serial / trap / WFI
            if (halt_on_wfi && !sim_halted_pub) begin
                sim_q[n_tail]             <= '0;
                sim_q[n_tail].valid       <= 1'b1;
                sim_q[n_tail].done        <= 1'b1;
                sim_q[n_tail].pc          <= wfi_pc;
                sim_q[n_tail].instruction <= wfi_raw_instr;
                sim_q[n_tail].pc_after    <= wfi_next_pc;
                sim_q[n_tail].halt        <= 1'b1;
                n_tail                     = n_tail + SIM_Q_W'(1);
                n_cnt                      = n_cnt + (SIM_Q_W+1)'(1);
                sim_halted_pub            <= 1'b1;
            end
            else if (wake_from_wfi) begin
                sim_q[n_tail]             <= '0;
                sim_q[n_tail].valid       <= 1'b1;
                sim_q[n_tail].done        <= 1'b1;
                sim_q[n_tail].pc          <= wfi_pc;
                sim_q[n_tail].instruction <= wfi_raw_instr;
                sim_q[n_tail].pc_after    <= wfi_next_pc;
                n_tail                     = n_tail + SIM_Q_W'(1);
                n_cnt                      = n_cnt + (SIM_Q_W+1)'(1);
            end
            else if (trap_take && !lsu_e1_trap && !lsu_bus_trap) begin
                sim_q[n_tail]             <= '0;
                sim_q[n_tail].valid       <= 1'b1;
                sim_q[n_tail].done        <= 1'b1;
                sim_q[n_tail].pc          <= trap_pc;
                sim_q[n_tail].instruction <= trap_raw_instr;
                sim_q[n_tail].pc_after    <= trap_vector_pc;
                sim_q[n_tail].trap        <= 1'b1;
                sim_q[n_tail].cause       <= trap_cause;
                n_tail                     = n_tail + SIM_Q_W'(1);
                n_cnt                      = n_cnt + (SIM_Q_W+1)'(1);
            end
            else if (retire_serial0) begin
                sim_q[n_tail]             <= '0;
                sim_q[n_tail].valid       <= 1'b1;
                sim_q[n_tail].done        <= 1'b1;
                sim_q[n_tail].pc          <= s0.pc;
                sim_q[n_tail].instruction <= s0.op.raw_instr;
                sim_q[n_tail].pc_after    <= mret_take ? mepc_val : s0_next_seq_pc;
                if (csr_wb_en && csr_wb_rd != 5'd0) begin
                    sim_q[n_tail].rd_write <= 1'b1;
                    sim_q[n_tail].rd       <= csr_wb_rd;
                    sim_q[n_tail].rd_value <= csr_wb_val;
                end
                n_tail = n_tail + SIM_Q_W'(1);
                n_cnt  = n_cnt + (SIM_Q_W+1)'(1);
            end
            else begin
                if (issue0) begin
                    sim_q[n_tail]             <= '0;
                    sim_q[n_tail].valid       <= 1'b1;
                    sim_q[n_tail].done        <= 1'b0;
                    sim_q[n_tail].pc          <= s0.pc;
                    sim_q[n_tail].instruction <= s0.op.raw_instr;
                    sim_q[n_tail].pc_after    <= s0_next_seq_pc;
                    n_tail                     = n_tail + SIM_Q_W'(1);
                    n_cnt                      = n_cnt + (SIM_Q_W+1)'(1);
                end
                if (issue1) begin
                    sim_q[n_tail]             <= '0;
                    sim_q[n_tail].valid       <= 1'b1;
                    sim_q[n_tail].done        <= 1'b0;
                    sim_q[n_tail].pc          <= s1.pc;
                    sim_q[n_tail].instruction <= s1.op.raw_instr;
                    sim_q[n_tail].pc_after    <= s1_next_seq_pc;
                    n_tail                     = n_tail + SIM_Q_W'(1);
                    n_cnt                      = n_cnt + (SIM_Q_W+1)'(1);
                end
            end

            // 2. Mark completions into sim_q by sim_id
            if (e1_0_v && !lsu_bus_trap) begin
                sim_q[e1_0_p.sim_id].done     <= 1'b1;
                sim_q[e1_0_p.sim_id].pc_after <= e1_0_p.next_seq_pc;
                if (e1_0_p.rd_write && e1_0_p.rd != 5'd0) begin
                    sim_q[e1_0_p.sim_id].rd_write <= 1'b1;
                    sim_q[e1_0_p.sim_id].rd       <= e1_0_p.rd;
                    sim_q[e1_0_p.sim_id].rd_value <= alu0_res;
                end
            end

            if (e1_br_v && !lsu_bus_trap) begin
                sim_q[e1_br_p.sim_id].done     <= 1'b1;
                sim_q[e1_br_p.sim_id].pc_after <= br_correct_pc;
                if (e1_br_p.rd_write && e1_br_p.rd != 5'd0) begin
                    sim_q[e1_br_p.sim_id].rd_write <= 1'b1;
                    sim_q[e1_br_p.sim_id].rd       <= e1_br_p.rd;
                    sim_q[e1_br_p.sim_id].rd_value <= e1_br_p.next_seq_pc;
                end
            end

            if (DUAL_ISSUE && e1_1_v && !e1_1_held && !lsu_bus_trap) begin
                if (lsu_e1_trap || lsu_e1_squash_l1) begin
                    sim_q[e1_1_p.sim_id].done     <= 1'b1;
                    sim_q[e1_1_p.sim_id].squashed <= 1'b1;
                end
                else begin
                    sim_q[e1_1_p.sim_id].done     <= 1'b1;
                    sim_q[e1_1_p.sim_id].pc_after <= e1_1_p.next_seq_pc;
                    if (e1_1_p.rd_write && e1_1_p.rd != 5'd0) begin
                        sim_q[e1_1_p.sim_id].rd_write <= 1'b1;
                        sim_q[e1_1_p.sim_id].rd       <= e1_1_p.rd;
                        sim_q[e1_1_p.sim_id].rd_value <= alu1_res;
                    end
                end
            end

            if (lsu_e1_trap) begin
                sim_q[e1_lsu_p.sim_id].done     <= 1'b1;
                sim_q[e1_lsu_p.sim_id].trap     <= 1'b1;
                sim_q[e1_lsu_p.sim_id].cause    <= e1_lsu_p.trap_cause;
                sim_q[e1_lsu_p.sim_id].pc_after <= trap_vector_pc;
            end

            if (lsu_bus_trap_r) begin
                sim_q[lsu_out_sim_id].done     <= 1'b1;
                sim_q[lsu_out_sim_id].trap     <= 1'b1;
                sim_q[lsu_out_sim_id].cause    <= lsu_bus_trap_cause;
                sim_q[lsu_out_sim_id].pc_after <= trap_vector_pc;
            end

            if (lsu_out_valid && dc_resp_valid && !dc_resp_error) begin
                sim_q[lsu_out_sim_id].done <= 1'b1;
                begin
                    logic [3:0]  wm;
                    logic [31:0] masked_v;
                    wm                             = sim_word_mask(lsu_out_op, lsu_out_addr[1:0]);
                    sim_q[lsu_out_sim_id].mem_done <= 1'b1;
                    sim_q[lsu_out_sim_id].mem_addr <= lsu_out_addr;
                    if (lsu_out_rd_we && !lsu_out_rd_fp && lsu_out_rd != 5'd0) begin
                        sim_q[lsu_out_sim_id].rd_write <= 1'b1;
                        sim_q[lsu_out_sim_id].rd       <= lsu_out_rd;
                        sim_q[lsu_out_sim_id].rd_value <= dc_resp_rdata[31:0];
                    end
                    if (lsu_out_op == LSU_SC_W) begin
                        if (dc_resp_rdata[31:0] == 32'd0) begin
                            sim_q[lsu_out_sim_id].write_mask  <= 4'b1111;
                            sim_q[lsu_out_sim_id].write_value <= lsu_out_wdata32;
                        end
                    end
                    else if (is_store_op(lsu_out_op)) begin
                        masked_v = (lsu_out_wdata32 << {lsu_out_addr[1:0], 3'b000}) &
                                   {{8{wm[3]}}, {8{wm[2]}}, {8{wm[1]}}, {8{wm[0]}}};
                        sim_q[lsu_out_sim_id].write_mask  <= wm;
                        sim_q[lsu_out_sim_id].write_value <= masked_v;
                    end
                    else if (is_load_op(lsu_out_op)) begin
                        masked_v = (dc_resp_rdata[31:0] << {lsu_out_addr[1:0], 3'b000}) &
                                   {{8{wm[3]}}, {8{wm[2]}}, {8{wm[1]}}, {8{wm[0]}}};
                        sim_q[lsu_out_sim_id].read_mask  <= wm;
                        sim_q[lsu_out_sim_id].read_value <= masked_v;
                    end
                    else if (is_amo_op(lsu_out_op)) begin
                        logic [31:0] old_v;
                        logic [31:0] src_v;
                        logic [31:0] new_v;
                        old_v = dc_resp_rdata[31:0];
                        src_v = lsu_out_wdata32;
                        case (lsu_out_op)
                            LSU_AMOSWAP: new_v = src_v;
                            LSU_AMOADD:  new_v = old_v + src_v;
                            LSU_AMOXOR:  new_v = old_v ^ src_v;
                            LSU_AMOAND:  new_v = old_v & src_v;
                            LSU_AMOOR:   new_v = old_v | src_v;
                            LSU_AMOMIN:  new_v = ($signed(old_v) < $signed(src_v)) ? old_v : src_v;
                            LSU_AMOMAX:  new_v = ($signed(old_v) > $signed(src_v)) ? old_v : src_v;
                            LSU_AMOMINU: new_v = (old_v < src_v) ? old_v : src_v;
                            LSU_AMOMAXU: new_v = (old_v > src_v) ? old_v : src_v;
                            default:     new_v = src_v;
                        endcase
                        sim_q[lsu_out_sim_id].read_mask   <= 4'b1111;
                        sim_q[lsu_out_sim_id].read_value  <= old_v;
                        sim_q[lsu_out_sim_id].write_mask  <= 4'b1111;
                        sim_q[lsu_out_sim_id].write_value <= new_v;
                    end
                end
            end

            if (mul_out_v) begin
                sim_q[mul_out_tag[4:0]].done <= 1'b1;
                if (mul_out_tag[9:5] != 5'd0) begin
                    sim_q[mul_out_tag[4:0]].rd_write <= 1'b1;
                    sim_q[mul_out_tag[4:0]].rd       <= mul_out_tag[9:5];
                    sim_q[mul_out_tag[4:0]].rd_value <= mul_out_res;
                end
            end
            if (div_out_v) begin
                sim_q[div_out_tag[4:0]].done <= 1'b1;
                if (div_out_tag[9:5] != 5'd0) begin
                    sim_q[div_out_tag[4:0]].rd_write <= 1'b1;
                    sim_q[div_out_tag[4:0]].rd       <= div_out_tag[9:5];
                    sim_q[div_out_tag[4:0]].rd_value <= div_out_res;
                end
            end
            if (ffast_out_v) begin
                sim_q[ffast_out_tag[4:0]].done <= 1'b1;
                if (!ffast_out_tag[10] && ffast_out_tag[9:5] != 5'd0) begin
                    sim_q[ffast_out_tag[4:0]].rd_write <= 1'b1;
                    sim_q[ffast_out_tag[4:0]].rd       <= ffast_out_tag[9:5];
                    sim_q[ffast_out_tag[4:0]].rd_value <= ffast_out_res[31:0];
                end
            end
            if (ffma_out_v) begin
                sim_q[ffma_out_tag[4:0]].done <= 1'b1;
            end
            if (fcvt_out_v) begin
                sim_q[fcvt_out_tag[4:0]].done <= 1'b1;
                if (!fcvt_out_tag[10] && fcvt_out_tag[9:5] != 5'd0) begin
                    sim_q[fcvt_out_tag[4:0]].rd_write <= 1'b1;
                    sim_q[fcvt_out_tag[4:0]].rd       <= fcvt_out_tag[9:5];
                    sim_q[fcvt_out_tag[4:0]].rd_value <= fcvt_out_res[31:0];
                end
            end
            if (fdiv_out_v) begin
                sim_q[fdiv_out_tag[4:0]].done <= 1'b1;
            end
            if (sfpu_resp_v) begin
                sim_q[sfpu_resp_tag_r[4:0]].done <= 1'b1;
                if (!sfpu_resp_is_fp && sfpu_resp_tag_r[9:5] != 5'd0) begin
                    sim_q[sfpu_resp_tag_r[4:0]].rd_write <= 1'b1;
                    sim_q[sfpu_resp_tag_r[4:0]].rd       <= sfpu_resp_tag_r[9:5];
                    sim_q[sfpu_resp_tag_r[4:0]].rd_value <= sfpu_resp_data_r[31:0];
                end
            end

            // 3. Retire up to max_lanes ready entries from sim_head in exact architectural order
            for (int lane = 0; lane < 2; lane++) begin
                if (lane < max_lanes && n_cnt > 0 && sim_q[n_head].valid && sim_q[n_head].done) begin
                    if (!sim_q[n_head].squashed) begin
                        retirement_t r;
                        r                  = '0;
                        r.valid            = 1'b1;
                        r.order            = n_ord;
                        r.pc               = sim_q[n_head].pc;
                        r.instruction      = sim_q[n_head].instruction;
                        r.pc_after         = sim_q[n_head].pc_after;
                        r.trap             = sim_q[n_head].trap;
                        r.cause            = sim_q[n_head].cause;
                        r.rd_write         = sim_q[n_head].rd_write;
                        r.rd               = sim_q[n_head].rd;
                        r.rd_value         = sim_q[n_head].rd_value;
                        r.memory_completed = sim_q[n_head].mem_done;
                        r.memory_address   = sim_q[n_head].mem_addr;
                        r.read_mask        = sim_q[n_head].read_mask;
                        r.write_mask       = sim_q[n_head].write_mask;
                        r.read_value       = sim_q[n_head].read_value;
                        r.write_value      = sim_q[n_head].write_value;
                        r.halt             = sim_q[n_head].halt;
                        rep_out[lane]     <= r;
                        n_ord              = n_ord + 64'd1;
                    end
                    sim_q[n_head].valid <= 1'b0;
                    n_head               = n_head + SIM_Q_W'(1);
                    n_cnt                = n_cnt - (SIM_Q_W+1)'(1);
                end
            end

            sim_head  <= n_head;
            sim_tail  <= n_tail;
            sim_count <= n_cnt;
            sim_order <= n_ord;
        end
    end
`else
    assign sim_head  = '0;
    assign sim_tail  = '0;
    assign sim_count = '0;
    always_comb begin
        for (int lane = 0; lane < $size(report.retired); lane++) begin
            report.retired[lane] = '0;
        end
    end
`endif
endmodule
`endif
