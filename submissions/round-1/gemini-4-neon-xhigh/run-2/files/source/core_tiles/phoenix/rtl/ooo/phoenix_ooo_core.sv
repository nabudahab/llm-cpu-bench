`ifndef PHOENIX_OOO_CORE_SV
`define PHOENIX_OOO_CORE_SV
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "datapath_report_pkg.vh"
`include "datapath_report_if.vh"
`include "core_uarch_pkg.vh"
`include "phoenix_pkg.vh"

// Phoenix-OoO: 2-wide Rename / 4-wide Out-of-Order Issue RV32IMAFDCB + Zicsr +
// Zifencei + Zicond + Zcb + Zfa processor core for XC7A200T.
//
// Pipeline:
//   F1   : PC generation, 64-bit I-cache lookup, 3-table TAGE/BTB/RAS lookup
//   F2   : I-cache response -> 16-entry halfword Fetch Queue (handles RVC straddling)
//   D/RN : 2-wide decompress + decode + Register Rename (64-entry RAM64M Int 7R4W / FP 4R2W),
//          4 Branch Checkpoints, dispatch into 32-entry ROB + 12-entry INT_IQ + 8-entry LD_Q/SQ + 8-entry FP_IQ
//   IS/RR: 5-wide OoO issue from registered ready bits + RAM64M PRF read:
//            Pipe 0 : ALU0 / Branch (oldest-first, single-cycle wakeup, 1-cycle mispredict recovery)
//            Pipe 1 : ALU1 / MUL / DIV (oldest-first)
//            Pipe 2a: Load AGU (pipelined 1.0 load/cycle in-order FIFO LD_Q + SQ forwarding)
//            Pipe 2b: Store AGU (parallel 1.0 store/cycle OoO SQ address/data computation)
//            Pipe 3 : FPU (FAST / FMA / CVT / DivSqrt)
//   EX   : 1-LUT registered WB0/WB1 bypass + functional unit execution
//   WB/CM: PRF writeback, ROB completion, 2-wide in-order ROB commit (exact fflags/traps)
module phoenix_ooo_core #(
    parameter logic [31:0] HART_ID   = 32'd0,
    parameter logic [31:0] RESET_PC  = 32'd0,
    parameter int          BTB_BITS  = 10,
    parameter int          BASE_BITS = 11,
    parameter int          TAG_BITS  = 10,
    parameter int          RAS_DEPTH = 16
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 soft_irq,
    input  logic                 timer_irq,
    input  logic                 external_irq,
    // Instruction cache interface
    output logic                 ic_req_valid,
    output logic [31:0]          ic_req_pc,
    output logic                 ic_invalidate,
    input  logic                 ic_busy,
    input  logic                 ic_resp_valid,
    input  logic                 ic_resp_hit,
    input  logic [63:0]          ic_resp_data,
    input  logic                 ic_resp_error,
    // Data cache interface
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
    // Shared FPU/DIV pool offload interface (for CVT, FDIV/FSQRT, and INT_DIV)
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
    // Terminal halt status & simulation retirement report
    output logic                 halted,
    datapath_report_if.producer  report
);
    import riscv_pkg::*;
    import trap_causes_pkg::*;
    import datapath_report_pkg::*;
    import phoenix_pkg::*;

    localparam int FQ_DEPTH  = 16;
    localparam int FQ_W      = 4;
    localparam int N_PHYS    = 64;
    localparam int P_W       = 6;
    localparam int ROB_DEPTH = 32;
    localparam int ROB_W     = 5;
    localparam int N_CP      = 2;
    localparam int CP_W      = 1;
    localparam int INT_IQ_N  = 8;
    localparam int IQ_W      = 3;
    localparam int FP_IQ_N   = 6;
    localparam int FIQ_W     = 3;
    localparam int LD_Q_N    = 8;
    localparam int LD_W      = 3;
    localparam int SQ_N      = 4;
    localparam int SQ_W      = 2;
    // Multi-cycle unit tag: {rd_write(1), rd_fp(1), prd(6), rob_idx(5)} = 13 bits
    localparam int TAG_W     = 13;

    // =========================================================================
    // Helper Functions
    // =========================================================================
    function automatic logic addr_is_ram(input logic [31:0] a);
        return (a - memory_map_pkg::RAM_BASE) < soc_config_pkg::RAM_BYTES;
    endfunction

    function automatic logic lsu_is_misaligned(input lsu_op_t op, input logic [31:0] addr);
        case (op)
            LSU_LH, LSU_LHU, LSU_SH: begin
                return addr[0];
            end

            LSU_LW, LSU_FLW, LSU_SW, LSU_FSW, LSU_LR_W, LSU_SC_W,
            LSU_AMOSWAP, LSU_AMOADD, LSU_AMOXOR, LSU_AMOAND, LSU_AMOOR,
            LSU_AMOMIN, LSU_AMOMAX, LSU_AMOMINU, LSU_AMOMAXU: begin
                return |addr[1:0];
            end

            LSU_FLD, LSU_FSD: begin
                return |addr[2:0];
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    function automatic logic [7:0] op_be(input lsu_op_t op, input logic [2:0] off);
        case (op)
            LSU_LB, LSU_LBU, LSU_SB: return 8'h01 << off;
            LSU_LH, LSU_LHU, LSU_SH: return 8'h03 << off;
            LSU_FLD, LSU_FSD:        return 8'hFF;
            default:                 return 8'h0F << off;
        endcase
    endfunction

    function automatic logic [63:0] align_store_data(input lsu_op_t op, input logic [63:0] raw);
        case (op)
            LSU_SB:  return {8{raw[7:0]}};
            LSU_SH:  return {4{raw[15:0]}};
            LSU_FSD: return raw;
            default: return {2{raw[31:0]}};
        endcase
    endfunction

    function automatic logic [63:0] extract_load_data(input lsu_op_t op, input logic [2:0] off, input logic [63:0] beat);
        logic [63:0] sh;
        sh = beat >> {off, 3'b000};
        case (op)
            LSU_LB:  return {32'd0, {{24{sh[7]}},  sh[7:0]}};
            LSU_LBU: return {32'd0, 24'd0,         sh[7:0]};
            LSU_LH:  return {32'd0, {{16{sh[15]}}, sh[15:0]}};
            LSU_LHU: return {32'd0, 16'd0,         sh[15:0]};
            LSU_FLW: return {32'hffff_ffff,        sh[31:0]};
            LSU_FLD: return beat;
            default: return {32'd0,                sh[31:0]};
        endcase
    endfunction

    function automatic logic is_atomic_op(input lsu_op_t op);
        return (op == LSU_LR_W || op == LSU_SC_W || is_amo_op(op));
    endfunction

    function automatic logic [3:0] sim_word_mask(input lsu_op_t op, input logic [1:0] boff);
        case (op)
            LSU_LB, LSU_LBU, LSU_SB: return 4'b0001 << boff;
            LSU_LH, LSU_LHU, LSU_SH: return 4'b0011 << boff;
            default:                 return 4'b1111;
        endcase
    endfunction

    // Lowest and highest set bit finders for 64-bit physical register free masks.
    function automatic logic [6:0] find_first_64(input logic [63:0] m);
        logic [6:0] res;
        res = 7'd0;
        for (int i = 63; i >= 0; i--) begin
            if (m[i]) begin
                res = {1'b1, 6'(i)};
            end
        end
        return res;
    endfunction

    function automatic logic [6:0] find_last_64(input logic [63:0] m);
        logic [6:0] res;
        res = 7'd0;
        for (int i = 0; i < 64; i++) begin
            if (m[i]) begin
                res = {1'b1, 6'(i)};
            end
        end
        return res;
    endfunction

    function automatic logic [3:0] popcount8(input logic [7:0] v);
        logic [3:0] s;
        s = 4'd0;
        for (int i = 0; i < 8; i++) begin
            s = s + {3'd0, v[i]};
        end
        return s;
    endfunction

    function automatic logic [SQ_W:0] popcount_sq(input logic [SQ_N-1:0] v);
        logic [SQ_W:0] s;
        s = '0;
        for (int i = 0; i < SQ_N; i++) begin
            s = s + (SQ_W+1)'(v[i]);
        end
        return s;
    endfunction

    // =========================================================================
    // Global Control / Flush / Trap / Halt Signals
    // =========================================================================
    logic        full_flush;      // Trap, interrupt, MRET, FENCE.I, CSR-decode-change, WFI
    logic        br_mispredict;   // 1-cycle branch mispredict recovery (partial squash)
    logic        br_resolve_ok;   // Speculative branch resolved correctly (clear bmask bit)
    logic [CP_W-1:0] br_cp_id;
    logic [31:0] br_correct_pc;
    logic        false_btb_flush; // Non-branch false BTB hit caught at Rename
    logic [31:0] false_btb_pc;
    logic        frontend_flush;
    logic [31:0] redirect_pc;
    bp_update_t  bpu_upd;

    logic        trap_take;
    logic [31:0] trap_pc;
    logic [31:0] trap_cause;
    logic [31:0] trap_tval;
    logic [31:0] trap_raw_instr;
    logic        mret_take;
    logic        fencei_fire;
    logic        csr_flush_fe;

    logic        wfi_sleeping;
    logic [31:0] wfi_pc;
    logic [31:0] wfi_next_pc;
    logic [31:0] wfi_raw_instr;
    logic        take_wfi_sleep;
    logic        wake_from_wfi;
    logic        halt_on_wfi;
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
    logic        commit_fflags_we;
    logic [4:0]  commit_fflags_or;
    logic        commit_fp_dirty;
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
            SYS_CSRRW, SYS_CSRRWI: csr_wdata = csr_src_val;
            SYS_CSRRS, SYS_CSRRSI: csr_wdata = csr_rdata | csr_src_val;
            SYS_CSRRC, SYS_CSRRCI: csr_wdata = csr_rdata & ~csr_src_val;
            default:               csr_wdata = csr_rdata;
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
        .fp_flags_we    (commit_fflags_we),
        .fp_flags_set   (commit_fflags_or),
        .fp_dirty_set   (commit_fp_dirty),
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
    // 3-Table TAGE Branch Prediction Unit (F1 -> F2)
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
        .SIMPLE_BPU(1'b0)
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
    // F1 -> F2 -> 16-Entry Halfword Fetch Queue + Compact 8-Entry BP Info Buffer
    // =========================================================================
    localparam int BP_BUF_N = 8;
    localparam int BP_BUF_W = 3;

    typedef struct packed {
        logic [15:0]         hw;
        logic [30:0]         pc_hi;
        logic                err;
        logic                bp_valid;
        logic [BP_BUF_W-1:0] bp_id;
    } fq_entry_t;

    fq_entry_t          fq [0:FQ_DEPTH-1];
    logic [FQ_W-1:0]    fq_head;
    logic [FQ_W-1:0]    fq_tail;
    logic [FQ_W:0]      fq_count;

    bp_info_t           bp_buf [0:BP_BUF_N-1];
    logic [BP_BUF_W-1:0] bp_wr_ptr;
    logic [BP_BUF_W:0]  bp_buf_count;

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

    logic [2:0] fq_pop_cnt;
    logic       f2_push_valid;
    logic [2:0] f2_push_cnt;
    logic       f2_bp_push;
    fq_entry_t  f2_push_items [0:3];
    logic       f2_bpu_redirect;
    logic [31:0] f2_bpu_redir_pc;
    logic       f2_enter_straddle;

    always_comb begin
        logic [1:0]  start_hw;
        logic [1:0]  end_hw;
        logic [15:0] hws [0:3];
        logic        br_is_32;
        logic [1:0]  idx_hw;

        idx_hw            = 2'd0;
        f2_push_valid     = f2_pending && ic_resp_valid && !f2_discard && !frontend_flush && !wfi_sleeping && !halted_r;
        f2_push_cnt       = 3'd0;
        f2_bp_push        = 1'b0;
        f2_bpu_redirect   = 1'b0;
        f2_bpu_redir_pc   = 32'd0;
        f2_enter_straddle = 1'b0;
        for (int i = 0; i < 4; i++) begin
            f2_push_items[i] = '0;
            hws[i]           = ic_resp_data[16*i +: 16];
        end

        start_hw = f2_pc[2:1];
        end_hw   = 2'd3;
        br_is_32 = (hws[f2_use_bp_hw][1:0] == 2'b11);

        if (f2_push_valid) begin
            if (f2_straddle_pend) begin
                f2_push_cnt               = 3'd1;
                f2_push_items[0].hw       = hws[0];
                f2_push_items[0].pc_hi    = {f2_pc[31:3], 2'd0};
                f2_push_items[0].err      = ic_resp_error;
                f2_push_items[0].bp_valid = 1'b0;
                f2_bpu_redirect           = 1'b1;
                f2_bpu_redir_pc           = f2_straddle_tgt;
            end
            else begin
                if (!ic_resp_error && f2_use_bp_taken && (f2_use_bp_hw >= start_hw)) begin
                    if (!br_is_32) begin
                        end_hw          = f2_use_bp_hw;
                        f2_bpu_redirect = 1'b1;
                        f2_bpu_redir_pc = f2_use_bp_target;
                    end
                    else if (f2_use_bp_hw != 2'd3) begin
                        end_hw          = f2_use_bp_hw + 2'd1;
                        f2_bpu_redirect = 1'b1;
                        f2_bpu_redir_pc = f2_use_bp_target;
                    end
                    else begin
                        end_hw            = 2'd3;
                        f2_enter_straddle = 1'b1;
                    end
                end

                f2_push_cnt = 3'(end_hw - start_hw) + 3'd1;
                for (int i = 0; i < 4; i++) begin
                    idx_hw = start_hw + 2'(i);
                    f2_push_items[i].hw    = hws[idx_hw];
                    f2_push_items[i].pc_hi = {f2_pc[31:3], idx_hw};
                    f2_push_items[i].err   = ic_resp_error;
                    if (!ic_resp_error && f2_use_bp_hit && (3'(i) < f2_push_cnt) && (idx_hw == f2_use_bp_hw)) begin
                        f2_push_items[i].bp_valid = 1'b1;
                        f2_push_items[i].bp_id    = bp_wr_ptr;
                        f2_bp_push                = 1'b1;
                    end
                end
            end
        end
    end

    logic f1_can_fetch;
    assign f1_can_fetch = !frontend_flush && !wfi_sleeping && !halted_r && !ic_busy && !ic_invalidate &&
                          !atom_active && !atom_launch_req && !atom_err_r && !atom_fe_flush_r &&
                          !f2_bpu_redirect &&
                          (!f2_pending || ic_resp_valid) &&
                          ((bp_buf_count + (BP_BUF_W+1)'(f2_bp_push)) <= (BP_BUF_W+1)'(BP_BUF_N - 1)) &&
                          ((fq_count + (FQ_W+1)'(f2_push_cnt)) <= (FQ_W+1)'(FQ_DEPTH - 4));

    assign ic_req_valid  = f1_can_fetch;
    assign ic_req_pc     = {fetch_pc[31:3], 3'b000};
    assign bpu_lookup_en = f1_can_fetch;
    assign bpu_lookup_pc = fetch_pc;

    fq_entry_t fq0, fq1, fq2, fq3;
    assign fq0 = fq[fq_head];
    assign fq1 = fq[fq_head + FQ_W'(1)];
    assign fq2 = fq[fq_head + FQ_W'(2)];
    assign fq3 = fq[fq_head + FQ_W'(3)];

    logic        d0_avail, d1_avail;
    logic        d0_is_c, d1_is_c;
    logic        d0_fault, d1_fault;
    logic [31:0] d0_pc, d1_pc;
    logic [31:0] d0_fault_addr, d1_fault_addr;
    logic [15:0] d0_parcel, d1_parcel;
    logic [31:0] d0_raw, d1_raw;
    logic [31:0] d0_exp32, d1_exp32;
    logic        d0_c_ill, d1_c_ill;
    decoded_op_t d0_op, d1_op;
    bp_info_t    d0_bp, d1_bp;
    logic [1:0]  d0_hw_len, d1_hw_len;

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
        d0_bp         = fq0.bp_valid ? bp_buf[fq0.bp_id] : '0;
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
                if (!fq0.bp_valid && fq1.bp_valid && bp_buf[fq1.bp_id].pred_taken) begin
                    d0_bp             = bp_buf[fq1.bp_id];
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

        if (d0_avail && !d0_fault && !d0_bp.pred_taken) begin
            e_a       = (d0_hw_len == 2'd1) ? fq1 : fq2;
            e_b       = (d0_hw_len == 2'd1) ? fq2 : fq3;
            rem       = fq_count - (FQ_W+1)'(d0_hw_len);
            d1_pc     = {e_a.pc_hi, 1'b0};
            d1_parcel = e_a.hw;
            d1_bp     = e_a.bp_valid ? bp_buf[e_a.bp_id] : '0;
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
                    if (!e_a.bp_valid && e_b.bp_valid && bp_buf[e_b.bp_id].pred_taken) begin
                        d1_bp             = bp_buf[e_b.bp_id];
                        d1_bp.pred_taken  = 1'b1;
                        d1_bp.pred_target = ~d1_pc;
                    end
                end
            end
        end
    end

    phoenix_decompress u_decomp0 (.parcel(d0_parcel), .instr32(d0_exp32), .illegal(d0_c_ill));
    phoenix_decompress u_decomp1 (.parcel(d1_parcel), .instr32(d1_exp32), .illegal(d1_c_ill));

    phoenix_decode u_dec0 (
        .valid_in          (d0_avail && !d0_fault),
        .instr32           (d0_is_c ? d0_exp32 : d0_raw),
        .raw_instr         (d0_raw),
        .is_compressed     (d0_is_c),
        .decompress_illegal(d0_is_c && d0_c_ill),
        .fs_enabled        (fs_enabled),
        .frm               (frm_val),
        .op                (d0_op)
    );

    phoenix_decode u_dec1 (
        .valid_in          (d1_avail && !d1_fault),
        .instr32           (d1_is_c ? d1_exp32 : d1_raw),
        .raw_instr         (d1_raw),
        .is_compressed     (d1_is_c),
        .decompress_illegal(d1_is_c && d1_c_ill),
        .fs_enabled        (fs_enabled),
        .frm               (frm_val),
        .op                (d1_op)
    );

    typedef struct packed {
        logic        valid;
        logic        fetch_fault;
        logic [31:0] pc;
        logic [31:0] fault_addr;
        decoded_op_t op;
        bp_info_t    bp;
    } dec_slot_t;

    dec_slot_t dec_q [0:1];
    dec_slot_t d0_slot, d1_slot;

    always_comb begin
        d0_slot             = '0;
        d0_slot.valid       = d0_avail;
        d0_slot.fetch_fault = d0_fault;
        d0_slot.pc          = d0_pc;
        d0_slot.fault_addr  = d0_fault_addr;
        d0_slot.op          = d0_op;
        d0_slot.bp          = d0_bp;

        d1_slot             = '0;
        d1_slot.valid       = d1_avail;
        d1_slot.fetch_fault = d1_fault;
        d1_slot.pc          = d1_pc;
        d1_slot.fault_addr  = d1_fault_addr;
        d1_slot.op          = d1_op;
        d1_slot.bp          = d1_bp;
    end

    // =========================================================================
    // Physical Register Files (64-entry RAM64M LVT: Int 7R4W, FP 4R2W)
    // =========================================================================
    logic [6:0][P_W-1:0] int_raddr;
    logic [6:0][31:0]    int_rdata;
    logic [3:0]          int_wen;
    logic [3:0][P_W-1:0] int_waddr;
    logic [3:0][31:0]    int_wdata;

    phoenix_regfile_lvt #(
        .N_REGS (N_PHYS),
        .DATA_W (32),
        .N_READ (7),
        .N_WRITE(4),
        .X0_ZERO(1'b1)
    ) u_int_prf (
        .clk  (clk),
        .n_rst(n_rst),
        .raddr(int_raddr),
        .rdata(int_rdata),
        .wen  (int_wen),
        .waddr(int_waddr),
        .wdata(int_wdata)
    );

    logic [3:0][P_W-1:0] fp_raddr;
    logic [3:0][63:0]    fp_rdata;
    logic [1:0]          fp_wen;
    logic [1:0][P_W-1:0] fp_waddr;
    logic [1:0][63:0]    fp_wdata;

    phoenix_regfile_lvt #(
        .N_REGS (N_PHYS),
        .DATA_W (64),
        .N_READ (4),
        .N_WRITE(2),
        .X0_ZERO(1'b0)
    ) u_fp_prf (
        .clk  (clk),
        .n_rst(n_rst),
        .raddr(fp_raddr),
        .rdata(fp_rdata),
        .wen  (fp_wen),
        .waddr(fp_waddr),
        .wdata(fp_wdata)
    );

    // =========================================================================
    // Rename Tables, Free Lists, Physical Ready Bits, and 4 Branch Checkpoints
    // =========================================================================
    logic [P_W-1:0]     int_rat      [0:31];
    logic [P_W-1:0]     fp_rat       [0:31];
    logic [P_W-1:0]     arch_int_rat [0:31];
    logic [P_W-1:0]     arch_fp_rat  [0:31];
    logic [N_PHYS-1:0]  int_free;
    logic [N_PHYS-1:0]  fp_free;
    logic [N_PHYS-1:0]  arch_int_free;
    logic [N_PHYS-1:0]  arch_fp_free;
    logic [N_PHYS-1:0]  int_prf_rdy;
    logic [N_PHYS-1:0]  fp_prf_rdy;
    logic [N_CP-1:0]    cur_bmask;

    typedef struct packed {
        logic              busy;
        logic [N_CP-1:0]   bmask_snap;
        logic [ROB_W-1:0]  rob_tail;
        logic [SQ_W-1:0]   sq_tail;
        logic [LD_W-1:0]   ld_tail;
        bp_info_t          bp;
        logic [31:0]       pc;
        logic [31:0]       next_seq_pc;
        logic              is_call;
        logic              is_ret;
    } cp_meta_t;

    cp_meta_t          cp          [0:N_CP-1];
    logic [P_W-1:0]    cp_int_rat  [0:N_CP-1][0:31];
    logic [P_W-1:0]    cp_fp_rat   [0:N_CP-1][0:31];
    logic [N_PHYS-1:0] cp_int_free [0:N_CP-1];
    logic [N_PHYS-1:0] cp_fp_free  [0:N_CP-1];

    // =========================================================================
    // 32-Entry Reorder Buffer (Split Control FFs + Even/Odd LUTRAM Payload + Single Trap Reg)
    // =========================================================================
    typedef struct packed {
        logic             valid;
        logic             done;
        logic [N_CP-1:0]  bmask;
        logic             store_is_ram;
        logic [4:0]       fflags;
        logic             fp_dirty;
    } rob_ctrl_t;

    typedef struct packed {
        logic [31:0]      pc;
        logic             rd_write;
        logic             rd_fp;
        logic [4:0]       rd;
        logic [P_W-1:0]   new_prd;
        logic [P_W-1:0]   old_prd;
        logic             is_store;
        logic [SQ_W-1:0]  sq_idx;
    } rob_pay_t;

    rob_ctrl_t rob [0:ROB_DEPTH-1];
    (* ram_style = "distributed" *) rob_pay_t rob_pay_even [0:(ROB_DEPTH/2)-1];
    (* ram_style = "distributed" *) rob_pay_t rob_pay_odd  [0:(ROB_DEPTH/2)-1];

    logic [ROB_W-1:0]   rob_head;
    logic [ROB_W-1:0]   rob_tail;
    logic [ROB_W:0]     rob_count;

    // Single oldest-trap register (replaces 32x37-bit per-ROB trap storage),
    // fed by 1-cycle registered rare-exception capture FFs for clean timing.
    logic               rob_trap_v;
    logic [ROB_W-1:0]   rob_trap_idx;
    logic [N_CP-1:0]    rob_trap_bmask;
    logic [3:0]         rob_trap_cause;
    logic [31:0]        rob_trap_tval;

    logic               ld_mis_r_v;
    logic [ROB_W-1:0]   ld_mis_r_rob;
    logic [N_CP-1:0]    ld_mis_r_bm;
    logic [31:0]        ld_mis_r_addr;

    logic               st_mis_r_v;
    logic [ROB_W-1:0]   st_mis_r_rob;
    logic [N_CP-1:0]    st_mis_r_bm;
    logic [31:0]        st_mis_r_addr;

    logic               dc_err_r_v;
    logic               dc_err_r_st;
    logic [ROB_W-1:0]   dc_err_r_rob;
    logic [N_CP-1:0]    dc_err_r_bm;
    logic [31:0]        dc_err_r_addr;

`ifndef SYNTHESIS
    typedef struct packed {
        logic [31:0] instruction;
        logic [31:0] pc_after;
        logic [31:0] rd_value;
        logic        mem_done;
        logic [31:0] mem_addr;
        logic [3:0]  read_mask;
        logic [3:0]  write_mask;
        logic [31:0] read_value;
        logic [31:0] write_value;
    } rob_sim_t;
    rob_sim_t rob_sim [0:ROB_DEPTH-1];
`endif

    // =========================================================================
    // Split Issue Queues: 12-Entry INT_IQ, 8-Entry FP_IQ, 8-Entry LD_Q, 8-Entry SQ
    // =========================================================================
    typedef enum logic [1:0] {
        IQ_ALU = 2'd0,
        IQ_BR  = 2'd1,
        IQ_MUL = 2'd2,
        IQ_DIV = 2'd3
    } int_iq_fu_t;

    typedef struct packed {
        logic             valid;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        int_iq_fu_t       fu;
        logic [5:0]       op_code;
        logic             use_imm;
        logic             is_compressed;
        logic [31:0]      imm;
        logic [31:0]      pc;
        logic [CP_W-1:0]  cp_id;
        logic             use_rs1;
        logic [P_W-1:0]   prs1;
        logic             rdy1;
        logic             use_rs2;
        logic [P_W-1:0]   prs2;
        logic             rdy2;
        logic             rd_write;
        logic [P_W-1:0]   prd;
    } int_iq_t;

    int_iq_t             int_iq   [0:INT_IQ_N-1];
    logic [INT_IQ_N-1:0] iq_older [0:INT_IQ_N-1]; // iq_older[i][j] = 1 iff entry j is older than i

    typedef enum logic [1:0] {
        FIQ_FAST = 2'd0,
        FIQ_FMA  = 2'd1,
        FIQ_CVT  = 2'd2,
        FIQ_DIV  = 2'd3
    } fp_iq_fu_t;

    typedef struct packed {
        logic             valid;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        fp_iq_fu_t        fu;
        fpu_op_t          fpu_op;
        fpu_sub_t         fpu_sub;
        logic             fpu_double;
        logic [2:0]       fpu_rm;
        logic [4:0]       imm5;
        logic             use_rs1;
        logic             rs1_fp;
        logic [P_W-1:0]   prs1;
        logic             rdy1;
        logic             use_rs2;
        logic             rs2_fp;
        logic [P_W-1:0]   prs2;
        logic             rdy2;
        logic             use_rs3;
        logic [P_W-1:0]   prs3;
        logic             rdy3;
        logic             rd_write;
        logic             rd_fp;
        logic [P_W-1:0]   prd;
    } fp_iq_t;

    fp_iq_t fp_iq [0:FP_IQ_N-1];

    typedef struct packed {
        logic             valid;
        logic             wait_head;
        logic [SQ_N-1:0]  wait_sq_mask;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        lsu_op_t          lsu_op;
        logic [P_W-1:0]   prs1;
        logic             rdy1;
        logic [31:0]      imm;
        logic             rd_write;
        logic             rd_fp;
        logic [P_W-1:0]   prd;
        logic [SQ_N-1:0]  sq_mask;
    } ld_q_t;

    ld_q_t           ld_q [0:LD_Q_N-1];
    logic [LD_W-1:0] ld_head;
    logic [LD_W-1:0] ld_tail;
    logic [LD_W:0]   ld_count;

    typedef struct packed {
        logic             valid;
        logic             addr_valid;
        logic             committed;
        logic             sent_uncached;
        logic             is_ram;
        logic             misaligned;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        lsu_op_t          lsu_op;
        logic [P_W-1:0]   prs1;
        logic             rdy1;
        logic [P_W-1:0]   prs2;
        logic             rdy2;
        logic             rs2_fp;
        logic [31:0]      imm;
        logic [31:0]      addr;
        logic [7:0]       be;
        logic [63:0]      aligned_wdata;
    } sq_entry_t;

    sq_entry_t       sq [0:SQ_N-1];
    logic [SQ_W-1:0] sq_head;
    logic [SQ_W-1:0] sq_tail;
    logic [SQ_W:0]   sq_count;

    // =========================================================================
    // Pipeline Stage Registers: EX0, EX1, EX_LSU, EX_FP, WB0, WB1, LSU_WB
    // =========================================================================
    typedef struct packed {
        logic             valid;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        int_iq_fu_t       fu;
        logic [5:0]       op_code;
        logic             use_imm;
        logic [31:0]      imm;
        logic [31:0]      pc;
        logic [31:0]      next_seq_pc;
        logic [CP_W-1:0]  cp_id;
        logic             rd_write;
        logic [P_W-1:0]   prd;
        logic [31:0]      rs1_raw;
        logic [31:0]      rs2_raw;
        logic             rs1_fwd0;
        logic             rs1_fwd1;
        logic             rs2_fwd0;
        logic             rs2_fwd1;
    } ex_int_t;

    typedef struct packed {
        logic             valid;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        int_iq_fu_t       fu;
        logic [5:0]       op_code;
        logic             use_imm;
        logic [31:0]      imm;
        logic             rd_write;
        logic [P_W-1:0]   prd;
        logic [31:0]      rs1_raw;
        logic [31:0]      rs2_raw;
        logic             rs1_fwd0;
        logic             rs1_fwd1;
        logic             rs2_fwd0;
        logic             rs2_fwd1;
    } ex_int1_t;

    ex_int_t  ex0;
    ex_int1_t ex1;

    logic             wb0_v;
    logic [P_W-1:0]   wb0_prd;
    logic [31:0]      wb0_val;

    logic             wb1_v;
    logic [P_W-1:0]   wb1_prd;
    logic [31:0]      wb1_val;

    typedef struct packed {
        logic             valid;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        lsu_op_t          lsu_op;
        logic [31:0]      imm;
        logic             rd_write;
        logic             rd_fp;
        logic [P_W-1:0]   prd;
        logic [SQ_N-1:0]  sq_mask;
        logic [31:0]      rs1_raw;
        logic             rs1_fwd0;
        logic             rs1_fwd1;
    } ex_lsu_t;

    ex_lsu_t ex_lsu;

    typedef struct packed {
        logic             valid;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        logic [SQ_W-1:0]  sq_idx;
        lsu_op_t          lsu_op;
        logic [31:0]      imm;
        logic             rs2_fp;
        logic [31:0]      rs1_raw;
        logic [31:0]      rs2_i_raw;
        logic [63:0]      rs2_f_raw;
        logic             rs1_fwd0;
        logic             rs1_fwd1;
        logic             rs2_fwd0;
        logic             rs2_fwd1;
    } ex_st_t;

    ex_st_t ex_st;
    logic   lsu_miss_wait;

    // Outstanding D-cache transaction tracking (cacheable load, uncached load/store, or cacheable store ack).
    logic             lsu_out_valid;
    logic             lsu_out_squashed;
    logic             lsu_out_is_cst;   // committed cacheable store fast-ack
    logic             lsu_out_is_ust;   // uncached MMIO store at ROB head
    logic [N_CP-1:0]  lsu_out_bmask;
    logic [ROB_W-1:0] lsu_out_rob_idx;
    lsu_op_t          lsu_out_op;
    logic [31:0]      lsu_out_addr;
    logic             lsu_out_rd_write;
    logic             lsu_out_rd_fp;
    logic [P_W-1:0]   lsu_out_prd;

    // Registered LSU writeback stage (breaks dcache -> RAM64M write path!).
    logic             lsu_wb_v;
    logic             lsu_wb_fp;
    logic [P_W-1:0]   lsu_wb_prd;
    logic [63:0]      lsu_wb_val;

    typedef struct packed {
        logic             valid;
        logic [N_CP-1:0]  bmask;
        logic [ROB_W-1:0] rob_idx;
        fp_iq_fu_t        fu;
        fpu_op_t          fpu_op;
        fpu_sub_t         fpu_sub;
        logic             fpu_double;
        logic [2:0]       fpu_rm;
        logic [4:0]       imm5;
        logic             rs1_fp;
        logic             rs2_fp;
        logic             rd_write;
        logic             rd_fp;
        logic [P_W-1:0]   prd;
        logic [63:0]      a_raw;
        logic [63:0]      b_raw;
        logic [63:0]      c_raw;
        logic             a_fwd0;
        logic             a_fwd1;
        logic             b_fwd0;
        logic             b_fwd1;
    } ex_fp_t;

    ex_fp_t ex_fp;

    // Shadow bmask pipes for pipelined multi-cycle units (no modification to verified units!).
    typedef struct packed {
        logic             valid;
        logic [N_CP-1:0]  bmask;
        logic             rd_write;
        logic             rd_fp;
        logic [P_W-1:0]   prd;
    } sh_stage_t;

    sh_stage_t mul_sh [0:1];
    sh_stage_t ffast_sh;

    // 1-entry holding register for local FPU_FAST if it collides with a shared-pool response.
    logic             ffast_hold_v;
    logic [N_CP-1:0]  ffast_hold_bmask;
    logic [63:0]      ffast_hold_res;
    logic [4:0]       ffast_hold_fl;
    logic [TAG_W-1:0] ffast_hold_tag;

    // Pipelined Shared FPU/DIV pool offload (FMA, CVT, FDIV/FSQRT, INT_DIV) with
    // 8-entry tag table + 1-entry request skid buffer for 1.00 FMA/cycle throughput!
    localparam int SFPU_N = 8;
    localparam int SFPU_W = 3;

    typedef struct packed {
        logic             valid;
        logic             squashed;
        logic             is_fpu;
        logic [N_CP-1:0]  bmask;
        logic             rd_write;
        logic             rd_fp;
        logic [P_W-1:0]   prd;
        logic [ROB_W-1:0] rob_idx;
    } sfpu_tab_t;

    sfpu_tab_t         sfpu_tab [0:SFPU_N-1];
    logic              sfpu_free_v;
    logic [SFPU_W-1:0] sfpu_free_id;
    logic [3:0]        sfpu_free_cnt_r;
    logic              sfpu_any_valid;

    logic              sfpu_req_v_r;
    logic [2:0]        sfpu_req_unit_r;
    logic [4:0]        sfpu_req_op_r;
    logic [2:0]        sfpu_req_sub_r;
    logic              sfpu_req_dbl_r;
    logic [2:0]        sfpu_req_rm_r;
    logic [63:0]       sfpu_req_a_r;
    logic [63:0]       sfpu_req_b_r;
    logic [63:0]       sfpu_req_c_r;
    logic [SFPU_W-1:0] sfpu_req_id_r;

    always_comb begin
        sfpu_free_v  = 1'b0;
        sfpu_free_id = '0;
        for (int k = SFPU_N - 1; k >= 0; k--) begin
            if (!sfpu_tab[k].valid) begin
                sfpu_free_v  = 1'b1;
                sfpu_free_id = SFPU_W'(k);
            end
        end
    end
    assign sfpu_any_valid = (sfpu_free_cnt_r != 4'(SFPU_N));

    assign fpu_req_valid = sfpu_req_v_r;
    assign fpu_req_unit  = sfpu_req_unit_r;
    assign fpu_req_op    = sfpu_req_op_r;
    assign fpu_req_sub   = sfpu_req_sub_r;
    assign fpu_req_dbl   = sfpu_req_dbl_r;
    assign fpu_req_rm    = sfpu_req_rm_r;
    assign fpu_req_a     = sfpu_req_a_r;
    assign fpu_req_b     = sfpu_req_b_r;
    assign fpu_req_c     = sfpu_req_c_r;
    assign fpu_req_tag   = {8'd0, sfpu_req_id_r};

    // Serialized CSR / Atomic (LR/SC/AMO) helper (1-cycle registered operand capture).
    logic             ser_latched;
    logic             ser_misaligned_r;
    logic             ser_atom_ready_r;
    logic [31:0]      ser_rs1_v;
    logic [31:0]      ser_rs2_v;
    logic             ser_latch_now;

    logic             atom_active;
    logic             atom_pop_r;
    logic             atom_err_r;
    logic             atom_fe_flush_r;
    lsu_op_t          atom_op;
    logic [31:0]      atom_pc;
    logic [31:0]      atom_next_pc;
    logic [31:0]      atom_raw_instr;
    logic [31:0]      atom_addr;
    logic [31:0]      atom_wdata32;
    logic             atom_rd_write;
    logic [4:0]       atom_rd;
    logic [P_W-1:0]   atom_prd;

    // =========================================================================
    // Execution Unit Instances
    // =========================================================================
    logic [31:0] ex0_a, ex0_b, alu0_res;
    logic [31:0] ex1_a, ex1_b, alu1_res;

    assign ex0_a = ex0.rs1_fwd0 ? wb0_val : (ex0.rs1_fwd1 ? wb1_val : ex0.rs1_raw);
    assign ex0_b = ex0.rs2_fwd0 ? wb0_val : (ex0.rs2_fwd1 ? wb1_val : ex0.rs2_raw);

    assign ex1_a = ex1.rs1_fwd0 ? wb0_val : (ex1.rs1_fwd1 ? wb1_val : ex1.rs1_raw);
    assign ex1_b = ex1.rs2_fwd0 ? wb0_val : (ex1.rs2_fwd1 ? wb1_val : ex1.rs2_raw);

    phoenix_alu u_alu0 (
        .op    (alu_op_t'(ex0.op_code)),
        .a     (ex0_a),
        .b     (ex0.use_imm ? ex0.imm : ex0_b),
        .pc    (ex0.pc),
        .result(alu0_res)
    );

    phoenix_alu u_alu1 (
        .op    (alu_op_t'(ex1.op_code)),
        .a     (ex1_a),
        .b     (ex1.use_imm ? ex1.imm : ex1_b),
        .pc    (32'd0),
        .result(alu1_res)
    );

    // Branch Resolution on Pipe 0 (EX0)
    logic        br_valid;
    logic        br_taken;
    logic [31:0] br_target;
    logic        br_is_cond;
    logic        br_is_indir;

    always_comb begin
        cp_meta_t cpm;
        cpm         = cp[ex0.cp_id];
        br_valid    = ex0.valid && (ex0.fu == IQ_BR);
        br_taken    = 1'b0;
        br_is_cond  = 1'b0;
        br_is_indir = 1'b0;
        br_target   = ex0.pc + ex0.imm;

        case (branch_op_t'(ex0.op_code[3:0]))
            BR_BEQ:  begin br_is_cond = 1'b1; br_taken = (ex0_a == ex0_b); end
            BR_BNE:  begin br_is_cond = 1'b1; br_taken = (ex0_a != ex0_b); end
            BR_BLT:  begin br_is_cond = 1'b1; br_taken = ($signed(ex0_a) <  $signed(ex0_b)); end
            BR_BGE:  begin br_is_cond = 1'b1; br_taken = ($signed(ex0_a) >= $signed(ex0_b)); end
            BR_BLTU: begin br_is_cond = 1'b1; br_taken = (ex0_a <  ex0_b); end
            BR_BGEU: begin br_is_cond = 1'b1; br_taken = (ex0_a >= ex0_b); end
            BR_JAL:  begin br_taken = 1'b1; end
            BR_JALR: begin br_taken = 1'b1; br_is_indir = 1'b1; br_target = (ex0_a + ex0.imm) & 32'hffff_fffe; end
            default: begin end
        endcase

        br_cp_id      = ex0.cp_id;
        br_correct_pc = br_taken ? br_target : ex0.next_seq_pc;
        br_mispredict = br_valid &&
                        ((br_taken != cpm.bp.pred_taken) ||
                         (br_taken && (br_target != cpm.bp.pred_target)));
        br_resolve_ok = br_valid && !br_mispredict;

        bpu_upd              = '0;
        bpu_upd.valid        = br_valid && !full_flush;
        bpu_upd.pc           = ex0.pc;
        bpu_upd.is_cond      = br_is_cond;
        bpu_upd.is_call      = cpm.is_call;
        bpu_upd.is_ret       = cpm.is_ret;
        bpu_upd.is_indir     = br_is_indir;
        bpu_upd.taken        = br_taken;
        bpu_upd.pred_hit     = cpm.bp.pred_hit;
        bpu_upd.pred_taken   = cpm.bp.pred_taken;
        bpu_upd.target       = br_target;
        bpu_upd.next_seq_pc  = ex0.next_seq_pc;
        bpu_upd.mispredict   = br_mispredict;
        bpu_upd.ghr_snapshot = cpm.bp.ghr_snapshot;
        bpu_upd.ras_tos      = cpm.bp.ras_tos;
        bpu_upd.tage_prov    = cpm.bp.tage_prov;
        bpu_upd.pred_ctr     = cpm.bp.pred_ctr;
    end

    // Helper: does a given bmask get squashed by br_mispredict or full_flush this cycle?
    function automatic logic is_br_squashed(input logic [N_CP-1:0] bm);
        return br_mispredict && bm[br_cp_id];
    endfunction

    function automatic logic is_squashed(input logic [N_CP-1:0] bm);
        return full_flush || (br_mispredict && bm[br_cp_id]);
    endfunction

    function automatic logic [N_CP-1:0] clear_bm(input logic [N_CP-1:0] bm);
        logic [N_CP-1:0] r;
        r = bm;
        if (br_resolve_ok) begin
            r[br_cp_id] = 1'b0;
        end
        return r;
    endfunction

    // Multi-cycle Integer MUL & DIV (launched from EX1)
    logic               mul_in_v;
    logic [TAG_W-1:0]   mul_in_tag;
    logic               mul_out_v;
    logic [31:0]        mul_out_res;
    logic [TAG_W-1:0]   mul_out_tag;

    assign mul_in_v   = ex1.valid && (ex1.fu == IQ_MUL) && !is_squashed(ex1.bmask);
    assign mul_in_tag = {ex1.rd_write, 1'b0, ex1.prd, ex1.rob_idx};

    phoenix_mul #(.TAG_W(TAG_W)) u_mul (
        .clk       (clk),
        .n_rst     (n_rst),
        .flush     (full_flush),
        .valid_in  (mul_in_v),
        .op_in     (mul_op_t'(ex1.op_code[1:0])),
        .a_in      (ex1_a),
        .b_in      (ex1_b),
        .tag_in    (mul_in_tag),
        .valid_out (mul_out_v),
        .result_out(mul_out_res),
        .tag_out   (mul_out_tag)
    );

    logic sfpu_launch_div;
    logic sfpu_launch_fma;
    logic sfpu_launch_cvt;
    logic sfpu_launch_fdiv;
    logic sfpu_launch;

    assign sfpu_launch_div  = ex1.valid && (ex1.fu == IQ_DIV) && !is_squashed(ex1.bmask);
    assign sfpu_launch_fma  = ex_fp.valid && (ex_fp.fu == FIQ_FMA) && !is_squashed(ex_fp.bmask);
    assign sfpu_launch_cvt  = ex_fp.valid && (ex_fp.fu == FIQ_CVT) && !is_squashed(ex_fp.bmask);
    assign sfpu_launch_fdiv = ex_fp.valid && (ex_fp.fu == FIQ_DIV) && !is_squashed(ex_fp.bmask);
    assign sfpu_launch      = sfpu_launch_div || sfpu_launch_fma || sfpu_launch_cvt || sfpu_launch_fdiv;

    // Local 1-cycle FPU_FAST unit (FMA, CVT, FDIV/FSQRT, INT_DIV offload to shared pool)
    logic [63:0] ex_fp_a, ex_fp_b;
    assign ex_fp_a = ex_fp.rs1_fp ? ex_fp.a_raw
                   : {32'd0, (ex_fp.a_fwd0 ? wb0_val : (ex_fp.a_fwd1 ? wb1_val : ex_fp.a_raw[31:0]))};
    assign ex_fp_b = ex_fp.rs2_fp ? ex_fp.b_raw
                   : {32'd0, (ex_fp.b_fwd0 ? wb0_val : (ex_fp.b_fwd1 ? wb1_val : ex_fp.b_raw[31:0]))};

    logic               ffast_in_v;
    logic [TAG_W-1:0]   fp_in_tag;
    logic               ffast_out_v;
    logic [63:0]        ffast_out_res;
    logic [4:0]         ffast_out_fl;
    logic [TAG_W-1:0]   ffast_out_tag;

    assign ffast_in_v = ex_fp.valid && (ex_fp.fu == FIQ_FAST) && !is_squashed(ex_fp.bmask);
    assign fp_in_tag  = {ex_fp.rd_write, ex_fp.rd_fp, ex_fp.prd, ex_fp.rob_idx};

    phoenix_fpu_fast #(.TAG_W(TAG_W)) u_fpu_fast (
        .clk         (clk),
        .n_rst       (n_rst),
        .flush       (full_flush),
        .valid_in    (ffast_in_v),
        .op_in       (ex_fp.fpu_op),
        .is_double_in(ex_fp.fpu_double),
        .a_in        (ex_fp_a),
        .b_in        (ex_fp_b),
        .imm5_in     (ex_fp.imm5),
        .tag_in      (fp_in_tag),
        .valid_out   (ffast_out_v),
        .result_out  (ffast_out_res),
        .fflags_out  (ffast_out_fl),
        .tag_out     (ffast_out_tag)
    );

    // =========================================================================
    // Pipe 2a (Load AGU + SQ Forwarding) & Pipe 2b (Parallel Store AGU)
    // =========================================================================
    logic [31:0] ex_lsu_base;
    logic [31:0] ex_lsu_addr;
    logic        ex_lsu_misalign;
    logic        ex_lsu_is_ram;
    logic [7:0]  ex_lsu_be;

    logic [31:0] ex_st_base;
    logic [31:0] ex_st_rs2_i;
    logic [31:0] ex_st_addr;
    logic        ex_st_misalign;
    logic        ex_st_is_ram;
    logic [7:0]  ex_st_be;
    logic [63:0] ex_st_raw_wdata;
    logic [63:0] ex_st_aligned_wdata;
    logic        ex_st_live;

    logic [7:0]      sq_fwd_mask;
    logic [63:0]     sq_fwd_data;
    logic [SQ_N-1:0] sq_overlap_mask;

    logic        ex_lsu_live;
    logic        dc_load_returning;
    logic        ex_ld_misalign;
    logic        ex_ld_sq_full_hit;
    logic        ex_ld_sq_partial;
    logic        ex_ld_wait_head;
    logic        ex_ld_to_dc;
    logic        ex_st_agu_ok;
    logic [63:0] ex_ld_sq_extracted;

    assign ex_lsu_base       = ex_lsu.rs1_fwd0 ? wb0_val : (ex_lsu.rs1_fwd1 ? wb1_val : ex_lsu.rs1_raw);
    assign ex_lsu_addr       = ex_lsu_base + ex_lsu.imm;
    assign ex_lsu_misalign   = lsu_is_misaligned(ex_lsu.lsu_op, ex_lsu_addr);
    assign ex_lsu_is_ram     = addr_is_ram(ex_lsu_addr);
    assign ex_lsu_be         = op_be(ex_lsu.lsu_op, ex_lsu_addr[2:0]);
    // ex_lsu.valid implies !all_ooo_empty, so only cm0_trap_r or branch mispredict can squash it.
    assign ex_lsu_live       = ex_lsu.valid && !cm0_trap_r && !is_br_squashed(ex_lsu.bmask);
    assign dc_load_returning = lsu_out_valid && !lsu_out_is_cst && !lsu_out_is_ust && !lsu_out_squashed;

    assign ex_st_base          = ex_st.rs1_fwd0 ? wb0_val : (ex_st.rs1_fwd1 ? wb1_val : ex_st.rs1_raw);
    assign ex_st_rs2_i         = ex_st.rs2_fwd0 ? wb0_val : (ex_st.rs2_fwd1 ? wb1_val : ex_st.rs2_i_raw);
    assign ex_st_addr          = ex_st_base + ex_st.imm;
    assign ex_st_misalign      = lsu_is_misaligned(ex_st.lsu_op, ex_st_addr);
    assign ex_st_is_ram        = addr_is_ram(ex_st_addr);
    assign ex_st_be            = op_be(ex_st.lsu_op, ex_st_addr[2:0]);
    assign ex_st_raw_wdata     = ex_st.rs2_fp ? ex_st.rs2_f_raw : {32'd0, ex_st_rs2_i};
    assign ex_st_aligned_wdata = align_store_data(ex_st.lsu_op, ex_st_raw_wdata);
    assign ex_st_live          = ex_st.valid && !is_squashed(ex_st.bmask);
    assign ex_st_agu_ok        = ex_st_live;

    always_comb begin
        sq_fwd_mask     = 8'h00;
        sq_fwd_data     = 64'd0;
        sq_overlap_mask = '0;
        for (int k = 0; k < SQ_N; k++) begin
            logic [SQ_W-1:0] idx;
            idx = sq_head + SQ_W'(k);
            if (sq[idx].valid && ex_lsu.sq_mask[idx] && sq[idx].addr_valid &&
                (sq[idx].addr[31:3] == ex_lsu_addr[31:3])) begin
                sq_overlap_mask[idx] = 1'b1;
                for (int b = 0; b < 8; b++) begin
                    if (sq[idx].be[b]) begin
                        sq_fwd_mask[b]        = 1'b1;
                        sq_fwd_data[8*b +: 8] = sq[idx].aligned_wdata[8*b +: 8];
                    end
                end
            end
        end

        ex_ld_sq_extracted = extract_load_data(ex_lsu.lsu_op, ex_lsu_addr[2:0], sq_fwd_data);

        ex_ld_misalign    = ex_lsu_live && ex_lsu_misalign;
        ex_ld_sq_full_hit = ex_lsu_live && !ex_lsu_misalign && ex_lsu_is_ram &&
                            ((ex_lsu_be & ~sq_fwd_mask) == 8'h00) && !dc_load_returning;
        ex_ld_sq_partial  = ex_lsu_live && !ex_lsu_misalign && ex_lsu_is_ram &&
                            ((ex_lsu_be & sq_fwd_mask) != 8'h00) && ((ex_lsu_be & ~sq_fwd_mask) != 8'h00);
        ex_ld_wait_head   = ex_lsu_live && !ex_lsu_misalign && !ex_lsu_is_ram &&
                            !((ex_lsu.rob_idx == rob_head) && ((ex_lsu.sq_mask & sq_valid_mask) == '0) && dc_sb_empty && !lsu_out_valid);
        ex_ld_to_dc       = ex_lsu_live && !ex_lsu_misalign &&
                            ((ex_lsu_is_ram && ((ex_lsu_be & sq_fwd_mask) == 8'h00)) ||
                             (!ex_lsu_is_ram && (ex_lsu.rob_idx == rob_head) && ((ex_lsu.sq_mask & sq_valid_mask) == '0) && dc_sb_empty && !lsu_out_valid));
    end

    // D-cache request arbitration:
    //   1. Serialized Atomic launch (when backend empty)
    //   2. Uncached MMIO store at ROB head (when sq_head ready & dc_sb_empty)
    //   3. Committed cacheable store drain when SQ nearly full (sq_count >= 5)
    //   4. Load from EX_LSU (cacheable non-overlapping or ROB-head uncached)
    //   5. Committed cacheable store drain from SQ head
    logic        atom_launch_req;
    lsu_op_t     atom_launch_op;
    logic [31:0] atom_launch_addr;
    logic [63:0] atom_launch_wdata;

    logic        sq_uncached_ready;
    logic        sq_committed_ready;
    logic        dc_take_atom;
    logic        dc_take_ust;
    logic        dc_take_cst;
    logic        dc_take_ld;
    logic        dc_slot_free;

    assign dc_slot_free       = !lsu_out_valid || dc_resp_valid;
    assign sq_uncached_ready  = sq[sq_head].valid && sq[sq_head].addr_valid && !sq[sq_head].is_ram &&
                                !sq[sq_head].misaligned && !sq[sq_head].sent_uncached &&
                                (sq[sq_head].rob_idx == rob_head) && !lsu_out_valid && !atom_active &&
                                dc_sb_empty && !cm0_trap_r;
    assign sq_committed_ready = sq[sq_head].valid && sq[sq_head].committed && !atom_active && dc_slot_free;

    always_comb begin
        dc_take_atom  = 1'b0;
        dc_take_ust   = 1'b0;
        dc_take_cst   = 1'b0;
        dc_take_ld    = 1'b0;
        dc_req_valid  = 1'b0;
        dc_req_op     = ex_lsu.lsu_op;
        dc_req_addr   = ex_lsu_addr;
        dc_req_wdata  = 64'd0;

        if (atom_launch_req) begin
            dc_take_atom = dc_req_ready;
            dc_req_valid = 1'b1;
            dc_req_op    = atom_launch_op;
            dc_req_addr  = atom_launch_addr;
            dc_req_wdata = atom_launch_wdata;
        end
        else if (sq_uncached_ready) begin
            dc_take_ust  = dc_req_ready;
            dc_req_valid = 1'b1;
            dc_req_op    = sq[sq_head].lsu_op;
            dc_req_addr  = sq[sq_head].addr;
            dc_req_wdata = sq[sq_head].aligned_wdata;
        end
        else if (sq_committed_ready) begin
            dc_take_cst  = dc_req_ready;
            dc_req_valid = 1'b1;
            dc_req_op    = sq[sq_head].lsu_op;
            dc_req_addr  = sq[sq_head].addr;
            dc_req_wdata = sq[sq_head].aligned_wdata;
        end
        else if (ex_ld_to_dc && dc_slot_free) begin
            dc_take_ld   = dc_req_ready;
            dc_req_valid = 1'b1;
        end
    end

    // =========================================================================
    // Writeback Arbitration & Wakeup Signals
    // =========================================================================
    logic              mul_out_ok;
    logic              ffast_out_ok, ffast_hold_ok;
    logic [SFPU_W-1:0] sfpu_rid;
    sfpu_tab_t         sfpu_rent;
    logic              sfpu_resp_nosq;
    logic              sfpu_resp_ok;
    logic              ffast_out_nosq;
    logic              ffast_is_fp, ffast_hold_is_fp;

    assign mul_out_ok       = mul_out_v   && mul_sh[1].valid && !is_squashed(mul_sh[1].bmask);
    assign ffast_out_nosq   = ffast_out_v && ffast_sh.valid;
    assign ffast_out_ok     = ffast_out_nosq                 && !is_squashed(ffast_sh.bmask);
    assign ffast_hold_ok    = ffast_hold_v                   && !is_squashed(ffast_hold_bmask);
    assign sfpu_rid         = fpu_resp_tag[SFPU_W-1:0];
    assign sfpu_rent        = sfpu_tab[sfpu_rid];
    assign sfpu_resp_nosq   = fpu_resp_valid && sfpu_rent.valid && !sfpu_rent.squashed;
    assign sfpu_resp_ok     = sfpu_resp_nosq && !is_squashed(sfpu_rent.bmask);
    assign ffast_is_fp      = ffast_out_tag[11];
    assign ffast_hold_is_fp = ffast_hold_tag[11];

    logic p1_take_wb1, p1_take_mul;
    logic p3_take_sfpu, p3_take_ffast_hold, p3_take_ffast;
    logic fp1_take_sfpu, fp1_take_ffast_hold, fp1_take_ffast;
    logic p3_take_sfpu_nosq, p3_take_ffast_hold_nosq, p3_take_ffast_nosq;
    logic fp1_take_sfpu_nosq, fp1_take_ffast_hold_nosq, fp1_take_ffast_nosq;

    logic             csr_wb_en;
    logic [P_W-1:0]   csr_wb_prd;
    logic [31:0]      csr_wb_val;

    assign p1_take_wb1 = wb1_v;
    assign p1_take_mul = !p1_take_wb1 && mul_out_ok;

    // Shared pool responses always take priority #1 (decoupled from br_mispredict on
    // PRF write & wakeup so wb0_val -> br_mispredict never feeds IQ wakeup CAMs);
    // local FPU_FAST latches into ffast_hold for 1 cycle on the rare collision.
    assign p3_take_sfpu_nosq       = sfpu_resp_nosq && !sfpu_rent.rd_fp;
    assign p3_take_ffast_hold_nosq = !p3_take_sfpu_nosq && ffast_hold_v && !ffast_hold_is_fp;
    assign p3_take_ffast_nosq      = !p3_take_sfpu_nosq && !ffast_hold_v && ffast_out_nosq && !ffast_is_fp;

    assign fp1_take_sfpu_nosq       = sfpu_resp_nosq && sfpu_rent.rd_fp;
    assign fp1_take_ffast_hold_nosq = !fp1_take_sfpu_nosq && ffast_hold_v && ffast_hold_is_fp;
    assign fp1_take_ffast_nosq      = !fp1_take_sfpu_nosq && !ffast_hold_v && ffast_out_nosq && ffast_is_fp;

    assign p3_take_sfpu       = p3_take_sfpu_nosq       && !is_squashed(sfpu_rent.bmask);
    assign p3_take_ffast_hold = p3_take_ffast_hold_nosq && !is_squashed(ffast_hold_bmask);
    assign p3_take_ffast      = p3_take_ffast_nosq      && !is_squashed(ffast_sh.bmask);

    assign fp1_take_sfpu       = fp1_take_sfpu_nosq       && !is_squashed(sfpu_rent.bmask);
    assign fp1_take_ffast_hold = fp1_take_ffast_hold_nosq && !is_squashed(ffast_hold_bmask);
    assign fp1_take_ffast      = fp1_take_ffast_nosq      && !is_squashed(ffast_sh.bmask);

    // Drive Int PRF write ports (4 ports) and FP PRF write ports (2 ports).
    always_comb begin
        int_wen   = 4'b0000;
        int_waddr = '0;
        int_wdata = '0;

        // Int W0: Pipe 0 WB0
        if (wb0_v && wb0_prd != '0) begin
            int_wen[0]   = 1'b1;
            int_waddr[0] = wb0_prd;
            int_wdata[0] = wb0_val;
        end

        // Int W1: Pipe 1 WB1 / MUL
        if (p1_take_wb1 && wb1_prd != '0) begin
            int_wen[1]   = 1'b1;
            int_waddr[1] = wb1_prd;
            int_wdata[1] = wb1_val;
        end
        else if (p1_take_mul && mul_out_tag[12] && mul_out_tag[10:5] != '0) begin
            int_wen[1]   = 1'b1;
            int_waddr[1] = mul_out_tag[10:5];
            int_wdata[1] = mul_out_res;
        end

        // Int W2: Registered LSU load WB (also handles registered CSR & atomic WB)
        if (lsu_wb_v && !lsu_wb_fp && lsu_wb_prd != '0) begin
            int_wen[2]   = 1'b1;
            int_waddr[2] = lsu_wb_prd;
            int_wdata[2] = lsu_wb_val[31:0];
        end

        // Int W3: Shared Pool (CVT_int, INT_DIV) > FPU_FAST_int
        if (p3_take_sfpu && sfpu_rent.rd_write && sfpu_rent.prd != '0) begin
            int_wen[3]   = 1'b1;
            int_waddr[3] = sfpu_rent.prd;
            int_wdata[3] = fpu_resp_data[31:0];
        end
        else if (p3_take_ffast_hold && ffast_hold_tag[12] && ffast_hold_tag[10:5] != '0) begin
            int_wen[3]   = 1'b1;
            int_waddr[3] = ffast_hold_tag[10:5];
            int_wdata[3] = ffast_hold_res[31:0];
        end
        else if (p3_take_ffast && ffast_out_tag[12] && ffast_out_tag[10:5] != '0) begin
            int_wen[3]   = 1'b1;
            int_waddr[3] = ffast_out_tag[10:5];
            int_wdata[3] = ffast_out_res[31:0];
        end

        // FP W0: LSU FP Load WB
        fp_wen   = 2'b00;
        fp_waddr = '0;
        fp_wdata = '0;

        if (lsu_wb_v && lsu_wb_fp) begin
            fp_wen[0]   = 1'b1;
            fp_waddr[0] = lsu_wb_prd;
            fp_wdata[0] = lsu_wb_val;
        end

        // FP W1: Shared Pool (FMA, CVT_fp, FDIV/FSQRT) > FPU_FAST_fp
        if (fp1_take_sfpu && sfpu_rent.rd_write) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = sfpu_rent.prd;
            fp_wdata[1] = fpu_resp_data;
        end
        else if (fp1_take_ffast_hold && ffast_hold_tag[12]) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = ffast_hold_tag[10:5];
            fp_wdata[1] = ffast_hold_res;
        end
        else if (fp1_take_ffast && ffast_out_tag[12]) begin
            fp_wen[1]   = 1'b1;
            fp_waddr[1] = ffast_out_tag[10:5];
            fp_wdata[1] = ffast_out_res;
        end
    end

    // =========================================================================
    // 5-Wide OoO Issue Selection (Parallel P0/P1, Decoupled from Branch/Flush)
    // =========================================================================
    logic                   p0_sel_v, p1_sel_v, p2_ld_sel_v, p2_st_sel_v, p3_sel_v;
    logic [IQ_W-1:0]        p0_sel_idx, p1_sel_idx;
    logic [LD_W-1:0]        ld_pick_idx;
    logic [SQ_W-1:0]        p2_st_sel_idx;
    logic [FIQ_W-1:0]       p3_sel_idx;
    logic                   sfpu_unit_busy;
    logic                   int_iq_has_div;
    logic                   p1_alu_blocked;

    // Pure-FF busy check (decoupled from full_flush/br_mispredict and sfpu_tab scan):
    // allow continuous 1.0 FMA/cycle launch; stall new offloaded issue only while a
    // non-FMA op is in ex/sfpu_req or tag table has insufficient free slots.
    logic sfpu_ex_v;
    logic sfpu_ex_nonfma;
    assign sfpu_ex_v      = (ex1.valid && ex1.fu == IQ_DIV) ||
                            (ex_fp.valid && (ex_fp.fu == FIQ_FMA || ex_fp.fu == FIQ_CVT || ex_fp.fu == FIQ_DIV));
    assign sfpu_ex_nonfma = (ex1.valid && ex1.fu == IQ_DIV) ||
                            (ex_fp.valid && (ex_fp.fu == FIQ_CVT || ex_fp.fu == FIQ_DIV));

    assign sfpu_unit_busy = (sfpu_req_v_r && (sfpu_req_unit_r != 3'd0)) ||
                            sfpu_ex_nonfma ||
                            (sfpu_free_cnt_r <= (sfpu_ex_v ? 4'd1 : 4'd0));
    assign p1_alu_blocked = ex1.valid && (ex1.fu == IQ_MUL);
    assign ld_pick_idx    = ex_lsu.valid ? (ld_head + LD_W'(1)) : ld_head;

    // Helper: true iff an 8-bit mask has exactly one bit set (2 LUT6 levels).
    function automatic logic is_onehot8(input logic [7:0] m);
        logic lo1, hi1, lo0, hi0;
        lo0 = (m[3:0] == 4'b0000);
        hi0 = (m[7:4] == 4'b0000);
        lo1 = (m[3:0] == 4'b0001) || (m[3:0] == 4'b0010) || (m[3:0] == 4'b0100) || (m[3:0] == 4'b1000);
        hi1 = (m[7:4] == 4'b0001) || (m[7:4] == 4'b0010) || (m[7:4] == 4'b0100) || (m[7:4] == 4'b1000);
        return (lo1 && hi0) || (lo0 && hi1);
    endfunction

    // Pipe 0 (oldest BR else oldest ALU) and Pipe 1 (oldest MUL/DIV else 2nd-oldest ALU,
    // or oldest ALU when Pipe 0 took a branch) run 100% in parallel!
    always_comb begin
        logic [INT_IQ_N-1:0] rdy;
        logic [INT_IQ_N-1:0] rdy_br;
        logic [INT_IQ_N-1:0] rdy_alu;
        logic [INT_IQ_N-1:0] rdy_p1_mc;
        logic [INT_IQ_N-1:0] older_alu;
        logic                has_br;
        logic                has_p1_mc;

        p0_sel_v       = 1'b0;
        p0_sel_idx     = '0;
        p1_sel_v       = 1'b0;
        p1_sel_idx     = '0;
        int_iq_has_div = 1'b0;
        older_alu      = '0;

        for (int i = 0; i < INT_IQ_N; i++) begin
            rdy[i]       = int_iq[i].valid &&
                           (!int_iq[i].use_rs1 || int_iq[i].rdy1) &&
                           (!int_iq[i].use_rs2 || int_iq[i].rdy2);
            rdy_br[i]    = rdy[i] && (int_iq[i].fu == IQ_BR);
            rdy_alu[i]   = rdy[i] && (int_iq[i].fu == IQ_ALU);
            rdy_p1_mc[i] = rdy[i] &&
                           ((int_iq[i].fu == IQ_MUL) ||
                            (int_iq[i].fu == IQ_DIV && !sfpu_unit_busy));
            if (int_iq[i].valid && (int_iq[i].fu == IQ_DIV)) begin
                int_iq_has_div = 1'b1;
            end
        end

        has_br    = |rdy_br;
        has_p1_mc = |rdy_p1_mc;

        // Pipe 0: oldest ready branch, else oldest ready ALU.
        for (int i = 0; i < INT_IQ_N; i++) begin
            if (has_br) begin
                if (rdy_br[i] && ((rdy_br & iq_older[i]) == '0)) begin
                    p0_sel_v   = 1'b1;
                    p0_sel_idx = IQ_W'(i);
                end
            end
            else begin
                if (rdy_alu[i] && ((rdy_alu & iq_older[i]) == '0)) begin
                    p0_sel_v   = 1'b1;
                    p0_sel_idx = IQ_W'(i);
                end
            end
        end

        // Pipe 1 (100% parallel with Pipe 0!):
        //   - If MUL/DIV ready: oldest ready MUL/DIV
        //   - Else if Pipe 0 took a branch: oldest ready non-AUIPC ALU
        //   - Else: exact 2nd-oldest ready non-AUIPC ALU (is_onehot8 of older ready ALUs!)
        for (int i = 0; i < INT_IQ_N; i++) begin
            if (has_p1_mc) begin
                if (rdy_p1_mc[i] && ((rdy_p1_mc & iq_older[i]) == '0)) begin
                    p1_sel_v   = 1'b1;
                    p1_sel_idx = IQ_W'(i);
                end
            end
            else if (!p1_alu_blocked && rdy_alu[i] && (int_iq[i].op_code != ALU_AUIPC)) begin
                older_alu = rdy_alu & iq_older[i];
                if (has_br ? (older_alu == '0) : is_onehot8(older_alu)) begin
                    p1_sel_v   = 1'b1;
                    p1_sel_idx = IQ_W'(i);
                end
            end
        end
    end

    // Pipe 2a (Pipelined 1.0 load/cycle FIFO LD_Q) & Pipe 2b (Parallel OoO SQ Store AGU).
    logic [SQ_N-1:0] sq_valid_mask;
    always_comb begin
        for (int k = 0; k < SQ_N; k++) begin
            sq_valid_mask[k] = sq[k].valid;
        end
    end

    always_comb begin
        ld_q_t           lp;
        logic            ld_pick_avail;
        logic            older_sq_addrs_ok;
        logic [SQ_W-1:0] idx;

        idx               = '0;
        lp                = ld_q[ld_pick_idx];
        ld_pick_avail     = ex_lsu.valid ? (ld_count >= (LD_W+1)'(2)) : (ld_count >= (LD_W+1)'(1));
        older_sq_addrs_ok = 1'b1;
        for (int k = 0; k < SQ_N; k++) begin
            if (lp.sq_mask[k] && sq[k].valid &&
                !(sq[k].addr_valid || (ex_st.valid && (ex_st.sq_idx == SQ_W'(k))))) begin
                older_sq_addrs_ok = 1'b0;
            end
        end

        p2_ld_sel_v = ld_pick_avail && lp.valid && lp.rdy1 &&
                      older_sq_addrs_ok &&
                      (!lp.wait_head || ((lp.rob_idx == rob_head) && ((lp.sq_mask & sq_valid_mask) == '0) && dc_sb_empty)) &&
                      ((lp.wait_sq_mask & sq_valid_mask) == '0) &&
                      !lsu_miss_wait && !atom_active;

        p2_st_sel_v   = 1'b0;
        p2_st_sel_idx = '0;
        if (!atom_active) begin
            for (int k = SQ_N - 1; k >= 0; k--) begin
                idx = sq_head + SQ_W'(k);
                if (sq[idx].valid && !sq[idx].addr_valid &&
                    sq[idx].rdy1 && sq[idx].rdy2 && !(ex_st.valid && (ex_st.sq_idx == idx))) begin
                    p2_st_sel_v   = 1'b1;
                    p2_st_sel_idx = idx;
                end
            end
        end
    end

    // Pipe 3 (FPU: 6-entry FP_IQ).
    always_comb begin
        logic st_uses_int_r6;
        st_uses_int_r6 = p2_st_sel_v && !sq[p2_st_sel_idx].rs2_fp;

        p3_sel_v   = 1'b0;
        p3_sel_idx = '0;

        for (int i = FP_IQ_N - 1; i >= 0; i--) begin
            logic rdy;
            logic sched_ok;
            logic port_ok;
            rdy = fp_iq[i].valid &&
                  (!fp_iq[i].use_rs1 || fp_iq[i].rdy1) &&
                  (!fp_iq[i].use_rs2 || fp_iq[i].rdy2) &&
                  (!fp_iq[i].use_rs3 || fp_iq[i].rdy3);
            case (fp_iq[i].fu)
                FIQ_FAST: sched_ok = !ffast_hold_v &&
                                     (!sfpu_any_valid || (!ffast_sh.valid && !(ex_fp.valid && (ex_fp.fu == FIQ_FAST))));
                FIQ_FMA,
                FIQ_CVT,
                FIQ_DIV:  sched_ok = !sfpu_unit_busy && !int_iq_has_div;
                default:  sched_ok = 1'b0;
            endcase
            // Int->FP rs1 shares int_raddr[6] with int stores; FMVP.D.X rs2 shares int_raddr[4] with loads.
            port_ok = 1'b1;
            if (fp_iq[i].use_rs1 && !fp_iq[i].rs1_fp && fp_iq[i].use_rs2 && !fp_iq[i].rs2_fp) begin
                port_ok = !p2_ld_sel_v && !st_uses_int_r6;
            end
            else if (fp_iq[i].use_rs1 && !fp_iq[i].rs1_fp) begin
                port_ok = !st_uses_int_r6;
            end

            if (rdy && sched_ok && port_ok) begin
                p3_sel_v   = 1'b1;
                p3_sel_idx = FIQ_W'(i);
            end
        end
    end

    // Wire Int PRF (7R) and FP PRF (4R) read addresses.
    logic        ser_reads_rf;
    logic [4:0]  ser_rs1_arch;
    logic [4:0]  ser_rs2_arch;

    always_comb begin
        int_raddr[0] = ser_reads_rf ? arch_int_rat[ser_rs1_arch] : int_iq[p0_sel_idx].prs1;
        int_raddr[1] = ser_reads_rf ? arch_int_rat[ser_rs2_arch] : int_iq[p0_sel_idx].prs2;
        int_raddr[2] = int_iq[p1_sel_idx].prs1;
        int_raddr[3] = int_iq[p1_sel_idx].prs2;
        int_raddr[4] = p2_ld_sel_v ? ld_q[ld_pick_idx].prs1 : fp_iq[p3_sel_idx].prs2;
        int_raddr[5] = sq[p2_st_sel_idx].prs1;
        int_raddr[6] = (p2_st_sel_v && !sq[p2_st_sel_idx].rs2_fp)
                     ? sq[p2_st_sel_idx].prs2 : fp_iq[p3_sel_idx].prs1;

        fp_raddr[0]  = fp_iq[p3_sel_idx].prs1;
        fp_raddr[1]  = fp_iq[p3_sel_idx].prs2;
        fp_raddr[2]  = fp_iq[p3_sel_idx].prs3;
        fp_raddr[3]  = sq[p2_st_sel_idx].prs2;
    end

    // Pre-decode 1-bit WB0/WB1 bypass flags during IS/RR (1-LUT bypass in EX!).
    logic        ex0_will_wb0, ex1_will_wb1;
    logic [P_W-1:0] ex0_wb_prd, ex1_wb_prd;

    assign ex0_will_wb0 = ex0.valid && !is_squashed(ex0.bmask) && ex0.rd_write && (ex0.prd != '0);
    assign ex0_wb_prd   = ex0.prd;
    assign ex1_will_wb1 = ex1.valid && (ex1.fu == IQ_ALU) && !is_squashed(ex1.bmask) && ex1.rd_write && (ex1.prd != '0);
    assign ex1_wb_prd   = ex1.prd;

    // =========================================================================
    // Wakeup Broadcast Calculation (for IQ entries and int_prf_rdy / fp_prf_rdy)
    // =========================================================================
    logic             lsu_resp_ok;
    logic             lsu_load_comp;
    logic             lsu_load_err;
    logic             lsu_ust_comp;
    logic [63:0]      lsu_comp_data;
    logic [ROB_W-1:0] lsu_comp_rob;
    logic             lsu_comp_rd_write;
    logic             lsu_comp_rd_fp;
    logic [P_W-1:0]   lsu_comp_prd;

    assign lsu_resp_ok   = lsu_out_valid && dc_resp_valid && !lsu_out_squashed && !is_squashed(lsu_out_bmask);
    assign lsu_load_comp = (lsu_resp_ok && !lsu_out_is_cst && !lsu_out_is_ust && !dc_resp_error) || ex_ld_sq_full_hit;
    assign lsu_load_err  = lsu_resp_ok && !lsu_out_is_cst && !lsu_out_is_ust && dc_resp_error;
    assign lsu_ust_comp  = lsu_out_valid && lsu_out_is_ust && dc_resp_valid && !full_flush;

    assign lsu_comp_data     = ex_ld_sq_full_hit ? ex_ld_sq_extracted : dc_resp_rdata;
    assign lsu_comp_rob      = ex_ld_sq_full_hit ? ex_lsu.rob_idx     : lsu_out_rob_idx;
    assign lsu_comp_rd_write = ex_ld_sq_full_hit ? ex_lsu.rd_write    : lsu_out_rd_write;
    assign lsu_comp_rd_fp    = ex_ld_sq_full_hit ? ex_lsu.rd_fp       : lsu_out_rd_fp;
    assign lsu_comp_prd      = ex_ld_sq_full_hit ? ex_lsu.prd         : lsu_out_prd;

    logic             ex_ld_sq_full_hit_nosq;
    logic             lsu_resp_ok_nosq;
    logic             lsu_load_comp_wk;
    logic             lsu_wk_rd_write;
    logic             lsu_wk_rd_fp;
    logic [P_W-1:0]   lsu_wk_prd;

    assign ex_ld_sq_full_hit_nosq = ex_lsu.valid && !ex_lsu_misalign && ex_lsu_is_ram &&
                                    ((ex_lsu_be & ~sq_fwd_mask) == 8'h00) && !dc_load_returning;
    assign lsu_resp_ok_nosq       = lsu_out_valid && dc_resp_valid && !lsu_out_squashed;
    assign lsu_load_comp_wk       = (lsu_resp_ok_nosq && !lsu_out_is_cst && !lsu_out_is_ust && !dc_resp_error) || ex_ld_sq_full_hit_nosq;
    assign lsu_wk_rd_write        = ex_ld_sq_full_hit_nosq ? ex_lsu.rd_write : lsu_out_rd_write;
    assign lsu_wk_rd_fp           = ex_ld_sq_full_hit_nosq ? ex_lsu.rd_fp    : lsu_out_rd_fp;
    assign lsu_wk_prd             = ex_ld_sq_full_hit_nosq ? ex_lsu.prd      : lsu_out_prd;

    // Compact tag-compare wakeup (6 Int tags, 3 FP tags — decoupled from br_mispredict).
    logic [5:0]          iwk_v;
    logic [5:0][P_W-1:0] iwk_p;
    logic [2:0]          fwk_v;
    logic [2:0][P_W-1:0] fwk_p;

    function automatic logic iwk_hit(input logic [P_W-1:0] prs);
        logic h0, h1, h2, h3, h4, h5;
        h0 = iwk_v[0] && (prs == iwk_p[0]);
        h1 = iwk_v[1] && (prs == iwk_p[1]);
        h2 = iwk_v[2] && (prs == iwk_p[2]);
        h3 = iwk_v[3] && (prs == iwk_p[3]);
        h4 = iwk_v[4] && (prs == iwk_p[4]);
        h5 = iwk_v[5] && (prs == iwk_p[5]);
        return (h0 || h1 || h2) || (h3 || h4 || h5);
    endfunction

    function automatic logic fwk_hit(input logic [P_W-1:0] prs);
        return (fwk_v[0] && (prs == fwk_p[0])) ||
               (fwk_v[1] && (prs == fwk_p[1])) ||
               (fwk_v[2] && (prs == fwk_p[2]));
    endfunction

    always_comb begin
        iwk_v = '0;
        iwk_p = '0;
        fwk_v = '0;
        fwk_p = '0;

        // Int tag 0: Pipe 0 ALU0/BR0 (1 cycle ahead for back-to-back EX bypass)
        if (p0_sel_v && int_iq[p0_sel_idx].rd_write && (int_iq[p0_sel_idx].prd != '0)) begin
            iwk_v[0] = 1'b1;
            iwk_p[0] = int_iq[p0_sel_idx].prd;
        end
        // Int tag 1: Pipe 1 ALU1 (1 cycle ahead)
        if (p1_sel_v && (int_iq[p1_sel_idx].fu == IQ_ALU) && int_iq[p1_sel_idx].rd_write && (int_iq[p1_sel_idx].prd != '0)) begin
            iwk_v[1] = 1'b1;
            iwk_p[1] = int_iq[p1_sel_idx].prd;
        end
        // Int tag 2: MUL (1 cycle before mul_out_v)
        if (mul_sh[0].valid && mul_sh[0].rd_write && (mul_sh[0].prd != '0)) begin
            iwk_v[2] = 1'b1;
            iwk_p[2] = mul_sh[0].prd;
        end
        // Int tag 3: Shared FPU/DIV pool int result (CVT_int, INT_DIV)
        if (p3_take_sfpu_nosq && sfpu_rent.rd_write && (sfpu_rent.prd != '0)) begin
            iwk_v[3] = 1'b1;
            iwk_p[3] = sfpu_rent.prd;
        end
        // Int tag 4 / FP tag 0: LSU load completion
        if (lsu_load_comp_wk && lsu_wk_rd_write) begin
            if (lsu_wk_rd_fp) begin
                fwk_v[0] = 1'b1;
                fwk_p[0] = lsu_wk_prd;
            end
            else if (lsu_wk_prd != '0) begin
                iwk_v[4] = 1'b1;
                iwk_p[4] = lsu_wk_prd;
            end
        end
        // Int tag 5: Local FPU_FAST_int (on WB / hold commit)
        if (p3_take_ffast_hold_nosq && ffast_hold_tag[12] && (ffast_hold_tag[10:5] != '0)) begin
            iwk_v[5] = 1'b1;
            iwk_p[5] = ffast_hold_tag[10:5];
        end
        else if (p3_take_ffast_nosq && ffast_out_tag[12] && (ffast_out_tag[10:5] != '0)) begin
            iwk_v[5] = 1'b1;
            iwk_p[5] = ffast_out_tag[10:5];
        end
        // FP tag 1: Local FPU_FAST_fp (on WB / hold commit)
        if (fp1_take_ffast_hold_nosq && ffast_hold_tag[12]) begin
            fwk_v[1] = 1'b1;
            fwk_p[1] = ffast_hold_tag[10:5];
        end
        else if (fp1_take_ffast_nosq && ffast_out_tag[12]) begin
            fwk_v[1] = 1'b1;
            fwk_p[1] = ffast_out_tag[10:5];
        end
        // FP tag 2: Shared FPU/DIV pool FP result (FMA, CVT_fp, FDIV/FSQRT)
        if (fp1_take_sfpu_nosq && sfpu_rent.rd_write) begin
            fwk_v[2] = 1'b1;
            fwk_p[2] = sfpu_rent.prd;
        end
    end

    // =========================================================================
    // Backend Drain Status & ROB Commit (Up to 2 Instructions / Cycle)
    // =========================================================================
    logic all_ooo_empty;
    assign all_ooo_empty = (rob_count == '0) && (sq_count == '0) && (ld_count == '0) &&
                           !ex0.valid && !ex1.valid && !wb0_v && !wb1_v &&
                           !ex_lsu.valid && !ex_st.valid && !lsu_out_valid && !lsu_wb_v && !ex_fp.valid &&
                           !mul_sh[0].valid && !mul_sh[1].valid &&
                           !ffast_sh.valid && !ffast_hold_v &&
                           !sfpu_any_valid && !sfpu_req_v_r &&
                           !ld_mis_r_v && !st_mis_r_v && !dc_err_r_v && !cm0_trap_r && (retire_inc_r == 2'd0) &&
                           !atom_active && !atom_pop_r && !atom_err_r && !atom_fe_flush_r;

    rob_ctrl_t        cm0, cm1;
    rob_pay_t         cm0_pay, cm1_pay;
    rob_pay_t         rob_even_rd, rob_odd_rd;
    logic [ROB_W-1:0] rob_head1;
    logic             cm0_is_trap, cm1_is_trap;
    logic             cm0_valid, cm1_valid;
    logic             cm0_trap;
    logic             cm0_ok, cm1_ok;

    // 1-cycle registered ROB-head precise trap (decouples rob[0..31].done from full_flush).
    logic             cm0_trap_r;
    logic [31:0]      cm0_trap_pc_r;
    logic [3:0]       cm0_trap_cause_r;
    logic [31:0]      cm0_trap_tval_r;
`ifndef SYNTHESIS
    logic [31:0]      cm0_trap_instr_r;
`endif

    assign rob_head1   = rob_head + ROB_W'(1);
    assign cm0         = rob[rob_head];
    assign cm1         = rob[rob_head1];
    assign rob_even_rd = rob_pay_even[rob_head[0] ? rob_head1[ROB_W-1:1] : rob_head[ROB_W-1:1]];
    assign rob_odd_rd  = rob_pay_odd [rob_head[0] ? rob_head[ROB_W-1:1]  : rob_head1[ROB_W-1:1]];
    assign cm0_pay     = rob_head[0] ? rob_odd_rd  : rob_even_rd;
    assign cm1_pay     = rob_head[0] ? rob_even_rd : rob_odd_rd;
    assign cm0_is_trap = rob_trap_v && (rob_trap_idx == rob_head);
    assign cm1_is_trap = rob_trap_v && (rob_trap_idx == rob_head1);

    always_comb begin
        cm0_valid = (rob_count >= (ROB_W+1)'(1)) && cm0.valid && cm0.done && !halted_r && !wfi_sleeping && !cm0_trap_r;
        cm0_trap  = cm0_valid && cm0_is_trap;
        cm0_ok    = cm0_valid && !cm0_is_trap;

        cm1_valid = cm0_ok && (rob_count >= (ROB_W+1)'(2)) && cm1.valid && cm1.done && !cm1_is_trap && !irq_pending;
        cm1_ok    = cm1_valid;

        commit_fflags_or = (cm0_ok ? cm0.fflags : 5'd0) | (cm1_ok ? cm1.fflags : 5'd0);
        commit_fflags_we = (cm0_ok && (cm0.fflags != 5'd0)) || (cm1_ok && (cm1.fflags != 5'd0));
        commit_fp_dirty  = (cm0_ok && cm0.fp_dirty) || (cm1_ok && cm1.fp_dirty) || commit_fflags_we;
    end

    // =========================================================================
    // Rename / Serialized / Trap / Interrupt / WFI / Atomic Dispatch Logic
    // =========================================================================
    dec_slot_t rn0, rn1;
    assign rn0 = dec_q[0];
    assign rn1 = dec_q[1];

    logic [31:0] rn0_next_seq_pc, rn1_next_seq_pc;
    assign rn0_next_seq_pc = rn0.pc + (rn0.op.is_compressed ? 32'd2 : 32'd4);
    assign rn1_next_seq_pc = rn1.pc + (rn1.op.is_compressed ? 32'd2 : 32'd4);

    // Drive dirty-line clean request purely from registered state (zero combinational loop!).
    assign dc_clean_req = rn0.valid && !halted_r && !wfi_sleeping && !irq_pending &&
                          !rn0.fetch_fault && !rn0.op.illegal && rn0.op.serializing &&
                          (rn0.op.fu == FU_LSU) && (rn0.op.lsu_op == LSU_FENCE) &&
                          (rn0.op.imm[7:6] != 2'b00 || rn0.op.imm[3:2] != 2'b00) &&
                          all_ooo_empty && dc_sb_empty && !dc_clean_done;

    // Free slot finders for INT_IQ (up to 2), FP_IQ (up to 2), Branch Checkpoints (1).
    logic            iiq_f0_v, iiq_f1_v;
    logic [IQ_W-1:0] iiq_f0_i, iiq_f1_i;
    logic            fiq_f0_v, fiq_f1_v;
    logic [FIQ_W-1:0] fiq_f0_i, fiq_f1_i;
    logic            cp_f0_v;
    logic [CP_W-1:0] cp_f0_i;

    always_comb begin
        iiq_f0_v = 1'b0; iiq_f0_i = '0;
        iiq_f1_v = 1'b0; iiq_f1_i = '0;
        for (int i = INT_IQ_N - 1; i >= 0; i--) begin
            if (!int_iq[i].valid) begin
                iiq_f0_v = 1'b1;
                iiq_f0_i = IQ_W'(i);
            end
        end
        for (int i = 0; i < INT_IQ_N; i++) begin
            if (!int_iq[i].valid && !(iiq_f0_v && iiq_f0_i == IQ_W'(i))) begin
                iiq_f1_v = 1'b1;
                iiq_f1_i = IQ_W'(i);
            end
        end

        fiq_f0_v = 1'b0; fiq_f0_i = '0;
        fiq_f1_v = 1'b0; fiq_f1_i = '0;
        for (int i = FP_IQ_N - 1; i >= 0; i--) begin
            if (!fp_iq[i].valid) begin
                fiq_f0_v = 1'b1;
                fiq_f0_i = FIQ_W'(i);
            end
        end
        for (int i = 0; i < FP_IQ_N; i++) begin
            if (!fp_iq[i].valid && !(fiq_f0_v && fiq_f0_i == FIQ_W'(i))) begin
                fiq_f1_v = 1'b1;
                fiq_f1_i = FIQ_W'(i);
            end
        end

        cp_f0_v = 1'b0; cp_f0_i = '0;
        for (int k = N_CP - 1; k >= 0; k--) begin
            if (!cp[k].busy) begin
                cp_f0_v = 1'b1;
                cp_f0_i = CP_W'(k);
            end
        end
    end

    // Free physical register finders (lowest & highest free bit).
    logic [6:0] ifree_lo, ifree_hi, ffree_lo, ffree_hi;
    assign ifree_lo = find_first_64(int_free);
    assign ifree_hi = find_last_64(int_free);
    assign ffree_lo = find_first_64(fp_free);
    assign ffree_hi = find_last_64(fp_free);

    // Rename classification helpers.
    function automatic logic op_needs_serial(input dec_slot_t s);
        return s.fetch_fault || s.op.illegal || s.op.serializing ||
               (s.op.fu == FU_LSU && is_atomic_op(s.op.lsu_op));
    endfunction

    function automatic logic op_is_int_iq(input decoded_op_t op);
        return (op.fu == FU_ALU || op.fu == FU_BRANCH || op.fu == FU_MUL || op.fu == FU_DIV);
    endfunction

    function automatic logic op_is_fp_iq(input decoded_op_t op);
        return (op.fu == FU_FPU_FAST || op.fu == FU_FPU_FMA || op.fu == FU_FPU_CVT || op.fu == FU_FPU_DIV);
    endfunction

    function automatic logic op_is_ld(input decoded_op_t op);
        return (op.fu == FU_LSU) && is_load_op(op.lsu_op) && (op.lsu_op != LSU_LR_W);
    endfunction

    function automatic logic op_is_st(input decoded_op_t op);
        return (op.fu == FU_LSU) && is_store_op(op.lsu_op) && (op.lsu_op != LSU_SC_W);
    endfunction

    // Dispatch / Serial / Trap / Atomic decision block.
    logic        disp0, disp1;
    logic        retire_serial0;
    logic        atom_start;
    logic        atom_finish_ok;
    logic        atom_finish_err;
    logic        take_irq_now;

    // Renamed physical registers for Lane 0 and Lane 1.
    logic             rn0_alloc_i, rn0_alloc_f, rn1_alloc_i, rn1_alloc_f;
    logic [P_W-1:0]   rn0_new_p, rn0_old_p, rn1_new_p, rn1_old_p;
    logic [P_W-1:0]   rn0_prs1, rn0_prs2, rn0_prs3;
    logic             rn0_rdy1, rn0_rdy2, rn0_rdy3;
    logic [P_W-1:0]   rn1_prs1, rn1_prs2, rn1_prs3;
    logic             rn1_rdy1, rn1_rdy2, rn1_rdy3;
    logic [ROB_W-1:0] rn0_rob_i, rn1_rob_i;
    logic [SQ_W-1:0]  rn0_sq_i, rn1_sq_i;
    logic [LD_W-1:0]  rn0_ld_i, rn1_ld_i;
    logic [IQ_W-1:0]  rn0_iiq_i, rn1_iiq_i;
    logic [FIQ_W-1:0] rn0_fiq_i, rn1_fiq_i;
    logic             rn0_is_br, rn1_is_br;
    logic [CP_W-1:0]  rn_cp_id;
    logic [N_CP-1:0]  eff_bmask;
    logic [N_CP-1:0]  rn0_bmask, rn1_bmask;
    logic [SQ_N-1:0]  rn0_sq_mask, rn1_sq_mask;

    assign eff_bmask = clear_bm(cur_bmask);
    assign rn0_rob_i = rob_tail;
    assign rn1_rob_i = rob_tail + ROB_W'(1);
    assign rn0_sq_i  = sq_tail;
    assign rn1_sq_i  = op_is_st(rn0.op) ? (sq_tail + SQ_W'(1)) : sq_tail;
    assign rn0_ld_i  = ld_tail;
    assign rn1_ld_i  = op_is_ld(rn0.op) ? (ld_tail + LD_W'(1)) : ld_tail;

    // Continuous assigns decoupled from dispatch/trap combinational block.
    assign csr_addr          = rn0.op.csr_addr;
    assign csr_op            = rn0.op.sys_op;
    assign csr_src_val       = rn0.op.use_imm ? rn0.op.imm : ser_rs1_v;
    assign csr_rs1_idx       = rn0.op.rs1;
    assign csr_wb_prd        = arch_int_rat[rn0.op.rd];
    assign csr_wb_val        = csr_rdata;
    assign ser_rs1_arch      = rn0.op.rs1;
    assign ser_rs2_arch      = rn0.op.rs2;
    assign atom_launch_req   = ser_atom_ready_r && !irq_pending;
    assign atom_launch_op    = rn0.op.lsu_op;
    assign atom_launch_addr  = ser_rs1_v;
    assign atom_launch_wdata = {32'd0, ser_rs2_v};
    assign atom_finish_ok    = atom_active && dc_resp_valid && !dc_resp_error;
    assign atom_finish_err   = atom_active && dc_resp_valid && dc_resp_error;

    always_comb begin
        logic [SQ_N-1:0] sq_m_now;
        sq_m_now = sq_valid_mask;
        if (dc_take_cst || lsu_ust_comp) begin
            sq_m_now[sq_head] = 1'b0;
        end
        rn0_sq_mask = sq_m_now;
        rn1_sq_mask = sq_m_now;
        if (op_is_st(rn0.op)) begin
            rn1_sq_mask[rn0_sq_i] = 1'b1;
        end
    end

    always_comb begin
        logic        r0_res_ok, r1_res_ok;
        logic        r0_iiq, r1_iiq, r0_fiq, r1_fiq, r0_ld, r1_ld, r0_st, r1_st;
        logic        r0_writes_i, r0_writes_f;

        r0_res_ok       = 1'b0;
        r1_res_ok       = 1'b0;
        disp0           = 1'b0;
        disp1           = 1'b0;
        retire_serial0  = 1'b0;
        false_btb_flush = 1'b0;
        false_btb_pc    = rn0_next_seq_pc;
        csr_req_valid   = 1'b0;
        csr_wb_en       = 1'b0;
        csr_flush_fe    = 1'b0;
        fencei_fire     = 1'b0;
        ser_reads_rf    = 1'b0;
        ser_latch_now   = 1'b0;

        atom_start      = 1'b0;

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

        // Pre-compute rename mappings for Lane 0 & Lane 1.
        r0_iiq      = op_is_int_iq(rn0.op);
        r1_iiq      = op_is_int_iq(rn1.op);
        r0_fiq      = op_is_fp_iq(rn0.op);
        r1_fiq      = op_is_fp_iq(rn1.op);
        r0_ld       = op_is_ld(rn0.op);
        r1_ld       = op_is_ld(rn1.op);
        r0_st       = op_is_st(rn0.op);
        r1_st       = op_is_st(rn1.op);
        rn0_is_br   = (rn0.op.fu == FU_BRANCH);
        rn1_is_br   = (rn1.op.fu == FU_BRANCH);
        rn_cp_id    = cp_f0_i;

        rn0_alloc_i = rn0.op.rd_write && !rn0.op.rd_fp && (rn0.op.rd != 5'd0);
        rn0_alloc_f = rn0.op.rd_write &&  rn0.op.rd_fp;
        rn1_alloc_i = rn1.op.rd_write && !rn1.op.rd_fp && (rn1.op.rd != 5'd0);
        rn1_alloc_f = rn1.op.rd_write &&  rn1.op.rd_fp;

        rn0_new_p   = rn0_alloc_i ? ifree_lo[5:0] : (rn0_alloc_f ? ffree_lo[5:0] : '0);
        rn0_old_p   = rn0_alloc_i ? int_rat[rn0.op.rd] : (rn0_alloc_f ? fp_rat[rn0.op.rd] : '0);

        rn1_new_p   = rn1_alloc_i ? (rn0_alloc_i ? ifree_hi[5:0] : ifree_lo[5:0])
                    : (rn1_alloc_f ? (rn0_alloc_f ? ffree_hi[5:0] : ffree_lo[5:0]) : '0);
        r0_writes_i = rn0_alloc_i;
        r0_writes_f = rn0_alloc_f;
        rn1_old_p   = rn1_alloc_i
                    ? ((r0_writes_i && rn0.op.rd == rn1.op.rd) ? rn0_new_p : int_rat[rn1.op.rd])
                    : (rn1_alloc_f
                      ? ((r0_writes_f && rn0.op.rd == rn1.op.rd) ? rn0_new_p : fp_rat[rn1.op.rd])
                      : '0);

        rn0_prs1 = rn0.op.rs1_fp ? fp_rat[rn0.op.rs1] : int_rat[rn0.op.rs1];
        rn0_prs2 = rn0.op.rs2_fp ? fp_rat[rn0.op.rs2] : int_rat[rn0.op.rs2];
        rn0_prs3 = fp_rat[rn0.op.rs3];
        rn0_rdy1 = !rn0.op.use_rs1 || (rn0.op.rs1_fp ? (fp_prf_rdy[rn0_prs1] || fwk_hit(rn0_prs1))
                                                     : ((rn0_prs1 == '0) || int_prf_rdy[rn0_prs1] || iwk_hit(rn0_prs1)));
        rn0_rdy2 = !rn0.op.use_rs2 || (rn0.op.rs2_fp ? (fp_prf_rdy[rn0_prs2] || fwk_hit(rn0_prs2))
                                                     : ((rn0_prs2 == '0) || int_prf_rdy[rn0_prs2] || iwk_hit(rn0_prs2)));
        rn0_rdy3 = !rn0.op.use_rs3 || fp_prf_rdy[rn0_prs3] || fwk_hit(rn0_prs3);

        // Lane 1 intra-pair RAW forwarding from Lane 0!
        if (rn1.op.use_rs1 && ((rn1.op.rs1_fp && r0_writes_f) || (!rn1.op.rs1_fp && r0_writes_i)) &&
            (rn1.op.rs1 == rn0.op.rd)) begin
            rn1_prs1 = rn0_new_p;
            rn1_rdy1 = 1'b0;
        end
        else begin
            rn1_prs1 = rn1.op.rs1_fp ? fp_rat[rn1.op.rs1] : int_rat[rn1.op.rs1];
            rn1_rdy1 = !rn1.op.use_rs1 || (rn1.op.rs1_fp ? (fp_prf_rdy[rn1_prs1] || fwk_hit(rn1_prs1))
                                                         : ((rn1_prs1 == '0) || int_prf_rdy[rn1_prs1] || iwk_hit(rn1_prs1)));
        end

        if (rn1.op.use_rs2 && ((rn1.op.rs2_fp && r0_writes_f) || (!rn1.op.rs2_fp && r0_writes_i)) &&
            (rn1.op.rs2 == rn0.op.rd)) begin
            rn1_prs2 = rn0_new_p;
            rn1_rdy2 = 1'b0;
        end
        else begin
            rn1_prs2 = rn1.op.rs2_fp ? fp_rat[rn1.op.rs2] : int_rat[rn1.op.rs2];
            rn1_rdy2 = !rn1.op.use_rs2 || (rn1.op.rs2_fp ? (fp_prf_rdy[rn1_prs2] || fwk_hit(rn1_prs2))
                                                         : ((rn1_prs2 == '0) || int_prf_rdy[rn1_prs2] || iwk_hit(rn1_prs2)));
        end

        if (rn1.op.use_rs3 && r0_writes_f && (rn1.op.rs3 == rn0.op.rd)) begin
            rn1_prs3 = rn0_new_p;
            rn1_rdy3 = 1'b0;
        end
        else begin
            rn1_prs3 = fp_rat[rn1.op.rs3];
            rn1_rdy3 = !rn1.op.use_rs3 || fp_prf_rdy[rn1_prs3] || fwk_hit(rn1_prs3);
        end

        rn0_iiq_i   = iiq_f0_i;
        rn1_iiq_i   = r0_iiq ? iiq_f1_i : iiq_f0_i;
        rn0_fiq_i   = fiq_f0_i;
        rn1_fiq_i   = r0_fiq ? fiq_f1_i : fiq_f0_i;
        rn0_bmask   = eff_bmask;
        rn1_bmask   = eff_bmask;
        if (rn0_is_br) begin
            rn1_bmask[rn_cp_id] = 1'b1;
        end

        // Priority 1: Registered Precise Trap at ROB Head (decoupled from rob[].done!)
        if (cm0_trap_r) begin
            trap_take      = 1'b1;
            trap_pc        = cm0_trap_pc_r;
            trap_cause     = {28'd0, cm0_trap_cause_r};
            trap_tval      = cm0_trap_tval_r;
            trap_raw_instr = 32'd0;
            dc_clear_res   = 1'b1;
        end
        // Priority 2: Registered Serialized Atomic bus error (decoupled from dc_resp_valid!)
        else if (atom_err_r) begin
            trap_take      = 1'b1;
            trap_pc        = atom_pc;
            trap_cause     = (is_store_op(atom_op) || is_amo_op(atom_op))
                           ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;
            trap_tval      = atom_addr;
            trap_raw_instr = atom_raw_instr;
            dc_clear_res   = 1'b1;
        end
        // Priority 3: WFI Sleep
        else if (wfi_sleeping) begin
            if (!halted_r) begin
                if (wfi_wake) begin
                    wake_from_wfi = 1'b1;
                end
                else if (finish_on_wfi && all_ooo_empty && (mie_val == 32'd0)) begin
                    halt_on_wfi = 1'b1;
                end
            end
        end
        // Priority 4: Pending Enabled Interrupt (all_ooo_empty already implies !br_mispredict)
        else if (irq_pending && !halted_r) begin
            if (all_ooo_empty && rn0.valid) begin
                take_irq_now   = 1'b1;
                trap_take      = 1'b1;
                trap_pc        = rn0.pc;
                trap_cause     = irq_cause;
                trap_tval      = 32'd0;
                trap_raw_instr = 32'd0;
                dc_clear_res   = 1'b1;
            end
        end
        // Priority 5a: Serialized / Fetch-Fault / Illegal / Atomic (all_ooo_empty implies !br_mispredict,
        // keeping full_flush 100% decoupled from br_mispredict!)
        else if (rn0.valid && !halted_r && !atom_active && !atom_fe_flush_r && op_needs_serial(rn0)) begin
            if (rn0.op.fu == FU_CSR_SYS && rn0.op.sys_op == SYS_PAUSE && !rn0.fetch_fault && !rn0.op.illegal) begin
                if (all_ooo_empty) begin
                    retire_serial0 = 1'b1;
                    csr_flush_fe   = rn0.bp.pred_taken;
                end
            end
            else if (all_ooo_empty) begin
                if (rn0.fetch_fault || rn0.op.illegal) begin
                    trap_take      = 1'b1;
                    trap_pc        = rn0.pc;
                    trap_cause     = rn0.fetch_fault ? INSTRUCTION_ACCESS_FAULT : ILLEGAL_INSTRUCTION;
                    trap_tval      = rn0.fetch_fault ? rn0.fault_addr : rn0.op.raw_instr;
                    trap_raw_instr = rn0.fetch_fault ? 32'd0 : rn0.op.raw_instr;
                    dc_clear_res   = 1'b1;
                end
                else if (rn0.op.fu == FU_LSU && is_atomic_op(rn0.op.lsu_op)) begin
                    if (dc_sb_empty) begin
                        if (!ser_latched) begin
                            ser_reads_rf  = 1'b1;
                            ser_latch_now = 1'b1;
                        end
                        else if (ser_misaligned_r) begin
                            trap_take      = 1'b1;
                            trap_pc        = rn0.pc;
                            trap_cause     = (rn0.op.is_store || rn0.op.is_amo)
                                           ? STORE_MISALIGNED : LOAD_MISALIGNED;
                            trap_tval      = ser_rs1_v;
                            trap_raw_instr = rn0.op.raw_instr;
                            dc_clear_res   = 1'b1;
                        end
                        else if (ser_atom_ready_r && dc_req_ready) begin
                            atom_start = 1'b1;
                        end
                    end
                end
                else if (rn0.op.fu == FU_LSU && rn0.op.lsu_op == LSU_FENCE) begin
                    if (dc_sb_empty) begin
                        if (rn0.op.imm[7:6] != 2'b00 || rn0.op.imm[3:2] != 2'b00) begin
                            if (dc_clean_done) begin
                                retire_serial0 = 1'b1;
                                csr_flush_fe   = rn0.bp.pred_taken;
                            end
                        end
                        else begin
                            retire_serial0 = 1'b1;
                            csr_flush_fe   = rn0.bp.pred_taken;
                        end
                    end
                end
                else if (rn0.op.fu == FU_LSU && rn0.op.lsu_op == LSU_FENCE_I) begin
                    if (dc_sb_empty) begin
                        fencei_fire    = 1'b1;
                        retire_serial0 = 1'b1;
                    end
                end
                else if (rn0.op.fu == FU_CSR_SYS) begin
                    case (rn0.op.sys_op)
                        SYS_ECALL: begin
                            trap_take      = 1'b1;
                            trap_pc        = rn0.pc;
                            trap_cause     = ENVIRONMENT_CALL;
                            trap_tval      = 32'd0;
                            trap_raw_instr = rn0.op.raw_instr;
                            dc_clear_res   = 1'b1;
                        end

                        SYS_EBREAK: begin
                            trap_take      = 1'b1;
                            trap_pc        = rn0.pc;
                            trap_cause     = BREAKPOINT;
                            trap_tval      = rn0.pc;
                            trap_raw_instr = rn0.op.raw_instr;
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
                            if (!ser_latched) begin
                                ser_reads_rf  = 1'b1;
                                ser_latch_now = 1'b1;
                            end
                            else begin
                                csr_req_valid  = 1'b1;
                                csr_wb_en      = rn0.op.rd_write;
                                retire_serial0 = 1'b1;
                                if (rn0.bp.pred_taken ||
                                    (csr_write_en &&
                                     (rn0.op.csr_addr == PCSR_MSTATUS || rn0.op.csr_addr == PCSR_FRM ||
                                      rn0.op.csr_addr == PCSR_FCSR))) begin
                                    csr_flush_fe = 1'b1;
                                end
                            end
                        end
                    endcase
                end
            end
        end
        // Priority 5b: Normal 2-wide Out-of-Order Rename & Dispatch!
        else if (rn0.valid && !halted_r && !br_mispredict && !atom_active && !atom_fe_flush_r) begin
            r0_res_ok = (rob_count <= (ROB_W+1)'(ROB_DEPTH - 1)) &&
                        (!rn0_alloc_i || ifree_lo[6]) &&
                        (!rn0_alloc_f || ffree_lo[6]) &&
                        (!r0_iiq || iiq_f0_v) &&
                        (!r0_fiq || fiq_f0_v) &&
                        (!r0_ld  || (ld_count <= (LD_W+1)'(LD_Q_N - 1))) &&
                        (!r0_st  || (sq_count <= (SQ_W+1)'(SQ_N - 1))) &&
                        (!rn0_is_br || cp_f0_v);

            if (r0_res_ok) begin
                disp0 = 1'b1;

                // Catch false BTB hit on non-branch rn0 immediately at Rename!
                if (!rn0_is_br && rn0.bp.pred_taken) begin
                    false_btb_flush = 1'b1;
                    false_btb_pc    = rn0_next_seq_pc;
                end
                else if (rn1.valid && !op_needs_serial(rn1) && !(rn0_is_br && rn1_is_br)) begin
                    r1_res_ok = (rob_count <= (ROB_W+1)'(ROB_DEPTH - 2)) &&
                                (!rn1_alloc_i || (rn0_alloc_i ? (ifree_lo[6] && ifree_hi[6] && ifree_lo[5:0] != ifree_hi[5:0]) : ifree_lo[6])) &&
                                (!rn1_alloc_f || (rn0_alloc_f ? (ffree_lo[6] && ffree_hi[6] && ffree_lo[5:0] != ffree_hi[5:0]) : ffree_lo[6])) &&
                                (!r1_iiq || (r0_iiq ? iiq_f1_v : iiq_f0_v)) &&
                                (!r1_fiq || (r0_fiq ? fiq_f1_v : fiq_f0_v)) &&
                                (!r1_ld  || (ld_count <= (LD_W+1)'(r0_ld ? (LD_Q_N - 2) : (LD_Q_N - 1)))) &&
                                (!r1_st  || (sq_count <= (SQ_W+1)'(r0_st ? (SQ_N - 2) : (SQ_N - 1)))) &&
                                (!rn1_is_br || cp_f0_v);
                    if (r1_res_ok) begin
                        disp1 = 1'b1;
                        if (!rn1_is_br && rn1.bp.pred_taken) begin
                            false_btb_flush = 1'b1;
                            false_btb_pc    = rn1_next_seq_pc;
                        end
                    end
                end
            end
        end
    end

    // Trap vector & Unified Flush / Redirect.
    logic [31:0] trap_vector_pc;
    always_comb begin
        if (mtvec_val[1:0] == 2'b01 && trap_cause[31]) begin
            trap_vector_pc = {mtvec_val[31:2], 2'b00} + {24'd0, trap_cause[5:0], 2'b00};
        end
        else begin
            trap_vector_pc = {mtvec_val[31:2], 2'b00};
        end
    end

    assign ic_invalidate = fencei_fire;
    assign full_flush    = trap_take || mret_take || fencei_fire || csr_flush_fe ||
                           wake_from_wfi || take_wfi_sleep || (atom_finish_ok && 1'b0);

    always_comb begin
        frontend_flush = 1'b0;
        redirect_pc    = 32'd0;

        if (trap_take) begin
            frontend_flush = 1'b1;
            redirect_pc    = trap_vector_pc;
        end
        else if (br_mispredict) begin
            frontend_flush = 1'b1;
            redirect_pc    = br_correct_pc;
        end
        else if (mret_take) begin
            frontend_flush = 1'b1;
            redirect_pc    = mepc_val;
        end
        else if (fencei_fire || csr_flush_fe) begin
            frontend_flush = 1'b1;
            redirect_pc    = rn0_next_seq_pc;
        end
        else if (wake_from_wfi) begin
            frontend_flush = 1'b1;
            redirect_pc    = wfi_next_pc;
        end
        else if (take_wfi_sleep) begin
            frontend_flush = 1'b1;
            redirect_pc    = rn0_next_seq_pc;
        end
        else if (false_btb_flush) begin
            frontend_flush = 1'b1;
            redirect_pc    = false_btb_pc;
        end
        else if (atom_fe_flush_r) begin
            frontend_flush = 1'b1;
            redirect_pc    = atom_next_pc;
        end
    end

    // Decode Buffer (dec_q[0..1]) fill & FQ pop count.
    logic [1:0] rn_consume;
    logic [1:0] d_take;

    always_comb begin
        rn_consume = (disp0 && disp1) ? 2'd2 : ((disp0 || retire_serial0 || atom_pop_r) ? 2'd1 : 2'd0);
        d_take     = 2'd0;
        fq_pop_cnt = 3'd0;

        if (!frontend_flush && !wfi_sleeping && !halted_r) begin
            case ({dec_q[1].valid, dec_q[0].valid})
                2'b00: begin
                    if (d0_avail && d1_avail)      begin d_take = 2'd2; fq_pop_cnt = {1'b0, d0_hw_len} + {1'b0, d1_hw_len}; end
                    else if (d0_avail)             begin d_take = 2'd1; fq_pop_cnt = {1'b0, d0_hw_len}; end
                end
                2'b01: begin
                    if (rn_consume == 2'd1) begin
                        if (d0_avail && d1_avail)  begin d_take = 2'd2; fq_pop_cnt = {1'b0, d0_hw_len} + {1'b0, d1_hw_len}; end
                        else if (d0_avail)         begin d_take = 2'd1; fq_pop_cnt = {1'b0, d0_hw_len}; end
                    end
                    else begin
                        if (d0_avail)              begin d_take = 2'd1; fq_pop_cnt = {1'b0, d0_hw_len}; end
                    end
                end
                2'b11: begin
                    if (rn_consume == 2'd2) begin
                        if (d0_avail && d1_avail)  begin d_take = 2'd2; fq_pop_cnt = {1'b0, d0_hw_len} + {1'b0, d1_hw_len}; end
                        else if (d0_avail)         begin d_take = 2'd1; fq_pop_cnt = {1'b0, d0_hw_len}; end
                    end
                    else if (rn_consume == 2'd1) begin
                        if (d0_avail)              begin d_take = 2'd1; fq_pop_cnt = {1'b0, d0_hw_len}; end
                    end
                end
                default: begin end
            endcase
        end
    end

    // Architectural minstret increment.
    assign retire_inc = (cm0_ok && cm1_ok) ? 2'd2
                      : ((cm0_ok || retire_serial0 || wake_from_wfi || halt_on_wfi || atom_finish_ok) ? 2'd1 : 2'd0);

    // =========================================================================
    // Main Sequential State Update
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fetch_pc         <= RESET_PC;
            f2_pending       <= 1'b0;
            f2_pc            <= RESET_PC;
            f2_discard       <= 1'b0;
            f2_bp_latched    <= 1'b0;
            f2_bp_hit_r      <= 1'b0;
            f2_bp_taken_r    <= 1'b0;
            f2_bp_hw_r       <= 2'd0;
            f2_bp_target_r   <= 32'd0;
            f2_bp_info_r     <= '0;
            f2_straddle_pend <= 1'b0;
            f2_straddle_tgt  <= 32'd0;
            fq_head          <= '0;
            fq_tail          <= '0;
            fq_count         <= '0;
            bp_wr_ptr        <= '0;
            bp_buf_count     <= '0;
            dec_q[0].valid   <= 1'b0;
            dec_q[1].valid   <= 1'b0;

            for (int r = 0; r < 32; r++) begin
                int_rat[r]      <= P_W'(r);
                fp_rat[r]       <= P_W'(r);
                arch_int_rat[r] <= P_W'(r);
                arch_fp_rat[r]  <= P_W'(r);
            end
            int_free      <= 64'hFFFF_FFFF_0000_0000;
            fp_free       <= 64'hFFFF_FFFF_0000_0000;
            arch_int_free <= 64'hFFFF_FFFF_0000_0000;
            arch_fp_free  <= 64'hFFFF_FFFF_0000_0000;
            int_prf_rdy   <= 64'hFFFF_FFFF_FFFF_FFFF;
            fp_prf_rdy    <= 64'hFFFF_FFFF_FFFF_FFFF;
            cur_bmask     <= '0;

            for (int k = 0; k < N_CP; k++) begin
                cp[k].busy     <= 1'b0;
                cp_int_free[k] <= '0;
                cp_fp_free[k]  <= '0;
            end

            rob_head       <= '0;
            rob_tail       <= '0;
            rob_count      <= '0;
            rob_trap_v     <= 1'b0;
            rob_trap_idx   <= '0;
            rob_trap_bmask <= '0;
            rob_trap_cause <= '0;
            rob_trap_tval  <= '0;
            ld_mis_r_v     <= 1'b0;
            st_mis_r_v     <= 1'b0;
            dc_err_r_v     <= 1'b0;
            for (int i = 0; i < ROB_DEPTH; i++) rob[i].valid <= 1'b0;
            for (int i = 0; i < INT_IQ_N; i++) begin
                int_iq[i].valid <= 1'b0;
                iq_older[i]     <= '0;
            end
            for (int i = 0; i < FP_IQ_N; i++) fp_iq[i].valid <= 1'b0;
            ld_head  <= '0;
            ld_tail  <= '0;
            ld_count <= '0;
            for (int i = 0; i < LD_Q_N; i++) ld_q[i].valid <= 1'b0;
            sq_head  <= '0;
            sq_tail  <= '0;
            sq_count <= '0;
            for (int i = 0; i < SQ_N; i++) sq[i].valid <= 1'b0;

            ex0.valid        <= 1'b0;
            ex1.valid        <= 1'b0;
            wb0_v            <= 1'b0;
            wb1_v            <= 1'b0;
            ex_lsu.valid     <= 1'b0;
            ex_st.valid      <= 1'b0;
            lsu_miss_wait    <= 1'b0;
            lsu_out_valid    <= 1'b0;
            lsu_out_squashed <= 1'b0;
            lsu_out_is_cst   <= 1'b0;
            lsu_out_is_ust   <= 1'b0;
            lsu_wb_v         <= 1'b0;
            ex_fp.valid      <= 1'b0;
            mul_sh[0].valid  <= 1'b0;
            mul_sh[1].valid  <= 1'b0;
            ffast_sh.valid   <= 1'b0;
            ffast_hold_v     <= 1'b0;
            sfpu_req_v_r     <= 1'b0;
            sfpu_req_unit_r  <= 3'd0;
            sfpu_free_cnt_r  <= 4'(SFPU_N);
            for (int k = 0; k < SFPU_N; k++) begin
                sfpu_tab[k].valid    <= 1'b0;
                sfpu_tab[k].squashed <= 1'b0;
            end
            ser_latched      <= 1'b0;
            ser_misaligned_r <= 1'b0;
            ser_atom_ready_r <= 1'b0;
            cm0_trap_r       <= 1'b0;
            retire_inc_r     <= 2'd0;
            ser_rs1_v        <= '0;
            ser_rs2_v        <= '0;
            atom_active      <= 1'b0;
            atom_pop_r       <= 1'b0;
            atom_err_r       <= 1'b0;
            atom_fe_flush_r  <= 1'b0;
            atom_op          <= LSU_LR_W;
            atom_pc          <= '0;
            atom_next_pc     <= '0;
            atom_raw_instr   <= '0;
            atom_addr        <= '0;
            atom_wdata32     <= '0;
            atom_rd_write    <= 1'b0;
            atom_rd          <= '0;
            atom_prd         <= '0;
            wfi_sleeping     <= 1'b0;
            wfi_pc           <= '0;
            wfi_next_pc      <= '0;
            wfi_raw_instr    <= '0;
            halted_r         <= 1'b0;
        end
        else begin
            // -----------------------------------------------------------------
            // 1. WFI & Halt State
            // -----------------------------------------------------------------
            if (take_wfi_sleep) begin
                wfi_sleeping  <= 1'b1;
                wfi_pc        <= rn0.pc;
                wfi_next_pc   <= rn0_next_seq_pc;
                wfi_raw_instr <= rn0.op.raw_instr;
            end
            else if (wake_from_wfi) begin
                wfi_sleeping <= 1'b0;
            end
            if (halt_on_wfi) begin
                halted_r <= 1'b1;
            end

            // -----------------------------------------------------------------
            // 2. Frontend: F1, F2, Fetch Queue, Decode Buffer
            // -----------------------------------------------------------------
            if (frontend_flush) begin
                fetch_pc         <= redirect_pc;
                fq_head          <= '0;
                fq_tail          <= '0;
                fq_count         <= '0;
                bp_wr_ptr        <= '0;
                bp_buf_count     <= '0;
                dec_q[0].valid   <= 1'b0;
                dec_q[1].valid   <= 1'b0;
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
                // Update Fetch Queue & BP Info Buffer pointers.
                begin
                    logic [1:0] bp_pop_cnt;
                    bp_pop_cnt = ((3'd0 < fq_pop_cnt) && fq0.bp_valid ? 2'd1 : 2'd0) +
                                 ((3'd1 < fq_pop_cnt) && fq1.bp_valid ? 2'd1 : 2'd0) +
                                 ((3'd2 < fq_pop_cnt) && fq2.bp_valid ? 2'd1 : 2'd0) +
                                 ((3'd3 < fq_pop_cnt) && fq3.bp_valid ? 2'd1 : 2'd0);
                    if (f2_push_valid) begin
                        fq_tail <= fq_tail + FQ_W'(f2_push_cnt);
                    end
                    fq_head      <= fq_head + FQ_W'(fq_pop_cnt);
                    fq_count     <= fq_count + (FQ_W+1)'(f2_push_valid ? f2_push_cnt : 3'd0) - (FQ_W+1)'(fq_pop_cnt);
                    if (f2_bp_push) begin
                        bp_wr_ptr <= bp_wr_ptr + BP_BUF_W'(1);
                    end
                    bp_buf_count <= bp_buf_count + (BP_BUF_W+1)'(f2_bp_push) - (BP_BUF_W+1)'(bp_pop_cnt);
                end

                if (f2_pending && ic_resp_valid) begin
                    f2_bp_latched <= 1'b0;
                    f2_discard    <= 1'b0;
                    if (f2_bpu_redirect) begin
                        fetch_pc         <= f2_bpu_redir_pc;
                        f2_pending       <= 1'b0;
                        f2_straddle_pend <= 1'b0;
                    end
                    else if (f2_enter_straddle) begin
                        f2_straddle_pend <= 1'b1;
                        f2_straddle_tgt  <= f2_use_bp_target;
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
                        f2_pending <= 1'b1;
                        f2_pc      <= fetch_pc;
                        fetch_pc   <= {fetch_pc[31:3] + 29'd1, 3'b000};
                    end
                    else begin
                        f2_pending <= 1'b0;
                    end
                end
                else if (f2_pending && !ic_resp_valid) begin
                    if (!f2_bp_latched) begin
                        f2_bp_latched  <= 1'b1;
                        f2_bp_hit_r    <= bpu_pred_hit;
                        f2_bp_taken_r  <= bpu_pred_taken;
                        f2_bp_hw_r     <= bpu_pred_hw;
                        f2_bp_target_r <= bpu_pred_target;
                        f2_bp_info_r   <= bpu_pred_info;
                    end
                end
                else if (f1_can_fetch) begin
                    f2_pending    <= 1'b1;
                    f2_pc         <= fetch_pc;
                    f2_discard    <= 1'b0;
                    f2_bp_latched <= 1'b0;
                    fetch_pc      <= {fetch_pc[31:3] + 29'd1, 3'b000};
                end

                // Update 2-slot Decode Buffer dec_q[0..1]
                case ({dec_q[1].valid, dec_q[0].valid})
                    2'b00: begin
                        if (d_take >= 2'd1) dec_q[0] <= d0_slot; else dec_q[0].valid <= 1'b0;
                        if (d_take == 2'd2) dec_q[1] <= d1_slot; else dec_q[1].valid <= 1'b0;
                    end
                    2'b01: begin
                        if (rn_consume == 2'd1) begin
                            if (d_take >= 2'd1) dec_q[0] <= d0_slot; else dec_q[0].valid <= 1'b0;
                            if (d_take == 2'd2) dec_q[1] <= d1_slot; else dec_q[1].valid <= 1'b0;
                        end
                        else if (d_take == 2'd1) begin
                            dec_q[1] <= d0_slot;
                        end
                    end
                    2'b11: begin
                        if (rn_consume == 2'd2) begin
                            if (d_take >= 2'd1) dec_q[0] <= d0_slot; else dec_q[0].valid <= 1'b0;
                            if (d_take == 2'd2) dec_q[1] <= d1_slot; else dec_q[1].valid <= 1'b0;
                        end
                        else if (rn_consume == 2'd1) begin
                            dec_q[0] <= dec_q[1];
                            if (d_take == 2'd1) dec_q[1] <= d0_slot; else dec_q[1].valid <= 1'b0;
                        end
                    end
                    default: begin
                        dec_q[0].valid <= 1'b0;
                        dec_q[1].valid <= 1'b0;
                    end
                endcase
            end

            // -----------------------------------------------------------------
            // 3. Serialized CSR/Atomic Operand Latch & Atomic State
            // -----------------------------------------------------------------
            retire_inc_r <= (csr_write_en && (csr_addr == PCSR_MINSTRET || csr_addr == PCSR_MINSTRETH))
                          ? 2'd0 : retire_inc;

            if (full_flush) begin
                cm0_trap_r <= 1'b0;
            end
            else if (cm0_trap) begin
                cm0_trap_r       <= 1'b1;
                cm0_trap_pc_r    <= cm0_pay.pc;
                cm0_trap_cause_r <= rob_trap_cause;
                cm0_trap_tval_r  <= rob_trap_tval;
`ifndef SYNTHESIS
                cm0_trap_instr_r <= rob_sim[rob_head].instruction;
`endif
            end

            if (full_flush || retire_serial0 || atom_start) begin
                ser_latched      <= 1'b0;
                ser_misaligned_r <= 1'b0;
                ser_atom_ready_r <= 1'b0;
            end
            else if (ser_latch_now) begin
                logic mis_now;
                mis_now          = lsu_is_misaligned(rn0.op.lsu_op, int_rdata[0]);
                ser_latched      <= 1'b1;
                ser_misaligned_r <= mis_now;
                ser_atom_ready_r <= (rn0.op.fu == FU_LSU) && is_atomic_op(rn0.op.lsu_op) && !mis_now;
                ser_rs1_v        <= int_rdata[0];
                ser_rs2_v        <= int_rdata[1];
            end

            if (full_flush) begin
                atom_pop_r      <= 1'b0;
                atom_err_r      <= 1'b0;
                atom_fe_flush_r <= 1'b0;
            end
            else begin
                atom_pop_r      <= atom_start;
                atom_fe_flush_r <= atom_start && rn0.bp.pred_taken;
                if (atom_finish_err) begin
                    atom_err_r <= 1'b1;
                end
            end

            if (atom_start) begin
                atom_active    <= 1'b1;
                atom_op        <= rn0.op.lsu_op;
                atom_pc        <= rn0.pc;
                atom_next_pc   <= rn0_next_seq_pc;
                atom_raw_instr <= rn0.op.raw_instr;
                atom_addr      <= ser_rs1_v;
                atom_wdata32   <= ser_rs2_v;
                atom_rd_write  <= rn0.op.rd_write && (rn0.op.rd != 5'd0);
                atom_rd        <= rn0.op.rd;
                atom_prd       <= arch_int_rat[rn0.op.rd];
            end
            else if (atom_active && dc_resp_valid) begin
                atom_active <= 1'b0;
            end

            // -----------------------------------------------------------------
            // 4. Commit Architectural RAT / FreeList + Speculative RAT / Checkpoints
            // -----------------------------------------------------------------
            begin
                logic [N_PHYS-1:0] cm_freed_i;
                logic [N_PHYS-1:0] cm_freed_f;
                logic [N_PHYS-1:0] n_arch_i_free;
                logic [N_PHYS-1:0] n_arch_f_free;
                logic [P_W-1:0]    n_arch_i_rat [0:31];
                logic [P_W-1:0]    n_arch_f_rat [0:31];
                logic [N_PHYS-1:0] n_int_free;
                logic [N_PHYS-1:0] n_fp_free;
                logic [P_W-1:0]    n_int_rat [0:31];
                logic [P_W-1:0]    n_fp_rat  [0:31];
                logic [N_PHYS-1:0] n_int_rdy;
                logic [N_PHYS-1:0] n_fp_rdy;
                logic [N_CP-1:0]   n_cur_bmask;

                cm_freed_i    = '0;
                cm_freed_f    = '0;
                n_arch_i_free = arch_int_free;
                n_arch_f_free = arch_fp_free;
                for (int r = 0; r < 32; r++) begin
                    n_arch_i_rat[r] = arch_int_rat[r];
                    n_arch_f_rat[r] = arch_fp_rat[r];
                    n_int_rat[r]    = int_rat[r];
                    n_fp_rat[r]     = fp_rat[r];
                end

                // Apply up to 2 in-order ROB commits sequentially (handles WAW cleanly!).
                if (cm0_ok) begin
                    if (cm0_pay.rd_write && !cm0_pay.rd_fp && cm0_pay.rd != 5'd0) begin
                        n_arch_i_rat[cm0_pay.rd]        = cm0_pay.new_prd;
                        n_arch_i_free[cm0_pay.new_prd]  = 1'b0;
                        n_arch_i_free[cm0_pay.old_prd]  = 1'b1;
                        cm_freed_i[cm0_pay.old_prd]     = 1'b1;
                    end
                    else if (cm0_pay.rd_write && cm0_pay.rd_fp) begin
                        n_arch_f_rat[cm0_pay.rd]        = cm0_pay.new_prd;
                        n_arch_f_free[cm0_pay.new_prd]  = 1'b0;
                        n_arch_f_free[cm0_pay.old_prd]  = 1'b1;
                        cm_freed_f[cm0_pay.old_prd]     = 1'b1;
                    end
                end
                if (cm1_ok) begin
                    if (cm1_pay.rd_write && !cm1_pay.rd_fp && cm1_pay.rd != 5'd0) begin
                        n_arch_i_rat[cm1_pay.rd]        = cm1_pay.new_prd;
                        n_arch_i_free[cm1_pay.new_prd]  = 1'b0;
                        n_arch_i_free[cm1_pay.old_prd]  = 1'b1;
                        cm_freed_i[cm1_pay.old_prd]     = 1'b1;
                    end
                    else if (cm1_pay.rd_write && cm1_pay.rd_fp) begin
                        n_arch_f_rat[cm1_pay.rd]        = cm1_pay.new_prd;
                        n_arch_f_free[cm1_pay.new_prd]  = 1'b0;
                        n_arch_f_free[cm1_pay.old_prd]  = 1'b1;
                        cm_freed_f[cm1_pay.old_prd]     = 1'b1;
                    end
                end
                n_arch_i_free[0] = 1'b0;
                cm_freed_i[0]    = 1'b0;

                arch_int_free <= n_arch_i_free;
                arch_fp_free  <= n_arch_f_free;
                for (int r = 0; r < 32; r++) begin
                    arch_int_rat[r] <= n_arch_i_rat[r];
                    arch_fp_rat[r]  <= n_arch_f_rat[r];
                end

                // Always propagate committed freed physical regs into every live checkpoint!
                for (int k = 0; k < N_CP; k++) begin
                    if (cp[k].busy) begin
                        cp_int_free[k] <= cp_int_free[k] | cm_freed_i;
                        cp_fp_free[k]  <= cp_fp_free[k]  | cm_freed_f;
                    end
                end

                // Update speculative RAT, FreeList, Ready bits, and Checkpoints.
                n_int_rdy = int_prf_rdy;
                n_fp_rdy  = fp_prf_rdy;
                for (int k = 0; k < 6; k++) begin
                    if (iwk_v[k]) n_int_rdy[iwk_p[k]] = 1'b1;
                end
                for (int k = 0; k < 3; k++) begin
                    if (fwk_v[k]) n_fp_rdy[fwk_p[k]] = 1'b1;
                end
                n_int_rdy[0] = 1'b1;

                if (full_flush) begin
                    for (int r = 0; r < 32; r++) begin
                        int_rat[r] <= n_arch_i_rat[r];
                        fp_rat[r]  <= n_arch_f_rat[r];
                    end
                    int_free    <= n_arch_i_free;
                    fp_free     <= n_arch_f_free;
                    int_prf_rdy <= 64'hFFFF_FFFF_FFFF_FFFF;
                    fp_prf_rdy  <= 64'hFFFF_FFFF_FFFF_FFFF;
                    cur_bmask   <= '0;
                    for (int k = 0; k < N_CP; k++) begin
                        cp[k].busy <= 1'b0;
                    end
                end
                else if (br_mispredict) begin
                    for (int r = 0; r < 32; r++) begin
                        int_rat[r] <= cp_int_rat[br_cp_id][r];
                        fp_rat[r]  <= cp_fp_rat[br_cp_id][r];
                    end
                    int_free    <= cp_int_free[br_cp_id] | cm_freed_i;
                    fp_free     <= cp_fp_free[br_cp_id]  | cm_freed_f;
                    int_prf_rdy <= n_int_rdy;
                    fp_prf_rdy  <= n_fp_rdy;
                    cur_bmask   <= cp[br_cp_id].bmask_snap;

                    // Free this checkpoint and any younger nested checkpoints!
                    for (int k = 0; k < N_CP; k++) begin
                        if (CP_W'(k) == br_cp_id || cp[k].bmask_snap[br_cp_id]) begin
                            cp[k].busy <= 1'b0;
                        end
                    end
                end
                else begin
                    n_int_free  = int_free | cm_freed_i;
                    n_fp_free   = fp_free  | cm_freed_f;
                    n_cur_bmask = eff_bmask;

                    if (br_resolve_ok) begin
                        cp[br_cp_id].busy <= 1'b0;
                        for (int k = 0; k < N_CP; k++) begin
                            cp[k].bmask_snap[br_cp_id] <= 1'b0;
                        end
                    end

                    // Apply Lane 0 rename
                    if (disp0) begin
                        if (rn0_alloc_i) begin
                            n_int_rat[rn0.op.rd] = rn0_new_p;
                            n_int_free[rn0_new_p] = 1'b0;
                            n_int_rdy[rn0_new_p]  = 1'b0;
                        end
                        if (rn0_alloc_f) begin
                            n_fp_rat[rn0.op.rd]   = rn0_new_p;
                            n_fp_free[rn0_new_p]  = 1'b0;
                            n_fp_rdy[rn0_new_p]   = 1'b0;
                        end
                        if (rn0_is_br) begin
                            cp[rn_cp_id].busy        <= 1'b1;
                            cp[rn_cp_id].bmask_snap  <= n_cur_bmask;
                            cp[rn_cp_id].rob_tail    <= rn0_rob_i + ROB_W'(1);
                            cp[rn_cp_id].sq_tail     <= sq_tail;
                            cp[rn_cp_id].ld_tail     <= ld_tail;
                            cp[rn_cp_id].bp          <= rn0.bp;
                            cp[rn_cp_id].pc          <= rn0.pc;
                            cp[rn_cp_id].next_seq_pc <= rn0_next_seq_pc;
                            cp[rn_cp_id].is_call     <= (rn0.op.branch_op == BR_JAL || rn0.op.branch_op == BR_JALR) &&
                                                        (rn0.op.rd == 5'd1 || rn0.op.rd == 5'd5);
                            cp[rn_cp_id].is_ret      <= (rn0.op.branch_op == BR_JALR) &&
                                                        (rn0.op.rs1 == 5'd1 || rn0.op.rs1 == 5'd5) &&
                                                        (rn0.op.rd != rn0.op.rs1);
                            for (int r = 0; r < 32; r++) begin
                                cp_int_rat[rn_cp_id][r] <= n_int_rat[r];
                                cp_fp_rat[rn_cp_id][r]  <= n_fp_rat[r];
                            end
                            cp_int_free[rn_cp_id] <= n_int_free;
                            cp_fp_free[rn_cp_id]  <= n_fp_free;
                            n_cur_bmask[rn_cp_id]  = 1'b1;
                        end
                    end

                    // Apply Lane 1 rename
                    if (disp1) begin
                        if (rn1_alloc_i) begin
                            n_int_rat[rn1.op.rd]  = rn1_new_p;
                            n_int_free[rn1_new_p] = 1'b0;
                            n_int_rdy[rn1_new_p]  = 1'b0;
                        end
                        if (rn1_alloc_f) begin
                            n_fp_rat[rn1.op.rd]   = rn1_new_p;
                            n_fp_free[rn1_new_p]  = 1'b0;
                            n_fp_rdy[rn1_new_p]   = 1'b0;
                        end
                        if (rn1_is_br) begin
                            cp[rn_cp_id].busy        <= 1'b1;
                            cp[rn_cp_id].bmask_snap  <= n_cur_bmask;
                            cp[rn_cp_id].rob_tail    <= rn1_rob_i + ROB_W'(1);
                            cp[rn_cp_id].sq_tail     <= op_is_st(rn0.op) ? (sq_tail + SQ_W'(1)) : sq_tail;
                            cp[rn_cp_id].ld_tail     <= op_is_ld(rn0.op) ? (ld_tail + LD_W'(1)) : ld_tail;
                            cp[rn_cp_id].bp          <= rn1.bp;
                            cp[rn_cp_id].pc          <= rn1.pc;
                            cp[rn_cp_id].next_seq_pc <= rn1_next_seq_pc;
                            cp[rn_cp_id].is_call     <= (rn1.op.branch_op == BR_JAL || rn1.op.branch_op == BR_JALR) &&
                                                        (rn1.op.rd == 5'd1 || rn1.op.rd == 5'd5);
                            cp[rn_cp_id].is_ret      <= (rn1.op.branch_op == BR_JALR) &&
                                                        (rn1.op.rs1 == 5'd1 || rn1.op.rs1 == 5'd5) &&
                                                        (rn1.op.rd != rn1.op.rs1);
                            for (int r = 0; r < 32; r++) begin
                                cp_int_rat[rn_cp_id][r] <= n_int_rat[r];
                                cp_fp_rat[rn_cp_id][r]  <= n_fp_rat[r];
                            end
                            cp_int_free[rn_cp_id] <= n_int_free;
                            cp_fp_free[rn_cp_id]  <= n_fp_free;
                            n_cur_bmask[rn_cp_id]  = 1'b1;
                        end
                    end

                    n_int_free[0] = 1'b0;
                    n_int_rdy[0]  = 1'b1;
                    for (int r = 0; r < 32; r++) begin
                        int_rat[r] <= n_int_rat[r];
                        fp_rat[r]  <= n_fp_rat[r];
                    end
                    int_free    <= n_int_free;
                    fp_free     <= n_fp_free;
                    int_prf_rdy <= n_int_rdy;
                    fp_prf_rdy  <= n_fp_rdy;
                    cur_bmask   <= n_cur_bmask;
                end
            end

            // -----------------------------------------------------------------
            // 5. ROB Control & Single Oldest-Trap Update (Payload in Even/Odd LUTRAMs)
            // -----------------------------------------------------------------
            // Capture rare LSU misaligned / bus-error exceptions into 1-cycle FFs so
            // rob_trap age arbitration runs purely from FFs (cuts 20+ logic levels).
            if (full_flush) begin
                ld_mis_r_v <= 1'b0;
                st_mis_r_v <= 1'b0;
                dc_err_r_v <= 1'b0;
            end
            else begin
                ld_mis_r_v    <= ex_ld_misalign;
                ld_mis_r_rob  <= ex_lsu.rob_idx;
                ld_mis_r_bm   <= clear_bm(ex_lsu.bmask);
                ld_mis_r_addr <= ex_lsu_addr;

                st_mis_r_v    <= ex_st_agu_ok && ex_st_misalign;
                st_mis_r_rob  <= ex_st.rob_idx;
                st_mis_r_bm   <= clear_bm(ex_st.bmask);
                st_mis_r_addr <= ex_st_addr;

                dc_err_r_v    <= lsu_load_err || (lsu_ust_comp && dc_resp_error);
                dc_err_r_st   <= lsu_out_is_ust;
                dc_err_r_rob  <= lsu_out_rob_idx;
                dc_err_r_bm   <= lsu_out_is_ust ? '0 : clear_bm(lsu_out_bmask);
                dc_err_r_addr <= lsu_out_addr;
            end

            if (full_flush) begin
                rob_head   <= '0;
                rob_tail   <= '0;
                rob_count  <= '0;
                rob_trap_v <= 1'b0;
                for (int i = 0; i < ROB_DEPTH; i++) rob[i].valid <= 1'b0;
            end
            else begin
                logic [ROB_W-1:0] n_rhead;
                logic [ROB_W-1:0] n_rtail;
                logic [1:0]       r_cm_cnt;
                logic             p1_mc_v;
                logic [ROB_W-1:0] p1_mc_rob;
                logic             fp1_c_v;
                logic [ROB_W-1:0] fp1_c_rob;
                logic [4:0]       fp1_c_fl;
                logic             p3_c_v;
                logic [ROB_W-1:0] p3_c_rob;
                logic [4:0]       p3_c_fl;
                logic             c0_v, c1_v, c2_v, c3_v;
                logic [ROB_W-1:0] age0, age1, age2, age3;
                logic             w01_v, w23_v, pick1, pick3, pick23;
                logic [ROB_W-1:0] w01_idx, w23_idx, w01_age, w23_age;
                logic [N_CP-1:0]  w01_bm, w23_bm;
                logic [3:0]       w01_cause, w23_cause;
                logic [31:0]      w01_tval, w23_tval;
                logic             nt_v;
                logic [ROB_W-1:0] nt_idx;
                logic [N_CP-1:0]  nt_bm;
                logic [3:0]       nt_cause;
                logic [31:0]      nt_tval;

                r_cm_cnt = cm1_ok ? 2'd2 : (cm0_ok ? 2'd1 : 2'd0);
                n_rhead  = rob_head + ROB_W'(r_cm_cnt);

                // Commit pops
                if (cm0_ok) rob[rob_head].valid  <= 1'b0;
                if (cm1_ok) rob[rob_head1].valid <= 1'b0;

                // Clear resolved branch bit or squash mispredicted ROB entries
                for (int i = 0; i < ROB_DEPTH; i++) begin
                    if (rob[i].valid) begin
                        if (br_mispredict && rob[i].bmask[br_cp_id]) begin
                            rob[i].valid <= 1'b0;
                        end
                        else if (br_resolve_ok) begin
                            rob[i].bmask[br_cp_id] <= 1'b0;
                        end
                    end
                end

                // Collapse mutually-exclusive completion writers to minimize ROB port fan-in!
                p1_mc_v   = mul_out_ok;
                p1_mc_rob = mul_out_tag[4:0];

                fp1_c_v   = 1'b0; fp1_c_rob = '0; fp1_c_fl = 5'd0;
                if (fp1_take_sfpu)            begin fp1_c_v = 1'b1; fp1_c_rob = sfpu_rent.rob_idx;   fp1_c_fl = fpu_resp_fflags; end
                else if (fp1_take_ffast_hold) begin fp1_c_v = 1'b1; fp1_c_rob = ffast_hold_tag[4:0]; fp1_c_fl = ffast_hold_fl;   end
                else if (fp1_take_ffast)      begin fp1_c_v = 1'b1; fp1_c_rob = ffast_out_tag[4:0];  fp1_c_fl = ffast_out_fl;    end

                p3_c_v    = 1'b0; p3_c_rob  = '0; p3_c_fl  = 5'd0;
                if (p3_take_sfpu)             begin p3_c_v = 1'b1; p3_c_rob = sfpu_rent.rob_idx;   p3_c_fl = sfpu_rent.is_fpu ? fpu_resp_fflags : 5'd0; end
                else if (p3_take_ffast_hold)  begin p3_c_v = 1'b1; p3_c_rob = ffast_hold_tag[4:0]; p3_c_fl = ffast_hold_fl; end
                else if (p3_take_ffast)       begin p3_c_v = 1'b1; p3_c_rob = ffast_out_tag[4:0];  p3_c_fl = ffast_out_fl;  end

                // Parallel 2-level tournament tree over 4 pure-FF oldest-trap candidates.
                c0_v = rob_trap_v && !is_br_squashed(rob_trap_bmask);
                c1_v = ld_mis_r_v && !is_br_squashed(ld_mis_r_bm);
                c2_v = st_mis_r_v && !is_br_squashed(st_mis_r_bm);
                c3_v = dc_err_r_v && !is_br_squashed(dc_err_r_bm);

                age0 = rob_trap_idx - rob_head;
                age1 = ld_mis_r_rob - rob_head;
                age2 = st_mis_r_rob - rob_head;
                age3 = dc_err_r_rob - rob_head;

                pick1     = c1_v && (!c0_v || (age1 < age0));
                w01_v     = c0_v || c1_v;
                w01_idx   = pick1 ? ld_mis_r_rob         : rob_trap_idx;
                w01_age   = pick1 ? age1                 : age0;
                w01_bm    = pick1 ? clear_bm(ld_mis_r_bm) : clear_bm(rob_trap_bmask);
                w01_cause = pick1 ? LOAD_MISALIGNED[3:0] : rob_trap_cause;
                w01_tval  = pick1 ? ld_mis_r_addr        : rob_trap_tval;

                pick3     = c3_v && (!c2_v || (age3 < age2));
                w23_v     = c2_v || c3_v;
                w23_idx   = pick3 ? dc_err_r_rob : st_mis_r_rob;
                w23_age   = pick3 ? age3         : age2;
                w23_bm    = pick3 ? clear_bm(dc_err_r_bm) : clear_bm(st_mis_r_bm);
                w23_cause = pick3 ? (dc_err_r_st ? STORE_ACCESS_FAULT[3:0] : LOAD_ACCESS_FAULT[3:0])
                                  : STORE_MISALIGNED[3:0];
                w23_tval  = pick3 ? dc_err_r_addr : st_mis_r_addr;

                pick23   = w23_v && (!w01_v || (w23_age < w01_age));
                nt_v     = w01_v || w23_v;
                nt_idx   = pick23 ? w23_idx   : w01_idx;
                nt_bm    = pick23 ? w23_bm    : w01_bm;
                nt_cause = pick23 ? w23_cause : w01_cause;
                nt_tval  = pick23 ? w23_tval  : w01_tval;

                rob_trap_v     <= nt_v;
                rob_trap_idx   <= nt_idx;
                rob_trap_bmask <= nt_bm;
                rob_trap_cause <= nt_cause;
                rob_trap_tval  <= nt_tval;

                // Completions into compact 13-bit ROB control entries
                if (ex0.valid && !is_squashed(ex0.bmask)) begin
                    rob[ex0.rob_idx].done <= 1'b1;
                end
                if (ex1.valid && (ex1.fu == IQ_ALU) && !is_squashed(ex1.bmask)) begin
                    rob[ex1.rob_idx].done <= 1'b1;
                end
                if (p1_mc_v) begin
                    rob[p1_mc_rob].done <= 1'b1;
                end
                if (fp1_c_v) begin
                    rob[fp1_c_rob].done     <= 1'b1;
                    rob[fp1_c_rob].fflags   <= fp1_c_fl;
                    rob[fp1_c_rob].fp_dirty <= 1'b1;
                end
                if (p3_c_v) begin
                    rob[p3_c_rob].done   <= 1'b1;
                    rob[p3_c_rob].fflags <= p3_c_fl;
                end
                if (c1_v) begin
                    rob[ld_mis_r_rob].done <= 1'b1;
                end
                if (c2_v) begin
                    rob[st_mis_r_rob].done <= 1'b1;
                end
                if (c3_v) begin
                    rob[dc_err_r_rob].done <= 1'b1;
                end
                if (lsu_load_comp) begin
                    rob[lsu_comp_rob].done     <= 1'b1;
                    rob[lsu_comp_rob].fp_dirty <= lsu_comp_rd_write && lsu_comp_rd_fp;
                end
                if (ex_st_agu_ok && !ex_st_misalign && ex_st_is_ram) begin
                    rob[ex_st.rob_idx].done         <= 1'b1;
                    rob[ex_st.rob_idx].store_is_ram <= 1'b1;
                end
                if (lsu_ust_comp && !dc_resp_error) begin
                    rob[lsu_out_rob_idx].done <= 1'b1;
                end

                // Allocate new ROB control entries (or rollback tail on br_mispredict)
                if (br_mispredict) begin
                    n_rtail  = cp[br_cp_id].rob_tail;
                    rob_head <= n_rhead;
                    rob_tail <= n_rtail;
                    if (n_rtail == n_rhead) begin
                        rob_count <= ((rob_count - (ROB_W+1)'(r_cm_cnt)) == (ROB_W+1)'(ROB_DEPTH) &&
                                      (cp[br_cp_id].rob_tail == rob_tail))
                                   ? (ROB_W+1)'(ROB_DEPTH) : '0;
                    end
                    else begin
                        rob_count <= {1'b0, (n_rtail - n_rhead)};
                    end
                end
                else begin
                    logic [1:0] r_disp_cnt;
                    r_disp_cnt = disp1 ? 2'd2 : (disp0 ? 2'd1 : 2'd0);
                    n_rtail    = rob_tail + ROB_W'(r_disp_cnt);

                    if (disp0) begin
                        rob[rn0_rob_i]       <= '0;
                        rob[rn0_rob_i].valid <= 1'b1;
                        rob[rn0_rob_i].bmask <= rn0_bmask;
                    end
                    if (disp1) begin
                        rob[rn1_rob_i]       <= '0;
                        rob[rn1_rob_i].valid <= 1'b1;
                        rob[rn1_rob_i].bmask <= rn1_bmask;
                    end

                    rob_head  <= n_rhead;
                    rob_tail  <= n_rtail;
                    rob_count <= rob_count + (ROB_W+1)'(r_disp_cnt) - (ROB_W+1)'(r_cm_cnt);
                end
            end

            // -----------------------------------------------------------------
            // 6. INT_IQ Update (Wakeup, Squash, Issue Pop, Age Matrix, Dispatch)
            // -----------------------------------------------------------------
            begin
                logic [INT_IQ_N-1:0] iiq_surv;
                logic                d0_iiq;
                logic                d1_iiq;

                d0_iiq = !full_flush && !br_mispredict && disp0 && op_is_int_iq(rn0.op);
                d1_iiq = !full_flush && !br_mispredict && disp1 && op_is_int_iq(rn1.op);

                for (int i = 0; i < INT_IQ_N; i++) begin
                    iiq_surv[i] = !full_flush && int_iq[i].valid && !is_squashed(int_iq[i].bmask) &&
                                  !(p0_sel_v && p0_sel_idx == IQ_W'(i)) &&
                                  !(p1_sel_v && p1_sel_idx == IQ_W'(i));
                    if (!iiq_surv[i]) begin
                        int_iq[i].valid <= 1'b0;
                        iq_older[i]     <= '0;
                    end
                    else begin
                        int_iq[i].bmask <= clear_bm(int_iq[i].bmask);
                        if (iwk_hit(int_iq[i].prs1)) int_iq[i].rdy1 <= 1'b1;
                        if (iwk_hit(int_iq[i].prs2)) int_iq[i].rdy2 <= 1'b1;
                    end
                end

                for (int i = 0; i < INT_IQ_N; i++) begin
                    if (iiq_surv[i]) begin
                        iq_older[i] <= iq_older[i] & iiq_surv;
                    end
                end

                if (d0_iiq) begin
                    int_iq[rn0_iiq_i].valid         <= 1'b1;
                    int_iq[rn0_iiq_i].bmask         <= rn0_bmask;
                    int_iq[rn0_iiq_i].rob_idx       <= rn0_rob_i;
                    int_iq[rn0_iiq_i].fu            <= (rn0.op.fu == FU_ALU) ? IQ_ALU
                                                     : (rn0.op.fu == FU_BRANCH ? IQ_BR
                                                       : (rn0.op.fu == FU_MUL ? IQ_MUL : IQ_DIV));
                    int_iq[rn0_iiq_i].op_code       <= (rn0.op.fu == FU_ALU) ? rn0.op.alu_op
                                                     : (rn0.op.fu == FU_BRANCH ? {2'd0, rn0.op.branch_op}
                                                       : (rn0.op.fu == FU_MUL ? {4'd0, rn0.op.mul_op} : {4'd0, rn0.op.div_op}));
                    int_iq[rn0_iiq_i].use_imm       <= rn0.op.use_imm;
                    int_iq[rn0_iiq_i].is_compressed <= rn0.op.is_compressed;
                    int_iq[rn0_iiq_i].imm           <= rn0.op.imm;
                    int_iq[rn0_iiq_i].pc            <= rn0.pc;
                    int_iq[rn0_iiq_i].cp_id         <= rn_cp_id;
                    int_iq[rn0_iiq_i].use_rs1       <= rn0.op.use_rs1;
                    int_iq[rn0_iiq_i].prs1          <= rn0_prs1;
                    int_iq[rn0_iiq_i].rdy1          <= rn0_rdy1;
                    int_iq[rn0_iiq_i].use_rs2       <= rn0.op.use_rs2;
                    int_iq[rn0_iiq_i].prs2          <= rn0_prs2;
                    int_iq[rn0_iiq_i].rdy2          <= rn0_rdy2;
                    int_iq[rn0_iiq_i].rd_write      <= rn0_alloc_i;
                    int_iq[rn0_iiq_i].prd           <= rn0_new_p;
                    iq_older[rn0_iiq_i]             <= iiq_surv;
                end
                if (d1_iiq) begin
                    logic [INT_IQ_N-1:0] d1_old;
                    d1_old = iiq_surv;
                    if (d0_iiq) d1_old[rn0_iiq_i] = 1'b1;
                    int_iq[rn1_iiq_i].valid         <= 1'b1;
                    int_iq[rn1_iiq_i].bmask         <= rn1_bmask;
                    int_iq[rn1_iiq_i].rob_idx       <= rn1_rob_i;
                    int_iq[rn1_iiq_i].fu            <= (rn1.op.fu == FU_ALU) ? IQ_ALU
                                                     : (rn1.op.fu == FU_BRANCH ? IQ_BR
                                                       : (rn1.op.fu == FU_MUL ? IQ_MUL : IQ_DIV));
                    int_iq[rn1_iiq_i].op_code       <= (rn1.op.fu == FU_ALU) ? rn1.op.alu_op
                                                     : (rn1.op.fu == FU_BRANCH ? {2'd0, rn1.op.branch_op}
                                                       : (rn1.op.fu == FU_MUL ? {4'd0, rn1.op.mul_op} : {4'd0, rn1.op.div_op}));
                    int_iq[rn1_iiq_i].use_imm       <= rn1.op.use_imm;
                    int_iq[rn1_iiq_i].is_compressed <= rn1.op.is_compressed;
                    int_iq[rn1_iiq_i].imm           <= rn1.op.imm;
                    int_iq[rn1_iiq_i].pc            <= rn1.pc;
                    int_iq[rn1_iiq_i].cp_id         <= rn_cp_id;
                    int_iq[rn1_iiq_i].use_rs1       <= rn1.op.use_rs1;
                    int_iq[rn1_iiq_i].prs1          <= rn1_prs1;
                    int_iq[rn1_iiq_i].rdy1          <= rn1_rdy1;
                    int_iq[rn1_iiq_i].use_rs2       <= rn1.op.use_rs2;
                    int_iq[rn1_iiq_i].prs2          <= rn1_prs2;
                    int_iq[rn1_iiq_i].rdy2          <= rn1_rdy2;
                    int_iq[rn1_iiq_i].rd_write      <= rn1_alloc_i;
                    int_iq[rn1_iiq_i].prd           <= rn1_new_p;
                    iq_older[rn1_iiq_i]             <= d1_old;
                end
            end

            // -----------------------------------------------------------------
            // 7. FP_IQ Update (Wakeup, Squash, Issue Pop, Dispatch Push)
            // -----------------------------------------------------------------
            for (int i = 0; i < FP_IQ_N; i++) begin
                if (full_flush || (fp_iq[i].valid && is_squashed(fp_iq[i].bmask)) ||
                    (p3_sel_v && p3_sel_idx == FIQ_W'(i))) begin
                    fp_iq[i].valid <= 1'b0;
                end
                else if (fp_iq[i].valid) begin
                    fp_iq[i].bmask <= clear_bm(fp_iq[i].bmask);
                    if (fp_iq[i].rs1_fp ? fwk_hit(fp_iq[i].prs1) : iwk_hit(fp_iq[i].prs1)) fp_iq[i].rdy1 <= 1'b1;
                    if (fp_iq[i].rs2_fp ? fwk_hit(fp_iq[i].prs2) : iwk_hit(fp_iq[i].prs2)) fp_iq[i].rdy2 <= 1'b1;
                    if (fwk_hit(fp_iq[i].prs3))                                            fp_iq[i].rdy3 <= 1'b1;
                end
            end

            if (!full_flush && !br_mispredict) begin
                if (disp0 && op_is_fp_iq(rn0.op)) begin
                    fp_iq[rn0_fiq_i].valid      <= 1'b1;
                    fp_iq[rn0_fiq_i].bmask      <= rn0_bmask;
                    fp_iq[rn0_fiq_i].rob_idx    <= rn0_rob_i;
                    fp_iq[rn0_fiq_i].fu         <= (rn0.op.fu == FU_FPU_FAST) ? FIQ_FAST
                                                 : (rn0.op.fu == FU_FPU_FMA ? FIQ_FMA
                                                   : (rn0.op.fu == FU_FPU_CVT ? FIQ_CVT : FIQ_DIV));
                    fp_iq[rn0_fiq_i].fpu_op     <= rn0.op.fpu_op;
                    fp_iq[rn0_fiq_i].fpu_sub    <= rn0.op.fpu_sub;
                    fp_iq[rn0_fiq_i].fpu_double <= rn0.op.fpu_double;
                    fp_iq[rn0_fiq_i].fpu_rm     <= rn0.op.fpu_rm;
                    fp_iq[rn0_fiq_i].imm5       <= rn0.op.rs1;
                    fp_iq[rn0_fiq_i].use_rs1    <= rn0.op.use_rs1;
                    fp_iq[rn0_fiq_i].rs1_fp     <= rn0.op.rs1_fp;
                    fp_iq[rn0_fiq_i].prs1       <= rn0_prs1;
                    fp_iq[rn0_fiq_i].rdy1       <= rn0_rdy1;
                    fp_iq[rn0_fiq_i].use_rs2    <= rn0.op.use_rs2;
                    fp_iq[rn0_fiq_i].rs2_fp     <= rn0.op.rs2_fp;
                    fp_iq[rn0_fiq_i].prs2       <= rn0_prs2;
                    fp_iq[rn0_fiq_i].rdy2       <= rn0_rdy2;
                    fp_iq[rn0_fiq_i].use_rs3    <= rn0.op.use_rs3;
                    fp_iq[rn0_fiq_i].prs3       <= rn0_prs3;
                    fp_iq[rn0_fiq_i].rdy3       <= rn0_rdy3;
                    fp_iq[rn0_fiq_i].rd_write   <= rn0_alloc_i || rn0_alloc_f;
                    fp_iq[rn0_fiq_i].rd_fp      <= rn0.op.rd_fp;
                    fp_iq[rn0_fiq_i].prd        <= rn0_new_p;
                end
                if (disp1 && op_is_fp_iq(rn1.op)) begin
                    fp_iq[rn1_fiq_i].valid      <= 1'b1;
                    fp_iq[rn1_fiq_i].bmask      <= rn1_bmask;
                    fp_iq[rn1_fiq_i].rob_idx    <= rn1_rob_i;
                    fp_iq[rn1_fiq_i].fu         <= (rn1.op.fu == FU_FPU_FAST) ? FIQ_FAST
                                                 : (rn1.op.fu == FU_FPU_FMA ? FIQ_FMA
                                                   : (rn1.op.fu == FU_FPU_CVT ? FIQ_CVT : FIQ_DIV));
                    fp_iq[rn1_fiq_i].fpu_op     <= rn1.op.fpu_op;
                    fp_iq[rn1_fiq_i].fpu_sub    <= rn1.op.fpu_sub;
                    fp_iq[rn1_fiq_i].fpu_double <= rn1.op.fpu_double;
                    fp_iq[rn1_fiq_i].fpu_rm     <= rn1.op.fpu_rm;
                    fp_iq[rn1_fiq_i].imm5       <= rn1.op.rs1;
                    fp_iq[rn1_fiq_i].use_rs1    <= rn1.op.use_rs1;
                    fp_iq[rn1_fiq_i].rs1_fp     <= rn1.op.rs1_fp;
                    fp_iq[rn1_fiq_i].prs1       <= rn1_prs1;
                    fp_iq[rn1_fiq_i].rdy1       <= rn1_rdy1;
                    fp_iq[rn1_fiq_i].use_rs2    <= rn1.op.use_rs2;
                    fp_iq[rn1_fiq_i].rs2_fp     <= rn1.op.rs2_fp;
                    fp_iq[rn1_fiq_i].prs2       <= rn1_prs2;
                    fp_iq[rn1_fiq_i].rdy2       <= rn1_rdy2;
                    fp_iq[rn1_fiq_i].use_rs3    <= rn1.op.use_rs3;
                    fp_iq[rn1_fiq_i].prs3       <= rn1_prs3;
                    fp_iq[rn1_fiq_i].rdy3       <= rn1_rdy3;
                    fp_iq[rn1_fiq_i].rd_write   <= rn1_alloc_i || rn1_alloc_f;
                    fp_iq[rn1_fiq_i].rd_fp      <= rn1.op.rd_fp;
                    fp_iq[rn1_fiq_i].prd        <= rn1_new_p;
                end
            end

            // -----------------------------------------------------------------
            // 8. LD_Q Update (Wakeup, Pop/Retry, Squash, Dispatch)
            // -----------------------------------------------------------------
            begin
                logic [LD_Q_N-1:0] n_ld_v;
                logic              ld_pop_now;
                logic              ld_retry_now;

                for (int i = 0; i < LD_Q_N; i++) n_ld_v[i] = ld_q[i].valid;
                ld_pop_now   = ex_ld_misalign || ex_ld_sq_full_hit || dc_take_ld;
                ld_retry_now = ex_lsu_live && !ld_pop_now;

                if (full_flush) begin
                    for (int i = 0; i < LD_Q_N; i++) ld_q[i].valid <= 1'b0;
                    ld_head  <= '0;
                    ld_tail  <= '0;
                    ld_count <= '0;
                end
                else begin
                    for (int i = 0; i < LD_Q_N; i++) begin
                        if (ld_q[i].valid) begin
                            if (br_mispredict && ld_q[i].bmask[br_cp_id]) begin
                                ld_q[i].valid <= 1'b0;
                                n_ld_v[i]      = 1'b0;
                            end
                            else begin
                                ld_q[i].bmask <= clear_bm(ld_q[i].bmask);
                                if (iwk_hit(ld_q[i].prs1)) ld_q[i].rdy1 <= 1'b1;
                                if (dc_take_cst || lsu_ust_comp) begin
                                    ld_q[i].sq_mask[sq_head]      <= 1'b0;
                                    ld_q[i].wait_sq_mask[sq_head] <= 1'b0;
                                end
                            end
                        end
                    end

                    if (ld_pop_now) begin
                        ld_q[ld_head].valid <= 1'b0;
                        n_ld_v[ld_head]      = 1'b0;
                    end
                    else if (ld_retry_now) begin
                        if (ex_ld_wait_head)  ld_q[ld_head].wait_head    <= 1'b1;
                        if (ex_ld_sq_partial) ld_q[ld_head].wait_sq_mask <= sq_overlap_mask;
                    end

                    if (br_mispredict) begin
                        logic [LD_W-1:0] nh;
                        nh = ld_pop_now ? (ld_head + LD_W'(1)) : ld_head;
                        if (!n_ld_v[nh]) begin
                            ld_head <= cp[br_cp_id].ld_tail;
                        end
                        else begin
                            ld_head <= nh;
                        end
                        ld_tail  <= cp[br_cp_id].ld_tail;
                        ld_count <= popcount8(n_ld_v);
                    end
                    else begin
                        logic [1:0] ld_add;
                        ld_add = (disp0 && op_is_ld(rn0.op)) + (disp1 && op_is_ld(rn1.op));
                        if (disp0 && op_is_ld(rn0.op)) begin
                            ld_q[rn0_ld_i]          <= '0;
                            ld_q[rn0_ld_i].valid    <= 1'b1;
                            ld_q[rn0_ld_i].bmask    <= rn0_bmask;
                            ld_q[rn0_ld_i].rob_idx  <= rn0_rob_i;
                            ld_q[rn0_ld_i].lsu_op   <= rn0.op.lsu_op;
                            ld_q[rn0_ld_i].prs1     <= rn0_prs1;
                            ld_q[rn0_ld_i].rdy1     <= rn0_rdy1;
                            ld_q[rn0_ld_i].imm      <= rn0.op.imm;
                            ld_q[rn0_ld_i].rd_write <= rn0_alloc_i || rn0_alloc_f;
                            ld_q[rn0_ld_i].rd_fp    <= rn0.op.rd_fp;
                            ld_q[rn0_ld_i].prd      <= rn0_new_p;
                            ld_q[rn0_ld_i].sq_mask  <= rn0_sq_mask;
                            n_ld_v[rn0_ld_i]         = 1'b1;
                        end
                        if (disp1 && op_is_ld(rn1.op)) begin
                            ld_q[rn1_ld_i]          <= '0;
                            ld_q[rn1_ld_i].valid    <= 1'b1;
                            ld_q[rn1_ld_i].bmask    <= rn1_bmask;
                            ld_q[rn1_ld_i].rob_idx  <= rn1_rob_i;
                            ld_q[rn1_ld_i].lsu_op   <= rn1.op.lsu_op;
                            ld_q[rn1_ld_i].prs1     <= rn1_prs1;
                            ld_q[rn1_ld_i].rdy1     <= rn1_rdy1;
                            ld_q[rn1_ld_i].imm      <= rn1.op.imm;
                            ld_q[rn1_ld_i].rd_write <= rn1_alloc_i || rn1_alloc_f;
                            ld_q[rn1_ld_i].rd_fp    <= rn1.op.rd_fp;
                            ld_q[rn1_ld_i].prd      <= rn1_new_p;
                            ld_q[rn1_ld_i].sq_mask  <= rn1_sq_mask;
                            n_ld_v[rn1_ld_i]         = 1'b1;
                        end
                        ld_head  <= ld_pop_now ? (ld_head + LD_W'(1)) : ld_head;
                        ld_tail  <= ld_tail + LD_W'(ld_add);
                        ld_count <= popcount8(n_ld_v);
                    end
                end
            end

            // -----------------------------------------------------------------
            // 9. SQ Update (Wakeup, Store AGU, Commit, Drain, Squash, Dispatch)
            // -----------------------------------------------------------------
            begin
                logic [SQ_N-1:0] n_sq_v;
                logic            sq_pop_now;
                logic [SQ_W-1:0] n_sq_head;
                logic [SQ_W-1:0] n_sq_tail;

                for (int k = 0; k < SQ_N; k++) n_sq_v[k] = sq[k].valid;
                sq_pop_now = dc_take_cst || lsu_ust_comp;
                n_sq_head  = sq_pop_now ? (sq_head + SQ_W'(1)) : sq_head;

                // Mark committed cacheable stores from ROB commit!
                if (cm0_ok && cm0_pay.is_store && cm0.store_is_ram) begin
                    sq[cm0_pay.sq_idx].committed <= 1'b1;
                end
                if (cm1_ok && cm1_pay.is_store && cm1.store_is_ram) begin
                    sq[cm1_pay.sq_idx].committed <= 1'b1;
                end

                // Pop drained committed store or completed uncached store
                if (sq_pop_now) begin
                    sq[sq_head].valid <= 1'b0;
                    n_sq_v[sq_head]    = 1'b0;
                end
                if (dc_take_ust) begin
                    sq[sq_head].sent_uncached <= 1'b1;
                end

                // Store AGU writeback into SQ
                if (ex_st_agu_ok) begin
                    sq[ex_st.sq_idx].addr_valid    <= 1'b1;
                    sq[ex_st.sq_idx].addr          <= ex_st_addr;
                    sq[ex_st.sq_idx].be            <= ex_st_be;
                    sq[ex_st.sq_idx].aligned_wdata <= ex_st_aligned_wdata;
                    sq[ex_st.sq_idx].is_ram        <= ex_st_is_ram;
                    sq[ex_st.sq_idx].misaligned    <= ex_st_misalign;
                end

                // Wakeup & Squash (NEVER squash already-committed stores!)
                for (int k = 0; k < SQ_N; k++) begin
                    logic is_comm;
                    is_comm = sq[k].committed ||
                              (cm0_ok && cm0_pay.is_store && cm0.store_is_ram && cm0_pay.sq_idx == SQ_W'(k)) ||
                              (cm1_ok && cm1_pay.is_store && cm1.store_is_ram && cm1_pay.sq_idx == SQ_W'(k));
                    if (sq[k].valid && !(sq_pop_now && sq_head == SQ_W'(k))) begin
                        if ((full_flush && !is_comm) ||
                            (br_mispredict && !is_comm && sq[k].bmask[br_cp_id])) begin
                            sq[k].valid <= 1'b0;
                            n_sq_v[k]    = 1'b0;
                        end
                        else begin
                            sq[k].bmask <= clear_bm(sq[k].bmask);
                            if (iwk_hit(sq[k].prs1)) sq[k].rdy1 <= 1'b1;
                            if (sq[k].rs2_fp ? fwk_hit(sq[k].prs2) : iwk_hit(sq[k].prs2)) sq[k].rdy2 <= 1'b1;
                        end
                    end
                end

                if (full_flush) begin
                    // Keep committed stores at head draining; roll sq_tail back to end of committed stores!
                    n_sq_tail = n_sq_head + SQ_W'(popcount_sq(n_sq_v));
                    sq_head  <= n_sq_head;
                    sq_tail  <= n_sq_tail;
                    sq_count <= popcount_sq(n_sq_v);
                end
                else if (br_mispredict) begin
                    sq_head  <= n_sq_head;
                    sq_tail  <= cp[br_cp_id].sq_tail;
                    sq_count <= popcount_sq(n_sq_v);
                end
                else begin
                    logic [1:0] sq_add;
                    sq_add = (disp0 && op_is_st(rn0.op)) + (disp1 && op_is_st(rn1.op));
                    if (disp0 && op_is_st(rn0.op)) begin
                        sq[rn0_sq_i].valid         <= 1'b1;
                        sq[rn0_sq_i].addr_valid    <= 1'b0;
                        sq[rn0_sq_i].committed     <= 1'b0;
                        sq[rn0_sq_i].sent_uncached <= 1'b0;
                        sq[rn0_sq_i].bmask         <= rn0_bmask;
                        sq[rn0_sq_i].rob_idx       <= rn0_rob_i;
                        sq[rn0_sq_i].lsu_op        <= rn0.op.lsu_op;
                        sq[rn0_sq_i].prs1          <= rn0_prs1;
                        sq[rn0_sq_i].rdy1          <= rn0_rdy1;
                        sq[rn0_sq_i].prs2          <= rn0_prs2;
                        sq[rn0_sq_i].rdy2          <= rn0_rdy2;
                        sq[rn0_sq_i].rs2_fp        <= rn0.op.rs2_fp;
                        sq[rn0_sq_i].imm           <= rn0.op.imm;
                        n_sq_v[rn0_sq_i]            = 1'b1;
                    end
                    if (disp1 && op_is_st(rn1.op)) begin
                        sq[rn1_sq_i].valid         <= 1'b1;
                        sq[rn1_sq_i].addr_valid    <= 1'b0;
                        sq[rn1_sq_i].committed     <= 1'b0;
                        sq[rn1_sq_i].sent_uncached <= 1'b0;
                        sq[rn1_sq_i].bmask         <= rn1_bmask;
                        sq[rn1_sq_i].rob_idx       <= rn1_rob_i;
                        sq[rn1_sq_i].lsu_op        <= rn1.op.lsu_op;
                        sq[rn1_sq_i].prs1          <= rn1_prs1;
                        sq[rn1_sq_i].rdy1          <= rn1_rdy1;
                        sq[rn1_sq_i].prs2          <= rn1_prs2;
                        sq[rn1_sq_i].rdy2          <= rn1_rdy2;
                        sq[rn1_sq_i].rs2_fp        <= rn1.op.rs2_fp;
                        sq[rn1_sq_i].imm           <= rn1.op.imm;
                        n_sq_v[rn1_sq_i]            = 1'b1;
                    end
                    sq_head  <= n_sq_head;
                    sq_tail  <= sq_tail + SQ_W'(sq_add);
                    sq_count <= popcount_sq(n_sq_v);
                end
            end

            // -----------------------------------------------------------------
            // 10. EX0, EX1, EX_LSU, EX_FP, WB0, WB1, LSU_WB & Shadow Pipes
            // -----------------------------------------------------------------
            // EX0 (Pipe 0: ALU0 / BR)
            if (p0_sel_v && !full_flush && !is_br_squashed(int_iq[p0_sel_idx].bmask)) begin
                int_iq_t s;
                s               = int_iq[p0_sel_idx];
                ex0.valid       <= 1'b1;
                ex0.bmask       <= clear_bm(s.bmask);
                ex0.rob_idx     <= s.rob_idx;
                ex0.fu          <= s.fu;
                ex0.op_code     <= s.op_code;
                ex0.use_imm     <= s.use_imm;
                ex0.imm         <= s.imm;
                ex0.pc          <= s.pc;
                ex0.next_seq_pc <= s.pc + (s.is_compressed ? 32'd2 : 32'd4);
                ex0.cp_id       <= s.cp_id;
                ex0.rd_write    <= s.rd_write;
                ex0.prd         <= s.prd;
                ex0.rs1_raw     <= int_rdata[0];
                ex0.rs2_raw     <= int_rdata[1];
                ex0.rs1_fwd0    <= s.use_rs1 && ex0_will_wb0 && (s.prs1 == ex0_wb_prd);
                ex0.rs1_fwd1    <= s.use_rs1 && ex1_will_wb1 && (s.prs1 == ex1_wb_prd);
                ex0.rs2_fwd0    <= s.use_rs2 && ex0_will_wb0 && (s.prs2 == ex0_wb_prd);
                ex0.rs2_fwd1    <= s.use_rs2 && ex1_will_wb1 && (s.prs2 == ex1_wb_prd);
            end
            else begin
                ex0.valid <= 1'b0;
            end

            // EX1 (Pipe 1: ALU1 / MUL / DIV — no pc/branch fields)
            if (p1_sel_v && !full_flush && !is_br_squashed(int_iq[p1_sel_idx].bmask)) begin
                int_iq_t s;
                s               = int_iq[p1_sel_idx];
                ex1.valid       <= 1'b1;
                ex1.bmask       <= clear_bm(s.bmask);
                ex1.rob_idx     <= s.rob_idx;
                ex1.fu          <= s.fu;
                ex1.op_code     <= s.op_code;
                ex1.use_imm     <= s.use_imm;
                ex1.imm         <= s.imm;
                ex1.rd_write    <= s.rd_write;
                ex1.prd         <= s.prd;
                ex1.rs1_raw     <= int_rdata[2];
                ex1.rs2_raw     <= int_rdata[3];
                ex1.rs1_fwd0    <= s.use_rs1 && ex0_will_wb0 && (s.prs1 == ex0_wb_prd);
                ex1.rs1_fwd1    <= s.use_rs1 && ex1_will_wb1 && (s.prs1 == ex1_wb_prd);
                ex1.rs2_fwd0    <= s.use_rs2 && ex0_will_wb0 && (s.prs2 == ex0_wb_prd);
                ex1.rs2_fwd1    <= s.use_rs2 && ex1_will_wb1 && (s.prs2 == ex1_wb_prd);
            end
            else begin
                ex1.valid <= 1'b0;
            end

            // WB0 & WB1
            if (ex0_will_wb0) begin
                wb0_v   <= 1'b1;
                wb0_prd <= ex0.prd;
                wb0_val <= (ex0.fu == IQ_BR) ? ex0.next_seq_pc : alu0_res;
            end
            else begin
                wb0_v <= 1'b0;
            end

            if (ex1_will_wb1) begin
                wb1_v   <= 1'b1;
                wb1_prd <= ex1.prd;
                wb1_val <= alu1_res;
            end
            else begin
                wb1_v <= 1'b0;
            end

            // EX_LSU (Pipe 2a: Pipelined 1.0 load/cycle Load AGU)
            begin
                logic ld_pop_s;
                logic ld_retry_s;
                ld_pop_s   = ex_ld_misalign || ex_ld_sq_full_hit || dc_take_ld;
                ld_retry_s = ex_lsu_live && !ld_pop_s;
                if (p2_ld_sel_v && !full_flush && !is_br_squashed(ld_q[ld_pick_idx].bmask) && !ld_retry_s) begin
                    ld_q_t           s;
                    logic [SQ_N-1:0] sm;
                    s               = ld_q[ld_pick_idx];
                    sm              = s.sq_mask;
                    if (dc_take_cst || lsu_ust_comp) sm[sq_head] = 1'b0;
                    ex_lsu.valid    <= 1'b1;
                    ex_lsu.bmask    <= clear_bm(s.bmask);
                    ex_lsu.rob_idx  <= s.rob_idx;
                    ex_lsu.lsu_op   <= s.lsu_op;
                    ex_lsu.imm      <= s.imm;
                    ex_lsu.rd_write <= s.rd_write;
                    ex_lsu.rd_fp    <= s.rd_fp;
                    ex_lsu.prd      <= s.prd;
                    ex_lsu.sq_mask  <= sm;
                    ex_lsu.rs1_raw  <= int_rdata[4];
                    ex_lsu.rs1_fwd0 <= ex0_will_wb0 && (s.prs1 == ex0_wb_prd);
                    ex_lsu.rs1_fwd1 <= ex1_will_wb1 && (s.prs1 == ex1_wb_prd);
                end
                else begin
                    ex_lsu.valid <= 1'b0;
                end
            end

            // EX_ST (Pipe 2b: Parallel 1.0 store/cycle Store AGU)
            if (p2_st_sel_v && !full_flush && !is_br_squashed(sq[p2_st_sel_idx].bmask)) begin
                sq_entry_t s;
                s               = sq[p2_st_sel_idx];
                ex_st.valid     <= 1'b1;
                ex_st.bmask     <= clear_bm(s.bmask);
                ex_st.rob_idx   <= s.rob_idx;
                ex_st.sq_idx    <= p2_st_sel_idx;
                ex_st.lsu_op    <= s.lsu_op;
                ex_st.imm       <= s.imm;
                ex_st.rs2_fp    <= s.rs2_fp;
                ex_st.rs1_raw   <= int_rdata[5];
                ex_st.rs2_i_raw <= int_rdata[6];
                ex_st.rs2_f_raw <= fp_rdata[3];
                ex_st.rs1_fwd0  <= ex0_will_wb0 && (s.prs1 == ex0_wb_prd);
                ex_st.rs1_fwd1  <= ex1_will_wb1 && (s.prs1 == ex1_wb_prd);
                ex_st.rs2_fwd0  <= !s.rs2_fp && ex0_will_wb0 && (s.prs2 == ex0_wb_prd);
                ex_st.rs2_fwd1  <= !s.rs2_fp && ex1_will_wb1 && (s.prs2 == ex1_wb_prd);
            end
            else begin
                ex_st.valid <= 1'b0;
            end

            // Track multi-cycle D-cache miss/uncached wait to pause speculative load retries cleanly.
            if (full_flush || dc_take_ld || dc_take_cst || !lsu_out_valid || dc_resp_valid) begin
                lsu_miss_wait <= 1'b0;
            end
            else begin
                lsu_miss_wait <= 1'b1;
            end

            // Outstanding D-cache tracking
            if (dc_take_ld) begin
                lsu_out_valid    <= 1'b1;
                lsu_out_squashed <= 1'b0;
                lsu_out_is_cst   <= 1'b0;
                lsu_out_is_ust   <= 1'b0;
                lsu_out_bmask    <= clear_bm(ex_lsu.bmask);
                lsu_out_rob_idx  <= ex_lsu.rob_idx;
                lsu_out_op       <= ex_lsu.lsu_op;
                lsu_out_addr     <= ex_lsu_addr;
                lsu_out_rd_write <= ex_lsu.rd_write;
                lsu_out_rd_fp    <= ex_lsu.rd_fp;
                lsu_out_prd      <= ex_lsu.prd;
            end
            else if (dc_take_ust) begin
                lsu_out_valid    <= 1'b1;
                lsu_out_squashed <= 1'b0;
                lsu_out_is_cst   <= 1'b0;
                lsu_out_is_ust   <= 1'b1;
                lsu_out_bmask    <= '0;
                lsu_out_rob_idx  <= sq[sq_head].rob_idx;
                lsu_out_op       <= sq[sq_head].lsu_op;
                lsu_out_addr     <= sq[sq_head].addr;
                lsu_out_rd_write <= 1'b0;
                lsu_out_rd_fp    <= 1'b0;
                lsu_out_prd      <= '0;
            end
            else if (dc_take_cst) begin
                lsu_out_valid    <= 1'b1;
                lsu_out_squashed <= 1'b0;
                lsu_out_is_cst   <= 1'b1;
                lsu_out_is_ust   <= 1'b0;
                lsu_out_bmask    <= '0;
                lsu_out_rd_write <= 1'b0;
            end
            else if (lsu_out_valid) begin
                if (dc_resp_valid) begin
                    lsu_out_valid    <= 1'b0;
                    lsu_out_squashed <= 1'b0;
                end
                else if (!lsu_out_is_cst && !lsu_out_is_ust && is_squashed(lsu_out_bmask)) begin
                    lsu_out_squashed <= 1'b1;
                end
                else begin
                    lsu_out_bmask <= clear_bm(lsu_out_bmask);
                end
            end

            // LSU registered WB stage (also captures registered CSR & atomic WB to keep PRF ports FF-driven).
            if (retire_serial0 && csr_wb_en && (csr_wb_prd != '0)) begin
                lsu_wb_v   <= 1'b1;
                lsu_wb_fp  <= 1'b0;
                lsu_wb_prd <= csr_wb_prd;
                lsu_wb_val <= {32'd0, csr_wb_val};
            end
            else if (atom_finish_ok && atom_rd_write) begin
                lsu_wb_v   <= 1'b1;
                lsu_wb_fp  <= 1'b0;
                lsu_wb_prd <= atom_prd;
                lsu_wb_val <= {32'd0, dc_resp_rdata[31:0]};
            end
            else if (lsu_load_comp && lsu_comp_rd_write) begin
                lsu_wb_v   <= 1'b1;
                lsu_wb_fp  <= lsu_comp_rd_fp;
                lsu_wb_prd <= lsu_comp_prd;
                lsu_wb_val <= lsu_comp_data;
            end
            else begin
                lsu_wb_v <= 1'b0;
            end

            // EX_FP (Pipe 3: FPU)
            if (p3_sel_v && !full_flush && !is_br_squashed(fp_iq[p3_sel_idx].bmask)) begin
                fp_iq_t s;
                s                = fp_iq[p3_sel_idx];
                ex_fp.valid      <= 1'b1;
                ex_fp.bmask      <= clear_bm(s.bmask);
                ex_fp.rob_idx    <= s.rob_idx;
                ex_fp.fu         <= s.fu;
                ex_fp.fpu_op     <= s.fpu_op;
                ex_fp.fpu_sub    <= s.fpu_sub;
                ex_fp.fpu_double <= s.fpu_double;
                ex_fp.fpu_rm     <= s.fpu_rm;
                ex_fp.imm5       <= s.imm5;
                ex_fp.rs1_fp     <= s.rs1_fp;
                ex_fp.rs2_fp     <= s.rs2_fp;
                ex_fp.rd_write   <= s.rd_write;
                ex_fp.rd_fp      <= s.rd_fp;
                ex_fp.prd        <= s.prd;
                ex_fp.a_raw      <= s.rs1_fp ? fp_rdata[0] : {32'd0, int_rdata[6]};
                ex_fp.b_raw      <= s.rs2_fp ? fp_rdata[1] : {32'd0, int_rdata[4]};
                ex_fp.c_raw      <= fp_rdata[2];
                ex_fp.a_fwd0     <= s.use_rs1 && !s.rs1_fp && ex0_will_wb0 && (s.prs1 == ex0_wb_prd);
                ex_fp.a_fwd1     <= s.use_rs1 && !s.rs1_fp && ex1_will_wb1 && (s.prs1 == ex1_wb_prd);
                ex_fp.b_fwd0     <= s.use_rs2 && !s.rs2_fp && ex0_will_wb0 && (s.prs2 == ex0_wb_prd);
                ex_fp.b_fwd1     <= s.use_rs2 && !s.rs2_fp && ex1_will_wb1 && (s.prs2 == ex1_wb_prd);
            end
            else begin
                ex_fp.valid <= 1'b0;
            end

            // Shadow bmask pipes for MUL and local FPU_FAST
            mul_sh[0].valid    <= mul_in_v;
            mul_sh[0].bmask    <= clear_bm(ex1.bmask);
            mul_sh[0].rd_write <= ex1.rd_write;
            mul_sh[0].rd_fp    <= 1'b0;
            mul_sh[0].prd      <= ex1.prd;

            mul_sh[1].valid    <= mul_sh[0].valid && !is_squashed(mul_sh[0].bmask);
            mul_sh[1].bmask    <= clear_bm(mul_sh[0].bmask);
            mul_sh[1].rd_write <= mul_sh[0].rd_write;
            mul_sh[1].rd_fp    <= 1'b0;
            mul_sh[1].prd      <= mul_sh[0].prd;

            ffast_sh.valid     <= ffast_in_v;
            ffast_sh.bmask     <= clear_bm(ex_fp.bmask);
            ffast_sh.rd_write  <= ex_fp.rd_write;
            ffast_sh.rd_fp     <= ex_fp.rd_fp;
            ffast_sh.prd       <= ex_fp.prd;

            // Local FPU_FAST 1-entry holding register (only active on rare pool collision)
            if (full_flush || (ffast_hold_v && is_squashed(ffast_hold_bmask))) begin
                ffast_hold_v <= 1'b0;
            end
            else if (ffast_out_ok && !(p3_take_ffast || fp1_take_ffast)) begin
                ffast_hold_v     <= 1'b1;
                ffast_hold_bmask <= clear_bm(ffast_sh.bmask);
                ffast_hold_res   <= ffast_out_res;
                ffast_hold_fl    <= ffast_out_fl;
                ffast_hold_tag   <= ffast_out_tag;
            end
            else if (p3_take_ffast_hold || fp1_take_ffast_hold) begin
                ffast_hold_v <= 1'b0;
            end
            else if (ffast_hold_v) begin
                ffast_hold_bmask <= clear_bm(ffast_hold_bmask);
            end

            // Pipelined Shared FPU/DIV pool offload (FMA, CVT, FDIV/FSQRT, INT_DIV)
            for (int k = 0; k < SFPU_N; k++) begin
                if (sfpu_tab[k].valid) begin
                    if (fpu_resp_valid && (sfpu_rid == SFPU_W'(k))) begin
                        sfpu_tab[k].valid    <= 1'b0;
                        sfpu_tab[k].squashed <= 1'b0;
                    end
                    else if (full_flush || is_br_squashed(sfpu_tab[k].bmask)) begin
                        sfpu_tab[k].squashed <= 1'b1;
                    end
                    else begin
                        sfpu_tab[k].bmask <= clear_bm(sfpu_tab[k].bmask);
                    end
                end
            end

            sfpu_free_cnt_r <= sfpu_free_cnt_r
                             + 4'(fpu_resp_valid && sfpu_tab[sfpu_rid].valid)
                             - 4'(sfpu_launch);

            if (sfpu_launch) begin
`ifndef SYNTHESIS
                if (sfpu_req_v_r && !fpu_req_ready) begin
                    $fatal(1, "phoenix_ooo_core: sfpu_req_v_r backpressure violation!");
                end
`endif
                sfpu_req_v_r    <= 1'b1;
                sfpu_req_unit_r <= sfpu_launch_fma ? 3'd0
                                 : (sfpu_launch_cvt ? 3'd1
                                 : (sfpu_launch_fdiv ? 3'd2 : 3'd4));
                sfpu_req_op_r   <= (sfpu_launch_fma || sfpu_launch_cvt) ? ex_fp.fpu_op : FPU_FROUND;
                sfpu_req_sub_r  <= sfpu_launch_div ? {1'b0, ex1.op_code[1:0]} : ex_fp.fpu_sub;
                sfpu_req_dbl_r  <= ex_fp.fpu_double;
                sfpu_req_rm_r   <= ex_fp.fpu_rm;
                sfpu_req_a_r    <= sfpu_launch_div ? {32'd0, ex1_a} : ex_fp_a;
                sfpu_req_b_r    <= sfpu_launch_div ? {32'd0, ex1_b} : ex_fp_b;
                sfpu_req_c_r    <= ex_fp.c_raw;
                sfpu_req_id_r   <= sfpu_free_id;

                sfpu_tab[sfpu_free_id].valid    <= 1'b1;
                sfpu_tab[sfpu_free_id].squashed <= 1'b0;
                sfpu_tab[sfpu_free_id].is_fpu   <= !sfpu_launch_div;
                sfpu_tab[sfpu_free_id].bmask    <= clear_bm(sfpu_launch_div ? ex1.bmask : ex_fp.bmask);
                sfpu_tab[sfpu_free_id].rd_write <= sfpu_launch_div ? ex1.rd_write : ex_fp.rd_write;
                sfpu_tab[sfpu_free_id].rd_fp    <= sfpu_launch_div ? 1'b0 : ex_fp.rd_fp;
                sfpu_tab[sfpu_free_id].prd      <= sfpu_launch_div ? ex1.prd : ex_fp.prd;
                sfpu_tab[sfpu_free_id].rob_idx  <= sfpu_launch_div ? ex1.rob_idx : ex_fp.rob_idx;
            end
            else if (sfpu_req_v_r && fpu_req_ready) begin
                sfpu_req_v_r <= 1'b0;
            end
        end
    end

    // Non-reset Fetch Queue, BP Info Buffer, & Even/Odd Banked ROB Payload Distributed RAMs.
    always_ff @(posedge clk) begin
        if (!frontend_flush && f2_push_valid) begin
            for (int i = 0; i < 4; i++) begin
                if (3'(i) < f2_push_cnt) begin
                    fq[fq_tail + FQ_W'(i)] <= f2_push_items[i];
                end
            end
        end
        if (!frontend_flush && f2_bp_push) begin
            bp_buf[bp_wr_ptr] <= f2_use_bp_info;
        end

        if (!full_flush && !br_mispredict) begin
            rob_pay_t p0, p1;
            p0.pc       = rn0.pc;
            p0.rd_write = rn0.op.rd_write;
            p0.rd_fp    = rn0.op.rd_fp;
            p0.rd       = rn0.op.rd;
            p0.new_prd  = rn0_new_p;
            p0.old_prd  = rn0_old_p;
            p0.is_store = op_is_st(rn0.op);
            p0.sq_idx   = rn0_sq_i;

            p1.pc       = rn1.pc;
            p1.rd_write = rn1.op.rd_write;
            p1.rd_fp    = rn1.op.rd_fp;
            p1.rd       = rn1.op.rd;
            p1.new_prd  = rn1_new_p;
            p1.old_prd  = rn1_old_p;
            p1.is_store = op_is_st(rn1.op);
            p1.sq_idx   = rn1_sq_i;

            if (disp0 && !rn0_rob_i[0]) begin
                rob_pay_even[rn0_rob_i[ROB_W-1:1]] <= p0;
            end
            else if (disp1 && !rn1_rob_i[0]) begin
                rob_pay_even[rn1_rob_i[ROB_W-1:1]] <= p1;
            end

            if (disp0 && rn0_rob_i[0]) begin
                rob_pay_odd[rn0_rob_i[ROB_W-1:1]] <= p0;
            end
            else if (disp1 && rn1_rob_i[0]) begin
                rob_pay_odd[rn1_rob_i[ROB_W-1:1]] <= p1;
            end
        end
    end

    // =========================================================================
    // Simulation-Only Architectural Retirement Reporter (0 LUTs in synthesis!)
    // =========================================================================
`ifndef SYNTHESIS
    logic [63:0] sim_order;
    retirement_t rep_out [0:1];
    logic        sim_halted_pub;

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
            sim_order      <= 64'd0;
            sim_halted_pub <= 1'b0;
            rep_out[0]     <= '0;
            rep_out[1]     <= '0;
            for (int i = 0; i < ROB_DEPTH; i++) rob_sim[i] <= '0;
        end
        else begin
            logic [63:0] n_ord;
            int          max_lanes;
            n_ord      = sim_order;
            max_lanes  = ($size(report.retired) < 2) ? $size(report.retired) : 2;
            rep_out[0] <= '0;
            rep_out[1] <= '0;

            // Populate sim metadata on dispatch
            if (!full_flush && !br_mispredict) begin
                if (disp0) begin
                    rob_sim[rn0_rob_i]             <= '0;
                    rob_sim[rn0_rob_i].instruction <= rn0.op.raw_instr;
                    rob_sim[rn0_rob_i].pc_after    <= rn0_next_seq_pc;
                end
                if (disp1) begin
                    rob_sim[rn1_rob_i]             <= '0;
                    rob_sim[rn1_rob_i].instruction <= rn1.op.raw_instr;
                    rob_sim[rn1_rob_i].pc_after    <= rn1_next_seq_pc;
                end
            end

            // Populate sim results on completion
            if (ex0.valid && !is_squashed(ex0.bmask)) begin
                if (ex0.fu == IQ_BR) begin
                    rob_sim[ex0.rob_idx].pc_after <= br_correct_pc;
                    rob_sim[ex0.rob_idx].rd_value <= ex0.next_seq_pc;
                end
                else begin
                    rob_sim[ex0.rob_idx].rd_value <= alu0_res;
                end
            end
            if (ex1.valid && (ex1.fu == IQ_ALU) && !is_squashed(ex1.bmask)) begin
                rob_sim[ex1.rob_idx].rd_value <= alu1_res;
            end
            if (mul_out_ok) begin
                rob_sim[mul_out_tag[4:0]].rd_value <= mul_out_res;
            end
            if (p3_take_sfpu) begin
                rob_sim[sfpu_rent.rob_idx].rd_value <= fpu_resp_data[31:0];
            end
            if (p3_take_ffast_hold) begin
                rob_sim[ffast_hold_tag[4:0]].rd_value <= ffast_hold_res[31:0];
            end
            if (p3_take_ffast) begin
                rob_sim[ffast_out_tag[4:0]].rd_value <= ffast_out_res[31:0];
            end
            if (lsu_load_comp) begin
                logic [31:0] laddr;
                lsu_op_t     lop;
                logic [3:0]  wm;
                laddr = ex_ld_sq_full_hit ? ex_lsu_addr   : lsu_out_addr;
                lop   = ex_ld_sq_full_hit ? ex_lsu.lsu_op : lsu_out_op;
                wm    = sim_word_mask(lop, laddr[1:0]);
                rob_sim[lsu_comp_rob].rd_value   <= lsu_comp_data[31:0];
                rob_sim[lsu_comp_rob].mem_done   <= 1'b1;
                rob_sim[lsu_comp_rob].mem_addr   <= laddr;
                rob_sim[lsu_comp_rob].read_mask  <= wm;
                rob_sim[lsu_comp_rob].read_value <= (lsu_comp_data[31:0] << {laddr[1:0], 3'b000}) &
                                                    {{8{wm[3]}}, {8{wm[2]}}, {8{wm[1]}}, {8{wm[0]}}};
            end
            if (ex_st_agu_ok && !ex_st_misalign) begin
                logic [3:0] wm;
                wm = sim_word_mask(ex_st.lsu_op, ex_st_addr[1:0]);
                rob_sim[ex_st.rob_idx].mem_done    <= 1'b1;
                rob_sim[ex_st.rob_idx].mem_addr    <= ex_st_addr;
                rob_sim[ex_st.rob_idx].write_mask  <= wm;
                rob_sim[ex_st.rob_idx].write_value <= (ex_st_raw_wdata[31:0] << {ex_st_addr[1:0], 3'b000}) &
                                                      {{8{wm[3]}}, {8{wm[2]}}, {8{wm[1]}}, {8{wm[0]}}};
            end

            // Publish up to 2 architectural retirements per cycle!
            if (halt_on_wfi && !sim_halted_pub) begin
                retirement_t r;
                r             = '0;
                r.valid       = 1'b1;
                r.order       = n_ord;
                r.pc          = wfi_pc;
                r.instruction = wfi_raw_instr;
                r.pc_after    = wfi_next_pc;
                r.halt        = 1'b1;
                rep_out[0]   <= r;
                n_ord         = n_ord + 64'd1;
                sim_halted_pub <= 1'b1;
            end
            else if (wake_from_wfi) begin
                retirement_t r;
                r             = '0;
                r.valid       = 1'b1;
                r.order       = n_ord;
                r.pc          = wfi_pc;
                r.instruction = wfi_raw_instr;
                r.pc_after    = wfi_next_pc;
                rep_out[0]   <= r;
                n_ord         = n_ord + 64'd1;
            end
            else if (cm0_trap_r) begin
                retirement_t r;
                r             = '0;
                r.valid       = 1'b1;
                r.order       = n_ord;
                r.pc          = cm0_trap_pc_r;
                r.instruction = cm0_trap_instr_r;
                r.pc_after    = trap_vector_pc;
                r.trap        = 1'b1;
                r.cause       = trap_cause;
                rep_out[0]   <= r;
                n_ord         = n_ord + 64'd1;
            end
            else if (trap_take) begin
                retirement_t r;
                r             = '0;
                r.valid       = 1'b1;
                r.order       = n_ord;
                r.pc          = trap_pc;
                r.instruction = trap_raw_instr;
                r.pc_after    = trap_vector_pc;
                r.trap        = 1'b1;
                r.cause       = trap_cause;
                rep_out[0]   <= r;
                n_ord         = n_ord + 64'd1;
            end
            else if (atom_finish_ok) begin
                retirement_t r;
                r                  = '0;
                r.valid            = 1'b1;
                r.order            = n_ord;
                r.pc               = atom_pc;
                r.instruction      = atom_raw_instr;
                r.pc_after         = atom_next_pc;
                r.rd_write         = atom_rd_write;
                r.rd               = atom_rd_write ? atom_rd : 5'd0;
                r.rd_value         = atom_rd_write ? dc_resp_rdata[31:0] : 32'd0;
                r.memory_completed = 1'b1;
                r.memory_address   = atom_addr;
                if (atom_op == LSU_SC_W) begin
                    if (dc_resp_rdata[31:0] == 32'd0) begin
                        r.write_mask  = 4'b1111;
                        r.write_value = atom_wdata32;
                    end
                end
                else if (atom_op == LSU_LR_W) begin
                    r.read_mask  = 4'b1111;
                    r.read_value = dc_resp_rdata[31:0];
                end
                else begin
                    logic [31:0] old_v, src_v, new_v;
                    old_v = dc_resp_rdata[31:0];
                    src_v = atom_wdata32;
                    case (atom_op)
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
                    r.read_mask   = 4'b1111;
                    r.read_value  = old_v;
                    r.write_mask  = 4'b1111;
                    r.write_value = new_v;
                end
                rep_out[0] <= r;
                n_ord       = n_ord + 64'd1;
            end
            else if (retire_serial0) begin
                retirement_t r;
                r             = '0;
                r.valid       = 1'b1;
                r.order       = n_ord;
                r.pc          = rn0.pc;
                r.instruction = rn0.op.raw_instr;
                r.pc_after    = mret_take ? mepc_val : rn0_next_seq_pc;
                if (csr_wb_en && rn0.op.rd != 5'd0) begin
                    r.rd_write = 1'b1;
                    r.rd       = rn0.op.rd;
                    r.rd_value = csr_wb_val;
                end
                rep_out[0] <= r;
                n_ord       = n_ord + 64'd1;
            end
            else begin
                if (cm0_ok) begin
                    retirement_t r;
                    r                  = '0;
                    r.valid            = 1'b1;
                    r.order            = n_ord;
                    r.pc               = cm0_pay.pc;
                    r.instruction      = rob_sim[rob_head].instruction;
                    r.pc_after         = rob_sim[rob_head].pc_after;
                    r.rd_write         = cm0_pay.rd_write && !cm0_pay.rd_fp && (cm0_pay.rd != 5'd0);
                    r.rd               = r.rd_write ? cm0_pay.rd : 5'd0;
                    r.rd_value         = r.rd_write ? rob_sim[rob_head].rd_value : 32'd0;
                    r.memory_completed = rob_sim[rob_head].mem_done;
                    r.memory_address   = rob_sim[rob_head].mem_addr;
                    r.read_mask        = rob_sim[rob_head].read_mask;
                    r.write_mask       = rob_sim[rob_head].write_mask;
                    r.read_value       = rob_sim[rob_head].read_value;
                    r.write_value      = rob_sim[rob_head].write_value;
                    rep_out[0]        <= r;
                    n_ord              = n_ord + 64'd1;
                end
                if (cm1_ok && max_lanes >= 2) begin
                    retirement_t r;
                    r                  = '0;
                    r.valid            = 1'b1;
                    r.order            = n_ord;
                    r.pc               = cm1_pay.pc;
                    r.instruction      = rob_sim[rob_head1].instruction;
                    r.pc_after         = rob_sim[rob_head1].pc_after;
                    r.rd_write         = cm1_pay.rd_write && !cm1_pay.rd_fp && (cm1_pay.rd != 5'd0);
                    r.rd               = r.rd_write ? cm1_pay.rd : 5'd0;
                    r.rd_value         = r.rd_write ? rob_sim[rob_head1].rd_value : 32'd0;
                    r.memory_completed = rob_sim[rob_head1].mem_done;
                    r.memory_address   = rob_sim[rob_head1].mem_addr;
                    r.read_mask        = rob_sim[rob_head1].read_mask;
                    r.write_mask       = rob_sim[rob_head1].write_mask;
                    r.read_value       = rob_sim[rob_head1].read_value;
                    r.write_value      = rob_sim[rob_head1].write_value;
                    rep_out[1]        <= r;
                    n_ord              = n_ord + 64'd1;
                end
            end

            sim_order <= n_ord;
        end
    end
`else
    always_comb begin
        for (int lane = 0; lane < $size(report.retired); lane++) begin
            report.retired[lane] = '0;
        end
    end
`endif
endmodule
`endif
