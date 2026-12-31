`include "riscv_pkg.vh"
`include "memory_map_pkg.vh"
`include "memory_bus_pkg.vh"
`include "core_uarch_pkg.vh"
`include "trap_causes_pkg.vh"

// Vortex RV32IMAFDB_Zicsr_Zifencei_Zbc_Zicond pipelined processor core.
// Parameterized on SUPER_ISSUE (1 = scalar, 2 = 2-wide superscalar).
//
// Pipeline:
//   F0 (PC + Gshare/BTB/RAS) -> F1 (64-bit I-cache) -> 8-entry Fetch Queue
//   -> D (Dual Decode + 4R3W Int RF + 3R2W FP RF + Scoreboard)
//   -> E1 (Dual ALU + Branch + AGU + Mul0 + Div/FPU issue)
//   -> E2 (64-bit D-cache + Mul1 + Trap check)
//   -> WB (Dual Commit + Background FPU/Div Commit)
module vortex_core #(
    parameter riscv_pkg::word_t PC_INIT = 32'h0000_0000,
    parameter logic [31:0]      HART_ID = 32'd0,
    parameter int               SUPER_ISSUE = core_uarch_pkg::SUPER_ISSUE
) (
    input  logic                     clk,
    input  logic                     n_rst,

    // 64-bit I-cache interface.
    output logic                     ic_req_valid,
    output riscv_pkg::word_t         ic_req_addr,
    output logic                     ic_flush,
    output logic                     ic_invalidate,
    input  logic                     ic_invalidate_done,
    input  logic                     ic_req_ready,
    input  logic                     ic_resp_valid,
    input  logic                     ic_resp_fault,
    input  memory_bus_pkg::beat_t    ic_resp_data,

    // 64-bit D-cache interface.
    output logic                     dc_req_valid,
    input  logic                     dc_req_ready,
    output riscv_pkg::word_t         dc_req_addr,
    output logic                     dc_req_write,
    output core_uarch_pkg::mem_size_t dc_req_size,
    output logic                     dc_req_unsigned,
    output core_uarch_pkg::amo_op_t  dc_req_amo,
    output logic [63:0]              dc_req_wdata,
    input  logic                     dc_resp_valid,
    input  logic                     dc_resp_fault,
    input  logic [63:0]              dc_resp_rdata,
    output logic                     dc_clean_req,
    input  logic                     dc_clean_done,
    output logic                     dc_halt_req,
    input  logic                     dc_wb_error,
    input  riscv_pkg::word_t         dc_wb_error_line,

    // Interrupts and halt status.
    input  logic                     soft_irq,
    input  logic                     timer_irq,
    input  logic                     external_irq,
    output logic                     halted
);
    import riscv_pkg::*;
    import memory_map_pkg::*;
    import memory_bus_pkg::*;
    import core_uarch_pkg::*;
    import trap_causes_pkg::*;

    // =========================================================================
    // Pipeline Packet Definitions
    // =========================================================================
    typedef struct packed {
        word_t       pc;
        word_t       instr;
        logic        fault;
        bpred_meta_t bp;
    } raw_fetch_t;

    typedef struct packed {
        word_t        pc;
        word_t        instr;
        logic         fault;
        bpred_meta_t  bp;
        decoded_uop_t uop;
    } fq_entry_t;

    typedef struct packed {
        word_t        pc;
        word_t        instr;
        decoded_uop_t uop;
        bpred_meta_t  bp;
        word_t        rs1_val;
        word_t        rs2_val;
        logic [63:0]  fp_rs1;
        logic [63:0]  fp_rs2;
        logic [63:0]  fp_rs3;
    } e1_lane_t;

    typedef struct packed {
        logic         valid;
        word_t        pc;
        logic [4:0]   rd;
        logic         rd_write;
        logic         rd_fp;
        logic         is_load;
        logic         is_mul;
        logic         is_lsu;
        logic         is_amo;
        logic         fp_double;
        word_t        result;
        logic         trap;
        word_t        trap_cause;
        word_t        trap_val;
    } e2_lane_t;

    typedef struct packed {
        logic         valid;
        logic [4:0]   rd;
        logic         rd_write;
        logic         rd_fp;
        logic [63:0]  data;
    } wb_lane_t;

    // =========================================================================
    // Control / Redirect / Stall Signals
    // =========================================================================
    typedef enum logic [3:0] {
        SYS_RUN,
        SYS_CSR_EXEC,
        SYS_TRAP_EXEC,
        SYS_MRET_EXEC,
        SYS_WFI_RET,
        SYS_WFI,
        SYS_FENCE_CLEAN,
        SYS_FENCE_CLEAN_REL,
        SYS_FENCE_IC,
        SYS_FENCE_IC_REL,
        SYS_HALTED
    } sys_state_t;

    sys_state_t sys_state;
    word_t      sys_resume_pc;
    logic       sys_fence_i_r;
    word_t      sys_trap_pc_r;
    word_t      sys_trap_cause_r;
    word_t      sys_trap_val_r;
    csr_op_t    sys_csr_op_r;
    csridx_t    sys_csr_addr_r;
    logic [4:0] sys_csr_rd_r;
    logic       sys_csr_rd_write_r;
    logic       sys_csr_write_r;
    word_t      sys_csr_src_r;
    word_t      sys_csr_old_r;
    word_t      sys_csr_pc_r;

    logic       redirect;
    word_t      redirect_pc;

    logic       ex_redirect;
    word_t      ex_redirect_pc;
    logic       e2_trap_fire;
    word_t      e2_trap_pc;
    word_t      e2_trap_cause;
    word_t      e2_trap_val;
    logic       sys_redirect;
    word_t      sys_redirect_pc;

    (* max_fanout = 64 *) logic e2_stall;
    (* max_fanout = 64 *) logic e1_stall;

    // Simulation-only +FINISH_ON_WFI support for Prism's system_tb.
    logic finish_on_wfi;
`ifndef SYNTHESIS
    initial finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
`else
    assign finish_on_wfi = 1'b0;
`endif

    // =========================================================================
    // CSR File
    // =========================================================================
    logic        csr_read_en;
    csridx_t     csr_addr;
    word_t       csr_rdata;
    logic        csr_write_en;
    word_t       csr_wdata;
    logic [1:0]  retired_count;
    logic [1:0]  retired_count_r;
    logic        trap_enter;
    word_t       trap_pc;
    word_t       trap_cause;
    word_t       trap_val;
    logic        mret_exec;
    logic        fp_dirty_set;
    logic        fflags_we;
    logic [4:0]  fflags_set;
    logic        irq_pending;
    logic        wfi_wake;
    word_t       irq_cause;
    word_t       mtvec_val;
    word_t       mepc_val;
    logic [1:0]  mstatus_fs;
    logic [2:0]  frm_val;
    logic        mie_nonzero;

    vortex_csr #(.HART_ID(HART_ID)) csr_i (
        .clk(clk),
        .n_rst(n_rst),
        .csr_read_en(csr_read_en),
        .csr_addr(csr_addr),
        .csr_rdata(csr_rdata),
        .csr_write_en(csr_write_en),
        .csr_wdata(csr_wdata),
        .retired_count(retired_count_r),
        .trap_enter(trap_enter),
        .trap_pc(trap_pc),
        .trap_cause(trap_cause),
        .trap_val(trap_val),
        .mret_exec(mret_exec),
        .fp_dirty_set(fp_dirty_set),
        .fflags_we(fflags_we),
        .fflags_set(fflags_set),
        .soft_irq(soft_irq),
        .timer_irq(timer_irq),
        .external_irq(external_irq),
        .wb_error(dc_wb_error),
        .wb_error_line(dc_wb_error_line),
        .irq_pending(irq_pending),
        .wfi_wake(wfi_wake),
        .irq_cause(irq_cause),
        .mtvec_out(mtvec_val),
        .mepc_out(mepc_val),
        .mstatus_fs(mstatus_fs),
        .frm_out(frm_val),
        .mie_nonzero(mie_nonzero)
    );

    // =========================================================================
    // Fetch Stage (F0 -> F1 I$ -> F2 Dual Decode -> 8-entry Pre-Decoded Queue)
    // =========================================================================
    word_t       f0_pc;
    logic        f1_expect_r;
    word_t       f1_pc_r;
    logic        f1_pred_taken_r;
    logic        f1_pred_slot_r;
    bpred_meta_t f1_pred_meta_r;

    // F2 raw instruction buffer (decouples I$ BRAM from dual decode and FQ).
    logic        f2_v0_r;
    logic        f2_v1_r;
    raw_fetch_t  f2_ent0_r;
    raw_fetch_t  f2_ent1_r;

    // 8-entry Fetch Queue stored in two 4-entry Even/Odd lut_ram banks (zero shift muxes).
    localparam int FQ_ENTRY_W = $bits(fq_entry_t);
    logic [2:0] fq_head;
    logic [2:0] fq_tail;
    logic [3:0] fq_count;
    logic [1:0] fq_even_raddr_r;
    logic [1:0] fq_odd_raddr_r;

    // Branch predictor signals.
    logic        bp_pred_taken;
    logic        bp_pred_slot;
    word_t       bp_pred_target;
    bpred_meta_t bp_pred_meta;

    logic        bp_upd_valid;
    word_t       bp_upd_pc;
    logic        bp_upd_is_cond;
    logic        bp_upd_is_call;
    logic        bp_upd_is_ret;
    logic        bp_upd_taken;
    word_t       bp_upd_target;
    logic        bp_upd_mispredict;
    bpred_meta_t bp_upd_meta;

    // Exact in-flight instruction count across FQ(8) + F2 + F1; launching 2 more keeps total <= 8.
    wire [1:0] f2_push_cnt  = {1'b0, f2_v0_r} + {1'b0, f2_v1_r};
    wire [3:0] fq_inflight  = fq_count + {2'b0, f2_push_cnt} + (f1_expect_r ? 4'd2 : 4'd0);
    wire       f0_can_fetch = (sys_state == SYS_RUN) && !redirect && (fq_inflight <= 4'd6);
    wire       f0_fire      = f0_can_fetch && ic_req_ready;

    vortex_bpred bpred_i (
        .clk(clk),
        .n_rst(n_rst),
        .invalidate(ic_invalidate),
        .fetch_en(f0_fire),
        .fetch_pc(f0_pc),
        .pred_taken(bp_pred_taken),
        .pred_slot(bp_pred_slot),
        .pred_target(bp_pred_target),
        .pred_meta(bp_pred_meta),
        .upd_valid(bp_upd_valid),
        .upd_pc(bp_upd_pc),
        .upd_is_cond(bp_upd_is_cond),
        .upd_is_call(bp_upd_is_call),
        .upd_is_ret(bp_upd_is_ret),
        .upd_taken(bp_upd_taken),
        .upd_target(bp_upd_target),
        .upd_mispredict(bp_upd_mispredict),
        .upd_meta(bp_upd_meta)
    );

    assign ic_req_valid  = f0_can_fetch;
    assign ic_req_addr   = {f0_pc[31:3], 3'b000};
    assign ic_flush      = redirect;
    assign ic_invalidate = (sys_state == SYS_FENCE_IC);

    // F1 outputs feeding F2 raw fetch registers.
    logic       f1_push_valid;
    logic       f1_push0;
    logic       f1_push1;
    raw_fetch_t f1_ent0;
    raw_fetch_t f1_ent1;

    always_comb begin
        f1_push_valid = ic_resp_valid && f1_expect_r;
        f1_push0 = f1_push_valid && !f1_pc_r[2];
        f1_push1 = f1_push_valid && (f1_pc_r[2] || !(f1_pred_taken_r && !f1_pred_slot_r));

        f1_ent0.pc    = {f1_pc_r[31:3], 3'b000};
        f1_ent0.instr = ic_resp_data[31:0];
        f1_ent0.fault = ic_resp_fault;
        f1_ent0.bp    = f1_pred_meta_r;
        f1_ent0.bp.pred_taken = f1_pred_taken_r && !f1_pred_slot_r;

        f1_ent1.pc    = {f1_pc_r[31:3], 3'b100};
        f1_ent1.instr = ic_resp_data[63:32];
        f1_ent1.fault = ic_resp_fault;
        f1_ent1.bp    = f1_pred_meta_r;
        f1_ent1.bp.pred_taken = f1_pred_taken_r && f1_pred_slot_r;
    end

    // F2 Dual Decode (from pure F2 FFs -> Pre-Decoded Fetch Queue).
    decoded_uop_t f2_uop0, f2_uop1;
    fq_entry_t    f2_fq0, f2_fq1;

    vortex_decode dec0_i (
        .instr(f2_ent0_r.instr),
        .mstatus_fs(mstatus_fs),
        .frm_csr(frm_val),
        .uop(f2_uop0)
    );

    vortex_decode dec1_i (
        .instr(f2_ent1_r.instr),
        .mstatus_fs(mstatus_fs),
        .frm_csr(frm_val),
        .uop(f2_uop1)
    );

    always_comb begin
        f2_fq0.pc    = f2_ent0_r.pc;
        f2_fq0.instr = f2_ent0_r.instr;
        f2_fq0.fault = f2_ent0_r.fault;
        f2_fq0.bp    = f2_ent0_r.bp;
        f2_fq0.uop   = f2_uop0;

        f2_fq1.pc    = f2_ent1_r.pc;
        f2_fq1.instr = f2_ent1_r.instr;
        f2_fq1.fault = f2_ent1_r.fault;
        f2_fq1.bp    = f2_ent1_r.bp;
        f2_fq1.uop   = f2_uop1;
    end

    // =========================================================================
    // Pipeline Registers & Scoreboards
    // =========================================================================
    logic     e1_l0_v, e1_l1_v;
    e1_lane_t e1_l0, e1_l1;
    e2_lane_t e2_l0, e2_l1;
    wb_lane_t wb_l0, wb_l1;

    // Registered E2 branch resolution & predictor update state.
    logic        e2_br_valid_r;
    logic        e2_br_in_l0_r;
    logic        e2_br_taken_r;
    word_t       e2_br_target_r;
    word_t       e2_br_fallthru_r;
    word_t       e2_br_pc_r;
    logic        e2_br_is_cond_r;
    logic        e2_br_is_call_r;
    logic        e2_br_is_ret_r;
    bpred_meta_t e2_br_meta_r;

    // Scoreboards for out-of-order completion units (Div, FPU).
    logic [31:0] int_sb;
    logic [31:0] fp_sb;

    // Execution unit status.
    logic        mul_valid_out;
    word_t       mul_result_out;
    logic        div_busy;
    logic        div_done;
    logic [4:0]  div_rd_out;
    word_t       div_result_out;
    logic        fpu_ready;
    logic        fpu_busy;
    logic        fpu_fma_wb_next_v;
    logic [4:0]  fpu_fma_wb_next_rd;
    logic        fpu_valid_out;
    logic [4:0]  fpu_rd_out;
    logic        fpu_rdfp_out;
    logic [63:0] fpu_result_out;
    logic [4:0]  fpu_fflags_out;

    // Background WB arbitration on Port 2 of Int RF (FPU int has priority over Div).
    wire fpu_int_wb = fpu_valid_out && !fpu_rdfp_out;
    wire fpu_fp_wb  = fpu_valid_out &&  fpu_rdfp_out;
    wire div_int_wb = div_done && !fpu_int_wb;

    wire       rf_int_we2    = fpu_int_wb || div_int_wb;
    wire [4:0] rf_int_waddr2 = fpu_int_wb ? fpu_rd_out : div_rd_out;
    wire [31:0] rf_int_wdata2 = fpu_int_wb ? fpu_result_out[31:0] : div_result_out;

    // Pre-computed E1 integer bypass selectors (3-bit FFs -> pure 5:1 mux in E1,
    // eliminating all 5-bit rd==rs comparators from the E1 ALU/AGU/Branch path).
    // Encoding: 0=saved, 1=e2_l1, 2=e2_l0, 3=wb_l1, 4=wb_l0.
    logic [2:0] e1_l0_rs1_sel_r, e1_l0_rs2_sel_r;
    logic [2:0] e1_l1_rs1_sel_r, e1_l1_rs2_sel_r;

    // Compact FF shadow of issue/hazard/register-index metadata for FQ entries
    // so RF reads, hazard checks, pairing, and bypass-select read pure FFs
    // (completely decoupling the D-stage issue path from fq_even/odd lut_ram).
    typedef struct packed {
        logic [4:0] rs1;
        logic [4:0] rs2;
        logic [4:0] rs3;
        logic [4:0] rd;
        fu_t        fu;
        logic       rs1_used;
        logic       rs2_used;
        logic       rs1_fp;
        logic       rs2_fp;
        logic       rs3_fp;
        logic       rd_write;
        logic       rd_fp;
        logic       any_fp_rs;
        logic       is_serializing;
        logic       is_amo;
        logic       fault;
        logic       illegal;
        logic       pred_taken;
    } fq_iss_t;

    fq_iss_t fq_iss [8];
    fq_iss_t d0_iss_r;
    fq_iss_t d1_iss_r;

    // =========================================================================
    // Issue Stage (D2): Even/Odd Banked lut_ram Fetch Queue + RF + Dual Issue
    // =========================================================================
    wire [2:0]  fq_tail_p1  = fq_tail + 3'd1;
    fq_entry_t  f2_first;
    fq_entry_t  f2_second;
    fq_iss_t    f2_first_iss;
    fq_iss_t    f2_second_iss;
    assign f2_first  = f2_v0_r ? f2_fq0 : f2_fq1;
    assign f2_second = f2_fq1;

    function automatic fq_iss_t make_fq_iss(input fq_entry_t e);
        return '{
            rs1:            e.uop.rs1,
            rs2:            e.uop.rs2,
            rs3:            e.uop.rs3,
            rd:             e.uop.rd,
            fu:             e.uop.fu,
            rs1_used:       e.uop.rs1_used,
            rs2_used:       e.uop.rs2_used,
            rs1_fp:         e.uop.rs1_fp,
            rs2_fp:         e.uop.rs2_fp,
            rs3_fp:         e.uop.rs3_fp,
            rd_write:       e.uop.rd_write,
            rd_fp:          e.uop.rd_fp,
            any_fp_rs:      e.uop.rs1_fp || e.uop.rs2_fp || e.uop.rs3_fp,
            is_serializing: e.uop.is_serializing,
            is_amo:         (e.uop.amo_op != AMO_NONE),
            fault:          e.fault,
            illegal:        e.uop.illegal,
            pred_taken:     e.bp.pred_taken
        };
    endfunction

    assign f2_first_iss  = make_fq_iss(f2_first);
    assign f2_second_iss = make_fq_iss(f2_second);

    wire                  fq_even_we    = !redirect && (fq_tail[0] ? (f2_push_cnt == 2'd2) : (f2_push_cnt >= 2'd1));
    wire                  fq_odd_we     = !redirect && (fq_tail[0] ? (f2_push_cnt >= 2'd1) : (f2_push_cnt == 2'd2));
    wire [1:0]            fq_even_waddr = fq_tail[0] ? fq_tail_p1[2:1] : fq_tail[2:1];
    wire [1:0]            fq_odd_waddr  = fq_tail[0] ? fq_tail[2:1]    : fq_tail_p1[2:1];
    wire [FQ_ENTRY_W-1:0] fq_even_wdata = fq_tail[0] ? f2_second       : f2_first;
    wire [FQ_ENTRY_W-1:0] fq_odd_wdata  = fq_tail[0] ? f2_first        : f2_second;
    logic [0:0][FQ_ENTRY_W-1:0] fq_even_rdata;
    logic [0:0][FQ_ENTRY_W-1:0] fq_odd_rdata;

    lut_ram #(.WIDTH(FQ_ENTRY_W), .ADDRESS_WIDTH(2), .READ_PORTS(1)) fq_even_ram (
        .clk(clk),
        .write_enable(fq_even_we),
        .write_address(fq_even_waddr),
        .write_data(fq_even_wdata),
        .read_address({fq_even_raddr_r}),
        .read_data(fq_even_rdata)
    );

    lut_ram #(.WIDTH(FQ_ENTRY_W), .ADDRESS_WIDTH(2), .READ_PORTS(1)) fq_odd_ram (
        .clk(clk),
        .write_enable(fq_odd_we),
        .write_address(fq_odd_waddr),
        .write_data(fq_odd_wdata),
        .read_address({fq_odd_raddr_r}),
        .read_data(fq_odd_rdata)
    );

    fq_entry_t    d_fq0, d_fq1;
    decoded_uop_t d_uop0, d_uop1;

    assign d_fq0  = fq_head[0] ? fq_entry_t'(fq_odd_rdata[0])  : fq_entry_t'(fq_even_rdata[0]);
    assign d_fq1  = fq_head[0] ? fq_entry_t'(fq_even_rdata[0]) : fq_entry_t'(fq_odd_rdata[0]);
    assign d_uop0 = d_fq0.uop;
    assign d_uop1 = d_fq1.uop;

    // Register File reads.
    logic [3:0][4:0]  int_raddr;
    logic [3:0][31:0] int_rdata;
    word_t            int_rdata0_raw;
    logic [2:0][4:0]  fp_raddr;
    logic [2:0][63:0] fp_rdata;

    // Select which lane drives the 3-port FP RF read (pure FF shadow indices).
    logic l1_uses_fp_rf;
    assign l1_uses_fp_rf = (SUPER_ISSUE >= 2) && (fq_count >= 4'd2) &&
                           !d0_iss_r.any_fp_rs && d1_iss_r.any_fp_rs;

    assign int_raddr[0] = d0_iss_r.rs1;
    assign int_raddr[1] = d0_iss_r.rs2;
    assign int_raddr[2] = d1_iss_r.rs1;
    assign int_raddr[3] = d1_iss_r.rs2;

    assign fp_raddr[0] = l1_uses_fp_rf ? d1_iss_r.rs1 : d0_iss_r.rs1;
    assign fp_raddr[1] = l1_uses_fp_rf ? d1_iss_r.rs2 : d0_iss_r.rs2;
    assign fp_raddr[2] = l1_uses_fp_rf ? d1_iss_r.rs3 : d0_iss_r.rs3;

    // WB port 0 also writes CSR rd when a CSR instruction commits in D.
    logic       sys_csr_rd_we;
    logic [4:0] sys_csr_rd_addr;
    word_t      sys_csr_rd_data;

    vortex_int_rf int_rf_i (
        .clk(clk),
        .n_rst(n_rst),
        .raddr(int_raddr),
        .rdata(int_rdata),
        .rdata0_raw(int_rdata0_raw),
        .we0(sys_csr_rd_we ? 1'b1 : (wb_l0.valid && wb_l0.rd_write && !wb_l0.rd_fp)),
        .bypass_w0(!sys_csr_rd_we),
        .waddr0(sys_csr_rd_we ? sys_csr_rd_addr : wb_l0.rd),
        .wdata0(sys_csr_rd_we ? sys_csr_rd_data : wb_l0.data[31:0]),
        .we1(wb_l1.valid && wb_l1.rd_write && !wb_l1.rd_fp),
        .waddr1(wb_l1.rd),
        .wdata1(wb_l1.data[31:0]),
        .we2(rf_int_we2),
        .waddr2(rf_int_waddr2),
        .wdata2(rf_int_wdata2)
    );

    // FP RF write port 0 = FPU output, port 1 = WB FP load (from either lane).
    wire        wb_fp_ld_we   = (wb_l0.valid && wb_l0.rd_write && wb_l0.rd_fp) ||
                                (wb_l1.valid && wb_l1.rd_write && wb_l1.rd_fp);
    wire [4:0]  wb_fp_ld_addr = (wb_l0.valid && wb_l0.rd_write && wb_l0.rd_fp) ? wb_l0.rd : wb_l1.rd;
    wire [63:0] wb_fp_ld_data = (wb_l0.valid && wb_l0.rd_write && wb_l0.rd_fp) ? wb_l0.data : wb_l1.data;

    vortex_fp_rf fp_rf_i (
        .clk(clk),
        .n_rst(n_rst),
        .raddr(fp_raddr),
        .rdata(fp_rdata),
        .we0(fpu_fp_wb),
        .waddr0(fpu_rd_out),
        .wdata0(fpu_result_out),
        .we1(wb_fp_ld_we),
        .waddr1(wb_fp_ld_addr),
        .wdata1(wb_fp_ld_data)
    );

    // Pure-FF scoreboards: fp_sb clears on RND2->OUT and E2->WB so consumers
    // issue on the WB/OUT cycle and read directly via fp_rf_i same-cycle bypass.
    logic [31:0] eff_int_sb;
    logic [31:0] eff_fp_sb;
    always_comb begin
        eff_int_sb    = int_sb;
        eff_int_sb[0] = 1'b0;
        eff_fp_sb     = fp_sb;
    end

    // Registered pipeline-empty check (severs wb/e2/div/fpu from issue0/1 and fq).
    logic pipe_empty_r;
    wire  pipe_empty_now = !e1_l0_v && !e1_l1_v &&
                           !e2_l0.valid && !e2_l1.valid &&
                           !wb_l0.valid && !wb_l1.valid &&
                           !div_busy && !fpu_busy;
    wire  pipe_empty     = pipe_empty_r && !e1_l0_v && !e1_l1_v;

    // Late-result producers currently in E1 (Load, Mul, or AMO in E1 -> 1-cycle stall for consumers)
    // and in-flight FP loads in E1/E2 (handled via eff_fp_sb!).
    wire e1_l0_late_int = e1_l0_v && e1_l0.uop.rd_write && !e1_l0.uop.rd_fp &&
                          (e1_l0.uop.fu inside {FU_LSU, FU_MUL, FU_DIV, FU_FPU});
    wire e1_l1_late_int = e1_l1_v && e1_l1.uop.rd_write && !e1_l1.uop.rd_fp &&
                          (e1_l1.uop.fu inside {FU_LSU, FU_MUL, FU_DIV, FU_FPU});
    wire e1_l0_sb_int   = e1_l0_v && e1_l0.uop.rd_write && !e1_l0.uop.rd_fp &&
                          (e1_l0.uop.fu inside {FU_DIV, FU_FPU});
    wire e1_l1_sb_int   = e1_l1_v && e1_l1.uop.rd_write && !e1_l1.uop.rd_fp &&
                          (e1_l1.uop.fu inside {FU_DIV, FU_FPU});
    wire e1_l0_late_fp  = e1_l0_v && e1_l0.uop.rd_write && e1_l0.uop.rd_fp;
    wire e1_l1_late_fp  = e1_l1_v && e1_l1.uop.rd_write && e1_l1.uop.rd_fp;
    wire e2_l0_fp_ld    = e2_l0.valid && e2_l0.rd_write && e2_l0.rd_fp;
    wire e2_l1_fp_ld    = e2_l1.valid && e2_l1.rd_write && e2_l1.rd_fp;

    // Helper: check if an issue-shadow entry has any RAW/WAW hazard against E1 or scoreboards.
    function automatic logic has_hazard(
        input fq_iss_t     u,
        input logic [31:0] isb,
        input logic [31:0] fsb,
        input logic        e1l0_li, input logic e1l0_si, input logic [4:0] e1l0_rd,
        input logic        e1l1_li, input logic e1l1_si, input logic [4:0] e1l1_rd,
        input logic        e1l0_lf, input logic e1l1_lf
    );
        logic h;
        h = 1'b0;
        // Integer RAW against scoreboard and E1 late producers.
        if (u.rs1_used && u.rs1 != 5'd0) begin
            if (isb[u.rs1] || (e1l0_li && e1l0_rd == u.rs1) || (e1l1_li && e1l1_rd == u.rs1)) begin
                h = 1'b1;
            end
        end
        if (u.rs2_used && u.rs2 != 5'd0) begin
            if (isb[u.rs2] || (e1l0_li && e1l0_rd == u.rs2) || (e1l1_li && e1l1_rd == u.rs2)) begin
                h = 1'b1;
            end
        end
        // Integer WAW against scoreboard and E1 Div/FPU producers.
        if (u.rd_write && !u.rd_fp && u.rd != 5'd0) begin
            if (isb[u.rd] || (e1l0_si && e1l0_rd == u.rd) || (e1l1_si && e1l1_rd == u.rd)) begin
                h = 1'b1;
            end
        end
        // FP RAW against scoreboard and E1 FP producers (E2 FP loads & s2 FMAs bypass into E1!).
        if (u.rs1_fp && (fsb[u.rs1] || (e1l0_lf && e1l0_rd == u.rs1) || (e1l1_lf && e1l1_rd == u.rs1))) begin
            h = 1'b1;
        end
        if (u.rs2_fp && (fsb[u.rs2] || (e1l0_lf && e1l0_rd == u.rs2) || (e1l1_lf && e1l1_rd == u.rs2))) begin
            h = 1'b1;
        end
        if (u.rs3_fp && (fsb[u.rs3] || (e1l0_lf && e1l0_rd == u.rs3) || (e1l1_lf && e1l1_rd == u.rs3))) begin
            h = 1'b1;
        end
        // FP WAW against scoreboard / E1 FP.
        if (u.rd_write && u.rd_fp && (fsb[u.rd] || (e1l0_lf && e1l0_rd == u.rd) || (e1l1_lf && e1l1_rd == u.rd))) begin
            h = 1'b1;
        end
        return h;
    endfunction

    logic l0_haz, l1_haz;
    assign l0_haz = has_hazard(d0_iss_r, eff_int_sb, eff_fp_sb,
                               e1_l0_late_int, e1_l0_sb_int, e1_l0.uop.rd,
                               e1_l1_late_int, e1_l1_sb_int, e1_l1.uop.rd,
                               e1_l0_late_fp, e1_l1_late_fp);
    assign l1_haz = has_hazard(d1_iss_r, eff_int_sb, eff_fp_sb,
                               e1_l0_late_int, e1_l0_sb_int, e1_l0.uop.rd,
                               e1_l1_late_int, e1_l1_sb_int, e1_l1.uop.rd,
                               e1_l0_late_fp, e1_l1_late_fp);

    // Check if an AMO is currently in E1 or E2 (block younger issue until AMO completes).
    wire amo_in_flight = (e1_l0_v && e1_l0.uop.amo_op != AMO_NONE) ||
                         (e2_l0.valid && e2_l0.is_amo);

    // Check functional unit availability for Div/FPU (E1 stalls cleanly if FPU !ready).
    wire e1_has_div = (e1_l0_v && e1_l0.uop.fu == FU_DIV) || (e1_l1_v && e1_l1.uop.fu == FU_DIV);
    wire div_avail  = !div_busy && !e1_has_div;
    wire fpu_avail  = 1'b1;

    wire l0_fu_ok = (d0_iss_r.fu == FU_DIV) ? div_avail :
                    (d0_iss_r.fu == FU_FPU) ? fpu_avail : 1'b1;
    wire l1_fu_ok = (d1_iss_r.fu == FU_DIV) ? div_avail :
                    (d1_iss_r.fu == FU_FPU) ? fpu_avail : 1'b1;

    // Interrupt taking: pause issue as soon as irq_pending rises; fire when pipe_empty!
    wire take_irq = (sys_state == SYS_RUN) && irq_pending && pipe_empty;

    // Serializing / system / fault execution at head of Fetch Queue (when pipe_empty).
    wire l0_is_sys_or_fault = (fq_count >= 4'd1) &&
                              (d0_iss_r.fault || d0_iss_r.illegal || (d0_iss_r.fu == FU_SYS));
    wire l0_is_amo          = (fq_count >= 4'd1) && !d0_iss_r.fault && d0_iss_r.is_amo;

    wire exec_sys_now = (sys_state == SYS_RUN) && !irq_pending &&
                        l0_is_sys_or_fault && pipe_empty;

    // Normal pipeline issue decision: compute l0_can and l1_indep_ok in parallel
    // purely from d0_iss_r/d1_iss_r FFs so issue/fq_head stay shallow.
    logic       l0_can;
    logic       l1_can;
    logic [1:0] can_pop_cnt;
    logic       issue0;
    logic       issue1;

    always_comb begin
        logic pair_dep;
        logic pair_struct_ok;
        logic pair_fp_rf_ok;
        logic pair_prec_ok;
        logic l1_indep_ok;

        l0_can = (sys_state == SYS_RUN) && !irq_pending &&
                 !amo_in_flight && (fq_count >= 4'd1) && !l0_is_sys_or_fault &&
                 !l0_haz && l0_fu_ok && (!l0_is_amo || pipe_empty);

        // Check RAW & WAW between Lane 0 and Lane 1 in parallel with l0_can.
        pair_dep = 1'b0;
        if (d0_iss_r.rd_write && !d0_iss_r.rd_fp && d0_iss_r.rd != 5'd0) begin
            if ((d1_iss_r.rs1_used && d1_iss_r.rs1 == d0_iss_r.rd) ||
                (d1_iss_r.rs2_used && d1_iss_r.rs2 == d0_iss_r.rd) ||
                (d1_iss_r.rd_write && !d1_iss_r.rd_fp && d1_iss_r.rd == d0_iss_r.rd)) begin
                pair_dep = 1'b1;
            end
        end
        if (d0_iss_r.rd_write && d0_iss_r.rd_fp) begin
            if ((d1_iss_r.rs1_fp && d1_iss_r.rs1 == d0_iss_r.rd) ||
                (d1_iss_r.rs2_fp && d1_iss_r.rs2 == d0_iss_r.rd) ||
                (d1_iss_r.rs3_fp && d1_iss_r.rs3 == d0_iss_r.rd) ||
                (d1_iss_r.rd_write && d1_iss_r.rd_fp && d1_iss_r.rd == d0_iss_r.rd)) begin
                pair_dep = 1'b1;
            end
        end

        // Structural unit conflicts: 2 ALUs, 1 Branch, 1 LSU, 1 Mul, 1 Div, 1 FPU.
        pair_struct_ok =
            !((d0_iss_r.fu == FU_BRANCH) && (d1_iss_r.fu == FU_BRANCH)) &&
            !((d0_iss_r.fu == FU_LSU)    && (d1_iss_r.fu == FU_LSU))    &&
            !((d0_iss_r.fu == FU_MUL)    && (d1_iss_r.fu == FU_MUL))    &&
            !((d0_iss_r.fu == FU_DIV)    && (d1_iss_r.fu == FU_DIV))    &&
            !((d0_iss_r.fu == FU_FPU)    && (d1_iss_r.fu == FU_FPU))    &&
            !(d0_iss_r.fu == FU_BRANCH && d0_iss_r.pred_taken);

        // At most one lane may read the 3-port FP RF in the same cycle.
        pair_fp_rf_ok = !(d0_iss_r.any_fp_rs && d1_iss_r.any_fp_rs);

        // Keep LSU/Div/FPU non-speculative behind Lane 0 Branch, and keep
        // Branch/Div/FPU separated from Lane 0 LSU so E2 branches never stall on D$.
        pair_prec_ok = !((d0_iss_r.fu == FU_BRANCH) && (d1_iss_r.fu inside {FU_LSU, FU_DIV, FU_FPU})) &&
                       !((d0_iss_r.fu == FU_LSU)    && (d1_iss_r.fu inside {FU_BRANCH, FU_DIV, FU_FPU}));

        l1_indep_ok = (SUPER_ISSUE >= 2) && (fq_count >= 4'd2) &&
                      !d1_iss_r.fault && !d1_iss_r.illegal &&
                      !d1_iss_r.is_serializing && !d0_iss_r.is_serializing &&
                      !l1_haz && l1_fu_ok &&
                      !pair_dep && pair_struct_ok && pair_fp_rf_ok && pair_prec_ok;

        l1_can      = l0_can && l1_indep_ok;
        can_pop_cnt = exec_sys_now ? 2'd1 : ({1'b0, l0_can} + {1'b0, l1_can});
        issue0      = l0_can && !e1_stall;
        issue1      = l1_can && !e1_stall;
    end

    // Precompute all 4 static FQ head+k issue-shadow candidates and run-mode
    // selections completely ahead of e1_stall so e1_stall enters only a 1-LUT 2:1 mux.
    wire [2:0] fq_head_p1        = fq_head + 3'd1;
    wire [2:0] fq_head_p2        = fq_head + 3'd2;
    wire [2:0] fq_head_p3        = fq_head + 3'd3;

    wire [2:0] fq_head_run       = (can_pop_cnt == 2'd0) ? fq_head :
                                   (can_pop_cnt == 2'd1) ? fq_head_p1 : fq_head_p2;
    wire [1:0] even_raddr_h0     = fq_head[0]    ? fq_head_p1[2:1] : fq_head[2:1];
    wire [1:0] odd_raddr_h0      = fq_head[0]    ? fq_head[2:1]    : fq_head_p1[2:1];
    wire [1:0] even_raddr_h1     = fq_head_p1[0] ? fq_head_p2[2:1] : fq_head_p1[2:1];
    wire [1:0] odd_raddr_h1      = fq_head_p1[0] ? fq_head_p1[2:1] : fq_head_p2[2:1];
    wire [1:0] even_raddr_h2     = fq_head_p2[0] ? fq_head_p3[2:1] : fq_head_p2[2:1];
    wire [1:0] odd_raddr_h2      = fq_head_p2[0] ? fq_head_p2[2:1] : fq_head_p3[2:1];
    wire [1:0] fq_even_raddr_run = (can_pop_cnt == 2'd0) ? even_raddr_h0 :
                                   (can_pop_cnt == 2'd1) ? even_raddr_h1 : even_raddr_h2;
    wire [1:0] fq_odd_raddr_run  = (can_pop_cnt == 2'd0) ? odd_raddr_h0 :
                                   (can_pop_cnt == 2'd1) ? odd_raddr_h1 : odd_raddr_h2;
    wire [3:0] fq_count_p0       = fq_count + {2'b0, f2_push_cnt};
    wire [3:0] fq_count_p1       = fq_count - 4'd1 + {2'b0, f2_push_cnt};
    wire [3:0] fq_count_p2       = fq_count - 4'd2 + {2'b0, f2_push_cnt};
    wire [3:0] fq_count_run      = (can_pop_cnt == 2'd0) ? fq_count_p0 :
                                   (can_pop_cnt == 2'd1) ? fq_count_p1 : fq_count_p2;

    function automatic fq_iss_t lookup_next_iss(
        input logic [2:0] idx,
        input logic [1:0] push_cnt,
        input logic [2:0] tail0,
        input logic [2:0] tail1,
        input fq_iss_t    first_i,
        input fq_iss_t    second_i,
        input fq_iss_t    stored_i
    );
        if ((push_cnt >= 2'd1) && (idx == tail0)) begin
            return first_i;
        end
        else if ((push_cnt == 2'd2) && (idx == tail1)) begin
            return second_i;
        end
        else begin
            return stored_i;
        end
    endfunction

    fq_iss_t iss_at_h0, iss_at_h1, iss_at_h2, iss_at_h3;
    fq_iss_t d0_iss_run, d1_iss_run;
    assign iss_at_h0  = lookup_next_iss(fq_head,    f2_push_cnt, fq_tail, fq_tail_p1, f2_first_iss, f2_second_iss, fq_iss[fq_head]);
    assign iss_at_h1  = lookup_next_iss(fq_head_p1, f2_push_cnt, fq_tail, fq_tail_p1, f2_first_iss, f2_second_iss, fq_iss[fq_head_p1]);
    assign iss_at_h2  = lookup_next_iss(fq_head_p2, f2_push_cnt, fq_tail, fq_tail_p1, f2_first_iss, f2_second_iss, fq_iss[fq_head_p2]);
    assign iss_at_h3  = lookup_next_iss(fq_head_p3, f2_push_cnt, fq_tail, fq_tail_p1, f2_first_iss, f2_second_iss, fq_iss[fq_head_p3]);
    assign d0_iss_run = (can_pop_cnt == 2'd0) ? iss_at_h0 :
                        (can_pop_cnt == 2'd1) ? iss_at_h1 : iss_at_h2;
    assign d1_iss_run = (can_pop_cnt == 2'd0) ? iss_at_h1 :
                        (can_pop_cnt == 2'd1) ? iss_at_h2 : iss_at_h3;

    wire [2:0] fq_head_next      = e1_stall ? fq_head         : fq_head_run;
    wire [1:0] fq_even_raddr_nxt = e1_stall ? fq_even_raddr_r : fq_even_raddr_run;
    wire [1:0] fq_odd_raddr_nxt  = e1_stall ? fq_odd_raddr_r  : fq_odd_raddr_run;
    wire [3:0] fq_count_next     = e1_stall ? fq_count_p0     : fq_count_run;
    fq_iss_t   d0_iss_next, d1_iss_next;
    assign d0_iss_next           = e1_stall ? iss_at_h0       : d0_iss_run;
    assign d1_iss_next           = e1_stall ? iss_at_h1       : d1_iss_run;

    // Precompute next-cycle E1 bypass-match selectors at D2 (runs in parallel with RF read).
    // Gated by rs*_used so AUIPC/LUI/OP_IMM keep SEL_SAVED (0) for pre-muxed pc/imm in E1.
    wire next_e2_l0_fwd = e1_l0_v && e1_l0.uop.rd_write && !e1_l0.uop.rd_fp &&
                          !(e1_l0.uop.fu inside {FU_LSU, FU_MUL, FU_DIV, FU_FPU});
    wire next_e2_l1_fwd = e1_l1_v && e1_l1.uop.rd_write && !e1_l1.uop.rd_fp &&
                          !(e1_l1.uop.fu inside {FU_LSU, FU_MUL, FU_DIV, FU_FPU});
    wire next_wb_l0_fwd = e2_l0.valid && !e2_l0_traps && e2_l0.rd_write && !e2_l0.rd_fp;
    wire next_wb_l1_fwd = e2_l1.valid && !e2_l0_traps && !e2_l1_traps && !e2_br_l0_kills_l1 &&
                          e2_l1.rd_write && !e2_l1.rd_fp;

    function automatic logic [2:0] compute_bypass_sel(
        input logic       used,
        input logic [4:0] r,
        input logic       e21_en, input logic [4:0] e21_rd,
        input logic       e20_en, input logic [4:0] e20_rd,
        input logic       wb1_en, input logic [4:0] wb1_rd,
        input logic       wb0_en, input logic [4:0] wb0_rd
    );
        if (!used || (r == 5'd0)) begin
            return 3'd0;
        end
        else if (e21_en && (e21_rd == r)) begin
            return 3'd1;
        end
        else if (e20_en && (e20_rd == r)) begin
            return 3'd2;
        end
        else if (wb1_en && (wb1_rd == r)) begin
            return 3'd3;
        end
        else if (wb0_en && (wb0_rd == r)) begin
            return 3'd4;
        end
        else begin
            return 3'd0;
        end
    endfunction

    logic [2:0] d_l0_rs1_sel, d_l0_rs2_sel, d_l1_rs1_sel, d_l1_rs2_sel;
    assign d_l0_rs1_sel = compute_bypass_sel(d0_iss_r.rs1_used, d0_iss_r.rs1, next_e2_l1_fwd, e1_l1.uop.rd, next_e2_l0_fwd, e1_l0.uop.rd, next_wb_l1_fwd, e2_l1.rd, next_wb_l0_fwd, e2_l0.rd);
    assign d_l0_rs2_sel = compute_bypass_sel(d0_iss_r.rs2_used, d0_iss_r.rs2, next_e2_l1_fwd, e1_l1.uop.rd, next_e2_l0_fwd, e1_l0.uop.rd, next_wb_l1_fwd, e2_l1.rd, next_wb_l0_fwd, e2_l0.rd);
    assign d_l1_rs1_sel = compute_bypass_sel(d1_iss_r.rs1_used, d1_iss_r.rs1, next_e2_l1_fwd, e1_l1.uop.rd, next_e2_l0_fwd, e1_l0.uop.rd, next_wb_l1_fwd, e2_l1.rd, next_wb_l0_fwd, e2_l0.rd);
    assign d_l1_rs2_sel = compute_bypass_sel(d1_iss_r.rs2_used, d1_iss_r.rs2, next_e2_l1_fwd, e1_l1.uop.rd, next_e2_l0_fwd, e1_l0.uop.rd, next_wb_l1_fwd, e2_l1.rd, next_wb_l0_fwd, e2_l0.rd);

    // =========================================================================
    // Execute Stage (E1): Pure-Mux Bypass + Dual ALU + Branch + AGU + Mul/Div/FPU
    // =========================================================================
    function automatic word_t select_bypass_int(
        input logic [2:0] sel,
        input word_t      saved,
        input word_t      e21_val,
        input word_t      e20_val,
        input word_t      wb1_val,
        input word_t      wb0_val
    );
        case (sel)
            3'd1:    return e21_val;
            3'd2:    return e20_val;
            3'd3:    return wb1_val;
            3'd4:    return wb0_val;
            default: return saved;
        endcase
    endfunction

    word_t e1_l0_rs1, e1_l0_rs2, e1_l1_rs1, e1_l1_rs2;
    assign e1_l0_rs1 = select_bypass_int(e1_l0_rs1_sel_r, e1_l0.rs1_val, e2_l1.result, e2_l0.result, wb_l1.data[31:0], wb_l0.data[31:0]);
    assign e1_l0_rs2 = select_bypass_int(e1_l0_rs2_sel_r, e1_l0.rs2_val, e2_l1.result, e2_l0.result, wb_l1.data[31:0], wb_l0.data[31:0]);
    assign e1_l1_rs1 = select_bypass_int(e1_l1_rs1_sel_r, e1_l1.rs1_val, e2_l1.result, e2_l0.result, wb_l1.data[31:0], wb_l0.data[31:0]);
    assign e1_l1_rs2 = select_bypass_int(e1_l1_rs2_sel_r, e1_l1.rs2_val, e2_l1.result, e2_l0.result, wb_l1.data[31:0], wb_l0.data[31:0]);

    // FP operands are already finalized at D2 (fp_sb waits until WB/OUT cycle where fp_rf forwards).
    logic [63:0] e1_l0_fp1, e1_l0_fp2, e1_l0_fp3;
    logic [63:0] e1_l1_fp1, e1_l1_fp2, e1_l1_fp3;
    assign e1_l0_fp1 = e1_l0.fp_rs1;
    assign e1_l0_fp2 = e1_l0.fp_rs2;
    assign e1_l0_fp3 = e1_l0.fp_rs3;
    assign e1_l1_fp1 = e1_l1.fp_rs1;
    assign e1_l1_fp2 = e1_l1.fp_rs2;
    assign e1_l1_fp3 = e1_l1.fp_rs3;

    // Dual Integer ALUs (use_pc and use_imm are pre-muxed in D into rs1_val/rs2_val).
    word_t alu0_y;
    word_t alu1_y;

    vortex_alu alu0_i (.op(e1_l0.uop.alu_op), .a(e1_l0_rs1), .b(e1_l0_rs2), .y(alu0_y));
    vortex_alu alu1_i (.op(e1_l1.uop.alu_op), .a(e1_l1_rs1), .b(e1_l1_rs2), .y(alu1_y));

    // Branch unit (serves whichever lane has FU_BRANCH).
    // E1 computes only br_taken and br_target; E2 resolves mispredict and
    // target-misalignment from pure FFs so E1 branch path stays shallow.
    logic       br_in_l0, br_in_l1, br_valid;
    e1_lane_t   br_lane;
    word_t      br_rs1, br_rs2;
    logic       br_taken;
    word_t      br_target;

    assign br_in_l0 = e1_l0_v && (e1_l0.uop.fu == FU_BRANCH);
    assign br_in_l1 = e1_l1_v && (e1_l1.uop.fu == FU_BRANCH);
    assign br_valid = br_in_l0 || br_in_l1;
    assign br_lane  = br_in_l0 ? e1_l0 : e1_l1;
    assign br_rs1   = br_in_l0 ? e1_l0_rs1 : e1_l1_rs1;
    assign br_rs2   = br_in_l0 ? e1_l0_rs2 : e1_l1_rs2;

    always_comb begin : branch_resolve
        logic eq, lt, ltu;
        logic br_inv, br_cmp, br_is_jump;
        word_t jalr_raw;
        eq         = (br_rs1 == br_rs2);
        lt         = ($signed(br_rs1) < $signed(br_rs2));
        ltu        = (br_rs1 < br_rs2);
        br_is_jump = (br_lane.uop.br_op inside {BR_JAL, BR_JALR});
        br_inv     = (br_lane.uop.br_op inside {BR_NE, BR_GE, BR_GEU});
        br_cmp     = (br_lane.uop.br_op inside {BR_EQ, BR_NE}) ? eq :
                     (br_lane.uop.br_op inside {BR_LT, BR_GE}) ? lt : ltu;
        br_taken   = br_is_jump ? 1'b1 : (br_cmp ^ br_inv);

        jalr_raw   = br_rs1 + br_lane.uop.imm;
        br_target  = (br_lane.uop.br_op == BR_JALR) ? {jalr_raw[31:1], 1'b0} : (br_lane.pc + br_lane.uop.imm);
    end

    // E2 branch misalignment, mispredict, redirect, and predictor update from pure FFs
    // (branches never pair with LSU, so e2_stall is always 0 when e2_br_valid_r=1).
    wire e2_br_misaligned    = e2_br_valid_r && e2_br_taken_r && (e2_br_target_r[1:0] != 2'b00);
    wire e2_br_mispredict    = e2_br_valid_r && !e2_br_misaligned &&
                               ((e2_br_taken_r != e2_br_meta_r.pred_taken) ||
                                (e2_br_taken_r && (e2_br_target_r != e2_br_meta_r.pred_target)));
    wire word_t e2_br_actual = e2_br_taken_r ? e2_br_target_r : e2_br_fallthru_r;

    wire e2_br_l0_kills_l1 = e2_br_in_l0_r && e2_br_mispredict;
    assign ex_redirect     = e2_br_mispredict;
    assign ex_redirect_pc  = e2_br_actual;

    assign bp_upd_valid      = e2_br_valid_r && !e2_br_misaligned;
    assign bp_upd_pc         = e2_br_pc_r;
    assign bp_upd_is_cond    = e2_br_is_cond_r;
    assign bp_upd_is_call    = e2_br_is_call_r;
    assign bp_upd_is_ret     = e2_br_is_ret_r;
    assign bp_upd_taken      = e2_br_taken_r;
    assign bp_upd_target     = e2_br_target_r;
    assign bp_upd_mispredict = e2_br_mispredict;
    assign bp_upd_meta       = e2_br_meta_r;

    // LSU / AGU (serves whichever lane has FU_LSU; never paired behind Branch in L0).
    logic       lsu_in_l0, lsu_in_l1, lsu_valid_e1;
    e1_lane_t   lsu_lane;
    word_t      lsu_rs1, lsu_rs2;
    word_t      lsu_addr;
    logic       lsu_misaligned;
    logic       lsu_amo_bad_addr;
    logic       lsu_fault_e1;
    word_t      lsu_fault_cause;

    assign lsu_in_l0 = e1_l0_v && (e1_l0.uop.fu == FU_LSU);
    assign lsu_in_l1 = e1_l1_v && (e1_l1.uop.fu == FU_LSU);
    assign lsu_valid_e1 = lsu_in_l0 || lsu_in_l1;
    assign lsu_lane  = lsu_in_l0 ? e1_l0 : e1_l1;
    assign lsu_rs1   = lsu_in_l0 ? e1_l0_rs1 : e1_l1_rs1;
    assign lsu_rs2   = lsu_in_l0 ? e1_l0_rs2 : e1_l1_rs2;

    always_comb begin : agu_check
        logic [2:0] lo3;
        word_t      amo_ram_off;
        lsu_addr = (lsu_lane.uop.amo_op != AMO_NONE) ? lsu_rs1 : (lsu_rs1 + lsu_lane.uop.imm);
        // Compute alignment from 3-bit low add and AMO bounds directly from lsu_rs1
        // so lsu_fault_e1 never waits on the 32-bit AGU carry chain.
        lo3 = (lsu_lane.uop.amo_op != AMO_NONE) ? lsu_rs1[2:0] : (lsu_rs1[2:0] + lsu_lane.uop.imm[2:0]);
        case (lsu_lane.uop.mem_size)
            MEM_HALF:   lsu_misaligned = lo3[0];
            MEM_WORD:   lsu_misaligned = |lo3[1:0];
            MEM_DOUBLE: lsu_misaligned = |lo3[2:0];
            default:    lsu_misaligned = 1'b0;
        endcase
        amo_ram_off = lsu_rs1 - RAM_BASE;
        lsu_amo_bad_addr = (lsu_lane.uop.amo_op != AMO_NONE) &&
                           ((lsu_rs1 < RAM_BASE) || (amo_ram_off >= word_t'(`PRISM_RAM_BYTES)));
        lsu_fault_e1 = lsu_valid_e1 && (lsu_misaligned || lsu_amo_bad_addr);
        if (lsu_misaligned) begin
            lsu_fault_cause = lsu_lane.uop.mem_write ? STORE_MISALIGNED : LOAD_MISALIGNED;
        end
        else begin
            lsu_fault_cause = (lsu_lane.uop.amo_op == AMO_LR) ? LOAD_ACCESS_FAULT : STORE_ACCESS_FAULT;
        end
    end

    // Drive D-cache request from E1 (dc_req_ready is already 0 whenever e2_stall=1,
    // so omitting !e2_stall breaks the dcache -> e2_stall -> dc_req_valid -> dcache loop).
    wire dc_launch = lsu_valid_e1 && !lsu_fault_e1 && !e1_fpu_stall && !e2_trap_fire && !ex_redirect;
    assign dc_req_valid    = dc_launch;
    assign dc_req_addr     = lsu_addr;
    assign dc_req_write    = lsu_lane.uop.mem_write;
    assign dc_req_size     = lsu_lane.uop.mem_size;
    assign dc_req_unsigned = lsu_lane.uop.mem_unsigned;
    assign dc_req_amo      = lsu_lane.uop.amo_op;
    wire [63:0] lsu_fp_rs2 = lsu_in_l0 ? e1_l0_fp2 : e1_l1_fp2;
    assign dc_req_wdata    = lsu_lane.uop.mem_fp ? lsu_fp_rs2 : {32'b0, lsu_rs2};

    // Multiplier (2-cycle: E1 -> E2).
    wire       mul_in_l0 = e1_l0_v && (e1_l0.uop.fu == FU_MUL);
    wire       mul_in_l1 = e1_l1_v && (e1_l1.uop.fu == FU_MUL);
    wire       mul_valid_e1 = (mul_in_l0 || mul_in_l1) && !e2_trap_fire && !ex_redirect;
    wire mul_op_t mul_op_e1 = mul_in_l0 ? e1_l0.uop.mul_op : e1_l1.uop.mul_op;
    wire word_t   mul_a_e1  = mul_in_l0 ? e1_l0_rs1 : e1_l1_rs1;
    wire word_t   mul_b_e1  = mul_in_l0 ? e1_l0_rs2 : e1_l1_rs2;

    vortex_mul mul_i (
        .clk(clk),
        .n_rst(n_rst),
        .stall(e1_stall),
        .valid_in(mul_valid_e1),
        .op_in(mul_op_e1),
        .a_in(mul_a_e1),
        .b_in(mul_b_e1),
        .valid_out(mul_valid_out),
        .result_out(mul_result_out)
    );

    // Non-blocking Divider (starts in E1, writes back via Int RF Port 2).
    // pair_prec_ok forbids LSU+DIV pairing, so dc_req_ready cannot stall DIV.
    wire       div_in_l0 = e1_l0_v && (e1_l0.uop.fu == FU_DIV);
    wire       div_in_l1 = e1_l1_v && (e1_l1.uop.fu == FU_DIV);
    wire       div_start_e1 = (div_in_l0 || div_in_l1) && !e2_stall && !e1_fpu_stall && !e2_trap_fire && !ex_redirect;
    wire div_op_t div_op_e1 = div_in_l0 ? e1_l0.uop.div_op : e1_l1.uop.div_op;
    wire word_t   div_a_e1  = div_in_l0 ? e1_l0_rs1 : e1_l1_rs1;
    wire word_t   div_b_e1  = div_in_l0 ? e1_l0_rs2 : e1_l1_rs2;
    wire [4:0]    div_rd_e1 = div_in_l0 ? e1_l0.uop.rd : e1_l1.uop.rd;

    vortex_div div_i (
        .clk(clk),
        .n_rst(n_rst),
        .flush(1'b0),
        .start(div_start_e1),
        .op(div_op_e1),
        .a(div_a_e1),
        .b(div_b_e1),
        .rd_in(div_rd_e1),
        .ack(div_int_wb),
        .busy(div_busy),
        .done(div_done),
        .rd_out(div_rd_out),
        .result(div_result_out)
    );

    // Pipelined / Non-blocking FPU (starts in E1, writes back via FP RF Port 0 or Int RF Port 2).
    // pair_prec_ok forbids LSU+FPU pairing, so dc_req_ready cannot stall FPU.
    wire       fpu_in_l0 = e1_l0_v && (e1_l0.uop.fu == FU_FPU);
    wire       fpu_in_l1 = e1_l1_v && (e1_l1.uop.fu == FU_FPU);
    wire       fpu_start_e1 = (fpu_in_l0 || fpu_in_l1) && !e2_stall && fpu_ready && !e2_trap_fire && !ex_redirect;
    e1_lane_t    fpu_lane;
    word_t       fpu_int_rs1;
    logic [63:0] fpu_fp_rs1, fpu_fp_rs2, fpu_fp_rs3;
    assign fpu_lane    = fpu_in_l0 ? e1_l0 : e1_l1;
    assign fpu_int_rs1 = fpu_in_l0 ? e1_l0_rs1 : e1_l1_rs1;
    assign fpu_fp_rs1  = fpu_in_l0 ? e1_l0_fp1 : e1_l1_fp1;
    assign fpu_fp_rs2  = fpu_in_l0 ? e1_l0_fp2 : e1_l1_fp2;
    assign fpu_fp_rs3  = fpu_in_l0 ? e1_l0_fp3 : e1_l1_fp3;

    vortex_fpu fpu_i (
        .clk(clk),
        .n_rst(n_rst),
        .flush(1'b0),
        .valid_in(fpu_start_e1),
        .ready_in(fpu_ready),
        .op_in(fpu_lane.uop.fpu_op),
        .is_double_in(fpu_lane.uop.fp_double),
        .rm_in(fpu_lane.uop.fp_rm),
        .rd_in(fpu_lane.uop.rd),
        .rd_fp_in(fpu_lane.uop.rd_fp),
        .fa_in(fpu_fp_rs1),
        .int_a_in(fpu_int_rs1),
        .fb_in(fpu_fp_rs2),
        .fc_in(fpu_fp_rs3),
        .busy(fpu_busy),
        .fma_wb_next_valid(fpu_fma_wb_next_v),
        .fma_wb_next_rd(fpu_fma_wb_next_rd),
        .valid_out(fpu_valid_out),
        .rd_out(fpu_rd_out),
        .rd_fp_out(fpu_rdfp_out),
        .result_out(fpu_result_out),
        .fflags_out(fpu_fflags_out)
    );

    // =========================================================================
    // E2 Stage: D-cache Completion + Mul Result + Exact Trap Check
    // =========================================================================
    wire e2_lsu_active = (e2_l0.valid && e2_l0.is_lsu && !e2_l0.trap) ||
                         (e2_l1.valid && e2_l1.is_lsu && !e2_l1.trap);
    wire e1_fpu_stall  = (fpu_in_l0 || fpu_in_l1) && !fpu_ready;
    assign e2_stall = e2_lsu_active && !dc_resp_valid;
    // Stall E1 purely on control FFs (no AGU / bypass path in e1_stall).
    assign e1_stall = e2_stall || e1_fpu_stall || (lsu_valid_e1 && !dc_req_ready);

    // Check traps in E2 (pure FFs: dc_resp_fault is resp_valid_r && resp_fault_r,
    // and whenever e2_l0_traps || e2_l1_traps is 1, e2_stall is guaranteed 0).
    logic  e2_l0_traps, e2_l1_traps;
    word_t e2_l0_cause, e2_l0_val;
    word_t e2_l1_cause, e2_l1_val;

    always_comb begin
        e2_l0_traps = 1'b0;
        e2_l0_cause = 32'b0;
        e2_l0_val   = 32'b0;
        if (e2_l0.valid) begin
            if (e2_l0.trap) begin
                e2_l0_traps = 1'b1;
                e2_l0_cause = e2_l0.trap_cause;
                e2_l0_val   = e2_l0.trap_val;
            end
            else if (e2_br_misaligned && e2_br_in_l0_r) begin
                e2_l0_traps = 1'b1;
                e2_l0_cause = INSTRUCTION_MISALIGNED;
                e2_l0_val   = e2_br_target_r;
            end
            else if (e2_l0.is_lsu && dc_resp_fault) begin
                e2_l0_traps = 1'b1;
                e2_l0_cause = e2_l0.is_load ? LOAD_ACCESS_FAULT : STORE_ACCESS_FAULT;
                e2_l0_val   = e2_l0.result; // result carries eff_addr for LSU ops
            end
        end

        e2_l1_traps = 1'b0;
        e2_l1_cause = 32'b0;
        e2_l1_val   = 32'b0;
        if (e2_l1.valid && !e2_l0_traps && !e2_br_l0_kills_l1) begin
            if (e2_l1.trap) begin
                e2_l1_traps = 1'b1;
                e2_l1_cause = e2_l1.trap_cause;
                e2_l1_val   = e2_l1.trap_val;
            end
            else if (e2_br_misaligned && !e2_br_in_l0_r) begin
                e2_l1_traps = 1'b1;
                e2_l1_cause = INSTRUCTION_MISALIGNED;
                e2_l1_val   = e2_br_target_r;
            end
            else if (e2_l1.is_lsu && dc_resp_fault) begin
                e2_l1_traps = 1'b1;
                e2_l1_cause = e2_l1.is_load ? LOAD_ACCESS_FAULT : STORE_ACCESS_FAULT;
                e2_l1_val   = e2_l1.result;
            end
        end

        e2_trap_fire  = e2_l0_traps || e2_l1_traps;
        e2_trap_pc    = e2_l0_traps ? e2_l0.pc : e2_l1.pc;
        e2_trap_cause = e2_l0_traps ? e2_l0_cause : e2_l1_cause;
        e2_trap_val   = e2_l0_traps ? e2_l0_val : e2_l1_val;
    end

    // Pre-decode scoreboard set masks from pure E1 FFs so e1_stall enters only 1 LUT.
    logic [31:0] int_sb_set_pre;
    logic [31:0] fp_sb_set_pre;
    always_comb begin : sb_set_predecode
        int_sb_set_pre = 32'b0;
        if ((div_in_l0 || div_in_l1) && !e2_trap_fire && !ex_redirect && (div_rd_e1 != 5'd0)) begin
            int_sb_set_pre[div_rd_e1] = 1'b1;
        end
        if ((fpu_in_l0 || fpu_in_l1) && !e2_trap_fire && !ex_redirect &&
            !fpu_lane.uop.rd_fp && fpu_lane.uop.rd_write && (fpu_lane.uop.rd != 5'd0)) begin
            int_sb_set_pre[fpu_lane.uop.rd] = 1'b1;
        end

        fp_sb_set_pre = 32'b0;
        if ((fpu_in_l0 || fpu_in_l1) && !e2_trap_fire && !ex_redirect &&
            fpu_lane.uop.rd_fp && fpu_lane.uop.rd_write) begin
            fp_sb_set_pre[fpu_lane.uop.rd] = 1'b1;
        end
        // FP load sets fp_sb without waiting for lsu_fault_e1; misaligned traps clear it in E2.
        if (lsu_valid_e1 && !e2_trap_fire && !ex_redirect &&
            lsu_lane.uop.mem_read && lsu_lane.uop.rd_fp) begin
            fp_sb_set_pre[lsu_lane.uop.rd] = 1'b1;
        end
    end

    // =========================================================================
    // System / CSR / Trap / Interrupt Combinational Control
    // =========================================================================
    logic  sys_trap_enter;
    word_t sys_trap_pc;
    word_t sys_trap_cause;
    word_t sys_trap_val;
    logic  sys_mret_exec;
    logic  sys_retire_one;

    always_comb begin : sys_comb
        word_t csr_new;

        csr_read_en     = 1'b0;
        csr_addr        = (sys_state == SYS_CSR_EXEC) ? sys_csr_addr_r : d_uop0.csr_addr;
        csr_write_en    = 1'b0;
        csr_wdata       = 32'b0;
        sys_csr_rd_we   = 1'b0;
        sys_csr_rd_addr = sys_csr_rd_r;
        sys_csr_rd_data = sys_csr_old_r;
        sys_trap_enter  = 1'b0;
        sys_trap_pc     = sys_trap_pc_r;
        sys_trap_cause  = sys_trap_cause_r;
        sys_trap_val    = sys_trap_val_r;
        sys_mret_exec   = 1'b0;
        sys_retire_one  = 1'b0;
        sys_redirect    = 1'b0;
        sys_redirect_pc = 32'b0;
        csr_new         = 32'b0;

        case (sys_state)
            SYS_RUN: begin
                if (exec_sys_now && !d_fq0.fault && !d_uop0.illegal && (d_uop0.csr_op != CSR_NONE)) begin
                    // Cycle 1: read CSR & source register into FFs; Cycle 2 commits in SYS_CSR_EXEC.
                    csr_read_en = d_uop0.csr_read || (d_uop0.csr_op inside {CSR_SET, CSR_CLEAR});
                end
            end

            SYS_CSR_EXEC: begin
                case (sys_csr_op_r)
                    CSR_WRITE: csr_new = sys_csr_src_r;
                    CSR_SET:   csr_new = sys_csr_old_r | sys_csr_src_r;
                    CSR_CLEAR: csr_new = sys_csr_old_r & ~sys_csr_src_r;
                    default:   csr_new = sys_csr_old_r;
                endcase
                csr_write_en   = sys_csr_write_r;
                csr_wdata      = csr_new;
                sys_csr_rd_we  = sys_csr_rd_write_r;
                sys_retire_one = 1'b1;
                // Redirect after control CSR writes so newly decoded instructions see updated FS/FRM/MIE.
                if (sys_csr_write_r && (sys_csr_addr_r inside {CSR_MSTATUS, CSR_MIE, CSR_FRM, CSR_FCSR, CSR_MWBERR})) begin
                    sys_redirect    = 1'b1;
                    sys_redirect_pc = sys_csr_pc_r + 32'd4;
                end
            end

            SYS_TRAP_EXEC: begin
                sys_trap_enter  = 1'b1;
                sys_redirect    = 1'b1;
                sys_redirect_pc = mtvec_val;
            end

            SYS_MRET_EXEC: begin
                sys_mret_exec   = 1'b1;
                sys_retire_one  = 1'b1;
                sys_redirect    = 1'b1;
                sys_redirect_pc = mepc_val;
            end

            SYS_WFI_RET: begin
                sys_retire_one  = 1'b1;
                sys_redirect    = 1'b1;
                sys_redirect_pc = sys_resume_pc;
            end

            SYS_WFI: begin
                if (wfi_wake) begin
                    sys_redirect    = 1'b1;
                    sys_redirect_pc = sys_resume_pc;
                end
            end

            SYS_FENCE_CLEAN_REL: begin
                if (!sys_fence_i_r) begin
                    sys_retire_one  = 1'b1;
                    sys_redirect    = 1'b1;
                    sys_redirect_pc = sys_resume_pc;
                end
            end

            SYS_FENCE_IC_REL: begin
                sys_retire_one  = 1'b1;
                sys_redirect    = 1'b1;
                sys_redirect_pc = sys_resume_pc;
            end

            default: begin
            end
        endcase
    end

    // All traps (including E2 LSU/branch traps) fire via registered SYS_TRAP_EXEC,
    // so trap_enter and redirect depend purely on FFs (never on dcache/e2_stall).
    assign trap_enter  = sys_trap_enter;
    assign trap_pc     = sys_trap_pc;
    assign trap_cause  = sys_trap_cause;
    assign trap_val    = sys_trap_val;
    assign mret_exec   = sys_mret_exec;

    assign redirect    = sys_redirect || ex_redirect;
    assign redirect_pc = sys_redirect ? sys_redirect_pc : ex_redirect_pc;

    assign dc_clean_req = (sys_state == SYS_FENCE_CLEAN);
    assign dc_halt_req  = (sys_state == SYS_HALTED);
    assign halted       = (sys_state == SYS_HALTED);

    // FP dirty & flags to CSR.
    assign fp_dirty_set = fpu_fp_wb || wb_fp_ld_we;
    assign fflags_we    = fpu_valid_out;
    assign fflags_set   = fpu_fflags_out;

    // Retired instruction count per cycle (0, 1, or 2).
    wire e2_l0_retire = e2_l0.valid && !e2_stall && !e2_l0_traps;
    wire e2_l1_retire = e2_l1.valid && !e2_stall && !e2_l0_traps && !e2_l1_traps && !e2_br_l0_kills_l1;
    assign retired_count = sys_retire_one ? 2'd1 : ({1'b0, e2_l0_retire} + {1'b0, e2_l1_retire});

    // Reset-free storage for F2 raw fetch buffer, FQ issue shadow, E1 payload, and SYS context.
    always_ff @(posedge clk) begin
        f2_ent0_r <= f1_ent0;
        f2_ent1_r <= f1_ent1;

        if (!redirect) begin
            if (f2_push_cnt >= 2'd1) begin
                fq_iss[fq_tail] <= f2_first_iss;
            end
            if (f2_push_cnt == 2'd2) begin
                fq_iss[fq_tail_p1] <= f2_second_iss;
            end
            d0_iss_r <= d0_iss_next;
            d1_iss_r <= d1_iss_next;
        end
        else begin
            d0_iss_r <= '0;
            d1_iss_r <= '0;
        end

        if (e1_stall) begin
            // Capture bypassed integer operands before WB retires while E1 stalls;
            // reset bypass selectors to SEL_SAVED (0) so stalled E1 reads saved vals.
            e1_l0.rs1_val   <= e1_l0_rs1;
            e1_l0.rs2_val   <= e1_l0_rs2;
            e1_l1.rs1_val   <= e1_l1_rs1;
            e1_l1.rs2_val   <= e1_l1_rs2;
            e1_l0_rs1_sel_r <= 3'd0;
            e1_l0_rs2_sel_r <= 3'd0;
            e1_l1_rs1_sel_r <= 3'd0;
            e1_l1_rs2_sel_r <= 3'd0;
        end
        else begin
            e1_l0.pc        <= d_fq0.pc;
            e1_l0.instr     <= d_fq0.instr;
            e1_l0.uop       <= d_uop0;
            e1_l0.bp        <= d_fq0.bp;
            e1_l0.rs1_val   <= d_uop0.use_pc  ? d_fq0.pc   : int_rdata[0];
            e1_l0.rs2_val   <= d_uop0.use_imm ? d_uop0.imm : int_rdata[1];
            e1_l0.fp_rs1    <= fp_rdata[0];
            e1_l0.fp_rs2    <= fp_rdata[1];
            e1_l0.fp_rs3    <= fp_rdata[2];
            e1_l0_rs1_sel_r <= d_l0_rs1_sel;
            e1_l0_rs2_sel_r <= d_l0_rs2_sel;

            e1_l1.pc        <= d_fq1.pc;
            e1_l1.instr     <= d_fq1.instr;
            e1_l1.uop       <= d_uop1;
            e1_l1.bp        <= d_fq1.bp;
            e1_l1.rs1_val   <= d_uop1.use_pc  ? d_fq1.pc   : int_rdata[2];
            e1_l1.rs2_val   <= d_uop1.use_imm ? d_uop1.imm : int_rdata[3];
            e1_l1.fp_rs1    <= fp_rdata[0];
            e1_l1.fp_rs2    <= fp_rdata[1];
            e1_l1.fp_rs3    <= fp_rdata[2];
            e1_l1_rs1_sel_r <= d_l1_rs1_sel;
            e1_l1_rs2_sel_r <= d_l1_rs2_sel;
        end

        if (e2_trap_fire) begin
            sys_trap_pc_r    <= e2_trap_pc;
            sys_trap_cause_r <= e2_trap_cause;
            sys_trap_val_r   <= e2_trap_val;
        end
        else if (sys_state == SYS_RUN) begin
            if (take_irq) begin
                sys_trap_pc_r    <= (fq_count != 4'd0) ? d_fq0.pc :
                                    f2_v0_r            ? f2_ent0_r.pc :
                                    f2_v1_r            ? f2_ent1_r.pc :
                                    f1_expect_r        ? f1_pc_r : f0_pc;
                sys_trap_cause_r <= irq_cause;
                sys_trap_val_r   <= 32'b0;
            end
            else if (exec_sys_now) begin
                if (d_fq0.fault) begin
                    sys_trap_pc_r    <= d_fq0.pc;
                    sys_trap_cause_r <= INSTRUCTION_ACCESS_FAULT;
                    sys_trap_val_r   <= d_fq0.pc;
                end
                else if (d_uop0.illegal) begin
                    sys_trap_pc_r    <= d_fq0.pc;
                    sys_trap_cause_r <= ILLEGAL_INSTRUCTION;
                    sys_trap_val_r   <= d_fq0.instr;
                end
                else if (d_uop0.is_ecall) begin
                    sys_trap_pc_r    <= d_fq0.pc;
                    sys_trap_cause_r <= ENVIRONMENT_CALL;
                    sys_trap_val_r   <= 32'b0;
                end
                else if (d_uop0.is_ebreak) begin
                    sys_trap_pc_r    <= d_fq0.pc;
                    sys_trap_cause_r <= BREAKPOINT;
                    sys_trap_val_r   <= 32'b0;
                end
                else if (d_uop0.csr_op != CSR_NONE) begin
                    sys_csr_op_r       <= d_uop0.csr_op;
                    sys_csr_addr_r     <= d_uop0.csr_addr;
                    sys_csr_rd_r       <= d_uop0.rd;
                    sys_csr_rd_write_r <= d_uop0.rd_write;
                    sys_csr_write_r    <= d_uop0.csr_write;
                    sys_csr_src_r      <= d_uop0.csr_imm ? d_uop0.imm : int_rdata0_raw;
                    sys_csr_old_r      <= csr_rdata;
                    sys_csr_pc_r       <= d_fq0.pc;
                end
            end
        end
    end

    // =========================================================================
    // Sequential Pipeline & State Updates
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sys_state           <= SYS_RUN;
            sys_resume_pc       <= PC_INIT;
            sys_fence_i_r       <= 1'b0;
            f0_pc               <= PC_INIT;
            f1_expect_r         <= 1'b0;
            f1_pc_r             <= PC_INIT;
            f1_pred_taken_r     <= 1'b0;
            f1_pred_slot_r      <= 1'b0;
            f1_pred_meta_r      <= '0;
            f2_v0_r             <= 1'b0;
            f2_v1_r             <= 1'b0;
            fq_head             <= 3'd0;
            fq_tail             <= 3'd0;
            fq_count            <= 4'd0;
            fq_even_raddr_r     <= 2'd0;
            fq_odd_raddr_r      <= 2'd0;
            e1_l0_v             <= 1'b0;
            e1_l1_v             <= 1'b0;
            e2_l0               <= '0;
            e2_l1               <= '0;
            retired_count_r     <= 2'd0;
            e2_br_valid_r       <= 1'b0;
            e2_br_in_l0_r       <= 1'b0;
            e2_br_taken_r       <= 1'b0;
            e2_br_target_r      <= 32'b0;
            e2_br_fallthru_r    <= 32'b0;
            e2_br_pc_r          <= 32'b0;
            e2_br_is_cond_r     <= 1'b0;
            e2_br_is_call_r     <= 1'b0;
            e2_br_is_ret_r      <= 1'b0;
            e2_br_meta_r        <= '0;
            wb_l0               <= '0;
            wb_l1               <= '0;
            int_sb              <= 32'b0;
            fp_sb               <= 32'b0;
            pipe_empty_r        <= 1'b1;
        end
        else begin
            pipe_empty_r    <= pipe_empty_now;
            retired_count_r <= retired_count;

            // -----------------------------------------------------------------
            // System FSM (CSR, Traps, MRET, WFI, FENCE, FENCE.I, HALT)
            // -----------------------------------------------------------------
            if (e2_trap_fire) begin
                sys_state <= SYS_TRAP_EXEC;
            end
            else begin
                case (sys_state)
                SYS_RUN: begin
                    if (take_irq) begin
                        sys_state <= SYS_TRAP_EXEC;
                    end
                    else if (exec_sys_now) begin
                        if (d_fq0.fault || d_uop0.illegal || d_uop0.is_ecall || d_uop0.is_ebreak) begin
                            sys_state <= SYS_TRAP_EXEC;
                        end
                        else if (d_uop0.is_mret) begin
                            sys_state <= SYS_MRET_EXEC;
                        end
                        else if (d_uop0.csr_op != CSR_NONE) begin
                            sys_state <= SYS_CSR_EXEC;
                        end
                        else if (d_uop0.is_wfi) begin
                            sys_resume_pc <= d_fq0.pc + 32'd4;
                            sys_state     <= SYS_WFI_RET;
                        end
                        else if (d_uop0.is_fence || d_uop0.is_fence_i) begin
                            sys_resume_pc <= d_fq0.pc + 32'd4;
                            sys_fence_i_r <= d_uop0.is_fence_i;
                            sys_state     <= SYS_FENCE_CLEAN;
                        end
                    end
                end

                SYS_CSR_EXEC, SYS_TRAP_EXEC, SYS_MRET_EXEC: begin
                    sys_state <= SYS_RUN;
                end

                SYS_WFI_RET: begin
                    sys_state <= SYS_WFI;
                end

                SYS_WFI: begin
                    if (wfi_wake) begin
                        sys_state <= SYS_RUN;
                    end
                    else if (finish_on_wfi && !mie_nonzero) begin
                        sys_state <= SYS_HALTED;
                    end
                end

                SYS_FENCE_CLEAN: begin
                    if (dc_clean_done) begin
                        sys_state <= SYS_FENCE_CLEAN_REL;
                    end
                end

                SYS_FENCE_CLEAN_REL: begin
                    sys_state <= sys_fence_i_r ? SYS_FENCE_IC : SYS_RUN;
                end

                SYS_FENCE_IC: begin
                    if (ic_invalidate_done) begin
                        sys_state <= SYS_FENCE_IC_REL;
                    end
                end

                SYS_FENCE_IC_REL: begin
                    sys_state <= SYS_RUN;
                end

                SYS_HALTED: begin
                    sys_state <= SYS_HALTED;
                end

                default: begin
                    sys_state <= SYS_RUN;
                end
            endcase
            end

            // -----------------------------------------------------------------
            // Fetch PC, F1 tracking, F2 Decode Buffer & Even/Odd FQ Pointers
            // -----------------------------------------------------------------
            if (redirect) begin
                f0_pc           <= redirect_pc;
                f1_expect_r     <= 1'b0;
                f2_v0_r         <= 1'b0;
                f2_v1_r         <= 1'b0;
                fq_head         <= 3'd0;
                fq_tail         <= 3'd0;
                fq_count        <= 4'd0;
                fq_even_raddr_r <= 2'd0;
                fq_odd_raddr_r  <= 2'd0;
            end
            else begin
                if (f0_fire) begin
                    f1_expect_r     <= 1'b1;
                    f1_pc_r         <= f0_pc;
                    f1_pred_taken_r <= bp_pred_taken;
                    f1_pred_slot_r  <= bp_pred_slot;
                    f1_pred_meta_r  <= bp_pred_meta;
                    f0_pc           <= bp_pred_taken ? bp_pred_target : ({f0_pc[31:3], 3'b000} + 32'd8);
                end
                else if (ic_resp_valid && f1_expect_r) begin
                    f1_expect_r <= 1'b0;
                end

                f2_v0_r         <= f1_push0;
                f2_v1_r         <= f1_push1;
                fq_tail         <= fq_tail + {1'b0, f2_push_cnt};
                fq_head         <= fq_head_next;
                fq_even_raddr_r <= fq_even_raddr_nxt;
                fq_odd_raddr_r  <= fq_odd_raddr_nxt;
                fq_count        <= fq_count_next;
            end

            // -----------------------------------------------------------------
            // Scoreboard updates (e1_stall gates only the final 1-LUT mask)
            // -----------------------------------------------------------------
            begin
                logic [31:0] int_sb_next;
                int_sb_next = int_sb;
                if (rf_int_we2) begin
                    int_sb_next[rf_int_waddr2] = 1'b0;
                end
                if (!e1_stall) begin
                    int_sb_next = int_sb_next | int_sb_set_pre;
                end
                int_sb_next[0] = 1'b0;
                int_sb <= int_sb_next;
            end

            // Clear fp_sb 1 cycle before OUT/WB so consumers see fp_sb==0 on the
            // WB/OUT cycle and receive the value via fp_rf_i same-cycle bypass.
            begin
                logic [31:0] fp_sb_next;
                fp_sb_next = fp_sb;
                if (fpu_fma_wb_next_v) begin
                    fp_sb_next[fpu_fma_wb_next_rd] = 1'b0;
                end
                if (e2_l0_fp_ld && !e2_stall) begin
                    fp_sb_next[e2_l0.rd] = 1'b0;
                end
                if (e2_l1_fp_ld && !e2_stall) begin
                    fp_sb_next[e2_l1.rd] = 1'b0;
                end
                if (!e1_stall) begin
                    fp_sb_next = fp_sb_next | fp_sb_set_pre;
                end
                fp_sb <= fp_sb_next;
            end

            // -----------------------------------------------------------------
            // D -> E1 Valid Bits (payload registers live in reset-free block above)
            // -----------------------------------------------------------------
            if (e2_trap_fire || ex_redirect || sys_redirect) begin
                e1_l0_v <= 1'b0;
                e1_l1_v <= 1'b0;
            end
            else if (!e1_stall) begin
                e1_l0_v <= issue0;
                e1_l1_v <= issue1;
            end

            // -----------------------------------------------------------------
            // E1 -> E2 Registers
            // -----------------------------------------------------------------
            if (e2_trap_fire || ex_redirect) begin
                e2_l0.valid   <= 1'b0;
                e2_l1.valid   <= 1'b0;
                e2_br_valid_r <= 1'b0;
            end
            else if (!e2_stall) begin
                if (e1_stall) begin
                    // E1 couldn't launch LSU/FPU: bubble into E2.
                    e2_l0.valid   <= 1'b0;
                    e2_l1.valid   <= 1'b0;
                    e2_br_valid_r <= 1'b0;
                end
                else begin
                    // Registered branch resolution & predictor update for E2.
                    e2_br_valid_r       <= br_valid;
                    e2_br_in_l0_r       <= br_in_l0;
                    e2_br_taken_r       <= br_taken;
                    e2_br_target_r      <= br_target;
                    e2_br_fallthru_r    <= br_lane.pc + 32'd4;
                    e2_br_pc_r          <= br_lane.pc;
                    e2_br_is_cond_r     <= !(br_lane.uop.br_op inside {BR_JAL, BR_JALR});
                    e2_br_is_call_r     <= (br_lane.uop.br_op inside {BR_JAL, BR_JALR}) &&
                                           (br_lane.uop.rd == 5'd1 || br_lane.uop.rd == 5'd5);
                    e2_br_is_ret_r      <= (br_lane.uop.br_op == BR_JALR) && (br_lane.uop.rd == 5'd0) &&
                                           (br_lane.uop.rs1 == 5'd1 || br_lane.uop.rs1 == 5'd5) &&
                                           (br_lane.uop.imm == 32'b0);
                    e2_br_meta_r        <= br_lane.bp;

                    // Lane 0 E1 -> E2.
                    e2_l0.valid     <= e1_l0_v;
                    e2_l0.pc        <= e1_l0.pc;
                    e2_l0.rd        <= e1_l0.uop.rd;
                    e2_l0.rd_write  <= e1_l0.uop.rd_write && !(e1_l0.uop.fu inside {FU_DIV, FU_FPU});
                    e2_l0.rd_fp     <= e1_l0.uop.rd_fp;
                    e2_l0.is_load   <= (e1_l0.uop.fu == FU_LSU) && (e1_l0.uop.mem_read || e1_l0.uop.amo_op != AMO_NONE);
                    e2_l0.is_mul    <= (e1_l0.uop.fu == FU_MUL);
                    e2_l0.is_lsu    <= (e1_l0.uop.fu == FU_LSU);
                    e2_l0.is_amo    <= (e1_l0.uop.amo_op != AMO_NONE);
                    e2_l0.fp_double <= e1_l0.uop.fp_double;
                    if (e1_l0.uop.fu == FU_BRANCH) begin
                        e2_l0.result <= e1_l0.pc + 32'd4;
                    end
                    else if (e1_l0.uop.fu == FU_LSU) begin
                        e2_l0.result <= lsu_addr;
                    end
                    else begin
                        e2_l0.result <= alu0_y;
                    end

                    if (lsu_in_l0 && lsu_fault_e1) begin
                        e2_l0.trap       <= 1'b1;
                        e2_l0.trap_cause <= lsu_fault_cause;
                        e2_l0.trap_val   <= lsu_addr;
                    end
                    else begin
                        e2_l0.trap       <= 1'b0;
                        e2_l0.trap_cause <= 32'b0;
                        e2_l0.trap_val   <= 32'b0;
                    end

                    // Lane 1 E1 -> E2 (if Lane 0 traps or mispredicts, E2 squashes e2_l1).
                    e2_l1.valid     <= e1_l1_v;
                    e2_l1.pc        <= e1_l1.pc;
                    e2_l1.rd        <= e1_l1.uop.rd;
                    e2_l1.rd_write  <= e1_l1.uop.rd_write && !(e1_l1.uop.fu inside {FU_DIV, FU_FPU});
                    e2_l1.rd_fp     <= e1_l1.uop.rd_fp;
                    e2_l1.is_load   <= (e1_l1.uop.fu == FU_LSU) && (e1_l1.uop.mem_read || e1_l1.uop.amo_op != AMO_NONE);
                    e2_l1.is_mul    <= (e1_l1.uop.fu == FU_MUL);
                    e2_l1.is_lsu    <= (e1_l1.uop.fu == FU_LSU);
                    e2_l1.is_amo    <= (e1_l1.uop.amo_op != AMO_NONE);
                    e2_l1.fp_double <= e1_l1.uop.fp_double;
                    if (e1_l1.uop.fu == FU_BRANCH) begin
                        e2_l1.result <= e1_l1.pc + 32'd4;
                    end
                    else if (e1_l1.uop.fu == FU_LSU) begin
                        e2_l1.result <= lsu_addr;
                    end
                    else begin
                        e2_l1.result <= alu1_y;
                    end

                    if (lsu_in_l1 && lsu_fault_e1) begin
                        e2_l1.trap       <= 1'b1;
                        e2_l1.trap_cause <= lsu_fault_cause;
                        e2_l1.trap_val   <= lsu_addr;
                    end
                    else begin
                        e2_l1.trap       <= 1'b0;
                        e2_l1.trap_cause <= 32'b0;
                        e2_l1.trap_val   <= 32'b0;
                    end
                end
            end

            // -----------------------------------------------------------------
            // E2 -> WB Registers
            // -----------------------------------------------------------------
            if (e2_stall) begin
                wb_l0.valid <= 1'b0;
                wb_l1.valid <= 1'b0;
            end
            else begin
                wb_l0.valid    <= e2_l0.valid && !e2_l0_traps;
                wb_l0.rd       <= e2_l0.rd;
                wb_l0.rd_write <= e2_l0.rd_write;
                wb_l0.rd_fp    <= e2_l0.rd_fp;
                if (e2_l0.is_load) begin
                    wb_l0.data <= (e2_l0.rd_fp && !e2_l0.fp_double)
                                  ? {32'hffff_ffff, dc_resp_rdata[31:0]}
                                  : dc_resp_rdata;
                end
                else if (e2_l0.is_mul) begin
                    wb_l0.data <= {32'b0, mul_result_out};
                end
                else begin
                    wb_l0.data <= {32'b0, e2_l0.result};
                end

                wb_l1.valid    <= e2_l1.valid && !e2_l0_traps && !e2_l1_traps && !e2_br_l0_kills_l1;
                wb_l1.rd       <= e2_l1.rd;
                wb_l1.rd_write <= e2_l1.rd_write;
                wb_l1.rd_fp    <= e2_l1.rd_fp;
                if (e2_l1.is_load) begin
                    wb_l1.data <= (e2_l1.rd_fp && !e2_l1.fp_double)
                                  ? {32'hffff_ffff, dc_resp_rdata[31:0]}
                                  : dc_resp_rdata;
                end
                else if (e2_l1.is_mul) begin
                    wb_l1.data <= {32'b0, mul_result_out};
                end
                else begin
                    wb_l1.data <= {32'b0, e2_l1.result};
                end
            end
        end
    end
endmodule
