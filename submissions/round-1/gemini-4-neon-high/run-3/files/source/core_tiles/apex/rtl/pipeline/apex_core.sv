`ifndef APEX_CORE_SV
`define APEX_CORE_SV
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "memory_map_pkg.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"

// Apex-v3: High-Fmax, heterogeneous (Big dual-issue / Worker single-issue)
// RV32IMAFDCB_Zicsr_Zifencei_Zicond_Zbc core.
//
// Parameters:
//   DUAL_ISSUE  = 1: 2-wide decode/issue/ALU (Hart 0); 0: 1-wide (Harts 1..N)
//   COMPACT_FPU = 0: 5-stage 1-op/cyc FMA + 2-cyc CVT + DivSqrt (Hart 0);
//                 1: unified iterative apex_fpu_compact (Harts 1..N)
//
// Pipeline stages:
//   F0/F1 -> IQ (apex_frontend): 64-bit BRAM I$, BTB+gshare+RAS, 8-entry IQ
//   ID (Decode): RVC expand + apex_decode -> id0_r (/ id1_r)
//   IS (Issue):  FF-driven scoreboard hazard check, Int RF + 3R1W LUTRAM FP RF
//                -> ex0_r (/ ex1_r) + shared ex_fp_rs1/2/3; sets async busy bits
//   EX (Execute): ALU(s), Branch, AGU (3-bit align check) -> apex_dcache, CSR,
//                 Mul, Div, FPU Fast (FP-dest registered via 1-cycle hold),
//                 and either pipelined FMA+CVT+DivSqrt or apex_fpu_compact
//   MEM/WB: D-cache responses register into mem_resp_r before WB/trap, keeping
//           both BRAM lookup and EX commit/trap off the issue critical path.
module apex_core #(
    parameter logic [31:0] RESET_PC       = 32'h0000_0000,
    parameter logic [31:0] HART_ID        = 32'd0,
    parameter bit          DUAL_ISSUE     = 1'b1,
    parameter bit          COMPACT_FPU    = 1'b0,
    parameter bit          SHARED_FPU     = 1'b0,
    parameter int          ICACHE_SETS    = core_uarch_pkg::ICACHE_SETS,
    parameter int          DCACHE_SETS    = core_uarch_pkg::DCACHE_SETS,
    parameter int          BTB_ENTRIES    = core_uarch_pkg::BTB_ENTRIES,
    parameter int          GSHARE_ENTRIES = core_uarch_pkg::GSHARE_ENTRIES
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 soft_irq,
    input  logic                 timer_irq,
    input  logic                 external_irq,
    cache_fabric_if              cache_bus,
    coherent_bus_if.cache        coherent,
    output logic                 sfpu_req_valid,
    input  logic                 sfpu_req_ready,
    output logic [4:0]           sfpu_req_op,
    output logic                 sfpu_req_double,
    output logic [2:0]           sfpu_req_rm,
    output logic [63:0]          sfpu_req_a,
    output logic [63:0]          sfpu_req_b,
    output logic [63:0]          sfpu_req_c,
    output logic [31:0]          sfpu_req_int_a,
    output logic [5:0]           sfpu_req_tag,
    input  logic                 sfpu_resp_valid,
    input  logic                 sfpu_resp_to_fp,
    input  logic [63:0]          sfpu_resp_fp_data,
    input  logic [31:0]          sfpu_resp_int_data,
    input  logic [4:0]           sfpu_resp_fflags,
    input  logic [5:0]           sfpu_resp_tag,
    output logic                 halted,
    output logic                 flushed
);
    import core_uarch_pkg::*;
    import trap_causes_pkg::*;
    import memory_map_pkg::*;

    localparam int TAG_W = 6;

    // -------------------------------------------------------------------------
    // Integer RF (FF for DUAL_ISSUE=1; 2R1W LUTRAM for DUAL_ISSUE=0),
    // FP RF (3 x 32x64b LUTRAM) & Scoreboards
    // -------------------------------------------------------------------------
    logic [31:0] int_busy;
    logic [31:0] fp_busy;

    logic        any_busy;
    assign any_busy = (int_busy != 32'd0) || (fp_busy != 32'd0);

    function automatic logic uop_is_async_rd(input decoded_uop_t u);
        if (!u.rd_write) begin
            return 1'b0;
        end
        if (!u.rd_is_fp && u.rd == 5'd0) begin
            return 1'b0;
        end
        case (u.fu)
            FU_LOAD, FU_ATOMIC, FU_MUL, FU_DIV, FU_FPU_FAST, FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV: begin
                return 1'b1;
            end
            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // Core Control & Special States (WFI, FENCE.I/IO, Halt)
    // -------------------------------------------------------------------------
    logic        wfi_sleep;
    logic [31:0] wfi_resume_pc_r;
    logic        halt_latched;
    logic        halt_clean_done;
    logic        fence_i_active;
    logic        fence_i_dclean_done;
    logic        fence_i_iinv_done;
    logic [31:0] fence_i_next_pc;

    logic        finish_on_wfi_en;
`ifndef SYNTHESIS
    initial begin
        finish_on_wfi_en = ($test$plusargs("FINISH_ON_WFI") != 0);
    end
`else
    assign finish_on_wfi_en = 1'b0;
`endif

    // -------------------------------------------------------------------------
    // Frontend & IQ Interface
    // -------------------------------------------------------------------------
    logic        redirect_valid;
    logic [31:0] redirect_pc;
    logic        redirect_valid_r;
    logic [31:0] redirect_pc_r;
    logic        bp_update_valid;
    logic [31:0] bp_update_pc;
    logic        bp_update_taken;
    logic [31:0] bp_update_target;
    logic        bp_update_is_cond;
    logic        bp_update_is_call;
    logic        bp_update_is_ret;
    logic [11:0] bp_update_ghr;
    logic        bp_update_valid_r;
    logic [31:0] bp_update_pc_r;
    logic        bp_update_taken_r;
    logic [31:0] bp_update_target_r;
    logic        bp_update_is_cond_r;
    logic        bp_update_is_call_r;
    logic        bp_update_is_ret_r;
    logic [11:0] bp_update_ghr_r;

    logic        iq0_valid, iq1_valid;
    logic [31:0] iq0_pc, iq1_pc;
    logic [31:0] iq0_instr, iq1_instr;
    logic [31:0] iq0_raw_instr, iq1_raw_instr;
    logic        iq0_is_comp, iq1_is_comp;
    logic        iq0_rvc_illegal, iq1_rvc_illegal;
    logic        iq0_fault, iq1_fault;
    logic [31:0] iq0_fault_addr, iq1_fault_addr;
    logic        iq0_pred_taken, iq1_pred_taken;
    logic [31:0] iq0_pred_target, iq1_pred_target;
    logic [11:0] iq0_ghr, iq1_ghr;
    logic [1:0]  iq_pop_count;
    logic        icache_inv_req;
    logic        icache_inv_done;
    logic        fetch_hold;

    assign icache_inv_req = fence_i_active && fence_i_dclean_done && !fence_i_iinv_done;
    assign fetch_hold     = wfi_sleep || halt_latched || fence_i_active;

    apex_frontend #(
        .RESET_PC(RESET_PC),
        .DUAL_ISSUE(DUAL_ISSUE),
        .ICACHE_SETS(ICACHE_SETS),
        .BTB_ENTRIES(BTB_ENTRIES),
        .GSHARE_ENTRIES(GSHARE_ENTRIES)
    ) u_frontend (
        .clk(clk),
        .n_rst(n_rst),
        .redirect_valid(redirect_valid_r),
        .redirect_pc(redirect_pc_r),
        .bp_update_valid(bp_update_valid_r),
        .bp_update_pc(bp_update_pc_r),
        .bp_update_taken(bp_update_taken_r),
        .bp_update_target(bp_update_target_r),
        .bp_update_is_cond(bp_update_is_cond_r),
        .bp_update_is_call(bp_update_is_call_r),
        .bp_update_is_ret(bp_update_is_ret_r),
        .bp_update_ghr(bp_update_ghr_r),
        .icache_inv(icache_inv_req),
        .icache_inv_done(icache_inv_done),
        .fetch_hold(fetch_hold),
        .iq0_valid(iq0_valid),
        .iq0_pc(iq0_pc),
        .iq0_instr(iq0_instr),
        .iq0_raw_instr(iq0_raw_instr),
        .iq0_is_comp(iq0_is_comp),
        .iq0_rvc_illegal(iq0_rvc_illegal),
        .iq0_fault(iq0_fault),
        .iq0_fault_addr(iq0_fault_addr),
        .iq0_pred_taken(iq0_pred_taken),
        .iq0_pred_target(iq0_pred_target),
        .iq0_ghr(iq0_ghr),
        .iq1_valid(iq1_valid),
        .iq1_pc(iq1_pc),
        .iq1_instr(iq1_instr),
        .iq1_raw_instr(iq1_raw_instr),
        .iq1_is_comp(iq1_is_comp),
        .iq1_rvc_illegal(iq1_rvc_illegal),
        .iq1_fault(iq1_fault),
        .iq1_fault_addr(iq1_fault_addr),
        .iq1_pred_taken(iq1_pred_taken),
        .iq1_pred_target(iq1_pred_target),
        .iq1_ghr(iq1_ghr),
        .iq_pop_count(iq_pop_count),
        .ibus(cache_bus)
    );

    // -------------------------------------------------------------------------
    // CSR File
    // -------------------------------------------------------------------------
    logic        mwberr_event;
    logic [31:0] mwberr_addr;
    logic [11:0] csr_addr;
    logic        csr_we;
    logic [31:0] csr_wdata;
    logic [31:0] csr_rdata;
    logic        fp_dirty_set;
    logic        fp_flags_we;
    logic [4:0]  fp_flags_or;
    logic        trap_enter;
    logic [31:0] trap_pc;
    logic [31:0] trap_cause;
    logic [31:0] trap_val;
    logic        mret_exec;
    logic [1:0]  retire_count;
    logic [1:0]  mstatus_fs;
    logic        mstatus_mie;
    logic [2:0]  fcsr_frm;
    logic [31:0] mtvec_target;
    logic [31:0] mepc_out;
    logic        irq_pending;
    logic [31:0] irq_cause;
    logic        wfi_wake;
    logic        mie_is_zero;

    apex_csr #(.HART_ID(HART_ID)) u_csr (
        .clk(clk),
        .n_rst(n_rst),
        .soft_irq(soft_irq),
        .timer_irq(timer_irq),
        .external_irq(external_irq),
        .mwberr_event(mwberr_event),
        .mwberr_addr(mwberr_addr),
        .csr_addr(csr_addr),
        .csr_we(csr_we),
        .csr_wdata(csr_wdata),
        .csr_rdata(csr_rdata),
        .fp_dirty_set(fp_dirty_set),
        .fp_flags_we(fp_flags_we),
        .fp_flags_or(fp_flags_or),
        .trap_enter(trap_enter),
        .trap_pc(trap_pc),
        .trap_cause(trap_cause),
        .trap_val(trap_val),
        .mret_exec(mret_exec),
        .retire_count(retire_count),
        .mstatus_fs(mstatus_fs),
        .mstatus_mie(mstatus_mie),
        .fcsr_frm(fcsr_frm),
        .mtvec_target(mtvec_target),
        .mepc_out(mepc_out),
        .irq_pending(irq_pending),
        .irq_cause(irq_cause),
        .wfi_wake(wfi_wake),
        .mie_is_zero(mie_is_zero)
    );

    // -------------------------------------------------------------------------
    // ID Stage: 1-wide or 2-wide Decode (IQ -> id0_r, id1_r)
    // -------------------------------------------------------------------------
    decoded_uop_t dec_iq0;
    decoded_uop_t dec_iq1;

    apex_decode u_dec0 (
        .valid_in(iq0_valid && !iq0_fault),
        .instr(iq0_instr),
        .raw_instr(iq0_raw_instr),
        .is_compressed(iq0_is_comp),
        .rvc_illegal(iq0_rvc_illegal),
        .mstatus_fs(mstatus_fs),
        .fcsr_frm(fcsr_frm),
        .uop(dec_iq0)
    );

    if (DUAL_ISSUE) begin : gen_dec1
        apex_decode u_dec1 (
            .valid_in(iq1_valid && !iq1_fault),
            .instr(iq1_instr),
            .raw_instr(iq1_raw_instr),
            .is_compressed(iq1_is_comp),
            .rvc_illegal(iq1_rvc_illegal),
            .mstatus_fs(mstatus_fs),
            .fcsr_frm(fcsr_frm),
            .uop(dec_iq1)
        );
    end
    else begin : gen_no_dec1
        assign dec_iq1 = '0;
    end

    typedef struct packed {
        logic         valid;
        logic         fetch_fault;
        logic [31:0]  fault_addr;
        logic [31:0]  pc;
        logic         pred_taken;
        logic [31:0]  pred_target;
        logic [11:0]  ghr;
        decoded_uop_t uop;
    } id_pkt_t;

    id_pkt_t id0_r;
    id_pkt_t id1_r;
    logic    id0_sets_int_busy_r;
    logic    id0_sets_fp_busy_r;
    logic    id1_sets_int_busy_r;
    logic    id1_sets_fp_busy_r;

    id_pkt_t iq0_pkt;
    id_pkt_t iq1_pkt;
    assign iq0_pkt = '{
        valid:       iq0_valid,
        fetch_fault: iq0_fault,
        fault_addr:  iq0_fault_addr,
        pc:          iq0_pc,
        pred_taken:  iq0_pred_taken,
        pred_target: iq0_pred_target,
        ghr:         iq0_ghr,
        uop:         dec_iq0
    };
    assign iq1_pkt = '{
        valid:       DUAL_ISSUE && iq1_valid,
        fetch_fault: iq1_fault,
        fault_addr:  iq1_fault_addr,
        pc:          iq1_pc,
        pred_taken:  iq1_pred_taken,
        pred_target: iq1_pred_target,
        ghr:         iq1_ghr,
        uop:         dec_iq1
    };

    // -------------------------------------------------------------------------
    // EX Stage Pipeline Registers (EX0, optional EX1, and shared FP operands)
    // -------------------------------------------------------------------------
    typedef struct packed {
        logic         valid;
        logic         fetch_fault;
        logic [31:0]  fault_addr;
        logic [31:0]  pc;
        logic         pred_taken;
        logic [31:0]  pred_target;
        logic [11:0]  ghr;
        decoded_uop_t uop;
        logic [31:0]  int_rs1;
        logic [31:0]  int_rs2;
    } ex_pkt_t;

    ex_pkt_t     ex0_r;
    ex_pkt_t     ex1_r;
    logic        ex0_is_alu_r;
    logic        ex1_is_alu_r;
    logic        ex0_is_mem_r;
    logic        ex1_is_mem_r;
    logic        ex0_is_br_r;
    logic        ex1_is_br_r;
    logic        ex0_is_fpfast_r;
    logic        ex1_is_fpfast_r;
    logic        ex0_is_sync_int_r;
    logic        ex1_is_sync_int_r;
    logic        ex0_rs1_from_mem_r;
    logic        ex0_rs2_from_mem_r;
    logic        ex0_rs1_from_mul_r;
    logic        ex0_rs2_from_mul_r;
    logic        ex0_uses_mem_spec_r;
    logic        ex0_waw_mem_r;
    logic        ex0_waw_async_r;
    logic        ex1_rs1_from_mem_r;
    logic        ex1_rs2_from_mem_r;
    logic        ex1_rs1_from_mul_r;
    logic        ex1_rs2_from_mul_r;
    logic        ex1_uses_mem_spec_r;
    logic        ex1_waw_mem_r;
    logic        ex1_waw_async_r;
    logic        ex_mem_base_from_mem_r;
    logic        ex_fp_rs1_from_mem_r;
    logic        ex_fp_rs2_from_mem_r;
    logic        ex_fp_rs3_from_mem_r;
    logic [31:0] ex_mem_base_r;
    logic [31:0] ex_mem_imm_r;
    logic [31:0] ex_br_target_imm_r;
    logic [31:0] ex_br_link_pc_r;
    logic [31:0] ex_br_jalr_base_r;
    logic [31:0] ex_br_jalr_imm_r;
    logic [31:0] ex_br_pred_target_r;
    logic        ex_br_imm_mismatch_r;
    logic [63:0] ex_fp_rs1_r;
    logic [63:0] ex_fp_rs2_r;
    logic [63:0] ex_fp_rs3_r;

    // -------------------------------------------------------------------------
    // D-Cache & Registered Memory Response Pipeline
    // -------------------------------------------------------------------------
    logic        dc_req_valid;
    logic        dc_req_write;
    logic        dc_req_atomic;
    amo_op_t     dc_req_amo_op;
    mem_size_t   dc_req_size;
    logic [31:0] dc_req_addr;
    logic [63:0] dc_req_wdata;
    logic        dc_clean_req;
    logic        dc_clean_done;
    logic        dc_req_busy;
    logic        dc_lookup_active;
    logic        dc_resp_valid;
    logic [63:0] dc_resp_rdata;
    logic        dc_resp_fault;
    logic        dc_resp_misaligned;

    typedef struct packed {
        logic        write;
        logic        atomic;
        logic        nonram_or_atomic;
        amo_op_t     amo_op;
        logic [31:0] addr;
        logic [31:0] pc;
        logic        rd_write;
        logic        rd_is_fp;
        logic [4:0]  rd;
        logic        fp_double;
    } mem_meta_t;

    logic        mem_pend_valid;
    mem_meta_t   mem_pend;
    mem_meta_t   mem_skid_mem [2];
    logic        mem_skid_head;
    logic        mem_skid_tail;
    logic [1:0]  mem_skid_count;

    // 4-entry overflow-proof memory WB holding FIFO (replaces 1-entry int/fp mem holds
    // so pipelined back-to-back int/FP loads never overwrite each other during WB contention).
    typedef struct packed {
        logic        is_fp;
        logic [4:0]  rd;
        logic [63:0] data;
    } mem_wb_ent_t;

    mem_wb_ent_t mem_wb_q [4];
    logic [1:0]  mem_wb_q_head;
    logic [1:0]  mem_wb_q_tail;
    logic [2:0]  mem_wb_q_count;
    logic        mem_wb_q_nonempty_r;

    logic        mem_resp_valid;
    logic        mem_resp_fault;
    logic        mem_resp_misaligned;
    logic        mem_resp_write;
    logic        mem_resp_atomic;
    logic        mem_resp_nonram_or_atomic;
    amo_op_t     mem_resp_amo_op;
    logic [31:0] mem_resp_addr;
    logic [31:0] mem_resp_pc;
    logic        mem_resp_rd_write;
    logic        mem_resp_rd_is_fp;
    logic [4:0]  mem_resp_rd;
    logic        mem_resp_fp_double;
    logic [63:0] mem_resp_rdata;

    // Async unit outputs.
    logic             mul_s1_busy;
    logic             mul_s1_valid;
    logic [TAG_W-1:0] mul_s1_tag;
    logic             mul_resp_valid;
    logic [31:0]      mul_resp_data;
    logic [TAG_W-1:0] mul_resp_tag;

    logic             div_req_ready;
    logic             div_resp_valid;
    logic [31:0]      div_resp_data;
    logic [TAG_W-1:0] div_resp_tag;

    logic             cvt_s1_busy;
    logic             cvt_s2_busy;
    logic             cvt_s3_busy;
    logic             cvt_resp_valid;
    logic             cvt_resp_to_fp;
    logic [63:0]      cvt_resp_fp_data;
    logic [31:0]      cvt_resp_int_data;
    logic [4:0]       cvt_resp_fflags;
    logic [TAG_W-1:0] cvt_resp_tag;

    logic             fma_resp_valid;
    logic [63:0]      fma_resp_data;
    logic [4:0]       fma_resp_fflags;
    logic [TAG_W-1:0] fma_resp_tag;

    logic             ds_req_ready;
    logic             ds_resp_valid;
    logic [63:0]      ds_resp_data;
    logic [4:0]       ds_resp_fflags;
    logic [TAG_W-1:0] ds_resp_tag;

    logic             cfpu_req_ready;

    // -------------------------------------------------------------------------
    // Single-Port FP WB & Async Int WB Holding Registers (mem uses mem_wb_q[4])
    // -------------------------------------------------------------------------
    logic        fp_hold_mem_v;
    logic [4:0]  fp_hold_mem_rd;
    logic [63:0] fp_hold_mem_data;

    logic        fp_hold_cvt_v;
    logic [4:0]  fp_hold_cvt_rd;
    logic [63:0] fp_hold_cvt_data;

    logic        fp_hold_ds_v;
    logic [4:0]  fp_hold_ds_rd;
    logic [63:0] fp_hold_ds_data;

    logic        fp_hold_fast_v;
    logic [4:0]  fp_hold_fast_rd;
    logic [63:0] fp_hold_fast_data;

    logic        int_hold_mul_v;
    logic [4:0]  int_hold_mul_rd;
    logic [31:0] int_hold_mul_data;

    logic        int_hold_mem_v;
    logic [4:0]  int_hold_mem_rd;
    logic [31:0] int_hold_mem_data;

    assign int_hold_mem_v    = (mem_wb_q_count != 3'd0) && !mem_wb_q[mem_wb_q_head].is_fp;
    assign int_hold_mem_rd   = mem_wb_q[mem_wb_q_head].rd;
    assign int_hold_mem_data = mem_wb_q[mem_wb_q_head].data[31:0];
    assign fp_hold_mem_v     = (mem_wb_q_count != 3'd0) &&  mem_wb_q[mem_wb_q_head].is_fp;
    assign fp_hold_mem_rd    = mem_wb_q[mem_wb_q_head].rd;
    assign fp_hold_mem_data  = mem_wb_q[mem_wb_q_head].data;

    logic        int_hold_div_v;
    logic [4:0]  int_hold_div_rd;
    logic [31:0] int_hold_div_data;

    logic        int_hold_cvt_v;
    logic [4:0]  int_hold_cvt_rd;
    logic [31:0] int_hold_cvt_data;

    logic        int_hold_fast_v;
    logic [4:0]  int_hold_fast_rd;
    logic [31:0] int_hold_fast_data;

    logic        any_fp_hold;
    logic        any_int_hold;
    assign any_fp_hold  = mem_wb_q_nonempty_r || fp_hold_cvt_v || fp_hold_ds_v || fp_hold_fast_v;
    assign any_int_hold = mem_wb_q_nonempty_r || int_hold_mul_v || int_hold_div_v || int_hold_cvt_v || int_hold_fast_v;

    // -------------------------------------------------------------------------
    // EX Stage Operand Bypass (2-cycle Load-Use & 2-cycle Mul-Use, pure-FF)
    // -------------------------------------------------------------------------
    logic        ex0_spec_miss;
    logic        ex1_spec_miss;
    logic [31:0] ex0_rs1_eff, ex0_rs2_eff;
    logic [31:0] ex1_rs1_eff, ex1_rs2_eff;
    logic [31:0] ex_mem_base_eff;
    logic [63:0] ex_fp_rs1_eff, ex_fp_rs2_eff, ex_fp_rs3_eff;

    assign ex0_spec_miss   = ex0_r.valid && ex0_uses_mem_spec_r && !mem_resp_valid;
    assign ex1_spec_miss   = DUAL_ISSUE && ex1_r.valid && ex1_uses_mem_spec_r && !mem_resp_valid;

    assign ex0_rs1_eff     = ex0_rs1_from_mem_r ? mem_resp_rdata[31:0]
                           : (ex0_rs1_from_mul_r ? mul_resp_data : ex0_r.int_rs1);
    assign ex0_rs2_eff     = ex0_rs2_from_mem_r ? mem_resp_rdata[31:0]
                           : (ex0_rs2_from_mul_r ? mul_resp_data : ex0_r.int_rs2);
    assign ex1_rs1_eff     = ex1_rs1_from_mem_r ? mem_resp_rdata[31:0]
                           : (ex1_rs1_from_mul_r ? mul_resp_data : ex1_r.int_rs1);
    assign ex1_rs2_eff     = ex1_rs2_from_mem_r ? mem_resp_rdata[31:0]
                           : (ex1_rs2_from_mul_r ? mul_resp_data : ex1_r.int_rs2);
    assign ex_mem_base_eff = ex_mem_base_from_mem_r ? mem_resp_rdata[31:0] : ex_mem_base_r;
    assign ex_fp_rs1_eff   = ex_fp_rs1_from_mem_r ? mem_wb_fp_val : ex_fp_rs1_r;
    assign ex_fp_rs2_eff   = ex_fp_rs2_from_mem_r ? mem_wb_fp_val : ex_fp_rs2_r;
    assign ex_fp_rs3_eff   = ex_fp_rs3_from_mem_r ? mem_wb_fp_val : ex_fp_rs3_r;

    // -------------------------------------------------------------------------
    // EX Stage Execution Units (op1_is_pc/op1_is_zero/uses_imm pre-muxed in IS)
    // -------------------------------------------------------------------------
    logic [31:0] ex0_alu_res;
    logic [31:0] ex1_alu_res;

    apex_alu u_alu0 (.op(ex0_r.uop.alu_op), .a(ex0_rs1_eff), .b(ex0_rs2_eff), .result(ex0_alu_res));

    if (DUAL_ISSUE) begin : gen_alu1
        apex_alu u_alu1 (.op(ex1_r.uop.alu_op), .a(ex1_rs1_eff), .b(ex1_rs2_eff), .result(ex1_alu_res));
    end
    else begin : gen_no_alu1
        assign ex1_alu_res = 32'd0;
    end

    // Shared branch evaluator. FU_BRANCH never uses mul_spec and JALR never uses
    // mem_spec_int, so JALR reads pure-FF int_rs1 and conditional branches bypass
    // only from mem_resp_rdata (severing the 32-bit JALR adder from mem/mul bypass).
    logic        br_in_ex0, br_in_ex1, br_valid;
    ex_pkt_t     br_pkt;
    logic [31:0] br_int_rs1, br_int_rs2;
    logic [31:0] br_jalr_target;
    logic        br_jalr_mismatch;
    logic        br_taken;
    logic [31:0] br_target;
    logic [31:0] br_link_pc;
    logic        br_mispredict;
    logic        br_is_cond, br_is_call, br_is_ret;

    assign br_in_ex0        = ex0_is_br_r && !ex0_spec_miss;
    assign br_in_ex1        = DUAL_ISSUE && ex1_is_br_r && !ex0_spec_miss && !ex1_spec_miss;
    assign br_valid         = br_in_ex0 || br_in_ex1;
    assign br_pkt           = (DUAL_ISSUE && ex1_is_br_r) ? ex1_r : ex0_r;
    assign br_jalr_target   = (ex_br_jalr_base_r + ex_br_jalr_imm_r) & 32'hffff_fffe;
    assign br_jalr_mismatch = (br_jalr_target != ex_br_pred_target_r);
    assign br_int_rs1       = (DUAL_ISSUE && ex1_is_br_r)
                            ? (ex1_rs1_from_mem_r ? mem_resp_rdata[31:0] : ex1_r.int_rs1)
                            : (ex0_rs1_from_mem_r ? mem_resp_rdata[31:0] : ex0_r.int_rs1);
    assign br_int_rs2       = (DUAL_ISSUE && ex1_is_br_r)
                            ? (ex1_rs2_from_mem_r ? mem_resp_rdata[31:0] : ex1_r.int_rs2)
                            : (ex0_rs2_from_mem_r ? mem_resp_rdata[31:0] : ex0_r.int_rs2);
    assign br_link_pc       = ex_br_link_pc_r;

    always_comb begin
        br_taken   = 1'b0;
        br_target  = ex_br_target_imm_r;
        br_is_cond = 1'b1;
        case (br_pkt.uop.br_op)
            BR_BEQ:  br_taken = (br_int_rs1 == br_int_rs2);
            BR_BNE:  br_taken = (br_int_rs1 != br_int_rs2);
            BR_BLT:  br_taken = ($signed(br_int_rs1) <  $signed(br_int_rs2));
            BR_BGE:  br_taken = ($signed(br_int_rs1) >= $signed(br_int_rs2));
            BR_BLTU: br_taken = (br_int_rs1 <  br_int_rs2);
            BR_BGEU: br_taken = (br_int_rs1 >= br_int_rs2);
            BR_JAL: begin
                br_taken   = 1'b1;
                br_is_cond = 1'b0;
            end
            BR_JALR: begin
                br_taken   = 1'b1;
                br_target  = br_jalr_target;
                br_is_cond = 1'b0;
            end
            default: begin
                br_taken = 1'b0;
            end
        endcase
        br_is_call    = !br_is_cond && (br_pkt.uop.rd == 5'd1 || br_pkt.uop.rd == 5'd5);
        br_is_ret     = (br_pkt.uop.br_op == BR_JALR) && (br_pkt.uop.rd == 5'd0) &&
                        (br_pkt.uop.rs1 == 5'd1 || br_pkt.uop.rs1 == 5'd5) && (br_pkt.uop.imm == 32'd0);
        br_mispredict = br_valid && ((br_taken != br_pkt.pred_taken) ||
                                     (br_taken && ((br_pkt.uop.br_op == BR_JALR) ? br_jalr_mismatch : ex_br_imm_mismatch_r)));
    end

    // Shared FPU Fast unit.
    logic        fpfast_in_ex0, fpfast_in_ex1, fpfast_valid;
    ex_pkt_t     fpfast_pkt;
    logic [31:0] fpfast_int_rs1;
    logic [63:0] fpfast_fp_res;
    logic [31:0] fpfast_int_res;
    logic [4:0]  fpfast_flags;

    assign fpfast_in_ex0  = ex0_is_fpfast_r && !ex0_spec_miss;
    assign fpfast_in_ex1  = DUAL_ISSUE && ex1_is_fpfast_r && !ex0_spec_miss && !ex1_spec_miss;
    assign fpfast_valid   = fpfast_in_ex0 || fpfast_in_ex1;
    assign fpfast_pkt     = (DUAL_ISSUE && ex1_is_fpfast_r) ? ex1_r : ex0_r;
    assign fpfast_int_rs1 = (DUAL_ISSUE && ex1_is_fpfast_r) ? ex1_rs1_eff : ex0_rs1_eff;

    apex_fpu_fast u_fpu_fast (
        .op(fpfast_pkt.uop.fpu_op),
        .is_double(fpfast_pkt.uop.fp_double),
        .a_raw(ex_fp_rs1_r),
        .b_raw(ex_fp_rs2_r),
        .int_a(fpfast_int_rs1),
        .fp_result(fpfast_fp_res),
        .int_result(fpfast_int_res),
        .fflags(fpfast_flags)
    );

    // Shared Memory AGU with fast 3-bit misalignment check (off the 32-bit CARRY4!).
    logic        mem_in_ex0, mem_in_ex1, mem_in_ex;
    ex_pkt_t     mem_pkt;
    logic [31:0] mem_int_rs2;
    logic [31:0] mem_eff_addr;
    logic [2:0]  mem_eff_addr_lo3;
    logic        mem_is_write;
    logic        mem_is_atomic;
    logic        mem_misaligned_ex;
    logic        mem_in_ram_ex;

    assign mem_in_ex0       = ex0_is_mem_r && !ex0_spec_miss;
    assign mem_in_ex1       = DUAL_ISSUE && ex1_is_mem_r && !ex0_spec_miss && !ex1_spec_miss;
    assign mem_in_ex        = mem_in_ex0 || mem_in_ex1;
    assign mem_pkt          = (DUAL_ISSUE && ex1_is_mem_r) ? ex1_r : ex0_r;
    assign mem_int_rs2      = (DUAL_ISSUE && ex1_is_mem_r) ? ex1_rs2_eff : ex0_rs2_eff;
    assign mem_is_write     = (mem_pkt.uop.fu == FU_STORE);
    assign mem_is_atomic    = (mem_pkt.uop.fu == FU_ATOMIC);
    assign mem_eff_addr     = ex_mem_base_eff + ex_mem_imm_r;
    assign mem_eff_addr_lo3 = ex_mem_base_eff[2:0] + ex_mem_imm_r[2:0];
    localparam logic [31:0] RAM_SIZE_U32  = 32'(`PRISM_RAM_BYTES);
    localparam int          RAM_ADDR_BITS = $clog2(`PRISM_RAM_BYTES);
    localparam bit          RAM_POW2_ALN  = (RAM_SIZE_U32 != 32'd0) &&
                                            ((RAM_SIZE_U32 & (RAM_SIZE_U32 - 32'd1)) == 32'd0) &&
                                            ((RAM_BASE & (RAM_SIZE_U32 - 32'd1)) == 32'd0);
    // Fast conservative in-RAM check off the 32-bit AGU carry chain (exact check
    // still runs inside u_dcache; top/bottom 4 KiB boundary wraps safely replay).
    assign mem_in_ram_ex    = (RAM_POW2_ALN && (RAM_ADDR_BITS >= 14))
                            ? ((ex_mem_base_eff[31:RAM_ADDR_BITS] == RAM_BASE[31:RAM_ADDR_BITS]) &&
                               (ex_mem_imm_r[31] ? (ex_mem_base_eff[RAM_ADDR_BITS-1:12] != '0)
                                                 : (ex_mem_base_eff[RAM_ADDR_BITS-1:12] != '1)))
                            : ((mem_eff_addr >= RAM_BASE) && (mem_eff_addr < (RAM_BASE + RAM_SIZE_U32)));

    always_comb begin
        mem_misaligned_ex = 1'b0;
        if (mem_is_atomic) begin
            mem_misaligned_ex = (mem_eff_addr_lo3[1:0] != 2'b00);
        end
        else begin
            case (mem_pkt.uop.mem_size)
                MEM_H, MEM_HU: mem_misaligned_ex = mem_eff_addr_lo3[0];
                MEM_W:         mem_misaligned_ex = (mem_eff_addr_lo3[1:0] != 2'b00);
                MEM_D:         mem_misaligned_ex = (mem_eff_addr_lo3[2:0] != 3'b000);
                default:       mem_misaligned_ex = 1'b0;
            endcase
        end
    end

    logic mem_ex_launch;
    assign mem_ex_launch = mem_in_ex && !mem_misaligned_ex && !mem_fault_trap && !replay_nonram_fire &&
                           !(mem_in_ex1 && (ex0_r.fetch_fault || ex0_r.uop.illegal));

    assign dc_req_valid  = mem_ex_launch;
    assign dc_req_write  = mem_is_write;
    assign dc_req_atomic = mem_is_atomic;
    assign dc_req_amo_op = mem_pkt.uop.amo_op;
    assign dc_req_size   = mem_pkt.uop.mem_size;
    assign dc_req_addr   = mem_eff_addr;
    assign dc_req_wdata  = mem_pkt.uop.rs2_is_fp ? ex_fp_rs2_eff : {32'd0, mem_int_rs2};

    assign dc_clean_req  = (fence_i_active && !fence_i_dclean_done) || (halt_latched && !halt_clean_done);

    apex_dcache #(.SETS(DCACHE_SETS)) u_dcache (
        .clk(clk),
        .n_rst(n_rst),
        .req_valid(dc_req_valid),
        .req_write(dc_req_write),
        .req_atomic(dc_req_atomic),
        .req_amo_op(dc_req_amo_op),
        .req_size(dc_req_size),
        .req_addr(dc_req_addr),
        .req_wdata(dc_req_wdata),
        .req_busy(dc_req_busy),
        .lookup_active(dc_lookup_active),
        .clean_req(dc_clean_req),
        .clean_done(dc_clean_done),
        .mwberr_event(mwberr_event),
        .mwberr_addr(mwberr_addr),
        .resp_valid(dc_resp_valid),
        .resp_rdata(dc_resp_rdata),
        .resp_fault(dc_resp_fault),
        .resp_misaligned(dc_resp_misaligned),
        .bus(cache_bus),
        .coh(coherent)
    );

    // -------------------------------------------------------------------------
    // Async Multi-Cycle Execution Units (Mul, Div, and Full or Compact FPU)
    // -------------------------------------------------------------------------
    logic        mul_in_ex0, mul_in_ex1, mul_fire;
    ex_pkt_t     mul_pkt;
    logic [31:0] mul_int_rs1, mul_int_rs2;
    assign mul_in_ex0  = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal && (ex0_r.uop.fu == FU_MUL) && !ex0_spec_miss;
    assign mul_in_ex1  = DUAL_ISSUE && ex1_r.valid && !ex1_r.fetch_fault && !ex1_r.uop.illegal && (ex1_r.uop.fu == FU_MUL) && !ex0_spec_miss && !ex1_spec_miss;
    assign mul_pkt     = (DUAL_ISSUE && mul_in_ex1) ? ex1_r : ex0_r;
    assign mul_int_rs1 = (DUAL_ISSUE && mul_in_ex1) ? ex1_rs1_eff : ex0_rs1_eff;
    assign mul_int_rs2 = (DUAL_ISSUE && mul_in_ex1) ? ex1_rs2_eff : ex0_rs2_eff;
    assign mul_fire    = (mul_in_ex0 || (mul_in_ex1 && !ex0_traps && !ex1_kill_nonram)) &&
                         !mem_fault_trap && !replay_nonram_fire;

    apex_mul #(.TAG_W(TAG_W)) u_mul (
        .clk(clk), .n_rst(n_rst), .flush(1'b0),
        .req_valid(mul_fire), .req_op(mul_pkt.uop.muldiv_op),
        .req_a(mul_int_rs1), .req_b(mul_int_rs2),
        .req_tag({1'b0, mul_pkt.uop.rd}),
        .s1_valid_out(mul_s1_valid), .s1_tag_out(mul_s1_tag),
        .resp_valid(mul_resp_valid), .resp_data(mul_resp_data), .resp_tag(mul_resp_tag)
    );

    logic        div_in_ex0, div_in_ex1, div_fire;
    ex_pkt_t     div_pkt;
    logic [31:0] div_int_rs1, div_int_rs2;
    assign div_in_ex0  = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal && (ex0_r.uop.fu == FU_DIV) && !ex0_spec_miss;
    assign div_in_ex1  = DUAL_ISSUE && ex1_r.valid && !ex1_r.fetch_fault && !ex1_r.uop.illegal && (ex1_r.uop.fu == FU_DIV) && !ex0_spec_miss && !ex1_spec_miss;
    assign div_pkt     = (DUAL_ISSUE && div_in_ex1) ? ex1_r : ex0_r;
    assign div_int_rs1 = (DUAL_ISSUE && div_in_ex1) ? ex1_rs1_eff : ex0_rs1_eff;
    assign div_int_rs2 = (DUAL_ISSUE && div_in_ex1) ? ex1_rs2_eff : ex0_rs2_eff;
    assign div_fire    = (div_in_ex0 || (div_in_ex1 && !ex0_traps && !ex1_kill_nonram)) &&
                         !mem_fault_trap && !replay_nonram_fire;

    apex_div #(.TAG_W(TAG_W), .RADIX4(DUAL_ISSUE)) u_div (
        .clk(clk), .n_rst(n_rst), .flush(1'b0),
        .req_valid(div_fire), .req_ready(div_req_ready), .req_op(div_pkt.uop.muldiv_op),
        .req_a(div_int_rs1), .req_b(div_int_rs2),
        .req_tag({1'b0, div_pkt.uop.rd}),
        .resp_valid(div_resp_valid), .resp_data(div_resp_data), .resp_tag(div_resp_tag)
    );

    logic cvt_fire_mon;

    if (!COMPACT_FPU && !SHARED_FPU) begin : gen_full_fpu
        logic       fma_in_ex0, fma_in_ex1, fma_fire;
        ex_pkt_t    fma_pkt;
        logic [2:0] fma_rm;
        assign fma_in_ex0 = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal && (ex0_r.uop.fu == FU_FPU_FMA) && !ex0_spec_miss;
        assign fma_in_ex1 = DUAL_ISSUE && ex1_r.valid && !ex1_r.fetch_fault && !ex1_r.uop.illegal && (ex1_r.uop.fu == FU_FPU_FMA) && !ex0_spec_miss && !ex1_spec_miss;
        assign fma_pkt    = (DUAL_ISSUE && fma_in_ex1) ? ex1_r : ex0_r;
        assign fma_rm     = (fma_pkt.uop.fp_rm == 3'd7) ? fcsr_frm : fma_pkt.uop.fp_rm;
        assign fma_fire   = (fma_in_ex0 || (fma_in_ex1 && !ex0_traps && !ex1_kill_nonram)) &&
                            !mem_fault_trap && !replay_nonram_fire;

        apex_fpu_fma #(.TAG_W(TAG_W)) u_fma (
            .clk(clk), .n_rst(n_rst), .flush(1'b0),
            .req_valid(fma_fire), .req_op(fma_pkt.uop.fpu_op),
            .req_double(fma_pkt.uop.fp_double), .req_rm(fma_rm),
            .req_a(ex_fp_rs1_eff), .req_b(ex_fp_rs2_eff), .req_c(ex_fp_rs3_eff),
            .req_tag({1'b1, fma_pkt.uop.rd}),
            .resp_valid(fma_resp_valid), .resp_data(fma_resp_data),
            .resp_fflags(fma_resp_fflags), .resp_tag(fma_resp_tag)
        );

        logic        cvt_in_ex0, cvt_in_ex1, cvt_fire;
        ex_pkt_t     cvt_pkt;
        logic [31:0] cvt_int_rs1;
        logic [2:0]  cvt_rm;
        assign cvt_in_ex0   = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal && (ex0_r.uop.fu == FU_FPU_CVT) && !ex0_spec_miss;
        assign cvt_in_ex1   = DUAL_ISSUE && ex1_r.valid && !ex1_r.fetch_fault && !ex1_r.uop.illegal && (ex1_r.uop.fu == FU_FPU_CVT) && !ex0_spec_miss && !ex1_spec_miss;
        assign cvt_pkt      = (DUAL_ISSUE && cvt_in_ex1) ? ex1_r : ex0_r;
        assign cvt_int_rs1  = (DUAL_ISSUE && cvt_in_ex1) ? ex1_rs1_eff : ex0_rs1_eff;
        assign cvt_rm       = (cvt_pkt.uop.fp_rm == 3'd7) ? fcsr_frm : cvt_pkt.uop.fp_rm;
        assign cvt_fire     = (cvt_in_ex0 || (cvt_in_ex1 && !ex0_traps && !ex1_kill_nonram)) &&
                              !mem_fault_trap && !replay_nonram_fire;
        assign cvt_fire_mon = cvt_fire;

        apex_fpu_cvt #(.TAG_W(TAG_W)) u_cvt (
            .clk(clk), .n_rst(n_rst), .flush(1'b0),
            .req_valid(cvt_fire), .req_op(cvt_pkt.uop.fpu_op),
            .req_double(cvt_pkt.uop.fp_double), .req_rm(cvt_rm),
            .req_fp_a(ex_fp_rs1_eff), .req_int_a(cvt_int_rs1),
            .req_tag({cvt_pkt.uop.rd_is_fp, cvt_pkt.uop.rd}),
            .resp_valid(cvt_resp_valid), .resp_to_fp(cvt_resp_to_fp),
            .resp_fp_data(cvt_resp_fp_data), .resp_int_data(cvt_resp_int_data),
            .resp_fflags(cvt_resp_fflags), .resp_tag(cvt_resp_tag)
        );

        logic       ds_in_ex0, ds_in_ex1, ds_fire;
        ex_pkt_t    ds_pkt;
        logic [2:0] ds_rm;
        assign ds_in_ex0 = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal && (ex0_r.uop.fu == FU_FPU_DIV) && !ex0_spec_miss;
        assign ds_in_ex1 = DUAL_ISSUE && ex1_r.valid && !ex1_r.fetch_fault && !ex1_r.uop.illegal && (ex1_r.uop.fu == FU_FPU_DIV) && !ex0_spec_miss && !ex1_spec_miss;
        assign ds_pkt    = (DUAL_ISSUE && ds_in_ex1) ? ex1_r : ex0_r;
        assign ds_rm     = (ds_pkt.uop.fp_rm == 3'd7) ? fcsr_frm : ds_pkt.uop.fp_rm;
        assign ds_fire   = (ds_in_ex0 || (ds_in_ex1 && !ex0_traps && !ex1_kill_nonram)) &&
                           !mem_fault_trap && !replay_nonram_fire;

        apex_fpu_divsqrt #(.TAG_W(TAG_W)) u_divsqrt (
            .clk(clk), .n_rst(n_rst), .flush(1'b0),
            .req_valid(ds_fire), .req_ready(ds_req_ready), .req_op(ds_pkt.uop.fpu_op),
            .req_double(ds_pkt.uop.fp_double), .req_rm(ds_rm),
            .req_a(ex_fp_rs1_eff), .req_b(ex_fp_rs2_eff),
            .req_tag({1'b1, ds_pkt.uop.rd}),
            .resp_valid(ds_resp_valid), .resp_data(ds_resp_data),
            .resp_fflags(ds_resp_fflags), .resp_tag(ds_resp_tag)
        );

        assign cfpu_req_ready = 1'b1;
        assign sfpu_req_valid  = 1'b0;
        assign sfpu_req_op     = 5'd0;
        assign sfpu_req_double = 1'b0;
        assign sfpu_req_rm     = 3'd0;
        assign sfpu_req_a      = 64'd0;
        assign sfpu_req_b      = 64'd0;
        assign sfpu_req_c      = 64'd0;
        assign sfpu_req_int_a  = 32'd0;
        assign sfpu_req_tag    = 6'd0;
    end
    else if (SHARED_FPU) begin : gen_shared_fpu
        logic        cfpu_in_ex0, cfpu_in_ex1, cfpu_fire;
        ex_pkt_t     cfpu_pkt;
        logic [31:0] cfpu_int_rs1;
        logic [2:0]  cfpu_rm;
        logic        sfpu_req_valid_r;
        logic        sfpu_in_flight_r;
        logic [4:0]  sfpu_req_op_r;
        logic        sfpu_req_dbl_r;
        logic [2:0]  sfpu_req_rm_r;
        logic [63:0] sfpu_req_a_r;
        logic [63:0] sfpu_req_b_r;
        logic [63:0] sfpu_req_c_r;
        logic [31:0] sfpu_req_int_a_r;
        logic [5:0]  sfpu_req_tag_r;

        assign cfpu_in_ex0  = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal &&
                              (ex0_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV}) && !ex0_spec_miss;
        assign cfpu_in_ex1  = DUAL_ISSUE && ex1_r.valid && !ex1_r.fetch_fault && !ex1_r.uop.illegal &&
                              (ex1_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV}) && !ex0_spec_miss && !ex1_spec_miss;
        assign cfpu_pkt     = (DUAL_ISSUE && cfpu_in_ex1) ? ex1_r : ex0_r;
        assign cfpu_int_rs1 = (DUAL_ISSUE && cfpu_in_ex1) ? ex1_rs1_eff : ex0_rs1_eff;
        assign cfpu_rm      = (cfpu_pkt.uop.fp_rm == 3'd7) ? fcsr_frm : cfpu_pkt.uop.fp_rm;
        assign cfpu_fire    = (cfpu_in_ex0 || (cfpu_in_ex1 && !ex0_traps && !ex1_kill_nonram)) &&
                              !mem_fault_trap && !replay_nonram_fire;
        assign cvt_fire_mon = 1'b0;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                sfpu_req_valid_r <= 1'b0;
                sfpu_in_flight_r <= 1'b0;
                sfpu_req_op_r    <= 5'd0;
                sfpu_req_dbl_r   <= 1'b0;
                sfpu_req_rm_r    <= 3'd0;
                sfpu_req_a_r     <= 64'd0;
                sfpu_req_b_r     <= 64'd0;
                sfpu_req_c_r     <= 64'd0;
                sfpu_req_int_a_r <= 32'd0;
                sfpu_req_tag_r   <= 6'd0;
            end
            else begin
                if (sfpu_req_valid_r && sfpu_req_ready) begin
                    sfpu_req_valid_r <= 1'b0;
                end
                if (sfpu_resp_valid) begin
                    sfpu_in_flight_r <= 1'b0;
                end
                if (cfpu_fire) begin
                    sfpu_req_valid_r <= 1'b1;
                    sfpu_in_flight_r <= 1'b1;
                    sfpu_req_op_r    <= 5'(cfpu_pkt.uop.fpu_op);
                    sfpu_req_dbl_r   <= cfpu_pkt.uop.fp_double;
                    sfpu_req_rm_r    <= cfpu_rm;
                    sfpu_req_a_r     <= ex_fp_rs1_eff;
                    sfpu_req_b_r     <= ex_fp_rs2_eff;
                    sfpu_req_c_r     <= ex_fp_rs3_eff;
                    sfpu_req_int_a_r <= cfpu_int_rs1;
                    sfpu_req_tag_r   <= {cfpu_pkt.uop.rd_is_fp, cfpu_pkt.uop.rd};
                end
            end
        end

        assign sfpu_req_valid    = sfpu_req_valid_r;
        assign sfpu_req_op       = sfpu_req_op_r;
        assign sfpu_req_double   = sfpu_req_dbl_r;
        assign sfpu_req_rm       = sfpu_req_rm_r;
        assign sfpu_req_a        = sfpu_req_a_r;
        assign sfpu_req_b        = sfpu_req_b_r;
        assign sfpu_req_c        = sfpu_req_c_r;
        assign sfpu_req_int_a    = sfpu_req_int_a_r;
        assign sfpu_req_tag      = sfpu_req_tag_r;

        assign cfpu_req_ready    = !sfpu_req_valid_r && !sfpu_in_flight_r;
        assign cvt_resp_valid    = sfpu_resp_valid;
        assign cvt_resp_to_fp    = sfpu_resp_to_fp;
        assign cvt_resp_fp_data  = sfpu_resp_fp_data;
        assign cvt_resp_int_data = sfpu_resp_int_data;
        assign cvt_resp_fflags   = sfpu_resp_fflags;
        assign cvt_resp_tag      = sfpu_resp_tag;

        assign fma_resp_valid  = 1'b0;
        assign fma_resp_data   = 64'd0;
        assign fma_resp_fflags = 5'd0;
        assign fma_resp_tag    = '0;
        assign ds_req_ready    = 1'b1;
        assign ds_resp_valid   = 1'b0;
        assign ds_resp_data    = 64'd0;
        assign ds_resp_fflags  = 5'd0;
        assign ds_resp_tag     = '0;
    end
    else begin : gen_compact_fpu
        logic        cfpu_in_ex0, cfpu_in_ex1, cfpu_fire;
        ex_pkt_t     cfpu_pkt;
        logic [31:0] cfpu_int_rs1;
        logic [2:0]  cfpu_rm;
        assign cfpu_in_ex0  = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal &&
                              (ex0_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV}) && !ex0_spec_miss;
        assign cfpu_in_ex1  = DUAL_ISSUE && ex1_r.valid && !ex1_r.fetch_fault && !ex1_r.uop.illegal &&
                              (ex1_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV}) && !ex0_spec_miss && !ex1_spec_miss;
        assign cfpu_pkt     = (DUAL_ISSUE && cfpu_in_ex1) ? ex1_r : ex0_r;
        assign cfpu_int_rs1 = (DUAL_ISSUE && cfpu_in_ex1) ? ex1_rs1_eff : ex0_rs1_eff;
        assign cfpu_rm      = (cfpu_pkt.uop.fp_rm == 3'd7) ? fcsr_frm : cfpu_pkt.uop.fp_rm;
        assign cfpu_fire    = (cfpu_in_ex0 || (cfpu_in_ex1 && !ex0_traps && !ex1_kill_nonram)) &&
                              !mem_fault_trap && !replay_nonram_fire;
        assign cvt_fire_mon = 1'b0;

        apex_fpu_compact #(.TAG_W(TAG_W)) u_fpu_compact (
            .clk(clk), .n_rst(n_rst), .flush(1'b0),
            .req_valid(cfpu_fire), .req_ready(cfpu_req_ready),
            .req_op(cfpu_pkt.uop.fpu_op), .req_double(cfpu_pkt.uop.fp_double), .req_rm(cfpu_rm),
            .req_a(ex_fp_rs1_eff), .req_b(ex_fp_rs2_eff), .req_c(ex_fp_rs3_eff),
            .req_int_a(cfpu_int_rs1),
            .req_tag({cfpu_pkt.uop.rd_is_fp, cfpu_pkt.uop.rd}),
            .resp_valid(cvt_resp_valid), .resp_to_fp(cvt_resp_to_fp),
            .resp_fp_data(cvt_resp_fp_data), .resp_int_data(cvt_resp_int_data),
            .resp_fflags(cvt_resp_fflags), .resp_tag(cvt_resp_tag)
        );

        assign fma_resp_valid  = 1'b0;
        assign fma_resp_data   = 64'd0;
        assign fma_resp_fflags = 5'd0;
        assign fma_resp_tag    = '0;
        assign ds_req_ready    = 1'b1;
        assign ds_resp_valid   = 1'b0;
        assign ds_resp_data    = 64'd0;
        assign ds_resp_fflags  = 5'd0;
        assign ds_resp_tag     = '0;
        assign sfpu_req_valid  = 1'b0;
        assign sfpu_req_op     = 5'd0;
        assign sfpu_req_double = 1'b0;
        assign sfpu_req_rm     = 3'd0;
        assign sfpu_req_a      = 64'd0;
        assign sfpu_req_b      = 64'd0;
        assign sfpu_req_c      = 64'd0;
        assign sfpu_req_int_a  = 32'd0;
        assign sfpu_req_tag    = 6'd0;
    end

    // -------------------------------------------------------------------------
    // System / CSR / Trap / Interrupt Control
    // -------------------------------------------------------------------------
    logic        ex0_sys;
    logic        ex0_csr_op;
    logic        ex0_sys_pause;
    logic [31:0] csr_operand;
    logic        mem_fault_trap;
    logic        irq_take;
    logic [31:0] irq_resume_pc;

    assign ex0_sys       = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal && (ex0_r.uop.fu == FU_SYS);
    assign ex0_csr_op    = ex0_sys && (ex0_r.uop.sys_op inside {
                               SYS_CSRRW, SYS_CSRRS, SYS_CSRRC, SYS_CSRRWI, SYS_CSRRSI, SYS_CSRRCI});
    assign ex0_sys_pause = ex0_sys && (ex0_r.uop.sys_op inside {SYS_FENCE_IO, SYS_FENCE_I, SYS_WFI});

    assign csr_addr    = ex0_r.uop.csr_addr;
    assign csr_operand = (ex0_r.uop.sys_op inside {SYS_CSRRWI, SYS_CSRRSI, SYS_CSRRCI})
                       ? ex0_r.uop.imm : ex0_r.int_rs1;

    always_comb begin
        csr_we    = 1'b0;
        csr_wdata = csr_rdata;
        if (ex0_csr_op && !mem_fault_trap) begin
            case (ex0_r.uop.sys_op)
                SYS_CSRRW, SYS_CSRRWI: begin
                    csr_we    = 1'b1;
                    csr_wdata = csr_operand;
                end
                SYS_CSRRS, SYS_CSRRSI: begin
                    csr_we    = (ex0_r.uop.rs1 != 5'd0);
                    csr_wdata = csr_rdata | csr_operand;
                end
                SYS_CSRRC, SYS_CSRRCI: begin
                    csr_we    = (ex0_r.uop.rs1 != 5'd0);
                    csr_wdata = csr_rdata & ~csr_operand;
                end
                default: begin
                end
            endcase
        end
    end

    assign mem_fault_trap = mem_resp_valid && (mem_resp_fault || mem_resp_misaligned);

    assign irq_take      = irq_pending && !halt_latched && !fence_i_active && !redirect_valid_r &&
                           !ex0_r.valid && !ex1_r.valid && !mem_pend_valid && (mem_skid_count == 2'd0) &&
                           !mem_resp_valid && !any_busy && !any_fp_hold && !any_int_hold &&
                           (wfi_sleep || id0_r.valid || iq0_valid);
    assign irq_resume_pc = wfi_sleep ? wfi_resume_pc_r : (id0_r.valid ? id0_r.pc : iq0_pc);

    always_comb begin
        trap_enter = 1'b0;
        trap_pc    = 32'd0;
        trap_cause = 32'd0;
        trap_val   = 32'd0;
        mret_exec  = 1'b0;

        if (mem_fault_trap) begin
            trap_enter = 1'b1;
            trap_pc    = mem_resp_pc;
            if (mem_resp_misaligned) begin
                trap_cause = (mem_resp_write || (mem_resp_atomic && mem_resp_amo_op != AMO_LR))
                           ? STORE_MISALIGNED : LOAD_MISALIGNED;
            end
            else begin
                trap_cause = (mem_resp_write || (mem_resp_atomic && mem_resp_amo_op != AMO_LR))
                           ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;
            end
            trap_val = mem_resp_addr;
        end
        else if (ex0_r.valid) begin
            if (ex0_r.fetch_fault) begin
                trap_enter = 1'b1;
                trap_pc    = ex0_r.pc;
                trap_cause = INSTRUCTION_ACCESS_FAULT;
                trap_val   = ex0_r.fault_addr;
            end
            else if (ex0_r.uop.illegal) begin
                trap_enter = 1'b1;
                trap_pc    = ex0_r.pc;
                trap_cause = ILLEGAL_INSTRUCTION;
                trap_val   = ex0_r.uop.raw_instr;
            end
            else if (mem_in_ex0 && mem_misaligned_ex) begin
                trap_enter = 1'b1;
                trap_pc    = ex0_r.pc;
                trap_cause = (mem_is_write || (mem_is_atomic && mem_pkt.uop.amo_op != AMO_LR))
                           ? STORE_MISALIGNED : LOAD_MISALIGNED;
                trap_val   = mem_eff_addr;
            end
            else if (ex0_sys && ex0_r.uop.sys_op == SYS_ECALL) begin
                trap_enter = 1'b1;
                trap_pc    = ex0_r.pc;
                trap_cause = ENVIRONMENT_CALL;
                trap_val   = 32'd0;
            end
            else if (ex0_sys && ex0_r.uop.sys_op == SYS_EBREAK) begin
                trap_enter = 1'b1;
                trap_pc    = ex0_r.pc;
                trap_cause = BREAKPOINT;
                trap_val   = 32'd0;
            end
            else if (ex0_sys && ex0_r.uop.sys_op == SYS_MRET) begin
                mret_exec = 1'b1;
            end
            else if (DUAL_ISSUE && mem_in_ex1 && mem_misaligned_ex) begin
                trap_enter = 1'b1;
                trap_pc    = ex1_r.pc;
                trap_cause = (mem_is_write || (mem_is_atomic && mem_pkt.uop.amo_op != AMO_LR))
                           ? STORE_MISALIGNED : LOAD_MISALIGNED;
                trap_val   = mem_eff_addr;
            end
        end
        else if (irq_take) begin
            trap_enter = 1'b1;
            trap_pc    = irq_resume_pc;
            trap_cause = irq_cause;
            trap_val   = 32'd0;
        end
    end

    logic        fence_i_finish;
    logic        ex0_traps;
    logic        csr_sync_redirect;
    logic        wfi_resume_redirect;
    logic        ex_nonram_launch;
    logic        ex1_kill_nonram;
    logic        ex_nonram_replay_arm;
    logic        replay_nonram_valid;
    logic [31:0] replay_nonram_pc;
    logic        replay_nonram_fire;

    assign fence_i_finish       = fence_i_active && fence_i_dclean_done && (fence_i_iinv_done || icache_inv_done);
    assign ex0_traps            = ex0_r.valid && (
        ex0_r.fetch_fault || ex0_r.uop.illegal ||
        (mem_in_ex0 && mem_misaligned_ex) ||
        (ex0_sys && (ex0_r.uop.sys_op inside {SYS_ECALL, SYS_EBREAK}))
    );
    assign csr_sync_redirect    = ex0_commit && ex0_csr_op && csr_we &&
                                  (csr_addr inside {12'h002, 12'h003, 12'h300, 12'h304, 12'h7C0});
    assign wfi_resume_redirect  = wfi_sleep && wfi_wake && !trap_enter;
    assign ex_nonram_launch     = mem_ex_launch && (!mem_in_ram_ex || mem_is_atomic);
    assign ex1_kill_nonram      = DUAL_ISSUE && ex1_r.valid && mem_in_ex0 && !mem_in_ram_ex && !mem_misaligned_ex;
    assign ex_nonram_replay_arm = ex_nonram_launch && (ex1_kill_nonram || issue0_ok);
    assign replay_nonram_fire   = replay_nonram_valid && mem_resp_valid && mem_resp_nonram_or_atomic &&
                                  !mem_resp_fault && !mem_resp_misaligned;

    assign redirect_valid = trap_enter || mret_exec || fence_i_finish ||
                            wfi_resume_redirect || replay_nonram_fire || csr_sync_redirect ||
                            ex0_spec_miss ||
                            (br_mispredict && !(br_in_ex1 && ex1_kill_nonram)) ||
                            (ex1_spec_miss && !ex1_kill_nonram);

    always_comb begin
        redirect_pc = 32'd0;
        if (trap_enter) begin
            redirect_pc = mtvec_target;
        end
        else if (mret_exec) begin
            redirect_pc = mepc_out;
        end
        else if (fence_i_finish) begin
            redirect_pc = fence_i_next_pc;
        end
        else if (wfi_resume_redirect) begin
            redirect_pc = wfi_resume_pc_r;
        end
        else if (replay_nonram_fire) begin
            redirect_pc = replay_nonram_pc;
        end
        else if (csr_sync_redirect) begin
            redirect_pc = ex0_r.pc + 32'd4;
        end
        else if (ex0_spec_miss) begin
            redirect_pc = ex0_r.pc;
        end
        else if (br_mispredict && !(br_in_ex1 && ex1_kill_nonram)) begin
            redirect_pc = br_taken ? br_target : br_link_pc;
        end
        else if (ex1_spec_miss && !ex1_kill_nonram) begin
            redirect_pc = ex1_r.pc;
        end
    end

    assign bp_update_valid   = br_valid && !ex0_traps && !mem_fault_trap &&
                               !(br_in_ex1 && ex1_kill_nonram);
    assign bp_update_pc      = br_pkt.pc;
    assign bp_update_taken   = br_taken;
    assign bp_update_target  = br_target;
    assign bp_update_is_cond = br_is_cond;
    assign bp_update_is_call = br_is_call;
    assign bp_update_is_ret  = br_is_ret;
    assign bp_update_ghr     = br_pkt.ghr;

    // -------------------------------------------------------------------------
    // Commit & Writeback Arbitration (100% FF-driven FP & Async Int WB ports!)
    // -------------------------------------------------------------------------
    logic ex0_commit;
    logic ex1_commit;
    assign ex0_commit = ex0_r.valid && !mem_fault_trap && !ex0_traps && !replay_nonram_fire && !ex0_spec_miss;
    assign ex1_commit = DUAL_ISSUE && ex1_r.valid && !mem_fault_trap && !ex0_traps && !replay_nonram_fire &&
                        !ex0_spec_miss && !ex1_spec_miss && !ex1_kill_nonram && !(mem_in_ex1 && mem_misaligned_ex);

    logic        ex0_wb_int_en;
    logic [4:0]  ex0_wb_int_rd;
    logic [31:0] ex0_non_alu_data;
    logic [31:0] ex0_wb_int_data;

    logic        ex1_wb_int_en;
    logic [4:0]  ex1_wb_int_rd;
    logic [31:0] ex1_wb_int_data;

    logic        fpfast_wb_fp_en;
    logic [4:0]  fpfast_wb_fp_rd;
    logic [63:0] fpfast_wb_fp_data;

    logic        fpfast_wb_int_en;
    logic [4:0]  fpfast_wb_int_rd;
    logic [31:0] fpfast_wb_int_data;

    always_comb begin
        ex0_wb_int_en    = ex0_commit && ex0_is_sync_int_r;
        ex0_wb_int_rd    = ex0_r.uop.rd;
        ex0_non_alu_data = (ex0_r.uop.fu == FU_SYS) ? csr_rdata : br_link_pc;
        ex0_wb_int_data  = ex0_is_alu_r ? ex0_alu_res : ex0_non_alu_data;

        ex1_wb_int_en    = DUAL_ISSUE && ex1_commit && ex1_is_sync_int_r;
        ex1_wb_int_rd    = ex1_r.uop.rd;
        ex1_wb_int_data  = DUAL_ISSUE ? (ex1_is_alu_r ? ex1_alu_res : br_link_pc) : 32'd0;

        fpfast_wb_fp_en   = ((ex0_commit && fpfast_in_ex0) || (ex1_commit && fpfast_in_ex1)) &&
                            fpfast_pkt.uop.rd_write && fpfast_pkt.uop.rd_is_fp;
        fpfast_wb_fp_rd   = fpfast_pkt.uop.rd;
        fpfast_wb_fp_data = fpfast_fp_res;

        fpfast_wb_int_en   = ((ex0_commit && fpfast_in_ex0) || (ex1_commit && fpfast_in_ex1)) &&
                             fpfast_pkt.uop.rd_write && !fpfast_pkt.uop.rd_is_fp && (fpfast_pkt.uop.rd != 5'd0);
        fpfast_wb_int_rd   = fpfast_pkt.uop.rd;
        fpfast_wb_int_data = fpfast_int_res;
    end

    logic        mem_wb_int_cand;
    logic        mem_wb_fp_cand;
    logic [31:0] mem_wb_int_val;
    logic [63:0] mem_wb_fp_val;
    assign mem_wb_int_cand = mem_resp_valid && !mem_resp_fault && !mem_resp_misaligned &&
                             mem_resp_rd_write && !mem_resp_rd_is_fp && (mem_resp_rd != 5'd0);
    assign mem_wb_fp_cand  = mem_resp_valid && !mem_resp_fault && !mem_resp_misaligned &&
                             mem_resp_rd_write && mem_resp_rd_is_fp;
    assign mem_wb_int_val  = mem_resp_rdata[31:0];
    // Single-precision FP loads are NaN-boxed when latched into mem_resp_rdata.
    assign mem_wb_fp_val   = mem_resp_rdata;

    logic        cvt_wb_int_cand;
    logic        cvt_wb_fp_cand;
    assign cvt_wb_int_cand = cvt_resp_valid && !cvt_resp_to_fp && (cvt_resp_tag[4:0] != 5'd0);
    assign cvt_wb_fp_cand  = cvt_resp_valid &&  cvt_resp_to_fp;

    // 1-port Async Int WB Arbiter (gated by !ex0_wb_int_valid on single-issue 2R1W LUTRAM).
    logic        ex0_wb_int_valid;
    logic        async_int_can_go;
    logic        async_int_we;
    logic [4:0]  async_int_rd;
    logic [31:0] async_int_data;
    logic        take_int_mul_hold, take_int_mem_hold, take_int_div_hold, take_int_cvt_hold, take_int_fast_hold;
    logic        take_int_mul_live, take_int_mem_live, take_int_div_live, take_int_cvt_live;

    assign ex0_wb_int_valid = ex0_wb_int_en && (ex0_wb_int_rd != 5'd0);
    // Pure-FF worker RF write-port gate: ex0_is_sync_int_r already requires a valid
    // non-x0 integer write, so gating on pure FFs severs ex0_traps/AGU from issue0_ok.
    assign async_int_can_go = DUAL_ISSUE || !(ex0_r.valid && ex0_is_sync_int_r);

    always_comb begin
        async_int_we       = 1'b0;
        async_int_rd       = 5'd0;
        async_int_data     = 32'd0;
        take_int_mul_hold  = 1'b0;
        take_int_mem_hold  = 1'b0;
        take_int_div_hold  = 1'b0;
        take_int_cvt_hold  = 1'b0;
        take_int_fast_hold = 1'b0;
        take_int_mul_live  = 1'b0;
        take_int_mem_live  = 1'b0;
        take_int_div_live  = 1'b0;
        take_int_cvt_live  = 1'b0;

        if (async_int_can_go) begin
            if (int_hold_mul_v) begin
                async_int_we      = 1'b1;
                async_int_rd      = int_hold_mul_rd;
                async_int_data    = int_hold_mul_data;
                take_int_mul_hold = 1'b1;
            end
            else if (mul_resp_valid && mul_resp_tag[4:0] != 5'd0) begin
                async_int_we      = 1'b1;
                async_int_rd      = mul_resp_tag[4:0];
                async_int_data    = mul_resp_data;
                take_int_mul_live = 1'b1;
            end
            else if (int_hold_fast_v) begin
                async_int_we       = 1'b1;
                async_int_rd       = int_hold_fast_rd;
                async_int_data     = int_hold_fast_data;
                take_int_fast_hold = 1'b1;
            end
            else if (int_hold_mem_v) begin
                async_int_we      = 1'b1;
                async_int_rd      = int_hold_mem_rd;
                async_int_data    = int_hold_mem_data;
                take_int_mem_hold = 1'b1;
            end
            else if (int_hold_div_v) begin
                async_int_we      = 1'b1;
                async_int_rd      = int_hold_div_rd;
                async_int_data    = int_hold_div_data;
                take_int_div_hold = 1'b1;
            end
            else if (int_hold_cvt_v) begin
                async_int_we      = 1'b1;
                async_int_rd      = int_hold_cvt_rd;
                async_int_data    = int_hold_cvt_data;
                take_int_cvt_hold = 1'b1;
            end
            else if (mem_wb_int_cand) begin
                async_int_we      = 1'b1;
                async_int_rd      = mem_resp_rd;
                async_int_data    = mem_wb_int_val;
                take_int_mem_live = 1'b1;
            end
            else if (div_resp_valid && div_resp_tag[4:0] != 5'd0) begin
                async_int_we      = 1'b1;
                async_int_rd      = div_resp_tag[4:0];
                async_int_data    = div_resp_data;
                take_int_div_live = 1'b1;
            end
            else if (cvt_wb_int_cand) begin
                async_int_we      = 1'b1;
                async_int_rd      = cvt_resp_tag[4:0];
                async_int_data    = cvt_resp_int_data;
                take_int_cvt_live = 1'b1;
            end
        end
    end

    // Integer Register File: 4R3W Live-Value-Table (LVT) LUTRAM on DUAL_ISSUE=1
    // (3 dedicated write banks + 32x2-bit LVT FFs with 2'd3=reset-zero; eliminates
    // 4R3W FF crossbar congestion); 2R1W LUTRAM on DUAL_ISSUE=0.
    logic [31:0] id0_rf_rs1, id0_rf_rs2;
    logic [31:0] id1_rf_rs1, id1_rf_rs2;

    if (DUAL_ISSUE) begin : gen_int_rf_lvt
        logic        b0_we, b1_we, b2_we;
        logic [1:0]  int_lvt [32];
        logic [31:0] b0_r0, b0_r1, b0_r2, b0_r3;
        logic [31:0] b1_r0, b1_r1, b1_r2, b1_r3;
        logic [31:0] b2_r0, b2_r1, b2_r2, b2_r3;

        assign b0_we = async_int_we && (async_int_rd != 5'd0);
        assign b1_we = ex0_wb_int_valid;
        assign b2_we = ex1_wb_int_en && (ex1_wb_int_rd != 5'd0);

        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b0_p0 (
            .clk(clk), .write_enable(b0_we), .write_address(async_int_rd),
            .write_data(async_int_data), .read_address(id0_r.uop.rs1), .read_data(b0_r0)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b0_p1 (
            .clk(clk), .write_enable(b0_we), .write_address(async_int_rd),
            .write_data(async_int_data), .read_address(id0_r.uop.rs2), .read_data(b0_r1)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b0_p2 (
            .clk(clk), .write_enable(b0_we), .write_address(async_int_rd),
            .write_data(async_int_data), .read_address(id1_r.uop.rs1), .read_data(b0_r2)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b0_p3 (
            .clk(clk), .write_enable(b0_we), .write_address(async_int_rd),
            .write_data(async_int_data), .read_address(id1_r.uop.rs2), .read_data(b0_r3)
        );

        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b1_p0 (
            .clk(clk), .write_enable(b1_we), .write_address(ex0_wb_int_rd),
            .write_data(ex0_wb_int_data), .read_address(id0_r.uop.rs1), .read_data(b1_r0)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b1_p1 (
            .clk(clk), .write_enable(b1_we), .write_address(ex0_wb_int_rd),
            .write_data(ex0_wb_int_data), .read_address(id0_r.uop.rs2), .read_data(b1_r1)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b1_p2 (
            .clk(clk), .write_enable(b1_we), .write_address(ex0_wb_int_rd),
            .write_data(ex0_wb_int_data), .read_address(id1_r.uop.rs1), .read_data(b1_r2)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b1_p3 (
            .clk(clk), .write_enable(b1_we), .write_address(ex0_wb_int_rd),
            .write_data(ex0_wb_int_data), .read_address(id1_r.uop.rs2), .read_data(b1_r3)
        );

        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b2_p0 (
            .clk(clk), .write_enable(b2_we), .write_address(ex1_wb_int_rd),
            .write_data(ex1_wb_int_data), .read_address(id0_r.uop.rs1), .read_data(b2_r0)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b2_p1 (
            .clk(clk), .write_enable(b2_we), .write_address(ex1_wb_int_rd),
            .write_data(ex1_wb_int_data), .read_address(id0_r.uop.rs2), .read_data(b2_r1)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b2_p2 (
            .clk(clk), .write_enable(b2_we), .write_address(ex1_wb_int_rd),
            .write_data(ex1_wb_int_data), .read_address(id1_r.uop.rs1), .read_data(b2_r2)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_b2_p3 (
            .clk(clk), .write_enable(b2_we), .write_address(ex1_wb_int_rd),
            .write_data(ex1_wb_int_data), .read_address(id1_r.uop.rs2), .read_data(b2_r3)
        );

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                for (int i = 0; i < 32; i++) begin
                    int_lvt[i] <= 2'd3;
                end
            end
            else begin
                // Older async WB runs first so younger EX0/EX1 wins same-edge WAW.
                if (b0_we) begin
                    int_lvt[async_int_rd] <= 2'd0;
                end
                if (b1_we) begin
                    int_lvt[ex0_wb_int_rd] <= 2'd1;
                end
                if (b2_we) begin
                    int_lvt[ex1_wb_int_rd] <= 2'd2;
                end
            end
        end

        always_comb begin
            case (int_lvt[id0_r.uop.rs1])
                2'd0:    id0_rf_rs1 = b0_r0;
                2'd1:    id0_rf_rs1 = b1_r0;
                2'd2:    id0_rf_rs1 = b2_r0;
                default: id0_rf_rs1 = 32'd0;
            endcase
            case (int_lvt[id0_r.uop.rs2])
                2'd0:    id0_rf_rs2 = b0_r1;
                2'd1:    id0_rf_rs2 = b1_r1;
                2'd2:    id0_rf_rs2 = b2_r1;
                default: id0_rf_rs2 = 32'd0;
            endcase
            case (int_lvt[id1_r.uop.rs1])
                2'd0:    id1_rf_rs1 = b0_r2;
                2'd1:    id1_rf_rs1 = b1_r2;
                2'd2:    id1_rf_rs1 = b2_r2;
                default: id1_rf_rs1 = 32'd0;
            endcase
            case (int_lvt[id1_r.uop.rs2])
                2'd0:    id1_rf_rs2 = b0_r3;
                2'd1:    id1_rf_rs2 = b1_r3;
                2'd2:    id1_rf_rs2 = b2_r3;
                default: id1_rf_rs2 = 32'd0;
            endcase
        end
    end
    else begin : gen_int_rf_lutram
        logic        int_lut_we;
        logic [4:0]  int_lut_waddr;
        logic [31:0] int_lut_non_alu;
        logic [31:0] int_lut_wdata;
        assign int_lut_we      = ex0_wb_int_valid || (async_int_we && async_int_rd != 5'd0);
        assign int_lut_waddr   = ex0_wb_int_valid ? ex0_wb_int_rd   : async_int_rd;
        assign int_lut_non_alu = ex0_wb_int_valid ? ex0_non_alu_data : async_int_data;
        assign int_lut_wdata   = (ex0_wb_int_valid && ex0_is_alu_r) ? ex0_alu_res : int_lut_non_alu;

        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_p1 (
            .clk(clk), .write_enable(int_lut_we), .write_address(int_lut_waddr),
            .write_data(int_lut_wdata), .read_address(id0_r.uop.rs1), .read_data(id0_rf_rs1)
        );
        lut_ram #(.WIDTH(32), .ADDRESS_WIDTH(5)) int_rf_p2 (
            .clk(clk), .write_enable(int_lut_we), .write_address(int_lut_waddr),
            .write_data(int_lut_wdata), .read_address(id0_r.uop.rs2), .read_data(id0_rf_rs2)
        );
        assign id1_rf_rs1 = 32'd0;
        assign id1_rf_rs2 = 32'd0;
    end

    // 1-port FP RF Write Arbiter (100% FF-driven! fpfast_wb_fp always uses fp_hold_fast_v).
    logic        fp_rf_we;
    logic [4:0]  fp_rf_waddr;
    logic [63:0] fp_rf_wdata;
    logic        take_fp_mem_hold, take_fp_cvt_hold, take_fp_ds_hold, take_fp_fast_hold;
    logic        take_fp_mem_live, take_fp_cvt_live, take_fp_ds_live;

    always_comb begin
        fp_rf_we          = 1'b0;
        fp_rf_waddr       = 5'd0;
        fp_rf_wdata       = 64'd0;
        take_fp_mem_hold  = 1'b0;
        take_fp_cvt_hold  = 1'b0;
        take_fp_ds_hold   = 1'b0;
        take_fp_fast_hold = 1'b0;
        take_fp_mem_live  = 1'b0;
        take_fp_cvt_live  = 1'b0;
        take_fp_ds_live   = 1'b0;

        if (fma_resp_valid) begin
            fp_rf_we    = 1'b1;
            fp_rf_waddr = fma_resp_tag[4:0];
            fp_rf_wdata = fma_resp_data;
        end
        else if (fp_hold_mem_v) begin
            fp_rf_we         = 1'b1;
            fp_rf_waddr      = fp_hold_mem_rd;
            fp_rf_wdata      = fp_hold_mem_data;
            take_fp_mem_hold = 1'b1;
        end
        else if (fp_hold_cvt_v) begin
            fp_rf_we         = 1'b1;
            fp_rf_waddr      = fp_hold_cvt_rd;
            fp_rf_wdata      = fp_hold_cvt_data;
            take_fp_cvt_hold = 1'b1;
        end
        else if (fp_hold_ds_v) begin
            fp_rf_we        = 1'b1;
            fp_rf_waddr     = fp_hold_ds_rd;
            fp_rf_wdata     = fp_hold_ds_data;
            take_fp_ds_hold = 1'b1;
        end
        else if (fp_hold_fast_v) begin
            fp_rf_we          = 1'b1;
            fp_rf_waddr       = fp_hold_fast_rd;
            fp_rf_wdata       = fp_hold_fast_data;
            take_fp_fast_hold = 1'b1;
        end
        else if (mem_wb_fp_cand) begin
            fp_rf_we         = 1'b1;
            fp_rf_waddr      = mem_resp_rd;
            fp_rf_wdata      = mem_wb_fp_val;
            take_fp_mem_live = 1'b1;
        end
        else if (cvt_wb_fp_cand) begin
            fp_rf_we         = 1'b1;
            fp_rf_waddr      = cvt_resp_tag[4:0];
            fp_rf_wdata      = cvt_resp_fp_data;
            take_fp_cvt_live = 1'b1;
        end
        else if (ds_resp_valid) begin
            fp_rf_we        = 1'b1;
            fp_rf_waddr     = ds_resp_tag[4:0];
            fp_rf_wdata     = ds_resp_data;
            take_fp_ds_live = 1'b1;
        end
    end

    // 3R1W LUTRAM FP Register File.
    logic [4:0]  fp_raddr1, fp_raddr2, fp_raddr3;
    logic [63:0] fp_rdata1_raw, fp_rdata2_raw, fp_rdata3_raw;
    logic [63:0] fp_rdata1, fp_rdata2, fp_rdata3;

    lut_ram #(.WIDTH(64), .ADDRESS_WIDTH(5)) fp_rf_p1 (
        .clk(clk), .write_enable(fp_rf_we), .write_address(fp_rf_waddr),
        .write_data(fp_rf_wdata), .read_address(fp_raddr1), .read_data(fp_rdata1_raw)
    );
    lut_ram #(.WIDTH(64), .ADDRESS_WIDTH(5)) fp_rf_p2 (
        .clk(clk), .write_enable(fp_rf_we), .write_address(fp_rf_waddr),
        .write_data(fp_rf_wdata), .read_address(fp_raddr2), .read_data(fp_rdata2_raw)
    );
    lut_ram #(.WIDTH(64), .ADDRESS_WIDTH(5)) fp_rf_p3 (
        .clk(clk), .write_enable(fp_rf_we), .write_address(fp_rf_waddr),
        .write_data(fp_rf_wdata), .read_address(fp_raddr3), .read_data(fp_rdata3_raw)
    );

    // Fast 1-FF live-response bypass (no 8-way arbiter!) for loads arriving 2 cycles
    // after issue (mem_resp_valid) on Hart 0, plus direct 1-FF FMA bypass.
    logic       mem_live_int_ok;
    logic       mem_live_fp_ok;
    assign mem_live_int_ok = DUAL_ISSUE && mem_wb_int_cand && !any_int_hold && !mul_resp_valid &&
                             !(ex0_waw_async_r && (mem_resp_rd == ex0_r.uop.rd)) &&
                             !(ex1_waw_async_r && (mem_resp_rd == ex1_r.uop.rd));
    assign mem_live_fp_ok  = DUAL_ISSUE && mem_wb_fp_cand && !fma_resp_valid && !any_fp_hold;

    assign fp_rdata1 = (fma_resp_valid && fma_resp_tag[4:0] == fp_raddr1) ? fma_resp_data
                     : (mem_live_fp_ok && mem_resp_rd == fp_raddr1)       ? mem_wb_fp_val
                     : fp_rdata1_raw;
    assign fp_rdata2 = (fma_resp_valid && fma_resp_tag[4:0] == fp_raddr2) ? fma_resp_data
                     : (mem_live_fp_ok && mem_resp_rd == fp_raddr2)       ? mem_wb_fp_val
                     : fp_rdata2_raw;
    assign fp_rdata3 = (fma_resp_valid && fma_resp_tag[4:0] == fp_raddr3) ? fma_resp_data
                     : (mem_live_fp_ok && mem_resp_rd == fp_raddr3)       ? mem_wb_fp_val
                     : fp_rdata3_raw;

    assign fp_dirty_set = fp_rf_we;
    assign fp_flags_we  = fma_resp_valid || cvt_resp_valid || ds_resp_valid ||
                          (fpfast_valid && ((fpfast_in_ex0 && ex0_commit) || (fpfast_in_ex1 && ex1_commit)));
    assign fp_flags_or  = (fma_resp_valid ? fma_resp_fflags : 5'd0) |
                          (cvt_resp_valid ? cvt_resp_fflags : 5'd0) |
                          (ds_resp_valid  ? ds_resp_fflags  : 5'd0) |
                          ((fpfast_valid && ((fpfast_in_ex0 && ex0_commit) || (fpfast_in_ex1 && ex1_commit)))
                           ? fpfast_flags : 5'd0);

    assign retire_count = {1'b0, ex0_commit} + {1'b0, ex1_commit};

    // -------------------------------------------------------------------------
    // IS Stage: 1-wide or 2-wide Dispatch (100% FF-driven hazard & unit checks!)
    // -------------------------------------------------------------------------
    function automatic logic uop_reads_fp(input decoded_uop_t u);
        return (u.rs1_used && u.rs1_is_fp) || (u.rs2_used && u.rs2_is_fp) || u.rs3_used;
    endfunction

    logic id0_reads_fp, id1_reads_fp;
    assign id0_reads_fp = uop_reads_fp(id0_r.uop);
    assign id1_reads_fp = DUAL_ISSUE && uop_reads_fp(id1_r.uop);

    assign fp_raddr1 = (DUAL_ISSUE && !id0_reads_fp) ? id1_r.uop.rs1 : id0_r.uop.rs1;
    assign fp_raddr2 = (DUAL_ISSUE && !id0_reads_fp) ? id1_r.uop.rs2 : id0_r.uop.rs2;
    assign fp_raddr3 = (DUAL_ISSUE && !id0_reads_fp) ? id1_r.uop.rs3 : id0_r.uop.rs3;

    // Pure-FF speculative load-hit & deterministic mul wakeup for 2-cycle latency.
    logic       mem_spec_int_en;
    logic [4:0] mem_spec_int_rd;
    logic       mem_spec_fp_en;
    logic [4:0] mem_spec_fp_rd;
    logic       mem_spec_waw_ok;
    logic       mul_spec_en;
    logic [4:0] mul_spec_rd;

    assign mem_spec_int_en = mem_pend_valid && mem_pend.rd_write && !mem_pend.rd_is_fp &&
                             (mem_pend.rd != 5'd0) && dc_lookup_active && !mem_pend.nonram_or_atomic;
    assign mem_spec_int_rd = mem_pend.rd;
    assign mem_spec_fp_en  = mem_pend_valid && mem_pend.rd_write && mem_pend.rd_is_fp &&
                             dc_lookup_active && !mem_pend.nonram_or_atomic;
    assign mem_spec_fp_rd  = mem_pend.rd;
    assign mem_spec_waw_ok = DUAL_ISSUE && !any_int_hold && !mul_s1_busy && !mul_resp_valid &&
                             !mem_resp_valid && !ex_has_fpfast_fp && !div_resp_valid && !cvt_wb_int_cand;
    assign mul_spec_en     = mul_s1_valid && (mul_s1_tag[4:0] != 5'd0);
    assign mul_spec_rd     = mul_s1_tag[4:0];

    // Late-ALU 1-LUT5 EX-forwarding: pre-muxes all pure-FF sources (CSR, link PC,
    // live_int_val, RF/PC/imm) in parallel with u_alu0/u_alu1 so ex0_alu_res and
    // ex1_alu_res pass through only a single LUT5 before IS->EX pipeline registers.
    function automatic logic [31:0] fwd_int_val(input logic [4:0] r, input logic [31:0] base_val);
        logic        nz;
        logic        hit_ex1, hit_ex0;
        logic        sel_ex1_alu, sel_ex0_alu;
        logic [31:0] pre_val;
        nz          = (r != 5'd0);
        hit_ex1     = DUAL_ISSUE && nz && ex1_is_sync_int_r && (ex1_wb_int_rd == r);
        hit_ex0     = nz && ex0_is_sync_int_r && (ex0_wb_int_rd == r);
        sel_ex1_alu = hit_ex1 && ex1_is_alu_r;
        sel_ex0_alu = !hit_ex1 && hit_ex0 && ex0_is_alu_r;
        pre_val     = hit_ex1                                 ? br_link_pc
                    : hit_ex0                                 ? ex0_non_alu_data
                    : (nz && mem_live_int_ok && mem_resp_rd == r) ? mem_wb_int_val
                    : base_val;
        return sel_ex1_alu ? ex1_alu_res
             : sel_ex0_alu ? ex0_alu_res
             : pre_val;
    endfunction

    function automatic logic uop_regs_ready(
        input decoded_uop_t u,
        input logic [31:0]  ib,
        input logic [31:0]  fb,
        input logic         i_live_en,
        input logic [4:0]   i_live_rd,
        input logic         f_live_en,
        input logic [4:0]   f_live_rd,
        input logic         fma_clr_en,
        input logic [4:0]   fma_clr_rd,
        input logic         ms_i_en,
        input logic [4:0]   ms_i_rd,
        input logic         ms_f_en,
        input logic [4:0]   ms_f_rd,
        input logic         ms_waw,
        input logic         muls_en,
        input logic [4:0]   muls_rd
    );
        logic s1_busy, s2_busy, s3_busy, d_busy;
        logic fp_spec_ok;
        logic mul_spec_ok;
        logic mem_spec_i_ok;
        // Keep FU_FPU_FAST off mem_spec_fp, BR_JALR/FU_DIV off mem_spec_int, and BR/MEM off mul_spec for Fmax.
        fp_spec_ok    = ms_f_en && (u.fu != FU_FPU_FAST);
        mul_spec_ok   = muls_en && (u.fu != FU_BRANCH) && !(u.fu inside {FU_LOAD, FU_STORE, FU_ATOMIC});
        mem_spec_i_ok = ms_i_en && (u.fu != FU_DIV) && !(u.fu == FU_BRANCH && u.br_op == BR_JALR);
        s1_busy = u.rs1_used && (u.rs1_is_fp
            ? (fb[u.rs1] && !(fma_clr_en && (fma_clr_rd == u.rs1)) && !(f_live_en && (f_live_rd == u.rs1)) && !(fp_spec_ok && (ms_f_rd == u.rs1)))
            : (ib[u.rs1] && !(i_live_en && (i_live_rd == u.rs1)) && !(mem_spec_i_ok && (ms_i_rd == u.rs1)) && !(mul_spec_ok && (muls_rd == u.rs1))));
        s2_busy = u.rs2_used && (u.rs2_is_fp
            ? (fb[u.rs2] && !(fma_clr_en && (fma_clr_rd == u.rs2)) && !(f_live_en && (f_live_rd == u.rs2)) && !(fp_spec_ok && (ms_f_rd == u.rs2)))
            : (ib[u.rs2] && !(i_live_en && (i_live_rd == u.rs2)) && !(mem_spec_i_ok && (ms_i_rd == u.rs2)) && !(mul_spec_ok && (muls_rd == u.rs2))));
        s3_busy = u.rs3_used && (fb[u.rs3] && !(fma_clr_en && (fma_clr_rd == u.rs3)) && !(f_live_en && (f_live_rd == u.rs3)) && !(fp_spec_ok && (ms_f_rd == u.rs3)));
        d_busy  = u.rd_write && (u.rd_is_fp
            ? (fb[u.rd] && !(fma_clr_en && (fma_clr_rd == u.rd)) && !(f_live_en && (f_live_rd == u.rd)))
            : (ib[u.rd] && !(i_live_en && (i_live_rd == u.rd)) && !(ms_waw && mem_spec_i_ok && (ms_i_rd == u.rd))));
        return !(s1_busy || s2_busy || s3_busy || d_busy);
    endfunction

    // Pure-FF structural busy flags (ZERO dependency on AGU, traps, or BRAM!).
    logic ex_has_mem;
    logic ex_has_mul;
    logic ex_has_div;
    logic ex_has_cvt;
    logic ex_has_ds;
    logic ex_has_cfpu;
    logic ex_has_fpfast_fp;
    logic mem_will_hold;

    assign ex_has_mem       = (ex0_r.valid && (ex0_r.uop.fu inside {FU_LOAD, FU_STORE, FU_ATOMIC})) ||
                              (DUAL_ISSUE && ex1_r.valid && (ex1_r.uop.fu inside {FU_LOAD, FU_STORE, FU_ATOMIC}));
    assign ex_has_mul       = (ex0_r.valid && (ex0_r.uop.fu == FU_MUL)) ||
                              (DUAL_ISSUE && ex1_r.valid && (ex1_r.uop.fu == FU_MUL));
    assign ex_has_div       = (ex0_r.valid && (ex0_r.uop.fu == FU_DIV)) ||
                              (DUAL_ISSUE && ex1_r.valid && (ex1_r.uop.fu == FU_DIV));
    assign ex_has_cvt       = (ex0_r.valid && (ex0_r.uop.fu == FU_FPU_CVT)) ||
                              (DUAL_ISSUE && ex1_r.valid && (ex1_r.uop.fu == FU_FPU_CVT));
    assign ex_has_ds        = (ex0_r.valid && (ex0_r.uop.fu == FU_FPU_DIV)) ||
                              (DUAL_ISSUE && ex1_r.valid && (ex1_r.uop.fu == FU_FPU_DIV));
    assign ex_has_cfpu      = (ex0_r.valid && (ex0_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV})) ||
                              (DUAL_ISSUE && ex1_r.valid && (ex1_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV}));
    assign ex_has_fpfast_fp = (ex0_r.valid && (ex0_r.uop.fu == FU_FPU_FAST)) ||
                              (DUAL_ISSUE && ex1_r.valid && (ex1_r.uop.fu == FU_FPU_FAST));
    assign mem_will_hold    = mem_resp_valid &&
                              ((mem_wb_int_cand && !take_int_mem_live) || (mem_wb_fp_cand && !take_fp_mem_live));

    logic mem_busy_eff;
    logic div_busy_eff;
    logic ds_busy_eff;
    logic cvt_busy_eff;
    logic fma_busy_eff;
    logic cfpu_busy_eff;
    logic mul_busy_eff;
    logic fpfast_busy_eff;
    logic nonram_stall_eff;
    logic pipeline_empty_for_sys;

    logic mem_skid_has_nonram;
    assign mem_skid_has_nonram = ((mem_skid_count >= 2'd1) && mem_skid_mem[mem_skid_head].nonram_or_atomic) ||
                                 ((mem_skid_count == 2'd2) && mem_skid_mem[~mem_skid_head].nonram_or_atomic);

    assign mem_busy_eff     = dc_req_busy || (mem_skid_count != 2'd0) || mem_wb_q_nonempty_r || mem_will_hold;
    assign div_busy_eff     = ex_has_div || !div_req_ready || div_resp_valid || int_hold_div_v;
    assign ds_busy_eff      = ex_has_ds  || !ds_req_ready  || ds_resp_valid  || fp_hold_ds_v;
    assign cvt_busy_eff     = ex_has_cvt || cvt_s1_busy || cvt_s2_busy || cvt_s3_busy || cvt_resp_valid || int_hold_cvt_v || fp_hold_cvt_v;
    assign fma_busy_eff     = any_fp_hold;
    assign cfpu_busy_eff    = ex_has_cfpu || !cfpu_req_ready || cvt_resp_valid || int_hold_cvt_v || fp_hold_cvt_v;
    assign mul_busy_eff     = DUAL_ISSUE ? any_int_hold : (ex_has_mul || mul_s1_busy || mul_resp_valid || any_int_hold);
    assign fpfast_busy_eff  = ex_has_fpfast_fp || fp_hold_fast_v || int_hold_fast_v;
    assign nonram_stall_eff = (mem_pend_valid && mem_pend.nonram_or_atomic) ||
                              mem_skid_has_nonram ||
                              (mem_resp_valid && mem_resp_nonram_or_atomic);
    assign pipeline_empty_for_sys = !ex0_r.valid && !ex1_r.valid && !mem_pend_valid &&
                                    (mem_skid_count == 2'd0) && !mem_resp_valid &&
                                    !any_busy && !any_fp_hold && !any_int_hold;

    (* keep = "true" *) logic id0_regs_ok;
    (* keep = "true" *) logic id1_regs_ok;
    (* keep = "true" *) logic issue0_ok;
    (* keep = "true" *) logic issue1_self_ok;
    (* keep = "true" *) logic issue1_ok;
    logic id0_is_mem, id1_is_mem;
    logic id0_is_sys_or_trap, id1_is_sys_or_trap;
    logic raw_waw_0_to_1;
    logic fu_conflict_0_1;
    logic unit0_ok, unit1_ok;

    assign id0_is_mem         = (id0_r.uop.fu inside {FU_LOAD, FU_STORE, FU_ATOMIC});
    assign id1_is_mem         = DUAL_ISSUE && (id1_r.uop.fu inside {FU_LOAD, FU_STORE, FU_ATOMIC});
    assign id0_is_sys_or_trap = id0_r.fetch_fault || id0_r.uop.illegal ||
                                (id0_r.uop.fu == FU_SYS) || (id0_r.uop.fu == FU_ATOMIC);
    assign id1_is_sys_or_trap = DUAL_ISSUE && (id1_r.fetch_fault || id1_r.uop.illegal ||
                                (id1_r.uop.fu == FU_SYS) || (id1_r.uop.fu == FU_ATOMIC));

    always_comb begin
        id0_regs_ok     = 1'b0;
        id1_regs_ok     = 1'b0;
        issue0_ok       = 1'b0;
        issue1_self_ok  = 1'b0;
        raw_waw_0_to_1  = 1'b0;
        fu_conflict_0_1 = 1'b0;
        unit0_ok        = 1'b1;
        unit1_ok        = 1'b1;

        // Note: redirect_valid and ex_nonram_replay_arm squash IS->EX in parallel
        // at the pipeline FF inputs instead of lengthening issue0_ok/iq_pop_count!
        if (!wfi_sleep && !halt_latched && !fence_i_active && !irq_pending &&
                !replay_nonram_valid && !nonram_stall_eff && !ex0_sys_pause && id0_r.valid) begin
            if (id0_is_sys_or_trap) begin
                issue0_ok = pipeline_empty_for_sys;
            end
            else begin
                if (id0_is_mem && mem_busy_eff)                     unit0_ok = 1'b0;
                if (id0_r.uop.fu == FU_MUL      && mul_busy_eff)    unit0_ok = 1'b0;
                if (id0_r.uop.fu == FU_DIV      && div_busy_eff)    unit0_ok = 1'b0;
                if (id0_r.uop.fu == FU_FPU_FAST && fpfast_busy_eff) unit0_ok = 1'b0;
                if (COMPACT_FPU || SHARED_FPU) begin
                    if ((id0_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV}) && cfpu_busy_eff) begin
                        unit0_ok = 1'b0;
                    end
                end
                else begin
                    if (id0_r.uop.fu == FU_FPU_FMA && fma_busy_eff) unit0_ok = 1'b0;
                    if (id0_r.uop.fu == FU_FPU_CVT && cvt_busy_eff) unit0_ok = 1'b0;
                    if (id0_r.uop.fu == FU_FPU_DIV && ds_busy_eff)  unit0_ok = 1'b0;
                end

                id0_regs_ok = uop_regs_ready(id0_r.uop, int_busy, fp_busy,
                                             mem_live_int_ok, mem_resp_rd, mem_live_fp_ok, mem_resp_rd,
                                             fma_resp_valid, fma_resp_tag[4:0],
                                             mem_spec_int_en, mem_spec_int_rd, mem_spec_fp_en, mem_spec_fp_rd,
                                             mem_spec_waw_ok, mul_spec_en, mul_spec_rd);
                issue0_ok = unit0_ok && id0_regs_ok;
            end
        end
        else begin
            id0_regs_ok = 1'b0;
        end

        // Evaluate slot 1 eligibility in parallel with issue0_ok, then AND at the end.
        if (DUAL_ISSUE && id1_r.valid && !id0_is_sys_or_trap && !id1_is_sys_or_trap &&
                (id0_r.uop.fu != FU_BRANCH)) begin
            if (id0_r.uop.rd_write) begin
                if (id1_r.uop.rs1_used && (id1_r.uop.rs1_is_fp == id0_r.uop.rd_is_fp) && (id1_r.uop.rs1 == id0_r.uop.rd)) raw_waw_0_to_1 = 1'b1;
                if (id1_r.uop.rs2_used && (id1_r.uop.rs2_is_fp == id0_r.uop.rd_is_fp) && (id1_r.uop.rs2 == id0_r.uop.rd)) raw_waw_0_to_1 = 1'b1;
                if (id1_r.uop.rs3_used && id0_r.uop.rd_is_fp && (id1_r.uop.rs3 == id0_r.uop.rd))                          raw_waw_0_to_1 = 1'b1;
                if (id1_r.uop.rd_write && (id1_r.uop.rd_is_fp == id0_r.uop.rd_is_fp) && (id1_r.uop.rd == id0_r.uop.rd))   raw_waw_0_to_1 = 1'b1;
            end

            if (id0_is_mem && id1_is_mem)                                          fu_conflict_0_1 = 1'b1;
            if (id0_r.uop.fu != FU_ALU && id0_r.uop.fu == id1_r.uop.fu)            fu_conflict_0_1 = 1'b1;
            if (id0_reads_fp && id1_reads_fp)                                      fu_conflict_0_1 = 1'b1;
            if ((COMPACT_FPU || SHARED_FPU) && (id0_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV}) &&
                               (id1_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV})) begin
                fu_conflict_0_1 = 1'b1;
            end

            if (id1_is_mem && mem_busy_eff)                     unit1_ok = 1'b0;
            if (id1_r.uop.fu == FU_MUL      && mul_busy_eff)    unit1_ok = 1'b0;
            if (id1_r.uop.fu == FU_DIV      && div_busy_eff)    unit1_ok = 1'b0;
            if (id1_r.uop.fu == FU_FPU_FAST && fpfast_busy_eff) unit1_ok = 1'b0;
            if (COMPACT_FPU || SHARED_FPU) begin
                if ((id1_r.uop.fu inside {FU_FPU_FMA, FU_FPU_CVT, FU_FPU_DIV}) && cfpu_busy_eff) begin
                    unit1_ok = 1'b0;
                end
            end
            else begin
                if (id1_r.uop.fu == FU_FPU_FMA && fma_busy_eff) unit1_ok = 1'b0;
                if (id1_r.uop.fu == FU_FPU_CVT && cvt_busy_eff) unit1_ok = 1'b0;
                if (id1_r.uop.fu == FU_FPU_DIV && ds_busy_eff)  unit1_ok = 1'b0;
            end

            id1_regs_ok    = uop_regs_ready(id1_r.uop, int_busy, fp_busy,
                                            mem_live_int_ok, mem_resp_rd, mem_live_fp_ok, mem_resp_rd,
                                            fma_resp_valid, fma_resp_tag[4:0],
                                            mem_spec_int_en, mem_spec_int_rd, mem_spec_fp_en, mem_spec_fp_rd,
                                            mem_spec_waw_ok, mul_spec_en, mul_spec_rd);
            issue1_self_ok = unit1_ok && !raw_waw_0_to_1 && !fu_conflict_0_1 && id1_regs_ok;
        end
        else begin
            id1_regs_ok = 1'b0;
        end
    end

    assign issue1_ok = issue0_ok && issue1_self_ok;

    // ID buffer refill logic (ZERO dependency on redirect_valid!).
    logic [1:0] id_remain_cnt;
    logic [1:0] id_free_slots;
    logic [1:0] iq_avail_cnt;

    if (DUAL_ISSUE) begin : gen_pop_dual
        assign id_remain_cnt = (id0_r.valid ? (issue0_ok ? 2'd0 : 2'd1) : 2'd0) +
                               (id1_r.valid ? (issue1_ok ? 2'd0 : 2'd1) : 2'd0);
        assign id_free_slots = 2'd2 - id_remain_cnt;
        assign iq_avail_cnt  = iq0_valid ? (iq1_valid ? 2'd2 : 2'd1) : 2'd0;
        assign iq_pop_count  = (iq_avail_cnt < id_free_slots) ? iq_avail_cnt : id_free_slots;
    end
    else begin : gen_pop_single
        assign id_remain_cnt = (id0_r.valid && !issue0_ok) ? 2'd1 : 2'd0;
        assign id_free_slots = 2'd1 - id_remain_cnt;
        assign iq_avail_cnt  = {1'b0, iq0_valid};
        assign iq_pop_count  = (iq0_valid && (id_remain_cnt == 2'd0)) ? 2'd1 : 2'd0;
    end

    // Detect EX async ops that were squashed/trapped before launching so their
    // scoreboard bits (set at IS->EX) are cleared cleanly.
    logic ex0_cancel_async;
    logic ex1_cancel_async;
    assign ex0_cancel_async = ex0_r.valid && !ex0_r.fetch_fault && !ex0_r.uop.illegal &&
                              uop_is_async_rd(ex0_r.uop) &&
                              (mem_fault_trap || replay_nonram_fire || ex0_spec_miss || (mem_in_ex0 && mem_misaligned_ex));
    assign ex1_cancel_async = DUAL_ISSUE && ex1_r.valid && !ex1_r.fetch_fault && !ex1_r.uop.illegal &&
                              uop_is_async_rd(ex1_r.uop) &&
                              (mem_fault_trap || replay_nonram_fire || ex0_traps || ex0_spec_miss ||
                               ex1_spec_miss || ex1_kill_nonram || (mem_in_ex1 && mem_misaligned_ex));

    logic is_issue_commit;
    assign is_issue_commit = !redirect_valid && !ex_nonram_replay_arm && !ex0_sys_pause;

    // Pre-decoded IS-stage flags latched at IS -> EX for zero-decode EX selects.
    logic id0_valid_ok, id1_valid_ok;
    logic id0_is_sync_int, id1_is_sync_int;
    logic id0_rs1_int_mem, id0_rs2_int_mem, id0_rs1_int_mul, id0_rs2_int_mul;
    logic id0_rs1_fp_mem,  id0_rs2_fp_mem,  id0_rs3_fp_mem,  id0_waw_int_mem;
    logic id1_rs1_int_mem, id1_rs2_int_mem, id1_rs1_int_mul, id1_rs2_int_mul;
    logic id1_rs1_fp_mem,  id1_rs2_fp_mem,  id1_rs3_fp_mem,  id1_waw_int_mem;

    assign id0_valid_ok    = !id0_r.fetch_fault && !id0_r.uop.illegal;
    assign id1_valid_ok    = DUAL_ISSUE && !id1_r.fetch_fault && !id1_r.uop.illegal;
    assign id0_is_sync_int = id0_valid_ok && id0_r.uop.rd_write && !id0_r.uop.rd_is_fp && (id0_r.uop.rd != 5'd0) &&
                             ((id0_r.uop.fu inside {FU_ALU, FU_BRANCH}) ||
                              (id0_r.uop.fu == FU_SYS && (id0_r.uop.sys_op inside {
                                  SYS_CSRRW, SYS_CSRRS, SYS_CSRRC, SYS_CSRRWI, SYS_CSRRSI, SYS_CSRRCI})));
    assign id1_is_sync_int = id1_valid_ok && id1_r.uop.rd_write && !id1_r.uop.rd_is_fp && (id1_r.uop.rd != 5'd0) &&
                             (id1_r.uop.fu inside {FU_ALU, FU_BRANCH});

    assign id0_rs1_int_mem = id0_valid_ok && (id0_r.uop.fu != FU_DIV) && !(id0_r.uop.fu == FU_BRANCH && id0_r.uop.br_op == BR_JALR) &&
                             id0_r.uop.rs1_used && !id0_r.uop.rs1_is_fp &&
                             int_busy[id0_r.uop.rs1] && !(mem_live_int_ok && mem_resp_rd == id0_r.uop.rs1) &&
                             mem_spec_int_en && (id0_r.uop.rs1 == mem_spec_int_rd);
    assign id0_rs2_int_mem = id0_valid_ok && (id0_r.uop.fu != FU_DIV) && !(id0_r.uop.fu == FU_BRANCH && id0_r.uop.br_op == BR_JALR) &&
                             id0_r.uop.rs2_used && !id0_r.uop.rs2_is_fp &&
                             int_busy[id0_r.uop.rs2] && !(mem_live_int_ok && mem_resp_rd == id0_r.uop.rs2) &&
                             mem_spec_int_en && (id0_r.uop.rs2 == mem_spec_int_rd);
    assign id0_rs1_int_mul = id0_valid_ok && (id0_r.uop.fu != FU_BRANCH) && !id0_is_mem && id0_r.uop.rs1_used && !id0_r.uop.rs1_is_fp &&
                             int_busy[id0_r.uop.rs1] && !(mem_live_int_ok && mem_resp_rd == id0_r.uop.rs1) &&
                             mul_spec_en && (id0_r.uop.rs1 == mul_spec_rd);
    assign id0_rs2_int_mul = id0_valid_ok && (id0_r.uop.fu != FU_BRANCH) && !id0_is_mem && id0_r.uop.rs2_used && !id0_r.uop.rs2_is_fp &&
                             int_busy[id0_r.uop.rs2] && !(mem_live_int_ok && mem_resp_rd == id0_r.uop.rs2) &&
                             mul_spec_en && (id0_r.uop.rs2 == mul_spec_rd);
    assign id0_rs1_fp_mem  = id0_valid_ok && (id0_r.uop.fu != FU_FPU_FAST) && id0_r.uop.rs1_used && id0_r.uop.rs1_is_fp &&
                             fp_busy[id0_r.uop.rs1] && !(fma_resp_valid && fma_resp_tag[4:0] == id0_r.uop.rs1) &&
                             !(mem_live_fp_ok && mem_resp_rd == id0_r.uop.rs1) &&
                             mem_spec_fp_en && (id0_r.uop.rs1 == mem_spec_fp_rd);
    assign id0_rs2_fp_mem  = id0_valid_ok && (id0_r.uop.fu != FU_FPU_FAST) && id0_r.uop.rs2_used && id0_r.uop.rs2_is_fp &&
                             fp_busy[id0_r.uop.rs2] && !(fma_resp_valid && fma_resp_tag[4:0] == id0_r.uop.rs2) &&
                             !(mem_live_fp_ok && mem_resp_rd == id0_r.uop.rs2) &&
                             mem_spec_fp_en && (id0_r.uop.rs2 == mem_spec_fp_rd);
    assign id0_rs3_fp_mem  = id0_valid_ok && (id0_r.uop.fu != FU_FPU_FAST) && id0_r.uop.rs3_used &&
                             fp_busy[id0_r.uop.rs3] && !(fma_resp_valid && fma_resp_tag[4:0] == id0_r.uop.rs3) &&
                             !(mem_live_fp_ok && mem_resp_rd == id0_r.uop.rs3) &&
                             mem_spec_fp_en && (id0_r.uop.rs3 == mem_spec_fp_rd);
    assign id0_waw_int_mem = id0_valid_ok && (id0_r.uop.fu != FU_DIV) && !(id0_r.uop.fu == FU_BRANCH && id0_r.uop.br_op == BR_JALR) &&
                             mem_spec_waw_ok && mem_spec_int_en &&
                             id0_r.uop.rd_write && !id0_r.uop.rd_is_fp && (id0_r.uop.rd == mem_spec_int_rd) &&
                             int_busy[id0_r.uop.rd] && !(mem_live_int_ok && mem_resp_rd == id0_r.uop.rd);

    assign id1_rs1_int_mem = id1_valid_ok && (id1_r.uop.fu != FU_DIV) && !(id1_r.uop.fu == FU_BRANCH && id1_r.uop.br_op == BR_JALR) &&
                             id1_r.uop.rs1_used && !id1_r.uop.rs1_is_fp &&
                             int_busy[id1_r.uop.rs1] && !(mem_live_int_ok && mem_resp_rd == id1_r.uop.rs1) &&
                             mem_spec_int_en && (id1_r.uop.rs1 == mem_spec_int_rd);
    assign id1_rs2_int_mem = id1_valid_ok && (id1_r.uop.fu != FU_DIV) && !(id1_r.uop.fu == FU_BRANCH && id1_r.uop.br_op == BR_JALR) &&
                             id1_r.uop.rs2_used && !id1_r.uop.rs2_is_fp &&
                             int_busy[id1_r.uop.rs2] && !(mem_live_int_ok && mem_resp_rd == id1_r.uop.rs2) &&
                             mem_spec_int_en && (id1_r.uop.rs2 == mem_spec_int_rd);
    assign id1_rs1_int_mul = id1_valid_ok && (id1_r.uop.fu != FU_BRANCH) && !id1_is_mem && id1_r.uop.rs1_used && !id1_r.uop.rs1_is_fp &&
                             int_busy[id1_r.uop.rs1] && !(mem_live_int_ok && mem_resp_rd == id1_r.uop.rs1) &&
                             mul_spec_en && (id1_r.uop.rs1 == mul_spec_rd);
    assign id1_rs2_int_mul = id1_valid_ok && (id1_r.uop.fu != FU_BRANCH) && !id1_is_mem && id1_r.uop.rs2_used && !id1_r.uop.rs2_is_fp &&
                             int_busy[id1_r.uop.rs2] && !(mem_live_int_ok && mem_resp_rd == id1_r.uop.rs2) &&
                             mul_spec_en && (id1_r.uop.rs2 == mul_spec_rd);
    assign id1_rs1_fp_mem  = id1_valid_ok && (id1_r.uop.fu != FU_FPU_FAST) && id1_r.uop.rs1_used && id1_r.uop.rs1_is_fp &&
                             fp_busy[id1_r.uop.rs1] && !(fma_resp_valid && fma_resp_tag[4:0] == id1_r.uop.rs1) &&
                             !(mem_live_fp_ok && mem_resp_rd == id1_r.uop.rs1) &&
                             mem_spec_fp_en && (id1_r.uop.rs1 == mem_spec_fp_rd);
    assign id1_rs2_fp_mem  = id1_valid_ok && (id1_r.uop.fu != FU_FPU_FAST) && id1_r.uop.rs2_used && id1_r.uop.rs2_is_fp &&
                             fp_busy[id1_r.uop.rs2] && !(fma_resp_valid && fma_resp_tag[4:0] == id1_r.uop.rs2) &&
                             !(mem_live_fp_ok && mem_resp_rd == id1_r.uop.rs2) &&
                             mem_spec_fp_en && (id1_r.uop.rs2 == mem_spec_fp_rd);
    assign id1_rs3_fp_mem  = id1_valid_ok && (id1_r.uop.fu != FU_FPU_FAST) && id1_r.uop.rs3_used &&
                             fp_busy[id1_r.uop.rs3] && !(fma_resp_valid && fma_resp_tag[4:0] == id1_r.uop.rs3) &&
                             !(mem_live_fp_ok && mem_resp_rd == id1_r.uop.rs3) &&
                             mem_spec_fp_en && (id1_r.uop.rs3 == mem_spec_fp_rd);
    assign id1_waw_int_mem = id1_valid_ok && (id1_r.uop.fu != FU_DIV) && !(id1_r.uop.fu == FU_BRANCH && id1_r.uop.br_op == BR_JALR) &&
                             mem_spec_waw_ok && mem_spec_int_en &&
                             id1_r.uop.rd_write && !id1_r.uop.rd_is_fp && (id1_r.uop.rd == mem_spec_int_rd) &&
                             int_busy[id1_r.uop.rd] && !(mem_live_int_ok && mem_resp_rd == id1_r.uop.rd);

    // -------------------------------------------------------------------------
    // Sequential Pipeline & Architectural State Updates
    // -------------------------------------------------------------------------
    assign halted  = halt_latched;
    assign flushed = halt_latched && halt_clean_done &&
                     !cache_bus.instruction_read && !cache_bus.data_read && !cache_bus.data_write &&
                     (coherent.request == coherence_pkg::COHERENT_NONE);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            int_busy                  <= 32'd0;
            fp_busy                   <= 32'd0;
            mul_s1_busy               <= 1'b0;
            cvt_s1_busy               <= 1'b0;
            cvt_s2_busy               <= 1'b0;
            cvt_s3_busy               <= 1'b0;
            redirect_valid_r          <= 1'b0;
            redirect_pc_r             <= 32'd0;
            bp_update_valid_r         <= 1'b0;
            bp_update_pc_r            <= 32'd0;
            bp_update_taken_r         <= 1'b0;
            bp_update_target_r        <= 32'd0;
            bp_update_is_cond_r       <= 1'b0;
            bp_update_is_call_r       <= 1'b0;
            bp_update_is_ret_r        <= 1'b0;
            bp_update_ghr_r           <= 12'd0;
            id0_r                     <= '0;
            id1_r                     <= '0;
            id0_sets_int_busy_r       <= 1'b0;
            id0_sets_fp_busy_r        <= 1'b0;
            id1_sets_int_busy_r       <= 1'b0;
            id1_sets_fp_busy_r        <= 1'b0;
            ex0_r                     <= '0;
            ex1_r                     <= '0;
            ex0_is_alu_r              <= 1'b0;
            ex1_is_alu_r              <= 1'b0;
            ex0_is_mem_r              <= 1'b0;
            ex1_is_mem_r              <= 1'b0;
            ex0_is_br_r               <= 1'b0;
            ex1_is_br_r               <= 1'b0;
            ex0_is_fpfast_r           <= 1'b0;
            ex1_is_fpfast_r           <= 1'b0;
            ex0_is_sync_int_r         <= 1'b0;
            ex1_is_sync_int_r         <= 1'b0;
            ex0_rs1_from_mem_r        <= 1'b0;
            ex0_rs2_from_mem_r        <= 1'b0;
            ex0_rs1_from_mul_r        <= 1'b0;
            ex0_rs2_from_mul_r        <= 1'b0;
            ex0_uses_mem_spec_r       <= 1'b0;
            ex0_waw_mem_r             <= 1'b0;
            ex0_waw_async_r           <= 1'b0;
            ex1_rs1_from_mem_r        <= 1'b0;
            ex1_rs2_from_mem_r        <= 1'b0;
            ex1_rs1_from_mul_r        <= 1'b0;
            ex1_rs2_from_mul_r        <= 1'b0;
            ex1_uses_mem_spec_r       <= 1'b0;
            ex1_waw_mem_r             <= 1'b0;
            ex1_waw_async_r           <= 1'b0;
            ex_mem_base_from_mem_r    <= 1'b0;
            ex_fp_rs1_from_mem_r      <= 1'b0;
            ex_fp_rs2_from_mem_r      <= 1'b0;
            ex_fp_rs3_from_mem_r      <= 1'b0;
            ex_mem_base_r             <= 32'd0;
            ex_mem_imm_r              <= 32'd0;
            ex_br_target_imm_r        <= 32'd0;
            ex_br_link_pc_r           <= 32'd0;
            ex_br_jalr_base_r         <= 32'd0;
            ex_br_jalr_imm_r          <= 32'd0;
            ex_br_pred_target_r       <= 32'd0;
            ex_br_imm_mismatch_r      <= 1'b0;
            ex_fp_rs1_r               <= 64'd0;
            ex_fp_rs2_r               <= 64'd0;
            ex_fp_rs3_r               <= 64'd0;
            mem_pend_valid            <= 1'b0;
            mem_pend                  <= '0;
            mem_skid_mem[0]           <= '0;
            mem_skid_mem[1]           <= '0;
            mem_skid_head             <= 1'b0;
            mem_skid_tail             <= 1'b0;
            mem_skid_count            <= 2'd0;
            for (int i = 0; i < 4; i++) begin
                mem_wb_q[i] <= '0;
            end
            mem_wb_q_head             <= 2'd0;
            mem_wb_q_tail             <= 2'd0;
            mem_wb_q_count            <= 3'd0;
            mem_wb_q_nonempty_r       <= 1'b0;
            mem_resp_valid            <= 1'b0;
            mem_resp_fault            <= 1'b0;
            mem_resp_misaligned       <= 1'b0;
            mem_resp_write            <= 1'b0;
            mem_resp_atomic           <= 1'b0;
            mem_resp_nonram_or_atomic <= 1'b0;
            mem_resp_amo_op           <= AMO_LR;
            mem_resp_addr             <= 32'd0;
            mem_resp_pc               <= 32'd0;
            mem_resp_rd_write         <= 1'b0;
            mem_resp_rd_is_fp         <= 1'b0;
            mem_resp_rd               <= 5'd0;
            mem_resp_fp_double        <= 1'b0;
            mem_resp_rdata            <= 64'd0;
            fp_hold_cvt_v             <= 1'b0;
            fp_hold_cvt_rd            <= 5'd0;
            fp_hold_cvt_data          <= 64'd0;
            fp_hold_ds_v              <= 1'b0;
            fp_hold_ds_rd             <= 5'd0;
            fp_hold_ds_data           <= 64'd0;
            fp_hold_fast_v            <= 1'b0;
            fp_hold_fast_rd           <= 5'd0;
            fp_hold_fast_data         <= 64'd0;
            int_hold_mul_v            <= 1'b0;
            int_hold_mul_rd           <= 5'd0;
            int_hold_mul_data         <= 32'd0;
            int_hold_div_v            <= 1'b0;
            int_hold_div_rd           <= 5'd0;
            int_hold_div_data         <= 32'd0;
            int_hold_cvt_v            <= 1'b0;
            int_hold_cvt_rd           <= 5'd0;
            int_hold_cvt_data         <= 32'd0;
            int_hold_fast_v           <= 1'b0;
            int_hold_fast_rd          <= 5'd0;
            int_hold_fast_data        <= 32'd0;
            wfi_sleep                 <= 1'b0;
            wfi_resume_pc_r           <= 32'd0;
            halt_latched              <= 1'b0;
            halt_clean_done           <= 1'b0;
            fence_i_active            <= 1'b0;
            fence_i_dclean_done       <= 1'b0;
            fence_i_iinv_done         <= 1'b0;
            fence_i_next_pc           <= 32'd0;
            replay_nonram_valid       <= 1'b0;
            replay_nonram_pc          <= 32'd0;
        end
        else begin
            mul_s1_busy         <= mul_fire;
            cvt_s1_busy         <= cvt_fire_mon;
            cvt_s2_busy         <= cvt_s1_busy;
            cvt_s3_busy         <= cvt_s2_busy;
            redirect_valid_r    <= redirect_valid;
            redirect_pc_r       <= redirect_pc;
            bp_update_valid_r   <= bp_update_valid;
            bp_update_pc_r      <= bp_update_pc;
            bp_update_taken_r   <= bp_update_taken;
            bp_update_target_r  <= bp_update_target;
            bp_update_is_cond_r <= bp_update_is_cond;
            bp_update_is_call_r <= bp_update_is_call;
            bp_update_is_ret_r  <= bp_update_is_ret;
            bp_update_ghr_r     <= bp_update_ghr;

            if (trap_enter || replay_nonram_fire) begin
                replay_nonram_valid <= 1'b0;
            end
            else if (ex_nonram_replay_arm) begin
                replay_nonram_valid <= 1'b1;
                replay_nonram_pc    <= ex1_kill_nonram ? ex1_r.pc : id0_r.pc;
            end

            // -----------------------------------------------------------------
            // 1. Scoreboard Clears & WB Holding Registers
            // -----------------------------------------------------------------
            if (async_int_we && async_int_rd != 5'd0 &&
                    !(ex0_waw_mem_r && ex0_r.valid && uop_is_async_rd(ex0_r.uop) && !ex0_cancel_async && async_int_rd == ex0_r.uop.rd) &&
                    !(DUAL_ISSUE && ex1_waw_mem_r && ex1_r.valid && uop_is_async_rd(ex1_r.uop) && !ex1_cancel_async && async_int_rd == ex1_r.uop.rd)) begin
                int_busy[async_int_rd] <= 1'b0;
            end

            if (fp_rf_we) begin
                fp_busy[fp_rf_waddr] <= 1'b0;
            end

            // Async Int WB holding registers (independent clear + reload so back-to-back
            // pipelined responses never drop when a hold drains on the same edge).
            if (take_int_mul_hold) begin
                int_hold_mul_v <= 1'b0;
            end
            if (mul_resp_valid && mul_resp_tag[4:0] != 5'd0 && !take_int_mul_live) begin
                int_hold_mul_v    <= 1'b1;
                int_hold_mul_rd   <= mul_resp_tag[4:0];
                int_hold_mul_data <= mul_resp_data;
            end
            // Unified 4-entry memory WB holding FIFO (popped by int/fp hold take, pushed on contention).
            begin
                logic       mem_wb_q_pop;
                logic       mem_wb_q_push;
                logic [2:0] mem_wb_q_count_next;
                mem_wb_ent_t mem_wb_q_din;

                mem_wb_q_pop  = take_int_mem_hold || take_fp_mem_hold;
                mem_wb_q_push = (mem_wb_int_cand && !take_int_mem_live) ||
                                (mem_wb_fp_cand  && !take_fp_mem_live);
                mem_wb_q_din  = '{
                    is_fp: mem_wb_fp_cand,
                    rd:    mem_resp_rd,
                    data:  mem_wb_fp_cand ? mem_wb_fp_val : {32'd0, mem_wb_int_val}
                };
                mem_wb_q_count_next = mem_wb_q_count + {2'b00, mem_wb_q_push} - {2'b00, mem_wb_q_pop};

                if (mem_wb_q_push) begin
                    mem_wb_q[mem_wb_q_tail] <= mem_wb_q_din;
                    mem_wb_q_tail           <= mem_wb_q_tail + 2'd1;
                end
                if (mem_wb_q_pop) begin
                    mem_wb_q_head <= mem_wb_q_head + 2'd1;
                end
                mem_wb_q_count      <= mem_wb_q_count_next;
                mem_wb_q_nonempty_r <= (mem_wb_q_count_next != 3'd0);
            end

            if (take_int_div_hold) begin
                int_hold_div_v <= 1'b0;
            end
            if (div_resp_valid && div_resp_tag[4:0] != 5'd0 && !take_int_div_live) begin
                int_hold_div_v    <= 1'b1;
                int_hold_div_rd   <= div_resp_tag[4:0];
                int_hold_div_data <= div_resp_data;
            end

            if (take_int_cvt_hold) begin
                int_hold_cvt_v <= 1'b0;
            end
            if (cvt_wb_int_cand && !take_int_cvt_live) begin
                int_hold_cvt_v    <= 1'b1;
                int_hold_cvt_rd   <= cvt_resp_tag[4:0];
                int_hold_cvt_data <= cvt_resp_int_data;
            end

            if (take_fp_cvt_hold) begin
                fp_hold_cvt_v <= 1'b0;
            end
            if (cvt_wb_fp_cand && !take_fp_cvt_live) begin
                fp_hold_cvt_v    <= 1'b1;
                fp_hold_cvt_rd   <= cvt_resp_tag[4:0];
                fp_hold_cvt_data <= cvt_resp_fp_data;
            end

            if (take_fp_ds_hold) begin
                fp_hold_ds_v <= 1'b0;
            end
            if (ds_resp_valid && !take_fp_ds_live) begin
                fp_hold_ds_v    <= 1'b1;
                fp_hold_ds_rd   <= ds_resp_tag[4:0];
                fp_hold_ds_data <= ds_resp_data;
            end

            // FPU_FAST FP-dest and Int-dest both register into 1-cycle holding FFs.
            if (take_fp_fast_hold) begin
                fp_hold_fast_v <= 1'b0;
            end
            if (fpfast_wb_fp_en) begin
                fp_hold_fast_v    <= 1'b1;
                fp_hold_fast_rd   <= fpfast_wb_fp_rd;
                fp_hold_fast_data <= fpfast_wb_fp_data;
            end

            if (take_int_fast_hold) begin
                int_hold_fast_v <= 1'b0;
            end
            if (fpfast_wb_int_en) begin
                int_hold_fast_v    <= 1'b1;
                int_hold_fast_rd   <= fpfast_wb_int_rd;
                int_hold_fast_data <= fpfast_wb_int_data;
            end

            // Clear scoreboard on faulting memory response or squashed/trapped EX async op.
            if (mem_fault_trap && mem_resp_rd_write) begin
                if (mem_resp_rd_is_fp) begin
                    fp_busy[mem_resp_rd] <= 1'b0;
                end
                else begin
                    int_busy[mem_resp_rd] <= 1'b0;
                end
            end
            if (ex0_cancel_async && !ex0_waw_mem_r) begin
                if (ex0_r.uop.rd_is_fp) begin
                    fp_busy[ex0_r.uop.rd] <= 1'b0;
                end
                else begin
                    int_busy[ex0_r.uop.rd] <= 1'b0;
                end
            end
            if (ex1_cancel_async && !ex1_waw_mem_r) begin
                if (ex1_r.uop.rd_is_fp) begin
                    fp_busy[ex1_r.uop.rd] <= 1'b0;
                end
                else begin
                    int_busy[ex1_r.uop.rd] <= 1'b0;
                end
            end

            // Set scoreboard bits at IS -> EX for newly issued async operations.
            if (is_issue_commit) begin
                if (issue0_ok && id0_sets_fp_busy_r) begin
                    fp_busy[id0_r.uop.rd] <= 1'b1;
                end
                if (issue0_ok && id0_sets_int_busy_r) begin
                    int_busy[id0_r.uop.rd] <= 1'b1;
                end
                if (DUAL_ISSUE && issue1_ok && id1_sets_fp_busy_r) begin
                    fp_busy[id1_r.uop.rd] <= 1'b1;
                end
                if (DUAL_ISSUE && issue1_ok && id1_sets_int_busy_r) begin
                    int_busy[id1_r.uop.rd] <= 1'b1;
                end
            end
            int_busy[0] <= 1'b0;

            // -----------------------------------------------------------------
            // 2. Pipelined Pending Memory + 2-Entry Skid -> Registered Response
            // -----------------------------------------------------------------
            mem_resp_valid <= 1'b0;
            begin
                mem_meta_t ex_meta;
                ex_meta = '{
                    write:            mem_is_write,
                    atomic:           mem_is_atomic,
                    nonram_or_atomic: !mem_in_ram_ex || mem_is_atomic,
                    amo_op:           mem_pkt.uop.amo_op,
                    addr:             mem_eff_addr,
                    pc:               mem_pkt.pc,
                    rd_write:         mem_pkt.uop.rd_write,
                    rd_is_fp:         mem_pkt.uop.rd_is_fp,
                    rd:               mem_pkt.uop.rd,
                    fp_double:        mem_pkt.uop.fp_double
                };

                if (mem_pend_valid && dc_resp_valid) begin
                    mem_resp_valid            <= 1'b1;
                    mem_resp_fault            <= dc_resp_fault;
                    mem_resp_misaligned       <= dc_resp_misaligned;
                    mem_resp_write            <= mem_pend.write;
                    mem_resp_atomic           <= mem_pend.atomic;
                    mem_resp_nonram_or_atomic <= mem_pend.nonram_or_atomic;
                    mem_resp_amo_op           <= mem_pend.amo_op;
                    mem_resp_addr             <= mem_pend.addr;
                    mem_resp_pc               <= mem_pend.pc;
                    mem_resp_rd_write         <= mem_pend.rd_write;
                    mem_resp_rd_is_fp         <= mem_pend.rd_is_fp;
                    mem_resp_rd               <= mem_pend.rd;
                    mem_resp_fp_double        <= mem_pend.fp_double;
                    mem_resp_rdata            <= (mem_pend.rd_is_fp && !mem_pend.fp_double)
                                               ? box_sp(dc_resp_rdata[31:0]) : dc_resp_rdata;

                    if (dc_resp_fault || dc_resp_misaligned) begin
                        // Faulting memory op flushes any younger skid entries.
                        mem_pend_valid <= 1'b0;
                        mem_skid_head  <= 1'b0;
                        mem_skid_tail  <= 1'b0;
                        mem_skid_count <= 2'd0;
                    end
                    else if (mem_skid_count != 2'd0) begin
                        mem_pend_valid <= 1'b1;
                        mem_pend       <= mem_skid_mem[mem_skid_head];
                        mem_skid_head  <= ~mem_skid_head;
                        if (mem_ex_launch) begin
                            mem_skid_mem[mem_skid_tail] <= ex_meta;
                            mem_skid_tail               <= ~mem_skid_tail;
                        end
                        else begin
                            mem_skid_count <= mem_skid_count - 2'd1;
                        end
                    end
                    else if (mem_ex_launch) begin
                        mem_pend_valid <= 1'b1;
                        mem_pend       <= ex_meta;
                    end
                    else begin
                        mem_pend_valid <= 1'b0;
                    end
                end
                else if (!mem_pend_valid) begin
                    if (mem_skid_count != 2'd0) begin
                        mem_pend_valid <= 1'b1;
                        mem_pend       <= mem_skid_mem[mem_skid_head];
                        mem_skid_head  <= ~mem_skid_head;
                        if (mem_ex_launch) begin
                            mem_skid_mem[mem_skid_tail] <= ex_meta;
                            mem_skid_tail               <= ~mem_skid_tail;
                        end
                        else begin
                            mem_skid_count <= mem_skid_count - 2'd1;
                        end
                    end
                    else if (mem_ex_launch) begin
                        mem_pend_valid <= 1'b1;
                        mem_pend       <= ex_meta;
                    end
                end
                else if (mem_ex_launch) begin
                    // Active op still in progress (miss/RAW/non-RAM): push EX op into skid FIFO.
                    mem_skid_mem[mem_skid_tail] <= ex_meta;
                    mem_skid_tail               <= ~mem_skid_tail;
                    mem_skid_count              <= mem_skid_count + 2'd1;
                end

                // Clear flushed skid scoreboards using pure-FF dc_resp_fault/misaligned
                // (severs tag_ram_0 -> dc_resp_valid -> int_busy across all 8 tiles!).
                if (mem_pend_valid && (dc_resp_fault || dc_resp_misaligned)) begin
                    if (mem_skid_count >= 2'd1 && mem_skid_mem[mem_skid_head].rd_write) begin
                        if (mem_skid_mem[mem_skid_head].rd_is_fp) begin
                            fp_busy[mem_skid_mem[mem_skid_head].rd] <= 1'b0;
                        end
                        else begin
                            int_busy[mem_skid_mem[mem_skid_head].rd] <= 1'b0;
                        end
                    end
                    if (mem_skid_count == 2'd2 && mem_skid_mem[~mem_skid_head].rd_write) begin
                        if (mem_skid_mem[~mem_skid_head].rd_is_fp) begin
                            fp_busy[mem_skid_mem[~mem_skid_head].rd] <= 1'b0;
                        end
                        else begin
                            int_busy[mem_skid_mem[~mem_skid_head].rd] <= 1'b0;
                        end
                    end
                end
            end

            // -----------------------------------------------------------------
            // 3. FENCE.I/IO, WFI and Simulation Halt State Machines
            // -----------------------------------------------------------------
            if (halt_latched) begin
                if (dc_clean_done) begin
                    halt_clean_done <= 1'b1;
                end
            end
            else if (fence_i_active) begin
                if (!fence_i_dclean_done && dc_clean_done) begin
                    fence_i_dclean_done <= 1'b1;
                end
                if (fence_i_dclean_done && icache_inv_done) begin
                    fence_i_iinv_done <= 1'b1;
                end
                if (fence_i_finish) begin
                    fence_i_active      <= 1'b0;
                    fence_i_dclean_done <= 1'b0;
                    fence_i_iinv_done   <= 1'b0;
                end
            end
            else if (wfi_sleep) begin
                if (trap_enter || wfi_wake) begin
                    wfi_sleep <= 1'b0;
                end
            end
            else if (ex0_commit && ex0_sys) begin
                if (ex0_r.uop.sys_op == SYS_FENCE_I) begin
                    fence_i_active      <= 1'b1;
                    fence_i_dclean_done <= 1'b0;
                    fence_i_iinv_done   <= 1'b0;
                    fence_i_next_pc     <= ex0_r.pc + (ex0_r.uop.is_compressed ? 32'd2 : 32'd4);
                end
                else if (ex0_r.uop.sys_op == SYS_FENCE_IO) begin
                    fence_i_active      <= 1'b1;
                    fence_i_dclean_done <= 1'b0;
                    fence_i_iinv_done   <= 1'b1;
                    fence_i_next_pc     <= ex0_r.pc + (ex0_r.uop.is_compressed ? 32'd2 : 32'd4);
                end
                else if (ex0_r.uop.sys_op == SYS_WFI) begin
                    if (finish_on_wfi_en && mie_is_zero) begin
                        halt_latched    <= 1'b1;
                        halt_clean_done <= 1'b0;
                    end
                    else if (!wfi_wake) begin
                        wfi_sleep       <= 1'b1;
                        wfi_resume_pc_r <= ex0_r.pc + (ex0_r.uop.is_compressed ? 32'd2 : 32'd4);
                    end
                end
            end

            // -----------------------------------------------------------------
            // 4. IQ -> ID Buffer Update
            // Keep redirect_valid, iq0_valid, iq1_valid, and iq_pop_count off
            // wide id0_r/id1_r data FFs; only the 1-bit .valid FFs depend on them.
            // -----------------------------------------------------------------
            if (DUAL_ISSUE) begin
                logic id_flush;
                logic id_load_both;
                logic id_shift_1;
                logic id_fill_1;

                id_flush     = redirect_valid || redirect_valid_r || ex_nonram_replay_arm;
                id_load_both = !id0_r.valid || (issue0_ok && (!id1_r.valid || issue1_ok));
                id_shift_1   =  id0_r.valid && issue0_ok && id1_r.valid && !issue1_ok;
                id_fill_1    =  id0_r.valid && !issue0_ok && !id1_r.valid;

                if (id_load_both) begin
                    id0_r.fetch_fault   <= iq0_pkt.fetch_fault;
                    id0_r.fault_addr    <= iq0_pkt.fault_addr;
                    id0_r.pc            <= iq0_pkt.pc;
                    id0_r.pred_taken    <= iq0_pkt.pred_taken;
                    id0_r.pred_target   <= iq0_pkt.pred_target;
                    id0_r.ghr           <= iq0_pkt.ghr;
                    id0_r.uop           <= iq0_pkt.uop;
                    id0_sets_int_busy_r <= !iq0_pkt.fetch_fault && !iq0_pkt.uop.illegal &&
                                           uop_is_async_rd(iq0_pkt.uop) && !iq0_pkt.uop.rd_is_fp;
                    id0_sets_fp_busy_r  <= !iq0_pkt.fetch_fault && !iq0_pkt.uop.illegal &&
                                           iq0_pkt.uop.rd_write && iq0_pkt.uop.rd_is_fp;

                    id1_r.fetch_fault   <= iq1_pkt.fetch_fault;
                    id1_r.fault_addr    <= iq1_pkt.fault_addr;
                    id1_r.pc            <= iq1_pkt.pc;
                    id1_r.pred_taken    <= iq1_pkt.pred_taken;
                    id1_r.pred_target   <= iq1_pkt.pred_target;
                    id1_r.ghr           <= iq1_pkt.ghr;
                    id1_r.uop           <= iq1_pkt.uop;
                    id1_sets_int_busy_r <= !iq1_pkt.fetch_fault && !iq1_pkt.uop.illegal &&
                                           uop_is_async_rd(iq1_pkt.uop) && !iq1_pkt.uop.rd_is_fp;
                    id1_sets_fp_busy_r  <= !iq1_pkt.fetch_fault && !iq1_pkt.uop.illegal &&
                                           iq1_pkt.uop.rd_write && iq1_pkt.uop.rd_is_fp;
                end
                else if (id_shift_1) begin
                    id0_r.fetch_fault   <= id1_r.fetch_fault;
                    id0_r.fault_addr    <= id1_r.fault_addr;
                    id0_r.pc            <= id1_r.pc;
                    id0_r.pred_taken    <= id1_r.pred_taken;
                    id0_r.pred_target   <= id1_r.pred_target;
                    id0_r.ghr           <= id1_r.ghr;
                    id0_r.uop           <= id1_r.uop;
                    id0_sets_int_busy_r <= id1_sets_int_busy_r;
                    id0_sets_fp_busy_r  <= id1_sets_fp_busy_r;

                    id1_r.fetch_fault   <= iq0_pkt.fetch_fault;
                    id1_r.fault_addr    <= iq0_pkt.fault_addr;
                    id1_r.pc            <= iq0_pkt.pc;
                    id1_r.pred_taken    <= iq0_pkt.pred_taken;
                    id1_r.pred_target   <= iq0_pkt.pred_target;
                    id1_r.ghr           <= iq0_pkt.ghr;
                    id1_r.uop           <= iq0_pkt.uop;
                    id1_sets_int_busy_r <= !iq0_pkt.fetch_fault && !iq0_pkt.uop.illegal &&
                                           uop_is_async_rd(iq0_pkt.uop) && !iq0_pkt.uop.rd_is_fp;
                    id1_sets_fp_busy_r  <= !iq0_pkt.fetch_fault && !iq0_pkt.uop.illegal &&
                                           iq0_pkt.uop.rd_write && iq0_pkt.uop.rd_is_fp;
                end
                else if (id_fill_1) begin
                    id1_r.fetch_fault   <= iq0_pkt.fetch_fault;
                    id1_r.fault_addr    <= iq0_pkt.fault_addr;
                    id1_r.pc            <= iq0_pkt.pc;
                    id1_r.pred_taken    <= iq0_pkt.pred_taken;
                    id1_r.pred_target   <= iq0_pkt.pred_target;
                    id1_r.ghr           <= iq0_pkt.ghr;
                    id1_r.uop           <= iq0_pkt.uop;
                    id1_sets_int_busy_r <= !iq0_pkt.fetch_fault && !iq0_pkt.uop.illegal &&
                                           uop_is_async_rd(iq0_pkt.uop) && !iq0_pkt.uop.rd_is_fp;
                    id1_sets_fp_busy_r  <= !iq0_pkt.fetch_fault && !iq0_pkt.uop.illegal &&
                                           iq0_pkt.uop.rd_write && iq0_pkt.uop.rd_is_fp;
                end

                if (id_flush) begin
                    id0_r.valid <= 1'b0;
                    id1_r.valid <= 1'b0;
                end
                else if (id_load_both) begin
                    id0_r.valid <= iq0_valid;
                    id1_r.valid <= iq0_valid && iq1_valid;
                end
                else if (id_shift_1 || id_fill_1) begin
                    id0_r.valid <= 1'b1;
                    id1_r.valid <= iq0_valid;
                end
            end
            else begin
                if (!id0_r.valid || issue0_ok) begin
                    id0_r.fetch_fault   <= iq0_pkt.fetch_fault;
                    id0_r.fault_addr    <= iq0_pkt.fault_addr;
                    id0_r.pc            <= iq0_pkt.pc;
                    id0_r.pred_taken    <= iq0_pkt.pred_taken;
                    id0_r.pred_target   <= iq0_pkt.pred_target;
                    id0_r.ghr           <= iq0_pkt.ghr;
                    id0_r.uop           <= iq0_pkt.uop;
                    id0_sets_int_busy_r <= !iq0_pkt.fetch_fault && !iq0_pkt.uop.illegal &&
                                           uop_is_async_rd(iq0_pkt.uop) && !iq0_pkt.uop.rd_is_fp;
                    id0_sets_fp_busy_r  <= !iq0_pkt.fetch_fault && !iq0_pkt.uop.illegal &&
                                           iq0_pkt.uop.rd_write && iq0_pkt.uop.rd_is_fp;
                end
                if (redirect_valid || redirect_valid_r || ex_nonram_replay_arm) begin
                    id0_r.valid <= 1'b0;
                end
                else if (!id0_r.valid || issue0_ok) begin
                    id0_r.valid <= iq0_valid;
                end
                id1_r.valid <= 1'b0;
            end

            // -----------------------------------------------------------------
            // 5. IS -> EX Pipeline Registers
            // Keep redirect_valid (!is_issue_commit) off wide data-FF CEs; only
            // the 1-bit valid/control FFs are gated by is_issue_commit.
            // -----------------------------------------------------------------
            if (issue0_ok) begin
                logic [31:0] id0_base_rs1;
                logic [31:0] id0_base_rs2;
                id0_base_rs1 = id0_r.uop.op1_is_pc ? id0_r.pc
                             : ((id0_r.uop.op1_is_zero || (id0_r.uop.rs1 == 5'd0)) ? 32'd0 : id0_rf_rs1);
                id0_base_rs2 = id0_r.uop.uses_imm ? id0_r.uop.imm
                             : ((id0_r.uop.rs2 == 5'd0) ? 32'd0 : id0_rf_rs2);
                ex0_r.fetch_fault <= id0_r.fetch_fault;
                ex0_r.fault_addr  <= id0_r.fault_addr;
                ex0_r.pc          <= id0_r.pc;
                ex0_r.pred_taken  <= id0_r.pred_taken;
                ex0_r.pred_target <= id0_r.pred_target;
                ex0_r.ghr         <= id0_r.ghr;
                ex0_r.uop         <= id0_r.uop;
                ex0_r.int_rs1     <= fwd_int_val(id0_r.uop.rs1_used ? id0_r.uop.rs1 : 5'd0, id0_base_rs1);
                ex0_r.int_rs2     <= fwd_int_val(id0_r.uop.rs2_used ? id0_r.uop.rs2 : 5'd0, id0_base_rs2);
            end

            if (DUAL_ISSUE && issue1_ok) begin
                logic [31:0] id1_base_rs1;
                logic [31:0] id1_base_rs2;
                id1_base_rs1 = id1_r.uop.op1_is_pc ? id1_r.pc
                             : ((id1_r.uop.op1_is_zero || (id1_r.uop.rs1 == 5'd0)) ? 32'd0 : id1_rf_rs1);
                id1_base_rs2 = id1_r.uop.uses_imm ? id1_r.uop.imm
                             : ((id1_r.uop.rs2 == 5'd0) ? 32'd0 : id1_rf_rs2);
                ex1_r.fetch_fault <= id1_r.fetch_fault;
                ex1_r.fault_addr  <= id1_r.fault_addr;
                ex1_r.pc          <= id1_r.pc;
                ex1_r.pred_taken  <= id1_r.pred_taken;
                ex1_r.pred_target <= id1_r.pred_target;
                ex1_r.ghr         <= id1_r.ghr;
                ex1_r.uop         <= id1_r.uop;
                ex1_r.int_rs1     <= fwd_int_val(id1_r.uop.rs1_used ? id1_r.uop.rs1 : 5'd0, id1_base_rs1);
                ex1_r.int_rs2     <= fwd_int_val(id1_r.uop.rs2_used ? id1_r.uop.rs2 : 5'd0, id1_base_rs2);
            end

            begin
                logic        mem_from_id1;
                logic [4:0]  mem_base_reg;
                logic [31:0] mem_base_rf;
                mem_from_id1  = DUAL_ISSUE && !id0_is_mem && id1_is_mem;
                mem_base_reg  = mem_from_id1 ? id1_r.uop.rs1 : id0_r.uop.rs1;
                mem_base_rf   = (mem_base_reg == 5'd0) ? 32'd0
                              : (mem_from_id1 ? id1_rf_rs1 : id0_rf_rs1);
                ex_mem_base_r <= fwd_int_val(mem_base_reg, mem_base_rf);
                ex_mem_imm_r  <= mem_from_id1
                               ? ((id1_r.uop.fu == FU_ATOMIC) ? 32'd0 : id1_r.uop.imm)
                               : ((id0_r.uop.fu == FU_ATOMIC) ? 32'd0 : id0_r.uop.imm);
            end

            begin
                logic        br_from_id1;
                logic [31:0] id_br_t;
                logic [31:0] id_br_pred;
                logic [4:0]  br_rs1_reg;
                logic [31:0] br_rs1_rf;
                br_from_id1          = DUAL_ISSUE && (id0_r.uop.fu != FU_BRANCH) && (id1_r.uop.fu == FU_BRANCH);
                id_br_t              = br_from_id1 ? (id1_r.pc + id1_r.uop.imm) : (id0_r.pc + id0_r.uop.imm);
                id_br_pred           = br_from_id1 ? id1_r.pred_target : id0_r.pred_target;
                br_rs1_reg           = br_from_id1 ? id1_r.uop.rs1 : id0_r.uop.rs1;
                br_rs1_rf            = (br_rs1_reg == 5'd0) ? 32'd0
                                     : (br_from_id1 ? id1_rf_rs1 : id0_rf_rs1);
                ex_br_target_imm_r   <= id_br_t;
                ex_br_imm_mismatch_r <= (id_br_t != id_br_pred);
                ex_br_link_pc_r      <= br_from_id1
                                      ? (id1_r.pc + (id1_r.uop.is_compressed ? 32'd2 : 32'd4))
                                      : (id0_r.pc + (id0_r.uop.is_compressed ? 32'd2 : 32'd4));
                ex_br_jalr_base_r    <= fwd_int_val(br_rs1_reg, br_rs1_rf);
                ex_br_jalr_imm_r     <= br_from_id1 ? id1_r.uop.imm : id0_r.uop.imm;
                ex_br_pred_target_r  <= id_br_pred;
            end

            ex_fp_rs1_r <= fp_rdata1;
            ex_fp_rs2_r <= fp_rdata2;
            ex_fp_rs3_r <= fp_rdata3;

            // Keep redirect_valid (!is_issue_commit) off operand-bypass select FFs;
            // they are read only when ex0_r.valid/ex1_r.valid/ex*_is_*_r are set.
            ex0_is_alu_r           <= id0_valid_ok && (id0_r.uop.fu == FU_ALU);
            ex0_rs1_from_mem_r     <= id0_rs1_int_mem;
            ex0_rs2_from_mem_r     <= id0_rs2_int_mem;
            ex0_rs1_from_mul_r     <= id0_rs1_int_mul;
            ex0_rs2_from_mul_r     <= id0_rs2_int_mul;
            ex1_is_alu_r           <= DUAL_ISSUE && id1_valid_ok && (id1_r.uop.fu == FU_ALU);
            ex1_rs1_from_mem_r     <= DUAL_ISSUE && id1_rs1_int_mem;
            ex1_rs2_from_mem_r     <= DUAL_ISSUE && id1_rs2_int_mem;
            ex1_rs1_from_mul_r     <= DUAL_ISSUE && id1_rs1_int_mul;
            ex1_rs2_from_mul_r     <= DUAL_ISSUE && id1_rs2_int_mul;
            ex_mem_base_from_mem_r <= (DUAL_ISSUE && !id0_is_mem && id1_is_mem) ? id1_rs1_int_mem : id0_rs1_int_mem;
            ex_fp_rs1_from_mem_r   <= (DUAL_ISSUE && !id0_reads_fp) ? id1_rs1_fp_mem : id0_rs1_fp_mem;
            ex_fp_rs2_from_mem_r   <= (DUAL_ISSUE && !id0_reads_fp) ? id1_rs2_fp_mem : id0_rs2_fp_mem;
            ex_fp_rs3_from_mem_r   <= (DUAL_ISSUE && !id0_reads_fp) ? id1_rs3_fp_mem : id0_rs3_fp_mem;

            if (!is_issue_commit) begin
                ex0_r.valid         <= 1'b0;
                ex1_r.valid         <= 1'b0;
                ex0_is_mem_r        <= 1'b0;
                ex1_is_mem_r        <= 1'b0;
                ex0_is_br_r         <= 1'b0;
                ex1_is_br_r         <= 1'b0;
                ex0_is_fpfast_r     <= 1'b0;
                ex1_is_fpfast_r     <= 1'b0;
                ex0_is_sync_int_r   <= 1'b0;
                ex1_is_sync_int_r   <= 1'b0;
                ex0_uses_mem_spec_r <= 1'b0;
                ex0_waw_mem_r       <= 1'b0;
                ex0_waw_async_r     <= 1'b0;
                ex1_uses_mem_spec_r <= 1'b0;
                ex1_waw_mem_r       <= 1'b0;
                ex1_waw_async_r     <= 1'b0;
            end
            else begin
                if (issue0_ok) begin
                    ex0_r.valid         <= 1'b1;
                    ex0_is_mem_r        <= id0_is_mem && id0_valid_ok;
                    ex0_is_br_r         <= id0_valid_ok && (id0_r.uop.fu == FU_BRANCH);
                    ex0_is_fpfast_r     <= id0_valid_ok && (id0_r.uop.fu == FU_FPU_FAST);
                    ex0_is_sync_int_r   <= id0_is_sync_int;
                    ex0_uses_mem_spec_r <= id0_rs1_int_mem || id0_rs2_int_mem ||
                                           id0_rs1_fp_mem  || id0_rs2_fp_mem  || id0_rs3_fp_mem || id0_waw_int_mem;
                    ex0_waw_mem_r       <= id0_waw_int_mem;
                    ex0_waw_async_r     <= id0_waw_int_mem && uop_is_async_rd(id0_r.uop);
                end
                else begin
                    ex0_r.valid         <= 1'b0;
                    ex0_is_mem_r        <= 1'b0;
                    ex0_is_br_r         <= 1'b0;
                    ex0_is_fpfast_r     <= 1'b0;
                    ex0_is_sync_int_r   <= 1'b0;
                    ex0_uses_mem_spec_r <= 1'b0;
                    ex0_waw_mem_r       <= 1'b0;
                    ex0_waw_async_r     <= 1'b0;
                end

                if (DUAL_ISSUE && issue1_ok) begin
                    ex1_r.valid         <= 1'b1;
                    ex1_is_mem_r        <= id1_is_mem && id1_valid_ok;
                    ex1_is_br_r         <= id1_valid_ok && (id1_r.uop.fu == FU_BRANCH);
                    ex1_is_fpfast_r     <= id1_valid_ok && (id1_r.uop.fu == FU_FPU_FAST);
                    ex1_is_sync_int_r   <= id1_is_sync_int;
                    ex1_uses_mem_spec_r <= id1_rs1_int_mem || id1_rs2_int_mem ||
                                           id1_rs1_fp_mem  || id1_rs2_fp_mem  || id1_rs3_fp_mem || id1_waw_int_mem;
                    ex1_waw_mem_r       <= id1_waw_int_mem;
                    ex1_waw_async_r     <= id1_waw_int_mem && uop_is_async_rd(id1_r.uop);
                end
                else begin
                    ex1_r.valid         <= 1'b0;
                    ex1_is_mem_r        <= 1'b0;
                    ex1_is_br_r         <= 1'b0;
                    ex1_is_fpfast_r     <= 1'b0;
                    ex1_is_sync_int_r   <= 1'b0;
                    ex1_uses_mem_spec_r <= 1'b0;
                    ex1_waw_mem_r       <= 1'b0;
                    ex1_waw_async_r     <= 1'b0;
                end
            end
        end
    end
endmodule
`endif
