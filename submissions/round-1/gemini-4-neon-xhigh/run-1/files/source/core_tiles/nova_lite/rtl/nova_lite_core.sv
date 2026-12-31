`include "nova_pkg.vh"
`include "nova_icache_if.vh"
`include "nova_dcache_if.vh"

// Nova-Lite: 6-stage, 2-wide superscalar in-order RV32IMAFDC+B+Zbkb+Zbc+Zcb+Zfa+Zicond core.
//
// Pipeline stages:
//   F1:    16-byte aligned I-cache & BTB/Gshare synchronous BRAM fetch
//   F2:    128-bit line buffer + 1-block prefetch buffer + 2-wide variable-length
//          (16b/32b) aligner into an 8-entry Fetch Queue (FQ)
//   D:     Dual decompressor + dual decoder + scoreboard + 4R2W Int/FP LUTRAM RF read
//          + dual-issue pairing + serializing system/CSR/trap/interrupt controller
//   E1:    Dual 1-cycle ALU (ALU0 + ALU1), AGU + alignment check, branch/jump resolve,
//          launch into 2-cycle MUL, iterative DIV, and unified FPU (fast/cvt/fma/divsqrt)
//   M1/E2: Synchronous BRAM D-cache hit completion (1-cycle load/store hit),
//          FPU-fast latch, precise trap drain/commit
//   W:     Dual Int + Dual FP register file writeback, bypass to E1, minstret/fflags commit
module nova_lite_core #(
    parameter logic [31:0] RESET_PC = 32'd0,
    parameter logic [31:0] HART_ID  = 32'd0
) (
    input  logic           clk,
    input  logic           n_rst,
    nova_icache_if.hart    icache,
    nova_dcache_if.hart    dcache,
    output logic           halted,
    output logic           flushed,
    input  logic           soft_irq,
    input  logic           timer_irq,
    input  logic           external_irq
);
    import nova_pkg::*;

    localparam int GHR_W = 32;

    // Simulation-only +FINISH_ON_WFI support (Prism test harness convention)
    logic finish_on_wfi;
    /* verilator lint_off INITIALDLY */
    initial begin
        finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    end
    /* verilator lint_on INITIALDLY */

    // =========================================================================
    // Helper Functions
    // =========================================================================
    function automatic logic [1:0] lsu_size_of(input lsu_op_t op);
        case (op)
            LSU_LB, LSU_LBU, LSU_SB: return 2'b00;
            LSU_LH, LSU_LHU, LSU_SH: return 2'b01;
            LSU_FLD, LSU_FSD:        return 2'b11;
            default:                 return 2'b10;
        endcase
    endfunction

    function automatic logic lsu_misaligned(input lsu_op_t op, input logic [31:0] addr);
        case (op)
            LSU_LB, LSU_LBU, LSU_SB: return 1'b0;
            LSU_LH, LSU_LHU, LSU_SH: return addr[0];
            // Word, FLW/FSW, atomics, and FLD/FSD require at least 4-byte alignment
            // (4B-aligned FLD/FSD with addr[2]==1 is handled natively by nova_dcache split).
            default:                 return (addr[1:0] != 2'b00);
        endcase
    endfunction

    function automatic logic [31:0] extend_load_int(input lsu_op_t op, input logic [63:0] raw);
        case (op)
            LSU_LB:  return {{24{raw[7]}}, raw[7:0]};
            LSU_LBU: return {24'd0, raw[7:0]};
            LSU_LH:  return {{16{raw[15]}}, raw[15:0]};
            LSU_LHU: return {16'd0, raw[15:0]};
            default: return raw[31:0];
        endcase
    endfunction

    function automatic logic [63:0] extend_load_fp(input lsu_op_t op, input logic [63:0] raw);
        if (op == LSU_FLW) begin
            return {32'hffff_ffff, raw[31:0]}; // RV32D NaN-boxing of single precision
        end
        else begin
            return raw;
        end
    endfunction

    function automatic logic [31:0] one_hot32(input logic en, input logic [4:0] idx);
        return en ? (32'd1 << idx) : 32'd0;
    endfunction

    function automatic logic [1:0] classify_br_type(input nova_uop_t u);
        if (u.is_branch) begin
            return 2'b00;
        end
        else if (u.is_jump && ((u.rd == 5'd1) || (u.rd == 5'd5))) begin
            return 2'b10; // CALL
        end
        else if ((u.br_op == BR_JALR) && (u.rd == 5'd0) &&
                 ((u.rs1 == 5'd1) || (u.rs1 == 5'd5)) && (u.imm == 32'd0)) begin
            return 2'b11; // RET
        end
        else begin
            return 2'b01; // Unconditional jump
        end
    endfunction

    // =========================================================================
    // Pipeline Control / Global Signals
    // =========================================================================
    logic        redirect_valid;
    logic [31:0] redirect_pc;
    (* max_fanout = 16 *) logic flush_frontend;   // Clears F1/F2/FQ (on M1 mispredict or M2 trap / system)
    (* max_fanout = 16 *) logic flush_e1;         // Clears E1 (on M1 mispredict, M2 fault or system)
    (* max_fanout = 16 *) logic m2_stall;         // M2 waiting on D-cache miss / uncached / atomic

    // CSR live outputs
    logic [31:0] csr_mtvec;
    logic [31:0] csr_mepc;
    logic        csr_fs_off;
    logic [2:0]  csr_frm;
    logic        csr_mie_global;
    logic        csr_mie_any_local;
    logic        csr_wfi_wake;
    logic        csr_irq_pending;
    logic [31:0] csr_irq_cause;
    logic [31:0] csr_irq_tval;
    logic [31:0] csr_rdata;
    logic        csr_illegal;

    // =========================================================================
    // Branch Predictor Instance (2-way 512-entry BTB + 3-table TAGE-lite + 16-RAS)
    // =========================================================================
    logic             bp_req_en;
    logic [31:0]      bp_req_pc;
    logic             bp_resp_hit;
    logic             bp_resp_way;
    logic [2:0]       bp_resp_off;
    logic             bp_resp_is_rvc;
    logic [1:0]       bp_resp_type;
    logic [31:0]      bp_resp_target;
    logic             bp_resp_dir_taken;
    logic [1:0]       bp_resp_prov;
    logic [1:0]       bp_resp_t0_cnt;
    logic [2:0]       bp_resp_t1_cnt;
    logic [2:0]       bp_resp_t2_cnt;
    logic [2:0]       bp_resp_t3_cnt;
    logic [GHR_W-1:0] bp_resp_ghr;
    logic [3:0]       bp_resp_ras_sp;

    logic             f1_bp_fire;
    logic             f1_bp_is_cond;
    logic             f1_bp_taken;
    logic [1:0]       f1_bp_type;
    logic [31:0]      f1_bp_link_pc;

    logic             f2_pred_fire;
    logic             f2_pred_is_cond;
    logic             f2_pred_taken;
    logic [1:0]       f2_pred_type;
    logic [31:0]      f2_pred_link_pc;

    logic             f2_pred_fire_r;
    logic             f2_pred_is_cond_r;
    logic             f2_pred_taken_r;
    logic [1:0]       f2_pred_type_r;
    logic [31:0]      f2_pred_link_pc_r;

    logic             bp_upd_valid;
    logic [31:0]      bp_upd_pc;
    logic             bp_upd_is_rvc;
    logic             bp_upd_is_cond;
    logic [1:0]       bp_upd_type;
    logic             bp_upd_taken;
    logic [31:0]      bp_upd_target;
    logic             bp_upd_mispredict;
    logic             bp_upd_btb_hit;
    logic             bp_upd_btb_way;
    logic [1:0]       bp_upd_prov;
    logic [1:0]       bp_upd_t0_cnt;
    logic [2:0]       bp_upd_t1_cnt;
    logic [2:0]       bp_upd_t2_cnt;
    logic [2:0]       bp_upd_t3_cnt;
    logic [GHR_W-1:0] bp_upd_ghr;
    logic [3:0]       bp_upd_ras_sp;
    logic             bp_flush_all;

    // 1-cycle registered BP training stage (0-level FFs into u_bp -> severs m1 -> u_bp/ras!)
    (* max_fanout = 16 *) logic       bp_u_valid_r;
    (* max_fanout = 16 *) logic [31:0] bp_u_pc_r;
    logic                             bp_u_is_rvc_r;
    logic                             bp_u_is_cond_r;
    logic [1:0]                       bp_u_type_r;
    (* max_fanout = 16 *) logic       bp_u_taken_r;
    logic [31:0]      bp_u_target_r;
    logic             bp_u_mispredict_r;
    logic             bp_u_btb_hit_r;
    logic             bp_u_btb_way_r;
    logic [1:0]       bp_u_prov_r;
    logic [1:0]       bp_u_t0_cnt_r;
    logic [2:0]       bp_u_t1_cnt_r;
    logic [2:0]       bp_u_t2_cnt_r;
    logic [2:0]       bp_u_t3_cnt_r;
    logic [GHR_W-1:0] bp_u_ghr_r;
    logic [3:0]       bp_u_ras_sp_r;
    logic             bp_u_flush_all_r;

    nova_big_bp #(.BTB_W(8), .GHR_W(GHR_W), .PIPE_RESP(1'b1)) u_bp (
        .clk               (clk),
        .n_rst             (n_rst),
        .req_en            (bp_req_en),
        .req_pc            (bp_req_pc),
        .resp_btb_hit      (bp_resp_hit),
        .resp_btb_way      (bp_resp_way),
        .resp_btb_off      (bp_resp_off),
        .resp_btb_is_rvc   (bp_resp_is_rvc),
        .resp_btb_type     (bp_resp_type),
        .resp_btb_target   (bp_resp_target),
        .resp_dir_taken    (bp_resp_dir_taken),
        .resp_prov         (bp_resp_prov),
        .resp_t0_cnt       (bp_resp_t0_cnt),
        .resp_t1_cnt       (bp_resp_t1_cnt),
        .resp_t2_cnt       (bp_resp_t2_cnt),
        .resp_t3_cnt       (bp_resp_t3_cnt),
        .resp_ghr          (bp_resp_ghr),
        .resp_ras_sp       (bp_resp_ras_sp),
        .f1_pred_fire      (f1_bp_fire),
        .f1_pred_is_cond   (f1_bp_is_cond),
        .f1_pred_taken     (f1_bp_taken),
        .f1_pred_type      (f1_bp_type),
        .f1_pred_link_pc   (f1_bp_link_pc),
        .upd_valid         (bp_u_valid_r),
        .upd_pc            (bp_u_pc_r),
        .upd_is_rvc        (bp_u_is_rvc_r),
        .upd_is_cond       (bp_u_is_cond_r),
        .upd_type          (bp_u_type_r),
        .upd_taken         (bp_u_taken_r),
        .upd_target        (bp_u_target_r),
        .upd_mispredict    (bp_u_mispredict_r),
        .upd_btb_hit       (bp_u_btb_hit_r),
        .upd_btb_way       (bp_u_btb_way_r),
        .upd_prov          (bp_u_prov_r),
        .upd_t0_cnt        (bp_u_t0_cnt_r),
        .upd_t1_cnt        (bp_u_t1_cnt_r),
        .upd_t2_cnt        (bp_u_t2_cnt_r),
        .upd_t3_cnt        (bp_u_t3_cnt_r),
        .upd_ghr           (bp_u_ghr_r),
        .upd_ras_sp        (bp_u_ras_sp_r),
        .commit_br_valid   (bp_u_valid_r),
        .commit_br_is_cond (bp_u_is_cond_r),
        .commit_br_taken   (bp_u_taken_r),
        .commit_br_type    (bp_u_type_r),
        .flush_all         (bp_u_flush_all_r)
    );

    // =========================================================================
    // Stage F1 / F2 / F2D: Fetch, Prefetch, Line Buffer, Decomp, 8-Entry FQ
    // =========================================================================
    // Keep 32-bit fields at LSB (word-aligned) to avoid cross-word shifts
    typedef struct packed {
        logic             is_rvc;
        logic             decomp_ill;
        logic             fault;
        logic             fault_hi;
        logic             pred_taken;
        logic             btb_hit;
        logic             btb_way;
        logic [1:0]       prov;
        logic [1:0]       t0_cnt;
        logic [2:0]       t1_cnt;
        logic [2:0]       t2_cnt;
        logic [2:0]       t3_cnt;
        logic [GHR_W-1:0] ghr;
        logic [3:0]       ras_sp;
        logic [31:0]      pred_target;
        logic [31:0]      exp_insn;
        logic [31:0]      raw_insn;
        logic [31:0]      pc;
    } f2_raw_t;

    typedef struct packed {
        logic             is_rvc;
        logic             fault;
        logic             fault_hi;
        logic             pred_taken;
        logic             btb_hit;
        logic             btb_way;
        logic [1:0]       prov;
        logic [1:0]       t0_cnt;
        logic [2:0]       t1_cnt;
        logic [2:0]       t2_cnt;
        logic [2:0]       t3_cnt;
        logic [GHR_W-1:0] ghr;
        logic [3:0]       ras_sp;
        nova_uop_t        uop;
        logic [31:0]      pred_target;
        logic [31:0]      raw_insn;
        logic [31:0]      pc;
    } fq_entry_t;

    // Registered F2D Decode Stage (always drains unconditionally into 8-entry FQ or IS bypass)
    logic        f2d0_v, f2d1_v;
    f2_raw_t     f2d0, f2d1;

    // Fetch Queue (8 entries, up to 2 pushes & 2 pops per cycle)
    fq_entry_t   fq [0:7];
    logic [2:0]  fq_head;
    logic [2:0]  fq_tail;
    logic [3:0]  fq_count;

    // Fetch F1 state
    logic [31:0] f_pc;
    logic        f_req_inflight;
    logic [31:0] f_inflight_pc;
    logic        f_stop;
    logic        f2_redir_v_r;

    // Line Buffer (F2 active 16-byte bundle + pre-decoded RVC/BTB vectors)
    logic             lb_valid;
    logic             lb_prefetched_btb;
    logic             lb_taken_pending_r;
    logic [31:4]      lb_pc_base;
    logic [2:0]       lb_pos;
    logic [127:0]     lb_data;
    logic             lb_fault;
    logic [7:0]       lb_rvc_vec;
    logic [7:0]       lb_btb_match_vec;
    logic             lb_btb_is_taken;
    logic             lb_btb_is_cond;
    logic             lb_btb_way;
    logic [1:0]       lb_btb_type;
    logic [31:0]      lb_btb_target;
    logic [1:0]       lb_prov;
    logic [1:0]       lb_t0_cnt;
    logic [2:0]       lb_t1_cnt;
    logic [2:0]       lb_t2_cnt;
    logic [2:0]       lb_t3_cnt;
    logic [GHR_W-1:0] lb_ghr;
    logic [3:0]       lb_ras_sp;

    // 1-block Prefetch Buffer (holds next 16B bundle while lb drains)
    logic             pb_valid;
    logic             pb_has_btb_taken;
    logic [31:4]      pb_pc_base;
    logic [2:0]       pb_pos;
    logic [127:0]     pb_data;
    logic             pb_fault;
    logic [7:0]       pb_rvc_vec;
    logic [7:0]       pb_btb_match_vec;
    logic             pb_btb_is_taken;
    logic             pb_btb_is_cond;
    logic             pb_btb_way;
    logic [1:0]       pb_btb_type;
    logic [31:0]      pb_btb_target;
    logic [1:0]       pb_prov;
    logic [1:0]       pb_t0_cnt;
    logic [2:0]       pb_t1_cnt;
    logic [2:0]       pb_t2_cnt;
    logic [2:0]       pb_t3_cnt;
    logic [GHR_W-1:0] pb_ghr;
    logic [3:0]       pb_ras_sp;

    // 32-bit straddle halfword across 16-byte boundary
    logic             str_valid;
    logic [15:0]      str_hw;
    logic [31:0]      str_pc;
    logic             str_fault;
    logic             str_pred_taken;
    logic [31:0]      str_pred_target;
    logic [1:0]       str_pred_type;
    logic             str_pred_is_cond;
    logic             str_btb_hit;
    logic             str_btb_way;
    logic [1:0]       str_prov;
    logic [1:0]       str_t0_cnt;
    logic [2:0]       str_t1_cnt;
    logic [2:0]       str_t2_cnt;
    logic [2:0]       str_t3_cnt;
    logic [GHR_W-1:0] str_ghr;
    logic [3:0]       str_ras_sp;

    // System FSM state (forward declaration for fetch gating)
    typedef enum logic [3:0] {
        ST_RUN         = 4'd0,
        ST_SYS_EXEC    = 4'd1,
        ST_FENCE       = 4'd2,
        ST_FENCE_I_DC  = 4'd3,
        ST_FENCE_I_IC  = 4'd4,
        ST_WFI         = 4'd5,
        ST_TRAP_DRAIN  = 4'd6,
        ST_HALT_FLUSH  = 4'd7,
        ST_HALTED      = 4'd8,
        ST_SYS_COMMIT  = 4'd9
    } sys_state_t;

    sys_state_t  sys_state;
    logic        fence_clean_r;
    logic [31:0] wfi_next_pc;
    logic        sys_is_irq_r;
    logic [31:0] sys_irq_cause_r;
    logic [31:0] sys_irq_tval_r;
    fq_entry_t   sys_fq_r;
    nova_uop_t   sys_uop_r;
    logic [31:0] sys_rs1_r;

    // Registered 1-cycle system commit outputs (0-level FFs -> zero CSR->icache/BP/minstret paths!)
    logic        sys_c_trap_take;
    logic [31:0] sys_c_trap_pc;
    logic [31:0] sys_c_trap_cause;
    logic [31:0] sys_c_trap_val;
    logic        sys_c_mret_take;
    logic        sys_c_retire_1;
    logic        sys_c_redir_v;
    logic [31:0] sys_c_redir_pc;
    logic        sys_c_wfi_sleep;

    // Precomputed 3-way parallel FQ next pointers & valid flags (from 0-level FFs; 1-LUT mux on d_issue0/1!)
    (* keep = "true" *) logic [2:0] fq_head_0, fq_head_1, fq_head_2;
    (* keep = "true" *) logic [2:0] fq_tail_0, fq_tail_1, fq_tail_2;
    (* keep = "true" *) logic [3:0] fq_cnt_0,  fq_cnt_1,  fq_cnt_2;
    logic d0_v_0, d0_v_1, d0_v_2;
    logic d1_v_0, d1_v_1, d1_v_2;

    // Precomputed +16 block addresses from 0-level FFs (keeps 28-bit CARRY4 off flush_frontend/f1_req_fired!)
    logic [31:0] f_pc_plus16;
    logic [31:0] bp_tgt_plus16;
    logic [31:0] inflight_plus16;
    logic [31:0] lb_base_plus16;

    assign f_pc_plus16     = {f_pc[31:4] + 28'd1, 4'b0000};
    assign bp_tgt_plus16   = {bp_resp_target[31:4] + 28'd1, 4'b0000};
    assign inflight_plus16 = {f_inflight_pc[31:4] + 28'd1, 4'b0000};
    assign lb_base_plus16  = {lb_pc_base + 28'd1, 4'b0000};

    // Pre-decode arriving 16-byte bundle RVC and BTB-match vectors (0-level FFs from icache/u_bp)
    logic [7:0]  resp_rvc_vec;
    logic [7:0]  resp_btb_match_vec;
    logic        resp_btb_is_taken;
    logic        resp_btb_is_cond;
    logic        f1_resp_arriving;
    logic        f1_bypass_can_issue;
    logic        f1_early_btb_sel;
    logic [31:0] f1_next_req_pc;
    logic        f1_do_cancel;
    logic        f1_issue_req;

    always_comb begin
        resp_btb_is_cond  = (bp_resp_type == 2'b00);
        resp_btb_is_taken = (bp_resp_type != 2'b00) || bp_resp_dir_taken;
        for (int i = 0; i < 8; i++) begin
            resp_rvc_vec[i]       = (icache.resp_data[16*i +: 2] != 2'b11);
            resp_btb_match_vec[i] = bp_resp_hit && (bp_resp_off == 3'(i)) && (bp_resp_is_rvc == resp_rvc_vec[i]);
        end
    end

    assign f1_resp_arriving    = f_req_inflight && icache.resp_valid;
    assign f1_bypass_can_issue = !lb_valid && !pb_valid && f1_resp_arriving &&
                                 !icache.resp_fault && !(str_valid && (str_pred_taken || str_fault));
    assign f1_early_btb_sel    = f1_bypass_can_issue && !str_valid &&
                                 bp_resp_hit && resp_btb_is_taken &&
                                 !(bp_resp_off == 3'd7 && !bp_resp_is_rvc);
    assign f1_next_req_pc      = f1_early_btb_sel ? bp_resp_target : f_pc;
    assign f1_do_cancel        = (flush_frontend && f_req_inflight) || f2_redir_v_r;
    assign f1_issue_req        = (sys_state == ST_RUN) && !f_stop && !flush_frontend && !pb_valid &&
                                 (!f_req_inflight || f1_bypass_can_issue);

    assign icache.req_valid  = f1_issue_req;
    assign icache.req_addr   = {f1_next_req_pc[31:4], 4'b0000};
    assign icache.req_cancel = f1_do_cancel;
    assign icache.invalidate = (sys_state == ST_FENCE_I_IC);

    assign bp_req_en = f1_issue_req && icache.req_ready;
    assign bp_req_pc = f1_next_req_pc;

    // Immediate F1 GHR & RAS update (2 LUTs from 0-level FFs; decoupled from flush_frontend & bp_resp_off!)
    assign f1_bp_fire    = f1_resp_arriving && !f2_redir_v_r && !icache.resp_fault &&
                           !(str_valid && str_pred_taken) && !lb_taken_pending_r && bp_resp_hit;
    assign f1_bp_is_cond = resp_btb_is_cond;
    assign f1_bp_taken   = resp_btb_is_taken;
    assign f1_bp_type    = bp_resp_type;
    assign f1_bp_link_pc = {f_inflight_pc[31:4], bp_resp_off, 1'b0} + (bp_resp_is_rvc ? 32'd2 : 32'd4);

    // Bypass arriving icache bundle directly into F2 extractor when lb & pb are empty
    logic             f2_bypass_active;
    logic             f2_src_valid;
    logic [31:4]      f2_src_pc_base;
    logic [2:0]       f2_src_pos;
    logic [127:0]     f2_src_data;
    logic             f2_src_fault;
    logic [7:0]       f2_src_rvc_vec;
    logic [7:0]       f2_src_btb_match_vec;
    logic             f2_src_btb_is_taken;
    logic             f2_src_btb_is_cond;
    logic             f2_src_btb_way;
    logic [1:0]       f2_src_btb_type;
    logic [31:0]      f2_src_btb_target;
    logic [1:0]       f2_src_prov;
    logic [1:0]       f2_src_t0_cnt;
    logic [2:0]       f2_src_t1_cnt;
    logic [2:0]       f2_src_t2_cnt;
    logic [2:0]       f2_src_t3_cnt;
    logic [GHR_W-1:0] f2_src_ghr;
    logic [3:0]       f2_src_ras_sp;

    assign f2_bypass_active     = !lb_valid && !pb_valid && f1_resp_arriving;
    assign f2_src_valid         = lb_valid || f2_bypass_active;
    assign f2_src_pc_base       = lb_valid ? lb_pc_base       : f_inflight_pc[31:4];
    assign f2_src_pos           = lb_valid ? lb_pos           : f_inflight_pc[3:1];
    assign f2_src_data          = lb_valid ? lb_data          : icache.resp_data;
    assign f2_src_fault         = lb_valid ? lb_fault         : icache.resp_fault;
    assign f2_src_rvc_vec       = lb_valid ? lb_rvc_vec       : resp_rvc_vec;
    assign f2_src_btb_match_vec = lb_valid ? lb_btb_match_vec : resp_btb_match_vec;
    assign f2_src_btb_is_taken  = lb_valid ? lb_btb_is_taken  : resp_btb_is_taken;
    assign f2_src_btb_is_cond   = lb_valid ? lb_btb_is_cond   : resp_btb_is_cond;
    assign f2_src_btb_way       = lb_valid ? lb_btb_way       : bp_resp_way;
    assign f2_src_btb_type      = lb_valid ? lb_btb_type      : bp_resp_type;
    assign f2_src_btb_target    = lb_valid ? lb_btb_target    : bp_resp_target;
    assign f2_src_prov          = lb_valid ? lb_prov          : bp_resp_prov;
    assign f2_src_t0_cnt        = lb_valid ? lb_t0_cnt        : bp_resp_t0_cnt;
    assign f2_src_t1_cnt        = lb_valid ? lb_t1_cnt        : bp_resp_t1_cnt;
    assign f2_src_t2_cnt        = lb_valid ? lb_t2_cnt        : bp_resp_t2_cnt;
    assign f2_src_t3_cnt        = lb_valid ? lb_t3_cnt        : bp_resp_t3_cnt;
    assign f2_src_ghr           = lb_valid ? lb_ghr           : bp_resp_ghr;
    assign f2_src_ras_sp        = lb_valid ? lb_ras_sp        : bp_resp_ras_sp;

    // F2 Dual Extractor Combinational Logic
    logic [15:0] lb_hw [0:7];
    always_comb begin
        for (int i = 0; i < 8; i++) begin
            lb_hw[i] = f2_src_data[16*i +: 16];
        end
    end

    logic        f2_emit0, f2_emit1;
    f2_raw_t     f2_entry0, f2_entry1;
    logic        f2_consume_lb;
    logic [2:0]  f2_next_pos;
    logic        f2_save_str;
    logic [15:0] f2_str_hw;
    logic [31:0] f2_str_pc;
    logic        f2_str_fault;
    logic        f2_str_pred_taken;
    logic [31:0] f2_str_pred_target;
    logic [1:0]  f2_str_pred_type;
    logic        f2_str_pred_is_cond;
    logic        f2_str_btb_hit;
    logic        f2_str_btb_way;
    logic [1:0]  f2_str_prov;
    logic [1:0]  f2_str_t0_cnt;
    logic [2:0]  f2_str_t1_cnt;
    logic [2:0]  f2_str_t2_cnt;
    logic [2:0]  f2_str_t3_cnt;
    logic [GHR_W-1:0] f2_str_ghr;
    logic [3:0]  f2_str_ras_sp;
    logic        f2_clear_str;
    logic        f2_btb_redirect;
    logic [31:0] f2_btb_redir_pc;
    logic        f2_set_stop;

    always_comb begin
        logic        s0_is_rvc;
        logic        s0_btb_match;
        logic        s0_btb_taken;
        logic        s0_pred_nt_cond;
        logic [3:0]  s0_npos;
        logic        s0_done_lb;
        logic [2:0]  p1;
        logic        s1_is_rvc;
        logic        s1_btb_match;
        logic        s1_btb_taken;
        logic [3:0]  s1_npos;

        f2_emit0            = 1'b0;
        f2_emit1            = 1'b0;
        f2_entry0           = '0;
        f2_entry1           = '0;
        f2_consume_lb       = 1'b0;
        f2_next_pos         = f2_src_pos;
        f2_save_str         = 1'b0;
        f2_str_hw           = 16'd0;
        f2_str_pc           = 32'd0;
        f2_str_fault        = 1'b0;
        f2_str_pred_taken   = 1'b0;
        f2_str_pred_target  = 32'd0;
        f2_str_pred_type    = 2'd0;
        f2_str_pred_is_cond = 1'b0;
        f2_str_btb_hit      = 1'b0;
        f2_str_btb_way      = 1'b0;
        f2_str_prov         = 2'd0;
        f2_str_t0_cnt       = 2'd0;
        f2_str_t1_cnt       = 3'd0;
        f2_str_t2_cnt       = 3'd0;
        f2_str_t3_cnt       = 3'd0;
        f2_str_ghr          = '0;
        f2_str_ras_sp       = 4'd0;
        f2_clear_str        = 1'b0;
        f2_btb_redirect     = 1'b0;
        f2_btb_redir_pc     = 32'd0;
        f2_set_stop         = 1'b0;
        f2_pred_fire        = 1'b0;
        f2_pred_is_cond     = 1'b0;
        f2_pred_taken       = 1'b0;
        f2_pred_type        = 2'd0;
        f2_pred_link_pc     = 32'd0;

        s0_is_rvc       = 1'b0;
        s0_btb_match    = 1'b0;
        s0_btb_taken    = 1'b0;
        s0_pred_nt_cond = 1'b0;
        s0_npos         = 4'd0;
        s0_done_lb      = 1'b0;
        p1              = 3'd0;
        s1_is_rvc       = 1'b0;
        s1_btb_match    = 1'b0;
        s1_btb_taken    = 1'b0;
        s1_npos         = 4'd0;

        // Watermark fq_count <= 4 guarantees f2d0/f2d1 + emitted pair always fit in 8-entry fq without stalling.
        if (f2_src_valid && !flush_frontend && (fq_count <= 4'd4)) begin
            // --- Slot 0 ---
            if (str_valid) begin
                // Complete 32-bit straddling instruction using lb_hw[0]
                f2_emit0              = 1'b1;
                f2_clear_str          = 1'b1;
                f2_entry0.pc          = str_pc;
                f2_entry0.raw_insn    = {lb_hw[0], str_hw};
                f2_entry0.is_rvc      = 1'b0;
                f2_entry0.fault       = str_fault || f2_src_fault;
                f2_entry0.fault_hi    = !str_fault && f2_src_fault;
                f2_entry0.pred_taken  = str_pred_taken && !(str_fault || f2_src_fault);
                f2_entry0.pred_target = str_pred_target;
                f2_entry0.btb_hit     = str_btb_hit;
                f2_entry0.btb_way     = str_btb_way;
                f2_entry0.prov        = str_prov;
                f2_entry0.t0_cnt      = str_t0_cnt;
                f2_entry0.t1_cnt      = str_t1_cnt;
                f2_entry0.t2_cnt      = str_t2_cnt;
                f2_entry0.t3_cnt      = str_t3_cnt;
                f2_entry0.ghr         = str_ghr;
                f2_entry0.ras_sp      = str_ras_sp;
                s0_npos               = 4'd1;
                if (f2_entry0.fault) begin
                    f2_consume_lb = 1'b1;
                    f2_set_stop   = 1'b1;
                    s0_done_lb    = 1'b1;
                end
                else if (str_pred_taken) begin
                    f2_btb_redirect = 1'b1;
                    f2_btb_redir_pc = str_pred_target;
                    f2_pred_fire    = 1'b1;
                    f2_pred_is_cond = str_pred_is_cond;
                    f2_pred_taken   = 1'b1;
                    f2_pred_type    = str_pred_type;
                    f2_pred_link_pc = str_pc + 32'd4;
                    f2_consume_lb   = 1'b1;
                    s0_done_lb      = 1'b1;
                end
                else begin
                    if (str_pred_is_cond) begin
                        f2_pred_fire    = 1'b1;
                        f2_pred_is_cond = 1'b1;
                        f2_pred_taken   = 1'b0;
                        f2_pred_type    = 2'b00;
                        s0_pred_nt_cond = 1'b1;
                    end
                    f2_next_pos = 3'd1;
                end
            end
            else if (f2_src_fault) begin
                f2_emit0           = 1'b1;
                f2_entry0.pc       = {f2_src_pc_base, f2_src_pos, 1'b0};
                f2_entry0.raw_insn = 32'd0;
                f2_entry0.is_rvc   = 1'b0;
                f2_entry0.fault    = 1'b1;
                f2_entry0.fault_hi = 1'b0;
                f2_entry0.ghr      = f2_src_ghr;
                f2_entry0.ras_sp   = f2_src_ras_sp;
                f2_consume_lb      = 1'b1;
                f2_set_stop        = 1'b1;
                s0_done_lb         = 1'b1;
            end
            else begin
                s0_is_rvc    = f2_src_rvc_vec[f2_src_pos];
                s0_btb_match = f2_src_btb_match_vec[f2_src_pos];
                if (!s0_is_rvc && (f2_src_pos == 3'd7)) begin
                    // 32-bit instruction straddles end of 16B block -> save halfword
                    f2_save_str         = 1'b1;
                    f2_str_hw           = lb_hw[7];
                    f2_str_pc           = {f2_src_pc_base, 3'd7, 1'b0};
                    f2_str_fault        = 1'b0;
                    f2_str_btb_hit      = s0_btb_match;
                    f2_str_btb_way      = f2_src_btb_way;
                    f2_str_prov         = f2_src_prov;
                    f2_str_t0_cnt       = f2_src_t0_cnt;
                    f2_str_t1_cnt       = f2_src_t1_cnt;
                    f2_str_t2_cnt       = f2_src_t2_cnt;
                    f2_str_t3_cnt       = f2_src_t3_cnt;
                    f2_str_ghr          = f2_src_ghr;
                    f2_str_ras_sp       = f2_src_ras_sp;
                    f2_str_pred_is_cond = s0_btb_match && f2_src_btb_is_cond;
                    f2_str_pred_taken   = s0_btb_match && f2_src_btb_is_taken;
                    f2_str_pred_target  = f2_src_btb_target;
                    f2_str_pred_type    = f2_src_btb_type;
                    f2_consume_lb       = 1'b1;
                    s0_done_lb          = 1'b1;
                end
                else begin
                    f2_emit0              = 1'b1;
                    f2_entry0.pc          = {f2_src_pc_base, f2_src_pos, 1'b0};
                    f2_entry0.raw_insn    = s0_is_rvc ? {16'd0, lb_hw[f2_src_pos]} : {lb_hw[f2_src_pos + 3'd1], lb_hw[f2_src_pos]};
                    f2_entry0.is_rvc      = s0_is_rvc;
                    f2_entry0.fault       = 1'b0;
                    f2_entry0.fault_hi    = 1'b0;
                    s0_btb_taken          = s0_btb_match && f2_src_btb_is_taken;
                    f2_entry0.pred_taken  = s0_btb_taken;
                    f2_entry0.pred_target = f2_src_btb_target;
                    f2_entry0.btb_hit     = s0_btb_match;
                    f2_entry0.btb_way     = f2_src_btb_way;
                    f2_entry0.prov        = f2_src_prov;
                    f2_entry0.t0_cnt      = f2_src_t0_cnt;
                    f2_entry0.t1_cnt      = f2_src_t1_cnt;
                    f2_entry0.t2_cnt      = f2_src_t2_cnt;
                    f2_entry0.t3_cnt      = f2_src_t3_cnt;
                    f2_entry0.ghr         = f2_src_ghr;
                    f2_entry0.ras_sp      = f2_src_ras_sp;
                    s0_npos               = {1'b0, f2_src_pos} + (s0_is_rvc ? 4'd1 : 4'd2);

                    if (s0_btb_taken) begin
                        f2_btb_redirect = 1'b1;
                        f2_btb_redir_pc = f2_src_btb_target;
                        f2_pred_fire    = 1'b1;
                        f2_pred_is_cond = f2_src_btb_is_cond;
                        f2_pred_taken   = 1'b1;
                        f2_pred_type    = f2_src_btb_type;
                        f2_pred_link_pc = f2_entry0.pc + (s0_is_rvc ? 32'd2 : 32'd4);
                        f2_consume_lb   = 1'b1;
                        s0_done_lb      = 1'b1;
                    end
                    else begin
                        if (s0_btb_match && f2_src_btb_is_cond) begin
                            f2_pred_fire    = 1'b1;
                            f2_pred_is_cond = 1'b1;
                            f2_pred_taken   = 1'b0;
                            f2_pred_type    = 2'b00;
                            s0_pred_nt_cond = 1'b1;
                        end
                        if (s0_npos >= 4'd8) begin
                            f2_consume_lb = 1'b1;
                            s0_done_lb    = 1'b1;
                        end
                        else begin
                            f2_next_pos = s0_npos[2:0];
                        end
                    end
                end
            end

            // --- Slot 1 (if Slot 0 emitted without redirect/fault and bundle has more halfwords) ---
            if (f2_emit0 && !s0_done_lb) begin
                p1           = s0_npos[2:0];
                s1_is_rvc    = f2_src_rvc_vec[p1];
                s1_btb_match = f2_src_btb_match_vec[p1];
                if (!s1_is_rvc && (p1 == 3'd7)) begin
                    // Save trailing halfword as straddle and finish bundle
                    f2_save_str         = 1'b1;
                    f2_str_hw           = lb_hw[7];
                    f2_str_pc           = {f2_src_pc_base, 3'd7, 1'b0};
                    f2_str_fault        = 1'b0;
                    f2_str_btb_hit      = s1_btb_match;
                    f2_str_btb_way      = f2_src_btb_way;
                    f2_str_prov         = f2_src_prov;
                    f2_str_t0_cnt       = f2_src_t0_cnt;
                    f2_str_t1_cnt       = f2_src_t1_cnt;
                    f2_str_t2_cnt       = f2_src_t2_cnt;
                    f2_str_t3_cnt       = f2_src_t3_cnt;
                    f2_str_ghr          = s0_pred_nt_cond ? {f2_src_ghr[GHR_W-2:0], 1'b0} : f2_src_ghr;
                    f2_str_ras_sp       = f2_src_ras_sp;
                    f2_str_pred_is_cond = s1_btb_match && f2_src_btb_is_cond;
                    f2_str_pred_taken   = s1_btb_match && f2_src_btb_is_taken;
                    f2_str_pred_target  = f2_src_btb_target;
                    f2_str_pred_type    = f2_src_btb_type;
                    f2_consume_lb       = 1'b1;
                end
                else begin
                    f2_emit1              = 1'b1;
                    f2_entry1.pc          = {f2_src_pc_base, p1, 1'b0};
                    f2_entry1.raw_insn    = s1_is_rvc ? {16'd0, lb_hw[p1]} : {lb_hw[p1 + 3'd1], lb_hw[p1]};
                    f2_entry1.is_rvc      = s1_is_rvc;
                    f2_entry1.fault       = 1'b0;
                    f2_entry1.fault_hi    = 1'b0;
                    s1_btb_taken          = s1_btb_match && f2_src_btb_is_taken;
                    f2_entry1.pred_taken  = s1_btb_taken;
                    f2_entry1.pred_target = f2_src_btb_target;
                    f2_entry1.btb_hit     = s1_btb_match;
                    f2_entry1.btb_way     = f2_src_btb_way;
                    f2_entry1.prov        = f2_src_prov;
                    f2_entry1.t0_cnt      = f2_src_t0_cnt;
                    f2_entry1.t1_cnt      = f2_src_t1_cnt;
                    f2_entry1.t2_cnt      = f2_src_t2_cnt;
                    f2_entry1.t3_cnt      = f2_src_t3_cnt;
                    f2_entry1.ghr         = s0_pred_nt_cond ? {f2_src_ghr[GHR_W-2:0], 1'b0} : f2_src_ghr;
                    f2_entry1.ras_sp      = f2_src_ras_sp;
                    s1_npos               = {1'b0, p1} + (s1_is_rvc ? 4'd1 : 4'd2);

                    if (s1_btb_taken) begin
                        f2_btb_redirect = 1'b1;
                        f2_btb_redir_pc = f2_src_btb_target;
                        f2_pred_fire    = 1'b1;
                        f2_pred_is_cond = f2_src_btb_is_cond;
                        f2_pred_taken   = 1'b1;
                        f2_pred_type    = f2_src_btb_type;
                        f2_pred_link_pc = f2_entry1.pc + (s1_is_rvc ? 32'd2 : 32'd4);
                        f2_consume_lb   = 1'b1;
                    end
                    else begin
                        if (s1_btb_match && f2_src_btb_is_cond && !f2_pred_fire) begin
                            f2_pred_fire    = 1'b1;
                            f2_pred_is_cond = 1'b1;
                            f2_pred_taken   = 1'b0;
                            f2_pred_type    = 2'b00;
                        end
                        if (s1_npos >= 4'd8) begin
                            f2_consume_lb = 1'b1;
                        end
                        else begin
                            f2_next_pos = s1_npos[2:0];
                        end
                    end
                end
            end
        end
    end

    // Stage F2 RVC decompression driven directly from lb_hw (decoupled from BTB/f2_emit -> 6 lv!)
    logic [2:0]  f2_p1_raw;
    logic [15:0] f2_parcel0, f2_parcel1;
    logic [31:0] f2_exp0, f2_exp1;
    logic        f2_ill0, f2_ill1;
    f2_raw_t     f2_entry0_exp, f2_entry1_exp;

    assign f2_p1_raw  = str_valid ? 3'd1 : (f2_src_pos + (f2_src_rvc_vec[f2_src_pos] ? 3'd1 : 3'd2));
    assign f2_parcel0 = lb_hw[f2_src_pos];
    assign f2_parcel1 = lb_hw[f2_p1_raw];

    nova_decomp u_decomp0 (.parcel(f2_parcel0), .instr(f2_exp0), .illegal(f2_ill0));
    nova_decomp u_decomp1 (.parcel(f2_parcel1), .instr(f2_exp1), .illegal(f2_ill1));

    always_comb begin
        f2_entry0_exp            = f2_entry0;
        f2_entry0_exp.exp_insn   = f2_entry0.is_rvc ? f2_exp0 : f2_entry0.raw_insn;
        f2_entry0_exp.decomp_ill = f2_entry0.is_rvc ? f2_ill0 : 1'b0;

        f2_entry1_exp            = f2_entry1;
        f2_entry1_exp.exp_insn   = f2_entry1.is_rvc ? f2_exp1 : f2_entry1.raw_insn;
        f2_entry1_exp.decomp_ill = f2_entry1.is_rvc ? f2_ill1 : 1'b0;
    end

    // Stage F2D: dual decode from 0-level registered expanded instructions into 4-entry FQ or IS bypass
    nova_uop_t   f2d0_dec_uop, f2d1_dec_uop;

    nova_decode u_dec0 (
        .instr          (f2d0.exp_insn),
        .is_compressed  (f2d0.is_rvc),
        .decomp_illegal (f2d0.decomp_ill),
        .fs_off         (csr_fs_off),
        .fcsr_frm       (csr_frm),
        .uop            (f2d0_dec_uop)
    );

    nova_decode u_dec1 (
        .instr          (f2d1.exp_insn),
        .is_compressed  (f2d1.is_rvc),
        .decomp_illegal (f2d1.decomp_ill),
        .fs_off         (csr_fs_off),
        .fcsr_frm       (csr_frm),
        .uop            (f2d1_dec_uop)
    );

    fq_entry_t f2d0_fq_entry, f2d1_fq_entry;
    always_comb begin
        f2d0_fq_entry.is_rvc      = f2d0.is_rvc;
        f2d0_fq_entry.fault       = f2d0.fault;
        f2d0_fq_entry.fault_hi    = f2d0.fault_hi;
        f2d0_fq_entry.pred_taken  = f2d0.pred_taken;
        f2d0_fq_entry.btb_hit     = f2d0.btb_hit;
        f2d0_fq_entry.btb_way     = f2d0.btb_way;
        f2d0_fq_entry.prov        = f2d0.prov;
        f2d0_fq_entry.t0_cnt      = f2d0.t0_cnt;
        f2d0_fq_entry.t1_cnt      = f2d0.t1_cnt;
        f2d0_fq_entry.t2_cnt      = f2d0.t2_cnt;
        f2d0_fq_entry.t3_cnt      = f2d0.t3_cnt;
        f2d0_fq_entry.ghr         = f2d0.ghr;
        f2d0_fq_entry.ras_sp      = f2d0.ras_sp;
        f2d0_fq_entry.uop         = f2d0_dec_uop;
        f2d0_fq_entry.pred_target = f2d0.pred_target;
        f2d0_fq_entry.raw_insn    = f2d0.raw_insn;
        f2d0_fq_entry.pc          = f2d0.pc;

        f2d1_fq_entry.is_rvc      = f2d1.is_rvc;
        f2d1_fq_entry.fault       = f2d1.fault;
        f2d1_fq_entry.fault_hi    = f2d1.fault_hi;
        f2d1_fq_entry.pred_taken  = f2d1.pred_taken;
        f2d1_fq_entry.btb_hit     = f2d1.btb_hit;
        f2d1_fq_entry.btb_way     = f2d1.btb_way;
        f2d1_fq_entry.prov        = f2d1.prov;
        f2d1_fq_entry.t0_cnt      = f2d1.t0_cnt;
        f2d1_fq_entry.t1_cnt      = f2d1.t1_cnt;
        f2d1_fq_entry.t2_cnt      = f2d1.t2_cnt;
        f2d1_fq_entry.t3_cnt      = f2d1.t3_cnt;
        f2d1_fq_entry.ghr         = f2d1.ghr;
        f2d1_fq_entry.ras_sp      = f2d1.ras_sp;
        f2d1_fq_entry.uop         = f2d1_dec_uop;
        f2d1_fq_entry.pred_target = f2d1.pred_target;
        f2d1_fq_entry.raw_insn    = f2d1.raw_insn;
        f2d1_fq_entry.pc          = f2d1.pc;
    end

    // Flat next-PC mux decoupled from flush_frontend so f_pc has CE=1 and flush_frontend is 1 LUT from f_pc/D!
    logic [31:0] f_pc_next_run;
    always_comb begin
        logic f1_req_fired;
        logic f1_early_btb_fired;

        f1_req_fired       = f1_issue_req && icache.req_ready;
        f1_early_btb_fired = f1_early_btb_sel && f1_req_fired;
        f_pc_next_run      = f_pc;

        if (f2_btb_redirect) begin
            if (f2_bypass_active && f1_early_btb_fired) begin
                f_pc_next_run = bp_tgt_plus16;
            end
            else if (!(lb_valid && lb_prefetched_btb)) begin
                f_pc_next_run = f2_btb_redir_pc;
            end
        end
        else if (f2_bypass_active && f1_early_btb_fired && f2_consume_lb) begin
            f_pc_next_run = inflight_plus16;
        end
        else if (lb_valid && lb_prefetched_btb && f2_consume_lb) begin
            f_pc_next_run = lb_base_plus16;
        end
        else if (f1_req_fired) begin
            f_pc_next_run = f1_early_btb_sel ? bp_tgt_plus16 : f_pc_plus16;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f_pc <= RESET_PC;
        end
        else begin
            f_pc <= flush_frontend ? redirect_pc : f_pc_next_run;
        end
    end

    // Fetch / Line Buffer / Prefetch Buffer / F2D / FQ Control Registers (with async reset)
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f_req_inflight     <= 1'b0;
            f_stop             <= 1'b0;
            f2_redir_v_r       <= 1'b0;
            f2_pred_fire_r     <= 1'b0;
            lb_valid           <= 1'b0;
            lb_prefetched_btb  <= 1'b0;
            lb_taken_pending_r <= 1'b0;
            lb_pos             <= 3'd0;
            pb_valid           <= 1'b0;
            str_valid          <= 1'b0;
            f2d0_v             <= 1'b0;
            f2d1_v             <= 1'b0;
            fq_head            <= 3'd0;
            fq_tail            <= 3'd0;
            fq_count           <= 4'd0;
        end
        else if (flush_frontend) begin
            f_req_inflight     <= 1'b0;
            f_stop             <= 1'b0;
            f2_redir_v_r       <= 1'b0;
            f2_pred_fire_r     <= 1'b0;
            lb_valid           <= 1'b0;
            lb_prefetched_btb  <= 1'b0;
            lb_taken_pending_r <= 1'b0;
            pb_valid           <= 1'b0;
            str_valid          <= 1'b0;
            f2d0_v             <= 1'b0;
            f2d1_v             <= 1'b0;
            fq_head            <= 3'd0;
            fq_tail            <= 3'd0;
            fq_count           <= 4'd0;
        end
        else begin
            logic       f1_req_fired;
            logic       f1_early_btb_fired;
            logic       resp_has_btb_taken;

            f1_req_fired       = f1_issue_req && icache.req_ready;
            f1_early_btb_fired = f1_early_btb_sel && f1_req_fired;
            resp_has_btb_taken = resp_btb_is_taken && (|resp_btb_match_vec);

            f2_pred_fire_r <= f2_pred_fire;
            f2d0_v         <= f2_emit0;
            f2d1_v         <= f2_emit1;
            fq_tail        <= d_issue1 ? fq_tail_2 : (d_issue0 ? fq_tail_1 : fq_tail_0);
            fq_head        <= d_issue1 ? fq_head_2 : (d_issue0 ? fq_head_1 : fq_head_0);
            fq_count       <= d_issue1 ? fq_cnt_2  : (d_issue0 ? fq_cnt_1  : fq_cnt_0);

            if (f2_clear_str) begin
                str_valid <= 1'b0;
            end
            if (f2_save_str) begin
                str_valid <= 1'b1;
            end

            if (f2_btb_redirect) begin
                if (f2_bypass_active && f1_early_btb_fired) begin
                    // Early BTB prefetch already launched bp_resp_target on this cycle
                    f_req_inflight     <= 1'b1;
                    f_stop             <= 1'b0;
                    f2_redir_v_r       <= 1'b0;
                    lb_valid           <= 1'b0;
                    lb_prefetched_btb  <= 1'b0;
                    lb_taken_pending_r <= 1'b0;
                    pb_valid           <= 1'b0;
                    str_valid          <= 1'b0;
                end
                else if (lb_valid && lb_prefetched_btb) begin
                    // Target was already prefetched into pb or f_req_inflight; consume lb seamlessly
                    f2_redir_v_r      <= 1'b0;
                    str_valid         <= 1'b0;
                    lb_prefetched_btb <= 1'b0;
                    if (pb_valid) begin
                        lb_valid           <= 1'b1;
                        lb_taken_pending_r <= pb_has_btb_taken;
                        lb_pos             <= pb_pos;
                        pb_valid           <= f1_resp_arriving;
                    end
                    else if (f1_resp_arriving) begin
                        lb_valid           <= 1'b1;
                        lb_taken_pending_r <= resp_has_btb_taken;
                        lb_pos             <= f_inflight_pc[3:1];
                    end
                    else begin
                        lb_valid           <= 1'b0;
                        lb_taken_pending_r <= 1'b0;
                    end
                    if (f1_resp_arriving) begin
                        f_req_inflight <= 1'b0;
                    end
                end
                else begin
                    f_req_inflight     <= 1'b0;
                    f_stop             <= 1'b0;
                    f2_redir_v_r       <= 1'b1;
                    lb_valid           <= 1'b0;
                    lb_prefetched_btb  <= 1'b0;
                    lb_taken_pending_r <= 1'b0;
                    pb_valid           <= 1'b0;
                    str_valid          <= 1'b0;
                end
            end
            else if (f2_bypass_active && f1_early_btb_fired && f2_consume_lb) begin
                // False BTB match on bypassed bundle consumed in 1 cycle: cancel speculative target fetch
                f_req_inflight     <= 1'b0;
                f2_redir_v_r       <= 1'b1;
                lb_valid           <= 1'b0;
                lb_prefetched_btb  <= 1'b0;
                lb_taken_pending_r <= 1'b0;
                if (f2_set_stop) begin
                    f_stop <= 1'b1;
                end
            end
            else if (lb_valid && lb_prefetched_btb && f2_consume_lb) begin
                // False BTB match on lb bundle: cancel speculative target fetch and resume sequential
                f_req_inflight     <= 1'b0;
                f2_redir_v_r       <= 1'b1;
                lb_valid           <= 1'b0;
                lb_prefetched_btb  <= 1'b0;
                lb_taken_pending_r <= 1'b0;
                pb_valid           <= 1'b0;
                if (f2_set_stop) begin
                    f_stop <= 1'b1;
                end
            end
            else begin
                f2_redir_v_r <= 1'b0;
                if (f2_set_stop) begin
                    f_stop <= 1'b1;
                end

                if (f2_bypass_active) begin
                    if (f2_consume_lb) begin
                        lb_valid           <= 1'b0;
                        lb_prefetched_btb  <= 1'b0;
                        lb_taken_pending_r <= 1'b0;
                    end
                    else begin
                        lb_valid           <= 1'b1;
                        lb_pos             <= f2_next_pos;
                        lb_prefetched_btb  <= f1_early_btb_fired;
                        lb_taken_pending_r <= !f1_early_btb_fired && resp_has_btb_taken;
                    end
                end
                else if (!lb_valid || f2_consume_lb) begin
                    lb_prefetched_btb <= 1'b0;
                    if (pb_valid) begin
                        lb_valid           <= 1'b1;
                        lb_taken_pending_r <= pb_has_btb_taken;
                        lb_pos             <= pb_pos;
                        pb_valid           <= f1_resp_arriving;
                    end
                    else if (f1_resp_arriving) begin
                        lb_valid           <= 1'b1;
                        lb_taken_pending_r <= resp_has_btb_taken;
                        lb_pos             <= f_inflight_pc[3:1];
                    end
                    else begin
                        lb_valid           <= 1'b0;
                        lb_taken_pending_r <= 1'b0;
                    end
                end
                else begin
                    lb_pos <= f2_next_pos;
                    if (f1_resp_arriving) begin
                        pb_valid <= 1'b1;
                    end
                end

                if (f1_req_fired) begin
                    f_req_inflight <= 1'b1;
                end
                else if (f1_resp_arriving) begin
                    f_req_inflight <= 1'b0;
                end
            end
        end
    end

    // Purely registered LB-only consume predicate for lb_* / pb_* CEs (ZERO icache/bp/flush_frontend!)
    (* max_fanout = 16 *) logic lb_consume_fast;
    (* max_fanout = 16 *) logic lb_load_en;
    (* max_fanout = 16 *) logic pb_load_en;

    always_comb begin
        logic       r0, t0, r1, t1;
        logic [3:0] n0, n1;
        logic [2:0] q1;

        lb_consume_fast = 1'b0;
        r0 = lb_rvc_vec[lb_pos];
        t0 = lb_btb_match_vec[lb_pos] && lb_btb_is_taken;
        n0 = {1'b0, lb_pos} + (r0 ? 4'd1 : 4'd2);
        q1 = str_valid ? 3'd1 : n0[2:0];
        r1 = lb_rvc_vec[q1];
        t1 = lb_btb_match_vec[q1] && lb_btb_is_taken;
        n1 = {1'b0, q1} + (r1 ? 4'd1 : 4'd2);

        if (fq_count <= 4'd4) begin
            if (str_valid) begin
                lb_consume_fast = str_fault || lb_fault || str_pred_taken || t1;
            end
            else if (lb_fault) begin
                lb_consume_fast = 1'b1;
            end
            else if ((!r0 && (lb_pos == 3'd7)) || t0 || (n0 >= 4'd8)) begin
                lb_consume_fast = 1'b1;
            end
            else begin
                lb_consume_fast = (!r1 && (q1 == 3'd7)) || t1 || (n1 >= 4'd8);
            end
        end
    end

    assign lb_load_en = !lb_valid || lb_consume_fast;
    assign pb_load_en = f1_resp_arriving && (!pb_valid || lb_load_en);

    // Frontend data payloads (no async reset; gated by valid bits above)
    always_ff @(posedge clk) begin
        if (!flush_frontend) begin
            if (f2_pred_fire) begin
                f2_pred_is_cond_r <= f2_pred_is_cond;
                f2_pred_taken_r   <= f2_pred_taken;
                f2_pred_type_r    <= f2_pred_type;
                f2_pred_link_pc_r <= f2_pred_link_pc;
            end
            if (f2_emit0) begin
                f2d0 <= f2_entry0_exp;
            end
            if (f2_emit1) begin
                f2d1 <= f2_entry1_exp;
            end
            // Push unconditionally on f2d0_v/f2d1_v (severs d_issue/hazard/bypass from 1680-FF fq[0:7]!)
            if (f2d0_v) begin
                fq[fq_tail] <= f2d0_fq_entry;
            end
            if (f2d1_v) begin
                fq[fq_tail + 3'd1] <= f2d1_fq_entry;
            end
            if (f2_save_str) begin
                str_hw           <= f2_str_hw;
                str_pc           <= f2_str_pc;
                str_fault        <= f2_str_fault;
                str_pred_taken   <= f2_str_pred_taken;
                str_pred_target  <= f2_str_pred_target;
                str_pred_type    <= f2_str_pred_type;
                str_pred_is_cond <= f2_str_pred_is_cond;
                str_btb_hit      <= f2_str_btb_hit;
                str_btb_way      <= f2_str_btb_way;
                str_prov         <= f2_str_prov;
                str_t0_cnt       <= f2_str_t0_cnt;
                str_t1_cnt       <= f2_str_t1_cnt;
                str_t2_cnt       <= f2_str_t2_cnt;
                str_t3_cnt       <= f2_str_t3_cnt;
                str_ghr          <= f2_str_ghr;
                str_ras_sp       <= f2_str_ras_sp;
            end
            if (f1_issue_req && icache.req_ready) begin
                f_inflight_pc <= f1_next_req_pc;
            end
        end

        // Decoupled LB/PB payload CEs (ZERO flush_frontend, icache.resp_data, or bp_resp_* on CE!)
        if (lb_load_en) begin
            lb_pc_base       <= pb_valid ? pb_pc_base       : f_inflight_pc[31:4];
            lb_data          <= pb_valid ? pb_data          : icache.resp_data;
            lb_fault         <= pb_valid ? pb_fault         : icache.resp_fault;
            lb_rvc_vec       <= pb_valid ? pb_rvc_vec       : resp_rvc_vec;
            lb_btb_match_vec <= pb_valid ? pb_btb_match_vec : resp_btb_match_vec;
            lb_btb_is_taken  <= pb_valid ? pb_btb_is_taken  : resp_btb_is_taken;
            lb_btb_is_cond   <= pb_valid ? pb_btb_is_cond   : resp_btb_is_cond;
            lb_btb_way       <= pb_valid ? pb_btb_way       : bp_resp_way;
            lb_btb_type      <= pb_valid ? pb_btb_type      : bp_resp_type;
            lb_btb_target    <= pb_valid ? pb_btb_target    : bp_resp_target;
            lb_prov          <= pb_valid ? pb_prov          : bp_resp_prov;
            lb_t0_cnt        <= pb_valid ? pb_t0_cnt        : bp_resp_t0_cnt;
            lb_t1_cnt        <= pb_valid ? pb_t1_cnt        : bp_resp_t1_cnt;
            lb_t2_cnt        <= pb_valid ? pb_t2_cnt        : bp_resp_t2_cnt;
            lb_t3_cnt        <= pb_valid ? pb_t3_cnt        : bp_resp_t3_cnt;
            lb_ghr           <= pb_valid ? pb_ghr           : bp_resp_ghr;
            lb_ras_sp        <= pb_valid ? pb_ras_sp        : bp_resp_ras_sp;
        end
        if (pb_load_en) begin
            pb_pc_base       <= f_inflight_pc[31:4];
            pb_pos           <= f_inflight_pc[3:1];
            pb_has_btb_taken <= resp_btb_is_taken && (|resp_btb_match_vec);
            pb_data          <= icache.resp_data;
            pb_fault         <= icache.resp_fault;
            pb_rvc_vec       <= resp_rvc_vec;
            pb_btb_match_vec <= resp_btb_match_vec;
            pb_btb_is_taken  <= resp_btb_is_taken;
            pb_btb_is_cond   <= resp_btb_is_cond;
            pb_btb_way       <= bp_resp_way;
            pb_btb_type      <= bp_resp_type;
            pb_btb_target    <= bp_resp_target;
            pb_prov          <= bp_resp_prov;
            pb_t0_cnt        <= bp_resp_t0_cnt;
            pb_t1_cnt        <= bp_resp_t1_cnt;
            pb_t2_cnt        <= bp_resp_t2_cnt;
            pb_t3_cnt        <= bp_resp_t3_cnt;
            pb_ghr           <= bp_resp_ghr;
            pb_ras_sp        <= bp_resp_ras_sp;
        end
    end

    // =========================================================================
    // Stage IS: 0-Level Registered Pre-Decoded Issue Slots (d0, d1) + RF Read
    // =========================================================================
    fq_entry_t id0_in_fq, id1_in_fq;
    assign id0_in_fq = fq[fq_head];
    assign id1_in_fq = fq[fq_head + 3'd1];

    // 0-level registered IS front slots + pre-decoded 32b rd masks & fu-class flags
    logic        d0_valid, d1_valid;
    fq_entry_t   d0_fq, d1_fq;
    nova_uop_t   d0_uop, d1_uop;
    logic [31:0] d0_int_rd_m, d0_fp_rd_m;
    logic [31:0] d1_int_rd_m, d1_fp_rd_m;
    logic        d0_is_mc_r,  d1_is_mc_r;
    logic        d0_can_late_r, d1_can_late_r;

    assign d0_uop = d0_fq.uop;
    assign d1_uop = d1_fq.uop;

    function automatic logic [31:0] uop_int_rd_mask(input nova_uop_t u);
        logic [31:0] m;
        m = 32'd0;
        if (u.rd_we && !u.rd_is_fp && (u.rd != 5'd0)) m[u.rd] = 1'b1;
        return m;
    endfunction

    function automatic logic [31:0] uop_fp_rd_mask(input nova_uop_t u);
        logic [31:0] m;
        m = 32'd0;
        if (u.rd_we && u.rd_is_fp) m[u.rd] = 1'b1;
        return m;
    endfunction

    // Register File (4R2W Int + 4R2W FP)
    logic [31:0] rf_int_r0, rf_int_r1, rf_int_r2, rf_int_r3;
    logic [63:0] rf_fp_r0,  rf_fp_r1,  rf_fp_r2,  rf_fp_r3;

    logic        wb_int_we0, wb_int_we1, wb_int_we2;
    logic [4:0]  wb_int_rd0, wb_int_rd1, wb_int_rd2;
    logic [31:0] wb_int_wd0, wb_int_wd1, wb_int_wd2;
    logic        wb_fp_we0,  wb_fp_we1,  wb_fp_we2;
    logic [4:0]  wb_fp_rd0,  wb_fp_rd1,  wb_fp_rd2;
    logic [63:0] wb_fp_wd0,  wb_fp_wd1,  wb_fp_wd2;

    // FP read port muxing: at most 1 FP op (up to 3 reads: ports 0..2) + 1 FP store (rs2: port 3)
    logic d0_is_fp_op;
    logic d0_uses_fp_src;
    logic d1_uses_fp_src;
    assign d0_is_fp_op    = (d0_uop.fu inside {FU_FP_FAST, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
    assign d0_uses_fp_src = (d0_uop.rs1_used && d0_uop.rs1_is_fp) ||
                            (d0_uop.rs2_used && d0_uop.rs2_is_fp) || d0_uop.rs3_used;
    assign d1_uses_fp_src = (d1_uop.rs1_used && d1_uop.rs1_is_fp) ||
                            (d1_uop.rs2_used && d1_uop.rs2_is_fp) || d1_uop.rs3_used;

    logic [4:0] fp_ra0, fp_ra1, fp_ra2, fp_ra3;
    always_comb begin
        if (d0_is_fp_op) begin
            fp_ra0 = d0_uop.rs1;
            fp_ra1 = d0_uop.rs2;
            fp_ra2 = d0_uop.rs3;
            fp_ra3 = d1_uop.rs2;
        end
        else begin
            fp_ra0 = d1_uop.rs1;
            fp_ra1 = d1_uop.rs2;
            fp_ra2 = d1_uop.rs3;
            fp_ra3 = d0_uop.rs2;
        end
    end

    nova_regfile u_rf (
        .clk        (clk),
        .n_rst      (n_rst),
        .int_raddr0 (d0_uop.rs1),
        .int_raddr1 (d0_uop.rs2),
        .int_raddr2 (d1_uop.rs1),
        .int_raddr3 (d1_uop.rs2),
        .int_rdata0 (rf_int_r0),
        .int_rdata1 (rf_int_r1),
        .int_rdata2 (rf_int_r2),
        .int_rdata3 (rf_int_r3),
        .int_we0    (wb_int_we0),
        .int_waddr0 (wb_int_rd0),
        .int_wdata0 (wb_int_wd0),
        .int_we1    (wb_int_we1),
        .int_waddr1 (wb_int_rd1),
        .int_wdata1 (wb_int_wd1),
        .int_we2    (wb_int_we2),
        .int_waddr2 (wb_int_rd2),
        .int_wdata2 (wb_int_wd2),
        .fp_raddr0  (fp_ra0),
        .fp_raddr1  (fp_ra1),
        .fp_raddr2  (fp_ra2),
        .fp_raddr3  (fp_ra3),
        .fp_rdata0  (rf_fp_r0),
        .fp_rdata1  (rf_fp_r1),
        .fp_rdata2  (rf_fp_r2),
        .fp_rdata3  (rf_fp_r3),
        .fp_we0     (wb_fp_we0),
        .fp_waddr0  (wb_fp_rd0),
        .fp_wdata0  (wb_fp_wd0),
        .fp_we1     (wb_fp_we1),
        .fp_waddr1  (wb_fp_rd1),
        .fp_wdata1  (wb_fp_wd1),
        .fp_we2     (wb_fp_we2),
        .fp_waddr2  (wb_fp_rd2),
        .fp_wdata2  (wb_fp_wd2)
    );

    // =========================================================================
    // Pipeline Registers (E1, M1, M2, W) & Multi-Cycle Unit State
    // =========================================================================
    typedef enum logic [2:0] {
        FWD_ORIG   = 3'd0,
        FWD_M1_1   = 3'd1,
        FWD_M1_0   = 3'd2,
        FWD_M2_1   = 3'd3,
        FWD_M2_0   = 3'd4,
        FWD_M2_LSU = 3'd5,
        FWD_W1     = 3'd6,
        FWD_W0     = 3'd7
    } fwd_int_t;

    typedef enum logic [2:0] {
        FFWD_ORIG   = 3'd0,
        FFWD_M2_LSU = 3'd1,
        FFWD_M2_FP  = 3'd2,
        FFWD_W1     = 3'd3,
        FFWD_W0     = 3'd4
    } fwd_fp_t;

    // Stage M1 late-ALU / late-branch forwarding select (resolves Load->ALU, Load->BR, ALU0->ALU1, ALU0->BR!)
    typedef enum logic [2:0] {
        LFWD_ORIG   = 3'd0,
        LFWD_M1_0   = 3'd1,
        LFWD_M2_1   = 3'd2,
        LFWD_M2_0   = 3'd3,
        LFWD_M2_LSU = 3'd4
    } late_fwd_t;

    // Keep 64-bit and 32-bit fields word-aligned at LSB
    typedef struct packed {
        logic             valid;
        logic             pred_taken;
        logic             btb_hit;
        logic             btb_way;
        logic [1:0]       prov;
        logic [1:0]       t0_cnt;
        logic [2:0]       t1_cnt;
        logic [2:0]       t2_cnt;
        logic [2:0]       t3_cnt;
        logic [GHR_W-1:0] ghr;
        logic [3:0]       ras_sp;
        nova_uop_t        uop;
        logic [31:0]      pred_target;
        logic [31:0]      raw_insn;
        logic [31:0]      pc;
        logic [31:0]      link_pc;
        logic [31:0]      pc_target;
        logic [31:0]      rs2_val;
        logic [31:0]      rs1_val;
        logic [63:0]      fs3_val;
        logic [63:0]      fs2_val;
        logic [63:0]      fs1_val;
    } e1_slot_t;

    typedef struct packed {
        logic        valid;
        logic        rd_we;
        logic        rd_is_fp;
        logic [4:0]  rd;
        logic        is_lsu;
        logic        is_lsu_load;
        logic        is_lsu_store;
        logic        is_lsu_atomic;
        lsu_op_t     lsu_op;
        logic        alu_ready;      // 1 = int_res is valid for E1 bypass!
        logic        is_fp_fast;
        logic        is_late_alu;
        logic        trap_valid;
        logic        is_mc_launched; // Completed by MUL/DIV/FMA/CVT/FDIV, counted on retire
        logic [31:0] trap_val;
        logic [31:0] trap_cause;
        logic [31:0] lsu_addr;
        logic [31:0] pc;
        logic [31:0] int_res;
    } m1_slot_t;

    e1_slot_t e1_0, e1_1;
    m1_slot_t m1_0, m1_1;
    m1_slot_t m2_0, m2_1;

    // Standalone replicated forwarding selects (Vivado ignores max_fanout on packed struct fields)
    (* max_fanout = 16 *) fwd_int_t e1_0_fwd_rs1;
    (* max_fanout = 16 *) fwd_int_t e1_0_fwd_rs2;
    (* max_fanout = 16 *) fwd_fp_t  e1_0_fwd_fs1;
    (* max_fanout = 16 *) fwd_fp_t  e1_0_fwd_fs2;
    (* max_fanout = 16 *) fwd_fp_t  e1_0_fwd_fs3;
    (* max_fanout = 16 *) fwd_int_t e1_1_fwd_rs1;
    (* max_fanout = 16 *) fwd_int_t e1_1_fwd_rs2;
    (* max_fanout = 16 *) fwd_fp_t  e1_1_fwd_fs1;
    (* max_fanout = 16 *) fwd_fp_t  e1_1_fwd_fs2;
    (* max_fanout = 16 *) fwd_fp_t  e1_1_fwd_fs3;

    // Dedicated pre-selected LSU address registers (1-fanout private forwarding mux right next to AGU!)
    (* max_fanout = 16 *) fwd_int_t e1_lsu_fwd_rs1;
    logic [31:0]                    e1_lsu_rs1_val;
    logic [31:0]                    e1_lsu_imm_r;
    lsu_op_t                        e1_lsu_op_r;
    logic                           e1_lsu_write_r;
    logic                           e1_lsu_atomic_r;

    // Pre-decoded 0-level E1 functional-unit slot flags (cuts E1 -> AGU/FPU/Branch muxes!)
    (* max_fanout = 16 *) logic e1_0_is_lsu_r;
    (* max_fanout = 16 *) logic e1_1_is_lsu_r;
    (* max_fanout = 16 *) logic e1_0_is_fp_r;
    (* max_fanout = 16 *) logic e1_1_is_fp_r;
    (* max_fanout = 16 *) logic e1_0_is_md_r;
    (* max_fanout = 16 *) logic e1_1_is_md_r;
    (* max_fanout = 16 *) logic e1_0_is_br_r;
    (* max_fanout = 16 *) logic e1_1_is_br_r;
    (* max_fanout = 16 *) logic e1_0_is_late_r;
    (* max_fanout = 16 *) logic e1_1_is_late_r;

    // Deferred M1 late-ALU / late-branch forward selects (0-level FFs in E1 & M1!)
    late_fwd_t e1_0_lfwd_rs1, e1_0_lfwd_rs2;
    late_fwd_t e1_1_lfwd_rs1, e1_1_lfwd_rs2;

    (* max_fanout = 16 *) late_fwd_t m1_0_lfwd_a, m1_0_lfwd_b;
    (* max_fanout = 16 *) late_fwd_t m1_1_lfwd_a, m1_1_lfwd_b;
    (* max_fanout = 16 *) alu_op_t   m1_0_late_op, m1_1_late_op;
    logic [31:0]                     m1_0_late_a,  m1_0_late_b;
    logic [31:0]                     m1_1_late_a,  m1_1_late_b;

    logic m1_any_trap_r;
    logic m2_has_lsu_r;
    logic m2_pre_trap_r;
    logic dcache_squash_r;

    // Registered FPU-fast outputs carried from M1 -> M2
    logic [63:0] m2_fpu_fp_res;
    logic [31:0] m2_fpu_int_res;
    logic [4:0]  m2_fpu_fflags;

    // Registered M1 branch resolution state (mispredict compare & next_pc computed in M1!)
    logic                     m1_br_v;
    logic                     m1_br_in_slot0;
    (* max_fanout = 16 *) logic m1_br_taken;
    logic                     m1_br_pred_taken;
    logic                     m1_br_is_cond;
    logic                     m1_br_is_rvc;
    logic [1:0]               m1_br_type;
    logic [31:0]              m1_br_pc;
    logic [31:0]              m1_br_target;
    logic [31:0]              m1_br_link_pc;
    logic [31:0]              m1_br_pred_target;
    logic                     m1_br_btb_hit;
    logic                     m1_br_btb_way;
    logic [1:0]               m1_br_prov;
    logic [1:0]               m1_br_t0_cnt;
    logic [2:0]               m1_br_t1_cnt;
    logic [2:0]               m1_br_t2_cnt;
    logic [2:0]               m1_br_t3_cnt;
    logic [GHR_W-1:0]         m1_br_ghr;
    logic [3:0]               m1_br_ras_sp;

    logic                     m1_br_mispredict_raw;
    logic [31:0]              m1_br_next_pc;
    logic                     m1_br_fire;
    (* max_fanout = 16 *) logic m1_br_mispredict_fire;

    // Multi-cycle scoreboards & registered E1/M1/M2 destination hazard masks
    // (replaces 5-bit register comparators & 20-term unit OR trees in Stage IS!)
    logic [31:0] int_mc_busy;
    logic [31:0] fp_mc_busy;
    logic [31:0] e1_int_raw_mask, e1_int_late_mask, e1_int_mc_mask, e1_int_all_mask;
    logic [31:0] e1_fp_mc_mask,   e1_fp_all_mask;
    logic [31:0] m1_int_raw_mask, m1_int_all_mask, m1_fp_all_mask;
    logic [31:0] m2_int_all_mask, m2_fp_all_mask;
    logic        e1_has_div_r, e1_has_mul_r, e1_has_cvt_int_r;
    logic        e1_has_cvt_fp_r, e1_has_cvt_any_r, e1_has_fma_r, e1_has_fdiv_r;
    logic        occ_fma_1_7_r, occ_fma_1_11_r, occ_cvt_1_4_r, occ_cvt_int_1_3_r;

    // Track in-flight multi-cycle unit counts so pipe_empty is exact
    logic        mul_s1_v, mul_s2_v;
    logic        div_busy;
    logic        cvt_s1_v, cvt_s2_v, cvt_s3_v, cvt_s4_v, cvt_s5_v;
    logic        cvt_s1_rfp, cvt_s2_rfp, cvt_s3_rfp;
    logic        fma_s1_v, fma_s2_v, fma_s3_v, fma_s4_v, fma_s5_v, fma_s6_v, fma_s7_v, fma_s8_v, fma_s9_v, fma_s10_v, fma_s11_v, fma_s12_v;
    logic        fdiv_busy;

    // Multi-cycle outputs
    logic        mul_out_valid;
    logic [31:0] mul_out_res;
    logic [4:0]  mul_out_rd;

    logic        div_in_ready;
    logic        div_out_valid;
    logic [31:0] div_out_res;
    logic [4:0]  div_out_rd;

    logic [63:0] fpu_fast_fp_res;
    logic [31:0] fpu_fast_int_res;
    logic [4:0]  fpu_fast_fflags;

    logic        cvt_out_valid;
    logic [63:0] cvt_out_fp;
    logic [31:0] cvt_out_int;
    logic [4:0]  cvt_out_fflags;
    logic [5:0]  cvt_out_tag; // {rd_is_fp, rd[4:0]}

    logic        fma_out_valid;
    logic [63:0] fma_out_res;
    logic [4:0]  fma_out_fflags;
    logic [4:0]  fma_out_rd;

    logic        fdiv_in_ready;
    logic        fdiv_out_valid;
    logic [63:0] fdiv_out_res;
    logic [4:0]  fdiv_out_fflags;
    logic [4:0]  fdiv_out_rd;

    logic        mc_fflags_we_r;
    logic [4:0]  mc_fflags_r;
    logic        mc_fp_dirty_r;

    logic mc_any_busy;
    assign mc_any_busy = (|int_mc_busy) || (|fp_mc_busy) || div_busy || fdiv_busy ||
                         mc_fflags_we_r || mc_fp_dirty_r ||
                         mul_s1_v || mul_s2_v || cvt_s1_v || cvt_s2_v || cvt_s3_v || cvt_s4_v || cvt_s5_v ||
                         fma_s1_v || fma_s2_v || fma_s3_v || fma_s4_v || fma_s5_v || fma_s6_v ||
                         fma_s7_v || fma_s8_v || fma_s9_v || fma_s10_v || fma_s11_v || fma_s12_v;

    logic pipe_empty;
    assign pipe_empty = !e1_0.valid && !e1_1.valid && !m1_0.valid && !m1_1.valid &&
                        !m2_0.valid && !m2_1.valid && !mc_any_busy;

    // Saved trap info while draining older multi-cycle ops before entering trap handler
    logic [31:0] drain_trap_pc;
    logic [31:0] drain_trap_cause;
    logic [31:0] drain_trap_val;

    // =========================================================================
    // Stage E1: Pre-Decoded FF Forwarding Muxes, Dual ALU, Branch, AGU, MC Launch
    // =========================================================================
    // Stage M2 forwards registered ALU/BRANCH/FPU-fast m2_*.int_res, pre-extended/NaN-boxed
    // dcache.resp_rdata (FWD_M2_LSU / FFWD_M2_LSU), and m2_fpu_fp_res (FFWD_M2_FP) as 0-level FFs!
    function automatic logic [31:0] mux_fwd_int(input fwd_int_t sel, input logic [31:0] orig);
        case (sel)
            FWD_M1_1:   return m1_1.int_res;
            FWD_M1_0:   return m1_0.int_res;
            FWD_M2_1:   return m2_1.int_res;
            FWD_M2_0:   return m2_0.int_res;
            FWD_M2_LSU: return dcache.resp_rdata[31:0];
            FWD_W1:     return wb_int_wd1;
            FWD_W0:     return wb_int_wd0;
            default:    return orig;
        endcase
    endfunction

    function automatic logic [63:0] mux_fwd_fp(input fwd_fp_t sel, input logic [63:0] orig);
        case (sel)
            FFWD_M2_LSU: return dcache.resp_rdata;
            FFWD_M2_FP:  return m2_fpu_fp_res;
            FFWD_W1:     return wb_fp_wd1;
            FFWD_W0:     return wb_fp_wd0;
            default:     return orig;
        endcase
    endfunction

    // Dedicated local forwarding mux copies prevent Vivado from sharing a single high-fanout
    // mux across u_alu0, u_alu1, AGU, and u_mul/u_div/u_fpu (cuts 1.27 ns fo=35 net on Path #1!)
    (* keep = "true" *) logic [31:0] e1_0_rs1_alu;
    (* keep = "true" *) logic [31:0] e1_0_rs2_alu;
    (* keep = "true" *) logic [31:0] e1_1_rs1_alu;
    (* keep = "true" *) logic [31:0] e1_1_rs2_alu;
    (* keep = "true" *) logic [31:0] e1_lsu_base_fwd;
    (* keep = "true" *) logic [31:0] e1_0_rs1, e1_0_rs2, e1_1_rs1, e1_1_rs2;
    logic [63:0] e1_0_fs1, e1_0_fs2, e1_0_fs3;
    logic [63:0] e1_1_fs1, e1_1_fs2, e1_1_fs3;

    assign e1_0_rs1_alu    = mux_fwd_int(e1_0_fwd_rs1,   e1_0.rs1_val);
    assign e1_0_rs2_alu    = mux_fwd_int(e1_0_fwd_rs2,   e1_0.rs2_val);
    assign e1_1_rs1_alu    = mux_fwd_int(e1_1_fwd_rs1,   e1_1.rs1_val);
    assign e1_1_rs2_alu    = mux_fwd_int(e1_1_fwd_rs2,   e1_1.rs2_val);
    assign e1_lsu_base_fwd = mux_fwd_int(e1_lsu_fwd_rs1, e1_lsu_rs1_val);

    assign e1_0_rs1 = mux_fwd_int(e1_0_fwd_rs1, e1_0.rs1_val);
    assign e1_0_rs2 = mux_fwd_int(e1_0_fwd_rs2, e1_0.rs2_val);
    assign e1_1_rs1 = mux_fwd_int(e1_1_fwd_rs1, e1_1.rs1_val);
    assign e1_1_rs2 = mux_fwd_int(e1_1_fwd_rs2, e1_1.rs2_val);

    assign e1_0_fs1 = mux_fwd_fp(e1_0_fwd_fs1, e1_0.fs1_val);
    assign e1_0_fs2 = mux_fwd_fp(e1_0_fwd_fs2, e1_0.fs2_val);
    assign e1_0_fs3 = mux_fwd_fp(e1_0_fwd_fs3, e1_0.fs3_val);
    assign e1_1_fs1 = mux_fwd_fp(e1_1_fwd_fs1, e1_1.fs1_val);
    assign e1_1_fs2 = mux_fwd_fp(e1_1_fwd_fs2, e1_1.fs2_val);
    assign e1_1_fs3 = mux_fwd_fp(e1_1_fwd_fs3, e1_1.fs3_val);

    // Dual ALUs (RV32I + Zba + Zbb + Zbkb + Zbs + Zicond + branch compare; Zbc CLMUL in u_mul!)
    // use_pc and use_imm for FU_ALU are folded into e1_0/e1_1.rs1_val/rs2_val at IS -> E1.
    logic [31:0] alu0_res;
    logic        alu0_br_taken;
    logic [31:0] alu1_res;
    logic        alu1_br_taken;

    nova_alu #(.WITH_CLMUL(0), .WITH_BRANCH(1)) u_alu0 (
        .alu_op       (e1_0.uop.alu_op),
        .br_op        (e1_0.uop.br_op),
        .a            (e1_0_rs1_alu),
        .b            (e1_0_rs2_alu),
        .result       (alu0_res),
        .branch_taken (alu0_br_taken)
    );

    nova_alu #(.WITH_CLMUL(0), .WITH_BRANCH(1)) u_alu1 (
        .alu_op       (e1_1.uop.alu_op),
        .br_op        (e1_1.uop.br_op),
        .a            (e1_1_rs1_alu),
        .b            (e1_1_rs2_alu),
        .result       (alu1_res),
        .branch_taken (alu1_br_taken)
    );

    // Branch/Jump Resolution in E1 (E1 computes ONLY taken & target using precomputed link_pc/pc_target;
    // mispredict compare and next_pc mux run in Stage M1 purely from 0-level FFs!)
    logic             e1_0_is_br, e1_1_is_br;
    logic             e1_br_any;
    logic [31:0]      e1_br_pc;
    logic [31:0]      e1_br_link_pc;
    logic             e1_br_is_rvc;
    logic             e1_br_is_cond;
    logic [1:0]       e1_br_type;
    logic             e1_br_taken;
    logic             e1_br_pred_taken;
    logic [31:0]      e1_br_target;
    logic [31:0]      e1_br_pred_target;
    logic             e1_br_btb_hit;
    logic             e1_br_btb_way;
    logic [1:0]       e1_br_prov;
    logic [1:0]       e1_br_t0_cnt;
    logic [2:0]       e1_br_t1_cnt;
    logic [2:0]       e1_br_t2_cnt;
    logic [2:0]       e1_br_t3_cnt;
    logic [GHR_W-1:0] e1_br_ghr;
    logic [3:0]       e1_br_ras_sp;

    assign e1_0_is_br = e1_0_is_br_r;
    assign e1_1_is_br = e1_1_is_br_r;
    assign e1_br_any  = e1_0_is_br_r || e1_1_is_br_r;

    always_comb begin
        logic [31:0] jalr_base;
        logic [31:0] jalr_imm;
        logic [31:0] jalr_tgt;
        logic [31:0] pc_tgt;
        logic        is_jalr;

        if (e1_0_is_br) begin
            e1_br_pc          = e1_0.pc;
            e1_br_link_pc     = e1_0.link_pc;
            pc_tgt            = e1_0.pc_target;
            e1_br_is_rvc      = e1_0.uop.is_compressed;
            e1_br_is_cond     = e1_0.uop.is_branch;
            e1_br_type        = classify_br_type(e1_0.uop);
            e1_br_taken       = e1_0.uop.is_jump || alu0_br_taken;
            is_jalr           = (e1_0.uop.br_op == BR_JALR);
            jalr_base         = e1_0_rs1;
            jalr_imm          = e1_0.uop.imm;
            e1_br_pred_taken  = e1_0.pred_taken;
            e1_br_pred_target = e1_0.pred_target;
            e1_br_btb_hit     = e1_0.btb_hit;
            e1_br_btb_way     = e1_0.btb_way;
            e1_br_prov        = e1_0.prov;
            e1_br_t0_cnt      = e1_0.t0_cnt;
            e1_br_t1_cnt      = e1_0.t1_cnt;
            e1_br_t2_cnt      = e1_0.t2_cnt;
            e1_br_t3_cnt      = e1_0.t3_cnt;
            e1_br_ghr         = e1_0.ghr;
            e1_br_ras_sp      = e1_0.ras_sp;
        end
        else begin
            e1_br_pc          = e1_1.pc;
            e1_br_link_pc     = e1_1.link_pc;
            pc_tgt            = e1_1.pc_target;
            e1_br_is_rvc      = e1_1.uop.is_compressed;
            e1_br_is_cond     = e1_1.uop.is_branch;
            e1_br_type        = classify_br_type(e1_1.uop);
            e1_br_taken       = e1_1.uop.is_jump || alu1_br_taken;
            is_jalr           = (e1_1.uop.br_op == BR_JALR);
            jalr_base         = e1_1_rs1;
            jalr_imm          = e1_1.uop.imm;
            e1_br_pred_taken  = e1_1.pred_taken;
            e1_br_pred_target = e1_1.pred_target;
            e1_br_btb_hit     = e1_1.btb_hit;
            e1_br_btb_way     = e1_1.btb_way;
            e1_br_prov        = e1_1.prov;
            e1_br_t0_cnt      = e1_1.t0_cnt;
            e1_br_t1_cnt      = e1_1.t1_cnt;
            e1_br_t2_cnt      = e1_1.t2_cnt;
            e1_br_t3_cnt      = e1_1.t3_cnt;
            e1_br_ghr         = e1_1.ghr;
            e1_br_ras_sp      = e1_1.ras_sp;
        end

        jalr_tgt     = jalr_base + jalr_imm;
        e1_br_target = is_jalr ? {jalr_tgt[31:1], 1'b0} : pc_tgt;
    end

    // E1 AGU & D-cache Request (dcache.req_valid gated by !m2_stall so PIPE_MODE never double-fires!)
    logic        e1_0_is_lsu, e1_1_is_lsu;
    logic        e1_lsu_any;
    logic        e1_lsu_valid;
    logic        e1_lsu_dc_req;
    logic [31:0] e1_lsu_addr;
    lsu_op_t     e1_lsu_op;
    logic        e1_lsu_write;
    logic        e1_lsu_atomic;
    logic [63:0] e1_lsu_wdata;
    logic        e1_lsu_misalign;
    logic        e1_lsu_fire;

    assign e1_0_is_lsu = e1_0_is_lsu_r;
    assign e1_1_is_lsu = e1_1_is_lsu_r;
    assign e1_lsu_any  = e1_0_is_lsu_r || e1_1_is_lsu_r;

    always_comb begin
        e1_lsu_valid    = e1_lsu_any && !m2_stall && !m2_any_trap && !m1_any_trap_r &&
                          !m1_br_mispredict_fire && (sys_state == ST_RUN);
        e1_lsu_addr     = e1_lsu_base_fwd + e1_lsu_imm_r;
        e1_lsu_op       = e1_lsu_op_r;
        e1_lsu_write    = e1_lsu_write_r;
        e1_lsu_atomic   = e1_lsu_atomic_r;
        if (e1_0_is_lsu_r) begin
            e1_lsu_wdata = e1_0.uop.rs2_is_fp ? e1_0_fs2 : {32'd0, e1_0_rs2};
        end
        else begin
            e1_lsu_wdata = e1_1.uop.rs2_is_fp ? e1_1_fs2 : {32'd0, e1_1_rs2};
        end
        e1_lsu_misalign = e1_lsu_any && lsu_misaligned(e1_lsu_op_r, e1_lsu_addr);
        e1_lsu_dc_req   = e1_lsu_valid && !e1_lsu_misalign;
        e1_lsu_fire     = e1_lsu_valid && !e1_lsu_misalign;
    end

    // Drive nova_dcache Port 0 (Port 1 unused on nova_lite)
    assign dcache.req_valid   = e1_lsu_dc_req;
    assign dcache.req_write   = e1_lsu_write;
    assign dcache.req_atomic  = e1_lsu_atomic;
    assign dcache.req_lsu_op  = e1_lsu_op;
    assign dcache.req_addr    = e1_lsu_addr;
    assign dcache.req_size    = lsu_size_of(e1_lsu_op);
    assign dcache.req_wdata   = e1_lsu_wdata;
    assign dcache.squash_miss = dcache_squash_r;
    assign dcache.fence_req   = (sys_state == ST_FENCE) && !fence_clean_r;
    assign dcache.clean_req   = (sys_state == ST_FENCE_I_DC) || ((sys_state == ST_FENCE) && fence_clean_r);
    assign dcache.halt_req    = (sys_state == ST_HALT_FLUSH) || (sys_state == ST_HALTED);
    assign dcache.req2_valid  = 1'b0;
    assign dcache.req2_addr   = 32'd0;
    assign dcache.req2_size   = 2'd0;

    // Stall E1 if we have an LSU op while dcache.req_ready == 0 (decoupled from e1_lsu_misalign!)
    logic e1_lsu_wait_ready;
    assign e1_lsu_wait_ready = e1_lsu_valid && !dcache.req_ready;

    // Select single MUL/DIV/FPU source across e1_0 and e1_1 (at most 1 per cycle!)
    logic        e1_md_slot0;
    logic        e1_mul_fire, e1_div_fire;
    md_op_t      e1_md_op;
    logic [31:0] e1_md_a, e1_md_b;
    logic [4:0]  e1_md_rd;

    logic        e1_fp_slot0;
    logic        e1_fpu_fast_v, e1_cvt_fire, e1_fma_fire, e1_fdiv_fire;
    fpu_op_t     e1_fp_op;
    logic        e1_fp_double;
    logic [2:0]  e1_fp_rm;
    logic [63:0] e1_fp_a, e1_fp_b, e1_fp_c;
    logic [31:0] e1_fp_rs1, e1_fp_rs2;
    logic [4:0]  e1_fp_fli_idx;
    logic [4:0]  e1_fp_rd;
    logic        e1_fp_rd_is_fp;

    (* max_fanout = 32 *) logic e1_advance;
    assign e1_advance = !m2_stall && !e1_lsu_wait_ready && !m2_any_trap && !m1_any_trap_r &&
                        !m1_br_mispredict_fire && (sys_state == ST_RUN);

    always_comb begin
        e1_md_slot0 = e1_0_is_md_r;
        if (e1_0_is_md_r) begin
            e1_md_op = e1_0.uop.md_op;
            e1_md_a  = e1_0_rs1;
            e1_md_b  = e1_0_rs2;
            e1_md_rd = e1_0.uop.rd;
            e1_mul_fire = e1_advance && (e1_0.uop.fu == FU_MUL);
            e1_div_fire = e1_advance && (e1_0.uop.fu == FU_DIV);
        end
        else begin
            e1_md_op = e1_1.uop.md_op;
            e1_md_a  = e1_1_rs1;
            e1_md_b  = e1_1_rs2;
            e1_md_rd = e1_1.uop.rd;
            e1_mul_fire = e1_advance && e1_1_is_md_r && (e1_1.uop.fu == FU_MUL);
            e1_div_fire = e1_advance && e1_1_is_md_r && (e1_1.uop.fu == FU_DIV);
        end

        e1_fp_slot0 = e1_0_is_fp_r;
        if (e1_0_is_fp_r) begin
            e1_fp_op       = e1_0.uop.fpu_op;
            e1_fp_double   = e1_0.uop.fp_double;
            e1_fp_rm       = e1_0.uop.fp_rm;
            e1_fp_a        = e1_0_fs1;
            e1_fp_b        = e1_0_fs2;
            e1_fp_c        = e1_0_fs3;
            e1_fp_rs1      = e1_0_rs1;
            e1_fp_rs2      = e1_0_rs2;
            e1_fp_fli_idx  = e1_0.uop.rs1;
            e1_fp_rd       = e1_0.uop.rd;
            e1_fp_rd_is_fp = e1_0.uop.rd_is_fp;
            e1_fpu_fast_v  = e1_0.uop.fu == FU_FP_FAST;
            e1_cvt_fire    = e1_advance && (e1_0.uop.fu == FU_FP_CVT);
            e1_fma_fire    = e1_advance && (e1_0.uop.fu == FU_FP_FMA);
            e1_fdiv_fire   = e1_advance && (e1_0.uop.fu == FU_FP_DIV);
        end
        else begin
            e1_fp_op       = e1_1.uop.fpu_op;
            e1_fp_double   = e1_1.uop.fp_double;
            e1_fp_rm       = e1_1.uop.fp_rm;
            e1_fp_a        = e1_1_fs1;
            e1_fp_b        = e1_1_fs2;
            e1_fp_c        = e1_1_fs3;
            e1_fp_rs1      = e1_1_rs1;
            e1_fp_rs2      = e1_1_rs2;
            e1_fp_fli_idx  = e1_1.uop.rs1;
            e1_fp_rd       = e1_1.uop.rd;
            e1_fp_rd_is_fp = e1_1.uop.rd_is_fp;
            e1_fpu_fast_v  = e1_1_is_fp_r && (e1_1.uop.fu == FU_FP_FAST);
            e1_cvt_fire    = e1_advance && e1_1_is_fp_r && (e1_1.uop.fu == FU_FP_CVT);
            e1_fma_fire    = e1_advance && e1_1_is_fp_r && (e1_1.uop.fu == FU_FP_FMA);
            e1_fdiv_fire   = e1_advance && e1_1_is_fp_r && (e1_1.uop.fu == FU_FP_DIV);
        end
    end

    // Instantiate MUL, DIV, and Unified FPU (never flushed mid-flight; older ops drain before traps!)
    nova_mul #(.TAG_W(5)) u_mul (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (1'b0),
        .in_valid   (e1_mul_fire),
        .in_op      (e1_md_op),
        .in_a       (e1_md_a),
        .in_b       (e1_md_b),
        .in_tag     (e1_md_rd),
        .out_valid  (mul_out_valid),
        .out_result (mul_out_res),
        .out_tag    (mul_out_rd)
    );

    nova_div #(.TAG_W(5)) u_div (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (1'b0),
        .in_valid   (e1_div_fire),
        .in_ready   (div_in_ready),
        .in_op      (e1_md_op),
        .in_a       (e1_md_a),
        .in_b       (e1_md_b),
        .in_tag     (e1_md_rd),
        .out_valid  (div_out_valid),
        .out_result (div_out_res),
        .out_tag    (div_out_rd)
    );

    nova_fpu #(.TAG_W(6), .FAST_PIPE(1'b1)) u_fpu (
        .clk            (clk),
        .n_rst          (n_rst),
        .flush          (1'b0),
        .fast_en        (e1_advance),
        .fast_op        (e1_fp_op),
        .fast_double    (e1_fp_double),
        .fast_fs1       (e1_fp_a),
        .fast_fs2       (e1_fp_b),
        .fast_rs1       (e1_fp_rs1),
        .fast_rs2       (e1_fp_rs2),
        .fast_fli_idx   (e1_fp_fli_idx),
        .fast_fp_res    (fpu_fast_fp_res),
        .fast_int_res   (fpu_fast_int_res),
        .fast_fflags    (fpu_fast_fflags),
        .cvt_valid      (e1_cvt_fire),
        .cvt_op         (e1_fp_op),
        .cvt_double     (e1_fp_double),
        .cvt_rm         (e1_fp_rm),
        .cvt_fs1        (e1_fp_a),
        .cvt_rs1        (e1_fp_rs1),
        .cvt_tag        ({e1_fp_rd_is_fp, e1_fp_rd}),
        .cvt_out_valid  (cvt_out_valid),
        .cvt_out_fp     (cvt_out_fp),
        .cvt_out_int    (cvt_out_int),
        .cvt_out_fflags (cvt_out_fflags),
        .cvt_out_tag    (cvt_out_tag),
        .fma_valid      (e1_fma_fire),
        .fma_op         (e1_fp_op),
        .fma_double     (e1_fp_double),
        .fma_rm         (e1_fp_rm),
        .fma_a          (e1_fp_a),
        .fma_b          (e1_fp_b),
        .fma_c          (e1_fp_c),
        .fma_tag        ({1'b1, e1_fp_rd}),
        .fma_out_valid  (fma_out_valid),
        .fma_out_res    (fma_out_res),
        .fma_out_fflags (fma_out_fflags),
        .fma_out_tag    (fma_tag_unused_msb_pack),
        .div_valid      (e1_fdiv_fire),
        .div_ready      (fdiv_in_ready),
        .div_op         (e1_fp_op),
        .div_double     (e1_fp_double),
        .div_rm         (e1_fp_rm),
        .div_a          (e1_fp_a),
        .div_b          (e1_fp_b),
        .div_tag        ({1'b1, e1_fp_rd}),
        .div_out_valid  (fdiv_out_valid),
        .div_out_res    (fdiv_out_res),
        .div_out_fflags (fdiv_out_fflags),
        .div_out_tag    (fdiv_tag_unused_msb_pack)
    );

    logic [5:0] fma_tag_unused_msb_pack;
    logic [5:0] fdiv_tag_unused_msb_pack;
    assign fma_out_rd  = fma_tag_unused_msb_pack[4:0];
    assign fdiv_out_rd = fdiv_tag_unused_msb_pack[4:0];

    // =========================================================================
    // Stage M1 (Branch Resolve & D-Cache Lookup) / Stage M2 (D-Cache Resp, Trap & Commit)
    // =========================================================================
    assign m2_stall = m2_has_lsu_r && !dcache.resp_valid;

    // Detect M2 synchronous trap (misaligned from E1 or bus access fault from dcache)
    logic        m2_0_fault;
    logic        m2_1_fault;
    logic [31:0] m2_0_fault_cause, m2_1_fault_cause;
    logic [31:0] m2_0_fault_val,   m2_1_fault_val;
    logic        m2_any_trap;
    logic [31:0] m2_trap_pc, m2_trap_cause, m2_trap_val;

    assign m2_any_trap = m2_pre_trap_r || (m2_has_lsu_r && dcache.resp_fault);

    always_comb begin
        m2_0_fault       = 1'b0;
        m2_0_fault_cause = 32'd0;
        m2_0_fault_val   = 32'd0;
        if (m2_0.valid) begin
            if (m2_0.trap_valid) begin
                m2_0_fault       = 1'b1;
                m2_0_fault_cause = m2_0.trap_cause;
                m2_0_fault_val   = m2_0.trap_val;
            end
            else if (m2_0.is_lsu && dcache.resp_fault) begin
                m2_0_fault       = 1'b1;
                m2_0_fault_cause = (m2_0.is_lsu_store || (m2_0.is_lsu_atomic && m2_0.lsu_op != LSU_LR)) ?
                                   CAUSE_STORE_ACCESS_FAULT : CAUSE_LOAD_ACCESS_FAULT;
                m2_0_fault_val   = m2_0.lsu_addr;
            end
        end

        m2_1_fault       = 1'b0;
        m2_1_fault_cause = 32'd0;
        m2_1_fault_val   = 32'd0;
        if (m2_1.valid && !m2_0_fault) begin
            if (m2_1.trap_valid) begin
                m2_1_fault       = 1'b1;
                m2_1_fault_cause = m2_1.trap_cause;
                m2_1_fault_val   = m2_1.trap_val;
            end
            else if (m2_1.is_lsu && dcache.resp_fault) begin
                m2_1_fault       = 1'b1;
                m2_1_fault_cause = (m2_1.is_lsu_store || (m2_1.is_lsu_atomic && m2_1.lsu_op != LSU_LR)) ?
                                   CAUSE_STORE_ACCESS_FAULT : CAUSE_LOAD_ACCESS_FAULT;
                m2_1_fault_val   = m2_1.lsu_addr;
            end
        end

        if (m2_0_fault) begin
            m2_trap_pc    = m2_0.pc;
            m2_trap_cause = m2_0_fault_cause;
            m2_trap_val   = m2_0_fault_val;
        end
        else begin
            m2_trap_pc    = m2_1.pc;
            m2_trap_cause = m2_1_fault_cause;
            m2_trap_val   = m2_1_fault_val;
        end
    end

    // Stage M1 Late-ALU Execution (eliminates Load->ALU and ALU0->ALU1 bubbles, isolated in M1->M2!)
    function automatic logic [31:0] mux_lfwd_int(input late_fwd_t sel, input logic [31:0] orig);
        case (sel)
            LFWD_M1_0:   return m1_0.int_res;
            LFWD_M2_1:   return m2_1.int_res;
            LFWD_M2_0:   return m2_0.int_res;
            LFWD_M2_LSU: return dcache.resp_rdata[31:0];
            default:     return orig;
        endcase
    endfunction

    (* keep = "true" *) logic [31:0] m1_0_late_op_a, m1_0_late_op_b;
    (* keep = "true" *) logic [31:0] m1_1_late_op_a, m1_1_late_op_b;
    logic [31:0] m1_late_alu0_res;
    logic [31:0] m1_late_alu1_res;

    assign m1_0_late_op_a = mux_lfwd_int(m1_0_lfwd_a, m1_0_late_a);
    assign m1_0_late_op_b = mux_lfwd_int(m1_0_lfwd_b, m1_0_late_b);
    assign m1_1_late_op_a = mux_lfwd_int(m1_1_lfwd_a, m1_1_late_a);
    assign m1_1_late_op_b = mux_lfwd_int(m1_1_lfwd_b, m1_1_late_b);

    nova_alu #(.WITH_CLMUL(0), .WITH_BRANCH(0)) u_late_alu0 (
        .alu_op       (m1_0_late_op),
        .br_op        (BR_NONE),
        .a            (m1_0_late_op_a),
        .b            (m1_0_late_op_b),
        .result       (m1_late_alu0_res),
        .branch_taken ()
    );

    nova_alu #(.WITH_CLMUL(0), .WITH_BRANCH(0)) u_late_alu1 (
        .alu_op       (m1_1_late_op),
        .br_op        (BR_NONE),
        .a            (m1_1_late_op_a),
        .b            (m1_1_late_op_b),
        .result       (m1_late_alu1_res),
        .branch_taken ()
    );

    // Stage M1 branch mispredict & redirect (100% from 0-level registered E1 branch results!)
    assign m1_br_mispredict_raw  = (m1_br_taken != m1_br_pred_taken) ||
                                   (m1_br_taken && (m1_br_target[31:1] != m1_br_pred_target[31:1]));
    assign m1_br_next_pc         = m1_br_taken ? m1_br_target : m1_br_link_pc;
    assign m1_br_fire            = m1_br_v && !m2_stall && !m2_any_trap && !(m1_0.valid && m1_0.trap_valid);
    assign m1_br_mispredict_fire = m1_br_fire && m1_br_mispredict_raw;

    // Commit eligibility in M2 (Slot-0 branch mispredict already squashed m2_1.valid on M1 -> M2!)
    logic m2_0_commit;
    logic m2_1_commit;
    assign m2_0_commit = m2_0.valid && !m2_stall && !m2_0_fault;
    assign m2_1_commit = m2_1.valid && !m2_stall && !m2_0_fault && !m2_1_fault;

    // =========================================================================
    // Stage W (Registered Writeback Outputs from M2 + Pipelined Multi-Cycle WB)
    // =========================================================================
    (* max_fanout = 16 *) logic       w_l0_int_we;
    (* max_fanout = 16 *) logic       w_l1_int_we;
    (* max_fanout = 16 *) logic [4:0] w_l0_int_rd;
    (* max_fanout = 16 *) logic [4:0] w_l1_int_rd;
    logic [31:0]                      w_l0_int_wd, w_l1_int_wd;
    (* max_fanout = 16 *) logic       w_l0_fp_we;
    (* max_fanout = 16 *) logic       w_l1_fp_we;
    (* max_fanout = 16 *) logic [4:0] w_l0_fp_rd;
    (* max_fanout = 16 *) logic [4:0] w_l1_fp_rd;
    logic [63:0]                      w_l0_fp_wd,  w_l1_fp_wd;
    logic [1:0]  w_m2_retire_cnt;
    logic        w_m2_fp_dirty;
    logic        w_m2_fflags_we;
    logic [4:0]  w_m2_fflags;

    // CSR direct WB port (only fires when pipe_empty, so zero conflict on Port 0!)
    logic        sys_csr_valid;
    logic        sys_csr_ok_we;
    logic [4:0]  sys_csr_rd;
    logic [31:0] sys_csr_wdata;
    logic        sys_retire_1;
    logic        sys_trap_take;
    logic [31:0] sys_trap_pc;
    logic [31:0] sys_trap_cause;
    logic [31:0] sys_trap_val;
    logic        sys_mret_take;

    // Multi-cycle Int & FP completions (mutually exclusive -> flat OR/one-hot muxes!)
    (* max_fanout = 16 *) logic       mc_int_we;
    (* max_fanout = 16 *) logic [4:0] mc_int_rd;
    logic [31:0]                      mc_int_wd;
    (* max_fanout = 16 *) logic       mc_fp_we;
    (* max_fanout = 16 *) logic [4:0] mc_fp_rd;
    logic [63:0]                      mc_fp_wd;
    logic                             mc_fflags_we;
    logic [4:0]                       mc_fflags;

    always_comb begin
        logic cvt_int_v;
        logic cvt_fp_v;

        cvt_int_v    = cvt_out_valid && !cvt_out_tag[5];
        cvt_fp_v     = cvt_out_valid &&  cvt_out_tag[5];

        mc_int_rd    = (mul_out_valid ? mul_out_rd       : 5'd0) |
                       (div_out_valid ? div_out_rd       : 5'd0) |
                       (cvt_int_v     ? cvt_out_tag[4:0] : 5'd0);
        mc_int_wd    = (mul_out_valid ? mul_out_res : 32'd0) |
                       (div_out_valid ? div_out_res : 32'd0) |
                       (cvt_int_v     ? cvt_out_int : 32'd0);
        mc_int_we    = (mul_out_valid || div_out_valid || cvt_int_v) && (mc_int_rd != 5'd0);

        mc_fp_we     = fma_out_valid || cvt_fp_v || fdiv_out_valid;
        mc_fp_rd     = (fma_out_valid  ? fma_out_rd       : 5'd0) |
                       (cvt_fp_v       ? cvt_out_tag[4:0] : 5'd0) |
                       (fdiv_out_valid ? fdiv_out_rd      : 5'd0);
        mc_fp_wd     = (fma_out_valid  ? fma_out_res  : 64'd0) |
                       (cvt_fp_v       ? cvt_out_fp   : 64'd0) |
                       (fdiv_out_valid ? fdiv_out_res : 64'd0);
        mc_fflags_we = fma_out_valid || cvt_out_valid || fdiv_out_valid;
        mc_fflags    = (fma_out_valid  ? fma_out_fflags  : 5'd0) |
                       (cvt_out_valid  ? cvt_out_fflags  : 5'd0) |
                       (fdiv_out_valid ? fdiv_out_fflags : 5'd0);
    end

    // Drive Register File Write Ports (100% registered from W / multi-cycle -> zero comb loops!)
    assign wb_int_we0 = w_l0_int_we;
    assign wb_int_rd0 = w_l0_int_rd;
    assign wb_int_wd0 = w_l0_int_wd;

    assign wb_int_we1 = w_l1_int_we;
    assign wb_int_rd1 = w_l1_int_rd;
    assign wb_int_wd1 = w_l1_int_wd;

    assign wb_int_we2 = mc_int_we;
    assign wb_int_rd2 = mc_int_rd;
    assign wb_int_wd2 = mc_int_wd;

    assign wb_fp_we0  = w_l0_fp_we;
    assign wb_fp_rd0  = w_l0_fp_rd;
    assign wb_fp_wd0  = w_l0_fp_wd;

    assign wb_fp_we1  = w_l1_fp_we;
    assign wb_fp_rd1  = w_l1_fp_rd;
    assign wb_fp_wd1  = w_l1_fp_wd;

    assign wb_fp_we2  = mc_fp_we;
    assign wb_fp_rd2  = mc_fp_rd;
    assign wb_fp_wd2  = mc_fp_wd;

    // Retire count & FP dirty/fflags to CSR
    logic [2:0] total_retire_cnt;
    assign total_retire_cnt = {1'b0, w_m2_retire_cnt} + {2'b00, sys_retire_1};

    // =========================================================================
    // CSR File Instance
    // =========================================================================
    nova_csr #(
        .HART_ID          (HART_ID),
        .MISA_EXT         (NOVA_MISA_EXT),
        .MAX_RETIRE       (3),
        .REGISTERED_WRITE (1'b1)
    ) u_csr (
        .clk           (clk),
        .n_rst         (n_rst),
        .soft_irq      (soft_irq),
        .timer_irq     (timer_irq),
        .external_irq  (external_irq),
        .wb_err_pulse  (dcache.wb_failed),
        .wb_err_line   (dcache.wb_failed_line),
        .retire_count  (total_retire_cnt),
        .fp_dirty_set  (w_m2_fp_dirty || mc_fp_dirty_r),
        .fflags_we     (w_m2_fflags_we || mc_fflags_we_r),
        .fflags_set    ((w_m2_fflags_we ? w_m2_fflags : 5'd0) | (mc_fflags_we_r ? mc_fflags_r : 5'd0)),
        .csr_valid     (sys_csr_valid),
        .csr_op        (sys_uop_r.sys_op),
        .csr_addr      (sys_uop_r.csr_addr),
        .csr_rs1       (sys_uop_r.rs1),
        .csr_wdata     (sys_csr_wdata),
        .csr_rdata     (csr_rdata),
        .csr_illegal   (csr_illegal),
        .trap_take     (sys_trap_take),
        .trap_pc       (sys_trap_pc),
        .trap_cause    (sys_trap_cause),
        .trap_val      (sys_trap_val),
        .mret_take     (sys_mret_take),
        .mtvec_out     (csr_mtvec),
        .mepc_out      (csr_mepc),
        .fs_off        (csr_fs_off),
        .fcsr_frm      (csr_frm),
        .mie_global    (csr_mie_global),
        .mie_any_local (csr_mie_any_local),
        .wfi_wake      (csr_wfi_wake),
        .irq_pending   (csr_irq_pending),
        .irq_cause     (csr_irq_cause),
        .irq_tval      (csr_irq_tval)
    );

    // =========================================================================
    // Stage IS Hazard Checks (1-LUT 32b Bitmasks), Dual-Issue Pairing & Sys Ctrl
    // =========================================================================
    // Loads and FPU-fast forward from Stage M2 -> E1 (2-cycle latency!), so RAW stalls only on E1
    // non-ALU producers and in-flight multi-cycle scoreboards (MC ops are already set in *_mc_busy).
    logic [31:0] int_raw_busy, fp_raw_busy;
    logic [31:0] int_waw_nonmc, int_waw_mc;
    logic [31:0] fp_waw_nonmc,  fp_waw_mc;
    logic        unit_haz_div, unit_haz_fdiv, unit_haz_mul;
    logic        unit_haz_cvt_int, unit_haz_cvt_fp, unit_haz_fma;

    assign int_raw_busy  = (e1_int_raw_mask | int_mc_busy) & 32'hffff_fffe;
    assign fp_raw_busy   = e1_fp_all_mask | fp_mc_busy;
    assign int_waw_nonmc = (e1_int_mc_mask | int_mc_busy) & 32'hffff_fffe;
    assign int_waw_mc    = (e1_int_all_mask | m1_int_all_mask | m2_int_all_mask | int_mc_busy) & 32'hffff_fffe;
    assign fp_waw_nonmc  = e1_fp_mc_mask | fp_mc_busy;
    assign fp_waw_mc     = e1_fp_all_mask | m1_fp_all_mask | m2_fp_all_mask | fp_mc_busy;

    // Each unit_haz_* is a single 1-LUT6 expression from local registered occupancy flags!
    assign unit_haz_div     = div_busy || mul_s1_v || occ_cvt_1_4_r ||
                              e1_has_div_r || e1_has_mul_r || e1_has_cvt_int_r;
    assign unit_haz_fdiv    = fdiv_busy || occ_fma_1_11_r || occ_cvt_1_4_r ||
                              e1_has_fdiv_r || e1_has_fma_r || e1_has_cvt_any_r;
    assign unit_haz_mul     = div_busy || occ_cvt_int_1_3_r || e1_has_div_r || e1_has_cvt_int_r;
    assign unit_haz_cvt_int = div_busy || e1_has_div_r;
    assign unit_haz_cvt_fp  = occ_fma_1_7_r || fdiv_busy || e1_has_fma_r || e1_has_fdiv_r;
    assign unit_haz_fma     = fdiv_busy || e1_has_fdiv_r;

    function automatic logic uop_has_hazard(
        input nova_uop_t u,
        input logic      is_mc,
        input logic      can_late
    );
        logic rs1_int_h, rs2_int_h;
        logic rs1_fp_h,  rs2_fp_h, rs3_fp_h;
        logic rd_int_h,  rd_fp_h;
        logic unit_h;

        // Direct 5-bit indexing maps to 1-SLICEM Artix-7 32:1 muxes (LUT6+MUXF7+MUXF8 = ~0.9 ns),
        // cutting uop_has_hazard from 10 LUTs + fo=63 down to 4 LUTs!
        rs1_int_h = u.rs1_used && !u.rs1_is_fp && (can_late ? int_waw_nonmc[u.rs1] : int_raw_busy[u.rs1]);
        rs2_int_h = u.rs2_used && !u.rs2_is_fp && (can_late ? int_waw_nonmc[u.rs2] : int_raw_busy[u.rs2]);
        rs1_fp_h  = u.rs1_used &&  u.rs1_is_fp && fp_raw_busy[u.rs1];
        rs2_fp_h  = u.rs2_used &&  u.rs2_is_fp && fp_raw_busy[u.rs2];
        rs3_fp_h  = u.rs3_used && fp_raw_busy[u.rs3];
        rd_int_h  = u.rd_we && !u.rd_is_fp && (is_mc ? int_waw_mc[u.rd] : int_waw_nonmc[u.rd]);
        rd_fp_h   = u.rd_we &&  u.rd_is_fp && (is_mc ? fp_waw_mc[u.rd]  : fp_waw_nonmc[u.rd]);
        case (u.fu)
            FU_DIV:    unit_h = unit_haz_div;
            FU_FP_DIV: unit_h = unit_haz_fdiv;
            FU_MUL:    unit_h = unit_haz_mul;
            FU_FP_CVT: unit_h = u.rd_is_fp ? unit_haz_cvt_fp : unit_haz_cvt_int;
            FU_FP_FMA: unit_h = unit_haz_fma;
            default:   unit_h = 1'b0;
        endcase
        return rs1_int_h || rs2_int_h || rs1_fp_h || rs2_fp_h || rs3_fp_h || rd_int_h || rd_fp_h || unit_h;
    endfunction

    logic d0_is_special;
    logic d1_is_special;
    assign d0_is_special = d0_fq.fault || d0_uop.illegal || d0_uop.serializing || d0_uop.is_atomic;
    assign d1_is_special = d1_fq.fault || d1_uop.illegal || d1_uop.serializing || d1_uop.is_atomic;

    // Pre-compute late-execution eligibility and M1 late-forwarding selects in Stage IS
    logic      d0_can_late, d1_can_late;
    logic      d0_early_int_we;
    late_fwd_t d0_lfwd_rs1, d0_lfwd_rs2;
    late_fwd_t d1_lfwd_rs1, d1_lfwd_rs2;
    logic      d0_is_late,  d1_is_late;

    logic e1_0_to_m2_late, e1_1_to_m2_late;
    assign e1_0_to_m2_late = e1_0.valid && e1_0.uop.rd_we && !e1_0.uop.rd_is_fp && (e1_0.uop.rd != 5'd0) &&
                             ((e1_0.uop.fu == FU_LSU) || (e1_0.uop.fu == FU_FP_FAST) || e1_0_is_late_r);
    assign e1_1_to_m2_late = e1_1.valid && e1_1.uop.rd_we && !e1_1.uop.rd_is_fp && (e1_1.uop.rd != 5'd0) &&
                             ((e1_1.uop.fu == FU_LSU) || (e1_1.uop.fu == FU_FP_FAST) || e1_1_is_late_r);

    function automatic late_fwd_t calc_lfwd_e1(input logic [4:0] r);
        if (r == 5'd0) begin
            return LFWD_ORIG;
        end
        else if (e1_1_to_m1 && (e1_1.uop.rd == r)) begin
            return LFWD_ORIG;
        end
        else if (e1_1_to_m2_late && (e1_1.uop.rd == r)) begin
            return e1_1_is_lsu_r ? LFWD_M2_LSU : LFWD_M2_1;
        end
        else if (e1_0_to_m1 && (e1_0.uop.rd == r)) begin
            return LFWD_ORIG;
        end
        else if (e1_0_to_m2_late && (e1_0.uop.rd == r)) begin
            return e1_0_is_lsu_r ? LFWD_M2_LSU : LFWD_M2_0;
        end
        else begin
            return LFWD_ORIG;
        end
    endfunction

    assign d0_can_late     = d0_can_late_r;
    assign d1_can_late     = d1_can_late_r;
    assign d0_lfwd_rs1     = (d0_can_late && d0_uop.rs1_used && !d0_uop.rs1_is_fp && !d0_uop.use_pc)
                             ? calc_lfwd_e1(d0_uop.rs1) : LFWD_ORIG;
    assign d0_lfwd_rs2     = (d0_can_late && d0_uop.rs2_used && !d0_uop.rs2_is_fp && !d0_uop.use_imm)
                             ? calc_lfwd_e1(d0_uop.rs2) : LFWD_ORIG;
    assign d0_is_late      = d0_can_late && (
                                 (d0_uop.rs1_used && !d0_uop.rs1_is_fp && e1_int_late_mask[d0_uop.rs1]) ||
                                 (d0_uop.rs2_used && !d0_uop.rs2_is_fp && e1_int_late_mask[d0_uop.rs2])
                             );
    assign d0_early_int_we = d0_uop.rd_we && !d0_uop.rd_is_fp && (d0_uop.rd != 5'd0) &&
                             (((d0_uop.fu == FU_ALU) && !d0_is_late) || (d0_uop.fu == FU_BRANCH));
    assign d1_lfwd_rs1     = (d1_can_late && d1_uop.rs1_used && !d1_uop.rs1_is_fp && !d1_uop.use_pc)
                             ? ((d0_early_int_we && (d0_uop.rd == d1_uop.rs1)) ? LFWD_M1_0 : calc_lfwd_e1(d1_uop.rs1))
                             : LFWD_ORIG;
    assign d1_lfwd_rs2     = (d1_can_late && d1_uop.rs2_used && !d1_uop.rs2_is_fp && !d1_uop.use_imm)
                             ? ((d0_early_int_we && (d0_uop.rd == d1_uop.rs2)) ? LFWD_M1_0 : calc_lfwd_e1(d1_uop.rs2))
                             : LFWD_ORIG;
    assign d1_is_late      = (d1_lfwd_rs1 != LFWD_ORIG) || (d1_lfwd_rs2 != LFWD_ORIG);

    // Can I0 and I1 dual-issue together?
    (* max_fanout = 16 *) logic d_pair_ok;
    always_comb begin
        logic raw_int, raw_int_blocked, raw_fp, waw;
        logic both_br, both_lsu, both_md, both_fp;
        logic br_before_non_alu;
        logic lsu_before_mc;
        logic fp_ports_exceeded;
        logic wb1_int_conflict;
        logic wb1_fp_conflict;

        raw_int = d0_uop.rd_we && !d0_uop.rd_is_fp && (d0_uop.rd != 5'd0) && (
            (d1_uop.rs1_used && !d1_uop.rs1_is_fp && (d1_uop.rs1 == d0_uop.rd)) ||
            (d1_uop.rs2_used && !d1_uop.rs2_is_fp && (d1_uop.rs2 == d0_uop.rd))
        );
        // Allow dependent early-ALU/JAL (Slot 0) -> ALU (Slot 1) via M1 late execution!
        raw_int_blocked = raw_int && !(d0_early_int_we && d1_can_late);
        raw_fp = d0_uop.rd_we && d0_uop.rd_is_fp && (
            (d1_uop.rs1_used && d1_uop.rs1_is_fp && (d1_uop.rs1 == d0_uop.rd)) ||
            (d1_uop.rs2_used && d1_uop.rs2_is_fp && (d1_uop.rs2 == d0_uop.rd)) ||
            (d1_uop.rs3_used && (d1_uop.rs3 == d0_uop.rd))
        );
        waw = d0_uop.rd_we && d1_uop.rd_we && (d0_uop.rd_is_fp == d1_uop.rd_is_fp) &&
              (d0_uop.rd == d1_uop.rd) && (d0_uop.rd_is_fp || (d0_uop.rd != 5'd0)) &&
              !((d0_uop.fu == FU_ALU) && (d1_uop.fu == FU_ALU));

        both_br  = (d0_uop.fu == FU_BRANCH) && (d1_uop.fu == FU_BRANCH);
        both_lsu = (d0_uop.fu == FU_LSU)    && (d1_uop.fu == FU_LSU);
        both_md  = (d0_uop.fu inside {FU_MUL, FU_DIV}) && (d1_uop.fu inside {FU_MUL, FU_DIV});
        both_fp  = (d0_uop.fu inside {FU_FP_FAST, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV}) &&
                   (d1_uop.fu inside {FU_FP_FAST, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});

        // Allow Branch in Slot 0 + ALU, FPU_FAST, or non-atomic LSU in Slot 1!
        // Slot-0 mispredict in M1 squashes m2_1.valid and sets dcache_squash_r for DC_ST_COMMIT/DC_MISS_DECIDE,
        // guaranteeing zero speculative stores, atomics, MMIO accesses, or bus refills!
        br_before_non_alu = (d0_uop.fu == FU_BRANCH) &&
                            !((d1_uop.fu == FU_ALU) || (d1_uop.fu == FU_FP_FAST) ||
                              ((d1_uop.fu == FU_LSU) && !d1_uop.is_atomic));
        // Disallow LSU in Slot 0 + multi-cycle op in Slot 1 (keeps precise exceptions airtight;
        // LSU in Slot 0 + Branch in Slot 1 is legal since m1_br_fire gates on !m1_any_trap_r!)
        lsu_before_mc = (d0_uop.fu == FU_LSU) &&
                        (d1_uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
        // FP RF has 4 read ports: allow 1 FP op (up to 3 reads) + 1 FSW/FSD (1 read rs2)
        fp_ports_exceeded = d0_uses_fp_src && d1_uses_fp_src &&
                            !((d0_uop.fu == FU_LSU && d0_uop.is_store) || (d1_uop.fu == FU_LSU && d1_uop.is_store));

        // Disallow pairing MUL/DIV with CVT-int (both share Int multi-cycle Port 2!)
        wb1_int_conflict = ((d0_uop.fu inside {FU_MUL, FU_DIV}) && (d1_uop.fu == FU_FP_CVT) && !d1_uop.rd_is_fp) ||
                           ((d1_uop.fu inside {FU_MUL, FU_DIV}) && (d0_uop.fu == FU_FP_CVT) && !d0_uop.rd_is_fp);
        wb1_fp_conflict  = 1'b0;

        d_pair_ok = d1_valid && !d0_is_special && !d1_is_special &&
                    !raw_int_blocked && !raw_fp && !waw &&
                    !both_br && !both_lsu && !both_md && !both_fp &&
                    !br_before_non_alu && !lsu_before_mc && !fp_ports_exceeded &&
                    !wb1_int_conflict && !wb1_fp_conflict &&
                    !uop_has_hazard(d1_uop, d1_is_mc_r, d1_can_late_r);
    end

    // Issue & System Execution Control
    (* max_fanout = 16 *) logic d0_can_go;
    (* max_fanout = 16 *) logic d1_can_go;
    (* max_fanout = 16 *) logic d_issue0;
    (* max_fanout = 16 *) logic d_issue1;
    logic        d_enter_sys;
    logic        sys_redirect_valid;
    logic [31:0] sys_redirect_pc;
    logic        d_atomic_inflight;
    logic        sys_wfi_sleep;
    logic        sys_csr_writes_instret;

    assign d_atomic_inflight = (e1_0.valid && e1_0.uop.is_atomic) ||
                               (m1_0.valid && m1_0.is_lsu_atomic) ||
                               (m2_0.valid && m2_0.is_lsu_atomic);

    assign d_enter_sys = (sys_state == ST_RUN) && !m2_any_trap && !m1_any_trap_r && !m1_br_mispredict_fire &&
                         pipe_empty && d0_valid && !d_atomic_inflight &&
                         (csr_irq_pending || (d0_is_special && !d0_uop.is_atomic));

    // CSR runs cleanly in registered ST_SYS_EXEC (severs decode -> u_csr -> icache/BP/minstret paths!)
    assign sys_csr_valid = (sys_state == ST_SYS_EXEC) && !sys_is_irq_r &&
                           !sys_fq_r.fault && !sys_uop_r.illegal && (sys_uop_r.fu == FU_CSR);
    assign sys_csr_rd    = sys_uop_r.rd;
    assign sys_csr_wdata = sys_uop_r.use_imm ? {27'd0, sys_uop_r.rs1} : sys_rs1_r;
    assign sys_csr_writes_instret = ((sys_uop_r.sys_op == SYS_CSRRW) || (sys_uop_r.sys_op == SYS_CSRRWI) ||
                                     (sys_uop_r.rs1 != 5'd0)) &&
                                    ((sys_uop_r.csr_addr == 12'hb02) || (sys_uop_r.csr_addr == 12'hb82));

    assign sys_csr_ok_we      = sys_csr_valid && !csr_illegal && sys_uop_r.rd_we && (sys_uop_r.rd != 5'd0);
    assign sys_trap_take      = sys_c_trap_take;
    assign sys_trap_pc        = sys_c_trap_pc;
    assign sys_trap_cause     = sys_c_trap_cause;
    assign sys_trap_val       = sys_c_trap_val;
    assign sys_mret_take      = sys_c_mret_take;
    assign sys_retire_1       = sys_c_retire_1;
    assign sys_redirect_valid = sys_c_redir_v;
    assign sys_redirect_pc    = sys_c_redir_pc;
    assign sys_wfi_sleep      = sys_c_wfi_sleep;

    // Decoupled IS advance gate: flush_e1 / flush_frontend unconditionally override E1 & DQ
    // on branch mispredict or M2 trap, so d_issue0/1 never depend on m1_br_mispredict_fire or m2_any_trap!
    logic is_can_issue;
    assign is_can_issue = (sys_state == ST_RUN) && !m2_stall && !(e1_lsu_any && !dcache.req_ready) && !m1_any_trap_r;

    // Separate local hazard/decode eligibility (d0_can_go/d1_can_go) from global advance gate
    // (is_can_issue) so e1_* inside else-if(e1_advance) never depend on dcache.req_ready or sys_state!
    always_comb begin
        d0_can_go = 1'b0;
        if (!csr_irq_pending && d0_valid && !d_atomic_inflight) begin
            if (d0_is_special) begin
                if (pipe_empty && !d0_fq.fault && !d0_uop.illegal && d0_uop.is_atomic) begin
                    d0_can_go = 1'b1;
                end
            end
            else if (!uop_has_hazard(d0_uop, d0_is_mc_r, d0_can_late_r)) begin
                d0_can_go = 1'b1;
            end
        end
    end
    assign d1_can_go = d0_can_go && d_pair_ok;
    assign d_issue0  = is_can_issue && d0_can_go;
    assign d_issue1  = is_can_issue && d1_can_go;

    // Precompute all 3 possible next FQ pointers/counts & d0/d1 valid bits purely from 0-level FFs
    // for iss = 0 (!d_issue0), iss = 1 (d_issue0 && !d_issue1), iss = 2 (d_issue0 && d_issue1).
    always_comb begin
        logic [1:0] a0, a1, a2;
        logic [1:0] pop0, pop1, pop2;
        logic       byp0, byp1, byp2;
        logic [1:0] psh0, psh1, psh2;
        logic [1:0] f2d_cnt;
        logic       in_run;

        in_run  = (sys_state == ST_RUN);
        f2d_cnt = {1'b0, f2d0_v} + {1'b0, f2d1_v};

        a0 = !d0_valid ? 2'd0 : (!d1_valid ? 2'd1 : 2'd2);
        a1 = !d1_valid ? 2'd0 : 2'd1;
        a2 = 2'd0;

        pop0 = !in_run ? 2'd0 : (a0 == 2'd0) ? ((fq_count >= 4'd2) ? 2'd2 : (fq_count >= 4'd1) ? 2'd1 : 2'd0)
                              : (a0 == 2'd1) ? ((fq_count >= 4'd1) ? 2'd1 : 2'd0) : 2'd0;
        pop1 = !in_run ? 2'd0 : (a1 == 2'd0) ? ((fq_count >= 4'd2) ? 2'd2 : (fq_count >= 4'd1) ? 2'd1 : 2'd0)
                              : ((fq_count >= 4'd1) ? 2'd1 : 2'd0);
        pop2 = !in_run ? 2'd0 : ((fq_count >= 4'd2) ? 2'd2 : (fq_count >= 4'd1) ? 2'd1 : 2'd0);

        byp0 = in_run && (a0 == 2'd0) && (fq_count == 4'd0) && f2d0_v;
        byp1 = in_run && (a1 == 2'd0) && (fq_count == 4'd0) && f2d0_v;
        byp2 = in_run && (a2 == 2'd0) && (fq_count == 4'd0) && f2d0_v;

        psh0 = byp0 ? 2'd0 : f2d_cnt;
        psh1 = byp1 ? 2'd0 : f2d_cnt;
        psh2 = byp2 ? 2'd0 : f2d_cnt;

        fq_head_0 = fq_head + {1'b0, pop0};
        fq_head_1 = fq_head + {1'b0, pop1};
        fq_head_2 = fq_head + {1'b0, pop2};

        fq_tail_0 = fq_tail + {1'b0, psh0};
        fq_tail_1 = fq_tail + {1'b0, psh1};
        fq_tail_2 = fq_tail + {1'b0, psh2};

        fq_cnt_0  = fq_count + {2'b00, psh0} - {2'b00, pop0};
        fq_cnt_1  = fq_count + {2'b00, psh1} - {2'b00, pop1};
        fq_cnt_2  = fq_count + {2'b00, psh2} - {2'b00, pop2};

        d0_v_0    = byp0 ? 1'b1   : ((a0 == 2'd0) ? (fq_count >= 4'd1) : 1'b1);
        d0_v_1    = byp1 ? 1'b1   : ((a1 == 2'd0) ? (fq_count >= 4'd1) : 1'b1);
        d0_v_2    = byp2 ? 1'b1   : (fq_count >= 4'd1);

        d1_v_0    = byp0 ? f2d1_v : ((a0 == 2'd0) ? (fq_count >= 4'd2) : (a0 == 2'd1) ? (fq_count >= 4'd1) : 1'b1);
        d1_v_1    = byp1 ? f2d1_v : ((a1 == 2'd0) ? (fq_count >= 4'd2) : (fq_count >= 4'd1));
        d1_v_2    = byp2 ? f2d1_v : (fq_count >= 4'd2);
    end

    // Global redirect & flush signals (purely registered sources -> zero ALU/dcache -> icache path!)
    assign flush_e1       = m2_any_trap || m1_br_mispredict_fire || sys_redirect_valid || (sys_state == ST_TRAP_DRAIN);
    assign redirect_valid = sys_redirect_valid || m1_br_mispredict_fire;
    assign redirect_pc    = sys_redirect_valid ? sys_redirect_pc : m1_br_next_pc;
    assign flush_frontend = redirect_valid || m2_any_trap || sys_wfi_sleep;

    // Branch Predictor Update Wiring (100% registered M1 branch FFs!)
    assign bp_upd_valid      = m1_br_fire;
    assign bp_upd_pc         = m1_br_pc;
    assign bp_upd_is_rvc     = m1_br_is_rvc;
    assign bp_upd_is_cond    = m1_br_is_cond;
    assign bp_upd_type       = m1_br_type;
    assign bp_upd_taken      = m1_br_taken;
    assign bp_upd_target     = m1_br_target;
    assign bp_upd_mispredict = m1_br_mispredict_fire;
    assign bp_upd_btb_hit    = m1_br_btb_hit;
    assign bp_upd_btb_way    = m1_br_btb_way;
    assign bp_upd_prov       = m1_br_prov;
    assign bp_upd_t0_cnt     = m1_br_t0_cnt;
    assign bp_upd_t1_cnt     = m1_br_t1_cnt;
    assign bp_upd_t2_cnt     = m1_br_t2_cnt;
    assign bp_upd_t3_cnt     = m1_br_t3_cnt;
    assign bp_upd_ghr        = m1_br_ghr;
    assign bp_upd_ras_sp     = m1_br_ras_sp;
    assign bp_flush_all      = sys_redirect_valid || m2_any_trap;

    // External halted / flushed outputs
    assign halted  = (sys_state == ST_HALT_FLUSH) || (sys_state == ST_HALTED);
    assign flushed = (sys_state == ST_HALTED);

    // Pre-decode next-cycle E1 forwarding selects in Stage IS (0-level FFs in Stage E1!):
    // M2 forwards ALU/BRANCH/FPU-fast int_res, pre-extended/NaN-boxed dcache.resp_rdata, and m2_fpu_fp_res.
    logic e1_0_to_m1,     e1_1_to_m1;
    logic m1_0_to_m2_int, m1_1_to_m2_int;
    logic m1_0_to_m2_fp,  m1_1_to_m2_fp;
    logic m2_0_to_w_int,  m2_1_to_w_int;
    logic m2_0_to_w_fp,   m2_1_to_w_fp;

    assign e1_0_to_m1     = e1_0.valid && e1_0.uop.rd_we && !e1_0.uop.rd_is_fp && (e1_0.uop.rd != 5'd0) &&
                            (e1_0.uop.fu inside {FU_ALU, FU_BRANCH}) && !e1_0_is_late_r;
    assign e1_1_to_m1     = e1_1.valid && e1_1.uop.rd_we && !e1_1.uop.rd_is_fp && (e1_1.uop.rd != 5'd0) &&
                            (e1_1.uop.fu inside {FU_ALU, FU_BRANCH}) && !e1_1_is_late_r;
    assign m1_0_to_m2_int = m1_0.valid && !m1_0.is_mc_launched && m1_0.rd_we && !m1_0.rd_is_fp && (m1_0.rd != 5'd0);
    assign m1_1_to_m2_int = m1_1.valid && !m1_1.is_mc_launched && m1_1.rd_we && !m1_1.rd_is_fp && (m1_1.rd != 5'd0);
    assign m1_0_to_m2_fp  = m1_0.valid && !m1_0.is_mc_launched && m1_0.rd_we &&  m1_0.rd_is_fp;
    assign m1_1_to_m2_fp  = m1_1.valid && !m1_1.is_mc_launched && m1_1.rd_we &&  m1_1.rd_is_fp;
    assign m2_0_to_w_int  = m2_0_commit && m2_0.rd_we && !m2_0.rd_is_fp && !m2_0.is_mc_launched && (m2_0.rd != 5'd0);
    assign m2_1_to_w_int  = m2_1_commit && m2_1.rd_we && !m2_1.rd_is_fp && !m2_1.is_mc_launched && (m2_1.rd != 5'd0);
    assign m2_0_to_w_fp   = m2_0_commit && m2_0.rd_we &&  m2_0.rd_is_fp && !m2_0.is_mc_launched;
    assign m2_1_to_w_fp   = m2_1_commit && m2_1.rd_we &&  m2_1.rd_is_fp && !m2_1.is_mc_launched;

    function automatic fwd_int_t calc_fwd_int(input logic [4:0] r);
        if (r == 5'd0) begin
            return FWD_ORIG;
        end
        else if (e1_1_to_m1 && (e1_1.uop.rd == r)) begin
            return FWD_M1_1;
        end
        else if (e1_0_to_m1 && (e1_0.uop.rd == r)) begin
            return FWD_M1_0;
        end
        else if (m1_1_to_m2_int && (m1_1.rd == r)) begin
            return m1_1.is_lsu ? FWD_M2_LSU : FWD_M2_1;
        end
        else if (m1_0_to_m2_int && (m1_0.rd == r)) begin
            return m1_0.is_lsu ? FWD_M2_LSU : FWD_M2_0;
        end
        else if (m2_1_to_w_int && (m2_1.rd == r)) begin
            return FWD_W1;
        end
        else if (m2_0_to_w_int && (m2_0.rd == r)) begin
            return FWD_W0;
        end
        else begin
            return FWD_ORIG;
        end
    endfunction

    function automatic fwd_fp_t calc_fwd_fp(input logic [4:0] r);
        if (m1_1_to_m2_fp && (m1_1.rd == r)) begin
            return m1_1.is_lsu ? FFWD_M2_LSU : FFWD_M2_FP;
        end
        else if (m1_0_to_m2_fp && (m1_0.rd == r)) begin
            return m1_0.is_lsu ? FFWD_M2_LSU : FFWD_M2_FP;
        end
        else if (m2_1_to_w_fp && (m2_1.rd == r)) begin
            return FFWD_W1;
        end
        else if (m2_0_to_w_fp && (m2_0.rd == r)) begin
            return FFWD_W0;
        end
        else begin
            return FFWD_ORIG;
        end
    endfunction

    // =========================================================================
    // Main Sequential Pipeline Update (Sys FSM, E1, M1, W, Scoreboards)
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sys_state        <= ST_RUN;
            fence_clean_r    <= 1'b0;
            wfi_next_pc      <= 32'd0;
            sys_is_irq_r     <= 1'b0;
            sys_irq_cause_r  <= 32'd0;
            sys_irq_tval_r   <= 32'd0;
            sys_fq_r         <= '0;
            sys_uop_r        <= '0;
            sys_rs1_r        <= 32'd0;
            sys_c_trap_take  <= 1'b0;
            sys_c_trap_pc    <= 32'd0;
            sys_c_trap_cause <= 32'd0;
            sys_c_trap_val   <= 32'd0;
            sys_c_mret_take  <= 1'b0;
            sys_c_retire_1   <= 1'b0;
            sys_c_redir_v    <= 1'b0;
            sys_c_redir_pc   <= 32'd0;
            sys_c_wfi_sleep  <= 1'b0;
            d0_valid         <= 1'b0;
            d1_valid         <= 1'b0;
            drain_trap_pc    <= 32'd0;
            drain_trap_cause <= 32'd0;
            drain_trap_val   <= 32'd0;
            e1_0              <= '0;
            e1_1              <= '0;
            e1_0_fwd_rs1      <= FWD_ORIG;
            e1_0_fwd_rs2      <= FWD_ORIG;
            e1_0_fwd_fs1      <= FFWD_ORIG;
            e1_0_fwd_fs2      <= FFWD_ORIG;
            e1_0_fwd_fs3      <= FFWD_ORIG;
            e1_1_fwd_rs1      <= FWD_ORIG;
            e1_1_fwd_rs2      <= FWD_ORIG;
            e1_1_fwd_fs1      <= FFWD_ORIG;
            e1_1_fwd_fs2      <= FFWD_ORIG;
            e1_1_fwd_fs3      <= FFWD_ORIG;
            e1_lsu_fwd_rs1    <= FWD_ORIG;
            e1_lsu_rs1_val    <= 32'd0;
            e1_lsu_imm_r      <= 32'd0;
            e1_lsu_op_r       <= LSU_LW;
            e1_lsu_write_r    <= 1'b0;
            e1_lsu_atomic_r   <= 1'b0;
            e1_0_is_lsu_r     <= 1'b0;
            e1_1_is_lsu_r     <= 1'b0;
            e1_0_is_fp_r      <= 1'b0;
            e1_1_is_fp_r      <= 1'b0;
            e1_0_is_md_r      <= 1'b0;
            e1_1_is_md_r      <= 1'b0;
            e1_0_is_br_r      <= 1'b0;
            e1_1_is_br_r      <= 1'b0;
            e1_0_is_late_r    <= 1'b0;
            e1_1_is_late_r    <= 1'b0;
            e1_0_lfwd_rs1     <= LFWD_ORIG;
            e1_0_lfwd_rs2     <= LFWD_ORIG;
            e1_1_lfwd_rs1     <= LFWD_ORIG;
            e1_1_lfwd_rs2     <= LFWD_ORIG;
            m1_0_lfwd_a       <= LFWD_ORIG;
            m1_0_lfwd_b       <= LFWD_ORIG;
            m1_1_lfwd_a       <= LFWD_ORIG;
            m1_1_lfwd_b       <= LFWD_ORIG;
            m1_0_late_op      <= ALU_ADD;
            m1_1_late_op      <= ALU_ADD;
            m1_0_late_a       <= 32'd0;
            m1_0_late_b       <= 32'd0;
            m1_1_late_a       <= 32'd0;
            m1_1_late_b       <= 32'd0;
            m1_0              <= '0;
            m1_1              <= '0;
            m2_0              <= '0;
            m2_1              <= '0;
            m1_any_trap_r     <= 1'b0;
            m2_has_lsu_r      <= 1'b0;
            m2_pre_trap_r     <= 1'b0;
            dcache_squash_r   <= 1'b0;
            m2_fpu_fp_res     <= 64'd0;
            m2_fpu_int_res    <= 32'd0;
            m2_fpu_fflags     <= 5'd0;
            m1_br_v           <= 1'b0;
            m1_br_in_slot0    <= 1'b0;
            m1_br_taken       <= 1'b0;
            m1_br_pred_taken  <= 1'b0;
            m1_br_is_cond     <= 1'b0;
            m1_br_is_rvc      <= 1'b0;
            m1_br_type        <= 2'd0;
            m1_br_pc          <= 32'd0;
            m1_br_target      <= 32'd0;
            m1_br_link_pc     <= 32'd0;
            m1_br_pred_target <= 32'd0;
            m1_br_btb_hit     <= 1'b0;
            m1_br_btb_way     <= 1'b0;
            m1_br_prov        <= 2'd0;
            m1_br_t0_cnt      <= 2'd0;
            m1_br_t1_cnt      <= 3'd0;
            m1_br_t2_cnt      <= 3'd0;
            m1_br_t3_cnt      <= 3'd0;
            m1_br_ghr         <= '0;
            m1_br_ras_sp      <= 4'd0;
            bp_u_valid_r      <= 1'b0;
            bp_u_pc_r         <= 32'd0;
            bp_u_is_rvc_r     <= 1'b0;
            bp_u_is_cond_r    <= 1'b0;
            bp_u_type_r       <= 2'd0;
            bp_u_taken_r      <= 1'b0;
            bp_u_target_r     <= 32'd0;
            bp_u_mispredict_r <= 1'b0;
            bp_u_btb_hit_r    <= 1'b0;
            bp_u_btb_way_r    <= 1'b0;
            bp_u_prov_r       <= 2'd0;
            bp_u_t0_cnt_r     <= 2'd0;
            bp_u_t1_cnt_r     <= 3'd0;
            bp_u_t2_cnt_r     <= 3'd0;
            bp_u_t3_cnt_r     <= 3'd0;
            bp_u_ghr_r        <= '0;
            bp_u_ras_sp_r     <= 4'd0;
            bp_u_flush_all_r  <= 1'b0;
            w_l0_int_we       <= 1'b0;
            w_l0_int_rd       <= 5'd0;
            w_l0_int_wd       <= 32'd0;
            w_l1_int_we       <= 1'b0;
            w_l1_int_rd       <= 5'd0;
            w_l1_int_wd       <= 32'd0;
            w_l0_fp_we        <= 1'b0;
            w_l0_fp_rd        <= 5'd0;
            w_l0_fp_wd        <= 64'd0;
            w_l1_fp_we        <= 1'b0;
            w_l1_fp_rd        <= 5'd0;
            w_l1_fp_wd        <= 64'd0;
            w_m2_retire_cnt   <= 2'd0;
            w_m2_fp_dirty     <= 1'b0;
            w_m2_fflags_we    <= 1'b0;
            w_m2_fflags       <= 5'd0;
            mc_fflags_we_r    <= 1'b0;
            mc_fflags_r       <= 5'd0;
            mc_fp_dirty_r     <= 1'b0;
            int_mc_busy      <= 32'd0;
            fp_mc_busy       <= 32'd0;
            e1_int_raw_mask   <= 32'd0;
            e1_int_late_mask  <= 32'd0;
            e1_int_mc_mask    <= 32'd0;
            e1_int_all_mask   <= 32'd0;
            e1_fp_mc_mask     <= 32'd0;
            e1_fp_all_mask    <= 32'd0;
            m1_int_raw_mask   <= 32'd0;
            m1_int_all_mask   <= 32'd0;
            m1_fp_all_mask    <= 32'd0;
            m2_int_all_mask   <= 32'd0;
            m2_fp_all_mask    <= 32'd0;
            e1_has_div_r      <= 1'b0;
            e1_has_mul_r      <= 1'b0;
            e1_has_cvt_int_r  <= 1'b0;
            e1_has_cvt_fp_r   <= 1'b0;
            e1_has_cvt_any_r  <= 1'b0;
            e1_has_fma_r      <= 1'b0;
            e1_has_fdiv_r     <= 1'b0;
            occ_fma_1_7_r     <= 1'b0;
            occ_fma_1_11_r    <= 1'b0;
            occ_cvt_1_4_r     <= 1'b0;
            occ_cvt_int_1_3_r <= 1'b0;
            mul_s1_v         <= 1'b0;
            mul_s2_v         <= 1'b0;
            div_busy         <= 1'b0;
            cvt_s1_v         <= 1'b0;
            cvt_s2_v         <= 1'b0;
            cvt_s3_v         <= 1'b0;
            cvt_s4_v         <= 1'b0;
            cvt_s5_v         <= 1'b0;
            cvt_s1_rfp       <= 1'b0;
            cvt_s2_rfp       <= 1'b0;
            cvt_s3_rfp       <= 1'b0;
            fma_s1_v         <= 1'b0;
            fma_s2_v         <= 1'b0;
            fma_s3_v         <= 1'b0;
            fma_s4_v         <= 1'b0;
            fma_s5_v         <= 1'b0;
            fma_s6_v         <= 1'b0;
            fma_s7_v         <= 1'b0;
            fma_s8_v         <= 1'b0;
            fma_s9_v         <= 1'b0;
            fma_s10_v        <= 1'b0;
            fma_s11_v        <= 1'b0;
            fma_s12_v        <= 1'b0;
            fdiv_busy        <= 1'b0;
        end
        else begin
            // Clear 1-cycle system commit pulses by default
            sys_c_trap_take <= 1'b0;
            sys_c_mret_take <= 1'b0;
            sys_c_retire_1  <= 1'b0;
            sys_c_redir_v   <= 1'b0;
            sys_c_wfi_sleep <= 1'b0;

            // Register BP training update 1 cycle into u_bp (0-level FFs -> severs m1 -> u_bp/ras!)
            bp_u_valid_r      <= bp_upd_valid;
            bp_u_pc_r         <= bp_upd_pc;
            bp_u_is_rvc_r     <= bp_upd_is_rvc;
            bp_u_is_cond_r    <= bp_upd_is_cond;
            bp_u_type_r       <= bp_upd_type;
            bp_u_taken_r      <= bp_upd_taken;
            bp_u_target_r     <= bp_upd_target;
            bp_u_mispredict_r <= bp_upd_mispredict;
            bp_u_btb_hit_r    <= bp_upd_btb_hit;
            bp_u_btb_way_r    <= bp_upd_btb_way;
            bp_u_prov_r       <= bp_upd_prov;
            bp_u_t0_cnt_r     <= bp_upd_t0_cnt;
            bp_u_t1_cnt_r     <= bp_upd_t1_cnt;
            bp_u_t2_cnt_r     <= bp_upd_t2_cnt;
            bp_u_t3_cnt_r     <= bp_upd_t3_cnt;
            bp_u_ghr_r        <= bp_upd_ghr;
            bp_u_ras_sp_r     <= bp_upd_ras_sp;
            bp_u_flush_all_r  <= bp_flush_all;

            // Squash speculative Slot-1 LSU in dcache if Slot-0 Branch mispredicted in M1!
            dcache_squash_r   <= m1_br_mispredict_fire && m1_br_in_slot0 &&
                                 m1_1.valid && m1_1.is_lsu && !m1_1.trap_valid;

            // 1-cycle registered MC fflags/dirty into u_csr (severs u_divsqrt/u_cvt -> u_csr!)
            mc_fflags_we_r <= mc_fflags_we;
            mc_fflags_r    <= mc_fflags;
            mc_fp_dirty_r  <= mc_fp_we;

            // --- Track multi-cycle pipeline occupancy ---
            mul_s1_v   <= e1_mul_fire;
            mul_s2_v   <= mul_s1_v;
            cvt_s1_v   <= e1_cvt_fire;
            cvt_s1_rfp <= e1_fp_rd_is_fp;
            cvt_s2_v   <= cvt_s1_v;
            cvt_s2_rfp <= cvt_s1_rfp;
            cvt_s3_v   <= cvt_s2_v;
            cvt_s3_rfp <= cvt_s2_rfp;
            cvt_s4_v   <= cvt_s3_v;
            cvt_s5_v   <= cvt_s4_v;
            fma_s1_v   <= e1_fma_fire;
            fma_s2_v   <= fma_s1_v;
            fma_s3_v   <= fma_s2_v;
            fma_s4_v   <= fma_s3_v;
            fma_s5_v   <= fma_s4_v;
            fma_s6_v   <= fma_s5_v;
            fma_s7_v   <= fma_s6_v;
            fma_s8_v   <= fma_s7_v;
            fma_s9_v   <= fma_s8_v;
            fma_s10_v  <= fma_s9_v;
            fma_s11_v         <= fma_s10_v;
            fma_s12_v         <= fma_s11_v;
            occ_fma_1_7_r     <= e1_fma_fire || fma_s1_v || fma_s2_v || fma_s3_v ||
                                 fma_s4_v || fma_s5_v || fma_s6_v;
            occ_fma_1_11_r    <= e1_fma_fire || fma_s1_v || fma_s2_v || fma_s3_v ||
                                 fma_s4_v || fma_s5_v || fma_s6_v || fma_s7_v ||
                                 fma_s8_v || fma_s9_v || fma_s10_v;
            occ_cvt_1_4_r     <= e1_cvt_fire || cvt_s1_v || cvt_s2_v || cvt_s3_v;
            occ_cvt_int_1_3_r <= (e1_cvt_fire && !e1_fp_rd_is_fp) ||
                                 (cvt_s1_v && !cvt_s1_rfp) || (cvt_s2_v && !cvt_s2_rfp);

            if (e1_div_fire) begin
                div_busy <= 1'b1;
            end
            else if (div_out_valid) begin
                div_busy <= 1'b0;
            end

            if (e1_fdiv_fire) begin
                fdiv_busy <= 1'b1;
            end
            else if (fdiv_out_valid) begin
                fdiv_busy <= 1'b0;
            end

            // Multi-cycle scoreboards (set on E1 launch, clear on completion)
            if (mc_int_we) begin
                int_mc_busy[mc_int_rd] <= 1'b0;
            end
            if (e1_mul_fire || e1_div_fire) begin
                if (e1_md_rd != 5'd0) begin
                    int_mc_busy[e1_md_rd] <= 1'b1;
                end
            end
            if (e1_cvt_fire && !e1_fp_rd_is_fp) begin
                if (e1_fp_rd != 5'd0) begin
                    int_mc_busy[e1_fp_rd] <= 1'b1;
                end
            end

            if (mc_fp_we) begin
                fp_mc_busy[mc_fp_rd] <= 1'b0;
            end
            if (e1_fma_fire || e1_fdiv_fire || (e1_cvt_fire && e1_fp_rd_is_fp)) begin
                fp_mc_busy[e1_fp_rd] <= 1'b1;
            end

            // --- Stage IS 0-Level Pre-Decoded Front Slot Valid Update ---
            if (flush_frontend || d_enter_sys) begin
                d0_valid <= 1'b0;
                d1_valid <= 1'b0;
            end
            else if (sys_state == ST_RUN) begin
                d0_valid <= d_issue1 ? d0_v_2 : (d_issue0 ? d0_v_1 : d0_v_0);
                d1_valid <= d_issue1 ? d1_v_2 : (d_issue0 ? d1_v_1 : d1_v_0);
            end

            // --- System FSM Transitions (all redirects/traps/retires registered into ST_SYS_COMMIT!) ---
            case (sys_state)
                ST_RUN: begin
                    if (m2_any_trap) begin
                        drain_trap_pc    <= m2_trap_pc;
                        drain_trap_cause <= m2_trap_cause;
                        drain_trap_val   <= m2_trap_val;
                        sys_state        <= ST_TRAP_DRAIN;
                    end
                    else if (d_enter_sys) begin
                        sys_is_irq_r    <= csr_irq_pending;
                        sys_irq_cause_r <= csr_irq_cause;
                        sys_irq_tval_r  <= csr_irq_tval;
                        sys_fq_r        <= d0_fq;
                        sys_uop_r       <= d0_uop;
                        sys_rs1_r       <= rf_int_r0;
                        sys_state       <= ST_SYS_EXEC;
                    end
                end

                ST_SYS_EXEC: begin
                    if (sys_is_irq_r) begin
                        sys_c_trap_take  <= 1'b1;
                        sys_c_trap_pc    <= sys_fq_r.pc;
                        sys_c_trap_cause <= sys_irq_cause_r;
                        sys_c_trap_val   <= sys_irq_tval_r;
                        sys_c_redir_v    <= 1'b1;
                        sys_c_redir_pc   <= csr_mtvec;
                        sys_state        <= ST_SYS_COMMIT;
                    end
                    else if (sys_fq_r.fault) begin
                        sys_c_trap_take  <= 1'b1;
                        sys_c_trap_pc    <= sys_fq_r.pc;
                        sys_c_trap_cause <= CAUSE_INSN_ACCESS_FAULT;
                        sys_c_trap_val   <= sys_fq_r.fault_hi ? (sys_fq_r.pc + 32'd2) : sys_fq_r.pc;
                        sys_c_redir_v    <= 1'b1;
                        sys_c_redir_pc   <= csr_mtvec;
                        sys_state        <= ST_SYS_COMMIT;
                    end
                    else if (sys_uop_r.illegal) begin
                        sys_c_trap_take  <= 1'b1;
                        sys_c_trap_pc    <= sys_fq_r.pc;
                        sys_c_trap_cause <= CAUSE_ILLEGAL_INSN;
                        sys_c_trap_val   <= sys_fq_r.raw_insn;
                        sys_c_redir_v    <= 1'b1;
                        sys_c_redir_pc   <= csr_mtvec;
                        sys_state        <= ST_SYS_COMMIT;
                    end
                    else if (sys_uop_r.fu == FU_CSR) begin
                        if (csr_illegal) begin
                            sys_c_trap_take  <= 1'b1;
                            sys_c_trap_pc    <= sys_fq_r.pc;
                            sys_c_trap_cause <= CAUSE_ILLEGAL_INSN;
                            sys_c_trap_val   <= sys_fq_r.raw_insn;
                            sys_c_redir_v    <= 1'b1;
                            sys_c_redir_pc   <= csr_mtvec;
                        end
                        else begin
                            sys_c_retire_1 <= !sys_csr_writes_instret;
                            sys_c_redir_v  <= 1'b1;
                            sys_c_redir_pc <= sys_fq_r.pc + (sys_fq_r.is_rvc ? 32'd2 : 32'd4);
                        end
                        sys_state <= ST_SYS_COMMIT;
                    end
                    else if (sys_uop_r.fu == FU_SYSTEM) begin
                        case (sys_uop_r.sys_op)
                            SYS_ECALL: begin
                                sys_c_trap_take  <= 1'b1;
                                sys_c_trap_pc    <= sys_fq_r.pc;
                                sys_c_trap_cause <= CAUSE_ECALL_M;
                                sys_c_trap_val   <= 32'd0;
                                sys_c_redir_v    <= 1'b1;
                                sys_c_redir_pc   <= csr_mtvec;
                                sys_state        <= ST_SYS_COMMIT;
                            end

                            SYS_EBREAK: begin
                                sys_c_trap_take  <= 1'b1;
                                sys_c_trap_pc    <= sys_fq_r.pc;
                                sys_c_trap_cause <= CAUSE_BREAKPOINT;
                                sys_c_trap_val   <= sys_fq_r.pc;
                                sys_c_redir_v    <= 1'b1;
                                sys_c_redir_pc   <= csr_mtvec;
                                sys_state        <= ST_SYS_COMMIT;
                            end

                            SYS_MRET: begin
                                sys_c_mret_take <= 1'b1;
                                sys_c_retire_1  <= 1'b1;
                                sys_c_redir_v   <= 1'b1;
                                sys_c_redir_pc  <= csr_mepc;
                                sys_state       <= ST_SYS_COMMIT;
                            end

                            SYS_FENCE: begin
                                fence_clean_r <= sys_fq_r.raw_insn[26] || sys_fq_r.raw_insn[22];
                                sys_state     <= ST_FENCE;
                            end

                            SYS_FENCE_I: begin
                                sys_state <= ST_FENCE_I_DC;
                            end

                            SYS_WFI: begin
                                sys_c_retire_1 <= 1'b1;
                                if (!csr_wfi_wake) begin
                                    sys_c_wfi_sleep <= 1'b1;
                                    if (finish_on_wfi && !csr_mie_any_local) begin
                                        sys_state <= ST_HALT_FLUSH;
                                    end
                                    else begin
                                        wfi_next_pc <= sys_fq_r.pc + (sys_fq_r.is_rvc ? 32'd2 : 32'd4);
                                        sys_state   <= ST_WFI;
                                    end
                                end
                                else begin
                                    sys_c_redir_v  <= 1'b1;
                                    sys_c_redir_pc <= sys_fq_r.pc + (sys_fq_r.is_rvc ? 32'd2 : 32'd4);
                                    sys_state      <= ST_SYS_COMMIT;
                                end
                            end

                            default: begin
                                sys_state <= ST_RUN;
                            end
                        endcase
                    end
                    else begin
                        sys_state <= ST_RUN;
                    end
                end

                ST_SYS_COMMIT: begin
                    sys_state <= ST_RUN;
                end

                ST_TRAP_DRAIN: begin
                    if (!mc_any_busy) begin
                        sys_c_trap_take  <= 1'b1;
                        sys_c_trap_pc    <= drain_trap_pc;
                        sys_c_trap_cause <= drain_trap_cause;
                        sys_c_trap_val   <= drain_trap_val;
                        sys_c_redir_v    <= 1'b1;
                        sys_c_redir_pc   <= csr_mtvec;
                        sys_state        <= ST_SYS_COMMIT;
                    end
                end

                ST_FENCE: begin
                    if (fence_clean_r ? dcache.clean_done : dcache.fence_done) begin
                        sys_c_retire_1 <= 1'b1;
                        sys_c_redir_v  <= 1'b1;
                        sys_c_redir_pc <= sys_fq_r.pc + (sys_fq_r.is_rvc ? 32'd2 : 32'd4);
                        sys_state      <= ST_SYS_COMMIT;
                    end
                end

                ST_FENCE_I_DC: begin
                    if (dcache.clean_done) begin
                        sys_state <= ST_FENCE_I_IC;
                    end
                end

                ST_FENCE_I_IC: begin
                    if (icache.invalidate_done) begin
                        sys_c_retire_1 <= 1'b1;
                        sys_c_redir_v  <= 1'b1;
                        sys_c_redir_pc <= sys_fq_r.pc + (sys_fq_r.is_rvc ? 32'd2 : 32'd4);
                        sys_state      <= ST_SYS_COMMIT;
                    end
                end

                ST_WFI: begin
                    if (csr_wfi_wake) begin
                        if (csr_mie_global) begin
                            sys_c_trap_take  <= 1'b1;
                            sys_c_trap_pc    <= wfi_next_pc;
                            sys_c_trap_cause <= csr_irq_cause;
                            sys_c_trap_val   <= csr_irq_tval;
                            sys_c_redir_v    <= 1'b1;
                            sys_c_redir_pc   <= csr_mtvec;
                        end
                        else begin
                            sys_c_redir_v  <= 1'b1;
                            sys_c_redir_pc <= wfi_next_pc;
                        end
                        sys_state <= ST_SYS_COMMIT;
                    end
                end

                ST_HALT_FLUSH: begin
                    if (dcache.flushed) begin
                        sys_state <= ST_HALTED;
                    end
                end

                ST_HALTED: begin
                    sys_state <= ST_HALTED;
                end

                default: begin
                    sys_state <= ST_RUN;
                end
            endcase

            // --- Stage M2 -> W Register Update (also handles registered CSR writeback!) ---
            w_l0_int_we     <= 1'b0;
            w_l1_int_we     <= 1'b0;
            w_l0_fp_we      <= 1'b0;
            w_l1_fp_we      <= 1'b0;
            w_m2_retire_cnt <= {1'b0, m2_0_commit} + {1'b0, m2_1_commit};
            w_m2_fp_dirty   <= 1'b0;
            w_m2_fflags_we  <= 1'b0;
            w_m2_fflags     <= 5'd0;

            if (sys_csr_ok_we) begin
                w_l0_int_we <= 1'b1;
                w_l0_int_rd <= sys_csr_rd;
                w_l0_int_wd <= csr_rdata;
            end
            else if (m2_0_commit) begin
                if (m2_0.rd_we && !m2_0.is_mc_launched) begin
                    if (m2_0.rd_is_fp) begin
                        w_l0_fp_we    <= 1'b1;
                        w_l0_fp_rd    <= m2_0.rd;
                        w_l0_fp_wd    <= m2_0.is_lsu ? dcache.resp_rdata : m2_fpu_fp_res;
                        w_m2_fp_dirty <= 1'b1;
                    end
                    else if (m2_0.rd != 5'd0) begin
                        w_l0_int_we <= 1'b1;
                        w_l0_int_rd <= m2_0.rd;
                        w_l0_int_wd <= m2_0.is_lsu ? dcache.resp_rdata[31:0] : m2_0.int_res;
                    end
                end
                if (m2_0.is_fp_fast) begin
                    w_m2_fflags_we <= 1'b1;
                    w_m2_fflags    <= m2_fpu_fflags;
                end
            end

            if (m2_1_commit) begin
                if (m2_1.rd_we && !m2_1.is_mc_launched) begin
                    if (m2_1.rd_is_fp) begin
                        w_l1_fp_we    <= 1'b1;
                        w_l1_fp_rd    <= m2_1.rd;
                        w_l1_fp_wd    <= m2_1.is_lsu ? dcache.resp_rdata : m2_fpu_fp_res;
                        w_m2_fp_dirty <= 1'b1;
                    end
                    else if (m2_1.rd != 5'd0) begin
                        w_l1_int_we <= 1'b1;
                        w_l1_int_rd <= m2_1.rd;
                        w_l1_int_wd <= m2_1.is_lsu ? dcache.resp_rdata[31:0] : m2_1.int_res;
                    end
                end
                if (m2_1.is_fp_fast) begin
                    w_m2_fflags_we <= 1'b1;
                    w_m2_fflags    <= m2_fpu_fflags;
                end
            end

            // --- Stage E1 -> M1 -> M2 Register Update ---
            if (m2_any_trap || sys_redirect_valid || (sys_state == ST_TRAP_DRAIN)) begin
                m2_0            <= '0;
                m2_1            <= '0;
                m2_has_lsu_r    <= 1'b0;
                m2_pre_trap_r   <= 1'b0;
                m1_0            <= '0;
                m1_1            <= '0;
                m1_any_trap_r   <= 1'b0;
                m1_br_v         <= 1'b0;
                m2_int_all_mask <= 32'd0;
                m2_fp_all_mask  <= 32'd0;
                m1_int_raw_mask <= 32'd0;
                m1_int_all_mask <= 32'd0;
                m1_fp_all_mask  <= 32'd0;
            end
            else if (!m2_stall) begin
                // M1 -> M2 (fold M1 late-ALU & fpu_fast_int_res into m2_*.int_res; Slot-0 mispredict squashes Slot-1;
                // suppress redundant Slot-0 int rd_we on ALU+ALU same-rd WAW so only younger Slot-1 writes RF!)
                m2_0           <= m1_0;
                m2_1           <= m1_1;
                if (m1_0.valid && m1_1.valid && !m1_0.is_mc_launched && !m1_1.is_mc_launched &&
                    m1_0.rd_we && m1_1.rd_we && !m1_0.rd_is_fp && !m1_1.rd_is_fp &&
                    (m1_0.rd == m1_1.rd) && !(m1_br_mispredict_fire && m1_br_in_slot0)) begin
                    m2_0.rd_we <= 1'b0;
                end
                m2_0.int_res   <= m1_0.is_late_alu ? m1_late_alu0_res :
                                  (m1_0.is_fp_fast ? fpu_fast_int_res : m1_0.int_res);
                m2_1.int_res   <= m1_1.is_late_alu ? m1_late_alu1_res :
                                  (m1_1.is_fp_fast ? fpu_fast_int_res : m1_1.int_res);
                if (m1_br_mispredict_fire && m1_br_in_slot0) begin
                    m2_1.valid      <= 1'b0;
                    m2_has_lsu_r    <= m1_0.valid && m1_0.is_lsu && !m1_0.trap_valid;
                    m2_pre_trap_r   <= m1_0.valid && m1_0.trap_valid;
                    m2_int_all_mask <= one_hot32(m1_0.valid && m1_0.rd_we && !m1_0.rd_is_fp, m1_0.rd);
                    m2_fp_all_mask  <= one_hot32(m1_0.valid && m1_0.rd_we &&  m1_0.rd_is_fp, m1_0.rd);
                end
                else begin
                    m2_has_lsu_r    <= (m1_0.valid && m1_0.is_lsu && !m1_0.trap_valid) ||
                                       (m1_1.valid && m1_1.is_lsu && !m1_1.trap_valid);
                    m2_pre_trap_r   <= (m1_0.valid && m1_0.trap_valid) || (m1_1.valid && m1_1.trap_valid);
                    m2_int_all_mask <= m1_int_all_mask;
                    m2_fp_all_mask  <= m1_fp_all_mask;
                end
                m2_fpu_fp_res  <= fpu_fast_fp_res;
                m2_fpu_int_res <= fpu_fast_int_res;
                m2_fpu_fflags  <= fpu_fast_fflags;

                // E1 -> M1
                if (!e1_advance) begin
                    m1_0            <= '0;
                    m1_1            <= '0;
                    m1_any_trap_r   <= 1'b0;
                    m1_br_v         <= 1'b0;
                    m1_int_raw_mask <= 32'd0;
                    m1_int_all_mask <= 32'd0;
                    m1_fp_all_mask  <= 32'd0;
                end
                else begin
                    m1_int_raw_mask <= e1_int_raw_mask;
                    m1_int_all_mask <= e1_int_all_mask;
                    m1_fp_all_mask  <= e1_fp_all_mask;
                    m1_br_v        <= e1_br_any;
                    m1_br_in_slot0 <= e1_0_is_br_r;
                    if (e1_br_any) begin
                        m1_br_taken       <= e1_br_taken;
                        m1_br_pred_taken  <= e1_br_pred_taken;
                        m1_br_is_cond     <= e1_br_is_cond;
                        m1_br_is_rvc      <= e1_br_is_rvc;
                        m1_br_type        <= e1_br_type;
                        m1_br_pc          <= e1_br_pc;
                        m1_br_target      <= e1_br_target;
                        m1_br_link_pc     <= e1_br_link_pc;
                        m1_br_pred_target <= e1_br_pred_target;
                        m1_br_btb_hit     <= e1_br_btb_hit;
                        m1_br_btb_way     <= e1_br_btb_way;
                        m1_br_prov        <= e1_br_prov;
                        m1_br_t0_cnt      <= e1_br_t0_cnt;
                        m1_br_t1_cnt      <= e1_br_t1_cnt;
                        m1_br_t2_cnt      <= e1_br_t2_cnt;
                        m1_br_t3_cnt      <= e1_br_t3_cnt;
                        m1_br_ghr         <= e1_br_ghr;
                        m1_br_ras_sp      <= e1_br_ras_sp;
                    end

                    m1_any_trap_r <= e1_lsu_any && e1_lsu_misalign;

                    // Advance Slot 0 (E1 -> M1)
                    m1_0 <= '0;
                    if (e1_0.valid) begin
                        m1_0.valid          <= 1'b1;
                        m1_0.pc             <= e1_0.pc;
                        m1_0.rd_we          <= e1_0.uop.rd_we;
                        m1_0.rd_is_fp       <= e1_0.uop.rd_is_fp;
                        m1_0.rd             <= e1_0.uop.rd;
                        m1_0.is_lsu         <= e1_0_is_lsu;
                        m1_0.is_lsu_load    <= e1_0_is_lsu && e1_0.uop.is_load;
                        m1_0.is_lsu_store   <= e1_0_is_lsu && e1_0.uop.is_store;
                        m1_0.is_lsu_atomic  <= e1_0_is_lsu && e1_0.uop.is_atomic;
                        m1_0.lsu_op         <= e1_0.uop.lsu_op;
                        m1_0.lsu_addr       <= e1_lsu_addr;
                        m1_0.is_mc_launched <= (e1_0.uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
                        if (e1_0.uop.fu == FU_ALU) begin
                            if (e1_0_is_late_r) begin
                                m1_0.is_late_alu <= 1'b1;
                                m1_0_late_op     <= e1_0.uop.alu_op;
                                m1_0_lfwd_a      <= e1_0_lfwd_rs1;
                                m1_0_lfwd_b      <= e1_0_lfwd_rs2;
                                m1_0_late_a      <= e1_0_rs1;
                                m1_0_late_b      <= e1_0_rs2;
                            end
                            else begin
                                m1_0.alu_ready <= 1'b1;
                                m1_0.int_res   <= alu0_res;
                            end
                        end
                        else if (e1_0.uop.fu == FU_BRANCH) begin
                            m1_0.alu_ready <= e1_0.uop.rd_we;
                            m1_0.int_res   <= e1_0.link_pc;
                        end
                        else if (e1_0.uop.fu == FU_FP_FAST) begin
                            m1_0.is_fp_fast <= 1'b1;
                        end
                        else if (e1_0_is_lsu && e1_lsu_misalign) begin
                            m1_0.trap_valid <= 1'b1;
                            m1_0.trap_cause <= (e1_0.uop.is_store || (e1_0.uop.is_atomic && e1_0.uop.lsu_op != LSU_LR)) ?
                                               CAUSE_STORE_MISALIGNED : CAUSE_LOAD_MISALIGNED;
                            m1_0.trap_val   <= e1_lsu_addr;
                        end
                    end

                    // Advance Slot 1 (E1 -> M1) unconditionally; Slot 0 mispredict squashes m2_1 on M1 -> M2!
                    m1_1 <= '0;
                    if (e1_1.valid) begin
                        m1_1.valid          <= 1'b1;
                        m1_1.pc             <= e1_1.pc;
                        m1_1.rd_we          <= e1_1.uop.rd_we;
                        m1_1.rd_is_fp       <= e1_1.uop.rd_is_fp;
                        m1_1.rd             <= e1_1.uop.rd;
                        m1_1.is_lsu         <= e1_1_is_lsu;
                        m1_1.is_lsu_load    <= e1_1_is_lsu && e1_1.uop.is_load;
                        m1_1.is_lsu_store   <= e1_1_is_lsu && e1_1.uop.is_store;
                        m1_1.is_lsu_atomic  <= e1_1_is_lsu && e1_1.uop.is_atomic;
                        m1_1.lsu_op         <= e1_1.uop.lsu_op;
                        m1_1.lsu_addr       <= e1_lsu_addr;
                        m1_1.is_mc_launched <= (e1_1.uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
                        if (e1_1.uop.fu == FU_ALU) begin
                            if (e1_1_is_late_r) begin
                                m1_1.is_late_alu <= 1'b1;
                                m1_1_late_op     <= e1_1.uop.alu_op;
                                m1_1_lfwd_a      <= e1_1_lfwd_rs1;
                                m1_1_lfwd_b      <= e1_1_lfwd_rs2;
                                m1_1_late_a      <= e1_1_rs1;
                                m1_1_late_b      <= e1_1_rs2;
                            end
                            else begin
                                m1_1.alu_ready <= 1'b1;
                                m1_1.int_res   <= alu1_res;
                            end
                        end
                        else if (e1_1.uop.fu == FU_BRANCH) begin
                            m1_1.alu_ready <= e1_1.uop.rd_we;
                            m1_1.int_res   <= e1_1.link_pc;
                        end
                        else if (e1_1.uop.fu == FU_FP_FAST) begin
                            m1_1.is_fp_fast <= 1'b1;
                        end
                        else if (e1_1_is_lsu && e1_lsu_misalign) begin
                            m1_1.trap_valid <= 1'b1;
                            m1_1.trap_cause <= (e1_1.uop.is_store || (e1_1.uop.is_atomic && e1_1.uop.lsu_op != LSU_LR)) ?
                                               CAUSE_STORE_MISALIGNED : CAUSE_LOAD_MISALIGNED;
                            m1_1.trap_val   <= e1_lsu_addr;
                        end
                    end
                end
            end

            // --- Stage D -> E1 Register Update (only valid/fu-slot flags depend on flush_e1/d_issue;
            // payloads load unconditionally on e1_advance to keep d_hazard/d_pair_ok fanout tiny!) ---
            if (flush_e1) begin
                e1_0.valid       <= 1'b0;
                e1_1.valid       <= 1'b0;
                e1_0_is_lsu_r    <= 1'b0;
                e1_1_is_lsu_r    <= 1'b0;
                e1_0_is_fp_r     <= 1'b0;
                e1_1_is_fp_r     <= 1'b0;
                e1_0_is_md_r     <= 1'b0;
                e1_1_is_md_r     <= 1'b0;
                e1_0_is_br_r     <= 1'b0;
                e1_1_is_br_r     <= 1'b0;
                e1_0_is_late_r   <= 1'b0;
                e1_1_is_late_r   <= 1'b0;
                e1_0_lfwd_rs1    <= LFWD_ORIG;
                e1_0_lfwd_rs2    <= LFWD_ORIG;
                e1_1_lfwd_rs1    <= LFWD_ORIG;
                e1_1_lfwd_rs2    <= LFWD_ORIG;
                e1_int_raw_mask  <= 32'd0;
                e1_int_late_mask <= 32'd0;
                e1_int_mc_mask   <= 32'd0;
                e1_int_all_mask  <= 32'd0;
                e1_fp_mc_mask    <= 32'd0;
                e1_fp_all_mask   <= 32'd0;
                e1_has_div_r     <= 1'b0;
                e1_has_mul_r     <= 1'b0;
                e1_has_cvt_int_r <= 1'b0;
                e1_has_cvt_fp_r  <= 1'b0;
                e1_has_cvt_any_r <= 1'b0;
                e1_has_fma_r     <= 1'b0;
                e1_has_fdiv_r    <= 1'b0;
            end
            else if (e1_advance) begin
                logic fold0_pc, fold0_imm;
                logic fold1_pc, fold1_imm;
                logic d0_non_alu, d1_non_alu;
                logic d0_late_en, d1_late_en, d1_early_en;
                logic d0_int_mc,  d1_int_mc;
                logic d0_fp_mc,   d1_fp_mc;

                // Use d0_can_go/d1_can_go (identical to d_issue0/1 inside e1_advance) and pre-decoded
                // 32b rd masks -> collapses e1_int_late_mask from 13 LUTs to 1 LUT5!
                d0_non_alu  = d0_can_go && (!(d0_uop.fu inside {FU_ALU, FU_BRANCH}) || d0_is_late);
                d1_non_alu  = d1_can_go && (!(d1_uop.fu inside {FU_ALU, FU_BRANCH}) || d1_is_late);
                d0_late_en  = d0_can_go && ((d0_uop.fu == FU_LSU) || (d0_uop.fu == FU_FP_FAST) || d0_is_late);
                d1_late_en  = d1_can_go && ((d1_uop.fu == FU_LSU) || (d1_uop.fu == FU_FP_FAST) || d1_is_late);
                d1_early_en = d1_can_go && (((d1_uop.fu == FU_ALU) && !d1_is_late) || (d1_uop.fu == FU_BRANCH));
                d0_int_mc   = d0_can_go && (d0_uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT});
                d1_int_mc   = d1_can_go && (d1_uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT});
                d0_fp_mc    = d0_can_go && (d0_uop.fu inside {FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
                d1_fp_mc    = d1_can_go && (d1_uop.fu inside {FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});

                e1_int_all_mask  <= (d0_can_go   ? d0_int_rd_m : 32'd0) | (d1_can_go  ? d1_int_rd_m : 32'd0);
                e1_int_raw_mask  <= (d0_non_alu  ? d0_int_rd_m : 32'd0) | (d1_non_alu ? d1_int_rd_m : 32'd0);
                e1_int_late_mask <= ((d0_late_en ? d0_int_rd_m : 32'd0) & ~(d1_early_en ? d1_int_rd_m : 32'd0)) |
                                    (d1_late_en  ? d1_int_rd_m : 32'd0);
                e1_int_mc_mask   <= (d0_int_mc   ? d0_int_rd_m : 32'd0) | (d1_int_mc  ? d1_int_rd_m : 32'd0);
                e1_fp_all_mask   <= (d0_can_go   ? d0_fp_rd_m  : 32'd0) | (d1_can_go  ? d1_fp_rd_m  : 32'd0);
                e1_fp_mc_mask    <= (d0_fp_mc    ? d0_fp_rd_m  : 32'd0) | (d1_fp_mc   ? d1_fp_rd_m  : 32'd0);
                e1_has_div_r     <= (d0_can_go && (d0_uop.fu == FU_DIV)) || (d1_can_go && (d1_uop.fu == FU_DIV));
                e1_has_mul_r     <= (d0_can_go && (d0_uop.fu == FU_MUL)) || (d1_can_go && (d1_uop.fu == FU_MUL));
                e1_has_cvt_int_r <= (d0_can_go && (d0_uop.fu == FU_FP_CVT) && !d0_uop.rd_is_fp) ||
                                    (d1_can_go && (d1_uop.fu == FU_FP_CVT) && !d1_uop.rd_is_fp);
                e1_has_cvt_fp_r  <= (d0_can_go && (d0_uop.fu == FU_FP_CVT) &&  d0_uop.rd_is_fp) ||
                                    (d1_can_go && (d1_uop.fu == FU_FP_CVT) &&  d1_uop.rd_is_fp);
                e1_has_cvt_any_r <= (d0_can_go && (d0_uop.fu == FU_FP_CVT)) || (d1_can_go && (d1_uop.fu == FU_FP_CVT));
                e1_has_fma_r     <= (d0_can_go && (d0_uop.fu == FU_FP_FMA)) || (d1_can_go && (d1_uop.fu == FU_FP_FMA));
                e1_has_fdiv_r    <= (d0_can_go && (d0_uop.fu == FU_FP_DIV)) || (d1_can_go && (d1_uop.fu == FU_FP_DIV));

                fold0_pc         = (d0_uop.fu == FU_ALU) && d0_uop.use_pc;
                fold0_imm        = (d0_uop.fu == FU_ALU) && d0_uop.use_imm;
                e1_0.valid       <= d0_can_go;
                e1_0_is_lsu_r    <= d0_can_go && (d0_uop.fu == FU_LSU);
                e1_0_is_fp_r     <= d0_can_go && d0_is_fp_op;
                e1_0_is_md_r     <= d0_can_go && (d0_uop.fu inside {FU_MUL, FU_DIV});
                e1_0_is_br_r     <= d0_can_go && (d0_uop.fu == FU_BRANCH);
                e1_0_is_late_r   <= d0_can_go && d0_is_late;
                e1_0_lfwd_rs1    <= d0_lfwd_rs1;
                e1_0_lfwd_rs2    <= d0_lfwd_rs2;
                e1_0.pc          <= d0_fq.pc;
                e1_0.link_pc     <= d0_fq.pc + (d0_uop.is_compressed ? 32'd2 : 32'd4);
                e1_0.pc_target   <= d0_fq.pc + d0_uop.imm;
                e1_0.raw_insn    <= d0_fq.raw_insn;
                e1_0.pred_taken  <= d0_fq.pred_taken;
                e1_0.pred_target <= d0_fq.pred_target;
                e1_0.btb_hit     <= d0_fq.btb_hit;
                e1_0.btb_way     <= d0_fq.btb_way;
                e1_0.prov        <= d0_fq.prov;
                e1_0.t0_cnt      <= d0_fq.t0_cnt;
                e1_0.t1_cnt      <= d0_fq.t1_cnt;
                e1_0.t2_cnt      <= d0_fq.t2_cnt;
                e1_0.t3_cnt      <= d0_fq.t3_cnt;
                e1_0.ghr         <= d0_fq.ghr;
                e1_0.ras_sp      <= d0_fq.ras_sp;
                e1_0_fwd_rs1     <= fold0_pc  ? FWD_ORIG : calc_fwd_int(d0_uop.rs1);
                e1_0_fwd_rs2     <= fold0_imm ? FWD_ORIG : calc_fwd_int(d0_uop.rs2);
                e1_0_fwd_fs1     <= calc_fwd_fp(d0_uop.rs1);
                e1_0_fwd_fs2     <= calc_fwd_fp(d0_uop.rs2);
                e1_0_fwd_fs3     <= calc_fwd_fp(d0_uop.rs3);
                e1_0.uop         <= d0_uop;
                e1_0.rs1_val     <= fold0_pc  ? d0_fq.pc   : rf_int_r0;
                e1_0.rs2_val     <= fold0_imm ? d0_uop.imm : rf_int_r1;
                e1_0.fs1_val     <= d0_is_fp_op ? rf_fp_r0 : 64'd0;
                e1_0.fs2_val     <= d0_is_fp_op ? rf_fp_r1 : rf_fp_r3;
                e1_0.fs3_val     <= d0_is_fp_op ? rf_fp_r2 : 64'd0;

                fold1_pc         = (d1_uop.fu == FU_ALU) && d1_uop.use_pc;
                fold1_imm        = (d1_uop.fu == FU_ALU) && d1_uop.use_imm;
                e1_1.valid       <= d1_can_go;
                e1_1_is_lsu_r    <= d1_can_go && (d1_uop.fu == FU_LSU);
                e1_1_is_fp_r     <= d1_can_go && (d1_uop.fu inside {FU_FP_FAST, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
                e1_1_is_md_r     <= d1_can_go && (d1_uop.fu inside {FU_MUL, FU_DIV});
                e1_1_is_br_r     <= d1_can_go && (d1_uop.fu == FU_BRANCH);
                e1_1_is_late_r   <= d1_can_go && d1_is_late;
                e1_1_lfwd_rs1    <= d1_lfwd_rs1;
                e1_1_lfwd_rs2    <= d1_lfwd_rs2;
                e1_1.pc          <= d1_fq.pc;
                e1_1.link_pc     <= d1_fq.pc + (d1_uop.is_compressed ? 32'd2 : 32'd4);
                e1_1.pc_target   <= d1_fq.pc + d1_uop.imm;
                e1_1.raw_insn    <= d1_fq.raw_insn;
                e1_1.pred_taken  <= d1_fq.pred_taken;
                e1_1.pred_target <= d1_fq.pred_target;
                e1_1.btb_hit     <= d1_fq.btb_hit;
                e1_1.btb_way     <= d1_fq.btb_way;
                e1_1.prov        <= d1_fq.prov;
                e1_1.t0_cnt      <= d1_fq.t0_cnt;
                e1_1.t1_cnt      <= d1_fq.t1_cnt;
                e1_1.t2_cnt      <= d1_fq.t2_cnt;
                e1_1.t3_cnt      <= d1_fq.t3_cnt;
                e1_1.ghr         <= d1_fq.ghr;
                e1_1.ras_sp      <= d1_fq.ras_sp;
                e1_1_fwd_rs1     <= fold1_pc  ? FWD_ORIG : calc_fwd_int(d1_uop.rs1);
                e1_1_fwd_rs2     <= fold1_imm ? FWD_ORIG : calc_fwd_int(d1_uop.rs2);
                e1_1_fwd_fs1     <= calc_fwd_fp(d1_uop.rs1);
                e1_1_fwd_fs2     <= calc_fwd_fp(d1_uop.rs2);
                e1_1_fwd_fs3     <= calc_fwd_fp(d1_uop.rs3);
                e1_1.uop         <= d1_uop;
                e1_1.rs1_val     <= fold1_pc  ? d1_fq.pc   : rf_int_r2;
                e1_1.rs2_val     <= fold1_imm ? d1_uop.imm : rf_int_r3;
                e1_1.fs1_val     <= d0_is_fp_op ? 64'd0    : rf_fp_r0;
                e1_1.fs2_val     <= d0_is_fp_op ? rf_fp_r3 : rf_fp_r1;
                e1_1.fs3_val     <= d0_is_fp_op ? 64'd0    : rf_fp_r2;

                // Dedicated pre-selected LSU address registers (0-mux AGU base feed)
                if (d0_uop.fu == FU_LSU) begin
                    e1_lsu_fwd_rs1  <= calc_fwd_int(d0_uop.rs1);
                    e1_lsu_rs1_val  <= rf_int_r0;
                    e1_lsu_imm_r    <= d0_uop.imm;
                    e1_lsu_op_r     <= d0_uop.lsu_op;
                    e1_lsu_write_r  <= d0_uop.is_store;
                    e1_lsu_atomic_r <= d0_uop.is_atomic;
                end
                else begin
                    e1_lsu_fwd_rs1  <= calc_fwd_int(d1_uop.rs1);
                    e1_lsu_rs1_val  <= rf_int_r2;
                    e1_lsu_imm_r    <= d1_uop.imm;
                    e1_lsu_op_r     <= d1_uop.lsu_op;
                    e1_lsu_write_r  <= d1_uop.is_store;
                    e1_lsu_atomic_r <= d1_uop.is_atomic;
                end
            end
            else begin
                // Capture live forwards while E1 is stalled; preserve FWD_M2_LSU / FFWD_M2_LSU
                // while m2_stall is asserted so dcache.resp_rdata is sampled only when valid!
                if (e1_lsu_any && !((e1_lsu_fwd_rs1 == FWD_M2_LSU) && m2_stall)) begin
                    e1_lsu_fwd_rs1 <= FWD_ORIG;
                    e1_lsu_rs1_val <= e1_lsu_base_fwd;
                end
                if (e1_0.valid) begin
                    if (!m2_stall && (e1_0_lfwd_rs1 != LFWD_ORIG) && (e1_0_lfwd_rs1 != LFWD_M1_0)) begin
                        e1_0_fwd_rs1  <= (e1_0_lfwd_rs1 == LFWD_M2_LSU) ? FWD_M2_LSU :
                                         (e1_0_lfwd_rs1 == LFWD_M2_1)   ? FWD_M2_1   : FWD_M2_0;
                        e1_0_lfwd_rs1 <= LFWD_ORIG;
                    end
                    else if (!((e1_0_fwd_rs1 == FWD_M2_LSU) && m2_stall)) begin
                        e1_0_fwd_rs1 <= FWD_ORIG;
                        e1_0.rs1_val <= e1_0_rs1;
                    end
                    if (!m2_stall && (e1_0_lfwd_rs2 != LFWD_ORIG) && (e1_0_lfwd_rs2 != LFWD_M1_0)) begin
                        e1_0_fwd_rs2  <= (e1_0_lfwd_rs2 == LFWD_M2_LSU) ? FWD_M2_LSU :
                                         (e1_0_lfwd_rs2 == LFWD_M2_1)   ? FWD_M2_1   : FWD_M2_0;
                        e1_0_lfwd_rs2 <= LFWD_ORIG;
                    end
                    else if (!((e1_0_fwd_rs2 == FWD_M2_LSU) && m2_stall)) begin
                        e1_0_fwd_rs2 <= FWD_ORIG;
                        e1_0.rs2_val <= e1_0_rs2;
                    end
                    if (!((e1_0_fwd_fs1 == FFWD_M2_LSU) && m2_stall)) begin
                        e1_0_fwd_fs1 <= FFWD_ORIG;
                        e1_0.fs1_val <= e1_0_fs1;
                    end
                    if (!((e1_0_fwd_fs2 == FFWD_M2_LSU) && m2_stall)) begin
                        e1_0_fwd_fs2 <= FFWD_ORIG;
                        e1_0.fs2_val <= e1_0_fs2;
                    end
                    if (!((e1_0_fwd_fs3 == FFWD_M2_LSU) && m2_stall)) begin
                        e1_0_fwd_fs3 <= FFWD_ORIG;
                        e1_0.fs3_val <= e1_0_fs3;
                    end
                end
                if (e1_1.valid) begin
                    if (!m2_stall && (e1_1_lfwd_rs1 != LFWD_ORIG) && (e1_1_lfwd_rs1 != LFWD_M1_0)) begin
                        e1_1_fwd_rs1  <= (e1_1_lfwd_rs1 == LFWD_M2_LSU) ? FWD_M2_LSU :
                                         (e1_1_lfwd_rs1 == LFWD_M2_1)   ? FWD_M2_1   : FWD_M2_0;
                        e1_1_lfwd_rs1 <= LFWD_ORIG;
                    end
                    else if (!((e1_1_fwd_rs1 == FWD_M2_LSU) && m2_stall)) begin
                        e1_1_fwd_rs1 <= FWD_ORIG;
                        e1_1.rs1_val <= e1_1_rs1;
                    end
                    if (!m2_stall && (e1_1_lfwd_rs2 != LFWD_ORIG) && (e1_1_lfwd_rs2 != LFWD_M1_0)) begin
                        e1_1_fwd_rs2  <= (e1_1_lfwd_rs2 == LFWD_M2_LSU) ? FWD_M2_LSU :
                                         (e1_1_lfwd_rs2 == LFWD_M2_1)   ? FWD_M2_1   : FWD_M2_0;
                        e1_1_lfwd_rs2 <= LFWD_ORIG;
                    end
                    else if (!((e1_1_fwd_rs2 == FWD_M2_LSU) && m2_stall)) begin
                        e1_1_fwd_rs2 <= FWD_ORIG;
                        e1_1.rs2_val <= e1_1_rs2;
                    end
                    if (!((e1_1_fwd_fs1 == FFWD_M2_LSU) && m2_stall)) begin
                        e1_1_fwd_fs1 <= FFWD_ORIG;
                        e1_1.fs1_val <= e1_1_fs1;
                    end
                    if (!((e1_1_fwd_fs2 == FFWD_M2_LSU) && m2_stall)) begin
                        e1_1_fwd_fs2 <= FFWD_ORIG;
                        e1_1.fs2_val <= e1_1_fs2;
                    end
                    if (!((e1_1_fwd_fs3 == FFWD_M2_LSU) && m2_stall)) begin
                        e1_1_fwd_fs3 <= FFWD_ORIG;
                        e1_1.fs3_val <= e1_1_fs3;
                    end
                end
            end
        end
    end

    // Pre-decoded Stage IS front slot payloads, 32b rd masks & fu-class flags (no async reset).
    // Reload CEs depend ONLY on !d0/d1_valid || d_issue0 (zero d_issue1 / d_pair_ok on CE!).
    logic        use_f2d;
    fq_entry_t   src0_fq, src1_fq;
    logic [31:0] id0_int_rd_m,  id0_fp_rd_m;
    logic [31:0] src0_int_rd_m, src0_fp_rd_m;
    logic [31:0] src1_int_rd_m, src1_fp_rd_m;
    logic        id0_is_mc,     id0_can_late;
    logic        src0_is_mc,    src0_can_late;
    logic        src1_is_mc,    src1_can_late;
    (* max_fanout = 16 *) logic d0_reload_en, d1_reload_en;
    (* max_fanout = 16 *) logic d0_sel_d1,    d1_sel_src1;

    assign use_f2d       = (fq_count == 4'd0) && f2d0_v;
    assign src0_fq       = use_f2d ? f2d0_fq_entry : id0_in_fq;
    assign src1_fq       = use_f2d ? f2d1_fq_entry : id1_in_fq;
    assign id0_int_rd_m  = uop_int_rd_mask(id0_in_fq.uop);
    assign id0_fp_rd_m   = uop_fp_rd_mask(id0_in_fq.uop);
    assign src0_int_rd_m = uop_int_rd_mask(src0_fq.uop);
    assign src0_fp_rd_m  = uop_fp_rd_mask(src0_fq.uop);
    assign src1_int_rd_m = uop_int_rd_mask(src1_fq.uop);
    assign src1_fp_rd_m  = uop_fp_rd_mask(src1_fq.uop);
    assign id0_is_mc     = (id0_in_fq.uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
    assign id0_can_late  = (id0_in_fq.uop.fu == FU_ALU);
    assign src0_is_mc    = (src0_fq.uop.fu   inside {FU_MUL, FU_DIV, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
    assign src0_can_late = (src0_fq.uop.fu   == FU_ALU);
    assign src1_is_mc    = (src1_fq.uop.fu   inside {FU_MUL, FU_DIV, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
    assign src1_can_late = (src1_fq.uop.fu   == FU_ALU);

    assign d0_reload_en  = (sys_state == ST_RUN) && (!d0_valid || d_issue0);
    assign d1_reload_en  = (sys_state == ST_RUN) && (!d1_valid || d_issue0);
    assign d0_sel_d1     = d1_valid && !d_pair_ok;
    assign d1_sel_src1   = !d0_valid || (!d1_valid && d_issue0) || d_pair_ok;

    always_ff @(posedge clk) begin
        if (d0_reload_en) begin
            d0_fq         <= d0_sel_d1 ? d1_fq         : src0_fq;
            d0_int_rd_m   <= d0_sel_d1 ? d1_int_rd_m   : src0_int_rd_m;
            d0_fp_rd_m    <= d0_sel_d1 ? d1_fp_rd_m    : src0_fp_rd_m;
            d0_is_mc_r    <= d0_sel_d1 ? d1_is_mc_r    : src0_is_mc;
            d0_can_late_r <= d0_sel_d1 ? d1_can_late_r : src0_can_late;
        end
        if (d1_reload_en) begin
            d1_fq         <= d1_sel_src1 ? src1_fq       : id0_in_fq;
            d1_int_rd_m   <= d1_sel_src1 ? src1_int_rd_m : id0_int_rd_m;
            d1_fp_rd_m    <= d1_sel_src1 ? src1_fp_rd_m  : id0_fp_rd_m;
            d1_is_mc_r    <= d1_sel_src1 ? src1_is_mc    : id0_is_mc;
            d1_can_late_r <= d1_sel_src1 ? src1_can_late : id0_can_late;
        end
    end
endmodule
