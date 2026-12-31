`include "nova_pkg.vh"
`include "nova_icache_if.vh"
`include "nova_dcache_if.vh"

// Nova-Mini: compact single-issue 6-stage in-order RV32IMAFDC+B+Zbkb+Zbc+Zcb+Zfa+Zicond
// core designed for secondary harts on Artix-7 (~11k LUTs/tile, >165 MHz).
// Uses single-write-port LUTRAM register files (zero LVT overhead), 1 ALU, 1 decoder,
// 2-way E-stage forwarding, and shared nova_common execution/FPU units.
module nova_mini_core #(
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

    localparam int PHT_W = 10;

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
            return {32'hffff_ffff, raw[31:0]};
        end
        else begin
            return raw;
        end
    endfunction

    function automatic logic [1:0] classify_br_type(input nova_uop_t u);
        if (u.is_branch) begin
            return 2'b00;
        end
        else if (u.is_jump && ((u.rd == 5'd1) || (u.rd == 5'd5))) begin
            return 2'b10;
        end
        else if ((u.br_op == BR_JALR) && (u.rd == 5'd0) &&
                 ((u.rs1 == 5'd1) || (u.rs1 == 5'd5)) && (u.imm == 32'd0)) begin
            return 2'b11;
        end
        else begin
            return 2'b01;
        end
    endfunction

    // =========================================================================
    // Pipeline Control & CSR Live Outputs
    // =========================================================================
    logic        redirect_valid;
    logic [31:0] redirect_pc;
    (* max_fanout = 16 *) logic flush_frontend;
    (* max_fanout = 16 *) logic flush_e1;
    (* max_fanout = 16 *) logic m2_stall;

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
    // Branch Predictor (1 RAMB18E1 BTB + LUTRAM Gshare PHT + 8-RAS)
    // =========================================================================
    logic             bp_req_en;
    logic [31:0]      bp_req_pc;
    logic             bp_resp_hit;
    logic [2:0]       bp_resp_off;
    logic             bp_resp_is_rvc;
    logic [1:0]       bp_resp_type;
    logic [31:0]      bp_resp_target;
    logic             bp_resp_dir_taken;
    logic [PHT_W-1:0] bp_resp_ghr;

    logic             f2_pred_fire;
    logic             f2_pred_is_cond;
    logic             f2_pred_taken;
    logic [1:0]       f2_pred_type;
    logic [31:0]      f2_pred_link_pc;

    logic             f1_bp_fire;
    logic             f1_bp_is_cond;
    logic             f1_bp_taken;
    logic [1:0]       f1_bp_type;
    logic [31:0]      f1_bp_link_pc;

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
    logic [PHT_W-1:0] bp_upd_ghr;
    logic             bp_flush_all;

    // 1-cycle registered BP training stage (0-level FFs into u_bp -> severs m1 -> u_bp/ras!)
    logic             bp_u_valid_r;
    logic [31:0]      bp_u_pc_r;
    logic             bp_u_is_rvc_r;
    logic             bp_u_is_cond_r;
    logic [1:0]       bp_u_type_r;
    logic             bp_u_taken_r;
    logic [31:0]      bp_u_target_r;
    logic             bp_u_mispredict_r;
    logic [PHT_W-1:0] bp_u_ghr_r;
    logic             bp_u_flush_all_r;

    nova_bp #(.BTB_W(8), .PHT_W(PHT_W), .PIPE_RESP(1'b1)) u_bp (
        .clk               (clk),
        .n_rst             (n_rst),
        .req_en            (bp_req_en),
        .req_pc            (bp_req_pc),
        .resp_btb_hit      (bp_resp_hit),
        .resp_btb_off      (bp_resp_off),
        .resp_btb_is_rvc   (bp_resp_is_rvc),
        .resp_btb_type     (bp_resp_type),
        .resp_btb_target   (bp_resp_target),
        .resp_dir_taken    (bp_resp_dir_taken),
        .resp_ghr          (bp_resp_ghr),
        .f2_pred_fire      (f1_bp_fire),
        .f2_pred_is_cond   (f1_bp_is_cond),
        .f2_pred_taken     (f1_bp_taken),
        .f2_pred_type      (f1_bp_type),
        .f2_pred_link_pc   (f1_bp_link_pc),
        .upd_valid         (bp_u_valid_r),
        .upd_pc            (bp_u_pc_r),
        .upd_is_rvc        (bp_u_is_rvc_r),
        .upd_is_cond       (bp_u_is_cond_r),
        .upd_type          (bp_u_type_r),
        .upd_taken         (bp_u_taken_r),
        .upd_target        (bp_u_target_r),
        .upd_mispredict    (bp_u_mispredict_r),
        .upd_ghr           (bp_u_ghr_r),
        .flush_all         (bp_u_flush_all_r)
    );

    // =========================================================================
    // Stage F1 / F2 / F2D: 1-Wide Fetch, Line Buffer, Prefetch, Decomp, 4-Entry FQ
    // =========================================================================
    typedef struct packed {
        logic             is_rvc;
        logic             decomp_ill;
        logic             fault;
        logic             fault_hi;
        logic             pred_taken;
        logic [PHT_W-1:0] ghr;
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
        logic [PHT_W-1:0] ghr;
        nova_uop_t        uop;
        logic [31:0]      pred_target;
        logic [31:0]      raw_insn;
        logic [31:0]      pc;
    } fq_entry_t;

    logic        f2d_v;
    f2_raw_t     f2d;

    fq_entry_t   fq [0:3];
    logic [1:0]  fq_head;
    logic [1:0]  fq_tail;
    logic [2:0]  fq_count;

    logic [31:0] f_pc;
    logic        f_req_inflight;
    logic [31:0] f_inflight_pc;
    logic        f_stop;
    logic        f2_redir_v_r;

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
    logic [1:0]       lb_btb_type;
    logic [31:0]      lb_btb_target;
    logic [PHT_W-1:0] lb_ghr;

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
    logic [1:0]       pb_btb_type;
    logic [31:0]      pb_btb_target;
    logic [PHT_W-1:0] pb_ghr;

    logic             str_valid;
    logic [15:0]      str_hw;
    logic [31:0]      str_pc;
    logic             str_fault;
    logic             str_pred_taken;
    logic [31:0]      str_pred_target;
    logic [1:0]       str_pred_type;
    logic             str_pred_is_cond;
    logic [PHT_W-1:0] str_ghr;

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

    logic        fq_pop;
    logic        f2d_bypass_d;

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
    // Registered f2_redir_v_r cancels any stale fetch on the cycle after f2_btb_redirect
    // without adding a combinational path from F2 into icache or u_bp.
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
    logic [1:0]       f2_src_btb_type;
    logic [31:0]      f2_src_btb_target;
    logic [PHT_W-1:0] f2_src_ghr;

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
    assign f2_src_btb_type      = lb_valid ? lb_btb_type      : bp_resp_type;
    assign f2_src_btb_target    = lb_valid ? lb_btb_target    : bp_resp_target;
    assign f2_src_ghr           = lb_valid ? lb_ghr           : bp_resp_ghr;

    logic [15:0] lb_hw [0:7];
    always_comb begin
        for (int i = 0; i < 8; i++) begin
            lb_hw[i] = f2_src_data[16*i +: 16];
        end
    end

    logic        f2_emit;
    f2_raw_t     f2_entry;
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
    logic [PHT_W-1:0] f2_str_ghr;
    logic        f2_clear_str;
    logic        f2_btb_redirect;
    logic [31:0] f2_btb_redir_pc;
    logic        f2_set_stop;

    always_comb begin
        logic        s0_is_rvc;
        logic        s0_btb_match;
        logic        s0_btb_taken;
        logic [3:0]  s0_npos;

        f2_emit             = 1'b0;
        f2_entry            = '0;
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
        f2_str_ghr          = '0;
        f2_clear_str        = 1'b0;
        f2_btb_redirect     = 1'b0;
        f2_btb_redir_pc     = 32'd0;
        f2_set_stop         = 1'b0;
        f2_pred_fire        = 1'b0;
        f2_pred_is_cond     = 1'b0;
        f2_pred_taken       = 1'b0;
        f2_pred_type        = 2'd0;
        f2_pred_link_pc     = 32'd0;
        s0_is_rvc           = 1'b0;
        s0_btb_match        = 1'b0;
        s0_btb_taken        = 1'b0;
        s0_npos             = 4'd0;

        // Watermark fq_count <= 2 guarantees f2d always pushes into 4-entry fq without stalling.
        if (f2_src_valid && !flush_frontend && (fq_count <= 3'd2)) begin
            if (str_valid) begin
                f2_emit               = 1'b1;
                f2_clear_str          = 1'b1;
                f2_entry.pc           = str_pc;
                f2_entry.raw_insn     = {lb_hw[0], str_hw};
                f2_entry.is_rvc       = 1'b0;
                f2_entry.fault        = str_fault || f2_src_fault;
                f2_entry.fault_hi     = !str_fault && f2_src_fault;
                f2_entry.pred_taken   = str_pred_taken && !(str_fault || f2_src_fault);
                f2_entry.pred_target  = str_pred_target;
                f2_entry.ghr          = str_ghr;
                if (f2_entry.fault) begin
                    f2_consume_lb = 1'b1;
                    f2_set_stop   = 1'b1;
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
                end
                else begin
                    if (str_pred_is_cond) begin
                        f2_pred_fire    = 1'b1;
                        f2_pred_is_cond = 1'b1;
                        f2_pred_taken   = 1'b0;
                        f2_pred_type    = 2'b00;
                    end
                    f2_next_pos = 3'd1;
                end
            end
            else if (f2_src_fault) begin
                f2_emit           = 1'b1;
                f2_entry.pc       = {f2_src_pc_base, f2_src_pos, 1'b0};
                f2_entry.raw_insn = 32'd0;
                f2_entry.is_rvc   = 1'b0;
                f2_entry.fault    = 1'b1;
                f2_entry.fault_hi = 1'b0;
                f2_entry.ghr      = f2_src_ghr;
                f2_consume_lb     = 1'b1;
                f2_set_stop       = 1'b1;
            end
            else begin
                s0_is_rvc    = f2_src_rvc_vec[f2_src_pos];
                s0_btb_match = f2_src_btb_match_vec[f2_src_pos];
                if (!s0_is_rvc && (f2_src_pos == 3'd7)) begin
                    f2_save_str         = 1'b1;
                    f2_str_hw           = lb_hw[7];
                    f2_str_pc           = {f2_src_pc_base, 3'd7, 1'b0};
                    f2_str_fault        = 1'b0;
                    f2_str_ghr          = f2_src_ghr;
                    f2_str_pred_is_cond = s0_btb_match && f2_src_btb_is_cond;
                    f2_str_pred_taken   = s0_btb_match && f2_src_btb_is_taken;
                    f2_str_pred_target  = f2_src_btb_target;
                    f2_str_pred_type    = f2_src_btb_type;
                    f2_consume_lb       = 1'b1;
                end
                else begin
                    f2_emit              = 1'b1;
                    f2_entry.pc          = {f2_src_pc_base, f2_src_pos, 1'b0};
                    f2_entry.raw_insn    = s0_is_rvc ? {16'd0, lb_hw[f2_src_pos]}
                                                     : {lb_hw[f2_src_pos + 3'd1], lb_hw[f2_src_pos]};
                    f2_entry.is_rvc      = s0_is_rvc;
                    f2_entry.fault       = 1'b0;
                    f2_entry.fault_hi    = 1'b0;
                    f2_entry.ghr         = f2_src_ghr;
                    s0_btb_taken         = s0_btb_match && f2_src_btb_is_taken;
                    f2_entry.pred_taken  = s0_btb_taken;
                    f2_entry.pred_target = f2_src_btb_target;
                    s0_npos              = {1'b0, f2_src_pos} + (s0_is_rvc ? 4'd1 : 4'd2);

                    if (s0_btb_taken) begin
                        f2_btb_redirect = 1'b1;
                        f2_btb_redir_pc = f2_src_btb_target;
                        f2_pred_fire    = 1'b1;
                        f2_pred_is_cond = f2_src_btb_is_cond;
                        f2_pred_taken   = 1'b1;
                        f2_pred_type    = f2_src_btb_type;
                        f2_pred_link_pc = f2_entry.pc + (s0_is_rvc ? 32'd2 : 32'd4);
                        f2_consume_lb   = 1'b1;
                    end
                    else begin
                        if (s0_btb_match && f2_src_btb_is_cond) begin
                            f2_pred_fire    = 1'b1;
                            f2_pred_is_cond = 1'b1;
                            f2_pred_taken   = 1'b0;
                            f2_pred_type    = 2'b00;
                        end
                        if (s0_npos >= 4'd8) begin
                            f2_consume_lb = 1'b1;
                        end
                        else begin
                            f2_next_pos = s0_npos[2:0];
                        end
                    end
                end
            end
        end
    end

    // Stage F2 RVC decompression driven directly from lb_hw (decoupled from BTB/f2_emit -> 6 lv!)
    logic [31:0] f2_exp_insn;
    logic        f2_decomp_ill;
    f2_raw_t     f2_entry_exp;

    nova_decomp u_decomp (
        .parcel  (lb_hw[f2_src_pos]),
        .instr   (f2_exp_insn),
        .illegal (f2_decomp_ill)
    );

    always_comb begin
        f2_entry_exp            = f2_entry;
        f2_entry_exp.exp_insn   = f2_entry.is_rvc ? f2_exp_insn : f2_entry.raw_insn;
        f2_entry_exp.decomp_ill = f2_entry.is_rvc ? f2_decomp_ill : 1'b0;
    end

    // Stage F2D: decode from 0-level registered expanded instruction into 4-entry FQ or IS bypass
    nova_uop_t   f2d_dec_uop;

    nova_decode u_dec (
        .instr          (f2d.exp_insn),
        .is_compressed  (f2d.is_rvc),
        .decomp_illegal (f2d.decomp_ill),
        .fs_off         (csr_fs_off),
        .fcsr_frm       (csr_frm),
        .uop            (f2d_dec_uop)
    );

    fq_entry_t f2d_fq_entry;
    always_comb begin
        f2d_fq_entry.is_rvc      = f2d.is_rvc;
        f2d_fq_entry.fault       = f2d.fault;
        f2d_fq_entry.fault_hi    = f2d.fault_hi;
        f2d_fq_entry.pred_taken  = f2d.pred_taken;
        f2d_fq_entry.ghr         = f2d.ghr;
        f2d_fq_entry.uop         = f2d_dec_uop;
        f2d_fq_entry.pred_target = f2d.pred_target;
        f2d_fq_entry.raw_insn    = f2d.raw_insn;
        f2d_fq_entry.pc          = f2d.pc;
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

    // Frontend control registers (with async reset)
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
            f2d_v              <= 1'b0;
            fq_head            <= 2'd0;
            fq_tail            <= 2'd0;
            fq_count           <= 3'd0;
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
            f2d_v              <= 1'b0;
            fq_head            <= 2'd0;
            fq_tail            <= 2'd0;
            fq_count           <= 3'd0;
        end
        else begin
            logic push_1;
            logic f1_req_fired;
            logic f1_early_btb_fired;
            logic resp_has_btb_taken;

            push_1             = f2d_v && !f2d_bypass_d;
            f1_req_fired       = f1_issue_req && icache.req_ready;
            f1_early_btb_fired = f1_early_btb_sel && f1_req_fired;
            resp_has_btb_taken = resp_btb_is_taken && (|resp_btb_match_vec);

            f2_pred_fire_r <= f2_pred_fire;
            f2d_v          <= f2_emit;
            fq_tail        <= fq_tail + {1'b0, push_1};
            fq_head        <= fq_head + {1'b0, fq_pop};
            fq_count       <= fq_count + {2'b00, push_1} - {2'b00, fq_pop};

            if (f2_clear_str) begin
                str_valid <= 1'b0;
            end
            if (f2_save_str) begin
                str_valid <= 1'b1;
            end

            if (f2_btb_redirect) begin
                if (f2_bypass_active && f1_early_btb_fired) begin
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
        logic       r0, t0;
        logic [3:0] n0;

        lb_consume_fast = 1'b0;
        r0 = lb_rvc_vec[lb_pos];
        t0 = lb_btb_match_vec[lb_pos] && lb_btb_is_taken;
        n0 = {1'b0, lb_pos} + (r0 ? 4'd1 : 4'd2);

        if (fq_count <= 3'd2) begin
            if (str_valid) begin
                lb_consume_fast = str_fault || lb_fault || str_pred_taken;
            end
            else if (lb_fault) begin
                lb_consume_fast = 1'b1;
            end
            else begin
                lb_consume_fast = (!r0 && (lb_pos == 3'd7)) || t0 || (n0 >= 4'd8);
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
            if (f2_emit) begin
                f2d <= f2_entry_exp;
            end
            if (f2d_v) begin
                fq[fq_tail] <= f2d_fq_entry;
            end
            if (f2_save_str) begin
                str_hw           <= f2_str_hw;
                str_pc           <= f2_str_pc;
                str_fault        <= f2_str_fault;
                str_pred_taken   <= f2_str_pred_taken;
                str_pred_target  <= f2_str_pred_target;
                str_pred_type    <= f2_str_pred_type;
                str_pred_is_cond <= f2_str_pred_is_cond;
                str_ghr          <= f2_str_ghr;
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
            lb_btb_type      <= pb_valid ? pb_btb_type      : bp_resp_type;
            lb_btb_target    <= pb_valid ? pb_btb_target    : bp_resp_target;
            lb_ghr           <= pb_valid ? pb_ghr           : bp_resp_ghr;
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
            pb_btb_type      <= bp_resp_type;
            pb_btb_target    <= bp_resp_target;
            pb_ghr           <= bp_resp_ghr;
        end
    end

    // =========================================================================
    // Stage IS: 0-Level Registered Pre-Decoded Issue Slot + 1W LUTRAM RF Read
    // =========================================================================
    fq_entry_t id_in_fq;
    assign id_in_fq = fq[fq_head];

    // Registered pre-decoded IS slot (zero decode on reload; fed from FQ or F2D bypass!)
    logic      d_valid;
    fq_entry_t d_fq;
    nova_uop_t d_uop;
    assign d_uop = d_fq.uop;

    // Compact single-write-port LUTRAM register files (ZERO LVT!)
    // W and multi-cycle completions are guaranteed mutually exclusive by m_wb_conflict.
    logic        rf_int_we;
    logic [4:0]  rf_int_rd;
    logic [31:0] rf_int_wd;
    logic        rf_fp_we;
    logic [4:0]  rf_fp_rd;
    logic [63:0] rf_fp_wd;

    (* ram_style = "distributed" *) logic [31:0] int_rf [0:31];
    (* ram_style = "distributed" *) logic [63:0] fp_rf  [0:31];

    always_ff @(posedge clk) begin
        if (rf_int_we && (rf_int_rd != 5'd0)) begin
            int_rf[rf_int_rd] <= rf_int_wd;
        end
    end

    always_ff @(posedge clk) begin
        if (rf_fp_we) begin
            fp_rf[rf_fp_rd] <= rf_fp_wd;
        end
    end

    // Same-cycle read bypass covers only registered Stage W (multi-cycle completions
    // stay in int_mc_busy/fp_mc_busy for 1 cycle and read from LUTRAM on the next cycle).
    logic [31:0] rf_int_r0, rf_int_r1;
    logic [63:0] rf_fp_r0, rf_fp_r1, rf_fp_r2;

    assign rf_int_r0 = (d_uop.rs1 == 5'd0) ? 32'd0 :
                       (w_int_we && (w_int_rd == d_uop.rs1)) ? w_int_wd : int_rf[d_uop.rs1];
    assign rf_int_r1 = (d_uop.rs2 == 5'd0) ? 32'd0 :
                       (w_int_we && (w_int_rd == d_uop.rs2)) ? w_int_wd : int_rf[d_uop.rs2];

    assign rf_fp_r0  = (w_fp_we && (w_fp_rd == d_uop.rs1)) ? w_fp_wd : fp_rf[d_uop.rs1];
    assign rf_fp_r1  = (w_fp_we && (w_fp_rd == d_uop.rs2)) ? w_fp_wd : fp_rf[d_uop.rs2];
    assign rf_fp_r2  = (w_fp_we && (w_fp_rd == d_uop.rs3)) ? w_fp_wd : fp_rf[d_uop.rs3];

    // =========================================================================
    // Pipeline Stage Registers (E1, M1, M2, W) & Multi-Cycle Tracking
    // =========================================================================
    typedef enum logic [2:0] {
        FWD_ORIG   = 3'd0,
        FWD_M1     = 3'd1,
        FWD_M2     = 3'd2,
        FWD_M2_LSU = 3'd3,
        FWD_W      = 3'd4
    } fwd_int_t;

    typedef enum logic [1:0] {
        FFWD_ORIG   = 2'd0,
        FFWD_M2_LSU = 2'd1,
        FFWD_M2_FP  = 2'd2,
        FFWD_W      = 2'd3
    } fwd_fp_t;

    typedef struct packed {
        logic             valid;
        logic             pred_taken;
        logic [PHT_W-1:0] ghr;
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
        logic             valid;
        logic             rd_we;
        logic             rd_is_fp;
        logic [4:0]       rd;
        logic             is_lsu;
        logic             is_lsu_load;
        logic             is_lsu_store;
        logic             is_lsu_atomic;
        lsu_op_t          lsu_op;
        logic             alu_ready;
        logic             is_fp_fast;
        logic             trap_valid;
        logic             is_mc_launched;
        logic             br_valid;
        logic             br_taken;
        logic             br_pred_taken;
        logic             br_is_cond;
        logic             br_is_rvc;
        logic [1:0]       br_type;
        logic [PHT_W-1:0] br_ghr;
        logic [31:0]      br_target;
        logic [31:0]      br_link_pc;
        logic [31:0]      br_pred_target;
        logic [31:0]      trap_val;
        logic [31:0]      trap_cause;
        logic [31:0]      lsu_addr;
        logic [31:0]      pc;
        logic [31:0]      int_res;
    } m1_slot_t;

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
        logic        alu_ready;
        logic        is_fp_fast;
        logic        trap_valid;
        logic        is_mc_launched;
        logic [31:0] trap_val;
        logic [31:0] trap_cause;
        logic [31:0] lsu_addr;
        logic [31:0] pc;
        logic [31:0] int_res;
    } m2_slot_t;

    e1_slot_t e1;
    m1_slot_t m1;
    m2_slot_t m2;

    // Standalone replicated forwarding selects (Vivado ignores max_fanout on packed struct fields)
    (* max_fanout = 16 *) fwd_int_t e1_fwd_rs1;
    (* max_fanout = 16 *) fwd_int_t e1_fwd_rs2;
    (* max_fanout = 16 *) fwd_fp_t  e1_fwd_fs1;
    (* max_fanout = 16 *) fwd_fp_t  e1_fwd_fs2;
    (* max_fanout = 16 *) fwd_fp_t  e1_fwd_fs3;

    logic        m1_any_trap_r;
    logic        m1_br_mispredict_raw;
    logic [31:0] m1_br_next_pc;
    logic        m1_br_fire;
    (* max_fanout = 16 *) logic m1_br_mispredict;

    // Registered FPU-fast outputs carried from M1 -> M2
    logic [63:0] m2_fpu_fp_res;
    logic [31:0] m2_fpu_int_res;
    logic [4:0]  m2_fpu_fflags;

    // 1-entry D-cache response hold latches for M2 and M1 (handles m2_wb_conflict holds cleanly)
    logic        m2_resp_held;
    logic [63:0] m2_resp_rdata_r;
    logic        m2_resp_fault_r;
    logic        m1_resp_held;
    logic [63:0] m1_resp_rdata_r;
    logic        m1_resp_fault_r;

    logic [31:0] int_mc_busy;
    logic [31:0] fp_mc_busy;

    logic        mul_s1_v, mul_s2_v;
    logic        div_busy;
    logic        cvt_s1_v, cvt_s2_v, cvt_s3_v, cvt_s4_v, cvt_s5_v;
    logic        cvt_s1_rfp, cvt_s2_rfp, cvt_s3_rfp;
    logic        fma_s1_v, fma_s2_v, fma_s3_v, fma_s4_v, fma_s5_v, fma_s6_v, fma_s7_v, fma_s8_v, fma_s9_v, fma_s10_v, fma_s11_v, fma_s12_v;
    logic        fdiv_busy;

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
    logic [5:0]  cvt_out_tag;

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
    assign pipe_empty = !e1.valid && !m1.valid && !m2.valid && !mc_any_busy;

    logic [31:0] drain_trap_pc;
    logic [31:0] drain_trap_cause;
    logic [31:0] drain_trap_val;

    // Stage W registered writeback declarations (used by E1 forwarding; MC results are always captured in Stage D!)
    (* max_fanout = 16 *) logic       w_int_we;
    (* max_fanout = 16 *) logic [4:0] w_int_rd;
    logic [31:0]                      w_int_wd;
    (* max_fanout = 16 *) logic       w_fp_we;
    (* max_fanout = 16 *) logic [4:0] w_fp_rd;
    logic [63:0]                      w_fp_wd;
    logic                             w_retire;
    logic                             w_fp_dirty;
    logic                             w_fflags_we;
    logic [4:0]                       w_fflags;

    // =========================================================================
    // Stage E1: Pre-Decoded FF Forwarding Muxes, Single ALU, Branch, AGU
    // =========================================================================
    // Stage M2 forwards registered ALU/BRANCH/FPU-fast m2.int_res, pre-extended/NaN-boxed
    // m2_lsu_rdata (FWD_M2_LSU / FFWD_M2_LSU), and m2_fpu_fp_res (FFWD_M2_FP) as 0-level FFs!
    // Dedicated local forwarding mux copies isolate u_alu and AGU from u_mul/u_div/u_fpu
    (* keep = "true" *) logic [31:0] e1_rs1_alu, e1_rs2_alu, e1_lsu_base_fwd;
    (* keep = "true" *) logic [31:0] e1_rs1, e1_rs2;
    logic [63:0] e1_fs1, e1_fs2, e1_fs3;

    function automatic logic [31:0] mux_fwd_int(input fwd_int_t sel, input logic [31:0] orig);
        case (sel)
            FWD_M1:     return m1.int_res;
            FWD_M2:     return m2.int_res;
            FWD_M2_LSU: return m2_lsu_rdata[31:0];
            FWD_W:      return w_int_wd;
            default:    return orig;
        endcase
    endfunction

    assign e1_rs1_alu      = mux_fwd_int(e1_fwd_rs1, e1.rs1_val);
    assign e1_rs2_alu      = mux_fwd_int(e1_fwd_rs2, e1.rs2_val);
    assign e1_lsu_base_fwd = mux_fwd_int(e1_fwd_rs1, e1.rs1_val);
    assign e1_rs1          = mux_fwd_int(e1_fwd_rs1, e1.rs1_val);
    assign e1_rs2          = mux_fwd_int(e1_fwd_rs2, e1.rs2_val);

    always_comb begin
        case (e1_fwd_fs1)
            FFWD_M2_LSU: e1_fs1 = m2_lsu_rdata;
            FFWD_M2_FP:  e1_fs1 = m2_fpu_fp_res;
            FFWD_W:      e1_fs1 = w_fp_wd;
            default:     e1_fs1 = e1.fs1_val;
        endcase
        case (e1_fwd_fs2)
            FFWD_M2_LSU: e1_fs2 = m2_lsu_rdata;
            FFWD_M2_FP:  e1_fs2 = m2_fpu_fp_res;
            FFWD_W:      e1_fs2 = w_fp_wd;
            default:     e1_fs2 = e1.fs2_val;
        endcase
        case (e1_fwd_fs3)
            FFWD_M2_LSU: e1_fs3 = m2_lsu_rdata;
            FFWD_M2_FP:  e1_fs3 = m2_fpu_fp_res;
            FFWD_W:      e1_fs3 = w_fp_wd;
            default:     e1_fs3 = e1.fs3_val;
        endcase
    end

    logic [31:0] alu_res;
    logic        alu_br_taken;

    // use_pc and use_imm for FU_ALU are folded into e1.rs1_val / e1.rs2_val at IS -> E1.
    nova_alu #(.WITH_CLMUL(0), .WITH_BRANCH(1)) u_alu (
        .alu_op       (e1.uop.alu_op),
        .br_op        (e1.uop.br_op),
        .a            (e1_rs1_alu),
        .b            (e1_rs2_alu),
        .result       (alu_res),
        .branch_taken (alu_br_taken)
    );

    // Branch / Jump Resolution (E1 computes only taken & target; M1 compares vs prediction
    // and selects next_pc purely from 0-level FFs!)
    logic        e1_is_br;
    logic        e1_br_taken;
    logic [31:0] e1_br_target;

    assign e1_is_br = e1.valid && (e1.uop.fu == FU_BRANCH);

    always_comb begin
        logic        is_jalr;
        logic [31:0] jalr_tgt;

        e1_br_taken  = e1.uop.is_jump || alu_br_taken;
        is_jalr      = (e1.uop.br_op == BR_JALR);
        jalr_tgt     = e1_rs1_alu + e1.uop.imm;
        e1_br_target = is_jalr ? {jalr_tgt[31:1], 1'b0} : e1.pc_target;
    end

    // E1 AGU & D-cache Request (dcache.req_valid gated by !m2_stall so PIPE_MODE never double-fires!)
    logic        e1_is_lsu;
    logic        e1_lsu_valid;
    logic        e1_lsu_dc_req;
    logic [31:0] e1_lsu_addr;
    logic        e1_lsu_misalign;
    logic        e1_lsu_fire;
    logic        e1_lsu_wait_ready;

    assign e1_is_lsu         = e1.valid && (e1.uop.fu == FU_LSU);
    assign e1_lsu_addr       = e1_lsu_base_fwd + e1.uop.imm;
    assign e1_lsu_valid      = e1_is_lsu && !m2_stall && !m2_any_trap && !m1_any_trap_r &&
                               !m1_br_mispredict && (sys_state == ST_RUN);
    assign e1_lsu_misalign   = e1_is_lsu && lsu_misaligned(e1.uop.lsu_op, e1_lsu_addr);
    assign e1_lsu_dc_req     = e1_lsu_valid && !e1_lsu_misalign;
    assign e1_lsu_fire       = e1_lsu_valid && !e1_lsu_misalign;
    // Decoupled from e1_lsu_misalign so AGU never feeds e1_advance -> e1/d_uop CE!
    assign e1_lsu_wait_ready = e1_lsu_valid && !dcache.req_ready;

    assign dcache.req_valid  = e1_lsu_dc_req;
    assign dcache.req_write  = e1.uop.is_store;
    assign dcache.req_atomic = e1.uop.is_atomic;
    assign dcache.req_lsu_op = e1.uop.lsu_op;
    assign dcache.req_addr   = e1_lsu_addr;
    assign dcache.req_size   = lsu_size_of(e1.uop.lsu_op);
    assign dcache.req_wdata   = e1.uop.rs2_is_fp ? e1_fs2 : {32'd0, e1_rs2};
    assign dcache.squash_miss = 1'b0;
    assign dcache.fence_req   = (sys_state == ST_FENCE) && !fence_clean_r;
    assign dcache.clean_req  = (sys_state == ST_FENCE_I_DC) || ((sys_state == ST_FENCE) && fence_clean_r);
    assign dcache.halt_req   = (sys_state == ST_HALT_FLUSH) || (sys_state == ST_HALTED);
    assign dcache.req2_valid = 1'b0;
    assign dcache.req2_addr  = 32'd0;
    assign dcache.req2_size  = 2'd0;

    (* max_fanout = 32 *) logic e1_advance;
    assign e1_advance = !m2_stall && !e1_lsu_wait_ready && !m2_any_trap && !m1_any_trap_r &&
                        !m1_br_mispredict && (sys_state == ST_RUN);

    logic e1_mul_fire, e1_div_fire, e1_cvt_fire, e1_fma_fire, e1_fdiv_fire;
    assign e1_mul_fire  = e1_advance && e1.valid && (e1.uop.fu == FU_MUL);
    assign e1_div_fire  = e1_advance && e1.valid && (e1.uop.fu == FU_DIV);
    assign e1_cvt_fire  = e1_advance && e1.valid && (e1.uop.fu == FU_FP_CVT);
    assign e1_fma_fire  = e1_advance && e1.valid && (e1.uop.fu == FU_FP_FMA);
    assign e1_fdiv_fire = e1_advance && e1.valid && (e1.uop.fu == FU_FP_DIV);

    nova_mul #(.TAG_W(5)) u_mul (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (1'b0),
        .in_valid   (e1_mul_fire),
        .in_op      (e1.uop.md_op),
        .in_a       (e1_rs1),
        .in_b       (e1_rs2),
        .in_tag     (e1.uop.rd),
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
        .in_op      (e1.uop.md_op),
        .in_a       (e1_rs1),
        .in_b       (e1_rs2),
        .in_tag     (e1.uop.rd),
        .out_valid  (div_out_valid),
        .out_result (div_out_res),
        .out_tag    (div_out_rd)
    );

    logic [5:0] fma_tag_pack;
    logic [5:0] fdiv_tag_pack;
    assign fma_out_rd  = fma_tag_pack[4:0];
    assign fdiv_out_rd = fdiv_tag_pack[4:0];

    nova_fpu #(.TAG_W(6), .FAST_PIPE(1'b1)) u_fpu (
        .clk            (clk),
        .n_rst          (n_rst),
        .flush          (1'b0),
        .fast_en        (e1_advance),
        .fast_op        (e1.uop.fpu_op),
        .fast_double    (e1.uop.fp_double),
        .fast_fs1       (e1_fs1),
        .fast_fs2       (e1_fs2),
        .fast_rs1       (e1_rs1),
        .fast_rs2       (e1_rs2),
        .fast_fli_idx   (e1.uop.rs1),
        .fast_fp_res    (fpu_fast_fp_res),
        .fast_int_res   (fpu_fast_int_res),
        .fast_fflags    (fpu_fast_fflags),
        .cvt_valid      (e1_cvt_fire),
        .cvt_op         (e1.uop.fpu_op),
        .cvt_double     (e1.uop.fp_double),
        .cvt_rm         (e1.uop.fp_rm),
        .cvt_fs1        (e1_fs1),
        .cvt_rs1        (e1_rs1),
        .cvt_tag        ({e1.uop.rd_is_fp, e1.uop.rd}),
        .cvt_out_valid  (cvt_out_valid),
        .cvt_out_fp     (cvt_out_fp),
        .cvt_out_int    (cvt_out_int),
        .cvt_out_fflags (cvt_out_fflags),
        .cvt_out_tag    (cvt_out_tag),
        .fma_valid      (e1_fma_fire),
        .fma_op         (e1.uop.fpu_op),
        .fma_double     (e1.uop.fp_double),
        .fma_rm         (e1.uop.fp_rm),
        .fma_a          (e1_fs1),
        .fma_b          (e1_fs2),
        .fma_c          (e1_fs3),
        .fma_tag        ({1'b1, e1.uop.rd}),
        .fma_out_valid  (fma_out_valid),
        .fma_out_res    (fma_out_res),
        .fma_out_fflags (fma_out_fflags),
        .fma_out_tag    (fma_tag_pack),
        .div_valid      (e1_fdiv_fire),
        .div_ready      (fdiv_in_ready),
        .div_op         (e1.uop.fpu_op),
        .div_double     (e1.uop.fp_double),
        .div_rm         (e1.uop.fp_rm),
        .div_a          (e1_fs1),
        .div_b          (e1_fs2),
        .div_tag        ({1'b1, e1.uop.rd}),
        .div_out_valid  (fdiv_out_valid),
        .div_out_res    (fdiv_out_res),
        .div_out_fflags (fdiv_out_fflags),
        .div_out_tag    (fdiv_tag_pack)
    );

    // =========================================================================
    // Stage M1 (Branch Resolve & D-Cache Lookup) / Stage M2 (D-Cache Resp, Trap & Commit)
    // =========================================================================
    logic        m2_has_lsu_r;
    logic        m2_pre_trap_r;
    logic        m2_has_lsu;
    logic        m2_lsu_done;
    logic [63:0] m2_lsu_rdata;
    logic        m2_lsu_fault;
    logic        m2_wb_conflict_r;
    logic        m2_wb_conflict;

    assign m2_has_lsu   = m2_has_lsu_r;
    assign m2_lsu_done  = m2_resp_held || dcache.resp_valid;
    assign m2_lsu_rdata = m2_resp_held ? m2_resp_rdata_r : dcache.resp_rdata;
    assign m2_lsu_fault = m2_resp_held ? m2_resp_fault_r : dcache.resp_fault;

    // Registered single-port RF write collision flag (0-level FF -> cuts m2 -> e1_advance!)
    assign m2_wb_conflict = m2_wb_conflict_r && !m2_pre_trap_r;

    assign m2_stall = (m2_has_lsu_r && !m2_resp_held && !dcache.resp_valid) || m2_wb_conflict;

    logic        m2_any_trap;
    logic [31:0] m2_trap_pc;
    logic [31:0] m2_trap_cause;
    logic [31:0] m2_trap_val;

    assign m2_any_trap = m2_pre_trap_r || (m2_has_lsu_r && m2_lsu_fault);

    always_comb begin
        m2_trap_pc    = m2.pc;
        m2_trap_cause = 32'd0;
        m2_trap_val   = 32'd0;

        if (m2.valid) begin
            if (m2.trap_valid) begin
                m2_trap_cause = m2.trap_cause;
                m2_trap_val   = m2.trap_val;
            end
            else if (m2.is_lsu && m2_lsu_fault) begin
                m2_trap_cause = (m2.is_lsu_store || (m2.is_lsu_atomic && m2.lsu_op != LSU_LR)) ?
                                CAUSE_STORE_ACCESS_FAULT : CAUSE_LOAD_ACCESS_FAULT;
                m2_trap_val   = m2.lsu_addr;
            end
        end
    end

    logic m2_commit;
    assign m2_commit            = m2.valid && !m2_stall && !m2_any_trap;
    assign m1_br_mispredict_raw = (m1.br_taken != m1.br_pred_taken) ||
                                  (m1.br_taken && (m1.br_target[31:1] != m1.br_pred_target[31:1]));
    assign m1_br_next_pc        = m1.br_taken ? m1.br_target : m1.br_link_pc;
    assign m1_br_fire           = m1.valid && m1.br_valid && !m2_stall && !m2_any_trap;
    assign m1_br_mispredict     = m1_br_fire && m1_br_mispredict_raw;

    // =========================================================================
    // Stage W: Merged Single-Port Writeback (M2->W + Multi-Cycle)
    // =========================================================================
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

        // Multi-cycle units are guaranteed mutually exclusive by scoreboard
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

    // Single write port per register file (guaranteed non-overlapping!)
    assign rf_int_we = w_int_we || mc_int_we;
    assign rf_int_rd = w_int_we ? w_int_rd : mc_int_rd;
    assign rf_int_wd = w_int_we ? w_int_wd : mc_int_wd;

    assign rf_fp_we  = w_fp_we || mc_fp_we;
    assign rf_fp_rd  = w_fp_we ? w_fp_rd : mc_fp_rd;
    assign rf_fp_wd  = w_fp_we ? w_fp_wd : mc_fp_wd;

    logic [1:0] total_retire_cnt;
    assign total_retire_cnt = {1'b0, w_retire} + {1'b0, sys_retire_1};

    // =========================================================================
    // CSR File Instance
    // =========================================================================
    nova_csr #(
        .HART_ID          (HART_ID),
        .MISA_EXT         (NOVA_MISA_EXT),
        .MAX_RETIRE       (2),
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
        .fp_dirty_set  (w_fp_dirty || mc_fp_dirty_r),
        .fflags_we     (w_fflags_we || mc_fflags_we_r),
        .fflags_set    ((w_fflags_we ? w_fflags : 5'd0) | (mc_fflags_we_r ? mc_fflags_r : 5'd0)),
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
    // Stage D Hazard Checks & System Execution Control
    // =========================================================================
    // Loads and FPU-fast forward from Stage M2 -> E1 (2-cycle latency!), so RAW stalls only on E1
    // non-ALU producers and in-flight multi-cycle scoreboards (MC ops are already set in *_mc_busy).
    function automatic logic int_reg_hazard(input logic [4:0] r);
        if (r == 5'd0) begin
            return 1'b0;
        end
        if (e1.valid && e1.uop.rd_we && !e1.uop.rd_is_fp && (e1.uop.rd == r) &&
            !(e1.uop.fu inside {FU_ALU, FU_BRANCH})) begin
            return 1'b1;
        end
        if (int_mc_busy[r]) begin
            return 1'b1;
        end
        return 1'b0;
    endfunction

    function automatic logic fp_reg_hazard(input logic [4:0] r);
        if (e1.valid && e1.uop.rd_we && e1.uop.rd_is_fp && (e1.uop.rd == r)) begin
            return 1'b1;
        end
        if (fp_mc_busy[r]) begin
            return 1'b1;
        end
        return 1'b0;
    endfunction

    logic d_hazard;
    always_comb begin
        logic d_is_mc;
        d_hazard = 1'b0;
        d_is_mc  = (d_uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
        // Serialize behind iterative DIV / FDIV so M1/M2/W stay empty on completion
        if (div_busy || fdiv_busy ||
            (e1.valid && (e1.uop.fu inside {FU_DIV, FU_FP_DIV}))) begin
            d_hazard = 1'b1;
        end
        if (d_uop.rs1_used && !d_uop.rs1_is_fp && int_reg_hazard(d_uop.rs1)) d_hazard = 1'b1;
        if (d_uop.rs2_used && !d_uop.rs2_is_fp && int_reg_hazard(d_uop.rs2)) d_hazard = 1'b1;
        if (d_uop.rs1_used &&  d_uop.rs1_is_fp && fp_reg_hazard(d_uop.rs1))  d_hazard = 1'b1;
        if (d_uop.rs2_used &&  d_uop.rs2_is_fp && fp_reg_hazard(d_uop.rs2))  d_hazard = 1'b1;
        if (d_uop.rs3_used                     && fp_reg_hazard(d_uop.rs3))  d_hazard = 1'b1;
        // WAW hazards vs in-flight multi-cycle ops, AND multi-cycle op vs any older in-pipe writer
        // (prevents 2-cyc MUL/5-cyc CVT completing before an older 3-cyc ALU or missing load to same rd!)
        if (d_uop.rd_we && !d_uop.rd_is_fp && (d_uop.rd != 5'd0)) begin
            if (int_mc_busy[d_uop.rd]) d_hazard = 1'b1;
            if (e1.valid && e1.uop.rd_we && !e1.uop.rd_is_fp && (e1.uop.rd == d_uop.rd) &&
                (d_is_mc || (e1.uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT}))) d_hazard = 1'b1;
            if (d_is_mc && m1.valid && m1.rd_we && !m1.rd_is_fp && (m1.rd == d_uop.rd)) d_hazard = 1'b1;
            if (d_is_mc && m2.valid && m2.rd_we && !m2.rd_is_fp && (m2.rd == d_uop.rd)) d_hazard = 1'b1;
        end
        if (d_uop.rd_we && d_uop.rd_is_fp) begin
            if (fp_mc_busy[d_uop.rd]) d_hazard = 1'b1;
            if (e1.valid && e1.uop.rd_we && e1.uop.rd_is_fp && (e1.uop.rd == d_uop.rd) &&
                (d_is_mc || (e1.uop.fu inside {FU_FP_CVT, FU_FP_FMA, FU_FP_DIV}))) d_hazard = 1'b1;
            if (d_is_mc && m1.valid && m1.rd_we && m1.rd_is_fp && (m1.rd == d_uop.rd)) d_hazard = 1'b1;
            if (d_is_mc && m2.valid && m2.rd_we && m2.rd_is_fp && (m2.rd == d_uop.rd)) d_hazard = 1'b1;
        end
        // Structural MC port guards
        // Prevent MUL (2 cyc) colliding with CVT-int (5 cyc) on mc_int_we
        if (d_uop.fu == FU_MUL &&
            ((cvt_s1_v && !cvt_s1_rfp) || (cvt_s2_v && !cvt_s2_rfp) || (cvt_s3_v && !cvt_s3_rfp) ||
             (e1.valid && (e1.uop.fu == FU_FP_CVT) && !e1.uop.rd_is_fp))) d_hazard = 1'b1;
        // Drain E1/M1/M2 before iterative DIV/FDIV so single-port RF never collides during a miss
        if (d_uop.fu == FU_DIV && (e1.valid || m1.valid || m2.valid || mul_s1_v ||
            cvt_s1_v || cvt_s2_v || cvt_s3_v || cvt_s4_v)) d_hazard = 1'b1;
        if (d_uop.fu == FU_FP_DIV && (e1.valid || m1.valid || m2.valid ||
            cvt_s1_v || cvt_s2_v || cvt_s3_v || cvt_s4_v ||
            fma_s1_v || fma_s2_v || fma_s3_v || fma_s4_v || fma_s5_v || fma_s6_v ||
            fma_s7_v || fma_s8_v || fma_s9_v || fma_s10_v || fma_s11_v)) d_hazard = 1'b1;
        // Prevent CVT-fp (5 cyc) colliding with FMA (12 cyc) on mc_fp_we even across stalls!
        if (d_uop.fu == FU_FP_CVT && d_uop.rd_is_fp &&
            (fma_s1_v || fma_s2_v || fma_s3_v || fma_s4_v || fma_s5_v || fma_s6_v || fma_s7_v ||
             (e1.valid && (e1.uop.fu == FU_FP_FMA)))) d_hazard = 1'b1;
    end

    logic d_is_special;
    assign d_is_special = d_fq.fault || d_uop.illegal || d_uop.serializing || d_uop.is_atomic;

    logic        d_issue;
    logic        d_enter_sys;
    logic        sys_redirect_valid;
    logic [31:0] sys_redirect_pc;
    logic        d_atomic_inflight;
    logic        sys_wfi_sleep;
    logic        sys_csr_writes_instret;

    assign d_atomic_inflight = (e1.valid && e1.uop.is_atomic) ||
                               (m1.valid && m1.is_lsu_atomic) ||
                               (m2.valid && m2.is_lsu_atomic);

    assign d_enter_sys   = (sys_state == ST_RUN) && !m2_any_trap && !m1_any_trap_r && !m1_br_mispredict &&
                           pipe_empty && d_valid && !d_atomic_inflight &&
                           (csr_irq_pending || (d_is_special && !d_uop.is_atomic));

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
    // on branch mispredict or M2 trap, so d_issue & d_fq CE never depend on m1_br_mispredict!
    logic is_can_issue;
    (* max_fanout = 16 *) logic d_can_go;
    assign is_can_issue = (sys_state == ST_RUN) && !m2_stall && !(e1_is_lsu && !dcache.req_ready) && !m1_any_trap_r;

    always_comb begin
        d_can_go = 1'b0;
        if (!csr_irq_pending && d_valid && !d_atomic_inflight) begin
            if (d_is_special) begin
                if (pipe_empty && !d_fq.fault && !d_uop.illegal && d_uop.is_atomic) begin
                    d_can_go = 1'b1;
                end
            end
            else if (!d_hazard) begin
                d_can_go = 1'b1;
            end
        end
    end
    assign d_issue = is_can_issue && d_can_go;

    // Pop FQ into registered IS slot (or bypass directly from F2D when IS and FQ are empty)
    assign fq_pop       = (sys_state == ST_RUN) && (fq_count != 3'd0) && (!d_valid || d_issue);
    assign f2d_bypass_d = (sys_state == ST_RUN) && (fq_count == 3'd0) && (!d_valid || d_issue) && f2d_v;

    assign flush_e1       = m2_any_trap || m1_br_mispredict || sys_redirect_valid || (sys_state == ST_TRAP_DRAIN);
    assign redirect_valid = sys_redirect_valid || m1_br_mispredict;
    assign redirect_pc    = sys_redirect_valid ? sys_redirect_pc : m1_br_next_pc;
    assign flush_frontend = redirect_valid || m2_any_trap || sys_wfi_sleep;

    assign bp_upd_valid      = m1_br_fire;
    assign bp_upd_pc         = m1.pc;
    assign bp_upd_is_rvc     = m1.br_is_rvc;
    assign bp_upd_is_cond    = m1.br_is_cond;
    assign bp_upd_type       = m1.br_type;
    assign bp_upd_taken      = m1.br_taken;
    assign bp_upd_target     = m1.br_target;
    assign bp_upd_mispredict = m1_br_mispredict;
    assign bp_upd_ghr        = m1.br_ghr;
    assign bp_flush_all      = sys_redirect_valid || m2_any_trap;

    assign halted  = (sys_state == ST_HALT_FLUSH) || (sys_state == ST_HALTED);
    assign flushed = (sys_state == ST_HALTED);

    // Pre-decode next-cycle E1 forwarding selects in Stage IS (0-level FFs in Stage E1!):
    // M2 forwards ALU/BRANCH/FPU-fast int_res, pre-extended/NaN-boxed m2_lsu_rdata, and m2_fpu_fp_res.
    logic e1_to_m1_fwd;
    logic m1_to_m2_int, m1_to_m2_fp;
    logic m2_to_w_int, m2_to_w_fp;

    assign e1_to_m1_fwd = e1.valid && e1.uop.rd_we && !e1.uop.rd_is_fp && (e1.uop.rd != 5'd0) &&
                          (e1.uop.fu inside {FU_ALU, FU_BRANCH});
    assign m1_to_m2_int = m1.valid && !m1.is_mc_launched && m1.rd_we && !m1.rd_is_fp && (m1.rd != 5'd0);
    assign m1_to_m2_fp  = m1.valid && !m1.is_mc_launched && m1.rd_we &&  m1.rd_is_fp;
    assign m2_to_w_int  = m2_commit && m2.rd_we && !m2.rd_is_fp && !m2.is_mc_launched && (m2.rd != 5'd0);
    assign m2_to_w_fp   = m2_commit && m2.rd_we &&  m2.rd_is_fp && !m2.is_mc_launched;

    function automatic fwd_int_t calc_fwd_int(input logic [4:0] r);
        if (r == 5'd0) begin
            return FWD_ORIG;
        end
        else if (e1_to_m1_fwd && (e1.uop.rd == r)) begin
            return FWD_M1;
        end
        else if (m1_to_m2_int && (m1.rd == r)) begin
            return m1.is_lsu ? FWD_M2_LSU : FWD_M2;
        end
        else if (m2_to_w_int && (m2.rd == r)) begin
            return FWD_W;
        end
        else begin
            return FWD_ORIG;
        end
    endfunction

    function automatic fwd_fp_t calc_fwd_fp(input logic [4:0] r);
        if (m1_to_m2_fp && (m1.rd == r)) begin
            return m1.is_lsu ? FFWD_M2_LSU : FFWD_M2_FP;
        end
        else if (m2_to_w_fp && (m2.rd == r)) begin
            return FFWD_W;
        end
        else begin
            return FFWD_ORIG;
        end
    endfunction

    // =========================================================================
    // Main Sequential Pipeline Update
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
            d_valid          <= 1'b0;
            drain_trap_pc    <= 32'd0;
            drain_trap_cause <= 32'd0;
            drain_trap_val   <= 32'd0;
            e1               <= '0;
            e1_fwd_rs1       <= FWD_ORIG;
            e1_fwd_rs2       <= FWD_ORIG;
            e1_fwd_fs1       <= FFWD_ORIG;
            e1_fwd_fs2       <= FFWD_ORIG;
            e1_fwd_fs3       <= FFWD_ORIG;
            bp_u_valid_r      <= 1'b0;
            bp_u_pc_r         <= 32'd0;
            bp_u_is_rvc_r     <= 1'b0;
            bp_u_is_cond_r    <= 1'b0;
            bp_u_type_r       <= 2'd0;
            bp_u_taken_r      <= 1'b0;
            bp_u_target_r     <= 32'd0;
            bp_u_mispredict_r <= 1'b0;
            bp_u_ghr_r        <= '0;
            bp_u_flush_all_r  <= 1'b0;
            m1               <= '0;
            m2               <= '0;
            m1_any_trap_r    <= 1'b0;
            m2_has_lsu_r     <= 1'b0;
            m2_pre_trap_r    <= 1'b0;
            m2_wb_conflict_r <= 1'b0;
            m2_fpu_fp_res    <= 64'd0;
            m2_fpu_int_res   <= 32'd0;
            m2_fpu_fflags    <= 5'd0;
            m2_resp_held     <= 1'b0;
            m2_resp_rdata_r  <= 64'd0;
            m2_resp_fault_r  <= 1'b0;
            m1_resp_held     <= 1'b0;
            m1_resp_rdata_r  <= 64'd0;
            m1_resp_fault_r  <= 1'b0;
            w_int_we         <= 1'b0;
            w_int_rd         <= 5'd0;
            w_int_wd         <= 32'd0;
            w_fp_we          <= 1'b0;
            w_fp_rd          <= 5'd0;
            w_fp_wd          <= 64'd0;
            w_retire         <= 1'b0;
            w_fp_dirty       <= 1'b0;
            w_fflags_we      <= 1'b0;
            w_fflags         <= 5'd0;
            mc_fflags_we_r   <= 1'b0;
            mc_fflags_r      <= 5'd0;
            mc_fp_dirty_r    <= 1'b0;
            int_mc_busy      <= 32'd0;
            fp_mc_busy       <= 32'd0;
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
            bp_u_ghr_r        <= bp_upd_ghr;
            bp_u_flush_all_r  <= bp_flush_all;

            // 1-cycle registered MC fflags/dirty into u_csr (severs u_divsqrt/u_cvt -> u_csr!)
            mc_fflags_we_r <= mc_fflags_we;
            mc_fflags_r    <= mc_fflags;
            mc_fp_dirty_r  <= mc_fp_we;

            // Track multi-cycle occupancy
            mul_s1_v   <= e1_mul_fire;
            mul_s2_v   <= mul_s1_v;
            cvt_s1_v   <= e1_cvt_fire;
            cvt_s1_rfp <= e1.uop.rd_is_fp;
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
            fma_s11_v  <= fma_s10_v;
            fma_s12_v  <= fma_s11_v;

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

            // Multi-cycle scoreboards
            if (mc_int_we) begin
                int_mc_busy[mc_int_rd] <= 1'b0;
            end
            if (e1_mul_fire || e1_div_fire || (e1_cvt_fire && !e1.uop.rd_is_fp)) begin
                if (e1.uop.rd != 5'd0) begin
                    int_mc_busy[e1.uop.rd] <= 1'b1;
                end
            end

            if (mc_fp_we) begin
                fp_mc_busy[mc_fp_rd] <= 1'b0;
            end
            if (e1_fma_fire || e1_fdiv_fire || (e1_cvt_fire && e1.uop.rd_is_fp)) begin
                fp_mc_busy[e1.uop.rd] <= 1'b1;
            end

            // Stage IS pre-decoded slot valid update (payload d_fq updates in separate non-reset FF below!)
            if (flush_frontend || d_enter_sys) begin
                d_valid <= 1'b0;
            end
            else if (f2d_bypass_d || fq_pop) begin
                d_valid <= 1'b1;
            end
            else if (d_issue) begin
                d_valid <= 1'b0;
            end

            // System FSM transitions (all redirects/traps/retires registered into ST_SYS_COMMIT!)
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
                        sys_fq_r        <= d_fq;
                        sys_uop_r       <= d_uop;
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

            // Stage M2 -> W register update
            w_int_we    <= 1'b0;
            w_fp_we     <= 1'b0;
            w_retire    <= m2_commit;
            w_fp_dirty  <= 1'b0;
            w_fflags_we <= 1'b0;
            w_fflags    <= 5'd0;

            if (sys_csr_ok_we) begin
                w_int_we <= 1'b1;
                w_int_rd <= sys_csr_rd;
                w_int_wd <= csr_rdata;
            end
            else if (m2_commit) begin
                if (m2.rd_we && !m2.is_mc_launched) begin
                    if (m2.rd_is_fp) begin
                        w_fp_we    <= 1'b1;
                        w_fp_rd    <= m2.rd;
                        w_fp_wd    <= m2.is_lsu ? m2_lsu_rdata : m2_fpu_fp_res;
                        w_fp_dirty <= 1'b1;
                    end
                    else if (m2.rd != 5'd0) begin
                        w_int_we <= 1'b1;
                        w_int_rd <= m2.rd;
                        w_int_wd <= m2.is_lsu ? m2_lsu_rdata[31:0] : m2.int_res;
                    end
                end
                if (m2.is_fp_fast) begin
                    w_fflags_we <= 1'b1;
                    w_fflags    <= m2_fpu_fflags;
                end
            end

            // Stage E1 -> M1 -> M2 register update (+ M1/M2 response hold latches on m2_wb_conflict)
            if (m2_any_trap || sys_redirect_valid || (sys_state == ST_TRAP_DRAIN)) begin
                m2               <= '0;
                m2_has_lsu_r     <= 1'b0;
                m2_pre_trap_r    <= 1'b0;
                m1               <= '0;
                m1_any_trap_r    <= 1'b0;
                m2_wb_conflict_r <= 1'b0;
                m2_resp_held     <= 1'b0;
                m1_resp_held     <= 1'b0;
            end
            else if (m2_stall) begin
                m2_wb_conflict_r <= m2.valid && !m2.trap_valid && m2.rd_we && !m2.is_mc_launched && (
                    (!m2.rd_is_fp && (m2.rd != 5'd0) && (cvt_s3_v && !cvt_s3_rfp)) ||
                    ( m2.rd_is_fp                    && (fma_s10_v || (cvt_s3_v &&  cvt_s3_rfp)))
                );
                if (m2_has_lsu && !m2_resp_held && dcache.resp_valid) begin
                    m2_resp_held    <= 1'b1;
                    m2_resp_rdata_r <= dcache.resp_rdata;
                    m2_resp_fault_r <= dcache.resp_fault;
                end
                else if ((!m2_has_lsu || m2_resp_held) && m1.valid && m1.is_lsu && !m1.trap_valid &&
                         !m1_resp_held && dcache.resp_valid) begin
                    m1_resp_held    <= 1'b1;
                    m1_resp_rdata_r <= dcache.resp_rdata;
                    m1_resp_fault_r <= dcache.resp_fault;
                end
            end
            else begin
                // M1 -> M2
                m2.valid          <= m1.valid;
                m2_has_lsu_r      <= m1.valid && m1.is_lsu && !m1.trap_valid;
                m2_pre_trap_r     <= m1.valid && m1.trap_valid;
                m2.rd_we          <= m1.rd_we;
                m2.rd_is_fp       <= m1.rd_is_fp;
                m2.rd             <= m1.rd;
                m2.is_lsu         <= m1.is_lsu;
                m2.is_lsu_load    <= m1.is_lsu_load;
                m2.is_lsu_store   <= m1.is_lsu_store;
                m2.is_lsu_atomic  <= m1.is_lsu_atomic;
                m2.lsu_op         <= m1.lsu_op;
                m2.alu_ready      <= m1.alu_ready;
                m2.is_fp_fast     <= m1.is_fp_fast;
                m2.trap_valid     <= m1.trap_valid;
                m2.is_mc_launched <= m1.is_mc_launched;
                m2.trap_val       <= m1.trap_val;
                m2.trap_cause     <= m1.trap_cause;
                m2.lsu_addr       <= m1.lsu_addr;
                m2.pc             <= m1.pc;
                m2.int_res        <= m1.is_fp_fast ? fpu_fast_int_res : m1.int_res;
                m2_fpu_fp_res     <= fpu_fast_fp_res;
                m2_fpu_int_res    <= fpu_fast_int_res;
                m2_fpu_fflags     <= fpu_fast_fflags;
                if (m1_resp_held) begin
                    m2_resp_held    <= 1'b1;
                    m2_resp_rdata_r <= m1_resp_rdata_r;
                    m2_resp_fault_r <= m1_resp_fault_r;
                end
                else if ((!m2_has_lsu || m2_resp_held) && m1.valid && m1.is_lsu && !m1.trap_valid &&
                         dcache.resp_valid) begin
                    m2_resp_held    <= 1'b1;
                    m2_resp_rdata_r <= dcache.resp_rdata;
                    m2_resp_fault_r <= dcache.resp_fault;
                end
                else begin
                    m2_resp_held    <= 1'b0;
                end
                m1_resp_held      <= 1'b0;
                m2_wb_conflict_r  <= m1.valid && !m1.trap_valid && m1.rd_we && !m1.is_mc_launched && (
                    (!m1.rd_is_fp && (m1.rd != 5'd0) && (e1_mul_fire || (cvt_s3_v && !cvt_s3_rfp))) ||
                    ( m1.rd_is_fp                    && (fma_s10_v   || (cvt_s3_v &&  cvt_s3_rfp)))
                );

                // E1 -> M1
                m1            <= '0;
                m1_any_trap_r <= 1'b0;
                if (e1_advance && e1.valid) begin
                    m1.valid          <= 1'b1;
                    m1.pc             <= e1.pc;
                    m1.rd_we          <= e1.uop.rd_we;
                    m1.rd_is_fp       <= e1.uop.rd_is_fp;
                    m1.rd             <= e1.uop.rd;
                    m1.is_lsu         <= e1_is_lsu;
                    m1.is_lsu_load    <= e1_is_lsu && e1.uop.is_load;
                    m1.is_lsu_store   <= e1_is_lsu && e1.uop.is_store;
                    m1.is_lsu_atomic  <= e1_is_lsu && e1.uop.is_atomic;
                    m1.lsu_op         <= e1.uop.lsu_op;
                    m1.lsu_addr       <= e1_lsu_addr;
                    m1.is_mc_launched <= (e1.uop.fu inside {FU_MUL, FU_DIV, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
                    if (e1.uop.fu == FU_ALU) begin
                        m1.alu_ready <= 1'b1;
                        m1.int_res   <= alu_res;
                    end
                    else if (e1.uop.fu == FU_BRANCH) begin
                        m1.alu_ready      <= e1.uop.rd_we;
                        m1.int_res        <= e1.link_pc;
                        m1.br_valid       <= 1'b1;
                        m1.br_taken       <= e1_br_taken;
                        m1.br_pred_taken  <= e1.pred_taken;
                        m1.br_is_cond     <= e1.uop.is_branch;
                        m1.br_is_rvc      <= e1.uop.is_compressed;
                        m1.br_type        <= classify_br_type(e1.uop);
                        m1.br_ghr         <= e1.ghr;
                        m1.br_target      <= e1_br_target;
                        m1.br_link_pc     <= e1.link_pc;
                        m1.br_pred_target <= e1.pred_target;
                    end
                    else if (e1.uop.fu == FU_FP_FAST) begin
                        m1.is_fp_fast <= 1'b1;
                    end
                    else if (e1_is_lsu && e1_lsu_misalign) begin
                        m1.trap_valid <= 1'b1;
                        m1.trap_cause <= (e1.uop.is_store || (e1.uop.is_atomic && e1.uop.lsu_op != LSU_LR)) ?
                                         CAUSE_STORE_MISALIGNED : CAUSE_LOAD_MISALIGNED;
                        m1.trap_val   <= e1_lsu_addr;
                        m1_any_trap_r <= 1'b1;
                    end
                end
            end

            // Stage D -> E1 register update (only valid bit depends on flush_e1/d_issue;
            // payload loads unconditionally on e1_advance to keep d_hazard fanout tiny!)
            if (flush_e1) begin
                e1.valid <= 1'b0;
            end
            else if (e1_advance) begin
                logic fold_pc;
                logic fold_imm;
                fold_pc        = (d_uop.fu == FU_ALU) && d_uop.use_pc;
                fold_imm       = (d_uop.fu == FU_ALU) && d_uop.use_imm;
                e1.valid       <= d_can_go;
                e1.pc          <= d_fq.pc;
                e1.link_pc     <= d_fq.pc + (d_uop.is_compressed ? 32'd2 : 32'd4);
                e1.pc_target   <= d_fq.pc + d_uop.imm;
                e1.raw_insn    <= d_fq.raw_insn;
                e1.pred_taken  <= d_fq.pred_taken;
                e1.pred_target <= d_fq.pred_target;
                e1.ghr         <= d_fq.ghr;
                e1.uop         <= d_uop;
                e1_fwd_rs1     <= fold_pc  ? FWD_ORIG : calc_fwd_int(d_uop.rs1);
                e1_fwd_rs2     <= fold_imm ? FWD_ORIG : calc_fwd_int(d_uop.rs2);
                e1_fwd_fs1     <= calc_fwd_fp(d_uop.rs1);
                e1_fwd_fs2     <= calc_fwd_fp(d_uop.rs2);
                e1_fwd_fs3     <= calc_fwd_fp(d_uop.rs3);
                e1.rs1_val     <= fold_pc  ? d_fq.pc   : rf_int_r0;
                e1.rs2_val     <= fold_imm ? d_uop.imm : rf_int_r1;
                e1.fs1_val     <= rf_fp_r0;
                e1.fs2_val     <= rf_fp_r1;
                e1.fs3_val     <= rf_fp_r2;
            end
            else if (e1.valid) begin
                // Capture live forwards while E1 is stalled; preserve FWD_M2_LSU / FFWD_M2_LSU
                // while m2_stall is asserted so m2_lsu_rdata is sampled only when valid!
                if (!((e1_fwd_rs1 == FWD_M2_LSU) && m2_stall)) begin
                    e1_fwd_rs1 <= FWD_ORIG;
                    e1.rs1_val <= e1_rs1;
                end
                if (!((e1_fwd_rs2 == FWD_M2_LSU) && m2_stall)) begin
                    e1_fwd_rs2 <= FWD_ORIG;
                    e1.rs2_val <= e1_rs2;
                end
                if (!((e1_fwd_fs1 == FFWD_M2_LSU) && m2_stall)) begin
                    e1_fwd_fs1 <= FFWD_ORIG;
                    e1.fs1_val <= e1_fs1;
                end
                if (!((e1_fwd_fs2 == FFWD_M2_LSU) && m2_stall)) begin
                    e1_fwd_fs2 <= FFWD_ORIG;
                    e1.fs2_val <= e1_fs2;
                end
                if (!((e1_fwd_fs3 == FFWD_M2_LSU) && m2_stall)) begin
                    e1_fwd_fs3 <= FFWD_ORIG;
                    e1.fs3_val <= e1_fs3;
                end
            end
        end
    end

    // Stage IS front slot payload (no async reset; CE decoupled from flush_frontend & m1_br_mispredict!)
    (* max_fanout = 16 *) logic d_reload_en;
    assign d_reload_en = (sys_state == ST_RUN) && (!d_valid || d_issue);

    always_ff @(posedge clk) begin
        if (d_reload_en) begin
            d_fq <= (fq_count == 3'd0) ? f2d_fq_entry : id_in_fq;
        end
    end
endmodule
