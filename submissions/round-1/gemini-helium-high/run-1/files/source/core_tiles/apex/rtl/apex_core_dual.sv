`ifndef APEX_CORE_DUAL_SV
`define APEX_CORE_DUAL_SV
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "apex_rvc_expand.sv"
`include "apex_decode.sv"
`include "apex_alu.sv"
`include "apex_mdu.sv"
`include "apex_fpu.sv"
`include "apex_csr.sv"
`include "apex_bpred_banked.sv"
`include "apex_fetch_queue.sv"
`include "apex_icache.sv"
`include "apex_dcache.sv"

// Prism-Apex 2-wide in-order superscalar RV32IMAFDC + Zba/Zbb/Zbc/Zbs + Zicond + Zicsr + Zifencei core.
//
// Front-end:
//   - Sequential 64-bit I$ beat fetch into a 12-parcel decoupled fetch queue (apex_fetch_queue).
//   - Zero bubbles for 16-bit compressed instructions and beat-spanning 32-bit instructions.
//   - 4-bank parcel-interleaved BTB + Gshare + RAS (apex_bpred_banked) with exact direct-jump
//     target resolution and BTFNT fallback for cold backward conditional branches.
//
// Execution (lockstep 2-wide in-order):
//   - Pipe 0 (full): ALU/B/Zicond, Branch/JAL/JALR, Load/Store/FLoad/FStore/AMO, MDU, FPU, CSR, SYS.
//   - Pipe 1 (secondary): ALU/B/Zicond/LUI/AUIPC, or Branch when Pipe 0 is not Branch/CSR/SYS.
//   - Exact traps & interrupts: Pipe 0 faults squash Pipe 1; interrupts commit cleanly between instructions.
module apex_core_dual #(
    parameter logic [31:0] RESET_PC  = 32'h00000000,
    parameter logic [31:0] HART_ID   = 32'd0,
    parameter int          ICACHE_KB = 32,
    parameter int          DCACHE_KB = 32,
    parameter int          IWAYS     = 2,
    parameter int          DWAYS     = 2,
    parameter int          SB_DEPTH  = 8,
    parameter int          BTB_BITS     = 9,
    parameter int          GHR_BITS     = 11,
    parameter int          RAS_DEPTH    = 8,
    parameter bit          EXTERNAL_FPU = 1'b0
) (
    input  logic        clk,
    input  logic        n_rst,

    // Synchronous interrupt inputs
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,

    // Direct banked RAM read port (shared between I$ and D$; D$ has priority)
    output logic        ram_rd_valid,
    output logic [31:0] ram_rd_addr,
    input  logic        ram_rd_ready,
    input  logic        ram_rd_resp_valid,
    input  logic [63:0] ram_rd_resp_data,

    // Global commit / atomic port (from D$)
    output core_uarch_pkg::apex_commit_cmd_t ram_cm_cmd,
    output logic [31:0]                      ram_cm_addr,
    output logic [63:0]                      ram_cm_wdata,
    output logic [7:0]                       ram_cm_mask,
    output core_uarch_pkg::apex_amo_op_t     ram_cm_amo_op,
    input  logic                             ram_cm_ack,
    input  logic [31:0]                      ram_cm_rdata,

    // Snoop invalidation broadcast
    input  logic        snoop_inv_valid,
    input  logic [31:0] snoop_inv_addr,
    input  logic [7:0]  snoop_inv_src_hart,
    input  logic        snoop_inv_from_ext,
    input  logic [63:0] snoop_inv_wdata,
    input  logic [7:0]  snoop_inv_mask,

    // Uncached ROM fetch port
    output logic        i_uc_valid,
    output logic [31:0] i_uc_addr,
    input  logic        i_uc_ready,
    input  logic [63:0] i_uc_rdata,
    input  logic        i_uc_error,

    // Uncached ROM/MMIO data port
    output logic        d_uc_valid,
    output logic        d_uc_write,
    output logic [31:0] d_uc_addr,
    output logic [63:0] d_uc_wdata,
    output logic [7:0]  d_uc_mask,
    input  logic        d_uc_ready,
    input  logic [63:0] d_uc_rdata,
    input  logic        d_uc_error,

    // Optional shared external FPU interface (used when EXTERNAL_FPU == 1)
    output logic                             fpu_req_valid,
    output core_uarch_pkg::apex_fpu_op_t     fpu_req_op,
    output logic                             fpu_req_is_dp,
    output logic [2:0]                       fpu_req_rm,
    output logic [63:0]                      fpu_req_rs1_f,
    output logic [63:0]                      fpu_req_rs2_f,
    output logic [63:0]                      fpu_req_rs3_f,
    output logic [31:0]                      fpu_req_rs1_i,
    input  logic                             fpu_resp_done,
    input  logic [63:0]                      fpu_resp_f_result,
    input  logic [31:0]                      fpu_resp_i_result,
    input  logic [4:0]                       fpu_resp_fflags,

    // Simulation halt status
    output logic        halted,
    output logic        flushed
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    localparam int RAS_W = $clog2(RAS_DEPTH);

    // =========================================================================
    // Register files (2-write-port GPR, 1-write-port 64-bit FPR; LUTRAM-friendly)
    // =========================================================================
    (* ram_style = "distributed" *) logic [31:0] gpr0 [0:31];
    (* ram_style = "distributed" *) logic [31:0] gpr1 [0:31];
    logic [31:0] gpr_ver; // Live-value table: 0 = gpr0 latest, 1 = gpr1 latest
    (* ram_style = "distributed" *) logic [63:0] fpr [0:31];
    logic        wb0_wen, wb1_wen;
    logic [4:0]  wb0_rd, wb1_rd;
    logic [31:0] wb0_data, wb1_data;
    logic        fwb_wen;
    logic [4:0]  fwb_rd;
    logic [63:0] fwb_data;

    // Synthesizable 2W-NR GPR via dual LUTRAM banks + LVT bit per register.
    // Note: wb0_rd != wb1_rd is guaranteed whenever wb0_wen && wb1_wen.
    logic [31:0] gpr [0:31];
    for (genvar r = 0; r < 32; r++) begin : g_gpr_view
        assign gpr[r] = (r == 0) ? 32'd0 : (gpr_ver[r] ? gpr1[r] : gpr0[r]);
    end

    initial begin
        for (int i = 0; i < 32; i++) begin
            gpr0[i] = 32'd0;
            gpr1[i] = 32'd0;
            fpr[i]  = 64'd0;
        end
    end

    always_ff @(posedge clk) begin
        if (wb0_wen && wb0_rd != 5'd0) begin
            gpr0[wb0_rd] <= wb0_data;
        end
        if (wb1_wen && wb1_rd != 5'd0) begin
            gpr1[wb1_rd] <= wb1_data;
        end
        if (fwb_wen) begin
            fpr[fwb_rd] <= fwb_data;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            gpr_ver <= 32'd0;
        end
        else begin
            if (wb0_wen && wb0_rd != 5'd0) begin
                gpr_ver[wb0_rd] <= 1'b0;
            end
            if (wb1_wen && wb1_rd != 5'd0) begin
                gpr_ver[wb1_rd] <= 1'b1;
            end
        end
    end

    // =========================================================================
    // Shared RAM read port arbiter between I$ and D$ (D$ has priority)
    // =========================================================================
    logic        ic_rd_valid, ic_rd_ready, ic_rd_resp_valid;
    logic [31:0] ic_rd_addr;
    logic        dc_rd_valid, dc_rd_ready, dc_rd_resp_valid;
    logic [31:0] dc_rd_addr;
    logic        rd_owner_r;
    logic        rd_inflight_r;

    always_comb begin
        ram_rd_valid = 1'b0;
        ram_rd_addr  = 32'd0;
        ic_rd_ready  = 1'b0;
        dc_rd_ready  = 1'b0;
        if (!rd_inflight_r) begin
            if (dc_rd_valid) begin
                ram_rd_valid = 1'b1;
                ram_rd_addr  = dc_rd_addr;
                dc_rd_ready  = ram_rd_ready;
            end
            else if (ic_rd_valid) begin
                ram_rd_valid = 1'b1;
                ram_rd_addr  = ic_rd_addr;
                ic_rd_ready  = ram_rd_ready;
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rd_inflight_r <= 1'b0;
            rd_owner_r    <= 1'b0;
        end
        else if (rd_inflight_r) begin
            if (ram_rd_resp_valid) begin
                rd_inflight_r <= 1'b0;
            end
        end
        else if (ram_rd_valid && ram_rd_ready) begin
            rd_inflight_r <= 1'b1;
            rd_owner_r    <= dc_rd_valid;
        end
    end

    assign ic_rd_resp_valid = rd_inflight_r && !rd_owner_r && ram_rd_resp_valid;
    assign dc_rd_resp_valid = rd_inflight_r &&  rd_owner_r && ram_rd_resp_valid;

    // =========================================================================
    // Early pipeline control declarations
    // =========================================================================
    logic        final_front_flush;
    logic [31:0] final_redirect_pc;
    logic        front_flush_from_m;
    logic        trap_redirect;
    logic [31:0] trap_vector;
    logic        mret_redirect;
    logic [31:0] mepc_out;
    logic        fencei_redirect;
    logic        wfi_resume_redirect;
    logic        wfi_sleeping;
    logic        wfi_wake;
    logic        finish_on_wfi_en;
    logic        sim_halted_r;
    logic        irq_pending;
    logic [4:0]  irq_cause;
    logic [31:0] mie_out;
    logic [1:0]  mstatus_fs;
    logic [2:0]  frm_out;

    // =========================================================================
    // F0 / F1 Front-End: 64-bit Beat Fetch + 4-Bank Branch Predictor + IQ
    // =========================================================================
    logic [31:0] f_pc;           // Next byte PC to fetch (first beat may be halfword-aligned)
    logic        f1_valid;
    logic [31:0] f1_pc;          // Exact start byte PC for beat in F1
    logic        f2_valid_r;     // Registered I$ beat in F2 (breaks tag_mem -> scanner -> u_fq path)
    logic [31:0] f2_pc_r;
    logic [63:0] f2_data_r;
    logic        f2_fault_r;
    logic [31:0] f2_fault_addr_r;
    logic [3:0]       f2_bp_hit_r;     // Registered F1 branch predictor outputs (breaks bpred -> scanner path)
    logic [3:0]       f2_bp_taken_r;
    logic [3:0][31:0] f2_bp_target_r;
    logic [3:0]       f2_bp_is_call_r;
    logic [3:0]       f2_bp_is_ret_r;
    logic        f2_redir_r;     // Registered F2 redirect (breaks bpred/scanner -> u_icache path)
    logic [31:0] f2_redir_tgt_r;
    logic        prev_was_span_r;// Parcel 0 of current beat is upper half of prior spanning 32-bit inst
    logic        ic_req_valid;
    logic [31:0] ic_req_addr;
    logic        ic_req_accept;
    logic        ic_can_accept;
    logic        ic_resp_valid;
    logic [63:0] ic_resp_data;
    logic        ic_resp_fault;
    logic [31:0] ic_resp_fault_addr;
    logic        ic_inv_all;
    logic        ic_inv_busy;

    logic [31:0]         f1_beat_pc;
    logic [3:0]          bp_hit;
    logic [3:0]          bp_taken;
    logic [3:0][31:0]    bp_target;
    logic [3:0]          bp_is_call;
    logic [3:0]          bp_is_ret;
    logic [GHR_BITS-1:0] bp_ghr;
    logic [RAS_W-1:0]    bp_ras_sp;

    logic [2:0]          f1_cond_cnt;
    logic [3:0]          f1_cond_taken;
    logic                f1_call_push;
    logic [31:0]         f1_call_ret_addr;
    logic                f1_ret_pop;

    logic                bp_upd_valid;
    logic [31:0]         bp_upd_pc;
    logic                bp_upd_is_cond;
    logic                bp_upd_is_jal;
    logic                bp_upd_is_call;
    logic                bp_upd_is_ret;
    logic                bp_upd_taken;
    logic [31:0]         bp_upd_target;
    logic [31:0]         bp_upd_ret_addr;
    logic                bp_upd_mispred;
    logic [GHR_BITS-1:0] bp_upd_ghr;
    logic [RAS_W-1:0]    bp_upd_ras_sp;

    assign f1_beat_pc = {f1_pc[31:3], 3'b000};

    apex_bpred_banked #(
        .BTB_BITS (BTB_BITS),
        .GHR_BITS (GHR_BITS),
        .RAS_DEPTH(RAS_DEPTH)
    ) u_bpred (
        .clk           (clk),
        .n_rst         (n_rst),
        .beat_pc       (f1_beat_pc),
        .pred_hit        (bp_hit),
        .pred_taken      (bp_taken),
        .pred_target     (bp_target),
        .pred_is_call    (bp_is_call),
        .pred_is_ret     (bp_is_ret),
        .pred_ghr        (bp_ghr),
        .pred_ras_sp     (bp_ras_sp),
        .f1_cond_cnt     (f1_can_push ? f1_cond_cnt : 3'd0),
        .f1_cond_taken   (f1_cond_taken),
        .f1_call_push    (f1_can_push && f1_call_push),
        .f1_call_ret_addr(f1_call_ret_addr),
        .f1_ret_pop      (f1_can_push && f1_ret_pop),
        .upd_valid     (bp_upd_valid),
        .upd_pc        (bp_upd_pc),
        .upd_is_cond   (bp_upd_is_cond),
        .upd_is_jal    (bp_upd_is_jal),
        .upd_is_call   (bp_upd_is_call),
        .upd_is_ret    (bp_upd_is_ret),
        .upd_taken     (bp_upd_taken),
        .upd_target    (bp_upd_target),
        .upd_ret_addr  (bp_upd_ret_addr),
        .upd_mispredict(bp_upd_mispred),
        .upd_ghr       (bp_upd_ghr),
        .upd_ras_sp    (bp_upd_ras_sp)
    );

    // Fetch queue signals
    logic [2:0]                 fq_free_slots;
    logic [2:0]                 fq_push_count;
    logic [3:0][15:0]           fq_push_parcel;
    logic [3:0][31:0]           fq_push_pc;
    logic [3:0]                 fq_push_fault;
    logic [3:0][31:0]           fq_push_fault_addr;
    logic [3:0]                 fq_push_pred_taken;
    logic [3:0][31:0]           fq_push_pred_target;
    logic [3:0][GHR_BITS-1:0]   fq_push_pred_ghr;
    logic [3:0][RAS_W-1:0]      fq_push_pred_ras_sp;

    logic                       s0_valid, s1_valid;
    logic [31:0]                s0_pc, s1_pc;
    logic [31:0]                s0_inst_raw, s1_inst_raw;
    logic                       s0_is_comp, s1_is_comp;
    logic                       s0_fault, s1_fault;
    logic [31:0]                s0_fault_addr, s1_fault_addr;
    logic                       s0_pred_taken, s1_pred_taken;
    logic [31:0]                s0_pred_target, s1_pred_target;
    logic [GHR_BITS-1:0]        s0_pred_ghr, s1_pred_ghr;
    logic [RAS_W-1:0]           s0_pred_ras_sp, s1_pred_ras_sp;
    logic [1:0]                 s0_parcels, s1_parcels;
    logic [2:0]                 fq_pop_count;

    // Beat scanner: walks parcels from f1_pc[2:1]..3, handles direct JAL/C.J/C.JAL, BTFNT, and BTB hits.
    logic        f1_take_redirect;
    logic [31:0] f1_redirect_target;
    logic        f1_next_span;
    logic        f1_can_push;
    logic [2:0]  f1_need_slots;
    logic        f1_fault_stop_r; // Stop fetching sequentially after pushing a fault parcel until redirect

    // Parallel per-parcel decode and direct branch/jump target calculation (keeps 32-bit adders
    // off the sequential scan chain).
    logic [31:0]      f2_beat_pc;
    logic [3:0][15:0] p_arr_par;
    logic [3:0][31:0] p_pc_par;
    logic [3:0]       p_is_c_par;
    logic [3:0]       p_dir_uncond_par;
    logic [3:0]       p_dir_cond_par;
    logic [3:0]       p_dir_call_par;
    logic [3:0]       p_dir_ret_par;
    logic [3:0]       p_t_taken_par;
    logic [3:0][31:0] p_t_target_par;
    logic [3:0]       p_is_span_par;

    assign f2_beat_pc   = {f2_pc_r[31:3], 3'b000};
    assign p_arr_par[0] = f2_data_r[15:0];
    assign p_arr_par[1] = f2_data_r[31:16];
    assign p_arr_par[2] = f2_data_r[47:32];
    assign p_arr_par[3] = f2_data_r[63:48];
    assign p_pc_par[0]  = {f2_beat_pc[31:3], 3'b000};
    assign p_pc_par[1]  = {f2_beat_pc[31:3], 3'b010};
    assign p_pc_par[2]  = {f2_beat_pc[31:3], 3'b100};
    assign p_pc_par[3]  = {f2_beat_pc[31:3], 3'b110};

    for (genvar gp = 0; gp < 4; gp++) begin : g_par_scan
        logic [15:0] lo_g;
        logic [31:0] ins32_g;
        logic [31:0] cj_imm_g;
        logic [31:0] cb_imm_g;
        logic [31:0] j_imm_g;
        logic [31:0] b_imm_g;
        logic        is_c_g;
        logic        is_cj_g;
        logic        is_cb_g;
        logic        is_j_g;
        logic        is_b_g;
        logic        is_uncond_g;
        logic        is_cond_g;
        logic        is_call_g;
        logic        is_ret_g;
        logic [31:0] dir_imm_g;
        logic [31:0] dir_tgt_g;
        logic        btfnt_g;

        assign lo_g    = p_arr_par[gp];
        assign ins32_g = (gp < 3) ? {p_arr_par[(gp < 3) ? (gp + 1) : 3], lo_g} : {16'd0, lo_g};
        assign is_c_g  = (lo_g[1:0] != 2'b11);
        assign cj_imm_g = {{20{lo_g[12]}}, lo_g[12], lo_g[8], lo_g[10:9], lo_g[6], lo_g[7],
                           lo_g[2], lo_g[11], lo_g[5:3], 1'b0};
        assign cb_imm_g = {{23{lo_g[12]}}, lo_g[12], lo_g[6:5], lo_g[2], lo_g[11:10], lo_g[4:3], 1'b0};
        assign j_imm_g  = {{11{ins32_g[31]}}, ins32_g[31], ins32_g[19:12], ins32_g[20], ins32_g[30:21], 1'b0};
        assign b_imm_g  = {{19{ins32_g[31]}}, ins32_g[31], ins32_g[7], ins32_g[30:25], ins32_g[11:8], 1'b0};

        assign is_cj_g = is_c_g && (lo_g[1:0] == 2'b01) && (lo_g[15:13] == 3'b001 || lo_g[15:13] == 3'b101);
        assign is_cb_g = is_c_g && (lo_g[1:0] == 2'b01) && (lo_g[15:13] == 3'b110 || lo_g[15:13] == 3'b111);
        assign is_j_g  = (gp < 3) && !is_c_g && (ins32_g[6:0] == 7'b1101111);
        assign is_b_g  = (gp < 3) && !is_c_g && (ins32_g[6:0] == 7'b1100011) &&
                         !(ins32_g[14:12] inside {3'b010, 3'b011});

        assign is_uncond_g = is_cj_g || is_j_g;
        assign is_cond_g   = is_cb_g || is_b_g;
        assign is_call_g   = is_uncond_g ? (is_cj_g ? (lo_g[15:13] == 3'b001) :
                                            (ins32_g[11:7] == 5'd1 || ins32_g[11:7] == 5'd5)) :
                             (f2_bp_hit_r[gp] && f2_bp_is_call_r[gp]);
        assign is_ret_g    = !is_uncond_g && f2_bp_hit_r[gp] && f2_bp_is_ret_r[gp];
        assign dir_imm_g   = is_cj_g ? cj_imm_g : (is_cb_g ? cb_imm_g : (is_j_g ? j_imm_g : b_imm_g));
        assign dir_tgt_g   = p_pc_par[gp] + dir_imm_g;
        assign btfnt_g     = is_cond_g && dir_imm_g[31];

        assign p_is_c_par[gp]       = is_c_g;
        assign p_is_span_par[gp]    = (gp == 3) && !is_c_g;
        assign p_dir_uncond_par[gp] = is_uncond_g;
        assign p_dir_cond_par[gp]   = is_cond_g;
        assign p_dir_call_par[gp]   = is_call_g;
        assign p_dir_ret_par[gp]    = is_ret_g;
        assign p_t_taken_par[gp]    = is_uncond_g ? 1'b1 :
                                      f2_bp_hit_r[gp] ? f2_bp_taken_r[gp] :
                                      btfnt_g;
        assign p_t_target_par[gp]   = is_uncond_g ? dir_tgt_g :
                                      f2_bp_hit_r[gp] ? f2_bp_target_r[gp] :
                                      (btfnt_g ? dir_tgt_g : 32'd0);
    end

    always_comb begin
        logic [1:0]  start_off;
        logic        skip_first;
        logic        done_scan;
        int          p;
        int          out_i;
        logic [GHR_BITS-1:0] cur_ghr;
        int          c_cnt;

        start_off          = f2_pc_r[2:1];
        skip_first         = prev_was_span_r;
        done_scan          = 1'b0;
        out_i              = 0;
        p                  = 0;
        cur_ghr            = bp_ghr;
        c_cnt              = 0;

        f1_take_redirect   = 1'b0;
        f1_redirect_target = 32'd0;
        f1_next_span       = 1'b0;
        f1_need_slots      = 3'd0;
        f1_cond_cnt        = 3'd0;
        f1_cond_taken      = 4'd0;
        f1_call_push       = 1'b0;
        f1_call_ret_addr   = 32'd0;
        f1_ret_pop         = 1'b0;

        fq_push_parcel      = '0;
        fq_push_pc          = '0;
        fq_push_fault       = '0;
        fq_push_fault_addr  = '0;
        fq_push_pred_taken  = '0;
        fq_push_pred_target = '0;
        fq_push_pred_ghr    = '0;
        fq_push_pred_ras_sp = '0;

        if (f2_valid_r) begin
            if (f2_fault_r) begin
                f1_need_slots         = 3'd1;
                fq_push_parcel[0]     = 16'd0;
                fq_push_pc[0]         = f2_pc_r;
                fq_push_fault[0]      = 1'b1;
                fq_push_fault_addr[0] = f2_fault_addr_r;
                out_i                 = 1;
                f1_next_span          = 1'b0;
            end
            else begin
                p = int'(start_off);
                for (int step = 0; step < 4; step++) begin
                    if (!done_scan && p < 4) begin
                        if (skip_first) begin
                            fq_push_parcel[out_i] = p_arr_par[p];
                            fq_push_pc[out_i]     = p_pc_par[p];
                            out_i                 = out_i + 1;
                            p                     = p + 1;
                            skip_first            = 1'b0;
                        end
                        else if (p_is_c_par[p]) begin
                            fq_push_parcel[out_i]      = p_arr_par[p];
                            fq_push_pc[out_i]          = p_pc_par[p];
                            fq_push_pred_taken[out_i]  = p_t_taken_par[p];
                            fq_push_pred_target[out_i] = p_t_target_par[p];
                            fq_push_pred_ghr[out_i]    = cur_ghr;
                            fq_push_pred_ras_sp[out_i] = bp_ras_sp;
                            out_i                      = out_i + 1;

                            if (p_dir_cond_par[p]) begin
                                f1_cond_taken[c_cnt] = p_t_taken_par[p];
                                cur_ghr              = {cur_ghr[GHR_BITS-2:0], p_t_taken_par[p]};
                                c_cnt                = c_cnt + 1;
                            end

                            if (p_t_taken_par[p]) begin
                                f1_take_redirect   = 1'b1;
                                f1_redirect_target = p_t_target_par[p];
                                f1_call_push       = p_dir_call_par[p];
                                f1_call_ret_addr   = p_pc_par[p] + 32'd2;
                                f1_ret_pop         = p_dir_ret_par[p];
                                done_scan          = 1'b1;
                            end
                            p = p + 1;
                        end
                        else if (p_is_span_par[p]) begin
                            fq_push_parcel[out_i]      = p_arr_par[p];
                            fq_push_pc[out_i]          = p_pc_par[p];
                            fq_push_pred_ghr[out_i]    = cur_ghr;
                            fq_push_pred_ras_sp[out_i] = bp_ras_sp;
                            out_i                      = out_i + 1;
                            p                          = 4;
                            f1_next_span               = 1'b1;
                            done_scan                  = 1'b1;
                        end
                        else begin
                            fq_push_parcel[out_i]      = p_arr_par[p];
                            fq_push_pc[out_i]          = p_pc_par[p];
                            fq_push_pred_taken[out_i]  = p_t_taken_par[p];
                            fq_push_pred_target[out_i] = p_t_target_par[p];
                            fq_push_pred_ghr[out_i]    = cur_ghr;
                            fq_push_pred_ras_sp[out_i] = bp_ras_sp;

                            fq_push_parcel[out_i + 1]  = p_arr_par[p + 1];
                            fq_push_pc[out_i + 1]      = p_pc_par[p + 1];
                            out_i                      = out_i + 2;

                            if (p_dir_cond_par[p]) begin
                                f1_cond_taken[c_cnt] = p_t_taken_par[p];
                                cur_ghr              = {cur_ghr[GHR_BITS-2:0], p_t_taken_par[p]};
                                c_cnt                = c_cnt + 1;
                            end

                            if (p_t_taken_par[p]) begin
                                f1_take_redirect   = 1'b1;
                                f1_redirect_target = p_t_target_par[p];
                                f1_call_push       = p_dir_call_par[p];
                                f1_call_ret_addr   = p_pc_par[p] + 32'd4;
                                f1_ret_pop         = p_dir_ret_par[p];
                                done_scan          = 1'b1;
                            end
                            p = p + 2;
                        end
                    end
                end
                f1_need_slots = 3'(out_i);
                f1_cond_cnt   = 3'(c_cnt);
            end
        end
    end

    // Decoupled from final_front_flush and f1_need_slots: requiring 4 free slots (Q_DEPTH=16)
    // keeps the beat scanner off the u_fq push-enable and I$ advance control paths.
    logic f2_can_accept;
    logic f2_redirect;
    logic f2_fault_push;
    assign f1_can_push   = f2_valid_r && (fq_free_slots == 3'd4) && !wfi_sleeping && !sim_halted_r;
    assign fq_push_count = f1_can_push ? f1_need_slots : 3'd0;
    assign f2_redirect   = f1_can_push && f1_take_redirect;
    assign f2_fault_push = f1_can_push && f2_fault_r;
    assign f2_can_accept = !f2_valid_r || f1_can_push;

    // Can advance F0 -> F1 (and F1 -> F2) when I$ is idle, not halted/sleeping, not stopped after fault,
    // no registered F2 redirect pending, and either F1 is empty or F1 has a valid beat and F2 can accept it.
    logic f_can_advance;
    assign f_can_advance = ic_can_accept && !wfi_sleeping && !sim_halted_r && !f1_fault_stop_r &&
                           !f2_redir_r && (!f1_valid || (ic_resp_valid && f2_can_accept));
    assign ic_req_valid  = !wfi_sleeping && !sim_halted_r && !ic_inv_all && !f1_fault_stop_r &&
                           !f2_redir_r && !f2_fault_push;
    assign ic_req_addr   = {f_pc[31:3], 3'b000};
    assign ic_req_accept = f_can_advance && !f2_fault_push;

    apex_icache #(
        .CACHE_KB(ICACHE_KB),
        .WAYS    (IWAYS)
    ) u_icache (
        .clk             (clk),
        .n_rst           (n_rst),
        .flush           (final_front_flush || f2_redir_r || f2_fault_push),
        .req_valid       (ic_req_valid && !final_front_flush),
        .req_addr        (ic_req_addr),
        .req_accept      (ic_req_accept),
        .can_accept      (ic_can_accept),
        .resp_valid      (ic_resp_valid),
        .resp_data       (ic_resp_data),
        .resp_fault      (ic_resp_fault),
        .resp_fault_addr (ic_resp_fault_addr),
        .inv_all         (ic_inv_all),
        .inv_busy        (ic_inv_busy),
        .ram_rd_valid    (ic_rd_valid),
        .ram_rd_addr     (ic_rd_addr),
        .ram_rd_ready    (ic_rd_ready),
        .ram_rd_resp_valid(ic_rd_resp_valid),
        .ram_rd_resp_data(ram_rd_resp_data),
        .uc_valid        (i_uc_valid),
        .uc_addr         (i_uc_addr),
        .uc_ready        (i_uc_ready),
        .uc_rdata        (i_uc_rdata),
        .uc_error        (i_uc_error)
    );

    apex_fetch_queue #(
        .Q_DEPTH (16),
        .GHR_BITS(GHR_BITS),
        .RAS_W   (RAS_W)
    ) u_fq (
        .clk             (clk),
        .n_rst           (n_rst),
        .flush           (final_front_flush),
        .free_slots      (fq_free_slots),
        .push_en         (f1_can_push),
        .push_count      (fq_push_count),
        .push_parcel     (fq_push_parcel),
        .push_pc         (fq_push_pc),
        .push_fault      (fq_push_fault),
        .push_fault_addr (fq_push_fault_addr),
        .push_pred_taken (fq_push_pred_taken),
        .push_pred_target(fq_push_pred_target),
        .push_pred_ghr   (fq_push_pred_ghr),
        .push_pred_ras_sp(fq_push_pred_ras_sp),
        .s0_valid        (s0_valid),
        .s0_pc           (s0_pc),
        .s0_inst_raw     (s0_inst_raw),
        .s0_is_comp      (s0_is_comp),
        .s0_fault        (s0_fault),
        .s0_fault_addr   (s0_fault_addr),
        .s0_pred_taken   (s0_pred_taken),
        .s0_pred_target  (s0_pred_target),
        .s0_pred_ghr     (s0_pred_ghr),
        .s0_pred_ras_sp  (s0_pred_ras_sp),
        .s0_parcels      (s0_parcels),
        .s1_valid        (s1_valid),
        .s1_pc           (s1_pc),
        .s1_inst_raw     (s1_inst_raw),
        .s1_is_comp      (s1_is_comp),
        .s1_fault        (s1_fault),
        .s1_fault_addr   (s1_fault_addr),
        .s1_pred_taken   (s1_pred_taken),
        .s1_pred_target  (s1_pred_target),
        .s1_pred_ghr     (s1_pred_ghr),
        .s1_pred_ras_sp  (s1_pred_ras_sp),
        .s1_parcels      (s1_parcels),
        .pop_count       (fq_pop_count)
    );

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f_pc            <= RESET_PC;
            f1_valid        <= 1'b0;
            f1_pc           <= RESET_PC;
            f2_valid_r      <= 1'b0;
            f2_pc_r         <= RESET_PC;
            f2_data_r       <= 64'd0;
            f2_fault_r      <= 1'b0;
            f2_fault_addr_r <= 32'd0;
            f2_bp_hit_r     <= '0;
            f2_bp_taken_r   <= '0;
            f2_bp_target_r  <= '0;
            f2_bp_is_call_r <= '0;
            f2_bp_is_ret_r  <= '0;
            f2_redir_r      <= 1'b0;
            f2_redir_tgt_r  <= RESET_PC;
            prev_was_span_r <= 1'b0;
            f1_fault_stop_r <= 1'b0;
        end
        else if (final_front_flush) begin
            f_pc            <= final_redirect_pc;
            f1_valid        <= 1'b0;
            f2_valid_r      <= 1'b0;
            f2_redir_r      <= 1'b0;
            prev_was_span_r <= 1'b0;
            f1_fault_stop_r <= 1'b0;
        end
        else if (wfi_sleeping || sim_halted_r) begin
            f1_valid   <= 1'b0;
            f2_valid_r <= 1'b0;
            f2_redir_r <= 1'b0;
        end
        else if (f2_redir_r) begin
            f_pc            <= f2_redir_tgt_r;
            f1_valid        <= 1'b0;
            f2_valid_r      <= 1'b0;
            f2_redir_r      <= 1'b0;
            prev_was_span_r <= 1'b0;
        end
        else if (f2_fault_push) begin
            f1_valid        <= 1'b0;
            f2_valid_r      <= 1'b0;
            prev_was_span_r <= 1'b0;
            f1_fault_stop_r <= 1'b1;
        end
        else if (f2_redirect) begin
            f1_valid        <= 1'b0;
            f2_valid_r      <= 1'b0;
            f2_redir_r      <= 1'b1;
            f2_redir_tgt_r  <= f1_redirect_target;
            prev_was_span_r <= 1'b0;
        end
        else begin
            if (f1_can_push) begin
                prev_was_span_r <= f1_next_span;
            end
            if (f_can_advance) begin
                if (f1_valid && ic_resp_valid) begin
                    f2_valid_r      <= 1'b1;
                    f2_pc_r         <= f1_pc;
                    f2_data_r       <= ic_resp_data;
                    f2_fault_r      <= ic_resp_fault;
                    f2_fault_addr_r <= ic_resp_fault_addr;
                    f2_bp_hit_r     <= bp_hit;
                    f2_bp_taken_r   <= bp_taken;
                    f2_bp_target_r  <= bp_target;
                    f2_bp_is_call_r <= bp_is_call;
                    f2_bp_is_ret_r  <= bp_is_ret;
                end
                else if (f1_can_push) begin
                    f2_valid_r <= 1'b0;
                end
                f1_valid <= ic_req_valid;
                f1_pc    <= f_pc;
                f_pc     <= {f_pc[31:3] + 29'd1, 3'b000};
            end
            else if (f1_can_push) begin
                f2_valid_r <= 1'b0;
            end
        end
    end

    // =========================================================================
    // D0 Stage: Fetch Queue Read & 2-Wide RVC Expand (registered into exp*_r)
    // Splits u_fq 16:1 mux + u_rvc from u_dec -> dq to balance Hart 0 stages.
    // =========================================================================
    logic [31:0] s0_exp_inst, s1_exp_inst;
    logic        s0_comp_ill, s1_comp_ill;
    logic [31:0] rvc0_canon, rvc1_canon;
    logic        rvc0_comp_ill, rvc1_comp_ill;

    apex_rvc_expand #(.HAS_F(F_EXTENSION), .HAS_D(D_EXTENSION)) u_rvc0 (
        .parcel   (s0_inst_raw[15:0]),
        .inst_out (s0_exp_inst),
        .is_comp  (),
        .illegal  (s0_comp_ill)
    );
    apex_rvc_expand #(.HAS_F(F_EXTENSION), .HAS_D(D_EXTENSION)) u_rvc1 (
        .parcel   (s1_inst_raw[15:0]),
        .inst_out (s1_exp_inst),
        .is_comp  (),
        .illegal  (s1_comp_ill)
    );

    assign rvc0_canon    = (s0_is_comp && !s0_fault) ? s0_exp_inst : s0_inst_raw;
    assign rvc1_canon    = (s1_is_comp && !s1_fault) ? s1_exp_inst : s1_inst_raw;
    assign rvc0_comp_ill = s0_is_comp && !s0_fault && s0_comp_ill;
    assign rvc1_comp_ill = s1_is_comp && !s1_fault && s1_comp_ill;

    typedef struct packed {
        logic [31:0]         pc;
        logic [31:0]         inst_canon;
        logic                is_comp;
        logic                comp_ill;
        logic                fault;
        logic [31:0]         fault_addr;
        logic                pred_taken;
        logic [31:0]         pred_target;
        logic [GHR_BITS-1:0] pred_ghr;
        logic [RAS_W-1:0]    pred_ras_sp;
    } exp_entry_t;

    logic       exp_v0_r, exp_v1_r;
    exp_entry_t exp0_r, exp1_r;
    logic       dq_push_en;
    logic       fq_pop_en;

    // Pop u_fq whenever the RVC-expanded stage is empty or advances into dq this edge.
    assign fq_pop_en    = !exp_v0_r || dq_push_en;
    assign fq_pop_count = (fq_pop_en && s0_valid) ?
                          (s1_valid ? (3'(s0_parcels) + 3'(s1_parcels)) : 3'(s0_parcels)) :
                          3'd0;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            exp_v0_r <= 1'b0;
            exp_v1_r <= 1'b0;
            exp0_r   <= '0;
            exp1_r   <= '0;
        end
        else if (final_front_flush) begin
            exp_v0_r <= 1'b0;
            exp_v1_r <= 1'b0;
        end
        else if (fq_pop_en) begin
            exp_v0_r           <= s0_valid;
            exp_v1_r           <= s0_valid && s1_valid;
            exp0_r.pc          <= s0_pc;
            exp0_r.inst_canon  <= rvc0_canon;
            exp0_r.is_comp     <= s0_is_comp;
            exp0_r.comp_ill    <= rvc0_comp_ill;
            exp0_r.fault       <= s0_fault;
            exp0_r.fault_addr  <= s0_fault_addr;
            exp0_r.pred_taken  <= s0_pred_taken;
            exp0_r.pred_target <= s0_pred_target;
            exp0_r.pred_ghr    <= s0_pred_ghr;
            exp0_r.pred_ras_sp <= s0_pred_ras_sp;

            exp1_r.pc          <= s1_pc;
            exp1_r.inst_canon  <= rvc1_canon;
            exp1_r.is_comp     <= s1_is_comp;
            exp1_r.comp_ill    <= rvc1_comp_ill;
            exp1_r.fault       <= s1_fault;
            exp1_r.fault_addr  <= s1_fault_addr;
            exp1_r.pred_taken  <= s1_pred_taken;
            exp1_r.pred_target <= s1_pred_target;
            exp1_r.pred_ghr    <= s1_pred_ghr;
            exp1_r.pred_ras_sp <= s1_pred_ras_sp;
        end
    end

    // =========================================================================
    // D1 Stage: 2-Wide Decode into 4-entry Pre-Decoded Queue (dq)
    // =========================================================================
    apex_ctrl_t  pd0_ctrl, pd1_ctrl;
    logic [31:0] pd0_imm, pd1_imm;

    apex_decode u_dec0 (
        .inst         (exp0_r.inst_canon),
        .is_comp      (exp0_r.is_comp),
        .comp_illegal (exp0_r.comp_ill),
        .ctrl         (pd0_ctrl),
        .imm          (pd0_imm)
    );
    apex_decode u_dec1 (
        .inst         (exp1_r.inst_canon),
        .is_comp      (exp1_r.is_comp),
        .comp_illegal (exp1_r.comp_ill),
        .ctrl         (pd1_ctrl),
        .imm          (pd1_imm)
    );

    typedef struct packed {
        logic [31:0]         pc;
        logic [31:0]         inst_canon;
        apex_ctrl_t          ctrl;
        logic [31:0]         imm;
        logic                fault;
        logic [31:0]         fault_addr;
        logic                pred_taken;
        logic [31:0]         pred_target;
        logic [GHR_BITS-1:0] pred_ghr;
        logic [RAS_W-1:0]    pred_ras_sp;
    } dq_entry_t;

    dq_entry_t  dq [0:3];
    logic [1:0] dq_head, dq_tail;
    logic [2:0] dq_cnt;
    logic [1:0] dq_push_cnt;
    logic [1:0] dq_pop_cnt;

    // Decoupled from d_stall, d_issue and final_front_flush: push whenever >= 2 entries are free.
    assign dq_push_en  = (dq_cnt <= 3'd2);
    assign dq_push_cnt = (dq_push_en && exp_v0_r) ? (exp_v1_r ? 2'd2 : 2'd1) : 2'd0;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            dq_head <= 2'd0;
            dq_tail <= 2'd0;
            dq_cnt  <= 3'd0;
            for (int k = 0; k < 4; k++) begin
                dq[k] <= '0;
            end
        end
        else if (final_front_flush) begin
            dq_head <= 2'd0;
            dq_tail <= 2'd0;
            dq_cnt  <= 3'd0;
        end
        else begin
            if (dq_push_en && exp_v0_r) begin
                dq[dq_tail].pc          <= exp0_r.pc;
                dq[dq_tail].inst_canon  <= exp0_r.inst_canon;
                dq[dq_tail].ctrl        <= pd0_ctrl;
                dq[dq_tail].imm         <= pd0_imm;
                dq[dq_tail].fault       <= exp0_r.fault;
                dq[dq_tail].fault_addr  <= exp0_r.fault_addr;
                dq[dq_tail].pred_taken  <= exp0_r.pred_taken;
                dq[dq_tail].pred_target <= exp0_r.pred_target;
                dq[dq_tail].pred_ghr    <= exp0_r.pred_ghr;
                dq[dq_tail].pred_ras_sp <= exp0_r.pred_ras_sp;
                if (exp_v1_r) begin
                    logic [1:0] dst1;
                    dst1 = dq_tail + 2'd1;
                    dq[dst1].pc          <= exp1_r.pc;
                    dq[dst1].inst_canon  <= exp1_r.inst_canon;
                    dq[dst1].ctrl        <= pd1_ctrl;
                    dq[dst1].imm         <= pd1_imm;
                    dq[dst1].fault       <= exp1_r.fault;
                    dq[dst1].fault_addr  <= exp1_r.fault_addr;
                    dq[dst1].pred_taken  <= exp1_r.pred_taken;
                    dq[dst1].pred_target <= exp1_r.pred_target;
                    dq[dst1].pred_ghr    <= exp1_r.pred_ghr;
                    dq[dst1].pred_ras_sp <= exp1_r.pred_ras_sp;
                end
            end
            dq_tail <= dq_tail + dq_push_cnt;
            dq_head <= dq_head + dq_pop_cnt;
            dq_cnt  <= dq_cnt + 3'(dq_push_cnt) - 3'(dq_pop_cnt);
        end
    end

    // =========================================================================
    // D2 Stage: Hazard Check, Regfile Read & In-Order Dual-Issue from dq
    // =========================================================================
    dq_entry_t           q0, q1;
    logic                q0_valid, q1_valid;
    logic [31:0]         q0_pc, q1_pc;
    logic [31:0]         d0_inst_canon, d1_inst_canon;
    apex_ctrl_t          d0_ctrl, d1_ctrl;
    logic [31:0]         d0_imm, d1_imm;
    logic                q0_fault, q1_fault;
    logic [31:0]         q0_fault_addr, q1_fault_addr;
    logic                q0_pred_taken, q1_pred_taken;
    logic [31:0]         q0_pred_target, q1_pred_target;
    logic [GHR_BITS-1:0] q0_pred_ghr, q1_pred_ghr;
    logic [RAS_W-1:0]    q0_pred_ras_sp, q1_pred_ras_sp;

    assign q0             = dq[dq_head];
    assign q1             = dq[dq_head + 2'd1];
    assign q0_valid       = (dq_cnt >= 3'd1);
    assign q1_valid       = (dq_cnt >= 3'd2);
    assign q0_pc          = q0.pc;
    assign q1_pc          = q1.pc;
    assign d0_inst_canon  = q0.inst_canon;
    assign d1_inst_canon  = q1.inst_canon;
    assign d0_ctrl        = q0.ctrl;
    assign d1_ctrl        = q1.ctrl;
    assign d0_imm         = q0.imm;
    assign d1_imm         = q1.imm;
    assign q0_fault       = q0.fault;
    assign q1_fault       = q1.fault;
    assign q0_fault_addr  = q0.fault_addr;
    assign q1_fault_addr  = q1.fault_addr;
    assign q0_pred_taken  = q0.pred_taken;
    assign q1_pred_taken  = q1.pred_taken;
    assign q0_pred_target = q0.pred_target;
    assign q1_pred_target = q1.pred_target;
    assign q0_pred_ghr    = q0.pred_ghr;
    assign q1_pred_ghr    = q1.pred_ghr;
    assign q0_pred_ras_sp = q0.pred_ras_sp;
    assign q1_pred_ras_sp = q1.pred_ras_sp;

    // GPR / FPR reads with W1 > W0 bypass (inlined in always_comb so all sensitivities are explicit).
    logic [31:0] d0_rs1_val, d0_rs2_val, d1_rs1_val, d1_rs2_val;
    logic [63:0] d0_frs1_val, d0_frs2_val, d0_frs3_val;
    always_comb begin
        if (d0_ctrl.rs1 == 5'd0)                d0_rs1_val = 32'd0;
        else if (wb1_wen && wb1_rd == d0_ctrl.rs1) d0_rs1_val = wb1_data;
        else if (wb0_wen && wb0_rd == d0_ctrl.rs1) d0_rs1_val = wb0_data;
        else                                    d0_rs1_val = gpr[d0_ctrl.rs1];

        if (d0_ctrl.rs2 == 5'd0)                d0_rs2_val = 32'd0;
        else if (wb1_wen && wb1_rd == d0_ctrl.rs2) d0_rs2_val = wb1_data;
        else if (wb0_wen && wb0_rd == d0_ctrl.rs2) d0_rs2_val = wb0_data;
        else                                    d0_rs2_val = gpr[d0_ctrl.rs2];

        if (d1_ctrl.rs1 == 5'd0)                d1_rs1_val = 32'd0;
        else if (wb1_wen && wb1_rd == d1_ctrl.rs1) d1_rs1_val = wb1_data;
        else if (wb0_wen && wb0_rd == d1_ctrl.rs1) d1_rs1_val = wb0_data;
        else                                    d1_rs1_val = gpr[d1_ctrl.rs1];

        if (d1_ctrl.rs2 == 5'd0)                d1_rs2_val = 32'd0;
        else if (wb1_wen && wb1_rd == d1_ctrl.rs2) d1_rs2_val = wb1_data;
        else if (wb0_wen && wb0_rd == d1_ctrl.rs2) d1_rs2_val = wb0_data;
        else                                    d1_rs2_val = gpr[d1_ctrl.rs2];
    end
    // When d_swap is 1, d0 is guaranteed non-FP (pure ALU), so d0_ctrl.is_fp selects the FP
    // slot without waiting for full dual-issue/hazard decode.
    logic [4:0] d_frs1_idx, d_frs2_idx, d_frs3_idx;
    assign d_frs1_idx  = d0_ctrl.is_fp ? d0_ctrl.rs1 : d1_ctrl.rs1;
    assign d_frs2_idx  = d0_ctrl.is_fp ? d0_ctrl.rs2 : d1_ctrl.rs2;
    assign d_frs3_idx  = d0_ctrl.is_fp ? d0_ctrl.rs3 : d1_ctrl.rs3;
    assign d0_frs1_val = (fwb_wen && fwb_rd == d_frs1_idx) ? fwb_data : fpr[d_frs1_idx];
    assign d0_frs2_val = (fwb_wen && fwb_rd == d_frs2_idx) ? fwb_data : fpr[d_frs2_idx];
    assign d0_frs3_val = (fwb_wen && fwb_rd == d_frs3_idx) ? fwb_data : fpr[d_frs3_idx];

    // X stage regs (Pipe 0 + Pipe 1)
    logic        x0_valid, x1_valid, x0_swapped_r;
    logic [31:0] x0_pc, x1_pc;
    logic [31:0] x0_inst_raw, x1_inst_raw;
    apex_ctrl_t  x0_ctrl, x1_ctrl;
    logic [31:0] x0_imm, x1_imm;
    logic [31:0] x0_rs1_val, x0_rs2_val, x1_rs1_val, x1_rs2_val;
    logic [63:0] x0_frs1_val, x0_frs2_val, x0_frs3_val;
    logic        x0_fault;
    logic [31:0] x0_fault_addr;
    logic        x0_pred_taken, x1_pred_taken;
    logic [31:0] x0_pred_target, x1_pred_target;
    logic [GHR_BITS-1:0] x0_pred_ghr, x1_pred_ghr;
    logic [RAS_W-1:0]    x0_pred_ras_sp, x1_pred_ras_sp;

    // M stage regs (Pipe 0 + Pipe 1)
    logic        m0_valid, m1_valid, m0_swapped_r;
    logic [31:0] m0_pc;
    logic [31:0] m0_inst_raw;
    apex_ctrl_t  m0_ctrl, m1_ctrl;
    logic [31:0] m0_alu_res, m1_alu_res;
    logic [31:0] m0_rs2_val;
    logic [31:0] m0_csr_wdata_src;
    logic [11:0] m0_csr_addr;
    logic        m0_is_mem;
    logic [31:0] m0_mem_addr;
    apex_exc_t   m0_exc;

    // W stage regs (Pipe 0 + Pipe 1 + FP)
    logic        w0_valid, w1_valid;
    logic [4:0]  w0_rd, w1_rd;
    logic [31:0] w0_data, w1_data;
    logic        fw_valid;
    logic [4:0]  fw_rd;
    logic [63:0] fw_data;

    // Hazard helpers
    function automatic logic int_dep(input apex_ctrl_t cons, input logic [4:0] prod_rd, input logic prod_wen);
        return prod_wen && (prod_rd != 5'd0) &&
               ((cons.uses_rs1 && cons.rs1 == prod_rd) ||
                (cons.uses_rs2 && cons.rs2 == prod_rd));
    endfunction

    function automatic logic fp_dep(input apex_ctrl_t cons, input logic [4:0] prod_rd, input logic prod_fwen);
        return prod_fwen &&
               ((cons.uses_frs1 && cons.rs1 == prod_rd) ||
                (cons.uses_frs2 && cons.rs2 == prod_rd) ||
                (cons.uses_frs3 && cons.rs3 == prod_rd));
    endfunction

    logic x0_is_int_ld, x0_is_fld, x0_is_mdu, x0_is_fpu;
    logic m0_is_int_ld, m0_is_fld, m0_is_mdu, m0_is_fpu;
    assign x0_is_int_ld = x0_valid && (x0_ctrl.fu == FU_LOAD || x0_ctrl.fu == FU_AMO);
    assign x0_is_fld    = x0_valid && (x0_ctrl.fu == FU_FLOAD);
    assign x0_is_mdu    = x0_valid && (x0_ctrl.fu == FU_MDU);
    assign x0_is_fpu    = x0_valid && (x0_ctrl.fu == FU_FPU);
    assign m0_is_int_ld = m0_valid && (m0_ctrl.fu == FU_LOAD || m0_ctrl.fu == FU_AMO);
    assign m0_is_fld    = m0_valid && (m0_ctrl.fu == FU_FLOAD);
    assign m0_is_mdu    = m0_valid && (m0_ctrl.fu == FU_MDU);
    assign m0_is_fpu    = m0_valid && (m0_ctrl.fu == FU_FPU);

    // Load/AMO results forward only from registered W stage (cuts D$ -> ALU/exc/branch critical path).
    logic s0_inflight_haz, s1_inflight_haz;
    assign s0_inflight_haz =
        (x0_is_int_ld && int_dep(d0_ctrl, x0_ctrl.rd, x0_ctrl.rd_wen)) ||
        (m0_is_int_ld && int_dep(d0_ctrl, m0_ctrl.rd, m0_ctrl.rd_wen)) ||
        (x0_is_fld    && fp_dep (d0_ctrl, x0_ctrl.rd, x0_ctrl.frd_wen)) ||
        (m0_is_fld    && fp_dep (d0_ctrl, m0_ctrl.rd, m0_ctrl.frd_wen)) ||
        (x0_is_mdu    && int_dep(d0_ctrl, x0_ctrl.rd, x0_ctrl.rd_wen)) ||
        (m0_is_mdu    && int_dep(d0_ctrl, m0_ctrl.rd, m0_ctrl.rd_wen)) ||
        (x0_is_fpu    && (int_dep(d0_ctrl, x0_ctrl.rd, x0_ctrl.rd_wen) || fp_dep(d0_ctrl, x0_ctrl.rd, x0_ctrl.frd_wen))) ||
        (m0_is_fpu    && (int_dep(d0_ctrl, m0_ctrl.rd, m0_ctrl.rd_wen) || fp_dep(d0_ctrl, m0_ctrl.rd, m0_ctrl.frd_wen)));

    assign s1_inflight_haz =
        (x0_is_int_ld && int_dep(d1_ctrl, x0_ctrl.rd, x0_ctrl.rd_wen)) ||
        (m0_is_int_ld && int_dep(d1_ctrl, m0_ctrl.rd, m0_ctrl.rd_wen)) ||
        (x0_is_fld    && fp_dep (d1_ctrl, x0_ctrl.rd, x0_ctrl.frd_wen)) ||
        (m0_is_fld    && fp_dep (d1_ctrl, m0_ctrl.rd, m0_ctrl.frd_wen)) ||
        (x0_is_mdu    && int_dep(d1_ctrl, x0_ctrl.rd, x0_ctrl.rd_wen)) ||
        (m0_is_mdu    && int_dep(d1_ctrl, m0_ctrl.rd, m0_ctrl.rd_wen)) ||
        (x0_is_fpu    && (int_dep(d1_ctrl, x0_ctrl.rd, x0_ctrl.rd_wen) || fp_dep(d1_ctrl, x0_ctrl.rd, x0_ctrl.frd_wen))) ||
        (m0_is_fpu    && (int_dep(d1_ctrl, m0_ctrl.rd, m0_ctrl.rd_wen) || fp_dep(d1_ctrl, m0_ctrl.rd, m0_ctrl.frd_wen)));

    logic s0_is_serial, older_serial, d_stall, x_advance, m_stall;
    assign s0_is_serial = q0_valid && (d0_ctrl.fu == FU_CSR || d0_ctrl.fu == FU_SYS || q0_fault || d0_ctrl.illegal);
    assign older_serial = (x0_valid && (x0_ctrl.fu == FU_CSR || x0_ctrl.fu == FU_SYS || x0_fault || x0_ctrl.illegal)) ||
                          (m0_valid && (m0_ctrl.fu == FU_CSR || m0_ctrl.fu == FU_SYS || m0_exc.valid));

    assign d_stall = s0_inflight_haz ||
                     (s0_is_serial && (x0_valid || x1_valid || m0_valid || m1_valid)) ||
                     (q0_valid && older_serial) ||
                     m_stall;

    logic can_dual_normal, can_dual_swap, can_dual_issue, d_swap;
    assign can_dual_normal = q0_valid && q1_valid &&
                             !q0_fault && !d0_ctrl.illegal &&
                             !q1_fault && !d1_ctrl.illegal &&
                             !d1_ctrl.is_fp &&
                             !(d0_ctrl.fu inside {FU_CSR, FU_SYS, FU_BRANCH}) &&
                             (d1_ctrl.fu inside {FU_ALU, FU_BRANCH}) &&
                             !s1_inflight_haz &&
                             !int_dep(d1_ctrl, d0_ctrl.rd, d0_ctrl.rd_wen) &&
                             !(d0_ctrl.rd_wen && d1_ctrl.rd_wen && (d0_ctrl.rd != 5'd0) && (d0_ctrl.rd == d1_ctrl.rd));

    // Allow (ALU, Load/Store/FLoad/FStore/MDU/FPU) to dual-issue by swapping d1 -> Pipe 0, d0 -> Pipe 1.
    // d0 is a pure integer ALU op (cannot fault), so m0_swapped_r preserves exact trap ordering.
    assign can_dual_swap = q0_valid && q1_valid &&
                           !q0_fault && !d0_ctrl.illegal &&
                           !q1_fault && !d1_ctrl.illegal &&
                           !d0_ctrl.is_fp && (d0_ctrl.fu == FU_ALU) &&
                           (d1_ctrl.fu inside {FU_LOAD, FU_STORE, FU_FLOAD, FU_FSTORE, FU_MDU, FU_FPU}) &&
                           !s1_inflight_haz &&
                           !int_dep(d1_ctrl, d0_ctrl.rd, d0_ctrl.rd_wen) &&
                           !(d0_ctrl.rd_wen && d1_ctrl.rd_wen && (d0_ctrl.rd != 5'd0) && (d0_ctrl.rd == d1_ctrl.rd));

    assign can_dual_issue = can_dual_normal || can_dual_swap;

    // Decoupled from final_front_flush: flush overrides X registers and dq on the same edge.
    logic d_issue0, d_issue1;
    assign d_issue0   = q0_valid && !d_stall;
    assign d_issue1   = d_issue0 && can_dual_issue;
    assign d_swap     = d_issue1 && !can_dual_normal && can_dual_swap;
    assign dq_pop_cnt = d_issue1 ? 2'd2 : d_issue0 ? 2'd1 : 2'd0;

    // =========================================================================
    // X Stage: Dual ALU, Branch Resolve (Pipe 0 or Pipe 1), MDU, FPU, D$
    // =========================================================================
    logic [31:0] m0_fwd_data, m1_fwd_data;
    logic        m0_fwd_ok, m1_fwd_ok;
    logic [63:0] m0_ffwd_data;
    logic        m0_ffwd_ok;
    logic        m_dcache_ready, m_dcache_fault, m_dcache_fault_store;
    logic [31:0] m_dcache_rdata, m_dcache_fault_addr;
    logic [63:0] m_dcache_rdata64, m0_dcache_fresult;
    logic        m_mdu_busy, m_mdu_done;
    logic [31:0] m_mdu_res;
    logic        m_fpu_busy, m_fpu_done;
    logic [63:0] m_fpu_fres;
    logic [31:0] m_fpu_ires;
    logic [4:0]  m_fpu_flags;
    logic [31:0] m_csr_rdata;
    logic        m_csr_legal;

    assign m0_dcache_fresult = m0_ctrl.is_dp ? m_dcache_rdata64 : {32'hFFFFFFFF, m_dcache_rdata};

    always_comb begin
        m0_fwd_ok   = m0_valid && m0_ctrl.rd_wen && (m0_ctrl.rd != 5'd0) && !m0_exc.valid;
        m0_fwd_data = m0_alu_res;
        case (m0_ctrl.wb_sel)
            WB_ALU, WB_PC: m0_fwd_data = m0_alu_res;
            WB_MEM, WB_AMO: m0_fwd_ok  = 1'b0; // forward from registered w0_data
            WB_MDU:         m0_fwd_ok  = 1'b0; // interlocked in D; forward from W
            WB_FPU:         m0_fwd_ok  = 1'b0;
            WB_CSR:         m0_fwd_ok  = 1'b0; // CSR ops are serialized in D
            default:        m0_fwd_data = m0_alu_res;
        endcase

        // A D$ fault on Pipe 0 squashes X via front_flush_from_m, so m1_fwd_ok omits m_dcache_fault.
        m1_fwd_ok   = m1_valid && m1_ctrl.rd_wen && (m1_ctrl.rd != 5'd0) && !m0_exc.valid;
        m1_fwd_data = m1_alu_res;

        m0_ffwd_ok   = m0_valid && m0_ctrl.frd_wen && !m0_exc.valid;
        m0_ffwd_data = m_fpu_fres;
        case (m0_ctrl.wb_sel)
            WB_FMEM: m0_ffwd_ok = 1'b0; // forward from registered fw_data
            WB_FPU:  m0_ffwd_ok = 1'b0; // interlocked in D; forward from fw_data
            default: begin m0_ffwd_ok = 1'b0; end
        endcase
    end

    // Forwarding muxes inlined in always_comb (priority: m1 > m0 > w1 > w0 > snapshot).
    logic [31:0] x0_op1, x0_op2, x1_op1, x1_op2;
    logic [63:0] x0_fop1, x0_fop2, x0_fop3;
    always_comb begin
        if (x0_ctrl.rs1 == 5'd0)                     x0_op1 = 32'd0;
        else if (m1_fwd_ok && m1_ctrl.rd == x0_ctrl.rs1) x0_op1 = m1_fwd_data;
        else if (m0_fwd_ok && m0_ctrl.rd == x0_ctrl.rs1) x0_op1 = m0_fwd_data;
        else if (wb1_wen && wb1_rd == x0_ctrl.rs1)   x0_op1 = wb1_data;
        else if (wb0_wen && wb0_rd == x0_ctrl.rs1)   x0_op1 = wb0_data;
        else                                         x0_op1 = x0_rs1_val;

        if (x0_ctrl.rs2 == 5'd0)                     x0_op2 = 32'd0;
        else if (m1_fwd_ok && m1_ctrl.rd == x0_ctrl.rs2) x0_op2 = m1_fwd_data;
        else if (m0_fwd_ok && m0_ctrl.rd == x0_ctrl.rs2) x0_op2 = m0_fwd_data;
        else if (wb1_wen && wb1_rd == x0_ctrl.rs2)   x0_op2 = wb1_data;
        else if (wb0_wen && wb0_rd == x0_ctrl.rs2)   x0_op2 = wb0_data;
        else                                         x0_op2 = x0_rs2_val;

        if (x1_ctrl.rs1 == 5'd0)                     x1_op1 = 32'd0;
        else if (m1_fwd_ok && m1_ctrl.rd == x1_ctrl.rs1) x1_op1 = m1_fwd_data;
        else if (m0_fwd_ok && m0_ctrl.rd == x1_ctrl.rs1) x1_op1 = m0_fwd_data;
        else if (wb1_wen && wb1_rd == x1_ctrl.rs1)   x1_op1 = wb1_data;
        else if (wb0_wen && wb0_rd == x1_ctrl.rs1)   x1_op1 = wb0_data;
        else                                         x1_op1 = x1_rs1_val;

        if (x1_ctrl.rs2 == 5'd0)                     x1_op2 = 32'd0;
        else if (m1_fwd_ok && m1_ctrl.rd == x1_ctrl.rs2) x1_op2 = m1_fwd_data;
        else if (m0_fwd_ok && m0_ctrl.rd == x1_ctrl.rs2) x1_op2 = m0_fwd_data;
        else if (wb1_wen && wb1_rd == x1_ctrl.rs2)   x1_op2 = wb1_data;
        else if (wb0_wen && wb0_rd == x1_ctrl.rs2)   x1_op2 = wb0_data;
        else                                         x1_op2 = x1_rs2_val;

        if (m0_ffwd_ok && m0_ctrl.rd == x0_ctrl.rs1) x0_fop1 = m0_ffwd_data;
        else if (fwb_wen && fwb_rd == x0_ctrl.rs1)   x0_fop1 = fwb_data;
        else                                         x0_fop1 = x0_frs1_val;

        if (m0_ffwd_ok && m0_ctrl.rd == x0_ctrl.rs2) x0_fop2 = m0_ffwd_data;
        else if (fwb_wen && fwb_rd == x0_ctrl.rs2)   x0_fop2 = fwb_data;
        else                                         x0_fop2 = x0_frs2_val;

        if (m0_ffwd_ok && m0_ctrl.rd == x0_ctrl.rs3) x0_fop3 = m0_ffwd_data;
        else if (fwb_wen && fwb_rd == x0_ctrl.rs3)   x0_fop3 = fwb_data;
        else                                         x0_fop3 = x0_frs3_val;
    end

    logic [31:0] x0_alu_res, x1_alu_res;
    apex_alu u_alu0 (
        .op     (x0_ctrl.alu_op),
        .a      (x0_ctrl.op_a_pc  ? x0_pc  : x0_op1),
        .b      (x0_ctrl.op_b_imm ? x0_imm : x0_op2),
        .result (x0_alu_res)
    );
    apex_alu u_alu1 (
        .op     (x1_ctrl.alu_op),
        .a      (x1_ctrl.op_a_pc  ? x1_pc  : x1_op1),
        .b      (x1_ctrl.op_b_imm ? x1_imm : x1_op2),
        .result (x1_alu_res)
    );

    // Branch evaluation helper
    function automatic logic eval_cond_br(input logic [2:0] f3, input logic [31:0] a, input logic [31:0] b);
        case (f3)
            3'b000:  return (a == b);
            3'b001:  return (a != b);
            3'b100:  return ($signed(a) <  $signed(b));
            3'b101:  return ($signed(a) >= $signed(b));
            3'b110:  return (a <  b);
            3'b111:  return (a >= b);
            default: return 1'b0;
        endcase
    endfunction

    logic        x0_br_taken, x1_br_taken;
    logic [31:0] x0_br_target, x1_br_target;
    logic [31:0] x0_ret_addr, x1_ret_addr;
    logic        x0_mispredict, x1_mispredict;

    assign x0_ret_addr = x0_pc + (x0_ctrl.is_comp ? 32'd2 : 32'd4);
    assign x1_ret_addr = x1_pc + (x1_ctrl.is_comp ? 32'd2 : 32'd4);

    always_comb begin
        x0_br_taken  = 1'b0;
        x0_br_target = x0_pc + x0_imm;
        if (x0_ctrl.br_type == BR_COND) begin
            x0_br_taken = eval_cond_br(x0_ctrl.funct3, x0_op1, x0_op2);
        end
        else if (x0_ctrl.br_type == BR_JAL) begin
            x0_br_taken = 1'b1;
        end
        else if (x0_ctrl.br_type == BR_JALR) begin
            x0_br_taken  = 1'b1;
            x0_br_target = (x0_op1 + x0_imm) & 32'hFFFFFFFE;
        end

        x1_br_taken  = 1'b0;
        x1_br_target = x1_pc + x1_imm;
        if (x1_ctrl.br_type == BR_COND) begin
            x1_br_taken = eval_cond_br(x1_ctrl.funct3, x1_op1, x1_op2);
        end
        else if (x1_ctrl.br_type == BR_JAL) begin
            x1_br_taken = 1'b1;
        end
        else if (x1_ctrl.br_type == BR_JALR) begin
            x1_br_taken  = 1'b1;
            x1_br_target = (x1_op1 + x1_imm) & 32'hFFFFFFFE;
        end
    end

    // Pipe 0 alignment & exception check
    // Dedicated effective-address adder keeps apex_alu off D$ lookup and misalignment check.
    logic [31:0] x0_eff_addr;
    logic        x0_is_mem, x0_mem_misaligned, x0_fp_illegal;
    assign x0_eff_addr   = (x0_ctrl.fu == FU_AMO) ? x0_op1 : (x0_op1 + x0_imm);
    assign x0_is_mem     = (x0_ctrl.fu inside {FU_LOAD, FU_STORE, FU_AMO, FU_FLOAD, FU_FSTORE});
    assign x0_fp_illegal = x0_ctrl.is_fp && ((mstatus_fs == 2'b00) ||
                           (x0_ctrl.fp_uses_rm && x0_ctrl.funct3 == 3'b111 && frm_out > 3'b100));

    always_comb begin
        x0_mem_misaligned = 1'b0;
        if (x0_ctrl.fu == FU_AMO) begin
            x0_mem_misaligned = (x0_eff_addr[1:0] != 2'b00);
        end
        else if (x0_ctrl.fu inside {FU_LOAD, FU_STORE, FU_FLOAD, FU_FSTORE}) begin
            if (x0_ctrl.funct3[1:0] == 2'b01) begin
                x0_mem_misaligned = x0_eff_addr[0];
            end
            else if (x0_ctrl.funct3[1:0] == 2'b10) begin
                x0_mem_misaligned = (x0_eff_addr[1:0] != 2'b00);
            end
            else if (x0_ctrl.funct3[1:0] == 2'b11) begin
                x0_mem_misaligned = (x0_eff_addr[2:0] != 3'b000);
            end
        end
    end

    apex_exc_t x0_exc;
    always_comb begin
        x0_exc = '0;
        if (x0_valid) begin
            if (x0_fault) begin
                x0_exc.valid = 1'b1; x0_exc.cause = 5'd1; x0_exc.tval = x0_fault_addr;
            end
            else if (x0_ctrl.illegal || x0_fp_illegal) begin
                x0_exc.valid = 1'b1; x0_exc.cause = 5'd2; x0_exc.tval = x0_inst_raw;
            end
            else if (x0_ctrl.is_ecall) begin
                x0_exc.valid = 1'b1; x0_exc.cause = 5'd11; x0_exc.tval = 32'd0;
            end
            else if (x0_ctrl.is_ebreak) begin
                x0_exc.valid = 1'b1; x0_exc.cause = 5'd3; x0_exc.tval = x0_pc;
            end
            else if (x0_is_mem && x0_mem_misaligned) begin
                x0_exc.valid = 1'b1;
                x0_exc.cause = (x0_ctrl.fu == FU_LOAD || x0_ctrl.fu == FU_FLOAD ||
                                (x0_ctrl.fu == FU_AMO && x0_ctrl.amo_op == AMO_LR)) ? 5'd4 : 5'd6;
                x0_exc.tval  = x0_eff_addr;
            end
        end
    end

    assign x0_mispredict = x0_valid && !x0_exc.valid &&
                           ((x0_br_taken != x0_pred_taken) ||
                            (x0_br_taken && (x0_br_target != x0_pred_target)));
    assign x1_mispredict = x1_valid && !x0_exc.valid &&
                           ((x1_br_taken != x1_pred_taken) ||
                            (x1_br_taken && (x1_br_target != x1_pred_target)));

    // Branch predictor update (Pipe 0 or Pipe 1; never both in same cycle)
    logic use_bp_x1;
    assign use_bp_x1       = x1_valid && !x0_exc.valid && (x1_ctrl.br_type != BR_NONE);
    assign bp_upd_valid    = !m_stall && !front_flush_from_m &&
                             ((x0_valid && !x0_exc.valid && x0_ctrl.br_type != BR_NONE) || use_bp_x1);
    assign bp_upd_pc       = use_bp_x1 ? x1_pc          : x0_pc;
    assign bp_upd_is_cond  = use_bp_x1 ? (x1_ctrl.br_type == BR_COND) : (x0_ctrl.br_type == BR_COND);
    assign bp_upd_is_jal   = use_bp_x1 ? (x1_ctrl.br_type == BR_JAL)  : (x0_ctrl.br_type == BR_JAL);
    assign bp_upd_is_call  = use_bp_x1 ? ((x1_ctrl.br_type inside {BR_JAL, BR_JALR}) && (x1_ctrl.rd == 5'd1 || x1_ctrl.rd == 5'd5))
                                       : ((x0_ctrl.br_type inside {BR_JAL, BR_JALR}) && (x0_ctrl.rd == 5'd1 || x0_ctrl.rd == 5'd5));
    assign bp_upd_is_ret   = use_bp_x1 ? ((x1_ctrl.br_type == BR_JALR) && (x1_ctrl.rs1 == 5'd1 || x1_ctrl.rs1 == 5'd5) && (x1_ctrl.rd != x1_ctrl.rs1))
                                       : ((x0_ctrl.br_type == BR_JALR) && (x0_ctrl.rs1 == 5'd1 || x0_ctrl.rs1 == 5'd5) && (x0_ctrl.rd != x0_ctrl.rs1));
    assign bp_upd_taken    = use_bp_x1 ? x1_br_taken    : x0_br_taken;
    assign bp_upd_target   = use_bp_x1 ? x1_br_target   : x0_br_target;
    assign bp_upd_ret_addr = use_bp_x1 ? x1_ret_addr    : x0_ret_addr;
    assign bp_upd_mispred  = use_bp_x1 ? x1_mispredict  : x0_mispredict;
    assign bp_upd_ghr      = use_bp_x1 ? x1_pred_ghr    : x0_pred_ghr;
    assign bp_upd_ras_sp   = use_bp_x1 ? x1_pred_ras_sp : x0_pred_ras_sp;

    logic        flush_redirect;
    logic [31:0] redirect_pc;
    assign flush_redirect = (x0_mispredict || x1_mispredict) && !m_stall && !front_flush_from_m;
    assign redirect_pc    = x0_mispredict ? (x0_br_taken ? x0_br_target : x0_ret_addr)
                                          : (x1_br_taken ? x1_br_target : x1_ret_addr);

    assign x_advance = !m_stall && !front_flush_from_m;

    // =========================================================================
    // D$, MDU, FPU (Pipe 0 only)
    // =========================================================================
    logic dc_fence_req, dc_fence_done, dc_drained;
    apex_dcache #(
        .CACHE_KB(DCACHE_KB),
        .WAYS    (DWAYS),
        .SB_DEPTH(SB_DEPTH),
        .HART_ID (int'(HART_ID))
    ) u_dcache (
        .clk               (clk),
        .n_rst             (n_rst),
        .x_valid           (x0_valid && x0_is_mem && !x0_exc.valid),
        .x_write           (x0_ctrl.fu == FU_STORE || x0_ctrl.fu == FU_FSTORE),
        .x_amo             (x0_ctrl.fu == FU_AMO),
        .x_amo_op          (x0_ctrl.amo_op),
        .x_funct3          (x0_ctrl.funct3),
        .x_addr            (x0_eff_addr),
        .x_wdata           ((x0_ctrl.fu == FU_FSTORE) ? x0_fop2 : {32'd0, x0_op2}),
        .x_accept          (x_advance),
        .m_clear           (front_flush_from_m || wfi_resume_redirect),
        .m_ready           (m_dcache_ready),
        .m_rdata           (m_dcache_rdata),
        .m_rdata64         (m_dcache_rdata64),
        .m_fault           (m_dcache_fault),
        .m_fault_addr      (m_dcache_fault_addr),
        .m_fault_is_store  (m_dcache_fault_store),
        .fence_req         (dc_fence_req),
        .fence_done        (dc_fence_done),
        .drained           (dc_drained),
        .ram_rd_valid      (dc_rd_valid),
        .ram_rd_addr       (dc_rd_addr),
        .ram_rd_ready      (dc_rd_ready),
        .ram_rd_resp_valid (dc_rd_resp_valid),
        .ram_rd_resp_data  (ram_rd_resp_data),
        .ram_cm_cmd        (ram_cm_cmd),
        .ram_cm_addr       (ram_cm_addr),
        .ram_cm_wdata      (ram_cm_wdata),
        .ram_cm_mask       (ram_cm_mask),
        .ram_cm_amo_op     (ram_cm_amo_op),
        .ram_cm_ack        (ram_cm_ack),
        .ram_cm_rdata      (ram_cm_rdata),
        .snoop_inv_valid   (snoop_inv_valid),
        .snoop_inv_addr    (snoop_inv_addr),
        .snoop_inv_src_hart(snoop_inv_src_hart),
        .snoop_inv_from_ext(snoop_inv_from_ext),
        .snoop_inv_wdata   (snoop_inv_wdata),
        .snoop_inv_mask    (snoop_inv_mask),
        .uc_valid          (d_uc_valid),
        .uc_write          (d_uc_write),
        .uc_addr           (d_uc_addr),
        .uc_wdata          (d_uc_wdata),
        .uc_mask           (d_uc_mask),
        .uc_ready          (d_uc_ready),
        .uc_rdata          (d_uc_rdata),
        .uc_error          (d_uc_error)
    );

    apex_mdu u_mdu (
        .clk    (clk),
        .n_rst  (n_rst),
        .start  (x0_valid && (x0_ctrl.fu == FU_MDU) && !x0_exc.valid && x_advance),
        .op     (x0_ctrl.mdu_op),
        .a      (x0_op1),
        .b      (x0_op2),
        .busy   (m_mdu_busy),
        .done   (m_mdu_done),
        .result (m_mdu_res)
    );

    logic [2:0] x0_fpu_rm;
    assign x0_fpu_rm = (x0_ctrl.funct3 == 3'b111) ? frm_out : x0_ctrl.funct3;

    if ((F_EXTENSION || D_EXTENSION) && !EXTERNAL_FPU) begin : g_fpu
        apex_fpu #(.HAS_D(D_EXTENSION)) u_fpu (
            .clk      (clk),
            .n_rst    (n_rst),
            .start    (x0_valid && (x0_ctrl.fu == FU_FPU) && !x0_exc.valid && x_advance),
            .op       (x0_ctrl.fpu_op),
            .is_dp    (x0_ctrl.is_dp),
            .rm       (x0_fpu_rm),
            .rs1_f    (x0_fop1),
            .rs2_f    (x0_fop2),
            .rs3_f    (x0_fop3),
            .rs1_i    (x0_op1),
            .busy     (m_fpu_busy),
            .done     (m_fpu_done),
            .f_result (m_fpu_fres),
            .i_result (m_fpu_ires),
            .fflags   (m_fpu_flags)
        );
        assign fpu_req_valid = 1'b0;
        assign fpu_req_op    = FPU_ADD;
        assign fpu_req_is_dp = 1'b0;
        assign fpu_req_rm    = 3'd0;
        assign fpu_req_rs1_f = 64'd0;
        assign fpu_req_rs2_f = 64'd0;
        assign fpu_req_rs3_f = 64'd0;
        assign fpu_req_rs1_i = 32'd0;
    end
    else if ((F_EXTENSION || D_EXTENSION) && EXTERNAL_FPU) begin : g_ext_fpu
        logic         ext_req_r;
        logic         ext_done_r;
        apex_fpu_op_t ext_op_r;
        logic         ext_dp_r;
        logic [2:0]   ext_rm_r;
        logic [63:0]  ext_rs1_f_r, ext_rs2_f_r, ext_rs3_f_r;
        logic [31:0]  ext_rs1_i_r;
        logic [63:0]  ext_fres_r;
        logic [31:0]  ext_ires_r;
        logic [4:0]   ext_flg_r;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                ext_req_r   <= 1'b0;
                ext_done_r  <= 1'b0;
                ext_op_r    <= FPU_ADD;
                ext_dp_r    <= 1'b0;
                ext_rm_r    <= 3'd0;
                ext_rs1_f_r <= 64'd0;
                ext_rs2_f_r <= 64'd0;
                ext_rs3_f_r <= 64'd0;
                ext_rs1_i_r <= 32'd0;
                ext_fres_r  <= 64'd0;
                ext_ires_r  <= 32'd0;
                ext_flg_r   <= 5'd0;
            end
            else if (front_flush_from_m || wfi_resume_redirect) begin
                ext_req_r  <= 1'b0;
                ext_done_r <= 1'b0;
            end
            else if (ext_req_r && fpu_resp_done) begin
                ext_req_r  <= 1'b0;
                ext_done_r <= 1'b1;
                ext_fres_r <= fpu_resp_f_result;
                ext_ires_r <= fpu_resp_i_result;
                ext_flg_r  <= fpu_resp_fflags;
            end
            else if (x_advance) begin
                ext_done_r <= 1'b0;
                if (x0_valid && (x0_ctrl.fu == FU_FPU) && !x0_exc.valid) begin
                    ext_req_r   <= 1'b1;
                    ext_op_r    <= x0_ctrl.fpu_op;
                    ext_dp_r    <= x0_ctrl.is_dp;
                    ext_rm_r    <= x0_fpu_rm;
                    ext_rs1_f_r <= x0_fop1;
                    ext_rs2_f_r <= x0_fop2;
                    ext_rs3_f_r <= x0_fop3;
                    ext_rs1_i_r <= x0_op1;
                end
            end
        end

        assign fpu_req_valid = ext_req_r;
        assign fpu_req_op    = ext_op_r;
        assign fpu_req_is_dp = ext_dp_r;
        assign fpu_req_rm    = ext_rm_r;
        assign fpu_req_rs1_f = ext_rs1_f_r;
        assign fpu_req_rs2_f = ext_rs2_f_r;
        assign fpu_req_rs3_f = ext_rs3_f_r;
        assign fpu_req_rs1_i = ext_rs1_i_r;

        assign m_fpu_busy  = ext_req_r;
        assign m_fpu_done  = ext_done_r;
        assign m_fpu_fres  = ext_fres_r;
        assign m_fpu_ires  = ext_ires_r;
        assign m_fpu_flags = ext_flg_r;
    end
    else begin : g_no_fpu
        assign fpu_req_valid = 1'b0;
        assign fpu_req_op    = FPU_ADD;
        assign fpu_req_is_dp = 1'b0;
        assign fpu_req_rm    = 3'd0;
        assign fpu_req_rs1_f = 64'd0;
        assign fpu_req_rs2_f = 64'd0;
        assign fpu_req_rs3_f = 64'd0;
        assign fpu_req_rs1_i = 32'd0;
        assign m_fpu_busy  = 1'b0;
        assign m_fpu_done  = 1'b0;
        assign m_fpu_fres  = 64'd0;
        assign m_fpu_ires  = 32'd0;
        assign m_fpu_flags = 5'd0;
    end

    // =========================================================================
    // M Stage: CSR, Fence, WFI, Precise Traps/Interrupts, Dual Retire
    // =========================================================================
    logic        m_csr_wen;
    logic [31:0] m_csr_wdata;
    logic        m_csr_illegal;
    assign m_csr_illegal = m0_valid && (m0_ctrl.fu == FU_CSR) && !m0_exc.valid &&
                           (!m_csr_legal || ((m0_csr_addr[11:10] == 2'b11) && (m0_ctrl.csr_op == 2'b00 || m0_csr_wdata_src != 32'd0)));

    always_comb begin
        m_csr_wen   = 1'b0;
        m_csr_wdata = m0_csr_wdata_src;
        if (m0_valid && (m0_ctrl.fu == FU_CSR) && !m0_exc.valid && !m_csr_illegal) begin
            case (m0_ctrl.csr_op)
                2'b00: begin m_csr_wen = 1'b1; m_csr_wdata = m0_csr_wdata_src; end
                2'b01: begin m_csr_wen = (m0_csr_wdata_src != 32'd0); m_csr_wdata = m_csr_rdata | m0_csr_wdata_src; end
                2'b10: begin m_csr_wen = (m0_csr_wdata_src != 32'd0); m_csr_wdata = m_csr_rdata & ~m0_csr_wdata_src; end
                default: m_csr_wen = 1'b0;
            endcase
        end
    end

    apex_exc_t m0_final_exc;
    always_comb begin
        m0_final_exc = m0_exc;
        if (!m0_final_exc.valid && m0_valid) begin
            // apex_dcache guarantees m_fault implies m_ready; omit m_dcache_ready to keep
            // tag_mem/cache_hit off trap_redirect and u_icache.flush.
            if (m0_is_mem && m_dcache_fault) begin
                m0_final_exc.valid = 1'b1;
                m0_final_exc.cause = m_dcache_fault_store ? 5'd7 : 5'd5;
                m0_final_exc.tval  = m_dcache_fault_addr;
            end
            else if (m_csr_illegal) begin
                m0_final_exc.valid = 1'b1;
                m0_final_exc.cause = 5'd2;
                m0_final_exc.tval  = m0_inst_raw;
            end
        end
    end

    logic m_is_fence, m_is_fencei, m_is_wfi;
    assign m_is_fence      = m0_valid && (m0_ctrl.fu == FU_SYS) && (m0_ctrl.sys_op == SYS_FENCE)  && !m0_exc.valid;
    assign m_is_fencei     = m0_valid && (m0_ctrl.fu == FU_SYS) && (m0_ctrl.sys_op == SYS_FENCEI) && !m0_exc.valid;
    assign m_is_wfi        = m0_valid && (m0_ctrl.fu == FU_SYS) && (m0_ctrl.sys_op == SYS_WFI)    && !m0_exc.valid;
    assign dc_fence_req    = m_is_fence || m_is_fencei;
    assign ic_inv_all      = m_is_fencei && dc_fence_done;
    assign fencei_redirect = m_is_fencei && dc_fence_done && !ic_inv_busy;

    assign m_stall = m0_valid && (
        (m0_is_mem && !m0_exc.valid && !m_dcache_ready) ||
        (m0_ctrl.fu == FU_MDU && !m0_exc.valid && !m_mdu_done) ||
        (m0_ctrl.fu == FU_FPU && !m0_exc.valid && !m_fpu_done) ||
        ((m_is_fence || m_is_fencei) && !dc_fence_done) ||
        (m_is_fencei && ic_inv_busy)
    );

    logic m0_take_exc, m0_take_irq, m0_retire, m1_retire;
    logic [31:0] wfi_resume_pc;

    assign m0_take_exc = m0_valid && !m_stall && m0_final_exc.valid;
    // Interrupt at a clean non-branch/non-store/non-CSR/non-SYS m0 boundary.
    // m0 completes and retires; m1 is squashed so it re-executes after mret.
    assign m0_take_irq = irq_pending && !m0_take_exc && (
        (wfi_sleeping && !sim_halted_r) ||
        (m0_valid && !m_stall && !m0_swapped_r && !m0_ctrl.is_mret && !m_is_fencei &&
         (m0_ctrl.br_type == BR_NONE) &&
         !(m0_ctrl.fu inside {FU_STORE, FU_FSTORE, FU_CSR, FU_SYS}))
    );
    assign trap_redirect      = m0_take_exc || m0_take_irq;
    assign mret_redirect      = m0_valid && !m_stall && !m0_take_exc && m0_ctrl.is_mret;
    assign front_flush_from_m = trap_redirect || mret_redirect || fencei_redirect;
    assign m0_retire          = m0_valid && !m_stall && !m0_take_exc;
    assign m1_retire          = m1_valid && !m_stall && (!m0_take_exc || m0_swapped_r) && !m0_take_irq;

    logic [31:0] m_trap_pc;
    assign m_trap_pc = wfi_sleeping ? wfi_resume_pc :
                       (m0_take_irq ? (m0_pc + (m0_ctrl.is_comp ? 32'd2 : 32'd4)) : m0_pc);

    apex_csr #(.HART_ID(HART_ID)) u_csr (
        .clk          (clk),
        .n_rst        (n_rst),
        .csr_addr     (m0_csr_addr),
        .csr_rdata    (m_csr_rdata),
        .csr_legal    (m_csr_legal),
        .csr_wen      (m_csr_wen && !m0_take_exc),
        .csr_wdata    (m_csr_wdata),
        .retire_pulse (m0_retire),
        .retire_extra (m1_retire),
        .soft_irq     (soft_irq),
        .timer_irq    (timer_irq),
        .external_irq (external_irq),
        .irq_pending  (irq_pending),
        .irq_cause    (irq_cause),
        .wfi_wake     (wfi_wake),
        .mie_out      (mie_out),
        .trap_enter   (trap_redirect),
        .trap_is_irq  (m0_take_irq),
        .trap_cause   (m0_take_irq ? irq_cause : m0_final_exc.cause),
        .trap_pc      (m_trap_pc),
        .trap_tval    (m0_take_irq ? 32'd0 : m0_final_exc.tval),
        .trap_vector  (trap_vector),
        .mret_enter   (mret_redirect),
        .mepc_out     (mepc_out),
        .fp_flags_wen (m0_retire && (m0_ctrl.fu == FU_FPU) && (m_fpu_flags != 5'd0)),
        .fp_flags_in  (m_fpu_flags),
        .fp_reg_dirty (m0_retire && (m0_ctrl.frd_wen || ((m0_ctrl.fu == FU_FPU) && (m_fpu_flags != 5'd0)))),
        .mstatus_fs   (mstatus_fs),
        .frm_out      (frm_out)
    );

`ifndef SYNTHESIS
    initial finish_on_wfi_en = $test$plusargs("FINISH_ON_WFI");
`else
    assign finish_on_wfi_en = 1'b0;
`endif

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            wfi_sleeping  <= 1'b0;
            wfi_resume_pc <= 32'd0;
            sim_halted_r  <= 1'b0;
        end
        else if (trap_redirect) begin
            wfi_sleeping <= 1'b0;
        end
        else if (wfi_sleeping) begin
            if (wfi_wake && !sim_halted_r) begin
                wfi_sleeping <= 1'b0;
            end
            else if (finish_on_wfi_en && mie_out == 32'd0 && dc_drained) begin
                sim_halted_r <= 1'b1;
            end
        end
        else if (m_is_wfi && !m_stall && !m0_take_exc && !m0_take_irq) begin
            wfi_sleeping  <= 1'b1;
            wfi_resume_pc <= m0_pc + (m0_ctrl.is_comp ? 32'd2 : 32'd4);
        end
    end

    assign halted  = sim_halted_r;
    assign flushed = sim_halted_r && dc_drained && !rd_inflight_r && !i_uc_valid && !d_uc_valid;

    assign wfi_resume_redirect = wfi_sleeping && !sim_halted_r && wfi_wake && !irq_pending;
    assign final_front_flush   = front_flush_from_m || wfi_resume_redirect || flush_redirect;
    assign final_redirect_pc   = trap_redirect       ? trap_vector :
                                 mret_redirect       ? mepc_out :
                                 fencei_redirect     ? (m0_pc + (m0_ctrl.is_comp ? 32'd2 : 32'd4)) :
                                 wfi_resume_redirect ? wfi_resume_pc :
                                                       redirect_pc;

    // =========================================================================
    // Pipeline Registers: D -> X, X -> M, M -> W
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            x0_valid <= 1'b0; x0_swapped_r <= 1'b0; x0_pc <= 32'd0; x0_inst_raw <= 32'h13; x0_ctrl <= '0; x0_imm <= 32'd0;
            x0_rs1_val <= 32'd0; x0_rs2_val <= 32'd0; x0_frs1_val <= 64'd0; x0_frs2_val <= 64'd0; x0_frs3_val <= 64'd0;
            x0_fault <= 1'b0; x0_fault_addr <= 32'd0;
            x0_pred_taken <= 1'b0; x0_pred_target <= 32'd0; x0_pred_ghr <= '0; x0_pred_ras_sp <= '0;

            x1_valid <= 1'b0; x1_pc <= 32'd0; x1_inst_raw <= 32'h13; x1_ctrl <= '0; x1_imm <= 32'd0;
            x1_rs1_val <= 32'd0; x1_rs2_val <= 32'd0;
            x1_pred_taken <= 1'b0; x1_pred_target <= 32'd0; x1_pred_ghr <= '0; x1_pred_ras_sp <= '0;

            m0_valid <= 1'b0; m0_swapped_r <= 1'b0; m0_pc <= 32'd0; m0_inst_raw <= 32'h13; m0_ctrl <= '0;
            m0_alu_res <= 32'd0; m0_rs2_val <= 32'd0; m0_csr_wdata_src <= 32'd0; m0_csr_addr <= 12'd0;
            m0_is_mem <= 1'b0; m0_mem_addr <= 32'd0; m0_exc <= '0;

            m1_valid <= 1'b0; m1_ctrl <= '0; m1_alu_res <= 32'd0;

            w0_valid <= 1'b0; w0_rd <= 5'd0; w0_data <= 32'd0;
            w1_valid <= 1'b0; w1_rd <= 5'd0; w1_data <= 32'd0;
            fw_valid <= 1'b0; fw_rd <= 5'd0; fw_data <= 64'd0;
        end
        else begin
            // D -> X
            if (final_front_flush) begin
                x0_valid     <= 1'b0;
                x0_swapped_r <= 1'b0;
                x1_valid     <= 1'b0;
            end
            else if (x_advance) begin
                if (d_issue0) begin
                    x0_valid       <= 1'b1;
                    x0_swapped_r   <= d_swap;
                    x0_pc          <= d_swap ? q1_pc          : q0_pc;
                    x0_inst_raw    <= d_swap ? d1_inst_canon  : d0_inst_canon;
                    x0_ctrl        <= d_swap ? d1_ctrl        : d0_ctrl;
                    x0_imm         <= d_swap ? d1_imm         : d0_imm;
                    x0_rs1_val     <= d_swap ? d1_rs1_val     : d0_rs1_val;
                    x0_rs2_val     <= d_swap ? d1_rs2_val     : d0_rs2_val;
                    x0_frs1_val    <= d0_frs1_val;
                    x0_frs2_val    <= d0_frs2_val;
                    x0_frs3_val    <= d0_frs3_val;
                    x0_fault       <= d_swap ? q1_fault       : q0_fault;
                    x0_fault_addr  <= d_swap ? q1_fault_addr  : q0_fault_addr;
                    x0_pred_taken  <= d_swap ? q1_pred_taken  : q0_pred_taken;
                    x0_pred_target <= d_swap ? q1_pred_target : q0_pred_target;
                    x0_pred_ghr    <= d_swap ? q1_pred_ghr    : q0_pred_ghr;
                    x0_pred_ras_sp <= d_swap ? q1_pred_ras_sp : q0_pred_ras_sp;
                end
                else begin
                    x0_valid     <= 1'b0;
                    x0_swapped_r <= 1'b0;
                end

                if (d_issue1) begin
                    x1_valid       <= 1'b1;
                    x1_pc          <= d_swap ? q0_pc          : q1_pc;
                    x1_inst_raw    <= d_swap ? d0_inst_canon  : d1_inst_canon;
                    x1_ctrl        <= d_swap ? d0_ctrl        : d1_ctrl;
                    x1_imm         <= d_swap ? d0_imm         : d1_imm;
                    x1_rs1_val     <= d_swap ? d0_rs1_val     : d1_rs1_val;
                    x1_rs2_val     <= d_swap ? d0_rs2_val     : d1_rs2_val;
                    x1_pred_taken  <= d_swap ? q0_pred_taken  : q1_pred_taken;
                    x1_pred_target <= d_swap ? q0_pred_target : q1_pred_target;
                    x1_pred_ghr    <= d_swap ? q0_pred_ghr    : q1_pred_ghr;
                    x1_pred_ras_sp <= d_swap ? q0_pred_ras_sp : q1_pred_ras_sp;
                end
                else begin
                    x1_valid <= 1'b0;
                end
            end
            else begin
                // Keep held X operand snapshots coherent with writes retiring from W.
                if (x0_valid) begin
                    if (wb0_wen && wb0_rd != 5'd0 && wb0_rd == x0_ctrl.rs1) x0_rs1_val <= wb0_data;
                    if (wb0_wen && wb0_rd != 5'd0 && wb0_rd == x0_ctrl.rs2) x0_rs2_val <= wb0_data;
                    if (wb1_wen && wb1_rd != 5'd0 && wb1_rd == x0_ctrl.rs1) x0_rs1_val <= wb1_data;
                    if (wb1_wen && wb1_rd != 5'd0 && wb1_rd == x0_ctrl.rs2) x0_rs2_val <= wb1_data;
                    if (fwb_wen && fwb_rd == x0_ctrl.rs1) x0_frs1_val <= fwb_data;
                    if (fwb_wen && fwb_rd == x0_ctrl.rs2) x0_frs2_val <= fwb_data;
                    if (fwb_wen && fwb_rd == x0_ctrl.rs3) x0_frs3_val <= fwb_data;
                end
                if (x1_valid) begin
                    if (wb0_wen && wb0_rd != 5'd0 && wb0_rd == x1_ctrl.rs1) x1_rs1_val <= wb0_data;
                    if (wb0_wen && wb0_rd != 5'd0 && wb0_rd == x1_ctrl.rs2) x1_rs2_val <= wb0_data;
                    if (wb1_wen && wb1_rd != 5'd0 && wb1_rd == x1_ctrl.rs1) x1_rs1_val <= wb1_data;
                    if (wb1_wen && wb1_rd != 5'd0 && wb1_rd == x1_ctrl.rs2) x1_rs2_val <= wb1_data;
                end
            end

            // X -> M
            if (front_flush_from_m || wfi_resume_redirect) begin
                m0_valid     <= 1'b0;
                m0_swapped_r <= 1'b0;
                m1_valid     <= 1'b0;
            end
            else if (!m_stall) begin
                m0_valid         <= x0_valid;
                m0_swapped_r     <= x0_swapped_r;
                m0_pc            <= x0_pc;
                m0_inst_raw      <= x0_inst_raw;
                m0_ctrl          <= x0_ctrl;
                m0_alu_res       <= (x0_ctrl.wb_sel == WB_PC) ? x0_ret_addr : x0_alu_res;
                m0_rs2_val       <= x0_op2;
                m0_csr_wdata_src <= x0_ctrl.csr_imm ? {27'd0, x0_ctrl.rs1} : x0_op1;
                m0_csr_addr      <= x0_imm[11:0];
                m0_is_mem        <= x0_is_mem;
                m0_mem_addr      <= x0_eff_addr;
                m0_exc           <= x0_exc;

                m1_valid         <= x1_valid && !x0_exc.valid;
                m1_ctrl          <= x1_ctrl;
                m1_alu_res       <= (x1_ctrl.wb_sel == WB_PC) ? x1_ret_addr : x1_alu_res;
            end

            // M -> W
            w0_valid <= m0_retire && m0_ctrl.rd_wen && (m0_ctrl.rd != 5'd0);
            w0_rd    <= m0_ctrl.rd;
            case (m0_ctrl.wb_sel)
                WB_ALU, WB_PC:  w0_data <= m0_alu_res;
                WB_MEM, WB_AMO: w0_data <= m_dcache_rdata;
                WB_MDU:         w0_data <= m_mdu_res;
                WB_FPU:         w0_data <= m_fpu_ires;
                WB_CSR:         w0_data <= m_csr_rdata;
                default:        w0_data <= m0_alu_res;
            endcase

            w1_valid <= m1_retire && m1_ctrl.rd_wen && (m1_ctrl.rd != 5'd0);
            w1_rd    <= m1_ctrl.rd;
            w1_data  <= m1_alu_res;

            fw_valid <= m0_retire && m0_ctrl.frd_wen;
            fw_rd    <= m0_ctrl.rd;
            fw_data  <= (m0_ctrl.wb_sel == WB_FMEM) ? m0_dcache_fresult : m_fpu_fres;
        end
    end

    assign wb0_wen  = w0_valid;
    assign wb0_rd   = w0_rd;
    assign wb0_data = w0_data;
    assign wb1_wen  = w1_valid;
    assign wb1_rd   = w1_rd;
    assign wb1_data = w1_data;
    assign fwb_wen  = fw_valid;
    assign fwb_rd   = fw_rd;
    assign fwb_data = fw_data;
endmodule
`endif
