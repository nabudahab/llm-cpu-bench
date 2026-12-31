`include "vortex_pkg.vh"
`include "vortex_o_pkg.vh"

// Vortex-O 2-wide Decoupled Frontend (IF1 -> IF2 -> ID -> 4-entry Rename FIFO):
//   - IF1: 2-slot 128-bit fetch buffer extracts up to 2 16b/32b instructions/cycle
//          and pre-decodes control-flow attributes & direct targets into if2_r (no BPU).
//   - IF2: 2-wide vortex_o_bpu (TAGE-lite + 128-entry 2-way BTB + 8-entry RAS)
//          runs purely from if2_r FFs -> id_slot_r + registered pred_redir_r.
//   - ID : 2x vortex_c_decode + 2x vortex_decode -> 4-entry circular Rename FIFO
//          iq_buf[4], completely decoupling backend rn_consume_cnt from IF1/IF2/BPU!
module vortex_o_frontend #(
    parameter logic [31:0] RESET_PC = 32'h0000_0000
) (
    input  logic        clk,
    input  logic        n_rst,

    // Control from backend
    input  logic        halted,
    input  logic        wfi_sleep,
    input  logic        ic_inv_all,
    input  logic        backend_redirect,
    input  logic [31:0] backend_redirect_pc,
    input  logic        flush_all,

    // CSR decode context
    input  logic [1:0]  mstatus_fs,
    input  logic [2:0]  frm_out,

    // BPU EX resolution update & recovery
    input  logic                        bpu_upd_valid,
    input  logic                        bpu_upd_is_cond,
    input  logic                        bpu_upd_is_jalr,
    input  logic [31:0]                 bpu_upd_pc,
    input  logic                        bpu_upd_taken,
    input  logic [31:0]                 bpu_upd_target,
    input  logic [vortex_o_pkg::GHR_W-1:0] bpu_upd_ghr,
    input  logic [1:0]                  bpu_upd_provider,
    input  logic                        bpu_upd_alt_pred,
    input  logic                        bpu_upd_mispredict,
    input  logic [3:0]                  bpu_recover_ras_tos,

    // I-cache interface
    output logic        ic_req_valid,
    output logic [31:0] ic_req_pc,
    output logic        ic_stall,
    output logic        ic_flush,
    input  logic        ic_req_ready,
    input  logic        ic_resp_valid,
    input  logic [31:0] ic_resp_pc,
    input  logic [127:0] ic_resp_data,
    input  logic [3:0]  ic_resp_halfwords,
    input  logic        ic_resp_err,

    // Output to Rename stage (pure FFs from registered 2-slot Rename head!)
    output vortex_o_pkg::fetch_slot_t rn_slot [2],
    output vortex_pkg::uop_t          rn_uop [2],
    output vortex_o_pkg::rn_cls_t     rn_cls [2],
    input  logic [1:0]                rn_consume_cnt // 0, 1, or 2
);
    import vortex_pkg::*;
    import vortex_o_pkg::*;

    // ---- Pre-decode helper for 16b/32b control-flow (runs in IF1 before BPU!) ----
    function automatic void predecode_cf(
        input  logic [31:0] pc,
        input  logic [31:0] next_pc,
        input  logic [31:0] raw,
        input  logic        is_comp,
        output logic        is_cond,
        output logic        is_jal,
        output logic        is_jalr,
        output logic        is_call,
        output logic        is_ret,
        output logic [31:0] direct_tgt
    );
        logic [15:0] h;
        logic [4:0]  rd;
        logic [4:0]  rs1;
        logic [31:0] imm_b;
        logic [31:0] imm_j;

        h          = raw[15:0];
        is_cond    = 1'b0;
        is_jal     = 1'b0;
        is_jalr    = 1'b0;
        is_call    = 1'b0;
        is_ret     = 1'b0;
        direct_tgt = next_pc;

        if (is_comp) begin
            case (h[1:0])
                2'b01: begin
                    case (h[15:13])
                        3'b001: begin
                            is_jal     = 1'b1;
                            is_call    = 1'b1;
                            imm_j      = {{21{h[12]}}, h[8], h[10:9], h[6], h[7], h[2], h[11], h[5:3], 1'b0};
                            direct_tgt = pc + imm_j;
                        end
                        3'b101: begin
                            is_jal     = 1'b1;
                            imm_j      = {{21{h[12]}}, h[8], h[10:9], h[6], h[7], h[2], h[11], h[5:3], 1'b0};
                            direct_tgt = pc + imm_j;
                        end
                        3'b110, 3'b111: begin
                            is_cond    = 1'b1;
                            imm_b      = {{24{h[12]}}, h[6:5], h[2], h[11:10], h[4:3], 1'b0};
                            direct_tgt = pc + imm_b;
                        end
                        default: begin end
                    endcase
                end
                2'b10: begin
                    if ((h[15:13] == 3'b100) && (h[6:2] == 5'd0) && (h[11:7] != 5'd0)) begin
                        is_jalr = 1'b1;
                        is_call = h[12];
                        is_ret  = !h[12] && ((h[11:7] == 5'd1) || (h[11:7] == 5'd5));
                    end
                end
                default: begin end
            endcase
        end
        else begin
            rd  = raw[11:7];
            rs1 = raw[19:15];
            case (raw[6:0])
                7'b1100011: begin
                    is_cond    = 1'b1;
                    imm_b      = {{19{raw[31]}}, raw[31], raw[7], raw[30:25], raw[11:8], 1'b0};
                    direct_tgt = pc + imm_b;
                end
                7'b1101111: begin
                    is_jal     = 1'b1;
                    is_call    = (rd == 5'd1) || (rd == 5'd5);
                    imm_j      = {{11{raw[31]}}, raw[31], raw[19:12], raw[20], raw[30:21], 1'b0};
                    direct_tgt = pc + imm_j;
                end
                7'b1100111: begin
                    is_jalr = 1'b1;
                    is_call = (rd == 5'd1) || (rd == 5'd5);
                    is_ret  = (rd == 5'd0) && ((rs1 == 5'd1) || (rs1 == 5'd5)) && (raw[31:20] == 12'd0);
                end
                default: begin end
            endcase
        end
    endfunction

    // ---- 2-Slot 128-bit Fetch Buffer ----
    logic         fb0_valid_r;
    logic [31:0]  fb0_pc_r;
    logic [127:0] fb0_data_r;
    logic [3:0]   fb0_hw_r;
    logic         fb0_err_r;

    logic         fb1_valid_r;
    logic [31:0]  fb1_pc_r;
    logic [127:0] fb1_data_r;
    logic [3:0]   fb1_hw_r;
    logic         fb1_err_r;

    logic [31:0]  fetch_pc_r;
    logic         ic_inflight_r;
    logic         pred_redir_r;
    logic [31:0]  pred_redir_pc_r;

    // ---- IF1->IF2 Pipeline Register (isolates fb0/fb1 shifting from TAGE/BTB/RAS!) ----
    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic [31:0] next_pc;
        logic [31:0] raw_inst;
        logic        is_comp;
        logic [2:0]  inst_len;
        logic        err;
        logic [31:0] err_addr;
        logic        is_cond;
        logic        is_jal;
        logic        is_jalr;
        logic        is_call;
        logic        is_ret;
        logic [31:0] dtgt;
    } if2_slot_t;

    if2_slot_t        if2_r [2];
    fetch_slot_t      id_slot_r [2];
    logic [31:0]      id_exp_inst_r [2];
    logic [1:0]       id_c_ill_r;

    // ---- 4-Entry Taken-Target Decoded-Block Cache (eliminates 2 cycles on loop/branch redirects!) ----
    localparam int TBUF_N = 4;
    localparam int TBUF_W = 2;

    typedef struct packed {
        logic         valid;
        logic [31:0]  pc;
        if2_slot_t    slot0;
        if2_slot_t    slot1;
        logic         rem_valid;
        logic [31:0]  rem_pc;
        logic [127:0] rem_data;
        logic [3:0]   rem_hw;
        logic [31:0]  next_fetch_pc;
    } tbuf_entry_t;

    tbuf_entry_t      tbuf [TBUF_N];
    logic [TBUF_W-1:0] tbuf_wr_ptr_r;
    logic [1:0]       redir_track_r;   // 0=idle, 1=wait ic_resp, 2=capture IF1 bundle
    logic [31:0]      redir_next_pc_r;

    // ---- 4-Entry Circular ID->Rename FIFO + Registered 2-Slot Rename Head (6 total slots!) ----
    fetch_slot_t      iq_slot [4];
    uop_t             iq_uop  [4];
    rn_cls_t          iq_cls  [4];
    fetch_slot_t      rn_slot_r [2];
    uop_t             rn_uop_r  [2];
    rn_cls_t          rn_cls_r  [2];
    logic [2:0]       iq_head_r;
    logic [2:0]       iq_tail_r;
    logic [2:0]       iq_cnt;
    logic [2:0]       iq_free_cnt;
    logic             id_can_accept_r;

    assign iq_cnt      = iq_tail_r - iq_head_r;
    assign iq_free_cnt = 3'd4 - iq_cnt;

    logic             id_can_accept;
    logic             if2_can_accept;
    assign id_can_accept  = id_can_accept_r;
    assign if2_can_accept = id_can_accept_r;

    // Precomputed PC increments for fb0_pc_r (avoids chaining 32-bit add after tot_hw decode!)
    logic [31:0] fb0_pc_p2, fb0_pc_p4, fb0_pc_p6, fb0_pc_p8;
    assign fb0_pc_p2 = fb0_pc_r + 32'd2;
    assign fb0_pc_p4 = fb0_pc_r + 32'd4;
    assign fb0_pc_p6 = fb0_pc_r + 32'd6;
    assign fb0_pc_p8 = fb0_pc_r + 32'd8;

    // ---- STAGE IF1: Extract up to 2 instructions from fb0 (+ fb1 on straddle) + Pre-decode ----
    logic [1:0]   if1_valid;
    logic [31:0]  if1_pc [2];
    logic [31:0]  if1_next_pc [2];
    logic [31:0]  if1_raw [2];
    logic [1:0]   if1_comp;
    logic [2:0]   if1_len [2];
    logic [1:0]   if1_err;
    logic [31:0]  if1_err_addr [2];
    logic [1:0]   if1_straddle;

    always_comb begin
        logic [15:0]  h0;
        logic [15:0]  h1;
        logic [3:0]   rem_hw;
        logic [127:0] rem_data;
        logic         s0_c;

        h0           = fb0_data_r[15:0];
        s0_c         = (h0[1:0] != 2'b11);
        h1           = 16'd0;
        rem_hw       = 4'd0;
        rem_data     = 128'd0;

        if1_valid    = 2'b00;
        if1_comp     = 2'b00;
        if1_err      = 2'b00;
        if1_straddle = 2'b00;

        // Keep if1_pc ungated by fb0_valid_r to avoid unnecessary gating fanout
        if1_pc[0]       = fb0_pc_r;
        if1_next_pc[0]  = s0_c ? fb0_pc_p2 : fb0_pc_p4;
        if1_raw[0]      = 32'd0;
        if1_len[0]      = 3'd4;
        if1_err_addr[0] = fb0_pc_r;

        if1_pc[1]       = s0_c ? fb0_pc_p2 : fb0_pc_p4;
        if1_next_pc[1]  = fb0_pc_p6;
        if1_raw[1]      = 32'd0;
        if1_len[1]      = 3'd4;
        if1_err_addr[1] = 32'd0;

        // Slot 0
        if (fb0_valid_r && (fb0_hw_r != 4'd0) && !wfi_sleep && !halted) begin
            if (fb0_err_r) begin
                if1_valid[0]    = 1'b1;
                if1_err[0]      = 1'b1;
                if1_err_addr[0] = fb0_pc_r;
            end
            else begin
                if (s0_c) begin
                    if1_valid[0]   = 1'b1;
                    if1_comp[0]    = 1'b1;
                    if1_len[0]     = 3'd2;
                    if1_raw[0]     = {16'd0, h0};
                    if1_next_pc[0] = fb0_pc_p2;
                    rem_hw         = fb0_hw_r - 4'd1;
                    rem_data       = {16'd0, fb0_data_r[127:16]};
                end
                else if (fb0_hw_r >= 4'd2) begin
                    if1_valid[0]   = 1'b1;
                    if1_comp[0]    = 1'b0;
                    if1_len[0]     = 3'd4;
                    if1_raw[0]     = fb0_data_r[31:0];
                    if1_next_pc[0] = fb0_pc_p4;
                    rem_hw         = fb0_hw_r - 4'd2;
                    rem_data       = {32'd0, fb0_data_r[127:32]};
                end
                else if (fb1_valid_r && (fb1_hw_r != 4'd0)) begin
                    if1_valid[0]    = 1'b1;
                    if1_comp[0]     = 1'b0;
                    if1_len[0]      = 3'd4;
                    if1_next_pc[0]  = fb0_pc_p4;
                    if1_straddle[0] = 1'b1;
                    if (fb1_err_r) begin
                        if1_err[0]      = 1'b1;
                        if1_err_addr[0] = fb1_pc_r;
                    end
                    else begin
                        if1_raw[0] = {fb1_data_r[15:0], h0};
                    end
                end
            end
        end

        // Slot 1 (from remaining fb0 bytes, or straddling fb0->fb1)
        if (if1_valid[0] && !if1_err[0] && !if1_straddle[0] && (rem_hw != 4'd0)) begin
            h1 = rem_data[15:0];
            if (h1[1:0] != 2'b11) begin
                if1_valid[1]   = 1'b1;
                if1_comp[1]    = 1'b1;
                if1_len[1]     = 3'd2;
                if1_raw[1]     = {16'd0, h1};
                if1_next_pc[1] = s0_c ? fb0_pc_p4 : fb0_pc_p6;
            end
            else if (rem_hw >= 4'd2) begin
                if1_valid[1]   = 1'b1;
                if1_comp[1]    = 1'b0;
                if1_len[1]     = 3'd4;
                if1_raw[1]     = rem_data[31:0];
                if1_next_pc[1] = s0_c ? fb0_pc_p6 : fb0_pc_p8;
            end
            else if (fb1_valid_r && (fb1_hw_r != 4'd0) && !fb1_err_r) begin
                if1_valid[1]    = 1'b1;
                if1_comp[1]     = 1'b0;
                if1_len[1]      = 3'd4;
                if1_straddle[1] = 1'b1;
                if1_raw[1]      = {fb1_data_r[15:0], h1};
                if1_next_pc[1]  = s0_c ? fb0_pc_p6 : fb0_pc_p8;
            end
        end
    end

    logic [1:0]  if1_is_cond, if1_is_jal, if1_is_jalr, if1_is_call, if1_is_ret;
    logic [31:0] if1_dtgt [2];

    always_comb begin
        for (int k = 0; k < 2; k++) begin
            predecode_cf(if1_pc[k], if1_next_pc[k], if1_raw[k], if1_comp[k],
                         if1_is_cond[k], if1_is_jal[k], if1_is_jalr[k],
                         if1_is_call[k], if1_is_ret[k], if1_dtgt[k]);
        end
    end

    logic       if1_emit0;
    logic       if1_emit1;
    logic [1:0] if1_emit;
    assign if1_emit0 = if1_valid[0] && if2_can_accept && !backend_redirect;
    assign if1_emit1 = if1_valid[1] && if1_emit0 && !if1_err[0];
    assign if1_emit  = {if1_emit1, if1_emit0};

    // ---- STAGE IF2: 2-Wide TAGE-lite BPU on pure FFs if2_r[0..1] ----
    logic [1:0]       if2_valid_vec;
    logic [31:0]      if2_pc_vec [2];
    logic [31:0]      if2_next_pc_vec [2];
    logic [1:0]       if2_cond_vec, if2_jal_vec, if2_jalr_vec, if2_call_vec, if2_ret_vec;
    logic [31:0]      if2_dtgt_vec [2];

    for (genvar k = 0; k < 2; k++) begin : g_if2_wires
        assign if2_valid_vec[k]   = if2_r[k].valid;
        assign if2_pc_vec[k]      = if2_r[k].pc;
        assign if2_next_pc_vec[k] = if2_r[k].next_pc;
        assign if2_cond_vec[k]    = if2_r[k].is_cond;
        assign if2_jal_vec[k]     = if2_r[k].is_jal;
        assign if2_jalr_vec[k]    = if2_r[k].is_jalr;
        assign if2_call_vec[k]    = if2_r[k].is_call;
        assign if2_ret_vec[k]     = if2_r[k].is_ret;
        assign if2_dtgt_vec[k]    = if2_r[k].dtgt;
    end

    logic [1:0]       pred_taken;
    logic [31:0]      pred_target [2];
    logic [GHR_W-1:0] pred_ghr [2];
    logic [3:0]       pred_ras_tos [2];
    logic [1:0]       pred_provider [2];
    logic [1:0]       pred_alt;

    logic             if2_emit0;
    logic             if2_emit1;
    logic [1:0]       if2_emit;
    assign if2_emit0 = if2_r[0].valid && id_can_accept && !backend_redirect && !pred_redir_r;
    assign if2_emit1 = if2_r[1].valid && if2_emit0 && !if2_r[0].err && !pred_taken[0];
    assign if2_emit  = {if2_emit1, if2_emit0};

    vortex_o_bpu u_bpu (
        .clk             (clk),
        .n_rst           (n_rst),
        .if_valid        (if2_valid_vec),
        .if_pc           (if2_pc_vec),
        .if_next_pc      (if2_next_pc_vec),
        .if_is_cond      (if2_cond_vec),
        .if_is_jal       (if2_jal_vec),
        .if_is_jalr      (if2_jalr_vec),
        .if_is_call      (if2_call_vec),
        .if_is_ret       (if2_ret_vec),
        .if_dtgt         (if2_dtgt_vec),
        .if_advance      (if2_emit),
        .pred_taken      (pred_taken),
        .pred_target     (pred_target),
        .pred_ghr        (pred_ghr),
        .pred_ras_tos    (pred_ras_tos),
        .pred_provider   (pred_provider),
        .pred_alt        (pred_alt),
        .upd_valid       (bpu_upd_valid),
        .upd_is_cond     (bpu_upd_is_cond),
        .upd_is_jalr     (bpu_upd_is_jalr),
        .upd_pc          (bpu_upd_pc),
        .upd_taken       (bpu_upd_taken),
        .upd_target      (bpu_upd_target),
        .upd_ghr         (bpu_upd_ghr),
        .upd_provider    (bpu_upd_provider),
        .upd_alt_pred    (bpu_upd_alt_pred),
        .upd_mispredict  (bpu_upd_mispredict),
        .recover_ras_tos (bpu_recover_ras_tos),
        .flush_all       (flush_all)
    );

    logic        if2_pred_redirect;
    logic [31:0] if2_pred_redirect_pc;

    assign if2_pred_redirect    = (if2_emit[0] && !if2_r[0].err && pred_taken[0]) ||
                                  (if2_emit[1] && !if2_r[1].err && pred_taken[1]);
    assign if2_pred_redirect_pc = (if2_emit[0] && !if2_r[0].err && pred_taken[0]) ? pred_target[0] : pred_target[1];

    // ---- 4-Entry Taken-Target Cache Lookup (pure FFs -> 0-I$-cycle redirect into IF2 + fb0!) ----
    logic [31:0]       tbuf_lookup_pc;
    logic              tbuf_in_range;
    logic              tbuf_hit;
    logic [TBUF_W-1:0] tbuf_idx;
    logic              tbuf_use_pred;
    logic              tbuf_use_bck;
    logic              tbuf_use_any;

    assign tbuf_lookup_pc = backend_redirect ? backend_redirect_pc : pred_redir_pc_r;
    assign tbuf_in_range  = (tbuf_lookup_pc[30:18] == 13'd0);

    always_comb begin
        tbuf_hit = 1'b0;
        tbuf_idx = '0;
        for (int i = 0; i < TBUF_N; i++) begin
            if (!tbuf_hit && tbuf[i].valid && tbuf_in_range &&
                ({tbuf[i].pc[31], tbuf[i].pc[17:1]} == {tbuf_lookup_pc[31], tbuf_lookup_pc[17:1]})) begin
                tbuf_hit = 1'b1;
                tbuf_idx = TBUF_W'(i);
            end
        end
    end

    assign tbuf_use_bck  = backend_redirect && !flush_all && !ic_inv_all && !halted && !wfi_sleep && tbuf_hit;
    assign tbuf_use_pred = pred_redir_r && !backend_redirect && !ic_inv_all && !halted && !wfi_sleep &&
                           if2_can_accept && tbuf_hit;
    assign tbuf_use_any  = tbuf_use_bck || tbuf_use_pred;

    // ---- I-Cache Request Driver (1-cycle registered pred_redir_r and severed tbuf_use_any
    // isolate TAGE/BTB/RAS and target-buffer hit completely from I-cache BRAM address pins!) ----
    logic fb_has_room;
    assign fb_has_room  = !fb0_valid_r || !fb1_valid_r;
    assign ic_flush     = backend_redirect || pred_redir_r;
    assign ic_stall     = 1'b0;
    assign ic_req_valid = !halted && !wfi_sleep && !ic_inv_all &&
                          (ic_flush ? !tbuf_use_any : (fb_has_room && !ic_inflight_r));
    assign ic_req_pc    = backend_redirect ? backend_redirect_pc :
                          (pred_redir_r    ? pred_redir_pc_r : fetch_pc_r);

    // ---- Fetch Buffer & IF1->IF2 Sequential State Machine ----
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fb0_valid_r     <= 1'b0;
            fb0_pc_r        <= RESET_PC;
            fb0_data_r      <= '0;
            fb0_hw_r        <= 4'd0;
            fb0_err_r       <= 1'b0;
            fb1_valid_r     <= 1'b0;
            fb1_pc_r        <= RESET_PC;
            fb1_data_r      <= '0;
            fb1_hw_r        <= 4'd0;
            fb1_err_r       <= 1'b0;
            fetch_pc_r      <= RESET_PC;
            ic_inflight_r   <= 1'b0;
            pred_redir_r    <= 1'b0;
            pred_redir_pc_r <= RESET_PC;
            if2_r[0]        <= '0;
            if2_r[1]        <= '0;
            for (int i = 0; i < TBUF_N; i++) begin
                tbuf[i] <= '0;
            end
            tbuf_wr_ptr_r   <= '0;
            redir_track_r   <= 2'd0;
            redir_next_pc_r <= RESET_PC;
        end
        else begin
            logic         n_fb0_v, n_fb1_v;
            logic [31:0]  n_fb0_pc, n_fb1_pc;
            logic [127:0] n_fb0_d, n_fb1_d;
            logic [3:0]   n_fb0_hw, n_fb1_hw;
            logic         n_fb0_err, n_fb1_err;
            logic [3:0]   tot_hw;
            logic         cap_rem_v;
            logic [31:0]  cap_rem_pc;
            logic [127:0] cap_rem_d;
            logic [3:0]   cap_rem_hw;

            // Registered BPU predicted-taken redirect
            if (backend_redirect) begin
                pred_redir_r <= 1'b0;
            end
            else begin
                pred_redir_r    <= if2_pred_redirect;
                pred_redir_pc_r <= if2_pred_redirect_pc;
            end

            // IF1 -> IF2 data path (pure-FF if2_can_accept = id_can_accept_r!)
            if (if2_can_accept) begin
                for (int k = 0; k < 2; k++) begin
                    if2_r[k].pc       <= if1_pc[k];
                    if2_r[k].next_pc  <= if1_next_pc[k];
                    if2_r[k].raw_inst <= if1_raw[k];
                    if2_r[k].is_comp  <= if1_comp[k];
                    if2_r[k].inst_len <= if1_len[k];
                    if2_r[k].err      <= if1_err[k];
                    if2_r[k].err_addr <= if1_err_addr[k];
                    if2_r[k].is_cond  <= if1_is_cond[k];
                    if2_r[k].is_jal   <= if1_is_jal[k];
                    if2_r[k].is_jalr  <= if1_is_jalr[k];
                    if2_r[k].is_call  <= if1_is_call[k];
                    if2_r[k].is_ret   <= if1_is_ret[k];
                    if2_r[k].dtgt     <= if1_dtgt[k];
                end
            end

            n_fb0_v    = fb0_valid_r;
            n_fb0_pc   = fb0_pc_r;
            n_fb0_d    = fb0_data_r;
            n_fb0_hw   = fb0_hw_r;
            n_fb0_err  = fb0_err_r;
            n_fb1_v    = fb1_valid_r;
            n_fb1_pc   = fb1_pc_r;
            n_fb1_d    = fb1_data_r;
            n_fb1_hw   = fb1_hw_r;
            n_fb1_err  = fb1_err_r;
            tot_hw     = 4'd0;
            cap_rem_v  = 1'b0;
            cap_rem_pc = fb0_pc_r;
            cap_rem_d  = 128'd0;
            cap_rem_hw = 4'd0;

            if (if1_emit[0]) begin
                if (if1_err[0]) begin
                    n_fb0_v = 1'b0;
                    n_fb1_v = 1'b0;
                end
                else if (if1_straddle[0] || (if1_emit[1] && if1_straddle[1])) begin
                    if (n_fb1_hw > 4'd1) begin
                        n_fb0_v   = 1'b1;
                        n_fb0_pc  = n_fb1_pc + 32'd2;
                        n_fb0_d   = {16'd0, n_fb1_d[127:16]};
                        n_fb0_hw  = n_fb1_hw - 4'd1;
                        n_fb0_err = n_fb1_err;
                    end
                    else begin
                        n_fb0_v = 1'b0;
                    end
                    n_fb1_v = 1'b0;
                end
                else begin
                    tot_hw = (if1_comp[0] ? 4'd1 : 4'd2) +
                             (if1_emit[1] ? (if1_comp[1] ? 4'd1 : 4'd2) : 4'd0);
                    if (n_fb0_hw > tot_hw) begin
                        case (tot_hw[2:0])
                            3'd1: begin n_fb0_pc = fb0_pc_p2; n_fb0_d = {16'd0, n_fb0_d[127:16]}; end
                            3'd2: begin n_fb0_pc = fb0_pc_p4; n_fb0_d = {32'd0, n_fb0_d[127:32]}; end
                            3'd3: begin n_fb0_pc = fb0_pc_p6; n_fb0_d = {48'd0, n_fb0_d[127:48]}; end
                            3'd4: begin n_fb0_pc = fb0_pc_p8; n_fb0_d = {64'd0, n_fb0_d[127:64]}; end
                            default: begin end
                        endcase
                        n_fb0_hw   = n_fb0_hw - tot_hw;
                        cap_rem_v  = 1'b1;
                        cap_rem_pc = n_fb0_pc;
                        cap_rem_d  = n_fb0_d;
                        cap_rem_hw = n_fb0_hw;
                    end
                    else if (n_fb1_v) begin
                        n_fb0_v   = 1'b1;
                        n_fb0_pc  = n_fb1_pc;
                        n_fb0_d   = n_fb1_d;
                        n_fb0_hw  = n_fb1_hw;
                        n_fb0_err = n_fb1_err;
                        n_fb1_v   = 1'b0;
                    end
                    else begin
                        n_fb0_v = 1'b0;
                    end
                end
            end

            if (ic_resp_valid) begin
                if (!n_fb0_v) begin
                    n_fb0_v   = 1'b1;
                    n_fb0_pc  = ic_resp_pc;
                    n_fb0_d   = ic_resp_data;
                    n_fb0_hw  = ic_resp_halfwords;
                    n_fb0_err = ic_resp_err;
                end
                else if (!n_fb1_v) begin
                    n_fb1_v   = 1'b1;
                    n_fb1_pc  = ic_resp_pc;
                    n_fb1_d   = ic_resp_data;
                    n_fb1_hw  = ic_resp_halfwords;
                    n_fb1_err = ic_resp_err;
                end
            end

            // Data/PC/HW registers update with 0-bubble refill & pure-FF flush isolation
            fb0_pc_r   <= n_fb0_pc;
            fb0_data_r <= n_fb0_d;
            fb0_hw_r   <= n_fb0_hw;
            fb0_err_r  <= n_fb0_err;
            fb1_pc_r   <= n_fb1_pc;
            fb1_data_r <= n_fb1_d;
            fb1_hw_r   <= n_fb1_hw;
            fb1_err_r  <= n_fb1_err;

            // Taken-Target Cache invalidation & redirect-miss capture
            if (ic_inv_all) begin
                for (int i = 0; i < TBUF_N; i++) begin
                    tbuf[i].valid <= 1'b0;
                end
                redir_track_r <= 2'd0;
            end
            else if (backend_redirect || pred_redir_r) begin
                redir_track_r <= (tbuf_use_any || flush_all) ? 2'd0 : 2'd1;
            end
            else if ((redir_track_r == 2'd1) && ic_resp_valid) begin
                if (!ic_resp_err && (ic_resp_halfwords >= 4'd2)) begin
                    redir_next_pc_r <= ic_resp_pc + {27'd0, ic_resp_halfwords, 1'b0};
                    redir_track_r   <= 2'd2;
                end
                else begin
                    redir_track_r <= 2'd0;
                end
            end
            else if ((redir_track_r == 2'd2) && if1_emit[0]) begin
                redir_track_r <= 2'd0;
                if (!if1_err[0] && !if1_straddle[0] && !(if1_emit[1] && if1_straddle[1]) &&
                    (fb0_pc_r[30:18] == 13'd0)) begin
                    logic              dup_hit;
                    logic [TBUF_W-1:0] wr_i;
                    dup_hit = 1'b0;
                    wr_i    = tbuf_wr_ptr_r;
                    for (int i = 0; i < TBUF_N; i++) begin
                        if (tbuf[i].valid && (tbuf[i].pc == fb0_pc_r)) begin
                            dup_hit = 1'b1;
                            wr_i    = TBUF_W'(i);
                        end
                    end
                    tbuf[wr_i].valid         <= 1'b1;
                    tbuf[wr_i].pc            <= fb0_pc_r;
                    tbuf[wr_i].slot0.valid    <= 1'b1;
                    tbuf[wr_i].slot0.pc       <= if1_pc[0];
                    tbuf[wr_i].slot0.next_pc  <= if1_next_pc[0];
                    tbuf[wr_i].slot0.raw_inst <= if1_raw[0];
                    tbuf[wr_i].slot0.is_comp  <= if1_comp[0];
                    tbuf[wr_i].slot0.inst_len <= if1_len[0];
                    tbuf[wr_i].slot0.err      <= 1'b0;
                    tbuf[wr_i].slot0.err_addr <= if1_err_addr[0];
                    tbuf[wr_i].slot0.is_cond  <= if1_is_cond[0];
                    tbuf[wr_i].slot0.is_jal   <= if1_is_jal[0];
                    tbuf[wr_i].slot0.is_jalr  <= if1_is_jalr[0];
                    tbuf[wr_i].slot0.is_call  <= if1_is_call[0];
                    tbuf[wr_i].slot0.is_ret   <= if1_is_ret[0];
                    tbuf[wr_i].slot0.dtgt     <= if1_dtgt[0];
                    tbuf[wr_i].slot1.valid    <= if1_emit[1];
                    tbuf[wr_i].slot1.pc       <= if1_pc[1];
                    tbuf[wr_i].slot1.next_pc  <= if1_next_pc[1];
                    tbuf[wr_i].slot1.raw_inst <= if1_raw[1];
                    tbuf[wr_i].slot1.is_comp  <= if1_comp[1];
                    tbuf[wr_i].slot1.inst_len <= if1_len[1];
                    tbuf[wr_i].slot1.err      <= 1'b0;
                    tbuf[wr_i].slot1.err_addr <= if1_err_addr[1];
                    tbuf[wr_i].slot1.is_cond  <= if1_is_cond[1];
                    tbuf[wr_i].slot1.is_jal   <= if1_is_jal[1];
                    tbuf[wr_i].slot1.is_jalr  <= if1_is_jalr[1];
                    tbuf[wr_i].slot1.is_call  <= if1_is_call[1];
                    tbuf[wr_i].slot1.is_ret   <= if1_is_ret[1];
                    tbuf[wr_i].slot1.dtgt     <= if1_dtgt[1];
                    tbuf[wr_i].rem_valid     <= cap_rem_v;
                    tbuf[wr_i].rem_pc        <= cap_rem_pc;
                    tbuf[wr_i].rem_data      <= cap_rem_d;
                    tbuf[wr_i].rem_hw        <= cap_rem_hw;
                    tbuf[wr_i].next_fetch_pc <= redir_next_pc_r;
                    if (!dup_hit) begin
                        tbuf_wr_ptr_r <= tbuf_wr_ptr_r + TBUF_W'(1);
                    end
                end
            end

            if (tbuf_use_any) begin
                // 0-I$-cycle Target-Block Hit: immediately inject IF2 + remainder into fb0!
                if2_r[0]      <= tbuf[tbuf_idx].slot0;
                if2_r[1]      <= tbuf[tbuf_idx].slot1;
                fb0_valid_r   <= tbuf[tbuf_idx].rem_valid;
                fb0_pc_r      <= tbuf[tbuf_idx].rem_pc;
                fb0_data_r    <= tbuf[tbuf_idx].rem_data;
                fb0_hw_r      <= tbuf[tbuf_idx].rem_hw;
                fb0_err_r     <= 1'b0;
                fb1_valid_r   <= 1'b0;
                fetch_pc_r    <= tbuf[tbuf_idx].next_fetch_pc;
                ic_inflight_r <= 1'b0;
            end
            else if (backend_redirect) begin
                fb0_valid_r    <= 1'b0;
                fb1_valid_r    <= 1'b0;
                if2_r[0].valid <= 1'b0;
                if2_r[1].valid <= 1'b0;
                fetch_pc_r     <= backend_redirect_pc;
                ic_inflight_r  <= ic_req_valid && ic_req_ready;
            end
            else if (pred_redir_r) begin
                fb0_valid_r    <= 1'b0;
                fb1_valid_r    <= 1'b0;
                if2_r[0].valid <= 1'b0;
                if2_r[1].valid <= 1'b0;
                fetch_pc_r     <= pred_redir_pc_r;
                ic_inflight_r  <= ic_req_valid && ic_req_ready;
            end
            else begin
                fb0_valid_r <= n_fb0_v;
                fb1_valid_r <= n_fb1_v;
                if (if2_can_accept) begin
                    if2_r[0].valid <= if1_emit[0];
                    if2_r[1].valid <= if1_emit[1];
                end
                if (ic_resp_valid) begin
                    ic_inflight_r <= 1'b0;
                    fetch_pc_r    <= ic_resp_pc + {27'd0, ic_resp_halfwords, 1'b0};
                end
                else if (ic_req_valid && ic_req_ready) begin
                    ic_inflight_r <= 1'b1;
                end
            end
        end
    end

    // ---- STAGE IF2 (parallel with BPU): Pre-expand 16-bit C/Zcb instructions ----
    logic [31:0] if2_exp_inst [2];
    logic [1:0]  if2_c_ill;

    for (genvar k = 0; k < 2; k++) begin : g_cdec
        vortex_c_decode u_cdec (
            .inst16  (if2_r[k].raw_inst[15:0]),
            .inst32  (if2_exp_inst[k]),
            .illegal (if2_c_ill[k])
        );
    end

    // ---- STAGE ID: 2-Wide Decode + Pre-Classify -> 4-Entry FIFO + Registered Rename Head ----
    uop_t    dec_uop [2];
    rn_cls_t dec_cls [2];

    for (genvar k = 0; k < 2; k++) begin : g_dec
        vortex_decode u_dec (
            .inst          (id_exp_inst_r[k]),
            .is_compressed (id_slot_r[k].is_comp),
            .c_illegal     (id_c_ill_r[k]),
            .mstatus_fs    (mstatus_fs),
            .frm           (frm_out),
            .uop           (dec_uop[k])
        );

        always_comb begin
            dec_cls[k].is_serial  = id_slot_r[k].fetch_err || dec_uop[k].illegal ||
                                    (dec_uop[k].unit inside {EU_CSR, EU_SYS});
            dec_cls[k].is_p0_only = !dec_cls[k].is_serial && (dec_uop[k].unit == EU_BR);
            dec_cls[k].is_p1_only = !dec_cls[k].is_serial && (dec_uop[k].unit inside {EU_MUL, EU_DIV, EU_CLMUL});
            dec_cls[k].is_alu     = !dec_cls[k].is_serial && (dec_uop[k].unit == EU_ALU);
            dec_cls[k].is_fiq     = !dec_cls[k].is_serial &&
                                    (dec_uop[k].unit inside {EU_FPU_MISC, EU_FPU_CVT, EU_FPU_FMA32, EU_FPU_FMA64, EU_FPU_DIVSQRT});
            dec_cls[k].is_lq      = !dec_cls[k].is_serial && (dec_uop[k].unit == EU_LSU) &&
                                    (dec_uop[k].lsu_op inside {LSU_LOAD, LSU_LR, LSU_AMO});
            dec_cls[k].is_sq      = !dec_cls[k].is_serial && (dec_uop[k].unit == EU_LSU) &&
                                    (dec_uop[k].lsu_op inside {LSU_STORE, LSU_SC});
            dec_cls[k].need_ckpt  = !dec_cls[k].is_serial && (dec_uop[k].unit == EU_BR);
            dec_cls[k].alloc_int  = !id_slot_r[k].fetch_err && !dec_uop[k].illegal &&
                                    dec_uop[k].rd_wr && !dec_uop[k].rd_fp && (dec_uop[k].rd != 5'd0);
            dec_cls[k].alloc_fp   = !id_slot_r[k].fetch_err && !dec_uop[k].illegal &&
                                    dec_uop[k].rd_wr && dec_uop[k].rd_fp;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            id_slot_r[0]     <= '0;
            id_slot_r[1]     <= '0;
            id_exp_inst_r[0] <= 32'd0;
            id_exp_inst_r[1] <= 32'd0;
            id_c_ill_r       <= 2'b00;
            rn_slot_r[0]     <= '0;
            rn_slot_r[1]    <= '0;
            rn_uop_r[0]     <= '0;
            rn_uop_r[1]     <= '0;
            rn_cls_r[0]     <= '0;
            rn_cls_r[1]     <= '0;
            for (int i = 0; i < 4; i++) begin
                iq_slot[i] <= '0;
                iq_uop[i]  <= '0;
                iq_cls[i]  <= '0;
            end
            iq_head_r       <= 3'd0;
            iq_tail_r       <= 3'd0;
            id_can_accept_r <= 1'b1;
        end
        else if (backend_redirect) begin
            id_slot_r[0].valid <= 1'b0;
            id_slot_r[1].valid <= 1'b0;
            rn_slot_r[0].valid <= 1'b0;
            rn_slot_r[1].valid <= 1'b0;
            iq_head_r          <= 3'd0;
            iq_tail_r          <= 3'd0;
            id_can_accept_r    <= 1'b1;
        end
        else begin
            logic [2:0] n_head;
            logic [2:0] n_tail;
            logic [1:0] rn_v_cnt;
            logic [1:0] rem_cnt;
            logic [1:0] h0;
            logic [1:0] h1;
            logic       bypass_to_rn;

            n_head       = iq_head_r;
            n_tail       = iq_tail_r;
            h0           = iq_head_r[1:0];
            h1           = iq_head_r[1:0] + 2'd1;
            rn_v_cnt     = {1'b0, rn_slot_r[0].valid} + {1'b0, rn_slot_r[1].valid};
            rem_cnt      = rn_v_cnt - rn_consume_cnt;
            bypass_to_rn = (iq_cnt == 3'd0) && (rem_cnt == 2'd0) && id_can_accept_r && id_slot_r[0].valid;

            // Registered FIFO free-space flag (guarantees >= 2 free slots next cycle, 0 stalls when empty!)
            id_can_accept_r <= (iq_free_cnt >= 3'd2) &&
                               !(id_can_accept_r && (iq_free_cnt < 3'd4) && id_slot_r[0].valid);

            // IF2 -> ID
            if (id_can_accept_r) begin
                for (int k = 0; k < 2; k++) begin
                    id_slot_r[k].valid          <= if2_emit[k];
                    id_slot_r[k].pc             <= if2_r[k].pc;
                    id_slot_r[k].raw_inst       <= if2_r[k].raw_inst;
                    id_slot_r[k].is_comp        <= if2_r[k].is_comp;
                    id_slot_r[k].inst_len       <= if2_r[k].inst_len;
                    id_slot_r[k].fetch_err      <= if2_r[k].err;
                    id_slot_r[k].fetch_err_addr <= if2_r[k].err_addr;
                    id_slot_r[k].pred_taken     <= pred_taken[k];
                    id_slot_r[k].pred_target    <= pred_target[k];
                    id_slot_r[k].bpu_ghr        <= pred_ghr[k];
                    id_slot_r[k].bpu_ras_tos    <= pred_ras_tos[k];
                    id_slot_r[k].bpu_provider   <= pred_provider[k];
                    id_slot_r[k].bpu_alt_pred   <= pred_alt[k];
                    id_exp_inst_r[k]            <= if2_r[k].is_comp ? if2_exp_inst[k] : if2_r[k].raw_inst;
                    id_c_ill_r[k]               <= if2_r[k].is_comp && if2_c_ill[k];
                end
            end

            // Push decoded ID bundle into 4-entry circular Rename FIFO independently of bypass_to_rn
            if (id_can_accept_r) begin
                logic [1:0] w0, w1;
                w0 = iq_tail_r[1:0];
                w1 = iq_tail_r[1:0] + 2'd1;
                if (id_slot_r[0].valid) begin
                    iq_slot[w0] <= id_slot_r[0];
                    iq_uop[w0]  <= dec_uop[0];
                    iq_cls[w0]  <= dec_cls[0];
                end
                if (id_slot_r[1].valid) begin
                    iq_slot[w1] <= id_slot_r[1];
                    iq_uop[w1]  <= dec_uop[1];
                    iq_cls[w1]  <= dec_cls[1];
                end
            end

            // Registered 2-Slot Rename Head + 4-Entry FIFO pointer update
            if (bypass_to_rn) begin
                // 0-extra-bubble empty-pipe bypass straight into rn_*_r (preserves mispredict latency!)
                rn_slot_r[0] <= id_slot_r[0];
                rn_uop_r[0]  <= dec_uop[0];
                rn_cls_r[0]  <= dec_cls[0];
                rn_slot_r[1] <= id_slot_r[1];
                rn_uop_r[1]  <= dec_uop[1];
                rn_cls_r[1]  <= dec_cls[1];
            end
            else begin
                // Refill rn_*_r from iq_buf after consuming rn_consume_cnt
                case (rem_cnt)
                    2'd0: begin
                        if (iq_cnt >= 3'd2) begin
                            rn_slot_r[0] <= iq_slot[h0];
                            rn_uop_r[0]  <= iq_uop[h0];
                            rn_cls_r[0]  <= iq_cls[h0];
                            rn_slot_r[1] <= iq_slot[h1];
                            rn_uop_r[1]  <= iq_uop[h1];
                            rn_cls_r[1]  <= iq_cls[h1];
                            n_head        = iq_head_r + 3'd2;
                        end
                        else if (iq_cnt == 3'd1) begin
                            rn_slot_r[0]       <= iq_slot[h0];
                            rn_uop_r[0]        <= iq_uop[h0];
                            rn_cls_r[0]        <= iq_cls[h0];
                            rn_slot_r[1].valid <= 1'b0;
                            n_head              = iq_head_r + 3'd1;
                        end
                        else begin
                            rn_slot_r[0].valid <= 1'b0;
                            rn_slot_r[1].valid <= 1'b0;
                        end
                    end

                    2'd1: begin
                        if (rn_consume_cnt == 2'd1) begin
                            rn_slot_r[0] <= rn_slot_r[1];
                            rn_uop_r[0]  <= rn_uop_r[1];
                            rn_cls_r[0]  <= rn_cls_r[1];
                        end
                        if (iq_cnt >= 3'd1) begin
                            rn_slot_r[1] <= iq_slot[h0];
                            rn_uop_r[1]  <= iq_uop[h0];
                            rn_cls_r[1]  <= iq_cls[h0];
                            n_head        = iq_head_r + 3'd1;
                        end
                        else begin
                            rn_slot_r[1].valid <= 1'b0;
                        end
                    end

                    default: begin
                        // rem_cnt == 2: both rn_slot_r entries remain held
                    end
                endcase

                if (id_can_accept_r) begin
                    if (id_slot_r[0].valid) begin
                        n_tail = n_tail + 3'd1;
                    end
                    if (id_slot_r[1].valid) begin
                        n_tail = n_tail + 3'd1;
                    end
                end
            end

            iq_head_r <= n_head;
            iq_tail_r <= n_tail;
        end
    end

    // Drive Rename stage directly from pure FFs rn_*_r (0 8:1 mux in Rename/Dispatch!)
    assign rn_slot[0] = rn_slot_r[0];
    assign rn_slot[1] = rn_slot_r[1];
    assign rn_uop[0]  = rn_uop_r[0];
    assign rn_uop[1]  = rn_uop_r[1];
    assign rn_cls[0]  = rn_cls_r[0];
    assign rn_cls[1]  = rn_cls_r[1];
endmodule
