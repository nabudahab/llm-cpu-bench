`include "vortex_o_pkg.vh"

// High-accuracy 2-wide TAGE-lite Branch Predictor + 128-entry 2-way BTB +
// 16-entry Checkpointed Return Address Stack (RAS) for Vortex-O (Hart 0).
//
// Components:
//   - Base Bimodal Table: 512 x 2-bit saturating counters
//   - Tagged Table T1   : 256 x (8-bit tag + 3-bit signed ctr), 6-bit GHR fold
//   - Tagged Table T2   : 256 x (8-bit tag + 3-bit signed ctr), 18-bit GHR fold
//   - BTB (indirect JALR): 64 sets x 2 ways (128 entries) PC-tagged
//   - RAS               : 16-entry stack with exact TOS restoration on mispredict
// Supports 2 concurrent IF-stage pre-decoded lookups per cycle (slot 0 and slot 1)
// with exact 1-cycle recovery of GHR and RAS TOS from checkpoint on mispredict!
module vortex_o_bpu (
    input  logic clk,
    input  logic n_rst,

    // 2-wide IF2-stage combinational lookups (pre-decoded in IF1 and registered in if2_r!)
    input  logic [1:0]                 if_valid,
    input  logic [31:0]                if_pc [2],
    input  logic [31:0]                if_next_pc [2],
    input  logic [1:0]                 if_is_cond,
    input  logic [1:0]                 if_is_jal,
    input  logic [1:0]                 if_is_jalr,
    input  logic [1:0]                 if_is_call,
    input  logic [1:0]                 if_is_ret,
    input  logic [31:0]                if_dtgt [2],
    input  logic [1:0]                 if_advance,

    output logic [1:0]                 pred_taken,
    output logic [31:0]                pred_target [2],
    output logic [vortex_o_pkg::GHR_W-1:0] pred_ghr [2],
    output logic [3:0]                 pred_ras_tos [2],
    output logic [1:0]                 pred_provider [2],
    output logic [1:0]                 pred_alt,

    // EX-stage resolution update & 1-cycle mispredict recovery
    input  logic                       upd_valid,
    input  logic                       upd_is_cond,
    input  logic                       upd_is_jalr,
    input  logic [31:0]                upd_pc,
    input  logic                       upd_taken,
    input  logic [31:0]                upd_target,
    input  logic [vortex_o_pkg::GHR_W-1:0] upd_ghr,
    input  logic [1:0]                 upd_provider,
    input  logic                       upd_alt_pred,
    input  logic                       upd_mispredict,
    input  logic [3:0]                 recover_ras_tos,
    input  logic                       flush_all
);
    import vortex_o_pkg::*;

    // ---- TAGE index & tag hash functions ----
    function automatic logic [7:0] t1_idx(input logic [31:0] pc, input logic [GHR_W-1:0] ghr);
        return pc[8:1] ^ {2'b00, ghr[5:0]} ^ {ghr[5:0], 2'b00};
    endfunction

    function automatic logic [7:0] t1_tag(input logic [31:0] pc, input logic [GHR_W-1:0] ghr);
        return pc[16:9] ^ {ghr[5:0], ghr[1:0]} ^ pc[8:1];
    endfunction

    function automatic logic [7:0] t2_idx(input logic [31:0] pc, input logic [GHR_W-1:0] ghr);
        return pc[8:1] ^ ghr[7:0] ^ ghr[15:8] ^ {6'd0, ghr[17:16]};
    endfunction

    function automatic logic [7:0] t2_tag(input logic [31:0] pc, input logic [GHR_W-1:0] ghr);
        return pc[16:9] ^ ghr[11:4] ^ {ghr[17:12], ghr[3:2]};
    endfunction

    // ---- Predictor Tables (Distributed LUTRAM for compact Artix-7 mapping!) ----
    // Base bimodal: 512 x 2-bit
    (* ram_style = "distributed" *)
    logic [1:0]        base_pht [512];

    // TAGE T1 & T2: 256 x (valid 1b in FFs, tag 8b + ctr 3b + useful 1b in LUTRAM!)
    logic [255:0]      t1_v;
    (* ram_style = "distributed" *)
    logic [7:0]        t1_tags [256];
    (* ram_style = "distributed" *)
    logic [2:0]        t1_ctr [256];
    (* ram_style = "distributed" *)
    logic              t1_u [256];

    logic [255:0]      t2_v;
    (* ram_style = "distributed" *)
    logic [7:0]        t2_tags [256];
    (* ram_style = "distributed" *)
    logic [2:0]        t2_ctr [256];
    (* ram_style = "distributed" *)
    logic              t2_u [256];

`ifndef SYNTHESIS
    initial begin
        for (int i = 0; i < 512; i++) begin
            base_pht[i] = 2'b01;
        end
        for (int i = 0; i < 256; i++) begin
            t1_tags[i] = 8'd0;
            t1_ctr[i]  = 3'd0;
            t1_u[i]    = 1'b0;
            t2_tags[i] = 8'd0;
            t2_ctr[i]  = 3'd0;
            t2_u[i]    = 1'b0;
        end
        for (int i = 0; i < 64; i++) begin
            btb_tag0[i] = 25'd0;
            btb_tag1[i] = 25'd0;
            btb_tgt0[i] = 31'd0;
            btb_tgt1[i] = 31'd0;
        end
    end
`endif

    // 2-way 64-set BTB (128 entries) for indirect JALR (LUTRAM!)
    logic [63:0]       btb_v [2];
    (* ram_style = "distributed" *)
    logic [24:0]       btb_tag0 [64];
    (* ram_style = "distributed" *)
    logic [24:0]       btb_tag1 [64];
    (* ram_style = "distributed" *)
    logic [30:0]       btb_tgt0 [64];
    (* ram_style = "distributed" *)
    logic [30:0]       btb_tgt1 [64];
    logic [63:0]       btb_lru;

    // 8-entry RAS + speculative GHR
    logic [7:0][31:0]  ras;
    logic [2:0]        ras_tos_r;
    logic [GHR_W-1:0]  ghr_spec_r;
    logic [7:0]        alloc_lfsr_r;

    // ---- Use pre-decoded IF2 control-flow attributes directly from FFs ----
    logic [GHR_W-1:0] slot_ghr [2];
    logic [2:0]       slot_tos [2];
    logic [2:0]       post_tos [2];

    always_comb begin
        // Slot 0 uses current speculative GHR & RAS TOS;
        // Slot 1 sees slot 0's not-taken GHR shift if slot 0 is a not-taken conditional branch!
        slot_ghr[0] = ghr_spec_r;
        slot_tos[0] = ras_tos_r;
        post_tos[0] = (if_is_call[0] && !if_is_ret[0]) ? (ras_tos_r + 3'd1) :
                      (if_is_ret[0] && !if_is_call[0]) ? (ras_tos_r - 3'd1) : ras_tos_r;
        slot_ghr[1] = (if_valid[0] && if_is_cond[0]) ? {ghr_spec_r[GHR_W-2:0], 1'b0} : ghr_spec_r;
        slot_tos[1] = ras_tos_r;
        post_tos[1] = (if_is_call[1] && !if_is_ret[1]) ? (ras_tos_r + 3'd1) :
                      (if_is_ret[1] && !if_is_call[1]) ? (ras_tos_r - 3'd1) : ras_tos_r;

        for (int k = 0; k < 2; k++) begin
            logic [8:0] b_i;
            logic [7:0] i1, tg1, i2, tg2;
            logic       hit1, hit2;
            logic       p_base, p1, p2;
            logic       cond_p;
            logic [1:0] prov;
            logic       altp;
            logic [5:0] bi;
            logic       btb_hit0, btb_hit1;
            logic [31:0] btb_t;

            b_i    = if_pc[k][9:1];
            i1     = t1_idx(if_pc[k], slot_ghr[k]);
            tg1    = t1_tag(if_pc[k], slot_ghr[k]);
            i2     = t2_idx(if_pc[k], slot_ghr[k]);
            tg2    = t2_tag(if_pc[k], slot_ghr[k]);
            hit1   = t1_v[i1] && (t1_tags[i1] == tg1);
            hit2   = t2_v[i2] && (t2_tags[i2] == tg2);
            p_base = base_pht[b_i][1];
            p1     = t1_ctr[i1][2];
            p2     = t2_ctr[i2][2];

            if (hit2) begin
                cond_p = p2;
                prov   = 2'd2;
                altp   = hit1 ? p1 : p_base;
            end
            else if (hit1) begin
                cond_p = p1;
                prov   = 2'd1;
                altp   = p_base;
            end
            else begin
                cond_p = p_base;
                prov   = 2'd0;
                altp   = p_base;
            end

            bi       = if_pc[k][6:1];
            btb_hit0 = btb_v[0][bi] && (btb_tag0[bi] == if_pc[k][31:7]);
            btb_hit1 = btb_v[1][bi] && (btb_tag1[bi] == if_pc[k][31:7]);
            btb_t    = btb_hit0 ? {btb_tgt0[bi], 1'b0} : {btb_tgt1[bi], 1'b0};

            pred_taken[k]    = 1'b0;
            pred_target[k]   = if_next_pc[k];
            pred_ghr[k]      = slot_ghr[k];
            pred_ras_tos[k]  = {1'b0, post_tos[k]};
            pred_provider[k] = prov;
            pred_alt[k]      = altp;

            if (if_valid[k]) begin
                if (if_is_jal[k]) begin
                    pred_taken[k]  = 1'b1;
                    pred_target[k] = if_dtgt[k];
                end
                else if (if_is_cond[k]) begin
                    pred_taken[k]  = cond_p;
                    pred_target[k] = cond_p ? if_dtgt[k] : if_next_pc[k];
                end
                else if (if_is_jalr[k]) begin
                    if (if_is_ret[k]) begin
                        pred_taken[k]  = 1'b1;
                        pred_target[k] = ras[slot_tos[k]];
                    end
                    else if (btb_hit0 || btb_hit1) begin
                        pred_taken[k]  = 1'b1;
                        pred_target[k] = btb_t;
                    end
                end
            end
        end
    end

    // ---- Dedicated Synchronous LUTRAM Writes (No Async Reset!) ----
    logic       upd_alloc_t1, upd_alloc_t2;
    logic [8:0] upd_b_idx;
    logic [7:0] upd_u1_idx, upd_u1_tag, upd_u2_idx, upd_u2_tag;
    logic [1:0] upd_b_old, upd_b_new;
    logic [2:0] upd_t1_old, upd_t1_new, upd_t2_old, upd_t2_new;
    logic       upd_t1_ctr_we, upd_t2_ctr_we;
    logic       upd_t1_u_we, upd_t1_u_new;
    logic       upd_t2_u_we, upd_t2_u_new;
    logic [5:0] upd_btb_bi;
    logic       upd_btb_way;

    always_comb begin
        logic h0, h1;
        upd_b_idx    = upd_pc[9:1];
        upd_u1_idx   = t1_idx(upd_pc, upd_ghr);
        upd_u1_tag   = t1_tag(upd_pc, upd_ghr);
        upd_u2_idx   = t2_idx(upd_pc, upd_ghr);
        upd_u2_tag   = t2_tag(upd_pc, upd_ghr);
        upd_alloc_t1 = 1'b0;
        upd_alloc_t2 = 1'b0;
        if (upd_valid && upd_is_cond && upd_mispredict) begin
            if (upd_provider == 2'd0) begin
                if (!t1_v[upd_u1_idx] || !t1_u[upd_u1_idx] || alloc_lfsr_r[0]) begin
                    upd_alloc_t1 = 1'b1;
                end
                else if (!t2_v[upd_u2_idx] || !t2_u[upd_u2_idx]) begin
                    upd_alloc_t2 = 1'b1;
                end
            end
            else if (upd_provider == 2'd1) begin
                if (!t2_v[upd_u2_idx] || !t2_u[upd_u2_idx] || alloc_lfsr_r[1]) begin
                    upd_alloc_t2 = 1'b1;
                end
            end
        end

        // Base PHT counter update
        upd_b_old = base_pht[upd_b_idx];
        if (upd_taken) begin
            upd_b_new = (upd_b_old == 2'b11) ? 2'b11 : (upd_b_old + 2'd1);
        end
        else begin
            upd_b_new = (upd_b_old == 2'b00) ? 2'b00 : (upd_b_old - 2'd1);
        end

        // T1 counter & useful bit update
        upd_t1_old    = t1_ctr[upd_u1_idx];
        upd_t1_ctr_we = upd_valid && upd_is_cond && ((upd_provider == 2'd1) || upd_alloc_t1);
        if (upd_alloc_t1) begin
            upd_t1_new = upd_taken ? 3'b100 : 3'b011;
        end
        else if (upd_taken) begin
            upd_t1_new = (upd_t1_old == 3'b111) ? 3'b111 : (upd_t1_old + 3'd1);
        end
        else begin
            upd_t1_new = (upd_t1_old == 3'b000) ? 3'b000 : (upd_t1_old - 3'd1);
        end

        upd_t1_u_we  = 1'b0;
        upd_t1_u_new = 1'b0;
        if (upd_valid && upd_is_cond) begin
            if (upd_alloc_t1 || (upd_mispredict && (upd_provider == 2'd0) && !upd_alloc_t2)) begin
                upd_t1_u_we  = 1'b1;
                upd_t1_u_new = 1'b0;
            end
            else if ((upd_provider == 2'd1) && (upd_taken != upd_alt_pred)) begin
                upd_t1_u_we  = 1'b1;
                upd_t1_u_new = !upd_mispredict;
            end
        end

        // T2 counter & useful bit update
        upd_t2_old    = t2_ctr[upd_u2_idx];
        upd_t2_ctr_we = upd_valid && upd_is_cond && ((upd_provider == 2'd2) || upd_alloc_t2);
        if (upd_alloc_t2) begin
            upd_t2_new = upd_taken ? 3'b100 : 3'b011;
        end
        else if (upd_taken) begin
            upd_t2_new = (upd_t2_old == 3'b111) ? 3'b111 : (upd_t2_old + 3'd1);
        end
        else begin
            upd_t2_new = (upd_t2_old == 3'b000) ? 3'b000 : (upd_t2_old - 3'd1);
        end

        upd_t2_u_we  = 1'b0;
        upd_t2_u_new = 1'b0;
        if (upd_valid && upd_is_cond) begin
            if (upd_alloc_t2 || (upd_mispredict && (upd_provider == 2'd0) && !upd_alloc_t1) ||
                (upd_mispredict && (upd_provider == 2'd1))) begin
                upd_t2_u_we  = 1'b1;
                upd_t2_u_new = 1'b0;
            end
            else if ((upd_provider == 2'd2) && (upd_taken != upd_alt_pred)) begin
                upd_t2_u_we  = 1'b1;
                upd_t2_u_new = !upd_mispredict;
            end
        end

        upd_btb_bi  = upd_pc[6:1];
        h0          = btb_v[0][upd_btb_bi] && (btb_tag0[upd_btb_bi] == upd_pc[31:7]);
        h1          = btb_v[1][upd_btb_bi] && (btb_tag1[upd_btb_bi] == upd_pc[31:7]);
        upd_btb_way = h0 ? 1'b0 : (h1 ? 1'b1 : btb_lru[upd_btb_bi]);
    end

    always_ff @(posedge clk) begin
        if (upd_valid && upd_is_cond && (upd_provider == 2'd0)) begin
            base_pht[upd_b_idx] <= upd_b_new;
        end
        if (upd_t1_ctr_we) begin
            t1_ctr[upd_u1_idx] <= upd_t1_new;
        end
        if (upd_t1_u_we) begin
            t1_u[upd_u1_idx] <= upd_t1_u_new;
        end
        if (upd_alloc_t1) begin
            t1_tags[upd_u1_idx] <= upd_u1_tag;
        end
        if (upd_t2_ctr_we) begin
            t2_ctr[upd_u2_idx] <= upd_t2_new;
        end
        if (upd_t2_u_we) begin
            t2_u[upd_u2_idx] <= upd_t2_u_new;
        end
        if (upd_alloc_t2) begin
            t2_tags[upd_u2_idx] <= upd_u2_tag;
        end
        if (upd_valid && upd_is_jalr && upd_taken) begin
            if (!upd_btb_way) begin
                btb_tag0[upd_btb_bi] <= upd_pc[31:7];
                btb_tgt0[upd_btb_bi] <= upd_target[31:1];
            end
            else begin
                btb_tag1[upd_btb_bi] <= upd_pc[31:7];
                btb_tgt1[upd_btb_bi] <= upd_target[31:1];
            end
        end
    end

    // ---- Sequential Update & Recovery ----
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            t1_v         <= '0;
            t2_v         <= '0;
            btb_v[0]     <= '0;
            btb_v[1]     <= '0;
            btb_lru      <= '0;
            ras          <= '0;
            ras_tos_r    <= 3'd0;
            ghr_spec_r   <= '0;
            alloc_lfsr_r <= 8'hA5;
        end
        else begin
            alloc_lfsr_r <= {alloc_lfsr_r[6:0], alloc_lfsr_r[7] ^ alloc_lfsr_r[5] ^ alloc_lfsr_r[4] ^ alloc_lfsr_r[3]};

            // TAGE valid bits on allocation
            if (upd_alloc_t1) begin
                t1_v[upd_u1_idx] <= 1'b1;
            end
            if (upd_alloc_t2) begin
                t2_v[upd_u2_idx] <= 1'b1;
            end

            // Update 2-way BTB valid/LRU on indirect JALR
            if (upd_valid && upd_is_jalr && upd_taken) begin
                btb_v[upd_btb_way][upd_btb_bi] <= 1'b1;
                btb_lru[upd_btb_bi]            <= ~upd_btb_way;
            end

            // ---- Speculative GHR & RAS Update / Recovery ----
            if (flush_all) begin
                // Full flush (trap/MRET): keep GHR, nothing speculative left
            end
            else if (upd_valid && upd_mispredict) begin
                ghr_spec_r <= upd_is_cond ? {upd_ghr[GHR_W-2:0], upd_taken} : upd_ghr;
                ras_tos_r  <= recover_ras_tos[2:0];
            end
            else begin
                // Advance GHR for up to 2 advancing IF slots
                logic [GHR_W-1:0] next_ghr;
                logic [2:0]       next_tos;
                next_ghr = ghr_spec_r;
                next_tos = ras_tos_r;

                if (if_advance[0] && if_valid[0]) begin
                    if (if_is_cond[0]) begin
                        next_ghr = {next_ghr[GHR_W-2:0], pred_taken[0]};
                    end
                    if (if_is_call[0] && !if_is_ret[0]) begin
                        next_tos      = next_tos + 3'd1;
                        ras[next_tos] <= if_next_pc[0];
                    end
                    else if (if_is_ret[0] && !if_is_call[0]) begin
                        next_tos = next_tos - 3'd1;
                    end
                    else if (if_is_call[0] && if_is_ret[0]) begin
                        ras[next_tos] <= if_next_pc[0];
                    end
                end

                // Slot 1 only advances if slot 0 did NOT redirect (pred_taken[0] == 0)
                if (if_advance[1] && if_valid[1] && !(if_advance[0] && pred_taken[0])) begin
                    if (if_is_cond[1]) begin
                        next_ghr = {next_ghr[GHR_W-2:0], pred_taken[1]};
                    end
                    if (if_is_call[1] && !if_is_ret[1]) begin
                        next_tos      = next_tos + 3'd1;
                        ras[next_tos] <= if_next_pc[1];
                    end
                    else if (if_is_ret[1] && !if_is_call[1]) begin
                        next_tos = next_tos - 3'd1;
                    end
                    else if (if_is_call[1] && if_is_ret[1]) begin
                        ras[next_tos] <= if_next_pc[1];
                    end
                end

                ghr_spec_r <= next_ghr;
                ras_tos_r  <= next_tos;
            end
        end
    end
endmodule
