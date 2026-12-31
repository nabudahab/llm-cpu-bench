`ifndef APEX_BPRED_BANKED_SV
`define APEX_BPRED_BANKED_SV

// 4-bank parcel-interleaved tournament branch predictor (BTB + Bimodal + Gshare + Chooser + RAS).
// Speculative GHR and RAS update in F1 as beats enter the fetch queue, with exact rollback
// on X-stage misprediction using the per-instruction snapshots carried in the fetch queue.
// Banks are interleaved by PC[2:1] so one 64-bit beat probes all 4 parcel offsets in parallel.
module apex_bpred_banked #(
    parameter int BTB_BITS  = 9,   // total BTB / bimodal entries = 2**BTB_BITS (split across 4 banks)
    parameter int GHR_BITS  = 11,  // total gshare / chooser entries = 2**GHR_BITS (split across 4 banks)
    parameter int RAS_DEPTH = 8
) (
    input  logic                         clk,
    input  logic                         n_rst,

    // F1 beat-aligned parallel lookup (checks beat_pc + {0,2,4,6})
    input  logic [31:0]                  beat_pc,
    output logic [3:0]                   pred_hit,
    output logic [3:0]                   pred_taken,
    output logic [3:0][31:0]             pred_target,
    output logic [3:0]                   pred_is_call,
    output logic [3:0]                   pred_is_ret,
    output logic [GHR_BITS-1:0]          pred_ghr,
    output logic [$clog2(RAS_DEPTH)-1:0] pred_ras_sp,

    // F1 speculative history/RAS update when a beat is pushed into the fetch queue
    input  logic [2:0]                   f1_cond_cnt,
    input  logic [3:0]                   f1_cond_taken,
    input  logic                         f1_call_push,
    input  logic [31:0]                  f1_call_ret_addr,
    input  logic                         f1_ret_pop,

    // X-stage resolution / training / rollback
    input  logic                         upd_valid,
    input  logic [31:0]                  upd_pc,
    input  logic                         upd_is_cond,
    input  logic                         upd_is_jal,
    input  logic                         upd_is_call,
    input  logic                         upd_is_ret,
    input  logic                         upd_taken,
    input  logic [31:0]                  upd_target,
    input  logic [31:0]                  upd_ret_addr,
    input  logic                         upd_mispredict,
    input  logic [GHR_BITS-1:0]          upd_ghr,
    input  logic [$clog2(RAS_DEPTH)-1:0] upd_ras_sp
);
    localparam int BANK_BTB_BITS = (BTB_BITS > 2) ? (BTB_BITS - 2) : 1;
    localparam int BANK_PHT_BITS = (GHR_BITS > 2) ? (GHR_BITS - 2) : 1;
    localparam int BANK_BTB_ENT  = 1 << BANK_BTB_BITS;
    localparam int BANK_PHT_ENT  = 1 << BANK_PHT_BITS;
    localparam int RAS_W         = $clog2(RAS_DEPTH);
    localparam int TAG_W         = 32 - (BANK_BTB_BITS + 3); // full upper PC tag (no aliasing)

    logic [GHR_BITS-1:0] ghr;
    logic [31:1]         ras [0:RAS_DEPTH-1];
    logic [RAS_W-1:0]    ras_sp;

    assign pred_ghr    = ghr;
    assign pred_ras_sp = ras_sp;

    // Register training inputs for the LUTRAM arrays (1-cycle delayed training) to break
    // X-stage forwarding/branch-resolution -> 2K-deep chooser/gshare/bimod/BTB write paths.
    logic                u_valid_r;
    logic [1:0]          u_bank_r;
    logic [BANK_BTB_BITS-1:0] u_bidx_r;
    logic [TAG_W-1:0]    u_btag_r;
    logic [BANK_PHT_BITS-1:0] u_pidx_r;
    logic                u_is_cond_r;
    logic                u_is_call_r;
    logic                u_is_ret_r;
    logic                u_taken_r;
    logic [31:1]         u_target_r;
    logic                u_mispred_call_r;
    logic [RAS_W-1:0]    u_ras_sp_r;
    logic [31:1]         u_ret_addr_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            u_valid_r        <= 1'b0;
            u_bank_r         <= 2'd0;
            u_bidx_r         <= '0;
            u_btag_r         <= '0;
            u_pidx_r         <= '0;
            u_is_cond_r      <= 1'b0;
            u_is_call_r      <= 1'b0;
            u_is_ret_r       <= 1'b0;
            u_taken_r        <= 1'b0;
            u_target_r       <= '0;
            u_mispred_call_r <= 1'b0;
            u_ras_sp_r       <= '0;
            u_ret_addr_r     <= '0;
        end
        else begin
            u_valid_r        <= upd_valid;
            u_bank_r         <= upd_pc[2:1];
            u_bidx_r         <= upd_pc[BANK_BTB_BITS+2:3];
            u_btag_r         <= upd_pc[31:BANK_BTB_BITS+3];
            u_pidx_r         <= upd_pc[BANK_PHT_BITS+2:3] ^ upd_ghr[BANK_PHT_BITS-1:0];
            u_is_cond_r      <= upd_is_cond;
            u_is_call_r      <= upd_is_call;
            u_is_ret_r       <= upd_is_ret;
            u_taken_r        <= upd_taken;
            u_target_r       <= upd_target[31:1];
            u_mispred_call_r <= upd_valid && upd_mispredict && upd_is_call;
            u_ras_sp_r       <= upd_ras_sp;
            u_ret_addr_r     <= upd_ret_addr[31:1];
        end
    end

    logic [3:0][1:0] u_gs_cnt;
    logic [3:0][1:0] u_bm_cnt;
    logic [3:0][1:0] u_ch_cnt;

    for (genvar b = 0; b < 4; b++) begin : g_bank
        logic [BANK_BTB_ENT-1:0] btb_valid;
        logic [TAG_W-1:0]        btb_tag    [0:BANK_BTB_ENT-1];
        logic [31:1]             btb_target [0:BANK_BTB_ENT-1];
        logic [1:0]              btb_kind   [0:BANK_BTB_ENT-1]; // 0=cond, 1=uncond/jal, 2=ret, 3=call
        (* ram_style = "distributed" *) logic [1:0] bimod   [0:BANK_BTB_ENT-1];
        (* ram_style = "distributed" *) logic [1:0] gshare  [0:BANK_PHT_ENT-1];
        (* ram_style = "distributed" *) logic [1:0] chooser [0:BANK_PHT_ENT-1];

        logic [BANK_BTB_BITS-1:0] f_bidx;
        logic [TAG_W-1:0]         f_btag;
        logic [BANK_PHT_BITS-1:0] f_pidx;
        logic                     hit;
        logic                     dir_taken;

        assign f_bidx       = beat_pc[BANK_BTB_BITS+2:3];
        assign f_btag       = beat_pc[31:BANK_BTB_BITS+3];
        assign f_pidx       = beat_pc[BANK_PHT_BITS+2:3] ^ ghr[BANK_PHT_BITS-1:0];
        assign hit          = btb_valid[f_bidx] && (btb_tag[f_bidx] == f_btag);
        assign dir_taken    = chooser[f_pidx][1] ? gshare[f_pidx][1] : bimod[f_bidx][1];
        assign pred_hit[b]  = hit;
        assign pred_is_call[b] = hit && (btb_kind[f_bidx] == 2'd3);
        assign pred_is_ret[b]  = hit && (btb_kind[f_bidx] == 2'd2);

        assign u_gs_cnt[b] = gshare[u_pidx_r];
        assign u_bm_cnt[b] = bimod[u_bidx_r];
        assign u_ch_cnt[b] = chooser[u_pidx_r];

        always_comb begin
            pred_taken[b]  = 1'b0;
            pred_target[b] = {beat_pc[31:3], 2'(b), 1'b0} + 32'd4;
            if (hit) begin
                case (btb_kind[f_bidx])
                    2'd0: begin
                        if (dir_taken) begin
                            pred_taken[b]  = 1'b1;
                            pred_target[b] = {btb_target[f_bidx], 1'b0};
                        end
                    end

                    2'd1, 2'd3: begin
                        pred_taken[b]  = 1'b1;
                        pred_target[b] = {btb_target[f_bidx], 1'b0};
                    end

                    2'd2: begin
                        pred_taken[b]  = 1'b1;
                        pred_target[b] = {ras[ras_sp], 1'b0};
                    end
                endcase
            end
        end

        initial begin
            for (int i = 0; i < BANK_BTB_ENT; i++) begin
                bimod[i] = 2'b01;
            end
            for (int i = 0; i < BANK_PHT_ENT; i++) begin
                gshare[i]  = 2'b01;
                chooser[i] = 2'b10; // start favoring gshare
            end
        end

        always_ff @(posedge clk) begin
            if (u_valid_r && (u_bank_r == 2'(b))) begin
                if (u_taken_r) begin
                    btb_tag[u_bidx_r]    <= u_btag_r;
                    btb_target[u_bidx_r] <= u_target_r;
                    if (u_is_ret_r) begin
                        btb_kind[u_bidx_r] <= 2'd2;
                    end
                    else if (u_is_call_r) begin
                        btb_kind[u_bidx_r] <= 2'd3;
                    end
                    else if (u_is_cond_r) begin
                        btb_kind[u_bidx_r] <= 2'd0;
                    end
                    else begin
                        btb_kind[u_bidx_r] <= 2'd1;
                    end
                end
                if (u_is_cond_r) begin
                    if (u_taken_r) begin
                        gshare[u_pidx_r] <= (u_gs_cnt[b] == 2'b11) ? 2'b11 : (u_gs_cnt[b] + 2'd1);
                        bimod[u_bidx_r]  <= (u_bm_cnt[b] == 2'b11) ? 2'b11 : (u_bm_cnt[b] + 2'd1);
                    end
                    else begin
                        gshare[u_pidx_r] <= (u_gs_cnt[b] == 2'b00) ? 2'b00 : (u_gs_cnt[b] - 2'd1);
                        bimod[u_bidx_r]  <= (u_bm_cnt[b] == 2'b00) ? 2'b00 : (u_bm_cnt[b] - 2'd1);
                    end
                    if (u_gs_cnt[b][1] != u_bm_cnt[b][1]) begin
                        if (u_gs_cnt[b][1] == u_taken_r) begin
                            chooser[u_pidx_r] <= (u_ch_cnt[b] == 2'b11) ? 2'b11 : (u_ch_cnt[b] + 2'd1);
                        end
                        else begin
                            chooser[u_pidx_r] <= (u_ch_cnt[b] == 2'b00) ? 2'b00 : (u_ch_cnt[b] - 2'd1);
                        end
                    end
                end
            end
        end

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                btb_valid <= '0;
            end
            else if (u_valid_r && (u_bank_r == 2'(b)) && u_taken_r) begin
                btb_valid[u_bidx_r] <= 1'b1;
            end
        end
    end

    initial begin
        for (int i = 0; i < RAS_DEPTH; i++) begin
            ras[i] = '0;
        end
    end

    always_ff @(posedge clk) begin
        if (u_mispred_call_r) begin
            ras[u_ras_sp_r + RAS_W'(1)] <= u_ret_addr_r;
        end
        else if (f1_call_push) begin
            ras[ras_sp + RAS_W'(1)] <= f1_call_ret_addr[31:1];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ghr    <= '0;
            ras_sp <= '0;
        end
        else if (upd_valid && upd_mispredict) begin
            if (upd_is_cond) begin
                ghr <= {upd_ghr[GHR_BITS-2:0], upd_taken};
            end
            else begin
                ghr <= upd_ghr;
            end

            if (upd_is_call) begin
                ras_sp <= upd_ras_sp + RAS_W'(1);
            end
            else if (upd_is_ret) begin
                ras_sp <= upd_ras_sp - RAS_W'(1);
            end
            else begin
                ras_sp <= upd_ras_sp;
            end
        end
        else begin
            case (f1_cond_cnt)
                3'd1: ghr <= {ghr[GHR_BITS-2:0], f1_cond_taken[0]};
                3'd2: ghr <= {ghr[GHR_BITS-3:0], f1_cond_taken[0], f1_cond_taken[1]};
                3'd3: ghr <= {ghr[GHR_BITS-4:0], f1_cond_taken[0], f1_cond_taken[1], f1_cond_taken[2]};
                3'd4: ghr <= {ghr[GHR_BITS-5:0], f1_cond_taken[0], f1_cond_taken[1], f1_cond_taken[2], f1_cond_taken[3]};
                default: ;
            endcase

            if (f1_call_push) begin
                ras_sp <= ras_sp + RAS_W'(1);
            end
            else if (f1_ret_pop) begin
                ras_sp <= ras_sp - RAS_W'(1);
            end
        end
    end
endmodule
`endif
