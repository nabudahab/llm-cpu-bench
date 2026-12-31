`ifndef PHOENIX_BPU_SV
`define PHOENIX_BPU_SV
`include "phoenix_pkg.vh"

// Synchronous 1-cycle BRAM Branch Prediction Unit.
// SIMPLE_BPU=0: Tagged BTB + 3-table TAGE direction predictor (Bimodal + 6b GHR + 18b GHR) + RAS.
// SIMPLE_BPU=1: Compact tagged BTB (1 RAMB36) + 2-bit bimodal LUTRAM (no TAGE/RAS/GHR).
// Generation-tagged reset/invalidate avoids wide FF valid arrays.
module phoenix_bpu #(
    parameter int BTB_BITS   = 9,
    parameter int BASE_BITS  = 11,
    parameter int TAG_BITS   = 10,
    parameter int RAS_DEPTH  = 16,
    parameter bit SIMPLE_BPU = 1'b0
) (
    input  logic                    clk,
    input  logic                    n_rst,
    input  logic                    invalidate,
    input  logic                    lookup_en,
    input  logic [31:0]             lookup_pc,
    output logic                    pred_hit,
    output logic                    pred_taken,
    output logic [1:0]              pred_br_hw,
    output logic [31:0]             pred_target,
    output phoenix_pkg::bp_info_t   pred_info,
    input  phoenix_pkg::bp_update_t upd
);
    import phoenix_pkg::*;

    localparam int BTB_N     = 1 << BTB_BITS;
    localparam int BASE_N    = 1 << BASE_BITS;
    localparam int TAG_N     = 1 << TAG_BITS;
    localparam int BTB_TAGW  = 32 - 3 - BTB_BITS;
    localparam int TAGE_TAGW = 8;
    localparam int GEN_W     = 8;
    localparam int RAS_W     = $clog2(RAS_DEPTH);

    typedef enum logic [1:0] {
        BT_COND = 2'd0,
        BT_JUMP = 2'd1,
        BT_CALL = 2'd2,
        BT_RET  = 2'd3
    } br_type_t;

    // Generation counter persists across resets (bumped on reset or FENCE.I).
    logic [GEN_W-1:0] bpu_gen        = '0;
    logic             bpu_gen_bumped = 1'b0;
    logic             rst_seen;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rst_seen <= 1'b1;
        end
        else begin
            rst_seen <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (rst_seen) begin
            if (!bpu_gen_bumped) begin
                bpu_gen_bumped <= 1'b1;
                bpu_gen        <= (bpu_gen == {GEN_W{1'b1}}) ? GEN_W'(1) : (bpu_gen + GEN_W'(1));
            end
        end
        else begin
            bpu_gen_bumped <= 1'b0;
            if (invalidate) begin
                bpu_gen <= (bpu_gen == {GEN_W{1'b1}}) ? GEN_W'(1) : (bpu_gen + GEN_W'(1));
            end
        end
    end

    function automatic logic [BTB_BITS-1:0] btb_idx(input logic [31:0] pc);
        return pc[BTB_BITS+2:3];
    endfunction

    function automatic logic [BTB_TAGW-1:0] btb_tag(input logic [31:0] pc);
        return pc[BTB_BITS+2+BTB_TAGW : BTB_BITS+3];
    endfunction

    function automatic logic [BASE_BITS-1:0] base_idx(input logic [31:0] pc);
        return pc[BASE_BITS+2:3];
    endfunction

    function automatic logic [1:0] sat_upd(input logic [1:0] c, input logic taken);
        if (taken) begin
            return (c == 2'b11) ? 2'b11 : (c + 2'b01);
        end
        else begin
            return (c == 2'b00) ? 2'b00 : (c - 2'b01);
        end
    endfunction

    if (SIMPLE_BPU) begin : gen_simple_bpu
        // Pack 2-bit bimodal counter into the same 512x72 SDP RAMB36 as the BTB (0 LUTRAMs).
        localparam int SBTB_W = GEN_W + BTB_TAGW + 2 + 1 + 2 + 31;

        (* ram_style = "block" *) logic [SBTB_W-1:0] btb_ram [0:BTB_N-1];

`ifndef SYNTHESIS
        initial begin
            for (int i = 0; i < BTB_N; i++) begin
                btb_ram[i] = '0;
            end
        end
`endif

        logic                 f2_en;
        logic [31:0]          f2_pc;
        logic [SBTB_W-1:0]    f2_btb_raw;

        logic [BTB_BITS-1:0]  r_btb_i;
        logic                 upd_btb_we;
        logic [BTB_BITS-1:0]  upd_btb_i;
        logic [SBTB_W-1:0]    upd_btb_d;

        assign r_btb_i = btb_idx(lookup_pc);

        always_comb begin
            logic [1:0] upd_ctr;
            upd_btb_i  = btb_idx(upd.pc);
            upd_btb_we = upd.valid && (upd.taken || upd.mispredict || (upd.is_cond && upd.pred_hit));
            if (upd.is_cond) begin
                upd_ctr = upd.pred_hit ? sat_upd(upd.pred_ctr, upd.taken)
                                       : (upd.taken ? 2'b10 : 2'b01);
            end
            else begin
                upd_ctr = 2'b11;
            end
            upd_btb_d = {bpu_gen, btb_tag(upd.pc), upd.pc[2:1], upd.is_cond, upd_ctr, upd.target[31:1]};
        end

        always_ff @(posedge clk) begin
            if (lookup_en) begin
                f2_btb_raw <= btb_ram[r_btb_i];
            end
            if (upd_btb_we) begin
                btb_ram[upd_btb_i] <= upd_btb_d;
            end
        end

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                f2_en <= 1'b0;
                f2_pc <= '0;
            end
            else begin
                f2_en <= lookup_en && !(upd.valid && upd.mispredict);
                f2_pc <= lookup_pc;
            end
        end

        logic                 btb_hit;
        logic [GEN_W-1:0]     f2_btb_gen;
        logic [BTB_TAGW-1:0]  f2_btb_tag;
        logic [1:0]           f2_btb_hw;
        logic                 f2_btb_cond;
        logic [1:0]           f2_btb_ctr;
        logic [30:0]          f2_btb_tgt;
        logic                 f2_pred_taken;
        logic [31:0]          f2_pred_target;

        always_comb begin
            f2_btb_gen  = f2_btb_raw[SBTB_W-1 -: GEN_W];
            f2_btb_tag  = f2_btb_raw[SBTB_W-GEN_W-1 -: BTB_TAGW];
            f2_btb_hw   = f2_btb_raw[35:34];
            f2_btb_cond = f2_btb_raw[33];
            f2_btb_ctr  = f2_btb_raw[32:31];
            f2_btb_tgt  = f2_btb_raw[30:0];

            btb_hit = f2_en && !rst_seen && (f2_btb_gen == bpu_gen) &&
                      (f2_btb_tag == btb_tag(f2_pc)) &&
                      (f2_btb_hw >= f2_pc[2:1]);

            if (!btb_hit) begin
                f2_pred_taken  = 1'b0;
                f2_pred_target = {f2_pc[31:3] + 29'd1, 3'b000};
            end
            else if (!f2_btb_cond) begin
                f2_pred_taken  = 1'b1;
                f2_pred_target = {f2_btb_tgt, 1'b0};
            end
            else begin
                f2_pred_taken  = f2_btb_ctr[1];
                f2_pred_target = f2_btb_ctr[1] ? {f2_btb_tgt, 1'b0} : {f2_pc[31:3] + 29'd1, 3'b000};
            end
        end

        assign pred_hit    = btb_hit;
        assign pred_taken  = f2_pred_taken;
        assign pred_br_hw  = f2_btb_hw;
        assign pred_target = f2_pred_target;

        always_comb begin
            pred_info             = '0;
            pred_info.pred_hit    = btb_hit;
            pred_info.pred_taken  = f2_pred_taken;
            pred_info.pred_target = f2_pred_target;
            pred_info.pred_ctr    = f2_btb_ctr;
        end
    end
    else begin : gen_full_bpu
        localparam int BTB_W  = GEN_W + BTB_TAGW + 2 + 2 + 31;
        localparam int TAGE_W = GEN_W + TAGE_TAGW + 2;

        // Pure 1R1W SDP BRAMs (carrying pred_ctr in bp_info eliminates all 2R1W counter LUTRAMs).
        (* ram_style = "block" *) logic [BTB_W-1:0]  btb_ram      [0:BTB_N-1];
        (* ram_style = "block" *) logic [TAGE_W-1:0] tage1_ram    [0:TAG_N-1];
        (* ram_style = "block" *) logic [TAGE_W-1:0] tage2_ram    [0:TAG_N-1];
        (* ram_style = "block" *) logic [1:0]        base_ctr_ram [0:BASE_N-1];

`ifndef SYNTHESIS
        initial begin
            for (int i = 0; i < BTB_N; i++)  btb_ram[i]      = '0;
            for (int i = 0; i < TAG_N; i++)  tage1_ram[i]    = '0;
            for (int i = 0; i < TAG_N; i++)  tage2_ram[i]    = '0;
            for (int i = 0; i < BASE_N; i++) base_ctr_ram[i] = 2'b01;
        end
`endif

        logic [17:0]      ghr;
        logic [30:0]      ras [0:RAS_DEPTH-1];
        logic [RAS_W-1:0] ras_tos;

        // T1: short history (6 bits); T2: long history (18 bits).
        function automatic logic [TAG_BITS-1:0] tage1_idx(input logic [31:0] pc, input logic [17:0] h);
            logic [TAG_BITS-1:0] fold;
            fold = TAG_BITS'({h[5:0], h[3:0]});
            return pc[TAG_BITS+2:3] ^ fold;
        endfunction

        function automatic logic [TAGE_TAGW-1:0] tage1_tag(input logic [31:0] pc, input logic [17:0] h);
            return pc[10:3] ^ pc[18:11] ^ {h[5:0], h[1:0]};
        endfunction

        function automatic logic [TAG_BITS-1:0] tage2_idx(input logic [31:0] pc, input logic [17:0] h);
            logic [TAG_BITS-1:0] f1;
            logic [TAG_BITS-1:0] f2;
            f1 = TAG_BITS'(h[9:0]);
            f2 = TAG_BITS'({h[17:10], h[1:0]});
            return pc[TAG_BITS+2:3] ^ f1 ^ f2;
        endfunction

        function automatic logic [TAGE_TAGW-1:0] tage2_tag(input logic [31:0] pc, input logic [17:0] h);
            return pc[10:3] ^ pc[18:11] ^ h[7:0] ^ h[15:8] ^ {6'd0, h[17:16]};
        endfunction

        logic                 f2_en;
        logic [31:0]          f2_pc;
        logic [17:0]          f2_ghr;
        logic [TAGE_TAGW-1:0] f2_t1_exp_tag;
        logic [TAGE_TAGW-1:0] f2_t2_exp_tag;
        logic [RAS_W-1:0]     f2_ras_tos;
        logic [30:0]          f2_ras_top;
        logic [BTB_W-1:0]     f2_btb_raw;
        logic [1:0]           f2_base_ctr;
        logic [TAGE_W-1:0]    f2_tage1_raw;
        logic [TAGE_W-1:0]    f2_tage2_raw;

        logic [BTB_BITS-1:0]  r_btb_i;
        logic [BASE_BITS-1:0] r_base_i;
        logic [TAG_BITS-1:0]  r_t1_i;
        logic [TAG_BITS-1:0]  r_t2_i;

        assign r_btb_i  = btb_idx(lookup_pc);
        assign r_base_i = base_idx(lookup_pc);
        assign r_t1_i   = tage1_idx(lookup_pc, ghr);
        assign r_t2_i   = tage2_idx(lookup_pc, ghr);

        // Register branch resolution payload by 1 cycle for BTB/TAGE/RAS array
        // writes so E1 branch evaluation never drives BRAM/RAM32M data/WE paths.
        bp_update_t upd_r;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                upd_r       <= '0;
                upd_r.valid <= 1'b0;
            end
            else begin
                upd_r <= upd;
            end
        end

        logic                 upd_btb_we;
        logic [BTB_BITS-1:0]  upd_btb_i;
        logic [BTB_W-1:0]     upd_btb_d;
        logic                 upd_base_we;
        logic [BASE_BITS-1:0] upd_base_i;
        logic [1:0]           upd_base_d;
        logic                 upd_t1_we;
        logic [TAG_BITS-1:0]  upd_t1_i;
        logic [TAGE_W-1:0]    upd_t1_d;
        logic                 upd_t2_we;
        logic [TAG_BITS-1:0]  upd_t2_i;
        logic [TAGE_W-1:0]    upd_t2_d;

        always_comb begin
            br_type_t utype;
            logic [BASE_BITS-1:0] bi;
            logic [TAG_BITS-1:0]  t1i;
            logic [TAG_BITS-1:0]  t2i;
            logic [TAGE_TAGW-1:0] t1t;
            logic [TAGE_TAGW-1:0] t2t;
            logic [1:0]           new_ctr;
            logic [1:0]           weak_init;

            if (upd_r.is_ret)        utype = BT_RET;
            else if (upd_r.is_call)  utype = BT_CALL;
            else if (!upd_r.is_cond) utype = BT_JUMP;
            else                     utype = BT_COND;

            upd_btb_we = upd_r.valid && (upd_r.taken || upd_r.mispredict);
            upd_btb_i  = btb_idx(upd_r.pc);
            upd_btb_d  = {bpu_gen, btb_tag(upd_r.pc), upd_r.pc[2:1], utype, upd_r.target[31:1]};

            bi        = base_idx(upd_r.pc);
            t1i       = tage1_idx(upd_r.pc, upd_r.ghr_snapshot);
            t2i       = tage2_idx(upd_r.pc, upd_r.ghr_snapshot);
            t1t       = tage1_tag(upd_r.pc, upd_r.ghr_snapshot);
            t2t       = tage2_tag(upd_r.pc, upd_r.ghr_snapshot);
            weak_init = upd_r.taken ? 2'b10 : 2'b01;
            new_ctr   = upd_r.pred_hit ? sat_upd(upd_r.pred_ctr, upd_r.taken)
                                       : (upd_r.taken ? 2'b10 : 2'b01);

            // Provider-guided TAGE update and longer-history allocation on mispredict.
            upd_base_we = upd_r.valid && upd_r.is_cond && (upd_r.tage_prov == 2'd0);
            upd_base_i  = bi;
            upd_base_d  = new_ctr;

            upd_t1_we = upd_r.valid && upd_r.is_cond &&
                        ((upd_r.tage_prov == 2'd1) || (upd_r.tage_prov == 2'd0 && upd_r.mispredict));
            upd_t1_i  = t1i;
            upd_t1_d  = (upd_r.tage_prov == 2'd0)
                      ? {bpu_gen, t1t, weak_init}
                      : {bpu_gen, t1t, new_ctr};

            upd_t2_we = upd_r.valid && upd_r.is_cond &&
                        ((upd_r.tage_prov == 2'd2) || (upd_r.tage_prov == 2'd1 && upd_r.mispredict));
            upd_t2_i  = t2i;
            upd_t2_d  = (upd_r.tage_prov == 2'd1)
                      ? {bpu_gen, t2t, weak_init}
                      : {bpu_gen, t2t, new_ctr};
        end

        always_ff @(posedge clk) begin
            if (lookup_en) begin
                f2_btb_raw   <= btb_ram[r_btb_i];
                f2_tage1_raw <= tage1_ram[r_t1_i];
                f2_tage2_raw <= tage2_ram[r_t2_i];
                f2_base_ctr  <= base_ctr_ram[r_base_i];
            end
            if (upd_btb_we) begin
                btb_ram[upd_btb_i] <= upd_btb_d;
            end
            if (upd_base_we) begin
                base_ctr_ram[upd_base_i] <= upd_base_d;
            end
            if (upd_t1_we) begin
                tage1_ram[upd_t1_i] <= upd_t1_d;
            end
            if (upd_t2_we) begin
                tage2_ram[upd_t2_i] <= upd_t2_d;
            end
        end

        logic                 btb_hit;
        logic [GEN_W-1:0]     f2_btb_gen;
        logic [BTB_TAGW-1:0]  f2_btb_tag;
        logic [1:0]           f2_btb_hw;
        br_type_t             f2_btb_type;
        logic [30:0]          f2_btb_tgt;
        logic                 tage1_hit;
        logic                 tage2_hit;
        logic [1:0]           f2_prov;
        logic [1:0]           f2_ctr;
        logic                 dir_taken;
        logic                 f2_pred_taken;
        logic                 f2_is_call;
        logic                 f2_is_ret;
        logic [31:0]          f2_pred_target;

        always_comb begin
            f2_btb_gen  = f2_btb_raw[BTB_W-1 -: GEN_W];
            f2_btb_tag  = f2_btb_raw[BTB_W-GEN_W-1 -: BTB_TAGW];
            f2_btb_hw   = f2_btb_raw[34:33];
            f2_btb_type = br_type_t'(f2_btb_raw[32:31]);
            f2_btb_tgt  = f2_btb_raw[30:0];

            btb_hit = f2_en && !rst_seen && (f2_btb_gen == bpu_gen) &&
                      (f2_btb_tag == btb_tag(f2_pc)) &&
                      (f2_btb_hw >= f2_pc[2:1]);

            // Balanced 2-level 16-bit (GEN_W+TAGE_TAGW) match cuts 2 LUTs off TAGE BRAM.
            begin
                logic [GEN_W+TAGE_TAGW-1:0] t1_got;
                logic [GEN_W+TAGE_TAGW-1:0] t1_exp;
                logic [GEN_W+TAGE_TAGW-1:0] t2_got;
                logic [GEN_W+TAGE_TAGW-1:0] t2_exp;
                logic [4:0]                 t1_eq;
                logic [4:0]                 t2_eq;

                t1_got = f2_tage1_raw[TAGE_W-1:2];
                t1_exp = {bpu_gen, f2_t1_exp_tag};
                t2_got = f2_tage2_raw[TAGE_W-1:2];
                t2_exp = {bpu_gen, f2_t2_exp_tag};

                t1_eq[0] = (t1_got[2:0]   == t1_exp[2:0]);
                t1_eq[1] = (t1_got[5:3]   == t1_exp[5:3]);
                t1_eq[2] = (t1_got[8:6]   == t1_exp[8:6]);
                t1_eq[3] = (t1_got[11:9]  == t1_exp[11:9]);
                t1_eq[4] = (t1_got[GEN_W+TAGE_TAGW-1:12] == t1_exp[GEN_W+TAGE_TAGW-1:12]);

                t2_eq[0] = (t2_got[2:0]   == t2_exp[2:0]);
                t2_eq[1] = (t2_got[5:3]   == t2_exp[5:3]);
                t2_eq[2] = (t2_got[8:6]   == t2_exp[8:6]);
                t2_eq[3] = (t2_got[11:9]  == t2_exp[11:9]);
                t2_eq[4] = (t2_got[GEN_W+TAGE_TAGW-1:12] == t2_exp[GEN_W+TAGE_TAGW-1:12]);

                tage1_hit = !rst_seen && (&t1_eq);
                tage2_hit = !rst_seen && (&t2_eq);
            end

            dir_taken = tage2_hit ? f2_tage2_raw[1] : (tage1_hit ? f2_tage1_raw[1] : f2_base_ctr[1]);
            if (tage2_hit) begin
                f2_prov = 2'd2;
                f2_ctr  = f2_tage2_raw[1:0];
            end
            else if (tage1_hit) begin
                f2_prov = 2'd1;
                f2_ctr  = f2_tage1_raw[1:0];
            end
            else begin
                f2_prov = 2'd0;
                f2_ctr  = f2_base_ctr;
            end

            f2_is_call = btb_hit && (f2_btb_type == BT_CALL);
            f2_is_ret  = btb_hit && (f2_btb_type == BT_RET);

            if (!btb_hit) begin
                f2_pred_taken  = 1'b0;
                f2_pred_target = {f2_pc[31:3] + 29'd1, 3'b000};
            end
            else if (f2_btb_type == BT_RET) begin
                f2_pred_taken  = 1'b1;
                f2_pred_target = {f2_ras_top, 1'b0};
            end
            else if (f2_btb_type == BT_JUMP || f2_btb_type == BT_CALL) begin
                f2_pred_taken  = 1'b1;
                f2_pred_target = {f2_btb_tgt, 1'b0};
            end
            else begin
                f2_pred_taken  = dir_taken;
                f2_pred_target = dir_taken ? {f2_btb_tgt, 1'b0} : {f2_pc[31:3] + 29'd1, 3'b000};
            end
        end

        assign pred_hit    = btb_hit;
        assign pred_taken  = f2_pred_taken;
        assign pred_br_hw  = f2_btb_hw;
        assign pred_target = f2_pred_target;

        always_comb begin
            pred_info              = '0;
            pred_info.pred_hit     = btb_hit;
            pred_info.pred_taken   = f2_pred_taken;
            pred_info.pred_target  = f2_pred_target;
            pred_info.ghr_snapshot = f2_ghr;
            pred_info.ras_tos      = 4'(f2_ras_tos);
            pred_info.tage_prov    = f2_prov;
            pred_info.pred_ctr     = f2_ctr;
            pred_info.is_call      = f2_is_call;
            pred_info.is_ret       = f2_is_ret;
        end

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                f2_en         <= 1'b0;
                f2_pc         <= '0;
                f2_ghr        <= '0;
                f2_t1_exp_tag <= '0;
                f2_t2_exp_tag <= '0;
                f2_ras_tos    <= '0;
                f2_ras_top    <= '0;
                ghr           <= '0;
                ras_tos       <= '0;
            end
            else begin
                f2_en         <= lookup_en && !(upd.valid && upd.mispredict);
                f2_pc         <= lookup_pc;
                f2_ghr        <= ghr;
                f2_t1_exp_tag <= tage1_tag(lookup_pc, ghr);
                f2_t2_exp_tag <= tage2_tag(lookup_pc, ghr);
                f2_ras_tos    <= ras_tos;
                f2_ras_top    <= ras[ras_tos];

                if (upd.valid && upd.mispredict) begin
                    if (upd.is_cond) begin
                        ghr <= {upd.ghr_snapshot[16:0], upd.taken};
                    end
                    else begin
                        ghr <= upd.ghr_snapshot;
                    end
                    if (upd.is_call) begin
                        ras_tos <= upd.ras_tos[RAS_W-1:0] + RAS_W'(1);
                    end
                    else if (upd.is_ret) begin
                        ras_tos <= upd.ras_tos[RAS_W-1:0] - RAS_W'(1);
                    end
                    else begin
                        ras_tos <= upd.ras_tos[RAS_W-1:0];
                    end
                end
                else if (btb_hit) begin
                    if (f2_btb_type == BT_COND) begin
                        ghr <= {ghr[16:0], f2_pred_taken};
                    end
                    if (f2_btb_type == BT_CALL) begin
                        ras_tos <= ras_tos + RAS_W'(1);
                    end
                    else if (f2_btb_type == BT_RET) begin
                        ras_tos <= ras_tos - RAS_W'(1);
                    end
                end
            end
        end

        // Non-reset RAS storage (shrinks async reset fanout; uses registered upd_r).
        always_ff @(posedge clk) begin
            if (upd_r.valid && upd_r.mispredict && upd_r.is_call) begin
                ras[upd_r.ras_tos[RAS_W-1:0] + RAS_W'(1)] <= upd_r.next_seq_pc[31:1];
            end
            else if (btb_hit && (f2_btb_type == BT_CALL)) begin
                logic [31:0] br_pc_est;
                br_pc_est = {f2_pc[31:3], f2_btb_hw, 1'b0} + 32'd4;
                ras[ras_tos + RAS_W'(1)] <= br_pc_est[31:1];
            end
        end
    end
endmodule
`endif
