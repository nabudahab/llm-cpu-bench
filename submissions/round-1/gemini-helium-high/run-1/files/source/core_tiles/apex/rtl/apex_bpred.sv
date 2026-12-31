`ifndef APEX_BPRED_SV
`define APEX_BPRED_SV

// Branch predictor combining:
//  - Tagged direct-mapped BTB (2**BTB_BITS entries) storing target and branch kind.
//  - Gshare direction table (2**GHR_BITS entries of 2-bit saturating counters).
//  - Return Address Stack (RAS_DEPTH entries) with snapshot/restore on mispredict.
// Lookup is combinational on fetch_pc (stored in LUTRAM/FFs for zero-cycle F0 prediction).
module apex_bpred #(
    parameter int BTB_BITS  = 8,   // 256 entries
    parameter int GHR_BITS  = 10,  // 1024 entries
    parameter int RAS_DEPTH = 8
) (
    input  logic                 clk,
    input  logic                 n_rst,

    // F0 lookup
    input  logic [31:0]          fetch_pc,
    output logic                 pred_taken,
    output logic [31:0]          pred_target,
    output logic [GHR_BITS-1:0]  pred_ghr,
    output logic [$clog2(RAS_DEPTH)-1:0] pred_ras_sp,

    // X-stage update (fires on every resolved control-transfer instruction)
    input  logic                 upd_valid,
    input  logic [31:0]          upd_pc,
    input  logic                 upd_is_cond,
    input  logic                 upd_is_jal,
    input  logic                 upd_is_call,
    input  logic                 upd_is_ret,
    input  logic                 upd_taken,
    input  logic [31:0]          upd_target,
    input  logic [31:0]          upd_ret_addr,
    input  logic                 upd_mispredict,
    input  logic [GHR_BITS-1:0]  upd_ghr,
    input  logic [$clog2(RAS_DEPTH)-1:0] upd_ras_sp
);
    localparam int BTB_ENTRIES = 1 << BTB_BITS;
    localparam int PHT_ENTRIES = 1 << GHR_BITS;
    localparam int RAS_W       = $clog2(RAS_DEPTH);
    localparam int TAG_W       = 31 - BTB_BITS;

    // BTB arrays
    logic [BTB_ENTRIES-1:0] btb_valid;
    logic [TAG_W-1:0]       btb_tag    [0:BTB_ENTRIES-1];
    logic [31:1]            btb_target [0:BTB_ENTRIES-1];
    logic [1:0]             btb_kind   [0:BTB_ENTRIES-1]; // 0=cond, 1=uncond/jal, 2=ret, 3=call

    // Gshare PHT (2-bit saturating counters: 2'b00..2'b11, MSB=taken)
    (* ram_style = "distributed" *) logic [1:0] pht [0:PHT_ENTRIES-1];
    logic [GHR_BITS-1:0] ghr;

    // RAS
    logic [31:1]      ras [0:RAS_DEPTH-1];
    logic [RAS_W-1:0] ras_sp;

    // Lookup
    logic [BTB_BITS-1:0] f_idx;
    logic [TAG_W-1:0]    f_tag;
    logic [GHR_BITS-1:0] f_pht_idx;
    logic                btb_hit;
    logic [1:0]          f_kind;

    assign f_idx     = fetch_pc[BTB_BITS:1];
    assign f_tag     = fetch_pc[BTB_BITS+TAG_W:BTB_BITS+1];
    assign f_pht_idx = fetch_pc[GHR_BITS:1] ^ ghr;
    assign btb_hit   = btb_valid[f_idx] && (btb_tag[f_idx] == f_tag);
    assign f_kind    = btb_kind[f_idx];

    assign pred_ghr    = ghr;
    assign pred_ras_sp = ras_sp;

    always_comb begin
        pred_taken  = 1'b0;
        pred_target = fetch_pc + 32'd4;
        if (btb_hit) begin
            case (f_kind)
                2'd0: begin // Conditional branch
                    if (pht[f_pht_idx][1]) begin
                        pred_taken  = 1'b1;
                        pred_target = {btb_target[f_idx], 1'b0};
                    end
                end

                2'd1, 2'd3: begin // Unconditional / JAL / Call
                    pred_taken  = 1'b1;
                    pred_target = {btb_target[f_idx], 1'b0};
                end

                2'd2: begin // Return (predict from top of RAS)
                    pred_taken  = 1'b1;
                    pred_target = {ras[ras_sp], 1'b0};
                end
            endcase
        end
    end

    // Register table-training inputs (1-cycle delayed update) to break X-stage -> LUTRAM paths.
    logic                u_valid_r;
    logic [BTB_BITS-1:0] u_idx_r;
    logic [TAG_W-1:0]    u_tag_r;
    logic [GHR_BITS-1:0] u_pht_idx_r;
    logic                u_is_cond_r;
    logic                u_is_call_r;
    logic                u_is_ret_r;
    logic                u_taken_r;
    logic [31:1]         u_target_r;
    logic [1:0]          u_cnt;
    assign u_cnt = pht[u_pht_idx_r];

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            u_valid_r   <= 1'b0;
            u_idx_r     <= '0;
            u_tag_r     <= '0;
            u_pht_idx_r <= '0;
            u_is_cond_r <= 1'b0;
            u_is_call_r <= 1'b0;
            u_is_ret_r  <= 1'b0;
            u_taken_r   <= 1'b0;
            u_target_r  <= '0;
        end
        else begin
            u_valid_r   <= upd_valid;
            u_idx_r     <= upd_pc[BTB_BITS:1];
            u_tag_r     <= upd_pc[BTB_BITS+TAG_W:BTB_BITS+1];
            u_pht_idx_r <= upd_pc[GHR_BITS:1] ^ upd_ghr;
            u_is_cond_r <= upd_is_cond;
            u_is_call_r <= upd_is_call;
            u_is_ret_r  <= upd_is_ret;
            u_taken_r   <= upd_taken;
            u_target_r  <= upd_target[31:1];
        end
    end

    // Initialize PHT to weakly not-taken so Vivado infers LUTRAM rather than 2048 reset FFs.
    initial begin
        for (int i = 0; i < PHT_ENTRIES; i++) begin
            pht[i] = 2'b01;
        end
        for (int i = 0; i < RAS_DEPTH; i++) begin
            ras[i] = '0;
        end
    end

    // Keep RAM arrays outside the async-reset process so Vivado infers distributed LUTRAM.
    always_ff @(posedge clk) begin
        if (u_valid_r) begin
            if (u_taken_r) begin
                btb_tag[u_idx_r]    <= u_tag_r;
                btb_target[u_idx_r] <= u_target_r;
                if (u_is_ret_r) begin
                    btb_kind[u_idx_r] <= 2'd2;
                end
                else if (u_is_call_r) begin
                    btb_kind[u_idx_r] <= 2'd3;
                end
                else if (u_is_cond_r) begin
                    btb_kind[u_idx_r] <= 2'd0;
                end
                else begin
                    btb_kind[u_idx_r] <= 2'd1;
                end
            end

            if (u_is_cond_r) begin
                if (u_taken_r) begin
                    pht[u_pht_idx_r] <= (u_cnt == 2'b11) ? 2'b11 : (u_cnt + 2'd1);
                end
                else begin
                    pht[u_pht_idx_r] <= (u_cnt == 2'b00) ? 2'b00 : (u_cnt - 2'd1);
                end
            end
        end

        if (upd_valid && upd_is_call) begin
            ras[upd_ras_sp + RAS_W'(1)] <= upd_ret_addr[31:1];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            btb_valid <= '0;
            ghr       <= '0;
            ras_sp    <= '0;
        end
        else begin
            if (u_valid_r && u_taken_r) begin
                btb_valid[u_idx_r] <= 1'b1;
            end

            if (upd_valid) begin
                if (upd_mispredict) begin
                    if (upd_is_cond) begin
                        ghr <= {upd_ghr[GHR_BITS-2:0], upd_taken};
                    end
                    else begin
                        ghr <= upd_ghr;
                    end
                end
                else if (upd_is_cond) begin
                    ghr <= {ghr[GHR_BITS-2:0], upd_taken};
                end

                if (upd_is_call) begin
                    ras_sp <= upd_ras_sp + RAS_W'(1);
                end
                else if (upd_is_ret) begin
                    ras_sp <= upd_ras_sp - RAS_W'(1);
                end
                else if (upd_mispredict) begin
                    ras_sp <= upd_ras_sp;
                end
            end
        end
    end
endmodule
`endif
