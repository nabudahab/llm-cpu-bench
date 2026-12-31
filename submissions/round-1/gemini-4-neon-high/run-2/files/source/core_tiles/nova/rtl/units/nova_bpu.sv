`ifndef NOVA_BPU_SV
`define NOVA_BPU_SV
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "nova_pkg.vh"

// Branch Prediction Unit: GShare 2-bit PHT + PC-tagged BTB + Return Address Stack (RAS).
// Lookup is synchronous (1-cycle latency, matching F0->F1 BRAM I-cache lookup) so
// BTB/PHT map to BRAM/LUTRAM with zero combinational pressure on the fetch PC path.
module nova_bpu #(
    parameter int BHT_W     = core_uarch_pkg::BHT_INDEX_W,
    parameter int BTB_W     = core_uarch_pkg::BTB_INDEX_W,
    parameter int RAS_DEPTH = core_uarch_pkg::RAS_DEPTH
) (
    input  logic        clk,
    input  logic        n_rst,

    // F0 lookup request (registered to produce F1 prediction)
    input  logic        lookup_valid,
    input  logic [31:0] lookup_pc,

    // F1 prediction output
    output logic        pred_valid,
    output logic        pred_taken,
    output logic [31:0] pred_target,
    output logic [1:0]  pred_type,      // 00=cond, 01=jal, 10=call, 11=ret
    output logic [11:0] pred_ghr,

    // Update from Execute (resolved branch/jump)
    input  logic        upd_valid,
    input  logic [31:0] upd_pc,
    input  logic [31:0] upd_target,
    input  logic [31:0] upd_ret_addr,
    input  logic        upd_taken,
    input  logic        upd_is_cond,
    input  logic        upd_is_call,
    input  logic        upd_is_ret,
    input  logic        upd_mispredict,
    input  logic [11:0] upd_ghr
);
    localparam int BHT_ENTRIES = 1 << BHT_W;
    localparam int BTB_ENTRIES = 1 << BTB_W;
    localparam int BTB_TAG_W   = 32 - BTB_W - 1;
    localparam int RAS_PTR_W   = (RAS_DEPTH > 1) ? $clog2(RAS_DEPTH) : 1;

    // BTB entry: valid(1) + type(2) + tag(BTB_TAG_W) + target(31)
    localparam int BTB_ENTRY_W = 2 + BTB_TAG_W + 31;

    logic [BTB_ENTRIES-1:0] btb_valid;
    (* ram_style = "distributed" *) logic [BTB_ENTRY_W-1:0] btb_mem [0:BTB_ENTRIES-1];
    (* ram_style = "distributed" *) logic [1:0] pht_mem [0:BHT_ENTRIES-1];

    // Speculative Global History Register (GHR) and RAS.
    logic [11:0] ghr_r;
    logic [30:0] ras_mem [0:RAS_DEPTH-1];
    logic [RAS_PTR_W-1:0] ras_tos;

    // Lookup indices (F0)
    logic [BTB_W-1:0]     lkp_btb_idx;
    logic [BTB_TAG_W-1:0] lkp_btb_tag;
    logic [BHT_W-1:0]     lkp_pht_idx;

    assign lkp_btb_idx = lookup_pc[1 +: BTB_W];
    assign lkp_btb_tag = lookup_pc[31 -: BTB_TAG_W];
    assign lkp_pht_idx = lookup_pc[1 +: BHT_W] ^ ghr_r[BHT_W-1:0];

    // Update indices (EX)
    logic [BTB_W-1:0]     upd_btb_idx;
    logic [BTB_TAG_W-1:0] upd_btb_tag;
    logic [BHT_W-1:0]     upd_pht_idx;
    logic [1:0]           upd_type;
    logic [1:0]           old_cnt;
    logic [1:0]           new_cnt;

    assign upd_btb_idx = upd_pc[1 +: BTB_W];
    assign upd_btb_tag = upd_pc[31 -: BTB_TAG_W];
    assign upd_pht_idx = upd_pc[1 +: BHT_W] ^ upd_ghr[BHT_W-1:0];
    assign upd_type    = upd_is_ret  ? 2'b11 :
                         upd_is_call ? 2'b10 :
                         upd_is_cond ? 2'b00 : 2'b01;

    assign old_cnt = pht_mem[upd_pht_idx];
    always_comb begin
        if (upd_taken) begin
            new_cnt = (old_cnt == 2'b11) ? 2'b11 : (old_cnt + 2'b01);
        end
        else begin
            new_cnt = (old_cnt == 2'b00) ? 2'b00 : (old_cnt - 2'b01);
        end
    end

    // F0 -> F1 registered lookup results
    logic                 f1_valid;
    logic                 f1_btb_v;
    logic [BTB_TAG_W-1:0] f1_tag;
    logic [BTB_ENTRY_W-1:0] f1_btb_entry;
    logic [1:0]           f1_pht_cnt;
    logic [30:0]          f1_ras_top;
    logic [11:0]          f1_ghr;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f1_valid     <= 1'b0;
            f1_btb_v     <= 1'b0;
            f1_tag       <= '0;
            f1_btb_entry <= '0;
            f1_pht_cnt   <= 2'b01;
            f1_ras_top   <= '0;
            f1_ghr       <= 12'd0;
        end
        else begin
            f1_valid <= lookup_valid;
            if (lookup_valid) begin
                f1_btb_v     <= btb_valid[lkp_btb_idx];
                f1_tag       <= lkp_btb_tag;
                f1_btb_entry <= btb_mem[lkp_btb_idx];
                f1_pht_cnt   <= pht_mem[lkp_pht_idx];
                f1_ras_top   <= ras_mem[ras_tos];
                f1_ghr       <= ghr_r;
            end
        end
    end

    // Decode F1 BTB entry
    logic [1:0]           f1_entry_type;
    logic [BTB_TAG_W-1:0] f1_entry_tag;
    logic [30:0]          f1_entry_target;
    logic                 f1_hit;

    assign {f1_entry_type, f1_entry_tag, f1_entry_target} = f1_btb_entry;
    assign f1_hit      = f1_valid && f1_btb_v && (f1_entry_tag == f1_tag);
    assign pred_valid  = f1_hit;
    assign pred_type   = f1_entry_type;
    assign pred_taken  = f1_hit && ((f1_entry_type != 2'b00) || f1_pht_cnt[1]);
    assign pred_target = (f1_entry_type == 2'b11) ? {f1_ras_top, 1'b0} : {f1_entry_target, 1'b0};
    assign pred_ghr    = f1_ghr;

    // PHT initial state (weakly not-taken / alternating)
    initial begin
        for (int i = 0; i < BHT_ENTRIES; i++) begin
            pht_mem[i] = 2'b01;
        end
        for (int i = 0; i < BTB_ENTRIES; i++) begin
            btb_mem[i] = '0;
        end
    end

    // Table writes in a dedicated synchronous block so Vivado infers LUTRAM.
    always_ff @(posedge clk) begin
        if (upd_valid) begin
            if (upd_is_cond) begin
                pht_mem[upd_pht_idx] <= new_cnt;
            end
            if (upd_taken || !upd_is_cond) begin
                btb_mem[upd_btb_idx] <= {upd_type, upd_btb_tag, upd_target[31:1]};
            end
        end
    end

    // Valid bits, GHR and RAS updates
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            btb_valid <= '0;
            ghr_r     <= 12'd0;
            ras_tos   <= '0;
            for (int i = 0; i < RAS_DEPTH; i++) begin
                ras_mem[i] <= 31'd0;
            end
        end
        else begin
            if (upd_valid) begin
                // Install taken branches, JALs, calls, and returns in BTB.
                if (upd_taken || !upd_is_cond) begin
                    btb_valid[upd_btb_idx] <= 1'b1;
                end
                // Update GHR on branch resolution (or mispredict recovery).
                if (upd_mispredict) begin
                    ghr_r <= upd_is_cond ? {upd_ghr[10:0], upd_taken} : upd_ghr;
                end
                else if (upd_is_cond) begin
                    ghr_r <= {ghr_r[10:0], upd_taken};
                end
                // Maintain RAS on executed calls/returns.
                if (upd_is_call) begin
                    logic [RAS_PTR_W-1:0] next_tos;
                    next_tos = ras_tos + RAS_PTR_W'(1);
                    ras_tos  <= next_tos;
                    ras_mem[next_tos] <= upd_ret_addr[31:1];
                end
                else if (upd_is_ret) begin
                    ras_tos <= ras_tos - RAS_PTR_W'(1);
                end
            end
        end
    end
endmodule
`endif
