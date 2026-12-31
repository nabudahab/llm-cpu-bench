`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Branch predictor for 32-bit aligned instructions: Gshare BHT, PC-tagged
// BTB and 8-entry Return Address Stack (RAS).
// Lookup is combinational on fetch_pc (uses lut_ram for BTB/BHT), giving
// single-cycle zero-bubble taken predictions for branches, calls and returns.
// Updates and mispredict recovery occur on rising clk from EX resolution.
module vortex_bpred #(
    parameter int BTB_ENTRIES = core_uarch_pkg::BTB_ENTRIES,
    parameter int BHT_ENTRIES = core_uarch_pkg::BHT_ENTRIES
) (
    input  logic                       clk,
    input  logic                       n_rst,
    input  logic                       invalidate,

    // Fetch-stage prediction lookup (for a 64-bit aligned fetch packet or word PC).
    input  logic                       fetch_en,
    input  riscv_pkg::word_t           fetch_pc,
    output logic                       pred_taken,
    output logic                       pred_slot,   // 0 = low word, 1 = high word (for 2-wide)
    output riscv_pkg::word_t           pred_target,
    output core_uarch_pkg::bpred_meta_t pred_meta,

    // Execute-stage resolution / training.
    input  logic                       upd_valid,
    input  riscv_pkg::word_t           upd_pc,
    input  logic                       upd_is_cond,
    input  logic                       upd_is_call,
    input  logic                       upd_is_ret,
    input  logic                       upd_taken,
    input  riscv_pkg::word_t           upd_target,
    input  logic                       upd_mispredict,
    input  core_uarch_pkg::bpred_meta_t upd_meta
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    localparam int BTB_IDX_W = $clog2(BTB_ENTRIES);
    localparam int BHT_IDX_W = $clog2(BHT_ENTRIES);
    localparam int BTB_TAG_W = 32 - 3 - BTB_IDX_W;

    // BTB payload stored per 64-bit fetch block: tag, target[31:2], slot, flags.
    typedef struct packed {
        logic [BTB_TAG_W-1:0] tag;
        logic [29:0]          target_w;
        logic                 slot;
        logic                 is_cond;
        logic                 is_call;
        logic                 is_ret;
    } btb_entry_t;

    localparam int BTB_W = $bits(btb_entry_t);

    logic [BTB_ENTRIES-1:0] btb_valid;
    logic [BTB_IDX_W-1:0]   btb_ridx;
    logic [BTB_IDX_W-1:0]   btb_widx;
    btb_entry_t             btb_rdata;
    btb_entry_t             btb_wdata;
    logic                   btb_we;

    assign btb_ridx = fetch_pc[3 +: BTB_IDX_W];
    assign btb_widx = upd_pc[3 +: BTB_IDX_W];
    assign btb_we   = upd_valid && upd_taken;
    assign btb_wdata = '{
        tag:      upd_pc[31 -: BTB_TAG_W],
        target_w: upd_target[31:2],
        slot:     upd_pc[2],
        is_cond:  upd_is_cond,
        is_call:  upd_is_call,
        is_ret:   upd_is_ret
    };

    lut_ram #(.WIDTH(BTB_W), .ADDRESS_WIDTH(BTB_IDX_W), .READ_PORTS(1)) btb_ram (
        .clk(clk),
        .write_enable(btb_we),
        .write_address(btb_widx),
        .write_data(btb_wdata),
        .read_address(btb_ridx),
        .read_data(btb_rdata)
    );

    // Gshare 2-bit saturating counter table (2 read ports: lookup + RMW update).
    logic [9:0] ghr_r;
    logic [BHT_IDX_W-1:0] bht_ridx;
    logic [BHT_IDX_W-1:0] bht_widx;
    logic [1:0][1:0]      bht_rdata;
    logic [1:0]           bht_old_cnt;
    logic [1:0]           bht_new_cnt;
    logic                 bht_we;

    assign bht_ridx = fetch_pc[2 +: BHT_IDX_W] ^ BHT_IDX_W'(ghr_r);
    assign bht_widx = upd_pc[2 +: BHT_IDX_W] ^ BHT_IDX_W'(upd_meta.ghr);
    assign bht_we   = upd_valid && upd_is_cond;

    lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BHT_IDX_W), .READ_PORTS(2)) bht_ram (
        .clk(clk),
        .write_enable(bht_we),
        .write_address(bht_widx),
        .write_data(bht_new_cnt),
        .read_address({bht_widx, bht_ridx}),
        .read_data(bht_rdata)
    );

    // Store counter XOR 2'b10 so zero-initialized LUTRAM defaults to 2'b10 (weakly taken)
    // without an extra bht_init flip-flop array.
    assign bht_old_cnt = bht_rdata[1] ^ 2'b10;

    always_comb begin
        logic [1:0] next_cnt;
        if (upd_taken) begin
            next_cnt = (bht_old_cnt == 2'b11) ? 2'b11 : (bht_old_cnt + 2'd1);
        end
        else begin
            next_cnt = (bht_old_cnt == 2'b00) ? 2'b00 : (bht_old_cnt - 2'd1);
        end
        bht_new_cnt = next_cnt ^ 2'b10;
    end

    // 8-entry Return Address Stack (RAS) in compact lut_ram with 1-cycle staged
    // speculative push so icache tag-match (fetch_en) never drives RAMD32/WE.
    logic [2:0]  ras_tos;
    logic        ras_pend_we_r;
    logic [2:0]  ras_pend_addr_r;
    word_t       ras_pend_data_r;
    logic        ras_we;
    logic [2:0]  ras_waddr;
    word_t       ras_wdata;
    word_t       ras_ram_top;
    word_t       ras_top;

    // Prediction lookup.
    logic btb_hit;
    logic bht_dir;
    logic slot_eligible;

    // When fetch_pc[2]==1, slot 0 is before fetch_pc and cannot match.
    assign slot_eligible = !fetch_pc[2] || btb_rdata.slot;
    assign btb_hit = btb_valid[btb_ridx] && (btb_rdata.tag == fetch_pc[31 -: BTB_TAG_W]) && slot_eligible;
    assign bht_dir = ~bht_rdata[0][1];

    wire ras_mispred_call = upd_valid && upd_mispredict && upd_is_call;
    assign ras_we    = ras_mispred_call || ras_pend_we_r;
    assign ras_waddr = ras_mispred_call ? (upd_meta.ras_tos + 3'd1) : ras_pend_addr_r;
    assign ras_wdata = ras_mispred_call ? (upd_pc + 32'd4) : ras_pend_data_r;

    lut_ram #(
        .WIDTH(32),
        .ADDRESS_WIDTH(3),
        .READ_PORTS(1),
        .INITIAL_COUNT(8),
        .INITIAL_WORDS('0)
    ) ras_ram (
        .clk(clk),
        .write_enable(ras_we),
        .write_address(ras_waddr),
        .write_data(ras_wdata),
        .read_address({ras_tos}),
        .read_data({ras_ram_top})
    );

    assign ras_top = (ras_pend_we_r && (ras_tos == ras_pend_addr_r)) ? ras_pend_data_r : ras_ram_top;

    assign pred_taken  = btb_hit && (!btb_rdata.is_cond || bht_dir);
    assign pred_slot   = btb_rdata.slot;
    assign pred_target = btb_rdata.is_ret ? ras_top : {btb_rdata.target_w, 2'b00};
    assign pred_meta   = '{
        pred_taken:  pred_taken,
        pred_target: pred_target,
        ghr:         ghr_r,
        ras_tos:     ras_tos,
        btb_hit:     btb_hit
    };

    // Reset-free staged RAS push payload (no fetch_en on CE).
    always_ff @(posedge clk) begin
        ras_pend_addr_r <= ras_tos + 3'd1;
        ras_pend_data_r <= {fetch_pc[31:3], btb_rdata.slot, 2'b00} + 32'd4;
    end

    // Speculative GHR & RAS pointer updates, with exact rollback on mispredict.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            btb_valid     <= '0;
            ghr_r         <= 10'b0;
            ras_tos       <= 3'd0;
            ras_pend_we_r <= 1'b0;
        end
        else begin
            if (invalidate) begin
                btb_valid <= '0;
            end
            else if (btb_we) begin
                btb_valid[btb_widx] <= 1'b1;
            end

            if (upd_valid && upd_mispredict) begin
                ras_pend_we_r <= 1'b0;
                // Recover GHR and RAS pointer from the resolving branch's metadata.
                if (upd_is_cond) begin
                    ghr_r <= {upd_meta.ghr[8:0], upd_taken};
                end
                else begin
                    ghr_r <= upd_meta.ghr;
                end

                if (upd_is_call) begin
                    ras_tos <= upd_meta.ras_tos + 3'd1;
                end
                else if (upd_is_ret) begin
                    ras_tos <= upd_meta.ras_tos - 3'd1;
                end
                else begin
                    ras_tos <= upd_meta.ras_tos;
                end
            end
            else if (fetch_en && btb_hit) begin
                ras_pend_we_r <= btb_rdata.is_call;
                if (btb_rdata.is_cond) begin
                    ghr_r <= {ghr_r[8:0], pred_taken};
                end
                if (btb_rdata.is_call) begin
                    ras_tos <= ras_tos + 3'd1;
                end
                else if (btb_rdata.is_ret) begin
                    ras_tos <= ras_tos - 3'd1;
                end
            end
            else begin
                ras_pend_we_r <= 1'b0;
            end
        end
    end
endmodule
