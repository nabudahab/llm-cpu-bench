// Dual-fetch-bundle gshare branch predictor with PC-tagged BTB and RAS.
// Indexed by 8-byte aligned bundle address (pair_pc = {pc[31:3], 3'b000}).
// Predicts at most one branch/jump per 64-bit pair, identifying which slot
// (0 = low word, 1 = high word) redirects control flow.
// Uses pure 1R1W SDP BRAM arrays (reset-free always_ff) so Vivado infers
// RAMB18E1/RAMB36E1 with zero distributed-RAM or flip-flop mux explosions.
module apex_bpred_dual #(
    parameter int BHT_BITS  = 11, // 2048-entry 2-bit gshare BHT
    parameter int BTB_BITS  = 10, // 1024-entry direct-mapped PC-tagged BTB
    parameter int RAS_DEPTH = 16  // 16-entry return address stack
) (
    input  logic        clk,
    input  logic        n_rst,

    // Lookup (IF1 -> IF2)
    input  logic        lookup_en,
    input  logic [31:0] lookup_pc,       // byte PC (bit 2 indicates odd entry)
    output logic        pred_taken,
    output logic        pred_slot,       // 0 = low word, 1 = high word
    output logic [31:0] pred_target,
    output logic [BHT_BITS-1:0] pred_ghr,
    output logic [1:0]  pred_cnt,

    // Training (from EX)
    input  logic        upd_en,
    input  logic [31:0] upd_pc,
    input  logic        upd_is_cond,
    input  logic        upd_is_call,
    input  logic        upd_is_ret,
    input  logic        upd_is_uncond,
    input  logic        upd_taken,
    input  logic [31:0] upd_target,
    input  logic [BHT_BITS-1:0] upd_ghr,
    input  logic [1:0]  upd_cnt
);
    localparam int BHT_ENTRIES = 1 << BHT_BITS;
    localparam int BTB_ENTRIES = 1 << BTB_BITS;
    localparam int TAG_W       = 32 - BTB_BITS - 3; // tag of {pc[31:3]}
    localparam int BTB_ROW_W   = 1 + TAG_W + 30 + 2 + 1; // {valid, tag, target, kind, slot}
    localparam int RAS_PTR_W   = $clog2(RAS_DEPTH);

    logic [BHT_BITS-1:0] ghr;
    logic [BHT_BITS-1:0] ghr_q;

    (* ram_style = "block" *) logic [1:0]           bht     [0:BHT_ENTRIES-1];
    (* ram_style = "block" *) logic [BTB_ROW_W-1:0] btb_ram [0:BTB_ENTRIES-1];
    logic                btb_rst_active;
    logic [BTB_BITS-1:0] btb_rst_idx;

    logic [1:0]           bht_q;
    logic [BTB_ROW_W-1:0] btb_row_q;
    logic [31:0]          pc_q;

    logic [31:0]          ras [0:RAS_DEPTH-1];
    logic [RAS_PTR_W-1:0] ras_ptr;
    logic [31:0]          ras_top_q;

    wire [BHT_BITS-1:0] bht_ridx = lookup_pc[BHT_BITS+1:2] ^ ghr;
    wire [BHT_BITS-1:0] bht_widx = upd_pc[BHT_BITS+1:2]    ^ upd_ghr;
    wire [BTB_BITS-1:0] btb_ridx = lookup_pc[BTB_BITS+2:3];
    wire [BTB_BITS-1:0] btb_widx = upd_pc[BTB_BITS+2:3];

    wire [1:0] upd_cnt_next = upd_taken
                            ? ((upd_cnt == 2'b11) ? 2'b11 : (upd_cnt + 2'd1))
                            : ((upd_cnt == 2'b00) ? 2'b00 : (upd_cnt - 2'd1));
    wire [1:0] upd_kind = upd_is_call   ? 2'd3 :
                          upd_is_ret    ? 2'd2 :
                          upd_is_uncond ? 2'd1 : 2'd0;
    wire [BTB_ROW_W-1:0] btb_wrow = {1'b1, upd_pc[31 -: TAG_W], upd_target[31:2], upd_kind, upd_pc[2]};
    wire btb_we = btb_rst_active || (upd_en && (upd_taken || upd_is_uncond || upd_is_call || upd_is_ret));
    wire [BTB_BITS-1:0]  btb_waddr_mux = btb_rst_active ? btb_rst_idx : btb_widx;
    wire [BTB_ROW_W-1:0] btb_wrow_mux  = btb_rst_active ? '0 : btb_wrow;

    initial begin
        for (int i = 0; i < BHT_ENTRIES; i++) begin
            bht[i] = 2'b01;
        end
        for (int i = 0; i < BTB_ENTRIES; i++) begin
            btb_ram[i] = '0;
        end
    end

    // Reset-free SDP RAM blocks (1 read + 1 write) infer RAMB18E1/RAMB36E1 cleanly.
    always_ff @(posedge clk) begin
        if (upd_en && upd_is_cond) begin
            bht[bht_widx] <= upd_cnt_next;
        end
        if (lookup_en) begin
            bht_q <= bht[bht_ridx];
        end
    end

    always_ff @(posedge clk) begin
        if (btb_we) begin
            btb_ram[btb_waddr_mux] <= btb_wrow_mux;
        end
        if (lookup_en) begin
            btb_row_q <= btb_ram[btb_ridx];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ghr            <= '0;
            ghr_q          <= '0;
            btb_rst_active <= 1'b1;
            btb_rst_idx    <= '0;
            pc_q           <= '0;
            ras_ptr        <= '0;
            ras_top_q      <= '0;
            for (int i = 0; i < RAS_DEPTH; i++) begin
                ras[i] <= '0;
            end
        end
        else begin
            if (btb_rst_active) begin
                if (btb_rst_idx == BTB_BITS'(BTB_ENTRIES - 1)) begin
                    btb_rst_active <= 1'b0;
                    btb_rst_idx    <= '0;
                end
                else begin
                    btb_rst_idx <= btb_rst_idx + 1'b1;
                end
            end

            if (lookup_en) begin
                ghr_q     <= ghr;
                pc_q      <= lookup_pc;
                ras_top_q <= ras[ras_ptr - 1'b1];
            end

            if (upd_en) begin
                if (upd_is_cond) begin
                    ghr <= {upd_ghr[BHT_BITS-2:0], upd_taken};
                end

                if (upd_is_call && upd_taken) begin
                    ras[ras_ptr] <= upd_pc + 32'd4;
                    ras_ptr      <= ras_ptr + 1'b1;
                end
                else if (upd_is_ret && upd_taken) begin
                    ras_ptr <= ras_ptr - 1'b1;
                end
            end
        end
    end

    wire             btb_valid_q  = btb_row_q[BTB_ROW_W-1];
    wire [TAG_W-1:0] btb_tag_q    = btb_row_q[BTB_ROW_W-2 -: TAG_W];
    wire [29:0]      btb_target_q = btb_row_q[32:3];
    wire [1:0]       btb_kind_q   = btb_row_q[2:1];
    wire             btb_slot_q   = btb_row_q[0];

    // Suppress slot-0 prediction when entering the bundle at the odd word (pc_q[2] == 1).
    wire btb_hit = !btb_rst_active && btb_valid_q && (btb_tag_q == pc_q[31 -: TAG_W]) && !(pc_q[2] && !btb_slot_q);
    assign pred_ghr  = ghr_q;
    assign pred_cnt  = bht_q;
    assign pred_slot = btb_slot_q;

    always_comb begin
        pred_taken  = 1'b0;
        pred_target = {btb_target_q, 2'b00};
        if (btb_hit) begin
            case (btb_kind_q)
                2'd0: pred_taken = bht_q[1];
                2'd1: pred_taken = 1'b1;
                2'd2: begin
                    pred_taken  = 1'b1;
                    pred_target = ras_top_q;
                end
                2'd3: pred_taken = 1'b1;
            endcase
        end
    end
endmodule
