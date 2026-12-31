// Gshare branch predictor with PC-tagged BTB and Return Address Stack (RAS).
// Lookup is synchronous on IF1->IF2 (1 cycle) to map cleanly to BRAM/LUTRAM
// and keep the fetch critical path short.
module apex_bpred #(
    parameter int BHT_BITS = 10, // 1024-entry 2-bit gshare BHT
    parameter int BTB_BITS = 8,  // 256-entry direct-mapped PC-tagged BTB
    parameter int RAS_DEPTH = 8  // 8-entry return address stack
) (
    input  logic        clk,
    input  logic        n_rst,

    // Lookup (IF1 -> IF2)
    input  logic        lookup_en,
    input  logic [31:0] lookup_pc,
    output logic        pred_taken,
    output logic [31:0] pred_target,
    output logic [BHT_BITS-1:0] pred_ghr,

    // Resolution / training (from EX)
    input  logic        upd_en,
    input  logic [31:0] upd_pc,
    input  logic        upd_is_cond,
    input  logic        upd_is_call,
    input  logic        upd_is_ret,
    input  logic        upd_is_uncond,
    input  logic        upd_taken,
    input  logic [31:0] upd_target,
    input  logic [BHT_BITS-1:0] upd_ghr
);
    localparam int BHT_ENTRIES = 1 << BHT_BITS;
    localparam int BTB_ENTRIES = 1 << BTB_BITS;
    localparam int TAG_W       = 32 - BTB_BITS - 2;
    localparam int RAS_PTR_W   = $clog2(RAS_DEPTH);

    // Gshare history + BHT (2-bit saturating counters)
    logic [BHT_BITS-1:0] ghr;
    (* ram_style = "distributed" *) logic [1:0] bht [0:BHT_ENTRIES-1];
    logic [1:0] bht_q;
    logic [BHT_BITS-1:0] ghr_q;

    // BTB arrays
    (* ram_style = "distributed" *) logic [TAG_W-1:0] btb_tag    [0:BTB_ENTRIES-1];
    (* ram_style = "distributed" *) logic [29:0]      btb_target [0:BTB_ENTRIES-1];
    (* ram_style = "distributed" *) logic [1:0]       btb_kind   [0:BTB_ENTRIES-1]; // 0=cond, 1=uncond, 2=ret, 3=call
    logic [BTB_ENTRIES-1:0] btb_valid;

    logic [TAG_W-1:0] btb_tag_q;
    logic [29:0]      btb_target_q;
    logic [1:0]       btb_kind_q;
    logic             btb_valid_q;
    logic [31:0]      pc_q;

    // RAS
    logic [31:0] ras [0:RAS_DEPTH-1];
    logic [RAS_PTR_W-1:0] ras_ptr;
    logic [31:0] ras_top_q;

    wire [BHT_BITS-1:0] bht_ridx = lookup_pc[BHT_BITS+1:2] ^ ghr;
    wire [BHT_BITS-1:0] bht_widx = upd_pc[BHT_BITS+1:2]    ^ upd_ghr;
    wire [BTB_BITS-1:0] btb_ridx = lookup_pc[BTB_BITS+1:2];
    wire [BTB_BITS-1:0] btb_widx = upd_pc[BTB_BITS+1:2];

    initial begin
        for (int i = 0; i < BHT_ENTRIES; i++) bht[i] = 2'b01; // weakly not taken
        for (int i = 0; i < BTB_ENTRIES; i++) begin
            btb_tag[i]    = '0;
            btb_target[i] = '0;
            btb_kind[i]   = '0;
        end
    end

    // Keep distributed RAM writes in a reset-free process so Vivado infers LUTRAM cleanly.
    always_ff @(posedge clk) begin
        if (upd_en) begin
            if (upd_is_cond) begin
                if (upd_taken && bht[bht_widx] != 2'b11) begin
                    bht[bht_widx] <= bht[bht_widx] + 2'd1;
                end
                else if (!upd_taken && bht[bht_widx] != 2'b00) begin
                    bht[bht_widx] <= bht[bht_widx] - 2'd1;
                end
            end

            if (upd_taken || upd_is_uncond || upd_is_call || upd_is_ret) begin
                btb_tag[btb_widx]    <= upd_pc[31 -: TAG_W];
                btb_target[btb_widx] <= upd_target[31:2];
                btb_kind[btb_widx]   <= upd_is_call   ? 2'd3 :
                                        upd_is_ret    ? 2'd2 :
                                        upd_is_uncond ? 2'd1 : 2'd0;
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ghr         <= '0;
            ghr_q       <= '0;
            bht_q       <= 2'b01;
            btb_valid   <= '0;
            btb_valid_q <= 1'b0;
            btb_tag_q   <= '0;
            btb_target_q<= '0;
            btb_kind_q  <= '0;
            pc_q        <= '0;
            ras_ptr     <= '0;
            ras_top_q   <= '0;
            for (int i = 0; i < RAS_DEPTH; i++) ras[i] <= '0;
        end
        else begin
            if (lookup_en) begin
                bht_q        <= bht[bht_ridx];
                ghr_q        <= ghr;
                btb_valid_q  <= btb_valid[btb_ridx];
                btb_tag_q    <= btb_tag[btb_ridx];
                btb_target_q <= btb_target[btb_ridx];
                btb_kind_q   <= btb_kind[btb_ridx];
                pc_q         <= lookup_pc;
                ras_top_q    <= ras[ras_ptr - 1'b1];
            end

            if (upd_en) begin
                // Update GHR on conditional branches
                if (upd_is_cond) begin
                    ghr <= {upd_ghr[BHT_BITS-2:0], upd_taken};
                end

                // Update BTB valid on taken branches and all jumps/calls/rets
                if (upd_taken || upd_is_uncond || upd_is_call || upd_is_ret) begin
                    btb_valid[btb_widx]  <= 1'b1;
                end

                // Update RAS on resolved calls / returns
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

    wire btb_hit = btb_valid_q && (btb_tag_q == pc_q[31 -: TAG_W]);
    assign pred_ghr = ghr_q;

    always_comb begin
        pred_taken  = 1'b0;
        pred_target = {btb_target_q, 2'b00};
        if (btb_hit) begin
            case (btb_kind_q)
                2'd0: pred_taken = bht_q[1]; // conditional branch: gshare direction
                2'd1: pred_taken = 1'b1;     // unconditional jump
                2'd2: begin                  // return: use RAS
                    pred_taken  = 1'b1;
                    pred_target = ras_top_q;
                end
                2'd3: pred_taken = 1'b1;     // call
            endcase
        end
    end
endmodule
