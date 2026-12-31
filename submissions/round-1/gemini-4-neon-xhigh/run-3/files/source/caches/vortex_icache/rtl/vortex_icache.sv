`include "vortex_bus_pkg.vh"

// Parameterized 32-byte-line L1 instruction cache for Vortex cores.
// Default 32 KiB 2-way (SETS=512, WAYS=2) uses 8 RAMB36E1 data + 1 RAMB36E1 tag.
//
// Valid & 6-bit invalidation epoch live directly inside the Tag BRAM (0 FFs,
// 0 large mux trees): FENCE.I (inv_all) completes in 1 single cycle by bumping
// epoch_r (only running a 512-cycle clear sweep on reset or every 63rd FENCE.I).
// PLRU lives in distributed LUTRAM.
module vortex_icache #(
    parameter int SETS = 512,
    parameter int WAYS = 2,
    localparam int IDX_W = (SETS > 1) ? $clog2(SETS) : 1,
    localparam int TAG_W = 32 - IDX_W - 5,
    localparam int WAY_W = (WAYS > 1) ? $clog2(WAYS) : 1
) (
    input  logic         clk,
    input  logic         n_rst,

    // Core fetch interface
    input  logic         cpu_req_valid,
    input  logic [31:0]  cpu_req_pc,
    input  logic         cpu_stall,      // Hold current F1 response/BRAM outputs
    input  logic         cpu_flush,      // Discard F1 / abort delivery of in-flight miss
    input  logic         inv_all,        // 1-cycle epoch invalidation (FENCE.I)

    output logic         cpu_req_ready,
    output logic         cpu_resp_valid,
    output logic [31:0]  cpu_resp_pc,
    output logic [127:0] cpu_resp_data,      // Up to 8 halfwords starting at cpu_resp_pc
    output logic [3:0]   cpu_resp_halfwords, // Valid halfwords in cpu_resp_data (1..8)
    output logic         cpu_resp_err,
    output logic         busy,               // Miss/clear FSM active (core must hold F0)

    // Tile bus interface (master side -> tile arbiter)
    output logic         bus_req_valid,
    output logic [31:0]  bus_req_addr,
    input  logic         bus_resp_valid,
    input  logic [255:0] bus_resp_data,
    input  logic         bus_resp_err
);
    import vortex_bus_pkg::*;

    localparam int EPOCH_W   = 6;
    localparam int TAG_MEM_W = TAG_W + EPOCH_W + 1; // {valid, epoch[5:0], tag}

    typedef enum logic [1:0] {
        IC_CLEAR       = 2'd0, // Post-reset / epoch-wrap tag BRAM clear (SETS cycles)
        IC_IDLE        = 2'd1,
        IC_MISS_WAIT   = 2'd2,
        IC_REFILL_RESP = 2'd3
    } ic_state_t;

    ic_state_t            state;
    logic [IDX_W-1:0]     clr_idx_r;
    logic [EPOCH_W-1:0]   epoch_r;
    logic                 f1_valid_r;
    logic [31:0]          f1_pc_r;
    logic [31:0]          miss_pc_r;
    logic [WAY_W-1:0]     miss_way_r;
    logic                 miss_aborted_r;
    logic                 miss_inv_r;
    logic [255:0]         refill_line_r;
    logic                 refill_err_r;

    // 2-way PLRU in distributed LUTRAM (omitted for direct-mapped WAYS == 1)
    logic                 plru_we;
    logic [IDX_W-1:0]     plru_widx;
    logic                 plru_wval;
    logic                 plru_f1_bit;
    logic [IDX_W-1:0]     f1_idx;

    generate
        if (WAYS > 1) begin : g_plru
            (* ram_style = "distributed" *)
            logic plru_mem [SETS];
`ifndef SYNTHESIS
            initial begin
                for (int i = 0; i < SETS; i++) begin
                    plru_mem[i] = 1'b0;
                end
            end
`endif
            always_ff @(posedge clk) begin
                if (plru_we) begin
                    plru_mem[plru_widx] <= plru_wval;
                end
            end
            assign plru_f1_bit = plru_mem[f1_idx];
        end
        else begin : g_no_plru
            assign plru_f1_bit = 1'b0;
        end
    endgenerate

    // Tag (with embedded valid + epoch) and Data BRAMs
    logic [TAG_MEM_W-1:0] tag_rdata [WAYS];
    logic [255:0]         data_rdata [WAYS];

    logic                 rd_en;
    logic [IDX_W-1:0]     rd_idx;
    logic [WAYS-1:0]      tag_wr_way_en;
    logic [WAYS-1:0]      data_wr_way_en;
    logic [IDX_W-1:0]     wr_idx;
    logic [TAG_MEM_W-1:0] wr_tag_word;

    assign cpu_req_ready = (state == IC_IDLE) && !cpu_stall && !inv_all && (!(f1_valid_r && !f1_hit) || cpu_flush);
    // Read arrays unconditionally in IC_IDLE when unstalled (no writes occur in IC_IDLE);
    // decouples BRAM ENARDEN from cpu_req_valid, cpu_flush, inv_all and f1_hit.
    assign rd_en         = (state == IC_IDLE) && !cpu_stall;
    assign rd_idx        = cpu_req_pc[5 +: IDX_W];

    assign wr_idx      = (state == IC_CLEAR) ? clr_idx_r : miss_pc_r[5 +: IDX_W];
    assign wr_tag_word = (state == IC_CLEAR) ? '0 : {1'b1, epoch_r, miss_pc_r[5 + IDX_W +: TAG_W]};

    always_comb begin
        tag_wr_way_en  = '0;
        data_wr_way_en = '0;
        if (state == IC_CLEAR) begin
            tag_wr_way_en = {WAYS{1'b1}};
        end
        else if ((state == IC_REFILL_RESP) && !refill_err_r && !inv_all) begin
            tag_wr_way_en[miss_way_r]  = 1'b1;
            data_wr_way_en[miss_way_r] = 1'b1;
        end
    end

    for (genvar w = 0; w < WAYS; w++) begin : g_way
        (* ram_style = "block" *)
        logic [TAG_MEM_W-1:0] tag_mem [SETS];

        always @(posedge clk) begin
            if (tag_wr_way_en[w]) begin
                tag_mem[wr_idx] <= wr_tag_word;
            end
            if (rd_en) begin
                tag_rdata[w] <= tag_mem[rd_idx];
            end
        end

        for (genvar s = 0; s < 8; s++) begin : g_slice
            (* ram_style = "block" *)
            logic [31:0] data_mem [SETS];

            always @(posedge clk) begin
                if (data_wr_way_en[w]) begin
                    data_mem[wr_idx] <= refill_line_r[32*s +: 32];
                end
                if (rd_en) begin
                    data_rdata[w][32*s +: 32] <= data_mem[rd_idx];
                end
            end
        end
    end

    // F1 tag match and way mux
    logic [TAG_W-1:0]  f1_tag;
    logic [WAYS-1:0]   way_valid;
    logic [WAYS-1:0]   way_hit;
    logic              f1_hit;
    logic [WAY_W-1:0]  hit_way;
    logic [255:0]      hit_line;
    logic [WAY_W-1:0]  victim_way;

    assign f1_idx = f1_pc_r[5 +: IDX_W];
    assign f1_tag = f1_pc_r[5 + IDX_W +: TAG_W];

    always_comb begin
        f1_hit   = 1'b0;
        hit_way  = '0;
        hit_line = '0;
        for (int w = 0; w < WAYS; w++) begin
            way_valid[w] = tag_rdata[w][TAG_W + EPOCH_W] && (tag_rdata[w][TAG_W +: EPOCH_W] == epoch_r);
            way_hit[w]   = way_valid[w] && (tag_rdata[w][TAG_W-1:0] == f1_tag);
            if (way_hit[w]) begin
                f1_hit   = 1'b1;
                hit_way  = WAY_W'(w);
                hit_line = data_rdata[w];
            end
        end

        // Prefer invalid/stale-epoch way, else PLRU victim
        victim_way = (WAYS > 1) ? WAY_W'(plru_f1_bit) : '0;
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (!way_valid[w]) begin
                victim_way = WAY_W'(w);
            end
        end
    end

    // PLRU write control
    always_comb begin
        plru_we   = 1'b0;
        plru_widx = f1_idx;
        plru_wval = 1'b0;
        if (WAYS > 1) begin
            if ((state == IC_IDLE) && !inv_all && !cpu_flush && !cpu_stall && f1_valid_r && f1_hit) begin
                plru_we   = 1'b1;
                plru_widx = f1_idx;
                plru_wval = ~hit_way[0];
            end
            else if ((state == IC_REFILL_RESP) && !refill_err_r && !inv_all) begin
                plru_we   = 1'b1;
                plru_widx = wr_idx;
                plru_wval = ~miss_way_r[0];
            end
        end
    end

    // Extract 128-bit window starting at selected PC's halfword offset
    logic [31:0]  out_pc;
    logic [255:0] out_line;
    logic [3:0]   hw_off;
    logic [4:0]   rem_hw;
    logic [127:0] extracted_data;

    assign out_pc   = (state == IC_REFILL_RESP) ? miss_pc_r : f1_pc_r;
    assign out_line = (state == IC_REFILL_RESP) ? refill_line_r : hit_line;
    assign hw_off   = out_pc[4:1];
    assign rem_hw   = 5'd16 - {1'b0, hw_off};

    always_comb begin
        logic [255:0] shifted;
        shifted        = out_line >> ({hw_off, 4'b0000});
        extracted_data = shifted[127:0];
    end

    assign cpu_resp_pc        = out_pc;
    assign cpu_resp_data      = extracted_data;
    assign cpu_resp_halfwords = (rem_hw > 5'd8) ? 4'd8 : rem_hw[3:0];

    always_comb begin
        cpu_resp_valid = 1'b0;
        cpu_resp_err   = 1'b0;
        if (state == IC_IDLE) begin
            if (f1_valid_r && f1_hit && !cpu_flush && !inv_all) begin
                cpu_resp_valid = 1'b1;
            end
        end
        else if (state == IC_REFILL_RESP) begin
            if (!cpu_flush && !inv_all) begin
                cpu_resp_valid = 1'b1;
                cpu_resp_err   = refill_err_r;
            end
        end
    end

    assign busy          = (state != IC_IDLE) || (f1_valid_r && !f1_hit && !cpu_flush && !inv_all);
    assign bus_req_valid = (state == IC_MISS_WAIT);
    assign bus_req_addr  = {miss_pc_r[31:5], 5'd0};

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state          <= IC_CLEAR;
            clr_idx_r      <= '0;
            epoch_r        <= EPOCH_W'(1);
            f1_valid_r     <= 1'b0;
            f1_pc_r        <= 32'd0;
            miss_pc_r      <= 32'd0;
            miss_way_r     <= '0;
            miss_aborted_r <= 1'b0;
            miss_inv_r     <= 1'b0;
            refill_line_r  <= '0;
            refill_err_r   <= 1'b0;
        end
        else begin
            if (inv_all && (state != IC_CLEAR)) begin
                if (epoch_r == {EPOCH_W{1'b1}}) begin
                    epoch_r   <= EPOCH_W'(1);
                    clr_idx_r <= '0;
                end
                else begin
                    epoch_r <= epoch_r + EPOCH_W'(1);
                end
            end

            case (state)
                IC_CLEAR: begin
                    f1_valid_r <= 1'b0;
                    if (clr_idx_r == IDX_W'(SETS - 1)) begin
                        state <= IC_IDLE;
                    end
                    else begin
                        clr_idx_r <= clr_idx_r + IDX_W'(1);
                    end
                end

                IC_IDLE: begin
                    if (inv_all && (epoch_r == {EPOCH_W{1'b1}})) begin
                        f1_valid_r <= 1'b0;
                        state      <= IC_CLEAR;
                    end
                    else if (inv_all) begin
                        f1_valid_r <= 1'b0;
                    end
                    else if (cpu_flush) begin
                        f1_valid_r <= cpu_req_valid && !cpu_stall;
                        f1_pc_r    <= cpu_req_pc;
                    end
                    else if (f1_valid_r && !f1_hit) begin
                        // Trigger 256-bit line refill
                        miss_pc_r      <= f1_pc_r;
                        miss_way_r     <= victim_way;
                        miss_aborted_r <= 1'b0;
                        miss_inv_r     <= 1'b0;
                        f1_valid_r     <= 1'b0;
                        state          <= IC_MISS_WAIT;
                    end
                    else if (!cpu_stall) begin
                        f1_valid_r <= cpu_req_valid;
                        f1_pc_r    <= cpu_req_pc;
                    end
                end

                IC_MISS_WAIT: begin
                    if (cpu_flush) begin
                        miss_aborted_r <= 1'b1;
                    end
                    if (inv_all) begin
                        miss_inv_r <= 1'b1;
                    end
                    if (bus_resp_valid) begin
                        if (miss_inv_r && (epoch_r == EPOCH_W'(1))) begin
                            // Epoch wrapped while waiting for miss: finish clear
                            clr_idx_r <= '0;
                            state     <= IC_CLEAR;
                        end
                        else if (miss_aborted_r || cpu_flush || miss_inv_r || inv_all) begin
                            state <= IC_IDLE;
                        end
                        else begin
                            refill_line_r <= bus_resp_data;
                            refill_err_r  <= bus_resp_err;
                            state         <= IC_REFILL_RESP;
                        end
                    end
                end

                IC_REFILL_RESP: begin
                    if (inv_all && (epoch_r == {EPOCH_W{1'b1}})) begin
                        state <= IC_CLEAR;
                    end
                    else if (cpu_flush || inv_all || !cpu_stall) begin
                        state <= IC_IDLE;
                    end
                end

                default: begin
                    state <= IC_IDLE;
                end
            endcase
        end
    end
endmodule
