`ifndef APEX_ICACHE_SV
`define APEX_ICACHE_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "cache_fabric_if.vh"

// 2-way set-associative BRAM instruction cache delivering 64-bit aligned fetch
// packets (up to 4 compressed or 2 full instructions per cycle).
// Line size tracks coherence_pkg::LINE_BYTES (16, 32 or 64 bytes).
// Synchronous 1-cycle hit latency: drive req_valid/req_addr on cycle T; hit,
// data and access_fault are valid on cycle T+1. On a miss, holds resp_valid=0
// while streaming the line from cache_fabric_if.icache, then completes the
// lookup on the cycle after the last refill beat.
// Supports invalidate (for FENCE.I) and redirect cancellation cleanly.
module apex_icache #(
    parameter int SETS = 256 // 256 sets x 2 ways x LINE_BYTES (e.g. 16 KiB @ 32B)
) (
    input  logic        clk,
    input  logic        n_rst,
    // Core fetch interface
    input  logic        req_valid,
    output logic        req_ready,
    input  logic [31:0] req_addr,     // 8-byte aligned fetch address
    input  logic        req_cancel,   // Redirect cancels both S0 and S1 lookup
    input  logic        req_cancel_s0,// Frontend cancels only new S0 lookup (no loop to resp_valid)
    output logic        resp_valid,
    output logic [63:0] resp_data,
    output logic        resp_fault,
    // FENCE.I invalidation handshake
    input  logic        invalidate,
    output logic        invalidate_done,
    // Fabric instruction channel
    cache_fabric_if.icache bus
);
    import memory_bus_pkg::*;
    import coherence_pkg::*;

    localparam int WAYS         = 2;
    localparam int INDEX_W      = $clog2(SETS);
    localparam int OFFSET_W     = LINE_OFFSET_W;
    localparam int BEAT_OFF_W   = OFFSET_W - 3; // beats per line = 2**BEAT_OFF_W
    localparam int TAG_W        = 32 - INDEX_W - OFFSET_W;
    localparam int DATA_WORDS   = SETS * LINE_BEATS;
    localparam int DATA_ADDR_W  = INDEX_W + BEAT_OFF_W;

    typedef enum logic [2:0] {
        IC_INIT,
        IC_IDLE,
        IC_FILL,
        IC_REPLAY,
        IC_FAULT,
        IC_INV
    } ic_state_t;

    ic_state_t state;

    // Metadata in 1R1W LUTRAM ({valid_w1, valid_w0, lru}), cleared in IC_INIT/IC_INV.
    logic [INDEX_W-1:0] inv_idx;
    logic               meta_we;
    logic [INDEX_W-1:0] meta_waddr;
    logic [2:0]         meta_wdata;
    logic [2:0]         meta_rdata;
    logic               s1_val_w0;
    logic               s1_val_w1;
    logic               s1_lru;

    // Lookup pipeline registers (registered on req_valid in IC_IDLE / IC_REPLAY).
    logic        s1_valid;
    logic [31:0] s1_addr;
    logic [INDEX_W-1:0] s1_idx;
    logic [TAG_W-1:0]   s1_tag;

    // Fill state registers.
    logic [31:0]        fill_line_addr;
    logic [INDEX_W-1:0] fill_idx;
    logic [TAG_W-1:0]   fill_tag;
    logic               fill_way;
    line_beat_t         fill_beat;
    logic               fill_pending_inv;
    logic [31:0]        replay_addr; // Original requested address when miss started
    logic               replay_cancelled;

    // BRAM read/write signals.
    logic               ram_read_en;
    logic [INDEX_W-1:0] ram_read_idx;
    logic [DATA_ADDR_W-1:0] ram_read_data_addr;

    logic               fill_beat_ok;
    logic               fill_last_beat;
    logic               we_w0;
    logic               we_w1;
    logic [DATA_ADDR_W-1:0] fill_data_addr;

    logic [TAG_W-1:0]   tag_out_w0;
    logic [TAG_W-1:0]   tag_out_w1;
    logic [63:0]        data_out_w0;
    logic [63:0]        data_out_w1;

    assign fill_beat_ok   = (state == IC_FILL) && !bus.instruction_wait && !bus.instruction_error;
    assign fill_last_beat = (fill_beat == line_beat_t'(LINE_BEATS - 1));
    assign we_w0          = fill_beat_ok && !fill_way;
    assign we_w1          = fill_beat_ok && fill_way;
    assign fill_data_addr = {fill_idx, fill_beat};

    // During IC_REPLAY we re-read the newly filled line for replay_addr.
    assign ram_read_en        = (state == IC_REPLAY) || (state == IC_IDLE && req_valid && !invalidate);
    assign ram_read_idx       = (state == IC_REPLAY) ? replay_addr[OFFSET_W +: INDEX_W]
                                                     : req_addr[OFFSET_W +: INDEX_W];
    assign ram_read_data_addr = (state == IC_REPLAY) ? replay_addr[3 +: DATA_ADDR_W]
                                                     : req_addr[3 +: DATA_ADDR_W];

    // Tag BRAMs (2 ways, 1 BRAM18/36 total).
    block_ram #(.WIDTH(TAG_W), .WORDS(SETS), .READ_PORTS(1), .WRITE_LANES(1)) tag_ram_0 (
        .clk(clk),
        .write_enable(we_w0 && fill_last_beat),
        .write_address(fill_idx),
        .write_data(fill_tag),
        .read_enable(ram_read_en),
        .read_address(ram_read_idx),
        .read_data(tag_out_w0)
    );

    block_ram #(.WIDTH(TAG_W), .WORDS(SETS), .READ_PORTS(1), .WRITE_LANES(1)) tag_ram_1 (
        .clk(clk),
        .write_enable(we_w1 && fill_last_beat),
        .write_address(fill_idx),
        .write_data(fill_tag),
        .read_enable(ram_read_en),
        .read_address(ram_read_idx),
        .read_data(tag_out_w1)
    );

    // Data BRAMs (64-bit wide per way).
    block_ram #(.WIDTH(64), .WORDS(DATA_WORDS), .READ_PORTS(1), .WRITE_LANES(1)) data_ram_0 (
        .clk(clk),
        .write_enable(we_w0),
        .write_address(fill_data_addr),
        .write_data(bus.instruction_data),
        .read_enable(ram_read_en),
        .read_address(ram_read_data_addr),
        .read_data(data_out_w0)
    );

    block_ram #(.WIDTH(64), .WORDS(DATA_WORDS), .READ_PORTS(1), .WRITE_LANES(1)) data_ram_1 (
        .clk(clk),
        .write_enable(we_w1),
        .write_address(fill_data_addr),
        .write_data(bus.instruction_data),
        .read_enable(ram_read_en),
        .read_address(ram_read_data_addr),
        .read_data(data_out_w1)
    );

    lut_ram #(.WIDTH(3), .ADDRESS_WIDTH(INDEX_W)) meta_ram (
        .clk(clk),
        .write_enable(meta_we),
        .write_address(meta_waddr),
        .write_data(meta_wdata),
        .read_address(s1_idx),
        .read_data(meta_rdata)
    );

    assign s1_val_w0 = meta_rdata[0];
    assign s1_val_w1 = meta_rdata[1];
    assign s1_lru    = meta_rdata[2];

    // Hit evaluation on S1 registered address.
    logic hit_w0;
    logic hit_w1;
    logic s1_hit;
    logic s1_miss;

    assign s1_idx = s1_addr[OFFSET_W +: INDEX_W];
    assign s1_tag = s1_addr[31 -: TAG_W];
    assign hit_w0 = s1_val_w0 && (tag_out_w0 == s1_tag);
    assign hit_w1 = s1_val_w1 && (tag_out_w1 == s1_tag);
    assign s1_hit = (state == IC_IDLE) && s1_valid && !invalidate && (hit_w0 || hit_w1);
    assign s1_miss = (state == IC_IDLE) && s1_valid && !req_cancel && !invalidate && !(hit_w0 || hit_w1);

    // Output response to core fetch stage (not gated by req_cancel to break
    // F2->f2_redirect->resp_valid->f1_stalled->ic_req_valid timing loop; frontend
    // ignores resp_valid on redirect_valid || f2_redirect).
    assign req_ready  = (state == IC_IDLE) && !s1_miss && !invalidate;
    assign resp_valid = s1_hit || (state == IC_FAULT);
    assign resp_fault = (state == IC_FAULT);
    assign resp_data  = hit_w1 ? data_out_w1 : data_out_w0;

    // Fabric instruction channel outputs (registered in IC_FILL).
    assign bus.instruction_read    = (state == IC_FILL);
    assign bus.instruction_address = {fill_line_addr[31:OFFSET_W], fill_beat, 3'b000};

    // Victim way selection: prefer invalid way, else LRU.
    logic victim_way;
    always_comb begin
        if (!s1_val_w0) begin
            victim_way = 1'b0;
        end
        else if (!s1_val_w1) begin
            victim_way = 1'b1;
        end
        else begin
            victim_way = s1_lru;
        end
    end

    // Single-port LUTRAM metadata write control.
    logic [2:0] fill_meta_old;
    lut_ram #(.WIDTH(3), .ADDRESS_WIDTH(INDEX_W)) meta_ram_fill (
        .clk(clk),
        .write_enable(meta_we),
        .write_address(meta_waddr),
        .write_data(meta_wdata),
        .read_address(fill_idx),
        .read_data(fill_meta_old)
    );

    always_comb begin
        meta_we    = 1'b0;
        meta_waddr = inv_idx;
        meta_wdata = 3'b000;

        case (state)
            IC_INIT, IC_INV: begin
                meta_we    = 1'b1;
                meta_waddr = inv_idx;
                meta_wdata = 3'b000;
            end

            IC_IDLE: begin
                if (!invalidate && s1_hit) begin
                    meta_we    = 1'b1;
                    meta_waddr = s1_idx;
                    meta_wdata = {hit_w0 ? 1'b1 : 1'b0, s1_val_w1, s1_val_w0};
                end
            end

            IC_FILL: begin
                if (!bus.instruction_wait && !(invalidate || fill_pending_inv) &&
                        !bus.instruction_error && fill_last_beat) begin
                    meta_we    = 1'b1;
                    meta_waddr = fill_idx;
                    meta_wdata = {!fill_way,
                                  fill_way ? 1'b1 : fill_meta_old[1],
                                  fill_way ? fill_meta_old[0] : 1'b1};
                end
                else if (fill_beat == '0) begin
                    // Invalidate victim way on entry to IC_FILL (breaks req_cancel -> meta_ram path).
                    meta_we    = 1'b1;
                    meta_waddr = fill_idx;
                    meta_wdata = {fill_meta_old[2],
                                  fill_way ? 1'b0 : fill_meta_old[1],
                                  fill_way ? fill_meta_old[0] : 1'b0};
                end
            end

            default: begin
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state            <= IC_INIT;
            inv_idx          <= '0;
            s1_valid         <= 1'b0;
            s1_addr          <= 32'd0;
            fill_line_addr   <= 32'd0;
            fill_idx         <= '0;
            fill_tag         <= '0;
            fill_way         <= 1'b0;
            fill_beat        <= '0;
            fill_pending_inv <= 1'b0;
            replay_addr      <= 32'd0;
            replay_cancelled <= 1'b0;
            invalidate_done  <= 1'b0;
        end
        else begin
            if (!invalidate) begin
                invalidate_done <= 1'b0;
            end

            case (state)
                IC_INIT: begin
                    if (inv_idx == INDEX_W'(SETS - 1)) begin
                        inv_idx <= '0;
                        state   <= IC_IDLE;
                    end
                    else begin
                        inv_idx <= inv_idx + INDEX_W'(1);
                    end
                end

                IC_INV: begin
                    if (inv_idx == INDEX_W'(SETS - 1)) begin
                        inv_idx         <= '0;
                        invalidate_done <= 1'b1;
                        state           <= IC_IDLE;
                    end
                    else begin
                        inv_idx <= inv_idx + INDEX_W'(1);
                    end
                end

                IC_IDLE: begin
                    if (invalidate) begin
                        s1_valid <= 1'b0;
                        inv_idx  <= '0;
                        state    <= IC_INV;
                    end
                    else if (s1_miss) begin
                        state            <= IC_FILL;
                        fill_line_addr   <= {s1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        fill_idx         <= s1_idx;
                        fill_tag         <= s1_tag;
                        fill_way         <= victim_way;
                        fill_beat        <= '0;
                        fill_pending_inv <= 1'b0;
                        replay_addr      <= s1_addr;
                        replay_cancelled <= 1'b0;
                        s1_valid         <= 1'b0;
                    end
                    else begin
                        s1_valid <= req_valid && !req_cancel && !req_cancel_s0;
                        s1_addr  <= req_addr;
                    end
                end

                IC_FILL: begin
                    if (req_cancel) begin
                        replay_cancelled <= 1'b1;
                    end
                    if (invalidate) begin
                        fill_pending_inv <= 1'b1;
                    end

                    if (!bus.instruction_wait) begin
                        if (bus.instruction_error) begin
                            if (invalidate || fill_pending_inv) begin
                                inv_idx <= '0;
                                state   <= IC_INV;
                            end
                            else if (replay_cancelled || req_cancel) begin
                                state <= IC_IDLE;
                            end
                            else begin
                                state <= IC_FAULT;
                            end
                        end
                        else if (invalidate || fill_pending_inv) begin
                            inv_idx <= '0;
                            state   <= IC_INV;
                        end
                        else if (replay_cancelled || req_cancel) begin
                            state <= IC_IDLE;
                        end
                        else if (fill_last_beat) begin
                            state <= IC_REPLAY;
                        end
                        else begin
                            fill_beat <= fill_beat + line_beat_t'(1);
                        end
                    end
                end

                IC_REPLAY: begin
                    if (invalidate) begin
                        s1_valid <= 1'b0;
                        inv_idx  <= '0;
                        state    <= IC_INV;
                    end
                    else if (req_cancel) begin
                        s1_valid <= 1'b0;
                        state    <= IC_IDLE;
                    end
                    else begin
                        s1_valid <= 1'b1;
                        s1_addr  <= replay_addr;
                        state    <= IC_IDLE;
                    end
                end

                IC_FAULT: begin
                    s1_valid <= 1'b0;
                    state    <= IC_IDLE;
                end

                default: begin
                    state <= IC_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
