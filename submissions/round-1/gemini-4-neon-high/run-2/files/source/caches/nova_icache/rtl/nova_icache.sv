`ifndef NOVA_ICACHE_SV
`define NOVA_ICACHE_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "nova_icache_pkg.vh"
`include "cache_fabric_if.vh"
`include "nova_icache_if.vh"

// Synchronous 2-stage BRAM36 instruction cache delivering 64-bit instruction beats.
// F0 presents req_valid/req_addr (8-byte aligned) when req_ready is high.
// F1 returns resp_valid/resp_data on hit, or stalls req_ready while streaming
// LINE_BYTES/8 beats from cache_bus. Invalidation clears all valid bits in 1 cycle
// once any active bus beat completes.
module nova_icache #(
    parameter int INDEX_W    = nova_icache_pkg::IIDX_W,
    parameter int WAYS       = nova_icache_pkg::IWAYS,
    parameter int LINE_BYTES = nova_icache_pkg::ILINE_BYTES
) (
    input  logic clk,
    input  logic n_rst,
    nova_icache_if.cache fetch,
    cache_fabric_if.icache cache_bus
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    localparam int SETS         = 1 << INDEX_W;
    localparam int OFFSET_W     = $clog2(LINE_BYTES);
    localparam int TAG_W        = 32 - INDEX_W - OFFSET_W;
    localparam int BEATS        = LINE_BYTES / BEAT_BYTES;
    localparam int BEAT_IDX_W       = (BEATS > 1) ? $clog2(BEATS) : 1;
    localparam int DATA_WORDS   = SETS * BEATS;
    localparam int DATA_ADDR_W  = $clog2(DATA_WORDS);
    localparam int WAY_W        = (WAYS > 1) ? $clog2(WAYS) : 1;

    typedef enum logic [1:0] {IC_READY, IC_FILL, IC_REPLAY} ic_state_t;
    ic_state_t state;

    // Valid bits and replacement pointers as packed arrays for clean async reset.
    logic [WAYS-1:0][SETS-1:0]  line_valid;
    logic [SETS-1:0][WAY_W-1:0] repl_way;

    // F0 -> F1 pipeline state.
    logic        f1_valid;
    word_t       f1_addr;
    logic [INDEX_W-1:0] f1_idx;
    logic [TAG_W-1:0]   f1_tag;
    logic [BEAT_IDX_W-1:0]  f1_beat;

    assign f1_idx  = f1_addr[OFFSET_W +: INDEX_W];
    assign f1_tag  = f1_addr[31 -: TAG_W];
    assign f1_beat = (BEATS > 1) ? f1_addr[3 +: BEAT_IDX_W] : '0;

    // Refill context.
    word_t             fill_line_base;
    logic [INDEX_W-1:0] fill_idx;
    logic [TAG_W-1:0]   fill_tag;
    logic [WAY_W-1:0]   fill_way;
    logic [BEAT_IDX_W-1:0]  fill_beat;
    logic [BEAT_IDX_W-1:0]  fill_target_beat;
    beat_t              fill_hit_data;
    logic               fill_fault;
    logic               fill_inv_abort;

    // BRAM data & tag arrays per way.
    beat_t              way_data [WAYS];
    logic [TAG_W-1:0]   way_tag  [WAYS];

    logic [DATA_ADDR_W-1:0] f0_data_addr;
    logic [INDEX_W-1:0]     f0_idx;
    logic                   f0_accept;

    assign f0_idx       = fetch.req_addr[OFFSET_W +: INDEX_W];
    assign f0_data_addr = (BEATS > 1) ? {f0_idx, fetch.req_addr[3 +: BEAT_IDX_W]} : f0_idx;

    // Hit check on F1 stage.
    logic [WAYS-1:0] way_hit;
    logic [WAY_W-1:0] hit_way;
    logic             f1_hit;
    logic             f1_miss;

    always_comb begin
        hit_way = '0;
        for (int w = 0; w < WAYS; w++) begin
            way_hit[w] = line_valid[w][f1_idx] && (way_tag[w] == f1_tag);
            if (way_hit[w]) begin
                hit_way |= WAY_W'(w);
            end
        end
    end

    assign f1_hit  = (state == IC_READY) && f1_valid && (|way_hit) && !fetch.invalidate;
    assign f1_miss = (state == IC_READY) && f1_valid && !(|way_hit) && !fetch.invalidate;

    // Victim selection prefers an invalid way.
    logic [WAY_W-1:0] victim_way;
    always_comb begin
        victim_way = repl_way[f1_idx];
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (!line_valid[w][f1_idx]) begin
                victim_way = WAY_W'(w);
            end
        end
    end

    // Accept F0 lookup when READY, not invalidating, and F1 is not missing.
    assign fetch.req_ready = (state == IC_READY) && !f1_miss && !fetch.invalidate;
    assign f0_accept       = fetch.req_valid && fetch.req_ready;

    // Refill beat completion.
    logic fill_beat_done;
    logic fill_last_beat;
    assign fill_beat_done = (state == IC_FILL) && !cache_bus.instruction_wait;
    assign fill_last_beat = (fill_beat == BEAT_IDX_W'(BEATS - 1));

    // Per-way BRAM storage for 64-bit data rows and tags.
    for (genvar w = 0; w < WAYS; w++) begin : way_storage
        logic                   we_data;
        logic                   we_tag;
        logic [DATA_ADDR_W-1:0] wr_data_addr;

        assign we_data      = fill_beat_done && !cache_bus.instruction_error && (fill_way == WAY_W'(w));
        assign we_tag       = we_data && fill_last_beat && !fill_inv_abort && !fetch.invalidate;
        assign wr_data_addr = (BEATS > 1) ? {fill_idx, fill_beat} : fill_idx;

        block_ram #(
            .WIDTH(64),
            .WORDS(DATA_WORDS),
            .READ_PORTS(1),
            .WRITE_LANES(1)
        ) data_ram (
            .clk(clk),
            .write_enable(we_data),
            .write_address(wr_data_addr),
            .write_data(cache_bus.instruction_data),
            .read_enable(f0_accept),
            .read_address(f0_data_addr),
            .read_data(way_data[w])
        );

        block_ram #(
            .WIDTH(TAG_W),
            .WORDS(SETS),
            .READ_PORTS(1),
            .WRITE_LANES(1)
        ) tag_ram (
            .clk(clk),
            .write_enable(we_tag),
            .write_address(fill_idx),
            .write_data(fill_tag),
            .read_enable(f0_accept),
            .read_address(f0_idx),
            .read_data(way_tag[w])
        );
    end

    // Registered fabric request outputs.
    assign cache_bus.instruction_read    = (state == IC_FILL);
    assign cache_bus.instruction_address = (BEATS > 1)
        ? (fill_line_base | {{(32 - OFFSET_W){1'b0}}, fill_beat, 3'b000})
        : fill_line_base;

    // Response outputs (F1 hit OR refill completion).
    assign fetch.resp_valid = f1_hit || ((state == IC_REPLAY) && !fill_fault);
    assign fetch.resp_fault = (state == IC_REPLAY) && fill_fault;
    assign fetch.resp_data  = (state == IC_REPLAY) ? fill_hit_data : ((WAYS == 1) ? way_data[0] : way_data[hit_way]);
    assign fetch.resp_addr  = f1_addr;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state            <= IC_READY;
            f1_valid         <= 1'b0;
            f1_addr          <= 32'd0;
            fill_line_base   <= 32'd0;
            fill_idx         <= '0;
            fill_tag         <= '0;
            fill_way         <= '0;
            fill_beat        <= '0;
            fill_target_beat <= '0;
            fill_hit_data    <= 64'd0;
            fill_fault       <= 1'b0;
            fill_inv_abort   <= 1'b0;
            fetch.invalidate_done <= 1'b0;
            line_valid            <= '0;
            repl_way              <= '0;
        end
        else begin
            if (!fetch.invalidate) begin
                fetch.invalidate_done <= 1'b0;
            end

            case (state)
                IC_READY: begin
                    if (fetch.invalidate) begin
                        line_valid            <= '0;
                        f1_valid              <= 1'b0;
                        fetch.invalidate_done <= 1'b1;
                    end
                    else if (f1_miss) begin
                        // Launch refill for the missed F1 line.
                        state            <= IC_FILL;
                        fill_line_base   <= {f1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        fill_idx         <= f1_idx;
                        fill_tag         <= f1_tag;
                        fill_way         <= victim_way;
                        fill_beat        <= '0;
                        fill_target_beat <= f1_beat;
                        fill_fault       <= 1'b0;
                        fill_inv_abort   <= 1'b0;
                        // Invalidate victim immediately in case a later beat errors.
                        line_valid[victim_way][f1_idx] <= 1'b0;
                    end
                    else begin
                        if (f1_hit && WAYS > 1) begin
                            repl_way[f1_idx] <= hit_way + WAY_W'(1);
                        end
                        f1_valid <= f0_accept;
                        if (f0_accept) begin
                            f1_addr <= {fetch.req_addr[31:3], 3'b000};
                        end
                    end
                end

                IC_FILL: begin
                    if (fetch.invalidate) begin
                        fill_inv_abort <= 1'b1;
                    end
                    if (fill_beat_done) begin
                        if (cache_bus.instruction_error) begin
                            fill_fault <= 1'b1;
                            state      <= IC_REPLAY;
                        end
                        else begin
                            if (fill_beat == fill_target_beat) begin
                                fill_hit_data <= cache_bus.instruction_data;
                            end
                            if (fill_inv_abort || fetch.invalidate) begin
                                // Abort refill cleanly so IC_READY can invalidate.
                                f1_valid <= 1'b0;
                                state    <= IC_READY;
                            end
                            else if (fill_last_beat) begin
                                line_valid[fill_way][fill_idx] <= 1'b1;
                                if (WAYS > 1) begin
                                    repl_way[fill_idx] <= fill_way + WAY_W'(1);
                                end
                                fill_fault <= 1'b0;
                                state      <= IC_REPLAY;
                            end
                            else begin
                                fill_beat <= fill_beat + BEAT_IDX_W'(1);
                            end
                        end
                    end
                end

                IC_REPLAY: begin
                    // Deliver fill_hit_data / fill_fault for 1 cycle, then return to READY.
                    f1_valid <= 1'b0;
                    state    <= IC_READY;
                end

                default: begin
                    state <= IC_READY;
                end
            endcase
        end
    end
endmodule
`endif
