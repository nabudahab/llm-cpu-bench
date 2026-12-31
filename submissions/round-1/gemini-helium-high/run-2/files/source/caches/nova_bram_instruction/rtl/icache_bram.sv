`ifndef ICACHE_BRAM
`define ICACHE_BRAM

`include "riscv_pkg.vh"
`include "icache_uarch_pkg.vh"
`include "cache_replacement_pkg.vh"
`include "memory_bus_pkg.vh"
`include "cache_fabric_if.vh"
`include "icache_if.vh"

// Block-RAM-backed instruction cache with a 2-beat sequential stream buffer
// (cur_beat + next_beat) and an optional direct-mapped LUTRAM L0 target cache.
// Sequential fetches and hot branch targets complete in 0 cycles; unseen beat
// jumps pay one BRAM read cycle and populate both cur_beat and L0 while
// prefetching beat + 1 in the background.
// Implements icache_if.vh and cache_fabric_if.vh identically to icache.sv.
module icache_bram #(
    parameter int INDEX_W = icache_uarch_pkg::IIDX_W,
    parameter int WAYS = icache_uarch_pkg::IWAYS,
    parameter int LINE_BYTES = icache_uarch_pkg::ILINE_BYTES,
    parameter int L0_ENTRIES = icache_uarch_pkg::L0_ENTRIES
) (
    input logic clk,
    input logic n_rst,
    icache_if.cache fetch,
    cache_fabric_if.icache cache_bus
);
    import riscv_pkg::*;
    import icache_uarch_pkg::icache_state_t;
    import icache_uarch_pkg::ICACHE_READY;
    import icache_uarch_pkg::ICACHE_FILL;
    import cache_replacement_pkg::*;
    import memory_bus_pkg::*;

    localparam int SETS = 1 << INDEX_W;
    localparam int OFFSET_W = $clog2(LINE_BYTES);
    localparam int TAG_W = 32 - INDEX_W - OFFSET_W;
    localparam int BEATS = LINE_BYTES / BEAT_BYTES;
    localparam int DATA_INDEX_W = INDEX_W + OFFSET_W - 3;
    localparam int DATA_WORDS = 1 << DATA_INDEX_W;
    localparam int WAY_W = WAYS > 1 ? $clog2(WAYS) : 1;
    localparam int BEAT_ADDR_W = 29; // [31:3]
    localparam bit USE_L0 = L0_ENTRIES > 0;
    localparam int L0_N = USE_L0 ? L0_ENTRIES : 2;
    localparam int L0_IDX_W = $clog2(L0_N);
    localparam int L0_TAG_W = BEAT_ADDR_W - L0_IDX_W;

    if (INDEX_W < 1 || TAG_W < 1) begin : invalid_index
        $error("I-cache INDEX_W=%0d with %0d-byte lines leaves no tag bit", INDEX_W, LINE_BYTES);
    end
    if (WAYS < 1 || WAYS > MAX_WAYS || (WAYS & (WAYS - 1)) != 0) begin : invalid_ways
        $error("I-cache WAYS=%0d must be a power of two up to %0d", WAYS, MAX_WAYS);
    end
    if (LINE_BYTES < BEAT_BYTES || (LINE_BYTES & (LINE_BYTES - 1)) != 0) begin : invalid_line
        $error("I-cache LINE_BYTES=%0d must be a power of two of at least %0d", LINE_BYTES, BEAT_BYTES);
    end

    // Main L1 storage in block RAM (1 synchronous read port, 1 write port).
    logic [WAYS-1:0][TAG_W-1:0] way_tag;
    beat_t [WAYS-1:0] way_beat;
    logic [SETS-1:0] line_valid[WAYS];

    // Registered refill state (DONT_TOUCH matches registered_cache_boundary).
    (* DONT_TOUCH = "true" *) icache_request_t memory_request_r;
    icache_state_t state;
    word_t fill_address;
    logic [INDEX_W-1:0] fill_index;
    logic [WAY_W-1:0] fill_way;
    logic last_beat;

    // Retained fetch access fault.
    logic fault_valid;
    logic [31:OFFSET_W] fault_address;
    logic fault_matches;

    // 2-beat stream buffer.
    logic cur_valid;
    logic [BEAT_ADDR_W-1:0] cur_addr;
    beat_t cur_data;
    logic next_valid;
    logic [BEAT_ADDR_W-1:0] next_addr;
    beat_t next_data;

    // BRAM read pipeline tracking (captures line_valid alongside BRAM read
    // so tag-hit evaluation skips the wide SETS:1 valid mux).
    logic bram_resp_valid;
    logic [WAYS-1:0] bram_way_valid_r;
    logic [BEAT_ADDR_W-1:0] bram_resp_addr;
    logic bram_read_en;
    logic [BEAT_ADDR_W-1:0] bram_read_addr;
    logic [INDEX_W-1:0] bram_resp_index;
    logic [TAG_W-1:0] bram_resp_tag;
    logic [WAYS-1:0] bram_way_hit;
    logic [WAY_W-1:0] bram_hit_way;
    logic bram_hit;
    beat_t bram_hit_beat;

    // L0 direct-mapped target cache (LUTRAM).
    logic [L0_N-1:0] l0_valid;
    logic [L0_TAG_W-1:0] l0_tag_r;
    beat_t l0_data_r;
    logic l0_hit;
    logic l0_we;
    logic [L0_IDX_W-1:0] l0_widx;
    logic [L0_TAG_W-1:0] l0_wtag;
    beat_t l0_wdata;

    wire [BEAT_ADDR_W-1:0] fetch_beat = fetch.address[31:3];
    wire [BEAT_ADDR_W-1:0] fetch_beat_plus1 = fetch_beat + BEAT_ADDR_W'(1);
    wire [INDEX_W-1:0] fetch_index = fetch.address[OFFSET_W +: INDEX_W];

    assign state = icache_state_t'(memory_request_r.read);
    assign fault_matches = fault_valid && fault_address == fetch.address[31:OFFSET_W];
    assign fetch.access_fault = state == ICACHE_READY && !fetch.invalidate && fetch.read_enable && fault_matches;

    // Fast 0-cycle hits: cur_beat, next_beat, or L0.
    wire cur_hit  = cur_valid  && (cur_addr  == fetch_beat);
    wire next_hit = next_valid && (next_addr == fetch_beat);

    generate
        if (USE_L0) begin : gen_l0
            wire [L0_IDX_W-1:0] l0_ridx = fetch_beat[L0_IDX_W-1:0];
            lut_ram #(
                .WIDTH(L0_TAG_W),
                .ADDRESS_WIDTH(L0_IDX_W)
            ) l0_tags (
                .clk(clk),
                .write_enable(l0_we),
                .write_address(l0_widx),
                .write_data(l0_wtag),
                .read_address(l0_ridx),
                .read_data(l0_tag_r)
            );
            lut_ram #(
                .WIDTH(64),
                .ADDRESS_WIDTH(L0_IDX_W)
            ) l0_data (
                .clk(clk),
                .write_enable(l0_we),
                .write_address(l0_widx),
                .write_data(l0_wdata),
                .read_address(l0_ridx),
                .read_data(l0_data_r)
            );
            assign l0_hit = l0_valid[l0_ridx] && (l0_tag_r == fetch_beat[BEAT_ADDR_W-1:L0_IDX_W]);
        end
        else begin : gen_no_l0
            assign l0_tag_r = '0;
            assign l0_data_r = '0;
            assign l0_hit = 1'b0;
        end
    endgenerate

    // Evaluate synchronous BRAM response (for either a demand lookup or prefetch).
    assign bram_resp_index = bram_resp_addr[(OFFSET_W - 3) +: INDEX_W];
    assign bram_resp_tag   = bram_resp_addr[BEAT_ADDR_W-1 -: TAG_W];
    always_comb begin : bram_lookup
        bram_hit_way = '0;
        for (int way = 0; way < WAYS; way++) begin
            bram_way_hit[way] = bram_resp_valid && bram_way_valid_r[way] &&
                (way_tag[way] == bram_resp_tag);
            if (bram_way_hit[way]) begin
                bram_hit_way |= WAY_W'(way);
            end
        end
    end
    assign bram_hit = |bram_way_hit;
    assign bram_hit_beat = way_beat[bram_hit_way];

    wire bram_demand_match = bram_resp_valid && (bram_resp_addr == fetch_beat);
    wire bram_demand_hit   = bram_demand_match && bram_hit;
    wire bram_demand_miss  = bram_demand_match && !bram_hit;
    wire bram_prefetch_hit = bram_resp_valid && bram_hit && (bram_resp_addr == fetch_beat_plus1);

    wire any_fast_hit = cur_hit || next_hit || l0_hit;
    wire ready_lookup = (state == ICACHE_READY) && !fetch.invalidate && fetch.read_enable && !fault_matches;

    // BRAM demand hits promote into cur_data/l0 on the current edge and
    // assert fetch.hit on the next cycle from flip-flops, keeping BRAM tag
    // clocks off core/pc_reg.
    assign fetch.hit = ready_lookup && any_fast_hit;

    // Select unqualified output beat (respects icache_if.vh). l0_data_r is
    // the default leg so the 256:1 l0_valid mux stays off read_data.
    beat_t selected_beat;
    always_comb begin
        if (cur_hit) begin
            selected_beat = cur_data;
        end
        else if (next_hit) begin
            selected_beat = next_data;
        end
        else begin
            selected_beat = l0_data_r;
        end
    end
    assign fetch.read_data = fetch.address[2] ? selected_beat[63:32] : selected_beat[31:0];

    // BRAM read port arbitration:
    // - On a fast hit: speculatively prefetch fetch_beat + 1 if not already in next_beat.
    // - On a fast miss when BRAM doesn't already hold fetch_beat: demand read fetch_beat.
    // - On a BRAM demand hit: immediately prefetch fetch_beat + 1.
    wire need_prefetch = ready_lookup && (any_fast_hit || bram_demand_hit) &&
        !(next_valid && next_addr == fetch_beat_plus1) &&
        !(bram_resp_valid && bram_hit && bram_resp_addr == fetch_beat_plus1) &&
        (fetch_beat != {BEAT_ADDR_W{1'b1}});
    wire need_demand_read = ready_lookup && !any_fast_hit && !bram_demand_match;

    assign bram_read_en   = need_demand_read || need_prefetch;
    assign bram_read_addr = need_demand_read ? fetch_beat : fetch_beat_plus1;

    // L0 writeback on a BRAM demand hit or refill beat matching fetch_beat.
    wire fill_success = state == ICACHE_FILL && !cache_bus.instruction_wait && !cache_bus.instruction_error;
    wire first_beat = (word_t'(memory_request_r.address) & word_t'(BEATS - 1)) == 0;
    assign fill_address = {memory_request_r.address, 3'b0};
    assign fill_index = fill_address[OFFSET_W +: INDEX_W];
    assign last_beat = (word_t'(memory_request_r.address) & word_t'(BEATS - 1)) == word_t'(BEATS - 1);
    assign cache_bus.instruction_read = memory_request_r.read;
    assign cache_bus.instruction_address = fill_address;

    always_comb begin
        l0_we    = 1'b0;
        l0_widx  = fetch_beat[L0_IDX_W-1:0];
        l0_wtag  = fetch_beat[BEAT_ADDR_W-1:L0_IDX_W];
        l0_wdata = bram_hit_beat;
        if (ready_lookup && !any_fast_hit && bram_demand_hit) begin
            l0_we    = USE_L0;
            l0_widx  = fetch_beat[L0_IDX_W-1:0];
            l0_wtag  = fetch_beat[BEAT_ADDR_W-1:L0_IDX_W];
            l0_wdata = bram_hit_beat;
        end
    end

    // Replacement policy (consulted on bram_resp_index when a BRAM demand miss fires).
    logic [WAYS-1:0] valid_ways;
    logic [WAY_W-1:0] victim_way;
    for (genvar way = 0; way < WAYS; way++) begin : validity
        assign valid_ways[way] = bram_way_valid_r[way];
    end

    update_t update_kind;
    always_comb begin
        update_kind = IDLE;
        if (state == ICACHE_READY && fetch.invalidate && !fetch.invalidate_done) begin
            update_kind = INVALIDATE_ALL;
        end
        else if (fill_success && last_beat && !fetch.invalidate) begin
            update_kind = INSERT;
        end
        else if (fill_success && first_beat && !last_beat && line_valid[fill_way][fill_index]) begin
            update_kind = INVALIDATE;
        end
        else if (ready_lookup && bram_demand_hit && !any_fast_hit) begin
            update_kind = TOUCH;
        end
    end

    cache_replacement #(
        .INDEX_W(INDEX_W),
        .WAYS(WAYS),
        .POLICY(icache_uarch_pkg::POLICY),
        .LEVELS(WAYS == icache_uarch_pkg::IWAYS ? icache_uarch_pkg::PLRU_LEVELS : 0),
        .SEED(icache_uarch_pkg::RANDOM_SEED)
    ) replacement (
        .clk(clk),
        .n_rst(n_rst),
        .lookup_set(bram_resp_index),
        .valid_ways(valid_ways),
        .victim_way(victim_way),
        .update_kind(update_kind),
        .update_set(state == ICACHE_FILL ? fill_index : bram_resp_index),
        .update_way(state == ICACHE_FILL ? fill_way : bram_hit_way)
    );

    // Block RAM data and tag arrays.
    for (genvar way = 0; way < WAYS; way++) begin : storage
        logic write_beat;
        assign write_beat = fill_success && (fill_way == WAY_W'(way));

        block_ram #(
            .WIDTH(64),
            .WORDS(DATA_WORDS),
            .READ_PORTS(1),
            .WRITE_LANES(1)
        ) lines (
            .clk(clk),
            .write_enable(write_beat),
            .write_address(fill_address[3 +: DATA_INDEX_W]),
            .write_data(cache_bus.instruction_data),
            .read_enable(bram_read_en),
            .read_address(bram_read_addr[DATA_INDEX_W-1:0]),
            .read_data(way_beat[way])
        );

        block_ram #(
            .WIDTH(TAG_W),
            .WORDS(SETS),
            .READ_PORTS(1),
            .WRITE_LANES(1)
        ) tags (
            .clk(clk),
            .write_enable(write_beat && last_beat),
            .write_address(fill_index),
            .write_data(fill_address[31 -: TAG_W]),
            .read_enable(bram_read_en),
            .read_address(bram_read_addr[(OFFSET_W - 3) +: INDEX_W]),
            .read_data(way_tag[way])
        );
    end

    always_ff @(posedge clk or negedge n_rst) begin : cache_registers
        if (!n_rst) begin
            line_valid <= '{default: '0};
            memory_request_r <= '0;
            fill_way <= '0;
            fault_valid <= 1'b0;
            fault_address <= '0;
            fetch.invalidate_done <= 1'b0;
            cur_valid <= 1'b0;
            cur_addr <= '0;
            cur_data <= '0;
            next_valid <= 1'b0;
            next_addr <= '0;
            next_data <= '0;
            bram_resp_valid <= 1'b0;
            bram_way_valid_r <= '0;
            bram_resp_addr <= '0;
            l0_valid <= '0;
        end
        else begin
            if (!fetch.invalidate) begin
                fetch.invalidate_done <= 1'b0;
            end
            // Update BRAM pipeline tracking.
            if (bram_read_en) begin
                bram_resp_valid <= 1'b1;
                bram_resp_addr  <= bram_read_addr;
                for (int way = 0; way < WAYS; way++) begin
                    bram_way_valid_r[way] <= line_valid[way][bram_read_addr[(OFFSET_W - 3) +: INDEX_W]];
                end
            end
            else begin
                bram_resp_valid <= 1'b0;
                bram_way_valid_r <= '0;
            end

            // Track L0 valid bits.
            if (l0_we) begin
                l0_valid[l0_widx] <= 1'b1;
            end

            case (state)
                ICACHE_READY: begin
                    if (fetch.invalidate) begin
                        line_valid <= '{default: '0};
                        l0_valid <= '0;
                        cur_valid <= 1'b0;
                        next_valid <= 1'b0;
                        bram_resp_valid <= 1'b0;
                        fault_valid <= 1'b0;
                        fetch.invalidate_done <= 1'b1;
                    end
                    else begin
                        if (fetch.read_enable && !fault_matches) begin
                            fault_valid <= 1'b0;
                        end
                        if (ready_lookup) begin
                            if (cur_hit) begin
                                // Capture speculative prefetch into next_beat when it matches cur_beat + 1.
                                if (bram_prefetch_hit) begin
                                    next_valid <= 1'b1;
                                    next_addr  <= bram_resp_addr;
                                    next_data  <= bram_hit_beat;
                                end
                            end
                            else if (next_hit) begin
                                // Promote next_beat to cur_beat and capture prefetch if ready.
                                cur_valid <= 1'b1;
                                cur_addr  <= next_addr;
                                cur_data  <= next_data;
                                if (bram_prefetch_hit) begin
                                    next_valid <= 1'b1;
                                    next_addr  <= bram_resp_addr;
                                    next_data  <= bram_hit_beat;
                                end
                                else begin
                                    next_valid <= 1'b0;
                                end
                            end
                            else if (l0_hit) begin
                                cur_valid <= 1'b1;
                                cur_addr  <= fetch_beat;
                                cur_data  <= l0_data_r;
                                if (bram_prefetch_hit) begin
                                    next_valid <= 1'b1;
                                    next_addr  <= bram_resp_addr;
                                    next_data  <= bram_hit_beat;
                                end
                                else begin
                                    next_valid <= 1'b0;
                                end
                            end
                            else if (bram_demand_hit) begin
                                cur_valid <= 1'b1;
                                cur_addr  <= fetch_beat;
                                cur_data  <= bram_hit_beat;
                                next_valid <= 1'b0;
                            end
                            else if (bram_demand_miss) begin
                                // Start line refill using the beat index that missed.
                                memory_request_r.address <= {bram_resp_addr[BEAT_ADDR_W-1:OFFSET_W-3], {(OFFSET_W-3){1'b0}}};
                                memory_request_r.read <= 1'b1;
                                fill_way <= victim_way;
                                cur_valid <= 1'b0;
                                next_valid <= 1'b0;
                                bram_resp_valid <= 1'b0;
                            end
                        end
                    end
                end

                ICACHE_FILL: begin
                    bram_resp_valid <= 1'b0;
                    if (!cache_bus.instruction_wait) begin
                        if (cache_bus.instruction_error) begin
                            fault_valid <= 1'b1;
                            fault_address <= fill_address[31:OFFSET_W];
                            memory_request_r.read <= 1'b0;
                            cur_valid <= 1'b0;
                            next_valid <= 1'b0;
                        end
                        else begin
                            for (int way = 0; way < WAYS; way++) begin
                                if (fill_way == WAY_W'(way)) begin
                                    line_valid[way][fill_index] <= last_beat;
                                end
                            end
                            // Stream the requested beat and its successor directly into the buffer.
                            if (memory_request_r.address == fetch_beat) begin
                                cur_valid <= 1'b1;
                                cur_addr  <= memory_request_r.address;
                                cur_data  <= cache_bus.instruction_data;
                            end
                            else if (memory_request_r.address == fetch_beat_plus1 &&
                                     fill_address[31:OFFSET_W] == fetch.address[31:OFFSET_W]) begin
                                next_valid <= 1'b1;
                                next_addr  <= memory_request_r.address;
                                next_data  <= cache_bus.instruction_data;
                            end
                            fault_valid <= 1'b0;
                            if (last_beat || fetch.invalidate) begin
                                memory_request_r.read <= 1'b0;
                            end
                            else begin
                                memory_request_r.address <= memory_request_r.address + 1'b1;
                            end
                        end
                    end
                end
            endcase
        end
    end
endmodule
`endif
