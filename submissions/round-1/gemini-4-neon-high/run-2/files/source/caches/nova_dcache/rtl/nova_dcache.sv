`ifndef NOVA_DCACHE_SV
`define NOVA_DCACHE_SV
`include "riscv_pkg.vh"
`include "memory_map_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "nova_pkg.vh"
`include "nova_dcache_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "nova_dcache_if.vh"

// True-Dual-Port BRAM36 64-bit MESI coherent data cache for Nova cores.
// - Supports 1, 2, 4, and 8-byte loads and stores (LB/LH/LW/FLD, SB/SH/SW/FSD).
// - Synchronous 1-cycle pipelined hit latency (M0->M1) with write-to-read
//   forwarding so back-to-back store->load hits incur zero bubbles.
// - Dedicated 2-read-port LUTRAM tag array + FF MESI states allow 1-cycle snoop
//   tag lookups without stalling core hits.
// - Dedicated BRAM Read Port 1 serves snoop dirty-line reads and victim writebacks.
// - Fast dirty-bitmask priority scan skips all clean sets during clean/halt.
module nova_dcache #(
    parameter int INDEX_W    = nova_dcache_pkg::DIDX_W,
    parameter int WAYS       = nova_dcache_pkg::DWAYS,
    parameter int LINE_BYTES = nova_dcache_pkg::DLINE_BYTES,
    parameter coherence_pkg::coherence_protocol_t PROTOCOL = nova_dcache_pkg::COHERENCE_PROTOCOL
) (
    input  logic clk,
    input  logic n_rst,
    nova_dcache_if.cache   dcache,
    cache_fabric_if.dcache cache_bus,
    coherent_bus_if.cache  coherence
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import nova_pkg::*;

    localparam int SETS        = 1 << INDEX_W;
    localparam int OFFSET_W    = $clog2(LINE_BYTES);
    localparam int TAG_W       = 32 - INDEX_W - OFFSET_W;
    localparam int BEATS       = LINE_BYTES / BEAT_BYTES;
    localparam int BEAT_IDX_W      = (BEATS > 1) ? $clog2(BEATS) : 1;
    localparam int DATA_WORDS  = SETS * BEATS;
    localparam int DATA_ADDR_W = $clog2(DATA_WORDS);
    localparam int WAY_W       = (WAYS > 1) ? $clog2(WAYS) : 1;

    typedef enum logic [3:0] {
        DC_IDLE,
        DC_UPGRADE,
        DC_WB_READ,
        DC_WB_SEND,
        DC_FILL,
        DC_IO,
        DC_RESPOND,
        DC_CLEAN_SCAN
    } dc_state_t;

    dc_state_t state;

    // Compact single-write-port metadata: 1-bit valid FFs (async reset) + 2-bit
    // MESI state LUTRAM + 1-bit replacement LUTRAM (pure synchronous writes).
    logic               ls_wr_en;
    logic [WAY_W-1:0]   ls_wr_way;
    logic [INDEX_W-1:0] ls_wr_idx;
    cache_state_t       ls_wr_val;

    cache_state_t       core_state  [WAYS];
    cache_state_t       clean_state [WAYS];
    cache_state_t       snoop_state [WAYS];

    logic               repl_wr_en;
    logic [INDEX_W-1:0] repl_wr_idx;
    logic [WAY_W-1:0]   repl_wr_val;
    logic [WAY_W-1:0]   m1_repl_way;

    logic [WAY_W-1:0]   repl_mem [0:SETS-1];

    always_ff @(posedge clk) begin
        if (repl_wr_en) begin
            repl_mem[repl_wr_idx] <= repl_wr_val;
        end
    end

    assign m1_repl_way = (WAYS > 1) ? repl_mem[m1_idx] : '0;

    // Helper: compute byte mask & aligned 64-bit write payload for a core access.
    function automatic byte_mask_t calc_byte_mask(input nova_mem_size_t sz, input logic [2:0] lo);
        case (sz)
            MEM_BYTE: begin
                return 8'h01 << lo;
            end

            MEM_HALF: begin
                return 8'h03 << lo;
            end

            MEM_WORD: begin
                return 8'h0f << lo;
            end

            default: begin
                return 8'hff;
            end
        endcase
    endfunction

    function automatic logic [63:0] extract_read(input logic [63:0] beat, input nova_mem_size_t sz, input logic [2:0] lo);
        logic [63:0] shifted;
        shifted = beat >> (6'd8 * {3'd0, lo});
        case (sz)
            MEM_BYTE: begin
                return {56'd0, shifted[7:0]};
            end

            MEM_HALF: begin
                return {48'd0, shifted[15:0]};
            end

            MEM_WORD: begin
                return {32'd0, shifted[31:0]};
            end

            default: begin
                return beat;
            end
        endcase
    endfunction

    function automatic logic [63:0] merge_bytes(input logic [63:0] old_d, input logic [63:0] new_d, input byte_mask_t mask);
        logic [63:0] out;
        for (int b = 0; b < 8; b++) begin
            out[8*b +: 8] = mask[b] ? new_d[8*b +: 8] : old_d[8*b +: 8];
        end
        return out;
    endfunction

    // =========================================================================
    // Snoop Engine (registered command, 2-stage tag lookup + commit, BRAM Port 1 readout)
    // =========================================================================
    snoop_command_t     snoop_cmd_r;
    word_t              snoop_addr_r;
    logic               snoop_req_r;
    logic               snoop_lookup;
    logic               snoop_commit;
    logic               snoop_wf_commit;
    logic               snoop_hit_r;
    logic               snoop_hit_dirty_r;
    word_t              snoop_wf_addr_r;
    logic               snoop_answered;
    snoop_response_t    snoop_report;
    logic               snoop_supply_more;
    logic               snoop_supply_ret;
    logic [BEAT_IDX_W-1:0]  snoop_rd_beat;
    logic [BEAT_IDX_W-1:0]  snoop_ret_beat;
    logic [WAY_W-1:0]   snoop_way_r;
    logic [INDEX_W-1:0] snoop_idx_r;

    logic [INDEX_W-1:0] snoop_idx;
    logic [TAG_W-1:0]   snoop_tag;
    assign snoop_idx = snoop_addr_r[OFFSET_W +: INDEX_W];
    assign snoop_tag = snoop_addr_r[31 -: TAG_W];

    assign snoop_req_r = (snoop_cmd_r == SNOOP_READ) || (snoop_cmd_r == SNOOP_INVALIDATE);
    logic snoop_write_failed;
    assign snoop_write_failed = (snoop_cmd_r == SNOOP_WRITE_FAILED);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            snoop_cmd_r  <= SNOOP_NONE;
            snoop_addr_r <= 32'd0;
            snoop_lookup <= 1'b0;
        end
        else begin
            snoop_cmd_r  <= coherence.snoop_command;
            snoop_addr_r <= coherence.snoop_address;
            snoop_lookup <= ((coherence.snoop_command == SNOOP_READ) ||
                             (coherence.snoop_command == SNOOP_INVALIDATE)) && !snoop_req_r;
        end
    end

    // Expose snoop line address to core for LR/SC reservation clearing.
    assign dcache.snooped      = snoop_req_r;
    assign dcache.snooped_addr = snoop_addr_r;

    // =========================================================================
    // Tag BRAMs (2 synchronous read ports: Port 0 = Core M0/Clean, Port 1 = Snoop)
    // =========================================================================
    logic [TAG_W-1:0] m1_raw_tag    [WAYS];
    logic [TAG_W-1:0] snoop_raw_tag [WAYS];
    logic [TAG_W-1:0] m1_way_tag    [WAYS];
    logic [TAG_W-1:0] snoop_way_tag [WAYS];

    logic               prev_tag_wr_en;
    logic [WAY_W-1:0]   prev_tag_wr_way;
    logic [INDEX_W-1:0] prev_tag_wr_idx;
    logic [TAG_W-1:0]   prev_tag_wr_val;

    logic [INDEX_W-1:0] m0_idx;
    logic [BEAT_IDX_W-1:0]  m0_beat;
    assign m0_idx  = dcache.req_addr[OFFSET_W +: INDEX_W];
    assign m0_beat = (BEATS > 1) ? dcache.req_addr[3 +: BEAT_IDX_W] : '0;

    // Snoop hit check (from synchronous BRAM Port 1 + write-bypass + metadata).
    // Results are registered before driving valid_mem/meta_mem or control FSMs.
    logic [WAYS-1:0]  snoop_hit_vec;
    logic [WAY_W-1:0] snoop_hit_way;
    logic             snoop_any_hit;
    always_comb begin
        snoop_hit_way = '0;
        for (int w = 0; w < WAYS; w++) begin
            snoop_way_tag[w] = (prev_tag_wr_en && (prev_tag_wr_way == WAY_W'(w)) && (prev_tag_wr_idx == snoop_idx))
                               ? prev_tag_wr_val : snoop_raw_tag[w];
            snoop_hit_vec[w] = (snoop_state[w] != INVALID) && (snoop_way_tag[w] == snoop_tag);
            if (snoop_hit_vec[w]) begin
                snoop_hit_way |= WAY_W'(w);
            end
        end
        snoop_any_hit = |snoop_hit_vec;
    end

    logic snoop_event;
    logic snoop_supply_start;
    logic snoop_supply_busy;
    assign snoop_event        = snoop_lookup || snoop_commit || snoop_write_failed || snoop_wf_commit;
    assign snoop_supply_start = snoop_commit && snoop_hit_r;
    assign snoop_supply_busy  = snoop_supply_more || snoop_supply_ret;

    assign coherence.snoop_response = (snoop_answered && snoop_req_r && !snoop_supply_busy)
        ? snoop_report : SNOOP_PENDING;

    // =========================================================================
    // M0 -> M1 Core Request Pipeline Registers
    // =========================================================================
    logic               m1_valid;
    logic               m1_write;
    nova_mem_size_t     m1_size;
    word_t              m1_addr;
    logic [63:0]        m1_wdata;
    byte_mask_t         m1_mask;
    logic               m1_cacheable;
    logic               m1_snoop_killed;

    logic [INDEX_W-1:0] m1_idx;
    logic [TAG_W-1:0]   m1_tag;
    logic [BEAT_IDX_W-1:0]  m1_beat;
    assign m1_idx  = m1_addr[OFFSET_W +: INDEX_W];
    assign m1_tag  = m1_addr[31 -: TAG_W];
    assign m1_beat = (BEATS > 1) ? m1_addr[3 +: BEAT_IDX_W] : '0;

    // Write-to-read bypass register for same-cycle M1 store -> M0 load to identical BRAM row.
    logic                   prev_wr_valid;
    logic [WAY_W-1:0]       prev_wr_way;
    logic [DATA_ADDR_W-1:0] prev_wr_row;
    logic [63:0]            prev_wr_data;
    byte_mask_t             prev_wr_mask;

    // Active miss / writeback / clean context.
    logic               clean_active;
    logic               halt_active;
    logic [INDEX_W-1:0] clean_idx;
    logic [WAY_W-1:0]   clean_way;
    logic               clean_rd_v;
    logic [INDEX_W-1:0] op_idx;
    logic [TAG_W-1:0]   op_tag;
    logic [WAY_W-1:0]   op_way;
    logic [BEAT_IDX_W-1:0]  op_beat;
    logic [TAG_W-1:0]   wb_tag_r;
    beat_t              wb_buf [BEATS];
    logic               wb_rd_ret;
    logic [BEAT_IDX_W-1:0]  wb_rd_beat;
    logic [BEAT_IDX_W-1:0]  wb_ret_beat;
    logic [63:0]        resp_rdata_r;
    logic               resp_fault_r;

    // M1 tag comparison using synchronous BRAM Port 0 tags + M1 MESI states (pure-FF m1_idx).
    // tag_ram_core is never read in the same cycle as tag_wr_en (DC_FILL is disjoint from
    // DC_IDLE and DC_CLEAN_SCAN, and DC_RESPOND separates DC_FILL from the next DC_IDLE).
    logic [WAYS-1:0]  m1_hit_vec;
    logic [WAY_W-1:0] m1_hit_way;
    always_comb begin
        m1_hit_way = '0;
        for (int w = 0; w < WAYS; w++) begin
            m1_way_tag[w] = m1_raw_tag[w];
            m1_hit_vec[w] = (core_state[w] != INVALID) && (m1_way_tag[w] == m1_tag);
            if (m1_hit_vec[w]) begin
                m1_hit_way |= WAY_W'(w);
            end
        end
    end

    // Current M1 hit evaluation using live M1 MESI states (pure registered m1_idx).
    logic m1_is_resident;
    logic m1_is_owned;
    logic m1_load_hit;
    logic m1_store_hit;
    logic m1_hit;
    logic m1_need_action;

    assign m1_is_resident = m1_valid && m1_cacheable && !m1_snoop_killed && (|m1_hit_vec);
    assign m1_is_owned    = m1_is_resident &&
                            (core_state[m1_hit_way] inside {EXCLUSIVE, MODIFIED});
    assign m1_load_hit    = (state == DC_IDLE) && !snoop_event && m1_is_resident && !m1_write;
    assign m1_store_hit   = (state == DC_IDLE) && !snoop_event && m1_is_owned && m1_write;
    assign m1_hit         = m1_load_hit || m1_store_hit;
    assign m1_need_action = (state == DC_IDLE) && m1_valid && !m1_hit;

    // Victim selection for a cacheable miss on m1_idx.
    logic [WAY_W-1:0] miss_victim_way;
    always_comb begin
        miss_victim_way = m1_repl_way;
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (core_state[w] == INVALID) begin
                miss_victim_way = WAY_W'(w);
            end
        end
    end

    // Accept new M0 request when IDLE, M1 is not missing/stalled, and no maintenance/snoop blocks.
    logic maint_req;
    assign maint_req = dcache.clean || dcache.halt;
    assign dcache.req_ready = (state == DC_IDLE) && !m1_need_action && !snoop_event && !maint_req;
    logic m0_accept;
    assign m0_accept = dcache.req_valid && dcache.req_ready;

    // =========================================================================
    // BRAM Data Arrays (True Dual Read Port + 8-lane Byte Write Port per way)
    // =========================================================================
    beat_t way_p0_rdata [WAYS];
    beat_t way_p1_rdata [WAYS];

    logic [DATA_ADDR_W-1:0] p0_raddr;
    logic                   p1_ren;
    logic [DATA_ADDR_W-1:0] p1_raddr;

    assign p0_raddr = (BEATS > 1) ? {m0_idx, m0_beat} : m0_idx;

    // Port 1 serves snoop dirty-line reads (priority) or victim writeback reads.
    logic snoop_p1_req;
    logic [BEAT_IDX_W-1:0] snoop_p1_beat;
    assign snoop_p1_req  = snoop_supply_start || snoop_supply_more;
    assign snoop_p1_beat = snoop_supply_start ? '0 : snoop_rd_beat;

    always_comb begin
        p1_ren   = 1'b0;
        p1_raddr = '0;
        if (snoop_p1_req) begin
            p1_ren   = 1'b1;
            p1_raddr = (BEATS > 1) ? {snoop_idx_r, snoop_p1_beat} : snoop_idx_r;
        end
        else if (state == DC_WB_READ) begin
            p1_ren   = 1'b1;
            p1_raddr = (BEATS > 1) ? {op_idx, wb_rd_beat} : op_idx;
        end
    end

    // Data BRAM write control: either M1 store hit OR refill beat write.
    logic                   fill_beat_ok;
    logic                   fill_last_beat;
    logic                   bram_wr_en;
    logic [WAY_W-1:0]       bram_wr_way;
    logic [DATA_ADDR_W-1:0] bram_wr_addr;
    beat_t                  bram_wr_data;
    byte_mask_t             bram_wr_mask;
    logic                   tag_wr_en;
    logic [WAY_W-1:0]       tag_wr_way;
    logic [INDEX_W-1:0]     tag_wr_idx;
    logic [TAG_W-1:0]       tag_wr_val;

    assign fill_beat_ok   = (state == DC_FILL) && !cache_bus.data_wait && !cache_bus.data_error;
    assign fill_last_beat = (op_beat == BEAT_IDX_W'(BEATS - 1));

    always_comb begin
        bram_wr_en   = 1'b0;
        bram_wr_way  = '0;
        bram_wr_addr = '0;
        bram_wr_mask = 8'd0;

        if (m1_store_hit) begin
            bram_wr_en   = 1'b1;
            bram_wr_way  = m1_hit_way;
            bram_wr_addr = (BEATS > 1) ? {m1_idx, m1_beat} : m1_idx;
            bram_wr_mask = m1_mask;
        end
        else if (state == DC_UPGRADE && !coherence.upgrade_wait && !upgr_abort_on_snoop) begin
            bram_wr_en   = 1'b1;
            bram_wr_way  = op_way;
            bram_wr_addr = (BEATS > 1) ? {m1_idx, m1_beat} : m1_idx;
            bram_wr_mask = m1_mask;
        end
        else if (fill_beat_ok) begin
            bram_wr_en   = 1'b1;
            bram_wr_way  = op_way;
            bram_wr_addr = (BEATS > 1) ? {op_idx, op_beat} : op_idx;
            bram_wr_mask = 8'hff;
        end

        // Keep bram_wr_data independent of m1_store_hit / snoop_addr_r; m1_wdata is pre-aligned at M0.
        if (state == DC_FILL) begin
            if (m1_write && (op_beat == m1_beat)) begin
                bram_wr_data = merge_bytes(cache_bus.data_read_data, m1_wdata, m1_mask);
            end
            else begin
                bram_wr_data = cache_bus.data_read_data;
            end
        end
        else begin
            bram_wr_data = m1_wdata;
        end
    end

    assign tag_wr_en  = fill_beat_ok && fill_last_beat;
    assign tag_wr_way = op_way;
    assign tag_wr_idx = op_idx;
    assign tag_wr_val = op_tag;

    logic               core_tag_ren;
    logic [INDEX_W-1:0] core_tag_raddr;
    logic               snoop_tag_ren;
    logic [INDEX_W-1:0] snoop_tag_raddr;

    assign core_tag_ren    = dcache.req_ready || ((state == DC_CLEAN_SCAN) && !clean_rd_v && !snoop_event);
    assign core_tag_raddr  = (state == DC_CLEAN_SCAN) ? clean_idx : m0_idx;
    assign snoop_tag_ren   = (coherence.snoop_command != SNOOP_NONE);
    assign snoop_tag_raddr = coherence.snoop_address[OFFSET_W +: INDEX_W];

    for (genvar w = 0; w < WAYS; w++) begin : way_storage
        byte_mask_t way_we;
        logic       way_tag_we;
        logic       way_ls_we;
        logic [SETS-1:0] valid_mem;
        logic [1:0]      meta_mem [0:SETS-1];

        assign way_we     = (bram_wr_en && (bram_wr_way == WAY_W'(w))) ? bram_wr_mask : 8'd0;
        assign way_tag_we = tag_wr_en && (tag_wr_way == WAY_W'(w));
        assign way_ls_we  = ls_wr_en  && (ls_wr_way  == WAY_W'(w));

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                valid_mem <= '0;
            end
            else if (way_ls_we) begin
                valid_mem[ls_wr_idx] <= (ls_wr_val != INVALID);
            end
        end

        // Pure synchronous write infers dual-port LUTRAM (no FFs) for 2-bit MESI state.
        always_ff @(posedge clk) begin
            if (way_ls_we) begin
                meta_mem[ls_wr_idx] <= ls_wr_val;
            end
        end

        assign core_state[w]  = valid_mem[m1_idx]    ? cache_state_t'(meta_mem[m1_idx])    : INVALID;
        assign clean_state[w] = valid_mem[clean_idx] ? cache_state_t'(meta_mem[clean_idx]) : INVALID;
        assign snoop_state[w] = valid_mem[snoop_idx] ? cache_state_t'(meta_mem[snoop_idx]) : INVALID;

        // Mirror SDP BRAM36 pairs (1W + 1R each) guarantee pure BRAM inference on Artix-7.
        block_ram #(
            .WIDTH(64),
            .WORDS(DATA_WORDS),
            .READ_PORTS(1),
            .WRITE_LANES(8)
        ) data_ram_core (
            .clk(clk),
            .write_enable(way_we),
            .write_address(bram_wr_addr),
            .write_data(bram_wr_data),
            .read_enable(dcache.req_ready),
            .read_address(p0_raddr),
            .read_data(way_p0_rdata[w])
        );

        block_ram #(
            .WIDTH(64),
            .WORDS(DATA_WORDS),
            .READ_PORTS(1),
            .WRITE_LANES(8)
        ) data_ram_snoop (
            .clk(clk),
            .write_enable(way_we),
            .write_address(bram_wr_addr),
            .write_data(bram_wr_data),
            .read_enable(p1_ren),
            .read_address(p1_raddr),
            .read_data(way_p1_rdata[w])
        );

        // Mirror SDP BRAM18 tag pairs (1W + 1R each): Core M0/Clean and Snoop.
        block_ram #(
            .WIDTH(TAG_W),
            .WORDS(SETS),
            .READ_PORTS(1),
            .WRITE_LANES(1)
        ) tag_ram_core (
            .clk(clk),
            .write_enable(way_tag_we),
            .write_address(tag_wr_idx),
            .write_data(tag_wr_val),
            .read_enable(core_tag_ren),
            .read_address(core_tag_raddr),
            .read_data(m1_raw_tag[w])
        );

        block_ram #(
            .WIDTH(TAG_W),
            .WORDS(SETS),
            .READ_PORTS(1),
            .WRITE_LANES(1)
        ) tag_ram_snoop (
            .clk(clk),
            .write_enable(way_tag_we),
            .write_address(tag_wr_idx),
            .write_data(tag_wr_val),
            .read_enable(snoop_tag_ren),
            .read_address(snoop_tag_raddr),
            .read_data(snoop_raw_tag[w])
        );
    end

    // Apply write-to-read bypass to Port 0 read data for same-cycle store->load hit.
    beat_t m1_hit_beat;
    logic [DATA_ADDR_W-1:0] m1_row;
    assign m1_row = (BEATS > 1) ? {m1_idx, m1_beat} : m1_idx;
    always_comb begin
        m1_hit_beat = (WAYS == 1) ? way_p0_rdata[0] : way_p0_rdata[m1_hit_way];
        if (prev_wr_valid && (prev_wr_way == m1_hit_way) && (prev_wr_row == m1_row)) begin
            m1_hit_beat = merge_bytes(m1_hit_beat, prev_wr_data, prev_wr_mask);
        end
    end

    // =========================================================================
    // Registered Fabric & Coherence Request Outputs
    // =========================================================================
    logic              bus_read_r;
    logic              bus_write_r;
    coherent_request_t bus_req_r;
    word_t             bus_addr_r;
    beat_t             bus_wdata_r;
    byte_mask_t        bus_mask_r;

    assign cache_bus.data_read       = bus_read_r;
    assign cache_bus.data_write      = bus_write_r;
    assign cache_bus.data_address    = bus_addr_r;
    assign cache_bus.data_write_data = bus_wdata_r;
    assign cache_bus.data_mask       = bus_mask_r;
    assign coherence.request         = bus_req_r;

    // Atomic line lock forwarding.
    logic  lock_r;
    word_t lock_addr_r;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            lock_r      <= 1'b0;
            lock_addr_r <= 32'd0;
        end
        else begin
            lock_r      <= dcache.lock;
            lock_addr_r <= dcache.lock_addr;
        end
    end
    assign coherence.lock         = lock_r;
    assign coherence.lock_address = lock_addr_r;
    assign dcache.lock_wait       = !lock_r || coherence.lock_wait;

    // Core response outputs.
    assign dcache.resp_valid   = m1_hit || ((state == DC_RESPOND) && !resp_fault_r);
    assign dcache.resp_fault   = (state == DC_RESPOND) && resp_fault_r;
    assign dcache.resp_rdata   = (state == DC_RESPOND)
        ? resp_rdata_r
        : extract_read(m1_hit_beat, m1_size, m1_addr[2:0]);

    // Store queue is empty (direct-merge cache), so drain_sq finishes immediately!
    assign dcache.drain_sq_done = dcache.drain_sq && (state == DC_IDLE) && !m1_valid;

    // =========================================================================
    // Main State Machine & Snoop State Updates
    // =========================================================================
    logic [BEAT_IDX_W-1:0] wb_beats_done;
    logic              wb_reading;
    logic              wb_abort_on_snoop;
    logic              upgr_abort_on_snoop;
    logic              fill_abort_on_snoop;

    assign wb_abort_on_snoop   = snoop_commit && snoop_hit_r &&
                                 ((state == DC_WB_READ) || (state == DC_WB_SEND && op_beat == '0)) &&
                                 (snoop_idx_r == op_idx) && (snoop_way_r == op_way);
    assign upgr_abort_on_snoop = snoop_commit && snoop_hit_r && (state == DC_UPGRADE) &&
                                 (snoop_cmd_r == SNOOP_INVALIDATE) &&
                                 (snoop_idx_r == m1_idx) && (snoop_way_r == op_way);
    assign fill_abort_on_snoop = snoop_commit && snoop_hit_r && (state == DC_FILL) &&
                                 (snoop_cmd_r == SNOOP_INVALIDATE) &&
                                 (op_beat == '0) && (snoop_idx_r == op_idx) && (snoop_way_r == op_way);

    // Unified single-write-port metadata update (snoop and core transitions are mutually exclusive,
    // except wb_abort_on_snoop on a miss which targets the exact same victim line and invalidates it).
    always_comb begin
        ls_wr_en  = 1'b0;
        ls_wr_way = '0;
        ls_wr_idx = '0;
        ls_wr_val = INVALID;

        if ((state == DC_WB_READ || state == DC_WB_SEND) && wb_abort_on_snoop &&
            !(clean_active || halt_active)) begin
            ls_wr_en  = 1'b1;
            ls_wr_way = op_way;
            ls_wr_idx = op_idx;
            ls_wr_val = INVALID;
        end
        else if (snoop_commit && snoop_hit_r) begin
            ls_wr_en  = 1'b1;
            ls_wr_way = snoop_way_r;
            ls_wr_idx = snoop_idx_r;
            ls_wr_val = (snoop_cmd_r == SNOOP_READ) ? SHARED : INVALID;
        end
        else if (snoop_wf_commit && snoop_hit_r) begin
            ls_wr_en  = 1'b1;
            ls_wr_way = snoop_way_r;
            ls_wr_idx = snoop_idx_r;
            ls_wr_val = INVALID;
        end
        else if (state == DC_IDLE) begin
            if (m1_store_hit) begin
                ls_wr_en  = 1'b1;
                ls_wr_way = m1_hit_way;
                ls_wr_idx = m1_idx;
                ls_wr_val = MODIFIED;
            end
            else if (m1_need_action && !snoop_event && m1_cacheable &&
                     !(m1_is_resident && m1_write) &&
                     (core_state[miss_victim_way] != MODIFIED)) begin
                ls_wr_en  = 1'b1;
                ls_wr_way = miss_victim_way;
                ls_wr_idx = m1_idx;
                ls_wr_val = INVALID;
            end
        end
        else if (state == DC_UPGRADE && !upgr_abort_on_snoop && !coherence.upgrade_wait) begin
            ls_wr_en  = 1'b1;
            ls_wr_way = op_way;
            ls_wr_idx = m1_idx;
            ls_wr_val = MODIFIED;
        end
        else if (state == DC_WB_SEND && !wb_abort_on_snoop && !cache_bus.data_wait) begin
            if (cache_bus.data_error) begin
                ls_wr_en  = 1'b1;
                ls_wr_way = op_way;
                ls_wr_idx = op_idx;
                ls_wr_val = INVALID;
            end
            else if (op_beat == BEAT_IDX_W'(BEATS - 1)) begin
                ls_wr_en  = 1'b1;
                ls_wr_way = op_way;
                ls_wr_idx = op_idx;
                ls_wr_val = (clean_active || halt_active)
                    ? ((PROTOCOL == MESI) ? EXCLUSIVE : SHARED)
                    : INVALID;
            end
        end
        else if (state == DC_FILL && !fill_abort_on_snoop && !cache_bus.data_wait &&
                 !cache_bus.data_error && fill_last_beat) begin
            ls_wr_en  = 1'b1;
            ls_wr_way = op_way;
            ls_wr_idx = op_idx;
            ls_wr_val = m1_write ? MODIFIED
                                 : ((PROTOCOL == MESI && !coherence.shared) ? EXCLUSIVE : SHARED);
        end
    end

    assign repl_wr_en  = (WAYS > 1) &&
                         ((state == DC_IDLE && (m1_store_hit || m1_load_hit)) ||
                          (state == DC_FILL && !fill_abort_on_snoop && !cache_bus.data_wait &&
                           !cache_bus.data_error && fill_last_beat));
    assign repl_wr_idx = (state == DC_IDLE) ? m1_idx : op_idx;
    assign repl_wr_val = (state == DC_IDLE) ? (m1_hit_way + WAY_W'(1)) : (op_way + WAY_W'(1));

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state              <= DC_IDLE;
            m1_valid           <= 1'b0;
            m1_write           <= 1'b0;
            m1_size            <= MEM_WORD;
            m1_addr            <= 32'd0;
            m1_wdata           <= 64'd0;
            m1_mask            <= 8'd0;
            m1_cacheable       <= 1'b0;
            m1_snoop_killed    <= 1'b0;
            prev_tag_wr_en     <= 1'b0;
            prev_tag_wr_way    <= '0;
            prev_tag_wr_idx    <= '0;
            prev_tag_wr_val    <= '0;
            prev_wr_valid      <= 1'b0;
            prev_wr_way        <= '0;
            prev_wr_row        <= '0;
            prev_wr_data       <= 64'd0;
            prev_wr_mask       <= 8'd0;
            clean_active       <= 1'b0;
            halt_active        <= 1'b0;
            clean_idx          <= '0;
            clean_way          <= '0;
            clean_rd_v         <= 1'b0;
            op_idx             <= '0;
            op_tag             <= '0;
            op_way             <= '0;
            op_beat            <= '0;
            wb_tag_r           <= '0;
            wb_rd_ret          <= 1'b0;
            wb_rd_beat         <= '0;
            wb_ret_beat        <= '0;
            wb_reading         <= 1'b0;
            wb_beats_done      <= '0;
            resp_rdata_r       <= 64'd0;
            resp_fault_r       <= 1'b0;
            bus_read_r         <= 1'b0;
            bus_write_r        <= 1'b0;
            bus_req_r          <= COHERENT_NONE;
            bus_addr_r         <= 32'd0;
            bus_wdata_r        <= 64'd0;
            bus_mask_r         <= 8'd0;
            dcache.clean_done  <= 1'b0;
            dcache.flushed     <= 1'b0;
            dcache.writeback_failed      <= 1'b0;
            dcache.writeback_failed_line <= 32'd0;
            snoop_commit       <= 1'b0;
            snoop_wf_commit    <= 1'b0;
            snoop_hit_r        <= 1'b0;
            snoop_hit_dirty_r  <= 1'b0;
            snoop_wf_addr_r    <= 32'd0;
            snoop_answered     <= 1'b0;
            snoop_report       <= SNOOP_MISS;
            snoop_supply_more  <= 1'b0;
            snoop_supply_ret   <= 1'b0;
            snoop_rd_beat      <= '0;
            snoop_ret_beat     <= '0;
            snoop_way_r        <= '0;
            snoop_idx_r        <= '0;
            coherence.snoop_line <= '0;
        end
        else begin
            dcache.writeback_failed <= 1'b0;
            if (!dcache.clean) begin
                dcache.clean_done <= 1'b0;
            end

            // Track previous BRAM write for write-to-read bypass on data and tag arrays.
            prev_tag_wr_en <= tag_wr_en;
            if (tag_wr_en) begin
                prev_tag_wr_way <= tag_wr_way;
                prev_tag_wr_idx <= tag_wr_idx;
                prev_tag_wr_val <= tag_wr_val;
            end
            prev_wr_valid <= bram_wr_en;
            if (bram_wr_en) begin
                prev_wr_way  <= bram_wr_way;
                prev_wr_row  <= bram_wr_addr;
                prev_wr_data <= bram_wr_data;
                prev_wr_mask <= bram_wr_mask;
            end

            // -----------------------------------------------------------------
            // Snoop FSM & MESI transitions (2-stage registered lookup -> commit)
            // -----------------------------------------------------------------
            snoop_commit    <= snoop_lookup;
            snoop_wf_commit <= snoop_write_failed;
            if (snoop_lookup || snoop_write_failed) begin
                snoop_hit_r       <= snoop_any_hit;
                snoop_way_r       <= snoop_hit_way;
                snoop_hit_dirty_r <= (snoop_state[snoop_hit_way] == MODIFIED);
                snoop_idx_r       <= snoop_idx;
                if (snoop_write_failed) begin
                    snoop_wf_addr_r <= snoop_addr_r;
                end
            end

            if (snoop_commit) begin
                snoop_answered <= snoop_req_r;
                if (!snoop_hit_r) begin
                    snoop_report      <= SNOOP_MISS;
                    snoop_supply_more <= 1'b0;
                end
                else begin
                    snoop_report <= snoop_hit_dirty_r ? SNOOP_DIRTY : SNOOP_CLEAN;
                    // Kick off beat 0 read on Port 1 this cycle; remaining beats follow.
                    snoop_supply_more <= (BEATS > 1);
                    snoop_rd_beat     <= BEAT_IDX_W'(1);
                end
            end
            else begin
                snoop_answered <= snoop_answered && snoop_req_r;
                if (snoop_supply_more) begin
                    if (snoop_rd_beat == BEAT_IDX_W'(BEATS - 1)) begin
                        snoop_supply_more <= 1'b0;
                    end
                    else begin
                        snoop_rd_beat <= snoop_rd_beat + BEAT_IDX_W'(1);
                    end
                end
            end

            snoop_supply_ret <= snoop_p1_req;
            if (snoop_p1_req) begin
                snoop_ret_beat <= snoop_p1_beat;
            end
            if (snoop_supply_ret) begin
                coherence.snoop_line[snoop_ret_beat] <= (WAYS == 1) ? way_p1_rdata[0] : way_p1_rdata[snoop_way_r];
            end

            if (snoop_wf_commit && snoop_hit_r) begin
                dcache.writeback_failed      <= 1'b1;
                dcache.writeback_failed_line <= {snoop_wf_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
            end

            // -----------------------------------------------------------------
            // Main Cache Controller FSM
            // -----------------------------------------------------------------
            case (state)
                DC_IDLE: begin
                    bus_read_r  <= 1'b0;
                    bus_write_r <= 1'b0;
                    bus_req_r   <= COHERENT_NONE;

                    if (m1_need_action) begin
                        // Handle M1 miss / upgrade / uncached when not blocked by snoop edge.
                        if (!snoop_event) begin
                            if (!m1_cacheable) begin
                                // Uncached MMIO / ROM beat
                                state       <= DC_IO;
                                bus_read_r  <= !m1_write;
                                bus_write_r <= m1_write;
                                bus_req_r   <= COHERENT_NONE;
                                bus_addr_r  <= {m1_addr[31:3], 3'b000};
                                bus_wdata_r <= m1_wdata;
                                bus_mask_r  <= m1_mask;
                            end
                            else if (m1_is_resident && m1_write) begin
                                // Resident SHARED store -> COHERENT_UPGRADE
                                state      <= DC_UPGRADE;
                                op_idx     <= m1_idx;
                                op_tag     <= m1_tag;
                                op_way     <= m1_hit_way;
                                bus_req_r  <= COHERENT_UPGRADE;
                                bus_addr_r <= {m1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            end
                            else begin
                                // Cacheable miss -> check if victim is MODIFIED
                                op_idx      <= m1_idx;
                                op_tag      <= m1_tag;
                                op_way      <= miss_victim_way;
                                op_beat     <= '0;
                                clean_active <= 1'b0;
                                halt_active  <= 1'b0;
                                if (core_state[miss_victim_way] == MODIFIED) begin
                                    state       <= DC_WB_READ;
                                    wb_tag_r    <= m1_way_tag[miss_victim_way];
                                    wb_rd_beat  <= '0;
                                    wb_rd_ret   <= 1'b0;
                                    wb_reading  <= 1'b1;
                                end
                                else begin
                                    state       <= DC_FILL;
                                    bus_read_r  <= 1'b1;
                                    bus_req_r   <= m1_write ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                                    bus_addr_r  <= {m1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                                    bus_mask_r  <= 8'hff;
                                end
                            end
                        end
                        else begin
                            // If a snoop invalidated M1's matched way, clear m1_res_vec so next cycle misses cleanly.
                            if (snoop_commit && snoop_hit_r && snoop_cmd_r == SNOOP_INVALIDATE &&
                                snoop_idx_r == m1_idx && snoop_way_r == m1_hit_way) begin
                                m1_snoop_killed <= 1'b1;
                            end
                        end
                    end
                    else if ((dcache.halt && !dcache.flushed) || (dcache.clean && !dcache.clean_done)) begin
                        m1_valid <= 1'b0;
                        if (!snoop_event) begin
                            clean_active <= dcache.clean && !dcache.halt;
                            halt_active  <= dcache.halt;
                            clean_idx    <= '0;
                            clean_way    <= '0;
                            clean_rd_v   <= 1'b0;
                            state        <= DC_CLEAN_SCAN;
                        end
                    end
                    else begin
                        // Advance M0 -> M1 pipeline; latch request payload on req_ready so
                        // dcache.req_valid never drives m1_addr/m1_wdata clock enables.
                        m1_valid        <= m0_accept;
                        m1_snoop_killed <= 1'b0;
                        if (dcache.req_ready) begin
                            m1_write     <= dcache.req_write;
                            m1_size      <= dcache.req_size;
                            m1_addr      <= dcache.req_addr;
                            m1_wdata     <= dcache.req_wdata << (6'd8 * {3'd0, dcache.req_addr[2:0]});
                            m1_mask      <= calc_byte_mask(dcache.req_size, dcache.req_addr[2:0]);
                            m1_cacheable <= memory_map_pkg::is_cacheable(dcache.req_addr);
                        end
                    end
                end

                DC_CLEAN_SCAN: begin
                    bus_read_r  <= 1'b0;
                    bus_write_r <= 1'b0;
                    bus_req_r   <= COHERENT_NONE;
                    if (!snoop_event) begin
                        if (clean_rd_v) begin
                            clean_rd_v <= 1'b0;
                            if (clean_state[clean_way] == MODIFIED) begin
                                op_idx     <= clean_idx;
                                op_way     <= clean_way;
                                op_beat    <= '0;
                                wb_tag_r   <= m1_way_tag[clean_way];
                                wb_rd_beat <= '0;
                                wb_rd_ret  <= 1'b0;
                                wb_reading <= 1'b1;
                                state      <= DC_WB_READ;
                            end
                        end
                        else if (clean_state[clean_way] == MODIFIED) begin
                            clean_rd_v <= 1'b1;
                        end
                        else if ((clean_way == WAY_W'(WAYS - 1)) && (clean_idx == INDEX_W'(SETS - 1))) begin
                            if (halt_active) begin
                                dcache.flushed <= 1'b1;
                            end
                            else begin
                                dcache.clean_done <= 1'b1;
                            end
                            clean_active <= 1'b0;
                            halt_active  <= 1'b0;
                            state        <= DC_IDLE;
                        end
                        else if (clean_way == WAY_W'(WAYS - 1)) begin
                            clean_way <= '0;
                            clean_idx <= clean_idx + INDEX_W'(1);
                        end
                        else begin
                            clean_way <= clean_way + WAY_W'(1);
                        end
                    end
                end

                DC_UPGRADE: begin
                    if (upgr_abort_on_snoop) begin
                        // Line was invalidated by a snoop before upgrade completed -> retry from IDLE!
                        bus_req_r       <= COHERENT_NONE;
                        m1_snoop_killed <= 1'b1;
                        state           <= DC_IDLE;
                    end
                    else if (!coherence.upgrade_wait) begin
                        bus_req_r    <= COHERENT_NONE;
                        resp_fault_r <= 1'b0;
                        state        <= DC_RESPOND;
                    end
                end

                DC_WB_READ: begin
                    if (wb_abort_on_snoop) begin
                        // Peer snoop took our dirty line -> no writeback needed!
                        wb_rd_ret <= 1'b0;
                        if (clean_active || halt_active) begin
                            state <= DC_CLEAN_SCAN;
                        end
                        else begin
                            state       <= DC_FILL;
                            op_beat     <= '0;
                            bus_read_r  <= 1'b1;
                            bus_req_r   <= m1_write ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            bus_addr_r  <= {m1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_mask_r  <= 8'hff;
                        end
                    end
                    else begin
                        if (wb_rd_ret) begin
                            wb_buf[wb_ret_beat] <= way_p1_rdata[op_way];
                        end
                        if (!snoop_p1_req && wb_reading) begin
                            wb_rd_ret   <= 1'b1;
                            wb_ret_beat <= wb_rd_beat;
                            if (wb_rd_beat == BEAT_IDX_W'(BEATS - 1)) begin
                                wb_reading <= 1'b0;
                            end
                            else begin
                                wb_rd_beat <= wb_rd_beat + BEAT_IDX_W'(1);
                            end
                        end
                        else begin
                            wb_rd_ret <= 1'b0;
                        end

                        // Once last beat has been captured into wb_buf, launch COHERENT_WRITEBACK!
                        if (!wb_reading && wb_rd_ret) begin
                            state       <= DC_WB_SEND;
                            op_beat     <= '0;
                            bus_write_r <= 1'b1;
                            bus_req_r   <= COHERENT_WRITEBACK;
                            bus_addr_r  <= {wb_tag_r, op_idx, {OFFSET_W{1'b0}}};
                            bus_wdata_r <= (BEATS == 1) ? way_p1_rdata[op_way] : wb_buf[0];
                            bus_mask_r  <= 8'hff;
                        end
                    end
                end

                DC_WB_SEND: begin
                    if (wb_abort_on_snoop) begin
                        bus_write_r <= 1'b0;
                        bus_req_r   <= COHERENT_NONE;
                        if (clean_active || halt_active) begin
                            state <= DC_CLEAN_SCAN;
                        end
                        else begin
                            state       <= DC_FILL;
                            op_beat     <= '0;
                            bus_read_r  <= 1'b1;
                            bus_req_r   <= m1_write ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            bus_addr_r  <= {m1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_mask_r  <= 8'hff;
                        end
                    end
                    else if (!cache_bus.data_wait) begin
                        if (cache_bus.data_error) begin
                            dcache.writeback_failed      <= 1'b1;
                            dcache.writeback_failed_line <= {wb_tag_r, op_idx, {OFFSET_W{1'b0}}};
                            bus_write_r                  <= 1'b0;
                            bus_req_r                    <= COHERENT_NONE;
                            if (clean_active || halt_active) begin
                                state <= DC_CLEAN_SCAN;
                            end
                            else begin
                                state       <= DC_FILL;
                                op_beat     <= '0;
                                bus_read_r  <= 1'b1;
                                bus_req_r   <= m1_write ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                                bus_addr_r  <= {m1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                                bus_mask_r  <= 8'hff;
                            end
                        end
                        else if (op_beat == BEAT_IDX_W'(BEATS - 1)) begin
                            bus_write_r <= 1'b0;
                            bus_req_r   <= COHERENT_NONE;
                            if (clean_active || halt_active) begin
                                state <= DC_CLEAN_SCAN;
                            end
                            else begin
                                state       <= DC_FILL;
                                op_beat     <= '0;
                                bus_read_r  <= 1'b1;
                                bus_req_r   <= m1_write ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                                bus_addr_r  <= {m1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                                bus_mask_r  <= 8'hff;
                            end
                        end
                        else begin
                            logic [BEAT_IDX_W-1:0] nb;
                            nb          = op_beat + BEAT_IDX_W'(1);
                            op_beat     <= nb;
                            bus_addr_r  <= {wb_tag_r, op_idx, nb, 3'b000};
                            bus_wdata_r <= wb_buf[nb];
                        end
                    end
                end

                DC_FILL: begin
                    if (fill_abort_on_snoop) begin
                        bus_read_r <= 1'b0;
                        bus_req_r  <= COHERENT_NONE;
                        state      <= DC_IDLE;
                    end
                    else if (!cache_bus.data_wait) begin
                        if (cache_bus.data_error) begin
                            bus_read_r   <= 1'b0;
                            bus_req_r    <= COHERENT_NONE;
                            resp_fault_r <= 1'b1;
                            state        <= DC_RESPOND;
                        end
                        else begin
                            if (op_beat == m1_beat) begin
                                resp_rdata_r <= extract_read(cache_bus.data_read_data, m1_size, m1_addr[2:0]);
                            end
                            if (fill_last_beat) begin
                                bus_read_r   <= 1'b0;
                                bus_req_r    <= COHERENT_NONE;
                                resp_fault_r <= 1'b0;
                                state        <= DC_RESPOND;
                            end
                            else begin
                                logic [BEAT_IDX_W-1:0] nb;
                                nb         = op_beat + BEAT_IDX_W'(1);
                                op_beat    <= nb;
                                bus_addr_r <= (BEATS > 1)
                                    ? {m1_addr[31:OFFSET_W], nb, 3'b000}
                                    : {m1_addr[31:3], 3'b000};
                            end
                        end
                    end
                end

                DC_IO: begin
                    if (!cache_bus.data_wait) begin
                        bus_read_r   <= 1'b0;
                        bus_write_r  <= 1'b0;
                        bus_req_r    <= COHERENT_NONE;
                        resp_fault_r <= cache_bus.data_error;
                        resp_rdata_r <= extract_read(cache_bus.data_read_data, m1_size, m1_addr[2:0]);
                        state        <= DC_RESPOND;
                    end
                end

                DC_RESPOND: begin
                    // Deliver resp_valid / resp_fault for 1 cycle, clear M1, return to IDLE.
                    m1_valid <= 1'b0;
                    state    <= DC_IDLE;
                end

                default: begin
                    state <= DC_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
