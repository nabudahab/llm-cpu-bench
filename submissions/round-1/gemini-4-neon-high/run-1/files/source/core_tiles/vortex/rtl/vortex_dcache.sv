`include "riscv_pkg.vh"
`include "memory_map_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "core_uarch_pkg.vh"
`include "dcache_config.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"

// 64-bit-wide BRAM coherent MESI data cache with native 8/16/32/64-bit
// loads/stores, uncached MMIO bypass, line-locked LR/SC/AMO execution,
// FENCE clean, and halt flush.
//
// Metadata ({MESI, tag}) lives in 1W2R block_ram (port 0 = CPU, port 1 = Snoop),
// and data lives in 64-bit byte-enabled block_ram. CPU and snoop writes are
// mutually exclusive, eliminating large FF tag/state mux trees so 16-64 KiB
// caches consume ~1,500 LUTs per tile on Artix-7.
//
// Interface:
//   - Core presents req_valid with address/op/size/wdata; accepted when req_ready=1.
//   - Single-cycle hit latency: accepted on rising edge N, resp_valid=1 in cycle N+1
//     for a cache hit. On miss, upgrade, uncached, or locked atomic, req_ready
//     stays low until resp_valid pulses for 1 cycle.
module vortex_dcache #(
    parameter int SETS = (1 << `PRISM_DCACHE_DIDX_W),
    parameter int WAYS = `PRISM_DCACHE_DWAYS
) (
    input  logic                      clk,
    input  logic                      n_rst,

    // Core data / atomic / maintenance port.
    input  logic                      req_valid,
    output logic                      req_ready,
    input  riscv_pkg::word_t          req_addr,
    input  logic                      req_write,
    input  core_uarch_pkg::mem_size_t req_size,
    input  logic                      req_unsigned,
    input  core_uarch_pkg::amo_op_t   req_amo,
    input  logic [63:0]               req_wdata,

    output logic                      resp_valid,
    output logic                      resp_fault,
    output logic [63:0]               resp_rdata,

    input  logic                      clean_req,
    output logic                      clean_done,
    input  logic                      halt_req,
    output logic                      flushed,

    // Write-back error notification to CSR MWBERR.
    output logic                      wb_error,
    output riscv_pkg::word_t          wb_error_line,

    cache_fabric_if.dcache            cache_bus,
    coherent_bus_if.cache             coherence
);
    import riscv_pkg::*;
    import memory_map_pkg::*;
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import core_uarch_pkg::*;

    localparam int IDX_W      = $clog2(SETS);
    localparam int OFF_W      = LINE_OFFSET_W;
    localparam int TAG_W      = 32 - IDX_W - OFF_W;
    localparam int META_W     = 2 + TAG_W;
    localparam int BEAT_BITS  = (LINE_BEATS > 1) ? $clog2(LINE_BEATS) : 1;
    localparam int DATA_W_IDX = IDX_W + ((LINE_BEATS > 1) ? BEAT_BITS : 0);
    localparam int DATA_DEPTH = SETS * LINE_BEATS;
    localparam int WAY_W      = (WAYS > 1) ? $clog2(WAYS) : 1;
    localparam int RES_OFF_W  = $clog2(RESERVATION_BYTES);
    localparam int DCNT_W     = $clog2(SETS * WAYS + 1);
    localparam int PLRU_W     = 3;
    localparam int DGRP_BITS  = (IDX_W > 6) ? 6 : IDX_W;
    localparam int DGRPS      = (1 << DGRP_BITS);
    localparam int DGRP_OFF_W = (IDX_W > DGRP_BITS) ? (IDX_W - DGRP_BITS) : 1;

    // -------------------------------------------------------------------------
    // State machine
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ST_INIT,        // Sweep all sets writing INVALID on reset
        ST_IDLE,
        ST_LOOKUP,      // Evaluate synchronous BRAM meta/data (1 cycle after accept)
        ST_LOCK_WAIT,   // Wait for coherence.lock_wait == 0 for SC/AMO
        ST_LOCK_REREAD, // Re-read BRAM meta/data after lock grant, snoop, or refill
        ST_UPGRADE,     // COHERENT_UPGRADE for SHARED line store / AMO
        ST_WB_READ,     // Read dirty victim line beats from data BRAM into wb_buf
        ST_WB_SEND,     // Send dirty victim beats on cache_bus with COHERENT_WRITEBACK
        ST_FILL,        // Refill line beats on cache_bus with COHERENT_READ(_EXCLUSIVE)
        ST_AMO_WRITE,   // Compute AMO ALU and write back to owned line
        ST_UNCACHED,    // Single masked beat for MMIO / ROM / uncacheable
        ST_CLEAN_SCAN,  // Issue BRAM meta read at scan_idx_r (or exit if dirty_cnt==0)
        ST_CLEAN_CHECK, // Inspect scan_idx_r for MODIFIED way
        ST_HALT_INV     // Invalidate all sets after halt clean completes
    } state_t;

    state_t state;

    // LR/SC reservation register.
    logic                res_valid_r;
    logic [31:RES_OFF_W] res_addr_r;

    // Dirty line tracker for O(dirty) FENCE clean (count + 64-group bitmap).
    logic [DCNT_W-1:0] dirty_cnt_r;
    logic [IDX_W-1:0]  last_dirty_idx_r;
    logic [DGRPS-1:0]  dirty_grp_r;
    logic              clean_single_r;
    logic              scan_in_grp_r;

    // Locate first dirty group in dirty_grp_r (64->6 priority encoder, ~50 LUTs).
    logic [DGRP_BITS-1:0] first_dirty_grp;
    logic                 any_dirty_grp;
    always_comb begin
        first_dirty_grp = '0;
        any_dirty_grp   = |dirty_grp_r;
        for (int g = DGRPS - 1; g >= 0; g--) begin
            if (dirty_grp_r[g]) begin
                first_dirty_grp = DGRP_BITS'(g);
            end
        end
    end

    function automatic logic [DGRP_BITS-1:0] idx_to_grp(input logic [IDX_W-1:0] idx);
        return idx[IDX_W-1 -: DGRP_BITS];
    endfunction

    wire [IDX_W-1:0] scan_next_idx = scan_idx_r + IDX_W'(1);
    wire scan_grp_last = (IDX_W <= DGRP_BITS) ? 1'b1 : (&scan_idx_r[DGRP_OFF_W-1:0]);

    // Latched CPU request.
    word_t       m_addr;
    logic        m_write;
    mem_size_t   m_size;
    logic        m_unsigned;
    amo_op_t     m_amo;
    logic [63:0] m_wdata;
    logic        m_uncached;
    logic        m_locked;
    logic        m_same_row_haz_r;

    wire [IDX_W-1:0]      m_idx  = m_addr[OFF_W +: IDX_W];
    wire [TAG_W-1:0]      m_tag  = m_addr[31 -: TAG_W];
    wire [DATA_W_IDX-1:0] m_didx = m_addr[3 +: DATA_W_IDX];

    // Victim / refill / clean / init context.
    logic [IDX_W-1:0]     op_idx_r;
    logic [TAG_W-1:0]     op_tag_r;
    logic [WAY_W-1:0]     op_way_r;
    logic [BEAT_BITS-1:0] op_beat_r;
    logic                 op_exclusive_r;
    logic                 op_is_clean_r;
    logic                 op_is_halt_r;
    logic [IDX_W-1:0]     scan_idx_r;
    logic [IDX_W-1:0]     init_idx_r;
    beat_t                wb_buf [LINE_BEATS];
    logic                 wb_read_valid_r;
    beat_t                fill_target_beat_r;

    // Registered AMO context.
    word_t            amo_old_word_r;
    logic [WAY_W-1:0] amo_way_r;
    logic             amo_was_clean_r;

    // Registered bus outputs.
    logic              bus_read_r;
    logic              bus_write_r;
    word_t             bus_addr_r;
    beat_t             bus_wdata_r;
    byte_mask_t        bus_mask_r;
    coherent_request_t coh_req_r;
    logic              coh_lock_r;
    word_t             coh_lock_addr_r;
    logic              lock_cooldown_r;

    // Response outputs.
    logic        resp_valid_r;
    logic        resp_fault_r;
    logic [63:0] resp_rdata_r;
    logic        clean_done_r;
    logic        flushed_r;
    logic        wb_err_r;
    word_t       wb_err_line_r;

    assign cache_bus.data_read       = bus_read_r;
    assign cache_bus.data_write      = bus_write_r;
    assign cache_bus.data_address    = bus_addr_r;
    assign cache_bus.data_write_data = bus_wdata_r;
    assign cache_bus.data_mask       = bus_mask_r;
    assign coherence.request         = coh_req_r;
    assign coherence.lock            = coh_lock_r;
    assign coherence.lock_address    = coh_lock_addr_r;

    assign wb_error      = wb_err_r;
    assign wb_error_line = wb_err_line_r;
    assign clean_done    = clean_done_r;
    assign flushed       = flushed_r;

    // -------------------------------------------------------------------------
    // Registered Snoop Receiver (decouples fabric snoop_command from D-cache
    // BRAMs, lookup_fast_done, resp_valid, req_ready, and core e2_stall)
    // -------------------------------------------------------------------------
    snoop_command_t         snp_cmd_r;
    word_t                  snp_addr_r;
    logic                   snp_seen_r;
    logic                   snp_req_r;
    logic                   snp_wf_req_r;
    logic                   snp_eval_r;
    logic                   snp_wf_eval_r;
    logic                   snp_answered_r;
    snoop_response_t        snp_report_r;
    logic [WAY_W-1:0]       snp_way_r;
    logic                   snp_supply_more_r;
    logic                   snp_supply_ret_r;
    logic [BEAT_BITS-1:0]   snp_rd_beat_r;
    logic [BEAT_BITS-1:0]   snp_ret_beat_r;
    beat_t [LINE_BEATS-1:0] snp_line_r;

    wire snp_raw_lookup = (coherence.snoop_command == SNOOP_READ) ||
                          (coherence.snoop_command == SNOOP_INVALIDATE);
    wire snp_raw_wf     = (coherence.snoop_command == SNOOP_WRITE_FAILED);
    wire snp_incoming   = snp_req_r || snp_wf_req_r;

    wire [IDX_W-1:0] snp_idx = snp_addr_r[OFF_W +: IDX_W];
    wire [TAG_W-1:0] snp_tag = snp_addr_r[31 -: TAG_W];

    // -------------------------------------------------------------------------
    // BRAM Metadata Arrays (1W2R block_ram: Port 0 = CPU, Port 1 = Snoop)
    // Entry format: {cache_state_t[1:0], tag[TAG_W-1:0]}
    // -------------------------------------------------------------------------
    logic [IDX_W-1:0]  meta_cpu_raddr;
    logic [IDX_W-1:0]  meta_snp_raddr;
    logic [WAYS-1:0]   meta_we_way;
    logic [IDX_W-1:0]  meta_waddr;
    logic [META_W-1:0] meta_wdata;

    logic [META_W-1:0] cpu_meta_rd [WAYS];
    logic [META_W-1:0] snp_meta_rd [WAYS];
    cache_state_t      cpu_rmesi   [WAYS];
    logic [TAG_W-1:0]  cpu_rtag    [WAYS];
    cache_state_t      snp_rmesi   [WAYS];
    logic [TAG_W-1:0]  snp_rtag    [WAYS];

    assign meta_snp_raddr = snp_idx;

    for (genvar w = 0; w < WAYS; w++) begin : meta_banks
        logic [1:0][META_W-1:0] m_rd;
        block_ram #(
            .WIDTH(META_W),
            .WORDS(SETS),
            .READ_PORTS(2),
            .WRITE_LANES(1)
        ) meta_ram (
            .clk(clk),
            .write_enable(meta_we_way[w]),
            .write_address(meta_waddr),
            .write_data(meta_wdata),
            .read_enable(2'b11),
            .read_address({meta_snp_raddr, meta_cpu_raddr}),
            .read_data(m_rd)
        );
        assign cpu_meta_rd[w] = m_rd[0];
        assign snp_meta_rd[w] = m_rd[1];
        assign cpu_rmesi[w]   = cache_state_t'(m_rd[0][META_W-1 -: 2]);
        assign cpu_rtag[w]    = m_rd[0][TAG_W-1:0];
        assign snp_rmesi[w]   = cache_state_t'(m_rd[1][META_W-1 -: 2]);
        assign snp_rtag[w]    = m_rd[1][TAG_W-1:0];
    end

    // Compact LUTRAM replacement PLRU (1 bit/set for 2-way, 3 bits/set for 4-way).
    logic              plru_we;
    logic [IDX_W-1:0]  plru_waddr;
    logic [PLRU_W-1:0] plru_wdata;
    logic [PLRU_W-1:0] plru_rdata;

    lut_ram #(.WIDTH(PLRU_W), .ADDRESS_WIDTH(IDX_W), .READ_PORTS(1)) plru_ram (
        .clk(clk),
        .write_enable(plru_we),
        .write_address(plru_waddr),
        .write_data(plru_wdata),
        .read_address(m_idx),
        .read_data(plru_rdata)
    );

    // Snoop tag match (evaluated 1 cycle after snp_start / snp_wf_start).
    logic [WAYS-1:0]  snp_hit_vec;
    logic [WAY_W-1:0] snp_hit_way;
    logic             snp_hit;

    always_comb begin
        snp_hit_way = '0;
        for (int w = 0; w < WAYS; w++) begin
            snp_hit_vec[w] = (state != ST_INIT) && (state != ST_HALT_INV) &&
                             (snp_rmesi[w] != INVALID) && (snp_rtag[w] == snp_tag);
            if (snp_hit_vec[w]) begin
                snp_hit_way = WAY_W'(w);
            end
        end
    end
    assign snp_hit = |snp_hit_vec;

    wire snp_need_bram = (snp_eval_r && snp_hit) || snp_supply_more_r;
    wire snp_event     = snp_eval_r || snp_wf_eval_r;
    wire snp_busy      = snp_incoming || snp_event || snp_supply_more_r || snp_supply_ret_r;

    // -------------------------------------------------------------------------
    // Data BRAMs (64-bit wide, 8 byte-enables, 1 read port shared cleanly)
    // -------------------------------------------------------------------------
    logic [DATA_W_IDX-1:0] bram_raddr;
    logic [DATA_W_IDX-1:0] bram_waddr;
    logic [7:0]            bram_wmask;
    beat_t                 bram_wdata;
    logic [WAYS-1:0]       bram_we_way;
    beat_t [WAYS-1:0]      bram_rdata;

    for (genvar w = 0; w < WAYS; w++) begin : data_banks
        block_ram #(
            .WIDTH(64),
            .WORDS(DATA_DEPTH),
            .READ_PORTS(1),
            .WRITE_LANES(8)
        ) data_ram (
            .clk(clk),
            .write_enable(bram_we_way[w] ? bram_wmask : 8'b0),
            .write_address(bram_waddr),
            .write_data(bram_wdata),
            .read_enable(1'b1),
            .read_address(bram_raddr),
            .read_data(bram_rdata[w])
        );
    end

    // Helper: compute 8-bit byte mask and aligned 64-bit write data for a CPU store.
    function automatic byte_mask_t make_store_mask(input mem_size_t sz, input logic [2:0] off);
        case (sz)
            MEM_BYTE:   return 8'h01 << off;
            MEM_HALF:   return 8'h03 << off;
            MEM_WORD:   return 8'h0f << off;
            MEM_DOUBLE: return 8'hff;
            default:    return 8'h0f << off;
        endcase
    endfunction

    function automatic beat_t make_store_data(input mem_size_t sz, input logic [2:0] off, input logic [63:0] wdata);
        case (sz)
            MEM_BYTE:   return {8{wdata[7:0]}};
            MEM_HALF:   return {4{wdata[15:0]}};
            MEM_WORD:   return {2{wdata[31:0]}};
            MEM_DOUBLE: return wdata;
            default:    return {2{wdata[31:0]}};
        endcase
    endfunction

    function automatic logic [63:0] extract_load_data(
        input beat_t      beat,
        input mem_size_t  sz,
        input logic       is_uns,
        input logic [2:0] off
    );
        logic [63:0] shifted;
        shifted = beat >> {off, 3'b000};
        case (sz)
            MEM_BYTE:   return {32'b0, is_uns ? {24'b0, shifted[7:0]}  : {{24{shifted[7]}},  shifted[7:0]}};
            MEM_HALF:   return {32'b0, is_uns ? {16'b0, shifted[15:0]} : {{16{shifted[15]}}, shifted[15:0]}};
            MEM_WORD:   return {32'b0, shifted[31:0]};
            MEM_DOUBLE: return beat;
            default:    return {32'b0, shifted[31:0]};
        endcase
    endfunction

    function automatic word_t compute_amo(input amo_op_t op, input word_t old_v, input word_t src);
        case (op)
            AMO_SWAP: return src;
            AMO_ADD:  return old_v + src;
            AMO_XOR:  return old_v ^ src;
            AMO_AND:  return old_v & src;
            AMO_OR:   return old_v | src;
            AMO_MIN:  return ($signed(old_v) < $signed(src)) ? old_v : src;
            AMO_MAX:  return ($signed(old_v) > $signed(src)) ? old_v : src;
            AMO_MINU: return (old_v < src) ? old_v : src;
            AMO_MAXU: return (old_v > src) ? old_v : src;
            default:  return src;
        endcase
    endfunction

    // CPU tag match in ST_LOOKUP (reads synchronous BRAM output from previous cycle).
    // Fold MESI permission bit into the tag comparator so CARRY4 outputs the
    // ready-to-use fast-path hit directly (saving 2 post-BRAM LUT levels).
    logic [WAYS-1:0]  cpu_res_vec;
    logic [WAYS-1:0]  cpu_own_vec;
    logic [WAYS-1:0]  cpu_fast_vec;
    logic [WAY_W-1:0] cpu_hit_way;
    logic             cpu_resident;
    logic             cpu_owned;
    logic             cpu_fast_hit;

    always_comb begin
        cpu_hit_way = '0;
        for (int w = 0; w < WAYS; w++) begin
            logic state_res;
            logic state_own;
            logic state_fast;
            state_res       = (cpu_rmesi[w] != INVALID);
            state_own       = cpu_rmesi[w][1]; // EXCLUSIVE (2'b10) or MODIFIED (2'b11)
            state_fast      = m_write ? state_own : state_res;
            cpu_res_vec[w]  = ({state_res,  cpu_rtag[w]} == {1'b1, m_tag});
            cpu_own_vec[w]  = ({state_own,  cpu_rtag[w]} == {1'b1, m_tag});
            cpu_fast_vec[w] = ({state_fast, cpu_rtag[w]} == {1'b1, m_tag});
            if (cpu_res_vec[w]) begin
                cpu_hit_way = WAY_W'(w);
            end
        end
    end
    assign cpu_resident = |cpu_res_vec;
    assign cpu_owned    = |cpu_own_vec;
    assign cpu_fast_hit = |cpu_fast_vec;
    logic hit;
    assign hit = cpu_resident;

    // Clean-check dirty way detection.
    logic             clean_found_dirty;
    logic [WAY_W-1:0] clean_dirty_way;
    always_comb begin
        clean_found_dirty = 1'b0;
        clean_dirty_way   = '0;
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (cpu_rmesi[w] == MODIFIED) begin
                clean_found_dirty = 1'b1;
                clean_dirty_way   = WAY_W'(w);
            end
        end
    end

    // Victim selection in ST_LOOKUP.
    logic [WAY_W-1:0] cpu_victim_way;
    always_comb begin
        cpu_victim_way = '0;
        if (WAYS == 1) begin
            cpu_victim_way = '0;
        end
        else if (WAYS == 2) begin
            if (cpu_rmesi[0] == INVALID) begin
                cpu_victim_way = WAY_W'(0);
            end
            else if (cpu_rmesi[1] == INVALID) begin
                cpu_victim_way = WAY_W'(1);
            end
            else begin
                cpu_victim_way = WAY_W'(plru_rdata[0]);
            end
        end
        else begin
            logic found_inv;
            found_inv = 1'b0;
            for (int w = 0; w < WAYS; w++) begin
                if (!found_inv && (cpu_rmesi[w] == INVALID)) begin
                    cpu_victim_way = WAY_W'(w);
                    found_inv = 1'b1;
                end
            end
            if (!found_inv) begin
                if (!plru_rdata[0]) begin
                    cpu_victim_way = plru_rdata[1] ? WAY_W'(1) : WAY_W'(0);
                end
                else begin
                    cpu_victim_way = plru_rdata[2] ? WAY_W'(3) : WAY_W'(2);
                end
            end
        end
    end

    // Fast-path combinational response for ST_LOOKUP hits.
    logic lookup_load_hit;
    logic lookup_store_hit;
    logic lookup_sc_fail;
    logic lookup_amo_ready;
    logic lookup_fast_done;
    logic lookup_store_promote;

    wire is_sc  = (m_amo == AMO_SC);
    wire is_lr  = (m_amo == AMO_LR);
    wire is_rmw = (m_amo != AMO_NONE) && !is_lr && !is_sc;
    wire res_matches = res_valid_r && (res_addr_r == m_addr[31:RES_OFF_W]);

    // Pre-combine pure-FF lookup qualifiers ahead of BRAM meta_ram Tcko so
    // tag-match -> resp_valid/req_ready takes a single LUT4 after CARRY4.
    wire lookup_base_ok  = (state == ST_LOOKUP) && !snp_busy && !m_same_row_haz_r;
    wire lookup_load_en  = lookup_base_ok && !m_uncached && !m_write;
    wire lookup_store_en = lookup_base_ok && !m_uncached && m_write && !is_rmw &&
                           (!is_sc || (m_locked && res_matches));
    wire lookup_any_en   = lookup_load_en || lookup_store_en;
    wire lookup_amo_en   = lookup_base_ok && is_rmw && m_locked;

    assign lookup_load_hit      = lookup_load_en && cpu_resident;
    assign lookup_store_hit     = lookup_store_en && cpu_owned;
    assign lookup_store_promote = lookup_store_hit && (cpu_rmesi[cpu_hit_way] != MODIFIED);
    assign lookup_sc_fail       = lookup_base_ok && is_sc && !res_matches;
    assign lookup_amo_ready     = lookup_amo_en && cpu_owned;
    assign lookup_fast_done     = lookup_sc_fail || (lookup_any_en && cpu_fast_hit);

    wire accept_idle_ok   = (state == ST_IDLE) && !snp_need_bram && !snp_busy &&
                            !clean_req && !halt_req && !lock_cooldown_r;
    wire accept_lookup_en = !snp_need_bram && !clean_req && !halt_req && !lock_cooldown_r &&
                            !m_locked && lookup_any_en;
    assign req_ready      = accept_idle_ok || (accept_lookup_en && cpu_fast_hit);

    assign resp_valid = resp_valid_r || lookup_sc_fail || (lookup_any_en && cpu_fast_hit);
    assign resp_fault = resp_valid_r && resp_fault_r;
    assign resp_rdata = resp_valid_r ? resp_rdata_r :
                        lookup_sc_fail ? 64'd1 :
                        lookup_store_hit ? 64'd0 :
                        extract_load_data(bram_rdata[cpu_hit_way], m_size, m_unsigned, m_addr[2:0]);

    // -------------------------------------------------------------------------
    // BRAM Read/Write & PLRU Control
    // -------------------------------------------------------------------------
    wire fill_beat_ok = (state == ST_FILL) && bus_read_r && !cache_bus.data_wait && !cache_bus.data_error;
    wire fill_last    = (LINE_BEATS == 1) ? 1'b1 : (op_beat_r == BEAT_BITS'(LINE_BEATS - 1));
    wire fill_is_target_beat = (LINE_BEATS == 1) ? 1'b1 : (op_beat_r == m_addr[3 +: BEAT_BITS]);
    wire fill_store_merge    = m_write && !is_rmw;
    wire wb_beat_ok   = (state == ST_WB_SEND) && bus_write_r && !cache_bus.data_wait && !cache_bus.data_error;
    wire wb_last      = (LINE_BEATS == 1) ? 1'b1 : (op_beat_r == BEAT_BITS'(LINE_BEATS - 1));

    logic [BEAT_BITS-1:0] snp_cur_beat;
    assign snp_cur_beat = snp_eval_r ? '0 : snp_rd_beat_r;

    always_comb begin : bram_and_meta_mux
        word_t new_w;
        cache_state_t next_fill_state;
        cache_state_t next_snp_state;
        logic [1:0] w2;
        byte_mask_t smask;
        beat_t      sdata;
        beat_t      merged_fill;

        new_w = 32'b0;
        next_fill_state = fill_store_merge ? MODIFIED :
                          (op_exclusive_r ? EXCLUSIVE : (coherence.shared ? SHARED : EXCLUSIVE));
        next_snp_state  = (snp_cmd_r == SNOOP_READ) ? SHARED : INVALID;
        w2 = 2'b0;
        smask = make_store_mask(m_size, m_addr[2:0]);
        sdata = make_store_data(m_size, m_addr[2:0], m_wdata);
        merged_fill = cache_bus.data_read_data;
        for (int b = 0; b < 8; b++) begin
            if (smask[b]) begin
                merged_fill[8*b +: 8] = sdata[8*b +: 8];
            end
        end

        // Data BRAM read address: Snoop > WB_READ > LOCK_REREAD > new CPU request.
        if (snp_need_bram) begin
            bram_raddr = (LINE_BEATS > 1) ? {snp_idx, snp_cur_beat} : snp_idx;
        end
        else if (state == ST_WB_READ) begin
            bram_raddr = (LINE_BEATS > 1) ? {op_idx_r, op_beat_r} : op_idx_r;
        end
        else if (state == ST_LOCK_REREAD) begin
            bram_raddr = m_didx;
        end
        else begin
            bram_raddr = req_addr[3 +: DATA_W_IDX];
        end

        // Meta BRAM Port 0 (CPU) read address.
        if (state == ST_CLEAN_SCAN) begin
            meta_cpu_raddr = scan_idx_r;
        end
        else if (state == ST_CLEAN_CHECK) begin
            meta_cpu_raddr = scan_next_idx;
        end
        else if (state == ST_LOCK_REREAD) begin
            meta_cpu_raddr = m_idx;
        end
        else begin
            meta_cpu_raddr = req_addr[OFF_W +: IDX_W];
        end

        // Data BRAM write control.
        bram_we_way = '0;
        bram_waddr  = '0;
        bram_wmask  = 8'b0;
        bram_wdata  = 64'b0;

        if (lookup_store_hit) begin
            bram_we_way[cpu_hit_way] = 1'b1;
            bram_waddr = m_didx;
            bram_wmask = make_store_mask(m_size, m_addr[2:0]);
            bram_wdata = make_store_data(m_size, m_addr[2:0], m_wdata);
        end
        else if ((state == ST_AMO_WRITE) && !snp_busy) begin
            new_w = compute_amo(m_amo, amo_old_word_r, m_wdata[31:0]);
            bram_we_way[amo_way_r] = 1'b1;
            bram_waddr = m_didx;
            bram_wmask = m_addr[2] ? 8'hf0 : 8'h0f;
            bram_wdata = {new_w, new_w};
        end
        else if ((state == ST_UPGRADE) && !coherence.upgrade_wait && !snp_busy && !is_rmw) begin
            bram_we_way[op_way_r] = 1'b1;
            bram_waddr = m_didx;
            bram_wmask = smask;
            bram_wdata = sdata;
        end
        else if (fill_beat_ok) begin
            bram_we_way[op_way_r] = 1'b1;
            bram_waddr = (LINE_BEATS > 1) ? {op_idx_r, op_beat_r} : op_idx_r;
            bram_wmask = 8'hff;
            bram_wdata = (fill_store_merge && fill_is_target_beat) ? merged_fill : cache_bus.data_read_data;
        end

        // Meta BRAM shared write port (snoop writes and CPU writes are mutually exclusive).
        meta_we_way = '0;
        meta_waddr  = '0;
        meta_wdata  = '0;

        if ((state == ST_INIT) || (state == ST_HALT_INV)) begin
            meta_we_way = '1;
            meta_waddr  = init_idx_r;
            meta_wdata  = {INVALID, {TAG_W{1'b0}}};
        end
        else if (snp_eval_r && snp_hit) begin
            meta_we_way[snp_hit_way] = 1'b1;
            meta_waddr = snp_idx;
            meta_wdata = {next_snp_state, snp_rtag[snp_hit_way]};
        end
        else if (snp_wf_eval_r && snp_hit) begin
            meta_we_way[snp_hit_way] = 1'b1;
            meta_waddr = snp_idx;
            meta_wdata = {INVALID, {TAG_W{1'b0}}};
        end
        else if (lookup_store_promote) begin
            meta_we_way[cpu_hit_way] = 1'b1;
            meta_waddr = m_idx;
            meta_wdata = {MODIFIED, m_tag};
        end
        else if ((state == ST_AMO_WRITE) && !snp_busy) begin
            meta_we_way[amo_way_r] = 1'b1;
            meta_waddr = m_idx;
            meta_wdata = {MODIFIED, m_tag};
        end
        else if ((state == ST_UPGRADE) && !coherence.upgrade_wait && !snp_busy) begin
            meta_we_way[op_way_r] = 1'b1;
            meta_waddr = op_idx_r;
            meta_wdata = {is_rmw ? EXCLUSIVE : MODIFIED, op_tag_r};
        end
        else if ((state == ST_WB_SEND) && !cache_bus.data_wait && !snp_busy && (cache_bus.data_error || wb_last)) begin
            meta_we_way[op_way_r] = 1'b1;
            meta_waddr = op_idx_r;
            meta_wdata = {(op_is_clean_r && !cache_bus.data_error) ? EXCLUSIVE : INVALID, op_tag_r};
        end
        else if ((state == ST_FILL) && bus_read_r && !cache_bus.data_wait && !snp_busy) begin
            if (cache_bus.data_error || !fill_last) begin
                meta_we_way[op_way_r] = 1'b1;
                meta_waddr = op_idx_r;
                meta_wdata = {INVALID, {TAG_W{1'b0}}};
            end
            else begin
                meta_we_way[op_way_r] = 1'b1;
                meta_waddr = op_idx_r;
                meta_wdata = {next_fill_state, m_tag};
            end
        end

        // PLRU update.
        plru_we    = 1'b0;
        plru_waddr = m_idx;
        plru_wdata = plru_rdata;
        if (state == ST_INIT) begin
            plru_we    = 1'b1;
            plru_waddr = init_idx_r;
            plru_wdata = '0;
        end
        else if (lookup_load_hit || lookup_store_hit) begin
            plru_we = (WAYS > 1);
            if (WAYS == 2) begin
                plru_wdata[0] = !cpu_hit_way[0];
            end
            else if (WAYS == 4) begin
                w2 = 2'(cpu_hit_way);
                plru_wdata[0] = !w2[1];
                if (!w2[1]) begin
                    plru_wdata[1] = !w2[0];
                end
                else begin
                    plru_wdata[2] = !w2[0];
                end
            end
        end
        else if ((state == ST_AMO_WRITE) && !snp_busy) begin
            plru_we = (WAYS > 1);
            if (WAYS == 2) begin
                plru_wdata[0] = !amo_way_r[0];
            end
            else if (WAYS == 4) begin
                w2 = 2'(amo_way_r);
                plru_wdata[0] = !w2[1];
                if (!w2[1]) begin
                    plru_wdata[1] = !w2[0];
                end
                else begin
                    plru_wdata[2] = !w2[0];
                end
            end
        end
    end

    // Snoop response output.
    wire snp_supply_pending = snp_supply_more_r || snp_supply_ret_r;
    assign coherence.snoop_response = (snp_answered_r && snp_seen_r && snp_raw_lookup && !snp_supply_pending)
                                      ? snp_report_r : SNOOP_PENDING;
    assign coherence.snoop_line = snp_line_r;

    // Snoop abort detection (per coherent_bus_if.vh: withdraw before first beat completes).
    wire snp_abort_bus = snp_event && snp_hit &&
        ((state == ST_UPGRADE) ||
         (state == ST_WB_READ) ||
         ((state == ST_WB_SEND || state == ST_FILL) && (op_beat_r == '0)));

`ifndef SYNTHESIS
    // Simulation-only tag/state shadow view for Prism coherent system_tb assertions.
    typedef struct packed {
        cache_state_t     state;
        logic [TAG_W-1:0] tag;
    } sim_frame_t;
    typedef struct packed {
        sim_frame_t [WAYS-1:0] frames;
    } sim_set_t;
    sim_set_t cache [SETS];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int s = 0; s < SETS; s++) begin
                for (int w = 0; w < WAYS; w++) begin
                    cache[s].frames[w].state <= INVALID;
                    cache[s].frames[w].tag   <= '0;
                end
            end
        end
        else begin
            for (int w = 0; w < WAYS; w++) begin
                if (meta_we_way[w]) begin
                    cache[meta_waddr].frames[w].state <= cache_state_t'(meta_wdata[META_W-1 -: 2]);
                    cache[meta_waddr].frames[w].tag   <= meta_wdata[TAG_W-1:0];
                end
            end
        end
    end
`endif

    // -------------------------------------------------------------------------
    // Main Sequential Logic (CPU FSM + Snoop Responder + Dirty Counter + LR/SC)
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state             <= ST_INIT;
            res_valid_r       <= 1'b0;
            res_addr_r        <= '0;
            dirty_cnt_r       <= '0;
            last_dirty_idx_r  <= '0;
            dirty_grp_r       <= '0;
            clean_single_r    <= 1'b0;
            scan_in_grp_r     <= 1'b0;
            m_addr            <= 32'b0;
            m_write           <= 1'b0;
            m_size            <= MEM_WORD;
            m_unsigned        <= 1'b0;
            m_amo             <= AMO_NONE;
            m_wdata           <= 64'b0;
            m_uncached        <= 1'b0;
            m_locked          <= 1'b0;
            m_same_row_haz_r  <= 1'b0;
            op_idx_r          <= '0;
            op_tag_r          <= '0;
            op_way_r          <= '0;
            op_beat_r         <= '0;
            op_exclusive_r    <= 1'b0;
            op_is_clean_r     <= 1'b0;
            op_is_halt_r      <= 1'b0;
            scan_idx_r        <= '0;
            init_idx_r        <= '0;
            wb_read_valid_r    <= 1'b0;
            fill_target_beat_r <= 64'b0;
            amo_old_word_r    <= 32'b0;
            amo_way_r         <= '0;
            amo_was_clean_r   <= 1'b0;
            bus_read_r        <= 1'b0;
            bus_write_r       <= 1'b0;
            bus_addr_r        <= 32'b0;
            bus_wdata_r       <= 64'b0;
            bus_mask_r        <= 8'b0;
            coh_req_r         <= COHERENT_NONE;
            coh_lock_r        <= 1'b0;
            coh_lock_addr_r   <= 32'b0;
            lock_cooldown_r   <= 1'b0;
            resp_valid_r      <= 1'b0;
            resp_fault_r      <= 1'b0;
            resp_rdata_r      <= 64'b0;
            clean_done_r      <= 1'b0;
            flushed_r         <= 1'b0;
            wb_err_r          <= 1'b0;
            wb_err_line_r     <= 32'b0;
            snp_cmd_r         <= SNOOP_NONE;
            snp_addr_r        <= 32'b0;
            snp_seen_r        <= 1'b0;
            snp_req_r         <= 1'b0;
            snp_wf_req_r      <= 1'b0;
            snp_eval_r        <= 1'b0;
            snp_wf_eval_r     <= 1'b0;
            snp_answered_r    <= 1'b0;
            snp_report_r      <= SNOOP_MISS;
            snp_way_r         <= '0;
            snp_supply_more_r <= 1'b0;
            snp_supply_ret_r  <= 1'b0;
            snp_rd_beat_r     <= '0;
            snp_ret_beat_r    <= '0;
            snp_line_r        <= '0;
        end
        else begin
            // Default one-cycle pulses.
            resp_valid_r     <= 1'b0;
            resp_fault_r     <= 1'b0;
            wb_err_r         <= 1'b0;
            lock_cooldown_r  <= 1'b0;
            snp_req_r        <= 1'b0;
            snp_wf_req_r     <= 1'b0;
            snp_eval_r       <= snp_req_r;
            snp_wf_eval_r    <= snp_wf_req_r;
            snp_supply_ret_r <= 1'b0;

            if (!clean_req) begin
                clean_done_r <= 1'b0;
            end

            // -----------------------------------------------------------------
            // 1. Snoop handling (always active, even during ST_INIT)
            // -----------------------------------------------------------------
            if (!snp_raw_lookup) begin
                snp_seen_r     <= 1'b0;
                snp_answered_r <= 1'b0;
            end
            else if (!snp_seen_r) begin
                snp_seen_r     <= 1'b1;
                snp_req_r      <= 1'b1;
                snp_cmd_r      <= coherence.snoop_command;
                snp_addr_r     <= coherence.snoop_address;
                snp_answered_r <= 1'b0;
            end

            if (snp_raw_wf) begin
                snp_wf_req_r <= 1'b1;
                snp_cmd_r    <= SNOOP_WRITE_FAILED;
                snp_addr_r   <= coherence.snoop_address;
            end

            if (snp_eval_r) begin
                if (res_valid_r && (res_addr_r[31:OFF_W] == snp_addr_r[31:OFF_W])) begin
                    res_valid_r <= 1'b0;
                end

                snp_answered_r <= 1'b1;
                if (!snp_hit) begin
                    snp_report_r      <= SNOOP_MISS;
                    snp_supply_more_r <= 1'b0;
                end
                else begin
                    snp_way_r    <= snp_hit_way;
                    snp_report_r <= (snp_rmesi[snp_hit_way] == MODIFIED) ? SNOOP_DIRTY : SNOOP_CLEAN;
                    if (snp_rmesi[snp_hit_way] == MODIFIED) begin
                        dirty_cnt_r <= dirty_cnt_r - 1'b1;
                    end
                    // Beat 0 was read from data BRAM on this edge (snp_need_bram=1).
                    snp_supply_ret_r  <= 1'b1;
                    snp_ret_beat_r    <= '0;
                    snp_supply_more_r <= (LINE_BEATS > 1);
                    snp_rd_beat_r     <= BEAT_BITS'(1);
                end
            end
            else if (snp_supply_more_r) begin
                snp_supply_ret_r <= 1'b1;
                snp_ret_beat_r   <= snp_rd_beat_r;
                if (snp_rd_beat_r == BEAT_BITS'(LINE_BEATS - 1)) begin
                    snp_supply_more_r <= 1'b0;
                end
                else begin
                    snp_rd_beat_r <= snp_rd_beat_r + 1'b1;
                end
            end

            if (snp_supply_ret_r) begin
                snp_line_r[snp_ret_beat_r] <= bram_rdata[snp_way_r];
            end

            if (snp_wf_eval_r && snp_hit) begin
                if (snp_rmesi[snp_hit_way] == MODIFIED) begin
                    dirty_cnt_r <= dirty_cnt_r - 1'b1;
                end
                wb_err_r      <= 1'b1;
                wb_err_line_r <= {snp_addr_r[31:OFF_W], {OFF_W{1'b0}}};
            end

            // -----------------------------------------------------------------
            // 2. CPU FSM
            // -----------------------------------------------------------------
            if (snp_abort_bus) begin
                bus_read_r      <= 1'b0;
                bus_write_r     <= 1'b0;
                coh_req_r       <= COHERENT_NONE;
                wb_read_valid_r <= 1'b0;
                if (op_is_clean_r || op_is_halt_r) begin
                    state <= ST_CLEAN_SCAN;
                end
                else begin
                    state <= ST_LOCK_REREAD;
                end
            end
            else begin
                case (state)
                    ST_INIT: begin
                        if (init_idx_r == IDX_W'(SETS - 1)) begin
                            init_idx_r <= '0;
                            state      <= ST_IDLE;
                        end
                        else begin
                            init_idx_r <= init_idx_r + 1'b1;
                        end
                    end

                    ST_IDLE: begin
                        if (halt_req && !flushed_r) begin
                            if (dirty_cnt_r == '0) begin
                                dirty_grp_r <= '0;
                                init_idx_r  <= '0;
                                state       <= ST_HALT_INV;
                            end
                            else begin
                                op_is_halt_r   <= 1'b1;
                                op_is_clean_r  <= 1'b0;
                                clean_single_r <= (dirty_cnt_r == DCNT_W'(1));
                                scan_in_grp_r  <= (dirty_cnt_r != DCNT_W'(1));
                                scan_idx_r     <= (dirty_cnt_r == DCNT_W'(1)) ? last_dirty_idx_r :
                                                  (any_dirty_grp ? ((IDX_W > DGRP_BITS) ? {first_dirty_grp, {DGRP_OFF_W{1'b0}}} : IDX_W'(first_dirty_grp)) : '0);
                                state          <= ST_CLEAN_SCAN;
                            end
                        end
                        else if (clean_req && !clean_done_r) begin
                            if (dirty_cnt_r == '0) begin
                                dirty_grp_r  <= '0;
                                clean_done_r <= 1'b1;
                            end
                            else begin
                                op_is_clean_r  <= 1'b1;
                                op_is_halt_r   <= 1'b0;
                                clean_single_r <= (dirty_cnt_r == DCNT_W'(1));
                                scan_in_grp_r  <= (dirty_cnt_r != DCNT_W'(1));
                                scan_idx_r     <= (dirty_cnt_r == DCNT_W'(1)) ? last_dirty_idx_r :
                                                  (any_dirty_grp ? ((IDX_W > DGRP_BITS) ? {first_dirty_grp, {DGRP_OFF_W{1'b0}}} : IDX_W'(first_dirty_grp)) : '0);
                                state          <= ST_CLEAN_SCAN;
                            end
                        end
                        else if (req_valid && req_ready) begin
                            m_addr           <= req_addr;
                            m_write          <= req_write;
                            m_size           <= req_size;
                            m_unsigned       <= req_unsigned;
                            m_amo            <= req_amo;
                            m_wdata          <= req_wdata;
                            m_uncached       <= !is_cacheable(req_addr);
                            m_locked         <= 1'b0;
                            m_same_row_haz_r <= 1'b0;
                            state            <= ST_LOOKUP;
                        end
                    end

                    ST_LOOKUP: begin
                        if (snp_busy || m_same_row_haz_r) begin
                            m_same_row_haz_r <= 1'b0;
                            state            <= ST_LOCK_REREAD;
                        end
                        else if (m_uncached) begin
                            bus_read_r  <= !m_write;
                            bus_write_r <= m_write;
                            bus_addr_r  <= {m_addr[31:3], 3'b000};
                            bus_wdata_r <= make_store_data(m_size, m_addr[2:0], m_wdata);
                            bus_mask_r  <= make_store_mask(m_size, m_addr[2:0]);
                            coh_req_r   <= COHERENT_NONE;
                            state       <= ST_UNCACHED;
                        end
                        else if (lookup_sc_fail) begin
                            res_valid_r <= 1'b0;
                            if (m_locked) begin
                                coh_lock_r      <= 1'b0;
                                m_locked        <= 1'b0;
                                lock_cooldown_r <= 1'b1;
                            end
                            if (req_valid && req_ready) begin
                                m_addr           <= req_addr;
                                m_write          <= req_write;
                                m_size           <= req_size;
                                m_unsigned       <= req_unsigned;
                                m_amo            <= req_amo;
                                m_wdata          <= req_wdata;
                                m_uncached       <= !is_cacheable(req_addr);
                                m_locked         <= 1'b0;
                                m_same_row_haz_r <= 1'b0;
                                state            <= ST_LOOKUP;
                            end
                            else begin
                                state <= ST_IDLE;
                            end
                        end
                        else if ((is_sc || is_rmw) && !m_locked) begin
                            coh_lock_r      <= 1'b1;
                            coh_lock_addr_r <= m_addr;
                            state           <= ST_LOCK_WAIT;
                        end
                        else if (lookup_load_hit) begin
                            if (is_lr) begin
                                res_valid_r <= 1'b1;
                                res_addr_r  <= m_addr[31:RES_OFF_W];
                            end
                            if (req_valid && req_ready) begin
                                m_addr           <= req_addr;
                                m_write          <= req_write;
                                m_size           <= req_size;
                                m_unsigned       <= req_unsigned;
                                m_amo            <= req_amo;
                                m_wdata          <= req_wdata;
                                m_uncached       <= !is_cacheable(req_addr);
                                m_locked         <= 1'b0;
                                m_same_row_haz_r <= 1'b0;
                                state            <= ST_LOOKUP;
                            end
                            else begin
                                state <= ST_IDLE;
                            end
                        end
                        else if (lookup_store_hit) begin
                            if (lookup_store_promote) begin
                                dirty_cnt_r                 <= dirty_cnt_r + 1'b1;
                                last_dirty_idx_r            <= m_idx;
                                dirty_grp_r[idx_to_grp(m_idx)] <= 1'b1;
                            end
                            if (is_sc) begin
                                res_valid_r <= 1'b0;
                            end
                            if (m_locked) begin
                                coh_lock_r      <= 1'b0;
                                m_locked        <= 1'b0;
                                lock_cooldown_r <= 1'b1;
                                state           <= ST_IDLE;
                            end
                            else if (req_valid && req_ready) begin
                                m_addr           <= req_addr;
                                m_write          <= req_write;
                                m_size           <= req_size;
                                m_unsigned       <= req_unsigned;
                                m_amo            <= req_amo;
                                m_wdata          <= req_wdata;
                                m_uncached       <= !is_cacheable(req_addr);
                                m_locked         <= 1'b0;
                                m_same_row_haz_r <= (req_addr[OFF_W +: IDX_W] == m_idx);
                                state            <= ST_LOOKUP;
                            end
                            else begin
                                state <= ST_IDLE;
                            end
                        end
                        else if (lookup_amo_ready) begin
                            amo_old_word_r  <= m_addr[2] ? bram_rdata[cpu_hit_way][63:32]
                                                         : bram_rdata[cpu_hit_way][31:0];
                            amo_way_r       <= cpu_hit_way;
                            amo_was_clean_r <= (cpu_rmesi[cpu_hit_way] != MODIFIED);
                            state           <= ST_AMO_WRITE;
                        end
                        else if (cpu_resident && (m_write || is_rmw)) begin
                            op_idx_r   <= m_idx;
                            op_tag_r   <= m_tag;
                            op_way_r   <= cpu_hit_way;
                            bus_addr_r <= {m_addr[31:OFF_W], {OFF_W{1'b0}}};
                            coh_req_r  <= COHERENT_UPGRADE;
                            state      <= ST_UPGRADE;
                        end
                        else begin
                            op_idx_r       <= m_idx;
                            op_tag_r       <= cpu_rtag[cpu_victim_way];
                            op_way_r       <= cpu_victim_way;
                            op_beat_r      <= '0;
                            op_exclusive_r <= m_write || is_rmw;
                            op_is_clean_r  <= 1'b0;
                            op_is_halt_r   <= 1'b0;
                            if (cpu_rmesi[cpu_victim_way] == MODIFIED) begin
                                wb_read_valid_r <= 1'b0;
                                state <= ST_WB_READ;
                            end
                            else begin
                                bus_read_r  <= 1'b1;
                                bus_write_r <= 1'b0;
                                bus_addr_r  <= {m_addr[31:OFF_W], {OFF_W{1'b0}}};
                                bus_mask_r  <= 8'hff;
                                coh_req_r   <= (m_write || is_rmw) ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                                state       <= ST_FILL;
                            end
                        end
                    end

                    ST_LOCK_WAIT: begin
                        if (!coherence.lock_wait) begin
                            m_locked <= 1'b1;
                            state    <= ST_LOCK_REREAD;
                        end
                    end

                    ST_LOCK_REREAD: begin
                        if (!snp_busy && !snp_need_bram) begin
                            state <= ST_LOOKUP;
                        end
                    end

                    ST_UPGRADE: begin
                        if (!coherence.upgrade_wait && !snp_busy) begin
                            coh_req_r <= COHERENT_NONE;
                            if (!is_rmw) begin
                                // Commit store directly on upgrade completion to prevent livelock.
                                dirty_cnt_r                    <= dirty_cnt_r + 1'b1;
                                last_dirty_idx_r               <= op_idx_r;
                                dirty_grp_r[idx_to_grp(op_idx_r)] <= 1'b1;
                                if (is_sc) begin
                                    res_valid_r <= 1'b0;
                                end
                                if (m_locked) begin
                                    coh_lock_r      <= 1'b0;
                                    m_locked        <= 1'b0;
                                    lock_cooldown_r <= 1'b1;
                                end
                                resp_valid_r <= 1'b1;
                                resp_fault_r <= 1'b0;
                                resp_rdata_r <= 64'd0;
                                state        <= ST_IDLE;
                            end
                            else begin
                                state <= ST_LOCK_REREAD;
                            end
                        end
                    end

                    ST_WB_READ: begin
                        if (wb_read_valid_r) begin
                            wb_buf[op_beat_r] <= bram_rdata[op_way_r];
                            wb_read_valid_r    <= 1'b0;
            fill_target_beat_r <= 64'b0;
                            if (op_beat_r == BEAT_BITS'(LINE_BEATS - 1)) begin
                                op_beat_r   <= '0;
                                bus_read_r  <= 1'b0;
                                bus_write_r <= 1'b1;
                                bus_addr_r  <= {op_tag_r, op_idx_r, {OFF_W{1'b0}}};
                                bus_wdata_r <= (LINE_BEATS == 1) ? bram_rdata[op_way_r] : wb_buf[0];
                                bus_mask_r  <= 8'hff;
                                coh_req_r   <= COHERENT_WRITEBACK;
                                state       <= ST_WB_SEND;
                            end
                            else begin
                                op_beat_r <= op_beat_r + 1'b1;
                            end
                        end
                        else if (!snp_busy && !snp_need_bram) begin
                            wb_read_valid_r <= 1'b1;
                        end
                    end

                    ST_WB_SEND: begin
                        if (!cache_bus.data_wait && !snp_busy) begin
                            if (cache_bus.data_error) begin
                                bus_write_r   <= 1'b0;
                                coh_req_r     <= COHERENT_NONE;
                                wb_err_r      <= 1'b1;
                                wb_err_line_r <= {bus_addr_r[31:OFF_W], {OFF_W{1'b0}}};
                                dirty_cnt_r   <= dirty_cnt_r - 1'b1;
                                if (op_is_clean_r || op_is_halt_r) begin
                                    state <= ST_CLEAN_SCAN;
                                end
                                else begin
                                    op_beat_r   <= '0;
                                    bus_read_r  <= 1'b1;
                                    bus_addr_r  <= {m_addr[31:OFF_W], {OFF_W{1'b0}}};
                                    bus_mask_r  <= 8'hff;
                                    coh_req_r   <= op_exclusive_r ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                                    state       <= ST_FILL;
                                end
                            end
                            else if (wb_last) begin
                                bus_write_r <= 1'b0;
                                coh_req_r   <= COHERENT_NONE;
                                dirty_cnt_r <= dirty_cnt_r - 1'b1;
                                if (op_is_clean_r || op_is_halt_r) begin
                                    state <= ST_CLEAN_SCAN;
                                end
                                else begin
                                    op_beat_r   <= '0;
                                    bus_read_r  <= 1'b1;
                                    bus_addr_r  <= {m_addr[31:OFF_W], {OFF_W{1'b0}}};
                                    bus_mask_r  <= 8'hff;
                                    coh_req_r   <= op_exclusive_r ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                                    state       <= ST_FILL;
                                end
                            end
                            else begin
                                op_beat_r   <= op_beat_r + 1'b1;
                                bus_addr_r  <= bus_addr_r + 32'd8;
                                bus_wdata_r <= wb_buf[op_beat_r + 1'b1];
                            end
                        end
                    end

                    ST_FILL: begin
                        if (!cache_bus.data_wait && !snp_busy) begin
                            if (cache_bus.data_error) begin
                                bus_read_r <= 1'b0;
                                coh_req_r  <= COHERENT_NONE;
                                if (m_locked) begin
                                    coh_lock_r      <= 1'b0;
                                    m_locked        <= 1'b0;
                                    lock_cooldown_r <= 1'b1;
                                end
                                resp_valid_r <= 1'b1;
                                resp_fault_r <= 1'b1;
                                state        <= ST_IDLE;
                            end
                            else begin
                                if (fill_is_target_beat) begin
                                    fill_target_beat_r <= cache_bus.data_read_data;
                                end
                                if (!fill_last) begin
                                    op_beat_r  <= op_beat_r + 1'b1;
                                    bus_addr_r <= bus_addr_r + 32'd8;
                                end
                                else begin
                                    bus_read_r <= 1'b0;
                                    coh_req_r  <= COHERENT_NONE;
                                    if (is_rmw) begin
                                        state <= ST_LOCK_REREAD;
                                    end
                                    else if (m_write) begin
                                        // Store bytes were merged into the target beat; line is MODIFIED.
                                        dirty_cnt_r                       <= dirty_cnt_r + 1'b1;
                                        last_dirty_idx_r                  <= op_idx_r;
                                        dirty_grp_r[idx_to_grp(op_idx_r)] <= 1'b1;
                                        if (is_sc) begin
                                            res_valid_r <= 1'b0;
                                        end
                                        if (m_locked) begin
                                            coh_lock_r      <= 1'b0;
                                            m_locked        <= 1'b0;
                                            lock_cooldown_r <= 1'b1;
                                        end
                                        resp_valid_r <= 1'b1;
                                        resp_fault_r <= 1'b0;
                                        resp_rdata_r <= 64'd0;
                                        state        <= ST_IDLE;
                                    end
                                    else begin
                                        // Normal load or LR completes directly on final refill beat!
                                        if (is_lr) begin
                                            res_valid_r <= 1'b1;
                                            res_addr_r  <= m_addr[31:RES_OFF_W];
                                        end
                                        resp_valid_r <= 1'b1;
                                        resp_fault_r <= 1'b0;
                                        resp_rdata_r <= extract_load_data(
                                            fill_is_target_beat ? cache_bus.data_read_data : fill_target_beat_r,
                                            m_size, m_unsigned, m_addr[2:0]);
                                        state        <= ST_IDLE;
                                    end
                                end
                            end
                        end
                    end

                    ST_AMO_WRITE: begin
                        if (!snp_busy) begin
                            if (amo_was_clean_r) begin
                                dirty_cnt_r                    <= dirty_cnt_r + 1'b1;
                                last_dirty_idx_r               <= m_idx;
                                dirty_grp_r[idx_to_grp(m_idx)] <= 1'b1;
                            end
                            coh_lock_r      <= 1'b0;
                            m_locked        <= 1'b0;
                            lock_cooldown_r <= 1'b1;
                            resp_valid_r    <= 1'b1;
                            resp_fault_r    <= 1'b0;
                            resp_rdata_r    <= {32'b0, amo_old_word_r};
                            state           <= ST_IDLE;
                        end
                    end

                    ST_UNCACHED: begin
                        if (!cache_bus.data_wait) begin
                            bus_read_r   <= 1'b0;
                            bus_write_r  <= 1'b0;
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= cache_bus.data_error;
                            resp_rdata_r <= extract_load_data(cache_bus.data_read_data, m_size, m_unsigned, m_addr[2:0]);
                            state        <= ST_IDLE;
                        end
                    end

                    ST_CLEAN_SCAN: begin
                        if (!snp_busy && !snp_need_bram) begin
                            if (dirty_cnt_r == '0) begin
                                dirty_grp_r   <= '0;
                                scan_in_grp_r <= 1'b0;
                                if (op_is_halt_r) begin
                                    op_is_halt_r <= 1'b0;
                                    init_idx_r   <= '0;
                                    state        <= ST_HALT_INV;
                                end
                                else begin
                                    clean_done_r  <= 1'b1;
                                    op_is_clean_r <= 1'b0;
                                    state         <= ST_IDLE;
                                end
                            end
                            else if (!scan_in_grp_r && !clean_single_r) begin
                                scan_idx_r    <= any_dirty_grp ? ((IDX_W > DGRP_BITS) ? {first_dirty_grp, {DGRP_OFF_W{1'b0}}} : IDX_W'(first_dirty_grp)) : '0;
                                scan_in_grp_r <= 1'b1;
                            end
                            else begin
                                state <= ST_CLEAN_CHECK;
                            end
                        end
                    end

                    ST_CLEAN_CHECK: begin
                        if (snp_busy) begin
                            state <= ST_CLEAN_SCAN;
                        end
                        else if (clean_found_dirty) begin
                            op_idx_r        <= scan_idx_r;
                            op_way_r        <= clean_dirty_way;
                            op_tag_r        <= cpu_rtag[clean_dirty_way];
                            op_beat_r       <= '0;
                            wb_read_valid_r <= 1'b0;
                            state           <= ST_WB_READ;
                        end
                        else if (clean_single_r) begin
                            // Fallback if last_dirty_idx_r was already cleaned by a snoop.
                            clean_single_r <= 1'b0;
                            scan_in_grp_r  <= 1'b0;
                            state          <= ST_CLEAN_SCAN;
                        end
                        else if (scan_grp_last) begin
                            dirty_grp_r[idx_to_grp(scan_idx_r)] <= 1'b0;
                            scan_in_grp_r                       <= 1'b0;
                            state                               <= ST_CLEAN_SCAN;
                        end
                        else begin
                            // Pipelined 1 set/cycle scan within the active dirty group!
                            scan_idx_r <= scan_next_idx;
                            state      <= ST_CLEAN_CHECK;
                        end
                    end

                    ST_HALT_INV: begin
                        if (init_idx_r == IDX_W'(SETS - 1)) begin
                            init_idx_r <= '0;
                            flushed_r  <= 1'b1;
                            state      <= ST_IDLE;
                        end
                        else begin
                            init_idx_r <= init_idx_r + 1'b1;
                        end
                    end

                    default: begin
                        state <= ST_IDLE;
                    end
                endcase
            end
        end
    end
endmodule
