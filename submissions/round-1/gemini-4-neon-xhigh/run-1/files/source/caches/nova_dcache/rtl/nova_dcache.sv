`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "coherence_pkg.vh"
`include "nova_pkg.vh"
`include "dcache_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "nova_dcache_if.vh"

// BRAM-backed 2-way set-associative MESI coherent data cache (32-byte lines,
// 4 x 64-bit fabric beats, 64-bit native core reads & writes, RV32A LR/SC/AMO
// with bus line locking, and optional 2nd read-only hit port for dual-load).
//
// MESI state bits are packed alongside tags inside the True Dual-Port tag BRAMs
// ({state[1:0], tag}) and initialized sequentially on reset (zero state/dirty FFs).
//
// Core hit timing (Port 0):
//   - Cycle T: req_valid & req_ready -> synchronous BRAM tag + data lookup
//   - Cycle T+1: on hit (load in S/E/M; store in E/M), resp_valid=1 (back-to-back
//     loads accept a new request on the same cycle for 1 load/cycle throughput).
//   - Ordinary FENCE completes in 1 cycle because MESI dirty lines are already
//     coherently visible to peers via Port B snoops.
//   - FENCE.I (clean_req) and HALT (halt_req) scan tag BRAMs sequentially at 1
//     set/cycle and write back every MODIFIED line to RAM.
//
// Snoop path (Port B of True Dual-Port BRAM):
//   - Handles SNOOP_READ, SNOOP_INVALIDATE, and SNOOP_WRITE_FAILED independently
//     of core waits, updating MESI state directly through Port B of tag BRAMs.
module nova_dcache #(
    parameter int DIDX_W      = dcache_uarch_pkg::DIDX_W,
    parameter int DWAYS       = dcache_uarch_pkg::DWAYS,
    parameter int DLINE_BYTES = dcache_uarch_pkg::DLINE_BYTES,
    parameter bit DUAL_READ   = dcache_uarch_pkg::DUAL_READ,
    parameter bit PIPE_MODE   = 1'b0
) (
    input  logic clk,
    input  logic n_rst,
    nova_dcache_if.cache dcache,
    cache_fabric_if.dcache cache_bus,
    coherent_bus_if.cache coherence
);
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import nova_pkg::*;

    localparam int SETS        = 1 << DIDX_W;
    localparam int OFFSET_W    = $clog2(DLINE_BYTES); // 5 for 32-byte lines
    localparam int TAG_W       = 32 - DIDX_W - OFFSET_W;
    localparam int TAG_ENTRY_W = 2 + TAG_W;           // {state[1:0], tag}
    localparam int BEATS       = DLINE_BYTES / BEAT_BYTES; // 4
    localparam int BEAT_IDX_W  = $clog2(BEATS);            // 2
    localparam int DATA_W      = DIDX_W + BEAT_IDX_W;      // {set, beat}

    // Helper: address inside installed cacheable RAM (folds to bit-compare for power-of-2 RAM_BYTES)
    function automatic logic in_installed_ram(input logic [31:0] addr);
        return memory_map_pkg::is_cacheable(addr) &&
               (addr >= memory_map_pkg::RAM_BASE) &&
               (addr < (memory_map_pkg::RAM_BASE + soc_config_pkg::RAM_BYTES));
    endfunction

    // Helper: compute 8-byte lane mask and shifted 64-bit store data
    function automatic logic [7:0] calc_mask(input logic [2:0] boff, input logic [1:0] sz);
        case (sz)
            2'b00:   return 8'h01 << boff;
            2'b01:   return 8'h03 << boff;
            2'b10:   return 8'h0f << boff;
            default: return 8'hff;
        endcase
    endfunction

    function automatic logic [63:0] pack_wdata(input logic [2:0] boff, input logic [1:0] sz, input logic [63:0] wd);
        case (sz)
            2'b00:   return {8{wd[7:0]}};
            2'b01:   return {4{wd[15:0]}};
            2'b10:   return {2{wd[31:0]}};
            default: return wd;
        endcase
    endfunction

    function automatic logic [63:0] extract_rdata(input logic [2:0] boff, input logic [1:0] sz, input logic [63:0] beat);
        logic [63:0] shifted;
        shifted = beat >> {boff, 3'b000};
        case (sz)
            2'b00:   return {56'd0, shifted[7:0]};
            2'b01:   return {48'd0, shifted[15:0]};
            2'b10:   return {32'd0, shifted[31:0]};
            default: return beat;
        endcase
    endfunction

    // Sign-extend LB/LH and NaN-box FLW before registering resp_rdata_r so cores forward
    // dcache.resp_rdata directly from Stage M2 -> E1 as a 0-level FF (2-cycle load-use!).
    function automatic logic [63:0] extract_load_op(input logic [2:0] boff, input lsu_op_t op, input logic [63:0] beat);
        logic [63:0] shifted;
        shifted = beat >> {boff, 3'b000};
        case (op)
            LSU_LB:  return {32'd0, {24{shifted[7]}},  shifted[7:0]};
            LSU_LBU: return {56'd0, shifted[7:0]};
            LSU_LH:  return {32'd0, {16{shifted[15]}}, shifted[15:0]};
            LSU_LHU: return {48'd0, shifted[15:0]};
            LSU_FLW: return {32'hffff_ffff, shifted[31:0]};
            LSU_FLD: return beat;
            default: return {32'd0, shifted[31:0]};
        endcase
    endfunction

    // =========================================================================
    // BRAM Storage (True Dual-Port: Port A = Core/Fill/WB, Port B = Snoop)
    // =========================================================================
    (* ram_style = "block" *) logic [63:0]            data_w0 [0:(SETS*BEATS)-1];
    (* ram_style = "block" *) logic [63:0]            data_w1 [0:(SETS*BEATS)-1];
    (* ram_style = "block" *) logic [TAG_ENTRY_W-1:0] tag_w0  [0:SETS-1];
    (* ram_style = "block" *) logic [TAG_ENTRY_W-1:0] tag_w1  [0:SETS-1];

    // PLRU in LUTRAM (registered 1-cycle update removes tag_w0/w1 -> plru/WE path!)
    (* ram_style = "distributed" *) logic plru [0:SETS-1];

    logic              plru_we_r;
    logic [DIDX_W-1:0] plru_set_r;
    logic              plru_val_r;

    // =========================================================================
    // LR/SC Reservation Register (4-byte word granularity, cleared by peer snoops)
    // =========================================================================
    logic        resv_valid;
    logic [31:2] resv_word_addr;

    // =========================================================================
    // Main Core / Miss / Coherence / Atomic FSM
    // =========================================================================
    typedef enum logic [4:0] {
        DC_INIT          = 5'd0,
        DC_IDLE          = 5'd1,
        DC_LOOKUP        = 5'd2,
        DC_RETRY_READ    = 5'd3,
        DC_UNCACHED_REQ  = 5'd4,
        DC_UPGRADE_REQ   = 5'd5,
        DC_WB_READ       = 5'd6,
        DC_WB_SEND       = 5'd7,
        DC_WB_EVICT      = 5'd8,
        DC_FILL_REQ      = 5'd9,
        DC_FILL_APPLY    = 5'd10,
        DC_LOCK_ACQ      = 5'd11,
        DC_AMO_COMMIT    = 5'd12,
        DC_SPLIT_HI      = 5'd13,
        DC_CLEAN_RD      = 5'd14,
        DC_CLEAN_CHK     = 5'd15,
        DC_CLEAN_READ    = 5'd16,
        DC_CLEAN_SEND    = 5'd17,
        DC_RESP_HOLD     = 5'd18,
        DC_ST_COMMIT     = 5'd19,
        DC_AMO_EXEC      = 5'd20,
        DC_MISS_DECIDE   = 5'd21
    } dc_state_t;

    (* max_fanout = 16 *) dc_state_t dc_state;
    logic [DIDX_W-1:0]  scan_ptr;
    logic               req_write_r;
    logic               req_atomic_r;
    (* max_fanout = 16 *) lsu_op_t   req_op_r;
    logic [31:0]        req_addr_r;
    logic [31:0]        req_addr_p4_r;
    logic [1:0]         req_size_r;
    logic [63:0]        req_wdata_r;
    (* max_fanout = 16 *) logic req_split_r;     // 4-byte-aligned 64-bit FLD/FSD (addr[2]==1)
    (* max_fanout = 16 *) logic req_split_phase; // 0 = low word (addr), 1 = high word (addr+4)
    logic               req_locked_r;    // 1 after DC_LOCK_ACQ granted lock for SC/AMO
    logic               req_in_ram_r;    // Pre-decoded in_installed_ram(eff_addr)
    logic [31:0]        split_lo_rdata;

    // 1-entry pending buffer for PIPE_MODE speculative back-to-back acceptance in DC_LOOKUP
    logic               pend_valid_r;
    logic               pend_write_r;
    logic               pend_atomic_r;
    lsu_op_t            pend_op_r;
    logic [31:0]        pend_addr_r;
    logic [1:0]         pend_size_r;
    logic [63:0]        pend_wdata_r;
    logic               pend_split_r;
    logic               pend_in_ram_r;

    // Registered tag/data snapshot for DC_MISS_DECIDE (severs tag_w0/w1 -> miss/WB/atomic logic!)
    logic [TAG_ENTRY_W-1:0] miss_pa_te_w0_r;
    logic [TAG_ENTRY_W-1:0] miss_pa_te_w1_r;
    logic [31:0]            miss_lkp_rword_r;
    logic                   miss_snoop_conf_r;
    logic               is_halt_scan;
    logic               is_clean_scan;
    logic               resp_valid_r;
    logic               resp_fault_r;
    logic [63:0]        resp_rdata_r;
    logic               clean_done_r;
    logic               flushed_r;
    logic               fence_done_r;

    // Miss / fill / writeback working registers
    logic               miss_way;
    logic [DIDX_W-1:0]  miss_set;
    logic [TAG_W-1:0]   miss_tag;
    logic [TAG_W-1:0]   wb_tag;
    logic [DIDX_W-1:0]  wb_set;
    logic               wb_way;
    logic               wb_snooped_r;
    logic [BEAT_IDX_W-1:0]  beat_cnt;
    logic               wb_beat0_done;
    logic [63:0]        wb_buf [0:BEATS-1];
    logic               fill_shared_seen;
    logic               fill_inv_victim_r;
    logic [63:0]        fill_hit_beat;
    logic [31:0]        amo_old_word;
    logic [31:0]        amo_new_word_r;
    logic               amo_need_write;
    logic               st_way_r;
    logic               st_need_mod_r;
    logic               st_is_split_r;
    logic [63:0]        st_wdata_r;
    logic [7:0]         st_wmask_r;

    // 1-entry Store Commit Buffer (PIPE_MODE): overlaps store-hit BRAM write with next op's DC_LOOKUP
    logic                  stb_v;
    logic                  stb_age0;
    logic                  stb_way;
    logic                  stb_need_mod;
    logic [DIDX_W-1:0]     stb_set;
    logic [TAG_W-1:0]      stb_tag;
    logic [BEAT_IDX_W-1:0] stb_beat;
    logic [31:0]           stb_addr;
    logic [63:0]           stb_wdata;
    logic [7:0]            stb_wmask;

    logic               lock_req_r;
    logic [31:0]        lock_addr_r;
    logic               pa_any_write;
    logic               snp_pa_block;
    logic               amo_snoop_stall;
    logic               fill_apply_snoop_stall;

    // Registered fabric outputs
    logic               bus_rd_r;
    logic               bus_wr_r;
    logic [31:0]        bus_addr_r;
    logic [63:0]        bus_wdata_r;
    logic [7:0]         bus_mask_r;
    coherent_request_t  coh_req_r;

    assign cache_bus.data_read       = bus_rd_r;
    assign cache_bus.data_write      = bus_wr_r;
    assign cache_bus.data_address    = bus_addr_r;
    assign cache_bus.data_write_data = bus_wdata_r;
    assign cache_bus.data_mask       = bus_mask_r;
    assign coherence.request         = coh_req_r;
    assign coherence.lock            = lock_req_r;
    assign coherence.lock_address    = lock_addr_r;

    // AMO ALU instance
    logic [31:0] amo_new_word;
    nova_amo_alu u_amo_alu (
        .op      (req_op_r),
        .old_val (amo_old_word),
        .src_val (req_wdata_r[31:0]),
        .new_val (amo_new_word)
    );

    // =========================================================================
    // Snoop FSM (Port B of TDP BRAMs: reads data & reads/writes tag+state)
    // =========================================================================
    typedef enum logic [2:0] {
        SNP_IDLE    = 3'd0,
        SNP_TAG_CMP = 3'd1,
        SNP_RD_DATA = 3'd2,
        SNP_HOLD    = 3'd3,
        SNP_WB_FAIL = 3'd4
    } snp_state_t;

    (* max_fanout = 8 *) snp_state_t snp_state;
    snoop_command_t     snp_cmd_r;
    logic [31:0]        snp_addr_r;
    logic [DIDX_W-1:0]  snp_set_r;
    logic [TAG_W-1:0]   snp_tag_r;
    logic               snp_tag_wr_r;
    (* max_fanout = 16 *) logic snp_hit_way_r;
    logic               snp_was_dirty_r;
    logic [BEAT_IDX_W-1:0]  snp_beat_r;
    logic [BEAT_IDX_W-1:0]  snp_cap_beat_r;
    logic               snp_cap_en_r;
    snoop_response_t    snp_resp_r;
    beat_t [BEATS-1:0]  snp_line_r;
    logic [31:0]        last_dirty_line;
    logic [DIDX_W-1:0]  last_dirty_set;
    logic               last_dirty_way;

    // Port B BRAM read outputs
    logic [63:0]            pb_data_w0, pb_data_w1;
    logic [TAG_ENTRY_W-1:0] pb_te_w0,   pb_te_w1;
    cache_state_t           pb_st_w0,   pb_st_w1;
    logic [TAG_W-1:0]       pb_tag_w0,  pb_tag_w1;

    assign pb_st_w0  = cache_state_t'(pb_te_w0[TAG_ENTRY_W-1 -: 2]);
    assign pb_tag_w0 = pb_te_w0[TAG_W-1:0];
    assign pb_st_w1  = cache_state_t'(pb_te_w1[TAG_ENTRY_W-1 -: 2]);
    assign pb_tag_w1 = pb_te_w1[TAG_W-1:0];

    // Snoop match signals (evaluated in SNP_TAG_CMP when pb_te_w0/w1 are valid)
    logic         snp_hit_w0;
    logic         snp_hit_w1;
    logic         snp_hit;
    logic         snp_way;
    cache_state_t snp_hit_state;
    logic         snp_commit_edge;

    assign snp_hit_w0    = (pb_st_w0 != INVALID) && (pb_tag_w0 == snp_tag_r);
    assign snp_hit_w1    = (pb_st_w1 != INVALID) && (pb_tag_w1 == snp_tag_r);
    assign snp_hit       = snp_hit_w0 || snp_hit_w1;
    assign snp_way       = snp_hit_w1;
    assign snp_hit_state = snp_hit_w1 ? pb_st_w1 : pb_st_w0;
    // Registered 1 cycle after SNP_TAG_CMP so Port B tag BRAM never feeds its own WEBWE!
    assign snp_commit_edge = snp_tag_wr_r && (coherence.snoop_command != SNOOP_NONE);

    // Port B BRAM controls (data read + tag read/write)
    logic                   pb_data_rd_en;
    logic [DATA_W-1:0]      pb_data_addr;
    logic                   pb_tag_rd_en;
    logic                   pb_we_w0_tag, pb_we_w1_tag;
    logic [DIDX_W-1:0]      pb_tag_addr;
    logic [TAG_ENTRY_W-1:0] pb_wtag_entry;
    logic                   pb_tag_busy_wr;

    always_comb begin
        pb_data_rd_en = 1'b0;
        pb_data_addr  = {snp_set_r, snp_beat_r};
        pb_tag_rd_en  = 1'b0;
        pb_we_w0_tag  = 1'b0;
        pb_we_w1_tag  = 1'b0;
        pb_tag_addr   = coherence.snoop_address[OFFSET_W +: DIDX_W];
        pb_wtag_entry = '0;

        if (snp_state == SNP_WB_FAIL) begin
            pb_we_w0_tag  = !last_dirty_way;
            pb_we_w1_tag  =  last_dirty_way;
            pb_tag_addr   = last_dirty_set;
            pb_wtag_entry = {INVALID, {TAG_W{1'b0}}};
        end
        else if (snp_state == SNP_IDLE && (dc_state != DC_INIT) && !snp_pa_block &&
                 (coherence.snoop_command == SNOOP_READ || coherence.snoop_command == SNOOP_INVALIDATE)) begin
            pb_tag_rd_en = 1'b1;
            pb_tag_addr  = coherence.snoop_address[OFFSET_W +: DIDX_W];
        end
        else if (snp_state == SNP_TAG_CMP) begin
            // Unconditionally prefetch beat 0 of snp_set_r (captured in SNP_RD_DATA via snp_hit_way_r)
            pb_data_rd_en = 1'b1;
            pb_data_addr  = {snp_set_r, {BEAT_IDX_W{1'b0}}};
        end
        else if (snp_state == SNP_RD_DATA) begin
            pb_data_rd_en = 1'b1;
            pb_data_addr  = {snp_set_r, snp_beat_r};
            if (snp_commit_edge) begin
                pb_we_w0_tag  = !snp_hit_way_r;
                pb_we_w1_tag  =  snp_hit_way_r;
                pb_tag_addr   = snp_set_r;
                pb_wtag_entry = {(snp_cmd_r == SNOOP_INVALIDATE) ? INVALID : SHARED, snp_tag_r};
            end
        end
    end

    // Registered snoop tag-write busy flag (severs fabric -> dcache -> core combinational path!)
    assign pb_tag_busy_wr           = (snp_state == SNP_TAG_CMP) || snp_tag_wr_r || (snp_state == SNP_WB_FAIL);
    assign coherence.snoop_response = snp_resp_r;
    assign coherence.snoop_line     = snp_line_r;

    // Detect if snoop hits a line currently active in the main FSM
    logic snp_hits_req_line;
    logic snp_hits_wb_line;
    assign snp_hits_req_line = snp_commit_edge && (snp_set_r == req_addr_r[OFFSET_W +: DIDX_W]) &&
                               (snp_tag_r == req_addr_r[31 -: TAG_W]);
    assign snp_hits_wb_line  = snp_commit_edge && (snp_set_r == wb_set) && (snp_tag_r == wb_tag);

    // =========================================================================
    // Port A BRAM Control (Core Lookup, Store Hit, Fill Write, WB/Clean Read)
    // =========================================================================
    logic [63:0]            pa_data_w0, pa_data_w1;
    logic [TAG_ENTRY_W-1:0] pa_te_w0,   pa_te_w1;
    cache_state_t           pa_st_w0,   pa_st_w1;
    logic [TAG_W-1:0]       pa_tag_w0,  pa_tag_w1;

    assign pa_st_w0  = cache_state_t'(pa_te_w0[TAG_ENTRY_W-1 -: 2]);
    assign pa_tag_w0 = pa_te_w0[TAG_W-1:0];
    assign pa_st_w1  = cache_state_t'(pa_te_w1[TAG_ENTRY_W-1 -: 2]);
    assign pa_tag_w1 = pa_te_w1[TAG_W-1:0];

    logic [DIDX_W-1:0]     req_set;
    logic [TAG_W-1:0]      req_tag;
    logic [BEAT_IDX_W-1:0] req_beat;
    logic [2:0]            req_boff;
    logic [1:0]            eff_size;
    logic [31:0]           eff_addr;
    logic [63:0]           eff_wdata;

    assign eff_addr  = req_addr_r;
    assign eff_size  = req_split_r ? 2'b10 : req_size_r;
    assign eff_wdata = req_wdata_r;
    assign req_set   = eff_addr[OFFSET_W +: DIDX_W];
    assign req_tag   = eff_addr[31 -: TAG_W];
    assign req_beat  = eff_addr[3 +: BEAT_IDX_W];
    assign req_boff  = eff_addr[2:0];

    // Extract load data from BOTH ways in parallel with tag compare -> 1 LUT final way mux!
    logic [63:0] lkp_ext_w0;
    logic [63:0] lkp_ext_w1;
    logic [63:0] lkp_ext_word_w0;
    logic [63:0] lkp_ext_word_w1;
    logic [63:0] lkp_rdata;
    logic [31:0] lkp_rword;

    assign lkp_ext_w0      = extract_load_op(req_boff, req_op_r, pa_data_w0);
    assign lkp_ext_w1      = extract_load_op(req_boff, req_op_r, pa_data_w1);
    assign lkp_ext_word_w0 = extract_rdata(req_boff, 2'b10, pa_data_w0);
    assign lkp_ext_word_w1 = extract_rdata(req_boff, 2'b10, pa_data_w1);
    assign lkp_rdata       = lkp_hit_w1 ? lkp_ext_w1 : lkp_ext_w0;
    assign lkp_rword       = lkp_hit_w1 ? lkp_ext_word_w1[31:0] : lkp_ext_word_w0[31:0];

    // Tag hit evaluation in DC_LOOKUP (evaluate ownership in parallel with tag compare!)
    logic         lkp_hit_w0;
    logic         lkp_hit_w1;
    logic         lkp_hit;
    logic         lkp_way;
    cache_state_t lkp_state;
    logic         lkp_owned;
    logic         lkp_st_ok_w0, lkp_st_ok_w1;
    logic         lkp_hit_w0_op, lkp_hit_w1_op;
    logic         lkp_snoop_conflict;

    assign lkp_hit_w0    = (pa_st_w0 != INVALID) && (pa_tag_w0 == req_tag);
    assign lkp_hit_w1    = (pa_st_w1 != INVALID) && (pa_tag_w1 == req_tag);
    assign lkp_hit       = lkp_hit_w0 || lkp_hit_w1;
    assign lkp_way       = lkp_hit_w1;
    assign lkp_state     = lkp_hit_w1 ? pa_st_w1 : pa_st_w0;
    assign lkp_owned     = (lkp_state == EXCLUSIVE) || (lkp_state == MODIFIED);
    assign lkp_st_ok_w0  = req_write_r ? ((pa_st_w0 == EXCLUSIVE) || (pa_st_w0 == MODIFIED)) : (pa_st_w0 != INVALID);
    assign lkp_st_ok_w1  = req_write_r ? ((pa_st_w1 == EXCLUSIVE) || (pa_st_w1 == MODIFIED)) : (pa_st_w1 != INVALID);
    assign lkp_hit_w0_op = lkp_st_ok_w0 && (pa_tag_w0 == req_tag);
    assign lkp_hit_w1_op = lkp_st_ok_w1 && (pa_tag_w1 == req_tag);

    // Avoid TDP BRAM Port A vs Port B collisions on the same set
    logic [DIDX_W-1:0] pb_wr_set;
    assign pb_wr_set = (snp_state == SNP_WB_FAIL) ? last_dirty_set : snp_set_r;

    assign lkp_snoop_conflict     = (pb_tag_busy_wr && (pb_wr_set == req_set)) ||
                                    ((snp_state != SNP_IDLE) && (req_write_r || req_atomic_r) && (snp_set_r == req_set));
    assign amo_snoop_stall        = (snp_state != SNP_IDLE && snp_set_r == req_set) ||
                                    (pb_tag_busy_wr && pb_wr_set == req_set);
    assign fill_apply_snoop_stall = ((snp_state != SNP_IDLE && snp_set_r == req_set) ||
                                     (pb_tag_busy_wr && pb_wr_set == req_set)) && req_write_r && !req_atomic_r;

    // Registered miss-decision decode (runs in DC_MISS_DECIDE purely from 0-level FFs!)
    cache_state_t md_st_w0, md_st_w1;
    logic [TAG_W-1:0] md_tag_w0, md_tag_w1;
    logic         md_hit_w0, md_hit_w1, md_hit, md_way;
    cache_state_t md_state;
    logic         md_owned;
    logic         md_snoop_conflict;
    logic         md_victim_way;
    logic         md_victim_is_dirty;

    assign md_st_w0  = cache_state_t'(miss_pa_te_w0_r[TAG_ENTRY_W-1 -: 2]);
    assign md_tag_w0 = miss_pa_te_w0_r[TAG_W-1:0];
    assign md_st_w1  = cache_state_t'(miss_pa_te_w1_r[TAG_ENTRY_W-1 -: 2]);
    assign md_tag_w1 = miss_pa_te_w1_r[TAG_W-1:0];
    assign md_hit_w0 = (md_st_w0 != INVALID) && (md_tag_w0 == req_tag);
    assign md_hit_w1 = (md_st_w1 != INVALID) && (md_tag_w1 == req_tag);
    assign md_hit    = md_hit_w0 || md_hit_w1;
    assign md_way    = md_hit_w1;
    assign md_state  = md_hit_w1 ? md_st_w1 : md_st_w0;
    assign md_owned  = (md_state == EXCLUSIVE) || (md_state == MODIFIED);
    assign md_snoop_conflict = miss_snoop_conf_r ||
                               (pb_tag_busy_wr && (pb_wr_set == req_set)) ||
                               ((snp_state != SNP_IDLE) && (req_write_r || req_atomic_r) && (snp_set_r == req_set));

    always_comb begin
        if (md_st_w0 == INVALID) begin
            md_victim_way = 1'b0;
        end
        else if (md_st_w1 == INVALID) begin
            md_victim_way = 1'b1;
        end
        else begin
            md_victim_way = plru[req_set];
        end
        md_victim_is_dirty = (md_victim_way ? md_st_w1 : md_st_w0) == MODIFIED;
    end

    // 1-entry Store Commit Buffer drain & hazard decode (purely from registered FFs!)
    logic stb_squash;
    logic stb_snoop_hold;
    logic stb_drain_slot;
    logic stb_drain_fire;
    logic stb_same_beat;
    logic stb_same_set;

    assign stb_squash     = stb_v && stb_age0 && dcache.squash_miss;
    assign stb_snoop_hold = pb_tag_busy_wr && (pb_wr_set == stb_set);
    assign stb_drain_slot = (dc_state == DC_IDLE) || (dc_state == DC_LOOKUP) ||
                            (dc_state == DC_RETRY_READ) || (dc_state == DC_MISS_DECIDE);
    assign stb_drain_fire = stb_v && !stb_squash && !stb_snoop_hold && stb_drain_slot;
    assign stb_same_beat  = stb_v && (req_addr_r[31:3] == stb_addr[31:3]);
    assign stb_same_set   = stb_v && (req_set == stb_set);

    // Core fast hit condition in DC_LOOKUP (evaluate registered guards in parallel with BRAM read!)
    logic lkp_pre_ok;
    (* max_fanout = 16 *) logic lkp_fast_hit;

    assign lkp_pre_ok   = (dc_state == DC_LOOKUP) && !req_atomic_r && !req_split_r && req_in_ram_r &&
                          !lkp_snoop_conflict && (req_write_r ? (!stb_v || stb_drain_fire) : !stb_same_beat);
    assign lkp_fast_hit = lkp_pre_ok && (lkp_hit_w0_op || lkp_hit_w1_op);

    // Purely local registered req_ready -> ZERO core/sys_state -> clean_req -> req_ready round-trip!
    // In PIPE_MODE, DC_LOOKUP accepts a speculative next request for BOTH plain loads and plain stores
    // whenever stb is empty (1.00 op/cyc for LD->any and ST->LD; 2.0 cyc/op for back-to-back ST->ST).
    (* max_fanout = 16 *) logic dc_req_ready_local;
    logic accept_new_req;
    assign dc_req_ready_local = !flushed_r && !pb_tag_busy_wr && !pend_valid_r && !resp_fault_r && !stb_v && (
        (dc_state == DC_IDLE) ||
        (PIPE_MODE ? ((dc_state == DC_LOOKUP) && !req_atomic_r && !req_split_r)
                   : (dc_state == DC_RESP_HOLD))
    );
    assign accept_new_req    = !dcache.halt_req && !dcache.clean_req && !dcache.fence_req && dc_req_ready_local;
    assign dcache.req_ready  = dc_req_ready_local;
    assign dcache.fence_done = fence_done_r;
    assign dcache.clean_done = clean_done_r;
    assign dcache.flushed    = flushed_r;

    // 100% registered response outputs -> ZERO BRAM tag/data -> core timing paths!
    assign dcache.resp_valid = resp_valid_r;
    assign dcache.resp_rdata = resp_rdata_r;
    assign dcache.resp_fault = resp_fault_r;

    // Port A write enables & addresses (data + {state, tag})
    logic                   pa_we_w0_tag, pa_we_w1_tag;
    logic [TAG_ENTRY_W-1:0] pa_wtag_entry;
    logic [DIDX_W-1:0]      fsm_tag_addr;
    logic [DIDX_W-1:0]      pa_tag_addr;
    logic [7:0]             pa_we_w0_data, pa_we_w1_data;
    logic [DATA_W-1:0]      fsm_data_addr;
    logic [DATA_W-1:0]      pa_data_addr;
    logic [63:0]            pa_wdata;
    logic                   pa_rd_en;
    logic                   pa_use_core_addr;

    logic                   start_core_req;
    logic [31:0]            next_req_addr;
    assign start_core_req = accept_new_req && dcache.req_valid;
    assign next_req_addr  = dcache.req_addr;

    // 1-LUT registered state decode separating core E1 lookup address from all FSM addresses
    assign pa_use_core_addr = !stb_v && (
        (dc_state == DC_IDLE) ||
        (!PIPE_MODE && (dc_state == DC_RESP_HOLD)) ||
        (PIPE_MODE && (dc_state == DC_LOOKUP) && !req_atomic_r && !req_split_r && !pend_valid_r)
    );

    logic upgr_snoop_hold;
    logic clean_chk_snoop_hold;
    assign upgr_snoop_hold      = pb_tag_busy_wr && (pb_wr_set == miss_set);
    assign clean_chk_snoop_hold = pb_tag_busy_wr && (pb_wr_set == scan_ptr);

    // Pure state-based Port A BRAM addresses (ZERO snoop/bus comparators -> 2-LUT ADDRARDADDR!)
    always_comb begin
        if (stb_v && stb_drain_slot) begin
            fsm_data_addr = {stb_set, stb_beat};
        end
        else begin
            case (dc_state)
                DC_FILL_REQ: begin
                    fsm_data_addr = {miss_set, beat_cnt};
                end

                DC_WB_READ, DC_CLEAN_READ: begin
                    fsm_data_addr = {wb_set, beat_cnt};
                end

                DC_CLEAN_RD: begin
                    fsm_data_addr = {scan_ptr, {BEAT_IDX_W{1'b0}}};
                end

                default: begin
                    fsm_data_addr = {req_set, req_beat};
                end
            endcase
        end

        if ((dc_state == DC_INIT) || (dc_state == DC_CLEAN_RD)) begin
            fsm_tag_addr = scan_ptr;
        end
        else if (stb_v && stb_drain_slot) begin
            fsm_tag_addr = stb_set;
        end
        else begin
            case (dc_state)
                DC_UPGRADE_REQ, DC_FILL_REQ, DC_FILL_APPLY: begin
                    fsm_tag_addr = miss_set;
                end

                DC_WB_EVICT, DC_WB_SEND, DC_CLEAN_SEND, DC_WB_READ, DC_CLEAN_READ: begin
                    fsm_tag_addr = wb_set;
                end

                default: begin
                    fsm_tag_addr = req_set;
                end
            endcase
        end
    end

    always_comb begin
        cache_state_t fill_st;
        fill_st       = INVALID;
        pa_we_w0_tag  = 1'b0;
        pa_we_w1_tag  = 1'b0;
        pa_wtag_entry = '0;
        pa_we_w0_data = 8'd0;
        pa_we_w1_data = 8'd0;
        pa_rd_en      = 1'b0;

        // Drive Port A write data purely from registered dc_state (ZERO tag_w0/w1 -> DIADI!)
        case (dc_state)
            DC_ST_COMMIT:  pa_wdata = st_wdata_r;
            DC_AMO_COMMIT: pa_wdata = pack_wdata(req_boff, 2'b10, {32'd0, amo_new_word_r});
            DC_FILL_REQ:   pa_wdata = cache_bus.data_read_data;
            default:       pa_wdata = stb_drain_fire ? stb_wdata : pack_wdata(req_boff, eff_size, eff_wdata);
        endcase

        if (dc_state == DC_INIT) begin
            pa_we_w0_tag  = 1'b1;
            pa_we_w1_tag  = 1'b1;
            pa_wtag_entry = {INVALID, {TAG_W{1'b0}}};
        end
        else if (stb_drain_fire) begin
            pa_we_w0_data = stb_way ? 8'd0 : stb_wmask;
            pa_we_w1_data = stb_way ? stb_wmask : 8'd0;
            if (stb_need_mod) begin
                pa_we_w0_tag  = !stb_way;
                pa_we_w1_tag  =  stb_way;
                pa_wtag_entry = {MODIFIED, stb_tag};
            end
        end
        else if (dc_state == DC_ST_COMMIT && !dcache.squash_miss && !(pb_tag_busy_wr && (pb_wr_set == req_set))) begin
            pa_we_w0_data = st_way_r ? 8'd0 : st_wmask_r;
            pa_we_w1_data = st_way_r ? st_wmask_r : 8'd0;
            if (st_need_mod_r) begin
                pa_we_w0_tag  = !st_way_r;
                pa_we_w1_tag  =  st_way_r;
                pa_wtag_entry = {MODIFIED, req_tag};
            end
        end
        else if (dc_state == DC_LOOKUP) begin
            // In PIPE_MODE, speculatively read the next request on Port A during a plain lookup when stb is empty
            if (PIPE_MODE && !req_atomic_r && !req_split_r && !pend_valid_r && !stb_v) begin
                pa_rd_en = !pb_tag_busy_wr;
            end
        end
        else if (dc_state == DC_UPGRADE_REQ && !(snp_hits_req_line && snp_cmd_r == SNOOP_INVALIDATE) &&
                 !coherence.upgrade_wait && !upgr_snoop_hold) begin
            pa_we_w0_tag  = !miss_way;
            pa_we_w1_tag  =  miss_way;
            pa_wtag_entry = {EXCLUSIVE, miss_tag};
        end
        else if (dc_state == DC_WB_EVICT && !(pb_tag_busy_wr && pb_wr_set == wb_set)) begin
            pa_we_w0_tag  = !wb_way;
            pa_we_w1_tag  =  wb_way;
            pa_wtag_entry = {INVALID, {TAG_W{1'b0}}};
        end
        else if (dc_state == DC_WB_SEND && bus_wr_r && !(!wb_beat0_done && (wb_snooped_r || snp_hits_wb_line)) &&
                 !cache_bus.data_wait && (cache_bus.data_error || (beat_cnt == BEAT_IDX_W'(BEATS - 1)))) begin
            pa_we_w0_tag  = !wb_way;
            pa_we_w1_tag  =  wb_way;
            pa_wtag_entry = {INVALID, {TAG_W{1'b0}}};
        end
        else if (dc_state == DC_AMO_COMMIT && amo_need_write && !amo_snoop_stall) begin
            pa_we_w0_data = miss_way ? 8'd0 : calc_mask(req_boff, 2'b10);
            pa_we_w1_data = miss_way ? calc_mask(req_boff, 2'b10) : 8'd0;
            pa_we_w0_tag  = !miss_way;
            pa_we_w1_tag  =  miss_way;
            pa_wtag_entry = {MODIFIED, req_tag};
        end
        else if (dc_state == DC_FILL_REQ) begin
            // Invalidate clean victim tag on cycle 1 of DC_FILL_REQ (zero conflict with beat 3 install!)
            if (fill_inv_victim_r && !(pb_tag_busy_wr && (pb_wr_set == miss_set))) begin
                pa_we_w0_tag  = !miss_way;
                pa_we_w1_tag  =  miss_way;
                pa_wtag_entry = {INVALID, {TAG_W{1'b0}}};
            end
            if (bus_rd_r && !cache_bus.data_wait && !cache_bus.data_error) begin
                fill_st = (coh_req_r == COHERENT_READ_EXCLUSIVE) ? EXCLUSIVE :
                          ((fill_shared_seen || coherence.shared) ? SHARED : EXCLUSIVE);
                if (miss_way) begin
                    pa_we_w1_data = 8'hff;
                end
                else begin
                    pa_we_w0_data = 8'hff;
                end
                if (beat_cnt == BEAT_IDX_W'(BEATS - 1)) begin
                    pa_wtag_entry = {fill_st, miss_tag};
                    pa_we_w0_tag  = !miss_way;
                    pa_we_w1_tag  =  miss_way;
                end
            end
        end
        else if (dc_state == DC_FILL_APPLY && req_write_r && !req_atomic_r && !fill_apply_snoop_stall) begin
            pa_we_w0_data = miss_way ? 8'd0 : calc_mask(req_boff, eff_size);
            pa_we_w1_data = miss_way ? calc_mask(req_boff, eff_size) : 8'd0;
            pa_we_w0_tag  = !miss_way;
            pa_we_w1_tag  =  miss_way;
            pa_wtag_entry = {MODIFIED, miss_tag};
        end
        else if (dc_state == DC_CLEAN_SEND && bus_wr_r && !(!wb_beat0_done && (wb_snooped_r || snp_hits_wb_line)) &&
                 !cache_bus.data_wait && (cache_bus.data_error || (beat_cnt == BEAT_IDX_W'(BEATS - 1)))) begin
            pa_we_w0_tag  = !wb_way;
            pa_we_w1_tag  =  wb_way;
            pa_wtag_entry = {(cache_bus.data_error || is_halt_scan) ? INVALID : SHARED, wb_tag};
        end
        else if (dc_state == DC_WB_READ) begin
            pa_rd_en = 1'b1;
        end
        else if (dc_state == DC_CLEAN_RD && !clean_chk_snoop_hold) begin
            pa_rd_en = 1'b1;
        end
        else if (dc_state == DC_CLEAN_READ) begin
            pa_rd_en = 1'b1;
        end
        else if (dc_state == DC_RETRY_READ || (dc_state == DC_SPLIT_HI && in_installed_ram(eff_addr)) ||
                 (dc_state == DC_LOCK_ACQ && !coherence.lock_wait)) begin
            if (!stb_v && !(pb_tag_busy_wr && pb_wr_set == req_set)) begin
                pa_rd_en = 1'b1;
            end
        end
        else if (dc_state == DC_IDLE || (!PIPE_MODE && dc_state == DC_RESP_HOLD)) begin
            pa_rd_en = !stb_v && !pb_tag_busy_wr;
        end
    end

    assign pa_tag_addr  = pa_use_core_addr ? next_req_addr[OFFSET_W +: DIDX_W] : fsm_tag_addr;
    assign pa_data_addr = pa_use_core_addr ? {next_req_addr[OFFSET_W +: DIDX_W], next_req_addr[3 +: BEAT_IDX_W]} : fsm_data_addr;

    assign pa_any_write = (|pa_we_w0_data) || (|pa_we_w1_data) || pa_we_w0_tag || pa_we_w1_tag;
    // Algebraically equivalent to pa_any_write when snp_state == SNP_IDLE (where snp_commit_edge == 0
    // and pb_tag_busy_wr == 0), completely severing tag_w0/w1 -> snp_hit -> snp_pa_block -> Port B BRAM!
    assign snp_pa_block = stb_v ||
                          (dc_state == DC_INIT) ||
                          (dc_state == DC_ST_COMMIT) ||
                          ((dc_state == DC_LOOKUP) && (req_write_r || req_atomic_r)) ||
                          (dc_state == DC_MISS_DECIDE) ||
                          ((dc_state == DC_UPGRADE_REQ) && !coherence.upgrade_wait) ||
                          (dc_state == DC_WB_EVICT) ||
                          ((dc_state == DC_WB_SEND) && bus_wr_r && !cache_bus.data_wait &&
                           (cache_bus.data_error || (beat_cnt == BEAT_IDX_W'(BEATS - 1)))) ||
                          ((dc_state == DC_AMO_COMMIT) && amo_need_write) ||
                          ((dc_state == DC_FILL_REQ) &&
                           (fill_inv_victim_r || (bus_rd_r && !cache_bus.data_wait && !cache_bus.data_error))) ||
                          ((dc_state == DC_FILL_APPLY) && req_write_r && !req_atomic_r) ||
                          ((dc_state == DC_CLEAN_SEND) && bus_wr_r && !cache_bus.data_wait &&
                           (cache_bus.data_error || (beat_cnt == BEAT_IDX_W'(BEATS - 1))));

    // =========================================================================
    // Synchronous TDP BRAM Arrays (exact UG901 template for Vivado RAMB36E1)
    // =========================================================================
    logic pa_en_w0_data, pa_en_w1_data;
    logic pa_en_w0_tag,  pa_en_w1_tag;
    logic pb_en_w0_tag,  pb_en_w1_tag;

    // Port B never writes data_w0/w1, so keeping Port A data BRAM enable tied high removes
    // the 16-BRAM snp_state -> ENARDEN cross-die path without altering write-enable gating.
    assign pa_en_w0_data = 1'b1;
    assign pa_en_w1_data = 1'b1;
    assign pa_en_w0_tag  = pa_rd_en || pa_we_w0_tag;
    assign pa_en_w1_tag  = pa_rd_en || pa_we_w1_tag;
    assign pb_en_w0_tag  = pb_tag_rd_en || pb_we_w0_tag;
    assign pb_en_w1_tag  = pb_tag_rd_en || pb_we_w1_tag;

    // data_w0: Port A (R/W byte-en) & Port B (R)
    always_ff @(posedge clk) begin
        if (pa_en_w0_data) begin
            for (int b = 0; b < 8; b++) begin
                if (pa_we_w0_data[b]) begin
                    data_w0[pa_data_addr][8*b +: 8] <= pa_wdata[8*b +: 8];
                end
            end
            pa_data_w0 <= data_w0[pa_data_addr];
        end
    end
    always_ff @(posedge clk) begin
        if (pb_data_rd_en) begin
            pb_data_w0 <= data_w0[pb_data_addr];
        end
    end

    // data_w1: Port A (R/W byte-en) & Port B (R)
    always_ff @(posedge clk) begin
        if (pa_en_w1_data) begin
            for (int b = 0; b < 8; b++) begin
                if (pa_we_w1_data[b]) begin
                    data_w1[pa_data_addr][8*b +: 8] <= pa_wdata[8*b +: 8];
                end
            end
            pa_data_w1 <= data_w1[pa_data_addr];
        end
    end
    always_ff @(posedge clk) begin
        if (pb_data_rd_en) begin
            pb_data_w1 <= data_w1[pb_data_addr];
        end
    end

    // tag_w0: Port A (R/W) & Port B (R/W) -> True Dual-Port BRAM ({state, tag})
    always_ff @(posedge clk) begin
        if (pa_en_w0_tag) begin
            if (pa_we_w0_tag) begin
                tag_w0[pa_tag_addr] <= pa_wtag_entry;
            end
            pa_te_w0 <= tag_w0[pa_tag_addr];
        end
    end
    always_ff @(posedge clk) begin
        if (pb_en_w0_tag) begin
            if (pb_we_w0_tag) begin
                tag_w0[pb_tag_addr] <= pb_wtag_entry;
            end
            pb_te_w0 <= tag_w0[pb_tag_addr];
        end
    end

    // tag_w1: Port A (R/W) & Port B (R/W) -> True Dual-Port BRAM ({state, tag})
    always_ff @(posedge clk) begin
        if (pa_en_w1_tag) begin
            if (pa_we_w1_tag) begin
                tag_w1[pa_tag_addr] <= pa_wtag_entry;
            end
            pa_te_w1 <= tag_w1[pa_tag_addr];
        end
    end
    always_ff @(posedge clk) begin
        if (pb_en_w1_tag) begin
            if (pb_we_w1_tag) begin
                tag_w1[pb_tag_addr] <= pb_wtag_entry;
            end
            pb_te_w1 <= tag_w1[pb_tag_addr];
        end
    end

    // LUTRAM PLRU update (registered 1 cycle later from plru_we_r/set_r/val_r!)
    always_ff @(posedge clk) begin
        if (plru_we_r) begin
            plru[plru_set_r] <= plru_val_r;
        end
    end

    // =========================================================================
    // Optional 2nd Read-Only Hit Port (DUAL_READ=1 for nova_big)
    // =========================================================================
    generate
        if (DUAL_READ) begin : gen_dual_read
            // {valid, tag} fits in 18 bits for 64 KiB -> 1 RAMB18E1 per way!
            (* ram_style = "block" *) logic [63:0]    dup_data_w0 [0:(SETS*BEATS)-1];
            (* ram_style = "block" *) logic [63:0]    dup_data_w1 [0:(SETS*BEATS)-1];
            (* ram_style = "block" *) logic [TAG_W:0] dup_tag_w0  [0:SETS-1];
            (* ram_style = "block" *) logic [TAG_W:0] dup_tag_w1  [0:SETS-1];

            logic [63:0]       p2_data_w0, p2_data_w1;
            logic [TAG_W:0]    p2_te_w0,   p2_te_w1;
            logic              p2_valid_r;
            logic [31:0]       p2_addr_r;
            logic [1:0]        p2_size_r;
            logic              p2_wr_hazard_r;

            // 1-entry pending snoop invalidate if Port A and Port B write same way on same cycle
            logic              pinv_v;
            logic              pinv_way;
            logic [DIDX_W-1:0] pinv_set;

            logic pb_inv_w0, pb_inv_w1;
            assign pb_inv_w0 = pb_we_w0_tag && (cache_state_t'(pb_wtag_entry[TAG_ENTRY_W-1 -: 2]) == INVALID);
            assign pb_inv_w1 = pb_we_w1_tag && (cache_state_t'(pb_wtag_entry[TAG_ENTRY_W-1 -: 2]) == INVALID);

            logic              dup_we_w0, dup_we_w1;
            logic [DIDX_W-1:0] dup_waddr_w0, dup_waddr_w1;
            logic [TAG_W:0]    dup_wval_w0,  dup_wval_w1;
            logic              pa_wtag_valid;

            assign pa_wtag_valid = (cache_state_t'(pa_wtag_entry[TAG_ENTRY_W-1 -: 2]) != INVALID);

            always_comb begin
                dup_we_w0    = 1'b0;
                dup_waddr_w0 = pa_tag_addr;
                dup_wval_w0  = {pa_wtag_valid, pa_wtag_entry[TAG_W-1:0]};
                if (pa_we_w0_tag) begin
                    dup_we_w0    = 1'b1;
                    dup_waddr_w0 = pa_tag_addr;
                    dup_wval_w0  = {pa_wtag_valid, pa_wtag_entry[TAG_W-1:0]};
                end
                else if (pb_inv_w0) begin
                    dup_we_w0    = 1'b1;
                    dup_waddr_w0 = pb_tag_addr;
                    dup_wval_w0  = '0;
                end
                else if (pinv_v && !pinv_way) begin
                    dup_we_w0    = 1'b1;
                    dup_waddr_w0 = pinv_set;
                    dup_wval_w0  = '0;
                end

                dup_we_w1    = 1'b0;
                dup_waddr_w1 = pa_tag_addr;
                dup_wval_w1  = {pa_wtag_valid, pa_wtag_entry[TAG_W-1:0]};
                if (pa_we_w1_tag) begin
                    dup_we_w1    = 1'b1;
                    dup_waddr_w1 = pa_tag_addr;
                    dup_wval_w1  = {pa_wtag_valid, pa_wtag_entry[TAG_W-1:0]};
                end
                else if (pb_inv_w1) begin
                    dup_we_w1    = 1'b1;
                    dup_waddr_w1 = pb_tag_addr;
                    dup_wval_w1  = '0;
                end
                else if (pinv_v && pinv_way) begin
                    dup_we_w1    = 1'b1;
                    dup_waddr_w1 = pinv_set;
                    dup_wval_w1  = '0;
                end
            end

            logic [DIDX_W-1:0] p2_rd_set;
            logic [DATA_W-1:0] p2_rd_daddr;
            assign p2_rd_set   = dcache.req2_addr[OFFSET_W +: DIDX_W];
            assign p2_rd_daddr = {p2_rd_set, dcache.req2_addr[3 +: BEAT_IDX_W]};

            always_ff @(posedge clk) begin
                for (int b = 0; b < 8; b++) begin
                    if (pa_we_w0_data[b]) dup_data_w0[pa_data_addr][8*b +: 8] <= pa_wdata[8*b +: 8];
                end
            end
            always_ff @(posedge clk) begin
                if (dcache.req2_valid) p2_data_w0 <= dup_data_w0[p2_rd_daddr];
            end

            always_ff @(posedge clk) begin
                for (int b = 0; b < 8; b++) begin
                    if (pa_we_w1_data[b]) dup_data_w1[pa_data_addr][8*b +: 8] <= pa_wdata[8*b +: 8];
                end
            end
            always_ff @(posedge clk) begin
                if (dcache.req2_valid) p2_data_w1 <= dup_data_w1[p2_rd_daddr];
            end

            always_ff @(posedge clk) begin
                if (dup_we_w0) dup_tag_w0[dup_waddr_w0] <= dup_wval_w0;
            end
            always_ff @(posedge clk) begin
                if (dcache.req2_valid) p2_te_w0 <= dup_tag_w0[p2_rd_set];
            end

            always_ff @(posedge clk) begin
                if (dup_we_w1) dup_tag_w1[dup_waddr_w1] <= dup_wval_w1;
            end
            always_ff @(posedge clk) begin
                if (dcache.req2_valid) p2_te_w1 <= dup_tag_w1[p2_rd_set];
            end

            always_ff @(posedge clk or negedge n_rst) begin
                if (!n_rst) begin
                    p2_valid_r     <= 1'b0;
                    p2_addr_r      <= 32'd0;
                    p2_size_r      <= 2'd0;
                    p2_wr_hazard_r <= 1'b0;
                    pinv_v         <= 1'b0;
                    pinv_way       <= 1'b0;
                    pinv_set       <= '0;
                end
                else begin
                    p2_valid_r <= dcache.req2_valid;
                    p2_addr_r  <= dcache.req2_addr;
                    p2_size_r  <= dcache.req2_size;
                    // Conservative 1-bit write-hazard check (eliminates ex_ld1_addr vs pa_data_addr comparator!)
                    p2_wr_hazard_r <= (dc_state == DC_INIT) || pinv_v ||
                                      (|pa_we_w0_data) || (|pa_we_w1_data) ||
                                      dup_we_w0 || dup_we_w1;

                    if (pb_inv_w0 && pa_we_w0_tag) begin
                        pinv_v   <= 1'b1;
                        pinv_way <= 1'b0;
                        pinv_set <= pb_tag_addr;
                    end
                    else if (pb_inv_w1 && pa_we_w1_tag) begin
                        pinv_v   <= 1'b1;
                        pinv_way <= 1'b1;
                        pinv_set <= pb_tag_addr;
                    end
                    else if (pinv_v && ((!pinv_way && !pa_we_w0_tag && !pb_inv_w0) ||
                                        ( pinv_way && !pa_we_w1_tag && !pb_inv_w1))) begin
                        pinv_v <= 1'b0;
                    end
                end
            end

            logic [DIDX_W-1:0] p2_set;
            logic [TAG_W-1:0]  p2_tag;
            logic              p2_hit_w0, p2_hit_w1, p2_ok;
            assign p2_set    = p2_addr_r[OFFSET_W +: DIDX_W];
            assign p2_tag    = p2_addr_r[31 -: TAG_W];
            assign p2_hit_w0 = p2_te_w0[TAG_W] && (p2_te_w0[TAG_W-1:0] == p2_tag);
            assign p2_hit_w1 = p2_te_w1[TAG_W] && (p2_te_w1[TAG_W-1:0] == p2_tag);
            assign p2_ok     = p2_valid_r && !p2_wr_hazard_r && !pinv_v && (dc_state != DC_INIT) &&
                               in_installed_ram(p2_addr_r) &&
                               !(p2_size_r == 2'b11 && p2_addr_r[2]) &&
                               !((snp_state == SNP_TAG_CMP) && (snp_set_r == p2_set)) &&
                               (p2_hit_w0 || p2_hit_w1);

            assign dcache.resp2_valid = p2_valid_r;
            assign dcache.resp2_hit   = p2_ok;
            assign dcache.resp2_rdata = p2_ok ?
                extract_rdata(p2_addr_r[2:0], p2_size_r, p2_hit_w1 ? p2_data_w1 : p2_data_w0) : 64'd0;
        end
        else begin : gen_single_read
            assign dcache.resp2_valid = 1'b0;
            assign dcache.resp2_hit   = 1'b0;
            assign dcache.resp2_rdata = 64'd0;
        end
    endgenerate

    // =========================================================================
    // Combined Sequential Logic (Main FSM + Snoop FSM)
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            dc_state         <= DC_INIT;
            scan_ptr         <= '0;
            resv_valid       <= 1'b0;
            resv_word_addr   <= '0;
            req_write_r      <= 1'b0;
            req_atomic_r     <= 1'b0;
            req_op_r         <= LSU_LW;
            req_addr_r       <= 32'd0;
            req_addr_p4_r    <= 32'd0;
            req_size_r       <= 2'd0;
            req_wdata_r      <= 64'd0;
            req_split_r      <= 1'b0;
            req_split_phase  <= 1'b0;
            req_locked_r     <= 1'b0;
            req_in_ram_r     <= 1'b0;
            split_lo_rdata   <= 32'd0;
            pend_valid_r     <= 1'b0;
            pend_write_r     <= 1'b0;
            pend_atomic_r    <= 1'b0;
            pend_op_r        <= LSU_LW;
            pend_addr_r      <= 32'd0;
            pend_size_r      <= 2'd0;
            pend_wdata_r     <= 64'd0;
            pend_split_r     <= 1'b0;
            pend_in_ram_r    <= 1'b0;
            miss_pa_te_w0_r  <= '0;
            miss_pa_te_w1_r  <= '0;
            miss_lkp_rword_r <= 32'd0;
            miss_snoop_conf_r <= 1'b0;
            plru_we_r        <= 1'b0;
            plru_set_r       <= '0;
            plru_val_r       <= 1'b0;
            is_halt_scan     <= 1'b0;
            is_clean_scan    <= 1'b0;
            resp_valid_r     <= 1'b0;
            resp_fault_r     <= 1'b0;
            resp_rdata_r     <= 64'd0;
            clean_done_r     <= 1'b0;
            flushed_r        <= 1'b0;
            fence_done_r     <= 1'b0;
            miss_way         <= 1'b0;
            miss_set         <= '0;
            miss_tag         <= '0;
            wb_tag           <= '0;
            wb_set           <= '0;
            wb_way           <= 1'b0;
            wb_snooped_r     <= 1'b0;
            beat_cnt         <= '0;
            wb_beat0_done    <= 1'b0;
            for (int b = 0; b < BEATS; b++) begin
                wb_buf[b]     <= 64'd0;
                snp_line_r[b] <= 64'd0;
            end
            fill_shared_seen <= 1'b0;
            fill_inv_victim_r <= 1'b0;
            fill_hit_beat    <= 64'd0;
            amo_old_word     <= 32'd0;
            amo_new_word_r   <= 32'd0;
            amo_need_write   <= 1'b0;
            st_way_r         <= 1'b0;
            st_need_mod_r    <= 1'b0;
            st_is_split_r    <= 1'b0;
            st_wdata_r       <= 64'd0;
            st_wmask_r       <= 8'd0;
            stb_v            <= 1'b0;
            stb_age0         <= 1'b0;
            stb_way          <= 1'b0;
            stb_need_mod     <= 1'b0;
            stb_set          <= '0;
            stb_tag          <= '0;
            stb_beat         <= '0;
            stb_addr         <= 32'd0;
            stb_wdata        <= 64'd0;
            stb_wmask        <= 8'd0;
            lock_req_r       <= 1'b0;
            lock_addr_r      <= 32'd0;
            bus_rd_r         <= 1'b0;
            bus_wr_r         <= 1'b0;
            bus_addr_r       <= 32'd0;
            bus_wdata_r      <= 64'd0;
            bus_mask_r       <= 8'd0;
            coh_req_r        <= COHERENT_NONE;
            snp_state        <= SNP_IDLE;
            snp_cmd_r        <= SNOOP_NONE;
            snp_addr_r       <= 32'd0;
            snp_set_r        <= '0;
            snp_tag_r        <= '0;
            snp_tag_wr_r     <= 1'b0;
            snp_hit_way_r    <= 1'b0;
            snp_was_dirty_r  <= 1'b0;
            snp_beat_r       <= '0;
            snp_cap_beat_r   <= '0;
            snp_cap_en_r     <= 1'b0;
            snp_resp_r       <= SNOOP_PENDING;
            last_dirty_line  <= 32'd0;
            last_dirty_set   <= '0;
            last_dirty_way   <= 1'b0;
            dcache.wb_failed      <= 1'b0;
            dcache.wb_failed_line <= 32'd0;
        end
        else begin
            resp_valid_r     <= 1'b0;
            resp_fault_r     <= 1'b0;
            plru_we_r        <= 1'b0;
            dcache.wb_failed <= 1'b0;

            if (!dcache.clean_req) begin
                clean_done_r <= 1'b0;
            end
            if (!dcache.fence_req) begin
                fence_done_r <= 1'b0;
            end

            // =================================================================
            // Snoop FSM (runs independently every cycle)
            // =================================================================
            snp_cap_en_r <= 1'b0;
            snp_tag_wr_r <= 1'b0;
            if (snp_cap_en_r) begin
                snp_line_r[snp_cap_beat_r] <= snp_hit_way_r ? pb_data_w1 : pb_data_w0;
            end

            if (coherence.snoop_command == SNOOP_WRITE_FAILED) begin
                dcache.wb_failed      <= 1'b1;
                dcache.wb_failed_line <= last_dirty_line;
                snp_state             <= SNP_WB_FAIL;
                snp_resp_r            <= SNOOP_PENDING;
            end
            else begin
                case (snp_state)
                    SNP_WB_FAIL: begin
                        snp_state  <= SNP_IDLE;
                        snp_resp_r <= SNOOP_PENDING;
                    end

                    SNP_IDLE: begin
                        snp_resp_r <= SNOOP_PENDING;
                        if (coherence.snoop_command == SNOOP_READ || coherence.snoop_command == SNOOP_INVALIDATE) begin
                            if (dc_state == DC_INIT) begin
                                // All lines are invalid during reset initialization
                                snp_resp_r <= SNOOP_MISS;
                                snp_state  <= SNP_HOLD;
                            end
                            else if (!snp_pa_block) begin
                                snp_cmd_r  <= coherence.snoop_command;
                                snp_addr_r <= coherence.snoop_address;
                                snp_set_r  <= coherence.snoop_address[OFFSET_W +: DIDX_W];
                                snp_tag_r  <= coherence.snoop_address[31 -: TAG_W];
                                snp_beat_r <= BEAT_IDX_W'(1);
                                snp_state  <= SNP_TAG_CMP;
                                if (resv_valid && (coherence.snoop_command == SNOOP_INVALIDATE) &&
                                    (coherence.snoop_address[31:OFFSET_W] == resv_word_addr[31:OFFSET_W])) begin
                                    resv_valid <= 1'b0;
                                end
                            end
                        end
                    end

                    SNP_TAG_CMP: begin
                        if (coherence.snoop_command == SNOOP_NONE) begin
                            snp_state  <= SNP_IDLE;
                            snp_resp_r <= SNOOP_PENDING;
                        end
                        else if (!snp_hit) begin
                            snp_resp_r <= SNOOP_MISS;
                            snp_state  <= SNP_HOLD;
                        end
                        else begin
                            snp_tag_wr_r    <= 1'b1;
                            snp_hit_way_r   <= snp_way;
                            snp_was_dirty_r <= (snp_hit_state == MODIFIED);
                            if (snp_hit_state == MODIFIED) begin
                                last_dirty_line <= {snp_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                                last_dirty_set  <= snp_set_r;
                                last_dirty_way  <= snp_way;
                            end
                            snp_cap_en_r   <= 1'b1;
                            snp_cap_beat_r <= BEAT_IDX_W'(0);
                            snp_beat_r     <= BEAT_IDX_W'(1);
                            snp_state      <= SNP_RD_DATA;
                        end
                    end

                    SNP_RD_DATA: begin
                        if (coherence.snoop_command == SNOOP_NONE) begin
                            snp_state  <= SNP_IDLE;
                            snp_resp_r <= SNOOP_PENDING;
                        end
                        else begin
                            snp_cap_en_r   <= 1'b1;
                            snp_cap_beat_r <= snp_beat_r;
                            if (snp_beat_r == BEAT_IDX_W'(BEATS - 1)) begin
                                snp_state <= SNP_HOLD;
                            end
                            else begin
                                snp_beat_r <= snp_beat_r + 1'b1;
                            end
                        end
                    end

                    SNP_HOLD: begin
                        if (coherence.snoop_command == SNOOP_NONE) begin
                            snp_state  <= SNP_IDLE;
                            snp_resp_r <= SNOOP_PENDING;
                        end
                        else if (snp_resp_r == SNOOP_PENDING) begin
                            snp_resp_r <= snp_was_dirty_r ? SNOOP_DIRTY : SNOOP_CLEAN;
                        end
                    end

                    default: begin
                        snp_state  <= SNP_IDLE;
                        snp_resp_r <= SNOOP_PENDING;
                    end
                endcase
            end

            // =================================================================
            // 1-Entry Store Commit Buffer Drain / Squash (before DC_LOOKUP reload)
            // =================================================================
            if (stb_v) begin
                stb_age0 <= 1'b0;
                if (stb_squash) begin
                    stb_v <= 1'b0;
                end
                else if (stb_drain_fire) begin
                    stb_v <= 1'b0;
                    if (resv_valid && (stb_addr[31:OFFSET_W] == resv_word_addr[31:OFFSET_W])) begin
                        resv_valid <= 1'b0;
                    end
                end
            end

            // =================================================================
            // Main Cache FSM
            // =================================================================
            case (dc_state)
                DC_INIT: begin
                    if (scan_ptr == DIDX_W'(SETS - 1)) begin
                        dc_state <= DC_IDLE;
                    end
                    else begin
                        scan_ptr <= scan_ptr + 1'b1;
                    end
                end

                DC_IDLE, DC_RESP_HOLD: begin
                    if (!stb_v && dcache.halt_req && !flushed_r) begin
                        is_halt_scan  <= 1'b1;
                        is_clean_scan <= 1'b0;
                        scan_ptr      <= '0;
                        dc_state      <= DC_CLEAN_RD;
                    end
                    else if (!stb_v && dcache.clean_req && !clean_done_r) begin
                        is_halt_scan  <= 1'b0;
                        is_clean_scan <= 1'b1;
                        scan_ptr      <= '0;
                        dc_state      <= DC_CLEAN_RD;
                    end
                    else if (!stb_v && dcache.fence_req && !fence_done_r) begin
                        fence_done_r <= 1'b1;
                        dc_state     <= DC_IDLE;
                    end
                    else if (start_core_req) begin
                        // Register request unconditionally and pre-decode RAM range check
                        req_write_r     <= dcache.req_write;
                        req_atomic_r    <= dcache.req_atomic;
                        req_op_r        <= lsu_op_t'(dcache.req_lsu_op);
                        req_addr_r      <= dcache.req_addr;
                        req_size_r      <= dcache.req_size;
                        req_wdata_r     <= dcache.req_wdata;
                        req_split_r     <= (dcache.req_size == 2'b11) && dcache.req_addr[2] && !dcache.req_atomic;
                        req_in_ram_r    <= in_installed_ram(dcache.req_addr);
                        req_split_phase <= 1'b0;
                        req_locked_r    <= 1'b0;
                        dc_state        <= DC_LOOKUP;
                    end
                    else begin
                        dc_state <= DC_IDLE;
                    end
                end

                DC_LOCK_ACQ: begin
                    if (!coherence.lock_wait && !(pb_tag_busy_wr && pb_wr_set == req_set)) begin
                        if (req_op_r == LSU_SC) begin
                            if (!resv_valid || (resv_word_addr != req_addr_r[31:2])) begin
                                resv_valid   <= 1'b0;
                                lock_req_r   <= 1'b0;
                                resp_valid_r <= 1'b1;
                                resp_fault_r <= 1'b0;
                                resp_rdata_r <= 64'd1;
                                dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                            end
                            else begin
                                resv_valid   <= 1'b0;
                                req_locked_r <= 1'b1;
                                dc_state     <= DC_LOOKUP;
                            end
                        end
                        else begin
                            req_locked_r <= 1'b1;
                            dc_state     <= DC_LOOKUP;
                        end
                    end
                end

                DC_RETRY_READ: begin
                    if (dcache.squash_miss) begin
                        pend_valid_r <= 1'b0;
                        dc_state     <= DC_IDLE;
                    end
                    else if (!stb_v && !(pb_tag_busy_wr && pb_wr_set == req_set)) begin
                        dc_state <= DC_LOOKUP;
                    end
                end

                DC_SPLIT_HI: begin
                    if (!in_installed_ram(eff_addr)) begin
                        req_in_ram_r <= 1'b0;
                        bus_rd_r     <= !req_write_r;
                        bus_wr_r     <= req_write_r;
                        bus_addr_r   <= {eff_addr[31:3], 3'b000};
                        bus_wdata_r  <= pack_wdata(3'd0, 2'b10, req_wdata_r);
                        bus_mask_r   <= 8'h0f;
                        coh_req_r    <= COHERENT_NONE;
                        dc_state     <= DC_UNCACHED_REQ;
                    end
                    else if (!(pb_tag_busy_wr && pb_wr_set == req_set)) begin
                        req_in_ram_r <= 1'b1;
                        dc_state     <= DC_LOOKUP;
                    end
                end

                DC_LOOKUP: begin
                    // Ultra-shallow fast-hit stage: load payload/snapshot FFs unconditionally to keep
                    // tag_w0/w1 fanout off wide CEs; resv_valid clearing runs in DC_ST_COMMIT!
                    resp_rdata_r      <= lkp_rdata;
                    st_way_r          <= lkp_hit_w1;
                    st_need_mod_r     <= (lkp_state != MODIFIED);
                    st_is_split_r     <= 1'b0;
                    st_wdata_r        <= pack_wdata(req_boff, req_size_r, req_wdata_r);
                    st_wmask_r        <= calc_mask(req_boff, req_size_r);
                    plru_set_r        <= req_set;
                    plru_val_r        <= lkp_hit_w0;
                    miss_pa_te_w0_r   <= pa_te_w0;
                    miss_pa_te_w1_r   <= pa_te_w1;
                    miss_lkp_rword_r  <= lkp_rword;
                    miss_snoop_conf_r <= lkp_snoop_conflict ||
                                         (stb_v && (stb_same_set || stb_same_beat || req_atomic_r || req_write_r));
                    if (PIPE_MODE && (!stb_v || stb_drain_fire)) begin
                        stb_way      <= lkp_hit_w1;
                        stb_need_mod <= (lkp_state != MODIFIED);
                        stb_set      <= req_set;
                        stb_tag      <= req_tag;
                        stb_beat     <= req_beat;
                        stb_addr     <= req_addr_r;
                        stb_wdata    <= pack_wdata(req_boff, req_size_r, req_wdata_r);
                        stb_wmask    <= calc_mask(req_boff, req_size_r);
                    end
                    if (PIPE_MODE && start_core_req) begin
                        pend_write_r  <= dcache.req_write;
                        pend_atomic_r <= dcache.req_atomic;
                        pend_op_r     <= lsu_op_t'(dcache.req_lsu_op);
                        pend_addr_r   <= dcache.req_addr;
                        pend_size_r   <= dcache.req_size;
                        pend_wdata_r  <= dcache.req_wdata;
                        pend_split_r  <= (dcache.req_size == 2'b11) && dcache.req_addr[2] && !dcache.req_atomic;
                        pend_in_ram_r <= in_installed_ram(dcache.req_addr);
                    end

                    if (dcache.squash_miss) begin
                        pend_valid_r <= 1'b0;
                        dc_state     <= DC_IDLE;
                    end
                    else if (lkp_fast_hit) begin
                        resp_valid_r <= 1'b1;
                        resp_fault_r <= 1'b0;
                        plru_we_r    <= 1'b1;
                        if (PIPE_MODE) begin
                            if (req_write_r) begin
                                stb_v    <= 1'b1;
                                stb_age0 <= 1'b1;
                            end
                            if (pend_valid_r) begin
                                // Fast hit after DC_RETRY_READ while a speculative next op was buffered
                                req_write_r     <= pend_write_r;
                                req_atomic_r    <= pend_atomic_r;
                                req_op_r        <= pend_op_r;
                                req_addr_r      <= pend_addr_r;
                                req_size_r      <= pend_size_r;
                                req_wdata_r     <= pend_wdata_r;
                                req_split_r     <= pend_split_r;
                                req_in_ram_r    <= pend_in_ram_r;
                                req_locked_r    <= 1'b0;
                                pend_valid_r    <= 1'b0;
                                dc_state        <= DC_RETRY_READ;
                            end
                            else if (start_core_req) begin
                                // Speculative back-to-back hit: BRAM already read next request!
                                req_write_r     <= dcache.req_write;
                                req_atomic_r    <= dcache.req_atomic;
                                req_op_r        <= lsu_op_t'(dcache.req_lsu_op);
                                req_addr_r      <= dcache.req_addr;
                                req_size_r      <= dcache.req_size;
                                req_wdata_r     <= dcache.req_wdata;
                                req_split_r     <= (dcache.req_size == 2'b11) && dcache.req_addr[2] && !dcache.req_atomic;
                                req_in_ram_r    <= in_installed_ram(dcache.req_addr);
                                req_locked_r    <= 1'b0;
                                dc_state        <= DC_LOOKUP;
                            end
                            else begin
                                dc_state <= DC_IDLE;
                            end
                        end
                        else begin
                            dc_state <= req_write_r ? DC_ST_COMMIT : DC_RESP_HOLD;
                        end
                    end
                    else if (PIPE_MODE && stb_same_beat && !req_write_r && !req_atomic_r && !req_split_r && req_in_ram_r) begin
                        // Same-beat load immediately after store: stb drains this cycle, re-read BRAM next cycle!
                        dc_state <= DC_RETRY_READ;
                    end
                    else begin
                        // Miss / snoop conflict / uncached / split / atomic: decide next cycle in DC_MISS_DECIDE!
                        if (PIPE_MODE && start_core_req) begin
                            pend_valid_r <= 1'b1;
                        end
                        dc_state <= DC_MISS_DECIDE;
                    end
                end

                DC_MISS_DECIDE: begin
                    if (!req_split_phase) begin
                        req_addr_p4_r <= req_addr_r + 32'd4;
                    end
                    if (dcache.squash_miss) begin
                        pend_valid_r <= 1'b0;
                        dc_state     <= DC_IDLE;
                    end
                    else if (req_atomic_r && !req_locked_r && ((req_op_r != LSU_LR) || !req_in_ram_r)) begin
                        if ((req_op_r == LSU_SC) && !resv_valid) begin
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b0;
                            resp_rdata_r <= 64'd1;
                            dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                        end
                        else if (!req_in_ram_r) begin
                            if (req_op_r == LSU_SC) begin
                                resv_valid <= 1'b0;
                            end
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b1;
                            resp_rdata_r <= 64'd0;
                            pend_valid_r <= 1'b0;
                            dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                        end
                        else if (req_op_r == LSU_SC) begin
                            if (resv_word_addr != req_addr_r[31:2]) begin
                                resv_valid   <= 1'b0;
                                resp_valid_r <= 1'b1;
                                resp_fault_r <= 1'b0;
                                resp_rdata_r <= 64'd1;
                                dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                            end
                            else begin
                                lock_req_r  <= 1'b1;
                                lock_addr_r <= req_addr_r;
                                dc_state    <= DC_LOCK_ACQ;
                            end
                        end
                        else begin
                            lock_req_r  <= 1'b1;
                            lock_addr_r <= req_addr_r;
                            dc_state    <= DC_LOCK_ACQ;
                        end
                    end
                    else if (!req_atomic_r && !req_in_ram_r) begin
                        bus_rd_r    <= !req_write_r;
                        bus_wr_r    <= req_write_r;
                        bus_addr_r  <= {eff_addr[31:3], 3'b000};
                        bus_wdata_r <= pack_wdata(req_boff, eff_size, eff_wdata);
                        bus_mask_r  <= calc_mask(req_boff, eff_size);
                        coh_req_r   <= COHERENT_NONE;
                        dc_state    <= DC_UNCACHED_REQ;
                    end
                    else if (md_snoop_conflict) begin
                        dc_state <= DC_RETRY_READ;
                    end
                    else if (!req_atomic_r && req_split_r && md_hit && (!req_write_r || md_owned)) begin
                        plru_we_r  <= 1'b1;
                        plru_set_r <= req_set;
                        plru_val_r <= md_hit_w0;
                        if (req_write_r) begin
                            st_way_r      <= md_hit_w1;
                            st_need_mod_r <= (md_state != MODIFIED);
                            st_is_split_r <= 1'b1;
                            st_wdata_r    <= pack_wdata(req_boff, 2'b10, eff_wdata);
                            st_wmask_r    <= calc_mask(req_boff, 2'b10);
                            dc_state      <= DC_ST_COMMIT;
                        end
                        else if (!req_split_phase) begin
                            split_lo_rdata  <= miss_lkp_rword_r;
                            req_addr_r      <= req_addr_r + 32'd4;
                            req_split_phase <= 1'b1;
                            dc_state        <= DC_SPLIT_HI;
                        end
                        else begin
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b0;
                            resp_rdata_r <= {miss_lkp_rword_r, split_lo_rdata};
                            dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                        end
                    end
                    else if (req_atomic_r && req_op_r == LSU_LR && md_hit) begin
                        plru_we_r      <= 1'b1;
                        plru_set_r     <= req_set;
                        plru_val_r     <= md_hit_w0;
                        resv_valid     <= 1'b1;
                        resv_word_addr <= req_addr_r[31:2];
                        resp_valid_r   <= 1'b1;
                        resp_fault_r   <= 1'b0;
                        resp_rdata_r   <= {32'd0, miss_lkp_rword_r};
                        dc_state       <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                    end
                    else if (req_atomic_r && req_op_r != LSU_LR && md_hit && md_owned) begin
                        plru_we_r      <= 1'b1;
                        plru_set_r     <= req_set;
                        plru_val_r     <= md_hit_w0;
                        miss_way       <= md_way;
                        amo_old_word   <= miss_lkp_rword_r;
                        amo_need_write <= 1'b1;
                        dc_state       <= DC_AMO_EXEC;
                    end
                    else if (md_hit && (req_write_r || (req_atomic_r && req_op_r != LSU_LR)) && !md_owned) begin
                        miss_way   <= md_way;
                        miss_set   <= req_set;
                        miss_tag   <= req_tag;
                        bus_rd_r   <= 1'b0;
                        bus_wr_r   <= 1'b0;
                        bus_addr_r <= {eff_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        coh_req_r  <= COHERENT_UPGRADE;
                        dc_state   <= DC_UPGRADE_REQ;
                    end
                    else begin
                        miss_way <= md_victim_way;
                        miss_set <= req_set;
                        miss_tag <= req_tag;
                        if (md_victim_is_dirty) begin
                            wb_way        <= md_victim_way;
                            wb_set        <= req_set;
                            wb_tag        <= md_victim_way ? md_tag_w1 : md_tag_w0;
                            wb_snooped_r  <= 1'b0;
                            beat_cnt      <= '0;
                            wb_beat0_done <= 1'b0;
                            dc_state      <= DC_WB_READ;
                        end
                        else begin
                            beat_cnt          <= '0;
                            fill_shared_seen  <= 1'b0;
                            fill_inv_victim_r <= 1'b1;
                            bus_rd_r          <= 1'b1;
                            bus_wr_r          <= 1'b0;
                            bus_addr_r        <= {eff_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_mask_r        <= 8'hff;
                            coh_req_r         <= (req_write_r || (req_atomic_r && req_op_r != LSU_LR)) ?
                                                 COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            dc_state          <= DC_FILL_REQ;
                        end
                    end
                end

                DC_ST_COMMIT: begin
                    if (dcache.squash_miss) begin
                        pend_valid_r <= 1'b0;
                        dc_state     <= DC_IDLE;
                    end
                    else if (!(pb_tag_busy_wr && (pb_wr_set == req_set))) begin
                        if (resv_valid && (eff_addr[31:OFFSET_W] == resv_word_addr[31:OFFSET_W])) begin
                            resv_valid <= 1'b0;
                        end
                        if (st_is_split_r && !req_split_phase) begin
                            req_addr_r      <= req_addr_p4_r;
                            req_wdata_r     <= {32'd0, req_wdata_r[63:32]};
                            req_split_phase <= 1'b1;
                            dc_state        <= DC_SPLIT_HI;
                        end
                        else if (st_is_split_r) begin
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b0;
                            resp_rdata_r <= 64'd0;
                            dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                        end
                        else begin
                            dc_state <= DC_IDLE;
                        end
                    end
                end

                DC_UPGRADE_REQ: begin
                    if (snp_hits_req_line && snp_cmd_r == SNOOP_INVALIDATE) begin
                        beat_cnt         <= '0;
                        fill_shared_seen <= 1'b0;
                        bus_rd_r         <= 1'b1;
                        bus_wr_r         <= 1'b0;
                        bus_addr_r       <= {eff_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        bus_mask_r       <= 8'hff;
                        coh_req_r        <= COHERENT_READ_EXCLUSIVE;
                        dc_state         <= DC_FILL_REQ;
                    end
                    else if (!coherence.upgrade_wait && !upgr_snoop_hold) begin
                        coh_req_r <= COHERENT_NONE;
                        dc_state  <= DC_RETRY_READ;
                    end
                end

                DC_WB_READ: begin
                    if (wb_snooped_r || snp_hits_wb_line) begin
                        wb_snooped_r <= 1'b1;
                        dc_state     <= DC_WB_EVICT;
                    end
                    else begin
                        if (beat_cnt != '0) begin
                            wb_buf[beat_cnt - 1'b1] <= wb_way ? pa_data_w1 : pa_data_w0;
                        end
                        if (beat_cnt == BEAT_IDX_W'(BEATS - 1)) begin
                            beat_cnt <= '0;
                            dc_state <= DC_WB_SEND;
                        end
                        else begin
                            beat_cnt <= beat_cnt + 1'b1;
                        end
                    end
                end

                DC_WB_EVICT: begin
                    if (!(pb_tag_busy_wr && pb_wr_set == wb_set)) begin
                        beat_cnt         <= '0;
                        fill_shared_seen <= 1'b0;
                        bus_rd_r         <= 1'b1;
                        bus_wr_r         <= 1'b0;
                        bus_addr_r       <= {eff_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        bus_mask_r       <= 8'hff;
                        coh_req_r        <= (req_write_r || (req_atomic_r && req_op_r != LSU_LR)) ?
                                            COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                        dc_state         <= DC_FILL_REQ;
                    end
                end

                DC_WB_SEND: begin
                    if (!bus_wr_r) begin
                        wb_buf[BEATS - 1] <= wb_way ? pa_data_w1 : pa_data_w0;
                        if (wb_snooped_r || snp_hits_wb_line) begin
                            wb_snooped_r <= 1'b1;
                            dc_state     <= DC_WB_EVICT;
                        end
                        else begin
                            bus_wr_r      <= 1'b1;
                            bus_addr_r    <= {wb_tag, wb_set, {OFFSET_W{1'b0}}};
                            bus_wdata_r   <= wb_buf[0];
                            bus_mask_r    <= 8'hff;
                            coh_req_r     <= COHERENT_WRITEBACK;
                            beat_cnt      <= '0;
                            wb_beat0_done <= 1'b0;
                        end
                    end
                    else if (!wb_beat0_done && (wb_snooped_r || snp_hits_wb_line)) begin
                        bus_wr_r     <= 1'b0;
                        coh_req_r    <= COHERENT_NONE;
                        wb_snooped_r <= 1'b1;
                        dc_state     <= DC_WB_EVICT;
                    end
                    else if (!cache_bus.data_wait) begin
                        wb_beat0_done <= 1'b1;
                        if (cache_bus.data_error) begin
                            dcache.wb_failed      <= 1'b1;
                            dcache.wb_failed_line <= {wb_tag, wb_set, {OFFSET_W{1'b0}}};
                            bus_wr_r              <= 1'b0;
                            beat_cnt              <= '0;
                            fill_shared_seen      <= 1'b0;
                            bus_rd_r              <= 1'b1;
                            bus_addr_r            <= {eff_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_mask_r            <= 8'hff;
                            coh_req_r             <= (req_write_r || (req_atomic_r && req_op_r != LSU_LR)) ?
                                                     COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            dc_state              <= DC_FILL_REQ;
                        end
                        else if (beat_cnt == BEAT_IDX_W'(BEATS - 1)) begin
                            bus_wr_r         <= 1'b0;
                            beat_cnt         <= '0;
                            fill_shared_seen <= 1'b0;
                            bus_rd_r         <= 1'b1;
                            bus_addr_r       <= {eff_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_mask_r       <= 8'hff;
                            coh_req_r        <= (req_write_r || (req_atomic_r && req_op_r != LSU_LR)) ?
                                                COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            dc_state         <= DC_FILL_REQ;
                        end
                        else begin
                            beat_cnt    <= beat_cnt + 1'b1;
                            bus_addr_r  <= bus_addr_r + 32'd8;
                            bus_wdata_r <= wb_buf[beat_cnt + 1'b1];
                        end
                    end
                end

                DC_FILL_REQ: begin
                    if (fill_inv_victim_r && !(pb_tag_busy_wr && (pb_wr_set == miss_set))) begin
                        fill_inv_victim_r <= 1'b0;
                    end
                    if (bus_rd_r && !cache_bus.data_wait) begin
                        if (cache_bus.data_error) begin
                            bus_rd_r     <= 1'b0;
                            coh_req_r    <= COHERENT_NONE;
                            lock_req_r   <= 1'b0;
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b1;
                            resp_rdata_r <= 64'd0;
                            pend_valid_r <= 1'b0;
                            dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                        end
                        else begin
                            if (coherence.shared) begin
                                fill_shared_seen <= 1'b1;
                            end
                            if (beat_cnt == req_beat) begin
                                fill_hit_beat <= cache_bus.data_read_data;
                            end
                            if (beat_cnt == BEAT_IDX_W'(BEATS - 1)) begin
                                bus_rd_r   <= 1'b0;
                                coh_req_r  <= COHERENT_NONE;
                                plru_we_r  <= 1'b1;
                                plru_set_r <= miss_set;
                                plru_val_r <= !miss_way;
                                dc_state   <= DC_FILL_APPLY;
                            end
                            else begin
                                beat_cnt   <= beat_cnt + 1'b1;
                                bus_addr_r <= bus_addr_r + 32'd8;
                            end
                        end
                    end
                end

                DC_FILL_APPLY: begin
                    if (req_atomic_r) begin
                        if (req_op_r == LSU_LR) begin
                            logic [63:0] wval;
                            wval           = extract_rdata(req_boff, 2'b10, fill_hit_beat);
                            resv_valid     <= 1'b1;
                            resv_word_addr <= req_addr_r[31:2];
                            resp_valid_r   <= 1'b1;
                            resp_fault_r   <= 1'b0;
                            resp_rdata_r   <= {32'd0, wval[31:0]};
                            dc_state       <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                        end
                        else begin
                            logic [63:0] wval;
                            wval           = extract_rdata(req_boff, 2'b10, fill_hit_beat);
                            amo_old_word   <= wval[31:0];
                            amo_need_write <= 1'b1;
                            dc_state       <= DC_AMO_EXEC;
                        end
                    end
                    else if (req_write_r) begin
                        if (!fill_apply_snoop_stall) begin
                            if (resv_valid && (eff_addr[31:OFFSET_W] == resv_word_addr[31:OFFSET_W])) begin
                                resv_valid <= 1'b0;
                            end
                            if (req_split_r && !req_split_phase) begin
                                req_addr_r      <= req_addr_p4_r;
                                req_wdata_r     <= {32'd0, req_wdata_r[63:32]};
                                req_split_phase <= 1'b1;
                                dc_state        <= DC_SPLIT_HI;
                            end
                            else begin
                                resp_valid_r <= 1'b1;
                                resp_fault_r <= 1'b0;
                                resp_rdata_r <= 64'd0;
                                if (PIPE_MODE && pend_valid_r) begin
                                    req_write_r     <= pend_write_r;
                                    req_atomic_r    <= pend_atomic_r;
                                    req_op_r        <= pend_op_r;
                                    req_addr_r      <= pend_addr_r;
                                    req_size_r      <= pend_size_r;
                                    req_wdata_r     <= pend_wdata_r;
                                    req_split_r     <= pend_split_r;
                                    req_in_ram_r    <= pend_in_ram_r;
                                    req_split_phase <= 1'b0;
                                    req_locked_r    <= 1'b0;
                                    pend_valid_r    <= 1'b0;
                                    dc_state        <= DC_RETRY_READ;
                                end
                                else begin
                                    dc_state <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                                end
                            end
                        end
                    end
                    else begin
                        logic [63:0] rval;
                        rval = req_split_r ? extract_rdata(req_boff, 2'b10, fill_hit_beat)
                                           : extract_load_op(req_boff, req_op_r, fill_hit_beat);
                        if (req_split_r && !req_split_phase) begin
                            split_lo_rdata  <= rval[31:0];
                            req_addr_r      <= req_addr_p4_r;
                            req_split_phase <= 1'b1;
                            dc_state        <= DC_SPLIT_HI;
                        end
                        else if (req_split_r) begin
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b0;
                            resp_rdata_r <= {rval[31:0], split_lo_rdata};
                            dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                        end
                        else begin
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b0;
                            resp_rdata_r <= rval;
                            if (PIPE_MODE && pend_valid_r) begin
                                req_write_r     <= pend_write_r;
                                req_atomic_r    <= pend_atomic_r;
                                req_op_r        <= pend_op_r;
                                req_addr_r      <= pend_addr_r;
                                req_size_r      <= pend_size_r;
                                req_wdata_r     <= pend_wdata_r;
                                req_split_r     <= pend_split_r;
                                req_in_ram_r    <= pend_in_ram_r;
                                req_split_phase <= 1'b0;
                                req_locked_r    <= 1'b0;
                                pend_valid_r    <= 1'b0;
                                dc_state        <= DC_RETRY_READ;
                            end
                            else begin
                                dc_state <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                            end
                        end
                    end
                end

                DC_AMO_EXEC: begin
                    amo_new_word_r <= (req_op_r == LSU_SC) ? req_wdata_r[31:0] : amo_new_word;
                    dc_state       <= DC_AMO_COMMIT;
                end

                DC_AMO_COMMIT: begin
                    if (!amo_snoop_stall) begin
                        amo_need_write <= 1'b0;
                        if (resv_valid && (req_addr_r[31:OFFSET_W] == resv_word_addr[31:OFFSET_W])) begin
                            resv_valid <= 1'b0;
                        end
                        lock_req_r   <= 1'b0;
                        resp_valid_r <= 1'b1;
                        resp_fault_r <= 1'b0;
                        resp_rdata_r <= (req_op_r == LSU_SC) ? 64'd0 : {32'd0, amo_old_word};
                        dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                    end
                end

                DC_UNCACHED_REQ: begin
                    if ((bus_rd_r || bus_wr_r) && !cache_bus.data_wait) begin
                        bus_rd_r <= 1'b0;
                        bus_wr_r <= 1'b0;
                        if (cache_bus.data_error) begin
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b1;
                            resp_rdata_r <= 64'd0;
                            pend_valid_r <= 1'b0;
                            dc_state     <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                        end
                        else if (req_split_r && !req_split_phase) begin
                            logic [63:0] rval;
                            rval            = extract_rdata(req_boff, 2'b10, cache_bus.data_read_data);
                            split_lo_rdata  <= rval[31:0];
                            req_addr_r      <= req_addr_p4_r;
                            req_wdata_r     <= {32'd0, req_wdata_r[63:32]};
                            req_split_phase <= 1'b1;
                            bus_rd_r        <= !req_write_r;
                            bus_wr_r        <= req_write_r;
                            bus_addr_r      <= {req_addr_p4_r[31:3], 3'b000};
                            bus_wdata_r     <= pack_wdata(3'd0, 2'b10, {32'd0, req_wdata_r[63:32]});
                            bus_mask_r      <= 8'h0f;
                            coh_req_r       <= COHERENT_NONE;
                        end
                        else begin
                            logic [63:0] rval;
                            rval         = req_split_r ? extract_rdata(req_boff, 2'b10, cache_bus.data_read_data)
                                                       : extract_load_op(req_boff, req_op_r, cache_bus.data_read_data);
                            resp_valid_r <= 1'b1;
                            resp_fault_r <= 1'b0;
                            resp_rdata_r <= req_write_r ? 64'd0 :
                                            (req_split_r ? {rval[31:0], split_lo_rdata} : rval);
                            if (PIPE_MODE && pend_valid_r) begin
                                req_write_r     <= pend_write_r;
                                req_atomic_r    <= pend_atomic_r;
                                req_op_r        <= pend_op_r;
                                req_addr_r      <= pend_addr_r;
                                req_size_r      <= pend_size_r;
                                req_wdata_r     <= pend_wdata_r;
                                req_split_r     <= pend_split_r;
                                req_in_ram_r    <= pend_in_ram_r;
                                req_split_phase <= 1'b0;
                                req_locked_r    <= 1'b0;
                                pend_valid_r    <= 1'b0;
                                dc_state        <= DC_RETRY_READ;
                            end
                            else begin
                                dc_state <= PIPE_MODE ? DC_IDLE : DC_RESP_HOLD;
                            end
                        end
                    end
                end

                // =============================================================
                // BRAM-Backed Sequential Clean / Halt Scan (1 set/cycle, 0 FFs!)
                // =============================================================
                DC_CLEAN_RD: begin
                    if (!clean_chk_snoop_hold) begin
                        dc_state <= DC_CLEAN_CHK;
                    end
                end

                DC_CLEAN_CHK: begin
                    if (clean_chk_snoop_hold) begin
                        dc_state <= DC_CLEAN_RD;
                    end
                    else if (pa_st_w0 == MODIFIED) begin
                        wb_set        <= scan_ptr;
                        wb_way        <= 1'b0;
                        wb_tag        <= pa_tag_w0;
                        wb_snooped_r  <= 1'b0;
                        beat_cnt      <= '0;
                        wb_beat0_done <= 1'b0;
                        dc_state      <= DC_CLEAN_READ;
                    end
                    else if (pa_st_w1 == MODIFIED) begin
                        wb_set        <= scan_ptr;
                        wb_way        <= 1'b1;
                        wb_tag        <= pa_tag_w1;
                        wb_snooped_r  <= 1'b0;
                        beat_cnt      <= '0;
                        wb_beat0_done <= 1'b0;
                        dc_state      <= DC_CLEAN_READ;
                    end
                    else if (scan_ptr == DIDX_W'(SETS - 1)) begin
                        if (is_halt_scan) begin
                            flushed_r <= 1'b1;
                        end
                        else if (is_clean_scan) begin
                            clean_done_r <= 1'b1;
                        end
                        dc_state <= DC_IDLE;
                    end
                    else begin
                        scan_ptr <= scan_ptr + 1'b1;
                        dc_state <= DC_CLEAN_RD;
                    end
                end

                DC_CLEAN_READ: begin
                    if (wb_snooped_r || snp_hits_wb_line) begin
                        wb_snooped_r <= 1'b1;
                        dc_state     <= DC_CLEAN_RD;
                    end
                    else begin
                        if (beat_cnt != '0) begin
                            wb_buf[beat_cnt - 1'b1] <= wb_way ? pa_data_w1 : pa_data_w0;
                        end
                        if (beat_cnt == BEAT_IDX_W'(BEATS - 1)) begin
                            dc_state <= DC_CLEAN_SEND;
                        end
                        else begin
                            beat_cnt <= beat_cnt + 1'b1;
                        end
                    end
                end

                DC_CLEAN_SEND: begin
                    if (!bus_wr_r) begin
                        wb_buf[BEATS - 1] <= wb_way ? pa_data_w1 : pa_data_w0;
                        if (wb_snooped_r || snp_hits_wb_line) begin
                            wb_snooped_r <= 1'b1;
                            dc_state     <= DC_CLEAN_RD;
                        end
                        else begin
                            bus_wr_r      <= 1'b1;
                            bus_addr_r    <= {wb_tag, wb_set, {OFFSET_W{1'b0}}};
                            bus_wdata_r   <= wb_buf[0];
                            bus_mask_r    <= 8'hff;
                            coh_req_r     <= COHERENT_WRITEBACK;
                            beat_cnt      <= '0;
                            wb_beat0_done <= 1'b0;
                        end
                    end
                    else if (!wb_beat0_done && (wb_snooped_r || snp_hits_wb_line)) begin
                        bus_wr_r     <= 1'b0;
                        coh_req_r    <= COHERENT_NONE;
                        wb_snooped_r <= 1'b1;
                        dc_state     <= DC_CLEAN_RD;
                    end
                    else if (!cache_bus.data_wait) begin
                        wb_beat0_done <= 1'b1;
                        if (cache_bus.data_error) begin
                            dcache.wb_failed      <= 1'b1;
                            dcache.wb_failed_line <= {wb_tag, wb_set, {OFFSET_W{1'b0}}};
                            bus_wr_r              <= 1'b0;
                            coh_req_r             <= COHERENT_NONE;
                            dc_state              <= DC_CLEAN_RD;
                        end
                        else if (beat_cnt == BEAT_IDX_W'(BEATS - 1)) begin
                            bus_wr_r  <= 1'b0;
                            coh_req_r <= COHERENT_NONE;
                            dc_state  <= DC_CLEAN_RD;
                        end
                        else begin
                            beat_cnt    <= beat_cnt + 1'b1;
                            bus_addr_r  <= bus_addr_r + 32'd8;
                            bus_wdata_r <= wb_buf[beat_cnt + 1'b1];
                        end
                    end
                end

                default: begin
                    dc_state <= DC_IDLE;
                end
            endcase
        end
    end
endmodule
