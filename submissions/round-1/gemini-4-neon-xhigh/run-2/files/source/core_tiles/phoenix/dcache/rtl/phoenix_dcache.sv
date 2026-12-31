`ifndef PHOENIX_DCACHE_SV
`define PHOENIX_DCACHE_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "coherence_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "phoenix_pkg.vh"

// 2-way set-associative MESI BRAM Data Cache with:
// - Single 64-bit SDP BRAM bank per way ({set_idx, beat[1:0]} -> 8 RAMB36 for 32 KiB,
//   4 RAMB36 for 16 KiB; zero 256-bit data muxes and 1-cycle load hits!)
// - True Dual-Port BRAM metadata ({gen, MESI state, tag} -> 1 RAMB36 total,
//   zero FF state arrays, 1-cycle generation-tagged reset!)
// - Parameterizable byte-granular forwarding Store Buffer (1-cycle non-blocking stores)
// - Native 64-bit load/store support (LB/LH/LW/FLW/FLD, SB/SH/SW/FSW/FSD)
// - Full RV32A LR.W / SC.W / AMO*.W engine with local reservation + bus lock
// - 4-beat 64-bit refill/writeback/snoop-supply (zero wide crossbar overhead)
// - 64-group dirty bitmap for fast halt-flush and I/O-fence dirty writeback
module phoenix_dcache #(
    parameter int IDX_W      = 9,  // 512 sets -> 32 KiB (8 -> 16 KiB, 10 -> 64 KiB)
    parameter int WAYS       = 2,
    parameter int LINE_BYTES = 32,
    parameter int SB_DEPTH   = 4
) (
    input  logic                 clk,
    input  logic                 n_rst,
    // Core LSU request interface
    input  logic                 req_valid,
    input  phoenix_pkg::lsu_op_t req_op,
    input  logic [31:0]          req_addr,     // byte address (alignment-checked by core)
    input  logic [63:0]          req_wdata,    // raw store/AMO value in LSBs
    input  logic                 clear_res,    // clear LR reservation on trap/MRET
    input  logic                 halt_flush,   // core halted: drain SB and write back all dirty lines
    input  logic                 clean_req,    // I/O FENCE: write back all dirty lines to RAM
    output logic                 req_ready,    // 1 = request accepted on this rising edge
    output logic                 resp_valid,   // 1 = response ready for active blocking op
    output logic [63:0]          resp_rdata,   // zero/sign-extended 32b or 64b result (SC returns 0/1)
    output logic                 resp_error,   // access fault on uncached / atomic OOB
    output logic                 sb_empty,     // store buffer completely drained
    output logic                 flushed,      // halt_flush completed (SB empty and no M lines)
    output logic                 clean_done,   // 1-cycle pulse when clean_req completes
    output logic                 wb_error,     // writeback or snoop-writeback failed (sets mwberr)
    // Fabric data & coherence interfaces
    cache_fabric_if.dcache       fabric,
    coherent_bus_if.cache        coherent
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import phoenix_pkg::*;

    localparam int NUM_SETS  = 1 << IDX_W;
    localparam int DATA_AW   = IDX_W + 2;
    localparam int NUM_BEATS = 1 << DATA_AW;
    localparam int OFF_W     = $clog2(LINE_BYTES); // 5
    localparam int TAG_W     = 32 - IDX_W - OFF_W; // 18 for 32 KiB, 19 for 16 KiB
    localparam int GEN_W     = 8;
    localparam int META_W    = GEN_W + 2 + TAG_W;  // 28..29 bits -> 1 TDP RAMB18 per way
    localparam int GRP_BITS  = (IDX_W >= 9) ? 6 : ((IDX_W >= 4) ? 4 : IDX_W);
    localparam int GRP_N     = 1 << GRP_BITS;
    localparam int GRP_SH    = IDX_W - GRP_BITS;
    localparam int GRP_STEP  = 1 << GRP_SH;
    localparam int SB_W      = (SB_DEPTH > 1) ? $clog2(SB_DEPTH) : 1;

    // =========================================================================
    // Storage Arrays: TDP Metadata BRAMs + LUTRAM LRU + 64-bit Data BRAMs
    // (Way 1 & LRU omitted cleanly when WAYS == 1 for compact worker tiles.)
    // =========================================================================
    (* ram_style = "block" *) logic [META_W-1:0] meta_w0 [0:NUM_SETS-1];
    (* ram_style = "block" *) logic [63:0]       data_w0 [0:NUM_BEATS-1];

`ifndef SYNTHESIS
    initial begin
        for (int i = 0; i < NUM_SETS; i++) begin
            meta_w0[i] = '0;
        end
    end
`endif

    // Generation counter persists across resets (1-cycle reset, scrubs on 255 wrap).
    logic [GEN_W-1:0] dc_gen        = '0;
    logic             dc_gen_bumped = 1'b0;
    logic             scrub_active  = 1'b0;
    logic [IDX_W-1:0] scrub_idx     = '0;
    logic             rst_seen;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rst_seen <= 1'b1;
        end
        else begin
            rst_seen <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (rst_seen) begin
            if (!dc_gen_bumped) begin
                dc_gen_bumped <= 1'b1;
                if (dc_gen == {GEN_W{1'b1}}) begin
                    dc_gen       <= GEN_W'(1);
                    scrub_active <= 1'b1;
                    scrub_idx    <= '0;
                end
                else begin
                    dc_gen <= dc_gen + GEN_W'(1);
                end
            end
        end
        else begin
            dc_gen_bumped <= 1'b0;
            if (scrub_active) begin
                if (scrub_idx == IDX_W'(NUM_SETS - 1)) begin
                    scrub_active <= 1'b0;
                end
                else begin
                    scrub_idx <= scrub_idx + IDX_W'(1);
                end
            end
        end
    end

    function automatic cache_state_t unpack_state(input logic [META_W-1:0] m, input logic [GEN_W-1:0] cur_g);
        if (m[META_W-1 -: GEN_W] != cur_g) begin
            return INVALID;
        end
        return cache_state_t'(m[TAG_W +: 2]);
    endfunction

    function automatic logic [TAG_W-1:0] unpack_tag(input logic [META_W-1:0] m);
        return m[TAG_W-1:0];
    endfunction

    function automatic logic [META_W-1:0] pack_meta(
        input logic [GEN_W-1:0] g,
        input cache_state_t     st,
        input logic [TAG_W-1:0] tg
    );
        return {g, st, tg};
    endfunction

    // =========================================================================
    // FIFO Byte-Granular Forwarding Store Buffer
    // =========================================================================
    typedef struct packed {
        logic        valid;
        logic [28:0] beat_addr; // addr[31:3] (64-bit aligned)
        logic [7:0]  be;        // byte enable within 64-bit beat
        logic [63:0] data;      // byte-positioned 64-bit store data
    } sb_entry_t;

    sb_entry_t       sb [0:SB_DEPTH-1];
    logic [SB_W-1:0] sb_head;
    logic [SB_W-1:0] sb_tail;
    logic [SB_W:0]   sb_count;
    logic            sb_full;

    assign sb_empty = (sb_count == '0);
    assign sb_full  = (sb_count == (SB_W+1)'(SB_DEPTH));

    // Local LR/SC Reservation Set (32-byte line granularity).
    logic        res_valid;
    logic [26:0] res_line;

    function automatic logic is_cacheable_ram(input logic [31:0] addr);
        return (addr - memory_map_pkg::RAM_BASE) < soc_config_pkg::RAM_BYTES;
    endfunction

    function automatic logic [7:0] op_be(input lsu_op_t op, input logic [2:0] off);
        case (op)
            LSU_LB, LSU_LBU, LSU_SB: return 8'h01 << off;
            LSU_LH, LSU_LHU, LSU_SH: return 8'h03 << off;
            LSU_FLD, LSU_FSD:        return 8'hFF;
            default:                 return 8'h0F << off;
        endcase
    endfunction

    function automatic logic [63:0] align_store_data(input lsu_op_t op, input logic [2:0] off, input logic [63:0] raw);
        case (op)
            LSU_SB:  return {8{raw[7:0]}};
            LSU_SH:  return {4{raw[15:0]}};
            LSU_FSD: return raw;
            default: return {2{raw[31:0]}};
        endcase
    endfunction

    function automatic logic [63:0] extract_load_data(input lsu_op_t op, input logic [2:0] off, input logic [63:0] beat);
        logic [31:0] w32;
        logic [15:0] h16;
        logic [7:0]  b8;
        w32 = off[2] ? beat[63:32] : beat[31:0];
        h16 = off[1] ? w32[31:16]  : w32[15:0];
        b8  = off[0] ? h16[15:8]   : h16[7:0];
        case (op)
            LSU_LB:  return {32'd0, {{24{b8[7]}},  b8}};
            LSU_LBU: return {32'd0, 24'd0,         b8};
            LSU_LH:  return {32'd0, {{16{h16[15]}}, h16}};
            LSU_LHU: return {32'd0, 16'd0,         h16};
            LSU_FLW: return {32'hffff_ffff,        w32};
            LSU_FLD: return beat;
            default: return {32'd0,                w32};
        endcase
    endfunction

    function automatic logic [31:0] compute_amo(input lsu_op_t op, input logic [31:0] old_v, input logic [31:0] src_v);
        logic        is_sub;
        logic [32:0] sum_ext;
        logic        lt_u;
        logic        lt_s;
        is_sub  = (op != LSU_AMOADD);
        sum_ext = {1'b0, old_v} + {1'b0, is_sub ? ~src_v : src_v} + {32'd0, is_sub};
        lt_u    = !sum_ext[32];
        lt_s    = (old_v[31] != src_v[31]) ? old_v[31] : sum_ext[31];
        case (op)
            LSU_AMOSWAP: return src_v;
            LSU_AMOADD:  return sum_ext[31:0];
            LSU_AMOXOR:  return old_v ^ src_v;
            LSU_AMOAND:  return old_v & src_v;
            LSU_AMOOR:   return old_v | src_v;
            LSU_AMOMIN:  return lt_s ? old_v : src_v;
            LSU_AMOMAX:  return lt_s ? src_v : old_v;
            LSU_AMOMINU: return lt_u ? old_v : src_v;
            LSU_AMOMAXU: return lt_u ? src_v : old_v;
            default:     return src_v;
        endcase
    endfunction

    // =========================================================================
    // Main Cache FSM + Independent Snoop FSM
    // =========================================================================
    typedef enum logic [4:0] {
        DC_IDLE       = 5'd0,
        DC_LOAD_CHK   = 5'd1,
        DC_SB_CHK     = 5'd2,
        DC_LOCK_WAIT  = 5'd3,
        DC_ATOM_CHK   = 5'd4,
        DC_WB_READ    = 5'd5,
        DC_WB_CAP     = 5'd6,
        DC_WB_BUS     = 5'd7,
        DC_REFILL     = 5'd8,
        DC_UPGRADE    = 5'd9,
        DC_UNCACHED   = 5'd10,
        DC_FLUSH_SCAN = 5'd11,
        DC_FLUSH_CHK  = 5'd12,
        DC_FLUSH_READ = 5'd13,
        DC_FLUSH_BUS  = 5'd14,
        DC_ATOM_WR    = 5'd15,
        DC_ATOM_PREP  = 5'd16
    } dc_state_t;

    typedef enum logic [1:0] {
        SNP_IDLE   = 2'd0,
        SNP_TAG    = 2'd1,
        SNP_DATA   = 2'd2,
        SNP_ANSWER = 2'd3
    } snp_state_t;

    dc_state_t  state;
    snp_state_t snp_state;

    // Active transaction registers
    logic             tx_is_sb;
    lsu_op_t          tx_op;
    logic [31:0]      tx_addr;
    logic [63:0]      tx_wdata;
    logic [7:0]       tx_be;
    logic             tx_need_excl;
    logic             tx_way;
    logic [31:0]      tx_wb_addr;
    logic             tx_wb_snooped;
    logic [63:0]      tx_line [0:3];
    logic [63:0]      tx_saved_beat; // target 64-bit beat captured during refill or upgrade
    logic [63:0]      tx_atom_wdata; // registered AMO/SC write beat computed in DC_ATOM_PREP
    logic [31:0]      tx_atom_old;   // registered AMO old word captured in DC_ATOM_PREP
    logic             tx_atom_upgrade;
    logic [1:0]       tx_beat;
    logic             tx_locked;
    logic [31:0]      tx_lock_addr;

    logic             done_valid;
    logic [63:0]      done_rdata;
    logic             done_error;
    logic             fast_ack_r;
    logic             fast_err_r;

    // Halt / I/O-fence flush scanner + 64-group dirty bitmap
    logic [IDX_W-1:0] flush_set;
    logic             flush_way;
    logic             flush_done_r;
    logic             flush_is_halt;
    logic             clean_done_r;
    logic [GRP_N-1:0] dirty_grp;

    // Snoop registers
    snoop_command_t    snp_cmd_r;
    logic [31:0]       snp_addr_r;
    logic [IDX_W-1:0]  snp_idx_r;
    logic [TAG_W-1:0]  snp_tag_r;
    logic [META_W-1:0] snp_rmeta0;
    logic [META_W-1:0] snp_rmeta1;
    logic              snp_hit_way;
    logic [1:0]        snp_beat;
    snoop_response_t   snp_resp_r;
    beat_t [3:0]       snp_line_r;

    // Single 64-bit CPU BRAM read outputs per way
    logic [META_W-1:0] cpu_rmeta0;
    logic [META_W-1:0] cpu_rmeta1;
    logic              cpu_rlru;
    logic [63:0]       cpu_rd_w0;
    logic [63:0]       cpu_rd_w1;

    // Store Buffer forwarding lookup.
    logic [28:0] sb_lookup_beat;
    logic [7:0]  sb_fwd_mask;
    logic [63:0] sb_fwd_data;

    assign sb_lookup_beat = tx_addr[31:3];

    always_comb begin
        sb_fwd_mask = 8'h00;
        sb_fwd_data = 64'd0;
        if (SB_DEPTH == 1) begin
            if (!sb_empty && sb[0].valid && (sb[0].beat_addr == sb_lookup_beat)) begin
                sb_fwd_mask = sb[0].be;
                sb_fwd_data = sb[0].data;
            end
        end
        else begin
            for (int k = 0; k < SB_DEPTH; k++) begin
                logic [SB_W-1:0] idx;
                idx = sb_head + SB_W'(k);
                if ((SB_W+1)'(k) < sb_count && sb[idx].valid && (sb[idx].beat_addr == sb_lookup_beat)) begin
                    for (int b = 0; b < 8; b++) begin
                        if (sb[idx].be[b]) begin
                            sb_fwd_mask[b]        = 1'b1;
                            sb_fwd_data[8*b +: 8] = sb[idx].data[8*b +: 8];
                        end
                    end
                end
            end
        end
    end

    // Classify incoming request.
    logic req_is_cache_load;
    logic req_is_cache_store;
    logic req_is_fence;
    logic req_is_atomic;
    logic req_is_uncached;

    always_comb begin
        req_is_fence       = (req_op == LSU_FENCE || req_op == LSU_FENCE_I);
        req_is_atomic      = (req_op == LSU_LR_W || req_op == LSU_SC_W || is_amo_op(req_op));
        req_is_cache_load  = is_load_op(req_op) && (req_op != LSU_LR_W) && is_cacheable_ram(req_addr);
        req_is_cache_store = is_store_op(req_op) && (req_op != LSU_SC_W) && is_cacheable_ram(req_addr);
        req_is_uncached    = !req_is_fence && !req_is_atomic && !req_is_cache_load && !req_is_cache_store;
    end

    // =========================================================================
    // Snoop Hit Evaluation (Port B)
    // =========================================================================
    cache_state_t     snp_st0, snp_st1;
    logic [TAG_W-1:0] snp_t0, snp_t1;
    logic             snp_h0, snp_h1, snp_wb_hit;
    logic             snp_uses_data_port;
    logic [1:0]       snp_data_beat;
    logic             snp_updates_state;
    logic [IDX_W-1:0] snp_upd_idx;
    logic             snp_upd_way;
    cache_state_t     snp_upd_state;

    always_comb begin
        snp_st0    = (rst_seen || scrub_active) ? INVALID : unpack_state(snp_rmeta0, dc_gen);
        snp_st1    = (WAYS < 2 || rst_seen || scrub_active) ? INVALID : unpack_state(snp_rmeta1, dc_gen);
        snp_t0     = unpack_tag(snp_rmeta0);
        snp_t1     = unpack_tag(snp_rmeta1);
        snp_h0     = (snp_st0 != INVALID) && (snp_t0 == snp_tag_r);
        snp_h1     = (WAYS >= 2) && (snp_st1 != INVALID) && (snp_t1 == snp_tag_r);
        snp_wb_hit = (state == DC_WB_BUS || state == DC_FLUSH_BUS) &&
                     (tx_beat == 2'd0) &&
                     (tx_wb_addr[31:5] == snp_addr_r[31:5]);

        // Snoop reads beat 0 in SNP_TAG and beats 1..3 during SNP_DATA (snp_beat 0..2).
        // Drive data-port ownership strictly from snoop state FFs so Port B
        // metadata tag compare never reaches data_w0/data_w1 ENARDEN or ADDR.
        if (snp_state == SNP_TAG) begin
            snp_uses_data_port = 1'b1;
            snp_data_beat      = 2'd0;
        end
        else if ((snp_state == SNP_DATA) && (snp_beat != 2'd3)) begin
            snp_uses_data_port = 1'b1;
            snp_data_beat      = snp_beat + 2'd1;
        end
        else begin
            snp_uses_data_port = 1'b0;
            snp_data_beat      = 2'd0;
        end

        snp_updates_state = (snp_state == SNP_TAG) && !snp_wb_hit && (snp_h0 || snp_h1);
        snp_upd_idx       = snp_idx_r;
        snp_upd_way       = snp_h1 ? 1'b1 : 1'b0;
        snp_upd_state     = (snp_cmd_r == SNOOP_INVALIDATE) ? INVALID : SHARED;
    end

    // =========================================================================
    // CPU Hit Evaluation (Port A)
    // =========================================================================
    logic [IDX_W-1:0] tx_idx;
    logic [TAG_W-1:0] tx_tag;
    logic [1:0]       tx_beat_sel;
    cache_state_t     tx_st0, tx_st1;
    logic [TAG_W-1:0] tx_t0, tx_t1;
    logic             tx_h0, tx_h1, tx_hit;
    logic             tx_hit_way;
    cache_state_t     tx_hit_state;
    logic             tx_snp_clash;
    logic             tx_recheck;

    assign tx_idx       = tx_addr[OFF_W+IDX_W-1 : OFF_W];
    assign tx_tag       = tx_addr[31 : OFF_W+IDX_W];
    assign tx_beat_sel  = tx_addr[4:3];
    assign tx_st0       = (rst_seen || scrub_active) ? INVALID : unpack_state(cpu_rmeta0, dc_gen);
    assign tx_st1       = (WAYS < 2 || rst_seen || scrub_active) ? INVALID : unpack_state(cpu_rmeta1, dc_gen);
    assign tx_t0        = unpack_tag(cpu_rmeta0);
    assign tx_t1        = unpack_tag(cpu_rmeta1);
    assign tx_h0        = (tx_st0 != INVALID) && (tx_t0 == tx_tag);
    assign tx_h1        = (WAYS >= 2) && (tx_st1 != INVALID) && (tx_t1 == tx_tag);
    assign tx_hit       = tx_h0 || tx_h1;
    assign tx_hit_way   = tx_h1 ? 1'b1 : 1'b0;
    assign tx_hit_state = tx_h1 ? tx_st1 : tx_st0;
    assign tx_snp_clash = (snp_state == SNP_TAG) && (snp_idx_r == tx_idx);

    // =========================================================================
    // Refill / AMO / Load-Extract / Store-Align Shared Datapaths
    // =========================================================================
    logic         refill_beat_ok;
    logic         refill_finishing;
    cache_state_t refill_new_state;
    logic [63:0]  refill_target_beat;

    assign refill_beat_ok     = (state == DC_REFILL) && !fabric.data_wait && !fabric.data_error;
    assign refill_finishing   = refill_beat_ok && (tx_beat == 2'd3);
    assign refill_target_beat = (tx_beat_sel == 2'd3) ? fabric.data_read_data : tx_saved_beat;

    always_comb begin
        if (tx_is_sb || is_amo_op(tx_op) || (tx_op == LSU_SC_W && res_valid && res_line == tx_addr[31:5])) begin
            refill_new_state = MODIFIED;
        end
        else if (tx_need_excl) begin
            refill_new_state = EXCLUSIVE;
        end
        else begin
            refill_new_state = coherent.shared ? SHARED : EXCLUSIVE;
        end
    end

    logic [63:0] atom_cur_beat;
    logic [31:0] atom_old_word;
    logic [31:0] atom_new_word;
    logic [63:0] atom_new_beat;
    logic [7:0]  atom_be;

    always_comb begin
        atom_cur_beat = tx_saved_beat;
        atom_old_word = tx_addr[2] ? atom_cur_beat[63:32] : atom_cur_beat[31:0];
        atom_new_word = (tx_op == LSU_SC_W) ? tx_wdata[31:0] : compute_amo(tx_op, atom_old_word, tx_wdata[31:0]);
        atom_new_beat = tx_addr[2] ? {atom_new_word, atom_cur_beat[31:0]} : {atom_cur_beat[63:32], atom_new_word};
        atom_be       = tx_addr[2] ? 8'hF0 : 8'h0F;
    end

    logic        load_hit_now;
    logic [63:0] load_hit_rdata;
    logic [63:0] load_extract_beat;
    logic [63:0] load_extracted_data;
    logic [63:0] req_aligned_wdata;

    assign req_aligned_wdata = align_store_data(req_op, req_addr[2:0], req_wdata);

    // Parallel per-way SB merge + load extraction keeps tag-hit tx_h1 off the
    // extraction tree (only driving the final 2:1 way mux).
    always_comb begin
        logic        all_in_sb;
        logic [63:0] merged_w0;
        logic [63:0] merged_w1;
        logic [63:0] ext_w0;
        logic [63:0] ext_w1;
        logic [63:0] raw_beat;
        logic [63:0] merged_beat;
        logic        use_sb_merge;

        all_in_sb = ((tx_be & ~sb_fwd_mask) == 8'h00);
        for (int b = 0; b < 8; b++) begin
            merged_w0[8*b +: 8] = sb_fwd_mask[b] ? sb_fwd_data[8*b +: 8] : cpu_rd_w0[8*b +: 8];
            merged_w1[8*b +: 8] = sb_fwd_mask[b] ? sb_fwd_data[8*b +: 8] : cpu_rd_w1[8*b +: 8];
        end
        ext_w0         = extract_load_data(tx_op, tx_addr[2:0], merged_w0);
        ext_w1         = extract_load_data(tx_op, tx_addr[2:0], merged_w1);
        load_hit_rdata = (WAYS >= 2 && tx_h1) ? ext_w1 : ext_w0;
        load_hit_now   = (state == DC_LOAD_CHK) && !tx_recheck && (all_in_sb || (tx_hit && !tx_snp_clash));

        // Uncached and refill completion path (independent of way tag compare).
        if (state == DC_UNCACHED) begin
            raw_beat     = fabric.data_read_data;
            use_sb_merge = 1'b0;
        end
        else begin
            raw_beat     = refill_target_beat;
            use_sb_merge = (tx_op != LSU_LR_W);
        end
        for (int b = 0; b < 8; b++) begin
            merged_beat[8*b +: 8] = (use_sb_merge && sb_fwd_mask[b]) ? sb_fwd_data[8*b +: 8] : raw_beat[8*b +: 8];
        end
        load_extract_beat   = merged_beat;
        load_extracted_data = extract_load_data(tx_op, tx_addr[2:0], load_extract_beat);
    end

    logic snp_port_busy;
    logic accept_in_load_hit;
    logic can_accept_idle;
    assign snp_port_busy      = (snp_state == SNP_TAG) || ((snp_state == SNP_DATA) && (snp_beat != 2'd3));
    assign accept_in_load_hit = (SB_DEPTH == 1)
                              ? 1'b0
                              : (load_hit_now && !snp_port_busy && !halt_flush && !clean_req && !rst_seen && !scrub_active);
    assign can_accept_idle    = (state == DC_IDLE) && ((SB_DEPTH == 1) ? sb_empty : 1'b1) &&
                                !snp_port_busy && !halt_flush && !clean_req && !rst_seen && !scrub_active;

    always_comb begin
        req_ready = 1'b0;
        if (SB_DEPTH == 1) begin
            // Invariant for SB_DEPTH == 1: req_ready is strictly pure-FF (can_accept_idle),
            // completely decoupling dcache tag BRAM lookup from core issue/stall paths.
            req_ready = can_accept_idle;
        end
        else if (req_is_cache_load) begin
            req_ready = can_accept_idle || accept_in_load_hit;
        end
        else if (req_is_cache_store) begin
            req_ready = (can_accept_idle || accept_in_load_hit) && !sb_full;
        end
        else begin
            req_ready = can_accept_idle && sb_empty;
        end
    end

    assign resp_valid = load_hit_now || fast_ack_r || done_valid;
    assign resp_rdata = load_hit_now
                      ? load_hit_rdata
                      : ((tx_op == LSU_FLD || tx_op == LSU_FLW) ? done_rdata : {32'd0, done_rdata[31:0]});
    assign resp_error = load_hit_now ? 1'b0 : (fast_ack_r ? fast_err_r : done_error);
    assign flushed    = flush_done_r;
    assign clean_done = clean_done_r;

    logic start_sb_drain;
    assign start_sb_drain = (SB_DEPTH == 1)
                          ? ((state == DC_IDLE) && !sb_empty && !snp_port_busy && !rst_seen && !scrub_active)
                          : ((state == DC_IDLE) && !sb_empty && !snp_port_busy && !rst_seen && !scrub_active &&
                             !(req_valid && req_ready && req_is_cache_load) &&
                             !(req_valid && req_ready && (req_is_atomic || req_is_uncached || req_is_fence)));

    // =========================================================================
    // Single-Address Port A (CPU) & Port B (Snoop) Metadata + 64b Data Control
    // =========================================================================
    logic              meta_a_re;
    logic              meta_a_we0;
    logic              meta_a_we1;
    logic [IDX_W-1:0]  meta_a_addr;
    logic [META_W-1:0] meta_a_wdata;

    logic              meta_b_re;
    logic              meta_b_we0;
    logic              meta_b_we1;
    logic [IDX_W-1:0]  meta_b_addr;
    logic [META_W-1:0] meta_b_wdata;

    logic              lru_we;
    logic [IDX_W-1:0]  lru_waddr;
    logic              lru_wval;

    logic               data_rd_en;
    logic [DATA_AW-1:0] data_rd_addr;
    logic               data_we_w0;
    logic               data_we_w1;
    logic [DATA_AW-1:0] data_waddr;
    logic [7:0]         data_wbe;
    logic [63:0]        data_wdata;

    // Port B (Snoop): pure single-address R/W. meta_b_addr and meta_b_re depend
    // only on state FFs (never on Port A tag compare meta_w0/meta_w1).
    logic port_a_may_write_meta;
    assign port_a_may_write_meta = (state == DC_SB_CHK) || (state == DC_ATOM_CHK) || (state == DC_ATOM_WR) ||
                                   (state == DC_WB_CAP && tx_beat == 2'd3) ||
                                   (state == DC_FLUSH_READ && tx_beat == 2'd3) ||
                                   (state == DC_UPGRADE && !coherent.upgrade_wait) ||
                                   (state == DC_REFILL && !fabric.data_wait && tx_beat == 2'd3);

    always_comb begin
        meta_b_re    = 1'b0;
        meta_b_we0   = 1'b0;
        meta_b_we1   = 1'b0;
        meta_b_addr  = (snp_state == SNP_IDLE) ? coherent.snoop_address[OFF_W+IDX_W-1 : OFF_W] : snp_idx_r;
        meta_b_wdata = pack_meta(dc_gen, snp_upd_state, snp_tag_r);

        if (snp_state == SNP_IDLE && !rst_seen && !scrub_active && !port_a_may_write_meta &&
            (coherent.snoop_command == SNOOP_READ || coherent.snoop_command == SNOOP_INVALIDATE)) begin
            meta_b_re = 1'b1;
        end
        else if (snp_updates_state) begin
            meta_b_we0 = !snp_upd_way;
            meta_b_we1 = snp_upd_way;
        end
    end

    // Port A metadata address driven strictly from state FFs + req_addr (no req_valid/hit muxing).
    always_comb begin
        if (scrub_active) begin
            meta_a_addr = scrub_idx;
        end
        else if (state == DC_FLUSH_SCAN || state == DC_FLUSH_READ) begin
            meta_a_addr = flush_set;
        end
        else if (state == DC_IDLE) begin
            if (SB_DEPTH == 1) begin
                meta_a_addr = !sb_empty ? sb[sb_head].beat_addr[IDX_W+1 : 2]
                                        : req_addr[OFF_W+IDX_W-1 : OFF_W];
            end
            else begin
                meta_a_addr = (start_sb_drain || (halt_flush && !flush_done_r && !sb_empty))
                            ? sb[sb_head].beat_addr[IDX_W+1 : 2]
                            : req_addr[OFF_W+IDX_W-1 : OFF_W];
            end
        end
        else if ((SB_DEPTH > 1) && state == DC_LOAD_CHK && !tx_recheck) begin
            meta_a_addr = req_addr[OFF_W+IDX_W-1 : OFF_W];
        end
        else begin
            meta_a_addr = tx_idx;
        end
    end

    // Port A (CPU) metadata + single 64-bit Data BRAM read/write + LRU control.
    always_comb begin
        cache_state_t fl_st0;
        cache_state_t fl_st1;
        logic [63:0]  refill_wdat;

        fl_st0       = (rst_seen || scrub_active) ? INVALID : unpack_state(cpu_rmeta0, dc_gen);
        fl_st1       = (rst_seen || scrub_active) ? INVALID : unpack_state(cpu_rmeta1, dc_gen);
        refill_wdat  = fabric.data_read_data;

        meta_a_re    = 1'b0;
        meta_a_we0   = 1'b0;
        meta_a_we1   = 1'b0;
        meta_a_wdata = '0;

        lru_we       = 1'b0;
        lru_waddr    = tx_idx;
        lru_wval     = 1'b0;

        data_rd_en   = 1'b0;
        data_rd_addr = '0;
        data_we_w0   = 1'b0;
        data_we_w1   = 1'b0;

        // Drive BRAM write address, byte enables, and data strictly from state FFs
        // so tag compare (meta_w0/meta_w1) never enters RAMB36E1 DIADI/WEBWE/ADDR.
        if (state == DC_REFILL) begin
            if (tx_beat == tx_beat_sel && tx_is_sb) begin
                for (int byte_i = 0; byte_i < 8; byte_i++) begin
                    if (tx_be[byte_i]) begin
                        refill_wdat[8*byte_i +: 8] = tx_wdata[8*byte_i +: 8];
                    end
                end
            end
            data_waddr = {tx_idx, tx_beat};
            data_wbe   = 8'hFF;
            data_wdata = refill_wdat;
        end
        else if (state == DC_SB_CHK) begin
            data_waddr = {tx_idx, tx_beat_sel};
            data_wbe   = tx_be;
            data_wdata = tx_wdata;
        end
        else if (state == DC_UPGRADE) begin
            data_waddr = {tx_idx, tx_beat_sel};
            data_wbe   = tx_is_sb ? tx_be    : atom_be;
            data_wdata = tx_is_sb ? tx_wdata : tx_atom_wdata;
        end
        else begin
            data_waddr = {tx_idx, tx_beat_sel};
            data_wbe   = atom_be;
            data_wdata = tx_atom_wdata;
        end

        // 1. Metadata & Data Write enables
        if (scrub_active) begin
            meta_a_we0   = 1'b1;
            meta_a_we1   = 1'b1;
            meta_a_wdata = '0;
        end
        else if (state == DC_SB_CHK && !tx_recheck && tx_hit && !tx_snp_clash &&
                 (tx_hit_state == EXCLUSIVE || tx_hit_state == MODIFIED)) begin
            meta_a_we0   = !tx_hit_way;
            meta_a_we1   = tx_hit_way;
            meta_a_wdata = pack_meta(dc_gen, MODIFIED, tx_tag);
            lru_we       = 1'b1;
            lru_waddr    = tx_idx;
            lru_wval     = ~tx_hit_way;
            data_we_w0   = !tx_hit_way;
            data_we_w1   = tx_hit_way;
        end
        else if (state == DC_UPGRADE && !coherent.upgrade_wait &&
                 !(snp_updates_state && snp_upd_idx == tx_idx && snp_upd_way == tx_way && snp_upd_state == INVALID)) begin
            meta_a_we0   = !tx_way;
            meta_a_we1   = tx_way;
            meta_a_wdata = pack_meta(dc_gen, MODIFIED, tx_tag);
            data_we_w0   = !tx_way;
            data_we_w1   = tx_way;
        end
        else if (state == DC_ATOM_WR &&
                 !(snp_updates_state && snp_upd_idx == tx_idx && snp_upd_way == tx_way)) begin
            meta_a_we0   = !tx_way;
            meta_a_we1   = tx_way;
            meta_a_wdata = pack_meta(dc_gen, MODIFIED, tx_tag);
            lru_we       = 1'b1;
            lru_waddr    = tx_idx;
            lru_wval     = ~tx_way;
            data_we_w0   = !tx_way;
            data_we_w1   = tx_way;
        end
        else if (refill_beat_ok) begin
            // Write each 64-bit refill beat directly into the victim way; install metadata on beat 3.
            data_we_w0 = !tx_way;
            data_we_w1 = tx_way;

            if (refill_finishing) begin
                meta_a_we0   = !tx_way;
                meta_a_we1   = tx_way;
                meta_a_wdata = pack_meta(dc_gen, refill_new_state, tx_tag);
                lru_we       = 1'b1;
                lru_waddr    = tx_idx;
                lru_wval     = ~tx_way;
            end
        end
        else if (state == DC_WB_CAP && (tx_beat == 2'd3) && !tx_wb_snooped &&
                 !(snp_updates_state && snp_upd_idx == tx_idx && snp_upd_way == tx_way)) begin
            // Invalidate victim slot once all 4 beats are captured into tx_line.
            meta_a_we0   = !tx_way;
            meta_a_we1   = tx_way;
            meta_a_wdata = '0;
        end
        else if (state == DC_FLUSH_READ && (tx_beat == 2'd3) && !tx_wb_snooped &&
                 !(snp_updates_state && snp_upd_idx == flush_set && snp_upd_way == flush_way)) begin
            // Invalidate cleaned line once all 4 beats are captured into tx_line.
            meta_a_we0   = !flush_way;
            meta_a_we1   = flush_way;
            meta_a_wdata = '0;
        end
        // 2. Metadata Port A Read cases (when no Port A write occurs)
        else begin
            if (load_hit_now && tx_hit && !tx_snp_clash) begin
                lru_we    = 1'b1;
                lru_waddr = tx_idx;
                lru_wval  = ~tx_hit_way;
            end
            else if (state == DC_ATOM_CHK && !tx_recheck && tx_op == LSU_LR_W && tx_hit && !tx_snp_clash) begin
                lru_we    = 1'b1;
                lru_waddr = tx_idx;
                lru_wval  = ~tx_hit_way;
            end

            if ((SB_DEPTH == 1 ? (state == DC_IDLE) : (state == DC_IDLE || load_hit_now)) &&
                req_valid && req_ready && is_load_op(req_op)) begin
                meta_a_re = 1'b1;
            end
            else if (start_sb_drain) begin
                meta_a_re = 1'b1;
            end
            else if (state == DC_IDLE && halt_flush && !flush_done_r && !sb_empty && !snp_port_busy) begin
                meta_a_re = 1'b1;
            end
            else if (state == DC_IDLE && req_valid && req_ready && req_is_atomic && req_op == LSU_LR_W) begin
                meta_a_re = 1'b1;
            end
            else if (state == DC_LOCK_WAIT && !coherent.lock_wait && !snp_port_busy) begin
                meta_a_re = 1'b1;
            end
            else if (state == DC_FLUSH_SCAN && !snp_port_busy &&
                     dirty_grp[flush_set[IDX_W-1:GRP_SH]]) begin
                meta_a_re = 1'b1;
            end
            else if ((state == DC_LOAD_CHK || state == DC_SB_CHK || state == DC_ATOM_CHK) &&
                     tx_recheck && !snp_port_busy) begin
                meta_a_re = 1'b1;
            end
        end

        // Single 64-bit Data BRAM read address mux driven strictly from state FFs
        // (never gated by metadata BRAM tag/state comparisons fl_st0/fl_st1).
        if (snp_uses_data_port) begin
            data_rd_addr = {snp_idx_r, snp_data_beat};
        end
        else if (state == DC_IDLE) begin
            data_rd_addr = {req_addr[OFF_W+IDX_W-1 : OFF_W], req_addr[4:3]};
        end
        else if (state == DC_WB_READ) begin
            data_rd_addr = {tx_idx, tx_beat};
        end
        else if (state == DC_FLUSH_CHK) begin
            data_rd_addr = {flush_set, 2'd0};
        end
        else if (state == DC_FLUSH_READ) begin
            data_rd_addr = {flush_set, tx_beat + 2'd1};
        end
        else begin
            data_rd_addr = {tx_idx, tx_beat_sel};
        end

        if (snp_uses_data_port) begin
            data_rd_en = 1'b1;
        end
        else if ((SB_DEPTH == 1 ? (state == DC_IDLE) : (state == DC_IDLE || load_hit_now)) &&
                 req_valid && req_ready && is_load_op(req_op)) begin
            data_rd_en = 1'b1;
        end
        else if (state == DC_WB_READ) begin
            data_rd_en = 1'b1;
        end
        else if (state == DC_FLUSH_CHK) begin
            data_rd_en = 1'b1;
        end
        else if (state == DC_FLUSH_READ && tx_beat != 2'd3) begin
            data_rd_en = 1'b1;
        end
        else if (state == DC_LOCK_WAIT && !coherent.lock_wait && !snp_port_busy) begin
            data_rd_en = 1'b1;
        end
        else if (state == DC_IDLE && req_valid && req_ready && req_is_atomic && req_op == LSU_LR_W) begin
            data_rd_en = 1'b1;
        end
        else if ((state == DC_LOAD_CHK || state == DC_ATOM_CHK) && tx_recheck && !snp_port_busy) begin
            data_rd_en = 1'b1;
        end
    end

    // =========================================================================
    // True Dual-Port Metadata BRAM + LUTRAM LRU + 64b Data BRAM Processes
    // =========================================================================
    always @(posedge clk) begin
        if (meta_a_we0) meta_w0[meta_a_addr] <= meta_a_wdata;
        if (meta_a_re) begin
            cpu_rmeta0 <= meta_w0[meta_a_addr];
        end
    end

    always @(posedge clk) begin
        if (meta_b_we0) meta_w0[meta_b_addr] <= meta_b_wdata;
        if (meta_b_re) begin
            snp_rmeta0 <= meta_w0[meta_b_addr];
        end
    end

    always_ff @(posedge clk) begin
        if (data_rd_en) begin
            cpu_rd_w0 <= data_w0[data_rd_addr];
        end

        if (data_we_w0) begin
            for (int byte_i = 0; byte_i < 8; byte_i++) begin
                if (data_wbe[byte_i]) begin
                    data_w0[data_waddr][8*byte_i +: 8] <= data_wdata[8*byte_i +: 8];
                end
            end
        end
    end

    if (WAYS >= 2) begin : gen_way1
        (* ram_style = "block" *)       logic [META_W-1:0] meta_w1 [0:NUM_SETS-1];
        (* ram_style = "distributed" *) logic              lru_ram [0:NUM_SETS-1];
        (* ram_style = "block" *)       logic [63:0]       data_w1 [0:NUM_BEATS-1];

`ifndef SYNTHESIS
        initial begin
            for (int i = 0; i < NUM_SETS; i++) begin
                meta_w1[i] = '0;
                lru_ram[i] = 1'b0;
            end
        end
`endif

        always @(posedge clk) begin
            if (meta_a_we1) meta_w1[meta_a_addr] <= meta_a_wdata;
            if (meta_a_re) begin
                cpu_rmeta1 <= meta_w1[meta_a_addr];
            end
        end

        always @(posedge clk) begin
            if (meta_b_we1) meta_w1[meta_b_addr] <= meta_b_wdata;
            if (meta_b_re) begin
                snp_rmeta1 <= meta_w1[meta_b_addr];
            end
        end

        always_ff @(posedge clk) begin
            if (lru_we) begin
                lru_ram[lru_waddr] <= lru_wval;
            end
            if (meta_a_re) begin
                cpu_rlru <= lru_ram[meta_a_addr];
            end
        end

        always_ff @(posedge clk) begin
            if (data_rd_en) begin
                cpu_rd_w1 <= data_w1[data_rd_addr];
            end

            if (data_we_w1) begin
                for (int byte_i = 0; byte_i < 8; byte_i++) begin
                    if (data_wbe[byte_i]) begin
                        data_w1[data_waddr][8*byte_i +: 8] <= data_wdata[8*byte_i +: 8];
                    end
                end
            end
        end
    end
    else begin : gen_no_way1
        assign cpu_rmeta1 = '0;
        assign snp_rmeta1 = '0;
        assign cpu_rlru   = 1'b0;
        assign cpu_rd_w1  = 64'd0;
    end

    // =========================================================================
    // Fabric & Coherence Outputs
    // =========================================================================
    always_comb begin
        fabric.data_read            = 1'b0;
        fabric.data_write           = 1'b0;
        fabric.data_address         = '0;
        fabric.data_write_data      = 64'd0;
        fabric.data_mask            = 8'hFF;
        coherent.request            = COHERENT_NONE;
        coherent.wide_data_wdata    = '0;
        coherent.lock               = tx_locked;
        coherent.lock_address       = tx_lock_addr;
        coherent.snoop_response     = (snp_state == SNP_ANSWER) ? snp_resp_r : SNOOP_PENDING;
        coherent.snoop_line         = snp_line_r;

        case (state)
            DC_WB_BUS, DC_FLUSH_BUS: begin
                fabric.data_write      = 1'b1;
                fabric.data_address    = {tx_wb_addr[31:5], tx_beat, 3'b000};
                fabric.data_write_data = tx_line[tx_beat];
                fabric.data_mask       = 8'hFF;
                coherent.request       = COHERENT_WRITEBACK;
            end

            DC_REFILL: begin
                fabric.data_read    = 1'b1;
                fabric.data_address = {tx_addr[31:5], tx_beat, 3'b000};
                fabric.data_mask    = 8'hFF;
                coherent.request    = tx_need_excl ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
            end

            DC_UPGRADE: begin
                fabric.data_address = {tx_addr[31:5], 5'b00000};
                coherent.request    = COHERENT_UPGRADE;
            end

            DC_UNCACHED: begin
                fabric.data_read       = is_load_op(tx_op);
                fabric.data_write      = is_store_op(tx_op);
                fabric.data_address    = {tx_addr[31:3], 3'b000};
                fabric.data_write_data = tx_wdata;
                fabric.data_mask       = tx_be;
                coherent.request       = COHERENT_NONE;
            end

            default: begin
            end
        endcase
    end

    // =========================================================================
    // Sequential State Machines
    // =========================================================================
    logic sb_push;
    logic sb_pop;
    assign sb_push = req_valid && req_ready && req_is_cache_store;

    always_comb begin
        sb_pop = 1'b0;
        if (state == DC_SB_CHK && !tx_recheck && tx_hit && !tx_snp_clash &&
            (tx_hit_state == EXCLUSIVE || tx_hit_state == MODIFIED)) begin
            sb_pop = 1'b1;
        end
        else if (state == DC_UPGRADE && !coherent.upgrade_wait && tx_is_sb &&
                 !(snp_updates_state && snp_upd_idx == tx_idx && snp_upd_way == tx_way && snp_upd_state == INVALID)) begin
            sb_pop = 1'b1;
        end
        else if (refill_finishing && tx_is_sb) begin
            sb_pop = 1'b1;
        end
        else if (state == DC_REFILL && !fabric.data_wait && fabric.data_error && tx_is_sb) begin
            sb_pop = 1'b1;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state         <= DC_IDLE;
            snp_state     <= SNP_IDLE;
            tx_is_sb      <= 1'b0;
            tx_op         <= LSU_LW;
            tx_need_excl  <= 1'b0;
            tx_way          <= 1'b0;
            tx_atom_upgrade <= 1'b0;
            tx_wb_snooped   <= 1'b0;
            tx_recheck    <= 1'b0;
            tx_beat       <= 2'd0;
            tx_locked     <= 1'b0;
            done_valid    <= 1'b0;
            done_error    <= 1'b0;
            fast_ack_r    <= 1'b0;
            fast_err_r    <= 1'b0;
            flush_set     <= '0;
            flush_way     <= 1'b0;
            flush_done_r  <= 1'b0;
            flush_is_halt <= 1'b0;
            clean_done_r  <= 1'b0;
            dirty_grp     <= '0;
            wb_error      <= 1'b0;
            res_valid     <= 1'b0;
            res_line      <= '0;
            sb_head       <= '0;
            sb_tail       <= '0;
            sb_count      <= '0;
            snp_cmd_r     <= SNOOP_NONE;
            snp_hit_way   <= 1'b0;
            snp_beat      <= 2'd0;
            snp_resp_r    <= SNOOP_PENDING;
            for (int i = 0; i < SB_DEPTH; i++) sb[i].valid <= 1'b0;
        end
        else begin
            done_valid   <= 1'b0;
            fast_ack_r   <= 1'b0;
            fast_err_r   <= 1'b0;
            clean_done_r <= 1'b0;
            wb_error     <= 1'b0;

            if (scrub_active) begin
                dirty_grp <= '0;
            end
            else if ((meta_a_we0 || meta_a_we1) &&
                     (cache_state_t'(meta_a_wdata[TAG_W+1 : TAG_W]) == MODIFIED)) begin
                dirty_grp[meta_a_addr[IDX_W-1:GRP_SH]] <= 1'b1;
            end

            if (clear_res) begin
                res_valid <= 1'b0;
            end

            // Store Buffer FIFO push/pop.
            if (sb_push) begin
                sb[sb_tail].valid     <= 1'b1;
                sb[sb_tail].beat_addr <= req_addr[31:3];
                sb[sb_tail].be        <= op_be(req_op, req_addr[2:0]);
                sb[sb_tail].data      <= req_aligned_wdata;
                if (SB_DEPTH > 1) begin
                    sb_tail <= sb_tail + SB_W'(1);
                end
            end
            if (sb_pop) begin
                sb[sb_head].valid <= 1'b0;
                if (SB_DEPTH > 1) begin
                    sb_head <= sb_head + SB_W'(1);
                end
            end
            sb_count <= sb_count + (SB_W+1)'(sb_push) - (SB_W+1)'(sb_pop);

            // Track if a snoop took our pending victim/flush line during 4-beat capture.
            if ((state == DC_WB_READ || state == DC_WB_CAP) && snp_updates_state &&
                snp_upd_idx == tx_idx && snp_upd_way == tx_way) begin
                tx_wb_snooped <= 1'b1;
            end
            if (state == DC_FLUSH_READ && snp_updates_state &&
                snp_upd_idx == flush_set && snp_upd_way == flush_way) begin
                tx_wb_snooped <= 1'b1;
            end

            // -----------------------------------------------------------------
            // Independent Snoop FSM (reads 4 sequential 64-bit beats on hit)
            // -----------------------------------------------------------------
            if (coherent.snoop_command == SNOOP_WRITE_FAILED) begin
                wb_error <= 1'b1;
            end

            case (snp_state)
                SNP_IDLE: begin
                    if (meta_b_re) begin
                        snp_cmd_r  <= coherent.snoop_command;
                        snp_addr_r <= coherent.snoop_address;
                        snp_idx_r  <= coherent.snoop_address[OFF_W+IDX_W-1 : OFF_W];
                        snp_tag_r  <= coherent.snoop_address[31 : OFF_W+IDX_W];
                        snp_state  <= SNP_TAG;
                    end
                end

                SNP_TAG: begin
                    if (snp_cmd_r == SNOOP_INVALIDATE && res_valid &&
                        res_line == snp_addr_r[31:5]) begin
                        res_valid <= 1'b0;
                    end

                    if (snp_wb_hit) begin
                        snp_resp_r    <= SNOOP_DIRTY;
                        snp_line_r[0] <= tx_line[0];
                        snp_line_r[1] <= tx_line[1];
                        snp_line_r[2] <= tx_line[2];
                        snp_line_r[3] <= tx_line[3];
                        snp_state     <= SNP_ANSWER;
                    end
                    else if (snp_h0 || snp_h1) begin
                        cache_state_t hit_st;
                        hit_st      = snp_h1 ? snp_st1 : snp_st0;
                        snp_hit_way <= snp_h1 ? 1'b1 : 1'b0;
                        snp_beat    <= 2'd0;
                        snp_resp_r  <= (hit_st == MODIFIED) ? SNOOP_DIRTY : SNOOP_CLEAN;
                        snp_state   <= SNP_DATA;
                    end
                    else begin
                        snp_resp_r <= SNOOP_MISS;
                        snp_state  <= SNP_ANSWER;
                    end
                end

                SNP_DATA: begin
                    snp_line_r[snp_beat] <= snp_hit_way ? cpu_rd_w1 : cpu_rd_w0;
                    if (snp_beat == 2'd3) begin
                        snp_state <= SNP_ANSWER;
                    end
                    else begin
                        snp_beat <= snp_beat + 2'd1;
                    end
                end

                SNP_ANSWER: begin
                    if (coherent.snoop_command == SNOOP_NONE) begin
                        snp_state <= SNP_IDLE;
                    end
                end
            endcase

            // -----------------------------------------------------------------
            // Main Cache FSM
            // -----------------------------------------------------------------
            case (state)
                DC_IDLE: begin
                    if (rst_seen || scrub_active) begin
                        state <= DC_IDLE;
                    end
                    else if (halt_flush && !flush_done_r) begin
                        if (!sb_empty && !snp_port_busy) begin
                            tx_is_sb     <= 1'b1;
                            tx_addr      <= {sb[sb_head].beat_addr, 3'b000};
                            tx_be        <= sb[sb_head].be;
                            tx_wdata     <= sb[sb_head].data;
                            tx_need_excl <= 1'b1;
                            state        <= DC_SB_CHK;
                        end
                        else if (sb_empty) begin
                            if (dirty_grp == '0) begin
                                flush_done_r <= 1'b1;
                                state        <= DC_IDLE;
                            end
                            else begin
                                flush_is_halt <= 1'b1;
                                flush_set     <= '0;
                                flush_way     <= 1'b0;
                                state         <= DC_FLUSH_SCAN;
                            end
                        end
                    end
                    else if (clean_req && !clean_done_r && sb_empty) begin
                        if (dirty_grp == '0) begin
                            clean_done_r <= 1'b1;
                            state        <= DC_IDLE;
                        end
                        else begin
                            flush_is_halt <= 1'b0;
                            flush_set     <= '0;
                            flush_way     <= 1'b0;
                            state         <= DC_FLUSH_SCAN;
                        end
                    end
                    else if (req_valid && req_ready) begin
                        if (req_is_cache_store) begin
                            fast_ack_r <= 1'b1;
                            fast_err_r <= 1'b0;
                        end
                        else if (req_is_cache_load) begin
                            tx_is_sb     <= 1'b0;
                            tx_op        <= req_op;
                            tx_addr      <= req_addr;
                            tx_be        <= op_be(req_op, req_addr[2:0]);
                            tx_need_excl <= 1'b0;
                            state        <= DC_LOAD_CHK;
                        end
                        else if (req_is_fence) begin
                            fast_ack_r <= 1'b1;
                            fast_err_r <= 1'b0;
                        end
                        else if (req_is_atomic) begin
                            if (!is_cacheable_ram(req_addr)) begin
                                fast_ack_r <= 1'b1;
                                fast_err_r <= 1'b1;
                                if (req_op == LSU_SC_W) res_valid <= 1'b0;
                            end
                            else if (req_op == LSU_SC_W && (!res_valid || res_line != req_addr[31:5])) begin
                                res_valid  <= 1'b0;
                                done_valid <= 1'b1;
                                done_rdata <= 64'd1;
                                done_error <= 1'b0;
                            end
                            else begin
                                tx_is_sb     <= 1'b0;
                                tx_op        <= req_op;
                                tx_addr      <= req_addr;
                                tx_wdata     <= req_wdata;
                                tx_be        <= op_be(req_op, req_addr[2:0]);
                                tx_need_excl <= (req_op != LSU_LR_W);
                                if (req_op == LSU_LR_W) begin
                                    state <= DC_ATOM_CHK;
                                end
                                else begin
                                    tx_locked    <= 1'b1;
                                    tx_lock_addr <= {req_addr[31:5], 5'b00000};
                                    state        <= DC_LOCK_WAIT;
                                end
                            end
                        end
                        else begin
                            tx_is_sb <= 1'b0;
                            tx_op    <= req_op;
                            tx_addr  <= req_addr;
                            tx_wdata <= req_aligned_wdata;
                            tx_be    <= op_be(req_op, req_addr[2:0]);
                            state    <= DC_UNCACHED;
                        end
                    end
                    else if (start_sb_drain) begin
                        tx_is_sb     <= 1'b1;
                        tx_addr      <= {sb[sb_head].beat_addr, 3'b000};
                        tx_be        <= sb[sb_head].be;
                        tx_wdata     <= sb[sb_head].data;
                        tx_need_excl <= 1'b1;
                        state        <= DC_SB_CHK;
                    end
                end

                DC_LOAD_CHK: begin
                    if (tx_snp_clash) begin
                        tx_recheck <= 1'b1;
                        state      <= DC_LOAD_CHK;
                    end
                    else if (tx_recheck) begin
                        if (!snp_port_busy) begin
                            tx_recheck <= 1'b0;
                        end
                        state <= DC_LOAD_CHK;
                    end
                    else if (load_hit_now) begin
                        if (req_valid && req_ready && req_is_cache_load) begin
                            tx_is_sb     <= 1'b0;
                            tx_op        <= req_op;
                            tx_addr      <= req_addr;
                            tx_be        <= op_be(req_op, req_addr[2:0]);
                            tx_need_excl <= 1'b0;
                            state        <= DC_LOAD_CHK;
                        end
                        else if (req_valid && req_ready && req_is_cache_store) begin
                            fast_ack_r <= 1'b1;
                            fast_err_r <= 1'b0;
                            state      <= DC_IDLE;
                        end
                        else begin
                            state <= DC_IDLE;
                        end
                    end
                    else begin
                        logic vic;
                        cache_state_t vst;
                        vic           = (WAYS < 2) ? 1'b0 : ((tx_st0 == INVALID) ? 1'b0 : ((tx_st1 == INVALID) ? 1'b1 : cpu_rlru));
                        vst           = vic ? tx_st1 : tx_st0;
                        tx_way        <= vic;
                        tx_wb_addr    <= {vic ? tx_t1 : tx_t0, tx_idx, 5'b00000};
                        tx_wb_snooped <= 1'b0;
                        tx_beat       <= 2'd0;
                        state         <= (vst == MODIFIED) ? DC_WB_READ : DC_REFILL;
                    end
                end

                DC_SB_CHK: begin
                    if (tx_snp_clash) begin
                        tx_recheck <= 1'b1;
                        state      <= DC_SB_CHK;
                    end
                    else if (tx_recheck) begin
                        if (!snp_port_busy) begin
                            tx_recheck <= 1'b0;
                        end
                        state <= DC_SB_CHK;
                    end
                    else if (tx_hit) begin
                        tx_way <= tx_hit_way;
                        if (tx_hit_state == EXCLUSIVE || tx_hit_state == MODIFIED) begin
                            state <= DC_IDLE;
                        end
                        else begin
                            state <= DC_UPGRADE;
                        end
                    end
                    else begin
                        logic vic;
                        cache_state_t vst;
                        vic           = (WAYS < 2) ? 1'b0 : ((tx_st0 == INVALID) ? 1'b0 : ((tx_st1 == INVALID) ? 1'b1 : cpu_rlru));
                        vst           = vic ? tx_st1 : tx_st0;
                        tx_way        <= vic;
                        tx_wb_addr    <= {vic ? tx_t1 : tx_t0, tx_idx, 5'b00000};
                        tx_wb_snooped <= 1'b0;
                        tx_beat       <= 2'd0;
                        state         <= (vst == MODIFIED) ? DC_WB_READ : DC_REFILL;
                    end
                end

                DC_LOCK_WAIT: begin
                    if (!coherent.lock_wait && !snp_port_busy) begin
                        if (tx_op == LSU_SC_W && (!res_valid || res_line != tx_addr[31:5])) begin
                            tx_locked  <= 1'b0;
                            res_valid  <= 1'b0;
                            done_valid <= 1'b1;
                            done_rdata <= 64'd1;
                            done_error <= 1'b0;
                            state      <= DC_IDLE;
                        end
                        else begin
                            state <= DC_ATOM_CHK;
                        end
                    end
                end

                DC_ATOM_CHK: begin
                    // done_rdata is consumed only when done_valid pulses; decouple
                    // its D/CE from tx_snp_clash and tx_hit tag compares.
                    if (tx_op == LSU_SC_W) begin
                        done_rdata[31:0] <= 32'd1;
                    end
                    else if (tx_op == LSU_LR_W) begin
                        done_rdata[31:0] <= tx_addr[2] ? (tx_hit_way ? cpu_rd_w1[63:32] : cpu_rd_w0[63:32])
                                                       : (tx_hit_way ? cpu_rd_w1[31:0]  : cpu_rd_w0[31:0]);
                    end

                    if (tx_snp_clash) begin
                        tx_recheck <= 1'b1;
                        state      <= DC_ATOM_CHK;
                    end
                    else if (tx_recheck) begin
                        if (!snp_port_busy) begin
                            tx_recheck <= 1'b0;
                        end
                        state <= DC_ATOM_CHK;
                    end
                    else if (tx_op == LSU_SC_W && (!res_valid || res_line != tx_addr[31:5])) begin
                        tx_locked  <= 1'b0;
                        res_valid  <= 1'b0;
                        done_valid <= 1'b1;
                        done_error <= 1'b0;
                        state      <= DC_IDLE;
                    end
                    else if (tx_op == LSU_LR_W) begin
                        if (tx_hit) begin
                            res_valid  <= 1'b1;
                            res_line   <= tx_addr[31:5];
                            done_valid <= 1'b1;
                            done_error <= 1'b0;
                            state      <= DC_IDLE;
                        end
                        else begin
                            logic vic;
                            cache_state_t vst;
                            vic           = (WAYS < 2) ? 1'b0 : ((tx_st0 == INVALID) ? 1'b0 : ((tx_st1 == INVALID) ? 1'b1 : cpu_rlru));
                            vst           = vic ? tx_st1 : tx_st0;
                            tx_way        <= vic;
                            tx_wb_addr    <= {vic ? tx_t1 : tx_t0, tx_idx, 5'b00000};
                            tx_wb_snooped <= 1'b0;
                            tx_beat       <= 2'd0;
                            state         <= (vst == MODIFIED) ? DC_WB_READ : DC_REFILL;
                        end
                    end
                    else begin
                        if (tx_hit) begin
                            tx_way          <= tx_hit_way;
                            tx_saved_beat   <= tx_hit_way ? cpu_rd_w1 : cpu_rd_w0;
                            tx_atom_upgrade <= (tx_hit_state != EXCLUSIVE && tx_hit_state != MODIFIED);
                            state           <= DC_ATOM_PREP;
                        end
                        else begin
                            logic vic;
                            cache_state_t vst;
                            vic           = (WAYS < 2) ? 1'b0 : ((tx_st0 == INVALID) ? 1'b0 : ((tx_st1 == INVALID) ? 1'b1 : cpu_rlru));
                            vst           = vic ? tx_st1 : tx_st0;
                            tx_way        <= vic;
                            tx_wb_addr    <= {vic ? tx_t1 : tx_t0, tx_idx, 5'b00000};
                            tx_wb_snooped <= 1'b0;
                            tx_beat       <= 2'd0;
                            state         <= (vst == MODIFIED) ? DC_WB_READ : DC_REFILL;
                        end
                    end
                end

                DC_ATOM_PREP: begin
                    tx_atom_wdata <= atom_new_beat;
                    tx_atom_old   <= atom_old_word;
                    if (snp_updates_state && snp_upd_idx == tx_idx && snp_upd_way == tx_way) begin
                        if (snp_upd_state == INVALID) begin
                            if (tx_op == LSU_SC_W) begin
                                tx_locked        <= 1'b0;
                                res_valid        <= 1'b0;
                                done_valid       <= 1'b1;
                                done_rdata[31:0] <= 32'd1;
                                done_error       <= 1'b0;
                                state            <= DC_IDLE;
                            end
                            else begin
                                tx_beat <= 2'd0;
                                state   <= DC_REFILL;
                            end
                        end
                        else begin
                            state <= DC_UPGRADE;
                        end
                    end
                    else begin
                        state <= tx_atom_upgrade ? DC_UPGRADE : DC_ATOM_WR;
                    end
                end

                DC_ATOM_WR: begin
                    if (snp_updates_state && snp_upd_idx == tx_idx && snp_upd_way == tx_way) begin
                        if (snp_upd_state == INVALID) begin
                            if (tx_op == LSU_SC_W) begin
                                tx_locked        <= 1'b0;
                                res_valid        <= 1'b0;
                                done_valid       <= 1'b1;
                                done_rdata[31:0] <= 32'd1;
                                done_error       <= 1'b0;
                                state            <= DC_IDLE;
                            end
                            else begin
                                tx_beat <= 2'd0;
                                state   <= DC_REFILL;
                            end
                        end
                        else begin
                            state <= DC_UPGRADE;
                        end
                    end
                    else begin
                        tx_locked        <= 1'b0;
                        if (tx_op == LSU_SC_W) res_valid <= 1'b0;
                        done_valid       <= 1'b1;
                        done_rdata[31:0] <= (tx_op == LSU_SC_W) ? 32'd0 : tx_atom_old;
                        done_error       <= 1'b0;
                        state            <= DC_IDLE;
                    end
                end

                // Read 4 sequential beats of victim line into tx_line[0..3].
                DC_WB_READ: begin
                    if (tx_wb_snooped) begin
                        tx_beat <= 2'd0;
                        state   <= DC_REFILL;
                    end
                    else if (!snp_uses_data_port) begin
                        state <= DC_WB_CAP;
                    end
                end

                DC_WB_CAP: begin
                    if (tx_wb_snooped ||
                        (snp_updates_state && snp_upd_idx == tx_idx && snp_upd_way == tx_way)) begin
                        tx_beat <= 2'd0;
                        state   <= DC_REFILL;
                    end
                    else begin
                        tx_line[tx_beat] <= tx_way ? cpu_rd_w1 : cpu_rd_w0;
                        if (tx_beat == 2'd3) begin
                            tx_beat <= 2'd0;
                            state   <= DC_WB_BUS;
                        end
                        else begin
                            tx_beat <= tx_beat + 2'd1;
                            state   <= DC_WB_READ;
                        end
                    end
                end

                DC_WB_BUS: begin
                    if (snp_state == SNP_TAG && snp_wb_hit) begin
                        tx_beat <= 2'd0;
                        state   <= DC_REFILL;
                    end
                    else if (!fabric.data_wait) begin
                        if (fabric.data_error) begin
                            wb_error <= 1'b1;
                            tx_beat  <= 2'd0;
                            state    <= DC_REFILL;
                        end
                        else if (tx_beat == 2'd3) begin
                            tx_beat <= 2'd0;
                            state   <= DC_REFILL;
                        end
                        else begin
                            tx_beat <= tx_beat + 2'd1;
                        end
                    end
                end

                DC_REFILL: begin
                    if (!fabric.data_wait) begin
                        if (fabric.data_error) begin
                            tx_locked <= 1'b0;
                            if (tx_is_sb) begin
                                wb_error <= 1'b1;
                                state    <= DC_IDLE;
                            end
                            else begin
                                if (tx_op == LSU_SC_W) res_valid <= 1'b0;
                                done_valid <= 1'b1;
                                done_rdata <= 64'd0;
                                done_error <= 1'b1;
                                state      <= DC_IDLE;
                            end
                        end
                        else begin
                            if (tx_beat == tx_beat_sel) begin
                                tx_saved_beat <= fabric.data_read_data;
                            end
                            if (tx_beat == 2'd3) begin
                                if (tx_is_sb) begin
                                    state <= DC_IDLE;
                                end
                                else if (tx_op == LSU_LR_W) begin
                                    res_valid  <= 1'b1;
                                    res_line   <= tx_addr[31:5];
                                    done_valid <= 1'b1;
                                    done_rdata <= load_extracted_data;
                                    done_error <= 1'b0;
                                    state      <= DC_IDLE;
                                end
                                else if (tx_op == LSU_SC_W) begin
                                    if (res_valid && (res_line == tx_addr[31:5])) begin
                                        tx_atom_upgrade <= 1'b0;
                                        state           <= DC_ATOM_PREP;
                                    end
                                    else begin
                                        tx_locked        <= 1'b0;
                                        res_valid        <= 1'b0;
                                        done_valid       <= 1'b1;
                                        done_rdata[31:0] <= 32'd1;
                                        done_error       <= 1'b0;
                                        state            <= DC_IDLE;
                                    end
                                end
                                else if (is_amo_op(tx_op)) begin
                                    tx_atom_upgrade <= 1'b0;
                                    state           <= DC_ATOM_PREP;
                                end
                                else begin
                                    done_valid <= 1'b1;
                                    done_rdata <= load_extracted_data;
                                    done_error <= 1'b0;
                                    state      <= DC_IDLE;
                                end
                            end
                            else begin
                                tx_beat <= tx_beat + 2'd1;
                            end
                        end
                    end
                end

                DC_UPGRADE: begin
                    if (snp_updates_state && snp_upd_idx == tx_idx && snp_upd_way == tx_way &&
                        snp_upd_state == INVALID) begin
                        tx_beat <= 2'd0;
                        state   <= DC_REFILL;
                    end
                    else if (!coherent.upgrade_wait) begin
                        if (tx_is_sb) begin
                            state <= DC_IDLE;
                        end
                        else begin
                            tx_locked        <= 1'b0;
                            if (tx_op == LSU_SC_W) res_valid <= 1'b0;
                            done_valid       <= 1'b1;
                            done_rdata[31:0] <= (tx_op == LSU_SC_W) ? 32'd0 : tx_atom_old;
                            done_error       <= 1'b0;
                            state            <= DC_IDLE;
                        end
                    end
                end

                DC_UNCACHED: begin
                    if (!fabric.data_wait) begin
                        done_valid <= 1'b1;
                        done_rdata <= is_load_op(tx_op) ? load_extracted_data : 64'd0;
                        done_error <= fabric.data_error;
                        state      <= DC_IDLE;
                    end
                end

                DC_FLUSH_SCAN: begin
                    if (!dirty_grp[flush_set[IDX_W-1:GRP_SH]]) begin
                        if (flush_set[IDX_W-1:GRP_SH] == {GRP_BITS{1'b1}}) begin
                            if (flush_is_halt) flush_done_r <= 1'b1;
                            else               clean_done_r <= 1'b1;
                            state <= DC_IDLE;
                        end
                        else begin
                            flush_way <= 1'b0;
                            flush_set <= (flush_set + IDX_W'(GRP_STEP)) & ~IDX_W'(GRP_STEP - 1);
                            state     <= DC_FLUSH_SCAN;
                        end
                    end
                    else if (!snp_port_busy) begin
                        state <= DC_FLUSH_CHK;
                    end
                end

                DC_FLUSH_CHK: begin
                    cache_state_t fst;
                    fst = flush_way ? unpack_state(cpu_rmeta1, dc_gen) : unpack_state(cpu_rmeta0, dc_gen);
                    if (snp_updates_state && snp_upd_idx == flush_set) begin
                        state <= DC_FLUSH_SCAN;
                    end
                    else if (fst == MODIFIED) begin
                        if (!snp_uses_data_port) begin
                            tx_wb_addr    <= {flush_way ? unpack_tag(cpu_rmeta1) : unpack_tag(cpu_rmeta0), flush_set, 5'b00000};
                            tx_wb_snooped <= 1'b0;
                            tx_beat       <= 2'd0;
                            state         <= DC_FLUSH_READ;
                        end
                    end
                    else if (WAYS >= 2 && flush_way == 1'b0) begin
                        flush_way <= 1'b1;
                        state     <= DC_FLUSH_CHK;
                    end
                    else begin
                        if ((flush_set & IDX_W'(GRP_STEP - 1)) == IDX_W'(GRP_STEP - 1)) begin
                            dirty_grp[flush_set[IDX_W-1:GRP_SH]] <= 1'b0;
                        end
                        if (flush_set == IDX_W'(NUM_SETS - 1)) begin
                            if (flush_is_halt) flush_done_r <= 1'b1;
                            else               clean_done_r <= 1'b1;
                            state <= DC_IDLE;
                        end
                        else begin
                            flush_way <= 1'b0;
                            flush_set <= flush_set + IDX_W'(1);
                            state     <= DC_FLUSH_SCAN;
                        end
                    end
                end

                DC_FLUSH_READ: begin
                    if (tx_wb_snooped ||
                        (snp_updates_state && snp_upd_idx == flush_set && snp_upd_way == flush_way)) begin
                        state <= DC_FLUSH_SCAN;
                    end
                    else if (snp_uses_data_port && (tx_beat != 2'd3)) begin
                        // Snoop stole data BRAM read port for the next beat: restart cleanly.
                        state <= DC_FLUSH_SCAN;
                    end
                    else begin
                        tx_line[tx_beat] <= flush_way ? cpu_rd_w1 : cpu_rd_w0;
                        if (tx_beat == 2'd3) begin
                            tx_beat <= 2'd0;
                            state   <= DC_FLUSH_BUS;
                        end
                        else begin
                            tx_beat <= tx_beat + 2'd1;
                        end
                    end
                end

                DC_FLUSH_BUS: begin
                    if (snp_state == SNP_TAG && snp_wb_hit) begin
                        state <= DC_FLUSH_SCAN;
                    end
                    else if (!fabric.data_wait) begin
                        if (fabric.data_error) begin
                            wb_error <= 1'b1;
                        end
                        if (fabric.data_error || tx_beat == 2'd3) begin
                            if (WAYS >= 2 && flush_way == 1'b0) begin
                                flush_way <= 1'b1;
                                state     <= DC_FLUSH_SCAN;
                            end
                            else begin
                                if ((flush_set & IDX_W'(GRP_STEP - 1)) == IDX_W'(GRP_STEP - 1)) begin
                                    dirty_grp[flush_set[IDX_W-1:GRP_SH]] <= 1'b0;
                                end
                                if (flush_set == IDX_W'(NUM_SETS - 1)) begin
                                    if (flush_is_halt) flush_done_r <= 1'b1;
                                    else               clean_done_r <= 1'b1;
                                    state <= DC_IDLE;
                                end
                                else begin
                                    flush_way <= 1'b0;
                                    flush_set <= flush_set + IDX_W'(1);
                                    state     <= DC_FLUSH_SCAN;
                                end
                            end
                        end
                        else begin
                            tx_beat <= tx_beat + 2'd1;
                        end
                    end
                end

                default: begin
                    state <= DC_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
