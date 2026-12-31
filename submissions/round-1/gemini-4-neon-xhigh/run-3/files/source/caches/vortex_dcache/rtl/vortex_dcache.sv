`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "vortex_pkg.vh"
`include "vortex_bus_pkg.vh"

// Parameterized True Dual-Port MESI L1 Data Cache for Vortex cores.
// Supports 8/16/32/64-bit loads/stores, 4-entry forwarding Store Buffer,
// RV32A LR.W/SC.W (with bounded reservation hold) and atomic RMW AMOs,
// uncached MMIO/ROM pass-through, FENCE SB drain (+ dirty clean on full
// device fence), terminal halt dirty flush, and concurrent Port B snooping.
//
// FPGA-friendly BRAM-tag architecture (0 MESI/PLRU flip-flop arrays!):
//   - MESI state (2 bits) lives in byte 3 (bits [25:24]) of each way's 32-bit
//     TDP Tag BRAM (`u_tag`), allowing byte-enabled MESI-only updates (`we=4'b1000`)
//     and full tag+MESI refill writes (`we=4'b1111`) at zero extra BRAM cost!
//   - Post-reset clear FSM (`DC_RESET_CLEAR`) clears all SETS in SETS cycles (2.5 us).
//   - Tree-PLRU lives in distributed LUTRAM (`always_ff @(posedge clk)`).
//   - Same-set Port A / Port B write collision guards ensure 0 TDP BRAM hazards.
module vortex_dcache #(
    parameter int SETS          = 512,
    parameter int WAYS          = 4,
    parameter int SB_ENTRIES    = 4,
    parameter bit NO_SB         = 1'b0,
    parameter bit RAW_LOAD_RESP     = 1'b0,
    parameter bit NO_B2B_M1         = 1'b0,
    parameter bit INSTANT_STORE_ACK = 1'b0,
    localparam int IDX_W        = (SETS > 1) ? $clog2(SETS) : 1,
    localparam int TAG_W        = 32 - IDX_W - 5,
    localparam int WAY_W        = (WAYS > 1) ? $clog2(WAYS) : 1,
    localparam int SB_W         = (SB_ENTRIES > 1) ? $clog2(SB_ENTRIES) : 1
) (
    input  logic                    clk,
    input  logic                    n_rst,

    // Core LSU interface
    input  logic                    cpu_req_valid,
    input  vortex_pkg::lsu_op_t     cpu_req_op,
    input  vortex_pkg::lsu_size_t   cpu_req_size,
    input  logic                    cpu_req_unsigned,
    input  vortex_pkg::amo_op_t     cpu_req_amo_op,
    input  logic [31:0]             cpu_req_addr,
    input  logic [63:0]             cpu_req_wdata,
    input  logic                    cpu_fence,       // Drain SB until cpu_fence_done
    input  logic                    cpu_fence_clean, // Also clean dirty lines on full device fence
    input  logic                    cpu_halt,        // Terminal WFI halt -> flush dirty lines
    input  logic                    cpu_lr_clear,    // Clear LR reservation on trap/MRET

    output logic                    cpu_req_ready,
    output logic                    cpu_resp_valid,
    output logic [63:0]             cpu_resp_rdata,
    output logic                    cpu_resp_error,
    output logic                    cpu_fence_done,
    output logic                    cpu_flushed,

    // Tile bus Channel A (D$ -> tile arbiter)
    output logic                    bus_req_valid,
    output vortex_bus_pkg::vreq_op_t bus_req_op,
    output logic [31:0]             bus_req_addr,
    output logic [255:0]            bus_req_wdata,
    output logic [7:0]              bus_req_mask,
    input  logic                    bus_resp_valid,
    input  logic [255:0]            bus_resp_data,
    input  logic                    bus_resp_shared,
    input  logic                    bus_resp_refill,
    input  logic                    bus_resp_error,

    // Tile bus Channel B (Fabric -> D$ independent snoop channel)
    input  logic                    snoop_valid,
    input  vortex_bus_pkg::vsnoop_cmd_t snoop_cmd,
    input  logic [31:0]             snoop_addr,
    output logic                    snoop_ack,
    output logic                    snoop_dirty,
    output logic [255:0]            snoop_data
);
    import memory_map_pkg::*;
    import soc_config_pkg::*;
    import vortex_pkg::*;
    import vortex_bus_pkg::*;

    localparam int PLRU_W = 3;

    // ---- Helper functions ----
    function automatic logic [7:0] calc_dw_mask(input lsu_size_t sz, input logic [2:0] off);
        case (sz)
            SIZE_B:  return 8'h01 << off;
            SIZE_H:  return 8'h03 << {off[2:1], 1'b0};
            SIZE_W:  return 8'h0f << {off[2], 2'b00};
            default: return 8'hff;
        endcase
    endfunction

    function automatic logic [63:0] align_wdata_dw(input lsu_size_t sz, input logic [2:0] off, input logic [63:0] wd);
        case (sz)
            SIZE_B:  return {8{wd[7:0]}};
            SIZE_H:  return {4{wd[15:0]}};
            SIZE_W:  return {2{wd[31:0]}};
            default: return wd;
        endcase
    endfunction

    function automatic logic [63:0] extract_load_dw(
        input logic [63:0] dw,
        input lsu_size_t   sz,
        input logic        is_unsigned,
        input logic [2:0]  off
    );
        logic [7:0]  b_val;
        logic [15:0] h_val;
        logic [31:0] w_val;
        b_val = dw[8*off +: 8];
        h_val = dw[16*off[2:1] +: 16];
        w_val = dw[32*off[2] +: 32];
        case (sz)
            SIZE_B:  return {32'd0, is_unsigned ? {24'd0, b_val} : {{24{b_val[7]}}, b_val}};
            SIZE_H:  return {32'd0, is_unsigned ? {16'd0, h_val} : {{16{h_val[15]}}, h_val}};
            SIZE_W:  return {32'd0, w_val};
            default: return dw;
        endcase
    endfunction

    function automatic logic [WAY_W-1:0] plru_pick_victim(
        input logic [PLRU_W-1:0] bits,
        input logic [1:0]        m [WAYS]
    );
        logic [WAY_W-1:0] v;
        if (WAYS == 4) begin
            if (!bits[0]) begin
                v = WAY_W'(bits[1] ? 2'd1 : 2'd0);
            end
            else begin
                v = WAY_W'(bits[2] ? 2'd3 : 2'd2);
            end
        end
        else if (WAYS == 2) begin
            v = WAY_W'(bits[0]);
        end
        else begin
            v = '0;
        end
        for (int w = WAYS - 1; w >= 0; w--) begin
            if (m[w] == MESI_I) begin
                v = WAY_W'(w);
            end
        end
        return v;
    endfunction

    function automatic logic [PLRU_W-1:0] plru_update_bits(
        input logic [PLRU_W-1:0] bits,
        input logic [WAY_W-1:0]  used_way
    );
        logic [PLRU_W-1:0] n;
        n = bits;
        if (WAYS == 4) begin
            case (2'(used_way))
                2'd0: begin n[0] = 1'b1; n[1] = 1'b1; end
                2'd1: begin n[0] = 1'b1; n[1] = 1'b0; end
                2'd2: begin n[0] = 1'b0; n[2] = 1'b1; end
                2'd3: begin n[0] = 1'b0; n[2] = 1'b0; end
            endcase
        end
        else if (WAYS == 2) begin
            n[0] = ~used_way[0];
        end
        return n;
    endfunction

    // ---- Tree-PLRU in distributed LUTRAM (omitted for direct-mapped WAYS == 1!) ----
    logic              plru_we;
    logic [IDX_W-1:0]  plru_widx;
    logic [PLRU_W-1:0] plru_wval;
    logic [PLRU_W-1:0] plru_pa_bits;
    logic [PLRU_W-1:0] plru_sb_bits;
    logic [PLRU_W-1:0] plru_miss_bits;

    generate
        if (WAYS > 1) begin : g_plru
            (* ram_style = "distributed" *)
            logic [PLRU_W-1:0] plru [SETS];
            logic              plru_we_r;
            logic [IDX_W-1:0]  plru_widx_r;
            logic [PLRU_W-1:0] plru_wval_r;

`ifndef SYNTHESIS
            initial begin
                for (int i = 0; i < SETS; i++) begin
                    plru[i] = '0;
                end
            end
`endif

            // 1-cycle pipelined PLRU write severs Tag BRAM hit compare from 512-set LUTRAM WE!
            always_ff @(posedge clk or negedge n_rst) begin
                if (!n_rst) begin
                    plru_we_r   <= 1'b0;
                    plru_widx_r <= '0;
                    plru_wval_r <= '0;
                end
                else begin
                    plru_we_r   <= plru_we;
                    plru_widx_r <= plru_widx;
                    plru_wval_r <= plru_wval;
                end
            end

            always_ff @(posedge clk) begin
                if (plru_we_r) begin
                    plru[plru_widx_r] <= plru_wval_r;
                end
            end

            assign plru_pa_bits   = plru[pa_eval_idx];
            assign plru_sb_bits   = plru[sb_idx];
            assign plru_miss_bits = plru[miss_addr_r[5 +: IDX_W]];
        end
        else begin : g_no_plru
            assign plru_pa_bits   = '0;
            assign plru_sb_bits   = '0;
            assign plru_miss_bits = '0;
        end
    endgenerate

    // ---- Optional Store Buffer (FIFO; omitted completely when NO_SB == 1!) ----
    logic             sb_empty;
    logic             sb_full;
    logic             sb_push_en;
    logic             sb_pop_en;
    logic [31:0]      sb_head_addr;
    logic [63:0]      sb_head_wdata;
    logic [7:0]       sb_head_mask;
    logic             in_sb_full_hit;
    logic             in_sb_conflict;
    logic [63:0]      in_sb_fwd_data;
    logic [IDX_W-1:0] sb_idx;
    logic [1:0]       sb_way_mesi [WAYS];
    logic             sb_hit;
    logic [WAY_W-1:0] sb_hit_way;
    mesi_state_t      sb_hit_mesi;

    // ---- 1-Entry Writeback Buffer (also snooped by Snoop FSM!) ----
    logic             wb_valid_r;
    logic             wb_snooped_r;
    logic [31:0]      wb_addr_r;
    logic [255:0]     line_buf_r; // Shared WB victim / refill line buffer (strictly disjoint states)

    // ---- LR/SC Reservation + 16-Cycle Forward-Progress Hold ----
    logic             res_valid_r;
    logic [26:0]      res_addr_r;      // 32-byte line address addr[31:5]
    logic [4:0]       lr_hold_cnt_r;

    // ---- Core / Miss / SB-Drain / Halt Main FSM ----
    typedef enum logic [4:0] {
        DC_RESET_CLEAR   = 5'd0,  // Clear tag BRAMs after reset (SETS cycles)
        DC_IDLE          = 5'd1,
        DC_WAIT_SB_DRAIN = 5'd2,  // Drain SB before LR/SC/AMO/uncached/conflict load
        DC_SPECIAL_LKUP  = 5'd3,  // Port A lookup for LR/SC/AMO/re-tried load
        DC_SPECIAL_EVAL  = 5'd4,  // Evaluate LR/SC/AMO/re-tried load hit/miss
        DC_EVICT_RD      = 5'd5,  // Port B read victim tag+data for dirty eviction
        DC_EVICT_CAPTURE = 5'd6,  // Capture victim into wb_buf, clear tag MESI_I, issue VREQ_WB
        DC_WB_WAIT       = 5'd7,  // Wait for VREQ_WB resp_valid
        DC_REFILL_WAIT   = 5'd8,  // Wait for VREQ_GET_S / GET_M / UPGR resp_valid
        DC_REFILL_WRITE  = 5'd9,  // Write refilled line + tag/MESI on Port B
        DC_AMO_READ      = 5'd10, // Atomic RMW cycle 0 (Port A read, amo_hold=1)
        DC_AMO_COMPUTE   = 5'd11, // Atomic RMW cycle 1 (latch old & compute new, amo_hold=1)
        DC_AMO_WRITE     = 5'd12, // Atomic RMW cycle 2 (Port A write data + MESI_M, amo_hold=1)
        DC_UNCACHED_WAIT = 5'd13, // Wait for VREQ_UNCACHED_RD/WR resp_valid
        DC_SB_LKUP       = 5'd14, // Port B tag lookup for SB head
        DC_SB_EVAL       = 5'd15, // Evaluate SB head hit/S/miss
        DC_SB_WRITE      = 5'd16, // Write SB head into Port B Data + MESI_M
        DC_HALT_SCAN     = 5'd17, // Read set halt_set_r tags+data via Port B
        DC_HALT_CAPTURE  = 5'd18, // Check dirty ways; capture into wb_buf & clear MESI_I
        DC_HALT_WB_WAIT  = 5'd19, // Wait for halt/fence-clean VREQ_WB resp_valid
        DC_HALT_DONE     = 5'd20,
        DC_ST_WRITE      = 5'd21, // Pure-FF Port A write for direct store / SC hit (severs u_tag->WEA!)
        DC_AMO_LATCH     = 5'd22  // Latch AMO old word from Data BRAM before vortex_amo_alu!
    } dc_state_t;

    dc_state_t         dc_state;
    logic [IDX_W-1:0]  clr_set_r;
    logic              core_waiting_sb_r;

    // Active core request latch (for M1 hit or multi-cycle miss/special)
    logic              m1_valid_r;
    logic              m1_is_store_done_r;
    lsu_op_t           cur_op_r;
    lsu_size_t         cur_size_r;
    logic              cur_uns_r;
    amo_op_t           cur_amo_r;
    logic [31:0]       cur_addr_r;
    logic [63:0]       cur_wdata_r;
    logic              cur_is_ram_r;
    logic              m1_sb_full_hit_r;
    logic              m1_sb_conflict_r;
    logic [63:0]       m1_sb_fwd_r;

    // Miss/refill tracking
    logic              miss_for_sb_r;
    logic [31:0]       miss_addr_r;
    logic [WAY_W-1:0]  miss_way_r;
    vreq_op_t          miss_req_op_r;
    logic              miss_need_wb_r;
    logic              refill_shared_r;
    logic              refill_was_upgr_r;
    logic              refill_promoted_r;

    // AMO RMW & SB race state
    logic [WAY_W-1:0]  amo_way_r;
    logic [31:0]       amo_old_r;
    logic [31:0]       amo_new_r;
    logic              amo_snooped_r;
    logic [WAY_W-1:0]  sb_wr_way_r;
    logic              sb_snooped_r;

    // Halt / fence-clean scan counters
    logic [IDX_W-1:0]  halt_set_r;
    logic              flushed_r;
    logic              has_dirty_r;
    logic              fence_clean_mode_r;
    logic              fence_clean_done_r;

    // Registered response for non-fast-path completions
    logic              slow_resp_valid_r;
    logic              slow_resp_raw_r;   // 1=apply shared extract_load_dw to slow_resp_rdata_r
    logic [63:0]       slow_resp_rdata_r;
    logic              slow_resp_error_r;

    // ---- Snoop FSM (Independent Concurrent Engine on Port B!) ----
    typedef enum logic [1:0] {
        SN_IDLE      = 2'd0,
        SN_LOOKUP    = 2'd1,
        SN_WRITE_TAG = 2'd2, // Write downgraded/invalidated MESI to u_tag byte 3 on Port B
        SN_RESPOND   = 2'd3  // 1-cycle wait after miss/wb ack for arbiter to drop snoop_valid
    } sn_state_t;

    sn_state_t         sn_state;
    logic [31:0]       sn_addr_r;
    vsnoop_cmd_t       sn_cmd_r;
    logic              sn_ack_r;
    logic              sn_dirty_r;
    logic [255:0]      sn_data_r;
    logic [WAY_W-1:0]  sn_hit_way_r;
    mesi_state_t       sn_new_mesi_r;

    // Hold snoop only during local Port A write (SC/direct-store hit or 3-cycle AMO RMW) or bounded 16-cyc LR hold
    logic              amo_hold;
    logic              sc_hit_write_now;
    logic              st_hit_write_now;
    logic              snoop_defer_lr;
    logic              snoop_can_start;

    assign amo_hold       = (dc_state == DC_SPECIAL_EVAL) || (dc_state == DC_ST_WRITE) ||
                            (dc_state == DC_AMO_READ) || (dc_state == DC_AMO_LATCH) ||
                            (dc_state == DC_AMO_COMPUTE) || (dc_state == DC_AMO_WRITE);
    assign snoop_defer_lr = (lr_hold_cnt_r != 5'd0) && !bus_req_valid &&
                            (snoop_cmd == VSNOOP_INV) &&
                            (snoop_addr[31:5] == res_addr_r);
    assign snoop_can_start = (sn_state == SN_IDLE) && (dc_state != DC_RESET_CLEAR) &&
                             snoop_valid && !sn_ack_r &&
                             !amo_hold && !snoop_defer_lr;

    // Snoop owns Port B on snoop_can_start (read) and SN_WRITE_TAG (MESI update)
    logic              sn_uses_port_b;
    assign sn_uses_port_b = snoop_can_start || (sn_state == SN_WRITE_TAG);

    // ---- Incoming Core Request Classification ----
    localparam bit          RAM_POW2_ALIGNED = (RAM_BYTES > 0) &&
                                               ((RAM_BYTES & (RAM_BYTES - 1)) == 0) &&
                                               ((RAM_BASE  & (32'(RAM_BYTES) - 32'd1)) == 32'd0);
    localparam logic [31:0] RAM_ADDR_MASK    = ~(32'(RAM_BYTES) - 32'd1);

    logic              in_is_ram;
    logic [7:0]        in_dw_mask;

    assign in_is_ram  = RAM_POW2_ALIGNED
                        ? ((cpu_req_addr & RAM_ADDR_MASK) == RAM_BASE)
                        : ((cpu_req_addr >= RAM_BASE) &&
                           ((cpu_req_addr - RAM_BASE) < 32'(RAM_BYTES)));
    assign in_dw_mask = calc_dw_mask(cpu_req_size, cpu_req_addr[2:0]);

    // ---- Tag (with embedded MESI in byte 3 [25:24]) & Data TDP BRAMs ----
    logic [31:0]  tag_a_rdata [WAYS];
    logic [31:0]  tag_b_rdata [WAYS];
    logic [255:0] data_a_rdata [WAYS];
    logic [255:0] data_b_rdata [WAYS];

    // Port A control (Core fast lookup, special lookup, AMO RMW, SC hit write)
    logic              pa_en;
    logic [3:0]        pa_tag_we [WAYS];
    logic [31:0]       pa_tag_wdata;
    logic [WAYS-1:0]   pa_data_we_way;
    logic [31:0]       pa_data_wstrb;
    logic [IDX_W-1:0]  pa_idx;
    logic [255:0]      pa_wdata;

    // Port B control (Snoop > Reset/Refill/Evict/SB-Drain/Halt)
    logic              pb_en;
    logic [3:0]        pb_tag_we [WAYS];
    logic [31:0]       pb_tag_wdata;
    logic [WAYS-1:0]   pb_data_we_way;
    logic [31:0]       pb_data_wstrb;
    logic [IDX_W-1:0]  pb_idx;
    logic [255:0]      pb_data_wdata;

    for (genvar w = 0; w < WAYS; w++) begin : g_way
        vortex_tdp_ram32 #(.WORDS(SETS)) u_tag (
            .clk     (clk),
            .a_en    (pa_en),
            .a_we    (pa_tag_we[w]),
            .a_addr  (pa_idx),
            .a_wdata (pa_tag_wdata),
            .a_rdata (tag_a_rdata[w]),
            .b_en    (pb_en),
            .b_we    (pb_tag_we[w]),
            .b_addr  (pb_idx),
            .b_wdata (pb_tag_wdata),
            .b_rdata (tag_b_rdata[w])
        );

        for (genvar s = 0; s < 8; s++) begin : g_slice
            vortex_tdp_ram32 #(.WORDS(SETS)) u_data (
                .clk     (clk),
                .a_en    (pa_en),
                .a_we    (pa_data_we_way[w] ? pa_data_wstrb[4*s +: 4] : 4'b0000),
                .a_addr  (pa_idx),
                .a_wdata (pa_wdata[32*s +: 32]),
                .a_rdata (data_a_rdata[w][32*s +: 32]),
                .b_en    (pb_en),
                .b_we    (pb_data_we_way[w] ? pb_data_wstrb[4*s +: 4] : 4'b0000),
                .b_addr  (pb_idx),
                .b_wdata (pb_data_wdata[32*s +: 32]),
                .b_rdata (data_b_rdata[w][32*s +: 32])
            );
        end
    end

    // ---- Port B Snoop Tag Match (raw BRAM tag+MESI from snoop Port B read) ----
    logic [IDX_W-1:0]  sn_idx;
    logic [TAG_W-1:0]  sn_tag;
    logic              sn_hit;
    logic [WAY_W-1:0]  sn_hit_way;
    mesi_state_t       sn_hit_mesi;
    logic [255:0]      sn_hit_line;
    mesi_state_t       sn_lookup_new_mesi;

    assign sn_idx             = sn_addr_r[5 +: IDX_W];
    assign sn_tag             = sn_addr_r[5 + IDX_W +: TAG_W];
    assign sn_lookup_new_mesi = (sn_cmd_r == VSNOOP_RD) ? MESI_S : MESI_I;

    always_comb begin
        sn_hit      = 1'b0;
        sn_hit_way  = '0;
        sn_hit_mesi = MESI_I;
        sn_hit_line = '0;
        for (int w = 0; w < WAYS; w++) begin
            if ((tag_b_rdata[w][25:24] != MESI_I) && (tag_b_rdata[w][TAG_W-1:0] == sn_tag)) begin
                sn_hit      = 1'b1;
                sn_hit_way  = WAY_W'(w);
                sn_hit_mesi = mesi_state_t'(tag_b_rdata[w][25:24]);
                sn_hit_line = data_b_rdata[w];
            end
        end
    end

    // ---- Port A Tag Match (pure-FF snoop-collision bypass; parallel one-hot way mux) ----
    logic [IDX_W-1:0]  pa_eval_idx;
    logic [TAG_W-1:0]  pa_eval_tag;
    logic [1:0]        pa_way_mesi [WAYS];
    logic [WAYS-1:0]   pa_way_match;
    logic [63:0]       pa_way_dw [WAYS];
    logic              pa_hit;
    logic [WAY_W-1:0]  pa_hit_way;
    mesi_state_t       pa_hit_mesi;
    logic [63:0]       pa_hit_dw;
    logic              sn_lookup_same_line;

    assign pa_eval_idx         = cur_addr_r[5 +: IDX_W];
    assign pa_eval_tag         = cur_addr_r[5 + IDX_W +: TAG_W];
    assign sn_lookup_same_line = (sn_state == SN_LOOKUP) && (sn_addr_r[31:5] == cur_addr_r[31:5]);

    always_comb begin
        logic [1:0] hit_mesi_or;

        pa_hit_way  = '0;
        hit_mesi_or = 2'b00;
        pa_hit_dw   = 64'd0;

        for (int w = 0; w < WAYS; w++) begin
            pa_way_mesi[w]  = tag_a_rdata[w][25:24];
            if ((sn_state == SN_WRITE_TAG) && (sn_idx == pa_eval_idx) && (WAY_W'(w) == sn_hit_way_r)) begin
                pa_way_mesi[w] = sn_new_mesi_r;
            end
            pa_way_match[w] = (pa_way_mesi[w] != MESI_I) && (tag_a_rdata[w][TAG_W-1:0] == pa_eval_tag);
            pa_way_dw[w]    = data_a_rdata[w][64*cur_addr_r[4:3] +: 64];
        end

        pa_hit = |pa_way_match;
        for (int w = 0; w < WAYS; w++) begin
            if (pa_way_match[w]) begin
                pa_hit_way  = pa_hit_way | WAY_W'(w);
                hit_mesi_or = hit_mesi_or | pa_way_mesi[w];
                pa_hit_dw   = pa_hit_dw | pa_way_dw[w];
            end
        end
        pa_hit_mesi = mesi_state_t'(hit_mesi_or);

        if (sn_lookup_same_line) begin
            if (sn_cmd_r == VSNOOP_INV) begin
                pa_hit      = 1'b0;
                pa_hit_mesi = MESI_I;
            end
            else if (pa_hit) begin
                pa_hit_mesi = MESI_S;
            end
        end
    end

    // ---- Optional Store Buffer Instance & Port B SB-Drain Tag Match ----
    assign sb_push_en = !NO_SB && cpu_req_valid && cpu_req_ready && in_is_ram && (cpu_req_op == LSU_STORE);
    assign sb_pop_en  = !NO_SB && (
                        ((dc_state == DC_REFILL_WRITE) && !sn_uses_port_b && miss_for_sb_r &&
                         refill_was_upgr_r && !refill_promoted_r) ||
                        ((dc_state == DC_SB_WRITE) && !sn_uses_port_b && sb_write_ok));

    generate
        if (!NO_SB) begin : g_sb
            typedef struct packed {
                logic        valid;
                logic [31:0] addr;
                logic [63:0] wdata;
                logic [7:0]  mask;
            } sb_entry_t;

            sb_entry_t        sb [SB_ENTRIES];
            logic [SB_W-1:0]  sb_head;
            logic [SB_W-1:0]  sb_tail;
            logic [SB_W:0]    sb_count;
            logic [TAG_W-1:0] sb_tag;

            assign sb_empty      = (sb_count == '0);
            assign sb_full       = (sb_count == (SB_W+1)'(SB_ENTRIES));
            assign sb_head_addr  = sb[sb_head].addr;
            assign sb_head_wdata = sb[sb_head].wdata;
            assign sb_head_mask  = sb[sb_head].mask;
            assign sb_idx        = sb_head_addr[5 +: IDX_W];
            assign sb_tag        = sb_head_addr[5 + IDX_W +: TAG_W];

            always_comb begin
                logic [7:0]  hit_mask;
                logic [63:0] fwd_dw;
                hit_mask = 8'h00;
                fwd_dw   = 64'd0;
                for (int i = 0; i < SB_ENTRIES; i++) begin
                    logic [SB_W-1:0] idx;
                    idx = (SB_ENTRIES > 1) ? (sb_head + SB_W'(i)) : '0;
                    if ((i < int'(sb_count)) && sb[idx].valid && (sb[idx].addr[31:3] == cpu_req_addr[31:3])) begin
                        for (int b = 0; b < 8; b++) begin
                            if (sb[idx].mask[b]) begin
                                hit_mask[b]      = 1'b1;
                                fwd_dw[8*b +: 8] = sb[idx].wdata[8*b +: 8];
                            end
                        end
                    end
                end
                in_sb_full_hit = ((in_dw_mask & hit_mask) == in_dw_mask);
                in_sb_conflict = ((in_dw_mask & hit_mask) != 8'h00) && !in_sb_full_hit;
                in_sb_fwd_data = fwd_dw;
            end

            always_comb begin
                sb_hit      = 1'b0;
                sb_hit_way  = '0;
                sb_hit_mesi = MESI_I;
                for (int w = 0; w < WAYS; w++) begin
                    sb_way_mesi[w] = tag_b_rdata[w][25:24];
                    if ((sn_state == SN_WRITE_TAG) && (sn_idx == sb_idx) && (WAY_W'(w) == sn_hit_way_r)) begin
                        sb_way_mesi[w] = sn_new_mesi_r;
                    end
                    if ((sb_way_mesi[w] != MESI_I) && (tag_b_rdata[w][TAG_W-1:0] == sb_tag)) begin
                        sb_hit      = 1'b1;
                        sb_hit_way  = WAY_W'(w);
                        sb_hit_mesi = mesi_state_t'(sb_way_mesi[w]);
                    end
                end
            end

            always_ff @(posedge clk or negedge n_rst) begin
                if (!n_rst) begin
                    sb_head  <= '0;
                    sb_tail  <= '0;
                    sb_count <= '0;
                    for (int i = 0; i < SB_ENTRIES; i++) begin
                        sb[i] <= '0;
                    end
                end
                else begin
                    if (sb_push_en) begin
                        sb[sb_tail].valid <= 1'b1;
                        sb[sb_tail].addr  <= {cpu_req_addr[31:3], 3'b000};
                        sb[sb_tail].wdata <= align_wdata_dw(cpu_req_size, cpu_req_addr[2:0], cpu_req_wdata);
                        sb[sb_tail].mask  <= in_dw_mask;
                        if (SB_ENTRIES > 1) begin
                            sb_tail <= sb_tail + SB_W'(1);
                        end
                    end
                    if (sb_pop_en) begin
                        sb[sb_head].valid <= 1'b0;
                        if (SB_ENTRIES > 1) begin
                            sb_head <= sb_head + SB_W'(1);
                        end
                    end
                    case ({sb_push_en, sb_pop_en})
                        2'b10: begin sb_count <= sb_count + (SB_W+1)'(1); end
                        2'b01: begin sb_count <= sb_count - (SB_W+1)'(1); end
                        default: begin end
                    endcase
                end
            end
        end
        else begin : g_no_sb
            assign sb_empty       = 1'b1;
            assign sb_full        = 1'b0;
            assign sb_head_addr   = 32'd0;
            assign sb_head_wdata  = 64'd0;
            assign sb_head_mask   = 8'd0;
            assign in_sb_full_hit = 1'b0;
            assign in_sb_conflict = 1'b0;
            assign in_sb_fwd_data = 64'd0;
            assign sb_idx         = '0;
            assign sb_hit         = 1'b0;
            assign sb_hit_way     = '0;
            assign sb_hit_mesi    = MESI_I;
            for (genvar w = 0; w < WAYS; w++) begin : g_no_sb_way
                assign sb_way_mesi[w] = MESI_I;
            end
        end
    endgenerate

    // ---- Port B Evict & Halt Dirty Detection (with live SN_WRITE_TAG bypass!) ----
    logic [1:0]        evict_mesi;
    logic              halt_dirty_hit;
    logic [WAY_W-1:0]  halt_dirty_way;

    always_comb begin
        evict_mesi = tag_b_rdata[miss_way_r][25:24];
        if ((sn_state == SN_WRITE_TAG) && (sn_idx == miss_addr_r[5 +: IDX_W]) && (miss_way_r == sn_hit_way_r)) begin
            evict_mesi = sn_new_mesi_r;
        end

        halt_dirty_hit = 1'b0;
        halt_dirty_way = '0;
        for (int w = 0; w < WAYS; w++) begin
            logic [1:0] hm;
            hm = tag_b_rdata[w][25:24];
            if ((sn_state == SN_WRITE_TAG) && (sn_idx == halt_set_r) && (WAY_W'(w) == sn_hit_way_r)) begin
                hm = sn_new_mesi_r;
            end
            if (!halt_dirty_hit && (hm == MESI_M)) begin
                halt_dirty_hit = 1'b1;
                halt_dirty_way = WAY_W'(w);
            end
        end
    end

    // ---- Fast M1 Load Hit / Miss Detection ----
    logic        m1_load_hit;
    logic        m1_load_miss;
    logic [63:0] m1_load_dw;

    assign m1_load_hit  = m1_valid_r && !m1_is_store_done_r &&
                          (m1_sb_full_hit_r || (!m1_sb_conflict_r && pa_hit));
    assign m1_load_miss = m1_valid_r && !m1_is_store_done_r && !m1_load_hit;
    assign m1_load_dw   = m1_sb_full_hit_r ? m1_sb_fwd_r : pa_hit_dw;

    // ---- AMO ALU (runs from pure FF amo_old_r latched in DC_AMO_LATCH — 0 BRAM->ALU path!) ----
    logic [31:0] amo_live_old;
    logic [31:0] amo_alu_new;
    assign amo_live_old = data_a_rdata[amo_way_r][32*cur_addr_r[4:2] +: 32];
    vortex_amo_alu u_amo_alu (
        .op      (cur_amo_r),
        .old_val (amo_old_r),
        .rs2_val (cur_wdata_r[31:0]),
        .new_val (amo_alu_new)
    );

    // ---- Snoop-collision guards (pure-FF address compares — 0 u_tag -> WEA/dc_state!) ----
    logic sn_hits_pa_way;
    logic sn_hits_sb_way;
    assign sn_hits_pa_way = sn_lookup_same_line;
    assign sn_hits_sb_way = (sn_state == SN_LOOKUP) && (sn_addr_r[31:5] == sb_head_addr[31:5]);

    // ---- Core Ready & Response Outputs (with zero-collision TDP address guards!) ----
    logic bg_sb_active;
    logic pb_writes_in_set;
    assign bg_sb_active = !NO_SB && ((dc_state == DC_SB_LKUP) || (dc_state == DC_SB_EVAL) || (dc_state == DC_SB_WRITE));
    assign pb_writes_in_set = (sn_state == SN_WRITE_TAG) || (!NO_SB && (dc_state == DC_SB_WRITE));

    always_comb begin
        cpu_req_ready = 1'b0;
        if (!cpu_halt && !cpu_fence && !(NO_B2B_M1 ? m1_valid_r : m1_load_miss) && !core_waiting_sb_r) begin
            if (dc_state == DC_IDLE) begin
                if (NO_SB) begin
                    // Decouple cpu_req_ready completely from cpu_req_addr / cpu_req_op!
                    cpu_req_ready = !pb_writes_in_set;
                end
                else if (in_is_ram && (cpu_req_op == LSU_STORE)) begin
                    cpu_req_ready = !sb_full;
                end
                else if (in_is_ram && (cpu_req_op == LSU_LOAD)) begin
                    cpu_req_ready = !pb_writes_in_set;
                end
                else begin
                    cpu_req_ready = 1'b1;
                end
            end
            else if (bg_sb_active) begin
                if (in_is_ram && (cpu_req_op == LSU_LOAD)) begin
                    cpu_req_ready = !pb_writes_in_set;
                end
                else if (in_is_ram && (cpu_req_op == LSU_STORE)) begin
                    cpu_req_ready = !sb_full;
                end
            end
        end
    end

    // Single shared load byte/halfword/word extractor across all fast & slow load paths!
    logic [63:0] load_raw_dw;
    logic [63:0] load_ext_dw;
    assign load_raw_dw = m1_load_hit ? m1_load_dw : slow_resp_rdata_r;
    assign load_ext_dw = extract_load_dw(load_raw_dw, cur_size_r, cur_uns_r, cur_addr_r[2:0]);

    always_comb begin
        cpu_resp_valid = 1'b0;
        cpu_resp_rdata = 64'd0;
        cpu_resp_error = 1'b0;
        if (m1_valid_r && m1_is_store_done_r) begin
            cpu_resp_valid = 1'b1;
        end
        else if (dc_state == DC_ST_WRITE) begin
            cpu_resp_valid = 1'b1;
        end
        else if (m1_load_hit) begin
            cpu_resp_valid = 1'b1;
            cpu_resp_rdata = RAW_LOAD_RESP ? m1_load_dw : load_ext_dw;
        end
        else if (slow_resp_valid_r) begin
            cpu_resp_valid = 1'b1;
            cpu_resp_rdata = (!RAW_LOAD_RESP && slow_resp_raw_r) ? load_ext_dw : slow_resp_rdata_r;
            cpu_resp_error = slow_resp_error_r;
        end
    end

    assign cpu_fence_done = (dc_state == DC_IDLE) && sb_empty && !m1_valid_r && !wb_valid_r && !core_waiting_sb_r &&
                            (!cpu_fence_clean || fence_clean_done_r || !has_dirty_r);
    assign cpu_flushed    = flushed_r;

    // ---- PLRU LUTRAM Write Control ----
    always_comb begin
        plru_we   = 1'b0;
        plru_widx = pa_eval_idx;
        plru_wval = '0;
        if (WAYS > 1) begin
            if (m1_load_hit && !m1_sb_full_hit_r) begin
                plru_we   = 1'b1;
                plru_widx = pa_eval_idx;
                plru_wval = plru_update_bits(plru_pa_bits, pa_hit_way);
            end
            else if ((dc_state == DC_SPECIAL_EVAL) && (
                     ((cur_op_r == LSU_LOAD) && pa_hit) ||
                     ((cur_op_r == LSU_LR)   && pa_hit && !sn_hits_pa_way))) begin
                plru_we   = 1'b1;
                plru_widx = pa_eval_idx;
                plru_wval = plru_update_bits(plru_pa_bits, pa_hit_way);
            end
            else if ((dc_state == DC_AMO_WRITE) || (dc_state == DC_ST_WRITE)) begin
                plru_we   = 1'b1;
                plru_widx = pa_eval_idx;
                plru_wval = plru_update_bits(plru_pa_bits, amo_way_r);
            end
            else if ((dc_state == DC_REFILL_WRITE) && !sn_uses_port_b) begin
                plru_we   = 1'b1;
                plru_widx = miss_addr_r[5 +: IDX_W];
                plru_wval = plru_update_bits(plru_miss_bits, miss_way_r);
            end
            else if ((dc_state == DC_SB_WRITE) && !sn_uses_port_b && sb_write_ok) begin
                plru_we   = 1'b1;
                plru_widx = sb_idx;
                plru_wval = plru_update_bits(plru_sb_bits, sb_wr_way_r);
            end
        end
    end

    // ---- Port A Muxing ----
    assign sc_hit_write_now = (dc_state == DC_SPECIAL_EVAL) && (cur_op_r == LSU_SC) &&
                              res_valid_r && (res_addr_r == cur_addr_r[31:5]) &&
                              pa_hit && ((pa_hit_mesi == MESI_E) || (pa_hit_mesi == MESI_M)) &&
                              !sn_hits_pa_way;
    assign st_hit_write_now = NO_SB && (dc_state == DC_SPECIAL_EVAL) && (cur_op_r == LSU_STORE) &&
                              pa_hit && ((pa_hit_mesi == MESI_E) || (pa_hit_mesi == MESI_M)) &&
                              !sn_hits_pa_way;

    logic special_lkup_wait_sn;
    assign special_lkup_wait_sn = (sn_state == SN_WRITE_TAG) && (sn_idx == pa_eval_idx);

    always_comb begin
        pa_en          = 1'b0;
        for (int w = 0; w < WAYS; w++) begin pa_tag_we[w] = 4'b0000; end
        pa_tag_wdata   = 32'd0;
        pa_data_we_way = '0;
        pa_data_wstrb  = 32'd0;
        pa_idx         = cpu_req_addr[5 +: IDX_W];
        pa_wdata       = '0;

        if (dc_state == DC_AMO_WRITE) begin
            pa_en                     = 1'b1;
            pa_tag_we[amo_way_r]      = 4'b1000; // Byte 3 MESI_M
            pa_tag_wdata              = {6'd0, MESI_M, 24'd0};
            pa_data_we_way[amo_way_r] = 1'b1;
            pa_idx                    = cur_addr_r[5 +: IDX_W];
            pa_data_wstrb             = 32'h0000_000f << {cur_addr_r[4:2], 2'b00};
            pa_wdata                  = {8{amo_new_r}};
        end
        else if (dc_state == DC_AMO_READ) begin
            pa_en  = 1'b1;
            pa_idx = cur_addr_r[5 +: IDX_W];
        end
        else if (dc_state == DC_ST_WRITE) begin
            // Pure-FF Port A write for NO_SB direct store hit or SC.W hit (0 u_tag -> WEA path!)
            pa_en                     = 1'b1;
            pa_tag_we[amo_way_r]      = 4'b1000; // Byte 3 MESI_M
            pa_tag_wdata              = {6'd0, MESI_M, 24'd0};
            pa_data_we_way[amo_way_r] = 1'b1;
            pa_idx                    = cur_addr_r[5 +: IDX_W];
            if (cur_op_r == LSU_SC) begin
                pa_data_wstrb = 32'h0000_000f << {cur_addr_r[4:2], 2'b00};
                pa_wdata      = {8{cur_wdata_r[31:0]}};
            end
            else begin
                pa_data_wstrb = {24'd0, calc_dw_mask(cur_size_r, cur_addr_r[2:0])} << {cur_addr_r[4:3], 3'b000};
                pa_wdata      = {4{align_wdata_dw(cur_size_r, cur_addr_r[2:0], cur_wdata_r)}};
            end
        end
        else if ((dc_state == DC_SPECIAL_LKUP) && !special_lkup_wait_sn) begin
            pa_en  = 1'b1;
            pa_idx = cur_addr_r[5 +: IDX_W];
        end
        else if (cpu_req_valid && cpu_req_ready && in_is_ram &&
                 ((cpu_req_op == LSU_LOAD) || (NO_SB && (cpu_req_op == LSU_STORE)))) begin
            pa_en  = 1'b1;
            pa_idx = cpu_req_addr[5 +: IDX_W];
        end
    end

    // ---- Port B Muxing (Strict Priority: Snoop > Reset/Main/SB/Halt FSM) ----
    logic sb_write_ok;
    assign sb_write_ok = !NO_SB && !sb_snooped_r && !sn_hits_sb_way;

    mesi_state_t refill_new_mesi;
    always_comb begin
        if (miss_for_sb_r) begin
            // Pure upgrade writes SB head immediately (-> M); full refill writes clean
            // line (-> E) and transitions to DC_SB_WRITE on the next cycle!
            refill_new_mesi = (refill_was_upgr_r && !refill_promoted_r) ? MESI_M : MESI_E;
        end
        else begin
            case (cur_op_r)
                LSU_LOAD:  begin refill_new_mesi = refill_shared_r ? MESI_S : MESI_E; end
                LSU_STORE: begin refill_new_mesi = (refill_was_upgr_r && !refill_promoted_r) ? MESI_M : MESI_E; end
                LSU_LR:    begin refill_new_mesi = MESI_E; end
                LSU_SC:    begin refill_new_mesi = (res_valid_r && !refill_promoted_r) ? MESI_M : MESI_E; end
                LSU_AMO:   begin refill_new_mesi = MESI_E; end
                default:   begin refill_new_mesi = MESI_I; end
            endcase
        end
    end

    always_comb begin
        pb_en          = 1'b0;
        for (int w = 0; w < WAYS; w++) begin pb_tag_we[w] = 4'b0000; end
        pb_tag_wdata   = 32'd0;
        pb_data_we_way = '0;
        pb_data_wstrb  = 32'd0;
        pb_idx         = '0;
        pb_data_wdata  = '0;

        if (sn_state == SN_WRITE_TAG) begin
            pb_en                   = 1'b1;
            pb_idx                  = sn_idx;
            pb_tag_we[sn_hit_way_r] = 4'b1000; // Byte 3 MESI update only
            pb_tag_wdata            = {6'd0, sn_new_mesi_r, 24'd0};
        end
        else if (snoop_can_start) begin
            pb_en  = 1'b1;
            pb_idx = snoop_addr[5 +: IDX_W];
        end
        else begin
            case (dc_state)
                DC_RESET_CLEAR: begin
                    pb_en        = 1'b1;
                    pb_idx       = clr_set_r;
                    pb_tag_wdata = 32'd0;
                    for (int w = 0; w < WAYS; w++) begin pb_tag_we[w] = 4'b1111; end
                end

                DC_EVICT_RD: begin
                    pb_en  = 1'b1;
                    pb_idx = miss_addr_r[5 +: IDX_W];
                end

                DC_EVICT_CAPTURE: begin
                    // Clear evicted victim's MESI to MESI_I in u_tag byte 3!
                    pb_en                 = 1'b1;
                    pb_idx                = miss_addr_r[5 +: IDX_W];
                    pb_tag_we[miss_way_r] = 4'b1000;
                    pb_tag_wdata          = {6'd0, MESI_I, 24'd0};
                end

                DC_REFILL_WRITE: begin
                    pb_en                      = 1'b1;
                    pb_idx                     = miss_addr_r[5 +: IDX_W];
                    pb_tag_wdata               = {6'd0, refill_new_mesi, {(24-TAG_W){1'b0}}, miss_addr_r[5 + IDX_W +: TAG_W]};
                    pb_tag_we[miss_way_r]      = (!refill_was_upgr_r || refill_promoted_r) ? 4'b1111 : 4'b1000;
                    pb_data_we_way[miss_way_r] = 1'b1;
                    if (refill_was_upgr_r && !refill_promoted_r) begin
                        if (miss_for_sb_r) begin
                            pb_data_wstrb = {24'd0, sb_head_mask} << {sb_head_addr[4:3], 3'b000};
                            pb_data_wdata = {4{sb_head_wdata}};
                        end
                        else if (NO_SB && (cur_op_r == LSU_STORE)) begin
                            pb_data_wstrb = {24'd0, calc_dw_mask(cur_size_r, cur_addr_r[2:0])} << {cur_addr_r[4:3], 3'b000};
                            pb_data_wdata = {4{align_wdata_dw(cur_size_r, cur_addr_r[2:0], cur_wdata_r)}};
                        end
                        else if ((cur_op_r == LSU_SC) && res_valid_r) begin
                            pb_data_wstrb = 32'h0000_000f << {cur_addr_r[4:2], 2'b00};
                            pb_data_wdata = {8{cur_wdata_r[31:0]}};
                        end
                        else begin
                            pb_data_we_way = '0;
                        end
                    end
                    else begin
                        pb_data_wstrb = 32'hffff_ffff;
                        pb_data_wdata = line_buf_r;
                    end
                end

                DC_SB_LKUP: begin
                    if (!NO_SB) begin
                        pb_en  = 1'b1;
                        pb_idx = sb_idx;
                    end
                end

                DC_SB_WRITE: begin
                    if (!NO_SB) begin
                        pb_en  = 1'b1;
                        pb_idx = sb_idx;
                        if (sb_write_ok) begin
                            pb_tag_we[sb_wr_way_r]      = 4'b1000; // Byte 3 MESI_M
                            pb_tag_wdata                = {6'd0, MESI_M, 24'd0};
                            pb_data_we_way[sb_wr_way_r] = 1'b1;
                            pb_data_wstrb               = {24'd0, sb_head_mask} << {sb_head_addr[4:3], 3'b000};
                            pb_data_wdata               = {4{sb_head_wdata}};
                        end
                    end
                end

                DC_HALT_SCAN: begin
                    pb_en  = 1'b1;
                    pb_idx = halt_set_r;
                end

                DC_HALT_CAPTURE: begin
                    if (halt_dirty_hit) begin
                        pb_en                     = 1'b1;
                        pb_idx                    = halt_set_r;
                        pb_tag_we[halt_dirty_way] = 4'b1000; // Clear to MESI_I
                        pb_tag_wdata              = {6'd0, MESI_I, 24'd0};
                    end
                end

                default: begin
                end
            endcase
        end
    end

    // ---- Channel A Bus Request Signals ----
    always_comb begin
        bus_req_valid = 1'b0;
        bus_req_op    = VREQ_NONE;
        bus_req_addr  = 32'd0;
        bus_req_wdata = 256'd0;
        bus_req_mask  = 8'hff;

        case (dc_state)
            DC_WB_WAIT, DC_HALT_WB_WAIT: begin
                bus_req_valid = 1'b1;
                bus_req_op    = VREQ_WB;
                bus_req_addr  = wb_addr_r;
                bus_req_wdata = line_buf_r;
            end

            DC_REFILL_WAIT: begin
                bus_req_valid = 1'b1;
                bus_req_op    = miss_req_op_r;
                bus_req_addr  = {miss_addr_r[31:5], 5'd0};
            end

            DC_UNCACHED_WAIT: begin
                bus_req_valid       = 1'b1;
                bus_req_op          = (cur_op_r == LSU_STORE) ? VREQ_UNCACHED_WR : VREQ_UNCACHED_RD;
                bus_req_addr        = {cur_addr_r[31:3], 3'b000};
                bus_req_wdata[63:0] = align_wdata_dw(cur_size_r, cur_addr_r[2:0], cur_wdata_r);
                bus_req_mask        = calc_dw_mask(cur_size_r, cur_addr_r[2:0]);
            end

            default: begin
            end
        endcase
    end

    // ---- Snoop Outputs ----
    assign snoop_ack   = sn_ack_r;
    assign snoop_dirty = sn_dirty_r;
    assign snoop_data  = sn_data_r;

    // ---- Main Sequential Logic ----
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            dc_state           <= DC_RESET_CLEAR;
            clr_set_r          <= '0;
            core_waiting_sb_r  <= 1'b0;
            sn_state           <= SN_IDLE;
            sn_addr_r          <= 32'd0;
            sn_cmd_r           <= VSNOOP_NONE;
            sn_ack_r           <= 1'b0;
            sn_dirty_r         <= 1'b0;
            sn_data_r          <= '0;
            sn_hit_way_r       <= '0;
            sn_new_mesi_r      <= MESI_I;
            m1_valid_r         <= 1'b0;
            m1_is_store_done_r <= 1'b0;
            cur_op_r           <= LSU_LOAD;
            cur_size_r         <= SIZE_W;
            cur_uns_r          <= 1'b0;
            cur_amo_r          <= AMO_SWAP;
            cur_addr_r         <= 32'd0;
            cur_wdata_r        <= 64'd0;
            cur_is_ram_r       <= 1'b0;
            m1_sb_full_hit_r   <= 1'b0;
            m1_sb_conflict_r   <= 1'b0;
            m1_sb_fwd_r        <= 64'd0;
            wb_valid_r         <= 1'b0;
            wb_snooped_r       <= 1'b0;
            wb_addr_r          <= 32'd0;
            line_buf_r         <= '0;
            res_valid_r        <= 1'b0;
            res_addr_r         <= '0;
            lr_hold_cnt_r      <= 5'd0;
            miss_for_sb_r      <= 1'b0;
            miss_addr_r        <= 32'd0;
            miss_way_r         <= '0;
            miss_req_op_r      <= VREQ_NONE;
            miss_need_wb_r     <= 1'b0;
            refill_shared_r    <= 1'b0;
            refill_was_upgr_r  <= 1'b0;
            refill_promoted_r  <= 1'b0;
            amo_way_r          <= '0;
            amo_old_r          <= 32'd0;
            amo_new_r          <= 32'd0;
            amo_snooped_r      <= 1'b0;
            sb_wr_way_r        <= '0;
            sb_snooped_r       <= 1'b0;
            halt_set_r         <= '0;
            flushed_r          <= 1'b0;
            has_dirty_r        <= 1'b0;
            fence_clean_mode_r <= 1'b0;
            fence_clean_done_r <= 1'b0;
            slow_resp_valid_r  <= 1'b0;
            slow_resp_raw_r    <= 1'b0;
            slow_resp_rdata_r  <= 64'd0;
            slow_resp_error_r  <= 1'b0;
        end
        else begin
            slow_resp_valid_r <= 1'b0;
            slow_resp_raw_r   <= 1'b0;
            slow_resp_error_r <= 1'b0;
            sn_ack_r          <= 1'b0;

            if (lr_hold_cnt_r != 5'd0) begin
                lr_hold_cnt_r <= lr_hold_cnt_r - 5'd1;
            end
            if (cpu_lr_clear) begin
                res_valid_r   <= 1'b0;
                lr_hold_cnt_r <= 5'd0;
            end
            if (!cpu_fence) begin
                fence_clean_done_r <= 1'b0;
            end

            // ==== 1. Concurrent Snoop FSM ====
            case (sn_state)
                SN_IDLE: begin
                    if ((dc_state == DC_RESET_CLEAR) && snoop_valid && !sn_ack_r) begin
                        // Cache is completely invalid during reset clear: immediate clean miss ack!
                        sn_ack_r   <= 1'b1;
                        sn_dirty_r <= 1'b0;
                        sn_data_r  <= '0;
                        sn_state   <= SN_RESPOND;
                    end
                    else if (snoop_can_start) begin
                        sn_addr_r <= snoop_addr;
                        sn_cmd_r  <= snoop_cmd;
                        sn_state  <= SN_LOOKUP;
                    end
                end

                SN_LOOKUP: begin
                    sn_ack_r <= 1'b1;
                    if (wb_valid_r && !wb_snooped_r && (wb_addr_r[31:5] == sn_addr_r[31:5])) begin
                        sn_dirty_r   <= 1'b1;
                        sn_data_r    <= line_buf_r;
                        wb_snooped_r <= 1'b1;
                        sn_state     <= SN_RESPOND;
                    end
                    else if (sn_hit) begin
                        sn_dirty_r    <= (sn_hit_mesi == MESI_M);
                        sn_data_r     <= sn_hit_line;
                        sn_hit_way_r  <= sn_hit_way;
                        sn_new_mesi_r <= sn_lookup_new_mesi;
                        if (sn_cmd_r == VSNOOP_INV) begin
                            if (res_valid_r && (res_addr_r == sn_addr_r[31:5])) begin
                                res_valid_r   <= 1'b0;
                                lr_hold_cnt_r <= 5'd0;
                            end
                        end
                        if ((dc_state == DC_SB_WRITE) && (sn_addr_r[31:5] == sb_head_addr[31:5])) begin
                            sb_snooped_r <= 1'b1;
                        end
                        if ((dc_state == DC_AMO_READ) && (sn_addr_r[31:5] == cur_addr_r[31:5])) begin
                            amo_snooped_r <= 1'b1;
                        end
                        sn_state <= SN_WRITE_TAG;
                    end
                    else begin
                        sn_dirty_r <= 1'b0;
                        sn_data_r  <= '0;
                        sn_state   <= SN_RESPOND;
                    end
                end

                SN_WRITE_TAG: begin
                    // Port B wrote sn_new_mesi_r to u_tag[sn_hit_way_r] on this exact edge!
                    sn_state <= SN_IDLE;
                end

                SN_RESPOND: begin
                    sn_state <= SN_IDLE;
                end

                default: begin
                    sn_state <= SN_IDLE;
                end
            endcase

            // ==== 2. Fast Path M0 -> M1 Acceptance ====
            m1_valid_r         <= 1'b0;
            m1_is_store_done_r <= 1'b0;

            if (cpu_req_valid && cpu_req_ready) begin
                if (in_is_ram && (cpu_req_op == LSU_STORE) && !NO_SB && INSTANT_STORE_ACK) begin
                    // Store pushed into SB on this edge with 0-cycle core ack; leave cur_*_r/m1 untouched.
                end
                else begin
                    cur_op_r     <= cpu_req_op;
                    cur_size_r   <= cpu_req_size;
                    cur_uns_r    <= cpu_req_unsigned;
                    cur_amo_r    <= cpu_req_amo_op;
                    cur_addr_r   <= cpu_req_addr;
                    cur_wdata_r  <= cpu_req_wdata;
                    cur_is_ram_r <= in_is_ram;

                    if (in_is_ram && (cpu_req_op == LSU_LOAD)) begin
                        m1_valid_r         <= 1'b1;
                        m1_is_store_done_r <= 1'b0;
                        m1_sb_full_hit_r   <= in_sb_full_hit;
                        m1_sb_conflict_r   <= in_sb_conflict;
                        m1_sb_fwd_r        <= in_sb_fwd_data;
                    end
                    else if (in_is_ram && (cpu_req_op == LSU_STORE)) begin
                        if (NO_SB) begin
                            dc_state <= DC_SPECIAL_EVAL;
                        end
                        else begin
                            m1_valid_r         <= 1'b1;
                            m1_is_store_done_r <= 1'b1;
                        end
                    end
                    else begin
                        if (!sb_empty) begin
                            core_waiting_sb_r <= 1'b1;
                            dc_state          <= DC_WAIT_SB_DRAIN;
                        end
                        else if (!in_is_ram) begin
                            dc_state <= DC_UNCACHED_WAIT;
                        end
                        else begin
                            dc_state <= DC_SPECIAL_LKUP;
                        end
                    end
                end
            end

            // ==== 3. Main Cache / Reset / SB Drain / Halt FSM ====
            case (dc_state)
                    DC_RESET_CLEAR: begin
                        if (clr_set_r == IDX_W'(SETS - 1)) begin
                            dc_state <= DC_IDLE;
                        end
                        else begin
                            clr_set_r <= clr_set_r + IDX_W'(1);
                        end
                    end

                    DC_IDLE: begin
                        if (core_waiting_sb_r) begin
                            if (sb_empty) begin
                                core_waiting_sb_r <= 1'b0;
                                if (!cur_is_ram_r) begin
                                    dc_state <= DC_UNCACHED_WAIT;
                                end
                                else begin
                                    dc_state <= DC_SPECIAL_LKUP;
                                end
                            end
                            else begin
                                dc_state <= DC_SB_LKUP;
                            end
                        end
                        else if (cpu_halt && !m1_valid_r) begin
                            if (!sb_empty) begin
                                dc_state <= DC_SB_LKUP;
                            end
                            else if (!flushed_r) begin
                                if (!has_dirty_r) begin
                                    flushed_r <= 1'b1;
                                    dc_state  <= DC_HALT_DONE;
                                end
                                else begin
                                    fence_clean_mode_r <= 1'b0;
                                    halt_set_r         <= '0;
                                    dc_state           <= DC_HALT_SCAN;
                                end
                            end
                        end
                        else if (cpu_fence && cpu_fence_clean && !fence_clean_done_r &&
                                 sb_empty && !m1_valid_r && !wb_valid_r && !core_waiting_sb_r) begin
                            if (!has_dirty_r) begin
                                fence_clean_done_r <= 1'b1;
                            end
                            else begin
                                fence_clean_mode_r <= 1'b1;
                                halt_set_r         <= '0;
                                dc_state           <= DC_HALT_SCAN;
                            end
                        end
                        else if (!sb_empty && !(cpu_req_valid && cpu_req_ready && !in_is_ram) &&
                                 !(cpu_req_valid && cpu_req_ready && !(cpu_req_op inside {LSU_LOAD, LSU_STORE}))) begin
                            dc_state <= DC_SB_LKUP;
                        end
                    end

                    DC_WAIT_SB_DRAIN: begin
                        if (sb_empty) begin
                            core_waiting_sb_r <= 1'b0;
                            if (!cur_is_ram_r) begin
                                dc_state <= DC_UNCACHED_WAIT;
                            end
                            else begin
                                dc_state <= DC_SPECIAL_LKUP;
                            end
                        end
                        else begin
                            dc_state <= DC_SB_LKUP;
                        end
                    end

                    DC_SPECIAL_LKUP: begin
                        if (!special_lkup_wait_sn) begin
                            dc_state <= DC_SPECIAL_EVAL;
                        end
                    end

                    DC_SPECIAL_EVAL: begin
                        case (cur_op_r)
                            LSU_LOAD: begin
                                if (pa_hit) begin
                                    slow_resp_valid_r <= 1'b1;
                                    slow_resp_raw_r   <= 1'b1;
                                    slow_resp_rdata_r <= pa_hit_dw;
                                    dc_state          <= DC_IDLE;
                                end
                                else begin
                                    logic [WAY_W-1:0] vic;
                                    vic            = plru_pick_victim(plru_pa_bits, pa_way_mesi);
                                    miss_for_sb_r  <= 1'b0;
                                    miss_addr_r    <= cur_addr_r;
                                    miss_way_r     <= vic;
                                    miss_req_op_r  <= VREQ_GET_S;
                                    miss_need_wb_r <= (pa_way_mesi[vic] == MESI_M);
                                    dc_state       <= (pa_way_mesi[vic] == MESI_M) ? DC_EVICT_RD : DC_REFILL_WAIT;
                                end
                            end

                            LSU_STORE: begin
                                if (st_hit_write_now) begin
                                    // Register hit way & write Port A cleanly in DC_ST_WRITE (0 u_tag -> WEA!)
                                    amo_way_r <= pa_hit_way;
                                    dc_state  <= DC_ST_WRITE;
                                end
                                else if (sn_hits_pa_way) begin
                                    dc_state <= DC_SPECIAL_LKUP;
                                end
                                else if (pa_hit && (pa_hit_mesi == MESI_S)) begin
                                    miss_for_sb_r  <= 1'b0;
                                    miss_addr_r    <= cur_addr_r;
                                    miss_way_r     <= pa_hit_way;
                                    miss_req_op_r  <= VREQ_UPGR;
                                    miss_need_wb_r <= 1'b0;
                                    dc_state       <= DC_REFILL_WAIT;
                                end
                                else begin
                                    logic [WAY_W-1:0] vic;
                                    vic            = plru_pick_victim(plru_pa_bits, pa_way_mesi);
                                    miss_for_sb_r  <= 1'b0;
                                    miss_addr_r    <= cur_addr_r;
                                    miss_way_r     <= vic;
                                    miss_req_op_r  <= VREQ_GET_M;
                                    miss_need_wb_r <= (pa_way_mesi[vic] == MESI_M);
                                    dc_state       <= (pa_way_mesi[vic] == MESI_M) ? DC_EVICT_RD : DC_REFILL_WAIT;
                                end
                            end

                            LSU_LR: begin
                                if (pa_hit && !sn_hits_pa_way) begin
                                    res_valid_r       <= 1'b1;
                                    res_addr_r        <= cur_addr_r[31:5];
                                    lr_hold_cnt_r     <= 5'd16;
                                    slow_resp_valid_r <= 1'b1;
                                    slow_resp_rdata_r <= {32'd0, cur_addr_r[2] ? pa_hit_dw[63:32] : pa_hit_dw[31:0]};
                                    dc_state          <= DC_IDLE;
                                end
                                else if (sn_hits_pa_way) begin
                                    dc_state <= DC_SPECIAL_LKUP;
                                end
                                else begin
                                    logic [WAY_W-1:0] vic;
                                    vic            = plru_pick_victim(plru_pa_bits, pa_way_mesi);
                                    miss_for_sb_r  <= 1'b0;
                                    miss_addr_r    <= cur_addr_r;
                                    miss_way_r     <= vic;
                                    miss_req_op_r  <= VREQ_GET_M;
                                    miss_need_wb_r <= (pa_way_mesi[vic] == MESI_M);
                                    dc_state       <= (pa_way_mesi[vic] == MESI_M) ? DC_EVICT_RD : DC_REFILL_WAIT;
                                end
                            end

                            LSU_SC: begin
                                lr_hold_cnt_r <= 5'd0;
                                if (!res_valid_r || (res_addr_r != cur_addr_r[31:5]) || !pa_hit || sn_hits_pa_way) begin
                                    res_valid_r       <= 1'b0;
                                    slow_resp_valid_r <= 1'b1;
                                    slow_resp_rdata_r <= 64'd1; // SC fail
                                    dc_state          <= DC_IDLE;
                                end
                                else if ((pa_hit_mesi == MESI_E) || (pa_hit_mesi == MESI_M)) begin
                                    // Register hit way & complete SC write + resp=0 cleanly in DC_ST_WRITE!
                                    amo_way_r   <= pa_hit_way;
                                    res_valid_r <= 1'b0;
                                    dc_state    <= DC_ST_WRITE;
                                end
                                else begin
                                    miss_for_sb_r  <= 1'b0;
                                    miss_addr_r    <= cur_addr_r;
                                    miss_way_r     <= pa_hit_way;
                                    miss_req_op_r  <= VREQ_UPGR;
                                    miss_need_wb_r <= 1'b0;
                                    dc_state       <= DC_REFILL_WAIT;
                                end
                            end

                            LSU_AMO: begin
                                if (pa_hit && ((pa_hit_mesi == MESI_E) || (pa_hit_mesi == MESI_M)) && !sn_hits_pa_way) begin
                                    amo_way_r     <= pa_hit_way;
                                    amo_snooped_r <= 1'b0;
                                    dc_state      <= DC_AMO_READ;
                                end
                                else if (sn_hits_pa_way) begin
                                    dc_state <= DC_SPECIAL_LKUP;
                                end
                                else if (pa_hit && (pa_hit_mesi == MESI_S)) begin
                                    miss_for_sb_r  <= 1'b0;
                                    miss_addr_r    <= cur_addr_r;
                                    miss_way_r     <= pa_hit_way;
                                    miss_req_op_r  <= VREQ_UPGR;
                                    miss_need_wb_r <= 1'b0;
                                    dc_state       <= DC_REFILL_WAIT;
                                end
                                else begin
                                    logic [WAY_W-1:0] vic;
                                    vic            = plru_pick_victim(plru_pa_bits, pa_way_mesi);
                                    miss_for_sb_r  <= 1'b0;
                                    miss_addr_r    <= cur_addr_r;
                                    miss_way_r     <= vic;
                                    miss_req_op_r  <= VREQ_GET_M;
                                    miss_need_wb_r <= (pa_way_mesi[vic] == MESI_M);
                                    dc_state       <= (pa_way_mesi[vic] == MESI_M) ? DC_EVICT_RD : DC_REFILL_WAIT;
                                end
                            end

                            default: begin
                                dc_state <= DC_IDLE;
                            end
                        endcase
                    end

                    DC_EVICT_RD: begin
                        if (!sn_uses_port_b) begin
                            dc_state <= DC_EVICT_CAPTURE;
                        end
                    end

                    DC_EVICT_CAPTURE: begin
                        if (sn_uses_port_b) begin
                            // Snoop hijacked Port B: re-read victim safely
                            dc_state <= DC_EVICT_RD;
                        end
                        else if (evict_mesi == MESI_M) begin
                            wb_valid_r   <= 1'b1;
                            wb_snooped_r <= 1'b0;
                            wb_addr_r    <= {tag_b_rdata[miss_way_r][TAG_W-1:0], miss_addr_r[5 +: IDX_W], 5'd0};
                            line_buf_r   <= data_b_rdata[miss_way_r];
                            if (res_valid_r && (res_addr_r == {tag_b_rdata[miss_way_r][TAG_W-1:0], miss_addr_r[5 +: IDX_W]})) begin
                                res_valid_r   <= 1'b0;
                                lr_hold_cnt_r <= 5'd0;
                            end
                            dc_state <= DC_WB_WAIT;
                        end
                        else begin
                            dc_state <= DC_REFILL_WAIT;
                        end
                    end

                    DC_WB_WAIT: begin
                        if (bus_resp_valid) begin
                            wb_valid_r   <= 1'b0;
                            wb_snooped_r <= 1'b0;
                            dc_state     <= DC_REFILL_WAIT;
                        end
                    end

                    DC_REFILL_WAIT: begin
                        if (bus_resp_valid) begin
                            line_buf_r        <= bus_resp_data;
                            refill_shared_r   <= bus_resp_shared;
                            refill_was_upgr_r <= (miss_req_op_r == VREQ_UPGR);
                            refill_promoted_r <= bus_resp_refill;
                            dc_state          <= DC_REFILL_WRITE;
                        end
                    end

                    DC_REFILL_WRITE: begin
                        if (!sn_uses_port_b) begin
                            if (miss_for_sb_r) begin
                                if (refill_was_upgr_r && !refill_promoted_r) begin
                                    has_dirty_r <= 1'b1;
                                    dc_state    <= core_waiting_sb_r ? DC_WAIT_SB_DRAIN : DC_IDLE;
                                end
                                else begin
                                    // Clean refill written; write SB head on next cycle via DC_SB_WRITE
                                    sb_wr_way_r  <= miss_way_r;
                                    sb_snooped_r <= 1'b0;
                                    dc_state     <= DC_SB_WRITE;
                                end
                            end
                            else begin
                                case (cur_op_r)
                                    LSU_LOAD: begin
                                        slow_resp_valid_r <= 1'b1;
                                        slow_resp_raw_r   <= 1'b1;
                                        slow_resp_rdata_r <= line_buf_r[64*cur_addr_r[4:3] +: 64];
                                        dc_state          <= DC_IDLE;
                                    end

                                    LSU_STORE: begin
                                        if (refill_was_upgr_r && !refill_promoted_r) begin
                                            has_dirty_r       <= 1'b1;
                                            slow_resp_valid_r <= 1'b1;
                                            dc_state          <= DC_IDLE;
                                        end
                                        else begin
                                            dc_state <= DC_SPECIAL_LKUP;
                                        end
                                    end

                                    LSU_LR: begin
                                        res_valid_r       <= 1'b1;
                                        res_addr_r        <= cur_addr_r[31:5];
                                        lr_hold_cnt_r     <= 5'd16;
                                        slow_resp_valid_r <= 1'b1;
                                        slow_resp_rdata_r <= {32'd0, line_buf_r[32*cur_addr_r[4:2] +: 32]};
                                        dc_state          <= DC_IDLE;
                                    end

                                    LSU_SC: begin
                                        res_valid_r   <= 1'b0;
                                        lr_hold_cnt_r <= 5'd0;
                                        if (res_valid_r && !refill_promoted_r) begin
                                            has_dirty_r       <= 1'b1;
                                            slow_resp_valid_r <= 1'b1;
                                            slow_resp_rdata_r <= 64'd0; // SC success
                                        end
                                        else begin
                                            slow_resp_valid_r <= 1'b1;
                                            slow_resp_rdata_r <= 64'd1; // SC fail
                                        end
                                        dc_state <= DC_IDLE;
                                    end

                                    LSU_AMO: begin
                                        amo_way_r     <= miss_way_r;
                                        amo_snooped_r <= 1'b0;
                                        dc_state      <= DC_AMO_READ;
                                    end

                                    default: begin
                                        dc_state <= DC_IDLE;
                                    end
                                endcase
                            end
                        end
                    end

                    DC_AMO_READ: begin
                        if (!amo_snooped_r && !((sn_state == SN_LOOKUP) && (sn_addr_r[31:5] == cur_addr_r[31:5]))) begin
                            dc_state <= DC_AMO_LATCH;
                        end
                        else begin
                            dc_state <= DC_SPECIAL_LKUP;
                        end
                    end

                    DC_AMO_LATCH: begin
                        amo_old_r <= amo_live_old;
                        dc_state  <= DC_AMO_COMPUTE;
                    end

                    DC_AMO_COMPUTE: begin
                        amo_new_r <= amo_alu_new;
                        dc_state  <= DC_AMO_WRITE;
                    end

                    DC_ST_WRITE: begin
                        has_dirty_r <= 1'b1;
                        dc_state    <= DC_IDLE;
                    end

                    DC_AMO_WRITE: begin
                        has_dirty_r <= 1'b1;
                        if (res_valid_r && (res_addr_r == cur_addr_r[31:5])) begin
                            res_valid_r   <= 1'b0;
                            lr_hold_cnt_r <= 5'd0;
                        end
                        slow_resp_valid_r <= 1'b1;
                        slow_resp_rdata_r <= {32'd0, amo_old_r};
                        dc_state          <= DC_IDLE;
                    end

                    DC_UNCACHED_WAIT: begin
                        if (bus_resp_valid) begin
                            slow_resp_valid_r <= 1'b1;
                            slow_resp_raw_r   <= (cur_op_r != LSU_STORE);
                            slow_resp_error_r <= bus_resp_error;
                            slow_resp_rdata_r <= bus_resp_data[63:0];
                            dc_state          <= DC_IDLE;
                        end
                    end

                    DC_SB_LKUP: begin
                        if (!sn_uses_port_b) begin
                            dc_state <= DC_SB_EVAL;
                        end
                    end

                    DC_SB_EVAL: begin
                        if (sb_hit && ((sb_hit_mesi == MESI_E) || (sb_hit_mesi == MESI_M))) begin
                            sb_wr_way_r  <= sb_hit_way;
                            sb_snooped_r <= 1'b0;
                            dc_state     <= DC_SB_WRITE;
                        end
                        else if (sb_hit && (sb_hit_mesi == MESI_S)) begin
                            miss_for_sb_r  <= 1'b1;
                            miss_addr_r    <= sb_head_addr;
                            miss_way_r     <= sb_hit_way;
                            miss_req_op_r  <= VREQ_UPGR;
                            miss_need_wb_r <= 1'b0;
                            dc_state       <= DC_REFILL_WAIT;
                        end
                        else begin
                            logic [WAY_W-1:0] vic;
                            vic            = plru_pick_victim(plru_sb_bits, sb_way_mesi);
                            miss_for_sb_r  <= 1'b1;
                            miss_addr_r    <= sb_head_addr;
                            miss_way_r     <= vic;
                            miss_req_op_r  <= VREQ_GET_M;
                            miss_need_wb_r <= (sb_way_mesi[vic] == MESI_M);
                            dc_state       <= (sb_way_mesi[vic] == MESI_M) ? DC_EVICT_RD : DC_REFILL_WAIT;
                        end
                    end

                    DC_SB_WRITE: begin
                        if (!sn_uses_port_b) begin
                            if (sb_write_ok) begin
                                has_dirty_r <= 1'b1;
                                dc_state    <= core_waiting_sb_r ? DC_WAIT_SB_DRAIN : DC_IDLE;
                            end
                            else begin
                                dc_state <= DC_SB_LKUP;
                            end
                        end
                    end

                    DC_HALT_SCAN: begin
                        if (!sn_uses_port_b) begin
                            dc_state <= DC_HALT_CAPTURE;
                        end
                    end

                    DC_HALT_CAPTURE: begin
                        if (sn_uses_port_b) begin
                            dc_state <= DC_HALT_SCAN;
                        end
                        else if (halt_dirty_hit) begin
                            wb_valid_r   <= 1'b1;
                            wb_snooped_r <= 1'b0;
                            wb_addr_r    <= {tag_b_rdata[halt_dirty_way][TAG_W-1:0], halt_set_r, 5'd0};
                            line_buf_r   <= data_b_rdata[halt_dirty_way];
                            dc_state     <= DC_HALT_WB_WAIT;
                        end
                        else if (halt_set_r == IDX_W'(SETS - 1)) begin
                            has_dirty_r <= 1'b0;
                            if (fence_clean_mode_r) begin
                                fence_clean_mode_r <= 1'b0;
                                fence_clean_done_r <= cpu_fence;
                                dc_state           <= DC_IDLE;
                            end
                            else begin
                                flushed_r <= 1'b1;
                                dc_state  <= DC_HALT_DONE;
                            end
                        end
                        else begin
                            halt_set_r <= halt_set_r + IDX_W'(1);
                            dc_state   <= DC_HALT_SCAN;
                        end
                    end

                    DC_HALT_WB_WAIT: begin
                        if (bus_resp_valid) begin
                            wb_valid_r   <= 1'b0;
                            wb_snooped_r <= 1'b0;
                            dc_state     <= DC_HALT_SCAN;
                        end
                    end

                    DC_HALT_DONE: begin
                        flushed_r <= 1'b1;
                    end

                    default: begin
                        dc_state <= DC_IDLE;
                    end
            endcase

            // ==== 4. Handle M1 Load Miss or SB Conflict (overrides DC_IDLE cleanly!) ====
            if (m1_load_miss) begin
                if (m1_sb_conflict_r || (dc_state != DC_IDLE)) begin
                    core_waiting_sb_r <= 1'b1;
                    if (dc_state == DC_IDLE) begin
                        dc_state <= DC_WAIT_SB_DRAIN;
                    end
                end
                else begin
                    logic [WAY_W-1:0] vic;
                    vic            = plru_pick_victim(plru_pa_bits, pa_way_mesi);
                    miss_for_sb_r  <= 1'b0;
                    miss_addr_r    <= cur_addr_r;
                    miss_way_r     <= vic;
                    miss_req_op_r  <= VREQ_GET_S;
                    miss_need_wb_r <= (pa_way_mesi[vic] == MESI_M);
                    dc_state       <= (pa_way_mesi[vic] == MESI_M) ? DC_EVICT_RD : DC_REFILL_WAIT;
                end
            end
        end
    end
endmodule
