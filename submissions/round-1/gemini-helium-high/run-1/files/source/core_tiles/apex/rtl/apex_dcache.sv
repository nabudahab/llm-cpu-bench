`ifndef APEX_DCACHE_SV
`define APEX_DCACHE_SV
`include "riscv_pkg.vh"
`include "memory_map_pkg.vh"
`include "core_uarch_pkg.vh"

// True-Dual-Port BRAM-backed Write-Through L1 Data Cache with:
//  - Direct-mapped (WAYS=1) or 2-way set-associative (WAYS=2), 16-byte lines.
//  - Valid bits packed inside tag_mem BRAMs ({valid, tag}) and cleared by DC_INIT on reset.
//  - Replacement bits stored in distributed LUTRAM (no async reset).
//  - 8 byte-slice True-Dual-Port BRAMs per way (single-address UG901 template):
//      Port A = CPU lookup (presented in X, checked in M) or refill write.
//      Port B = zero-stall snoop tag lookup, peer invalidation, and own-commit byte write.
//  - FIFO Store Buffer (SB_DEPTH entries) with youngest-to-oldest per-byte forwarding.
//  - Snoop-during-refill kill (retries refill if a peer modifies the line in flight).
//  - Commit-ordered writes & atomics (LR/SC/AMO) through apex_ram global arbiter.
//  - Uncached passthrough for ROM/MMIO accesses.
module apex_dcache #(
    parameter int CACHE_KB = 32,
    parameter int WAYS     = 2,
    parameter int SB_DEPTH = 8,
    parameter int HART_ID  = 0
) (
    input  logic                         clk,
    input  logic                         n_rst,

    // X-stage request (starts synchronous BRAM read on rising edge into M)
    input  logic                         x_valid,
    input  logic                         x_write,
    input  logic                         x_amo,
    input  core_uarch_pkg::apex_amo_op_t x_amo_op,
    input  logic [2:0]                   x_funct3,
    input  logic [31:0]                  x_addr,
    input  logic [63:0]                  x_wdata,
    input  logic                         x_accept,    // X advances into M on this edge
    input  logic                         m_clear,     // Flush M slot (trap/mret/fence.i/wfi_resume)

    // M-stage status/response
    output logic                         m_ready,     // M access completed this cycle
    output logic [31:0]                  m_rdata,     // load/AMO/SC result (sign/zero extended for loads)
    output logic [63:0]                  m_rdata64,   // raw 64-bit load beat for FLD
    output logic                         m_fault,     // access fault
    output logic [31:0]                  m_fault_addr,
    output logic                         m_fault_is_store,

    // Fence interface (waits for SB empty and all snoops settled)
    input  logic                         fence_req,
    output logic                         fence_done,
    output logic                         drained,     // no pending stores/refills/atomics

    // Direct banked RAM read port
    output logic                         ram_rd_valid,
    output logic [31:0]                  ram_rd_addr,
    input  logic                         ram_rd_ready,
    input  logic                         ram_rd_resp_valid,
    input  logic [63:0]                  ram_rd_resp_data,

    // Global commit / atomic port
    output core_uarch_pkg::apex_commit_cmd_t ram_cm_cmd,
    output logic [31:0]                      ram_cm_addr,
    output logic [63:0]                      ram_cm_wdata,
    output logic [7:0]                       ram_cm_mask,
    output core_uarch_pkg::apex_amo_op_t     ram_cm_amo_op,
    input  logic                             ram_cm_ack,
    input  logic [31:0]                      ram_cm_rdata,

    // Snoop invalidation / commit-update broadcast from apex_ram
    input  logic                         snoop_inv_valid,
    input  logic [31:0]                  snoop_inv_addr,
    input  logic [7:0]                   snoop_inv_src_hart,
    input  logic                         snoop_inv_from_ext,
    input  logic [63:0]                  snoop_inv_wdata,
    input  logic [7:0]                   snoop_inv_mask,

    // Uncached ROM/MMIO port
    output logic                         uc_valid,
    output logic                         uc_write,
    output logic [31:0]                  uc_addr,
    output logic [63:0]                  uc_wdata,
    output logic [7:0]                   uc_mask,
    input  logic                         uc_ready,
    input  logic [63:0]                  uc_rdata,
    input  logic                         uc_error
);
    import core_uarch_pkg::*;
    import memory_map_pkg::*;

    localparam int DC_LINE_BYTES = 16;
    localparam int BEATS         = 2;
    localparam int SETS          = (CACHE_KB * 1024) / (DC_LINE_BYTES * WAYS);
    localparam int IDX_W         = $clog2(SETS);
    localparam int OFF_W         = 4;
    localparam int TAG_W         = 32 - IDX_W - OFF_W;
    localparam int TAG_ENTRY_W   = TAG_W + 1; // {valid, tag}
    localparam int SB_W          = $clog2(SB_DEPTH);

    // 1-bit replacement per set in distributed LUTRAM (no async reset).
    (* ram_style = "distributed" *) logic repl_mem [0:SETS-1];

    // Store buffer (shift-down FIFO: index 0 is always oldest; eliminates sb_head barrel mux)
    logic        sb_valid [0:SB_DEPTH-1];
    logic [31:3] sb_addr  [0:SB_DEPTH-1];
    logic [7:0]  sb_mask  [0:SB_DEPTH-1];
    logic [63:0] sb_data  [0:SB_DEPTH-1];
    logic [SB_W:0]   sb_count;
    logic            sb_empty;
    logic            sb_full;
    logic            sb_pop_pending; // ack received; wait 1 cycle for port-B write to finish

    assign sb_empty = !sb_valid[0];
    assign sb_full  = sb_valid[SB_DEPTH-1];

    // Port B snoop / own-commit pipeline (1-cycle BRAM tag read)
    logic                   snp_p_valid;
    logic [31:0]            snp_p_addr;
    logic                   snp_p_own;
    logic [63:0]            snp_p_wdata;
    logic [7:0]             snp_p_mask;
    logic [TAG_ENTRY_W-1:0] snp_raw_q [0:WAYS-1];
    logic [WAYS-1:0]        snp_val_mask_r; // 0 suppresses stale tag read when fill replaces set

    // M-stage latched request
    logic                   m_valid_r;
    logic                   m_write_r;
    logic                   m_amo_r;
    apex_amo_op_t           m_amo_op_r;
    logic [2:0]             m_funct3_r;
    logic [31:0]            m_addr_r;
    logic [31:0]            m_wdata_r;
    logic                   m_is_ram_r;
    logic                   m_is_rom_r;
    logic                   m_is_mmio_r;
    logic                   m_retry_r;      // re-read Port A after Port B collision
    logic                   m_val_mask_r;   // 0 suppresses m_raw_q valid bit on snoop hazard
    logic [TAG_ENTRY_W-1:0] m_raw_q [0:WAYS-1];
    logic [63:0]            m_dat_q [0:WAYS-1];
    logic [7:0]             m_mask_r;
    logic [63:0]            m_wbeat_r;

    // Refill / atomic / uncached FSM
    typedef enum logic [2:0] {
        DC_INIT,
        DC_IDLE,
        DC_FILL_WAIT_SB,
        DC_FILL_SEND,
        DC_FILL_WAIT,
        DC_FILL_COMMIT,
        DC_AMO_WAIT,
        DC_UC_WAIT
    } dc_state_t;
    dc_state_t state;

    logic [IDX_W-1:0] init_cnt;
    logic [31:0]      fill_addr;
    logic [IDX_W-1:0] fill_set;
    logic [TAG_W-1:0] fill_tag;
    logic             fill_way;
    logic             fill_beat;
    logic [63:0]      fill_buf [0:1];
    logic             fill_killed;
    logic             fill_done_r;
    logic [63:0]      fill_done_data_r;
    logic             amo_done_r;
    logic [31:0]      amo_data_r;
    logic             res_held_r; // mirrors local LR reservation for outside-RAM SC fast-fail
    logic             uc_done_r;
    logic [63:0]      uc_data_r;
    logic             uc_err_r;
    logic [1:0]       fence_settle_cnt;

    function automatic logic [7:0] make_mask(input logic [2:0] f3, input logic [2:0] off);
        case (f3[1:0])
            2'b00:   return 8'h01 << off;
            2'b01:   return 8'h03 << off;
            2'b10:   return 8'h0F << off;
            default: return 8'hFF; // 64-bit FSD
        endcase
    endfunction

    function automatic logic [63:0] make_wbeat(input logic [2:0] f3, input logic [2:0] off, input logic [63:0] val);
        logic [63:0] raw;
        if (f3[1:0] == 2'b11) begin
            return val;
        end
        raw = 64'd0;
        case (f3[1:0])
            2'b00:   raw = {56'd0, val[7:0]};
            2'b01:   raw = {48'd0, val[15:0]};
            default: raw = {32'd0, val[31:0]};
        endcase
        return raw << {off, 3'b000};
    endfunction

    function automatic logic [31:0] extract_load(input logic [63:0] beat, input logic [2:0] f3, input logic [2:0] off);
        logic [63:0] shifted;
        shifted = beat >> {off, 3'b000};
        case (f3)
            3'b000:  return {{24{shifted[7]}},  shifted[7:0]};   // LB
            3'b001:  return {{16{shifted[15]}}, shifted[15:0]};  // LH
            3'b010:  return shifted[31:0];                       // LW
            3'b100:  return {24'd0, shifted[7:0]};               // LBU
            3'b101:  return {16'd0, shifted[15:0]};              // LHU
            default: return shifted[31:0];
        endcase
    endfunction

    // Address classification (X stage)
    logic x_is_ram, x_is_rom, x_is_mmio;
    assign x_is_ram  = ((x_addr - RAM_BASE) < `PRISM_RAM_BYTES);
    assign x_is_rom  = ((x_addr - BOOT_ROM_BASE) < `PRISM_BOOT_ROM_BYTES);
    assign x_is_mmio = (x_addr >= MMIO_BASE) && (x_addr <= MMIO_LAST);

    // M-stage hit detection
    logic [IDX_W-1:0] m_idx;
    logic [TAG_W-1:0] m_tag;
    logic [WAYS-1:0]  m_way_hit;
    logic             m_cache_hit;
    logic [63:0]      m_cache_data;

    assign m_idx = m_addr_r[OFF_W + IDX_W - 1 : OFF_W];
    assign m_tag = m_addr_r[31 : OFF_W + IDX_W];

    always_comb begin
        m_way_hit    = '0;
        m_cache_data = 64'd0;
        for (int w = 0; w < WAYS; w++) begin
            if (m_val_mask_r && m_raw_q[w][TAG_W] && m_raw_q[w][TAG_W-1:0] == m_tag) begin
                m_way_hit[w] = 1'b1;
                m_cache_data = m_dat_q[w];
            end
        end
        m_cache_hit = |m_way_hit;
    end

    // Store buffer forwarding (oldest -> youngest so youngest overwrites)
    logic [7:0]  sb_hit_mask;
    logic [63:0] sb_fwd_data;
    logic        sb_line_conflict;

    always_comb begin
        sb_hit_mask      = 8'd0;
        sb_fwd_data      = 64'd0;
        sb_line_conflict = 1'b0;
        for (int k = 0; k < SB_DEPTH; k++) begin
            if (sb_valid[k]) begin
                if (sb_addr[k][31:4] == m_addr_r[31:4]) begin
                    sb_line_conflict = 1'b1;
                end
                if (sb_addr[k] == m_addr_r[31:3]) begin
                    for (int b = 0; b < 8; b++) begin
                        if (sb_mask[k][b]) begin
                            sb_hit_mask[b]        = 1'b1;
                            sb_fwd_data[8*b +: 8] = sb_data[k][8*b +: 8];
                        end
                    end
                end
            end
        end
    end

    logic sb_full_fwd;
    assign sb_full_fwd = ((sb_hit_mask & m_mask_r) == m_mask_r);

    logic [63:0] merged_load_beat;
    always_comb begin
        merged_load_beat = m_cache_data;
        for (int b = 0; b < 8; b++) begin
            if (sb_hit_mask[b]) begin
                merged_load_beat[8*b +: 8] = sb_fwd_data[8*b +: 8];
            end
        end
    end

    // Snoop port B match logic
    logic [IDX_W-1:0] snp_idx;
    logic [TAG_W-1:0] snp_tag;
    logic [WAYS-1:0]  snp_way_hit;
    logic             snp_now_peer;
    logic             snp_p_peer;
    logic             m_snp_block;
    assign snp_idx      = snp_p_addr[OFF_W + IDX_W - 1 : OFF_W];
    assign snp_tag      = snp_p_addr[31 : OFF_W + IDX_W];
    assign snp_now_peer = snoop_inv_valid &&
                          (snoop_inv_from_ext || (snoop_inv_src_hart != 8'(HART_ID)));
    assign snp_p_peer   = snp_p_valid && !snp_p_own;
    assign m_snp_block  = (snp_now_peer && (snoop_inv_addr[31:4] == m_addr_r[31:4])) ||
                          (snp_p_peer   && (snp_p_addr[31:4]     == m_addr_r[31:4]));

    always_comb begin
        snp_way_hit = '0;
        for (int w = 0; w < WAYS; w++) begin
            if (snp_val_mask_r[w] && snp_raw_q[w][TAG_W] && snp_raw_q[w][TAG_W-1:0] == snp_tag) begin
                snp_way_hit[w] = 1'b1;
            end
        end
    end

    logic snp_now_peer_hit_fill;
    logic snp_pipe_peer_hit_fill;
    assign snp_now_peer_hit_fill  = snp_now_peer && (snoop_inv_addr[31:4] == fill_addr[31:4]);
    assign snp_pipe_peer_hit_fill = snp_p_peer   && (snp_p_addr[31:4]     == fill_addr[31:4]);

    // M-stage completion logic
    logic m_is_store;
    assign m_is_store = m_write_r && !m_amo_r;

    always_comb begin
        m_ready          = 1'b0;
        m_rdata          = 32'd0;
        m_rdata64        = 64'd0;
        m_fault          = 1'b0;
        m_fault_addr     = m_addr_r;
        m_fault_is_store = m_write_r || (m_amo_r && (m_amo_op_r != AMO_LR));

        if (m_valid_r && (state != DC_INIT)) begin
            if (m_amo_r) begin
                if (!m_is_ram_r) begin
                    m_ready = 1'b1;
                    if ((m_amo_op_r == AMO_SC) && !res_held_r) begin
                        m_fault   = 1'b0;
                        m_rdata   = 32'd1;
                        m_rdata64 = {32'd0, 32'd1};
                    end
                    else begin
                        m_fault = 1'b1;
                    end
                end
                else if (amo_done_r) begin
                    m_ready   = 1'b1;
                    m_rdata   = amo_data_r;
                    m_rdata64 = {32'd0, amo_data_r};
                end
            end
            else if (m_is_ram_r) begin
                if (m_is_store) begin
                    if (!sb_full && state == DC_IDLE) begin
                        m_ready = 1'b1;
                    end
                end
                else begin
                    if (m_retry_r) begin
                        m_ready = 1'b0;
                    end
                    else if (sb_full_fwd && state == DC_IDLE) begin
                        m_ready   = 1'b1;
                        m_rdata   = extract_load(sb_fwd_data, m_funct3_r, m_addr_r[2:0]);
                        m_rdata64 = sb_fwd_data;
                    end
                    else if (m_cache_hit && !m_snp_block && state == DC_IDLE) begin
                        m_ready   = 1'b1;
                        m_rdata   = extract_load(merged_load_beat, m_funct3_r, m_addr_r[2:0]);
                        m_rdata64 = merged_load_beat;
                    end
                    else if (fill_done_r) begin
                        m_ready   = 1'b1;
                        m_rdata   = extract_load(fill_done_data_r, m_funct3_r, m_addr_r[2:0]);
                        m_rdata64 = fill_done_data_r;
                    end
                end
            end
            else if (m_is_mmio_r || (m_is_rom_r && !m_is_store)) begin
                if (uc_done_r) begin
                    m_ready   = 1'b1;
                    m_fault   = uc_err_r;
                    m_rdata   = extract_load(uc_data_r, m_funct3_r, m_addr_r[2:0]);
                    m_rdata64 = uc_data_r;
                end
            end
            else begin
                m_ready = 1'b1;
                m_fault = 1'b1;
            end
        end
    end

    // Explicit per-way True-Dual-Port BRAMs (single-address UG901 NO_CHANGE template).
    // tag_mem Port B is strictly read-only so arriving snoop_inv_valid lookups are never dropped.
    // Peer invalidations write tag_mem on Port A with priority: DC_INIT > peer_inv > fill > lookup.
    logic             do_fill_write;
    logic [WAYS-1:0]  peer_inv_hit;
    logic             any_peer_inv;
    logic             fill_inv_blocked;
    logic             x_own_portb_hazard;
    logic             m_own_portb_hazard;
    logic             x_peer_tag_hazard;
    logic             m_peer_tag_hazard;
    logic             do_lookup_read;
    logic [IDX_W-1:0] lookup_idx;
    logic             lookup_beat;
    logic [IDX_W-1:0] snoop_in_idx;

    assign snoop_in_idx       = snoop_inv_addr[OFF_W + IDX_W - 1 : OFF_W];
    assign do_fill_write      = (state == DC_FILL_WAIT) && ram_rd_resp_valid &&
                                !fill_killed && !snp_now_peer_hit_fill && !snp_pipe_peer_hit_fill;
    assign any_peer_inv       = |peer_inv_hit;
    assign fill_inv_blocked   = (state == DC_FILL_SEND) && (fill_beat == 1'b0) &&
                                peer_inv_hit[fill_way];
    assign x_own_portb_hazard = snp_p_valid && snp_p_own && (snp_p_addr[31:3] == x_addr[31:3]);
    assign m_own_portb_hazard = snp_p_valid && snp_p_own && (snp_p_addr[31:3] == m_addr_r[31:3]);
    assign x_peer_tag_hazard  = snp_p_peer && (snp_p_addr[31:4] == x_addr[31:4]);
    assign m_peer_tag_hazard  = snp_p_peer && (snp_p_addr[31:4] == m_addr_r[31:4]);
    assign do_lookup_read     = (state == DC_IDLE) && !any_peer_inv && (
                                    (x_accept && !x_own_portb_hazard && !x_peer_tag_hazard) ||
                                    (m_retry_r && !m_own_portb_hazard && !m_peer_tag_hazard && !do_fill_write)
                                );
    assign lookup_idx         = x_accept ? x_addr[OFF_W + IDX_W - 1 : OFF_W] : m_idx;
    assign lookup_beat        = x_accept ? x_addr[3] : m_addr_r[3];

    logic [WAYS-1:0] tag_inv_fill_vec;
    logic [WAYS-1:0] tag_set_fill_vec;

    for (genvar w = 0; w < WAYS; w++) begin : g_way
        (* ram_style = "block" *) logic [TAG_ENTRY_W-1:0] tag_mem [0:SETS-1];
        logic [63:0]            way_dat_q;
        logic                   tag_inv_fill_w;
        logic                   tag_set_fill_w;
        logic                   tag_set_commit_w;
        logic                   tag_we_a;
        logic                   tag_en_a;
        logic [IDX_W-1:0]       tag_addr_a;
        logic [TAG_ENTRY_W-1:0] tag_wdata_a;
        logic                   tag_en_b;
        logic                   data_we_w;
        logic                   data_en_w;
        logic [IDX_W:0]         data_addr_a;
        logic [IDX_W:0]         data_addr_b;
        logic                   snp_we_w;
        logic                   fill_busy_w;

        assign m_dat_q[w]          = way_dat_q;
        assign fill_busy_w         = (state inside {DC_FILL_SEND, DC_FILL_WAIT, DC_FILL_COMMIT}) &&
                                     (fill_way == 1'(w)) && (fill_set == snp_idx);
        assign peer_inv_hit[w]     = snp_p_valid && !snp_p_own && snp_way_hit[w] && !fill_busy_w &&
                                     (state != DC_INIT);
        assign tag_inv_fill_w      = (state == DC_FILL_SEND) && (fill_way == 1'(w)) &&
                                     (fill_beat == 1'b0) && !peer_inv_hit[w];
        assign tag_set_commit_w    = (state == DC_FILL_COMMIT) && (fill_way == 1'(w)) &&
                                     !snp_now_peer_hit_fill && !snp_pipe_peer_hit_fill &&
                                     !peer_inv_hit[w];
        assign tag_set_fill_w      = (do_fill_write && (fill_way == 1'(w)) && (fill_beat == 1'b1) &&
                                      !peer_inv_hit[w]) || tag_set_commit_w;
        assign tag_inv_fill_vec[w] = tag_inv_fill_w;
        assign tag_set_fill_vec[w] = tag_set_fill_w;

        assign tag_we_a    = (state == DC_INIT) || peer_inv_hit[w] || tag_inv_fill_w || tag_set_fill_w;
        assign tag_en_a    = tag_we_a || do_lookup_read;
        assign tag_addr_a  = (state == DC_INIT) ? init_cnt :
                             peer_inv_hit[w]    ? snp_idx :
                             ((tag_inv_fill_w || tag_set_fill_w) ? fill_set : lookup_idx);
        assign tag_wdata_a = (peer_inv_hit[w] || (state == DC_INIT) || tag_inv_fill_w) ? '0 :
                             {1'b1, fill_tag};

        // Port B is strictly read-only for arriving snoop_inv_valid broadcasts.
        assign tag_en_b = snoop_inv_valid && (state != DC_INIT);

        assign data_we_w   = do_fill_write && (fill_way == 1'(w));
        assign data_en_w   = data_we_w || do_lookup_read;
        assign data_addr_a = data_we_w ? {fill_set, fill_beat} : {lookup_idx, lookup_beat};
        assign data_addr_b = {snp_idx, snp_p_addr[3]};
        assign snp_we_w    = snp_p_valid && snp_p_own && snp_way_hit[w] && !fill_busy_w;

        always_ff @(posedge clk) begin
            if (tag_en_a) begin
                if (tag_we_a) begin
                    tag_mem[tag_addr_a] <= tag_wdata_a;
                end
                else begin
                    m_raw_q[w] <= tag_mem[tag_addr_a];
                end
            end
        end

        always_ff @(posedge clk) begin
            if (tag_en_b) begin
                snp_raw_q[w] <= tag_mem[snoop_in_idx];
            end
        end

        for (genvar b = 0; b < 8; b++) begin : g_byte
            (* ram_style = "block" *) logic [7:0] data_mem [0:SETS*BEATS-1];
            logic [7:0] byte_q;

            always_ff @(posedge clk) begin
                if (data_en_w) begin
                    if (data_we_w) begin
                        data_mem[data_addr_a] <= ram_rd_resp_data[8*b +: 8];
                    end
                    else begin
                        byte_q <= data_mem[data_addr_a];
                    end
                end
            end

            always_ff @(posedge clk) begin
                if (snp_we_w && snp_p_mask[b]) begin
                    data_mem[data_addr_b] <= snp_p_wdata[8*b +: 8];
                end
            end

            assign way_dat_q[8*b +: 8] = byte_q;
        end
    end

    // Distributed LUTRAM replacement bit update (no async reset).
    always_ff @(posedge clk) begin
        if (state == DC_INIT) begin
            repl_mem[init_cnt] <= 1'b0;
        end
        else if (WAYS == 2 && state == DC_IDLE && x_accept &&
                 m_valid_r && !m_amo_r && m_is_ram_r && !m_is_store && m_cache_hit) begin
            repl_mem[m_idx] <= m_way_hit[0];
        end
        else if (WAYS == 2 && (
                 (do_fill_write && (fill_beat == 1'b1) && !peer_inv_hit[fill_way]) ||
                 ((state == DC_FILL_COMMIT) && !snp_now_peer_hit_fill && !snp_pipe_peer_hit_fill && !peer_inv_hit[fill_way]))) begin
            repl_mem[fill_set] <= ~fill_way;
        end
    end

    // Commit arbiter interface (SB drain takes priority when idle; AMO after SB drains)
    always_comb begin
        ram_cm_cmd    = COMMIT_IDLE;
        ram_cm_addr   = 32'd0;
        ram_cm_wdata  = 64'd0;
        ram_cm_mask   = 8'd0;
        ram_cm_amo_op = AMO_NONE;

        if (state != DC_INIT) begin
            if (!sb_empty && !sb_pop_pending && !ram_cm_ack) begin
                ram_cm_cmd   = COMMIT_WRITE;
                ram_cm_addr  = {sb_addr[0], 3'b000};
                ram_cm_wdata = sb_data[0];
                ram_cm_mask  = sb_mask[0];
            end
            else if (state == DC_AMO_WAIT && sb_empty && !sb_pop_pending && !ram_cm_ack) begin
                ram_cm_cmd    = COMMIT_ATOMIC;
                ram_cm_addr   = m_addr_r;
                ram_cm_wdata  = {32'd0, m_wdata_r};
                ram_cm_mask   = 8'h0F;
                ram_cm_amo_op = m_amo_op_r;
            end
        end
    end

    // ram_rd_valid depends only on state so Port B snoop tag reads never cross into apex_ram.
    // Any peer invalidation matching fill_addr during DC_FILL_SEND latches fill_killed and retries.
    assign ram_rd_valid = (state == DC_FILL_SEND);
    assign ram_rd_addr  = {fill_addr[31:4], fill_beat, 3'b000};

    assign uc_valid = (state == DC_UC_WAIT);
    assign uc_write = m_is_store;
    assign uc_addr  = {m_addr_r[31:3], 3'b000};
    assign uc_wdata = m_wbeat_r;
    assign uc_mask  = m_mask_r;

    assign drained    = (state == DC_IDLE) && sb_empty && !sb_pop_pending && !snp_p_valid;
    assign fence_done = fence_req && drained && (fence_settle_cnt == 2'd0);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state            <= DC_INIT;
            init_cnt         <= '0;
            m_valid_r        <= 1'b0;
            m_write_r        <= 1'b0;
            m_amo_r          <= 1'b0;
            m_amo_op_r       <= AMO_NONE;
            m_funct3_r       <= 3'd0;
            m_addr_r         <= 32'd0;
            m_wdata_r        <= 32'd0;
            m_is_ram_r       <= 1'b0;
            m_is_rom_r       <= 1'b0;
            m_is_mmio_r      <= 1'b0;
            m_retry_r        <= 1'b0;
            m_val_mask_r     <= 1'b0;
            m_mask_r         <= 8'd0;
            m_wbeat_r        <= 64'd0;
            sb_count         <= '0;
            sb_pop_pending   <= 1'b0;
            snp_p_valid      <= 1'b0;
            snp_p_addr       <= 32'd0;
            snp_p_own        <= 1'b0;
            snp_p_wdata      <= 64'd0;
            snp_p_mask       <= 8'd0;
            snp_val_mask_r   <= '0;
            fill_addr        <= 32'd0;
            fill_set         <= '0;
            fill_tag         <= '0;
            fill_way         <= 1'b0;
            fill_beat        <= 1'b0;
            fill_buf[0]      <= 64'd0;
            fill_buf[1]      <= 64'd0;
            fill_killed      <= 1'b0;
            fill_done_r      <= 1'b0;
            fill_done_data_r <= 64'd0;
            amo_done_r       <= 1'b0;
            amo_data_r       <= 32'd0;
            res_held_r       <= 1'b0;
            uc_done_r        <= 1'b0;
            uc_data_r        <= 64'd0;
            uc_err_r         <= 1'b0;
            fence_settle_cnt <= 2'd0;
            for (int i = 0; i < SB_DEPTH; i++) begin
                sb_valid[i] <= 1'b0;
                sb_addr[i]  <= '0;
                sb_mask[i]  <= 8'd0;
                sb_data[i]  <= 64'd0;
            end
        end
        else begin
            // Snoop pipeline stage 1: capture broadcast (defer if Port B just wrote peer invalidation)
            snp_p_valid <= snoop_inv_valid && (state != DC_INIT);
            snp_p_addr  <= snoop_inv_addr;
            snp_p_own   <= snoop_inv_valid && !snoop_inv_from_ext && (snoop_inv_src_hart == 8'(HART_ID));
            snp_p_wdata <= snoop_inv_wdata;
            snp_p_mask  <= snoop_inv_mask;
            for (int w = 0; w < WAYS; w++) begin
                // Mask valid when Port A writes the same set Port B is reading on this edge.
                if ((peer_inv_hit[w] && (snoop_in_idx == snp_idx)) ||
                    (tag_set_fill_vec[w] && (snoop_in_idx == fill_set)) ||
                    (tag_inv_fill_vec[w] && (snoop_in_idx == fill_set))) begin
                    snp_val_mask_r[w] <= 1'b0;
                end
                else begin
                    snp_val_mask_r[w] <= 1'b1;
                end
            end

            // Fence settle counter
            if (state == DC_INIT || !sb_empty || sb_pop_pending || snoop_inv_valid || snp_p_valid) begin
                fence_settle_cnt <= 2'd2;
            end
            else if (fence_settle_cnt != 2'd0) begin
                fence_settle_cnt <= fence_settle_cnt - 2'd1;
            end

            // SB shift-down push / pop tracking (index 0 is always oldest)
            begin
                logic            do_sb_push;
                logic            do_sb_pop;
                logic [SB_W-1:0] sb_push_idx;
                do_sb_push  = m_valid_r && m_is_ram_r && m_is_store && m_ready && x_accept;
                do_sb_pop   = sb_pop_pending;
                sb_push_idx = do_sb_pop ? SB_W'(sb_count - (SB_W+1)'(1)) : SB_W'(sb_count);

                if (do_sb_pop) begin
                    sb_pop_pending <= 1'b0;
                    for (int i = 0; i < SB_DEPTH - 1; i++) begin
                        sb_valid[i] <= sb_valid[i + 1];
                        sb_addr[i]  <= sb_addr[i + 1];
                        sb_mask[i]  <= sb_mask[i + 1];
                        sb_data[i]  <= sb_data[i + 1];
                    end
                    sb_valid[SB_DEPTH - 1] <= 1'b0;
                end
                else if (!sb_empty && ram_cm_ack) begin
                    sb_pop_pending <= 1'b1;
                end

                if (do_sb_push) begin
                    sb_valid[sb_push_idx] <= 1'b1;
                    sb_addr[sb_push_idx]  <= m_addr_r[31:3];
                    sb_mask[sb_push_idx]  <= m_mask_r;
                    sb_data[sb_push_idx]  <= m_wbeat_r;
                end

                sb_count <= sb_count + (do_sb_push ? (SB_W+1)'(1) : (SB_W+1)'(0))
                                     - (do_sb_pop  ? (SB_W+1)'(1) : (SB_W+1)'(0));
            end

            // Track refill invalidations
            if (state inside {DC_FILL_SEND, DC_FILL_WAIT} && (snp_now_peer_hit_fill || snp_pipe_peer_hit_fill)) begin
                fill_killed <= 1'b1;
            end

            // Track local LR/SC reservation mirror for outside-RAM SC semantics.
            if (m_valid_r && m_amo_r && m_ready && (x_accept || m_clear)) begin
                if (m_is_ram_r && (m_amo_op_r == AMO_LR) && !m_fault) begin
                    res_held_r <= 1'b1;
                end
                else if (m_amo_op_r == AMO_SC) begin
                    res_held_r <= 1'b0;
                end
            end

            if (state == DC_INIT) begin
                if (init_cnt == IDX_W'(SETS - 1)) begin
                    init_cnt <= '0;
                    state    <= DC_IDLE;
                end
                else begin
                    init_cnt <= init_cnt + IDX_W'(1);
                end
            end
            else if (m_clear) begin
                m_valid_r    <= 1'b0;
                m_retry_r    <= 1'b0;
                m_val_mask_r <= 1'b0;
                fill_done_r  <= 1'b0;
                amo_done_r   <= 1'b0;
                uc_done_r    <= 1'b0;
                if (state == DC_FILL_COMMIT) begin
                    state <= DC_IDLE;
                end
            end
            else if (x_accept) begin
                m_valid_r    <= x_valid;
                m_write_r    <= x_write;
                m_amo_r      <= x_amo;
                m_amo_op_r   <= x_amo_op;
                m_funct3_r   <= x_funct3;
                m_addr_r     <= x_addr;
                m_wdata_r    <= x_wdata[31:0];
                m_is_ram_r   <= x_is_ram;
                m_is_rom_r   <= x_is_rom;
                m_is_mmio_r  <= x_is_mmio;
                m_mask_r     <= make_mask(x_funct3, x_addr[2:0]);
                m_wbeat_r    <= make_wbeat(x_funct3, x_addr[2:0], x_wdata);
                m_retry_r    <= x_valid && x_is_ram && !x_write && !x_amo &&
                                (x_own_portb_hazard || x_peer_tag_hazard || any_peer_inv);
                m_val_mask_r <= !(x_peer_tag_hazard ||
                                  (snp_now_peer && snoop_inv_addr[31:4] == x_addr[31:4]) ||
                                  x_own_portb_hazard || any_peer_inv);
                fill_done_r  <= 1'b0;
                amo_done_r   <= 1'b0;
                uc_done_r    <= 1'b0;
                state        <= DC_IDLE;
            end
            else begin
                case (state)
                    DC_IDLE: begin
                        if (m_retry_r) begin
                            if (!m_own_portb_hazard && !m_peer_tag_hazard && !do_fill_write && !any_peer_inv) begin
                                m_retry_r    <= 1'b0;
                                m_val_mask_r <= !(snp_now_peer && snoop_inv_addr[31:4] == m_addr_r[31:4]);
                            end
                        end
                        else if (m_valid_r && !m_ready) begin
                            if (m_amo_r && m_is_ram_r) begin
                                state <= DC_AMO_WAIT;
                            end
                            else if (m_is_ram_r && !m_is_store && (!m_cache_hit || m_snp_block) && !sb_full_fwd) begin
                                logic chosen_way;
                                chosen_way  = (WAYS == 2) ? repl_mem[m_idx] : 1'b0;
                                fill_addr   <= m_addr_r;
                                fill_set    <= m_idx;
                                fill_tag    <= m_tag;
                                fill_way    <= chosen_way;
                                fill_beat   <= 1'b0;
                                fill_killed <= 1'b0;
                                if (sb_line_conflict || sb_pop_pending || (snp_p_valid && snp_p_own)) begin
                                    state <= DC_FILL_WAIT_SB;
                                end
                                else begin
                                    state <= DC_FILL_SEND;
                                end
                            end
                            else if (m_is_mmio_r || (m_is_rom_r && !m_is_store)) begin
                                state <= DC_UC_WAIT;
                            end
                        end
                    end

                    DC_FILL_WAIT_SB: begin
                        if (!sb_line_conflict && !sb_pop_pending && !(snp_p_valid && snp_p_own)) begin
                            fill_killed <= 1'b0;
                            state       <= DC_FILL_SEND;
                        end
                    end

                    DC_FILL_SEND: begin
                        if (ram_rd_ready) begin
                            state <= DC_FILL_WAIT;
                        end
                    end

                    DC_FILL_WAIT: begin
                        if (ram_rd_resp_valid) begin
                            fill_buf[fill_beat] <= ram_rd_resp_data;
                            if (fill_beat == 1'b1) begin
                                if (fill_killed || snp_now_peer_hit_fill || snp_pipe_peer_hit_fill) begin
                                    fill_beat   <= 1'b0;
                                    fill_killed <= 1'b0;
                                    state       <= DC_FILL_WAIT_SB;
                                end
                                else if (peer_inv_hit[fill_way]) begin
                                    fill_done_data_r <= fill_addr[3] ? ram_rd_resp_data : fill_buf[0];
                                    state            <= DC_FILL_COMMIT;
                                end
                                else begin
                                    fill_done_r      <= 1'b1;
                                    fill_done_data_r <= fill_addr[3] ? ram_rd_resp_data : fill_buf[0];
                                    state            <= DC_IDLE;
                                end
                            end
                            else begin
                                fill_beat <= 1'b1;
                                state     <= DC_FILL_SEND;
                            end
                        end
                    end

                    DC_FILL_COMMIT: begin
                        if (snp_now_peer_hit_fill || snp_pipe_peer_hit_fill) begin
                            fill_beat   <= 1'b0;
                            fill_killed <= 1'b0;
                            state       <= DC_FILL_WAIT_SB;
                        end
                        else if (!peer_inv_hit[fill_way]) begin
                            fill_done_r <= 1'b1;
                            state       <= DC_IDLE;
                        end
                    end

                    DC_AMO_WAIT: begin
                        if (sb_empty && !sb_pop_pending && ram_cm_ack) begin
                            amo_done_r <= 1'b1;
                            amo_data_r <= ram_cm_rdata;
                            state      <= DC_IDLE;
                        end
                    end

                    DC_UC_WAIT: begin
                        if (uc_ready) begin
                            uc_done_r <= 1'b1;
                            uc_data_r <= uc_rdata;
                            uc_err_r  <= uc_error;
                            state     <= DC_IDLE;
                        end
                    end

                    default: state <= DC_IDLE;
                endcase
            end
        end
    end
endmodule
`endif
