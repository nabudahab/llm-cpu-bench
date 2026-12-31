`ifndef DIR_MESH_BUS_SV
`define DIR_MESH_BUS_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "coherence_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "mmio_if.vh"

// Full-map exact 256-bit MESI Directory Fabric for up to 16 coherent tiles.
// Tracks exact sharer bitvector + exclusive/dirty ownership for every 32-byte
// line of installed RAM in 3 BRAM36s (zero broadcast snooping on private or
// read-shared misses!). Supports:
// - Single-cycle 256-bit RAM fills/writebacks when wide_ram_en=1 (bram_wide)
// - Automatic 4-beat 64-bit ramif fallback when wide_ram_en=0 (standalone cpu)
// - Coherent I-cache fills (automatically snoops dirty D-cache owner for SMC)
// - Line locks for RV32A LR/SC/AMO atomicity across harts
// - Non-allocating uncached ROM/MMIO beats and peripheral bus masters
module dir_mesh_bus #(
    parameter int NUM_TILES   = 1,
    parameter int NUM_MASTERS = 0,
    localparam int MASTER_PORTS = (NUM_MASTERS > 0) ? NUM_MASTERS : 1
) (
    input  logic clk,
    input  logic n_rst,
    cache_fabric_if.fabric cache_bus[NUM_TILES],
    coherent_bus_if.bus    coherent[NUM_TILES],
    mmio_if.device         masters[MASTER_PORTS],
    memory_port_if.requester ramif,
    // Optional direct 256-bit wide RAM port (connected by system.sv to bram_wide)
    input  logic         wide_ram_en,
    output logic         wide_ram_req,
    output logic         wide_ram_write,
    output logic [26:0]  wide_ram_addr,
    output logic [255:0] wide_ram_wdata,
    output logic [31:0]  wide_ram_wstrb,
    input  logic         wide_ram_ready,
    input  logic         wide_ram_rvalid,
    input  logic [255:0] wide_ram_rdata
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import coherence_pkg::*;

    localparam int TILE_W    = (NUM_TILES > 1) ? $clog2(NUM_TILES) : 1;
    localparam int DIR_LINES = soc_config_pkg::RAM_BYTES / 32;
    localparam int DIR_AW    = (DIR_LINES > 1) ? $clog2(DIR_LINES) : 1;
    // Entry: {gen(8), owned(1), owner(TILE_W), sharers(NUM_TILES)} -> 4 RAMB36 for 8192 lines
    localparam int GEN_W     = 8;
    localparam int DIR_W     = GEN_W + 1 + TILE_W + NUM_TILES;
    localparam int N_REQ     = 2 * NUM_TILES + NUM_MASTERS;
    localparam int REQ_W     = (N_REQ > 1) ? $clog2(N_REQ) : 1;

    typedef struct packed {
        logic [GEN_W-1:0]     gen;
        logic                 owned;   // 1 = single owner may hold E or M
        logic [TILE_W-1:0]    owner;
        logic [NUM_TILES-1:0] sharers; // bitmask of tiles holding line
    } dir_entry_t;

    // Full-map directory BRAM (zero FF valid arrays; generation tag gives 1-cycle reset!).
    (* ram_style = "block" *) logic [DIR_W-1:0] dir_ram [0:DIR_LINES-1];

`ifndef SYNTHESIS
    initial begin
        for (int i = 0; i < DIR_LINES; i++) begin
            dir_ram[i] = '0;
        end
    end
`endif

    // Generation counter persists across resets (advanced once per reset release) so all
    // 8192 BRAM entries become invalid in 1 clock cycle without an 8192-bit FF array!
    logic [GEN_W-1:0] dir_gen = '0;
    logic             dir_gen_bumped = 1'b0;
    logic             dir_scrub_active = 1'b0;
    logic [DIR_AW-1:0] dir_scrub_idx = '0;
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
            if (!dir_gen_bumped) begin
                dir_gen_bumped <= 1'b1;
                if (dir_gen == {GEN_W{1'b1}}) begin
                    dir_gen          <= GEN_W'(1);
                    dir_scrub_active <= 1'b1;
                    dir_scrub_idx    <= '0;
                end
                else begin
                    dir_gen <= dir_gen + GEN_W'(1);
                end
            end
        end
        else begin
            dir_gen_bumped <= 1'b0;
            if (dir_scrub_active) begin
                if (dir_scrub_idx == DIR_AW'(DIR_LINES - 1)) begin
                    dir_scrub_active <= 1'b0;
                end
                else begin
                    dir_scrub_idx <= dir_scrub_idx + DIR_AW'(1);
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Unpack interface arrays into plain signals for clean indexed access
    // -------------------------------------------------------------------------
    logic [NUM_TILES-1:0]    t_iread;
    word_t                   t_iaddr [0:NUM_TILES-1];
    logic [NUM_TILES-1:0]    t_dread;
    logic [NUM_TILES-1:0]    t_dwrite;
    word_t                   t_daddr [0:NUM_TILES-1];
    beat_t                   t_dwdata [0:NUM_TILES-1];
    byte_mask_t              t_dmask [0:NUM_TILES-1];
    coherent_request_t       t_creq [0:NUM_TILES-1];
    snoop_response_t         t_sresp [0:NUM_TILES-1];
    beat_t [3:0]             t_sline [0:NUM_TILES-1];
    beat_t [3:0]             t_wwdata [0:NUM_TILES-1];
    logic [NUM_TILES-1:0]    t_lock;
    word_t                   t_laddr [0:NUM_TILES-1];

    logic [MASTER_PORTS-1:0] m_valid;
    logic [MASTER_PORTS-1:0] m_write;
    word_t                   m_addr [0:MASTER_PORTS-1];
    beat_t                   m_wdata [0:MASTER_PORTS-1];
    byte_mask_t              m_be [0:MASTER_PORTS-1];

    // Outputs driven per tile / master.
    logic [NUM_TILES-1:0]    o_iwait;
    logic [NUM_TILES-1:0]    o_ierr;
    beat_t                   o_idata [0:NUM_TILES-1];
    logic [NUM_TILES-1:0]    o_wivalid;
    beat_t [3:0]             o_wiline [0:NUM_TILES-1];
    logic [NUM_TILES-1:0]    o_dwait;
    logic [NUM_TILES-1:0]    o_derr;
    beat_t                   o_ddata [0:NUM_TILES-1];
    logic [NUM_TILES-1:0]    o_wdvalid;
    beat_t [3:0]             o_wdrdata [0:NUM_TILES-1];
    logic [NUM_TILES-1:0]    o_shared;
    logic [NUM_TILES-1:0]    o_uwait;
    logic [NUM_TILES-1:0]    o_lwait;
    snoop_command_t          o_scmd [0:NUM_TILES-1];
    word_t                   o_saddr [0:NUM_TILES-1];

    logic [MASTER_PORTS-1:0] o_mready;
    logic [MASTER_PORTS-1:0] o_merr;
    beat_t                   o_mrdata [0:MASTER_PORTS-1];

    for (genvar t = 0; t < NUM_TILES; t++) begin : gen_unpack_tiles
        assign t_iread[t]  = cache_bus[t].instruction_read;
        assign t_iaddr[t]  = cache_bus[t].instruction_address;
        assign t_dread[t]  = cache_bus[t].data_read;
        assign t_dwrite[t] = cache_bus[t].data_write;
        assign t_daddr[t]  = cache_bus[t].data_address;
        assign t_dwdata[t] = cache_bus[t].data_write_data;
        assign t_dmask[t]  = cache_bus[t].data_mask;
        assign t_creq[t]   = coherent[t].request;
        assign t_sresp[t]  = coherent[t].snoop_response;
        assign t_sline[t]  = coherent[t].snoop_line;
        assign t_wwdata[t] = coherent[t].wide_data_wdata;
        assign t_lock[t]   = coherent[t].lock;
        assign t_laddr[t]  = coherent[t].lock_address;

        assign cache_bus[t].instruction_wait  = o_iwait[t];
        assign cache_bus[t].instruction_error = o_ierr[t];
        assign cache_bus[t].instruction_data  = o_idata[t];
        assign cache_bus[t].data_wait         = o_dwait[t];
        assign cache_bus[t].data_error        = o_derr[t];
        assign cache_bus[t].data_read_data    = o_ddata[t];
        assign coherent[t].shared             = o_shared[t];
        assign coherent[t].upgrade_wait       = o_uwait[t];
        assign coherent[t].lock_wait          = o_lwait[t];
        assign coherent[t].snoop_command      = o_scmd[t];
        assign coherent[t].snoop_address      = o_saddr[t];
        assign coherent[t].wide_inst_valid    = o_wivalid[t];
        assign coherent[t].wide_inst_line     = o_wiline[t];
        assign coherent[t].wide_data_valid    = o_wdvalid[t];
        assign coherent[t].wide_data_rdata    = o_wdrdata[t];
    end

    for (genvar m = 0; m < MASTER_PORTS; m++) begin : gen_unpack_masters
        assign m_valid[m]        = masters[m].valid;
        assign m_write[m]        = masters[m].write;
        assign m_addr[m]         = masters[m].address;
        assign m_wdata[m]        = masters[m].write_data;
        assign m_be[m]           = masters[m].byte_enable;
        assign masters[m].ready     = o_mready[m];
        assign masters[m].error     = o_merr[m];
        assign masters[m].read_data = o_mrdata[m];
    end

    // Helper: check if byte address is inside installed RAM.
    function automatic logic in_ram(input word_t addr);
        return (addr - memory_map_pkg::RAM_BASE) < soc_config_pkg::RAM_BYTES;
    endfunction

    function automatic logic [DIR_AW-1:0] ram_line_idx(input word_t addr);
        word_t off;
        off = addr - memory_map_pkg::RAM_BASE;
        return DIR_AW'(off >> 5);
    endfunction

    // -------------------------------------------------------------------------
    // Main Directory Transaction State Machine
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        DM_IDLE       = 4'd0,
        DM_DIR_RD     = 4'd9,  // Check line lock once & issue registered BRAM/dir read
        DM_DIR_CHK    = 4'd1,  // Inspect directory BRAM + speculative wide RAM read
        DM_SNOOP      = 4'd2,  // Wait for targeted peer snoops to answer
        DM_SNOOP_CAP  = 4'd10, // Capture dirty snoop line via registered snp_dirty_tile
        DM_SNOOP_WB   = 4'd3,  // Write dirty snooped line back to RAM
        DM_RAM_READ   = 4'd4,  // Read line from RAM (wide or 4-beat ramif)
        DM_WB_RECV    = 4'd5,  // Stream 4 x 64-bit writeback beats from tile into tx_wb_line
        DM_RAM_WRITE  = 4'd6,  // Writeback or uncached RAM write (wide or 4-beat ramif)
        DM_UNCACHED   = 4'd7,  // Non-RAM beat on 64-bit ramif (ROM/MMIO/OOB)
        DM_RESPOND    = 4'd8   // Present 1-beat or 4-beat 64-bit completion to requester
    } dm_state_t;

    typedef enum logic [1:0] {
        RK_DATA   = 2'd0,
        RK_INST   = 2'd1,
        RK_MASTER = 2'd2
    } req_kind_t;

    dm_state_t            state;
    logic [REQ_W-1:0]     rr_ptr;

    // Active transaction descriptor
    req_kind_t            tx_kind;
    logic [TILE_W-1:0]    tx_tile;
    int unsigned          tx_master;
    word_t                tx_addr;
    logic                 tx_in_ram;
    logic [DIR_AW-1:0]    tx_lidx;
    coherent_request_t    tx_creq;
    logic                 tx_is_write;
    beat_t                tx_wdata64;
    byte_mask_t           tx_mask64;
    beat_t [3:0]          tx_wb_line;

    // Directory & response state
    dir_entry_t           dir_q;
    dir_entry_t           dir_cur;
    logic [NUM_TILES-1:0] snp_mask;
    snoop_command_t       snp_cmd;
    logic                 snp_saw_dirty;
    logic                 snp_saw_clean;
    logic [TILE_W-1:0]    snp_dirty_tile;
    logic                 resp_shared;
    logic                 resp_err;
    logic                 resp_is_line;
    logic [1:0]           resp_beat;
    beat_t [3:0]          resp_line;
    beat_t                resp_beat64;
    logic [1:0]           ram_beat;
    logic                 ram_have_line; // speculative wide read already captured

    // Per-tile active line locks with round-robin grant and non-lock starvation deferral.
    logic [NUM_TILES-1:0] lock_granted;
    logic [26:0]          lock_line_r [0:NUM_TILES-1];
    logic [TILE_W-1:0]    lock_rr_ptr;
    logic                 lock_defer_valid;
    logic [26:0]          lock_defer_line;

    // Check if line L is locked by any tile OTHER than requester tile (or any tile for masters).
    function automatic logic line_locked_by_other(input logic [26:0] line27, input logic is_tile, input logic [TILE_W-1:0] me);
        logic blocked;
        blocked = 1'b0;
        for (int t = 0; t < NUM_TILES; t++) begin
            if (lock_granted[t] && (lock_line_r[t] == line27) && (!is_tile || TILE_W'(t) != me)) begin
                blocked = 1'b1;
            end
        end
        return blocked;
    endfunction

    for (genvar t = 0; t < NUM_TILES; t++) begin : gen_lock_wait
        assign o_lwait[t] = !(t_lock[t] && lock_granted[t]);
    end

    // -------------------------------------------------------------------------
    // Round-Robin Request Arbitration in DM_IDLE
    // Slot layout: [0..NUM_TILES-1] = Data, [NUM_TILES..2*NUM_TILES-1] = Inst,
    //              [2*NUM_TILES..N_REQ-1] = Masters
    // -------------------------------------------------------------------------
    logic             arb_valid;
    logic [REQ_W-1:0] arb_idx;
    req_kind_t        arb_kind;
    logic [TILE_W-1:0] arb_tile;
    int unsigned      arb_master;
    word_t            arb_addr;
    coherent_request_t arb_creq;
    logic             arb_is_write;
    beat_t            arb_wdata64;
    byte_mask_t       arb_mask64;

    // Fast 2-level 4-way tree first-set-bit finder (replaces 16-stage serial daisy chain).
    localparam int N_ARB_GRP = (N_REQ + 3) / 4;

    function automatic logic [REQ_W-1:0] ffs_tree(input logic [N_REQ-1:0] vec);
        logic [N_ARB_GRP-1:0]      g_any;
        logic [1:0]                g_sub [0:N_ARB_GRP-1];
        logic [REQ_W-1:0]          res;
        logic                      found;
        res   = '0;
        found = 1'b0;
        for (int g = 0; g < N_ARB_GRP; g++) begin
            logic [3:0] b;
            b = 4'b0000;
            for (int j = 0; j < 4; j++) begin
                if (4 * g + j < N_REQ) begin
                    b[j] = vec[4 * g + j];
                end
            end
            g_any[g] = |b;
            if (b[0])      g_sub[g] = 2'd0;
            else if (b[1]) g_sub[g] = 2'd1;
            else if (b[2]) g_sub[g] = 2'd2;
            else           g_sub[g] = 2'd3;
        end
        for (int g = 0; g < N_ARB_GRP; g++) begin
            if (!found && g_any[g]) begin
                found = 1'b1;
                res   = REQ_W'(4 * g + int'(g_sub[g]));
            end
        end
        return res;
    endfunction

    logic [N_REQ-1:0] arb_req_vec;
    logic [N_REQ-1:0] arb_hi_vec;

    always_comb begin
        logic [TILE_W-1:0] tid;
        int unsigned       mid;

        tid         = '0;
        mid         = 0;
        arb_req_vec = '0;
        for (int t = 0; t < NUM_TILES; t++) begin
            arb_req_vec[t]             = t_dread[t] || t_dwrite[t] || (t_creq[t] == COHERENT_UPGRADE);
            arb_req_vec[NUM_TILES + t] = t_iread[t];
        end
        for (int m = 0; m < NUM_MASTERS; m++) begin
            arb_req_vec[2 * NUM_TILES + m] = m_valid[m];
        end

        arb_hi_vec   = arb_req_vec & ({N_REQ{1'b1}} << rr_ptr);
        arb_valid    = |arb_req_vec;
        arb_idx      = (|arb_hi_vec) ? ffs_tree(arb_hi_vec) : ffs_tree(arb_req_vec);
        arb_kind     = RK_DATA;
        arb_tile     = '0;
        arb_master   = 0;
        arb_addr     = '0;
        arb_creq     = COHERENT_NONE;
        arb_is_write = 1'b0;
        arb_wdata64  = '0;
        arb_mask64   = 8'hFF;

        if (int'(arb_idx) < NUM_TILES) begin
            tid          = TILE_W'(int'(arb_idx));
            arb_kind     = RK_DATA;
            arb_tile     = tid;
            arb_addr     = t_daddr[tid];
            arb_creq     = t_creq[tid];
            arb_is_write = t_dwrite[tid];
            arb_wdata64  = t_dwdata[tid];
            arb_mask64   = t_dmask[tid];
        end
        else if (int'(arb_idx) < 2 * NUM_TILES) begin
            tid          = TILE_W'(int'(arb_idx) - NUM_TILES);
            arb_kind     = RK_INST;
            arb_tile     = tid;
            arb_addr     = t_iaddr[tid];
            arb_creq     = COHERENT_NONE;
            arb_is_write = 1'b0;
            arb_mask64   = 8'hFF;
        end
        else if (NUM_MASTERS > 0) begin
            mid          = int'(arb_idx) - 2 * NUM_TILES;
            arb_kind     = RK_MASTER;
            arb_master   = mid;
            arb_addr     = m_addr[mid];
            arb_creq     = COHERENT_NONE;
            arb_is_write = m_write[mid];
            arb_wdata64  = m_wdata[mid];
            arb_mask64   = m_be[mid];
        end
    end

    // Single line-lock conflict check on the registered transaction in DM_DIR_RD.
    logic tx_locked_out;
    assign tx_locked_out = !(tx_kind == RK_DATA && tx_creq == COHERENT_WRITEBACK) &&
                           line_locked_by_other(tx_addr[31:5], (tx_kind != RK_MASTER), tx_tile);

    // Update active line locks every cycle (placed after arb_valid and tx_locked_out).
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            lock_granted     <= '0;
            lock_rr_ptr      <= '0;
            lock_defer_valid <= 1'b0;
            lock_defer_line  <= '0;
            for (int t = 0; t < NUM_TILES; t++) begin
                lock_line_r[t] <= '0;
            end
        end
        else begin
            logic [NUM_TILES-1:0] held_lg;
            logic [NUM_TILES-1:0] next_lg;
            logic [NUM_TILES-1:0] cand_ok;
            logic                 granted_one;
            logic                 tx_is_lock_holder;

            // Track a non-locked transaction bounced by an active line lock so no
            // new lock can starve it on the same cache line once the current lock drops.
            tx_is_lock_holder = (tx_kind == RK_DATA) && lock_granted[tx_tile] &&
                                (lock_line_r[tx_tile] == tx_addr[31:5]);
            if (state == DM_DIR_RD && tx_locked_out) begin
                lock_defer_valid <= 1'b1;
                lock_defer_line  <= tx_addr[31:5];
            end
            else if (state == DM_DIR_RD && !tx_locked_out && !tx_is_lock_holder &&
                     lock_defer_valid && (tx_addr[31:5] == lock_defer_line)) begin
                lock_defer_valid <= 1'b0;
            end
            else if (state == DM_IDLE && !arb_valid && (lock_granted == '0)) begin
                lock_defer_valid <= 1'b0;
            end

            held_lg = lock_granted & t_lock; // drop immediately when tile drops lock
            next_lg = held_lg;

            // Evaluate conflicts in parallel against registered lock_line_r.
            for (int t = 0; t < NUM_TILES; t++) begin
                logic [26:0] req_l;
                logic        conflict;
                req_l    = t_laddr[t][31:5];
                conflict = 1'b0;
                for (int j = 0; j < NUM_TILES; j++) begin
                    if (j != t && held_lg[j] && (lock_line_r[j] == req_l)) begin
                        conflict = 1'b1;
                    end
                end
                if (lock_defer_valid && (lock_defer_line == req_l)) begin
                    conflict = 1'b1;
                end
                if (state != DM_IDLE && (tx_addr[31:5] == req_l) &&
                    !(tx_kind == RK_DATA && tx_tile == TILE_W'(t)) &&
                    !(tx_kind == RK_DATA && tx_creq == COHERENT_WRITEBACK)) begin
                    conflict = 1'b1;
                end
                cand_ok[t] = t_lock[t] && !held_lg[t] && !conflict;
            end

            // Grant at most one new line lock per cycle in round-robin tile order.
            granted_one = 1'b0;
            for (int k = 0; k < NUM_TILES; k++) begin
                int idx;
                idx = (int'(lock_rr_ptr) + k) % NUM_TILES;
                if (!granted_one && cand_ok[idx]) begin
                    next_lg[idx]      = 1'b1;
                    lock_line_r[idx] <= t_laddr[idx][31:5];
                    lock_rr_ptr      <= TILE_W'((idx + 1) % NUM_TILES);
                    granted_one       = 1'b1;
                end
            end
            lock_granted <= next_lg;
        end
    end

    // Directory BRAM read/write control (driven purely from registered tx_* in DM_DIR_RD!).
    logic              dir_rd_en;
    logic [DIR_AW-1:0] dir_rd_addr;
    logic              dir_we;
    logic [DIR_AW-1:0] dir_waddr;
    dir_entry_t        dir_wdata;

    logic              dir_ram_we;
    logic [DIR_AW-1:0] dir_ram_waddr;
    dir_entry_t        dir_ram_wdata;

    assign dir_rd_en     = (state == DM_DIR_RD) && !tx_locked_out && tx_in_ram;
    assign dir_rd_addr   = tx_lidx;
    assign dir_ram_we    = dir_scrub_active || dir_we;
    assign dir_ram_waddr = dir_scrub_active ? dir_scrub_idx : dir_waddr;
    assign dir_ram_wdata = dir_scrub_active ? '0 : dir_wdata;

    always_ff @(posedge clk) begin
        if (dir_rd_en) begin
            dir_q <= dir_entry_t'(dir_ram[dir_rd_addr]);
        end
        if (dir_ram_we) begin
            dir_ram[dir_ram_waddr] <= dir_ram_wdata;
        end
    end

    // Compute resolved directory entry in DM_DIR_CHK (valid iff stored generation matches dir_gen).
    dir_entry_t chk_entry;
    assign chk_entry = (dir_q.gen == dir_gen) ? dir_q : '0;

    // Determine targeted snoop mask & command in DM_DIR_CHK.
    logic [NUM_TILES-1:0] chk_snp_mask;
    snoop_command_t       chk_snp_cmd;
    logic                 chk_shared;
    logic [NUM_TILES-1:0] self_bit;

    assign self_bit = (tx_kind == RK_MASTER) ? '0 : (NUM_TILES'(1) << tx_tile);

    always_comb begin
        chk_snp_mask = '0;
        chk_snp_cmd  = SNOOP_NONE;
        chk_shared   = 1'b0;

        if (tx_kind == RK_INST) begin
            // Self-modifying code coherence: snoop dirty/exclusive owner even if owner == self!
            if (chk_entry.owned) begin
                chk_snp_mask = NUM_TILES'(1) << chk_entry.owner;
                chk_snp_cmd  = SNOOP_READ;
            end
        end
        else if (tx_kind == RK_DATA && tx_creq == COHERENT_READ) begin
            if (chk_entry.owned) begin
                if (chk_entry.owner != tx_tile) begin
                    chk_snp_mask = NUM_TILES'(1) << chk_entry.owner;
                    chk_snp_cmd  = SNOOP_READ;
                end
            end
            else begin
                chk_shared = ((chk_entry.sharers & ~self_bit) != '0);
            end
        end
        else if (tx_kind == RK_DATA && (tx_creq == COHERENT_READ_EXCLUSIVE || tx_creq == COHERENT_UPGRADE)) begin
            if (chk_entry.owned) begin
                if (chk_entry.owner != tx_tile) begin
                    chk_snp_mask = NUM_TILES'(1) << chk_entry.owner;
                    chk_snp_cmd  = SNOOP_INVALIDATE;
                end
            end
            else if ((chk_entry.sharers & ~self_bit) != '0) begin
                chk_snp_mask = chk_entry.sharers & ~self_bit;
                chk_snp_cmd  = SNOOP_INVALIDATE;
            end
        end
        else if (tx_kind == RK_DATA && tx_creq == COHERENT_WRITEBACK) begin
            chk_snp_mask = '0;
            chk_snp_cmd  = SNOOP_NONE;
        end
        else begin
            // Non-allocating read or write (uncached tile beat or master beat) inside RAM.
            if (tx_is_write) begin
                if (chk_entry.owned) begin
                    chk_snp_mask = NUM_TILES'(1) << chk_entry.owner;
                    chk_snp_cmd  = SNOOP_INVALIDATE;
                end
                else if (chk_entry.sharers != '0) begin
                    chk_snp_mask = chk_entry.sharers;
                    chk_snp_cmd  = SNOOP_INVALIDATE;
                end
            end
            else begin
                if (chk_entry.owned) begin
                    chk_snp_mask = NUM_TILES'(1) << chk_entry.owner;
                    chk_snp_cmd  = SNOOP_READ;
                end
            end
        end
    end

    // Evaluate snoop completion in DM_SNOOP.
    logic                 all_snoops_done;
    logic                 any_dirty;
    logic                 any_clean;
    logic [TILE_W-1:0]    dirty_id;

    always_comb begin
        all_snoops_done = 1'b1;
        any_dirty       = 1'b0;
        any_clean       = 1'b0;
        dirty_id        = '0;
        for (int t = 0; t < NUM_TILES; t++) begin
            if (snp_mask[t]) begin
                if (t_sresp[t] == SNOOP_PENDING) begin
                    all_snoops_done = 1'b0;
                end
                else if (t_sresp[t] == SNOOP_DIRTY) begin
                    any_dirty = 1'b1;
                    dirty_id  = TILE_W'(t);
                end
                else if (t_sresp[t] == SNOOP_CLEAN) begin
                    any_clean = 1'b1;
                end
            end
        end
    end

    // Directory write calculation (updates on DM_RESPOND for RAM transactions).
    always_comb begin
        dir_we    = 1'b0;
        dir_waddr = tx_lidx;
        dir_wdata = dir_cur;

        if (state == DM_RESPOND && tx_in_ram && !resp_err &&
            (!resp_is_line || resp_beat == 2'd3)) begin
            dir_we        = 1'b1;
            dir_wdata.gen = dir_gen;
            if (tx_kind == RK_INST) begin
                // If an owner was snooped on fetch, transition owner -> SHARED or INVALID.
                if (dir_cur.owned) begin
                    if (snp_saw_dirty || snp_saw_clean) begin
                        dir_wdata.owned   = 1'b0;
                        dir_wdata.owner   = '0;
                        dir_wdata.sharers = NUM_TILES'(1) << dir_cur.owner;
                    end
                    else begin
                        dir_wdata     = '0;
                        dir_wdata.gen = dir_gen;
                    end
                end
                else begin
                    dir_we = 1'b0;
                end
            end
            else if (tx_kind == RK_DATA && tx_creq == COHERENT_READ) begin
                if (resp_shared) begin
                    dir_wdata.owned   = 1'b0;
                    dir_wdata.owner   = '0;
                    dir_wdata.sharers = (dir_cur.owned ? (NUM_TILES'(1) << dir_cur.owner) : dir_cur.sharers) | self_bit;
                end
                else begin
                    dir_wdata.owned   = 1'b1;
                    dir_wdata.owner   = tx_tile;
                    dir_wdata.sharers = self_bit;
                end
            end
            else if (tx_kind == RK_DATA && (tx_creq == COHERENT_READ_EXCLUSIVE || tx_creq == COHERENT_UPGRADE)) begin
                dir_wdata.owned   = 1'b1;
                dir_wdata.owner   = tx_tile;
                dir_wdata.sharers = self_bit;
            end
            else if (tx_kind == RK_DATA && tx_creq == COHERENT_WRITEBACK) begin
                if (dir_cur.owned && dir_cur.owner == tx_tile) begin
                    dir_wdata     = '0;
                    dir_wdata.gen = dir_gen;
                end
                else begin
                    dir_wdata.owned   = dir_cur.owned;
                    dir_wdata.owner   = dir_cur.owner;
                    dir_wdata.sharers = dir_cur.sharers & ~self_bit;
                end
            end
            else begin
                // Non-allocating read or write in RAM.
                if (tx_is_write) begin
                    dir_wdata     = '0;
                    dir_wdata.gen = dir_gen;
                end
                else if (dir_cur.owned) begin
                    if (snp_saw_dirty || snp_saw_clean) begin
                        dir_wdata.owned   = 1'b0;
                        dir_wdata.owner   = '0;
                        dir_wdata.sharers = NUM_TILES'(1) << dir_cur.owner;
                    end
                    else begin
                        dir_wdata     = '0;
                        dir_wdata.gen = dir_gen;
                    end
                end
                else begin
                    dir_we = 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Drive Wide RAM Port & 64-bit ramif Port (purely from registered tx_*!)
    // -------------------------------------------------------------------------
    // Speculative wide read is side-effect-free even if tx_locked_out aborts
    // DM_DIR_RD -> DM_IDLE, keeping lock_line_r completely off RAM BRAM pins.
    logic spec_wide_read;
    assign spec_wide_read = (state == DM_DIR_RD) && wide_ram_en && tx_in_ram &&
                            ((tx_kind == RK_INST) ||
                             (tx_kind == RK_DATA && (tx_creq == COHERENT_READ || tx_creq == COHERENT_READ_EXCLUSIVE)) ||
                             ((tx_kind == RK_MASTER || (tx_kind == RK_DATA && tx_creq == COHERENT_NONE)) && !tx_is_write));

    always_comb begin
        wide_ram_req   = 1'b0;
        wide_ram_write = 1'b0;
        wide_ram_addr  = 27'(tx_lidx);
        wide_ram_wdata = '0;
        wide_ram_wstrb = 32'h0;

        ramif.valid       = 1'b0;
        ramif.operation   = MEMORY_READ;
        ramif.address     = '0;
        ramif.write_data  = '0;
        ramif.byte_enable = 8'hFF;

        if (spec_wide_read) begin
            wide_ram_req   = 1'b1;
            wide_ram_write = 1'b0;
            wide_ram_addr  = 27'(tx_lidx);
        end
        else if (state == DM_SNOOP_WB) begin
            if (wide_ram_en) begin
                wide_ram_req   = 1'b1;
                wide_ram_write = 1'b1;
                wide_ram_addr  = 27'(tx_lidx);
                wide_ram_wdata = {resp_line[3], resp_line[2], resp_line[1], resp_line[0]};
                wide_ram_wstrb = 32'hFFFF_FFFF;
            end
            else begin
                ramif.valid       = 1'b1;
                ramif.operation   = MEMORY_WRITE;
                ramif.address     = {tx_addr[31:5], ram_beat, 3'b000};
                ramif.write_data  = resp_line[ram_beat];
                ramif.byte_enable = 8'hFF;
            end
        end
        else if (state == DM_RAM_READ) begin
            if (wide_ram_en) begin
                wide_ram_req   = !ram_have_line;
                wide_ram_write = 1'b0;
                wide_ram_addr  = 27'(tx_lidx);
            end
            else begin
                ramif.valid       = 1'b1;
                ramif.operation   = (tx_kind == RK_INST) ? MEMORY_FETCH : MEMORY_READ;
                ramif.address     = (tx_kind == RK_MASTER || (tx_kind == RK_DATA && tx_creq == COHERENT_NONE))
                                  ? {tx_addr[31:3], 3'b000}
                                  : {tx_addr[31:5], ram_beat, 3'b000};
                ramif.byte_enable = (tx_kind == RK_MASTER || (tx_kind == RK_DATA && tx_creq == COHERENT_NONE))
                                  ? tx_mask64 : 8'hFF;
            end
        end
        else if (state == DM_RAM_WRITE) begin
            if (wide_ram_en) begin
                wide_ram_req   = 1'b1;
                wide_ram_write = 1'b1;
                wide_ram_addr  = 27'(tx_lidx);
                if (tx_kind == RK_DATA && tx_creq == COHERENT_WRITEBACK) begin
                    wide_ram_wdata = {tx_wb_line[3], tx_wb_line[2], tx_wb_line[1], tx_wb_line[0]};
                    wide_ram_wstrb = 32'hFFFF_FFFF;
                end
                else begin
                    // Non-allocating masked 64-bit write into one beat of the 32-byte line.
                    wide_ram_wdata = {4{tx_wdata64}};
                    wide_ram_wstrb = 32'(tx_mask64) << {tx_addr[4:3], 3'b000};
                end
            end
            else begin
                ramif.valid       = 1'b1;
                ramif.operation   = MEMORY_WRITE;
                if (tx_kind == RK_DATA && tx_creq == COHERENT_WRITEBACK) begin
                    ramif.address     = {tx_addr[31:5], ram_beat, 3'b000};
                    ramif.write_data  = tx_wb_line[ram_beat];
                    ramif.byte_enable = 8'hFF;
                end
                else begin
                    ramif.address     = {tx_addr[31:3], 3'b000};
                    ramif.write_data  = tx_wdata64;
                    ramif.byte_enable = tx_mask64;
                end
            end
        end
        else if (state == DM_UNCACHED) begin
            ramif.valid       = 1'b1;
            ramif.operation   = (tx_kind == RK_INST) ? MEMORY_FETCH : (tx_is_write ? MEMORY_WRITE : MEMORY_READ);
            ramif.address     = {tx_addr[31:3], 3'b000};
            ramif.write_data  = tx_wdata64;
            ramif.byte_enable = tx_mask64;
        end
    end

    // -------------------------------------------------------------------------
    // Drive Tile & Master Response Signals
    // -------------------------------------------------------------------------
    always_comb begin
        o_iwait   = '1;
        o_ierr    = '0;
        o_wivalid = '0;
        o_dwait   = '1;
        o_derr    = '0;
        o_wdvalid = '0;
        o_shared  = '0;
        o_uwait   = '1;
        o_mready  = '0;
        o_merr    = '0;
        for (int t = 0; t < NUM_TILES; t++) begin
            o_idata[t]   = '0;
            o_wiline[t]  = '0;
            o_ddata[t]   = '0;
            o_wdrdata[t] = '0;
            o_scmd[t]    = SNOOP_NONE;
            o_saddr[t]   = '0;
        end
        for (int m = 0; m < MASTER_PORTS; m++) begin
            o_mrdata[m] = '0;
        end

        if (state == DM_SNOOP || state == DM_SNOOP_CAP) begin
            for (int t = 0; t < NUM_TILES; t++) begin
                if (snp_mask[t]) begin
                    o_scmd[t]  = snp_cmd;
                    o_saddr[t] = {tx_addr[31:5], 5'b00000};
                end
            end
        end

        if (state == DM_WB_RECV && (ram_beat != 2'd3)) begin
            o_dwait[tx_tile] = 1'b0;
        end

        if (state == DM_RESPOND) begin
            if (tx_kind == RK_INST) begin
                o_iwait[tx_tile] = 1'b0;
                o_ierr[tx_tile]  = resp_err;
                o_idata[tx_tile] = (resp_is_line && !resp_err) ? resp_line[resp_beat] : resp_beat64;
            end
            else if (tx_kind == RK_DATA) begin
                if (tx_creq == COHERENT_UPGRADE) begin
                    o_uwait[tx_tile] = 1'b0;
                end
                else begin
                    o_dwait[tx_tile]  = 1'b0;
                    o_derr[tx_tile]   = resp_err;
                    o_ddata[tx_tile]  = (resp_is_line && !resp_err) ? resp_line[resp_beat] : resp_beat64;
                    o_shared[tx_tile] = resp_shared;
                end
            end
            else if (NUM_MASTERS > 0) begin
                o_mready[tx_master] = 1'b1;
                o_merr[tx_master]   = resp_err;
                o_mrdata[tx_master] = resp_beat64;
            end
        end
    end

    // -------------------------------------------------------------------------
    // Main FSM Sequential Transitions
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state          <= DM_IDLE;
            rr_ptr         <= '0;
            tx_kind        <= RK_DATA;
            tx_tile        <= '0;
            tx_master      <= 0;
            tx_in_ram      <= 1'b0;
            tx_creq        <= COHERENT_NONE;
            tx_is_write    <= 1'b0;
            dir_cur        <= '0;
            snp_mask       <= '0;
            snp_cmd        <= SNOOP_NONE;
            snp_saw_dirty  <= 1'b0;
            snp_saw_clean  <= 1'b0;
            snp_dirty_tile <= '0;
            resp_shared    <= 1'b0;
            resp_err       <= 1'b0;
            resp_is_line   <= 1'b0;
            resp_beat      <= 2'd0;
            ram_beat       <= 2'd0;
            ram_have_line  <= 1'b0;
        end
        else begin
            case (state)
                DM_IDLE: begin
                    if (arb_valid && !rst_seen && !dir_scrub_active) begin
                        tx_kind        <= arb_kind;
                        tx_tile        <= arb_tile;
                        tx_master      <= arb_master;
                        tx_addr        <= arb_addr;
                        tx_in_ram      <= in_ram(arb_addr);
                        tx_lidx        <= ram_line_idx(arb_addr);
                        tx_creq        <= arb_creq;
                        tx_is_write    <= arb_is_write;
                        tx_wdata64     <= arb_wdata64;
                        tx_mask64      <= arb_mask64;
                        snp_saw_dirty  <= 1'b0;
                        snp_saw_clean  <= 1'b0;
                        resp_shared    <= 1'b0;
                        resp_err       <= 1'b0;
                        resp_is_line   <= 1'b0;
                        resp_beat      <= 2'd0;
                        ram_beat       <= 2'd0;
                        ram_have_line  <= 1'b0;
                        rr_ptr         <= REQ_W'((int'(arb_idx) + 1) % N_REQ);
                        state          <= DM_DIR_RD;
                    end
                end

                DM_DIR_RD: begin
                    if (tx_locked_out) begin
                        state <= DM_IDLE;
                    end
                    else if (!tx_in_ram) begin
                        state <= DM_UNCACHED;
                    end
                    else begin
                        ram_have_line <= spec_wide_read && wide_ram_ready;
                        state         <= DM_DIR_CHK;
                    end
                end

                DM_DIR_CHK: begin
                    dir_cur <= chk_entry;
                    // Capture speculative wide RAM read data if it completed on this edge!
                    if (ram_have_line && wide_ram_rvalid) begin
                        resp_line[0] <= wide_ram_rdata[63:0];
                        resp_line[1] <= wide_ram_rdata[127:64];
                        resp_line[2] <= wide_ram_rdata[191:128];
                        resp_line[3] <= wide_ram_rdata[255:192];
                        resp_beat64  <= wide_ram_rdata[{tx_addr[4:3], 6'd0} +: 64];
                    end

                    if (tx_kind == RK_DATA && tx_creq == COHERENT_WRITEBACK) begin
                        resp_is_line <= 1'b0;
                        ram_beat     <= 2'd0;
                        state        <= DM_WB_RECV;
                    end
                    else if (chk_snp_mask != '0) begin
                        snp_mask <= chk_snp_mask;
                        snp_cmd  <= chk_snp_cmd;
                        state    <= DM_SNOOP;
                    end
                    else begin
                        // ZERO SNOOPS REQUIRED! Fast path!
                        resp_shared <= chk_shared;
                        if (tx_kind == RK_DATA && tx_creq == COHERENT_UPGRADE) begin
                            resp_is_line <= 1'b0;
                            resp_beat    <= 2'd0;
                            state        <= DM_RESPOND;
                        end
                        else if (tx_is_write) begin
                            // Non-allocating RAM write (COHERENT_NONE / master)
                            resp_is_line <= 1'b0;
                            state        <= DM_RAM_WRITE;
                        end
                        else if (ram_have_line && wide_ram_rvalid) begin
                            // Speculative 256-bit RAM read ALREADY finished!
                            resp_is_line <= (tx_kind == RK_INST) ||
                                            (tx_kind == RK_DATA && (tx_creq == COHERENT_READ || tx_creq == COHERENT_READ_EXCLUSIVE));
                            resp_beat    <= 2'd0;
                            state        <= DM_RESPOND;
                        end
                        else begin
                            ram_beat <= 2'd0;
                            state    <= DM_RAM_READ;
                        end
                    end
                end

                DM_WB_RECV: begin
                    tx_wb_line[ram_beat] <= t_dwdata[tx_tile];
                    if (ram_beat == 2'd3) begin
                        ram_beat <= 2'd0;
                        state    <= DM_RAM_WRITE;
                    end
                    else begin
                        ram_beat <= ram_beat + 2'd1;
                    end
                end

                DM_SNOOP: begin
                    if (all_snoops_done) begin
                        snp_saw_dirty  <= any_dirty;
                        snp_saw_clean  <= any_clean;
                        snp_dirty_tile <= dirty_id;
                        // Determine shared flag for BusRd.
                        if (tx_kind == RK_DATA && tx_creq == COHERENT_READ) begin
                            resp_shared <= any_dirty || any_clean;
                        end
                        else begin
                            resp_shared <= 1'b0;
                        end

                        if (any_dirty) begin
                            // Capture dirty line on the next cycle via registered snp_dirty_tile.
                            ram_beat <= 2'd0;
                            state    <= DM_SNOOP_CAP;
                        end
                        else if (tx_kind == RK_DATA && tx_creq == COHERENT_UPGRADE) begin
                            resp_is_line <= 1'b0;
                            resp_beat    <= 2'd0;
                            state        <= DM_RESPOND;
                        end
                        else if (tx_is_write) begin
                            resp_is_line <= 1'b0;
                            state        <= DM_RAM_WRITE;
                        end
                        else if (ram_have_line) begin
                            // Clean line already captured in resp_line from speculative read!
                            resp_is_line <= (tx_kind == RK_INST) ||
                                            (tx_kind == RK_DATA && (tx_creq == COHERENT_READ || tx_creq == COHERENT_READ_EXCLUSIVE));
                            resp_beat    <= 2'd0;
                            state        <= DM_RESPOND;
                        end
                        else begin
                            ram_beat <= 2'd0;
                            state    <= DM_RAM_READ;
                        end
                    end
                end

                DM_SNOOP_CAP: begin
                    resp_line <= t_sline[snp_dirty_tile];
                    state     <= DM_SNOOP_WB;
                end

                DM_SNOOP_WB: begin
                    resp_beat64 <= resp_line[tx_addr[4:3]];
                    if (wide_ram_en) begin
                        if (wide_ram_ready) begin
                            if (tx_kind == RK_DATA && tx_creq == COHERENT_UPGRADE) begin
                                resp_is_line <= 1'b0;
                                resp_beat    <= 2'd0;
                                state        <= DM_RESPOND;
                            end
                            else if (tx_is_write) begin
                                // Non-allocating RAM write runs right after dirty flush.
                                resp_is_line <= 1'b0;
                                state        <= DM_RAM_WRITE;
                            end
                            else begin
                                resp_is_line <= (tx_kind == RK_INST) ||
                                                (tx_kind == RK_DATA && (tx_creq == COHERENT_READ || tx_creq == COHERENT_READ_EXCLUSIVE));
                                resp_beat    <= 2'd0;
                                state        <= DM_RESPOND;
                            end
                        end
                    end
                    else begin
                        if (ramif.complete) begin
                            if (ramif.error) begin
                                resp_err     <= 1'b1;
                                resp_is_line <= 1'b0;
                                resp_beat    <= 2'd0;
                                state        <= DM_RESPOND;
                            end
                            else if (ram_beat == 2'd3) begin
                                if (tx_kind == RK_DATA && tx_creq == COHERENT_UPGRADE) begin
                                    resp_is_line <= 1'b0;
                                    resp_beat    <= 2'd0;
                                    state        <= DM_RESPOND;
                                end
                                else if (tx_is_write) begin
                                    resp_is_line <= 1'b0;
                                    state        <= DM_RAM_WRITE;
                                end
                                else begin
                                    resp_is_line <= (tx_kind == RK_INST) ||
                                                    (tx_kind == RK_DATA && (tx_creq == COHERENT_READ || tx_creq == COHERENT_READ_EXCLUSIVE));
                                    resp_beat    <= 2'd0;
                                    state        <= DM_RESPOND;
                                end
                            end
                            else begin
                                ram_beat <= ram_beat + 2'd1;
                            end
                        end
                    end
                end

                DM_RAM_READ: begin
                    if (wide_ram_en) begin
                        if (ram_have_line && wide_ram_rvalid) begin
                            resp_line[0] <= wide_ram_rdata[63:0];
                            resp_line[1] <= wide_ram_rdata[127:64];
                            resp_line[2] <= wide_ram_rdata[191:128];
                            resp_line[3] <= wide_ram_rdata[255:192];
                            resp_beat64  <= wide_ram_rdata[{tx_addr[4:3], 6'd0} +: 64];
                            resp_is_line <= (tx_kind == RK_INST) ||
                                            (tx_kind == RK_DATA && (tx_creq == COHERENT_READ || tx_creq == COHERENT_READ_EXCLUSIVE));
                            resp_beat    <= 2'd0;
                            state        <= DM_RESPOND;
                        end
                        else if (wide_ram_ready) begin
                            ram_have_line <= 1'b1;
                        end
                    end
                    else begin
                        if (ramif.complete) begin
                            if (ramif.error) begin
                                resp_err     <= 1'b1;
                                resp_is_line <= 1'b0;
                                resp_beat    <= 2'd0;
                                state        <= DM_RESPOND;
                            end
                            else if (tx_kind == RK_MASTER || (tx_kind == RK_DATA && tx_creq == COHERENT_NONE)) begin
                                resp_beat64  <= ramif.read_data;
                                resp_is_line <= 1'b0;
                                resp_beat    <= 2'd0;
                                state        <= DM_RESPOND;
                            end
                            else begin
                                resp_line[ram_beat] <= ramif.read_data;
                                if (ram_beat == 2'd3) begin
                                    resp_is_line <= 1'b1;
                                    resp_beat    <= 2'd0;
                                    state        <= DM_RESPOND;
                                end
                                else begin
                                    ram_beat <= ram_beat + 2'd1;
                                end
                            end
                        end
                    end
                end

                DM_RAM_WRITE: begin
                    if (wide_ram_en) begin
                        if (wide_ram_ready) begin
                            resp_is_line <= 1'b0;
                            resp_beat    <= 2'd0;
                            state        <= DM_RESPOND;
                        end
                    end
                    else begin
                        if (ramif.complete) begin
                            if (ramif.error) begin
                                resp_err     <= 1'b1;
                                resp_is_line <= 1'b0;
                                resp_beat    <= 2'd0;
                                state        <= DM_RESPOND;
                            end
                            else if (tx_kind == RK_DATA && tx_creq == COHERENT_WRITEBACK) begin
                                if (ram_beat == 2'd3) begin
                                    resp_is_line <= 1'b0;
                                    resp_beat    <= 2'd0;
                                    state        <= DM_RESPOND;
                                end
                                else begin
                                    ram_beat <= ram_beat + 2'd1;
                                end
                            end
                            else begin
                                resp_is_line <= 1'b0;
                                resp_beat    <= 2'd0;
                                state        <= DM_RESPOND;
                            end
                        end
                    end
                end

                DM_UNCACHED: begin
                    if (ramif.complete) begin
                        resp_beat64  <= ramif.read_data;
                        resp_err     <= ramif.error;
                        resp_is_line <= 1'b0;
                        resp_beat    <= 2'd0;
                        state        <= DM_RESPOND;
                    end
                end

                DM_RESPOND: begin
                    if (resp_is_line && !resp_err && (resp_beat != 2'd3)) begin
                        resp_beat <= resp_beat + 2'd1;
                    end
                    else begin
                        state <= DM_IDLE;
                    end
                end

                default: begin
                    state <= DM_IDLE;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // Shared Pipelined FPU+DIV Pool across all tiles (Tile 0 has strict priority).
    // -------------------------------------------------------------------------
    begin : gen_fpu_pool_single
        localparam int N0 = NUM_TILES;
        logic [N0-1:0] p0_req_v;
        logic [2:0]    p0_req_unit [0:N0-1];
        logic [4:0]    p0_req_op   [0:N0-1];
        logic [2:0]    p0_req_sub  [0:N0-1];
        logic [N0-1:0] p0_req_dbl;
        logic [2:0]    p0_req_rm   [0:N0-1];
        logic [63:0]   p0_req_a    [0:N0-1];
        logic [63:0]   p0_req_b    [0:N0-1];
        logic [63:0]   p0_req_c    [0:N0-1];
        logic [10:0]   p0_req_tag  [0:N0-1];
        logic [N0-1:0] p0_req_rdy;
        logic [N0-1:0] p0_resp_v;
        logic [63:0]   p0_resp_data;
        logic [4:0]    p0_resp_fl;
        logic [10:0]   p0_resp_tag;

        for (genvar c = 0; c < N0; c++) begin : gen_p0_bind
            assign p0_req_v[c]                 = coherent[c].fpu_req_valid;
            assign p0_req_unit[c]              = coherent[c].fpu_req_unit;
            assign p0_req_op[c]                = coherent[c].fpu_req_op;
            assign p0_req_sub[c]               = coherent[c].fpu_req_sub;
            assign p0_req_dbl[c]               = coherent[c].fpu_req_dbl;
            assign p0_req_rm[c]                = coherent[c].fpu_req_rm;
            assign p0_req_a[c]                 = coherent[c].fpu_req_a;
            assign p0_req_b[c]                 = coherent[c].fpu_req_b;
            assign p0_req_c[c]                 = coherent[c].fpu_req_c;
            assign p0_req_tag[c]               = coherent[c].fpu_req_tag;
            assign coherent[c].fpu_req_ready   = p0_req_rdy[c];
            assign coherent[c].fpu_resp_valid  = p0_resp_v[c];
            assign coherent[c].fpu_resp_data   = p0_resp_data;
            assign coherent[c].fpu_resp_fflags = p0_resp_fl;
            assign coherent[c].fpu_resp_tag    = p0_resp_tag;
        end

        phoenix_fpu_pool #(.N_CLIENTS(N0), .PRIO_CLIENT0(1'b1)) u_fpu_pool0 (
            .clk        (clk),
            .n_rst      (n_rst),
            .req_valid  (p0_req_v),
            .req_unit   (p0_req_unit),
            .req_op     (p0_req_op),
            .req_sub    (p0_req_sub),
            .req_dbl    (p0_req_dbl),
            .req_rm     (p0_req_rm),
            .req_a      (p0_req_a),
            .req_b      (p0_req_b),
            .req_c      (p0_req_c),
            .req_tag    (p0_req_tag),
            .req_ready  (p0_req_rdy),
            .resp_valid (p0_resp_v),
            .resp_data  (p0_resp_data),
            .resp_fflags(p0_resp_fl),
            .resp_tag   (p0_resp_tag)
        );
    end
endmodule
`endif
