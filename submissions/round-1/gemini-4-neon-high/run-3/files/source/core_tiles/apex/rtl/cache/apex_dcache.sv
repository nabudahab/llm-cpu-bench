`ifndef APEX_DCACHE_SV
`define APEX_DCACHE_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "coherence_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "core_uarch_pkg.vh"

// 2-way set-associative MESI coherent BRAM data cache supporting 8/16/32/64-bit
// accesses (including single-cycle FLD/FSD), uncached MMIO/ROM transfers,
// atomic LR.W/SC.W/AMO*.W under coherent_bus_if line locks, and independent
// dual-port snoop handling so snoops never deadlock against pending CPU requests.
// Line size tracks coherence_pkg::LINE_BYTES (16, 32 or 64 bytes).
module apex_dcache #(
    parameter int SETS = 256
) (
    input  logic                     clk,
    input  logic                     n_rst,
    // Core memory request interface (hold stable while req_valid && !resp_valid)
    input  logic                     req_valid,
    input  logic                     req_write,
    input  logic                     req_atomic,
    input  core_uarch_pkg::amo_op_t  req_amo_op,
    input  core_uarch_pkg::mem_size_t req_size,
    input  logic [31:0]              req_addr,
    input  logic [63:0]              req_wdata,
    // Pure-FF backpressure: low when D$ can accept a pipelined RAM op next cycle
    output logic                     req_busy,
    // Pure-FF indicator that a cached lookup is in progress (for speculative load-hit wakeup)
    output logic                     lookup_active,
    // Maintenance (FENCE.I / halt write-back of all MODIFIED lines)
    input  logic                     clean_req,
    output logic                     clean_done,
    output logic                     mwberr_event,
    output logic [31:0]              mwberr_addr,
    // Core response
    output logic                     resp_valid,
    output logic [63:0]              resp_rdata,
    output logic                     resp_fault,
    output logic                     resp_misaligned,
    // Fabric & coherence interfaces
    cache_fabric_if.dcache           bus,
    coherent_bus_if.cache            coh
);
    import memory_bus_pkg::*;
    import memory_map_pkg::*;
    import coherence_pkg::*;
    import core_uarch_pkg::*;

    localparam int WAYS         = 2;
    localparam int INDEX_W      = $clog2(SETS);
    localparam int OFFSET_W     = LINE_OFFSET_W;
    localparam int BEAT_OFF_W   = OFFSET_W - 3;
    localparam int TAG_W        = 32 - INDEX_W - OFFSET_W;
    localparam int DATA_WORDS   = SETS * LINE_BEATS;
    localparam int DATA_ADDR_W  = INDEX_W + BEAT_OFF_W;
    localparam line_beat_t LAST_BEAT = line_beat_t'(LINE_BEATS - 1);

    // -------------------------------------------------------------------------
    // Metadata: MESI state + LRU in LUTRAM (initialized in DC_INIT on reset);
    // Tags in 2-read-port BRAM.
    // -------------------------------------------------------------------------
    logic [INDEX_W-1:0] init_idx;

    // Reservation set for LR.W / SC.W (line granularity).
    logic                    res_valid;
    logic [31:OFFSET_W]      res_line;

    // -------------------------------------------------------------------------
    // Main CPU FSM & Independent Snoop FSM states
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        DC_INIT,         // Clear state/LRU LUTRAMs to INVALID on reset
        DC_IDLE,
        DC_LOOKUP,       // BRAM tag+data read completed; check hit/miss/upgrade
        DC_LOCK_WAIT,    // Waiting for coherent.lock_wait == 0 for SC/AMO
        DC_LOCK_LOOKUP,  // Re-read tag+data under lock; latch old word
        DC_AMO_EXEC,     // Compute AMO ALU from registered amo_old_word_r
        DC_AMO_WRITE,    // Write registered AMO/SC result to Data BRAM
        DC_WB_READ,      // Read victim beat from Data BRAM port 0
        DC_WB_BUS,       // Stream victim line beats via COHERENT_WRITEBACK
        DC_REFILL,       // Stream refill line via COHERENT_READ / READ_EXCLUSIVE
        DC_UPGRADE,      // Acquire ownership via COHERENT_UPGRADE
        DC_REPLAY,       // Re-read newly installed/upgraded line (or perform AMO)
        DC_UNCACHED_PREP,// Register uncached request before launching bus beat
        DC_UNCACHED,     // Single beat COHERENT_NONE for MMIO/ROM/out-of-range
        DC_CLEAN_SCAN,   // Scan sets for MODIFIED lines during FENCE.I / halt
        DC_CLEAN_WB_RD,  // Read beat of dirty line during clean
        DC_CLEAN_WB_BUS, // Write back dirty line during clean
        DC_RESPOND       // Present 1-cycle response to core
    } dc_state_t;

    typedef enum logic [1:0] {
        SN_IDLE,
        SN_TAG_RD,       // Waiting 1 cycle for Tag BRAM port 1 read
        SN_DATA_RD,      // Reading LINE_BEATS beats from Data BRAM port 1
        SN_ANSWER        // Holding snoop_response & snoop_line until snoop_command clears
    } sn_state_t;

    dc_state_t dc_state;
    sn_state_t sn_state;

    // Captured request fields for active transaction.
    logic        req_write_r;
    logic        req_atomic_r;
    amo_op_t     req_amo_op_r;
    mem_size_t   req_size_r;
    logic [31:0] req_addr_r;
    logic [63:0] req_wdata_r;
    logic        req_is_ram_r;

    // 2-entry pipelined request skid FIFO (absorbs in-flight EX requests on miss/RAW).
    typedef struct packed {
        logic        write;
        logic        atomic;
        amo_op_t     amo_op;
        mem_size_t   size;
        logic [31:0] addr;
        logic [63:0] wdata;
        logic        in_ram;
        logic        misaligned;
    } dc_skid_t;

    dc_skid_t    skid_mem [2];
    logic        skid_head;
    logic        skid_tail;
    logic [1:0]  skid_count;

    // Pure-FF busy flag for core IS stage (zero BRAM/tag compare path!).
    assign req_busy      = (dc_state != DC_IDLE && dc_state != DC_LOOKUP) ||
                           (skid_count != 2'd0) ||
                           (dc_state == DC_LOOKUP && req_atomic_r);
    assign lookup_active = (dc_state == DC_LOOKUP);

    // Working registers for miss/writeback/upgrade/clean.
    logic                    miss_way;
    logic [TAG_W-1:0]        wb_tag;
    logic [INDEX_W-1:0]      wb_idx;
    line_beat_t              beat_cnt;
    logic [LINE_BEAT_W:0]    wb_rd_cnt; // 0..LINE_BEATS for BRAM capture pipeline
    beat_t [LINE_BEATS-1:0]  wb_buf;
    logic                    refill_exclusive;
    logic                    lock_held;
    logic [31:0]             lock_addr_r;
    logic                    amo_hit_way_r;
    logic [31:0]             amo_old_word_r;
    logic [31:0]             amo_new_word_r;
    logic                    wb_dirty_r;
    logic                    upg_inv_r;
    logic                    clean_hit_dirty;
    logic [INDEX_W-1:0]      clean_idx;
    logic                    clean_way;
    logic                    clean_wb_active;

    // Response registers.
    logic [63:0] resp_rdata_r;
    logic        resp_fault_r;
    logic        resp_misaligned_r;

    // Snoop registers.
    snoop_command_t          sn_cmd_r;
    logic [31:0]             sn_addr_r;
    logic [INDEX_W-1:0]      sn_idx_r;
    logic [TAG_W-1:0]        sn_tag_r;
    logic                    sn_hit_way;
    logic                    sn_hit_dirty;
    logic [LINE_BEAT_W:0]    sn_rd_cnt; // 0..LINE_BEATS-1 capture index
    snoop_response_t         sn_resp_r;
    beat_t [LINE_BEATS-1:0]  sn_line_r;

    // -------------------------------------------------------------------------
    // Alignment & RAM-range check on incoming request
    // -------------------------------------------------------------------------
    logic req_misaligned_comb;
    logic req_in_ram_comb;

    always_comb begin
        req_misaligned_comb = 1'b0;
        case (req_size)
            MEM_H, MEM_HU: begin
                req_misaligned_comb = req_addr[0];
            end
            MEM_W: begin
                req_misaligned_comb = (req_addr[1:0] != 2'b00);
            end
            MEM_D: begin
                req_misaligned_comb = (req_addr[2:0] != 3'b000);
            end
            default: begin
                req_misaligned_comb = 1'b0;
            end
        endcase
        if (req_atomic) begin
            req_misaligned_comb = (req_addr[1:0] != 2'b00);
        end

        req_in_ram_comb = (req_addr >= RAM_BASE) && (req_addr < (RAM_BASE + `PRISM_RAM_BYTES));
    end

    // -------------------------------------------------------------------------
    // Dual-Read-Port Tag & Data BRAMs (Port 0 = CPU, Port 1 = Snoop)
    // -------------------------------------------------------------------------
    logic                   cpu_rd_en;
    logic [INDEX_W-1:0]     cpu_tag_rd_idx;
    logic [DATA_ADDR_W-1:0] cpu_data_rd_addr;

    logic                   sn_tag_rd_en;
    logic [INDEX_W-1:0]     sn_tag_rd_idx;
    logic                   sn_data_rd_en;
    logic [DATA_ADDR_W-1:0] sn_data_rd_addr;

    logic [TAG_W-1:0]       tag_rd0_w0, tag_rd0_w1;
    logic [TAG_W-1:0]       tag_rd1_w0, tag_rd1_w1;
    logic [63:0]            data_rd0_w0, data_rd0_w1;
    logic [63:0]            data_rd1_w0, data_rd1_w1;

    logic                   tag_we_w0, tag_we_w1;
    logic [INDEX_W-1:0]     tag_wr_idx;
    logic [TAG_W-1:0]       tag_wr_val;

    logic [7:0]             data_we_w0, data_we_w1;
    logic [DATA_ADDR_W-1:0] data_wr_addr;
    logic [63:0]            data_wr_val;

    // Active source for DC_IDLE (skid head has priority over incoming req_valid).
    logic     idle_valid;
    dc_skid_t idle_req;
    dc_skid_t incoming_req;

    assign incoming_req = '{
        write:      req_write,
        atomic:     req_atomic,
        amo_op:     req_amo_op,
        size:       req_size,
        addr:       req_addr,
        wdata:      req_wdata,
        in_ram:     req_in_ram_comb,
        misaligned: req_misaligned_comb
    };
    assign idle_valid = (skid_count != 2'd0) || req_valid;
    assign idle_req   = (skid_count != 2'd0) ? skid_mem[skid_head] : incoming_req;

    // Port 0 read address mux: IDLE (new/skid req), LOOKUP (speculative next pipelined
    // RAM req), LOCK_WAIT, WB_READ / CLEAN_WB_RD, REPLAY.
    always_comb begin
        cpu_rd_en        = 1'b0;
        cpu_tag_rd_idx   = idle_req.addr[OFFSET_W +: INDEX_W];
        cpu_data_rd_addr = idle_req.addr[3 +: DATA_ADDR_W];

        case (dc_state)
            DC_IDLE: begin
                if (idle_valid && !clean_req && !idle_req.misaligned && idle_req.in_ram &&
                        (!idle_req.atomic || idle_req.amo_op == AMO_LR)) begin
                    cpu_rd_en        = 1'b1;
                    cpu_tag_rd_idx   = idle_req.addr[OFFSET_W +: INDEX_W];
                    cpu_data_rd_addr = idle_req.addr[3 +: DATA_ADDR_W];
                end
            end

            DC_LOOKUP: begin
                if (req_valid && !clean_req && !req_misaligned_comb && req_in_ram_comb && !req_atomic) begin
                    cpu_rd_en        = 1'b1;
                    cpu_tag_rd_idx   = req_addr[OFFSET_W +: INDEX_W];
                    cpu_data_rd_addr = req_addr[3 +: DATA_ADDR_W];
                end
            end

            DC_LOCK_WAIT: begin
                if (!coh.lock_wait) begin
                    cpu_rd_en        = 1'b1;
                    cpu_tag_rd_idx   = req_addr_r[OFFSET_W +: INDEX_W];
                    cpu_data_rd_addr = req_addr_r[3 +: DATA_ADDR_W];
                end
            end

            DC_WB_READ: begin
                cpu_rd_en        = (wb_rd_cnt < (LINE_BEAT_W + 1)'(LINE_BEATS));
                cpu_tag_rd_idx   = wb_idx;
                cpu_data_rd_addr = {wb_idx, wb_rd_cnt[LINE_BEAT_W-1:0]};
            end

            DC_CLEAN_WB_RD: begin
                cpu_rd_en        = (wb_rd_cnt < (LINE_BEAT_W + 1)'(LINE_BEATS));
                cpu_tag_rd_idx   = clean_idx;
                cpu_data_rd_addr = {clean_idx, wb_rd_cnt[LINE_BEAT_W-1:0]};
            end

            DC_REPLAY: begin
                cpu_rd_en        = 1'b1;
                cpu_tag_rd_idx   = req_addr_r[OFFSET_W +: INDEX_W];
                cpu_data_rd_addr = req_addr_r[3 +: DATA_ADDR_W];
            end

            default: begin
            end
        endcase
    end

    // Port 1 read address mux (Snoop FSM).
    // On SN_TAG_RD, proactively read beat 0. On SN_DATA_RD, read beat (sn_rd_cnt + 1).
    assign sn_tag_rd_en    = (dc_state != DC_INIT) && (sn_state == SN_IDLE) &&
                             (coh.snoop_command inside {SNOOP_READ, SNOOP_INVALIDATE});
    assign sn_tag_rd_idx   = coh.snoop_address[OFFSET_W +: INDEX_W];
    assign sn_data_rd_en   = (sn_state == SN_TAG_RD) ||
                             ((sn_state == SN_DATA_RD) && (sn_rd_cnt < (LINE_BEAT_W + 1)'(LINE_BEATS - 1)));
    assign sn_data_rd_addr = (sn_state == SN_TAG_RD) ? {sn_idx_r, line_beat_t'(0)}
                                                     : {sn_idx_r, line_beat_t'(sn_rd_cnt[LINE_BEAT_W-1:0] + line_beat_t'(1))};

    block_ram #(.WIDTH(TAG_W), .WORDS(SETS), .READ_PORTS(2), .WRITE_LANES(1)) tag_ram_0 (
        .clk(clk),
        .write_enable(tag_we_w0),
        .write_address(tag_wr_idx),
        .write_data(tag_wr_val),
        .read_enable({sn_tag_rd_en, cpu_rd_en}),
        .read_address({sn_tag_rd_idx, cpu_tag_rd_idx}),
        .read_data({tag_rd1_w0, tag_rd0_w0})
    );

    block_ram #(.WIDTH(TAG_W), .WORDS(SETS), .READ_PORTS(2), .WRITE_LANES(1)) tag_ram_1 (
        .clk(clk),
        .write_enable(tag_we_w1),
        .write_address(tag_wr_idx),
        .write_data(tag_wr_val),
        .read_enable({sn_tag_rd_en, cpu_rd_en}),
        .read_address({sn_tag_rd_idx, cpu_tag_rd_idx}),
        .read_data({tag_rd1_w1, tag_rd0_w1})
    );

    block_ram #(.WIDTH(64), .WORDS(DATA_WORDS), .READ_PORTS(2), .WRITE_LANES(8)) data_ram_0 (
        .clk(clk),
        .write_enable(data_we_w0),
        .write_address(data_wr_addr),
        .write_data(data_wr_val),
        .read_enable({sn_data_rd_en, cpu_rd_en}),
        .read_address({sn_data_rd_addr, cpu_data_rd_addr}),
        .read_data({data_rd1_w0, data_rd0_w0})
    );

    block_ram #(.WIDTH(64), .WORDS(DATA_WORDS), .READ_PORTS(2), .WRITE_LANES(8)) data_ram_1 (
        .clk(clk),
        .write_enable(data_we_w1),
        .write_address(data_wr_addr),
        .write_data(data_wr_val),
        .read_enable({sn_data_rd_en, cpu_rd_en}),
        .read_address({sn_data_rd_addr, cpu_data_rd_addr}),
        .read_data({data_rd1_w1, data_rd0_w1})
    );

    // -------------------------------------------------------------------------
    // Byte-lane / Load extraction / Store formatting / AMO ALU helpers
    // -------------------------------------------------------------------------
    function automatic logic [7:0] calc_byte_mask(input mem_size_t sz, input logic [2:0] off);
        case (sz)
            MEM_B, MEM_BU: return 8'h01 << off;
            MEM_H, MEM_HU: return 8'h03 << {off[2:1], 1'b0};
            MEM_W:         return off[2] ? 8'hf0 : 8'h0f;
            MEM_D:         return 8'hff;
            default:       return 8'h0f;
        endcase
    endfunction

    function automatic logic [63:0] format_store_data(input mem_size_t sz, input logic [2:0] off, input logic [63:0] wdata);
        case (sz)
            MEM_B, MEM_BU: return {8{wdata[7:0]}};
            MEM_H, MEM_HU: return {4{wdata[15:0]}};
            MEM_W:         return {2{wdata[31:0]}};
            MEM_D:         return wdata;
            default:       return {2{wdata[31:0]}};
        endcase
    endfunction

    function automatic logic [63:0] extract_load_data(input mem_size_t sz, input logic [2:0] off, input logic [63:0] beat);
        logic [63:0] shifted;
        shifted = beat >> {off, 3'b000};
        case (sz)
            MEM_B:  return {32'd0, {{24{shifted[7]}},  shifted[7:0]}};
            MEM_BU: return {32'd0, {24'd0,             shifted[7:0]}};
            MEM_H:  return {32'd0, {{16{shifted[15]}}, shifted[15:0]}};
            MEM_HU: return {32'd0, {16'd0,             shifted[15:0]}};
            MEM_W:  return {32'd0, shifted[31:0]};
            MEM_D:  return beat;
            default: return {32'd0, shifted[31:0]};
        endcase
    endfunction

    function automatic logic [31:0] eval_amo(input amo_op_t op, input logic [31:0] old_v, input logic [31:0] rs2_v);
        case (op)
            AMO_SWAP: return rs2_v;
            AMO_ADD:  return old_v + rs2_v;
            AMO_XOR:  return old_v ^ rs2_v;
            AMO_AND:  return old_v & rs2_v;
            AMO_OR:   return old_v | rs2_v;
            AMO_MIN:  return ($signed(old_v) < $signed(rs2_v)) ? old_v : rs2_v;
            AMO_MAX:  return ($signed(old_v) > $signed(rs2_v)) ? old_v : rs2_v;
            AMO_MINU: return (old_v < rs2_v) ? old_v : rs2_v;
            AMO_MAXU: return (old_v > rs2_v) ? old_v : rs2_v;
            default:  return rs2_v;
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // CPU lookup decode (valid in DC_LOOKUP and DC_LOCK_LOOKUP)
    // -------------------------------------------------------------------------
    logic [INDEX_W-1:0] cpu_idx;
    logic [TAG_W-1:0]   cpu_tag;
    logic               hit_w0;
    logic               hit_w1;
    logic               any_hit;
    logic               hit_way;
    cache_state_t       hit_state;
    logic [63:0]        hit_beat;
    logic               cpu_needs_write;
    logic               snoop_conflict;
    logic               victim_way_comb;
    cache_state_t       victim_state_comb;
    logic [TAG_W-1:0]   victim_tag_comb;
    logic [31:0]        amo_old_word;
    logic [31:0]        amo_new_word;

    logic [INDEX_W-1:0] cpu_st_rd_idx;
    logic               cpu_st_rd_en;
    logic [INDEX_W-1:0] cpu_st_latched_idx;
    logic               sn_st_rd_en;
    logic [INDEX_W-1:0] sn_st_rd_idx;
    cache_state_t       cpu_st_w0;
    cache_state_t       cpu_st_w1;
    logic               cpu_lru_rd;

    // 2R1W distributed LUTRAM per way for MESI state (indexed by latched FF indices
    // cpu_st_latched_idx / sn_idx_r -> fast read/write timing and coherent same-edge
    // updates without write-forward muxes) and 1R1W synchronous BRAM for LRU.
    logic               st_we_w0;
    logic               st_we_w1;
    logic [INDEX_W-1:0] st_ram_waddr;
    logic [1:0]         st_ram_wdata;
    logic [1:0][1:0]    state_w0_rd;
    logic [1:0][1:0]    state_w1_rd;

    logic               lru_ram_we;
    logic [INDEX_W-1:0] lru_ram_waddr;
    logic               lru_ram_wdata;
    logic               lru_bram_rd0;
    logic               lru_fwd_v;
    logic [INDEX_W-1:0] lru_fwd_addr;
    logic               lru_fwd_val;

    assign clean_hit_dirty = (!clean_way && cpu_st_w0 == MODIFIED) ||
                             ( clean_way && cpu_st_w1 == MODIFIED);

    always_comb begin
        cpu_st_rd_en  = cpu_rd_en;
        cpu_st_rd_idx = cpu_tag_rd_idx;
        if (dc_state == DC_IDLE && clean_req && !clean_done) begin
            cpu_st_rd_en  = 1'b1;
            cpu_st_rd_idx = '0;
        end
        else if (dc_state == DC_CLEAN_SCAN) begin
            cpu_st_rd_en  = 1'b1;
            if (sn_state == SN_IDLE && !clean_hit_dirty && clean_way && (clean_idx != INDEX_W'(SETS - 1))) begin
                cpu_st_rd_idx = clean_idx + INDEX_W'(1);
            end
            else begin
                cpu_st_rd_idx = clean_idx;
            end
        end
        else if (dc_state == DC_CLEAN_WB_RD || dc_state == DC_CLEAN_WB_BUS) begin
            cpu_st_rd_en  = 1'b1;
            cpu_st_rd_idx = clean_idx;
        end
    end

    lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(INDEX_W), .READ_PORTS(2)) state_ram_w0 (
        .clk(clk),
        .write_enable(st_we_w0),
        .write_address(st_ram_waddr),
        .write_data(st_ram_wdata),
        .read_address({sn_idx_r, cpu_st_latched_idx}),
        .read_data(state_w0_rd)
    );

    lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(INDEX_W), .READ_PORTS(2)) state_ram_w1 (
        .clk(clk),
        .write_enable(st_we_w1),
        .write_address(st_ram_waddr),
        .write_data(st_ram_wdata),
        .read_address({sn_idx_r, cpu_st_latched_idx}),
        .read_data(state_w1_rd)
    );

    block_ram #(.WIDTH(1), .WORDS(SETS), .READ_PORTS(1), .WRITE_LANES(1)) lru_ram (
        .clk(clk),
        .write_enable(lru_ram_we),
        .write_address(lru_ram_waddr),
        .write_data(lru_ram_wdata),
        .read_enable(cpu_rd_en),
        .read_address(cpu_tag_rd_idx),
        .read_data(lru_bram_rd0)
    );

    assign cpu_st_w0  = cache_state_t'(state_w0_rd[0]);
    assign cpu_st_w1  = cache_state_t'(state_w1_rd[0]);
    assign cpu_lru_rd = (lru_fwd_v && (lru_fwd_addr == cpu_idx)) ? lru_fwd_val : lru_bram_rd0;

    assign cpu_idx         = req_addr_r[OFFSET_W +: INDEX_W];
    assign cpu_tag         = req_addr_r[31 -: TAG_W];
    assign hit_w0          = (cpu_st_w0 != INVALID) && (tag_rd0_w0 == cpu_tag);
    assign hit_w1          = (cpu_st_w1 != INVALID) && (tag_rd0_w1 == cpu_tag);
    assign any_hit         = hit_w0 || hit_w1;
    assign hit_way         = hit_w1;
    assign hit_state       = hit_w1 ? cpu_st_w1 : cpu_st_w0;
    assign hit_beat        = hit_w1 ? data_rd0_w1 : data_rd0_w0;
    assign cpu_needs_write = req_write_r || (req_atomic_r && req_amo_op_r != AMO_LR);
    // Avoid racing with snoop state/data update; giving SN_TAG_RD priority over
    // DC_LOOKUP/DC_LOCK_LOOKUP keeps st_ram_waddr 100% pure-FF (off tag_ram/state_ram).
    assign snoop_conflict  = (sn_state == SN_TAG_RD) || ((sn_state != SN_IDLE) && (sn_idx_r == cpu_idx));

    always_comb begin
        if (cpu_st_w0 == INVALID) begin
            victim_way_comb   = 1'b0;
            victim_state_comb = cpu_st_w0;
            victim_tag_comb   = tag_rd0_w0;
        end
        else if (cpu_st_w1 == INVALID) begin
            victim_way_comb   = 1'b1;
            victim_state_comb = cpu_st_w1;
            victim_tag_comb   = tag_rd0_w1;
        end
        else begin
            victim_way_comb   = cpu_lru_rd;
            victim_state_comb = cpu_lru_rd ? cpu_st_w1 : cpu_st_w0;
            victim_tag_comb   = cpu_lru_rd ? tag_rd0_w1 : tag_rd0_w0;
        end
    end

    assign amo_old_word = req_addr_r[2] ? hit_beat[63:32] : hit_beat[31:0];
    assign amo_new_word = (req_amo_op_r == AMO_SC) ? req_wdata_r[31:0]
                                                   : eval_amo(req_amo_op_r, amo_old_word_r, req_wdata_r[31:0]);

    // -------------------------------------------------------------------------
    // BRAM write-enable generation (for store hit, AMO write, refill beat)
    // -------------------------------------------------------------------------
    logic do_store_hit;
    logic do_amo_write;
    logic do_refill_beat;

    assign do_store_hit = (dc_state == DC_LOOKUP) && !snoop_conflict && any_hit &&
                          !req_atomic_r && req_write_r && (hit_state inside {EXCLUSIVE, MODIFIED});
    assign do_amo_write = (dc_state == DC_AMO_WRITE);
    assign do_refill_beat = (dc_state == DC_REFILL) && !bus.data_wait && !bus.data_error;

    logic [7:0] store_hit_mask;
    logic [7:0] amo_write_mask;
    assign store_hit_mask = calc_byte_mask(req_size_r, req_addr_r[2:0]);
    assign amo_write_mask = req_addr_r[2] ? 8'hf0 : 8'h0f;

    always_comb begin
        tag_we_w0    = 1'b0;
        tag_we_w1    = 1'b0;
        tag_wr_idx   = cpu_idx;
        tag_wr_val   = cpu_tag;
        data_we_w0   = 8'h00;
        data_we_w1   = 8'h00;
        data_wr_addr = req_addr_r[3 +: DATA_ADDR_W];
        data_wr_val  = 64'd0;

        if (do_store_hit) begin
            data_we_w0   = !hit_way ? store_hit_mask : 8'h00;
            data_we_w1   =  hit_way ? store_hit_mask : 8'h00;
            data_wr_addr = req_addr_r[3 +: DATA_ADDR_W];
            data_wr_val  = format_store_data(req_size_r, req_addr_r[2:0], req_wdata_r);
        end
        else if (do_amo_write) begin
            data_we_w0   = !amo_hit_way_r ? amo_write_mask : 8'h00;
            data_we_w1   =  amo_hit_way_r ? amo_write_mask : 8'h00;
            data_wr_addr = req_addr_r[3 +: DATA_ADDR_W];
            data_wr_val  = {amo_new_word_r, amo_new_word_r};
        end
        else if (do_refill_beat) begin
            tag_we_w0    = !miss_way && (beat_cnt == LAST_BEAT);
            tag_we_w1    =  miss_way && (beat_cnt == LAST_BEAT);
            tag_wr_idx   = cpu_idx;
            tag_wr_val   = cpu_tag;
            data_we_w0   = !miss_way ? 8'hff : 8'h00;
            data_we_w1   =  miss_way ? 8'hff : 8'h00;
            data_wr_addr = {cpu_idx, beat_cnt};
            data_wr_val  = bus.data_read_data;
        end
    end

    // -------------------------------------------------------------------------
    // Fabric & Coherence Bus Outputs (registered in parallel with dc_state for
    // 0-cycle latency and pure-FF Q-to-fabric timing!)
    // -------------------------------------------------------------------------
    logic               bus_data_read_r;
    logic               bus_data_write_r;
    logic [31:0]        bus_data_addr_r;
    logic [63:0]        bus_data_wdata_r;
    logic [7:0]         bus_data_mask_r;
    coherent_request_t  coh_req_r;

    assign bus.data_read       = bus_data_read_r;
    assign bus.data_write      = bus_data_write_r;
    assign bus.data_address    = bus_data_addr_r;
    assign bus.data_write_data = bus_data_wdata_r;
    assign bus.data_mask       = bus_data_mask_r;
    assign coh.request         = coh_req_r;

    // Hold SNOOP_PENDING for 1 cycle in SN_ANSWER if DC_UPGRADE / DC_WB_BUS /
    // DC_CLEAN_WB_BUS is withdrawing/replacing coh_req_r on this edge so
    // tile_fabric_cdc's TX_ANSWER always samples the withdrawn request.
    logic sn_wait_withdraw;
    assign sn_wait_withdraw =
        ((dc_state == DC_UPGRADE) && upg_inv_r) ||
        ((dc_state == DC_WB_BUS) && (beat_cnt == '0) && !wb_dirty_r) ||
        ((dc_state == DC_CLEAN_WB_BUS) && (beat_cnt == '0) && !wb_dirty_r);

    assign coh.lock           = lock_held;
    assign coh.lock_address   = lock_addr_r;
    assign coh.snoop_response = (sn_state == SN_ANSWER && !sn_wait_withdraw) ? sn_resp_r : SNOOP_PENDING;
    assign coh.snoop_line     = sn_line_r;

    // -------------------------------------------------------------------------
    // Core response outputs
    // -------------------------------------------------------------------------
    // Fast-path 1-cycle hit completion directly from DC_LOOKUP (loads & stores!)
    logic fast_load_hit;
    logic dc_pipe_next;
    logic skid_clear;
    logic skid_pop;
    logic skid_push;

    assign fast_load_hit = (dc_state == DC_LOOKUP) && !snoop_conflict && any_hit &&
                           !req_write_r && (!req_atomic_r || req_amo_op_r == AMO_LR);
    // Pipeline next RAM load/store directly from DC_LOOKUP -> DC_LOOKUP on hit
    // (1.00 op/cycle L1 throughput; conservative 3-bit beat-offset RAW guard avoids
    // 32-bit AGU upper carry chain on dc_pipe_next).
    assign dc_pipe_next  = (dc_state == DC_LOOKUP) && (fast_load_hit || do_store_hit) &&
                           (skid_count == 2'd0) && req_valid && !clean_req &&
                           !req_misaligned_comb && req_in_ram_comb && !req_atomic &&
                           !(req_write_r && !req_write && (req_addr[5:3] == req_addr_r[5:3]));
    assign skid_clear    = ((dc_state == DC_REFILL) || (dc_state == DC_UNCACHED)) &&
                           !bus.data_wait && bus.data_error;
    assign skid_pop      = (dc_state == DC_IDLE) && !(clean_req && !clean_done) && (skid_count != 2'd0);
    assign skid_push     = req_valid && !skid_clear && !dc_pipe_next &&
                           !((dc_state == DC_IDLE) && !(clean_req && !clean_done) && (skid_count == 2'd0));

    logic [63:0] ext_load_w0;
    logic [63:0] ext_load_w1;
    assign ext_load_w0     = extract_load_data(req_size_r, req_addr_r[2:0], data_rd0_w0);
    assign ext_load_w1     = extract_load_data(req_size_r, req_addr_r[2:0], data_rd0_w1);
    assign resp_valid      = fast_load_hit || do_store_hit || (dc_state == DC_RESPOND);
    assign resp_fault      = (dc_state == DC_RESPOND) ? resp_fault_r : 1'b0;
    assign resp_misaligned = (dc_state == DC_RESPOND) ? resp_misaligned_r : 1'b0;
    assign resp_rdata      = fast_load_hit ? (hit_w1 ? ext_load_w1 : ext_load_w0)
                                           : resp_rdata_r;

    // -------------------------------------------------------------------------
    // Factored Single-Port Metadata Write Controls (CPU + Snoop)
    // -------------------------------------------------------------------------
    logic         sn_hit_w0;
    logic         sn_hit_w1;
    logic         sn_match_way;
    cache_state_t sn_st_w0;
    cache_state_t sn_st_w1;
    cache_state_t sn_match_state;
    logic         wb_still_dirty;

    assign sn_st_w0       = cache_state_t'(state_w0_rd[1]);
    assign sn_st_w1       = cache_state_t'(state_w1_rd[1]);
    assign sn_hit_w0      = (sn_st_w0 != INVALID) && (tag_rd1_w0 == sn_tag_r);
    assign sn_hit_w1      = (sn_st_w1 != INVALID) && (tag_rd1_w1 == sn_tag_r);
    assign sn_match_way   = sn_hit_w1;
    assign sn_match_state = sn_match_way ? sn_st_w1 : sn_st_w0;
    assign wb_still_dirty = wb_dirty_r;

    logic               sn_st_we_w0;
    logic               sn_st_we_w1;
    cache_state_t       sn_st_wr_val;
    logic               cpu_nonlookup_st_active;
    logic               sn_st_blocked;

    logic               cpu_st_we_w0;
    logic               cpu_st_we_w1;
    logic               cpu_st_any_we;
    logic [INDEX_W-1:0] cpu_st_wr_idx;
    cache_state_t       cpu_st_wr_val;

    logic               cpu_lru_we;
    logic               cpu_lru_val;

    assign cpu_st_any_we           = cpu_st_we_w0 || cpu_st_we_w1;
    // Pure-FF gate for non-lookup states that may write state_ram; DC_LOOKUP and
    // DC_LOCK_LOOKUP defer via snoop_conflict during SN_TAG_RD.
    assign cpu_nonlookup_st_active = (dc_state == DC_AMO_WRITE) ||
                                     (dc_state == DC_WB_READ && !wb_dirty_r) ||
                                     (dc_state == DC_WB_BUS && !bus.data_wait) ||
                                     (dc_state == DC_REFILL && !bus.data_wait) ||
                                     (dc_state == DC_UPGRADE && !coh.upgrade_wait) ||
                                     (dc_state == DC_CLEAN_WB_BUS && !bus.data_wait);
    assign sn_st_blocked           = (sn_state == SN_TAG_RD) && cpu_nonlookup_st_active;

    always_comb begin
        sn_st_we_w0  = 1'b0;
        sn_st_we_w1  = 1'b0;
        sn_st_wr_val = INVALID;

        if (coh.snoop_command == SNOOP_WRITE_FAILED) begin
            sn_st_we_w0  = !sn_hit_way;
            sn_st_we_w1  =  sn_hit_way;
            sn_st_wr_val = INVALID;
        end
        else if (sn_state == SN_TAG_RD && !sn_st_blocked && (sn_hit_w0 || sn_hit_w1)) begin
            sn_st_we_w0  = !sn_match_way;
            sn_st_we_w1  =  sn_match_way;
            sn_st_wr_val = (sn_cmd_r == SNOOP_INVALIDATE) ? INVALID : SHARED;
        end

        cpu_st_we_w0  = 1'b0;
        cpu_st_we_w1  = 1'b0;
        cpu_st_wr_idx = cpu_idx;
        cpu_st_wr_val = INVALID;
        cpu_lru_we    = 1'b0;
        cpu_lru_val   = 1'b0;

        case (dc_state)
            DC_LOOKUP: begin
                if (!snoop_conflict) begin
                    if (fast_load_hit) begin
                        cpu_lru_we  = 1'b1;
                        cpu_lru_val = !hit_way;
                    end
                    else if (do_store_hit) begin
                        cpu_st_we_w0  = !hit_way;
                        cpu_st_we_w1  =  hit_way;
                        cpu_st_wr_idx = cpu_idx;
                        cpu_st_wr_val = MODIFIED;
                        cpu_lru_we    = 1'b1;
                        cpu_lru_val   = !hit_way;
                    end
                    else if (!(any_hit && req_write_r && hit_state == SHARED) &&
                             (victim_state_comb != MODIFIED)) begin
                        cpu_st_we_w0  = !victim_way_comb;
                        cpu_st_we_w1  =  victim_way_comb;
                        cpu_st_wr_idx = cpu_idx;
                        cpu_st_wr_val = INVALID;
                    end
                end
            end

            DC_LOCK_LOOKUP: begin
                if (!snoop_conflict && !(req_amo_op_r == AMO_SC && (!res_valid || res_line != req_addr_r[31:OFFSET_W]))) begin
                    if (any_hit && (hit_state inside {EXCLUSIVE, MODIFIED})) begin
                    end
                    else if (!(any_hit && hit_state == SHARED) && (victim_state_comb != MODIFIED)) begin
                        cpu_st_we_w0  = !victim_way_comb;
                        cpu_st_we_w1  =  victim_way_comb;
                        cpu_st_wr_idx = cpu_idx;
                        cpu_st_wr_val = INVALID;
                    end
                end
            end

            DC_AMO_WRITE: begin
                cpu_st_we_w0  = !amo_hit_way_r;
                cpu_st_we_w1  =  amo_hit_way_r;
                cpu_st_wr_idx = cpu_idx;
                cpu_st_wr_val = MODIFIED;
                cpu_lru_we    = 1'b1;
                cpu_lru_val   = !amo_hit_way_r;
            end

            DC_WB_READ: begin
                if (!wb_still_dirty) begin
                    cpu_st_we_w0  = !miss_way;
                    cpu_st_we_w1  =  miss_way;
                    cpu_st_wr_idx = wb_idx;
                    cpu_st_wr_val = INVALID;
                end
            end

            DC_WB_BUS: begin
                if ((beat_cnt == '0 && sn_state == SN_ANSWER && !wb_still_dirty) ||
                        (!bus.data_wait && (bus.data_error || beat_cnt == LAST_BEAT))) begin
                    cpu_st_we_w0  = !miss_way;
                    cpu_st_we_w1  =  miss_way;
                    cpu_st_wr_idx = wb_idx;
                    cpu_st_wr_val = INVALID;
                end
            end

            DC_REFILL: begin
                if (!bus.data_wait) begin
                    if (bus.data_error) begin
                        cpu_st_we_w0  = !miss_way;
                        cpu_st_we_w1  =  miss_way;
                        cpu_st_wr_idx = cpu_idx;
                        cpu_st_wr_val = INVALID;
                    end
                    else if (beat_cnt == LAST_BEAT) begin
                        cpu_st_we_w0  = !miss_way;
                        cpu_st_we_w1  =  miss_way;
                        cpu_st_wr_idx = cpu_idx;
                        cpu_st_wr_val = refill_exclusive ? EXCLUSIVE : (coh.shared ? SHARED : EXCLUSIVE);
                        cpu_lru_we    = 1'b1;
                        cpu_lru_val   = !miss_way;
                    end
                end
            end

            DC_UPGRADE: begin
                if (!(sn_state == SN_ANSWER && upg_inv_r) &&
                        !coh.upgrade_wait) begin
                    cpu_st_we_w0  = !miss_way;
                    cpu_st_we_w1  =  miss_way;
                    cpu_st_wr_idx = cpu_idx;
                    cpu_st_wr_val = EXCLUSIVE;
                end
            end

            DC_CLEAN_WB_BUS: begin
                if (!(beat_cnt == '0 && sn_state == SN_ANSWER && !wb_still_dirty) &&
                        !bus.data_wait && (bus.data_error || beat_cnt == LAST_BEAT)) begin
                    cpu_st_we_w0  = !miss_way;
                    cpu_st_we_w1  =  miss_way;
                    cpu_st_wr_idx = wb_idx;
                    cpu_st_wr_val = bus.data_error ? INVALID : SHARED;
                end
            end

            default: begin
            end
        endcase
    end

    always_comb begin
        // Pure-FF state_ram write address mux (zero dependency on tag_ram or state_ram!).
        if (dc_state == DC_INIT) begin
            st_ram_waddr = init_idx;
            st_we_w0     = 1'b1;
            st_we_w1     = 1'b1;
            st_ram_wdata = 2'(INVALID);
        end
        else if ((coh.snoop_command == SNOOP_WRITE_FAILED) || ((sn_state == SN_TAG_RD) && !sn_st_blocked)) begin
            st_ram_waddr = sn_idx_r;
            st_we_w0     = sn_st_we_w0;
            st_we_w1     = sn_st_we_w1;
            st_ram_wdata = 2'(sn_st_wr_val);
        end
        else begin
            st_ram_waddr = (dc_state inside {DC_WB_READ, DC_WB_BUS, DC_CLEAN_WB_BUS}) ? wb_idx : cpu_idx;
            st_we_w0     = cpu_st_we_w0;
            st_we_w1     = cpu_st_we_w1;
            st_ram_wdata = 2'(cpu_st_wr_val);
        end

        lru_ram_we    = (dc_state == DC_INIT) || cpu_lru_we;
        lru_ram_waddr = (dc_state == DC_INIT) ? init_idx : cpu_idx;
        lru_ram_wdata = (dc_state == DC_INIT) ? 1'b0     : cpu_lru_val;
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            dc_state          <= DC_INIT;
            sn_state          <= SN_IDLE;
            init_idx          <= '0;
            res_valid         <= 1'b0;
            res_line          <= '0;
            req_write_r       <= 1'b0;
            req_atomic_r      <= 1'b0;
            req_amo_op_r      <= AMO_LR;
            req_size_r        <= MEM_W;
            req_addr_r        <= 32'd0;
            req_wdata_r       <= 64'd0;
            req_is_ram_r      <= 1'b0;
            miss_way          <= 1'b0;
            wb_tag            <= '0;
            wb_idx            <= '0;
            beat_cnt          <= '0;
            wb_rd_cnt         <= '0;
            wb_buf            <= '0;
            refill_exclusive  <= 1'b0;
            lock_held         <= 1'b0;
            lock_addr_r       <= 32'd0;
            amo_hit_way_r     <= 1'b0;
            amo_old_word_r    <= 32'd0;
            amo_new_word_r    <= 32'd0;
            wb_dirty_r        <= 1'b0;
            upg_inv_r         <= 1'b0;
            cpu_st_latched_idx<= '0;
            lru_fwd_v         <= 1'b0;
            lru_fwd_addr      <= '0;
            lru_fwd_val       <= 1'b0;
            clean_idx         <= '0;
            clean_way         <= 1'b0;
            clean_wb_active   <= 1'b0;
            clean_done        <= 1'b0;
            mwberr_event      <= 1'b0;
            mwberr_addr       <= 32'd0;
            resp_rdata_r      <= 64'd0;
            resp_fault_r      <= 1'b0;
            resp_misaligned_r <= 1'b0;
            sn_cmd_r          <= SNOOP_NONE;
            sn_addr_r         <= 32'd0;
            sn_idx_r          <= '0;
            sn_tag_r          <= '0;
            sn_hit_way        <= 1'b0;
            sn_hit_dirty      <= 1'b0;
            sn_rd_cnt         <= '0;
            sn_resp_r         <= SNOOP_MISS;
            sn_line_r         <= '0;
            bus_data_read_r   <= 1'b0;
            bus_data_write_r  <= 1'b0;
            bus_data_addr_r   <= 32'd0;
            bus_data_wdata_r  <= 64'd0;
            bus_data_mask_r   <= 8'hff;
            coh_req_r         <= COHERENT_NONE;
            skid_mem[0]       <= '0;
            skid_mem[1]       <= '0;
            skid_head         <= 1'b0;
            skid_tail         <= 1'b0;
            skid_count        <= 2'd0;
        end
        else begin
            mwberr_event <= 1'b0;
            if (!clean_req) begin
                clean_done <= 1'b0;
            end

            // Track state_ram read index and 1-cycle lru_ram write-forward.
            if (cpu_st_rd_en) begin
                cpu_st_latched_idx <= cpu_st_rd_idx;
            end
            lru_fwd_v <= lru_ram_we;
            if (lru_ram_we) begin
                lru_fwd_addr <= lru_ram_waddr;
                lru_fwd_val  <= lru_ram_wdata;
            end

            // Track snoop downgrades/invalidations against active WB or UPGRADE line.
            if ((sn_st_we_w0 && (sn_idx_r == wb_idx) && !miss_way) ||
                    (sn_st_we_w1 && (sn_idx_r == wb_idx) && miss_way)) begin
                wb_dirty_r <= 1'b0;
            end
            if ((sn_st_we_w0 && (sn_idx_r == cpu_idx) && !miss_way && (sn_st_wr_val == INVALID)) ||
                    (sn_st_we_w1 && (sn_idx_r == cpu_idx) && miss_way && (sn_st_wr_val == INVALID))) begin
                upg_inv_r <= 1'b1;
            end

            // Unified 2-entry skid FIFO update. Decouple skid_mem data write CE from
            // tag_ram_0 -> dc_pipe_next -> skid_push (skid_tail is always free when count < 2).
            if (req_valid && (skid_count != 2'd2)) begin
                skid_mem[skid_tail] <= incoming_req;
            end
            if (skid_clear) begin
                skid_head  <= 1'b0;
                skid_tail  <= 1'b0;
                skid_count <= 2'd0;
            end
            else begin
                if (skid_push) begin
                    skid_tail <= ~skid_tail;
                end
                if (skid_pop) begin
                    skid_head <= ~skid_head;
                end
                skid_count <= skid_count + {1'b0, skid_push} - {1'b0, skid_pop};
            end

            // =================================================================
            // 1. Snoop FSM (runs independently on Port 1)
            // =================================================================
            if (coh.snoop_command == SNOOP_WRITE_FAILED) begin
                mwberr_event <= 1'b1;
                mwberr_addr  <= {coh.snoop_address[31:OFFSET_W], {OFFSET_W{1'b0}}};
                sn_state     <= SN_IDLE;
            end
            else begin
                case (sn_state)
                    SN_IDLE: begin
                        if (coh.snoop_command inside {SNOOP_READ, SNOOP_INVALIDATE}) begin
                            sn_cmd_r  <= coh.snoop_command;
                            sn_addr_r <= coh.snoop_address;
                            sn_idx_r  <= coh.snoop_address[OFFSET_W +: INDEX_W];
                            sn_tag_r  <= coh.snoop_address[31 -: TAG_W];
                            if (res_valid && res_line == coh.snoop_address[31:OFFSET_W]) begin
                                res_valid <= 1'b0;
                            end
                            if (dc_state == DC_INIT) begin
                                sn_resp_r <= SNOOP_MISS;
                                sn_state  <= SN_ANSWER;
                            end
                            else begin
                                sn_state <= SN_TAG_RD;
                            end
                        end
                    end

                    SN_TAG_RD: begin
                        if (res_valid && (res_line == sn_addr_r[31:OFFSET_W])) begin
                            res_valid <= 1'b0;
                        end
                        if (!sn_st_blocked) begin
                            if (sn_hit_w0 || sn_hit_w1) begin
                                sn_hit_way   <= sn_match_way;
                                sn_hit_dirty <= (sn_match_state == MODIFIED);
                                if (sn_match_state == MODIFIED) begin
                                    sn_rd_cnt <= '0;
                                    sn_state  <= SN_DATA_RD;
                                end
                                else begin
                                    // Clean snoop hit does not need to stream line data.
                                    sn_resp_r <= SNOOP_CLEAN;
                                    sn_state  <= SN_ANSWER;
                                end
                            end
                            else begin
                                sn_resp_r <= SNOOP_MISS;
                                sn_state  <= SN_ANSWER;
                            end
                        end
                    end

                    SN_DATA_RD: begin
                        // Capture beat sn_rd_cnt (read on previous cycle).
                        sn_line_r[sn_rd_cnt[LINE_BEAT_W-1:0]] <= sn_hit_way ? data_rd1_w1 : data_rd1_w0;
                        if (sn_rd_cnt == (LINE_BEAT_W + 1)'(LINE_BEATS - 1)) begin
                            sn_resp_r <= sn_hit_dirty ? SNOOP_DIRTY : SNOOP_CLEAN;
                            sn_state  <= SN_ANSWER;
                        end
                        else begin
                            sn_rd_cnt <= sn_rd_cnt + (LINE_BEAT_W + 1)'(1);
                        end
                    end

                    SN_ANSWER: begin
                        if (coh.snoop_command == SNOOP_NONE) begin
                            sn_state <= SN_IDLE;
                        end
                    end

                    default: begin
                        sn_state <= SN_IDLE;
                    end
                endcase
            end

            // =================================================================
            // 2. Main CPU FSM (Port 0)
            // =================================================================
            case (dc_state)
                DC_INIT: begin
                    if (init_idx == INDEX_W'(SETS - 1)) begin
                        dc_state <= DC_IDLE;
                    end
                    else begin
                        init_idx <= init_idx + INDEX_W'(1);
                    end
                end

                DC_IDLE: begin
                    if (clean_req && !clean_done) begin
                        clean_idx       <= '0;
                        clean_way       <= 1'b0;
                        clean_wb_active <= 1'b1;
                        dc_state        <= DC_CLEAN_SCAN;
                    end
                    else if (idle_valid) begin
                        req_write_r  <= idle_req.write;
                        req_atomic_r <= idle_req.atomic;
                        req_amo_op_r <= idle_req.amo_op;
                        req_size_r   <= idle_req.size;
                        req_addr_r   <= idle_req.addr;
                        req_wdata_r  <= idle_req.wdata;
                        req_is_ram_r <= idle_req.in_ram;

                        if (idle_req.misaligned) begin
                            resp_fault_r      <= 1'b0;
                            resp_misaligned_r <= 1'b1;
                            resp_rdata_r      <= 64'd0;
                            dc_state          <= DC_RESPOND;
                        end
                        else if (idle_req.atomic) begin
                            if (idle_req.amo_op == AMO_SC && !res_valid) begin
                                resp_fault_r      <= 1'b0;
                                resp_misaligned_r <= 1'b0;
                                resp_rdata_r      <= 64'd1;
                                dc_state          <= DC_RESPOND;
                            end
                            else if (!idle_req.in_ram) begin
                                if (idle_req.amo_op == AMO_SC) begin
                                    res_valid <= 1'b0;
                                end
                                resp_fault_r      <= 1'b1;
                                resp_misaligned_r <= 1'b0;
                                resp_rdata_r      <= 64'd0;
                                dc_state          <= DC_RESPOND;
                            end
                            else if (idle_req.amo_op == AMO_SC && res_line != idle_req.addr[31:OFFSET_W]) begin
                                res_valid         <= 1'b0;
                                resp_fault_r      <= 1'b0;
                                resp_misaligned_r <= 1'b0;
                                resp_rdata_r      <= 64'd1;
                                dc_state          <= DC_RESPOND;
                            end
                            else if (idle_req.amo_op == AMO_LR) begin
                                dc_state <= DC_LOOKUP;
                            end
                            else begin
                                lock_held   <= 1'b1;
                                lock_addr_r <= {idle_req.addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                                dc_state    <= DC_LOCK_WAIT;
                            end
                        end
                        else if (!idle_req.in_ram) begin
                            dc_state <= DC_UNCACHED_PREP;
                        end
                        else begin
                            dc_state <= DC_LOOKUP;
                        end
                    end
                end

                DC_UNCACHED_PREP: begin
                    bus_data_read_r  <= !req_write_r;
                    bus_data_write_r <= req_write_r;
                    bus_data_addr_r  <= {req_addr_r[31:3], 3'b000};
                    bus_data_wdata_r <= format_store_data(req_size_r, req_addr_r[2:0], req_wdata_r);
                    bus_data_mask_r  <= calc_byte_mask(req_size_r, req_addr_r[2:0]);
                    coh_req_r        <= COHERENT_NONE;
                    dc_state         <= DC_UNCACHED;
                end

                DC_LOOKUP: begin
                    if (snoop_conflict) begin
                        dc_state <= DC_REPLAY;
                    end
                    else if (fast_load_hit) begin
                        if (req_atomic_r && req_amo_op_r == AMO_LR) begin
                            res_valid <= 1'b1;
                            res_line  <= req_addr_r[31:OFFSET_W];
                        end
                        if (dc_pipe_next) begin
                            req_write_r  <= req_write;
                            req_atomic_r <= 1'b0;
                            req_amo_op_r <= req_amo_op;
                            req_size_r   <= req_size;
                            req_addr_r   <= req_addr;
                            req_wdata_r  <= req_wdata;
                            req_is_ram_r <= 1'b1;
                            dc_state     <= DC_LOOKUP;
                        end
                        else begin
                            dc_state <= DC_IDLE;
                        end
                    end
                    else if (do_store_hit) begin
                        if (dc_pipe_next) begin
                            req_write_r  <= req_write;
                            req_atomic_r <= 1'b0;
                            req_amo_op_r <= req_amo_op;
                            req_size_r   <= req_size;
                            req_addr_r   <= req_addr;
                            req_wdata_r  <= req_wdata;
                            req_is_ram_r <= 1'b1;
                            dc_state     <= DC_LOOKUP;
                        end
                        else begin
                            dc_state <= DC_IDLE;
                        end
                    end
                    else if (any_hit && req_write_r && hit_state == SHARED) begin
                        miss_way         <= hit_way;
                        upg_inv_r        <= 1'b0;
                        bus_data_read_r  <= 1'b0;
                        bus_data_write_r <= 1'b0;
                        bus_data_addr_r  <= {req_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        coh_req_r        <= COHERENT_UPGRADE;
                        dc_state         <= DC_UPGRADE;
                    end
                    else begin
                        miss_way         <= victim_way_comb;
                        refill_exclusive <= req_write_r;
                        beat_cnt         <= '0;
                        wb_rd_cnt        <= '0;
                        if (victim_state_comb == MODIFIED) begin
                            wb_tag     <= victim_tag_comb;
                            wb_idx     <= cpu_idx;
                            wb_dirty_r <= 1'b1;
                            dc_state   <= DC_WB_READ;
                        end
                        else begin
                            bus_data_read_r  <= 1'b1;
                            bus_data_write_r <= 1'b0;
                            bus_data_addr_r  <= {req_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_data_mask_r  <= 8'hff;
                            coh_req_r        <= req_write_r ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            dc_state         <= DC_REFILL;
                        end
                    end
                end

                DC_LOCK_WAIT: begin
                    if (!coh.lock_wait) begin
                        dc_state <= DC_LOCK_LOOKUP;
                    end
                end

                DC_LOCK_LOOKUP: begin
                    if (snoop_conflict) begin
                        dc_state <= DC_REPLAY;
                    end
                    else if (req_amo_op_r == AMO_SC && (!res_valid || res_line != req_addr_r[31:OFFSET_W])) begin
                        res_valid         <= 1'b0;
                        lock_held         <= 1'b0;
                        resp_fault_r      <= 1'b0;
                        resp_misaligned_r <= 1'b0;
                        resp_rdata_r      <= 64'd1;
                        dc_state          <= DC_RESPOND;
                    end
                    else if (any_hit && (hit_state inside {EXCLUSIVE, MODIFIED})) begin
                        if (req_amo_op_r == AMO_SC) begin
                            res_valid    <= 1'b0;
                            resp_rdata_r <= 64'd0;
                        end
                        else begin
                            resp_rdata_r <= {32'd0, amo_old_word};
                        end
                        amo_hit_way_r     <= hit_way;
                        amo_old_word_r    <= amo_old_word;
                        resp_fault_r      <= 1'b0;
                        resp_misaligned_r <= 1'b0;
                        dc_state          <= DC_AMO_EXEC;
                    end
                    else if (any_hit && hit_state == SHARED) begin
                        miss_way         <= hit_way;
                        upg_inv_r        <= 1'b0;
                        bus_data_read_r  <= 1'b0;
                        bus_data_write_r <= 1'b0;
                        bus_data_addr_r  <= {req_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        coh_req_r        <= COHERENT_UPGRADE;
                        dc_state         <= DC_UPGRADE;
                    end
                    else begin
                        miss_way         <= victim_way_comb;
                        refill_exclusive <= 1'b1;
                        beat_cnt         <= '0;
                        wb_rd_cnt        <= '0;
                        if (victim_state_comb == MODIFIED) begin
                            wb_tag     <= victim_tag_comb;
                            wb_idx     <= cpu_idx;
                            wb_dirty_r <= 1'b1;
                            dc_state   <= DC_WB_READ;
                        end
                        else begin
                            bus_data_read_r  <= 1'b1;
                            bus_data_write_r <= 1'b0;
                            bus_data_addr_r  <= {req_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_data_mask_r  <= 8'hff;
                            coh_req_r        <= COHERENT_READ_EXCLUSIVE;
                            dc_state         <= DC_REFILL;
                        end
                    end
                end

                DC_AMO_EXEC: begin
                    amo_new_word_r <= amo_new_word;
                    dc_state       <= DC_AMO_WRITE;
                end

                DC_AMO_WRITE: begin
                    lock_held <= 1'b0;
                    dc_state  <= DC_RESPOND;
                end

                DC_WB_READ: begin
                    if (!wb_still_dirty) begin
                        beat_cnt         <= '0;
                        bus_data_read_r  <= 1'b1;
                        bus_data_write_r <= 1'b0;
                        bus_data_addr_r  <= {req_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        bus_data_mask_r  <= 8'hff;
                        coh_req_r        <= refill_exclusive ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                        dc_state         <= DC_REFILL;
                    end
                    else begin
                        if (wb_rd_cnt != '0) begin
                            wb_buf[wb_rd_cnt[LINE_BEAT_W-1:0] - line_beat_t'(1)] <=
                                miss_way ? data_rd0_w1 : data_rd0_w0;
                        end
                        if (wb_rd_cnt == (LINE_BEAT_W + 1)'(LINE_BEATS)) begin
                            beat_cnt         <= '0;
                            bus_data_read_r  <= 1'b0;
                            bus_data_write_r <= 1'b1;
                            bus_data_addr_r  <= {wb_tag, wb_idx, {OFFSET_W{1'b0}}};
                            bus_data_wdata_r <= wb_buf[0];
                            bus_data_mask_r  <= 8'hff;
                            coh_req_r        <= COHERENT_WRITEBACK;
                            dc_state         <= DC_WB_BUS;
                        end
                        else begin
                            wb_rd_cnt <= wb_rd_cnt + (LINE_BEAT_W + 1)'(1);
                        end
                    end
                end

                DC_WB_BUS: begin
                    if (beat_cnt == '0 && sn_state == SN_ANSWER && !wb_still_dirty) begin
                        beat_cnt         <= '0;
                        bus_data_read_r  <= 1'b1;
                        bus_data_write_r <= 1'b0;
                        bus_data_addr_r  <= {req_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                        bus_data_mask_r  <= 8'hff;
                        coh_req_r        <= refill_exclusive ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                        dc_state         <= DC_REFILL;
                    end
                    else if (!bus.data_wait) begin
                        if (bus.data_error) begin
                            mwberr_event     <= 1'b1;
                            mwberr_addr      <= {wb_tag, wb_idx, {OFFSET_W{1'b0}}};
                            beat_cnt         <= '0;
                            bus_data_read_r  <= 1'b1;
                            bus_data_write_r <= 1'b0;
                            bus_data_addr_r  <= {req_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_data_mask_r  <= 8'hff;
                            coh_req_r        <= refill_exclusive ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            dc_state         <= DC_REFILL;
                        end
                        else if (beat_cnt == LAST_BEAT) begin
                            beat_cnt         <= '0;
                            bus_data_read_r  <= 1'b1;
                            bus_data_write_r <= 1'b0;
                            bus_data_addr_r  <= {req_addr_r[31:OFFSET_W], {OFFSET_W{1'b0}}};
                            bus_data_mask_r  <= 8'hff;
                            coh_req_r        <= refill_exclusive ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            dc_state         <= DC_REFILL;
                        end
                        else begin
                            beat_cnt         <= beat_cnt + line_beat_t'(1);
                            bus_data_addr_r  <= {wb_tag, wb_idx, beat_cnt + line_beat_t'(1), 3'b000};
                            bus_data_wdata_r <= wb_buf[beat_cnt + line_beat_t'(1)];
                        end
                    end
                end

                DC_REFILL: begin
                    if (!bus.data_wait) begin
                        if (bus.data_error) begin
                            lock_held         <= 1'b0;
                            resp_fault_r      <= 1'b1;
                            resp_misaligned_r <= 1'b0;
                            resp_rdata_r      <= 64'd0;
                            bus_data_read_r   <= 1'b0;
                            bus_data_write_r  <= 1'b0;
                            coh_req_r         <= COHERENT_NONE;
                            dc_state          <= DC_RESPOND;
                        end
                        else if (beat_cnt == LAST_BEAT) begin
                            bus_data_read_r  <= 1'b0;
                            bus_data_write_r <= 1'b0;
                            coh_req_r        <= COHERENT_NONE;
                            dc_state         <= DC_REPLAY;
                        end
                        else begin
                            beat_cnt        <= beat_cnt + line_beat_t'(1);
                            bus_data_addr_r <= {req_addr_r[31:OFFSET_W], beat_cnt + line_beat_t'(1), 3'b000};
                        end
                    end
                end

                DC_UPGRADE: begin
                    if (sn_state == SN_ANSWER && upg_inv_r) begin
                        bus_data_read_r  <= 1'b0;
                        bus_data_write_r <= 1'b0;
                        coh_req_r        <= COHERENT_NONE;
                        dc_state         <= DC_REPLAY;
                    end
                    else if (!coh.upgrade_wait) begin
                        bus_data_read_r  <= 1'b0;
                        bus_data_write_r <= 1'b0;
                        coh_req_r        <= COHERENT_NONE;
                        dc_state         <= DC_REPLAY;
                    end
                end

                DC_REPLAY: begin
                    dc_state <= lock_held ? DC_LOCK_LOOKUP : DC_LOOKUP;
                end

                DC_UNCACHED: begin
                    if (!bus.data_wait) begin
                        resp_fault_r      <= bus.data_error;
                        resp_misaligned_r <= 1'b0;
                        resp_rdata_r      <= extract_load_data(req_size_r, req_addr_r[2:0], bus.data_read_data);
                        bus_data_read_r   <= 1'b0;
                        bus_data_write_r  <= 1'b0;
                        coh_req_r         <= COHERENT_NONE;
                        dc_state          <= DC_RESPOND;
                    end
                end

                DC_CLEAN_SCAN: begin
                    if (sn_state != SN_IDLE) begin
                    end
                    else if (clean_hit_dirty) begin
                        wb_idx     <= clean_idx;
                        miss_way   <= clean_way;
                        wb_dirty_r <= 1'b1;
                        beat_cnt   <= '0;
                        wb_rd_cnt  <= '0;
                        dc_state   <= DC_CLEAN_WB_RD;
                    end
                    else if (!clean_way) begin
                        clean_way <= 1'b1;
                    end
                    else if (clean_idx == INDEX_W'(SETS - 1)) begin
                        clean_wb_active <= 1'b0;
                        clean_done      <= 1'b1;
                        dc_state        <= DC_IDLE;
                    end
                    else begin
                        clean_way <= 1'b0;
                        clean_idx <= clean_idx + INDEX_W'(1);
                    end
                end

                DC_CLEAN_WB_RD: begin
                    if (!wb_still_dirty) begin
                        dc_state <= DC_CLEAN_SCAN;
                    end
                    else begin
                        if (wb_rd_cnt == (LINE_BEAT_W + 1)'(1)) begin
                            wb_tag <= miss_way ? tag_rd0_w1 : tag_rd0_w0;
                        end
                        if (wb_rd_cnt != '0) begin
                            wb_buf[wb_rd_cnt[LINE_BEAT_W-1:0] - line_beat_t'(1)] <=
                                miss_way ? data_rd0_w1 : data_rd0_w0;
                        end
                        if (wb_rd_cnt == (LINE_BEAT_W + 1)'(LINE_BEATS)) begin
                            beat_cnt         <= '0;
                            bus_data_read_r  <= 1'b0;
                            bus_data_write_r <= 1'b1;
                            bus_data_addr_r  <= {wb_tag, wb_idx, {OFFSET_W{1'b0}}};
                            bus_data_wdata_r <= wb_buf[0];
                            bus_data_mask_r  <= 8'hff;
                            coh_req_r        <= COHERENT_WRITEBACK;
                            dc_state         <= DC_CLEAN_WB_BUS;
                        end
                        else begin
                            wb_rd_cnt <= wb_rd_cnt + (LINE_BEAT_W + 1)'(1);
                        end
                    end
                end

                DC_CLEAN_WB_BUS: begin
                    if (beat_cnt == '0 && sn_state == SN_ANSWER && !wb_still_dirty) begin
                        bus_data_read_r  <= 1'b0;
                        bus_data_write_r <= 1'b0;
                        coh_req_r        <= COHERENT_NONE;
                        dc_state         <= DC_CLEAN_SCAN;
                    end
                    else if (!bus.data_wait) begin
                        if (bus.data_error) begin
                            mwberr_event <= 1'b1;
                            mwberr_addr  <= {wb_tag, wb_idx, {OFFSET_W{1'b0}}};
                        end
                        if (bus.data_error || beat_cnt == LAST_BEAT) begin
                            bus_data_read_r  <= 1'b0;
                            bus_data_write_r <= 1'b0;
                            coh_req_r        <= COHERENT_NONE;
                            dc_state         <= DC_CLEAN_SCAN;
                        end
                        else begin
                            beat_cnt         <= beat_cnt + line_beat_t'(1);
                            bus_data_addr_r  <= {wb_tag, wb_idx, beat_cnt + line_beat_t'(1), 3'b000};
                            bus_data_wdata_r <= wb_buf[beat_cnt + line_beat_t'(1)];
                        end
                    end
                end

                DC_RESPOND: begin
                    dc_state <= DC_IDLE;
                end

                default: begin
                    dc_state <= DC_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
