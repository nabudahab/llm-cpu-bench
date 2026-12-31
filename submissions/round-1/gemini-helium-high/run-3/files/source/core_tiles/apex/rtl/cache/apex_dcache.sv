`include "memory_map_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "apex_pkg.vh"

// True dual-port BRAM MESI write-back coherent data cache for apex.
// Default: 32 KiB direct-mapped (2048 sets x 16-byte line = 2 x 64-bit beats).
// - Data array uses 8 byte-lane TDP RAMB36E1 banks.
// - Tag array uses two SDP RAMB36E1 copies (CPU Port A, Snoop Port B).
// - State array uses one TDP RAMB18E1 (2048 x 2-bit MESI) cleared by DC_RESET
//   so Vivado infers zero state-array muxes or flip-flops.
// - Port A serves CPU EX->MEM load/store in 1 cycle on hit (read hit or E/M write hit).
// - Port B serves coherent snoops (SNOOP_READ / SNOOP_INVALIDATE) and fast write-hit updates.
module apex_dcache #(
    parameter int IDX_W             = 11, // 2048 sets
    parameter int LINE_BYTES        = 16, // 16 bytes = 2 x 64-bit beats (matches coherence_pkg::LINE_BYTES)
    parameter int RESERVATION_BYTES = 16
) (
    input  logic        clk,
    input  logic        n_rst,

    // CPU request (presented in EX, latched on EX->MEM edge)
    input  logic        req_valid,
    input  logic        req_write,
    input  logic [31:0] req_addr,
    input  logic [7:0]  req_mask,
    input  logic [63:0] req_wdata,
    input  logic        req_is_amo,
    input  apex_pkg::amo_op_t req_amo_op,
    input  logic        req_clean,     // fence / fence.i dirty clean request
    input  logic        req_halt,      // halt clean

    // Response (MEM stage)
    output logic        req_taken_q,
    output logic        resp_done,
    output logic        resp_error,
    output logic [63:0] resp_rdata,
    output logic        clean_done,
    output logic        wb_failed,
    output logic [31:0] wb_failed_addr,

    // Fabric interfaces
    cache_fabric_if.dcache bus,
    coherent_bus_if.cache  coh
);
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import apex_pkg::*;

    localparam int SETS       = 1 << IDX_W;
    localparam int OFF_W      = $clog2(LINE_BYTES);     // 4
    localparam int BEATS      = LINE_BYTES / 8;         // 2
    localparam int DC_BEAT_W  = (BEATS > 1) ? $clog2(BEATS) : 1;
    localparam int TAG_W      = 32 - IDX_W - OFF_W;     // 17
    localparam int DATA_DEPTH = SETS * BEATS;           // 4096 x 64b = 32 KiB
    localparam int DATA_IDX_W = IDX_W + DC_BEAT_W;      // 12
    localparam int RES_OFF_W  = $clog2(RESERVATION_BYTES);

    typedef enum logic [1:0] {
        ST_I = 2'b00,
        ST_S = 2'b01,
        ST_M = 2'b10,
        ST_E = 2'b11
    } line_state_t;

    // Storage arrays use explicit BRAM templates so Vivado infers TDP/SDP RAMs cleanly.
    (* ram_style = "block" *) logic [TAG_W-1:0] tag_ram_a [0:SETS-1];
    (* ram_style = "block" *) logic [TAG_W-1:0] tag_ram_b [0:SETS-1];
    /* verilator lint_off MULTIDRIVEN */
    (* ram_style = "block" *) logic [1:0]       state_ram [0:SETS-1];
    /* verilator lint_on MULTIDRIVEN */

    initial begin
        for (int i = 0; i < SETS; i++) begin
            tag_ram_a[i] = '0;
            tag_ram_b[i] = '0;
            state_ram[i] = ST_I;
        end
    end

    typedef enum logic [4:0] {
        DC_RESET     = 5'd0,
        DC_RESET_RD  = 5'd1,
        DC_IDLE      = 5'd2,
        DC_WB_LOAD0  = 5'd3,
        DC_WB_LOAD1  = 5'd4,
        DC_MISS_WB   = 5'd5,
        DC_MISS_FILL = 5'd6,
        DC_UPGR      = 5'd7,
        DC_IO        = 5'd8,
        DC_CLEAN_SCN = 5'd9,
        DC_CLEAN_CHK = 5'd10,
        DC_CLEAN_LD0 = 5'd11,
        DC_CLEAN_LD1 = 5'd12,
        DC_CLEAN_WB  = 5'd13,
        DC_LOCK_WAIT = 5'd14,
        DC_AMO_CHECK = 5'd15,
        DC_AMO_FILL  = 5'd16,
        DC_AMO_WRITE = 5'd17,
        DC_AMO_DONE  = 5'd18
    } dc_state_t;

    dc_state_t state;

    logic        req_write_r;
    logic [31:0] req_addr_r;
    logic [7:0]  req_mask_r;
    logic [63:0] req_wdata_r;
    logic        req_is_amo_r;
    amo_op_t     req_amo_op_r;
    logic        req_cacheable_r;
    logic        req_in_ram_r;

    logic [IDX_W-1:0]  op_idx;
    logic [TAG_W-1:0]  op_tag;
    logic [TAG_W-1:0]  vic_tag;
    logic [DC_BEAT_W-1:0] beat_cnt;
    logic [63:0]       wb_buf [0:BEATS-1];
    logic              wb_cap_hi; // capture beat 1 from cpu_data_q exactly once after LD1
    logic              wb_is_amo;
    logic [IDX_W-1:0]  scan_idx;
    logic [31:0]       amo_old_word;
    logic [31:0]       amo_new_word;

    // Registered fabric request outputs isolate dcache state_reg from fabric arbitration.
    logic              bus_data_read_q;
    logic              bus_data_write_q;
    logic [31:OFF_W]   bus_line_q;
    logic [DC_BEAT_W-1:0] bus_beat_q;
    logic              bus_io_q;
    coherent_request_t coh_req_q;
    logic              coh_lock_q;

    logic              res_valid;
    logic [31:RES_OFF_W] res_line;

    // CPU Port A registered outputs
    logic [63:0]       cpu_data_q;
    logic [TAG_W-1:0]  cpu_tag_q;
    logic [1:0]        cpu_state_q;
    logic              cpu_valid_q;

    // Snoop Port B state machine
    typedef enum logic [1:0] {
        SN_IDLE  = 2'd0,
        SN_CHECK = 2'd1,
        SN_RD_HI = 2'd2,
        SN_HOLD  = 2'd3
    } sn_state_t;

    sn_state_t         sn_state;
    snoop_command_t    sn_cmd_r;
    logic [IDX_W-1:0]  sn_idx_r;
    logic [TAG_W-1:0]  sn_tag_r;
    logic [TAG_W-1:0]  sn_tag_q;
    logic [1:0]        sn_state_q;
    logic [63:0]       sn_data_q;
    snoop_response_t   sn_resp_r;
    beat_t [BEATS-1:0] sn_line_r;
    logic              sn_hit_dirty;

    // 1-entry write bypass for write-hit followed immediately by read/write hit
    logic              last_wr_valid;
    logic [31:0]       last_wr_addr;
    logic [IDX_W-1:0]  last_wr_idx;
    logic [7:0]        last_wr_mask;
    logic [63:0]       last_wr_data;

    wire [IDX_W-1:0]      in_idx       = req_addr[OFF_W +: IDX_W];
    wire [TAG_W-1:0]      in_tag       = req_addr[31 -: TAG_W];
    wire [DATA_IDX_W-1:0] in_didx      = req_addr[3 +: DATA_IDX_W];
    wire                  in_cacheable = memory_map_pkg::is_cacheable(req_addr);
    wire                  in_ram       = memory_map_pkg::is_reservable(req_addr);

    // Effective line state for op_idx accounts for a same-set fast_write_hit on the prior edge.
    wire [1:0] eff_cpu_state = (last_wr_valid && (last_wr_idx == op_idx)) ? ST_M : cpu_state_q;

    // Hit checks for registered MEM request (valid in DC_IDLE when cpu_valid_q=1)
    wire hit_tag_match = (cpu_tag_q == op_tag);
    wire hit_valid     = (eff_cpu_state != ST_I) && hit_tag_match;
    wire hit_mod       = (eff_cpu_state == ST_M) && hit_tag_match;
    wire hit_own       = ((eff_cpu_state == ST_M) || (eff_cpu_state == ST_E)) && hit_tag_match;
    wire hit_shr       = (eff_cpu_state == ST_S) && hit_tag_match;
    wire sn_same_set   = (sn_state != SN_IDLE) && (sn_idx_r == op_idx);
    // Block fast hit on the exact cycle a new snoop starts targeting op_idx.
    wire sn_start_now  = (state != DC_RESET) && (sn_state == SN_IDLE) &&
                         (coh.snoop_command == SNOOP_READ || coh.snoop_command == SNOOP_INVALIDATE);
    wire sn_conflict   = sn_same_set || (sn_start_now && (coh.snoop_address[OFF_W +: IDX_W] == op_idx));

    wire fast_read_hit  = (state == DC_IDLE) && cpu_valid_q && req_cacheable_r && !req_write_r && !req_is_amo_r
                          && hit_valid && !sn_conflict;
    wire fast_write_hit = (state == DC_IDLE) && cpu_valid_q && req_cacheable_r && req_write_r && !req_is_amo_r
                          && hit_own && !sn_conflict && (sn_state == SN_IDLE) && !sn_start_now;
    (* keep = "true", max_fanout = 16 *) logic fast_write_hit_resp;
    assign fast_write_hit_resp = (state == DC_IDLE) && cpu_valid_q && req_cacheable_r && req_write_r && !req_is_amo_r
                                 && hit_own && !sn_conflict && (sn_state == SN_IDLE) && !sn_start_now;

    // AMO ALU
    function automatic logic [31:0] amo_compute(
        input amo_op_t     op,
        input logic [31:0] old_v,
        input logic [31:0] rs2_v
    );
        logic lt_s, lt_u;
        lt_u = old_v < rs2_v;
        lt_s = (old_v[31] != rs2_v[31]) ? old_v[31] : lt_u;
        case (op)
            AMO_SWAP: return rs2_v;
            AMO_ADD:  return old_v + rs2_v;
            AMO_XOR:  return old_v ^ rs2_v;
            AMO_AND:  return old_v & rs2_v;
            AMO_OR:   return old_v | rs2_v;
            AMO_MIN:  return lt_s ? old_v : rs2_v;
            AMO_MAX:  return lt_s ? rs2_v : old_v;
            AMO_MINU: return lt_u ? old_v : rs2_v;
            AMO_MAXU: return lt_u ? rs2_v : old_v;
            default:  return rs2_v;
        endcase
    endfunction

    // Port A / Port B BRAM signals
    logic                  porta_we;
    logic [7:0]            porta_be;
    logic [DATA_IDX_W-1:0] porta_addr;
    logic [63:0]           porta_wdata;
    logic                  porta_tag_we;
    logic [IDX_W-1:0]      porta_tag_addr;
    logic [TAG_W-1:0]      porta_tag_wdata;
    logic                  porta_state_we;
    logic [IDX_W-1:0]      porta_state_addr;
    logic [1:0]            porta_state_wdata;

    logic [DATA_IDX_W-1:0] portb_didx;
    logic [IDX_W-1:0]      portb_tidx;
    logic                  portb_state_we;
    logic [IDX_W-1:0]      portb_state_addr;
    logic [1:0]            portb_state_wdata;

    wire [IDX_W-1:0] sn_in_idx = coh.snoop_address[OFF_W +: IDX_W];

    // Port B serves snoops whenever active or starting, else fast write-hit updates.
    always_comb begin
        portb_didx = {sn_in_idx, DC_BEAT_W'(0)};
        portb_tidx = sn_in_idx;
        if (sn_state == SN_CHECK) begin
            portb_didx = {sn_idx_r, DC_BEAT_W'(1)};
        end
    end

    wire sn_wf_now    = (coh.snoop_command == SNOOP_WRITE_FAILED);
    wire sn_check_hit = (sn_state == SN_CHECK) && (sn_state_q != ST_I) && (sn_tag_q == sn_tag_r);
    wire sn_inv_upgr  = (state == DC_UPGR) && sn_check_hit && (sn_cmd_r == SNOOP_INVALIDATE)
                        && (sn_idx_r == op_idx) && (sn_tag_r == op_tag);
    wire sn_hit_vic   = sn_check_hit && (sn_idx_r == op_idx) && (sn_tag_r == vic_tag);

    always_comb begin
        portb_state_we    = 1'b0;
        portb_state_addr  = portb_tidx;
        portb_state_wdata = ST_I;

        if (sn_wf_now) begin
            portb_state_we    = 1'b1;
            portb_state_addr  = sn_in_idx;
            portb_state_wdata = ST_I;
        end
        else if (sn_check_hit) begin
            portb_state_we    = 1'b1;
            portb_state_addr  = sn_idx_r;
            portb_state_wdata = (sn_cmd_r == SNOOP_READ) ? ST_S : ST_I;
        end
        else if (fast_write_hit) begin
            portb_state_we    = 1'b1;
            portb_state_addr  = op_idx;
            portb_state_wdata = ST_M;
        end
    end

    wire portb_we         = fast_write_hit;
    wire [7:0] portb_be   = req_mask_r;
    wire [DATA_IDX_W-1:0] portb_addr = portb_we ? req_addr_r[3 +: DATA_IDX_W] : portb_didx;

    genvar blane;
    generate
        for (blane = 0; blane < 8; blane++) begin : gen_data_bank
            /* verilator lint_off MULTIDRIVEN */
            (* ram_style = "block" *) logic [7:0] bank [0:DATA_DEPTH-1];
            /* verilator lint_on MULTIDRIVEN */

            always_ff @(posedge clk) begin
                if (porta_we && porta_be[blane]) begin
                    bank[porta_addr] <= porta_wdata[8*blane +: 8];
                end
                cpu_data_q[8*blane +: 8] <= bank[porta_addr];
            end

            always_ff @(posedge clk) begin
                if (portb_we && portb_be[blane]) begin
                    bank[portb_addr] <= req_wdata_r[8*blane +: 8];
                end
                sn_data_q[8*blane +: 8] <= bank[portb_addr];
            end
        end
    endgenerate

    always_ff @(posedge clk) begin
        if (porta_tag_we) begin
            tag_ram_a[porta_tag_addr] <= porta_tag_wdata;
        end
        cpu_tag_q <= tag_ram_a[porta_tag_addr];
    end

    always_ff @(posedge clk) begin
        if (porta_tag_we) begin
            tag_ram_b[porta_tag_addr] <= porta_tag_wdata;
        end
        sn_tag_q <= tag_ram_b[portb_tidx];
    end

    // Separate always_ff blocks per port match Vivado's TDP RAMB18E1 template.
    // Each port uses a single address signal for both read and write.
    wire [IDX_W-1:0] porta_state_addr_mux = porta_state_we ? porta_state_addr : porta_tag_addr;
    wire [IDX_W-1:0] portb_state_addr_mux = portb_state_we ? portb_state_addr : portb_tidx;

    always_ff @(posedge clk) begin
        if (porta_state_we) begin
            state_ram[porta_state_addr_mux] <= porta_state_wdata;
        end
        cpu_state_q <= state_ram[porta_state_addr_mux];
    end

    always_ff @(posedge clk) begin
        if (portb_state_we) begin
            state_ram[portb_state_addr_mux] <= portb_state_wdata;
        end
        sn_state_q <= state_ram[portb_state_addr_mux];
    end

    // Output & Port A mux
    always_comb begin
        bus.data_read       = bus_data_read_q;
        bus.data_write      = bus_data_write_q;
        bus.data_address    = {bus_line_q, bus_beat_q, 3'b000};
        bus.data_write_data = bus_io_q ? req_wdata_r : wb_buf[beat_cnt];
        bus.data_mask       = bus_io_q ? req_mask_r  : 8'hFF;

        coh.request        = coh_req_q;
        coh.lock           = coh_lock_q;
        coh.lock_address   = req_addr_r;
        coh.snoop_response = sn_resp_r;
        coh.snoop_line     = sn_line_r;

        porta_we          = 1'b0;
        porta_be          = 8'hFF;
        porta_addr        = in_didx;
        porta_wdata       = req_wdata;
        porta_tag_we      = 1'b0;
        porta_tag_addr    = in_idx;
        porta_tag_wdata   = op_tag;
        porta_state_we    = 1'b0;
        porta_state_addr  = op_idx;
        porta_state_wdata = ST_I;

        case (state)
            DC_RESET: begin
                porta_tag_addr    = scan_idx;
                porta_state_we    = 1'b1;
                porta_state_addr  = scan_idx;
                porta_state_wdata = ST_I;
            end

            DC_RESET_RD: begin
                porta_addr     = req_addr_r[3 +: DATA_IDX_W];
                porta_tag_addr = op_idx;
            end

            DC_IDLE: begin
                if (cpu_valid_q && !fast_read_hit && !fast_write_hit && sn_conflict) begin
                    porta_addr     = req_addr_r[3 +: DATA_IDX_W];
                    porta_tag_addr = op_idx;
                end
                else begin
                    // Speculatively read incoming index so dc_req_valid never drives BRAM ADDR pins.
                    porta_addr     = in_didx;
                    porta_tag_addr = in_idx;
                end
            end

            DC_CLEAN_SCN: begin
                porta_tag_addr = scan_idx;
            end

            DC_CLEAN_CHK: begin
                porta_tag_addr = scan_idx;
            end

            DC_WB_LOAD0, DC_CLEAN_LD0: begin
                porta_addr     = {op_idx, DC_BEAT_W'(0)};
                porta_tag_addr = op_idx;
            end

            DC_WB_LOAD1, DC_CLEAN_LD1: begin
                porta_addr     = {op_idx, DC_BEAT_W'(1)};
                porta_tag_addr = op_idx;
            end

            DC_MISS_WB: begin
                if (!bus.data_wait && (beat_cnt == DC_BEAT_W'(BEATS - 1))) begin
                    porta_state_we    = 1'b1;
                    porta_state_addr  = op_idx;
                    porta_state_wdata = ST_I;
                end
            end

            DC_CLEAN_WB: begin
                if (!bus.data_wait && (beat_cnt == DC_BEAT_W'(BEATS - 1))) begin
                    porta_state_we    = 1'b1;
                    porta_state_addr  = op_idx;
                    porta_state_wdata = ST_S;
                end
            end

            DC_MISS_FILL: begin
                if (!bus.data_wait) begin
                    if (bus.data_error) begin
                        porta_state_we    = 1'b1;
                        porta_state_addr  = op_idx;
                        porta_state_wdata = ST_I;
                    end
                    else begin
                        porta_we    = 1'b1;
                        porta_be    = 8'hFF;
                        porta_addr  = {op_idx, beat_cnt};
                        porta_wdata = bus.data_read_data;
                        if (req_write_r && beat_cnt == req_addr_r[3 +: DC_BEAT_W]) begin
                            for (int b = 0; b < 8; b++) begin
                                if (req_mask_r[b]) begin
                                    porta_wdata[8*b +: 8] = req_wdata_r[8*b +: 8];
                                end
                            end
                        end
                        if (beat_cnt == DC_BEAT_W'(BEATS - 1)) begin
                            porta_tag_we      = 1'b1;
                            porta_tag_addr    = op_idx;
                            porta_tag_wdata   = op_tag;
                            porta_state_we    = 1'b1;
                            porta_state_addr  = op_idx;
                            // Enter Exclusive (ST_E) when no peer holds the line.
                            porta_state_wdata = req_write_r ? ST_M : (coh.shared ? ST_S : ST_E);
                        end
                    end
                end
            end

            DC_UPGR: begin
                if (!coh.upgrade_wait && !sn_inv_upgr) begin
                    porta_we          = 1'b1;
                    porta_be          = req_mask_r;
                    porta_addr        = req_addr_r[3 +: DATA_IDX_W];
                    porta_wdata       = req_wdata_r;
                    porta_state_we    = 1'b1;
                    porta_state_addr  = op_idx;
                    porta_state_wdata = ST_M;
                end
            end

            DC_IO: begin
            end

            DC_LOCK_WAIT: begin
                porta_addr       = req_addr_r[3 +: DATA_IDX_W];
                porta_tag_addr   = op_idx;
            end

            DC_AMO_CHECK: begin
                porta_addr       = req_addr_r[3 +: DATA_IDX_W];
                porta_tag_addr   = op_idx;
            end

            DC_AMO_FILL: begin
                if (!bus.data_wait) begin
                    if (bus.data_error) begin
                        porta_state_we    = 1'b1;
                        porta_state_addr  = op_idx;
                        porta_state_wdata = ST_I;
                    end
                    else begin
                        porta_we    = 1'b1;
                        porta_be    = 8'hFF;
                        porta_addr  = {op_idx, beat_cnt};
                        porta_wdata = bus.data_read_data;
                        if (beat_cnt == DC_BEAT_W'(BEATS - 1)) begin
                            porta_tag_we      = 1'b1;
                            porta_tag_addr    = op_idx;
                            porta_tag_wdata   = op_tag;
                            porta_state_we    = 1'b1;
                            porta_state_addr  = op_idx;
                            porta_state_wdata = ST_M;
                        end
                    end
                end
            end

            DC_AMO_WRITE: begin
                porta_we          = 1'b1;
                porta_be          = req_addr_r[2] ? 8'hF0 : 8'h0F;
                porta_addr        = req_addr_r[3 +: DATA_IDX_W];
                porta_wdata       = {amo_new_word, amo_new_word};
                porta_state_we    = 1'b1;
                porta_state_addr  = op_idx;
                porta_state_wdata = ST_M;
            end

            DC_AMO_DONE: begin
            end

            default: begin
            end
        endcase
    end

    // Read-after-write bypass for immediate load following a store-hit to same beat
    logic [63:0] hit_read_data;
    always_comb begin
        hit_read_data = cpu_data_q;
        if (last_wr_valid && (last_wr_addr[31:3] == req_addr_r[31:3])) begin
            for (int b = 0; b < 8; b++) begin
                if (last_wr_mask[b]) begin
                    hit_read_data[8*b +: 8] = last_wr_data[8*b +: 8];
                end
            end
        end
    end

    logic        fsm_done;
    logic        fsm_error;
    logic [63:0] fsm_rdata;

    logic        fast_hit_q;
    logic [63:0] hit_rdata_q;
    (* max_fanout = 16 *) logic resp_done_int;
    assign resp_done_int = fsm_done || fast_hit_q;
    assign resp_done     = resp_done_int;
    assign resp_error    = fsm_error;
    assign resp_rdata    = fsm_done ? fsm_rdata : hit_rdata_q;

    wire [31:0] amo_rs2_word = req_addr_r[2] ? req_wdata_r[63:32] : req_wdata_r[31:0];
    wire [31:0] amo_hit_old  = req_addr_r[2] ? hit_read_data[63:32] : hit_read_data[31:0];

    // Mark req_accept_en fanout cap so Vivado replicates CE drivers across req_*_r regs.
    (* max_fanout = 24 *) logic req_idle_accept_en;
    assign req_idle_accept_en = (state == DC_IDLE) && !(cpu_valid_q && !fast_read_hit && !fast_write_hit)
                                && (fast_read_hit || fast_write_hit || !((req_clean || req_halt) && !clean_done))
                                && req_valid;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state           <= DC_RESET;
            cpu_valid_q     <= 1'b0;
            req_taken_q     <= 1'b0;
            req_write_r     <= 1'b0;
            req_addr_r      <= '0;
            req_mask_r      <= '0;
            req_wdata_r     <= '0;
            req_is_amo_r    <= 1'b0;
            req_amo_op_r    <= AMO_NONE;
            req_cacheable_r <= 1'b0;
            req_in_ram_r    <= 1'b0;
            op_idx          <= '0;
            op_tag          <= '0;
            vic_tag         <= '0;
            beat_cnt        <= '0;
            wb_cap_hi       <= 1'b0;
            wb_is_amo       <= 1'b0;
            scan_idx        <= '0;
            clean_done      <= 1'b0;
            fsm_done        <= 1'b0;
            fsm_error       <= 1'b0;
            fsm_rdata       <= '0;
            fast_hit_q      <= 1'b0;
            hit_rdata_q     <= '0;
            wb_failed       <= 1'b0;
            wb_failed_addr  <= '0;
            res_valid       <= 1'b0;
            res_line        <= '0;
            amo_old_word    <= '0;
            amo_new_word    <= '0;
            bus_data_read_q <= 1'b0;
            bus_data_write_q<= 1'b0;
            bus_line_q      <= '0;
            bus_beat_q      <= '0;
            bus_io_q        <= 1'b0;
            coh_req_q       <= COHERENT_NONE;
            coh_lock_q      <= 1'b0;
            last_wr_valid   <= 1'b0;
            last_wr_addr    <= '0;
            last_wr_idx     <= '0;
            last_wr_mask    <= '0;
            last_wr_data    <= '0;
            sn_state        <= SN_IDLE;
            sn_cmd_r        <= SNOOP_NONE;
            sn_idx_r        <= '0;
            sn_tag_r        <= '0;
            sn_resp_r       <= SNOOP_PENDING;
            sn_hit_dirty    <= 1'b0;
            for (int i = 0; i < BEATS; i++) begin
                wb_buf[i]    <= '0;
                sn_line_r[i] <= '0;
            end
        end
        else begin
            req_taken_q   <= 1'b0;
            fsm_done      <= 1'b0;
            fsm_error     <= 1'b0;
            fast_hit_q    <= 1'b0;
            clean_done    <= 1'b0;
            wb_failed     <= 1'b0;
            last_wr_valid <= 1'b0;

            // ---- Snoop Port B FSM ----
            if (sn_wf_now) begin
                wb_failed      <= 1'b1;
                wb_failed_addr <= coh.snoop_address;
            end

            case (sn_state)
                SN_IDLE: begin
                    sn_resp_r <= SNOOP_PENDING;
                    if (sn_start_now) begin
                        sn_cmd_r <= coh.snoop_command;
                        sn_idx_r <= sn_in_idx;
                        sn_tag_r <= coh.snoop_address[31 -: TAG_W];
                        sn_state <= SN_CHECK;
                        if (res_valid && coh.snoop_address[31:RES_OFF_W] == res_line) begin
                            res_valid <= 1'b0;
                        end
                    end
                end

                SN_CHECK: begin
                    if (sn_check_hit) begin
                        sn_line_r[0] <= sn_data_q;
                        sn_hit_dirty <= (sn_state_q == ST_M);
                        if (BEATS > 1) begin
                            sn_state <= SN_RD_HI;
                        end
                        else begin
                            sn_resp_r <= (sn_state_q == ST_M) ? SNOOP_DIRTY : SNOOP_CLEAN;
                            sn_state  <= SN_HOLD;
                        end
                    end
                    else begin
                        sn_resp_r <= SNOOP_MISS;
                        sn_state  <= SN_HOLD;
                    end
                end

                SN_RD_HI: begin
                    sn_line_r[1] <= sn_data_q;
                    sn_resp_r    <= sn_hit_dirty ? SNOOP_DIRTY : SNOOP_CLEAN;
                    sn_state     <= SN_HOLD;
                end

                SN_HOLD: begin
                    if (coh.snoop_command == SNOOP_NONE || sn_wf_now) begin
                        sn_resp_r <= SNOOP_PENDING;
                        sn_state  <= SN_IDLE;
                    end
                end
            endcase

            // ---- Main cache FSM ----
            case (state)
                DC_RESET: begin
                    // Capture an early CPU request so it is served once reset clearing finishes.
                    if (req_valid && !cpu_valid_q) begin
                        cpu_valid_q     <= 1'b1;
                        req_taken_q     <= 1'b1;
                        req_write_r     <= req_write;
                        req_addr_r      <= req_addr;
                        req_mask_r      <= req_mask;
                        req_wdata_r     <= req_wdata;
                        req_is_amo_r    <= req_is_amo;
                        req_amo_op_r    <= req_amo_op;
                        req_cacheable_r <= in_cacheable;
                        req_in_ram_r    <= in_ram;
                        op_idx          <= in_idx;
                        op_tag          <= in_tag;
                    end
                    if (scan_idx == IDX_W'(SETS - 1)) begin
                        scan_idx <= '0;
                        state    <= (cpu_valid_q || req_valid) ? DC_RESET_RD : DC_IDLE;
                    end
                    else begin
                        scan_idx <= scan_idx + 1'b1;
                    end
                end

                DC_RESET_RD: begin
                    state <= DC_IDLE;
                end

                DC_IDLE: begin
                    if (fast_write_hit) begin
                        last_wr_valid <= 1'b1;
                        last_wr_addr  <= req_addr_r;
                        last_wr_idx   <= op_idx;
                        last_wr_mask  <= req_mask_r;
                        last_wr_data  <= req_wdata_r;
                    end

                    if (cpu_valid_q && !fast_read_hit && !fast_write_hit) begin
                        if (sn_conflict) begin
                            cpu_valid_q <= 1'b1;
                        end
                        else if (req_is_amo_r) begin
                            cpu_valid_q <= 1'b0;
                            if (!req_in_ram_r) begin
                                fsm_done  <= 1'b1;
                                fsm_error <= 1'b1;
                            end
                            else if (req_amo_op_r == AMO_LR) begin
                                if (hit_valid) begin
                                    res_valid <= 1'b1;
                                    res_line  <= req_addr_r[31:RES_OFF_W];
                                    fsm_done  <= 1'b1;
                                    fsm_rdata <= hit_read_data;
                                end
                                else if (eff_cpu_state == ST_M) begin
                                    wb_is_amo <= 1'b0;
                                    vic_tag   <= cpu_tag_q;
                                    state     <= DC_WB_LOAD0;
                                end
                                else begin
                                    beat_cnt        <= '0;
                                    bus_data_read_q <= 1'b1;
                                    bus_line_q      <= {op_tag, op_idx};
                                    bus_beat_q      <= '0;
                                    coh_req_q       <= COHERENT_READ;
                                    state           <= DC_MISS_FILL;
                                end
                            end
                            else if (req_amo_op_r == AMO_SC && !(res_valid && req_addr_r[31:RES_OFF_W] == res_line)) begin
                                res_valid <= 1'b0;
                                fsm_done  <= 1'b1;
                                fsm_rdata <= {32'd1, 32'd1};
                            end
                            else begin
                                coh_lock_q <= 1'b1;
                                state      <= DC_LOCK_WAIT;
                            end
                        end
                        else if (!req_cacheable_r) begin
                            cpu_valid_q      <= 1'b0;
                            bus_io_q         <= 1'b1;
                            bus_data_read_q  <= !req_write_r;
                            bus_data_write_q <= req_write_r;
                            bus_line_q       <= req_addr_r[31:OFF_W];
                            bus_beat_q       <= req_addr_r[3 +: DC_BEAT_W];
                            coh_req_q        <= COHERENT_NONE;
                            state            <= DC_IO;
                        end
                        else if (req_write_r && hit_shr) begin
                            cpu_valid_q <= 1'b0;
                            bus_line_q  <= {op_tag, op_idx};
                            bus_beat_q  <= '0;
                            coh_req_q   <= COHERENT_UPGRADE;
                            state       <= DC_UPGR;
                        end
                        else begin
                            cpu_valid_q <= 1'b0;
                            if (eff_cpu_state == ST_M) begin
                                wb_is_amo <= 1'b0;
                                vic_tag   <= cpu_tag_q;
                                state     <= DC_WB_LOAD0;
                            end
                            else begin
                                beat_cnt        <= '0;
                                bus_data_read_q <= 1'b1;
                                bus_line_q      <= {op_tag, op_idx};
                                bus_beat_q      <= '0;
                                coh_req_q       <= req_write_r ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                                state           <= DC_MISS_FILL;
                            end
                        end
                    end
                    else if (fast_read_hit || fast_write_hit) begin
                        fast_hit_q  <= 1'b1;
                        hit_rdata_q <= hit_read_data;
                        // Accept the next MEM1 request on the same cycle this hit completes.
                        if (!req_idle_accept_en) begin
                            cpu_valid_q <= 1'b0;
                        end
                    end
                    else if ((req_clean || req_halt) && !clean_done) begin
                        cpu_valid_q <= 1'b0;
                        scan_idx    <= '0;
                        state       <= DC_CLEAN_SCN;
                    end
                    else if (!req_idle_accept_en) begin
                        cpu_valid_q <= 1'b0;
                    end

                    if (req_idle_accept_en) begin
                        cpu_valid_q     <= 1'b1;
                        req_taken_q     <= 1'b1;
                        req_write_r     <= req_write;
                        req_addr_r      <= req_addr;
                        req_mask_r      <= req_mask;
                        req_wdata_r     <= req_wdata;
                        req_is_amo_r    <= req_is_amo;
                        req_amo_op_r    <= req_amo_op;
                        req_cacheable_r <= in_cacheable;
                        req_in_ram_r    <= in_ram;
                        op_idx          <= in_idx;
                        op_tag          <= in_tag;
                    end
                end

                DC_WB_LOAD0: begin
                    if (sn_hit_vic) begin
                        // Peer already claimed or flushed the dirty victim line.
                        wb_is_amo       <= 1'b0;
                        beat_cnt        <= '0;
                        bus_data_read_q <= 1'b1;
                        bus_line_q      <= {op_tag, op_idx};
                        bus_beat_q      <= '0;
                        coh_req_q       <= (wb_is_amo || req_write_r) ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                        state           <= wb_is_amo ? DC_AMO_FILL : DC_MISS_FILL;
                    end
                    else begin
                        state <= DC_WB_LOAD1;
                    end
                end

                DC_WB_LOAD1: begin
                    if (sn_hit_vic) begin
                        wb_is_amo       <= 1'b0;
                        beat_cnt        <= '0;
                        bus_data_read_q <= 1'b1;
                        bus_line_q      <= {op_tag, op_idx};
                        bus_beat_q      <= '0;
                        coh_req_q       <= (wb_is_amo || req_write_r) ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                        state           <= wb_is_amo ? DC_AMO_FILL : DC_MISS_FILL;
                    end
                    else begin
                        wb_buf[0]        <= cpu_data_q;
                        vic_tag          <= cpu_tag_q;
                        beat_cnt         <= '0;
                        wb_cap_hi        <= (BEATS > 1);
                        bus_data_write_q <= 1'b1;
                        bus_line_q       <= {cpu_tag_q, op_idx};
                        bus_beat_q       <= '0;
                        coh_req_q        <= COHERENT_WRITEBACK;
                        state            <= DC_MISS_WB;
                    end
                end

                DC_MISS_WB: begin
                    if (wb_cap_hi) begin
                        wb_buf[1] <= cpu_data_q;
                        wb_cap_hi <= 1'b0;
                    end
                    if (sn_hit_vic && beat_cnt == '0 && bus.data_wait) begin
                        // Withdraw ungranted writeback after peer snoop handled the dirty line.
                        wb_is_amo        <= 1'b0;
                        wb_cap_hi        <= 1'b0;
                        beat_cnt         <= '0;
                        bus_data_write_q <= 1'b0;
                        bus_data_read_q  <= 1'b1;
                        bus_line_q       <= {op_tag, op_idx};
                        bus_beat_q       <= '0;
                        coh_req_q        <= (wb_is_amo || req_write_r) ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                        state            <= wb_is_amo ? DC_AMO_FILL : DC_MISS_FILL;
                    end
                    else if (!bus.data_wait) begin
                        if (beat_cnt == DC_BEAT_W'(BEATS - 1)) begin
                            wb_is_amo        <= 1'b0;
                            beat_cnt         <= '0;
                            bus_data_write_q <= 1'b0;
                            bus_data_read_q  <= 1'b1;
                            bus_line_q       <= {op_tag, op_idx};
                            bus_beat_q       <= '0;
                            coh_req_q        <= (wb_is_amo || req_write_r) ? COHERENT_READ_EXCLUSIVE : COHERENT_READ;
                            state            <= wb_is_amo ? DC_AMO_FILL : DC_MISS_FILL;
                        end
                        else begin
                            beat_cnt   <= beat_cnt + 1'b1;
                            bus_beat_q <= beat_cnt + 1'b1;
                        end
                    end
                end

                DC_MISS_FILL: begin
                    if (!bus.data_wait) begin
                        if (bus.data_error) begin
                            fsm_done        <= 1'b1;
                            fsm_error       <= 1'b1;
                            bus_data_read_q <= 1'b0;
                            coh_req_q       <= COHERENT_NONE;
                            state           <= DC_IDLE;
                        end
                        else begin
                            if (beat_cnt == req_addr_r[3 +: DC_BEAT_W]) begin
                                fsm_rdata <= bus.data_read_data;
                            end
                            if (beat_cnt == DC_BEAT_W'(BEATS - 1)) begin
                                if (req_is_amo_r && req_amo_op_r == AMO_LR) begin
                                    res_valid <= 1'b1;
                                    res_line  <= req_addr_r[31:RES_OFF_W];
                                end
                                fsm_done        <= 1'b1;
                                bus_data_read_q <= 1'b0;
                                coh_req_q       <= COHERENT_NONE;
                                state           <= DC_IDLE;
                            end
                            else begin
                                beat_cnt   <= beat_cnt + 1'b1;
                                bus_beat_q <= beat_cnt + 1'b1;
                            end
                        end
                    end
                end

                DC_UPGR: begin
                    if (sn_inv_upgr) begin
                        // Peer invalidated our shared line before upgrade was granted:
                        // withdraw COHERENT_UPGRADE and refetch exclusively.
                        beat_cnt        <= '0;
                        bus_data_read_q <= 1'b1;
                        bus_line_q      <= {op_tag, op_idx};
                        bus_beat_q      <= '0;
                        coh_req_q       <= COHERENT_READ_EXCLUSIVE;
                        state           <= DC_MISS_FILL;
                    end
                    else if (!coh.upgrade_wait) begin
                        last_wr_valid <= 1'b1;
                        last_wr_addr  <= req_addr_r;
                        last_wr_idx   <= op_idx;
                        last_wr_mask  <= req_mask_r;
                        last_wr_data  <= req_wdata_r;
                        fsm_done      <= 1'b1;
                        coh_req_q     <= COHERENT_NONE;
                        state         <= DC_IDLE;
                    end
                end

                DC_IO: begin
                    if (!bus.data_wait) begin
                        fsm_done         <= 1'b1;
                        fsm_error        <= bus.data_error;
                        fsm_rdata        <= bus.data_read_data;
                        bus_data_read_q  <= 1'b0;
                        bus_data_write_q <= 1'b0;
                        bus_io_q         <= 1'b0;
                        state            <= DC_IDLE;
                    end
                end

                DC_CLEAN_SCN: begin
                    if (sn_state == SN_IDLE && !sn_start_now) begin
                        state <= DC_CLEAN_CHK;
                    end
                end

                DC_CLEAN_CHK: begin
                    if (sn_state != SN_IDLE || sn_start_now) begin
                        state <= DC_CLEAN_SCN;
                    end
                    else if (cpu_state_q == ST_M) begin
                        op_idx <= scan_idx;
                        state  <= DC_CLEAN_LD0;
                    end
                    else if (scan_idx == IDX_W'(SETS - 1)) begin
                        clean_done <= 1'b1;
                        state      <= DC_IDLE;
                    end
                    else begin
                        scan_idx <= scan_idx + 1'b1;
                        state    <= DC_CLEAN_SCN;
                    end
                end

                DC_CLEAN_LD0: begin
                    if (sn_check_hit && (sn_idx_r == op_idx)) begin
                        if (scan_idx == IDX_W'(SETS - 1)) begin
                            clean_done <= 1'b1;
                            state      <= DC_IDLE;
                        end
                        else begin
                            scan_idx <= scan_idx + 1'b1;
                            state    <= DC_CLEAN_SCN;
                        end
                    end
                    else begin
                        state <= DC_CLEAN_LD1;
                    end
                end

                DC_CLEAN_LD1: begin
                    if (sn_check_hit && (sn_idx_r == op_idx)) begin
                        if (scan_idx == IDX_W'(SETS - 1)) begin
                            clean_done <= 1'b1;
                            state      <= DC_IDLE;
                        end
                        else begin
                            scan_idx <= scan_idx + 1'b1;
                            state    <= DC_CLEAN_SCN;
                        end
                    end
                    else begin
                        wb_buf[0]        <= cpu_data_q;
                        vic_tag          <= cpu_tag_q;
                        beat_cnt         <= '0;
                        wb_cap_hi        <= (BEATS > 1);
                        bus_data_write_q <= 1'b1;
                        bus_line_q       <= {cpu_tag_q, op_idx};
                        bus_beat_q       <= '0;
                        coh_req_q        <= COHERENT_WRITEBACK;
                        state            <= DC_CLEAN_WB;
                    end
                end

                DC_CLEAN_WB: begin
                    if (wb_cap_hi) begin
                        wb_buf[1] <= cpu_data_q;
                        wb_cap_hi <= 1'b0;
                    end
                    if (sn_hit_vic && beat_cnt == '0 && bus.data_wait) begin
                        wb_cap_hi        <= 1'b0;
                        bus_data_write_q <= 1'b0;
                        coh_req_q        <= COHERENT_NONE;
                        if (scan_idx == IDX_W'(SETS - 1)) begin
                            clean_done <= 1'b1;
                            state      <= DC_IDLE;
                        end
                        else begin
                            scan_idx <= scan_idx + 1'b1;
                            state    <= DC_CLEAN_SCN;
                        end
                    end
                    else if (!bus.data_wait) begin
                        if (beat_cnt == DC_BEAT_W'(BEATS - 1)) begin
                            bus_data_write_q <= 1'b0;
                            coh_req_q        <= COHERENT_NONE;
                            if (scan_idx == IDX_W'(SETS - 1)) begin
                                clean_done <= 1'b1;
                                state      <= DC_IDLE;
                            end
                            else begin
                                scan_idx <= scan_idx + 1'b1;
                                state    <= DC_CLEAN_SCN;
                            end
                        end
                        else begin
                            beat_cnt   <= beat_cnt + 1'b1;
                            bus_beat_q <= beat_cnt + 1'b1;
                        end
                    end
                end

                DC_LOCK_WAIT: begin
                    if (!coh.lock_wait) begin
                        if (req_amo_op_r == AMO_SC) begin
                            if (!(res_valid && (req_addr_r[31:RES_OFF_W] == res_line))) begin
                                res_valid  <= 1'b0;
                                fsm_done   <= 1'b1;
                                fsm_rdata  <= {32'd1, 32'd1};
                                coh_lock_q <= 1'b0;
                                state      <= DC_IDLE;
                            end
                            else begin
                                res_valid <= 1'b0;
                                state     <= DC_AMO_CHECK;
                            end
                        end
                        else begin
                            state <= DC_AMO_CHECK;
                        end
                    end
                end

                DC_AMO_CHECK: begin
                    if (sn_conflict) begin
                        state <= DC_AMO_CHECK;
                    end
                    else if (hit_own) begin
                        amo_old_word <= amo_hit_old;
                        amo_new_word <= (req_amo_op_r == AMO_SC) ? amo_rs2_word
                                      : amo_compute(req_amo_op_r, amo_hit_old, amo_rs2_word);
                        state <= DC_AMO_WRITE;
                    end
                    else if (eff_cpu_state == ST_M) begin
                        wb_is_amo <= 1'b1;
                        vic_tag   <= cpu_tag_q;
                        state     <= DC_WB_LOAD0;
                    end
                    else begin
                        beat_cnt        <= '0;
                        bus_data_read_q <= 1'b1;
                        bus_line_q      <= {op_tag, op_idx};
                        bus_beat_q      <= '0;
                        coh_req_q       <= COHERENT_READ_EXCLUSIVE;
                        state           <= DC_AMO_FILL;
                    end
                end

                DC_AMO_FILL: begin
                    if (!bus.data_wait) begin
                        if (bus.data_error) begin
                            fsm_done        <= 1'b1;
                            fsm_error       <= 1'b1;
                            bus_data_read_q <= 1'b0;
                            coh_req_q       <= COHERENT_NONE;
                            coh_lock_q      <= 1'b0;
                            state           <= DC_IDLE;
                        end
                        else begin
                            if (beat_cnt == req_addr_r[3 +: DC_BEAT_W]) begin
                                amo_old_word <= req_addr_r[2] ? bus.data_read_data[63:32] : bus.data_read_data[31:0];
                                amo_new_word <= (req_amo_op_r == AMO_SC) ? amo_rs2_word
                                              : amo_compute(req_amo_op_r,
                                                    req_addr_r[2] ? bus.data_read_data[63:32] : bus.data_read_data[31:0],
                                                    amo_rs2_word);
                            end
                            if (beat_cnt == DC_BEAT_W'(BEATS - 1)) begin
                                bus_data_read_q <= 1'b0;
                                coh_req_q       <= COHERENT_NONE;
                                state           <= DC_AMO_WRITE;
                            end
                            else begin
                                beat_cnt   <= beat_cnt + 1'b1;
                                bus_beat_q <= beat_cnt + 1'b1;
                            end
                        end
                    end
                end

                DC_AMO_WRITE: begin
                    last_wr_valid <= 1'b1;
                    last_wr_addr  <= req_addr_r;
                    last_wr_idx   <= op_idx;
                    last_wr_mask  <= req_addr_r[2] ? 8'hF0 : 8'h0F;
                    last_wr_data  <= {amo_new_word, amo_new_word};
                    state         <= DC_AMO_DONE;
                end

                DC_AMO_DONE: begin
                    fsm_done   <= 1'b1;
                    fsm_rdata  <= (req_amo_op_r == AMO_SC) ? 64'd0 : {amo_old_word, amo_old_word};
                    coh_lock_q <= 1'b0;
                    state      <= DC_IDLE;
                end

                default: state <= DC_IDLE;
            endcase
        end
    end
endmodule
