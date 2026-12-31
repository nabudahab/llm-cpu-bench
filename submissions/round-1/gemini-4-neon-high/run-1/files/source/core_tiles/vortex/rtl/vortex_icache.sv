`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "core_uarch_pkg.vh"
`include "icache_config.vh"
`include "cache_fabric_if.vh"

// 64-bit-wide BRAM instruction cache delivering two 32-bit instructions per
// cycle on a hit. Parameterized on SETS, WAYS (1 or 2) and coherence_pkg::LINE_BYTES.
// Stores {valid, tag} in BRAM and PLRU in LUTRAM so 16-32 KiB caches consume
// minimal LUTs and FFs on Artix-7. Sweeps sets on reset and FENCE.I invalidate.
module vortex_icache #(
    parameter int SETS = (1 << `PRISM_ICACHE_IIDX_W),
    parameter int WAYS = `PRISM_ICACHE_IWAYS
) (
    input  logic                 clk,
    input  logic                 n_rst,

    // F0 lookup request (hold stable while !ready, or redirect cleanly when flush=1).
    input  logic                 req_valid,
    input  riscv_pkg::word_t     req_addr,     // 8-byte aligned beat address (bits [2:0] ignored)
    input  logic                 flush,
    input  logic                 invalidate,
    output logic                 invalidate_done,
    output logic                 req_ready,    // 1 when F0 req_addr is accepted on this rising edge

    // F1 response for the lookup captured on the preceding rising edge.
    output logic                 resp_valid,   // 1 when lookup hit or faulted
    output logic                 resp_fault,
    output memory_bus_pkg::beat_t resp_data,   // 64-bit aligned instruction pair

    cache_fabric_if.icache       cache_bus
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import coherence_pkg::*;

    localparam int IDX_W      = $clog2(SETS);
    localparam int OFF_W      = LINE_OFFSET_W;
    localparam int TAG_W      = 32 - IDX_W - OFF_W;
    localparam int META_W     = 1 + TAG_W;
    localparam int BEAT_BITS  = (LINE_BEATS > 1) ? $clog2(LINE_BEATS) : 1;
    localparam int DATA_W_IDX = IDX_W + ((LINE_BEATS > 1) ? BEAT_BITS : 0);
    localparam int DATA_DEPTH = SETS * LINE_BEATS;
    localparam int WAY_W      = (WAYS > 1) ? $clog2(WAYS) : 1;

    typedef enum logic [1:0] {
        IC_INIT,
        IC_IDLE,
        IC_FILL,
        IC_RECHECK
    } state_t;

    state_t state;

    // Captured F1 lookup state.
    logic  f1_valid;
    word_t f1_addr;

    // Refill / invalidate sweep tracking.
    logic                 bus_read_r;
    word_t                bus_addr_r;
    logic [WAY_W-1:0]     fill_way_r;
    logic [IDX_W-1:0]     fill_idx_r;
    logic [TAG_W-1:0]     fill_tag_r;
    logic [BEAT_BITS-1:0] fill_beat_r;
    logic [IDX_W-1:0]     inv_idx_r;
    logic                 inv_for_fence_r;
    logic                 fault_valid_r;
    logic [31:OFF_W]      fault_line_r;
    logic                 inv_done_r;

    assign cache_bus.instruction_read    = bus_read_r;
    assign cache_bus.instruction_address = bus_addr_r;
    assign invalidate_done               = inv_done_r;

    // Address decomposition helpers.
    wire [IDX_W-1:0] req_idx = req_addr[OFF_W +: IDX_W];
    wire [IDX_W-1:0] f1_idx  = f1_addr[OFF_W +: IDX_W];
    wire [TAG_W-1:0] f1_tag  = f1_addr[31 -: TAG_W];

    wire [DATA_W_IDX-1:0] req_data_idx  = req_addr[3 +: DATA_W_IDX];
    wire [DATA_W_IDX-1:0] f1_data_idx   = f1_addr[3 +: DATA_W_IDX];
    wire [DATA_W_IDX-1:0] fill_data_idx = bus_addr_r[3 +: DATA_W_IDX];

    wire recheck_read = (state == IC_RECHECK);
    wire [DATA_W_IDX-1:0] bram_raddr = recheck_read ? f1_data_idx : req_data_idx;
    wire [IDX_W-1:0]      tag_raddr  = recheck_read ? f1_idx      : req_idx;

    wire fill_beat_ok = (state == IC_FILL) && bus_read_r && !cache_bus.instruction_wait && !cache_bus.instruction_error;
    wire fill_last    = (LINE_BEATS == 1) ? 1'b1 : (fill_beat_r == BEAT_BITS'(LINE_BEATS - 1));
    wire fill_err     = (state == IC_FILL) && bus_read_r && !cache_bus.instruction_wait && cache_bus.instruction_error;

    beat_t [WAYS-1:0]  way_rdata;
    logic [META_W-1:0] way_rmeta [WAYS];
    logic [WAYS-1:0]   way_valid;
    logic [TAG_W-1:0]  way_rtag  [WAYS];

    for (genvar w = 0; w < WAYS; w++) begin : ways
        logic              we_data;
        logic              we_meta;
        logic [IDX_W-1:0]  waddr_meta;
        logic [META_W-1:0] wdata_meta;

        assign we_data = fill_beat_ok && (fill_way_r == WAY_W'(w));
        always_comb begin
            we_meta    = 1'b0;
            waddr_meta = fill_idx_r;
            wdata_meta = {1'b0, {TAG_W{1'b0}}};
            if (state == IC_INIT) begin
                we_meta    = 1'b1;
                waddr_meta = inv_idx_r;
                wdata_meta = {1'b0, {TAG_W{1'b0}}};
            end
            else if (fill_err && (fill_way_r == WAY_W'(w))) begin
                we_meta    = 1'b1;
                waddr_meta = fill_idx_r;
                wdata_meta = {1'b0, {TAG_W{1'b0}}};
            end
            else if (fill_beat_ok && (fill_way_r == WAY_W'(w))) begin
                we_meta    = 1'b1;
                waddr_meta = fill_idx_r;
                wdata_meta = {(fill_last && !invalidate), fill_tag_r};
            end
        end

        block_ram #(
            .WIDTH(64),
            .WORDS(DATA_DEPTH),
            .READ_PORTS(1),
            .WRITE_LANES(1)
        ) data_ram (
            .clk(clk),
            .write_enable(we_data),
            .write_address(fill_data_idx),
            .write_data(cache_bus.instruction_data),
            .read_enable(1'b1),
            .read_address(bram_raddr),
            .read_data(way_rdata[w])
        );

        block_ram #(
            .WIDTH(META_W),
            .WORDS(SETS),
            .READ_PORTS(1),
            .WRITE_LANES(1)
        ) tag_ram (
            .clk(clk),
            .write_enable(we_meta),
            .write_address(waddr_meta),
            .write_data(wdata_meta),
            .read_enable(1'b1),
            .read_address(tag_raddr),
            .read_data(way_rmeta[w])
        );

        assign way_valid[w] = way_rmeta[w][META_W-1];
        assign way_rtag[w]  = way_rmeta[w][TAG_W-1:0];
    end

    // Compact LUTRAM 1-bit PLRU.
    logic             plru_we;
    logic [IDX_W-1:0] plru_waddr;
    logic             plru_wdata;
    logic             plru_rdata;

    lut_ram #(.WIDTH(1), .ADDRESS_WIDTH(IDX_W), .READ_PORTS(1)) plru_ram (
        .clk(clk),
        .write_enable(plru_we),
        .write_address(plru_waddr),
        .write_data(plru_wdata),
        .read_address(f1_idx),
        .read_data(plru_rdata)
    );

    // F1 tag match.
    logic [WAYS-1:0]  way_hit;
    logic [WAY_W-1:0] hit_way;
    logic             any_hit;
    logic             fault_match;

    always_comb begin
        hit_way = '0;
        for (int w = 0; w < WAYS; w++) begin
            way_hit[w] = way_valid[w] && (way_rtag[w] == f1_tag);
            if (way_hit[w]) begin
                hit_way = WAY_W'(w);
            end
        end
    end

    assign any_hit     = |way_hit;
    assign fault_match = fault_valid_r && (fault_line_r == f1_addr[31:OFF_W]);

    assign resp_valid = (state == IC_IDLE) && !invalidate && f1_valid && (any_hit || fault_match);
    assign resp_fault = (state == IC_IDLE) && !invalidate && f1_valid && fault_match;
    assign resp_data  = way_rdata[hit_way];
    assign req_ready  = (state == IC_IDLE) && !invalidate && (!f1_valid || any_hit || fault_match);

    // PLRU update on hit or init.
    assign plru_we    = (state == IC_INIT) || ((state == IC_IDLE) && !invalidate && !flush && f1_valid && any_hit && (WAYS > 1));
    assign plru_waddr = (state == IC_INIT) ? inv_idx_r : f1_idx;
    assign plru_wdata = (state == IC_INIT) ? 1'b0 : !hit_way[0];

    // Victim way selection for refill.
    logic [WAY_W-1:0] victim_way;
    always_comb begin
        if (WAYS == 1) begin
            victim_way = '0;
        end
        else if (!way_valid[0]) begin
            victim_way = WAY_W'(0);
        end
        else if (!way_valid[1]) begin
            victim_way = WAY_W'(1);
        end
        else begin
            victim_way = WAY_W'(plru_rdata);
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state           <= IC_INIT;
            f1_valid        <= 1'b0;
            f1_addr         <= 32'b0;
            bus_read_r      <= 1'b0;
            bus_addr_r      <= 32'b0;
            fill_way_r      <= '0;
            fill_idx_r      <= '0;
            fill_tag_r      <= '0;
            fill_beat_r     <= '0;
            inv_idx_r       <= '0;
            inv_for_fence_r <= 1'b0;
            fault_valid_r   <= 1'b0;
            fault_line_r    <= '0;
            inv_done_r      <= 1'b0;
        end
        else begin
            if (!invalidate) begin
                inv_done_r <= 1'b0;
            end

            case (state)
                IC_INIT: begin
                    if (inv_idx_r == IDX_W'(SETS - 1)) begin
                        inv_idx_r <= '0;
                        if (inv_for_fence_r) begin
                            inv_done_r      <= 1'b1;
                            inv_for_fence_r <= 1'b0;
                        end
                        state <= IC_IDLE;
                    end
                    else begin
                        inv_idx_r <= inv_idx_r + 1'b1;
                    end
                end

                IC_IDLE: begin
                    if (invalidate && !inv_done_r) begin
                        fault_valid_r   <= 1'b0;
                        f1_valid        <= 1'b0;
                        inv_idx_r       <= '0;
                        inv_for_fence_r <= 1'b1;
                        state           <= IC_INIT;
                    end
                    else if (invalidate) begin
                        f1_valid <= 1'b0;
                    end
                    else if (flush) begin
                        f1_valid <= req_valid;
                        f1_addr  <= {req_addr[31:3], 3'b000};
                    end
                    else if (f1_valid && !any_hit && !fault_match) begin
                        state         <= IC_FILL;
                        bus_read_r    <= 1'b1;
                        bus_addr_r    <= {f1_addr[31:OFF_W], {OFF_W{1'b0}}};
                        fill_way_r    <= victim_way;
                        fill_idx_r    <= f1_idx;
                        fill_tag_r    <= f1_tag;
                        fill_beat_r   <= '0;
                        fault_valid_r <= 1'b0;
                    end
                    else begin
                        if (req_valid && (!fault_valid_r || fault_line_r != req_addr[31:OFF_W])) begin
                            fault_valid_r <= 1'b0;
                        end
                        f1_valid <= req_valid;
                        f1_addr  <= {req_addr[31:3], 3'b000};
                    end
                end

                IC_FILL: begin
                    if (flush) begin
                        f1_valid <= 1'b0;
                    end
                    if (!cache_bus.instruction_wait) begin
                        if (cache_bus.instruction_error) begin
                            bus_read_r <= 1'b0;
                            if (!flush && f1_valid) begin
                                fault_valid_r <= 1'b1;
                                fault_line_r  <= {fill_tag_r, fill_idx_r};
                            end
                            state <= IC_IDLE;
                        end
                        else if (fill_last || invalidate) begin
                            bus_read_r <= 1'b0;
                            if (invalidate || flush || !f1_valid) begin
                                f1_valid <= 1'b0;
                                state <= IC_IDLE;
                            end
                            else begin
                                state <= IC_RECHECK;
                            end
                        end
                        else begin
                            bus_addr_r  <= bus_addr_r + 32'd8;
                            fill_beat_r <= fill_beat_r + 1'b1;
                        end
                    end
                end

                IC_RECHECK: begin
                    if (flush) begin
                        f1_valid <= 1'b0;
                    end
                    state <= IC_IDLE;
                end

                default: begin
                    state <= IC_IDLE;
                end
            endcase
        end
    end
endmodule
