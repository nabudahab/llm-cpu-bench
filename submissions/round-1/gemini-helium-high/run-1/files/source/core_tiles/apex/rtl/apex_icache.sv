`ifndef APEX_ICACHE_SV
`define APEX_ICACHE_SV
`include "riscv_pkg.vh"
`include "memory_map_pkg.vh"
`include "core_uarch_pkg.vh"

// Parameterizable BRAM-backed L1 instruction cache (16-byte lines, 64-bit fetch beats).
// Supports direct-mapped (WAYS=1) or 2-way set-associative (WAYS=2) lookup.
// Valid bits are packed with tags inside tag_mem BRAMs and cleared by a sequential
// IC_INIT sweep on reset and fence.i (inv_all).
// Cacheable RAM misses refill via apex_ram direct read port (2 x 64-bit beats).
// Non-RAM (ROM) fetches bypass the cache via the uncached port (preserving Prism's ROM restart overlay).
module apex_icache #(
    parameter int CACHE_KB = 32,
    parameter int WAYS     = 2
) (
    input  logic        clk,
    input  logic        n_rst,

    // Fetch request (presented in F0, result available in F1)
    input  logic        flush,          // discard any in-flight/latched response
    input  logic        req_valid,
    input  logic [31:0] req_addr,       // 8-byte aligned byte address
    input  logic        req_accept,     // F1 may consume response / advance
    output logic        can_accept,     // I$ is idle and ready to accept a new F0 lookup
    output logic        resp_valid,
    output logic [63:0] resp_data,
    output logic        resp_fault,
    output logic [31:0] resp_fault_addr,

    // Maintenance (fence.i)
    input  logic        inv_all,
    output logic        inv_busy,

    // Direct banked RAM read port
    output logic        ram_rd_valid,
    output logic [31:0] ram_rd_addr,
    input  logic        ram_rd_ready,
    input  logic        ram_rd_resp_valid,
    input  logic [63:0] ram_rd_resp_data,

    // Uncached ROM fetch port
    output logic        uc_valid,
    output logic [31:0] uc_addr,
    input  logic        uc_ready,
    input  logic [63:0] uc_rdata,
    input  logic        uc_error
);
    import memory_map_pkg::*;

    localparam int IC_LINE_BYTES = 16;
    localparam int BEATS         = 2; // 16 / 8
    localparam int SETS          = (CACHE_KB * 1024) / (IC_LINE_BYTES * WAYS);
    localparam int IDX_W         = $clog2(SETS);
    localparam int OFF_W         = 4; // log2(16)
    localparam int TAG_W         = 32 - IDX_W - OFF_W;
    localparam int TAG_ENTRY_W   = TAG_W + 1; // {valid, tag}

    // 1-bit replacement per set in distributed LUTRAM (no async reset).
    (* ram_style = "distributed" *) logic repl_mem [0:SETS-1];

    typedef enum logic [2:0] {
        IC_INIT,
        IC_IDLE,
        IC_FILL_SEND,
        IC_FILL_WAIT,
        IC_UC_WAIT
    } ic_state_t;
    ic_state_t state;

    logic [IDX_W-1:0] init_cnt;
    logic             inv_pending_r;

    // Latched lookup from F0 -> F1
    logic                   req_valid_r;
    logic [31:0]            req_addr_r;
    logic                   req_is_ram_r;
    logic                   req_is_rom_r;
    logic [TAG_ENTRY_W-1:0] tag_raw_q [0:WAYS-1];
    logic [63:0]            dat_q     [0:WAYS-1];

    // Refill state
    logic [31:0]      fill_addr;
    logic [IDX_W-1:0] fill_set;
    logic [TAG_W-1:0] fill_tag;
    logic             fill_way;
    logic             fill_beat;      // 0 or 1
    logic [63:0]      fill_buf [0:1];
    logic             fill_inv_seen;  // inv_all happened during refill -> discard install
    logic             fill_flushed;   // flush happened during refill -> discard response
    logic             uc_flushed;     // flush happened during uncached fetch -> discard response
    logic             uc_done_r;
    logic [63:0]      uc_data_r;
    logic             uc_err_r;
    logic [31:0]      uc_addr_r;
    logic             fill_done_r;
    logic [31:0]      fill_done_addr_r;
    logic [63:0]      fill_done_data_r;

    // Address classification (combinational on F0 address)
    logic req_is_ram;
    logic req_is_rom;
    assign req_is_ram = ((req_addr - RAM_BASE) < `PRISM_RAM_BYTES);
    assign req_is_rom = ((req_addr - BOOT_ROM_BASE) < `PRISM_BOOT_ROM_BYTES);

    // Hit detection in F1
    logic [IDX_W-1:0] rd_idx;
    logic [TAG_W-1:0] rd_tag;
    logic [WAYS-1:0]  way_hit;
    logic             cache_hit;
    logic [63:0]      hit_data;

    assign rd_idx = req_addr_r[OFF_W + IDX_W - 1 : OFF_W];
    assign rd_tag = req_addr_r[31 : OFF_W + IDX_W];

    always_comb begin
        way_hit  = '0;
        hit_data = 64'd0;
        for (int w = 0; w < WAYS; w++) begin
            if (tag_raw_q[w][TAG_W] && tag_raw_q[w][TAG_W-1:0] == rd_tag) begin
                way_hit[w] = 1'b1;
                hit_data   = dat_q[w];
            end
        end
        cache_hit = |way_hit;
    end

    // Response outputs to F1
    always_comb begin
        resp_valid      = 1'b0;
        resp_data       = 64'd0;
        resp_fault      = 1'b0;
        resp_fault_addr = req_addr_r;

        if (state == IC_IDLE && !inv_pending_r) begin
            if (fill_done_r && req_valid_r && req_addr_r == fill_done_addr_r) begin
                resp_valid = 1'b1;
                resp_data  = fill_done_data_r;
            end
            else if (uc_done_r && req_valid_r && req_addr_r == uc_addr_r) begin
                resp_valid = 1'b1;
                resp_data  = uc_data_r;
                resp_fault = uc_err_r;
            end
            else if (req_valid_r && !inv_all) begin
                if (req_is_ram_r) begin
                    if (cache_hit) begin
                        resp_valid = 1'b1;
                        resp_data  = hit_data;
                    end
                end
                else if (req_is_rom_r) begin
                    // Will launch uncached fetch
                end
                else begin
                    resp_valid = 1'b1;
                    resp_fault = 1'b1;
                end
            end
        end
    end

    assign can_accept   = (state == IC_IDLE) && !inv_all && !inv_pending_r;
    assign inv_busy     = (state == IC_INIT) || inv_pending_r;
    assign ram_rd_valid = (state == IC_FILL_SEND);
    assign ram_rd_addr  = {fill_addr[31:4], fill_beat, 3'b000};
    assign uc_valid     = (state == IC_UC_WAIT);
    assign uc_addr      = req_addr_r;

    // Explicit per-way BRAMs (valid packed in tag_mem MSB; cleared in IC_INIT).
    logic do_fill_write;
    assign do_fill_write = (state == IC_FILL_WAIT) && ram_rd_resp_valid &&
                           !fill_inv_seen && !inv_all && !inv_pending_r;

    for (genvar w = 0; w < WAYS; w++) begin : g_way
        (* ram_style = "block" *) logic [TAG_ENTRY_W-1:0] tag_mem  [0:SETS-1];
        (* ram_style = "block" *) logic [63:0]            data_mem [0:SETS*BEATS-1];

        logic                   tag_we;
        logic                   tag_en;
        logic [IDX_W-1:0]       tag_addr;
        logic [TAG_ENTRY_W-1:0] tag_wdata;
        logic                   data_we;

        assign tag_we    = (state == IC_INIT) || (do_fill_write && (fill_way == 1'(w)) && (fill_beat == 1'b1));
        assign tag_en    = tag_we || ((state == IC_IDLE) && req_accept && !flush && !inv_all && !inv_pending_r);
        assign tag_addr  = (state == IC_INIT) ? init_cnt :
                           (do_fill_write ? fill_set : req_addr[OFF_W + IDX_W - 1 : OFF_W]);
        assign tag_wdata = (state == IC_INIT) ? '0 : {1'b1, fill_tag};
        assign data_we   = do_fill_write && (fill_way == 1'(w));

        always_ff @(posedge clk) begin
            if (tag_en) begin
                if (tag_we) begin
                    tag_mem[tag_addr] <= tag_wdata;
                end
                else begin
                    tag_raw_q[w] <= tag_mem[tag_addr];
                end
            end
        end

        always_ff @(posedge clk) begin
            if (data_we) begin
                data_mem[{fill_set, fill_beat}] <= ram_rd_resp_data;
            end
        end

        always_ff @(posedge clk) begin
            if ((state == IC_IDLE) && req_accept && !flush && !inv_all && !inv_pending_r) begin
                dat_q[w] <= data_mem[{req_addr[OFF_W + IDX_W - 1 : OFF_W], req_addr[3]}];
            end
        end
    end

    // Distributed LUTRAM replacement bit update (hint only; decoupled from flush/req_accept for timing).
    always_ff @(posedge clk) begin
        if (state == IC_INIT) begin
            repl_mem[init_cnt] <= 1'b0;
        end
        else if (WAYS == 2 && do_fill_write && (fill_beat == 1'b1)) begin
            repl_mem[fill_set] <= ~fill_way;
        end
        else if (WAYS == 2 && state == IC_IDLE && req_valid_r && req_is_ram_r && cache_hit) begin
            repl_mem[rd_idx] <= way_hit[0];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state            <= IC_INIT;
            init_cnt         <= '0;
            inv_pending_r    <= 1'b0;
            req_valid_r      <= 1'b0;
            req_addr_r       <= 32'd0;
            req_is_ram_r     <= 1'b0;
            req_is_rom_r     <= 1'b0;
            fill_addr        <= 32'd0;
            fill_set         <= '0;
            fill_tag         <= '0;
            fill_way         <= 1'b0;
            fill_beat        <= 1'b0;
            fill_buf[0]      <= 64'd0;
            fill_buf[1]      <= 64'd0;
            fill_inv_seen    <= 1'b0;
            fill_flushed     <= 1'b0;
            uc_flushed       <= 1'b0;
            fill_done_r      <= 1'b0;
            fill_done_addr_r <= 32'd0;
            fill_done_data_r <= 64'd0;
            uc_done_r        <= 1'b0;
            uc_data_r        <= 64'd0;
            uc_err_r         <= 1'b0;
            uc_addr_r        <= 32'd0;
        end
        else begin
            if (inv_all && state != IC_INIT) begin
                fill_done_r <= 1'b0;
                req_valid_r <= 1'b0;
                if (state == IC_FILL_SEND || state == IC_FILL_WAIT) begin
                    fill_inv_seen <= 1'b1;
                    inv_pending_r <= 1'b1;
                end
                else if (state == IC_UC_WAIT) begin
                    inv_pending_r <= 1'b1;
                end
                else begin
                    state         <= IC_INIT;
                    init_cnt      <= '0;
                    inv_pending_r <= 1'b0;
                end
            end

            if (flush) begin
                req_valid_r <= 1'b0;
                fill_done_r <= 1'b0;
                uc_done_r   <= 1'b0;
                if (state == IC_FILL_SEND || state == IC_FILL_WAIT) begin
                    fill_flushed <= 1'b1;
                end
                if (state == IC_UC_WAIT) begin
                    uc_flushed <= 1'b1;
                end
            end

            case (state)
                IC_INIT: begin
                    req_valid_r <= 1'b0;
                    fill_done_r <= 1'b0;
                    uc_done_r   <= 1'b0;
                    if (init_cnt == IDX_W'(SETS - 1)) begin
                        init_cnt      <= '0;
                        inv_pending_r <= 1'b0;
                        state         <= IC_IDLE;
                    end
                    else begin
                        init_cnt <= init_cnt + IDX_W'(1);
                    end
                end

                IC_IDLE: begin
                    if (inv_pending_r && !inv_all) begin
                        state         <= IC_INIT;
                        init_cnt      <= '0;
                        inv_pending_r <= 1'b0;
                    end
                    else if (flush || inv_all) begin
                        req_valid_r <= 1'b0;
                        fill_done_r <= 1'b0;
                        uc_done_r   <= 1'b0;
                    end
                    else if (req_accept) begin
                        req_valid_r  <= req_valid;
                        req_addr_r   <= req_addr;
                        req_is_ram_r <= req_is_ram;
                        req_is_rom_r <= req_is_rom;
                        fill_done_r  <= 1'b0;
                        uc_done_r    <= 1'b0;
                    end
                    else if (req_valid_r && !resp_valid) begin
                        if (req_is_ram_r && !cache_hit) begin
                            fill_addr     <= req_addr_r;
                            fill_set      <= rd_idx;
                            fill_tag      <= rd_tag;
                            fill_way      <= (WAYS == 2) ? repl_mem[rd_idx] : 1'b0;
                            fill_beat     <= 1'b0;
                            fill_inv_seen <= 1'b0;
                            fill_flushed  <= 1'b0;
                            state         <= IC_FILL_SEND;
                        end
                        else if (req_is_rom_r) begin
                            uc_addr_r  <= req_addr_r;
                            uc_flushed <= 1'b0;
                            state      <= IC_UC_WAIT;
                        end
                    end
                end

                IC_FILL_SEND: begin
                    if (ram_rd_ready) begin
                        state <= IC_FILL_WAIT;
                    end
                end

                IC_FILL_WAIT: begin
                    if (ram_rd_resp_valid) begin
                        fill_buf[fill_beat] <= ram_rd_resp_data;
                        if (fill_beat == 1'b1) begin
                            if (!fill_inv_seen && !inv_all && !inv_pending_r && !fill_flushed && !flush) begin
                                fill_done_r      <= 1'b1;
                                fill_done_addr_r <= fill_addr;
                                fill_done_data_r <= fill_addr[3] ? ram_rd_resp_data : fill_buf[0];
                            end
                            fill_flushed <= 1'b0;
                            if (inv_pending_r || inv_all || fill_inv_seen) begin
                                state         <= IC_INIT;
                                init_cnt      <= '0;
                                inv_pending_r <= 1'b0;
                            end
                            else begin
                                state <= IC_IDLE;
                            end
                        end
                        else begin
                            fill_beat <= 1'b1;
                            state     <= IC_FILL_SEND;
                        end
                    end
                end

                IC_UC_WAIT: begin
                    if (uc_ready) begin
                        if (!uc_flushed && !flush && !inv_pending_r && !inv_all) begin
                            uc_done_r <= 1'b1;
                            uc_data_r <= uc_rdata;
                            uc_err_r  <= uc_error;
                        end
                        uc_flushed <= 1'b0;
                        if (inv_pending_r || inv_all) begin
                            state         <= IC_INIT;
                            init_cnt      <= '0;
                            inv_pending_r <= 1'b0;
                        end
                        else begin
                            state <= IC_IDLE;
                        end
                    end
                end

                default: state <= IC_IDLE;
            endcase
        end
    end
endmodule
`endif
