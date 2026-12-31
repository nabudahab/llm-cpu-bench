`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"
`include "mmio_if.vh"
`include "vortex_bus_pkg.vh"
`include "vortex_bus_if.vh"

// Vortex 2-bank 256-bit directory-coherent memory fabric + shared system/MMIO router.
//
// - Cacheable RAM requests (addr in [RAM_BASE, RAM_BASE + RAM_BYTES)) dispatch in
//   parallel across 2 independent vortex_dir_bank instances striped by addr[5].
// - Uncached, ROM, MMIO and out-of-range requests dispatch to the shared 64-bit
//   system port (ramif -> system_bus -> ROM / MMIO / error).
// - When DIRECT_RAM == 0 (standalone cpu testbench without vortex_ram), all requests
//   route through ramif so system_tb_tile_array works identically to stock Prism.
// - Per-tile 2-to-1 round-robin snoop arbiters multiplex snoops from both banks
//   onto each tile's independent snoop channel with bounded latency and zero deadlock.
module vortex_dir_fabric #(
    parameter int NUM_TILES  = 8,
    parameter bit DIRECT_RAM = 1,
    localparam int BANKS     = 2,
    localparam int BANK_W    = 1,
    localparam int BANK_ROWS = soc_config_pkg::RAM_BYTES / (32 * BANKS)
) (
    input  logic clk,
    input  logic n_rst,

    vortex_tile_bus_if.fabric tiles[NUM_TILES],
    vortex_ram_bank_if.requester ram_banks[BANKS],
    memory_port_if.requester ramif,

    // Fetch completion tap for ROM restart overlay & system_tb directed_array monitors
    output logic [NUM_TILES-1:0] ifetch_done,
    output logic [31:0]          ifetch_addr [NUM_TILES],
    output logic [NUM_TILES-1:0] ifetch_err
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import memory_map_pkg::*;
    import soc_config_pkg::*;
    import vortex_bus_pkg::*;

    localparam int ID_W = (NUM_TILES > 1) ? $clog2(NUM_TILES) : 1;

    // Unpack tile interface arrays into plain arrays for clean indexing
    logic [NUM_TILES-1:0] t_req_valid;
    vreq_op_t             t_req_op [NUM_TILES];
    logic [31:0]          t_req_addr [NUM_TILES];
    logic [255:0]         t_req_wdata [NUM_TILES];
    logic [7:0]           t_req_mask [NUM_TILES];

    logic [NUM_TILES-1:0] t_is_ram_cached;
    logic [BANK_W-1:0]    t_bank_id [NUM_TILES];

    logic [NUM_TILES-1:0] t_snoop_ack;
    logic [NUM_TILES-1:0] t_snoop_dirty;
    logic [255:0]         t_snoop_data [NUM_TILES];

    logic [NUM_TILES-1:0] t_snoop_valid_out;
    vsnoop_cmd_t          t_snoop_cmd_out [NUM_TILES];
    logic [31:0]          t_snoop_addr_out [NUM_TILES];

    logic [NUM_TILES-1:0] t_resp_valid_out;
    logic [255:0]         t_resp_data_out [NUM_TILES];
    logic [NUM_TILES-1:0] t_resp_shared_out;
    logic [NUM_TILES-1:0] t_resp_refill_out;
    logic [NUM_TILES-1:0] t_resp_error_out;

    localparam bit          RAM_POW2_ALIGNED = (RAM_BYTES > 0) &&
                                               ((RAM_BYTES & (RAM_BYTES - 1)) == 0) &&
                                               ((RAM_BASE  & (32'(RAM_BYTES) - 32'd1)) == 32'd0);
    localparam logic [31:0] RAM_ADDR_MASK    = ~(32'(RAM_BYTES) - 32'd1);

    for (genvar h = 0; h < NUM_TILES; h++) begin : g_unpack
        logic in_ram;
        logic is_cached_op;

        assign t_req_valid[h] = tiles[h].req_valid;
        assign t_req_op[h]    = tiles[h].req_op;
        assign t_req_addr[h]  = tiles[h].req_addr;
        assign t_req_wdata[h] = tiles[h].req_wdata;
        assign t_req_mask[h]  = tiles[h].req_mask;

        assign in_ram = RAM_POW2_ALIGNED
                        ? ((t_req_addr[h] & RAM_ADDR_MASK) == RAM_BASE)
                        : ((t_req_addr[h] >= RAM_BASE) &&
                           ((t_req_addr[h] - RAM_BASE) < 32'(RAM_BYTES)));
        assign is_cached_op = (t_req_op[h] inside {
            VREQ_IFETCH, VREQ_GET_S, VREQ_GET_M, VREQ_UPGR, VREQ_WB
        });
        assign t_is_ram_cached[h] = DIRECT_RAM && t_req_valid[h] && in_ram && is_cached_op;
        assign t_bank_id[h]       = t_req_addr[h][5 +: BANK_W];

        assign tiles[h].resp_valid  = t_resp_valid_out[h];
        assign tiles[h].resp_data   = t_resp_data_out[h];
        assign tiles[h].resp_shared = t_resp_shared_out[h];
        assign tiles[h].resp_refill = t_resp_refill_out[h];
        assign tiles[h].resp_error  = t_resp_error_out[h];

        assign tiles[h].snoop_valid = t_snoop_valid_out[h];
        assign tiles[h].snoop_cmd   = t_snoop_cmd_out[h];
        assign tiles[h].snoop_addr  = t_snoop_addr_out[h];

        assign t_snoop_ack[h]   = tiles[h].snoop_ack;
        assign t_snoop_dirty[h] = tiles[h].snoop_dirty;
        assign t_snoop_data[h]  = tiles[h].snoop_data;

        // Fetch completion tap
        assign ifetch_done[h] = t_resp_valid_out[h] && (t_req_op[h] == VREQ_IFETCH);
        assign ifetch_addr[h] = t_req_addr[h];
        assign ifetch_err[h]  = t_resp_error_out[h];
    end

    // ---- 2 Directory Banks ----
    logic [NUM_TILES-1:0] b_resp_valid [BANKS];
    logic [255:0]         b_resp_data [BANKS];
    logic [BANKS-1:0]     b_resp_shared;
    logic [BANKS-1:0]     b_resp_refill;

    logic [NUM_TILES-1:0] b_snoop_req [BANKS];
    vsnoop_cmd_t          b_snoop_cmd [BANKS];
    logic [31:0]          b_snoop_addr [BANKS];
    logic [NUM_TILES-1:0] b_snoop_ack [BANKS];
    logic [NUM_TILES-1:0] b_snoop_dirty [BANKS];

    if (DIRECT_RAM) begin : g_dir_banks
        for (genvar b = 0; b < BANKS; b++) begin : g_bank
            logic [NUM_TILES-1:0] bank_tile_req;

            for (genvar h = 0; h < NUM_TILES; h++) begin : g_sel
                assign bank_tile_req[h] = t_is_ram_cached[h] && (t_bank_id[h] == BANK_W'(b));
            end

            vortex_dir_bank #(
                .NUM_TILES (NUM_TILES),
                .BANK_ID   (b),
                .BANK_ROWS (BANK_ROWS),
                .BANK_BITS (BANK_W)
            ) u_bank (
                .clk              (clk),
                .n_rst            (n_rst),
                .tile_req_valid   (bank_tile_req),
                .tile_req_op      (t_req_op),
                .tile_req_addr    (t_req_addr),
                .tile_req_wdata   (t_req_wdata),
                .bank_resp_valid  (b_resp_valid[b]),
                .bank_resp_data   (b_resp_data[b]),
                .bank_resp_shared (b_resp_shared[b]),
                .bank_resp_refill (b_resp_refill[b]),
                .snoop_req_valid  (b_snoop_req[b]),
                .snoop_req_cmd    (b_snoop_cmd[b]),
                .snoop_req_addr   (b_snoop_addr[b]),
                .snoop_ack        (b_snoop_ack[b]),
                .snoop_dirty      (b_snoop_dirty[b]),
                .snoop_data       (t_snoop_data),
                .ram_bank         (ram_banks[b])
            );
        end
    end
    else begin : g_no_dir_banks
        for (genvar b = 0; b < BANKS; b++) begin : g_tie
            assign b_resp_valid[b]  = '0;
            assign b_resp_data[b]   = '0;
            assign b_resp_shared[b] = 1'b0;
            assign b_resp_refill[b] = 1'b0;
            assign b_snoop_req[b]   = '0;
            assign b_snoop_cmd[b]   = VSNOOP_NONE;
            assign b_snoop_addr[b]  = '0;
            assign ram_banks[b].en    = 1'b0;
            assign ram_banks[b].we    = 1'b0;
            assign ram_banks[b].row   = '0;
            assign ram_banks[b].wdata = '0;
        end
    end

    // ---- Per-Tile 2-to-1 Snoop Arbiters ----
    for (genvar h = 0; h < NUM_TILES; h++) begin : g_snoop_arb
        logic             s_busy;
        logic [BANK_W-1:0] s_grant;
        logic [BANK_W-1:0] s_rr;
        logic [BANKS-1:0] req_vec;
        logic             pick_hit;
        logic [BANK_W-1:0] pick_id;

        assign req_vec = {b_snoop_req[1][h], b_snoop_req[0][h]};

        always_comb begin
            pick_hit = |req_vec;
            if (req_vec[s_rr]) begin
                pick_id = s_rr;
            end
            else begin
                pick_id = ~s_rr;
            end
        end

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                s_busy               <= 1'b0;
                s_grant              <= '0;
                s_rr                 <= '0;
                t_snoop_valid_out[h] <= 1'b0;
                t_snoop_cmd_out[h]   <= VSNOOP_NONE;
                t_snoop_addr_out[h]  <= '0;
            end
            else if (s_busy) begin
                if (t_snoop_ack[h]) begin
                    s_busy               <= 1'b0;
                    t_snoop_valid_out[h] <= 1'b0;
                    s_rr                 <= ~s_grant;
                end
            end
            else if (pick_hit) begin
                s_busy               <= 1'b1;
                s_grant              <= pick_id;
                t_snoop_valid_out[h] <= 1'b1;
                t_snoop_cmd_out[h]   <= b_snoop_cmd[pick_id];
                t_snoop_addr_out[h]  <= b_snoop_addr[pick_id];
            end
        end

        for (genvar b = 0; b < BANKS; b++) begin : g_ack_route
            assign b_snoop_ack[b][h]   = s_busy && (s_grant == BANK_W'(b)) && t_snoop_ack[h];
            assign b_snoop_dirty[b][h] = s_busy && (s_grant == BANK_W'(b)) && t_snoop_dirty[h];
        end
    end

    // ---- Shared System / ROM / MMIO Port (64-bit memory_port_if ramif) ----
    // Handles all requests where !t_is_ram_cached[h]:
    //   - VREQ_IFETCH (to ROM or unmapped fault): 4 x 64-bit MEMORY_FETCH beats
    //     (or abort immediately on first beat error)
    //   - VREQ_UNCACHED_RD / VREQ_UNCACHED_WR: single 64-bit beat
    //   - Cached ops when DIRECT_RAM == 0: 4 x 64-bit beats
    typedef enum logic [1:0] {
        SYS_IDLE = 2'd0,
        SYS_BEAT = 2'd1,
        SYS_RESP = 2'd2
    } sys_state_t;

    sys_state_t           sys_state;
    logic [ID_W-1:0]      sys_rr;
    logic [ID_W-1:0]      sys_hart;
    vreq_op_t             sys_op;
    logic [31:0]          sys_addr;
    logic [255:0]         sys_wdata;
    logic [7:0]           sys_mask;
    logic [1:0]           sys_beat;
    logic                 sys_multi_beat;
    logic [255:0]         sys_rbuf;
    logic                 sys_err_r;
    logic [NUM_TILES-1:0] sys_resp_valid_r;

    logic [NUM_TILES-1:0] sys_req_vec;
    logic                 sys_arb_hit;
    logic [ID_W-1:0]      sys_arb_id;

    for (genvar h = 0; h < NUM_TILES; h++) begin : g_sys_req
        assign sys_req_vec[h] = t_req_valid[h] && !t_is_ram_cached[h];
    end

    always_comb begin
        sys_arb_hit = 1'b0;
        sys_arb_id  = sys_rr;
        for (int i = 0; i < NUM_TILES; i++) begin
            int idx;
            idx = (int'(sys_rr) + i) % NUM_TILES;
            if (!sys_arb_hit && sys_req_vec[idx]) begin
                sys_arb_hit = 1'b1;
                sys_arb_id  = ID_W'(idx);
            end
        end
    end

    always_comb begin
        ramif.valid       = (sys_state == SYS_BEAT);
        ramif.address     = sys_multi_beat ? {sys_addr[31:5], sys_beat, 3'b000} : {sys_addr[31:3], 3'b000};
        ramif.byte_enable = sys_multi_beat ? 8'hff : sys_mask;
        ramif.write_data  = sys_multi_beat ? sys_wdata[64*sys_beat +: 64] : sys_wdata[63:0];

        case (sys_op)
            VREQ_IFETCH:      begin ramif.operation = MEMORY_FETCH; end
            VREQ_UNCACHED_WR: begin ramif.operation = MEMORY_WRITE; end
            VREQ_WB:          begin ramif.operation = MEMORY_WRITE; end
            default:          begin ramif.operation = MEMORY_READ;  end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sys_state        <= SYS_IDLE;
            sys_rr           <= '0;
            sys_hart         <= '0;
            sys_op           <= VREQ_NONE;
            sys_addr         <= '0;
            sys_wdata        <= '0;
            sys_mask         <= 8'hff;
            sys_beat         <= 2'd0;
            sys_multi_beat   <= 1'b0;
            sys_rbuf         <= '0;
            sys_err_r        <= 1'b0;
            sys_resp_valid_r <= '0;
        end
        else begin
            sys_resp_valid_r <= '0;

            case (sys_state)
                SYS_IDLE: begin
                    if (sys_arb_hit) begin
                        sys_hart       <= sys_arb_id;
                        sys_op         <= t_req_op[sys_arb_id];
                        sys_addr       <= t_req_addr[sys_arb_id];
                        sys_wdata      <= t_req_wdata[sys_arb_id];
                        sys_mask       <= t_req_mask[sys_arb_id];
                        sys_beat       <= 2'd0;
                        sys_multi_beat <= (t_req_op[sys_arb_id] inside {
                            VREQ_IFETCH, VREQ_GET_S, VREQ_GET_M, VREQ_WB
                        });
                        sys_err_r      <= 1'b0;
                        sys_rr         <= ID_W'((int'(sys_arb_id) + 1) % NUM_TILES);
                        if (t_req_op[sys_arb_id] == VREQ_UPGR) begin
                            // Fallback when DIRECT_RAM==0: trivial upgrade ack
                            sys_resp_valid_r <= NUM_TILES'(1) << sys_arb_id;
                            sys_state        <= SYS_RESP;
                        end
                        else begin
                            sys_state <= SYS_BEAT;
                        end
                    end
                end

                SYS_BEAT: begin
                    if (ramif.complete) begin
                        if (ramif.error) begin
                            sys_err_r        <= 1'b1;
                            sys_resp_valid_r <= NUM_TILES'(1) << sys_hart;
                            sys_state        <= SYS_RESP;
                        end
                        else begin
                            if (sys_multi_beat) begin
                                sys_rbuf[64*sys_beat +: 64] <= ramif.read_data;
                                if (sys_beat == 2'd3) begin
                                    sys_resp_valid_r <= NUM_TILES'(1) << sys_hart;
                                    sys_state        <= SYS_RESP;
                                end
                                else begin
                                    sys_beat <= sys_beat + 2'd1;
                                end
                            end
                            else begin
                                sys_rbuf[63:0]   <= ramif.read_data;
                                sys_resp_valid_r <= NUM_TILES'(1) << sys_hart;
                                sys_state        <= SYS_RESP;
                            end
                        end
                    end
                end

                SYS_RESP: begin
                    sys_state <= SYS_IDLE;
                end

                default: begin
                    sys_state <= SYS_IDLE;
                end
            endcase
        end
    end

    // ---- Per-Tile Response Mux (3-to-1 one-hot from 2 banks + system port) ----
    for (genvar h = 0; h < NUM_TILES; h++) begin : g_resp_mux
        always_comb begin
            t_resp_valid_out[h]  = 1'b0;
            t_resp_data_out[h]   = '0;
            t_resp_shared_out[h] = 1'b0;
            t_resp_refill_out[h] = 1'b0;
            t_resp_error_out[h]  = 1'b0;

            if (sys_resp_valid_r[h]) begin
                t_resp_valid_out[h]  = 1'b1;
                t_resp_data_out[h]   = sys_rbuf;
                t_resp_shared_out[h] = 1'b0;
                t_resp_refill_out[h] = 1'b0;
                t_resp_error_out[h]  = sys_err_r;
            end
            else if (b_resp_valid[0][h]) begin
                t_resp_valid_out[h]  = 1'b1;
                t_resp_data_out[h]   = b_resp_data[0];
                t_resp_shared_out[h] = b_resp_shared[0];
                t_resp_refill_out[h] = b_resp_refill[0];
            end
            else if (b_resp_valid[1][h]) begin
                t_resp_valid_out[h]  = 1'b1;
                t_resp_data_out[h]   = b_resp_data[1];
                t_resp_shared_out[h] = b_resp_shared[1];
                t_resp_refill_out[h] = b_resp_refill[1];
            end
        end
    end
endmodule
