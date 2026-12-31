`include "vortex_bus_pkg.vh"
`include "vortex_bus_if.vh"

// Single bank (1 of 2) of the Vortex 256-bit full-map directory coherence fabric.
// Handles all cacheable RAM requests whose addr[5 +: BANK_BITS] == BANK_ID
// concurrently with the other bank.
//
// Directory entry layout per 32-byte line (stored in TDP BRAM, 0 valid FFs):
//   { owner_valid (1b), owner_id (ID_W b), sharers (NUM_TILES b) }
// All-zero entry = invalid/uncached. On reset, both TDP ports clear 2 rows/cycle
// while holding incoming tile requests.
module vortex_dir_bank #(
    parameter int NUM_TILES = 8,
    parameter int BANK_ID   = 0,
    parameter int BANK_ROWS = 4096,
    parameter int BANK_BITS = 1,
    localparam int ID_W     = (NUM_TILES > 1) ? $clog2(NUM_TILES) : 1,
    localparam int ROW_W    = (BANK_ROWS > 1) ? $clog2(BANK_ROWS) : 1,
    localparam int ROW_LSB  = 5 + BANK_BITS
) (
    input  logic clk,
    input  logic n_rst,

    // Incoming requests from all tiles targeting this bank
    input  logic [NUM_TILES-1:0]  tile_req_valid,
    input  vortex_bus_pkg::vreq_op_t tile_req_op [NUM_TILES],
    input  logic [31:0]           tile_req_addr [NUM_TILES],
    input  logic [255:0]          tile_req_wdata [NUM_TILES],

    // Outgoing responses from this bank (1-cycle registered pulse)
    output logic [NUM_TILES-1:0]  bank_resp_valid,
    output logic [255:0]          bank_resp_data,
    output logic                  bank_resp_shared,
    output logic                  bank_resp_refill,

    // Outgoing snoops to per-tile snoop arbiters
    output logic [NUM_TILES-1:0]         snoop_req_valid,
    output vortex_bus_pkg::vsnoop_cmd_t  snoop_req_cmd,
    output logic [31:0]                  snoop_req_addr,
    input  logic [NUM_TILES-1:0]         snoop_ack,
    input  logic [NUM_TILES-1:0]         snoop_dirty,
    input  logic [255:0]                 snoop_data [NUM_TILES],

    // Direct 256-bit RAM bank port (2-cycle read latency)
    vortex_ram_bank_if.requester ram_bank
);
    import vortex_bus_pkg::*;

    localparam int DIR_W    = 1 + ID_W + NUM_TILES;
    localparam int CLR_W    = (ROW_W > 1) ? (ROW_W - 1) : 1;

    typedef enum logic [2:0] {
        B_RESET_CLEAR  = 3'd0,
        B_IDLE         = 3'd1,
        B_LOOKUP       = 3'd2,
        B_DIR_RD0      = 3'd3,
        B_DIR_EVAL     = 3'd4,
        B_SNOOP_WAIT   = 3'd5,
        B_SNOOP_COMMIT = 3'd6,
        B_RESP         = 3'd7
    } bank_state_t;

    bank_state_t             state;
    logic [CLR_W-1:0]        clr_cnt_r;
    logic [ID_W-1:0]         rr_ptr;
    logic [ID_W-1:0]         cur_hart;
    vreq_op_t                cur_op;
    logic [31:0]             cur_addr;
    logic [ROW_W-1:0]        cur_row;
    logic [255:0]            cur_wdata;

    // Directory True Dual-Port BRAM (1 RAMB36E1 per bank, 0 valid FFs!)
    logic [31:0]             dir_a_rdata_raw;
    logic [31:0]             dir_b_rdata_unused;
    logic [DIR_W-1:0]        dir_rdata_r;

    // Snoop tracking
    logic [NUM_TILES-1:0]    snoop_pending_r;
    vsnoop_cmd_t             snoop_cmd_r;
    logic                    snoop_got_dirty_r;
    logic [255:0]            snoop_line_buf_r;
    logic [ID_W-1:0]         old_owner_r;
    logic                    cur_promoted_r; // UPGR promoted to GET_M due to race

    // Registered response outputs
    logic [NUM_TILES-1:0]    resp_valid_r;
    logic [255:0]            resp_data_r;
    logic                    resp_shared_r;
    logic                    resp_refill_r;

    // Round-robin grant among requesting tiles
    logic                    arb_hit;
    logic [ID_W-1:0]         arb_id;

    always_comb begin
        arb_hit = 1'b0;
        arb_id  = rr_ptr;
        for (int i = 0; i < NUM_TILES; i++) begin
            int idx;
            idx = (int'(rr_ptr) + i) % NUM_TILES;
            if (!arb_hit && tile_req_valid[idx]) begin
                arb_hit = 1'b1;
                arb_id  = ID_W'(idx);
            end
        end
    end

    // Unpacked live directory entry at B_DIR_EVAL (0 = invalid/empty!)
    logic                 d_owner_v;
    logic [ID_W-1:0]      d_owner_id;
    logic [NUM_TILES-1:0] d_sharers;
    logic [NUM_TILES-1:0] cur_hart_mask;

    assign d_owner_v     = dir_rdata_r[NUM_TILES + ID_W];
    assign d_owner_id    = dir_rdata_r[NUM_TILES +: ID_W];
    assign d_sharers     = dir_rdata_r[NUM_TILES-1:0];
    assign cur_hart_mask = NUM_TILES'(1) << cur_hart;

    // Directory write port signals (computed in B_DIR_EVAL or B_SNOOP_WAIT completion)
    logic                 dir_we;
    logic [DIR_W-1:0]     dir_wdata;
    logic                 ram_en;
    logic                 ram_we;
    logic [ROW_W-1:0]     ram_row;
    logic [255:0]         ram_wdata;

    // Snoop ack aggregation (at most one dirty supplier)
    logic                 any_dirty_ack;
    logic [255:0]         dirty_ack_data;
    logic [NUM_TILES-1:0] next_pending;

    always_comb begin
        any_dirty_ack  = 1'b0;
        dirty_ack_data = '0;
        next_pending   = snoop_pending_r & ~snoop_ack;
        for (int i = 0; i < NUM_TILES; i++) begin
            if (snoop_pending_r[i] && snoop_ack[i] && snoop_dirty[i]) begin
                any_dirty_ack  = 1'b1;
                dirty_ack_data = snoop_data[i];
            end
        end
    end

    // Combinational decision for directory/RAM writes on state transitions
    logic                 eval_need_snoop;
    logic [NUM_TILES-1:0] eval_snoop_mask;
    vsnoop_cmd_t          eval_snoop_cmd;
    logic                 eval_promote_upgr;
    logic                 eval_dir_we;
    logic [DIR_W-1:0]     eval_dir_wdata;
    logic                 eval_ram_we;
    logic                 eval_resp_shared;
    logic                 eval_resp_refill;

    always_comb begin
        logic                 still_holder;
        logic [NUM_TILES-1:0] other_sharers;
        logic [NUM_TILES-1:0] owner_mask;

        eval_need_snoop   = 1'b0;
        eval_snoop_mask   = '0;
        eval_snoop_cmd    = VSNOOP_NONE;
        eval_promote_upgr = 1'b0;
        eval_dir_we       = 1'b0;
        eval_dir_wdata    = dir_rdata_r;
        eval_ram_we       = 1'b0;
        eval_resp_shared  = 1'b0;
        eval_resp_refill  = 1'b0;

        other_sharers = d_sharers & ~cur_hart_mask;
        owner_mask    = NUM_TILES'(1) << d_owner_id;
        still_holder  = (!d_owner_v && d_sharers[cur_hart]) ||
                        (d_owner_v && (d_owner_id == cur_hart));

        case (cur_op)
            VREQ_WB: begin
                if (d_owner_v && (d_owner_id == cur_hart)) begin
                    eval_ram_we    = 1'b1;
                    eval_dir_we    = 1'b1;
                    eval_dir_wdata = '0;
                end
                else if (!d_owner_v && d_sharers[cur_hart]) begin
                    eval_dir_we    = 1'b1;
                    eval_dir_wdata = {1'b0, {ID_W{1'b0}}, other_sharers};
                end
            end

            VREQ_IFETCH: begin
                if (d_owner_v) begin
                    eval_need_snoop = 1'b1;
                    eval_snoop_mask = owner_mask;
                    eval_snoop_cmd  = VSNOOP_RD;
                end
            end

            VREQ_GET_S: begin
                if (d_owner_v && (d_owner_id != cur_hart)) begin
                    eval_need_snoop = 1'b1;
                    eval_snoop_mask = owner_mask;
                    eval_snoop_cmd  = VSNOOP_RD;
                end
                else if (d_owner_v && (d_owner_id == cur_hart)) begin
                    eval_resp_shared = 1'b0;
                end
                else begin
                    if (other_sharers == '0) begin
                        eval_dir_we      = 1'b1;
                        eval_dir_wdata   = {1'b1, cur_hart, {NUM_TILES{1'b0}}};
                        eval_resp_shared = 1'b0;
                    end
                    else begin
                        eval_dir_we      = 1'b1;
                        eval_dir_wdata   = {1'b0, {ID_W{1'b0}}, (d_sharers | cur_hart_mask)};
                        eval_resp_shared = 1'b1;
                    end
                end
            end

            VREQ_GET_M: begin
                if (d_owner_v && (d_owner_id != cur_hart)) begin
                    eval_need_snoop = 1'b1;
                    eval_snoop_mask = owner_mask;
                    eval_snoop_cmd  = VSNOOP_INV;
                end
                else if (!d_owner_v && (other_sharers != '0)) begin
                    eval_need_snoop = 1'b1;
                    eval_snoop_mask = other_sharers;
                    eval_snoop_cmd  = VSNOOP_INV;
                end
                else begin
                    eval_dir_we    = 1'b1;
                    eval_dir_wdata = {1'b1, cur_hart, {NUM_TILES{1'b0}}};
                end
            end

            VREQ_UPGR: begin
                if (still_holder) begin
                    eval_resp_refill = 1'b0;
                    if (!d_owner_v && (other_sharers != '0)) begin
                        eval_need_snoop = 1'b1;
                        eval_snoop_mask = other_sharers;
                        eval_snoop_cmd  = VSNOOP_INV;
                    end
                    else begin
                        eval_dir_we    = 1'b1;
                        eval_dir_wdata = {1'b1, cur_hart, {NUM_TILES{1'b0}}};
                    end
                end
                else begin
                    eval_promote_upgr = 1'b1;
                    eval_resp_refill  = 1'b1;
                    if (d_owner_v && (d_owner_id != cur_hart)) begin
                        eval_need_snoop = 1'b1;
                        eval_snoop_mask = owner_mask;
                        eval_snoop_cmd  = VSNOOP_INV;
                    end
                    else if (!d_owner_v && (other_sharers != '0)) begin
                        eval_need_snoop = 1'b1;
                        eval_snoop_mask = other_sharers;
                        eval_snoop_cmd  = VSNOOP_INV;
                    end
                    else begin
                        eval_dir_we    = 1'b1;
                        eval_dir_wdata = {1'b1, cur_hart, {NUM_TILES{1'b0}}};
                    end
                end
            end

            default: begin
            end
        endcase
    end

    // Drive RAM bank and directory write signals (snoop writeback runs from local FFs in B_SNOOP_COMMIT!)
    logic [DIR_W-1:0] snoop_new_dir;

    always_comb begin
        logic [NUM_TILES-1:0] old_owner_mask;
        old_owner_mask = NUM_TILES'(1) << old_owner_r;
        case (cur_op)
            VREQ_IFETCH: begin
                snoop_new_dir = {1'b0, {ID_W{1'b0}}, old_owner_mask};
            end

            VREQ_GET_S: begin
                snoop_new_dir = {1'b0, {ID_W{1'b0}}, (old_owner_mask | cur_hart_mask)};
            end

            default: begin
                snoop_new_dir = {1'b1, cur_hart, {NUM_TILES{1'b0}}};
            end
        endcase
    end

    always_comb begin
        ram_en    = 1'b0;
        ram_we    = 1'b0;
        ram_row   = cur_row;
        ram_wdata = cur_wdata;
        dir_we    = 1'b0;
        dir_wdata = '0;

        if (state == B_LOOKUP) begin
            // Drive RAM BRAM read strictly from local bank FFs (severs cross-chip tile_req_addr!)
            ram_en  = 1'b1;
            ram_we  = 1'b0;
            ram_row = cur_row;
        end
        else if (state == B_DIR_EVAL) begin
            if (eval_ram_we) begin
                ram_en    = 1'b1;
                ram_we    = 1'b1;
                ram_row   = cur_row;
                ram_wdata = cur_wdata;
            end
            if (eval_dir_we) begin
                dir_we    = 1'b1;
                dir_wdata = eval_dir_wdata;
            end
        end
        else if (state == B_SNOOP_COMMIT) begin
            dir_we    = 1'b1;
            dir_wdata = snoop_new_dir;
            if (snoop_got_dirty_r) begin
                ram_en    = 1'b1;
                ram_we    = 1'b1;
                ram_row   = cur_row;
                ram_wdata = snoop_line_buf_r;
            end
        end
    end

    assign ram_bank.en    = ram_en;
    assign ram_bank.we    = ram_we;
    assign ram_bank.row   = 13'(ram_row);
    assign ram_bank.wdata = ram_wdata;

    // Directory TDP BRAM: clears 2 rows/cycle during B_RESET_CLEAR, normal read/write on Port A
    logic             dir_a_en;
    logic [3:0]       dir_a_we;
    logic [ROW_W-1:0] dir_a_addr;
    logic [31:0]      dir_a_wdata;
    logic             dir_b_en;
    logic [3:0]       dir_b_we;
    logic [ROW_W-1:0] dir_b_addr;

    always_comb begin
        dir_a_en    = 1'b0;
        dir_a_we    = 4'b0000;
        dir_a_addr  = cur_row;
        dir_a_wdata = 32'd0;
        dir_b_en    = 1'b0;
        dir_b_we    = 4'b0000;
        dir_b_addr  = '0;

        if (state == B_RESET_CLEAR) begin
            dir_a_en    = 1'b1;
            dir_a_we    = 4'b1111;
            dir_a_addr  = {clr_cnt_r, 1'b0};
            dir_a_wdata = 32'd0;
            dir_b_en    = 1'b1;
            dir_b_we    = 4'b1111;
            dir_b_addr  = {clr_cnt_r, 1'b1};
        end
        else if (state == B_LOOKUP) begin
            dir_a_en   = 1'b1;
            dir_a_addr = cur_row;
        end
        else if (dir_we) begin
            dir_a_en    = 1'b1;
            dir_a_we    = 4'b1111;
            dir_a_addr  = cur_row;
            dir_a_wdata = {{(32-DIR_W){1'b0}}, dir_wdata};
        end
    end

    vortex_tdp_ram32 #(.WORDS(BANK_ROWS)) u_dir_ram (
        .clk     (clk),
        .a_en    (dir_a_en),
        .a_we    (dir_a_we),
        .a_addr  (dir_a_addr),
        .a_wdata (dir_a_wdata),
        .a_rdata (dir_a_rdata_raw),
        .b_en    (dir_b_en),
        .b_we    (dir_b_we),
        .b_addr  (dir_b_addr),
        .b_wdata (32'd0),
        .b_rdata (dir_b_rdata_unused)
    );

    // 2nd stage register aligns directory output with RAM bank 2-cycle latency
    always_ff @(posedge clk) begin
        dir_rdata_r <= dir_a_rdata_raw[DIR_W-1:0];
    end

    // Main Bank FSM
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state             <= B_RESET_CLEAR;
            clr_cnt_r         <= '0;
            rr_ptr            <= '0;
            cur_hart          <= '0;
            cur_op            <= VREQ_NONE;
            cur_addr          <= '0;
            cur_row           <= '0;
            cur_wdata         <= '0;
            snoop_pending_r   <= '0;
            snoop_cmd_r       <= VSNOOP_NONE;
            snoop_got_dirty_r <= 1'b0;
            snoop_line_buf_r  <= '0;
            old_owner_r       <= '0;
            cur_promoted_r    <= 1'b0;
            resp_valid_r      <= '0;
            resp_data_r       <= '0;
            resp_shared_r     <= 1'b0;
            resp_refill_r     <= 1'b0;
        end
        else begin
            resp_valid_r <= '0;

            case (state)
                B_RESET_CLEAR: begin
                    if (clr_cnt_r == {CLR_W{1'b1}}) begin
                        state <= B_IDLE;
                    end
                    else begin
                        clr_cnt_r <= clr_cnt_r + CLR_W'(1);
                    end
                end

                B_IDLE: begin
                    if (arb_hit) begin
                        logic [ROW_W-1:0] next_row;
                        next_row  = tile_req_addr[arb_id][ROW_LSB +: ROW_W];
                        cur_hart  <= arb_id;
                        cur_op    <= tile_req_op[arb_id];
                        cur_addr  <= tile_req_addr[arb_id];
                        cur_row   <= next_row;
                        cur_wdata <= tile_req_wdata[arb_id];
                        rr_ptr    <= ID_W'((int'(arb_id) + 1) % NUM_TILES);
                        state     <= B_LOOKUP;
                    end
                end

                B_LOOKUP: begin
                    state <= B_DIR_RD0;
                end

                B_DIR_RD0: begin
                    state <= B_DIR_EVAL;
                end

                B_DIR_EVAL: begin
                    old_owner_r    <= d_owner_id;
                    cur_promoted_r <= eval_promote_upgr;
                    if (eval_need_snoop) begin
                        snoop_pending_r   <= eval_snoop_mask;
                        snoop_cmd_r       <= eval_snoop_cmd;
                        snoop_got_dirty_r <= 1'b0;
                        snoop_line_buf_r  <= ram_bank.rdata;
                        state             <= B_SNOOP_WAIT;
                    end
                    else begin
                        resp_valid_r  <= cur_hart_mask;
                        resp_data_r   <= ram_bank.rdata;
                        resp_shared_r <= eval_resp_shared;
                        resp_refill_r <= eval_resp_refill;
                        state         <= B_RESP;
                    end
                end

                B_SNOOP_WAIT: begin
                    snoop_pending_r <= next_pending;
                    if (any_dirty_ack) begin
                        snoop_got_dirty_r <= 1'b1;
                        snoop_line_buf_r  <= dirty_ack_data;
                    end
                    if (next_pending == '0) begin
                        state <= B_SNOOP_COMMIT;
                    end
                end

                B_SNOOP_COMMIT: begin
                    resp_valid_r  <= cur_hart_mask;
                    resp_data_r   <= snoop_line_buf_r;
                    resp_shared_r <= (cur_op == VREQ_GET_S);
                    resp_refill_r <= cur_promoted_r;
                    state         <= B_RESP;
                end

                B_RESP: begin
                    state <= B_IDLE;
                end

                default: begin
                    state <= B_IDLE;
                end
            endcase
        end
    end

    assign bank_resp_valid  = resp_valid_r;
    assign bank_resp_data   = resp_data_r;
    assign bank_resp_shared = resp_shared_r;
    assign bank_resp_refill = resp_refill_r;

    assign snoop_req_valid = (state == B_SNOOP_WAIT) ? snoop_pending_r : '0;
    assign snoop_req_cmd   = snoop_cmd_r;
    assign snoop_req_addr  = {cur_addr[31:5], 5'd0};
endmodule
