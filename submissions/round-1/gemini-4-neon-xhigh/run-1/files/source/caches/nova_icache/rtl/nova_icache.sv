`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "icache_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "nova_icache_if.vh"

// BRAM-backed 2-way set-associative instruction cache with 32-byte lines
// (4 x 64-bit fabric beats) and 128-bit (16-byte) single-cycle read bandwidth.
// Valid bits are packed alongside tags inside the tag BRAMs ({valid, tag}) and
// cleared sequentially on reset and FENCE.I invalidation (zero valid-bit FFs).
//
// Synchronous BRAM lookup:
//   - Cycle T: core drives req_valid & req_addr (accepted when req_ready=1)
//   - Cycle T+1: tag + data BRAM outputs compared -> resp_valid=1 on hit!
//     On miss, FSM refills all 4 beats from cache_fabric_if, installs the line,
//     and supplies the 128-bit bundle (unless cancelled).
module nova_icache #(
    parameter int INDEX_W    = icache_uarch_pkg::IIDX_W,
    parameter int WAYS       = icache_uarch_pkg::IWAYS,
    parameter int LINE_BYTES = icache_uarch_pkg::ILINE_BYTES,
    parameter bit PIPE_RESP  = 1'b1
) (
    input  logic clk,
    input  logic n_rst,
    nova_icache_if.cache fetch,
    cache_fabric_if.icache cache_bus
);
    import memory_bus_pkg::*;

    localparam int SETS        = 1 << INDEX_W;
    localparam int OFFSET_W    = $clog2(LINE_BYTES); // 5 for 32-byte lines
    localparam int TAG_W       = 32 - INDEX_W - OFFSET_W;
    localparam int TAG_ENTRY_W = TAG_W + 1;          // {valid, tag}
    localparam int BEATS       = LINE_BYTES / BEAT_BYTES; // 4 for 32-byte lines
    localparam int BEAT_IDX_W  = $clog2(BEATS);           // 2
    localparam int HALF_IDX    = INDEX_W + 1;             // {set, half-line (addr[4])}

    // Two ways of 128-bit data stored as two 64-bit BRAM banks per way (lo64, hi64)
    // so 64-bit refill beats write cleanly without read-modify-write.
    (* ram_style = "block" *) logic [63:0]              data_w0_lo [0:(SETS*2)-1];
    (* ram_style = "block" *) logic [63:0]              data_w0_hi [0:(SETS*2)-1];
    (* ram_style = "block" *) logic [63:0]              data_w1_lo [0:(SETS*2)-1];
    (* ram_style = "block" *) logic [63:0]              data_w1_hi [0:(SETS*2)-1];
    (* ram_style = "block" *) logic [TAG_ENTRY_W-1:0]   tag_w0     [0:SETS-1];
    (* ram_style = "block" *) logic [TAG_ENTRY_W-1:0]   tag_w1     [0:SETS-1];

    // PLRU in LUTRAM (1 write port, zero reset)
    (* ram_style = "distributed" *) logic plru [0:SETS-1]; // 0 -> replace way 0, 1 -> replace way 1

    logic               plru_we;
    logic [INDEX_W-1:0] plru_set;
    logic               plru_val;

    typedef enum logic [2:0] {
        IC_INIT      = 3'd0,
        IC_IDLE      = 3'd1,
        IC_LOOKUP    = 3'd2,
        IC_FILL      = 3'd3,
        IC_FILL_RESP = 3'd4
    } state_t;

    state_t                state;
    logic [INDEX_W-1:0]    init_ptr;
    logic                  init_is_inv;
    logic                  inv_done_r;

    logic                  s1_valid;
    logic [31:0]           s1_addr;
    logic [INDEX_W-1:0]    s1_set;
    logic [TAG_W-1:0]      s1_tag;
    logic                  s1_half;

    // BRAM registered read outputs
    logic [63:0]             rd_w0_lo, rd_w0_hi;
    logic [63:0]             rd_w1_lo, rd_w1_hi;
    logic [TAG_ENTRY_W-1:0]  rd_tag0, rd_tag1;

    // Refill state
    logic [INDEX_W-1:0]    fill_set;
    logic [TAG_W-1:0]      fill_tag;
    logic                  fill_half;     // Requested half-line (addr[4])
    logic                  fill_way;
    logic [BEAT_IDX_W-1:0] fill_beat;
    logic                  fill_inv_victim_r;
    logic                  fill_cancelled;
    logic                  fill_fault;
    logic [127:0]          fill_buf;      // Captured requested 128-bit half-line

    // Registered response & PLRU write outputs (when PIPE_RESP=1 -> 0-level FFs into core!)
    logic                  resp_valid_r;
    logic                  resp_fault_r;
    logic [127:0]          resp_data_r;
    logic                  plru_we_r;
    logic [INDEX_W-1:0]    plru_set_r;
    logic                  plru_val_r;

    // Registered fabric request outputs
    logic                  bus_req_r;
    logic [31:0]           bus_addr_r;

    assign cache_bus.instruction_read    = bus_req_r;
    assign cache_bus.instruction_address = bus_addr_r;
    assign fetch.invalidate_done         = inv_done_r;

    // Tag hit check in lookup stage
    logic hit_w0;
    logic hit_w1;
    logic lookup_hit;

    assign hit_w0     = rd_tag0[TAG_W] && (rd_tag0[TAG_W-1:0] == s1_tag);
    assign hit_w1     = (WAYS > 1) && rd_tag1[TAG_W] && (rd_tag1[TAG_W-1:0] == s1_tag);
    assign lookup_hit = s1_valid && (hit_w0 || hit_w1);

    // Victim way selection: prefer invalid way, else PLRU
    logic victim_way;
    always_comb begin
        if (WAYS == 1) begin
            victim_way = 1'b0;
        end
        else if (!rd_tag0[TAG_W]) begin
            victim_way = 1'b0;
        end
        else if (!rd_tag1[TAG_W]) begin
            victim_way = 1'b1;
        end
        else begin
            victim_way = plru[s1_set];
        end
    end

    // Core handshake:
    // When PIPE_RESP=1, can_accept is purely registered (state == IC_IDLE), completely severing
    // tag_w0/w1 -> req_ready/BRAM ENARDEN and tag_w0/w1 -> core/lb_* paths!
    logic can_accept;
    assign can_accept = !fetch.invalidate && (
        PIPE_RESP ? (state == IC_IDLE) : (
            (state == IC_IDLE) ||
            (state == IC_LOOKUP && lookup_hit) ||
            (state == IC_LOOKUP && fetch.req_cancel) ||
            (state == IC_FILL_RESP)
        )
    );
    assign fetch.req_ready = can_accept;

    // Response outputs (100% registered FFs when PIPE_RESP=1)
    always_comb begin
        if (PIPE_RESP) begin
            fetch.resp_valid = resp_valid_r;
            fetch.resp_fault = resp_fault_r;
            fetch.resp_data  = resp_data_r;
        end
        else begin
            fetch.resp_valid = 1'b0;
            fetch.resp_fault = 1'b0;
            fetch.resp_data  = 128'd0;
            if (state == IC_LOOKUP && lookup_hit && !fetch.req_cancel) begin
                fetch.resp_valid = 1'b1;
                fetch.resp_fault = 1'b0;
                fetch.resp_data  = hit_w1 ? {rd_w1_hi, rd_w1_lo} : {rd_w0_hi, rd_w0_lo};
            end
            else if (state == IC_FILL_RESP && !fetch.req_cancel && !fill_cancelled) begin
                fetch.resp_valid = 1'b1;
                fetch.resp_fault = fill_fault;
                fetch.resp_data  = fill_buf;
            end
        end
    end

    // BRAM write controls (init clear, miss victim invalidate, refill beat install)
    logic                   fill_beat_ok;
    logic [HALF_IDX-1:0]    wr_half_idx;
    logic                   wr_en_w0_lo, wr_en_w0_hi;
    logic                   wr_en_w1_lo, wr_en_w1_hi;

    logic                   wr_tag_w0, wr_tag_w1;
    logic [INDEX_W-1:0]     wr_tag_addr;
    logic [TAG_ENTRY_W-1:0] wr_tag_val;

    assign fill_beat_ok = (state == IC_FILL) && bus_req_r && !cache_bus.instruction_wait && !cache_bus.instruction_error;
    assign wr_half_idx  = {fill_set, fill_beat[1]};
    assign wr_en_w0_lo  = fill_beat_ok && (fill_way == 1'b0) && (fill_beat[0] == 1'b0);
    assign wr_en_w0_hi  = fill_beat_ok && (fill_way == 1'b0) && (fill_beat[0] == 1'b1);
    assign wr_en_w1_lo  = fill_beat_ok && (fill_way == 1'b1) && (fill_beat[0] == 1'b0);
    assign wr_en_w1_hi  = fill_beat_ok && (fill_way == 1'b1) && (fill_beat[0] == 1'b1);

    always_comb begin
        wr_tag_w0   = 1'b0;
        wr_tag_w1   = 1'b0;
        wr_tag_addr = fill_set;
        wr_tag_val  = '0;

        if (state == IC_INIT) begin
            wr_tag_w0   = 1'b1;
            wr_tag_w1   = 1'b1;
            wr_tag_addr = init_ptr;
            wr_tag_val  = '0;
        end
        else if (state == IC_FILL && fill_inv_victim_r) begin
            // Invalidate victim way on cycle 1 of IC_FILL from registered fill_way/fill_set
            // (severs tag_w0/w1 -> lookup_hit -> tag_w0/w1 write path in IC_LOOKUP!)
            wr_tag_w0   = (fill_way == 1'b0);
            wr_tag_w1   = (fill_way == 1'b1);
            wr_tag_addr = fill_set;
            wr_tag_val  = '0;
        end
        else if (fill_beat_ok && !fetch.invalidate &&
                 (fill_beat == BEAT_IDX_W'(BEATS - 1))) begin
            wr_tag_w0   = (fill_way == 1'b0);
            wr_tag_w1   = (fill_way == 1'b1);
            wr_tag_addr = fill_set;
            wr_tag_val  = {1'b1, fill_tag};
        end
    end

    // BRAM read port indexing
    logic                do_read;
    logic [INDEX_W-1:0]  rd_set_idx;
    logic [HALF_IDX-1:0] rd_half_idx;

    assign do_read     = can_accept && fetch.req_valid;
    assign rd_set_idx  = fetch.req_addr[OFFSET_W +: INDEX_W];
    assign rd_half_idx = {rd_set_idx, fetch.req_addr[4]};

    // Synchronous BRAM arrays (dedicated SDP process per array for clean Vivado RAMB inference)
    always_ff @(posedge clk) begin
        if (wr_en_w0_lo) data_w0_lo[wr_half_idx] <= cache_bus.instruction_data;
    end
    always_ff @(posedge clk) begin
        if (do_read) rd_w0_lo <= data_w0_lo[rd_half_idx];
    end

    always_ff @(posedge clk) begin
        if (wr_en_w0_hi) data_w0_hi[wr_half_idx] <= cache_bus.instruction_data;
    end
    always_ff @(posedge clk) begin
        if (do_read) rd_w0_hi <= data_w0_hi[rd_half_idx];
    end

    always_ff @(posedge clk) begin
        if (wr_en_w1_lo) data_w1_lo[wr_half_idx] <= cache_bus.instruction_data;
    end
    always_ff @(posedge clk) begin
        if (do_read) rd_w1_lo <= data_w1_lo[rd_half_idx];
    end

    always_ff @(posedge clk) begin
        if (wr_en_w1_hi) data_w1_hi[wr_half_idx] <= cache_bus.instruction_data;
    end
    always_ff @(posedge clk) begin
        if (do_read) rd_w1_hi <= data_w1_hi[rd_half_idx];
    end

    always_ff @(posedge clk) begin
        if (wr_tag_w0) tag_w0[wr_tag_addr] <= wr_tag_val;
    end
    always_ff @(posedge clk) begin
        if (do_read) rd_tag0 <= tag_w0[rd_set_idx];
    end

    always_ff @(posedge clk) begin
        if (wr_tag_w1) tag_w1[wr_tag_addr] <= wr_tag_val;
    end
    always_ff @(posedge clk) begin
        if (do_read) rd_tag1 <= tag_w1[rd_set_idx];
    end

    // LUTRAM PLRU update
    always_comb begin
        plru_we  = 1'b0;
        plru_set = '0;
        plru_val = 1'b0;

        if (state == IC_LOOKUP && !fetch.invalidate && !fetch.req_cancel && lookup_hit) begin
            plru_we  = 1'b1;
            plru_set = s1_set;
            plru_val = hit_w0 ? 1'b1 : 1'b0;
        end
        else if (fill_beat_ok && !fetch.invalidate &&
                 (fill_beat == BEAT_IDX_W'(BEATS - 1))) begin
            plru_we  = 1'b1;
            plru_set = fill_set;
            plru_val = (fill_way == 1'b0) ? 1'b1 : 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (PIPE_RESP ? plru_we_r : plru_we) begin
            plru[PIPE_RESP ? plru_set_r : plru_set] <= PIPE_RESP ? plru_val_r : plru_val;
        end
    end

    // Main FSM
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state          <= IC_INIT;
            init_ptr       <= '0;
            init_is_inv    <= 1'b0;
            inv_done_r     <= 1'b0;
            s1_valid       <= 1'b0;
            s1_addr        <= 32'd0;
            s1_set         <= '0;
            s1_tag         <= '0;
            s1_half        <= 1'b0;
            fill_set       <= '0;
            fill_tag       <= '0;
            fill_half      <= 1'b0;
            fill_way       <= 1'b0;
            fill_beat         <= '0;
            fill_inv_victim_r <= 1'b0;
            fill_cancelled    <= 1'b0;
            fill_fault     <= 1'b0;
            fill_buf       <= 128'd0;
            resp_valid_r   <= 1'b0;
            resp_fault_r   <= 1'b0;
            resp_data_r    <= 128'd0;
            plru_we_r      <= 1'b0;
            plru_set_r     <= '0;
            plru_val_r     <= 1'b0;
            bus_req_r      <= 1'b0;
            bus_addr_r     <= 32'd0;
        end
        else begin
            resp_valid_r <= 1'b0;
            resp_fault_r <= 1'b0;
            plru_we_r    <= 1'b0;
            if (!fetch.invalidate) begin
                inv_done_r <= 1'b0;
            end

            case (state)
                IC_INIT: begin
                    if (init_ptr == INDEX_W'(SETS - 1)) begin
                        if (init_is_inv) begin
                            inv_done_r <= 1'b1;
                        end
                        init_is_inv <= 1'b0;
                        state       <= IC_IDLE;
                    end
                    else begin
                        init_ptr <= init_ptr + 1'b1;
                    end
                end

                IC_IDLE: begin
                    s1_valid <= 1'b0;
                    if (fetch.invalidate && !inv_done_r) begin
                        init_ptr    <= '0;
                        init_is_inv <= 1'b1;
                        state       <= IC_INIT;
                    end
                    else if (!fetch.invalidate && fetch.req_valid) begin
                        s1_valid <= 1'b1;
                        s1_addr  <= fetch.req_addr;
                        s1_set   <= rd_set_idx;
                        s1_tag   <= fetch.req_addr[31 -: TAG_W];
                        s1_half  <= fetch.req_addr[4];
                        state    <= IC_LOOKUP;
                    end
                end

                IC_LOOKUP: begin
                    // Load bus_addr_r, resp_data_r, and plru_set_r unconditionally (removes lookup_hit from CEs!)
                    bus_addr_r  <= {s1_addr[31:OFFSET_W], {OFFSET_W{1'b0}}};
                    resp_data_r <= hit_w1 ? {rd_w1_hi, rd_w1_lo} : {rd_w0_hi, rd_w0_lo};
                    plru_set_r  <= s1_set;
                    plru_val_r  <= hit_w0;
                    if (fetch.invalidate && !inv_done_r) begin
                        s1_valid    <= 1'b0;
                        init_ptr    <= '0;
                        init_is_inv <= 1'b1;
                        state       <= IC_INIT;
                    end
                    else if (fetch.req_cancel || lookup_hit) begin
                        if (PIPE_RESP) begin
                            if (lookup_hit && !fetch.req_cancel) begin
                                resp_valid_r <= 1'b1;
                                resp_fault_r <= 1'b0;
                                plru_we_r    <= 1'b1;
                            end
                            s1_valid <= 1'b0;
                            state    <= IC_IDLE;
                        end
                        else if (!fetch.invalidate && fetch.req_valid) begin
                            s1_valid <= 1'b1;
                            s1_addr  <= fetch.req_addr;
                            s1_set   <= rd_set_idx;
                            s1_tag   <= fetch.req_addr[31 -: TAG_W];
                            s1_half  <= fetch.req_addr[4];
                            state    <= IC_LOOKUP;
                        end
                        else begin
                            s1_valid <= 1'b0;
                            state    <= IC_IDLE;
                        end
                    end
                    else begin
                        // Miss: start 4-beat refill on cache_bus
                        s1_valid       <= 1'b0;
                        fill_set       <= s1_set;
                        fill_tag       <= s1_tag;
                        fill_half      <= s1_half;
                        fill_way       <= victim_way;
                        fill_beat         <= '0;
                        fill_inv_victim_r <= 1'b1;
                        fill_cancelled    <= 1'b0;
                        fill_fault     <= 1'b0;
                        bus_req_r      <= 1'b1;
                        state          <= IC_FILL;
                    end
                end

                IC_FILL: begin
                    fill_inv_victim_r <= 1'b0;
                    if (fetch.req_cancel) begin
                        fill_cancelled <= 1'b1;
                    end
                    if (bus_req_r && !cache_bus.instruction_wait) begin
                        if (cache_bus.instruction_error) begin
                            bus_req_r  <= 1'b0;
                            fill_fault <= 1'b1;
                            if (fetch.invalidate && !inv_done_r) begin
                                init_ptr    <= '0;
                                init_is_inv <= 1'b1;
                                state       <= IC_INIT;
                            end
                            else if (fill_cancelled || fetch.req_cancel) begin
                                state <= IC_IDLE;
                            end
                            else begin
                                state <= IC_FILL_RESP;
                            end
                        end
                        else begin
                            // Capture requested 128-bit half-line
                            if (fill_beat[1] == fill_half) begin
                                if (fill_beat[0] == 1'b0) begin
                                    fill_buf[63:0] <= cache_bus.instruction_data;
                                end
                                else begin
                                    fill_buf[127:64] <= cache_bus.instruction_data;
                                end
                            end

                            if (fetch.invalidate && !inv_done_r) begin
                                // Abort refill after completing this beat and clear all tags
                                bus_req_r   <= 1'b0;
                                init_ptr    <= '0;
                                init_is_inv <= 1'b1;
                                state       <= IC_INIT;
                            end
                            else if (fill_cancelled) begin
                                // Registered fill_cancelled severs core m1_br_target -> fill_beat/CE!
                                bus_req_r <= 1'b0;
                                state     <= IC_IDLE;
                            end
                            else if (fill_beat == BEAT_IDX_W'(BEATS - 1)) begin
                                bus_req_r  <= 1'b0;
                                plru_we_r  <= 1'b1;
                                plru_set_r <= fill_set;
                                plru_val_r <= (fill_way == 1'b0);
                                state      <= IC_FILL_RESP;
                            end
                            else begin
                                fill_beat  <= fill_beat + 1'b1;
                                bus_addr_r <= bus_addr_r + 32'd8;
                            end
                        end
                    end
                end

                IC_FILL_RESP: begin
                    if (fetch.invalidate && !inv_done_r) begin
                        s1_valid    <= 1'b0;
                        init_ptr    <= '0;
                        init_is_inv <= 1'b1;
                        state       <= IC_INIT;
                    end
                    else if (PIPE_RESP) begin
                        resp_valid_r <= !fetch.req_cancel && !fill_cancelled;
                        resp_fault_r <= fill_fault;
                        resp_data_r  <= fill_buf;
                        s1_valid     <= 1'b0;
                        state        <= IC_IDLE;
                    end
                    else if (!fetch.invalidate && fetch.req_valid) begin
                        s1_valid <= 1'b1;
                        s1_addr  <= fetch.req_addr;
                        s1_set   <= rd_set_idx;
                        s1_tag   <= fetch.req_addr[31 -: TAG_W];
                        s1_half  <= fetch.req_addr[4];
                        state    <= IC_LOOKUP;
                    end
                    else begin
                        s1_valid <= 1'b0;
                        state    <= IC_IDLE;
                    end
                end

                default: begin
                    state <= IC_IDLE;
                end
            endcase
        end
    end
endmodule
