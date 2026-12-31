`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "mmio_if.vh"
`include "memory_map_pkg.vh"
`include "fast_snoop_uarch_pkg.vh"

// High-speed MESI snooping coherent bus for Nova tile arrays.
// Implements the full prism_coherent_bus_v1 + prism_cache_fabric_v1 + mmio_if
// master contract with:
//  - Speculative beat-0 RAM read overlapped with SNOOP for BUS_READ / BUS_READ_EXCLUSIVE,
//    hiding snoop latency on clean/unshared misses.
//  - Zero-bubble beat streaming (optional REGISTERED_RESPONSE for ultra-high Fmax).
//  - Fair round-robin arbitration with line-lock yielding to prevent starvation.
module fast_snoop_bus #(
    parameter int NUM_TILES = 2,
    parameter int NUM_MASTERS = 0,
    localparam int MASTER_PORTS = NUM_MASTERS > 0 ? NUM_MASTERS : 1,
    parameter fast_snoop_uarch_pkg::clean_line_source_t CLEAN_LINE_SOURCE =
        fast_snoop_uarch_pkg::CLEAN_LINE_SOURCE,
    parameter bit REGISTERED_REQUEST = fast_snoop_uarch_pkg::REGISTERED_REQUEST,
    parameter bit REGISTERED_RESPONSE = fast_snoop_uarch_pkg::REGISTERED_RESPONSE
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.fabric cache_bus[NUM_TILES],
    coherent_bus_if.bus coherent[NUM_TILES],
    mmio_if.device masters[MASTER_PORTS],
    memory_port_if.requester ramif
);
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import fast_snoop_uarch_pkg::*;

    localparam int TILE_W      = NUM_TILES > 1 ? $clog2(NUM_TILES) : 1;
    localparam int REQUESTERS  = NUM_TILES + NUM_MASTERS;
    localparam int REQUESTER_W = REQUESTERS > 1 ? $clog2(REQUESTERS) : 1;
    typedef logic [TILE_W-1:0]      tile_t;
    typedef logic [REQUESTER_W-1:0] requester_t;

    typedef enum logic [3:0] {
        BUS_IDLE,
        BUS_READ,
        BUS_READ_EXCLUSIVE,
        BUS_WRITEBACK,
        BUS_UPGRADE,
        BUS_SNOOPED_READ,
        BUS_SNOOPED_WRITE,
        BUS_UNCACHED_READ,
        BUS_UNCACHED_WRITE
    } bus_req_t;

    typedef enum logic [3:0] {
        ST_IDLE,
        ST_FETCH,
        ST_UNCACHED,
        ST_WB,
        ST_SNOOP,
        ST_READ,
        ST_FLUSH,
        ST_TRANSFER,
        ST_DRAIN,
        ST_LOCK
    } state_t;

    state_t     state;
    state_t     next_state;
    requester_t owner;
    requester_t search_start;
    tile_t      supplier;
    snoop_response_t strongest;
    line_beat_t beat_index;

    // Speculative beat-0 RAM prefetch during SNOOP.
    logic       spec_inflight;
    logic       spec_done;
    logic       spec_error;
    beat_t      spec_data;

    // Flattened per-requester interface views.
    bus_req_t        requests       [REQUESTERS];
    logic [31:0]     addresses      [REQUESTERS];
    beat_t           write_beats    [REQUESTERS];
    byte_mask_t      masks          [REQUESTERS];
    snoop_response_t responses      [NUM_TILES];
    beat_t [LINE_BEATS-1:0] lines   [NUM_TILES];
    logic [REQUESTERS-1:0] fetch_requests;
    logic [31:0]     fetch_addresses[REQUESTERS];
    logic [REQUESTERS-1:0] active;
    logic [REQUESTERS-1:0] data_blocked;
    logic [REQUESTERS-1:0] lock_requested;
    logic [NUM_TILES-1:0]  lock_held;
    logic [NUM_TILES-1:0]  locks;
    logic [31:LINE_OFFSET_W] lock_lines [NUM_TILES];
    logic [NUM_TILES-1:0]  lock_pending;
    logic [NUM_TILES-1:0]  lock_covered;
    logic [NUM_TILES-1:0]  lock_waiting;
    logic [REQUESTERS-1:0] data_waiting;
    logic [REQUESTERS-1:0] waiting_data_pending;
    logic [31:LINE_OFFSET_W] waiting_data_lines [REQUESTERS];

    bus_req_t   owner_request;
    logic [31:0] lookup_address;
    logic [31:0] owner_address;
    logic [31:0] owner_line;
    logic        snooped_beat;
    snoop_command_t lookup_command;

    logic       all_answered;
    snoop_response_t peer_strongest;
    logic       dirty_found;
    logic       clean_found;
    tile_t      dirty_tile;
    tile_t      clean_tile;

    logic       found;
    requester_t selected;
    bus_req_t   selected_request;
    state_t     first_state;

    logic       data_complete;
    logic       data_error;
    logic       fetch_complete;
    logic       write_failed;
    beat_t      read_beat;
    logic       last_beat;

    // Registered response support when REGISTERED_RESPONSE=1.
    logic                  resp_v_r;
    logic [REQUESTERS-1:0] resp_data_r;
    logic [REQUESTERS-1:0] resp_upgr_r;
    logic [REQUESTERS-1:0] resp_fetch_r;
    logic                  resp_err_r;
    logic                  resp_shared_r;
    beat_t                 resp_beat_r;

    for (genvar tile = 0; tile < NUM_TILES; tile++) begin : tile_ports
        wire owned     = (owner == requester_t'(tile));
        wire cacheable = memory_map_pkg::is_cacheable(cache_bus[tile].data_address);

        always_comb begin
            case (coherent[tile].request)
                COHERENT_READ: begin
                    requests[tile] = BUS_READ;
                end

                COHERENT_READ_EXCLUSIVE: begin
                    requests[tile] = BUS_READ_EXCLUSIVE;
                end

                COHERENT_WRITEBACK: begin
                    requests[tile] = BUS_WRITEBACK;
                end

                COHERENT_UPGRADE: begin
                    requests[tile] = BUS_UPGRADE;
                end

                default: begin
                    if (cache_bus[tile].data_write) begin
                        requests[tile] = cacheable ? BUS_SNOOPED_WRITE : BUS_UNCACHED_WRITE;
                    end
                    else if (cache_bus[tile].data_read) begin
                        requests[tile] = cacheable ? BUS_SNOOPED_READ : BUS_UNCACHED_READ;
                    end
                    else begin
                        requests[tile] = BUS_IDLE;
                    end
                end
            endcase
        end

        assign addresses[tile]       = cache_bus[tile].data_address;
        assign write_beats[tile]     = cache_bus[tile].data_write_data;
        assign masks[tile]           = cache_bus[tile].data_mask;
        assign responses[tile]       = coherent[tile].snoop_response;
        assign lines[tile]           = coherent[tile].snoop_line;
        assign fetch_requests[tile]  = cache_bus[tile].instruction_read;
        assign fetch_addresses[tile] = cache_bus[tile].instruction_address;
        assign locks[tile]           = coherent[tile].lock;
        assign lock_lines[tile]      = coherent[tile].lock_address[31:LINE_OFFSET_W];
        assign coherent[tile].lock_wait = !lock_held[tile];
        assign lock_pending[tile]    = locks[tile] && !lock_held[tile];

        always_comb begin
            logic data_cov;
            lock_covered[tile] = 1'b0;
            data_cov           = 1'b0;
            for (int h = 0; h < NUM_TILES; h++) begin
                if (h != tile && lock_held[h]) begin
                    if (lock_lines[h] == lock_lines[tile]) begin
                        lock_covered[tile] = 1'b1;
                    end
                    if (lock_lines[h] == addresses[tile][31:LINE_OFFSET_W]) begin
                        data_cov = 1'b1;
                    end
                end
            end
            data_blocked[tile] = data_cov && (requests[tile] != BUS_WRITEBACK);
        end

        always_comb begin
            logic yields;
            yields = 1'b0;
            for (int w = 0; w < NUM_TILES; w++) begin
                if (w != tile && lock_waiting[w] && lock_pending[w] &&
                    lock_lines[w] == lock_lines[tile]) begin
                    yields = 1'b1;
                end
            end
            for (int w = 0; w < REQUESTERS; w++) begin
                if (w != tile && waiting_data_pending[w] &&
                    waiting_data_lines[w] == lock_lines[tile]) begin
                    yields = 1'b1;
                end
            end
            lock_requested[tile] = lock_pending[tile] && !lock_covered[tile] &&
                                   (lock_waiting[tile] || !yields);
        end

        assign active[tile] = ((requests[tile] != BUS_IDLE) && !data_blocked[tile]) ||
                              lock_requested[tile] || fetch_requests[tile];

        wire data_done  = REGISTERED_RESPONSE ? resp_data_r[tile]  : (owned && data_complete && owner_request != BUS_UPGRADE);
        wire upgr_done  = REGISTERED_RESPONSE ? resp_upgr_r[tile]  : (owned && data_complete && owner_request == BUS_UPGRADE);
        wire fetch_done = REGISTERED_RESPONSE ? resp_fetch_r[tile] : (owned && fetch_complete);

        assign cache_bus[tile].data_wait         = !data_done;
        assign coherent[tile].upgrade_wait       = !upgr_done;
        assign cache_bus[tile].data_error        = data_done && (REGISTERED_RESPONSE ? resp_err_r : data_error);
        assign cache_bus[tile].data_read_data    = REGISTERED_RESPONSE ? resp_beat_r : read_beat;
        assign coherent[tile].shared             = REGISTERED_RESPONSE ? resp_shared_r : (strongest > SNOOP_MISS);
        assign coherent[tile].snoop_address      = lookup_address;
        assign cache_bus[tile].instruction_wait  = !fetch_done;
        assign cache_bus[tile].instruction_error = fetch_done && (REGISTERED_RESPONSE ? resp_err_r : data_error);
        assign cache_bus[tile].instruction_data  = REGISTERED_RESPONSE ? resp_beat_r : read_beat;

        always_comb begin
            coherent[tile].snoop_command = SNOOP_NONE;
            if (!owned) begin
                coherent[tile].snoop_command = lookup_command;
                if (write_failed && supplier == tile_t'(tile)) begin
                    coherent[tile].snoop_command = SNOOP_WRITE_FAILED;
                end
            end
        end
    end

    for (genvar m = 0; m < MASTER_PORTS; m++) begin : master_ports
        if (m < NUM_MASTERS) begin : connected
            localparam int REQ = NUM_TILES + m;
            wire owned = (owner == requester_t'(REQ));
            always_comb begin
                requests[REQ] = BUS_IDLE;
                if (masters[m].valid) begin
                    if (memory_map_pkg::is_cacheable(masters[m].address)) begin
                        requests[REQ] = masters[m].write ? BUS_SNOOPED_WRITE : BUS_SNOOPED_READ;
                    end
                    else begin
                        requests[REQ] = masters[m].write ? BUS_UNCACHED_WRITE : BUS_UNCACHED_READ;
                    end
                end
            end
            assign addresses[REQ]       = masters[m].address;
            assign write_beats[REQ]     = masters[m].write_data;
            assign masks[REQ]           = masters[m].byte_enable;
            assign fetch_requests[REQ]  = 1'b0;
            assign fetch_addresses[REQ] = 32'd0;
            assign lock_requested[REQ]  = 1'b0;

            always_comb begin
                data_blocked[REQ] = 1'b0;
                for (int h = 0; h < NUM_TILES; h++) begin
                    if (lock_held[h] && lock_lines[h] == addresses[REQ][31:LINE_OFFSET_W]) begin
                        data_blocked[REQ] = 1'b1;
                    end
                end
            end
            assign active[REQ] = (requests[REQ] != BUS_IDLE) && !data_blocked[REQ];

            wire data_done = REGISTERED_RESPONSE ? resp_data_r[REQ] : (owned && data_complete);
            assign masters[m].ready     = data_done;
            assign masters[m].error     = data_done && (REGISTERED_RESPONSE ? resp_err_r : data_error);
            assign masters[m].read_data = REGISTERED_RESPONSE ? resp_beat_r : read_beat;
        end
        else begin : unused
            assign masters[m].ready     = 1'b0;
            assign masters[m].error     = 1'b0;
            assign masters[m].read_data = 64'd0;
        end
    end

    for (genvar r = 0; r < REQUESTERS; r++) begin : waiting_check
        assign waiting_data_pending[r] = data_waiting[r] &&
            requests[r] != BUS_IDLE && requests[r] != BUS_WRITEBACK &&
            waiting_data_lines[r] == addresses[r][31:LINE_OFFSET_W];
    end

    assign owner_address = addresses[owner];
    assign owner_line    = {owner_address[31:LINE_OFFSET_W], {LINE_OFFSET_W{1'b0}}};
    assign snooped_beat  = (owner_request == BUS_SNOOPED_READ) || (owner_request == BUS_SNOOPED_WRITE);
    assign last_beat     = (beat_index == line_beat_t'(LINE_BEATS - 1));

    // Round-robin arbitration.
    always_comb begin
        found    = 1'b0;
        selected = search_start;
        for (int off = 0; off < REQUESTERS; off++) begin
            int idx;
            idx = (int'(search_start) + off) % REQUESTERS;
            if (!found && active[idx]) begin
                found    = 1'b1;
                selected = requester_t'(idx);
            end
        end
    end

    assign selected_request = data_blocked[selected] ? BUS_IDLE : requests[selected];

    always_comb begin
        case (selected_request)
            BUS_IDLE: begin
                first_state = lock_requested[selected] ? ST_LOCK : ST_FETCH;
            end

            BUS_WRITEBACK: begin
                first_state = ST_WB;
            end

            BUS_UNCACHED_READ, BUS_UNCACHED_WRITE: begin
                first_state = ST_UNCACHED;
            end

            default: begin
                first_state = ST_SNOOP;
            end
        endcase
    end

    // Peer snoop summary.
    always_comb begin
        all_answered   = 1'b1;
        peer_strongest = SNOOP_MISS;
        dirty_found    = 1'b0;
        clean_found    = 1'b0;
        dirty_tile     = '0;
        clean_tile     = '0;
        for (int t = NUM_TILES - 1; t >= 0; t--) begin
            if (requester_t'(t) != owner) begin
                if (responses[t] == SNOOP_PENDING) begin
                    all_answered = 1'b0;
                end
                if (responses[t] > peer_strongest) begin
                    peer_strongest = responses[t];
                end
                if (responses[t] == SNOOP_DIRTY) begin
                    dirty_found = 1'b1;
                    dirty_tile  = tile_t'(t);
                end
                if (responses[t] == SNOOP_CLEAN) begin
                    clean_found = 1'b1;
                    clean_tile  = tile_t'(t);
                end
            end
        end
    end

    // Speculative beat-0 RAM read enabled during SNOOP for cacheable line reads.
    logic do_spec_read;
    assign do_spec_read = (state == ST_SNOOP) &&
                          (owner_request == BUS_READ || owner_request == BUS_READ_EXCLUSIVE) &&
                          !spec_done && !resp_v_r;

    // Memory port driving (depends only on registered state, never ramif.complete!).
    logic        mem_valid;
    memory_operation_t mem_op;
    logic [31:0] mem_addr;
    beat_t       mem_wdata;
    byte_mask_t  mem_mask;
    logic        phase_done;

    always_comb begin
        mem_valid      = 1'b0;
        mem_op         = MEMORY_READ;
        mem_addr       = owner_address;
        mem_wdata      = write_beats[owner];
        mem_mask       = 8'hff;
        lookup_command = SNOOP_NONE;

        case (state)
            ST_FETCH: begin
                mem_valid = n_rst && !resp_v_r && fetch_requests[owner];
                mem_op    = MEMORY_FETCH;
                mem_addr  = fetch_addresses[owner];
                mem_mask  = 8'hff;
            end

            ST_UNCACHED: begin
                mem_valid = n_rst && !resp_v_r;
                mem_op    = (owner_request == BUS_UNCACHED_WRITE || owner_request == BUS_SNOOPED_WRITE)
                            ? MEMORY_WRITE : MEMORY_READ;
                mem_addr  = owner_address;
                mem_wdata = write_beats[owner];
                mem_mask  = masks[owner];
            end

            ST_WB: begin
                mem_valid = n_rst && !resp_v_r;
                mem_op    = MEMORY_WRITE;
                mem_addr  = owner_address;
                mem_wdata = write_beats[owner];
                mem_mask  = 8'hff;
            end

            ST_SNOOP: begin
                lookup_command = (owner_request == BUS_READ || owner_request == BUS_SNOOPED_READ)
                                 ? SNOOP_READ : SNOOP_INVALIDATE;
                if (do_spec_read) begin
                    mem_valid = n_rst;
                    mem_op    = MEMORY_READ;
                    mem_addr  = owner_line;
                    mem_mask  = 8'hff;
                end
            end

            ST_READ: begin
                if (!(beat_index == '0 && spec_done)) begin
                    mem_valid = n_rst && !resp_v_r;
                    mem_op    = MEMORY_READ;
                    mem_addr  = owner_address;
                    mem_mask  = 8'hff;
                end
            end

            ST_FLUSH: begin
                mem_valid = n_rst && !resp_v_r;
                mem_op    = MEMORY_WRITE;
                mem_addr  = owner_address;
                mem_wdata = lines[supplier][beat_index];
                mem_mask  = 8'hff;
            end

            ST_DRAIN: begin
                mem_valid = n_rst && !resp_v_r;
                mem_op    = MEMORY_WRITE;
                mem_addr  = owner_line | (32'(beat_index) << $clog2(BEAT_BYTES));
                mem_wdata = lines[supplier][beat_index];
                mem_mask  = 8'hff;
            end

            default: begin
            end
        endcase
    end

    assign ramif.valid       = mem_valid;
    assign ramif.operation   = mem_op;
    assign ramif.address     = mem_addr;
    assign ramif.write_data  = mem_wdata;
    assign ramif.byte_enable = mem_mask;

    // Next-state & completion logic (separate from ramif output driving).
    always_comb begin
        next_state     = state;
        data_complete  = 1'b0;
        data_error     = 1'b0;
        fetch_complete = 1'b0;
        write_failed   = 1'b0;
        read_beat      = ramif.read_data;
        phase_done     = 1'b0;

        case (state)
            ST_IDLE: begin
                if (found) begin
                    next_state = first_state;
                end
            end

            ST_FETCH: begin
                if (mem_valid && ramif.complete) begin
                    fetch_complete = 1'b1;
                    data_error     = ramif.error;
                    read_beat      = ramif.read_data;
                    phase_done     = 1'b1;
                    next_state     = ST_IDLE;
                end
                else if (!fetch_requests[owner]) begin
                    next_state = ST_IDLE;
                end
            end

            ST_UNCACHED: begin
                if (mem_valid && ramif.complete) begin
                    data_complete = 1'b1;
                    data_error    = ramif.error;
                    read_beat     = ramif.read_data;
                    phase_done    = 1'b1;
                    next_state    = ST_IDLE;
                end
            end

            ST_WB: begin
                if (mem_valid && ramif.complete) begin
                    data_complete = 1'b1;
                    data_error    = ramif.error;
                    phase_done    = 1'b1;
                    next_state    = (ramif.error || last_beat) ? ST_IDLE : ST_WB;
                end
            end

            ST_SNOOP: begin
                if (owner_request == BUS_UPGRADE) begin
                    if (all_answered && !resp_v_r) begin
                        data_complete = 1'b1;
                        phase_done    = 1'b1;
                        next_state    = ST_IDLE;
                    end
                end
                else if (all_answered) begin
                    if (snooped_beat) begin
                        next_state = dirty_found ? ST_DRAIN : ST_UNCACHED;
                    end
                    else if (dirty_found) begin
                        if (!spec_inflight || (do_spec_read && ramif.complete)) begin
                            next_state = ST_FLUSH;
                        end
                    end
                    else if (clean_found && CLEAN_LINE_SOURCE == FROM_PEER) begin
                        if (!spec_inflight || (do_spec_read && ramif.complete)) begin
                            next_state = ST_TRANSFER;
                        end
                    end
                    else begin
                        next_state = ST_READ;
                    end
                end
            end

            ST_READ: begin
                if (beat_index == '0 && spec_done && !resp_v_r) begin
                    data_complete = 1'b1;
                    data_error    = spec_error;
                    read_beat     = spec_data;
                    phase_done    = 1'b1;
                    next_state    = (spec_error || last_beat) ? ST_IDLE : ST_READ;
                end
                else if (mem_valid && ramif.complete) begin
                    data_complete = 1'b1;
                    data_error    = ramif.error;
                    read_beat     = ramif.read_data;
                    phase_done    = 1'b1;
                    next_state    = (ramif.error || last_beat) ? ST_IDLE : ST_READ;
                end
            end

            ST_FLUSH: begin
                read_beat = lines[supplier][beat_index];
                if (mem_valid && ramif.complete) begin
                    write_failed = ramif.error;
                    phase_done   = 1'b1;
                    if (ramif.error && beat_index == '0) begin
                        next_state = ST_READ;
                    end
                    else begin
                        data_complete = 1'b1;
                        data_error    = ramif.error;
                        next_state    = (ramif.error || last_beat) ? ST_IDLE : ST_FLUSH;
                    end
                end
            end

            ST_TRANSFER: begin
                if (!resp_v_r) begin
                    data_complete = 1'b1;
                    data_error    = 1'b0;
                    read_beat     = lines[supplier][beat_index];
                    phase_done    = 1'b1;
                    next_state    = last_beat ? ST_IDLE : ST_TRANSFER;
                end
            end

            ST_DRAIN: begin
                if (mem_valid && ramif.complete) begin
                    phase_done = 1'b1;
                    if (ramif.error) begin
                        write_failed  = 1'b1;
                        data_complete = 1'b1;
                        data_error    = 1'b1;
                        next_state    = ST_IDLE;
                    end
                    else begin
                        next_state = last_beat ? ST_UNCACHED : ST_DRAIN;
                    end
                end
            end

            ST_LOCK: begin
                next_state = ST_IDLE;
            end

            default: begin
                next_state = ST_IDLE;
            end
        endcase
    end

    logic line_phase;
    assign line_phase = state inside {ST_WB, ST_READ, ST_FLUSH, ST_TRANSFER, ST_DRAIN};

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state         <= ST_IDLE;
            owner         <= '0;
            owner_request <= BUS_IDLE;
            lookup_address <= 32'd0;
            search_start  <= '0;
            beat_index    <= '0;
            supplier      <= '0;
            strongest     <= SNOOP_MISS;
            lock_held     <= '0;
            lock_waiting  <= '0;
            data_waiting  <= '0;
            spec_inflight <= 1'b0;
            spec_done     <= 1'b0;
            spec_error    <= 1'b0;
            spec_data     <= 64'd0;
            resp_v_r      <= 1'b0;
            resp_data_r   <= '0;
            resp_upgr_r   <= '0;
            resp_fetch_r  <= '0;
            resp_err_r    <= 1'b0;
            resp_shared_r <= 1'b0;
            resp_beat_r   <= 64'd0;
            for (int r = 0; r < REQUESTERS; r++) begin
                waiting_data_lines[r] <= '0;
            end
        end
        else begin
            if (REGISTERED_RESPONSE) begin
                resp_v_r <= phase_done;
                for (int r = 0; r < REQUESTERS; r++) begin
                    resp_data_r[r]  <= phase_done && (owner == requester_t'(r)) && data_complete && (owner_request != BUS_UPGRADE);
                    resp_upgr_r[r]  <= phase_done && (owner == requester_t'(r)) && data_complete && (owner_request == BUS_UPGRADE);
                    resp_fetch_r[r] <= phase_done && (owner == requester_t'(r)) && fetch_complete;
                end
                if (phase_done) begin
                    resp_err_r    <= data_error;
                    resp_beat_r   <= read_beat;
                    resp_shared_r <= (state == ST_SNOOP) ? (peer_strongest > SNOOP_MISS) : (strongest > SNOOP_MISS);
                end
            end

            // Track speculative beat-0 read during ST_SNOOP.
            if (state == ST_IDLE) begin
                spec_inflight <= 1'b0;
                spec_done     <= 1'b0;
                spec_error    <= 1'b0;
            end
            else if (do_spec_read) begin
                if (ramif.complete) begin
                    spec_inflight <= 1'b0;
                    spec_done     <= 1'b1;
                    spec_error    <= ramif.error;
                    spec_data     <= ramif.read_data;
                end
                else begin
                    spec_inflight <= 1'b1;
                end
            end

            // Advance state (wait 1 extra cycle if REGISTERED_RESPONSE is holding response).
            if (!REGISTERED_RESPONSE || !resp_v_r) begin
                state <= next_state;
                if (line_phase && phase_done) begin
                    beat_index <= (data_error || last_beat || (state == ST_FLUSH && write_failed && beat_index == '0))
                                  ? '0 : (beat_index + 1'b1);
                end
                else if (state == ST_IDLE) begin
                    beat_index <= '0;
                end

                if (state == ST_IDLE && found) begin
                    owner          <= selected;
                    owner_request  <= selected_request;
                    lookup_address <= addresses[selected];
                end

                if (state == ST_SNOOP && all_answered) begin
                    strongest <= peer_strongest;
                    supplier  <= dirty_found ? dirty_tile : clean_tile;
                end

                if (state == ST_FLUSH && write_failed && beat_index == '0) begin
                    strongest <= SNOOP_MISS;
                    spec_done <= 1'b0;
                end

                if (state != ST_IDLE && next_state == ST_IDLE) begin
                    search_start <= requester_t'((int'(owner) + 1) % REQUESTERS);
                end
            end

            // Line lock tracking & fairness waiters.
            for (int t = 0; t < NUM_TILES; t++) begin
                lock_held[t] <= locks[t] && (lock_held[t] || (state == ST_LOCK && owner == requester_t'(t)));
                lock_waiting[t] <= lock_pending[t] &&
                    (lock_covered[t] || (lock_waiting[t] &&
                        !(state == ST_IDLE && found && selected == requester_t'(t) && first_state == ST_LOCK)));
            end

            for (int r = 0; r < REQUESTERS; r++) begin
                if (data_blocked[r] && requests[r] != BUS_IDLE) begin
                    data_waiting[r]       <= 1'b1;
                    waiting_data_lines[r] <= addresses[r][31:LINE_OFFSET_W];
                end
                else begin
                    data_waiting[r] <= waiting_data_pending[r] &&
                        !(state == ST_IDLE && found && selected == requester_t'(r) &&
                          !(first_state inside {ST_FETCH, ST_LOCK}));
                end
            end
        end
    end
endmodule
