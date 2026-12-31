`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "mmio_if.vh"
`include "memory_map_pkg.vh"
`include "atomic_snoop_uarch_pkg.vh"

// High-Fmax atomic snooping bus for NUM_TILES coherent participants and
// NUM_MASTERS bus masters. Keeps the exact MESI coherence, lock arbitration,
// fairness, and bus contracts of atomic_snoop_bus while breaking the two
// cross-chip timing bottlenecks:
//   1. Two-cycle IDLE -> ARB registered arbitration decouples per-tile address/
//      lock comparisons from global lock-yield & round-robin arbitration.
//   2. Per-tile replicated response data registers (response_data_dc_r and
//      response_data_ic_r) when REGISTERED_RESPONSE=1 eliminate the 0-level
//      cross-die broadcast net from fabric into each tile's BRAM DIADI pins.
module nova_snoop_bus #(
    parameter int NUM_TILES = 2,
    parameter int NUM_MASTERS = 0,
    localparam int MASTER_PORTS = NUM_MASTERS > 0 ? NUM_MASTERS : 1,
    parameter atomic_snoop_uarch_pkg::clean_line_source_t CLEAN_LINE_SOURCE =
        atomic_snoop_uarch_pkg::CLEAN_LINE_SOURCE,
    parameter bit REGISTERED_REQUEST = atomic_snoop_uarch_pkg::REGISTERED_REQUEST,
    parameter bit REGISTERED_RESPONSE = atomic_snoop_uarch_pkg::REGISTERED_RESPONSE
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
    import atomic_snoop_uarch_pkg::*;

    localparam int TILE_W = NUM_TILES > 1 ? $clog2(NUM_TILES) : 1;
    typedef logic [TILE_W-1:0] tile_t;

    localparam int REQUESTERS = NUM_TILES + NUM_MASTERS;
    localparam int REQUESTER_W = REQUESTERS > 1 ? $clog2(REQUESTERS) : 1;
    typedef logic [REQUESTER_W-1:0] requester_t;

    typedef enum logic [4:0] {
        IDLE,           // Sample per-requester requests, addresses and lock blocks.
        ARB,            // Arbitrate from local fabric FFs and launch winning phase.
        FETCH,          // One instruction beat from memory.
        UNCACHED,       // One masked data beat to or from memory.
        WRITEBACK_LOW,  // The owner's MODIFIED line returns to memory.
        WRITEBACK_HIGH,
        SNOOP,          // Every cache but the owner looks the owner's line up.
        READ_LOW,       // Memory supplies the line.
        READ_HIGH,
        FLUSH_LOW,      // A MODIFIED holder supplies the line; memory is written with it.
        FLUSH_HIGH,
        TRANSFER_LOW,   // A clean holder supplies the line; memory stays idle.
        TRANSFER_HIGH,
        DRAIN_LOW,      // A MODIFIED holder's line reaches memory ahead of a masked beat.
        DRAIN_HIGH,
        LOCK            // The owner's line lock takes effect.
    } state_t;

    state_t state;
    state_t next_state;
    requester_t owner;
    requester_t search_start;
    tile_t supplier;
    snoop_response_t strongest;
    logic all_answered;
    snoop_response_t peer_strongest;
    logic found;
    requester_t selected;
    state_t first_state;

    // Live per-requester interface wires (sampled in IDLE)
    bus_request_t requests[REQUESTERS];
    logic [31:0] addresses[REQUESTERS];
    beat_t write_beats[REQUESTERS];
    byte_mask_t masks[REQUESTERS];
    snoop_response_t responses[NUM_TILES];
    beat_t [LINE_BEATS-1:0] lines[NUM_TILES];
    logic [REQUESTERS-1:0] fetch_requests;
    logic [REQUESTERS-1:0] beat_writes;
    logic [31:0] fetch_addresses[REQUESTERS];
    logic [REQUESTERS-1:0] data_blocked;
    logic [NUM_TILES-1:0] lock_held;
    logic [NUM_TILES-1:0] locks;
    logic [31:LINE_OFFSET_W] lock_lines[NUM_TILES];
    logic [NUM_TILES-1:0] lock_pending;
    logic [NUM_TILES-1:0] lock_covered;
    logic [NUM_TILES-1:0] lock_waiting;
    logic [REQUESTERS-1:0] data_waiting;
    logic [REQUESTERS-1:0] waiting_data_pending;
    logic [31:LINE_OFFSET_W] waiting_data_lines[REQUESTERS];
    logic any_raw_req;

    // Registered arbitration snapshot (captured in IDLE, consumed in ARB from 0-level FFs!)
    bus_request_t req_r[REQUESTERS];
    logic [31:0] req_addr_r[REQUESTERS];
    beat_t req_wdata_r[REQUESTERS];
    byte_mask_t req_mask_r[REQUESTERS];
    logic [REQUESTERS-1:0] fetch_r;
    logic [REQUESTERS-1:0] beat_writes_r;
    logic [31:0] fetch_addr_r[REQUESTERS];
    logic [REQUESTERS-1:0] data_blocked_r;
    logic [REQUESTERS-1:0] waiting_data_pending_r;
    logic [NUM_TILES-1:0] lock_pending_r;
    logic [NUM_TILES-1:0] lock_covered_r;
    logic [NUM_TILES-1:0] lock_requested_live;
    logic [REQUESTERS-1:0] active_live;
    logic [REQUESTERS-1:0] lock_requested_r;
    logic [REQUESTERS-1:0] active_r;
    bus_request_t selected_request;

    bus_request_t owner_request;
    logic [31:0] lookup_address;
    logic [31:0] owner_address;
    logic [31:0] owner_line;
    logic snooped_beat;
    snoop_command_t lookup_command;
    logic target_done;
    logic target_error;
    logic data_complete;
    logic data_error;
    logic fetch_complete;
    logic write_failed;
    beat_t read_beat;
    line_beat_t beat_index;
    logic line_phase;
    logic last_beat;
    logic next_is_last;
    logic end_memory_transfer;
    state_t next_writeback;
    state_t next_read;
    state_t next_flush;
    state_t next_transfer;
    state_t next_drain;

    typedef struct packed {
        bus_request_t operation;
        logic read;
        logic write;
        logic instruction;
        logic [31:0] address;
        beat_t write_data;
        byte_mask_t mask;
        beat_t supplied_data;
    } beat_request_t;
    beat_request_t selected_beat;
    beat_request_t arbitration_beat;
    beat_request_t request_r;
    beat_request_t memory_beat;
    logic request_valid;
    logic phase_active;
    logic beat_available;
    logic beat_presented;
    logic arbitration_fetch;
    logic transfer_phase;
    logic supply_phase;
    logic memory_complete;
    logic pipe_read_phase;
    logic pipe_transfer_phase;
    line_beat_t issue_beat;
    logic issue_active;
    logic ram_read_beat;
    logic ram_write_beat;
    logic ram_pipe_v;
    logic ram_pipe_err;
    (* equivalent_register_removal = "no" *) (* dont_touch = "true" *) beat_t ram_pipe_data;
    logic source_done;
    logic source_error;
    beat_t source_data;
    logic response_valid;
    logic [REQUESTERS-1:0] data_done_r;
    logic [REQUESTERS-1:0] upgrade_done_r;
    logic [REQUESTERS-1:0] fetch_done_r;
    logic data_done_on_source;
    logic response_error;
    logic response_shared;
    beat_t response_data;
    // Per-tile replicated response data registers eliminate 0-level cross-die fanout into BRAMs
    (* equivalent_register_removal = "no" *) (* dont_touch = "true" *) beat_t response_data_dc_r[NUM_TILES];
    (* equivalent_register_removal = "no" *) (* dont_touch = "true" *) beat_t response_data_ic_r[NUM_TILES];
    beat_t target_data;

    assign phase_active = state != IDLE && state != ARB && state != SNOOP && state != LOCK;
    assign transfer_phase = state inside {TRANSFER_LOW, TRANSFER_HIGH};
    assign pipe_transfer_phase = REGISTERED_RESPONSE && transfer_phase;
    assign pipe_read_phase = REGISTERED_RESPONSE && (state inside {READ_LOW, READ_HIGH});
    assign supply_phase = state inside {FLUSH_LOW, FLUSH_HIGH, TRANSFER_LOW, TRANSFER_HIGH};
    assign memory_beat = REGISTERED_REQUEST ? request_r : selected_beat;
    assign beat_available = !REGISTERED_REQUEST || request_valid;

    assign beat_presented = owner_request != BUS_WRITEBACK || beat_writes[owner];
    assign ram_read_beat  = phase_active && beat_available && !transfer_phase && !pipe_read_phase && memory_beat.read;
    assign ram_write_beat = phase_active && beat_available && !transfer_phase && !pipe_read_phase && memory_beat.write;
    assign ramif.valid = n_rst && (pipe_read_phase ? issue_active :
        ((memory_beat.read || memory_beat.write) && beat_available && !response_valid && !ram_pipe_v));
    assign ramif.operation = pipe_read_phase ? MEMORY_READ :
        (memory_beat.instruction ? MEMORY_FETCH : (memory_beat.write ? MEMORY_WRITE : MEMORY_READ));
    assign ramif.address = pipe_read_phase ?
        {lookup_address[31:LINE_OFFSET_W], issue_beat, {$clog2(BEAT_BYTES){1'b0}}} : memory_beat.address;
    assign ramif.write_data = memory_beat.write_data;
    assign ramif.byte_enable = pipe_read_phase ? '1 : memory_beat.mask;
    assign memory_complete = ramif.valid && ramif.complete;

    // Reads and pipelined peer transfers stage through ram_pipe_data before broadcasting
    // to per-tile response registers. During pipelined READ/TRANSFER, source_done overlaps
    // with response_valid of the previous beat for 1-beat/cycle (TRANSFER) and 2-cyc/beat (READ)!
    assign source_done = n_rst && (
        ((pipe_read_phase || pipe_transfer_phase) ? ram_pipe_v :
         (!response_valid && (
             ram_pipe_v ||
             (phase_active && beat_available && (transfer_phase || (ram_write_beat && memory_complete))) ||
             (state == SNOOP && owner_request == BUS_UPGRADE && all_answered)
         )))
    );
    assign source_error = ram_pipe_v ? ram_pipe_err :
        (ram_write_beat && memory_complete && ramif.error);
    assign source_data = (supply_phase && !pipe_transfer_phase) ? memory_beat.supplied_data : ram_pipe_data;
    assign target_done = REGISTERED_RESPONSE ? response_valid : source_done;
    assign target_error = REGISTERED_RESPONSE ? response_error : source_error;
    assign target_data = REGISTERED_RESPONSE ? response_data : source_data;

    assign arbitration_fetch = first_state == FETCH;
    assign arbitration_beat = '{operation: selected_request,
        read: arbitration_fetch || selected_request inside {BUS_READ, BUS_READ_EXCLUSIVE, BUS_UNCACHED_READ},
        write: selected_request inside {BUS_WRITEBACK, BUS_UNCACHED_WRITE},
        instruction: arbitration_fetch,
        address: arbitration_fetch ? fetch_addr_r[selected] : req_addr_r[selected],
        write_data: arbitration_fetch ? '0 : req_wdata_r[selected],
        mask: arbitration_fetch ? '1 : req_mask_r[selected],
        supplied_data: '0};

    always_comb begin
        case (state)
            UNCACHED, WRITEBACK_LOW, WRITEBACK_HIGH, READ_LOW, READ_HIGH, FLUSH_HIGH, TRANSFER_LOW,
                TRANSFER_HIGH: begin
                data_done_on_source = 1'b1;
            end

            FLUSH_LOW: begin
                data_done_on_source = !source_error || beat_index != '0;
            end

            DRAIN_LOW, DRAIN_HIGH: begin
                data_done_on_source = source_error;
            end

            default: begin
                data_done_on_source = 1'b0;
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin : beat_registers
        if (!n_rst) begin
            request_r <= '0;
            request_valid <= 1'b0;
            issue_beat <= '0;
            issue_active <= 1'b0;
            ram_pipe_v <= 1'b0;
            ram_pipe_err <= 1'b0;
            ram_pipe_data <= '0;
            response_valid <= 1'b0;
            data_done_r <= '0;
            upgrade_done_r <= '0;
            fetch_done_r <= '0;
            response_error <= 1'b0;
            response_shared <= 1'b0;
            response_data <= '0;
            for (int t = 0; t < NUM_TILES; t++) begin
                response_data_dc_r[t] <= '0;
                response_data_ic_r[t] <= '0;
            end
        end
        else begin
            if (REGISTERED_REQUEST && state == ARB && found) begin
                request_r <= arbitration_beat;
                // Immediately arm request_valid for FETCH/UNCACHED/WRITEBACK (saves 1 cycle per txn!)
                request_valid <= (first_state == FETCH) || (first_state == UNCACHED) ||
                                 ((first_state == WRITEBACK_LOW) && beat_writes_r[selected]);
            end
            else if (REGISTERED_REQUEST && phase_active && !pipe_read_phase && !pipe_transfer_phase &&
                     !request_valid && beat_presented) begin
                request_r <= selected_beat;
                request_valid <= 1'b1;
            end
            if (phase_active && target_done) begin
                request_valid <= 1'b0;
            end

            // Pipelined READ / TRANSFER beat issuer & local ram_pipe_data staging
            if (REGISTERED_RESPONSE && (
                (state == SNOOP && owner_request != BUS_UPGRADE && all_answered && !snooped_beat && !dirty_found) ||
                (state == FLUSH_LOW && target_done && target_error && beat_index == '0)
            )) begin
                issue_beat <= '0;
                issue_active <= 1'b1;
                ram_pipe_v <= 1'b0;
            end
            else if (pipe_transfer_phase) begin
                ram_pipe_v <= issue_active;
                if (issue_active) begin
                    ram_pipe_err <= 1'b0;
                    ram_pipe_data <= lines[supplier][issue_beat];
                    if (issue_beat == line_beat_t'(LINE_BEATS - 1)) begin
                        issue_active <= 1'b0;
                    end
                    else begin
                        issue_beat <= issue_beat + 1'b1;
                    end
                end
            end
            else if (pipe_read_phase) begin
                ram_pipe_v <= memory_complete;
                if (memory_complete) begin
                    ram_pipe_err <= ramif.error;
                    ram_pipe_data <= ramif.read_data;
                    if (ramif.error || (issue_beat == line_beat_t'(LINE_BEATS - 1))) begin
                        issue_active <= 1'b0;
                    end
                    else begin
                        issue_beat <= issue_beat + 1'b1;
                    end
                end
            end
            else begin
                issue_active <= 1'b0;
                ram_pipe_v <= ram_read_beat && memory_complete && !response_valid && !ram_pipe_v;
                if (ram_read_beat && memory_complete && !response_valid && !ram_pipe_v) begin
                    ram_pipe_err <= ramif.error;
                    ram_pipe_data <= ramif.read_data;
                end
            end

            response_valid <= REGISTERED_RESPONSE && source_done;
            for (int requester = 0; requester < REQUESTERS; requester++) begin
                data_done_r[requester] <= REGISTERED_RESPONSE && source_done &&
                    owner == requester_t'(requester) && data_done_on_source;
                upgrade_done_r[requester] <= REGISTERED_RESPONSE && source_done &&
                    owner == requester_t'(requester) && state == SNOOP;
                fetch_done_r[requester] <= REGISTERED_RESPONSE && source_done &&
                    owner == requester_t'(requester) && state == FETCH;
            end
            // Load per-tile cross-die response registers unconditionally (zero CE fanout from ramif.complete!)
            if (REGISTERED_RESPONSE) begin
                for (int t = 0; t < NUM_TILES; t++) begin
                    response_data_dc_r[t] <= source_data;
                    response_data_ic_r[t] <= source_data;
                end
            end
            if (REGISTERED_RESPONSE && source_done) begin
                response_error <= source_error;
                response_data <= source_data;
                response_shared <= state == SNOOP ? peer_strongest > SNOOP_MISS : strongest > SNOOP_MISS;
            end
        end
    end

    initial begin
        assert (NUM_TILES > 0 && NUM_MASTERS >= 0)
        else begin
            $fatal(1, "nova_snoop_bus requires NUM_TILES > 0 and NUM_MASTERS >= 0");
        end
    end

    for (genvar tile = 0; tile < NUM_TILES; tile++) begin : ports
        wire owned = owner == requester_t'(tile);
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
                        if (cacheable) begin
                            requests[tile] = BUS_SNOOPED_WRITE;
                        end
                        else begin
                            requests[tile] = BUS_UNCACHED_WRITE;
                        end
                    end
                    else if (cache_bus[tile].data_read) begin
                        if (cacheable) begin
                            requests[tile] = BUS_SNOOPED_READ;
                        end
                        else begin
                            requests[tile] = BUS_UNCACHED_READ;
                        end
                    end
                    else begin
                        requests[tile] = BUS_IDLE;
                    end
                end
            endcase
        end
        assign addresses[tile] = cache_bus[tile].data_address;
        assign write_beats[tile] = cache_bus[tile].data_write_data;
        assign masks[tile] = cache_bus[tile].data_mask;
        assign responses[tile] = coherent[tile].snoop_response;
        assign lines[tile] = coherent[tile].snoop_line;
        assign fetch_requests[tile] = cache_bus[tile].instruction_read;
        assign beat_writes[tile] = cache_bus[tile].data_write;
        assign fetch_addresses[tile] = cache_bus[tile].instruction_address;
        assign locks[tile] = coherent[tile].lock;
        assign lock_lines[tile] = coherent[tile].lock_address[31:LINE_OFFSET_W];
        assign coherent[tile].lock_wait = !lock_held[tile];

        assign lock_pending[tile] = locks[tile] && !lock_held[tile];
        always_comb begin
            logic data_covered;
            lock_covered[tile] = 1'b0;
            data_covered = 1'b0;
            for (int holder = 0; holder < NUM_TILES; holder++) begin
                if (holder != tile && lock_held[holder]) begin
                    if (lock_lines[holder] == lock_lines[tile]) begin
                        lock_covered[tile] = 1'b1;
                    end

                    if (lock_lines[holder] == addresses[tile][31:LINE_OFFSET_W]) begin
                        data_covered = 1'b1;
                    end
                end
            end
            data_blocked[tile] = data_covered && requests[tile] != BUS_WRITEBACK;
        end

        // Pre-compute lock yield & active flags in Stage 1 (IDLE) so Stage 2 (ARB) arbitrates
        // directly from 0-level FFs (cuts lock_lines_r -> ARB -> state from 10 lv to 4 lv!)
        always_comb begin
            logic lock_yields;
            lock_yields = 1'b0;
            for (int waiter = 0; waiter < NUM_TILES; waiter++) begin
                if (waiter != tile && lock_waiting[waiter] && lock_pending[waiter] &&
                        lock_lines[waiter] == lock_lines[tile]) begin
                    lock_yields = 1'b1;
                end
            end
            for (int waiter = 0; waiter < REQUESTERS; waiter++) begin
                if (waiter != tile && waiting_data_pending[waiter] &&
                        waiting_data_lines[waiter] == lock_lines[tile]) begin
                    lock_yields = 1'b1;
                end
            end
            lock_requested_live[tile] = lock_pending[tile] && !lock_covered[tile] &&
                (lock_waiting[tile] || !lock_yields);
        end
        assign active_live[tile] = (requests[tile] != BUS_IDLE && !data_blocked[tile]) ||
            lock_requested_live[tile] || fetch_requests[tile];

        wire data_done = REGISTERED_RESPONSE ? data_done_r[tile] :
            owned && data_complete && owner_request != BUS_UPGRADE;
        wire fetch_done = REGISTERED_RESPONSE ? fetch_done_r[tile] : owned && fetch_complete;
        assign cache_bus[tile].data_wait = !data_done;
        assign coherent[tile].upgrade_wait = REGISTERED_RESPONSE ? !upgrade_done_r[tile] :
            !(owned && data_complete && owner_request == BUS_UPGRADE);
        assign cache_bus[tile].data_error = data_done && (REGISTERED_RESPONSE ? response_error : data_error);
        assign cache_bus[tile].data_read_data = REGISTERED_RESPONSE ? response_data_dc_r[tile] : read_beat;
        assign coherent[tile].shared = REGISTERED_RESPONSE ? response_shared : strongest > SNOOP_MISS;
        assign coherent[tile].snoop_address = lookup_address;

        always_comb begin
            coherent[tile].snoop_command = SNOOP_NONE;
            if (!owned) begin
                coherent[tile].snoop_command = lookup_command;
                if (write_failed && supplier == tile_t'(tile)) begin
                    coherent[tile].snoop_command = SNOOP_WRITE_FAILED;
                end
            end
        end

        assign cache_bus[tile].instruction_wait = !fetch_done;
        assign cache_bus[tile].instruction_error = fetch_done && target_error;
        assign cache_bus[tile].instruction_data = REGISTERED_RESPONSE ? response_data_ic_r[tile] : target_data;
    end

    for (genvar master = 0; master < MASTER_PORTS; master++) begin : master_ports
        if (master < NUM_MASTERS) begin : connected
            localparam int REQUESTER = NUM_TILES + master;
            wire owned = owner == requester_t'(REQUESTER);
            always_comb begin
                requests[REQUESTER] = BUS_IDLE;
                if (masters[master].valid) begin
                    if (memory_map_pkg::is_cacheable(masters[master].address)) begin
                        requests[REQUESTER] = masters[master].write ? BUS_SNOOPED_WRITE : BUS_SNOOPED_READ;
                    end
                    else begin
                        requests[REQUESTER] = masters[master].write ? BUS_UNCACHED_WRITE : BUS_UNCACHED_READ;
                    end
                end
            end
            assign addresses[REQUESTER] = masters[master].address;
            assign write_beats[REQUESTER] = masters[master].write_data;
            assign masks[REQUESTER] = masters[master].byte_enable;
            assign fetch_requests[REQUESTER] = 1'b0;
            assign beat_writes[REQUESTER] = 1'b0;
            assign fetch_addresses[REQUESTER] = '0;

            always_comb begin
                data_blocked[REQUESTER] = 1'b0;
                for (int holder = 0; holder < NUM_TILES; holder++) begin
                    if (lock_held[holder] && lock_lines[holder] == addresses[REQUESTER][31:LINE_OFFSET_W]) begin
                        data_blocked[REQUESTER] = 1'b1;
                    end
                end
            end
            assign active_live[REQUESTER] = requests[REQUESTER] != BUS_IDLE && !data_blocked[REQUESTER];

            wire data_done = REGISTERED_RESPONSE ? data_done_r[REQUESTER] : owned && data_complete;
            assign masters[master].ready = data_done;
            assign masters[master].error = data_done && (REGISTERED_RESPONSE ? response_error : data_error);
            assign masters[master].read_data = read_beat;
        end
        else begin : unused
            assign masters[master].ready = 1'b0;
            assign masters[master].error = 1'b0;
            assign masters[master].read_data = '0;
        end
    end

    for (genvar requester = 0; requester < REQUESTERS; requester++) begin : waiting_data
        assign waiting_data_pending[requester] = data_waiting[requester] &&
            requests[requester] != BUS_IDLE && requests[requester] != BUS_WRITEBACK &&
            waiting_data_lines[requester] == addresses[requester][31:LINE_OFFSET_W];
    end

    always_comb begin
        any_raw_req = (|fetch_requests) || (|lock_pending);
        for (int r = 0; r < REQUESTERS; r++) begin
            if (requests[r] != BUS_IDLE) begin
                any_raw_req = 1'b1;
            end
        end
    end

    assign owner_address = addresses[owner];
    assign owner_line = {owner_address[31:LINE_OFFSET_W], {LINE_OFFSET_W{1'b0}}};
    assign snooped_beat = owner_request inside {BUS_SNOOPED_READ, BUS_SNOOPED_WRITE};

    // Round-robin arbitration over registered active_r starting at search_start.
    always_comb begin
        found = 1'b0;
        selected = search_start;
        for (int offset = 0; offset < REQUESTERS; offset++) begin
            if (!found && active_r[(int'(search_start) + offset) % REQUESTERS]) begin
                found = 1'b1;
                selected = requester_t'((int'(search_start) + offset) % REQUESTERS);
            end
        end
    end

    assign selected_request = data_blocked_r[selected] ? BUS_IDLE : req_r[selected];

    always_comb begin
        case (selected_request)
            BUS_IDLE: begin
                first_state = lock_requested_r[selected] ? LOCK : FETCH;
            end

            BUS_WRITEBACK: begin
                first_state = WRITEBACK_LOW;
            end

            BUS_UNCACHED_READ, BUS_UNCACHED_WRITE: begin
                first_state = UNCACHED;
            end

            default: begin
                first_state = SNOOP;
            end
        endcase
    end

    logic dirty_found;
    logic clean_found;
    tile_t dirty_tile;
    tile_t clean_tile;

    always_comb begin
        all_answered = 1'b1;
        peer_strongest = SNOOP_MISS;
        dirty_found = 1'b0;
        clean_found = 1'b0;
        dirty_tile = '0;
        clean_tile = '0;
        for (int tile = NUM_TILES - 1; tile >= 0; tile--) begin
            if (requester_t'(tile) != owner) begin
                if (responses[tile] == SNOOP_PENDING) begin
                    all_answered = 1'b0;
                end

                if (responses[tile] > peer_strongest) begin
                    peer_strongest = responses[tile];
                end

                if (responses[tile] == SNOOP_DIRTY) begin
                    dirty_found = 1'b1;
                    dirty_tile = tile_t'(tile);
                end

                if (responses[tile] == SNOOP_CLEAN) begin
                    clean_found = 1'b1;
                    clean_tile = tile_t'(tile);
                end
            end
        end
    end

    assign line_phase = state inside {WRITEBACK_LOW, WRITEBACK_HIGH, READ_LOW, READ_HIGH,
        FLUSH_LOW, FLUSH_HIGH, TRANSFER_LOW, TRANSFER_HIGH, DRAIN_LOW, DRAIN_HIGH};
    assign last_beat = beat_index == line_beat_t'(LINE_BEATS - 1);
    assign next_is_last = beat_index + 1'b1 == line_beat_t'(LINE_BEATS - 1);

    assign end_memory_transfer = target_error || last_beat;
    assign next_writeback = next_is_last ? WRITEBACK_HIGH : WRITEBACK_LOW;
    assign next_read = next_is_last ? READ_HIGH : READ_LOW;
    assign next_flush = next_is_last ? FLUSH_HIGH : FLUSH_LOW;
    assign next_transfer = next_is_last ? TRANSFER_HIGH : TRANSFER_LOW;
    assign next_drain = next_is_last ? DRAIN_HIGH : DRAIN_LOW;

    always_comb begin
        next_state = state;
        selected_beat = '{operation: owner_request, read: 1'b0, write: 1'b0, instruction: 1'b0,
            address: owner_address, write_data: write_beats[owner], mask: '1,
            supplied_data: lines[supplier][beat_index]};
        lookup_command = SNOOP_NONE;
        data_complete = 1'b0;
        data_error = 1'b0;
        fetch_complete = 1'b0;
        write_failed = 1'b0;
        read_beat = target_data;

        case (state)
            IDLE: begin
                if (any_raw_req) begin
                    next_state = ARB;
                end
            end

            ARB: begin
                next_state = found ? first_state : IDLE;
            end

            FETCH: begin
                selected_beat.write_data = '0;
                selected_beat.read = 1'b1;
                selected_beat.instruction = 1'b1;
                selected_beat.address = fetch_addresses[owner];
                if (target_done) begin
                    fetch_complete = 1'b1;
                    next_state = IDLE;
                end
            end

            UNCACHED: begin
                selected_beat.read = owner_request inside {BUS_UNCACHED_READ, BUS_SNOOPED_READ};
                selected_beat.write = owner_request inside {BUS_UNCACHED_WRITE, BUS_SNOOPED_WRITE};
                selected_beat.mask = masks[owner];
                if (target_done) begin
                    data_complete = 1'b1;
                    data_error = target_error;
                    next_state = IDLE;
                end
            end

            WRITEBACK_LOW, WRITEBACK_HIGH: begin
                selected_beat.write = beat_presented;
                if (target_done) begin
                    data_complete = 1'b1;
                    data_error = target_error;
                    next_state = end_memory_transfer ? IDLE : next_writeback;
                end
            end

            SNOOP: begin
                lookup_command = owner_request inside {BUS_READ, BUS_SNOOPED_READ} ? SNOOP_READ : SNOOP_INVALIDATE;
                if (owner_request == BUS_UPGRADE) begin
                    if (target_done) begin
                        data_complete = 1'b1;
                        next_state = IDLE;
                    end
                end
                else if (all_answered) begin
                    if (snooped_beat) begin
                        next_state = dirty_found ? DRAIN_LOW : UNCACHED;
                    end
                    else if (dirty_found) begin
                        next_state = FLUSH_LOW;
                    end
                    else if (clean_found && CLEAN_LINE_SOURCE == FROM_PEER) begin
                        next_state = TRANSFER_LOW;
                    end
                    else begin
                        next_state = READ_LOW;
                    end
                end
            end

            READ_LOW, READ_HIGH: begin
                selected_beat.read = 1'b1;
                if (target_done) begin
                    data_complete = 1'b1;
                    data_error = target_error;
                    next_state = end_memory_transfer ? IDLE : next_read;
                end
            end

            FLUSH_LOW, FLUSH_HIGH: begin
                selected_beat.write = 1'b1;
                selected_beat.write_data = lines[supplier][beat_index];
                if (target_done) begin
                    write_failed = target_error;
                    if (target_error && beat_index == '0) begin
                        next_state = READ_LOW;
                    end
                    else begin
                        data_complete = 1'b1;
                        data_error = target_error;
                        next_state = end_memory_transfer ? IDLE : next_flush;
                    end
                end
            end

            TRANSFER_LOW, TRANSFER_HIGH: begin
                if (target_done) begin
                    data_complete = 1'b1;
                    next_state = last_beat ? IDLE : next_transfer;
                end
            end

            DRAIN_LOW, DRAIN_HIGH: begin
                selected_beat.write = 1'b1;
                selected_beat.address = owner_line | (32'(beat_index) << $clog2(BEAT_BYTES));
                selected_beat.write_data = lines[supplier][beat_index];
                if (target_done) begin
                    if (target_error) begin
                        write_failed = 1'b1;
                        data_complete = 1'b1;
                        data_error = 1'b1;
                        next_state = IDLE;
                    end
                    else begin
                        next_state = last_beat ? UNCACHED : next_drain;
                    end
                end
            end

            LOCK: begin
                next_state = IDLE;
            end

            default: begin
                next_state = IDLE;
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
            owner <= '0;
            owner_request <= BUS_IDLE;
            lookup_address <= '0;
            search_start <= '0;
            beat_index <= '0;
            supplier <= '0;
            strongest <= SNOOP_MISS;
            lock_held <= '0;
            lock_waiting <= '0;
            data_waiting <= '0;
            data_blocked_r <= '0;
            waiting_data_pending_r <= '0;
            fetch_r <= '0;
            beat_writes_r <= '0;
            lock_pending_r <= '0;
            lock_covered_r <= '0;
            lock_requested_r <= '0;
            active_r <= '0;
            for (int requester = 0; requester < REQUESTERS; requester++) begin
                waiting_data_lines[requester] <= '0;
                req_r[requester] <= BUS_IDLE;
                req_addr_r[requester] <= '0;
                req_wdata_r[requester] <= '0;
                req_mask_r[requester] <= '0;
                fetch_addr_r[requester] <= '0;
            end
        end
        else begin
            state <= next_state;
            if (line_phase && target_done) begin
                beat_index <= target_error || last_beat ? '0 : beat_index + 1'b1;
            end

            // Stage 1 (IDLE): capture per-requester snapshot into local fabric FFs
            if (state == IDLE) begin
                for (int requester = 0; requester < REQUESTERS; requester++) begin
                    req_r[requester] <= requests[requester];
                    req_addr_r[requester] <= addresses[requester];
                    req_wdata_r[requester] <= write_beats[requester];
                    req_mask_r[requester] <= masks[requester];
                    fetch_r[requester] <= fetch_requests[requester];
                    beat_writes_r[requester] <= beat_writes[requester];
                    fetch_addr_r[requester] <= fetch_addresses[requester];
                    data_blocked_r[requester] <= data_blocked[requester];
                    waiting_data_pending_r[requester] <= waiting_data_pending[requester];
                    active_r[requester] <= active_live[requester];
                    lock_requested_r[requester] <= (requester < NUM_TILES) ? lock_requested_live[requester] : 1'b0;
                end
                for (int tile = 0; tile < NUM_TILES; tile++) begin
                    lock_pending_r[tile] <= lock_pending[tile];
                    lock_covered_r[tile] <= lock_covered[tile];
                end
            end

            // Stage 2 (ARB): commit arbitration winner & update lock/data waiter flags from FFs
            if (state == ARB) begin
                if (found) begin
                    owner <= selected;
                    owner_request <= selected_request;
                    lookup_address <= req_addr_r[selected];
                end

                for (int tile = 0; tile < NUM_TILES; tile++) begin
                    lock_waiting[tile] <= lock_pending_r[tile] &&
                        (lock_covered_r[tile] || (lock_waiting[tile] &&
                            !(found && selected == requester_t'(tile) && first_state == LOCK)));
                end

                for (int requester = 0; requester < REQUESTERS; requester++) begin
                    if (data_blocked_r[requester] && req_r[requester] != BUS_IDLE) begin
                        data_waiting[requester] <= 1'b1;
                        waiting_data_lines[requester] <= req_addr_r[requester][31:LINE_OFFSET_W];
                    end
                    else begin
                        data_waiting[requester] <= waiting_data_pending_r[requester] &&
                            !(found && selected == requester_t'(requester) &&
                                !(first_state inside {FETCH, LOCK}));
                    end
                end
            end

            for (int tile = 0; tile < NUM_TILES; tile++) begin
                lock_held[tile] <= locks[tile] &&
                    (lock_held[tile] || (state == LOCK && owner == requester_t'(tile)));
            end

            if (state == SNOOP && all_answered) begin
                strongest <= peer_strongest;
                supplier <= dirty_found ? dirty_tile : clean_tile;
            end

            if (state == FLUSH_LOW && write_failed && beat_index == '0) begin
                strongest <= SNOOP_MISS;
            end

            if (state != IDLE && state != ARB && next_state == IDLE) begin
                search_start <= owner == requester_t'(REQUESTERS - 1) ? '0 : owner + 1'b1;
            end
        end
    end

`ifndef SYNTHESIS
    logic line_state;
    logic [NUM_TILES-1:0] dirty_holders;
    logic illegal_holders;
    assign line_state = state inside {WRITEBACK_LOW, WRITEBACK_HIGH, READ_LOW, READ_HIGH,
        FLUSH_LOW, FLUSH_HIGH, TRANSFER_LOW, TRANSFER_HIGH};

    for (genvar requester = 0; requester < REQUESTERS; requester++) begin : completion_checks
        wire owned = owner == requester_t'(requester);
        wire registered_match = data_done_r[requester] == (owned && data_complete && owner_request != BUS_UPGRADE) &&
            upgrade_done_r[requester] == (owned && data_complete && owner_request == BUS_UPGRADE) &&
            fetch_done_r[requester] == (owned && fetch_complete) &&
            (!data_done_r[requester] || data_error == response_error);
        always @(posedge clk) begin
            if (n_rst) begin
                assert (!REGISTERED_RESPONSE || registered_match)
                else begin
                    $fatal(1, "Requester %0d registered completion disagrees with the bus state", requester);
                end
            end
        end
    end

    for (genvar tile = 0; tile < NUM_TILES; tile++) begin : port_checks
        assign dirty_holders[tile] = requester_t'(tile) != owner && responses[tile] == SNOOP_DIRTY;
        always @(posedge clk) begin
            if (n_rst) begin
                assert (!(cache_bus[tile].data_read && cache_bus[tile].data_write) &&
                    (coherent[tile].request != COHERENT_UPGRADE ||
                        (!cache_bus[tile].data_read && !cache_bus[tile].data_write)))
                else begin
                    $fatal(1, "Tile %0d drives incompatible data/coherence enables", tile);
                end
            end
        end
    end

    assign illegal_holders = n_rst && state == SNOOP && all_answered &&
        (!$onehot0(dirty_holders) || (dirty_found && (clean_found || owner_request == BUS_UPGRADE)));

    always @(posedge clk) begin
        if (n_rst && state != IDLE && state != ARB && state != FETCH && state != LOCK) begin
            assert (requests[owner] != BUS_IDLE && requests[owner] == owner_request)
            else begin
                $fatal(1, "Requester %0d changes its request kind during its own transaction", owner);
            end
        end

        if (n_rst && line_state && beat_presented) begin
            assert (line_beat(owner_address) == beat_index &&
                owner_address[31:LINE_OFFSET_W] == lookup_address[31:LINE_OFFSET_W])
            else begin
                $fatal(1, "Tile %0d presents the wrong beat of its line", owner);
            end
        end

        if (n_rst && state == SNOOP && all_answered) begin
            assert (!illegal_holders)
            else begin
                $fatal(1, "A MODIFIED line at %08x has a second holder", owner_address);
            end
        end
    end
`endif
endmodule
