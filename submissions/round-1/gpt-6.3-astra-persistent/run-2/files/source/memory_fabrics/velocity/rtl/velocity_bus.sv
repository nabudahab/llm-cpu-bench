`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// Write-update fabric for NUM_TILES replicas on clk. cache_fabric_if.vh
// carries posted RAM stores, line installs, fetches and uncached IO.
// Every replica takes the selected bytes on the update edge specified
// by coherent_bus_if.vh. A lock serializes the whole fabric. A publish
// request waits for all writes to physical RAM via memory_port_if.vh.
// Asynchronous low n_rst drops transactions and invalidates all copies.
module velocity_bus #(
    parameter int NUM_TILES = 4
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.fabric cache_bus[NUM_TILES],
    coherent_bus_if.bus coherent[NUM_TILES],
    memory_port_if.requester ramif
);
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import memory_map_pkg::*;
    typedef logic [NUM_TILES-1:0] mask_t;
    typedef struct packed {
        memory_operation_t op;
        logic [31:0] address;
        beat_t value;
        byte_mask_t lanes;
        logic lock;
        logic publish;
    } request_t;

    // SELECT accepts one store per edge until the write queue fills.
    // DRAIN waits for older writes before accessing memory in EXTERNAL
    // or granting a lock. REPLY completes a blocking request. During
    // LOCKED, only the owner can send a store.
    typedef enum logic [2:0] {
        SELECT, DRAIN, EXTERNAL, REPLY, LOCKED
    } state_t;
    state_t state;
    mask_t request;
    mask_t eligible;
    mask_t rotation;
    mask_t grant;
    mask_t owner;
    mask_t prefer_fetch;
    mask_t locks;
    mask_t stores;
    request_t offered[NUM_TILES];
    request_t selected;
    request_t command;
    logic full;
    logic stream;
    logic installed_ram;
    logic returning_error;
    beat_t returned;

    assign eligible = |(rotation & request) ? rotation & request : request;
    assign stream = |(stores & grant);

    always_comb begin
        grant = '0;
        if (state == SELECT && !full) begin
            grant = eligible & (~eligible + 1'b1);
        end
        else if (state == LOCKED && !full) begin
            grant = owner & locks & stores;
        end
        selected = '0;
        for (int i = 0; i < NUM_TILES; i++) begin
            if (grant[i]) begin
                selected |= offered[i];
            end
        end
    end

    // Broadcast latency stays fixed even when a slow memory holds a
    // store at the head. The second slot absorbs a simultaneous grant.
    // Reads and barriers wait for both the physical copies and multicast.
    typedef struct packed {
        logic [31:0] address;
        beat_t data;
        byte_mask_t mask;
    } store_t;
    store_t accepted;
    store_t broadcast;
    logic accepted_valid;
    logic broadcast_valid;
    logic installing;
    logic install;
    logic idle;
    store_t incoming;
    store_t head;
    store_t tail;
    logic queued;
    logic pop;

    assign incoming = {selected.address, selected.value, selected.lanes};
    assign pop = queued && ramif.complete;
    assign install = state == EXTERNAL && installed_ram && ramif.complete && !ramif.error;
    assign idle = !accepted_valid && !broadcast_valid && !queued;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            queued <= 1'b0;
            full <= 1'b0;
            accepted_valid <= 1'b0;
            broadcast_valid <= 1'b0;
        end
        else begin
            if (pop) begin
                queued <= full || stream;
                full <= 1'b0;
            end
            else if (stream) begin
                queued <= 1'b1;
                full <= queued;
            end
            accepted_valid <= stream;
            broadcast_valid <= accepted_valid || install;
        end
    end
    always_ff @(posedge clk) begin
        if (!queued || pop) begin
            head <= full ? tail : incoming;
        end
        if (!full) begin
            tail <= incoming;
        end
        accepted <= incoming;
        broadcast.address <= install ? command.address : accepted.address;
        broadcast.data <= install ? ramif.read_data : accepted.data;
        broadcast.mask <= install ? '1 : accepted.mask;
        installing <= install;
    end

    for (genvar i = 0; i < NUM_TILES; i++) begin : ports
        logic choose_fetch;
        logic wants_data;
        logic reply;
        logic fetch_reply;

        assign locks[i] = coherent[i].lock;
        assign wants_data = cache_bus[i].data_read || cache_bus[i].data_write;
        assign request[i] = cache_bus[i].instruction_read || wants_data ||
            coherent[i].publish || locks[i];
        // During a lock the holder may still send its one RAM write.
        assign choose_fetch = cache_bus[i].instruction_read && !coherent[i].publish &&
            !locks[i] && (!wants_data || prefer_fetch[i]);
        assign stores[i] = !choose_fetch && cache_bus[i].data_write &&
            is_reservable(cache_bus[i].data_address);
        assign offered[i].address = choose_fetch ? cache_bus[i].instruction_address : cache_bus[i].data_address;
        assign offered[i].value = cache_bus[i].data_write_data;
        assign offered[i].lanes = choose_fetch ? '1 : cache_bus[i].data_mask;
        assign offered[i].lock = locks[i];
        assign offered[i].publish = coherent[i].publish;
        always_comb begin
            offered[i].op = MEMORY_READ;
            if (choose_fetch) begin
                offered[i].op = MEMORY_FETCH;
            end
            else if (cache_bus[i].data_write) begin
                offered[i].op = MEMORY_WRITE;
            end
        end

        assign reply = state == REPLY && owner[i] && !command.publish;
        assign fetch_reply = reply && command.op == MEMORY_FETCH;
        assign cache_bus[i].instruction_wait = !fetch_reply;
        assign cache_bus[i].instruction_error = fetch_reply && returning_error;
        assign cache_bus[i].instruction_data = returned;
        assign cache_bus[i].data_wait = !(grant[i] && stores[i]) &&
            !(reply && command.op != MEMORY_FETCH);
        assign cache_bus[i].data_error = reply && returning_error;
        assign cache_bus[i].data_read_data = returned;

        assign coherent[i].update = {broadcast_valid, installing, broadcast};
        assign coherent[i].publish_wait = !(state == REPLY && owner[i] && command.publish);
        assign coherent[i].lock_wait = !(state == LOCKED && owner[i]);
        assign coherent[i].shared = 1'b1;
        assign coherent[i].upgrade_wait = 1'b1;
        assign coherent[i].snoop_command = SNOOP_NONE;
        assign coherent[i].snoop_address = '0;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                prefer_fetch[i] <= 1'b0;
            end
            else if (grant[i]) begin
                prefer_fetch[i] <= !choose_fetch;
            end
        end
    end

    // A blocking request can skip DRAIN when no older write remains.
    function automatic state_t next_state(input request_t selected_request);
        if (selected_request.lock) begin
            return LOCKED;
        end
        if (selected_request.publish) begin
            return REPLY;
        end
        return EXTERNAL;
    endfunction

    assign ramif.valid = queued || state == EXTERNAL;
    assign ramif.address = queued ? head.address : command.address;
    assign ramif.operation = queued ? MEMORY_WRITE : command.op;
    assign ramif.byte_enable = queued ? head.mask : command.lanes;
    assign ramif.write_data = queued ? head.data : command.value;

    always_ff @(posedge clk) begin
        if (state == SELECT) begin
            command <= selected;
            installed_ram <= is_reservable(selected.address);
        end
        if (state == EXTERNAL && ramif.complete) begin
            returning_error <= ramif.error;
            returned <= ramif.read_data;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= SELECT;
            owner <= '0;
            rotation <= '1;
        end
        else begin
            case (state)
                SELECT: begin
                    if (|grant) begin
                        owner <= grant;
                        rotation <= ~(grant | (grant - 1'b1));
                        if (!stream) begin
                            state <= idle ? next_state(selected) : DRAIN;
                        end
                    end
                end

                DRAIN: begin
                    if (idle) begin
                        state <= next_state(command);
                    end
                end

                EXTERNAL: begin
                    if (ramif.complete) begin
                        state <= REPLY;
                    end
                end

                REPLY: begin
                    state <= SELECT;
                end

                LOCKED: begin
                    if (!(|(owner & locks))) begin
                        state <= SELECT;
                    end
                end

                default: begin
                    state <= SELECT;
                end
            endcase
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (n_rst && pop) begin
            // Posted stores must target writable physical RAM.
            assert (!ramif.error);
        end
        if (n_rst) begin
            assert (!(full && stream));
            assert (!(queued && state == EXTERNAL));
        end
    end
`endif
endmodule
