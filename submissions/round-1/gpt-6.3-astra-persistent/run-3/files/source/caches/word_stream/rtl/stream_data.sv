`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// One in-order memory operation per rising clk edge. Hold request and
// payload through ready. Hold advance low while waiting. For each ordinary
// RAM load, present its probe_address and probe_lanes with advance one
// cycle before request. Sample error and the requested read_data bytes
// with ready. The caller checks alignment and atomic range.
// probe_data is the raw beat after the probe edge. To consume it without
// a request, check RAM range and order it after all older loads and writes.
// blocking_data gives the registered response separately for MMIO,
// ROM and atomic accesses. Use it only on successful completion.
// A fence waits for drained.
// Asynchronous n_rst discards requests and queued stores.
module stream_data (
    input logic clk,
    input logic n_rst,
    input logic advance,
    input riscv_pkg::word_t probe_address,
    input memory_bus_pkg::byte_mask_t probe_lanes,
    output memory_bus_pkg::beat_t probe_data,
    input logic request,
    input logic ram,
    input logic store,
    input logic atomic_access,
    input logic [4:0] atomic_op,
    input riscv_pkg::word_t address,
    input memory_bus_pkg::byte_mask_t lanes,
    input memory_bus_pkg::beat_t data,
    output logic ready,
    output logic error,
    output memory_bus_pkg::beat_t read_data,
    output memory_bus_pkg::beat_t blocking_data,
    output logic drained,
    cache_fabric_if fabric,
    coherent_bus_if.cache coherent
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import memory_map_pkg::*;

    // Every reader sees each broadcast at the same edge. A load can pass
    // stores to disjoint bytes. Retry held loads every edge.
    localparam int ADDRESS_BITS = $clog2(soc_config_pkg::RAM_BYTES);
    typedef logic [ADDRESS_BITS-1:3] tag_t;
    typedef struct packed {
        word_t address;
        byte_mask_t lanes;
        beat_t data;
    } store_t;
    // Occupancy grows from bit zero. Keep the oldest and newest beats
    // in fixed slots. Live slots in drain order are HEAD, FIRST, SECOND,
    // TAIL. Only TAIL can absorb the next store.
    localparam int HEAD = 0;
    localparam int TAIL = 1;
    localparam int FIRST = 2;
    localparam int SECOND = 3;
    store_t incoming;
    store_t queue[4];
    logic [3:0] occupied;
    logic [3:0] alias_hits;
    store_t combined;
    logic merge;
    logic accept_store;
    logic push;
    logic pop;
    logic broadcast;
    tag_t broadcast_tag;
    byte_mask_t broadcast_lanes;
    byte_mask_t requested;
    logic conflict;
    logic incoming_hit;
    logic write_hit;
    logic [3:0] queued_hits;
    tag_t probe_tag;
    logic fast;
    logic empty;
    // The address drives all the narrow RAM slices of this replica.
    (* max_fanout = 12 *) word_t ram_offset;

    // WAITING holds MMIO, ROM or an atomic across fabric arbitration.
    // ANSWER separates the fabric response from pipeline backpressure.
    typedef enum logic [1:0] {IDLE, WAITING, ANSWER} state_t;
    state_t state;
    logic launch;
    logic returned;
    beat_t response;
    logic failed;
    logic writing;
    logic locked;
    logic [4:0] operation;

    assign incoming.address = {address[31:3], 3'b0};
    assign incoming.lanes = lanes;
    assign incoming.data = data;
    assign fast = ram && !atomic_access;
    assign empty = !occupied[HEAD] && !broadcast;
    assign drained = empty && state == IDLE;
    assign launch = request && !fast && drained;
    assign returned = state == WAITING && !fabric.data_wait;
    assign conflict = incoming_hit || write_hit || (|queued_hits);
    assign ready = fast ? (store ? !occupied[SECOND] : !conflict) : state == ANSWER;
    assign error = state == ANSWER && failed;
    assign read_data = state == ANSWER ? response : fabric.load_pair;
    assign blocking_data = response;
    assign accept_store = request && fast && store && !occupied[SECOND];
    assign push = accept_store && !merge;
    assign pop = occupied[HEAD] && !fabric.data_wait;

    assign ram_offset = (advance ? probe_address : address) - RAM_BASE;
    assign fabric.load_offset = ram_offset;
    assign fabric.load_enable = 1'b1;
    assign probe_data = fabric.load_pair;
    assign fabric.posted = occupied[HEAD];
    assign fabric.data_write = occupied[HEAD] || (state == WAITING && writing);
    assign fabric.data_read = state == WAITING && !writing;
    assign fabric.atomic_access = state == WAITING && locked;
    assign fabric.atomic_op = operation;
    assign fabric.data_address = queue[HEAD].address;
    assign fabric.data_mask = queue[HEAD].lanes;
    assign fabric.data_write_data = queue[HEAD].data;

    assign coherent.request = coherence_pkg::COHERENT_NONE;
    assign coherent.snoop_line = '0;
    assign coherent.snoop_response = coherence_pkg::SNOOP_MISS;
    assign coherent.lock = 1'b0;
    assign coherent.lock_address = '0;

    // Check aliases on the probe edge. The incoming store can join
    // the queue on this edge, the departing head writes one edge
    // later, and a probe coincident with a write sees the old bytes.
    // Capture each match separately so queue motion cannot hide one.
    assign requested = advance ? probe_lanes : lanes;
    assign probe_tag = advance ? probe_address[ADDRESS_BITS-1:3] : address[ADDRESS_BITS-1:3];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            incoming_hit <= 1'b0;
            write_hit <= 1'b0;
            queued_hits <= '0;
        end
        else begin
            incoming_hit <= accept_store && probe_tag == address[ADDRESS_BITS-1:3] &&
                |(requested & lanes);
            write_hit <= broadcast && probe_tag == broadcast_tag && |(requested & broadcast_lanes);
            for (int i = 0; i < 4; i++) begin
                queued_hits[i] <= occupied[i] && probe_tag == queue[i].address[ADDRESS_BITS-1:3] &&
                    |(requested & queue[i].lanes);
            end
        end
    end

`ifndef SYNTHESIS
    // When the load requests data, a matching older store must
    // still be queued, in flight or on the preceding write edge.
    logic written;
    tag_t written_tag;
    tag_t read_tag;
    byte_mask_t written_lanes;
    byte_mask_t read_lanes;
    logic pending_write;
    always_comb begin
        pending_write = (broadcast && broadcast_tag == address[ADDRESS_BITS-1:3] && |(broadcast_lanes & lanes)) ||
            (written && written_tag == address[ADDRESS_BITS-1:3] && |(written_lanes & lanes));
        for (int i = 0; i < 4; i++) begin
            pending_write |= alias_hits[i] && |(queue[i].lanes & lanes);
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            written <= 1'b0;
            written_tag <= '0;
            written_lanes <= '0;
            read_lanes <= '0;
            read_tag <= '0;
        end
        else begin
            written <= broadcast;
            written_tag <= broadcast_tag;
            written_lanes <= broadcast_lanes;
            read_lanes <= requested;
            read_tag <= probe_tag;
            if (request && fast && !store) begin
                assert (read_tag == address[ADDRESS_BITS-1:3]);
                assert (read_lanes == lanes);
                assert (conflict == pending_write);
            end
        end
    end
`endif

    for (genvar i = 0; i < 4; i++) begin : compare_address
        assign alias_hits[i] = occupied[i] &&
            queue[i].address[ADDRESS_BITS-1:3] == address[ADDRESS_BITS-1:3];
    end

    // Combine only adjacent stores to disjoint lanes. The full queue
    // backpressures the input even if the tail could absorb the store.
    assign merge = accept_store && alias_hits[TAIL] && (queue[TAIL].lanes & lanes) == '0;
    always_comb begin
        combined = queue[TAIL];
        if (merge) begin
            combined.lanes = queue[TAIL].lanes | lanes;
            for (int lane = 0; lane < 8; lane++) begin
                if (lanes[lane]) begin
                    combined.data[lane*8 +: 8] = data[lane*8 +: 8];
                end
            end
        end
    end

    // A blocking request launches only into an empty queue. Share
    // HEAD with that request and hold it stable through WAITING.
    // A pop from two slots must take the merged tail on the same edge.
    always_ff @(posedge clk) begin
        if ((!occupied[HEAD] && state == IDLE) || pop) begin
            if (occupied[FIRST]) begin
                queue[HEAD] <= queue[FIRST];
            end
            else if (occupied[TAIL]) begin
                queue[HEAD] <= combined;
            end
            else begin
                queue[HEAD] <= incoming;
            end
        end
        if (accept_store) begin
            queue[TAIL] <= merge ? combined : incoming;
        end

        // On an append the prior tail becomes the last middle beat.
        // With a full queue only a pop can move either middle beat.
        if (!occupied[FIRST] || pop) begin
            queue[FIRST] <= occupied[SECOND] ? queue[SECOND] : queue[TAIL];
        end
        if (!occupied[SECOND]) begin
            queue[SECOND] <= queue[TAIL];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            broadcast <= 1'b0;
            occupied <= '0;
            state <= IDLE;
        end
        else begin
            broadcast <= pop;
            if (push && !pop) begin
                occupied <= {occupied[2:0], 1'b1};
            end
            else if (pop && !push) begin
                occupied <= {1'b0, occupied[3:1]};
            end
            case (state)
                IDLE: begin
                    if (launch) begin
                        state <= WAITING;
                    end
                end

                WAITING: begin
                    if (returned) begin
                        state <= ANSWER;
                    end
                end

                default: begin
                    state <= IDLE;
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        broadcast_tag <= queue[HEAD].address[ADDRESS_BITS-1:3];
        broadcast_lanes <= queue[HEAD].lanes;
        if (launch) begin
            writing <= store;
            locked <= atomic_access;
            operation <= atomic_op;
        end
        if (returned) begin
            response <= fabric.data_read_data;
            failed <= fabric.data_error;
        end
    end
endmodule
