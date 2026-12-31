`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "memory_map_pkg.vh"

// NUM_TILES synchronous harts share one write port. Each has a data and
// instruction probe into the same storage (cache_fabric_if.vh). The round-robin
// winner either posts one store per clk or holds the writer through
// reply. The reply edge can grant a different hart's next request.
// FP requests share an independent round-robin pipeline.
// Atomics sample the owner's data probe. Active-low asynchronous
// n_rst cancels requests and reservations. An accepted store still reaches RAM.
module broadcast_fabric #(
    parameter int NUM_TILES = 4
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if ports[NUM_TILES],
    coherent_bus_if.bus coherent[NUM_TILES],
    memory_port_if.parallel_host bus
);
    import memory_bus_pkg::*;
    import riscv_pkg::*;

    typedef logic [NUM_TILES-1:0] mask_t;
    typedef struct packed {
        logic fetch;
        logic write;
        logic posted;
        logic atomic_access;
        logic [4:0] op;
        word_t address;
        byte_mask_t lanes;
        beat_t data;
    } request_t;

    // PICK and REPLY arbitrate. PREPARE samples the probe or checks
    // the reservation after the preceding write. ACCESS waits for ROM
    // or MMIO. MODIFY stages the updated word. REPLY publishes the
    // atomic write on the edge returning the old word or SC status.
    typedef enum logic [2:0] {RESET, PICK, PREPARE, ACCESS, MODIFY, REPLY} state_t;
    state_t state;
    request_t [NUM_TILES-1:0] offers;
    mask_t pending;
    mask_t priority_mask; // requesters with IDs above the previous winner
    mask_t preferred;
    mask_t eligible;
    mask_t grant;
    mask_t owner;
    request_t selected;
    request_t held;
    beat_t probed;
    beat_t sampled;
    logic store_conditional;
    logic error;
    beat_t result;
    word_t old_word;
    word_t operand;
    word_t modified;
    logic responding;
    logic arbitrate;
    mask_t reserved;
    logic [NUM_TILES-1:0][31:2] reservation;
    logic [31:2] atomic_word;
    logic sc_pass;
    byte_mask_t posted_mask = '0;
    logic [31:3] posted_address;
    beat_t posted_data;
    logic [31:3] preceding_address;
    byte_mask_t preceding_mask;
    beat_t preceding_data;

    fp_channel_pkg::fp_request_t [NUM_TILES-1:0] arithmetic;
    fp_channel_pkg::fp_response_t [NUM_TILES-1:0] replies;
    fp_arbiter #(.CLIENTS(NUM_TILES)) shared_math (
        .clk, .n_rst, .requests(arithmetic), .responses(replies)
    );

    assign preferred = pending & priority_mask;
    assign eligible = |preferred ? preferred : pending;
    assign grant = eligible & (~eligible + mask_t'(1));
    assign responding = state == REPLY;
    assign arbitrate = state == PICK || responding;
    assign store_conditional = state == PREPARE && held.atomic_access && held.op == SC;
    assign atomic_word = {held.address[31:3], held.lanes[4]};
    assign operand = held.lanes[4] ? held.data[63:32] : held.data[31:0];

    for (genvar h = 0; h < NUM_TILES; h++) begin : port
        logic data_request;
        logic completed;
        logic accepted_store;

        assign arithmetic[h] = ports[h].fp_request;
        assign ports[h].fp_response = replies[h];

        // Each window spans two beats. Only the even bank advances
        // to the next RAM row when the PC starts in an odd beat.
        localparam int EVEN = 2*NUM_TILES + h;
        localparam int ODD = 2*h;
        assign bus.port_enable[ODD] = ports[h].fetch_enable;
        assign bus.port_enable[EVEN] = ports[h].fetch_enable;
        assign bus.port_enable[2*h+1] = ports[h].load_enable;
        assign bus.port_offset[ODD] = {ports[h].fetch_offset[31:4], 4'b1000};
        assign bus.port_offset[EVEN] = {ports[h].fetch_offset[31:4], 4'b0000} +
            (ports[h].fetch_offset[3] ? 32'd16 : '0);
        assign bus.port_offset[2*h+1] = ports[h].load_offset;
        assign ports[h].fetch_beats = {bus.port_data[ODD], bus.port_data[EVEN]};
        assign ports[h].load_pair = bus.port_data[2*h+1];

        // A pending instruction request can wait for this tile's older
        // data accesses to drain. Only fetches outside RAM use this channel.
        assign data_request = ports[h].data_read || ports[h].data_write;
        // The completing hart still drives its request. It reenters
        // arbitration on the cycle following its reply.
        assign pending[h] = !completed && (data_request || ports[h].instruction_read);
        assign offers[h].fetch = !data_request;
        assign offers[h].write = ports[h].data_write;
        assign offers[h].posted = ports[h].posted;
        assign offers[h].atomic_access = ports[h].atomic_access;
        assign offers[h].op = ports[h].atomic_op;
        assign offers[h].address = data_request ? ports[h].data_address : ports[h].instruction_address;
        assign offers[h].data = ports[h].data_write_data;
        assign offers[h].lanes = data_request ? ports[h].data_mask : '1;
        assign completed = responding && owner[h];
        assign ports[h].instruction_wait = !(completed && held.fetch);
        assign ports[h].instruction_error = error;
        assign ports[h].instruction_data = result;
        assign accepted_store = arbitrate && grant[h] && ports[h].posted;
        assign ports[h].data_wait = !((completed && !held.fetch) || accepted_store);
        assign ports[h].data_error = completed && error;
        assign ports[h].data_read_data = result;

`ifndef SYNTHESIS
        always @(posedge clk) begin
            if (n_rst && ports[h].atomic_access) begin
                assert (ports[h].load_enable && ports[h].load_offset[31:3] ==
                    ports[h].data_address[31:3] - memory_map_pkg::RAM_BASE[31:3])
                else begin
                    $fatal(1, "Hart %0d atomic address %h and probe %h disagree",
                        h, ports[h].data_address, ports[h].load_offset);
                end
            end
        end
`endif

        // Reservations live at the common writer. The tiles hold no dirty lines.
        assign coherent[h].lock_wait = 1'b0;
        assign coherent[h].shared = 1'b0;
        assign coherent[h].upgrade_wait = 1'b0;
        assign coherent[h].snoop_command = coherence_pkg::SNOOP_NONE;
        assign coherent[h].snoop_address = '0;

        // A remote write to any byte of the reserved word breaks the pair.
        // No other writer can enter between testing SC and its write.
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                reserved[h] <= 1'b0;
                reservation[h] <= '0;
            end
            // Test the registered payload on its RAM write edge. Even an
            // SC granted on that edge tests the reservation in PREPARE.
            else if (!owner[h] && reservation[h][31:3] == posted_address &&
                (reservation[h][2] ? |posted_mask[7:4] : |posted_mask[3:0])) begin
                reserved[h] <= 1'b0;
            end
            else if (state == REPLY && held.atomic_access && owner[h]) begin
                if (held.op == LR) begin
                    reserved[h] <= 1'b1;
                    reservation[h] <= atomic_word;
                end
                else if (held.op == SC) begin
                    reserved[h] <= 1'b0;
                end
            end
        end
    end

    always_comb begin
        selected = '0;
        probed = '0;
        sc_pass = 1'b0;
        for (int h = 0; h < NUM_TILES; h++) begin
            selected |= offers[h] & {$bits(request_t){grant[h]}};
            probed |= bus.port_data[2*h+1] & {64{owner[h]}};
            if (owner[h] && reserved[h] && reservation[h] == atomic_word) begin
                sc_pass = 1'b1;
            end
        end
    end

    // Hold all RAM write pins in synchronously controlled registers. A new
    // grant can replace the old payload at the same edge that RAM consumes it.
    assign bus.store_mask = posted_mask;
    assign bus.store_data = posted_data;
    always_ff @(posedge clk) begin
        if (state == MODIFY || store_conditional) begin
            posted_mask <= (state == MODIFY || sc_pass) ? held.lanes : '0;
            posted_address <= held.address[31:3];
            bus.store_offset <= held.address - memory_map_pkg::RAM_BASE;
            posted_data <= store_conditional ? held.data : {2{modified}};
        end
        else begin
            posted_mask <= arbitrate && selected.posted ? selected.lanes : '0;
            posted_address <= selected.address[31:3];
            bus.store_offset <= selected.address - memory_map_pkg::RAM_BASE;
            posted_data <= selected.data;
        end
    end

    assign bus.valid = state == ACCESS;
    assign bus.address = held.address;
    assign bus.byte_enable = held.lanes;
    assign bus.write_data = held.data;
    always_comb begin
        bus.operation = MEMORY_READ;
        if (held.write) begin
            bus.operation = MEMORY_WRITE;
        end
        else if (held.fetch) begin
            bus.operation = MEMORY_FETCH;
        end
    end

    // RISC-V A funct5. Decode at the core excludes reserved encodings.
    always_comb begin
        case (held.op)
            5'h00: begin // AMOADD.W
                modified = old_word + operand;
            end

            5'h04: begin // AMOXOR.W
                modified = old_word ^ operand;
            end

            5'h08: begin // AMOOR.W
                modified = old_word | operand;
            end

            5'h0c: begin // AMOAND.W
                modified = old_word & operand;
            end

            5'h10: begin // AMOMIN.W
                modified = $signed(old_word) < $signed(operand) ? old_word : operand;
            end

            5'h14: begin // AMOMAX.W
                modified = $signed(old_word) > $signed(operand) ? old_word : operand;
            end

            5'h18: begin // AMOMINU.W
                modified = old_word < operand ? old_word : operand;
            end

            5'h1c: begin // AMOMAXU.W
                modified = old_word > operand ? old_word : operand;
            end

            default: begin // AMOSWAP.W
                modified = operand;
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= RESET;
            priority_mask <= '0;
            owner <= '0;
            error <= 1'b0;
        end
        else begin
            case (state)
                PICK, REPLY: begin
                    state <= PICK;
                    if (|pending) begin
                        owner <= grant;
                        priority_mask <= ~(grant | (grant - mask_t'(1)));
                        if (!selected.posted) begin
                            state <= PREPARE;
                        end
                    end
                end

                PREPARE: begin
                    error <= 1'b0;
                    if (held.atomic_access) begin
                        state <= held.op inside {LR, SC} ? REPLY : MODIFY;
                    end
                    else begin
                        state <= ACCESS;
                    end
                end

                ACCESS: begin
                    if (bus.complete) begin
                        error <= bus.error;
                        state <= REPLY;
                    end
                end

                MODIFY: begin
                    state <= REPLY;
                end

                default: begin // RESET keeps arbitration off the reset edge.
                    state <= PICK;
                end
            endcase
        end
    end

    // The probe sampled on the grant edge reads the beat before
    // that edge's write. Overlay the written lanes for the next AMO
    // or LR, including a partial store or a different hart's SC.
    always_ff @(posedge clk) begin
        if (arbitrate) begin
            held <= selected;
            preceding_address <= posted_address;
            preceding_mask <= posted_mask;
            preceding_data <= posted_data;
        end
    end

    always_comb begin
        sampled = probed;
        if (held.address[31:3] == preceding_address) begin
            for (int b = 0; b < 8; b++) begin
                if (preceding_mask[b]) begin
                    sampled[8*b +: 8] = preceding_data[8*b +: 8];
                end
            end
        end
    end

    // The old word survives the write phase. Both halves carry the SC
    // status so the core can use its ordinary word-load alignment.
    always_ff @(posedge clk) begin
        if (state == PREPARE) begin
            result <= store_conditional ? {2{31'b0, !sc_pass}} : sampled;
            old_word <= held.lanes[4] ? sampled[63:32] : sampled[31:0];
        end
        if (state == ACCESS && bus.complete) begin
            result <= bus.read_data;
        end
    end
endmodule
