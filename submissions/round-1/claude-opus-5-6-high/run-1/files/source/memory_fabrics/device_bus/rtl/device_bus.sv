`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"

// Shared path from NUM_TILES tiles to ROM and devices, for tiles that reach RAM
// through their own copies (hart_memory.sv). One beat is in progress at a time.
// Requesters are served round-robin, a tile's data channel before its
// instruction channel. The choice, the selected beat and its response are each
// registered, so a beat takes three cycles more than its target. The sideband stays idle: a tile on this bus holds no
// shared line and requests no lock. clk and asynchronous active-low n_rst are
// shared with the tiles.
module device_bus #(
    parameter int NUM_TILES = 2
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.fabric cache_bus[NUM_TILES],
    coherent_bus_if.bus coherent[NUM_TILES],
    memory_port_if.requester ramif
);
    import memory_bus_pkg::*;

    localparam int TILE_W = NUM_TILES > 1 ? $clog2(NUM_TILES) : 1;

    typedef enum logic [1:0] {
        IDLE, // choose the next requester
        LOAD, // copy its beat
        ACTIVE, // ramif carries it
        REPLY // its requester sees the completion
    } state_t;

    typedef struct packed {
        memory_operation_t operation;
        logic [31:3] address;
        beat_t write_data;
        byte_mask_t mask;
    } request_t;

    state_t state;
    logic [TILE_W-1:0] owner;
    logic owner_data; // the beat belongs to the data channel
    logic [NUM_TILES-1:0] turn; // tiles at or after the round-robin position
    request_t request;
    beat_t response;
    logic failed;

    request_t [NUM_TILES-1:0] offered;
    logic [NUM_TILES-1:0] data_active;
    logic [NUM_TILES-1:0] active;
    for (genvar t = 0; t < NUM_TILES; t++) begin : port
        logic replies;
        assign data_active[t] = cache_bus[t].data_read || cache_bus[t].data_write;
        assign active[t] = data_active[t] || cache_bus[t].instruction_read;
        always_comb begin
            offered[t].write_data = cache_bus[t].data_write_data;
            if (owner_data) begin
                offered[t].operation = cache_bus[t].data_write ? MEMORY_WRITE : MEMORY_READ;
                offered[t].address = cache_bus[t].data_address[31:3];
                offered[t].mask = cache_bus[t].data_mask;
            end
            else begin
                offered[t].operation = MEMORY_FETCH;
                offered[t].address = cache_bus[t].instruction_address[31:3];
                offered[t].mask = '1;
            end
        end

        assign replies = state == REPLY && owner == TILE_W'(t);
        assign cache_bus[t].instruction_wait = !(replies && !owner_data);
        assign cache_bus[t].instruction_error = replies && !owner_data && failed;
        assign cache_bus[t].instruction_data = response;
        assign cache_bus[t].data_wait = !(replies && owner_data);
        assign cache_bus[t].data_error = replies && owner_data && failed;
        assign cache_bus[t].data_read_data = response;

        assign coherent[t].shared = 1'b0;
        assign coherent[t].upgrade_wait = 1'b0;
        assign coherent[t].snoop_command = coherence_pkg::SNOOP_NONE;
        assign coherent[t].snoop_address = '0;
        assign coherent[t].lock_wait = 1'b0;
    end

    logic [NUM_TILES-1:0] preferred;
    logic [NUM_TILES-1:0] chosen; // one-hot
    logic [TILE_W-1:0] chosen_index;
    logic chosen_data;
    always_comb begin
        preferred = active & turn;
        chosen = preferred != '0 ? preferred & -preferred : active & -active;
        chosen_index = '0;
        for (int t = 0; t < NUM_TILES; t++) begin
            if (chosen[t]) begin
                chosen_index |= TILE_W'(t);
            end
        end
        chosen_data = |(chosen & data_active);
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
            turn <= '1;
        end
        else begin
            case (state)
                IDLE: begin
                    if (active != '0) begin
                        state <= LOAD;
                        turn <= ~(chosen | (chosen - 1'b1)); // tiles after the chosen one
                    end
                end

                LOAD: begin
                    state <= ACTIVE;
                end

                ACTIVE: begin
                    if (ramif.complete) begin
                        state <= REPLY;
                    end
                end

                default: begin
                    state <= IDLE;
                end
            endcase
        end
    end
    always_ff @(posedge clk) begin
        if (state == IDLE) begin
            owner <= chosen_index;
            owner_data <= chosen_data;
        end
        if (state == LOAD) begin
            request <= offered[owner];
        end
        if (state == ACTIVE) begin
            response <= ramif.read_data;
            failed <= ramif.error;
        end
    end

    assign ramif.valid = state == ACTIVE;
    assign ramif.operation = request.operation;
    assign ramif.address = {request.address, 3'b000};
    assign ramif.write_data = request.write_data;
    assign ramif.byte_enable = request.mask;
endmodule
