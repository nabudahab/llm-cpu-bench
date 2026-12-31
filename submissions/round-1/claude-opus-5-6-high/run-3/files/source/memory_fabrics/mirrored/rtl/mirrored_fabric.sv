`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"

// Fabric for tiles that own a copy of RAM (coherent_bus_if.vh, mirrored
// memory). It carries only their accesses outside RAM, one beat at a time:
// NUM_TILES pairs of cache_fabric_if.vh channels share memory_port_if.vh in
// round-robin order, instruction channels ahead of data channels in each
// round. Requests and responses are registered here, so a beat takes at least
// three clk edges beyond the target's own time.
// The snoop signals of coherent are unused and tied to zero. Its mirror
// signals pass the fabric by on their way to the RAM.
// n_rst is asynchronous, active-low and shared with every tile.
module mirrored_fabric #(
    parameter int NUM_TILES = 1
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.fabric cache_bus[NUM_TILES],
    coherent_bus_if.bus coherent[NUM_TILES],
    memory_port_if.requester ramif
);
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    localparam int CHANNELS = 2 * NUM_TILES; // instruction channels, then data channels

    typedef enum logic [1:0] {
        IDLE,
        SELECTED, // chosen names the channel; its request is captured
        ACTIVE,   // the target owns the beat
        RESPOND   // the channel sees completion
    } state_t;
    state_t state;
    logic [CHANNELS-1:0] request;
    logic [CHANNELS-1:0] fresh;
    logic [CHANNELS-1:0] recent; // channels at or below the last chosen one
    logic [CHANNELS-1:0] pick;
    logic [CHANNELS-1:0] chosen;
    beat_t response;
    logic failed;
    memory_operation_t operations [CHANNELS];
    logic [31:0] addresses [CHANNELS];
    beat_t write_data [CHANNELS];
    byte_mask_t masks [CHANNELS];

    for (genvar t = 0; t < NUM_TILES; t++) begin : ports
        assign request[t] = cache_bus[t].instruction_read;
        assign operations[t] = MEMORY_FETCH;
        assign addresses[t] = cache_bus[t].instruction_address;
        assign write_data[t] = '0;
        assign masks[t] = '1;
        assign request[NUM_TILES+t] = cache_bus[t].data_read || cache_bus[t].data_write;
        assign operations[NUM_TILES+t] = cache_bus[t].data_write ? MEMORY_WRITE : MEMORY_READ;
        assign addresses[NUM_TILES+t] = cache_bus[t].data_address;
        assign write_data[NUM_TILES+t] = cache_bus[t].data_write_data;
        assign masks[NUM_TILES+t] = cache_bus[t].data_mask;

        assign cache_bus[t].instruction_wait = !(state == RESPOND && chosen[t]);
        assign cache_bus[t].instruction_error = state == RESPOND && chosen[t] && failed;
        assign cache_bus[t].instruction_data = response;
        assign cache_bus[t].data_wait = !(state == RESPOND && chosen[NUM_TILES+t]);
        assign cache_bus[t].data_error = state == RESPOND && chosen[NUM_TILES+t] && failed;
        assign cache_bus[t].data_read_data = response;

        assign coherent[t].shared = 1'b0;
        assign coherent[t].upgrade_wait = 1'b0;
        assign coherent[t].snoop_command = SNOOP_NONE;
        assign coherent[t].snoop_address = '0;
        assign coherent[t].lock_wait = 1'b0;
    end

    assign fresh = request & ~recent;
    assign pick = fresh != '0 ? fresh & (~fresh + 1'b1) : request & (~request + 1'b1);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
            chosen <= '0;
            recent <= '0;
            ramif.valid <= 1'b0;
        end
        else begin
            case (state)
                IDLE: begin
                    chosen <= pick;
                    if (request != '0) begin
                        state <= SELECTED;
                    end
                end

                SELECTED: begin
                    recent <= chosen | (chosen - 1'b1);
                    ramif.valid <= 1'b1;
                    state <= ACTIVE;
                end

                ACTIVE: begin
                    if (ramif.complete) begin
                        ramif.valid <= 1'b0;
                        state <= RESPOND;
                    end
                end

                default: begin
                    // The channel presents its next request after this edge.
                    state <= IDLE;
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (state == SELECTED) begin
            for (int c = 0; c < CHANNELS; c++) begin
                if (chosen[c]) begin
                    ramif.operation <= operations[c];
                    ramif.address <= addresses[c];
                    ramif.write_data <= write_data[c];
                    ramif.byte_enable <= masks[c];
                end
            end
        end
        if (state == ACTIVE) begin
            response <= ramif.read_data;
            failed <= ramif.error;
        end
    end
endmodule
