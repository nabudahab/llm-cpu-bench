`include "mmio_if.vh"

// Register each internal device request after mmio_decode_bus selects
// its window. NUM_DEVICES, BASES, SIZES and both enables follow that
// decoder. An internal access adds one bus.clk edge before device valid.
// External requests and unmapped errors use the decoder's direct path.
// All ports follow mmio_if.vh. Asynchronous low bus.n_rst cancels a
// captured request before it can reach a device's completion edge.
module mmio_registered_bus #(
    parameter int NUM_DEVICES = 0,
    localparam int PORTS = NUM_DEVICES > 0 ? NUM_DEVICES : 1,
    parameter logic [PORTS-1:0][31:0] BASES = '0,
    parameter logic [PORTS-1:0][31:0] SIZES = '0,
    parameter bit ENABLE_INTERNAL = 1,
    parameter bit ENABLE_EXTERNAL = 0
) (
    mmio_if.device bus,
    mmio_if.host downstream[PORTS],
    mmio_if.host external_bus
);
    mmio_if routed[PORTS]();

    mmio_decode_bus #(
        .NUM_DEVICES(NUM_DEVICES), .BASES(BASES), .SIZES(SIZES),
        .ENABLE_INTERNAL(ENABLE_INTERNAL), .ENABLE_EXTERNAL(ENABLE_EXTERNAL)
    ) decoder (
        .bus(bus), .downstream(routed), .external_bus(external_bus)
    );

    for (genvar device = 0; device < PORTS; device++) begin : requests
        logic pending;

        // The decoder holds valid through the device completion edge
        // and suppresses it while returning the registered response.
        // Capture only the first edge of that request.
        always_ff @(posedge bus.clk or negedge bus.n_rst) begin
            if (!bus.n_rst) begin
                pending <= 1'b0;
            end
            else if (pending) begin
                pending <= !downstream[device].ready;
            end
            else begin
                pending <= routed[device].valid;
            end
        end

        always_ff @(posedge bus.clk) begin
            if (routed[device].valid && !pending) begin
                downstream[device].write <= routed[device].write;
                downstream[device].address <= routed[device].address;
                downstream[device].write_data <= routed[device].write_data;
                downstream[device].byte_enable <= routed[device].byte_enable;
            end
        end

        assign downstream[device].clk = bus.clk;
        assign downstream[device].n_rst = bus.n_rst;
        assign downstream[device].valid = pending;
        assign routed[device].ready = pending && downstream[device].ready;
        assign routed[device].error = downstream[device].error;
        assign routed[device].read_data = downstream[device].read_data;
    end
endmodule
