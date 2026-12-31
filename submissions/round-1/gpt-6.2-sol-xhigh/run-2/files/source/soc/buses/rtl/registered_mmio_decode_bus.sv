`include "mmio_if.vh"

// SoC bus entry point that selects mmio_decode_bus's registered route.
module registered_mmio_decode_bus #(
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
    mmio_decode_bus #(
        .NUM_DEVICES(NUM_DEVICES),
        .BASES(BASES),
        .SIZES(SIZES),
        .ENABLE_INTERNAL(ENABLE_INTERNAL),
        .ENABLE_EXTERNAL(ENABLE_EXTERNAL),
        .REGISTER_ROUTE(1'b1)
    ) decoder (
        .bus(bus),
        .downstream(downstream),
        .external_bus(external_bus)
    );
endmodule
