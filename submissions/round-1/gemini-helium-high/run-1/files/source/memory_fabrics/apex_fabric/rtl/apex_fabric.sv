`ifndef APEX_FABRIC_SV
`define APEX_FABRIC_SV
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "mmio_if.vh"

// Unused stub fabric; when PRISM_APEX_SYSTEM is defined, cpu.sv instantiates
// apex_cluster directly against apex_ram_if.
module apex_fabric #(
    parameter int NUM_TILES = 8,
    parameter int NUM_MASTERS = 0,
    localparam int MASTER_PORTS = NUM_MASTERS > 0 ? NUM_MASTERS : 1
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.fabric cache_bus[NUM_TILES],
    coherent_bus_if.bus coherent[NUM_TILES],
    mmio_if.device masters[MASTER_PORTS],
    memory_port_if.requester ramif
);
    assign ramif.valid       = 1'b0;
    assign ramif.operation   = memory_bus_pkg::MEMORY_READ;
    assign ramif.address     = 32'd0;
    assign ramif.byte_enable = 8'd0;
    assign ramif.write_data  = 64'd0;
    for (genvar t = 0; t < NUM_TILES; t++) begin : g_tie
        assign cache_bus[t].instruction_wait  = 1'b1;
        assign cache_bus[t].instruction_data  = 64'd0;
        assign cache_bus[t].instruction_error = 1'b0;
        assign cache_bus[t].data_wait         = 1'b1;
        assign cache_bus[t].data_error        = 1'b0;
        assign cache_bus[t].data_read_data    = 64'd0;
        assign coherent[t].shared             = 1'b0;
        assign coherent[t].upgrade_wait       = 1'b0;
        assign coherent[t].lock_wait          = 1'b0;
        assign coherent[t].snoop_command      = coherence_pkg::SNOOP_NONE;
        assign coherent[t].snoop_address      = 32'd0;
    end
    for (genvar m = 0; m < MASTER_PORTS; m++) begin : g_mtie
        assign masters[m].ready     = 1'b0;
        assign masters[m].error     = 1'b0;
        assign masters[m].read_data = 64'd0;
    end
endmodule
`endif
