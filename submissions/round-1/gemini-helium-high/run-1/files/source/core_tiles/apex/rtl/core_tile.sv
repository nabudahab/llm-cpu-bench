`ifndef APEX_CORE_TILE_SV
`define APEX_CORE_TILE_SV
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Thin Prism tile wrapper; in full SoC builds with PRISM_APEX_SYSTEM,
// apex_cluster instantiates apex_core directly against apex_ram_if.
module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = CORE_ID
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if cache_bus,
    coherent_bus_if.cache coherent,
    datapath_report_if.producer report,
    output logic halted,
    output logic flushed,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq
);
    assign cache_bus.instruction_read    = 1'b0;
    assign cache_bus.instruction_address = 32'd0;
    assign cache_bus.data_read           = 1'b0;
    assign cache_bus.data_write          = 1'b0;
    assign cache_bus.data_address        = 32'd0;
    assign cache_bus.data_write_data     = 64'd0;
    assign cache_bus.data_mask           = 8'd0;
    assign coherent.request              = coherence_pkg::COHERENT_NONE;
    assign coherent.snoop_response       = coherence_pkg::SNOOP_MISS;
    assign coherent.snoop_line           = '0;
    assign coherent.lock                 = 1'b0;
    assign coherent.lock_address         = 32'd0;
    assign report.retired                = '0;
    assign halted                        = 1'b0;
    assign flushed                       = 1'b0;
endmodule
`endif
