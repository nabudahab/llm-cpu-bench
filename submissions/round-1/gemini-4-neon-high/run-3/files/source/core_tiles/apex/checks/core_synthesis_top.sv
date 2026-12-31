`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "memory_map_pkg.vh"

// Flat synthesis wrapper for Apex core_tile (make synth BOUNDARY=core).
module core_synthesis_top (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,
    output logic        instruction_read,
    output logic [31:0] instruction_address,
    input  logic        instruction_wait,
    input  logic        instruction_error,
    input  logic [63:0] instruction_data,
    output logic        data_read,
    output logic        data_write,
    output logic [31:0] data_address,
    output logic [63:0] data_write_data,
    output logic [7:0]  data_mask,
    input  logic        data_wait,
    input  logic        data_error,
    input  logic [63:0] data_read_data,
    output logic        halted,
    output logic        flushed
);
    cache_fabric_if cache_bus();
    coherent_bus_if coherent();
    datapath_report_if #(.LANES(1)) report();

    assign instruction_read          = cache_bus.instruction_read;
    assign instruction_address       = cache_bus.instruction_address;
    assign cache_bus.instruction_wait  = instruction_wait;
    assign cache_bus.instruction_error = instruction_error;
    assign cache_bus.instruction_data  = instruction_data;

    assign data_read                 = cache_bus.data_read;
    assign data_write                = cache_bus.data_write;
    assign data_address              = cache_bus.data_address;
    assign data_write_data           = cache_bus.data_write_data;
    assign data_mask                 = cache_bus.data_mask;
    assign cache_bus.data_wait       = data_wait;
    assign cache_bus.data_error      = data_error;
    assign cache_bus.data_read_data  = data_read_data;

    assign coherent.shared        = 1'b0;
    assign coherent.upgrade_wait  = 1'b0;
    assign coherent.lock_wait     = 1'b0;
    assign coherent.snoop_command = coherence_pkg::SNOOP_NONE;
    assign coherent.snoop_address = 32'd0;

    core_tile #(.RESET_PC(memory_map_pkg::RAM_BASE)) dut (
        .clk(clk), .n_rst(n_rst),
        .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .cache_bus(cache_bus), .coherent(coherent), .report(report),
        .halted(halted), .flushed(flushed)
    );
endmodule
