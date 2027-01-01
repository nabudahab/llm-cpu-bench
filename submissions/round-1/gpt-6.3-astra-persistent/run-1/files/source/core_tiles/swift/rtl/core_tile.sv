`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Swift tile on the parallel fabric clock. RESET_PC is word aligned.
// HART_ID supplies mhartid. Asynchronous low n_rst resets the whole tile.
module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = CORE_ID
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    cache_fabric_if cache_bus,
    coherent_bus_if.cache coherent,
    datapath_report_if.producer report,
    output logic halted,
    output logic flushed
);
    // A separate release flop per tile keeps reset distribution local.
    // The fabric can accept requests before any hart leaves reset.
    (* DONT_TOUCH = "TRUE" *) logic core_n_rst = 1'b0;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            core_n_rst <= 1'b0;
        end
        else begin
            core_n_rst <= 1'b1;
        end
    end

    swift_core #(.RESET_PC(RESET_PC), .HART_ID(HART_ID)) core (
        .clk(clk), .n_rst(core_n_rst), .soft_irq(soft_irq), .timer_irq(timer_irq),
        .external_irq(external_irq), .cache_bus(cache_bus), .coherent(coherent),
        .report(report), .halted(halted), .flushed(flushed)
    );
endmodule
