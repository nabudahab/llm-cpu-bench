`include "tile_selection.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "nova_icache_if.vh"
`include "nova_dcache_if.vh"

// Secondary Nova core tile sharing a cluster-level nova_fpu via registered ports.
module core_tile_sfpu #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 32'd0,
    parameter logic [31:0] HART_ID = CORE_ID,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS
) (
    input  logic clk,
    input  logic n_rst,
    cache_fabric_if cache_bus,
    coherent_bus_if.cache coherent,
    datapath_report_if.producer report,
    output logic halted,
    output logic flushed,
    input  logic soft_irq,
    input  logic timer_irq,
    input  logic external_irq,
    output logic [233:0] sfpu_req,
    input  logic [102:0] sfpu_resp
);
    nova_icache_if fetch();
    nova_dcache_if data();
    datapath_report_pkg::retirement_t core_retired;

    nova_lite_core #(
        .PC_INIT(RESET_PC),
        .HART_ID(HART_ID),
        .EXTENSIONS(EXTENSIONS),
        .SHARED_FPU(1'b1)
    ) core (
        .clk(clk),
        .n_rst(n_rst),
        .icache(fetch),
        .dcache(data),
        .soft_irq(soft_irq),
        .timer_irq(timer_irq),
        .external_irq(external_irq),
        .retired(core_retired),
        .halted(halted),
        .sfpu_req(sfpu_req),
        .sfpu_resp(sfpu_resp)
    );

    `PRISM_ICACHE_MODULE instruction_cache (
        .clk(clk),
        .n_rst(n_rst),
        .fetch(fetch),
        .cache_bus(cache_bus)
    );

    `PRISM_DCACHE_MODULE data_cache (
        .clk(clk),
        .n_rst(n_rst),
        .dcache(data),
        .cache_bus(cache_bus),
        .coherence(coherent)
    );

    assign flushed = data.flushed && !cache_bus.instruction_read &&
                     !cache_bus.data_read && !cache_bus.data_write &&
                     (coherent.request == coherence_pkg::COHERENT_NONE);

    always_comb begin
        report.retired    = '0;
        report.retired[0] = core_retired;
    end
endmodule
