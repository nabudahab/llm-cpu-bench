`include "tile_selection.vh"
`include "coherent_bus_if.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "datapath_report_if.vh"
`include "nova_icache_if.vh"
`include "nova_dcache_if.vh"

// Nova-Mini tile: compact single-issue 5-stage RV32IMAFDC+B+Zbkb+Zbc+Zcb+Zfa+Zicond
// core paired with BRAM-backed 128-bit I-cache and 64-bit MESI coherent D-cache.
// keep_hierarchy isolates tiles from cross-die reset/constant register merging.
(* keep_hierarchy = "yes" *) module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 32'd0,
    parameter logic [31:0] HART_ID = CORE_ID
) (
    input  logic                 clk,
    input  logic                 n_rst,
    cache_fabric_if              cache_bus,
    coherent_bus_if.cache        coherent,
    datapath_report_if.producer  report,
    output logic                 halted,
    output logic                 flushed,
    input  tri0                  soft_irq,
    input  tri0                  timer_irq,
    input  tri0                  external_irq
);
    nova_icache_if icache_if();
    nova_dcache_if dcache_if();

    nova_mini_core #(
        .RESET_PC (RESET_PC),
        .HART_ID  (HART_ID)
    ) core (
        .clk          (clk),
        .n_rst        (n_rst),
        .icache       (icache_if),
        .dcache       (dcache_if),
        .halted       (halted),
        .flushed      (flushed),
        .soft_irq     (soft_irq),
        .timer_irq    (timer_irq),
        .external_irq (external_irq)
    );

    `PRISM_ICACHE_MODULE instruction_cache (
        .clk       (clk),
        .n_rst     (n_rst),
        .fetch     (icache_if),
        .cache_bus (cache_bus)
    );

    `PRISM_DCACHE_MODULE #(
        .PIPE_MODE (1'b1)
    ) data_cache (
        .clk       (clk),
        .n_rst     (n_rst),
        .dcache    (dcache_if),
        .cache_bus (cache_bus),
        .coherence (coherent)
    );

    assign report.retired = '0;
endmodule
