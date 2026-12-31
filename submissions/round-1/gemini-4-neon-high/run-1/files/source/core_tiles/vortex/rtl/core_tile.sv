`include "tile_selection.vh"
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Vortex core tile combining vortex_core, 64-bit BRAM I-cache and 64-bit BRAM
// coherent MESI D-cache on Prism's cache_fabric_if and coherent_bus_if ports.
module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 32'h0000_0000,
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
    input  logic external_irq
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import core_uarch_pkg::*;

    if (EXTENSIONS != core_uarch_pkg::ISA_EXTENSIONS) begin : inconsistent_uarch
        $error("EXTENSIONS is derived from core_uarch_pkg; edit that package instead");
    end

    // I-cache wires.
    logic  ic_req_valid;
    word_t ic_req_addr;
    logic  ic_flush;
    logic  ic_invalidate;
    logic  ic_invalidate_done;
    logic  ic_req_ready;
    logic  ic_resp_valid;
    logic  ic_resp_fault;
    beat_t ic_resp_data;

    // D-cache wires.
    logic        dc_req_valid;
    logic        dc_req_ready;
    word_t       dc_req_addr;
    logic        dc_req_write;
    mem_size_t   dc_req_size;
    logic        dc_req_unsigned;
    amo_op_t     dc_req_amo;
    logic [63:0] dc_req_wdata;
    logic        dc_resp_valid;
    logic        dc_resp_fault;
    logic [63:0] dc_resp_rdata;
    logic        dc_clean_req;
    logic        dc_clean_done;
    logic        dc_halt_req;
    logic        dc_flushed;
    logic        dc_wb_error;
    word_t       dc_wb_error_line;

    vortex_core #(
        .PC_INIT(RESET_PC),
        .HART_ID(HART_ID),
        .SUPER_ISSUE(SUPER_ISSUE)
    ) core (
        .clk(clk),
        .n_rst(n_rst),
        .ic_req_valid(ic_req_valid),
        .ic_req_addr(ic_req_addr),
        .ic_flush(ic_flush),
        .ic_invalidate(ic_invalidate),
        .ic_invalidate_done(ic_invalidate_done),
        .ic_req_ready(ic_req_ready),
        .ic_resp_valid(ic_resp_valid),
        .ic_resp_fault(ic_resp_fault),
        .ic_resp_data(ic_resp_data),
        .dc_req_valid(dc_req_valid),
        .dc_req_ready(dc_req_ready),
        .dc_req_addr(dc_req_addr),
        .dc_req_write(dc_req_write),
        .dc_req_size(dc_req_size),
        .dc_req_unsigned(dc_req_unsigned),
        .dc_req_amo(dc_req_amo),
        .dc_req_wdata(dc_req_wdata),
        .dc_resp_valid(dc_resp_valid),
        .dc_resp_fault(dc_resp_fault),
        .dc_resp_rdata(dc_resp_rdata),
        .dc_clean_req(dc_clean_req),
        .dc_clean_done(dc_clean_done),
        .dc_halt_req(dc_halt_req),
        .dc_wb_error(dc_wb_error),
        .dc_wb_error_line(dc_wb_error_line),
        .soft_irq(soft_irq),
        .timer_irq(timer_irq),
        .external_irq(external_irq),
        .halted(halted)
    );

    `PRISM_ICACHE_MODULE instruction_cache (
        .clk(clk),
        .n_rst(n_rst),
        .req_valid(ic_req_valid),
        .req_addr(ic_req_addr),
        .flush(ic_flush),
        .invalidate(ic_invalidate),
        .invalidate_done(ic_invalidate_done),
        .req_ready(ic_req_ready),
        .resp_valid(ic_resp_valid),
        .resp_fault(ic_resp_fault),
        .resp_data(ic_resp_data),
        .cache_bus(cache_bus)
    );

    `PRISM_DCACHE_MODULE data_cache (
        .clk(clk),
        .n_rst(n_rst),
        .req_valid(dc_req_valid),
        .req_ready(dc_req_ready),
        .req_addr(dc_req_addr),
        .req_write(dc_req_write),
        .req_size(dc_req_size),
        .req_unsigned(dc_req_unsigned),
        .req_amo(dc_req_amo),
        .req_wdata(dc_req_wdata),
        .resp_valid(dc_resp_valid),
        .resp_fault(dc_resp_fault),
        .resp_rdata(dc_resp_rdata),
        .clean_req(dc_clean_req),
        .clean_done(dc_clean_done),
        .halt_req(dc_halt_req),
        .flushed(dc_flushed),
        .wb_error(dc_wb_error),
        .wb_error_line(dc_wb_error_line),
        .cache_bus(cache_bus),
        .coherence(coherent)
    );

    assign flushed = dc_flushed && !cache_bus.instruction_read && !cache_bus.data_read &&
                     !cache_bus.data_write && (coherent.request == COHERENT_NONE);

    // Vortex publishes no scalar retirement stream (2-wide superscalar core).
    always_comb begin
        report.retired = '0;
    end
endmodule
