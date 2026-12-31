`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "apex_pkg.vh"

// Compact worker core tile wrapping scalar apex_core with iterative apex_fpu_lite,
// 16 KiB apex_icache, and 16 KiB MESI apex_dcache.
module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] HART_ID = CORE_ID,
    parameter logic [31:0] RESET_PC = 0
) (
    input  logic clk,
    input  logic n_rst,
    cache_fabric_if cache_bus,
    coherent_bus_if.cache coherent,
    datapath_report_if.producer report,
    output logic halted,
    output logic flushed,
    input  tri0 soft_irq,
    input  tri0 timer_irq,
    input  tri0 external_irq
);
    logic        ic_req_en;
    logic [31:0] ic_req_pc;
    logic        ic_resp_valid;
    logic        ic_resp_hit;
    logic        ic_resp_fault;
    logic [63:0] ic_resp_pair;
    logic [31:0] ic_resp_pc;
    logic        ic_ready;
    logic        ic_inv_req;
    logic        ic_inv_done;

    logic        dc_req_valid;
    logic        dc_req_write;
    logic [31:0] dc_req_addr;
    logic [7:0]  dc_req_mask;
    logic [63:0] dc_req_wdata;
    logic        dc_req_is_amo;
    apex_pkg::amo_op_t dc_req_amo_op;
    logic        dc_req_clean;
    logic        dc_req_halt;
    logic        dc_req_taken_q;
    logic        dc_resp_done;
    logic        dc_resp_error;
    logic [63:0] dc_resp_rdata;
    logic        dc_clean_done;

    logic        core_flushed;
    apex_core #(
        .HART_ID(HART_ID),
        .RESET_PC(RESET_PC),
        .LITE_FPU(1'b1)
    ) u_core (
        .clk(clk), .n_rst(n_rst),
        .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .ic_req_en(ic_req_en), .ic_req_pc(ic_req_pc),
        .ic_resp_valid(ic_resp_valid), .ic_resp_hit(ic_resp_hit),
        .ic_resp_fault(ic_resp_fault), .ic_resp_pair(ic_resp_pair),
        .ic_resp_pc(ic_resp_pc), .ic_ready(ic_ready), .ic_inv_req(ic_inv_req), .ic_inv_done(ic_inv_done),
        .dc_req_valid(dc_req_valid), .dc_req_write(dc_req_write),
        .dc_req_addr(dc_req_addr), .dc_req_mask(dc_req_mask), .dc_req_wdata(dc_req_wdata),
        .dc_req_is_amo(dc_req_is_amo), .dc_req_amo_op(dc_req_amo_op),
        .dc_req_clean(dc_req_clean), .dc_req_halt(dc_req_halt),
        .dc_req_taken_q(dc_req_taken_q),
        .dc_resp_done(dc_resp_done), .dc_resp_error(dc_resp_error),
        .dc_resp_rdata(dc_resp_rdata), .dc_clean_done(dc_clean_done),
        .halted(halted), .flushed(core_flushed)
    );

    assign flushed = core_flushed && !cache_bus.instruction_read && !cache_bus.data_read &&
                     !cache_bus.data_write && (coherent.request == coherence_pkg::COHERENT_NONE) && !coherent.lock;

    apex_icache #(
        .IDX_W(9),
        .LINE_BYTES(32)
    ) u_icache (
        .clk(clk), .n_rst(n_rst),
        .req_en(ic_req_en), .req_pc(ic_req_pc),
        .resp_valid(ic_resp_valid), .resp_hit(ic_resp_hit),
        .resp_fault(ic_resp_fault), .resp_pair(ic_resp_pair),
        .resp_pc(ic_resp_pc), .ready(ic_ready), .inv_req(ic_inv_req), .inv_done(ic_inv_done),
        .bus(cache_bus)
    );

    apex_dcache #(
        .IDX_W(10),
        .LINE_BYTES(16),
        .RESERVATION_BYTES(16)
    ) u_dcache (
        .clk(clk), .n_rst(n_rst),
        .req_valid(dc_req_valid), .req_write(dc_req_write),
        .req_addr(dc_req_addr), .req_mask(dc_req_mask), .req_wdata(dc_req_wdata),
        .req_is_amo(dc_req_is_amo), .req_amo_op(dc_req_amo_op),
        .req_clean(dc_req_clean), .req_halt(dc_req_halt),
        .req_taken_q(dc_req_taken_q),
        .resp_done(dc_resp_done), .resp_error(dc_resp_error),
        .resp_rdata(dc_resp_rdata), .clean_done(dc_clean_done),
        .wb_failed(), .wb_failed_addr(),
        .bus(cache_bus), .coh(coherent)
    );

    assign report.retired = '0;
endmodule
