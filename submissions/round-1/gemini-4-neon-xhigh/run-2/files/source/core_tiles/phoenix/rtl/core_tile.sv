`ifndef PHOENIX_CORE_TILE_SV
`define PHOENIX_CORE_TILE_SV
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "core_uarch_pkg.vh"
`include "icache_uarch_pkg.vh"
`include "dcache_uarch_pkg.vh"
`include "phoenix_pkg.vh"

// Phoenix core tile connecting a Phoenix superscalar core with its dedicated
// BRAM I-cache and 256-bit wide MESI D-cache to Prism's tile-array interfaces.
module core_tile #(
    parameter int          CORE_ID  = 0,
    parameter logic [31:0] HART_ID  = 32'd0,
    parameter logic [31:0] RESET_PC = 32'd0
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 soft_irq,
    input  logic                 timer_irq,
    input  logic                 external_irq,
    cache_fabric_if              cache_bus,
    coherent_bus_if.cache        coherent,
    datapath_report_if.producer  report,
    output logic                 halted,
    output logic                 flushed
);
    import phoenix_pkg::*;

    // I-cache wires
    logic        ic_req_valid;
    logic [31:0] ic_req_pc;
    logic        ic_kill_req;
    logic        ic_invalidate;
    logic        ic_busy;
    logic        ic_resp_valid;
    logic        ic_resp_hit;
    logic [63:0] ic_resp_data;
    logic        ic_resp_error;

    // D-cache wires
    logic        dc_req_valid;
    lsu_op_t     dc_req_op;
    logic [31:0] dc_req_addr;
    logic [63:0] dc_req_wdata;
    logic        dc_clear_res;
    logic        dc_halt_flush;
    logic        dc_clean_req;
    logic        dc_req_ready;
    logic        dc_resp_valid;
    logic [63:0] dc_resp_rdata;
    logic        dc_resp_error;
    logic        dc_sb_empty;
    logic        dc_flushed;
    logic        dc_clean_done;
    logic        dc_wb_error;

    if (core_uarch_pkg::OOO_MODE) begin : gen_ooo_core
        phoenix_ooo_core #(
            .HART_ID  (HART_ID),
            .RESET_PC (RESET_PC),
            .BTB_BITS (core_uarch_pkg::BTB_BITS),
            .BASE_BITS(core_uarch_pkg::BASE_BITS),
            .TAG_BITS (core_uarch_pkg::TAG_BITS),
            .RAS_DEPTH(core_uarch_pkg::RAS_DEPTH)
        ) core (
            .clk           (clk),
            .n_rst         (n_rst),
            .soft_irq      (soft_irq),
            .timer_irq     (timer_irq),
            .external_irq  (external_irq),
            .ic_req_valid  (ic_req_valid),
            .ic_req_pc     (ic_req_pc),
            .ic_invalidate (ic_invalidate),
            .ic_busy       (ic_busy),
            .ic_resp_valid (ic_resp_valid),
            .ic_resp_hit   (ic_resp_hit),
            .ic_resp_data  (ic_resp_data),
            .ic_resp_error (ic_resp_error),
            .dc_req_valid  (dc_req_valid),
            .dc_req_op     (dc_req_op),
            .dc_req_addr   (dc_req_addr),
            .dc_req_wdata  (dc_req_wdata),
            .dc_clear_res  (dc_clear_res),
            .dc_halt_flush (dc_halt_flush),
            .dc_clean_req  (dc_clean_req),
            .dc_req_ready  (dc_req_ready),
            .dc_resp_valid (dc_resp_valid),
            .dc_resp_rdata (dc_resp_rdata),
            .dc_resp_error (dc_resp_error),
            .dc_sb_empty   (dc_sb_empty),
            .dc_clean_done (dc_clean_done),
            .dc_wb_error   (dc_wb_error),
            .fpu_req_valid (coherent.fpu_req_valid),
            .fpu_req_unit  (coherent.fpu_req_unit),
            .fpu_req_op    (coherent.fpu_req_op),
            .fpu_req_sub   (coherent.fpu_req_sub),
            .fpu_req_dbl   (coherent.fpu_req_dbl),
            .fpu_req_rm    (coherent.fpu_req_rm),
            .fpu_req_a     (coherent.fpu_req_a),
            .fpu_req_b     (coherent.fpu_req_b),
            .fpu_req_c     (coherent.fpu_req_c),
            .fpu_req_tag   (coherent.fpu_req_tag),
            .fpu_req_ready (coherent.fpu_req_ready),
            .fpu_resp_valid(coherent.fpu_resp_valid),
            .fpu_resp_data (coherent.fpu_resp_data),
            .fpu_resp_fflags(coherent.fpu_resp_fflags),
            .fpu_resp_tag  (coherent.fpu_resp_tag),
            .halted        (halted),
            .report        (report)
        );
    end
    else begin : gen_spark_core
        phoenix_spark_core #(
            .HART_ID   (HART_ID),
            .RESET_PC  (RESET_PC),
            .BTB_BITS  (core_uarch_pkg::BTB_BITS),
            .BASE_BITS (core_uarch_pkg::BASE_BITS),
            .TAG_BITS  (core_uarch_pkg::TAG_BITS),
            .RAS_DEPTH (core_uarch_pkg::RAS_DEPTH),
            .DUAL_ISSUE(core_uarch_pkg::DUAL_ISSUE),
            .SHARED_FPU(core_uarch_pkg::SHARED_FPU),
            .DIV_RADIX2(core_uarch_pkg::DIV_RADIX2),
            .SIMPLE_BPU(core_uarch_pkg::SIMPLE_BPU)
        ) core (
            .clk           (clk),
            .n_rst         (n_rst),
            .soft_irq      (soft_irq),
            .timer_irq     (timer_irq),
            .external_irq  (external_irq),
            .ic_req_valid  (ic_req_valid),
            .ic_req_pc     (ic_req_pc),
            .ic_kill_req   (ic_kill_req),
            .ic_invalidate (ic_invalidate),
            .ic_busy       (ic_busy),
            .ic_resp_valid (ic_resp_valid),
            .ic_resp_hit   (ic_resp_hit),
            .ic_resp_data  (ic_resp_data),
            .ic_resp_error (ic_resp_error),
            .dc_req_valid  (dc_req_valid),
            .dc_req_op     (dc_req_op),
            .dc_req_addr   (dc_req_addr),
            .dc_req_wdata  (dc_req_wdata),
            .dc_clear_res  (dc_clear_res),
            .dc_halt_flush (dc_halt_flush),
            .dc_clean_req  (dc_clean_req),
            .dc_req_ready  (dc_req_ready),
            .dc_resp_valid (dc_resp_valid),
            .dc_resp_rdata (dc_resp_rdata),
            .dc_resp_error (dc_resp_error),
            .dc_sb_empty   (dc_sb_empty),
            .dc_clean_done (dc_clean_done),
            .dc_wb_error   (dc_wb_error),
            .fpu_req_valid (coherent.fpu_req_valid),
            .fpu_req_unit  (coherent.fpu_req_unit),
            .fpu_req_op    (coherent.fpu_req_op),
            .fpu_req_sub   (coherent.fpu_req_sub),
            .fpu_req_dbl   (coherent.fpu_req_dbl),
            .fpu_req_rm    (coherent.fpu_req_rm),
            .fpu_req_a     (coherent.fpu_req_a),
            .fpu_req_b     (coherent.fpu_req_b),
            .fpu_req_c     (coherent.fpu_req_c),
            .fpu_req_tag   (coherent.fpu_req_tag),
            .fpu_req_ready (coherent.fpu_req_ready),
            .fpu_resp_valid(coherent.fpu_resp_valid),
            .fpu_resp_data (coherent.fpu_resp_data),
            .fpu_resp_fflags(coherent.fpu_resp_fflags),
            .fpu_resp_tag  (coherent.fpu_resp_tag),
            .halted        (halted),
            .report        (report)
        );
    end

    phoenix_icache #(
        .IDX_W     (icache_uarch_pkg::IIDX_W),
        .WAYS      (icache_uarch_pkg::IWAYS),
        .LINE_BYTES(icache_uarch_pkg::ILINE_BYTES)
    ) inst_cache (
        .clk            (clk),
        .n_rst          (n_rst),
        .req_valid      (ic_req_valid),
        .req_pc         (ic_req_pc),
        .kill_req       (core_uarch_pkg::OOO_MODE ? 1'b0 : ic_kill_req),
        .invalidate     (ic_invalidate),
        .busy           (ic_busy),
        .resp_valid     (ic_resp_valid),
        .resp_hit       (ic_resp_hit),
        .resp_data      (ic_resp_data),
        .resp_error     (ic_resp_error),
        .fabric         (cache_bus),
        .wide_inst_valid(coherent.wide_inst_valid),
        .wide_inst_line (coherent.wide_inst_line)
    );

    phoenix_dcache #(
        .IDX_W     (dcache_uarch_pkg::DIDX_W),
        .WAYS      (dcache_uarch_pkg::DWAYS),
        .LINE_BYTES(dcache_uarch_pkg::DLINE_BYTES),
        .SB_DEPTH  (dcache_uarch_pkg::SB_DEPTH)
    ) data_cache (
        .clk       (clk),
        .n_rst     (n_rst),
        .req_valid (dc_req_valid),
        .req_op    (dc_req_op),
        .req_addr  (dc_req_addr),
        .req_wdata (dc_req_wdata),
        .clear_res (dc_clear_res),
        .halt_flush(dc_halt_flush),
        .clean_req (dc_clean_req),
        .req_ready (dc_req_ready),
        .resp_valid(dc_resp_valid),
        .resp_rdata(dc_resp_rdata),
        .resp_error(dc_resp_error),
        .sb_empty  (dc_sb_empty),
        .flushed   (dc_flushed),
        .clean_done(dc_clean_done),
        .wb_error  (dc_wb_error),
        .fabric    (cache_bus),
        .coherent  (coherent)
    );

    // Wait for both D-cache dirty writeback cleanup AND any in-flight I-cache refill!
    assign flushed = halted && dc_flushed && !ic_busy;
endmodule
`endif
