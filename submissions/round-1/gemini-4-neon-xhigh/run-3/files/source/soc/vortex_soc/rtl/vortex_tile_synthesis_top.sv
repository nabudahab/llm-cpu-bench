`include "tile_selection.vh"
`include "datapath_report_if.vh"
`include "vortex_bus_if.vh"

// Flat-port synthesis wrapper around one Vortex tile.
module tile_synthesis_top #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 0
) (
    input  logic         clk,
    input  logic         n_rst,
    input  logic         soft_irq,
    input  logic         timer_irq,
    input  logic         external_irq,
    output logic         req_valid,
    output logic [2:0]   req_op,
    output logic [31:0]  req_addr,
    output logic [255:0] req_wdata,
    output logic [7:0]   req_mask,
    input  logic         resp_valid,
    input  logic [255:0] resp_data,
    input  logic         resp_shared,
    input  logic         resp_refill,
    input  logic         resp_error,
    input  logic         snoop_valid,
    input  logic [1:0]   snoop_cmd,
    input  logic [31:0]  snoop_addr,
    output logic         snoop_ack,
    output logic         snoop_dirty,
    output logic [255:0] snoop_data,
    output logic         halted,
    output logic         flushed
);
    vortex_tile_bus_if              vbus();
    vortex_fpu_if                   fpu();
    datapath_report_if #(.LANES(1)) report();

    assign fpu.req_ready   = 1'b0;
    assign fpu.resp_valid  = 1'b0;
    assign fpu.resp_fp     = 64'd0;
    assign fpu.resp_int    = 32'd0;
    assign fpu.resp_fflags = 5'd0;
    assign fpu.cvt_fp      = 64'd0;
    assign fpu.cvt_int     = 32'd0;
    assign fpu.cvt_fflags  = 5'd0;
    assign fpu.f32_fp      = 64'd0;
    assign fpu.f32_fflags  = 5'd0;
    assign fpu.f64_fp      = 64'd0;
    assign fpu.f64_fflags  = 5'd0;
    assign fpu.fdiv_busy   = 1'b0;
    assign fpu.fdiv_done   = 1'b0;
    assign fpu.fdiv_fp     = 64'd0;
    assign fpu.fdiv_fflags = 5'd0;

    assign req_valid        = vbus.req_valid;
    assign req_op           = vbus.req_op;
    assign req_addr         = vbus.req_addr;
    assign req_wdata        = vbus.req_wdata;
    assign req_mask         = vbus.req_mask;
    assign vbus.resp_valid  = resp_valid;
    assign vbus.resp_data   = resp_data;
    assign vbus.resp_shared = resp_shared;
    assign vbus.resp_refill = resp_refill;
    assign vbus.resp_error  = resp_error;
    assign vbus.snoop_valid = snoop_valid;
    assign vbus.snoop_cmd   = vortex_bus_pkg::vsnoop_cmd_t'(snoop_cmd);
    assign vbus.snoop_addr  = snoop_addr;
    assign snoop_ack        = vbus.snoop_ack;
    assign snoop_dirty      = vbus.snoop_dirty;
    assign snoop_data       = vbus.snoop_data;

    `PRISM_TILE_MODULE #(
        .CORE_ID  (CORE_ID),
        .HART_ID  (CORE_ID),
        .RESET_PC (RESET_PC)
    ) tile (
        .clk          (clk),
        .n_rst        (n_rst),
        .soft_irq     (soft_irq),
        .timer_irq    (timer_irq),
        .external_irq (external_irq),
        .vbus         (vbus),
        .fpu          (fpu),
        .report       (report),
        .halted       (halted),
        .flushed      (flushed)
    );
endmodule
