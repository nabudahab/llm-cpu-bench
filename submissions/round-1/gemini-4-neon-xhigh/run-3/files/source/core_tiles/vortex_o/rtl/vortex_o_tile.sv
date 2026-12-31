`include "core_uarch_pkg.vh"
`include "datapath_report_if.vh"
`include "vortex_bus_pkg.vh"
`include "vortex_bus_if.vh"

// Complete Vortex-O Out-of-Order Superscalar Tile for Hart 0:
//   vortex_o_core + 32 KiB 2-way vortex_icache + 64 KiB 4-way True Dual-Port
//   vortex_dcache + vortex_tile_arb connected to the 256-bit 4-bank directory fabric.
module vortex_o_tile #(
    parameter int          CORE_ID    = 0,
    parameter logic [31:0] RESET_PC   = 32'h0000_0000,
    parameter logic [31:0] HART_ID    = CORE_ID,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS,
    parameter int          IC_SETS    = 512,
    parameter int          IC_WAYS    = 2,
    parameter int          DC_SETS    = 512,
    parameter int          DC_WAYS    = 4
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 soft_irq,
    input  logic                 timer_irq,
    input  logic                 external_irq,
    vortex_tile_bus_if.tile      vbus,
    vortex_fpu_if.tile           fpu,
    datapath_report_if.producer  report,
    output logic                 halted,
    output logic                 flushed
);
    import vortex_pkg::*;
    import vortex_bus_pkg::*;

    // Vortex-O uses the cluster-shared FPU via client 0's zero-latency direct port.
    assign fpu.req_direct = 1'b1;

    logic         ic_req_valid;
    logic [31:0]  ic_req_pc;
    logic         ic_stall;
    logic         ic_flush;
    logic         ic_inv_all;
    logic         ic_req_ready;
    logic         ic_resp_valid;
    logic [31:0]  ic_resp_pc;
    logic [127:0] ic_resp_data;
    logic [3:0]   ic_resp_halfwords;
    logic         ic_resp_err;
    logic         ic_busy;

    logic         ic_bus_req_valid;
    logic [31:0]  ic_bus_req_addr;
    logic         ic_bus_resp_valid;
    logic [255:0] ic_bus_resp_data;
    logic         ic_bus_resp_err;

    logic         dc_req_valid;
    lsu_op_t      dc_req_op;
    lsu_size_t    dc_req_size;
    logic         dc_req_unsigned;
    amo_op_t      dc_req_amo_op;
    logic [31:0]  dc_req_addr;
    logic [63:0]  dc_req_wdata;
    logic         dc_fence;
    logic         dc_fence_clean;
    logic         dc_halt;
    logic         dc_lr_clear;
    logic         dc_req_ready;
    logic         dc_resp_valid;
    logic [63:0]  dc_resp_rdata;
    logic         dc_resp_error;
    logic         dc_fence_done;
    logic         dc_flushed;

    logic         dc_bus_req_valid;
    vreq_op_t     dc_bus_req_op;
    logic [31:0]  dc_bus_req_addr;
    logic [255:0] dc_bus_req_wdata;
    logic [7:0]   dc_bus_req_mask;
    logic         dc_bus_resp_valid;
    logic [255:0] dc_bus_resp_data;
    logic         dc_bus_resp_shared;
    logic         dc_bus_resp_refill;
    logic         dc_bus_resp_err;

    logic         dc_sn_valid;
    vsnoop_cmd_t  dc_sn_cmd;
    logic [31:0]  dc_sn_addr;
    logic         dc_sn_ack;
    logic         dc_sn_dirty;
    logic [255:0] dc_sn_data;

    datapath_report_pkg::retirement_t core_retired;

    vortex_o_core #(
        .RESET_PC   (RESET_PC),
        .HART_ID    (HART_ID),
        .EXTENSIONS (EXTENSIONS)
    ) u_core (
        .clk               (clk),
        .n_rst             (n_rst),
        .soft_irq          (soft_irq),
        .timer_irq         (timer_irq),
        .external_irq      (external_irq),
        .ic_req_valid      (ic_req_valid),
        .ic_req_pc         (ic_req_pc),
        .ic_stall          (ic_stall),
        .ic_flush          (ic_flush),
        .ic_inv_all        (ic_inv_all),
        .ic_req_ready      (ic_req_ready),
        .ic_resp_valid     (ic_resp_valid),
        .ic_resp_pc        (ic_resp_pc),
        .ic_resp_data      (ic_resp_data),
        .ic_resp_halfwords (ic_resp_halfwords),
        .ic_resp_err       (ic_resp_err),
        .dc_req_valid      (dc_req_valid),
        .dc_req_op         (dc_req_op),
        .dc_req_size       (dc_req_size),
        .dc_req_unsigned   (dc_req_unsigned),
        .dc_req_amo_op     (dc_req_amo_op),
        .dc_req_addr       (dc_req_addr),
        .dc_req_wdata      (dc_req_wdata),
        .dc_fence          (dc_fence),
        .dc_fence_clean    (dc_fence_clean),
        .dc_halt           (dc_halt),
        .dc_lr_clear       (dc_lr_clear),
        .dc_req_ready      (dc_req_ready),
        .dc_resp_valid     (dc_resp_valid),
        .dc_resp_rdata     (dc_resp_rdata),
        .dc_resp_error     (dc_resp_error),
        .dc_fence_done     (dc_fence_done),
        .fpu_req_valid        (fpu.req_valid),
        .fpu_req_flush        (fpu.req_flush),
        .fpu_req_fdiv_reserve (fpu.req_fdiv_reserve),
        .fpu_req_kind         (fpu.req_kind),
        .fpu_req_subop        (fpu.req_subop),
        .fpu_req_double       (fpu.req_double),
        .fpu_req_rm           (fpu.req_rm),
        .fpu_req_fs1          (fpu.req_fs1),
        .fpu_req_fs2          (fpu.req_fs2),
        .fpu_req_fs3          (fpu.req_fs3),
        .fpu_req_rs1          (fpu.req_rs1),
        .fpu_cvt_fp           (fpu.cvt_fp),
        .fpu_cvt_int          (fpu.cvt_int),
        .fpu_cvt_fflags       (fpu.cvt_fflags),
        .fpu_f32_fp           (fpu.f32_fp),
        .fpu_f32_fflags       (fpu.f32_fflags),
        .fpu_f64_fp           (fpu.f64_fp),
        .fpu_f64_fflags       (fpu.f64_fflags),
        .fpu_fdiv_busy        (fpu.fdiv_busy),
        .fpu_fdiv_done        (fpu.fdiv_done),
        .fpu_fdiv_fp          (fpu.fdiv_fp),
        .fpu_fdiv_fflags      (fpu.fdiv_fflags),
        .halted            (halted),
        .retired           (core_retired)
    );

    vortex_icache #(
        .SETS (IC_SETS),
        .WAYS (IC_WAYS)
    ) u_icache (
        .clk                (clk),
        .n_rst              (n_rst),
        .cpu_req_valid      (ic_req_valid),
        .cpu_req_pc         (ic_req_pc),
        .cpu_stall          (ic_stall),
        .cpu_flush          (ic_flush),
        .inv_all            (ic_inv_all),
        .cpu_req_ready      (ic_req_ready),
        .cpu_resp_valid     (ic_resp_valid),
        .cpu_resp_pc        (ic_resp_pc),
        .cpu_resp_data      (ic_resp_data),
        .cpu_resp_halfwords (ic_resp_halfwords),
        .cpu_resp_err       (ic_resp_err),
        .busy               (ic_busy),
        .bus_req_valid      (ic_bus_req_valid),
        .bus_req_addr       (ic_bus_req_addr),
        .bus_resp_valid     (ic_bus_resp_valid),
        .bus_resp_data      (ic_bus_resp_data),
        .bus_resp_err       (ic_bus_resp_err)
    );

    vortex_dcache #(
        .SETS          (DC_SETS),
        .WAYS          (DC_WAYS),
        .SB_ENTRIES    (1),
        .NO_SB         (1'b1),
        .RAW_LOAD_RESP (1'b1),
        .NO_B2B_M1     (1'b1)
    ) u_dcache (
        .clk              (clk),
        .n_rst            (n_rst),
        .cpu_req_valid    (dc_req_valid),
        .cpu_req_op       (dc_req_op),
        .cpu_req_size     (dc_req_size),
        .cpu_req_unsigned (dc_req_unsigned),
        .cpu_req_amo_op   (dc_req_amo_op),
        .cpu_req_addr     (dc_req_addr),
        .cpu_req_wdata    (dc_req_wdata),
        .cpu_fence        (dc_fence),
        .cpu_fence_clean  (dc_fence_clean),
        .cpu_halt         (dc_halt),
        .cpu_lr_clear     (dc_lr_clear),
        .cpu_req_ready    (dc_req_ready),
        .cpu_resp_valid   (dc_resp_valid),
        .cpu_resp_rdata   (dc_resp_rdata),
        .cpu_resp_error   (dc_resp_error),
        .cpu_fence_done   (dc_fence_done),
        .cpu_flushed      (dc_flushed),
        .bus_req_valid    (dc_bus_req_valid),
        .bus_req_op       (dc_bus_req_op),
        .bus_req_addr     (dc_bus_req_addr),
        .bus_req_wdata    (dc_bus_req_wdata),
        .bus_req_mask     (dc_bus_req_mask),
        .bus_resp_valid   (dc_bus_resp_valid),
        .bus_resp_data    (dc_bus_resp_data),
        .bus_resp_shared  (dc_bus_resp_shared),
        .bus_resp_refill  (dc_bus_resp_refill),
        .bus_resp_error   (dc_bus_resp_err),
        .snoop_valid      (dc_sn_valid),
        .snoop_cmd        (dc_sn_cmd),
        .snoop_addr       (dc_sn_addr),
        .snoop_ack        (dc_sn_ack),
        .snoop_dirty      (dc_sn_dirty),
        .snoop_data       (dc_sn_data)
    );

    vortex_tile_arb u_arb (
        .clk            (clk),
        .n_rst          (n_rst),
        .ic_req_valid   (ic_bus_req_valid),
        .ic_req_addr    (ic_bus_req_addr),
        .ic_resp_valid  (ic_bus_resp_valid),
        .ic_resp_data   (ic_bus_resp_data),
        .ic_resp_err    (ic_bus_resp_err),
        .dc_req_valid   (dc_bus_req_valid),
        .dc_req_op      (dc_bus_req_op),
        .dc_req_addr    (dc_bus_req_addr),
        .dc_req_wdata   (dc_bus_req_wdata),
        .dc_req_mask    (dc_bus_req_mask),
        .dc_resp_valid  (dc_bus_resp_valid),
        .dc_resp_data   (dc_bus_resp_data),
        .dc_resp_shared (dc_bus_resp_shared),
        .dc_resp_refill (dc_bus_resp_refill),
        .dc_resp_err    (dc_bus_resp_err),
        .dc_snoop_valid (dc_sn_valid),
        .dc_snoop_cmd   (dc_sn_cmd),
        .dc_snoop_addr  (dc_sn_addr),
        .dc_snoop_ack   (dc_sn_ack),
        .dc_snoop_dirty (dc_sn_dirty),
        .dc_snoop_data  (dc_sn_data),
        .vbus           (vbus)
    );

    // Wait for D$ dirty flush, in-flight bus ops, and (in sim) retirement FIFO drain
`ifndef SYNTHESIS
    assign flushed = dc_flushed && !ic_bus_req_valid && !vbus.req_valid &&
                     (u_core.sim_fifo_head == u_core.sim_fifo_tail) && !u_core.sim_ret_out.valid;
`else
    assign flushed = dc_flushed && !ic_bus_req_valid && !vbus.req_valid;
`endif

    always_comb begin
        report.retired    = '0;
        report.retired[0] = core_retired;
    end
endmodule
