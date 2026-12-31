`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "shared_fpu_if.vh"

// Multi-tile Apex core wrapper connecting worker harts (HART_ID != 0) to the
// cluster-shared pipelined FPU hub while Hart 0 keeps its dedicated FPU.
module core_tile_shared #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 32'h0000_0000,
    parameter logic [31:0] HART_ID = CORE_ID,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 soft_irq,
    input  logic                 timer_irq,
    input  logic                 external_irq,
    cache_fabric_if              cache_bus,
    coherent_bus_if.cache        coherent,
    datapath_report_if.producer  report,
    shared_fpu_if.client         shared_fpu,
    output logic                 halted,
    output logic                 flushed
);
    if (EXTENSIONS != core_uarch_pkg::ISA_EXTENSIONS) begin : inconsistent_uarch
        $error("EXTENSIONS must match core_uarch_pkg::ISA_EXTENSIONS");
    end

    assign report.retired = '0;

    localparam bit IS_BIG           = (HART_ID == 32'd0);
    localparam bit TILE_DUAL_ISSUE  = IS_BIG;
    localparam bit TILE_COMPACT_FPU = 1'b0;
    localparam bit TILE_SHARED_FPU  = !IS_BIG;
    localparam int TILE_ICACHE_SETS = IS_BIG ? 128 : 64;
    localparam int TILE_DCACHE_SETS = IS_BIG ? 512 : 256;
    localparam int TILE_BTB_ENTRIES = IS_BIG ? 1024 : 256;
    localparam int TILE_GSHARE      = IS_BIG ? 4096 : 512;

    apex_core #(
        .RESET_PC(RESET_PC),
        .HART_ID(HART_ID),
        .DUAL_ISSUE(TILE_DUAL_ISSUE),
        .COMPACT_FPU(TILE_COMPACT_FPU),
        .SHARED_FPU(TILE_SHARED_FPU),
        .ICACHE_SETS(TILE_ICACHE_SETS),
        .DCACHE_SETS(TILE_DCACHE_SETS),
        .BTB_ENTRIES(TILE_BTB_ENTRIES),
        .GSHARE_ENTRIES(TILE_GSHARE)
    ) core (
        .clk(clk),
        .n_rst(n_rst),
        .soft_irq(soft_irq),
        .timer_irq(timer_irq),
        .external_irq(external_irq),
        .cache_bus(cache_bus),
        .coherent(coherent),
        .sfpu_req_valid(shared_fpu.req_valid),
        .sfpu_req_ready(shared_fpu.req_ready),
        .sfpu_req_op(shared_fpu.req_op),
        .sfpu_req_double(shared_fpu.req_double),
        .sfpu_req_rm(shared_fpu.req_rm),
        .sfpu_req_a(shared_fpu.req_a),
        .sfpu_req_b(shared_fpu.req_b),
        .sfpu_req_c(shared_fpu.req_c),
        .sfpu_req_int_a(shared_fpu.req_int_a),
        .sfpu_req_tag(shared_fpu.req_tag),
        .sfpu_resp_valid(shared_fpu.resp_valid),
        .sfpu_resp_to_fp(shared_fpu.resp_to_fp),
        .sfpu_resp_fp_data(shared_fpu.resp_fp_data),
        .sfpu_resp_int_data(shared_fpu.resp_int_data),
        .sfpu_resp_fflags(shared_fpu.resp_fflags),
        .sfpu_resp_tag(shared_fpu.resp_tag),
        .halted(halted),
        .flushed(flushed)
    );
endmodule
