`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Apex core tile wrapper conforming to Prism's tile port contract.
// Heterogeneous configuration:
//   - Hart 0 (Big): dual-issue superscalar, 5-stage pipelined FMA + dedicated
//     CVT/DivSqrt, 16 KiB I-cache, 32 KiB D-cache, 512-entry BTB, 2048-entry gshare.
//   - Harts 1..N (Worker): single-issue, compact unified iterative FPU,
//     4 KiB I-cache, 4 KiB D-cache, 128-entry BTB, 256-entry gshare.
module core_tile #(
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
    output logic                 halted,
    output logic                 flushed
);
    if (EXTENSIONS != core_uarch_pkg::ISA_EXTENSIONS) begin : inconsistent_uarch
        $error("EXTENSIONS must match core_uarch_pkg::ISA_EXTENSIONS");
    end

    assign report.retired = '0;

    localparam bit IS_BIG           = (HART_ID == 32'd0);
    localparam bit TILE_DUAL_ISSUE  = IS_BIG;
    localparam bit TILE_COMPACT_FPU = !IS_BIG;
    localparam int TILE_ICACHE_SETS = IS_BIG ? 256 : 64;
    localparam int TILE_DCACHE_SETS = IS_BIG ? 512 : 64;
    localparam int TILE_BTB_ENTRIES = IS_BIG ? 512 : 128;
    localparam int TILE_GSHARE      = IS_BIG ? 2048 : 256;

    apex_core #(
        .RESET_PC(RESET_PC),
        .HART_ID(HART_ID),
        .DUAL_ISSUE(TILE_DUAL_ISSUE),
        .COMPACT_FPU(TILE_COMPACT_FPU),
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
        .sfpu_req_valid(),
        .sfpu_req_ready(1'b0),
        .sfpu_req_op(),
        .sfpu_req_double(),
        .sfpu_req_rm(),
        .sfpu_req_a(),
        .sfpu_req_b(),
        .sfpu_req_c(),
        .sfpu_req_int_a(),
        .sfpu_req_tag(),
        .sfpu_resp_valid(1'b0),
        .sfpu_resp_to_fp(1'b0),
        .sfpu_resp_fp_data(64'd0),
        .sfpu_resp_int_data(32'd0),
        .sfpu_resp_fflags(5'd0),
        .sfpu_resp_tag(6'd0),
        .halted(halted),
        .flushed(flushed)
    );
endmodule
