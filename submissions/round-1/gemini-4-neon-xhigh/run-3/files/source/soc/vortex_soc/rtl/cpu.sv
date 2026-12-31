`include "tile_selection.vh"
`include "cache_fabric_if.vh"
`include "memory_port_if.vh"
`include "mmio_if.vh"
`include "datapath_report_if.vh"
`include "vortex_bus_pkg.vh"
`include "vortex_bus_if.vh"

// Internal Vortex CPU cluster + 2-bank 256-bit directory fabric.
// When DIRECT_RAM == 1 (inside vortex_soc system.sv), cacheable RAM requests go
// directly through ram_banks[2] to vortex_ram at 2 x 256 bits/cycle; ROM/MMIO/faults
// route over ramif to system_bus. When DIRECT_RAM == 0 (standalone cpu testbench),
// all requests route through ramif.
module vortex_cpu_core #(
    parameter int          NUM_HARTS   = 1,
    parameter logic [31:0] RESET_PC    = 0,
    parameter int          NUM_MASTERS = 0,
    parameter bit          DIRECT_RAM  = 1,
    localparam int         MASTER_PORTS = (NUM_MASTERS > 0) ? NUM_MASTERS : 1
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 fabric_n_rst,
    input  logic [NUM_HARTS-1:0] tile_clk,
    input  logic [NUM_HARTS-1:0] tile_n_rst,
    output logic                 halt,
    memory_port_if.requester     ramif,
    vortex_ram_bank_if.requester ram_banks[2],
    mmio_if.device               masters[MASTER_PORTS],
    input  logic [NUM_HARTS-1:0] soft_irq,
    input  logic [NUM_HARTS-1:0] timer_irq,
    input  logic [NUM_HARTS-1:0] external_irq,
    input  logic [31:0]          watch_fetch_address,
    output logic [NUM_HARTS-1:0] watch_fetched
);
    vortex_tile_bus_if            vbus[NUM_HARTS]();
    vortex_fpu_if                 fpu_bus[NUM_HARTS]();
    // Observation tap for Prism system_tb_tile_array fetch counters
    cache_fabric_if               cache_bus[NUM_HARTS]();
    datapath_report_if #(.LANES(1)) reports[NUM_HARTS]();

    vortex_shared_fpu #(
        .NUM_CLIENTS (NUM_HARTS)
    ) u_shared_fpu (
        .clk     (clk),
        .n_rst   (n_rst),
        .clients (fpu_bus)
    );

    logic [NUM_HARTS-1:0]         halted;
    logic [NUM_HARTS-1:0]         flushed;
    logic [NUM_HARTS-1:0]         stopped;
    logic [NUM_HARTS-1:0]         ifetch_done;
    logic [31:0]                  ifetch_addr [NUM_HARTS];
    logic [NUM_HARTS-1:0]         ifetch_err;

    for (genvar h = 0; h < NUM_HARTS; h++) begin : hart_links
        assign stopped[h]       = halted[h] && flushed[h];
        assign watch_fetched[h] = ifetch_done[h] &&
                                  (ifetch_addr[h][31:5] == watch_fetch_address[31:5]);

        // Tap fetch completions onto cache_bus[h] for Prism's system_tb_tile_array monitor
        assign cache_bus[h].instruction_read    = ifetch_done[h];
        assign cache_bus[h].instruction_wait    = 1'b0;
        assign cache_bus[h].instruction_error   = ifetch_err[h];
        assign cache_bus[h].instruction_address = ifetch_addr[h];
        assign cache_bus[h].instruction_data    = '0;
        assign cache_bus[h].data_read           = 1'b0;
        assign cache_bus[h].data_write          = 1'b0;
        assign cache_bus[h].data_wait           = 1'b0;
        assign cache_bus[h].data_error          = 1'b0;
        assign cache_bus[h].data_address        = '0;
        assign cache_bus[h].data_write_data     = '0;
        assign cache_bus[h].data_read_data      = '0;
        assign cache_bus[h].data_mask           = '0;
    end

`ifdef PRISM_TILE_ARRAY
    `PRISM_TILE_CLUSTER_MODULE #(
        .NUM_HARTS (NUM_HARTS),
        .RESET_PC  (RESET_PC)
    ) cluster (
        .clk          ({NUM_HARTS{clk}}),
        .n_rst        ({NUM_HARTS{n_rst}}),
        .vbus         (vbus),
        .fpu_bus      (fpu_bus),
        .reports      (reports),
        .halted       (halted),
        .flushed      (flushed),
        .soft_irq     (soft_irq),
        .timer_irq    (timer_irq),
        .external_irq (external_irq)
    );
`else
    for (genvar h = 0; h < NUM_HARTS; h++) begin : harts
        `PRISM_TILE_MODULE #(
            .CORE_ID  (h),
            .HART_ID  (h),
            .RESET_PC (RESET_PC)
        ) tile (
            .clk          (clk),
            .n_rst        (n_rst),
            .soft_irq     (soft_irq[h]),
            .timer_irq    (timer_irq[h]),
            .external_irq (external_irq[h]),
            .vbus         (vbus[h]),
            .fpu          (fpu_bus[h]),
            .report       (reports[h]),
            .halted       (halted[h]),
            .flushed      (flushed[h])
        );
    end
`endif

    `PRISM_FABRIC_MODULE #(
        .NUM_TILES  (NUM_HARTS),
        .DIRECT_RAM (DIRECT_RAM)
    ) fabric (
        .clk         (clk),
        .n_rst       (fabric_n_rst),
        .tiles       (vbus),
        .ram_banks   (ram_banks),
        .ramif       (ramif),
        .ifetch_done (ifetch_done),
        .ifetch_addr (ifetch_addr),
        .ifetch_err  (ifetch_err)
    );

    for (genvar m = 0; m < MASTER_PORTS; m++) begin : unused_masters
        assign masters[m].ready     = 1'b0;
        assign masters[m].error     = 1'b0;
        assign masters[m].read_data = '0;
    end

    assign halt = &stopped;
endmodule

// Standard Prism cpu boundary wrapper (used standalone by system_tb_tile_array).
module cpu #(
    parameter int NUM_HARTS = 1,
    parameter logic [31:0] RESET_PC = 0,
    parameter int NUM_MASTERS = 0,
    parameter logic [NUM_HARTS-1:0] ASYNC_TILES = '0,
    localparam int MASTER_PORTS = (NUM_MASTERS > 0) ? NUM_MASTERS : 1
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 fabric_n_rst,
    input  logic [NUM_HARTS-1:0] tile_clk,
    input  logic [NUM_HARTS-1:0] tile_n_rst,
    output logic                 halt,
    memory_port_if.requester     ramif,
    mmio_if.device               masters[MASTER_PORTS],
    input  logic [NUM_HARTS-1:0] soft_irq,
    input  logic [NUM_HARTS-1:0] timer_irq,
    input  logic [NUM_HARTS-1:0] external_irq,
    input  logic [31:0]          watch_fetch_address,
    output logic [NUM_HARTS-1:0] watch_fetched
);
    vortex_ram_bank_if dummy_banks[2]();
    for (genvar b = 0; b < 2; b++) begin : g_dummy
        assign dummy_banks[b].rdata = '0;
    end

    // Mirror reports & cache_bus at top level of cpu for system_tb_tile_array probes
    cache_fabric_if                 cache_bus[NUM_HARTS]();
    datapath_report_if #(.LANES(1)) reports[NUM_HARTS]();

    vortex_cpu_core #(
        .NUM_HARTS   (NUM_HARTS),
        .RESET_PC    (RESET_PC),
        .NUM_MASTERS (NUM_MASTERS),
        .DIRECT_RAM  (0)
    ) core_inst (
        .clk                 (clk),
        .n_rst               (n_rst),
        .fabric_n_rst        (fabric_n_rst),
        .tile_clk            (tile_clk),
        .tile_n_rst          (tile_n_rst),
        .halt                (halt),
        .ramif               (ramif),
        .ram_banks           (dummy_banks),
        .masters             (masters),
        .soft_irq            (soft_irq),
        .timer_irq           (timer_irq),
        .external_irq        (external_irq),
        .watch_fetch_address (watch_fetch_address),
        .watch_fetched       (watch_fetched)
    );

    for (genvar h = 0; h < NUM_HARTS; h++) begin : g_probe_alias
        assign reports[h].retired               = core_inst.reports[h].retired;
        assign cache_bus[h].instruction_read    = core_inst.cache_bus[h].instruction_read;
        assign cache_bus[h].instruction_wait    = core_inst.cache_bus[h].instruction_wait;
        assign cache_bus[h].instruction_error   = core_inst.cache_bus[h].instruction_error;
        assign cache_bus[h].instruction_address = core_inst.cache_bus[h].instruction_address;
        assign cache_bus[h].instruction_data    = '0;
        assign cache_bus[h].data_read           = 1'b0;
        assign cache_bus[h].data_write          = 1'b0;
        assign cache_bus[h].data_wait           = 1'b0;
        assign cache_bus[h].data_error          = 1'b0;
        assign cache_bus[h].data_address        = '0;
        assign cache_bus[h].data_write_data     = '0;
        assign cache_bus[h].data_read_data      = '0;
        assign cache_bus[h].data_mask           = '0;
    end
endmodule
