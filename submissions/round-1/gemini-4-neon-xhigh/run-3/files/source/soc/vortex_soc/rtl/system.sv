`include "tile_selection.vh"
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"
`include "mmio_if.vh"
`include "cache_fabric_if.vh"
`include "datapath_report_if.vh"
`include "vortex_bus_pkg.vh"
`include "vortex_bus_if.vh"

// Vortex SoC top-level assembly matching Prism's system port contract.
// Connects vortex_cpu_core (CPU) directly to 4-bank 256-bit vortex_ram (RAM)
// while keeping Prism's reset sequencer, mmio_cdc, soc_peripherals, boot_rom,
// ROM restart overlay, test_port and debug RAM port 100% compatible.
module system #(
    parameter int NUM_HARTS = `PRISM_NUM_HARTS,
    parameter logic [31:0] RESET_PC = memory_map_pkg::BOOT_ROM_BASE,
    parameter string MEM_INIT_FILE = "meminit.mem",
    parameter string BOOT_ROM_INIT_FILE = "",
    parameter bit ENABLE_MMIO = 0,
    parameter bit ENABLE_SERIAL = 1,
    parameter bit ASYNC_PERIPHERALS = 0,
    parameter logic [NUM_HARTS-1:0] ASYNC_TILES = '0,
    parameter int RAM_LAT = 1,
    parameter bit ENABLE_APP_RESTART = 0,
    parameter bit SEPARATE_BOARD_RESET = 0
) (
    input logic clk,
    input logic n_rst,
    input tri0 peripheral_clk,
    input tri0 peripheral_n_rst,
    input tri0 [NUM_HARTS-1:0] tile_clk,
    input tri0 [NUM_HARTS-1:0] tile_n_rst,
    input tri0 board_n_rst,
    memory_port_if.target test_port,
    output logic halted,
    input logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input logic dbg_write,
    input logic [31:0] dbg_data_in,
    output logic [31:0] dbg_data_out,
    mmio_if.host mmio,
`include "memory_ports.vh"
`include "soc_ports.vh"
    input tri0 soft_irq,
    input tri0 timer_irq,
    input tri0 external_irq,
    input tri0 RESTART_APPLICATION
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    logic peripheral_timer_irq;
    logic peripheral_external_irq;
    logic [NUM_HARTS-1:0] peripheral_software_irq;
    logic [NUM_HARTS-1:0] core_software_irq;
    logic core_timer_irq;
    logic core_external_irq;

    // ROM restart overlay (at ROM + 0x40)
    localparam logic [31:0] RESTART_PC = memory_map_pkg::BOOT_ROM_BASE + 32'h40;
    localparam logic [31:0] RESTART_LUI = ((RESTART_PC + 32'h800) & 32'hfffff000) | 32'h000002b7;
    localparam logic [31:0] RESTART_JALR = {RESTART_PC[11:0], 5'd5, 3'b000, 5'd0, 7'b1100111};
    logic restart_redirect_active;
    logic restart_response_selected;
    logic [NUM_HARTS-1:0] restart_entry_fetched;

    logic soc_reset_request;
    logic reset_acknowledge;
    logic reset_active;
    logic cpu_hold;
    logic cpu_n_rst;
    logic fabric_n_rst;
    logic bus_n_rst;
    logic ram_n_rst;
    logic rom_n_rst;
    logic device_n_rst;
    localparam int PERIPHERAL_PORTS = `PRISM_PERIPHERAL_PORTS;
    localparam int EXEMPT_WORDS = `PRISM_EXEMPT_WORDS;
    logic [EXEMPT_WORDS-1:0][31:0] watchdog_exempt;
    logic [EXEMPT_WORDS-1:0][31:0] exempt_snapshot;
    logic [PERIPHERAL_PORTS+4:0] reset_observed;
    logic [PERIPHERAL_PORTS+4:0] reset_released;

    logic [0:0] cpu_observed;
    logic [0:0] cpu_released;
    wire device_clk = ASYNC_PERIPHERALS ? peripheral_clk : clk;
    wire peripheral_input_n_rst = ASYNC_PERIPHERALS ? peripheral_n_rst : n_rst;
    wire cause_n_rst = SEPARATE_BOARD_RESET ? board_n_rst : peripheral_input_n_rst;
    wire sequence_n_rst = cause_n_rst && n_rst && peripheral_input_n_rst;

    soc_reset_controller #(
        .BLOCKS       (PERIPHERAL_PORTS + 5),
        .CPU_BLOCKS   (1),
        .EXEMPT_WORDS (EXEMPT_WORDS)
    ) soc_reset (
        .clk             (device_clk),
        .board_n_rst     (sequence_n_rst),
        .request         (soc_reset_request),
        .exempt          (watchdog_exempt),
        .observed        (reset_observed),
        .released        (reset_released),
        .cpu_observed    (cpu_observed),
        .cpu_released    (cpu_released),
        .exempt_snapshot (exempt_snapshot),
        .reset_active    (reset_active),
        .cpu_hold        (cpu_hold),
        .acknowledge     (reset_acknowledge)
    );

    soc_reset_leaf tile_reset (
        .clk(clk), .source_n_rst(n_rst), .board_n_rst(cause_n_rst), .hold_reset(cpu_hold),
        .n_rst(cpu_n_rst), .observed(cpu_observed[0]), .released(cpu_released[0])
    );
    soc_reset_leaf fabric_reset (
        .clk(clk), .source_n_rst(n_rst), .board_n_rst(cause_n_rst), .hold_reset(reset_active),
        .n_rst(fabric_n_rst), .observed(reset_observed[PERIPHERAL_PORTS]),
        .released(reset_released[PERIPHERAL_PORTS])
    );
    soc_reset_leaf bus_reset (
        .clk(clk), .source_n_rst(n_rst), .board_n_rst(cause_n_rst), .hold_reset(reset_active),
        .n_rst(bus_n_rst), .observed(reset_observed[PERIPHERAL_PORTS+1]),
        .released(reset_released[PERIPHERAL_PORTS+1])
    );
    soc_reset_leaf ram_reset (
        .clk(clk), .source_n_rst(n_rst), .board_n_rst(cause_n_rst), .hold_reset(reset_active),
        .n_rst(ram_n_rst), .observed(reset_observed[PERIPHERAL_PORTS+2]),
        .released(reset_released[PERIPHERAL_PORTS+2])
    );
    soc_reset_leaf rom_reset (
        .clk(clk), .source_n_rst(n_rst), .board_n_rst(cause_n_rst), .hold_reset(reset_active),
        .n_rst(rom_n_rst), .observed(reset_observed[PERIPHERAL_PORTS+3]),
        .released(reset_released[PERIPHERAL_PORTS+3])
    );
    soc_reset_leaf transport_reset (
        .clk(device_clk), .source_n_rst(peripheral_input_n_rst), .board_n_rst(cause_n_rst),
        .hold_reset(reset_active), .n_rst(device_n_rst),
        .observed(reset_observed[PERIPHERAL_PORTS+4]), .released(reset_released[PERIPHERAL_PORTS+4])
    );

    // Synchronize retained peripheral IRQ levels into clk domain when ASYNC_PERIPHERALS=1
    if (ASYNC_PERIPHERALS) begin : interrupt_crossing
        (* ASYNC_REG = "TRUE" *) logic [1:0] timer_sync;
        (* ASYNC_REG = "TRUE" *) logic [1:0] external_sync;
        (* ASYNC_REG = "TRUE" *) logic [NUM_HARTS-1:0] software_meta;
        (* ASYNC_REG = "TRUE" *) logic [NUM_HARTS-1:0] software_sync;

        always_ff @(posedge clk or negedge cpu_n_rst) begin
            if (!cpu_n_rst) begin
                timer_sync    <= 2'b00;
                external_sync <= 2'b00;
                software_meta <= '0;
                software_sync <= '0;
            end
            else begin
                timer_sync    <= {timer_sync[0], peripheral_timer_irq};
                external_sync <= {external_sync[0], peripheral_external_irq};
                software_meta <= peripheral_software_irq;
                software_sync <= software_meta;
            end
        end

        assign core_timer_irq    = timer_irq | timer_sync[1];
        assign core_external_irq = external_irq | external_sync[1];
        assign core_software_irq = {NUM_HARTS{soft_irq}} | software_sync;
    end
    else begin : same_clock_interrupts
        assign core_timer_irq    = timer_irq | peripheral_timer_irq;
        assign core_external_irq = external_irq | peripheral_external_irq;
        assign core_software_irq = {NUM_HARTS{soft_irq}} | peripheral_software_irq;
    end

    memory_port_if     ramif(), physical_ramif(), romif(), rom_storageif();
    vortex_ram_bank_if direct_ram_banks[2]();
    mmio_if            cpu_mmio(), peripherals();

    if (ASYNC_PERIPHERALS) begin : peripheral_crossing
        mmio_cdc bridge (
            .cpu              (cpu_mmio),
            .peripheral_clk   (peripheral_clk),
            .peripheral_n_rst (device_n_rst),
            .peripheral       (peripherals)
        );
    end
    else begin : same_clock_peripherals
        assign peripherals.clk         = cpu_mmio.clk;
        assign peripherals.n_rst       = device_n_rst;
        assign peripherals.valid       = cpu_mmio.valid;
        assign peripherals.write       = cpu_mmio.write;
        assign peripherals.address     = cpu_mmio.address;
        assign peripherals.write_data  = cpu_mmio.write_data;
        assign peripherals.byte_enable = cpu_mmio.byte_enable;
        assign cpu_mmio.ready          = peripherals.ready;
        assign cpu_mmio.error          = peripherals.error;
        assign cpu_mmio.read_data      = peripherals.read_data;
    end

    localparam int NUM_MASTERS  = `PRISM_NUM_MASTERS;
    localparam int MASTER_PORTS = (NUM_MASTERS > 0) ? NUM_MASTERS : 1;
    mmio_if master_requests[MASTER_PORTS]();
    mmio_if masters[MASTER_PORTS]();

    for (genvar m = 0; m < MASTER_PORTS; m++) begin : master_ports
        assign masters[m].clk            = clk;
        assign masters[m].n_rst          = fabric_n_rst;
        assign masters[m].valid          = 1'b0;
        assign masters[m].write          = 1'b0;
        assign masters[m].address        = '0;
        assign masters[m].write_data     = '0;
        assign masters[m].byte_enable    = '0;
        assign master_requests[m].ready  = 1'b0;
        assign master_requests[m].error  = 1'b0;
        assign master_requests[m].read_data = '0;
    end

    soc_peripherals #(
        .NUM_HARTS       (NUM_HARTS),
        .ENABLE_SERIAL   (ENABLE_SERIAL),
        .ENABLE_EXTERNAL (ENABLE_MMIO)
    ) serial (
        .machine_software_irq (peripheral_software_irq),
        .board_n_rst          (cause_n_rst),
        .source_n_rst         (peripheral_input_n_rst),
        .reset_active         (reset_active),
        .reset_acknowledge    (reset_acknowledge),
        .exempt_snapshot      (exempt_snapshot),
        .watchdog_exempt      (watchdog_exempt),
        .reset_observed       (reset_observed[PERIPHERAL_PORTS-1:0]),
        .reset_released       (reset_released[PERIPHERAL_PORTS-1:0]),
        .soc_reset_request    (soc_reset_request),
        .machine_timer_irq    (peripheral_timer_irq),
        .machine_external_irq (peripheral_external_irq),
`include "soc_connections.vh"
        .bus                  (peripherals),
        .external_bus         (mmio),
        .masters              (master_requests)
    );

    vortex_cpu_core #(
        .NUM_HARTS   (NUM_HARTS),
        .RESET_PC    (RESET_PC),
        .NUM_MASTERS (NUM_MASTERS),
        .DIRECT_RAM  (1)
    ) CPU (
        .clk                 (clk),
        .n_rst               (cpu_n_rst),
        .fabric_n_rst        (fabric_n_rst),
        .tile_clk            ({NUM_HARTS{clk}}),
        .tile_n_rst          ({NUM_HARTS{cpu_n_rst}}),
        .halt                (halted),
        .ramif               (ramif),
        .ram_banks           (direct_ram_banks),
        .masters             (masters),
        .soft_irq            (core_software_irq),
        .timer_irq           ({NUM_HARTS{core_timer_irq}}),
        .external_irq        ({NUM_HARTS{core_external_irq}}),
        .watch_fetch_address (RESTART_PC),
        .watch_fetched       (restart_entry_fetched)
    );

    `PRISM_RAM_MODULE #(
        .MEM_INIT_FILE (MEM_INIT_FILE),
        .LAT           (RAM_LAT)
    ) RAM (
        .clk          (clk),
        .n_rst        (ram_n_rst),
        .ramif        (physical_ramif),
        .banks        (direct_ram_banks),
        .dbg_addr     (dbg_addr),
        .dbg_write    (dbg_write),
        .dbg_data_in  (dbg_data_in),
        .dbg_data_out (dbg_data_out)
    );

    if (`PRISM_HAS_RESET_SOURCE || ENABLE_APP_RESTART) begin : watchdog_application_restart
        (* ASYNC_REG = "TRUE" *) logic [1:0] request_sync;
        (* ASYNC_REG = "TRUE" *) logic [1:0] hold_sync;
        logic [NUM_HARTS-1:0] restart_pending;
        assign restart_redirect_active = |restart_pending;

        always_ff @(posedge clk or negedge cause_n_rst) begin
            if (!cause_n_rst) begin
                request_sync    <= 2'b00;
                hold_sync       <= 2'b00;
                restart_pending <= '0;
            end
            else begin
                request_sync <= {request_sync[0], soc_reset_request};
                hold_sync    <= {hold_sync[0], cpu_hold};
                if (request_sync[1]) begin
                    restart_pending <= '1;
                end
                else if (|restart_entry_fetched) begin
                    restart_pending <= restart_pending & ~restart_entry_fetched;
                end
                else if (hold_sync[1] && !restart_redirect_active) begin
                    restart_pending <= {NUM_HARTS{RESTART_APPLICATION}};
                end
            end
        end
    end
    else begin : no_application_restart
        always_comb begin
            restart_redirect_active = 1'b0;
        end
    end

    assign rom_storageif.valid       = romif.valid;
    assign rom_storageif.operation   = romif.operation;
    assign rom_storageif.address     = romif.address;
    assign rom_storageif.write_data  = romif.write_data;
    assign rom_storageif.byte_enable = romif.byte_enable;
    assign romif.complete            = rom_storageif.complete;
    assign romif.error               = rom_storageif.error;

    assign restart_response_selected = restart_redirect_active &&
                                       romif.valid && (romif.address == 32'd0);
    assign romif.read_data           = restart_response_selected ?
                                       {RESTART_JALR, RESTART_LUI} : rom_storageif.read_data;

    `PRISM_ROM_MODULE #(.INIT_FILE(BOOT_ROM_INIT_FILE)) ROM (
        .clk   (clk),
        .n_rst (rom_n_rst),
        .ramif (rom_storageif)
    );

    `PRISM_SYSTEM_BUS_MODULE #(
        .ENABLE_MMIO (ENABLE_MMIO || `PRISM_INTERNAL_MMIO_ENABLED)
    ) bus (
        .clk            (clk),
        .n_rst          (bus_n_rst),
        .fabric         (ramif),
        .physical_ramif (physical_ramif),
        .romif          (romif),
        .test_port      (test_port),
        .mmio           (cpu_mmio)
    );
endmodule
