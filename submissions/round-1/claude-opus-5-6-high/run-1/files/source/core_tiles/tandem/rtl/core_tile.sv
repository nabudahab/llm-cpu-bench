`include "tile_selection.vh"
`include "core_uarch_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "tandem_pkg.vh"

// Tandem hart as a Prism tile. Instructions and data in RAM use this hart's
// RAM copy through the hart_* signals of coherent (coherent_bus_if.vh). The
// instruction channel of cache_bus reads ROM and the data channel accesses
// devices, so no cacheable beat reaches the fabric and every snoop misses.
// clk and asynchronous active-low n_rst are shared with the RAM and the fabric;
// release the RAM first. Drive the interrupt levels synchronous to clk.
module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = CORE_ID,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if cache_bus,
    coherent_bus_if.cache coherent,
    datapath_report_if.producer report,
    output logic halted,
    output logic flushed,
    input tri0 soft_irq,
    input tri0 timer_irq,
    input tri0 external_irq
);
    logic [31:3] rom_address;
    logic [31:0] device_address;
    logic [31:0] device_write_data;
    logic [3:0] device_mask;
    logic device_request;
    logic device_write;
    logic waiting_masked;
    logic stores_empty;
    tandem_core #(
        .RESET_PC(RESET_PC), .HART_ID(HART_ID), .EXTENSIONS(EXTENSIONS),
        .RAM_BASE(memory_map_pkg::RAM_BASE), .RAM_BYTES(32'(soc_config_pkg::RAM_BYTES)),
        .ROM_BASE(memory_map_pkg::BOOT_ROM_BASE), .ROM_BYTES(32'(soc_config_pkg::BOOT_ROM_BYTES))
    ) core (
        .clk(clk), .n_rst(n_rst),
        .ram_address(coherent.hart_read_address), .ram_read(coherent.hart_read), .ram_data(coherent.hart_read_data),
        .store(coherent.hart_store), .landed(coherent.hart_landed), .landed_failed(coherent.hart_landed_failed),
        .rom_request(cache_bus.instruction_read), .rom_address(rom_address),
        .rom_ack(cache_bus.instruction_read && !cache_bus.instruction_wait),
        .rom_error(cache_bus.instruction_error), .rom_data(cache_bus.instruction_data),
        .device_request(device_request), .device_write(device_write), .device_address(device_address),
        .device_write_data(device_write_data), .device_mask(device_mask),
        .device_ack(device_request && !cache_bus.data_wait), .device_error(cache_bus.data_error),
        .device_read_data(device_address[2] ? cache_bus.data_read_data[63:32] : cache_bus.data_read_data[31:0]),
        .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .waiting_masked(waiting_masked), .stores_empty(stores_empty)
    );

    assign cache_bus.instruction_address = {rom_address, 3'b000};
    assign cache_bus.data_read = device_request && !device_write;
    assign cache_bus.data_write = device_request && device_write;
    assign cache_bus.data_address = {device_address[31:3], 3'b000};
    assign cache_bus.data_write_data = {2{device_write_data}};
    assign cache_bus.data_mask = device_address[2] ? {device_mask, 4'b0000} : {4'b0000, device_mask};

    assign coherent.request = coherence_pkg::COHERENT_NONE;
    assign coherent.snoop_response = coherence_pkg::SNOOP_MISS;
    assign coherent.snoop_line = '0;
    assign coherent.lock = 1'b0;
    assign coherent.lock_address = '0;

    // This tile publishes no retirement records.
    assign report.retired = '0;

`ifdef SYNTHESIS
    assign halted = 1'b0;
`else
    // +FINISH_ON_WFI turns a WFI that no enabled interrupt can end into a final
    // stop. The system unit reaches it with the pipeline empty.
    bit finish_on_wfi;
    initial begin
        finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            halted <= 1'b0;
        end
        else if (finish_on_wfi && waiting_masked) begin
            halted <= 1'b1;
        end
    end
`endif
    assign flushed = halted && stores_empty && !cache_bus.instruction_read && !device_request;
endmodule
