`include "core_uarch_pkg.vh"
`include "tandem_pkg.vh"
`include "coherence_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_map_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Connects tandem_core to the SoC. RAM accesses use the tile's own copy
// through the mirror signals of coherent (coherent_bus_if.vh, mirrored
// memory); cache_bus carries ROM and device accesses. clk also clocks the RAM,
// and n_rst is asynchronous, active-low and shared with it. IRQ inputs are
// synchronous to clk.
module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = CORE_ID
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if cache_bus,
    coherent_bus_if coherent,
    datapath_report_if.producer report,
    // halted latches when the simulation stop on masked WFI is detected;
    // flushed rises once this hart's stores are in every copy.
    output logic halted,
    output logic flushed,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq
);
    localparam int ADDRESS_W = tandem_pkg::PC_W - 2; // 64-bit words
    logic [ADDRESS_W-1:0] load_address;
    logic [ADDRESS_W-1:0] store_address;
    logic [ADDRESS_W-1:0] fill_address;
    logic store_valid;
    logic [63:0] store_data;
    logic [7:0] store_mask;
    logic fill_valid;
    logic lock;
    coherence_pkg::mirror_response_t memory;
    assign memory = coherent.mirror_response;

    function automatic memory_bus_pkg::cache_beat_address_t beat_address(input logic [ADDRESS_W-1:0] index);
        logic [31:0] address;
        address = memory_map_pkg::RAM_BASE | {index, 3'b000};
        return address[31:3];
    endfunction

    always_comb begin
        coherent.mirror_request.load_address = beat_address(load_address);
        coherent.mirror_request.store_valid = store_valid;
        coherent.mirror_request.store_address = beat_address(store_address);
        coherent.mirror_request.store_data = store_data;
        coherent.mirror_request.store_mask = store_mask;
        coherent.mirror_request.fill_valid = fill_valid;
        coherent.mirror_request.fill_address = beat_address(fill_address);
        coherent.mirror_request.lock = lock;
    end
    assign coherent.request = coherence_pkg::COHERENT_NONE;
    assign coherent.snoop_response = coherence_pkg::SNOOP_MISS;
    assign coherent.snoop_line = '0;
    assign coherent.lock = 1'b0;
    assign coherent.lock_address = '0;

    tandem_core #(.RESET_PC(RESET_PC), .HART_ID(HART_ID), .EXTENSIONS(core_uarch_pkg::ISA_EXTENSIONS),
        .RAM_BYTES(soc_config_pkg::RAM_BYTES), .ROM_BYTES(soc_config_pkg::BOOT_ROM_BYTES)) core (
        .clk(clk), .n_rst(n_rst), .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .load_address(load_address), .load_data(memory.load_data), .store_valid(store_valid),
        .store_address(store_address), .store_data(store_data), .store_mask(store_mask),
        .store_ready(memory.store_ready), .store_landing(memory.store_landing), .fill_valid(fill_valid),
        .fill_address(fill_address), .fill_ready(memory.fill_ready), .fill_data_valid(memory.fill_data_valid),
        .fill_data(memory.fill_data), .lock(lock), .locked(memory.locked),
        .observed_write(memory.observed_write), .observed_address(memory.observed_address[ADDRESS_W+2:3]),
        .observed_mask(memory.observed_mask), .instruction_read(cache_bus.instruction_read),
        .instruction_address(cache_bus.instruction_address), .instruction_wait(cache_bus.instruction_wait),
        .instruction_data(cache_bus.instruction_data), .data_read(cache_bus.data_read),
        .data_write(cache_bus.data_write), .data_address(cache_bus.data_address),
        .data_write_data(cache_bus.data_write_data), .data_mask(cache_bus.data_mask),
        .data_wait(cache_bus.data_wait), .data_error(cache_bus.data_error),
        .data_read_data(cache_bus.data_read_data), .report(report), .halted(halted), .flushed(flushed)
    );
endmodule
