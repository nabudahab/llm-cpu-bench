`include "cache_fabric_if.vh"
`include "datapath_report_if.vh"
`include "core_uarch_pkg.vh"

// Vela hart and its caches on the line port of cache_fabric_if.vh. clk is shared with
// the fabric; n_rst is an asynchronous active-low reset. RESET_PC selects the first
// fetch and HART_ID (default CORE_ID) supplies mhartid. IRQ levels are synchronous to
// clk. halted latches when +FINISH_ON_WFI meets a WFI with every interrupt disabled;
// flushed follows once the hart's stores are in RAM.
module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = CORE_ID
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.line_tile cache_bus,
    datapath_report_if.producer report,
    output logic halted,
    output logic flushed,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq
);
    import memory_bus_pkg::*;

    // The hart uses a synchronous reset, asserted and released on clk.
    (* ASYNC_REG = "TRUE" *) logic [1:0] reset_sync;
    logic rst;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reset_sync <= 2'b11;
        end
        else begin
            reset_sync <= {reset_sync[0], 1'b0};
        end
    end
    always_ff @(posedge clk) begin
        rst <= reset_sync[1];
    end

    logic fetch_request;
    logic [31:5] fetch_address;
    logic data_sample;
    logic data_request;
    line_kind_t data_kind;
    logic [4:0] data_function;
    logic [31:0] data_address;
    logic [63:0] data_payload;
    logic [7:0] data_mask;

    vela_core #(.HART_ID(HART_ID), .RESET_PC(RESET_PC)) core (
        .clk(clk), .rst(rst), .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .fetch_request(fetch_request), .fetch_address(fetch_address), .data_sample(data_sample), .data_request(data_request),
        .data_kind(data_kind), .data_function(data_function), .data_address(data_address),
        .data_payload(data_payload), .data_mask(data_mask), .store_push(cache_bus.store_push),
        .store_address(cache_bus.store_address), .store_data(cache_bus.store_data),
        .store_mask(cache_bus.store_mask), .store_credit(cache_bus.store_credit), .line_soon(cache_bus.line_soon),
        .line_valid(cache_bus.line_valid), .line_is_fetch(cache_bus.line_is_fetch),
        .line_error(cache_bus.line_error), .line_data(cache_bus.line_data),
        .invalidate_valid(cache_bus.invalidate_valid), .invalidate_line(cache_bus.invalidate_line),
        .halted(halted), .flushed(flushed)
    );

    // Requests are pulses inside the hart and stay up here until they complete.
    logic data_active;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            cache_bus.instruction_read <= 1'b0;
            data_active <= 1'b0;
        end
        else begin
            if (fetch_request) begin
                cache_bus.instruction_read <= 1'b1;
            end
            else if (!cache_bus.instruction_wait) begin
                cache_bus.instruction_read <= 1'b0;
            end
            if (data_request) begin
                data_active <= 1'b1;
            end
            else if (!cache_bus.data_wait) begin
                data_active <= 1'b0;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (fetch_request) begin
            cache_bus.instruction_address <= {fetch_address, 5'b0};
        end
        if (data_sample) begin
            cache_bus.line_kind <= data_kind;
            cache_bus.line_function <= data_function;
            cache_bus.data_address <= data_address;
            cache_bus.data_write_data <= data_payload;
            cache_bus.data_mask <= data_mask;
        end
    end
    assign cache_bus.data_write = data_active && cache_bus.line_kind inside {REQUEST_SC, REQUEST_AMO, REQUEST_BUS_WRITE};
    assign cache_bus.data_read = data_active && !cache_bus.data_write;

    assign report.retired = '0;
endmodule
