`ifndef MEMORY_PORT_IF_VH
`define MEMORY_PORT_IF_VH
`include "memory_bus_pkg.vh"
`include "riscv_pkg.vh"

// Blocking, in-order 64-bit port with one outstanding beat. Requester and
// target share clk and an asynchronous active-low reset outside this interface.
// The requester drives valid, operation, address, byte_enable and write_data.
// Keep all fields stable until the rising clk edge with valid && complete.
// Address is an 8-byte-aligned byte address. Byte b at address+b uses
// byte_enable[b] and data[8*b +: 8] for reads and writes.
// The target drives complete, error and read_data. Sample error at completion
// and use read_data on a successful read or fetch. Each completion ends one
// beat, including consecutive requests with identical fields.
// During reset the requester holds valid low. Reset may discard a response
// after a target side effect. Forward progress requires target completion.
// READERS > 0 adds independent, same-clock physical RAM ports between cpu
// and ram. The CPU supplies byte offsets. Each rising edge reads all beats
// at probe_offset before writing store_mask lanes at store_offset. The CPU
// forwards overlapping stores and keeps store_mask zero through reset.
// The system bus uses its ordinary channel for fetches and non-RAM data.
interface memory_port_if #(
    parameter int READERS = 0,
    localparam int PORTS = READERS > 0 ? READERS : 1
);
    import memory_bus_pkg::*;
    import riscv_pkg::*;

    logic valid;
    memory_operation_t operation;
    word_t address;
    byte_mask_t byte_enable;
    beat_t write_data;
    logic complete;
    logic error;
    beat_t read_data;

    word_t [PORTS-1:0] probe_offset;
    beat_t [PORTS-1:0] probe_data;
    word_t store_offset;
    beat_t store_data;
    byte_mask_t store_mask;

    modport requester (
        output valid, operation, address, byte_enable, write_data,
        input complete, error, read_data
    );

    modport target (
        input valid, operation, address, byte_enable, write_data,
        output complete, error, read_data
    );
endinterface
`endif
