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
// With READERS > 0, the parallel RAM fabric also drives one physical beat
// address per load port and one shared write. All use byte offsets into RAM.
// Each rising edge samples every read and commits store_mask lanes. loads
// returns the pre-write beats in the following cycle. The fabric forwards
// overlapping bytes and drives store_mask low in reset. Keep the blocking
// port read-only on RAM while the parallel writer runs.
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

    word_t [PORTS-1:0] load_address;
    beat_t [PORTS-1:0] loads;
    byte_mask_t store_mask;
    word_t store_address;
    beat_t store_data;

    modport requester (
        output load_address, store_mask, store_address, store_data,
        input loads,
        output valid, operation, address, byte_enable, write_data,
        input complete, error, read_data
    );

    modport target (
        input load_address, store_mask, store_address, store_data,
        output loads,
        input valid, operation, address, byte_enable, write_data,
        output complete, error, read_data
    );
endinterface
`endif
