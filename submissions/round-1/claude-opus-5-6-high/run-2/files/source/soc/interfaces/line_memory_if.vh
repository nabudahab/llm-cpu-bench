`ifndef LINE_MEMORY_IF_VH
`define LINE_MEMORY_IF_VH

// Pipelined RAM port of a line fabric: one 32-byte read and one write of up to eight
// bytes in every clk cycle, without backpressure. Addresses are offsets from the RAM
// base. The RAM samples both requests on a rising edge and drives read_data until the
// next one. A read that meets a write to the same bytes returns the old contents.
interface line_memory_if;
    logic read_enable;
    logic [31:5] read_line;
    logic [255:0] read_data;
    logic write_enable;
    logic [31:3] write_address;
    logic [63:0] write_data;
    logic [7:0] write_mask;

    modport requester (
        output read_enable, read_line, write_enable, write_address, write_data, write_mask,
        input read_data
    );

    modport target (
        input read_enable, read_line, write_enable, write_address, write_data, write_mask,
        output read_data
    );
endinterface
`endif
