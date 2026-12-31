`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"
`include "hart_memory_pkg.vh"

// RAM component that gives every hart its own copy of RAM (hart_memory.sv).
// Harts read and store through the hart ports, which carry the hart_* signals
// of coherent_bus_if.vh. A beat on ramif reads or writes RAM in the global order
// of stores and completes four edges after presentation. The debug port reads
// zero and ignores writes. Asynchronous active-low n_rst drops stores in flight
// and preserves the contents.
module hart_ram #(
    parameter int HARTS = 1,
    parameter string MEM_INIT_FILE = "" // simulation loads it; hardware starts with undefined contents
) (
    input logic clk,
    input logic n_rst,
    memory_port_if.target ramif,
    input logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input logic dbg_write,
    input logic [31:0] dbg_data_in,
    output logic [31:0] dbg_data_out,
    input logic [HARTS-1:0] read,
    input logic [HARTS-1:0][17:3] read_address,
    output memory_bus_pkg::beat_t [HARTS-1:0] read_data,
    input hart_memory_pkg::hart_store_t [HARTS-1:0] store,
    output logic [HARTS-1:0] landed,
    output logic [HARTS-1:0] landed_failed
);
    localparam int BYTES = int'(soc_config_pkg::RAM_BYTES);

    if (BYTES > 262144) begin : unsupported_size
        $error("hart_ram holds at most 256 KiB");
    end

    hart_memory #(.HARTS(HARTS), .BYTES(BYTES)) memory (
        .clk(clk), .n_rst(n_rst), .read(read), .read_address(read_address), .read_data(read_data),
        .store(store), .landed(landed), .landed_failed(landed_failed),
        .beat_valid(ramif.valid), .beat_write(ramif.operation == memory_bus_pkg::MEMORY_WRITE),
        .beat_address(ramif.address[17:3]), .beat_mask(ramif.byte_enable), .beat_write_data(ramif.write_data),
        .beat_done(ramif.complete), .beat_read_data(ramif.read_data)
    );

    assign ramif.error = 1'b0;
    assign dbg_data_out = '0;

`ifndef SYNTHESIS
    // Simulation helpers inspect or update every copy.
    function automatic logic [31:0] inspect_word(input int unsigned word_address);
        return memory.storage[word_address >> 1][32*word_address[0]+:32];
    endfunction

    task automatic poke_word(input int unsigned word_address, input logic [31:0] value);
        memory.storage[word_address >> 1][32*word_address[0]+:32] = value;
    endtask

    task automatic load_image(input string path);
        logic [31:0] image [BYTES/4];
        $readmemh(path, image);
        for (int i = 0; i < BYTES / 4; i++) begin
            poke_word(i, image[i]);
        end
    endtask

    initial begin
        if (MEM_INIT_FILE != "") begin
            load_image(MEM_INIT_FILE);
        end
    end
`endif
endmodule
