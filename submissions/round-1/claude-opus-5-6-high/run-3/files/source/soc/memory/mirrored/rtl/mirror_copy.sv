// One complete copy of a mirrored RAM: 64-bit words, byte write lanes, a read
// port and a second port that reads or writes. Both ports are registered on
// clk. The second port returns the word from before its own write, and a read
// that meets a write to the same word on the same edge returns the old word.
//
// WORDS is split into a bank of up to 2^14 words, which fills block RAM
// without a depth multiplexer, and a second bank for the rest. The bank that
// an address does not select reads as zero, so an OR joins them.
module mirror_copy #(
    parameter int WORDS = 16384,
    parameter string INIT_FILE = "", // 32-bit entries, low half first
    localparam int ADDRESS_W = $clog2(WORDS)
) (
    input logic clk,
    input logic [ADDRESS_W-1:0] read_address,
    output logic [63:0] read_data,
    input logic [ADDRESS_W-1:0] port_address,
    input logic [7:0] port_write,
    input logic [63:0] port_write_data,
    output logic [63:0] port_read_data
);
    localparam int FIRST_WORDS = WORDS > 16384 ? 16384 : WORDS;
    localparam int SECOND_WORDS = WORDS - FIRST_WORDS;

    logic [63:0] first_read;
    logic [63:0] first_port_read;
    logic read_second;
    logic port_second;
    assign read_second = 32'(read_address) >= FIRST_WORDS;
    assign port_second = 32'(port_address) >= FIRST_WORDS;
    mirror_bank #(.WORDS(FIRST_WORDS), .INIT_FILE(INIT_FILE), .FIRST_ENTRY(0), .ENTRIES(2 * WORDS)) first (
        .clk(clk), .read_select(!read_second), .read_address(read_address[$clog2(FIRST_WORDS)-1:0]),
        .read_data(first_read), .port_select(!port_second), .port_address(port_address[$clog2(FIRST_WORDS)-1:0]),
        .port_write(port_write & {8{32'(port_address) < FIRST_WORDS}}),
        .port_write_data(port_write_data), .port_read_data(first_port_read)
    );

    if (SECOND_WORDS > 0) begin : extended
        logic [63:0] second_read;
        logic [63:0] second_port_read;
        mirror_bank #(.WORDS(SECOND_WORDS), .INIT_FILE(INIT_FILE), .FIRST_ENTRY(2 * FIRST_WORDS),
            .ENTRIES(2 * WORDS)) second (
            .clk(clk), .read_select(read_second), .read_address(read_address[$clog2(SECOND_WORDS)-1:0]),
            .read_data(second_read), .port_select(port_second), .port_address(port_address[$clog2(SECOND_WORDS)-1:0]),
            .port_write(port_write & {8{32'(port_address) >= FIRST_WORDS}}),
            .port_write_data(port_write_data), .port_read_data(second_port_read)
        );
        assign read_data = first_read | second_read;
        assign port_read_data = first_port_read | second_port_read;
    end
    else begin : single
        assign read_data = first_read;
        assign port_read_data = first_port_read;
    end
endmodule
