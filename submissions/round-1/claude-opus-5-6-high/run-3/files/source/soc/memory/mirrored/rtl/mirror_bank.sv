// Block-RAM bank of mirror_copy: WORDS 64-bit words in eight byte lanes with
// the port behavior described there. INIT_FILE holds ENTRIES 32-bit values;
// the bank starts at entry FIRST_ENTRY.
module mirror_bank #(
    parameter int WORDS = 16384,
    parameter string INIT_FILE = "",
    parameter int FIRST_ENTRY = 0,
    parameter int ENTRIES = 2 * WORDS,
    localparam int ADDRESS_W = $clog2(WORDS)
) (
    input logic clk,
    input logic read_select, // read_data is zero after an edge without it; likewise port_select
    input logic [ADDRESS_W-1:0] read_address,
    output logic [63:0] read_data,
    input logic port_select,
    input logic [ADDRESS_W-1:0] port_address,
    input logic [7:0] port_write,
    input logic [63:0] port_write_data,
    output logic [63:0] port_read_data
);
    for (genvar b = 0; b < 8; b++) begin : lanes
        (* ram_style = "block" *) logic [7:0] storage [WORDS];
        logic [7:0] read_q;
        logic [7:0] port_q;
        initial begin
            logic [31:0] image [ENTRIES];
            for (int i = 0; i < ENTRIES; i++) begin
                image[i] = '0;
            end
            if (INIT_FILE != "") begin
                $readmemh(INIT_FILE, image);
            end
            for (int w = 0; w < WORDS; w++) begin
                storage[w] = image[FIRST_ENTRY + 2 * w + b / 4][8*(b%4) +: 8];
            end
        end
        // Not always_ff, which would bar the initial block from writing storage.
        always @(posedge clk) begin
            if (!read_select) begin
                read_q <= '0;
            end
            else begin
                read_q <= storage[read_address];
            end
        end
        always @(posedge clk) begin
            if (port_write[b]) begin
                storage[port_address] <= port_write_data[8*b +: 8];
            end
            if (!port_select) begin
                port_q <= '0;
            end
            else begin
                port_q <= storage[port_address];
            end
        end
        assign read_data[8*b +: 8] = read_q;
        assign port_read_data[8*b +: 8] = port_q;
    end
endmodule
