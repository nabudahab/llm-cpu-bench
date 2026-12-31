// Entry storage of one hart's store queue: 32 entries, one write port on clk and one
// combinational read port.
module store_queue_ram #(
    parameter int WIDTH = 32
) (
    input logic clk,
    input logic write_enable,
    input logic [4:0] write_index,
    input logic [WIDTH-1:0] write_data,
    input logic [4:0] read_index,
    output logic [WIDTH-1:0] read_data
);
    (* ram_style = "distributed" *) logic [WIDTH-1:0] entries [32];

    always_ff @(posedge clk) begin
        if (write_enable) begin
            entries[write_index] <= write_data;
        end
    end
    assign read_data = entries[read_index];
endmodule
