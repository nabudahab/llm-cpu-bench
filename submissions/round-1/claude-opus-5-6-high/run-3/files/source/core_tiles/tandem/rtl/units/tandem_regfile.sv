// Register file with two write ports and asynchronous read ports, built from
// one distributed RAM per write port and read port. A flip-flop per register
// remembers which write port wrote it last. A read returns the value from
// before the clk edge that writes it. Write each register through at most one
// port per cycle. Registers start at zero; reset leaves them as they are.
//
// next_address is registered at each clk edge and selects read_data in the
// following cycle.
module tandem_regfile #(
    parameter int WIDTH = 32,
    parameter int READ_PORTS = 4
) (
    input logic clk,
    input logic [1:0] write,
    input logic [4:0] write_address [2],
    input logic [WIDTH-1:0] write_data [2],
    input logic [4:0] next_address [READ_PORTS],
    output logic [WIDTH-1:0] read_data [READ_PORTS]
);
    logic [31:0] last_writer;
    initial begin
        last_writer = '0;
    end
    always_ff @(posedge clk) begin
        for (int r = 0; r < 32; r++) begin
            if (write[1] && write_address[1] == 5'(r)) begin
                last_writer[r] <= 1'b1;
            end
            else if (write[0] && write_address[0] == 5'(r)) begin
                last_writer[r] <= 1'b0;
            end
        end
    end

    for (genvar p = 0; p < READ_PORTS; p++) begin : ports
        (* ram_style = "distributed" *) logic [WIDTH-1:0] bank0 [32];
        (* ram_style = "distributed" *) logic [WIDTH-1:0] bank1 [32];
        initial begin
            for (int r = 0; r < 32; r++) begin
                bank0[r] = '0;
                bank1[r] = '0;
            end
        end
        always_ff @(posedge clk) begin
            if (write[0]) begin
                bank0[write_address[0]] <= write_data[0];
            end
        end
        always_ff @(posedge clk) begin
            if (write[1]) begin
                bank1[write_address[1]] <= write_data[1];
            end
        end
        logic [4:0] read_address;
        logic from_bank1; // last_writer of read_address, as of this cycle
        always_ff @(posedge clk) begin
            read_address <= next_address[p];
            if (write[1] && write_address[1] == next_address[p]) begin
                from_bank1 <= 1'b1;
            end
            else if (write[0] && write_address[0] == next_address[p]) begin
                from_bank1 <= 1'b0;
            end
            else begin
                from_bank1 <= last_writer[next_address[p]];
            end
        end
        assign read_data[p] = from_bank1 ? bank1[read_address] : bank0[read_address];
    end
endmodule
