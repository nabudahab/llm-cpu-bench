// 32 integer registers with four combinational read ports and two write ports.
// Each write port owns one distributed-RAM bank per read port; newest records
// which bank holds each register. Port 0 and port 1 must not write the same
// register in one cycle, and writes of x0 must be suppressed.
module int_register_file (
    input logic clk,
    input logic [1:0] write,
    input logic [1:0][4:0] write_address,
    input logic [1:0][31:0] write_data,
    input logic [3:0][4:0] read_address,
    output logic [3:0][31:0] read_data
);
    logic [31:0] newest; // 1 when bank 1 holds the register
    initial begin
        newest = '0;
    end
    always_ff @(posedge clk) begin
        if (write[0]) begin
            newest[write_address[0]] <= 1'b0;
        end
        if (write[1]) begin
            newest[write_address[1]] <= 1'b1;
        end
    end

    for (genvar r = 0; r < 4; r++) begin : port
        logic [1:0][31:0] value;
        for (genvar w = 0; w < 2; w++) begin : bank
            (* ram_style = "distributed" *) logic [31:0] words [32];
            initial begin
                words = '{default: '0};
            end
            always_ff @(posedge clk) begin
                if (write[w]) begin
                    words[write_address[w]] <= write_data[w];
                end
            end
            assign value[w] = words[read_address[r]];
        end
        assign read_data[r] = value[newest[read_address[r]]];
    end
endmodule
