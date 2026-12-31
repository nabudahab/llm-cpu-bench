// 32 floating-point registers with three combinational read ports and two
// write ports, built like the integer register file. When both ports write the
// same register in one cycle, port 0 wins.
module fp_register_file (
    input logic clk,
    input logic [1:0] write,
    input logic [1:0][4:0] write_address,
    input logic [1:0][63:0] write_data,
    input logic [2:0][4:0] read_address,
    output logic [2:0][63:0] read_data
);
    logic [31:0] newest; // 1 when bank 1 holds the register
    initial begin
        newest = '0;
    end
    always_ff @(posedge clk) begin
        if (write[1]) begin
            newest[write_address[1]] <= 1'b1;
        end
        if (write[0]) begin
            newest[write_address[0]] <= 1'b0;
        end
    end

    for (genvar r = 0; r < 3; r++) begin : port
        logic [1:0][63:0] value;
        for (genvar w = 0; w < 2; w++) begin : bank
            (* ram_style = "distributed" *) logic [63:0] words [32];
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
