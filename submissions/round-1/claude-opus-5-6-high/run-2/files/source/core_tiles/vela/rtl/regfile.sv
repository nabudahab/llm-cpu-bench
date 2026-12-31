// Register file with two write ports and four combinational read ports, built from
// distributed RAM. Each write port owns a bank, and a table names the bank written
// last. When both ports write one register, port 1 wins. A read returns the value
// from before the current cycle's writes. All registers start at zero. A read port
// returns extra[extra_index] instead while use_extra is high, in the gate that selects
// the bank.
module regfile #(
    parameter int WIDTH = 32
) (
    input logic clk,
    input logic [1:0] write_enable,
    input logic [1:0][4:0] write_index,
    input logic [1:0][WIDTH-1:0] write_data,
    input logic [3:0][4:0] read_index,
    input logic [3:0] use_extra,
    input logic [3:0] extra_index,
    input logic [3:0][1:0][WIDTH-1:0] extra,
    output logic [3:0][WIDTH-1:0] read_data
);
    logic [31:0] newest = '0; // bank holding the current value

    always_ff @(posedge clk) begin
        for (int port = 0; port < 2; port++) begin
            if (write_enable[port]) begin
                newest[write_index[port]] <= 1'(port);
            end
        end
    end

    for (genvar read = 0; read < 4; read++) begin : reads
        (* ram_style = "distributed" *) logic [WIDTH-1:0] bank_0 [32];
        (* ram_style = "distributed" *) logic [WIDTH-1:0] bank_1 [32];
        initial begin
            for (int i = 0; i < 32; i++) begin
                bank_0[i] = '0;
                bank_1[i] = '0;
            end
        end
        always_ff @(posedge clk) begin
            if (write_enable[0]) begin
                bank_0[write_index[0]] <= write_data[0];
            end
            if (write_enable[1]) begin
                bank_1[write_index[1]] <= write_data[1];
            end
        end
        always_comb begin
            case ({use_extra[read], use_extra[read] ? extra_index[read] : newest[read_index[read]]})
                2'b00: begin
                    read_data[read] = bank_0[read_index[read]];
                end

                2'b01: begin
                    read_data[read] = bank_1[read_index[read]];
                end

                2'b10: begin
                    read_data[read] = extra[read][0];
                end

                default: begin
                    read_data[read] = extra[read][1];
                end
            endcase
        end
    end
endmodule
