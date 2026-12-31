// 16-KiB instruction storage: writes one 32-byte line, reads one 16-byte group a
// cycle later. A read of the line being written returns its old contents.
module icache_ram (
    input logic clk,
    input logic read_enable,
    input logic [9:0] read_group,
    output logic [127:0] read_data,
    input logic write_enable,
    input logic [8:0] write_line,
    input logic [255:0] write_data
);
`ifdef SYNTHESIS
    // Each block holds one 16-bit column: 512 x 32 for writes, 1024 x 16 for reads.
    for (genvar column = 0; column < 8; column++) begin : columns
        logic [15:0] unused_output;
        logic [1:0] unused_parity_a;
        logic [1:0] unused_parity_b;
        RAMB18E1 #(
            .RAM_MODE("SDP"), .READ_WIDTH_A(18), .WRITE_WIDTH_B(36), .READ_WIDTH_B(0), .WRITE_WIDTH_A(0),
            .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0), .SIM_DEVICE("7SERIES")
        ) block (
            .CLKARDCLK(clk), .ENARDEN(read_enable), .ADDRARDADDR({read_group, 4'b0}), .REGCEAREGCE(1'b0),
            .RSTRAMARSTRAM(1'b0), .RSTREGARSTREG(1'b0), .WEA(2'b0),
            .DIADI(write_data[16*column +: 16]), .DIPADIP(2'b0),
            .DOADO(read_data[16*column +: 16]), .DOPADOP(unused_parity_a),
            .CLKBWRCLK(clk), .ENBWREN(write_enable), .ADDRBWRADDR({write_line, 5'b0}), .REGCEB(1'b0),
            .RSTRAMB(1'b0), .RSTREGB(1'b0), .WEBWE(4'hf),
            .DIBDI(write_data[128+16*column +: 16]), .DIPBDIP(2'b0),
            .DOBDO(unused_output), .DOPBDOP(unused_parity_b)
        );
    end
`else
    logic [255:0] storage [512];
    always_ff @(posedge clk) begin
        if (read_enable) begin
            read_data <= read_group[0] ? storage[read_group[9:1]][255:128] : storage[read_group[9:1]][127:0];
        end
        if (write_enable) begin
            storage[write_line] <= write_data;
        end
    end
`endif
endmodule
