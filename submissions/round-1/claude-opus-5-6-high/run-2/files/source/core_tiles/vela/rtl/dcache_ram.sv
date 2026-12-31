// 32-KiB data storage: reads one 8-byte beat and writes a 32-byte line under byte
// enables. A read that meets a write to the same bytes returns the old contents.
module dcache_ram (
    input logic clk,
    input logic [11:0] read_beat,
    output logic [63:0] read_data,
    input logic [31:0] write_enable, // one bit per byte of the line
    input logic [9:0] write_line,
    input logic [255:0] write_data
);
    // Each block holds one byte column of the beat: 1024 x 32 for writes, 4096 x 8
    // for reads.
    for (genvar column = 0; column < 8; column++) begin : columns
        logic [31:0] column_data;
        logic [3:0] column_enable;
        for (genvar beat = 0; beat < 4; beat++) begin : beats
            assign column_data[8*beat +: 8] = write_data[64*beat + 8*column +: 8];
            assign column_enable[beat] = write_enable[8*beat + column];
        end
`ifdef SYNTHESIS
        logic [31:0] block_output;
        logic [31:0] unused_output;
        logic [3:0] unused_parity_a;
        logic [3:0] unused_parity_b;
        RAMB36E1 #(
            .RAM_MODE("TDP"), .READ_WIDTH_A(9), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(36),
            .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0), .SIM_DEVICE("7SERIES")
        ) block (
            .CLKARDCLK(clk), .ENARDEN(1'b1), .ADDRARDADDR({1'b1, read_beat, 3'b111}), .REGCEAREGCE(1'b0),
            .RSTRAMARSTRAM(1'b0), .RSTREGARSTREG(1'b0), .WEA(4'b0), .DIADI(32'b0), .DIPADIP(4'b0),
            .DOADO(block_output), .DOPADOP(unused_parity_a),
            .CLKBWRCLK(clk), .ENBWREN(|column_enable), .ADDRBWRADDR({1'b1, write_line, 5'b11111}), .REGCEB(1'b0),
            .RSTRAMB(1'b0), .RSTREGB(1'b0), .WEBWE({4'b0, column_enable}), .DIBDI(column_data), .DIPBDIP(4'b0),
            .DOBDO(unused_output), .DOPBDOP(unused_parity_b),
            .CASCADEINA(1'b0), .CASCADEINB(1'b0), .INJECTDBITERR(1'b0), .INJECTSBITERR(1'b0)
        );
        assign read_data[8*column +: 8] = block_output[7:0];
`else
        logic [31:0] storage [1024];
        always_ff @(posedge clk) begin
            read_data[8*column +: 8] <= storage[read_beat[11:2]][8*read_beat[1:0] +: 8];
            for (int beat = 0; beat < 4; beat++) begin
                if (column_enable[beat]) begin
                    storage[write_line][8*beat +: 8] <= column_data[8*beat +: 8];
                end
            end
        end
`endif
    end
endmodule
