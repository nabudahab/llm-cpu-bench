// Block-RAM storage of 32-byte lines with one line read port and one 8-byte write
// port. Both sample on clk, and a read returns the contents from before the write of
// the same edge. LINES is a multiple of 8192.
module line_ram_storage #(
    parameter int LINES = 8192,
    parameter string INIT_FILE = "",
    localparam int LINE_W = $clog2(LINES)
) (
    input logic clk,
    input logic read_enable,
    input logic [LINE_W-1:0] read_line,
    output logic [255:0] read_data,
    input logic [7:0] write_mask,
    input logic [LINE_W+1:0] write_beat,
    input logic [63:0] write_data
);
`ifdef SYNTHESIS
    // Each block stores one 4-bit column of 8192 lines.
    localparam int BANKS = LINES / 8192;
    logic [255:0] bank_data [BANKS];
    for (genvar bank = 0; bank < BANKS; bank++) begin : banks
        logic read_here;
        logic write_here;
        if (BANKS == 1) begin : one_bank
            assign read_here = read_enable;
            assign write_here = 1'b1;
        end
        else begin : select_bank
            assign read_here = read_enable && 32'(read_line >> 13) == bank;
            assign write_here = 32'(write_beat >> 15) == bank;
        end
        for (genvar column = 0; column < 64; column++) begin : columns
            logic [31:0] block_output;
            logic [31:0] unused_output;
            logic [3:0] unused_parity_a;
            logic [3:0] unused_parity_b;
            logic write_enable;
            assign write_enable = write_here && write_mask[(column % 16) / 2] && write_beat[1:0] == 2'(column / 16);
            RAMB36E1 #(
                .RAM_MODE("TDP"), .READ_WIDTH_A(4), .WRITE_WIDTH_A(0), .READ_WIDTH_B(0), .WRITE_WIDTH_B(4),
                .WRITE_MODE_A("READ_FIRST"), .WRITE_MODE_B("READ_FIRST"), .DOA_REG(0), .DOB_REG(0),
                .SIM_DEVICE("7SERIES")
            ) block (
                .CLKARDCLK(clk), .ENARDEN(read_here), .ADDRARDADDR({1'b1, read_line[12:0], 2'b11}), .REGCEAREGCE(1'b0),
                .RSTRAMARSTRAM(1'b0), .RSTREGARSTREG(1'b0), .WEA(4'b0), .DIADI(32'b0), .DIPADIP(4'b0),
                .DOADO(block_output), .DOPADOP(unused_parity_a),
                .CLKBWRCLK(clk), .ENBWREN(write_enable), .ADDRBWRADDR({1'b1, write_beat[14:2], 2'b11}), .REGCEB(1'b0),
                .RSTRAMB(1'b0), .RSTREGB(1'b0), .WEBWE(8'h0f), .DIBDI({28'b0, write_data[4*(column % 16) +: 4]}),
                .DIPBDIP(4'b0), .DOBDO(unused_output), .DOPBDOP(unused_parity_b),
                .CASCADEINA(1'b0), .CASCADEINB(1'b0), .INJECTDBITERR(1'b0), .INJECTSBITERR(1'b0)
            );
            assign bank_data[bank][4*column +: 4] = block_output[3:0];
        end
    end
    if (BANKS == 1) begin : one_output
        assign read_data = bank_data[0];
    end
    else begin : select_output
        logic [$clog2(BANKS)-1:0] selected;
        always_ff @(posedge clk) begin
            selected <= $clog2(BANKS)'(read_line >> 13);
        end
        assign read_data = bank_data[selected];
    end
`else
    // Beats, the unit in which benches load and inspect the RAM.
    logic [63:0] storage [4*LINES];

    initial begin
        logic [31:0] image [8*LINES];
        if (INIT_FILE != "") begin
            $readmemh(INIT_FILE, image);
            for (int beat = 0; beat < 4 * LINES; beat++) begin
                storage[beat] = {image[2*beat+1], image[2*beat]};
            end
        end
    end

    always_ff @(posedge clk) begin
        if (read_enable) begin
            for (int beat = 0; beat < 4; beat++) begin
                read_data[64*beat +: 64] <= storage[{read_line, 2'(beat)}];
            end
        end
        for (int lane = 0; lane < 8; lane++) begin
            if (write_mask[lane]) begin
                storage[write_beat][8*lane +: 8] <= write_data[8*lane +: 8];
            end
        end
    end
`endif
endmodule
