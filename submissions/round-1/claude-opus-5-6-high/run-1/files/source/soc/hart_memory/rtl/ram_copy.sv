// One hart's copy of RAM: a doubleword read port and a write port that takes
// one even and one odd word per cycle. A read and a write of the same word at
// one clock edge return the old value. read_data is zero after a read outside
// BYTES. Addresses are doubleword offsets. With READ_WRITE_PORT, written_row is
// the old value of the doubleword at write_address one cycle earlier, provided
// both words had the same address; otherwise it is zero.
//
// The first 128 KiB are 32 block RAMs of 16K x 2 bits, which need no output
// multiplexer; the remainder is built from 4K x 8 blocks whose unselected
// outputs read zero, so the banks combine by OR.
module ram_copy #(
    parameter int BYTES = 131072,
    parameter bit READ_WRITE_PORT = 0
) (
    input logic clk,
    input logic read,
    input logic [17:3] read_address,
    output logic [63:0] read_data,
    input logic [1:0][3:0] write, // byte enables of the even and the odd word
    input logic [1:0][17:3] write_address,
    input logic [1:0][31:0] write_data,
    output logic [63:0] written_row
);
    localparam int MAIN_BYTES = BYTES < 131072 ? BYTES : 131072;
    localparam int MAIN_ROWS = MAIN_BYTES / 8;
    localparam int MAIN_W = $clog2(MAIN_ROWS);
    localparam int EXTRA_ROWS = 4096;
    localparam int EXTRA_BANKS = (BYTES - MAIN_BYTES + 32767) / 32768;

    logic [63:0] main_data;
    logic [63:0] main_row;
    for (genvar s = 0; s < 32; s++) begin : main
        localparam int SIDE = s / 16;
        (* ram_style = "block" *) logic [1:0] cells [MAIN_ROWS];
        logic [1:0] value;
        always_ff @(posedge clk) begin
            if (write[SIDE][(s%16)/4] && !write_address[SIDE][17]) begin
                cells[write_address[SIDE][3+:MAIN_W]] <= write_data[SIDE][2*(s%16)+:2];
            end
            if (read) begin
                if (read_address[17]) begin
                    value <= '0;
                end
                else begin
                    value <= cells[read_address[3+:MAIN_W]];
                end
            end
        end
        assign main_data[2*s+:2] = value;
        if (READ_WRITE_PORT) begin : second_read
            logic [1:0] old;
            always_ff @(posedge clk) begin
                old <= write_address[SIDE][17] ? '0 : cells[write_address[SIDE][3+:MAIN_W]];
            end
            assign main_row[2*s+:2] = old;
        end
        else begin : no_second_read
            assign main_row[2*s+:2] = '0;
        end
    end

    logic [EXTRA_BANKS:0][63:0] banks;
    logic [EXTRA_BANKS:0][63:0] rows;
    assign banks[EXTRA_BANKS] = main_data;
    assign rows[EXTRA_BANKS] = main_row;
    for (genvar b = 0; b < EXTRA_BANKS; b++) begin : extra
        logic [63:0] bank_data;
        logic [63:0] bank_row;
        for (genvar s = 0; s < 8; s++) begin : lane
            (* ram_style = "block" *) logic [7:0] cells [EXTRA_ROWS];
            logic [7:0] value;
            always_ff @(posedge clk) begin
                if (write[s/4][s%4] && write_address[s/4][17:15] == 3'(4 + b)) begin
                    cells[write_address[s/4][14:3]] <= write_data[s/4][8*(s%4)+:8];
                end
                if (read) begin
                    if (read_address[17:15] != 3'(4 + b)) begin
                        value <= '0;
                    end
                    else begin
                        value <= cells[read_address[14:3]];
                    end
                end
            end
            assign bank_data[8*s+:8] = value;
            if (READ_WRITE_PORT) begin : second_read
                logic [7:0] old;
                always_ff @(posedge clk) begin
                    old <= write_address[s/4][17:15] != 3'(4 + b) ? '0 : cells[write_address[s/4][14:3]];
                end
                assign bank_row[8*s+:8] = old;
            end
            else begin : no_second_read
                assign bank_row[8*s+:8] = '0;
            end
        end
        assign banks[b] = bank_data;
        assign rows[b] = bank_row;
    end
    always_comb begin
        read_data = '0;
        written_row = '0;
        for (int b = 0; b <= EXTRA_BANKS; b++) begin
            read_data |= banks[b];
            written_row |= rows[b];
        end
    end
endmodule
