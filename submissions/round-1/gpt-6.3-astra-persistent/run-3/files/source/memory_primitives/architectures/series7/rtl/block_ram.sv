// block_ram for AMD 7-series parts, built from block RAM. Ports, parameters and
// behavior are the contract in source/memory_primitives/block_ram/rtl/block_ram.sv.
module block_ram #(
    parameter int WIDTH = 32,
    parameter int WORDS = 512,
    parameter int READ_PORTS = 1,
    parameter int WRITE_LANES = 1,
    parameter string INIT_FILE = "",
    parameter int INIT_WIDTH = WIDTH,
    localparam int ADDRESS_WIDTH = WORDS > 1 ? $clog2(WORDS) : 1
) (
    input logic clk,
    input logic [WRITE_LANES-1:0] write_enable,
    input logic [ADDRESS_WIDTH-1:0] write_address,
    input logic [WIDTH-1:0] write_data,
    input logic [READ_PORTS-1:0] read_enable,
    input logic [READ_PORTS-1:0][ADDRESS_WIDTH-1:0] read_address,
    output logic [READ_PORTS-1:0][WIDTH-1:0] read_data
);
    localparam int LANE_WIDTH = WIDTH / WRITE_LANES;

    if (WIDTH < 1 || WORDS < 1 || READ_PORTS < 1 || WRITE_LANES < 1 || WIDTH % WRITE_LANES != 0 ||
            INIT_WIDTH < 1 || WIDTH % INIT_WIDTH != 0) begin : invalid_geometry
        $error("block_ram: WIDTH=%0d WORDS=%0d READ_PORTS=%0d WRITE_LANES=%0d INIT_WIDTH=%0d is out of range",
            WIDTH, WORDS, READ_PORTS, WRITE_LANES, INIT_WIDTH);
    end

    // Use a power-of-two main bank and, if needed, a smaller bank for
    // the remainder. This keeps a shallow extension from doubling the
    // number of blocks on every read port. The top address bit selects
    // the bank without adding an offset calculation before the memory.
    localparam int BANKS = (WORDS & (WORDS-1)) != 0 ? 2 : 1;
    localparam int MAIN_WORDS = BANKS == 2 ? 1 << (ADDRESS_WIDTH-1) : WORDS;
    logic [BANKS-1:0][READ_PORTS-1:0][WIDTH-1:0] values;

    for (genvar bank = 0; bank < BANKS; bank++) begin : banks
        localparam int BASE = bank == 0 ? 0 : MAIN_WORDS;
        localparam int DEPTH = bank == 0 ? MAIN_WORDS : WORDS - MAIN_WORDS;
        localparam int BITS = DEPTH > 1 ? $clog2(DEPTH) : 1;
        logic [BITS-1:0] write_index;
        logic [WRITE_LANES-1:0] lanes;

        assign write_index = BITS'(write_address);
        assign lanes = BANKS == 1 || write_address[ADDRESS_WIDTH-1] == 1'(bank) ?
            write_enable : '0;

        // Each copy has one reader and the common masked writer.
        // Local indices discard the bank select before the RAM ports.
        for (genvar port = 0; port < READ_PORTS; port++) begin : replica
            (* ram_style = "block" *) logic [WIDTH-1:0] storage [DEPTH];
            logic [BITS-1:0] read_index;
            logic read;
            logic [WIDTH-1:0] data;

            assign read_index = BITS'(read_address[port]);
            assign read = read_enable[port] &&
                (BANKS == 1 || read_address[port][ADDRESS_WIDTH-1] == 1'(bank));
            assign values[bank][port] = data;

            if (INIT_FILE != "") begin : initialize
                localparam int ENTRIES = WIDTH / INIT_WIDTH; // image entries per word

                initial begin
                    logic [INIT_WIDTH-1:0] image [WORDS*ENTRIES];
                    logic [WIDTH-1:0] word;

                    $readmemh(INIT_FILE, image);
                    for (int index = 0; index < DEPTH; index++) begin
                        for (int entry = 0; entry < ENTRIES; entry++) begin
                            word[INIT_WIDTH*entry +: INIT_WIDTH] = image[ENTRIES*(BASE + index) + entry];
                        end
                        storage[index] = word;
                    end
                end
            end

            // The initial block shares storage with this writer.
            always @(posedge clk) begin
                for (int lane = 0; lane < WRITE_LANES; lane++) begin
                    if (lanes[lane]) begin
                        storage[write_index][LANE_WIDTH*lane +: LANE_WIDTH] <=
                            write_data[LANE_WIDTH*lane +: LANE_WIDTH];
                    end
                end
            end

            always_ff @(posedge clk) begin
                if (read) begin
                    data <= storage[read_index];
                end
            end
        end
    end

    if (BANKS == 2) begin : select_bank
        for (genvar port = 0; port < READ_PORTS; port++) begin : read_port
            logic selected;

            // Hold the selection with the data through a disabled read.
            always_ff @(posedge clk) begin
                if (read_enable[port]) begin
                    selected <= read_address[port][ADDRESS_WIDTH-1];
                end
            end
            assign read_data[port] = selected ? values[1][port] : values[0][port];
        end
    end
    else begin : one_bank
        assign read_data = values[0];
    end
endmodule
