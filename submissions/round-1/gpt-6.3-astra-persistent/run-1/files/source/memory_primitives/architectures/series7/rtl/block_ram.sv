// block_ram for AMD 7-series parts, built from block RAM. Ports, parameters and
// behavior are the contract in source/memory_primitives/block_ram/rtl/block_ram.sv.
// For a non-power-of-two depth, split off the largest power of two so
// replication for multiple readers pads only the smaller bank.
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

    localparam int SPLIT = 1 << (ADDRESS_WIDTH - 1);
    localparam int BANKS = (WORDS & (WORDS - 1)) == 0 ? 1 : 2;
    logic [READ_PORTS-1:0][WIDTH-1:0] response[BANKS];

    for (genvar bank = 0; bank < BANKS; bank++) begin : banks
        localparam int BASE = bank * SPLIT;
        localparam int DEPTH = BANKS > 1 && bank == 0 ? SPLIT : WORDS - BASE;
        localparam int BITS = DEPTH > 1 ? $clog2(DEPTH) : 1;
        localparam bit FULL = DEPTH == (1 << BITS);
        (* ram_style = "block" *) logic [WIDTH-1:0] storage [DEPTH];
        logic selected;

        if (INIT_FILE != "") begin : initialize
            localparam int ENTRIES = WIDTH / INIT_WIDTH; // file entries per word

            initial begin
                logic [INIT_WIDTH-1:0] image [WORDS*ENTRIES];
                logic [WIDTH-1:0] word;

                $readmemh(INIT_FILE, image);
                // Each assignment covers a whole word so synthesis keeps
                // the initial contents, including those above the split.
                for (int index = 0; index < DEPTH; index++) begin
                    for (int entry = 0; entry < ENTRIES; entry++) begin
                        word[INIT_WIDTH*entry +: INIT_WIDTH] = image[ENTRIES*(BASE + index) + entry];
                    end
                    storage[index] = word;
                end
            end
        end

        // Each bank starts at a multiple of its address range. Dropping
        // the select bit and any unused high bits gives a local address.
        assign selected = BANKS == 1 || write_address[ADDRESS_WIDTH-1] == bank;
        always @(posedge clk) begin
            for (int lane = 0; lane < WRITE_LANES; lane++) begin
                if (selected && write_enable[lane]) begin
                    storage[write_address[BITS-1:0]][LANE_WIDTH*lane +: LANE_WIDTH] <=
                        write_data[LANE_WIDTH*lane +: LANE_WIDTH];
                end
            end
        end

        // In a full bank every local address is safe. Read both banks
        // together so only the response mux needs the high address bit.
        // An incomplete bank must suppress out-of-range lookups.
        for (genvar port = 0; port < READ_PORTS; port++) begin : read_port
            logic readable;
            assign readable = FULL || BANKS == 1 || read_address[port][ADDRESS_WIDTH-1] == bank;
            always_ff @(posedge clk) begin
                if (read_enable[port] && readable) begin
                    response[bank][port] <= storage[read_address[port][BITS-1:0]];
                end
            end
        end
    end

    if (BANKS == 1) begin : whole
        assign read_data = response[0];
    end
    else begin : split
        for (genvar port = 0; port < READ_PORTS; port++) begin : outputs
            // A disabled port holds both the word and its bank.
            logic upper;
            always_ff @(posedge clk) begin
                if (read_enable[port]) begin
                    upper <= read_address[port][ADDRESS_WIDTH-1];
                end
            end
            assign read_data[port] = upper ? response[1][port] : response[0][port];
        end
    end
endmodule
