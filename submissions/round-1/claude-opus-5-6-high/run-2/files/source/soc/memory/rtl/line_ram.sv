`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"
`include "line_memory_if.vh"

// Block RAM with a pipelined 32-byte line port (line_memory_if.vh) and the blocking
// 64-bit port of memory_port_if.vh. The line port always wins; a blocking access
// waits for a cycle in which the line port is idle, and the edge that ends that cycle
// captures it. A read completes LAT edges after its capture and a write one edge later,
// as in ram.sv. The memory map supplies RAM_BYTES, a multiple of 256 KiB in synthesis.
//
// The debug port reads a word index one edge later and reads zero outside RAM. It
// shares the blocking port's storage cycles and writes only during reset; release
// dbg_write before n_rst. n_rst is an asynchronous active-low reset that preserves
// storage and discards the response of an access in progress.
module line_ram #(
    parameter BAD = 32'hBAD1BAD1, // read data outside a successful response
    parameter LAT = 1,
    parameter string MEM_INIT_FILE = "meminit.mem"
) (
    input logic clk,
    input logic n_rst,
    memory_port_if.target ramif,
    line_memory_if.target line,

    input logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input logic dbg_write,
    input logic [31:0] dbg_data_in,
    output logic [31:0] dbg_data_out
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    localparam int LINES = soc_config_pkg::RAM_BYTES / 32;
    localparam int LINE_W = $clog2(LINES);

    if (LAT < 1 || LAT > 16) begin : invalid_latency
        initial begin
            $fatal(1, "RAM LAT=%0d is outside 1..16", LAT);
        end
    end

    typedef enum logic [1:0] {IDLE, DELAY, RESPOND} state_t;
    state_t state;
    logic [4:0] count;
    logic line_idle;
    logic access;
    logic bus_read;
    logic bus_write;
    logic reading;             // the accepted access is a read
    logic rejected;
    logic [1:0] beat;
    logic beat_sampled;        // storage output holds the blocking read's line
    beat_t captured;
    logic debug_write_selected;
    logic [LINE_W-1:0] storage_line;
    logic [LINE_W+1:0] storage_beat;
    byte_mask_t storage_mask;
    beat_t storage_data;
    logic [255:0] storage_output;

    assign line_idle = !line.read_enable && !line.write_enable;
    assign access = state == IDLE && ramif.valid && line_idle && n_rst;
    assign bus_read = access && ramif.operation inside {MEMORY_READ, MEMORY_FETCH};
    assign bus_write = access && ramif.operation == MEMORY_WRITE;
    assign debug_write_selected = dbg_write && !n_rst && 32'(dbg_addr) < soc_config_pkg::RAM_BYTES / 4;

    always_comb begin
        storage_line = line.read_line[LINE_W+4:5];
        if (!line.read_enable) begin
            storage_line = ramif.address[LINE_W+4:5];
        end
        storage_beat = line.write_address[LINE_W+4:3];
        storage_data = line.write_data;
        storage_mask = line.write_enable ? line.write_mask : '0;
        if (debug_write_selected) begin
            storage_beat = dbg_addr[LINE_W+2:1];
            storage_data = {2{dbg_data_in}};
            storage_mask = dbg_addr[0] ? 8'hf0 : 8'h0f;
        end
        else if (bus_write) begin
            storage_beat = ramif.address[LINE_W+4:3];
            storage_data = ramif.write_data;
            storage_mask = ramif.byte_enable;
        end
    end

    line_ram_storage #(.LINES(LINES), .INIT_FILE(MEM_INIT_FILE)) memory (
        .clk(clk), .read_enable(line.read_enable || bus_read), .read_line(storage_line), .read_data(storage_output),
        .write_mask(storage_mask), .write_beat(storage_beat), .write_data(storage_data)
    );
    assign line.read_data = storage_output;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
            count <= '0;
            reading <= 1'b0;
            rejected <= 1'b0;
            beat <= '0;
            beat_sampled <= 1'b0;
        end
        else begin
            beat_sampled <= bus_read;
            case (state)
                IDLE: begin
                    count <= bus_read ? 5'(LAT - 1) : 5'(LAT);
                    beat <= ramif.address[4:3];
                    reading <= bus_read;
                    rejected <= !bus_read && !bus_write;
                    if (bus_read && LAT == 1) begin
                        state <= RESPOND;
                    end
                    else if (access) begin
                        state <= DELAY;
                    end
                end

                DELAY: begin
                    count <= count - 5'd1;
                    if (count <= 5'd1) begin
                        state <= RESPOND;
                    end
                end

                default: begin
                    state <= IDLE;
                end
            endcase
        end
    end
    // Later line reads replace the storage output, so a longer latency holds the beat.
    if (LAT == 1) begin : direct_beat
        assign captured = storage_output[64*beat +: 64];
    end
    else begin : held_beat
        beat_t held;
        assign captured = beat_sampled ? storage_output[64*beat +: 64] : held;
        always_ff @(posedge clk) begin
            held <= captured;
        end
    end
    assign ramif.complete = state == RESPOND;
    assign ramif.error = state == RESPOND && rejected;
    assign ramif.read_data = (state == RESPOND && reading) ? captured : {BAD, BAD};

`ifndef SYNTHESIS
    // The debug read port exists in simulation only: the block RAM's two ports serve the
    // line port.
    always_ff @(posedge clk) begin
        dbg_data_out <= 32'(dbg_addr) < soc_config_pkg::RAM_BYTES / 4 ? inspect_word(32'(dbg_addr)) : '0;
    end

    // Simulation helpers inspect or update the same physical storage.
    function automatic word_t inspect_word(input int unsigned word_address);
        return word_address[0] ? memory.storage[word_address >> 1][63:32] : memory.storage[word_address >> 1][31:0];
    endfunction

    task automatic poke_word(input int unsigned word_address, input word_t value);
        if (word_address[0]) begin
            memory.storage[word_address >> 1][63:32] = value;
        end
        else begin
            memory.storage[word_address >> 1][31:0] = value;
        end
    endtask

    task automatic load_image(input string path);
        word_t image [0:8*LINES-1];
        $readmemh(path, image);
        for (int i = 0; i < 8 * LINES; i++) begin
            poke_word(i, image[i]);
        end
    endtask
`else
    assign dbg_data_out = '0;
`endif
endmodule
