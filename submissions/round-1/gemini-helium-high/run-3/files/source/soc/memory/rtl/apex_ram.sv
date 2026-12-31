`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"

// Low-latency synchronous RAM target implementing memory_port_if.vh.
// Reads complete LAT cycles after capture (2 cycles/beat at LAT=1, matching ram.sv).
// Writes commit directly on the first idle request edge and complete on that
// same edge (1 cycle/beat instead of 3), eliminating write-back and drain bubbles.
// Debug port and simulation helpers match ram.sv.
module apex_ram (
    input logic clk,
    input logic n_rst,
    memory_port_if.target ramif,

    input logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input logic dbg_write,
    input logic [31:0] dbg_data_in,
    output logic [31:0] dbg_data_out
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    parameter BAD = 32'hBAD1BAD1,
        LAT = 1;
    parameter string MEM_INIT_FILE = "meminit.mem";

    if (LAT < 1 || LAT > 16) begin : invalid_latency
        $error("RAM LAT must be in 1..16");
        initial begin
            $fatal(1, "RAM LAT=%0d is outside 1..16", LAT);
        end
    end

    typedef enum logic [1:0] {IDLE, DELAY, RESPOND, REJECT} ram_state_t;

    logic [3:0]   count;
    ram_state_t   state;
    logic         captured_write;
    byte_mask_t   captured_mask;
    beat_t        q;
    logic         read_request;
    logic         write_request;
    logic         capture_read;
    logic         capture_command;
    logic         direct_write;
    logic         stage_write;
    logic         protocol_active;
    (* ASYNC_REG = "TRUE" *) logic reset_pending = 1'b1;
    (* ASYNC_REG = "TRUE" *) logic reset_active = 1'b1;
    byte_mask_t   write_lanes = '0;
    beat_t        write_payload;
    localparam WORD_DEPTH = soc_config_pkg::RAM_BYTES / WBYTES;
    localparam BEAT_DEPTH = WORD_DEPTH / 2;
    localparam int BEAT_ADDR_W = BEAT_DEPTH > 1 ? $clog2(BEAT_DEPTH) : 1;

    logic [BEAT_ADDR_W-1:0] write_address;
    logic [BEAT_ADDR_W-1:0] storage_write_address;
    beat_t storage_write_payload;
    byte_mask_t storage_write_lanes;
    logic debug_address_valid;
    logic debug_write_selected;
    logic debug_beat_valid;
    beat_t debug_beat;
    logic debug_high_selected;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reset_pending <= 1'b1;
        end
        else begin
            reset_pending <= 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        reset_active <= reset_pending;
    end

    assign protocol_active = !reset_pending && !reset_active;
    assign read_request = ramif.operation inside {MEMORY_READ, MEMORY_FETCH};
    assign write_request = ramif.operation == MEMORY_WRITE;
    assign capture_command = !reset_active && state == IDLE && ramif.valid;
    assign capture_read = protocol_active && capture_command && read_request;
    // Fast 1-cycle write completion when LAT==1 (stays strictly synchronous to reset_active).
    assign direct_write = (LAT == 1) && protocol_active && capture_command && write_request;
    assign stage_write = !reset_active && state == DELAY && count == 1 && captured_write;

    always_ff @(posedge clk) begin
        write_lanes <= '0;
        if (capture_command && !direct_write) begin
            write_address <= BEAT_ADDR_W'(ramif.address >> 3);
            write_payload <= ramif.write_data;
        end
        else if (stage_write) begin
            write_lanes <= captured_mask;
        end
    end

    assign debug_address_valid = 32'(dbg_addr) < WORD_DEPTH;
    assign debug_write_selected = dbg_write && reset_active && debug_address_valid && write_lanes == '0;
    assign storage_write_address = debug_write_selected ? BEAT_ADDR_W'(dbg_addr >> 1) :
                                   direct_write         ? BEAT_ADDR_W'(ramif.address >> 3) :
                                                          write_address;
    assign storage_write_payload = debug_write_selected ? {dbg_data_in, dbg_data_in} :
                                   direct_write         ? ramif.write_data :
                                                          write_payload;
    assign storage_write_lanes   = debug_write_selected ? (dbg_addr[0] ? 8'hf0 : 8'h0f) :
                                   direct_write         ? ramif.byte_enable :
                                                          write_lanes;

    block_ram #(
        .WIDTH(8*BEAT_BYTES),
        .WORDS(BEAT_DEPTH),
        .READ_PORTS(2),
        .WRITE_LANES(BEAT_BYTES),
        .INIT_FILE(MEM_INIT_FILE),
        .INIT_WIDTH(32)
    ) memory (
        .clk(clk),
        .write_enable(storage_write_lanes),
        .write_address(storage_write_address),
        .write_data(storage_write_payload),
        .read_enable({debug_address_valid, capture_read}),
        .read_address({BEAT_ADDR_W'(dbg_addr >> 1), BEAT_ADDR_W'(ramif.address >> 3)}),
        .read_data({debug_beat, q})
    );

    always_ff @(posedge clk) begin
        debug_beat_valid <= debug_address_valid;
        debug_high_selected <= dbg_addr[0];
    end

    always_comb begin
        dbg_data_out = '0;
        if (debug_beat_valid) begin
            dbg_data_out = debug_high_selected ? debug_beat[63:32] : debug_beat[31:0];
        end
    end

`ifndef SYNTHESIS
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
        word_t image [0:WORD_DEPTH-1];
        $readmemh(path, image);
        for (int i = 0; i < WORD_DEPTH; i++) begin
            poke_word(i, image[i]);
        end
    endtask
`endif

    assign ramif.read_data = protocol_active && state == RESPOND ? q : {BAD, BAD};
    assign ramif.complete = protocol_active && ((state == RESPOND || state == REJECT) || direct_write);
    assign ramif.error = protocol_active && state == REJECT;

    always_ff @(posedge clk) begin
        if (reset_active) begin
            captured_write <= 1'b0;
            captured_mask <= '0;
            count <= '0;
            state <= IDLE;
        end
        else if (state == DELAY) begin
            if (count != 0) begin
                count <= count - 1'b1;
            end
            else begin
                state <= RESPOND;
            end
        end
        else if (state inside {RESPOND, REJECT}) begin
            state <= IDLE;
        end
        else if (capture_command && !direct_write) begin
            captured_write <= write_request;
            captured_mask <= ramif.byte_enable;
            if (read_request) begin
                count <= 4'(LAT > 1 ? LAT - 2 : 0);
                state <= LAT == 1 ? RESPOND : DELAY;
            end
            else if (write_request) begin
                count <= 4'(LAT - 1);
                state <= DELAY;
            end
            else begin
                state <= REJECT;
            end
        end
    end
endmodule
