`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"

// Low-latency synchronous BRAM target (memory_port_if.vh) with a 32-bit
// physical debug port. For LAT==1, writes commit and complete on the capture
// edge (1 cycle/beat) and reads complete on the following edge (2 cycles/beat),
// wiring ramif.address directly to BRAM read address with no comparator or mux.
module fast_ram (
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

    typedef enum logic [1:0] {IDLE, DELAY, RESPOND, REJECT} ram_state_t;

    localparam WORD_DEPTH = soc_config_pkg::RAM_BYTES / WBYTES;
    localparam BEAT_DEPTH = WORD_DEPTH / 2;
    localparam int BEAT_ADDR_W = BEAT_DEPTH > 1 ? $clog2(BEAT_DEPTH) : 1;
    localparam logic [BEAT_ADDR_W-1:0] LAST_BEAT_ADDR = BEAT_ADDR_W'(BEAT_DEPTH - 1);

    (* ASYNC_REG = "TRUE" *) logic reset_pending = 1'b1;
    (* ASYNC_REG = "TRUE" *) logic reset_active = 1'b1;

    ram_state_t             state;
    logic [3:0]             count;
    logic                   captured_write;
    byte_mask_t             captured_mask;
    logic [BEAT_ADDR_W-1:0] captured_addr;
    beat_t                  captured_payload;
    beat_t                  q;

    logic                   protocol_active;
    logic                   read_request;
    logic                   write_request;
    logic [BEAT_ADDR_W-1:0] req_baddr;
    logic                   fast_read_start;
    logic                   fast_write_now;
    logic                   slow_capture;
    logic                   slow_stage_write;

    logic                   bram_rd_en;
    logic [BEAT_ADDR_W-1:0] bram_rd_addr;
    logic                   debug_address_valid;
    logic                   debug_write_selected;
    logic                   debug_beat_valid;
    beat_t                  debug_beat;
    logic                   debug_high_selected;

    logic [BEAT_ADDR_W-1:0] storage_write_address;
    beat_t                  storage_write_payload;
    byte_mask_t             storage_write_lanes;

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
    assign read_request    = ramif.operation inside {MEMORY_READ, MEMORY_FETCH};
    assign write_request   = (ramif.operation == MEMORY_WRITE);
    assign req_baddr       = BEAT_ADDR_W'(ramif.address >> 3);

    assign fast_read_start = (LAT == 1) && protocol_active && (state == IDLE) &&
                             ramif.valid && read_request;
    assign fast_write_now  = (LAT == 1) && protocol_active && (state == IDLE) &&
                             ramif.valid && write_request;

    assign slow_capture     = (LAT > 1) && !reset_active && (state == IDLE) && ramif.valid;
    assign slow_stage_write = (LAT > 1) && !reset_active && (state == DELAY) && (count == 4'd1) && captured_write;

    assign debug_address_valid  = 32'(dbg_addr) < WORD_DEPTH;
    assign debug_write_selected = dbg_write && reset_active && debug_address_valid;

    always_comb begin
        storage_write_address = req_baddr;
        storage_write_payload = ramif.write_data;
        storage_write_lanes   = '0;

        if (debug_write_selected) begin
            storage_write_address = BEAT_ADDR_W'(dbg_addr >> 1);
            storage_write_payload = {dbg_data_in, dbg_data_in};
            storage_write_lanes   = dbg_addr[0] ? 8'hf0 : 8'h0f;
        end
        else if (fast_write_now) begin
            storage_write_address = req_baddr;
            storage_write_payload = ramif.write_data;
            storage_write_lanes   = ramif.byte_enable;
        end
        else if (slow_stage_write) begin
            storage_write_address = captured_addr;
            storage_write_payload = captured_payload;
            storage_write_lanes   = captured_mask;
        end
    end

    assign bram_rd_addr = req_baddr;
    assign bram_rd_en   = fast_read_start || (slow_capture && protocol_active && read_request);

    block_ram #(
        .WIDTH(8 * BEAT_BYTES),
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
        .read_enable({debug_address_valid, bram_rd_en}),
        .read_address({BEAT_ADDR_W'(dbg_addr >> 1), bram_rd_addr}),
        .read_data({debug_beat, q})
    );

    always_ff @(posedge clk) begin
        debug_beat_valid    <= debug_address_valid;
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

    assign ramif.read_data = (protocol_active && (state == RESPOND)) ? q : {BAD, BAD};
    assign ramif.complete  = protocol_active && (state == RESPOND || state == REJECT || fast_write_now);
    assign ramif.error     = protocol_active && (state == REJECT);

    always_ff @(posedge clk) begin
        if (reset_active) begin
            state            <= IDLE;
            count            <= '0;
            captured_write   <= 1'b0;
            captured_mask    <= '0;
            captured_addr    <= '0;
            captured_payload <= '0;
        end
        else if (LAT == 1) begin
            if (state == RESPOND || state == REJECT) begin
                state <= IDLE;
            end
            else if (fast_read_start) begin
                state <= RESPOND;
            end
            else if (protocol_active && ramif.valid && !read_request && !write_request) begin
                state <= REJECT;
            end
        end
        else begin
            if (state == DELAY) begin
                if (count != 4'd0) begin
                    count <= count - 4'd1;
                end
                else begin
                    state <= RESPOND;
                end
            end
            else if (state inside {RESPOND, REJECT}) begin
                state <= IDLE;
            end
            else if (slow_capture) begin
                captured_write   <= write_request;
                captured_mask    <= ramif.byte_enable;
                captured_addr    <= req_baddr;
                captured_payload <= ramif.write_data;
                if (read_request) begin
                    count <= 4'(LAT - 2);
                    state <= DELAY;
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
    end
endmodule
