`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"

// One-command synchronous RAM target (memory_port_if.vh) with a 1-entry
// sequential read-prefetch buffer and single-cycle write commit for LAT=1.
// Reads capture in IDLE and return on the next edge while port 0 speculatively
// fetches the following beat; a consecutive read matching that prefetched beat
// completes on its request edge and advances the prefetch buffer. Writes clear
// the prefetch buffer and commit storage on the RESPOND edge.
// For LAT in 2..16, behavior matches ram.sv.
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

    if (LAT < 1 || LAT > 16) begin : invalid_latency
        $error("RAM LAT must be in 1..16");
        initial begin
            $fatal(1, "RAM LAT=%0d is outside 1..16", LAT);
        end
    end

    typedef enum logic [1:0] {IDLE, DELAY, RESPOND, REJECT} ram_state_t;

    localparam WORD_DEPTH = soc_config_pkg::RAM_BYTES / WBYTES;
    localparam BEAT_DEPTH = WORD_DEPTH / 2;
    localparam int BEAT_ADDR_W = BEAT_DEPTH > 1 ? $clog2(BEAT_DEPTH) : 1;

    logic [3:0]             count;
    ram_state_t             state;
    logic                   captured_write;
    byte_mask_t             captured_mask;
    beat_t                  q;
    logic                   read_request;
    logic                   write_request;
    logic                   prefetch_valid;
    logic                   prefetch_armed;
    logic [BEAT_ADDR_W-1:0] prefetch_addr;
    logic                   prefetch_hit;
    logic                   prefetch_next_en;
    logic                   prefetch_from_hit;
    logic                   capture_command;
    logic                   capture_read;
    logic                   stage_write;
    logic                   protocol_active;
    (* ASYNC_REG = "TRUE" *) logic reset_pending = 1'b1;
    (* ASYNC_REG = "TRUE" *) logic reset_active = 1'b1;
    byte_mask_t             write_lanes = '0;
    beat_t                  write_payload;

    logic [BEAT_ADDR_W-1:0] req_beat_addr;
    logic [BEAT_ADDR_W-1:0] write_address;
    logic [BEAT_ADDR_W-1:0] storage_write_address;
    logic [BEAT_ADDR_W-1:0] storage_read_address;
    logic                   storage_read_en;
    beat_t                  storage_write_payload;
    byte_mask_t             storage_write_lanes;
    logic                   debug_address_valid;
    logic                   debug_write_selected;
    logic                   debug_beat_valid;
    beat_t                  debug_beat;
    logic                   debug_high_selected;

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
    assign req_beat_addr = BEAT_ADDR_W'(ramif.address >> 3);
    assign read_request = ramif.operation inside {MEMORY_READ, MEMORY_FETCH};
    assign write_request = ramif.operation == MEMORY_WRITE;
    assign prefetch_hit = (LAT == 1) && protocol_active && (state == IDLE) &&
        ramif.valid && read_request && prefetch_valid && (req_beat_addr == prefetch_addr);
    assign capture_command = !reset_active && (state == IDLE) && ramif.valid && !prefetch_hit;
    assign capture_read = protocol_active && capture_command && read_request;
    assign prefetch_next_en = (LAT == 1) && protocol_active && (state == RESPOND) && !captured_write &&
        prefetch_armed;
    assign prefetch_from_hit = prefetch_hit && (prefetch_addr != BEAT_ADDR_W'(BEAT_DEPTH - 1));
    assign stage_write = !reset_active && (state == DELAY) && (count == 1) && captured_write;

    // Select BRAM read port 0 for a normal demand capture or speculative next-beat prefetch.
    assign storage_read_en = capture_read || prefetch_next_en || prefetch_from_hit;
    always_comb begin
        if (prefetch_from_hit) begin
            storage_read_address = prefetch_addr + BEAT_ADDR_W'(1);
        end
        else if (prefetch_next_en) begin
            storage_read_address = prefetch_addr;
        end
        else begin
            storage_read_address = req_beat_addr;
        end
    end

    always_ff @(posedge clk) begin
        write_lanes <= '0;
        if (capture_command) begin
            write_address <= req_beat_addr;
            write_payload <= ramif.write_data;
            if (LAT == 1 && write_request) begin
                write_lanes <= ramif.byte_enable;
            end
        end
        else if (stage_write) begin
            write_lanes <= captured_mask;
        end
    end

    assign debug_address_valid = 32'(dbg_addr) < WORD_DEPTH;
    assign debug_write_selected = dbg_write && reset_active && debug_address_valid && write_lanes == '0;
    assign storage_write_address = debug_write_selected ? BEAT_ADDR_W'(dbg_addr >> 1) : write_address;
    assign storage_write_payload = debug_write_selected ? {dbg_data_in, dbg_data_in} : write_payload;
    assign storage_write_lanes = debug_write_selected ? (dbg_addr[0] ? 8'hf0 : 8'h0f) : write_lanes;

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
        .read_enable({debug_address_valid, storage_read_en}),
        .read_address({BEAT_ADDR_W'(dbg_addr >> 1), storage_read_address}),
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

    assign ramif.read_data = protocol_active && (state == RESPOND || prefetch_hit) ? q : {BAD, BAD};
    assign ramif.complete = protocol_active && (state == RESPOND || state == REJECT || prefetch_hit);
    assign ramif.error = protocol_active && (state == REJECT);

    always_ff @(posedge clk) begin
        if (reset_active) begin
            captured_write <= 1'b0;
            captured_mask <= '0;
            count <= '0;
            state <= IDLE;
            prefetch_valid <= 1'b0;
            prefetch_armed <= 1'b0;
            prefetch_addr <= '0;
        end
        else if (prefetch_from_hit) begin
            prefetch_valid <= 1'b1;
            prefetch_addr <= prefetch_addr + BEAT_ADDR_W'(1);
        end
        else if (prefetch_hit) begin
            prefetch_valid <= 1'b0;
        end
        else if (state == DELAY) begin
            if (count != 0) begin
                count <= count - 1'b1;
            end
            else begin
                state <= RESPOND;
            end
        end
        else if (state == RESPOND) begin
            state <= IDLE;
            prefetch_armed <= 1'b0;
            prefetch_valid <= prefetch_next_en;
        end
        else if (state == REJECT) begin
            state <= IDLE;
            prefetch_armed <= 1'b0;
            prefetch_valid <= 1'b0;
        end
        else if (capture_command) begin
            captured_write <= write_request;
            captured_mask <= ramif.byte_enable;
            if (read_request) begin
                count <= 4'(LAT > 1 ? LAT - 2 : 0);
                state <= LAT == 1 ? RESPOND : DELAY;
                if (LAT == 1 && req_beat_addr != BEAT_ADDR_W'(BEAT_DEPTH - 1)) begin
                    prefetch_addr <= req_beat_addr + BEAT_ADDR_W'(1);
                    prefetch_armed <= 1'b1;
                end
                else begin
                    prefetch_addr <= '0;
                    prefetch_armed <= 1'b0;
                end
                prefetch_valid <= 1'b0;
            end
            else if (write_request) begin
                prefetch_valid <= 1'b0;
                prefetch_armed <= 1'b0;
                if (LAT == 1) begin
                    state <= RESPOND;
                end
                else begin
                    count <= 4'(LAT - 1);
                    state <= DELAY;
                end
            end
            else begin
                prefetch_valid <= 1'b0;
                state <= REJECT;
            end
        end
    end
endmodule
