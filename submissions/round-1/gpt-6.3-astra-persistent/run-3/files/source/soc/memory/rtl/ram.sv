`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"

// One-command synchronous RAM target (memory_port_if.vh) with a 32-bit physical
// debug port. The memory map supplies RAM_BYTES. The first clk edge seeing a
// valid request while idle captures it. With LAT in 1..16, a read completes LAT
// edges after capture and a write completes one edge later.
// Asynchronous n_rst suppresses completion promptly. Clock-aligned internal
// reset preserves storage. A staged write owns the following RAM edge even if
// reset discards its response. Write address, data and lanes change only on
// clk edges from registers with synchronous control.
// The debug host presents a word index across the installed RAM. Each rising
// clk edge samples a read; an index outside RAM reads as zero. Dirty cache
// data appears on the debug port only after write-back. A loader may
// assert dbg_write with a full word once RAM and its requesters are in reset.
// Deassert dbg_write before releasing reset.
// A staged bus write takes priority. A debug write changes the indexed word
// on that edge, with its prior value on dbg_data_out until the next read.
// PARALLEL_READS enables the same-clock ports of memory_port_if.parallel_ram.
module ram (
    input logic clk,
    input logic n_rst,
    memory_port_if.parallel_ram ramif,

    input logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input logic dbg_write,
    input logic [31:0] dbg_data_in,
    output logic [31:0] dbg_data_out
);
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    // BAD fills read_data outside a successful response.
    parameter BAD = 32'hBAD1BAD1,
        LAT = 1;
    parameter string MEM_INIT_FILE = "meminit.mem";
    parameter int PARALLEL_READS = 0;

    if (LAT < 1 || LAT > 16) begin : invalid_latency
        $error("RAM LAT must be in 1..16");
        // Stop at time zero if the simulator treats the elaboration error as a warning.
        initial begin
            $fatal(1, "RAM LAT=%0d is outside 1..16", LAT);
        end
    end

    typedef enum logic [1:0] {IDLE, DELAY, RESPOND, REJECT} ram_state_t;

    logic [3:0]   count; // remaining delay edges; LAT must fit this counter
    ram_state_t   state;
    logic         captured_write;
    byte_mask_t   captured_mask;
    beat_t        q; // read captured on the command edge, returned on completion
    logic         read_request;
    logic         write_request;
    logic         capture_read;
    logic         capture_command;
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
    logic debug_beat_valid; // The sampled debug address was inside RAM.
    beat_t debug_beat;
    logic debug_high_selected;

    // Capture even a subcycle reset pulse, then align its assertion and release
    // before it controls the write-side registers or protocol state.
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

    // The pulse latch suppresses responses promptly and releases on clk, so
    // the upstream reset drives only its asynchronous assertion pin.
    assign protocol_active = !reset_pending && !reset_active;
    assign read_request = ramif.operation inside {MEMORY_READ, MEMORY_FETCH};
    assign write_request = ramif.operation == MEMORY_WRITE;
    assign capture_command = !reset_active && state == IDLE && ramif.valid;
    assign capture_read = protocol_active && capture_command && read_request;
    assign stage_write = !reset_active && state == DELAY && count == 1 && captured_write;

    // Each staged mask owns the captured address and payload through the next
    // RAM edge. Synchronous reset may cancel a whole pending mask; asynchronous
    // reset cannot redirect or split a write already staged for that edge.
    always_ff @(posedge clk) begin
        write_lanes <= '0;
        if (capture_command) begin
            write_address <= BEAT_ADDR_W'(ramif.address >> 3);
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
    localparam int READ_PORTS = PARALLEL_READS + 2;
    logic [READ_PORTS-1:0] enables;
    logic [READ_PORTS-1:0][BEAT_ADDR_W-1:0] addresses;
    beat_t [READ_PORTS-1:0] replies;

    assign enables[1:0] = {debug_address_valid, capture_read};
    assign addresses[1:0] = {BEAT_ADDR_W'(dbg_addr >> 1), BEAT_ADDR_W'(ramif.address >> 3)};
    assign {debug_beat, q} = replies[1:0];
    for (genvar port = 0; port < PARALLEL_READS; port++) begin : parallel_reads
        // A speculative probe can miss the last partial bank. Only
        // present installed indices to the storage on an enabled edge.
        assign addresses[port+2] = ramif.port_offset[port][3 +: BEAT_ADDR_W];
        assign enables[port+2] = ramif.port_enable[port] && 32'(addresses[port+2]) < BEAT_DEPTH;
        assign ramif.port_data[port] = replies[port+2];
    end

    always_comb begin
        storage_write_address = write_address;
        storage_write_payload = write_payload;
        storage_write_lanes = write_lanes;
        if (debug_write_selected) begin
            storage_write_address = BEAT_ADDR_W'(dbg_addr >> 1);
            storage_write_payload = {dbg_data_in, dbg_data_in};
            storage_write_lanes = dbg_addr[0] ? 8'hf0 : 8'h0f;
        end
        if (PARALLEL_READS > 0 && |ramif.store_mask) begin
            storage_write_address = ramif.store_offset[3 +: BEAT_ADDR_W];
            storage_write_payload = ramif.store_data;
            storage_write_lanes = ramif.store_mask;
        end
    end

`ifndef SYNTHESIS
    if (PARALLEL_READS > 0) begin : write_exclusion
        always @(posedge clk) begin
            if (|ramif.store_mask) begin
                assert (!(|write_lanes) && !debug_write_selected)
                else begin
                    $fatal(1, "Parallel write conflicts with blocking or debug write");
                end
            end
        end
    end
`endif

    // The loader shares the bus write path. Read port 0 serves the bus. A reset
    // glitch can spoil its read, but cannot change storage, and the requester
    // samples data only at successful completion. Read port 1 serves the debug
    // port, independently of the bus.
    // Each instruction probe reads two adjacent beats, one per bank.
    // Placing both banks in one row lets each instruction port address
    // just its own bank. Data reads can select either half. Keep the
    // single-beat geometry for a RAM with an odd number of beats.
    localparam int BANKS = PARALLEL_READS != 0 && BEAT_DEPTH % 2 == 0 ? 2 : 1;
    localparam int ROWS = BEAT_DEPTH / BANKS;
    localparam int ROW_W = ROWS > 1 ? $clog2(ROWS) : 1;
    localparam int BANK_BITS = $clog2(BANKS);
    logic [READ_PORTS-1:0][ROW_W-1:0] read_rows;
    beat_t [READ_PORTS-1:0][BANKS-1:0] data_rows;
    byte_mask_t [BANKS-1:0] lane_masks;

    for (genvar bank = 0; bank < BANKS; bank++) begin : write_bank
        assign lane_masks[bank] = BANKS == 1 || storage_write_address[0] == 1'(bank) ?
            storage_write_lanes : '0;
    end

    for (genvar port = 0; port < READ_PORTS; port++) begin : read_bank
        assign read_rows[port] = ROW_W'(addresses[port] >> BANK_BITS);
        if (BANKS == 1) begin : single
            assign replies[port] = data_rows[port][0];
        end
        else begin : dual
            logic upper;
            always_ff @(posedge clk) begin
                if (enables[port]) begin
                    upper <= addresses[port][0];
                end
            end
            assign replies[port] = data_rows[port][upper];
        end
    end

    block_ram #(
        .WIDTH(BANKS*8*BEAT_BYTES),
        .WORDS(ROWS),
        .READ_PORTS(READ_PORTS),
        .WRITE_LANES(BANKS*BEAT_BYTES),
        .INIT_FILE(MEM_INIT_FILE),
        .INIT_WIDTH(32)
    ) memory (
        .clk(clk),
        .write_enable(lane_masks),
        .write_address(ROW_W'(storage_write_address >> BANK_BITS)),
        .write_data({BANKS{storage_write_payload}}),
        .read_enable(enables),
        .read_address(read_rows),
        .read_data(data_rows)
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

    // Simulation helpers inspect or update the same physical storage.
    function automatic word_t inspect_word(input int unsigned word_address);
        int unsigned row;
        int unsigned position;

        row = word_address / (2*BANKS);
        position = word_address % (2*BANKS);
        return memory.storage[row][position*32 +: 32];
    endfunction

    task automatic poke_word(input int unsigned word_address, input word_t value);
        int unsigned row;
        int unsigned position;

        row = word_address / (2*BANKS);
        position = word_address % (2*BANKS);
        memory.storage[row][position*32 +: 32] = value;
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
    assign ramif.complete = protocol_active && (state == RESPOND || state == REJECT);
    assign ramif.error = protocol_active && state == REJECT;

    // Capture reads on the first request edge. LAT=1 reads finish on the
    // following edge. Writes stage the mask one edge before storage changes.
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
        else if (capture_command) begin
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
