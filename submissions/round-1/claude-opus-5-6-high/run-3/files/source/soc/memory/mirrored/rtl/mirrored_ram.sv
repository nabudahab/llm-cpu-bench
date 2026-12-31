`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"
`include "soc_config_pkg.vh"
`include "memory_port_if.vh"
`include "coherent_bus_if.vh"

// RAM with one complete copy per tile (coherent_bus_if.vh, mirrored memory).
// Every load reads its tile's own copy in one cycle. A round-robin arbiter
// orders the stores of all tiles and the memory port, one per clk edge, and
// every copy applies them in that order two edges later.
//
// ramif follows memory_port_if.vh and serves requesters without a copy. Its
// reads use copy 0 and its writes join the store order; a write completes
// after it is in every copy. The debug port reads the 32-bit word with index
// dbg_addr in cycles that leave copy 0's second port free: hold dbg_addr, and
// dbg_data_out follows it within four such cycles. dbg_write is ignored; a
// program enters RAM through the tiles. LAT has no effect.
//
// n_rst is asynchronous, active-low and shared with the tiles. Reset drops
// accepted stores that have not reached the copies.
module mirrored_ram import coherence_pkg::*; #(
    parameter int NUM_HARTS = 1,
    parameter int LAT = 1,
    parameter string MEM_INIT_FILE = ""
) (
    input logic clk,
    input logic n_rst,
    memory_port_if.target ramif,
    coherent_bus_if.mirror_memory mirrors [NUM_HARTS],

    input logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] dbg_addr,
    input logic dbg_write,
    input logic [31:0] dbg_data_in,
    output logic [31:0] dbg_data_out
);
    import memory_bus_pkg::*;
    localparam int WORDS = soc_config_pkg::RAM_BYTES / BEAT_BYTES;
    localparam int ADDRESS_W = $clog2(WORDS);
    localparam int SOURCES = NUM_HARTS + 1; // the last source is the memory port
    localparam int SOURCE_W = $clog2(SOURCES);

    typedef struct packed {
        logic [ADDRESS_W-1:0] address;
        beat_t data;
        byte_mask_t mask;
    } store_t;

    // ---- Store order ----
    logic [SOURCES-1:0] request;
    logic [SOURCES-1:0] grant;
    logic [SOURCES-1:0] eligible;
    logic [SOURCES-1:0] recent;   // sources at or below the last grant
    store_t stores [SOURCES];
    logic [NUM_HARTS-1:0] lock_request;
    logic [NUM_HARTS-1:0] lock_grant;
    logic [NUM_HARTS-1:0] lock_recent;
    logic [NUM_HARTS-1:0] owner;  // one-hot lock holder
    logic [NUM_HARTS-1:0] locked;
    logic settled;                // the last foreign store has left ordered
    logic ordered_valid;
    logic [SOURCES-1:0] ordered_source;
    store_t ordered;

    // Lowest set bit above the recent ones, or else the lowest set bit.
    function automatic logic [SOURCES-1:0] rotate_pick(input logic [SOURCES-1:0] wanted, input logic [SOURCES-1:0] used);
        logic [SOURCES-1:0] fresh;
        fresh = wanted & ~used;
        if (fresh != '0) begin
            return fresh & (~fresh + 1'b1);
        end
        return wanted & (~wanted + 1'b1);
    endfunction

    assign eligible = owner == '0 ? request : request & {1'b0, owner};
    assign grant = rotate_pick(eligible, recent);
    assign lock_grant = NUM_HARTS'(rotate_pick({1'b0, lock_request}, {1'b0, lock_recent}));
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            recent <= '0;
            lock_recent <= '0;
            owner <= '0;
            locked <= '0;
            settled <= 1'b0;
            ordered_valid <= 1'b0;
            ordered_source <= '0;
        end
        else begin
            ordered_valid <= eligible != '0;
            ordered_source <= grant;
            if (eligible != '0) begin
                recent <= grant | (grant - 1'b1);
            end
            if (owner == '0) begin
                owner <= lock_grant;
                settled <= 1'b0;
                if (lock_request != '0) begin
                    lock_recent <= lock_grant | (lock_grant - 1'b1);
                end
            end
            else if ((owner & lock_request) == '0) begin
                owner <= '0;
                locked <= '0;
            end
            else begin
                // The last foreign store was accepted on the edge that set
                // owner and lands two edges later, when locked rises.
                settled <= 1'b1;
                if (settled) begin
                    locked <= owner;
                end
            end
        end
    end
    always_ff @(posedge clk) begin
        ordered <= '0;
        for (int s = 0; s < SOURCES; s++) begin
            if (grant[s]) begin
                ordered <= stores[s];
            end
        end
    end

    // ---- Copies ----
    logic port_read;            // the memory port waits to read copy 0; otherwise the debug port reads
    logic port_read_accepted;
    logic [ADDRESS_W-1:0] port_read_address;
    logic port_data_valid;
    logic debug_data_valid;
    beat_t port_data;
    logic [NUM_HARTS-1:0] second_port_free;
    for (genvar h = 0; h < NUM_HARTS; h++) begin : copies
        mirror_request_t tile;
        logic apply;
        logic own;
        store_t applied;
        logic fill_reading;
        logic [1:0] port_reading;   // debug port, memory port
        logic fill_returning;
        logic [1:0] port_returning;
        beat_t second_data;
        beat_t load_data;
        logic fill_done;
        beat_t fill_data;
        assign tile = mirrors[h].mirror_request;
        assign request[h] = tile.store_valid;
        assign stores[h].address = tile.store_address[3 +: ADDRESS_W];
        assign stores[h].data = tile.store_data;
        assign stores[h].mask = tile.store_mask;
        assign lock_request[h] = tile.lock;
        assign second_port_free[h] = !ordered_valid && !tile.fill_valid;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                apply <= 1'b0;
                own <= 1'b0;
                fill_reading <= 1'b0;
                fill_returning <= 1'b0;
                fill_done <= 1'b0;
            end
            else begin
                apply <= ordered_valid;
                own <= ordered_source[h];
                fill_reading <= !ordered_valid && tile.fill_valid;
                fill_returning <= fill_reading;
                fill_done <= fill_returning;
            end
        end
        always_ff @(posedge clk) begin
            applied <= ordered;
            if (!ordered_valid) begin
                applied.address <= tile.fill_valid || h != 0 ? tile.fill_address[3 +: ADDRESS_W] : port_read_address;
            end
            applied.mask <= ordered_valid ? ordered.mask : '0;
            port_reading <= {2{h == 0 && second_port_free[h]}} & {!port_read, port_read};
            port_returning <= port_reading;
            fill_data <= second_data;
        end
        if (h == 0) begin : memory_port
            assign port_data = fill_data;
            always_ff @(posedge clk) begin
                {debug_data_valid, port_data_valid} <= port_returning;
            end
        end

        mirror_copy #(.WORDS(WORDS), .INIT_FILE(MEM_INIT_FILE)) copy (
            .clk(clk), .read_address(tile.load_address[3 +: ADDRESS_W]), .read_data(load_data),
            .port_address(applied.address), .port_write(applied.mask), .port_write_data(applied.data),
            .port_read_data(second_data)
        );

        assign mirrors[h].mirror_response = '{
            load_data: load_data,
            store_ready: grant[h],
            store_landing: apply && own,
            fill_ready: !ordered_valid,
            fill_data_valid: fill_done,
            fill_data: fill_data,
            locked: locked[h],
            observed_write: apply && !own,
            observed_address: cache_beat_address_t'(applied.address),
            observed_mask: applied.mask
        };
    end

    // ---- Memory port and debug port ----
    typedef enum logic [2:0] {IDLE, READ, READING, WRITE, WRITING, RESPOND, REJECT} port_state_t;
    port_state_t state;
    logic [1:0] landing_count; // edges since the write was accepted
    beat_t read_data;
    logic in_range;
    assign in_range = 32'(ramif.address[28:3]) < WORDS;
    assign request[NUM_HARTS] = state == WRITE;
    assign stores[NUM_HARTS].address = ramif.address[3 +: ADDRESS_W];
    assign stores[NUM_HARTS].data = ramif.write_data;
    assign stores[NUM_HARTS].mask = ramif.byte_enable;
    assign port_read = state == READ;
    assign port_read_accepted = port_read && second_port_free[0];
    assign port_read_address = port_read ? ramif.address[3 +: ADDRESS_W] : ADDRESS_W'(dbg_addr >> 1);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
            landing_count <= '0;
        end
        else begin
            landing_count <= landing_count + 2'd1;
            case (state)
                IDLE: begin
                    if (ramif.valid) begin
                        if (ramif.operation == MEMORY_INVALID || !in_range) begin
                            state <= REJECT;
                        end
                        else if (ramif.operation == MEMORY_WRITE) begin
                            state <= WRITE;
                        end
                        else begin
                            state <= READ;
                        end
                    end
                end

                READ: begin
                    if (port_read_accepted) begin
                        state <= READING;
                    end
                end

                READING: begin
                    if (port_data_valid) begin
                        state <= RESPOND;
                    end
                end

                WRITE: begin
                    landing_count <= '0;
                    if (grant[NUM_HARTS]) begin
                        state <= WRITING;
                    end
                end

                WRITING: begin
                    if (landing_count == 2'd3) begin
                        state <= RESPOND;
                    end
                end

                default: begin
                    state <= IDLE;
                end
            endcase
        end
    end
    always_ff @(posedge clk) begin
        if (port_data_valid) begin
            read_data <= port_data;
        end
    end
    assign ramif.complete = state == RESPOND || state == REJECT;
    assign ramif.error = state == REJECT;
    assign ramif.read_data = read_data;

    always_ff @(posedge clk) begin
        if (debug_data_valid) begin
            dbg_data_out <= 32'(dbg_addr) >= 2 * WORDS ? '0 : dbg_addr[0] ? port_data[63:32] : port_data[31:0];
        end
    end

`ifndef SYNTHESIS
    // Simulation helpers read a reference copy that follows the store order.
    // An update through them replaces the contents of every copy at the end of
    // the same time step.
    /* verilator lint_off BLKSEQ */
    beat_t reference [WORDS];
    int updates;
    initial begin
        updates = 0;
        for (int w = 0; w < WORDS; w++) begin
            reference[w] = '0;
        end
        if (MEM_INIT_FILE != "") begin
            load_image(MEM_INIT_FILE);
        end
    end
    always @(posedge clk) begin
        for (int b = 0; b < BEAT_BYTES; b++) begin
            if (ordered_valid && ordered.mask[b]) begin
                reference[ordered.address][8*b +: 8] = ordered.data[8*b +: 8];
            end
        end
    end

    function automatic riscv_pkg::word_t inspect_word(input int unsigned word_address);
        return word_address[0] ? reference[word_address >> 1][63:32] : reference[word_address >> 1][31:0];
    endfunction

    task automatic poke_word(input int unsigned word_address, input riscv_pkg::word_t value);
        if (word_address[0]) begin
            reference[word_address >> 1][63:32] = value;
        end
        else begin
            reference[word_address >> 1][31:0] = value;
        end
        updates = updates + 1;
    endtask

    task automatic load_image(input string path);
        riscv_pkg::word_t image [2*WORDS];
        $readmemh(path, image);
        for (int w = 0; w < 2 * WORDS; w++) begin
            poke_word(w, image[w]);
        end
    endtask

    localparam int FIRST_WORDS = WORDS > 16384 ? 16384 : WORDS;
    for (genvar h = 0; h < NUM_HARTS; h++) begin : refresh
        for (genvar b = 0; b < BEAT_BYTES; b++) begin : lanes
            always @(updates) begin
                for (int w = 0; w < FIRST_WORDS; w++) begin
                    copies[h].copy.first.lanes[b].storage[w] = reference[w][8*b +: 8];
                end
            end
            if (WORDS > FIRST_WORDS) begin : extended
                always @(updates) begin
                    for (int w = FIRST_WORDS; w < WORDS; w++) begin
                        copies[h].copy.extended.second.lanes[b].storage[w-FIRST_WORDS] = reference[w][8*b +: 8];
                    end
                end
            end
        end
    end
    /* verilator lint_on BLKSEQ */
`endif
endmodule
