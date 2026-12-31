`include "cache_fabric_if.vh"
`include "memory_bus_pkg.vh"
`include "memory_port_if.vh"
`include "line_memory_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// Connects NUM_TILES harts with write-through caches to one RAM and the system bus
// (line port of cache_fabric_if.vh). All harts share clk; n_rst is an asynchronous
// active-low reset.
//
// Every access takes a slot of one pipeline that never stalls, and the order of the
// slots is the global memory order. A slot holds at most one line read, or the reply
// of the special unit, and one store; the read is older than the store.
//   S1 arbitrate; S2 select address and store data; S3 RAM samples them;
//   S4 RAM output; S5 replies and invalidations reach the tiles.
// The special unit executes one LR/SC/AMO, bus access or ROM fetch at a time. Its AMO
// and SC keep other stores out from their read slot to their write slot.
module broadcast_fabric #(
    parameter int NUM_TILES = 2
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.line_fabric cache_bus[NUM_TILES],
    memory_port_if.requester ramif,
    line_memory_if.requester line_memory
);
    import memory_bus_pkg::*;
    import memory_map_pkg::*;

    localparam int RAM_W = $clog2(soc_config_pkg::RAM_BYTES);
    localparam int TILE_W = NUM_TILES > 1 ? $clog2(NUM_TILES) : 1;
    typedef logic [TILE_W-1:0] tile_t;
    typedef logic [NUM_TILES-1:0] tiles_t;

    typedef struct packed {
        logic [RAM_W-1:3] address;
        logic [63:0] data;
        logic [7:0] mask;
    } store_t;

    // Tile signals as vectors, one element per hart.
    tiles_t fetch_read;
    logic [NUM_TILES-1:0][31:5] fetch_line;
    tiles_t data_request;
    line_kind_t [NUM_TILES-1:0] data_kind;
    logic [NUM_TILES-1:0][4:0] data_function;
    logic [NUM_TILES-1:0][31:0] data_address;
    logic [NUM_TILES-1:0][63:0] data_payload;
    logic [NUM_TILES-1:0][7:0] data_mask;
    store_t [NUM_TILES-1:0] store_head;
    tiles_t store_waiting;
    tiles_t fetch_grant;
    tiles_t data_grant;
    tiles_t fetch_done;
    tiles_t data_done;

    // One request occupies a slot, which moves one stage per cycle from S1 to S5.
    typedef struct packed {
        logic read;           // reads a RAM line
        logic special;        // carries the special unit's reply
        logic reply;          // completes a tile request
        logic is_fetch;
        logic is_reserve;     // LR
        tile_t tile;
        logic store;          // from a store queue
        logic exclusive;      // AMO or successful SC write
        tile_t store_tile;
    } slot_t;
    slot_t s1;
    slot_t s2;
    slot_t s3;
    slot_t s4;
    slot_t s5;
    logic [RAM_W-1:5] s3_read_line;
    logic [RAM_W-1:5] s4_read_line;
    store_t s3_store;
    logic [RAM_W-1:5] s4_store_line;
    logic [RAM_W-1:5] s5_store_line;
    logic [255:0] s5_data;
    logic s5_error;

    // Special unit: requests other than plain line reads and queued stores.
    typedef enum logic [3:0] {
        SPECIAL_IDLE,
        SPECIAL_DECODE,
        SPECIAL_READ,       // request the read slot of an LR, SC or AMO
        SPECIAL_WAIT_1,     // S2
        SPECIAL_WAIT_2,     // S3
        SPECIAL_CAPTURE,    // S4: RAM output valid
        SPECIAL_COMPUTE,
        SPECIAL_WRITE,      // take the write slot, which also carries the reply
        SPECIAL_BUS,
        SPECIAL_REPLY
    } special_state_t;
    special_state_t special_state;
    tile_t special_tile;
    logic special_is_fetch;
    line_kind_t special_kind;
    logic [4:0] special_function;
    logic [31:0] special_address;
    logic [63:0] special_payload;
    logic [7:0] special_mask;
    logic [1:0] special_beat;
    logic special_error;
    logic [255:0] special_line;    // reply
    logic [31:0] special_old;
    logic [31:0] special_new;
    logic special_success;         // SC keeps its reservation
    logic special_reading;
    logic special_replying;
    logic special_writing;
    logic stores_blocked;

    for (genvar tile = 0; tile < NUM_TILES; tile++) begin : tiles
        // A request stays up through its completion; granted hides it meanwhile.
        logic fetch_granted;
        logic data_granted;
        logic [4:0] head;
        logic [4:0] tail;
        logic pop;
        logic empty;
        logic [5:0] waiting;    // entries without a slot
        store_t head_entry;

        assign fetch_read[tile] = cache_bus[tile].instruction_read && !fetch_granted;
        assign fetch_line[tile] = cache_bus[tile].instruction_address[31:5];
        assign data_request[tile] = (cache_bus[tile].data_read || cache_bus[tile].data_write) && !data_granted && empty;
        assign data_kind[tile] = cache_bus[tile].line_kind;
        assign data_function[tile] = cache_bus[tile].line_function;
        assign data_address[tile] = cache_bus[tile].data_address;
        assign data_payload[tile] = cache_bus[tile].data_write_data;
        assign data_mask[tile] = cache_bus[tile].data_mask;

        assign fetch_done[tile] = s5.reply && s5.is_fetch && s5.tile == tile_t'(tile);
        assign data_done[tile] = s5.reply && !s5.is_fetch && s5.tile == tile_t'(tile);
        assign cache_bus[tile].instruction_wait = !fetch_done[tile];
        assign cache_bus[tile].instruction_error = s5_error;
        assign cache_bus[tile].instruction_data = s5_data[63:0];
        assign cache_bus[tile].data_wait = !data_done[tile];
        assign cache_bus[tile].data_error = s5_error;
        assign cache_bus[tile].data_read_data = s5_data[63:0];
        assign cache_bus[tile].line_valid = fetch_done[tile] || data_done[tile];
        assign cache_bus[tile].line_is_fetch = s5.is_fetch;
        assign cache_bus[tile].line_error = s5_error;
        assign cache_bus[tile].line_data = s5_data;
        assign cache_bus[tile].line_soon = s3.reply && !s3.is_fetch && s3.tile == tile_t'(tile);
        assign cache_bus[tile].store_credit = s5.store && s5.store_tile == tile_t'(tile);
        assign cache_bus[tile].invalidate_valid = s5.exclusive || (s5.store && s5.store_tile != tile_t'(tile));
        assign cache_bus[tile].invalidate_line = {RAM_BASE[31:RAM_W], s5_store_line};

        store_queue_ram #(.WIDTH($bits(store_t))) queue (
            .clk(clk), .write_enable(cache_bus[tile].store_push), .write_index(tail),
            .write_data({cache_bus[tile].store_address[RAM_W-1:3], cache_bus[tile].store_data, cache_bus[tile].store_mask}),
            .read_index(head), .read_data(head_entry)
        );
        assign store_head[tile] = head_entry;
        assign pop = s2.store && s2.store_tile == tile_t'(tile);
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                head <= '0;
                tail <= '0;
                fetch_granted <= 1'b0;
                data_granted <= 1'b0;
            end
            else begin
                head <= head + 5'(pop);
                tail <= tail + 5'(cache_bus[tile].store_push);
                if (fetch_done[tile]) begin
                    fetch_granted <= 1'b0;
                end
                else if (fetch_grant[tile]) begin
                    fetch_granted <= 1'b1;
                end
                if (data_done[tile]) begin
                    data_granted <= 1'b0;
                end
                else if (data_grant[tile]) begin
                    data_granted <= 1'b1;
                end
            end
        end
        // An entry leaves the count in S1 and the RAM in S2.
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                waiting <= '0;
            end
            else begin
                waiting <= waiting + 6'(cache_bus[tile].store_push) - 6'(s1.store && s1.store_tile == tile_t'(tile));
            end
        end
        assign empty = waiting == '0;
        assign store_waiting[tile] = !empty;
    end

    // S1: arbitration.
    tiles_t line_request;      // RAM reads, one bit per tile
    tiles_t fetch_request;
    tiles_t special_request;
    tiles_t special_fetch;
    tile_t read_last;
    tile_t fetch_last;
    tile_t store_last;
    tile_t special_last;
    tile_t special_choice;

    // The requester that follows last, cyclically; last itself has the lowest priority.
    function automatic tile_t rotate(input tiles_t requests, input tile_t last);
        tile_t first;
        tile_t after;
        logic found;
        first = '0;
        after = '0;
        found = 1'b0;
        for (int i = NUM_TILES - 1; i >= 0; i--) begin
            if (requests[i]) begin
                first = tile_t'(i);
                if (i > 32'(last)) begin
                    after = tile_t'(i);
                    found = 1'b1;
                end
            end
        end
        return found ? after : first;
    endfunction

    always_comb begin
        for (int i = 0; i < NUM_TILES; i++) begin
            line_request[i] = data_request[i] && data_kind[i] == REQUEST_LINE;
            fetch_request[i] = fetch_read[i] && fetch_line[i][31];
            special_fetch[i] = fetch_read[i] && !fetch_line[i][31];
            special_request[i] = (data_request[i] && data_kind[i] != REQUEST_LINE) || special_fetch[i];
        end
    end
    assign special_reading = special_state == SPECIAL_READ;
    assign special_writing = special_state == SPECIAL_WRITE;
    assign special_replying = special_writing || special_state == SPECIAL_REPLY;

    always_comb begin
        s1 = '0;
        fetch_grant = '0;
        data_grant = '0;
        s1.tile = special_tile;
        if (special_replying) begin
            s1.special = 1'b1;
            s1.reply = 1'b1;
            s1.is_fetch = special_is_fetch;
        end
        else if (special_reading) begin
            s1.read = 1'b1;
            // LR completes with its read; SC and AMO complete with their write.
            s1.reply = special_kind == REQUEST_LR;
            s1.is_reserve = special_kind == REQUEST_LR;
        end
        else if (line_request != '0) begin
            s1.read = 1'b1;
            s1.reply = 1'b1;
            s1.tile = rotate(line_request, read_last);
            data_grant[s1.tile] = 1'b1;
        end
        else if (fetch_request != '0) begin
            s1.read = 1'b1;
            s1.reply = 1'b1;
            s1.is_fetch = 1'b1;
            s1.tile = rotate(fetch_request, fetch_last);
            fetch_grant[s1.tile] = 1'b1;
        end
        s1.store = store_waiting != '0 && !stores_blocked;
        s1.store_tile = rotate(store_waiting, store_last);
        s1.exclusive = special_writing && special_success;

        if (special_state == SPECIAL_IDLE && special_request != '0) begin
            if (data_request[special_choice] && data_kind[special_choice] != REQUEST_LINE) begin
                data_grant[special_choice] = 1'b1;
            end
            else begin
                fetch_grant[special_choice] = 1'b1;
            end
        end
    end
    assign special_choice = rotate(special_request, special_last);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2 <= '0;
            s3 <= '0;
            s4 <= '0;
            s5 <= '0;
            read_last <= '0;
            fetch_last <= '0;
            store_last <= '0;
        end
        else begin
            s2 <= s1;
            s3 <= s2;
            s4 <= s3;
            s5 <= s4;
            if (s1.read && !special_reading) begin
                if (s1.is_fetch) begin
                    fetch_last <= s1.tile;
                end
                else begin
                    read_last <= s1.tile;
                end
            end
            if (s1.store) begin
                store_last <= s1.store_tile;
            end
        end
    end

    // S2: address and store data.
    logic special_reading_s2;
    always_ff @(posedge clk) begin
        s3_read_line <= special_reading_s2 ? special_address[RAM_W-1:5] :
            s2.is_fetch ? fetch_line[s2.tile][RAM_W-1:5] : data_address[s2.tile][RAM_W-1:5];
        s3_store <= store_head[s2.store_tile];
        if (s2.exclusive) begin
            s3_store.address <= special_address[RAM_W-1:3];
            s3_store.data <= {2{special_new}};
            s3_store.mask <= special_mask;
        end
    end
    always_ff @(posedge clk) begin
        special_reading_s2 <= special_reading;
    end

    // S3: the RAM samples the request, and reservations are made and checked.
    assign line_memory.read_enable = s3.read;
    assign line_memory.read_line = 27'(s3_read_line);
    assign line_memory.write_enable = s3.store || s3.exclusive;
    assign line_memory.write_address = 29'(s3_store.address);
    assign line_memory.write_data = s3_store.data;
    assign line_memory.write_mask = s3_store.mask;

    // A reservation ends with a write to its line by another hart, including one in
    // the slot of the LR itself, and with any SC of its own hart.
    tiles_t reserved;
    logic [NUM_TILES-1:0][RAM_W-1:5] reservation;
    logic special_checking;    // the SC's read slot is in S3
    assign special_checking = special_state == SPECIAL_WAIT_2 && special_kind == REQUEST_SC;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reserved <= '0;
            reservation <= '0;
            special_success <= 1'b0;
        end
        else begin
            for (int i = 0; i < NUM_TILES; i++) begin
                logic [RAM_W-1:5] line;
                logic valid;
                line = reservation[i];
                valid = reserved[i];
                if (s3.read && s3.is_reserve && s3.tile == tile_t'(i)) begin
                    line = s3_read_line;
                    valid = 1'b1;
                end
                if ((s3.exclusive || (s3.store && s3.store_tile != tile_t'(i))) && s3_store.address[RAM_W-1:5] == line) begin
                    valid = 1'b0;
                end
                if (special_checking && special_tile == tile_t'(i)) begin
                    valid = 1'b0;
                end
                reservation[i] <= line;
                reserved[i] <= valid;
            end
            if (special_state == SPECIAL_WAIT_2) begin
                special_success <= special_kind == REQUEST_AMO ||
                    (reserved[special_tile] && reservation[special_tile] == special_address[RAM_W-1:5]);
            end
        end
    end

    // S4: RAM output.
    always_ff @(posedge clk) begin
        s4_store_line <= s3_store.address[RAM_W-1:5];
        s5_store_line <= s4_store_line;
        s5_data <= s4.special ? special_line : line_memory.read_data;
        s5_error <= s4.special && special_error;
    end

    logic [31:0] amo_operand;
    logic [31:0] amo_result;
    logic amo_less;
    assign amo_operand = special_payload[31:0];
    assign amo_less = {special_old[31] ^ !special_function[3], special_old[30:0]} <
        {amo_operand[31] ^ !special_function[3], amo_operand[30:0]};
    always_comb begin
        case (special_function)
            5'b00000: begin
                amo_result = special_old + amo_operand;
            end

            5'b00100: begin
                amo_result = special_old ^ amo_operand;
            end

            5'b01100: begin
                amo_result = special_old & amo_operand;
            end

            5'b01000: begin
                amo_result = special_old | amo_operand;
            end

            5'b10000, 5'b11000: begin // amomin, amominu
                amo_result = amo_less ? special_old : amo_operand;
            end

            5'b10100, 5'b11100: begin // amomax, amomaxu
                amo_result = amo_less ? amo_operand : special_old;
            end

            default: begin // amoswap and sc
                amo_result = amo_operand;
            end
        endcase
    end

    logic [31:0] read_word;
    assign read_word = line_memory.read_data[32*special_address[4:2] +: 32];
    assign ramif.valid = special_state == SPECIAL_BUS && !special_address[31];
    assign ramif.operation = special_is_fetch ? MEMORY_FETCH : special_kind == REQUEST_BUS_WRITE ? MEMORY_WRITE : MEMORY_READ;
    // Everything below 2^31 is outside RAM. The router has no RAM request from here.
    assign ramif.address = {1'b0, special_address[30:5], special_is_fetch ? special_beat : special_address[4:3], 3'b000};
    assign ramif.byte_enable = special_is_fetch ? 8'hff : special_mask;
    assign ramif.write_data = special_payload;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            special_state <= SPECIAL_IDLE;
            stores_blocked <= 1'b0;
            special_last <= '0;
        end
        else begin
            case (special_state)
                SPECIAL_IDLE: begin
                    if (special_request != '0) begin
                        special_state <= SPECIAL_DECODE;
                        special_last <= special_choice;
                    end
                end

                SPECIAL_DECODE: begin
                    if (special_is_fetch || data_kind[special_tile] == REQUEST_BUS_READ ||
                        data_kind[special_tile] == REQUEST_BUS_WRITE) begin
                        special_state <= SPECIAL_BUS;
                    end
                    else begin
                        special_state <= SPECIAL_READ;
                        stores_blocked <= data_kind[special_tile] != REQUEST_LR;
                    end
                end

                SPECIAL_READ: begin
                    special_state <= special_kind == REQUEST_LR ? SPECIAL_IDLE : SPECIAL_WAIT_1;
                end

                SPECIAL_WAIT_1: begin
                    special_state <= SPECIAL_WAIT_2;
                end

                SPECIAL_WAIT_2: begin
                    special_state <= SPECIAL_CAPTURE;
                end

                SPECIAL_CAPTURE: begin
                    special_state <= SPECIAL_COMPUTE;
                end

                SPECIAL_COMPUTE: begin
                    special_state <= SPECIAL_WRITE;
                end

                SPECIAL_WRITE: begin
                    stores_blocked <= 1'b0;
                    special_state <= SPECIAL_IDLE;
                end

                SPECIAL_BUS: begin
                    if (special_address[31] || (ramif.complete && (ramif.error || !special_is_fetch || special_beat == 2'd3))) begin
                        special_state <= SPECIAL_REPLY;
                    end
                end

                default: begin
                    special_state <= SPECIAL_IDLE;
                end
            endcase
        end
    end

    // The reply registers feed S4 three cycles after the reply's slot, so a new request
    // may overwrite them only after that; SPECIAL_DECODE is late enough for the line and
    // error, which change in SPECIAL_BUS and SPECIAL_COMPUTE at the earliest.
    always_ff @(posedge clk) begin
        case (special_state)
            SPECIAL_IDLE: begin
                special_tile <= special_choice;
                special_is_fetch <= !(data_request[special_choice] && data_kind[special_choice] != REQUEST_LINE);
            end

            SPECIAL_DECODE: begin
                special_kind <= data_kind[special_tile];
                special_function <= data_function[special_tile];
                special_address <= special_is_fetch ? {fetch_line[special_tile], 5'b0} : data_address[special_tile];
                special_payload <= data_payload[special_tile];
                special_mask <= data_mask[special_tile];
                special_beat <= '0;
            end

            SPECIAL_CAPTURE: begin
                special_old <= read_word;
            end

            SPECIAL_COMPUTE: begin
                special_new <= amo_result;
                special_line <= {8{special_kind == REQUEST_SC ? 32'(!special_success) : special_old}};
                special_error <= 1'b0;
            end

            SPECIAL_BUS: begin
                special_error <= special_address[31] || ramif.error;
                if (ramif.complete) begin
                    special_beat <= special_beat + 2'd1;
                    if (special_is_fetch) begin
                        special_line[64*special_beat +: 64] <= ramif.read_data;
                    end
                    else begin
                        special_line <= {4{ramif.read_data}};
                    end
                end
            end

            default: begin
            end
        endcase
    end
endmodule
