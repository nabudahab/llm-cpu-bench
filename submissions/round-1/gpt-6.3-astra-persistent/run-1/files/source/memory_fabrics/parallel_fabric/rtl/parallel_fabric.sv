`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "memory_map_pkg.vh"

// NUM_TILES harts share clk and asynchronous active-low n_rst with RAM.
// The parallel port orders loads before the winning store on each edge
// (coherent_bus_if.vh). A separate arbiter sends instruction fills and
// non-RAM data beats to the blocking system bus (cache_fabric_if.vh).
module parallel_fabric #(
    parameter int NUM_TILES = 4
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.fabric cache_bus[NUM_TILES],
    coherent_bus_if.bus coherent[NUM_TILES],
    memory_port_if.requester ramif
);
    import riscv_pkg::*;
    import coherence_pkg::*;
    import memory_bus_pkg::*;
    import memory_map_pkg::RAM_BASE;

    typedef logic [NUM_TILES-1:0] owners_t;

    // A mask of ports above the previous winner gives them priority. If
    // none requests service, wrap around and take the lowest request.
    function automatic owners_t choose(input owners_t active, input owners_t priority_mask);
        owners_t eligible;
        eligible = (active & priority_mask) != '0 ? active & priority_mask : active;
        return eligible & -eligible;
    endfunction

    function automatic owners_t following(input owners_t winner);
        return ~(winner | (winner - 1'b1));
    endfunction

    parallel_request_t request[NUM_TILES];
    owners_t contenders;
    owners_t active;
    owners_t winner;
    owners_t granted;
    owners_t permitted;
    owners_t reserved;
    owners_t matched;
    logic [31:2] reservation[NUM_TILES];
    parallel_request_t selected;

    logic commit_store;
    logic start_amo;
    localparam logic [4:0] SWAP = 5'b00001; // AMOSWAP.W funct5

    // SELECT orders a store, LR, SC or exchange immediately. The other
    // AMOs sample the old word in SELECT and keep the port for REPLACE.
    // Loads remain free to observe the old word until the replacement edge.
    typedef enum logic {SELECT, REPLACE} atomic_state_t;
    atomic_state_t state;
    word_t old_word;
    word_t new_word;
    word_t operand;
    word_t selected_word;
    logic [4:0] operation;
    beat_t sample;
    logic signed_less;
    logic unsigned_less;

    // Register the port selected for the next cycle. Its owner can
    // abandon the slot on a redirect or fault. Only valid authorizes
    // a side effect, and an AMO holds its slot through replacement.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            winner <= '0;
        end
        else if ((state == SELECT && !start_amo) || state == REPLACE) begin
            winner <= choose(contenders, following(winner));
        end
    end
    always_comb begin
        selected = '0;
        sample = '0;
        for (int hart = 0; hart < NUM_TILES; hart++) begin
            selected |= request[hart] & {$bits(parallel_request_t){winner[hart]}};
            sample |= ramif.direct_data[hart] & {BEAT_W{winner[hart]}};
        end
    end

    // Only a replacement computed from the old value needs a second edge.
    function automatic logic needs_alu(input parallel_request_t request_word);
        return request_word.atomic && !(request_word.operation inside {LR, SC, SWAP});
    endfunction

    assign start_amo = selected.valid && needs_alu(selected);
    assign commit_store = |permitted;

    // A word reservation covers four bytes. A peer's write to even one of
    // them breaks it. Every SC consumes its own reservation, including a
    // failed attempt at a different address.
    for (genvar hart = 0; hart < NUM_TILES; hart++) begin : ports
        logic overlap;
        logic multi_cycle;
        logic slot;
        logic lr;
        logic sc;
        assign request[hart] = coherent[hart].parallel_request;
        assign contenders[hart] = coherent[hart].next_store;
        assign active[hart] = request[hart].valid;
        assign lr = request[hart].atomic && request[hart].operation == LR;
        assign sc = request[hart].atomic && request[hart].operation == SC;
        assign multi_cycle = needs_alu(request[hart]);
        assign slot = winner[hart] && ((state == SELECT && !multi_cycle) || state == REPLACE);
        assign granted[hart] = slot && active[hart];
        assign permitted[hart] = granted[hart] && !lr && (!sc || matched[hart]);
        // A stalled LR or AMO samples the held address again so the
        // grant edge consumes the word after every earlier write.
        assign ramif.direct_address[hart] = (active[hart] && request[hart].atomic && !granted[hart] ?
            request[hart].address : coherent[hart].lookahead_address) - RAM_BASE;
        assign coherent[hart].parallel_reply.replacement = state == REPLACE ? new_word : selected_word;
        assign coherent[hart].parallel_reply.data = ramif.direct_data[hart];
        assign coherent[hart].parallel_reply.grant = slot;
        assign coherent[hart].parallel_reply.sc_failed = !matched[hart];
        assign matched[hart] = reserved[hart] && reservation[hart] == request[hart].address[31:2];
        assign overlap = reservation[hart][31:3] == selected.address[31:3] &&
            (reservation[hart][2] ? |selected.lanes[7:4] : |selected.lanes[3:0]);

        assign coherent[hart].shared = 1'b0;
        assign coherent[hart].upgrade_wait = 1'b0;
        assign coherent[hart].snoop_command = SNOOP_NONE;
        assign coherent[hart].snoop_address = '0;
        assign coherent[hart].lock_wait = 1'b0;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                reserved[hart] <= 1'b0;
                reservation[hart] <= '0;
            end
            else if (granted[hart] && lr) begin
                reservation[hart] <= request[hart].address[31:2];
                reserved[hart] <= 1'b1;
            end
            else if ((granted[hart] && sc) || (commit_store && !granted[hart] && overlap)) begin
                reserved[hart] <= 1'b0;
            end
        end
    end

    // Lookahead supplies the old word on admission. Keep it beside
    // the operand, leaving a full cycle for the atomic ALU.
    assign selected_word = selected.address[2] ? selected.data[63:32] : selected.data[31:0];
    always_ff @(posedge clk) begin
        if (state == SELECT) begin
            operand <= selected_word;
            operation <= selected.operation;
            old_word <= selected.address[2] ? sample[63:32] : sample[31:0];
        end
    end
    assign signed_less = $signed(old_word) < $signed(operand);
    assign unsigned_less = old_word < operand;
    always_comb begin
        case (operation)
            5'b00000: begin // AMOADD.W
                new_word = old_word + operand;
            end

            5'b00100: begin // AMOXOR.W
                new_word = old_word ^ operand;
            end

            5'b01000: begin // AMOOR.W
                new_word = old_word | operand;
            end

            5'b01100: begin // AMOAND.W
                new_word = old_word & operand;
            end

            5'b10000: begin // AMOMIN.W
                new_word = signed_less ? old_word : operand;
            end

            5'b10100: begin // AMOMAX.W
                new_word = signed_less ? operand : old_word;
            end

            5'b11000: begin // AMOMINU.W
                new_word = unsigned_less ? old_word : operand;
            end

            5'b11100: begin // AMOMAXU.W
                new_word = unsigned_less ? operand : old_word;
            end

            default: begin
                new_word = operand;
            end
        endcase
    end

    assign ramif.direct_write_address = selected.address - RAM_BASE;
    assign ramif.direct_write_data = state == REPLACE ? {2{new_word}} : selected.data;
    assign ramif.direct_lanes = commit_store ? selected.lanes : '0;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= SELECT;
        end
        else begin
            state <= state == SELECT && start_amo ? REPLACE : SELECT;
        end
    end

    // The router accepts one beat at a time. Capture the request, hold it
    // until completion and register its reply so peripheral backpressure
    // never reaches the tile's issue logic directly.
    typedef struct packed {
        memory_operation_t operation;
        word_t address;
        beat_t data;
        byte_mask_t mask;
    } command_t;
    owners_t waiting;
    owners_t next_mask;
    owners_t choice;
    owners_t receiver;
    command_t command[NUM_TILES];
    command_t chosen;
    command_t pending;
    logic answering;
    logic failed;
    beat_t value;

    for (genvar hart = 0; hart < NUM_TILES; hart++) begin : channels
        logic data_active;
        logic data_store;
        logic reply;

        // Register the non-RAM decode before arbitrating. The tile
        // holds the address, mask and payload until data_wait falls.
        // Drop the qualifier on the response edge so a back-to-back
        // request can choose a different operation.
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                data_active <= 1'b0;
                data_store <= 1'b0;
            end
            else begin
                data_active <= cache_bus[hart].data_wait &&
                    (cache_bus[hart].data_read || cache_bus[hart].data_write);
                data_store <= cache_bus[hart].data_write;
            end
        end

        assign waiting[hart] = data_active || cache_bus[hart].instruction_read;
        assign command[hart].operation = data_active ?
            (data_store ? MEMORY_WRITE : MEMORY_READ) : MEMORY_FETCH;
        assign command[hart].address = data_active ? cache_bus[hart].data_address :
            cache_bus[hart].instruction_address;
        assign command[hart].data = cache_bus[hart].data_write_data;
        assign command[hart].mask = data_active ? cache_bus[hart].data_mask : '1;
        assign reply = answering && receiver[hart];
        assign cache_bus[hart].instruction_wait = !(reply && pending.operation == MEMORY_FETCH);
        assign cache_bus[hart].data_wait = !(reply && pending.operation != MEMORY_FETCH);
        assign cache_bus[hart].instruction_data = value;
        assign cache_bus[hart].data_read_data = value;
        assign cache_bus[hart].instruction_error = failed;
        assign cache_bus[hart].data_error = failed;
    end

    assign choice = choose(waiting, next_mask);
    always_comb begin
        chosen = '0;
        for (int hart = 0; hart < NUM_TILES; hart++) begin
            chosen |= command[hart] & {$bits(command_t){choice[hart]}};
        end
    end

    assign ramif.operation = pending.operation;
    assign ramif.address = pending.address;
    assign ramif.byte_enable = pending.mask;
    assign ramif.write_data = pending.data;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ramif.valid <= 1'b0;
            answering <= 1'b0;
            next_mask <= '0;
            receiver <= '0;
            pending <= '0;
            failed <= 1'b0;
            value <= '0;
        end
        else if (answering) begin
            answering <= 1'b0;
        end
        else if (ramif.valid) begin
            if (ramif.complete) begin
                ramif.valid <= 1'b0;
                value <= ramif.read_data;
                failed <= ramif.error;
                answering <= 1'b1;
            end
        end
        else if (|waiting) begin
            pending <= chosen;
            ramif.valid <= 1'b1;
            receiver <= choice;
            next_mask <= following(choice);
        end
    end
endmodule
