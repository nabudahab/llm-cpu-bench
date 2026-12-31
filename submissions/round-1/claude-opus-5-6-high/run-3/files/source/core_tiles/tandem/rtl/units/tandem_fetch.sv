`include "tandem_pkg.vh"

// Instruction fetch: a direct-mapped instruction cache read 64 bits per
// cycle, a tagged branch target buffer that redirects the next cycle's fetch,
// a return stack and a queue of fetched instructions whose front pair is held
// in flip-flops.
//
// Control inputs, highest priority first; each drops the queue and everything
// being fetched:
//   restart.redirect  fetch from restart.next_pc and leave the halted state
//   halt              stop fetching until restart
//   late.redirect     from the second branch stage
//   early.redirect    from the first branch stage
// The update fields take effect with or without a redirect and in the same
// order of priority; push accompanies a redirect.
//
// front[0] is the oldest of available instructions; taken says how many leave
// at the clk edge.
//
// fill_request asks for the 64-bit word at fill_address until fill_ready.
// fill_valid delivers the words in request order, any number of cycles later.
// invalidate, high for one cycle while halted and idle, discards the cache;
// idle returns once fetch may restart. Reset clears the cache and leaves fetch
// halted.
module tandem_fetch import tandem_pkg::*; #(
    parameter int RAM_WORDS = 32768,
    parameter int ROM_WORDS = 2048,
    parameter int CACHE_INDEX_W = 11, // 64-bit words, as a power of two
    parameter int TARGET_INDEX_W = 7, // branch target buffer rows of two entries
    parameter int DIRECTION_INDEX_W = 5 // address bits that select a direction counter
) (
    input logic clk,
    input logic n_rst,
    input transfer_t early,
    input transfer_t late,
    input transfer_t restart,
    input logic halt,
    input logic invalidate,
    output logic idle,

    output logic [1:0] available, // [0]: at least one, [1]: at least two
    output fetched_t front [2],
    input logic [1:0] taken,

    output logic fill_request,
    output logic [PC_W-1:1] fill_address,
    input logic fill_ready,
    input logic fill_valid,
    input logic [63:0] fill_data
);
    // ---- Next fetch address ----
    typedef enum logic [1:0] {
        CLEAR,  // writing invalid tags
        HALTED,
        RUN,
        MISS    // waiting for the fill engine
    } state_t;
    state_t state;
    cpc_t pc;            // address whose cache output is present in RUN
    cpc_t next_pc;
    cpc_t miss_pc;
    logic [2:0] miss_ras;
    logic missed;        // the previous cycle's lookup missed
    logic room;          // the queue can take this cycle's instructions
    logic flush;
    logic go;            // this cycle's lookup counts
    logic hit;
    logic fault;
    logic resume;
    logic redirected;
    logic follow;        // pc's own prediction chooses the next address
    cpc_t other_pc;      // the next address unless a predicted transfer is followed
    logic [1:0] target_taken;
    logic [1:0] take;    // the prediction leaves the block at this slot
    logic [1:0] to_target;
    logic to_return;
    assign redirected = restart.redirect || late.redirect || early.redirect;
    assign flush = redirected || halt;
    assign go = state == RUN && room && !missed && !flush;
    assign follow = room && !missed && state != MISS && !redirected;
    assign take = {target_taken[1] && (pc[0] || !target_taken[0]), target_taken[0] && !pc[0]};
    always_comb begin
        if (restart.redirect) begin
            other_pc = restart.next_pc;
        end
        else if (late.redirect) begin
            other_pc = late.next_pc;
        end
        else if (early.redirect) begin
            other_pc = early.next_pc;
        end
        else if (missed || state == MISS) begin
            other_pc = miss_pc;
        end
        else if (room) begin
            other_pc = {pc[PC_W-1:1] + 1'b1, 1'b0};
        end
        else begin
            other_pc = pc;
        end
        // One-hot selects, so that the prediction passes few levels of logic.
        for (int slot = 0; slot < 2; slot++) begin
            to_target[slot] = follow && take[slot] && target_read[slot].kind != KIND_RETURN;
        end
        to_return = follow && ((take[0] && target_read[0].kind == KIND_RETURN) ||
            (take[1] && target_read[1].kind == KIND_RETURN));
        next_pc = ({PC_W{to_target[0]}} & target_read[0].target) | ({PC_W{to_target[1]}} & target_read[1].target) |
            ({PC_W{to_return}} & stack_top) | ({PC_W{!(follow && take != 2'b00)}} & other_pc);
    end

    always_ff @(posedge clk) begin
        pc <= next_pc;
    end

    // ---- Instruction cache ----
    // Each 64-bit word carries its own tag, the generation that wrote it and the
    // predecoded fields of both instructions.
    // Generation 0 is never current, so clearing writes it everywhere;
    // invalidation usually just moves to the next generation.
    localparam int TAG_W = PC_W - 1 - CACHE_INDEX_W;
    localparam int GENERATION_W = 8 - TAG_W;
    localparam int ROW_W = 8 + 2 * $bits(predecoded_t) + 64;
    (* ram_style = "block" *) logic [ROW_W-1:0] cache [2**CACHE_INDEX_W];
    logic [ROW_W-1:0] cache_read;
    logic cache_write;
    logic [CACHE_INDEX_W-1:0] cache_write_address;
    logic [ROW_W-1:0] cache_write_data;
    logic [GENERATION_W-1:0] generation;
    logic [CACHE_INDEX_W-1:0] clear_index;
    always_ff @(posedge clk) begin
        cache_read <= cache[next_pc[CACHE_INDEX_W:1]];
    end
    always_ff @(posedge clk) begin
        if (cache_write) begin
            cache[cache_write_address] <= cache_write_data;
        end
    end
    assign hit = cache_read[ROW_W-1 -: 8] == {generation, pc[PC_W-1:CACHE_INDEX_W+1]};
    assign fault = pc[PC_W-1] ? pc[PC_W-2:0] >= (PC_W-1)'(RAM_WORDS) : pc[PC_W-2:0] >= (PC_W-1)'(ROM_WORDS);

    // ---- Fill engine: four 64-bit words of an aligned block, missed word first ----
    logic fill_busy;
    logic own_fill;       // the running fill serves miss_pc
    logic [PC_W-1:1] fill_base;
    logic [2:0] fill_sent;
    logic [2:0] fill_received;
    logic [1:0] receive_offset;
    logic fill_start;
    logic fill_arrived;    // fill_valid and fill_data one cycle later
    logic [63:0] arrived_data;
    predecoded_t [1:0] arrived_predecoded;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fill_arrived <= 1'b0;
        end
        else begin
            fill_arrived <= fill_valid;
        end
    end
    always_ff @(posedge clk) begin
        arrived_data <= fill_data;
    end
    for (genvar slot = 0; slot < 2; slot++) begin : predecoders
        tandem_predecoder predecoder (
            .instruction(arrived_data[32*slot +: 32]), .address({fill_base[PC_W-1:3], receive_offset, slot[0]}),
            .predecoded(arrived_predecoded[slot])
        );
    end
    assign fill_start = missed && !flush && !fill_busy;
    assign fill_request = fill_busy && !fill_sent[2];
    assign fill_address = {fill_base[PC_W-1:3], fill_base[2:1] + fill_sent[1:0]};
    assign receive_offset = fill_base[2:1] + fill_received[1:0];
    assign resume = !fill_busy || (own_fill && fill_received != '0);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fill_busy <= 1'b0;
        end
        else if (fill_start) begin
            fill_busy <= 1'b1;
        end
        else if (fill_arrived && fill_received == 3'd3) begin
            fill_busy <= 1'b0;
        end
    end
    always_ff @(posedge clk) begin
        if (fill_start) begin
            fill_base <= miss_pc[PC_W-1:1];
            fill_sent <= '0;
            fill_received <= '0;
            own_fill <= 1'b1;
        end
        else begin
            if (fill_request && fill_ready) begin
                fill_sent <= fill_sent + 3'd1;
            end
            if (fill_arrived) begin
                fill_received <= fill_received + 3'd1;
            end
            if (flush || missed) begin
                own_fill <= 1'b0;
            end
        end
    end

    always_comb begin
        cache_write = fill_arrived;
        cache_write_address = {fill_base[CACHE_INDEX_W:3], receive_offset};
        cache_write_data = {generation, fill_base[PC_W-1:CACHE_INDEX_W+1], arrived_predecoded, arrived_data};
        if (state == CLEAR) begin
            cache_write = 1'b1;
            cache_write_address = clear_index;
            cache_write_data = '0;
        end
    end

    assign idle = state == HALTED && !fill_busy;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= CLEAR;
            clear_index <= '0;
            generation <= GENERATION_W'(1);
            missed <= 1'b0;
        end
        else begin
            missed <= go && !hit && !fault;
            if (state == CLEAR) begin
                clear_index <= clear_index + 1'b1;
                if (&clear_index) begin
                    state <= HALTED;
                end
            end
            else if (invalidate) begin
                if (&generation) begin
                    generation <= GENERATION_W'(1);
                    state <= CLEAR;
                end
                else begin
                    generation <= generation + 1'b1;
                end
            end
            else if (restart.redirect) begin
                state <= RUN;
            end
            else if (halt) begin
                state <= HALTED;
            end
            else if (flush && state != HALTED) begin
                state <= RUN;
            end
            else if (missed) begin
                state <= MISS;
            end
            else if (state == MISS && resume) begin
                state <= RUN;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (!missed && state == RUN) begin
            miss_pc <= pc;
            miss_ras <= stack_pointer;
            miss_history <= history;
        end
    end

    logic [2:0] stack_pointer; // entry that a return uses
    cpc_t stack_top;

    // ---- Branch target buffer: one entry per instruction slot of a row ----
    // This and the direction counters are read with next_pc, like the cache. A
    // read that meets a write to the same entry returns the old prediction.
    localparam int TARGET_TAG_W = PC_W - 1 - TARGET_INDEX_W;
    localparam int TARGET_ROW_W = 1 + TARGET_TAG_W + PC_W + 2;
    typedef struct packed {
        logic valid;
        logic [TARGET_TAG_W-1:0] tag;
        cpc_t target;
        transfer_kind_t kind;
    } target_entry_t;
    transfer_t trained;
    target_entry_t trained_entry;
    target_entry_t target_read [2];
    logic [1:0] target_hit;
    logic [1:0] counters [2];
    history_t history;
    history_t next_history;
    history_t miss_history;
    assign trained = restart.update ? restart : late.update ? late : early;
    always_comb begin
        trained_entry.valid = !trained.remove;
        trained_entry.tag = trained.pc[PC_W-1:TARGET_INDEX_W+1];
        trained_entry.target = trained.target;
        trained_entry.kind = trained.kind;
    end
    for (genvar slot = 0; slot < 2; slot++) begin : target_slots
        (* ram_style = "distributed" *) logic [TARGET_ROW_W-1:0] targets [2**TARGET_INDEX_W];
        initial begin
            for (int i = 0; i < 2**TARGET_INDEX_W; i++) begin
                targets[i] = '0;
            end
        end
        always_ff @(posedge clk) begin
            if (trained.update && trained.pc[0] == slot[0]) begin
                targets[trained.pc[TARGET_INDEX_W:1]] <= trained_entry;
            end
        end
        always_ff @(posedge clk) begin
            target_read[slot] <= targets[next_pc[TARGET_INDEX_W:1]];
        end
        assign target_hit[slot] = target_read[slot].valid && target_read[slot].tag == pc[PC_W-1:TARGET_INDEX_W+1];
        assign target_taken[slot] = target_hit[slot] &&
            (target_read[slot].kind != KIND_BRANCH || counters[slot][1]);

        // Direction counters, selected by the address and the branch history.
        // One table for each value of the history but its bit 1, which completes
        // the address; the history selects among them after the read.
        localparam int TABLES = 2**(HISTORY_W - 1);
        logic [1:0] candidates [TABLES];
        for (genvar t = 0; t < TABLES; t++) begin : outcomes
            (* ram_style = "distributed" *) logic [1:0] directions [2**(DIRECTION_INDEX_W + 1)];
            initial begin
                for (int i = 0; i < 2**(DIRECTION_INDEX_W + 1); i++) begin
                    directions[i] = 2'd2;
                end
            end
            always_ff @(posedge clk) begin
                if (trained.update && trained.pc[0] == slot[0] &&
                    {trained.history[HISTORY_W-1:2], trained.history[0]} == (HISTORY_W-1)'(t)) begin
                    directions[{trained.history[1], trained.pc[DIRECTION_INDEX_W:1]}] <= trained.counter;
                end
                candidates[t] <= directions[{next_history[1], next_pc[DIRECTION_INDEX_W:1]}];
            end
        end
        assign counters[slot] = candidates[{history[HISTORY_W-1:2], history[0]}];
    end

    // ---- Branch history ----
    logic block_branch;     // the fetched instructions hold a known conditional branch
    assign block_branch = (!pc[0] && target_hit[0] && target_read[0].kind == KIND_BRANCH) ||
        (!take[0] && target_hit[1] && target_read[1].kind == KIND_BRANCH);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            history <= '0;
        end
        else begin
            history <= next_history;
        end
    end
    always_comb begin
        if (redirected) begin
            next_history = returning.next_history;
        end
        else if (missed) begin
            next_history = miss_history;
        end
        else if (go && block_branch) begin
            next_history = {history[HISTORY_W-2:0], take != 2'b00};
        end
        else begin
            next_history = history;
        end
    end

    // ---- Return stack ----
    (* ram_style = "distributed" *) cpc_t stack [8];
    target_entry_t chosen;
    logic [2:0] predicted_stack_pointer;
    transfer_t returning; // the resolved transfer that repairs the stack
    logic stack_write;
    logic [2:0] stack_write_address;
    cpc_t stack_write_data;
    initial begin
        for (int i = 0; i < 8; i++) begin
            stack[i] = '0;
        end
    end
    assign stack_top = stack[stack_pointer];
    assign chosen = take[0] ? target_read[0] : target_read[1];
    always_comb begin
        predicted_stack_pointer = stack_pointer;
        if (take != 2'b00) begin
            if (chosen.kind == KIND_CALL) begin
                predicted_stack_pointer = stack_pointer + 3'd1;
            end
            else if (chosen.kind == KIND_RETURN) begin
                predicted_stack_pointer = stack_pointer - 3'd1;
            end
        end
    end
    always_comb begin
        if (restart.redirect) begin
            returning = restart;
        end
        else if (late.redirect) begin
            returning = late;
        end
        else begin
            returning = early;
        end
        stack_write = flush ? returning.push : go;
        stack_write_address = flush ? returning.ras : stack_pointer + 3'd1;
        stack_write_data = flush ? {returning.pc[PC_W-1:0]} + 1'b1 : {pc[PC_W-1:1], !take[0]} + 1'b1;
        // Writing above the top on every fetch leaves live entries alone; the
        // pointer moves only for a predicted call.
    end
    always_ff @(posedge clk) begin
        if (stack_write) begin
            stack[stack_write_address] <= stack_write_data;
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            stack_pointer <= '0;
        end
        else if (restart.redirect || late.redirect || early.redirect) begin
            stack_pointer <= returning.ras;
        end
        else if (missed) begin
            stack_pointer <= miss_ras;
        end
        else if (go) begin
            stack_pointer <= predicted_stack_pointer;
        end
    end

    // ---- Queue ----
    // Two banks of instructions in alternating order stand behind the front
    // pair. Fetched instructions enter the banks; when these are empty they also
    // go straight to the front, and both pointers pass them.
    localparam int QUEUE_W = 4;
    (* ram_style = "distributed" *) logic [$bits(fetched_t)-1:0] even [2**(QUEUE_W-1)];
    (* ram_style = "distributed" *) logic [$bits(fetched_t)-1:0] odd [2**(QUEUE_W-1)];
    logic [QUEUE_W-1:0] write_pointer;
    logic [QUEUE_W-1:0] read_pointer;
    logic [QUEUE_W-1:0] count; // in the banks
    logic push;
    logic both;         // slots 0 and 1 are both on the path
    logic [1:0] written;
    fetched_t slots [2];
    fetched_t even_data;
    fetched_t odd_data;
    fetched_t even_read;
    fetched_t odd_read;
    logic [QUEUE_W-1:0] write_next;
    logic [QUEUE_W-1:0] read_next;
    always_comb begin
        for (int slot = 0; slot < 2; slot++) begin
            slots[slot].instruction = cache_read[32*slot +: 32];
            slots[slot].predecoded = cache_read[64 + $bits(predecoded_t)*slot +: $bits(predecoded_t)];
            slots[slot].pc = {pc[PC_W-1:1], slot[0]};
            slots[slot].fault = fault;
            slots[slot].predicted = target_taken[slot];
            slots[slot].predicted_target = target_read[slot].kind == KIND_RETURN ? stack_top : target_read[slot].target;
            slots[slot].btb_hit = target_hit[slot];
            slots[slot].counter = counters[slot];
            slots[slot].history = history;
            slots[slot].ras = stack_pointer;
        end
    end
    assign push = go && (hit || fault);
    assign both = !pc[0] && !take[0];
    assign written = push ? {both, !both} : 2'd0;
    assign write_next = write_pointer + 1'b1;
    assign read_next = read_pointer + 1'b1;
    // The first instruction is slot pc[0]; the second is always slot 1.
    assign even_data = write_pointer[0] || pc[0] ? slots[1] : slots[0];
    assign odd_data = !write_pointer[0] || pc[0] ? slots[1] : slots[0];
    always_ff @(posedge clk) begin
        if (go) begin
            even[write_pointer[0] ? write_next[QUEUE_W-1:1] : write_pointer[QUEUE_W-1:1]] <= even_data;
            odd[write_pointer[QUEUE_W-1:1]] <= odd_data;
        end
    end
    assign even_read = even[read_pointer[0] ? read_next[QUEUE_W-1:1] : read_pointer[QUEUE_W-1:1]];
    assign odd_read = odd[read_pointer[QUEUE_W-1:1]];

    // supply: the next two instructions behind the front pair.
    fetched_t supply [2];
    logic [1:0] supplied;  // [0]: at least one, [1]: two
    logic [1:0] pulled;    // instructions that move into the front pair
    logic bank_empty;
    logic bank_single;
    always_comb begin
        supply[0] = read_pointer[0] ? odd_read : even_read;
        supply[1] = read_pointer[0] ? even_read : odd_read;
        supplied = 2'b11;
        if (bank_empty) begin
            supply[0] = pc[0] ? slots[1] : slots[0];
            supply[1] = slots[1];
            supplied = {push && both, push};
        end
        else if (bank_single) begin
            supply[1] = pc[0] ? slots[1] : slots[0];
            supplied = {push, 1'b1};
        end
    end
    logic refill_both;
    logic refill_one;
    assign refill_both = !available[0] || taken[1] || (taken[0] && !available[1]);
    assign refill_one = !refill_both && (taken[0] || !available[1]);
    always_comb begin
        pulled = 2'd0;
        if (refill_both) begin
            pulled = {supplied[1], supplied[0] && !supplied[1]};
        end
        else if (refill_one) begin
            pulled = {1'b0, supplied[0]};
        end
    end
    always_ff @(posedge clk) begin
        if (refill_both) begin
            front[0] <= supply[0];
            front[1] <= supply[1];
        end
        else if (refill_one) begin
            if (taken[0]) begin
                front[0] <= front[1];
            end
            front[1] <= supply[0];
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            available <= 2'b00;
        end
        else if (flush) begin
            available <= 2'b00;
        end
        else if (refill_both) begin
            available <= supplied;
        end
        else if (refill_one) begin
            available <= {supplied[0], 1'b1};
        end
    end

    logic [QUEUE_W-1:0] next_count;
    assign next_count = count + QUEUE_W'(written) - QUEUE_W'(pulled);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            write_pointer <= '0;
            read_pointer <= '0;
            count <= '0;
            bank_empty <= 1'b1;
            bank_single <= 1'b0;
            room <= 1'b0;
        end
        else if (flush) begin
            write_pointer <= '0;
            read_pointer <= '0;
            count <= '0;
            bank_empty <= 1'b1;
            bank_single <= 1'b0;
            room <= 1'b1;
        end
        else begin
            write_pointer <= write_pointer + QUEUE_W'(written);
            read_pointer <= read_pointer + QUEUE_W'(pulled);
            count <= next_count;
            bank_empty <= next_count == '0;
            bank_single <= next_count == QUEUE_W'(1);
            // This cycle may add two; the next must still have space for two.
            room <= count <= QUEUE_W'(2**QUEUE_W - 5);
        end
    end
endmodule
