`include "tile_selection.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "soc_config_pkg.vh"

// Predict a four-word block per clk and present the oldest three decoded
// instructions. Consume zero to three with take when hold is low. A
// memory stall holds the queue and any completed lookup. Redirect
// discards every unissued word and fetches the restart_pc sampled
// on the preceding edge, waiting for any pending miss. Asynchronous
// low n_rst empties the queue and starts fetch at RESET_PC.
module swift_frontend #(
    parameter logic [31:0] RESET_PC = 0
) (
    input logic clk,
    input logic n_rst,
    input logic stop,
    input logic hold,
    input logic redirect,
    input logic invalidate,
    input logic [31:0] restart_pc,
    input core_uarch_pkg::feedback_t feedback,
    input logic [1:0] take,
    output logic [2:0] available,
    output core_uarch_pkg::decoded_t head[3],
    cache_fabric_if.icache cache_bus
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    // Each word bank predicts independently, with the earlier taken
    // exit winning. Partial tags are safe because execution checks
    // the next PC even on a non-branch.
    localparam int ENTRIES = 1 << BTB_INDEX_W;
    localparam int LOW = 4 + BTB_INDEX_W;

    // Predict branches and returns within one aligned storage window.
    // Execution checks the complete PC even on a transfer between windows.
    localparam int STORAGE = soc_config_pkg::RAM_BYTES > soc_config_pkg::BOOT_ROM_BYTES ?
        soc_config_pkg::RAM_BYTES : soc_config_pkg::BOOT_ROM_BYTES;
    localparam int WINDOW = $clog2(STORAGE);
    typedef logic [WINDOW-1:2] offset_t;

    typedef struct packed {
        logic [7:0] tag;
        logic call;
        logic ret;
        logic [1:0] bimodal;
        logic [1:0] chooser;
        offset_t offset;
    } prediction_t;
    prediction_t prediction[4];
    logic [3:0] hit;
    logic [3:0] direction;
    prediction_state_t choice[4];
    logic [HISTORY_W-1:0] history;
    feedback_t training;
    logic [BTB_INDEX_W-1:0] write_index;
    logic [1:0] trained;
    logic [1:0] preference;
    offset_t stack[16];
    logic [3:0] top;
    offset_t ahead[16];
    logic [15:0] pushed;
    logic [3:0] cursor;
    logic [3:0] level;
    logic [3:0] calls;
    logic [3:0] returns;
    logic push;
    logic pop;
    offset_t link;
    offset_t resume;
    word_t pc;
    word_t sequential_pc;
    word_t corrected_pc;
    word_t next_block;
    offset_t predicted_target;
    logic predicted;
    logic [3:0] exits;
    logic [3:0] first_exit;
    offset_t target[4];
    logic [1:0] final_word;
    logic ready;
    logic valid;
    logic [1:0] fault;
    logic [127:0] block_words;
    logic consume;
    logic advance;

    initial begin
        for (int slot = 0; slot < 16; slot++) begin
            stack[slot] = '0;
            ahead[slot] = '0;
        end
    end

    for (genvar bank = 0; bank < 4; bank++) begin : targets
        (* ram_style = "distributed" *) logic [$bits(prediction_t)-1:0] btb[ENTRIES];
        (* ram_style = "distributed" *) logic [1:0] patterns[1 << HISTORY_W];
        word_t location;
        logic [HISTORY_W-1:0] pattern_index;

        initial begin
            for (int slot = 0; slot < ENTRIES; slot++) begin
                btb[slot] = '0;
            end
            for (int slot = 0; slot < (1 << HISTORY_W); slot++) begin
                patterns[slot] = 2'b01;
            end
        end

        // Form the four possible destinations in parallel with the
        // direction prediction. The winning bank gates a word offset.
        assign calls[bank] = prediction[bank].call;
        assign returns[bank] = prediction[bank].ret;
        assign target[bank] = prediction[bank].ret ? resume : prediction[bank].offset;
        assign location = pc;
        assign prediction[bank] = btb[location[4 +: BTB_INDEX_W]];
        assign hit[bank] = prediction[bank].tag == {location[31], location[LOW +: 7]};

        // Lookup the per-PC and gshare counters in parallel. Record the
        // index and both answers since history changes before retirement.
        assign pattern_index = history ^ location[4 +: HISTORY_W];
        assign choice[bank].index = pattern_index;
        assign choice[bank].pattern = patterns[pattern_index];
        assign choice[bank].bimodal = hit[bank] ? prediction[bank].bimodal : 2'b01;
        assign choice[bank].chooser = hit[bank] ? prediction[bank].chooser : 2'b01;
        assign direction[bank] = hit[bank] && (prediction[bank].chooser[1] ?
            choice[bank].pattern[1] : prediction[bank].bimodal[1]);

        always_ff @(posedge clk) begin
            if (training.valid && training.pc[3:2] == bank) begin
                btb[write_index] <= {training.pc[31], training.pc[LOW +: 7],
                    training.call, training.ret, trained, preference, training.target[WINDOW-1:2]};
                if (training.conditional) begin
                    patterns[training.prediction.index] <= adjust(training.prediction.pattern, training.taken);
                end
            end
        end
    end

    // Ignore exits before the start word, then take the earliest
    // prediction. A zero mask selects all remaining words.
    assign exits = direction & (4'b1111 << pc[3:2]);
    assign first_exit[0] = exits[0];
    assign first_exit[1] = exits[1] && !exits[0];
    assign first_exit[2] = exits[2] && !(|exits[1:0]);
    assign first_exit[3] = exits[3] && !(|exits[2:0]);
    assign predicted = |exits;
    assign predicted_target = (target[0] & {$bits(offset_t){first_exit[0]}}) |
        (target[1] & {$bits(offset_t){first_exit[1]}}) |
        (target[2] & {$bits(offset_t){first_exit[2]}}) |
        (target[3] & {$bits(offset_t){first_exit[3]}});
    // A block without a taken prediction also ends at word three.
    assign final_word = {!(|exits[1:0]), !exits[0] && (exits[1] || !exits[2])};
    assign next_block = {pc[31:4] + 1'b1, 4'b0};
    assign write_index = training.pc[4 +: BTB_INDEX_W];

    function automatic logic [1:0] adjust(input logic [1:0] value, input logic up);
        if (up && value != 2'b11) begin
            return value + 1'b1;
        end
        if (!up && value != 2'b00) begin
            return value - 1'b1;
        end
        return value;
    endfunction

    // Only disagreement trains the chooser. Jumps use the per-PC
    // counter unconditionally. A stale entry on ordinary code clears it.
    always_comb begin
        trained = training.taken ? 2'b11 : 2'b00;
        preference = 2'b00;
        if (training.conditional) begin
            trained = adjust(training.prediction.bimodal, training.taken);
            preference = training.prediction.chooser;
            if (training.prediction.bimodal[1] != training.prediction.pattern[1]) begin
                preference = adjust(training.prediction.chooser, training.taken == training.prediction.pattern[1]);
            end
        end
    end

    // A leaf function can return while its call is still in the queue.
    // Track predicted pushes separately from committed links. Redirect
    // restores the committed pointer and links before predicting the
    // restart block, which can itself contain a taken call or return.
    assign level = redirect ? top : cursor;
    assign resume = !redirect && pushed[level] ? ahead[level] : stack[level];
    assign push = ready && !stop && |(first_exit & calls);
    assign pop = ready && !stop && |(first_exit & returns);
    // The link follows the first predicted exit. Only word three
    // carries into the next block.
    assign link = first_exit[3] ? next_block[WINDOW-1:2] :
        {pc[WINDOW-1:4], first_exit[1] || first_exit[2], first_exit[0] || first_exit[2]};
    always_ff @(posedge clk) begin
        if (push) begin
            ahead[level + 1'b1] <= link;
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            cursor <= '0;
            pushed <= '0;
        end
        else begin
            if (redirect) begin
                pushed <= '0;
            end
            if (push) begin
                cursor <= level + 1'b1;
                pushed[level + 1'b1] <= 1'b1;
            end
            else if (pop) begin
                cursor <= level - 1'b1;
            end
            else if (redirect) begin
                cursor <= top;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (feedback.valid && feedback.call) begin
            stack[top + 1'b1] <= feedback.pc[WINDOW-1:2] + 1'b1;
        end
    end

    // Capture both candidates before selecting the next fetch. A
    // redirect during a refill or sweep must outlive the redirect pulse.
    always_ff @(posedge clk) begin
        corrected_pc <= restart_pc;
    end
    assign pc = redirect ? corrected_pc : sequential_pc;

    // Commit uses a separate stack for recovery. A 16-entry stack
    // wraps on deeper nesting. Execution checks the complete target.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sequential_pc <= RESET_PC;
            training <= '0;
            history <= '0;
            top <= '0;
        end
        else begin
            training <= feedback;
            if (feedback.valid && feedback.conditional) begin
                history <= {history[HISTORY_W-2:0], feedback.taken};
            end
            if (feedback.valid && feedback.call) begin
                top <= top + 1'b1;
            end
            else if (feedback.valid && feedback.ret) begin
                top <= top - 1'b1;
            end
            if (ready && !stop) begin
                sequential_pc[31:WINDOW] <= predicted ? pc[31:WINDOW] : next_block[31:WINDOW];
                sequential_pc[WINDOW-1:2] <= predicted_target | (next_block[WINDOW-1:2] & {$bits(offset_t){!predicted}});
                sequential_pc[1:0] <= 2'b00;
            end
            else if (redirect) begin
                sequential_pc <= corrected_pc;
            end
        end
    end

    // Two words arrive per refill. Each bank installs the same two
    // combinational decoder outputs, qualified by its own write enable.
    // Stop also discards any partial block. Once a pending beat drains,
    // no later beat may start after the terminal cleanup indication.
    localparam int EXTRA_W = $bits(predecode_t);
    logic [63:0] refill;
    predecode_t [3:0] insert;
    predecode_t [3:0] stored;
    `PRISM_ICACHE_MODULE #(.EXTRA_W(EXTRA_W)) instruction_port (
        .clk(clk), .n_rst(n_rst), .launch(!stop), .address(pc), .ready(ready),
        .valid(valid), .instructions(block_words), .fault(fault), .consume(consume),
        .refill(refill), .write_extra(insert[1:0]), .read_extra(stored),
        .redirect(redirect || stop), .invalidate(invalidate), .cache_bus(cache_bus)
    );

    // Save prediction metadata alongside the synchronous tag and data read.
    word_t lookup_pc;
    word_t following_block;
    offset_t lookup_target;
    logic [3:0] lookup_exit;
    logic [2:0] lookup_size;
    prediction_state_t lookup_choice[4];
    logic [3:0] combined_size;
    logic [3:0] count;
    fetch_t packet[4];
    // Bits 30 through 12 of an immediate are either copies of the
    // sign or part of the instruction already traveling with it. Carry
    // two format bits through the queue and expand at its three outputs.
    // A slot carries its successor in place of both PCs. A prediction
    // stays in the same window. Sequential fetch can cross at most
    // one boundary per word. Keep two window bits so that a span of
    // up to three words can wrap the stored part at most once.
    typedef logic [WINDOW-1:0] successor_t;
    typedef struct packed {
        decoded_t word;
        successor_t successor;
        logic upper;
        logic middle;
    } slot_t;
    slot_t decoded[4];

    word_t issue_pc;
    word_t successor[3];

    function automatic word_t complete_pc(input successor_t low);
        word_t high;
        high = issue_pc >> (WINDOW + 2);
        if (low[WINDOW-1 -: 2] < 2'(issue_pc >> WINDOW)) begin
            high = high + 1'b1;
        end
        return 32'({high, low, 2'b00});
    endfunction

    function automatic decoded_t expand(input slot_t slot, input word_t location, input word_t following);
        decoded_t insn;
        insn = slot.word;
        insn.fetch.pc = location;
        insn.fetch.target = following;
        insn.imm[30:20] = slot.upper ? insn.fetch.instruction[30:20] : {11{insn.imm[31]}};
        insn.imm[19:12] = slot.middle ? insn.fetch.instruction[19:12] : {8{insn.imm[31]}};
        return insn;
    endfunction

    always_ff @(posedge clk) begin
        if (ready) begin
            lookup_pc <= pc;
            following_block <= next_block;
            lookup_exit <= first_exit;
            lookup_size <= {1'b0, final_word} - {1'b0, pc[3:2]} + 3'd1;
            lookup_target <= predicted_target;
            lookup_choice <= choice;
        end
        else if (valid && !hold && !advance) begin
            // Leave the suffix in the cache. The new start stays
            // within this block. The prefix ends at queue slot seven.
            lookup_pc[3:2] <= lookup_pc[3:2] - count[1:0];
            lookup_size <= combined_size[2:0];
        end
    end

    for (genvar lane = 0; lane < 4; lane++) begin : decode
        assign packet[lane].pc = {lookup_pc[31:4], 2'(lane), 2'b00};
        assign packet[lane].instruction = block_words[32*lane +: 32];
        assign packet[lane].fault = fault[lane/2];
        assign packet[lane].predicted = lookup_exit[lane];
        assign packet[lane].target = {lookup_pc[31:WINDOW], lookup_target, 2'b00};
        assign packet[lane].prediction = lookup_choice[lane];

        word_t fallthrough;
        assign fallthrough = lane == 3 ? following_block : {lookup_pc[31:4], 2'(lane+1), 2'b00};
        assign decoded[lane].successor = successor_t'(
            (lookup_exit[lane] ? packet[lane].target : fallthrough) >> 2);

        assign decoded[lane].upper = stored[lane].format == UPPER;
        assign decoded[lane].middle = stored[lane].format inside {UPPER, OFFSET_J};
        swift_decode decoder (
            .bits(refill[32*(lane%2) +: 32]), .insert(insert[lane]),
            .fetch(packet[lane]), .stored(stored[lane]), .decoded(decoded[lane].word)
        );
    end

    // Fill up to eight slots before accounting for same-edge issue.
    // Only the final word of the block releases the cache lookup.
    slot_t queue[8];
    slot_t appended[8];
    logic [3:0] including_packet;
    logic [3:0] filled;
    logic [1:0] rotation;
    assign combined_size = count + {1'b0, lookup_size};
    assign advance = combined_size <= 8;
    assign filled = advance ? combined_size : 4'd8;
    assign including_packet = valid ? filled : count;
    assign consume = !hold && advance;

    // The first PC belongs to the next word to issue even when the
    // queue empties. Redirect replaces it before a refill can arrive.
    for (genvar lane = 0; lane < 3; lane++) begin : successors
        assign successor[lane] = complete_pc(queue[lane].successor);
    end
    assign head[0] = expand(queue[0], issue_pc, successor[0]);
    assign head[1] = expand(queue[1], successor[0], successor[1]);
    assign head[2] = expand(queue[2], successor[1], successor[2]);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            issue_pc <= {RESET_PC[31:2], 2'b00};
        end
        else if (redirect) begin
            issue_pc <= {corrected_pc[31:2], 2'b00};
        end
        else if (!hold && take != 0) begin
            issue_pc <= successor[take - 1'b1];
        end
    end

    assign available[0] = count != 0;
    assign available[1] = count >= 2;
    assign available[2] = count >= 3;
    assign rotation = lookup_pc[3:2] - count[1:0];

    for (genvar i = 0; i < 8; i++) begin : append
        logic [1:0] index;
        assign index = rotation + 2'(i);
        assign appended[i] = count <= i ? decoded[index] : queue[i];
    end

    // Each output can draw from at most four consecutive inputs.
    // A shift past the tail leaves that slot outside count, so its
    // mux can ignore high shift bits instead of holding stale data.
    for (genvar i = 0; i < 5; i++) begin : shift
        slot_t group[4];
        for (genvar j = 0; j < 4; j++) begin : candidates
            assign group[j] = appended[i+j];
        end
        always_ff @(posedge clk) begin
            if (!hold) begin
                queue[i] <= group[take];
            end
        end
    end
    always_ff @(posedge clk) begin
        if (!hold) begin
            case (take)
                0: begin
                    queue[5] <= appended[5];
                end

                1: begin
                    queue[5] <= appended[6];
                end

                default: begin
                    queue[5] <= appended[7];
                end
            endcase
            queue[6] <= take[0] ? appended[7] : appended[6];
            queue[7] <= appended[7];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            count <= '0;
        end
        else if (redirect) begin
            count <= '0;
        end
        else if (!hold) begin
            case (take)
                3: begin
                    count <= including_packet - 4'd3;
                end

                2: begin
                    count <= including_packet - 4'd2;
                end

                1: begin
                    count <= including_packet - 4'd1;
                end

                default: begin
                    count <= including_packet;
                end
            endcase
        end
    end
endmodule
