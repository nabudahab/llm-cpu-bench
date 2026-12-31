`include "tandem_pkg.vh"

// Predicts the end of a fetch block and the next fetch address.
//
// lookup reads the tables at the clock edge; the prediction for lookup_pc is
// combinational in the following cycle, when accept commits its history and
// return-stack updates. The target table has 2**LINE_W rows of two entries, one for
// each half of a block, so two taken branches in one half share an entry.
// One set of direction counters is indexed by the block address and the outcomes
// of recent conditional branches that the target table knows, another by the
// block address alone; a third counter chooses between them for each branch.
//
// An entry identifies its instruction by every address bit that differs within
// RAM and ROM. Clear the whole table when instructions may have changed: the
// core takes for granted that a predicted instruction is a control transfer.
module branch_predictor (
    input logic clk,
    input logic n_rst,
    input logic lookup,
    input logic [31:2] lookup_pc,
    input logic accept,
    input tandem_pkg::redirect_t redirect,
    input tandem_pkg::train_t train,
    input logic clear, // empty the row clear_row of the target table; not while train is valid
    input logic [tandem_pkg::LINE_W-1:0] clear_row,
    output tandem_pkg::block_end_t block_end,
    output tandem_pkg::block_t block,
    output tandem_pkg::prediction_t prediction
);
    import tandem_pkg::*;

    typedef struct packed {
        logic valid;
        logic [TAG_W-1:0] tag;
        logic last; // position within the half
        branch_t kind;
        near_pc_t target;
    } entry_t;

    logic [31:2] pc;
    logic [HISTORY_W-1:0] history;
    logic [HISTORY_W-1:0] history_now;
    logic [ROW_W-1:0] row;
    logic [ROW_W-1:0] row_q;
    assign history_now = redirect.valid ? redirect.history : history;
    assign row = lookup_pc[4+:ROW_W] ^ ROW_W'(history_now);

    // Target table.
    entry_t [1:0] entry;
    entry_t new_entry;
    always_comb begin
        new_entry.valid = !clear;
        new_entry.tag = {train.pc[31], train.pc[17:TAG_LOW]};
        new_entry.last = train.pc[2];
        new_entry.kind = train.kind;
        new_entry.target = near_pc(train.target);
    end
    for (genvar half = 0; half < 2; half++) begin : side
        (* ram_style = "block" *) logic [$bits(entry_t)-1:0] targets [2**LINE_W];
        logic [$bits(entry_t)-1:0] stored;
        initial begin
            targets = '{default: '0};
        end
        always_ff @(posedge clk) begin
            if (clear || (train.valid && train.insert && train.pc[3] == 1'(half))) begin
                targets[clear ? clear_row : train.pc[4+:LINE_W]] <= new_entry;
            end
            if (lookup) begin
                stored <= targets[lookup_pc[4+:LINE_W]];
            end
        end
        assign entry[half] = stored;
    end

    // Direction counters, stored so that zero means weakly not taken, and
    // weakly in favor of by_address.
    localparam counters_t WEAK = {12{2'b01}};
    counters_t stored_counters;
    counters_t counters;
    counters_t trained;
    logic [1:0] trained_position;
    logic history_right;
    logic address_right;
    assign counters = stored_counters ^ WEAK;
    assign trained_position = train.pc[3:2];

    function automatic logic [1:0] count(input logic [1:0] counter, input logic up);
        if (up) begin
            return counter == 2'b11 ? counter : counter + 2'd1;
        end
        else begin
            return counter == 2'b00 ? counter : counter - 2'd1;
        end
    endfunction

    always_comb begin
        history_right = train.counters.by_history[trained_position][1] == train.taken;
        address_right = train.counters.by_address[trained_position][1] == train.taken;
        trained = train.counters;
        trained.by_history[trained_position] = count(train.counters.by_history[trained_position], train.taken);
        trained.by_address[trained_position] = count(train.counters.by_address[trained_position], train.taken);
        if (history_right != address_right) begin
            trained.choice[trained_position] = count(train.counters.choice[trained_position], history_right);
        end
        trained = trained ^ WEAK;
    end
    // Each position has its own memories, because the other counters of the row
    // in train may be older than the stored ones.
    for (genvar i = 0; i < 4; i++) begin : direction
        (* ram_style = "block" *) logic [1:0] by_history [2**ROW_W];
        (* ram_style = "block" *) logic [3:0] by_address [2**LINE_W]; // with choice
        logic write;
        logic [1:0] history_value;
        logic [3:0] address_value;
        initial begin
            by_history = '{default: '0};
            by_address = '{default: '0};
        end
        assign write = train.valid && train.kind == BRANCH_CONDITIONAL && trained_position == 2'(i);
        always_ff @(posedge clk) begin
            if (write) begin
                by_history[train.row] <= trained.by_history[i];
                by_address[train.pc[4+:LINE_W]] <= {trained.by_address[i], trained.choice[i]};
            end
            if (lookup) begin
                history_value <= by_history[row];
                address_value <= by_address[lookup_pc[4+:LINE_W]];
            end
        end
        assign stored_counters.by_history[i] = history_value;
        assign stored_counters.by_address[i] = address_value[3:2];
        assign stored_counters.choice[i] = address_value[1:0];
    end

    always_ff @(posedge clk) begin
        if (lookup) begin
            pc <= lookup_pc;
            row_q <= row;
        end
    end

    // Prediction.
    logic [1:0] known; // the entry describes an instruction in this block at or after pc
    logic [1:0] conditional;
    logic [1:0] takes;
    logic [3:0] likely; // predicted direction by position
    entry_t chosen;
    logic taken;
    logic [1:0] position; // of the taken instruction
    logic [31:2] target;
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            likely[i] = counters.choice[i][1] ? counters.by_history[i][1] : counters.by_address[i][1];
        end
        for (int half = 0; half < 2; half++) begin
            known[half] = entry[half].valid && entry[half].tag == {pc[31], pc[17:TAG_LOW]} &&
                {half[0], entry[half].last} >= pc[3:2];
            conditional[half] = known[half] && entry[half].kind == BRANCH_CONDITIONAL;
            takes[half] = known[half] && (entry[half].kind != BRANCH_CONDITIONAL ||
                likely[{half[0], entry[half].last}]);
        end
        taken = |takes;
        chosen = takes[0] ? entry[0] : entry[1];
        position = {!takes[0], chosen.last};
    end

    // Return stack. The pointer names the newest entry. A push is written one
    // cycle later from the pending registers.
    near_pc_t stack [2**RAS_W];
    logic [RAS_W-1:0] pointer;
    logic [RAS_W-1:0] pushed;
    logic push;
    logic pop;
    logic pending;
    logic [RAS_W-1:0] pending_pointer;
    near_pc_t pending_call; // the call's address, or its link after a redirect
    logic pending_is_link; // the push came from a redirect
    near_pc_t pending_link;
    near_pc_t top;
    assign push = accept && taken && chosen.kind == BRANCH_CALL;
    assign pop = accept && taken && chosen.kind == BRANCH_RETURN;
    assign pushed = pointer + RAS_W'(1);
    assign pending_link = pending_is_link ? pending_call : pending_call + 17'd1;
    assign target = far_pc(chosen.kind == BRANCH_RETURN ? top : chosen.target);
    always_ff @(posedge clk) begin
        pending <= redirect.valid ? redirect.push : push;
        pending_is_link <= redirect.valid;
        pending_pointer <= redirect.valid ? redirect.ras_pointer : pushed;
        pending_call <= redirect.valid ? near_pc(redirect.link) : near_pc({pc[31:4], position});
        if (pending) begin
            stack[pending_pointer] <= pending_link;
        end
    end
    // The block that follows a predicted call is checked two cycles after the
    // push, the block at a redirect one cycle after it.
    assign top = pending && pending_is_link ? pending_call : stack[pointer];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            pointer <= '0;
            history <= '0;
        end
        else if (redirect.valid) begin
            pointer <= redirect.ras_pointer;
            history <= redirect.history;
        end
        else if (accept) begin
            if (push) begin
                pointer <= pushed;
            end
            else if (pop) begin
                pointer <= pointer - RAS_W'(1);
            end
            if (conditional[0] && conditional[1] && !takes[0]) begin
                history <= {history[HISTORY_W-3:0], 1'b0, takes[1]};
            end
            else if (conditional[0]) begin
                history <= {history[HISTORY_W-2:0], takes[0]};
            end
            else if (conditional[1] && !takes[0]) begin
                history <= {history[HISTORY_W-2:0], takes[1]};
            end
        end
    end

    always_comb begin
        block.pc = pc[31:4];
        block.row = row_q;
        block.history = history;
        block.ras_pointer = pointer;
        block_end.taken = takes;
        block_end.last = {entry[1].last, entry[0].last};
        prediction.taken = taken;
        prediction.taken_position = position;
        prediction.target = target;
        prediction.counters = counters;
        prediction.early_branch = conditional[0];
    end
endmodule
