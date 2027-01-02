`include "riscv_pkg.vh"

// COMPACT uses 256 target slots and five taken sites in the path
// instead of 512 slots and six sites. Index by fetch PC.
// limit is the number of fetchable words, 1 to 3.
// words ends at a predicted transfer. position is its zero-based index.
// Execution checks even hits on non-branches. Train only on surviving
// transfers at the rising clk edge. Pulse call and ret on the training
// edge of a link push or pop. Advance speculative history on fetch,
// restore it on redirect. Push and pop a speculative stack on predicted
// transfers. Recover from the retirement stack on redirect. The tables
// train one edge after retirement. Asynchronous n_rst invalidates all hits.
module forge_predictor #(
    parameter bit COMPACT = 1'b0
) (
    input logic clk,
    input logic n_rst,
    input riscv_pkg::word_t pc,
    input logic [1:0] limit,
    input logic fetch,
    input logic redirect,
    output riscv_pkg::word_t next_pc,
    output logic [1:0] words,
    input logic train,
    input riscv_pkg::word_t origin,
    input logic [1:0] position,
    input riscv_pkg::word_t target,
    input logic taken,
    input logic unconditional,
    input logic call,
    input logic ret
);
    import riscv_pkg::*;

    // Fold word position into the index so overlapping windows can
    // retain distinct targets for the same branch instruction.
    localparam int INDEX_BITS = COMPACT ? 8 : 9;
    localparam int ENTRIES = 1 << INDEX_BITS;
    localparam int LANES = ENTRIES / 64;
    typedef logic [INDEX_BITS-1:0] index_t;
    typedef logic [15-INDEX_BITS:0] tag_t;

    // Contribute two bits per taken site. Use the branch address
    // even when the same branch moves between fetch slots.
    localparam int HISTORY_BITS = COMPACT ? 10 : 12;
    typedef logic [HISTORY_BITS-1:0] hash_t;
    typedef logic [7:0] site_t;
    typedef struct packed {
        hash_t path;
        logic direction;
    } history_t;
    typedef logic [1:0] counter_t;
    typedef struct packed {
        tag_t tag;
        logic [1:0] slot;
        site_t site; // low word address of the transfer
        logic [17:2] offset; // targets within the current 256 KiB region
        counter_t count;
        counter_t choice; // upper half favors global history
        logic use_stack;
        logic push_stack;
    } entry_t;
    entry_t entries[ENTRIES];
    // One reset bit covers a row of target entries. The first
    // install in a row supplies the complete set of valid lanes.
    logic [63:0] live;
    logic [LANES-1:0] present[64];
    logic [LANES-1:0] training_row;
    logic [LANES-1:0] next_row;
    logic train_valid;
    logic lookup_valid;
    entry_t lookup;
    entry_t prior;
    entry_t update;
    index_t index_pc;
    // All the distributed target memories share the update address.
    (* max_fanout = 128 *) index_t index_train;
    tag_t tag_pc;
    tag_t tag_train;
    logic match;
    logic predict;
    logic hit;
    logic install;

    // A branch selects its own counter or the counter shared by matching
    // path hashes. Train both and move the selector on disagreements.
    history_t committed;
    history_t prior_commits;
    history_t predicted_history;
    logic restore_history;
    logic update_valid;
    logic update_taken;
    site_t update_site;
    history_t speculative;
    hash_t train_hash;
    hash_t lookup_hash;
    counter_t path_counts[1 << HISTORY_BITS] = '{default: '0};
    counter_t local_train;
    counter_t path_train;
    counter_t path_lookup;

    function automatic counter_t adjust(input counter_t prior_count, input logic up);
        if (up) begin
            return prior_count == 3 ? 2'd3 : prior_count + 1'b1;
        end
        return prior_count == 0 ? 2'd0 : prior_count - 1'b1;
    endfunction

    function automatic history_t follow(
        input history_t prior_history,
        input site_t site,
        input logic direction
    );
        history_t updated;
        updated = prior_history;
        if (direction) begin
            updated.path = {prior_history.path[HISTORY_BITS-3:0], 2'b0} ^ hash_t'(site);
        end
        updated.direction = direction;
        return updated;
    endfunction

    function automatic hash_t hash(input history_t history, input word_t site);
        return history.path ^ site[HISTORY_BITS+2:3] ^ {site[2], {(HISTORY_BITS-2){1'b0}}, history.direction};
    endfunction

    word_t window_pc;
    assign window_pc = origin - {28'b0, position, 2'b0};
    // Include the latest resolution in each lookup. A redirect selects
    // this same history for the next fetch. Both choices depend only
    // on registered state, so the path bits need no enable from M.
    assign committed = update_valid ? follow(prior_commits, update_site, update_taken) : prior_commits;
    assign speculative = restore_history ? committed : predicted_history;
    assign lookup_hash = hash(speculative, pc);
    assign path_lookup = path_counts[lookup_hash];
    assign path_train = path_counts[train_hash];
    assign local_train = prior.count;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            prior_commits <= '0;
            predicted_history <= '0;
            restore_history <= 1'b0;
        end
        else begin
            prior_commits <= committed;
            restore_history <= redirect;
            if (fetch && hit) begin
                predicted_history <= follow(speculative, lookup.site, predict);
            end
            else begin
                predicted_history <= speculative;
            end
        end
    end

    // Keep the table write enables off the retirement path. The stack
    // sees the call immediately so short callees can use its return PC.
    word_t update_pc;
    word_t update_target;
    logic [1:0] update_slot;
    logic update_jump;
    logic update_call;
    logic update_return;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            update_valid <= 1'b0;
        end
        else begin
            update_valid <= train;
        end
    end

    always_ff @(posedge clk) begin
        train_hash <= hash(committed, window_pc);
        update_pc <= window_pc;
        update_slot <= position;
        update_site <= origin[9:2];
        update_target <= target;
        update_taken <= taken;
        update_jump <= unconditional;
        update_call <= call;
        update_return <= ret;
    end

    // Calls may return before their link retires. Overlay speculative
    // pushes on the retired stack. A redirect clears every override
    // in one edge. Unmatched returns use defined data at all depths.
    logic [31:2] returns[16] = '{default: '0};
    logic [3:0] top;
    logic [3:0] push_index;
    logic [3:0] next_top;
    logic [31:2] pending[16];
    logic [15:0] overrides;
    logic [3:0] predicted_top;
    logic [3:0] speculative_index;
    logic [31:2] return_pc;
    logic speculate;
    logic [31:2] destination;

    assign index_pc = pc[INDEX_BITS+2:3] ^ {pc[2], {(INDEX_BITS-1){1'b0}}};
    assign index_train = update_pc[INDEX_BITS+2:3] ^ {update_pc[2], {(INDEX_BITS-1){1'b0}}};
    assign tag_pc = {pc[31], pc[16:INDEX_BITS+3], pc[2]};
    assign tag_train = {update_pc[31], update_pc[16:INDEX_BITS+3], update_pc[2]};
    assign lookup = entries[index_pc];
    assign prior = entries[index_train];
    assign training_row = live[index_train[5:0]] ? present[index_train[5:0]] : '0;
    assign next_row = training_row | (LANES'(1) << index_train[INDEX_BITS-1:6]);
    assign train_valid = training_row[index_train[INDEX_BITS-1:6]];
    assign lookup_valid = live[index_pc[5:0]] && present[index_pc[5:0]][index_pc[INDEX_BITS-1:6]];
    assign match = train_valid && prior.tag == tag_train && prior.slot == update_slot;
    assign hit = lookup_valid && lookup.tag == tag_pc && lookup.slot < limit;
    assign predict = hit && (lookup.choice[1] ? path_lookup[1] : lookup.count[1]);
    assign install = update_valid && (update_taken || match || !train_valid);
    assign words = predict ? lookup.slot + 1'b1 : limit;
    assign return_pc = overrides[predicted_top] ? pending[predicted_top] : returns[predicted_top];
    assign destination = lookup.use_stack ? return_pc : {pc[31:18], lookup.offset};
    assign next_pc = predict ? {destination, 2'b00} : pc + {28'b0, limit, 2'b00};
    assign push_index = ret ? top : top + 1'b1;
    assign speculate = fetch && predict;
    assign speculative_index = lookup.use_stack ? predicted_top : predicted_top + 1'b1;

    always_comb begin
        next_top = top;
        if (call) begin
            next_top = push_index;
        end
        else if (ret) begin
            next_top = top - 1'b1;
        end
    end

    always_comb begin
        update.tag = tag_train;
        update.slot = update_slot;
        update.site = update_site;
        update.offset = update_target[17:2];
        update.choice = '0;
        update.use_stack = update_return;
        update.push_stack = update_call;
        update.count = update_taken ? 2'd2 : 2'd1;
        if (update_jump) begin
            update.count = 2'd3;
        end
        else if (match) begin
            update.count = adjust(local_train, update_taken);
            update.choice = prior.choice;
            if (local_train[1] != path_train[1]) begin
                update.choice = adjust(prior.choice, path_train[1] == update_taken);
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            live <= '0;
            top <= '0;
            predicted_top <= '0;
            overrides <= '0;
        end
        else begin
`ifndef SYNTHESIS
            assert (!(call || ret) || (train && unconditional));
`endif
            if (install) begin
                live[index_train[5:0]] <= 1'b1;
            end
            top <= next_top;
            if (redirect) begin
                predicted_top <= next_top;
                overrides <= '0;
            end
            else if (speculate && lookup.push_stack) begin
                predicted_top <= speculative_index;
                overrides[speculative_index] <= 1'b1;
            end
            else if (speculate && lookup.use_stack) begin
                predicted_top <= predicted_top - 1'b1;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (install) begin
            entries[index_train] <= update;
            present[index_train[5:0]] <= next_row;
        end
        if (speculate && lookup.push_stack) begin
            pending[speculative_index] <= pc[31:2] + 30'(lookup.slot) + 1'b1;
        end
        if (update_valid && !update_jump) begin
            path_counts[train_hash] <= adjust(path_train, update_taken);
        end
        if (call) begin
            returns[push_index] <= origin[31:2] + 1'b1;
        end
    end
endmodule
