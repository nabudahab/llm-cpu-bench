`include "core_uarch_pkg.vh"

// One target per fetch offset and a bimodal base table. USE_HISTORY
// adds three tagged tables for longer histories. Present next_pc
// on each clk edge with advance. Carry the resulting history with the
// group through resolution. Assert extend_group for a second pair when
// both pairs share a 128-byte region and at most one pair contains
// transfers. On predict, beyond selects the second pair and position
// selects a word in that pair. Train one edge after
// resolving the branch, call or return. Discard cancels a predicted
// transfer on this edge. Assert repair with discard to append the
// direction_taken of a branch resolving one stage early to the
// recovered history. Low asynchronous n_rst starts a
// target sweep and discards the call stack and global history.
module velocity_predictor #(
    parameter bit USE_HISTORY = 1'b1
) (
    input logic clk,
    input logic n_rst,
    input logic [31:0] pc,
    input logic advance,
    input logic discard,
    input logic repair,
    input logic direction_taken,
    input logic [31:0] next_pc,
    output core_uarch_pkg::history_t history,
    output logic predict,
    input logic extend_group,
    output logic beyond,
    output logic position,
    output logic [31:0] target,
    input logic update,
    input core_uarch_pkg::training_t train,
    input logic resolve,
    input core_uarch_pkg::training_t resolved
);
    import core_uarch_pkg::*;
    localparam int W = BTB_INDEX_W;
    localparam int TAG = 8; // partial tag, aliasing only costs a correction
    typedef struct packed {
        logic live;
        logic [TAG-1:0] tag;
        logic position;
        logic call;
        logic ret;
        logic conditional;
        logic [31:2] target;
    } entry_t;

    (* ram_style = "block" *) logic [$bits(entry_t)-1:0] entries[2 << W];
    logic [W:0] update_index;
    logic [W:0] sweep;
    logic clearing;
    // Store the target of a sequential pair under the preceding
    // pair's index. Both ports can then read with the unmodified PC.
    (* ram_style = "block" *) logic [$bits(entry_t)-1:0] extensions[1 << W];
    logic [W-1:0] extension_index;
    entry_t first;
    entry_t second;
    logic first_hit;
    logic second_hit;
    logic use_second;
    entry_t prediction;
    entry_t replacement;
    logic initialized;
    logic [31:2] stack[8];
    logic [2:0] top;
    logic [3:0] depth;
    logic predicted_call;
    logic predicted_return;
    logic missed_call;
    logic missed_return;
    logic push;
    logic pop;
    logic [31:2] link;

    // One PC counter plus three tagged tables with successively longer
    // histories. The longest matching history supplies the prediction.
    // A tag, valid bit, three counter bits and two usefulness bits fit
    // 2048 entries per RAMB36.
    localparam int BASE = 14;
    localparam int BANKS = 3;
    localparam int LENGTH[BANKS] = '{12, 25, 60};
    localparam int HISTORY = LENGTH[BANKS-1];
    localparam int ROW = 11;
    localparam int KEY = 10;
    typedef logic [ROW-1:0] row_t;
    typedef logic [KEY-1:0] signature_t;
    typedef logic [BANKS-1:0] mask_t;
    typedef struct packed {
        logic live;
        signature_t tag;
        logic [2:0] count;
        logic [1:0] useful;
    } counter_t;
    typedef struct packed {
        row_t index;
        signature_t tag;
        logic hit;
        counter_t counter;
    } lookup_t;
    typedef struct packed {
        logic [BASE-1:0] base;
        logic [1:0] count;
        lookup_t [BANKS-1:0] banks;
    } record_t;

    logic [HISTORY-1:0] outcomes;
    logic [HISTORY-1:0] committed;
    logic [HISTORY-1:0] resolved_history;
    logic conditional_lookup;
    (* ram_style = "block" *) logic [1:0] counters[1 << BASE];
    logic [BASE-1:0] current;
    logic [1:0] direction;
    logic [1:0] updated;
    logic choice;
    mask_t selected_bank;
    mask_t shorter_direction;
    record_t lookup;
    record_t trained;
    mask_t hits;
    mask_t matches_now;
    mask_t directions_now;
    mask_t old_directions;
    mask_t longer;
    mask_t provider;
    mask_t potential;
    mask_t allocate;
    logic wrong;
    logic train_direction;

    // Shift a direction on each accepted conditional prediction. The
    // next lookup shares its cycle with this decision and sees the
    // preceding history. Recover through the resolving branch on a redirect.
    assign resolved_history = resolve && resolved.conditional ?
        {committed[HISTORY-2:0], resolved.taken} : committed;
    assign first_hit = initialized && first.live &&
        first.tag == pc[W+3 +: TAG] && (first.position || !pc[2]);
    assign second_hit = initialized && second.live && second.tag == pc[W+3 +: TAG];
    assign use_second = extend_group && !first_hit && second_hit;
    // A hit in the first pair always wins. Select the alternate
    // target in parallel with the extension tag and capacity checks.
    // Only predict makes either target or its stack operation valid.
    assign prediction = first_hit ? first : second;
    assign conditional_lookup = (first_hit && first.conditional) || (use_second && second.conditional);

    // Keep the prediction-time counters out of the instruction queue.
    // The 32 slots exceed the maximum number of outstanding fetches,
    // including the cache response, the issue queue and the update delay.
    (* ram_style = "distributed" *) logic [$bits(record_t)-1:0] records[1 << $bits(history_t)];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            history <= '0;
            outcomes <= '0;
            committed <= '0;
        end
        else begin
            if (advance) begin
                history <= history + 1'b1;
            end
            committed <= resolved_history;
            if (repair) begin
                outcomes <= {resolved_history[HISTORY-2:0], direction_taken};
            end
            else if (discard) begin
                outcomes <= resolved_history;
            end
            else if (advance && conditional_lookup) begin
                outcomes <= {outcomes[HISTORY-2:0], choice};
            end
        end
    end
    always_ff @(posedge clk) begin
        records[history] <= lookup;
    end
    // The training index selects the record after the priority decision.
    // The bounded fetch window keeps the slot live through this read.
    assign trained = records[train.history];

    assign train_direction = update && train.conditional;
    assign lookup.base = current;
    assign lookup.count = direction;
    // Select the longest hit directly. Compute the alternate after
    // resolution so the prediction does not depend on a chain of
    // intermediate choices that also write the history table.
    for (genvar i = 0; i < BANKS; i++) begin : select_count
        assign selected_bank[i] = matches_now[i] && !(|(matches_now >> (i+1)));
        always_comb begin
            shorter_direction[i] = trained.count[1];
            for (int j = 0; j < i; j++) begin
                if (hits[j]) begin
                    shorter_direction[i] = old_directions[j];
                end
            end
        end
    end
    assign choice = |(selected_bank & directions_now) || (matches_now == 0 && direction[1]);
    always_comb begin
        updated = trained.count;
        if (train.taken && trained.count != 3) begin
            updated = trained.count + 1'b1;
        end
        else if (!train.taken && trained.count != 0) begin
            updated = trained.count - 1'b1;
        end
    end
    initial begin
        for (int i = 0; i < 1 << BASE; i++) begin
            counters[i] = 2'b01; // weakly not taken
        end
    end
    always @(posedge clk) begin
        if (advance) begin
            direction <= counters[next_pc[2 +: BASE]];
            current <= next_pc[2 +: BASE];
        end
        if (train_direction) begin
            counters[trained.base] <= updated;
        end
    end

    // On a direction miss, claim the shortest longer entry without a
    // useful incumbent. If none are available, age those incumbents.
    assign wrong = train.taken != (hits == 0 ? trained.count[1] : |(provider & old_directions));
    assign allocate = potential & (~potential + 1'b1);
    for (genvar i = 0; i < BANKS; i++) begin : tagged_history
        localparam int LEN = LENGTH[i];
        (* ram_style = "block" *) logic [$bits(counter_t)-1:0] table_ram[1 << ROW];
        row_t index;
        signature_t signature;
        counter_t fetched;
        row_t sampled_index;
        signature_t sampled_tag;
        logic hit;
        logic update_row;
        counter_t changed;
        lookup_t old;
        logic [LEN+ROW-1:0] bits;

        // Fold history into the row with XOR. Mix it again at different
        // strides for the tag so two colliding histories can be told apart.
        assign bits = {{ROW{1'b0}}, outcomes[LEN-1:0]};
        always_comb begin
            index = next_pc[2 +: ROW];
            signature = next_pc[2+ROW-1 +: KEY] ^ (next_pc[2 +: KEY] << (i+2));
            for (int k = 0; k < LEN; k += ROW) begin
                index ^= bits[k +: ROW];
            end
            for (int k = 0; k < LEN; k += KEY) begin
                signature ^= bits[k +: KEY];
            end
            for (int k = 1; k < LEN; k += KEY-2) begin
                signature ^= bits[k +: KEY];
            end
        end
        initial begin
            for (int j = 0; j < 1 << ROW; j++) begin
                table_ram[j] = '0;
            end
        end
        always @(posedge clk) begin
            if (advance) begin
                fetched <= table_ram[index];
                sampled_index <= index;
                sampled_tag <= signature;
            end
            if (USE_HISTORY && train_direction && update_row) begin
                table_ram[old.index] <= changed;
            end
        end

        assign hit = USE_HISTORY && fetched.live && sampled_tag == fetched.tag;
        assign directions_now[i] = fetched.count[2];
        assign matches_now[i] = hit;
        assign old_directions[i] = old.counter.count[2];
        assign lookup.banks[i] = {sampled_index, sampled_tag, hit, fetched};
        assign old = trained.banks[i];
        assign hits[i] = old.hit;
        assign longer[i] = |(hits >> (i+1));
        assign provider[i] = old.hit && !longer[i];
        assign potential[i] = !old.hit && !longer[i] && old.counter.useful == 0;
        always_comb begin
            update_row = 1'b0;
            changed = old.counter;
            if (provider[i]) begin
                update_row = 1'b1;
                if (train.taken && old.counter.count != 7) begin
                    changed.count = old.counter.count + 1'b1;
                end
                else if (!train.taken && old.counter.count != 0) begin
                    changed.count = old.counter.count - 1'b1;
                end
                // Reward only correct overrides of the shorter history.
                if (shorter_direction[i] != old.counter.count[2]) begin
                    if (!wrong && old.counter.useful != 3) begin
                        changed.useful = old.counter.useful + 1'b1;
                    end
                    else if (wrong && old.counter.useful != 0) begin
                        changed.useful = old.counter.useful - 1'b1;
                    end
                end
            end
            else if (wrong && allocate[i]) begin
                update_row = 1'b1;
                changed.live = 1'b1;
                changed.tag = old.tag;
                changed.count = train.taken ? 3'd4 : 3'd3;
                changed.useful = 0;
            end
            else if (wrong && allocate == 0 && !longer[i] && old.counter.useful != 0) begin
                update_row = 1'b1;
                changed.useful = old.counter.useful - 1'b1;
            end
        end
    end

    // Index the primary target by the start of this pair. A transfer
    // in the extension always starts its pair at offset zero. A fetch
    // starting on its second word has its own prediction and leaves
    // the prediction for a preceding branch available.
    logic upper_start;
    assign upper_start = train.pc[2] && trained.base[0] && train.pc[3] == trained.base[1];
    assign update_index = clearing ? sweep : {train.pc[3 +: W], upper_start};
    assign beyond = use_second && (!second.conditional || choice);
    assign predict = (first_hit && (!first.conditional || choice)) || beyond;
    assign position = prediction.position;
    assign target = prediction.ret && depth != 0 ? {stack[top], 2'b00} : {prediction.target, 2'b00};

    // A predicted call supplies its link to the next fetch. Repair a
    // missed call or return from registered training data so a late
    // FP comparison never drives the stack. An immediate predicted
    // return cancels the missed push. For two calls keep the newer
    // link. An incomplete stack can cost a prediction miss.
    assign predicted_call = advance && !discard && predict && prediction.call;
    assign predicted_return = advance && !discard && predict && prediction.ret;
    assign missed_call = update && train.call && !train.predicted;
    assign missed_return = update && train.ret && !train.predicted;
    assign push = predicted_call || (missed_call && !predicted_return);
    assign pop = missed_return || (predicted_return && !missed_call);
    // A call in the second pair is two words farther from the PC.
    assign link = {pc[31:3], prediction.position} + (first_hit ? 30'd1 : 30'd3);
    assign extension_index = update_index[W:1] - 1'b1;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            top <= 0;
            depth <= 0;
        end
        else if (push) begin
            top <= top + 1'b1;
            if (depth != 8) begin
                depth <= depth + 1'b1;
            end
        end
        else if (pop && depth != 0) begin
            top <= top - 1'b1;
            depth <= depth - 1'b1;
        end
    end
    always_ff @(posedge clk) begin
        if (push) begin
            stack[top + 1'b1] <= predicted_call ? link : train.pc[31:2] + 1'b1;
        end
    end

    always_comb begin
        replacement.live = train.transfer;
        replacement.tag = train.pc[W+3 +: TAG];
        replacement.position = train.pc[2];
        replacement.call = train.call;
        replacement.ret = train.ret;
        replacement.target = train.target[31:2];
        replacement.conditional = train.conditional;
    end

    // Probe the target and direction banks in parallel. A prediction
    // resolved as a non-transfer clears its stale target. An alias may
    // evict a useful entry, but every predicted PC is checked in X.
    always_ff @(posedge clk) begin
        if (advance) begin
            first <= entries[next_pc[2 +: W+1]];
            second <= extensions[next_pc[3 +: W]];
        end
        if (clearing || update) begin
            entries[update_index] <= clearing ? '0 : replacement;
        end
        if (clearing || (update && !upper_start)) begin
            extensions[extension_index] <= clearing ? '0 : replacement;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            initialized <= 1'b0;
            clearing <= 1'b1;
            sweep <= 0;
        end
        else begin
            // The first lookup after the sweep has a defined tag and data.
            if (advance) begin
                initialized <= !clearing;
            end
            if (clearing) begin
                sweep <= sweep + 1'b1;
                clearing <= !(&sweep);
            end
        end
    end
endmodule
