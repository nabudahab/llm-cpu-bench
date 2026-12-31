`include "core_uarch_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// Instruction fetch: a 16-KiB direct-mapped cache, branch prediction and a queue of
// 16-byte fetch groups that supplies up to two instructions per cycle.
//
// F0 presents fetch_pc to the synchronous memories. F1 checks the tag, predicts
// the next group and either queues the group or requests its line. A predicted
// taken branch costs one fetch cycle. Each group receives an identifier;
// pc_lookup and prediction_lookup return its address and predictor state until
// sixteen younger groups exist, longer than any instruction stays in the pipeline.
//
// Any bit of redirect discards every group and restarts at redirect_pc. In the following cycle the
// outputs still show discarded instructions, which the core has to ignore. Pulse flush_caches
// together with redirect, while the pipeline is empty and busy is low, to clear the
// cache tags and target buffer.
module frontend #(
    parameter logic [31:0] RESET_PC = 0
) (
    input logic clk,
    input logic rst,

    // Oldest unconsumed instructions. consume removes 0, 1 or 2 of them.
    output logic [1:0] out_valid,
    output logic [1:0][31:0] out_instruction,
    output core_uarch_pkg::tag_t [1:0] out_tag,
    output logic out_fault,
    input logic [1:0] consume,

    input logic [1:0][3:0] lookup_group,
    output logic [1:0][31:4] pc_lookup,
    output core_uarch_pkg::prediction_t [1:0] prediction_lookup,

    // Predicted targets of predicted-taken jalr instructions, in program order.
    output logic [31:2] indirect_target,
    input logic indirect_pop,

    input logic [2:0] redirect,    // settles late, so each bit enters the last gates itself
    input logic [31:2] redirect_pc,
    input logic [11:0] redirect_history,
    input logic [2:0] redirect_ras_pointer,
    input logic redirect_ras_push, // redirect_link becomes the new top
    input logic [31:2] redirect_link, // valid one cycle after redirect
    input core_uarch_pkg::resolution_t resolution,

    input logic flush_caches,
    output logic busy,

    output logic line_request,
    output logic [31:5] line_address,
    input logic line_valid,   // line_data answers the outstanding request
    input logic line_error,
    input logic [255:0] line_data
);
    import core_uarch_pkg::*;
    import memory_map_pkg::*;

    localparam int RAM_W = $clog2(soc_config_pkg::RAM_BYTES);
    localparam int ROM_W = $clog2(soc_config_pkg::BOOT_ROM_BYTES);
    localparam int CODE_W = RAM_W - 1; // {is ROM, address[RAM_W-1:2]}
    localparam int TAG_W = RAM_W - 14 + 1;
    localparam int TARGET_TAG_W = RAM_W - 13 + 1;

    typedef enum logic [1:0] {TARGET_CONDITIONAL, TARGET_JUMP, TARGET_CALL, TARGET_RETURN} target_kind_t;
    typedef struct packed {
        logic valid;
        logic [TARGET_TAG_W-1:0] tag;
        logic slot;             // odd word of the 8-byte half
        target_kind_t kind;
        logic is_indirect;
        logic [CODE_W-1:0] target;
    } target_entry_t;
    typedef struct packed {
        logic [127:0] data;
        logic [3:0] group;
        logic [1:0] start;
        logic [1:0] last;
        logic taken;
        logic fault;
    } fetch_group_t;

    function automatic logic [CODE_W-1:0] compress(input logic [31:2] pc);
        return {!pc[31], pc[RAM_W-1:2]};
    endfunction

    function automatic logic [31:2] expand(input logic [CODE_W-1:0] code);
        return code[CODE_W-1] ? {BOOT_ROM_BASE[31:RAM_W], code[CODE_W-2:0]} : {RAM_BASE[31:RAM_W], code[CODE_W-2:0]};
    endfunction

    // F0
    (* extract_enable = "no" *) logic [31:2] fetch_pc; // redirect is too late for a clock enable
    (* keep = "true" *) logic [31:2] predicted_pc;     // next without a redirect
    logic [31:2] next_fetch_pc;
    logic [31:4] next_group;
    logic f0_valid;
    logic f0_in_ram;
    logic f0_in_rom;
    (* extract_enable = "no" *) logic [11:0] history;
    (* keep = "true" *) logic [11:0] predicted_history;
    logic [11:0] next_history;
    // F1
    logic f1_valid;
    logic f1_live;               // valid and not discarded by the preceding redirect
    logic [31:2] f1_pc;
    logic f1_fault;              // outside memory, or a line that returned an error
    logic [31:4] f1_next_group;
    logic f1_in_rom;
    logic [11:0] f1_history;
    logic f1_hit;
    logic f1_accept;
    logic f1_miss;
    logic [127:0] f1_data;
    logic [TAG_W:0] tag_entry;
    target_entry_t [1:0] target_entry;
    logic [1:0][1:0] global_counter;
    logic [1:0][1:0] local_counter;
    logic [1:0][1:0] chooser;
    logic [1:0] half_conditional;
    logic [1:0] half_taken;
    logic [3:0] taken_at;        // a branch in this word is predicted taken
    logic predict_taken;
    logic [1:0] predict_slot;
    target_entry_t predict_entry;
    logic [31:2] predict_target;

    logic repair;               // follows redirect by one cycle

    // Cache and target buffer clearing, one entry per cycle.
    logic clearing;
    logic [8:0] clear_index;

    logic miss_pending;
    logic [31:5] miss_line;
    logic error_valid;     // the line at miss_line returned an error
    logic install;

    fetch_group_t [2:0] queue;
    logic [1:0] queue_filled;   // groups in the queue, or in it only to be skipped
    logic queue_spent;          // the only group went to the output in full on its way in
    logic [1:0] queue_count;
    logic [1:0] queue_slot;     // next instruction of queue[0]

    assign busy = clearing || miss_pending;
    assign next_group = fetch_pc[31:4] + 28'd1;
    assign f0_in_ram = fetch_pc[31:RAM_W] == RAM_BASE[31:RAM_W];
    assign f0_in_rom = fetch_pc[31:ROM_W] == BOOT_ROM_BASE[31:ROM_W];
    // Room for this group and the one in F1.
    assign f0_valid = !busy && !flush_caches && (repair || 3'(queue_count) + 3'(f1_valid) <= 3'd2);
    assign queue_count = queue_spent ? 2'd0 : queue_filled;

    assign f1_hit = tag_entry == {1'b1, f1_in_rom, f1_pc[RAM_W-1:14]};
    assign f1_live = f1_valid && !repair;
    assign f1_accept = f1_live && (f1_hit || f1_fault);
    assign f1_miss = f1_live && !(f1_hit || f1_fault);

    // Each 8-byte half predicts at most one branch.
    always_comb begin
        for (int half = 0; half < 2; half++) begin
            logic present;
            present = target_entry[half].valid &&
                target_entry[half].tag == {f1_in_rom, f1_pc[RAM_W-1:13]} &&
                {1'(half), target_entry[half].slot} >= f1_pc[3:2];
            half_conditional[half] = present && target_entry[half].kind == TARGET_CONDITIONAL;
            half_taken[half] = present && (target_entry[half].kind != TARGET_CONDITIONAL ||
                (chooser[half][1] ? global_counter[half][1] : local_counter[half][1]));
        end
        for (int word = 0; word < 4; word++) begin
            taken_at[word] = !f1_fault && half_taken[word / 2] && target_entry[word / 2].slot == 1'(word);
        end
        predict_taken = |half_taken;
        predict_entry = half_taken[0] ? target_entry[0] : target_entry[1];
        predict_slot = {!half_taken[0], predict_entry.slot};
    end

    // Return addresses. The pointer addresses the top entry.
    logic [CODE_W-1:0] ras [8];
    logic [2:0] ras_pointer;
    // The stack changes one cycle after a prediction or a redirect, before the group that
    // follows either reaches F1.
    logic push;
    logic pop;
    logic [31:2] push_address;
    logic repair_push;
    logic [2:0] repair_pointer;
    logic [2:0] ras_write_pointer;
    assign ras_write_pointer = (repair ? repair_pointer : ras_pointer) + 3'd1;
    always_ff @(posedge clk) begin
        push <= f1_accept && predict_taken && predict_entry.kind == TARGET_CALL;
        pop <= f1_accept && predict_taken && predict_entry.kind == TARGET_RETURN;
        push_address <= predict_slot == 2'd3 ? {f1_next_group, 2'b00} : {f1_pc[31:4], predict_slot + 2'd1};
        repair <= redirect != '0 || rst;
        repair_push <= redirect_ras_push;
        repair_pointer <= redirect_ras_pointer;
        if (repair) begin
            ras_pointer <= repair_push ? ras_write_pointer : repair_pointer;
        end
        else if (push) begin
            ras_pointer <= ras_write_pointer;
        end
        else if (pop) begin
            ras_pointer <= ras_pointer - 3'd1;
        end
        if (repair ? repair_push : push) begin
            ras[ras_write_pointer] <= compress(repair ? redirect_link : push_address);
        end
        if (rst) begin
            ras_pointer <= '0;
        end
    end

    assign predict_target = expand(predict_entry.kind == TARGET_RETURN ? ras[ras_pointer] : predict_entry.target);

    always_comb begin
        predicted_history = history;
        if (f1_accept) begin
            if (half_conditional[0] && !half_taken[0] && half_conditional[1]) begin
                predicted_history = {history[9:0], 1'b0, half_taken[1]};
            end
            else if (half_conditional[0] || (!half_taken[0] && half_conditional[1])) begin
                predicted_history = {history[10:0], half_conditional[0] ? half_taken[0] : half_taken[1]};
            end
        end
        next_history = (redirect[0] || redirect[1] || redirect[2]) ? redirect_history : predicted_history;
    end

    always_comb begin
        if (f1_miss) begin
            predicted_pc = f1_pc;
        end
        else if (f1_live && predict_taken && !f1_fault) begin
            predicted_pc = predict_target;
        end
        else if (f0_valid) begin
            predicted_pc = {next_group, 2'b00};
        end
        else begin
            predicted_pc = fetch_pc;
        end
        next_fetch_pc = (redirect[0] || redirect[1] || redirect[2]) ? redirect_pc : predicted_pc;
    end

    always_ff @(posedge clk) begin
        fetch_pc <= next_fetch_pc;
        history <= next_history;
        f1_valid <= f0_valid && !f1_miss && !(f1_accept && predict_taken && !f1_fault);
        f1_pc <= fetch_pc;
        f1_fault <= (!f0_in_ram && !f0_in_rom) || (error_valid && fetch_pc[31:5] == miss_line);
        f1_next_group <= next_group;
        f1_in_rom <= f0_in_rom;
        f1_history <= history;
        if (rst) begin
            fetch_pc <= RESET_PC[31:2];
            f1_valid <= 1'b0;
            history <= '0;
        end
    end

    // One line request at a time, which may belong to a path that is being discarded.
    // The line is installed in any case and the new path retries.
    assign line_request = f1_miss && !miss_pending;
    assign line_address = f1_pc[31:5];
    assign install = line_valid && !line_error;
    always_ff @(posedge clk) begin
        if (line_request) begin
            miss_pending <= 1'b1;
            miss_line <= f1_pc[31:5];
            error_valid <= 1'b0;
        end
        else if (line_valid) begin
            miss_pending <= 1'b0;
            error_valid <= line_error;
        end
        if (flush_caches) begin
            clearing <= 1'b1;
            error_valid <= 1'b0;
        end
        else if (clearing) begin
            clear_index <= clear_index + 9'd1;
            clearing <= clear_index != 9'h1ff;
        end
        if (rst) begin
            miss_pending <= 1'b0;
            error_valid <= 1'b0;
            clearing <= 1'b1;
            clear_index <= '0;
        end
    end

    icache_ram data_ram (
        .clk(clk), .read_enable(1'b1), .read_group(fetch_pc[13:4]), .read_data(f1_data),
        .write_enable(install), .write_line(miss_line[13:5]), .write_data(line_data)
    );

    (* ram_style = "block" *) logic [TAG_W:0] tag_ram [512];
    always_ff @(posedge clk) begin
        tag_entry <= tag_ram[fetch_pc[13:5]];
        if (clearing || install) begin
            tag_ram[clearing ? clear_index : miss_line[13:5]] <=
                clearing ? '0 : {1'b1, !miss_line[31], miss_line[RAM_W-1:14]};
        end
    end

    // Direction counters: global indexed by address and history, local by address,
    // and a chooser that trains toward whichever of the two was right.
    logic [11:0] global_index;
    logic [11:0] update_global_index;
    resolution_t update;
    logic [1:0] old_global;
    logic [1:0] old_local;
    logic [1:0] old_chooser;
    assign global_index = fetch_pc[15:4] ^ history;
    always_ff @(posedge clk) begin
        update <= resolution;
        if (rst) begin
            update.valid <= 1'b0;
        end
    end
    assign update_global_index = update.pc[15:4] ^ update.prediction.index_history;
    assign old_global = update.prediction.global_counter[update.pc[3]];
    assign old_local = update.prediction.local_counter[update.pc[3]];
    assign old_chooser = update.prediction.chooser[update.pc[3]];

    function automatic logic [1:0] train(input logic [1:0] counter, input logic up);
        if (up) begin
            return counter == 2'd3 ? 2'd3 : counter + 2'd1;
        end
        else begin
            return counter == 2'd0 ? 2'd0 : counter - 2'd1;
        end
    endfunction

    for (genvar half = 0; half < 2; half++) begin : halves
        (* ram_style = "block" *) logic [1:0] global_ram [4096];
        (* ram_style = "block" *) logic [3:0] local_ram [4096];
        (* ram_style = "block" *) logic [$bits(target_entry_t)-1:0] target_ram [512];
        logic write_direction;
        logic write_target;
        target_entry_t new_target;
        initial begin
            for (int i = 0; i < 4096; i++) begin
                global_ram[i] = 2'd1;
                local_ram[i] = 4'b0101;
            end
        end
        assign write_direction = update.valid && update.conditional && update.pc[3] == 1'(half);
        assign write_target = update.valid && update.allocate && update.pc[3] == 1'(half);
        always_comb begin
            // Execution compares only the targets of jalr with the prediction, so a target that
            // the entry cannot hold, outside memory, must not enter the buffer.
            new_target.valid = !clearing && expand(compress(update.target)) == update.target;
            new_target.tag = {!update.pc[31], update.pc[RAM_W-1:13]};
            new_target.slot = update.pc[2];
            new_target.kind = update.conditional ? TARGET_CONDITIONAL :
                update.is_return ? TARGET_RETURN : update.is_call ? TARGET_CALL : TARGET_JUMP;
            new_target.is_indirect = update.is_indirect;
            new_target.target = compress(update.target);
        end
        always_ff @(posedge clk) begin
            global_counter[half] <= global_ram[global_index];
            if (write_direction) begin
                global_ram[update_global_index] <= train(old_global, update.taken);
            end
        end
        always_ff @(posedge clk) begin
            {chooser[half], local_counter[half]} <= local_ram[fetch_pc[15:4]];
            if (write_direction) begin
                local_ram[update.pc[15:4]] <= {
                    (old_global[1] == old_local[1]) ? old_chooser : train(old_chooser, old_global[1] == update.taken),
                    train(old_local, update.taken)};
            end
        end
        always_ff @(posedge clk) begin
            target_entry[half] <= target_ram[fetch_pc[12:4]];
            if (clearing || write_target) begin
                target_ram[clearing ? clear_index : update.pc[12:4]] <= new_target;
            end
        end
    end

    // Per-group address and predictor state.
    logic [3:0] f1_group;
    (* ram_style = "distributed" *) logic [31:4] pc_ram [16];
    (* ram_style = "distributed" *) prediction_t prediction_ram [16];
    prediction_t f1_prediction;
    always_comb begin
        f1_prediction.index_history = f1_history;
        f1_prediction.history = history;
        f1_prediction.conditional = half_conditional;
        f1_prediction.conditional_slot = {target_entry[1].slot, target_entry[0].slot};
        f1_prediction.global_counter = global_counter;
        f1_prediction.local_counter = local_counter;
        f1_prediction.chooser = chooser;
        f1_prediction.ras_pointer = ras_pointer;
        for (int lane = 0; lane < 2; lane++) begin
            pc_lookup[lane] = pc_ram[lookup_group[lane]];
            prediction_lookup[lane] = prediction_ram[lookup_group[lane]];
        end
    end
    always_ff @(posedge clk) begin
        if (f1_accept) begin
            pc_ram[f1_group] <= f1_pc[31:4];
            prediction_ram[f1_group] <= f1_prediction;
            f1_group <= f1_group + 4'd1;
        end
        if (rst) begin
            f1_group <= '0;
        end
    end

    (* ram_style = "distributed" *) logic [CODE_W-1:0] indirect_ram [16];
    logic [3:0] indirect_head;
    logic [3:0] indirect_tail;
    assign indirect_target = expand(indirect_ram[indirect_head]);
    always_ff @(posedge clk) begin
        if (f1_accept && !f1_fault && predict_taken && predict_entry.is_indirect) begin
            indirect_ram[indirect_tail] <= compress(predict_target);
            indirect_tail <= indirect_tail + 4'd1;
        end
        if (indirect_pop) begin
            indirect_head <= indirect_head + 4'd1;
        end
        if (repair) begin
            indirect_head <= '0;
            indirect_tail <= '0;
        end
    end

    // The queue and the two-entry output register. The output refills from queue[0],
    // or from F1 while the queue is empty. The queue shifts without regard to F1.
    fetch_group_t f1_out;
    logic queue_empty;
    logic [1:0] f1_slot;
    logic [1:0] f1_available;    // instructions in the source, saturating at 2
    logic [1:0] queue_available;
    logic [1:0] available;
    logic [1:0] kept;            // output entries that remain after consume
    logic [1:0] room;
    logic [1:0] f1_count;        // instructions that move to the output
    logic [1:0] queue_moves;
    logic f1_done;               // nothing of the source remains
    logic queue_done;
    logic [1:0][31:0] f1_instruction;
    logic [1:0][31:0] queue_instruction;
    tag_t [1:0] f1_tag;
    tag_t [1:0] queue_tag;
    logic [1:0][31:0] source_instruction;
    tag_t [1:0] source_tag;
    logic source_fault;
    logic [1:0] output_count;
    logic queue_pop;

    function automatic logic [1:0] smaller(input logic [1:0] a, input logic [1:0] b);
        return a < b ? a : b;
    endfunction

    always_comb begin
        f1_out.data = f1_data;
        f1_out.group = f1_group;
        f1_out.start = f1_pc[3:2];
        f1_out.taken = predict_taken && !f1_fault;
        f1_out.fault = f1_fault;
        f1_out.last = f1_fault ? f1_pc[3:2] : predict_taken ? predict_slot : 2'd3;

        queue_empty = queue_count == 2'd0;
        f1_slot = f1_pc[3:2];
        for (int lane = 0; lane < 2; lane++) begin
            f1_instruction[lane] = f1_data[32*(f1_slot + 2'(lane)) +: 32];
            f1_tag[lane] = '{group: f1_group, slot: f1_slot + 2'(lane), predicted_taken: taken_at[f1_slot + 2'(lane)]};
            queue_instruction[lane] = queue[0].data[32*(queue_slot + 2'(lane)) +: 32];
            queue_tag[lane] = '{group: queue[0].group, slot: queue_slot + 2'(lane),
                predicted_taken: queue[0].taken && queue_slot + 2'(lane) == queue[0].last};
        end
        source_instruction = queue_empty ? f1_instruction : queue_instruction;
        source_tag = queue_empty ? f1_tag : queue_tag;
        source_fault = queue_empty ? f1_fault : queue[0].fault;

        kept = output_count - consume;
        // A faulting instruction waits for lane 0, which carries the fault flag.
        room = source_fault && kept != 2'd0 ? 2'd0 : 2'd2 - kept;
        f1_available = !f1_accept ? 2'd0 : (f1_fault || taken_at[f1_slot] || f1_slot == 2'd3) ? 2'd1 : 2'd2;
        queue_available = queue_slot == queue[0].last ? 2'd1 : 2'd2;
        available = queue_empty ? f1_available : queue_available;
        f1_count = smaller(f1_available, room);
        queue_moves = smaller(queue_available, room);
        f1_done = (f1_count == 2'd1 && f1_available == 2'd1) ||
            (f1_count == 2'd2 && (taken_at[f1_slot + 2'd1] || f1_slot == 2'd2));
        queue_done = queue_moves != 2'd0 && 3'(queue_slot) + 3'(queue_moves) > 3'(queue[0].last);
        queue_pop = !queue_empty && queue_done;
    end

    always_ff @(posedge clk) begin
        if (kept == 2'd0) begin
            out_instruction <= source_instruction;
            out_tag <= source_tag;
            out_fault <= source_fault;
        end
        else if (kept == 2'd1) begin
            if (consume != 2'd0) begin
                out_instruction[0] <= out_instruction[1];
                out_tag[0] <= out_tag[1];
                out_fault <= 1'b0; // a faulting group supplies one instruction
            end
            out_instruction[1] <= source_instruction[0];
            out_tag[1] <= source_tag[0];
        end
        output_count <= kept + smaller(available, room);

        // Shift toward queue[0], then append.
        if (queue_pop) begin
            queue[0] <= queue_count == 2'd1 ? f1_out : queue[1];
            queue[1] <= queue_count == 2'd2 ? f1_out : queue[2];
            queue[2] <= f1_out;
        end
        else begin
            if (queue_count == 2'd0) begin
                queue[0] <= f1_out;
            end
            if (queue_count <= 2'd1) begin
                queue[1] <= f1_out;
            end
            if (queue_count <= 2'd2) begin
                queue[2] <= f1_out;
            end
        end
        queue_filled <= queue_count + 2'(f1_accept) - 2'(queue_pop);
        queue_spent <= queue_empty && f1_done;
        if (queue_pop) begin
            queue_slot <= queue_count == 2'd1 ? f1_pc[3:2] : queue[1].start;
        end
        else if (queue_count == 2'd0) begin
            queue_slot <= f1_pc[3:2] + f1_count;
        end
        else begin
            queue_slot <= queue_slot + queue_moves;
        end
        if (repair || rst) begin
            output_count <= 2'd0;
            queue_filled <= 2'd0;
            queue_spent <= 1'b0;
        end
    end
    assign out_valid = {output_count == 2'd2, output_count != 2'd0};
endmodule
