`include "tandem_pkg.vh"

// Sixteen-instruction queue between fetch and decode. A push appends the
// instructions of one fetch block from position first to its end; the
// two oldest instructions are combinational outputs, and take removes zero to
// two of them. The block record travels beside the instructions, one per push;
// the prediction is read one stage later through prediction_id.
// Push only while room is set and for at most one further cycle.
module instruction_buffer (
    input logic clk,
    input logic n_rst,
    input logic clear,
    input logic push, // commits the write
    input logic write, // stores the inputs; may be set without push
    input logic [1:0] first,
    input logic single, // only the instruction at first; block_end is meaningless
    input tandem_pkg::block_end_t block_end,
    input tandem_pkg::slot_t [3:0] slots, // by position; block and pair are filled in here
    input logic [3:0] line_pair, // position may pair with the one before it
    input tandem_pkg::block_t block,
    input tandem_pkg::prediction_t prediction,
    input logic [1:0] take,
    output logic room,
    output logic [1:0] valid,
    output tandem_pkg::slot_t [1:0] head,
    output logic pair, // the second instruction may issue with the first
    output tandem_pkg::block_t [1:0] head_block,
    input logic [tandem_pkg::BLOCK_ID_W-1:0] prediction_id, // a block whose instruction has been taken
    output tandem_pkg::prediction_t taken_prediction
);
    import tandem_pkg::*;

    logic [4:0] head_pointer;
    logic [4:0] tail_pointer;
    logic [2:0][4:0] head_after; // head_pointer after taking zero to two instructions; take arrives late
    logic [BLOCK_ID_W-1:0] block_pointer;
    logic [4:0] used;
    logic [1:0] second_bank;

    // Bank b holds queue positions congruent to b, so a push rotates its slots.
    // Its first position at or after p is in row (p + 3 - b) / 4.
    logic [3:0][1:0] source; // position written to each bank
    slot_t [3:0] rotated;
    logic [3:0][1:0] write_row;
    logic [3:0][1:0] read_row;
    slot_t [3:0] banks_out;
    for (genvar b = 0; b < 4; b++) begin : bank
        logic [2:0][1:0] row_after;
        (* ram_style = "distributed" *) logic [$bits(slot_t)-1:0] queue [4];
        assign source[b] = 2'(b) - tail_pointer[1:0] + first;
        assign write_row[b] = 2'((5'(tail_pointer[3:0]) + 5'(3 - b)) >> 2);
        always_comb begin
            rotated[b] = slots[source[b]];
            rotated[b].block = block_pointer;
            rotated[b].pair = line_pair[source[b]] && source[b] != first;
            rotated[b].position = source[b];
        end
        always_ff @(posedge clk) begin
            if (write) begin
                queue[write_row[b]] <= rotated[b];
            end
        end
        assign banks_out[b] = queue[read_row[b]];

        // The row that holds the first position at or after next_head.
        always_comb begin
            for (int n = 0; n < 3; n++) begin
                row_after[n] = 2'((5'(head_after[n][3:0]) + 5'(3 - b)) >> 2);
            end
        end
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                read_row[b] <= '0;
            end
            else if (clear) begin
                read_row[b] <= '0;
            end
            else begin
                read_row[b] <= row_after[take];
            end
        end
    end

    // Tail after a push. block_end arrives late, so it only selects.
    logic [3:0][4:0] tail_after; // for each last position
    logic [4:0] pushed_tail;
    logic [1:0] last;
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            tail_after[i] = tail_pointer + 5'(i) - 5'(first) + 5'd1;
        end
        if (single) begin
            pushed_tail = tail_pointer + 5'd1;
            last = first;
        end
        else if (block_end.taken[0]) begin
            pushed_tail = block_end.last[0] ? tail_after[1] : tail_after[0];
            last = {1'b0, block_end.last[0]};
        end
        else if (block_end.taken[1]) begin
            pushed_tail = block_end.last[1] ? tail_after[3] : tail_after[2];
            last = {1'b1, block_end.last[1]};
        end
        else begin
            pushed_tail = tail_after[3];
            last = 2'd3;
        end
    end

    assign second_bank = head_pointer[1:0] + 2'd1;
    assign head[0] = banks_out[head_pointer[1:0]];
    assign head[1] = banks_out[second_bank];
    assign used = tail_pointer - head_pointer;
    assign valid = {used >= 5'd2, used != 5'd0};
    assign room = used <= 5'd8;
    for (genvar n = 0; n < 3; n++) begin : advance
        assign head_after[n] = head_pointer + 5'(n);
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            head_pointer <= '0;
            tail_pointer <= '0;
            block_pointer <= '0;
        end
        else begin
            head_pointer <= head_after[take];
            if (clear) begin
                head_pointer <= '0;
                tail_pointer <= '0;
                block_pointer <= '0;
            end
            else if (push) begin
                tail_pointer <= pushed_tail;
                block_pointer <= block_pointer + BLOCK_ID_W'(1);
            end
        end
    end

    // One copy of the block records for each output.
    for (genvar i = 0; i < 2; i++) begin : record
        (* ram_style = "distributed" *) logic [$bits(block_t)-1:0] blocks [2**BLOCK_ID_W];
        always_ff @(posedge clk) begin
            if (write) begin
                blocks[block_pointer] <= block;
            end
        end
        assign head_block[i] = blocks[head[i].block];
    end

    // Predictions are written one cycle after their block, which is in time for
    // an instruction that left the queue. The two instructions that were taken
    // last and the ten that can wait here never name more blocks than there are
    // records.
    (* ram_style = "distributed" *) logic [$bits(prediction_t)-1:0] predictions [2**BLOCK_ID_W];
    prediction_t arrived_prediction;
    logic [BLOCK_ID_W-1:0] arrived_block;
    always_ff @(posedge clk) begin
        arrived_prediction <= prediction;
        arrived_block <= block_pointer;
        predictions[arrived_block] <= arrived_prediction;
    end
    assign taken_prediction = predictions[prediction_id];

    // Whether the first instruction of a block may issue with the last one of
    // the block before it. The answer is registered with the push, and kept by
    // queue position from the next cycle on.
    logic arrived; // the block below was pushed in the previous cycle
    logic arrived_pair;
    logic [3:0] arrived_index; // queue position of its first instruction
    logic [3:0][31:0] arrived_instruction;
    predecode_t [3:0] arrived_pre;
    logic [1:0] arrived_last;
    logic [31:0] before_instruction; // last instruction of the latest block
    logic [31:0] held_instruction;
    predecode_t before_pre;
    predecode_t held_pre;
    logic [3:0] boundary_pair; // by position, if the block being pushed starts there
    logic [15:0] crossing; // by queue position
    logic [15:0] next_crossing;
    logic crossing_second; // crossing of the second oldest instruction
    logic second_arrived; // the second oldest instruction is the first of the block below
    assign before_instruction = arrived ? arrived_instruction[arrived_last] : held_instruction;
    assign before_pre = arrived ? arrived_pre[arrived_last] : held_pre;
    for (genvar i = 0; i < 4; i++) begin : boundary
        pair_check check (
            .older(before_instruction), .older_pre(before_pre),
            .younger(slots[i].instruction), .younger_pre(slots[i].pre), .pair(boundary_pair[i])
        );
    end
    always_comb begin
        next_crossing = crossing;
        if (arrived) begin
            next_crossing[arrived_index] = 1'b0;
        end
        for (int i = 0; i < 4; i++) begin
            if (write) begin
                next_crossing[tail_pointer[3:0] + 4'(i)] = 1'b0;
            end
        end
    end
    logic [2:0] second_after; // crossing_second after taking zero to two instructions
    logic [2:0] at_tail; // second_arrived likewise, if a block is pushed
    always_comb begin
        for (int n = 0; n < 3; n++) begin
            logic [3:0] index;
            index = head_after[n][3:0] + 4'd1;
            at_tail[n] = index == tail_pointer[3:0];
            second_after[n] = arrived && arrived_index == index ? arrived_pair : next_crossing[index];
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            arrived <= 1'b0;
        end
        else begin
            arrived <= push && !clear;
        end
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) begin
            arrived_instruction[i] <= slots[i].instruction;
            arrived_pre[i] <= slots[i].pre;
        end
        arrived_pair <= boundary_pair[first];
        arrived_last <= last;
        arrived_index <= tail_pointer[3:0];
        held_instruction <= before_instruction;
        held_pre <= before_pre;
        crossing <= next_crossing;
        if (arrived) begin
            crossing[arrived_index] <= arrived_pair;
        end
        // A clear empties the queue, so the value does not matter.
        crossing_second <= second_after[take];
        second_arrived <= at_tail[take];
    end
    assign pair = head[1].pair || crossing_second || (second_arrived && arrived_pair);
endmodule
