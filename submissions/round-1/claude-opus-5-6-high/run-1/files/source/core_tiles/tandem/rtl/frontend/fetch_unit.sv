`include "tandem_pkg.vh"

// Instruction fetch: a 16 KiB direct-mapped instruction cache with 16-byte
// lines, the branch predictor and the instruction buffer.
//
// A fetch reads one line at the clock edge and is checked in the next cycle, so
// a predicted-taken instruction costs one empty fetch cycle. redirect restarts
// fetch in the cycle that presents it. A miss reads two 64-bit words through
// refill_*: hold refill_request and refill_address until refill_accept; the
// words return in order with refill_valid. Only addresses in RAM and ROM are
// read; any other address delivers one slot with fault set and stops fetch until
// the next redirect. Pulse invalidate, with a redirect at or after the end of
// busy, to drop every line and every predicted target.
module fetch_unit #(
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] RAM_BASE = 32'h80000000,
    parameter logic [31:0] RAM_BYTES = 32'h20000,
    parameter logic [31:0] ROM_BASE = 0,
    parameter logic [31:0] ROM_BYTES = 32'h1000
) (
    input logic clk,
    input logic n_rst,
    input tandem_pkg::redirect_t redirect,
    input tandem_pkg::train_t train,
    input logic invalidate,
    output logic busy, // the invalidation sweep is running
    output logic refill_request,
    output logic refill_ram, // the address is in RAM
    output logic [31:3] refill_address,
    input logic refill_accept,
    input logic refill_valid,
    input logic refill_error,
    input logic [63:0] refill_data,
    input logic [1:0] take,
    output logic [1:0] valid,
    output tandem_pkg::slot_t [1:0] head,
    output logic pair,
    output tandem_pkg::block_t [1:0] head_block,
    input logic [tandem_pkg::BLOCK_ID_W-1:0] prediction_id, // of an instruction that was taken
    output tandem_pkg::prediction_t taken_prediction
);
    import tandem_pkg::*;

    localparam int LINES = 2**LINE_W;
    localparam int PRE_W = $bits(predecode_t);
    localparam int WORD_W = 32 + PRE_W;

    typedef struct packed {
        logic valid;
        logic [TAG_W-1:0] tag;
        logic [3:1] pair;
        logic [3:0][WORD_W-1:0] words;
    } line_t;

    // Fetch address.
    logic [31:2] next_pc;
    logic [31:2] fetch_pc;
    logic resteer; // a taken prediction or a miss in the previous cycle
    logic [31:2] resteer_pc;
    logic room;
    logic refilling;
    logic stopped; // after a fetch fault
    logic go;
    always_comb begin
        if (redirect.valid) begin
            fetch_pc = redirect.pc;
        end
        else if (resteer) begin
            fetch_pc = resteer_pc;
        end
        else begin
            fetch_pc = next_pc;
        end
        go = (redirect.valid || room) && !refilling && !busy && (redirect.valid || !stopped);
    end

    logic check_valid;
    logic [31:2] check_pc;
    logic far; // check_pc has address bits that the tags leave out
    logic live; // the fetch being checked is on the predicted path
    logic hit;
    logic fault; // this address cannot be fetched
    logic taken;
    logic [31:2] target;
    logic start_refill;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            next_pc <= RESET_PC[31:2];
            check_valid <= 1'b0;
            resteer <= 1'b0;
        end
        else begin
            check_valid <= go;
            next_pc <= go ? {fetch_pc[31:4] + 28'd1, 2'b00} : fetch_pc;
            resteer <= live && (!hit || taken);
        end
    end
    always_ff @(posedge clk) begin
        if (go) begin
            check_pc <= fetch_pc;
            far <= fetch_pc[30:18] != '0;
        end
        resteer_pc <= hit ? target : check_pc;
    end
    assign live = check_valid && !resteer && !redirect.valid && !stopped;

    // Instruction cache. Lines come only from RAM and ROM, whose addresses
    // differ in the bits of near_pc_t.
    (* ram_style = "block" *) logic [$bits(line_t)-1:0] lines [LINES];
    initial begin
        lines = '{default: '0};
    end
    line_t line;
    line_t new_line;
    logic write_line;
    logic [LINE_W-1:0] write_index;
    always_ff @(posedge clk) begin
        if (write_line) begin
            lines[write_index] <= new_line;
        end
        if (go) begin
            line <= lines[fetch_pc[4+:LINE_W]];
        end
    end

    function automatic logic inside_region(input logic [31:4] address, input logic [31:0] base, input logic [31:0] bytes);
        logic [31:0] offset;
        offset = {address, 4'b0} - base;
        return offset < bytes;
    endfunction

    // Fetch repeats the address of a refused line unless a redirect arrives, so
    // the next check delivers the fault.
    logic refused;
    logic abandoned; // a redirect arrived during the refill
    assign fault = refused;
    assign hit = (line.valid && line.tag == {check_pc[31], check_pc[17:TAG_LOW]} && !far) || fault;
    assign start_refill = live && !hit;

    // Refill: read the line, classify its instructions and write it.
    typedef enum logic [1:0] {
        REFILL_IDLE,
        REFILL_CHECK, // is the address in RAM or ROM
        REFILL_READ,
        REFILL_WRITE
    } refill_t;

    refill_t state;
    logic [31:4] refill_line;
    logic [1:0] requested;
    logic second; // the next word to arrive is the second
    logic in_ram;
    logic in_rom;
    logic [1:0][31:0] arrived;
    logic arrived_valid;
    logic arrived_second;
    logic failed;
    predecode_t [1:0] arrived_pre;
    logic [1:0][31:0] known; // the same words one cycle later, with known_pre
    predecode_t [1:0] known_pre;
    logic known_valid;
    logic known_second;
    logic [31:0] older_instruction; // last instruction of the first word
    predecode_t older_pre;
    logic pair_low;
    logic pair_high;
    assign refilling = state != REFILL_IDLE;
    assign in_ram = inside_region(refill_line, RAM_BASE, RAM_BYTES);
    assign in_rom = inside_region(refill_line, ROM_BASE, ROM_BYTES);
    assign refill_request = state == REFILL_READ && requested != 2'd2;
    assign refill_address = {refill_line, requested[0]};
    predecoder predecode_low (.instruction(arrived[0]), .pre(arrived_pre[0]));
    predecoder predecode_high (.instruction(arrived[1]), .pre(arrived_pre[1]));
    pair_check check_low (
        .older(older_instruction), .older_pre(older_pre),
        .younger(known[0]), .younger_pre(known_pre[0]), .pair(pair_low)
    );
    pair_check check_high (
        .older(known[0]), .older_pre(known_pre[0]),
        .younger(known[1]), .younger_pre(known_pre[1]), .pair(pair_high)
    );
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= REFILL_IDLE;
            refused <= 1'b0;
            abandoned <= 1'b0;
            arrived_valid <= 1'b0;
            known_valid <= 1'b0;
        end
        else begin
            arrived_valid <= refill_valid;
            known_valid <= arrived_valid;
            case (state)
                REFILL_IDLE: begin
                    abandoned <= 1'b0;
                    if (start_refill) begin
                        state <= REFILL_CHECK;
                    end
                end

                REFILL_CHECK: begin
                    refused <= !in_ram && !in_rom && !abandoned;
                    state <= in_ram || in_rom ? REFILL_READ : REFILL_IDLE;
                end

                REFILL_READ: begin
                    if (known_valid && known_second) begin
                        refused <= failed && !abandoned;
                        state <= failed ? REFILL_IDLE : REFILL_WRITE;
                    end
                end

                default: begin
                    state <= REFILL_IDLE;
                end
            endcase
            if (redirect.valid) begin
                refused <= 1'b0;
                abandoned <= 1'b1;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (state == REFILL_IDLE) begin
            refill_line <= check_pc[31:4];
            requested <= '0;
            second <= 1'b0;
            failed <= 1'b0;
        end
        else begin
            if (refill_request && refill_accept) begin
                requested <= requested + 2'd1;
            end
            if (refill_valid) begin
                second <= 1'b1;
                failed <= failed || refill_error;
            end
        end
        if (state == REFILL_CHECK) begin
            refill_ram <= in_ram;
        end
        arrived <= refill_data;
        arrived_second <= second;
        known <= arrived;
        known_pre <= arrived_pre;
        known_second <= arrived_second;
        if (known_valid) begin
            older_instruction <= known[1];
            older_pre <= known_pre[1];
        end
    end

    // The write register also carries the invalidation sweep.
    logic [LINE_W-1:0] sweep;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            busy <= 1'b1;
            sweep <= '0;
        end
        else if (invalidate) begin
            busy <= 1'b1;
            sweep <= '0;
        end
        else if (busy) begin
            busy <= sweep != '1;
            sweep <= sweep + LINE_W'(1);
        end
    end
    always_ff @(posedge clk) begin
        write_index <= busy ? sweep : refill_line[4+:LINE_W];
        write_line <= busy || (state == REFILL_READ && known_valid && known_second && !failed);
        new_line.valid <= !busy;
        new_line.tag <= {refill_line[31], refill_line[17:TAG_LOW]};
        if (known_valid && !known_second) begin
            new_line.words[0] <= {legal_only(known_pre[0]), known[0]};
            new_line.words[1] <= {legal_only(known_pre[1]), known[1]};
            new_line.pair[1] <= pair_high;
        end
        if (known_valid && known_second) begin
            new_line.words[2] <= {legal_only(known_pre[0]), known[0]};
            new_line.words[3] <= {legal_only(known_pre[1]), known[1]};
            new_line.pair[2] <= pair_low;
            new_line.pair[3] <= pair_high;
        end
    end

    // Prediction and delivery.
    block_t block;
    prediction_t prediction;
    block_end_t block_end;
    assign taken = prediction.taken;
    assign target = prediction.target;
    branch_predictor predictor (
        .clk(clk), .n_rst(n_rst), .lookup(go), .lookup_pc(fetch_pc), .accept(live && hit),
        .redirect(redirect), .train(train), .clear(busy), .clear_row(sweep),
        .block_end(block_end), .block(block), .prediction(prediction)
    );

    slot_t [3:0] slots;
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            slots[i] = '0;
            slots[i].instruction = line.words[i][31:0];
            slots[i].pre = line.words[i][32+:PRE_W];
            slots[i].fault = fault;
            if (fault) begin
                slots[i].pre = '0;
                slots[i].pre.place = PLACE_ALONE;
            end
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            stopped <= 1'b0;
        end
        else if (redirect.valid) begin
            stopped <= 1'b0;
        end
        else if (live && fault) begin
            stopped <= 1'b1;
        end
    end
    instruction_buffer buffer (
        .clk(clk), .n_rst(n_rst), .clear(redirect.valid), .push(live && hit), .write(check_valid),
        .first(check_pc[3:2]), .single(fault), .block_end(block_end), .slots(slots),
        .line_pair(fault ? '0 : {line.pair, 1'b0}), .block(block), .prediction(prediction), .take(take), .room(room), .valid(valid),
        .head(head), .pair(pair), .head_block(head_block),
        .prediction_id(prediction_id), .taken_prediction(taken_prediction)
    );
endmodule
