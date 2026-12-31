`timescale 1ns/1ps
`include "core_uarch_pkg.vh"

// frontend with its caches and predictors on a 100 MHz clock. The bench plays the core and
// the memory. Every instruction word holds its own address and the version of the code, and
// a hash of the address makes some of them branches, jumps, calls and returns. The
// bench consumes at random, follows the program, and redirects after a random delay when
// the prediction differs, as the core does, or after a fault.
// Checks: the consumed instructions are those of the program in order, with their address;
// a predicted-taken instruction is a branch or jump; faults for addresses outside
// memory and lines that return an error; no request while one is open; after a flush, code of
// the current version only; and that fewer than one in three branches and jumps is mispredicted.
// +instructions=<n> sets the length of the run (default 200000).
// Run: make sim source/core_tiles/vela/core.toml BENCH=frontend_tb
module frontend_tb;
    import core_uarch_pkg::*;

    typedef enum logic [2:0] {PLAIN, CONDITIONAL, JUMP, CALL, RETURN} kind_t;

    localparam logic [31:0] CODE = 32'h80000000;
    localparam int CODE_BYTES = 24576;            // more than the 16-KiB cache
    localparam logic [31:0] OUTSIDE = 32'h50000000;
    localparam logic [31:0] ERROR_LINE = CODE + 32'h1000;

    logic clk = 1'b0;
    logic rst = 1'b1;
    logic [1:0] out_valid;
    logic [1:0][31:0] out_instruction;
    tag_t [1:0] out_tag;
    logic out_fault;
    logic [1:0] consume = '0;
    logic [1:0][3:0] lookup_group;
    logic [1:0][31:4] pc_lookup;
    prediction_t [1:0] prediction_lookup;
    logic [31:2] indirect_target;
    logic indirect_pop = 1'b0;
    logic [2:0] redirect = '0;
    logic [31:2] redirect_pc = '0;
    logic [11:0] redirect_history = '0;
    logic [2:0] redirect_ras_pointer = '0;
    logic redirect_ras_push = 1'b0;
    logic [31:2] redirect_link = '0;
    resolution_t resolution = '0;
    logic flush_caches = 1'b0;
    logic busy;
    logic line_request;
    logic [31:5] line_address;
    logic line_valid = 1'b0;
    logic line_error = 1'b0;
    logic [255:0] line_data = '0;

    frontend #(.RESET_PC(CODE)) DUT (
        .clk(clk), .rst(rst), .out_valid(out_valid), .out_instruction(out_instruction), .out_tag(out_tag),
        .out_fault(out_fault), .consume(consume), .lookup_group(lookup_group), .pc_lookup(pc_lookup),
        .prediction_lookup(prediction_lookup), .indirect_target(indirect_target), .indirect_pop(indirect_pop),
        .redirect(redirect), .redirect_pc(redirect_pc), .redirect_history(redirect_history),
        .redirect_ras_pointer(redirect_ras_pointer), .redirect_ras_push(redirect_ras_push),
        .redirect_link(redirect_link), .resolution(resolution), .flush_caches(flush_caches), .busy(busy),
        .line_request(line_request), .line_address(line_address), .line_valid(line_valid),
        .line_error(line_error), .line_data(line_data)
    );
    assign lookup_group = {out_tag[1].group, out_tag[0].group};

    always #5 begin
        clk = !clk;
    end

    logic [1:0] version = '0;

    // The program.
    function automatic logic [31:0] hash(input logic [31:0] pc);
        logic [31:0] mixed;
        mixed = (pc >> 2) * 32'h9e3779b1; // 2^32 divided by the golden ratio
        return mixed ^ (mixed >> 15);
    endfunction

    function automatic kind_t kind_of(input logic [31:0] pc);
        case (hash(pc) % 32)
            0, 1, 2, 3: begin
                return CONDITIONAL;
            end

            4: begin
                return JUMP;
            end

            5: begin
                return CALL;
            end

            6: begin
                return RETURN;
            end

            default: begin
                return PLAIN;
            end
        endcase
    endfunction

    function automatic logic [31:0] target_of(input logic [31:0] pc);
        logic [31:0] h;
        h = hash(pc ^ 32'h5a5a0);
        return h[31:26] == 6'd0 ? OUTSIDE + (h & 32'hffc) : CODE + 4 * (h % (CODE_BYTES / 4));
    endfunction

    function automatic logic faults(input logic [31:0] pc);
        return pc[31:28] != CODE[31:28] || pc[31:5] == ERROR_LINE[31:5];
    endfunction

    // Memory with one open request.
    logic open = 1'b0;
    logic [31:5] open_line;
    int reply_left = 0;
    always @(negedge clk) begin
        line_valid = 1'b0;
        line_error = 1'b0;
        line_data = {8{$urandom()}};
        if (rst) begin
            open = 1'b0;
        end
        else if (open) begin
            if (reply_left == 0) begin
                open = 1'b0;
                line_valid = 1'b1;
                line_error = open_line == ERROR_LINE[31:5];
                for (int word = 0; word < 8; word++) begin
                    line_data[32*word +: 32] = {open_line, 3'(word), version};
                end
            end
            else begin
                reply_left--;
            end
        end
    end
    always @(posedge clk) begin
        if (!rst && line_request) begin
            assert (!open)
            else begin
                $fatal(1, "request for %x while %x is open", {line_address, 5'b0}, {open_line, 5'b0});
            end
            open = 1'b1;
            open_line = line_address;
            reply_left = $urandom_range(12);
        end
    end

    // The core.
    logic [31:0] pc = CODE;            // next instruction of the program
    logic [31:0] calls [$];
    int redirect_left = 0;             // cycles to a planned redirect, 0 without one
    logic settling = 1'b0;             // the outputs still show discarded instructions
    logic flushing = 1'b0;             // the code changed; flush once the frontend is idle
    logic [31:0] link;
    int instructions = 0;
    int limit;
    int transfers = 0;
    int mispredicted = 0;
    int idle = 0;

    function automatic void plan_redirect(input logic [31:0] target, input prediction_t prediction,
        input logic [1:0] slot);
        redirect_pc = target[31:2];
        redirect_history = history_before(prediction, slot);
        redirect_ras_pointer = prediction.ras_pointer;
        redirect_ras_push = 1'b0;
        redirect_left = $urandom_range(6, 1);
    endfunction

    // Execute the instruction in a lane and return whether the next one follows it.
    function automatic logic execute(input int lane);
        logic [31:0] here;
        logic [31:0] next;
        logic [31:0] predicted;
        kind_t kind;
        logic taken;
        here = {pc_lookup[lane], out_tag[lane].slot, 2'b00};
        assert (here == pc && (out_fault && lane == 0) == faults(pc))
        else begin
            $fatal(1, "instruction %0d at %x fault %b, expected %x fault %b", instructions, here, out_fault, pc, faults(pc));
        end
        instructions++;
        if (faults(pc)) begin
            pc = CODE + 4 * $urandom_range(CODE_BYTES / 4 - 1);
            plan_redirect(pc, prediction_lookup[lane], out_tag[lane].slot);
            return 1'b0;
        end
        assert (out_instruction[lane] == {pc[31:2], version})
        else begin
            $fatal(1, "word %x at %x, expected %x", out_instruction[lane], pc, {pc[31:2], version});
        end
        kind = kind_of(pc);
        taken = kind != PLAIN && (kind != CONDITIONAL || $urandom_range(9) < (hash(pc) >> 28 < 8 ? 1 : 9));
        assert (!(out_tag[lane].predicted_taken && kind == PLAIN))
        else begin
            $fatal(1, "plain instruction at %x predicted taken", pc);
        end
        next = pc + 4;
        if (kind == RETURN && calls.size() != 0) begin
            next = calls.pop_back();
        end
        else if (taken) begin
            next = target_of(pc);
        end
        if (kind == CALL) begin
            calls.push_back(pc + 4);
            if (calls.size() > 8) begin
                void'(calls.pop_front());
            end
        end
        predicted = pc + 4;
        if (out_tag[lane].predicted_taken) begin
            predicted = kind == RETURN ? {indirect_target, 2'b00} : target_of(pc);
            indirect_pop = kind == RETURN;
        end
        if (kind != PLAIN) begin
            transfers++;
            resolution.valid = 1'b1;
            resolution.conditional = kind == CONDITIONAL;
            resolution.taken = taken;
            resolution.allocate = taken && predicted != next;
            resolution.is_call = kind == CALL;
            resolution.is_return = kind == RETURN;
            resolution.is_indirect = kind == RETURN;
            resolution.pc = pc[31:2];
            resolution.target = next[31:2];
            resolution.prediction = prediction_lookup[lane];
        end
        if (predicted != next) begin
            mispredicted++;
            plan_redirect(next, prediction_lookup[lane], out_tag[lane].slot);
            if (kind == CONDITIONAL) begin
                redirect_history = {redirect_history[10:0], taken};
            end
            redirect_ras_push = kind == CALL;
            if (kind == RETURN) begin
                redirect_ras_pointer = redirect_ras_pointer - 3'd1;
            end
            link = pc + 4;
        end
        pc = next;
        return predicted == next && kind == PLAIN; // one branch or jump per cycle
    endfunction

    always @(negedge clk) begin
        redirect_link = redirect != 0 ? link[31:2] : 30'($urandom());
        settling = redirect != 0;
        redirect = '0;
        flush_caches = 1'b0;
        consume = '0;
        indirect_pop = 1'b0;
        resolution.valid = 1'b0;
        #1; // the replies and lookups settle
        if (!rst) begin
            idle++;
            assert (idle < 2000)
            else begin
                $fatal(1, "no instruction at %x for 2000 cycles", pc);
            end
            if (redirect_left != 0) begin
                redirect_left--;
                if (redirect_left == 0) begin
                    redirect = 3'($urandom_range(7, 1));
                end
                else begin
                    consume = 2'($urandom_range(out_valid[1] ? 2 : 32'(out_valid[0]))); // wrong path
                end
            end
            else if (flushing) begin
                if (!busy && !settling) begin
                    flushing = 1'b0;
                    flush_caches = 1'b1;
                    redirect = 3'b100;
                    redirect_pc = pc[31:2];
                    redirect_ras_push = 1'b0;
                end
            end
            else if (!settling) begin
                if (out_valid[0] && $urandom_range(7) != 0) begin
                    idle = 0;
                    consume = 2'd1;
                    if (execute(0) && out_valid[1] && $urandom_range(3) != 0) begin
                        consume = 2'd2;
                        void'(execute(1));
                    end
                end
                if (redirect_left == 0 && $urandom_range(20000) == 0) begin
                    flushing = 1'b1;
                    version++;
                end
            end
        end
    end

    initial begin
        if (!$value$plusargs("instructions=%d", limit)) begin
            limit = 200000;
        end
        repeat (4) begin
            @(negedge clk);
        end
        #2 rst = 1'b0;
        wait (instructions >= limit);
        assert (3 * mispredicted < transfers)
        else begin
            $fatal(1, "%0d of %0d branches and jumps mispredicted", mispredicted, transfers);
        end
        $display("PASS: frontend_tb, %0d instructions, %0d of %0d branches and jumps mispredicted", instructions,
            mispredicted, transfers);
        $finish;
    end
endmodule
