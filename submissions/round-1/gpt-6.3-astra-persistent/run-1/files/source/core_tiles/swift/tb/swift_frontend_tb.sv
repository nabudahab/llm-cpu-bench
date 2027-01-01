`timescale 1ns/1ps
`include "core_uarch_pkg.vh"
`include "memory_map_pkg.vh"
`include "cache_fabric_if.vh"

// Model variable-latency instruction fills and zero to three consumers.
// Train a taken exit on an odd word. Check the queued PC stream and
// decoded operands across stalls, redirects during a miss and a hold,
// nested calls ahead of retirement, return stack recovery, invalidation
// address wraparound, a partially queued block and a stop between
// the two beats of a block.
// Run: make sim configs/swift.toml BENCH=swift_frontend_tb.sv
module swift_frontend_tb;
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    localparam word_t BASE = memory_map_pkg::RAM_BASE;
    localparam word_t EXIT_PC = BASE + 12;
    localparam word_t TARGET = BASE + 64;

    logic clk = 0;
    logic n_rst = 0;
    logic stop = 1;
    logic hold = 0;
    logic redirect = 0;
    logic invalidate = 0;
    word_t restart_pc;
    feedback_t feedback;
    logic [1:0] take = 0;
    logic [2:0] available;
    decoded_t head[3];
    cache_fabric_if cache_bus();
    logic pause_fills = 0;

    always #5 clk = !clk;

    swift_frontend #(.RESET_PC(BASE)) dut (.*);

    // Mix signed offsets and upper immediates in one hot block.
    localparam word_t MIX = BASE + 'h3000;
    function automatic word_t contents(input word_t pc);
        case (pc)
            MIX: begin
                return 32'h123452b7; // lui t0,0x12345
            end

            MIX + 4: begin
                return 32'hbc9e7297; // auipc t0,0xbc9e7
            end

            MIX + 8: begin
                return 32'h641422ef; // jal t0,.+0x42e40
            end

            MIX + 12: begin
                return 32'hdecac2ef; // jal t0,.-0x53a14
            end

            default: begin
                return {pc[13:2], 5'd0, ADDI, 5'd5, ITYPE}; // addi t0,zero,word_index
            end
        endcase
    endfunction

    function automatic word_t immediate(input word_t pc);
        case (pc)
            MIX: begin
                return 32'h12345000;
            end

            MIX + 4: begin
                return 32'hbc9e7000;
            end

            MIX + 8: begin
                return 32'h42e40;
            end

            MIX + 12: begin
                return -32'h53a14;
            end

            default: begin
                return 32'($signed(pc[13:2]));
            end
        endcase
    endfunction

    function automatic word_t after(input word_t pc);
        return pc == EXIT_PC ? TARGET : pc + 4;
    endfunction

    assign cache_bus.instruction_wait = pause_fills;
    assign cache_bus.instruction_error = 0;
    assign cache_bus.instruction_data = {contents(cache_bus.instruction_address + 4),
        contents(cache_bus.instruction_address)};

    task automatic drain(input word_t start, input int words);
        word_t expected;
        word_t location;
        int fired;
        int consumed;
        expected = start;
        consumed = 0;
        while (consumed < words) begin
            location = expected;
            for (int lane = 0; lane < 3; lane++) begin
                if (available[lane]) begin
                    if (head[lane].fetch.pc !== location || head[lane].fetch.instruction !== contents(location) ||
                        head[lane].imm !== immediate(location) || head[lane].rd != 5 ||
                        head[lane].fetch.predicted !== (location == EXIT_PC) || head[lane].fetch.fault) begin
                        $fatal(1, "Lane %0d queued PC %h word %h expected PC %h word %h",
                            lane, head[lane].fetch.pc, head[lane].fetch.instruction, location, contents(location));
                    end
                    location = after(location);
                end
            end
            if ((available & (available + 1'b1)) != 0) begin
                $fatal(1, "Younger word available alone");
            end
            pause_fills = $urandom_range(2) == 0;
            hold = $urandom_range(4) == 0;
            take = 2'($urandom_range($countones(available)));
            fired = hold ? 0 : int'(take);
            repeat (fired) begin
                expected = after(expected);
            end
            consumed += fired;
            @(negedge clk);
        end
        hold = 0;
        take = 0;
        pause_fills = 0;
    endtask

    task automatic restart(input word_t pc, input bit sweep);
        restart_pc = pc;
        @(negedge clk);
        redirect = 1;
        invalidate = sweep;
        @(negedge clk);
        redirect = 0;
        invalidate = 0;
        if (available != 0) begin
            $fatal(1, "Redirect left a queued instruction");
        end
    endtask

    // Start just before mapped memory. Even the two faulting words
    // need their full PC for a precise trap. Accept three words at a
    // time so that the transition also straddles an issue group.
    task automatic cross_boundary(input word_t base);
        word_t expected;
        expected = base - 8;
        restart(expected, 0);
        repeat (2) begin
            while (!available[2]) begin
                @(negedge clk);
            end
            for (int lane = 0; lane < 3; lane++) begin
                if (head[lane].fetch.pc !== expected ||
                    head[lane].fetch.fault !== (expected - base >= 16)) begin
                    $fatal(1, "Boundary %h lane %0d PC %h fault %b expected PC %h",
                        base, lane, head[lane].fetch.pc, head[lane].fetch.fault, expected);
                end
                expected = expected + 4;
            end
            take = 3;
            @(negedge clk);
            take = 0;
        end
    endtask

    // Stand in for committed call and return instructions. The memory
    // supplies ordinary words so only training changes the fetch path.
    task automatic train(input word_t location, input word_t target_pc, input logic call);
        feedback = '0;
        feedback.valid = 1;
        feedback.pc = location;
        feedback.target = target_pc;
        feedback.taken = 1;
        feedback.call = call;
        feedback.ret = !call;
        @(negedge clk);
        feedback = '0;
    endtask

    task automatic predicted_word(input word_t location, input word_t target_pc);
        while (!available[0]) begin
            @(negedge clk);
        end
        if (head[0].fetch.pc !== location || !head[0].fetch.predicted || head[0].fetch.target !== target_pc) begin
            $fatal(1, "Fetch at %h -> %h expected %h -> %h",
                head[0].fetch.pc, head[0].fetch.target, location, target_pc);
        end
        take = 1;
        @(negedge clk);
        take = 0;
    endtask

    initial begin
        feedback = '0;
        repeat (2) @(negedge clk);
        n_rst = 1;
        feedback.valid = 1;
        feedback.pc = EXIT_PC;
        feedback.taken = 1;
        feedback.target = TARGET;
        @(negedge clk);
        feedback = '0;
        @(negedge clk);
        stop = 0;
        drain(BASE, 120);

        // With two hot blocks queued, free just two slots. The
        // following block splits at its midpoint. Hold the second
        // half across stalls, then check the complete stream.
        restart(TARGET, 0);
        repeat (4) @(negedge clk);
        take = 2;
        @(negedge clk);
        take = 0;
        @(negedge clk);
        hold = 1;
        repeat (3) begin
            if (dut.count !== 8 || dut.lookup_pc !== TARGET + 40 || dut.lookup_size !== 2) begin
                $fatal(1, "Partial block at %h leaves %d words, count %d",
                    dut.lookup_pc, dut.lookup_size, dut.count);
            end
            @(negedge clk);
        end
        hold = 0;
        drain(TARGET + 8, 36);

        pause_fills = 1;
        restart(BASE + 32'h1800, 0);
        wait (cache_bus.instruction_read);
        @(negedge clk);
        restart(BASE + 4, 0);
        drain(BASE + 4, 320);
        // Fill the queue, redirect while it is held, then drain
        // from the middle of a hot block.
        repeat (12) @(negedge clk);
        hold = 1;
        restart(BASE + 4, 0);
        repeat (3) @(negedge clk);
        hold = 0;
        drain(BASE + 4, 40);
        restart(BASE + 8, 0);
        drain(BASE + 8, 128);
        restart(EXIT_PC, 0);
        drain(EXIT_PC, 128);
        restart(BASE + 4, 1);
        drain(BASE + 4, 128);

        for (int start = -3; start <= 3; start++) begin
            restart(MIX + 4 * start, 0);
            drain(MIX + 4 * start, 12);
        end

        cross_boundary(BASE);
        cross_boundary(memory_map_pkg::BOOT_ROM_BASE);

        // Train two short calls. Both predictions must push the right
        // link before any of the predicted instructions retire.
        train(BASE + 'h304, BASE + 'h348, 1);
        train(BASE + 'h348, BASE + 'h38c, 1);
        train(BASE + 'h38c, BASE + 'h34c, 0);
        train(BASE + 'h34c, BASE + 'h308, 0);
        @(negedge clk);
        repeat (2) begin
            restart(BASE + 'h304, 0);
            predicted_word(BASE + 'h304, BASE + 'h348);
            predicted_word(BASE + 'h348, BASE + 'h38c);
            predicted_word(BASE + 'h38c, BASE + 'h34c);
            predicted_word(BASE + 'h34c, BASE + 'h308);
        end
        // Flush a path with two speculative links still live. A
        // return in the restart block must read the committed stack.
        train(BASE + 'h3ac, BASE + 'h400, 1);
        restart(BASE + 'h304, 0);
        repeat (8) @(negedge clk);
        restart(BASE + 'h38c, 0);
        predicted_word(BASE + 'h38c, BASE + 'h3b0);

        // A cold aligned block needs two lines. Stop while the first
        // beat is blocked, then release it. The port must stay idle
        // once the outstanding beat has drained.
        pause_fills = 1;
        restart(BASE + 32'h2004, 1);
        wait (cache_bus.instruction_read);
        @(negedge clk);
        stop = 1;
        @(negedge clk);
        if (!cache_bus.instruction_read) begin
            $fatal(1, "Stop withdrew a blocked instruction request");
        end
        pause_fills = 0;
        repeat (8) begin
            @(negedge clk);
            if (cache_bus.instruction_read) begin
                $fatal(1, "Instruction request after stop drained the first beat");
            end
        end
        $display("PASS swift_frontend_tb");
        $finish;
    end

    initial begin
        repeat (8192) @(negedge clk); // budget for stalls, sweeps and back-to-back cold fills
        $fatal(1, "Timeout waiting for fetch");
    end
endmodule
