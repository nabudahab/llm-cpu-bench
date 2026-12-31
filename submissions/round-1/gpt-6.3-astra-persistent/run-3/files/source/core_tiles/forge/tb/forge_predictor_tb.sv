`timescale 1ns/1ps
`include "riscv_pkg.vh"

// Drive both table sizes with the same PCs and outcomes. Check all three transfer
// positions, fetch lengths, history repair, coroutine links, returns and reset.
// Run: make sim configs/forge.toml BENCH=forge_predictor_tb
module forge_predictor_tb;
    import riscv_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    word_t pc;
    logic [1:0] limit = 2;
    logic [1:0] position;
    word_t next_pc;
    logic [1:0] words;
    logic train = 0;
    logic fetch = 0;
    logic redirect = 0;
    word_t origin;
    word_t target;
    logic taken;
    logic unconditional;
    logic call;
    logic ret;
    word_t small_pc;
    logic [1:0] small_words;
    forge_predictor dut (.*);
    forge_predictor #(.COMPACT(1)) compact (.next_pc(small_pc), .words(small_words), .*);
    always #5 clk = !clk;

    task automatic learn(
        input word_t addr,
        input word_t dest,
        input logic direction,
        input logic link = 0,
        input logic pop = 0,
        input logic wait_table = 1,
        input logic [1:0] index = 0
    );
        origin = addr;
        position = index;
        target = dest;
        taken = direction;
        call = link;
        ret = pop;
        unconditional = link || pop;
        train = 1;
        @(negedge clk);
        train = 0;
        call = 0;
        ret = 0;
        if (wait_table) begin
            @(negedge clk);
        end
    endtask

    task automatic check(input word_t addr, input word_t expected,
        input logic skip, input logic [1:0] length = 0);
        pc = addr;
        #1;
        assert (small_pc === next_pc && small_words === words)
        else begin
            $fatal(1, "Compact PC %h expected %h words=%d, got %h words=%d",
                addr, next_pc, words, small_pc, small_words);
        end
        assert (next_pc === expected && words === (skip ? 2'd1 : (length == 0 ? limit : length)))
        else begin
            $fatal(1, "PC %h expected %h words=%d, got %h words=%d",
                addr, expected, skip ? 2'd1 : (length == 0 ? limit : length), next_pc, words);
        end
    endtask

    initial begin
        @(negedge clk);
        n_rst = 1;
        check('h100, 'h108, 0);
        learn('h100, 'h200, 1);
        learn('h100, 'h200, 1);
        check('h100, 'h200, 1);
        check('h104, 'h10c, 0);
        limit = 1;
        check('h104, 'h108, 1);
        limit = 2;
        learn('h100, 'h200, 0);
        check('h100, 'h200, 1);
        learn('h100, 'h200, 0);
        check('h100, 'h108, 0);
        learn('h104, 'h400, 1, 0, 0, 1, 1);
        check('h100, 'h400, 0);
        check('h104, 'h10c, 0);
        // A transfer at the low word of the next beat can be second.
        learn('h108, 'h440, 1, 0, 0, 1, 1);
        check('h104, 'h440, 0);
        check('h100, 'h400, 0);
        check('h108, 'h110, 0);

        // Learn a return site, then call it again from nested callers.
        redirect = 1;
        learn('h200, 'h500, 1, 1, 0);
        learn('h518, 'h204, 1, 0, 1);
        learn('h300, 'h500, 1, 1, 0);
        // Both operations affect a trained return before the next write.
        learn('h508, 'h500, 1, 1, 0, 0);
        check('h518, 'h50c, 1);
        learn('h518, 'h50c, 1, 0, 1, 0);
        check('h518, 'h304, 1);

        // Predict a second call and its return before resolving either.
        // Recover the earlier return address on a wrong-path call.
        redirect = 0;
        fetch = 1;
        check('h200, 'h500, 1);
        @(negedge clk);
        check('h518, 'h204, 1);
        @(negedge clk);
        check('h518, 'h304, 1);
        check('h508, 'h500, 1);
        @(negedge clk);
        check('h518, 'h50c, 1);
        fetch = 0;
        redirect = 1;
        @(negedge clk);
        check('h518, 'h304, 1);

        // A coroutine jump pops the prior link and pushes its own.
        // The next return pops that link and exposes the older frame.
        learn('h400, 'h500, 1, 1, 0);
        learn('h540, 'h404, 1, 1, 1, 0);
        check('h518, 'h544, 1);
        learn('h518, 'h544, 1, 0, 1, 0);
        check('h518, 'h304, 1);

        // A single local counter cannot follow alternating outcomes.
        // Teach the two paths, then make the last prediction speculative.
        repeat (18) begin
            learn('h600, 'h700, 1);
            learn('h600, 'h700, 0);
        end
        check('h600, 'h700, 1);
        redirect = 0;
        fetch = 1;
        @(negedge clk);
        fetch = 0;
        check('h600, 'h608, 0);
        redirect = 1;
        @(negedge clk);
        check('h600, 'h700, 1);
        // At the edge of RAM the last position may be out of range.
        // A prediction there must then yield to sequential execution.
        limit = 3;
        check('h800, 'h80c, 0);
        learn('h808, 'h900, 1, 1, 0, 1, 2);
        check('h800, 'h900, 0);
        // Address 0x808 contributes word bits 2 even though the
        // containing fetch starts at a word address ending in 0.
        assert (dut.committed.path[1:0] == 2);
        redirect = 0;
        fetch = 1;
        @(negedge clk);
        fetch = 0;
        assert (dut.speculative.path[1:0] == 2);
        limit = 2;
        check('h800, 'h808, 0);
        limit = 3;
        check('h104, 'h440, 0, 2);
        n_rst = 0;
        #1;
        limit = 2;
        check('h518, 'h520, 0);
        $display("PASS forge_predictor");
        $finish;
    end
endmodule
