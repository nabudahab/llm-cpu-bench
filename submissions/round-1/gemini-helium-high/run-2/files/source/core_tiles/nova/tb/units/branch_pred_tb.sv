`timescale 1ns/1ps
`include "branch_pred_if.vh"

// Directed checks for branch_pred (gshare LUTRAM BHT + compressed bit-1 indexed
// PC-tagged BTB + fetch-time ghr snapshot). Tests static B/J and compressed
// jump/branch targets, non-aliasing between halfword PCs in the same word,
// fetch-time ghr snapshot training, counter saturation endpoints, tag-checked
// BTB replacement, reset clearing, and HART_ID worker sizing.
// Run: make sim source/core_tiles/nova/core.toml BENCH=branch_pred_tb.sv
module branch_pred_tb;
    import riscv_pkg::*;
    import core_uarch_pkg::*;
    import datapath_packets_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    always #5 clk = !clk;

    branch_pred_if bpif();
    branch_pred #(.HART_ID(32'd0)) DUT(clk, n_rst, bpif);

    branch_pred_if bpif_worker();
    branch_pred #(.HART_ID(32'd1)) DUT_W(clk, n_rst, bpif_worker);

    branch_fetch_t requests;
    branch_feedback_t feedback;
    int checks = 0;

    localparam int EFF_BHT_W = BHT_INDEX_W;
    localparam int EFF_BTB_W = BTB_INDEX_W;
    localparam int BTB_ENTRIES = 1 << EFF_BTB_W;
    localparam word_t BTB_ALIAS_STRIDE = word_t'(BTB_ENTRIES * (C_EXTENSION ? 2 : 4));

    assign bpif.fetch = requests;
    assign bpif.feedback = feedback;
    assign bpif_worker.fetch = requests;
    assign bpif_worker.feedback = feedback;

    function automatic word_t conditional_branch(input int offset);
        logic [12:0] displacement;
        displacement = 13'(offset);
        return {displacement[12], displacement[10:5], 5'd0, 5'd0, 3'b000,
            displacement[4:1], displacement[11], 7'b1100011}; // beq x0, x0, offset
    endfunction

    function automatic word_t jump(input int offset);
        logic [20:0] displacement;
        displacement = 21'(offset);
        return {displacement[20], displacement[10:1], displacement[11],
            displacement[19:12], 5'd0, 7'b1101111}; // jal x0, offset
    endfunction

    function automatic word_t compressed_jump(input int offset, input logic link);
        logic [11:0] displacement;
        displacement = 12'(offset);
        return {16'hffff, link ? 3'b001 : 3'b101, displacement[11], displacement[4],
            displacement[9:8], displacement[10], displacement[6], displacement[7],
            displacement[3:1], displacement[5], 2'b01}; // c.j / c.jal
    endfunction

    function automatic word_t compressed_branch(input int offset, input logic invert);
        logic [8:0] displacement;
        displacement = 9'(offset);
        return {16'hffff, 2'b11, invert, displacement[8], displacement[4:3], 3'd0,
            displacement[7:6], displacement[2:1], displacement[5], 2'b01}; // c.beqz / c.bnez
    endfunction

    function automatic logic [EFF_BHT_W-1:0] bht_index(input word_t pc, input logic [9:0] ghr);
        logic [EFF_BHT_W-1:0] pc_bits;
        pc_bits = C_EXTENSION ? pc[EFF_BHT_W:1] : pc[EFF_BHT_W+1:2];
        return pc_bits ^ (GSHARE ? ghr[EFF_BHT_W-1:0] : '0);
    endfunction

    task automatic expect_prediction(
        input word_t pc,
        input word_t instruction,
        input pcSRC_t action,
        input word_t target
    );
        requests.pc = pc;
        requests.instruction.raw = instruction;
        #1;
        assert (bpif.prediction.action === action &&
            (action != BRANCH || bpif.prediction.target === target))
        else begin
            $fatal(1, "Prediction PC=%08x insn=%08x action=%x target=%08x expected=%x/%08x",
                pc, instruction, bpif.prediction.action, bpif.prediction.target, action, target);
        end
        checks++;
    endtask

    task automatic expect_state(
        input word_t pc,
        input logic [9:0] ghr,
        input logic tracked,
        input bht_path_t path
    );
        logic [EFF_BHT_W-1:0] idx;
        idx = bht_index(pc, ghr);
        assert (DUT.history.bht_tracked[idx] === tracked &&
            (!tracked || DUT.history.bht_counters.storage[idx] === path))
        else begin
            $fatal(1, "State PC=%08x ghr=%03x idx=%0x got tracked=%b path=%x expected=%b/%x",
                pc, ghr, idx, DUT.history.bht_tracked[idx],
                DUT.history.bht_counters.storage[idx], tracked, path);
        end
        checks++;
    endtask

    task automatic train(
        input word_t pc,
        input word_t target,
        input pcSRC_t action,
        input opcode_t opcode = BTYPE,
        input logic enable = 1'b1,
        input logic [9:0] ghr = 10'd0
    );
        @(negedge clk);
        feedback = '{enable: enable, pc: pc, target: target, opcode: opcode, action: action, ghr: ghr};
        @(negedge clk);
        feedback = '0;
        @(posedge clk);
        #1;
    endtask

    task automatic reset_tables();
        @(negedge clk);
        n_rst = 0;
        #1;
        n_rst = 1;
    endtask

    initial begin
        logic [9:0] saved_ghr;
        pcSRC_t taken;
        pcSRC_t forward;
        word_t alias_pc;

        requests = '0;
        feedback = '0;
        repeat (2) @(negedge clk);
        n_rst = 1;

        taken = PREDICTOR == "none" ? CONTINUE : BRANCH;
        forward = PREDICTOR == "always_taken" ? BRANCH : CONTINUE;
        alias_pc = BTB_ALIAS_STRIDE;

        // Cold static predictions.
        expect_prediction(32'h0000_0000, conditional_branch(-16), taken, 32'hffff_fff0);
        expect_prediction(32'h0000_0000, conditional_branch(12), forward, 32'd12);
        expect_prediction(32'h0000_0000, jump(8), taken, 32'd8);
        expect_prediction(32'h0000_0000, 32'h0000_0013, CONTINUE, 32'd0); // addi x0, x0, 0
        expect_prediction(32'h0000_0000, 32'h0000_0067, CONTINUE, 32'd0); // jalr x0, 0(x0)

        if (C_EXTENSION) begin
            expect_prediction(32'h0000_0002, compressed_branch(-8, 1'b0), taken, 32'hffff_fffa);
            expect_prediction(32'h0000_0002, compressed_branch(8, 1'b1), forward, 32'd10);
            expect_prediction(32'h0000_0002, compressed_jump(8, 1'b1), taken, 32'd10);
        end

        // Disabled feedback leaves state untouched.
        train(32'h0, 32'h1000, BRANCH, BTYPE, 1'b0, 10'd0);
        expect_prediction(32'h0, conditional_branch(-16), taken, 32'hffff_fff0);

        // PC-tagged BTB: exact PC hits saved target, aliased PC falls back to decoded target.
        train(32'h0, 32'h1000, BRANCH, BTYPE, 1'b1, 10'd0);
        expect_prediction(32'h0, conditional_branch(-16), taken, BTB == "off" ? 32'hffff_fff0 : 32'h1000);
        if (BTB == "pc_tagged") begin
            expect_prediction(alias_pc, conditional_branch(-16), taken, alias_pc - 32'd16);
        end

        // Compressed bit-1 BTB independence: PC=2 must not hit PC=0's target.
        if (C_EXTENSION && BTB == "pc_tagged") begin
            expect_prediction(32'h2, compressed_jump(8, 1'b0), taken, 32'd10);
            train(32'h2, 32'h2002, BRANCH, JAL, 1'b1, 10'd0);
            expect_prediction(32'h2, compressed_jump(8, 1'b0), taken, 32'h2002);
            expect_prediction(32'h0, conditional_branch(-16), taken, 32'h1000);
        end

        // Exact ghr snapshot training and counter saturation.
        if (PREDICTOR == "bimodal") begin
            reset_tables();
            saved_ghr = 10'h005;
            train(32'h40, 32'h3000, BRANCH, BTYPE, 1'b1, saved_ghr);
            expect_state(32'h40, saved_ghr, 1'b1, TAKE_W);
            train(32'h40, 32'h3000, BRANCH, BTYPE, 1'b1, saved_ghr);
            expect_state(32'h40, saved_ghr, 1'b1, TAKE_S);
            train(32'h40, 32'h3000, BRANCH, BTYPE, 1'b1, saved_ghr);
            expect_state(32'h40, saved_ghr, 1'b1, TAKE_S);
            train(32'h40, 32'h3000, CONTINUE, BTYPE, 1'b1, saved_ghr);
            expect_state(32'h40, saved_ghr, 1'b1, TAKE_W);
            train(32'h40, 32'h3000, CONTINUE, BTYPE, 1'b1, saved_ghr);
            expect_state(32'h40, saved_ghr, 1'b1, STAY_W);
            train(32'h40, 32'h3000, CONTINUE, BTYPE, 1'b1, saved_ghr);
            expect_state(32'h40, saved_ghr, 1'b1, STAY_S);
            train(32'h40, 32'h3000, CONTINUE, BTYPE, 1'b1, saved_ghr);
            expect_state(32'h40, saved_ghr, 1'b1, STAY_S);

            // Different fetch-time ghr must leave saved_ghr entry untouched.
            if (GSHARE) begin
                train(32'h40, 32'h3000, BRANCH, BTYPE, 1'b1, 10'h002);
                expect_state(32'h40, saved_ghr, 1'b1, STAY_S);
                expect_state(32'h40, 10'h002, 1'b1, TAKE_W);
            end
        end

        // Worker HART_ID=1 instance produces valid predictions and honors sizing.
        assert (DUT_W.EFF_BHT_W == (BHT_INDEX_W < 5 ? BHT_INDEX_W : 5))
        else $fatal(1, "Worker BHT width mismatch");
        assert (DUT_W.EFF_BTB_W == (BTB_INDEX_W < 4 ? BTB_INDEX_W : 4))
        else $fatal(1, "Worker BTB width mismatch");
        checks += 2;

        // Reset clears tracked bits, ghr and BTB valid bits.
        reset_tables();
        expect_state(32'h40, 10'h005, 1'b0, STAY_S);
        expect_prediction(32'h0, conditional_branch(-16), taken, 32'hffff_fff0);
        assert (bpif.prediction.ghr == 10'd0)
        else $fatal(1, "Reset did not clear ghr");
        checks++;

        $display("PASS: %0d branch_pred checks (BHT_W=%0d BTB_W=%0d GSHARE=%0d)",
            checks, EFF_BHT_W, EFF_BTB_W, GSHARE);
        $finish;
    end

    initial begin
        #100000;
        $fatal(1, "Predictor test timeout");
    end
endmodule
