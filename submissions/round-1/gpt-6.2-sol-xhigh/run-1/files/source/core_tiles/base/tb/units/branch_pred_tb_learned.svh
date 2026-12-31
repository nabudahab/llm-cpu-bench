// Drive cold and repeated branches through the standalone predictor. Check
// full-PC matching, indirect target changes and nonbranch words at trained PCs.
// Run: make sim source/core_tiles/base/performance_core.toml BENCH=branch_pred_tb
    task automatic check_learned_targets();
        localparam word_t ENTRY_SPAN = word_t'(ENTRIES << PC_ZERO_BITS);
        localparam word_t INDIRECT = 32'h00008067; // jalr x0,0(ra)
        localparam word_t COMPRESSED_INDIRECT = 32'hffff8082; // c.jr ra
        localparam word_t NOP = 32'h00000013; // addi x0,x0,0

        expect_prediction(0, conditional_branch(-8), CONTINUE, 0);
        expect_prediction(0, jump(16), CONTINUE, 0);
        expect_prediction(0, INDIRECT, CONTINUE, 0);
        train(0, 16, BRANCH, JAL);
        expect_prediction(0, jump(16), BRANCH, 16);
        expect_prediction(ENTRY_SPAN, jump(16), CONTINUE, 0);
        expect_prediction(0, NOP, CONTINUE, 0);

        train(0, 32, BRANCH, JALR);
        expect_prediction(0, INDIRECT, BRANCH, 32);
        train(0, 64, BRANCH, JALR);
        expect_prediction(0, INDIRECT, BRANCH, 64);
        if (C_EXTENSION) begin
            train(2, 18, BRANCH, JALR);
            expect_prediction(2, COMPRESSED_INDIRECT, BRANCH, 18);
            expect_prediction(0, INDIRECT, BRANCH, 64);
        end
        if (PREDICTOR == "bimodal") begin
            train(8, 24, BRANCH);
            expect_prediction(8, conditional_branch(16), BRANCH, 24);
            train(8, 24, CONTINUE);
            expect_prediction(8, conditional_branch(16), CONTINUE, 0);
        end
        reset_tables();
        expect_prediction(0, INDIRECT, CONTINUE, 0);
    endtask
