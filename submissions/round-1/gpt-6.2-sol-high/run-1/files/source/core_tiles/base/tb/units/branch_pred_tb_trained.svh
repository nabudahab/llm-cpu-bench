// Run: make sim configs/bench.toml BENCH=branch_pred_tb
task automatic check_trained_targets();
    localparam word_t ALIAS_PC = word_t'(1 << (BTB_INDEX_W + PC_ZERO_BITS));
    localparam word_t FALL_THROUGH = 32'h00000013; // addi x0,x0,0
    localparam word_t INDIRECT_JUMP = 32'h00008067; // jalr x0,0(ra)
    word_t second_pc;
    second_pc = word_t'(1 << PC_ZERO_BITS);

    expect_prediction(0, jump(8), CONTINUE, 0);
    train(0, 32'h100, BRANCH, JAL, 1'b0);
    expect_prediction(0, jump(8), CONTINUE, 0);
    train(0, 32'h100, BRANCH, JAL);
    expect_prediction(0, jump(8), BRANCH, 32'h100);
    expect_prediction(0, FALL_THROUGH, BRANCH, 32'h100);
    expect_prediction(ALIAS_PC, jump(8), CONTINUE, 0);

    train(second_pc, 32'h200, BRANCH, JALR);
    expect_prediction(second_pc, INDIRECT_JUMP, BRANCH, 32'h200);
    train(second_pc, 32'h300, BRANCH, JALR);
    expect_prediction(second_pc, INDIRECT_JUMP, BRANCH, 32'h300);
    expect_prediction(0, jump(8), BRANCH, 32'h100);

    train(0, 32'h100, CONTINUE);
    expect_prediction(0, conditional_branch(8), CONTINUE, 0);
    train(0, 32'h100, BRANCH);
    expect_prediction(0, conditional_branch(8), BRANCH, 32'h100);
    train(ALIAS_PC, 32'h400, CONTINUE);
    expect_prediction(ALIAS_PC, conditional_branch(8), CONTINUE, 0);
    expect_prediction(0, conditional_branch(8), CONTINUE, 0);
    train(ALIAS_PC, 32'h400, BRANCH);
    expect_prediction(ALIAS_PC, conditional_branch(8), BRANCH, 32'h400);

    reset_tables();
    expect_prediction(ALIAS_PC, conditional_branch(8), CONTINUE, 0);
    expect_prediction(second_pc, INDIRECT_JUMP, CONTINUE, 0);
endtask
