// A tagged target is required even for a backward branch or a direct jump.
task automatic check_learned_targets();
    localparam word_t PARCEL_STRIDE = word_t'(ENTRIES << PC_ZERO_BITS);
    localparam word_t JUMP_REGISTER = 32'h00008067; // jalr x0,0(ra)
    localparam word_t JUMP_REGISTER_COMPRESSED = 32'hffff8082; // c.jr ra

    expect_prediction(0, conditional_branch(-16), CONTINUE, 0);
    expect_prediction(0, jump(8), CONTINUE, 0);
    expect_prediction(0, JUMP_REGISTER, CONTINUE, 0);
    train(0, 32'h1000, BRANCH, JALR);
    expect_prediction(0, JUMP_REGISTER, BRANCH, 32'h1000);
    expect_prediction(PARCEL_STRIDE, JUMP_REGISTER, CONTINUE, 0);
    expect_prediction(0, 32'h00000013, CONTINUE, 0); // addi x0,x0,0
    train(0, 32'h2000, BRANCH, JALR);
    expect_prediction(0, JUMP_REGISTER, BRANCH, 32'h2000);
    if (C_EXTENSION) begin
        expect_prediction(2, JUMP_REGISTER_COMPRESSED, CONTINUE, 0);
        train(2, 32'h3002, BRANCH, JALR);
        expect_prediction(2, JUMP_REGISTER_COMPRESSED, BRANCH, 32'h3002);
        expect_prediction(0, JUMP_REGISTER, BRANCH, 32'h2000);
        expect_prediction(2, 32'hffff9002, CONTINUE, 0); // c.ebreak
    end

    train(0, 32'h1000, BRANCH, JAL);
    expect_prediction(0, jump(8), BRANCH, 32'h1000);
    if (PREDICTOR == "bimodal") begin
        train(0, 32'h2000, BRANCH);
        expect_prediction(0, conditional_branch(16), BRANCH, 32'h2000);
        train(0, 32'h2000, CONTINUE);
        expect_prediction(0, conditional_branch(-16), CONTINUE, 0);
    end

    reset_tables();
    expect_prediction(0, JUMP_REGISTER, CONTINUE, 0);
    expect_prediction(0, conditional_branch(-16), CONTINUE, 0);
endtask
