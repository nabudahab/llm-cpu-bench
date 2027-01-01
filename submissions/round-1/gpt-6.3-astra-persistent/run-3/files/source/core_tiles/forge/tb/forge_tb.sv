`timescale 1ns/1ps
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "trap_causes_pkg.vh"

// One Forge hart with synchronous instruction and data probes. The model
// accepts a posted store every seventh edge and commits it one edge later.
// A hart using shared FP has exclusive use of the arithmetic channel here.
// Check lane eligibility and bypass classes against full decode across OP, OP-IMM,
// upper immediate and memory function fields.
// Check retirement order, branch annulment, forwarding, a fault after an
// older write, MRET, fences, adjacent loads, FP dependencies and illegal
// encodings in either word of a pair. Exercise both original and
// sign-extended results of a load before overwriting its destination.
// Check load response forwarding into the ALU, extensions and branches.
// Check that replay stops at a branch and that a code rewrite discards old instructions.
// Check a branch can annul a paired access before MMIO or a fault.
// Pair FP arithmetic with loads to RAM, a blocking device and a fault.
// Follow loaded pointers through both halves of a beat to data and a fault.
// A fixed MMIO beat tests a dependent RAM load and byte and halfword consumers.
// Reset during a divide and check retirement restarts at RESET_PC.
// Check the last RAM word retires before the sequential fetch fault.
// Check a trailing branch or direct jump and two writes before a fault. A three-wide
// hart also exercises both branch positions and three simultaneous writes.
// Cover both MUL-to-ADD forwarding paths and Zbkb dependencies.
// Mask both results of an ALU pair and read the resulting registers.
// Exercise chained logic and adds, loop exit and trap CSRs after a taken branch
// to a misaligned address. Check minstret across the exception.
// Run: make sim configs/forge.toml BENCH=forge_tb
module forge_tb;
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import memory_map_pkg::*;
    import trap_causes_pkg::*;
    import datapath_report_pkg::*;

    localparam bit WIDE = core_uarch_pkg::WIDE_HARTS > 0;

    logic clk = 0;
    logic n_rst = 0;
    cache_fabric_if cache_bus();
    coherent_bus_if coherent();
    datapath_report_if #(.LANES(3)) report();
    forge #(.RESET_PC(RAM_BASE)) dut (
        .clk, .n_rst, .cache_bus, .coherent, .report, .halted(), .flushed(),
        .soft_irq(1'b0), .timer_irq(1'b0), .external_irq(1'b0)
    );
    always #5 clk = !clk;

    if (core_uarch_pkg::FAST_HARTS == 0) begin : arithmetic
        fp_channel_pkg::operands_t packet;
        fp_channel_pkg::fp_response_t reply;

        assign packet = cache_bus.fp_request.data;
        assign cache_bus.fp_response = reply;
        forge_fpu unit (
            .clk, .n_rst, .valid(cache_bus.fp_request.valid), .ready(reply.ready),
            .instruction(packet.instruction), .rounding(packet.rounding), .operand_a(packet.a),
            .operand_b(packet.b), .operand_c(packet.c), .integer_a(packet.integer_a),
            .early(reply.early), .early_result(reply.early_result), .early_flags(reply.early_flags),
            .complete(reply.complete), .destination(reply.destination), .result(reply.result),
            .flags(reply.flags)
        );
    end

    word_t image[64];
    beat_t data = 64'h1234828b; // low byte and halfword have their sign bits set
    beat_t posted;
    byte_mask_t lanes = 0;
    int cycles = 0;
    int writes = 0;
    assign cache_bus.data_wait = cycles % 7 != 0;
    assign cache_bus.data_error = 0;
    assign cache_bus.data_read_data = {RAM_BASE + 32'd128, 32'hc35a81f7};
    assign cache_bus.instruction_wait = 1;
    assign cache_bus.instruction_error = 0;

    logic patch_trial = 1'b0;
    logic patch_valid = 1'b0;
    word_t patch;
    word_t even_word;
    logic [4:0] even_beat;
    assign even_word = patch_valid && even_beat == 16 ? patch : image[{even_beat, 1'b0}];
    assign even_beat = {cache_bus.fetch_offset[7:4] + 4'(cache_bus.fetch_offset[3]), 1'b0};

    always @(posedge clk) begin
        cycles <= cycles + 1;
        if (cache_bus.fetch_enable) begin
            cache_bus.fetch_beats[0] <= {image[{even_beat, 1'b1}], even_word};
            cache_bus.fetch_beats[1] <= {image[{cache_bus.fetch_offset[7:4], 2'd3}],
                image[{cache_bus.fetch_offset[7:4], 2'd2}]};
        end
        case (cache_bus.load_offset[31:3])
            16: begin // RAM_BASE + 128
                cache_bus.load_pair <= data;
            end

            17: begin // two pointers at RAM_BASE + 136
                cache_bus.load_pair <= {RAM_BASE + 32'd124, RAM_BASE + 32'd148};
            end

            18: begin // points back to the low word of beat 17
                cache_bus.load_pair <= {32'b0, RAM_BASE + 32'd136};
            end

            default: begin
                cache_bus.load_pair <= '0;
            end
        endcase
        lanes <= 0;
        if (cache_bus.posted && !cache_bus.data_wait) begin
            assert (cache_bus.data_address == RAM_BASE + 128);
            if (!patch_trial) begin
                writes <= writes + 1;
            end
            lanes <= cache_bus.data_mask;
            posted <= cache_bus.data_write_data;
        end
        // In the window test the store replaces the instruction in
        // the low word of beat 16 on the ordinary broadcast edge.
        if (!n_rst) begin
            patch_valid <= 1'b0;
        end
        else if (patch_trial && |lanes) begin
            assert (lanes == 8'h0f && posted[31:0] == 32'h00530313); // addi x6,x6,5
            patch_valid <= 1'b1;
            patch <= posted[31:0];
        end
        for (int i = 0; i < 8; i++) begin
            if (lanes[i] && !patch_trial) begin
                data[8*i +: 8] <= posted[8*i +: 8];
            end
        end
    end

    logic main_trial = 0;

    // Interrupt a long divide between rising edges. After release the
    // first publication belongs to the replacement image at RESET_PC.
    task automatic check_reset;
        bit interrupted;
        int retired;
        retired = 0;
        interrupted = 0;
        image[0] = 32'hfff00093; // addi x1,x0,-1
        image[1] = 32'h00300113; // addi x2,x0,3
        image[2] = 32'h0220d1b3; // divu x3,x1,x2
        image[3] = 32'h00118213; // addi x4,x3,1
        image[4] = 32'h0000006f; // jal x0,.
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (40) begin
            @(negedge clk);
            if (dut.divide_request && !dut.divide_done) begin
                interrupted = 1;
                break;
            end
        end
        assert (interrupted)
        else begin
            $fatal(1, "Division did not start");
        end
        // Cross the request edge and one quotient step.
        repeat (2) @(negedge clk);
        assert (dut.divide_request && !dut.divide_done);
        #1;
        n_rst = 0;
        #1;
        assert (!dut.divide_request && !cache_bus.posted);
        for (int lane = 0; lane < 3; lane++) begin
            assert (!report.retired[lane].valid);
        end
        image[0] = 32'h00700193; // addi x3,x0,7
        image[1] = 32'h0000006f; // jal x0,.
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (50) begin
            @(negedge clk);
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (!item.trap && item.order == 64'(retired));
                    if (retired == 0) begin
                        assert (item.pc == RAM_BASE && item.rd_write &&
                            item.rd == 3 && item.rd_value == 7);
                    end
                    else begin
                        assert (item.pc == RAM_BASE + 4 && !item.rd_write);
                    end
                    retired++;
                end
            end
        end
        assert (retired > 1);
        n_rst = 0;
    endtask

    // Jump into the final word of RAM. The probe's other bank wraps
    // into executable code, but the word beyond RAM must fault.
    task automatic check_last_word;
        localparam word_t OFFSET = soc_config_pkg::RAM_BYTES - 4;
        localparam word_t LAST_PC = RAM_BASE + OFFSET;
        localparam word_t PAGE = LAST_PC + 2048; // JALR sign-extends its 12-bit displacement.
        logic [63:0] expected;

        expected = 0;
        image[0] = {PAGE[31:12], 12'h137}; // lui x2,%hi(LAST_PC)
        image[1] = {LAST_PC[11:0], 20'h10067}; // jalr zero,%lo(LAST_PC)(x2)
        image[OFFSET[7:2]] = 32'h05500193; // addi x3,zero,85
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (50) begin
            @(negedge clk);
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.order == expected);
                    if (expected == 2) begin
                        assert (!item.trap && item.pc == LAST_PC && item.rd_write &&
                            item.rd == 3 && item.rd_value == 85);
                    end
                    else if (expected == 3) begin
                        assert (item.trap && item.cause == INSTRUCTION_ACCESS_FAULT &&
                            item.pc == LAST_PC + 4 && item.instruction == 0);
                        n_rst = 0;
                        return;
                    end
                    else begin
                        assert (!item.trap);
                    end
                    expected++;
                end
            end
        end
        $fatal(1, "Fetch did not fault beyond %h", LAST_PC);
    endtask

    // The branch follows a multiply and targets an ALU instruction.
    // Train the taken edge, then check the untaken exit adds nothing.
    task automatic check_loop;
        word_t expected_pc;
        int iterations;

        expected_pc = RAM_BASE;
        iterations = 0;
        image[0] = 32'h01200313; // addi x6,zero,18
        image[1] = 32'h00000393; // addi x7,zero,0
        image[2] = 32'h00b38393; // addi x7,x7,11
        image[3] = 32'hfff30313; // addi x6,x6,-1
        image[4] = 32'h027302b3; // mul x5,x6,x7
        image[5] = 32'hfe031ae3; // bne x6,zero,-12
        image[6] = 32'h00000073; // ecall
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (160) begin
            @(negedge clk);
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc);
                    if (item.pc == RAM_BASE + 24) begin
                        assert (item.trap && item.cause == ENVIRONMENT_CALL && iterations == 18);
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap);
                    if (item.pc == RAM_BASE + 8) begin
                        iterations++;
                        assert (item.rd_write && item.rd == 7 && item.rd_value == iterations*11);
                    end
                    if (item.pc == RAM_BASE + 20 && iterations < 18) begin
                        expected_pc = RAM_BASE + 8;
                    end
                    else begin
                        expected_pc += 4;
                    end
                    assert (item.pc_after == expected_pc);
                end
            end
        end
        $fatal(1, "Loop timed out after %0d iterations", iterations);
    endtask

    // Exercise each accumulator, a double use of a product, then the
    // high-product interlock followed by both unary and binary permutations.
    task automatic check_products;
        word_t registers[32];
        word_t expected_pc;
        logic primary_path;
        logic simple_path;

        expected_pc = RAM_BASE;
        primary_path = 0;
        simple_path = 0;
        image[0] = 32'hff300293; // addi x5,x0,-13
        image[1] = 32'h01100313; // addi x6,x0,17
        image[2] = 32'h026283b3; // mul x7,x5,x6
        image[3] = 32'h00528413; // addi x8,x5,5
        image[4] = 32'h008384b3; // add x9,x7,x8
        image[5] = 32'h00634533; // xor x10,x6,x6
        image[6] = 32'h028483b3; // mul x7,x9,x8
        image[7] = 32'h00148593; // addi x11,x9,1
        image[8] = 32'h00258613; // addi x12,x11,2
        image[9] = 32'h007606b3; // add x13,x12,x7
        image[10] = 32'h025683b3; // mul x7,x13,x5
        image[11] = 32'h00100713; // addi x14,x0,1
        image[12] = 32'h00738793; // addi x15,x7,7
        image[13] = 32'h00738833; // add x16,x7,x7
        image[14] = 32'h025313b3; // mulh x7,x6,x5
        image[15] = 32'h01f00893; // addi x17,x0,31
        image[16] = 32'h00788933; // add x18,x17,x7
        image[17] = 32'h0923f9b3; // packh x19,x7,x18
        image[18] = 32'h08f99a13; // zip x20,x19
        image[19] = 32'h08fa5a93; // unzip x21,x20
        image[20] = 32'h687adb13; // brev8 x22,x21
        image[21] = 32'h0969cbb3; // pack x23,x19,x22
        image[22] = 32'h00000073; // ecall
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            primary_path |= dut.x_valid && dut.accumulate_primary;
            simple_path |= dut.x_valid && dut.accumulate_simple;
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc);
                    if (item.rd_write) begin
                        registers[item.rd] = item.rd_value;
                    end
                    if (item.pc == RAM_BASE + 88) begin
                        assert (item.trap && item.cause == ENVIRONMENT_CALL);
                        assert (primary_path && simple_path);
                        assert (registers[9] == -229 && registers[13] == 1606);
                        assert (registers[15] == -20871 && registers[16] == -41756);
                        assert (registers[18] == 30 && registers[19] == 32'h1eff);
                        assert (registers[21] == 32'h1eff && registers[23] == 32'h78ff1eff);
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap);
                    expected_pc += 4;
                end
            end
        end
        $fatal(1, "Product forwarding timed out at %h", expected_pc);
    endtask

    // Try both lanes and double uses of the load. Each program has
    // a branch and a dependent ALU operation after a forwarded result.
    task automatic check_post_load(input logic sums);
        word_t expected_pc;
        word_t registers[32];
        logic primary_path;
        logic simple_path;

        expected_pc = RAM_BASE;
        primary_path = 0;
        simple_path = 0;
        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'hf8b00313; // addi x6,x0,-117
        image[2] = 32'h08028393; // addi x7,x5,128
        if (sums) begin
            image[3] = 32'h0003a403; // lw x8,0(x7)
            image[4] = 32'hfe840493; // addi x9,x8,-24
            image[5] = 32'h04648063; // beq x9,x6,+64
            image[6] = 32'h08028513; // addi x10,x5,128
            image[7] = 32'h00052583; // lw x11,0(x10)
            image[8] = 32'h20634633; // sh2add x12,x6,x6
            image[9] = 32'h00b606b3; // add x13,x12,x11
            image[10] = 32'h00d60733; // add x14,x12,x13
            image[11] = 32'h02b41463; // bne x8,x11,+40
            image[12] = 32'h08028513; // addi x10,x5,128
            image[13] = 32'h00050783; // lb x15,0(x10)
            image[14] = 32'h00678833; // add x16,x15,x6
            image[15] = 32'h00f408b3; // add x17,x8,x15
            image[16] = 32'h08028513; // addi x10,x5,128
            image[17] = 32'h00052903; // lw x18,0(x10)
            image[18] = 32'h012909b3; // add x19,x18,x18
            image[19] = 32'h00898a33; // add x20,x19,x8
        end
        else begin
            image[3] = 32'h0003c403; // lbu x8,0(x7)
            image[4] = 32'h60441493; // sext.b x9,x8
            image[5] = 32'h04649063; // bne x9,x6,+64
            image[6] = 32'h08028513; // addi x10,x5,128
            image[7] = 32'h00055583; // lhu x11,0(x10)
            image[8] = 32'h00500613; // addi x12,x0,5
            image[9] = 32'h07f5f693; // andi x13,x11,127
            image[10] = 32'h00d60733; // add x14,x12,x13
            image[11] = 32'h02649463; // bne x9,x6,+40
            image[12] = 32'h08028513; // addi x10,x5,128
            image[13] = 32'h00052783; // lw x15,0(x10)
            image[14] = 32'h60579813; // sext.h x16,x15
            image[15] = 32'h0807c8b3; // zext.h x17,x15
            image[16] = 32'h08028513; // addi x10,x5,128
            image[17] = 32'h00054903; // lbu x18,0(x10)
            image[18] = 32'h07f97993; // andi x19,x18,127
            image[19] = 32'h00898a33; // add x20,x19,x8
        end
        image[20] = 32'h0080006f; // jal x0,+8
        image[21] = 32'h00100073; // ebreak
        // Force one late result into each lane. The CSR separates
        // groups so the first consumer must use the primary lane.
        image[22] = 32'h08028513; // addi x10,x5,128
        image[23] = 32'h00052b83; // lw x23,0(x10)
        image[25] = 32'hb0002073; // csrr x0,mcycle
        image[26] = 32'h08028513; // addi x10,x5,128
        image[27] = 32'h00052b83; // lw x23,0(x10)
        if (sums) begin
            image[24] = 32'h001b8a93; // addi x21,x23,1
            image[28] = 32'h002b8b13; // addi x22,x23,2
        end
        else begin
            image[24] = 32'h604b9a93; // sext.b x21,x23
            image[28] = 32'h605b9b13; // sext.h x22,x23
        end
        image[29] = 32'h00000013; // addi x0,x0,0
        image[30] = 32'h00000073; // ecall
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            if (sums) begin
                primary_path |= dut.x_valid && dut.accumulate_primary;
                simple_path |= dut.x_valid && dut.accumulate_simple;
            end
            else begin
                primary_path |= dut.x_valid && dut.extend_previous_primary;
                simple_path |= dut.x_valid && dut.extend_previous_simple;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc);
                    if (item.rd_write) begin
                        registers[item.rd] = item.rd_value;
                    end
                    if (item.pc == RAM_BASE + 120) begin
                        assert (item.trap && item.cause == ENVIRONMENT_CALL);
                        assert (primary_path && simple_path);
                        if (sums) begin
                            assert (registers[8] == 32'h1234828b && registers[9] == 32'h12348273);
                            assert (registers[13] == 32'h12348042 && registers[14] == 32'h12347df9);
                            assert (registers[16] == -234 && registers[17] == 32'h12348216);
                            assert (registers[19] == 32'h24690516 && registers[20] == 32'h369d87a1);
                            assert (registers[21] == 32'h1234828c && registers[22] == 32'h1234828d);
                        end
                        else begin
                            assert (registers[8] == 139 && registers[9] == -117);
                            assert (registers[13] == 11 && registers[14] == 16);
                            assert (registers[16] == 32'hffff828b && registers[17] == 32'h828b);
                            assert (registers[19] == 11 && registers[20] == 150);
                            assert (registers[21] == -117 && registers[22] == 32'hffff828b);
                        end
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap);
                    expected_pc += item.pc == RAM_BASE + 80 ? 8 : 4;
                end
            end
        end
        $fatal(1, "Load forwarding timed out at %h", expected_pc);
    endtask

    // Both orders of the comparison use the raw and extended load.
    // The partner of the taken branch must leave x10 intact.
    task automatic check_delayed_operands;
        word_t expected_pc;
        word_t registers[32];
        logic [1:0] late_inputs;

        expected_pc = RAM_BASE;
        late_inputs = 0;
        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'hf8b00313; // addi x6,x0,-117
        image[2] = 32'h08028393; // addi x7,x5,128
        image[3] = 32'h00500513; // addi x10,x0,5
        image[4] = 32'h0003c403; // lbu x8,0(x7)
        image[5] = 32'h60441493; // sext.b x9,x8
        image[6] = 32'h0284dc63; // bge x9,x8,+56
        image[7] = 32'h00140593; // addi x11,x8,1
        image[8] = 32'h08028613; // addi x12,x5,128
        image[9] = 32'h00550513; // addi x10,x10,5
        image[10] = 32'h00065683; // lhu x13,0(x12)
        image[11] = 32'h60569713; // sext.h x14,x13
        image[12] = 32'h02e6c063; // blt x13,x14,+32
        image[13] = 32'h07f6f793; // andi x15,x13,127
        image[14] = 32'h08028813; // addi x16,x5,128
        image[15] = 32'h00550513; // addi x10,x10,5
        image[16] = 32'h00084883; // lbu x17,0(x16)
        image[17] = 32'h07f8f913; // andi x18,x17,127
        image[18] = 32'h01234663; // blt x6,x18,+12
        image[19] = 32'h00100513; // addi x10,x0,1
        image[20] = 32'h00100073; // ebreak
        image[21] = 32'h00250993; // addi x19,x10,2
        // Delimit the two cases so both loads use the base from X.
        image[22] = 32'hb0002073; // csrr x0,mcycle
        image[23] = 32'h0802ea13; // ori x20,x5,128
        image[24] = 32'h00000013; // addi x0,x0,0
        image[25] = 32'h000a4b03; // lbu x22,0(x20)
        image[26] = 32'h604b1b93; // sext.b x23,x22
        image[27] = 32'h037b4463; // blt x22,x23,+40
        image[28] = 32'h00000013; // addi x0,x0,0
        image[29] = 32'hb0002073; // csrr x0,mcycle
        image[30] = 32'h0802ea13; // ori x20,x5,128
        image[31] = 32'h00000013; // addi x0,x0,0
        image[32] = 32'h000a4b03; // lbu x22,0(x20)
        image[33] = 32'h604b1b93; // sext.b x23,x22
        image[34] = 32'h016bd663; // bge x23,x22,+12
        image[35] = 32'h00000013; // addi x0,x0,0
        image[36] = 32'h00000073; // ecall
        image[37] = 32'h00100073; // ebreak
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            if (dut.x_valid && dut.x.p.branch) begin
                late_inputs |= dut.delayed_aux;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc);
                    if (item.rd_write) begin
                        registers[item.rd] = item.rd_value;
                    end
                    if (item.pc == RAM_BASE + 144) begin
                        assert (item.trap && item.cause == ENVIRONMENT_CALL);
                        assert (&late_inputs && registers[22] == 139 && registers[23] == -117);
                        assert (registers[8] == 139 && registers[9] == -117);
                        assert (registers[11] == 140 && registers[15] == 11);
                        assert (registers[10] == 15 && registers[19] == 17);
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap);
                    expected_pc += item.pc == RAM_BASE + 72 ? 12 : 4;
                    assert (item.pc_after == expected_pc);
                end
            end
        end
        $fatal(1, "Branch forwarding timed out at %h", expected_pc);
    endtask

    // On the second visit replay must stop just before BNE. The
    // branch changes direction and skips the jump back to word 8.
    task automatic check_suffix;
        word_t expected_pc;
        int visits;
        logic replayed;

        expected_pc = RAM_BASE;
        visits = 0;
        replayed = 1'b0;
        image[0] = 32'h00000313; // addi x6,x0,0
        image[1] = 32'h00100393; // addi x7,x0,1
        image[2] = 32'h0780006f; // jal x0,+120
        image[3] = 32'h00100073; // ebreak
        image[8] = 32'h06000063; // beq x0,x0,+96
        image[9] = 32'h00100073; // ebreak
        image[32] = 32'h00130313; // addi x6,x6,1
        image[33] = 32'h00b30413; // addi x8,x6,11
        image[34] = 32'h00731c63; // bne x6,x7,+24
        image[35] = 32'hf95ff06f; // jal x0,-108
        image[36] = 32'h00100073; // ebreak
        image[40] = 32'h00740413; // addi x8,x8,7
        image[41] = 32'h00000073; // ecall
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (100) begin
            @(negedge clk);
            if (dut.recovering && dut.d.fetch.pc == RAM_BASE + 128) begin
                assert (dut.d.fetch.words == 2 && !dut.have_next);
                replayed = 1'b1;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;

                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc && item.trap == (item.pc == RAM_BASE + 164));
                    case (item.pc[7:2])
                        2, 8: begin
                            expected_pc = RAM_BASE + 128;
                        end

                        32: begin
                            visits++;
                            assert (item.rd_write && item.rd == 6 && item.rd_value == visits);
                            expected_pc += 4;
                        end

                        34: begin
                            expected_pc = visits == 2 ? RAM_BASE + 160 : expected_pc + 4;
                        end

                        35: begin
                            expected_pc = RAM_BASE + 32;
                        end

                        40: begin
                            assert (item.rd_write && item.rd == 8 && item.rd_value == 20);
                            expected_pc += 4;
                        end

                        41: begin
                            assert (item.cause == ENVIRONMENT_CALL && visits == 2 && replayed);
                            n_rst = 0;
                            return;
                        end

                        default: begin
                            expected_pc += 4;
                        end
                    endcase
                end
            end
        end
        $fatal(1, "Replayed branch timed out at %h", expected_pc);
    endtask

    // Branch twice to the same four words. The first branch can recover
    // the original window. The second follows a store and FENCE.I.
    task automatic check_windows;
        word_t expected_pc;
        int visits;
        int recoveries;

        patch_trial = 1'b1;
        expected_pc = RAM_BASE;
        visits = 0;
        recoveries = 0;
        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'h00000313; // addi x6,x0,0
        image[2] = 32'h00000393; // addi x7,x0,0
        image[3] = 32'h00100413; // addi x8,x0,1
        image[4] = 32'h00200493; // addi x9,x0,2
        image[5] = 32'h06c0006f; // jal x0,+108
        image[8] = 32'h06000063; // beq x0,x0,+96
        image[9] = 32'h00100073; // ebreak
        image[12] = 32'h00530537; // lui x10,0x530
        image[13] = 32'h31350513; // addi x10,x10,787
        image[14] = 32'h08a2a023; // sw x10,128(x5)
        image[15] = 32'h0000100f; // fence.i
        image[16] = 32'h04000063; // beq x0,x0,+64
        image[17] = 32'h00100073; // ebreak
        image[32] = 32'h00130313; // addi x6,x6,1
        image[33] = 32'h00138393; // addi x7,x7,1
        image[34] = 32'h00630593; // addi x11,x6,6
        image[35] = 32'hfff38613; // addi x12,x7,-1
        image[36] = 32'hf88388e3; // beq x7,x8,-112
        image[37] = 32'hf8938ee3; // beq x7,x9,-100
        image[38] = 32'h00000073; // ecall
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (120) begin
            @(negedge clk);
            if (dut.recovering && dut.d.fetch.pc == RAM_BASE + 128) begin
                assert (!patch_valid && dut.have_next);
                recoveries++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc && item.trap == (item.pc == RAM_BASE + 152));
                    case (item.pc[7:2])
                        5, 8, 16: begin
                            expected_pc = RAM_BASE + 128;
                        end

                        32: begin
                            visits++;
                            assert (item.rd_write && item.rd == 6);
                            assert (item.rd_value == (visits == 3 ? 7 : visits));
                            expected_pc += 4;
                        end

                        34: begin
                            assert (item.rd_write && item.rd == 11);
                            assert (item.rd_value == (visits == 3 ? 13 : visits + 6));
                            expected_pc += 4;
                        end

                        36: begin
                            expected_pc = visits == 1 ? RAM_BASE + 32 : expected_pc + 4;
                        end

                        37: begin
                            expected_pc = visits == 2 ? RAM_BASE + 48 : expected_pc + 4;
                        end

                        38: begin
                            assert (item.cause == ENVIRONMENT_CALL);
                            assert (visits == 3 && recoveries == 1 && patch_valid);
                            n_rst = 0;
                            patch_trial = 1'b0;
                            return;
                        end

                        default: begin
                            expected_pc += 4;
                        end
                    endcase
                end
            end
        end
        $fatal(1, "Branch recovery timed out at %h", expected_pc);
    endtask

    // Each mask follows a pair of dependent ALU operations. The
    // first and third masks use the second result, the middle mask
    // the first. The following group reads the separate destinations.
    task automatic check_masks;
        word_t expected[14];
        int index;
        int masked;

        image[0] = 32'hfff00293; // addi x5,x0,-1
        image[1] = 32'h05a00313; // addi x6,x0,90
        image[2] = 32'hb0002073; // csrr x0,mcycle
        image[3] = 32'h68029393; // binvi x7,x5,0
        image[4] = 32'h0073c413; // xori x8,x7,7
        image[5] = 32'h49f41493; // bclri x9,x8,31
        image[6] = 32'h29f31513; // bseti x10,x6,31
        image[7] = 32'h005505b3; // add x11,x10,x5
        image[8] = 32'h08054633; // zext.h x12,x10
        image[9] = 32'h00b606b3; // add x13,x12,x11
        image[10] = 32'h00a6c733; // xor x14,x13,x10
        image[11] = 32'h07f77793; // andi x15,x14,127
        image[12] = 32'h00378813; // addi x16,x15,3
        image[13] = 32'h00000073; // ecall
        expected = '{-1, 90, 0, -2, -7, 32'h7ffffff9, 32'h8000005a, 32'h80000059,
            90, 32'h800000b3, 233, 105, 108, 0};
        index = 0;
        masked = 0;
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            if (dut.x_valid && dut.advance && !dut.native_third) begin
                masked++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == RAM_BASE + 4 * index && item.order == 64'(index));
                    if (index == 13) begin
                        assert (item.trap && item.cause == ENVIRONMENT_CALL);
                        assert (masked == (WIDE ? 3 : 0));
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap && item.rd_write == (index != 2));
                    if (item.rd_write) begin
                        assert (item.rd == image[index][11:7] && item.rd_value == expected[index]);
                    end
                    index++;
                end
            end
        end
        $fatal(1, "Mask forwarding timed out at instruction %0d", index);
    endtask

    // Each CSR holds the following pair together. Exercise both source
    // orders, tied operands and a consumer overwriting the producer.
    // RORI feeds AND in the same group. ROR needs a separate group.
    task automatic check_logic;
        word_t registers[32];
        int paired;
        word_t expected_pc;

        image[0] = 32'h06300293; // addi x5,x0,99
        image[1] = 32'h00d00313; // addi x6,x0,13
        image[2] = 32'hb0002073; // csrr x0,mcycle
        image[3] = 32'h00329393; // slli x7,x5,3
        image[4] = 32'h4063f433; // andn x8,x7,x6
        image[5] = 32'hb0002073; // csrr x0,mcycle
        image[6] = 32'h406283b3; // sub x7,x5,x6
        image[7] = 32'h4072f4b3; // andn x9,x5,x7
        image[8] = 32'hb0002073; // csrr x0,mcycle
        image[9] = 32'h6062d3b3; // ror x7,x5,x6
        image[10] = 32'h4073c533; // xnor x10,x7,x7
        image[11] = 32'hb0002073; // csrr x0,mcycle
        image[12] = 32'h0062c3b3; // xor x7,x5,x6
        image[13] = 32'h4063e5b3; // orn x11,x7,x6
        image[14] = 32'hb0002073; // csrr x0,mcycle
        image[15] = 32'h006303b3; // add x7,x6,x6
        image[16] = 32'h40736633; // orn x12,x6,x7
        image[17] = 32'hb0002073; // csrr x0,mcycle
        image[18] = 32'h005303b3; // add x7,x6,x5
        image[19] = 32'hfff3c393; // xori x7,x7,-1
        image[20] = 32'hb0002073; // csrr x0,mcycle
        image[21] = 32'h6032d713; // rori x14,x5,3
        image[22] = 32'h006776b3; // and x13,x14,x6
        image[23] = 32'h00000073; // ecall
        expected_pc = RAM_BASE;
        paired = 0;
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            if (dut.x_valid && dut.advance && dut.apply_logic) begin
                paired++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc);
                    if (item.trap) begin
                        assert (item.cause == ENVIRONMENT_CALL && paired == 6);
                        assert (registers[8] == 784 && registers[9] == 33 && registers[10] == -1);
                        assert (registers[11] == -2 && registers[12] == -19 && registers[7] == -113);
                        assert (registers[13] == 12);
                        n_rst = 0;
                        return;
                    end
                    if (item.rd_write) begin
                        registers[item.rd] = item.rd_value;
                    end
                    expected_pc += 4;
                end
            end
        end
        $fatal(1, "Dependent logic timed out at %h", expected_pc);
    endtask

    // Exercise the bypass and the interlock with an immediate
    // consumer following a dependent byte load.
    task automatic check_response;
        word_t expected[6];
        int results;
        int forwarded;

        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'hfff00313; // addi x6,x0,-1
        for (int i = 0; i < 6; i++) begin
            image[2 + 4*i] = 32'hb0002073; // csrr x0,mcycle
            image[3 + 4*i] = 32'h08028513; // addi x10,x5,128
            image[4 + 4*i] = 32'h00050583; // lb x11,0(x10)
        end
        image[5] = 32'h00b34633; // xor x12,x6,x11
        image[9] = 32'h40b00633; // sub x12,x0,x11
        image[13] = 32'h0005a633; // slt x12,x11,x0
        image[17] = 32'h00b03633; // sltu x12,x0,x11
        image[21] = 32'h0065f633; // and x12,x11,x6
        image[25] = 32'h0205e613; // ori x12,x11,32
        image[26] = 32'h00000013; // addi x0,x0,0
        image[27] = 32'h00000073; // ecall
        expected = '{116, 117, 1, 1, -117, -85};
        results = 0;
        forwarded = 0;
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            if (dut.x_valid && dut.advance && (dut.accumulate_primary || dut.accumulate_simple)) begin
                forwarded++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    if (item.trap) begin
                        assert (item.cause == ENVIRONMENT_CALL && results == 6 && forwarded >= 2);
                        n_rst = 0;
                        return;
                    end
                    if (item.rd_write && item.rd == 12) begin
                        assert (results < 6 && item.rd_value == expected[results]);
                        results++;
                    end
                end
            end
        end
        $fatal(1, "Returning operand timed out after %0d results", results);
    endtask

    // The first two dependent loads stay in the base pointer's
    // beat. The next two cross a beat boundary in either direction.
    // The final halfword traps before issuing a retry.
    task automatic check_pointers;
        word_t values[7];
        int same_beat;
        int retries;
        int index;

        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'h0882a303; // lw x6,136(x5)
        image[2] = 32'hffc32383; // lw x7,-4(x6)
        image[3] = 32'h0003a303; // lw x6,0(x7)
        image[4] = 32'hff832383; // lw x7,-8(x6)
        image[5] = 32'h0043a403; // lw x8,4(x7)
        image[6] = 32'h0882a483; // lw x9,136(x5)
        image[7] = 32'hfef49503; // lh x10,-17(x9)
        image[8] = 32'h00100073; // ebreak
        values = '{RAM_BASE, RAM_BASE + 148, RAM_BASE + 136, RAM_BASE + 148,
            RAM_BASE + 124, 32'h1234828b, RAM_BASE + 148};
        same_beat = 0;
        retries = 0;
        index = 0;
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            if (dut.m_valid && dut.retry_probe && !dut.advance) begin
                retries++;
            end
            if (dut.x_valid && dut.forwarded_base && dut.advance && !dut.redirect && !dut.beat_changed) begin
                same_beat++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == RAM_BASE + 4 * index && item.order == 64'(index));
                    if (index == 7) begin
                        assert (same_beat >= 1 && retries >= 1);
                        assert (item.trap && item.cause == LOAD_MISALIGNED);
                        assert (!item.rd_write && !item.memory_completed);
                        n_rst = 0;
                        return;
                    end
                    assert (item.rd_write && item.rd_value == values[index]);
                    assert (!item.trap && item.pc_after == item.pc + 4);
                    index++;
                end
            end
        end
        $fatal(1, "Pointer chain timed out at instruction %0d", index);
    endtask

    // The fabric supplies a pointer on the high half and signed test
    // fields on the low half. The simultaneous RAM probes return zero.
    task automatic check_blocking;
        word_t values[11];
        int index;
        int reads;

        image[0] = 32'h400202b7; // lui x5,0x40020
        image[1] = 32'h0042a303; // lw x6,4(x5)
        image[2] = 32'h00032383; // lw x7,0(x6)
        image[3] = 32'h00128403; // lb x8,1(x5)
        image[4] = 32'h0ff47493; // andi x9,x8,255
        image[5] = 32'h0022d503; // lhu x10,2(x5)
        image[6] = 32'hfff50593; // addi x11,x10,-1
        image[7] = 32'h0002c603; // lbu x12,0(x5)
        image[8] = 32'h007606b3; // add x13,x12,x7
        image[9] = 32'h00229703; // lh x14,2(x5)
        image[10] = 32'h00b747b3; // xor x15,x14,x11
        image[11] = 32'h00100073; // ebreak
        values = '{32'h40020000, RAM_BASE + 128, 32'h1234828b, -127, 129, 32'hc35a,
            32'hc359, 247, 32'h12348382, 32'hffffc35a, 32'hffff0003};
        index = 0;
        reads = 0;
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (150) begin
            @(negedge clk);
            if (cache_bus.data_read && !cache_bus.data_wait) begin
                assert (cache_bus.data_address == 32'h40020000);
                reads++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == RAM_BASE + 4 * index && item.order == 64'(index));
                    if (index == 11) begin
                        assert (item.trap && item.cause == BREAKPOINT && reads == 5);
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap && item.rd_write && item.rd_value == values[index])
                    else begin
                        $fatal(1, "Read chain x%0d expected %h, got %h", index + 5, values[index], item.rd_value);
                    end
                    index++;
                end
            end
        end
        $fatal(1, "Blocking load check timed out at instruction %0d", index);
    endtask

    // The integer trial lets loads through after skipping MMIO, a RAM
    // write and a fault. With FS off, only the surviving FP access traps.
    task automatic check_branch_access(input logic floating);
        word_t fault_pc;
        word_t expected_cause;
        int skips;
        word_t expected_pc;
        logic [63:0] count;
        int annulled;
        logic [1:0] forwarded;

        forwarded = 0;
        count = 0;
        annulled = 0;
        expected_pc = RAM_BASE;
        image[0] = 32'h00000297; // auipc x5,0
        // Keep the first branch at the head of its own group.
        image[2] = 32'hb0002073; // csrr x0,mcycle
        if (floating) begin
            image[1] = 32'h00100313; // addi x6,x0,1
            image[3] = 32'h00031463; // bne x6,x0,+8
            image[4] = 32'h0802b087; // fld f1,128(x5)
            image[5] = 32'h00031463; // bne x6,x0,+8
            image[6] = 32'h0812b027; // fsd f1,128(x5)
            image[7] = 32'h00030463; // beq x6,x0,+8
            image[8] = 32'h0802a087; // flw f1,128(x5)
            image[9] = 32'h00100073; // ebreak
            skips = 2;
            fault_pc = RAM_BASE + 32;
            expected_cause = ILLEGAL_INSTRUCTION;
        end
        else begin
            image[1] = 32'h40020337; // lui x6,0x40020
            image[3] = 32'h00528463; // beq x5,x5,+8
            image[4] = 32'h00532023; // sw x5,0(x6)
            image[5] = 32'h00031463; // bne x6,x0,+8
            image[6] = 32'h00032383; // lw x7,0(x6)
            image[7] = 32'h0002c463; // blt x5,x0,+8
            image[8] = 32'h0802a023; // sw x0,128(x5)
            image[9] = 32'h00536463; // bltu x6,x5,+8
            image[10] = 32'h0812a383; // lw x7,129(x5)
            image[11] = 32'h0002d463; // bge x5,x0,+8
            image[12] = 32'h0802a383; // lw x7,128(x5)
            // Force the byte load to wait for an address, then have the
            // next leading branch consume its response in X.
            image[13] = 32'h000284b3; // add x9,x5,x0
            image[14] = 32'h08048403; // lb x8,128(x9)
            image[15] = 32'h00040463; // beq x8,x0,+8
            image[16] = 32'h0802a383; // lw x7,128(x5)
            image[17] = 32'h000284b3; // add x9,x5,x0
            image[18] = 32'h08048403; // lb x8,128(x9)
            image[19] = 32'h00045463; // bge x8,x0,+8
            image[20] = 32'h0802a383; // lw x7,128(x5)
            image[21] = 32'h00537463; // bgeu x6,x5,+8
            image[22] = 32'h0812a403; // lw x8,129(x5)
            image[23] = 32'h00100073; // ebreak
            skips = 4;
            fault_pc = RAM_BASE + 88;
            expected_cause = LOAD_MISALIGNED;
        end
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (110) begin
            @(negedge clk);
            assert (!cache_bus.data_write && !cache_bus.data_read);
            if (dut.x_valid && |dut.forward_compare) begin
                forwarded[dut.x.simple_instruction[14]] = 1;
            end
            if (dut.m_valid && dut.annul_memory) begin
                annulled++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc && item.order == count);
                    if (expected_pc == fault_pc) begin
                        assert (item.trap && item.cause == expected_cause);
                        assert (!item.memory_completed && !item.rd_write);
                        assert (annulled == skips);
                        assert (floating || &forwarded);
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap);
                    if (expected_pc == RAM_BASE + 48 || expected_pc == RAM_BASE + 64 ||
                            expected_pc == RAM_BASE + 80) begin
                        assert (item.rd_write && item.rd_value == 32'h1234828b);
                    end
                    expected_pc += count >= 3 && count < 3 + 64'(skips) ? 8 : 4;
                    assert (item.pc_after == expected_pc);
                    count++;
                end
            end
        end
        $fatal(1, "Branch access timed out at %h", expected_pc);
    endtask

    // Trial 0 faults FLW after a valid multiply. Trials 1 and 2
    // reject the multiply first with FS off or reserved frm. The
    // divide before MMIO must issue just once despite backpressure.
    task automatic check_float_load(input int trial);
        word_t expected_pc;
        word_t fault_pc;
        word_t expected_cause;
        logic [63:0] count;
        int accepts;
        int reads;
        bit paired;
        bit product;

        expected_pc = RAM_BASE;
        count = 0;
        accepts = 0;
        reads = 0;
        paired = 0;
        product = 0;
        fault_pc = RAM_BASE + (trial == 0 ? 64 : 60);
        expected_cause = trial == 0 ? LOAD_MISALIGNED : ILLEGAL_INSTRUCTION;
        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'h00002337; // lui x6,2
        image[2] = 32'h30032073; // csrs mstatus,x6
        image[3] = 32'h00100193; // addi x3,x0,1
        image[4] = 32'h40020237; // lui x4,0x40020
        image[5] = 32'hd001f053; // fcvt.s.w f0,x3
        image[6] = 32'h000070d3; // fadd.s f1,f0,f0
        image[7] = 32'h0882a007; // flw f0,136(x5)
        image[8] = 32'he00004d3; // fmv.x.w x9,f0
        image[9] = 32'h00205073; // csrwi frm,0
        image[10] = 32'h1810f1d3; // fdiv.s f3,f1,f1
        image[11] = 32'h00022207; // flw f4,0(x4)
        image[12] = 32'he00205d3; // fmv.x.w x11,f4
        image[13] = 32'hc001f553; // fcvt.w.s x10,f3
        image[14] = 32'h00205073; // csrwi frm,0
        image[15] = 32'h1011f2d3; // fmul.s f5,f3,f1
        image[16] = 32'h0892a307; // flw f6,137(x5)
        image[17] = 32'h00100073; // ebreak
        if (trial == 1) begin
            image[14] = 32'h30001073; // csrw mstatus,x0
        end
        if (trial == 2) begin
            image[14] = 32'h0022d073; // csrwi frm,5
        end
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (160) begin
            @(negedge clk);
            if (dut.m_valid && dut.m.g.s.fp && dut.m.g.simple_pc == RAM_BASE + 60) begin
                paired = 1;
            end
            if (dut.fp_accept && dut.m.g.s.fp) begin
                accepts++;
            end
            if (cache_bus.data_read && !cache_bus.data_wait) begin
                reads++;
            end
            if (dut.fp_writeback && dut.fp_rd == 5) begin
                assert (dut.fp_result == 64'hffffffff40000000); // boxed 2.0f
                product = 1;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc && item.order == count);
                    assert (item.instruction == image[expected_pc[7:2]]);
                    if (expected_pc == fault_pc) begin
                        assert (item.trap && item.cause == expected_cause);
                        assert (!item.memory_completed && !item.rd_write);
                        assert (paired && accepts == (trial == 0 ? 3 : 2) && reads == 1);
                        assert (product == (trial == 0));
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap);
                    if (expected_pc == RAM_BASE + 32) begin
                        assert (item.rd_write && item.rd_value == RAM_BASE + 148);
                    end
                    if (expected_pc == RAM_BASE + 48) begin
                        assert (item.rd_write && item.rd_value == 32'hc35a81f7);
                    end
                    if (expected_pc == RAM_BASE + 52) begin
                        assert (item.rd_write && item.rd_value == 1);
                    end
                    expected_pc += 4;
                    count++;
                end
            end
        end
        $fatal(1, "FP load trial %0d timed out at %h", trial, expected_pc);
    endtask

    // Trials 0 through 4 put the load first. Exercise a paired
    // RAM read, misalignment, reserved frm, blocking MMIO and FS off.
    task automatic check_load_first(input int trial);
        word_t fault_pc;
        word_t expected_pc;
        word_t expected_cause;
        word_t expected_data;
        logic [63:0] count;
        int accepts;
        int reads;
        bit paired;

        expected_pc = RAM_BASE;
        count = 0;
        accepts = 0;
        reads = 0;
        paired = 0;
        fault_pc = RAM_BASE + 44;
        expected_cause = BREAKPOINT;
        expected_data = RAM_BASE + 148;
        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'h00002337; // lui x6,2
        image[2] = 32'h30032073; // csrs mstatus,x6
        image[3] = 32'h00100193; // addi x3,x0,1
        image[4] = 32'h40020237; // lui x4,0x40020
        image[5] = 32'hd001f0d3; // fcvt.s.w f1,x3
        image[6] = 32'h00205073; // csrwi frm,0
        image[7] = 32'h0882a407; // flw f8,136(x5)
        image[8] = 32'h0010f153; // fadd.s f2,f1,f1
        image[9] = 32'he00404d3; // fmv.x.w x9,f8
        image[10] = 32'hc0017553; // fcvt.w.s x10,f2
        image[11] = 32'h00100073; // ebreak
        case (trial)
            1: begin
                image[7] = 32'h0892a407; // flw f8,137(x5)
                fault_pc = RAM_BASE + 28;
                expected_cause = LOAD_MISALIGNED;
            end

            2: begin
                image[6] = 32'h0022d073; // csrwi frm,5
                fault_pc = RAM_BASE + 32;
                expected_cause = ILLEGAL_INSTRUCTION;
            end

            3: begin
                image[7] = 32'h00022407; // flw f8,0(x4)
                expected_data = 32'hc35a81f7;
            end

            4: begin
                image[6] = 32'h30001073; // csrw mstatus,x0
                fault_pc = RAM_BASE + 28;
                expected_cause = ILLEGAL_INSTRUCTION;
            end

            default: begin
                assert (trial == 0);
            end
        endcase
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (140) begin
            @(negedge clk);
            if (dut.m_valid && dut.later_calculation && dut.m.g.pc == RAM_BASE + 28) begin
                paired = 1;
            end
            if (dut.fp_accept && dut.m.g.p.fp_write && dut.fd == 2) begin
                accepts++;
            end
            if (cache_bus.data_read && !cache_bus.data_wait) begin
                reads++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc && item.order == count);
                    assert (item.instruction == image[expected_pc[7:2]]);
                    if (expected_pc == fault_pc) begin
                        assert (item.trap && item.cause == expected_cause);
                        assert (!item.memory_completed && !item.rd_write);
                        assert (paired && accepts == int'(expected_cause == BREAKPOINT));
                        assert (reads == int'(trial == 3));
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap);
                    if (expected_pc == RAM_BASE + 28) begin
                        assert (item.memory_completed);
                    end
                    if (expected_pc == RAM_BASE + 36) begin
                        assert (item.rd_write && item.rd_value == expected_data);
                    end
                    if (expected_pc == RAM_BASE + 40) begin
                        assert (item.rd_write && item.rd_value == 2);
                    end
                    expected_pc += 4;
                    count++;
                end
            end
        end
        $fatal(1, "Load-first trial %0d timed out at %h", trial, expected_pc);
    endtask

    // Exercise both trailing positions with a conditional branch or
    // a direct jump. A fault on the preceding load kills the last transfer.
    task automatic check_trailing(input logic direct_jump);
        word_t expected;
        logic [63:0] count;
        logic [1:0] observed;

        expected = RAM_BASE;
        count = 0;
        observed = '0;
        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'h00100313; // addi x6,x0,1
        if (direct_jump) begin
            image[2] = 32'h0080006f; // jal x0,+8
        end
        else begin
            image[2] = 32'h00536463; // bltu x6,x5,+8
        end
        image[3] = 32'h00100073; // ebreak
        image[4] = 32'h0802a383; // lw x7,128(x5)
        if (direct_jump) begin
            image[5] = 32'h00c0006f; // jal x0,+12
        end
        else begin
            image[5] = 32'h00031663; // bne x6,x0,+12
        end
        image[6] = 32'h0802a023; // sw x0,128(x5)
        image[7] = 32'h00100073; // ebreak
        image[8] = 32'hfff38493; // addi x9,x7,-1
        image[9] = 32'h0812a403; // lw x8,129(x5)
        if (direct_jump) begin
            image[10] = 32'hfe9ff06f; // jal x0,-24
        end
        else begin
            image[10] = 32'hfe0004e3; // beq x0,x0,-24
        end
        image[11] = 32'h00100073; // ebreak
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (90) begin
            @(negedge clk);
            assert (!cache_bus.data_write);
            if (dut.train) begin
                if (WIDE || dut.auxiliary_branch) begin
                    assert (dut.trailing_branch);
                    assert ((dut.m.g.s.jump || dut.m.g.t.jump) == direct_jump);
                end
                observed |= {dut.m.g.t.branch, dut.m.g.s.branch};
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected && item.order == count);
                    if (item.pc == RAM_BASE + 36) begin
                        assert (item.trap && item.cause == LOAD_MISALIGNED && observed == {WIDE, 1'b1});
                        assert (!report.retired[2].valid);
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap);
                    if (item.pc == RAM_BASE + 32) begin
                        assert (item.rd_value == 32'h1234828a);
                    end
                    case (expected[7:2])
                        2: begin
                            expected = RAM_BASE + 16;
                        end

                        5: begin
                            expected = RAM_BASE + 32;
                        end

                        default: begin
                            expected += 4;
                        end
                    endcase
                    assert (item.pc_after == expected);
                    count++;
                end
            end
        end
        $fatal(1, "Trailing branch check timed out at %h", expected);
    endtask

    // The indexed base comes from the first ALU, then the second.
    // A faulting load preserves both older writes in program order.
    task automatic check_preceding;
        word_t values[8];
        int index;
        logic [1:0] orders;

        image[0] = 32'h00000297; // auipc x5,0
        image[1] = 32'h00700313; // addi x6,x0,7
        image[2] = 32'h0802a383; // lw x7,128(x5)
        image[3] = 32'h00138413; // addi x8,x7,1
        image[4] = 32'h08028493; // addi x9,x5,128
        image[5] = 32'h0004a503; // lw x10,0(x9)
        image[6] = 32'h00730593; // addi x11,x6,7
        image[7] = 32'hff930613; // addi x12,x6,-7
        image[8] = 32'h0014a683; // lw x13,1(x9)
        image[9] = 32'h00100073; // ebreak
        values = '{RAM_BASE, 7, 32'h1234828b, 32'h1234828c,
            RAM_BASE + 128, 32'h1234828b, 14, 0};
        orders = 0;
        index = 0;
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            if (dut.m_valid && dut.m.g.third_early) begin
                orders[dut.m.g.third_first] = 1;
            end
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == RAM_BASE + 4 * index && item.order == 64'(index));
                    if (index == 8) begin
                        assert (item.trap && item.cause == LOAD_MISALIGNED);
                        assert (!item.rd_write && !item.memory_completed);
                        assert (orders == {2{WIDE}} && (lane == 2) == WIDE);
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap && item.rd_write && item.rd == image[index][11:7]);
                    assert (item.rd_value == values[index] && item.pc_after == item.pc + 4);
                    index++;
                end
            end
        end
        $fatal(1, "Preceding writes timed out at instruction %0d", index);
    endtask

    // An isolated CSR leaves two saved words. Check that a three-wide
    // hart issues both with the first word from the next fetch.
    // An older write must also survive a fault
    // that suppresses the third destination.
    task automatic check_triples;
        word_t values[16];
        int issued;
        int index;

        values = '{0, 1, 2, 3, 5, 2, 11, 7, 14, 4, 10, 11, 11, 4, 0, 0};
        issued = 0;
        index = 0;
        image[0] = 32'hb0201073; // csrw minstret,x0
        image[1] = 32'h00100093; // addi x1,x0,1
        image[2] = 32'h00200113; // addi x2,x0,2
        image[3] = 32'h00300193; // addi x3,x0,3
        image[4] = 32'h00218233; // add x4,x3,x2
        image[5] = 32'h0011c2b3; // xor x5,x3,x1
        image[6] = 32'h00620313; // addi x6,x4,6
        image[7] = 32'h005203b3; // add x7,x4,x5
        image[8] = 32'h00330433; // add x8,x6,x3
        image[9] = 32'h003084b3; // add x9,x1,x3
        image[10] = 32'h00a00513; // addi x10,x0,10
        image[11] = 32'h00b00593; // addi x11,x0,11
        image[12] = 32'hb0202673; // csrr x12,minstret
        image[13] = 32'h00118193; // addi x3,x3,1
        image[14] = 32'h00101103; // lh x2,1(x0)
        image[15] = 32'h00900213; // addi x4,x0,9
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.order == 64'(index) && item.pc == RAM_BASE + 4 * index);
                    if (index == 3) begin
                        assert ((lane == 2) == WIDE);
                    end
                    if (index == 14) begin
                        assert (item.trap && item.cause == LOAD_MISALIGNED);
                        assert ((issued > 0) == WIDE && !report.retired[2].valid);
                        n_rst = 0;
                        return;
                    end
                    assert (!item.trap && item.pc_after == item.pc + 4);
                    if (index != 0) begin
                        assert (item.rd_write && item.rd == image[index][11:7]);
                        assert (item.rd_value == values[index]);
                    end
                    if (lane == 2) begin
                        issued++;
                    end
                    index++;
                end
            end
        end
        $fatal(1, "Three-lane check timed out at instruction %0d", index);
    endtask

    // Both branches name a halfword address. Only the taken one traps.
    // The handler observes all three intervening retirements, including
    // the producer of the taken branch's second operand.
    task automatic check_trap_state;
        word_t expected_pc;

        image[0] = 32'h00000097; // auipc x1,0
        image[1] = 32'h04008093; // addi x1,x1,64
        image[2] = 32'h30509073; // csrw mtvec,x1
        image[3] = 32'hb0201073; // csrw minstret,zero
        image[4] = 32'hfff00293; // addi x5,zero,-1
        image[5] = 32'h00028163; // beq x5,zero,+2
        image[6] = 32'hfff00313; // addi x6,zero,-1
        image[7] = 32'h00628163; // beq x5,x6,+2
        image[8] = 32'h00100f93; // addi x31,zero,1 (annulled)
        image[16] = 32'hb02023f3; // csrr x7,minstret
        image[17] = 32'h34102473; // csrr x8,mepc
        image[18] = 32'h343024f3; // csrr x9,mtval
        image[19] = 32'h34202573; // csrr x10,mcause
        image[20] = 32'hb02025f3; // csrr x11,minstret
        image[21] = 32'h3401d673; // csrrwi x12,mscratch,3
        image[22] = 32'h340026f3; // csrr x13,mscratch
        image[23] = 32'h00100073; // ebreak

        expected_pc = RAM_BASE;
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (80) begin
            @(negedge clk);
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t item;
                item = report.retired[lane];
                if (item.valid) begin
                    assert (item.pc == expected_pc);
                    assert (item.trap == (item.pc[7:2] inside {7, 23}));
                    case (item.pc[7:2])
                        7: begin
                            assert (item.cause == INSTRUCTION_MISALIGNED);
                        end

                        16, 22: begin
                            assert (item.rd_write && item.rd_value == 3);
                        end

                        17: begin
                            assert (item.rd_write && item.rd_value == RAM_BASE + 28);
                        end

                        18: begin
                            assert (item.rd_write && item.rd_value == RAM_BASE + 30);
                        end

                        19: begin
                            assert (item.rd_write && item.rd_value == INSTRUCTION_MISALIGNED);
                        end

                        20: begin
                            assert (item.rd_write && item.rd_value == 7);
                        end

                        23: begin
                            assert (item.cause == BREAKPOINT);
                            n_rst = 0;
                            return;
                        end

                        default: begin
                            // The handler reads back the setup instructions' effects.
                        end
                    endcase
                    expected_pc = item.trap ? RAM_BASE + 64 : expected_pc + 4;
                end
            end
        end
        $fatal(1, "Trap-state check timed out at %h", expected_pc);
    endtask

    task automatic check_class(input word_t bits);
        import core_uarch_pkg::*;
        decode_t op;
        pairing_t flags;
        logic add;
        logic shifted;
        logic bitwise_op;

        op = decode(bits);
        flags = dut.classify(bits);
        add = op.simple && op.op == OP_ADD;
        shifted = op.op inside {OP_SH1ADD, OP_SH2ADD, OP_SH3ADD};
        bitwise_op = op.op inside {OP_XOR, OP_OR, OP_AND};
        if (!op.solo) begin
            assert (flags.simple == (op.simple && auxiliary_alu(op.op, op.use_imm)))
            else begin
                $fatal(1, "Auxiliary eligibility disagrees with decode for %h", bits);
            end
            assert (flags.tail_eligible == (op.simple && tail_alu(op.op, op.use_imm)))
            else begin
                $fatal(1, "Third lane eligibility disagrees with decode for %h", bits);
            end
            assert (flags.plain_add == add && flags.sum == (add || shifted) &&
                flags.extension == dut.extension(op) && flags.mask == dut.mask_op(op) &&
                flags.bitwise_op == bitwise_op && flags.post_logic == dut.combines(op))
            else begin
                $fatal(1, "Forwarding class disagrees with decode for %h", bits);
            end
            if (op.load || op.store) begin
                assert (flags.base_only == (op.imm == 0))
                else begin
                    $fatal(1, "Zero offset detection disagrees with decode for %h", bits);
                end
            end
        end
    endtask

    initial begin
        // Vary every I immediate and funct3, including shifts and the
        // register encodings that share the top twelve bits. Stores
        // use a separate low immediate field.
        for (int i = 0; i < 32768; i++) begin
            logic [24:0] fields;
            fields = {i[14:3], 5'd1, i[2:0], i[7:3]};
            check_class({fields, ITYPE});
            check_class({fields, RTYPE});
            check_class({fields, LUI});
            check_class({fields, AUIPC});
            check_class({fields, LOAD});
            check_class({fields, 7'h07}); // LOAD-FP
            fields[4:0] = ~i[7:3];
            check_class({fields, STYPE});
            check_class({fields, 7'h27}); // STORE-FP
        end
        check_reset();
        check_last_word();
        check_loop();
        check_products();
        check_post_load(1'b0);
        check_post_load(1'b1);
        check_delayed_operands();
        check_branch_access(1'b0);
        check_branch_access(1'b1);
        for (int trial = 0; trial < 3; trial++) begin
            check_float_load(trial);
        end
        for (int trial = 0; trial < 5; trial++) begin
            check_load_first(trial);
        end
        check_pointers();
        check_blocking();
        check_response();
        check_logic();
        check_masks();
        check_triples();
        check_trailing(1'b0);
        check_trailing(1'b1);
        check_preceding();
        check_trap_state();
        check_suffix();
        check_windows();
        image[0] = 32'h00000097; // auipc x1,0
        image[1] = 32'h06008113; // addi x2,x1,96
        image[2] = 32'h30511073; // csrw mtvec,x2
        image[3] = 32'h02a00193; // addi x3,zero,42
        image[4] = 32'h0830a023; // sw x3,128(x1)
        image[5] = 32'h0800a203; // lw x4,128(x1)
        image[6] = 32'h00320463; // beq x4,x3,+8
        image[7] = 32'h00100f93; // addi x31,zero,1 (annulled)
        image[8] = 32'h00f00313; // addi x6,zero,15
        image[9] = 32'hffd30313; // addi x6,x6,-3
        image[10] = 32'h05500393; // addi x7,zero,85
        image[11] = 32'h0020a403; // lw x8,2(x1) (misaligned)
        image[12] = 32'h027304b3; // mul x9,x6,x7
        image[13] = 32'h02000513; // addi x10,zero,32
        image[14] = 32'h201545b3; // sh2add x11,x10,x1
        image[15] = 32'h0005a603; // lw x12,0(x11)
        image[16] = 32'h08c0a223; // sw x12,132(x1)
        image[17] = 32'h0ff0000f; // fence iorw,iorw
        image[18] = 32'h0840a683; // lw x13,132(x1)
        image[19] = 32'h00369463; // bne x13,x3,+8
        image[20] = 32'h0800a703; // lw x14,128(x1)
        image[21] = 32'h0850c783; // lbu x15,133(x1)
        image[22] = 32'h40f708b3; // sub x17,x14,x15
        image[23] = 32'h0140006f; // jal zero,+20

        // The handler skips one faulting instruction at a time.
        image[24] = 32'h34102873; // csrr x16,mepc
        image[25] = 32'h00480813; // addi x16,x16,4
        image[26] = 32'h34181073; // csrw mepc,x16
        image[27] = 32'h30200073; // mret

        image[28] = 32'hfdf48913; // addi x18,x9,-33
        image[29] = 32'h00790933; // add x18,x18,x7
        image[30] = 32'h212349b3; // sh2add x19,x6,x18
        image[31] = 32'hffc98993; // addi x19,x19,-4
        image[32] = 32'h0079cb33; // xor x22,x19,x7
        image[33] = 32'h01630bb3; // add x23,x6,x22

        // Each add needs the previous sum and f1, even when FLD reaches
        // the memory stage before the divide completes.
        image[34] = 32'h00002937; // lui x18,2
        image[35] = 32'h30092073; // csrs mstatus,x18
        image[36] = 32'h00100993; // addi x19,zero,1
        image[37] = 32'hd2098053; // fcvt.d.w f0,x19
        image[38] = 32'h020070d3; // fadd.d f1,f0,f0
        image[39] = 32'h1a00f153; // fdiv.d f2,f1,f0
        image[40] = 32'h02117153; // fadd.d f2,f2,f1
        image[41] = 32'h021171d3; // fadd.d f3,f2,f1
        image[42] = 32'h0211f253; // fadd.d f4,f3,f1
        image[43] = 32'h021272d3; // fadd.d f5,f4,f1
        image[44] = 32'h0800b087; // fld f1,128(x1)
        image[45] = 32'hc202fa53; // fcvt.w.d x20,f5
        image[46] = 32'h00102af3; // csrr x21,fflags
        image[47] = 32'h00300b13; // addi x22,zero,3
        image[48] = 32'hfe109b13; // illegal SLLI x22,x1,1 with funct7=127
        image[49] = 32'h005b0b13; // addi x22,x22,5
        image[50] = 32'h00d00b93; // addi x23,zero,13
        image[51] = 32'h0960f023; // illegal store x22,128(x1) with funct3=7
        image[52] = 32'hf7c00c13; // addi x24,zero,-132
        image[53] = 32'h0ffc7c13; // andi x24,x24,255
        image[54] = 32'h004c0c93; // addi x25,x24,4
        image[55] = 32'h604c9d13; // sext.b x26,x25
        image[56] = 32'h09a0a023; // sw x26,128(x1)
        image[57] = 32'h00000013; // addi zero,zero,0
        image[58] = 32'h0800cd83; // lbu x27,128(x1)
        image[59] = 32'h604d9e13; // sext.b x28,x27
        image[60] = 32'h01cd8eb3; // add x29,x27,x28
        image[61] = 32'h0800af03; // lw x30,128(x1)
        image[62] = 32'h080f4f33; // zext.h x30,x30
        image[63] = 32'h00000073; // ecall
        main_trial = 1;
        repeat (3) @(negedge clk);
        n_rst = 1;
    end

    initial begin
        logic [63:0] order;
        word_t registers[32];
        word_t expected_pc;
        word_t resume_pc;
        order = 0;
        expected_pc = RAM_BASE;
        wait (main_trial);
        repeat (300) begin
            @(negedge clk);
            for (int lane = 0; lane < 3; lane++) begin
                retirement_t event_data;
                event_data = report.retired[lane];
                if (event_data.valid) begin
                    assert (event_data.order == order && event_data.pc === expected_pc &&
                        event_data.instruction === image[expected_pc[7:2]])
                    else begin
                        $fatal(1, "order %0d PC expected %h, got %h", order, expected_pc, event_data.pc);
                    end
                    order++;
                    if (event_data.rd_write) begin
                        assert (!event_data.trap && event_data.rd != 31 && event_data.rd != 8);
                        registers[event_data.rd] = event_data.rd_value;
                    end
                    case (expected_pc[7:2])
                        6: begin
                            expected_pc = RAM_BASE + 32;
                        end

                        11: begin
                            assert (event_data.trap && event_data.cause == LOAD_MISALIGNED);
                            resume_pc = expected_pc + 4;
                            expected_pc = RAM_BASE + 96;
                        end

                        23: begin
                            expected_pc = RAM_BASE + 112;
                        end

                        27: begin
                            assert (registers[16] == resume_pc);
                            expected_pc = resume_pc;
                        end

                        33: begin
                            assert (!event_data.trap);
                            assert (registers[18] == 1072 && registers[19] == 1116);
                            assert (registers[22] == 1033 && registers[23] == 1045);
                            expected_pc += 4;
                        end

                        48, 51: begin
                            assert (event_data.trap && event_data.cause == ILLEGAL_INSTRUCTION);
                            resume_pc = expected_pc + 4;
                            expected_pc = RAM_BASE + 96;
                        end

                        63: begin
                            assert (registers[24] == 124 && registers[25] == 128);
                            assert (registers[26] == 32'hffffff80 && registers[27] == 128);
                            assert (registers[28] == 32'hffffff80 && registers[29] == 0);
                            assert (registers[30] == 65408);
                            assert (registers[22] == 8 && registers[23] == 13);
                            assert (registers[20] == 10 && registers[21] == 0);
                            assert (event_data.trap && event_data.cause == ENVIRONMENT_CALL);
                            assert (registers[14] == 42 && registers[15] == 0 && registers[17] == 42);
                            assert (registers[6] == 12 && registers[7] == 85 && registers[9] == 1020);
                            assert (registers[4] == 42 && registers[12] == 42 && registers[13] == 42);
                            assert (writes == 3 && data === {32'd42, 32'hffffff80});
                            $display("PASS forge");
                            $finish;
                        end

                        default: begin
                            assert (!event_data.trap);
                            expected_pc += 4;
                        end
                    endcase
                    assert (event_data.pc_after === expected_pc || event_data.cause == ENVIRONMENT_CALL);
                end
            end
        end
        $fatal(1, "Stopped before ECALL at %h", expected_pc);
    end
endmodule
