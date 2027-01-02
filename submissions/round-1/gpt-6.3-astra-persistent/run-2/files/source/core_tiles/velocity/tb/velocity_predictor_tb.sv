`include "core_uarch_pkg.vh"

// Feed identical requests to the bimodal and tagged predictors. Check
// target placement, return links, a held response, alias rejection and
// replacement by a non-transfer. Hold the PC between requests.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_predictor_tb
module velocity_predictor_tb;
    import core_uarch_pkg::*;
    localparam value_t BASE = 32'h8000_0080;
    // Keep the row index and flip the lowest target-table tag bit.
    localparam value_t ALIAS = BASE ^ (32'd1 << (BTB_INDEX_W + 3));

    logic clk = 0;
    logic n_rst = 0;
    value_t pc = 0;
    logic advance = 0;
    logic discard = 0;
    logic repair = 0;
    logic direction_taken = 0;
    value_t next_pc = 0;
    history_t history[2];
    logic [1:0] predict;
    logic extend_group = 0;
    logic [1:0] beyond;
    logic [1:0] position;
    value_t target[2];
    logic update = 0;
    training_t train = '0;
    logic resolve = 0;
    training_t resolved = '0;

    // Trial zero uses the PC table alone. Trial one enables history.
    for (genvar i = 0; i < 2; i++) begin : trials
        velocity_predictor #(.USE_HISTORY(i != 0)) dut (
            .history(history[i]), .predict(predict[i]), .beyond(beyond[i]),
            .position(position[i]), .target(target[i]), .*
        );
    end
    always #5 clk = !clk;

    task automatic probe(input value_t address, input logic extend_pair);
        advance = 1;
        next_pc = address;
        @(negedge clk);
        pc = address;
        advance = 0;
        extend_group = extend_pair;
        #1;
        assert (history[0] == history[1]);
    endtask

    task automatic teach(input value_t address, input value_t dest, input logic transfer,
        input logic call = 0, input logic ret = 0);
        // Allow the predictor to record the lookup before resolution.
        @(negedge clk);
        resolved = '0;
        resolved.pc = address;
        resolved.target = dest;
        resolved.transfer = transfer;
        resolved.call = call;
        resolved.ret = ret;
        resolved.taken = transfer;
        resolved.history = history[0];
        resolve = 1;
        @(negedge clk);
        resolve = 0;
        update = 1;
        train = resolved;
        @(negedge clk);
        update = 0;
    endtask

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        // One target per word offset, two per pair.
        repeat (2 << BTB_INDEX_W) begin
            @(negedge clk);
        end
        probe(BASE + 8, 0);
        assert (predict == 0);
        teach(BASE + 8, BASE + 64, 1);
        probe(BASE, 0);
        assert (predict == 0);
        extend_group = 1;
        next_pc = ALIAS;
        repeat (3) begin
            @(negedge clk);
            assert (&predict && &beyond && position == 0);
            assert (target[0] == BASE + 64 && target[1] == BASE + 64);
        end

        // The first pair has priority even when the transfer is its
        // second word. A request starting at that word has its own row.
        teach(BASE + 4, BASE + 32, 1);
        probe(BASE, 1);
        assert (&predict && beyond == 0 && &position);
        assert (target[0] == BASE + 32 && target[1] == BASE + 32);
        probe(BASE + 4, 0);
        assert (predict == 0);
        probe(ALIAS, 1);
        assert (predict == 0);
        probe(BASE, 0);
        assert (&predict);
        teach(BASE + 4, 0, 0);
        probe(BASE, 0);
        assert (predict == 0);
        // Probe from the second word of an odd pair. A prediction
        // for the following even pair uses that pair's normal PC tag.
        probe(BASE + 28, 1);
        assert (predict == 0);
        teach(BASE + 36, BASE + 96, 1);
        probe(BASE + 28, 1);
        assert (&predict && &beyond && &position);
        assert (target[0] == BASE + 96 && target[1] == BASE + 96);
        probe(BASE + 32, 0);
        assert (&predict && beyond == 0 && &position);
        // Train a return with an empty stack. A missed call must
        // supply its link when the return is encountered again.
        probe(BASE + 80, 0);
        teach(BASE + 80, BASE + 8, 1, 0, 1);
        probe(BASE + 48, 0);
        assert (predict == 0);
        teach(BASE + 48, BASE + 80, 1, 1);
        probe(BASE + 80, 0);
        assert (&predict && target[0] == BASE + 52 && target[1] == BASE + 52);
        // A hit on the call pushes the same link. After one pop the
        // next return must fall back to its trained target.
        probe(BASE + 48, 0);
        assert (&predict && target[0] == BASE + 80 && target[1] == BASE + 80);
        probe(BASE + 80, 0);
        assert (&predict && target[0] == BASE + 52 && target[1] == BASE + 52);
        probe(BASE + 80, 0);
        assert (&predict && target[0] == BASE + 8 && target[1] == BASE + 8);
        $display("PASS velocity_predictor_tb");
        $finish;
    end
endmodule
