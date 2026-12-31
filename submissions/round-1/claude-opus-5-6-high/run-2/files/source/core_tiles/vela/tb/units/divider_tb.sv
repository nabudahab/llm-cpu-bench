`timescale 1ns/1ps

// divider on a 100 MHz clock. Stimulus: all pairs of corner operands with all four
// operations, then random operands of random length, with take delayed at random.
// While the unit is occupied its operand inputs change and start pulses. The native
// division operators give the reference. Checks: result, including division by zero
// and overflow; done one edge after finishing; done high and result stable until take;
// done low after take, cancel and reset; and a latency bound that follows the length of
// the dividend.
// Run: make sim source/core_tiles/vela/core.toml BENCH=divider_tb
module divider_tb;
    localparam logic [1:0] DIV = 2'd0;
    localparam logic [1:0] DIVU = 2'd1;
    localparam logic [1:0] REM = 2'd2;

    localparam int CORNER_COUNT = 14;
    localparam logic [31:0] CORNERS [CORNER_COUNT] = '{
        32'h00000000, 32'h00000001, 32'hffffffff, 32'h80000000, 32'h7fffffff, 32'h80000001, 32'h00000002,
        32'h00000003, 32'hfffffffd, 32'h0000ffff, 32'h00010000, 32'h40000000, 32'hc0000000, 32'hdeadbeef
    };

    logic clk = 1'b0;
    logic rst = 1'b1;
    logic start = 1'b0;
    logic [1:0] funct3 = '0;
    logic [31:0] a = '0;
    logic [31:0] b = '0;
    logic cancel = 1'b0;
    logic take = 1'b0;
    logic finishing;
    logic done;
    logic [31:0] result;
    int ignored_starts = 0;

    divider DUT (
        .clk(clk), .rst(rst), .start(start), .funct3(funct3), .a(a), .b(b), .cancel(cancel), .take(take),
        .finishing(finishing), .done(done), .result(result)
    );
    always #5 clk = !clk;

    function automatic logic [31:0] reference_result(
        input logic [1:0] operation,
        input logic [31:0] x,
        input logic [31:0] y
    );
        longint signed wide_x; // 64 bits hold the quotient of the smallest integer and -1
        longint signed wide_y;
        if (y == '0) begin
            return operation[1] ? x : 32'hffffffff;
        end
        wide_x = operation[0] ? longint'({32'b0, x}) : longint'(signed'(x));
        wide_y = operation[0] ? longint'({32'b0, y}) : longint'(signed'(y));
        return 32'(operation[1] ? wide_x % wide_y : wide_x / wide_y);
    endfunction

    // Largest number of edges from the one that takes start to done: one for each pair of
    // quotient bits, and four for the signs, the alignment, the result and start itself.
    function automatic int latency_bound(input logic [1:0] operation, input logic [31:0] x, input logic [31:0] y);
        logic [31:0] magnitude;
        int length;
        magnitude = (!operation[0] && x[31]) ? -x : x;
        length = 0;
        while (length < 32 && (magnitude >> length) != '0) begin
            length++;
        end
        return y == '0 ? 20 : 4 + (length < 2 ? 1 : (length + 1) / 2);
    endfunction

    // The inputs carry another operation, whose start the occupied unit ignores.
    task automatic disturb();
        start = $urandom_range(1) != 0;
        funct3 = 2'($urandom);
        a = $urandom;
        b = $urandom;
        ignored_starts += 32'(start);
    endtask

    task automatic launch(input logic [1:0] operation, input logic [31:0] x, input logic [31:0] y);
        @(negedge clk);
        assert (!done)
            else begin
                $fatal(1, "done in an idle unit");
            end
        start = 1'b1;
        funct3 = operation;
        a = x;
        b = y;
    endtask

    task automatic divide(
        input logic [1:0] operation,
        input logic [31:0] x,
        input logic [31:0] y,
        input int delay
    );
        logic [31:0] expected;
        int edges;
        logic announced;
        expected = reference_result(operation, x, y);
        launch(operation, x, y);
        edges = 0;
        do begin
            announced = finishing;
            @(negedge clk);
            disturb();
            edges++;
            assert (edges <= latency_bound(operation, x, y))
                else begin
                    $fatal(1, "funct3 %0d a %h b %h: no result after %0d edges", operation, x, y, edges);
                end
        end
        while (!done && !announced);
        assert (done && announced && !finishing)
            else begin
                $fatal(1, "funct3 %0d a %h b %h: finishing %b came before done %b", operation, x, y, announced, done);
            end
        for (int cycle = 0; cycle <= delay; cycle++) begin
            assert (done && result === expected)
                else begin
                    $fatal(1, "funct3 %0d a %h b %h: done %b result %h, expected %h", operation, x, y, done,
                        result, expected);
                end
            if (cycle < delay) begin
                @(negedge clk);
                disturb();
            end
        end
        take = 1'b1;
        start = 1'b0;
        @(posedge clk);
        #1;
        take = 1'b0;
        assert (!done)
            else begin
                $fatal(1, "done after take");
            end
    endtask

    // Ends an operation after some edges with cancel or reset. The unit then stays idle.
    task automatic abandon(input int edges, input bit by_reset);
        launch(2'($urandom), $urandom, $urandom);
        repeat (edges) begin
            @(negedge clk);
            start = 1'b0;
        end
        cancel = !by_reset;
        rst = by_reset;
        @(negedge clk);
        cancel = 1'b0;
        rst = 1'b0;
        start = 1'b0;
        repeat (25) begin
            assert (!done)
                else begin
                    $fatal(1, "done after an operation ended by %s at edge %0d", by_reset ? "reset" : "cancel", edges);
                end
            @(negedge clk);
        end
    endtask

    initial begin
        logic [1:0] operation;
        logic [31:0] x;
        logic [31:0] y;
        repeat (2) begin
            @(negedge clk);
        end
        rst = 1'b0;
        divide(DIV, 32'h80000000, 32'hffffffff, 3);
        divide(REM, 32'h80000000, 32'hffffffff, 3);
        divide(DIVU, 32'h80000000, 32'hffffffff, 3);
        for (int i = 0; i < CORNER_COUNT; i++) begin
            for (int j = 0; j < CORNER_COUNT; j++) begin
                for (int k = 0; k < 4; k++) begin
                    divide(2'(k), CORNERS[i], CORNERS[j], $urandom_range(2));
                end
            end
        end
        for (int edges = 0; edges < 24; edges++) begin
            for (int by_reset = 0; by_reset < 2; by_reset++) begin
                abandon(edges, 1'(by_reset));
                divide(2'($urandom), $urandom, $urandom, 0);
            end
        end
        repeat (60000) begin
            operation = 2'($urandom);
            x = $urandom >> $urandom_range(31);
            y = $urandom >> $urandom_range(31);
            if ($urandom_range(1) != 0) begin
                x = -x;
            end
            if ($urandom_range(1) != 0) begin
                y = -y;
            end
            divide(operation, x, y, $urandom_range(3) == 0 ? $urandom_range(4) : 0);
        end
        assert (ignored_starts > 1000)
            else begin
                $fatal(1, "only %0d starts met an occupied unit", ignored_starts);
            end
        $display("PASS: divider_tb");
        $finish;
    end
endmodule
