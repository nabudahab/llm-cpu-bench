`timescale 1ns/1ps

// Integer divider against the results that the ISA defines: corner pairs and
// seeded random operands for all four operations, with a random delay before
// each result is taken. A result must hold until taken and arrive within
// LIMIT cycles.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_divider_tb.sv
module tandem_divider_tb;
    localparam int LIMIT = 24; // 16 steps of two bits and the fixed states
    localparam logic [31:0] CORNERS [8] = '{
        32'h0, 32'h1, 32'hffffffff, 32'h2, 32'h7, 32'hfffffff9, 32'h80000000, 32'h7fffffff
    };
    logic clk = 1'b0;
    logic n_rst = 1'b0;
    logic start = 1'b0;
    logic ready;
    logic [1:0] operation = '0;
    logic [4:0] rd = '0;
    logic [31:0] a = '0;
    logic [31:0] b = '0;
    logic done;
    logic taken = 1'b0;
    logic [4:0] done_rd;
    logic [31:0] result;
    int checked = 0;
    always #5 clk = !clk;
    tandem_divider DUT (
        .clk(clk), .n_rst(n_rst), .start(start), .ready(ready), .operation(operation), .rd(rd), .a(a), .b(b),
        .done(done), .taken(taken), .done_rd(done_rd), .result(result)
    );

    function automatic logic [31:0] model(input logic [1:0] op, input logic [31:0] x, input logic [31:0] y);
        if (y == '0) begin
            return op[1] ? x : '1;
        end
        if (!op[0] && x == 32'h80000000 && y == '1) begin
            return op[1] ? '0 : x;
        end
        case (op)
            2'd0: begin
                return $signed(x) / $signed(y);
            end

            2'd1: begin
                return x / y;
            end

            2'd2: begin
                return $signed(x) % $signed(y);
            end

            default: begin
                return x % y;
            end
        endcase
    endfunction

    task automatic divide(input logic [1:0] op, input logic [31:0] x, input logic [31:0] y);
        int waited;
        logic [31:0] expected;
        expected = model(op, x, y);
        @(negedge clk);
        if (!ready) begin
            $fatal(1, "not ready between divisions");
        end
        start = 1'b1;
        operation = op;
        a = x;
        b = y;
        rd = 5'(checked);
        @(negedge clk);
        start = 1'b0;
        a = 'x;
        b = 'x;
        waited = 0;
        while (!done) begin
            @(negedge clk);
            waited++;
            if (waited > LIMIT) begin
                $fatal(1, "operation %0d of %h and %h does not finish", op, x, y);
            end
        end
        for (int hold = 32'($urandom % 3); hold >= 0; hold--) begin
            if (!done || result !== expected || done_rd != 5'(checked)) begin
                $fatal(1, "operation %0d of %h and %h: %h, expected %h", op, x, y, result, expected);
            end
            taken = hold == 0;
            @(negedge clk);
        end
        taken = 1'b0;
        checked++;
    endtask

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1'b1;
        for (int op = 0; op < 4; op++) begin
            for (int i = 0; i < 64; i++) begin
                divide(2'(op), CORNERS[i / 8], CORNERS[i % 8]);
            end
        end
        for (int i = 0; i < 4000; i++) begin
            divide(2'($urandom), $urandom >> ($urandom % 32), $urandom >> ($urandom % 32));
        end
        $display("PASS tandem_divider_tb: %0d divisions", checked);
        $finish;
    end
endmodule
