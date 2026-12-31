`timescale 1ns/1ps

// Pipelined multiplier with a new operation in most cycles, against 64-bit
// products: corner pairs and seeded random operands for all four operations.
// Checks the two-edge latency and that result is zero without an operation.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_multiplier_tb.sv
module tandem_multiplier_tb;
    localparam logic [31:0] CORNERS [8] = '{
        32'h0, 32'h1, 32'hffffffff, 32'h80000000, 32'h7fffffff, 32'h0001ffff, 32'h00020000, 32'hfffe0000
    };
    logic clk = 1'b0;
    logic valid = 1'b0;
    logic [1:0] operation = '0;
    logic [31:0] a = '0;
    logic [31:0] b = '0;
    logic [31:0] result;
    logic [31:0] expected [2] = '{default: '0};
    int checked = 0;
    always #5 clk = !clk;
    tandem_multiplier DUT (
        .clk(clk), .valid(valid), .operation(operation), .a(a), .b(b), .result(result)
    );

    function automatic logic [31:0] model(input logic [1:0] op, input logic [31:0] x, input logic [31:0] y);
        logic signed [65:0] product;
        logic signed [32:0] wide_x;
        logic signed [32:0] wide_y;
        wide_x = {op inside {2'd1, 2'd2} && x[31], x};
        wide_y = {op == 2'd1 && y[31], y};
        product = wide_x * wide_y;
        return op == 2'd0 ? product[31:0] : product[63:32];
    endfunction

    // Drives one cycle and checks the operation from two cycles before.
    task automatic cycle(input logic present, input logic [1:0] op, input logic [31:0] x, input logic [31:0] y);
        @(negedge clk);
        if (result !== expected[1]) begin
            $fatal(1, "result %h, expected %h", result, expected[1]);
        end
        checked++;
        expected[1] = expected[0];
        expected[0] = present ? model(op, x, y) : '0;
        valid = present;
        operation = op;
        a = x;
        b = y;
    endtask

    initial begin
        repeat (3) begin
            @(negedge clk);
        end
        for (int op = 0; op < 4; op++) begin
            for (int i = 0; i < 64; i++) begin
                cycle(1'b1, 2'(op), CORNERS[i / 8], CORNERS[i % 8]);
            end
        end
        for (int i = 0; i < 20000; i++) begin
            cycle($urandom % 4 != 0, 2'($urandom), $urandom, $urandom >> ($urandom % 32));
        end
        cycle(1'b0, '0, '0, '0);
        cycle(1'b0, '0, '0, '0);
        $display("PASS tandem_multiplier_tb: %0d cycles", checked);
        $finish;
    end
endmodule
