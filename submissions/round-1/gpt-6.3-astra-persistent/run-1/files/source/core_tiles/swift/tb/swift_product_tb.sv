`timescale 1ns/1ps

// Drive all four MUL signedness choices with independent stalls.
// A wide reference checks low results and the three high products
// on their delivery edges, including a high half draining into a stall.
// Run: make sim configs/swift.toml BENCH=swift_product_tb.sv
module swift_product_tb;
    logic clk = 0;
    logic advance;
    logic [31:0] a;
    logic [31:0] b;
    logic [1:0] operation;
    logic [31:0] low;
    logic [31:0] high;
    logic [63:0] expected;
    logic valid = 0;
    logic expect_high = 0;

    always #5 clk = !clk;

    swift_product dut (.*);

    task automatic trial(input logic [31:0] left, input logic [31:0] right,
        input logic [1:0] fn, input logic issue);
        logic signed [63:0] first;
        logic signed [63:0] second;
        a = left;
        b = right;
        operation = fn;
        advance = issue;
        // MULH and MULHSU interpret the left operand as signed.
        first = fn inside {1, 2} ? 64'($signed(left)) : 64'(left);
        second = fn == 1 ? 64'($signed(right)) : 64'(right);
        @(negedge clk);
        if (expect_high && high !== expected[63:32]) begin
            $fatal(1, "High word %h expected %h", high, expected[63:32]);
        end
        if (issue) begin
            expected = first * second;
            valid = 1;
            expect_high = fn != 0; // MUL only defines the low word.
        end
        if (valid && low !== expected[31:0]) begin
            $fatal(1, "Low word %h expected %h", low, expected[31:0]);
        end
    endtask

    initial begin
        for (int fn = 0; fn < 4; fn++) begin
            trial('1, '1, fn[1:0], 1);
            trial(32'h8000_0000, '1, fn[1:0], 1);
            trial(32'h0001_ffff, 32'hffff_0001, fn[1:0], 1);
            trial(0, 0, fn[1:0], 0);
        end
        repeat (20000) begin
            trial($urandom(), $urandom(), 2'($urandom()), $urandom_range(3) != 0);
        end
        trial(0, 0, 0, 0);
        $display("PASS swift_product_tb");
        $finish;
    end
endmodule
