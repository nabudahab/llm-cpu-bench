`timescale 1ns/1ps

// Exercise the radix-four divider with consecutive signed and unsigned
// requests and a reset mid-division. Check results, progress, overflow
// and the architectural quotient and remainder on division by zero.
// Run: make sim configs/swift.toml BENCH=swift_divide_tb.sv
module swift_divide_tb;
    logic clk = 0;
    logic n_rst = 0;
    logic request;
    logic [31:0] a;
    logic [31:0] b;
    logic [1:0] operation;
    logic ready;
    logic [31:0] result;
    int edges = 0;
    int operations = 0;

    always #5 clk = !clk;

    swift_divide dut (.*);

    task automatic divide(input logic [31:0] dividend, input logic [31:0] divisor, input logic [1:0] fn);
        logic [31:0] expected;
        logic signed [63:0] left;
        logic signed [63:0] right;
        int cycles;
        a = dividend;
        b = divisor;
        operation = fn;
        request = 1;
        // Widen before division so INT_MIN / -1 fits the reference.
        left = fn[0] ? 64'(a) : 64'($signed(a));
        right = fn[0] ? 64'(b) : 64'($signed(b));
        if (b == 0) begin
            expected = fn[1] ? a : '1;
        end
        else begin
            expected = fn[1] ? 32'(left % right) : 32'(left / right);
        end
        cycles = 0;
        // One capture and at most sixteen radix-four steps.
        while (!ready && cycles < 17) begin
            @(negedge clk);
            cycles++;
        end
        edges += cycles;
        operations++;
        if (!ready || result !== expected) begin
            $fatal(1, "DIV fn %0d %h by %h gives %h ready %b expected %h", fn, a, b, result, ready, expected);
        end
        @(negedge clk);
        request = 0;
        if (ready) begin
            $fatal(1, "Repeated division response");
        end
    endtask

    initial begin
        @(negedge clk);
        n_rst = 1;
        a = '1;
        b = 3;
        operation = 1;
        request = 1;
        repeat (4) @(negedge clk);
        n_rst = 0;
        request = 0;
        #1;
        if (ready) begin
            $fatal(1, "Reset left a valid quotient");
        end
        @(negedge clk);
        n_rst = 1;
        // Reuse may change the requested sign or result. Changing
        // signedness requires fresh magnitudes even for the same bits.
        divide(-131071, -17, 0);
        divide(-131071, -17, 2);
        divide(-131071, -17, 3);
        divide(-131071, -17, 1);
        divide(32'h8000_0000, 1, 0);
        for (int fn = 0; fn < 4; fn++) begin
            divide(32'h8000_0000, '1, fn[1:0]);
            divide(32'h8000_0000, 0, fn[1:0]);
            divide('1, 32'h8000_0000, fn[1:0]);
            divide(0, 0, fn[1:0]);
            // Immediately below and at each width boundary.
            for (int bits = 4; bits <= 20; bits += 8) begin
                divide((3 << bits) - 1, 3, fn[1:0]);
                divide(3 << bits, 3, fn[1:0]);
                divide(-(3 << bits), -3, fn[1:0]);
            end
            repeat (3000) begin
                divide($urandom(), $urandom() >> $urandom_range(31), fn[1:0]);
            end
        end
        $display("PASS swift_divide_tb, %0d requests, %0d capture and divide edges", operations, edges);
        $finish;
    end
endmodule
