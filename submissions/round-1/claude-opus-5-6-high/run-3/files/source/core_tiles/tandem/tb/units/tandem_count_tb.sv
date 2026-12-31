`timescale 1ns/1ps

// Combinational count unit against a bit-by-bit model: every one-hot value,
// every run of low ones, zero, and seeded random words, for clz, ctz and cpop.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_count_tb.sv
module tandem_count_tb;
    logic [1:0] operation;
    logic [31:0] a;
    logic [5:0] result;
    int checked = 0;
    tandem_count DUT (.operation(operation), .a(a), .result(result));

    function automatic logic [5:0] model(input logic [1:0] op, input logic [31:0] value);
        int leading;
        int trailing;
        int ones;
        leading = 32;
        trailing = 32;
        ones = 0;
        for (int i = 0; i < 32; i++) begin
            if (value[i]) begin
                leading = 31 - i;
                ones++;
            end
            if (value[31-i]) begin
                trailing = 31 - i;
            end
        end
        return op == 2'd0 ? 6'(leading) : op == 2'd1 ? 6'(trailing) : 6'(ones);
    endfunction

    task automatic check(input logic [31:0] value);
        for (int op = 0; op < 3; op++) begin
            operation = 2'(op);
            a = value;
            #1;
            if (result !== model(operation, a)) begin
                $fatal(1, "operation %0d of %h: %0d, expected %0d", op, a, result, model(operation, a));
            end
            checked++;
        end
    endtask

    initial begin
        check('0);
        for (int i = 0; i < 32; i++) begin
            check(32'd1 << i);
            check(32'hffffffff >> i);
        end
        for (int i = 0; i < 2000; i++) begin
            check($urandom >> ($urandom % 32));
        end
        $display("PASS tandem_count_tb: %0d results", checked);
        $finish;
    end
endmodule
