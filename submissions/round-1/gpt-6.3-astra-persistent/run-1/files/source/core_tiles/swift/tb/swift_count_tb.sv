`timescale 1ns/1ps

// Check every leading and trailing position and vary the population
// inside those bounds. Compare the three counts to a bitwise scan.
// Run: make sim configs/swift.toml BENCH=swift_count_tb.sv
module swift_count_tb;
    logic [31:0] data;
    logic trailing;
    logic population;
    logic [5:0] count;

    swift_count dut (.*);

    task automatic check(input logic [31:0] word);
        logic [5:0] left;
        logic [5:0] right;
        data = word;
        left = 32;
        right = 32;
        for (int bit_index = 0; bit_index < 32; bit_index++) begin
            if (word[bit_index]) begin
                left = 6'(31 - bit_index);
            end
            if (word[31-bit_index]) begin
                right = 6'(31 - bit_index);
            end
        end
        for (int mode = 0; mode < 4; mode++) begin
            logic [5:0] expected;
            trailing = mode[0];
            population = mode[1];
            expected = population ? 6'($countones(word)) : (trailing ? right : left);
            #1;
            if (count !== expected) begin
                $fatal(1, "Word %h mode %0d count %0d expected %0d", data, mode, count, expected);
            end
        end
    endtask

    initial begin
        check('0);
        check('1);
        for (int low = 0; low < 32; low++) begin
            for (int high = low; high < 32; high++) begin
                logic [31:0] mask;
                mask = (32'hffff_ffff << low) & (32'hffff_ffff >> (31 - high));
                check(mask);
                repeat (8) begin
                    check(($urandom() & mask) | (1 << low) | (1 << high));
                end
            end
        end
        $display("PASS swift_count_tb");
        $finish;
    end
endmodule
