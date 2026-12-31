`timescale 1ns/1ps

// leading_zeros at six widths, among them 32 and 41, which the core uses, and widths
// that are not a power of four. Stimulus: zero, all ones, every single bit alone and
// with random bits under it, and random values. Checks count against a scan from the
// top bit.
// Run: make sim source/core_tiles/vela/core.toml BENCH=leading_zeros_tb
module leading_zeros_tb;
    logic [5:0] done;

    leading_zeros_trial #(.WIDTH(2)) trial_0 (.done(done[0]));
    leading_zeros_trial #(.WIDTH(5)) trial_1 (.done(done[1]));
    leading_zeros_trial #(.WIDTH(16)) trial_2 (.done(done[2]));
    leading_zeros_trial #(.WIDTH(32)) trial_3 (.done(done[3]));
    leading_zeros_trial #(.WIDTH(41)) trial_4 (.done(done[4]));
    leading_zeros_trial #(.WIDTH(64)) trial_5 (.done(done[5]));

    initial begin
        wait (done == '1);
        $display("PASS: leading_zeros_tb");
        $finish;
    end
endmodule

// One width; done rises after every check.
module leading_zeros_trial #(
    parameter int WIDTH = 32
) (
    output logic done
);
    logic [WIDTH-1:0] value;
    logic [$clog2(WIDTH+1)-1:0] count;

    leading_zeros #(.WIDTH(WIDTH)) DUT (.value(value), .count(count));

    task automatic check(input logic [WIDTH-1:0] stimulus);
        int expected;
        value = stimulus;
        #1;
        expected = 0;
        while (expected < WIDTH && !stimulus[WIDTH-1-expected]) begin
            expected++;
        end
        assert (int'(count) === expected)
            else begin
                $fatal(1, "WIDTH=%0d value %h: count %0d, expected %0d", WIDTH, stimulus, count, expected);
            end
    endtask

    initial begin
        logic [WIDTH-1:0] below;
        done = 1'b0;
        check('0);
        check('1);
        for (int bit_index = 0; bit_index < WIDTH; bit_index++) begin
            check(WIDTH'(1) << bit_index);
            repeat (50) begin
                below = WIDTH'({$urandom, $urandom}) & ((WIDTH'(1) << bit_index) - WIDTH'(1));
                check((WIDTH'(1) << bit_index) | below);
            end
        end
        repeat (1000) begin
            check(WIDTH'({$urandom, $urandom}));
        end
        done = 1'b1;
    end
endmodule
