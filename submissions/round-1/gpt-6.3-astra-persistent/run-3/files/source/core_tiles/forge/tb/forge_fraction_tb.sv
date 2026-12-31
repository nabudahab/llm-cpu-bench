`timescale 1ns/1ps

// Start normalized divisions and square roots at both precisions. Bracket
// the exact result with adjacent candidates using integer products. Check
// three-bit digit schedule and sticky bit, including perfect squares.
// Run: make sim configs/forge.toml BENCH=forge_fraction_tb
module forge_fraction_tb;
    logic clk = 0;
    logic n_rst = 0;
    logic start;
    logic square_root;
    logic odd;
    logic single_precision;
    logic [52:0] a;
    logic [52:0] b;
    logic done;
    logic [55:0] result;
    logic sticky;
    forge_fraction dut (.*);
    always #5 clk = !clk;

    task automatic check();
        logic [113:0] candidate;
        logic [113:0] following;
        logic [113:0] lower;
        logic [113:0] upper;
        logic [113:0] exact;
        start = 1;
        @(negedge clk);
        start = 0;
        // Nine and nineteen three-bit digits cover both formats,
        // including the discarded low bit of the 57-bit result.
        repeat (single_precision ? 9 : 19) begin
            assert (!done);
            @(negedge clk);
        end

        // The operands have 52 fraction bits and the result has 55.
        // Single precision generates 29 fewer low bits than double.
        candidate = 114'(result);
        following = candidate + (single_precision ? 114'd1 << 29 : 114'd1);
        if (square_root) begin
            lower = candidate * candidate;
            upper = following * following;
            exact = 114'(a) << (odd ? 59 : 58);
        end
        else begin
            lower = candidate * b;
            upper = following * b;
            exact = 114'(a) << 55;
        end
        assert (done && lower <= exact && exact < upper && sticky == (lower != exact))
        else begin
            $fatal(1, "sqrt=%b odd=%b single=%b a=%h b=%h result=%h sticky=%b",
                square_root, odd, single_precision, a, b, result, sticky);
        end
    endtask

    initial begin
        start = 0;
        @(negedge clk);
        n_rst = 1;
        // Cross operation, exponent parity and precision.
        for (int i = 0; i < 8; i++) begin
            {square_root, odd, single_precision} = i[2:0];
            a = 53'd1 << 52; // 1.0
            b = a;
            check();
            b = single_precision ? {24'hffffff, 29'b0} : '1;
            check();
            a = b;
            check();
            b = 53'd1 << 52;
            check();
            for (int j = 0; j < 4096; j++) begin
                a = {1'b1, 20'($urandom), $urandom};
                b = {1'b1, 20'($urandom), $urandom};
                if (single_precision) begin
                    a[28:0] = '0;
                    b[28:0] = '0;
                end
                check();
            end
        end
        $display("PASS forge_fraction");
        $finish;
    end
endmodule
