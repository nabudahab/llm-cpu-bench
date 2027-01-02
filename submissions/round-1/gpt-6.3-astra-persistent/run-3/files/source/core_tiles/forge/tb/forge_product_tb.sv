`timescale 1ns/1ps

// Feed one pair per clock. Check the pipelined product with a full-width
// multiply, sweeping every pair of one-hot positions, carries and random data.
// Check the fused total with every shift and both addend signs.
// Run: make sim configs/forge.toml BENCH=forge_product_tb
module forge_product_tb;
    logic clk = 0;
    logic [52:0] a;
    logic [52:0] b;
    logic [52:0] c;
    logic [5:0] shift;
    logic subtract;
    logic [105:0] product;
    logic [117:0] total;
    logic [117:0] aligned;
    logic [117:0] expected_total[4];
    logic [105:0] expected[4];
    forge_product dut (.*);
    always #5 clk = !clk;

    initial begin
        for (int i = 0; i < 4096; i++) begin
            if (i < 53*53) begin
                a = 53'd1 << (i / 53);
                b = 53'd1 << (i % 53);
            end
            else if (i == 53*53) begin
                a = '1;
                b = '1;
            end
            else begin
                a = 53'({$urandom, $urandom});
                b = 53'({$urandom, $urandom});
            end
            c = 53'({$urandom, $urandom});
            shift = i[5:0];
            subtract = i[6];
            if (i == 53*53) begin
                c = '1;
                shift = '1;
            end
            expected[i%4] = 106'(a) * b;
            aligned = 118'(c) << shift;
            expected_total[i%4] = 118'(expected[i%4]) + (subtract ? -aligned : aligned);
            @(negedge clk);
            if (i >= 1) begin
                assert (total === expected_total[(i-1)%4])
                else begin
                    $fatal(1, "sum %0d expected %h, got %h", i-1, expected_total[(i-1)%4], total);
                end
            end
            if (i >= 2) begin
                assert (product === expected[(i-2)%4])
                else begin
                    $fatal(1, "pair %0d expected %h, got %h", i-2, expected[(i-2)%4], product);
                end
            end
        end
        $display("PASS forge_product");
        $finish;
    end
endmodule
