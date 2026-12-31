`timescale 1ns/1ps
`include "bitmanip.sv"

// Standalone RV32 bitmanip with one-hot operations and corner words. Check
// EX results, all 32 bit indices, leading and trailing zero lengths, population
// counts and MEM result retention across a disabled capture.
// Run: make sim source/core_tiles/base/core.toml BENCH=bitmanip_tb
module bitmanip_tb;
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic clk = 1'b0;
    logic load_enable;
    bitop_t op;
    word_t a;
    word_t b;
    word_t result;
    word_t count_result;
    bitmanip DUT(.clk(clk), .load_enable(load_enable), .op(op),
        .operand_a(a), .operand_b(b), .result(result), .count_result(count_result));

    task automatic check(input bitop_index_t operation, input word_t expected_value);
        op = bitop_t'(1) << operation;
        #1;
        if (operation inside {BM_CLZ, BM_CTZ, BM_CPOP}) begin
            load_enable = 1'b1;
            clk = 1'b1;
            #1;
            clk = 1'b0;
            assert (count_result === expected_value)
            else begin
                $fatal(1, "bitmanip.sv op[%0d](%h) expected %h, got %h",
                    operation, a, expected_value, count_result);
            end

            load_enable = 1'b0;
            op = bitop_t'(1) << (operation == BM_CPOP ? BM_CLZ : BM_CPOP);
            #1;
            clk = 1'b1;
            #1;
            clk = 1'b0;
            assert (count_result === expected_value)
            else begin
                $fatal(1, "bitmanip.sv held op[%0d](%h) expected %h, got %h",
                    operation, a, expected_value, count_result);
            end
        end
        else begin
            assert (result === expected_value)
            else begin
                $fatal(1, "bitmanip.sv op[%0d](%h,%h) expected %h, got %h",
                    operation, a, b, expected_value, result);
            end
        end
    endtask

    initial begin
        // Mix signed boundaries, full and empty bytes and distinct byte lanes.
        a = 32'h810080fa;
        b = 32'h12345678;
        check(BM_SH1ADD, a * 2 + b);
        check(BM_SH2ADD, a * 4 + b);
        check(BM_SH3ADD, a * 8 + b);
        check(BM_ANDN, ~(~a | b));
        check(BM_ORN, ~(~a & b));
        check(BM_XNOR, a ^ ~b);
        check(BM_MIN, a);
        check(BM_MINU, b);
        check(BM_MAX, b);
        check(BM_MAXU, a);
        check(BM_SEXTB, 32'hfffffffa);
        check(BM_SEXTH, 32'hffff80fa);
        check(BM_ZEXTH, 32'h000080fa);
        check(BM_ORCB, 32'hff00ffff);
        check(BM_REV8, 32'hfa800081);
        check(BM_CZERO_EQZ, a);
        check(BM_CZERO_NEZ, '0);
        b = '0;
        check(BM_CZERO_EQZ, '0);
        check(BM_CZERO_NEZ, a);

        for (int i = 0; i < 32; i++) begin
            // Bits above bit 4 must leave rotations and single-bit operations alone.
            b = 32'hffffffe0 | i;
            check(BM_ROL, (a << i) | (a >> (32-i)));
            check(BM_ROR, (a >> i) | (a << (32-i)));
            check(BM_BCLR, a & ~(32'd1 << i));
            check(BM_BEXT, word_t'(a[i]));
            check(BM_BINV, a ^ (32'd1 << i));
            check(BM_BSET, a | (32'd1 << i));
        end

        for (int i = 0; i <= 32; i++) begin
            a = 32'hffffffff << i;
            check(BM_CTZ, i);
            check(BM_CPOP, 32-i);
            a = 32'hffffffff >> i;
            check(BM_CLZ, i);
            check(BM_CPOP, 32-i);
        end
        $display("PASS bitmanip_tb");
        $finish;
    end
endmodule
