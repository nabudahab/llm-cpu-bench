`timescale 1ns/1ps
`include "bitmanip.sv"

// Check the standalone Zba and Zbb execution unit with edge operands and
// single-bit operands at every position. Rotates exercise all encoded shifts.
// Run: make sim source/core_tiles/base/core.toml BENCH=bitmanip_tb
module bitmanip_tb;
    import core_uarch_pkg::*;
    import riscv_pkg::*;

    bitmanip_op_t op;
    word_t rs1;
    word_t rs2;
    word_t result;
    int unsigned checks = 0;

    bitmanip dut (.op(op), .rs1(rs1), .rs2(rs2), .result(result));

    task automatic check(input bitmanip_op_t operation, input word_t left,
                         input word_t right, input word_t expected);
        op = operation;
        rs1 = left;
        rs2 = right;
        #1;
        assert (result === expected)
        else begin
            $fatal(1, "bitmanip.sv %s: rs1=%h rs2=%h result=%h expected=%h",
                operation.name(), left, right, result, expected);
        end
        checks++;
    endtask

    initial begin
        check(BITMANIP_NONE, '1, '1, '0);
        check(SH1ADD, 32'h80000001, '1, 32'd1);
        check(SH2ADD, 32'h40000003, '1, 32'd11);
        check(SH3ADD, 32'h20000005, '1, 32'd39);

        check(ANDN, 32'd12, 32'd10, 32'd4);
        check(ORN, 32'd12, 32'd10, 32'hfffffffd);
        check(XNOR, 32'd12, 32'd10, 32'hfffffff9);
        check(MIN, '1, 32'd1, '1);
        check(MINU, '1, 32'd1, 32'd1);
        check(MAX, 32'd1, '1, 32'd1);
        check(MAXU, 32'd1, '1, '1);

        check(SEXT_B, 32'h123480fe, '0, 32'hfffffffe);
        check(SEXT_H, 32'h123480fe, '0, 32'hffff80fe);
        check(ZEXT_H, 32'h123480fe, '0, 32'h000080fe);
        check(SEXT_B, 32'hffff007f, '0, 32'h0000007f);
        check(SEXT_H, 32'hffff7fff, '0, 32'h00007fff);
        check(ORC_B, 32'h007f8000, '0, 32'h00ffff00);
        check(REV8, 32'h123480fe, '0, 32'hfe803412);

        check(CLZ, '0, '0, 32'd32);
        check(CTZ, '0, '0, 32'd32);
        check(CPOP, '0, '0, '0);
        check(CPOP, '1, '0, 32'd32);
        check(CPOP, 32'h5555aaaa, '0, 32'd16);
        for (int position = 0; position < 32; position++) begin
            word_t one_bit;
            word_t shift_with_high_bit;

            one_bit = 32'd1 << position;
            shift_with_high_bit = word_t'(position + 32);
            check(CLZ, one_bit, '0, word_t'(31 - position));
            check(CTZ, one_bit, '0, word_t'(position));
            check(CPOP, one_bit, '0, 32'd1);
            // Bit 5 is set in rs2 to check that rotates reduce the shift modulo 32.
            check(ROL, 32'd1, shift_with_high_bit, one_bit);
            check(ROR, 32'd1, shift_with_high_bit, 32'd1 << ((32 - position) % 32));
        end

        $display("PASS bitmanip_tb: %0d checks", checks);
        $finish;
    end
endmodule
