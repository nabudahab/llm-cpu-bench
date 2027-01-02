`include "core_uarch_pkg.vh"

// Drive one combinational lane with saved operands and each forwarding
// source. Check shift distances, signed comparisons and target recovery.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_execute_tb
module velocity_execute_tb;
    import core_uarch_pkg::*;
    execute_t x;
    value_t m0;
    value_t m1;
    value_t m2;
    value_t m3;
    value_t h0;
    value_t w0;
    result_t result;

    velocity_execute dut (.*);

    // The even packed positions recover the low half of the source.
    function automatic value_t interleave(input value_t a);
        value_t out;
        for (int i = 0; i < 32; i++) begin
            out[i] = a[i / 2 + (i % 2) * 16];
        end
        return out;
    endfunction

    task automatic calculate(input operation_t op, input value_t expected);
        x.d.op = op;
        x.mode = lane_mode(op);
        #1;
        if (result.result !== expected) begin
            $fatal(1, "%s %08x %08x expected %08x got %08x",
                op.name(), result.a, result.b, expected, result.result);
        end
    endtask

    initial begin
        value_t a;
        value_t b;
        x = '0;
        x.a.saved = 1;
        x.b.saved = 1;
        for (int i = 0; i < 1024; i++) begin
            a = $urandom;
            // Exercise every shift distance and both conditional-zero outcomes.
            b = i % 32 == 0 ? 0 : ($urandom & ~32'd31) | (i % 32);
            x.a.value = a;
            x.b.value = b;
            calculate(SUB, a - b);
            calculate(SH3ADD, 8 * a + b);
            calculate(SRA, $signed(a) >>> (i % 32));
            calculate(ROR, (a >> (i % 32)) | (a << (32 - i % 32)));
            calculate(ROL, (a << (i % 32)) | (a >> (32 - i % 32)));
            calculate(CZERO_EQZ, b == 0 ? 0 : a);
            calculate(CZERO_NEZ, b == 0 ? a : 0);
            calculate(BEXT, 32'(a[b[4:0]]));
            calculate(SLT, 32'($signed(a) < $signed(b)));
            calculate(SLTU, 32'(a < b));
            x.d.insn[13:12] = 0; // MIN
            calculate(MINMAX, $signed(a) < $signed(b) ? a : b);
            x.d.insn[13:12] = 3; // MAXU
            calculate(MINMAX, a > b ? a : b);
            calculate(ZIP, interleave(a));
            x.a.value = result.result;
            calculate(UNZIP, a);
        end

        m0 = 1;
        m1 = 2;
        m2 = 4;
        m3 = 8;
        h0 = 16;
        w0 = 32;
        x = '0;
        x.a.primary = 1;
        x.b.secondary = 1;
        calculate(ADD, 3);
        x = '0;
        x.a.third = 1;
        x.b.fourth = 1;
        calculate(ADD, 12);
        x = '0;
        x.a.history = 1;
        x.b.writeback = 1;
        calculate(ADD, 48);

        // Both sums with and without the low bit match the same JALR target.
        x = '0;
        x.a.saved = 1;
        x.d.pc = 32'h100;
        x.d.guess = 32'h200;
        x.d.jump = 1;
        x.d.indirect = 1;
        x.d.predicted = 1;
        x.d.imm = 4;
        x.even_base = x.d.guess - x.d.imm;
        x.odd_base = x.even_base + 1;
        for (int i = 0; i < 4; i++) begin
            x.a.value = x.even_base + i;
            calculate(LINK, 32'h104);
            assert (result.target == x.d.guess + (i & 2));
            assert (result.taken && result.miss == (i >= 2));
        end
        x.d.jump = 0;
        calculate(ADD, x.a.value);
        assert (!result.taken && result.miss);
        $display("PASS velocity_execute_tb");
        $finish;
    end
endmodule
