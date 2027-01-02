`timescale 1ns/1ps
`include "riscv_pkg.vh"

// Drive both FPU configurations at one request per available clock.
// Mode 0 uses the common paths. Mode 1 adds short RNE paths. Check ordered arithmetic
// and integer responses, including NaN boxing, fused cancellation,
// exact widening, directed conversion, division, square root and flags.
// Run: make sim configs/forge.toml BENCH=forge_fpu_tb
module forge_fpu_tb;
    import riscv_pkg::*;
    typedef logic [63:0] bits_t;
    typedef struct packed {
        regidx_t rd;
        logic integer_rd;
        bits_t data;
        logic [4:0] exceptions;
    } answer_t;

    logic clk = 0;
    logic [1:0] done = 0;
    always #5 clk = !clk;

    localparam bits_t S_ONE = 64'hffffffff3f800000;
    localparam bits_t D_ONE = 64'h3ff0000000000000;
    localparam bits_t D_TWO = 64'h4000000000000000;
    localparam bits_t S_NAN = 64'hffffffff7fc00000;
    localparam logic [4:0] NV = 16;
    localparam logic [4:0] DZ = 8;
    localparam logic [4:0] NX = 1;

    for (genvar mode = 0; mode < 2; mode++) begin : variant
        logic n_rst = 0;
        logic valid = 0;
        logic ready;
        word_t instruction;
        logic [2:0] rounding;
        bits_t operand_a;
        bits_t operand_b;
        bits_t operand_c;
        word_t integer_a;
        logic early;
        word_t early_result;
        logic [4:0] early_flags;
        logic complete;
        regidx_t destination;
        bits_t result;
        logic [4:0] flags;
        forge_fpu #(.SHORTCUTS(mode == 1)) dut (.*);

        answer_t ordered[32];
        answer_t shortcuts[32];
        int issued;
        int returned;
        int fast_issued;
        int fast_returned;

        // The instruction's register fields identify destinations. Operands
        // come directly from the stimulus instead of an FPR bank.
        task automatic send(
            input word_t insn,
            input bits_t a,
            input bits_t b,
            input bits_t c,
            input bits_t expected,
            input logic [4:0] exceptions,
            input logic integer_rd = 0,
            input logic shortcut = 0
        );
            answer_t response;
            while (!ready) begin
                @(negedge clk);
            end
            instruction = insn;
            rounding = insn[14:12];
            operand_a = a;
            operand_b = b;
            operand_c = c;
            integer_a = a[31:0];
            response = {insn[11:7], integer_rd, expected, exceptions};
            if (integer_rd) begin
                shortcuts[fast_issued] = response;
                fast_issued++;
            end
            else begin
                ordered[issued] = response;
                issued++;
            end
            valid = 1;
            @(negedge clk);
            assert (early === shortcut);
            valid = 0;
            if (integer_rd && !shortcut) begin
                assert (!ready);
                @(negedge clk);
                assert (!ready && !early);
                @(negedge clk);
                assert (ready && early);
            end
        endtask

        always @(posedge clk) begin
            if (complete) begin
                assert (returned < issued &&
                    {destination, 1'b0, result, flags} === ordered[returned])
                else begin
                    $fatal(1, "response %0d expected %h, got %h", returned,
                        ordered[returned], {destination, 1'b0, result, flags});
                end
                returned++;
            end
            if (early) begin
                assert (fast_returned < fast_issued &&
                    {early_result, early_flags} === {shortcuts[fast_returned].data[31:0],
                        shortcuts[fast_returned].exceptions})
                else begin
                    $fatal(1, "early response %0d got %h flags %h", fast_returned, early_result, early_flags);
                end
                fast_returned++;
            end
        end

        initial begin
            @(negedge clk);
            n_rst = 1;
            // Rounding the unsigned maximum up carries into the exponent.
            send(32'hd010bb53, 64'hffffffff, 0, 0,
                64'hffffffff4f800000, NX); // fcvt.s.wu f22,x1,rup
            repeat (2) @(negedge clk);
            assert (complete);
            send(32'h40108953, 64'h8000000000000000, 0, 0,
                64'hffffffff80000000, 0); // fcvt.s.d f18,f1,rne
            repeat (3) @(negedge clk);
            // In a negative difference the low all-ones tail of the
            // complement represents an exact carry into the fraction.
            send(32'h1a208147, D_ONE, D_ONE, D_TWO,
                64'hbff0000000000000, 0); // fmsub.d f2,f1,f2,f3,rne
            repeat (2) @(negedge clk);
            if (mode == 1) begin
                assert (complete);
            end
            @(negedge clk);
            // FMUL.D ignores the third input and its exponent.
            send(32'h12208153, D_TWO, D_TWO, 64'hfff0000000000000,
                64'h4010000000000000, 0); // fmul.d f2,f1,f2,rne
            repeat (2) @(negedge clk);
            if (mode == 1) begin
                assert (complete);
            end
            @(negedge clk);
            // Pairs of half ulps on either side of an odd low bit.
            send(32'h1a208147, D_ONE+1, 64'h3fe0000000000000, D_TWO,
                64'hbff8000000000000, NX); // fmsub.d f2,f1,f2,f3,rne
            send(32'h1a208147, D_ONE+3, 64'h3fe0000000000000, D_TWO,
                64'hbff7fffffffffffe, NX); // fmsub.d f2,f1,f2,f3,rne
            send(32'h1a208143, D_ONE, D_ONE, D_TWO,
                64'h4008000000000000, 0); // fmadd.d f2,f1,f2,f3,rne
            // Fused (1+u)*(1-u)-1 leaves -u^2. Rounding the product loses it.
            send(32'h182080c7, 64'hffffffff3f800001, 64'hffffffff3f7ffffe, S_ONE,
                 64'hffffffffa8800000, 0); // fmsub.s f1,f1,f2,f3,rne
            send(32'h1a208147, D_ONE+1, D_ONE-2, D_ONE,
                 64'hb970000000000000, 0); // fmsub.d f2,f1,f2,f3,rne
            send(32'h022081d3, D_ONE, D_ONE, 0, D_TWO, 0); // fadd.d f3,f1,f2,rne
            send(32'ha020a253, S_NAN, S_ONE, 0, 0, 0, 1, 1); // feq.s x4,f1,f2
            send(32'ha02092d3, S_NAN, S_ONE, 0, 0, NV, 1, 1); // flt.s x5,f1,f2
            send(32'h00208353, 0, S_ONE, 0, S_NAN, 0); // fadd.s f6,f1,f2,rne, unboxed input
            send(32'he00083d3, D_ONE+1, 0, 0, 1, 0, 1, 1); // fmv.x.w x7,f1, raw input
            send(32'he2009453, D_TWO, 0, 0, 64, 0, 1, 1); // fclass.d x8,f1, positive normal
            send(32'ha02092d3, 64'hffffffffbf800000, 64'hffffffffbf000000,
                 0, 1, 0, 1, 1); // flt.s x5,f1,f2, -1 < -0.5
            send(32'ha02092d3, D_ONE, S_ONE, 0, 0, NV, 1, 1); // flt.s x5,f1,f2, unboxed input
            send(32'ha22082d3, 0, 64'h8000000000000000, 0, 1, 0, 1, 1); // fle.d x5,f1,f2, +0 <= -0
            send(32'ha02092d3, 64'hffffffff80000000, 64'hffffffff00000000,
                0, 0, 0, 1, 1); // flt.s x5,f1,f2, -0 < +0
            send(32'ha020a2d3, 64'hffffffff80000000, 64'hffffffff00000000,
                0, 1, 0, 1, 1); // feq.s x5,f1,f2, -0 == +0
            send(32'ha020a2d3, 64'h0000000080000000, 64'hffffffff80000000,
                0, 0, 0, 1, 1); // feq.s x5,f1,f2, unboxed input
            send(32'ha22082d3, 64'hbff0000000000001, 64'hbff0000000000000,
                0, 1, 0, 1, 1); // fle.d x5,f1,f2, -1-2^-52 <= -1
            send(32'h282084d3, S_ONE, S_NAN, 0, S_ONE, 0); // fmin.s f9,f1,f2
            send(32'hc2008553, D_TWO, 0, 0, 2, 0, 1); // fcvt.w.d x10,f1,rne
            send(32'h182085d3, S_ONE, 64'hffffffff40400000, 0,
                 64'hffffffff3eaaaaab, NX); // fdiv.s f11,f1,f2,rne, 1/3
            send(32'h5a008653, D_TWO, 0, 0, 64'h3ff6a09e667f3bcd, NX); // fsqrt.d f12,f1,rne
            send(32'h1a2086d3, D_ONE, 0, 0, 64'h7ff0000000000000, DZ); // fdiv.d f13,f1,f2,rne
            repeat (50) @(negedge clk);

            // Normal RNE division and root take one unpacked launch,
            // nine or nineteen steps, and one rounding edge.
            send(32'h182085d3, S_ONE, 64'hffffffff40400000, 0,
                64'hffffffff3eaaaaab, NX); // fdiv.s f11,f1,f2,rne, 1/3
            repeat (11) @(negedge clk);
            assert (complete);
            send(32'h5a008653, D_TWO, 0, 0,
                64'h3ff6a09e667f3bcd, NX); // fsqrt.d f12,f1,rne
            repeat (21) @(negedge clk);
            assert (complete);
            // The preceding directed sum must enter normalization
            // before the quotient uses the same port.
            send(32'h0220b153, D_ONE, D_ONE, 0, D_TWO, 0); // fadd.d f2,f1,f2,rup
            send(32'h182085d3, S_ONE, 64'hffffffff40400000, 0,
                64'hffffffff3eaaaaab, NX); // fdiv.s f11,f1,f2,rne, 1/3
            // An exact subnormal result uses complete rounding.
            send(32'h1a2086d3, 64'h0010000000000000, D_TWO, 0,
                64'h0008000000000000, 0); // fdiv.d f13,f1,f2,rne
            repeat (40) @(negedge clk);

            // Start with a drained rounding path, then mix exact and
            // inexact conversions while the earlier requests are live.
            send(32'hc20098d3, 64'h3fffffffffffffff, 0, 0, 1, NX, 1); // fcvt.w.d x17,f1,rtz
            send(32'h4010b953, D_ONE+1, 0, 0, S_ONE+1, NX); // fcvt.s.d f18,f1,rup
            send(32'hd2008753, 64'h80000000, 0, 0, 64'hc1e0000000000000, 0); // fcvt.d.w f14,x1
            send(32'h420087d3, 64'hffffffff00000001, 0, 0, 64'h36a0000000000000, 0); // fcvt.d.s f15,f1
            send(32'hd2108853, 64'hffffffff, 0, 0, 64'h41efffffffe00000, 0); // fcvt.d.wu f16,x1
            send(32'hc01099d3, 64'hffffffffbf000000, 0, 0, 0, NX, 1); // fcvt.wu.s x19,f1,rtz
            send(32'hc0008a53, S_NAN, 0, 0, 64'h7fffffff, NV, 1); // fcvt.w.s x20,f1,rne
            send(32'hc200aad3, 64'hbfd0000000000000, 0, 0, 64'hffffffff, NX, 1); // fcvt.w.d x21,f1,rdn
            send(32'hd0109b53, 64'hffffffff, 0, 0, 64'hffffffff4f7fffff, NX); // fcvt.s.wu f22,x1,rtz
            send(32'h20208bd3, D_ONE, 64'hffffffff80000000, 0, 64'hffffffffffc00000, 0); // fsgnj.s f23,f1,f2
            repeat (30) @(negedge clk);
            send(32'h420087d3, 64'hffffffff80000000, 0, 0, 64'h8000000000000000, 0); // fcvt.d.s f15,f1
            send(32'h420087d3, 64'hffffffff7f800001, 0, 0, 64'h7ff8000000000000, NV); // fcvt.d.s f15,f1
            repeat (100) @(negedge clk);
            assert (returned == issued && fast_returned == fast_issued)
            else begin
                $fatal(1, "responses ordered %0d/%0d early %0d/%0d", returned, issued, fast_returned, fast_issued);
            end
            done[mode] = 1;
        end
    end

    initial begin
        wait (&done);
        $display("PASS forge_fpu");
        $finish;
    end

    initial begin
        #5000;
        $fatal(1, "FPU stopped accepting operations");
    end
endmodule
