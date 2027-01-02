`include "velocity_float_pkg.vh"

// Drive the combinational FP operations with signed zeros, subnormals,
// quiet and signaling NaNs and malformed NaN boxes. Check invalid flags
// and the difference between a computation and a raw register move.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_float_fast_tb
module velocity_float_fast_tb;
    import velocity_float_pkg::*;
    localparam float_t POS_ZERO = 64'hffff_ffff_0000_0000;
    localparam float_t NEG_ZERO = 64'hffff_ffff_8000_0000;
    localparam float_t BAD_BOX = 64'h0000_0000_3f80_0000;
    localparam float_t SINGLE_SIGNAL = 64'hffff_ffff_7f80_0001;
    localparam float_t DOUBLE_SIGNAL = 64'h7ff0_0000_0000_0001;
    logic [31:0] insn;
    logic [31:0] operand;
    float_t a;
    float_t b;
    float_t result;
    logic [31:0] integer_result;
    flags_t flags;
    velocity_float_fast dut (.*);

    task automatic apply(input logic [31:0] instruction, input float_t left, right);
        insn = instruction;
        a = left;
        b = right;
        #1;
    endtask

    initial begin
        // FMIN and FMAX distinguish the sign of a zero even though FEQ does not.
        apply(32'h2820_81d3, NEG_ZERO, POS_ZERO); // fmin.s f3,f1,f2
        assert (result == NEG_ZERO && flags == 0);
        apply(32'h2a20_91d3, 0, 64'h8000_0000_0000_0000); // fmax.d f3,f1,f2
        assert (result == 0 && flags == 0);
        apply(32'ha020_a1d3, NEG_ZERO, POS_ZERO); // feq.s x3,f1,f2
        assert (integer_result == 1 && flags == 0);
        apply(32'ha020_a1d3, SINGLE_NAN, SINGLE_NAN); // feq.s x3,f1,f2
        assert (integer_result == 0 && flags == 0);
        apply(32'ha220_91d3, DOUBLE_NAN, 0); // flt.d x3,f1,f2
        assert (integer_result == 0 && flags == NV);
        apply(32'h2820_81d3, NEG_ZERO, SINGLE_SIGNAL); // fmin.s f3,f1,f2
        assert (result == NEG_ZERO && flags == NV);
        apply(32'h2a20_91d3, DOUBLE_SIGNAL, DOUBLE_NAN); // fmax.d f3,f1,f2
        assert (result == DOUBLE_NAN && flags == NV);

        apply(32'he200_91d3, DOUBLE_SIGNAL, 0); // fclass.d x3,f1
        assert (integer_result == 1 << 8 && flags == 0);
        apply(32'he200_91d3, 64'h8000_0000_0000_0001, 0); // fclass.d x3,f1
        assert (integer_result == 1 << 2 && flags == 0);
        apply(32'he005_92d3, BAD_BOX, 0); // fclass.s x5,f11
        assert (integer_result == 1 << 9 && flags == 0);
        apply(32'h2020_91d3, BAD_BOX, NEG_ZERO); // fsgnjn.s f3,f1,f2
        assert (result == SINGLE_NAN && flags == 0);
        apply(32'he000_81d3, BAD_BOX, 0); // fmv.x.w x3,f1
        assert (integer_result == BAD_BOX[31:0] && flags == 0);
        operand = SINGLE_SIGNAL[31:0];
        apply(32'hf000_81d3, 0, 0); // fmv.w.x f3,x1
        assert (result == SINGLE_SIGNAL && flags == 0);
        $display("PASS velocity_float_fast_tb");
        $finish;
    end
endmodule
