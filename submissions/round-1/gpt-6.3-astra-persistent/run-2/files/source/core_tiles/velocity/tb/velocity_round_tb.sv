`include "velocity_float_pkg.vh"

// Drive normalized significands into the three-stage rounder. Check
// release, completion, ties, subnormals, overflow and clipping to integers.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_round_tb
module velocity_round_tb;
    import velocity_float_pkg::*;
    logic clk = 0;
    logic n_rst = 0;
    localparam logic [55:0] UNIT = 56'd1 << 55;
    localparam flags_t NX = 5'b00001;
    localparam flags_t UF = 5'b00010;
    localparam flags_t OF = 5'b00100;
    logic valid = 0;
    normalized_t number = '0;
    normalized_t stimulus = '0;
    logic release_fp;
    logic [4:0] release_rd;
    logic complete;
    logic [4:0] destination;
    logic to_int;
    float_t result;
    flags_t flags;

    velocity_round dut (.*);
    always #5 clk = !clk;

    task automatic check(input float_t expected, input flags_t exceptions);
        number = stimulus;
        valid = 1;
        #1;
        assert (release_fp == !number.op.to_int);
        if (release_fp) begin
            assert (release_rd == number.op.rd);
        end
        @(negedge clk);
        valid = 0;
        assert (!complete);
        @(negedge clk);
        assert (!complete);
        @(negedge clk);
        assert (complete && destination == number.op.rd && to_int == number.op.to_int);
        if (result !== expected || flags !== exceptions) begin
            $fatal(1, "Round %h expected %h flags %b got %h flags %b",
                number, expected, exceptions, result, flags);
        end
        stimulus.op.rd++;
    endtask

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        // A binary64 half ULP has its guard bit at position two.
        stimulus.op.wide = 1;
        stimulus.fraction = UNIT + 4;
        check(64'h3ff0_0000_0000_0000, NX);
        stimulus.fraction = UNIT + 12;
        check(64'h3ff0_0000_0000_0002, NX);
        stimulus.fraction = UNIT;
        stimulus.exp = -1074;
        check(1, 0);
        stimulus.exp = -1075;
        check(0, UF | NX);
        stimulus.op.rm = RUP;
        check(1, UF | NX);
        stimulus.op.wide = 0;
        stimulus.op.rm = RMM;
        stimulus.exp = 0;
        stimulus.fraction = UNIT + (56'd1 << 31); // binary32 half ULP
        check(64'hffff_ffff_3f80_0001, NX);
        stimulus.fraction = UNIT;
        stimulus.exp = 128;
        check(64'hffff_ffff_7f80_0000, OF | NX);
        stimulus.op.rm = RTZ;
        check(64'hffff_ffff_7f7f_ffff, OF | NX);

        // The signed integer range includes only the negative endpoint.
        stimulus.op.to_int = 1;
        stimulus.exp = 31;
        check(64'h0000_0000_7fff_ffff, NV);
        stimulus.sign = 1;
        stimulus.op.sign = 1;
        check(64'h0000_0000_8000_0000, 0);
        stimulus.op.unsigned_int = 1;
        check(0, NV);
        $display("PASS velocity_round_tb");
        $finish;
    end
endmodule
