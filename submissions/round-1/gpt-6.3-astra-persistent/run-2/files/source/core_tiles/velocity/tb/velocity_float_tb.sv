`include "velocity_float_pkg.vh"

// Run one operation at a time in both scheduling modes. Compare the
// three-cycle release notices, writeback values and flags across paths
// with different latencies, including a conversion to an integer.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_float_tb
module velocity_float_tb;
    import velocity_float_pkg::*;
    logic clk = 0;
    logic n_rst = 0;
    logic valid = 0;
    logic [31:0] insn;
    logic [31:0] operand = 0;
    logic [2:0] rm;
    float_t a;
    float_t b;
    float_t c;
    logic [1:0] ready;
    logic [1:0] launch_release;
    logic [1:0] release_fp;
    logic [4:0] release_rd[2];
    logic [31:0] release_mask[2];
    logic [1:0] complete;
    logic [4:0] destination[2];
    logic [1:0] to_int;
    float_t result[2];
    flags_t flags[2];

    // Trial zero uses the shared pipeline. Trial one enables the shorter paths.
    for (genvar i = 0; i < 2; i++) begin : trials
        velocity_float #(.LOW_LATENCY(i != 0)) dut (
            .clk(clk), .n_rst(n_rst), .valid(valid), .insn(insn), .operand(operand), .rm(rm),
            .a(a), .b(b), .c(c), .ready(ready[i]), .short_slot(), .unreserved(),
            .launch_release(launch_release[i]), .release_fp(release_fp[i]), .release_rd(release_rd[i]),
            .release_mask(release_mask[i]), .complete(complete[i]), .destination(destination[i]),
            .to_int(to_int[i]), .result(result[i]), .flags(flags[i])
        );
    end
    always #5 clk = !clk;

    task automatic check(
        input logic [31:0] bits,
        input float_t expected,
        input flags_t exceptions,
        input logic integer_dest
    );
        int due[2];
        logic [1:0] seen;
        insn = bits;
        rm = bits[14:12];
        seen = 0;
        valid = 1;
        #1;
        assert (&ready);
        for (int i = 0; i < 2; i++) begin
            due[i] = launch_release[i] ? 3 : -1;
        end
        // Include a full double-precision divide and a drain interval.
        for (int step = 1; step <= 48; step++) begin
            @(negedge clk);
            valid = 0;
            for (int i = 0; i < 2; i++) begin
                if (release_fp[i]) begin
                    assert (!integer_dest && due[i] == -1);
                    assert (release_rd[i] == insn[11:7] && release_mask[i] == (32'd1 << insn[11:7]));
                    due[i] = step + 3;
                end
                if (complete[i]) begin
                    assert (!seen[i] && destination[i] == insn[11:7]);
                    assert (to_int[i] == integer_dest && (integer_dest || step == due[i]));
                    if (result[i] !== expected || flags[i] !== exceptions) begin
                        $fatal(1, "Trial %0d instruction %08x expected %h flags %b got %h flags %b",
                            i, bits, expected, exceptions, result[i], flags[i]);
                    end
                    seen[i] = 1;
                end
            end
        end
        assert (&seen);
    endtask

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        a = 64'hffff_ffff_3f80_0000; // 1.0f
        b = 64'hffff_ffff_4000_0000; // 2.0f
        c = '0;
        check(32'h0020_81d3, 64'hffff_ffff_4040_0000, 0, 0); // fadd.s f3,f1,f2,rne
        b = 64'hffff_ffff_0000_0000;
        check(32'h1820_82d3, 64'hffff_ffff_7f80_0000, DZ, 0); // fdiv.s f5,f1,f2,rne
        a = 64'h3ff8_0000_0000_0000; // 1.5
        b = 64'h4000_0000_0000_0000; // 2
        c = 64'hc008_0000_0000_0000; // -3
        check(32'h1220_8253, 64'h4008_0000_0000_0000, 0, 0); // fmul.d f4,f1,f2,rne
        check(32'h82c4_0243, 0, 0, 0); // fmadd.d f4,f8,f12,f16,rne
        check(32'h1a20_81d3, 64'h3fe8_0000_0000_0000, 0, 0); // fdiv.d f3,f1,f2,rne
        check(32'hc200_9353, 1, 1, 1); // fcvt.w.d x6,f1,rtz raises NX
        $display("PASS velocity_float_tb");
        $finish;
    end
endmodule
