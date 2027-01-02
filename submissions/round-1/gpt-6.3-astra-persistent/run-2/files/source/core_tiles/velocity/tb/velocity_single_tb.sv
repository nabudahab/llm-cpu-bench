`include "velocity_float_pkg.vh"

// Drive the same normal binary32 operations through both single
// pipelines. Check result slots, destination release and cancellation
// under subtraction, then use expedited multiply and addition.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_single_tb
module velocity_single_tb;
    import velocity_float_pkg::*;
    logic clk = 0;
    logic n_rst = 0;
    logic valid = 0;
    logic addition;
    logic fused;
    logic expedite;
    control_t op = '0;
    binary32_t x;
    binary32_t y;
    binary32_t z;
    logic [1:0] release_fp;
    logic [4:0] release_rd[2];
    logic [1:0] complete;
    logic [4:0] destination[2];
    float_t result[2];
    flags_t flags[2];

    // Trial zero has five stages. Trial one accepts a three- or four-cycle request.
    for (genvar i = 0; i < 2; i++) begin : trials
        velocity_single #(.FUSE_EARLY(i != 0)) dut (
            .expedite(expedite && i != 0), .release_fp(release_fp[i]), .release_rd(release_rd[i]),
            .complete(complete[i]), .destination(destination[i]), .result(result[i]), .flags(flags[i]), .*
        );
    end
    always #5 clk = !clk;

    task automatic check(input logic fast, input logic [31:0] expected);
        int latency;
        op.rd++;
        valid = 1;
        expedite = fast;
        for (int step = 1; step <= 5; step++) begin
            @(negedge clk);
            valid = 0;
            expedite = 0;
            for (int i = 0; i < 2; i++) begin
                latency = i == 0 ? 5 : 4 - int'(fast);
                assert (release_fp[i] == (step == latency - 3));
                if (release_fp[i]) begin
                    assert (release_rd[i] == op.rd);
                end
                assert (complete[i] == (step == latency));
                if (complete[i]) begin
                    assert (destination[i] == op.rd && flags[i] == 0);
                    assert (result[i] == {32'hffff_ffff, expected});
                end
            end
        end
    endtask

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        x = 32'h3fc0_0000; // 1.5
        y = x;
        z = 32'hc000_0000; // -2
        fused = 1;
        addition = 0;
        check(0, 32'h3e80_0000); // 1.5 * 1.5 - 2 = 0.25
        z = 32'h4000_0000;
        check(1, 32'h4088_0000); // 1.5 * 1.5 + 2 = 4.25
        fused = 0;
        z = '0;
        check(1, 32'h4010_0000); // 1.5 * 1.5 = 2.25
        addition = 1;
        y = 32'h3f80_0000;
        z = x;
        check(1, 32'h4040_0000); // 1.5 + 1.5 = 3
        z.sign = 1;
        check(0, 0);
        $display("PASS velocity_single_tb");
        $finish;
    end
endmodule
