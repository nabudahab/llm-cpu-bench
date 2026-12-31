`timescale 1ns/1ps

// Standalone Swift blocking floating-point unit. Hold each operation
// through ready and check the result and all five flags. Cases cover
// conversions, comparisons, NaN boxing, division and square root.
// Check a reserved mode in execute during a legal division in memory.
// Reset interrupts a square root.
// Run: make sim configs/swift.toml BENCH=swift_fp_tb.sv
module swift_fp_tb;
    localparam logic [4:0] NX = 1;
    localparam logic [4:0] DZ = 8;
    localparam logic [4:0] NV = 16;
    localparam logic [63:0] ONE = 64'h3ff0_0000_0000_0000;
    localparam logic [63:0] TWO = 64'h4000_0000_0000_0000;
    localparam logic [63:0] NEGATIVE_ZERO = 64'h8000_0000_0000_0000;

    logic clk = 0;
    logic n_rst = 0;
    logic request = 0;
    logic [31:0] instruction;
    logic [31:0] candidate;
    logic probe = 0;
    logic [2:0] dynamic_mode;
    logic [31:0] integer_source;
    logic [63:0] f1;
    logic [63:0] f2;
    logic illegal;
    logic ready;
    logic [63:0] result;
    logic [4:0] flags;

    always #5 clk = !clk;

    assign candidate = probe ? 32'h0020d053 : instruction; // fadd.s ft0,ft1,ft2 with reserved rm=5

    swift_fp dut (.*);

    function automatic logic [63:0] boxed(input logic [31:0] payload);
        return {32'hffff_ffff, payload};
    endfunction

    task automatic check(input logic [31:0] insn, input logic [63:0] a,
        input logic [63:0] b,
        input logic [63:0] expected, input logic [4:0] expected_flags);
        instruction = insn;
        integer_source = a[31:0];
        f1 = a;
        f2 = b;
        request = 1;
        // At most 27 radix-four steps plus normalization and rounding.
        repeat (40) begin
            @(negedge clk);
            if (illegal !== probe) begin
                $fatal(1, "Legality check on %h returned illegal=%b, expected %b", candidate, illegal, probe);
            end
            if (ready) begin
                if (result !== expected || flags !== expected_flags) begin
                    $fatal(1, "%h expected %h flags %h, got %h flags %h",
                        insn, expected, expected_flags, result, flags);
                end
                @(negedge clk);
                request = 0;
                return;
            end
        end
        $fatal(1, "Timeout on %h", insn);
    endtask

    initial begin
        repeat (3) begin
            @(negedge clk);
        end
        n_rst = 1;
        dynamic_mode = 3; // RUP
        instruction = 32'h5a008053; // fsqrt.d ft0,ft1,rne
        f1 = TWO;
        request = 1;
        repeat (6) begin
            @(negedge clk);
        end
        request = 0;
        n_rst = 0;
        @(negedge clk);
        n_rst = 1;
        @(negedge clk);

        // A move preserves the low word. Sign injection checks the box.
        check(32'he0008553, ONE + 1, 0, 1, 0); // fmv.x.w a0,ft1
        check(32'hf0058053, 64'h80000001, 0, boxed(32'h80000001), 0); // fmv.w.x ft0,a1
        check(32'h20208053, ONE + 1, boxed(32'h80000000),
            boxed(32'hffc00000), 0); // fsgnj.s ft0,ft1,ft2
        check(32'h2220a053, ONE, NEGATIVE_ZERO,
            ONE | NEGATIVE_ZERO, 0); // fsgnjx.d ft0,ft1,ft2
        check(32'h28208053, boxed(0), boxed(32'h80000000),
            boxed(32'h80000000), 0); // fmin.s ft0,ft1,ft2
        probe = 1;
        check(32'h18208053, boxed(32'h3f800000), boxed(32'h40400000),
            boxed(32'h3eaaaaab), NX); // fdiv.s ft0,ft1,ft2,rne
        probe = 0;
        check(32'h1a208053, ONE, 64'h4008_0000_0000_0000,
            64'h3fd5_5555_5555_5555, NX); // fdiv.d ft0,ft1,ft2,rne
        check(32'h1a20b053, ONE, 64'h4008_0000_0000_0000,
            64'h3fd5_5555_5555_5556, NX); // fdiv.d ft0,ft1,ft2,rup
        check(32'h1a208053, 1, TWO, 0, 5'b00011); // fdiv.d ft0,ft1,ft2,rne (UF | NX)
        check(32'h58008053, boxed(32'h40000000), 0, boxed(32'h3fb504f3), NX); // fsqrt.s ft0,ft1,rne
        check(32'h1a208053, ONE, 0, 64'h7ff0_0000_0000_0000, DZ); // fdiv.d ft0,ft1,ft2,rne
        check(32'h58008053, boxed(32'h40800000), 0, boxed(32'h40000000), 0); // fsqrt.s ft0,ft1,rne
        check(32'hc2009553, 64'h41e0_0000_0000_0000, 0, 64'h7fff_ffff, NV); // fcvt.w.d a0,ft1,rtz
        // Halfway values on both sides of the signed and unsigned ranges.
        // A rounded value in range raises NX. An overflow raises NV alone.
        check(32'hc2008553, 64'h41df_ffff_ffe0_0000, 0, 64'h7fff_ffff, NV); // fcvt.w.d a0,ft1,rne
        check(32'hc2009553, 64'h41df_ffff_ffe0_0000, 0, 64'h7fff_ffff, NX); // fcvt.w.d a0,ft1,rtz
        check(32'hc2008553, 64'hc1e0_0000_0010_0000, 0, 64'h8000_0000, NX); // fcvt.w.d a0,ft1,rne
        check(32'hc200c553, 64'hc1e0_0000_0010_0000, 0, 64'h8000_0000, NV); // fcvt.w.d a0,ft1,rmm
        check(32'hc210f553, 64'h41ef_ffff_fff0_0000, 0, 64'hffff_ffff, NV); // fcvt.wu.d a0,ft1,dyn
        check(32'hc210a553, 64'h41ef_ffff_fff0_0000, 0, 64'hffff_ffff, NX); // fcvt.wu.d a0,ft1,rdn
        check(32'hc2108553, 64'hbfe0_0000_0000_0000, 0, 0, NX); // fcvt.wu.d a0,ft1,rne
        check(32'hc210a553, 64'hbfe0_0000_0000_0000, 0, 0, NV); // fcvt.wu.d a0,ft1,rdn
        check(32'hd2058053, 64'hffff_ffff, 0, 64'hbff0_0000_0000_0000, 0); // fcvt.d.w ft0,a1
        check(32'h5a008053, TWO, 0, 64'h3ff6_a09e_667f_3bcd, NX); // fsqrt.d ft0,ft1,rne
        check(32'he2009553, NEGATIVE_ZERO + 1, 0, 4, 0); // fclass.d a0,ft1
        check(32'ha220a553, NEGATIVE_ZERO, 0, 1, 0); // feq.d a0,ft1,ft2

        dynamic_mode = 5; // reserved rounding mode
        instruction = 32'h1a20f053; // fdiv.d ft0,ft1,ft2,dyn
        @(negedge clk);
        if (!illegal || ready) begin
            $fatal(1, "Expected illegal dynamic rounding mode");
        end
        request = 1;
        @(negedge clk);
        if (!illegal || !ready) begin
            $fatal(1, "Reserved rounding mode failed to complete");
        end
        @(negedge clk);
        request = 0;
        dynamic_mode = 0;
        check(32'h1a20f053, TWO, ONE, TWO, 0); // fdiv.d ft0,ft1,ft2,dyn
        check(32'h40108053, NEGATIVE_ZERO, 0, boxed(32'h80000000), 0); // fcvt.s.d ft0,ft1,rne
        check(32'h42008053, boxed(1), 0, 64'h36a0_0000_0000_0000, 0); // fcvt.d.s ft0,ft1,rne
        check(32'hd0158053, 64'hffff_ffff, 0, boxed(32'h4f800000), NX); // fcvt.s.wu ft0,a1,rne
        $display("PASS swift_fp_tb");
        $finish;
    end
endmodule
