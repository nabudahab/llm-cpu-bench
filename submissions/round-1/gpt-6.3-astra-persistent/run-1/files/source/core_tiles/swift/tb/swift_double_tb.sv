`timescale 1ns/1ps

// Drive the binary64 pipeline with sums and products at different
// latencies. Check the destination, value and flags at every reserved
// edge, including reordered completions and cancellation on reset.
// Sweep fused cancellation depths and the normal to subnormal boundary.
// Run: make sim configs/swift.toml BENCH=swift_double_tb.sv
module swift_double_tb;
    localparam logic [63:0] ONE = 64'h3ff0_0000_0000_0000;
    localparam logic [63:0] TWO = 64'h4000_0000_0000_0000;
    localparam logic [63:0] MAX_FINITE = 64'h7fef_ffff_ffff_ffff;
    localparam logic [63:0] INFINITY = 64'h7ff0_0000_0000_0000;
    localparam logic [63:0] NAN_VALUE = 64'h7ff8_0000_0000_0000;
    localparam logic [63:0] NEGATIVE_ZERO = 64'h8000_0000_0000_0000;
    localparam logic [31:0] FMSUB = 32'h1a208047; // fmsub.d ft0,ft1,ft2,ft3,rne
    localparam logic [4:0] NX = 1;
    localparam logic [4:0] UF = 2;
    localparam logic [4:0] OF = 4;
    localparam logic [4:0] NV = 16;

    logic clk = 0;
    logic n_rst = 0;
    logic start = 0;
    logic forward_result = 0;
    logic [31:0] instruction;
    logic [2:0] dynamic_mode = 3; // round up
    logic [63:0] f1;
    logic [63:0] f2;
    logic [63:0] f3;
    logic complete;
    logic [4:0] destination;
    logic [63:0] result;
    logic [4:0] flags;
    int checked = 0;

    always #5 clk = !clk;

    swift_double dut (.*);

    typedef struct packed {
        logic valid;
        logic [31:0] insn;
        logic [63:0] value;
        logic [4:0] status;
    } sample_t;
    sample_t expected[7];

    // Slot zero leaves on this edge. Schedule each request only after
    // checking the edge it must occupy is vacant.
    task automatic send(
        input int latency = 0,
        input logic [31:0] bits = 0,
        input logic [63:0] a = 0,
        input logic [63:0] b = 0,
        input logic [63:0] c = 0,
        input logic [63:0] answer = 0,
        input logic [4:0] status = 0,
        input logic use_result = 0
    );
        start = latency != 0;
        forward_result = use_result;
        instruction = bits;
        f1 = a;
        f2 = b;
        f3 = c;
        @(posedge clk);
        if (complete !== expected[0].valid) begin
            $fatal(1, "Completion %b, expected %b", complete, expected[0].valid);
        end
        if (complete) begin
            if (destination !== expected[0].insn[11:7] || result !== expected[0].value ||
                    flags !== expected[0].status) begin
                $fatal(1, "Instruction %h returned f%0d = %h flags %h, expected f%0d = %h flags %h",
                    expected[0].insn, destination, result, flags, expected[0].insn[11:7],
                    expected[0].value, expected[0].status);
            end
            checked++;
        end
        for (int i = 0; i < 6; i++) begin
            expected[i] = expected[i+1];
        end
        expected[6] = '0;
        if (start) begin
            if (expected[latency-1].valid) begin
                $fatal(1, "Test schedules two results on one edge");
            end
            expected[latency-1] = {start, bits, answer, status};
        end
        @(negedge clk);
    endtask

    initial begin
        expected = '{default: '0};
        repeat (2) @(negedge clk);
        n_rst = 1;
        send(7, 32'h12208053, ONE, TWO, 0, TWO); // fmul.d ft0,ft1,ft2,rne
        n_rst = 0;
        expected = '{default: '0};
        @(negedge clk);
        n_rst = 1;

        // (1 + 2^-52)(1 - 2^-52) - 1 leaves the lowest product bit.
        send(7, FMSUB, ONE + 1, ONE - 2, ONE, 64'hb970_0000_0000_0000);
        send(5, 32'h0220f253, ONE, ONE, 0, TWO); // fadd.d ft4,ft1,ft2,dyn
        send();
        send(5, 32'h0220a053, ONE, ONE | NEGATIVE_ZERO,
            0, NEGATIVE_ZERO); // fadd.d ft0,ft1,ft2,rdn
        send(7, 32'h1220a053, MAX_FINITE, TWO, 0, MAX_FINITE, OF | NX); // fmul.d ft0,ft1,ft2,rdn
        send(7, 32'h1a208243, 0, INFINITY, NAN_VALUE, NAN_VALUE, NV); // fmadd.d ft4,ft1,ft2,ft3,rne
        send();
        send();
        send(5, 32'h0a208053, ONE, ONE - 1, 0, 64'h3ca0_0000_0000_0000); // fsub.d ft0,ft1,ft2,rne
        send(7, 32'h1a20824b, TWO, TWO, TWO,
            TWO | NEGATIVE_ZERO); // fnmsub.d ft4,ft1,ft2,ft3,rne
        send(7, 32'h1a20804f, TWO, TWO, TWO,
            64'hc018_0000_0000_0000); // fnmadd.d ft0,ft1,ft2,ft3,rne
        send();
        send();
        send(5, 32'h0220f253, ONE, 1, 0, ONE + 1, NX); // fadd.d ft4,ft1,ft2,dyn
        send(7, 32'h12208053, 1, 64'h3fe0_0000_0000_0000, 0, 0, UF | NX); // fmul.d ft0,ft1,ft2,rne
        send(5, 32'h022081d3, ONE, ONE, 0, TWO); // fadd.d ft3,ft1,ft2,rne
        repeat (4) begin
            send();
        end
        send(7, 32'h1a208043, ONE, ONE, 0, 64'h4008_0000_0000_0000, 0, 1); // fmadd.d ft0,ft1,ft2,ft3,rne

        // Squaring the largest value below 2 exercises every product
        // row and discards a nonzero tail below the rounded value.
        send(7, 32'h12208053, TWO - 1, TWO - 1, 0,
            64'h400f_ffff_ffff_fffe, NX); // fmul.d ft0,ft1,ft2,rne
        // (1 + 2^-u)(1 - 2^-v) minus the leading terms leaves
        // -2^-(u+v). When u = v+1 those terms sum to 1 - 2^-u.
        // The spacing below one is 2^-53 and above one is 2^-52.
        for (int depth = 2; depth <= 104; depth++) begin
            int u;
            int v;
            logic [63:0] a;
            logic [63:0] b;
            logic [63:0] c;
            u = (depth + 1) / 2;
            v = depth / 2;
            a = ONE + (64'd1 << (52 - u));
            b = ONE - (64'd1 << (53 - v));
            c = depth[0] ? ONE - (64'd1 << (53 - u)) : ONE;
            send(7, FMSUB, a, b, c, NEGATIVE_ZERO | (64'(1023 - depth) << 52));
        end

        // Scale the lowest product bit through the entire 112-bit
        // normalizer. Field 105 yields the least normal power, field
        // 53 the least subnormal. Field 52 ties and rounds to zero.
        for (int field = 1; field <= 112; field++) begin
            logic [63:0] scale;
            logic [63:0] magnitude;
            logic [4:0] exceptions;
            scale = 64'(field) << 52;
            exceptions = 0;
            if (field >= 105) begin
                magnitude = 64'(field - 104) << 52;
            end
            else if (field >= 53) begin
                magnitude = 64'd1 << (field - 53);
            end
            else begin
                magnitude = 0;
                exceptions = UF | NX;
            end
            send(7, FMSUB, scale + 1, ONE - 2, scale, NEGATIVE_ZERO | magnitude, exceptions);
        end
        repeat (8) begin
            send();
        end
        if (checked != 13 + 103 + 112) begin
            $fatal(1, "Expected 228 results, checked %0d", checked);
        end
        $display("PASS swift_double_tb");
        $finish;
    end
endmodule
