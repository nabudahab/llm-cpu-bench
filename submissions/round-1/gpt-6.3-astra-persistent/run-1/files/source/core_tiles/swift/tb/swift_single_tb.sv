`timescale 1ns/1ps

// Standalone binary32 arithmetic pipeline. Compare the destination,
// result and flags of back-to-back operations and check bubbles and reset.
// Check early values against the same answers and consume a rounded
// result after two or three cycles. Exercise cancellation, gradual underflow,
// directed rounding and NaNs.
// Run: make sim configs/swift.toml BENCH=swift_single_tb.sv
module swift_single_tb;
    localparam logic [31:0] ONE = 32'h3f80_0000;
    localparam logic [31:0] HALF = 32'h3f00_0000;
    localparam logic [31:0] INF = 32'h7f80_0000;
    localparam logic [31:0] NAN_VALUE = 32'h7fc0_0000;
    localparam logic [4:0] NX = 1;
    localparam logic [4:0] UF = 2;
    localparam logic [4:0] OF = 4;
    localparam logic [4:0] NV = 16;

    logic clk = 0;
    logic n_rst = 0;
    logic start = 0;
    logic short_add = 0;
    logic forward_result = 0;
    logic forward_early = 0;
    logic early_valid;
    logic [31:0] early_value;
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

    swift_single dut (.*);

    function automatic logic [63:0] boxed(input logic [31:0] value);
        return {32'hffff_ffff, value};
    endfunction

    // One call per cycle. Compare before shifting, at the same edge
    // that consumes the oldest result. An empty slot inserts a bubble.
    typedef struct packed {
        logic valid;
        logic [31:0] insn;
        logic [63:0] value;
        logic [4:0] status;
    } sample_t;
    sample_t expected[4];

    task automatic send(
        input logic [31:0] bits = 0,
        input logic [63:0] a = 0,
        input logic [63:0] b = 0,
        input logic [63:0] c = 0,
        input logic [31:0] answer = 0,
        input logic [4:0] status = 0,
        input logic use_result = 0,
        input logic use_early = 0,
        input logic skip_product = 0
    );
        start = bits != 0;
        short_add = skip_product;
        forward_result = use_result;
        forward_early = use_early;
        instruction = bits;
        f1 = a;
        f2 = b;
        f3 = c;
        @(posedge clk);
        if (use_early && !early_valid) begin
            $fatal(1, "Expected early result for %h", expected[2].insn);
        end
        if (early_valid && (!expected[2].valid || early_value !== expected[2].value[31:0])) begin
            $fatal(1, "Early value %h for %h expected %h",
                early_value, expected[2].insn, expected[2].value[31:0]);
        end
        if (complete !== expected[3].valid) begin
            $fatal(1, "Completion %b, expected %b", complete, expected[3].valid);
        end
        if (complete) begin
            if (destination !== expected[3].insn[11:7] || result !== expected[3].value ||
                    flags !== expected[3].status) begin
                $fatal(1, "Instruction %h returned f%0d = %h flags %h, expected f%0d = %h flags %h",
                    expected[3].insn, destination, result, flags, expected[3].insn[11:7],
                    expected[3].value, expected[3].status);
            end
            checked++;
        end
        for (int i = 3; i > 0; i--) begin
            expected[i] = expected[i-1];
        end
        if (skip_product && expected[1].valid) begin
            $fatal(1, "Test scheduled two operations for one delivery slot");
        end
        expected[0] = '0;
        expected[int'(skip_product)] = {start, bits, boxed(answer), status};
        @(negedge clk);
    endtask

    initial begin
        expected = '{default: '0};
        repeat (2) @(negedge clk);
        n_rst = 1;
        send(32'h00208053, boxed(ONE), boxed(ONE)); // fadd.s ft0,ft1,ft2,rne
        n_rst = 0;
        expected = '{default: '0};
        @(negedge clk);
        n_rst = 1;

        send(32'h00208053, boxed(ONE), boxed(32'h33800000), 0, ONE, NX); // fadd.s ft0,ft1,ft2,rne
        send(32'h0020c053, boxed(ONE), boxed(32'h33800000), 0, ONE + 1, NX); // fadd.s ft0,ft1,ft2,rmm
        send(32'h10208053, boxed(1), boxed(HALF), 0, 0, UF | NX); // fmul.s ft0,ft1,ft2,rne
        send(32'h0020f253, boxed(ONE), boxed(32'h33800000), 0, ONE + 1, NX); // fadd.s ft4,ft1,ft2,dyn
        send(32'h0820a053, boxed(ONE), boxed(ONE), 0, 32'h80000000); // fsub.s ft0,ft1,ft2,rdn
        send(32'h1020b053, boxed(1), boxed(HALF), 0, 1, UF | NX); // fmul.s ft0,ft1,ft2,rup
        send(32'h10209053, boxed(32'h7f7fffff), boxed(32'h40000000), 0,
            32'h7f7fffff, OF | NX); // fmul.s ft0,ft1,ft2,rtz
        send();

        // An operand smaller than the last retained bit can still
        // borrow in either subtraction direction and force rounding.
        send(32'h1820a04b, boxed(1), boxed(1), boxed(ONE),
            ONE - 1, NX); // fnmsub.s ft0,ft1,ft2,ft3,rdn
        send(32'h1820a047, boxed(ONE), boxed(ONE), boxed(1),
            ONE - 1, NX); // fmsub.s ft0,ft1,ft2,ft3,rdn
        send(32'h1820b043, boxed(1), boxed(1), boxed(ONE),
            ONE + 1, NX); // fmadd.s ft0,ft1,ft2,ft3,rup
        send(32'h1820a04f, boxed(1), boxed(1), boxed(ONE),
            32'hbf800001, NX); // fnmadd.s ft0,ft1,ft2,ft3,rdn

        // (1 + 2^-23)(1 - 2^-23) - 1 leaves -2^-46.
        send(32'h18208047, boxed(ONE + 1), boxed(ONE - 2), boxed(ONE),
            32'ha8800000); // fmsub.s ft0,ft1,ft2,ft3,rne
        send(32'h1820824b, boxed(ONE + 1), boxed(ONE - 2), boxed(ONE),
            32'h28800000); // fnmsub.s ft4,ft1,ft2,ft3,rne
        send(32'h1820804f, boxed(ONE), boxed(HALF), boxed(ONE),
            32'hbfc00000); // fnmadd.s ft0,ft1,ft2,ft3,rne
        send(32'h18208043, boxed(0), boxed(INF), boxed(NAN_VALUE),
            NAN_VALUE, NV); // fmadd.s ft0,ft1,ft2,ft3,rne
        send(32'h00208053, 0, boxed(ONE), 0, NAN_VALUE); // fadd.s ft0,ft1,ft2,rne
        send(32'h10208053, boxed(32'h80000000), boxed(ONE), 0,
            32'h80000000); // fmul.s ft0,ft1,ft2,rne

        send(32'h002080d3, boxed(ONE), boxed(ONE), 0, 32'h40000000); // fadd.s ft1,ft1,ft2,rne
        repeat (3) begin
            send();
        end
        send(32'h00208053, 0, boxed(ONE), 0, 32'h40400000, 0, 1); // fadd.s ft0,ft1,ft2,rne

        repeat (7) begin
            send();
        end
        // Round a halfway case away from zero, then use the early
        // value in all three multiply-add positions before writeback.
        send(32'h0020c0d3, boxed(ONE), boxed(32'h33800000), 0, ONE + 1, NX); // fadd.s ft1,ft1,ft2,rmm
        send();
        send();
        send(32'h08108043, 0, 0, 0, 32'h40000002, NX, 0, 1); // fmadd.s ft0,ft1,ft1,ft1,rne
        repeat (4) begin
            send();
        end
        // A halfway addition can feed another sum after two cycles.
        // Subtract a tiny positive value in the intervening slot.
        send(32'h0020c0d3, boxed(ONE), boxed(32'h33800000), 0,
            ONE + 1, NX, 0, 0, 1); // fadd.s ft1,ft1,ft2,rmm
        send(32'h0820a053, boxed(ONE), boxed(1), 0,
            ONE - 1, NX, 0, 0, 1); // fsub.s ft0,ft1,ft2,rdn
        send(32'h00208053, 0, boxed(ONE), 0,
            32'h40000000, NX, 0, 1, 1); // fadd.s ft0,ft1,ft2,rne
        send(32'h08208053, boxed(32'h00800000), boxed(32'h007fffff), 0,
            1, 0, 0, 0, 1); // fsub.s ft0,ft1,ft2,rne
        send(32'h08208053, boxed(32'h007fffff), boxed(32'h00800000), 0,
            32'h80000001, 0, 0, 0, 1); // fsub.s ft0,ft1,ft2,rne
        repeat (4) begin
            send();
        end
        if (checked != 26) begin
            $fatal(1, "Expected twenty-six results, checked %0d", checked);
        end
        $display("PASS swift_single_tb");
        $finish;
    end
endmodule
