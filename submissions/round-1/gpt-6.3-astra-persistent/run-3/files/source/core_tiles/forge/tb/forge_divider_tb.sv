`timescale 1ns/1ps
`include "riscv_pkg.vh"

// Exercise radix sixteen (trial 0) and radix four (trial 1). Prepare a divide
// on the preceding response and compare all four RV32M operations with
// integer arithmetic. Check reuse after a canceled request,
// division by zero and signed overflow. Reset abandons a partial quotient.
// Run: make sim configs/forge.toml BENCH=forge_divider_tb
module forge_divider_tb;
    import riscv_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    logic prepare;
    logic request;
    logic [1:0] kind;
    word_t dividend;
    word_t divisor;
    logic done;
    word_t result;
    logic compact;
    logic complete[2];
    word_t answer_bits[2];

    for (genvar i = 0; i < 2; i++) begin : mode
        forge_divider #(.COMPACT(i != 0)) dut (
            .n_rst(n_rst && compact == (i != 0)),
            .done(complete[i]), .result(answer_bits[i]), .*
        );
    end

    assign done = complete[compact];
    assign result = answer_bits[compact];
    always #5 clk = !clk;

    // Include signed overflow and operands near powers of two.
    localparam word_t VALUES[10] = '{
        0, 1, 32'hffffffff, 32'h80000000, 32'h7fffffff,
        255, 256, 65535, 65536, 32'h01000000
    };

    function automatic word_t expected();
        if (divisor == '0) begin
            return kind[1] ? dividend : '1;
        end
        if (!kind[0] && dividend == 32'h80000000 && divisor == '1) begin
            return kind[1] ? '0 : dividend;
        end
        case (kind)
            0: begin
                return $signed(dividend) / $signed(divisor);
            end

            1: begin
                return dividend / divisor;
            end

            2: begin
                return $signed(dividend) % $signed(divisor);
            end

            default: begin
                return dividend % divisor;
            end
        endcase
    endfunction

    // The caller presents the next operands at the falling edge where
    // this task sees done. The inputs may change while the request waits.
    task automatic check(input logic [1:0] operation, input word_t a, input word_t b,
        input logic immediate);
        word_t answer;
        prepare = 1;
        kind = operation;
        dividend = a;
        divisor = b;
        answer = expected();
        @(negedge clk);
        prepare = 0;
        request = 1;
        kind = ~operation;
        dividend = ~a;
        divisor = ~b;
        #1;
        if (immediate) begin
            assert (done)
            else begin
                $fatal(1, "missed bypass kind=%0d %h/%h", operation, a, b);
            end
        end
        for (int step = 0; !done && step < (compact ? 17 : 9); step++) begin
            @(negedge clk);
        end
        assert (done && result === answer)
        else begin
            $fatal(1, "kind=%0d %h/%h expected %h, got done=%b %h",
                operation, a, b, answer, done, result);
        end
    endtask

    task automatic trial(input logic use_compact);
        word_t a;
        word_t b;
        compact = use_compact;
        n_rst = 0;
        request = 0;
        prepare = 0;
        @(negedge clk);
        n_rst = 1;
        prepare = 1;
        kind = 1;
        dividend = '1;
        divisor = 3;
        @(negedge clk);
        prepare = 0;
        request = 1;
        repeat (4) @(negedge clk);
        n_rst = 0;
        request = 0;
        @(negedge clk);
        n_rst = 1;
        check(1, '1, 3, 0);

        // Discard this preparation before M and request the remainder
        // of the last accepted calculation instead.
        prepare = 1;
        kind = 0;
        dividend = 21;
        divisor = 7;
        @(negedge clk);
        prepare = 0;
        request = 0;
        @(negedge clk);
        check(3, '1, 3, 1);
        check(2, 15, 0, 1);
        check(1, '1, 3, 1);
        check(0, 32'h80000000, '1, 1);
        check(2, '1, 1, 1);
        check(3, '1, 32'h80000000, 1);
        check(0, 7, 21, 1);
        check(0, 21, 11, 1);

        // Cover both signs of A - 3D, including a triple above 2^32.
        check(1, '1, 32'h7fffffff, 1);
        check(3, '1, 32'h7fffffff, 1);
        check(0, 62, 21, 1);
        check(2, 62, 21, 1);
        check(0, 63, 21, 1);
        check(2, 63, 21, 1);
        check(1, '1, 32'h40000000, 1);
        check(3, '1, 32'h40000000, 1);
        check(1, '1, 3, 1);

        for (int pair = 0; pair < 8192; pair++) begin
            // Vary the quotient length after the corner cross product.
            a = pair < 100 ? VALUES[pair / 10] : $urandom;
            b = pair < 100 ? VALUES[pair % 10] : $urandom >> pair[4:0];
            for (int op = 0; op < 4; op++) begin
                // Follow each quotient with a remainder on the same operands.
                check({op[0], op[1]}, a, b, op[0] || b == '0);
            end
        end
        @(negedge clk);
        request = 0;
    endtask

    initial begin
        trial(0);
        trial(1);
        $display("PASS forge_divider");
        $finish;
    end
endmodule
