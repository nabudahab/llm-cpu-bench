`timescale 1ns/1ps
`include "core_uarch_pkg.vh"

// Combinational alu driven with every operation that the decoder requests. Stimulus:
// all pairs of corner operands, shift amounts of 0 to 31 on random values, and random
// operands with equal pairs mixed in. Reference functions named after the instructions
// give result. Checks: result; quick for sums, extensions and the plain and inverted
// logic operations; equal and less, which follow op.is_unsigned in every operation.
// Run: make sim source/core_tiles/vela/core.toml BENCH=alu_tb
module alu_tb;
    import core_uarch_pkg::*;

    typedef enum int {
        ADD, SUB, SH1ADD, SH2ADD, SH3ADD,
        AND, OR, XOR, ANDN, ORN, XNOR,
        BSET, BCLR, BINV, BEXT,
        MIN, MINU, MAX, MAXU,
        SLL, SRL, SRA, ROL, ROR,
        SLT, SLTU,
        SEXT_B, SEXT_H, ZEXT_H, REV8, ORC_B
    } instruction_t;
    localparam int INSTRUCTIONS = 32'(ORC_B) + 1;

    localparam int CORNER_COUNT = 14;
    localparam logic [31:0] CORNERS [CORNER_COUNT] = '{
        32'h00000000, 32'h00000001, 32'hffffffff, 32'h80000000, 32'h7fffffff, 32'h80000001, 32'hfffffffe,
        32'h0000001f, 32'h00000020, 32'h00000080, 32'h00008000, 32'h00ff0100, 32'h00010000, 32'h55aa3cc3
    };

    alu_op_t op;
    logic [31:0] a;
    logic [31:0] b;
    logic [31:0] result;
    logic [31:0] quick;
    logic equal;
    logic less;

    alu DUT (.op(op), .a(a), .b(b), .result(result), .quick(quick), .equal(equal), .less(less));

    // Control fields as the decoder sets them: group, is_slt, fn, sub, is_unsigned.
    function automatic alu_op_t control(input instruction_t instruction);
        case (instruction)
            ADD: begin
                return '{ALU_ADD, 1'b0, 3'd0, 1'b0, 1'b0};
            end

            SUB: begin
                return '{ALU_ADD, 1'b0, 3'd0, 1'b1, 1'b0};
            end

            SH1ADD: begin
                return '{ALU_ADD, 1'b0, 3'd1, 1'b0, 1'b0};
            end

            SH2ADD: begin
                return '{ALU_ADD, 1'b0, 3'd2, 1'b0, 1'b0};
            end

            SH3ADD: begin
                return '{ALU_ADD, 1'b0, 3'd3, 1'b0, 1'b0};
            end

            XOR: begin
                return '{ALU_LOGIC, 1'b0, 3'd0, 1'b0, 1'b0};
            end

            OR: begin
                return '{ALU_LOGIC, 1'b0, 3'd1, 1'b0, 1'b0};
            end

            AND: begin
                return '{ALU_LOGIC, 1'b0, 3'd2, 1'b0, 1'b0};
            end

            XNOR: begin
                return '{ALU_LOGIC, 1'b0, 3'd0, 1'b1, 1'b0};
            end

            ORN: begin
                return '{ALU_LOGIC, 1'b0, 3'd1, 1'b1, 1'b0};
            end

            ANDN: begin
                return '{ALU_LOGIC, 1'b0, 3'd2, 1'b1, 1'b0};
            end

            BINV: begin
                return '{ALU_LOGIC, 1'b0, 3'd4, 1'b0, 1'b0};
            end

            BSET: begin
                return '{ALU_LOGIC, 1'b0, 3'd5, 1'b0, 1'b0};
            end

            BCLR: begin
                return '{ALU_LOGIC, 1'b0, 3'd6, 1'b1, 1'b0};
            end

            MIN: begin
                return '{ALU_LOGIC, 1'b0, 3'd3, 1'b0, 1'b0};
            end

            MINU: begin
                return '{ALU_LOGIC, 1'b0, 3'd3, 1'b0, 1'b1};
            end

            MAX: begin
                return '{ALU_LOGIC, 1'b0, 3'd7, 1'b0, 1'b0};
            end

            MAXU: begin
                return '{ALU_LOGIC, 1'b0, 3'd7, 1'b0, 1'b1};
            end

            SRL: begin
                return '{ALU_SHIFT, 1'b0, 3'd0, 1'b0, 1'b0};
            end

            SLL: begin
                return '{ALU_SHIFT, 1'b0, 3'd1, 1'b0, 1'b0};
            end

            ROR: begin
                return '{ALU_SHIFT, 1'b0, 3'd2, 1'b0, 1'b0};
            end

            ROL: begin
                return '{ALU_SHIFT, 1'b0, 3'd3, 1'b0, 1'b0};
            end

            SRA: begin
                return '{ALU_SHIFT, 1'b0, 3'd4, 1'b0, 1'b0};
            end

            BEXT: begin
                return '{ALU_SHIFT, 1'b0, 3'd6, 1'b0, 1'b0};
            end

            SLT: begin
                return '{ALU_OTHER, 1'b1, 3'd0, 1'b0, 1'b0};
            end

            SLTU: begin
                return '{ALU_OTHER, 1'b1, 3'd0, 1'b0, 1'b1};
            end

            SEXT_B: begin
                return '{ALU_OTHER, 1'b0, 3'd0, 1'b0, 1'b0};
            end

            SEXT_H: begin
                return '{ALU_OTHER, 1'b0, 3'd1, 1'b0, 1'b0};
            end

            ZEXT_H: begin
                return '{ALU_OTHER, 1'b0, 3'd2, 1'b0, 1'b0};
            end

            REV8: begin
                return '{ALU_OTHER, 1'b0, 3'd3, 1'b0, 1'b0};
            end

            default: begin // ORC_B
                return '{ALU_OTHER, 1'b0, 3'd4, 1'b0, 1'b0};
            end
        endcase
    endfunction

    // The core bypasses quick only for these instructions.
    function automatic bit quick_defined(input instruction_t instruction);
        return instruction inside {ADD, SUB, SH1ADD, SH2ADD, SH3ADD, AND, OR, XOR, ANDN, ORN, XNOR,
            SEXT_B, SEXT_H, ZEXT_H, REV8, ORC_B};
    endfunction

    function automatic logic [31:0] reference_result(
        input instruction_t instruction,
        input logic [31:0] x,
        input logic [31:0] y
    );
        int amount;
        int signed signed_x;
        int signed signed_y;
        logic [31:0] value;
        amount = int'(y % 32);
        signed_x = x;
        signed_y = y;
        value = x;
        case (instruction)
            ADD: begin
                return x + y;
            end

            SUB: begin
                return x - y;
            end

            SH1ADD: begin
                return x * 2 + y;
            end

            SH2ADD: begin
                return x * 4 + y;
            end

            SH3ADD: begin
                return x * 8 + y;
            end

            AND: begin
                return x & y;
            end

            OR: begin
                return x | y;
            end

            XOR: begin
                return x ^ y;
            end

            ANDN: begin
                return x & ~y;
            end

            ORN: begin
                return x | ~y;
            end

            XNOR: begin
                return ~(x ^ y);
            end

            BSET: begin
                value[amount] = 1'b1;
                return value;
            end

            BCLR: begin
                value[amount] = 1'b0;
                return value;
            end

            BINV: begin
                value[amount] = !value[amount];
                return value;
            end

            BEXT: begin
                return 32'(x[amount]);
            end

            MIN: begin
                return signed_x < signed_y ? x : y;
            end

            MINU: begin
                return x < y ? x : y;
            end

            MAX: begin
                return signed_x > signed_y ? x : y;
            end

            MAXU: begin
                return x > y ? x : y;
            end

            SLL: begin
                return x << amount;
            end

            SRL: begin
                return x >> amount;
            end

            SRA: begin
                return signed_x >>> amount;
            end

            ROL: begin
                for (int i = 0; i < 32; i++) begin
                    value[(i + amount) % 32] = x[i];
                end
                return value;
            end

            ROR: begin
                for (int i = 0; i < 32; i++) begin
                    value[i] = x[(i + amount) % 32];
                end
                return value;
            end

            SLT: begin
                return 32'(signed_x < signed_y);
            end

            SLTU: begin
                return 32'(x < y);
            end

            SEXT_B: begin
                return 32'(signed'(x[7:0]));
            end

            SEXT_H: begin
                return 32'(signed'(x[15:0]));
            end

            ZEXT_H: begin
                return x % 65536;
            end

            REV8: begin
                for (int i = 0; i < 4; i++) begin
                    value[8*i +: 8] = x[24-8*i +: 8];
                end
                return value;
            end

            default: begin // ORC_B
                for (int i = 0; i < 4; i++) begin
                    value[8*i +: 8] = x[8*i +: 8] != '0 ? 8'hff : 8'h00;
                end
                return value;
            end
        endcase
    endfunction

    task automatic check(input instruction_t instruction, input logic [31:0] x, input logic [31:0] y);
        logic [31:0] expected;
        int signed signed_x;
        int signed signed_y;
        op = control(instruction);
        a = x;
        b = y;
        signed_x = x;
        signed_y = y;
        #1;
        expected = reference_result(instruction, x, y);
        assert (result === expected)
            else begin
                $fatal(1, "%s a %h b %h: result %h, expected %h", instruction.name(), x, y, result, expected);
            end
        assert (!quick_defined(instruction) || quick === expected)
            else begin
                $fatal(1, "%s a %h b %h: quick %h, expected %h", instruction.name(), x, y, quick, expected);
            end
        assert (equal === (x == y) && less === (op.is_unsigned ? x < y : signed_x < signed_y))
            else begin
                $fatal(1, "%s a %h b %h: equal %b less %b", instruction.name(), x, y, equal, less);
            end
    endtask

    initial begin
        logic [31:0] x;
        logic [31:0] y;
        for (int instruction = 0; instruction < INSTRUCTIONS; instruction++) begin
            for (int i = 0; i < CORNER_COUNT; i++) begin
                for (int j = 0; j < CORNER_COUNT; j++) begin
                    check(instruction_t'(instruction), CORNERS[i], CORNERS[j]);
                end
            end
            for (int amount = 0; amount < 32; amount++) begin
                repeat (4) begin
                    check(instruction_t'(instruction), $urandom, {27'($urandom), 5'(amount)});
                end
                check(instruction_t'(instruction), 32'd1 << amount, $urandom);
                check(instruction_t'(instruction), $urandom, 32'd1 << amount);
            end
            repeat (10000) begin
                x = $urandom;
                y = $urandom_range(7) == 0 ? x ^ 32'($urandom_range(1)) : $urandom;
                check(instruction_t'(instruction), x, y);
            end
        end
        $display("PASS: alu_tb");
        $finish;
    end
endmodule
