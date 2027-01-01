`timescale 1ns/1ps
`include "core_uarch_pkg.vh"

// Direct operands exercise all three lane types with 32 shift counts and bit positions,
// permutations, sign boundaries and wraparound. Check shifts and rotations against
// independent word expressions, including operands with high count bits.
// Run: make sim configs/forge.toml BENCH=forge_alu_tb
module forge_alu_tb;
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    operation_t op;
    word_t a;
    word_t b;
    word_t value;
    word_t [1:0] primary;
    word_t auxiliary;
    word_t tail_value;

    assign value = primary[0] | primary[1];
    forge_alu dut (.op, .a, .b, .shift_count(b[4:0]), .value(primary));
    forge_alu #(.PRIMARY(1'b0)) small_lane (.op, .a, .b, .shift_count(b[4:0]), .value(auxiliary));
    forge_alu #(.PRIMARY(1'b0), .TAIL(1'b1)) tail_lane (
        .op, .a, .b, .shift_count(b[4:0]), .value(tail_value)
    );

    task automatic check(input operation_t kind, input word_t expected);
        op = kind;
        #1;
        assert (primary[0] == 0 || primary[1] == 0)
        else begin
            $fatal(1, "%s drives both result words, %h and %h", kind.name(), primary[0], primary[1]);
        end
        assert (value === expected)
        else begin
            $fatal(1, "%s(%h,%h) expected %h, got %h", kind.name(), a, b, expected, value);
        end
        if (auxiliary_alu(kind, 1'b1)) begin
            assert (auxiliary === expected)
            else begin
                $fatal(1, "Auxiliary %s(%h,%h) expected %h, got %h", kind.name(), a, b, expected, auxiliary);
            end
        end
        if (tail_alu(kind, 1'b1)) begin
            assert (tail_value === expected)
            else begin
                $fatal(1, "Tail %s(%h,%h) expected %h, got %h", kind.name(), a, b, expected, tail_value);
            end
        end
    endtask

    initial begin
        for (int bit_index = 0; bit_index < 32; bit_index++) begin
            for (int trial = 0; trial < 8; trial++) begin
                word_t bit_mask;
                word_t filled;
                word_t reverse;
                word_t interleave;
                word_t separate;
                bit_mask = 32'b1 << bit_index;
                // Exercise zero, one-hot, all ones and non-symmetric patterns.
                case (trial)
                    0: begin
                        a = 0;
                    end

                    1: begin
                        a = bit_mask;
                    end

                    2: begin
                        a = '1;
                    end

                    default: begin
                        a = $urandom;
                    end
                endcase
                b = trial < 4 ? bit_index : 32'hffffffe0 | bit_index;
                check(OP_ADD, a + b);
                check(OP_SUB, a - b);
                check(OP_SLL, a << bit_index);
                check(OP_SRL, a >> bit_index);
                check(OP_SRA, $signed(a) >>> bit_index);
                check(OP_ROL, (a << bit_index) | (a >> (32-bit_index)));
                check(OP_ROR, (a >> bit_index) | (a << (32-bit_index)));
                check(OP_BSET, a | bit_mask);
                check(OP_BCLR, a & ~bit_mask);
                check(OP_BINV, a ^ bit_mask);
                check(OP_BEXT, 32'(a[bit_index]));
                check(OP_SH1ADD, a * 2 + b);
                check(OP_SH2ADD, a * 4 + b);
                check(OP_SH3ADD, a * 8 + b);
                check(OP_CZEQ, b == 0 ? '0 : a);
                check(OP_CZNE, b != 0 ? '0 : a);
                check(OP_XOR, a ^ b);
                check(OP_AND, a & b);
                check(OP_OR, a | b);
                check(OP_XNOR, ~(a ^ b));
                check(OP_ANDN, a & ~b);
                check(OP_ORN, a | ~b);
                check(OP_SEXTB, {{24{a[7]}}, a[7:0]});
                check(OP_SEXTH, {{16{a[15]}}, a[15:0]});
                check(OP_ZEXTH, 32'(a[15:0]));
                check(OP_PACK, (a & 32'hffff) | (b << 16));
                check(OP_PACKH, (a & 32'hff) | ((b & 32'hff) << 8));
                for (int i = 0; i < 32; i++) begin
                    reverse[(i/8)*8 + 7-i%8] = a[i];
                    interleave[2*(i%16) + i/16] = a[i];
                    separate[i/2 + 16*(i%2)] = a[i];
                end
                check(OP_BREV8, reverse);
                check(OP_ZIP, interleave);
                check(OP_UNZIP, separate);
                check(OP_SLT, 32'($signed(a) < $signed(b)));
                check(OP_SLTU, 32'(a < b));
                check(OP_MIN, $signed(a) < $signed(b) ? a : b);
                check(OP_MAX, $signed(a) > $signed(b) ? a : b);
                check(OP_MINU, a < b ? a : b);
                check(OP_MAXU, a > b ? a : b);
                check(OP_REV8, {a[7:0], a[15:8], a[23:16], a[31:24]});
                for (int i = 0; i < 4; i++) begin
                    filled[i*8 +: 8] = a[i*8 +: 8] == 0 ? 8'h00 : 8'hff;
                end
                check(OP_ORCB, filled);
            end
        end
        $display("PASS forge_alu");
        $finish;
    end
endmodule
