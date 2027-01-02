`include "core_uarch_pkg.vh"

// Expand each cache word after one combinational decode. Check signed
// displacements, integer and FP port selection, fences and reserved words.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_decode_tb
module velocity_decode_tb;
    import core_uarch_pkg::*;
    value_t insn;
    cached_t word;
    decoded_t d;

    velocity_decode dut (.*);
    assign d = expand_word(word, '0, '0, 1'b0, '0, 1'b0);

    task automatic decode(input value_t bits, input reg_id_t a, b, dest);
        insn = bits;
        #1;
        if (d.illegal || d.insn !== bits || {d.rs1, d.rs2, d.rd} !== {a, b, dest}) begin
            $fatal(1, "Instruction %08x expected x%0d,x%0d -> x%0d, got x%0d,x%0d -> x%0d, illegal=%b",
                bits, a, b, dest, d.rs1, d.rs2, d.rd, d.illegal);
        end
    endtask

    initial begin
        decode(32'hfdb1_0193, 2, 0, 3); // addi x3,x2,-37
        assert (d.immediate && d.imm == -37);
        decode(32'h8003_a203, 7, 0, 4); // lw x4,-2048(x7)
        assert (d.memory && !d.store && d.imm == -2048);
        decode(32'h00b1_0ea3, 2, 11, 0); // sb x11,29(x2)
        assert (d.store && d.imm == 29);
        decode(32'hfe41_eae3, 3, 4, 0); // bltu x3,x4,.-12
        assert (d.branch && d.imm == -12);
        decode(32'h0010_00ef, 0, 0, 1); // jal x1,.+2048
        assert (d.jump && !d.indirect && d.imm == 2048);
        decode(32'h1403_a22f, 7, 0, 4); // lr.w.aq x4,(x7)
        assert (d.lr && d.imm == 0);
        decode(32'h033b_242f, 22, 19, 8); // amoadd.w.rl x8,x19,(x22)
        assert (d.amo && d.store && d.imm == 0);

        decode(32'h82c4_0243, 0, 0, 0); // fmadd.d f4,f8,f12,f16,rne
        assert (d.arithmetic && d.reads_frs1 && d.reads_frs2 && d.reads_frs3 && d.writes_frd);
        decode(32'hff82_b207, 5, 0, 0); // fld f4,-8(x5)
        assert (d.memory && d.writes_frd && d.imm == -8);
        decode(32'h0023_a227, 7, 0, 0); // fsw f2,4(x7)
        assert (d.store && d.reads_frs2 && d.imm == 4);
        decode(32'he005_92d3, 0, 0, 5); // fclass.s x5,f11
        assert (d.reads_frs1 && !d.reads_frs2 && d.fp_integer);
        decode(32'h3004_62f3, 0, 0, 5); // csrrsi x5,mstatus,8
        assert (d.csr);

        decode(32'h0120_000f, 0, 0, 0); // fence w,r
        assert (d.barrier);
        decode(32'h0000_100f, 0, 0, 0); // fence.i
        assert (d.fence_i);
        decode(32'h0e31_7233, 2, 3, 4); // czero.nez x4,x2,x3
        assert (d.op == CZERO_NEZ);
        decode(32'h6879_d293, 19, 0, 5); // brev8 x5,x19
        assert (d.op == BREV8);
        decode(32'h2048_6333, 16, 4, 6); // sh3add x6,x16,x4
        assert (d.op == SH3ADD);

        insn = '0; // permanently illegal instruction
        #1;
        assert (d.illegal);
        insn = '1; // permanently illegal instruction
        #1;
        assert (d.illegal);
        $display("PASS velocity_decode_tb");
        $finish;
    end
endmodule
