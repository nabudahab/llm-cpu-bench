// Results of ordinary instructions, each computed from an earlier one so that
// it needs a bypass. Run: make sim configs/tandem.toml BENCH=core_tile_tb.sv

    logic clk = 1'b0;
    logic n_rst = 1'b0;
    bit done = 1'b0;
    logic stored;
    logic [3:0] stored_offset;
    logic [31:0] stored_data;
    logic halted;
    logic flushed;
    int received = 0;
    always #5 clk = ~clk;
    core_tile_env environment (
        .clk(clk), .n_rst(n_rst), .soft_irq(1'b0), .timer_irq(1'b0), .external_irq(1'b0), .stored(stored),
        .stored_offset(stored_offset), .stored_data(stored_data), .halted(halted), .flushed(flushed)
    );

    localparam int WORDS = 92;
    localparam logic [31:0] PROGRAM_WORDS [WORDS] = '{
        32'h40000fb7, //   0: lui x31,0x40000
        32'h80001f37, //   4: lui x30,0x80001
        32'h89abd2b7, //   8: lui x5,0x89abd
        32'hdef28293, //   c: addi x5,x5,-529
        32'h005f2023, //  10: sw x5,0(x30)
        32'h001f0303, //  14: lb x6,1(x30)
        32'h002f5383, //  18: lhu x7,2(x30)
        32'h000f2403, //  1c: lw x8,0(x30)
        32'h00140493, //  20: addi x9,x8,1
        32'h00648533, //  24: add x10,x9,x6
        32'h00afa023, //  28: sw x10,0(x31)
        32'h007fa023, //  2c: sw x7,0(x31)
        32'h000f2583, //  30: lw x11,0(x30)
        32'h00258593, //  34: addi x11,x11,2
        32'h00bf02a3, //  38: sb x11,5(x30)
        32'h004f2603, //  3c: lw x12,4(x30)
        32'h00865613, //  40: srli x12,x12,0x8
        32'h0ff67613, //  44: andi x12,x12,255
        32'h00cfa023, //  48: sw x12,0(x31)
        32'hff900693, //  4c: addi x13,x0,-7
        32'h02d29733, //  50: mulh x14,x5,x13
        32'h02d287b3, //  54: mul x15,x5,x13
        32'h00f74733, //  58: xor x14,x14,x15
        32'h00efa023, //  5c: sw x14,0(x31)
        32'h00300813, //  60: addi x16,x0,3
        32'h0306c8b3, //  64: div x17,x13,x16
        32'h0306e933, //  68: rem x18,x13,x16
        32'h2128c8b3, //  6c: sh2add x17,x17,x18
        32'h011fa023, //  70: sw x17,0(x31)
        32'h0b06e9b3, //  74: max x19,x13,x16
        32'h0b06fa33, //  78: maxu x20,x13,x16
        32'h0e0a5a33, //  7c: czero.eqz x20,x20,x0
        32'h014989b3, //  80: add x19,x19,x20
        32'h60081a13, //  84: clz x20,x16
        32'h013fa023, //  88: sw x19,0(x31)
        32'h014fa023, //  8c: sw x20,0(x31)
        32'h00000a93, //  90: addi x21,x0,0
        32'h00a00b13, //  94: addi x22,x0,10
        32'h016f2823, //  98: sw x22,16(x30)
        32'h010f2b83, //  9c: lw x23,16(x30)
        32'hfffb8b93, //  a0: addi x23,x23,-1
        32'h017a8ab3, //  a4: add x21,x21,x23
        32'h017f2823, //  a8: sw x23,16(x30)
        32'hfe0b98e3, //  ac: bne x23,x0,8000009c
        32'h015fa023, //  b0: sw x21,0(x31)
        32'h00100c13, //  b4: addi x24,x0,1
        32'h00002cb7, //  b8: lui x25,0x2
        32'h300ca073, //  bc: csrrs x0,mstatus,x25
        32'hd20c00d3, //  c0: fcvt.d.w f1,x24
        32'h00300c13, //  c4: addi x24,x0,3
        32'hd20c0153, //  c8: fcvt.d.w f2,x24
        32'h122171d3, //  cc: fmul.d f3,f2,f2
        32'h5a01f253, //  d0: fsqrt.d f4,f3
        32'h0a2272c3, //  d4: fmadd.d f5,f4,f2,f1
        32'h005f3427, //  d8: fsd f5,8(x30)
        32'h008f3307, //  dc: fld f6,8(x30)
        32'ha2331d53, //  e0: flt.d x26,f6,f3
        32'hc2031dd3, //  e4: fcvt.w.d x27,f6,rtz
        32'h01afa023, //  e8: sw x26,0(x31)
        32'h01bfa023, //  ec: sw x27,0(x31)
        32'h018000ef, //  f0: jal x1,80000108
        32'h01cfa023, //  f4: sw x28,0(x31)
        32'h04000293, //  f8: addi x5,x0,64
        32'h000280e7, //  fc: jalr x1,0(x5)
        32'h01cfa023, // 100: sw x28,0(x31)
        32'h00c0006f, // 104: jal x0,80000110
        32'h05500e13, // 108: addi x28,x0,85
        32'h00008067, // 10c: jalr x0,0(x1)
        32'h00000297, // 110: auipc x5,0x0
        32'h01828293, // 114: addi x5,x5,24
        32'h00901337, // 118: lui x6,0x901
        32'he9330313, // 11c: addi x6,x6,-365
        32'h0062a023, // 120: sw x6,0(x5)
        32'h0000100f, // 124: fence.i
        32'h00100e93, // 128: addi x29,x0,1
        32'h01dfa023, // 12c: sw x29,0(x31)
        32'h00500313, // 130: addi x6,x0,5
        32'h020f0393, // 134: addi x7,x30,32
        32'h0063a023, // 138: sw x6,0(x7)
        32'h0063a42f, // 13c: amoadd.w x8,x6,(x7)
        32'h1003a4af, // 140: lr.w x9,(x7)
        32'h1883a52f, // 144: sc.w x10,x8,(x7)
        32'h1883a5af, // 148: sc.w x11,x8,(x7)
        32'h0003a603, // 14c: lw x12,0(x7)
        32'h2084a4b3, // 150: sh1add x9,x9,x8
        32'h009fa023, // 154: sw x9,0(x31)
        32'h00afa023, // 158: sw x10,0(x31)
        32'h00bfa023, // 15c: sw x11,0(x31)
        32'h00cfa023, // 160: sw x12,0(x31)
        32'h0ff0000f, // 164: fence iorw,iorw
        32'h000fa223, // 168: sw x0,4(x31)
        32'h0000006f  // 16c: jal x0,8000016c
    };

    localparam int RESULTS = 17;
    localparam logic [31:0] EXPECTED [RESULTS] = '{
        32'h89abcdbd, // (0x89abcdef + 1) + sign-extended byte 0xcd
        32'h000089ab, // upper half, zero-extended
        32'h000000f1, // byte stored from a late result, read back in a word
        32'h3c4d5e74, // both halves of 0x89abcdef * -7, XORed
        32'hfffffff7, // -7 / 3 * 4 + -7 % 3
        32'd3, // max(-7, 3) + (0 == 0 ? 0 : maxu(-7, 3))
        32'd30, // leading zeros of 3
        32'd45, // 9 + 8 + ... + 0
        32'd0, // 10.0 < 9.0
        32'd10, // sqrt(3.0 * 3.0) * 3.0 + 1.0
        32'h00000055, // set by the called function
        32'h00000056, // incremented in ROM
        32'd9, // from the replaced instruction
        32'd25, // the word after AMOADD, doubled, plus the word before it
        32'd0, // SC after LR
        32'd1, // SC without a reservation
        32'd5 // the first SC's value
    };

    initial begin
        for (int i = 0; i < WORDS; i++) begin
            environment.memory.storage[i/2][32*(i%2)+:32] = PROGRAM_WORDS[i];
        end
        repeat (4) @(negedge clk);
        n_rst = 1'b1;
        repeat (20000) @(negedge clk);
        $fatal(1, "execution: no end after %0d results", received);
    end
    always @(negedge clk) begin
        if (n_rst && stored && !done) begin
            if (stored_offset == 4'd0) begin
                assert (received < RESULTS && stored_data == EXPECTED[received])
                else begin
                    $fatal(1, "execution: result %0d is %08x, expected %08x", received, stored_data, EXPECTED[received]);
                end
                received++;
            end
            else begin
                assert (received == RESULTS)
                else begin
                    $fatal(1, "execution: %0d of %0d results", received, RESULTS);
                end
                done = 1'b1;
            end
        end
    end
