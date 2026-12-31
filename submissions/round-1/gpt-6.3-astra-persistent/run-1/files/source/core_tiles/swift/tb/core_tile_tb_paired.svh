// Swift tile with a combinational instruction target and a synchronous
// one-beat data target with delayed stores. Exercise multiply, load-use,
// signed and unsigned comparisons, carry-less products, division and
// register shifts and bypass across stalls. Check instret after traps.
// A misaligned load after an ALU result checks precise traps and store
// cancellation. Count blocking reads across taken and untaken branches.
// Check illegal floating-point operations on both completion paths and
// halfword branch targets with a just-loaded source. Read and overwrite
// pending arithmetic results, mix latencies and check flag visibility.
// Write and read both RAM words, cross a beat and repeat at a device.
// Run: make sim configs/swift.toml BENCH=core_tile_tb.sv
    bit done = 0;
    logic clk = 0;
    logic n_rst = 0;
    logic halted;
    logic flushed;
    cache_fabric_if cache_bus();
    coherent_bus_if coherent();
    datapath_report_if #(.LANES(3)) report();
    word_t code[512];
    logic [63:0] data;
    logic selected;
    logic waiting = 0;
    int writes = 0;
    int blocking_reads = 0;
    int pairs = 0;
    int triples = 0;
    int retired = 0;
    int traps = 0;
    word_t answer = 0;
    word_t expected_mtval;
    word_t expected_cause;
    word_t expected_pc;

    always #5 clk = !clk;

    core_tile #(.HART_ID(3)) dut (
        .clk(clk), .n_rst(n_rst), .soft_irq(1'b0), .timer_irq(1'b0), .external_irq(1'b0),
        .cache_bus(cache_bus), .coherent(coherent), .report(report), .halted(halted), .flushed(flushed)
    );

    assign cache_bus.instruction_data = {code[{cache_bus.instruction_address[10:3], 1'b1}],
        code[{cache_bus.instruction_address[10:3], 1'b0}]};
    assign cache_bus.instruction_wait = 1'b0;
    assign cache_bus.instruction_error = 1'b0;
    assign cache_bus.data_wait = 1'b0;
    assign cache_bus.data_error = cache_bus.data_address != 0;
    assign cache_bus.data_read_data = 64'd13; // addend for the final check
    // Address selection has one cycle of latency. Forward the most
    // recent completed store, including a write on the sampling edge.
    assign coherent.parallel_reply = '{grant: waiting, data: selected ? data : 64'b0, default: '0};

    always_ff @(posedge clk) begin
        selected <= coherent.lookahead_address[31:3] == 29'h1000_0000; // beat at 0x80000000
        if (cache_bus.data_read) begin
            blocking_reads <= blocking_reads + 1;
        end
        // Backpressure holds the younger load while older results drain.
        waiting <= coherent.parallel_request.valid && !waiting;
        if (waiting) begin
            if (!coherent.parallel_request.valid ||
                    coherent.parallel_request.address[31:3] != 29'h1000_0000 ||
                    !(coherent.parallel_request.lanes inside {8'h0f, 8'hf0, 8'hff})) begin
                $fatal(1, "Lost or malformed store %h", coherent.parallel_request);
            end
            if (coherent.parallel_request.lanes[0]) begin
                data[31:0] <= coherent.parallel_request.data[31:0];
            end
            if (coherent.parallel_request.lanes[4]) begin
                data[63:32] <= coherent.parallel_request.data[63:32];
            end
            writes <= writes + (coherent.parallel_request.lanes == 8'hff ? 2 : 1);
        end
    end

    initial begin
        code[0] = 32'h00700293; // li t0,7
        code[1] = 32'h00b00313; // li t1,11
        code[2] = 32'h025303b3; // mul t2,t1,t0
        code[3] = 32'h80000e37; // lui t3,0x80000
        code[4] = 32'h007e2023; // sw t2,0(t3)
        code[5] = 32'h000e2e83; // lw t4,0(t3)
        code[6] = 32'h405e8f33; // sub t5,t4,t0
        code[7] = 32'h025f5fb3; // divu t6,t5,t0
        code[8] = 32'hffff8f93; // addi t6,t6,-1
        code[9] = 32'hfe0f9ee3; // bnez t6,-4
        code[10] = 32'hf14025f3; // csrr a1,mhartid
        code[11] = 32'h00bf0533; // add a0,t5,a1
        code[12] = 32'h06000293; // li t0,96 (handler at word 24)
        code[13] = 32'h30529073; // csrw mtvec,t0
        code[14] = 32'h00850513; // addi a0,a0,8
        code[15] = 32'h00ae2023; // sw a0,0(t3)
        code[16] = 32'hffd50513; // addi a0,a0,-3
        code[17] = 32'h000e2503; // lw a0,0(t3)
        code[18] = 32'h00250513; // addi a0,a0,2
        code[19] = 32'h001e2503; // lw a0,1(t3) faults after the add
        code[20] = 32'h006e2023; // sw t1,0(t3) must be squashed
        code[24] = 32'h34102373; // csrr t1,mepc
        code[25] = 32'h343023f3; // csrr t2,mtval
        code[26] = 32'h342025f3; // csrr a1,mcause
        code[27] = 32'h00b50533; // add a0,a0,a1
        code[28] = 32'h03430313; // addi t1,t1,52 (resume at word 32)
        code[29] = 32'h34131073; // csrw mepc,t1
        code[30] = 32'h30200073; // mret

        // The comparison must see the younger write to t5 even when
        // the load issues alongside the immediate that precedes it.
        code[32] = 32'h05100e93; // li t4,81
        code[33] = 32'h00600313; // li t1,6
        code[34] = 32'hfff00f13; // li t5,-1
        code[35] = 32'h000e2f03; // lw t5,0(t3)
        code[36] = 32'h01df1863; // bne t5,t4,+16
        code[37] = 32'hfff30313; // addi t1,t1,-1
        code[38] = 32'hfe0318e3; // bnez t1,-16
        code[39] = 32'h0080006f; // j +8
        code[40] = 32'h00100073; // ebreak

        // Compute 15 through both ALU lanes. The store can hold one
        // consumer in memory while its producer leaves response.
        code[41] = 32'h00500293; // li t0,5
        code[42] = 32'h01d282b3; // add t0,t0,t4
        code[43] = 32'h41e28333; // sub t1,t0,t5
        code[44] = 32'h006303b3; // add t2,t1,t1
        code[45] = 32'h00139393; // slli t2,t2,1
        code[46] = 32'h01de2023; // sw t4,0(t3)
        code[47] = 32'h406383b3; // sub t2,t2,t1
        code[48] = 32'h000e2303; // lw t1,0(t3)
        code[49] = 32'h007342b3; // xor t0,t1,t2
        code[50] = 32'h005e2023; // sw t0,0(t3)
        code[51] = 32'h000e2303; // lw t1,0(t3)
        code[52] = 32'h006282b3; // add t0,t0,t1
        code[53] = 32'h40a28533; // sub a0,t0,a0
        // The loads at 55 and 59 lie on a wrong path. Only word 61
        // can consume the blocking read target.
        code[54] = 32'h00630463; // beq t1,t1,+8
        code[55] = 32'h00002503; // lw a0,0(zero)
        code[56] = 32'h00631c63; // bne t1,t1,+24
        code[57] = 32'h000e2f03; // lw t5,0(t3)
        code[58] = 32'h006f0463; // beq t5,t1,+8
        code[59] = 32'h001e2f03; // lw t5,1(t3)
        code[60] = 32'h006f1663; // bne t5,t1,+12
        code[61] = 32'h00002383; // lw t2,0(zero)
        code[62] = 32'h00750533; // add a0,a0,t2

        // Cancel each address offset in the following access. Products
        // after the waiting store exercise simultaneous source hazards.
        code[63] = 32'h00c00593; // li a1,12
        code[64] = 32'h00700613; // li a2,7
        code[65] = 32'h004e0f93; // addi t6,t3,4
        code[66] = 32'hffcfaf83; // lw t6,-4(t6)
        code[67] = 32'h008e0f13; // addi t5,t3,8
        code[68] = 32'hffff2c23; // sw t6,-8(t5)
        code[69] = 32'h02c58eb3; // mul t4,a1,a2
        code[70] = 32'h02cf82b3; // mul t0,t6,a2
        code[71] = 32'h02b58333; // mul t1,a1,a1
        code[72] = 32'h006282b3; // add t0,t0,t1
        code[73] = 32'h01d282b3; // add t0,t0,t4
        code[74] = 32'h00550533; // add a0,a0,t0

        // Enable FS, then use a reserved dynamic rounding mode. The
        // handler advances by 13 words and adds each cause to a0.
        code[75] = 32'h000023b7; // lui t2,0x2
        code[76] = 32'h3003a073; // csrs mstatus,t2
        code[77] = 32'h0022d073; // fsrmi 5
        code[78] = 32'h0220f053; // fadd.d ft0,ft1,ft2,dyn
        code[79] = 32'h00ce2023; // sw a2,0(t3) must be squashed
        code[91] = 32'h00205073; // fsrmi 0
        code[92] = 32'hf00600d3; // fmv.w.x ft1,a2
        code[93] = 32'h0010f153; // fadd.s ft2,ft1,ft1,dyn
        code[94] = 32'he00103d3; // fmv.x.w t2,ft2
        code[95] = 32'h00750533; // add a0,a0,t2
        code[96] = 32'he2008553; // fmv.x.d a0,ft1 is illegal on RV32
        code[97] = 32'h00950513; // addi a0,a0,9 must be squashed

        // The first branch falls through. The second should fault even
        // though the value of t5 before the load would make it fall through.
        code[109] = 32'h05e00693; // li a3,94
        code[110] = 32'h000e2f03; // lw t5,0(t3)
        code[111] = 32'h00df1163; // bne t5,a3,+2
        code[112] = 32'h00000f13; // li t5,0
        code[113] = 32'h000e2f03; // lw t5,0(t3)
        code[114] = 32'h00df0163; // beq t5,a3,+2
        code[115] = 32'h00ae2023; // sw a0,0(t3) must be squashed

        // Three independent operations feed the fused operation. Its
        // result passes through a stalled store and a load as 7.0.
        code[127] = 32'h3f8002b7; // lui t0,0x3f800
        code[128] = 32'h40000337; // lui t1,0x40000
        code[129] = 32'h408003b7; // lui t2,0x40800
        code[130] = 32'hf0028053; // fmv.w.x ft0,t0
        code[131] = 32'hf00300d3; // fmv.w.x ft1,t1
        code[132] = 32'hf0038153; // fmv.w.x ft2,t2
        code[133] = 32'h10100253; // fmul.s ft4,ft0,ft1,rne
        code[134] = 32'h081102d3; // fsub.s ft5,ft2,ft1,rne
        code[135] = 32'h00100353; // fadd.s ft6,ft0,ft1,rne
        code[136] = 32'h305203c3; // fmadd.s ft7,ft4,ft5,ft6,rne
        code[137] = 32'h007e2027; // fsw ft7,0(t3)
        code[138] = 32'h000e2e07; // flw ft8,0(t3)
        code[139] = 32'hc00e17d3; // fcvt.w.s a5,ft8,rtz
        code[140] = 32'h00f50533; // add a0,a0,a5

        // The load overwrites a pending sum. The multiply needs
        // the loaded value, so its result is 14.0.
        code[141] = 32'h000102d3; // fadd.s ft5,ft2,ft0,rne
        code[142] = 32'h000e2287; // flw ft5,0(t3)
        code[143] = 32'h10128ed3; // fmul.s ft9,ft5,ft1,rne
        code[144] = 32'hc00e97d3; // fcvt.w.s a5,ft9,rtz
        code[145] = 32'h00f50533; // add a0,a0,a5

        // One plus half a unit in the last place rounds to one.
        // The CSR read must see the inexact flag.
        code[146] = 32'h338002b7; // lui t0,0x33800
        code[147] = 32'hf00281d3; // fmv.w.x ft3,t0
        code[148] = 32'h00105073; // fsflagsi 0
        code[149] = 32'h00300f53; // fadd.s ft10,ft0,ft3,rne
        code[150] = 32'h00102ff3; // frflags t6
        code[151] = 32'h01f50533; // add a0,a0,t6
        code[152] = 32'h00105073; // fsflagsi 0

        // An immediate write after a pending result must win.
        code[153] = 32'h00208053; // fadd.s ft0,ft1,ft2,rne
        code[154] = 32'hf0000053; // fmv.w.x ft0,zero
        code[155] = 32'h11e00253; // fmul.s ft4,ft0,ft10,rne
        code[156] = 32'he0020fd3; // fmv.x.w t6,ft4
        code[157] = 32'h01f50533; // add a0,a0,t6

        // Cancel the negative base offset with a scaled index. Both
        // loads must read 17, including the one after a linked add.
        code[158] = 32'h01100293; // li t0,17
        code[159] = 32'h005e2023; // sw t0,0(t3)
        code[160] = 32'hff8e0313; // addi t1,t3,-8
        code[161] = 32'h00100393; // li t2,1
        code[162] = 32'h2063eeb3; // sh3add t4,t2,t1
        code[163] = 32'h000ea783; // lw a5,0(t4)
        code[164] = 32'h00f50533; // add a0,a0,a5
        code[165] = 32'hffce0313; // addi t1,t3,-4
        code[166] = 32'h2063ceb3; // sh2add t4,t2,t1
        code[167] = 32'h000ea803; // lw a6,0(t4)

        // A store after a dependent shift and a store after a load
        // must both forward 34 and keep it under backpressure.
        code[168] = 32'h00181813; // slli a6,a6,1
        code[169] = 32'h010e2023; // sw a6,0(t3)
        code[170] = 32'h00100793; // li a5,1
        code[171] = 32'h000e2783; // lw a5,0(t3)
        code[172] = 32'h00fe2023; // sw a5,0(t3)
        code[173] = 32'h000e2783; // lw a5,0(t3)
        code[174] = 32'h00f50533; // add a0,a0,a5
        code[175] = 32'hffee0313; // addi t1,t3,-2
        code[176] = 32'h2063aeb3; // sh1add t4,t2,t1
        code[177] = 32'h010ea023; // sw a6,0(t4)

        // The three high products are 0, -1 and 0x7fffffff. After
        // subtracting 0x80000000 the combined adjustment is -2.
        code[178] = 32'hfff00293; // li t0,-1
        code[179] = 32'h80000337; // lui t1,0x80000
        code[180] = 32'h02629833; // mulh a6,t0,t1
        code[181] = 32'h0262a8b3; // mulhsu a7,t0,t1
        code[182] = 32'h01180eb3; // add t4,a6,a7
        code[183] = 32'h02533833; // mulhu a6,t1,t0
        code[184] = 32'h010e8eb3; // add t4,t4,a6
        code[185] = 32'h406e8eb3; // sub t4,t4,t1
        code[186] = 32'h01d50533; // add a0,a0,t4

        // Each warm loop offers three long products followed by two
        // shorter sums or products that would finish on occupied edges.
        // Convert all the live results and overwrite a pending double
        // with a single before reading the low bits back.
        code[187] = 32'h00300293; // li t0,3
        code[188] = 32'hd20280d3; // fcvt.d.w ft1,t0
        code[189] = 32'h00400293; // li t0,4
        code[190] = 32'hd2028153; // fcvt.d.w ft2,t0
        code[191] = 32'h00500293; // li t0,5
        code[192] = 32'hd00281d3; // fcvt.s.w ft3,t0,rne
        code[193] = 32'h00300f13; // li t5,3
        code[194] = 32'h12208253; // fmul.d ft4,ft1,ft2,rne
        code[195] = 32'h0a2082c3; // fmadd.d ft5,ft1,ft2,ft1,rne
        code[196] = 32'h12210353; // fmul.d ft6,ft2,ft2,rne
        code[197] = 32'h022083d3; // fadd.d ft7,ft1,ft2,rne
        code[198] = 32'h10318e53; // fmul.s ft8,ft3,ft3,rne
        code[199] = 32'h2a220ec3; // fmadd.d ft9,ft4,ft2,ft5,rne
        code[200] = 32'h003e0f53; // fadd.s ft10,ft8,ft3,rne
        code[201] = 32'h02638fd3; // fadd.d ft11,ft7,ft6,rne
        code[202] = 32'hc20e92d3; // fcvt.w.d t0,ft9,rtz
        code[203] = 32'hc00f1353; // fcvt.w.s t1,ft10,rtz
        code[204] = 32'hc20f93d3; // fcvt.w.d t2,ft11,rtz
        code[205] = 32'h00550533; // add a0,a0,t0
        code[206] = 32'h00650533; // add a0,a0,t1
        code[207] = 32'h00750533; // add a0,a0,t2
        code[208] = 32'h02208053; // fadd.d ft0,ft1,ft2,rne
        code[209] = 32'hf00f0053; // fmv.w.x ft0,t5
        code[210] = 32'he0000fd3; // fmv.x.w t6,ft0
        code[211] = 32'h01f50533; // add a0,a0,t6
        code[212] = 32'hffff0f13; // addi t5,t5,-1
        code[213] = 32'hfa0f1ae3; // bnez t5,-76

        // Check the sign decision by weighting each minimum and maximum
        // differently. Immediate shifts use the just-computed word.
        code[214] = 32'hff900293; // li t0,-7
        code[215] = 32'h00d00313; // li t1,13
        code[216] = 32'h0a62c3b3; // min t2,t0,t1
        code[217] = 32'h00239593; // slli a1,t2,2
        code[218] = 32'h0a537633; // maxu a2,t1,t0
        code[219] = 32'h40c585b3; // sub a1,a1,a2
        code[220] = 32'h0a62e3b3; // max t2,t0,t1
        code[221] = 32'h00339393; // slli t2,t2,3
        code[222] = 32'h007585b3; // add a1,a1,t2
        code[223] = 32'h0a5353b3; // minu t2,t1,t0
        code[224] = 32'h00439393; // slli t2,t2,4
        code[225] = 32'h007585b3; // add a1,a1,t2
        code[226] = 32'h00b50533; // add a0,a0,a1

        // The product 0x40000003_8000000c has distinct low, high
        // and reversed-alignment slices, with bit 31 set.
        code[227] = 32'h800002b7; // lui t0,0x80000
        code[228] = 32'h00428293; // addi t0,t0,4
        code[229] = 32'h80000337; // lui t1,0x80000
        code[230] = 32'h00330313; // addi t1,t1,3
        code[231] = 32'h0a6293b3; // clmul t2,t0,t1
        code[232] = 32'h0a532e33; // clmulr t3,t1,t0
        code[233] = 32'h0a62beb3; // clmulh t4,t0,t1
        code[234] = 32'h01c3c3b3; // xor t2,t2,t3
        code[235] = 32'h61eede93; // rori t4,t4,30
        code[236] = 32'h00750533; // add a0,a0,t2
        code[237] = 32'h01d50533; // add a0,a0,t4

        // Register distances wrap modulo 32. Chain rotations, shifts
        // and bit operations with the sixth bit set in the distance.
        code[238] = 32'h02300293; // li t0,35
        code[239] = 32'h00d00313; // li t1,13
        code[240] = 32'h005313b3; // sll t2,t1,t0
        code[241] = 32'h4853de33; // bext t3,t2,t0
        code[242] = 32'h485393b3; // bclr t2,t2,t0
        code[243] = 32'h6053d3b3; // ror t2,t2,t0
        code[244] = 32'h685393b3; // binv t2,t2,t0
        code[245] = 32'h285393b3; // bset t2,t2,t0
        code[246] = 32'h605393b3; // rol t2,t2,t0
        code[247] = 32'h407e03b3; // sub t2,t3,t2
        code[248] = 32'h4053d3b3; // sra t2,t2,t0
        code[249] = 32'h0053de33; // srl t3,t2,t0
        code[250] = 32'h605e1eb3; // rol t4,t3,t0
        code[251] = 32'h01d50533; // add a0,a0,t4

        // The shift distance comes from a load, an adjacent ALU and
        // another shift. Folding it to five bits gives 5, 3 and 24.
        code[252] = 32'h80000e37; // lui t3,0x80000
        code[253] = 32'h02500293; // li t0,37
        code[254] = 32'h005e2023; // sw t0,0(t3)
        code[255] = 32'h00300313; // li t1,3
        code[256] = 32'h00800393; // li t2,8
        code[257] = 32'h000e2383; // lw t2,0(t3)
        code[258] = 32'h00731eb3; // sll t4,t1,t2
        code[259] = 32'h01d50533; // add a0,a0,t4
        code[260] = 32'hffe38393; // addi t2,t2,-2
        code[261] = 32'h607edeb3; // ror t4,t4,t2
        code[262] = 32'h01d50533; // add a0,a0,t4
        code[263] = 32'h006313b3; // sll t2,t1,t1
        code[264] = 32'h287013b3; // bset t2,x0,t2
        code[265] = 32'h606393b3; // rol t2,t2,t1
        code[266] = 32'h0183d393; // srli t2,t2,24
        code[267] = 32'h00750533; // add a0,a0,t2

        // Exercise all four extensions after loads. Overwrite a load
        // destination in the same pair and also consume both results.
        code[268] = 32'hffd00293; // li t0,-3
        code[269] = 32'h005e2023; // sw t0,0(t3)
        code[270] = 32'h000e4303; // lbu t1,0(t3)
        code[271] = 32'h60431393; // sext.b t2,t1
        code[272] = 32'h00650533; // add a0,a0,t1
        code[273] = 32'h00750533; // add a0,a0,t2
        code[274] = 32'h000e5303; // lhu t1,0(t3)
        code[275] = 32'h60531313; // sext.h t1,t1
        code[276] = 32'h00650533; // add a0,a0,t1
        code[277] = 32'h00030393; // addi t2,t1,0
        code[278] = 32'h000e0303; // lb t1,0(t3)
        code[279] = 32'h080343b3; // zext.h t2,t1
        code[280] = 32'h00750533; // add a0,a0,t2
        code[281] = 32'h00650533; // add a0,a0,t1
        code[282] = 32'h000e2303; // lw t1,0(t3)
        code[283] = 32'h0ff37313; // andi t1,t1,255
        code[284] = 32'h00650533; // add a0,a0,t1
        code[285] = 32'hfff30313; // addi t1,t1,-1
        code[286] = 32'hc0202e73; // rdinstret t3
        code[287] = 32'h01c50533; // add a0,a0,t3

        // Reverse a pair of stores, read over a WAW, then move the
        // base by a word. The adjacent beat reads as zero.
        code[288] = 32'h02900293; // li t0,41
        code[289] = 32'h06100313; // li t1,97
        code[290] = 32'h80000e37; // lui t3,0x80000
        code[291] = 32'hf1402073; // csrr zero,mhartid
        code[292] = 32'h005e2223; // sw t0,4(t3)
        code[293] = 32'h006e2023; // sw t1,0(t3)
        code[294] = 32'h000e2583; // lw a1,0(t3)
        code[295] = 32'h004e2603; // lw a2,4(t3)
        code[296] = 32'h00b50533; // add a0,a0,a1
        code[297] = 32'h40c50533; // sub a0,a0,a2
        code[298] = 32'h00be2223; // sw a1,4(t3)
        code[299] = 32'h00ce2023; // sw a2,0(t3)
        code[300] = 32'h004e2683; // lw a3,4(t3)
        code[301] = 32'h000e2683; // lw a3,0(t3)
        code[302] = 32'h00d50533; // add a0,a0,a3
        code[303] = 32'h004e0e13; // addi t3,t3,4
        code[304] = 32'h000e2583; // lw a1,0(t3)
        code[305] = 32'h004e2603; // lw a2,4(t3)
        code[306] = 32'h00b50533; // add a0,a0,a1
        code[307] = 32'h00c50533; // add a0,a0,a2
        code[308] = 32'h00002703; // lw a4,0(zero)
        code[309] = 32'h00402783; // lw a5,4(zero)
        code[310] = 32'h00e50533; // add a0,a0,a4
        code[311] = 32'h00f50533; // add a0,a0,a5
        code[312] = 32'h10500073; // wfi
        repeat (4) @(negedge clk);
        n_rst = 1'b1;
        repeat (2000) begin
            @(negedge clk);
            if (report.retired[2].valid) begin
                triples++;
            end
            if (report.retired[1].valid) begin
                pairs++;
            end
            for (int lane = 0; lane < 3; lane++) begin
                if (report.retired[lane].valid) begin
                    if (report.retired[lane].order != 64'(retired)) begin
                        $fatal(1, "Unexpected retirement %0d at %h", retired, report.retired[lane].pc);
                    end
                    if (report.retired[lane].trap) begin
                        expected_cause = trap_causes_pkg::ILLEGAL_INSTRUCTION;
                        case (traps)
                            0: begin
                                expected_pc = 19*4;
                                expected_cause = trap_causes_pkg::LOAD_MISALIGNED;
                                expected_mtval = 32'h8000_0001;
                            end

                            1: begin
                                expected_pc = 78*4;
                                expected_mtval = code[78];
                            end

                            2: begin
                                expected_pc = 96*4;
                                expected_mtval = code[96];
                            end

                            default: begin
                                expected_pc = 114*4;
                                expected_mtval = expected_pc + 2;
                                expected_cause = trap_causes_pkg::INSTRUCTION_MISALIGNED;
                            end
                        endcase
                        traps++;
                        if (report.retired[lane].pc != expected_pc || report.retired[lane].cause != expected_cause ||
                                report.retired[lane].rd_write || report.retired[lane].memory_completed) begin
                            $fatal(1, "Expected trap at %h with cause %h and no side effects",
                                expected_pc, expected_cause);
                        end
                    end
                    if (report.retired[lane].pc == 25*4 && report.retired[lane].rd_value != expected_mtval) begin
                        $fatal(1, "Expected mtval %h, got %h", expected_mtval, report.retired[lane].rd_value);
                    end
                    if (report.retired[lane].pc inside {[158*4:287*4]} && report.retired[lane].memory_completed &&
                            report.retired[lane].memory_address != 32'h8000_0000) begin
                        $fatal(1, "PC %h expected address 0x80000000, got %h",
                            report.retired[lane].pc, report.retired[lane].memory_address);
                    end
                    if (report.retired[lane].rd_write && report.retired[lane].rd == 10) begin
                        answer = report.retired[lane].rd_value;
                    end
                    retired++;
                end
            end
            if (flushed) begin
                // The integer section through word 74 retires 110 words.
                // a0 = 2*(81 XOR 15) - 87 + 13 + 12*7 + 94*7 + 12*12.
                // The next 24 words add two illegal instruction causes
                // and twice the subnormal with bit pattern 7. After
                // 13 words for the branches and handler, 31 words add
                // 7 + 14 + 1 from the arithmetic pipeline. Another 29
                // add 17 + 34 from RAM and -2 from high products.
                // Seven words set up the mixed-precision loop. Each
                // 20-word pass adds 63 + 30 + 23 and the loop counter.
                // The counters total six. Thirteen more words add
                // 4*(-7) - (-7) + 8*13 + 16*13. The eleven Zbc and
                // setup words add 11 + 13. The shifts add -16, then
                // 96 + 12 + 8. Extensions and loads add twice 253,
                // three times -3 and 65533. Instret sees 346 records
                // less four traps. The final 24 words before WFI add
                // 97 - 41 + 41, then 97 + 0 across a beat and 13 + 0
                // from two device reads.
                if (traps != 4) begin
                    $fatal(1, "Expected four traps, got %0d", traps);
                end
                if (blocking_reads != 3) begin
                    $fatal(1, "Expected three blocking reads, saw %0d", blocking_reads);
                end
                if (!halted || retired != 373 || pairs == 0 || triples == 0 || answer != 68437 || writes != 16) begin
                    $fatal(1, "retired=%0d pairs=%0d triples=%0d a0=%0d writes=%0d",
                        retired, pairs, triples, answer, writes);
                end
                done = 1;
                break;
            end
        end
        if (!done) begin
            $fatal(1, "Tile timeout after %0d retirements", retired);
        end
    end
