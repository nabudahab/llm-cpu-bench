`include "tile_selection.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "memory_map_pkg.vh"
`include "trap_causes_pkg.vh"

// One Velocity tile with always-ready memory, a two-edge update delay and
// software IRQ held high. Check dependent loads after overlapping stores,
// consecutive loads, FP forwarding after divides, fused cancellation, directed
// underflow, NaN boxing, accrued flags, LR/SC, taken branches, precise
// traps, WFI, bit permutations, loop retirement, forwarding priority
// and the values read at branch targets after skipped loads. The model
// checks a final memory signature with no peer traffic.
// Run: make sim source/core_tiles/velocity/core.toml
module core_tile_tb;
    import memory_map_pkg::*;
    import coherence_pkg::*;
    import trap_causes_pkg::*;

    localparam logic [31:0] DATA = RAM_BASE + 4096; // AUIPC at entry
    localparam logic [31:0] FINISH = 32'h4000_0000; // final device store
    logic clk = 0;
    logic n_rst = 0;
    localparam int WORDS = 324;
    localparam int ROWS = 32;
    logic [31:0] code[WORDS];
    logic [63:0] signature[ROWS];
    logic [7:0] pair_index;
    logic [4:0] row;
    logic [63:0] merged;
    coherent_update_t issued;
    coherent_update_t pipeline[2];
    logic halted;
    logic flushed;
    cache_fabric_if cache_bus();
    coherent_bus_if coherent();
    datapath_report_if report();

    core_tile #(.RESET_PC(RAM_BASE)) dut (
        .clk(clk), .n_rst(n_rst), .cache_bus(cache_bus), .coherent(coherent),
        .report(report), .halted(halted), .flushed(flushed),
        .soft_irq(1'b1), .timer_irq(1'b0), .external_irq(1'b0)
    );

    always #5 begin
        clk = !clk;
    end

    assign pair_index = cache_bus.instruction_address[10:3];
    assign cache_bus.instruction_wait = 0;
    assign cache_bus.instruction_error = cache_bus.instruction_address - RAM_BASE >= 4 * WORDS;
    assign cache_bus.instruction_data = {code[{pair_index, 1'b1}], code[{pair_index, 1'b0}]};
    assign row = cache_bus.data_address[7:3];
    assign cache_bus.data_wait = 0;
    assign cache_bus.data_error = 0;
    assign cache_bus.data_read_data = signature[row];
    assign coherent.snoop_command = SNOOP_NONE;
    assign coherent.snoop_address = 0;
    assign coherent.shared = 0;
    assign coherent.lock_wait = 0;
    assign coherent.upgrade_wait = 0;
    assign coherent.publish_wait = 0;
    assign coherent.update = pipeline[1];

    // Every data request in RAM installs or updates one signature row.
    // Stores can change a single byte while a prior update is in flight.
    always_comb begin
        merged = signature[row];
        for (int i = 0; i < 8; i++) begin
            if (cache_bus.data_write && cache_bus.data_mask[i]) begin
                merged[8*i +: 8] = cache_bus.data_write_data[8*i +: 8];
            end
        end
        issued.valid = (cache_bus.data_read || cache_bus.data_write) && cache_bus.data_address != FINISH;
        issued.fill = cache_bus.data_read;
        issued.address = cache_bus.data_address;
        issued.mask = cache_bus.data_mask;
        issued.data = merged;
    end

    always_ff @(posedge clk) begin
        pipeline[0] <= n_rst ? issued : '0;
        pipeline[1] <= n_rst ? pipeline[0] : '0;
    end

    task automatic check_line(input int index, input logic [63:0] expected);
        if (signature[index] !== expected) begin
            $fatal(1, "RAM %08x expected %016x got %016x", DATA + 8*index, expected, signature[index]);
        end
    endtask

    always @(posedge clk) begin
        if (n_rst && cache_bus.data_write && cache_bus.data_address == FINISH) begin
            check_line(0, {32'd89, 32'd29}); // 2*28+33 and the SC increment
            check_line(1, {32'd0, 32'd6}); // SC success and six set bits in 924
            check_line(2, {32'd47, 32'd19}); // older write and faulting LW destination
            check_line(3, {LOAD_MISALIGNED, 32'd1}); // only the ADDI retires
            check_line(4, {RAM_BASE + 32'h70, DATA + 32'd2}); // resume PC and fault address
            check_line(5, {32'd30, 32'd957}); // truncated square root and fused result
            check_line(6, 64'h3ff2_db6d_b6db_6db7); // nearest binary64 to 33/28
            check_line(7, {INTERRUPT_BIT | IRQ_SOFTWARE, 32'd1}); // fflags.NX
            check_line(8, {code[50], ILLEGAL_INSTRUCTION}); // mtval holds the bad FLD
            check_line(9, {32'h8093_2000, 32'h4455_6037}); // both constants reach memory
            check_line(10, {INTERRUPT_BIT | IRQ_SOFTWARE, 32'd8}); // both skipped accesses leave mcause intact
            check_line(11, {32'h978, 32'h97a}); // byte replacement and load-use
            check_line(12, {DATA + 32'd98, 32'h981}); // fault preserves the computed address
            check_line(13, {32'h2900_0000, 32'h2880_0000}); // 2^-45 and 2^-46
            check_line(14, {32'd3, 32'd1}); // UF, NX and the smallest positive subnormal
            check_line(15, {32'd2, 32'd100}); // target address and preserved values
            check_line(16, {32'd47, 32'd118}); // 29 + 89, then XOR with 89
            check_line(17, {32'd29, 32'd18}); // first result and untouched second destination
            check_line(18, {LOAD_MISALIGNED, 32'd1}); // the faulting load contributes zero
            check_line(19, {32'd80, -32'd7}); // ANDN clears all bits of -7 using -3
            check_line(20, 64'h4128_0000_4140_0000); // 10.5 and 12 in binary32
            check_line(21, {32'd3, 32'd4}); // truncate and round to nearest even
            check_line(22, {32'd1, 32'h42e7_0000}); // NX and 10.5 * (12 - 1)
            check_line(23, 64'h405d_b3d7_3f60_0000); // sqrt(12) and 10.5/12
            check_line(24, {-32'd125, 32'd131}); // signed and unsigned interpretation of 0x83
            check_line(25, {32'h83ff_ffff, -32'd109}); // reversed bytes and -125 + 8 + 8
            check_line(26, {32'd1, 32'd97}); // LI retires before the disabled FLW
            check_line(27, {code[197], ILLEGAL_INSTRUCTION}); // faulting word in mtval
            check_line(28, {32'd82, 32'h4128_0000}); // comparison after replacing the FMA result
            check_line(29, {32'd24, 32'h7fc0_0000}); // NV and DZ with the canonical NaN
            check_line(30, {32'h7fc0_0000, 32'd512}); // FCLASS.S sets bit 9 for a quiet NaN
            // Ten iterations of eight instructions and two loop checksums.
            check_line(31, {32'd80, 32'd1605}); // 715 + 117 + 520 + 4*(44 + 7 + 12) + 1
            $display("PASS core_tile_tb");
            $finish;
        end
        else if (n_rst && (cache_bus.data_read || cache_bus.data_write)) begin
            assert (cache_bus.data_address - DATA < 8 * ROWS);
            assert (cache_bus.data_mask != 0);
            if (cache_bus.data_write) begin
                signature[row] <= merged;
            end
        end
    end

    initial begin
        for (int i = 0; i < ROWS; i++) begin
            signature[i] = '1;
        end
        code[ 0] = 32'h0000_1417; // auipc s0,0x1
        code[ 1] = 32'h0000_0297; // auipc t0,0x0
        code[ 2] = 32'h1d42_8293; // addi t0,t0,468
        code[ 3] = 32'h3052_9073; // csrw mtvec,t0
        code[ 4] = 32'h0000_62b7; // lui t0,0x6
        code[ 5] = 32'h3002_a073; // csrs mstatus,t0

        // Sum 1 through 7 and consume the stored result.
        code[ 6] = 32'h0000_0513; // li a0,0
        code[ 7] = 32'h0070_0293; // li t0,7
        code[ 8] = 32'h0055_0533; // add a0,a0,t0
        code[ 9] = 32'hfff2_8293; // addi t0,t0,-1
        code[10] = 32'hfe02_9ce3; // bnez t0,RAM_BASE+0x0020
        code[11] = 32'h00a4_2023; // sw a0,0(s0)
        code[12] = 32'h0004_2583; // lw a1,0(s0)
        code[13] = 32'h0055_8613; // addi a2,a1,5
        code[14] = 32'h02a6_06b3; // mul a3,a2,a0
        code[15] = 32'h02c6_d733; // divu a4,a3,a2
        code[16] = 32'h20c7_27b3; // sh1add a5,a4,a2
        code[17] = 32'h00f4_2223; // sw a5,4(s0)
        code[18] = 32'h6026_9793; // cpop a5,a3
        code[19] = 32'h00f4_2423; // sw a5,8(s0)

        // Check the result and success code of an uncontended LR/SC pair.
        code[20] = 32'h1004_23af; // lr.w t2,(s0)
        code[21] = 32'h0013_8393; // addi t2,t2,1
        code[22] = 32'h1874_2e2f; // sc.w t3,t2,(s0)
        code[23] = 32'h01c4_2623; // sw t3,12(s0)

        // The ADDI retires before the fault. LW leaves its destination intact.
        code[24] = 32'h0130_0e13; // li t3,19
        code[25] = 32'hb020_1073; // csrw minstret,zero
        code[26] = 32'h02f0_0493; // li s1,47
        code[27] = 32'h0024_2e03; // lw t3,2(s0)
        code[28] = 32'h01c4_2823; // sw t3,16(s0)
        code[29] = 32'h0094_2a23; // sw s1,20(s0)
        code[30] = 32'h0144_2c23; // sw s4,24(s0)
        code[31] = 32'h0154_2e23; // sw s5,28(s0)
        code[32] = 32'h0364_2023; // sw s6,32(s0)
        code[33] = 32'h0374_2223; // sw s7,36(s0)

        // Compute 28*33+33, its square root and 33/28 in double precision.
        code[34] = 32'hd205_8553; // fcvt.d.w fa0,a1
        code[35] = 32'hd206_05d3; // fcvt.d.w fa1,a2
        code[36] = 32'h5ab5_7643; // fmadd.d fa2,fa0,fa1,fa1
        code[37] = 32'h4016_76d3; // fcvt.s.d fa3,fa2
        code[38] = 32'h28d6_8753; // fmin.s fa4,fa3,fa3
        code[39] = 32'hc007_17d3; // fcvt.w.s a5,fa4,rtz
        code[40] = 32'h02f4_2423; // sw a5,40(s0)
        code[41] = 32'h5a06_77d3; // fsqrt.d fa5,fa2
        code[42] = 32'hc207_97d3; // fcvt.w.d a5,fa5,rtz
        code[43] = 32'h02f4_2623; // sw a5,44(s0)
        code[44] = 32'h1aa5_f853; // fdiv.d fa6,fa1,fa0
        code[45] = 32'h0304_3827; // fsd fa6,48(s0)
        code[46] = 32'h0030_26f3; // frcsr a3
        code[47] = 32'h02d4_2c23; // sw a3,56(s0)

        // With FS off, even a misaligned FLD is an illegal instruction.
        code[48] = 32'h0000_62b7; // lui t0,0x6
        code[49] = 32'h3002_b073; // csrc mstatus,t0
        code[50] = 32'h0044_3507; // fld fa0,4(s0)
        code[51] = 32'h0554_2023; // sw s5,64(s0)
        code[52] = 32'h0564_2223; // sw s6,68(s0)

        // The local software interrupt wakes WFI while global interrupts are masked.
        code[53] = 32'h3044_5073; // csrwi mie,8
        code[54] = 32'h1050_0073; // wfi
        code[55] = 32'h3004_6073; // csrsi mstatus,8
        code[56] = 32'h0354_2e23; // sw s5,60(s0)

        // Two taken branches skip a store and a faulting load. Count the
        // eight instructions from the first LUI through the second SW.
        code[57] = 32'hb020_1073; // csrw minstret,zero
        code[58] = 32'h4455_6337; // lui t1,0x44556
        code[59] = 32'h0373_0393; // addi t2,t1,55
        code[60] = 32'h0033_8e13; // addi t3,t2,3
        code[61] = 32'h8093_2eb7; // lui t4,0x80932
        code[62] = 32'h0073_8463; // beq t2,t2,RAM_BASE+0x0100
        code[63] = 32'h0004_2023; // sw zero,0(s0)
        code[64] = 32'h0000_0463; // beq zero,zero,RAM_BASE+0x0108
        code[65] = 32'h0024_2303; // lw t1,2(s0)
        code[66] = 32'h0474_2423; // sw t2,72(s0)
        code[67] = 32'h05d4_2623; // sw t4,76(s0)
        code[68] = 32'hb020_2e73; // csrr t3,minstret
        code[69] = 32'h05c4_2823; // sw t3,80(s0)
        code[70] = 32'h0554_2a23; // sw s5,84(s0)

        // The SB overwrites one byte of the preceding SW. The two
        // indexed loads overwrite their base only on success.
        code[71] = 32'h0584_0f13; // addi t5,s0,88
        code[72] = 32'h000f_2023; // sw zero,0(t5)
        code[73] = 32'h6780_0313; // li t1,1656
        code[74] = 32'h006f_2223; // sw t1,4(t5)
        code[75] = 32'h0090_0293; // li t0,9
        code[76] = 32'h005f_02a3; // sb t0,5(t5)
        code[77] = 32'h004f_2e03; // lw t3,4(t5)
        code[78] = 32'h002e_0e13; // addi t3,t3,2
        code[79] = 32'h01cf_2023; // sw t3,0(t5)
        code[80] = 32'h0160_0e13; // li t3,22
        code[81] = 32'h208e_4333; // sh2add t1,t3,s0
        code[82] = 32'h0003_2303; // lw t1,0(t1)
        code[83] = 32'h0073_0313; // addi t1,t1,7
        code[84] = 32'h0664_2023; // sw t1,96(s0)
        code[85] = 32'h0620_0e13; // li t3,98
        code[86] = 32'h008e_0eb3; // add t4,t3,s0
        code[87] = 32'h000e_ae83; // lw t4,0(t4)
        code[88] = 32'h07d4_2223; // sw t4,100(s0)

        // (1 + 2^-23)^2 - (1 + 2^-22) leaves 2^-46 after fusion.
        code[89] = 32'h0000_62b7; // lui t0,0x6
        code[90] = 32'h3002_a073; // csrs mstatus,t0
        code[91] = 32'h0030_5073; // csrwi fcsr,0
        code[92] = 32'h3f80_0337; // lui t1,0x3f800
        code[93] = 32'h0013_0313; // addi t1,t1,1
        code[94] = 32'hf003_0053; // fmv.w.x ft0,t1
        code[95] = 32'h3f80_0337; // lui t1,0x3f800
        code[96] = 32'h0023_0313; // addi t1,t1,2
        code[97] = 32'hf003_00d3; // fmv.w.x ft1,t1
        code[98] = 32'h0800_0147; // fmsub.s ft2,ft0,ft0,ft1,rne
        code[99] = 32'h0021_71d3; // fadd.s ft3,ft2,ft2
        code[100] = 32'h0624_2427; // fsw ft2,104(s0)
        code[101] = 32'h0634_2627; // fsw ft3,108(s0)

        // Round the square of the smallest subnormal toward +infinity.
        code[102] = 32'h0010_0313; // li t1,1
        code[103] = 32'hf003_0053; // fmv.w.x ft0,t1
        code[104] = 32'h1000_30d3; // fmul.s ft1,ft0,ft0,rup
        code[105] = 32'h0614_2827; // fsw ft1,112(s0)
        code[106] = 32'h0010_2ef3; // frflags t4
        code[107] = 32'h07d4_2a23; // sw t4,116(s0)

        // JALR faults at address 2. T3 keeps the older 97 and T4
        // keeps 3 from FRFLAGS. Subtract mcause (zero) in the signature.
        code[108] = 32'h0610_0e13; // li t3,97
        code[109] = 32'h0020_0ee7; // jalr t4,2(zero)
        code[110] = 32'h01de_0e33; // add t3,t3,t4
        code[111] = 32'h415e_0e33; // sub t3,t3,s5
        code[112] = 32'h07c4_2c23; // sw t3,120(s0)
        code[113] = 32'h0764_2e23; // sw s6,124(s0)
        code[114] = 32'h0380_006f; // j RAM_BASE+0x0200
        code[115] = 32'h4000_02b7; // lui t0,0x40000
        code[116] = 32'h0002_a023; // sw zero,0(t0)
        code[117] = 32'h0000_006f; // j RAM_BASE+0x01d4

        // Synchronous traps skip the fault. The interrupt resumes at mepc.
        code[118] = 32'hb020_2a73; // csrr s4,minstret
        code[119] = 32'h3420_2af3; // csrr s5,mcause
        code[120] = 32'h000a_cc63; // bltz s5,RAM_BASE+0x01f8
        code[121] = 32'h3430_2b73; // csrr s6,mtval
        code[122] = 32'h3410_2bf3; // csrr s7,mepc
        code[123] = 32'h004b_8b93; // addi s7,s7,4
        code[124] = 32'h341b_9073; // csrw mepc,s7
        code[125] = 32'h3020_0073; // mret
        code[126] = 32'h3040_5073; // csrwi mie,0
        code[127] = 32'h3020_0073; // mret

        // Consume both halves of an aligned doubleword as two loads.
        code[128] = 32'h0004_2503; // lw a0,0(s0)
        code[129] = 32'h0044_2583; // lw a1,4(s0)
        code[130] = 32'h00a5_8633; // add a2,a1,a0
        code[131] = 32'h00b6_46b3; // xor a3,a2,a1
        code[132] = 32'h08c4_2023; // sw a2,128(s0)
        code[133] = 32'h08d4_2223; // sw a3,132(s0)

        // Only the first load retires when the next access is misaligned.
        code[134] = 32'h0120_0e13; // li t3,18
        code[135] = 32'hb020_1073; // csrw minstret,zero
        code[136] = 32'h0004_2283; // lw t0,0(s0)
        code[137] = 32'h0024_2e03; // lw t3,2(s0)
        code[138] = 32'h09c4_2423; // sw t3,136(s0)
        code[139] = 32'h0854_2623; // sw t0,140(s0)
        code[140] = 32'h0944_2823; // sw s4,144(s0)
        code[141] = 32'h0954_2a23; // sw s5,148(s0)

        // Forward into the bitwise chain and overwrite the ANDN result.
        code[142] = 32'hff90_0393; // li t2,-7
        code[143] = 32'h0040_0313; // li t1,4
        code[144] = 32'h0063_86b3; // add a3,t2,t1
        code[145] = 32'h0066_c733; // xor a4,a3,t1
        code[146] = 32'h40d7_77b3; // andn a5,a4,a3
        code[147] = 32'h0507_8793; // addi a5,a5,80
        code[148] = 32'h08e4_2c23; // sw a4,152(s0)
        code[149] = 32'h08f4_2e23; // sw a5,156(s0)

        // Consume and replace the most recent arithmetic destination.
        code[150] = 32'h0030_5073; // csrwi fcsr,0
        code[151] = 32'h3fc0_0337; // lui t1,0x3fc00
        code[152] = 32'hf003_0053; // fmv.w.x ft0,t1
        code[153] = 32'h4000_0337; // lui t1,0x40000
        code[154] = 32'hf003_00d3; // fmv.w.x ft1,t1
        code[155] = 32'h0010_7143; // fmadd.s ft2,ft0,ft1,ft0
        code[156] = 32'h0001_7153; // fadd.s ft2,ft2,ft0
        code[157] = 32'h1011_7153; // fmul.s ft2,ft2,ft1
        code[158] = 32'h0801_71d3; // fsub.s ft3,ft2,ft0
        code[159] = 32'h0a24_2027; // fsw ft2,160(s0)
        code[160] = 32'h0a34_2227; // fsw ft3,164(s0)

        // Convert 3.5 to integers in two modes and check accrued NX.
        code[161] = 32'hff90_0293; // li t0,-7
        code[162] = 32'hd202_8053; // fcvt.d.w ft0,t0
        code[163] = 32'h4201_80d3; // fcvt.d.s ft1,ft3
        code[164] = 32'h0210_7053; // fadd.d ft0,ft0,ft1
        code[165] = 32'hc200_02d3; // fcvt.w.d t0,ft0,rne
        code[166] = 32'hc200_1353; // fcvt.w.d t1,ft0,rtz
        code[167] = 32'h0a54_2423; // sw t0,168(s0)
        code[168] = 32'h0a64_2623; // sw t1,172(s0)
        code[169] = 32'h4010_f0d3; // fcvt.s.d ft1,ft1
        code[170] = 32'h0a04_2107; // flw ft2,160(s0)
        code[171] = 32'h0820_f1c7; // fmsub.s ft3,ft1,ft2,ft1
        code[172] = 32'h0a34_2827; // fsw ft3,176(s0)
        code[173] = 32'h0010_2e73; // frflags t3
        code[174] = 32'h0bc4_2a23; // sw t3,180(s0)

        // Divide and take a square root with adjacent source loads.
        code[175] = 32'h0a04_2007; // flw ft0,160(s0)
        code[176] = 32'h0a44_2087; // flw ft1,164(s0)
        code[177] = 32'h1800_f153; // fdiv.s ft2,ft1,ft0
        code[178] = 32'h5800_71d3; // fsqrt.s ft3,ft0
        code[179] = 32'h0a24_2c27; // fsw ft2,184(s0)
        code[180] = 32'h0a34_2e27; // fsw ft3,188(s0)

        // Reload a stored byte and pass the sign-extended result to both adders.
        code[181] = 32'h0830_0293; // li t0,131
        code[182] = 32'h0c54_2023; // sw t0,192(s0)
        code[183] = 32'h0c04_4283; // lbu t0,192(s0)
        code[184] = 32'h6042_9313; // sext.b t1,t0
        code[185] = 32'h0c64_2223; // sw t1,196(s0)
        code[186] = 32'h0c44_2383; // lw t2,196(s0)
        code[187] = 32'h4003_fe33; // andn t3,t2,zero
        code[188] = 32'h0080_0e93; // li t4,8
        code[189] = 32'h01de_0f33; // add t5,t3,t4
        code[190] = 32'h01df_0fb3; // add t6,t5,t4
        code[191] = 32'h0df4_2423; // sw t6,200(s0)
        code[192] = 32'h698e_5293; // rev8 t0,t3
        code[193] = 32'h0c54_2623; // sw t0,204(s0)

        // A disabled FP load traps after exactly one older instruction.
        code[194] = 32'h3000_5073; // csrwi mstatus,0
        code[195] = 32'hb020_1073; // csrw minstret,zero
        code[196] = 32'h0610_0493; // li s1,97
        code[197] = 32'h0a04_2087; // flw ft1,160(s0)
        code[198] = 32'h0c94_2823; // sw s1,208(s0)
        code[199] = 32'h0d44_2a23; // sw s4,212(s0)
        code[200] = 32'h0d54_2c23; // sw s5,216(s0)
        code[201] = 32'h0d64_2e23; // sw s6,220(s0)

        // The later load wins over an outstanding FMA to the same register.
        code[202] = 32'h0000_62b7; // lui t0,0x6
        code[203] = 32'h3002_a073; // csrs mstatus,t0
        code[204] = 32'h0030_5073; // csrwi fcsr,0
        code[205] = 32'h0a04_2087; // flw ft1,160(s0)
        code[206] = 32'h0a44_2107; // flw ft2,164(s0)
        code[207] = 32'h1020_f1c3; // fmadd.s ft3,ft1,ft2,ft2
        code[208] = 32'h0a44_2187; // flw ft3,164(s0)
        code[209] = 32'h2031_8253; // fmv.s ft4,ft3
        code[210] = 32'h0e44_2027; // fsw ft4,224(s0)
        code[211] = 32'ha012_12d3; // flt.s t0,ft4,ft1
        code[212] = 32'h0002_8463; // beqz t0,RAM_BASE+0x0358
        code[213] = 32'h0512_8293; // addi t0,t0,81
        code[214] = 32'h0e54_2223; // sw t0,228(s0)

        // Division by zero followed by infinity minus infinity raises DZ and NV.
        code[215] = 32'hf000_0053; // fmv.w.x ft0,zero
        code[216] = 32'h1800_f153; // fdiv.s ft2,ft1,ft0
        code[217] = 32'h0821_7153; // fsub.s ft2,ft2,ft2
        code[218] = 32'h0e24_2427; // fsw ft2,232(s0)
        code[219] = 32'h0010_2e73; // frflags t3
        code[220] = 32'h0fc4_2623; // sw t3,236(s0)

        // A malformed single-precision box is a quiet NaN for both operations.
        code[221] = 32'h0004_3207; // fld ft4,0(s0)
        code[222] = 32'he002_1e53; // fclass.s t3,ft4
        code[223] = 32'h0fc4_2823; // sw t3,240(s0)
        code[224] = 32'h0042_7243; // fmadd.s ft4,ft4,ft4,ft0
        code[225] = 32'h0e44_2a27; // fsw ft4,244(s0)

        // Four independent increments feed three consumers and the loop
        // branch. minstret counts every instruction, including the last branch.
        code[226] = 32'h00a0_0513; // li a0,10
        code[227] = 32'h0030_0593; // li a1,3
        code[228] = 32'h0000_0613; // li a2,0
        code[229] = 32'h0000_0693; // li a3,0
        code[230] = 32'h0000_0713; // li a4,0
        code[231] = 32'hb020_1073; // csrw minstret,zero
        code[232] = 32'hfff5_0513; // addi a0,a0,-1
        code[233] = 32'h0075_8593; // addi a1,a1,7
        code[234] = 32'h00d6_0613; // addi a2,a2,13
        code[235] = 32'h0136_8693; // addi a3,a3,19
        code[236] = 32'h00c7_0733; // add a4,a4,a2
        code[237] = 32'h40b6_87b3; // sub a5,a3,a1
        code[238] = 32'h0026_1813; // slli a6,a2,0x2
        code[239] = 32'hfe05_12e3; // bnez a0,RAM_BASE+0x03a0
        code[240] = 32'hb020_28f3; // csrr a7,minstret
        code[241] = 32'h00f8_0833; // add a6,a6,a5
        code[242] = 32'h0107_0733; // add a4,a4,a6
        // Starting two below rollover, the NOPs take the low word to
        // zero and the high word to one. Add both errors to the signature.
        code[243] = 32'hffe0_0293; // li t0,-2
        code[244] = 32'hb022_9073; // csrw minstret,t0
        code[245] = 32'h0000_0013; // nop
        code[246] = 32'h0000_0013; // nop
        code[247] = 32'hb020_22f3; // csrr t0,minstret
        code[248] = 32'hb820_2373; // csrr t1,minstreth
        code[249] = 32'hfff3_0313; // addi t1,t1,-1
        code[250] = 32'h0058_88b3; // add a7,a7,t0
        code[251] = 32'h0067_0733; // add a4,a4,t1

        // Both writes to a3 can reach the read in a hot loop. The
        // consumer must add 44 even when lane 0 writes 101 in H and
        // lane 2 writes 44 in M on the same edge.
        code[252] = 32'h0000_0593; // li a1,0
        code[253] = 32'h0000_0613; // li a2,0
        code[254] = 32'h0040_0a93; // li s5,4
        code[255] = 32'hfffa_8a93; // addi s5,s5,-1
        code[256] = 32'h0650_0693; // li a3,101
        code[257] = 32'h0075_8593; // addi a1,a1,7
        code[258] = 32'h00c6_0613; // addi a2,a2,12
        code[259] = 32'hffe0_0393; // li t2,-2
        code[260] = 32'h0010_0313; // li t1,1
        code[261] = 32'h02c0_0693; // li a3,44
        code[262] = 32'h00a0_0813; // li a6,10
        code[263] = 32'h00c0_0a13; // li s4,12
        code[264] = 32'h0090_0293; // li t0,9
        code[265] = 32'h00d7_0733; // add a4,a4,a3
        code[266] = 32'h0057_0793; // addi a5,a4,5
        code[267] = 32'h0047_0b93; // addi s7,a4,4
        code[268] = 32'hfc0a_96e3; // bnez s5,RAM_BASE+0x03fc
        code[269] = 32'h00b7_0733; // add a4,a4,a1
        code[270] = 32'h00c7_0733; // add a4,a4,a2
        code[271] = 32'h0017_0713; // addi a4,a4,1

        // PACK forms 0x01230456. The inverse permutation recovers
        // that word. PACKH, ZIP and BREV8 XOR to 0x80d61a22.
        // A discrepancy changes the low half of the final signature.
        code[272] = 32'h4560_0293; // li t0,1110
        code[273] = 32'h1230_0313; // li t1,291
        code[274] = 32'h0862_c3b3; // pack t2,t0,t1
        code[275] = 32'h0862_fe33; // packh t3,t0,t1
        code[276] = 32'h08f3_9e93; // zip t4,t2
        code[277] = 32'h08fe_df13; // unzip t5,t4
        code[278] = 32'h6873_df93; // brev8 t6,t2
        code[279] = 32'h01de_4e33; // xor t3,t3,t4
        code[280] = 32'h01fe_4e33; // xor t3,t3,t6
        code[281] = 32'h007f_4f33; // xor t5,t5,t2
        code[282] = 32'h80d6_22b7; // lui t0,0x80d62
        code[283] = 32'ha222_8293; // addi t0,t0,-1502
        code[284] = 32'h005e_4e33; // xor t3,t3,t0
        code[285] = 32'h01cf_6f33; // or t5,t5,t3
        code[286] = 32'h01e7_0733; // add a4,a4,t5

        // Interleave loads and arithmetic behind a divide. FLW replaces
        // a divide source. Both following arithmetic results must reach
        // the conversion. Truncating 1 * (12 * 10.5) + 12 - 10.5 gives 127.
        code[287] = 32'h0080_0493; // li s1,8
        code[288] = 32'h0a04_2407; // flw fs0,160(s0)
        code[289] = 32'h0a44_2107; // flw ft2,164(s0)
        code[290] = 32'h00c0_0293; // li t0,12
        code[291] = 32'h0000_0313; // li t1,0
        code[292] = 32'hd002_f3d3; // fcvt.s.w ft7,t0
        code[293] = 32'hf005_0353; // fmv.w.x ft6,a0
        code[294] = 32'h1884_7053; // fdiv.s ft0,fs0,fs0
        code[295] = 32'h0a04_2407; // flw fs0,160(s0)
        code[296] = 32'h1023_90d3; // fmul.s ft1,ft7,ft2,rtz
        code[297] = 32'h0a44_2187; // flw ft3,164(s0)
        code[298] = 32'h4010_72c3; // fmadd.s ft5,ft0,ft1,fs0
        code[299] = 32'h0832_f253; // fsub.s ft4,ft5,ft3
        code[300] = 32'hc002_13d3; // fcvt.w.s t2,ft4,rtz
        code[301] = 32'hf813_8393; // addi t2,t2,-127
        code[302] = 32'h0073_6333; // or t1,t1,t2
        code[303] = 32'hfff4_8493; // addi s1,s1,-1
        code[304] = 32'hfc04_98e3; // bnez s1,RAM_BASE+0x0490
        code[305] = 32'h0067_0733; // add a4,a4,t1
        code[306] = 32'h0310_000f; // fence rw,w
        code[307] = 32'h0230_000f; // fence r,rw

        // Alternate between skipping and executing the load. The first
        // instruction at the target reads a3. Ten additions of 47 and
        // ten of the loaded 29 contribute 760 before the subtraction.
        code[308] = 32'h0140_0593; // li a1,20
        code[309] = 32'h0000_0013; // nop
        code[310] = 32'h02f0_0693; // li a3,47
        code[311] = 32'h0015_f313; // andi t1,a1,1
        code[312] = 32'h0003_0463; // beqz t1,RAM_BASE+0x04e8
        code[313] = 32'h0004_2683; // lw a3,0(s0)
        code[314] = 32'h00d7_0733; // add a4,a4,a3
        code[315] = 32'hfff5_8593; // addi a1,a1,-1
        code[316] = 32'hfe05_94e3; // bnez a1,RAM_BASE+0x04d8
        code[317] = 32'hd087_0713; // addi a4,a4,-760
        code[318] = 32'h0ee4_2c23; // sw a4,248(s0)
        code[319] = 32'h0f14_2e23; // sw a7,252(s0)
        code[320] = 32'h0ff0_000f; // fence
        code[321] = 32'hcc9f_f06f; // j RAM_BASE+0x01cc
        code[322] = 32'h0000_0013; // nop
        code[323] = 32'h0000_0013; // nop

        repeat (3) begin
            @(negedge clk);
        end
        n_rst = 1;
        repeat (20000) begin
            @(negedge clk);
        end
        $fatal(1, "Velocity program failed to reach its final device store");
    end
endmodule
