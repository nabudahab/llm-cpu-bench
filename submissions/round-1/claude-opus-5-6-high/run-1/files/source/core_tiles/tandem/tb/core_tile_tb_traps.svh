// Causes of every exception and interrupt, in program order. The case raises
// the software, timer and external levels one after the other, each when the
// handler of the previous one signals. Afterwards the timer level is pending
// but masked, so WFI must end without a trap. The last WFI has every interrupt
// disabled: it stops the hart with +FINISH_ON_WFI and sleeps without it.
// Run: make sim configs/tandem.toml BENCH=core_tile_tb.sv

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
    logic [2:0] levels = '0; // external, timer, software
    int raised = 0;
    bit finish_on_wfi;
    core_tile_env #(.LATENCY(1)) environment (
        .clk(clk), .n_rst(n_rst), .soft_irq(levels[0]), .timer_irq(levels[1]), .external_irq(levels[2]), .stored(stored),
        .stored_offset(stored_offset), .stored_data(stored_data), .halted(halted), .flushed(flushed)
    );

    localparam int WORDS = 57;
    localparam logic [31:0] PROGRAM_WORDS [WORDS] = '{
        32'h40000fb7, //   0: lui x31,0x40000
        32'h80001f37, //   4: lui x30,0x80001
        32'h00000297, //   8: auipc x5,0x0
        32'h09428293, //   c: addi x5,x5,148
        32'h30529073, //  10: csrrw x0,mtvec,x5
        32'h001f2303, //  14: lw x6,1(x30)
        32'h006f2123, //  18: sw x6,2(x30)
        32'h500003b7, //  1c: lui x7,0x50000
        32'h0003a303, //  20: lw x6,0(x7)
        32'h0063a023, //  24: sw x6,0(x7)
        32'h00000073, //  28: ecall
        32'h00100073, //  2c: ebreak
        32'hffffffff, //  30: .word 0xffffffff
        32'hf1431073, //  34: csrrw x0,mhartid,x6
        32'h0063a32f, //  38: amoadd.w x6,x6,(x7)
        32'h00100413, //  3c: addi x8,x0,1
        32'h003f2303, //  40: lw x6,3(x30)
        32'h00140413, //  44: addi x8,x8,1
        32'h008fa023, //  48: sw x8,0(x31)
        32'h000014b7, //  4c: lui x9,0x1
        32'h88848493, //  50: addi x9,x9,-1912
        32'h30449073, //  54: csrrw x0,mie,x9
        32'h00000b13, //  58: addi x22,x0,0
        32'h00300b93, //  5c: addi x23,x0,3
        32'h000fa423, //  60: sw x0,8(x31)
        32'h30046073, //  64: csrrsi x0,mstatus,8
        32'h30047073, //  68: csrrci x0,mstatus,8
        32'h017b0663, //  6c: beq x22,x23,80000078
        32'h10500073, //  70: wfi
        32'hff1ff06f, //  74: jal x0,80000064
        32'h000fa423, //  78: sw x0,8(x31)
        32'h10500073, //  7c: wfi
        32'h34402573, //  80: csrrs x10,mip,x0
        32'h00afa023, //  84: sw x10,0(x31)
        32'h30405073, //  88: csrrwi x0,mie,0
        32'h00000297, //  8c: auipc x5,0x0
        32'h03c28293, //  90: addi x5,x5,60
        32'h30529073, //  94: csrrw x0,mtvec,x5
        32'h00038067, //  98: jalr x0,0(x7)
        32'h34202a73, //  9c: csrrs x20,mcause,x0
        32'h014fa023, //  a0: sw x20,0(x31)
        32'h000a4a63, //  a4: blt x20,x0,800000b8
        32'h34102af3, //  a8: csrrs x21,mepc,x0
        32'h004a8a93, //  ac: addi x21,x21,4
        32'h341a9073, //  b0: csrrw x0,mepc,x21
        32'h30200073, //  b4: mret
        32'h001b0b13, //  b8: addi x22,x22,1
        32'h000fa623, //  bc: sw x0,12(x31)
        32'h00cfac03, //  c0: lw x24,12(x31)
        32'h30200073, //  c4: mret
        32'h34202a73, //  c8: csrrs x20,mcause,x0
        32'h014fa023, //  cc: sw x20,0(x31)
        32'h34302a73, //  d0: csrrs x20,mtval,x0
        32'h014fa023, //  d4: sw x20,0(x31)
        32'h000fa223, //  d8: sw x0,4(x31)
        32'h10500073, //  dc: wfi
        32'hffdff06f  //  e0: jal x0,800000dc
    };

    localparam int RESULTS = 17;
    localparam logic [31:0] EXPECTED [RESULTS] = '{
        32'd4, // misaligned load
        32'd6, // misaligned store
        32'd5, // load access fault
        32'd7, // store access fault
        32'd11, // ECALL
        32'd3, // EBREAK
        32'd2, // illegal instruction
        32'd2, // write of a read-only CSR
        32'd7, // atomic outside RAM
        32'd4, // misaligned load
        32'd2, // the instruction after it, executed once
        32'h80000003, // software interrupt
        32'h80000007, // timer interrupt
        32'h8000000b, // external interrupt
        32'h00000080, // mip while the timer level is masked
        32'd1, // instruction access fault
        32'h50000000 // and its address
    };

    initial begin
        finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
        for (int i = 0; i < WORDS; i++) begin
            environment.memory.storage[i/2][32*(i%2)+:32] = PROGRAM_WORDS[i];
        end
        repeat (4) @(negedge clk);
        n_rst = 1'b1;
        repeat (20000) @(negedge clk);
        $fatal(1, "traps: no end after %0d results", received);
    end
    always @(negedge clk) begin
        if (n_rst && stored && !done) begin
            case (stored_offset)
                4'd0: begin
                    assert (received < RESULTS && stored_data == EXPECTED[received])
                    else begin
                        $fatal(1, "traps: result %0d is %08x, expected %08x", received, stored_data, EXPECTED[received]);
                    end
                    received++;
                end

                4'd8: begin // the program waits for interrupts: first unmasked, then masked
                    levels <= raised == 0 ? 3'b001 : 3'b010;
                    raised <= raised + 1;
                end

                4'd12: begin // a handler ran
                    levels <= levels << 1;
                end

                default: begin
                    assert (received == RESULTS && !halted)
                    else begin
                        $fatal(1, "traps: %0d of %0d results, halted=%0b", received, RESULTS, halted);
                    end
                    repeat (100) @(negedge clk);
                    assert (halted == finish_on_wfi && flushed == finish_on_wfi)
                    else begin
                        $fatal(1, "traps: halted=%0b flushed=%0b after the last WFI", halted, flushed);
                    end
                    done = 1'b1;
                end
            endcase
        end
    end
