`timescale 1ns/1ps
`include "core_uarch_pkg.vh"
`include "trap_causes_pkg.vh"

// Drive the machine CSR interface with bubble-separated SYSTEM commits,
// one to three retirements, concurrent interrupt requests and floating-point
// exception flags. Check counter overflow, CSR access rights, FS, IRQ
// masking and priority, trap state and MRET.
// Run: make sim configs/swift.toml BENCH=swift_machine_tb.sv
module swift_machine_tb;
    import riscv_pkg::*;
    import trap_causes_pkg::*;

    localparam csridx_t FCSR = 12'h003;
    localparam word_t HART = 3;
    logic clk = 0;
    logic n_rst = 0;
    logic soft_irq = 0;
    logic timer_irq = 0;
    logic external_irq = 0;
    word_t instruction;
    word_t operand;
    logic [1:0] count = 0;
    logic system_commit = 0;
    logic fp_write = 0;
    logic [4:0] flags = 0;
    logic [2:0] rounding_mode;
    logic fp_enabled;
    logic enter = 0;
    word_t trap_pc;
    word_t trap_value;
    word_t trap_cause;
    word_t read_value;
    word_t mtvec;
    word_t mepc;
    logic illegal;
    logic ecall;
    logic ebreak;
    logic mret;
    logic wfi;
    logic masked;
    logic wake;
    logic interrupt;
    word_t interrupt_cause;

    always #5 clk = !clk;

    swift_machine #(.HART_ID(HART)) dut (.*);

    task automatic check(input csridx_t address, input word_t expected);
        instruction = {address, 5'd0, CSRRS, 5'd1, SYSTEM};
        #1;
        if (illegal || read_value !== expected) begin
            $fatal(1, "CSR %h illegal %b read %h expected %h", address, illegal, read_value, expected);
        end
    endtask

    task automatic replace(input csridx_t address, input word_t value);
        @(negedge clk);
        instruction = {address, 5'd1, CSRRW, 5'd0, SYSTEM};
        operand = value;
        count = 1;
        system_commit = 1;
        #1;
        if (illegal) begin
            $fatal(1, "CSR %h rejected a legal write", address);
        end
        @(negedge clk);
        count = 0;
        system_commit = 0;
    endtask

    initial begin
        @(negedge clk);
        n_rst = 1;
        check(CSR_MHARTID, HART);
        instruction = {CSR_MHARTID, 5'd0, CSRRW, 5'd0, SYSTEM};
        #1;
        if (!illegal) begin
            $fatal(1, "Allowed a write to MHARTID");
        end
        instruction = {FCSR, 5'd0, CSRRS, 5'd1, SYSTEM};
        #1;
        if (!illegal || fp_enabled) begin
            $fatal(1, "Allowed FCSR with FS off");
        end
        replace(CSR_MSTATUS, 1 << MSTATUS_FS_LSB);
        check(CSR_MSTATUS, MSTATUS_MPP_MASK | (1 << MSTATUS_FS_LSB));
        replace(FCSR, 3 << 5); // FRM = round toward positive infinity
        flags = 5'b00001; // NX
        @(negedge clk);
        flags = 5'b10000; // NV
        @(negedge clk);
        flags = 0;
        check(FCSR, (3 << 5) | 32'h11); // NV and NX accrue together.
        check(CSR_MSTATUS, MSTATUS_SD_MASK | MSTATUS_MPP_MASK | MSTATUS_FS_MASK);

        replace(CSR_MINSTRETH, 1);
        replace(CSR_MINSTRET, 32'hffff_fffd);
        count = 2;
        repeat (2) @(negedge clk);
        count = 1;
        @(negedge clk);
        count = 0;
        @(negedge clk);
        check(CSR_MINSTRETH, 2);
        check(CSR_MINSTRET, 2);
        count = 3;
        repeat (3) @(negedge clk);
        count = 0;
        @(negedge clk);
        check(CSR_MINSTRET, 11);
        replace(CSR_MCYCLEH, 4);
        replace(CSR_MCYCLE, '1);
        @(negedge clk);
        check(CSR_MCYCLEH, 5);
        check(CSR_MCYCLE, 0);

        replace(CSR_MTVEC, 32'h101); // direct-only WARL vector
        check(CSR_MTVEC, 32'h100);
        external_irq = 1;
        soft_irq = 1;
        timer_irq = 1;
        @(negedge clk);
        if (interrupt || wake || !masked) begin
            $fatal(1, "Masked interrupt woke WFI");
        end
        replace(CSR_MIE, MIP_MSIP_MASK | MIP_MTIP_MASK | MIP_MEIP_MASK);
        if (!wake || interrupt || masked) begin
            $fatal(1, "WFI ignored local enables with global interrupts off");
        end
        replace(CSR_MSTATUS, MSTATUS_MIE_MASK);
        if (!interrupt || interrupt_cause != (INTERRUPT_BIT | IRQ_EXTERNAL)) begin
            $fatal(1, "Expected external interrupt first");
        end
        external_irq = 0;
        @(negedge clk);
        if (!interrupt || interrupt_cause != (INTERRUPT_BIT | IRQ_SOFTWARE)) begin
            $fatal(1, "Expected software interrupt before timer");
        end
        soft_irq = 0;
        @(negedge clk);
        if (!interrupt || interrupt_cause != (INTERRUPT_BIT | IRQ_TIMER)) begin
            $fatal(1, "Timer interrupt lost");
        end
        trap_cause = interrupt_cause;
        trap_pc = 32'h8000_0030;
        trap_value = 0;
        enter = 1;
        @(negedge clk);
        enter = 0;
        check(CSR_MCAUSE, INTERRUPT_BIT | IRQ_TIMER);
        check(CSR_MEPC, trap_pc);
        check(CSR_MSTATUS, MSTATUS_MPP_MASK | MSTATUS_MPIE_MASK);
        if (interrupt) begin
            $fatal(1, "Trap left global interrupts on");
        end
        instruction = 32'h3020_0073; // mret
        count = 1;
        system_commit = 1;
        @(negedge clk);
        count = 0;
        system_commit = 0;
        if (!interrupt) begin
            $fatal(1, "MRET lost the pending timer interrupt");
        end
        check(CSR_MSTATUS, MSTATUS_MPP_MASK | MSTATUS_MPIE_MASK | MSTATUS_MIE_MASK);
        $display("PASS swift_machine_tb");
        $finish;
    end
endmodule
