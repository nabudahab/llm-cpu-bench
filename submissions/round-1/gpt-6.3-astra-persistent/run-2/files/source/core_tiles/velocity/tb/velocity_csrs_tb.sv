`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"

// Drive the retirement inputs of the machine CSR bank with groups of
// one through four instructions. Check carry, write priority, FP state,
// locally enabled wakeup, interrupt priority and trap return.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_csrs_tb
module velocity_csrs_tb;
    import riscv_pkg::*;
    import trap_causes_pkg::*;
    localparam logic [31:0] ID = 3;
    localparam logic [11:0] FCSR = 12'h003;
    localparam logic [31:0] FS_INITIAL = 1 << 13;

    logic clk = 0;
    logic n_rst = 0;
    logic soft_irq = 0;
    logic timer_irq = 0;
    logic external_irq = 0;
    logic [31:0] insn = 0;
    logic [31:0] operand = 0;
    logic csr = 0;
    logic retire = 0;
    logic pair = 0;
    logic triple = 0;
    logic quad = 0;
    logic mret = 0;
    logic fp_retire = 0;
    logic [4:0] raised = 0;
    logic fp_enabled;
    logic [2:0] frm;
    logic trap = 0;
    logic [31:0] trap_pc;
    logic [31:0] trap_cause;
    logic [31:0] trap_value;
    logic illegal;
    logic [31:0] value;
    logic [31:0] mtvec;
    logic [31:0] mepc;
    logic interrupt;
    logic [31:0] irq_cause;
    logic wake;
    logic masked;

    velocity_csrs #(.HART_ID(ID)) dut (.*);
    always #5 clk = !clk;

    task automatic write_csr(input logic [11:0] address, input word_t data);
        insn = {address, 5'd1, 3'b001, 5'd0, 7'h73}; // csrrw x0,csr,x1
        operand = data;
        csr = 1;
        retire = 1;
        #1;
        assert (!illegal);
        @(negedge clk);
        csr = 0;
        retire = 0;
    endtask

    task automatic read_csr(input logic [11:0] address, input word_t expected);
        insn = {address, 5'd0, 3'b010, 5'd1, 7'h73}; // csrrs x1,csr,x0
        #1;
        if (illegal || value !== expected) begin
            $fatal(1, "CSR %03x expected %08x got %08x illegal=%b", address, expected, value, illegal);
        end
    endtask

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        assert (masked && !interrupt && !fp_enabled);
        read_csr(CSR_MHARTID, ID);
        insn = {CSR_MHARTID, 5'd0, 3'b001, 5'd0, 7'h73}; // csrrw x0,mhartid,x0
        #1;
        assert (illegal);
        insn = {FCSR, 5'd0, 3'b010, 5'd1, 7'h73}; // csrrs x1,fcsr,x0
        #1;
        assert (illegal);

        // A software write suppresses the implicit increment on that edge.
        write_csr(CSR_MINSTRET, 32'hffff_fffc);
        for (int i = 1; i <= 4; i++) begin
            retire = 1;
            pair = i >= 2;
            triple = i >= 3;
            quad = i == 4;
            @(negedge clk);
        end
        retire = 0;
        pair = 0;
        triple = 0;
        quad = 0;
        read_csr(CSR_MINSTRET, 6);
        read_csr(CSR_MINSTRETH, 1);
        write_csr(CSR_MCYCLE, '1);
        read_csr(CSR_MCYCLE, '1);
        @(negedge clk);
        read_csr(CSR_MCYCLEH, 1);
        read_csr(CSR_MCYCLE, 0);

        write_csr(CSR_MSTATUS, FS_INITIAL);
        write_csr(FCSR, 32'h41); // RDN and inexact
        assert (fp_enabled && frm == 2);
        raised = 5'b10000; // invalid
        fp_retire = 1;
        retire = 1;
        @(negedge clk);
        raised = 0;
        fp_retire = 0;
        retire = 0;
        read_csr(FCSR, 32'h51);
        write_csr(CSR_MTVEC, 32'h100);
        write_csr(CSR_MIE, MIE_MEIE_MASK | MIE_MTIE_MASK | MIE_MSIE_MASK);
        soft_irq = 1;
        timer_irq = 1;
        external_irq = 1;
        @(negedge clk);
        assert (wake && !masked && !interrupt);
        write_csr(CSR_MSTATUS, MSTATUS_MIE_MASK);
        assert (interrupt && irq_cause == (INTERRUPT_BIT | IRQ_EXTERNAL));

        trap = 1;
        trap_pc = 32'h8000_00fc;
        trap_cause = irq_cause;
        trap_value = 0;
        external_irq = 0;
        @(negedge clk);
        trap = 0;
        assert (!interrupt && wake && mepc == trap_pc && mtvec == 32'h100);
        read_csr(CSR_MCAUSE, trap_cause);
        mret = 1;
        retire = 1;
        @(negedge clk);
        mret = 0;
        retire = 0;
        assert (interrupt && irq_cause == (INTERRUPT_BIT | IRQ_SOFTWARE));
        soft_irq = 0;
        @(negedge clk);
        assert (interrupt && irq_cause == (INTERRUPT_BIT | IRQ_TIMER));
        timer_irq = 0;
        @(negedge clk);
        assert (!wake && !interrupt);
        $display("PASS velocity_csrs_tb");
        $finish;
    end
endmodule
