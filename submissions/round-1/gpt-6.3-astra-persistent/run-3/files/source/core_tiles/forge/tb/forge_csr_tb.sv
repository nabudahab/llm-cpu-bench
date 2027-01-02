`timescale 1ns/1ps
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "core_uarch_pkg.vh"

// Drive CSR transactions, commit counts and interrupt levels directly.
// Check split counter rollover, interrupt priority, locally enabled wake,
// trap and MRET status changes, FP gating, sticky flags and read legality
// across the 12-bit CSR address space.
// Run: make sim configs/forge.toml BENCH=forge_csr_tb
module forge_csr_tb;
    import riscv_pkg::*;
    import trap_causes_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    logic soft_irq = 0;
    logic timer_irq = 0;
    logic external_irq = 0;
    logic [1:0] count = 0;
    logic fp_write = 0;
    logic [4:0] accrued = 0;
    logic [2:0] frm;
    logic fp_enabled;
    logic csr_commit = 0;
    word_t instruction;
    word_t a;
    logic mret = 0;
    logic trap = 0;
    word_t fault_pc;
    word_t cause;
    word_t value;
    word_t result;
    logic illegal;
    word_t mtvec;
    word_t mepc;
    logic wake;
    logic irq;
    word_t irq_cause;
    logic masked;
    core_uarch_pkg::csr_read_t reads;
    assign reads = core_uarch_pkg::decode_csr(instruction[31:20]);
    forge_csr #(.HART_ID(3)) dut (.*);
    always #5 clk = !clk;

    localparam csridx_t FCSR = 12'h003;
    localparam word_t MIE = 1 << MSTATUS_MIE_BIT;
    localparam word_t MPIE = 1 << MSTATUS_MPIE_BIT;

    task automatic write_csr(input csridx_t idx, input word_t data);
        instruction = {idx, 5'd1, 3'd1, 5'd0, SYSTEM}; // csrrw zero,idx,x1
        a = data;
        csr_commit = 1;
        count = 1;
        @(negedge clk);
        csr_commit = 0;
        count = 0;
    endtask

    task automatic check_csr(input csridx_t idx, input word_t expected);
        instruction = {idx, 5'd0, 3'd2, 5'd1, SYSTEM}; // csrrs x1,idx,zero
        #1;
        assert (!illegal && result === expected)
        else begin
            $fatal(1, "CSR %h expected %h, got %h illegal=%b", idx, expected, result, illegal);
        end
    endtask

    initial begin
        @(negedge clk);
        n_rst = 1;
        check_csr(CSR_MHARTID, 3);
        write_csr(CSR_MINSTRET, 32'hffffffff);
        count = 2;
        @(negedge clk);
        count = 0;
        check_csr(CSR_MINSTRET, 1);
        check_csr(CSR_MINSTRETH, 1);
        // Visit each possible low pair, including 11 plus 11.
        for (int i = 1; i <= 4; i++) begin
            count = 3;
            @(negedge clk);
            count = 0;
            check_csr(CSR_MINSTRET, 1 + 3*i);
        end

        // The next write preserves the other half including any carry.
        write_csr(CSR_MINSTRET, 32'hfffffffe);
        count = 3;
        @(negedge clk);
        write_csr(CSR_MINSTRET, 32'hfffffffd);
        check_csr(CSR_MINSTRETH, 2);
        count = 3;
        @(negedge clk);
        write_csr(CSR_MINSTRETH, '1);
        check_csr(CSR_MINSTRET, 0);
        write_csr(CSR_MINSTRET, 32'hffffffff);
        count = 3;
        @(negedge clk);
        count = 0;
        check_csr(CSR_MINSTRET, 2);
        check_csr(CSR_MINSTRETH, 0);

        write_csr(CSR_MTVEC, 'h101);
        check_csr(CSR_MTVEC, 'h100); // direct mode
        write_csr(CSR_MIE, MIE_MACHINE_MASK);
        timer_irq = 1;
        #1;
        assert (wake && !irq && !masked);
        write_csr(CSR_MSTATUS, MIE);
        #1;
        assert (irq && irq_cause == (INTERRUPT_BIT | IRQ_TIMER));
        soft_irq = 1;
        #1;
        assert (irq_cause == (INTERRUPT_BIT | IRQ_SOFTWARE));
        external_irq = 1;
        #1;
        assert (irq_cause == (INTERRUPT_BIT | IRQ_EXTERNAL));
        fault_pc = 'h204;
        value = 0;
        cause = irq_cause;
        trap = 1;
        @(negedge clk);
        trap = 0;
        assert (!irq && wake && mepc == fault_pc);
        check_csr(CSR_MSTATUS, MSTATUS_MPP_MASK | MPIE);
        check_csr(CSR_MCAUSE, INTERRUPT_BIT | IRQ_EXTERNAL);
        mret = 1;
        @(negedge clk);
        mret = 0;
        check_csr(CSR_MSTATUS, MSTATUS_MPP_MASK | MPIE | MIE);
        assert (irq);
        write_csr(CSR_MIE, 0);
        assert (!irq && !wake && masked);

        instruction = {FCSR, 5'd0, 3'd2, 5'd1, SYSTEM}; // frcsr x1
        #1;
        assert (illegal && !fp_enabled);
        write_csr(CSR_MSTATUS, 1 << MSTATUS_FS_LSB);
        write_csr(FCSR, 32'h41); // RDN and NX
        accrued = 5'h10; // NV
        @(negedge clk);
        accrued = 0;
        check_csr(FCSR, 32'h51);
        check_csr(12'h001, 1 | 16); // fflags NX and NV
        check_csr(12'h002, 2); // frm RDN
        assert (fp_enabled && frm == 2);
        write_csr(FCSR, 0);
        check_csr(FCSR, 0);
        // With FS enabled every implemented address can be read.
        // A write to a read-only alias still traps, even with rs1 zero.
        for (int i = 0; i < 4096; i++) begin
            csridx_t idx;
            logic implemented;
            idx = csridx_t'(i);
            implemented = idx inside {
                12'h001, 12'h002, 12'h003, // fflags, frm, fcsr
                CSR_MSTATUS, CSR_MISA, CSR_MIE, CSR_MTVEC, CSR_MSTATUSH,
                CSR_MSCRATCH, CSR_MEPC, CSR_MCAUSE, CSR_MTVAL, CSR_MIP,
                CSR_MCYCLE, CSR_MCYCLEH, CSR_MINSTRET, CSR_MINSTRETH,
                CSR_MHARTID, CSR_MWBERR,
                12'h306, 12'h30a, 12'h31a, 12'h320, // counter and environment controls
                12'hc00, 12'hc80, 12'hc02, 12'hc82, // cycle and instret aliases
                12'hf11, 12'hf12, 12'hf13, 12'hf15 // machine IDs and mconfigptr
            };
            instruction = {idx, 5'd0, 3'd2, 5'd1, SYSTEM}; // csrrs x1,idx,zero
            #1;
            assert (illegal == !implemented && $onehot0(reads))
            else begin
                $fatal(1, "CSR %h implemented=%b illegal=%b reads=%h", idx, implemented, illegal, reads);
            end
            instruction = {idx, 5'd0, 3'd1, 5'd1, SYSTEM}; // csrrw x1,idx,zero
            #1;
            assert (illegal == (!implemented || &idx[11:10]));
        end
        $display("PASS forge_csr");
        $finish;
    end
endmodule
