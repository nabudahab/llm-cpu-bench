`timescale 1ns/1ps
`include "core_uarch_pkg.vh"

// csr_file with HART_ID = 5 on a 100 MHz clock. Directed accesses and events run in the
// order of the tasks below, each of which leaves mstatus.MIE clear. Checks: which of the
// 4096 addresses exist; reset values, writable bits and read-only registers; mstatus.FS
// and the accrual of floating-point flags; the counters with inhibition, carries and
// writes; trap entry, mret and both mtvec modes; and all combinations of pending and
// enabled interrupts with their priority, mip and wake.
// Run: make sim source/core_tiles/vela/core.toml BENCH=csr_file_tb
module csr_file_tb;
    localparam logic [31:0] HART_ID = 32'd5;

    localparam logic [11:0] FFLAGS = 12'h001;
    localparam logic [11:0] FRM = 12'h002;
    localparam logic [11:0] FCSR = 12'h003;
    localparam logic [11:0] MSTATUS = 12'h300;
    localparam logic [11:0] MISA = 12'h301;
    localparam logic [11:0] MIE = 12'h304;
    localparam logic [11:0] MTVEC = 12'h305;
    localparam logic [11:0] MCOUNTINHIBIT = 12'h320;
    localparam logic [11:0] MSCRATCH = 12'h340;
    localparam logic [11:0] MEPC = 12'h341;
    localparam logic [11:0] MCAUSE = 12'h342;
    localparam logic [11:0] MTVAL = 12'h343;
    localparam logic [11:0] MIP = 12'h344;
    localparam logic [11:0] MCYCLE = 12'hb00;
    localparam logic [11:0] MINSTRET = 12'hb02;
    localparam logic [11:0] MCYCLEH = 12'hb80;
    localparam logic [11:0] MINSTRETH = 12'hb82;
    localparam logic [11:0] CYCLE = 12'hc00;
    localparam logic [11:0] INSTRET = 12'hc02;
    localparam logic [11:0] CYCLEH = 12'hc80;
    localparam logic [11:0] INSTRETH = 12'hc82;
    localparam logic [11:0] MHARTID = 12'hf14;

    // MPP reads as machine mode in every value of mstatus.
    localparam logic [31:0] MPP = 32'h00001800;
    localparam logic [31:0] FS_DIRTY = 32'h80006000; // with SD
    localparam logic [31:0] MIE_BIT = 32'h00000008;
    localparam logic [31:0] MPIE_BIT = 32'h00000080;

    logic clk = 1'b0;
    logic rst = 1'b1;
    logic [11:0] address = '0;
    logic read_valid;
    logic [31:0] read_data;
    logic write_enable = 1'b0;
    logic [31:0] write_data = '0;
    logic trap_enter = 1'b0;
    logic [31:0] trap_cause = '0;
    logic [31:0] trap_value = '0;
    logic [31:2] trap_pc = '0;
    logic mret = 1'b0;
    logic [31:2] trap_target;
    logic [31:2] mepc;
    logic soft_irq = 1'b0;
    logic timer_irq = 1'b0;
    logic external_irq = 1'b0;
    logic wake;
    logic interrupt_pending;
    logic [3:0] interrupt_cause;
    logic none_enabled;
    logic [1:0] retired = '0;
    logic fp_dirty = 1'b0;
    logic [4:0] fp_flags = '0;
    logic fp_off;
    logic [2:0] frm;
    logic frm_reserved;

    csr_file #(.HART_ID(HART_ID)) DUT (
        .clk(clk), .rst(rst), .address(address), .read_valid(read_valid), .read_data(read_data),
        .write_enable(write_enable), .write_data(write_data), .trap_enter(trap_enter), .trap_cause(trap_cause),
        .trap_value(trap_value), .trap_pc(trap_pc), .mret(mret), .trap_target(trap_target), .mepc(mepc),
        .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq), .wake(wake),
        .interrupt_pending(interrupt_pending), .interrupt_cause(interrupt_cause), .none_enabled(none_enabled),
        .retired(retired), .fp_dirty(fp_dirty), .fp_flags(fp_flags), .fp_off(fp_off), .frm(frm),
        .frm_reserved(frm_reserved)
    );
    always #5 clk = !clk;

    // Every task starts and ends just after a falling edge.
    task automatic write(input logic [11:0] csr, input logic [31:0] value);
        address = csr;
        write_data = value;
        write_enable = 1'b1;
        @(negedge clk);
        write_enable = 1'b0;
    endtask

    task automatic expect_csr(input logic [11:0] csr, input logic [31:0] expected);
        address = csr;
        #1;
        assert (read_valid === 1'b1 && read_data === expected)
            else begin
                $fatal(1, "CSR %h: valid %b value %h, expected %h", csr, read_valid, read_data, expected);
            end
    endtask

    // Writes ones, zeros and random values; only the bits of writable follow them, and
    // the others read as fixed.
    task automatic check_register(input logic [11:0] csr, input logic [31:0] writable, input logic [31:0] fixed);
        logic [31:0] value;
        for (int i = 0; i < 20; i++) begin
            value = i == 0 ? 32'hffffffff : i == 1 ? 32'h0 : $urandom;
            write(csr, value);
            expect_csr(csr, (value & writable) | fixed);
        end
        write(csr, '0);
    endtask

    function automatic bit exists(input logic [11:0] csr, input bit floating_point);
        if (csr inside {FFLAGS, FRM, FCSR}) begin
            return floating_point;
        end
        return csr inside {
            MSTATUS, MISA, MIE, MTVEC, MCOUNTINHIBIT, MSCRATCH, MEPC, MCAUSE, MTVAL, MIP,
            MCYCLE, MINSTRET, MCYCLEH, MINSTRETH, CYCLE, INSTRET, CYCLEH, INSTRETH, MHARTID,
            12'h306, // mcounteren
            12'h30a, // menvcfg
            12'h310, // mstatush
            12'h31a, // menvcfgh
            [12'h323 : 12'h33f], // mhpmevent3 to 31
            [12'hb03 : 12'hb1f], // mhpmcounter3 to 31
            [12'hb83 : 12'hb9f], // mhpmcounter3h to 31h
            [12'hf11 : 12'hf13], // mvendorid, marchid, mimpid
            12'hf15  // mconfigptr
        };
    endfunction

    task automatic check_addresses(input bit floating_point);
        for (int csr = 0; csr < 4096; csr++) begin
            address = 12'(csr);
            #1;
            assert (read_valid === exists(12'(csr), floating_point))
                else begin
                    $fatal(1, "CSR %h: valid %b with FS %b", csr, read_valid, floating_point);
                end
        end
        @(negedge clk);
    endtask

    task automatic check_reset_values();
        expect_csr(MSTATUS, MPP);
        expect_csr(MIE, '0);
        expect_csr(MIP, '0);
        expect_csr(MTVEC, '0);
        expect_csr(MCAUSE, '0);
        expect_csr(MCOUNTINHIBIT, '0);
        expect_csr(MINSTRET, '0);
        expect_csr(MINSTRETH, '0);
        expect_csr(MCYCLEH, '0);
        assert (fp_off && none_enabled && !wake && !interrupt_pending && frm == '0)
            else begin
                $fatal(1, "outputs after reset: fp_off %b none_enabled %b wake %b pending %b frm %0d", fp_off,
                    none_enabled, wake, interrupt_pending, frm);
            end
    endtask

    task automatic check_registers();
        logic [31:0] value;
        expect_csr(MISA, 32'h4000112b); // RV32 with A, B, D, F, I and M
        expect_csr(MHARTID, HART_ID);
        check_register(MISA, 32'h0, 32'h4000112b);
        check_register(MIE, 32'h00000888, '0);
        check_register(MTVEC, 32'hfffffffd, '0);
        check_register(MCOUNTINHIBIT, 32'h00000005, '0);
        check_register(MSCRATCH, 32'hffffffff, '0);
        check_register(MEPC, 32'hfffffffc, '0);
        check_register(MCAUSE, 32'hffffffff, '0);
        check_register(MTVAL, 32'hffffffff, '0);
        check_register(12'h306, '0, '0);
        check_register(12'h323, '0, '0);
        check_register(12'hb1f, '0, '0);
        check_register(12'hb83, '0, '0);
        for (int i = 0; i < 40; i++) begin
            value = i == 0 ? 32'hffffffff : $urandom;
            write(MSTATUS, value);
            // SD summarizes FS.
            expect_csr(MSTATUS, (value & 32'h00006088) | MPP | (value[14:13] == 2'd3 ? 32'h80000000 : 32'h0));
            assert (fp_off === (value[14:13] == 2'd0))
                else begin
                    $fatal(1, "fp_off %b with FS %0d", fp_off, value[14:13]);
                end
        end
        write(MSTATUS, '0);
    endtask

    task automatic check_floating_point();
        logic [4:0] accrued;
        // Each floating-point register sets FS to dirty and shares its bits with fcsr.
        write(MSTATUS, 32'h00002000);
        expect_csr(FCSR, '0);
        write(FRM, 32'hfffffffb);
        expect_csr(FRM, 32'd3);
        expect_csr(FCSR, 32'h60);
        expect_csr(MSTATUS, FS_DIRTY | MPP);
        write(MSTATUS, 32'h00004000);
        write(FFLAGS, 32'hfffffff5);
        expect_csr(FFLAGS, 32'h15);
        expect_csr(FCSR, 32'h75);
        expect_csr(MSTATUS, FS_DIRTY | MPP);
        write(MSTATUS, 32'h00002000);
        write(FCSR, 32'hffffff4a);
        expect_csr(FCSR, 32'h4a);
        expect_csr(FFLAGS, 32'h0a);
        expect_csr(FRM, 32'd2);
        expect_csr(MSTATUS, FS_DIRTY | MPP);
        assert (frm === 3'd2)
            else begin
                $fatal(1, "frm output %0d, expected 2", frm);
            end
        for (int mode = 0; mode < 8; mode++) begin
            write(mode[0] ? FRM : FCSR, mode[0] ? 32'(mode) : 32'(mode) << 5);
            assert (frm === 3'(mode) && frm_reserved === (mode > 4))
                else begin
                    $fatal(1, "mode %0d: frm %0d reserved %b", mode, frm, frm_reserved);
                end
        end
        for (int mode = 0; mode < 8; mode++) begin
            write(mode[0] ? FCSR : FRM, mode[0] ? 32'(mode) << 5 : 32'(mode));
            assert (frm === 3'(mode) && frm_reserved === (mode > 4))
                else begin
                    $fatal(1, "mode %0d: frm %0d reserved %b", mode, frm, frm_reserved);
                end
        end
        write(FRM, 32'd2);

        // Flags accrue and set FS to dirty.
        write(FFLAGS, '0);
        accrued = '0;
        for (int i = 0; i < 40; i++) begin
            write(MSTATUS, 32'h00002000);
            fp_flags = i < 5 ? 5'd1 << i : 5'($urandom);
            accrued |= fp_flags;
            @(negedge clk);
            expect_csr(MSTATUS, fp_flags != '0 ? FS_DIRTY | MPP : 32'h00002000 | MPP);
            fp_flags = '0;
            expect_csr(FFLAGS, 32'(accrued));
            if (i % 8 == 7) begin
                write(FFLAGS, '0);
                accrued = '0;
            end
        end
        write(MSTATUS, 32'h00002000);
        fp_dirty = 1'b1;
        @(negedge clk);
        fp_dirty = 1'b0;
        expect_csr(MSTATUS, FS_DIRTY | MPP);
        write(FCSR, '0);
        write(MSTATUS, '0);
    endtask

    // Reads a counter through both of its addresses.
    task automatic expect_counter(input logic [11:0] csr, input logic [63:0] expected);
        expect_csr(csr, expected[31:0]);
        expect_csr(csr | 12'h080, expected[63:32]);
        expect_csr(csr | 12'h100, expected[31:0]);
        expect_csr(csr | 12'h180, expected[63:32]);
    endtask

    task automatic check_counters();
        logic [63:0] expected;
        // A write replaces the count of its own cycle.
        write(MCOUNTINHIBIT, 32'd1);
        write(MCYCLEH, 32'h12345678);
        write(MCYCLE, 32'hfffffffd);
        repeat (3) begin
            @(negedge clk);
        end
        expect_counter(MCYCLE, 64'h12345678fffffffd);
        write(MCOUNTINHIBIT, 32'd0);
        for (int i = 0; i < 6; i++) begin
            expect_counter(MCYCLE, 64'h12345678fffffffd + 64'(i));
            @(negedge clk);
        end
        write(MCYCLE, 32'h00000100);
        expect_counter(MCYCLE, 64'h1234567900000100);

        // Retired instructions reach minstret one cycle late.
        write(MINSTRETH, 32'h00000007);
        write(MINSTRET, 32'hfffffff0);
        expected = 64'h7fffffff0;
        for (int i = 0; i < 100; i++) begin
            retired = 2'($urandom_range(2));
            @(negedge clk);
            expect_counter(MINSTRET, expected);
            expected += 64'(retired);
        end
        retired = '0;
        @(negedge clk);
        expect_counter(MINSTRET, expected);

        // The instruction that writes minstret is not counted.
        retired = 2'd1;
        write(MINSTRET, 32'd1000);
        retired = '0;
        repeat (2) begin
            @(negedge clk);
        end
        expect_csr(MINSTRET, 32'd1000);
        write(MCOUNTINHIBIT, 32'd4);
        retired = 2'd2;
        repeat (5) begin
            @(negedge clk);
        end
        retired = '0;
        @(negedge clk);
        expect_csr(MINSTRET, 32'd1000);
        write(MCOUNTINHIBIT, 32'd0);
    endtask

    task automatic check_traps();
        logic [31:0] cause;
        logic [31:0] value;
        logic [31:0] pc;
        logic [31:0] vector;
        logic enabled;
        for (int i = 0; i < 200; i++) begin
            enabled = 1'($urandom);
            vector = $urandom & 32'hfffffffd;
            pc = $urandom & 32'hfffffffc;
            value = $urandom;
            // Codes that Prism raises: exceptions 0 to 11 and interrupts 3, 7 and 11
            cause = $urandom_range(1) != 0 ? 32'($urandom_range(11)) : 32'h80000003 + 32'(4 * $urandom_range(2));
            write(MTVEC, vector);
            write(MSTATUS, enabled ? MIE_BIT : 32'h0);
            trap_enter = 1'b1;
            trap_cause = cause;
            trap_value = value;
            trap_pc = pc[31:2];
            #1;
            assert ({trap_target, 2'b00} === (vector & 32'hfffffffc) +
                ((vector[0] && cause[31]) ? 32'(cause[3:0]) * 4 : 32'h0))
                else begin
                    $fatal(1, "mtvec %h cause %h: target %h", vector, cause, {trap_target, 2'b00});
                end
            @(negedge clk);
            trap_enter = 1'b0;
            expect_csr(MEPC, pc);
            expect_csr(MCAUSE, cause);
            expect_csr(MTVAL, value);
            expect_csr(MSTATUS, MPP | (enabled ? MPIE_BIT : 32'h0));
            assert ({mepc, 2'b00} === pc)
                else begin
                    $fatal(1, "mepc output %h, expected %h", {mepc, 2'b00}, pc);
                end
            mret = 1'b1;
            @(negedge clk);
            mret = 1'b0;
            expect_csr(MSTATUS, MPP | MPIE_BIT | (enabled ? MIE_BIT : 32'h0));
        end
        write(MSTATUS, '0);
        write(MTVEC, '0);
    endtask

    task automatic check_interrupts();
        logic [2:0] requests; // external, timer, software
        logic [2:0] enables;
        logic [2:0] active;
        logic global_enable;
        logic [3:0] cause;
        for (int i = 0; i < 128; i++) begin
            {global_enable, enables, requests} = 7'(i);
            active = requests & enables;
            write(MSTATUS, global_enable ? MIE_BIT : 32'h0);
            write(MIE, {20'b0, enables[2], 3'b0, enables[1], 3'b0, enables[0], 3'b0});
            assert (none_enabled === (enables == '0))
                else begin
                    $fatal(1, "none_enabled %b with mie %b", none_enabled, enables);
                end
            {external_irq, timer_irq, soft_irq} = requests;
            repeat (3) begin
                @(negedge clk);
            end
            expect_csr(MIP, {20'b0, requests[2], 3'b0, requests[1], 3'b0, requests[0], 3'b0});
            assert (wake === (active != '0) && interrupt_pending === (active != '0 && global_enable))
                else begin
                    $fatal(1, "mie %b mip %b MIE %b: wake %b pending %b", enables, requests, global_enable, wake,
                        interrupt_pending);
                end
            // The privileged specification orders external, software, timer.
            cause = active[2] ? 4'd11 : active[0] ? 4'd3 : 4'd7;
            assert (active == '0 || interrupt_cause === cause)
                else begin
                    $fatal(1, "mie %b mip %b: cause %0d, expected %0d", enables, requests, interrupt_cause, cause);
                end
        end
        // Trap entry closes interrupts while the request stays, and mret opens them again.
        trap_cause = 32'h8000000b;
        trap_enter = 1'b1;
        @(negedge clk);
        trap_enter = 1'b0;
        repeat (2) begin
            @(negedge clk);
        end
        assert (!interrupt_pending && wake)
            else begin
                $fatal(1, "in a handler: pending %b wake %b", interrupt_pending, wake);
            end
        mret = 1'b1;
        @(negedge clk);
        mret = 1'b0;
        repeat (2) begin
            @(negedge clk);
        end
        assert (interrupt_pending)
            else begin
                $fatal(1, "no interrupt after mret");
            end
        write(MIP, '0); // the requests own these bits
        expect_csr(MIP, 32'h00000888);
        {external_irq, timer_irq, soft_irq} = 3'b000;
        write(MSTATUS, '0);
        write(MIE, '0);
    endtask

    initial begin
        for (int pass = 0; pass < 2; pass++) begin // the second one starts from used registers
            rst = 1'b1;
            repeat (2) begin
                @(negedge clk);
            end
            rst = 1'b0;
            check_reset_values();
            check_addresses(1'b0);
            write(MSTATUS, 32'h00002000);
            check_addresses(1'b1);
            write(MSTATUS, '0);
            check_registers();
            check_floating_point();
            check_counters();
            check_traps();
            check_interrupts();
            write(MSTATUS, 32'hffffffff);
            write(FCSR, 32'hff);
            write(MIE, 32'hffffffff);
            write(MTVEC, 32'hffffffff);
            write(MCOUNTINHIBIT, 32'hffffffff);
        end
        $display("PASS: csr_file_tb");
        $finish;
    end
endmodule
