`timescale 1ns/1ps
`include "tile_selection.vh"
`include "memory_map_pkg.vh"
`include "trap_causes_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Run a direct-mode interrupt handler from synchronous parallel RAM.
// Cancel a delayed, consuming device read by reset. Interrupt the retry
// while it waits. Check single completion, the saved PC and cause, and
// the data used after MRET and FENCE.I. An uncontended store arbiter
// checks the first usable FSW slot and bypasses it to the next load.
// RAM refills and data accesses share the local read port. Delay LR.W
// for three peer writes, then grant it alongside the next load lookup.
// Run: make sim configs/swift.toml BENCH=swift_core_tb.sv
module swift_core_tb;
    import riscv_pkg::*;
    import trap_causes_pkg::*;

    localparam word_t BASE = memory_map_pkg::RAM_BASE;
    localparam word_t RESUME = BASE + 28; // FENCE.I follows the load.
    localparam word_t DEVICE_VALUE = 20;
    localparam word_t DATA = BASE + 120; // Word 30, separate from the code.
    localparam word_t TIMER_CAUSE = INTERRUPT_BIT | IRQ_TIMER;

    logic clk = 0;
    logic n_rst = 0;
    logic timer_irq = 0;
    logic halted;
    logic flushed;
    cache_fabric_if cache_bus();
    coherent_bus_if coherent();
    datapath_report_if #(.LANES(3)) report();
    word_t program_words[32];
    logic [2:0] delay_edges;
    int reads = 0;
    int writes = 0;
    int traps = 0;
    int stores = 0;
    logic grant;
    logic saved_pc = 0;
    logic saved_cause = 0;
    logic reloaded = 0;
    logic reserved = 0;
    logic continued = 0;
    logic peer_write;
    int peer_writes = 0;
    int grants = 0;
    localparam int CONTENDERS = 3; // Other harts served before LR.W.
    localparam word_t SUM = 32'h4228_0000; // 42.0f
    word_t stored;
    logic [63:0] ram_data;

    always #5 clk = !clk;

    swift_core #(.RESET_PC(BASE)) dut (
        .clk(clk), .n_rst(n_rst), .soft_irq(1'b0), .timer_irq(timer_irq), .external_irq(1'b0),
        .cache_bus(cache_bus), .coherent(coherent), .report(report), .halted(halted), .flushed(flushed)
    );

    // The first store gets the next slot. Between that store and
    // the reservation, each denied slot changes the target word.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            grant <= 0;
        end
        else begin
            grant <= coherent.next_store && (stores == 0 || peer_writes == CONTENDERS - 1);
        end
    end

    assign peer_write = coherent.parallel_request.valid && coherent.parallel_request.atomic && !grant;

    // A store on the lookup edge takes precedence over the old word.
    assign coherent.parallel_reply = '{grant: grant, data: ram_data, default: '0};
    always_ff @(posedge clk) begin
        if (coherent.lookahead_address[31:3] == DATA[31:3]) begin
            ram_data <= {32'b0, stored};
            if (peer_write) begin
                ram_data <= {32'b0, stored + 1'b1};
            end
            else if (grant && coherent.parallel_request.valid && !coherent.parallel_request.atomic) begin
                ram_data <= coherent.parallel_request.data;
            end
        end
        else begin
            ram_data <= {program_words[{coherent.lookahead_address[6:3], 1'b1}],
                program_words[{coherent.lookahead_address[6:3], 1'b0}]};
        end
    end

    always @(posedge clk) begin
        if (coherent.parallel_request.valid && coherent.parallel_request.atomic) begin
            if (coherent.parallel_request.operation != LR ||
                    coherent.parallel_request.address !== DATA) begin
                $fatal(1, "Expected LR.W at %h, received %h", DATA, coherent.parallel_request);
            end
            if (grant) begin
                grants <= grants + 1;
            end
            else begin
                stored <= stored + 1'b1;
                peer_writes <= peer_writes + 1;
            end
        end
        else if (coherent.parallel_request.valid) begin
            if (!grant) begin
                $fatal(1, "FSW did not request the first available slot");
            end
            // The handler increments the device value. FADD doubles it.
            if (coherent.parallel_request.address != DATA ||
                coherent.parallel_request.lanes != 8'h0f ||
                coherent.parallel_request.data[31:0] != SUM) begin
                $fatal(1, "Wrong dependent FSW request %h", coherent.parallel_request);
            end
            stored <= coherent.parallel_request.data[31:0];
            stores <= stores + 1;
        end
    end

    always @(posedge clk) begin
        if (cache_bus.instruction_read) begin
            $fatal(1, "RAM refill used the blocking bus at %h", cache_bus.instruction_address);
        end
    end
    assign cache_bus.instruction_wait = 0;
    assign cache_bus.instruction_error = 1;
    assign cache_bus.instruction_data = '0;
    assign cache_bus.data_error = 0;
    assign cache_bus.data_read_data = {32'b0, DEVICE_VALUE};
    assign cache_bus.data_wait = cache_bus.data_read && !(&delay_edges);

    always @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            delay_edges <= 0;
        end
        else if (cache_bus.data_wait) begin
            delay_edges <= delay_edges + 1;
        end
        else if (cache_bus.data_read) begin
            if (cache_bus.data_address != 0 || cache_bus.data_mask != 8'h0f) begin
                $fatal(1, "Lost device address or lanes");
            end
            reads <= reads + 1;
        end
        else if (cache_bus.data_write) begin
            if (cache_bus.data_address != 0 || cache_bus.data_mask != 8'hf0 ||
                cache_bus.data_write_data[63:32] != (DEVICE_VALUE + 1) * 2) begin
                $fatal(1, "Wrong store after interrupt, data %h", cache_bus.data_write_data);
            end
            writes <= writes + 1;
        end
    end

    always @(negedge clk) begin
        for (int lane = 0; lane < 3; lane++) begin
            if (report.retired[lane].valid) begin
                if (report.retired[lane].trap) begin
                    if (reads != 1 || report.retired[lane].pc != RESUME || report.retired[lane].cause != TIMER_CAUSE) begin
                        $fatal(1, "Unexpected trap at %h cause %h", report.retired[lane].pc, report.retired[lane].cause);
                    end
                    traps++;
                end
                if (report.retired[lane].rd_write && report.retired[lane].rd == 7) begin
                    saved_pc = report.retired[lane].rd_value == RESUME;
                end
                if (report.retired[lane].rd_write && report.retired[lane].rd == 12) begin
                    if (report.retired[lane].rd_value != SUM) begin
                        $fatal(1, "Load after FSW returned %h", report.retired[lane].rd_value);
                    end
                    reloaded = 1;
                end
                if (report.retired[lane].rd_write && report.retired[lane].rd == 13) begin
                    if (report.retired[lane].rd_value !== SUM + CONTENDERS) begin
                        $fatal(1, "LR.W expected %h, got %h", SUM + CONTENDERS, report.retired[lane].rd_value);
                    end
                    reserved = 1;
                end
                if (report.retired[lane].rd_write && report.retired[lane].rd == 14) begin
                    if (report.retired[lane].rd_value !== program_words[16]) begin
                        $fatal(1, "Load after LR.W expected %h, got %h",
                            program_words[16], report.retired[lane].rd_value);
                    end
                    continued = 1;
                end
                if (report.retired[lane].rd_write && report.retired[lane].rd == 28) begin
                    saved_cause = report.retired[lane].rd_value == TIMER_CAUSE;
                end
            end
        end
    end

    initial begin
        program_words[0] = 32'h0000_0297; // auipc t0,0
        program_words[1] = 32'h0402_8293; // addi t0,t0,64
        program_words[2] = 32'h3052_9073; // csrw mtvec,t0
        program_words[3] = 32'h0800_0313; // li t1,128
        program_words[4] = 32'h3043_1073; // csrw mie,t1
        program_words[5] = 32'h3004_6073; // csrsi mstatus,8
        program_words[6] = 32'h0000_2503; // lw a0,0(zero)
        program_words[7] = 32'h0000_100f; // fence.i
        program_words[8] = 32'h00a5_05b3; // add a1,a0,a0
        program_words[9] = 32'h00b0_2223; // sw a1,4(zero)
        program_words[10] = 32'h0000_60b7; // lui ra,6 (mstatus.FS)
        program_words[11] = 32'h3000_a073; // csrs mstatus,ra
        program_words[12] = 32'h0200_006f; // j BASE+80
        program_words[16] = 32'h3410_23f3; // csrr t2,mepc
        program_words[17] = 32'h3420_2e73; // csrr t3,mcause
        program_words[18] = 32'h0015_0513; // addi a0,a0,1
        program_words[19] = 32'h3020_0073; // mret
        program_words[20] = 32'hd005_70d3; // fcvt.s.w ft1,a0
        program_words[21] = 32'h0000_0013; // nop
        program_words[22] = 32'h0010_f153; // fadd.s ft2,ft1,ft1
        program_words[23] = 32'h0222_ac27; // fsw ft2,56(t0)
        program_words[24] = 32'h0382_a603; // lw a2,56(t0)
        program_words[25] = 32'h0382_8293; // addi t0,t0,56
        program_words[26] = 32'h1002_a6af; // lr.w a3,(t0)
        program_words[27] = 32'hfc82_a703; // lw a4,-56(t0)
        program_words[28] = 32'h0000_006f; // j .

        repeat (2) @(negedge clk);
        n_rst = 1;
        wait (cache_bus.data_read);
        repeat (2) @(negedge clk);
        n_rst = 0;
        @(negedge clk);
        if (cache_bus.data_read || reads != 0) begin
            $fatal(1, "Reset did not cancel the stalled read");
        end
        n_rst = 1;
        wait (cache_bus.data_read);
        @(negedge clk);
        timer_irq = 1;
        wait (traps != 0);
        timer_irq = 0;
        wait (reloaded && reserved && continued);
        if (grants != 1 || peer_writes != CONTENDERS) begin
            $fatal(1, "Expected one LR.W after %0d peer writes, got %0d and %0d", CONTENDERS, grants, peer_writes);
        end
        repeat (10) @(negedge clk);
        if (stores != 1) begin
            $fatal(1, "Expected one FSW, got %0d", stores);
        end
        if (reads != 1 || writes != 1 || traps != 1 || !saved_pc || !saved_cause) begin
            $fatal(1, "Read %0d write %0d trap %0d MEPC valid %b MCAUSE valid %b", reads, writes, traps, saved_pc, saved_cause);
        end
        $display("PASS swift_core_tb");
        $finish;
    end

    initial begin
        repeat (4096) @(negedge clk); // includes three valid-bit sweeps
        $fatal(1, "Timeout waiting for loads after the interrupt");
    end
endmodule
