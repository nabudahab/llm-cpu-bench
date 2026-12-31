`timescale 1ns/1ps
`include "tile_selection.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Apex worker core_tile masked-WFI testbench (inactive retirement stream).
// Checks wrong-path WFI skip, timer wake with global MIE=0, ordinary masked WFI,
// and opt-in terminal cleanup (+FINISH_ON_WFI) ensuring dirty D$ writeback before flushed.
// Run: make sim configs/apex_het4.toml BENCH=core_tile_tb.sv
module core_tile_tb #(
    parameter bit PROGRAM = 0,
    parameter string CASE = ""
);
    bit done = 1'b0;
    logic clk = 0;
    logic n_rst = 0;
    logic timer_irq = 0;
    cache_fabric_if bus();
    coherent_bus_if coherent();
    datapath_report_if report();
    logic halted;
    logic flushed;
    logic [31:0] memory[256];
    int instruction_age = 0;
    int data_age = 0;
    int writes = 0;
    int cycles = 0;
    bit finish_enabled;

    always #5 begin
        if (!done) begin
            clk = !clk;
        end
    end

    assign coherent.shared = 1'b0;
    assign coherent.upgrade_wait = 1'b0;
    assign coherent.lock_wait = 1'b0;
    assign coherent.snoop_command = coherence_pkg::SNOOP_NONE;
    assign coherent.snoop_address = '0;

    core_tile #(.RESET_PC(32'h80000000)) DUT (
        .clk(clk), .n_rst(n_rst), .cache_bus(bus), .coherent(coherent), .report(report),
        .halted(halted), .flushed(flushed), .timer_irq(timer_irq),
        .soft_irq(1'b0), .external_irq(1'b0)
    );

    assign bus.instruction_wait = !n_rst || instruction_age < 5;
    assign bus.data_wait = !n_rst || data_age < 17;
    assign bus.instruction_error = 0;
    assign bus.data_error = 0;
    assign bus.instruction_data = {memory[bus.instruction_address[9:2] + 1],
        memory[bus.instruction_address[9:2]]};
    assign bus.data_read_data = {memory[bus.data_address[9:2] + 1],
        memory[bus.data_address[9:2]]};

    always @(posedge clk) begin
        if (n_rst) begin
            cycles++;
            if (!bus.instruction_read || !bus.instruction_wait) begin
                instruction_age <= 0;
            end
            else begin
                instruction_age <= instruction_age + 1;
            end
            if (!(bus.data_read || bus.data_write) || !bus.data_wait) begin
                data_age <= 0;
            end
            else begin
                data_age <= data_age + 1;
            end
            if (bus.data_write && !bus.data_wait) begin
                writes++;
                for (int lane = 0; lane < 8; lane++) begin
                    if (bus.data_mask[lane]) begin
                        memory[(bus.data_address[9:0] + lane) >> 2][8*(lane % 4) +: 8]
                            <= bus.data_write_data[8*lane +: 8];
                    end
                end
            end
            if (flushed) begin
                assert (halted && !bus.instruction_read && !bus.data_read && !bus.data_write)
                else begin
                    $fatal(1, "Cleanup acknowledged with live traffic");
                end
            end
            assert (cycles < 25000)
            else begin
                $fatal(1, "Masked-WFI tile timeout");
            end
        end
    end

    initial begin
        assert (!PROGRAM && (CASE == "" || CASE == "masked_wfi"))
        else begin
            $fatal(1, "Select the masked_wfi case with PROGRAM=0");
        end
        finish_enabled = $test$plusargs("FINISH_ON_WFI");
        memory = '{default:32'h00000013};
        memory[64] = 0;
        memory[65] = 0;
        memory[0] = 32'h0080006f; // jal x0,+8; skip wrong-path WFI
        memory[1] = 32'h10500073; // wfi
        memory[2] = 32'h08000293; // addi x5,x0,128
        memory[3] = 32'h30429073; // csrrw x0,mie,x5
        memory[4] = 32'h10500073; // wfi; wakes on timer_irq with MIE=0
        memory[5] = 32'h80000337; // lui x6,0x80000
        memory[6] = 32'h05500393; // addi x7,x0,85
        memory[7] = 32'h10732023; // sw x7,256(x6)
        memory[8] = 32'h30405073; // csrrwi x0,mie,0
        memory[9] = 32'h10500073; // wfi
        memory[10] = 32'h10032023; // sw x0,256(x6); suppressed
        repeat (4) @(negedge clk);
        n_rst = 1;
        repeat (150) @(negedge clk);
        assert (!halted && !flushed && writes == 0)
        else begin
            $fatal(1, "Wrong-path or enabled-source WFI terminated");
        end
        timer_irq = 1;
        if (finish_enabled) begin
            wait (halted);
            wait (flushed);
            @(negedge clk);
            #3;
            assert (memory[64] == 'h55 && writes > 0)
            else begin
                $fatal(1, "RAM result mismatch: %08x writes=%0d", memory[64], writes);
            end
            repeat (5) @(negedge clk);
            assert (halted && flushed && memory[64] == 'h55)
            else begin
                $fatal(1, "Completion did not persist");
            end
        end
        else begin
            repeat (300) @(negedge clk);
            assert (!halted && !flushed && writes == 0 && memory[64] == 0)
            else begin
                $fatal(1, "Ordinary masked WFI terminated or wrote back");
            end
        end
        n_rst = 0;
        repeat (2) @(negedge clk);
        #1;
        assert (!halted && !flushed)
        else begin
            $fatal(1, "Reset retained terminal completion");
        end
        $display("PASS core_tile_tb CASE=masked_wfi enabled=%0d writes=%0d cycles=%0d", finish_enabled, writes, cycles);
        done = 1'b1;
        $finish;
    end
endmodule
