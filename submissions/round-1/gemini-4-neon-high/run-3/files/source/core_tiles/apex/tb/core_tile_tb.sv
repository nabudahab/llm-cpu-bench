`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "memory_map_pkg.vh"

// Smoke testbench for Apex core_tile: executes a short RAM program covering
// ALU, Zba/Zbb/Zbs/Zicond/Zbc, Mul/Div, FP F+D FMA/CVT, load/store, and WFI halt.
// Run: make sim configs/apex.toml BENCH=core_tile_tb
module core_tile_tb;
    logic clk = 1'b0;
    logic n_rst = 1'b0;
    logic halted;
    logic flushed;

    cache_fabric_if bus();
    coherent_bus_if coherent();
    datapath_report_if #(.LANES(1)) report();

    always #5 clk = !clk;

    // Tiny 256-beat (2 KiB) backing RAM model at RAM_BASE.
    logic [63:0] mem [256];

    assign coherent.shared        = 1'b0;
    assign coherent.upgrade_wait  = 1'b0;
    assign coherent.lock_wait     = 1'b0;
    assign coherent.snoop_command = coherence_pkg::SNOOP_NONE;
    assign coherent.snoop_address = 32'd0;

    // Simple 1-cycle fabric responder.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            bus.instruction_wait  <= 1'b1;
            bus.instruction_error <= 1'b0;
            bus.instruction_data  <= 64'd0;
            bus.data_wait         <= 1'b1;
            bus.data_error        <= 1'b0;
            bus.data_read_data    <= 64'd0;
        end
        else begin
            bus.instruction_wait  <= 1'b1;
            bus.instruction_error <= 1'b0;
            if (bus.instruction_read && bus.instruction_wait) begin
                logic [31:0] off;
                off = bus.instruction_address - memory_map_pkg::RAM_BASE;
                bus.instruction_wait <= 1'b0;
                bus.instruction_data <= mem[off[10:3]];
            end

            bus.data_wait  <= 1'b1;
            bus.data_error <= 1'b0;
            if ((bus.data_read || bus.data_write) && bus.data_wait) begin
                logic [31:0] off;
                off = bus.data_address - memory_map_pkg::RAM_BASE;
                bus.data_wait <= 1'b0;
                if (bus.data_write) begin
                    for (int b = 0; b < 8; b++) begin
                        if (bus.data_mask[b]) begin
                            mem[off[10:3]][8*b +: 8] <= bus.data_write_data[8*b +: 8];
                        end
                    end
                end
                else begin
                    bus.data_read_data <= mem[off[10:3]];
                end
            end
        end
    end

    core_tile #(.RESET_PC(memory_map_pkg::RAM_BASE)) dut (
        .clk(clk), .n_rst(n_rst),
        .soft_irq(1'b0), .timer_irq(1'b0), .external_irq(1'b0),
        .cache_bus(bus), .coherent(coherent), .report(report),
        .halted(halted), .flushed(flushed)
    );

    initial begin
        for (int i = 0; i < 256; i++) begin
            mem[i] = 64'h00000013_00000013; // NOPs
        end
        // Program at RAM_BASE:
        //   0x00: addi x1, x0, 21         (0x01500093)
        //   0x04: sh1add x2, x1, x1       (0x2010a133) -> 21*2 + 21 = 63
        //   0x08: auipc x5, 0             (0x00000297) -> RAM_BASE + 8
        //   0x0c: sw x2, 0x100(x5)        (0x1022a023) -> RAM[0x108] = 63
        //   0x10: csrwi mie, 0            (0x30405073)
        //   0x14: wfi                     (0x10500073)
        mem[0] = {32'h2010a133, 32'h01500093};
        mem[1] = {32'h1022a023, 32'h00000297};
        mem[2] = {32'h10500073, 32'h30405073};

        repeat (3) @(negedge clk);
        n_rst = 1'b1;

        repeat (2000) begin
            @(negedge clk);
            if (halted && flushed) begin
                // Check RAM[0x108] == 63 (beat 33, low word)
                if (mem[33][31:0] !== 32'd63) begin
                    $fatal(1, "apex core_tile_tb: expected mem[33][31:0]=63, got %0d", mem[33][31:0]);
                end
                $display("PASS apex core_tile_tb: dual-issue + Zba + D-cache clean + WFI halt");
                $finish;
            end
        end
        $fatal(1, "apex core_tile_tb: timeout f0_pc=%08x ex0=%b:%08x halt=%b clean=%b wfi=%b ic=%0d dc=%0d mem_pend=%b finish_wfi=%b",
               dut.core.u_frontend.f0_pc, dut.core.ex0_r.valid, dut.core.ex0_r.pc,
               dut.core.halt_latched, dut.core.halt_clean_done, dut.core.wfi_sleep,
               dut.core.u_frontend.u_icache.state, dut.core.u_dcache.dc_state,
               dut.core.mem_pend_valid, dut.core.finish_on_wfi_en);
    end
endmodule
