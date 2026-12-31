`timescale 1ns/1ps
`include "cache_fabric_if.vh"
`include "memory_map_pkg.vh"

// Drive the fetch port with a fixed RAM response and a delayed ROM responder.
// Check stall stability, the reset overlay, redirects past a discarded miss,
// a redirect on the ROM fill edge, beat order, hits and access faults.
// Run: make sim configs/forge.toml BENCH=stream_fetch_tb
module stream_fetch_tb;
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import memory_map_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    logic advance = 0;
    word_t next_pc;
    logic valid = 0;
    word_t current_pc;
    logic ready;
    logic error;
    word_t [2:0] instructions;
    cache_fabric_if fabric();
    stream_fetch dut (.*);
    always #5 clk = !clk;

    // Changing the returned beat distinguishes the overlay from normal ROM.
    localparam beat_t OVERLAY = 64'h000000130400006f; // jal zero,+64 / nop
    localparam beat_t NORMAL = 64'h0000001300000513; // addi a0,zero,0 / nop
    localparam word_t A = 32'h00100513; // addi a0,zero,1
    localparam word_t B = 32'h00008067; // ret
    localparam word_t C = 32'h00200513; // addi a0,zero,2
    localparam word_t D = 32'h00300513; // addi a0,zero,3
    assign fabric.fetch_beats = {D, C, B, A};

    task automatic fetch(input word_t address);
        next_pc = address;
        advance = 1;
        @(negedge clk);
        current_pc = address;
        valid = 1;
        advance = 0;
        #1;
    endtask

    task automatic respond(input word_t address, input beat_t pair);
        repeat (2) @(negedge clk);
        assert (fabric.instruction_read && fabric.instruction_address === address);
        fabric.instruction_wait = 0;
        fabric.instruction_data = pair;
        @(negedge clk);
        fabric.instruction_wait = 1;
        assert (!fabric.instruction_read);
    endtask

    initial begin
        fabric.instruction_wait = 1;
        fabric.instruction_error = 0;
        @(negedge clk);
        n_rst = 1;
        fetch(BOOT_ROM_BASE);
        assert (!ready);
        respond(BOOT_ROM_BASE, OVERLAY);
        assert (ready && !error && instructions[1:0] === OVERLAY);

        // A discarded miss stays on the blocking channel until its response.
        fetch(BOOT_ROM_BASE + 64);
        assert (!ready);
        @(negedge clk);
        valid = 0;
        fetch(RAM_BASE + 8);
        assert (ready && !error && instructions === {A, D, C} && fabric.fetch_offset == 8);
        respond(BOOT_ROM_BASE + 64, NORMAL);
        fetch(RAM_BASE + 12);
        assert (ready && !error && instructions === {B, A, D});
        fetch(RAM_BASE + 16);
        assert (ready && !error && instructions === {C, B, A});
        fetch(RAM_BASE + 20);
        assert (ready && !error && instructions === {D, C, B});
        fetch(BOOT_ROM_BASE + 64);
        assert (ready && !error && instructions[1:0] === NORMAL);
        fetch(BOOT_ROM_BASE + 68);
        assert (ready && !error && instructions[0] === NORMAL[63:32]);
        fetch(BOOT_ROM_BASE);
        assert (!ready);
        respond(BOOT_ROM_BASE, NORMAL);
        assert (ready && !error && instructions[1:0] === NORMAL);
        // An offset of 512 bytes aliases the same 64-entry buffer slot.
        // Start the upper word on the edge that installs the lower word.
        if (soc_config_pkg::BOOT_ROM_BYTES >= 584) begin
            fetch(BOOT_ROM_BASE + 576);
            assert (!ready);
            @(negedge clk);
            assert (fabric.instruction_read && fabric.instruction_address == BOOT_ROM_BASE + 576);
            valid = 0;
            fabric.instruction_wait = 0;
            fabric.instruction_data = {D, C};
            fetch(BOOT_ROM_BASE + 580);
            fabric.instruction_wait = 1;
            assert (ready && !error && instructions[0] === D);

            fetch(BOOT_ROM_BASE + 64);
            assert (!ready);
            respond(BOOT_ROM_BASE + 64, NORMAL);
            assert (ready && !error && instructions[1:0] === NORMAL);
        end

        fetch(MMIO_BASE);
        assert (ready && error && !fabric.instruction_read);
        n_rst = 0;
        @(negedge clk);
        n_rst = 1;
        fetch(BOOT_ROM_BASE + 64);
        assert (!ready);
        $display("PASS stream_fetch");
        $finish;
    end
endmodule
