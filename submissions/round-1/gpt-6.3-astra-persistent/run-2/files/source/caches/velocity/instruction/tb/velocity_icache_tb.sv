`include "cache_fabric_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// One Velocity instruction cache with a scripted blocking fabric. Stall the
// request and the consumer independently. Check both banks and the PC after
// replacement, redirects, refill faults and invalidation during a refill.
// Fill every addressable bit in a validity word and revisit the pairs.
// Invert the fabric beat to check that both banks store the caller's
// payload while branch classification still uses the original words.
// Run: make sim source/caches/velocity/instruction/component.toml
module velocity_icache_tb;
    import memory_map_pkg::*;

    localparam logic [31:0] OUTSIDE = RAM_BASE + soc_config_pkg::RAM_BYTES;
    // Pair the words to make swapped or stale fetch halves observable.
    localparam logic [63:0] PAIR_A = {32'h0011_0113, 32'h0000_0093}; // addi sp,sp,1 and li ra,0
    localparam logic [63:0] PAIR_B = {32'h0070_0513, 32'h0000_8067}; // li a0,7 and ret

    logic clk = 0;
    logic n_rst = 0;
    logic probe = 0;
    logic [31:0] probe_pc;
    logic ready;
    logic discard = 0;
    logic invalidate = 0;
    logic valid;
    logic fault;
    logic [31:0] pc;
    logic [63:0] line;
    logic extra_valid;
    logic [63:0] extra;
    logic take = 0;
    cache_fabric_if cache_bus();

    velocity_icache dut (
        .clk(clk), .n_rst(n_rst), .probe(probe), .probe_pc(probe_pc),
        .ready(ready), .discard(discard), .invalidate(invalidate),
        .valid(valid), .fault(fault), .pc(pc), .line(line), .extra(extra),
        .extra_valid(extra_valid), .take(take), .encoded(~cache_bus.instruction_data),
        .cache_bus(cache_bus)
    );

    always #5 begin
        clk = !clk;
    end

    task automatic fetch(input logic [31:0] location);
        probe = 1;
        probe_pc = location;
        do begin
            @(posedge clk);
            assert (!valid);
        end while (!ready);
        @(negedge clk);
        probe = 0;
        probe_pc = ~location;
    endtask

    task automatic refill(
        input logic [31:0] location,
        input logic [63:0] contents,
        input logic fail,
        input logic cancel,
        input logic clear
    );
        wait (cache_bus.instruction_read);
        repeat (3) begin
            @(negedge clk);
            assert (cache_bus.instruction_read && !valid);
            assert (cache_bus.instruction_address == location);
        end
        discard = cancel;
        invalidate = clear;
        @(negedge clk);
        discard = 0;
        invalidate = 0;
        assert (cache_bus.instruction_read && cache_bus.instruction_address == location);
        cache_bus.instruction_wait = 0;
        cache_bus.instruction_data = contents;
        cache_bus.instruction_error = fail;
        @(negedge clk);
        cache_bus.instruction_wait = 1;
        cache_bus.instruction_data = ~contents;
        cache_bus.instruction_error = 0;
        assert (!cache_bus.instruction_read);
    endtask

    task automatic consume(input logic [31:0] location, input logic [63:0] expected, input logic failed);
        repeat (3) begin
            @(posedge clk);
            assert (valid && !ready && !cache_bus.instruction_read);
            if (pc !== location || fault !== failed || (!failed && ~line !== expected)) begin
                $fatal(1, "Fetch expected %08x %016x fault %b, got %08x %016x fault %b",
                    location, expected, failed, pc, ~line, fault);
            end
        end
        @(negedge clk);
        take = 1;
        @(negedge clk);
        take = 0;
    endtask

    initial begin
        repeat (3000) begin
            @(posedge clk);
        end
        $fatal(1, "Instruction cache progress timeout");
    end

    initial begin
        cache_bus.instruction_wait = 1;
        cache_bus.instruction_data = 0;
        cache_bus.instruction_error = 0;
        repeat (3) begin
            @(negedge clk);
        end
        n_rst = 1;
        fetch(RAM_BASE + 4);
        refill(RAM_BASE, PAIR_A, 0, 0, 0);
        consume(RAM_BASE + 4, PAIR_A, 0);
        fetch(RAM_BASE);
        consume(RAM_BASE, PAIR_A, 0);

        // Either pair can contain a jump when the other is straight-line.
        fetch(RAM_BASE + 8);
        refill(RAM_BASE + 8, PAIR_B, 0, 0, 0);
        consume(RAM_BASE + 8, PAIR_B, 0);
        fetch(RAM_BASE);
        assert (extra_valid && ~extra == PAIR_B);
        consume(RAM_BASE, PAIR_A, 0);
        // An odd pair can reach the next even row, including
        // when the fetch starts at the second word.
        fetch(RAM_BASE + 16);
        refill(RAM_BASE + 16, PAIR_A, 0, 0, 0);
        consume(RAM_BASE + 16, PAIR_A, 0);
        fetch(RAM_BASE + 12);
        assert (extra_valid && ~extra == PAIR_A);
        consume(RAM_BASE + 12, PAIR_B, 0);
        // The last pair in a 128-byte region must not wrap to its first.
        fetch(RAM_BASE + 120);
        refill(RAM_BASE + 120, PAIR_A, 0, 0, 0);
        consume(RAM_BASE + 120, PAIR_A, 0);
        fetch(RAM_BASE + 124);
        assert (!extra_valid);
        consume(RAM_BASE + 124, PAIR_A, 0);
        // A refill uses the bitmap captured at its probe. The other
        // bits in the same word must survive an intervening discard.
        // Eight bytes form a pair. The low index bits select a word.
        for (int bank = 0; bank < 2; bank++) begin
            for (int slot = 1; slot < dut.GROUP; slot++) begin
                logic [31:0] offset;
                offset = (slot << (3 + dut.COLD_BITS)) + 8 * bank;
                if (offset < soc_config_pkg::RAM_BYTES) begin
                    fetch(RAM_BASE + offset);
                    refill(RAM_BASE + offset, slot[0] ? PAIR_A : PAIR_B, 0, 1, 0);
                end
            end
            for (int slot = 1; slot < dut.GROUP; slot++) begin
                logic [31:0] offset;
                offset = (slot << (3 + dut.COLD_BITS)) + 8 * bank;
                if (offset < soc_config_pkg::RAM_BYTES) begin
                    fetch(RAM_BASE + offset);
                    consume(RAM_BASE + offset, slot[0] ? PAIR_A : PAIR_B, 0);
                end
            end
        end
        fetch(RAM_BASE);
        assert (extra_valid && ~extra == PAIR_B);
        consume(RAM_BASE, PAIR_A, 0);
        fetch(BOOT_ROM_BASE + 8);
        refill(BOOT_ROM_BASE + 8, PAIR_B, 0, 0, 0);
        consume(BOOT_ROM_BASE + 8, PAIR_B, 0);
        fetch(RAM_BASE + 8);
        refill(RAM_BASE + 8, PAIR_A, 0, 0, 0);
        consume(RAM_BASE + 8, PAIR_A, 0);
        fetch(RAM_BASE + 4);
        assert (extra_valid && ~extra == PAIR_A);
        consume(RAM_BASE + 4, PAIR_A, 0);

        // RAM and ROM share the same low index. A failed fill cannot
        // install the returned data or displace the valid RAM pair.
        fetch(BOOT_ROM_BASE);
        refill(BOOT_ROM_BASE, PAIR_B, 1, 0, 0);
        consume(BOOT_ROM_BASE, 0, 1);
        fetch(RAM_BASE);
        consume(RAM_BASE, PAIR_A, 0);
        fetch(BOOT_ROM_BASE);
        refill(BOOT_ROM_BASE, PAIR_B, 0, 1, 0);
        fetch(BOOT_ROM_BASE + 4);
        consume(BOOT_ROM_BASE + 4, PAIR_B, 0);

        // A fence must exclude the stale data from an in-flight refill.
        fetch(RAM_BASE);
        refill(RAM_BASE, PAIR_A, 0, 0, 1);
        fetch(RAM_BASE);
        refill(RAM_BASE, PAIR_B, 0, 0, 0);
        assert (!extra_valid);
        consume(RAM_BASE, PAIR_B, 0);
        // Two pairs containing jumps need separate predictions.
        fetch(RAM_BASE + 8);
        refill(RAM_BASE + 8, PAIR_B, 0, 0, 0);
        consume(RAM_BASE + 8, PAIR_B, 0);
        fetch(RAM_BASE);
        assert (!extra_valid);
        consume(RAM_BASE, PAIR_B, 0);
        fetch(OUTSIDE);
        consume(OUTSIDE, 0, 1);
        $display("PASS velocity_icache_tb");
        $finish;
    end
endmodule
