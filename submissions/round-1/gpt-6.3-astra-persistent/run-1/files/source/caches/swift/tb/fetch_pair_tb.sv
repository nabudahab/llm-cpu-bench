`timescale 1ns/1ps
`include "cache_fabric_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "icache_config.vh"

// Swift instruction cache with an address-pattern target. A held beat,
// an injected fill error and a changed memory pattern exercise backpressure,
// per-line faults, aligned fetch, metadata order and invalidation.
// Check the address preview and the spacing of back-to-back fills.
// Run: make sim configs/swift.toml BENCH=fetch_pair_tb.sv
module fetch_pair_tb;
    import riscv_pkg::*;
    import memory_map_pkg::*;
    import soc_config_pkg::*;

    localparam int CAPACITY = 8 << `PRISM_ICACHE_IIDX_W; // bytes at eight bytes per line
    bit clk;
    bit n_rst;
    bit launch;
    bit redirect;
    bit invalidate;
    bit consume;
    logic ready;
    logic valid;
    word_t address;
    logic [127:0] words;
    logic [63:0] refill;
    logic [1:0][7:0] write_extra;
    logic [3:0][7:0] read_extra;
    logic [1:0] fault;
    cache_fabric_if bus();
    bit hold;
    bit inject;
    word_t failure;
    word_t pattern = 32'h1357_9bdf; // Distinguish the two memory images at every address.
    int fills;
    word_t preview;

    always #5 clk = !clk;
    fetch_pair dut (
        .clk(clk), .n_rst(n_rst), .launch(launch), .address(address), .ready(ready),
        .valid(valid), .instructions(words), .fault(fault), .consume(consume),
        .refill(refill), .write_extra(write_extra), .read_extra(read_extra),
        .redirect(redirect), .invalidate(invalidate), .cache_bus(bus)
    );

    function automatic word_t contents(input word_t location);
        return location ^ pattern;
    endfunction

    // Include both the bank selector and the changing memory pattern.
    function automatic logic [7:0] metadata(input word_t value);
        return {value[31], value[6:0]};
    endfunction

    assign write_extra[0] = metadata(refill[31:0]);
    assign write_extra[1] = metadata(refill[63:32]);
    assign bus.instruction_wait = hold;
    assign bus.instruction_error = inject && bus.instruction_address == failure;
    assign bus.instruction_data = {contents(bus.instruction_address + 4), contents(bus.instruction_address)};

    always @(posedge clk) begin
        preview <= bus.instruction_address;
        if (bus.instruction_read) begin
            if (bus.instruction_address !== preview) begin
                $fatal(1, "Fill at %h followed preview %h", bus.instruction_address, preview);
            end
            if (bus.instruction_address[2:0] != 0 ||
                    !(bus.instruction_address - RAM_BASE < RAM_BYTES ||
                      bus.instruction_address - BOOT_ROM_BASE < BOOT_ROM_BYTES)) begin
                $fatal(1, "Fill outside aligned storage at %h", bus.instruction_address);
            end
            if (!hold) begin
                fills++;
            end
        end
    end

    task automatic start(input word_t pc);
        while (!ready) begin
            @(negedge clk);
        end
        address = pc;
        launch = 1;
        @(negedge clk);
        launch = 0;
    endtask

    task automatic lookup(input word_t pc, input logic [1:0] errors);
        int previous;
        int elapsed;
        previous = fills;
        elapsed = 0;
        start(pc);
        while (!valid) begin
            @(negedge clk);
            elapsed++;
        end
        // One lookup and two response/install pairs, with no retries.
        if (fills == previous + 2 && elapsed != 5) begin
            $fatal(1, "Two fills at %h took %0d cycles, expected 5", pc, elapsed);
        end
        // Keep consume low to exercise the response hold contract.
        repeat (3) begin
            if (!valid || fault !== errors) begin
                $fatal(1, "Fetch %h expected faults %b got %b", pc, errors, fault);
            end
            for (int lane = 0; lane < 4; lane++) begin
                word_t location;
                location = {pc[31:4], 4'b0} + 4*lane;
                if (!errors[lane/2] && (words[32*lane +: 32] !== contents(location) ||
                        read_extra[lane] !== metadata(contents(location)))) begin
                    $fatal(1, "Word at %h expected %h got %h with metadata %h",
                        location, contents(location), words[32*lane +: 32], read_extra[lane]);
                end
            end
            @(negedge clk);
        end
        consume = 1;
        @(negedge clk);
        consume = 0;
    endtask

    initial begin
        int before_hit;
        repeat (3) @(negedge clk);
        n_rst = 1;
        lookup(RAM_BASE + 4, 0);
        before_hit = fills;
        lookup(RAM_BASE, 0);
        lookup(RAM_BASE + 8, 0);
        if (fills != before_hit) begin
            $fatal(1, "Both lines of the block should be resident");
        end

        // Retry a rejected second beat. Its successful neighbor remains
        // usable throughout the retry.
        failure = RAM_BASE + 24;
        inject = 1;
        lookup(RAM_BASE + 20, 2'b10);
        inject = 0;
        lookup(RAM_BASE + 20, 0);
        failure = RAM_BASE + 32;
        inject = 1;
        lookup(RAM_BASE + 36, 2'b01);
        inject = 0;
        lookup(RAM_BASE + 36, 0);

        if (RAM_BYTES >= CAPACITY + 8) begin
            lookup(RAM_BASE + CAPACITY - 4, 0);
        end
        lookup(RAM_BASE + RAM_BYTES - 4, 0);
        lookup(RAM_BASE + RAM_BYTES, 2'b11);
        lookup(BOOT_ROM_BASE, 0);
        lookup(MMIO_BASE, 2'b11);

        // A stale fill must drain before the relaunched code becomes
        // visible. Invalidation also discards the earlier line at +8.
        hold = 1;
        start(RAM_BASE + 68);
        while (!bus.instruction_read) begin
            @(negedge clk);
        end
        redirect = 1;
        invalidate = 1;
        @(negedge clk);
        redirect = 0;
        invalidate = 0;
        repeat (3) begin
            if (!bus.instruction_read || bus.instruction_address != RAM_BASE + 64 || ready || valid) begin
                $fatal(1, "Invalidation lost or exposed the pending fill");
            end
            @(negedge clk);
        end
        hold = 0;
        @(negedge clk);
        pattern = ~pattern;
        lookup(RAM_BASE + 68, 0);
        lookup(RAM_BASE + 8, 0);

        // Redirect after the low beat returns. Its installation must
        // not launch the pending high beat from the discarded request.
        before_hit = fills;
        start(RAM_BASE + 144);
        while (!bus.instruction_read) begin
            @(negedge clk);
        end
        @(negedge clk);
        redirect = 1;
        @(negedge clk);
        redirect = 0;
        repeat (4) @(negedge clk);
        if (bus.instruction_read || fills != before_hit + 1) begin
            $fatal(1, "Discarded lookup launched a second fill");
        end
        lookup(RAM_BASE + 144, 0);

        // Invalidate on the installation edge, one cycle after the
        // response. Even the bypass must use the replacement image.
        start(RAM_BASE + 112);
        while (!bus.instruction_read) begin
            @(negedge clk);
        end
        @(negedge clk);
        redirect = 1;
        invalidate = 1;
        pattern = ~pattern;
        @(negedge clk);
        redirect = 0;
        invalidate = 0;
        lookup(RAM_BASE + 112, 0);
        $display("PASS fetch_pair_tb");
        $finish;
    end

    initial begin
        repeat (2000) @(posedge clk); // includes all three validity sweeps
        $fatal(1, "Fetch timeout at address %h", address);
    end
endmodule
