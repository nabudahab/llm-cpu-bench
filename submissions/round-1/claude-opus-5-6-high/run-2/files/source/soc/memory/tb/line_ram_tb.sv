`timescale 1ns/1ps
`include "memory_bus_pkg.vh"
`include "memory_port_if.vh"
`include "line_memory_if.vh"
`include "soc_config_pkg.vh"

// One line_ram without an image, on a 100 MHz clock. Random line reads, masked line
// writes and blocking accesses run against a byte model of the first WINDOW beats and
// the last ones. Checks: line reads one edge later, old contents when a read meets a write of the
// same edge, line priority over blocking accesses, blocking latency and payload,
// rejection of an unknown operation, contents across reset, and debug writes
// in reset. Trials: 0 LAT = 1, storage output returned directly; 1 LAT = 3, beat held
// while line reads replace the storage output.
// Run: make sim source/soc/memory/line_bram.toml BENCH=line_ram_tb
module line_ram_tb;
    logic [1:0] done;

    line_ram_trial #(.LAT(1)) trial_0 (.done(done[0]));
    line_ram_trial #(.LAT(3)) trial_1 (.done(done[1]));

    initial begin
        wait (done == 2'b11);
        $display("PASS: line_ram_tb");
        $finish;
    end
endmodule

// One device under test with its traffic and model; done rises after every check.
module line_ram_trial #(
    parameter int LAT = 1
) (
    output logic done
);
    import memory_bus_pkg::*;

    initial done = 1'b0;

    localparam int BEATS = soc_config_pkg::RAM_BYTES / 8;
    localparam int WINDOW = 64;

    logic clk = 1'b0;
    logic n_rst = 1'b0;
    logic [soc_config_pkg::RAM_DEBUG_ADDR_W-1:0] debug_address = '0;
    logic debug_write = 1'b0;
    logic [31:0] debug_data = '0;
    logic [31:0] debug_read;
    logic [63:0] model [2*WINDOW];
    logic expect_read = 1'b0;
    logic [255:0] expected;
    int line_reads = 0;
    int collisions = 0;
    int blocking = 0;

    memory_port_if bus();
    line_memory_if line();
    line_ram #(.LAT(LAT), .MEM_INIT_FILE("")) DUT (
        .clk(clk), .n_rst(n_rst), .ramif(bus), .line(line), .dbg_addr(debug_address), .dbg_write(debug_write),
        .dbg_data_in(debug_data), .dbg_data_out(debug_read)
    );
    always #5 clk = !clk;

    // Model index n below WINDOW is beat n; the others end at the last beat.
    function automatic int unsigned beat_of(input int index);
        return index < WINDOW ? index : BEATS - 2 * WINDOW + index;
    endfunction

    function automatic logic [63:0] merge(input logic [63:0] old, input logic [63:0] data, input logic [7:0] mask);
        logic [63:0] value;
        value = old;
        for (int lane = 0; lane < 8; lane++) begin
            if (mask[lane]) begin
                value[8*lane +: 8] = data[8*lane +: 8];
            end
        end
        return value;
    endfunction

    // One cycle of line traffic. Requests change after the falling edge.
    task automatic line_cycle(input bit allow_line);
        int read_index;
        int write_index;
        @(negedge clk);
        if (expect_read) begin
            assert (line.read_data === expected)
                else begin
                    $fatal(1, "line read %h, expected %h", line.read_data, expected);
                end
        end
        read_index = $urandom_range(2 * WINDOW / 4 - 1) * 4;
        write_index = $urandom_range(3) == 0 ? read_index + $urandom_range(3) : $urandom_range(2 * WINDOW - 1);
        line.read_enable = allow_line && $urandom_range(3) != 0;
        line.read_line = 27'(beat_of(read_index) >> 2);
        line.write_enable = allow_line && $urandom_range(1) != 0;
        line.write_address = 29'(beat_of(write_index));
        line.write_data = {$urandom, $urandom};
        line.write_mask = 8'($urandom);
        expect_read = line.read_enable;
        if (line.read_enable) begin
            line_reads++;
            collisions += 32'(line.write_enable && write_index / 4 == read_index / 4);
            for (int i = 0; i < 4; i++) begin
                expected[64*i +: 64] = model[read_index + i];
            end
        end
        if (line.write_enable) begin
            model[write_index] = merge(model[write_index], line.write_data, line.write_mask);
        end
    endtask

    // A blocking access under line traffic. The model changes in the idle cycle that
    // the access takes.
    task automatic blocking_access();
        int index;
        int wait_edges;
        logic [63:0] value;
        index = $urandom_range(2 * WINDOW - 1);
        @(negedge clk);
        line.read_enable = 1'b1; // holds the access until the loop below ends
        line.read_line = '0;
        line.write_enable = 1'b0;
        expect_read = 1'b0;
        bus.address = 32'h8000_0000 + 32'(beat_of(index)) * 8;
        bus.operation = $urandom_range(1) != 0 ? MEMORY_WRITE : MEMORY_READ;
        bus.byte_enable = 8'($urandom);
        bus.write_data = {$urandom, $urandom};
        bus.valid = 1'b1;
        #1;
        repeat ($urandom_range(3)) begin
            @(posedge clk);
            #1;
            assert (!bus.complete)
                else begin
                    $fatal(1, "blocking access completed while the line port was busy");
                end
        end
        @(negedge clk);
        line.read_enable = 1'b0;
        value = model[index];
        if (bus.operation == MEMORY_WRITE) begin
            model[index] = merge(model[index], bus.write_data, bus.byte_enable);
        end
        wait_edges = 0;
        do begin
            @(posedge clk);
            wait_edges++;
            #1;
        end
        while (!bus.complete);
        assert (wait_edges == (bus.operation == MEMORY_READ ? LAT : LAT + 1) && !bus.error)
            else begin
                $fatal(1, "blocking access took %0d edges, error %b", wait_edges, bus.error);
            end
        if (bus.operation == MEMORY_READ) begin
            assert (bus.read_data === value)
                else begin
                    $fatal(1, "blocking read %h, expected %h", bus.read_data, value);
                end
        end
        @(posedge clk);
        #1;
        bus.valid = 1'b0;
        blocking++;
    endtask

    initial begin
        bus.valid = 1'b0;
        bus.operation = MEMORY_READ;
        bus.address = '0;
        bus.byte_enable = '0;
        bus.write_data = '0;
        line.read_enable = 1'b0;
        line.write_enable = 1'b0;
        line.read_line = '0;
        line.write_address = '0;
        line.write_data = '0;
        line.write_mask = '0;

        // The loader fills the window during reset, a word at a time.
        for (int i = 0; i < 2 * WINDOW; i++) begin
            model[i] = {$urandom, $urandom};
            for (int word = 0; word < 2; word++) begin
                @(negedge clk);
                debug_write = 1'b1;
                debug_address = $bits(debug_address)'(2 * beat_of(i) + word);
                debug_data = model[i][32*word +: 32];
            end
        end
        @(negedge clk);
        debug_write = 1'b0;
        @(negedge clk);
        n_rst = 1'b1;

        repeat (200) begin
            repeat ($urandom_range(40)) begin
                line_cycle(1'b1);
            end
            line_cycle(1'b0);
            blocking_access();
        end

        // Reset during a blocking read discards its response and keeps the contents.
        @(negedge clk);
        bus.operation = MEMORY_READ;
        bus.valid = 1'b1;
        @(negedge clk);
        n_rst = 1'b0;
        bus.valid = 1'b0;
        #1;
        assert (!bus.complete)
            else begin
                $fatal(1, "completion during reset");
            end
        repeat (3) begin
            @(negedge clk);
        end
        n_rst = 1'b1;
        repeat (4) begin
            @(negedge clk);
            assert (!bus.complete)
                else begin
                    $fatal(1, "response of an access that reset discarded");
                end
        end
        for (int i = 0; i < 2 * WINDOW; i++) begin
            assert (DUT.memory.storage[beat_of(i)] === model[i])
                else begin
                    $fatal(1, "beat %0d holds %h, expected %h", i, DUT.memory.storage[beat_of(i)], model[i]);
                end
        end
        assert (line_reads > 1000 && collisions > 100 && blocking == 200)
            else begin
                $fatal(1, "stimulus missed a case: %0d %0d %0d", line_reads, collisions, blocking);
            end
        $display("line_ram_tb LAT=%0d: %0d line reads, %0d collisions, %0d blocking accesses", LAT, line_reads, collisions, blocking);
        done = 1'b1;
    end
endmodule
