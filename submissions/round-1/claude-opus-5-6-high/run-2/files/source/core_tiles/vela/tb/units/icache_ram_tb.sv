`timescale 1ns/1ps

// Simulation model of icache_ram on a 100 MHz clock, checked against an array of lines.
// Every line is written first; then random reads and writes share a clock edge, with half
// of the writes aimed at the line being read. Checks: read data one edge after a read,
// the group order in the line, all 512 lines, and old contents when a read meets a write.
// Run: make sim source/core_tiles/vela/core.toml BENCH=icache_ram_tb
module icache_ram_tb;
    logic clk = 1'b0;
    logic read_enable = 1'b0;
    logic [9:0] read_group = '0;
    logic [127:0] read_data;
    logic write_enable = 1'b0;
    logic [8:0] write_line = '0;
    logic [255:0] write_data = '0;
    logic [255:0] model [512];
    int collisions = 0;

    icache_ram DUT (
        .clk(clk), .read_enable(read_enable), .read_group(read_group), .read_data(read_data),
        .write_enable(write_enable), .write_line(write_line), .write_data(write_data)
    );
    always #5 clk = !clk;

    function automatic logic [255:0] random_line();
        return {$urandom, $urandom, $urandom, $urandom, $urandom, $urandom, $urandom, $urandom};
    endfunction

    // One edge with the inputs that the caller has set, then the check of its read.
    task automatic cycle();
        logic [127:0] expected;
        expected = 128'(model[read_group / 2] >> (128 * (read_group % 2)));
        collisions += 32'(read_enable && write_enable && write_line == read_group[9:1]);
        if (write_enable) begin
            model[write_line] = write_data;
        end
        @(negedge clk);
        assert (!read_enable || read_data === expected)
            else begin
                $fatal(1, "group %0d: %h, expected %h", read_group, read_data, expected);
            end
    endtask

    initial begin
        @(negedge clk);
        write_enable = 1'b1;
        for (int line = 0; line < 512; line++) begin
            write_line = 9'(line);
            write_data = random_line();
            cycle();
        end
        write_enable = 1'b0;
        read_enable = 1'b1;
        for (int group = 0; group < 1024; group++) begin
            read_group = 10'(group);
            cycle();
        end
        repeat (50000) begin
            read_enable = $urandom_range(3) != 0;
            read_group = 10'($urandom);
            write_enable = 1'($urandom);
            write_line = $urandom_range(1) != 0 ? read_group[9:1] : 9'($urandom);
            write_data = random_line();
            cycle();
        end
        assert (collisions > 1000)
            else begin
                $fatal(1, "only %0d reads met a write", collisions);
            end
        $display("PASS: icache_ram_tb");
        $finish;
    end
endmodule
