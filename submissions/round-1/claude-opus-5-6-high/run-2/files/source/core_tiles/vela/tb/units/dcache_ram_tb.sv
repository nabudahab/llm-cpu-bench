`timescale 1ns/1ps

// Simulation model of dcache_ram on a 100 MHz clock, checked against an array of bytes.
// Every line is written first; then random reads share a clock edge with writes under
// random byte enables, half of them aimed at the line being read. Checks: read data one
// edge later, all 4096 beats, byte enables, and old contents when a read meets a write.
// Run: make sim source/core_tiles/vela/core.toml BENCH=dcache_ram_tb
module dcache_ram_tb;
    logic clk = 1'b0;
    logic [11:0] read_beat = '0;
    logic [63:0] read_data;
    logic [31:0] write_enable = '0;
    logic [9:0] write_line = '0;
    logic [255:0] write_data = '0;
    logic [7:0] model [32768];
    bit check_reads = 1'b0;
    int collisions = 0;

    dcache_ram DUT (
        .clk(clk), .read_beat(read_beat), .read_data(read_data), .write_enable(write_enable),
        .write_line(write_line), .write_data(write_data)
    );
    always #5 clk = !clk;

    function automatic logic [255:0] random_line();
        return {$urandom, $urandom, $urandom, $urandom, $urandom, $urandom, $urandom, $urandom};
    endfunction

    // One edge with the inputs that the caller has set, then the check of its read.
    task automatic cycle();
        logic [63:0] expected;
        for (int lane = 0; lane < 8; lane++) begin
            expected[8*lane +: 8] = model[8 * int'(read_beat) + lane];
        end
        collisions += 32'(write_line == read_beat[11:2] && write_enable[8*read_beat[1:0] +: 8] != '0);
        for (int lane = 0; lane < 32; lane++) begin
            if (write_enable[lane]) begin
                model[32 * int'(write_line) + lane] = write_data[8*lane +: 8];
            end
        end
        @(negedge clk);
        assert (!check_reads || read_data === expected)
            else begin
                $fatal(1, "beat %0d: %h, expected %h", read_beat, read_data, expected);
            end
    endtask

    initial begin
        @(negedge clk);
        write_enable = '1;
        for (int line = 0; line < 1024; line++) begin
            write_line = 10'(line);
            write_data = random_line();
            cycle();
        end
        write_enable = '0;
        check_reads = 1'b1;
        for (int beat = 0; beat < 4096; beat++) begin
            read_beat = 12'(beat);
            cycle();
        end
        repeat (50000) begin
            read_beat = 12'($urandom);
            write_line = $urandom_range(1) != 0 ? read_beat[11:2] : 10'($urandom);
            write_data = random_line();
            case ($urandom_range(3))
                0: begin
                    write_enable = '0;
                end

                1: begin
                    write_enable = '1;
                end

                default: begin
                    write_enable = $urandom;
                end
            endcase
            cycle();
        end
        assert (collisions > 1000)
            else begin
                $fatal(1, "only %0d reads met a write", collisions);
            end
        $display("PASS: dcache_ram_tb");
        $finish;
    end
endmodule
