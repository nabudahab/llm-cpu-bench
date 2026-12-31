`timescale 1ns/1ps

// regfile on a 100 MHz clock with random traffic on both write ports and all four read
// ports, checked against an array. Half of the reads and of the port 1 writes aim at
// the index that port 0 writes. Checks: zero contents at the start, a read returns the
// value from before the current cycle's writes, port 1 wins when both ports write one
// register, register 0 is an ordinary one, and an extra value replaces a read. Trials: 0 WIDTH = 32, 1 WIDTH = 64.
// Run: make sim source/core_tiles/vela/core.toml BENCH=regfile_tb
module regfile_tb;
    logic [1:0] done;

    regfile_trial #(.WIDTH(32)) trial_0 (.done(done[0]));
    regfile_trial #(.WIDTH(64)) trial_1 (.done(done[1]));

    initial begin
        wait (done == '1);
        $display("PASS: regfile_tb");
        $finish;
    end
endmodule

// One device under test with its traffic and model; done rises after every check.
module regfile_trial #(
    parameter int WIDTH = 32
) (
    output logic done
);
    logic clk = 1'b0;
    logic [1:0] write_enable = '0;
    logic [1:0][4:0] write_index = '0;
    logic [1:0][WIDTH-1:0] write_data = '0;
    logic [3:0][4:0] read_index = '0;
    logic [3:0] use_extra = '0;
    logic [3:0] extra_index = '0;
    logic [3:0][1:0][WIDTH-1:0] extra = '0;
    logic [3:0][WIDTH-1:0] read_data;
    logic [WIDTH-1:0] model [32];
    int same_register = 0;
    int read_during_write = 0;

    regfile #(.WIDTH(WIDTH)) DUT (
        .clk(clk), .write_enable(write_enable), .write_index(write_index), .write_data(write_data),
        .read_index(read_index), .use_extra(use_extra), .extra_index(extra_index), .extra(extra),
        .read_data(read_data)
    );
    always #5 clk = !clk;

    task automatic check_reads();
        for (int port = 0; port < 4; port++) begin
            logic [WIDTH-1:0] expected;
            expected = use_extra[port] ? extra[port][extra_index[port]] : model[read_index[port]];
            assert (read_data[port] === expected)
                else begin
                    $fatal(1, "WIDTH=%0d port %0d register %0d extra %b: %h, expected %h", WIDTH, port,
                        read_index[port], use_extra[port], read_data[port], expected);
                end
        end
    endtask

    function automatic logic [4:0] near(input logic [4:0] index);
        return $urandom_range(1) != 0 ? index : 5'($urandom);
    endfunction

    initial begin
        logic [4:0] index;
        done = 1'b0;
        for (int i = 0; i < 32; i++) begin
            model[i] = '0;
        end
        for (int i = 0; i < 32; i++) begin
            read_index = {5'(i + 3), 5'(i + 2), 5'(i + 1), 5'(i)};
            #1;
            check_reads();
        end
        repeat (20000) begin
            @(negedge clk);
            write_enable = 2'($urandom);
            write_data = {WIDTH'({$urandom, $urandom}), WIDTH'({$urandom, $urandom})};
            index = 5'($urandom);
            // Whole vectors: Verilator 5.020 does not propagate elements assigned in a loop.
            write_index = {near(index), index};
            read_index = {near(index), near(index), near(index), near(index)};
            use_extra = 4'($urandom) & 4'($urandom);
            extra_index = 4'($urandom);
            for (int port = 0; port < 8; port++) begin
                extra[port / 2][port % 2] = WIDTH'({$urandom, $urandom});
            end
            #1;
            check_reads();
            same_register += 32'(write_enable == 2'b11 && write_index[0] == write_index[1]);
            read_during_write += 32'(write_enable[0] && read_index[0] == write_index[0]);
            @(posedge clk);
            for (int port = 0; port < 2; port++) begin
                if (write_enable[port]) begin
                    model[write_index[port]] = write_data[port];
                end
            end
            #1;
            check_reads();
        end
        assert (same_register > 1000 && read_during_write > 1000)
            else begin
                $fatal(1, "stimulus missed a case: %0d %0d", same_register, read_during_write);
            end
        done = 1'b1;
    end
endmodule
