`timescale 1ns/1ps

// store_queue_ram with two widths on a 100 MHz clock, checked against an array. Every
// entry is written, then random reads meet random writes, often at the same index.
// Checks: combinational read data before and after the edge of a write to its entry.
// Run: make sim source/memory_fabrics/broadcast/fabric.toml BENCH=store_queue_ram_tb
module store_queue_ram_tb;
    logic clk = 1'b0;
    logic [1:0] finished;
    always #5 clk = !clk;

    store_queue_ram_trial #(.WIDTH(7)) narrow (.clk(clk), .finished(finished[0]));
    store_queue_ram_trial #(.WIDTH(101)) wide (.clk(clk), .finished(finished[1])); // address, data and mask

    initial begin
        wait (finished == 2'b11);
        $display("PASS: store_queue_ram_tb");
        $finish;
    end

    initial begin
        #200000;
        $fatal(1, "timeout");
    end
endmodule

// One queue storage and its model.
module store_queue_ram_trial #(
    parameter int WIDTH = 32
) (
    input logic clk,
    output logic finished
);
    logic write_enable = 1'b0;
    logic [4:0] write_index = '0;
    logic [WIDTH-1:0] write_data = '0;
    logic [4:0] read_index = '0;
    logic [WIDTH-1:0] read_data;
    logic [WIDTH-1:0] model [32];

    store_queue_ram #(.WIDTH(WIDTH)) DUT (
        .clk(clk), .write_enable(write_enable), .write_index(write_index), .write_data(write_data),
        .read_index(read_index), .read_data(read_data)
    );

    task automatic check_read();
        assert (read_data === model[read_index])
            else begin
                $fatal(1, "width %0d entry %0d: %h, expected %h", WIDTH, read_index, read_data, model[read_index]);
            end
    endtask

    initial begin
        finished = 1'b0;
        for (int cycle = 0; cycle < 5000; cycle++) begin
            @(negedge clk);
            write_enable = cycle < 32 || $urandom_range(1) == 1;
            write_index = cycle < 32 ? 5'(cycle) : 5'($urandom);
            write_data = WIDTH'({$urandom, $urandom, $urandom, $urandom});
            read_index = $urandom_range(1) == 1 ? write_index : 5'($urandom);
            #1;
            if (cycle >= 32) begin
                check_read();
            end
            @(posedge clk);
            if (write_enable) begin
                model[write_index] = write_data;
            end
            #1;
            if (cycle >= 32) begin
                check_read();
            end
        end
        finished = 1'b1;
    end
endmodule
