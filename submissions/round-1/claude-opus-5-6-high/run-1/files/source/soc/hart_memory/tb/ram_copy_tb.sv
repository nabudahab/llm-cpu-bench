`timescale 1ns/1ps

// ram_copy against a reference array, with random reads and masked writes of
// the even and the odd word that crowd around the bank boundaries. Cycles that
// address one doubleword with both words also check written_row.
// Trials: BYTES = 128, 136, 160, 192 and 256 KiB.
// Run: make sim source/soc/hart_memory/component.toml BENCH=ram_copy_tb.sv
module ram_copy_tb #(
    parameter int CYCLES = 20000
);
    localparam int TRIALS = 5;
    localparam int KIB [TRIALS] = '{128, 136, 160, 192, 256};
    logic [TRIALS-1:0] done = '0;
    logic clk = 1'b0;
    always #5 clk = ~clk;

    for (genvar trial = 0; trial < TRIALS; trial++) begin : trials
        localparam int BYTES = KIB[trial] * 1024;
        localparam int ROWS = BYTES / 8;
        localparam int ROW_W = $clog2(ROWS);
        logic read = 1'b0;
        logic [17:3] read_address = '0;
        logic [63:0] read_data;
        logic [1:0][3:0] write = '0;
        logic [1:0][17:3] write_address = '0;
        logic [1:0][31:0] write_data = '0;
        logic [63:0] written_row;
        ram_copy #(.BYTES(BYTES), .READ_WRITE_PORT(1)) dut (
            .clk(clk), .read(read), .read_address(read_address), .read_data(read_data),
            .write(write), .write_address(write_address), .write_data(write_data),
            .written_row(written_row)
        );

        // A row near the start of a 32 KiB bank or the end of the previous one.
        function automatic logic [17:3] pick();
            int row;
            row = int'($urandom_range(7)) * 4096 + int'($urandom_range(15)) - 8;
            return 15'(row < 0 ? 0 : row >= ROWS ? ROWS - 1 : row);
        endfunction

        logic [63:0] model [ROWS];
        logic [63:0] expected;
        logic check = 1'b0;
        logic [63:0] expected_row;
        logic check_row = 1'b0;
        initial begin
            for (int i = 0; i < ROWS; i++) begin
                model[i] = '0;
            end
            // Give every row that pick can return a known value.
            for (int i = 0; i < ROWS; i++) begin
                if (i % 4096 < 8 || i % 4096 >= 4088) begin
                    @(negedge clk);
                    write = '1;
                    write_address = {2{15'(i)}};
                    write_data = {$urandom, $urandom};
                    model[i] = write_data;
                end
            end
            for (int cycle = 0; cycle < CYCLES; cycle++) begin
                @(negedge clk);
                if (check) begin
                    assert (read_data == expected)
                    else begin
                        $fatal(1, "BYTES=%0d: read %016x, expected %016x", BYTES, read_data, expected);
                    end
                end
                assert (!check_row || written_row == expected_row)
                else begin
                    $fatal(1, "BYTES=%0d: row %016x, expected %016x", BYTES, written_row, expected_row);
                end
                read = $urandom_range(3) != 0;
                read_address = pick();
                write = 8'($urandom) & 8'($urandom);
                write_address = {pick(), $urandom_range(3) == 0 ? read_address : pick()};
                if ($urandom_range(3) == 0) begin
                    write_address[1] = write_address[0];
                end
                write_data = {$urandom, $urandom};
                check_row = write_address[1] == write_address[0];
                expected_row = model[ROW_W'(write_address[0])];
                // The read returns the value from before this edge's writes, and
                // holds it while read is low.
                if (read) begin
                    expected = model[ROW_W'(read_address)];
                    check = 1'b1;
                end
                for (int s = 0; s < 2; s++) begin
                    for (int b = 0; b < 4; b++) begin
                        if (write[s][b]) begin
                            model[ROW_W'(write_address[s])][32*s+8*b+:8] = write_data[s][8*b+:8];
                        end
                    end
                end
            end
            done[trial] = 1'b1;
        end
    end

    initial begin
        wait (&done);
        $display("PASS ram_copy_tb: %0d sizes", TRIALS);
        $finish;
    end
endmodule
