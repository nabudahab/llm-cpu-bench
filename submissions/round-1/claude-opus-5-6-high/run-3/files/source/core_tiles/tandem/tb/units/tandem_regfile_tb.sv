`timescale 1ns/1ps

// Register file against a scoreboard with random writes on both ports and
// random reads, for 32- and 65-bit words. Writes often hit the register whose
// address a read port registers on the same edge; that read must return the
// written value.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_regfile_tb.sv
module tandem_regfile_tb;
    localparam int WIDTHS [2] = '{32, 65};
    localparam int CYCLES = 20000;
    logic clk = 1'b0;
    logic [1:0] done = '0;
    always #5 clk = !clk;

    for (genvar trial = 0; trial < 2; trial++) begin : trials
        localparam int WIDTH = WIDTHS[trial];
        logic [1:0] write = '0;
        logic [4:0] write_address [2] = '{default: '0};
        logic [WIDTH-1:0] write_data [2] = '{default: '0};
        logic [4:0] next_address [4] = '{default: '0};
        logic [WIDTH-1:0] read_data [4];
        logic [WIDTH-1:0] model [32] = '{default: '0};
        logic [4:0] read_address [4];
        tandem_regfile #(.WIDTH(WIDTH), .READ_PORTS(4)) DUT (
            .clk(clk), .write(write), .write_address(write_address), .write_data(write_data),
            .next_address(next_address), .read_data(read_data)
        );

        initial begin
            for (int cycle = 0; cycle < CYCLES; cycle++) begin
                @(negedge clk);
                write = 2'($urandom);
                write_address[0] = 5'($urandom);
                write_address[1] = write_address[0] + 5'd1 + 5'($urandom % 31); // never the same register
                for (int port = 0; port < 2; port++) begin
                    write_data[port] = WIDTH'({$urandom, $urandom, $urandom});
                end
                for (int port = 0; port < 4; port++) begin
                    next_address[port] = $urandom % 2 == 0 ? write_address[$urandom % 2] : 5'($urandom);
                    read_address[port] = next_address[port];
                end
                @(posedge clk);
                for (int port = 0; port < 2; port++) begin
                    if (write[port]) begin
                        model[write_address[port]] = write_data[port];
                    end
                end
                #1;
                for (int port = 0; port < 4; port++) begin
                    if (read_data[port] !== model[read_address[port]]) begin
                        $fatal(1, "width %0d port %0d register %0d: %h, expected %h", WIDTH, port,
                            read_address[port], read_data[port], model[read_address[port]]);
                    end
                end
            end
            done[trial] = 1'b1;
        end
    end

    initial begin
        wait (&done);
        $display("PASS tandem_regfile_tb: %0d cycles at each width", CYCLES);
        $finish;
    end
endmodule
