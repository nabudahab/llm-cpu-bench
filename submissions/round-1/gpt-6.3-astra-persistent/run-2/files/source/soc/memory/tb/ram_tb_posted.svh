// A LAT=1 RAM accepts a stream of writes without gaps. Read the
// last beat on its storage edge, then test reset on a posted write.
// Run: make sim source/soc/memory/bram.toml BENCH=ram_tb CASE=latency_1

        import memory_bus_pkg::*;

        logic clk = 0;
        logic n_rst = 0;
        logic case_done = 0;
        logic [31:0] debug_data;
        memory_port_if port();
        assign done[3] = case_done;

        ram #(.LAT(1), .MEM_INIT_FILE(""), .POST_WRITES(1)) dut (
            .clk(clk), .n_rst(n_rst), .ramif(port), .dbg_addr('0),
            .dbg_write(1'b0), .dbg_data_in('0), .dbg_data_out(debug_data)
        );

        always #5 begin
            clk = !clk;
        end

        task automatic post(input byte_mask_t mask, input beat_t data);
            posted.port.valid = 1;
            posted.port.operation = MEMORY_WRITE;
            posted.port.write_data = data;
            posted.port.byte_enable = mask;
            @(posedge clk);
            assert (posted.port.complete && !posted.port.error);
            @(negedge clk);
        endtask

        initial begin
            posted.port.valid = 0;
            posted.port.operation = MEMORY_READ;
            posted.port.byte_enable = 0;
            posted.port.write_data = 0;
            posted.port.address = 0;
            if (case_selected("posted")) begin
                repeat (3) begin
                    @(negedge clk);
                end
                n_rst = 1;
                repeat (3) begin
                    @(negedge clk);
                end

                post(8'hff, 64'h0123_4567_89ab_cdef);
                post(8'h0f, 64'hffff_ffff_7654_3210);
                post(8'h55, 64'h0011_2233_4455_6677);
                posted.port.operation = MEMORY_READ;
                posted.port.byte_enable = '1;
                @(posedge clk);
                assert (!posted.port.complete);
                @(posedge clk);
                assert (posted.port.complete && !posted.port.error && posted.port.read_data == 64'h0111_4533_7655_3277);
                @(negedge clk);
                post(8'h08, 64'h0000_0000_aa00_0000);
                n_rst = 0;
                posted.port.valid = 0;
                repeat (3) begin
                    @(negedge clk);
                    assert (!posted.port.complete);
                end
                assert (debug_data == 32'haa55_3277);
            end
            case_done = 1;
        end
