// Read both ends of RAM through three enabled ports. Check old data on a
// simultaneous masked write, output hold, and coherence with the debug port.
// Run: make sim source/soc/memory/bram.toml BENCH=ram_tb CASE=parallel

        import memory_bus_pkg::*;
        import soc_config_pkg::*;

        bit case_done = 0;
        assign done[3] = case_done;
        logic clk = 0;
        logic n_rst = 0;
        logic [RAM_DEBUG_ADDR_W-1:0] debug_address;
        logic [31:0] debug_data;
        memory_port_if #(.READERS(3)) data();
        ram #(.LAT(LAT), .PARALLEL_READS(3), .MEM_INIT_FILE("")) storage (
            .clk, .n_rst, .ramif(data),
            .dbg_addr(debug_address), .dbg_write(1'b0),
            .dbg_data_in('0), .dbg_data_out(debug_data)
        );

        initial begin
            if (case_selected("parallel")) begin
                forever #5 begin
                    clk = !clk;
                end
            end
        end

        task automatic write_beat(input int unsigned offset, input beat_t payload, input byte_mask_t mask);
            probes.data.store_data = payload;
            probes.data.store_offset = offset;
            probes.data.store_mask = mask;
            @(negedge clk);
            probes.data.store_mask = '0;
        endtask

        initial begin : stimulus
            if (!case_selected("parallel")) begin
                case_done = 1;
                disable stimulus;
            end
            probes.data.valid = 0;
            probes.data.operation = MEMORY_READ;
            probes.data.store_mask = 0;
            probes.data.port_enable = 0;
            debug_address = 3;
            repeat (2) @(negedge clk);
            // Exercise both halves of an image loaded before reset release.
            probes.storage.poke_word(2, 32'hb183210f);
            probes.storage.poke_word(3, 32'h53793628);
            probes.data.port_offset = {3{32'd8}};
            probes.data.port_enable = '1;
            @(negedge clk);
            assert (probes.data.port_data === {3{64'h53793628b183210f}});
            assert (debug_data === 32'h53793628);
            probes.data.port_enable = '0;
            probes.data.port_offset = {32'(RAM_BYTES - 8), 32'd8, 32'd0};
            n_rst = 1;
            repeat (2) @(negedge clk);
            write_beat(0, 64'hff00ff0055555555, '1);
            write_beat(8, 64'h1122334455667788, '1);
            write_beat(RAM_BYTES - 8, 64'h80000001ffffffff, '1);
            probes.data.port_enable = '1;
            write_beat(8, 64'hdeadbeef01020304, 8'hc3);
            assert (probes.data.port_data[0] === 64'hff00ff0055555555);
            assert (probes.data.port_data[1] === 64'h1122334455667788);
            assert (probes.data.port_data[2] === 64'h80000001ffffffff);
            assert (debug_data === 32'h11223344);
            // Changing addresses with enable low must hold both data
            // and bank choice until the next enabled read.
            probes.data.port_enable = 3'b100;
            probes.data.port_offset = {32'd8, 32'd0, 32'd8};
            @(negedge clk);
            assert (probes.data.port_data[0] === 64'hff00ff0055555555);
            assert (probes.data.port_data[1] === 64'h1122334455667788);
            assert (probes.data.port_data[2] === 64'hdead334455660304);
            assert (debug_data === 32'hdead3344);
            probes.data.port_enable = '1;
            write_beat(0, 64'h12345678abcdef00, 8'h3c);
            assert (probes.data.port_data[0] === 64'hdead334455660304);
            assert (probes.data.port_data[1] === 64'hff00ff0055555555);
            @(negedge clk);
            assert (probes.data.port_data[1] === 64'hff005678abcd5555);
            assert (probes.storage.inspect_word(0) === 32'habcd5555);
            assert (probes.storage.inspect_word(2) === 32'h55660304);
            case_done = 1;
        end
