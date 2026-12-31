// A fabric with its own RAM ports issues a stray blocking write at
// the same time as a test read. Return the delayed RAM data to the test
// master alone. Reject the write without a second target command and
// allow the following fabric fetch to complete at an immediate ROM.
// Run: make sim source/soc/buses/blocking.toml BENCH=system_bus_tb

        localparam beat_t TEST_BEAT = 64'hfeed_face_8765_4321; // differs from the ROM response
        logic router_clk = 0;
        logic router_n_rst = 0;
        logic finish_read = 0;
        memory_port_if host();
        memory_port_if memory();
        memory_port_if boot();
        memory_port_if test_master();
        mmio_if unused_device();
        system_bus #(.FABRIC_RAM(0)) router(
            router_clk, router_n_rst, host, memory, boot, test_master, unused_device
        );
        always #5 begin
            router_clk = !router_clk;
        end

        assign memory.complete = finish_read;
        assign memory.read_data = TEST_BEAT;
        assign memory.error = 0;
        assign boot.complete = boot.valid;
        assign boot.read_data = ~TEST_BEAT;
        assign boot.error = 0;
        assign unused_device.ready = 0;
        assign unused_device.error = 0;
        assign unused_device.read_data = 0;

        initial begin
            host.valid = 0;
            host.address = RAM_BASE;
            host.operation = MEMORY_WRITE;
            host.byte_enable = '1;
            host.write_data = '1;
            test_master.valid = 0;
            test_master.address = RAM_BASE + 8;
            test_master.operation = MEMORY_READ;
            test_master.byte_enable = '1;
            test_master.write_data = '0;
            @(negedge router_clk);
            router_n_rst = 1;
            host.valid = 1;
            test_master.valid = 1;
            @(posedge router_clk);
            assert (memory.valid && memory.operation == MEMORY_READ && memory.address == 8);
            assert (!test_master.complete && !host.complete);
            @(negedge router_clk);
            finish_read = 1;
            @(posedge router_clk);
            assert (memory.valid && test_master.complete && !test_master.error);
            assert (test_master.read_data === TEST_BEAT && !host.complete);
            @(negedge router_clk);
            finish_read = 0;
            test_master.valid = 0;
            @(posedge router_clk);
            assert (!memory.valid && !boot.valid && !host.complete);
            @(posedge router_clk);
            assert (!memory.valid && !boot.valid && host.complete && host.error);
            @(negedge router_clk);
            host.operation = MEMORY_FETCH;
            host.address = BOOT_ROM_BASE;
            @(posedge router_clk);
            assert (boot.valid && !memory.valid && host.complete && !host.error);
            assert (host.read_data === ~TEST_BEAT && !test_master.complete);
            @(negedge router_clk);
            host.valid = 0;
            parallel_done = 1;
        end
