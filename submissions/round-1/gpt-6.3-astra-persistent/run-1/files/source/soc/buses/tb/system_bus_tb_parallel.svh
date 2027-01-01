// Immediate RAM and ROM targets share the registered case's clock. The
// test host wins a contested RAM read. Check data routing, rejection of
// the fabric's blocking RAM command, independent direct paths and ROM.
// Run: make sim source/soc/buses/blocking.toml BENCH=system_bus_tb

        localparam logic [31:0] OFFSET = 32'h18; // fourth eight-byte beat
        localparam beat_t RAM_DATA = 64'h5bc4_019a_e2df_c508;
        localparam beat_t ROM_DATA = 64'h8315_f9be_0b1e_42c7;
        logic parallel_n_rst = 0;
        memory_port_if request();
        memory_port_if target_ram();
        memory_port_if target_rom();
        memory_port_if probe();
        mmio_if device();
        system_bus #(.DIRECT_RAM_ONLY(1)) router (
            .clk(clk), .n_rst(parallel_n_rst), .fabric(request),
            .physical_ramif(target_ram), .romif(target_rom), .test_port(probe), .mmio(device)
        );
        assign target_ram.complete = target_ram.valid;
        assign target_ram.error = 0;
        assign target_ram.read_data = RAM_DATA;
        assign target_ram.direct_data[0] = ~RAM_DATA;
        assign target_rom.complete = target_rom.valid;
        assign target_rom.error = 0;
        assign target_rom.read_data = ROM_DATA;
        assign device.ready = 0;
        assign device.error = 0;
        assign device.read_data = '0;

        initial begin
            request.valid = 0;
            request.operation = MEMORY_READ;
            request.address = RAM_BASE;
            request.byte_enable = '1;
            request.write_data = '0;
            request.direct_address[0] = OFFSET;
            request.direct_write_address = '0;
            request.direct_write_data = RAM_DATA;
            request.direct_lanes = '0;
            probe.valid = 0;
            probe.operation = MEMORY_READ;
            probe.address = RAM_BASE + OFFSET;
            probe.byte_enable = '1;
            probe.write_data = '0;

            @(negedge clk);
            parallel_n_rst = 1;
            probe.valid = 1;
            request.valid = 1;
            @(posedge clk);
            if (!probe.complete || probe.error || probe.read_data !== RAM_DATA ||
                    !target_ram.valid || target_ram.address !== OFFSET || request.complete) begin
                $fatal(1, "Expected test read at %h with data %h, got %h and %h",
                    OFFSET, RAM_DATA, target_ram.address, probe.read_data);
            end

            // The parallel read and store still reach RAM while the
            // router rejects the held fabric command.
            @(negedge clk);
            probe.valid = 0;
            request.direct_lanes = 8'h0f;
            @(posedge clk);
            if (target_ram.valid || request.complete || device.valid || target_rom.valid ||
                    target_ram.direct_address[0] !== OFFSET || request.direct_data[0] !== ~RAM_DATA ||
                    target_ram.direct_lanes !== 8'h0f || target_ram.direct_write_data !== RAM_DATA) begin
                $fatal(1, "Expected independent RAM paths at %h, got %h and lanes %h",
                    OFFSET, target_ram.direct_address[0], target_ram.direct_lanes);
            end
            @(negedge clk);
            request.direct_lanes = '0;
            @(posedge clk);
            if (!request.complete || !request.error || probe.complete || target_ram.valid) begin
                $fatal(1, "Expected rejection of a blocking RAM read from the parallel fabric");
            end

            @(negedge clk);
            request.operation = MEMORY_FETCH;
            request.address = BOOT_ROM_BASE;
            @(posedge clk);
            if (!target_rom.valid || !request.complete || request.error || request.read_data !== ROM_DATA) begin
                $fatal(1, "Expected ROM fetch of %h, got %h", ROM_DATA, request.read_data);
            end
            @(negedge clk);
            request.valid = 0;
            parallel_done = 1;
        end
