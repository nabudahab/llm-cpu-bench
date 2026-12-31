// Four synchronous readers share a byte-masked store. A software
// array applies the write on the read sampling edge and supplies
// expected data even for three overlapping writes to one beat.
// Run: make sim configs/swift.toml BENCH=ram_tb CASE=parallel
    import soc_config_pkg::*;
    import memory_bus_pkg::*;

    localparam int PORTS = 4;
    localparam int BEATS = RAM_BYTES / BEAT_BYTES;
    bit clk;
    bit n_rst;
    bit finished;
    beat_t expected[BEATS];
    memory_port_if #(.READERS(PORTS)) port();
    riscv_pkg::word_t [PORTS-1:0] direct_address;
    riscv_pkg::word_t direct_write_address;
    beat_t direct_write_data;
    byte_mask_t direct_lanes;
    beat_t [PORTS-1:0] direct_data;
    // Register the requests between the stimulus and the rising
    // sampling edge. Leave the entire low phase for input settling.
    always_ff @(negedge clk) begin
        port.direct_address <= direct_address;
        port.direct_write_address <= direct_write_address;
        port.direct_write_data <= direct_write_data;
        port.direct_lanes <= direct_lanes;
    end

    assign direct_data = port.direct_data;
    assign done[3] = finished;

    ram #(.LAT(LAT), .MEM_INIT_FILE(""), .DIRECT_PORTS(PORTS)) dut (
        .clk(clk), .n_rst(n_rst), .ramif(port),
        .dbg_addr('0), .dbg_write(1'b0), .dbg_data_in('0), .dbg_data_out()
    );

    initial begin
        if (case_selected("parallel")) begin
            forever #5 begin
                clk = !clk;
            end
        end
    end

    task automatic step(input int current, input int previous, input byte_mask_t mask, input bit filling);
        beat_t payload;
        int requested[PORTS];
        payload = {$urandom(), $urandom()};
        direct_write_address = current * BEAT_BYTES;
        direct_write_data = payload;
        direct_lanes = mask;
        for (int b = 0; b < BEAT_BYTES; b++) begin
            if (mask[b]) begin
                expected[current][8*b +: 8] = payload[8*b +: 8];
            end
        end

        // During initialization, consume only the beat being installed.
        // Include offsets within each beat to test alignment of readback.
        requested[0] = current;
        requested[1] = previous;
        requested[2] = $urandom_range(BEATS-1);
        requested[3] = BEATS-1-current;
        for (int i = 0; i < PORTS; i++) begin
            if (filling) begin
                requested[i] = current;
            end
            direct_address[i] = requested[i] * BEAT_BYTES + $urandom_range(BEAT_BYTES-1);
        end
        @(negedge clk);
        @(posedge clk);
        #1;
        for (int i = 0; i < PORTS; i++) begin
            if (direct_data[i] !== expected[requested[i]]) begin
                $fatal(1, "Reader %0d at byte %h expected %h got %h", i, direct_address[i],
                    expected[requested[i]], direct_data[i]);
            end
        end
    endtask

    initial begin : transactions
        int prior;
        int address;
        finished = !case_selected("parallel");
        if (finished) begin
            disable transactions;
        end
        port.valid = 0;
        direct_lanes = 0;
        repeat (3) @(negedge clk);
        n_rst = 1;
        repeat (3) @(negedge clk);
        #1;

        for (int i = 0; i < BEATS; i++) begin
            step(i, i, '1, 1);
        end
        prior = BEATS-1;
        // Exhaust the byte masks across distinct and overlapping
        // writes, then read the whole image with all enables clear.
        for (int i = 0; i < 16 * (1 << BEAT_BYTES); i++) begin
            address = (i < (1 << BEAT_BYTES) || i % 4 == 0) ? $urandom_range(BEATS-1) : prior;
            step(address, prior, byte_mask_t'(i), 0);
            prior = address;
        end
        for (int i = 0; i < BEATS; i++) begin
            step(i, prior, '0, 0);
            prior = i;
        end
        finished = 1;
    end
