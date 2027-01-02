`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "memory_map_pkg.vh"

// One to four requesters and a blocking target with a scripted error.
// The number of simultaneous byte writers is the trial number. Check
// update order and latency, lock exclusion, instruction visibility,
// posted and delayed RAM writes and errors from RAM and devices.
// Run: make sim source/memory_fabrics/velocity/fabric.toml
module velocity_bus_tb;
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import memory_map_pkg::*;

    localparam beat_t INITIAL_LINE = 64'h0123_4567_89ab_cdef;
    logic clk = 0;
    logic n_rst = 0;
    logic [4:1] done;

    always #5 begin
        clk = !clk;
    end

    for (genvar n = 1; n <= 4; n++) begin : trial
        typedef logic [n-1:0] mask_t;
        cache_fabric_if links[n]();
        coherent_bus_if peers[n]();
        memory_port_if port();
        mask_t writers;
        mask_t completed;
        mask_t accepted;
        logic read;
        logic fetch;
        logic lock;
        logic publish;
        logic [31:0] location;
        logic [7:0] payload[n];
        beat_t physical;
        beat_t merged;
        beat_t latest;
        logic reject;
        logic complete;
        logic posting;
        integer count[n];
        coherent_update_t granted;
        coherent_update_t pipeline[2];
        coherent_update_t multicast;
        wire data_error = links[0].data_error;
        wire beat_t data_response = links[0].data_read_data;
        wire pending = port.valid;
        wire writing = port.operation == MEMORY_WRITE;
        wire [31:0] target = port.address;
        wire [7:0] lanes = port.byte_enable;

        velocity_bus #(.NUM_TILES(n)) dut (
            .clk(clk), .n_rst(n_rst), .cache_bus(links), .coherent(peers), .ramif(port)
        );

        assign port.complete = complete || (posting && pending && writing);
        assign port.read_data = physical;
        assign port.error = complete && reject;
        assign multicast = peers[0].update;
        assign accepted = writers & completed;

        // Start with posted writes, then exercise a target which
        // takes a second edge for both reads and writes.
        always_ff @(posedge clk) begin
            if (!n_rst) begin
                complete <= 0;
                physical <= INITIAL_LINE;
            end
            else begin
                complete <= pending && !port.complete;
                if (port.complete) begin
                    assert (pending);
                    if (writing) begin
                        assert (target == RAM_BASE && $onehot(lanes));
                        for (int j = 0; j < 8; j++) begin
                            if (lanes[j]) begin
                                physical[8*j +: 8] <= port.write_data[8*j +: 8];
                            end
                        end
                    end
                end
            end
        end

        for (genvar i = 0; i < n; i++) begin : client
            assign links[i].instruction_read = fetch && i == 0;
            assign links[i].instruction_address = location;
            assign links[i].data_read = read && i == 0;
            assign links[i].data_write = writers[i];
            assign links[i].data_address = location;
            assign links[i].data_write_data = {8{payload[i]}};
            assign links[i].data_mask = writers[i] ? 8'h01 << i : 8'hff;
            assign completed[i] = !links[i].data_wait;
            assign peers[i].request = read && i == 0 && is_reservable(location) ?
                COHERENT_READ : COHERENT_NONE;
            assign peers[i].publish = publish && i == 0;
            assign peers[i].lock = lock && i == 0;
            assign peers[i].lock_address = RAM_BASE;
            assign peers[i].snoop_response = SNOOP_PENDING;
            assign peers[i].snoop_line = '0;

            always_ff @(posedge clk) begin
                if (!n_rst) begin
                    payload[i] <= 8'(i);
                    count[i] <= 0;
                end
                else begin
                    if (accepted[i]) begin
                        payload[i] <= payload[i] + 1'b1;
                        count[i] <= count[i] + 1;
                    end
                    if (multicast.valid) begin
                        assert (peers[i].update === multicast);
                    end
                end
            end
        end

        // Check the multicast byte independently of the memory model.
        // Also predict the full line for subsequent reads.
        always_comb begin
            merged = latest;
            granted = '0;
            for (int i = 0; i < n; i++) begin
                if (accepted[i]) begin
                    merged[8*i +: 8] = payload[i];
                    granted.valid = 1;
                    granted.mask[i] = 1;
                end
            end
            granted.data = merged;
            granted.address = RAM_BASE;
        end
        always_ff @(posedge clk) begin
            if (!n_rst) begin
                latest <= INITIAL_LINE;
                for (int i = 0; i < 2; i++) begin
                    pipeline[i] <= '0;
                end
            end
            else begin
                latest <= merged;
                pipeline[0] <= granted;
                pipeline[1] <= pipeline[0];
                assert ($onehot0(accepted));
                if (multicast.valid && multicast.fill) begin
                    assert (multicast.data == latest && multicast.address == RAM_BASE);
                    assert (!pipeline[1].valid);
                end
                else begin
                    assert (multicast.valid == pipeline[1].valid);
                    if (multicast.valid) begin
                        assert (multicast.address == pipeline[1].address);
                        assert (multicast.mask == pipeline[1].mask);
                        for (int j = 0; j < 8; j++) begin
                            if (multicast.mask[j]) begin
                                assert (multicast.data[8*j +: 8] == pipeline[1].data[8*j +: 8]);
                            end
                        end
                    end
                end
            end
        end

        task automatic read_line(input logic [31:0] address, input logic fail);
            location = address;
            reject = fail;
            read = 1;
            do begin
                @(posedge clk);
            end while (!completed[0]);
            assert (data_error == fail);
            if (!fail) begin
                assert (data_response == latest);
            end
            @(negedge clk);
            read = 0;
            reject = 0;
        endtask

        initial begin
            done[n] = 0;
            writers = '0;
            lock = 0;
            publish = 0;
            posting = 1;
            read = 0;
            fetch = 0;
            reject = 0;
            location = RAM_BASE;
            wait (n_rst);
            @(negedge clk);
            read_line(RAM_BASE, 1);
            read_line(RAM_BASE, 0);
            writers = '1;
            repeat (12 * n) begin
                @(posedge clk);
                assert ($onehot(accepted));
            end
            @(negedge clk);
            writers = '0;
            for (int i = 0; i < n; i++) begin
                assert (count[i] == 12);
            end

            // This fetch follows the last store immediately and must
            // observe all its bytes, including the final physical write.
            fetch = 1;
            do begin
                @(posedge clk);
            end while (links[0].instruction_wait);
            assert (links[0].instruction_data == latest && !links[0].instruction_error);
            assert (physical == latest);
            @(negedge clk);
            fetch = 0;
            posting = 0;
            lock = 1;
            do begin
                @(posedge clk);
            end while (peers[0].lock_wait);
            @(negedge clk);
            writers = '1;
            @(posedge clk);
            assert (accepted == mask_t'(1));
            @(negedge clk);
            writers[0] = 0;
            repeat (4) begin
                @(posedge clk);
                assert (accepted == 0);
            end
            @(negedge clk);
            lock = 0;
            while (|writers) begin
                @(posedge clk);
                @(negedge clk);
                for (int i = 1; i < n; i++) begin
                    if (count[i] == 13) begin
                        writers[i] = 0;
                    end
                end
            end

            publish = 1;
            do begin
                @(posedge clk);
            end while (peers[0].publish_wait);
            assert (physical == latest);
            @(negedge clk);
            publish = 0;
            read_line(TIMER_BASE, 1);
            done[n] = 1;
        end
    end

    initial begin
        repeat (3) begin
            @(negedge clk);
        end
        n_rst = 1;
        repeat (3000) begin
            @(negedge clk);
            if (&done) begin
                $display("PASS velocity_bus_tb");
                $finish;
            end
        end
        $fatal(1, "Bus progress timeout");
    end
endmodule
