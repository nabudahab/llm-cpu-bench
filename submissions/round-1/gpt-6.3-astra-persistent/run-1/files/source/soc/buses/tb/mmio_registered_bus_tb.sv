`timescale 1ns/1ps
`include "mmio_if.vh"

// Two four-byte devices share a beat. Script wait states, errors,
// adjacent accesses and reset during a stalled request. Check fields,
// capture latency, cancellation and a single response per request.
// Trials 0 through 3 select internal only, both, external only and
// no devices. A hole uses the external fallback or returns an error.
// Run: make sim source/soc/buses/registered.toml BENCH=mmio_registered_bus_tb
module mmio_registered_bus_tb;
    logic clk = 0;
    wire [3:0] done;

    always #5 clk = !clk;

    for (genvar trial = 0; trial < 4; trial++) begin : trials
        localparam bit INTERNAL = trial < 2;
        localparam bit EXTERNAL = trial == 1 || trial == 2;
        localparam int DEVICES = trial == 3 ? 0 : 2;
        localparam int PORTS = DEVICES > 0 ? DEVICES : 1;
        localparam int WIDTH = 32 * PORTS;
        localparam logic [31:0] BEAT = 32'h1000; // two adjacent words

        mmio_if bus();
        mmio_if devices[PORTS]();
        mmio_if fallback();
        logic finished = 0;
        logic accept;
        logic reject;
        logic [63:0] response;
        logic [PORTS-1:0] active;

        assign done[trial] = finished;
        assign trials[trial].bus.clk = clk;
        mmio_registered_bus #(
            .NUM_DEVICES(DEVICES),
            .BASES(WIDTH'({BEAT + 32'd4, BEAT})),
            .SIZES(WIDTH'({2{32'd4}})),
            .ENABLE_INTERNAL(INTERNAL),
            .ENABLE_EXTERNAL(EXTERNAL)
        ) dut (
            .bus(bus), .downstream(devices), .external_bus(fallback)
        );

        for (genvar port = 0; port < PORTS; port++) begin : targets
            assign active[port] = devices[port].valid;
            assign devices[port].ready = accept;
            assign devices[port].error = reject;
            assign devices[port].read_data = response;
            always @(posedge clk) begin
                if (devices[port].valid) begin
                    assert (trials[trial].bus.n_rst && trials[trial].bus.valid && !trials[trial].bus.ready &&
                        devices[port].address == trials[trial].bus.address && devices[port].write == trials[trial].bus.write &&
                        devices[port].byte_enable == trials[trial].bus.byte_enable &&
                        devices[port].write_data == trials[trial].bus.write_data)
                    else begin
                        $fatal(1, "Trial %0d device %0d altered request", trial, port);
                    end
                end
            end
        end
        assign trials[trial].fallback.ready = accept;
        assign trials[trial].fallback.error = reject;
        assign trials[trial].fallback.read_data = response;

        // Change the live target response right after the completion
        // edge. The host must get the values from the edge itself.
        task automatic transfer(input logic [31:0] address, input bit upper,
            input bit write, input bit fail, input int stalls);
            logic [PORTS-1:0] hit;
            bit forward;
            bit hole;
            logic [63:0] expected;
            hit = '0;
            if (INTERNAL && address == BEAT) begin
                hit[int'(upper)] = 1'b1;
            end
            forward = EXTERNAL && hit == 0;
            hole = !forward && hit == 0;
            expected = {$urandom(), $urandom()};
            trials[trial].bus.address = address;
            trials[trial].bus.valid = 1;
            trials[trial].bus.write = write;
            trials[trial].bus.write_data = {$urandom(), $urandom()};
            trials[trial].bus.byte_enable = upper ? 8'hf0 : 8'h0f;
            accept = 1;
            reject = fail;
            response = ~expected;
            #1;
            if (trials[trial].bus.ready || active != 0 || trials[trial].fallback.valid != forward) begin
                $fatal(1, "Trial %0d request arrived on the wrong edge", trial);
            end
            if (hit != 0) begin
                @(negedge clk);
            end
            if (!hole) begin
                accept = 0;
                repeat (stalls) begin
                    #1;
                    if (trials[trial].bus.ready || active != hit || trials[trial].fallback.valid != forward) begin
                        $fatal(1, "Trial %0d lost a stalled request", trial);
                    end
                    @(negedge clk);
                end
                accept = 1;
                response = expected;
                #1;
                if (trials[trial].bus.ready || active != hit || trials[trial].fallback.valid != forward) begin
                    $fatal(1, "Trial %0d missed device completion", trial);
                end
            end
            @(negedge clk);
            reject = !fail;
            response = ~expected;
            #1;
            if (!trials[trial].bus.ready || trials[trial].bus.error != (fail || hole) ||
                (!hole && trials[trial].bus.read_data != expected) ||
                active != 0 || trials[trial].fallback.valid) begin
                $fatal(1, "Trial %0d incorrect or repeated response", trial);
            end
            @(negedge clk);
        endtask

        initial begin
            trials[trial].bus.n_rst = 0;
            trials[trial].bus.valid = 0;
            accept = 0;
            repeat (3) @(negedge clk);
            trials[trial].bus.n_rst = 1;
            transfer(BEAT, 0, 0, 0, 0);
            transfer(BEAT, 1, 1, 0, 5);
            transfer(BEAT, 0, 1, 1, 1);
            transfer(BEAT + 8, 0, 0, 0, 4);

            accept = 0;
            trials[trial].bus.address = BEAT;
            trials[trial].bus.byte_enable = 8'h01;
            @(negedge clk);
            trials[trial].bus.valid = 0;
            trials[trial].bus.n_rst = 0;
            #1;
            if (active != 0 || trials[trial].bus.ready || trials[trial].fallback.valid) begin
                $fatal(1, "Trial %0d reset left a transfer active", trial);
            end
            #1;
            trials[trial].bus.n_rst = 1;
            @(negedge clk);
            transfer(BEAT, 1, 0, 0, 0);
            trials[trial].bus.valid = 0;
            finished = 1;
        end
    end

    initial begin
        wait (&done);
        $display("PASS mmio_registered_bus_tb");
        $finish;
    end
endmodule
