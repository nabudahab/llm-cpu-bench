`timescale 1ns/1ps
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"

// device_bus with one to four scripted tiles and a target of random latency.
// Each tile keeps an independent random request on its instruction and its data
// channel. The bench checks that the target sees one stable beat at a time,
// that the beat is the one its requester holds, that data, error and completion
// reach only that requester, that every waiting tile is served within one round,
// and that the sideband stays idle.
// Trials: index = NUM_TILES - 1. Each runs until every tile has completed BEATS
// beats on both channels.
// Run: make sim configs/tandem.toml BENCH=device_bus_tb.sv
module device_bus_tb #(
    parameter int BEATS = 400
);
    import memory_bus_pkg::*;

    localparam int TRIALS = 4;
    logic [TRIALS-1:0] done;
    logic clk = 1'b0;
    logic n_rst = 1'b0;
    always #5 clk = ~clk;
    initial begin
        repeat (3) @(negedge clk);
        n_rst = 1'b1;
    end

    // Contents of every address, so that a response identifies its request.
    function automatic beat_t contents(input logic [31:0] address);
        return {~address, address ^ 32'h5a5a0000};
    endfunction

    function automatic logic refuses(input logic [31:0] address);
        return address[5:3] == 3'd7;
    endfunction

    for (genvar trial = 0; trial < TRIALS; trial++) begin : trials
        localparam int NUM_TILES = trial + 1;
        cache_fabric_if bus[NUM_TILES]();
        coherent_bus_if link[NUM_TILES]();
        memory_port_if target();
        device_bus #(.NUM_TILES(NUM_TILES)) dut (
            .clk(clk), .n_rst(n_rst), .cache_bus(bus), .coherent(link), .ramif(target)
        );

        logic [NUM_TILES-1:0] fetches;
        logic [NUM_TILES-1:0] reads;
        logic [NUM_TILES-1:0] writes;
        logic [NUM_TILES-1:0][31:0] fetch_address;
        logic [NUM_TILES-1:0][31:0] data_address;
        beat_t [NUM_TILES-1:0] write_data;
        byte_mask_t [NUM_TILES-1:0] mask;
        logic [NUM_TILES-1:0] fetch_completes;
        logic [NUM_TILES-1:0] data_completes;
        logic [NUM_TILES-1:0] finished;
        int passed_over [NUM_TILES]; // beats of other tiles since this tile's request began
        int owner; // tile of the target's beat, found by its address

        // Addresses carry the tile in bits 19:16 and the channel in bit 20.
        for (genvar t = 0; t < NUM_TILES; t++) begin : tile
            int fetched = 0;
            int transferred = 0;
            assign bus[t].instruction_read = fetches[t];
            assign bus[t].instruction_address = fetch_address[t];
            assign bus[t].data_read = reads[t];
            assign bus[t].data_write = writes[t];
            assign bus[t].data_address = data_address[t];
            assign bus[t].data_write_data = write_data[t];
            assign bus[t].data_mask = mask[t];
            assign link[t].request = coherence_pkg::COHERENT_NONE;
            assign link[t].snoop_response = coherence_pkg::SNOOP_MISS;
            assign link[t].snoop_line = '0;
            assign link[t].lock = 1'b0;
            assign link[t].lock_address = '0;
            assign fetch_completes[t] = fetches[t] && !bus[t].instruction_wait;
            assign data_completes[t] = (reads[t] || writes[t]) && !bus[t].data_wait;
            assign finished[t] = fetched >= BEATS && transferred >= BEATS;

            always_ff @(posedge clk or negedge n_rst) begin
                if (!n_rst) begin
                    fetches[t] <= 1'b0;
                    reads[t] <= 1'b0;
                    writes[t] <= 1'b0;
                end
                else begin
                    if (fetch_completes[t]) begin
                        fetches[t] <= 1'b0;
                        fetched <= fetched + 1;
                        assert (bus[t].instruction_data == contents(fetch_address[t]) &&
                            bus[t].instruction_error == refuses(fetch_address[t]))
                        else begin
                            $fatal(1, "trial %0d tile %0d: wrong fetch response", trial, t);
                        end
                    end
                    else if (!fetches[t] && $urandom_range(3) == 0) begin
                        fetches[t] <= 1'b1;
                        fetch_address[t] <= {11'd0, 1'b0, 4'(t), 13'($urandom), 3'b000};
                    end
                    if (data_completes[t]) begin
                        reads[t] <= 1'b0;
                        writes[t] <= 1'b0;
                        transferred <= transferred + 1;
                        assert ((writes[t] || bus[t].data_read_data == contents(data_address[t])) &&
                            bus[t].data_error == refuses(data_address[t]))
                        else begin
                            $fatal(1, "trial %0d tile %0d: wrong data response", trial, t);
                        end
                    end
                    else if (!(reads[t] || writes[t]) && $urandom_range(3) == 0) begin
                        if ($urandom_range(1) == 0) begin
                            reads[t] <= 1'b1;
                        end
                        else begin
                            writes[t] <= 1'b1;
                        end
                        data_address[t] <= {11'd0, 1'b1, 4'(t), 13'($urandom), 3'b000};
                        write_data[t] <= {$urandom, $urandom};
                        mask[t] <= 8'($urandom);
                    end
                    assert ((fetches[t] || bus[t].instruction_wait) && ((reads[t] || writes[t]) || bus[t].data_wait))
                    else begin
                        $fatal(1, "trial %0d tile %0d: completion without a request", trial, t);
                    end
                    assert (!link[t].shared && !link[t].upgrade_wait && !link[t].lock_wait &&
                        link[t].snoop_command == coherence_pkg::SNOOP_NONE)
                    else begin
                        $fatal(1, "trial %0d tile %0d: sideband activity", trial, t);
                    end
                end
            end
        end

        // Target.
        logic respond;
        logic beat_seen;
        logic [31:0] seen_address;
        memory_operation_t seen_operation;
        assign owner = int'(target.address[19:16]);
        assign target.complete = target.valid && respond;
        assign target.error = target.complete && refuses(target.address);
        assign target.read_data = contents(target.address);
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                respond <= 1'b0;
                beat_seen <= 1'b0;
                for (int t = 0; t < NUM_TILES; t++) begin
                    passed_over[t] <= 0;
                end
            end
            else begin
                respond <= $urandom_range(2) == 0;
                beat_seen <= target.valid && !target.complete;
                seen_address <= target.address;
                seen_operation <= target.operation;
                if (target.valid) begin
                    assert (!beat_seen || (target.address == seen_address && target.operation == seen_operation))
                    else begin
                        $fatal(1, "trial %0d: the beat changed while it waited", trial);
                    end
                    if (target.address[20]) begin
                        assert (target.address == data_address[owner] && target.byte_enable == mask[owner] &&
                            (writes[owner] ? target.operation == MEMORY_WRITE && target.write_data == write_data[owner] :
                                reads[owner] && target.operation == MEMORY_READ))
                        else begin
                            $fatal(1, "trial %0d: data beat differs from tile %0d's request", trial, owner);
                        end
                    end
                    else begin
                        assert (fetches[owner] && target.address == fetch_address[owner] && target.operation == MEMORY_FETCH)
                        else begin
                            $fatal(1, "trial %0d: fetch beat differs from tile %0d's request", trial, owner);
                        end
                    end
                end
                for (int t = 0; t < NUM_TILES; t++) begin
                    if (!(fetches[t] || reads[t] || writes[t]) || (target.valid && owner == t)) begin
                        passed_over[t] <= 0;
                    end
                    else if (target.complete) begin
                        passed_over[t] <= passed_over[t] + 1;
                    end
                    // One beat can be under way when the request arrives.
                    assert (passed_over[t] <= NUM_TILES)
                    else begin
                        $fatal(1, "trial %0d: tile %0d was passed over", trial, t);
                    end
                end
            end
        end
        assign done[trial] = &finished;
    end

    initial begin
        wait (&done);
        $display("PASS device_bus_tb: one to four tiles");
        $finish;
    end
    initial begin
        #20ms;
        $fatal(1, "device_bus_tb: no progress, done=%b", done);
    end
endmodule
