`timescale 1ns/1ps
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "memory_map_pkg.vh"

// Two requesters share a one-beat synchronous RAM model. Check arbitration,
// a byte breaking a reservation, SC consumption, AMO ordering against a
// competing writer, exchanges, a delayed instruction error and consecutive
// blocking data requests that change direction.
// Run: make sim configs/swift.toml BENCH=parallel_fabric_tb.sv
module parallel_fabric_tb;
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import riscv_pkg::*;
    import memory_map_pkg::RAM_BASE;

    logic clk = 0;
    logic n_rst = 0;
    cache_fabric_if serial[2]();
    coherent_bus_if ports[2]();
    memory_port_if #(.READERS(2)) ramif();
    parallel_request_t [1:0] command;
    logic [1:0] granted;
    beat_t data = 0;
    beat_t observed;
    logic fetch;
    logic data_read;
    logic data_write;
    localparam beat_t PAYLOAD = {32'hcab0_000e, 32'h8168_a5c3};
    localparam byte_mask_t HIGH_WORD = 8'hf0;

    always #5 clk = !clk;

    parallel_fabric #(.NUM_TILES(2)) dut (
        .clk(clk), .n_rst(n_rst), .cache_bus(serial), .coherent(ports), .ramif(ramif)
    );

    for (genvar i = 0; i < 2; i++) begin : clients
        assign serial[i].instruction_read = i == 1 && fetch;
        assign serial[i].instruction_address = RAM_BASE;
        assign serial[i].data_read = i == 1 && data_read;
        assign serial[i].data_write = i == 1 && data_write;
        assign serial[i].data_address = memory_map_pkg::BOOT_ROM_BASE;
        assign serial[i].data_mask = HIGH_WORD;
        assign serial[i].data_write_data = PAYLOAD;
        assign ports[i].parallel_request = command[i];
        assign granted[i] = ports[i].parallel_reply.grant;
        assign ports[i].lookahead_address = RAM_BASE;
        assign ramif.direct_data[i] = data;
    end

    always_ff @(posedge clk) begin
        observed <= ports[0].parallel_reply.data;
        for (int lane = 0; lane < 8; lane++) begin
            if (ramif.direct_lanes[lane]) begin
                data[8*lane+:8] <= ramif.direct_write_data[8*lane+:8];
            end
        end
    end

    task automatic check_edge(input logic [1:0] expected, input byte_mask_t mask,
        input logic [1:0] contenders = 0);
        ports[0].next_store = contenders[0];
        ports[1].next_store = contenders[1];
        @(posedge clk);
        if (granted !== expected || ramif.direct_lanes !== mask) begin
            $display("reset=%b request=%h ports=%h", n_rst, command[0], ports[0].parallel_request);
            $fatal(1, "Expected grants %b lanes %h, got %b %h", expected, mask, granted, ramif.direct_lanes);
        end
        @(negedge clk);
    endtask

    initial begin
        command[0] = '0;
        command[1] = '0;
        fetch = 1'b0;
        data_read = 1'b0;
        data_write = 1'b0;
        ramif.complete = 1'b0;
        ramif.error = 1'b0;
        ramif.read_data = '0;
        repeat (3) @(negedge clk);
        n_rst = 1'b1;

        // Both clients keep asking. The bytes reach RAM one per edge.
        command[0] = '{valid: 1'b1, address: RAM_BASE, data: 9, lanes: 8'h01, default: '0};
        command[1] = '{valid: 1'b1, address: RAM_BASE + 1, data: 256, lanes: 8'h02, default: '0};
        check_edge(0, 0, 2'b11);
        repeat (2) begin
            check_edge(2'b01, 8'h01, 2'b11);
            check_edge(2'b10, 8'h02, 2'b11);
        end

        command[0].atomic = 1'b1;
        command[0].operation = LR;
        command[0].lanes = 8'h0f;
        check_edge(2'b01, 0, 2'b10);
        command[0].valid = 1'b0;
        check_edge(2'b10, 8'h02, 2'b01);
        command[1].valid = 1'b0;
        command[0].valid = 1'b1;
        command[0].operation = SC;
        check_edge(2'b01, 0, 2'b01);
        command[0].operation = LR;
        check_edge(2'b01, 0, 2'b01);
        command[0].operation = SC;
        check_edge(2'b01, 8'h0f, 2'b01);
        check_edge(2'b01, 0, 2'b01);
        if (data != 9) begin
            $fatal(1, "SC leaves %h, expected 9", data);
        end

        // AMOADD returns 9 and stores 18. The other client can only
        // write its high byte after that indivisible increment.
        command[0].operation = 5'b00000; // AMOADD.W
        command[1].valid = 1'b1;
        check_edge(0, 0, 2'b11);
        check_edge(2'b01, 8'h0f, 2'b10);
        if (observed != 9 || data != 18) begin
            $fatal(1, "AMOADD returned %h and left %h", observed, data);
        end
        command[0].valid = 1'b0;
        check_edge(2'b10, 8'h02);
        command[1].valid = 1'b0;
        if (data != 274) begin
            $fatal(1, "Peer byte store leaves %h, expected 256+18", data);
        end

        // Swap the high word twice without an empty cycle between
        // grants. The low word still holds the peer's byte.
        command[0].operation = 5'b00001; // AMOSWAP.W
        command[0].address = RAM_BASE + 4;
        command[0].lanes = 8'hf0;
        command[0].data = {32'd307, 32'b0};
        command[0].valid = 1'b1;
        check_edge(0, 0, 2'b01);
        check_edge(2'b01, 8'hf0, 2'b01);
        if (observed != 274 || data != {32'd307, 32'd274}) begin
            $fatal(1, "First swap returned %h and left %h", observed, data);
        end
        command[0].data = {32'd404, 32'b0};
        check_edge(2'b01, 8'hf0);
        if (observed != {32'd307, 32'd274} || data != {32'd404, 32'd274}) begin
            $fatal(1, "Second swap returned %h and left %h", observed, data);
        end
        command[0].valid = 1'b0;
        fetch = 1'b1;
        repeat (3) check_edge(0, 0);
        if (!ramif.valid || ramif.operation != MEMORY_FETCH || ramif.address != RAM_BASE) begin
            $fatal(1, "Instruction request changed under backpressure");
        end
        ramif.error = 1'b1;
        ramif.complete = 1'b1;
        check_edge(0, 0);
        if (!serial[0].instruction_wait || serial[1].instruction_wait || !serial[1].instruction_error) begin
            $fatal(1, "Expected an instruction error on port 1");
        end
        // Model a rejected ROM write followed immediately by a read.
        check_edge(0, 0);
        fetch = 1'b0;
        ramif.complete = 1'b0;
        data_write = 1'b1;
        repeat (3) check_edge(0, 0);
        if (!ramif.valid || ramif.operation !== MEMORY_WRITE || ramif.address !== memory_map_pkg::BOOT_ROM_BASE ||
                ramif.byte_enable !== HIGH_WORD || ramif.write_data !== PAYLOAD) begin
            $fatal(1, "Incorrect blocking write to ROM");
        end
        ramif.complete = 1'b1;
        check_edge(0, 0);
        if (!serial[0].data_wait || serial[1].data_wait || !serial[1].data_error) begin
            $fatal(1, "Write error went to the wrong port");
        end
        check_edge(0, 0);
        data_write = 1'b0;
        data_read = 1'b1;
        ramif.complete = 1'b0;
        ramif.error = 1'b0;
        ramif.read_data = ~PAYLOAD;
        repeat (3) check_edge(0, 0);
        if (!ramif.valid || ramif.operation !== MEMORY_READ || ramif.address !== memory_map_pkg::BOOT_ROM_BASE ||
                ramif.byte_enable !== HIGH_WORD) begin
            $fatal(1, "Read after fault used a stale command");
        end
        ramif.complete = 1'b1;
        check_edge(0, 0);
        if (serial[1].data_wait || serial[1].data_error ||
                serial[1].data_read_data[63:32] !== ~PAYLOAD[63:32]) begin
            $fatal(1, "Expected successful ROM read on port 1");
        end
        check_edge(0, 0);
        $display("PASS parallel_fabric_tb");
        $finish;
    end
endmodule
