`timescale 1ns/1ps

// Store buffer behind a model of stages I to Y and of one memory copy. Random
// stores and loads use few words, so that most loads meet several buffered
// stores. Memory accepts and lands stores after random delays. Checks each
// load's bytes against the program order, the order and content of the stores
// sent, that room prevents overflow, and that empty and sent agree with the
// model.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_store_buffer_tb.sv
module tandem_store_buffer_tb;
    localparam int ADDRESS_W = 4;
    localparam int WORDS = 2**ADDRESS_W;
    localparam int CYCLES = 60000;
    typedef struct packed {
        logic store;
        logic load;
        logic [ADDRESS_W-1:0] address;
        logic [7:0] mask;
        logic [63:0] data;
    } access_t;
    logic clk = 1'b0;
    logic n_rst = 1'b0;
    always #5 clk = !clk;

    access_t stages [1:3] = '{default: '0}; // R, X, Y
    logic [7:0] forward_hit;
    logic [63:0] forward_data;
    logic room;
    logic empty;
    logic sent;
    logic memory_valid;
    logic [ADDRESS_W-1:0] memory_address;
    logic [63:0] memory_data;
    logic [7:0] memory_mask;
    logic memory_ready = 1'b0;
    logic landing = 1'b0;
    logic [1:0] pending = '0;
    // The DUT's inputs are plain signals: Verilator 5.020 does not reevaluate
    // combinational logic when a process writes an element of stages.
    logic [31:0] lookup_base = '0;
    logic [31:0] lookup_offset = '0;
    logic push = 1'b0;
    logic [7:0] push_mask = '0;
    logic [63:0] push_data = '0;
    tandem_store_buffer #(.ADDRESS_W(ADDRESS_W)) DUT (
        .clk(clk), .n_rst(n_rst), .lookup_base(lookup_base), .lookup_offset(lookup_offset), .push(push),
        .push_mask(push_mask), .push_data(push_data), .forward_hit(forward_hit),
        .forward_data(forward_data), .pending(pending), .room(room), .empty(empty), .sent(sent),
        .memory_valid(memory_valid), .memory_address(memory_address), .memory_data(memory_data),
        .memory_mask(memory_mask), .memory_ready(memory_ready), .landing(landing)
    );

    logic [63:0] program_view [WORDS] = '{default: '0}; // all stores pushed so far
    logic [63:0] copy [WORDS] = '{default: '0};         // stores landed so far
    logic [63:0] copy_read = '0;
    access_t expected_sends [$];
    access_t accepted [$];
    int loads = 0;
    int stores = 0;

    function automatic logic [63:0] merge(input logic [63:0] old, input logic [63:0] data, input logic [7:0] mask);
        logic [63:0] result;
        for (int b = 0; b < 8; b++) begin
            result[8*b +: 8] = mask[b] ? data[8*b +: 8] : old[8*b +: 8];
        end
        return result;
    endfunction

    task automatic check_outputs();
        logic [63:0] value;
        if (stages[3].load) begin
            for (int b = 0; b < 8; b++) begin
                if (!forward_hit[b] && forward_data[8*b +: 8] !== '0) begin
                    $fatal(1, "byte %0d carries data without a hit", b);
                end
            end
            value = merge(copy_read, forward_data, forward_hit);
            if (value !== program_view[stages[3].address]) begin
                $fatal(1, "load of word %0d: %h, expected %h", stages[3].address, value, program_view[stages[3].address]);
            end
            loads++;
        end
        if (empty !== (expected_sends.size() == 0 && accepted.size() == 0) || sent !== (expected_sends.size() == 0)) begin
            $fatal(1, "empty %b, sent %b with %0d unsent and %0d accepted stores", empty, sent,
                expected_sends.size(), accepted.size());
        end
    endtask

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1'b1;
        for (int cycle = 0; cycle < CYCLES; cycle++) begin
            access_t issue;
            int burst;
            @(negedge clk);
            burst = (cycle / 64) % 3; // 0: memory rarely ready, 2: always
            memory_ready = 32'($urandom % 4) < 2 * burst;
            landing = accepted.size() != 0 && $urandom % 3 != 0;
            #1;
            check_outputs();
            issue.address = ADDRESS_W'($urandom % 5);
            issue.data = {$urandom, $urandom};
            issue.mask = 8'($urandom);
            issue.store = room && $urandom % 2 == 0;
            issue.load = !issue.store;
            // The model takes the coming clk edge. The load in X reads the copy on
            // that edge, before a landing store.
            copy_read = copy[stages[2].address];
            if (landing) begin
                access_t store;
                store = accepted.pop_front();
                copy[store.address] = merge(copy[store.address], store.data, store.mask);
            end
            if (memory_valid && memory_ready) begin
                access_t store;
                store = expected_sends.pop_front();
                if (memory_address !== store.address || memory_data !== store.data || memory_mask !== store.mask) begin
                    $fatal(1, "sent %h to word %0d, expected %h to %0d", memory_data, memory_address, store.data, store.address);
                end
                accepted.push_back(store);
            end
            if (stages[3].store) begin
                program_view[stages[3].address] = merge(program_view[stages[3].address], stages[3].data, stages[3].mask);
                expected_sends.push_back(stages[3]);
                stores++;
                if (expected_sends.size() + accepted.size() > 8) begin
                    $fatal(1, "room let a ninth store in");
                end
            end
            @(posedge clk);
            #1; // inputs change after the edge that samples them
            stages[3] = stages[2];
            stages[2] = stages[1];
            stages[1] = issue;
            // Every split of a byte address in the word, carries included.
            lookup_offset = $urandom % 4 == 0 ? $urandom % 64 : $urandom;
            lookup_base = {29'(stages[2].address), 3'($urandom)} - lookup_offset;
            push = stages[3].store;
            pending = 2'(stages[1].store) + 2'(stages[2].store) + 2'(stages[3].store);
            push_mask = stages[3].mask;
            push_data = stages[3].data;
        end
        $display("PASS tandem_store_buffer_tb: %0d stores, %0d loads", stores, loads);
        $finish;
    end
endmodule
