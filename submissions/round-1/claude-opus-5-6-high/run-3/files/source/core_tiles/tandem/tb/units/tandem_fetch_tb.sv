`timescale 1ns/1ps
`include "tandem_pkg.vh"

// Instruction fetch from a memory model whose words are a function of their
// address, with random fill delays, random consumption, and random redirects
// from every source. Redirects also train the branch target buffer, so later
// fetches follow predictions. The bench checks that each delivered instruction
// is the word at its pc with its predecoded fields, that the pc follows from the
// previous instruction and its prediction, that addresses outside memory
// deliver a fault, and that the words change after an invalidation.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_fetch_tb.sv
module tandem_fetch_tb;
    import tandem_pkg::*;

    localparam int RAM_WORDS = 36864;
    localparam int ROM_WORDS = 1024;
    localparam int CYCLES = 150000;
    logic clk = 1'b0;
    logic n_rst = 1'b0;
    always #5 clk = !clk;

    transfer_t early = '0;
    transfer_t late = '0;
    transfer_t restart = '0;
    logic halt = 1'b0;
    logic invalidate = 1'b0;
    logic idle;
    logic [1:0] available;
    fetched_t front [2];
    logic [1:0] taken = '0;
    logic fill_request;
    logic [PC_W-1:1] fill_address;
    logic fill_ready = 1'b0;
    logic fill_valid = 1'b0;
    logic [63:0] fill_data = '0;
    tandem_fetch #(.RAM_WORDS(RAM_WORDS), .ROM_WORDS(ROM_WORDS)) DUT (
        .clk(clk), .n_rst(n_rst), .early(early), .late(late), .restart(restart), .halt(halt),
        .invalidate(invalidate), .idle(idle), .available(available), .front(front), .taken(taken),
        .fill_request(fill_request), .fill_address(fill_address), .fill_ready(fill_ready),
        .fill_valid(fill_valid), .fill_data(fill_data)
    );

    logic [31:0] version = '0; // changes the content of memory
    function automatic logic [31:0] word_at(input cpc_t pc);
        logic [31:0] mixed;
        mixed = (32'(pc) ^ version) * 32'h9e3779b1;
        return {mixed[31:7], pc[1] ? 7'h13 : 7'h63}; // register-immediate or branch
    endfunction

    cpc_t probe_pc;
    predecoded_t probe;
    tandem_predecoder reference_predecoder (
        .instruction(word_at(probe_pc)), .address(probe_pc), .predecoded(probe)
    );

    logic [PC_W-1:1] requests [$];
    cpc_t expected_pc;
    int delivered = 0;
    int predicted = 0;
    int faults = 0;
    int invalidations = 0;

    function automatic cpc_t random_pc();
        case ($urandom % 16)
            0: return {1'b0, 16'($urandom % ROM_WORDS)};
            1: return {1'b1, 16'(RAM_WORDS + $urandom % 64)}; // outside RAM
            2: return {1'b1, 16'($urandom % RAM_WORDS)};
            default: return {1'b1, 16'($urandom % 96)};
        endcase
    endfunction

    function automatic transfer_t random_transfer(input cpc_t from);
        transfer_t result;
        result = '0;
        result.redirect = 1'b1;
        result.next_pc = random_pc();
        result.pc = from;
        result.target = result.next_pc;
        result.update = 1'b1;
        result.remove = $urandom % 4 == 0;
        result.kind = transfer_kind_t'($urandom);
        result.push = result.kind == KIND_CALL;
        result.counter = 2'($urandom);
        result.ras = 3'($urandom);
        result.history = history_t'($urandom);
        result.next_history = history_t'($urandom);
        return result;
    endfunction

    // One clk cycle. Inputs change just after the edge; the memory model samples
    // the request before it.
    task automatic step();
        logic accepted;
        #1;
        accepted = fill_request && fill_ready;
        if (accepted) begin
            requests.push_back(fill_address);
        end
        @(posedge clk);
        #1;
        early = '0;
        late = '0;
        restart = '0;
        invalidate = 1'b0;
        fill_ready = $urandom % 3 != 0;
        fill_valid = requests.size() != 0 && $urandom % 3 != 0;
        if (fill_valid) begin
            logic [PC_W-1:1] address;
            address = requests.pop_front();
            fill_data = {word_at({address, 1'b1}), word_at({address, 1'b0})};
        end
        #1;
    endtask

    task automatic check_front(input int slot);
        logic outside;
        outside = expected_pc[PC_W-1] ? expected_pc[PC_W-2:0] >= 16'(RAM_WORDS) : expected_pc[PC_W-2:0] >= 16'(ROM_WORDS);
        if (front[slot].pc !== expected_pc || front[slot].fault !== outside) begin
            $fatal(1, "pc %h fault %b, expected %h", full_pc(front[slot].pc), front[slot].fault, full_pc(expected_pc));
        end
        probe_pc = expected_pc;
        #1;
        if (!outside && (front[slot].instruction !== word_at(expected_pc) || front[slot].predecoded !== probe)) begin
            $fatal(1, "instruction %h at %h, expected %h", front[slot].instruction, full_pc(expected_pc), word_at(expected_pc));
        end
        delivered++;
        faults += int'(outside);
        predicted += int'(front[slot].predicted);
        expected_pc = front[slot].predicted ? front[slot].predicted_target : expected_pc + 1'b1;
    endtask

    initial begin
        int quiet;
        quiet = 0;
        repeat (2) begin
            step();
        end
        n_rst = 1'b1;
        while (!idle) begin
            step();
        end
        restart = random_transfer('0);
        restart.update = 1'b0;
        expected_pc = restart.next_pc;
        step();
        for (int cycle = 0; cycle < CYCLES; cycle++) begin
            cpc_t last_pc;
            taken = 2'b00;
            last_pc = expected_pc;
            if ($urandom % 4 != 0) begin
                case (available)
                    2'b11: begin
                        taken = $urandom % 3 == 0 ? 2'b01 : 2'b10;
                    end

                    2'b01: begin
                        taken = 2'b01;
                    end

                    default: begin
                        taken = 2'b00;
                    end
                endcase
            end
            if (available == 2'b10) begin
                $fatal(1, "front[1] is valid without front[0]");
            end
            quiet = available == 2'b00 ? quiet + 1 : 0;
            if (quiet > 200) begin
                $fatal(1, "no instruction for 200 cycles after %h", full_pc(expected_pc));
            end
            if (taken != 2'b00) begin
                check_front(0);
            end
            if (taken[1]) begin
                check_front(1);
            end
            if ($urandom % 24 == 0) begin
                transfer_t transfer;
                transfer = random_transfer(last_pc);
                expected_pc = transfer.next_pc;
                case ($urandom % 3)
                    0: begin
                        early = transfer;
                    end

                    1: begin
                        late = transfer;
                        early = random_transfer(last_pc); // loses against late
                    end

                    default: begin
                        restart = transfer;
                    end
                endcase
            end
            else if ($urandom % 512 == 0) begin
                halt = 1'b1;
                step();
                halt = 1'b0;
                taken = 2'b00;
                while (!idle) begin
                    step();
                end
                version = $urandom;
                invalidate = 1'b1;
                step();
                while (!idle) begin
                    step();
                end
                restart = random_transfer(last_pc);
                expected_pc = restart.next_pc;
                invalidations++;
            end
            step();
        end
        if (predicted < 1000 || faults < 100 || invalidations < 20) begin
            $fatal(1, "stimulus reaches too little: %0d predictions, %0d faults", predicted, faults);
        end
        $display("PASS tandem_fetch_tb: %0d instructions, %0d predicted, %0d faults, %0d invalidations",
            delivered, predicted, faults, invalidations);
        $finish;
    end
endmodule
