`timescale 1ns/1ps
`include "hart_memory_pkg.vh"

// hart_memory with random stores, reservations, conditional stores and reads
// from every hart and beats of the fabric, crowded onto a few doublewords. A reference applies each
// store at the edge that its landed names and checks every read against it, so
// a pass shows one order of stores for all harts. It also checks that stores
// land only while outstanding, that a conditional store fails exactly when
// another store reached the word after the reservation, that every store lands
// within a bound, and that a beat takes four edges.
// Trials: HARTS = 1, 2, 3, 4, 6 and 8.
// Simulation keeps one storage array for all harts; ram_copy_tb checks the
// copies that synthesis uses.
// Run: make sim source/soc/hart_memory/component.toml BENCH=hart_memory_tb.sv
module hart_memory_tb #(
    parameter int CYCLES = 20000
);
    import hart_memory_pkg::*;

    localparam int TRIALS = 6;
    localparam int COUNT [TRIALS] = '{1, 2, 3, 4, 6, 8};
    localparam int DEPTH = 8;
    localparam int ROWS = 4; // doublewords in use
    logic [TRIALS-1:0] done = '0;
    logic clk = 1'b0;
    logic n_rst = 1'b0;
    always #5 clk = ~clk;
    initial begin
        repeat (3) @(negedge clk);
        n_rst = 1'b1;
    end

    for (genvar trial = 0; trial < TRIALS; trial++) begin : trials
        localparam int HARTS = COUNT[trial];
        localparam int LONGEST = 8 * DEPTH * HARTS + 16; // cycles from a store to its landing
        logic [HARTS-1:0] read;
        logic [HARTS-1:0][17:3] read_address;
        logic [HARTS-1:0][63:0] read_data;
        hart_store_t [HARTS-1:0] store;
        logic [HARTS-1:0] landed;
        logic [HARTS-1:0] landed_failed;
        logic beat_valid;
        logic beat_write;
        logic [17:3] beat_address;
        logic [7:0] beat_mask;
        logic [63:0] beat_write_data;
        logic beat_done;
        logic [63:0] beat_read_data;
        int beat_age; // edges since the beat was presented
        logic [63:0] beat_expected;
        hart_memory #(.HARTS(HARTS), .BYTES(131072), .STORE_DEPTH(DEPTH)) dut (
            .clk(clk), .n_rst(n_rst), .read(read), .read_address(read_address), .read_data(read_data),
            .store(store), .landed(landed), .landed_failed(landed_failed),
            .beat_valid(beat_valid), .beat_write(beat_write), .beat_address(beat_address), .beat_mask(beat_mask),
            .beat_write_data(beat_write_data), .beat_done(beat_done), .beat_read_data(beat_read_data)
        );

        logic [63:0] model [ROWS];
        hart_store_t outstanding [HARTS*DEPTH]; // a ring of DEPTH stores for each hart
        int issued [HARTS];
        int retired [HARTS]; // stores landed; issued - retired are outstanding
        int age [HARTS]; // of the oldest outstanding store
        logic [HARTS-1:0] reserved; // in landing order
        logic [HARTS-1:0][17:2] reserved_address;
        logic [HARTS-1:0] pairing; // the last atomic step was a reservation
        logic [HARTS-1:0][17:2] pending_address; // of that reservation
        logic [HARTS-1:0] check;
        logic [HARTS-1:0][63:0] expected;
        int successes = 0;
        int failures = 0;

        initial begin
            read = '0;
            store = '0;
            beat_valid = 1'b0;
            beat_age = 0;
            reserved = '0;
            pairing = '0;
            check = '0;
            for (int i = 0; i < ROWS; i++) begin
                dut.storage[i] = '0;
                model[i] = '0;
            end
            for (int h = 0; h < HARTS; h++) begin
                age[h] = 0;
                issued[h] = 0;
                retired[h] = 0;
            end
            wait (n_rst);
            for (int cycle = 0; cycle < CYCLES; cycle++) begin
                @(negedge clk);
                for (int h = 0; h < HARTS; h++) begin
                    assert (!check[h] || read_data[h] == expected[h])
                    else begin
                        $fatal(1, "HARTS=%0d hart %0d: read %016x, expected %016x", HARTS, h, read_data[h], expected[h]);
                    end
                    check[h] = 1'b0;
                end
                // Reads of this edge see the stores of earlier edges only.
                for (int h = 0; h < HARTS; h++) begin
                    read[h] = $urandom_range(3) != 0;
                    read_address[h] = 15'($urandom_range(ROWS - 1));
                    if (read[h]) begin
                        expected[h] = model[int'(read_address[h])];
                        check[h] = 1'b1;
                    end
                end
                land();
                beat();
                for (int h = 0; h < HARTS; h++) begin
                    issue(h);
                end
            end
            assert (HARTS == 1 || (successes > 100 && failures > 100))
            else begin
                $fatal(1, "HARTS=%0d: %0d conditional stores passed and %0d failed", HARTS, successes, failures);
            end
            done[trial] = 1'b1;
        end

        // Landings at the coming edge. Two harts can land at one edge only on
        // different words, so their order does not matter.
        task automatic land();
            for (int h = 0; h < HARTS; h++) begin
                if (landed[h]) begin
                    hart_store_t s;
                    assert (issued[h] != retired[h])
                    else begin
                        $fatal(1, "HARTS=%0d hart %0d: landing without a store", HARTS, h);
                    end
                    s = outstanding[h*DEPTH+retired[h]%DEPTH];
                    retired[h]++;
                    age[h] = 0;
                    assert (landed_failed[h] == (s.conditional && !reserved[h]))
                    else begin
                        $fatal(1, "HARTS=%0d hart %0d: failed=%0b, reserved=%0b", HARTS, h, landed_failed[h], reserved[h]);
                    end
                    if (s.conditional) begin
                        successes += int'(!landed_failed[h]);
                        failures += int'(landed_failed[h]);
                        reserved[h] = 1'b0;
                    end
                    if (s.reserve) begin
                        reserved[h] = 1'b1;
                        reserved_address[h] = s.address;
                    end
                    else if (!landed_failed[h]) begin
                        for (int b = 0; b < 8; b++) begin
                            if (s.mask[b]) begin
                                model[int'(s.address[17:3])][8*b+:8] = s.data[8*b+:8];
                            end
                        end
                        break_reservations(h, s.address[17:3], s.mask);
                    end
                end
                else if (issued[h] != retired[h]) begin
                    age[h]++;
                    assert (age[h] < LONGEST)
                    else begin
                        $fatal(1, "HARTS=%0d hart %0d: a store does not land", HARTS, h);
                    end
                end
            end
        endtask

        // A write that is not from hart h ends reservations of its words.
        task automatic break_reservations(input int h, input logic [17:3] address, input logic [7:0] mask);
            for (int other = 0; other < HARTS; other++) begin
                if (other != h && reserved_address[other][17:3] == address &&
                        mask[4*reserved_address[other][2]+:4] != '0) begin
                    reserved[other] = 1'b0;
                end
            end
        endtask

        // The beat reads and writes at the fourth edge after its presentation.
        task automatic beat();
            if (beat_valid) begin
                beat_age++;
                assert (beat_done == (beat_age == 4))
                else begin
                    $fatal(1, "HARTS=%0d: beat_done=%0b after %0d edges", HARTS, beat_done, beat_age);
                end
                if (beat_age == 3) begin
                    beat_expected = model[int'(beat_address)];
                    if (beat_write) begin
                        for (int b = 0; b < 8; b++) begin
                            if (beat_mask[b]) begin
                                model[int'(beat_address)][8*b+:8] = beat_write_data[8*b+:8];
                            end
                        end
                        break_reservations(HARTS, beat_address, beat_mask);
                    end
                end
                if (beat_done) begin
                    assert (beat_read_data == beat_expected)
                    else begin
                        $fatal(1, "HARTS=%0d: beat read %016x, expected %016x", HARTS, beat_read_data, beat_expected);
                    end
                    beat_valid = 1'b0;
                end
            end
            else if ($urandom_range(15) == 0) begin
                beat_valid = 1'b1;
                beat_age = 0;
                beat_write = 1'($urandom);
                beat_address = 15'($urandom_range(ROWS - 1));
                beat_mask = 8'($urandom);
                beat_write_data = {$urandom, $urandom};
            end
        endtask

        // A conditional store follows a reservation of the same word, with
        // plain stores of the same hart possibly in between.
        task automatic issue(input int h);
            store[h] = '0;
            if (issued[h] - retired[h] < DEPTH && $urandom_range(2) != 0) begin
                store[h].valid = 1'b1;
                store[h].address = {15'($urandom_range(ROWS - 1)), 1'($urandom)};
                store[h].data = {$urandom, $urandom};
                case ($urandom_range(3))
                    0: begin
                        store[h].mask = 8'hff;
                    end

                    1: begin
                        store[h].mask = 8'h01 << {store[h].address[2], 2'($urandom)};
                    end

                    2: begin
                        store[h].mask = 8'h0f << {store[h].address[2], 2'b00};
                    end

                    default: begin
                        if (!pairing[h]) begin
                            store[h].reserve = 1'b1;
                            pending_address[h] = store[h].address;
                        end
                        else begin
                            store[h].conditional = 1'b1;
                            store[h].address = pending_address[h];
                            store[h].mask = 8'h0f << {store[h].address[2], 2'b00};
                        end
                        pairing[h] = !pairing[h];
                    end
                endcase
                outstanding[h*DEPTH+issued[h]%DEPTH] = store[h];
                issued[h]++;
            end
        endtask
    end

    initial begin
        wait (&done);
        $display("PASS hart_memory_tb: %0d hart counts", TRIALS);
        $finish;
    end
endmodule
