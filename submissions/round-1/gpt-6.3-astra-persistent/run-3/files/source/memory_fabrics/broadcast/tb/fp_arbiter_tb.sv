`timescale 1ns/1ps
`include "fp_channel_pkg.vh"

// One through four requesters stream tagged values, word conversions,
// divides and fused operations into a single execution pipeline. Check
// ownership, cyclic priority, destination order, flags, direct dispatch for client zero,
// reset with pending work and simultaneous integer and floating returns.
// Run: make sim configs/forge.toml BENCH=fp_arbiter_tb
module fp_arbiter_tb;
    import fp_channel_pkg::*;
    import riscv_pkg::*;

    localparam int TRANSFERS = 192; // wraps the tag queue repeatedly
    localparam logic [63:0] ONE = 64'h3ff0000000000000;
    localparam logic [63:0] TWO = 64'h4000000000000000;
    localparam logic [63:0] THREE = 64'h4008000000000000;

    typedef struct packed {
        logic [63:0] value;
        logic [4:0] flags;
        regidx_t rd;
    } answer_t;

    logic clk = 0;
    logic n_rst = 0;
    logic [4:1] done;
    always #5 clk = !clk;

    for (genvar n = 1; n <= 4; n++) begin : trial
        fp_request_t [n-1:0] requests;
        fp_response_t [n-1:0] responses;
        fp_arbiter #(.CLIENTS(n)) dut (.*);
        logic [n-1:0] finished;
        logic overlap;
        logic gap;
        int sent[n];

        // Leave one issue slot between the first word conversion
        // and FMV.X.W. Both results arrive on the same edge.
        always_ff @(posedge clk) begin
            if (!n_rst) begin
                overlap <= 0;
                gap <= 0;
            end
            else begin
                gap <= sent[0] == 0 && requests[0].valid;
                if (sent[0] == 0 && requests[0].valid) begin
                    assert (responses[0].ready);
                end
                if (responses[0].early && responses[0].complete) begin
                    overlap <= 1;
                end
            end
        end
        assign done[n] = &finished && overlap;

        // At most n-1 other operations can pass a request once
        // the arbiter has sampled it. Ignore cycles without dispatch.
        for (genvar h = 0; h < n; h++) begin : progress
            int skipped;
            always_ff @(posedge clk) begin
                if (!n_rst || !dut.waiting[h]) begin
                    skipped <= 0;
                end
                else if (dut.dispatch && !dut.grant[h]) begin
                    assert (skipped < n - 1)
                    else begin
                        $fatal(1, "%0d clients, hart %0d waited for %0d dispatches", n, h, skipped + 1);
                    end
                    skipped <= skipped + 1;
                end
            end
        end

        for (genvar h = 0; h < n; h++) begin : client
            answer_t expected;
            answer_t floating[TRANSFERS];
            answer_t integer_answer;
            logic integer_pending;
            int issued;
            int returned;
            word_t tag;
            fp_request_t request;
            assign requests[h] = request;
            assign tag = (h << 24) | sent[h];
            assign finished[h] = sent[h] == TRANSFERS && issued == returned && !integer_pending;

            always_comb begin
                request = '0;
                request.valid = n_rst && sent[h] < TRANSFERS && !integer_pending &&
                    (h == 0 ? !gap : sent[0] >= 2);
                request.data.fp_write = 1;
                expected = '0;
                expected.rd = regidx_t'(sent[h]);
                case (sent[h] % 16)
                    0: begin
                        request.data.instruction = 32'hd00080d3; // fcvt.s.w f1, x1, rne
                        request.data.integer_a = 1;
                        expected.value = 64'hffffffff3f800000;
                    end

                    1, 5, 15: begin
                        request.data.instruction = 32'he00100d3; // fmv.x.w x1, f2
                        request.data.fp_write = 0;
                        request.data.a = {32'hffffffff, tag};
                        expected.value[31:0] = tag;
                    end

                    2: begin
                        request.data.instruction = 32'h1a2080d3; // fdiv.d f1, f1, f2, rne
                        request.data.a = ONE;
                        expected.value = 64'h7ff0000000000000;
                        expected.flags[3] = 1;
                    end

                    6: begin
                        request.data.instruction = 32'hc20080d3; // fcvt.w.d x1, f1, rne
                        request.data.fp_write = 0;
                        request.data.a = 64'h3ff8000000000000; // 1.5
                        expected.value = 2;
                        expected.flags[0] = 1;
                    end

                    10: begin
                        request.data.instruction = 32'h1a2090c3; // fmadd.d f1, f1, f2, f3, rtz
                        request.data.rounding = 1;
                        request.data.a = ONE;
                        request.data.b = TWO;
                        request.data.c = ONE;
                        expected.value = THREE;
                    end

                    default: begin
                        request.data.instruction = 32'hf00080d3; // fmv.w.x f1, x1
                        request.data.integer_a = tag;
                        expected.value = {32'hffffffff, tag};
                    end
                endcase
                request.data.instruction[11:7] = expected.rd;
            end

            always_ff @(posedge clk) begin
                if (!n_rst) begin
                    sent[h] <= 0;
                    issued <= 0;
                    returned <= 0;
                    integer_pending <= 0;
                end
                else begin
                    if (request.valid && responses[h].ready) begin
                        sent[h] <= sent[h] + 1;
                        if (request.data.fp_write) begin
                            floating[issued] <= expected;
                            issued <= issued + 1;
                        end
                        else begin
                            integer_answer <= expected;
                            integer_pending <= 1;
                        end
                    end
                    if (responses[h].complete) begin
                        assert (returned < issued && floating[returned] ===
                            {responses[h].result, responses[h].flags, responses[h].destination})
                        else begin
                            $fatal(1, "%0d clients, hart %0d floating reply %0d got %h expected %h",
                                n, h, returned, responses[h], floating[returned]);
                        end
                        returned <= returned + 1;
                    end
                    if (responses[h].early) begin
                        assert (integer_pending && integer_answer.value[31:0] === responses[h].early_result &&
                            integer_answer.flags === responses[h].early_flags)
                        else begin
                            $fatal(1, "%0d clients, hart %0d integer reply got %h expected %h",
                                n, h, responses[h], integer_answer);
                        end
                        integer_pending <= 0;
                    end
                end
            end
        end
    end

    initial begin
        @(negedge clk);
        n_rst = 1;
        repeat (25) @(negedge clk);
        n_rst = 0;
        @(negedge clk);
        n_rst = 1;
        repeat (8000) begin
            @(negedge clk);
            if (&done) begin
                $display("PASS fp_arbiter");
                $finish;
            end
        end
        $fatal(1, "timeout, completed trials %b", done);
    end
endmodule
