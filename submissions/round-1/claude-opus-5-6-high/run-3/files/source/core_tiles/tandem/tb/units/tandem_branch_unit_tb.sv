`timescale 1ns/1ps
`include "tandem_pkg.vh"

// Transfer resolution for random conditional branches, jumps and indirect jumps
// with right and wrong predictions. A model checks the redirect, its address,
// the return-stack pointer, the branch history and the target buffer entry.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_branch_unit_tb.sv
module tandem_branch_unit_tb;
    import tandem_pkg::*;

    localparam logic [2:0] CONDITIONS [6] = '{3'd0, 3'd1, 3'd4, 3'd5, 3'd6, 3'd7};
    uop_t uop;
    logic valid;
    logic direct_match;
    logic [31:0] a;
    logic [31:0] b;
    transfer_t transfer;
    logic [31:0] indirect;
    logic unusual;
    int redirects = 0;
    localparam int TRIALS = 40000;
    tandem_branch_unit #(.JUMPS(1)) DUT (
        .uop(uop), .valid(valid), .direct_match(direct_match), .a(a), .b(b), .transfer(transfer),
        .indirect(indirect), .unusual(unusual)
    );
    assign direct_match = uop.predicted && uop.predicted_target == uop.target;

    function automatic logic outcome(input logic [2:0] condition, input logic [31:0] x, input logic [31:0] y);
        case (condition)
            3'd0: return x == y;
            3'd1: return x != y;
            3'd4: return $signed(x) < $signed(y);
            3'd5: return $signed(x) >= $signed(y);
            3'd6: return x < y;
            default: return x >= y;
        endcase
    endfunction

    initial begin
        for (int i = 0; i < TRIALS; i++) begin
            logic taken;
            cpc_t target;
            cpc_t fetched_next;
            cpc_t next;
            uop = '0;
            uop.pc = {1'b1, 16'($urandom)};
            uop.target = {1'b1, 16'($urandom)};
            uop.counter = 2'($urandom);
            uop.history = history_t'($urandom);
            uop.ras = 3'($urandom);
            uop.btb_hit = 1'($urandom);
            uop.condition = CONDITIONS[$urandom % 6];
            a = $urandom >> ($urandom % 32);
            b = $urandom % 4 == 0 ? a : $urandom >> ($urandom % 32);
            target = uop.target;
            case ($urandom % 3)
                0: begin
                    uop.branch = 1'b1;
                    uop.kind = KIND_BRANCH;
                end

                1: begin
                    uop.jump = 1'b1;
                    uop.kind = $urandom % 2 == 0 ? KIND_CALL : KIND_JUMP;
                end

                default: begin
                    uop.jump = 1'b1;
                    uop.jalr = 1'b1;
                    uop.kind = transfer_kind_t'(1 + $urandom % 3);
                    uop.target = {5'b0, 12'($urandom)};
                    a = {1'b1, 13'b0, 16'($urandom), 2'b00} - {{20{uop.target[11]}}, uop.target[11:0]};
                end
            endcase
            if (uop.jalr) begin
                target = {1'b1, 16'((a + {{20{uop.target[11]}}, uop.target[11:0]}) >> 2)};
            end
            uop.predicted = uop.btb_hit && $urandom % 3 != 0;
            uop.predicted_target = $urandom % 3 == 0 ? {1'b1, 16'($urandom)} : target;
            valid = $urandom % 8 != 0;
            #1;
            taken = uop.jump || outcome(uop.condition, a, b);
            next = taken ? target : uop.pc + 1'b1;
            fetched_next = uop.predicted ? uop.predicted_target : uop.pc + 1'b1;
            // A prediction to the following instruction still counts as wrong
            // for a branch that is not taken.
            if (transfer.redirect !== (valid && (fetched_next != next || uop.predicted != taken))) begin
                $fatal(1, "redirect %b from %h, fetched %h, next %h", transfer.redirect, uop.pc, fetched_next, next);
            end
            if (transfer.redirect) begin
                redirects++;
                if (transfer.next_pc !== next) begin
                    $fatal(1, "redirect to %h, expected %h", transfer.next_pc, next);
                end
            end
            if (uop.jalr && (unusual || indirect !== full_pc(target))) begin
                $fatal(1, "indirect target %h, expected %h", indirect, full_pc(target));
            end
            if (transfer.ras !== uop.ras + 3'(uop.kind == KIND_CALL) - 3'(uop.kind == KIND_RETURN) ||
                transfer.push !== (uop.kind == KIND_CALL)) begin
                $fatal(1, "return stack pointer %0d after kind %0d at %0d", transfer.ras, uop.kind, uop.ras);
            end
            if (transfer.next_history !== (uop.branch ? {uop.history[HISTORY_W-2:0], taken} : uop.history)) begin
                $fatal(1, "history %b after %b", transfer.next_history, uop.history);
            end
            if (transfer.update && (!valid || transfer.remove || transfer.target !== target)) begin
                $fatal(1, "target buffer update for %h", uop.pc);
            end
        end
        $display("PASS tandem_branch_unit_tb: %0d transfers, %0d redirects", TRIALS, redirects);
        $finish;
    end
endmodule
