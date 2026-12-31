`include "tandem_pkg.vh"

// Combinational resolution of a control transfer: compares it with its
// prediction and forms the redirect and the branch target buffer update.
// JUMPS adds indirect jumps, whose offset is in uop.target[11:0].
module tandem_branch_unit import tandem_pkg::*; #(
    parameter bit JUMPS = 1
) (
    input uop_t uop,
    input logic valid,
    input logic direct_match,         // fetch followed uop.target
    input logic [31:0] a,
    input logic [31:0] b,
    output transfer_t transfer,
    output logic [31:0] indirect,     // jalr target
    output logic unusual              // indirect names no instruction in ROM or RAM
);
    logic taken;
    logic indirect_match;
    logic correct;
    cpc_t indirect_pc;
    assign indirect = JUMPS ? a + {{20{uop.target[11]}}, uop.target[11:0]} : '0;
    assign indirect_pc = {indirect[31], indirect[PC_W:2]};
    assign unusual = JUMPS && uop.jalr && (indirect[30:PC_W+1] != '0 || indirect[1]);
    assign indirect_match = uop.predicted && uop.predicted_target == indirect_pc;

    always_comb begin
        logic outcome;
        case (uop.condition[2:1])
            2'b00: begin
                outcome = a == b;
            end

            2'b10: begin
                outcome = $signed(a) < $signed(b);
            end

            default: begin
                outcome = a < b;
            end
        endcase
        taken = uop.jump || (outcome ^ uop.condition[0]);
        if (JUMPS && uop.jalr) begin
            correct = indirect_match && !unusual;
        end
        else begin
            correct = taken ? direct_match : !uop.predicted;
        end
    end

    always_comb begin
        transfer.redirect = valid && !correct;
        transfer.push = uop.kind == KIND_CALL;
        transfer.pc = uop.pc;
        transfer.kind = uop.kind;
        transfer.remove = 1'b0;
        transfer.history = uop.history;
        transfer.next_history = uop.kind == KIND_BRANCH ? {uop.history[HISTORY_W-2:0], taken} : uop.history;
        transfer.target = JUMPS && uop.jalr ? indirect_pc : uop.target;
        transfer.next_pc = taken ? transfer.target : uop.pc + 1'b1;
        case (uop.kind)
            KIND_CALL: begin
                transfer.ras = uop.ras + 3'd1;
            end

            KIND_RETURN: begin
                transfer.ras = uop.ras - 3'd1;
            end

            default: begin
                transfer.ras = uop.ras;
            end
        endcase
        if (!uop.btb_hit) begin
            transfer.counter = 2'd2;
            transfer.update = valid && taken && !unusual;
        end
        else if (taken) begin
            transfer.counter = uop.counter == 2'd3 ? 2'd3 : uop.counter + 2'd1;
            transfer.update = valid && !unusual;
        end
        else begin
            transfer.counter = uop.counter - 2'd1;
            transfer.update = valid && uop.counter != 2'd0;
        end
    end
endmodule
