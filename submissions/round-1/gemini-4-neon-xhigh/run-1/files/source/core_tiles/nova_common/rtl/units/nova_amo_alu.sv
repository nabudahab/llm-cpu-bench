`include "nova_pkg.vh"

// Combinational AMO read-modify-write ALU for RV32A.
module nova_amo_alu (
    input  nova_pkg::lsu_op_t op,
    input  logic [31:0]       old_val,
    input  logic [31:0]       src_val,
    output logic [31:0]       new_val
);
    import nova_pkg::*;

    always_comb begin
        case (op)
            LSU_AMOSWAP: begin
                new_val = src_val;
            end

            LSU_AMOADD: begin
                new_val = old_val + src_val;
            end

            LSU_AMOXOR: begin
                new_val = old_val ^ src_val;
            end

            LSU_AMOAND: begin
                new_val = old_val & src_val;
            end

            LSU_AMOOR: begin
                new_val = old_val | src_val;
            end

            LSU_AMOMIN: begin
                new_val = ($signed(old_val) < $signed(src_val)) ? old_val : src_val;
            end

            LSU_AMOMAX: begin
                new_val = ($signed(old_val) > $signed(src_val)) ? old_val : src_val;
            end

            LSU_AMOMINU: begin
                new_val = (old_val < src_val) ? old_val : src_val;
            end

            LSU_AMOMAXU: begin
                new_val = (old_val > src_val) ? old_val : src_val;
            end

            default: begin
                new_val = src_val;
            end
        endcase
    end
endmodule
