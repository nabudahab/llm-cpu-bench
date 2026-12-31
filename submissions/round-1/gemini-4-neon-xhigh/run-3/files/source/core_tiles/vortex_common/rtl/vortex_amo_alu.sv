`include "vortex_pkg.vh"

// Combinational RV32A AMO ALU: combines old memory word with rs2 value.
module vortex_amo_alu (
    input  vortex_pkg::amo_op_t op,
    input  logic [31:0]         old_val,
    input  logic [31:0]         rs2_val,
    output logic [31:0]         new_val
);
    import vortex_pkg::*;

    always_comb begin
        case (op)
            AMO_SWAP: begin new_val = rs2_val; end
            AMO_ADD:  begin new_val = old_val + rs2_val; end
            AMO_XOR:  begin new_val = old_val ^ rs2_val; end
            AMO_AND:  begin new_val = old_val & rs2_val; end
            AMO_OR:   begin new_val = old_val | rs2_val; end
            AMO_MIN:  begin new_val = ($signed(old_val) < $signed(rs2_val)) ? old_val : rs2_val; end
            AMO_MAX:  begin new_val = ($signed(old_val) > $signed(rs2_val)) ? old_val : rs2_val; end
            AMO_MINU: begin new_val = (old_val < rs2_val) ? old_val : rs2_val; end
            AMO_MAXU: begin new_val = (old_val > rs2_val) ? old_val : rs2_val; end
            default:  begin new_val = rs2_val; end
        endcase
    end
endmodule
