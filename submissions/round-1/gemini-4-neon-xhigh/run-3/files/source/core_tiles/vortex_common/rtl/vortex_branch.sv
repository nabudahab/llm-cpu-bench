`include "vortex_pkg.vh"

// Branch comparison and target calculation unit.
module vortex_branch (
    input  vortex_pkg::br_op_t op,
    input  logic [31:0]        pc,
    input  logic [31:0]        rs1_val,
    input  logic [31:0]        rs2_val,
    input  logic [31:0]        imm,
    output logic               taken,
    output logic [31:0]        target
);
    import vortex_pkg::*;

    logic eq;
    logic lt_s;
    logic lt_u;

    assign eq   = (rs1_val == rs2_val);
    assign lt_s = ($signed(rs1_val) < $signed(rs2_val));
    assign lt_u = (rs1_val < rs2_val);

    always_comb begin
        taken = 1'b0;
        case (op)
            BR_BEQ:  begin taken = eq;    end
            BR_BNE:  begin taken = !eq;   end
            BR_BLT:  begin taken = lt_s;  end
            BR_BGE:  begin taken = !lt_s; end
            BR_BLTU: begin taken = lt_u;  end
            BR_BGEU: begin taken = !lt_u; end
            BR_JAL:  begin taken = 1'b1;  end
            BR_JALR: begin taken = 1'b1;  end
            default: begin taken = 1'b0;  end
        endcase
    end

    logic [31:0] jalr_sum;
    assign jalr_sum = rs1_val + imm;
    assign target   = (op == BR_JALR) ? {jalr_sum[31:1], 1'b0} : (pc + imm);
endmodule
