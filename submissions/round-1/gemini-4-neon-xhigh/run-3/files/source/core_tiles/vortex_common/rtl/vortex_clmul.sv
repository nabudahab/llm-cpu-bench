`include "vortex_pkg.vh"

// Carry-less multiplier for RV32 Zbc (CLMUL, CLMULR, CLMULH).
// 2-stage pipelined (1-cycle initiation interval) so the 32x32 GF(2) XOR tree
// easily meets 200+ MHz on Artix-7: stage 0 computes four 8-row partial XOR sums;
// stage 1 combines them and selects the 32-bit output slice.
module vortex_clmul (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 in_valid,
    input  vortex_pkg::clmul_op_t op,
    input  logic [31:0]          a,
    input  logic [31:0]          b,
    output logic                 out_valid,
    output logic [31:0]          result
);
    import vortex_pkg::*;

    // Split 32 partial products into 4 groups of 8 (each 8-input XOR fits in 2 LUT6 levels).
    logic [63:0] grp_c [4];
    logic [63:0] grp_r [4];
    clmul_op_t   op_r;
    logic        v_r;

    always_comb begin
        for (int g = 0; g < 4; g++) begin
            grp_c[g] = 64'd0;
            for (int k = 0; k < 8; k++) begin
                int idx;
                idx = g * 8 + k;
                if (b[idx]) begin
                    grp_c[g] ^= ({32'd0, a} << idx);
                end
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            v_r  <= 1'b0;
            op_r <= CLMUL_LO;
            for (int g = 0; g < 4; g++) begin
                grp_r[g] <= 64'd0;
            end
        end
        else begin
            v_r <= in_valid;
            if (in_valid) begin
                op_r <= op;
                for (int g = 0; g < 4; g++) begin
                    grp_r[g] <= grp_c[g];
                end
            end
        end
    end

    logic [63:0] full_prod;
    assign full_prod = grp_r[0] ^ grp_r[1] ^ grp_r[2] ^ grp_r[3];
    assign out_valid = v_r;

    always_comb begin
        case (op_r)
            CLMUL_LO: begin result = full_prod[31:0];  end
            CLMUL_R:  begin result = full_prod[62:31]; end
            CLMUL_HI: begin result = full_prod[63:32]; end
            default:  begin result = full_prod[31:0];  end
        endcase
    end
endmodule
