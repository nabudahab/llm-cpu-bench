`ifndef NOVA_CLMUL_SV
`define NOVA_CLMUL_SV
`include "nova_pkg.vh"

// 2-cycle pipelined carry-less multiplier for Zbc (CLMUL, CLMULH, CLMULR).
// Stage 0 reduces two 16-bit halves of op_b into two 64-bit XOR partial products;
// Stage 1 XORs them and extracts bits [31:0] (CLMUL), [63:32] (CLMULH), or [62:31] (CLMULR).
module nova_clmul (
    input  logic                    clk,
    input  logic                    n_rst,
    input  logic                    valid_in,
    input  nova_pkg::nova_clmul_op_t op_in,
    input  logic [31:0]             op_a,
    input  logic [31:0]             op_b,
    output logic                    valid_out,
    output logic [31:0]             result
);
    import nova_pkg::*;

    logic [63:0] partial_lo;
    logic [63:0] partial_hi;

    always_comb begin
        partial_lo = 64'd0;
        partial_hi = 64'd0;
        for (int i = 0; i < 16; i++) begin
            if (op_b[i]) begin
                partial_lo ^= ({32'd0, op_a} << i);
            end
            if (op_b[16 + i]) begin
                partial_hi ^= ({32'd0, op_a} << (16 + i));
            end
        end
    end

    logic                    s1_valid;
    nova_clmul_op_t          s1_op;
    logic [63:0]             s1_lo;
    logic [63:0]             s1_hi;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid <= 1'b0;
            s1_op    <= NCLMUL_LOW;
            s1_lo    <= 64'd0;
            s1_hi    <= 64'd0;
        end
        else begin
            s1_valid <= valid_in;
            if (valid_in) begin
                s1_op <= op_in;
                s1_lo <= partial_lo;
                s1_hi <= partial_hi;
            end
        end
    end

    logic [63:0] full_prod;
    assign full_prod = s1_lo ^ s1_hi;
    assign valid_out = s1_valid;

    always_comb begin
        case (s1_op)
            NCLMUL_LOW: begin
                result = full_prod[31:0];
            end

            NCLMUL_REV: begin
                result = full_prod[62:31];
            end

            NCLMUL_HIGH: begin
                result = full_prod[63:32];
            end

            default: begin
                result = 32'd0;
            end
        endcase
    end
endmodule
`endif
