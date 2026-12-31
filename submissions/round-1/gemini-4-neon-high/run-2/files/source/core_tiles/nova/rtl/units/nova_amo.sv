`ifndef NOVA_AMO_SV
`define NOVA_AMO_SV
`include "nova_pkg.vh"

// Combinational AMO ALU for RV32A (AMOSWAP/ADD/XOR/AND/OR/MIN/MAX/MINU/MAXU).
module nova_amo (
    input  nova_pkg::nova_amo_op_t amo_op,
    input  logic [31:0]            mem_val,
    input  logic [31:0]            rs2_val,
    output logic [31:0]            write_val
);
    import nova_pkg::*;

    always_comb begin
        case (amo_op)
            NAMO_SWAP: begin
                write_val = rs2_val;
            end

            NAMO_ADD: begin
                write_val = mem_val + rs2_val;
            end

            NAMO_XOR: begin
                write_val = mem_val ^ rs2_val;
            end

            NAMO_AND: begin
                write_val = mem_val & rs2_val;
            end

            NAMO_OR: begin
                write_val = mem_val | rs2_val;
            end

            NAMO_MIN: begin
                write_val = ($signed(mem_val) < $signed(rs2_val)) ? mem_val : rs2_val;
            end

            NAMO_MAX: begin
                write_val = ($signed(mem_val) > $signed(rs2_val)) ? mem_val : rs2_val;
            end

            NAMO_MINU: begin
                write_val = (mem_val < rs2_val) ? mem_val : rs2_val;
            end

            NAMO_MAXU: begin
                write_val = (mem_val > rs2_val) ? mem_val : rs2_val;
            end

            default: begin
                write_val = rs2_val;
            end
        endcase
    end
endmodule
`endif
