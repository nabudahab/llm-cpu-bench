`include "fpu_pkg.vh"

// Combinational controls of one legal OP-FP or fused multiply-add instruction.
module fp_decoder (
    input logic [31:0] instruction,
    input logic assist, // run the operation in the fused unit
    output fpu_pkg::fp_op_t op,
    output logic is_double, // as fp_unit expects it
    output logic source_double, // format of the floating-point operands
    output logic is_unsigned,
    output logic negate_product,
    output logic negate_addend,
    output logic needs_encoding, // reads operands in their register encoding
    output logic is_long // executes in a long unit
);
    import fpu_pkg::*;

    logic [4:0] funct5;
    logic is_fused;
    assign funct5 = instruction[31:27];
    assign is_fused = !instruction[4];
    always_comb begin
        op = FP_ADD;
        if (is_fused) begin
            op = FP_MADD;
        end
        else begin
            case (funct5)
                5'b00000: begin
                    op = FP_ADD;
                end

                5'b00001: begin
                    op = FP_SUB;
                end

                5'b00010: begin
                    op = FP_MUL;
                end

                5'b00011: begin
                    op = FP_DIV;
                end

                5'b01011: begin
                    op = FP_SQRT;
                end

                5'b00100: begin
                    op = FP_SGNJ;
                end

                5'b00101: begin
                    op = FP_MINMAX;
                end

                5'b01000: begin
                    op = FP_CVT_FP;
                end

                5'b10100: begin
                    op = FP_CMP;
                end

                5'b11000: begin
                    op = FP_TO_INT;
                end

                5'b11010: begin
                    op = FP_CVT_INT;
                end

                5'b11100: begin
                    op = FP_CLASS;
                end

                default: begin
                    op = FP_MV_X;
                end
            endcase
        end
        is_double = instruction[25];
        source_double = op == FP_CVT_FP ? !instruction[25] : instruction[25];
        is_unsigned = instruction[20];
        negate_product = is_fused && instruction[3];
        negate_addend = is_fused && instruction[2];
        needs_encoding = op inside {FP_SGNJ, FP_MINMAX, FP_CLASS};
        is_long = op inside {FP_MADD, FP_DIV, FP_SQRT} || assist;
    end
endmodule
