`include "tandem_pkg.vh"

// Multiplication and bit counting for lane B. next_op arrives in R, the operands
// a and b in E1, and result is combinational in E2. One operation can start
// every cycle.
module slow_alu (
    input logic clk,
    input tandem_pkg::slow_op_t next_op,
    input logic [31:0] a,
    input logic [31:0] b,
    output logic [31:0] result
);
    import tandem_pkg::*;

    // Kept, so that the multiplier blocks do not take copies of the operand
    // registers, whose inputs would then have to reach the blocks.
    (* keep = "true" *) logic signed [32:0] a_wide;
    (* keep = "true" *) logic signed [32:0] b_wide;
    logic signed_a;
    logic signed_b;
    slow_op_t op;
    slow_op_t op_2;
    always_ff @(posedge clk) begin
        op <= next_op;
        op_2 <= op;
        signed_a <= next_op == MULDIV_MULH || next_op == MULDIV_MULHSU;
        signed_b <= next_op == MULDIV_MULH;
    end
    assign a_wide = {a[31] && signed_a, a};
    assign b_wide = {b[31] && signed_b, b};

    // Split a at 17 bits and b at 24 bits to fit 25x18 multipliers.
    (* use_dsp = "yes" *) logic [40:0] low_low;
    (* use_dsp = "yes" *) logic signed [40:0] high_low; // a high, b low
    (* use_dsp = "yes" *) logic signed [26:0] low_high; // a low, b high
    (* use_dsp = "yes" *) logic signed [24:0] high_high;
    always_ff @(posedge clk) begin
        low_low <= a_wide[16:0] * b_wide[23:0];
        high_low <= 41'($signed(a_wide[32:17]) * $signed({1'b0, b_wide[23:0]}));
        low_high <= 27'($signed({1'b0, a_wide[16:0]}) * $signed(b_wide[32:24]));
        high_high <= 25'($signed(a_wide[32:17]) * $signed(b_wide[32:24]));
    end

    logic [65:0] product;
    assign product = {high_high, low_low} + 66'($signed({high_low, 17'b0})) + 66'($signed({low_high, 24'b0}));

    // Bit counts: CTZ reverses the operand of CLZ.
    logic [31:0] reversed;
    logic [31:0] count_in;
    logic [4:0] zeros;
    logic [5:0] ones;
    logic [31:0] count;
    for (genvar i = 0; i < 32; i++) begin : reverse
        assign reversed[i] = a[31-i];
    end
    leading_zeros #(.WIDTH(32)) count_zeros (.value(count_in), .count(zeros));
    always_comb begin
        count_in = op == MULDIV_CTZ ? reversed : a;
        ones = '0;
        for (int i = 0; i < 32; i++) begin
            ones += 6'(a[i]);
        end
    end
    always_ff @(posedge clk) begin
        if (op == MULDIV_CPOP) begin
            count <= {26'b0, ones};
        end
        else begin
            count <= a == '0 ? 32'd32 : {27'b0, zeros};
        end
    end

    always_comb begin
        case (op_2)
            MULDIV_MUL: begin
                result = product[31:0];
            end

            MULDIV_MULH, MULDIV_MULHSU, MULDIV_MULHU: begin
                result = product[63:32];
            end

            default: begin
                result = count;
            end
        endcase
    end
endmodule
