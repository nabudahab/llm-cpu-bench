// Pipelined 32x32 multiplier. Operands are sampled at the first clk edge; the
// selected half of the product leaves registered after the second. result is
// zero in every cycle that does not follow an operation with valid high.
// operation is funct3[1:0]: 0 low half, 1 signed, 2 signed by unsigned and
// 3 unsigned high half.
module tandem_multiplier (
    input logic clk,
    input logic valid,
    input logic [1:0] operation,
    input logic [31:0] a,
    input logic [31:0] b,
    output logic [31:0] result
);
    logic signed [32:0] wide_a;
    logic signed [32:0] wide_b;
    assign wide_a = {(operation == 2'd1 || operation == 2'd2) && a[31], a};
    assign wide_b = {operation == 2'd1 && b[31], b};

    // a = high_a * 2^17 + low_a, b likewise.
    logic signed [15:0] high_a;
    logic signed [15:0] high_b;
    logic signed [17:0] low_a;
    logic signed [17:0] low_b;
    assign high_a = wide_a[32:17];
    assign high_b = wide_b[32:17];
    assign low_a = {1'b0, wide_a[16:0]};
    assign low_b = {1'b0, wide_b[16:0]};

    (* use_dsp = "yes" *) logic signed [33:0] low_low;
    (* use_dsp = "yes" *) logic signed [33:0] high_low;
    (* use_dsp = "yes" *) logic signed [33:0] low_high;
    (* use_dsp = "yes" *) logic signed [31:0] high_high;
    logic low_half;
    logic valid_q;
    always_ff @(posedge clk) begin
        low_low <= 34'(low_a * low_b);
        high_low <= 34'(high_a * low_b);
        low_high <= 34'(low_a * high_b);
        high_high <= high_a * high_b;
        low_half <= operation == 2'd0;
        valid_q <= valid;
    end

    logic [63:0] corners; // low_low and high_high do not overlap
    logic [63:0] product;
    assign corners = {high_high[29:0], low_low[33:0]};
    assign product = corners + (64'(high_low) << 17) + (64'(low_high) << 17);
    always_ff @(posedge clk) begin
        if (valid_q) begin
            result <= low_half ? product[31:0] : product[63:32];
        end
        else begin
            result <= '0;
        end
    end
endmodule
