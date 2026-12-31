// Three-stage unit for mul, mulh, mulhsu, mulhu, clz, ctz and cpop. Operands enter
// in stage 1; result is combinational from stage 3 registers, two edges later.
module multiplier (
    input logic clk,
    input logic is_count,       // clz, ctz or cpop on a
    input logic [1:0] count_op, // 0 clz, 1 ctz, 2 cpop
    input logic [1:0] funct3,   // mul, mulh, mulhsu, mulhu
    input logic [31:0] a,
    input logic [31:0] b,
    output logic [31:0] result
);
    // a splits at bit 17 and b at bit 24, so that each partial product fits one DSP.
    logic signed [17:0] a_low;
    logic signed [15:0] a_high;
    logic signed [24:0] b_low;
    logic signed [8:0] b_high;
    (* use_dsp = "yes" *) logic signed [42:0] low_low;
    (* use_dsp = "yes" *) logic signed [40:0] high_low;
    (* use_dsp = "yes" *) logic signed [26:0] low_high;
    logic signed [24:0] high_high;
    logic s2_high;
    logic s2_count;
    logic s2_population;
    logic [31:0] s2_bits;
    assign a_low = {1'b0, a[16:0]};
    assign a_high = {a[31] && funct3 != 2'd3, a[31:17]};
    assign b_low = {1'b0, b[23:0]};
    assign b_high = {b[31] && !funct3[1], b[31:24]};
    always_ff @(posedge clk) begin
        low_low <= a_low * b_low;
        high_low <= a_high * b_low;
        low_high <= a_low * b_high;
        high_high <= a_high * b_high;
        s2_high <= funct3 != 2'd0;
        s2_count <= is_count;
        s2_population <= count_op[1];
        for (int i = 0; i < 32; i++) begin
            s2_bits[i] <= count_op[0] ? a[31-i] : a[i];
        end
    end

    logic [63:0] product;
    logic [5:0] zeros;
    logic [5:0] population;
    leading_zeros #(.WIDTH(32)) count_zeros (.value(s2_bits), .count(zeros));
    always_comb begin
        population = '0;
        for (int i = 0; i < 32; i++) begin
            population += 6'(s2_bits[i]);
        end
    end
    // The outer products do not overlap: low_low is below 2^41.
    assign product = {23'(high_high), low_low[40:0]} + (64'(high_low) << 17) + (64'(low_high) << 24);

    logic [31:0] s3_low;
    logic [31:0] s3_high;
    logic s3_select_high;
    always_ff @(posedge clk) begin
        s3_low <= s2_count ? 32'(s2_population ? population : zeros) : product[31:0];
        s3_high <= product[63:32];
        s3_select_high <= s2_high && !s2_count;
    end
    assign result = s3_select_high ? s3_high : s3_low;
endmodule
