`include "fpu_pkg.vh"

// Floating-point multiplier. Three pipeline stages with the adder's timing:
// operands enter with stage 1 and results are combinational in stage 3. Every
// cycle may start one operation.
//
// product is the exact 106-bit significand product for any operands; fp_fused
// uses it for fused operations. result is meaningful unless assist, in stage 2,
// reports a subnormal operand or a product that could fall below the
// format's normal range; fp_fused computes those.
module fp_multiplier (
    input logic clk,
    input fpu_pkg::fp_num_t a,
    input fpu_pkg::fp_num_t b,
    input logic is_double,
    input logic [6:0] trailing_zeros, // stage 2: sum of both significands' trailing zeros
    output logic assist, // stage 2
    output fpu_pkg::fp_raw_t result, // stage 3
    output logic [105:0] product, // stage 3
    output logic signed [12:0] product_e // stage 3: exponent of product[104]
);
    import fpu_pkg::*;

    logic special;
    logic signed [13:0] exponent_sum;
    logic signed [13:0] normal_margin; // negative when the product could be below the normal range
    assign special = a.zero || b.zero || a.inf || b.inf || a.nan || b.nan;
    assign exponent_sum = $signed({1'b0, a.e}) + $signed({1'b0, b.e});
    logic special_2;
    logic subnormal_2;
    logic below_2;
    always_ff @(posedge clk) begin
        special_2 <= special;
        subnormal_2 <= !a.m[52] || !b.m[52];
        below_2 <= normal_margin < 0;
    end
    assign assist = !special_2 && (subnormal_2 || below_2);
    // 1025 and 1921 are one above the sum of the bias and EMIN.
    assign normal_margin = $signed({1'b0, a.e}) + $signed({1'b0, b.e}) - (is_double ? 14'sd1025 : 14'sd1921);

    // Nine 24x17 products cover b[50:0]; b[52:51] select two shifted copies of a.
    (* use_dsp = "yes" *) logic [40:0] low [0:2]; // a[23:0]
    (* use_dsp = "yes" *) logic [40:0] middle [0:2]; // a[47:24]
    (* use_dsp = "yes" *) logic [21:0] high [0:2]; // a[52:48]
    logic [52:0] top_0;
    logic [52:0] top_1;
    always_ff @(posedge clk) begin
        for (int j = 0; j < 3; j++) begin
            low[j] <= a.m[23:0] * b.m[17*j +: 17];
            middle[j] <= a.m[47:24] * b.m[17*j +: 17];
            high[j] <= a.m[52:48] * b.m[17*j +: 17];
        end
        top_0 <= b.m[51] ? a.m : '0;
        top_1 <= b.m[52] ? a.m : '0;
    end

    // Stage 2: reduce eight rows to two without carry propagation. low and high
    // do not overlap, so they share a row.
    typedef logic [105:0] row_t;

    function automatic row_t sum_of(input row_t x, input row_t y, input row_t z);
        return x ^ y ^ z;
    endfunction

    function automatic row_t carry_of(input row_t x, input row_t y, input row_t z);
        return ((x & y) | (x & z) | (y & z)) << 1;
    endfunction

    row_t outer [0:2];
    row_t inner [0:2];
    row_t top [0:1];
    row_t first [0:3];
    row_t second [0:3];
    row_t third [0:1];
    row_t sum_3;
    row_t carry_3;
    always_comb begin
        for (int j = 0; j < 3; j++) begin
            outer[j] = 106'({high[j], 7'b0, low[j]}) << (17*j);
            inner[j] = 106'(middle[j]) << (17*j + 24);
        end
        top[0] = 106'(top_0) << 51;
        top[1] = 106'(top_1) << 52;
        first[0] = sum_of(outer[0], outer[1], outer[2]);
        first[1] = carry_of(outer[0], outer[1], outer[2]);
        first[2] = sum_of(inner[0], inner[1], inner[2]);
        first[3] = carry_of(inner[0], inner[1], inner[2]);
        second[0] = sum_of(first[0], first[1], top[0]);
        second[1] = carry_of(first[0], first[1], top[0]);
        second[2] = sum_of(first[2], first[3], top[1]);
        second[3] = carry_of(first[2], first[3], top[1]);
        third[0] = sum_of(second[0], second[1], second[2]);
        third[1] = carry_of(second[0], second[1], second[2]);
    end
    always_ff @(posedge clk) begin
        sum_3 <= sum_of(third[0], third[1], second[3]);
        carry_3 <= carry_of(third[0], third[1], second[3]);
    end

    // Stage 3: the carry out of the lower half selects the upper half's sum.
    // Each sum has its own carry chain: the second adds one through an extra low
    // place, and keep stops synthesis from deriving it from the first.
    logic [53:0] lower;
    (* keep = "true" *) logic [52:0] upper;
    (* keep = "true" *) logic [53:0] upper_and_one;
    logic [52:0] upper_next;
    logic carries; // the product is at least two: its integer bit is product[105]
    assign lower = {1'b0, sum_3[52:0]} + {1'b0, carry_3[52:0]};
    assign upper = sum_3[105:53] + carry_3[105:53];
    assign upper_and_one = {sum_3[105:53], 1'b1} + {carry_3[105:53], 1'b1};
    assign upper_next = upper_and_one[53:1];
    assign product = {lower[53] ? upper_next : upper, lower[52:0]};
    assign carries = lower[53] ? upper_next[52] : upper[52];

    // The product's sticky bits are zero exactly when the operands' trailing
    // zeros add up past them, which avoids a wide OR after the final adder.
    fp_raw_t flags_1;
    fp_raw_t flags_2;
    fp_raw_t flags_3;
    logic signed [12:0] e_next_3;
    logic double_2;
    logic sticky_high_3; // when carries is set
    logic sticky_low_3;
    logic zero_2;
    logic zero_3;
    logic zero_1;
    always_comb begin
        flags_1 = '0;
        flags_1.sign = a.sign ^ b.sign;
        flags_1.e = 13'(exponent_sum - 14'sd1023);
        flags_1.inf = a.inf || b.inf;
        flags_1.nan = a.nan || b.nan || (a.inf && b.zero) || (a.zero && b.inf);
        flags_1.nv = a.snan || b.snan || (a.inf && b.zero) || (a.zero && b.inf);
        zero_1 = a.zero || b.zero;
    end
    always_ff @(posedge clk) begin
        flags_2 <= flags_1;
        zero_2 <= zero_1;
        flags_3 <= flags_2;
        zero_3 <= zero_2;
        e_next_3 <= flags_2.e + 13'sd1;
        double_2 <= is_double;
        sticky_high_3 <= trailing_zeros < (double_2 ? 7'd52 : 7'd81);
        sticky_low_3 <= trailing_zeros < (double_2 ? 7'd51 : 7'd80);
    end

    assign product_e = flags_3.e;
    always_comb begin
        result = flags_3;
        case ({lower[53], carries})
            2'b00: begin
                result.m = {upper[51:0], lower[52]};
            end

            2'b01: begin
                result.m = upper;
            end

            2'b10: begin
                result.m = {upper_next[51:0], lower[52]};
            end

            default: begin
                result.m = upper_next;
            end
        endcase
        if (carries) begin
            result.e = e_next_3;
            result.g = lower[52];
            result.s = sticky_high_3;
        end
        else begin
            result.g = lower[51];
            result.s = sticky_low_3;
        end
        if (zero_3) begin
            // The other fields come out zero by themselves.
            result.e = EMIN_D;
        end
    end
endmodule
