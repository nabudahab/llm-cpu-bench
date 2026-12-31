`include "forge_fp_pkg.vh"

// Three rising clk edges from a double-width product to a finite RNE sum
// with its NX flag. single_precision selects a boxed binary32 result.
// Otherwise return binary64. normalized qualifies the product,
// whose bit 104 has weight one. The addend fraction_c has 52 fractional
// bits. exponent belongs to the larger scale and distance is the absolute
// exponent difference, saturated at 110. A high usable_next after edge
// two selects this result. For a product_next hit, use_product
// selects a rounded product on the first edge instead. The caller
// tracks validity and gives the oldest operation the result port.
module forge_double (
    input logic clk,
    input logic [105:0] product,
    input logic normalized,
    input logic single_precision,
    input logic [52:0] fraction_c,
    input logic sign_product,
    input logic sign_c,
    input logic larger_c,
    input forge_fp_pkg::exponent_t exponent,
    input logic [6:0] distance,
    output logic product_next,
    input logic use_product,
    output logic usable_next,
    output logic [63:0] result,
    output logic inexact
);
    import forge_fp_pkg::*;

    // A multiply has no addend. If a nonzero C trails by
    // 106 exponent steps, its magnitude is below half the product's
    // least bit at position -104. It can only move an exact tie off
    // the midpoint. Its sign determines the direction in that case.
    logic [51:0] fraction;
    logic [22:0] fraction_s;
    logic guard;
    logic residue;
    logic increment;
    logic tie_up;
    logic low_bit;
    logic [10:0] product_biased;
    logic [7:0] single_biased;
    logic [63:0] packed_product;
    logic [63:0] rounded_product;
    assign product_next = normalized && |product[105:104] && !larger_c &&
        (fraction_c == 0 || distance >= 106) && (single_precision ?
        (exponent >= -126 && exponent <= 126) : (exponent >= -1022 && exponent <= 1022));
    assign fraction = product[105] ? product[104:53] : product[103:52];
    assign fraction_s = fraction[51:29];
    assign low_bit = single_precision ? fraction_s[0] : fraction[0];
    assign guard = single_precision ? fraction[28] : (product[105] ? product[52] : product[51]);
    assign residue = |product[50:0] || (product[105] && product[51]) ||
        (single_precision && (|product[79:51] || (product[105] && product[80])));
    assign tie_up = fraction_c == 0 ? low_bit : sign_product == sign_c;
    assign increment = guard && (residue || tie_up);
    assign product_biased = 11'(exponent) + (product[105] ? 11'd1024 : 11'd1023);
    assign single_biased = 8'(exponent) + (product[105] ? 8'd128 : 8'd127);
    assign packed_product = single_precision ? {32'hffffffff, sign_product, single_biased, fraction_s} :
        {sign_product, product_biased, fraction};
    assign rounded_product = packed_product + 64'(increment);

    // Put weight one at bit 62 and jam discarded product bits into
    // the low bit. C has ten trailing zeros before alignment, so
    // it stays even for shifts of up to nine places.
    logic [63:0] p;
    logic [63:0] c;
    logic [63:0] smaller;
    logic [63:0] shifted;
    logic [63:0] mask;
    logic [5:0] amount;
    logic exact_c;
    assign p = {product[105:43], |product[42:0]};
    assign c = {1'b0, fraction_c, 10'b0};
    assign exact_c = larger_c || distance <= 9 || fraction_c == 0;
    assign smaller = larger_c ? p : c;
    assign amount = distance[6] ? 6'd63 : distance[5:0];
    assign shifted = smaller >> amount;
    assign mask = ~(64'hffffffffffffffff << amount);

    logic [63:0] main_term;
    logic [63:0] tail;
    logic subtract;
    logic main_sign;
    logic eligible;
    logic overlap;
    logic narrow_terms;
    logic [10:0] top_biased;

    always_ff @(posedge clk) begin
        main_term <= larger_c ? c : p;
        tail <= {shifted[63:1], shifted[0] || |(smaller & mask)};
        subtract <= sign_product ^ sign_c;
        main_sign <= larger_c ? sign_c : sign_product;
        // The leading bit can move five places down or two up. Allow
        // one more increment for rounding within the normal range.
        eligible <= normalized && (exact_c || |product[105:104]) &&
            (single_precision ? (exponent >= -121 && exponent <= 124) :
            (exponent >= -1017 && exponent <= 1020));
        overlap <= !exact_c;
        narrow_terms <= single_precision;
        // Include two high positions above one in each format's bias.
        top_biased <= 11'(exponent) + (single_precision ? 11'd129 : 11'd1025);
    end

    logic [64:0] difference;
    logic [64:0] magnitude;
    logic negative;
    logic can_round;
    logic two_tails;
    logic narrow_sum;
    logic [10:0] top;
    assign difference = {1'b0, main_term} - {1'b0, tail};

    always_ff @(posedge clk) begin
        top <= top_biased;
        can_round <= eligible;
        two_tails <= overlap;
        narrow_sum <= narrow_terms;
        if (subtract) begin
            magnitude <= difference[64] ? {1'b0, tail} - {1'b0, main_term} : difference;
            negative <= difference != 0 && (main_sign ^ difference[64]);
        end
        else begin
            magnitude <= {1'b0, main_term} + {1'b0, tail};
            negative <= main_sign;
        end
    end

    logic [2:0] count;
    logic [64:0] aligned;
    logic [10:0] biased;
    logic round_up;
    logic zero;
    logic [63:0] truncated;
    logic [63:0] incremented;
    logic [63:0] sum;
    always_comb begin
        count = 0;
        for (int i = 0; i < 8; i++) begin
            if (magnitude[57+i]) begin
                count = 3'(7-i);
            end
        end
    end

    assign zero = magnitude == 0;
    // An odd low bit on just one operand preserves exact sticky
    // information. When both operands have tails, jamming changes the
    // magnitude by less than two low units. This only happens when C
    // trails by ten or more places. A nonzero normal product then
    // leaves bit 61 or higher leading, so all exact values and rounding
    // midpoints are multiples of 256. Require a margin of four units
    // from these boundaries or let the full pipeline resolve the tails.
    logic clear_margin;
    assign clear_margin = |magnitude[7:2] && !(&magnitude[7:2]);
    assign usable_next = can_round && (zero || |magnitude[64:57]) &&
        (!two_tails || clear_margin);
    assign aligned = magnitude << count;
    assign biased = top - 11'(count);
    // Bit 64 is implicit. Increment through the fraction/exponent
    // boundary if the guard rounds up, breaking ties toward an even LSB.
    assign round_up = narrow_sum ? aligned[40] && (aligned[41] || |aligned[39:0]) :
        aligned[11] && (aligned[12] || |aligned[10:0]);
    assign truncated = narrow_sum ? {32'hffffffff, negative, biased[7:0], aligned[63:41]} :
        {negative, biased, aligned[63:12]};
    assign incremented = truncated + 1'b1;
    assign sum = round_up ? incremented : truncated;
    always_ff @(posedge clk) begin
        if (use_product) begin
            result <= rounded_product;
            inexact <= guard || residue || fraction_c != 0;
        end
        else begin
            result <= zero ? (narrow_sum ? {32'hffffffff, negative, 31'b0} : {negative, 63'b0}) : sum;
            inexact <= narrow_sum ? |aligned[40:0] : |aligned[11:0];
        end
    end
endmodule
