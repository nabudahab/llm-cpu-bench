`include "velocity_float_pkg.vh"

// Single-precision fused pipeline for normalized x*y+z, including zero
// operands and the sign changes for subtraction. op carries the product
// sign. For an ordinary addition present y = 1. For a multiply present
// z = signed zero. FUSE_EARLY combines the partial products with the
// aligned addend in one stage and reduces latency from five to four cycles.
// Send special operands through the general path. Accept on valid clk edges.
// With FUSE_EARLY, expedite selects a three-cycle add (addition high),
// multiply or fused operation with like-signed terms. Reserve the slot,
// announce rd at launch and ensure any nonzero result is at least normal.
// For other launches, announce rd three cycles before the result.
// Asynchronous low n_rst invalidates all pending operations.
module velocity_single #(
    parameter bit FUSE_EARLY = 1'b0
) (
    input logic clk,
    input logic n_rst,
    input logic valid,
    input logic addition,
    input logic fused,
    input logic expedite,
    input velocity_float_pkg::control_t op,
    input velocity_float_pkg::binary32_t x,
    input velocity_float_pkg::binary32_t y,
    input velocity_float_pkg::binary32_t z,
    output logic release_fp,
    output logic [4:0] release_rd,
    output logic complete,
    output logic [4:0] destination,
    output logic [63:0] result,
    output logic [4:0] flags
);
    import velocity_float_pkg::*;
    typedef logic [76:0] magnitude_t;
    typedef struct packed {
        control_t op;
        logic subtract;
        exponent_t top;
    } term_t;
    term_t path[4];
    typedef struct packed {
        control_t op;
        logic sign;
        logic above_limit;
        logic at_limit;
        logic [7:0] exponent;
    } format_t;
    format_t form;
    logic [4:0] occupied;
    logic [40:0] low;
    logic [30:0] high;
    logic [47:0] product;
    logic [47:0] multiplied;
    exponent_t product_top;
    exponent_t distance;
    exponent_t addend_exp;
    logic use_addend;
    logic zero_product;
    logic jam_product;
    logic tiny_product;
    logic nonzero_product;
    logic product_sticky;
    logic [23:0] addend;
    logic [6:0] shift;
    magnitude_t aligned;
    magnitude_t staged;
    magnitude_t shifted_addend;
    magnitude_t base;
    magnitude_t upper_product;
    logic [77:0] total;
    magnitude_t reverse;
    magnitude_t absolute;
    logic [101:0] floor_bit;
    logic [103:0] padded;
    logic [6:0] count;
    logic [6:0] leading;
    logic zero_result;
    logic sign;
    logic [12:0] nonempty;
    logic [12:0] chosen;
    logic [135:0] extended;
    logic [33:0] groups[13];
    logic [33:0] coarse;
    logic [33:0] selected;
    exponent_t biased;
    exponent_t maximum_left;
    logic [33:0] shifted;
    logic [26:0] fraction;
    logic carry_in;
    logic tiny;
    logic inexact;
    logic overflow;
    logic saturate;
    logic [30:0] rounded;

    // Operations with bounded normalization can finish one cycle
    // earlier. The multiplier shares its partial products with FMA.
    // For a sum, order by absolute value before the alignment shift,
    // so subtraction always produces a nonnegative magnitude.
    typedef struct packed {
        logic add;
        logic fused;
        logic subtract;
        logic negative;
        logic [8:0] exponent;
    } short_t;
    short_t first;
    short_t second;
    logic [1:0] fast_valid;
    logic swap;
    logic [8:0] gap;
    logic [4:0] alignment;
    logic [26:0] larger;
    logic [26:0] smaller;
    logic [26:0] small_shifted;
    logic [26:0] clipped;
    logic [26:0] right;
    logic [27:0] sum;
    logic [23:0] cancel_bits;
    logic [4:0] cancel_leading;
    logic [23:0] exact;
    logic [8:0] fast_exponent;
    logic [25:0] mantissa;
    logic fast_zero;
    logic fast_sign;
    logic fast_carry;
    logic fast_overflow;
    logic fast_saturate;
    logic [31:0] fast_word;
    logic [4:0] align_top;
    logic [4:0] shift_top;
    logic [8:0] fused_exponent;
    logic [78:0] fused_scaled;
    logic [51:0] tail_mask;
    logic sticky;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fast_valid <= 0;
        end
        else begin
            fast_valid <= {fast_valid[0], expedite};
        end
    end
    assign swap = x[30:0] < z[30:0];
    assign gap = swap ? {1'b0, z.exponent} - {1'b0, x.exponent} :
        {1'b0, x.exponent} - {1'b0, z.exponent};

    always_ff @(posedge clk) begin
        first.add <= addition;
        first.fused <= fused;
        first.subtract <= addition && op.sign != z.sign;
        first.negative <= addition && swap ? z.sign : op.sign;
        if (addition) begin
            first.exponent <= {1'b0, swap ? z.exponent : x.exponent};
        end
        else begin
            first.exponent <= {1'b0, x.exponent} + {1'b0, y.exponent} - 9'd127;
        end
        larger <= swap ? {z.exponent != 0, z.fraction, 3'b0} : {x.exponent != 0, x.fraction, 3'b0};
        smaller <= swap ? {x.exponent != 0, x.fraction, 3'b0} : {z.exponent != 0, z.fraction, 3'b0};
        alignment <= (|gap[8:5]) ? 5'd31 : gap[4:0];
    end
    assign small_shifted = smaller >> alignment;
    assign clipped = smaller & ~(27'h7ff_ffff << alignment);
    assign right = {small_shifted[26:1], small_shifted[0] || (|clipped)};
    always_ff @(posedge clk) begin
        second <= first;
        sum <= {1'b0, larger} + ({1'b0, right} ^ {28{first.subtract}}) + 28'(first.subtract);
    end

    // Cancellation by two or more bits requires an exponent gap of
    // zero or one. In either case sum[1:0] is zero and normalization
    // loses no bits. All other adds need at most a one-bit shift.
    assign cancel_bits = sum[24:1];
    always_comb begin
        if (|cancel_bits[23:16]) begin
            cancel_leading = {2'd0, leading8(cancel_bits[23:16])};
        end
        else if (|cancel_bits[15:8]) begin
            cancel_leading = {2'd1, leading8(cancel_bits[15:8])};
        end
        else begin
            cancel_leading = {2'd2, leading8(cancel_bits[7:0])};
        end
    end
    assign exact = cancel_bits << cancel_leading;
    // The product unit is at bit 49, the unshifted addend at 76.
    // Align the larger exponent to bit 76. With like signs the sum
    // has its leading bit there or up to two places higher. Select
    // the discarded bits in parallel with the normalization shifter.
    assign align_top = shift < 27 ? shift[4:0] : 5'd27;
    always_ff @(posedge clk) begin
        shift_top <= align_top;
        tail_mask <= {52{1'b1}} >> align_top;
        fused_exponent <= 9'(path[1].top + 13'sd127 - $signed({8'd0, align_top}));
    end
    assign fused_scaled = {2'b0, total[76:0]} << shift_top;
    assign sticky = |(total[51:0] & tail_mask);
    always_comb begin
        fast_exponent = second.exponent;
        if (second.fused) begin
            if (fused_scaled[78]) begin
                fast_exponent = fused_exponent + 9'd2;
                mantissa = {fused_scaled[78:54], |fused_scaled[53:52] || sticky};
            end
            else if (fused_scaled[77]) begin
                fast_exponent = fused_exponent + 9'd1;
                mantissa = {fused_scaled[77:53], fused_scaled[52] || sticky};
            end
            else begin
                fast_exponent = fused_exponent;
                mantissa = {fused_scaled[76:52], sticky};
            end
        end
        else if (!second.add) begin
            if (product[47]) begin
                fast_exponent = second.exponent + 1'b1;
                mantissa = {product[47:23], |product[22:0]};
            end
            else begin
                mantissa = {product[46:22], |product[21:0]};
            end
        end
        else if (sum[27]) begin
            fast_exponent = second.exponent + 1'b1;
            mantissa = {sum[27:3], |sum[2:0]};
        end
        else if (sum[26]) begin
            mantissa = {sum[26:2], |sum[1:0]};
        end
        else if (sum[25]) begin
            fast_exponent = second.exponent - 1'b1;
            mantissa = sum[25:0];
        end
        else begin
            fast_exponent = second.exponent - 9'd2 - 9'(cancel_leading);
            mantissa = {exact, 2'b0};
        end
    end
    assign fast_zero = second.fused ? total == 0 :
        (second.add ? sum == 0 : !product_sticky);
    assign fast_sign = fast_zero && second.subtract ? path[2].op.rm == RDN : second.negative;
    assign fast_carry = increment(path[2].op.rm, fast_sign, mantissa[2], mantissa[1], mantissa[0]);
    assign fast_word = {fast_exponent, mantissa[24:2]} + 32'(fast_carry);
    assign fast_overflow = fast_word[31] || (&fast_word[30:23]);
    assign fast_saturate = path[2].op.rm == RTZ || (path[2].op.rm == RDN && !fast_sign) ||
        (path[2].op.rm == RUP && fast_sign);

`ifndef SYNTHESIS
    always @(posedge clk or negedge n_rst) begin
        if (n_rst && fast_valid[1] && second.fused) begin
            assert (!path[2].subtract && !total[77]);
            assert (fast_zero || (|fused_scaled[78:76] && fused_exponent != 0));
            assert (sticky == (|fused_scaled[51:0]));
        end
    end
`endif

    localparam int FIRST = FUSE_EARLY ? 1 : 0;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            occupied <= 0;
        end
        else begin
            occupied <= {occupied[3:0], 1'b0};
            occupied[FIRST] <= valid && !expedite;
            if (expedite) begin
                occupied[2] <= 1'b1;
            end
        end
    end
    assign release_fp = occupied[1];
    assign release_rd = path[1].op.rd;
    assign complete = occupied[4];

    // Fix the product at bits 50:3, with its units bit at 49. The top
    // bit at 76 gives the addend a 27-bit head start. If it leads by
    // more, the entire product is below half an ulp even for subtraction
    // from a power of two. Its nonzero bit still affects directed rounding.
    // A biased exponent keeps the three-input difference independent
    // of the arithmetic that selects the output exponent.
    assign product_top = $signed({5'd0, x.exponent}) + $signed({5'd0, y.exponent}) -
        13'sd227; // 2 * 127 - 27
    assign addend_exp = $signed({5'd0, z.exponent}) - 13'sd127;
    assign distance = $signed({5'd0, x.exponent}) + $signed({5'd0, y.exponent}) -
        $signed({5'd0, z.exponent}) - 13'sd100; // 127 - 27
    assign zero_product = x.exponent == 0 || y.exponent == 0;

    assign multiplied = {7'd0, low} + {high, 17'd0};
    assign use_addend = z.exponent != 0 && (zero_product || distance[12]);
    always_ff @(posedge clk) begin
        path[FIRST].op <= op;
        path[FIRST].subtract <= op.sign ^ z.sign;
        path[FIRST].top <= use_addend ? addend_exp : product_top;
        for (int i = FIRST+1; i < 4; i++) begin
            path[i] <= path[i-1];
        end
        // Treat both factors as normalized at the DSP inputs. A zero
        // factor forces the result of the multiplier to zero at base.
        jam_product <= use_addend || zero_product;
        nonzero_product <= !zero_product;
        product_sticky <= nonzero_product;
        tiny_product <= jam_product;
        addend <= {z.exponent != 0, z.fraction};
        if (use_addend) begin
            shift <= 0;
        end
        else begin
            shift <= |distance[12:7] ? 7'd127 : distance[6:0];
        end

        // A 24 by 17 unsigned term fits the DSP's signed 25 by 18 inputs.
        low <= {1'b1, x.fraction} * y.fraction[16:0];
        high <= {1'b1, x.fraction} * {1'b1, y.fraction[22:17]};
        product <= multiplied;
    end
    // Keep the partial products separate through alignment in the
    // shorter pipeline. The low term also carries the sticky bit for
    // a product entirely below the addend's rounding positions.
    always_comb begin
        base = tiny_product ? 77'(product_sticky) : {26'd0, product, 3'd0};
        upper_product = '0;
        if (FUSE_EARLY) begin
            base = jam_product ? 77'(nonzero_product) : {33'd0, low, 3'd0};
            upper_product = jam_product ? 77'd0 : {26'd0, high, 20'd0};
        end
    end

    function automatic magnitude_t jam(input magnitude_t m, input logic [6:0] amount);
        magnitude_t value;
        magnitude_t lost;
        value = m >> amount;
        lost = m & ~(magnitude_t'('1) << amount);
        return {value[76:1], value[0] || (|lost)};
    endfunction
    assign shifted_addend = jam({addend, 53'd0}, shift);
    assign aligned = FUSE_EARLY ? shifted_addend : staged;
    always_ff @(posedge clk) begin
        staged <= shifted_addend;
        // Complement the unincremented difference to obtain the
        // reverse difference in parallel with the signed sum.
        total <= {1'b0, base} + {1'b0, upper_product} +
            ({1'b0, aligned} ^ {78{path[1].subtract}}) + 78'(path[1].subtract);
        reverse <= ~(base + upper_product + ~aligned);
    end

    // Both differences are available when the borrow selects the sign.
    // Opposite signs that cancel exactly produce -0 only under round-down.
    assign absolute = total[77] ? reverse : total[76:0];
    // Put a marker at the smallest normal exponent in the leading
    // zero detector only. It caps the shift without perturbing any bit
    // used in rounding. The 25 high bits leave room for results smaller
    // than one subnormal unit. Two low zeros complete the byte grid.
    assign maximum_left = path[1].top + 13'sd151; // 126 + 25
    always_ff @(posedge clk) begin
        if (maximum_left[12]) begin
            floor_bit <= {1'b1, 101'd0};
        end
        else if (maximum_left > 13'sd101) begin
            floor_bit <= 0;
        end
        else begin
            floor_bit <= {1'b1, 101'd0} >> maximum_left[6:0];
        end
    end
    assign padded = {({25'd0, absolute} | floor_bit), 2'b0};
    // Select the leading byte and the next 25 bits while encoding the
    // shift. Include a sticky bit below that window. At most seven more
    // shifts remain, so even then it stays below the guard and round bits.
    assign extended = {25'd0, absolute, 34'd0};
    for (genvar i = 0; i < 13; i++) begin : byte_windows
        assign nonempty[i] = |padded[8*i +: 8];
        assign chosen[i] = nonempty[i] && !(|(nonempty >> (i+1)));
        assign groups[i] = {extended[39+8*i -: 33], |extended[6+8*i:0]};
    end
    always_comb begin
        count = 0;
        selected = 0;
        for (int i = 0; i < 13; i++) begin
            if (chosen[i]) begin
                count |= {4'(12-i), leading8(padded[8*i +: 8])};
                selected |= groups[i];
            end
        end
    end
    always_ff @(posedge clk) begin
        coarse <= selected;
        leading <= count;
        zero_result <= total == 0;
        if (total == 0 && path[2].subtract) begin
            sign <= path[2].op.rm == RDN;
        end
        else begin
            sign <= path[2].op.sign ^ total[77];
        end
    end

    // The hidden bit in the rounded fraction increments the exponent.
    assign biased = path[3].top + 13'sd151 - $signed({6'b0, leading});
    assign shifted = coarse << leading[2:0];
    assign form.op = path[3].op;
    assign form.sign = sign;
    assign form.exponent = zero_result || biased[12] ? 8'd0 : biased[7:0];
    assign form.above_limit = !zero_result && biased > 13'sd253;
    assign form.at_limit = biased == 13'sd253;
    assign fraction = {shifted[33:8], |shifted[7:0]};
    assign carry_in = increment(form.op.rm, form.sign, fraction[3], fraction[2], |fraction[1:0]);
    assign rounded = {form.exponent, 23'b0} + {7'd0, fraction[26:3]} + 31'(carry_in);
    assign overflow = form.above_limit || (form.at_limit && (&fraction[26:3]) && carry_in);
    assign saturate = form.op.rm == RTZ || (form.op.rm == RDN && !form.sign) ||
        (form.op.rm == RUP && form.sign);
    assign inexact = |fraction[2:0];
    // Tininess after rounding has an unbounded exponent. At -127 the
    // unbounded result keeps an extra bit and can carry into -126.
    assign tiny = !fraction[26] && !((&fraction[25:2]) &&
        increment(form.op.rm, form.sign, fraction[2], fraction[1], fraction[0]));
    always_ff @(posedge clk) begin
        destination <= form.op.rd;
        if (fast_valid[1]) begin
            destination <= path[2].op.rd;
            if (fast_zero) begin
                flags <= 0;
                result <= {32'hffff_ffff, fast_sign, 31'b0};
            end
            else if (fast_overflow) begin
                flags <= 5'b00101; // OF and NX
                result <= {32'hffff_ffff, fast_sign, fast_saturate ? 31'h7f7f_ffff : 31'h7f80_0000};
            end
            else begin
                flags <= {4'b0, |mantissa[1:0]};
                result <= {32'hffff_ffff, fast_sign, fast_word[30:0]};
            end
        end
        else if (overflow) begin
            flags <= 5'b00101; // OF and NX
            result <= {32'hffff_ffff, form.sign, saturate ? 31'h7f7f_ffff : 31'h7f80_0000};
        end
        else begin
            flags <= {3'b000, tiny && inexact, inexact};
            result <= {32'hffff_ffff, form.sign, rounded};
        end
    end
endmodule
