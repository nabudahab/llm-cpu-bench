`include "velocity_float_pkg.vh"

// Pipelined exact product and aligned add. x, y and z are normalized or
// zero. op.sign gives the product sign. Consecutive clk edges can accept
// independent operations. Asynchronous low n_rst invalidates every stage.
// Return a normalized magnitude, sign and exponent to the common rounder.
// product supplies x.sig * y.sig after four stages, even on edges
// with valid low, for a standalone multiplication.
module velocity_madd (
    input logic clk,
    input logic n_rst,
    input logic valid,
    input velocity_float_pkg::control_t op,
    input velocity_float_pkg::number_t x,
    input velocity_float_pkg::number_t y,
    input velocity_float_pkg::number_t z,
    output logic done,
    output logic [105:0] product,
    output velocity_float_pkg::normalized_t result
);
    import velocity_float_pkg::*;
    typedef logic [163:0] magnitude_t;
    typedef struct packed {
        control_t op;
        exponent_t top;
        logic subtract;
        logic tiny_product;
        logic nonzero_product;
    } term_t;
    term_t path[8];
    logic [8:0] occupied;
    exponent_t product_top;
    exponent_t distance;
    logic use_addend;
    logic zero_product;
    logic [69:0] row[4];
    logic [86:0] low;
    logic [71:0] high;
    logic [7:0] shift;
    significand_t addend;
    magnitude_t base;
    magnitude_t coarse;
    logic [3:0] fine;
    magnitude_t aligned;
    magnitude_t other;
    logic [82:0] sum_low;
    logic [82:0] sum_high[2];
    logic [82:0] reverse_low;
    logic [81:0] reverse_high[2];
    logic [164:0] total;
    magnitude_t reverse;
    magnitude_t magnitude;
    magnitude_t captured;
    magnitude_t coarse_left;
    magnitude_t normalized;
    logic [3:0] fine_left;
    logic [5:0] upper_count;
    logic [5:0] middle_count;
    logic [5:0] lower_count;
    logic [7:0] count;
    logic [7:0] left_shift;
    logic magnitude_sign;
    logic captured_sign;
    logic final_sign;
    exponent_t adjusted;

    assign done = occupied[8];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            occupied <= 0;
        end
        else begin
            occupied <= {occupied[7:0], valid};
        end
    end

    // Place the product at bits 108:3, with units at bit 107. A 56-bit
    // head start lets the addend align in parallel with multiplication.
    // If it leads by more, even subtraction from a power of two can
    // only use the product's sticky bit for directed rounding.
    assign product_top = x.exp + y.exp + 13'sd56;
    assign distance = product_top - z.exp;
    assign zero_product = x.zero || y.zero;
    assign use_addend = !z.zero && (distance[12] || zero_product);
    always_ff @(posedge clk) begin
        path[0].op <= op;
        path[0].top <= use_addend ? z.exp : product_top;
        path[0].subtract <= op.sign != z.sign;
        path[0].tiny_product <= use_addend;
        path[0].nonzero_product <= !zero_product;
        for (int i = 1; i < 8; i++) begin
            path[i] <= path[i-1];
        end
        addend <= z.sig;
        if (use_addend) begin
            shift <= 0;
        end
        else begin
            shift <= |distance[12:8] ? 8'd255 : distance[7:0];
        end
    end

    // Unsigned 17-bit limbs fit signed 18-bit DSP inputs. Non-overlapping
    // partial products concatenate, leaving one carry chain per row.
    for (genvar i = 0; i < 4; i++) begin : rows
        logic [33:0] term[4];
        for (genvar j = 0; j < 4; j++) begin : terms
            wire [67:0] x_limbs = {15'b0, x.sig};
            wire [67:0] y_limbs = {15'b0, y.sig};
            always_ff @(posedge clk) begin
                term[j] <= x_limbs[17*j +: 17] * y_limbs[17*i +: 17];
            end
        end
        always_ff @(posedge clk) begin
            row[i] <= {2'd0, term[2], term[0]} + {term[3][18:0], term[1], 17'd0};
        end
    end

    always_ff @(posedge clk) begin
        low <= {17'd0, row[0]} + {row[1], 17'd0};
        high <= {2'd0, row[2]} + {row[3][54:0], 17'd0};
        product <= {19'd0, low} + {high, 34'd0};
    end

    assign base = path[3].tiny_product ? 164'(path[3].nonzero_product) :
        {55'd0, product, 3'd0};

    // A right shift past the low end contributes to sticky even if the
    // term is subtracted. Close cancellation keeps every product bit.
    function automatic magnitude_t jam(input magnitude_t m, input logic [7:0] amount);
        magnitude_t shifted;
        magnitude_t lost;
        shifted = m >> amount;
        lost = m & ~(magnitude_t'('1) << amount);
        return {shifted[163:1], shifted[0] || (|lost)};
    endfunction
    always_ff @(posedge clk) begin
        coarse <= jam({addend, 111'd0}, {shift[7:4], 4'd0});
        fine <= shift[3:0];
        aligned <= jam(coarse, {4'd0, fine});
        other <= aligned;
    end

    // Compute both high halves in parallel with the low carry. The
    // reverse difference supplies the magnitude on a borrow, so sign
    // correction does not need another full-width carry propagation.
    always_ff @(posedge clk) begin
        sum_low <= {1'b0, base[81:0]} + {1'b0, other[81:0] ^ {82{path[3].subtract}}} +
            83'(path[3].subtract);
        reverse_low <= {1'b0, other[81:0]} - {1'b0, base[81:0]};
        for (int i = 0; i < 2; i++) begin
            sum_high[i] <= {1'b0, base[163:82]} +
                ({1'b0, other[163:82]} ^ {83{path[3].subtract}}) + 83'(i);
            reverse_high[i] <= other[163:82] - base[163:82] - 82'(i);
        end
    end
    assign total = {sum_high[sum_low[82]], sum_low[81:0]};
    assign reverse = {reverse_high[reverse_low[82]], reverse_low[81:0]};
    always_ff @(posedge clk) begin
        magnitude <= total[164] ? reverse : total[163:0];
        if (total == 0 && path[4].subtract) begin
            magnitude_sign <= path[4].op.rm == RDN;
        end
        else begin
            magnitude_sign <= path[4].op.sign ^ total[164];
        end
    end

    // Find the leading one in three parallel groups. For exact zero
    // the exponent is immaterial and the entire fraction stays clear.
    assign upper_count = leading56(magnitude[163:108]);
    assign middle_count = leading56(magnitude[107:52]);
    assign lower_count = leading56({magnitude[51:0], 4'd0});
    always_comb begin
        if (upper_count != 56) begin
            count = {2'd0, upper_count};
        end
        else if (middle_count != 56) begin
            count = 8'd56 + {2'd0, middle_count};
        end
        else begin
            count = 8'd112 + {2'd0, lower_count};
        end
    end
    always_ff @(posedge clk) begin
        left_shift <= count;
        captured <= magnitude;
        coarse_left <= captured << {left_shift[7:4], 4'd0};
        fine_left <= left_shift[3:0];
        captured_sign <= magnitude_sign;
        final_sign <= captured_sign;
        adjusted <= path[6].top - $signed({5'd0, left_shift});
    end
    assign normalized = coarse_left << fine_left;
    always_ff @(posedge clk) begin
        result.op <= path[7].op;
        result.exp <= adjusted;
        result.sign <= final_sign;
        result.fraction <= {normalized[163:109], |normalized[108:0]};
    end
endmodule
