`include "fpu_pkg.vh"

// Operations that move, compare or classify floating-point values, and
// conversion to integer. Operands enter with stage 1.
//   stage 2: int_result for FP_CMP and FP_CLASS (which includes FMV.X.W), and
//            the exact register value fp_result for FP_SGNJ, FP_MINMAX and
//            FP_MV_X, each with misc_nv.
//   stage 3: converted and its flags for FP_TO_INT.
module fp_misc (
    input logic clk,
    input fpu_pkg::fp_op_t op,
    input logic [2:0] funct3,
    input logic is_double,
    input logic to_unsigned, // FP_TO_INT target
    input fpu_pkg::fp_round_t rm,
    input fpu_pkg::fp_num_t a,
    input fpu_pkg::fp_num_t b,
    input logic [63:0] raw_a, // register encodings of a and b
    input logic [63:0] raw_b,
    input logic [31:0] int_value, // FMV.W.X operand
    output logic [31:0] int_result,
    output logic [63:0] fp_result,
    output logic misc_nv,
    output logic [31:0] converted,
    output logic converted_nv,
    output logic converted_nx
);
    import fpu_pkg::*;

    // Stage 1.
    logic magnitude_less;
    logic magnitude_equal;
    logic both_zero;
    logic either_nan;
    logic either_snan;
    logic [31:0] int_1;
    logic nv_1;

    always_comb begin
        magnitude_less = {a.e[11:0], a.m} < {b.e[11:0], b.m};
        magnitude_equal = {a.e[11:0], a.m} == {b.e[11:0], b.m} || (a.zero && b.zero);
        both_zero = a.zero && b.zero;
        either_nan = a.nan || b.nan;
        either_snan = a.snan || b.snan;

        if (funct3[0]) begin
            int_1 = '0;
            int_1[0] = a.inf && a.sign;
            int_1[1] = !a.inf && !a.nan && !a.zero && a.m[52] && a.sign;
            int_1[2] = !a.inf && !a.nan && !a.zero && !a.m[52] && a.sign;
            int_1[3] = a.zero && a.sign;
            int_1[4] = a.zero && !a.sign;
            int_1[5] = !a.inf && !a.nan && !a.zero && !a.m[52] && !a.sign;
            int_1[6] = !a.inf && !a.nan && !a.zero && a.m[52] && !a.sign;
            int_1[7] = a.inf && !a.sign;
            int_1[8] = a.snan;
            int_1[9] = a.nan && !a.snan;
        end
        else begin
            int_1 = raw_a[31:0];
        end

        nv_1 = 1'b0;
        if (op == FP_MINMAX) begin
            nv_1 = either_snan;
        end
        else if (op == FP_CMP) begin
            // FEQ signals only for signaling NaNs.
            nv_1 = funct3[1] ? either_snan : either_nan;
        end
    end

    // Stage 2: finish the comparison and select the moved value.
    logic [63:0] boxed_a; // a as its format's canonical NaN when improperly boxed
    logic [63:0] boxed_b;
    logic [63:0] kept_a;
    logic [63:0] kept_b;
    logic unboxed_a;
    logic unboxed_b;
    logic magnitude_less_2;
    logic magnitude_equal_2;
    logic both_zero_2;
    logic sign_a_2;
    logic sign_b_2;
    logic nan_a_2;
    logic nan_b_2;
    logic less; // a < b, with -0 below +0; meaningful without NaN
    logic equal;
    logic compare_true;
    logic a_wins; // FMIN/FMAX selects a
    logic double_2;
    logic [1:0] funct3_2;
    fp_op_t op_2;
    logic [31:0] int_2;
    logic compares_2;
    assign int_result = compares_2 ? {31'b0, compare_true} : int_2;
    always_ff @(posedge clk) begin
        int_2 <= int_1;
        compares_2 <= op == FP_CMP;
        misc_nv <= nv_1;
        kept_a <= op == FP_MV_X ? {32'hffffffff, int_value} : raw_a;
        kept_b <= raw_b;
        unboxed_a <= !is_double && !(&raw_a[63:32]) && op != FP_MV_X;
        unboxed_b <= !is_double && !(&raw_b[63:32]);
        magnitude_less_2 <= magnitude_less;
        magnitude_equal_2 <= magnitude_equal;
        both_zero_2 <= both_zero;
        sign_a_2 <= a.sign;
        sign_b_2 <= b.sign;
        nan_a_2 <= a.nan;
        nan_b_2 <= b.nan;
        double_2 <= is_double;
        funct3_2 <= funct3[1:0];
        op_2 <= op;
    end

    always_comb begin
        if (sign_a_2 != sign_b_2) begin
            less = sign_a_2;
        end
        else if (sign_a_2) begin
            less = !magnitude_less_2 && !magnitude_equal_2;
        end
        else begin
            less = magnitude_less_2 && !both_zero_2;
        end
        equal = both_zero_2 || (magnitude_equal_2 && sign_a_2 == sign_b_2);

        // funct3: 0 FLE, 1 FLT, 2 FEQ.
        case (funct3_2)
            2'd0: begin
                compare_true = !nan_a_2 && !nan_b_2 && (less || equal);
            end

            2'd1: begin
                compare_true = !nan_a_2 && !nan_b_2 && less && !both_zero_2;
            end

            default: begin
                compare_true = !nan_a_2 && !nan_b_2 && equal;
            end
        endcase

        // funct3[0] selects FMAX. A NaN operand loses to a number.
        a_wins = nan_b_2 || (!nan_a_2 && (less ^ funct3_2[0]));
        boxed_a = unboxed_a ? NAN_S : kept_a;
        boxed_b = unboxed_b ? NAN_S : kept_b;
        fp_result = boxed_a;
        if (op_2 == FP_MINMAX) begin
            if (nan_a_2 && nan_b_2) begin
                fp_result = double_2 ? NAN_D : NAN_S;
            end
            else if (!a_wins) begin
                fp_result = boxed_b;
            end
        end
        else if (op_2 == FP_SGNJ) begin
            // funct3: 0 FSGNJ, 1 FSGNJN, 2 FSGNJX.
            if (double_2) begin
                fp_result[63] = (funct3_2[1] && boxed_a[63]) ^ boxed_b[63] ^ funct3_2[0];
            end
            else begin
                fp_result[31] = (funct3_2[1] && boxed_a[31]) ^ boxed_b[31] ^ funct3_2[0];
            end
        end
    end

    // Conversion to integer. Stage 1 finds the right shift that puts the units
    // place at bit 21 of the significand; stage 2 shifts; stage 3 rounds.
    logic [12:0] distance; // 31 minus the unbiased exponent
    logic too_large_2; // magnitude at least 2**32
    logic [5:0] shift_2;
    logic [52:0] m_2;
    logic sign_2;
    logic nan_2;
    logic unsigned_2;
    fp_round_t rm_2;
    assign distance = 13'd1054 - a.e;

    always_ff @(posedge clk) begin
        too_large_2 <= a.inf || (distance[12] && !a.zero);
        shift_2 <= |distance[11:6] ? 6'd63 : distance[5:0];
        m_2 <= a.m;
        sign_2 <= a.sign;
        nan_2 <= a.nan;
        unsigned_2 <= to_unsigned;
        rm_2 <= rm;
    end

    // Each shift stage collects the bits it drops.
    logic [52:0] by_16;
    logic [52:0] by_4;
    logic [52:0] shifted;
    logic lost;
    always_comb begin
        by_16 = m_2 >> {shift_2[5:4], 4'b0};
        by_4 = by_16 >> {shift_2[3:2], 2'b0};
        shifted = by_4 >> shift_2[1:0];
        lost = |(m_2[47:0] & ~({48{1'b1}} << {shift_2[5:4], 4'b0})) ||
            |(by_16[11:0] & ~({12{1'b1}} << {shift_2[3:2], 2'b0})) ||
            |(by_4[2:0] & ~({3{1'b1}} << shift_2[1:0]));
    end

    logic [31:0] whole_3;
    logic guard_3;
    logic sticky_3;
    logic too_large_3;
    logic sign_3;
    logic nan_3;
    logic unsigned_3;
    logic limit_top_3; // sign bit of the result for an operand out of range
    logic limit_low_3; // and its other bits
    fp_round_t rm_3;
    always_ff @(posedge clk) begin
        whole_3 <= shifted[52:21];
        guard_3 <= shifted[20];
        sticky_3 <= lost || (|shifted[19:0]);
        too_large_3 <= too_large_2;
        sign_3 <= sign_2;
        nan_3 <= nan_2;
        unsigned_3 <= unsigned_2;
        limit_top_3 <= unsigned_2 ? nan_2 || !sign_2 : !nan_2 && sign_2;
        limit_low_3 <= nan_2 || !sign_2;
        rm_3 <= rm_2;
    end

    // Rounding can only change the range check when every lower bit is set.
    logic round_up;
    logic low_ones;
    logic low_zeros;
    logic out_of_range;
    logic carry_in;
    logic [31:0] rounded;
    logic [31:0] limit;
    always_comb begin
        case (rm_3)
            RNE: begin
                round_up = guard_3 && (sticky_3 || whole_3[0]);
            end

            RDN: begin
                round_up = sign_3 && (guard_3 || sticky_3);
            end

            RUP: begin
                round_up = !sign_3 && (guard_3 || sticky_3);
            end

            RMM: begin
                round_up = guard_3;
            end

            default: begin
                round_up = 1'b0;
            end
        endcase
        low_ones = &whole_3[30:0];
        low_zeros = whole_3[30:0] == '0;
        if (unsigned_3) begin
            out_of_range = sign_3 ? !low_zeros || whole_3[31] || round_up : whole_3[31] && low_ones && round_up;
        end
        else if (sign_3) begin
            out_of_range = whole_3[31] && (!low_zeros || round_up);
        end
        else begin
            out_of_range = whole_3[31] || (low_ones && round_up);
        end
        converted_nv = nan_3 || too_large_3 || out_of_range;
        converted_nx = !converted_nv && (guard_3 || sticky_3);

        // -(whole + round_up) as one addition, with the rounding as its carry in.
        carry_in = sign_3 ^ round_up;
        rounded = (whole_3 ^ {32{sign_3}}) + 32'(carry_in);
        limit = {limit_top_3, {31{limit_low_3}}};
        converted = converted_nv ? limit : rounded;
    end
endmodule
