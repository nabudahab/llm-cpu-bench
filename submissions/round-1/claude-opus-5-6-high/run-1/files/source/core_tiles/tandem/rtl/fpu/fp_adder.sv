`include "fpu_pkg.vh"

// Floating-point add, subtract, format conversion and integer-to-float
// conversion. Three pipeline stages: operands enter with stage 1 and the
// unrounded result is combinational in stage 3. Every cycle may start one
// operation. The caller tracks validity.
//
// Stage 2 computes two results in parallel. The near path serves effective
// subtractions whose exponents differ by at most one, and conversions that may
// need a long normalization. The far path serves everything else, where
// normalization moves the sum by at most one place.
//
// A double-to-single conversion below single's normal range needs a
// denormalizing shift that this unit lacks; the caller sends it to fp_fused.
// Operands that are zero must carry their format's smallest exponent.
module fp_adder (
    input logic clk,
    input fpu_pkg::fp_num_t a,
    input fpu_pkg::fp_num_t b,
    input fpu_pkg::fp_op_t op,
    input logic is_double, // result format
    input fpu_pkg::fp_round_t rm,
    input logic [31:0] int_value, // FP_CVT_INT operand
    input logic int_signed,
    output logic [6:0] trailing_zeros, // stage 2: sum of both significands' trailing zeros
    output fpu_pkg::fp_num_t operand, // stage 3: a of a conversion to single, when it is finite and not zero
    output fpu_pkg::fp_raw_t result // valid in stage 3
);
    import fpu_pkg::*;

    // Places the exponent can fall before it reaches EMIN, saturated at 63.
    // Below 1024 a single value's exponent is 896 plus its low seven bits.
    function automatic logic [5:0] room_of(input logic [12:0] e, input logic double_format);
        if (double_format ? |e[11:6] : e[10] || e[6]) begin
            return 6'd63;
        end
        return e[5:0] - 6'd1;
    endfunction

    function automatic logic [5:0] saturate(input logic [12:0] difference);
        return |difference[12:6] ? 6'd63 : difference[5:0];
    endfunction

    // Stage 1: order the operands by exponent. Operands with equal exponents
    // keep their order, and the near path corrects a negative difference. Each
    // comparison drives half of the operand multiplexers.
    logic converts_int;
    logic single_operand;
    (* keep = "true" *) logic b_leads;
    (* keep = "true" *) logic a_leads; // or the exponents are equal
    logic swap;
    logic effective_sub;
    logic [12:0] a_minus_b;
    logic [12:0] b_minus_a;
    logic adjacent; // the exponents differ by at most one
    logic int_negative;
    logic b_sign;
    logic [52:0] small_m;
    logic [52:0] reversed_a;
    logic [52:0] reversed_b;
    logic [5:0] count_a;
    logic [5:0] count_b;
    logic [5:0] kept_zeros_a;
    logic [5:0] kept_zeros_b;
    assign converts_int = op == FP_CVT_INT;
    assign single_operand = converts_int || op == FP_CVT_FP;
    assign b_sign = b.sign ^ (op == FP_SUB);
    assign effective_sub = (a.sign ^ b_sign) && !single_operand;
    assign b_leads = b.e[11:0] > a.e[11:0];
    assign a_leads = a.e[11:0] >= b.e[11:0];
    assign swap = b_leads && !single_operand;
    assign a_minus_b = a.e - b.e;
    assign b_minus_a = b.e - a.e;
    assign adjacent = a_minus_b[12:1] == '0 || a_minus_b == '1;
    assign int_negative = int_signed && int_value[31];
    assign small_m = a_leads ? b.m : a.m;
    assign kept_zeros_a = a.zero ? 6'd63 : count_a;
    assign kept_zeros_b = b.zero ? 6'd63 : count_b;
    for (genvar i = 0; i < 53; i++) begin : reverse
        assign reversed_a[i] = a.m[52-i];
        assign reversed_b[i] = b.m[52-i];
    end
    leading_zeros #(.WIDTH(53)) trailing_a (.value(reversed_a), .count(count_a));
    leading_zeros #(.WIDTH(53)) trailing_b (.value(reversed_b), .count(count_b));

    logic sign_2;
    logic near_2;
    logic sub_2;
    logic double_2;
    logic [12:0] e_2;
    logic [52:0] big_2; // the operand with the larger exponent
    logic [52:0] small_2;
    logic [53:0] near_small_2; // the other operand aligned for the near path
    logic [5:0] big_zeros_2; // trailing zeros
    logic [5:0] small_zeros_2; // 63 when small_2 is zero, so no shift loses bits
    logic [5:0] shift_2; // saturates at 63
    logic [5:0] room_2;
    logic zero_2; // the only operand, or both, are zero
    logic inf_2;
    logic nan_2;
    logic nv_2;
    logic zero_sign_2; // sign of an exact zero result

    always_ff @(posedge clk) begin
        near_2 <= converts_int || op == FP_CVT_FP && is_double || effective_sub && adjacent;
        sub_2 <= effective_sub;
        double_2 <= is_double;
        shift_2 <= a_leads ? saturate(a_minus_b) : saturate(b_minus_a);
        big_zeros_2 <= swap ? count_b : count_a;
        if (converts_int) begin
            // A negative integer is 2**32 minus its bit pattern, which the near
            // path subtracts. 1055 = 1023 + 32 puts bit 32 at m[52].
            sign_2 <= int_negative;
            e_2 <= 13'd1055;
            big_2 <= int_negative ? {1'b1, 52'b0} : {1'b0, int_value, 20'b0};
            near_small_2 <= int_negative ? {1'b0, int_value, 21'b0} : '0;
            room_2 <= 6'd63;
        end
        else begin
            sign_2 <= swap ? b_sign : a.sign;
            e_2 <= swap ? b.e : a.e;
            big_2 <= swap ? b.m : a.m;
            near_small_2 <= a_minus_b[0] ? {1'b0, small_m} : {small_m, 1'b0};
            if (single_operand) begin
                near_small_2 <= '0;
            end
            room_2 <= swap ? room_of(b.e, is_double) : room_of(a.e, is_double);
        end
        if (single_operand) begin
            small_2 <= '0;
            small_zeros_2 <= 6'd63;
            zero_2 <= converts_int ? int_value == '0 : a.zero;
            inf_2 <= !converts_int && a.inf;
            nan_2 <= !converts_int && a.nan;
            nv_2 <= !converts_int && a.snan;
            zero_sign_2 <= !converts_int && a.sign;
        end
        else begin
            small_2 <= small_m;
            small_zeros_2 <= a_leads ? kept_zeros_b : kept_zeros_a;
            zero_2 <= a.zero && b.zero;
            inf_2 <= a.inf || b.inf;
            nan_2 <= a.nan || b.nan || (a.inf && b.inf && effective_sub);
            nv_2 <= a.snan || b.snan || (a.inf && b.inf && effective_sub && !a.nan && !b.nan);
            zero_sign_2 <= effective_sub ? rm == RDN : a.sign;
        end
    end
    assign trailing_zeros = {1'b0, big_zeros_2} + {1'b0, small_zeros_2};

    // Stage 2, far path: align below two extra places and add. A shift past
    // those places loses set bits exactly when it exceeds the trailing zeros;
    // they turn the subtraction's result into its floor. The upper half is
    // added for both carries, and stage 3 selects. The sum with a carry adds
    // it through an extra low place, and keep stops synthesis from deriving one
    // sum from the other through a slower chain.
    localparam int FAR_W = 28; // half of the sum
    logic [54:0] by_16;
    logic [54:0] by_4;
    logic [54:0] aligned;
    logic aligned_sticky;
    logic far_carry;
    logic [2*FAR_W-1:0] far_big;
    logic [2*FAR_W-1:0] far_small;
    logic [FAR_W:0] far_low;
    (* keep = "true" *) logic [FAR_W-1:0] far_high;
    (* keep = "true" *) logic [FAR_W:0] far_high_and_one;
    always_comb begin
        by_16 = {small_2, 2'b00} >> {shift_2[5:4], 4'b0};
        by_4 = by_16 >> {shift_2[3:2], 2'b0};
        aligned = by_4 >> shift_2[1:0];
        aligned_sticky = {1'b0, shift_2} > {1'b0, small_zeros_2} + 7'd2;
        far_carry = sub_2 && !aligned_sticky;
        far_big = {1'b0, big_2, 2'b00};
        far_small = {1'b0, aligned} ^ {(2*FAR_W){sub_2}};
        far_low = {1'b0, far_big[FAR_W-1:0]} + {1'b0, far_small[FAR_W-1:0]} + (FAR_W+1)'(far_carry);
        far_high = far_big[FAR_W+:FAR_W] + far_small[FAR_W+:FAR_W];
        far_high_and_one = {far_big[FAR_W+:FAR_W], 1'b1} + {far_small[FAR_W+:FAR_W], 1'b1};
    end

    // Stage 2, near path: the difference is exact in 54 bits.
    logic [53:0] near_big;
    (* keep = "true" *) logic [54:0] near_floor; // difference minus one; the top bit marks a negative difference
    (* keep = "true" *) logic [53:0] near_diff;
    always_comb begin
        near_big = {big_2, 1'b0};
        near_floor = {1'b0, near_big} + {1'b1, ~near_small_2};
        near_diff = near_big - near_small_2;
    end

    // Anticipate the difference's leading zeros from the operands. The count is
    // exact or one too low. A marker at EMIN's place limits it to room_2.
    logic [53:0] marker;
    logic [53:0] leading;
    logic [5:0] near_zeros;
    always_comb begin
        logic [55:0] plus; // digits of big - small that are +1, padded at both ends
        logic [55:0] minus;
        plus = {1'b0, near_big & ~near_small_2, 1'b0};
        minus = {1'b0, ~near_big & near_small_2, 1'b0};
        for (int i = 0; i < 54; i++) begin
            marker[i] = room_2 == 6'(53 - i);
            if (plus[i+2] || minus[i+2]) begin
                leading[i] = (plus[i+1] && !plus[i]) || (minus[i+1] && !minus[i]);
            end
            else begin
                leading[i] = (plus[i+1] && !minus[i]) || (minus[i+1] && !plus[i]);
            end
        end
    end
    leading_zeros #(.WIDTH(54)) near_count (.value(leading | marker), .count(near_zeros));

    logic sign_3;
    logic near_3;
    logic [12:0] e_3;
    logic double_3;
    logic [FAR_W:0] far_low_3;
    logic [FAR_W-1:0] far_high_3;
    logic [FAR_W-1:0] far_high_next_3;
    logic far_sticky_3;
    logic [53:0] near_value_3;
    logic [5:0] near_zeros_3;
    logic [5:0] room_3;
    logic zero_3;
    logic inf_3;
    logic nan_3;
    logic nv_3;
    logic zero_sign_3;

    always_ff @(posedge clk) begin
        sign_3 <= sign_2 ^ (near_2 && near_floor[54] && !zero_2);
        near_3 <= near_2;
        e_3 <= e_2;
        room_3 <= room_2;
        double_3 <= double_2;
        far_low_3 <= far_low;
        far_high_3 <= far_high;
        far_high_next_3 <= far_high_and_one[FAR_W:1];
        far_sticky_3 <= aligned_sticky;
        near_value_3 <= near_floor[54] ? ~near_floor[53:0] : near_diff;
        near_zeros_3 <= near_zeros;
        zero_3 <= zero_2 || (near_2 && near_big == near_small_2);
        inf_3 <= inf_2;
        nan_3 <= nan_2;
        nv_3 <= nv_2;
        zero_sign_3 <= zero_sign_2;
    end

    // Stage 3: normalize. The near path stops at EMIN and leaves a subnormal.
    logic [53:0] near_shifted;
    (* keep = "true" *) logic [12:0] near_e;
    (* keep = "true" *) logic [12:0] near_e_next; // for near_again
    logic near_again; // the anticipated count was one too low
    logic near_sticky; // set bits of a converted integer below single's guard place
    logic [56:0] far_3;
    logic far_low_set; // any bit below single's guard place in all three positions
    always_comb begin
        far_3 = {far_low_3[FAR_W] ? far_high_next_3 : far_high_3, far_low_3[FAR_W-1:0], far_sticky_3};
        far_low_set = |far_3[29:0];
        near_shifted = near_value_3 << near_zeros_3;
        near_e = e_3 - {7'b0, near_zeros_3};
        near_e_next = e_3 + {7'h7f, ~near_zeros_3};
        near_again = !near_shifted[53] && near_zeros_3 != room_3;
        near_sticky = near_again ? |near_shifted[27:21] : |near_shifted[28:22];

        result.inf = inf_3;
        result.nan = nan_3;
        result.nv = nv_3;
        result.dz = 1'b0;
        result.not_tiny = 1'b0;
        if (near_3) begin
            result.e = near_again ? near_e_next : near_e;
            result.m = near_again ? near_shifted[52:0] : near_shifted[53:1];
            result.g = near_shifted[0] && !near_again;
            result.s = !double_3 && near_sticky;
        end
        else if (far_3[56]) begin
            result.e = e_3 + 13'd1;
            result.m = far_3[56:4];
            result.g = far_3[3];
            result.s = double_3 ? |far_3[2:0] : far_low_set || |far_3[31:30];
        end
        else if (far_3[55] || room_3 == '0) begin
            result.e = e_3;
            result.m = far_3[55:3];
            result.g = far_3[2];
            result.s = double_3 ? |far_3[1:0] : far_low_set || far_3[30];
        end
        else begin
            result.e = e_3 - 13'd1;
            result.m = far_3[54:2];
            result.g = far_3[1];
            result.s = double_3 ? far_3[0] : far_low_set;
        end
        operand = '0;
        operand.sign = sign_3;
        operand.e = e_3;
        operand.m = far_3[55:3];
        if (zero_3) begin
            result.e = EMIN_D;
        end
        result.sign = zero_3 && !inf_3 ? zero_sign_3 : sign_3;
    end
endmodule
