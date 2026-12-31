`include "fpu_pkg.vh"

// Tandem's floating-point unit. It accepts one operation per cycle in stage 1,
// which is the core's E1, and keeps issue order in stages 1 to 4.
//   int_result  stage 2, FP_CMP and FP_CLASS
//   converted   stage 3, FP_TO_INT
//   write_*     the cycle after stage 4: the register write, also in unpacked
//               form for a consumer entering stage 1
// kill[n] cancels the operation in stage n and its flags. Fused operations,
// division and square root run in long units, one at a time: the core keeps a
// second long operation and any use of the first one's destination out of stage
// 1 until long_done, which marks the cycle that writes that destination.
// A finished long operation needs one cycle without an operation in stage 3;
// long_waiting asks the core to stop issuing until it gets one.
module fp_unit (
    input logic clk,
    input logic n_rst,
    input logic valid,
    input fpu_pkg::fp_op_t op,
    input logic is_double, // operand format; result format for conversions to floating point
    input logic [2:0] funct3,
    input fpu_pkg::fp_round_t rm,
    input logic is_unsigned, // integer side of a conversion
    input logic assist_replay, // run FP_MUL or FP_CVT_FP in the fused unit
    input logic negate_product,
    input logic negate_addend,
    input logic [4:0] rd,
    input fpu_pkg::fp_num_t a,
    input fpu_pkg::fp_num_t b,
    input logic [63:0] raw_a,
    input logic [63:0] raw_b,
    input logic [31:0] int_value,
    input logic [63:0] raw_c, // fused addend, stage 3
    input logic [4:1] kill,
    output logic assist, // stage 2: this operation is discarded; issue it again with assist_replay
    output logic [31:0] int_result,
    output logic [31:0] converted,
    output logic write_enable,
    output logic [4:0] write_rd,
    output logic write_double,
    output logic [63:0] write_value,
    output fpu_pkg::fp_num_t write_number,
    output logic long_waiting,
    output logic long_done,
    output logic flags_valid,
    output logic [4:0] flags,
    output logic idle // nothing in flight, and every flag delivered
);
    import fpu_pkg::*;

    typedef struct packed {
        logic valid;
        fp_op_t op;
        logic is_double;
        fp_round_t rm;
        logic [4:0] rd;
        logic fused; // runs in fp_fused
        logic negate_product;
        logic negate_addend;
        logic zero_addend; // assisted product: add a zero of its sign
    } token_t;

    token_t t1;
    token_t t2;
    token_t t3;
    logic v1;
    logic v2;
    logic v3;
    logic v4;
    logic is_divide;

    always_comb begin
        t1.valid = valid;
        t1.op = op;
        t1.is_double = is_double;
        t1.rm = rm;
        t1.rd = rd;
        t1.fused = op == FP_MADD || assist_replay;
        t1.negate_product = negate_product;
        t1.negate_addend = negate_addend;
        t1.zero_addend = assist_replay;
        is_divide = op == FP_DIV || op == FP_SQRT;
        v1 = t1.valid && !kill[1];
        v2 = t2.valid && !kill[2] && !assist;
        v3 = t3.valid && !kill[3];
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            t2 <= '0;
            t3 <= '0;
        end
        else begin
            t2 <= t1;
            t2.valid <= v1;
            t3 <= t2;
            t3.valid <= v2;
        end
    end

    logic mul_assist;
    logic product_zero_2;
    logic product_zero_3;
    logic narrow_assist; // a conversion to single whose operand is below the normal range
    always_ff @(posedge clk) begin
        narrow_assist <= op == FP_CVT_FP && !is_double && !a.zero && !a.inf && !a.nan && a.e < EMIN_S;
    end
    assign assist = t2.valid && !t2.zero_addend && ((t2.op == FP_MUL && mul_assist) || narrow_assist);

    fp_raw_t add_result;
    fp_raw_t mul_result;
    logic [105:0] product;
    logic signed [12:0] product_e;
    logic [6:0] trailing_zeros;
    fp_num_t operand;
    fp_adder adder (
        .clk(clk), .a(a), .b(b), .op(op), .is_double(is_double), .rm(rm),
        .int_value(int_value), .int_signed(!is_unsigned),
        .trailing_zeros(trailing_zeros), .operand(operand), .result(add_result)
    );
    fp_multiplier multiplier (
        .clk(clk), .a(a), .b(b), .is_double(is_double), .trailing_zeros(trailing_zeros), .assist(mul_assist),
        .result(mul_result), .product(product), .product_e(product_e)
    );

    logic [63:0] move_2;
    logic misc_nv_2;
    logic converted_nv;
    logic converted_nx;
    fp_misc misc (
        .clk(clk), .op(op), .funct3(funct3), .is_double(is_double), .to_unsigned(is_unsigned), .rm(rm),
        .a(a), .b(b), .raw_a(raw_a), .raw_b(raw_b), .int_value(int_value),
        .int_result(int_result), .fp_result(move_2), .misc_nv(misc_nv_2),
        .converted(converted), .converted_nv(converted_nv), .converted_nx(converted_nx)
    );

    logic [63:0] move_3;
    logic misc_nv_3;
    logic to_register_2;
    logic to_register_3;
    logic move_kind_3;
    logic [4:0] exact_flags_3;
    assign to_register_2 = !(t2.op inside {FP_CMP, FP_CLASS, FP_TO_INT, FP_DIV, FP_SQRT}) && !t2.fused;
    always_ff @(posedge clk) begin
        move_3 <= move_2;
        misc_nv_3 <= misc_nv_2;
        to_register_3 <= to_register_2;
        move_kind_3 <= t2.op inside {FP_SGNJ, FP_MINMAX, FP_MV_X, FP_CMP, FP_CLASS, FP_TO_INT};
        product_zero_2 <= a.zero || b.zero;
        product_zero_3 <= product_zero_2;
    end
    assign exact_flags_3 = t3.op == FP_TO_INT ? {converted_nv, 3'b0, converted_nx} :
        {misc_nv_3 && (t3.op == FP_MINMAX || t3.op == FP_CMP), 4'b0};

    // Long units.
    fp_num_t addend;
    logic addend_unboxed;
    logic converting;
    logic divide_done;
    logic fused_done;
    fp_raw_t divide_result;
    fp_raw_t fused_result;
    fp_raw_t long_result;
    logic long_active;
    logic long_is_divide;
    logic long_double;
    fp_round_t long_rm;
    logic [4:0] long_rd;
    logic [4:1] long_stage; // position of a long operation that kill can still reach
    logic [4:2] long_later;
    logic long_cancel;
    logic cancel_long; // the same one cycle later, for the units
    logic long_issue;
    logic inject;
    always_comb begin
        // The box check bypasses the unpacked value, which it would delay.
        converting = t3.op == FP_CVT_FP;
        addend = unpack(raw_c | {{32{!t3.is_double}}, 32'b0}, t3.is_double);
        addend_unboxed = !t3.zero_addend && !t3.is_double && !(&raw_c[63:32]);
        if (converting) begin
            // An assisted conversion adds a zero product to the operand, which
            // fp_adder passes through its far path.
            addend = operand;
        end
        else if (t3.zero_addend) begin
            addend = '0;
            addend.zero = 1'b1;
            addend.e = EMIN_D;
            addend.sign = mul_result.sign;
        end
        long_issue = valid && (is_divide || t1.fused);
        long_stage = {long_later, long_issue};
        long_cancel = |(long_stage & kill);
        long_waiting = divide_done || fused_done;
        long_result = long_is_divide ? divide_result : fused_result;
        // Division of special operands can finish while kill still applies.
        inject = long_waiting && !t3.valid && long_later == '0 && !cancel_long;
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            cancel_long <= 1'b0;
            long_later <= '0;
            long_active <= 1'b0;
        end
        else begin
            cancel_long <= long_cancel;
            long_later <= long_cancel ? '0 : long_stage[3:1];
            if (long_cancel) begin
                long_active <= 1'b0;
            end
            else if (long_issue) begin
                long_active <= 1'b1;
            end
            else if (inject) begin
                long_active <= 1'b0;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (long_issue) begin
            long_is_divide <= is_divide;
            long_double <= is_double;
            long_rm <= rm;
            long_rd <= rd;
        end
    end

    // Division starts from registered operands, in stage 2.
    fp_num_t divide_a;
    fp_num_t divide_b;
    logic start_divide;
    assign start_divide = t2.valid && (t2.op == FP_DIV || t2.op == FP_SQRT);
    always_ff @(posedge clk) begin
        divide_a <= a;
        divide_b <= b;
    end
    fp_divider divider (
        .clk(clk), .n_rst(n_rst), .start(start_divide), .cancel(cancel_long),
        .release_result(inject && long_is_divide), .is_sqrt(t2.op == FP_SQRT), .is_double(t2.is_double),
        .rm(t2.rm), .a(divide_a), .b(divide_b), .done(divide_done), .result(divide_result)
    );
    fp_fused fused (
        .clk(clk), .n_rst(n_rst), .start(t3.valid && t3.fused), .cancel(cancel_long),
        .release_result(inject && !long_is_divide), .is_double(t3.is_double), .rm(t3.rm),
        .product(product), .product_sign(mul_result.sign), .product_inf(mul_result.inf && !converting),
        .product_nan(mul_result.nan && !converting), .product_nv(mul_result.nv && !converting),
        .product_e(product_e), .product_zero(product_zero_3 || converting),
        .negate_product(t3.negate_product), .negate_addend(t3.negate_addend), .addend(addend),
        .addend_unboxed(addend_unboxed),
        .done(fused_done), .result(fused_result)
    );

    // Stage 4: round, or pass an exact value.
    fp_raw_t raw_4;
    logic double_4;
    fp_round_t rm_4;
    logic exact_4;
    logic writes_4;
    logic valid_4;
    logic long_4;
    logic [4:0] rd_4;
    logic [63:0] exact_value_4;
    fp_num_t exact_number_4;
    logic pass_exact;
    assign pass_exact = !inject && move_kind_3;
    logic [4:0] exact_flags_4;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            valid_4 <= 1'b0;
            writes_4 <= 1'b0;
            long_4 <= 1'b0;
        end
        else begin
            valid_4 <= inject || (v3 && !t3.fused && t3.op != FP_DIV && t3.op != FP_SQRT);
            writes_4 <= inject || (v3 && to_register_3);
            long_4 <= inject;
        end
    end
    always_ff @(posedge clk) begin
        if (inject) begin
            raw_4 <= long_result;
        end
        else begin
            raw_4 <= t3.op == FP_MUL ? mul_result : add_result;
        end
        double_4 <= inject ? long_double : t3.is_double;
        rm_4 <= inject ? long_rm : t3.rm;
        rd_4 <= inject ? long_rd : t3.rd;
        exact_4 <= pass_exact;
        exact_value_4 <= pass_exact ? move_3 : '0;
        exact_number_4 <= pass_exact ? unpack(move_3, t3.is_double) : '0;
        exact_flags_4 <= exact_flags_3;
    end

    logic [63:0] rounded;
    fp_num_t rounded_number;
    logic [4:0] rounded_flags;
    fp_rounder rounder (
        .raw(raw_4), .is_double(double_4), .rm(rm_4),
        .exact(exact_4), .exact_value(exact_value_4), .exact_number(exact_number_4),
        .packed_value(rounded), .number(rounded_number), .flags(rounded_flags)
    );

    // kill[4] belongs to the operation issued in order, never to an injected one.
    assign v4 = valid_4 && (long_4 || !kill[4]);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            write_enable <= 1'b0;
            flags_valid <= 1'b0;
            long_done <= 1'b0;
        end
        else begin
            write_enable <= v4 && writes_4;
            flags_valid <= v4;
            long_done <= long_4;
        end
    end
    always_ff @(posedge clk) begin
        write_rd <= rd_4;
        write_double <= double_4;
        write_value <= rounded;
        write_number <= rounded_number;
        flags <= exact_4 ? exact_flags_4 : rounded_flags;
    end

    assign idle = !valid && !t2.valid && !t3.valid && !valid_4 && !flags_valid && !long_active;
endmodule
