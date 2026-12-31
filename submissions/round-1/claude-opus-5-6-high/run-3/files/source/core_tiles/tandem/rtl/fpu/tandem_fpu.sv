`include "tandem_pkg.vh"

// Floating-point registers and execution units of one hart.
//
// Timing, by the pipeline stage of the instruction:
//   X   rs1, rs2 and store_rs2 are presented; bypass sources are compared
//   Y   operands are read and unpacked; an x register operand arrives
//   F1  the addend rs3 is read; kill abandons the instruction
//   F2  comparisons, moves and classes for x registers
//   F3  results of fpu_misc for f registers
//   F4  conversions to integers
//   F6  results of fpu_fma, including divisions and square roots it rounds
// Loads write through the load port in stage W, the cycle after Y.
//
// The issue logic owns every hazard. It keeps at most one division in flight,
// until divide_finished, and does not issue an fpu_misc instruction with an f
// destination in a cycle with port_taken, because it would write together with
// an earlier result. A division's result keeps clear of the ones that r_short
// announces.
module tandem_fpu import tandem_pkg::*; (
    input logic clk,
    input logic n_rst,

    input logic r_short,         // stage R may hold an fpu_misc instruction with an f destination
    input logic x_fused,         // stage X may hold an fpu_fma instruction
    input logic [4:0] x_rs1,
    input logic [4:0] x_rs2,
    input logic [4:0] x_store_rs2,

    input logic y_valid,
    input logic y_misc,
    input logic y_divide,
    input logic y_float_result, // the destination is an f register
    input fp_control_t y_control,
    input logic [4:0] y_rs3,
    input logic [4:0] y_rd,
    input logic [31:0] y_integer,
    output logic [63:0] y_store_data,

    input logic f1_kill,

    input logic y_load,          // a load of an f register is in stage Y
    input logic y_load_older,    // it precedes the fp instruction in the same stage
    input logic [4:0] y_load_rd,
    input logic load_write,      // the same load in stage W
    input logic [4:0] load_rd,
    input logic [63:0] load_data,

    output logic port_taken,
    output logic divide_finished, // the division was abandoned or its result is ready for issue

    output logic integer_valid,   // F2 or F4 result for an x register
    output logic [4:0] integer_rd,
    output logic [31:0] integer_result, // zero without integer_valid
    output logic [4:0] raised,   // fflags to set, NV DZ OF UF NX
    output logic written,        // an f register is written this cycle
    output logic idle            // no instruction was in flight after stage Y in the previous cycle
);
    typedef struct packed {
        logic sign;
        logic [12:0] exponent;
        logic [52:0] mantissa;
        float_class_t description;
    } operand_t;

    // ---- Results that write f registers this cycle ----
    logic write_valid;
    logic [4:0] write_rd;
    logic [63:0] write_data;
    float_facts_t write_facts;
    logic next_write_valid; // the same for the next cycle
    logic [4:0] next_write_rd;

    // ---- Register reads with bypass ----
    typedef struct packed {
        float_facts_t facts; // float_facts(value)
        logic [63:0] value;
    } float_register_t;
    float_register_t read_data [4];
    logic [4:0] next_read_address [4];
    logic [3:0] from_result;
    logic [3:0] from_load;
    float_register_t operands [4];
    assign next_read_address[0] = x_rs1;
    assign next_read_address[1] = x_rs2;
    assign next_read_address[2] = y_rs3;
    assign next_read_address[3] = x_store_rs2;
    logic [4:0] register_write_address [2];
    float_register_t register_write_data [2];
    float_register_t loaded;
    assign register_write_address[0] = load_rd;
    assign register_write_address[1] = write_rd;
    assign loaded = {float_facts(load_data), load_data};
    assign register_write_data[0] = loaded;
    assign register_write_data[1] = {write_facts, write_data};
    tandem_regfile #(.WIDTH($bits(float_register_t)), .READ_PORTS(4)) registers (
        .clk(clk), .write({write_valid, load_write}), .write_address(register_write_address),
        .write_data(register_write_data), .next_address(next_read_address), .read_data(read_data)
    );
    always_ff @(posedge clk) begin
        for (int port = 0; port < 4; port++) begin
            from_result[port] <= next_write_valid && next_write_rd == next_read_address[port];
            from_load[port] <= y_load && y_load_rd == next_read_address[port];
        end
        // Port 2 looks one stage later, where the load may belong to the same
        // issue group. A younger load must not feed the older addend.
        if (!y_load_older) begin
            from_load[2] <= 1'b0;
        end
    end
    always_comb begin
        for (int port = 0; port < 4; port++) begin
            if (from_result[port]) begin
                operands[port] = {write_facts, write_data};
            end
            else if (from_load[port]) begin
                operands[port] = loaded;
            end
            else begin
                operands[port] = read_data[port];
            end
        end
    end
    assign y_store_data = operands[3].value;

    // ---- Unpacked operands a and b at the end of Y; fpu_fma unpacks c in F1 ----
    operand_t a_next;
    operand_t b_next;
    operand_t a;
    operand_t b;
    logic f1_present;
    logic f1_misc;
    logic f1_divide;
    logic f1_float_result;
    logic [4:0] f1_rd;
    fp_control_t f1_control;
    logic [63:0] f1_raw_a;
    logic [63:0] f1_raw_b;
    logic [31:0] f1_integer;
    fpu_unpack unpack_a (
        .value(operands[0].value), .facts(operands[0].facts), .is_double(y_control.double_format), .sign(a_next.sign),
        .exponent(a_next.exponent), .mantissa(a_next.mantissa), .description(a_next.description)
    );
    fpu_unpack unpack_b (
        .value(operands[1].value), .facts(operands[1].facts), .is_double(y_control.double_format), .sign(b_next.sign),
        .exponent(b_next.exponent), .mantissa(b_next.mantissa), .description(b_next.description)
    );
    logic a_nan;
    logic a_signaling;
    logic a_infinity;
    logic a_zero;
    logic b_nan;
    logic b_signaling;
    logic b_infinity;
    logic b_zero;
    assign a_nan = float_nan(a.description);
    assign a_signaling = float_signaling(a.description);
    assign a_infinity = float_infinity(a.description);
    assign a_zero = float_zero(a.description);
    assign b_nan = float_nan(b.description);
    assign b_signaling = float_signaling(b.description);
    assign b_infinity = float_infinity(b.description);
    assign b_zero = float_zero(b.description);
    always_ff @(posedge clk) begin
        a <= a_next;
        b <= b_next;
        if (y_control.op inside {FP_ADD, FP_SUB}) begin
            b.mantissa <= {1'b1, 52'b0}; // a sum multiplies a by one
        end
        f1_misc <= y_misc;
        f1_divide <= y_divide;
        f1_float_result <= y_float_result;
        f1_rd <= y_rd;
        f1_control <= y_control;
        f1_raw_a <= operands[0].value;
        f1_raw_b <= operands[1].value;
        f1_integer <= y_integer;
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f1_present <= 1'b0;
        end
        else begin
            f1_present <= y_valid;
        end
    end

    // ---- Divider; its result enters fpu_fma in a cycle without an instruction in F1 ----
    // It would write in the same cycle as a short operation that is in R.
    logic divide_start;
    logic divide_busy;
    logic divide_done;
    logic divide_inject;
    logic divide_double;
    logic [2:0] divide_rounding;
    logic divide_sign;
    logic signed [12:0] divide_exponent;
    logic [55:0] divide_mantissa;
    logic divide_special;
    logic [63:0] divide_result;
    logic [4:0] divide_flags;
    logic unused_divider_ready;
    logic [4:0] divide_rd;
    logic f1_fused; // F1 holds an fpu_fma instruction
    assign f1_fused = f1_present && !f1_misc && !f1_divide;
    assign divide_start = f1_present && f1_divide && !f1_kill;
    assign divide_inject = divide_done && !f1_fused && !r_short;
    fpu_divider divider (
        .clk(clk), .n_rst(n_rst), .start(divide_start), .ready(unused_divider_ready),
        .square_root(f1_control.op == FP_SQRT), .double_format(f1_control.double_format),
        .rounding(f1_control.rounding), .rd(f1_rd),
        .a_sign(a.sign), .a_exponent(a.exponent), .a_mantissa(a.mantissa),
        .a_nan(a_nan), .a_signaling(a_signaling), .a_infinity(a_infinity), .a_zero(a_zero),
        .b_sign(b.sign), .b_exponent(b.exponent), .b_mantissa(b.mantissa),
        .b_nan(b_nan), .b_signaling(b_signaling), .b_infinity(b_infinity), .b_zero(b_zero),
        .done(divide_done), .taken(divide_inject), .done_rd(divide_rd), .done_double(divide_double),
        .done_rounding(divide_rounding), .done_sign(divide_sign), .done_exponent(divide_exponent),
        .done_mantissa(divide_mantissa), .done_special(divide_special), .done_result(divide_result),
        .done_flags(divide_flags)
    );

    // ---- Fused multiply-add ----
    logic [63:0] fused_result;
    logic [4:0] fused_flags;
    logic integer_negative;
    assign integer_negative = !f1_control.is_unsigned && f1_integer[31];
    fpu_fma multiply_add (
        .clk(clk), .valid(f1_fused), .op(f1_control.op), .double_format(f1_control.double_format),
        .rounding(f1_control.rounding),
        .a_sign(a.sign), .a_exponent(a.exponent), .a_mantissa(a.mantissa),
        .a_nan(a_nan), .a_signaling(a_signaling), .a_infinity(a_infinity), .a_zero(a_zero),
        .b_sign(b.sign), .b_exponent(b.exponent), .b_mantissa(b.mantissa),
        .b_nan(b_nan), .b_signaling(b_signaling), .b_infinity(b_infinity), .b_zero(b_zero),
        .c_value(operands[2].value), .c_facts(operands[2].facts),
        .c_double(f1_control.op == FP_CVT_FF ? f1_control.source_double : f1_control.double_format),
        .integer_negative(integer_negative),
        .integer_magnitude((f1_integer ^ {32{integer_negative}}) + 32'(integer_negative)),
        .inject_valid(divide_inject), .inject_double(divide_double), .inject_rounding(divide_rounding),
        .inject_sign(divide_sign), .inject_exponent(divide_exponent), .inject_mantissa(divide_mantissa),
        .inject_special(divide_special), .inject_result(divide_result), .inject_flags(divide_flags),
        .result(fused_result), .flags(fused_flags)
    );

    logic [6:2] later_valid;
    logic divide_killed;
    logic later_divide; // F2 holds a division's result
    logic [4:0] later_rd [6:2];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            later_valid <= '0;
            later_divide <= 1'b0;
            divide_busy <= 1'b0;
            divide_killed <= 1'b0;
        end
        else begin
            divide_killed <= f1_present && f1_divide && f1_kill;
            later_valid <= {later_valid[5:2], (f1_fused && !f1_kill) || divide_inject};
            later_divide <= divide_inject;
            if (divide_start) begin
                divide_busy <= 1'b1;
            end
            else if (divide_inject) begin
                divide_busy <= 1'b0;
            end
        end
    end
    always_ff @(posedge clk) begin
        later_rd[2] <= divide_inject ? divide_rd : f1_rd;
        for (int k = 3; k <= 6; k++) begin
            later_rd[k] <= later_rd[k-1];
        end
    end
    assign divide_finished = later_divide || divide_killed;
    // What issues now writes from F3 when the instruction in Y does from F6.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            port_taken <= 1'b0;
        end
        else begin
            port_taken <= x_fused;
        end
    end

    // ---- Short operations ----
    logic [63:0] misc_float;
    logic misc_boxed;
    logic [4:0] misc_flags;
    logic f2_misc;
    logic f3_misc;
    // Issue reserves lane 1's write port only for a destination other than x0.
    // A result for x0 drives neither integer_rd nor integer_result, which
    // another instruction's result may use in the same cycle.
    logic f2_float_result;
    logic f3_float_result;
    logic f2_convert;
    logic f3_convert;
    logic f4_convert;
    logic [4:0] f4_rd;
    logic [31:0] first_integer;
    logic [31:0] converted;
    logic [31:0] f4_converted;
    logic [4:0] f2_rd;
    logic [4:0] f3_rd;
    fpu_misc misc (
        .clk(clk), .op(f1_control.op), .double_format(f1_control.double_format),
        .is_unsigned(f1_control.is_unsigned), .rounding(f1_control.rounding),
        .a(f1_raw_a), .b(f1_raw_b), .integer_a(f1_integer), .a_sign(a.sign),
        .a_exponent(a.exponent), .a_mantissa(a.mantissa), .a_nan(a_nan), .a_signaling(a_signaling),
        .a_infinity(a_infinity), .a_zero(a_zero), .b_sign(b.sign), .b_exponent(b.exponent),
        .b_mantissa(b.mantissa), .b_nan(b_nan), .b_signaling(b_signaling),
        .b_zero(b_zero), .float_result(misc_float), .float_boxed(misc_boxed), .first_integer(first_integer), .converted(converted), .flags(misc_flags)
    );
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f2_misc <= 1'b0;
            f3_misc <= 1'b0;
            f4_convert <= 1'b0;
        end
        else begin
            f2_misc <= f1_present && f1_misc && !f1_kill;
            f3_misc <= f2_misc;
            f4_convert <= f3_misc && f3_convert && f3_rd != '0;
        end
    end
    always_ff @(posedge clk) begin
        f2_rd <= f1_rd;
        f3_rd <= f2_rd;
        f2_float_result <= f1_float_result;
        f3_float_result <= f2_float_result;
        f2_convert <= f1_control.op == FP_CVT_IF;
        f3_convert <= f2_convert;
        f4_rd <= f3_rd;
        f4_converted <= f3_misc && f3_convert && f3_rd != '0 ? converted : '0;
    end
    logic f2_integer;
    assign f2_integer = f2_misc && !f2_float_result && !f2_convert && f2_rd != '0;
    assign integer_valid = f2_integer || f4_convert;
    assign integer_rd = f4_convert ? f4_rd : f2_rd;
    assign integer_result = f4_converted | ({32{f2_integer}} & first_integer);

    // ---- Write-back ----
    // A double-precision result of fpu_fma never has an upper half of all ones:
    // its only NaN is the canonical one. A moved or sign-injected NaN may.
    logic [6:2] later_double;
    always_ff @(posedge clk) begin
        later_double <= {later_double[5:2], divide_inject ? divide_double : f1_control.double_format};
    end
    always_comb begin
        if (misc_writes) begin
            write_facts = float_facts(misc_float);
            write_facts.boxed = misc_boxed;
        end
        else begin
            write_facts = float_facts(fused_result);
            write_facts.boxed = !later_double[6];
        end
    end
    logic misc_writes;
    assign misc_writes = f3_misc && f3_float_result;
    assign write_valid = later_valid[6] || misc_writes;
    assign written = write_valid || load_write;
    assign write_rd = misc_writes ? f3_rd : later_rd[6];
    assign write_data = misc_writes ? misc_float : fused_result;
    assign next_write_valid = later_valid[5] || (f2_misc && f2_float_result);
    assign next_write_rd = f2_misc && f2_float_result ? f2_rd : later_rd[5];

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            raised <= '0;
        end
        else begin
            raised <= ({5{later_valid[6]}} & fused_flags) | ({5{f3_misc}} & misc_flags);
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            idle <= 1'b1;
        end
        else begin
            idle <= !f1_present && later_valid == '0 && !f2_misc && !f3_misc && !f4_convert && !divide_busy &&
                raised == '0;
        end
    end
endmodule
