`include "velocity_float_pkg.vh"

// Combinational moves, sign injection, min/max, comparisons and FCLASS.
// Inputs are raw register bits. FP results include the NaN box. Separate
// integer writeback keeps the min/max selection off the GPR bypass.
module velocity_float_fast (
    input logic [31:0] insn,
    input logic [31:0] operand,
    input logic [63:0] a,
    input logic [63:0] b,
    output logic [63:0] result,
    output logic [31:0] integer_result,
    output logic [4:0] flags
);
    import velocity_float_pkg::*;
    typedef struct packed {
        logic sign;
        logic zero;
        logic normal;
        logic subnormal;
        logic inf;
        logic nan;
        logic signaling;
    } class_t;

    // Classify both raw encodings in parallel. A malformed single box
    // overrides every category and supplies the positive canonical qNaN.
    function automatic class_t classify(input float_t bits, input logic wide);
        class_t kind;
        logic valid_box;
        logic maximum;
        logic minimum;
        logic empty_fraction;
        logic quiet;
        valid_box = wide || &bits[63:32];
        maximum = wide ? &bits[62:52] : &bits[30:23];
        minimum = wide ? !(|bits[62:52]) : !(|bits[30:23]);
        empty_fraction = wide ? !(|bits[51:0]) : !(|bits[22:0]);
        quiet = wide ? bits[51] : bits[22];
        kind.sign = valid_box && (wide ? bits[63] : bits[31]);
        kind.zero = valid_box && minimum && empty_fraction;
        kind.normal = valid_box && !minimum && !maximum;
        kind.subnormal = valid_box && minimum && !empty_fraction;
        kind.inf = valid_box && maximum && empty_fraction;
        kind.nan = !valid_box || (maximum && !empty_fraction);
        kind.signaling = valid_box && maximum && !empty_fraction && !quiet;
        return kind;
    endfunction

    logic wide;
    float_t av;
    float_t bv;
    class_t x;
    class_t y;
    logic [62:0] ax;
    logic [62:0] ay;
    logic both_zero;
    logic less;
    logic equal;
    logic nan;
    logic signaling;
    logic inject;
    logic [9:0] classes;
    logic compare_value;

    assign wide = insn[25];
    assign av = unbox(a, wide);
    assign bv = unbox(b, wide);
    assign x = classify(a, wide);
    assign y = classify(b, wide);
    // For like-signed boxed singles, bits 62:31 are equal. The same
    // magnitude comparator works for both formats. A malformed box is
    // a NaN, which overrides this comparison in every consumer.
    assign ax = a[62:0];
    assign ay = b[62:0];
    assign both_zero = x.zero && y.zero;
    assign equal = a == b || both_zero;
    // MIN and MAX order -0 below +0. Comparisons treat the two as equal.
    assign less = (x.sign && !y.sign) || (x.sign && ax > ay) || (!y.sign && ax < ay);
    assign nan = x.nan || y.nan;
    assign signaling = x.signaling || y.signaling;

    always_comb begin
        case (insn[13:12])
            1: begin
                inject = !y.sign;
                compare_value = less && !both_zero;
            end

            2: begin
                inject = x.sign ^ y.sign;
                compare_value = equal;
            end

            default: begin
                inject = y.sign;
                compare_value = less || equal;
            end
        endcase
    end

    assign classes[0] = x.inf && x.sign;
    assign classes[1] = x.normal && x.sign;
    assign classes[2] = x.subnormal && x.sign;
    assign classes[3] = x.zero && x.sign;
    assign classes[4] = x.zero && !x.sign;
    assign classes[5] = x.subnormal && !x.sign;
    assign classes[6] = x.normal && !x.sign;
    assign classes[7] = x.inf && !x.sign;
    assign classes[8] = x.signaling;
    assign classes[9] = x.nan && !x.signaling;

    // FMV.X.W transfers the raw low word even for a malformed box.
    always_comb begin
        integer_result = insn[12] ? {22'd0, classes} : a[31:0];
        if (insn[31:27] == 5'b10100) begin
            integer_result = {31'd0, compare_value && !nan};
        end
    end

    always_comb begin
        flags = 0;
        result = {32'hffff_ffff, operand}; // FMV.W.X
        case (insn[31:27])
            5'b00100: begin // FSGNJ, FSGNJN and FSGNJX
                result = wide ? {inject, av[62:0]} : {32'hffff_ffff, inject, av[30:0]};
            end

            5'b00101: begin // FMIN and FMAX prefer the numeric operand.
                flags[4] = signaling;
                if (x.nan && y.nan) begin
                    result = canonical(wide);
                end
                else if (x.nan) begin
                    result = bv;
                end
                else if (y.nan || (less ^ insn[12])) begin
                    result = av;
                end
                else begin
                    result = bv;
                end
            end

            5'b10100: begin // FEQ is quiet. FLT and FLE signal on any NaN.
                flags[4] = signaling || (nan && !insn[13]);
            end

            default: begin
            end
        endcase
    end
endmodule
