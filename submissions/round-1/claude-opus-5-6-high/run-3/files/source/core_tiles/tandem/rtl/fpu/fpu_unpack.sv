`include "tandem_pkg.vh"

// Splits a register value into sign, exponent and significand in double format,
// and describes it. The exponent is biased by 1023 and at least that of the
// format's smallest normal number; a subnormal significand has bit 52 clear.
// facts is float_facts(value).
module fpu_unpack import tandem_pkg::*; (
    input logic [63:0] value,
    input float_facts_t facts,
    input logic is_double,
    output logic sign,
    output logic [12:0] exponent,
    output logic [52:0] mantissa,
    output float_class_t description
);
    assign description = float_class(value, facts, is_double);
    always_comb begin
        if (is_double) begin
            sign = value[63];
            exponent = {2'b00, value[62:53], value[52] | facts.double_small};
            mantissa = {!facts.double_small, value[51:0]};
        end
        else begin
            sign = value[31] && facts.boxed;
            // 896 + exponent field: 896 = 1023 - 127 has bits 9:7 set.
            exponent = {2'b00, value[30], {3{!value[30]}}, value[29:24], value[23] | facts.single_small};
            mantissa = {!facts.single_small, value[22:0], 29'b0};
        end
    end
endmodule
