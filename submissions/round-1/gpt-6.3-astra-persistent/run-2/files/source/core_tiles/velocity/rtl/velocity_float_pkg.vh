`ifndef VELOCITY_FLOAT_PKG_VH
`define VELOCITY_FLOAT_PKG_VH

package velocity_float_pkg;
    typedef logic [63:0] float_t;
    localparam logic [4:0] FADD = 0;
    localparam logic [4:0] FSUB = 1;
    localparam logic [4:0] FMUL = 2;
    localparam logic [4:0] FDIV = 3;
    localparam logic [4:0] FSQRT = 11;

    // The OP-FP opcode has bit 4 set. Fused operations use this
    // function field for rs3 and always leave bit 4 clear.
    function automatic logic iterative_arithmetic(input logic [31:0] insn);
        return insn[4] && (insn[31:27] inside {FDIV, FSQRT});
    endfunction

    // Only fused instructions and the first three OP-FP functions
    // have a three-cycle single-precision path. The register file
    // tests the format before the arithmetic unit sees its operands.
    function automatic logic short_arithmetic(input logic [31:0] insn);
        return !insn[25] && (!insn[4] || insn[31:27] inside {FADD, FSUB, FMUL});
    endfunction

    typedef logic [52:0] significand_t;
    // Covers products of two smallest subnormals through twice the largest
    // finite exponent. A normalized significand has its units bit at 52.
    typedef logic signed [12:0] exponent_t;
    typedef logic [4:0] flags_t;
    localparam flags_t NV = 5'b10000;
    localparam flags_t DZ = 5'b01000;
    localparam logic [2:0] RNE = 0;
    localparam logic [2:0] RTZ = 1;
    localparam logic [2:0] RDN = 2;
    localparam logic [2:0] RUP = 3;
    localparam logic [2:0] RMM = 4;
    localparam float_t SINGLE_NAN = 64'hffff_ffff_7fc0_0000;
    localparam float_t DOUBLE_NAN = 64'h7ff8_0000_0000_0000;

    // Fields of an unboxed binary32 operand, with the exponent bias intact.
    typedef struct packed {
        logic sign;
        logic [7:0] exponent;
        logic [22:0] fraction;
    } binary32_t;

    typedef struct packed {
        logic sign;
        logic zero;
        logic inf;
        logic nan;
        logic signaling;
        exponent_t exp;
        significand_t sig;
    } number_t;

    typedef enum logic [2:0] {
        FINITE, INFINITY_VALUE, ZERO_VALUE, QUIET_NAN, INVALID_INT
    } special_t;

    typedef struct packed {
        logic [4:0] rd;
        logic [2:0] rm; // resolved rounding mode
        logic wide; // double-precision output
        logic to_int;
        logic unsigned_int;
        special_t special;
        logic sign;
        logic invalid;
        logic div_zero;
    } control_t;

    typedef struct packed {
        control_t op;
        logic sign;
        exponent_t exp;
        logic [55:0] fraction; // normalized, units at bit 55, jammed low bit
    } normalized_t;

    // Produce the significand, guard and round bits in whole digits.
    // Extra low bits contribute to sticky in velocity_root_divide.
    function automatic logic [4:0] divide_steps(input logic wide, input logic radix8);
        if (radix8) begin
            return wide ? 5'd19 : 5'd9; // ceil(55/3) or ceil(26/3)
        end
        return wide ? 5'd28 : 5'd13; // ceil(55/2) or ceil(26/2)
    endfunction

    // A malformed NaN box reads as the canonical quiet NaN for computation.
    // Stores and FMV.X.W instead transfer the unmodified payload bits.
    function automatic float_t unbox(input float_t bits, input logic wide);
        return wide || (&bits[63:32]) ? bits : SINGLE_NAN;
    endfunction

    function automatic float_t canonical(input logic wide);
        return wide ? DOUBLE_NAN : SINGLE_NAN;
    endfunction

    function automatic float_t infinity(input logic wide, input logic sign);
        return wide ? {sign, 11'h7ff, 52'b0} : {32'hffff_ffff, sign, 8'hff, 23'b0};
    endfunction

    function automatic float_t zero(input logic wide, input logic sign);
        return wide ? {sign, 63'd0} : {32'hffff_ffff, sign, 31'd0};
    endfunction

    function automatic number_t unpack_value(input float_t bits, input logic wide);
        number_t n;
        logic [10:0] field;
        logic maximum;
        logic [51:0] mantissa;
        float_t v;
        v = unbox(bits, wide);
        field = wide ? v[62:52] : {3'b0, v[30:23]};
        maximum = wide ? &field : &field[7:0];
        mantissa = wide ? v[51:0] : {v[22:0], 29'd0};
        n.sign = wide ? v[63] : v[31];
        n.zero = field == 0 && mantissa == 0;
        n.inf = maximum && mantissa == 0;
        n.nan = maximum && mantissa != 0;
        n.signaling = n.nan && !mantissa[51];
        // Exponent field zero uses the minimum normal exponent, with
        // an explicit zero in place of the normal significand's hidden one.
        n.exp = (field == 0 ? 13'sd1 : $signed({2'b0, field})) - (wide ? 13'sd1023 : 13'sd127);
        n.sig = {field != 0, mantissa};
        return n;
    endfunction

    // Locate the leading one hierarchically. A zero input shifts out in full.
    function automatic logic [2:0] leading8(input logic [7:0] x);
        logic [2:0] pos;
        pos = 0;
        for (int bit_id = 0; bit_id < 8; bit_id++) begin
            if (x[bit_id]) begin
                pos = 3'(7 - bit_id);
            end
        end
        return pos;
    endfunction

    function automatic logic [5:0] leading56(input logic [55:0] x);
        logic [5:0] pos;
        pos = 56;
        for (int byte_id = 0; byte_id < 7; byte_id++) begin
            if (|x[8*byte_id +: 8]) begin
                pos = {3'(6 - byte_id), leading8(x[8*byte_id +: 8])};
            end
        end
        return pos;
    endfunction

    function automatic logic increment(
        input logic [2:0] mode,
        input logic sign,
        input logic last,
        input logic guard_bit,
        input logic sticky
    );
        case (mode)
            RNE: begin
                return guard_bit && (last || sticky);
            end

            RDN: begin
                return sign && (guard_bit || sticky);
            end

            RUP: begin
                return !sign && (guard_bit || sticky);
            end

            RMM: begin
                return guard_bit;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction
endpackage
`endif
