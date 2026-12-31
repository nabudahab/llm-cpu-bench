`ifndef TANDEM_FPU_PKG_VH
`define TANDEM_FPU_PKG_VH

// Shared types of Tandem's floating-point units. Registers hold IEEE 754
// encodings with single values NaN-boxed in 64 bits. The units compute on
// fp_num_t, which gives both formats double's exponent bias and a 53-bit
// significand, so one datapath serves both and only rounding depends on format.
package fpu_pkg;
    typedef struct packed {
        logic sign;
        logic [12:0] e; // double-bias exponent; a subnormal holds its format's EMIN with m[52] clear
        logic [52:0] m; // significand, integer bit first; single values clear m[28:0]
        logic zero;
        logic inf;
        logic nan;
        logic snan;
    } fp_num_t;

    // A result before rounding. The guard place is g for double and m[28] for
    // single; s collects every bit below it, so m[27:0] and g carry nothing more
    // for a single result.
    typedef struct packed {
        logic sign;
        logic signed [12:0] e; // at least EMIN of the target format
        logic [52:0] m; // m[52] is clear only for a subnormal at EMIN, or for zero
        logic g;
        logic s;
        logic not_tiny; // m[52] is clear, but rounding with unbounded exponent range reaches the normal range
        logic inf; // the exact result is infinite
        logic nan; // the result is the canonical NaN
        logic nv; // invalid operation
        logic dz; // division by zero
    } fp_raw_t;

    typedef enum logic [2:0] {
        RNE = 3'd0,
        RTZ = 3'd1,
        RDN = 3'd2,
        RUP = 3'd3,
        RMM = 3'd4
    } fp_round_t;

    typedef enum logic [3:0] {
        FP_ADD,
        FP_SUB,
        FP_MUL,
        FP_CVT_FP, // between single and double
        FP_CVT_INT, // integer to floating point
        FP_SGNJ,
        FP_MINMAX,
        FP_MV_X, // integer register to single
        FP_CMP, // integer result
        FP_CLASS, // integer result, and FMV.X.W
        FP_TO_INT, // integer result one stage later than compare
        FP_MADD, // the long unit executes this and the following
        FP_DIV,
        FP_SQRT
    } fp_op_t;

    localparam logic [12:0] EMIN_D = 13'd1;
    localparam logic [12:0] EMIN_S = 13'd897; // 1 - 127 + 1023
    localparam logic [12:0] EMAX_D = 13'd2046;
    localparam logic [12:0] EMAX_S = 13'd1150; // 254 - 127 + 1023
    localparam logic [63:0] NAN_D = 64'h7ff8000000000000;
    localparam logic [63:0] NAN_S = 64'hffffffff7fc00000;

    function automatic logic [12:0] emin(input logic is_double);
        return is_double ? EMIN_D : EMIN_S;
    endfunction

    // An operand whose class is still spread over partial results, so that a
    // register can divide the decoding between two cycles.
    typedef struct packed {
        logic sign;
        logic [12:0] e; // bit 0 is wrong while exp_zero is set
        logic [52:0] m; // bit 52 is meaningless
        logic exp_zero;
        logic exp_ones;
        logic quiet;
        logic [6:0] unboxed; // any set: a single value without NaN boxing
        logic [9:0] frac; // any set: the fraction is not zero
    } fp_partial_t;

    function automatic fp_partial_t unpack_partial(input logic [63:0] x, input logic is_double);
        fp_partial_t n;
        logic exp_zero;
        exp_zero = is_double ? x[62:52] == '0 : x[30:23] == '0;
        n.exp_zero = exp_zero;
        n.exp_ones = is_double ? &x[62:52] : &x[30:23];
        n.quiet = is_double ? x[51] : x[22];
        for (int i = 0; i < 6; i++) begin
            n.unboxed[i] = !is_double && !(&x[32+5*i+:5]);
        end
        n.unboxed[6] = !is_double && !(&x[63:62]);
        n.frac[3:0] = {|x[22:18], |x[17:12], |x[11:6], |x[5:0]};
        for (int i = 0; i < 5; i++) begin
            n.frac[4+i] = is_double && |x[23+5*i+:5];
        end
        n.frac[9] = is_double && |x[51:48];
        n.sign = is_double ? x[63] : x[31];
        n.m[51:0] = is_double ? x[51:0] : {x[22:0], 29'b0};
        n.m[52] = 1'b1;
        if (is_double) begin
            n.e = {2'b0, x[62:52]};
        end
        else begin
            n.e = 13'd896 + {5'b0, x[30:23]}; // the difference of the biases
        end
        return n;
    endfunction

    function automatic fp_num_t classify(input fp_partial_t x);
        fp_num_t n;
        logic boxed;
        logic frac_zero;
        boxed = x.unboxed == '0;
        frac_zero = x.frac == '0;
        n.sign = x.sign;
        n.e = x.e;
        n.e[0] = x.e[0] || x.exp_zero; // a subnormal number has the exponent of the smallest normal one
        n.m = x.m;
        n.m[52] = !x.exp_zero;
        n.zero = boxed && x.exp_zero && frac_zero;
        n.inf = boxed && x.exp_ones && frac_zero;
        n.nan = !boxed || (x.exp_ones && !frac_zero);
        n.snan = boxed && x.exp_ones && !frac_zero && !x.quiet;
        return n;
    endfunction

    // Decode a register as the given format. A single operand that is not
    // NaN-boxed reads as the canonical quiet NaN.
    function automatic fp_num_t unpack(input logic [63:0] x, input logic is_double);
        return classify(unpack_partial(x, is_double));
    endfunction
endpackage
`endif
