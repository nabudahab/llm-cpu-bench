`ifndef PHOENIX_FPU_PKG_VH
`define PHOENIX_FPU_PKG_VH
`include "phoenix_pkg.vh"

// Shared IEEE-754 single/double unpack, classification and exact RISC-V
// rounding helpers (tininess detected after rounding).
package phoenix_fpu_pkg;
    import phoenix_pkg::*;

    typedef struct packed {
        logic               sign;
        logic signed [13:0] exp;      // Unbiased exponent (normalized for subnormals too)
        logic [52:0]        mant;     // Normalized 53-bit significand (bit 52 == 1 for finite nonzero)
        logic               is_zero;
        logic               is_sub;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
        logic               is_qnan;
        logic [63:0]        raw_norm; // Raw 64b (double) or NaN-boxed 32b (single, unboxed -> qNaN)
    } fp_unpacked_t;

    typedef struct packed {
        logic [63:0] data;
        logic [4:0]  fflags;
    } fp_result_t;

    typedef struct packed {
        logic               sign;
        logic signed [13:0] exp_base;
        logic [51:0]        frac52;
        logic [5:0]         sub_lz;
        logic               is_zero;
        logic               is_sub;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
        logic               is_qnan;
        logic [63:0]        raw_norm;
    } fp_preunpack_t;

    // Count leading zeros of a 52-bit fraction (returns 0..52) using 13
    // parallel 4-bit nibble encoders (3 LUT levels).
    function automatic logic [5:0] lzc52(input logic [51:0] v);
        logic [12:0] nz;
        logic [1:0]  nlz [0:12];
        logic [3:0]  nib;
        logic [3:0]  top_n;

        for (int k = 0; k < 13; k++) begin
            nib   = v[4*k +: 4];
            nz[k] = |nib;
            if (nib[3]) begin
                nlz[k] = 2'd0;
            end
            else if (nib[2]) begin
                nlz[k] = 2'd1;
            end
            else if (nib[1]) begin
                nlz[k] = 2'd2;
            end
            else begin
                nlz[k] = 2'd3;
            end
        end

        if (nz == 13'd0) begin
            return 6'd52;
        end
        top_n = 4'd0;
        for (int k = 0; k < 13; k++) begin
            if (nz[k]) begin
                top_n = 4'(k);
            end
        end
        return {4'(4'd12 - top_n), nlz[top_n]};
    endfunction

    // Stage-0a unpack: NaN-box check, classification, and subnormal CLZ
    // (without the 53-bit normalizing barrel shift).
    function automatic fp_preunpack_t fp_preunpack(input logic [63:0] raw, input logic is_double);
        fp_preunpack_t p;
        p = '0;
        if (is_double) begin
            logic [10:0] e;
            logic [51:0] f;
            p.raw_norm = raw;
            p.sign     = raw[63];
            e          = raw[62:52];
            f          = raw[51:0];
            p.frac52   = f;
            p.is_zero  = (e == 11'd0) && (f == 52'd0);
            p.is_sub   = (e == 11'd0) && (f != 52'd0);
            p.is_inf   = (e == 11'h7ff) && (f == 52'd0);
            p.is_nan   = (e == 11'h7ff) && (f != 52'd0);
            p.is_snan  = p.is_nan && !f[51];
            p.is_qnan  = p.is_nan && f[51];
            p.sub_lz   = lzc52(f);
            if (p.is_sub) begin
                p.exp_base = -14'sd1022;
            end
            else if (p.is_zero) begin
                p.exp_base = -14'sd1023;
            end
            else begin
                p.exp_base = 14'($signed({3'b0, e})) - 14'sd1023;
            end
        end
        else begin
            logic        boxed;
            logic [31:0] r32;
            logic [7:0]  e;
            logic [22:0] f;
            boxed      = (raw[63:32] == 32'hffff_ffff);
            r32        = boxed ? raw[31:0] : CANON_QNAN_S;
            p.raw_norm = {32'hffff_ffff, r32};
            p.sign     = r32[31];
            e          = r32[30:23];
            f          = r32[22:0];
            p.frac52   = {f, 29'b0};
            p.is_zero  = (e == 8'd0) && (f == 23'd0);
            p.is_sub   = (e == 8'd0) && (f != 23'd0);
            p.is_inf   = (e == 8'hff) && (f == 23'd0);
            p.is_nan   = (e == 8'hff) && (f != 23'd0);
            p.is_snan  = p.is_nan && !f[22];
            p.is_qnan  = p.is_nan && f[22];
            p.sub_lz   = lzc52({f, 29'b0});
            if (p.is_sub) begin
                p.exp_base = -14'sd126;
            end
            else if (p.is_zero) begin
                p.exp_base = -14'sd127;
            end
            else begin
                p.exp_base = 14'($signed({6'b0, e})) - 14'sd127;
            end
        end
        return p;
    endfunction

    // Stage-0b unpack: apply subnormal normalizing shift and build fp_unpacked_t.
    function automatic fp_unpacked_t fp_finish_unpack(input fp_preunpack_t p);
        fp_unpacked_t u;
        u          = '0;
        u.sign     = p.sign;
        u.is_zero  = p.is_zero;
        u.is_sub   = p.is_sub;
        u.is_inf   = p.is_inf;
        u.is_nan   = p.is_nan;
        u.is_snan  = p.is_snan;
        u.is_qnan  = p.is_qnan;
        u.raw_norm = p.raw_norm;
        if (p.is_sub) begin
            u.exp  = p.exp_base - 14'($signed({8'b0, p.sub_lz})) - 14'sd1;
            u.mant = {1'b0, p.frac52} << (p.sub_lz + 6'd1);
        end
        else if (p.is_zero) begin
            u.exp  = p.exp_base;
            u.mant = 53'd0;
        end
        else begin
            u.exp  = p.exp_base;
            u.mant = {1'b1, p.frac52};
        end
        return u;
    endfunction

    // Unpack a 64-bit FP register into normalized double-width representation.
    // Single-precision inputs are NaN-box checked and normalized to bit 52.
    function automatic fp_unpacked_t fp_unpack(input logic [63:0] raw, input logic is_double);
        return fp_finish_unpack(fp_preunpack(raw, is_double));
    endfunction

    function automatic logic ieee_round_inc(
        input logic [2:0] rm,
        input logic       sign,
        input logic       lsb,
        input logic       guard,
        input logic       round_bit,
        input logic       sticky
    );
        logic any_rem;
        any_rem = guard | round_bit | sticky;
        case (rm)
            3'b000: return guard && (round_bit || sticky || lsb); // RNE
            3'b001: return 1'b0;                                  // RTZ
            3'b010: return sign && any_rem;                       // RDN
            3'b011: return !sign && any_rem;                      // RUP
            3'b100: return guard;                                 // RMM
            default: return 1'b0;
        endcase
    endfunction

    // Round and pack a normalized nonzero significand:
    //   sig[54] == 1 (implicit 1 bit), sig[53:2] == 52 fraction bits (D) or
    //   sig[53:31] == 23 fraction bits (S), sig[1:0] + sticky_in == extra bits.
    // Implements RISC-V tininess detection AFTER rounding.
    function automatic fp_result_t fp_round_pack(
        input logic               is_double,
        input logic [2:0]         rm,
        input logic               sign,
        input logic signed [13:0] exp_in,
        input logic [54:0]        sig,
        input logic               sticky_in
    );
        fp_result_t res;
        logic signed [13:0] emin;
        logic signed [13:0] emax;
        logic signed [13:0] bias;
        logic signed [13:0] exp_r;

        res  = '0;
        emin = is_double ? -14'sd1022 : -14'sd126;
        emax = is_double ?  14'sd1023 :  14'sd127;
        bias = is_double ?  14'sd1023 :  14'sd127;

        if (exp_in >= emin) begin
            // Normal range
            logic lsb, guard, rbit, stky, inc, inexact;
            logic [53:0] mant_r;
            if (is_double) begin
                lsb   = sig[2];
                guard = sig[1];
                rbit  = sig[0];
                stky  = sticky_in;
                inc   = ieee_round_inc(rm, sign, lsb, guard, rbit, stky);
                inexact = guard | rbit | stky;
                mant_r  = {1'b0, sig[54:2]} + {53'b0, inc};
                if (mant_r[53]) begin
                    exp_r  = exp_in + 14'sd1;
                    mant_r = {1'b0, mant_r[53:1]};
                end
                else begin
                    exp_r = exp_in;
                end
            end
            else begin
                lsb   = sig[31];
                guard = sig[30];
                rbit  = sig[29];
                stky  = (|sig[28:0]) | sticky_in;
                inc   = ieee_round_inc(rm, sign, lsb, guard, rbit, stky);
                inexact = guard | rbit | stky;
                mant_r  = {30'b0, sig[54:31]} + {53'b0, inc};
                if (mant_r[24]) begin
                    exp_r  = exp_in + 14'sd1;
                    mant_r = {1'b0, mant_r[53:1]};
                end
                else begin
                    exp_r = exp_in;
                end
            end

            if (exp_r > emax) begin
                logic max_fin;
                res.fflags[FFLAG_OF] = 1'b1;
                res.fflags[FFLAG_NX] = 1'b1;
                max_fin = (rm == 3'b001) || (rm == 3'b010 && !sign) || (rm == 3'b011 && sign);
                if (is_double) begin
                    res.data = max_fin ? {sign, 11'h7fe, 52'hffff_ffff_ffff_f}
                                       : {sign, 11'h7ff, 52'd0};
                end
                else begin
                    res.data = {32'hffff_ffff, max_fin ? {sign, 8'hfe, 23'h7f_ffff}
                                                       : {sign, 8'hff, 23'd0}};
                end
            end
            else begin
                logic signed [13:0] e_biased;
                e_biased = exp_r + bias;
                res.fflags[FFLAG_NX] = inexact;
                if (is_double) begin
                    res.data = {sign, e_biased[10:0], mant_r[51:0]};
                end
                else begin
                    res.data = {32'hffff_ffff, sign, e_biased[7:0], mant_r[22:0]};
                end
            end
        end
        else begin
            // Subnormal / underflow range: shift right by (emin - exp_in).
            logic signed [13:0] shift_s;
            logic [6:0]         shift_amt;
            logic [54:0]        shifted;
            logic               lost_bits;
            logic               lsb, guard, rbit, stky, inc, inexact;
            logic               unbounded_reaches_normal;

            shift_s   = emin - exp_in;
            shift_amt = (shift_s >= 14'sd56) ? 7'd56 : shift_s[6:0];

            // Compute shifted significand and sticky in parallel via 6-stage logarithmic shifter
            // (avoids 55-bit (1<<sh)-1 subtractor CARRY4 chain).
            if (shift_amt >= 7'd55) begin
                shifted   = 55'd0;
                lost_bits = (|sig) | sticky_in;
            end
            else begin
                logic [54:0] v;
                logic        s;
                v = sig;
                s = sticky_in;
                if (shift_amt[0]) begin s |= v[0];       v = {1'b0,  v[54:1]};  end
                if (shift_amt[1]) begin s |= |v[1:0];    v = {2'b0,  v[54:2]};  end
                if (shift_amt[2]) begin s |= |v[3:0];    v = {4'b0,  v[54:4]};  end
                if (shift_amt[3]) begin s |= |v[7:0];    v = {8'b0,  v[54:8]};  end
                if (shift_amt[4]) begin s |= |v[15:0];   v = {16'b0, v[54:16]}; end
                if (shift_amt[5]) begin s |= |v[31:0];   v = {32'b0, v[54:32]}; end
                shifted   = v;
                lost_bits = s;
            end

            // Check tininess AFTER rounding (only possible to escape tininess when exp_in == emin - 1).
            if (exp_in == emin - 14'sd1) begin
                if (is_double) begin
                    logic u_inc;
                    u_inc = ieee_round_inc(rm, sign, sig[2], sig[1], sig[0], sticky_in);
                    unbounded_reaches_normal = (&sig[54:2]) && u_inc;
                end
                else begin
                    logic u_inc;
                    u_inc = ieee_round_inc(rm, sign, sig[31], sig[30], sig[29], (|sig[28:0]) | sticky_in);
                    unbounded_reaches_normal = (&sig[54:31]) && u_inc;
                end
            end
            else begin
                unbounded_reaches_normal = 1'b0;
            end

            if (is_double) begin
                logic [52:0] sub_r;
                lsb     = shifted[2];
                guard   = shifted[1];
                rbit    = shifted[0];
                stky    = lost_bits;
                inc     = ieee_round_inc(rm, sign, lsb, guard, rbit, stky);
                inexact = guard | rbit | stky;
                sub_r   = {1'b0, shifted[53:2]} + {52'b0, inc};
                if (sub_r[52]) begin
                    res.data = {sign, 11'd1, 52'd0};
                end
                else begin
                    res.data = {sign, 11'd0, sub_r[51:0]};
                end
                res.fflags[FFLAG_NX] = inexact;
                res.fflags[FFLAG_UF] = inexact && !unbounded_reaches_normal;
            end
            else begin
                logic [23:0] sub_r;
                lsb     = shifted[31];
                guard   = shifted[30];
                rbit    = shifted[29];
                stky    = (|shifted[28:0]) | lost_bits;
                inc     = ieee_round_inc(rm, sign, lsb, guard, rbit, stky);
                inexact = guard | rbit | stky;
                sub_r   = {1'b0, shifted[53:31]} + {23'b0, inc};
                if (sub_r[23]) begin
                    res.data = {32'hffff_ffff, sign, 8'd1, 23'd0};
                end
                else begin
                    res.data = {32'hffff_ffff, sign, 8'd0, sub_r[22:0]};
                end
                res.fflags[FFLAG_NX] = inexact;
                res.fflags[FFLAG_UF] = inexact && !unbounded_reaches_normal;
            end
        end
        return res;
    endfunction
endpackage
`endif
