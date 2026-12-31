`ifndef NOVA_FPU_FMA_SV
`define NOVA_FPU_FMA_SV
`include "nova_pkg.vh"

// 4-cycle pipelined unified IEEE-754 FMA/FADD/FSUB/FMUL unit for F and D.
// Supports FMADD, FMSUB, FNMSUB, FNMADD, FADD, FSUB, FMUL with exact single
// rounding, NaN-boxing, subnormals, all 5 rounding modes, and tininess-after-rounding.
module nova_fpu_fma (
    input  logic                   clk,
    input  logic                   n_rst,
    input  logic                   flush,
    input  logic                   valid_in,
    input  nova_pkg::nova_fpu_op_t fpu_op,
    input  logic                   fp_double,
    input  logic [2:0]             rm,
    input  logic [63:0]            rs1,
    input  logic [63:0]            rs2,
    input  logic [63:0]            rs3,
    output logic                   valid_out,
    output logic [63:0]            result,
    output logic [4:0]             fflags
);
    import nova_pkg::*;

    function automatic logic round_inc(
        input logic [2:0] mode,
        input logic       sign,
        input logic       lsb,
        input logic       guard,
        input logic       sticky
    );
        case (mode)
            RM_RNE: begin
                return guard && (sticky || lsb);
            end

            RM_RTZ: begin
                return 1'b0;
            end

            RM_RDN: begin
                return sign && (guard || sticky);
            end

            RM_RUP: begin
                return !sign && (guard || sticky);
            end

            RM_RMM: begin
                return guard;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    // Unpack helper: returns normalized 53-bit significand (bit 52 = 1 when nonzero)
    // and signed 13-bit unbiased exponent. Single precision is placed in top 24 bits.
    typedef struct packed {
        logic               sign;
        logic signed [12:0] exp;
        logic [52:0]        sig;
        logic               is_zero;
        logic               is_inf;
        logic               is_nan;
        logic               is_snan;
    } fp_unpacked_t;

    function automatic fp_unpacked_t unpack_fp(input logic [63:0] raw, input logic is_double);
        fp_unpacked_t u;
        u = '0;
        if (is_double) begin
            logic [10:0] e;
            logic [51:0] f;
            logic [5:0]  lz;
            u.sign    = raw[63];
            e         = raw[62:52];
            f         = raw[51:0];
            u.is_zero = (e == 11'd0) && (f == 52'd0);
            u.is_inf  = (e == 11'h7ff) && (f == 52'd0);
            u.is_nan  = (e == 11'h7ff) && (f != 52'd0);
            u.is_snan = u.is_nan && !f[51];
            if (e != 11'd0) begin
                u.exp = {2'b0, e} - 13'sd1023;
                u.sig = {1'b1, f};
            end
            else if (!u.is_zero) begin
                lz = 6'd0;
                for (int i = 0; i < 52; i++) begin
                    if (f[i]) begin
                        lz = 6'(51 - i);
                    end
                end
                u.exp = -13'sd1022 - {7'd0, lz} - 13'sd1;
                u.sig = {1'b0, f} << (lz + 6'd1);
            end
        end
        else begin
            logic [31:0] s;
            logic [7:0]  e;
            logic [22:0] f;
            logic [4:0]  lz;
            s         = (&raw[63:32]) ? raw[31:0] : CANONICAL_QNAN_S;
            u.sign    = s[31];
            e         = s[30:23];
            f         = s[22:0];
            u.is_zero = (e == 8'd0) && (f == 23'd0);
            u.is_inf  = (e == 8'hff) && (f == 23'd0);
            u.is_nan  = (e == 8'hff) && (f != 23'd0);
            u.is_snan = u.is_nan && !f[22];
            if (e != 8'd0) begin
                u.exp = {5'b0, e} - 13'sd127;
                u.sig = {1'b1, f, 29'd0};
            end
            else if (!u.is_zero) begin
                lz = 5'd0;
                for (int i = 0; i < 23; i++) begin
                    if (f[i]) begin
                        lz = 5'(22 - i);
                    end
                end
                u.exp = -13'sd126 - {8'd0, lz} - 13'sd1;
                u.sig = ({1'b0, f, 29'd0}) << (lz + 5'd1);
            end
        end
        return u;
    endfunction

    // =========================================================================
    // Stage 0: Register raw inputs (breaks PRF/bypass from unpack CLZ)
    // =========================================================================
    logic         s0_valid;
    nova_fpu_op_t s0_op;
    logic         s0_double;
    logic [2:0]   s0_rm;
    logic [63:0]  s0_rs1;
    logic [63:0]  s0_rs2;
    logic [63:0]  s0_rs3;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0_valid <= 1'b0;
        end
        else if (flush) begin
            s0_valid <= 1'b0;
        end
        else begin
            s0_valid <= valid_in;
        end
    end

    // Separate payload clock enable from flush so ROB full_flush never fans out to 200+ FMA input FFs.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0_op     <= NFPU_NONE;
            s0_double <= 1'b0;
            s0_rm     <= 3'd0;
            s0_rs1    <= 64'd0;
            s0_rs2    <= 64'd0;
            s0_rs3    <= 64'd0;
        end
        else if (valid_in) begin
            s0_op     <= fpu_op;
            s0_double <= fp_double;
            s0_rm     <= rm;
            s0_rs1    <= rs1;
            s0_rs2    <= rs2;
            s0_rs3    <= rs3;
        end
    end

    // =========================================================================
    // Stage 1: Map FADD/FSUB/FMUL/FMADD/FMSUB/FNMSUB/FNMADD -> (a * b) + c
    // =========================================================================
    fp_unpacked_t u_a;
    fp_unpacked_t u_b;
    fp_unpacked_t u_c;
    logic         s0_p_sign;
    logic         s0_c_sign;
    logic         s0_special;
    logic [63:0]  s0_special_res;
    logic [4:0]   s0_special_flags;
    logic [63:0]  one_val;

    assign one_val = s0_double ? 64'h3ff0_0000_0000_0000 : {32'hffff_ffff, 32'h3f80_0000};

    always_comb begin
        logic        neg_p;
        logic        neg_c;
        logic        p_is_zero;
        logic        p_is_inf;
        logic        p_invalid;
        logic        any_nan;
        logic        any_snan;
        logic [63:0] qnan_val;
        logic        zsign;

        zsign    = 1'b0;
        qnan_val = s0_double ? CANONICAL_QNAN_D : {32'hffff_ffff, CANONICAL_QNAN_S};

        // Select effective operands (a, b, c) and signs.
        neg_p = (s0_op == NFPU_FNMSUB) || (s0_op == NFPU_FNMADD);
        neg_c = (s0_op == NFPU_FSUB)   || (s0_op == NFPU_FMSUB) || (s0_op == NFPU_FNMADD);

        u_a = unpack_fp(s0_rs1, s0_double);
        if (s0_op == NFPU_FADD || s0_op == NFPU_FSUB) begin
            u_b = unpack_fp(one_val, s0_double);
            u_c = unpack_fp(s0_rs2, s0_double);
        end
        else if (s0_op == NFPU_FMUL) begin
            u_b = unpack_fp(s0_rs2, s0_double);
            u_c = '0;
            u_c.is_zero = 1'b1;
            u_c.sign    = u_a.sign ^ u_b.sign; // Match product sign so -0.0 is preserved
        end
        else begin
            u_b = unpack_fp(s0_rs2, s0_double);
            u_c = unpack_fp(s0_rs3, s0_double);
        end

        s0_p_sign = (u_a.sign ^ u_b.sign) ^ neg_p;
        s0_c_sign = u_c.sign ^ neg_c;

        p_is_zero = u_a.is_zero || u_b.is_zero;
        p_is_inf  = u_a.is_inf  || u_b.is_inf;
        p_invalid = (u_a.is_zero && u_b.is_inf) || (u_a.is_inf && u_b.is_zero);
        any_nan   = u_a.is_nan || u_b.is_nan || u_c.is_nan;
        any_snan  = u_a.is_snan || u_b.is_snan || u_c.is_snan;

        s0_special       = 1'b0;
        s0_special_res   = 64'd0;
        s0_special_flags = 5'd0;

        if (any_nan || p_invalid) begin
            s0_special = 1'b1;
            s0_special_res = qnan_val;
            // Per IEEE-754 & RISC-V: 0*Inf + qNaN raises NV!
            s0_special_flags[FFLAG_NV] = any_snan || p_invalid;
        end
        else if (p_is_inf && u_c.is_inf) begin
            s0_special = 1'b1;
            if (s0_p_sign != s0_c_sign) begin
                s0_special_res             = qnan_val;
                s0_special_flags[FFLAG_NV] = 1'b1;
            end
            else begin
                s0_special_res = s0_double ? {s0_p_sign, 11'h7ff, 52'd0}
                                           : {32'hffff_ffff, s0_p_sign, 8'hff, 23'd0};
            end
        end
        else if (p_is_inf) begin
            s0_special     = 1'b1;
            s0_special_res = s0_double ? {s0_p_sign, 11'h7ff, 52'd0}
                                       : {32'hffff_ffff, s0_p_sign, 8'hff, 23'd0};
        end
        else if (u_c.is_inf) begin
            s0_special     = 1'b1;
            s0_special_res = s0_double ? {s0_c_sign, 11'h7ff, 52'd0}
                                       : {32'hffff_ffff, s0_c_sign, 8'hff, 23'd0};
        end
        else if (p_is_zero && u_c.is_zero) begin
            zsign = (s0_p_sign == s0_c_sign) ? s0_p_sign : (s0_rm == RM_RDN);
            s0_special     = 1'b1;
            s0_special_res = s0_double ? {zsign, 63'd0} : {32'hffff_ffff, zsign, 31'd0};
        end
    end

    // Stage 1 registers (break unpack/CLZ from 53x53 multiplier).
    logic               s1_valid;
    logic               s1_double;
    logic [2:0]         s1_rm;
    logic               s1_special;
    logic [63:0]        s1_special_res;
    logic [4:0]         s1_special_flags;
    logic               s1_p_sign;
    logic               s1_c_sign;
    logic               s1_p_zero;
    logic               s1_c_zero;
    logic signed [12:0] s1_p_exp;
    logic signed [12:0] s1_c_exp;
    logic [52:0]        s1_a_sig;
    logic [52:0]        s1_b_sig;
    logic [52:0]        s1_c_sig;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid         <= 1'b0;
            s1_double        <= 1'b0;
            s1_rm            <= 3'd0;
            s1_special       <= 1'b0;
            s1_special_res   <= 64'd0;
            s1_special_flags <= 5'd0;
            s1_p_sign        <= 1'b0;
            s1_c_sign        <= 1'b0;
            s1_p_zero        <= 1'b0;
            s1_c_zero        <= 1'b0;
            s1_p_exp         <= 13'sd0;
            s1_c_exp         <= 13'sd0;
            s1_a_sig         <= 53'd0;
            s1_b_sig         <= 53'd0;
            s1_c_sig         <= 53'd0;
        end
        else if (flush) begin
            s1_valid <= 1'b0;
        end
        else begin
            s1_valid <= s0_valid;
            if (s0_valid) begin
                s1_double        <= s0_double;
                s1_rm            <= s0_rm;
                s1_special       <= s0_special;
                s1_special_res   <= s0_special_res;
                s1_special_flags <= s0_special_flags;
                s1_p_sign        <= s0_p_sign;
                s1_c_sign        <= s0_c_sign;
                s1_p_zero        <= u_a.is_zero || u_b.is_zero;
                s1_c_zero        <= u_c.is_zero;
                s1_p_exp         <= u_a.exp + u_b.exp;
                s1_c_exp         <= u_c.exp;
                s1_a_sig         <= (u_a.is_zero || u_b.is_zero) ? 53'd0 : u_a.sig;
                s1_b_sig         <= (u_a.is_zero || u_b.is_zero) ? 53'd0 : u_b.sig;
                s1_c_sig         <= u_c.is_zero ? 53'd0 : u_c.sig;
            end
        end
    end

    // =========================================================================
    // Stage 1: 53x53 multiplier (3x3 18-bit DSP48E1 decomposition) + C alignment
    // =========================================================================
    logic [17:0] a0, a1, a2;
    logic [17:0] b0, b1, b2;
    assign a0 = s1_a_sig[17:0];
    assign a1 = s1_a_sig[35:18];
    assign a2 = {1'b0, s1_a_sig[52:36]};
    assign b0 = s1_b_sig[17:0];
    assign b1 = s1_b_sig[35:18];
    assign b2 = {1'b0, s1_b_sig[52:36]};

    // Stage 1 -> Stage 2: registered DSP48E1 partial products + aligned C operand.
    logic               s2_valid;
    logic               s2_double;
    logic [2:0]         s2_rm;
    logic               s2_special;
    logic [63:0]        s2_special_res;
    logic [4:0]         s2_special_flags;
    logic               s2_p_sign;
    logic               s2_c_sign;
    logic               s2_p_zero;
    logic               s2_c_dom;
    logic signed [12:0] s2_base_exp;
    logic [165:0]       s2_c_shifted;
    logic [52:0]        s2_c_sig;
    logic [5:0]         s2_c_rshift_sig;
    logic               s2_c_need_sticky;
    logic [35:0]        m00, m01, m02, m10, m11, m12, m20, m21, m22;

    // Alignment shift computed in Stage 1 in parallel with DSP multiplies; 53-bit sticky
    // mask is deferred to Stage 3 (in parallel with product recombination, zero extra cycles!).
    logic               s1_c_dom;
    logic signed [12:0] s1_base_exp;
    logic [165:0]       s1_c_shifted;
    logic [5:0]         s1_c_rshift_sig;
    logic               s1_c_need_sticky;

    always_comb begin
        logic signed [13:0] exp_diff;
        logic [165:0]       c_start;
        logic [13:0]        rshift;

        exp_diff         = {s1_p_exp[12], s1_p_exp} - {s1_c_exp[12], s1_c_exp};
        c_start          = {2'b00, s1_c_sig, 111'd0};
        rshift           = 14'd0;
        s1_c_rshift_sig  = 6'd0;
        s1_c_need_sticky = 1'b0;

        if (s1_p_zero) begin
            s1_c_dom     = 1'b1;
            s1_base_exp  = s1_c_exp;
            s1_c_shifted = c_start;
        end
        else if (s1_c_zero) begin
            s1_c_dom     = 1'b0;
            s1_base_exp  = s1_p_exp + 13'sd56;
            s1_c_shifted = 166'd0;
        end
        else if (exp_diff < -14'sd56) begin
            s1_c_dom     = 1'b1;
            s1_base_exp  = s1_c_exp;
            s1_c_shifted = c_start;
        end
        else begin
            s1_c_dom    = 1'b0;
            s1_base_exp = s1_p_exp + 13'sd56;
            rshift      = 14'(exp_diff + 14'sd56);
            if (rshift >= 14'd165) begin
                s1_c_shifted = 166'd1; // c_sig is nonzero, collapsed into sticky bit 0
            end
            else begin
                s1_c_shifted = c_start >> rshift[7:0];
                if (rshift > 14'd111) begin
                    s1_c_need_sticky = 1'b1;
                    s1_c_rshift_sig  = 6'(rshift - 14'd111);
                end
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_valid         <= 1'b0;
            s2_double        <= 1'b0;
            s2_rm            <= 3'd0;
            s2_special       <= 1'b0;
            s2_special_res   <= 64'd0;
            s2_special_flags <= 5'd0;
            s2_p_sign        <= 1'b0;
            s2_c_sign        <= 1'b0;
            s2_p_zero        <= 1'b0;
            s2_c_dom         <= 1'b0;
            s2_base_exp      <= 13'sd0;
            s2_c_shifted     <= 166'd0;
            s2_c_sig         <= 53'd0;
            s2_c_rshift_sig  <= 6'd0;
            s2_c_need_sticky <= 1'b0;
            m00 <= '0; m01 <= '0; m02 <= '0;
            m10 <= '0; m11 <= '0; m12 <= '0;
            m20 <= '0; m21 <= '0; m22 <= '0;
        end
        else if (flush) begin
            s2_valid <= 1'b0;
        end
        else begin
            s2_valid <= s1_valid;
            if (s1_valid) begin
                s2_double        <= s1_double;
                s2_rm            <= s1_rm;
                s2_special       <= s1_special;
                s2_special_res   <= s1_special_res;
                s2_special_flags <= s1_special_flags;
                s2_p_sign        <= s1_p_sign;
                s2_c_sign        <= s1_c_sign;
                s2_p_zero        <= s1_p_zero;
                s2_c_dom         <= s1_c_dom;
                s2_base_exp      <= s1_base_exp;
                s2_c_shifted     <= s1_c_shifted;
                s2_c_sig         <= s1_c_sig;
                s2_c_rshift_sig  <= s1_c_rshift_sig;
                s2_c_need_sticky <= s1_c_need_sticky;
                m00 <= a0 * b0;
                m01 <= a0 * b1;
                m02 <= a0 * b2;
                m10 <= a1 * b0;
                m11 <= a1 * b1;
                m12 <= a1 * b2;
                m20 <= a2 * b0;
                m21 <= a2 * b1;
                m22 <= a2 * b2;
            end
        end
    end

    // =========================================================================
    // Stage 3: Recombine 106-bit product & finalize C sticky bit -> Register
    // =========================================================================
    logic [107:0] prod_full;
    logic [105:0] prod;
    logic         s2_c_lost;

    always_comb begin
        logic [37:0] col1;
        logic [37:0] col2;
        logic [37:0] col3;
        logic [52:0] mask53;

        col1 = {2'b0, m01} + {2'b0, m10};
        col2 = {2'b0, m02} + {2'b0, m11} + {2'b0, m20};
        col3 = {2'b0, m12} + {2'b0, m21};

        prod_full = {72'd0, m00} +
                    ({52'd0, col1, 18'd0}) +
                    ({34'd0, col2, 36'd0}) +
                    ({16'd0, col3, 54'd0}) +
                    ({m22, 72'd0});
        prod      = prod_full[105:0];

        mask53    = (s2_c_rshift_sig >= 6'd53) ? 53'h1f_ffff_ffff_ffff
                                               : ((53'd1 << s2_c_rshift_sig) - 53'd1);
        s2_c_lost = s2_c_need_sticky && (|(s2_c_sig & mask53));
    end

    logic               s3_valid;
    logic               s3_double;
    logic [2:0]         s3_rm;
    logic               s3_special;
    logic [63:0]        s3_special_res;
    logic [4:0]         s3_special_flags;
    logic               s3_p_sign;
    logic               s3_c_sign;
    logic               s3_p_zero;
    logic               s3_c_dom;
    logic signed [12:0] s3_base_exp;
    logic [165:0]       s3_c_ext;
    logic [105:0]       s3_prod;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s3_valid         <= 1'b0;
            s3_double        <= 1'b0;
            s3_rm            <= 3'd0;
            s3_special       <= 1'b0;
            s3_special_res   <= 64'd0;
            s3_special_flags <= 5'd0;
            s3_p_sign        <= 1'b0;
            s3_c_sign        <= 1'b0;
            s3_p_zero        <= 1'b0;
            s3_c_dom         <= 1'b0;
            s3_base_exp      <= 13'sd0;
            s3_c_ext         <= 166'd0;
            s3_prod          <= 106'd0;
        end
        else if (flush) begin
            s3_valid <= 1'b0;
        end
        else begin
            s3_valid <= s2_valid;
            if (s2_valid) begin
                s3_double        <= s2_double;
                s3_rm            <= s2_rm;
                s3_special       <= s2_special;
                s3_special_res   <= s2_special_res;
                s3_special_flags <= s2_special_flags;
                s3_p_sign        <= s2_p_sign;
                s3_c_sign        <= s2_c_sign;
                s3_p_zero        <= s2_p_zero;
                s3_c_dom         <= s2_c_dom;
                s3_base_exp      <= s2_base_exp;
                s3_c_ext         <= s2_c_shifted | {165'd0, s2_c_lost};
                s3_prod          <= prod;
            end
        end
    end

    // =========================================================================
    // Stage 4: 83-bit carry-select 166-bit P +/- C in parallel (21 CARRY4s max,
    // preventing Vivado from collapsing diff_a/diff_b into a 63-CARRY4 compare+sub chain).
    logic [165:0] p_ext;
    logic [165:0] sum_mag;
    logic         sum_sign;

    (* keep = "true" *) logic [83:0] sum_lo;
    (* keep = "true" *) logic [82:0] sum_hi0;
    (* keep = "true" *) logic [82:0] sum_hi1;
    (* keep = "true" *) logic [83:0] da_lo;
    (* keep = "true" *) logic [83:0] da_hi0;
    (* keep = "true" *) logic [83:0] da_hi1;
    (* keep = "true" *) logic [83:0] db_lo;
    (* keep = "true" *) logic [82:0] db_hi0;
    (* keep = "true" *) logic [82:0] db_hi1;

    always_comb begin
        logic         eff_sub;
        logic         da_borrow;
        logic [165:0] sum_add;
        logic [165:0] da_mag;
        logic [165:0] db_mag;

        if (s3_c_dom) begin
            p_ext = {165'd0, !s3_p_zero};
        end
        else begin
            p_ext = {57'd0, s3_prod, 3'd0};
        end

        eff_sub = s3_p_sign ^ s3_c_sign;

        sum_lo  = {1'b0, p_ext[82:0]}   + {1'b0, s3_c_ext[82:0]};
        sum_hi0 = p_ext[165:83]         + s3_c_ext[165:83];
        sum_hi1 = p_ext[165:83]         + s3_c_ext[165:83] + 83'd1;
        sum_add = {sum_lo[83] ? sum_hi1 : sum_hi0, sum_lo[82:0]};

        da_lo     = {1'b0, p_ext[82:0]}   - {1'b0, s3_c_ext[82:0]};
        da_hi0    = {1'b0, p_ext[165:83]} - {1'b0, s3_c_ext[165:83]};
        da_hi1    = {1'b0, p_ext[165:83]} - {1'b0, s3_c_ext[165:83]} - 84'd1;
        da_borrow = da_lo[83] ? da_hi1[83] : da_hi0[83];
        da_mag    = {da_lo[83] ? da_hi1[82:0] : da_hi0[82:0], da_lo[82:0]};

        db_lo   = {1'b0, s3_c_ext[82:0]} - {1'b0, p_ext[82:0]};
        db_hi0  = s3_c_ext[165:83]       - p_ext[165:83];
        db_hi1  = s3_c_ext[165:83]       - p_ext[165:83] - 83'd1;
        db_mag  = {db_lo[83] ? db_hi1 : db_hi0, db_lo[82:0]};

        if (!eff_sub) begin
            sum_mag  = sum_add;
            sum_sign = s3_p_sign;
        end
        else if (!da_borrow) begin
            sum_mag  = da_mag;
            sum_sign = s3_p_sign;
        end
        else begin
            sum_mag  = db_mag;
            sum_sign = s3_c_sign;
        end
    end

    logic               s4_valid;
    logic               s4_double;
    logic [2:0]         s4_rm;
    logic               s4_special;
    logic [63:0]        s4_special_res;
    logic [4:0]         s4_special_flags;
    logic               s4_sign;
    logic signed [12:0] s4_base_exp;
    logic [165:0]       s4_sum;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s4_valid         <= 1'b0;
            s4_double        <= 1'b0;
            s4_rm            <= 3'd0;
            s4_special       <= 1'b0;
            s4_special_res   <= 64'd0;
            s4_special_flags <= 5'd0;
            s4_sign          <= 1'b0;
            s4_base_exp      <= 13'sd0;
            s4_sum           <= 166'd0;
        end
        else if (flush) begin
            s4_valid <= 1'b0;
        end
        else begin
            s4_valid <= s3_valid;
            if (s3_valid) begin
                s4_double        <= s3_double;
                s4_rm            <= s3_rm;
                s4_special       <= s3_special;
                s4_special_res   <= s3_special_res;
                s4_special_flags <= s3_special_flags;
                s4_sign          <= sum_sign;
                s4_base_exp      <= s3_base_exp;
                s4_sum           <= sum_mag;
            end
        end
    end

    // =========================================================================
    // Stage 5: Parallel Hierarchical LZC + LSB-Position Sticky + Top-54 Normalize
    // =========================================================================
    logic [7:0]  s4_lzc;
    logic [7:0]  s4_lsb_pos;
    logic [53:0] s4_norm_hi;
    logic        s4_sticky_d;
    logic        s4_sticky_s;
    logic        s4_is_zero;

    always_comb begin
        logic [10:0]      grp_nz;
        logic [10:0][3:0] grp_lz;
        logic [175:0]     padded;
        logic [3:0]       win_grp;
        logic [3:0]       win_off;
        logic [10:0]      lsb_nz;
        logic [10:0][3:0] lsb_off;
        logic [175:0]     lsb_pad;
        logic [3:0]       win_lsb_grp;
        logic [3:0]       win_lsb_off;
        logic [165:0]     norm_full;
        logic [8:0]       lsb_shifted;

        padded      = {s4_sum, 10'd0};
        lsb_pad     = {10'd0, s4_sum};
        grp_nz      = 11'd0;
        grp_lz      = '0;
        win_grp     = 4'd0;
        win_off     = 4'd0;
        lsb_nz      = 11'd0;
        lsb_off     = '0;
        win_lsb_grp = 4'd0;
        win_lsb_off = 4'd0;

        // 11 parallel 16-bit chunk LZC and LSB encoders.
        for (int g = 0; g < 11; g++) begin
            logic [15:0] chunk;
            logic [15:0] lchunk;
            chunk     = padded[175 - 16*g -: 16];
            grp_nz[g] = |chunk;
            grp_lz[g] = 4'd0;
            for (int b = 0; b < 16; b++) begin
                if (chunk[b]) begin
                    grp_lz[g] = 4'(15 - b);
                end
            end

            lchunk     = lsb_pad[16*g +: 16];
            lsb_nz[g]  = |lchunk;
            lsb_off[g] = 4'd0;
            for (int b = 15; b >= 0; b--) begin
                if (lchunk[b]) begin
                    lsb_off[g] = 4'(b);
                end
            end
        end

        for (int g = 10; g >= 0; g--) begin
            if (grp_nz[g]) begin
                win_grp = 4'(g);
                win_off = grp_lz[g];
            end
            if (lsb_nz[g]) begin
                win_lsb_grp = 4'(g);
                win_lsb_off = lsb_off[g];
            end
        end

        s4_is_zero  = !(|grp_nz);
        s4_lzc      = {win_grp, win_off};
        s4_lsb_pos  = {win_lsb_grp, win_lsb_off};
        norm_full   = s4_sum << s4_lzc;
        s4_norm_hi  = norm_full[165:112];
        lsb_shifted = {1'b0, s4_lsb_pos} + {1'b0, s4_lzc};
        s4_sticky_d = !s4_is_zero && (lsb_shifted < 9'd112);
        s4_sticky_s = !s4_is_zero && (lsb_shifted < 9'd141);
    end

    logic               s5_valid;
    logic               s5_double;
    logic [2:0]         s5_rm;
    logic               s5_special;
    logic [63:0]        s5_special_res;
    logic [4:0]         s5_special_flags;
    logic               s5_sign;
    logic               s5_zero;
    logic signed [12:0] s5_exp;
    logic [54:0]        s5_sig_grs; // [54:2] = 53-bit sig, [1] = guard, [0] = sticky (for D)

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s5_valid         <= 1'b0;
            s5_double        <= 1'b0;
            s5_rm            <= 3'd0;
            s5_special       <= 1'b0;
            s5_special_res   <= 64'd0;
            s5_special_flags <= 5'd0;
            s5_sign          <= 1'b0;
            s5_zero          <= 1'b0;
            s5_exp           <= 13'sd0;
            s5_sig_grs       <= 55'd0;
        end
        else if (flush) begin
            s5_valid <= 1'b0;
        end
        else begin
            s5_valid <= s4_valid;
            if (s4_valid) begin
                s5_double        <= s4_double;
                s5_rm            <= s4_rm;
                s5_special       <= s4_special;
                s5_special_res   <= s4_special_res;
                s5_special_flags <= s4_special_flags;
                s5_sign          <= s4_is_zero ? (s4_rm == RM_RDN) : s4_sign;
                s5_zero          <= s4_is_zero;
                s5_exp           <= s4_base_exp + 13'sd2 - {5'd0, s4_lzc};
                if (s4_double) begin
                    s5_sig_grs <= {s4_norm_hi[53:1], s4_norm_hi[0], s4_sticky_d};
                end
                else begin
                    s5_sig_grs <= {s4_norm_hi[53:30], 29'd0, s4_norm_hi[29], s4_sticky_s};
                end
            end
        end
    end

    // Stage 5b: Subnormal right-shift + sticky bit -> Register (separates barrel shift from round/pack).
    logic               s5b_valid;
    logic               s5b_double;
    logic [2:0]         s5b_rm;
    logic               s5b_special;
    logic [63:0]        s5b_special_res;
    logic [4:0]         s5b_special_flags;
    logic               s5b_sign;
    logic               s5b_zero;
    logic signed [12:0] s5b_exp;
    logic [54:0]        s5b_sig;
    logic               s5b_lost;
    logic               s5b_subnorm;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s5b_valid         <= 1'b0;
            s5b_double        <= 1'b0;
            s5b_rm            <= 3'd0;
            s5b_special       <= 1'b0;
            s5b_special_res   <= 64'd0;
            s5b_special_flags <= 5'd0;
            s5b_sign          <= 1'b0;
            s5b_zero          <= 1'b0;
            s5b_exp           <= 13'sd0;
            s5b_sig           <= 55'd0;
            s5b_lost          <= 1'b0;
            s5b_subnorm       <= 1'b0;
        end
        else if (flush) begin
            s5b_valid <= 1'b0;
        end
        else begin
            s5b_valid <= s5_valid;
            if (s5_valid) begin
                logic [12:0] rshift;
                logic [54:0] mask55;
                logic [25:0] sig26;
                logic [25:0] mask26;

                s5b_double        <= s5_double;
                s5b_rm            <= s5_rm;
                s5b_special       <= s5_special;
                s5b_special_res   <= s5_special_res;
                s5b_special_flags <= s5_special_flags;
                s5b_sign          <= s5_sign;
                s5b_zero          <= s5_zero;
                s5b_exp           <= s5_exp;

                if (s5_double) begin
                    if (s5_exp < -13'sd1022) begin
                        rshift      = 13'(-13'sd1022 - s5_exp);
                        s5b_subnorm <= 1'b1;
                        if (rshift >= 13'd55) begin
                            s5b_sig  <= 55'd0;
                            s5b_lost <= 1'b1;
                        end
                        else begin
                            mask55   = (55'd1 << rshift[5:0]) - 55'd1;
                            s5b_sig  <= s5_sig_grs >> rshift[5:0];
                            s5b_lost <= |(s5_sig_grs & mask55);
                        end
                    end
                    else begin
                        s5b_subnorm <= 1'b0;
                        s5b_sig     <= s5_sig_grs;
                        s5b_lost    <= 1'b0;
                    end
                end
                else begin
                    sig26 = {s5_sig_grs[54:31], s5_sig_grs[1], s5_sig_grs[0]};
                    if (s5_exp < -13'sd126) begin
                        rshift      = 13'(-13'sd126 - s5_exp);
                        s5b_subnorm <= 1'b1;
                        if (rshift >= 13'd26) begin
                            s5b_sig  <= 55'd0;
                            s5b_lost <= 1'b1;
                        end
                        else begin
                            mask26   = (26'd1 << rshift[4:0]) - 26'd1;
                            s5b_sig  <= {29'd0, sig26 >> rshift[4:0]};
                            s5b_lost <= |(sig26 & mask26);
                        end
                    end
                    else begin
                        s5b_subnorm <= 1'b0;
                        s5b_sig     <= {29'd0, sig26};
                        s5b_lost    <= 1'b0;
                    end
                end
            end
        end
    end

    typedef struct packed {
        logic [63:0] res;
        logic [4:0]  flags;
    } fma_pack_t;

    function automatic fma_pack_t pack_fma(
        input logic               is_dbl,
        input logic [2:0]         mode,
        input logic               is_spec,
        input logic [63:0]        spec_res,
        input logic [4:0]         spec_flags,
        input logic               sign,
        input logic               is_zero,
        input logic signed [12:0] exp,
        input logic [54:0]        pk_sig,
        input logic               pk_lost,
        input logic               pk_subnorm
    );
        fma_pack_t          p;
        logic               round_to_max, guard, sticky, inc, inexact;
        logic signed [12:0] final_e;
        logic [53:0]        rounded54;
        logic [52:0]        rounded53;
        logic [24:0]        rounded25;
        logic [23:0]        rounded24;
        logic [10:0]        biased_ed;
        logic [7:0]         biased_es;

        p            = '0;
        round_to_max = (mode == RM_RTZ) || (mode == RM_RDN && !sign) || (mode == RM_RUP && sign);
        guard        = pk_sig[1];
        sticky       = pk_sig[0] || pk_lost;
        inexact      = guard || sticky;
        inc          = round_inc(mode, sign, pk_sig[2], guard, sticky);
        final_e      = 13'sd0;
        rounded54    = 54'd0;
        rounded53    = 53'd0;
        rounded25    = 25'd0;
        rounded24    = 24'd0;
        biased_ed    = 11'd0;
        biased_es    = 8'd0;

        if (is_spec) begin
            p.res   = spec_res;
            p.flags = spec_flags;
        end
        else if (is_zero) begin
            p.res = is_dbl ? {sign, 63'd0} : {32'hffff_ffff, sign, 31'd0};
        end
        else if (is_dbl) begin
            if (exp > 13'sd1023) begin
                p.res             = {sign, round_to_max ? 63'h7fef_ffff_ffff_ffff : 63'h7ff0_0000_0000_0000};
                p.flags[FFLAG_OF] = 1'b1;
                p.flags[FFLAG_NX] = 1'b1;
            end
            else if (!pk_subnorm) begin
                rounded54 = {1'b0, pk_sig[54:2]} + {53'd0, inc};
                final_e   = rounded54[53] ? (exp + 13'sd1) : exp;
                if (final_e > 13'sd1023) begin
                    p.res             = {sign, round_to_max ? 63'h7fef_ffff_ffff_ffff : 63'h7ff0_0000_0000_0000};
                    p.flags[FFLAG_OF] = 1'b1;
                    p.flags[FFLAG_NX] = 1'b1;
                end
                else begin
                    biased_ed         = 11'(final_e + 13'sd1023);
                    p.res             = {sign, biased_ed, rounded54[53] ? rounded54[52:1] : rounded54[51:0]};
                    p.flags[FFLAG_NX] = inexact;
                end
            end
            else begin
                rounded53 = {1'b0, pk_sig[53:2]} + {52'd0, inc};
                if (rounded53[52]) begin
                    p.res             = {sign, 11'd1, 52'd0};
                    p.flags[FFLAG_NX] = inexact;
                end
                else begin
                    p.res             = {sign, 11'd0, rounded53[51:0]};
                    p.flags[FFLAG_NX] = inexact;
                    p.flags[FFLAG_UF] = inexact;
                end
            end
        end
        else begin
            if (exp > 13'sd127) begin
                p.res             = {32'hffff_ffff, sign, round_to_max ? 31'h7f7f_ffff : 31'h7f80_0000};
                p.flags[FFLAG_OF] = 1'b1;
                p.flags[FFLAG_NX] = 1'b1;
            end
            else if (!pk_subnorm) begin
                rounded25 = {1'b0, pk_sig[25:2]} + {24'd0, inc};
                final_e   = rounded25[24] ? (exp + 13'sd1) : exp;
                if (final_e > 13'sd127) begin
                    p.res             = {32'hffff_ffff, sign, round_to_max ? 31'h7f7f_ffff : 31'h7f80_0000};
                    p.flags[FFLAG_OF] = 1'b1;
                    p.flags[FFLAG_NX] = 1'b1;
                end
                else begin
                    biased_es         = 8'(final_e + 13'sd127);
                    p.res             = {32'hffff_ffff, sign, biased_es,
                                         rounded25[24] ? rounded25[23:1] : rounded25[22:0]};
                    p.flags[FFLAG_NX] = inexact;
                end
            end
            else begin
                rounded24 = {1'b0, pk_sig[24:2]} + {23'd0, inc};
                if (rounded24[23]) begin
                    p.res             = {32'hffff_ffff, sign, 8'd1, 23'd0};
                    p.flags[FFLAG_NX] = inexact;
                end
                else begin
                    p.res             = {32'hffff_ffff, sign, 8'd0, rounded24[22:0]};
                    p.flags[FFLAG_NX] = inexact;
                    p.flags[FFLAG_UF] = inexact;
                end
            end
        end
        return p;
    endfunction

    // Stage 6: Round/pack into registered outputs (8-cycle total pipelined latency).
    fma_pack_t   s5b_out;
    logic        s6_valid;
    logic [63:0] s6_res;
    logic [4:0]  s6_fflags;

    assign s5b_out = pack_fma(s5b_double, s5b_rm, s5b_special, s5b_special_res, s5b_special_flags,
                              s5b_sign, s5b_zero, s5b_exp, s5b_sig, s5b_lost, s5b_subnorm);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s6_valid  <= 1'b0;
            s6_res    <= 64'd0;
            s6_fflags <= 5'd0;
        end
        else if (flush) begin
            s6_valid <= 1'b0;
        end
        else begin
            s6_valid <= s5b_valid;
            if (s5b_valid) begin
                s6_res    <= s5b_out.res;
                s6_fflags <= s5b_out.flags;
            end
        end
    end

    assign valid_out = s6_valid;
    assign result    = s6_res;
    assign fflags    = s6_fflags;
endmodule
`endif
