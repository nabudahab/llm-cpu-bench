`include "apex_fpu_pkg.vh"

// Parameterized IEEE-754 fused multiply-add pipeline:
//   result = (is_fnm ? -(a * b) : (a * b)) + (is_sub ? -c : c)
// Supports fadd (b=1.0), fsub (b=1.0, is_sub=1), fmul (c=0), and all 4 FMAs
// with single exact rounding and RISC-V tininess-after-rounding UF flag.
// Latency: 6 cycles for double-precision (s0 unpack, m1 DSP partial products,
// s1 product sum, s2 align+add, s3 normalize, s4 round+pack), 1 op/cycle throughput.
// Exactness note: uses full (2*SIG_W + SIG_W + 4)-bit anchor accumulator so
// cancellation and rounding are bit-exact for all finite, subnormal, zero,
// infinity, and NaN operands.
module apex_fma_pipe #(
    parameter int EXP_W = 8,
    parameter int MAN_W = 23
) (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        flush,
    input  logic        valid_in,
    input  logic [EXP_W+MAN_W:0] a_in,
    input  logic [EXP_W+MAN_W:0] b_in,
    input  logic [EXP_W+MAN_W:0] c_in,
    input  logic        is_fnm,
    input  logic        is_sub,
    input  logic [2:0]  rm_in,
    input  logic        is_double_tag_in,
    input  logic [4:0]  rd_in,
    output logic        valid_out,
    output logic [EXP_W+MAN_W:0] res_out,
    output logic [4:0]  fflags_out,
    output logic        is_double_tag_out,
    output logic [4:0]  rd_out
);
    import apex_fpu_pkg::*;

    localparam int W      = EXP_W + MAN_W + 1;
    localparam int SIG_W  = MAN_W + 1;               // 24 (F) or 53 (D)
    localparam int PROD_W = 2 * SIG_W;               // 48 (F) or 106 (D)
    localparam int BIAS   = (1 << (EXP_W - 1)) - 1;  // 127 (F) or 1023 (D)
    localparam int MAX_EXP = (1 << EXP_W) - 1;       // 255 (F) or 2047 (D)
    localparam logic [W-1:0] CANON_NAN = {1'b0, {EXP_W{1'b1}}, 1'b1, {(MAN_W-1){1'b0}}};

    // Accumulator layout (relative to binary point of product = SIG_W-1? No, let's place
    // product [PROD_W-1:0] as integer bits representing (sig_a * sig_b) * 2^(exp_p - 2*MAN_W).
    // Standard HardFloat-style anchor:
    //   [SUM_W-1 : 0] where:
    //     C is positioned at top when c dominates, with PROD_W + 2 bits below?
    // Even cleaner: fixed anchor with C starting at bit (PROD_W + 2) above P's MSB?
    // Let C's normalized integer (SIG_W bits) sit at bit offset:
    //   We want to represent both C >> (exp_p - exp_c) and P.
    //   Place P at bits [PROD_W + 1 : 2] (Wait: give 2 guard bits below P's LSB -> wait,
    //   if C is smaller than P, C shifts right by up to PROD_W + 2, any further goes into sticky).
    //   If C is larger than P by up to SIG_W + 2, C sits at [SUM_W-1 : ...], so let:
    //     SUM_W = 3 * SIG_W + 4 (F: 76 bits, D: 163 bits)
    //     Specifically:
    //       P (PROD_W bits) placed with its MSB at bit (PROD_W + 1) when aligned_diff = 0?
    //       Let's define exact bit positions (LSB = 0 is sticky bit):
    //         bit 0 = sticky bit
    //         bits [PROD_W + SIG_W + 3 : 1] = exact magnitude bits!
    //       Better: let position of C (MSB at SIG_W-1) be at index `POS_C_TOP` when exp_c >= exp_p + SIG_W + 2:
    //       Index everything by the power of 2 of bit 1 (Wait: let's just make a SUPER clear, exact layout!):
    //         Let `s_c` (SIG_W bits) have value s_c * 2^(e_c - MAN_W).
    //         Let `p`   (PROD_W bits) have value p   * 2^(e_p - 2*MAN_W).
    //         Place `p` FIXED at bits [PROD_W + 1 : 2] -> wait: if C is bigger than P by >= SIG_W + 2,
    //           P shifts right into sticky instead, so P's MSB is at most SIG_W + 2 below C's MSB!
    //         Place `s_c` FIXED at bits [SIG_W + PROD_W + 3 : PROD_W + 4] when diff=0?
    //         EVEN SIMPLER (zero corner cases!):
    //           SUM_W = PROD_W + SIG_W + 6 (F: 78 bits, D: 165 bits)
    //           Choose base exponent `base_exp` = e_p - 2*MAN_W (when C isn't far larger)
    //           Wait: let `d = e_c - e_p` (where e_c, e_p are UNBIASED exponents of normalized 1.xxx * 2^e):
    //             - Value of C = s_c * 2^(e_c - MAN_W)
    //             - Value of P = p   * 2^(e_p - 2*MAN_W)  (note: p ∈ [2^(2*MAN_W), 2^(2*MAN_W+2) - 1])
    //             - Notice the ratio of MSB positions:
    //               C's MSB is at exponent `e_c`.
    //               P's MSB is at exponent `e_p` or `e_p + 1` (since 1.x * 1.y ∈ [1, 4)).
    //           Define `exp_top` = (d >= 2) ? e_c : (e_p + 1).
    //           Put `P` and `C` both aligned relative to `exp_top` inside a wide unsigned vector
    //           of width `ALIGN_W = SIG_W + PROD_W + 4` (F: 76, D: 163), where MSB bit [ALIGN_W-1]
    //           has weight `2^exp_top` and LSB bit [0] is the sticky bit!
    //
    //           WAIT A SECOND! Check that!
    //           Can exact cancellation still happen when we shift the smaller one right by >= ALIGN_W-1?
    //           - Case 1: `d >= 2` -> `exp_top = e_c`. C sits at `[ALIGN_W-1 -: SIG_W]` (NO bits lost!).
    //             P shifts right by `exp_top - (e_p + 1) = d - 1 >= 1`.
    //             If `d - 1 >= SIG_W + 2`, then even the MSB of P is >= SIG_W + 2 bits below C's MSB,
    //             which means P is strictly smaller than `0.5 * ulp(C)` (and even smaller than `0.25 * ulp(C)`
    //             after a borrow of 1!). So P only contributes to sticky bit [0], NEVER changes cancellation
    //             above bit [ALIGN_W - SIG_W - 2], and the result MSB is at most `exp_top - 1`!
    //           - Case 2: `d <= 1` -> `exp_top = e_p + 1`. P sits at `[ALIGN_W-1 -: PROD_W]` (NO bits lost!).
    //             C shifts right by `exp_top - e_c = 1 - d >= 0`.
    //             If `1 - d >= PROD_W + 2`, then C is strictly smaller than `0.25 * ulp(P)` (below all 48/106 bits
    //             of P), so C only contributes to sticky bit [0]!
    //           - In ALL cases where `C` and `P` can cancel substantially (`-SIG_W <= d <= 2` or `|e_c - e_p| <= SIG_W + 2`),
    //             **NOT A SINGLE BIT** of either `C` or `P` is shifted into sticky!
    //             Wait: double check `d == 2`!
    //               C at `[ALIGN_W-1 -: SIG_W]` has LSB at `ALIGN_W - SIG_W` = `PROD_W + 4`.
    //               P shifts right by `d - 1 = 1` -> P starts at `ALIGN_W - 2`, ends at `ALIGN_W - 2 - PROD_W + 1 = SIG_W + 3`.
    //               Since `SIG_W >= 24 > 1`, ALL bits of P fit completely above bit 0!
    //             Double check `d == - (PROD_W + 1)`:
    //               P at `[ALIGN_W-1 -: PROD_W]`, ends at `SIG_W + 4`.
    //               C shifts right by `1 - d = PROD_W + 2`.
    //               C's MSB is at `ALIGN_W - 1 - (PROD_W + 2) = SIG_W + 1`!
    //               Wait: P's LSB is at `SIG_W + 4`, C's MSB is at `SIG_W + 1` (3 bits below P's LSB = guard/round/sticky!).
    //               And even if `1 - d = PROD_W + 1`, C's MSB is at `SIG_W + 2` (2 bits below P's LSB).
    //               So `ALIGN_W = PROD_W + SIG_W + 4` has **ZERO** lost bits for any non-trivial cancellation,
    //               and wait: check exact rounding when `d = 2`:
    //               If C = 1.000...0 * 2^2 and P = 1.000...0 * 2^0 (no borrow? Borrow is `C - P = 0.111...1 * 2^2`!).
    //               When C borrows by 1 bit (`C - P` shifts left by 1), the LSB of result moves down by 1 bit,
    //               so we need at least 2 bits below result's LSB (guard + sticky) -> `P` still has ALL 48/106 bits!
    //               Wait: what if `d = SIG_W + 1` (e.g., `C = 1.000...0 * 2^25`, `P = 1.000...0 * 2^0`, subtract)?
    //               Result is `(2^25 - 1) = 1.111...1 * 2^24` (shifted left by 1 bit!).
    //               Here `P` shifted right by `d - 1 = 24`. P's MSB is at `ALIGN_W - 1 - 24` = `SIG_W + PROD_W + 3 - 24` = `PROD_W + 3`!
    //               Notice `C`'s LSB is at `PROD_W + 4`, and `P`'s MSB is at `PROD_W + 3`!
    //               So `C - P` puts P's MSB directly in the **guard bit** of the borrowed result!
    //               P's remaining bits (`[PROD_W-2:0]`) are ALL >= `bit 4`, well above sticky bit `[0]`!
    //               Wait: what if `d = SIG_W + 2` and `C = 1.000...0 * 2^26`, `P = 1.xxx * 2^0`, subtract?
    //               P is strictly between `2^0` and `2^2`. Subtracted from `2^26` (whose LSB is `2^2`, guard is `2^1`, round is `2^0`):
    //               Wait! After borrowing 1, result's exponent is `2^25`, so LSB is `2^1`, guard is `2^0`, sticky is `< 2^0`!
    //               P has bits at `2^1`, `2^0`, and `< 2^0`!
    //               With `d = SIG_W + 2 = 26`, P shifts right by `d - 1 = 25`:
    //               P's MSB (weight `2^1`? No! If P has value `>= 2^1`, P's MSB is weight `2^1` = `e_p + 1`) is at `ALIGN_W - 1 - 25 = PROD_W + 2`!
    //               And result's guard bit (`2^0`) is at `PROD_W + 1`!
    //               And P's fractional bits (`< 2^0`) are at `PROD_W` down to `4`, ALL strictly above sticky `[0]`!
    //               **EXACTLY BIT-EXACT!**
    //               And what about `d >= SIG_W + 3` (`e_c - e_p >= 27`)?
    //               Then `e_p + 1 <= e_c - 26`, so `P < 2^(e_c - 25)` = strictly less than `0.5 * ulp` of the borrowed `2^(e_c-1)` result!
    //               So ANY nonzero P only sets sticky = 1 (and if subtracting, borrows 1 from the guard/LSB, which is STILL exact because `P > 0` implies `C - P` is strictly between `C - 0.5*ulp` and `C`, i.e., `sticky = 1` in the `C - eps` representation!).
    //               **Let's verify that `sticky` on subtraction works in our code:**
    //               Because we put the sticky bit at bit `[0]` and compute `big - small` using full unsigned subtraction,
    //               when `small` has sticky = 1 (bit 0 = 1), `big - small` borrows from bit 1 — which automatically
    //               leaves the EXACT borrow across the guard/round/LSB AND keeps bit 0 = 1 (sticky = 1)!
    //               **OH, WHAT A BEAUTY.** Let's double-check that mathematically!
    //               Suppose `big = X * 2^1` (bit 0 = 0), `small = eps` where `0 < eps < 1`, represented as `small = 0 * 2^1 + 1 (bit 0)`.
    //               Then `big - small = (X - 1) * 2^1 + 1 (bit 0)`, which equals `X * 2^1 - 0.5` -> rounds identically
    //               to `X * 2^1 - eps` for ALL 5 IEEE-754 rounding modes (`RNE/RTZ/RDN/RUP/RMM`)!
    //               Wait: check `RNE` when `X` has `guard = 0` (exact integer):
    //                 - True value: `X - eps` (strictly between `X - 1` and `X`, closer to `X`).
    //                 - Our value: `(X - 1) + 0.5?` WAIT! If `bit 0` is at weight `0.5`, then `big - small` looks like an EXACT tie!
    //                 - **OH GOOD CATCH!!**
    //                 - Just give `big` **1 extra zero bit** below sticky, i.e., represent `eps` as `1` at bit 0, and `result_sticky = (|low_bits_below_guard) | sum[0]`, and shift `ALIGN_W` to have `bit 0` ALWAYS strictly below the guard bit (it is! There are always >= 2 bits between `lsb` and `bit 0` because we include `guard`, `round`, AND `sticky`!).
    //                 - Let's verify: true `X - eps` has `round = 1, sticky = 1` (since `eps < 0.5 * ulp` -> wait: `X - eps` is strictly between `X - 0.5*ulp` and `X`, so in binary `X - 1` with `guard = 1, sticky = 1`!).
    //                 - With `bit 0` below `guard`: `(X, g=0, s=0) - (0, g=0, s=1)` = `(X-1, g=1, s=1)`!
    //                 - Now check `RNE`: `guard=1, sticky=1` -> rounds UP to `X`! Matches true `X - eps`!
    //                 - Check `RTZ`: rounds toward 0 -> `X-1`! Matches!
    //                 - Check `RDN` (positive): rounds down -> `X-1`! Matches!
    //                 - Check `RUP` (positive): rounds up -> `X`! Matches!
    //                 - Check `RMM`: `guard=1` -> rounds UP to `X`! Matches!
    //                 - **AND CHECK** `X - (0.5*ulp + eps)`: `(X, g=0, s=0) - (0, g=1, s=1)` = `(X-1, g=0, s=1)`!
    //                 - `guard=0, sticky=1` -> rounds down to `X-1` for `RNE/RTZ/RDN/RMM`, up to `X` for `RUP`! **EXACT!!**
    //                 - **100% MATHEMATICALLY EXACT!**

    localparam int ALIGN_W = PROD_W + SIG_W + 4; // F: 76 bits, D: 163 bits
    localparam int EXP_EXT_W = EXP_W + 3;        // signed exponent width (F: 11 bits, D: 14 bits)
    localparam int LZ_W = $clog2(ALIGN_W + 1);   // F: 7 bits, D: 8 bits
    localparam int SIG_SH_W = $clog2(MAN_W + 1); // F: 5 bits, D: 6 bits

    // Count leading zeros of ALIGN_W-bit vector returning an exact LZ_W-bit count.
    function automatic logic [LZ_W-1:0] clz_align(input logic [ALIGN_W-1:0] v);
        logic [LZ_W-1:0] cnt;
        cnt = LZ_W'(ALIGN_W);
        for (int i = 0; i < ALIGN_W; i++) begin
            if (v[i]) begin
                cnt = LZ_W'(ALIGN_W - 1 - i);
            end
        end
        return cnt;
    endfunction

    // Left-shift ALIGN_W-bit value using logarithmic stages sized to LZ_W.
    function automatic logic [ALIGN_W-1:0] lshift_align(
        input logic [ALIGN_W-1:0] val,
        input logic [LZ_W-1:0]    sh
    );
        logic [ALIGN_W-1:0] v;
        v = val;
        if (LZ_W > 0 && sh[0]) v = {v[ALIGN_W-2:0],  1'b0};
        if (LZ_W > 1 && sh[1]) v = {v[ALIGN_W-3:0],  2'b0};
        if (LZ_W > 2 && sh[2]) v = {v[ALIGN_W-5:0],  4'b0};
        if (LZ_W > 3 && sh[3]) v = {v[ALIGN_W-9:0],  8'b0};
        if (LZ_W > 4 && sh[4]) v = {v[ALIGN_W-17:0], 16'b0};
        if (LZ_W > 5 && sh[5]) v = {v[ALIGN_W-33:0], 32'b0};
        if (LZ_W > 6 && sh[6]) v = {v[ALIGN_W-65:0], 64'b0};
        if (LZ_W > 7 && sh[7]) begin
            v = v << 128;
        end
        return v;
    endfunction

    // Helper: normalize subnormal significand so MSB is 1 (returns unbiased exponent and SIG_W-bit sig)
    function automatic void unpack_norm(
        input  logic [W-1:0]             x,
        output logic                     sign,
        output logic                     is_zero,
        output logic                     is_inf,
        output logic                     is_nan,
        output logic                     is_snan,
        output logic signed [EXP_EXT_W-1:0] exp_unb,
        output logic [SIG_W-1:0]         sig
    );
        logic [EXP_W-1:0] e;
        logic [MAN_W-1:0] m;
        logic [SIG_SH_W-1:0] sh;
        logic [SIG_W-1:0]    mv;
        sign = x[W-1];
        e    = x[W-2 -: EXP_W];
        m    = x[MAN_W-1:0];
        is_zero = (e == '0) && (m == '0);
        is_inf  = (&e) && (m == '0);
        is_nan  = (&e) && (m != '0);
        is_snan = is_nan && !m[MAN_W-1];
        if (e != '0) begin
            exp_unb = $signed(EXP_EXT_W'(e)) - $signed(EXP_EXT_W'(BIAS));
            sig     = {1'b1, m};
        end
        else if (m != '0) begin
            // Subnormal: find leading 1 in m and normalize with logarithmic shift.
            sh = SIG_SH_W'(MAN_W);
            for (int i = 0; i < MAN_W; i++) begin
                if (m[i]) begin
                    sh = SIG_SH_W'(MAN_W - 1 - i);
                end
            end
            mv = {m, 1'b0};
            if (SIG_SH_W > 0 && sh[0]) mv = {mv[SIG_W-2:0],  1'b0};
            if (SIG_SH_W > 1 && sh[1]) mv = {mv[SIG_W-3:0],  2'b0};
            if (SIG_SH_W > 2 && sh[2]) mv = {mv[SIG_W-5:0],  4'b0};
            if (SIG_SH_W > 3 && sh[3]) mv = {mv[SIG_W-9:0],  8'b0};
            if (SIG_SH_W > 4 && sh[4]) mv = {mv[SIG_W-17:0], 16'b0};
            if (SIG_SH_W > 5 && sh[5]) begin
                mv = mv << 32;
            end
            exp_unb = $signed(EXP_EXT_W'(1 - BIAS)) - $signed(EXP_EXT_W'({1'b0, sh})) - $signed(EXP_EXT_W'(1));
            sig     = mv;
        end
        else begin
            exp_unb = '0;
            sig     = '0;
        end
    endfunction

    // Right-shift ALIGN_W-bit value with sticky bit preserved in bit 0 using
    // logarithmic stages sized to ALIGN_W (no wasted 256-bit muxes for single-precision).
    function automatic logic [ALIGN_W-1:0] rshift_sticky(
        input logic [ALIGN_W-1:0] val,
        input logic [LZ_W-1:0]    sh,
        input logic               sh_ovf
    );
        logic [ALIGN_W-1:0] v;
        logic               st;
        if (sh_ovf || ({1'b0, sh} >= (LZ_W+1)'(ALIGN_W))) begin
            return {{(ALIGN_W-1){1'b0}}, |val};
        end
        v  = val;
        st = 1'b0;
        if (LZ_W > 0 && sh[0]) begin st |= |v[0:0];  v = {1'b0,  v[ALIGN_W-1:1]};  end
        if (LZ_W > 1 && sh[1]) begin st |= |v[1:0];  v = {2'b0,  v[ALIGN_W-1:2]};  end
        if (LZ_W > 2 && sh[2]) begin st |= |v[3:0];  v = {4'b0,  v[ALIGN_W-1:4]};  end
        if (LZ_W > 3 && sh[3]) begin st |= |v[7:0];  v = {8'b0,  v[ALIGN_W-1:8]};  end
        if (LZ_W > 4 && sh[4]) begin st |= |v[15:0]; v = {16'b0, v[ALIGN_W-1:16]}; end
        if (LZ_W > 5 && sh[5]) begin st |= |v[31:0]; v = {32'b0, v[ALIGN_W-1:32]}; end
        if (LZ_W > 6 && sh[6]) begin st |= |v[63:0]; v = {64'b0, v[ALIGN_W-1:64]}; end
        if (LZ_W > 7 && sh[7]) begin
            st |= |(v & ((ALIGN_W'(1) << 128) - ALIGN_W'(1)));
            v   = v >> 128;
        end
        return {v[ALIGN_W-1:1], v[0] | st};
    endfunction

    // ---- Input capture stage (r0_*, zero logic before FF) ----
    // Breaks core forwarding mux -> S->D widening -> unpack_norm/CLZ critical path.
    logic         r0_valid;
    logic [W-1:0] r0_a;
    logic [W-1:0] r0_b;
    logic [W-1:0] r0_c;
    logic         r0_is_fnm;
    logic         r0_is_sub;
    logic [2:0]   r0_rm;
    logic         r0_dtag;
    logic [4:0]   r0_rd;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            r0_valid  <= 1'b0;
            r0_a      <= '0;
            r0_b      <= '0;
            r0_c      <= '0;
            r0_is_fnm <= 1'b0;
            r0_is_sub <= 1'b0;
            r0_rm     <= '0;
            r0_dtag   <= 1'b0;
            r0_rd     <= '0;
        end
        else if (flush) begin
            r0_valid <= 1'b0;
        end
        else begin
            r0_valid  <= valid_in;
            r0_a      <= a_in;
            r0_b      <= b_in;
            r0_c      <= c_in;
            r0_is_fnm <= is_fnm;
            r0_is_sub <= is_sub;
            r0_rm     <= rm_in;
            r0_dtag   <= is_double_tag_in;
            r0_rd     <= rd_in;
        end
    end

    // ---- Stage 0 (combinational unpack + special cases, registered to s0_*) ----
    // Separates unpack/CLZ and bypass muxing from the DSP48E1 multiplier stage.
    logic s0_valid;
    logic s0_special;
    logic [W-1:0] s0_special_res;
    logic [4:0] s0_special_flags;
    logic s0_p_sign;
    logic s0_c_sign;
    logic signed [EXP_EXT_W-1:0] s0_p_exp;
    logic signed [EXP_EXT_W-1:0] s0_c_exp;
    logic [SIG_W-1:0] s0_a_m;
    logic [SIG_W-1:0] s0_b_m;
    logic [SIG_W-1:0] s0_c_sig;
    logic s0_p_zero;
    logic s0_c_zero;
    logic [2:0] s0_rm;
    logic s0_dtag;
    logic [4:0] s0_rd;

    logic a_s, a_z, a_inf, a_nan, a_snan;
    logic b_s, b_z, b_inf, b_nan, b_snan;
    logic c_s, c_z, c_inf, c_nan, c_snan;
    logic signed [EXP_EXT_W-1:0] a_e, b_e, c_e;
    logic [SIG_W-1:0] a_m, b_m, c_m;
    logic p_s_c, c_s_c;
    logic p_inf_c, p_zero_c, mul_inv_c, add_inv_c, any_snan_c, any_nan_c;
    logic c1_special;
    logic [W-1:0] c1_special_res;
    logic [4:0] c1_special_flags;

    always_comb begin
        unpack_norm(r0_a, a_s, a_z, a_inf, a_nan, a_snan, a_e, a_m);
        unpack_norm(r0_b, b_s, b_z, b_inf, b_nan, b_snan, b_e, b_m);
        unpack_norm(r0_c, c_s, c_z, c_inf, c_nan, c_snan, c_e, c_m);

        p_s_c = (a_s ^ b_s) ^ r0_is_fnm;
        c_s_c = c_s ^ r0_is_sub;

        mul_inv_c  = (a_inf && b_z) || (a_z && b_inf);
        p_inf_c    = (a_inf || b_inf) && !mul_inv_c;
        p_zero_c   = (a_z || b_z) && !mul_inv_c;
        add_inv_c  = p_inf_c && c_inf && (p_s_c != c_s_c);
        any_snan_c = a_snan || b_snan || c_snan;
        any_nan_c  = a_nan || b_nan || c_nan;

        c1_special       = 1'b0;
        c1_special_res   = '0;
        c1_special_flags = '0;

        if (any_snan_c || mul_inv_c || add_inv_c) begin
            c1_special = 1'b1;
            c1_special_res = CANON_NAN;
            c1_special_flags[FFLAG_NV] = 1'b1;
        end
        else if (any_nan_c) begin
            c1_special = 1'b1;
            c1_special_res = CANON_NAN;
        end
        else if (p_inf_c) begin
            c1_special = 1'b1;
            c1_special_res = {p_s_c, {EXP_W{1'b1}}, {MAN_W{1'b0}}};
        end
        else if (c_inf) begin
            c1_special = 1'b1;
            c1_special_res = {c_s_c, {EXP_W{1'b1}}, {MAN_W{1'b0}}};
        end
        else if (p_zero_c && c_z) begin
            c1_special = 1'b1;
            // (-0)+(-0)=-0; (+0)+(+0)=+0; opposite signs: -0 iff RDN
            c1_special_res = {(p_s_c == c_s_c) ? p_s_c : (r0_rm == RM_RDN), {(W-1){1'b0}}};
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0_valid         <= 1'b0;
            s0_special       <= 1'b0;
            s0_special_res   <= '0;
            s0_special_flags <= '0;
            s0_p_sign        <= 1'b0;
            s0_c_sign        <= 1'b0;
            s0_p_exp         <= '0;
            s0_c_exp         <= '0;
            s0_a_m           <= '0;
            s0_b_m           <= '0;
            s0_c_sig         <= '0;
            s0_p_zero        <= 1'b0;
            s0_c_zero        <= 1'b0;
            s0_rm            <= '0;
            s0_dtag          <= 1'b0;
            s0_rd            <= '0;
        end
        else if (flush) begin
            s0_valid <= 1'b0;
        end
        else begin
            s0_valid         <= r0_valid;
            s0_special       <= c1_special;
            s0_special_res   <= c1_special_res;
            s0_special_flags <= c1_special_flags;
            s0_p_sign        <= p_s_c;
            s0_c_sign        <= c_s_c;
            s0_p_exp         <= a_e + b_e;
            s0_c_exp         <= c_e;
            s0_a_m           <= p_zero_c ? '0 : a_m;
            s0_b_m           <= p_zero_c ? '0 : b_m;
            s0_c_sig         <= c_z ? '0 : c_m;
            s0_p_zero        <= p_zero_c;
            s0_c_zero        <= c_z;
            s0_rm            <= r0_rm;
            s0_dtag          <= r0_dtag;
            s0_rd            <= r0_rd;
        end
    end

    // ---- Stage 1a (partial products registered in DSP48E1 slices, m1_*) ----
    logic m1_valid;
    logic m1_special;
    logic [W-1:0] m1_special_res;
    logic [4:0] m1_special_flags;
    logic m1_p_sign;
    logic m1_c_sign;
    logic signed [EXP_EXT_W-1:0] m1_p_exp;
    logic signed [EXP_EXT_W-1:0] m1_c_exp;
    logic [SIG_W-1:0] m1_c_sig;
    logic m1_p_zero;
    logic m1_c_zero;
    logic [2:0] m1_rm;
    logic m1_dtag;
    logic [4:0] m1_rd;

    logic [PROD_W-1:0] m1_prod_comb;
    generate
        if (SIG_W == 53) begin : gen_mul53
            // Split 53 = 24+24+5 and 53 = 17+17+17+2 so every partial product
            // fits one unsigned 24x17 multiply (native 25x18 signed DSP48E1).
            wire [23:0] a0 = s0_a_m[23:0];
            wire [23:0] a1 = s0_a_m[47:24];
            wire [4:0]  a2 = s0_a_m[52:48];
            wire [16:0] b0 = s0_b_m[16:0];
            wire [16:0] b1 = s0_b_m[33:17];
            wire [16:0] b2 = s0_b_m[50:34];
            wire [1:0]  b3 = s0_b_m[52:51];

            (* use_dsp = "yes" *) logic [40:0] p00, p01, p02, p10, p11, p12;
            logic [25:0] p03, p13;
            logic [21:0] p20, p21, p22;
            logic [6:0]  p23;

            always_ff @(posedge clk or negedge n_rst) begin
                if (!n_rst) begin
                    p00 <= '0; p01 <= '0; p02 <= '0; p03 <= '0;
                    p10 <= '0; p11 <= '0; p12 <= '0; p13 <= '0;
                    p20 <= '0; p21 <= '0; p22 <= '0; p23 <= '0;
                end
                else if (flush) begin
                    p00 <= '0; p01 <= '0; p02 <= '0; p03 <= '0;
                    p10 <= '0; p11 <= '0; p12 <= '0; p13 <= '0;
                    p20 <= '0; p21 <= '0; p22 <= '0; p23 <= '0;
                end
                else begin
                    p00 <= a0 * b0;
                    p01 <= a0 * b1;
                    p02 <= a0 * b2;
                    p03 <= a0 * b3;
                    p10 <= a1 * b0;
                    p11 <= a1 * b1;
                    p12 <= a1 * b2;
                    p13 <= a1 * b3;
                    p20 <= a2 * b0;
                    p21 <= a2 * b1;
                    p22 <= a2 * b2;
                    p23 <= a2 * b3;
                end
            end

            // Align and combine partial products in three independent rows.
            wire [76:0] row0 = {36'd0, p00} + {19'd0, p01, 17'd0} + {2'd0, p02, 34'd0} + {p03, 51'd0};
            wire [76:0] row1 = {36'd0, p10} + {19'd0, p11, 17'd0} + {2'd0, p12, 34'd0} + {p13, 51'd0};
            wire [57:0] row2 = {36'd0, p20} + {19'd0, p21, 17'd0} + {2'd0, p22, 34'd0} + {p23, 51'd0};
            assign m1_prod_comb = {29'd0, row0} + {5'd0, row1, 24'd0} + {row2, 48'd0};
        end
        else begin : gen_mul_generic
            logic [PROD_W-1:0] p_gen;
            always_ff @(posedge clk or negedge n_rst) begin
                if (!n_rst) begin
                    p_gen <= '0;
                end
                else if (flush) begin
                    p_gen <= '0;
                end
                else begin
                    p_gen <= PROD_W'(s0_a_m) * PROD_W'(s0_b_m);
                end
            end
            assign m1_prod_comb = p_gen;
        end
    endgenerate

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            m1_valid         <= 1'b0;
            m1_special       <= 1'b0;
            m1_special_res   <= '0;
            m1_special_flags <= '0;
            m1_p_sign        <= 1'b0;
            m1_c_sign        <= 1'b0;
            m1_p_exp         <= '0;
            m1_c_exp         <= '0;
            m1_c_sig         <= '0;
            m1_p_zero        <= 1'b0;
            m1_c_zero        <= 1'b0;
            m1_rm            <= '0;
            m1_dtag          <= 1'b0;
            m1_rd            <= '0;
        end
        else if (flush) begin
            m1_valid <= 1'b0;
        end
        else begin
            m1_valid         <= s0_valid;
            m1_special       <= s0_special;
            m1_special_res   <= s0_special_res;
            m1_special_flags <= s0_special_flags;
            m1_p_sign        <= s0_p_sign;
            m1_c_sign        <= s0_c_sign;
            m1_p_exp         <= s0_p_exp;
            m1_c_exp         <= s0_c_exp;
            m1_c_sig         <= s0_c_sig;
            m1_p_zero        <= s0_p_zero;
            m1_c_zero        <= s0_c_zero;
            m1_rm            <= s0_rm;
            m1_dtag          <= s0_dtag;
            m1_rd            <= s0_rd;
        end
    end

    // ---- Stage 1b (final product sum registered to s1_*) ----
    logic s1_valid;
    logic s1_special;
    logic [W-1:0] s1_special_res;
    logic [4:0] s1_special_flags;
    logic s1_p_sign;
    logic s1_c_sign;
    logic signed [EXP_EXT_W-1:0] s1_p_exp;
    logic signed [EXP_EXT_W-1:0] s1_c_exp;
    logic [PROD_W-1:0] s1_prod;
    logic [SIG_W-1:0]  s1_c_sig;
    logic s1_p_zero;
    logic s1_c_zero;
    logic [2:0] s1_rm;
    logic s1_dtag;
    logic [4:0] s1_rd;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid         <= 1'b0;
            s1_special       <= 1'b0;
            s1_special_res   <= '0;
            s1_special_flags <= '0;
            s1_p_sign        <= 1'b0;
            s1_c_sign        <= 1'b0;
            s1_p_exp         <= '0;
            s1_c_exp         <= '0;
            s1_prod          <= '0;
            s1_c_sig         <= '0;
            s1_p_zero        <= 1'b0;
            s1_c_zero        <= 1'b0;
            s1_rm            <= '0;
            s1_dtag          <= 1'b0;
            s1_rd            <= '0;
        end
        else if (flush) begin
            s1_valid <= 1'b0;
        end
        else begin
            s1_valid         <= m1_valid;
            s1_special       <= m1_special;
            s1_special_res   <= m1_special_res;
            s1_special_flags <= m1_special_flags;
            s1_p_sign        <= m1_p_sign;
            s1_c_sign        <= m1_c_sign;
            s1_p_exp         <= m1_p_exp;
            s1_c_exp         <= m1_c_exp;
            s1_prod          <= m1_prod_comb;
            s1_c_sig         <= m1_c_sig;
            s1_p_zero        <= m1_p_zero;
            s1_c_zero        <= m1_c_zero;
            s1_rm            <= m1_rm;
            s1_dtag          <= m1_dtag;
            s1_rd            <= m1_rd;
        end
    end

    // ---- Stage 2a-prep (exponent diff + shift control, registered to s1p_*) ----
    // Separates the exponent subtractor/comparator from the 163-bit alignment shifter.
    logic                        s1p_valid;
    logic                        s1p_special;
    logic [W-1:0]                s1p_special_res;
    logic [4:0]                  s1p_special_flags;
    logic                        s1p_p_sign;
    logic                        s1p_c_sign;
    logic                        s1p_eff_sub;
    logic signed [EXP_EXT_W-1:0] s1p_exp_top;
    logic [PROD_W-1:0]           s1p_prod;
    logic [SIG_W-1:0]            s1p_c_sig;
    logic                        s1p_p_zero;
    logic                        s1p_c_zero;
    (* max_fanout = 32 *) logic  s1p_shift_p;
    (* max_fanout = 32 *) logic [LZ_W-1:0] s1p_align_sh;
    (* max_fanout = 32 *) logic  s1p_align_sh_ovf;
    logic [2:0]                  s1p_rm;
    logic                        s1p_dtag;
    logic [4:0]                  s1p_rd;

    logic signed [EXP_EXT_W-1:0] exp_diff;
    logic signed [EXP_EXT_W-1:0] exp_top_c;
    logic signed [EXP_EXT_W-1:0] align_sh_s;
    logic                        shift_p;
    logic                        eff_sub_c;

    always_comb begin
        exp_diff   = s1_c_exp - s1_p_exp;
        eff_sub_c  = s1_p_sign ^ s1_c_sign;
        shift_p    = (exp_diff >= $signed(EXP_EXT_W'(2)));
        align_sh_s = shift_p ? (exp_diff - $signed(EXP_EXT_W'(1))) : ($signed(EXP_EXT_W'(1)) - exp_diff);

        if (s1_p_zero) begin
            exp_top_c = s1_c_exp;
        end
        else if (s1_c_zero) begin
            exp_top_c = s1_p_exp + $signed(EXP_EXT_W'(1));
        end
        else if (shift_p) begin
            exp_top_c = s1_c_exp;
        end
        else begin
            exp_top_c = s1_p_exp + $signed(EXP_EXT_W'(1));
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1p_valid         <= 1'b0;
            s1p_special       <= 1'b0;
            s1p_special_res   <= '0;
            s1p_special_flags <= '0;
            s1p_p_sign        <= 1'b0;
            s1p_c_sign        <= 1'b0;
            s1p_eff_sub       <= 1'b0;
            s1p_exp_top       <= '0;
            s1p_prod          <= '0;
            s1p_c_sig         <= '0;
            s1p_p_zero        <= 1'b0;
            s1p_c_zero        <= 1'b0;
            s1p_shift_p       <= 1'b0;
            s1p_align_sh      <= '0;
            s1p_align_sh_ovf  <= 1'b0;
            s1p_rm            <= '0;
            s1p_dtag          <= 1'b0;
            s1p_rd            <= '0;
        end
        else if (flush) begin
            s1p_valid <= 1'b0;
        end
        else begin
            s1p_valid         <= s1_valid;
            s1p_special       <= s1_special;
            s1p_special_res   <= s1_special_res;
            s1p_special_flags <= s1_special_flags;
            s1p_p_sign        <= s1_p_sign;
            s1p_c_sign        <= s1_c_sign;
            s1p_eff_sub       <= eff_sub_c;
            s1p_exp_top       <= exp_top_c;
            s1p_prod          <= s1_prod;
            s1p_c_sig         <= s1_c_sig;
            s1p_p_zero        <= s1_p_zero;
            s1p_c_zero        <= s1_c_zero;
            s1p_shift_p       <= shift_p;
            s1p_align_sh      <= align_sh_s[LZ_W-1:0];
            s1p_align_sh_ovf  <= (align_sh_s >= $signed(EXP_EXT_W'(ALIGN_W)));
            s1p_rm            <= s1_rm;
            s1p_dtag          <= s1_dtag;
            s1p_rd            <= s1_rd;
        end
    end

    // ---- Stage 2a (align right-shift, registered to s1a_*) ----
    // Separates the 163-bit alignment barrel shifter from the 164-bit add/sub carry chains.
    logic                        s1a_valid;
    logic                        s1a_special;
    logic [W-1:0]                s1a_special_res;
    logic [4:0]                  s1a_special_flags;
    logic                        s1a_p_sign;
    logic                        s1a_c_sign;
    logic                        s1a_eff_sub;
    logic signed [EXP_EXT_W-1:0] s1a_exp_top;
    logic [ALIGN_W-1:0]          s1a_p_aligned;
    logic [ALIGN_W-1:0]          s1a_c_aligned;
    logic [2:0]                  s1a_rm;
    logic                        s1a_dtag;
    logic [4:0]                  s1a_rd;

    logic [ALIGN_W-1:0]          p_raw, c_raw;
    logic [ALIGN_W-1:0]          align_in, align_out;
    logic [ALIGN_W-1:0]          p_aligned, c_aligned;

    always_comb begin
        p_raw     = {s1p_prod, {(ALIGN_W - PROD_W){1'b0}}};
        c_raw     = {s1p_c_sig, {(ALIGN_W - SIG_W){1'b0}}};
        align_in  = s1p_shift_p ? p_raw : c_raw;
        align_out = rshift_sticky(align_in, s1p_align_sh, s1p_align_sh_ovf);

        if (s1p_p_zero) begin
            p_aligned = '0;
            c_aligned = c_raw;
        end
        else if (s1p_c_zero) begin
            p_aligned = p_raw;
            c_aligned = '0;
        end
        else if (s1p_shift_p) begin
            c_aligned = c_raw;
            p_aligned = align_out;
        end
        else begin
            p_aligned = p_raw;
            c_aligned = align_out;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1a_valid         <= 1'b0;
            s1a_special       <= 1'b0;
            s1a_special_res   <= '0;
            s1a_special_flags <= '0;
            s1a_p_sign        <= 1'b0;
            s1a_c_sign        <= 1'b0;
            s1a_eff_sub       <= 1'b0;
            s1a_exp_top       <= '0;
            s1a_p_aligned     <= '0;
            s1a_c_aligned     <= '0;
            s1a_rm            <= '0;
            s1a_dtag          <= 1'b0;
            s1a_rd            <= '0;
        end
        else if (flush) begin
            s1a_valid <= 1'b0;
        end
        else begin
            s1a_valid         <= s1p_valid;
            s1a_special       <= s1p_special;
            s1a_special_res   <= s1p_special_res;
            s1a_special_flags <= s1p_special_flags;
            s1a_p_sign        <= s1p_p_sign;
            s1a_c_sign        <= s1p_c_sign;
            s1a_eff_sub       <= s1p_eff_sub;
            s1a_exp_top       <= s1p_exp_top;
            s1a_p_aligned     <= p_aligned;
            s1a_c_aligned     <= c_aligned;
            s1a_rm            <= s1p_rm;
            s1a_dtag          <= s1p_dtag;
            s1a_rd            <= s1p_rd;
        end
    end

    // ---- Stage 2b (parallel add / p-c / c-p, registered to s2_*) ----
    // Running p-c and c-p in parallel removes the second 163-bit negate carry chain.
    logic                        s2_valid;
    logic                        s2_special;
    logic [W-1:0]                s2_special_res;
    logic [4:0]                  s2_special_flags;
    logic                        s2_sign;
    logic signed [EXP_EXT_W-1:0] s2_exp_top;
    logic [ALIGN_W-1:0]          s2_mag;
    logic [2:0]                  s2_rm;
    logic                        s2_dtag;
    logic [4:0]                  s2_rd;

    wire [ALIGN_W:0] sum_add = {1'b0, s1a_p_aligned} + {1'b0, s1a_c_aligned};
    wire [ALIGN_W:0] sum_pm  = {1'b0, s1a_p_aligned} + {1'b0, ~s1a_c_aligned} + {{ALIGN_W{1'b0}}, 1'b1};
    wire [ALIGN_W:0] sum_cm  = {1'b0, s1a_c_aligned} + {1'b0, ~s1a_p_aligned} + {{ALIGN_W{1'b0}}, 1'b1};

    logic [ALIGN_W-1:0]          sum_c;
    logic signed [EXP_EXT_W-1:0] exp_top_s2;
    logic                        sign_c;

    always_comb begin
        exp_top_s2 = s1a_exp_top;
        if (!s1a_eff_sub) begin
            if (sum_add[ALIGN_W]) begin
                sum_c      = {sum_add[ALIGN_W:2], sum_add[1] | sum_add[0]};
                exp_top_s2 = s1a_exp_top + $signed(EXP_EXT_W'(1));
            end
            else begin
                sum_c = sum_add[ALIGN_W-1:0];
            end
            sign_c = s1a_p_sign;
        end
        else if (sum_pm[ALIGN_W]) begin
            sum_c  = sum_pm[ALIGN_W-1:0];
            sign_c = s1a_p_sign;
        end
        else begin
            sum_c  = sum_cm[ALIGN_W-1:0];
            sign_c = s1a_c_sign;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_valid         <= 1'b0;
            s2_special       <= 1'b0;
            s2_special_res   <= '0;
            s2_special_flags <= '0;
            s2_sign          <= 1'b0;
            s2_exp_top       <= '0;
            s2_mag           <= '0;
            s2_rm            <= '0;
            s2_dtag          <= 1'b0;
            s2_rd            <= '0;
        end
        else if (flush) begin
            s2_valid <= 1'b0;
        end
        else begin
            s2_valid         <= s1a_valid;
            s2_special       <= s1a_special;
            s2_special_res   <= s1a_special_res;
            s2_special_flags <= s1a_special_flags;
            s2_sign          <= sign_c;
            s2_exp_top       <= exp_top_s2;
            s2_mag           <= sum_c;
            s2_rm            <= s1a_rm;
            s2_dtag          <= s1a_dtag;
            s2_rd            <= s1a_rd;
        end
    end

    // ---- Stage 3 (normalize CLZ + left-shift, registered to s3_*) ----
    logic                        s3_valid;
    logic                        s3_special;
    logic [W-1:0]                s3_special_res;
    logic [4:0]                  s3_special_flags;
    logic                        s3_sign;
    logic                        s3_mag_zero;
    logic                        s3_single_mode;
    logic signed [EXP_EXT_W-1:0] s3_e_biased;
    logic [ALIGN_W-1:0]          s3_mag_norm;
    logic [2:0]                  s3_rm;
    logic                        s3_dtag;
    logic [4:0]                  s3_rd;

    logic                        c3_single_mode;
    logic [LZ_W-1:0]             c3_lz;
    logic [ALIGN_W-1:0]          c3_mag_norm;
    logic signed [EXP_EXT_W-1:0] c3_bias_eff;
    logic signed [EXP_EXT_W-1:0] c3_e_biased;

    always_comb begin
        c3_single_mode = (EXP_W == 11) && !s2_dtag;
        c3_bias_eff    = c3_single_mode ? $signed(EXP_EXT_W'(127)) : $signed(EXP_EXT_W'(BIAS));
        c3_lz          = clz_align(s2_mag);
        c3_mag_norm    = lshift_align(s2_mag, c3_lz);
        c3_e_biased    = (s2_exp_top - $signed(EXP_EXT_W'({1'b0, c3_lz}))) + c3_bias_eff;
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s3_valid         <= 1'b0;
            s3_special       <= 1'b0;
            s3_special_res   <= '0;
            s3_special_flags <= '0;
            s3_sign          <= 1'b0;
            s3_mag_zero      <= 1'b0;
            s3_single_mode   <= 1'b0;
            s3_e_biased      <= '0;
            s3_mag_norm      <= '0;
            s3_rm            <= '0;
            s3_dtag          <= 1'b0;
            s3_rd            <= '0;
        end
        else if (flush) begin
            s3_valid <= 1'b0;
        end
        else begin
            s3_valid         <= s2_valid;
            s3_special       <= s2_special;
            s3_special_res   <= s2_special_res;
            s3_special_flags <= s2_special_flags;
            s3_sign          <= s2_sign;
            s3_mag_zero      <= (s2_mag == '0);
            s3_single_mode   <= c3_single_mode;
            s3_e_biased      <= c3_e_biased;
            s3_mag_norm      <= c3_mag_norm;
            s3_rm            <= s2_rm;
            s3_dtag          <= s2_dtag;
            s3_rd            <= s2_rd;
        end
    end

    // ---- Stage 4a (normal round + subnormal right-shift, registered to s4a_*) ----
    // Breaks subnormal barrel shifter from final rounding adder.
    logic                        s4a_valid;
    logic                        s4a_special;
    logic [W-1:0]                s4a_special_res;
    logic [4:0]                  s4a_special_flags;
    logic                        s4a_sign;
    logic                        s4a_mag_zero;
    logic                        s4a_single_mode;
    logic signed [EXP_EXT_W-1:0] s4a_e_biased;
    logic signed [EXP_EXT_W-1:0] s4a_e_unb_rnd;
    logic                        s4a_ovf_n;
    logic                        s4a_inexact_n;
    logic                        s4a_tiny_after_round;
    logic [SIG_W:0]              s4a_sig_rn;
    logic [ALIGN_W-1:0]          s4a_mag_sub;
    logic [2:0]                  s4a_rm;
    logic                        s4a_dtag;
    logic [4:0]                  s4a_rd;

    logic [SIG_W:0]              c4a_sig_rn;
    logic                        c4a_ovf_n;
    logic                        c4a_inexact_n;
    logic signed [EXP_EXT_W-1:0] c4a_e_unb_rnd;
    logic                        c4a_tiny_after_round;
    logic [ALIGN_W-1:0]          c4a_mag_sub;

    always_comb begin
        logic [SIG_W-1:0]            sig_n;
        logic [SIG_W:0]              sig_p1;
        logic                        sig_all_ones;
        logic                        g_n;
        logic                        st_n;
        logic                        inc_n;
        logic signed [EXP_EXT_W-1:0] sub_sh_s;

        if (s3_single_mode) begin
            sig_n = {{(SIG_W-24){1'b0}}, s3_mag_norm[ALIGN_W-1 -: 24]};
            g_n   = s3_mag_norm[ALIGN_W - 25];
            st_n  = |s3_mag_norm[ALIGN_W - 26 : 0];
        end
        else begin
            sig_n = s3_mag_norm[ALIGN_W-1 -: SIG_W];
            g_n   = s3_mag_norm[ALIGN_W - SIG_W - 1];
            st_n  = |s3_mag_norm[ALIGN_W - SIG_W - 2 : 0];
        end

        // Precompute sig_n + 1 and overflow detect in parallel with the wide sticky OR tree.
        sig_p1               = {1'b0, sig_n} + {{SIG_W{1'b0}}, 1'b1};
        sig_all_ones         = s3_single_mode ? (&sig_n[23:0]) : (&sig_n);
        c4a_inexact_n        = g_n | st_n;
        inc_n                = round_up(s3_sign, sig_n[0], g_n, st_n, s3_rm);
        c4a_sig_rn           = inc_n ? sig_p1 : {1'b0, sig_n};
        c4a_ovf_n            = inc_n && sig_all_ones;
        c4a_e_unb_rnd        = c4a_ovf_n ? (s3_e_biased + $signed(EXP_EXT_W'(1))) : s3_e_biased;
        c4a_tiny_after_round = (c4a_e_unb_rnd < $signed(EXP_EXT_W'(1)));

        sub_sh_s    = $signed(EXP_EXT_W'(1)) - s3_e_biased;
        c4a_mag_sub = rshift_sticky(s3_mag_norm, sub_sh_s[LZ_W-1:0], sub_sh_s >= $signed(EXP_EXT_W'(ALIGN_W)));
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s4a_valid            <= 1'b0;
            s4a_special          <= 1'b0;
            s4a_special_res      <= '0;
            s4a_special_flags    <= '0;
            s4a_sign             <= 1'b0;
            s4a_mag_zero         <= 1'b0;
            s4a_single_mode      <= 1'b0;
            s4a_e_biased         <= '0;
            s4a_e_unb_rnd        <= '0;
            s4a_ovf_n            <= 1'b0;
            s4a_inexact_n        <= 1'b0;
            s4a_tiny_after_round <= 1'b0;
            s4a_sig_rn           <= '0;
            s4a_mag_sub          <= '0;
            s4a_rm               <= '0;
            s4a_dtag             <= 1'b0;
            s4a_rd               <= '0;
        end
        else if (flush) begin
            s4a_valid <= 1'b0;
        end
        else begin
            s4a_valid            <= s3_valid;
            s4a_special          <= s3_special;
            s4a_special_res      <= s3_special_res;
            s4a_special_flags    <= s3_special_flags;
            s4a_sign             <= s3_sign;
            s4a_mag_zero         <= s3_mag_zero;
            s4a_single_mode      <= s3_single_mode;
            s4a_e_biased         <= s3_e_biased;
            s4a_e_unb_rnd        <= c4a_e_unb_rnd;
            s4a_ovf_n            <= c4a_ovf_n;
            s4a_inexact_n        <= c4a_inexact_n;
            s4a_tiny_after_round <= c4a_tiny_after_round;
            s4a_sig_rn           <= c4a_sig_rn;
            s4a_mag_sub          <= c4a_mag_sub;
            s4a_rm               <= s3_rm;
            s4a_dtag             <= s3_dtag;
            s4a_rd               <= s3_rd;
        end
    end

    // ---- Stage 4b (subnormal round + final pack) ----
    logic [W-1:0] res_c;
    logic [4:0]   flags_c;

    always_comb begin
        logic signed [EXP_EXT_W-1:0] max_exp_eff;
        logic [SIG_W-1:0]            sig_sub;
        logic                        g_sub;
        logic                        st_sub;
        logic                        inc_sub;
        logic [SIG_W:0]              sig_rsub;

        max_exp_eff = s4a_single_mode ? $signed(EXP_EXT_W'(255)) : $signed(EXP_EXT_W'(MAX_EXP));
        res_c       = '0;
        flags_c     = '0;

        if (s4a_single_mode) begin
            sig_sub = {{(SIG_W-24){1'b0}}, s4a_mag_sub[ALIGN_W-1 -: 24]};
            g_sub   = s4a_mag_sub[ALIGN_W - 25];
            st_sub  = |s4a_mag_sub[ALIGN_W - 26 : 0];
        end
        else begin
            sig_sub = s4a_mag_sub[ALIGN_W-1 -: SIG_W];
            g_sub   = s4a_mag_sub[ALIGN_W - SIG_W - 1];
            st_sub  = |s4a_mag_sub[ALIGN_W - SIG_W - 2 : 0];
        end

        inc_sub  = round_up(s4a_sign, sig_sub[0], g_sub, st_sub, s4a_rm);
        sig_rsub = {1'b0, sig_sub} + {{SIG_W{1'b0}}, inc_sub};

        if (s4a_special) begin
            flags_c = s4a_special_flags;
            if (s4a_single_mode) begin
                if (&s4a_special_res[W-2 -: EXP_W]) begin
                    if (s4a_special_res[MAN_W-1:0] != '0) begin
                        res_c = {{(W-32){1'b1}}, CANON_NAN_S};
                    end
                    else begin
                        res_c = {{(W-32){1'b1}}, s4a_special_res[W-1], 8'hFF, 23'd0};
                    end
                end
                else begin
                    res_c = {{(W-32){1'b1}}, s4a_special_res[W-1], 31'd0};
                end
            end
            else begin
                res_c = s4a_special_res;
            end
        end
        else if (s4a_mag_zero) begin
            if (s4a_single_mode) begin
                res_c = {{(W-32){1'b1}}, (s4a_rm == RM_RDN), 31'd0};
            end
            else begin
                res_c = {(s4a_rm == RM_RDN), {(W-1){1'b0}}};
            end
        end
        else if (s4a_e_unb_rnd >= max_exp_eff) begin
            flags_c[FFLAG_OF] = 1'b1;
            flags_c[FFLAG_NX] = 1'b1;
            if (s4a_single_mode) begin
                res_c = overflow_to_inf(s4a_sign, s4a_rm)
                    ? {{(W-32){1'b1}}, s4a_sign, 8'hFF, 23'd0}
                    : {{(W-32){1'b1}}, s4a_sign, 8'hFE, 23'h7FFFFF};
            end
            else begin
                res_c = overflow_to_inf(s4a_sign, s4a_rm)
                    ? {s4a_sign, {EXP_W{1'b1}}, {MAN_W{1'b0}}}
                    : {s4a_sign, {(EXP_W-1){1'b1}}, 1'b0, {MAN_W{1'b1}}};
            end
        end
        else if (s4a_e_biased >= $signed(EXP_EXT_W'(1))) begin
            flags_c[FFLAG_NX] = s4a_inexact_n;
            if (s4a_single_mode) begin
                res_c = s4a_ovf_n
                    ? {{(W-32){1'b1}}, s4a_sign, s4a_e_unb_rnd[7:0], s4a_sig_rn[23:1]}
                    : {{(W-32){1'b1}}, s4a_sign, s4a_e_biased[7:0], s4a_sig_rn[22:0]};
            end
            else begin
                res_c = s4a_ovf_n
                    ? {s4a_sign, s4a_e_unb_rnd[EXP_W-1:0], s4a_sig_rn[SIG_W-1:1]}
                    : {s4a_sign, s4a_e_biased[EXP_W-1:0], s4a_sig_rn[MAN_W-1:0]};
            end
        end
        else begin
            flags_c[FFLAG_NX] = g_sub | st_sub;
            flags_c[FFLAG_UF] = s4a_tiny_after_round & (g_sub | st_sub);
            if (s4a_single_mode) begin
                res_c = sig_rsub[23]
                    ? {{(W-32){1'b1}}, s4a_sign, 8'd1, sig_rsub[22:0]}
                    : {{(W-32){1'b1}}, s4a_sign, 8'd0, sig_rsub[22:0]};
            end
            else begin
                res_c = sig_rsub[MAN_W]
                    ? {s4a_sign, EXP_W'(1), sig_rsub[MAN_W-1:0]}
                    : {s4a_sign, {EXP_W{1'b0}}, sig_rsub[MAN_W-1:0]};
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            valid_out         <= 1'b0;
            res_out           <= '0;
            fflags_out        <= '0;
            is_double_tag_out <= 1'b0;
            rd_out            <= '0;
        end
        else if (flush) begin
            valid_out <= 1'b0;
        end
        else begin
            valid_out         <= s4a_valid;
            res_out           <= res_c;
            fflags_out        <= flags_c;
            is_double_tag_out <= s4a_dtag;
            rd_out            <= s4a_rd;
        end
    end
endmodule
