`include "nova_pkg.vh"

// Iterative radix-2 (1 bit/cycle, shared single 58-bit subtracter) IEEE-754
// single & double precision FDIV & FSQRT unit.
// Registers inputs in DS_IDLE and shares a 2-stage unpack/CLZ + shift path
// across DS_CLZ_A/DS_SH_A/DS_CLZ_B/DS_SH_B for high Fmax and minimal LUT usage.
// Latency: 35 cycles for FDIV.S (34 FSQRT.S), 63 cycles for FDIV.D (62 FSQRT.D).
module nova_fpu_divsqrt #(
    parameter int TAG_W = 8
) (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              flush,
    input  logic              in_valid,
    output logic              in_ready,
    input  nova_pkg::fpu_op_t in_op,
    input  logic              in_double,
    input  logic [2:0]        in_rm,
    input  logic [63:0]       in_a,
    input  logic [63:0]       in_b,
    input  logic [TAG_W-1:0]  in_tag,
    output logic              out_valid,
    output logic [63:0]       out_result,
    output logic [4:0]        out_fflags,
    output logic [TAG_W-1:0]  out_tag
);
    import nova_pkg::*;

    typedef struct packed {
        logic        sign;
        logic [10:0] e_raw;
        logic [51:0] f;
        logic        e_z;
        logic        is_nan;
        logic        is_snan;
        logic        is_inf;
        logic        is_zero;
        logic [5:0]  lz;
    } unpacked_pre_t;

    typedef struct packed {
        logic               sign;
        logic [52:0]        sig;
        logic signed [12:0] exp;
        logic               is_nan;
        logic               is_snan;
        logic               is_inf;
        logic               is_zero;
    } unpacked_fp_t;

    typedef struct packed {
        logic [63:0] res;
        logic [4:0]  flags;
    } packed_fp_t;

    function automatic logic [2:0] clz8(input logic [7:0] b);
        if (b[7])      return 3'd0;
        else if (b[6]) return 3'd1;
        else if (b[5]) return 3'd2;
        else if (b[4]) return 3'd3;
        else if (b[3]) return 3'd4;
        else if (b[2]) return 3'd5;
        else if (b[1]) return 3'd6;
        else           return 3'd7;
    endfunction

    function automatic logic [5:0] clz52(input logic [51:0] val);
        logic [55:0] padded;
        logic [6:0]  grp_nz;
        logic [2:0]  grp_idx;
        logic [7:0]  sel_byte;

        padded = {val, 4'b0};
        for (int g = 0; g < 7; g++) begin
            grp_nz[g] = |padded[55 - g*8 -: 8];
        end

        if (grp_nz[0])      begin grp_idx = 3'd0; sel_byte = padded[55:48]; end
        else if (grp_nz[1]) begin grp_idx = 3'd1; sel_byte = padded[47:40]; end
        else if (grp_nz[2]) begin grp_idx = 3'd2; sel_byte = padded[39:32]; end
        else if (grp_nz[3]) begin grp_idx = 3'd3; sel_byte = padded[31:24]; end
        else if (grp_nz[4]) begin grp_idx = 3'd4; sel_byte = padded[23:16]; end
        else if (grp_nz[5]) begin grp_idx = 3'd5; sel_byte = padded[15:8];  end
        else if (grp_nz[6]) begin grp_idx = 3'd6; sel_byte = padded[7:0];   end
        else                return 6'd52;

        return {grp_idx, clz8(sel_byte)};
    endfunction

    function automatic logic round_inc(
        input logic [2:0] rm,
        input logic       sign,
        input logic       lsb,
        input logic       round_bit,
        input logic       sticky
    );
        case (rm)
            RM_RNE:  return round_bit && (sticky || lsb);
            RM_RTZ:  return 1'b0;
            RM_RDN:  return sign && (round_bit || sticky);
            RM_RUP:  return !sign && (round_bit || sticky);
            RM_RMM:  return round_bit;
            default: return 1'b0;
        endcase
    endfunction

    function automatic unpacked_pre_t unpack_pre(
        input logic [63:0] raw,
        input logic        is_double
    );
        unpacked_pre_t p;
        logic [31:0]   s;
        logic          e_all1;

        p = '0;
        s = (raw[63:32] == 32'hffff_ffff) ? raw[31:0] : FP32_QNAN;
        if (is_double) begin
            p.sign  = raw[63];
            p.e_raw = raw[62:52];
            p.f     = raw[51:0];
            e_all1  = (p.e_raw == 11'h7ff);
            p.e_z   = (p.e_raw == 11'd0);
        end
        else begin
            p.sign  = s[31];
            p.e_raw = {3'd0, s[30:23]};
            p.f     = {s[22:0], 29'd0};
            e_all1  = (s[30:23] == 8'hff);
            p.e_z   = (s[30:23] == 8'd0);
        end
        p.is_zero = p.e_z && (p.f == 52'd0);
        p.is_inf  = e_all1 && (p.f == 52'd0);
        p.is_nan  = e_all1 && (p.f != 52'd0);
        p.is_snan = p.is_nan && !p.f[51];
        p.lz      = clz52(p.f);
        return p;
    endfunction

    function automatic unpacked_fp_t unpack_shift(
        input unpacked_pre_t p,
        input logic          is_double
    );
        unpacked_fp_t u;

        u         = '0;
        u.sign    = p.sign;
        u.is_zero = p.is_zero;
        u.is_inf  = p.is_inf;
        u.is_nan  = p.is_nan;
        u.is_snan = p.is_snan;
        if (p.is_zero) begin
            u.sig = 53'd0;
            u.exp = 13'sd0;
        end
        else if (p.e_z) begin
            u.sig = {p.f, 1'b0} << p.lz;
            u.exp = (is_double ? -13'sd1022 : -13'sd126) - $signed({7'd0, p.lz}) - 13'sd1;
        end
        else begin
            u.sig = {1'b1, p.f};
            u.exp = $signed({2'b0, p.e_raw}) - (is_double ? 13'sd1023 : 13'sd127);
        end
        return u;
    endfunction

    typedef enum logic [3:0] {
        DS_IDLE    = 4'd0,
        DS_CLZ_A   = 4'd1,
        DS_SH_A    = 4'd2,
        DS_CLZ_B   = 4'd3,
        DS_SH_B    = 4'd4,
        DS_SETUP   = 4'd5,
        DS_RUN     = 4'd6,
        DS_PACK1A  = 4'd7,
        DS_PACK1B  = 4'd8,
        DS_RND     = 4'd9,
        DS_PACK2   = 4'd10
    } state_t;

    (* fsm_encoding = "one_hot" *) (* max_fanout = 16 *) state_t state;
    (* max_fanout = 16 *) logic   is_sqrt_r;
    logic               is_double_r, spec_valid_r, sign_r;
    logic [2:0]         rm_r;
    logic [TAG_W-1:0]   tag_r;
    logic [63:0]        raw_a_r, raw_b_r, unpack_raw_r;
    unpacked_pre_t      prep_r;
    unpacked_fp_t       ua_r, ub_r;
    logic [63:0]        spec_res_r;
    logic [4:0]         spec_flags_r;
    logic signed [13:0] exp_r;
    logic [5:0]         iters_r;
    logic [57:0]        rem_r;
    logic [55:0]        div_r;
    logic [55:0]        quot_r;
    logic [55:0]        rad_r;

    // Pipeline registers between DS_PACK1A -> DS_PACK1B -> DS_RND -> DS_PACK2
    logic [55:0]        p1a_q_norm_r;
    logic [5:0]         p1a_rsh6_r;
    logic               p1a_rsh_over_r;
    logic               p1a_rem_nz_r;
    logic [55:0]        p1_eff_q_r;
    logic               p1_eff_rem_nz_r;
    logic               p1_is_sub_r;
    logic signed [13:0] p1_biased_e_r;
    logic               p1_u_tiny_r;
    logic [52:0]        p2_mant_rnd_r;
    logic               p2_inx_r;

    assign in_ready = (state == DS_IDLE);

    // Single shared 2-stage unpack/normalize path driven directly from 0-level FF unpack_raw_r
    unpacked_pre_t unpack_pre_out;
    unpacked_fp_t  unpack_sh_out;
    assign unpack_pre_out = unpack_pre(unpack_raw_r, is_double_r);
    assign unpack_sh_out  = unpack_shift(prep_r, is_double_r);

    // Dedicated 58-bit restoring subtractors for FDIV and FSQRT (0-LUT before CARRY4!)
    logic [57:0] div_diff, sqrt_diff, step_a, step_diff;
    logic        step_q;

    always_comb begin
        div_diff  = rem_r - {2'b0, div_r};
        sqrt_diff = {rem_r[55:0], rad_r[55:54]} - {quot_r, 2'b01};
        step_a    = is_sqrt_r ? {rem_r[55:0], rad_r[55:54]} : rem_r;
        step_diff = is_sqrt_r ? sqrt_diff : div_diff;
        step_q    = is_sqrt_r ? !sqrt_diff[57] : !div_diff[57];
    end

    // DS_PACK1A combinational: biased exponent, shift amount, rem_nz, tininess pre-check
    logic [55:0]        p1a_q_norm_c;
    logic [5:0]         p1a_rsh6_c;
    logic               p1a_rsh_over_c;
    logic               p1a_rem_nz_c;
    logic               p1_is_sub_c;
    logic signed [13:0] p1_biased_e_c;
    logic               p1_u_tiny_c;

    always_comb begin
        logic signed [13:0] bias, rsh_s, max_rsh;
        logic               u_rb, u_sb, u_inc, u_all1;

        p1a_q_norm_c   = is_double_r ? quot_r : {quot_r[27:0], 28'd0};
        bias           = is_double_r ? 14'sd1023 : 14'sd127;
        p1_biased_e_c  = exp_r + bias;
        p1_is_sub_c    = (p1_biased_e_c <= 14'sd0);
        rsh_s          = 14'sd1 - p1_biased_e_c;
        max_rsh        = is_double_r ? 14'sd55 : 14'sd26;
        p1a_rsh6_c     = rsh_s[5:0];
        p1a_rsh_over_c = (rsh_s > max_rsh);
        p1a_rem_nz_c   = (rem_r != 58'd0);

        if (is_double_r) begin
            u_rb   = p1a_q_norm_c[2];
            u_sb   = (|p1a_q_norm_c[1:0]) || p1a_rem_nz_c;
            u_inc  = round_inc(rm_r, sign_r, p1a_q_norm_c[3], u_rb, u_sb);
            u_all1 = (p1a_q_norm_c[54:3] == 52'hfffff_ffff_ffff);
        end
        else begin
            u_rb   = p1a_q_norm_c[31];
            u_sb   = (|p1a_q_norm_c[30:28]) || p1a_rem_nz_c;
            u_inc  = round_inc(rm_r, sign_r, p1a_q_norm_c[32], u_rb, u_sb);
            u_all1 = (p1a_q_norm_c[54:32] == 23'h7f_ffff);
        end
        p1_u_tiny_c = (p1_biased_e_c < 14'sd0) || !(u_all1 && u_inc);
    end

    // DS_PACK1B combinational: 56-bit subnormal right shift + sticky mask from registered rsh6
    logic [55:0] p1_eff_q_c;
    logic        p1_eff_rem_nz_c;

    always_comb begin
        logic [55:0] sub_mask, sub_q;
        logic        sub_lost;
        for (int i = 0; i < 56; i++) begin
            sub_mask[i] = (6'(i) < p1a_rsh6_r);
        end
        if (p1a_rsh_over_r) begin
            sub_q    = 56'd0;
            sub_lost = 1'b1;
        end
        else begin
            sub_q    = p1a_q_norm_r >> p1a_rsh6_r;
            sub_lost = |(p1a_q_norm_r & sub_mask);
        end
        p1_eff_q_c      = p1_is_sub_r ? sub_q : p1a_q_norm_r;
        p1_eff_rem_nz_c = p1a_rem_nz_r || (p1_is_sub_r && sub_lost);
    end

    // DS_RND combinational: round_inc + single 53-bit increment adder
    logic [52:0] p2_mant_rnd_c;
    logic        p2_inx_c;

    always_comb begin
        logic [52:0] mant_in;
        logic        lsb, rb, sb, inc;

        if (is_double_r) begin
            mant_in       = {1'b0, p1_eff_q_r[54:3]};
            lsb           = p1_eff_q_r[3];
            rb            = p1_eff_q_r[2];
            sb            = (|p1_eff_q_r[1:0]) || p1_eff_rem_nz_r;
            inc           = round_inc(rm_r, sign_r, lsb, rb, sb);
            p2_mant_rnd_c = mant_in + {52'd0, inc};
        end
        else begin
            mant_in       = {1'b0, p1_eff_q_r[54:32], 29'd0};
            lsb           = p1_eff_q_r[32];
            rb            = p1_eff_q_r[31];
            sb            = (|p1_eff_q_r[30:0]) || p1_eff_rem_nz_r;
            inc           = round_inc(rm_r, sign_r, lsb, rb, sb);
            p2_mant_rnd_c = mant_in + (inc ? (53'd1 << 29) : 53'd0);
        end
        p2_inx_c = rb || sb;
    end

    // DS_PACK2 combinational: exponent carry, overflow/underflow pack
    packed_fp_t pack_out;

    always_comb begin
        logic signed [13:0] emax, e_out;
        logic               to_max;

        pack_out = '0;
        emax     = is_double_r ? 14'sd2047 : 14'sd255;
        e_out    = p1_biased_e_r + {13'd0, p2_mant_rnd_r[52]};
        to_max   = (rm_r == RM_RTZ) || (rm_r == RM_RDN && !sign_r) || (rm_r == RM_RUP && sign_r);

        if (spec_valid_r) begin
            pack_out.res   = spec_res_r;
            pack_out.flags = spec_flags_r;
        end
        else if (!p1_is_sub_r) begin
            if (e_out >= emax) begin
                if (is_double_r) begin
                    pack_out.res = to_max ? {sign_r, 11'h7fe, 52'hfffff_ffff_ffff}
                                          : {sign_r, 11'h7ff, 52'd0};
                end
                else begin
                    pack_out.res = to_max ? {32'hffff_ffff, sign_r, 8'hfe, 23'h7f_ffff}
                                          : {32'hffff_ffff, sign_r, 8'hff, 23'd0};
                end
                pack_out.flags = 5'b00101;
            end
            else begin
                if (is_double_r) begin
                    pack_out.res = {sign_r, e_out[10:0], p2_mant_rnd_r[51:0]};
                end
                else begin
                    pack_out.res = {32'hffff_ffff, sign_r, e_out[7:0], p2_mant_rnd_r[51:29]};
                end
                pack_out.flags = {4'd0, p2_inx_r};
            end
        end
        else begin
            if (p2_mant_rnd_r[52]) begin
                pack_out.res   = is_double_r ? {sign_r, 11'd1, 52'd0}
                                             : {32'hffff_ffff, sign_r, 8'd1, 23'd0};
                pack_out.flags = {3'd0, p2_inx_r && p1_u_tiny_r, p2_inx_r};
            end
            else begin
                if (is_double_r) begin
                    pack_out.res = {sign_r, 11'd0, p2_mant_rnd_r[51:0]};
                end
                else begin
                    pack_out.res = {32'hffff_ffff, sign_r, 8'd0, p2_mant_rnd_r[51:29]};
                end
                pack_out.flags = {3'd0, p2_inx_r, p2_inx_r};
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state           <= DS_IDLE;
            is_sqrt_r       <= 1'b0;
            is_double_r     <= 1'b0;
            rm_r            <= RM_RNE;
            tag_r           <= '0;
            raw_a_r         <= 64'd0;
            raw_b_r         <= 64'd0;
            unpack_raw_r    <= 64'd0;
            prep_r          <= '0;
            ua_r            <= '0;
            ub_r            <= '0;
            spec_valid_r    <= 1'b0;
            spec_res_r      <= 64'd0;
            spec_flags_r    <= 5'd0;
            sign_r          <= 1'b0;
            exp_r           <= 14'sd0;
            iters_r         <= 6'd0;
            rem_r           <= 58'd0;
            div_r           <= 56'd0;
            quot_r          <= 56'd0;
            rad_r           <= 56'd0;
            p1a_q_norm_r    <= 56'd0;
            p1a_rsh6_r      <= 6'd0;
            p1a_rsh_over_r  <= 1'b0;
            p1a_rem_nz_r    <= 1'b0;
            p1_eff_q_r      <= 56'd0;
            p1_eff_rem_nz_r <= 1'b0;
            p1_is_sub_r     <= 1'b0;
            p1_biased_e_r   <= 14'sd0;
            p1_u_tiny_r     <= 1'b0;
            p2_mant_rnd_r   <= 53'd0;
            p2_inx_r        <= 1'b0;
            out_valid       <= 1'b0;
            out_result      <= 64'd0;
            out_fflags      <= 5'd0;
            out_tag         <= '0;
        end
        else if (flush) begin
            state     <= DS_IDLE;
            out_valid <= 1'b0;
        end
        else begin
            out_valid <= 1'b0;
            case (state)
                DS_IDLE: begin
                    is_sqrt_r    <= (in_op == FPU_FSQRT);
                    is_double_r  <= in_double;
                    rm_r         <= in_rm;
                    tag_r        <= in_tag;
                    raw_a_r      <= in_a;
                    raw_b_r      <= in_b;
                    unpack_raw_r <= in_a;
                    spec_valid_r <= 1'b0;
                    spec_res_r   <= 64'd0;
                    spec_flags_r <= 5'd0;
                    if (in_valid) begin
                        state <= DS_CLZ_A;
                    end
                end

                DS_CLZ_A: begin
                    prep_r <= unpack_pre_out;
                    state  <= DS_SH_A;
                end

                DS_SH_A: begin
                    ua_r         <= unpack_sh_out;
                    unpack_raw_r <= raw_b_r;
                    state        <= is_sqrt_r ? DS_SETUP : DS_CLZ_B;
                end

                DS_CLZ_B: begin
                    prep_r <= unpack_pre_out;
                    state  <= DS_SH_B;
                end

                DS_SH_B: begin
                    ub_r  <= unpack_sh_out;
                    state <= DS_SETUP;
                end

                DS_SETUP: begin
                    logic [63:0] qnan_out;
                    qnan_out = is_double_r ? FP64_QNAN : {32'hffff_ffff, FP32_QNAN};

                    if (is_sqrt_r) begin
                        sign_r <= ua_r.sign;
                        if (ua_r.is_nan) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= qnan_out;
                            spec_flags_r <= {ua_r.is_snan, 4'd0};
                            state        <= DS_PACK2;
                        end
                        else if (ua_r.is_zero) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= is_double_r ? {ua_r.sign, 63'd0}
                                                        : {32'hffff_ffff, ua_r.sign, 31'd0};
                            state        <= DS_PACK2;
                        end
                        else if (ua_r.sign) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= qnan_out;
                            spec_flags_r <= 5'b10000;
                            state        <= DS_PACK2;
                        end
                        else if (ua_r.is_inf) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= is_double_r ? {1'b0, 11'h7ff, 52'd0}
                                                        : {32'hffff_ffff, 1'b0, 8'hff, 23'd0};
                            state        <= DS_PACK2;
                        end
                        else begin
                            logic odd_e;
                            logic signed [13:0] a_e14;
                            odd_e   = ua_r.exp[0];
                            a_e14   = $signed({ua_r.exp[12], ua_r.exp});
                            exp_r   <= odd_e ? ((a_e14 - 14'sd1) >>> 1) : (a_e14 >>> 1);
                            rem_r   <= 58'd0;
                            quot_r  <= 56'd0;
                            rad_r   <= odd_e ? {ua_r.sig, 3'd0} : {1'b0, ua_r.sig, 2'd0};
                            iters_r <= is_double_r ? 6'd56 : 6'd28;
                            state   <= DS_RUN;
                        end
                    end
                    else begin
                        logic q_sgn;
                        q_sgn  = ua_r.sign ^ ub_r.sign;
                        sign_r <= q_sgn;
                        if (ua_r.is_nan || ub_r.is_nan) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= qnan_out;
                            spec_flags_r <= {ua_r.is_snan || ub_r.is_snan, 4'd0};
                            state        <= DS_PACK2;
                        end
                        else if ((ua_r.is_zero && ub_r.is_zero) || (ua_r.is_inf && ub_r.is_inf)) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= qnan_out;
                            spec_flags_r <= 5'b10000;
                            state        <= DS_PACK2;
                        end
                        else if (ub_r.is_zero) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= is_double_r ? {q_sgn, 11'h7ff, 52'd0}
                                                        : {32'hffff_ffff, q_sgn, 8'hff, 23'd0};
                            spec_flags_r <= ua_r.is_inf ? 5'd0 : 5'b01000;
                            state        <= DS_PACK2;
                        end
                        else if (ua_r.is_inf) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= is_double_r ? {q_sgn, 11'h7ff, 52'd0}
                                                        : {32'hffff_ffff, q_sgn, 8'hff, 23'd0};
                            state        <= DS_PACK2;
                        end
                        else if (ua_r.is_zero || ub_r.is_inf) begin
                            spec_valid_r <= 1'b1;
                            spec_res_r   <= is_double_r ? {q_sgn, 63'd0}
                                                        : {32'hffff_ffff, q_sgn, 31'd0};
                            state        <= DS_PACK2;
                        end
                        else begin
                            logic a_lt_b;
                            logic signed [13:0] diff_e;
                            a_lt_b  = (ua_r.sig < ub_r.sig);
                            diff_e  = $signed({ua_r.exp[12], ua_r.exp}) - $signed({ub_r.exp[12], ub_r.exp});
                            exp_r   <= a_lt_b ? (diff_e - 14'sd1) : diff_e;
                            rem_r   <= a_lt_b ? {4'd0, ua_r.sig, 1'b0} : {5'd0, ua_r.sig};
                            div_r   <= {3'd0, ub_r.sig};
                            quot_r  <= 56'd0;
                            iters_r <= is_double_r ? 6'd56 : 6'd28;
                            state   <= DS_RUN;
                        end
                    end
                end

                DS_RUN: begin
                    if (is_sqrt_r) begin
                        rem_r  <= step_q ? step_diff : step_a;
                        quot_r <= {quot_r[54:0], step_q};
                        rad_r  <= {rad_r[53:0], 2'd0};
                    end
                    else begin
                        rem_r  <= step_q ? {step_diff[56:0], 1'b0} : {rem_r[56:0], 1'b0};
                        quot_r <= {quot_r[54:0], step_q};
                    end

                    if (iters_r == 6'd1) begin
                        state <= DS_PACK1A;
                    end
                    else begin
                        iters_r <= iters_r - 6'd1;
                    end
                end

                DS_PACK1A: begin
                    p1a_q_norm_r   <= p1a_q_norm_c;
                    p1a_rsh6_r     <= p1a_rsh6_c;
                    p1a_rsh_over_r <= p1a_rsh_over_c;
                    p1a_rem_nz_r   <= p1a_rem_nz_c;
                    p1_is_sub_r    <= p1_is_sub_c;
                    p1_biased_e_r  <= p1_biased_e_c;
                    p1_u_tiny_r    <= p1_u_tiny_c;
                    state          <= DS_PACK1B;
                end

                DS_PACK1B: begin
                    p1_eff_q_r      <= p1_eff_q_c;
                    p1_eff_rem_nz_r <= p1_eff_rem_nz_c;
                    state           <= DS_RND;
                end

                DS_RND: begin
                    p2_mant_rnd_r <= p2_mant_rnd_c;
                    p2_inx_r      <= p2_inx_c;
                    state         <= DS_PACK2;
                end

                DS_PACK2: begin
                    out_valid  <= 1'b1;
                    out_result <= pack_out.res;
                    out_fflags <= pack_out.flags;
                    out_tag    <= tag_r;
                    state      <= DS_IDLE;
                end

                default: begin
                    state <= DS_IDLE;
                end
            endcase
        end
    end
endmodule
