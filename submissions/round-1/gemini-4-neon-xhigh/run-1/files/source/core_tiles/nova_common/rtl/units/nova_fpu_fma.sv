`include "nova_pkg.vh"

// Ten-cycle fully pipelined IEEE-754 single & double precision FMA unit:
// FMADD, FMSUB, FNMSUB, FNMADD, FADD, FSUB, FMUL (.S and .D).
// Uses 9 Artix-7 DSP48E1 slices (3x3 tiling of 18x18 unsigned products) for
// exact 53x53 -> 106-bit multiplication, full 163-bit single-rounding addend
// accumulation, exact tininess-after-rounding underflow, and strict NaN-boxing.
// Pipeline stages:
//   S0:  input register after op-operand mux (isolates upstream bypass muxes)
//   S0b: NaN-unbox, classification & 52-bit tree CLZ
//   S1:  53-bit subnormal shift, exponent sum & special cases
//   S2:  9x 18x18 DSP48E1 multiply (in PREGs) || C alignment + sticky
//   S3:  non-overlapping partial-product sum (106-bit)
//   S4:  164-bit add / dual-sub magnitude selection
//   S4b: tree CLZ163 + zero/sign/exponent/low-sticky count
//   S5:  163-bit normalize shift + compressed low sticky
//   S6:  54-bit subnormal shift, sticky, tininess pre-check
//   S7:  round, single 53-bit increment adder, overflow/underflow pack
// Disable SRL extraction so Vivado never generates shared cross-tile reset-mask FFs (*_reg_c).
(* shreg_extract = "no" *) module nova_fpu_fma #(
    parameter int TAG_W = 8
) (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              flush,
    input  logic              in_valid,
    input  nova_pkg::fpu_op_t in_op,
    input  logic              in_double,
    input  logic [2:0]        in_rm,
    input  logic [63:0]       in_a,
    input  logic [63:0]       in_b,
    input  logic [63:0]       in_c,
    input  logic [TAG_W-1:0]  in_tag,
    (* max_fanout = 16 *) output logic       out_valid,
    output logic [63:0]                      out_result,
    output logic [4:0]                       out_fflags,
    (* max_fanout = 16 *) output logic [TAG_W-1:0] out_tag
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

    // Balanced 2-level tree CLZ for 52-bit values (returns 52 if zero).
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

    // Balanced 3-level tree CLZ for 163-bit values (returns 163 if zero).
    function automatic logic [7:0] clz163(input logic [162:0] val);
        logic [167:0] padded;
        logic [20:0]  b_nz;
        logic [2:0]   q_nz;
        logic [4:0]   b_idx;
        logic [7:0]   sel_byte;

        padded = {val, 5'b0};
        for (int g = 0; g < 21; g++) begin
            b_nz[g] = |padded[167 - g*8 -: 8];
        end

        q_nz[0] = |b_nz[7:0];
        q_nz[1] = |b_nz[15:8];
        q_nz[2] = |b_nz[20:16];

        if (q_nz[0]) begin
            if (b_nz[0])      begin b_idx = 5'd0; sel_byte = padded[167:160]; end
            else if (b_nz[1]) begin b_idx = 5'd1; sel_byte = padded[159:152]; end
            else if (b_nz[2]) begin b_idx = 5'd2; sel_byte = padded[151:144]; end
            else if (b_nz[3]) begin b_idx = 5'd3; sel_byte = padded[143:136]; end
            else if (b_nz[4]) begin b_idx = 5'd4; sel_byte = padded[135:128]; end
            else if (b_nz[5]) begin b_idx = 5'd5; sel_byte = padded[127:120]; end
            else if (b_nz[6]) begin b_idx = 5'd6; sel_byte = padded[119:112]; end
            else              begin b_idx = 5'd7; sel_byte = padded[111:104]; end
        end
        else if (q_nz[1]) begin
            if (b_nz[8])       begin b_idx = 5'd8;  sel_byte = padded[103:96]; end
            else if (b_nz[9])  begin b_idx = 5'd9;  sel_byte = padded[95:88];  end
            else if (b_nz[10]) begin b_idx = 5'd10; sel_byte = padded[87:80];  end
            else if (b_nz[11]) begin b_idx = 5'd11; sel_byte = padded[79:72];  end
            else if (b_nz[12]) begin b_idx = 5'd12; sel_byte = padded[71:64];  end
            else if (b_nz[13]) begin b_idx = 5'd13; sel_byte = padded[63:56];  end
            else if (b_nz[14]) begin b_idx = 5'd14; sel_byte = padded[55:48];  end
            else               begin b_idx = 5'd15; sel_byte = padded[47:40];  end
        end
        else if (q_nz[2]) begin
            if (b_nz[16])      begin b_idx = 5'd16; sel_byte = padded[39:32]; end
            else if (b_nz[17]) begin b_idx = 5'd17; sel_byte = padded[31:24]; end
            else if (b_nz[18]) begin b_idx = 5'd18; sel_byte = padded[23:16]; end
            else if (b_nz[19]) begin b_idx = 5'd19; sel_byte = padded[15:8];  end
            else               begin b_idx = 5'd20; sel_byte = padded[7:0];   end
        end
        else begin
            return 8'd163;
        end

        return {b_idx, clz8(sel_byte)};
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
        input logic        is_double,
        input logic        force_zero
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

        p.is_zero = force_zero || (p.e_z && (p.f == 52'd0));
        p.is_inf  = !force_zero && e_all1 && (p.f == 52'd0);
        p.is_nan  = !force_zero && e_all1 && (p.f != 52'd0);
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

    // Pre-S0 operand mux: map FADD/FSUB/FMUL into canonical A*B+C before registering
    logic [63:0] in_raw_a, in_raw_b, in_raw_c;
    logic        in_is_mul_only, in_neg_prod, in_neg_c;

    always_comb begin
        in_is_mul_only = (in_op == FPU_FMUL);
        in_neg_prod    = (in_op == FPU_FNMSUB) || (in_op == FPU_FNMADD);
        in_neg_c       = (in_op == FPU_FMSUB)  || (in_op == FPU_FNMADD) || (in_op == FPU_FSUB);

        if (in_op == FPU_FADD || in_op == FPU_FSUB) begin
            in_raw_a = in_a;
            in_raw_b = in_double ? 64'h3ff0_0000_0000_0000 : {32'hffff_ffff, 32'h3f80_0000};
            in_raw_c = in_b;
        end
        else if (in_op == FPU_FMUL) begin
            in_raw_a = in_a;
            in_raw_b = in_b;
            in_raw_c = in_double ? 64'd0 : {32'hffff_ffff, 32'd0};
        end
        else begin
            in_raw_a = in_a;
            in_raw_b = in_b;
            in_raw_c = in_c;
        end
    end

    // Stage 0: input register (decouples upstream bypass muxes from unpack/CLZ;
    // equivalent_register_removal=no keeps FMA input FFs independent from u_cvt!)
    logic              s0_valid;
    logic              s0_double;
    logic [2:0]        s0_rm;
    logic              s0_is_mul_only, s0_neg_prod, s0_neg_c;
    (* equivalent_register_removal = "no" *) logic [63:0] s0_a, s0_b, s0_c;
    logic [TAG_W-1:0]  s0_tag;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0_valid       <= 1'b0;
            s0_double      <= 1'b0;
            s0_rm          <= RM_RNE;
            s0_is_mul_only <= 1'b0;
            s0_neg_prod    <= 1'b0;
            s0_neg_c       <= 1'b0;
            s0_a           <= 64'd0;
            s0_b           <= 64'd0;
            s0_c           <= 64'd0;
            s0_tag         <= '0;
        end
        else if (flush) begin
            s0_valid <= 1'b0;
        end
        else begin
            s0_valid       <= in_valid;
            s0_double      <= in_double;
            s0_rm          <= in_rm;
            s0_is_mul_only <= in_is_mul_only;
            s0_neg_prod    <= in_neg_prod;
            s0_neg_c       <= in_neg_c;
            s0_a           <= in_raw_a;
            s0_b           <= in_raw_b;
            s0_c           <= in_raw_c;
            s0_tag         <= in_tag;
        end
    end

    // Stage 0b: NaN-unbox, classification and 52-bit CLZ (isolated from barrel shift!)
    unpacked_pre_t pa0, pb0, pc0;
    assign pa0 = unpack_pre(s0_a, s0_double, 1'b0);
    assign pb0 = unpack_pre(s0_b, s0_double, 1'b0);
    assign pc0 = unpack_pre(s0_c, s0_double, s0_is_mul_only);

    logic              s0b_valid;
    logic              s0b_double;
    logic [2:0]        s0b_rm;
    logic              s0b_is_mul_only, s0b_neg_prod, s0b_neg_c;
    logic [TAG_W-1:0]  s0b_tag;
    unpacked_pre_t     s0b_a, s0b_b, s0b_c;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0b_valid       <= 1'b0;
            s0b_double      <= 1'b0;
            s0b_rm          <= RM_RNE;
            s0b_is_mul_only <= 1'b0;
            s0b_neg_prod    <= 1'b0;
            s0b_neg_c       <= 1'b0;
            s0b_tag         <= '0;
            s0b_a           <= '0;
            s0b_b           <= '0;
            s0b_c           <= '0;
        end
        else if (flush) begin
            s0b_valid <= 1'b0;
        end
        else begin
            s0b_valid       <= s0_valid;
            s0b_double      <= s0_double;
            s0b_rm          <= s0_rm;
            s0b_is_mul_only <= s0_is_mul_only;
            s0b_neg_prod    <= s0_neg_prod;
            s0b_neg_c       <= s0_neg_c;
            s0b_tag         <= s0_tag;
            s0b_a           <= pa0;
            s0b_b           <= pb0;
            s0b_c           <= pc0;
        end
    end

    // Stage 0b -> Stage 1: 53-bit subnormal shift, exponent sum & special cases
    unpacked_fp_t ua, ub, uc;
    assign ua = unpack_shift(s0b_a, s0b_double);
    assign ub = unpack_shift(s0b_b, s0b_double);
    assign uc = unpack_shift(s0b_c, s0b_double);

    logic        p_sign_eff, c_sign_eff, p_is_zero;
    logic        spec_valid;
    logic [63:0] spec_res;
    logic [4:0]  spec_flags;

    assign p_sign_eff = ua.sign ^ ub.sign ^ s0b_neg_prod;
    assign c_sign_eff = uc.sign ^ s0b_neg_c;
    assign p_is_zero  = ua.is_zero || ub.is_zero;

    always_comb begin
        logic [63:0] qnan_out;
        logic        inv_0inf, p_inf, inv_inf, z_sgn;
        qnan_out   = s0b_double ? FP64_QNAN : {32'hffff_ffff, FP32_QNAN};
        inv_0inf   = (ua.is_zero && ub.is_inf) || (ua.is_inf && ub.is_zero);
        p_inf      = (ua.is_inf || ub.is_inf) && !inv_0inf && !ua.is_nan && !ub.is_nan;
        inv_inf    = p_inf && uc.is_inf && (p_sign_eff != c_sign_eff);
        z_sgn      = s0b_is_mul_only ? p_sign_eff :
                     ((p_sign_eff == c_sign_eff) ? p_sign_eff : (s0b_rm == RM_RDN));
        spec_valid = 1'b0;
        spec_res   = 64'd0;
        spec_flags = 5'd0;

        if (ua.is_nan || ub.is_nan || uc.is_nan || inv_0inf || inv_inf) begin
            spec_valid = 1'b1;
            spec_res   = qnan_out;
            spec_flags = {ua.is_snan || ub.is_snan || uc.is_snan || inv_0inf || inv_inf, 4'd0};
        end
        else if (p_inf) begin
            spec_valid = 1'b1;
            spec_res   = s0b_double ? {p_sign_eff, 11'h7ff, 52'd0}
                                    : {32'hffff_ffff, p_sign_eff, 8'hff, 23'd0};
        end
        else if (uc.is_inf) begin
            spec_valid = 1'b1;
            spec_res   = s0b_double ? {c_sign_eff, 11'h7ff, 52'd0}
                                    : {32'hffff_ffff, c_sign_eff, 8'hff, 23'd0};
        end
        else if (p_is_zero && uc.is_zero) begin
            spec_valid = 1'b1;
            spec_res   = s0b_double ? {z_sgn, 63'd0} : {32'hffff_ffff, z_sgn, 31'd0};
        end
    end

    // Stage 1 registers
    logic               s1_valid, s1_double, s1_spec_valid, s1_p_sign, s1_c_sign, s1_p_zero, s1_c_zero;
    logic [2:0]         s1_rm;
    logic [TAG_W-1:0]   s1_tag;
    logic [63:0]        s1_spec_res;
    logic [4:0]         s1_spec_flags;
    logic signed [12:0] s1_p_exp, s1_c_exp;
    logic [52:0]        s1_a_sig, s1_b_sig, s1_c_sig;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid      <= 1'b0;
            s1_double     <= 1'b0;
            s1_rm         <= RM_RNE;
            s1_tag        <= '0;
            s1_spec_valid <= 1'b0;
            s1_spec_res   <= 64'd0;
            s1_spec_flags <= 5'd0;
            s1_p_sign     <= 1'b0;
            s1_c_sign     <= 1'b0;
            s1_p_zero     <= 1'b0;
            s1_c_zero     <= 1'b0;
            s1_p_exp      <= 13'sd0;
            s1_c_exp      <= 13'sd0;
            s1_c_sig      <= 53'd0;
        end
        else if (flush) begin
            s1_valid <= 1'b0;
        end
        else begin
            s1_valid      <= s0b_valid;
            s1_double     <= s0b_double;
            s1_rm         <= s0b_rm;
            s1_tag        <= s0b_tag;
            s1_spec_valid <= spec_valid;
            s1_spec_res   <= spec_res;
            s1_spec_flags <= spec_flags;
            s1_p_sign     <= p_sign_eff;
            s1_c_sign     <= c_sign_eff;
            s1_p_zero     <= p_is_zero;
            s1_c_zero     <= uc.is_zero;
            s1_p_exp      <= ua.exp + ub.exp;
            s1_c_exp      <= uc.exp;
            s1_c_sig      <= uc.sig;
        end
    end

    // No async reset or CE on multiplier input registers so Vivado packs AREG/BREG inside DSP48E1 slices.
    always_ff @(posedge clk) begin
        s1_a_sig <= ua.sig;
        s1_b_sig <= ub.sig;
    end

    // Stage 2: 9x 18x18 DSP48E1 partial products || addend C alignment
    logic [17:0] a0, a1, a2, b0, b1, b2;
    assign a0 = s1_a_sig[17:0];
    assign a1 = s1_a_sig[35:18];
    assign a2 = {1'b0, s1_a_sig[52:36]};
    assign b0 = s1_b_sig[17:0];
    assign b1 = s1_b_sig[35:18];
    assign b2 = {1'b0, s1_b_sig[52:36]};

    (* use_dsp = "yes" *) logic [35:0] pp00, pp01, pp02, pp10, pp11, pp12, pp20, pp21, pp22;

    // No async reset or CE on DSP partial products so Vivado packs DSP48E1 PREGs directly.
    always_ff @(posedge clk) begin
        pp00 <= a0 * b0; pp01 <= a0 * b1; pp02 <= a0 * b2;
        pp10 <= a1 * b0; pp11 <= a1 * b1; pp12 <= a1 * b2;
        pp20 <= a2 * b0; pp21 <= a2 * b1; pp22 <= a2 * b2;
    end

    // Stage 2: compute C shift amount & base exponent (in parallel with DSP48E1 multiply);
    // actual 163-bit barrel shift & 53-bit sticky reduction run in Stage 3 from 0-level FFs!
    typedef enum logic [1:0] {
        CM_ZERO    = 2'd0,
        CM_HI      = 2'd1,
        CM_ALL_STK = 2'd2,
        CM_SHIFT   = 2'd3
    } c_align_mode_t;

    c_align_mode_t      c2_mode;
    logic [7:0]         c2_rsh8;
    logic [5:0]         c2_lost6;
    logic               p2_tiny;
    logic signed [13:0] base2_e;

    always_comb begin
        logic signed [13:0] delta;
        logic signed [13:0] rsh_s;

        c2_mode  = CM_ZERO;
        c2_rsh8  = 8'd0;
        c2_lost6 = 6'd0;
        p2_tiny  = 1'b0;
        base2_e  = 14'sd0;
        delta    = $signed({s1_c_exp[12], s1_c_exp}) - $signed({s1_p_exp[12], s1_p_exp});
        rsh_s    = 14'sd55 - delta;
        c2_rsh8  = rsh_s[7:0];
        c2_lost6 = (rsh_s[7:0] > 8'd109) ? 6'(rsh_s[7:0] - 8'd109) : 6'd0;

        if (s1_p_zero) begin
            c2_mode = CM_HI;
            base2_e = $signed({s1_c_exp[12], s1_c_exp}) + 14'sd1;
        end
        else if (s1_c_zero) begin
            c2_mode = CM_ZERO;
            base2_e = $signed({s1_p_exp[12], s1_p_exp}) + 14'sd56;
        end
        else if (delta > 14'sd55) begin
            c2_mode = CM_HI;
            p2_tiny = 1'b1;
            base2_e = $signed({s1_c_exp[12], s1_c_exp}) + 14'sd1;
        end
        else begin
            base2_e = $signed({s1_p_exp[12], s1_p_exp}) + 14'sd56;
            if (rsh_s >= 14'sd162) begin
                c2_mode = CM_ALL_STK;
            end
            else begin
                c2_mode = CM_SHIFT;
            end
        end
    end

    // Stage 2 registers
    logic               s2_valid, s2_double, s2_spec_valid, s2_p_sign, s2_c_sign;
    logic               s2_p_zero, s2_p_tiny;
    c_align_mode_t      s2_c_mode;
    logic [52:0]        s2_c_sig;
    logic [7:0]         s2_c_rsh8;
    logic [5:0]         s2_c_lost6;
    logic [2:0]         s2_rm;
    logic [TAG_W-1:0]   s2_tag;
    logic [63:0]        s2_spec_res;
    logic [4:0]         s2_spec_flags;
    logic signed [13:0] s2_base_exp;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_valid      <= 1'b0;
            s2_double     <= 1'b0;
            s2_rm         <= RM_RNE;
            s2_tag        <= '0;
            s2_spec_valid <= 1'b0;
            s2_spec_res   <= 64'd0;
            s2_spec_flags <= 5'd0;
            s2_p_sign     <= 1'b0;
            s2_c_sign     <= 1'b0;
            s2_p_zero     <= 1'b0;
            s2_p_tiny     <= 1'b0;
            s2_c_mode     <= CM_ZERO;
            s2_c_sig      <= 53'd0;
            s2_c_rsh8     <= 8'd0;
            s2_c_lost6    <= 6'd0;
            s2_base_exp   <= 14'sd0;
        end
        else if (flush) begin
            s2_valid <= 1'b0;
        end
        else begin
            s2_valid      <= s1_valid;
            s2_double     <= s1_double;
            s2_rm         <= s1_rm;
            s2_tag        <= s1_tag;
            s2_spec_valid <= s1_spec_valid;
            s2_spec_res   <= s1_spec_res;
            s2_spec_flags <= s1_spec_flags;
            s2_p_sign     <= s1_p_sign;
            s2_c_sign     <= s1_c_sign;
            s2_p_zero     <= s1_p_zero;
            s2_p_tiny     <= p2_tiny;
            s2_c_mode     <= c2_mode;
            s2_c_sig      <= s1_c_sig;
            s2_c_rsh8     <= c2_rsh8;
            s2_c_lost6    <= c2_lost6;
            s2_base_exp   <= base2_e;
        end
    end

    // Stage 3: 5:2 CSA reduction + 106-bit adder || C barrel shift & sticky from 0-level FFs!
    logic [162:0] c3_aligned;
    logic         c3_sticky;

    always_comb begin
        logic [52:0] lmask;
        for (int i = 0; i < 53; i++) begin
            lmask[i] = (6'(i) < s2_c_lost6);
        end
        case (s2_c_mode)
            CM_HI: begin
                c3_aligned = {1'b0, s2_c_sig, 109'd0};
                c3_sticky  = 1'b0;
            end

            CM_ALL_STK: begin
                c3_aligned = 163'd0;
                c3_sticky  = 1'b1;
            end

            CM_SHIFT: begin
                c3_aligned = {1'b0, s2_c_sig, 109'd0} >> s2_c_rsh8;
                c3_sticky  = |(s2_c_sig & lmask);
            end

            default: begin
                c3_aligned = 163'd0;
                c3_sticky  = 1'b0;
            end
        endcase
    end

    logic [105:0] v0, v1, v2, v3, v4;
    logic [105:0] csa_sa, csa_ca, csa_sb, csa_cb;
    logic [105:0] csa_sc, csa_cc, csa_sd, csa_cd;
    logic [105:0] prod106;
    logic [162:0] p3_aligned;

    assign v0         = {pp22[33:0], pp02, pp00};
    assign v1         = {16'd0, pp12, pp01, 18'd0};
    assign v2         = {16'd0, pp21, pp10, 18'd0};
    assign v3         = {34'd0, pp11, 36'd0};
    assign v4         = {34'd0, pp20, 36'd0};

    assign csa_sa     = v0 ^ v1 ^ v2;
    assign csa_ca     = {((v0[104:0] & v1[104:0]) | (v0[104:0] & v2[104:0]) | (v1[104:0] & v2[104:0])), 1'b0};
    assign csa_sb     = v3 ^ v4;
    assign csa_cb     = {(v3[104:0] & v4[104:0]), 1'b0};

    assign csa_sc     = csa_sa ^ csa_ca ^ csa_sb;
    assign csa_cc     = {((csa_sa[104:0] & csa_ca[104:0]) | (csa_sa[104:0] & csa_sb[104:0]) | (csa_ca[104:0] & csa_sb[104:0])), 1'b0};

    assign csa_sd     = csa_sc ^ csa_cc ^ csa_cb;
    assign csa_cd     = {((csa_sc[104:0] & csa_cc[104:0]) | (csa_sc[104:0] & csa_cb[104:0]) | (csa_cc[104:0] & csa_cb[104:0])), 1'b0};

    // 53-bit + 53-bit carry-select adder for prod106 (cuts 27-CARRY4 chain in half to 14 CARRY4s!)
    (* keep = "true" *) logic [53:0] prod_lo3;
    (* keep = "true" *) logic [52:0] prod_hi0_3, prod_hi1_3;
    (* max_fanout = 16 *) logic      prod_cout3;

    assign prod_lo3   = {1'b0, csa_sd[52:0]} + {1'b0, csa_cd[52:0]};
    assign prod_hi0_3 = csa_sd[105:53] + csa_cd[105:53];
    assign prod_hi1_3 = csa_sd[105:53] + csa_cd[105:53] + 53'd1;
    assign prod_cout3 = prod_lo3[53];
    assign prod106    = {(prod_cout3 ? prod_hi1_3 : prod_hi0_3), prod_lo3[52:0]};
    assign p3_aligned = (s2_p_zero || s2_p_tiny) ? 163'd0 : {55'd0, prod106, 2'd0};

    // Stage 3 registers
    logic               s3_valid, s3_double, s3_spec_valid, s3_p_sign, s3_c_sign;
    (* max_fanout = 16 *) logic s3_eff_sub;
    logic               s3_p_sticky, s3_c_sticky;
    logic [2:0]         s3_rm;
    logic [TAG_W-1:0]   s3_tag;
    logic [63:0]        s3_spec_res;
    logic [4:0]         s3_spec_flags;
    logic [162:0]       s3_p_aligned, s3_c_aligned;
    logic signed [13:0] s3_base_exp;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s3_valid      <= 1'b0;
            s3_double     <= 1'b0;
            s3_rm         <= RM_RNE;
            s3_tag        <= '0;
            s3_spec_valid <= 1'b0;
            s3_spec_res   <= 64'd0;
            s3_spec_flags <= 5'd0;
            s3_p_sign     <= 1'b0;
            s3_c_sign     <= 1'b0;
            s3_eff_sub    <= 1'b0;
            s3_p_aligned  <= 163'd0;
            s3_c_aligned  <= 163'd0;
            s3_p_sticky   <= 1'b0;
            s3_c_sticky   <= 1'b0;
            s3_base_exp   <= 14'sd0;
        end
        else if (flush) begin
            s3_valid <= 1'b0;
        end
        else begin
            s3_valid      <= s2_valid;
            s3_double     <= s2_double;
            s3_rm         <= s2_rm;
            s3_tag        <= s2_tag;
            s3_spec_valid <= s2_spec_valid;
            s3_spec_res   <= s2_spec_res;
            s3_spec_flags <= s2_spec_flags;
            s3_p_sign     <= s2_p_sign;
            s3_c_sign     <= s2_c_sign;
            s3_eff_sub    <= s2_p_sign ^ s2_c_sign;
            s3_p_aligned  <= p3_aligned;
            s3_c_aligned  <= c3_aligned;
            s3_p_sticky   <= s2_p_tiny;
            s3_c_sticky   <= c3_sticky;
            s3_base_exp   <= s2_base_exp;
        end
    end

    // Stage 4a: two parallel 165-bit carry-select add/sub chains (83-bit lo + dual 82-bit hi;
    // keep attributes prevent Vivado from collapsing the carry-select back into a 42-CARRY4 chain!)
    logic                        eff_sub4;
    logic [163:0]                p_ext4, c_ext4;
    logic [164:0]                a_eff4, b_eff4;
    (* keep = "true" *) logic [83:0]  pc_lo4, cp_lo4;
    (* keep = "true" *) logic [81:0]  pc_hi0_4, pc_hi1_4, cp_hi0_4, cp_hi1_4;
    (* max_fanout = 16 *) logic       pc_cout4, cp_cout4;
    logic [164:0]                u_pc, u_cp;

    assign eff_sub4 = s3_eff_sub;
    assign p_ext4   = {s3_p_aligned, s3_p_sticky};
    assign c_ext4   = {s3_c_aligned, s3_c_sticky};

    assign a_eff4   = eff_sub4 ? {1'b0, p_ext4}  : {1'b0, s3_p_aligned, 1'b0};
    assign b_eff4   = eff_sub4 ? ~{1'b0, c_ext4} : {1'b0, s3_c_aligned, 1'b0};
    assign pc_lo4   = {1'b0, a_eff4[82:0]} + {1'b0, b_eff4[82:0]} + {83'd0, eff_sub4};
    assign pc_hi0_4 = a_eff4[164:83] + b_eff4[164:83];
    assign pc_hi1_4 = a_eff4[164:83] + b_eff4[164:83] + 82'd1;
    assign pc_cout4 = pc_lo4[83];
    assign u_pc     = {(pc_cout4 ? pc_hi1_4 : pc_hi0_4), pc_lo4[82:0]};

    assign cp_lo4   = {1'b0, c_ext4[82:0]} + {1'b0, ~p_ext4[82:0]} + 84'd1;
    assign cp_hi0_4 = {1'b0, c_ext4[163:83]} + {1'b1, ~p_ext4[163:83]};
    assign cp_hi1_4 = {1'b0, c_ext4[163:83]} + {1'b1, ~p_ext4[163:83]} + 82'd1;
    assign cp_cout4 = cp_lo4[83];
    assign u_cp     = {(cp_cout4 ? cp_hi1_4 : cp_hi0_4), cp_lo4[82:0]};

    // Stage 4a registers (isolates 165-bit carry chains from 164-bit sign-select mux!)
    logic               s4a_valid, s4a_double, s4a_spec_valid;
    logic               s4a_eff_sub, s4a_p_sign, s4a_c_sign, s4a_add_sticky;
    logic [2:0]         s4a_rm;
    logic [TAG_W-1:0]   s4a_tag;
    logic [63:0]        s4a_spec_res;
    logic [4:0]         s4a_spec_flags;
    logic [164:0]       s4a_u_pc;
    logic [163:0]       s4a_u_cp;
    logic signed [13:0] s4a_base_exp;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s4a_valid      <= 1'b0;
            s4a_double     <= 1'b0;
            s4a_rm         <= RM_RNE;
            s4a_tag        <= '0;
            s4a_spec_valid <= 1'b0;
            s4a_spec_res   <= 64'd0;
            s4a_spec_flags <= 5'd0;
            s4a_eff_sub    <= 1'b0;
            s4a_p_sign     <= 1'b0;
            s4a_c_sign     <= 1'b0;
            s4a_add_sticky <= 1'b0;
            s4a_u_pc       <= 165'd0;
            s4a_u_cp       <= 164'd0;
            s4a_base_exp   <= 14'sd0;
        end
        else if (flush) begin
            s4a_valid <= 1'b0;
        end
        else begin
            s4a_valid      <= s3_valid;
            s4a_double     <= s3_double;
            s4a_rm         <= s3_rm;
            s4a_tag        <= s3_tag;
            s4a_spec_valid <= s3_spec_valid;
            s4a_spec_res   <= s3_spec_res;
            s4a_spec_flags <= s3_spec_flags;
            s4a_eff_sub    <= eff_sub4;
            s4a_p_sign     <= s3_p_sign;
            s4a_c_sign     <= s3_c_sign;
            s4a_add_sticky <= s3_p_sticky | s3_c_sticky;
            s4a_u_pc       <= u_pc;
            s4a_u_cp       <= u_cp[163:0];
            s4a_base_exp   <= s3_base_exp + (s3_double ? 14'sd1023 : 14'sd127);
        end
    end

    // Stage 4: select final 164-bit magnitude & sign from registered s4a sums
    logic [163:0] add_mag4;
    logic         res_sign4;

    always_comb begin
        if (!s4a_eff_sub) begin
            add_mag4  = {s4a_u_pc[163:1], s4a_add_sticky};
            res_sign4 = s4a_p_sign;
        end
        else if (!s4a_u_pc[164]) begin
            add_mag4  = s4a_u_pc[163:0];
            res_sign4 = s4a_p_sign;
        end
        else begin
            add_mag4  = s4a_u_cp;
            res_sign4 = s4a_c_sign;
        end
    end

    // Stage 4 registers
    logic               s4_valid, s4_double, s4_spec_valid;
    logic               s4_sign, s4_eff_sub, s4_p_sign, s4_sticky;
    logic [2:0]         s4_rm;
    logic [TAG_W-1:0]   s4_tag;
    logic [63:0]        s4_spec_res;
    logic [4:0]         s4_spec_flags;
    logic [162:0]       s4_mag;
    logic signed [13:0] s4_base_exp;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s4_valid      <= 1'b0;
            s4_double     <= 1'b0;
            s4_rm         <= RM_RNE;
            s4_tag        <= '0;
            s4_spec_valid <= 1'b0;
            s4_spec_res   <= 64'd0;
            s4_spec_flags <= 5'd0;
            s4_sign       <= 1'b0;
            s4_eff_sub    <= 1'b0;
            s4_p_sign     <= 1'b0;
            s4_mag        <= 163'd0;
            s4_sticky     <= 1'b0;
            s4_base_exp   <= 14'sd0;
        end
        else if (flush) begin
            s4_valid <= 1'b0;
        end
        else begin
            s4_valid      <= s4a_valid;
            s4_double     <= s4a_double;
            s4_rm         <= s4a_rm;
            s4_tag        <= s4a_tag;
            s4_spec_valid <= s4a_spec_valid;
            s4_spec_res   <= s4a_spec_res;
            s4_spec_flags <= s4a_spec_flags;
            s4_sign       <= res_sign4;
            s4_eff_sub    <= s4a_eff_sub;
            s4_p_sign     <= s4a_p_sign;
            s4_mag        <= add_mag4[163:1];
            s4_sticky     <= add_mag4[0];
            s4_base_exp   <= s4a_base_exp;
        end
    end

    // Stage 4b: tree CLZ163, zero/sign & low sticky count (biased_e deferred to Stage 5!)
    logic [7:0]         lzc4b;
    logic               zero4b;
    logic               sign4b;
    logic [6:0]         low_cnt4b;

    always_comb begin
        lzc4b      = clz163(s4_mag);
        zero4b     = (lzc4b == 8'd163) && !s4_sticky;
        sign4b     = zero4b ? (s4_eff_sub ? (s4_rm == RM_RDN) : s4_p_sign) : s4_sign;
        low_cnt4b  = (lzc4b >= 8'd109) ? 7'd0 : (7'd109 - lzc4b[6:0]);
    end

    // Stage 4b registers (isolates CLZ163 from 163-bit barrel shift, 109-bit mask, and exp sub!)
    logic               s4b_valid, s4b_double, s4b_spec_valid, s4b_sign, s4b_zero, s4b_sticky;
    logic [2:0]         s4b_rm;
    logic [TAG_W-1:0]   s4b_tag;
    logic [63:0]        s4b_spec_res;
    logic [4:0]         s4b_spec_flags;
    logic [162:0]       s4b_mag;
    logic [7:0]         s4b_lzc;
    logic [6:0]         s4b_low_cnt;
    logic signed [13:0] s4b_base_exp;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s4b_valid      <= 1'b0;
            s4b_double     <= 1'b0;
            s4b_rm         <= RM_RNE;
            s4b_tag        <= '0;
            s4b_spec_valid <= 1'b0;
            s4b_spec_res   <= 64'd0;
            s4b_spec_flags <= 5'd0;
            s4b_sign       <= 1'b0;
            s4b_zero       <= 1'b0;
            s4b_mag        <= 163'd0;
            s4b_sticky     <= 1'b0;
            s4b_lzc        <= 8'd0;
            s4b_low_cnt    <= 7'd0;
            s4b_base_exp   <= 14'sd0;
        end
        else if (flush) begin
            s4b_valid <= 1'b0;
        end
        else begin
            s4b_valid      <= s4_valid;
            s4b_double     <= s4_double;
            s4b_rm         <= s4_rm;
            s4b_tag        <= s4_tag;
            s4b_spec_valid <= s4_spec_valid;
            s4b_spec_res   <= s4_spec_res;
            s4b_spec_flags <= s4_spec_flags;
            s4b_sign       <= sign4b;
            s4b_zero       <= zero4b;
            s4b_mag        <= s4_mag;
            s4b_sticky     <= s4_sticky;
            s4b_lzc        <= lzc4b;
            s4b_low_cnt    <= low_cnt4b;
            s4b_base_exp   <= s4_base_exp;
        end
    end

    // Stage 5: 163-bit normalized top extraction, low sticky compression & biased exponent
    logic [53:0]        norm54_5;
    logic               low_sticky5;
    logic signed [13:0] biased_e5;

    always_comb begin
        logic [162:0] norm_full;
        logic [108:0] low_mask;

        norm_full   = s4b_mag << s4b_lzc;
        norm54_5    = norm_full[162:109];
        biased_e5   = s4b_base_exp - $signed({6'd0, s4b_lzc});

        for (int j = 0; j < 109; j++) begin
            low_mask[j] = (7'(j) < s4b_low_cnt);
        end
        low_sticky5 = s4b_sticky || (|(s4b_mag[108:0] & low_mask));
    end

    // Stage 5 registers
    logic               s5_valid, s5_double, s5_spec_valid, s5_sign, s5_zero, s5_low_sticky;
    logic [2:0]         s5_rm;
    logic [TAG_W-1:0]   s5_tag;
    logic [63:0]        s5_spec_res;
    logic [4:0]         s5_spec_flags;
    logic [53:0]        s5_norm54;
    logic signed [13:0] s5_biased_e;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s5_valid      <= 1'b0;
            s5_double     <= 1'b0;
            s5_rm         <= RM_RNE;
            s5_tag        <= '0;
            s5_spec_valid <= 1'b0;
            s5_spec_res   <= 64'd0;
            s5_spec_flags <= 5'd0;
            s5_sign       <= 1'b0;
            s5_zero       <= 1'b0;
            s5_norm54     <= 54'd0;
            s5_low_sticky <= 1'b0;
            s5_biased_e   <= 14'sd0;
        end
        else if (flush) begin
            s5_valid <= 1'b0;
        end
        else begin
            s5_valid      <= s4b_valid;
            s5_double     <= s4b_double;
            s5_rm         <= s4b_rm;
            s5_tag        <= s4b_tag;
            s5_spec_valid <= s4b_spec_valid;
            s5_spec_res   <= s4b_spec_res;
            s5_spec_flags <= s4b_spec_flags;
            s5_sign       <= s4b_sign;
            s5_zero       <= s4b_zero;
            s5_norm54     <= norm54_5;
            s5_low_sticky <= low_sticky5;
            s5_biased_e   <= biased_e5;
        end
    end

    // Stage 6: 54-bit subnormal right shift, sticky, and tininess pre-check
    logic        c6_is_sub;
    logic [53:0] c6_eff54;
    logic        c6_eff_low_stk;
    logic        c6_u_tiny;

    always_comb begin
        logic signed [13:0] rsh_s;
        logic signed [13:0] max_rsh;
        logic [5:0]         rsh6;
        logic [53:0]        sub_mask;
        logic [53:0]        sub54;
        logic               sub_lost;
        logic               u_rb, u_sb, u_inc, u_all1;

        c6_is_sub = (s5_biased_e <= 14'sd0);
        rsh_s     = 14'sd1 - s5_biased_e;
        max_rsh   = s5_double ? 14'sd55 : 14'sd26;
        rsh6      = rsh_s[5:0];

        for (int i = 0; i < 54; i++) begin
            sub_mask[i] = (6'(i) < rsh6);
        end

        if (rsh_s > max_rsh) begin
            sub54    = 54'd0;
            sub_lost = 1'b1;
        end
        else begin
            sub54    = s5_norm54 >> rsh6;
            sub_lost = |(s5_norm54 & sub_mask);
        end

        c6_eff54       = c6_is_sub ? sub54 : s5_norm54;
        c6_eff_low_stk = s5_low_sticky || (c6_is_sub && sub_lost);

        if (s5_double) begin
            u_rb   = s5_norm54[0];
            u_sb   = s5_low_sticky;
            u_inc  = round_inc(s5_rm, s5_sign, s5_norm54[1], u_rb, u_sb);
            u_all1 = (s5_norm54[52:1] == 52'hfffff_ffff_ffff);
        end
        else begin
            u_rb   = s5_norm54[29];
            u_sb   = (|s5_norm54[28:0]) || s5_low_sticky;
            u_inc  = round_inc(s5_rm, s5_sign, s5_norm54[30], u_rb, u_sb);
            u_all1 = (s5_norm54[52:30] == 23'h7f_ffff);
        end
        c6_u_tiny = (s5_biased_e < 14'sd0) || !(u_all1 && u_inc);
    end

    // Stage 6 registers
    logic               s6_valid, s6_double, s6_spec_valid, s6_sign, s6_zero;
    logic               s6_is_sub, s6_eff_low_stk, s6_u_tiny;
    logic [2:0]         s6_rm;
    logic [TAG_W-1:0]   s6_tag;
    logic [63:0]        s6_spec_res;
    logic [4:0]         s6_spec_flags;
    logic [53:0]        s6_eff54;
    logic signed [13:0] s6_biased_e;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s6_valid       <= 1'b0;
            s6_double      <= 1'b0;
            s6_rm          <= RM_RNE;
            s6_tag         <= '0;
            s6_spec_valid  <= 1'b0;
            s6_spec_res    <= 64'd0;
            s6_spec_flags  <= 5'd0;
            s6_sign        <= 1'b0;
            s6_zero        <= 1'b0;
            s6_is_sub      <= 1'b0;
            s6_eff54       <= 54'd0;
            s6_eff_low_stk <= 1'b0;
            s6_u_tiny      <= 1'b0;
            s6_biased_e    <= 14'sd0;
        end
        else if (flush) begin
            s6_valid <= 1'b0;
        end
        else begin
            s6_valid       <= s5_valid;
            s6_double      <= s5_double;
            s6_rm          <= s5_rm;
            s6_tag         <= s5_tag;
            s6_spec_valid  <= s5_spec_valid;
            s6_spec_res    <= s5_spec_res;
            s6_spec_flags  <= s5_spec_flags;
            s6_sign        <= s5_sign;
            s6_zero        <= s5_zero;
            s6_is_sub      <= c6_is_sub;
            s6_eff54       <= c6_eff54;
            s6_eff_low_stk <= c6_eff_low_stk;
            s6_u_tiny      <= c6_u_tiny;
            s6_biased_e    <= s5_biased_e;
        end
    end

    // Stage 7a: sticky OR, round_inc, to_max (split from 53-bit increment adder for >180 MHz)
    logic        s6b_valid;
    logic        s6b_double;
    logic [TAG_W-1:0] s6b_tag;
    logic        s6b_spec_valid;
    logic [63:0] s6b_spec_res;
    logic [4:0]  s6b_spec_flags;
    logic        s6b_sign;
    logic        s6b_zero;
    logic        s6b_is_sub;
    logic        s6b_u_tiny;
    logic signed [13:0] s6b_biased_e;
    logic [52:0] s6b_mant_in;
    logic [52:0] s6b_inc_vec;
    logic        s6b_inx;
    logic        s6b_to_max;
    logic signed [13:0] s6b_e_plus1;
    logic        s6b_ovf0;
    logic        s6b_ovf1;

    logic [52:0] c6b_mant_in;
    logic [52:0] c6b_inc_vec;
    logic        c6b_inx;
    logic        c6b_to_max;
    logic signed [13:0] c6b_e_plus1;
    logic        c6b_ovf0;
    logic        c6b_ovf1;

    always_comb begin
        logic lsb, rb, sb, inc;
        logic signed [13:0] emax;
        if (s6_double) begin
            c6b_mant_in = {1'b0, s6_eff54[52:1]};
            lsb         = s6_eff54[1];
            rb          = s6_eff54[0];
            sb          = s6_eff_low_stk;
            inc         = round_inc(s6_rm, s6_sign, lsb, rb, sb);
            c6b_inc_vec = {52'd0, inc};
            emax        = 14'sd2047;
        end
        else begin
            c6b_mant_in = {1'b0, s6_eff54[52:30], 29'd0};
            lsb         = s6_eff54[30];
            rb          = s6_eff54[29];
            sb          = (|s6_eff54[28:0]) || s6_eff_low_stk;
            inc         = round_inc(s6_rm, s6_sign, lsb, rb, sb);
            c6b_inc_vec = inc ? (53'd1 << 29) : 53'd0;
            emax        = 14'sd255;
        end
        c6b_inx     = rb || sb;
        c6b_to_max  = (s6_rm == RM_RTZ) || (s6_rm == RM_RDN && !s6_sign) || (s6_rm == RM_RUP && s6_sign);
        c6b_e_plus1 = s6_biased_e + 14'sd1;
        c6b_ovf0    = (s6_biased_e >= emax);
        c6b_ovf1    = (c6b_e_plus1 >= emax);
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s6b_valid <= 1'b0;
        end
        else if (flush) begin
            s6b_valid <= 1'b0;
        end
        else begin
            s6b_valid <= s6_valid;
        end
    end

    always_ff @(posedge clk) begin
        s6b_double     <= s6_double;
        s6b_tag        <= s6_tag;
        s6b_spec_valid <= s6_spec_valid;
        s6b_spec_res   <= s6_spec_res;
        s6b_spec_flags <= s6_spec_flags;
        s6b_sign       <= s6_sign;
        s6b_zero       <= s6_zero;
        s6b_is_sub     <= s6_is_sub;
        s6b_u_tiny     <= s6_u_tiny;
        s6b_biased_e   <= s6_biased_e;
        s6b_mant_in    <= c6b_mant_in;
        s6b_inc_vec    <= c6b_inc_vec;
        s6b_inx        <= c6b_inx;
        s6b_to_max     <= c6b_to_max;
        s6b_e_plus1    <= c6b_e_plus1;
        s6b_ovf0       <= c6b_ovf0;
        s6b_ovf1       <= c6b_ovf1;
    end

    // Stage 7b: single shared 53-bit increment adder + 1-mux overflow/underflow pack
    logic [63:0] s7_res;
    logic [4:0]  s7_flags;

    always_comb begin
        logic [52:0]        mant_rnd;
        logic signed [13:0] e_out;
        logic               ovf;

        s7_res   = 64'd0;
        s7_flags = 5'd0;
        mant_rnd = s6b_mant_in + s6b_inc_vec;
        e_out    = mant_rnd[52] ? s6b_e_plus1 : s6b_biased_e;
        ovf      = mant_rnd[52] ? s6b_ovf1    : s6b_ovf0;

        if (s6b_spec_valid) begin
            s7_res   = s6b_spec_res;
            s7_flags = s6b_spec_flags;
        end
        else if (s6b_zero) begin
            s7_res   = s6b_double ? {s6b_sign, 63'd0} : {32'hffff_ffff, s6b_sign, 31'd0};
            s7_flags = 5'd0;
        end
        else if (!s6b_is_sub) begin
            if (ovf) begin
                if (s6b_double) begin
                    s7_res = s6b_to_max ? {s6b_sign, 11'h7fe, 52'hfffff_ffff_ffff}
                                        : {s6b_sign, 11'h7ff, 52'd0};
                end
                else begin
                    s7_res = s6b_to_max ? {32'hffff_ffff, s6b_sign, 8'hfe, 23'h7f_ffff}
                                        : {32'hffff_ffff, s6b_sign, 8'hff, 23'd0};
                end
                s7_flags = 5'b00101;
            end
            else begin
                if (s6b_double) begin
                    s7_res = {s6b_sign, e_out[10:0], mant_rnd[51:0]};
                end
                else begin
                    s7_res = {32'hffff_ffff, s6b_sign, e_out[7:0], mant_rnd[51:29]};
                end
                s7_flags = {4'd0, s6b_inx};
            end
        end
        else begin
            if (mant_rnd[52]) begin
                s7_res   = s6b_double ? {s6b_sign, 11'd1, 52'd0}
                                      : {32'hffff_ffff, s6b_sign, 8'd1, 23'd0};
                s7_flags = {3'd0, s6b_inx && s6b_u_tiny, s6b_inx};
            end
            else begin
                if (s6b_double) begin
                    s7_res = {s6b_sign, 11'd0, mant_rnd[51:0]};
                end
                else begin
                    s7_res = {32'hffff_ffff, s6b_sign, 8'd0, mant_rnd[51:29]};
                end
                s7_flags = {3'd0, s6b_inx, s6b_inx};
            end
        end
    end

    // Stage 7b output register
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            out_valid <= 1'b0;
        end
        else if (flush) begin
            out_valid <= 1'b0;
        end
        else begin
            out_valid <= s6b_valid;
        end
    end

    always_ff @(posedge clk) begin
        out_result <= s7_res;
        out_fflags <= s7_flags;
        out_tag    <= s6b_tag;
    end
endmodule
