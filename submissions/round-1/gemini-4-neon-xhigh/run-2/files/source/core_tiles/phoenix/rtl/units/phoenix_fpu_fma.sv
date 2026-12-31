`ifndef PHOENIX_FPU_FMA_SV
`define PHOENIX_FPU_FMA_SV
`include "phoenix_pkg.vh"
`include "phoenix_fpu_pkg.vh"

// Four-cycle fully pipelined unified IEEE-754 single/double FMA unit.
// Handles FMADD, FMSUB, FNMSUB, FNMADD, FADD, FSUB and FMUL with 1/cycle
// throughput, DSP48E1 53x53 mantissa multiply and exact RISC-V rounding/flags.
module phoenix_fpu_fma #(
    parameter int TAG_W = 8
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 flush,
    input  logic                 valid_in,
    input  phoenix_pkg::fpu_op_t op_in,
    input  logic                 is_double_in,
    input  logic [2:0]           rm_in,
    input  logic [63:0]          a_in,
    input  logic [63:0]          b_in,
    input  logic [63:0]          c_in,
    input  logic [TAG_W-1:0]     tag_in,
    output logic                 valid_out,
    output logic [63:0]          result_out,
    output logic [4:0]           fflags_out,
    output logic [TAG_W-1:0]     tag_out
);
    import phoenix_pkg::*;
    import phoenix_fpu_pkg::*;

    // =========================================================================
    // Stage 0a -> Stage 0b: Pre-unpack (classify + subnormal CLZ) then normalize
    // =========================================================================
    fp_preunpack_t pa_0, pb_0, pc_0;
    assign pa_0 = fp_preunpack(a_in, is_double_in);
    assign pb_0 = fp_preunpack(b_in, is_double_in);
    assign pc_0 = fp_preunpack(c_in, is_double_in);

    logic             s0a_valid;
    fpu_op_t          s0a_op;
    logic             s0a_double;
    logic [2:0]       s0a_rm;
    logic [TAG_W-1:0] s0a_tag;
    fp_preunpack_t    s0a_pa;
    fp_preunpack_t    s0a_pb;
    fp_preunpack_t    s0a_pc;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0a_valid <= 1'b0;
        end
        else begin
            s0a_valid <= valid_in && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s0a_op     <= op_in;
        s0a_double <= is_double_in;
        s0a_rm     <= rm_in;
        s0a_tag    <= tag_in;
        s0a_pa     <= pa_0;
        s0a_pb     <= pb_0;
        s0a_pc     <= pc_0;
    end

    fp_unpacked_t ua_raw, ub_raw, uc_raw;
    fp_unpacked_t ua, ub, uc;
    logic         p_sign_0, c_sign_0;

    always_comb begin
        ua_raw = fp_finish_unpack(s0a_pa);
        ub_raw = fp_finish_unpack(s0a_pb);
        uc_raw = fp_finish_unpack(s0a_pc);

        // Map FADD/FSUB as a*1.0 +/- b, FMUL as a*b + signed_zero.
        ua = ua_raw;
        ub = ub_raw;
        uc = uc_raw;

        if (s0a_op == FPU_FADD || s0a_op == FPU_FSUB) begin
            ub = '0;
            ub.exp  = 14'sd0;
            ub.mant = {1'b1, 52'd0}; // 1.0
            uc = ub_raw;
        end
        else if (s0a_op == FPU_FMUL) begin
            uc = '0;
            uc.sign    = ua_raw.sign ^ ub_raw.sign;
            uc.is_zero = 1'b1;
            uc.exp     = s0a_double ? -14'sd1023 : -14'sd127;
        end

        p_sign_0 = ua.sign ^ ub.sign;
        c_sign_0 = uc.sign;
        case (s0a_op)
            FPU_FSUB, FPU_FMSUB: begin
                c_sign_0 = !uc.sign;
            end

            FPU_FNMSUB: begin
                p_sign_0 = !p_sign_0;
            end

            FPU_FNMADD: begin
                p_sign_0 = !p_sign_0;
                c_sign_0 = !uc.sign;
            end

            default: begin
            end
        endcase
    end

    // Special-case resolution in stage 0b.
    logic        sp_valid_0;
    logic [63:0] sp_data_0;
    logic [4:0]  sp_flags_0;

    always_comb begin
        logic        any_snan;
        logic        any_nan;
        logic        mul_invalid;
        logic        p_is_inf;
        logic        p_is_zero;
        logic [63:0] canon_nan;
        logic        zsign;

        sp_valid_0  = 1'b0;
        sp_data_0   = 64'd0;
        sp_flags_0  = 5'd0;
        zsign       = 1'b0;
        canon_nan   = s0a_double ? CANON_QNAN_D : {32'hffff_ffff, CANON_QNAN_S};
        any_snan    = ua.is_snan || ub.is_snan || uc.is_snan;
        any_nan     = ua.is_nan  || ub.is_nan  || uc.is_nan;
        mul_invalid = (ua.is_zero && ub.is_inf) || (ua.is_inf && ub.is_zero);
        p_is_inf    = (ua.is_inf || ub.is_inf) && !mul_invalid;
        p_is_zero   = (ua.is_zero || ub.is_zero) && !mul_invalid;

        // Per IEEE-754-2008 / RISC-V: 0*Inf + qNaN still raises NV!
        if (mul_invalid || any_nan) begin
            sp_valid_0           = 1'b1;
            sp_data_0            = canon_nan;
            sp_flags_0[FFLAG_NV] = any_snan || mul_invalid;
        end
        else if (p_is_inf && uc.is_inf) begin
            sp_valid_0 = 1'b1;
            if (p_sign_0 != c_sign_0) begin
                sp_data_0            = canon_nan;
                sp_flags_0[FFLAG_NV] = 1'b1;
            end
            else begin
                sp_data_0 = s0a_double ? {p_sign_0, 11'h7ff, 52'd0}
                                       : {32'hffff_ffff, p_sign_0, 8'hff, 23'd0};
            end
        end
        else if (p_is_inf) begin
            sp_valid_0 = 1'b1;
            sp_data_0  = s0a_double ? {p_sign_0, 11'h7ff, 52'd0}
                                    : {32'hffff_ffff, p_sign_0, 8'hff, 23'd0};
        end
        else if (uc.is_inf) begin
            sp_valid_0 = 1'b1;
            sp_data_0  = s0a_double ? {c_sign_0, 11'h7ff, 52'd0}
                                    : {32'hffff_ffff, c_sign_0, 8'hff, 23'd0};
        end
        else if (p_is_zero && uc.is_zero) begin
            sp_valid_0 = 1'b1;
            if (p_sign_0 == c_sign_0) begin
                zsign = p_sign_0;
            end
            else begin
                zsign = (s0a_rm == 3'b010); // RDN -> -0.0, else +0.0
            end
            sp_data_0 = s0a_double ? {zsign, 63'd0} : {32'hffff_ffff, zsign, 31'd0};
        end
    end

    // Stage 0b registers (isolates subnormal shift from DSP48E1 A/B setup)
    logic               s0_valid;
    logic               s0_double;
    logic [2:0]         s0_rm;
    logic [TAG_W-1:0]   s0_tag;
    logic               s0_sp_valid;
    logic [63:0]        s0_sp_data;
    logic [4:0]         s0_sp_flags;
    logic               s0_p_sign;
    logic               s0_c_sign;
    logic               s0_p_zero;
    logic               s0_c_zero;
    logic signed [13:0] s0_p_exp;
    logic signed [13:0] s0_c_exp;
    logic [52:0]        s0_a_mant;
    logic [52:0]        s0_b_mant;
    logic [52:0]        s0_c_mant;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s0_valid <= 1'b0;
        end
        else begin
            s0_valid <= s0a_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s0_double   <= s0a_double;
        s0_rm       <= s0a_rm;
        s0_tag      <= s0a_tag;
        s0_sp_valid <= sp_valid_0;
        s0_sp_data  <= sp_data_0;
        s0_sp_flags <= sp_flags_0;
        s0_p_sign   <= p_sign_0;
        s0_c_sign   <= c_sign_0;
        s0_p_zero   <= ua.is_zero || ub.is_zero;
        s0_c_zero   <= uc.is_zero;
        s0_p_exp    <= ua.exp + ub.exp;
        s0_c_exp    <= uc.exp;
        s0_a_mant   <= ua.mant;
        s0_b_mant   <= ub.mant;
        s0_c_mant   <= uc.mant;
    end

    // 53x53 unsigned multiply split into 3 limbs of 18 bits (18+18+17 = 53)
    // driven directly from s0_* FFs into DSP48E1 MREGs.
    logic [17:0] a0, a1, a2;
    logic [17:0] b0, b1, b2;
    assign a0 = s0_a_mant[17:0];
    assign a1 = s0_a_mant[35:18];
    assign a2 = {1'b0, s0_a_mant[52:36]};
    assign b0 = s0_b_mant[17:0];
    assign b1 = s0_b_mant[35:18];
    assign b2 = {1'b0, s0_b_mant[52:36]};

    // Stage 1 registers
    logic               s1_valid;
    logic               s1_double;
    logic [2:0]         s1_rm;
    logic [TAG_W-1:0]   s1_tag;
    logic               s1_sp_valid;
    logic [63:0]        s1_sp_data;
    logic [4:0]         s1_sp_flags;
    logic               s1_p_sign;
    logic               s1_c_sign;
    logic               s1_p_zero;
    logic               s1_c_zero;
    logic signed [13:0] s1_p_exp;
    logic signed [13:0] s1_c_exp;
    logic [52:0]        s1_c_mant;
    logic [35:0]        s1_p00, s1_p01, s1_p02;
    logic [35:0]        s1_p10, s1_p11, s1_p12;
    logic [35:0]        s1_p20, s1_p21, s1_p22;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid    <= 1'b0;
            s1_double   <= 1'b0;
            s1_rm       <= '0;
            s1_tag      <= '0;
            s1_sp_valid <= 1'b0;
            s1_sp_data  <= '0;
            s1_sp_flags <= '0;
            s1_p_sign   <= 1'b0;
            s1_c_sign   <= 1'b0;
            s1_p_zero   <= 1'b0;
            s1_c_zero   <= 1'b0;
            s1_p_exp    <= '0;
            s1_c_exp    <= '0;
            s1_c_mant   <= '0;
        end
        else begin
            s1_valid    <= s0_valid && !flush;
            s1_double   <= s0_double;
            s1_rm       <= s0_rm;
            s1_tag      <= s0_tag;
            s1_sp_valid <= s0_sp_valid;
            s1_sp_data  <= s0_sp_data;
            s1_sp_flags <= s0_sp_flags;
            s1_p_sign   <= s0_p_sign;
            s1_c_sign   <= s0_c_sign;
            s1_p_zero   <= s0_p_zero;
            s1_c_zero   <= s0_c_zero;
            s1_p_exp    <= s0_p_exp;
            s1_c_exp    <= s0_c_exp;
            s1_c_mant   <= s0_c_mant;
        end
    end

    // Datapath partial products have no async reset so Vivado absorbs them into DSP48E1 MREG.
    always_ff @(posedge clk) begin
        s1_p00 <= a0 * b0;
        s1_p01 <= a0 * b1;
        s1_p02 <= a0 * b2;
        s1_p10 <= a1 * b0;
        s1_p11 <= a1 * b1;
        s1_p12 <= a1 * b2;
        s1_p20 <= a2 * b0;
        s1_p21 <= a2 * b1;
        s1_p22 <= a2 * b2;
    end

    // =========================================================================
    // Stage 1 -> Stage 2: Sum 106-bit product & align addend C into 166-bit space
    // =========================================================================
    // Bit layout of 166-bit accumulator [165:0]:
    //   When diff = c_exp - p_exp <= 57:
    //     Product P[105:0] sits at [107:2] (P[104] at bit 106 = weight 2^p_exp).
    //     Bit 165 has weight 2^(p_exp + 59).
    //     C[52:0] starts at bit 106 + diff (C[52] at 106+diff -> shift right from
    //     top position {c_mant, 113'b0} where C[52] is at 165 by (59 - diff)).
    //   When diff >= 58 (or p_zero):
    //     C[52:0] sits at [164:112] (C[52] at bit 164 = weight 2^c_exp).
    //     Bit 165 has weight 2^(c_exp + 1).
    //     P contributes purely a sticky bit (p_sticky = !s1_p_zero).
    logic [105:0] prod106;
    logic [37:0]  col1;
    logic [37:0]  col2;
    logic [37:0]  col3;

    assign col1    = {2'b0, s1_p01} + {2'b0, s1_p10};
    assign col2    = {2'b0, s1_p02} + {2'b0, s1_p11} + {2'b0, s1_p20};
    assign col3    = {2'b0, s1_p12} + {2'b0, s1_p21};
    assign prod106 = {70'b0, s1_p00} +
                     ({68'b0, col1} << 18) +
                     ({68'b0, col2} << 36) +
                     ({68'b0, col3} << 54) +
                     ({70'b0, s1_p22} << 72);

    logic signed [13:0] exp_diff;
    logic               c_dominant;
    logic [165:0]       acc_p_1;
    logic [165:0]       acc_c_1;
    logic               p_stky_1;
    logic               c_stky_1;
    logic signed [13:0] base_exp_1; // Exponent of bit 165

    always_comb begin
        logic signed [13:0] sh_s;
        logic [7:0]         sh;
        logic [165:0]       c_top;
        logic [5:0]         lost_cnt;
        logic [52:0]        cv;
        logic               cs;

        sh_s       = '0;
        sh         = '0;
        c_top      = '0;
        lost_cnt   = '0;
        cv         = '0;
        cs         = 1'b0;
        exp_diff   = s1_c_exp - s1_p_exp;
        c_dominant = s1_p_zero || (!s1_c_zero && exp_diff >= 14'sd58);

        if (c_dominant) begin
            base_exp_1 = s1_c_exp + 14'sd1;
            acc_c_1    = {1'b0, s1_c_mant, 112'd0};
            c_stky_1   = 1'b0;
            acc_p_1    = 166'd0;
            p_stky_1   = !s1_p_zero;
        end
        else begin
            base_exp_1 = s1_p_exp + 14'sd59;
            acc_p_1    = {58'd0, prod106, 2'd0};
            p_stky_1   = 1'b0;
            if (s1_c_zero) begin
                acc_c_1  = 166'd0;
                c_stky_1 = 1'b0;
            end
            else if (exp_diff < -14'sd106) begin
                acc_c_1  = 166'd0;
                c_stky_1 = 1'b1;
            end
            else begin
                sh_s    = 14'sd59 - exp_diff;
                sh      = sh_s[7:0];
                c_top   = {s1_c_mant, 113'd0};
                acc_c_1 = c_top >> sh;
                if (sh <= 8'd113) begin
                    c_stky_1 = 1'b0;
                end
                else begin
                    lost_cnt = 6'(sh - 8'd113); // 1..52
                    cv       = s1_c_mant;
                    cs       = 1'b0;
                    if (lost_cnt[0]) begin cs |= cv[0];       cv = {1'b0,  cv[52:1]};  end
                    if (lost_cnt[1]) begin cs |= |cv[1:0];    cv = {2'b0,  cv[52:2]};  end
                    if (lost_cnt[2]) begin cs |= |cv[3:0];    cv = {4'b0,  cv[52:4]};  end
                    if (lost_cnt[3]) begin cs |= |cv[7:0];    cv = {8'b0,  cv[52:8]};  end
                    if (lost_cnt[4]) begin cs |= |cv[15:0];   cv = {16'b0, cv[52:16]}; end
                    if (lost_cnt[5]) begin cs |= |cv[31:0];   cv = {32'b0, cv[52:32]}; end
                    c_stky_1 = cs;
                end
            end
        end
    end

    // Stage 2 registers
    logic               s2_valid;
    logic               s2_double;
    logic [2:0]         s2_rm;
    logic [TAG_W-1:0]   s2_tag;
    logic               s2_sp_valid;
    logic [63:0]        s2_sp_data;
    logic [4:0]         s2_sp_flags;
    logic               s2_p_sign;
    logic               s2_c_sign;
    logic               s2_eff_sub;
    logic signed [13:0] s2_base_exp;
    logic [165:0]       s2_acc_p;
    logic [165:0]       s2_acc_c;
    logic               s2_p_stky;
    logic               s2_c_stky;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_valid    <= 1'b0;
            s2_double   <= 1'b0;
            s2_rm       <= '0;
            s2_tag      <= '0;
            s2_sp_valid <= 1'b0;
            s2_sp_data  <= '0;
            s2_sp_flags <= '0;
            s2_p_sign   <= 1'b0;
            s2_c_sign   <= 1'b0;
            s2_eff_sub  <= 1'b0;
            s2_base_exp <= '0;
            s2_acc_p    <= '0;
            s2_acc_c    <= '0;
            s2_p_stky   <= 1'b0;
            s2_c_stky   <= 1'b0;
        end
        else begin
            s2_valid    <= s1_valid && !flush;
            s2_double   <= s1_double;
            s2_rm       <= s1_rm;
            s2_tag      <= s1_tag;
            s2_sp_valid <= s1_sp_valid;
            s2_sp_data  <= s1_sp_data;
            s2_sp_flags <= s1_sp_flags;
            s2_p_sign   <= s1_p_sign;
            s2_c_sign   <= s1_c_sign;
            s2_eff_sub  <= s1_p_sign ^ s1_c_sign;
            s2_base_exp <= base_exp_1;
            s2_acc_p    <= acc_p_1;
            s2_acc_c    <= acc_c_1;
            s2_p_stky   <= p_stky_1;
            s2_c_stky   <= c_stky_1;
        end
    end

    // =========================================================================
    // Stage 2 -> Stage 2a: Lower 84-bit Add/Sub (21 CARRY4s)
    // =========================================================================
    logic [83:0] s2a_lo_add_c;
    logic        s2a_lo_add_co_c;
    logic        s2a_lo_add_z_c;
    logic [83:0] s2a_lo_pc_c;
    logic        s2a_lo_pc_bo_c;
    logic        s2a_lo_pc_z_c;
    logic [83:0] s2a_lo_cp_c;
    logic        s2a_lo_cp_bo_c;

    always_comb begin
        logic [83:0] p_lo;
        logic [83:0] c_lo;
        logic [83:0] add_lo_hi83;
        logic [84:0] pc_lo_ext;
        logic [84:0] cp_lo_ext;

        p_lo        = {s2_acc_p[82:0], s2_p_stky};
        c_lo        = {s2_acc_c[82:0], s2_c_stky};
        add_lo_hi83 = {1'b0, s2_acc_p[82:0]} + {1'b0, s2_acc_c[82:0]};
        pc_lo_ext   = {1'b0, p_lo} - {1'b0, c_lo};
        cp_lo_ext   = {1'b0, c_lo} - {1'b0, p_lo};

        s2a_lo_add_c    = {add_lo_hi83[82:0], s2_p_stky | s2_c_stky};
        s2a_lo_add_co_c = add_lo_hi83[83];
        s2a_lo_add_z_c  = (s2a_lo_add_c == 84'd0);
        s2a_lo_pc_c     = pc_lo_ext[83:0];
        s2a_lo_pc_bo_c  = pc_lo_ext[84];
        s2a_lo_pc_z_c   = (pc_lo_ext[83:0] == 84'd0);
        s2a_lo_cp_c     = cp_lo_ext[83:0];
        s2a_lo_cp_bo_c  = cp_lo_ext[84];
    end

    logic               s2a_valid;
    logic               s2a_double;
    logic [2:0]         s2a_rm;
    logic [TAG_W-1:0]   s2a_tag;
    logic               s2a_sp_valid;
    logic [63:0]        s2a_sp_data;
    logic [4:0]         s2a_sp_flags;
    logic               s2a_p_sign;
    logic               s2a_c_sign;
    logic               s2a_eff_sub;
    logic signed [13:0] s2a_base_exp;
    logic [83:0]        s2a_p_hi;
    logic [83:0]        s2a_c_hi;
    logic [83:0]        s2a_lo_add;
    logic               s2a_lo_add_co;
    logic               s2a_lo_add_z;
    logic [83:0]        s2a_lo_pc;
    logic               s2a_lo_pc_bo;
    logic               s2a_lo_pc_z;
    logic [83:0]        s2a_lo_cp;
    logic               s2a_lo_cp_bo;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2a_valid <= 1'b0;
        end
        else begin
            s2a_valid <= s2_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s2a_double    <= s2_double;
        s2a_rm        <= s2_rm;
        s2a_tag       <= s2_tag;
        s2a_sp_valid  <= s2_sp_valid;
        s2a_sp_data   <= s2_sp_data;
        s2a_sp_flags  <= s2_sp_flags;
        s2a_p_sign    <= s2_p_sign;
        s2a_c_sign    <= s2_c_sign;
        s2a_eff_sub   <= s2_eff_sub;
        s2a_base_exp  <= s2_base_exp;
        s2a_p_hi      <= {1'b0, s2_acc_p[165:83]};
        s2a_c_hi      <= {1'b0, s2_acc_c[165:83]};
        s2a_lo_add    <= s2a_lo_add_c;
        s2a_lo_add_co <= s2a_lo_add_co_c;
        s2a_lo_add_z  <= s2a_lo_add_z_c;
        s2a_lo_pc     <= s2a_lo_pc_c;
        s2a_lo_pc_bo  <= s2a_lo_pc_bo_c;
        s2a_lo_pc_z   <= s2a_lo_pc_z_c;
        s2a_lo_cp     <= s2a_lo_cp_c;
        s2a_lo_cp_bo  <= s2a_lo_cp_bo_c;
    end

    // =========================================================================
    // Stage 2a -> Stage 2b: Upper 84-bit Add/Sub + Sign/Zero Select (21 CARRY4s)
    // =========================================================================
    logic [167:0] sum_mag_2; // [167:1] integer part (bit 166 = weight 2^base_exp), [0] sticky bit
    logic         res_sign_2;
    logic         res_zero_2;

    always_comb begin
        logic [83:0] hi_add;
        logic [84:0] hi_pc_ext;
        logic [83:0] hi_cp;

        hi_add    = s2a_p_hi + s2a_c_hi + {83'd0, s2a_lo_add_co};
        hi_pc_ext = {1'b0, s2a_p_hi} - {1'b0, s2a_c_hi} - {84'd0, s2a_lo_pc_bo};
        hi_cp     = s2a_c_hi - s2a_p_hi - {83'd0, s2a_lo_cp_bo};

        if (!s2a_eff_sub) begin
            sum_mag_2  = {hi_add, s2a_lo_add};
            res_sign_2 = s2a_p_sign;
            res_zero_2 = s2a_lo_add_z && (hi_add == 84'd0);
        end
        else if (!hi_pc_ext[84]) begin
            sum_mag_2  = {hi_pc_ext[83:0], s2a_lo_pc};
            res_sign_2 = s2a_p_sign;
            res_zero_2 = s2a_lo_pc_z && (hi_pc_ext[83:0] == 84'd0);
        end
        else begin
            sum_mag_2  = {hi_cp, s2a_lo_cp};
            res_sign_2 = s2a_c_sign;
            res_zero_2 = 1'b0;
        end

        if (res_zero_2) begin
            res_sign_2 = (s2a_rm == 3'b010); // Exact cancellation -> -0 only in RDN
        end
    end

    // Stage 2b registers (between 168-bit adder and 167-bit LZC)
    logic               s2b_valid;
    logic               s2b_double;
    logic [2:0]         s2b_rm;
    logic [TAG_W-1:0]   s2b_tag;
    logic               s2b_sp_valid;
    logic [63:0]        s2b_sp_data;
    logic [4:0]         s2b_sp_flags;
    logic               s2b_res_sign;
    logic               s2b_res_zero;
    logic signed [13:0] s2b_base_exp;
    logic [167:0]       s2b_sum_mag;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2b_valid <= 1'b0;
        end
        else begin
            s2b_valid <= s2a_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s2b_double   <= s2a_double;
        s2b_rm       <= s2a_rm;
        s2b_tag      <= s2a_tag;
        s2b_sp_valid <= s2a_sp_valid;
        s2b_sp_data  <= s2a_sp_data;
        s2b_sp_flags <= s2a_sp_flags;
        s2b_res_sign <= res_sign_2;
        s2b_res_zero <= res_zero_2;
        s2b_base_exp <= s2a_base_exp;
        s2b_sum_mag  <= sum_mag_2;
    end

    // =========================================================================
    // Stage 2b -> Stage 3: 167-bit Leading-Zero Count
    // =========================================================================
    logic [7:0] lzc_2b;
    always_comb begin
        lzc_2b = 8'd167;
        for (int i = 1; i < 168; i++) begin
            if (s2b_sum_mag[i]) begin
                lzc_2b = 8'(167 - i);
            end
        end
    end

    // Stage 3 registers
    logic               s3_valid;
    logic               s3_double;
    logic [2:0]         s3_rm;
    logic [TAG_W-1:0]   s3_tag;
    logic               s3_sp_valid;
    logic [63:0]        s3_sp_data;
    logic [4:0]         s3_sp_flags;
    logic               s3_res_sign;
    logic               s3_res_zero;
    logic signed [13:0] s3_base_exp;
    logic [167:0]       s3_sum_mag;
    logic [7:0]         s3_lzc;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s3_valid <= 1'b0;
        end
        else begin
            s3_valid <= s2b_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s3_double   <= s2b_double;
        s3_rm       <= s2b_rm;
        s3_tag      <= s2b_tag;
        s3_sp_valid <= s2b_sp_valid;
        s3_sp_data  <= s2b_sp_data;
        s3_sp_flags <= s2b_sp_flags;
        s3_res_sign <= s2b_res_sign;
        s3_res_zero <= s2b_res_zero;
        s3_base_exp <= s2b_base_exp;
        s3_sum_mag  <= s2b_sum_mag;
        s3_lzc      <= lzc_2b;
    end

    // =========================================================================
    // Stage 3 -> Stage 4: Normalize Shift & Sticky Collapse (separated from Round & Pack)
    // =========================================================================
    logic [54:0]        sig55_3;
    logic               stky_3;
    logic signed [13:0] norm_exp_3;

    always_comb begin
        logic [166:0] norm_vec;
        norm_vec   = s3_sum_mag[167:1] << s3_lzc;
        norm_exp_3 = s3_base_exp + 14'sd1 - 14'($signed({6'b0, s3_lzc}));
        sig55_3    = norm_vec[166:112];
        stky_3     = (|norm_vec[111:0]) | s3_sum_mag[0];
    end

    // Stage 4 registers
    logic               s4_valid;
    logic               s4_double;
    logic [2:0]         s4_rm;
    logic [TAG_W-1:0]   s4_tag;
    logic               s4_sp_valid;
    logic [63:0]        s4_sp_data;
    logic [4:0]         s4_sp_flags;
    logic               s4_res_sign;
    logic               s4_res_zero;
    logic signed [13:0] s4_norm_exp;
    logic [54:0]        s4_sig55;
    logic               s4_stky;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s4_valid <= 1'b0;
        end
        else begin
            s4_valid <= s3_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s4_double   <= s3_double;
        s4_rm       <= s3_rm;
        s4_tag      <= s3_tag;
        s4_sp_valid <= s3_sp_valid;
        s4_sp_data  <= s3_sp_data;
        s4_sp_flags <= s3_sp_flags;
        s4_res_sign <= s3_res_sign;
        s4_res_zero <= s3_res_zero;
        s4_norm_exp <= norm_exp_3;
        s4_sig55    <= sig55_3;
        s4_stky     <= stky_3;
    end

    // =========================================================================
    // Stage 4 -> Stage 5: Subnormal Pre-Shift & Tininess Check
    // =========================================================================
    logic        is_sub_4;
    logic [54:0] sig_4;
    logic        stky_4;
    logic        unb_norm_4;

    always_comb begin
        logic signed [13:0] emin;
        logic signed [13:0] shift_s;
        logic [6:0]         shift_amt;
        logic [54:0]        v;
        logic               s;
        logic               u_inc;

        emin       = s4_double ? -14'sd1022 : -14'sd126;
        shift_s    = emin - s4_norm_exp;
        shift_amt  = (shift_s >= 14'sd56) ? 7'd56 : shift_s[6:0];
        v          = s4_sig55;
        s          = s4_stky;
        u_inc      = 1'b0;
        is_sub_4   = (s4_norm_exp < emin);
        sig_4      = s4_sig55;
        stky_4     = s4_stky;
        unb_norm_4 = 1'b0;

        if (is_sub_4) begin
            if (shift_amt >= 7'd55) begin
                sig_4  = 55'd0;
                stky_4 = (|s4_sig55) | s4_stky;
            end
            else begin
                if (shift_amt[0]) begin s |= v[0];       v = {1'b0,  v[54:1]};  end
                if (shift_amt[1]) begin s |= |v[1:0];    v = {2'b0,  v[54:2]};  end
                if (shift_amt[2]) begin s |= |v[3:0];    v = {4'b0,  v[54:4]};  end
                if (shift_amt[3]) begin s |= |v[7:0];    v = {8'b0,  v[54:8]};  end
                if (shift_amt[4]) begin s |= |v[15:0];   v = {16'b0, v[54:16]}; end
                if (shift_amt[5]) begin s |= |v[31:0];   v = {32'b0, v[54:32]}; end
                sig_4  = v;
                stky_4 = s;
            end

            if (s4_norm_exp == emin - 14'sd1) begin
                if (s4_double) begin
                    u_inc      = ieee_round_inc(s4_rm, s4_res_sign, s4_sig55[2], s4_sig55[1], s4_sig55[0], s4_stky);
                    unb_norm_4 = (&s4_sig55[54:2]) && u_inc;
                end
                else begin
                    u_inc      = ieee_round_inc(s4_rm, s4_res_sign, s4_sig55[31], s4_sig55[30], s4_sig55[29], (|s4_sig55[28:0]) | s4_stky);
                    unb_norm_4 = (&s4_sig55[54:31]) && u_inc;
                end
            end
        end
    end

    // Stage 5 registers
    logic               s5_valid;
    logic               s5_double;
    logic [2:0]         s5_rm;
    logic [TAG_W-1:0]   s5_tag;
    logic               s5_sp_valid;
    logic [63:0]        s5_sp_data;
    logic [4:0]         s5_sp_flags;
    logic               s5_res_sign;
    logic               s5_res_zero;
    logic               s5_is_sub;
    logic               s5_unb_norm;
    logic signed [13:0] s5_norm_exp;
    logic [54:0]        s5_sig;
    logic               s5_stky;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s5_valid <= 1'b0;
        end
        else begin
            s5_valid <= s4_valid && !flush;
        end
    end

    always_ff @(posedge clk) begin
        s5_double   <= s4_double;
        s5_rm       <= s4_rm;
        s5_tag      <= s4_tag;
        s5_sp_valid <= s4_sp_valid;
        s5_sp_data  <= s4_sp_data;
        s5_sp_flags <= s4_sp_flags;
        s5_res_sign <= s4_res_sign;
        s5_res_zero <= s4_res_zero;
        s5_is_sub   <= is_sub_4;
        s5_unb_norm <= unb_norm_4;
        s5_norm_exp <= s4_norm_exp;
        s5_sig      <= sig_4;
        s5_stky     <= stky_4;
    end

    // =========================================================================
    // Stage 5 -> Output: IEEE-754 Round Increment & Pack
    // =========================================================================
    fp_result_t final_res_5;

    always_comb begin
        logic signed [13:0] emax;
        logic signed [13:0] bias;
        logic signed [13:0] exp_r;
        logic signed [13:0] e_biased;
        logic               lsb, guard, rbit, stky, inc, inexact, max_fin;
        logic [51:0]        mant_d_p1;
        logic [22:0]        mant_s_p1;
        logic               d_norm_ovf;
        logic               s_norm_ovf;
        logic               d_sub_ovf;
        logic               s_sub_ovf;
        logic [51:0]        frac_d;
        logic [22:0]        frac_s;

        final_res_5 = '0;
        emax        = s5_double ? 14'sd1023 : 14'sd127;
        bias        = s5_double ? 14'sd1023 : 14'sd127;
        exp_r       = s5_norm_exp;
        e_biased    = '0;
        max_fin     = 1'b0;

        // Compute +1 mantissa increments and all-ones overflow flags in parallel
        // with sticky/inc so the rounding CARRY4 chain never waits for inc.
        mant_d_p1  = s5_sig[53:2]  + 52'd1;
        mant_s_p1  = s5_sig[53:31] + 23'd1;
        d_norm_ovf = &s5_sig[54:2];
        s_norm_ovf = &s5_sig[54:31];
        d_sub_ovf  = &s5_sig[53:2];
        s_sub_ovf  = &s5_sig[53:31];

        if (s5_double) begin
            lsb   = s5_sig[2];
            guard = s5_sig[1];
            rbit  = s5_sig[0];
            stky  = s5_stky;
        end
        else begin
            lsb   = s5_sig[31];
            guard = s5_sig[30];
            rbit  = s5_sig[29];
            stky  = (|s5_sig[28:0]) | s5_stky;
        end
        inc     = ieee_round_inc(s5_rm, s5_res_sign, lsb, guard, rbit, stky);
        inexact = guard | rbit | stky;
        frac_d  = inc ? mant_d_p1 : s5_sig[53:2];
        frac_s  = inc ? mant_s_p1 : s5_sig[53:31];

        if (s5_sp_valid) begin
            final_res_5.data   = s5_sp_data;
            final_res_5.fflags = s5_sp_flags;
        end
        else if (s5_res_zero) begin
            final_res_5.data   = s5_double ? {s5_res_sign, 63'd0}
                                           : {32'hffff_ffff, s5_res_sign, 31'd0};
            final_res_5.fflags = 5'd0;
        end
        else if (!s5_is_sub) begin
            if (inc && (s5_double ? d_norm_ovf : s_norm_ovf)) begin
                exp_r = s5_norm_exp + 14'sd1;
            end

            if (exp_r > emax) begin
                final_res_5.fflags[FFLAG_OF] = 1'b1;
                final_res_5.fflags[FFLAG_NX] = 1'b1;
                max_fin = (s5_rm == 3'b001) || (s5_rm == 3'b010 && !s5_res_sign) || (s5_rm == 3'b011 && s5_res_sign);
                if (s5_double) begin
                    final_res_5.data = max_fin ? {s5_res_sign, 11'h7fe, 52'hffff_ffff_ffff_f}
                                               : {s5_res_sign, 11'h7ff, 52'd0};
                end
                else begin
                    final_res_5.data = {32'hffff_ffff, max_fin ? {s5_res_sign, 8'hfe, 23'h7f_ffff}
                                                               : {s5_res_sign, 8'hff, 23'd0}};
                end
            end
            else begin
                e_biased = exp_r + bias;
                final_res_5.fflags[FFLAG_NX] = inexact;
                if (s5_double) begin
                    final_res_5.data = {s5_res_sign, e_biased[10:0], frac_d};
                end
                else begin
                    final_res_5.data = {32'hffff_ffff, s5_res_sign, e_biased[7:0], frac_s};
                end
            end
        end
        else begin
            if (s5_double) begin
                if (inc && d_sub_ovf) begin
                    final_res_5.data = {s5_res_sign, 11'd1, 52'd0};
                end
                else begin
                    final_res_5.data = {s5_res_sign, 11'd0, frac_d};
                end
                final_res_5.fflags[FFLAG_NX] = inexact;
                final_res_5.fflags[FFLAG_UF] = inexact && !s5_unb_norm;
            end
            else begin
                if (inc && s_sub_ovf) begin
                    final_res_5.data = {32'hffff_ffff, s5_res_sign, 8'd1, 23'd0};
                end
                else begin
                    final_res_5.data = {32'hffff_ffff, s5_res_sign, 8'd0, frac_s};
                end
                final_res_5.fflags[FFLAG_NX] = inexact;
                final_res_5.fflags[FFLAG_UF] = inexact && !s5_unb_norm;
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            valid_out  <= 1'b0;
            result_out <= '0;
            fflags_out <= '0;
            tag_out    <= '0;
        end
        else begin
            valid_out  <= s5_valid && !flush;
            result_out <= final_res_5.data;
            fflags_out <= final_res_5.fflags;
            tag_out    <= s5_tag;
        end
    end
endmodule
`endif
