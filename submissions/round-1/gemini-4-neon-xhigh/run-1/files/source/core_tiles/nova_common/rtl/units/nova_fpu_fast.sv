`include "nova_pkg.vh"

// Single- or two-cycle floating-point unit for RV32FD + Zfa:
// FSGNJ*, FMIN/FMAX/FMINM/FMAXM, FEQ/FLT/FLE/FLTQ/FLEQ, FCLASS,
// FMV.X.W, FMV.W.X, FMVH.X.D, FMVP.D.X, FLI.{S,D}.
// When PIPELINED=1, registers NaN-unbox, classification, and monotonic compare
// keys between E1 and M1 (controlled by in_en) so E1 and M1 stay under 5 ns.
module nova_fpu_fast #(
    parameter bit PIPELINED = 1'b0
) (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              in_en,
    input  nova_pkg::fpu_op_t op,
    input  logic              is_double,
    input  logic [63:0]       fs1,
    input  logic [63:0]       fs2,
    input  logic [31:0]       rs1,
    input  logic [31:0]       rs2,
    input  logic [4:0]        fli_idx,
    output logic [63:0]       fp_result,
    output logic [31:0]       int_result,
    output logic [4:0]        fflags
);
    import nova_pkg::*;

    // FLI.S / FLI.D lookup table (Zfa specification Table 1)
    logic [31:0] fli_s_val;
    logic [63:0] fli_d_val;

    always_comb begin
        case (fli_idx)
            5'd0:  begin fli_s_val = 32'hbf80_0000; fli_d_val = 64'hbff0_0000_0000_0000; end // -1.0
            5'd1:  begin fli_s_val = 32'h0080_0000; fli_d_val = 64'h0010_0000_0000_0000; end // min positive normal
            5'd2:  begin fli_s_val = 32'h3780_0000; fli_d_val = 64'h3ef0_0000_0000_0000; end // 2^-16
            5'd3:  begin fli_s_val = 32'h3800_0000; fli_d_val = 64'h3f00_0000_0000_0000; end // 2^-15
            5'd4:  begin fli_s_val = 32'h3b80_0000; fli_d_val = 64'h3f70_0000_0000_0000; end // 2^-8
            5'd5:  begin fli_s_val = 32'h3c00_0000; fli_d_val = 64'h3f80_0000_0000_0000; end // 2^-7
            5'd6:  begin fli_s_val = 32'h3d80_0000; fli_d_val = 64'h3fb0_0000_0000_0000; end // 2^-4 (0.0625)
            5'd7:  begin fli_s_val = 32'h3e00_0000; fli_d_val = 64'h3fc0_0000_0000_0000; end // 2^-3 (0.125)
            5'd8:  begin fli_s_val = 32'h3e80_0000; fli_d_val = 64'h3fd0_0000_0000_0000; end // 0.25
            5'd9:  begin fli_s_val = 32'h3ea0_0000; fli_d_val = 64'h3fd4_0000_0000_0000; end // 0.3125
            5'd10: begin fli_s_val = 32'h3ec0_0000; fli_d_val = 64'h3fd8_0000_0000_0000; end // 0.375
            5'd11: begin fli_s_val = 32'h3ee0_0000; fli_d_val = 64'h3fdc_0000_0000_0000; end // 0.4375
            5'd12: begin fli_s_val = 32'h3f00_0000; fli_d_val = 64'h3fe0_0000_0000_0000; end // 0.5
            5'd13: begin fli_s_val = 32'h3f20_0000; fli_d_val = 64'h3fe4_0000_0000_0000; end // 0.625
            5'd14: begin fli_s_val = 32'h3f40_0000; fli_d_val = 64'h3fe8_0000_0000_0000; end // 0.75
            5'd15: begin fli_s_val = 32'h3f60_0000; fli_d_val = 64'h3fec_0000_0000_0000; end // 0.875
            5'd16: begin fli_s_val = 32'h3f80_0000; fli_d_val = 64'h3ff0_0000_0000_0000; end // 1.0
            5'd17: begin fli_s_val = 32'h3fa0_0000; fli_d_val = 64'h3ff4_0000_0000_0000; end // 1.25
            5'd18: begin fli_s_val = 32'h3fc0_0000; fli_d_val = 64'h3ff8_0000_0000_0000; end // 1.5
            5'd19: begin fli_s_val = 32'h3fe0_0000; fli_d_val = 64'h3ffc_0000_0000_0000; end // 1.75
            5'd20: begin fli_s_val = 32'h4000_0000; fli_d_val = 64'h4000_0000_0000_0000; end // 2.0
            5'd21: begin fli_s_val = 32'h4020_0000; fli_d_val = 64'h4004_0000_0000_0000; end // 2.5
            5'd22: begin fli_s_val = 32'h4040_0000; fli_d_val = 64'h4008_0000_0000_0000; end // 3.0
            5'd23: begin fli_s_val = 32'h4080_0000; fli_d_val = 64'h4010_0000_0000_0000; end // 4.0
            5'd24: begin fli_s_val = 32'h4100_0000; fli_d_val = 64'h4020_0000_0000_0000; end // 8.0
            5'd25: begin fli_s_val = 32'h4180_0000; fli_d_val = 64'h4030_0000_0000_0000; end // 16.0
            5'd26: begin fli_s_val = 32'h4300_0000; fli_d_val = 64'h4060_0000_0000_0000; end // 128.0 (2^7)
            5'd27: begin fli_s_val = 32'h4380_0000; fli_d_val = 64'h4070_0000_0000_0000; end // 256.0 (2^8)
            5'd28: begin fli_s_val = 32'h4700_0000; fli_d_val = 64'h40e0_0000_0000_0000; end // 2^15
            5'd29: begin fli_s_val = 32'h4780_0000; fli_d_val = 64'h40f0_0000_0000_0000; end // 2^16
            5'd30: begin fli_s_val = 32'h7f80_0000; fli_d_val = 64'h7ff0_0000_0000_0000; end // +inf
            5'd31: begin fli_s_val = FP32_QNAN;     fli_d_val = FP64_QNAN;              end // canonical qNaN
        endcase
    end

    // Stage 1: pre-compute NaN-box checks, raw exponent/fraction flags, and raw monotonic keys
    // in parallel (ZERO serialization through s1_box_ok -> unbox -> key!). Stage 1 stays <= 4 LUTs
    // from E1 forwarding muxes, and Stage 2 runs ONLY the 64-bit compare + output mux (~5 ns)!
    logic [63:0] fli_boxed_in;
    logic        s1_box_ok_in, s2_box_ok_in;
    logic        a_sign_raw_in, b_sign_raw_in;
    logic        a_exp_all1_in, a_exp_zero_in, a_frac_zero_in, a_qbit_in;
    logic        b_exp_all1_in, b_exp_zero_in, b_frac_zero_in, b_qbit_in;
    logic [63:0] a_key_in, b_key_in;

    always_comb begin
        logic [62:0] a_mag_in, b_mag_in;
        fli_boxed_in = is_double ? fli_d_val : {32'hffff_ffff, fli_s_val};
        s1_box_ok_in = (fs1[63:32] == 32'hffff_ffff);
        s2_box_ok_in = (fs2[63:32] == 32'hffff_ffff);

        if (is_double) begin
            a_sign_raw_in  = fs1[63];
            a_exp_all1_in  = (fs1[62:52] == 11'h7ff);
            a_exp_zero_in  = (fs1[62:52] == 11'd0);
            a_frac_zero_in = (fs1[51:0]  == 52'd0);
            a_qbit_in      = fs1[51];
            a_mag_in       = fs1[62:0];

            b_sign_raw_in  = fs2[63];
            b_exp_all1_in  = (fs2[62:52] == 11'h7ff);
            b_exp_zero_in  = (fs2[62:52] == 11'd0);
            b_frac_zero_in = (fs2[51:0]  == 52'd0);
            b_qbit_in      = fs2[51];
            b_mag_in       = fs2[62:0];
        end
        else begin
            a_sign_raw_in  = fs1[31];
            a_exp_all1_in  = (fs1[30:23] == 8'hff);
            a_exp_zero_in  = (fs1[30:23] == 8'd0);
            a_frac_zero_in = (fs1[22:0]  == 23'd0);
            a_qbit_in      = fs1[22];
            a_mag_in       = {3'b0, fs1[30:23], fs1[22:0], 29'd0};

            b_sign_raw_in  = fs2[31];
            b_exp_all1_in  = (fs2[30:23] == 8'hff);
            b_exp_zero_in  = (fs2[30:23] == 8'd0);
            b_frac_zero_in = (fs2[22:0]  == 23'd0);
            b_qbit_in      = fs2[22];
            b_mag_in       = {3'b0, fs2[30:23], fs2[22:0], 29'd0};
        end

        a_key_in = a_sign_raw_in ? {1'b0, ~a_mag_in} : {1'b1, a_mag_in};
        b_key_in = b_sign_raw_in ? {1'b0, ~b_mag_in} : {1'b1, b_mag_in};
    end

    fpu_op_t     p_op;
    logic        p_double;
    logic [63:0] p_raw_fs1;
    logic [63:0] p_raw_fs2;
    logic        p_s1_box_ok, p_s2_box_ok;
    logic        p_a_sign_raw, p_b_sign_raw;
    logic        p_a_exp_all1, p_a_exp_zero, p_a_frac_zero, p_a_qbit;
    logic        p_b_exp_all1, p_b_exp_zero, p_b_frac_zero, p_b_qbit;
    logic [63:0] p_a_key, p_b_key;
    logic [63:0] p_fli_boxed;
    logic [31:0] p_rs1;
    logic [31:0] p_rs2;

    generate
        if (PIPELINED) begin : g_pipe
            always_ff @(posedge clk or negedge n_rst) begin
                if (!n_rst) begin
                    p_op          <= FPU_FSGNJ;
                    p_double      <= 1'b0;
                    p_raw_fs1     <= 64'd0;
                    p_raw_fs2     <= 64'd0;
                    p_s1_box_ok   <= 1'b0;
                    p_s2_box_ok   <= 1'b0;
                    p_a_sign_raw  <= 1'b0;
                    p_b_sign_raw  <= 1'b0;
                    p_a_exp_all1  <= 1'b0;
                    p_a_exp_zero  <= 1'b0;
                    p_a_frac_zero <= 1'b0;
                    p_a_qbit      <= 1'b0;
                    p_b_exp_all1  <= 1'b0;
                    p_b_exp_zero  <= 1'b0;
                    p_b_frac_zero <= 1'b0;
                    p_b_qbit      <= 1'b0;
                    p_a_key       <= 64'd0;
                    p_b_key       <= 64'd0;
                    p_fli_boxed   <= 64'd0;
                    p_rs1         <= 32'd0;
                    p_rs2         <= 32'd0;
                end
                else if (in_en) begin
                    p_op          <= op;
                    p_double      <= is_double;
                    p_raw_fs1     <= fs1;
                    p_raw_fs2     <= fs2;
                    p_s1_box_ok   <= s1_box_ok_in;
                    p_s2_box_ok   <= s2_box_ok_in;
                    p_a_sign_raw  <= a_sign_raw_in;
                    p_b_sign_raw  <= b_sign_raw_in;
                    p_a_exp_all1  <= a_exp_all1_in;
                    p_a_exp_zero  <= a_exp_zero_in;
                    p_a_frac_zero <= a_frac_zero_in;
                    p_a_qbit      <= a_qbit_in;
                    p_b_exp_all1  <= b_exp_all1_in;
                    p_b_exp_zero  <= b_exp_zero_in;
                    p_b_frac_zero <= b_frac_zero_in;
                    p_b_qbit      <= b_qbit_in;
                    p_a_key       <= a_key_in;
                    p_b_key       <= b_key_in;
                    p_fli_boxed   <= fli_boxed_in;
                    p_rs1         <= rs1;
                    p_rs2         <= rs2;
                end
            end
        end
        else begin : g_comb
            always_comb begin
                p_op          = op;
                p_double      = is_double;
                p_raw_fs1     = fs1;
                p_raw_fs2     = fs2;
                p_s1_box_ok   = s1_box_ok_in;
                p_s2_box_ok   = s2_box_ok_in;
                p_a_sign_raw  = a_sign_raw_in;
                p_b_sign_raw  = b_sign_raw_in;
                p_a_exp_all1  = a_exp_all1_in;
                p_a_exp_zero  = a_exp_zero_in;
                p_a_frac_zero = a_frac_zero_in;
                p_a_qbit      = a_qbit_in;
                p_b_exp_all1  = b_exp_all1_in;
                p_b_exp_zero  = b_exp_zero_in;
                p_b_frac_zero = b_frac_zero_in;
                p_b_qbit      = b_qbit_in;
                p_a_key       = a_key_in;
                p_b_key       = b_key_in;
                p_fli_boxed   = fli_boxed_in;
                p_rs1         = rs1;
                p_rs2         = rs2;
            end
        end
    endgenerate

    // Stage 2: 1-LUT classification from registered flags, 64-bit key compare, and output mux
    logic [31:0] s1, s2;
    logic        a_valid_s, b_valid_s;
    logic        p_a_sign, p_b_sign;
    logic        p_a_nan, p_a_snan, p_a_qnan, p_a_inf, p_a_zero, p_a_sub, p_a_norm;
    logic        p_b_nan, p_b_snan, p_b_zero;
    logic [63:0] p_a_boxed, p_b_boxed;

    assign a_valid_s = p_double || p_s1_box_ok;
    assign b_valid_s = p_double || p_s2_box_ok;
    assign s1        = p_s1_box_ok ? p_raw_fs1[31:0] : FP32_QNAN;
    assign s2        = p_s2_box_ok ? p_raw_fs2[31:0] : FP32_QNAN;

    assign p_a_sign  = a_valid_s ? p_a_sign_raw : 1'b0;
    assign p_b_sign  = b_valid_s ? p_b_sign_raw : 1'b0;
    assign p_a_nan   = !a_valid_s || (p_a_exp_all1 && !p_a_frac_zero);
    assign p_a_snan  =  a_valid_s && p_a_exp_all1 && !p_a_frac_zero && !p_a_qbit;
    assign p_a_qnan  = !a_valid_s || (p_a_exp_all1 && !p_a_frac_zero && p_a_qbit);
    assign p_a_inf   =  a_valid_s && p_a_exp_all1 && p_a_frac_zero;
    assign p_a_zero  =  a_valid_s && p_a_exp_zero && p_a_frac_zero;
    assign p_a_sub   =  a_valid_s && p_a_exp_zero && !p_a_frac_zero;
    assign p_a_norm  =  a_valid_s && !p_a_exp_all1 && !p_a_exp_zero;

    assign p_b_nan   = !b_valid_s || (p_b_exp_all1 && !p_b_frac_zero);
    assign p_b_snan  =  b_valid_s && p_b_exp_all1 && !p_b_frac_zero && !p_b_qbit;
    assign p_b_zero  =  b_valid_s && p_b_exp_zero && p_b_frac_zero;

    assign p_a_boxed = p_double ? p_raw_fs1 : {32'hffff_ffff, s1};
    assign p_b_boxed = p_double ? p_raw_fs2 : {32'hffff_ffff, s2};

    logic        both_zero;
    logic        fp_eq;
    logic        fp_lt_signed_zero; // Treats -0.0 < +0.0 for FMIN/FMAX
    logic        fp_lt;
    logic [63:0] qnan_boxed;

    assign both_zero         = p_a_zero && p_b_zero;
    assign fp_eq             = both_zero || (p_a_key == p_b_key);
    assign fp_lt_signed_zero = (p_a_key < p_b_key);
    assign fp_lt             = fp_lt_signed_zero && !both_zero;
    assign qnan_boxed        = p_double ? FP64_QNAN : {32'hffff_ffff, FP32_QNAN};

    always_comb begin
        fp_result  = 64'd0;
        int_result = 32'd0;
        fflags     = 5'd0;

        case (p_op)
            FPU_FSGNJ: begin
                if (p_double) begin
                    fp_result = {p_b_sign, p_a_boxed[62:0]};
                end
                else begin
                    fp_result = {32'hffff_ffff, p_b_sign, p_a_boxed[30:0]};
                end
            end

            FPU_FSGNJN: begin
                if (p_double) begin
                    fp_result = {!p_b_sign, p_a_boxed[62:0]};
                end
                else begin
                    fp_result = {32'hffff_ffff, !p_b_sign, p_a_boxed[30:0]};
                end
            end

            FPU_FSGNJX: begin
                if (p_double) begin
                    fp_result = {p_a_sign ^ p_b_sign, p_a_boxed[62:0]};
                end
                else begin
                    fp_result = {32'hffff_ffff, p_a_sign ^ p_b_sign, p_a_boxed[30:0]};
                end
            end

            FPU_FMIN: begin
                fflags[4] = p_a_snan || p_b_snan;
                if (p_a_nan && p_b_nan) begin
                    fp_result = qnan_boxed;
                end
                else if (p_a_nan) begin
                    fp_result = p_b_boxed;
                end
                else if (p_b_nan) begin
                    fp_result = p_a_boxed;
                end
                else begin
                    fp_result = fp_lt_signed_zero ? p_a_boxed : p_b_boxed;
                end
            end

            FPU_FMAX: begin
                fflags[4] = p_a_snan || p_b_snan;
                if (p_a_nan && p_b_nan) begin
                    fp_result = qnan_boxed;
                end
                else if (p_a_nan) begin
                    fp_result = p_b_boxed;
                end
                else if (p_b_nan) begin
                    fp_result = p_a_boxed;
                end
                else begin
                    fp_result = fp_lt_signed_zero ? p_b_boxed : p_a_boxed;
                end
            end

            FPU_FMINM: begin
                fflags[4] = p_a_snan || p_b_snan;
                if (p_a_nan || p_b_nan) begin
                    fp_result = qnan_boxed;
                end
                else begin
                    fp_result = fp_lt_signed_zero ? p_a_boxed : p_b_boxed;
                end
            end

            FPU_FMAXM: begin
                fflags[4] = p_a_snan || p_b_snan;
                if (p_a_nan || p_b_nan) begin
                    fp_result = qnan_boxed;
                end
                else begin
                    fp_result = fp_lt_signed_zero ? p_b_boxed : p_a_boxed;
                end
            end

            FPU_FEQ: begin
                fflags[4]  = p_a_snan || p_b_snan;
                int_result = {31'd0, !(p_a_nan || p_b_nan) && fp_eq};
            end

            FPU_FLT: begin
                fflags[4]  = p_a_nan || p_b_nan;
                int_result = {31'd0, !(p_a_nan || p_b_nan) && fp_lt};
            end

            FPU_FLE: begin
                fflags[4]  = p_a_nan || p_b_nan;
                int_result = {31'd0, !(p_a_nan || p_b_nan) && (fp_lt || fp_eq)};
            end

            FPU_FLTQ: begin
                fflags[4]  = p_a_snan || p_b_snan;
                int_result = {31'd0, !(p_a_nan || p_b_nan) && fp_lt};
            end

            FPU_FLEQ: begin
                fflags[4]  = p_a_snan || p_b_snan;
                int_result = {31'd0, !(p_a_nan || p_b_nan) && (fp_lt || fp_eq)};
            end

            FPU_FCLASS: begin
                int_result = {
                    22'd0,
                    p_a_qnan,
                    p_a_snan,
                    !p_a_sign && p_a_inf,
                    !p_a_sign && p_a_norm,
                    !p_a_sign && p_a_sub,
                    !p_a_sign && p_a_zero,
                    p_a_sign && p_a_zero,
                    p_a_sign && p_a_sub,
                    p_a_sign && p_a_norm,
                    p_a_sign && p_a_inf
                };
            end

            FPU_FMV_X_W: begin
                // Raw low 32 bits without NaN-unboxing
                int_result = p_raw_fs1[31:0];
            end

            FPU_FMV_W_X: begin
                fp_result = {32'hffff_ffff, p_rs1};
            end

            FPU_FMVH_X_D: begin
                int_result = p_raw_fs1[63:32];
            end

            FPU_FMVP_D_X: begin
                fp_result = {p_rs2, p_rs1};
            end

            FPU_FLI: begin
                fp_result = p_fli_boxed;
            end

            default: begin
            end
        endcase
    end
endmodule
