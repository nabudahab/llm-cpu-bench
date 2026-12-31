`include "vortex_pkg.vh"

// Single-cycle FPU miscellaneous unit for RV32FD + Zfa:
// FSGNJ/JN/JX, FMIN/FMAX, FMINM/FMAXM, FEQ/FLT/FLE/FLTQ/FLEQ, FCLASS,
// FMV.X.W, FMV.W.X, FMVH.X.D, FMVP.D.X, FLI.S, FLI.D.
module vortex_fpu_misc (
    input  vortex_pkg::fpu_subop_t op,
    input  logic                   fp_double,
    input  logic [63:0]            fs1,
    input  logic [63:0]            fs2,
    input  logic [31:0]            rs1_int,
    input  logic [31:0]            rs2_int,
    input  logic [4:0]             fli_idx,
    output logic [63:0]            fp_result,
    output logic [31:0]            int_result,
    output logic [4:0]             fflags
);
    import vortex_pkg::*;

    // Unboxed operands (single-precision inputs check NaN-boxing)
    logic        a_bad_box;
    logic        b_bad_box;
    logic [31:0] a_s;
    logic [31:0] b_s;
    logic [63:0] a_d;
    logic [63:0] b_d;

    assign a_bad_box = !fp_double && !(&fs1[63:32]);
    assign b_bad_box = !fp_double && !(&fs2[63:32]);
    assign a_s       = a_bad_box ? CANON_QNAN_S : fs1[31:0];
    assign b_s       = b_bad_box ? CANON_QNAN_S : fs2[31:0];
    assign a_d       = fs1;
    assign b_d       = fs2;

    // Operand classification directly on raw fs1/fs2 in parallel with NaN-box check
    logic        a_sign, b_sign;
    logic        a_exp_zero, b_exp_zero;
    logic        a_exp_ones, b_exp_ones;
    logic        a_frac_zero, b_frac_zero;
    logic        a_qbit, b_qbit;
    logic        a_zero, b_zero;
    logic        a_sub, b_sub;
    logic        a_norm, b_norm;
    logic        a_inf, b_inf;
    logic        a_nan, b_nan;
    logic        a_snan, b_snan;
    logic        a_qnan, b_qnan;

    always_comb begin
        if (fp_double) begin
            a_sign      = fs1[63];
            b_sign      = fs2[63];
            a_exp_zero  = (fs1[62:52] == 11'd0);
            b_exp_zero  = (fs2[62:52] == 11'd0);
            a_exp_ones  = (fs1[62:52] == 11'h7ff);
            b_exp_ones  = (fs2[62:52] == 11'h7ff);
            a_frac_zero = (fs1[51:0] == 52'd0);
            b_frac_zero = (fs2[51:0] == 52'd0);
            a_qbit      = fs1[51];
            b_qbit      = fs2[51];
        end
        else begin
            a_sign      = a_bad_box ? 1'b0 : fs1[31];
            b_sign      = b_bad_box ? 1'b0 : fs2[31];
            a_exp_zero  = (fs1[30:23] == 8'd0);
            b_exp_zero  = (fs2[30:23] == 8'd0);
            a_exp_ones  = (fs1[30:23] == 8'hff);
            b_exp_ones  = (fs2[30:23] == 8'hff);
            a_frac_zero = (fs1[22:0] == 23'd0);
            b_frac_zero = (fs2[22:0] == 23'd0);
            a_qbit      = fs1[22];
            b_qbit      = fs2[22];
        end

        a_zero = !a_bad_box && a_exp_zero && a_frac_zero;
        b_zero = !b_bad_box && b_exp_zero && b_frac_zero;
        a_sub  = !a_bad_box && a_exp_zero && !a_frac_zero;
        b_sub  = !b_bad_box && b_exp_zero && !b_frac_zero;
        a_inf  = !a_bad_box && a_exp_ones && a_frac_zero;
        b_inf  = !b_bad_box && b_exp_ones && b_frac_zero;
        a_nan  = a_bad_box || (a_exp_ones && !a_frac_zero);
        b_nan  = b_bad_box || (b_exp_ones && !b_frac_zero);
        a_snan = !a_bad_box && a_exp_ones && !a_frac_zero && !a_qbit;
        b_snan = !b_bad_box && b_exp_ones && !b_frac_zero && !b_qbit;
        a_qnan = a_bad_box || (a_exp_ones && !a_frac_zero && a_qbit);
        b_qnan = b_bad_box || (b_exp_ones && !b_frac_zero && b_qbit);
        a_norm = !a_bad_box && !a_exp_zero && !a_exp_ones;
        b_norm = !b_bad_box && !b_exp_zero && !b_exp_ones;
    end

    // Magnitude comparison directly on raw fs1/fs2 (ignored whenever a_nan || b_nan!)
    logic        mag_lt;
    logic        mag_eq;
    logic        val_lt;
    logic        val_eq;
    logic        min_takes_a; // treats -0.0 < +0.0

    always_comb begin
        if (fp_double) begin
            mag_lt = fs1[62:0] < fs2[62:0];
            mag_eq = fs1[62:0] == fs2[62:0];
        end
        else begin
            mag_lt = fs1[30:0] < fs2[30:0];
            mag_eq = fs1[30:0] == fs2[30:0];
        end

        val_eq = (a_zero && b_zero) || ((a_sign == b_sign) && mag_eq);

        if (a_zero && b_zero) begin
            val_lt = 1'b0;
        end
        else if (a_sign != b_sign) begin
            val_lt = a_sign;
        end
        else if (a_sign) begin
            val_lt = !mag_lt && !mag_eq;
        end
        else begin
            val_lt = mag_lt;
        end

        // For FMIN/FMAX/FMINM/FMAXM, -0.0 < +0.0
        if (a_zero && b_zero) begin
            min_takes_a = a_sign;
        end
        else begin
            min_takes_a = val_lt;
        end
    end

    // Zfa FLI.S / FLI.D lookup tables (verified against Spike)
    logic [31:0] fli_s_val;
    logic [63:0] fli_d_val;

    always_comb begin
        case (fli_idx)
            5'd0:  begin fli_s_val = 32'hbf800000; fli_d_val = 64'hbff0000000000000; end
            5'd1:  begin fli_s_val = 32'h00800000; fli_d_val = 64'h0010000000000000; end
            5'd2:  begin fli_s_val = 32'h37800000; fli_d_val = 64'h3ef0000000000000; end
            5'd3:  begin fli_s_val = 32'h38000000; fli_d_val = 64'h3f00000000000000; end
            5'd4:  begin fli_s_val = 32'h3b800000; fli_d_val = 64'h3f70000000000000; end
            5'd5:  begin fli_s_val = 32'h3c000000; fli_d_val = 64'h3f80000000000000; end
            5'd6:  begin fli_s_val = 32'h3d800000; fli_d_val = 64'h3fb0000000000000; end
            5'd7:  begin fli_s_val = 32'h3e000000; fli_d_val = 64'h3fc0000000000000; end
            5'd8:  begin fli_s_val = 32'h3e800000; fli_d_val = 64'h3fd0000000000000; end
            5'd9:  begin fli_s_val = 32'h3ea00000; fli_d_val = 64'h3fd4000000000000; end
            5'd10: begin fli_s_val = 32'h3ec00000; fli_d_val = 64'h3fd8000000000000; end
            5'd11: begin fli_s_val = 32'h3ee00000; fli_d_val = 64'h3fdc000000000000; end
            5'd12: begin fli_s_val = 32'h3f000000; fli_d_val = 64'h3fe0000000000000; end
            5'd13: begin fli_s_val = 32'h3f200000; fli_d_val = 64'h3fe4000000000000; end
            5'd14: begin fli_s_val = 32'h3f400000; fli_d_val = 64'h3fe8000000000000; end
            5'd15: begin fli_s_val = 32'h3f600000; fli_d_val = 64'h3fec000000000000; end
            5'd16: begin fli_s_val = 32'h3f800000; fli_d_val = 64'h3ff0000000000000; end
            5'd17: begin fli_s_val = 32'h3fa00000; fli_d_val = 64'h3ff4000000000000; end
            5'd18: begin fli_s_val = 32'h3fc00000; fli_d_val = 64'h3ff8000000000000; end
            5'd19: begin fli_s_val = 32'h3fe00000; fli_d_val = 64'h3ffc000000000000; end
            5'd20: begin fli_s_val = 32'h40000000; fli_d_val = 64'h4000000000000000; end
            5'd21: begin fli_s_val = 32'h40200000; fli_d_val = 64'h4004000000000000; end
            5'd22: begin fli_s_val = 32'h40400000; fli_d_val = 64'h4008000000000000; end
            5'd23: begin fli_s_val = 32'h40800000; fli_d_val = 64'h4010000000000000; end
            5'd24: begin fli_s_val = 32'h41000000; fli_d_val = 64'h4020000000000000; end
            5'd25: begin fli_s_val = 32'h41800000; fli_d_val = 64'h4030000000000000; end
            5'd26: begin fli_s_val = 32'h43000000; fli_d_val = 64'h4060000000000000; end
            5'd27: begin fli_s_val = 32'h43800000; fli_d_val = 64'h4070000000000000; end
            5'd28: begin fli_s_val = 32'h47000000; fli_d_val = 64'h40e0000000000000; end
            5'd29: begin fli_s_val = 32'h47800000; fli_d_val = 64'h40f0000000000000; end
            5'd30: begin fli_s_val = 32'h7f800000; fli_d_val = 64'h7ff0000000000000; end
            5'd31: begin fli_s_val = 32'h7fc00000; fli_d_val = 64'h7ff8000000000000; end
        endcase
    end

    logic [63:0] a_boxed;
    logic [63:0] b_boxed;
    logic [63:0] canon_qnan;
    assign a_boxed    = fp_double ? a_d : box_f32(a_s);
    assign b_boxed    = fp_double ? b_d : box_f32(b_s);
    assign canon_qnan = fp_double ? CANON_QNAN_D : box_f32(CANON_QNAN_S);

    always_comb begin
        logic res_sign;
        fp_result  = '0;
        int_result = '0;
        fflags     = 5'd0;
        res_sign   = 1'b0;

        case (op)
            FPU_SGNJ, FPU_SGNJN, FPU_SGNJX: begin
                if (op == FPU_SGNJ) begin
                    res_sign = b_sign;
                end
                else if (op == FPU_SGNJN) begin
                    res_sign = !b_sign;
                end
                else begin
                    res_sign = a_sign ^ b_sign;
                end
                if (fp_double) begin
                    fp_result = {res_sign, a_d[62:0]};
                end
                else begin
                    fp_result = box_f32({res_sign, a_s[30:0]});
                end
            end

            FPU_MIN, FPU_MAX: begin
                fflags[FFLAG_NV] = a_snan || b_snan;
                if (a_nan && b_nan) begin
                    fp_result = canon_qnan;
                end
                else if (a_nan) begin
                    fp_result = b_boxed;
                end
                else if (b_nan) begin
                    fp_result = a_boxed;
                end
                else if (op == FPU_MIN) begin
                    fp_result = min_takes_a ? a_boxed : b_boxed;
                end
                else begin
                    fp_result = min_takes_a ? b_boxed : a_boxed;
                end
            end

            FPU_MINM, FPU_MAXM: begin
                fflags[FFLAG_NV] = a_snan || b_snan;
                if (a_nan || b_nan) begin
                    fp_result = canon_qnan;
                end
                else if (op == FPU_MINM) begin
                    fp_result = min_takes_a ? a_boxed : b_boxed;
                end
                else begin
                    fp_result = min_takes_a ? b_boxed : a_boxed;
                end
            end

            FPU_FEQ: begin
                fflags[FFLAG_NV] = a_snan || b_snan;
                int_result = {31'd0, !(a_nan || b_nan) && val_eq};
            end

            FPU_FLT: begin
                fflags[FFLAG_NV] = a_nan || b_nan;
                int_result = {31'd0, !(a_nan || b_nan) && val_lt};
            end

            FPU_FLE: begin
                fflags[FFLAG_NV] = a_nan || b_nan;
                int_result = {31'd0, !(a_nan || b_nan) && (val_lt || val_eq)};
            end

            FPU_FLTQ: begin
                fflags[FFLAG_NV] = a_snan || b_snan;
                int_result = {31'd0, !(a_nan || b_nan) && val_lt};
            end

            FPU_FLEQ: begin
                fflags[FFLAG_NV] = a_snan || b_snan;
                int_result = {31'd0, !(a_nan || b_nan) && (val_lt || val_eq)};
            end

            FPU_CLASS: begin
                int_result = {22'd0,
                    a_qnan,
                    a_snan,
                    !a_sign && a_inf,
                    !a_sign && a_norm,
                    !a_sign && a_sub,
                    !a_sign && a_zero,
                     a_sign && a_zero,
                     a_sign && a_sub,
                     a_sign && a_norm,
                     a_sign && a_inf};
            end

            FPU_MV_XW: begin
                // Copies raw low 32 bits without NaN-box check.
                int_result = fs1[31:0];
            end

            FPU_MV_WX: begin
                fp_result = box_f32(rs1_int);
            end

            FPU_MVH_XD: begin
                int_result = fs1[63:32];
            end

            FPU_MVP_DX: begin
                fp_result = {rs2_int, rs1_int};
            end

            FPU_FLI: begin
                fp_result = fp_double ? fli_d_val : box_f32(fli_s_val);
            end

            default: begin
            end
        endcase
    end
endmodule
