`ifndef PHOENIX_FPU_FAST_SV
`define PHOENIX_FPU_FAST_SV
`include "phoenix_pkg.vh"
`include "phoenix_fpu_pkg.vh"

// Single-cycle registered FP fast unit: FSGNJ*, FMIN/FMAX/FMINM/FMAXM,
// FEQ/FLT/FLE/FLTQ/FLEQ, FCLASS, FMV.X.W/W.X, Zfa FMVH.X.D/FMVP.D.X/FLI.
module phoenix_fpu_fast #(
    parameter int TAG_W = 8
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 flush,
    input  logic                 valid_in,
    input  phoenix_pkg::fpu_op_t op_in,
    input  logic                 is_double_in,
    input  logic [63:0]          a_in,      // rs1 (FP or int in [31:0])
    input  logic [63:0]          b_in,      // rs2 (FP or int in [31:0])
    input  logic [4:0]           imm5_in,   // FLI index
    input  logic [TAG_W-1:0]     tag_in,
    output logic                 valid_out,
    output logic [63:0]          result_out,
    output logic [4:0]           fflags_out,
    output logic [TAG_W-1:0]     tag_out
);
    import phoenix_pkg::*;
    import phoenix_fpu_pkg::*;

    fp_unpacked_t ua;
    fp_unpacked_t ub;
    assign ua = fp_unpack(a_in, is_double_in);
    assign ub = fp_unpack(b_in, is_double_in);

    // Magnitude comparison directly on raw IEEE-754 inputs (bypasses fp_unpack NaN-box
    // check because NaN cases override a_lt_b and a_eq_b in every consumer below).
    logic        a_lt_b;
    logic        a_eq_b;
    logic        both_zero;
    logic        a_neg_zero;
    logic        b_neg_zero;

    always_comb begin
        logic [62:0] mag_a;
        logic [62:0] mag_b;
        logic        a_sign_raw;
        logic        b_sign_raw;
        logic        mag_lt;
        logic        mag_eq;
        mag_a      = is_double_in ? a_in[62:0] : {32'b0, a_in[30:0]};
        mag_b      = is_double_in ? b_in[62:0] : {32'b0, b_in[30:0]};
        a_sign_raw = is_double_in ? a_in[63] : a_in[31];
        b_sign_raw = is_double_in ? b_in[63] : b_in[31];
        mag_lt     = (mag_a < mag_b);
        mag_eq     = (mag_a == mag_b);
        both_zero  = (mag_a == 63'd0) && (mag_b == 63'd0);
        a_neg_zero = (mag_a == 63'd0) && a_sign_raw;
        b_neg_zero = (mag_b == 63'd0) && b_sign_raw;
        a_eq_b     = both_zero || ((a_sign_raw == b_sign_raw) && mag_eq);
        if (both_zero) begin
            a_lt_b = 1'b0;
        end
        else if (a_sign_raw != b_sign_raw) begin
            a_lt_b = a_sign_raw;
        end
        else if (a_sign_raw) begin
            a_lt_b = !mag_lt && !mag_eq;
        end
        else begin
            a_lt_b = mag_lt;
        end
    end

    // Zfa FLI constant lookup table.
    function automatic logic [63:0] fli_value(input logic [4:0] idx, input logic dbl);
        logic [31:0] s;
        logic [63:0] d;
        case (idx)
            5'd0:  begin s = 32'hbf80_0000; d = 64'hbff0_0000_0000_0000; end // -1.0
            5'd1:  begin s = 32'h0080_0000; d = 64'h0010_0000_0000_0000; end // min normal
            5'd2:  begin s = 32'h3780_0000; d = 64'h3ef0_0000_0000_0000; end // 2^-16
            5'd3:  begin s = 32'h3800_0000; d = 64'h3f00_0000_0000_0000; end // 2^-15
            5'd4:  begin s = 32'h3b80_0000; d = 64'h3f70_0000_0000_0000; end // 2^-8
            5'd5:  begin s = 32'h3c00_0000; d = 64'h3f80_0000_0000_0000; end // 2^-7
            5'd6:  begin s = 32'h3d80_0000; d = 64'h3fb0_0000_0000_0000; end // 2^-4
            5'd7:  begin s = 32'h3e00_0000; d = 64'h3fc0_0000_0000_0000; end // 2^-3
            5'd8:  begin s = 32'h3e80_0000; d = 64'h3fd0_0000_0000_0000; end // 0.25
            5'd9:  begin s = 32'h3ea0_0000; d = 64'h3fd4_0000_0000_0000; end // 0.3125
            5'd10: begin s = 32'h3ec0_0000; d = 64'h3fd8_0000_0000_0000; end // 0.375
            5'd11: begin s = 32'h3ee0_0000; d = 64'h3fdc_0000_0000_0000; end // 0.4375
            5'd12: begin s = 32'h3f00_0000; d = 64'h3fe0_0000_0000_0000; end // 0.5
            5'd13: begin s = 32'h3f20_0000; d = 64'h3fe4_0000_0000_0000; end // 0.625
            5'd14: begin s = 32'h3f40_0000; d = 64'h3fe8_0000_0000_0000; end // 0.75
            5'd15: begin s = 32'h3f60_0000; d = 64'h3fec_0000_0000_0000; end // 0.875
            5'd16: begin s = 32'h3f80_0000; d = 64'h3ff0_0000_0000_0000; end // 1.0
            5'd17: begin s = 32'h3fa0_0000; d = 64'h3ff4_0000_0000_0000; end // 1.25
            5'd18: begin s = 32'h3fc0_0000; d = 64'h3ff8_0000_0000_0000; end // 1.5
            5'd19: begin s = 32'h3fe0_0000; d = 64'h3ffc_0000_0000_0000; end // 1.75
            5'd20: begin s = 32'h4000_0000; d = 64'h4000_0000_0000_0000; end // 2.0
            5'd21: begin s = 32'h4020_0000; d = 64'h4004_0000_0000_0000; end // 2.5
            5'd22: begin s = 32'h4040_0000; d = 64'h4008_0000_0000_0000; end // 3.0
            5'd23: begin s = 32'h4080_0000; d = 64'h4010_0000_0000_0000; end // 4.0
            5'd24: begin s = 32'h4100_0000; d = 64'h4020_0000_0000_0000; end // 8.0
            5'd25: begin s = 32'h4180_0000; d = 64'h4030_0000_0000_0000; end // 16.0
            5'd26: begin s = 32'h4300_0000; d = 64'h4060_0000_0000_0000; end // 128.0
            5'd27: begin s = 32'h4380_0000; d = 64'h4070_0000_0000_0000; end // 256.0
            5'd28: begin s = 32'h4700_0000; d = 64'h40e0_0000_0000_0000; end // 2^15
            5'd29: begin s = 32'h4780_0000; d = 64'h40f0_0000_0000_0000; end // 2^16
            5'd30: begin s = 32'h7f80_0000; d = 64'h7ff0_0000_0000_0000; end // +inf
            default: begin s = CANON_QNAN_S; d = CANON_QNAN_D; end          // qNaN
        endcase
        return dbl ? d : {32'hffff_ffff, s};
    endfunction

    logic [63:0] res_comb;
    logic [4:0]  flags_comb;
    logic [63:0] canon_nan;
    assign canon_nan = is_double_in ? CANON_QNAN_D : {32'hffff_ffff, CANON_QNAN_S};

    always_comb begin
        logic       is_max;
        logic [9:0] cls;
        logic       is_norm;

        res_comb   = 64'd0;
        flags_comb = 5'd0;
        is_max     = 1'b0;
        cls        = 10'd0;
        is_norm    = 1'b0;

        case (op_in)
            FPU_FSGNJ: begin
                res_comb = is_double_in ? {ub.sign, ua.raw_norm[62:0]}
                                        : {32'hffff_ffff, ub.sign, ua.raw_norm[30:0]};
            end

            FPU_FSGNJN: begin
                res_comb = is_double_in ? {!ub.sign, ua.raw_norm[62:0]}
                                        : {32'hffff_ffff, !ub.sign, ua.raw_norm[30:0]};
            end

            FPU_FSGNJX: begin
                res_comb = is_double_in ? {ua.sign ^ ub.sign, ua.raw_norm[62:0]}
                                        : {32'hffff_ffff, ua.sign ^ ub.sign, ua.raw_norm[30:0]};
            end

            FPU_FMIN, FPU_FMAX: begin
                is_max = (op_in == FPU_FMAX);
                flags_comb[FFLAG_NV] = ua.is_snan || ub.is_snan;
                if (ua.is_nan && ub.is_nan) begin
                    res_comb = canon_nan;
                end
                else if (ua.is_nan) begin
                    res_comb = ub.raw_norm;
                end
                else if (ub.is_nan) begin
                    res_comb = ua.raw_norm;
                end
                else if (both_zero) begin
                    res_comb = is_max ? (a_neg_zero ? ub.raw_norm : ua.raw_norm)
                                      : (b_neg_zero ? ub.raw_norm : ua.raw_norm);
                end
                else begin
                    res_comb = (is_max ? !a_lt_b : a_lt_b) ? ua.raw_norm : ub.raw_norm;
                end
            end

            FPU_FMINM, FPU_FMAXM: begin
                is_max = (op_in == FPU_FMAXM);
                flags_comb[FFLAG_NV] = ua.is_snan || ub.is_snan;
                if (ua.is_nan || ub.is_nan) begin
                    res_comb = canon_nan;
                end
                else if (both_zero) begin
                    res_comb = is_max ? (a_neg_zero ? ub.raw_norm : ua.raw_norm)
                                      : (b_neg_zero ? ub.raw_norm : ua.raw_norm);
                end
                else begin
                    res_comb = (is_max ? !a_lt_b : a_lt_b) ? ua.raw_norm : ub.raw_norm;
                end
            end

            FPU_FEQ: begin
                flags_comb[FFLAG_NV] = ua.is_snan || ub.is_snan;
                res_comb = (ua.is_nan || ub.is_nan) ? 64'd0 : {63'd0, a_eq_b};
            end

            FPU_FLT, FPU_FLE: begin
                flags_comb[FFLAG_NV] = ua.is_nan || ub.is_nan;
                if (ua.is_nan || ub.is_nan) begin
                    res_comb = 64'd0;
                end
                else begin
                    res_comb = {63'd0, (op_in == FPU_FLT) ? a_lt_b : (a_lt_b || a_eq_b)};
                end
            end

            FPU_FLTQ, FPU_FLEQ: begin
                flags_comb[FFLAG_NV] = ua.is_snan || ub.is_snan;
                if (ua.is_nan || ub.is_nan) begin
                    res_comb = 64'd0;
                end
                else begin
                    res_comb = {63'd0, (op_in == FPU_FLTQ) ? a_lt_b : (a_lt_b || a_eq_b)};
                end
            end

            FPU_FCLASS: begin
                is_norm = !ua.is_zero && !ua.is_sub && !ua.is_inf && !ua.is_nan;
                cls[0] = ua.sign && ua.is_inf;
                cls[1] = ua.sign && is_norm;
                cls[2] = ua.sign && ua.is_sub;
                cls[3] = ua.sign && ua.is_zero;
                cls[4] = !ua.sign && ua.is_zero;
                cls[5] = !ua.sign && ua.is_sub;
                cls[6] = !ua.sign && is_norm;
                cls[7] = !ua.sign && ua.is_inf;
                cls[8] = ua.is_snan;
                cls[9] = ua.is_qnan;
                res_comb = {54'd0, cls};
            end

            FPU_FMV_X_W: begin
                // Raw bit move without NaN-box check.
                res_comb = {32'd0, a_in[31:0]};
            end

            FPU_FMV_W_X: begin
                res_comb = {32'hffff_ffff, a_in[31:0]};
            end

            FPU_FMVH_X_D: begin
                res_comb = {32'd0, a_in[63:32]};
            end

            FPU_FMVP_D_X: begin
                res_comb = {b_in[31:0], a_in[31:0]};
            end

            FPU_FLI: begin
                res_comb = fli_value(imm5_in, is_double_in);
            end

            default: begin
                res_comb = 64'd0;
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            valid_out  <= 1'b0;
            result_out <= '0;
            fflags_out <= '0;
            tag_out    <= '0;
        end
        else begin
            valid_out  <= valid_in && !flush;
            result_out <= res_comb;
            fflags_out <= flags_comb;
            tag_out    <= tag_in;
        end
    end
endmodule
`endif
