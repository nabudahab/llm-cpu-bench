`ifndef NOVA_FPU_CVT_SD
`define NOVA_FPU_CVT_SD

// 3-stage pipelined exact IEEE-754 conversions between single (F) and double (D).
// Stage 1 extracts, classifies, computes unrounded result and subnormal shift;
// Stage 2 performs the subnormal shift into registers; Stage 3 rounds and packs.
module fpu_cvt_sd (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        to_single, // 1: FCVT.S.D, 0: FCVT.D.S
    input  logic [2:0]  rm,
    input  logic [63:0] in_d,
    input  logic [31:0] in_s,
    output logic [63:0] out_d,
    output logic [31:0] out_s,
    output logic [4:0]  fflags     // {NV, DZ, OF, UF, NX}
);
    /* verilator no_inline_module */
    localparam logic [2:0]
        RM_RNE = 3'b000,
        RM_RTZ = 3'b001,
        RM_RDN = 3'b010,
        RM_RUP = 3'b011,
        RM_RMM = 3'b100;

    function automatic logic round_inc(
        input logic sign, input logic lsb, input logic g, input logic r, input logic st, input logic [2:0] mode
    );
        logic rs;
        rs = r | st;
        case (mode)
            RM_RNE:  return g && (rs || lsb);
            RM_RTZ:  return 1'b0;
            RM_RDN:  return sign && (g || rs);
            RM_RUP:  return (!sign) && (g || rs);
            RM_RMM:  return g;
            default: return 1'b0;
        endcase
    endfunction

    // Stage 1 -> Stage 2 pipeline registers.
    logic              s1_done_r;
    logic              s1_sign_r;
    logic [2:0]        s1_rm_r;
    logic [63:0]       s1_out_d_r;
    logic [31:0]       s1_out_s_r;
    logic [4:0]        s1_flags_r;
    logic              s1_tiny_r;
    logic signed [13:0] s1_sh_r;
    logic [26:0]       s1_src_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_done_r  <= 1'b0;
            s1_sign_r  <= 1'b0;
            s1_rm_r    <= 3'd0;
            s1_out_d_r <= 64'd0;
            s1_out_s_r <= 32'd0;
            s1_flags_r <= 5'd0;
            s1_tiny_r  <= 1'b0;
            s1_sh_r    <= 14'sd0;
            s1_src_r   <= 27'd0;
        end
        else begin
            logic s_s, s_d, st, inc_u, inx, tiny, ovf, inc_sub_d;
            logic [7:0] er_s, bs;
            logic [22:0] fr_s, fs;
            logic [4:0] lz;
            logic [23:0] norm;
            logic [10:0] ed, er_d;
            logic [51:0] fr_d;
            logic signed [13:0] eu, eu_rnd;
            logic [25:0] sig;
            logic [24:0] rnd_u;

            s_s       = in_s[31];
            er_s      = in_s[30:23];
            fr_s      = in_s[22:0];
            s_d       = in_d[63];
            er_d      = in_d[62:52];
            fr_d      = in_d[51:0];
            lz        = 5'd0;
            norm      = 24'd0;
            ed        = 11'd0;
            st        = 1'b0;
            inc_u     = 1'b0;
            inx       = 1'b0;
            tiny      = 1'b0;
            ovf       = 1'b0;
            inc_sub_d = 1'b0;
            bs        = 8'd0;
            fs        = 23'd0;
            eu        = 14'sd0;
            eu_rnd    = 14'sd0;
            sig       = 26'd0;
            rnd_u     = 25'd0;

            s1_done_r  <= 1'b1;
            s1_sign_r  <= s_d;
            s1_rm_r    <= rm;
            s1_out_d_r <= 64'd0;
            s1_out_s_r <= 32'd0;
            s1_flags_r <= 5'd0;
            s1_tiny_r  <= 1'b0;
            s1_sh_r    <= 14'sd0;
            s1_src_r   <= 27'd0;

            if (!to_single) begin
                if (er_s == 8'hFF) begin
                    if (fr_s == 23'd0) begin
                        s1_out_d_r <= {s_s, 11'h7FF, 52'd0};
                    end
                    else begin
                        s1_out_d_r <= 64'h7FF8_0000_0000_0000;
                        s1_flags_r <= {!fr_s[22], 4'b0};
                    end
                end
                else if (er_s == 8'h00) begin
                    if (fr_s == 23'd0) begin
                        s1_out_d_r <= {s_s, 63'd0};
                    end
                    else begin
                        for (int i = 0; i < 23; i++) begin
                            if (fr_s[i]) begin
                                lz = 5'(22 - i);
                            end
                        end
                        norm       = {1'b0, fr_s} << (lz + 1'b1);
                        ed         = 11'(1023 - 126 - 1) - 11'(lz);
                        s1_out_d_r <= {s_s, ed, norm[22:0], 29'd0};
                    end
                end
                else begin
                    ed         = 11'(er_s) + 11'(1023 - 127);
                    s1_out_d_r <= {s_s, ed, fr_s, 29'd0};
                end
            end
            else begin
                if (er_d == 11'h7FF) begin
                    if (fr_d == 52'd0) begin
                        s1_out_s_r <= {s_d, 8'hFF, 23'd0};
                    end
                    else begin
                        s1_out_s_r <= 32'h7FC0_0000;
                        s1_flags_r <= {!fr_d[51], 4'b0};
                    end
                end
                else if (er_d == 11'h000) begin
                    if (fr_d == 52'd0) begin
                        s1_out_s_r <= {s_d, 31'd0};
                    end
                    else begin
                        inc_sub_d  = round_inc(s_d, 1'b0, 1'b0, 1'b0, 1'b1, rm);
                        s1_out_s_r <= inc_sub_d ? {s_d, 31'd1} : {s_d, 31'd0};
                        s1_flags_r <= 5'b00011;
                    end
                end
                else begin
                    eu     = $signed({3'b0, er_d}) - 14'sd1023;
                    sig    = {1'b1, fr_d[51:27]};
                    st     = |fr_d[26:0];
                    inc_u  = round_inc(s_d, sig[2], sig[1], sig[0], st, rm);
                    rnd_u  = {1'b0, sig[25:2]} + {24'd0, inc_u};
                    eu_rnd = eu + (rnd_u[24] ? 14'sd1 : 14'sd0);
                    inx    = sig[1] | sig[0] | st;
                    tiny   = (eu_rnd < -14'sd126);
                    ovf    = (eu_rnd > 14'sd127);

                    if (ovf) begin
                        s1_flags_r <= 5'b00101;
                        if (rm == RM_RNE || rm == RM_RMM || (rm == RM_RUP && !s_d) || (rm == RM_RDN && s_d)) begin
                            s1_out_s_r <= {s_d, 8'hFF, 23'd0};
                        end
                        else begin
                            s1_out_s_r <= {s_d, 8'hFE, 23'h7FFFFF};
                        end
                    end
                    else if (eu >= -14'sd126) begin
                        bs         = 8'(eu_rnd + 14'sd127);
                        fs         = rnd_u[24] ? rnd_u[23:1] : rnd_u[22:0];
                        s1_out_s_r <= {s_d, bs, fs};
                        s1_flags_r <= {4'b0, inx};
                    end
                    else begin
                        s1_done_r <= 1'b0;
                        s1_tiny_r <= tiny;
                        s1_sh_r   <= -14'sd126 - eu;
                        s1_src_r  <= {sig, st};
                    end
                end
            end
        end
    end

    // Stage 2 -> Stage 3 pipeline registers (isolates subnormal shift from round/pack).
    logic        s2_done_r;
    logic        s2_sign_r;
    logic [2:0]  s2_rm_r;
    logic [63:0] s2_out_d_r;
    logic [31:0] s2_out_s_r;
    logic [4:0]  s2_flags_r;
    logic        s2_tiny_r;
    logic [26:0] s2_outv_r;
    logic        s2_sst_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s2_done_r  <= 1'b0;
            s2_sign_r  <= 1'b0;
            s2_rm_r    <= 3'd0;
            s2_out_d_r <= 64'd0;
            s2_out_s_r <= 32'd0;
            s2_flags_r <= 5'd0;
            s2_tiny_r  <= 1'b0;
            s2_outv_r  <= 27'd0;
            s2_sst_r   <= 1'b0;
        end
        else begin
            logic [26:0] v;
            logic sst;
            logic [4:0] sh;
            s2_done_r  <= s1_done_r;
            s2_sign_r  <= s1_sign_r;
            s2_rm_r    <= s1_rm_r;
            s2_out_d_r <= s1_out_d_r;
            s2_out_s_r <= s1_out_s_r;
            s2_flags_r <= s1_flags_r;
            s2_tiny_r  <= s1_tiny_r;
            v   = s1_src_r;
            sst = 1'b0;
            sh  = s1_sh_r[4:0];
            if (s1_sh_r >= 14'sd27) begin
                v   = 27'd0;
                sst = |s1_src_r;
            end
            else begin
                // Logarithmic right shift with sticky avoids wide (1<<sh)-1 mux cone.
                if (sh[4]) begin sst = sst | (|v[15:0]); v = v >> 16; end
                if (sh[3]) begin sst = sst | (|v[7:0]);  v = v >> 8;  end
                if (sh[2]) begin sst = sst | (|v[3:0]);  v = v >> 4;  end
                if (sh[1]) begin sst = sst | (|v[1:0]);  v = v >> 2;  end
                if (sh[0]) begin sst = sst | v[0];       v = v >> 1;  end
            end
            s2_outv_r <= v;
            s2_sst_r  <= sst | v[0];
        end
    end

    // Stage 3: rounding and packing (purely from stage-2 FFs).
    always_comb begin
        logic inc_s, inx_s;
        logic [24:0] rnd_s;

        out_d  = s2_out_d_r;
        out_s  = s2_out_s_r;
        fflags = s2_flags_r;
        inc_s  = 1'b0;
        inx_s  = 1'b0;
        rnd_s  = 25'd0;

        if (!s2_done_r) begin
            inc_s = round_inc(s2_sign_r, s2_outv_r[3], s2_outv_r[2], s2_outv_r[1], s2_sst_r, s2_rm_r);
            rnd_s = {1'b0, s2_outv_r[26:3]} + {24'd0, inc_s};
            inx_s = s2_outv_r[2] | s2_outv_r[1] | s2_sst_r;
            if (rnd_s[23]) begin
                out_s = {s2_sign_r, 8'd1, 23'd0};
            end
            else begin
                out_s = {s2_sign_r, 8'd0, rnd_s[22:0]};
            end
            fflags = {3'b0, (s2_tiny_r && inx_s), inx_s};
        end
    end
endmodule
`endif
