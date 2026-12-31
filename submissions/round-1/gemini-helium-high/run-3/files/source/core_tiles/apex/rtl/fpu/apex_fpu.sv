`include "apex_fpu_pkg.vh"

// Complete IEEE-754 RV32F + RV32D execution unit.
// All execution paths are pipelined or iterative with registered outputs so
// no combinational path leaves the FPU:
//   - Pipelined 3-cycle fast ops (f0 capture -> f1 compute/shift -> f2 round/pack):
//     FSGNJ/N/X, FMIN/MAX, FEQ/FLT/FLE, FCLASS, FMV.X.W, FMV.W.X,
//     FCVT.S.D, FCVT.D.S, FCVT.{W,WU}.{S,D}, FCVT.{S,D}.{W,WU}
//   - Pipelined 6-cycle unified S+D FMA/FADD/FSUB/FMUL (1 op/cycle throughput)
//   - Iterative exact unified S+D FDIV/FSQRT (single shares the 2-stage fcvt.s.d
//     converter during ST_PACK; caller stalls FOP_FCVT_S_D while div_d_cvt_busy).
module apex_fpu (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        flush,

    input  logic        issue_valid,
    input  apex_fpu_pkg::fpu_op_t op,
    input  logic        is_double,     // 1 = D format, 0 = S format
    input  logic [2:0]  rm,            // resolved rounding mode (0..4)
    input  logic [4:0]  rd,
    input  logic [63:0] fs1,
    input  logic [63:0] fs2,
    input  logic [63:0] fs3,
    input  logic [31:0] rs1,

    // Pipelined fast-op result (registered, 3 cycles after issue)
    output logic        fast_busy,
    output logic        fast_valid,
    output logic        fast_to_gpr,   // 1 = write x[fast_rd], 0 = write f[fast_rd]
    output logic [31:0] fast_gpr_res,
    output logic [63:0] fast_fpu_res,
    output logic [4:0]  fast_fflags,
    output logic [4:0]  fast_rd,

    // Legacy single-precision ports tied off (all ops share u_fma_d / u_div_d)
    output logic        fma_s_valid,
    output logic [63:0] fma_s_res,
    output logic [4:0]  fma_s_fflags,
    output logic [4:0]  fma_s_rd,
    output logic        fma_s_in_busy,

    output logic        fma_d_valid,
    output logic [63:0] fma_d_res,
    output logic [4:0]  fma_d_fflags,
    output logic [4:0]  fma_d_rd,

    output logic        div_s_busy,
    output logic        div_s_done,
    output logic [63:0] div_s_res,
    output logic [4:0]  div_s_fflags,
    output logic [4:0]  div_s_rd,

    output logic        div_d_busy,
    output logic        div_d_done,
    output logic        div_d_cvt_busy,
    output logic [63:0] div_d_res,
    output logic [4:0]  div_d_fflags,
    output logic [4:0]  div_d_rd
);
    import apex_fpu_pkg::*;

    // ---- Shared helper functions ----

    function automatic logic [9:0] fclass_s(input logic [31:0] x);
        logic s;
        logic [7:0] e;
        logic [22:0] m;
        s = x[31];
        e = x[30:23];
        m = x[22:0];
        if (&e && m != '0) return m[22] ? 10'h200 : 10'h100;
        if (&e && m == '0) return s ? 10'h001 : 10'h080;
        if (e == '0 && m == '0) return s ? 10'h008 : 10'h010;
        if (e == '0 && m != '0) return s ? 10'h004 : 10'h020;
        return s ? 10'h002 : 10'h040;
    endfunction

    function automatic logic [9:0] fclass_d(input logic [63:0] x);
        logic s;
        logic [10:0] e;
        logic [51:0] m;
        s = x[63];
        e = x[62:52];
        m = x[51:0];
        if (&e && m != '0) return m[51] ? 10'h200 : 10'h100;
        if (&e && m == '0) return s ? 10'h001 : 10'h080;
        if (e == '0 && m == '0) return s ? 10'h008 : 10'h010;
        if (e == '0 && m != '0) return s ? 10'h004 : 10'h020;
        return s ? 10'h002 : 10'h040;
    endfunction

    function automatic void fcmp_mag_d(
        input  logic [63:0] a,
        input  logic [63:0] b,
        output logic        lt,
        output logic        eq
    );
        logic both_z;
        both_z = (a[62:0] == '0) && (b[62:0] == '0);
        eq = both_z || (a == b);
        if (both_z) begin
            lt = 1'b0;
        end
        else if (a[63] != b[63]) begin
            lt = a[63];
        end
        else if (!a[63]) begin
            lt = a[62:0] < b[62:0];
        end
        else begin
            lt = a[62:0] > b[62:0];
        end
    endfunction

    function automatic void fcmp_mag_s(
        input  logic [31:0] a,
        input  logic [31:0] b,
        output logic        lt,
        output logic        eq
    );
        logic both_z;
        both_z = (a[30:0] == '0) && (b[30:0] == '0);
        eq = both_z || (a == b);
        if (both_z) begin
            lt = 1'b0;
        end
        else if (a[31] != b[31]) begin
            lt = a[31];
        end
        else if (!a[31]) begin
            lt = a[30:0] < b[30:0];
        end
        else begin
            lt = a[30:0] > b[30:0];
        end
    endfunction

    function automatic void fcvt_d_s(
        input  logic [31:0] f,
        output logic [63:0] res,
        output logic [4:0]  flags
    );
        logic s;
        logic [7:0] e;
        logic [22:0] m;
        logic [4:0]  sh;
        logic [22:0] norm_m;
        logic [10:0] e_d;

        s = f[31];
        e = f[30:23];
        m = f[22:0];
        flags = '0;
        if (&e && m != '0) begin
            res = CANON_NAN_D;
            flags[FFLAG_NV] = !m[22];
        end
        else if (&e) begin
            res = {s, 11'h7FF, 52'd0};
        end
        else if (e == '0 && m == '0) begin
            res = {s, 63'd0};
        end
        else if (e == '0) begin
            sh = 5'd0;
            for (int i = 0; i < 23; i++) begin
                if (m[i]) begin
                    sh = 5'(22 - i);
                end
            end
            norm_m = {m[21:0], 1'b0};
            if (sh[0]) norm_m = {norm_m[21:0], 1'b0};
            if (sh[1]) norm_m = {norm_m[20:0], 2'b0};
            if (sh[2]) norm_m = {norm_m[18:0], 4'b0};
            if (sh[3]) norm_m = {norm_m[14:0], 8'b0};
            if (sh[4]) norm_m = {norm_m[6:0], 16'b0};
            e_d    = 11'(1023 - 126 - 1) - 11'({6'd0, sh});
            res    = {s, e_d, norm_m, 29'd0};
        end
        else begin
            e_d = 11'(e) + 11'(1023 - 127);
            res = {s, e_d, m, 29'd0};
        end
    endfunction

    // ---- Op classification ----
    logic fma_is_fnm, fma_is_sub;
    logic is_fma_op, is_div_op, is_fast_op;

    always_comb begin
        is_fma_op  = 1'b0;
        is_div_op  = 1'b0;
        is_fast_op = 1'b0;
        fma_is_fnm = 1'b0;
        fma_is_sub = 1'b0;
        case (op)
            FOP_FMADD:  is_fma_op = 1'b1;
            FOP_FMSUB:  begin is_fma_op = 1'b1; fma_is_sub = 1'b1; end
            FOP_FNMSUB: begin is_fma_op = 1'b1; fma_is_fnm = 1'b1; end
            FOP_FNMADD: begin is_fma_op = 1'b1; fma_is_fnm = 1'b1; fma_is_sub = 1'b1; end
            FOP_FADD:   is_fma_op = 1'b1;
            FOP_FSUB:   begin is_fma_op = 1'b1; fma_is_sub = 1'b1; end
            FOP_FMUL:   is_fma_op = 1'b1;
            FOP_FDIV, FOP_FSQRT: is_div_op = 1'b1;
            FOP_NONE:   begin end
            default:    is_fast_op = 1'b1;
        endcase
    end

    wire is_addsub = (op == FOP_FADD) || (op == FOP_FSUB);
    wire is_mul    = (op == FOP_FMUL);

    // Shared registered input stage breaks forwarding -> fcvt_d_s -> u_fma_d/u_div_d timing.
    logic        f0_valid;
    fpu_op_t     f0_op;
    logic        f0_double;
    logic [2:0]  f0_rm;
    logic [4:0]  f0_rd;
    logic [63:0] f0_fs1;
    logic [63:0] f0_fs2;
    logic [63:0] f0_fs3;
    logic [31:0] f0_rs1;
    logic        in_fma_valid_r;
    logic        in_fma_fnm_r;
    logic        in_fma_sub_r;
    logic        in_addsub_r;
    logic        in_mul_r;
    logic        in_div_valid_r;
    logic        in_sqrt_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f0_valid       <= 1'b0;
            f0_op          <= FOP_NONE;
            f0_double      <= 1'b0;
            f0_rm          <= 3'd0;
            f0_rd          <= 5'd0;
            f0_fs1         <= 64'd0;
            f0_fs2         <= 64'd0;
            f0_fs3         <= 64'd0;
            f0_rs1         <= 32'd0;
            in_fma_valid_r <= 1'b0;
            in_fma_fnm_r   <= 1'b0;
            in_fma_sub_r   <= 1'b0;
            in_addsub_r    <= 1'b0;
            in_mul_r       <= 1'b0;
            in_div_valid_r <= 1'b0;
            in_sqrt_r      <= 1'b0;
        end
        else if (flush) begin
            f0_valid       <= 1'b0;
            in_fma_valid_r <= 1'b0;
            in_div_valid_r <= 1'b0;
        end
        else begin
            f0_valid       <= issue_valid && is_fast_op;
            // Single-precision FMA stages through f0 for fcvt_d_s; double-precision bypasses directly to u_fma_d.
            in_fma_valid_r <= issue_valid && is_fma_op && !is_double;
            in_div_valid_r <= issue_valid && is_div_op;
            // Capture operand/control registers unconditionally so issue_valid never drives 250+ CE pins.
            f0_op        <= op;
            f0_double    <= is_double;
            f0_rm        <= rm;
            f0_rd        <= rd;
            f0_fs1       <= fs1;
            f0_fs2       <= fs2;
            f0_fs3       <= fs3;
            f0_rs1       <= rs1;
            in_fma_fnm_r <= fma_is_fnm;
            in_fma_sub_r <= fma_is_sub;
            in_addsub_r  <= is_addsub;
            in_mul_r     <= is_mul;
            in_sqrt_r    <= (op == FOP_FSQRT);
        end
    end

    // Exact S -> D widening computed strictly from registered f0_fs* operands.
    wire [31:0] s1 = unbox_s(f0_fs1);
    wire [31:0] s2 = unbox_s(f0_fs2);
    wire [31:0] s3 = unbox_s(f0_fs3);

    logic [63:0] f0_s1_d, f0_s2_d, f0_s3_d;
    logic [4:0]  f0_s1_df, f0_s2_df, f0_s3_df;
    always_comb begin
        fcvt_d_s(s1, f0_s1_d, f0_s1_df);
        fcvt_d_s(s2, f0_s2_d, f0_s2_df);
        fcvt_d_s(s3, f0_s3_d, f0_s3_df);
    end
    wire [63:0] s1_d_eff = f0_s1_df[FFLAG_NV] ? 64'h7FF0_0000_0000_0001 : f0_s1_d;
    wire [63:0] s2_d_eff = f0_s2_df[FFLAG_NV] ? 64'h7FF0_0000_0000_0001 : f0_s2_d;
    wire [63:0] s3_d_eff = f0_s3_df[FFLAG_NV] ? 64'h7FF0_0000_0000_0001 : f0_s3_d;

    wire [63:0] fma_a_in  = f0_double ? f0_fs1 : s1_d_eff;
    wire [63:0] fma_b_src = f0_double ? f0_fs2 : s2_d_eff;
    wire [63:0] fma_c_src = f0_double ? f0_fs3 : s3_d_eff;

    // Double-precision FMA bypasses f0 when no single-precision FMA is staged in f0.
    // Callers stall a double-precision FMA for one cycle when fma_s_in_busy is high.
    wire        fma_d_bypass   = issue_valid && is_fma_op && is_double && !in_fma_valid_r;
    wire        fma_in_valid   = in_fma_valid_r || fma_d_bypass;
    wire [63:0] fma_pipe_a     = in_fma_valid_r ? s1_d_eff : fs1;
    wire [63:0] fma_pipe_b_src = in_fma_valid_r ? s2_d_eff : fs2;
    wire [63:0] fma_pipe_c_src = in_fma_valid_r ? s3_d_eff : fs3;
    wire        fma_pipe_add   = in_fma_valid_r ? in_addsub_r : is_addsub;
    wire        fma_pipe_mul   = in_fma_valid_r ? in_mul_r    : is_mul;
    wire [63:0] fma_pipe_b     = fma_pipe_add ? 64'h3FF0_0000_0000_0000 : fma_pipe_b_src;
    wire [63:0] fma_pipe_c     = fma_pipe_add ? fma_pipe_b_src : (fma_pipe_mul ? {fma_pipe_a[63] ^ fma_pipe_b_src[63], 63'd0} : fma_pipe_c_src);
    wire        fma_pipe_fnm   = in_fma_valid_r ? in_fma_fnm_r : fma_is_fnm;
    wire        fma_pipe_sub   = in_fma_valid_r ? in_fma_sub_r : fma_is_sub;
    wire [2:0]  fma_pipe_rm    = in_fma_valid_r ? f0_rm : rm;
    wire        fma_pipe_dtag  = in_fma_valid_r ? f0_double : 1'b1;
    wire [4:0]  fma_pipe_rd    = in_fma_valid_r ? f0_rd : rd;

    assign fma_s_valid   = 1'b0;
    assign fma_s_res     = 64'd0;
    assign fma_s_fflags  = 5'd0;
    assign fma_s_rd      = 5'd0;
    assign fma_s_in_busy = in_fma_valid_r;

    (* keep_hierarchy = "yes" *)
    apex_fma_pipe #(.EXP_W(11), .MAN_W(52)) u_fma_d (
        .clk(clk), .n_rst(n_rst), .flush(flush),
        .valid_in(fma_in_valid),
        .a_in(fma_pipe_a), .b_in(fma_pipe_b), .c_in(fma_pipe_c),
        .is_fnm(fma_pipe_fnm), .is_sub(fma_pipe_sub),
        .rm_in(fma_pipe_rm), .is_double_tag_in(fma_pipe_dtag), .rd_in(fma_pipe_rd),
        .valid_out(fma_d_valid), .res_out(fma_d_res), .fflags_out(fma_d_fflags),
        .is_double_tag_out(), .rd_out(fma_d_rd)
    );

    // ---- Shared exact divider/sqrt unit ----
    logic        div_d_is_single_r;
    logic [2:0]  div_d_rm_r;
    logic [4:0]  div_d_rd_r;
    logic        div_d_raw_busy;
    logic        div_d_raw_done;
    logic        div_d_pack_active;
    logic [63:0] div_d_pack_res;
    logic [4:0]  div_d_pack_flags;
    logic [63:0] div_d_raw_res;
    logic [4:0]  div_d_raw_flags;
    logic [4:0]  div_d_raw_rd;

    logic        div_s_done_r;
    logic [63:0] div_s_res_r;
    logic [4:0]  div_s_flags_r;
    logic [4:0]  div_s_rd_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            div_d_is_single_r <= 1'b0;
            div_d_rm_r        <= 3'd0;
            div_d_rd_r        <= 5'd0;
        end
        else if (in_div_valid_r) begin
            div_d_is_single_r <= !f0_double;
            div_d_rm_r        <= f0_rm;
            div_d_rd_r        <= f0_rd;
        end
    end

    assign div_s_busy   = 1'b0;
    assign div_s_done   = 1'b0;
    assign div_s_res    = 64'd0;
    assign div_s_fflags = 5'd0;
    assign div_s_rd     = 5'd0;

    (* keep_hierarchy = "yes" *)
    apex_fdiv_sqrt #(.EXP_W(11), .MAN_W(52)) u_div_d (
        .clk(clk), .n_rst(n_rst), .flush(flush),
        .start(in_div_valid_r),
        .is_sqrt(in_sqrt_r),
        .is_single(!f0_double),
        .a_in(fma_a_in), .b_in(fma_b_src), .rm_in(f0_rm), .rd_in(f0_rd),
        .busy(div_d_raw_busy), .done(div_d_raw_done),
        .pack_active(div_d_pack_active), .pack_res_comb(div_d_pack_res), .pack_flags_comb(div_d_pack_flags),
        .res_out(div_d_raw_res), .fflags_out(div_d_raw_flags), .rd_out(div_d_raw_rd)
    );

    // Caller stalls FOP_FCVT_S_D and FOP_FCVT_W/WU.* while a single-precision div/sqrt is active
    // or completing its registered output edge so the shared fcvt.s.d + rsh54 pipeline never collides.
    assign div_d_cvt_busy = (in_div_valid_r && !f0_double)
                          || ((div_d_raw_busy || div_d_raw_done) && div_d_is_single_r);

    // ---- Fast-op Pipeline Stage 1 (unpack, CLZ, shift, simple ops) ----
    logic        f1_valid;
    fpu_op_t     f1_op;
    logic        f1_double;
    logic [2:0]  f1_rm;
    logic [4:0]  f1_rd;
    logic        f1_to_gpr;
    logic [31:0] f1_gpr_res;
    logic [63:0] f1_fpu_res;
    logic [4:0]  f1_fflags;

    // Split fcvt.s.d Stage 1 state (shared between FOP_FCVT_S_D and fdiv.s/fsqrt.s)
    logic        sd1_for_div;
    logic [4:0]  sd1_div_flags;
    logic [4:0]  sd1_div_rd;
    logic        sd1_special;
    logic [63:0] sd1_special_res;
    logic [4:0]  sd1_special_flags;
    logic        sd1_sign;
    logic [2:0]  sd1_rm;
    logic signed [13:0] sd1_e_s_biased;
    logic [52:0] sd1_sig_d;
    logic [53:0] sd1_sub_vec;
    // Stage-2 shift controls split the 6-stage 54-bit right-shifter into f1 (bits 1:0) and f2 (bits 5:2).
    logic [3:0]  rsh1_hi;
    logic        rsh1_st;
    logic        sd1_sub_ovf;
    logic        sd1_sub_pos;
    logic        ti1_use_rsh;
    logic        ti1_g_raw;
    logic        ti1_st_raw;

    // Split fcvt_to_int Stage 1 state
    logic        ti1_special;
    logic [31:0] ti1_special_res;
    logic [4:0]  ti1_special_flags;
    logic        ti1_sign;
    logic        ti1_unsigned;
    logic [2:0]  ti1_rm;
    logic [32:0] ti1_int_mag;
    logic        ti1_g;
    logic        ti1_st;

    // Split fcvt_from_int Stage 1 state
    logic        fi1_zero;
    logic        fi1_sign;
    logic        fi1_double;
    logic [2:0]  fi1_rm;
    logic [4:0]  fi1_lz;
    logic [31:0] fi1_norm;

    // Stage 1 combinational logic for simple fast ops + fcvt_d_s (reusing f0_s*_d)
    wire [31:0] f0_s1 = unbox_s(f0_fs1);
    wire [31:0] f0_s2 = unbox_s(f0_fs2);
    logic        c1_to_gpr;
    logic [31:0] c1_gpr_res;
    logic [63:0] c1_fpu_res;
    logic [4:0]  c1_fflags;

    always_comb begin
        logic [9:0] cls_s, cls_d;
        logic s1_nan, s2_nan, s1_snan, s2_snan, d1_nan, d2_nan, d1_snan, d2_snan;
        logic lt_d, eq_d, lt_s, eq_s;
        logic lt_eff, eq_eff;

        // Compare directly in native precision so fcvt_d_s never sits in front of FMIN/FMAX/FCMP.
        fcmp_mag_d(f0_fs1, f0_fs2, lt_d, eq_d);
        fcmp_mag_s(f0_s1, f0_s2, lt_s, eq_s);
        lt_eff = f0_double ? lt_d : lt_s;
        eq_eff = f0_double ? eq_d : eq_s;

        cls_s   = fclass_s(f0_s1);
        cls_d   = fclass_d(f0_fs1);
        s1_snan = cls_s[8];
        s1_nan  = cls_s[8] | cls_s[9];
        s2_snan = (&f0_s2[30:23]) && (f0_s2[22:0] != '0) && !f0_s2[22];
        s2_nan  = (&f0_s2[30:23]) && (f0_s2[22:0] != '0);
        d1_snan = cls_d[8];
        d1_nan  = cls_d[8] | cls_d[9];
        d2_snan = (&f0_fs2[62:52]) && (f0_fs2[51:0] != '0) && !f0_fs2[51];
        d2_nan  = (&f0_fs2[62:52]) && (f0_fs2[51:0] != '0);

        c1_to_gpr  = 1'b0;
        c1_gpr_res = 32'd0;
        c1_fpu_res = 64'd0;
        c1_fflags  = 5'd0;

        case (f0_op)
            FOP_FSGNJ:  c1_fpu_res = f0_double ? {f0_fs2[63], f0_fs1[62:0]} : box_s({f0_s2[31], f0_s1[30:0]});
            FOP_FSGNJN: c1_fpu_res = f0_double ? {~f0_fs2[63], f0_fs1[62:0]} : box_s({~f0_s2[31], f0_s1[30:0]});
            FOP_FSGNJX: c1_fpu_res = f0_double ? {f0_fs1[63] ^ f0_fs2[63], f0_fs1[62:0]} : box_s({f0_s1[31] ^ f0_s2[31], f0_s1[30:0]});

            FOP_FMIN: begin
                if (f0_double) begin
                    c1_fflags[FFLAG_NV] = d1_snan || d2_snan;
                    if (d1_nan && d2_nan)      c1_fpu_res = CANON_NAN_D;
                    else if (d1_nan)           c1_fpu_res = f0_fs2;
                    else if (d2_nan)           c1_fpu_res = f0_fs1;
                    else if (f0_fs1[62:0] == '0 && f0_fs2[62:0] == '0) c1_fpu_res = (f0_fs1[63] || f0_fs2[63]) ? 64'h8000_0000_0000_0000 : 64'd0;
                    else                       c1_fpu_res = lt_eff ? f0_fs1 : f0_fs2;
                end
                else begin
                    c1_fflags[FFLAG_NV] = s1_snan || s2_snan;
                    if (s1_nan && s2_nan)      c1_fpu_res = box_s(CANON_NAN_S);
                    else if (s1_nan)           c1_fpu_res = box_s(f0_s2);
                    else if (s2_nan)           c1_fpu_res = box_s(f0_s1);
                    else if (f0_s1[30:0] == '0 && f0_s2[30:0] == '0) c1_fpu_res = box_s((f0_s1[31] || f0_s2[31]) ? 32'h8000_0000 : 32'd0);
                    else                       c1_fpu_res = lt_eff ? box_s(f0_s1) : box_s(f0_s2);
                end
            end

            FOP_FMAX: begin
                if (f0_double) begin
                    c1_fflags[FFLAG_NV] = d1_snan || d2_snan;
                    if (d1_nan && d2_nan)      c1_fpu_res = CANON_NAN_D;
                    else if (d1_nan)           c1_fpu_res = f0_fs2;
                    else if (d2_nan)           c1_fpu_res = f0_fs1;
                    else if (f0_fs1[62:0] == '0 && f0_fs2[62:0] == '0) c1_fpu_res = (f0_fs1[63] && f0_fs2[63]) ? 64'h8000_0000_0000_0000 : 64'd0;
                    else                       c1_fpu_res = lt_eff ? f0_fs2 : f0_fs1;
                end
                else begin
                    c1_fflags[FFLAG_NV] = s1_snan || s2_snan;
                    if (s1_nan && s2_nan)      c1_fpu_res = box_s(CANON_NAN_S);
                    else if (s1_nan)           c1_fpu_res = box_s(f0_s2);
                    else if (s2_nan)           c1_fpu_res = box_s(f0_s1);
                    else if (f0_s1[30:0] == '0 && f0_s2[30:0] == '0) c1_fpu_res = box_s((f0_s1[31] && f0_s2[31]) ? 32'h8000_0000 : 32'd0);
                    else                       c1_fpu_res = lt_eff ? box_s(f0_s2) : box_s(f0_s1);
                end
            end

            FOP_FEQ: begin
                c1_to_gpr = 1'b1;
                if (f0_double) begin
                    c1_fflags[FFLAG_NV] = d1_snan || d2_snan;
                    c1_gpr_res = {31'd0, (!d1_nan && !d2_nan) && eq_eff};
                end
                else begin
                    c1_fflags[FFLAG_NV] = s1_snan || s2_snan;
                    c1_gpr_res = {31'd0, (!s1_nan && !s2_nan) && eq_eff};
                end
            end

            FOP_FLT: begin
                c1_to_gpr = 1'b1;
                if (f0_double) begin
                    c1_fflags[FFLAG_NV] = d1_nan || d2_nan;
                    c1_gpr_res = {31'd0, (!d1_nan && !d2_nan) && lt_eff};
                end
                else begin
                    c1_fflags[FFLAG_NV] = s1_nan || s2_nan;
                    c1_gpr_res = {31'd0, (!s1_nan && !s2_nan) && lt_eff};
                end
            end

            FOP_FLE: begin
                c1_to_gpr = 1'b1;
                if (f0_double) begin
                    c1_fflags[FFLAG_NV] = d1_nan || d2_nan;
                    c1_gpr_res = {31'd0, (!d1_nan && !d2_nan) && (lt_eff || eq_eff)};
                end
                else begin
                    c1_fflags[FFLAG_NV] = s1_nan || s2_nan;
                    c1_gpr_res = {31'd0, (!s1_nan && !s2_nan) && (lt_eff || eq_eff)};
                end
            end

            FOP_FCLASS: begin
                c1_to_gpr  = 1'b1;
                c1_gpr_res = {22'd0, f0_double ? cls_d : cls_s};
            end

            FOP_FMV_X_W: begin
                // Reads raw fs1[31:0] without NaN-boxing check per RISC-V spec.
                c1_to_gpr  = 1'b1;
                c1_gpr_res = f0_fs1[31:0];
            end

            FOP_FMV_W_X: begin
                c1_fpu_res = box_s(f0_rs1);
            end

            FOP_FCVT_W_F, FOP_FCVT_WU_F: begin
                c1_to_gpr = 1'b1;
            end

            FOP_FCVT_D_S: begin
                c1_fpu_res = f0_s1_d;
                c1_fflags  = f0_s1_df;
            end

            default: begin end
        endcase
    end

    // Single shared 54-bit right-shifter with sticky bit used by both fcvt.s.d and fcvt_to_int.
    // Single-precision div/sqrt consumes registered u_div_d outputs (div_d_raw_done/res/flags)
    // so no combinational pack path crosses out of u_div_d.
    wire        sd_from_div = div_d_raw_done && div_d_is_single_r;
    wire [63:0] sd_in       = sd_from_div ? div_d_raw_res : f0_fs1;
    wire [2:0]  sd_rm_in    = sd_from_div ? div_d_rm_r : f0_rm;
    wire        rsh_for_sd  = sd_from_div || (f0_valid && f0_op == FOP_FCVT_S_D);

    logic        c_sd_special;
    logic [63:0] c_sd_special_res;
    logic [4:0]  c_sd_special_flags;
    logic        c_sd_sign;
    logic signed [13:0] c_sd_e_s_biased;
    logic [52:0] c_sd_sig_d;
    logic        c_sd_sub_ovf;
    logic        c_sd_sub_pos;
    logic [5:0]  c_sd_sub_sh6;
    logic [53:0] c_sd_sub_vec;

    always_comb begin
        logic [10:0] e;
        logic [51:0] m;
        logic is_zero, is_inf, is_nan, is_snan;
        logic signed [13:0] sub_sh_s;

        c_sd_sign    = sd_in[63];
        e            = sd_in[62:52];
        m            = sd_in[51:0];
        is_zero      = (e == '0) && (m == '0);
        is_inf       = (&e) && (m == '0);
        is_nan       = (&e) && (m != '0);
        is_snan      = is_nan && !m[51];
        c_sd_sub_ovf = 1'b0;
        c_sd_sub_pos = 1'b0;
        c_sd_sub_sh6 = 6'd0;

        c_sd_special       = 1'b0;
        c_sd_special_res   = 64'd0;
        c_sd_special_flags = 5'd0;
        c_sd_sig_d         = {1'b1, m};
        c_sd_e_s_biased    = $signed(14'(e)) - 14'sd1023 + 14'sd127;

        sub_sh_s = 14'sd1 - c_sd_e_s_biased;
        if (is_snan) begin
            c_sd_special = 1'b1;
            c_sd_special_res = box_s(CANON_NAN_S);
            c_sd_special_flags[FFLAG_NV] = 1'b1;
        end
        else if (is_nan) begin
            c_sd_special = 1'b1;
            c_sd_special_res = box_s(CANON_NAN_S);
        end
        else if (is_inf) begin
            c_sd_special = 1'b1;
            c_sd_special_res = box_s({c_sd_sign, 8'hFF, 23'd0});
        end
        else if (is_zero) begin
            c_sd_special = 1'b1;
            c_sd_special_res = box_s({c_sd_sign, 31'd0});
        end
        else if (e == '0) begin
            c_sd_special = 1'b1;
            c_sd_special_flags[FFLAG_UF] = 1'b1;
            c_sd_special_flags[FFLAG_NX] = 1'b1;
            c_sd_special_res = ((!c_sd_sign && sd_rm_in == RM_RUP) || (c_sd_sign && sd_rm_in == RM_RDN))
                ? box_s({c_sd_sign, 31'd1})
                : box_s({c_sd_sign, 31'd0});
        end
        else if (sub_sh_s >= 14'sd54) begin
            c_sd_sub_ovf = 1'b1;
        end
        else if (sub_sh_s > 14'sd0) begin
            c_sd_sub_pos = 1'b1;
            c_sd_sub_sh6 = sub_sh_s[5:0];
        end
    end

    // Stage 1 combinational unpack for fcvt_to_int (shares rsh54 below)
    logic        c_ti_special;
    logic [31:0] c_ti_special_res;
    logic [4:0]  c_ti_special_flags;
    logic        c_ti_sign;
    logic        c_ti_unsigned;
    logic [52:0] c_ti_sig_u;
    logic [5:0]  c_ti_sh_m1;
    logic        c_ti_use_rsh;
    logic        c_ti_g_raw;
    logic        c_ti_st_raw;
    logic [32:0] c_ti_int_mag;
    logic        c_ti_g;
    logic        c_ti_st;

    always_comb begin
        logic is_z, is_inf, is_nan;
        logic signed [13:0] exp_u;
        logic [31:0] max_val, min_val;

        c_ti_unsigned = (f0_op == FOP_FCVT_WU_F);
        max_val       = c_ti_unsigned ? 32'hFFFF_FFFF : 32'h7FFF_FFFF;
        min_val       = c_ti_unsigned ? 32'h0000_0000 : 32'h8000_0000;
        c_ti_sign     = f0_double ? f0_fs1[63] : f0_s1[31];
        c_ti_sh_m1    = 6'd0;
        c_ti_use_rsh  = 1'b0;
        c_ti_g_raw    = 1'b0;
        c_ti_st_raw   = 1'b0;

        exp_u      = '0;
        c_ti_sig_u = '0;
        if (f0_double) begin
            is_z   = (f0_fs1[62:0] == '0);
            is_inf = (&f0_fs1[62:52]) && (f0_fs1[51:0] == '0);
            is_nan = (&f0_fs1[62:52]) && (f0_fs1[51:0] != '0);
            if (f0_fs1[62:52] != '0) begin
                exp_u      = $signed(14'(f0_fs1[62:52])) - 14'sd1023;
                c_ti_sig_u = {1'b1, f0_fs1[51:0]};
            end
            else if (f0_fs1[51:0] != '0) begin
                exp_u      = -14'sd1023;
                c_ti_sig_u = {1'b0, f0_fs1[51:0]};
            end
        end
        else begin
            is_z   = (f0_s1[30:0] == '0);
            is_inf = (&f0_s1[30:23]) && (f0_s1[22:0] == '0);
            is_nan = (&f0_s1[30:23]) && (f0_s1[22:0] != '0);
            if (f0_s1[30:23] != '0) begin
                exp_u      = $signed(14'(f0_s1[30:23])) - 14'sd127;
                c_ti_sig_u = {1'b1, f0_s1[22:0], 29'd0};
            end
            else if (f0_s1[22:0] != '0) begin
                exp_u      = -14'sd127;
                c_ti_sig_u = {1'b0, f0_s1[22:0], 29'd0};
            end
        end

        c_ti_special       = 1'b0;
        c_ti_special_res   = 32'd0;
        c_ti_special_flags = 5'd0;

        if (is_nan) begin
            c_ti_special = 1'b1;
            c_ti_special_res = max_val;
            c_ti_special_flags[FFLAG_NV] = 1'b1;
        end
        else if (is_inf) begin
            c_ti_special = 1'b1;
            c_ti_special_res = c_ti_sign ? min_val : max_val;
            c_ti_special_flags[FFLAG_NV] = 1'b1;
        end
        else if (is_z) begin
            c_ti_special = 1'b1;
            c_ti_special_res = 32'd0;
        end
        else if (exp_u >= 14'sd33) begin
            c_ti_special = 1'b1;
            c_ti_special_res = c_ti_sign ? min_val : max_val;
            c_ti_special_flags[FFLAG_NV] = 1'b1;
        end
        else if (exp_u < -14'sd1) begin
            c_ti_st_raw = 1'b1;
        end
        else if (exp_u == -14'sd1) begin
            c_ti_g_raw  = c_ti_sig_u[52];
            c_ti_st_raw = |c_ti_sig_u[51:0];
        end
        else begin
            c_ti_use_rsh = 1'b1;
            c_ti_sh_m1   = 6'(14'sd51 - exp_u);
        end
    end

    // Shared 54-bit right-shifter split across f1 (bits 1:0) and f2 (bits 5:2).
    logic [53:0] rsh_mid;
    logic        rsh_mid_st;
    logic [3:0]  rsh_hi_w;
    always_comb begin
        logic [5:0] sh6;
        rsh_mid    = rsh_for_sd ? {c_sd_sig_d, 1'b0} : {1'b0, c_ti_sig_u};
        sh6        = rsh_for_sd ? c_sd_sub_sh6 : c_ti_sh_m1;
        rsh_hi_w   = sh6[5:2];
        rsh_mid_st = 1'b0;
        if (sh6[0]) begin rsh_mid_st |= |rsh_mid[0:0];  rsh_mid = {1'b0,  rsh_mid[53:1]};  end
        if (sh6[1]) begin rsh_mid_st |= |rsh_mid[1:0];  rsh_mid = {2'b0,  rsh_mid[53:2]};  end

        c_sd_sub_vec = rsh_mid;
        c_ti_int_mag = 33'd0;
        c_ti_g       = c_ti_g_raw;
        c_ti_st      = c_ti_st_raw;
    end

    // Stage 1 combinational logic for fcvt_from_int (abs + CLZ + left shift)
    logic        c_fi_zero;
    logic        c_fi_sign;
    logic [4:0]  c_fi_lz;
    logic [31:0] c_fi_norm;

    always_comb begin
        logic [31:0] mag;
        c_fi_zero = (f0_rs1 == 32'd0);
        c_fi_sign = (f0_op != FOP_FCVT_F_WU) && f0_rs1[31];
        mag       = c_fi_sign ? (32'd0 - f0_rs1) : f0_rs1;
        c_fi_lz   = 5'd0;
        for (int i = 0; i < 32; i++) begin
            if (mag[i]) begin
                c_fi_lz = 5'(31 - i);
            end
        end
        c_fi_norm = mag;
        if (c_fi_lz[0]) c_fi_norm = {c_fi_norm[30:0], 1'b0};
        if (c_fi_lz[1]) c_fi_norm = {c_fi_norm[29:0], 2'b0};
        if (c_fi_lz[2]) c_fi_norm = {c_fi_norm[27:0], 4'b0};
        if (c_fi_lz[3]) c_fi_norm = {c_fi_norm[23:0], 8'b0};
        if (c_fi_lz[4]) c_fi_norm = {c_fi_norm[15:0], 16'b0};
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f1_valid           <= 1'b0;
            f1_op              <= FOP_NONE;
            f1_double          <= 1'b0;
            f1_rm              <= 3'd0;
            f1_rd              <= 5'd0;
            f1_to_gpr          <= 1'b0;
            f1_gpr_res         <= 32'd0;
            f1_fpu_res         <= 64'd0;
            f1_fflags          <= 5'd0;
            sd1_for_div        <= 1'b0;
            sd1_div_flags      <= 5'd0;
            sd1_div_rd         <= 5'd0;
            sd1_special        <= 1'b0;
            sd1_special_res    <= 64'd0;
            sd1_special_flags  <= 5'd0;
            sd1_sign           <= 1'b0;
            sd1_rm             <= 3'd0;
            sd1_e_s_biased     <= '0;
            sd1_sig_d          <= '0;
            sd1_sub_vec        <= '0;
            rsh1_hi            <= 4'd0;
            rsh1_st            <= 1'b0;
            sd1_sub_ovf        <= 1'b0;
            sd1_sub_pos        <= 1'b0;
            ti1_use_rsh        <= 1'b0;
            ti1_g_raw          <= 1'b0;
            ti1_st_raw         <= 1'b0;
            ti1_special        <= 1'b0;
            ti1_special_res    <= 32'd0;
            ti1_special_flags  <= 5'd0;
            ti1_sign           <= 1'b0;
            ti1_unsigned       <= 1'b0;
            ti1_rm             <= 3'd0;
            ti1_int_mag        <= '0;
            ti1_g              <= 1'b0;
            ti1_st             <= 1'b0;
            fi1_zero           <= 1'b0;
            fi1_sign           <= 1'b0;
            fi1_double         <= 1'b0;
            fi1_rm             <= 3'd0;
            fi1_lz             <= 5'd0;
            fi1_norm           <= 32'd0;
        end
        else if (flush) begin
            f1_valid    <= 1'b0;
            sd1_for_div <= 1'b0;
        end
        else begin
            f1_valid           <= f0_valid;
            f1_op              <= f0_op;
            f1_double          <= f0_double;
            f1_rm              <= f0_rm;
            f1_rd              <= f0_rd;
            f1_to_gpr          <= c1_to_gpr;
            f1_gpr_res         <= c1_gpr_res;
            f1_fpu_res         <= c1_fpu_res;
            f1_fflags          <= c1_fflags;
            sd1_for_div        <= sd_from_div;
            sd1_div_flags      <= div_d_raw_flags;
            sd1_div_rd         <= div_d_rd_r;
            sd1_special        <= c_sd_special;
            sd1_special_res    <= c_sd_special_res;
            sd1_special_flags  <= c_sd_special_flags;
            sd1_sign           <= c_sd_sign;
            sd1_rm             <= sd_rm_in;
            sd1_e_s_biased     <= c_sd_e_s_biased;
            sd1_sig_d          <= c_sd_sig_d;
            sd1_sub_vec        <= c_sd_sub_vec;
            rsh1_hi            <= rsh_hi_w;
            rsh1_st            <= rsh_mid_st;
            sd1_sub_ovf        <= c_sd_sub_ovf;
            sd1_sub_pos        <= c_sd_sub_pos;
            ti1_use_rsh        <= c_ti_use_rsh;
            ti1_g_raw          <= c_ti_g_raw;
            ti1_st_raw         <= c_ti_st_raw;
            ti1_special        <= c_ti_special;
            ti1_special_res    <= c_ti_special_res;
            ti1_special_flags  <= c_ti_special_flags;
            ti1_sign           <= c_ti_sign;
            ti1_unsigned       <= c_ti_unsigned;
            ti1_rm             <= f0_rm;
            ti1_int_mag        <= c_ti_int_mag;
            ti1_g              <= c_ti_g;
            ti1_st             <= c_ti_st;
            fi1_zero           <= c_fi_zero;
            fi1_sign           <= c_fi_sign;
            fi1_double         <= f0_double;
            fi1_rm             <= f0_rm;
            fi1_lz             <= c_fi_lz;
            fi1_norm           <= c_fi_norm;
        end
    end

    // ---- Fast-op Pipeline Stage 2 (finish right-shift bits 5:2 and register before rounding) ----
    logic [53:0] rsh2_out;
    logic        rsh2_st;
    always_comb begin
        rsh2_out = sd1_sub_vec;
        rsh2_st  = rsh1_st;
        if (rsh1_hi[0]) begin rsh2_st |= |rsh2_out[3:0];  rsh2_out = {4'b0,  rsh2_out[53:4]};  end
        if (rsh1_hi[1]) begin rsh2_st |= |rsh2_out[7:0];  rsh2_out = {8'b0,  rsh2_out[53:8]};  end
        if (rsh1_hi[2]) begin rsh2_st |= |rsh2_out[15:0]; rsh2_out = {16'b0, rsh2_out[53:16]}; end
        if (rsh1_hi[3]) begin rsh2_st |= |rsh2_out[31:0]; rsh2_out = {32'b0, rsh2_out[53:32]}; end
    end

    logic        f2_valid;
    fpu_op_t     f2_op;
    logic        f2_to_gpr;
    logic [4:0]  f2_rd;
    logic [31:0] f2_gpr_res;
    logic [63:0] f2_fpu_res;
    logic [4:0]  f2_fflags;
    logic        sd2_for_div;
    logic [4:0]  sd2_div_flags;
    logic [4:0]  sd2_div_rd;
    logic        sd2_special;
    logic [63:0] sd2_special_res;
    logic [4:0]  sd2_special_flags;
    logic        sd2_sign;
    logic [2:0]  sd2_rm;
    // Pre-computed normal-path fcvt.s.d rounding removes the 12-CARRY4 chain from Stage 3.
    logic        sd2_ovf;
    logic        sd2_e_ge1;
    logic        sd2_nx_n;
    logic        sd2_tiny_after_round;
    logic [63:0] sd2_norm_res;
    logic [53:0] sd2_sub_vec_q;
    logic        ti2_special;
    logic [31:0] ti2_special_res;
    logic [4:0]  ti2_special_flags;
    logic        ti2_sign;
    logic        ti2_unsigned;
    logic [2:0]  ti2_rm;
    logic [32:0] ti2_int_mag_q;
    logic        ti2_g_q;
    logic        ti2_st_q;
    logic        fi2_zero;
    logic        fi2_sign;
    logic        fi2_double;
    logic [2:0]  fi2_rm;
    logic [4:0]  fi2_lz;
    logic [31:0] fi2_norm;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f2_valid          <= 1'b0;
            f2_op             <= FOP_NONE;
            f2_to_gpr         <= 1'b0;
            f2_rd             <= 5'd0;
            f2_gpr_res        <= 32'd0;
            f2_fpu_res        <= 64'd0;
            f2_fflags         <= 5'd0;
            sd2_for_div       <= 1'b0;
            sd2_div_flags     <= 5'd0;
            sd2_div_rd        <= 5'd0;
            sd2_special       <= 1'b0;
            sd2_special_res   <= 64'd0;
            sd2_special_flags <= 5'd0;
            sd2_sign          <= 1'b0;
            sd2_rm            <= 3'd0;
            sd2_ovf              <= 1'b0;
            sd2_e_ge1            <= 1'b0;
            sd2_nx_n             <= 1'b0;
            sd2_tiny_after_round <= 1'b0;
            sd2_norm_res         <= 64'd0;
            sd2_sub_vec_q     <= '0;
            ti2_special       <= 1'b0;
            ti2_special_res   <= 32'd0;
            ti2_special_flags <= 5'd0;
            ti2_sign          <= 1'b0;
            ti2_unsigned      <= 1'b0;
            ti2_rm            <= 3'd0;
            ti2_int_mag_q     <= '0;
            ti2_g_q           <= 1'b0;
            ti2_st_q          <= 1'b0;
            fi2_zero          <= 1'b0;
            fi2_sign          <= 1'b0;
            fi2_double        <= 1'b0;
            fi2_rm            <= 3'd0;
            fi2_lz            <= 5'd0;
            fi2_norm          <= 32'd0;
        end
        else if (flush) begin
            f2_valid    <= 1'b0;
            sd2_for_div <= 1'b0;
        end
        else begin
            f2_valid          <= f1_valid;
            f2_op             <= f1_op;
            f2_to_gpr         <= f1_to_gpr;
            f2_rd             <= f1_rd;
            f2_gpr_res        <= f1_gpr_res;
            f2_fpu_res        <= f1_fpu_res;
            f2_fflags         <= f1_fflags;
            sd2_for_div       <= sd1_for_div;
            sd2_div_flags     <= sd1_div_flags;
            sd2_div_rd        <= sd1_div_rd;
            sd2_special       <= sd1_special;
            sd2_special_res   <= sd1_special_res;
            sd2_special_flags <= sd1_special_flags;
            sd2_sign          <= sd1_sign;
            sd2_rm            <= sd1_rm;
            begin
                logic [23:0] c2_sig_n;
                logic        c2_g_n;
                logic        c2_st_n;
                logic        c2_inc_n;
                logic [24:0] c2_sig_rn;
                logic signed [13:0] c2_e_unb_rnd;
                c2_sig_n     = sd1_sig_d[52:29];
                c2_g_n       = sd1_sig_d[28];
                c2_st_n      = |sd1_sig_d[27:0];
                c2_inc_n     = round_up(sd1_sign, c2_sig_n[0], c2_g_n, c2_st_n, sd1_rm);
                c2_sig_rn    = {1'b0, c2_sig_n} + {24'd0, c2_inc_n};
                c2_e_unb_rnd = c2_sig_rn[24] ? (sd1_e_s_biased + 14'sd1) : sd1_e_s_biased;
                sd2_ovf              <= (c2_e_unb_rnd >= 14'sd255);
                sd2_e_ge1            <= (sd1_e_s_biased >= 14'sd1);
                sd2_nx_n             <= c2_g_n | c2_st_n;
                sd2_tiny_after_round <= (c2_e_unb_rnd < 14'sd1);
                sd2_norm_res         <= c2_sig_rn[24]
                    ? box_s({sd1_sign, c2_e_unb_rnd[7:0], c2_sig_rn[23:1]})
                    : box_s({sd1_sign, sd1_e_s_biased[7:0], c2_sig_rn[22:0]});
            end
            sd2_sub_vec_q     <= sd1_sub_ovf ? 54'd1 : (sd1_sub_pos ? {rsh2_out[53:1], rsh2_out[0] | rsh2_st} : 54'd0);
            ti2_special       <= ti1_special;
            ti2_special_res   <= ti1_special_res;
            ti2_special_flags <= ti1_special_flags;
            ti2_sign          <= ti1_sign;
            ti2_unsigned      <= ti1_unsigned;
            ti2_rm            <= ti1_rm;
            ti2_int_mag_q     <= ti1_use_rsh ? rsh2_out[33:1] : 33'd0;
            ti2_g_q           <= ti1_use_rsh ? rsh2_out[0]    : ti1_g_raw;
            ti2_st_q          <= ti1_use_rsh ? rsh2_st        : ti1_st_raw;
            fi2_zero          <= fi1_zero;
            fi2_sign          <= fi1_sign;
            fi2_double        <= fi1_double;
            fi2_rm            <= fi1_rm;
            fi2_lz            <= fi1_lz;
            fi2_norm          <= fi1_norm;
        end
    end

    // ---- Fast-op Pipeline Stage 3 (round and pack strictly from registered Stage 2 outputs) ----
    logic [63:0] sd2_res;
    logic [4:0]  sd2_flags;
    always_comb begin
        logic [23:0] sig_sub;
        logic g_sub, st_sub, inc_sub;
        logic [24:0] sig_rsub;

        sd2_flags = 5'd0;
        sig_sub   = sd2_sub_vec_q[53:30];
        g_sub     = sd2_sub_vec_q[29];
        st_sub    = |sd2_sub_vec_q[28:0];
        inc_sub   = round_up(sd2_sign, sig_sub[0], g_sub, st_sub, sd2_rm);
        sig_rsub  = {1'b0, sig_sub} + {24'd0, inc_sub};

        if (sd2_special) begin
            sd2_res   = sd2_special_res;
            sd2_flags = sd2_special_flags;
        end
        else if (sd2_ovf) begin
            sd2_flags[FFLAG_OF] = 1'b1;
            sd2_flags[FFLAG_NX] = 1'b1;
            sd2_res = overflow_to_inf(sd2_sign, sd2_rm)
                ? box_s({sd2_sign, 8'hFF, 23'd0})
                : box_s({sd2_sign, 8'hFE, 23'h7FFFFF});
        end
        else if (sd2_e_ge1) begin
            sd2_flags[FFLAG_NX] = sd2_nx_n;
            sd2_res = sd2_norm_res;
        end
        else begin
            sd2_flags[FFLAG_NX] = g_sub | st_sub;
            sd2_flags[FFLAG_UF] = sd2_tiny_after_round & (g_sub | st_sub);
            sd2_res = sig_rsub[23]
                ? box_s({sd2_sign, 8'd1, sig_rsub[22:0]})
                : box_s({sd2_sign, 8'd0, sig_rsub[22:0]});
        end
    end

    logic [31:0] ti2_res;
    logic [4:0]  ti2_flags;
    always_comb begin
        logic        inc;
        logic [32:0] int_rnd;
        ti2_flags = 5'd0;
        inc       = round_up(ti2_sign, ti2_int_mag_q[0], ti2_g_q, ti2_st_q, ti2_rm);
        int_rnd   = ti2_int_mag_q + {32'd0, inc};

        if (ti2_special) begin
            ti2_res   = ti2_special_res;
            ti2_flags = ti2_special_flags;
        end
        else if (ti2_unsigned) begin
            if (ti2_sign && int_rnd != '0) begin
                ti2_res = 32'd0;
                ti2_flags[FFLAG_NV] = 1'b1;
            end
            else if (!ti2_sign && int_rnd[32]) begin
                ti2_res = 32'hFFFF_FFFF;
                ti2_flags[FFLAG_NV] = 1'b1;
            end
            else begin
                ti2_res = int_rnd[31:0];
                ti2_flags[FFLAG_NX] = ti2_g_q | ti2_st_q;
            end
        end
        else if (ti2_sign) begin
            if (int_rnd > 33'h0_8000_0000) begin
                ti2_res = 32'h8000_0000;
                ti2_flags[FFLAG_NV] = 1'b1;
            end
            else begin
                ti2_res = 32'd0 - int_rnd[31:0];
                ti2_flags[FFLAG_NX] = ti2_g_q | ti2_st_q;
            end
        end
        else begin
            if (int_rnd > 33'h0_7FFF_FFFF) begin
                ti2_res = 32'h7FFF_FFFF;
                ti2_flags[FFLAG_NV] = 1'b1;
            end
            else begin
                ti2_res = int_rnd[31:0];
                ti2_flags[FFLAG_NX] = ti2_g_q | ti2_st_q;
            end
        end
    end

    logic [63:0] fi2_res;
    logic [4:0]  fi2_flags;
    always_comb begin
        logic [23:0] sig_s;
        logic g_s, st_s, inc_s;
        logic [24:0] rnd_s;
        logic [7:0]  exp_s;
        logic [10:0] exp_d;
        fi2_flags = 5'd0;
        sig_s     = '0;
        g_s       = 1'b0;
        st_s      = 1'b0;
        inc_s     = 1'b0;
        rnd_s     = '0;
        exp_s     = '0;
        exp_d     = '0;
        if (fi2_zero) begin
            fi2_res = fi2_double ? 64'd0 : box_s(32'd0);
        end
        else if (fi2_double) begin
            exp_d   = 11'(1023 + 31) - 11'({6'd0, fi2_lz});
            fi2_res = {fi2_sign, exp_d, fi2_norm[30:0], 21'd0};
        end
        else begin
            exp_s = 8'(127 + 31) - 8'({3'd0, fi2_lz});
            sig_s = fi2_norm[31:8];
            g_s   = fi2_norm[7];
            st_s  = |fi2_norm[6:0];
            inc_s = round_up(fi2_sign, sig_s[0], g_s, st_s, fi2_rm);
            rnd_s = {1'b0, sig_s} + {24'd0, inc_s};
            fi2_flags[FFLAG_NX] = g_s | st_s;
            fi2_res = rnd_s[24]
                ? box_s({fi2_sign, exp_s + 8'd1, rnd_s[23:1]})
                : box_s({fi2_sign, exp_s, rnd_s[22:0]});
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fast_valid    <= 1'b0;
            fast_to_gpr   <= 1'b0;
            fast_gpr_res  <= 32'd0;
            fast_fpu_res  <= 64'd0;
            fast_fflags   <= 5'd0;
            fast_rd       <= 5'd0;
            div_s_done_r  <= 1'b0;
            div_s_res_r   <= 64'd0;
            div_s_flags_r <= 5'd0;
            div_s_rd_r    <= 5'd0;
        end
        else if (flush) begin
            fast_valid   <= 1'b0;
            div_s_done_r <= 1'b0;
        end
        else begin
            fast_valid   <= f2_valid;
            fast_to_gpr  <= f2_to_gpr;
            fast_rd      <= f2_rd;
            fast_gpr_res <= f2_gpr_res;
            fast_fpu_res <= f2_fpu_res;
            fast_fflags  <= f2_fflags;

            case (f2_op)
                FOP_FCVT_S_D: begin
                    fast_fpu_res <= sd2_res;
                    fast_fflags  <= sd2_flags;
                end
                FOP_FCVT_W_F, FOP_FCVT_WU_F: begin
                    fast_gpr_res <= ti2_res;
                    fast_fflags  <= ti2_flags;
                end
                FOP_FCVT_F_W, FOP_FCVT_F_WU: begin
                    fast_fpu_res <= fi2_res;
                    fast_fflags  <= fi2_flags;
                end
                default: begin end
            endcase

            div_s_done_r <= sd2_for_div;
            if (sd2_for_div) begin
                div_s_res_r   <= sd2_res;
                div_s_flags_r <= sd2_div_flags | sd2_flags;
                div_s_rd_r    <= sd2_div_rd;
            end
        end
    end

    assign fast_busy    = f0_valid || f1_valid || f2_valid || fast_valid;
    assign div_d_busy   = in_div_valid_r || div_d_raw_busy || sd1_for_div || sd2_for_div || (div_d_is_single_r && div_d_raw_done);
    assign div_d_done   = div_d_is_single_r ? div_s_done_r  : div_d_raw_done;
    assign div_d_res    = div_d_is_single_r ? div_s_res_r   : div_d_raw_res;
    assign div_d_fflags = div_d_is_single_r ? div_s_flags_r : div_d_raw_flags;
    assign div_d_rd     = div_d_is_single_r ? div_s_rd_r    : div_d_raw_rd;
endmodule
