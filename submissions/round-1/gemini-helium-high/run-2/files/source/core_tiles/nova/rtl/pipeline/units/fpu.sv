`ifndef NOVA_FPU
`define NOVA_FPU

`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "fpu_arith.sv"
`include "fpu_cvt_sd.sv"

// RV32F + RV32D floating-point unit with 32x64-bit NaN-boxed register file in
// distributed LUTRAM (3 read ports; store_rs2 shares rs2). Wraps a fast
// pipelined F32 unit and a compact iterative-shift F64 unit plus fpu_cvt_sd.
module fpu #(
    parameter bit F_EXTENSION = core_uarch_pkg::F_EXTENSION,
    parameter bit D_EXTENSION = core_uarch_pkg::D_EXTENSION
) (
    input  logic        clk,
    input  logic        n_rst,

    // EX-stage request
    input  logic        start,
    input  logic        kill,
    input  logic        is_double,     // 1: D op, 0: F op
    input  logic        is_cvt_sd,     // 1: FCVT.S.D (is_double=0) or FCVT.D.S (is_double=1)
    input  logic        is_mv_x_w,     // 1: FMV.X.W (raw bits [31:0] -> int_out)
    input  logic        is_mv_w_x,     // 1: FMV.W.X (int_in -> NaN-boxed fp_out)
    input  logic [4:0]  op,            // fpu_arith FOP_* code
    input  logic [2:0]  rm,            // resolved rounding mode (0..4)
    input  logic [4:0]  rs1_addr,
    input  logic [4:0]  rs2_addr,
    input  logic [4:0]  rs3_addr,
    input  logic [31:0] int_in,

    // Optional bypasses from MEM and WB (in-flight FP producers)
    input  logic        mem_fwd_valid,
    input  logic [4:0]  mem_fwd_rd,
    input  logic [63:0] mem_fwd_data,
    input  logic        wb_fwd_valid,
    input  logic [4:0]  wb_fwd_rd,
    input  logic [63:0] wb_fwd_data,

    // Raw store data read port (shares rs2_addr in hardware)
    input  logic [4:0]  store_rs2_addr,
    output logic [63:0] store_rs2_raw,

    // EX-stage response
    output logic        busy,
    output logic        done,
    output logic [63:0] fp_out,        // NaN-boxed when single-precision
    output logic [31:0] int_out,
    output logic [4:0]  fflags_out,
    // Combinational 1-cycle fast path (FSGNJ/FMIN/FMAX/FEQ/FLT/FLE/FCLASS/FMV)
    output logic        tiny_ok,
    output logic [63:0] tiny_fp_out,
    output logic [31:0] tiny_int_out,
    output logic [4:0]  tiny_fflags_out,

    // Committed FP register writeback
    input  logic        rf_we,
    input  logic [4:0]  rf_waddr,
    input  logic [63:0] rf_wdata       // Already NaN-boxed if single
);
    /* verilator no_inline_module */
    localparam logic [31:0] QNAN_S = 32'h7FC0_0000;

    // 32 x 64-bit FP register file in LUTRAM (3 async read ports).
    // store_rs2_addr always equals rs2_addr in the datapath.
    logic [2:0][63:0] rf_rdata;
    lut_ram #(
        .WIDTH(64),
        .ADDRESS_WIDTH(5),
        .READ_PORTS(3),
        .INITIAL_COUNT(32),
        .INITIAL_WORDS('0)
    ) freg_ram (
        .clk(clk),
        .write_enable(rf_we),
        .write_address(rf_waddr),
        .write_data(rf_wdata),
        .read_address({rs3_addr, rs2_addr, rs1_addr}),
        .read_data(rf_rdata)
    );

    function automatic logic [63:0] fwd_val(input logic [4:0] idx, input logic [63:0] base);
        if (mem_fwd_valid && mem_fwd_rd == idx) begin
            return mem_fwd_data;
        end
        else if (wb_fwd_valid && wb_fwd_rd == idx) begin
            return wb_fwd_data;
        end
        else begin
            return base;
        end
    endfunction

    // NaN-box check for single-precision operands (when D is enabled).
    function automatic logic [31:0] unbox_s(input logic [63:0] v);
        if (!D_EXTENSION || v[63:32] == 32'hFFFF_FFFF) begin
            return v[31:0];
        end
        else begin
            return QNAN_S;
        end
    endfunction

    logic [63:0] raw_a;
    logic [63:0] raw_b;
    logic [63:0] raw_c;
    logic [31:0] s_a;
    logic [31:0] s_b;
    logic [31:0] s_c;
    assign raw_a = fwd_val(rs1_addr, rf_rdata[0]);
    assign raw_b = fwd_val(rs2_addr, rf_rdata[1]);
    assign raw_c = fwd_val(rs3_addr, rf_rdata[2]);
    assign s_a   = unbox_s(raw_a);
    assign s_b   = unbox_s(raw_b);
    assign s_c   = unbox_s(raw_c);

    // Raw read for FSW/FSD (shares rs2 port; never unboxes NaN-boxed values).
    assign store_rs2_raw = raw_b;

    // Single-precision unit (fast 3-cycle FMA)
    logic        s_busy;
    logic        s_done;
    logic [31:0] s_fp_out;
    logic [31:0] s_int_out;
    logic [4:0]  s_fflags;
    logic        s_tiny_ok;
    logic [31:0] s_tiny_fp;
    logic [31:0] s_tiny_int;
    logic [4:0]  s_tiny_flags;
    logic        s_start;

    // Double-precision unit (compact iterative shift/normalize)
    logic        d_busy;
    logic        d_done;
    logic [63:0] d_fp_out;
    logic [31:0] d_int_out;
    logic [4:0]  d_fflags;
    logic        d_tiny_ok;
    logic [63:0] d_tiny_fp;
    logic [31:0] d_tiny_int;
    logic [4:0]  d_tiny_flags;
    logic        d_start;

    // S <-> D converter
    logic [63:0] cvt_out_d;
    logic [31:0] cvt_out_s;
    logic [4:0]  cvt_fflags;

    // Registered input stage for u_f32/u_f64 to keep EX forwarding and
    // LUTRAM reads off the FPU operand/unpack/multiply critical paths.
    logic        arith_pend_r;
    logic        arith_is_d_r;
    logic [4:0]  arith_op_r;
    logic [2:0]  arith_rm_r;
    logic [63:0] arith_a_r;
    logic [63:0] arith_b_r;
    logic [63:0] arith_c_r;
    logic [31:0] arith_sa_r;
    logic [31:0] arith_sb_r;
    logic [31:0] arith_sc_r;
    logic [31:0] arith_int_r;

    // Single-cycle registered fast-path for FMV.X.W, FMV.W.X, FSGNJ.{S,D}, and
    // F32 FEQ/FLT/FLE (bypasses arith_pend_r without adding unpack/mul delay).
    wire is_sgnj_op = !is_cvt_sd && !is_mv_x_w && !is_mv_w_x &&
        (op == 5'd9 || op == 5'd10 || op == 5'd11);
    wire is_fcmp_s_op = !is_cvt_sd && !is_mv_x_w && !is_mv_w_x && !is_double &&
        (op == 5'd14 || op == 5'd15 || op == 5'd16);
    logic fast_direct;
    assign fast_direct = is_cvt_sd || is_mv_x_w || is_mv_w_x || is_sgnj_op || is_fcmp_s_op;
    assign s_start     = arith_pend_r && !arith_is_d_r;
    assign d_start     = arith_pend_r &&  arith_is_d_r && D_EXTENSION;

    logic sgnj_sign_s;
    logic sgnj_sign_d;
    always_comb begin
        case (op)
            5'd9: begin
                sgnj_sign_s = s_b[31];
                sgnj_sign_d = raw_b[63];
            end
            5'd10: begin
                sgnj_sign_s = ~s_b[31];
                sgnj_sign_d = ~raw_b[63];
            end
            default: begin
                sgnj_sign_s = s_a[31] ^ s_b[31];
                sgnj_sign_d = raw_a[63] ^ raw_b[63];
            end
        endcase
    end

    logic fcmp_s_res;
    logic fcmp_s_nv;
    always_comb begin
        logic a_nan;
        logic b_nan;
        logic a_snan;
        logic b_snan;
        logic a_zero;
        logic b_zero;
        logic eq_ab;
        logic lt_ab;
        a_nan  = (s_a[30:23] == 8'hFF) && (s_a[22:0] != 23'd0);
        b_nan  = (s_b[30:23] == 8'hFF) && (s_b[22:0] != 23'd0);
        a_snan = a_nan && !s_a[22];
        b_snan = b_nan && !s_b[22];
        a_zero = (s_a[30:0] == 31'd0);
        b_zero = (s_b[30:0] == 31'd0);
        eq_ab  = (a_zero && b_zero) || (s_a == s_b);
        if (a_zero && b_zero) begin
            lt_ab = 1'b0;
        end
        else if (s_a[31] != s_b[31]) begin
            lt_ab = s_a[31];
        end
        else if (s_a[31]) begin
            lt_ab = (s_b[30:0] < s_a[30:0]);
        end
        else begin
            lt_ab = (s_a[30:0] < s_b[30:0]);
        end
        case (op)
            5'd14: begin // FEQ.S
                fcmp_s_res = !(a_nan || b_nan) && eq_ab;
                fcmp_s_nv  = a_snan || b_snan;
            end
            5'd15: begin // FLT.S
                fcmp_s_res = !(a_nan || b_nan) && lt_ab;
                fcmp_s_nv  = a_nan || b_nan;
            end
            default: begin // FLE.S
                fcmp_s_res = !(a_nan || b_nan) && (lt_ab || eq_ab);
                fcmp_s_nv  = a_nan || b_nan;
            end
        endcase
    end

    // Registered 3-stage pipeline for fpu_cvt_sd (breaks 27-level cvt cone).
    logic [1:0]  cvt_pend_r;
    logic        cvt_to_s_r;
    logic [2:0]  cvt_rm_r;
    logic [63:0] cvt_in_d_r;
    logic [31:0] cvt_in_s_r;

    generate
        if (F_EXTENSION) begin : gen_f32
            fpu_arith #(.EW(8), .MW(23), .COMPACT(1'b0)) u_f32 (
                .clk(clk), .n_rst(n_rst),
                .start(s_start), .kill(kill),
                .op(arith_op_r), .rm(arith_rm_r),
                .in_a(arith_sa_r), .in_b(arith_sb_r), .in_c(arith_sc_r), .in_int(arith_int_r),
                .busy(s_busy), .done(s_done),
                .fp_out(s_fp_out), .int_out(s_int_out), .fflags(s_fflags),
                .tiny_ok(s_tiny_ok), .tiny_fp(s_tiny_fp), .tiny_int(s_tiny_int), .tiny_flags(s_tiny_flags)
            );
        end
        else begin : gen_no_f32
            assign s_busy       = 1'b0;
            assign s_done       = 1'b0;
            assign s_fp_out     = 32'd0;
            assign s_int_out    = 32'd0;
            assign s_fflags     = 5'd0;
            assign s_tiny_ok    = 1'b0;
            assign s_tiny_fp    = 32'd0;
            assign s_tiny_int   = 32'd0;
            assign s_tiny_flags = 5'd0;
        end

        if (D_EXTENSION) begin : gen_f64
            fpu_arith #(.EW(11), .MW(52), .COMPACT(1'b1)) u_f64 (
                .clk(clk), .n_rst(n_rst),
                .start(d_start), .kill(kill),
                .op(arith_op_r), .rm(arith_rm_r),
                .in_a(arith_a_r), .in_b(arith_b_r), .in_c(arith_c_r), .in_int(arith_int_r),
                .busy(d_busy), .done(d_done),
                .fp_out(d_fp_out), .int_out(d_int_out), .fflags(d_fflags),
                .tiny_ok(d_tiny_ok), .tiny_fp(d_tiny_fp), .tiny_int(d_tiny_int), .tiny_flags(d_tiny_flags)
            );
            fpu_cvt_sd u_cvt (
                .clk(clk), .n_rst(n_rst),
                .to_single(cvt_to_s_r), .rm(cvt_rm_r),
                .in_d(cvt_in_d_r), .in_s(cvt_in_s_r),
                .out_d(cvt_out_d), .out_s(cvt_out_s), .fflags(cvt_fflags)
            );
        end
        else begin : gen_no_f64
            assign d_busy       = 1'b0;
            assign d_done       = 1'b0;
            assign d_fp_out     = 64'd0;
            assign d_int_out    = 32'd0;
            assign d_fflags     = 5'd0;
            assign d_tiny_ok    = 1'b0;
            assign d_tiny_fp    = 64'd0;
            assign d_tiny_int   = 32'd0;
            assign d_tiny_flags = 5'd0;
            assign cvt_out_d  = 64'd0;
            assign cvt_out_s  = 32'd0;
            assign cvt_fflags = 5'd0;
        end
    endgenerate

    // Track whether the active multi-cycle op is single or double
    logic active_d;
    logic fast_done_r;
    logic [63:0] fast_fp_r;
    logic [31:0] fast_int_r;
    logic [4:0]  fast_fflags_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            active_d      <= 1'b0;
            fast_done_r   <= 1'b0;
            fast_fp_r     <= 64'd0;
            fast_int_r    <= 32'd0;
            fast_fflags_r <= 5'd0;
            arith_pend_r  <= 1'b0;
            arith_is_d_r  <= 1'b0;
            arith_op_r    <= 5'd0;
            arith_rm_r    <= 3'd0;
            arith_a_r     <= 64'd0;
            arith_b_r     <= 64'd0;
            arith_c_r     <= 64'd0;
            arith_sa_r    <= 32'd0;
            arith_sb_r    <= 32'd0;
            arith_sc_r    <= 32'd0;
            arith_int_r   <= 32'd0;
            cvt_pend_r    <= 2'b00;
            cvt_to_s_r    <= 1'b0;
            cvt_rm_r      <= 3'd0;
            cvt_in_d_r    <= 64'd0;
            cvt_in_s_r    <= 32'd0;
        end
        else if (kill) begin
            active_d     <= 1'b0;
            fast_done_r  <= 1'b0;
            arith_pend_r <= 1'b0;
            cvt_pend_r   <= 2'b00;
        end
        else begin
            fast_done_r  <= 1'b0;
            arith_pend_r <= 1'b0;
            if (cvt_pend_r == 2'b01) begin
                cvt_pend_r <= 2'b10;
            end
            else if (cvt_pend_r == 2'b10) begin
                cvt_pend_r <= 2'b11;
            end
            else if (cvt_pend_r == 2'b11) begin
                cvt_pend_r    <= 2'b00;
                fast_done_r   <= 1'b1;
                fast_fp_r     <= cvt_to_s_r ? {32'hFFFF_FFFF, cvt_out_s} : cvt_out_d;
                fast_int_r    <= 32'd0;
                fast_fflags_r <= cvt_fflags;
            end
            else if (start && !busy) begin
                active_d <= is_double;
                if (fast_direct) begin
                    if (is_mv_x_w) begin
                        fast_done_r   <= 1'b1;
                        fast_int_r    <= raw_a[31:0];
                        fast_fp_r     <= 64'd0;
                        fast_fflags_r <= 5'd0;
                    end
                    else if (is_mv_w_x) begin
                        fast_done_r   <= 1'b1;
                        fast_fp_r     <= {32'hFFFF_FFFF, int_in};
                        fast_int_r    <= 32'd0;
                        fast_fflags_r <= 5'd0;
                    end
                    else if (is_sgnj_op) begin
                        fast_done_r   <= 1'b1;
                        fast_fp_r     <= is_double ? {sgnj_sign_d, raw_a[62:0]}
                                                   : {32'hFFFF_FFFF, sgnj_sign_s, s_a[30:0]};
                        fast_int_r    <= 32'd0;
                        fast_fflags_r <= 5'd0;
                    end
                    else if (is_fcmp_s_op) begin
                        fast_done_r   <= 1'b1;
                        fast_fp_r     <= 64'd0;
                        fast_int_r    <= {31'd0, fcmp_s_res};
                        fast_fflags_r <= {fcmp_s_nv, 4'b0000};
                    end
                    else begin
                        cvt_pend_r <= 2'b01;
                        cvt_to_s_r <= !is_double;
                        cvt_rm_r   <= rm;
                        cvt_in_d_r <= raw_a;
                        cvt_in_s_r <= s_a;
                    end
                end
                else begin
                    arith_pend_r <= 1'b1;
                    arith_is_d_r <= is_double;
                    arith_op_r   <= op;
                    arith_rm_r   <= rm;
                    arith_a_r    <= raw_a;
                    arith_b_r    <= raw_b;
                    arith_c_r    <= raw_c;
                    arith_sa_r   <= s_a;
                    arith_sb_r   <= s_b;
                    arith_sc_r   <= s_c;
                    arith_int_r  <= int_in;
                end
            end
        end
    end

    // All FP ops complete via registered outputs to keep FPU off the EX->MEM critical path.
    always_comb begin
        tiny_ok         = 1'b0;
        tiny_fp_out     = 64'd0;
        tiny_int_out    = 32'd0;
        tiny_fflags_out = 5'd0;
    end

    assign busy = s_busy || d_busy || arith_pend_r || (cvt_pend_r != 2'b00);
    always_comb begin
        if (fast_done_r) begin
            done       = 1'b1;
            fp_out     = fast_fp_r;
            int_out    = fast_int_r;
            fflags_out = fast_fflags_r;
        end
        else if (active_d) begin
            done       = d_done;
            fp_out     = d_fp_out;
            int_out    = d_int_out;
            fflags_out = d_fflags;
        end
        else begin
            done       = s_done;
            fp_out     = {32'hFFFF_FFFF, s_fp_out};
            int_out    = s_int_out;
            fflags_out = s_fflags;
        end
    end
endmodule
`endif
