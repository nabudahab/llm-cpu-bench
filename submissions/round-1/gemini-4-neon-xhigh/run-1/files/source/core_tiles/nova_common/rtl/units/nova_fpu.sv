`include "nova_pkg.vh"

// Unified RV32FD + Zfa Floating-Point Unit combining:
//   - fast 1- or 2-cycle unit (PIPELINED controlled by FAST_PIPE)
//   - 4-cycle pipelined CVT/ROUND unit
//   - 10-cycle fully pipelined DSP48E1 FMA/FADD/FSUB/FMUL unit
//   - iterative radix-2 FDIV/FSQRT unit
// Exposes separate ready/valid completion ports so superscalar and OoO cores
// can issue independent fast/cvt/fma/div ops with zero artificial stalls.
module nova_fpu #(
    parameter int TAG_W     = 8,
    parameter bit FAST_PIPE = 1'b0
) (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              flush,

    // Fast port (combinational when FAST_PIPE=0, 1-cycle registered when FAST_PIPE=1)
    input  logic              fast_en,
    input  nova_pkg::fpu_op_t fast_op,
    input  logic              fast_double,
    input  logic [63:0]       fast_fs1,
    input  logic [63:0]       fast_fs2,
    input  logic [31:0]       fast_rs1,
    input  logic [31:0]       fast_rs2,
    input  logic [4:0]        fast_fli_idx,
    output logic [63:0]       fast_fp_res,
    output logic [31:0]       fast_int_res,
    output logic [4:0]        fast_fflags,

    // 2-cycle pipelined CVT/ROUND port
    input  logic              cvt_valid,
    input  nova_pkg::fpu_op_t cvt_op,
    input  logic              cvt_double,
    input  logic [2:0]        cvt_rm,
    input  logic [63:0]       cvt_fs1,
    input  logic [31:0]       cvt_rs1,
    input  logic [TAG_W-1:0]  cvt_tag,
    output logic              cvt_out_valid,
    output logic [63:0]       cvt_out_fp,
    output logic [31:0]       cvt_out_int,
    output logic [4:0]        cvt_out_fflags,
    output logic [TAG_W-1:0]  cvt_out_tag,

    // 4-cycle pipelined FMA/FADD/FSUB/FMUL port
    input  logic              fma_valid,
    input  nova_pkg::fpu_op_t fma_op,
    input  logic              fma_double,
    input  logic [2:0]        fma_rm,
    input  logic [63:0]       fma_a,
    input  logic [63:0]       fma_b,
    input  logic [63:0]       fma_c,
    input  logic [TAG_W-1:0]  fma_tag,
    output logic              fma_out_valid,
    output logic [63:0]       fma_out_res,
    output logic [4:0]        fma_out_fflags,
    output logic [TAG_W-1:0]  fma_out_tag,

    // Iterative FDIV/FSQRT port
    input  logic              div_valid,
    output logic              div_ready,
    input  nova_pkg::fpu_op_t div_op,
    input  logic              div_double,
    input  logic [2:0]        div_rm,
    input  logic [63:0]       div_a,
    input  logic [63:0]       div_b,
    input  logic [TAG_W-1:0]  div_tag,
    output logic              div_out_valid,
    output logic [63:0]       div_out_res,
    output logic [4:0]        div_out_fflags,
    output logic [TAG_W-1:0]  div_out_tag
);
    nova_fpu_fast #(.PIPELINED(FAST_PIPE)) u_fast (
        .clk        (clk),
        .n_rst      (n_rst),
        .in_en      (fast_en),
        .op         (fast_op),
        .is_double  (fast_double),
        .fs1        (fast_fs1),
        .fs2        (fast_fs2),
        .rs1        (fast_rs1),
        .rs2        (fast_rs2),
        .fli_idx    (fast_fli_idx),
        .fp_result  (fast_fp_res),
        .int_result (fast_int_res),
        .fflags     (fast_fflags)
    );

    nova_fpu_cvt #(.TAG_W(TAG_W)) u_cvt (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (flush),
        .in_valid   (cvt_valid),
        .in_op      (cvt_op),
        .in_double  (cvt_double),
        .in_rm      (cvt_rm),
        .in_fs1     (cvt_fs1),
        .in_rs1     (cvt_rs1),
        .in_tag     (cvt_tag),
        .out_valid  (cvt_out_valid),
        .out_fp     (cvt_out_fp),
        .out_int    (cvt_out_int),
        .out_fflags (cvt_out_fflags),
        .out_tag    (cvt_out_tag)
    );

    nova_fpu_fma #(.TAG_W(TAG_W)) u_fma (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (flush),
        .in_valid   (fma_valid),
        .in_op      (fma_op),
        .in_double  (fma_double),
        .in_rm      (fma_rm),
        .in_a       (fma_a),
        .in_b       (fma_b),
        .in_c       (fma_c),
        .in_tag     (fma_tag),
        .out_valid  (fma_out_valid),
        .out_result (fma_out_res),
        .out_fflags (fma_out_fflags),
        .out_tag    (fma_out_tag)
    );

    nova_fpu_divsqrt #(.TAG_W(TAG_W)) u_divsqrt (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (flush),
        .in_valid   (div_valid),
        .in_ready   (div_ready),
        .in_op      (div_op),
        .in_double  (div_double),
        .in_rm      (div_rm),
        .in_a       (div_a),
        .in_b       (div_b),
        .in_tag     (div_tag),
        .out_valid  (div_out_valid),
        .out_result (div_out_res),
        .out_fflags (div_out_fflags),
        .out_tag    (div_out_tag)
    );
endmodule
