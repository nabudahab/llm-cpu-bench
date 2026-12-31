`ifndef NOVA_FPU_SV
`define NOVA_FPU_SV
`include "nova_pkg.vh"

// Top-level IEEE-754 Single (F) and Double (D) Floating-Point Unit.
// Combines:
//  - nova_fpu_misc    (1 cycle:  FSGNJ*, FMIN/FMAX, FEQ/FLT/FLE, FCLASS, FMV)
//  - nova_fpu_cvt     (2 cycles: FCVT.W/WU.F, FCVT.F.W/WU, FCVT.S.D, FCVT.D.S)
//  - nova_fpu_fma     (4 cycles: FADD, FSUB, FMUL, FMADD/FMSUB/FNMSUB/FNMADD)
//  - nova_fpu_divsqrt (iterative: FDIV, FSQRT)
// Each sub-unit exposes its own completion valid so either an in-order core
// (stalling for one op at a time) or an out-of-order core (pipelining 1 op/cycle
// with tag tracking) can use it directly.
module nova_fpu #(
    parameter int TAG_W = 6
) (
    input  logic                   clk,
    input  logic                   n_rst,
    input  logic                   flush,

    input  logic                   req_valid,
    input  logic [TAG_W-1:0]       req_tag,
    input  nova_pkg::nova_fpu_op_t req_op,
    input  logic                   req_double,
    input  logic [2:0]             req_rm,
    input  logic [63:0]            req_rs1_fp,
    input  logic [63:0]            req_rs2_fp,
    input  logic [63:0]            req_rs3_fp,
    input  logic [31:0]            req_rs1_int,
    output logic                   divsqrt_busy,

    // Misc completion (1 cycle registered)
    output logic                   misc_valid,
    output logic [TAG_W-1:0]       misc_tag,
    output logic [63:0]            misc_fp_res,
    output logic [31:0]            misc_int_res,
    output logic [4:0]             misc_fflags,

    // Convert completion (2 cycles pipelined)
    output logic                   cvt_valid,
    output logic [TAG_W-1:0]       cvt_tag,
    output logic [63:0]            cvt_fp_res,
    output logic [31:0]            cvt_int_res,
    output logic [4:0]             cvt_fflags,

    // FMA completion (4 cycles pipelined)
    output logic                   fma_valid,
    output logic [TAG_W-1:0]       fma_tag,
    output logic [63:0]            fma_fp_res,
    output logic [4:0]             fma_fflags,

    // Div/Sqrt completion (iterative)
    output logic                   ds_valid,
    output logic [TAG_W-1:0]       ds_tag,
    output logic [63:0]            ds_fp_res,
    output logic [4:0]             ds_fflags
);
    import nova_pkg::*;

    logic is_misc;
    logic is_cvt;
    logic is_fma;
    logic is_ds;

    assign is_misc = req_valid && (req_op inside {
        NFPU_FSGNJ, NFPU_FSGNJN, NFPU_FSGNJX, NFPU_FMIN, NFPU_FMAX,
        NFPU_FEQ, NFPU_FLT, NFPU_FLE, NFPU_FCLASS, NFPU_FMV_X_W, NFPU_FMV_W_X
    });
    assign is_cvt  = req_valid && (req_op inside {
        NFPU_FCVT_W_F, NFPU_FCVT_WU_F, NFPU_FCVT_F_W, NFPU_FCVT_F_WU,
        NFPU_FCVT_S_D, NFPU_FCVT_D_S
    });
    assign is_fma  = req_valid && (req_op inside {
        NFPU_FADD, NFPU_FSUB, NFPU_FMUL, NFPU_FMADD, NFPU_FMSUB, NFPU_FNMSUB, NFPU_FNMADD
    });
    assign is_ds   = req_valid && (req_op inside {NFPU_FDIV, NFPU_FSQRT});

    // Misc unit (2-cycle pipeline: registered inputs -> combinational misc -> registered outputs)
    logic               misc_s0_valid;
    logic [TAG_W-1:0]   misc_s0_tag;
    nova_fpu_op_t       misc_s0_op;
    logic               misc_s0_double;
    logic [63:0]        misc_s0_rs1_fp;
    logic [63:0]        misc_s0_rs2_fp;
    logic [31:0]        misc_s0_rs1_int;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            misc_s0_valid   <= 1'b0;
            misc_s0_tag     <= '0;
            misc_s0_op      <= NFPU_NONE;
            misc_s0_double  <= 1'b0;
            misc_s0_rs1_fp  <= 64'd0;
            misc_s0_rs2_fp  <= 64'd0;
            misc_s0_rs1_int <= 32'd0;
        end
        else if (flush) begin
            misc_s0_valid <= 1'b0;
        end
        else begin
            misc_s0_valid <= is_misc;
            if (is_misc) begin
                misc_s0_tag     <= req_tag;
                misc_s0_op      <= req_op;
                misc_s0_double  <= req_double;
                misc_s0_rs1_fp  <= req_rs1_fp;
                misc_s0_rs2_fp  <= req_rs2_fp;
                misc_s0_rs1_int <= req_rs1_int;
            end
        end
    end

    logic [63:0] misc_fp_c;
    logic [31:0] misc_int_c;
    logic [4:0]  misc_ff_c;

    nova_fpu_misc u_misc (
        .fpu_op(misc_s0_op),
        .fp_double(misc_s0_double),
        .rs1_fp(misc_s0_rs1_fp),
        .rs2_fp(misc_s0_rs2_fp),
        .rs1_int(misc_s0_rs1_int),
        .fp_result(misc_fp_c),
        .int_result(misc_int_c),
        .fflags(misc_ff_c)
    );

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            misc_valid   <= 1'b0;
            misc_tag     <= '0;
            misc_fp_res  <= 64'd0;
            misc_int_res <= 32'd0;
            misc_fflags  <= 5'd0;
        end
        else if (flush) begin
            misc_valid <= 1'b0;
        end
        else begin
            misc_valid <= misc_s0_valid;
            if (misc_s0_valid) begin
                misc_tag     <= misc_s0_tag;
                misc_fp_res  <= misc_fp_c;
                misc_int_res <= misc_int_c;
                misc_fflags  <= misc_ff_c;
            end
        end
    end

    // Convert unit (2-cycle pipeline; tag registered 1 cycle to match s1 output)
    nova_fpu_cvt u_cvt (
        .clk(clk),
        .n_rst(n_rst),
        .flush(flush),
        .valid_in(is_cvt),
        .fpu_op(req_op),
        .fp_double(req_double),
        .rm(req_rm),
        .rs1_fp(req_rs1_fp),
        .rs1_int(req_rs1_int),
        .valid_out(cvt_valid),
        .fp_result(cvt_fp_res),
        .int_result(cvt_int_res),
        .fflags(cvt_fflags)
    );

    logic [TAG_W-1:0] cvt_tag_p1, cvt_tag_p2, cvt_tag_p3;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            cvt_tag_p1 <= '0;
            cvt_tag_p2 <= '0;
            cvt_tag_p3 <= '0;
            cvt_tag    <= '0;
        end
        else begin
            cvt_tag_p1 <= req_tag;
            cvt_tag_p2 <= cvt_tag_p1;
            cvt_tag_p3 <= cvt_tag_p2;
            cvt_tag    <= cvt_tag_p3;
        end
    end

    // FMA unit (8-cycle pipeline; shift tag through 8 stages)
    nova_fpu_fma u_fma (
        .clk(clk),
        .n_rst(n_rst),
        .flush(flush),
        .valid_in(is_fma),
        .fpu_op(req_op),
        .fp_double(req_double),
        .rm(req_rm),
        .rs1(req_rs1_fp),
        .rs2(req_rs2_fp),
        .rs3(req_rs3_fp),
        .valid_out(fma_valid),
        .result(fma_fp_res),
        .fflags(fma_fflags)
    );

    logic [TAG_W-1:0] fma_tag_p1, fma_tag_p2, fma_tag_p3, fma_tag_p4, fma_tag_p5, fma_tag_p6, fma_tag_p7;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fma_tag_p1 <= '0;
            fma_tag_p2 <= '0;
            fma_tag_p3 <= '0;
            fma_tag_p4 <= '0;
            fma_tag_p5 <= '0;
            fma_tag_p6 <= '0;
            fma_tag_p7 <= '0;
            fma_tag    <= '0;
        end
        else begin
            fma_tag_p1 <= req_tag;
            fma_tag_p2 <= fma_tag_p1;
            fma_tag_p3 <= fma_tag_p2;
            fma_tag_p4 <= fma_tag_p3;
            fma_tag_p5 <= fma_tag_p4;
            fma_tag_p6 <= fma_tag_p5;
            fma_tag_p7 <= fma_tag_p6;
            fma_tag    <= fma_tag_p7;
        end
    end

    // Div/Sqrt unit (iterative; latches tag on start)
    nova_fpu_divsqrt u_divsqrt (
        .clk(clk),
        .n_rst(n_rst),
        .flush(flush),
        .start(is_ds && !divsqrt_busy),
        .is_sqrt(req_op == NFPU_FSQRT),
        .fp_double(req_double),
        .rm(req_rm),
        .rs1(req_rs1_fp),
        .rs2(req_rs2_fp),
        .busy(divsqrt_busy),
        .done(ds_valid),
        .result(ds_fp_res),
        .fflags(ds_fflags)
    );

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ds_tag <= '0;
        end
        else if (is_ds && !divsqrt_busy) begin
            ds_tag <= req_tag;
        end
    end
endmodule
`endif
