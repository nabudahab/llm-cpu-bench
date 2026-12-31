`timescale 1ns/1ps
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "nova_pkg.vh"

// Directed & vector-driven testbench for Nova ALU, CLMUL, MUL, DIV, and FPU.
// Reads test vectors from +VECTORS=<path> (or runs built-in smoke checks) and
// writes observed outputs to +RESULTS=<path> for bit-exact Spike comparison.
module nova_units_tb;
    import riscv_pkg::*;
    import nova_pkg::*;

    logic clk = 1'b0;
    logic n_rst = 1'b0;
    always #5 clk = ~clk;

    // ALU
    nova_alu_op_t alu_op;
    nova_br_op_t  br_op;
    logic [31:0]  alu_a, alu_b, alu_res;
    logic         br_taken;
    nova_alu u_alu (.alu_op(alu_op), .br_op(br_op), .op_a(alu_a), .op_b(alu_b), .result(alu_res), .branch_taken(br_taken));

    // MUL
    logic         mul_v_in, mul_v_out;
    nova_mul_op_t mul_op;
    logic [31:0]  mul_a, mul_b, mul_res;
    nova_mul u_mul (.clk(clk), .n_rst(n_rst), .valid_in(mul_v_in), .op_in(mul_op), .op_a(mul_a), .op_b(mul_b), .valid_out(mul_v_out), .result(mul_res));

    // CLMUL
    logic           clmul_v_in, clmul_v_out;
    nova_clmul_op_t clmul_op;
    logic [31:0]    clmul_a, clmul_b, clmul_res;
    nova_clmul u_clmul (.clk(clk), .n_rst(n_rst), .valid_in(clmul_v_in), .op_in(clmul_op), .op_a(clmul_a), .op_b(clmul_b), .valid_out(clmul_v_out), .result(clmul_res));

    // DIV
    logic         div_start, div_busy, div_done;
    nova_div_op_t div_op;
    logic [31:0]  div_a, div_b, div_res;
    nova_div u_div (.clk(clk), .n_rst(n_rst), .flush(1'b0), .start(div_start), .op_in(div_op), .dividend(div_a), .divisor(div_b), .busy(div_busy), .done(div_done), .result(div_res));

    // FPU
    logic         fpu_req_v, fpu_ds_busy;
    nova_fpu_op_t fpu_op;
    logic         fpu_double;
    logic [2:0]   fpu_rm;
    logic [63:0]  fpu_rs1, fpu_rs2, fpu_rs3;
    logic [31:0]  fpu_rs1_int;
    logic         misc_v, cvt_v, fma_v, ds_v;
    logic [5:0]   misc_t, cvt_t, fma_t, ds_t;
    logic [63:0]  misc_fp, cvt_fp, fma_fp, ds_fp;
    logic [31:0]  misc_int, cvt_int;
    logic [4:0]   misc_ff, cvt_ff, fma_ff, ds_ff;

    nova_fpu #(.TAG_W(6)) u_fpu (
        .clk(clk), .n_rst(n_rst), .flush(1'b0),
        .req_valid(fpu_req_v), .req_tag(6'd1), .req_op(fpu_op),
        .req_double(fpu_double), .req_rm(fpu_rm),
        .req_rs1_fp(fpu_rs1), .req_rs2_fp(fpu_rs2), .req_rs3_fp(fpu_rs3),
        .req_rs1_int(fpu_rs1_int), .divsqrt_busy(fpu_ds_busy),
        .misc_valid(misc_v), .misc_tag(misc_t), .misc_fp_res(misc_fp), .misc_int_res(misc_int), .misc_fflags(misc_ff),
        .cvt_valid(cvt_v), .cvt_tag(cvt_t), .cvt_fp_res(cvt_fp), .cvt_int_res(cvt_int), .cvt_fflags(cvt_ff),
        .fma_valid(fma_v), .fma_tag(fma_t), .fma_fp_res(fma_fp), .fma_fflags(fma_ff),
        .ds_valid(ds_v), .ds_tag(ds_t), .ds_fp_res(ds_fp), .ds_fflags(ds_ff)
    );

    string vec_path, res_path;
    int fd_in, fd_out;
    int count = 0;

    task automatic run_fpu_vec(
        input int op_i, input int dbl_i, input int rm_i,
        input logic [63:0] a, input logic [63:0] b, input logic [63:0] c, input logic [31:0] ai,
        output logic [63:0] out_fp, output logic [31:0] out_int, output logic [4:0] out_ff
    );
        @(negedge clk);
        while (fpu_ds_busy) begin
            @(negedge clk);
        end
        fpu_req_v   = 1'b1;
        fpu_op      = nova_fpu_op_t'(op_i);
        fpu_double  = dbl_i[0];
        fpu_rm      = rm_i[2:0];
        fpu_rs1     = a;
        fpu_rs2     = b;
        fpu_rs3     = c;
        fpu_rs1_int = ai;
        @(posedge clk);
        #1;
        fpu_req_v = 1'b0;
        while (!(misc_v || cvt_v || fma_v || ds_v)) begin
            @(posedge clk);
            #1;
        end
        if (misc_v) begin
            out_fp = misc_fp; out_int = misc_int; out_ff = misc_ff;
        end
        else if (cvt_v) begin
            out_fp = cvt_fp; out_int = cvt_int; out_ff = cvt_ff;
        end
        else if (fma_v) begin
            out_fp = fma_fp; out_int = 32'd0; out_ff = fma_ff;
        end
        else begin
            out_fp = ds_fp; out_int = 32'd0; out_ff = ds_ff;
        end
    endtask

    initial begin
        alu_op = NALU_ADD; br_op = BR_NONE; alu_a = 0; alu_b = 0;
        mul_v_in = 0; mul_op = NMUL_LOW; mul_a = 0; mul_b = 0;
        clmul_v_in = 0; clmul_op = NCLMUL_LOW; clmul_a = 0; clmul_b = 0;
        div_start = 0; div_op = NDIV_DIV; div_a = 0; div_b = 0;
        fpu_req_v = 0; fpu_op = NFPU_NONE; fpu_double = 0; fpu_rm = 0;
        fpu_rs1 = 0; fpu_rs2 = 0; fpu_rs3 = 0; fpu_rs1_int = 0;

        repeat (3) @(posedge clk);
        n_rst = 1'b1;
        repeat (2) @(posedge clk);

        if ($value$plusargs("VECTORS=%s", vec_path) && $value$plusargs("RESULTS=%s", res_path)) begin
            fd_in  = $fopen(vec_path, "r");
            fd_out = $fopen(res_path, "w");
            if (fd_in == 0 || fd_out == 0) begin
                $fatal(1, "Failed to open vector/result files");
            end
            while (!$feof(fd_in)) begin
                int kind, op_i, dbl_i, rm_i;
                logic [63:0] a, b, c;
                int rc;
                rc = $fscanf(fd_in, "%d %d %d %d %h %h %h\n", kind, op_i, dbl_i, rm_i, a, b, c);
                if (rc == 7) begin
                    count++;
                    if (kind == 0) begin
                        // FPU
                        logic [63:0] ofp;
                        logic [31:0] oint;
                        logic [4:0]  off;
                        run_fpu_vec(op_i, dbl_i, rm_i, a, b, c, a[31:0], ofp, oint, off);
                        $fwrite(fd_out, "%016h %08h %02h\n", ofp, oint, off);
                    end
                    else if (kind == 1) begin
                        // ALU
                        alu_op = nova_alu_op_t'(op_i);
                        alu_a  = a[31:0];
                        alu_b  = b[31:0];
                        #1;
                        $fwrite(fd_out, "00000000%08h %08h 00\n", alu_res, alu_res);
                    end
                    else if (kind == 2) begin
                        // MUL
                        @(negedge clk);
                        mul_v_in = 1'b1; mul_op = nova_mul_op_t'(op_i); mul_a = a[31:0]; mul_b = b[31:0];
                        @(posedge clk); #1; mul_v_in = 1'b0;
                        while (!mul_v_out) begin @(posedge clk); #1; end
                        $fwrite(fd_out, "00000000%08h %08h 00\n", mul_res, mul_res);
                    end
                    else if (kind == 3) begin
                        // DIV
                        @(negedge clk);
                        while (div_busy) begin
                            @(negedge clk);
                        end
                        div_start = 1'b1; div_op = nova_div_op_t'(op_i); div_a = a[31:0]; div_b = b[31:0];
                        @(posedge clk); #1; div_start = 1'b0;
                        while (!div_done) begin @(posedge clk); #1; end
                        $fwrite(fd_out, "00000000%08h %08h 00\n", div_res, div_res);
                    end
                    else if (kind == 4) begin
                        // CLMUL
                        @(negedge clk);
                        clmul_v_in = 1'b1; clmul_op = nova_clmul_op_t'(op_i); clmul_a = a[31:0]; clmul_b = b[31:0];
                        @(posedge clk); #1; clmul_v_in = 1'b0;
                        while (!clmul_v_out) begin @(posedge clk); #1; end
                        $fwrite(fd_out, "00000000%08h %08h 00\n", clmul_res, clmul_res);
                    end
                end
            end
            $fclose(fd_in);
            $fclose(fd_out);
            $display("PASS nova_units_tb: ran %0d vectors", count);
        end
        else begin
            // Quick built-in smoke check
            logic [63:0] ofp;
            logic [31:0] oint;
            logic [4:0]  off;
            run_fpu_vec(NFPU_FADD, 1, RM_RNE, 64'h3ff0_0000_0000_0000, 64'h4000_0000_0000_0000, 64'd0, 32'd0, ofp, oint, off);
            assert (ofp == 64'h4008_0000_0000_0000 && off == 5'd0) else $fatal(1, "1.0+2.0 failed: %h %h", ofp, off);
            $display("PASS nova_units_tb: smoke");
        end
        $finish;
    end
endmodule
