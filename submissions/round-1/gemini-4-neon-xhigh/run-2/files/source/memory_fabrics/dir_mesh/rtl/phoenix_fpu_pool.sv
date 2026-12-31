`ifndef PHOENIX_FPU_POOL_SV
`define PHOENIX_FPU_POOL_SV
`include "phoenix_pkg.vh"
`include "phoenix_fpu_pkg.vh"

// Shared pipelined IEEE-754 FMA + CVT + DivSqrt + FPU_FAST + Radix-4 INT_DIV
// pool for worker tiles. Accepts up to 1 request per cycle via round-robin
// arbitration, guarantees zero output collisions via a completion schedule plus
// 1-entry holding buffers for variable-latency dividers, and registers outputs.
module phoenix_fpu_pool #(
    parameter int N_CLIENTS    = 4,
    parameter bit PRIO_CLIENT0 = 1'b1
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic [N_CLIENTS-1:0] req_valid,
    input  logic [2:0]           req_unit   [0:N_CLIENTS-1], // 0=FMA, 1=CVT, 2=FDIVSQRT, 3=FPU_FAST, 4=INT_DIV
    input  logic [4:0]           req_op     [0:N_CLIENTS-1],
    input  logic [2:0]           req_sub    [0:N_CLIENTS-1],
    input  logic [N_CLIENTS-1:0] req_dbl,
    input  logic [2:0]           req_rm     [0:N_CLIENTS-1],
    input  logic [63:0]          req_a      [0:N_CLIENTS-1],
    input  logic [63:0]          req_b      [0:N_CLIENTS-1],
    input  logic [63:0]          req_c      [0:N_CLIENTS-1],
    input  logic [10:0]          req_tag    [0:N_CLIENTS-1],
    output logic [N_CLIENTS-1:0] req_ready,
    output logic [N_CLIENTS-1:0] resp_valid,
    output logic [63:0]          resp_data,
    output logic [4:0]           resp_fflags,
    output logic [10:0]          resp_tag
);
    import phoenix_pkg::*;

    localparam int CLI_W  = (N_CLIENTS > 1) ? $clog2(N_CLIENTS) : 1;
    localparam int PTAG_W = CLI_W + 11;

    logic [CLI_W-1:0] rr_ptr;
    logic [9:0]       resp_sched;

    // 1-entry holding registers for variable-latency FDIV/FSQRT and INT_DIV.
    logic              fdiv_hold_v;
    logic [63:0]       fdiv_hold_data;
    logic [4:0]        fdiv_hold_fl;
    logic [PTAG_W-1:0] fdiv_hold_tag;

    logic              idiv_hold_v;
    logic [31:0]       idiv_hold_data;
    logic [PTAG_W-1:0] idiv_hold_tag;

    // Arbitrated grant
    logic              grant_v;
    logic [CLI_W-1:0]  grant_cli;
    logic [2:0]        grant_unit;
    logic [4:0]        grant_op;
    logic [2:0]        grant_sub;
    logic              grant_dbl;
    logic [2:0]        grant_rm;
    logic [63:0]       grant_a;
    logic [63:0]       grant_b;
    logic [63:0]       grant_c;
    logic [PTAG_W-1:0] grant_ptag;

    // Registered arbitrated grant (breaks cross-chip 7:1 mux -> FPU/DIV input paths).
    logic              grant_v_r;
    logic [2:0]        grant_unit_r;
    logic [4:0]        grant_op_r;
    logic [2:0]        grant_sub_r;
    logic              grant_dbl_r;
    logic [2:0]        grant_rm_r;
    logic [63:0]       grant_a_r;
    logic [63:0]       grant_b_r;
    logic [63:0]       grant_c_r;
    logic [PTAG_W-1:0] grant_ptag_r;

    // Shared execution unit outputs
    logic              fma_out_v;
    logic [63:0]       fma_out_data;
    logic [4:0]        fma_out_fl;
    logic [PTAG_W-1:0] fma_out_tag;

    logic              cvt_out_v;
    logic [63:0]       cvt_out_data;
    logic [4:0]        cvt_out_fl;
    logic [PTAG_W-1:0] cvt_out_tag;

    logic              fast_out_v;
    logic [63:0]       fast_out_data;
    logic [4:0]        fast_out_fl;
    logic [PTAG_W-1:0] fast_out_tag;

    logic              fdiv_busy;
    logic              fdiv_out_v;
    logic [63:0]       fdiv_out_data;
    logic [4:0]        fdiv_out_fl;
    logic [PTAG_W-1:0] fdiv_out_tag;

    logic              idiv_busy;
    logic              idiv_out_v;
    logic [31:0]       idiv_out_data;
    logic [PTAG_W-1:0] idiv_out_tag;

    always_comb begin
        int   idx;
        logic eligible;

        idx        = 0;
        eligible   = 1'b0;
        grant_v    = 1'b0;
        grant_cli  = '0;
        grant_unit = 3'd0;
        grant_op   = 5'd0;
        grant_sub  = 3'd0;
        grant_dbl  = 1'b0;
        grant_rm   = 3'd0;
        grant_a    = 64'd0;
        grant_b    = 64'd0;
        grant_c    = 64'd0;
        grant_ptag = '0;
        req_ready  = '0;

        for (int k = 0; k < N_CLIENTS; k++) begin
            if (PRIO_CLIENT0) begin
                if (k == 0) begin
                    idx = 0;
                end
                else if (N_CLIENTS > 1) begin
                    idx = 1 + ((int'(rr_ptr) + (k - 1)) % (N_CLIENTS - 1));
                end
                else begin
                    idx = 0;
                end
            end
            else begin
                idx = (int'(rr_ptr) + k) % N_CLIENTS;
            end
            if (!grant_v && req_valid[idx]) begin
                case (req_unit[idx])
                    3'd0:    eligible = !resp_sched[9];
                    3'd1:    eligible = !resp_sched[4];
                    3'd2:    eligible = !fdiv_busy && !fdiv_hold_v && !(grant_v_r && (grant_unit_r == 3'd2));
                    3'd3:    eligible = !resp_sched[0];
                    default: eligible = !idiv_busy && !idiv_hold_v && !(grant_v_r && (grant_unit_r == 3'd4));
                endcase
                if (eligible) begin
                    grant_v        = 1'b1;
                    grant_cli      = CLI_W'(idx);
                    grant_unit     = req_unit[idx];
                    grant_op       = req_op[idx];
                    grant_sub      = req_sub[idx];
                    grant_dbl      = req_dbl[idx];
                    grant_rm       = req_rm[idx];
                    grant_a        = req_a[idx];
                    grant_b        = req_b[idx];
                    grant_c        = req_c[idx];
                    grant_ptag     = {CLI_W'(idx), req_tag[idx]};
                    req_ready[idx] = 1'b1;
                end
            end
        end
    end

    phoenix_fpu_fma #(.TAG_W(PTAG_W)) u_fma (
        .clk         (clk),
        .n_rst       (n_rst),
        .flush       (1'b0),
        .valid_in    (grant_v_r && (grant_unit_r == 3'd0)),
        .op_in       (fpu_op_t'(grant_op_r)),
        .is_double_in(grant_dbl_r),
        .rm_in       (grant_rm_r),
        .a_in        (grant_a_r),
        .b_in        (grant_b_r),
        .c_in        (grant_c_r),
        .tag_in      (grant_ptag_r),
        .valid_out   (fma_out_v),
        .result_out  (fma_out_data),
        .fflags_out  (fma_out_fl),
        .tag_out     (fma_out_tag)
    );

    phoenix_fpu_cvt #(.TAG_W(PTAG_W)) u_cvt (
        .clk         (clk),
        .n_rst       (n_rst),
        .flush       (1'b0),
        .valid_in    (grant_v_r && (grant_unit_r == 3'd1)),
        .op_in       (fpu_op_t'(grant_op_r)),
        .sub_in      (fpu_sub_t'(grant_sub_r)),
        .is_double_in(grant_dbl_r),
        .rm_in       (grant_rm_r),
        .a_in        (grant_a_r),
        .tag_in      (grant_ptag_r),
        .valid_out   (cvt_out_v),
        .result_out  (cvt_out_data),
        .fflags_out  (cvt_out_fl),
        .tag_out     (cvt_out_tag)
    );

    phoenix_fpu_divsqrt #(.TAG_W(PTAG_W)) u_divsqrt (
        .clk         (clk),
        .n_rst       (n_rst),
        .flush       (1'b0),
        .valid_in    (grant_v_r && (grant_unit_r == 3'd2)),
        .is_sqrt_in  (fpu_sub_t'(grant_sub_r) == FPU_SUB_FSQRT),
        .is_double_in(grant_dbl_r),
        .rm_in       (grant_rm_r),
        .a_in        (grant_a_r),
        .b_in        (grant_b_r),
        .tag_in      (grant_ptag_r),
        .busy        (fdiv_busy),
        .valid_out   (fdiv_out_v),
        .result_out  (fdiv_out_data),
        .fflags_out  (fdiv_out_fl),
        .tag_out     (fdiv_out_tag)
    );

    phoenix_fpu_fast #(.TAG_W(PTAG_W)) u_fast (
        .clk         (clk),
        .n_rst       (n_rst),
        .flush       (1'b0),
        .valid_in    (grant_v_r && (grant_unit_r == 3'd3)),
        .op_in       (fpu_op_t'(grant_op_r)),
        .is_double_in(grant_dbl_r),
        .a_in        (grant_a_r),
        .b_in        (grant_b_r),
        .imm5_in     (grant_c_r[4:0]),
        .tag_in      (grant_ptag_r),
        .valid_out   (fast_out_v),
        .result_out  (fast_out_data),
        .fflags_out  (fast_out_fl),
        .tag_out     (fast_out_tag)
    );

    phoenix_div #(.TAG_W(PTAG_W), .RADIX2(1'b0)) u_idiv (
        .clk       (clk),
        .n_rst     (n_rst),
        .flush     (1'b0),
        .valid_in  (grant_v_r && (grant_unit_r == 3'd4)),
        .op_in     (div_op_t'(grant_sub_r[1:0])),
        .a_in      (grant_a_r[31:0]),
        .b_in      (grant_b_r[31:0]),
        .tag_in    (grant_ptag_r),
        .busy      (idiv_busy),
        .valid_out (idiv_out_v),
        .result_out(idiv_out_data),
        .tag_out   (idiv_out_tag)
    );

    // Output arbitration (FMA, CVT, and FAST are mutually exclusive by resp_sched).
    logic take_fma;
    logic take_cvt;
    logic take_fast;
    logic take_fdiv_hold;
    logic take_fdiv;
    logic take_idiv_hold;
    logic take_idiv;

    assign take_fma       = fma_out_v;
    assign take_cvt       = !take_fma && cvt_out_v;
    assign take_fast      = !take_fma && !take_cvt && fast_out_v;
    assign take_fdiv_hold = !take_fma && !take_cvt && !take_fast && fdiv_hold_v;
    assign take_fdiv      = !take_fma && !take_cvt && !take_fast && !fdiv_hold_v && fdiv_out_v;
    assign take_idiv_hold = !take_fma && !take_cvt && !take_fast && !take_fdiv_hold && !take_fdiv && idiv_hold_v;
    assign take_idiv      = !take_fma && !take_cvt && !take_fast && !take_fdiv_hold && !take_fdiv && !idiv_hold_v && idiv_out_v;

    // Registered response back to client tiles (breaks cross-chip timing paths).
    logic [N_CLIENTS-1:0] out_valid_r;
    logic [63:0]          out_data_r;
    logic [4:0]           out_fl_r;
    logic [10:0]          out_tag_r;

    assign resp_valid  = out_valid_r;
    assign resp_data   = out_data_r;
    assign resp_fflags = out_fl_r;
    assign resp_tag    = out_tag_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rr_ptr       <= '0;
            resp_sched   <= 10'd0;
            grant_v_r    <= 1'b0;
            fdiv_hold_v  <= 1'b0;
            idiv_hold_v  <= 1'b0;
            out_valid_r  <= '0;
        end
        else begin
            logic [9:0] n_sched;
            n_sched = {1'b0, resp_sched[9:1]};
            grant_v_r <= grant_v;
            if (grant_v) begin
                if (PRIO_CLIENT0) begin
                    if (N_CLIENTS > 1 && grant_cli != '0) begin
                        rr_ptr <= (int'(grant_cli) == (N_CLIENTS - 1)) ? '0 : CLI_W'(int'(grant_cli));
                    end
                end
                else begin
                    rr_ptr <= (int'(grant_cli) + 1 == N_CLIENTS) ? '0 : (grant_cli + CLI_W'(1));
                end
                if (grant_unit == 3'd0) begin
                    n_sched[8] = 1'b1;
                end
                else if (grant_unit == 3'd1) begin
                    n_sched[3] = 1'b1;
                end
            end
            resp_sched <= n_sched;

            if (fdiv_out_v && !take_fdiv) begin
                fdiv_hold_v <= 1'b1;
            end
            else if (take_fdiv_hold) begin
                fdiv_hold_v <= 1'b0;
            end

            if (idiv_out_v && !take_idiv) begin
                idiv_hold_v <= 1'b1;
            end
            else if (take_idiv_hold) begin
                idiv_hold_v <= 1'b0;
            end

            out_valid_r <= '0;
            if (take_fma) begin
                out_valid_r[fma_out_tag[PTAG_W-1:11]] <= 1'b1;
            end
            else if (take_cvt) begin
                out_valid_r[cvt_out_tag[PTAG_W-1:11]] <= 1'b1;
            end
            else if (take_fast) begin
                out_valid_r[fast_out_tag[PTAG_W-1:11]] <= 1'b1;
            end
            else if (take_fdiv_hold) begin
                out_valid_r[fdiv_hold_tag[PTAG_W-1:11]] <= 1'b1;
            end
            else if (take_fdiv) begin
                out_valid_r[fdiv_out_tag[PTAG_W-1:11]] <= 1'b1;
            end
            else if (take_idiv_hold) begin
                out_valid_r[idiv_hold_tag[PTAG_W-1:11]] <= 1'b1;
            end
            else if (take_idiv) begin
                out_valid_r[idiv_out_tag[PTAG_W-1:11]] <= 1'b1;
            end
        end
    end

    // Non-reset datapath pipeline registers (shrinks async reset tree).
    always_ff @(posedge clk) begin
        if (grant_v) begin
            grant_unit_r <= grant_unit;
            grant_op_r   <= grant_op;
            grant_sub_r  <= grant_sub;
            grant_dbl_r  <= grant_dbl;
            grant_rm_r   <= grant_rm;
            grant_a_r    <= grant_a;
            grant_b_r    <= grant_b;
            grant_c_r    <= grant_c;
            grant_ptag_r <= grant_ptag;
        end

        if (fdiv_out_v && !take_fdiv) begin
            fdiv_hold_data <= fdiv_out_data;
            fdiv_hold_fl   <= fdiv_out_fl;
            fdiv_hold_tag  <= fdiv_out_tag;
        end

        if (idiv_out_v && !take_idiv) begin
            idiv_hold_data <= idiv_out_data;
            idiv_hold_tag  <= idiv_out_tag;
        end

        if (take_fma) begin
            out_data_r <= fma_out_data;
            out_fl_r   <= fma_out_fl;
            out_tag_r  <= fma_out_tag[10:0];
        end
        else if (take_cvt) begin
            out_data_r <= cvt_out_data;
            out_fl_r   <= cvt_out_fl;
            out_tag_r  <= cvt_out_tag[10:0];
        end
        else if (take_fast) begin
            out_data_r <= fast_out_data;
            out_fl_r   <= fast_out_fl;
            out_tag_r  <= fast_out_tag[10:0];
        end
        else if (take_fdiv_hold) begin
            out_data_r <= fdiv_hold_data;
            out_fl_r   <= fdiv_hold_fl;
            out_tag_r  <= fdiv_hold_tag[10:0];
        end
        else if (take_fdiv) begin
            out_data_r <= fdiv_out_data;
            out_fl_r   <= fdiv_out_fl;
            out_tag_r  <= fdiv_out_tag[10:0];
        end
        else if (take_idiv_hold) begin
            out_data_r <= {32'd0, idiv_hold_data};
            out_fl_r   <= 5'd0;
            out_tag_r  <= idiv_hold_tag[10:0];
        end
        else if (take_idiv) begin
            out_data_r <= {32'd0, idiv_out_data};
            out_fl_r   <= 5'd0;
            out_tag_r  <= idiv_out_tag[10:0];
        end
    end
endmodule
`endif
