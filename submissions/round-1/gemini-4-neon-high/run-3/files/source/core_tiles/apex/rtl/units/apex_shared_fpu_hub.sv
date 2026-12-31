`ifndef APEX_SHARED_FPU_HUB_SV
`define APEX_SHARED_FPU_HUB_SV
`include "core_uarch_pkg.vh"
`include "shared_fpu_if.vh"

// Cluster-shared pipelined IEEE-754 Single/Double FPU hub serving worker harts.
// Hosts one 1-op/cycle pipelined FMA, one 3-stage pipelined CVT, and one
// iterative DivSqrt behind a registered round-robin arbiter and per-hart
// registered response outputs. Because each worker keeps at most one FP op
// in flight, no two sub-units can ever target the same hart on the same cycle.
module apex_shared_fpu_hub #(
    parameter int NUM_HARTS = 8
) (
    input  logic        clk,
    input  logic        n_rst,
    shared_fpu_if.hub   ports[NUM_HARTS]
);
    import core_uarch_pkg::*;

    localparam int HART_W = (NUM_HARTS > 1) ? $clog2(NUM_HARTS) : 1;
    localparam int HTAG_W = HART_W + 6;

    // Flatten interface arrays for variable indexing.
    logic [NUM_HARTS-1:0] req_valid_v;
    logic [4:0]           req_op_v    [NUM_HARTS];
    logic [NUM_HARTS-1:0] req_dbl_v;
    logic [2:0]           req_rm_v    [NUM_HARTS];
    logic [63:0]          req_a_v     [NUM_HARTS];
    logic [63:0]          req_b_v     [NUM_HARTS];
    logic [63:0]          req_c_v     [NUM_HARTS];
    logic [31:0]          req_int_a_v [NUM_HARTS];
    logic [5:0]           req_tag_v   [NUM_HARTS];

    logic [NUM_HARTS-1:0] grant_r;
    logic [NUM_HARTS-1:0] resp_valid_r;
    logic [NUM_HARTS-1:0] resp_to_fp_r;
    logic [63:0]          resp_fp_r    [NUM_HARTS];
    logic [31:0]          resp_int_r   [NUM_HARTS];
    logic [4:0]           resp_flags_r [NUM_HARTS];
    logic [5:0]           resp_tag_r   [NUM_HARTS];

    for (genvar h = 0; h < NUM_HARTS; h++) begin : gen_ports
        assign req_valid_v[h]         = ports[h].req_valid;
        assign req_op_v[h]            = ports[h].req_op;
        assign req_dbl_v[h]           = ports[h].req_double;
        assign req_rm_v[h]            = ports[h].req_rm;
        assign req_a_v[h]             = ports[h].req_a;
        assign req_b_v[h]             = ports[h].req_b;
        assign req_c_v[h]             = ports[h].req_c;
        assign req_int_a_v[h]         = ports[h].req_int_a;
        assign req_tag_v[h]           = ports[h].req_tag;

        assign ports[h].req_ready     = grant_r[h];
        assign ports[h].resp_valid    = resp_valid_r[h];
        assign ports[h].resp_to_fp    = resp_to_fp_r[h];
        assign ports[h].resp_fp_data  = resp_fp_r[h];
        assign ports[h].resp_int_data = resp_int_r[h];
        assign ports[h].resp_fflags   = resp_flags_r[h];
        assign ports[h].resp_tag      = resp_tag_r[h];
    end

    // Sub-unit status and outputs.
    logic              ds_req_ready;
    logic              ds_in_flight_r;
    logic              fma_resp_valid;
    logic [63:0]       fma_resp_data;
    logic [4:0]        fma_resp_fflags;
    logic [HTAG_W-1:0] fma_resp_tag;

    logic              cvt_resp_valid;
    logic              cvt_resp_to_fp;
    logic [63:0]       cvt_resp_fp_data;
    logic [31:0]       cvt_resp_int_data;
    logic [4:0]        cvt_resp_fflags;
    logic [HTAG_W-1:0] cvt_resp_tag;

    logic              ds_resp_valid;
    logic [63:0]       ds_resp_data;
    logic [4:0]        ds_resp_fflags;
    logic [HTAG_W-1:0] ds_resp_tag;

    // Determine eligible harts (skip hart just granted on previous edge, and
    // skip FDIV/FSQRT while DivSqrt unit is busy).
    logic [NUM_HARTS-1:0] eligible;
    logic                 ds_avail;

    assign ds_avail = ds_req_ready && !ds_in_flight_r;

    always_comb begin
        for (int h = 0; h < NUM_HARTS; h++) begin
            logic is_ds;
            is_ds = (fpu_op_t'(req_op_v[h]) == FPU_FDIV) || (fpu_op_t'(req_op_v[h]) == FPU_FSQRT);
            eligible[h] = req_valid_v[h] && !grant_r[h] && (!is_ds || ds_avail);
        end
    end

    // Parallel rotated-vector round-robin arbiter.
    logic [HART_W-1:0]      rr_ptr_r;
    logic [2*NUM_HARTS-1:0] elig_dup;
    logic [NUM_HARTS-1:0]   elig_rot;
    logic [NUM_HARTS-1:0]   grant_rot;
    logic                   any_elig;
    logic [HART_W-1:0]      rot_off;
    logic [HART_W-1:0]      win_hart;

    assign elig_dup  = {eligible, eligible};
    assign elig_rot  = elig_dup[rr_ptr_r +: NUM_HARTS];
    assign grant_rot = elig_rot & (~elig_rot + NUM_HARTS'(1));
    assign any_elig  = |eligible;

    always_comb begin
        rot_off = '0;
        for (int i = 0; i < NUM_HARTS; i++) begin
            if (grant_rot[i]) begin
                rot_off = HART_W'(i);
            end
        end
        win_hart = rr_ptr_r + rot_off;
    end

    // Registered launch stage feeding the 3 shared FPU units.
    logic              in_fma_valid_r;
    logic              in_cvt_valid_r;
    logic              in_ds_valid_r;
    fpu_op_t           in_op_r;
    logic              in_dbl_r;
    logic [2:0]        in_rm_r;
    logic [63:0]       in_a_r;
    logic [63:0]       in_b_r;
    logic [63:0]       in_c_r;
    logic [31:0]       in_int_a_r;
    logic [HTAG_W-1:0] in_tag_r;

    apex_fpu_fma #(.TAG_W(HTAG_W)) u_shared_fma (
        .clk(clk), .n_rst(n_rst), .flush(1'b0),
        .req_valid(in_fma_valid_r), .req_op(in_op_r),
        .req_double(in_dbl_r), .req_rm(in_rm_r),
        .req_a(in_a_r), .req_b(in_b_r), .req_c(in_c_r),
        .req_tag(in_tag_r),
        .resp_valid(fma_resp_valid), .resp_data(fma_resp_data),
        .resp_fflags(fma_resp_fflags), .resp_tag(fma_resp_tag)
    );

    apex_fpu_cvt #(.TAG_W(HTAG_W)) u_shared_cvt (
        .clk(clk), .n_rst(n_rst), .flush(1'b0),
        .req_valid(in_cvt_valid_r), .req_op(in_op_r),
        .req_double(in_dbl_r), .req_rm(in_rm_r),
        .req_fp_a(in_a_r), .req_int_a(in_int_a_r),
        .req_tag(in_tag_r),
        .resp_valid(cvt_resp_valid), .resp_to_fp(cvt_resp_to_fp),
        .resp_fp_data(cvt_resp_fp_data), .resp_int_data(cvt_resp_int_data),
        .resp_fflags(cvt_resp_fflags), .resp_tag(cvt_resp_tag)
    );

    apex_fpu_divsqrt #(.TAG_W(HTAG_W)) u_shared_divsqrt (
        .clk(clk), .n_rst(n_rst), .flush(1'b0),
        .req_valid(in_ds_valid_r), .req_ready(ds_req_ready), .req_op(in_op_r),
        .req_double(in_dbl_r), .req_rm(in_rm_r),
        .req_a(in_a_r), .req_b(in_b_r),
        .req_tag(in_tag_r),
        .resp_valid(ds_resp_valid), .resp_data(ds_resp_data),
        .resp_fflags(ds_resp_fflags), .resp_tag(ds_resp_tag)
    );

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rr_ptr_r       <= '0;
            grant_r        <= '0;
            ds_in_flight_r <= 1'b0;
            in_fma_valid_r <= 1'b0;
            in_cvt_valid_r <= 1'b0;
            in_ds_valid_r  <= 1'b0;
            in_op_r        <= FPU_FADD;
            in_dbl_r       <= 1'b0;
            in_rm_r        <= 3'd0;
            in_a_r         <= 64'd0;
            in_b_r         <= 64'd0;
            in_c_r         <= 64'd0;
            in_int_a_r     <= 32'd0;
            in_tag_r       <= '0;
            resp_valid_r   <= '0;
            resp_to_fp_r   <= '0;
            for (int h = 0; h < NUM_HARTS; h++) begin
                resp_fp_r[h]    <= 64'd0;
                resp_int_r[h]   <= 32'd0;
                resp_flags_r[h] <= 5'd0;
                resp_tag_r[h]   <= 6'd0;
            end
        end
        else begin
            grant_r        <= '0;
            in_fma_valid_r <= 1'b0;
            in_cvt_valid_r <= 1'b0;
            in_ds_valid_r  <= 1'b0;
            resp_valid_r   <= '0;

            if (ds_resp_valid) begin
                ds_in_flight_r <= 1'b0;
            end

            if (any_elig) begin
                fpu_op_t wop;
                wop               = fpu_op_t'(req_op_v[win_hart]);
                grant_r[win_hart] <= 1'b1;
                rr_ptr_r          <= win_hart + HART_W'(1);
                in_op_r           <= wop;
                in_dbl_r          <= req_dbl_v[win_hart];
                in_rm_r           <= req_rm_v[win_hart];
                in_a_r            <= req_a_v[win_hart];
                in_b_r            <= req_b_v[win_hart];
                in_c_r            <= req_c_v[win_hart];
                in_int_a_r        <= req_int_a_v[win_hart];
                in_tag_r          <= {win_hart, req_tag_v[win_hart]};

                if (wop inside {FPU_FDIV, FPU_FSQRT}) begin
                    in_ds_valid_r  <= 1'b1;
                    ds_in_flight_r <= 1'b1;
                end
                else if (wop inside {FPU_FCVT_W_F, FPU_FCVT_WU_F, FPU_FCVT_F_W,
                                     FPU_FCVT_F_WU, FPU_FCVT_S_D, FPU_FCVT_D_S}) begin
                    in_cvt_valid_r <= 1'b1;
                end
                else begin
                    in_fma_valid_r <= 1'b1;
                end
            end

            // Registered per-hart response demux (at most 1 in-flight op per worker hart).
            for (int h = 0; h < NUM_HARTS; h++) begin
                if (fma_resp_valid && (fma_resp_tag[HTAG_W-1:6] == HART_W'(h))) begin
                    resp_valid_r[h] <= 1'b1;
                    resp_to_fp_r[h] <= 1'b1;
                    resp_fp_r[h]    <= fma_resp_data;
                    resp_int_r[h]   <= 32'd0;
                    resp_flags_r[h] <= fma_resp_fflags;
                    resp_tag_r[h]   <= fma_resp_tag[5:0];
                end
                else if (cvt_resp_valid && (cvt_resp_tag[HTAG_W-1:6] == HART_W'(h))) begin
                    resp_valid_r[h] <= 1'b1;
                    resp_to_fp_r[h] <= cvt_resp_to_fp;
                    resp_fp_r[h]    <= cvt_resp_fp_data;
                    resp_int_r[h]   <= cvt_resp_int_data;
                    resp_flags_r[h] <= cvt_resp_fflags;
                    resp_tag_r[h]   <= cvt_resp_tag[5:0];
                end
                else if (ds_resp_valid && (ds_resp_tag[HTAG_W-1:6] == HART_W'(h))) begin
                    resp_valid_r[h] <= 1'b1;
                    resp_to_fp_r[h] <= 1'b1;
                    resp_fp_r[h]    <= ds_resp_data;
                    resp_int_r[h]   <= 32'd0;
                    resp_flags_r[h] <= ds_resp_fflags;
                    resp_tag_r[h]   <= ds_resp_tag[5:0];
                end
            end
        end
    end
endmodule
`endif
