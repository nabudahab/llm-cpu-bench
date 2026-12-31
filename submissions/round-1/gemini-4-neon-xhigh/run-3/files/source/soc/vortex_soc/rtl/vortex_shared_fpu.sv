`include "vortex_pkg.vh"
`include "vortex_bus_if.vh"

// Cluster-shared pipelined FPU serving all harts over vortex_fpu_if.
// When clients[0].req_direct is 1 (Vortex-O Hart 0), client 0 gets a direct
// zero-latency priority path into CVT, FMA32, FMA64 and DIVSQRT, while scalar
// workers (clients[1..N-1]) queue through a 1-entry registered skid buffer
// (`in_valid_r`) and launch whenever the target sub-unit and worker output slot
// (`sched_r`) are free. A single 5:1 worker output mux + 101-bit broadcast
// response register serves all worker clients, with a 1-entry DIVSQRT skid
// register if worker DIVSQRT completes on the same cycle as a pipelined op.
module vortex_shared_fpu #(
    parameter int NUM_CLIENTS = 1,
    localparam int CID_W      = (NUM_CLIENTS > 1) ? $clog2(NUM_CLIENTS) : 1
) (
    input  logic        clk,
    input  logic        n_rst,
    vortex_fpu_if.fpu   clients [NUM_CLIENTS]
);
    import vortex_pkg::*;

    localparam logic [2:0] KIND_CVT     = 3'd0;
    localparam logic [2:0] KIND_FMA32   = 3'd1;
    localparam logic [2:0] KIND_FMA64   = 3'd2;
    localparam logic [2:0] KIND_DIVSQRT = 3'd3;
    localparam logic [2:0] KIND_MISC    = 3'd4;

    logic [NUM_CLIENTS-1:0] c_req_valid;
    logic [2:0]             c_req_kind   [NUM_CLIENTS];
    logic [4:0]             c_req_subop  [NUM_CLIENTS];
    logic [NUM_CLIENTS-1:0] c_req_double;
    logic [2:0]             c_req_rm     [NUM_CLIENTS];
    logic [63:0]            c_req_fs1    [NUM_CLIENTS];
    logic [63:0]            c_req_fs2    [NUM_CLIENTS];
    logic [63:0]            c_req_fs3    [NUM_CLIENTS];
    logic [31:0]            c_req_rs1    [NUM_CLIENTS];

    logic [NUM_CLIENTS-1:0] c_req_ready;
    logic [NUM_CLIENTS-1:0] resp_valid_r;
    logic [63:0]            resp_fp_r;
    logic [31:0]            resp_int_r;
    logic [4:0]             resp_fflags_r;

    // Direct client 0 signals
    logic        h0_direct;
    logic        h0_flush;
    logic        h0_fdiv_resv;
    logic        h0_go_cvt;
    logic        h0_go_f32;
    logic        h0_go_f64;
    logic        h0_go_fdiv;

    // Unit outputs declared early for direct client 0 assignment
    logic        cvt_out_valid;
    logic [63:0] cvt_fp;
    logic [31:0] cvt_int;
    logic [4:0]  cvt_fflags;
    logic        f32_out_valid;
    logic [63:0] f32_fp;
    logic [4:0]  f32_fflags;
    logic        f64_out_valid;
    logic [63:0] f64_fp;
    logic [4:0]  f64_fflags;
    logic        fdiv_busy;
    logic        fdiv_done;
    logic [63:0] fdiv_fp;
    logic [4:0]  fdiv_fflags;

    // Shared DIVSQRT ownership & worker waiting state
    logic             fdiv_active_r;
    logic             fdiv_owner_h0_r;
    logic [CID_W-1:0] fdiv_cid_r;
    logic             fdiv_hold_valid_r;
    logic [63:0]      fdiv_hold_fp_r;
    logic [4:0]       fdiv_hold_fflags_r;
    logic             w_fdiv_want;

    assign h0_direct    = clients[0].req_direct;
    assign h0_flush     = clients[0].req_flush;
    assign h0_fdiv_resv = h0_direct && clients[0].req_fdiv_reserve;
    assign h0_go_cvt    = h0_direct && c_req_valid[0] && (c_req_kind[0] == KIND_CVT);
    assign h0_go_f32    = h0_direct && c_req_valid[0] && (c_req_kind[0] == KIND_FMA32);
    assign h0_go_f64    = h0_direct && c_req_valid[0] && (c_req_kind[0] == KIND_FMA64);
    assign h0_go_fdiv   = h0_direct && c_req_valid[0] && (c_req_kind[0] == KIND_DIVSQRT);

    for (genvar i = 0; i < NUM_CLIENTS; i++) begin : g_io
        assign c_req_valid[i]         = clients[i].req_valid;
        assign c_req_kind[i]          = clients[i].req_kind;
        assign c_req_subop[i]         = clients[i].req_subop;
        assign c_req_double[i]        = clients[i].req_double;
        assign c_req_rm[i]            = clients[i].req_rm;
        assign c_req_fs1[i]           = clients[i].req_fs1;
        assign c_req_fs2[i]           = clients[i].req_fs2;
        assign c_req_fs3[i]           = clients[i].req_fs3;
        assign c_req_rs1[i]           = clients[i].req_rs1;

        assign clients[i].req_ready   = c_req_ready[i];
        assign clients[i].resp_valid  = resp_valid_r[i];
        assign clients[i].resp_fp     = resp_fp_r;
        assign clients[i].resp_int    = resp_int_r;
        assign clients[i].resp_fflags = resp_fflags_r;

        if (i == 0) begin : g_h0_out
            assign clients[0].cvt_fp      = cvt_fp;
            assign clients[0].cvt_int     = cvt_int;
            assign clients[0].cvt_fflags  = cvt_fflags;
            assign clients[0].f32_fp      = f32_fp;
            assign clients[0].f32_fflags  = f32_fflags;
            assign clients[0].f64_fp      = f64_fp;
            assign clients[0].f64_fflags  = f64_fflags;
            assign clients[0].fdiv_busy   = fdiv_active_r || fdiv_busy || w_fdiv_want;
            assign clients[0].fdiv_done   = fdiv_done && fdiv_owner_h0_r;
            assign clients[0].fdiv_fp     = fdiv_fp;
            assign clients[0].fdiv_fflags = fdiv_fflags;
        end
        else begin : g_w_out_tie
            assign clients[i].cvt_fp      = 64'd0;
            assign clients[i].cvt_int     = 32'd0;
            assign clients[i].cvt_fflags  = 5'd0;
            assign clients[i].f32_fp      = 64'd0;
            assign clients[i].f32_fflags  = 5'd0;
            assign clients[i].f64_fp      = 64'd0;
            assign clients[i].f64_fflags  = 5'd0;
            assign clients[i].fdiv_busy   = 1'b0;
            assign clients[i].fdiv_done   = 1'b0;
            assign clients[i].fdiv_fp     = 64'd0;
            assign clients[i].fdiv_fflags = 5'd0;
        end
    end

    // ---- Worker Output-Port Reservation Shift Register ----
    // sched_r[k] == 1 means an already-launched worker pipelined op will claim
    // the broadcast worker output mux k cycles from now (CVT=4, FMA32=6, FMA64=9).
    logic [8:0]       sched_r;
    logic [CID_W-1:0] rr_ptr_r;

    // ---- Registered Worker Skid Buffer ----
    logic             in_valid_r;
    logic [CID_W-1:0] in_cid_r;
    logic [2:0]       in_kind_r;
    logic [4:0]       in_subop_r;
    logic             in_double_r;
    logic [2:0]       in_rm_r;
    logic [63:0]      in_fs1_r;
    logic [63:0]      in_fs2_r;
    logic [63:0]      in_fs3_r;
    logic [31:0]      in_rs1_r;

    // ---- Shared Input Pipeline Stage (isolates tile_0 PRF/wires from FPU internals!) ----
    logic        f0_go_cvt_r;
    logic        f0_go_f32_r;
    logic        f0_go_f64_r;
    logic        f0_go_fdiv_r;
    logic [4:0]  f0_subop_r;
    logic        f0_double_r;
    logic [2:0]  f0_rm_r;
    logic [63:0] f0_fs1_r;
    logic [63:0] f0_fs2_r;
    logic [63:0] f0_fs3_r;
    logic [31:0] f0_rs1_r;

    // ---- Worker Sub-Unit Launch Control (Hart 0 Wins Same-Cycle Conflicts!) ----
    logic h0_any;
    logic w_go_misc;
    logic w_go_cvt;
    logic w_go_f32;
    logic w_go_f64;
    logic w_go_fdiv;
    logic w_launched;
    logic h0_fdiv_flush;

    assign h0_any        = h0_go_cvt || h0_go_f32 || h0_go_f64 || h0_go_fdiv;
    assign h0_fdiv_flush = h0_direct && fdiv_active_r && fdiv_owner_h0_r && h0_flush;
    assign w_fdiv_want   = in_valid_r && (in_kind_r == KIND_DIVSQRT) && !fdiv_hold_valid_r;

    assign w_go_misc = in_valid_r && (in_kind_r == KIND_MISC)    && !fdiv_hold_valid_r && !sched_r[1];
    assign w_go_cvt  = in_valid_r && (in_kind_r == KIND_CVT)     && !fdiv_hold_valid_r && !sched_r[4] && !h0_any;
    assign w_go_f32  = in_valid_r && (in_kind_r == KIND_FMA32)   && !fdiv_hold_valid_r && !sched_r[7] && !h0_any;
    assign w_go_f64  = in_valid_r && (in_kind_r == KIND_FMA64)   && !fdiv_hold_valid_r && !h0_any;
    assign w_go_fdiv = in_valid_r && (in_kind_r == KIND_DIVSQRT) && !fdiv_hold_valid_r &&
                       !fdiv_active_r && !fdiv_busy && !h0_any;
    assign w_launched = w_go_misc || w_go_cvt || w_go_f32 || w_go_f64 || w_go_fdiv;

    // ---- Round-Robin Worker Input Arbiter (Refills Skid Buffer when Free) ----
    logic             grant_valid;
    logic [CID_W-1:0] grant_cid;

    always_comb begin
        int idx;
        idx         = 0;
        grant_valid = 1'b0;
        grant_cid   = '0;
        c_req_ready = '0;

        if (!in_valid_r) begin
            for (int k = 0; k < NUM_CLIENTS; k++) begin
                idx = (int'(rr_ptr_r) + k) % NUM_CLIENTS;
                if (!grant_valid && !(h0_direct && (idx == 0)) && c_req_valid[idx]) begin
                    grant_valid      = 1'b1;
                    grant_cid        = CID_W'(idx);
                    c_req_ready[idx] = 1'b1;
                end
            end
        end
    end

    // ---- Execution Units (2:1 Hart-0 Priority Mux on CVT / FMA32 / FMA64 / DIVSQRT) ----
    logic [63:0] misc_fp;
    logic [31:0] misc_int;
    logic [4:0]  misc_fflags;

    vortex_fpu_misc u_fmisc (
        .op         (fpu_subop_t'(in_subop_r)),
        .fp_double  (in_double_r),
        .fs1        (in_fs1_r),
        .fs2        (in_fs2_r),
        .rs1_int    (in_rs1_r),
        .rs2_int    (in_fs3_r[31:0]),
        .fli_idx    (in_fs3_r[36:32]),
        .fp_result  (misc_fp),
        .int_result (misc_int),
        .fflags     (misc_fflags)
    );

    vortex_fpu_cvt u_fcvt (
        .clk        (clk),
        .n_rst      (n_rst),
        .in_valid   (f0_go_cvt_r),
        .op         (fpu_subop_t'(f0_subop_r)),
        .fp_double  (f0_double_r),
        .rm         (f0_rm_r),
        .fs1        (f0_fs1_r),
        .rs1_int    (f0_rs1_r),
        .out_valid  (cvt_out_valid),
        .fp_result  (cvt_fp),
        .int_result (cvt_int),
        .fflags     (cvt_fflags)
    );

    vortex_fma32 u_fma32 (
        .clk       (clk),
        .n_rst     (n_rst),
        .in_valid  (f0_go_f32_r),
        .op        (fma_op_t'(f0_subop_r[2:0])),
        .rm        (f0_rm_r),
        .fs1       (f0_fs1_r),
        .fs2       (f0_fs2_r),
        .fs3       (f0_fs3_r),
        .out_valid (f32_out_valid),
        .fp_result (f32_fp),
        .fflags    (f32_fflags)
    );

    vortex_fma64 u_fma64 (
        .clk       (clk),
        .n_rst     (n_rst),
        .in_valid  (f0_go_f64_r),
        .op        (fma_op_t'(f0_subop_r[2:0])),
        .rm        (f0_rm_r),
        .fs1       (f0_fs1_r),
        .fs2       (f0_fs2_r),
        .fs3       (f0_fs3_r),
        .out_valid (f64_out_valid),
        .fp_result (f64_fp),
        .fflags    (f64_fflags)
    );

    vortex_fpu_divsqrt u_fdivsqrt (
        .clk       (clk),
        .n_rst     (n_rst),
        .flush     (h0_fdiv_flush),
        .start     (f0_go_fdiv_r && !h0_fdiv_flush),
        .is_sqrt   (f0_subop_r[0]),
        .fp_double (f0_double_r),
        .rm        (f0_rm_r),
        .fs1       (f0_fs1_r),
        .fs2       (f0_fs2_r),
        .busy      (fdiv_busy),
        .done      (fdiv_done),
        .fp_result (fdiv_fp),
        .fflags    (fdiv_fflags)
    );

    // ---- Worker Pipeline Ownership & Client-ID Shift Registers ----
    logic             misc_v_r;
    logic [CID_W-1:0] misc_cid_r;
    logic [63:0]      misc_fp_r;
    logic [31:0]      misc_int_r;
    logic [4:0]       misc_fflags_r;
    logic [3:0]       cvt_is_w_r;
    logic [6:0]       f32_is_w_r;
    logic [8:0]       f64_is_w_r;
    logic [CID_W-1:0] cvt_cid_r [4];
    logic [CID_W-1:0] f32_cid_r [7];
    logic [CID_W-1:0] f64_cid_r [9];

    // ---- Single Shared 5-to-1 Worker Output Mux (u_fmisc registered via misc_*_r!) ----
    logic             misc_w_out;
    logic             cvt_w_out;
    logic             f32_w_out;
    logic             f64_w_out;
    logic             pipe_w_out;
    logic             fdiv_w_done;
    logic             out_valid;
    logic [CID_W-1:0] out_cid;
    logic [63:0]      out_fp;
    logic [31:0]      out_int;
    logic [4:0]       out_fflags;

    assign misc_w_out  = misc_v_r;
    assign cvt_w_out   = cvt_out_valid && cvt_is_w_r[3];
    assign f32_w_out   = f32_out_valid && f32_is_w_r[6];
    assign f64_w_out   = f64_out_valid && f64_is_w_r[8];
    assign pipe_w_out  = misc_w_out || cvt_w_out || f32_w_out || f64_w_out;
    assign fdiv_w_done = fdiv_done && !fdiv_owner_h0_r;

    always_comb begin
        out_valid  = 1'b0;
        out_cid    = '0;
        out_fp     = 64'd0;
        out_int    = 32'd0;
        out_fflags = 5'd0;

        if (misc_w_out) begin
            out_valid  = 1'b1;
            out_cid    = misc_cid_r;
            out_fp     = misc_fp_r;
            out_int    = misc_int_r;
            out_fflags = misc_fflags_r;
        end
        else if (cvt_w_out) begin
            out_valid  = 1'b1;
            out_cid    = cvt_cid_r[3];
            out_fp     = cvt_fp;
            out_int    = cvt_int;
            out_fflags = cvt_fflags;
        end
        else if (f32_w_out) begin
            out_valid  = 1'b1;
            out_cid    = f32_cid_r[6];
            out_fp     = f32_fp;
            out_fflags = f32_fflags;
        end
        else if (f64_w_out) begin
            out_valid  = 1'b1;
            out_cid    = f64_cid_r[8];
            out_fp     = f64_fp;
            out_fflags = f64_fflags;
        end
        else if (fdiv_hold_valid_r) begin
            out_valid  = 1'b1;
            out_cid    = fdiv_cid_r;
            out_fp     = fdiv_hold_fp_r;
            out_fflags = fdiv_hold_fflags_r;
        end
        else if (fdiv_w_done) begin
            out_valid  = 1'b1;
            out_cid    = fdiv_cid_r;
            out_fp     = fdiv_fp;
            out_fflags = fdiv_fflags;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sched_r            <= 9'd0;
            rr_ptr_r           <= '0;
            fdiv_active_r      <= 1'b0;
            fdiv_owner_h0_r    <= 1'b0;
            fdiv_cid_r         <= '0;
            fdiv_hold_valid_r  <= 1'b0;
            fdiv_hold_fp_r     <= 64'd0;
            fdiv_hold_fflags_r <= 5'd0;
            in_valid_r         <= 1'b0;
            in_cid_r           <= '0;
            in_kind_r          <= 3'd0;
            in_subop_r         <= 5'd0;
            in_double_r        <= 1'b0;
            in_rm_r            <= 3'd0;
            in_fs1_r           <= 64'd0;
            in_fs2_r           <= 64'd0;
            in_fs3_r           <= 64'd0;
            in_rs1_r           <= 32'd0;
            f0_go_cvt_r        <= 1'b0;
            f0_go_f32_r        <= 1'b0;
            f0_go_f64_r        <= 1'b0;
            f0_go_fdiv_r       <= 1'b0;
            f0_subop_r         <= 5'd0;
            f0_double_r        <= 1'b0;
            f0_rm_r            <= 3'd0;
            f0_fs1_r           <= 64'd0;
            f0_fs2_r           <= 64'd0;
            f0_fs3_r           <= 64'd0;
            f0_rs1_r           <= 32'd0;
            misc_v_r           <= 1'b0;
            misc_cid_r         <= '0;
            misc_fp_r          <= 64'd0;
            misc_int_r         <= 32'd0;
            misc_fflags_r      <= 5'd0;
            cvt_is_w_r         <= 4'd0;
            f32_is_w_r         <= 7'd0;
            f64_is_w_r         <= 9'd0;
            for (int i = 0; i < 4; i++) begin cvt_cid_r[i] <= '0; end
            for (int i = 0; i < 7; i++) begin f32_cid_r[i] <= '0; end
            for (int i = 0; i < 9; i++) begin f64_cid_r[i] <= '0; end
            resp_valid_r       <= '0;
            resp_fp_r          <= 64'd0;
            resp_int_r         <= 32'd0;
            resp_fflags_r      <= 5'd0;
        end
        else begin
            logic [8:0] next_sched;
            next_sched = {1'b0, sched_r[8:1]};

            if (w_go_misc) begin
                next_sched[0] = 1'b1;
            end
            if (w_go_cvt) begin
                next_sched[3] = 1'b1;
            end
            if (w_go_f32) begin
                next_sched[6] = 1'b1;
            end
            if (w_go_f64) begin
                next_sched[8] = 1'b1;
            end
            sched_r <= next_sched;

            // Registered worker u_fmisc output stage (isolates u_fmisc from 5:1 out_fp mux!)
            misc_v_r      <= w_go_misc;
            misc_cid_r    <= in_cid_r;
            misc_fp_r     <= misc_fp;
            misc_int_r    <= misc_int;
            misc_fflags_r <= misc_fflags;

            // Single shared 2:1 mux -> 1-cycle registered FPU input capture stage
            f0_go_cvt_r  <= h0_go_cvt  || w_go_cvt;
            f0_go_f32_r  <= h0_go_f32  || w_go_f32;
            f0_go_f64_r  <= h0_go_f64  || w_go_f64;
            f0_go_fdiv_r <= (h0_go_fdiv && !h0_fdiv_flush) || w_go_fdiv;
            if (h0_any) begin
                f0_subop_r  <= c_req_subop[0];
                f0_double_r <= c_req_double[0];
                f0_rm_r     <= c_req_rm[0];
                f0_fs1_r    <= c_req_fs1[0];
                f0_fs2_r    <= c_req_fs2[0];
                f0_fs3_r    <= c_req_fs3[0];
                f0_rs1_r    <= c_req_rs1[0];
            end
            else begin
                f0_subop_r  <= in_subop_r;
                f0_double_r <= in_double_r;
                f0_rm_r     <= in_rm_r;
                f0_fs1_r    <= in_fs1_r;
                f0_fs2_r    <= in_fs2_r;
                f0_fs3_r    <= in_fs3_r;
                f0_rs1_r    <= in_rs1_r;
            end

            // Worker skid buffer refill / drain
            if (grant_valid) begin
                in_valid_r  <= 1'b1;
                in_cid_r    <= grant_cid;
                in_kind_r   <= c_req_kind[grant_cid];
                in_subop_r  <= c_req_subop[grant_cid];
                in_double_r <= c_req_double[grant_cid];
                in_rm_r     <= c_req_rm[grant_cid];
                in_fs1_r    <= c_req_fs1[grant_cid];
                in_fs2_r    <= c_req_fs2[grant_cid];
                in_fs3_r    <= c_req_fs3[grant_cid];
                in_rs1_r    <= c_req_rs1[grant_cid];
                rr_ptr_r    <= (int'(grant_cid) == (NUM_CLIENTS - 1)) ? '0 : (grant_cid + CID_W'(1));
            end
            else if (w_launched) begin
                in_valid_r <= 1'b0;
            end

            // Pipeline worker ownership & client-ID tracking
            cvt_is_w_r   <= {cvt_is_w_r[2:0], w_go_cvt};
            cvt_cid_r[0] <= in_cid_r;
            for (int i = 1; i < 4; i++) begin cvt_cid_r[i] <= cvt_cid_r[i - 1]; end

            f32_is_w_r   <= {f32_is_w_r[5:0], w_go_f32};
            f32_cid_r[0] <= in_cid_r;
            for (int i = 1; i < 7; i++) begin f32_cid_r[i] <= f32_cid_r[i - 1]; end

            f64_is_w_r   <= {f64_is_w_r[7:0], w_go_f64};
            f64_cid_r[0] <= in_cid_r;
            for (int i = 1; i < 9; i++) begin f64_cid_r[i] <= f64_cid_r[i - 1]; end

            // Capture fdiv_hold payload directly on 1-bit fdiv_done (decouples 69 FFs from pipe_w_out!)
            if (fdiv_done) begin
                fdiv_hold_fp_r     <= fdiv_fp;
                fdiv_hold_fflags_r <= fdiv_fflags;
            end

            // Shared DIVSQRT ownership, completion & worker skid valid flag
            if (h0_fdiv_flush) begin
                fdiv_active_r   <= 1'b0;
                fdiv_owner_h0_r <= 1'b0;
            end
            else if (h0_go_fdiv) begin
                fdiv_active_r   <= 1'b1;
                fdiv_owner_h0_r <= 1'b1;
            end
            else if (w_go_fdiv) begin
                fdiv_active_r   <= 1'b1;
                fdiv_owner_h0_r <= 1'b0;
                fdiv_cid_r      <= in_cid_r;
            end
            else if (fdiv_done) begin
                if (fdiv_owner_h0_r) begin
                    fdiv_active_r   <= 1'b0;
                    fdiv_owner_h0_r <= 1'b0;
                end
                else if (pipe_w_out) begin
                    fdiv_hold_valid_r <= 1'b1;
                end
                else begin
                    fdiv_active_r <= 1'b0;
                end
            end
            else if (fdiv_hold_valid_r && !pipe_w_out) begin
                fdiv_hold_valid_r <= 1'b0;
                fdiv_active_r     <= 1'b0;
            end

            // Registered shared broadcast response for worker clients
            resp_valid_r <= '0;
            if (out_valid) begin
                resp_valid_r[out_cid] <= 1'b1;
                resp_fp_r             <= out_fp;
                resp_int_r            <= out_int;
                resp_fflags_r         <= out_fflags;
            end
        end
    end
endmodule
