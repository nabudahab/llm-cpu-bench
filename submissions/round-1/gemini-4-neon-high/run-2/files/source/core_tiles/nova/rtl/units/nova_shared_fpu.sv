`ifndef NOVA_SHARED_FPU_SV
`define NOVA_SHARED_FPU_SV
`include "nova_pkg.vh"

// Shared round-robin arbiter around a single nova_fpu for secondary tiles.
// All client request and response boundaries are registered so sharing adds
// zero combinational cross-tile delay.
//
// Packed request [233:0]:
//   [233]     req_valid
//   [232:228] req_op      (nova_fpu_op_t)
//   [227]     req_double
//   [226:224] req_rm
//   [223:160] req_rs1_fp
//   [159:96]  req_rs2_fp
//   [95:32]   req_rs3_fp
//   [31:0]    req_rs1_int
//
// Packed response [102:0]:
//   [102]     req_grant
//   [101]     resp_valid
//   [100:37]  resp_fp
//   [36:5]    resp_int
//   [4:0]     resp_fflags
module nova_shared_fpu #(
    parameter int NUM_CLIENTS = 1
) (
    input  logic                          clk,
    input  logic                          n_rst,
    input  logic [NUM_CLIENTS-1:0][233:0] client_req,
    output logic [NUM_CLIENTS-1:0][102:0] client_resp
);
    import nova_pkg::*;

    localparam int CID_W = (NUM_CLIENTS > 1) ? $clog2(NUM_CLIENTS) : 1;

    typedef enum logic {
        SFPU_IDLE = 1'b0,
        SFPU_WAIT = 1'b1
    } sfpu_state_t;

    sfpu_state_t      state;
    logic [CID_W-1:0] rr_ptr;
    logic [CID_W-1:0] owner_r;

    logic             fpu_req_v;
    nova_fpu_op_t     fpu_op_r;
    logic             fpu_dbl_r;
    logic [2:0]       fpu_rm_r;
    logic [63:0]      fpu_rs1_fp_r;
    logic [63:0]      fpu_rs2_fp_r;
    logic [63:0]      fpu_rs3_fp_r;
    logic [31:0]      fpu_rs1_int_r;

    logic [NUM_CLIENTS-1:0] grant_r;
    logic [NUM_CLIENTS-1:0] resp_v_r;
    logic [63:0]            resp_fp_r;
    logic [31:0]            resp_int_r;
    logic [4:0]             resp_ff_r;

    logic        fpu_ds_busy;
    logic        fpu_misc_v, fpu_cvt_v, fpu_fma_v, fpu_ds_v;
    logic [5:0]  fpu_misc_t, fpu_cvt_t, fpu_fma_t, fpu_ds_t;
    logic [63:0] fpu_misc_fp, fpu_cvt_fp, fpu_fma_fp, fpu_ds_fp;
    logic [31:0] fpu_misc_int, fpu_cvt_int;
    logic [4:0]  fpu_misc_ff, fpu_cvt_ff, fpu_fma_ff, fpu_ds_ff;

    nova_fpu #(.TAG_W(6)) u_fpu (
        .clk(clk),
        .n_rst(n_rst),
        .flush(1'b0),
        .req_valid(fpu_req_v),
        .req_tag(6'd1),
        .req_op(fpu_op_r),
        .req_double(fpu_dbl_r),
        .req_rm(fpu_rm_r),
        .req_rs1_fp(fpu_rs1_fp_r),
        .req_rs2_fp(fpu_rs2_fp_r),
        .req_rs3_fp(fpu_rs3_fp_r),
        .req_rs1_int(fpu_rs1_int_r),
        .divsqrt_busy(fpu_ds_busy),
        .misc_valid(fpu_misc_v),
        .misc_tag(fpu_misc_t),
        .misc_fp_res(fpu_misc_fp),
        .misc_int_res(fpu_misc_int),
        .misc_fflags(fpu_misc_ff),
        .cvt_valid(fpu_cvt_v),
        .cvt_tag(fpu_cvt_t),
        .cvt_fp_res(fpu_cvt_fp),
        .cvt_int_res(fpu_cvt_int),
        .cvt_fflags(fpu_cvt_ff),
        .fma_valid(fpu_fma_v),
        .fma_tag(fpu_fma_t),
        .fma_fp_res(fpu_fma_fp),
        .fma_fflags(fpu_fma_ff),
        .ds_valid(fpu_ds_v),
        .ds_tag(fpu_ds_t),
        .ds_fp_res(fpu_ds_fp),
        .ds_fflags(fpu_ds_ff)
    );

    logic        fpu_any_done;
    logic [63:0] fpu_done_fp;
    logic [31:0] fpu_done_int;
    logic [4:0]  fpu_done_ff;

    always_comb begin
        fpu_any_done = fpu_misc_v || fpu_cvt_v || fpu_fma_v || fpu_ds_v;
        if (fpu_misc_v) begin
            fpu_done_fp  = fpu_misc_fp;
            fpu_done_int = fpu_misc_int;
            fpu_done_ff  = fpu_misc_ff;
        end
        else if (fpu_cvt_v) begin
            fpu_done_fp  = fpu_cvt_fp;
            fpu_done_int = fpu_cvt_int;
            fpu_done_ff  = fpu_cvt_ff;
        end
        else if (fpu_fma_v) begin
            fpu_done_fp  = fpu_fma_fp;
            fpu_done_int = 32'd0;
            fpu_done_ff  = fpu_fma_ff;
        end
        else begin
            fpu_done_fp  = fpu_ds_fp;
            fpu_done_int = 32'd0;
            fpu_done_ff  = fpu_ds_ff;
        end
    end

    logic             arb_found;
    logic [CID_W-1:0] arb_sel;
    always_comb begin
        arb_found = 1'b0;
        arb_sel   = '0;
        for (int i = 0; i < NUM_CLIENTS; i++) begin
            int idx;
            idx = (int'(rr_ptr) + i) % NUM_CLIENTS;
            if (!arb_found && client_req[idx][233]) begin
                arb_found = 1'b1;
                arb_sel   = CID_W'(idx);
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state         <= SFPU_IDLE;
            rr_ptr        <= '0;
            owner_r       <= '0;
            fpu_req_v     <= 1'b0;
            fpu_op_r      <= NFPU_NONE;
            fpu_dbl_r     <= 1'b0;
            fpu_rm_r      <= 3'd0;
            fpu_rs1_fp_r  <= 64'd0;
            fpu_rs2_fp_r  <= 64'd0;
            fpu_rs3_fp_r  <= 64'd0;
            fpu_rs1_int_r <= 32'd0;
            grant_r       <= '0;
            resp_v_r      <= '0;
            resp_fp_r     <= 64'd0;
            resp_int_r    <= 32'd0;
            resp_ff_r     <= 5'd0;
        end
        else begin
            fpu_req_v <= 1'b0;
            grant_r   <= '0;
            resp_v_r  <= '0;

            case (state)
                SFPU_IDLE: begin
                    if (arb_found && !fpu_ds_busy) begin
                        owner_r        <= arb_sel;
                        rr_ptr         <= (int'(arb_sel) == NUM_CLIENTS - 1) ? '0 : (arb_sel + CID_W'(1));
                        fpu_req_v      <= 1'b1;
                        fpu_op_r       <= nova_fpu_op_t'(client_req[arb_sel][232:228]);
                        fpu_dbl_r      <= client_req[arb_sel][227];
                        fpu_rm_r       <= client_req[arb_sel][226:224];
                        fpu_rs1_fp_r   <= client_req[arb_sel][223:160];
                        fpu_rs2_fp_r   <= client_req[arb_sel][159:96];
                        fpu_rs3_fp_r   <= client_req[arb_sel][95:32];
                        fpu_rs1_int_r  <= client_req[arb_sel][31:0];
                        grant_r[arb_sel] <= 1'b1;
                        state          <= SFPU_WAIT;
                    end
                end

                SFPU_WAIT: begin
                    if (fpu_any_done) begin
                        resp_v_r[owner_r] <= 1'b1;
                        resp_fp_r         <= fpu_done_fp;
                        resp_int_r        <= fpu_done_int;
                        resp_ff_r         <= fpu_done_ff;
                        state             <= SFPU_IDLE;
                    end
                end

                default: begin
                    state <= SFPU_IDLE;
                end
            endcase
        end
    end

    for (genvar c = 0; c < NUM_CLIENTS; c++) begin : gen_resp
        assign client_resp[c] = {grant_r[c], resp_v_r[c], resp_fp_r, resp_int_r, resp_ff_r};
    end
endmodule
`endif
