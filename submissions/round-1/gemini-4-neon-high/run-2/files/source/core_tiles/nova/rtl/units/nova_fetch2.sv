`ifndef NOVA_FETCH2_SV
`define NOVA_FETCH2_SV
`include "riscv_pkg.vh"
`include "nova_icache_if.vh"

// 2-wide instruction fetch unit with F0 BTB/GShare/RAS branch prediction,
// 2x64-bit line buffer (zero-stall RVC straddling), and 8-entry Fetch Queue.
// Supplies up to 2 aligned 16/32-bit instructions per cycle to Decode/Rename.
module nova_fetch2 #(
    parameter logic [31:0] PC_INIT     = 32'd0,
    parameter int          BTB_INDEX_W = 8,
    parameter int          PHT_INDEX_W = 10,
    parameter int          RAS_DEPTH   = 8
) (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        frontend_hold,

    nova_icache_if.hart icache,

    // Redirect from backend (branch mispredict, trap, MRET, FENCE.I, WFI wake)
    input  logic        redirect_valid,
    input  logic [31:0] redirect_pc,
    input  logic        redirect_fence_i,
    input  logic [11:0] redirect_ghr,
    input  logic [2:0]  redirect_ras_tos,
    input  logic        redirect_is_call,
    input  logic        redirect_is_ret,
    input  logic [30:0] redirect_call_ret_pc,

    // Branch resolution training update for F0 predictor
    input  logic        bpu_upd_valid,
    input  logic [31:0] bpu_upd_pc,
    input  logic [31:0] bpu_upd_target,
    input  logic        bpu_upd_taken,
    input  logic        bpu_upd_is_cond,
    input  logic        bpu_upd_is_call,
    input  logic        bpu_upd_is_ret,
    input  logic        bpu_upd_is_comp,
    input  logic [11:0] bpu_upd_ghr,

    // Up to 2 instructions presented to Decode/Rename
    output logic        out0_valid,
    output logic [31:0] out0_pc,
    output logic [31:0] out0_seq_pc,
    output logic [31:0] out0_raw_instr,
    output logic        out0_is_comp,
    output logic        out0_fault,
    output logic [31:0] out0_fault_mtval,
    output logic        out0_pred_taken,
    output logic [31:0] out0_pred_target,
    output logic [11:0] out0_pred_ghr,
    output logic [2:0]  out0_pred_ras_tos,

    output logic        out1_valid,
    output logic [31:0] out1_pc,
    output logic [31:0] out1_seq_pc,
    output logic [31:0] out1_raw_instr,
    output logic        out1_is_comp,
    output logic        out1_fault,
    output logic [31:0] out1_fault_mtval,
    output logic        out1_pred_taken,
    output logic [31:0] out1_pred_target,
    output logic [11:0] out1_pred_ghr,
    output logic [2:0]  out1_pred_ras_tos,

    // Pop count accepted by Decode/Rename (0, 1, or 2)
    input  logic [1:0]  pop_count
);
    import riscv_pkg::*;

    // =========================================================================
    // F0 Branch Predictor
    // =========================================================================
    logic        f0_pred_taken_raw;
    logic [31:0] f0_pred_target;
    logic [1:0]  f0_pred_br_off;
    logic        f0_pred_straddle;
    logic [11:0] f0_pred_ghr;
    logic [2:0]  f0_pred_ras_tos;

    logic [31:0] f_req_pc;
    logic        issue_fire;
    logic        suppress_bpu_once;
    logic        phantom_straddle;

    // Suppress F0 redirect on 32-bit straddling branches at hw3 or immediately after phantom recovery.
    logic f0_pred_take;
    assign f0_pred_take = f0_pred_taken_raw && !f0_pred_straddle && !suppress_bpu_once;

    nova_bpu_f0 #(
        .BTB_INDEX_W(BTB_INDEX_W),
        .PHT_INDEX_W(PHT_INDEX_W),
        .RAS_DEPTH(RAS_DEPTH)
    ) u_bpu (
        .clk(clk),
        .n_rst(n_rst),
        .btb_invalidate(redirect_valid && redirect_fence_i),
        .lookup_valid(icache.req_valid),
        .lookup_pc(f_req_pc),
        .pred_taken(f0_pred_taken_raw),
        .pred_target(f0_pred_target),
        .pred_br_off(f0_pred_br_off),
        .pred_straddle(f0_pred_straddle),
        .pred_ghr(f0_pred_ghr),
        .pred_ras_tos(f0_pred_ras_tos),
        .spec_advance(issue_fire && !f0_pred_straddle),
        .restore_valid(redirect_valid),
        .restore_ghr(redirect_ghr),
        .restore_ras_tos(redirect_ras_tos),
        .restore_is_call(redirect_is_call),
        .restore_is_ret(redirect_is_ret),
        .restore_call_ret_pc(redirect_call_ret_pc),
        .upd_valid(bpu_upd_valid),
        .upd_pc(bpu_upd_pc),
        .upd_target(bpu_upd_target),
        .upd_taken(bpu_upd_taken),
        .upd_is_cond(bpu_upd_is_cond),
        .upd_is_call(bpu_upd_is_call),
        .upd_is_ret(bpu_upd_is_ret),
        .upd_is_comp(bpu_upd_is_comp),
        .upd_ghr(bpu_upd_ghr)
    );

    // =========================================================================
    // 2-Entry 64-Bit Line Buffer + F0->F1 In-Flight Prediction Metadata
    // =========================================================================
    typedef struct packed {
        logic        valid;
        logic [31:0] addr;        // 8-byte aligned beat address
        logic [63:0] data;
        logic        fault;
        logic        pred_taken;
        logic [1:0]  pred_br_off;
        logic [31:0] pred_target;
        logic [11:0] pred_ghr;
        logic [2:0]  pred_ras_tos;
    } lbuf_entry_t;

    lbuf_entry_t lbuf [2];

    logic        f_inflight;
    logic        f_drop_resp;
    logic        f1_pred_taken;
    logic [1:0]  f1_pred_br_off;
    logic [31:0] f1_pred_target;
    logic [11:0] f1_pred_ghr;
    logic [2:0]  f1_pred_ras_tos;
    logic [31:0] f_read_pc;

    logic [1:0] lbuf_count;
    assign lbuf_count = {1'b0, lbuf[0].valid} + {1'b0, lbuf[1].valid};

    logic resp_arriving;
    logic resp_usable;
    assign resp_arriving = icache.resp_valid || icache.resp_fault;
    assign resp_usable   = resp_arriving && !f_drop_resp && !redirect_valid;

    logic [1:0] pending_slots;
    assign pending_slots    = lbuf_count + {1'b0, f_inflight};
    // Pure-FF I-cache request (never gated by redirect_valid; concurrent fire is caught by f_drop_resp).
    assign icache.req_valid = !frontend_hold && !f_drop_resp && (pending_slots < 2'd2);
    assign icache.req_addr  = {f_req_pc[31:3], 3'b000};
    assign issue_fire       = icache.req_valid && icache.req_ready;

    // =========================================================================
    // 8-Entry Fetch Queue (FQ)
    // =========================================================================
    typedef struct packed {
        logic [31:0] pc;
        logic [31:0] seq_pc;
        logic [31:0] raw_instr;
        logic        is_comp;
        logic        fault;
        logic [31:0] fault_mtval;
        logic        pred_taken;
        logic [31:0] pred_target;
        logic [11:0] pred_ghr;
        logic [2:0]  pred_ras_tos;
    } fq_entry_t;

    localparam int FQ_DEPTH = 4;
    localparam int FQ_PTR_W = 2;

    fq_entry_t fq [0:FQ_DEPTH-1];
    logic [FQ_PTR_W-1:0] fq_head;
    logic [FQ_PTR_W-1:0] fq_tail;
    logic [FQ_PTR_W:0]   fq_count;

    // Extract up to 2 instructions from lbuf[0] (and lbuf[1] for sequential straddle).
    logic [15:0] hw [0:4];
    assign hw[0] = lbuf[0].data[15:0];
    assign hw[1] = lbuf[0].data[31:16];
    assign hw[2] = lbuf[0].data[47:32];
    assign hw[3] = lbuf[0].data[63:48];
    assign hw[4] = lbuf[1].data[15:0];

    logic [1:0]  off0;
    logic        s0_valid;
    fq_entry_t   s0_entry;
    logic        s0_pops_lbuf0;
    logic [31:0] s0_next_pc;

    logic        s1_valid;
    fq_entry_t   s1_entry;
    logic        s1_pops_lbuf0;
    logic [31:0] s1_next_pc;

    assign off0 = f_read_pc[2:1];

    always_comb begin
        logic [15:0] h0, h1;
        logic        c0, str0, br0;
        logic [1:0]  off1;
        logic [15:0] k0, k1;
        logic        c1, str1, br1;
        logic [31:0] pc1;

        s0_valid      = 1'b0;
        s0_entry      = '0;
        s0_pops_lbuf0 = 1'b0;
        s0_next_pc    = f_read_pc;

        s1_valid         = 1'b0;
        s1_entry         = '0;
        s1_pops_lbuf0    = 1'b0;
        s1_next_pc       = f_read_pc;
        phantom_straddle = 1'b0;
        br0              = 1'b0;
        pc1              = 32'd0;
        off1             = 2'd0;
        k0               = 16'd0;
        k1               = 16'd0;
        c1               = 1'b0;
        str1             = 1'b0;
        br1              = 1'b0;

        h0   = hw[off0];
        h1   = hw[{1'b0, off0} + 3'd1];
        c0   = (h0[1:0] != 2'b11);
        str0 = !c0 && (off0 == 2'd3);

        // Slot 0 extraction (independent of redirect_valid so flush never gates FQ payload muxes).
        if (lbuf[0].valid && !frontend_hold) begin
            if (lbuf[0].fault) begin
                s0_valid             = 1'b1;
                s0_entry.pc          = f_read_pc;
                s0_entry.seq_pc      = f_read_pc + 32'd4;
                s0_entry.fault       = 1'b1;
                s0_entry.fault_mtval = f_read_pc;
                s0_pops_lbuf0        = 1'b1;
                s0_next_pc           = lbuf[0].pred_taken ? lbuf[0].pred_target : ({lbuf[0].addr[31:3] + 29'd1, 3'b000});
            end
            else if (c0) begin
                br0                   = lbuf[0].pred_taken && (off0 == lbuf[0].pred_br_off);
                s0_valid              = 1'b1;
                s0_entry.pc           = f_read_pc;
                s0_entry.seq_pc       = f_read_pc + 32'd2;
                s0_entry.raw_instr    = {16'd0, h0};
                s0_entry.is_comp      = 1'b1;
                s0_entry.pred_taken   = br0;
                s0_entry.pred_target  = br0 ? lbuf[0].pred_target : (f_read_pc + 32'd2);
                s0_entry.pred_ghr     = lbuf[0].pred_ghr;
                s0_entry.pred_ras_tos = lbuf[0].pred_ras_tos;
                if (br0) begin
                    s0_pops_lbuf0 = 1'b1;
                    s0_next_pc    = lbuf[0].pred_target;
                end
                else if (off0 == 2'd3) begin
                    s0_pops_lbuf0 = 1'b1;
                    s0_next_pc    = f_read_pc + 32'd2;
                end
                else begin
                    s0_pops_lbuf0 = 1'b0;
                    s0_next_pc    = f_read_pc + 32'd2;
                end
            end
            else if (!str0) begin
                // 32-bit instruction wholly inside lbuf[0] (covers off0 and off0+1).
                br0                   = lbuf[0].pred_taken &&
                                        ((off0 == lbuf[0].pred_br_off) ||
                                         ((off0 + 2'd1) == lbuf[0].pred_br_off));
                s0_valid              = 1'b1;
                s0_entry.pc           = f_read_pc;
                s0_entry.seq_pc       = f_read_pc + 32'd4;
                s0_entry.raw_instr    = {h1, h0};
                s0_entry.is_comp      = 1'b0;
                s0_entry.pred_taken   = br0;
                s0_entry.pred_target  = br0 ? lbuf[0].pred_target : (f_read_pc + 32'd4);
                s0_entry.pred_ghr     = lbuf[0].pred_ghr;
                s0_entry.pred_ras_tos = lbuf[0].pred_ras_tos;
                if (br0) begin
                    s0_pops_lbuf0 = 1'b1;
                    s0_next_pc    = lbuf[0].pred_target;
                end
                else if (off0 == 2'd2) begin
                    s0_pops_lbuf0 = 1'b1;
                    s0_next_pc    = f_read_pc + 32'd4;
                end
                else begin
                    s0_pops_lbuf0 = 1'b0;
                    s0_next_pc    = f_read_pc + 32'd4;
                end
            end
            else if (lbuf[0].pred_taken) begin
                // BTB alias predicted a 16-bit branch at hw3, but hw3 starts a 32-bit instruction.
                // Re-fetch lbuf[0]+8 sequentially without BTB redirect.
                phantom_straddle = 1'b1;
            end
            else if (lbuf[1].valid) begin
                // 32-bit instruction straddling lbuf[0][63:48] and lbuf[1][15:0].
                // Note: F0 never redirects on straddle (br_off==3 && !is_comp), so lbuf[1] is sequential.
                s0_valid              = 1'b1;
                s0_entry.pc           = f_read_pc;
                s0_entry.seq_pc       = f_read_pc + 32'd4;
                s0_entry.pred_taken   = 1'b0;
                s0_entry.pred_target  = f_read_pc + 32'd4;
                s0_entry.pred_ghr     = lbuf[0].pred_ghr;
                s0_entry.pred_ras_tos = lbuf[0].pred_ras_tos;
                s0_pops_lbuf0         = 1'b1;
                s0_next_pc            = f_read_pc + 32'd4;
                if (lbuf[1].fault) begin
                    s0_entry.fault       = 1'b1;
                    s0_entry.fault_mtval = f_read_pc + 32'd2;
                end
                else begin
                    s0_entry.raw_instr = {h1, h0};
                    s0_entry.is_comp   = 1'b0;
                end
            end
        end

        // Slot 1 extraction (only if Slot 0 stayed inside lbuf[0] and was not faulting/taken)
        if (s0_valid && !s0_pops_lbuf0 && !s0_entry.fault && !s0_entry.pred_taken) begin
            pc1  = s0_next_pc;
            off1 = pc1[2:1];
            k0   = hw[off1];
            k1   = hw[{1'b0, off1} + 3'd1];
            c1   = (k0[1:0] != 2'b11);
            str1 = !c1 && (off1 == 2'd3);

            if (c1) begin
                br1                   = lbuf[0].pred_taken && (off1 == lbuf[0].pred_br_off);
                s1_valid              = 1'b1;
                s1_entry.pc           = pc1;
                s1_entry.seq_pc       = pc1 + 32'd2;
                s1_entry.raw_instr    = {16'd0, k0};
                s1_entry.is_comp      = 1'b1;
                s1_entry.pred_taken   = br1;
                s1_entry.pred_target  = br1 ? lbuf[0].pred_target : (pc1 + 32'd2);
                s1_entry.pred_ghr     = lbuf[0].pred_ghr;
                s1_entry.pred_ras_tos = lbuf[0].pred_ras_tos;
                if (br1) begin
                    s1_pops_lbuf0 = 1'b1;
                    s1_next_pc    = lbuf[0].pred_target;
                end
                else if (off1 == 2'd3) begin
                    s1_pops_lbuf0 = 1'b1;
                    s1_next_pc    = pc1 + 32'd2;
                end
                else begin
                    s1_pops_lbuf0 = 1'b0;
                    s1_next_pc    = pc1 + 32'd2;
                end
            end
            else if (!str1) begin
                br1                   = lbuf[0].pred_taken &&
                                        ((off1 == lbuf[0].pred_br_off) ||
                                         ((off1 + 2'd1) == lbuf[0].pred_br_off));
                s1_valid              = 1'b1;
                s1_entry.pc           = pc1;
                s1_entry.seq_pc       = pc1 + 32'd4;
                s1_entry.raw_instr    = {k1, k0};
                s1_entry.is_comp      = 1'b0;
                s1_entry.pred_taken   = br1;
                s1_entry.pred_target  = br1 ? lbuf[0].pred_target : (pc1 + 32'd4);
                s1_entry.pred_ghr     = lbuf[0].pred_ghr;
                s1_entry.pred_ras_tos = lbuf[0].pred_ras_tos;
                if (br1) begin
                    s1_pops_lbuf0 = 1'b1;
                    s1_next_pc    = lbuf[0].pred_target;
                end
                else if (off1 == 2'd2) begin
                    s1_pops_lbuf0 = 1'b1;
                    s1_next_pc    = pc1 + 32'd4;
                end
                else begin
                    s1_pops_lbuf0 = 1'b0;
                    s1_next_pc    = pc1 + 32'd4;
                end
            end
            else if (lbuf[1].valid && !lbuf[0].pred_taken) begin
                s1_valid              = 1'b1;
                s1_entry.pc           = pc1;
                s1_entry.seq_pc       = pc1 + 32'd4;
                s1_entry.pred_taken   = 1'b0;
                s1_entry.pred_target  = pc1 + 32'd4;
                s1_entry.pred_ghr     = lbuf[0].pred_ghr;
                s1_entry.pred_ras_tos = lbuf[0].pred_ras_tos;
                s1_pops_lbuf0         = 1'b1;
                s1_next_pc            = pc1 + 32'd4;
                if (lbuf[1].fault) begin
                    s1_entry.fault       = 1'b1;
                    s1_entry.fault_mtval = pc1 + 32'd2;
                end
                else begin
                    s1_entry.raw_instr = {k1, k0};
                    s1_entry.is_comp   = 1'b0;
                end
            end
        end
    end

    // How many extracted instructions can be pushed into FQ this cycle (0, 1, or 2)?
    logic [FQ_PTR_W:0] fq_free;
    logic [1:0]        push_count;
    logic              pop_lbuf0;
    logic [31:0]       next_read_pc;

    assign fq_free = (FQ_PTR_W + 1)'(FQ_DEPTH) - fq_count;
    always_comb begin
        if (s0_valid && s1_valid && (fq_free >= (FQ_PTR_W + 1)'(2))) begin
            push_count   = 2'd2;
            pop_lbuf0    = s1_pops_lbuf0;
            next_read_pc = s1_next_pc;
        end
        else if (s0_valid && (fq_free >= (FQ_PTR_W + 1)'(1))) begin
            push_count   = 2'd1;
            pop_lbuf0    = s0_pops_lbuf0;
            next_read_pc = s0_next_pc;
        end
        else begin
            push_count   = 2'd0;
            pop_lbuf0    = 1'b0;
            next_read_pc = f_read_pc;
        end
    end

    // Expose head and head+1 of Fetch Queue.
    fq_entry_t fq_e0;
    fq_entry_t fq_e1;
    assign fq_e0 = fq[fq_head];
    assign fq_e1 = fq[fq_head + FQ_PTR_W'(1)];

    assign out0_valid        = (fq_count >= (FQ_PTR_W + 1)'(1)) && !redirect_valid;
    assign out0_pc           = fq_e0.pc;
    assign out0_seq_pc       = fq_e0.seq_pc;
    assign out0_raw_instr    = fq_e0.raw_instr;
    assign out0_is_comp      = fq_e0.is_comp;
    assign out0_fault        = fq_e0.fault;
    assign out0_fault_mtval  = fq_e0.fault_mtval;
    assign out0_pred_taken   = fq_e0.pred_taken;
    assign out0_pred_target  = fq_e0.pred_target;
    assign out0_pred_ghr     = fq_e0.pred_ghr;
    assign out0_pred_ras_tos = fq_e0.pred_ras_tos;

    assign out1_valid        = (fq_count >= (FQ_PTR_W + 1)'(2)) && !redirect_valid;
    assign out1_pc           = fq_e1.pc;
    assign out1_seq_pc       = fq_e1.seq_pc;
    assign out1_raw_instr    = fq_e1.raw_instr;
    assign out1_is_comp      = fq_e1.is_comp;
    assign out1_fault        = fq_e1.fault;
    assign out1_fault_mtval  = fq_e1.fault_mtval;
    assign out1_pred_taken   = fq_e1.pred_taken;
    assign out1_pred_target  = fq_e1.pred_target;
    assign out1_pred_ghr     = fq_e1.pred_ghr;
    assign out1_pred_ras_tos = fq_e1.pred_ras_tos;

    // =========================================================================
    // Sequential Updates: Fetch Engine, Line Buffer, and Fetch Queue
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f_req_pc        <= PC_INIT;
            f_read_pc       <= PC_INIT;
            f_inflight        <= 1'b0;
            f_drop_resp       <= 1'b0;
            suppress_bpu_once <= 1'b0;
            f1_pred_taken   <= 1'b0;
            f1_pred_br_off  <= 2'd0;
            f1_pred_target  <= 32'd0;
            f1_pred_ghr     <= 12'd0;
            f1_pred_ras_tos <= 3'd0;
            lbuf[0]         <= '0;
            lbuf[1]         <= '0;
            fq_head         <= '0;
            fq_tail         <= '0;
            fq_count        <= '0;
        end
        else if (redirect_valid) begin
            f_req_pc          <= redirect_pc;
            f_read_pc         <= redirect_pc;
            suppress_bpu_once <= 1'b0;
            lbuf[0].valid     <= 1'b0;
            lbuf[1].valid     <= 1'b0;
            fq_head           <= '0;
            fq_tail           <= '0;
            fq_count          <= '0;
            if (redirect_fence_i) begin
                f_inflight  <= 1'b0;
                f_drop_resp <= 1'b0;
            end
            else if ((f_inflight && !resp_arriving) || issue_fire) begin
                f_inflight  <= 1'b1;
                f_drop_resp <= 1'b1;
            end
            else begin
                f_inflight  <= 1'b0;
                f_drop_resp <= 1'b0;
            end
        end
        else if (phantom_straddle) begin
            // Clear lbuf[0].pred_taken, drop mis-redirected lbuf[1], and fetch sequential lbuf[0]+8.
            lbuf[0].pred_taken <= 1'b0;
            lbuf[1].valid      <= 1'b0;
            f_req_pc           <= {lbuf[0].addr[31:3] + 29'd1, 3'b000};
            suppress_bpu_once  <= 1'b1;
            if (f_inflight && !resp_arriving) begin
                f_drop_resp <= 1'b1;
            end
            else begin
                f_inflight  <= 1'b0;
                f_drop_resp <= 1'b0;
            end
            // Still drain FQ pops from backend!
            fq_head  <= fq_head + FQ_PTR_W'(pop_count);
            fq_count <= fq_count - (FQ_PTR_W + 1)'(pop_count);
        end
        else begin
            lbuf_entry_t arriving_entry;
            arriving_entry.valid        = 1'b1;
            arriving_entry.addr         = icache.resp_addr;
            arriving_entry.data         = icache.resp_data;
            arriving_entry.fault        = icache.resp_fault;
            arriving_entry.pred_taken   = f1_pred_taken;
            arriving_entry.pred_br_off  = f1_pred_br_off;
            arriving_entry.pred_target  = f1_pred_target;
            arriving_entry.pred_ghr     = f1_pred_ghr;
            arriving_entry.pred_ras_tos = f1_pred_ras_tos;

            if (resp_arriving) begin
                f_drop_resp <= 1'b0;
                f_inflight  <= issue_fire;
            end
            else if (issue_fire) begin
                f_inflight <= 1'b1;
            end

            if (issue_fire) begin
                suppress_bpu_once <= 1'b0;
                f1_pred_taken     <= f0_pred_take;
                f1_pred_br_off  <= f0_pred_br_off;
                f1_pred_target  <= f0_pred_target;
                f1_pred_ghr     <= f0_pred_ghr;
                f1_pred_ras_tos <= f0_pred_ras_tos;
                if (f0_pred_take) begin
                    f_req_pc <= f0_pred_target;
                end
                else begin
                    f_req_pc <= {f_req_pc[31:3] + 29'd1, 3'b000};
                end
            end

            if (push_count != 2'd0) begin
                f_read_pc <= next_read_pc;
            end

            // Line buffer shift/push
            if (pop_lbuf0) begin
                if (lbuf[1].valid) begin
                    lbuf[0] <= lbuf[1];
                    if (resp_usable) begin
                        lbuf[1] <= arriving_entry;
                    end
                    else begin
                        lbuf[1].valid <= 1'b0;
                    end
                end
                else if (resp_usable) begin
                    lbuf[0]       <= arriving_entry;
                    lbuf[1].valid <= 1'b0;
                end
                else begin
                    lbuf[0].valid <= 1'b0;
                    lbuf[1].valid <= 1'b0;
                end
            end
            else if (resp_usable) begin
                if (!lbuf[0].valid) begin
                    lbuf[0] <= arriving_entry;
                end
                else if (!lbuf[1].valid) begin
                    lbuf[1] <= arriving_entry;
                end
            end

            // Fetch Queue pointer updates (payload writes live in a separate block without redirect_valid).
            fq_tail  <= fq_tail + FQ_PTR_W'(push_count);
            fq_head  <= fq_head + FQ_PTR_W'(pop_count);
            fq_count <= fq_count + (FQ_PTR_W + 1)'(push_count) - (FQ_PTR_W + 1)'(pop_count);
        end
    end

    // Separate FQ payload storage so redirect_valid (full_flush) never gates FQ entry data or CEs.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 0; i < FQ_DEPTH; i++) begin
                fq[i] <= '0;
            end
        end
        else if (!phantom_straddle) begin
            if (push_count >= 2'd1) begin
                fq[fq_tail] <= s0_entry;
            end
            if (push_count == 2'd2) begin
                fq[fq_tail + FQ_PTR_W'(1)] <= s1_entry;
            end
        end
    end
endmodule
`endif
