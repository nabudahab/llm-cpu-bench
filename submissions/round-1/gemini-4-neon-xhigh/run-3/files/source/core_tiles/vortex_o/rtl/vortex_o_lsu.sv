`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "trap_causes_pkg.vh"
`include "vortex_pkg.vh"
`include "vortex_o_pkg.vh"

// Vortex-O Out-of-Order Load/Store Unit (8-entry LQ + 8-entry SQ):
//   - 2-wide dispatch allocation into circular LQ / SQ
//   - Out-of-order 1-cycle AGU + independent Store Data capture
//   - Out-of-order speculative RAM Load issue with exact Store-to-Load Forwarding
//     from older uncommitted/committed SQ entries & same-line RVWMO CoRR check
//   - Non-speculative RAM Store commit to vortex_dcache Store Buffer (1 cycle!)
//   - Non-speculative ROB-head execution for LR.W, SC.W, AMO*.W, and uncached MMIO/ROM
//   - 1-cycle checkpoint recovery on branch mispredict (kills speculative LQ/SQ entries)
module vortex_o_lsu (
    input  logic clk,
    input  logic n_rst,

    // Dispatch allocation (slot-aligned: [0]=Slot 0, [1]=Slot 1)
    input  logic [1:0]                   disp_lq_en,
    input  vortex_o_pkg::lq_entry_t      disp_lq_in [2],
    input  logic [1:0]                   disp_sq_en,
    input  vortex_o_pkg::sq_entry_t      disp_sq_in [2],
    output logic [vortex_o_pkg::LQ_W:0]  lq_free_cnt,
    output logic [vortex_o_pkg::SQ_W:0]  sq_free_cnt,
    output logic                         lq_free_ge1,
    output logic                         lq_free_ge2,
    output logic                         sq_free_ge1,
    output logic                         sq_free_ge2,
    output logic [vortex_o_pkg::LQ_W:0]  lq_tail_out,
    output logic [vortex_o_pkg::SQ_W:0]  sq_tail_out,

    // PRF wakeup tags (3 int writebacks + 2 ALU early wakeups + 1 LSU M1 early wakeup; 2 fp WB + 1 LSU FP early wakeup)
    input  logic [5:0]                   int_wake_valid,
    input  logic [vortex_o_pkg::PRF_W-1:0] int_wake_tag [6],
    input  logic [2:0]                   fp_wake_valid,
    input  logic [vortex_o_pkg::PRF_W-1:0] fp_wake_tag [3],

    // PRF read ports (1 Int RP for AGU rs1, 1 Int RP for Store/AMO rs2, 1 FP RP for FP store fs2)
    input  logic                           agu_block,
    input  logic                           std_int_block,
    input  logic                           fast_wb_block,
    output logic [vortex_o_pkg::PRF_W-1:0] agu_iprf_raddr,
    input  logic [31:0]                    agu_iprf_rdata,
    output logic [vortex_o_pkg::PRF_W-1:0] std_iprf_raddr,
    input  logic [31:0]                    std_iprf_rdata,
    output logic [vortex_o_pkg::PRF_W-1:0] std_fprf_raddr,
    input  logic [63:0]                    std_fprf_rdata,

    // ROB head & commit notifications
    input  logic [vortex_o_pkg::ROB_W-1:0] rob_head,
    input  logic                           block_nonspec,
    input  logic [1:0]                     commit_lq_pop,
    input  logic [1:0]                     commit_sq_mark,
    input  logic [vortex_o_pkg::SQ_W-1:0]  commit_sq_idx [2],
    input  logic [vortex_o_pkg::ROB_W-1:0] commit_rob_idx [2],
    output logic                           sq_empty,
    output logic                           sq_has_committed,
    output logic                           dc_nonspec_busy,
    output logic                           dc_busy_out,

    // Branch resolution & flush
    input  logic                           br_ok,
    input  logic [vortex_o_pkg::CKPT_W-1:0] br_ok_ckpt,
    input  logic                           br_misp,
    input  logic [vortex_o_pkg::CKPT_W-1:0] br_misp_ckpt,
    input  logic [vortex_o_pkg::LQ_W:0]    recover_lq_tail,
    input  logic [vortex_o_pkg::SQ_W:0]    recover_sq_tail,
    input  logic                           flush_all,

    // Completion writeback to ROB & PRFs
    output logic                           wb_valid,
    output logic                           wb_rf_valid,
    output logic                           wb_early_int_valid,
    output logic                           wb_early_fp_valid,
    output logic [vortex_o_pkg::PRF_W-1:0] wb_early_prd,
    output logic [vortex_o_pkg::ROB_W-1:0] wb_rob_idx,
    output logic                           wb_rd_wr,
    output logic                           wb_rd_fp,
    output logic [vortex_o_pkg::PRF_W-1:0] wb_prd,
    output logic [31:0]                    wb_int_data,
    output logic [63:0]                    wb_fp_data,
    output logic                           wb_is_trap,
    output logic [31:0]                    wb_trap_cause,
    output logic [31:0]                    wb_trap_val,
    // Simulation retirement memory metadata
    output logic                           wb_mem_comp,
    output logic [31:0]                    wb_mem_addr,
    output logic [3:0]                     wb_mem_rmask,
    output logic [3:0]                     wb_mem_wmask,
    output logic [31:0]                    wb_mem_rval,
    output logic [31:0]                    wb_mem_wval,

    // Second completion port purely for Store AGU+Data ready (no PRF write!)
    output logic                           st_done_valid,
    output logic [vortex_o_pkg::ROB_W-1:0] st_done_rob_idx,
    output logic                           st_done_is_trap,
    output logic [31:0]                    st_done_trap_cause,
    output logic [31:0]                    st_done_trap_val,
    output logic [31:0]                    st_done_addr,
    output logic [3:0]                     st_done_wmask,
    output logic [31:0]                    st_done_wval,

    // L1 D-cache interface
    output logic                    dc_req_valid,
    output vortex_pkg::lsu_op_t     dc_req_op,
    output vortex_pkg::lsu_size_t   dc_req_size,
    output logic                    dc_req_unsigned,
    output vortex_pkg::amo_op_t     dc_req_amo_op,
    output logic [31:0]             dc_req_addr,
    output logic [63:0]             dc_req_wdata,
    input  logic                    dc_req_ready,
    input  logic                    dc_resp_valid,
    input  logic [63:0]             dc_resp_rdata,
    input  logic                    dc_resp_error
);
    import memory_map_pkg::*;
    import soc_config_pkg::*;
    import trap_causes_pkg::*;
    import vortex_pkg::*;
    import vortex_o_pkg::*;

    localparam bit          RAM_POW2_ALIGNED = (RAM_BYTES > 0) &&
                                               ((RAM_BYTES & (RAM_BYTES - 1)) == 0) &&
                                               ((RAM_BASE  & (32'(RAM_BYTES) - 32'd1)) == 32'd0);
    localparam logic [31:0] RAM_ADDR_MASK    = ~(32'(RAM_BYTES) - 32'd1);
    localparam int          RAM_ADDR_HI      = (RAM_BYTES > 32) ? ($clog2(RAM_BYTES) - 1) : 17;

    // ---- Helper functions ----
    function automatic logic is_addr_ram(input logic [31:0] a);
        return RAM_POW2_ALIGNED
               ? ((a & RAM_ADDR_MASK) == RAM_BASE)
               : ((a >= RAM_BASE) && ((a - RAM_BASE) < 32'(RAM_BYTES)));
    endfunction

    function automatic logic is_addr_misaligned(input lsu_size_t sz, input logic [31:0] a);
        case (sz)
            SIZE_H:  return a[0];
            SIZE_W:  return (a[1:0] != 2'b00);
            SIZE_D:  return (a[2:0] != 3'b000);
            default: return 1'b0;
        endcase
    endfunction

    function automatic logic [7:0] calc_dw_mask(input lsu_size_t sz, input logic [2:0] off);
        case (sz)
            SIZE_B:  return 8'h01 << off;
            SIZE_H:  return 8'h03 << {off[2:1], 1'b0};
            SIZE_W:  return 8'h0f << {off[2], 2'b00};
            default: return 8'hff;
        endcase
    endfunction

    function automatic logic [63:0] align_wdata_dw(input lsu_size_t sz, input logic [63:0] wd);
        case (sz)
            SIZE_B:  return {8{wd[7:0]}};
            SIZE_H:  return {4{wd[15:0]}};
            SIZE_W:  return {2{wd[31:0]}};
            default: return wd;
        endcase
    endfunction

    function automatic logic [63:0] extract_load_dw(
        input logic [63:0] dw,
        input lsu_size_t   sz,
        input logic        is_unsigned,
        input logic [2:0]  off
    );
        logic [7:0]  b_val;
        logic [15:0] h_val;
        logic [31:0] w_val;
        b_val = dw[8*off +: 8];
        h_val = dw[16*off[2:1] +: 16];
        w_val = dw[32*off[2] +: 32];
        case (sz)
            SIZE_B:  return {32'd0, is_unsigned ? {24'd0, b_val} : {{24{b_val[7]}}, b_val}};
            SIZE_H:  return {32'd0, is_unsigned ? {16'd0, h_val} : {{16{h_val[15]}}, h_val}};
            SIZE_W:  return {32'd0, w_val};
            default: return dw;
        endcase
    endfunction

    function automatic logic [3:0] ret_bmask(input lsu_size_t sz, input logic [1:0] off);
        case (sz)
            SIZE_B:  return 4'h1 << off;
            SIZE_H:  return 4'h3 << {off[1], 1'b0};
            default: return 4'hf;
        endcase
    endfunction

    function automatic logic [31:0] mask_wb_word(input logic [31:0] v, input logic [3:0] m);
        logic [31:0] r;
        r = 32'd0;
        for (int b = 0; b < 4; b++) begin
            if (m[b]) begin r[8*b +: 8] = v[8*b +: 8]; end
        end
        return r;
    endfunction

`ifndef SYNTHESIS
    function automatic logic [31:0] calc_amo_wval(
        input amo_op_t     op,
        input logic [31:0] old_v,
        input logic [31:0] rs2_v
    );
        case (op)
            AMO_SWAP: return rs2_v;
            AMO_ADD:  return old_v + rs2_v;
            AMO_XOR:  return old_v ^ rs2_v;
            AMO_AND:  return old_v & rs2_v;
            AMO_OR:   return old_v | rs2_v;
            AMO_MIN:  return ($signed(old_v) < $signed(rs2_v)) ? old_v : rs2_v;
            AMO_MAX:  return ($signed(old_v) > $signed(rs2_v)) ? old_v : rs2_v;
            AMO_MINU: return (old_v < rs2_v) ? old_v : rs2_v;
            AMO_MAXU: return (old_v > rs2_v) ? old_v : rs2_v;
            default:  return rs2_v;
        endcase
    endfunction
`endif

    // ---- Queues ----
    lq_entry_t        lq [LQ_SIZE];
    logic [LQ_W:0]    lq_head_r;
    logic [LQ_W:0]    lq_tail_r;

    sq_entry_t        sq [SQ_SIZE];
    logic [SQ_W:0]    sq_head_r;
    logic [SQ_W:0]    sq_commit_tail_r;
    logic [SQ_W:0]    sq_tail_r;
    logic [SQ_SIZE-1:0] sq_done_sent_r; // Prevent double st_done notification to ROB

    logic [LQ_W:0]    lq_used;
    logic [SQ_W:0]    sq_used;
    assign lq_used     = lq_tail_r - lq_head_r;
    assign sq_used     = sq_tail_r - sq_head_r;
    assign lq_free_cnt = (LQ_W+1)'(LQ_SIZE) - lq_used;
    assign sq_free_cnt = (SQ_W+1)'(SQ_SIZE) - sq_used;

    // Pre-registered 1-bit free-space flags (sever pointer subtractors from dispatch!)
    logic lq_free_ge1_r, lq_free_ge2_r;
    logic sq_free_ge1_r, sq_free_ge2_r;
    assign lq_free_ge1 = lq_free_ge1_r;
    assign lq_free_ge2 = lq_free_ge2_r;
    assign sq_free_ge1 = sq_free_ge1_r;
    assign sq_free_ge2 = sq_free_ge2_r;
    assign lq_tail_out = lq_tail_r;
    assign sq_tail_out = sq_tail_r;
    assign sq_empty    = (sq_head_r == sq_tail_r);

    always_comb begin
        sq_has_committed = 1'b0;
        for (int i = 0; i < SQ_SIZE; i++) begin
            if (sq[i].valid && sq[i].committed) begin
                sq_has_committed = 1'b1;
            end
        end
    end

    // ---- Active D-Cache Issue Register, In-Flight Tracker & Registered Writeback Stage ----
    typedef struct packed {
        logic                valid;
        logic                is_sq;
        logic                is_nonspec;
        logic [SQ_W-1:0]     sq_idx;
        logic [LQ_W-1:0]     lq_idx;
        logic [CKPT_NUM-1:0] br_mask;
        lsu_op_t             op;
        lsu_size_t           size;
        logic                uns;
        amo_op_t             amo_op;
        logic [31:0]         addr;
        logic [63:0]         wdata;
    } dc_iss_t;

    dc_iss_t             dc_iss_r;

    logic                dc_busy_r;
    logic                dc_is_sq_r;       // 1=committed store / SC / MMIO store; 0=LQ load/LR/AMO
    logic                dc_is_nonspec_r;  // 1=non-speculative D$ op (SQ / uncached / LR / AMO)
    logic [LQ_W-1:0]     dc_lq_idx_r;
    logic [SQ_W-1:0]     dc_sq_idx_r;
    logic                dc_killed_r;      // Speculative load killed by branch mispredict
    logic [CKPT_NUM-1:0] dc_br_mask_r;

    typedef struct packed {
        logic                valid;
        logic                is_nonspec;
        logic [CKPT_NUM-1:0] br_mask;
        logic [ROB_W-1:0]    rob_idx;
        logic                rd_wr;
        logic                rd_fp;
        logic [PRF_W-1:0]    prd;
        logic [63:0]         raw_dw;
        logic                do_extract;
        lsu_size_t           lsu_size;
        logic                lsu_uns;
        logic [2:0]          addr_lo;
        logic                is_trap;
        logic [31:0]         trap_cause;
        logic [31:0]         trap_val;
`ifndef SYNTHESIS
        logic                mem_comp;
        logic [31:0]         mem_addr;
        logic [3:0]          mem_rmask;
        logic [3:0]          mem_wmask;
        logic [31:0]         mem_wval;
        logic                mem_is_amo_or_sq;
`endif
    } lsu_wb_stage_t;

    typedef struct packed {
        logic                valid;
        logic                is_mis;
        logic [CKPT_NUM-1:0] br_mask;
        logic [ROB_W-1:0]    rob_idx;
        logic [SQ_W:0]       sq_color;
        logic [SQ_SIZE-1:0]  sq_dw_match;
        lsu_op_t             lsu_op;
        lsu_size_t           lsu_size;
        logic                lsu_uns;
        logic [31:0]         addr;
        logic                rd_wr;
        logic                rd_fp;
        logic [PRF_W-1:0]    prd;
    } fwd_stage_t;

    fwd_stage_t          fwd_r;
    lsu_wb_stage_t       lsu_wb_r;

    // 1-cycle registered store-ready notification (severs SQ=8 scan from ROB done!)
    typedef struct packed {
        logic                valid;
        logic [CKPT_NUM-1:0] br_mask;
        logic [ROB_W-1:0]    rob_idx;
        logic                is_trap;
        logic [31:0]         trap_cause;
        logic [31:0]         trap_val;
`ifndef SYNTHESIS
        logic [31:0]         addr;
        logic [3:0]          wmask;
        logic [31:0]         wval;
`endif
    } st_done_stage_t;

    st_done_stage_t      st_done_r;

    assign dc_nonspec_busy = (dc_iss_r.valid && dc_iss_r.is_nonspec) ||
                             (dc_busy_r && dc_is_nonspec_r) ||
                             (lsu_wb_r.valid && lsu_wb_r.is_nonspec);
    assign dc_busy_out     = dc_iss_r.valid || dc_busy_r || fwd_r.valid || lsu_wb_r.valid;

    // ---- 1. Out-of-Order 2-Stage AGU (Pick+RF Read -> Registered Add+Match) ----
    typedef struct packed {
        logic                valid;
        logic                is_sq;
        logic [SQ_W-1:0]     sq_idx;
        logic [LQ_W-1:0]     lq_idx;
        logic [CKPT_NUM-1:0] br_mask;
        logic [31:0]         base;
        logic [31:0]         imm;
    } agu_rr_t;

    agu_rr_t          agu_rr_r;
    logic             agu_is_sq;
    logic             agu_hit;
    logic [SQ_W-1:0]  agu_sq_idx;
    logic [LQ_W-1:0]  agu_lq_idx;

    always_comb begin
        agu_hit    = 1'b0;
        agu_is_sq  = 1'b0;
        agu_sq_idx = '0;
        agu_lq_idx = '0;

        if (!agu_block) begin
            for (int i = 0; i < SQ_SIZE; i++) begin
                if (!agu_hit && sq[i].valid && !sq[i].agu_picked && sq[i].rs1_rdy) begin
                    agu_hit    = 1'b1;
                    agu_is_sq  = 1'b1;
                    agu_sq_idx = SQ_W'(i);
                end
            end
            for (int i = 0; i < LQ_SIZE; i++) begin
                if (!agu_hit && lq[i].valid && !lq[i].agu_picked && lq[i].rs1_rdy) begin
                    agu_hit    = 1'b1;
                    agu_is_sq  = 1'b0;
                    agu_lq_idx = LQ_W'(i);
                end
            end
        end
    end

    assign agu_iprf_raddr = agu_is_sq ? sq[agu_sq_idx].prs1 : lq[agu_lq_idx].prs1;

    logic        agu_rr_live;
    logic [31:0] agu_calc_addr;
    assign agu_rr_live   = agu_rr_r.valid && !flush_all && !(br_misp && agu_rr_r.br_mask[br_misp_ckpt]) &&
                           (agu_rr_r.is_sq ? sq[agu_rr_r.sq_idx].valid : lq[agu_rr_r.lq_idx].valid);
    assign agu_calc_addr = agu_rr_r.base + agu_rr_r.imm;

    // ---- 2. Independent 2-Stage Store Data (and AMO rs2) Capture (Pick+RF Read -> Registered Align+Write) ----
    typedef struct packed {
        logic                valid;
        logic                is_sq;
        logic [SQ_W-1:0]     sq_idx;
        logic [LQ_W-1:0]     lq_idx;
        logic [CKPT_NUM-1:0] br_mask;
        lsu_size_t           lsu_size;
        logic [63:0]         raw_data;
    } std_rr_t;

    std_rr_t         std_rr_r;
    logic            std_sq_hit;
    logic [SQ_W-1:0] std_sq_idx;
    logic            std_amo_hit;
    logic [LQ_W-1:0] std_amo_idx;

    always_comb begin
        std_sq_hit  = 1'b0;
        std_sq_idx  = '0;
        std_amo_hit = 1'b0;
        std_amo_idx = '0;
        for (int i = 0; i < SQ_SIZE; i++) begin
            if (!std_sq_hit && sq[i].valid && !sq[i].std_picked && sq[i].rs2_rdy &&
                (sq[i].rs2_fp || !std_int_block)) begin
                std_sq_hit = 1'b1;
                std_sq_idx = SQ_W'(i);
            end
        end
        if (!std_int_block) begin
            for (int i = 0; i < LQ_SIZE; i++) begin
                if (!std_amo_hit && lq[i].valid && lq[i].use_rs2 &&
                    lq[i].rs2_rdy && !lq[i].std_picked && !lq[i].issued) begin
                    std_amo_hit = 1'b1;
                    std_amo_idx = LQ_W'(i);
                end
            end
        end
    end

    assign std_iprf_raddr = (std_sq_hit && !sq[std_sq_idx].rs2_fp) ? sq[std_sq_idx].prs2 : lq[std_amo_idx].prs2;
    assign std_fprf_raddr = sq[std_sq_idx].prs2;

    logic std_rr_live;
    assign std_rr_live = std_rr_r.valid && !flush_all && !(br_misp && std_rr_r.br_mask[br_misp_ckpt]) &&
                         (std_rr_r.is_sq ? sq[std_rr_r.sq_idx].valid : lq[std_rr_r.lq_idx].valid);

    // ---- 3. Store Ready Notification to ROB (RAM normal stores & misaligned stores) ----
    // Check misaligned stores first so st_done_is_trap is decoupled from sq[i].data_valid!
    logic            st_rdy_hit;
    logic            st_rdy_is_mis;
    logic [SQ_W-1:0] st_rdy_idx;

    always_comb begin
        st_rdy_hit    = 1'b0;
        st_rdy_is_mis = 1'b0;
        st_rdy_idx    = '0;
        for (int i = 0; i < SQ_SIZE; i++) begin
            if (!st_rdy_hit && sq[i].valid && !sq_done_sent_r[i] && sq[i].addr_valid && sq[i].misaligned) begin
                st_rdy_hit    = 1'b1;
                st_rdy_is_mis = 1'b1;
                st_rdy_idx    = SQ_W'(i);
            end
        end
        for (int i = 0; i < SQ_SIZE; i++) begin
            if (!st_rdy_hit && sq[i].valid && !sq_done_sent_r[i] && sq[i].addr_valid &&
                sq[i].data_valid && (sq[i].lsu_op == LSU_STORE) && sq[i].is_ram) begin
                st_rdy_hit = 1'b1;
                st_rdy_idx = SQ_W'(i);
            end
        end
    end

    // ---- 4. Out-of-Order Load Disambiguation, SQ Forwarding, & D-Cache Issue Selection ----
    // Uses static slot indices with sq_older_mask / lq_older_mask bitmaps and AGU-time
    // sq_dw_match / sq_fwd_cover / lq_line_match matrices, factoring per-entry SQ/LQ flags once.
    logic [SQ_SIZE-1:0] sq_valid_vec;
    logic [SQ_SIZE-1:0] sq_nonram_or_unk_vec;
    logic [SQ_SIZE-1:0] sq_data_ok_vec;
    logic [SQ_SIZE-1:0] sq_nodata_vec;
    logic [LQ_SIZE-1:0] lq_active_vec;
    logic [LQ_SIZE-1:0] lq_nonram_or_unk_vec;
    logic [LQ_SIZE-1:0] lq_blk_unk_vec;

    always_comb begin
        for (int s = 0; s < SQ_SIZE; s++) begin
            sq_valid_vec[s]         = sq[s].valid;
            sq_nonram_or_unk_vec[s] = sq[s].valid && (!sq[s].addr_valid || !sq[s].is_ram || (sq[s].lsu_op == LSU_SC));
            sq_data_ok_vec[s]       = sq[s].valid && sq[s].addr_valid && sq[s].is_ram &&
                                      (sq[s].lsu_op == LSU_STORE) && sq[s].data_valid;
            sq_nodata_vec[s]        = sq[s].valid && sq[s].addr_valid && sq[s].is_ram &&
                                      (sq[s].lsu_op == LSU_STORE) && !sq[s].data_valid;
        end
        for (int k = 0; k < LQ_SIZE; k++) begin
            lq_active_vec[k]        = lq[k].valid && !lq[k].done;
            lq_nonram_or_unk_vec[k] = lq[k].valid && !lq[k].done &&
                                      (!lq[k].addr_valid || !lq[k].is_ram || (lq[k].lsu_op != LSU_LOAD));
            lq_blk_unk_vec[k]       = lq[k].valid && !lq[k].done &&
                                      ((lq[k].lsu_op != LSU_LOAD) || (lq[k].addr_valid && !lq[k].is_ram));
        end
    end

    logic [LQ_SIZE-1:0] lq_can_fwd;
    logic [LQ_SIZE-1:0] lq_can_issue_dc;
    logic [LQ_SIZE-1:0] lq_is_misaligned_done;

    always_comb begin
        logic [SQ_SIZE-1:0] sq_unk_act;
        logic [SQ_SIZE-1:0] sq_match_act;
        logic [SQ_SIZE-1:0] sq_nodata_hit;
        logic [SQ_SIZE-1:0] sq_cover_hit;
        logic [LQ_SIZE-1:0] lq_line_blk;
        logic               older_unknown;
        logic               older_sq_blocks_dc;
        logic               older_line_ld;

        sq_unk_act         = '0;
        sq_match_act       = '0;
        sq_nodata_hit      = '0;
        sq_cover_hit       = '0;
        lq_line_blk        = '0;
        older_unknown      = 1'b0;
        older_sq_blocks_dc = 1'b0;
        older_line_ld      = 1'b0;

        for (int li = 0; li < LQ_SIZE; li++) begin
            lq_can_fwd[li]            = 1'b0;
            lq_can_issue_dc[li]       = 1'b0;
            lq_is_misaligned_done[li] = 1'b0;

            if (lq[li].valid && lq[li].addr_valid && !lq[li].issued && !lq[li].done) begin
                if (lq[li].misaligned) begin
                    lq_is_misaligned_done[li] = 1'b1;
                end
                else if (lq[li].is_nonspec) begin
                    // Uncached MMIO/ROM, LR.W, AMO*.W: execute non-speculatively at ROB head with D$ & dc_iss_r idle & no older stores in SQ!
                    if (!block_nonspec && !dc_busy_r && !dc_iss_r.valid && (lq[li].rob_idx == rob_head) && (lq[li].sq_older_mask == '0) &&
                        (!lq[li].use_rs2 || lq[li].amo_data_valid)) begin
                        lq_can_issue_dc[li] = 1'b1;
                    end
                end
                else begin
                    sq_unk_act         = lq[li].sq_older_mask & sq_nonram_or_unk_vec;
                    sq_match_act       = lq[li].sq_older_mask & sq_valid_vec & lq[li].sq_dw_match;
                    sq_nodata_hit      = lq[li].sq_older_mask & sq_nodata_vec & lq[li].sq_dw_match;
                    sq_cover_hit       = lq[li].sq_older_mask & sq_data_ok_vec & lq[li].sq_fwd_cover;
                    lq_line_blk        = lq[li].lq_older_mask & (lq_nonram_or_unk_vec | (lq_active_vec & lq[li].lq_line_match));

                    older_unknown      = (|sq_unk_act) || (|(lq[li].lq_older_mask & lq_blk_unk_vec));
                    older_sq_blocks_dc = (|sq_unk_act) || (|sq_match_act);
                    older_line_ld      = |lq_line_blk;

                    if (!older_unknown && (sq_nodata_hit == '0) && (|sq_cover_hit)) begin
                        lq_can_fwd[li] = 1'b1;
                    end
                    if (!older_sq_blocks_dc && !older_line_ld) begin
                        lq_can_issue_dc[li] = 1'b1;
                    end
                end
            end
        end
    end

    // Pick 1 load for SQ-forwarding or misaligned completion into 1-cycle fwd_r stage
    // (isolates 4x4 lq_can_fwd disambiguation from 64-bit byte-merge mux into lsu_wb_r!)
    logic            dc_completes_wb;
    assign dc_completes_wb = dc_busy_r && dc_resp_valid && !dc_killed_r &&
                             (!dc_is_sq_r || (sq[dc_sq_idx_r].lsu_op == LSU_SC) || !sq[dc_sq_idx_r].is_ram);

    logic            fast_lq_cand_hit;
    logic            fast_lq_capture;
    logic [LQ_W-1:0] fast_lq_idx;
    logic            fast_lq_is_mis;
    logic            fwd_live;
    logic            fwd_fires_wb;
    logic [63:0]     fast_fwd_dw;

    always_comb begin
        fast_lq_cand_hit = 1'b0;
        fast_lq_idx      = '0;
        fast_lq_is_mis   = 1'b0;
        for (int i = 0; i < LQ_SIZE; i++) begin
            if (!fast_lq_cand_hit && (lq_can_fwd[i] || lq_is_misaligned_done[i])) begin
                fast_lq_cand_hit = 1'b1;
                fast_lq_idx      = LQ_W'(i);
                fast_lq_is_mis   = lq_is_misaligned_done[i];
            end
        end
    end

    // Hold SQ pops while fwd_r is active so all matched SQ entries stay intact during merge
    assign fast_lq_capture = fast_lq_cand_hit && !fwd_r.valid &&
                             !(dc_busy_r && dc_is_sq_r) && !(dc_iss_r.valid && dc_iss_r.is_sq) &&
                             !flush_all && !br_misp;
    assign fwd_live        = fwd_r.valid && !flush_all && !(br_misp && fwd_r.br_mask[br_misp_ckpt]);
    assign fwd_fires_wb    = fwd_live && !dc_completes_wb && !fast_wb_block;

    // 64-bit store-to-load forwarding merge runs purely from FF fwd_r (0 lq_can_fwd in path!)
    always_comb begin
        logic [SQ_W:0]      sq_cnt_win;
        logic [SQ_W-1:0]    si;
        logic [SQ_SIZE-1:0] win_dw_match;

        fast_fwd_dw  = 64'd0;
        sq_cnt_win   = fwd_r.sq_color - sq_head_r;
        win_dw_match = fwd_r.sq_dw_match;
        si           = '0;

        for (int s = 0; s < SQ_SIZE; s++) begin
            if ((SQ_W+1)'(s) < sq_cnt_win) begin
                si = sq_head_r[SQ_W-1:0] + SQ_W'(s);
                if (sq[si].valid && sq[si].addr_valid && sq[si].data_valid && win_dw_match[si]) begin
                    for (int b = 0; b < 8; b++) begin
                        if (sq[si].dw_mask[b]) begin
                            fast_fwd_dw[8*b +: 8] = sq[si].wdata[8*b +: 8];
                        end
                    end
                end
            end
        end
    end

    // Pick 1 D-cache request into dc_iss_r (overlapped with dc_busy_r for 1 op / 2 cycle L1 BW!)
    logic            sq_head_can_dc;
    logic            lq_dc_hit;
    logic [LQ_W-1:0] lq_dc_idx;

    assign sq_head_can_dc = !fwd_r.valid && !(dc_busy_r && dc_is_sq_r) && !(dc_iss_r.valid && dc_iss_r.is_sq) &&
                            !sq_empty && sq[sq_head_r[SQ_W-1:0]].valid && sq[sq_head_r[SQ_W-1:0]].addr_valid &&
                            sq[sq_head_r[SQ_W-1:0]].data_valid && !sq[sq_head_r[SQ_W-1:0]].misaligned && (
                                sq[sq_head_r[SQ_W-1:0]].committed ||
                                (!block_nonspec && !dc_busy_r && !dc_iss_r.valid &&
                                 ((sq[sq_head_r[SQ_W-1:0]].lsu_op == LSU_SC) || !sq[sq_head_r[SQ_W-1:0]].is_ram) &&
                                 (sq[sq_head_r[SQ_W-1:0]].rob_idx == rob_head) && !sq_done_sent_r[sq_head_r[SQ_W-1:0]])
                            );

    always_comb begin
        lq_dc_hit = 1'b0;
        lq_dc_idx = '0;
        for (int i = 0; i < LQ_SIZE; i++) begin
            if (!lq_dc_hit && lq_can_issue_dc[i]) begin
                lq_dc_hit = 1'b1;
                lq_dc_idx = LQ_W'(i);
            end
        end
    end

    // Drive D-cache request directly from pure FFs dc_iss_r (launches immediately when !dc_busy_r!)
    logic dc_iss_killed_now;
    logic dc_iss_launch;
    assign dc_iss_killed_now = !dc_iss_r.is_nonspec &&
                               (flush_all || (br_misp && dc_iss_r.br_mask[br_misp_ckpt]));

    assign dc_req_valid    = dc_iss_r.valid && !dc_busy_r && !dc_iss_killed_now;
    assign dc_req_op       = dc_iss_r.op;
    assign dc_req_size     = dc_iss_r.size;
    assign dc_req_unsigned = dc_iss_r.uns;
    assign dc_req_amo_op   = dc_iss_r.amo_op;
    assign dc_req_addr     = dc_iss_r.addr;
    assign dc_req_wdata    = dc_iss_r.wdata;
    assign dc_iss_launch   = dc_req_valid && dc_req_ready;

    // Allow same-cycle dc_iss_r refill on launch (cuts back-to-back L1 op cadence 3 -> 2 cycles!)
    logic dc_free_now;
    assign dc_free_now = !dc_iss_r.valid || dc_iss_launch;

    // Issue SQ head urgently when SQ >= 3/4 full or ROB-head SC/uncached store (decoupled from lq_dc_hit!)
    logic sq_head_urgent;
    logic issue_sq_urg;
    logic issue_sq_norm;
    logic issue_lq_to_dc;

    assign sq_head_urgent = sq_head_can_dc && ((sq_used >= (SQ_W+1)'((SQ_SIZE * 3) / 4)) ||
                            (sq[sq_head_r[SQ_W-1:0]].lsu_op == LSU_SC) || !sq[sq_head_r[SQ_W-1:0]].is_ram);
    assign issue_sq_urg   = dc_free_now && !flush_all && !br_misp && sq_head_urgent;
    assign issue_lq_to_dc = dc_free_now && !flush_all && !br_misp && !sq_head_urgent && lq_dc_hit;
    assign issue_sq_norm  = dc_free_now && !flush_all && !br_misp && !sq_head_urgent && !lq_dc_hit && sq_head_can_dc;

    // Direct AGU -> dc_iss_r bypass for aligned RAM loads using conservative low-bit hash
    // (zero CARRY4 comparators; false conflict falls back to exact lq_can_issue_dc next cycle!)
    logic agu_bypass_to_dc;
    always_comb begin
        logic [LQ_W-1:0] li;
        logic            sq_clr;
        logic            lq_clr;
        li     = agu_rr_r.lq_idx;
        sq_clr = 1'b1;
        lq_clr = 1'b1;

        for (int s = 0; s < SQ_SIZE; s++) begin
            if (lq[li].sq_older_mask[s] && sq_valid_vec[s]) begin
                if (sq_nonram_or_unk_vec[s] || (sq[s].addr[8:3] == agu_calc_addr[8:3])) begin
                    sq_clr = 1'b0;
                end
            end
        end
        for (int k = 0; k < LQ_SIZE; k++) begin
            if (lq[li].lq_older_mask[k] && lq_active_vec[k]) begin
                if (lq_nonram_or_unk_vec[k] || (lq[k].addr[9:5] == agu_calc_addr[9:5])) begin
                    lq_clr = 1'b0;
                end
            end
        end

        agu_bypass_to_dc = agu_rr_live && !agu_rr_r.is_sq && dc_free_now &&
                           !sq_head_urgent && !flush_all && !br_misp &&
                           (lq[li].lsu_op == LSU_LOAD) && is_addr_ram(agu_calc_addr) &&
                           !is_addr_misaligned(lq[li].lsu_size, agu_calc_addr) &&
                           sq_clr && lq_clr;
    end

    // ---- 5. Build Writeback Candidate & Drive Registered Writeback Outputs ----
    // Captures raw 64-bit doublewords into lsu_wb_r so D$ tag/data BRAMs skip
    // extract_load_dw on M1; one shared extract_load_dw runs cleanly after lsu_wb_r!
    lsu_wb_stage_t wb_cand;

    always_comb begin
        logic [SQ_W-1:0] si;
        logic [LQ_W-1:0] li;
        logic [3:0]      bm;

        si      = '0;
        li      = '0;
        bm      = 4'd0;
        wb_cand = '0;

        if (dc_completes_wb && !flush_all && !(br_misp && dc_br_mask_r[br_misp_ckpt])) begin
            wb_cand.valid = 1'b1;
            if (dc_is_sq_r) begin
                // SC.W or Uncached Store completion
                si                 = dc_sq_idx_r;
                bm                 = ret_bmask(sq[si].lsu_size, sq[si].addr[1:0]);
                wb_cand.is_nonspec = 1'b1;
                wb_cand.br_mask    = '0;
                wb_cand.rob_idx    = sq[si].rob_idx;
                wb_cand.rd_wr      = sq[si].rd_wr;
                wb_cand.rd_fp      = 1'b0;
                wb_cand.prd        = sq[si].prd;
                wb_cand.raw_dw     = dc_resp_rdata;
                wb_cand.do_extract = 1'b0;
                wb_cand.lsu_size   = sq[si].lsu_size;
                wb_cand.lsu_uns    = 1'b0;
                wb_cand.addr_lo    = sq[si].addr[2:0];
                wb_cand.is_trap    = dc_resp_error;
                wb_cand.trap_cause = STORE_ACCESS_FAULT;
                wb_cand.trap_val   = sq[si].addr;
`ifndef SYNTHESIS
                wb_cand.mem_comp         = !dc_resp_error;
                wb_cand.mem_addr         = sq[si].addr;
                wb_cand.mem_is_amo_or_sq = 1'b1;
                if (sq[si].lsu_op == LSU_SC) begin
                    wb_cand.mem_wmask = (dc_resp_rdata[31:0] == 32'd0) ? 4'hf : 4'd0;
                    wb_cand.mem_wval  = (dc_resp_rdata[31:0] == 32'd0) ? sq[si].wdata[31:0] : 32'd0;
                end
                else begin
                    wb_cand.mem_wmask = bm;
                    wb_cand.mem_wval  = mask_wb_word(sq[si].wdata[31:0] << {sq[si].addr[1:0], 3'b000}, bm);
                end
`endif
            end
            else begin
                // LQ Load / LR / AMO completion
                li                 = dc_lq_idx_r;
                bm                 = ret_bmask(lq[li].lsu_size, lq[li].addr[1:0]);
                wb_cand.is_nonspec = !lq[li].is_ram || (lq[li].lsu_op != LSU_LOAD);
                wb_cand.br_mask    = dc_br_mask_r & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                wb_cand.rob_idx    = lq[li].rob_idx;
                wb_cand.rd_wr      = lq[li].rd_wr && !dc_resp_error;
                wb_cand.rd_fp      = lq[li].rd_fp;
                wb_cand.prd        = lq[li].prd;
                wb_cand.raw_dw     = dc_resp_rdata;
                wb_cand.do_extract = (lq[li].lsu_op == LSU_LOAD) || !lq[li].is_ram;
                wb_cand.lsu_size   = lq[li].lsu_size;
                wb_cand.lsu_uns    = lq[li].lsu_unsigned;
                wb_cand.addr_lo    = lq[li].addr[2:0];
                wb_cand.is_trap    = dc_resp_error;
                wb_cand.trap_cause = (lq[li].lsu_op == LSU_AMO) ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;
                wb_cand.trap_val   = lq[li].addr;
`ifndef SYNTHESIS
                wb_cand.mem_comp         = !dc_resp_error;
                wb_cand.mem_addr         = lq[li].addr;
                wb_cand.mem_rmask        = bm;
                wb_cand.mem_is_amo_or_sq = (lq[li].lsu_op == LSU_AMO);
                if (lq[li].lsu_op == LSU_AMO) begin
                    wb_cand.mem_wmask = 4'hf;
                    wb_cand.mem_wval  = calc_amo_wval(lq[li].amo_op, dc_resp_rdata[31:0], lq[li].amo_wdata);
                end
`endif
            end
        end
        else if (fwd_fires_wb) begin
            bm                 = ret_bmask(fwd_r.lsu_size, fwd_r.addr[1:0]);
            wb_cand.valid      = 1'b1;
            wb_cand.is_nonspec = 1'b0;
            wb_cand.br_mask    = fwd_r.br_mask & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
            wb_cand.rob_idx    = fwd_r.rob_idx;
            wb_cand.lsu_size   = fwd_r.lsu_size;
            wb_cand.lsu_uns    = fwd_r.lsu_uns;
            wb_cand.addr_lo    = fwd_r.addr[2:0];
            if (fwd_r.is_mis) begin
                wb_cand.is_trap    = 1'b1;
                wb_cand.trap_cause = (fwd_r.lsu_op == LSU_AMO) ? STORE_MISALIGNED : LOAD_MISALIGNED;
                wb_cand.trap_val   = fwd_r.addr;
            end
            else begin
                wb_cand.rd_wr      = fwd_r.rd_wr;
                wb_cand.rd_fp      = fwd_r.rd_fp;
                wb_cand.prd        = fwd_r.prd;
                wb_cand.raw_dw     = fast_fwd_dw;
                wb_cand.do_extract = 1'b1;
`ifndef SYNTHESIS
                wb_cand.mem_comp  = 1'b1;
                wb_cand.mem_addr  = fwd_r.addr;
                wb_cand.mem_rmask = bm;
`endif
            end
        end
    end

    logic [63:0] wb_ext_dw;
    logic [63:0] wb_final_dw;
    assign wb_ext_dw     = extract_load_dw(lsu_wb_r.raw_dw, lsu_wb_r.lsu_size, lsu_wb_r.lsu_uns, lsu_wb_r.addr_lo);
    assign wb_final_dw   = lsu_wb_r.do_extract ? wb_ext_dw : lsu_wb_r.raw_dw;

    assign wb_valid           = lsu_wb_r.valid && !flush_all && !(br_misp && lsu_wb_r.br_mask[br_misp_ckpt]);
    assign wb_rf_valid        = lsu_wb_r.valid && !lsu_wb_r.is_trap;
    // Early M1 wakeup disabled to keep u_dcache/u_tag BRAM compare off IQ/LSU wakeup paths.
    assign wb_early_int_valid = 1'b0;
    assign wb_early_fp_valid  = 1'b0;
    assign wb_early_prd       = '0;
    assign wb_rob_idx         = lsu_wb_r.rob_idx;
    assign wb_rd_wr      = lsu_wb_r.rd_wr;
    assign wb_rd_fp      = lsu_wb_r.rd_fp;
    assign wb_prd        = lsu_wb_r.prd;
    assign wb_int_data   = wb_final_dw[31:0];
    assign wb_fp_data    = (lsu_wb_r.lsu_size == SIZE_W) ? box_f32(wb_final_dw[31:0]) : wb_final_dw;
    assign wb_is_trap    = lsu_wb_r.is_trap;
    assign wb_trap_cause = lsu_wb_r.trap_cause;
    assign wb_trap_val   = lsu_wb_r.trap_val;
`ifndef SYNTHESIS
    assign wb_mem_comp   = lsu_wb_r.mem_comp;
    assign wb_mem_addr   = lsu_wb_r.mem_addr;
    assign wb_mem_rmask  = lsu_wb_r.mem_rmask;
    assign wb_mem_wmask  = lsu_wb_r.mem_wmask;
    assign wb_mem_rval   = (lsu_wb_r.mem_rmask != 4'd0)
                           ? mask_wb_word(wb_final_dw[31:0] << {lsu_wb_r.addr_lo[1:0], 3'b000}, lsu_wb_r.mem_rmask)
                           : 32'd0;
    assign wb_mem_wval   = lsu_wb_r.mem_wval;
`else
    assign wb_mem_comp   = 1'b0;
    assign wb_mem_addr   = 32'd0;
    assign wb_mem_rmask  = 4'd0;
    assign wb_mem_wmask  = 4'd0;
    assign wb_mem_rval   = 32'd0;
    assign wb_mem_wval   = 32'd0;
`endif

    // Second completion port for normal RAM stores (and misaligned stores) from pure FFs st_done_r!
    assign st_done_valid      = st_done_r.valid && !flush_all && !(br_misp && st_done_r.br_mask[br_misp_ckpt]);
    assign st_done_rob_idx    = st_done_r.rob_idx;
    assign st_done_is_trap    = st_done_r.is_trap;
    assign st_done_trap_cause = st_done_r.trap_cause;
    assign st_done_trap_val   = st_done_r.trap_val;
`ifndef SYNTHESIS
    assign st_done_addr       = st_done_r.addr;
    assign st_done_wmask      = st_done_r.wmask;
    assign st_done_wval       = st_done_r.wval;
`else
    assign st_done_addr       = 32'd0;
    assign st_done_wmask      = 4'd0;
    assign st_done_wval       = 32'd0;
`endif

    // ---- 6. Sequential State Updates ----
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            lq_head_r        <= '0;
            lq_tail_r        <= '0;
            sq_head_r        <= '0;
            sq_commit_tail_r <= '0;
            sq_tail_r        <= '0;
            lq_free_ge1_r    <= 1'b1;
            lq_free_ge2_r    <= 1'b1;
            sq_free_ge1_r    <= 1'b1;
            sq_free_ge2_r    <= 1'b1;
            sq_done_sent_r   <= '0;
            agu_rr_r         <= '0;
            std_rr_r         <= '0;
            dc_iss_r         <= '0;
            dc_busy_r        <= 1'b0;
            dc_is_sq_r      <= 1'b0;
            dc_is_nonspec_r <= 1'b0;
            dc_lq_idx_r     <= '0;
            dc_sq_idx_r    <= '0;
            dc_killed_r    <= 1'b0;
            dc_br_mask_r   <= '0;
            fwd_r          <= '0;
            lsu_wb_r       <= '0;
            st_done_r      <= '0;
            for (int i = 0; i < LQ_SIZE; i++) begin lq[i] <= '0; end
            for (int i = 0; i < SQ_SIZE; i++) begin sq[i] <= '0; end
        end
        else begin
            logic [LQ_W:0]      next_lq_head;
            logic [LQ_W:0]      next_lq_tail;
            logic [SQ_W:0]      next_sq_head;
            logic [SQ_W:0]      next_sq_commit_tail;
            logic [SQ_W:0]      next_sq_tail;
            logic [SQ_W:0]      comm_mark_inc;
            logic [SQ_SIZE-1:0] sq_pop_mask;
            logic [LQ_SIZE-1:0] lq_pop_mask;

            next_lq_head        = lq_head_r;
            next_lq_tail        = lq_tail_r;
            next_sq_head        = sq_head_r;
            next_sq_commit_tail = sq_commit_tail_r;
            next_sq_tail        = sq_tail_r;
            comm_mark_inc       = '0;
            sq_pop_mask         = '0;
            lq_pop_mask         = '0;

            // ---- Capture Registered LSU Writeback Stage ----
            lsu_wb_r <= wb_cand;

            // ---- Wakeup existing LQ & SQ entries ----
            // AGU rs1 gets early EX0/EX1 ALU wakeup ([0..4]); store/AMO rs2 uses PRF writes only ([0..2], [0..1])
            // so std_rr_r reads straight from PRF with zero bypass mux!
            for (int i = 0; i < LQ_SIZE; i++) begin
                if (lq[i].valid) begin
                    for (int w = 0; w < 5; w++) begin
                        if (int_wake_valid[w] && (int_wake_tag[w] != 6'd0)) begin
                            if (lq[i].prs1 == int_wake_tag[w]) begin lq[i].rs1_rdy <= 1'b1; end
                        end
                    end
                    for (int w = 0; w < 3; w++) begin
                        if (int_wake_valid[w] && (int_wake_tag[w] != 6'd0)) begin
                            if (lq[i].use_rs2 && (lq[i].prs2 == int_wake_tag[w])) begin lq[i].rs2_rdy <= 1'b1; end
                        end
                    end
                    if (br_ok) begin lq[i].br_mask[br_ok_ckpt] <= 1'b0; end
                end
            end

            for (int i = 0; i < SQ_SIZE; i++) begin
                if (sq[i].valid) begin
                    for (int w = 0; w < 5; w++) begin
                        if (int_wake_valid[w] && (int_wake_tag[w] != 6'd0)) begin
                            if (sq[i].prs1 == int_wake_tag[w]) begin sq[i].rs1_rdy <= 1'b1; end
                        end
                    end
                    for (int w = 0; w < 3; w++) begin
                        if (int_wake_valid[w] && (int_wake_tag[w] != 6'd0)) begin
                            if (!sq[i].rs2_fp && (sq[i].prs2 == int_wake_tag[w])) begin sq[i].rs2_rdy <= 1'b1; end
                        end
                    end
                    for (int w = 0; w < 2; w++) begin
                        if (fp_wake_valid[w] && sq[i].rs2_fp && (sq[i].prs2 == fp_wake_tag[w])) begin
                            sq[i].rs2_rdy <= 1'b1;
                        end
                    end
                    if (br_ok) begin sq[i].br_mask[br_ok_ckpt] <= 1'b0; end
                end
            end

            if (dc_busy_r && br_ok) begin
                dc_br_mask_r[br_ok_ckpt] <= 1'b0;
            end

            // ---- Stage 1 AGU Capture (Pick + RF Read -> agu_rr_r) ----
            if (agu_hit && !flush_all &&
                !(br_misp && (agu_is_sq ? sq[agu_sq_idx].br_mask[br_misp_ckpt] : lq[agu_lq_idx].br_mask[br_misp_ckpt]))) begin
                agu_rr_r.valid   <= 1'b1;
                agu_rr_r.is_sq   <= agu_is_sq;
                agu_rr_r.sq_idx  <= agu_sq_idx;
                agu_rr_r.lq_idx  <= agu_lq_idx;
                agu_rr_r.br_mask <= (agu_is_sq ? sq[agu_sq_idx].br_mask : lq[agu_lq_idx].br_mask) &
                                    ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                agu_rr_r.base    <= agu_iprf_rdata;
                agu_rr_r.imm     <= agu_is_sq ? sq[agu_sq_idx].imm : lq[agu_lq_idx].imm;
                if (agu_is_sq) begin
                    sq[agu_sq_idx].agu_picked <= 1'b1;
                end
                else begin
                    lq[agu_lq_idx].agu_picked <= 1'b1;
                end
            end
            else begin
                agu_rr_r.valid <= 1'b0;
            end

            // ---- Stage 2 AGU Writeback (Add + Precompute RAM DW/cover/line match matrices!) ----
            if (agu_rr_live) begin
                if (agu_rr_r.is_sq) begin
                    logic [7:0] agu_st_mask;
                    agu_st_mask = calc_dw_mask(sq[agu_rr_r.sq_idx].lsu_size, agu_calc_addr[2:0]);
                    sq[agu_rr_r.sq_idx].addr_valid <= 1'b1;
                    sq[agu_rr_r.sq_idx].addr       <= agu_calc_addr;
                    sq[agu_rr_r.sq_idx].dw_mask    <= agu_st_mask;
                    sq[agu_rr_r.sq_idx].is_ram     <= is_addr_ram(agu_calc_addr);
                    sq[agu_rr_r.sq_idx].misaligned <= is_addr_misaligned(sq[agu_rr_r.sq_idx].lsu_size, agu_calc_addr);
                    for (int li = 0; li < LQ_SIZE; li++) begin
                        logic dw_eq;
                        dw_eq = (lq[li].addr[RAM_ADDR_HI:3] == agu_calc_addr[RAM_ADDR_HI:3]);
                        lq[li].sq_dw_match[agu_rr_r.sq_idx]  <= dw_eq;
                        lq[li].sq_fwd_cover[agu_rr_r.sq_idx] <= dw_eq && ((lq[li].dw_mask & ~agu_st_mask) == 8'h00);
                    end
                end
                else begin
                    logic [7:0] agu_ld_mask;
                    logic       agu_ld_ram;
                    agu_ld_mask = calc_dw_mask(lq[agu_rr_r.lq_idx].lsu_size, agu_calc_addr[2:0]);
                    agu_ld_ram  = is_addr_ram(agu_calc_addr);
                    lq[agu_rr_r.lq_idx].addr_valid <= 1'b1;
                    lq[agu_rr_r.lq_idx].addr       <= agu_calc_addr;
                    lq[agu_rr_r.lq_idx].dw_mask    <= agu_ld_mask;
                    lq[agu_rr_r.lq_idx].is_ram     <= agu_ld_ram;
                    lq[agu_rr_r.lq_idx].is_nonspec <= !agu_ld_ram || (lq[agu_rr_r.lq_idx].lsu_op != LSU_LOAD);
                    lq[agu_rr_r.lq_idx].misaligned <= is_addr_misaligned(lq[agu_rr_r.lq_idx].lsu_size, agu_calc_addr);
                    for (int s = 0; s < SQ_SIZE; s++) begin
                        logic dw_eq;
                        dw_eq = (agu_calc_addr[RAM_ADDR_HI:3] == sq[s].addr[RAM_ADDR_HI:3]);
                        lq[agu_rr_r.lq_idx].sq_dw_match[s]  <= dw_eq;
                        lq[agu_rr_r.lq_idx].sq_fwd_cover[s] <= dw_eq && ((agu_ld_mask & ~sq[s].dw_mask) == 8'h00);
                    end
                    for (int k = 0; k < LQ_SIZE; k++) begin
                        logic line_eq;
                        line_eq = (agu_calc_addr[RAM_ADDR_HI:5] == lq[k].addr[RAM_ADDR_HI:5]);
                        lq[agu_rr_r.lq_idx].lq_line_match[k] <= line_eq;
                        lq[k].lq_line_match[agu_rr_r.lq_idx] <= line_eq;
                    end
                end
            end

            // ---- Stage 1 Store/AMO Data Capture (Pick + RF Read -> std_rr_r) ----
            if (std_sq_hit && !flush_all && !(br_misp && sq[std_sq_idx].br_mask[br_misp_ckpt])) begin
                std_rr_r.valid              <= 1'b1;
                std_rr_r.is_sq              <= 1'b1;
                std_rr_r.sq_idx             <= std_sq_idx;
                std_rr_r.lq_idx             <= '0;
                std_rr_r.br_mask            <= sq[std_sq_idx].br_mask & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                std_rr_r.lsu_size           <= sq[std_sq_idx].lsu_size;
                std_rr_r.raw_data           <= sq[std_sq_idx].rs2_fp ? std_fprf_rdata : {32'd0, std_iprf_rdata};
                sq[std_sq_idx].std_picked   <= 1'b1;
            end
            else if (std_amo_hit && !flush_all && !(br_misp && lq[std_amo_idx].br_mask[br_misp_ckpt])) begin
                std_rr_r.valid              <= 1'b1;
                std_rr_r.is_sq              <= 1'b0;
                std_rr_r.sq_idx             <= '0;
                std_rr_r.lq_idx             <= std_amo_idx;
                std_rr_r.br_mask            <= lq[std_amo_idx].br_mask & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                std_rr_r.lsu_size           <= SIZE_W;
                std_rr_r.raw_data           <= {32'd0, std_iprf_rdata};
                lq[std_amo_idx].std_picked  <= 1'b1;
            end
            else begin
                std_rr_r.valid <= 1'b0;
            end

            // ---- Stage 2 Store/AMO Data Writeback (Align + Write from pure FFs std_rr_r!) ----
            if (std_rr_live) begin
                if (std_rr_r.is_sq) begin
                    sq[std_rr_r.sq_idx].data_valid <= 1'b1;
                    sq[std_rr_r.sq_idx].wdata      <= align_wdata_dw(std_rr_r.lsu_size, std_rr_r.raw_data);
                end
                else begin
                    lq[std_rr_r.lq_idx].amo_data_valid <= 1'b1;
                    lq[std_rr_r.lq_idx].amo_wdata      <= std_rr_r.raw_data[31:0];
                end
            end

            // ---- Registered Store-Ready Notification to ROB ----
            if (st_rdy_hit && !flush_all && !(br_misp && sq[st_rdy_idx].br_mask[br_misp_ckpt])) begin
`ifndef SYNTHESIS
                logic [3:0] st_bm;
                st_bm = ret_bmask(sq[st_rdy_idx].lsu_size, sq[st_rdy_idx].addr[1:0]);
                st_done_r.addr  <= sq[st_rdy_idx].addr;
                st_done_r.wmask <= sq[st_rdy_idx].misaligned ? 4'd0 : st_bm;
                st_done_r.wval  <= sq[st_rdy_idx].misaligned ? 32'd0 :
                                   mask_wb_word(sq[st_rdy_idx].wdata[31:0] << {sq[st_rdy_idx].addr[1:0], 3'b000}, st_bm);
`endif
                sq_done_sent_r[st_rdy_idx] <= 1'b1;
                st_done_r.valid            <= 1'b1;
                st_done_r.br_mask          <= sq[st_rdy_idx].br_mask & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                st_done_r.rob_idx          <= sq[st_rdy_idx].rob_idx;
                st_done_r.is_trap          <= st_rdy_is_mis;
                st_done_r.trap_cause       <= STORE_MISALIGNED;
                st_done_r.trap_val         <= sq[st_rdy_idx].addr;
            end
            else begin
                st_done_r.valid <= 1'b0;
            end

            // ---- Pipelined Fast LQ Forwarding / Misaligned Stage (Pick -> fwd_r -> Merge -> lsu_wb_r) ----
            // Latch fwd_r payload unconditionally when !fwd_r.valid (1-FF CE!) so fast_lq_capture
            // drives only fwd_r.valid & lq[*].done/issued instead of 110 payload FFs!
            if (fwd_r.valid) begin
                if (!fwd_live || fwd_fires_wb) begin
                    fwd_r.valid <= 1'b0;
                end
                else if (br_ok) begin
                    fwd_r.br_mask[br_ok_ckpt] <= 1'b0;
                end
            end
            else begin
                fwd_r.valid       <= fast_lq_capture;
                fwd_r.is_mis      <= fast_lq_is_mis;
                fwd_r.br_mask     <= lq[fast_lq_idx].br_mask & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                fwd_r.rob_idx     <= lq[fast_lq_idx].rob_idx;
                fwd_r.sq_color    <= lq[fast_lq_idx].sq_color;
                fwd_r.sq_dw_match <= lq[fast_lq_idx].sq_dw_match;
                fwd_r.lsu_op      <= lq[fast_lq_idx].lsu_op;
                fwd_r.lsu_size    <= lq[fast_lq_idx].lsu_size;
                fwd_r.lsu_uns     <= lq[fast_lq_idx].lsu_unsigned;
                fwd_r.addr        <= lq[fast_lq_idx].addr;
                fwd_r.rd_wr       <= lq[fast_lq_idx].rd_wr;
                fwd_r.rd_fp       <= lq[fast_lq_idx].rd_fp;
                fwd_r.prd         <= lq[fast_lq_idx].prd;
                if (fast_lq_capture) begin
                    lq[fast_lq_idx].issued <= 1'b1;
                    lq[fast_lq_idx].done   <= 1'b1;
                end
            end

            // ---- D-Cache Completion ----
            if (dc_busy_r && dc_resp_valid) begin
                dc_busy_r   <= 1'b0;
                dc_killed_r <= 1'b0;
                if (!dc_killed_r) begin
                    if (dc_is_sq_r) begin
                        // Pop committed RAM store (or completed SC / uncached store) from SQ head!
                        if ((sq[dc_sq_idx_r].lsu_op == LSU_SC) || !sq[dc_sq_idx_r].is_ram) begin
                            sq_done_sent_r[dc_sq_idx_r] <= 1'b1;
                        end
                        if (!sq[dc_sq_idx_r].committed) begin
                            next_sq_commit_tail = next_sq_commit_tail + (SQ_W+1)'(1);
                        end
                        sq[dc_sq_idx_r].valid     <= 1'b0;
                        sq[dc_sq_idx_r].committed <= 1'b0;
                        sq_pop_mask[dc_sq_idx_r]   = 1'b1;
                        next_sq_head               = next_sq_head + (SQ_W+1)'(1);
                    end
                    else begin
                        lq[dc_lq_idx_r].done <= 1'b1;
                    end
                end
            end

            // ---- Registered D-Cache Issue Stage (overlapped launch + same-cycle refill into dc_iss_r!) ----
            if (dc_iss_r.valid) begin
                if (dc_iss_killed_now) begin
                    dc_iss_r.valid <= 1'b0;
                end
                else if (dc_iss_launch) begin
                    dc_iss_r.valid  <= 1'b0;
                    dc_busy_r       <= 1'b1;
                    dc_killed_r     <= 1'b0;
                    dc_is_sq_r      <= dc_iss_r.is_sq;
                    dc_is_nonspec_r <= dc_iss_r.is_nonspec;
                    dc_sq_idx_r     <= dc_iss_r.sq_idx;
                    dc_lq_idx_r     <= dc_iss_r.lq_idx;
                    dc_br_mask_r    <= dc_iss_r.br_mask & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                end
                else if (br_ok) begin
                    dc_iss_r.br_mask[br_ok_ckpt] <= 1'b0;
                end
            end

            if (issue_sq_urg || (issue_sq_norm && !agu_bypass_to_dc)) begin
                logic [SQ_W-1:0] si;
                si                  = sq_head_r[SQ_W-1:0];
                dc_iss_r.valid      <= 1'b1;
                dc_iss_r.is_sq      <= 1'b1;
                dc_iss_r.is_nonspec <= 1'b1;
                dc_iss_r.sq_idx     <= si;
                dc_iss_r.lq_idx     <= '0;
                dc_iss_r.br_mask    <= '0;
                dc_iss_r.op         <= sq[si].lsu_op;
                dc_iss_r.size       <= sq[si].lsu_size;
                dc_iss_r.uns        <= 1'b0;
                dc_iss_r.amo_op     <= AMO_SWAP;
                dc_iss_r.addr       <= sq[si].addr;
                dc_iss_r.wdata      <= sq[si].wdata;
            end
            else if (agu_bypass_to_dc) begin
                logic [LQ_W-1:0] li;
                li                   = agu_rr_r.lq_idx;
                dc_iss_r.valid       <= 1'b1;
                dc_iss_r.is_sq       <= 1'b0;
                dc_iss_r.is_nonspec  <= 1'b0;
                dc_iss_r.sq_idx      <= '0;
                dc_iss_r.lq_idx      <= li;
                dc_iss_r.br_mask     <= agu_rr_r.br_mask & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                dc_iss_r.op          <= LSU_LOAD;
                dc_iss_r.size        <= lq[li].lsu_size;
                dc_iss_r.uns         <= lq[li].lsu_unsigned;
                dc_iss_r.amo_op      <= AMO_SWAP;
                dc_iss_r.addr        <= agu_calc_addr;
                dc_iss_r.wdata       <= 64'd0;
                lq[li].issued        <= 1'b1;
            end
            else if (issue_lq_to_dc) begin
                dc_iss_r.valid       <= 1'b1;
                dc_iss_r.is_sq       <= 1'b0;
                dc_iss_r.is_nonspec  <= lq[lq_dc_idx].is_nonspec;
                dc_iss_r.sq_idx      <= '0;
                dc_iss_r.lq_idx      <= lq_dc_idx;
                dc_iss_r.br_mask     <= lq[lq_dc_idx].br_mask & ~(br_ok ? (CKPT_NUM'(1) << br_ok_ckpt) : '0);
                dc_iss_r.op          <= lq[lq_dc_idx].lsu_op;
                dc_iss_r.size        <= lq[lq_dc_idx].lsu_size;
                dc_iss_r.uns         <= lq[lq_dc_idx].lsu_unsigned;
                dc_iss_r.amo_op      <= lq[lq_dc_idx].amo_op;
                dc_iss_r.addr        <= lq[lq_dc_idx].addr;
                dc_iss_r.wdata       <= {32'd0, lq[lq_dc_idx].amo_wdata};
                lq[lq_dc_idx].issued <= 1'b1;
            end

            // ---- ROB Commit Marks (Pop LQ, Mark SQ Committed) ----
            if (commit_lq_pop[0]) begin
                lq[next_lq_head[LQ_W-1:0]].valid <= 1'b0;
                lq_pop_mask[next_lq_head[LQ_W-1:0]] = 1'b1;
                next_lq_head                      = next_lq_head + (LQ_W+1)'(1);
            end
            if (commit_lq_pop[1]) begin
                lq[next_lq_head[LQ_W-1:0]].valid <= 1'b0;
                lq_pop_mask[next_lq_head[LQ_W-1:0]] = 1'b1;
                next_lq_head                      = next_lq_head + (LQ_W+1)'(1);
            end
            for (int i = 0; i < LQ_SIZE; i++) begin
                if (lq[i].valid) begin
                    if (sq_pop_mask != '0) begin
                        lq[i].sq_older_mask <= lq[i].sq_older_mask & ~sq_pop_mask;
                    end
                    if (lq_pop_mask != '0) begin
                        lq[i].lq_older_mask <= lq[i].lq_older_mask & ~lq_pop_mask;
                    end
                end
            end
            for (int k = 0; k < 2; k++) begin
                if (commit_sq_mark[k]) begin
                    if (sq[commit_sq_idx[k]].valid && (sq[commit_sq_idx[k]].rob_idx == commit_rob_idx[k])) begin
                        sq[commit_sq_idx[k]].committed <= 1'b1;
                        comm_mark_inc                   = comm_mark_inc + (SQ_W+1)'(1);
                    end
                end
            end
            next_sq_commit_tail = next_sq_commit_tail + comm_mark_inc;

            // ---- Flush / Branch Mispredict Recovery vs Dispatch Allocation ----
            if (flush_all) begin
                // Flush ALL uncommitted LQ & SQ entries (keep committed SQ entries draining to D$!)
                next_lq_tail = next_lq_head;
                for (int i = 0; i < LQ_SIZE; i++) begin
                    lq[i].valid <= 1'b0;
                end
                // Clear uncommitted SQ entries with static indices (decoupled from next_sq_head / dc_resp_valid)
                for (int i = 0; i < SQ_SIZE; i++) begin
                    logic is_comm;
                    is_comm = sq[i].committed ||
                              (commit_sq_mark[0] && (commit_sq_idx[0] == SQ_W'(i)) && (sq[i].rob_idx == commit_rob_idx[0])) ||
                              (commit_sq_mark[1] && (commit_sq_idx[1] == SQ_W'(i)) && (sq[i].rob_idx == commit_rob_idx[1]));
                    if (sq[i].valid && !is_comm) begin
                        sq[i].valid       <= 1'b0;
                        sq_done_sent_r[i] <= 1'b0;
                    end
                end
                // Recover sq_tail directly from sq_commit_tail_r (0 dependency on dc_resp_valid / u_tag!)
                next_sq_tail = sq_commit_tail_r + comm_mark_inc;
                if (dc_busy_r && !dc_resp_valid && !dc_is_sq_r) begin
                    dc_killed_r <= 1'b1;
                end
            end
            else if (br_misp) begin
                // 1-cycle recovery of speculative LQ/SQ tails!
                next_lq_tail = recover_lq_tail;
                next_sq_tail = recover_sq_tail;
                for (int i = 0; i < LQ_SIZE; i++) begin
                    if (lq[i].valid && lq[i].br_mask[br_misp_ckpt]) begin
                        lq[i].valid <= 1'b0;
                    end
                end
                for (int i = 0; i < SQ_SIZE; i++) begin
                    if (sq[i].valid && sq[i].br_mask[br_misp_ckpt] && !sq[i].committed) begin
                        sq[i].valid        <= 1'b0;
                        sq_done_sent_r[i]  <= 1'b0;
                    end
                end
                if (dc_busy_r && !dc_resp_valid && !dc_is_sq_r && dc_br_mask_r[br_misp_ckpt]) begin
                    dc_killed_r <= 1'b1;
                end
            end
            else begin
                // Normal 2-wide Dispatch Allocation into LQ & SQ with exact static older-masks!
                logic [SQ_SIZE-1:0] cur_sq_v;
                logic [LQ_SIZE-1:0] cur_lq_v;
                cur_sq_v = '0;
                cur_lq_v = '0;
                for (int i = 0; i < SQ_SIZE; i++) begin
                    cur_sq_v[i] = sq[i].valid && !sq_pop_mask[i];
                end
                for (int i = 0; i < LQ_SIZE; i++) begin
                    cur_lq_v[i] = lq[i].valid && !lq_pop_mask[i];
                end

                // Write ONLY dispatch fields (never touch AGU addr/dw_mask/is_ram/misaligned/wdata,
                // severing dispatch/iiq_free fanout from AGU-written fields!)
                if (disp_lq_en[0]) begin
                    logic [LQ_W-1:0] li0;
                    li0 = next_lq_tail[LQ_W-1:0];
                    lq[li0].valid          <= 1'b1;
                    lq[li0].agu_picked     <= 1'b0;
                    lq[li0].std_picked     <= 1'b0;
                    lq[li0].addr_valid     <= 1'b0;
                    lq[li0].issued         <= 1'b0;
                    lq[li0].done           <= 1'b0;
                    lq[li0].amo_data_valid <= 1'b0;
                    lq[li0].rob_idx        <= disp_lq_in[0].rob_idx;
                    lq[li0].br_mask        <= disp_lq_in[0].br_mask;
                    lq[li0].sq_color       <= disp_lq_in[0].sq_color;
                    lq[li0].lsu_op         <= disp_lq_in[0].lsu_op;
                    lq[li0].lsu_size       <= disp_lq_in[0].lsu_size;
                    lq[li0].lsu_unsigned   <= disp_lq_in[0].lsu_unsigned;
                    lq[li0].amo_op         <= disp_lq_in[0].amo_op;
                    lq[li0].imm            <= disp_lq_in[0].imm;
                    lq[li0].prs1           <= disp_lq_in[0].prs1;
                    lq[li0].rs1_rdy        <= disp_lq_in[0].rs1_rdy;
                    lq[li0].use_rs2        <= disp_lq_in[0].use_rs2;
                    lq[li0].prs2           <= disp_lq_in[0].prs2;
                    lq[li0].rs2_rdy        <= disp_lq_in[0].rs2_rdy;
                    lq[li0].rd_wr          <= disp_lq_in[0].rd_wr;
                    lq[li0].rd_fp          <= disp_lq_in[0].rd_fp;
                    lq[li0].prd            <= disp_lq_in[0].prd;
                    lq[li0].sq_older_mask  <= cur_sq_v;
                    lq[li0].lq_older_mask  <= cur_lq_v;
                    cur_lq_v[li0]           = 1'b1;
                    next_lq_tail            = next_lq_tail + (LQ_W+1)'(1);
                end
                if (disp_lq_en[1]) begin
                    logic [LQ_W-1:0] li1;
                    li1 = next_lq_tail[LQ_W-1:0];
                    lq[li1].valid          <= 1'b1;
                    lq[li1].agu_picked     <= 1'b0;
                    lq[li1].std_picked     <= 1'b0;
                    lq[li1].addr_valid     <= 1'b0;
                    lq[li1].issued         <= 1'b0;
                    lq[li1].done           <= 1'b0;
                    lq[li1].amo_data_valid <= 1'b0;
                    lq[li1].rob_idx        <= disp_lq_in[1].rob_idx;
                    lq[li1].br_mask        <= disp_lq_in[1].br_mask;
                    lq[li1].sq_color       <= disp_lq_in[1].sq_color;
                    lq[li1].lsu_op         <= disp_lq_in[1].lsu_op;
                    lq[li1].lsu_size       <= disp_lq_in[1].lsu_size;
                    lq[li1].lsu_unsigned   <= disp_lq_in[1].lsu_unsigned;
                    lq[li1].amo_op         <= disp_lq_in[1].amo_op;
                    lq[li1].imm            <= disp_lq_in[1].imm;
                    lq[li1].prs1           <= disp_lq_in[1].prs1;
                    lq[li1].rs1_rdy        <= disp_lq_in[1].rs1_rdy;
                    lq[li1].use_rs2        <= disp_lq_in[1].use_rs2;
                    lq[li1].prs2           <= disp_lq_in[1].prs2;
                    lq[li1].rs2_rdy        <= disp_lq_in[1].rs2_rdy;
                    lq[li1].rd_wr          <= disp_lq_in[1].rd_wr;
                    lq[li1].rd_fp          <= disp_lq_in[1].rd_fp;
                    lq[li1].prd            <= disp_lq_in[1].prd;
                    lq[li1].sq_older_mask  <= cur_sq_v |
                        (disp_sq_en[0] ? (SQ_SIZE'(1) << next_sq_tail[SQ_W-1:0]) : '0);
                    lq[li1].lq_older_mask  <= cur_lq_v;
                    next_lq_tail            = next_lq_tail + (LQ_W+1)'(1);
                end
                if (disp_sq_en[0]) begin
                    logic [SQ_W-1:0] si0;
                    si0 = next_sq_tail[SQ_W-1:0];
                    sq[si0].valid      <= 1'b1;
                    sq[si0].agu_picked <= 1'b0;
                    sq[si0].std_picked <= 1'b0;
                    sq[si0].addr_valid <= 1'b0;
                    sq[si0].data_valid <= 1'b0;
                    sq[si0].committed  <= 1'b0;
                    sq[si0].rob_idx    <= disp_sq_in[0].rob_idx;
                    sq[si0].br_mask    <= disp_sq_in[0].br_mask;
                    sq[si0].lsu_op     <= disp_sq_in[0].lsu_op;
                    sq[si0].lsu_size   <= disp_sq_in[0].lsu_size;
                    sq[si0].imm        <= disp_sq_in[0].imm;
                    sq[si0].prs1       <= disp_sq_in[0].prs1;
                    sq[si0].rs1_rdy    <= disp_sq_in[0].rs1_rdy;
                    sq[si0].rs2_fp     <= disp_sq_in[0].rs2_fp;
                    sq[si0].prs2       <= disp_sq_in[0].prs2;
                    sq[si0].rs2_rdy    <= disp_sq_in[0].rs2_rdy;
                    sq[si0].rd_wr      <= disp_sq_in[0].rd_wr;
                    sq[si0].prd        <= disp_sq_in[0].prd;
                    sq_done_sent_r[si0] <= 1'b0;
                    next_sq_tail        = next_sq_tail + (SQ_W+1)'(1);
                end
                if (disp_sq_en[1]) begin
                    logic [SQ_W-1:0] si1;
                    si1 = next_sq_tail[SQ_W-1:0];
                    sq[si1].valid      <= 1'b1;
                    sq[si1].agu_picked <= 1'b0;
                    sq[si1].std_picked <= 1'b0;
                    sq[si1].addr_valid <= 1'b0;
                    sq[si1].data_valid <= 1'b0;
                    sq[si1].committed  <= 1'b0;
                    sq[si1].rob_idx    <= disp_sq_in[1].rob_idx;
                    sq[si1].br_mask    <= disp_sq_in[1].br_mask;
                    sq[si1].lsu_op     <= disp_sq_in[1].lsu_op;
                    sq[si1].lsu_size   <= disp_sq_in[1].lsu_size;
                    sq[si1].imm        <= disp_sq_in[1].imm;
                    sq[si1].prs1       <= disp_sq_in[1].prs1;
                    sq[si1].rs1_rdy    <= disp_sq_in[1].rs1_rdy;
                    sq[si1].rs2_fp     <= disp_sq_in[1].rs2_fp;
                    sq[si1].prs2       <= disp_sq_in[1].prs2;
                    sq[si1].rs2_rdy    <= disp_sq_in[1].rs2_rdy;
                    sq[si1].rd_wr      <= disp_sq_in[1].rd_wr;
                    sq[si1].prd        <= disp_sq_in[1].prd;
                    sq_done_sent_r[si1] <= 1'b0;
                    next_sq_tail        = next_sq_tail + (SQ_W+1)'(1);
                end
            end

            lq_head_r        <= next_lq_head;
            lq_tail_r        <= next_lq_tail;
            sq_head_r        <= next_sq_head;
            sq_commit_tail_r <= next_sq_commit_tail;
            sq_tail_r        <= next_sq_tail;
            // Pure-FF conservative free-space thresholds (headroom >= 2 covers max 2-wide dispatch,
            // severing commit/disp/dc_resp_valid from lq_free/sq_free flags!)
            lq_free_ge1_r    <= ((lq_tail_r - lq_head_r) <= (LQ_W+1)'(LQ_SIZE - 3));
            lq_free_ge2_r    <= ((lq_tail_r - lq_head_r) <= (LQ_W+1)'(LQ_SIZE - 4));
            sq_free_ge1_r    <= ((sq_tail_r - sq_head_r) <= (SQ_W+1)'(SQ_SIZE - 3));
            sq_free_ge2_r    <= ((sq_tail_r - sq_head_r) <= (SQ_W+1)'(SQ_SIZE - 4));
        end
    end
endmodule
