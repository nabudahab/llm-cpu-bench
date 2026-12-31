`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "coherence_pkg.vh"
`include "nova_pkg.vh"
`include "core_uarch_pkg.vh"
`include "nova_icache_if.vh"
`include "nova_dcache_if.vh"

// nova_big_core: 3-Wide Out-of-Order Superscalar RV32IMAFDC + Zba/Zbb/Zbc/Zbkb/
// Zbs/Zcb/Zfa/Zicond/Zicsr/Zifencei core targeting XC7A200T-1 @ 145-165+ MHz.
//
// Pipeline:
//   F0 (Next PC / 2-way 512-entry BTB + TAGE-lite BP + 128-bit L1I lookup)
//   -> F1 (16-halfword line buffer + prefetch buffer -> up to 3 insns/cycle into 16-entry FQ)
//   -> D  (3-wide RVC decompress + full ISA decode -> 3-slot RN skid buffer)
//   -> RN (3-wide rename: 64-entry Int/FP PRF, 4-entry branch checkpoints, 32-entry ROB,
//          12-entry Int IQ, 10-entry FP IQ, 16-entry LDQ, 8-entry STQ)
//   -> IQ (Out-of-order issue with 64-bit ready bitvectors -> 1-cyc ALU, 2-cyc load-to-use)
//   -> RF (10R5W Int PRF + 6R4W FP PRF in LVT+LUTRAM)
//   -> EX (3 ALUs [ALU0+BR+CLMUL, ALU1+MUL+DIV, ALU2], Dual-Load AGU0/AGU1 + STQ forward,
//          FPU0 [4-cyc FMA, 2-cyc CVT, radix-4 FDIV/FSQRT], FPU1 [1-cyc Fast FP])
//   -> WB/CM (3-wide in-order ROB commit, in-order committed STQ drain, precise traps/IRQs,
//             snoop-monitored RVWMO CoRR load ordering, non-speculative serializing ops)
module nova_big_core #(
    parameter logic [31:0] RESET_PC = 32'd0,
    parameter logic [31:0] HART_ID  = 32'd0
) (
    input  logic                          clk,
    input  logic                          n_rst,
    nova_icache_if.hart                   icache,
    nova_dcache_if.hart                   dcache,
    output logic                          halted,
    output logic                          flushed,
    input  logic                          soft_irq,
    input  logic                          timer_irq,
    input  logic                          external_irq,
    input  coherence_pkg::snoop_command_t snoop_cmd,
    input  logic [31:0]                   snoop_addr
);
    import nova_pkg::*;
    import core_uarch_pkg::*;
    import coherence_pkg::*;

    // =========================================================================
    // Helpers: RAM Range, Byte Masks, Load/Store Formatting
    // =========================================================================
    function automatic logic in_installed_ram(input logic [31:0] addr);
        return memory_map_pkg::is_cacheable(addr) &&
               (addr >= memory_map_pkg::RAM_BASE) &&
               (addr < (memory_map_pkg::RAM_BASE + soc_config_pkg::RAM_BYTES));
    endfunction

    function automatic logic [1:0] lsu_size(input lsu_op_t op);
        case (op)
            LSU_LB, LSU_LBU, LSU_SB: return 2'b00;
            LSU_LH, LSU_LHU, LSU_SH: return 2'b01;
            LSU_FLD, LSU_FSD:        return 2'b11;
            default:                 return 2'b10;
        endcase
    endfunction

    function automatic logic is_addr_misaligned(input lsu_op_t op, input logic [31:0] addr);
        case (op)
            LSU_LH, LSU_LHU, LSU_SH: return addr[0];
            LSU_LB, LSU_LBU, LSU_SB: return 1'b0;
            default:                 return (addr[1:0] != 2'b00);
        endcase
    endfunction

    function automatic logic [7:0] calc_mask8(input logic [2:0] boff, input logic [1:0] sz);
        case (sz)
            2'b00:   return 8'h01 << boff;
            2'b01:   return 8'h03 << boff;
            2'b10:   return 8'h0f << boff;
            default: return 8'hff;
        endcase
    endfunction

    function automatic logic [63:0] pack_st_data(input logic [2:0] boff, input logic [1:0] sz, input logic [63:0] wd);
        case (sz)
            2'b00:   return {8{wd[7:0]}};
            2'b01:   return {4{wd[15:0]}};
            2'b10:   return {2{wd[31:0]}};
            default: return wd;
        endcase
    endfunction

    function automatic logic [63:0] format_load_data(input lsu_op_t op, input logic [63:0] raw);
        case (op)
            LSU_LB:  return {32'd0, {24{raw[7]}},  raw[7:0]};
            LSU_LH:  return {32'd0, {16{raw[15]}}, raw[15:0]};
            LSU_LBU: return {56'd0, raw[7:0]};
            LSU_LHU: return {48'd0, raw[15:0]};
            LSU_FLW: return {32'hffff_ffff, raw[31:0]};
            LSU_FLD: return raw;
            default: return {32'd0, raw[31:0]};
        endcase
    endfunction

    // Find up to 3 free slots from a 12-bit mask (for FP IQ)
    function automatic void find3_free12(
        input  logic [11:0] mask,
        output logic [1:0]  cnt,
        output logic [3:0]  id0,
        output logic [3:0]  id1,
        output logic [3:0]  id2
    );
        cnt = 2'd0;
        id0 = 4'd0;
        id1 = 4'd0;
        id2 = 4'd0;
        for (int k = 0; k < 12; k++) begin
            if (mask[k]) begin
                if (cnt == 2'd0) begin
                    id0 = 4'(k);
                    cnt = 2'd1;
                end
                else if (cnt == 2'd1) begin
                    id1 = 4'(k);
                    cnt = 2'd2;
                end
                else if (cnt == 2'd2) begin
                    id2 = 4'(k);
                    cnt = 2'd3;
                end
            end
        end
    endfunction

    // =========================================================================
    // Global Control, Redirect, Flush & Squash Signals
    // =========================================================================
    logic        flush_all;        // Full pipeline flush (trap, irq, mret, fence.i, csr, replay)
    logic [31:0] flush_pc;         // Redirect PC for flush_all
    logic        br_mispred_fire;  // 1-cycle branch mispredict squash from WB_BR
    logic [1:0]  br_mispred_cid;   // Mispredicted checkpoint ID (0..3)
    logic [31:0] br_mispred_pc;    // Exact resolved target PC
    logic        br_resolve_ok;    // Correctly predicted branch frees checkpoint
    logic [1:0]  br_resolve_cid;   // Resolved checkpoint ID (0..3)
    logic        frontend_redirect;
    logic [31:0] frontend_redirect_pc;

    // 4-bit branch masks: clear resolved bit; squash on mispredicted bit
    logic [3:0]  br_clear_mask;
    logic [3:0]  br_squash_mask;
    assign br_clear_mask        = (br_resolve_ok ? (4'b1 << br_resolve_cid) : 4'b0);
    assign br_squash_mask       = (br_mispred_fire ? (4'b1 << br_mispred_cid) : 4'b0);
    assign frontend_redirect    = flush_all || br_mispred_fire;
    assign frontend_redirect_pc = flush_all ? flush_pc : br_mispred_pc;

    // =========================================================================
    // Branch Predictor Instance (2-way 512-entry BRAM BTB + TAGE-lite + 16-RAS)
    // =========================================================================
    logic             bp_req_en;
    logic [31:0]      bp_req_pc;
    logic             bp_btb_hit;
    logic             bp_btb_way;
    logic [2:0]       bp_btb_off;
    logic             bp_btb_is_rvc;
    logic [1:0]       bp_btb_type;
    logic [31:0]      bp_btb_target;
    logic             bp_dir_taken;
    logic [1:0]       bp_prov;
    logic [1:0]       bp_t0_cnt;
    logic [2:0]       bp_t1_cnt;
    logic [2:0]       bp_t2_cnt;
    logic [GHR_W-1:0] bp_ghr;
    logic [3:0]       bp_ras_sp;

    logic             f1_bp_fire;
    logic             f1_bp_is_cond;
    logic             f1_bp_taken;
    logic [1:0]       f1_bp_type;
    logic [31:0]      f1_bp_link_pc;

    // Branch update from WB_BR (registered EX_ALU0)
    logic             wb_br_valid;
    logic [31:0]      wb_br_pc;
    logic             wb_br_is_rvc;
    logic             wb_br_is_cond;
    logic [1:0]       wb_br_type;
    logic             wb_br_taken;
    logic [31:0]      wb_br_target;
    logic             wb_br_mispred;
    logic             wb_br_btb_hit;
    logic             wb_br_btb_way;
    logic [1:0]       wb_br_prov;
    logic [1:0]       wb_br_t0_cnt;
    logic [2:0]       wb_br_t1_cnt;
    logic [2:0]       wb_br_t2_cnt;
    logic [GHR_W-1:0] wb_br_ghr;
    logic [3:0]       wb_br_ras_sp;

    // Architectural branch commit update
    logic             cm_br_valid;
    logic             cm_br_is_cond;
    logic             cm_br_taken;
    logic [1:0]       cm_br_type;

    nova_big_bp #(
        .BTB_W (BTB_W),
        .GHR_W (GHR_W)
    ) u_bp (
        .clk               (clk),
        .n_rst             (n_rst),
        .req_en            (bp_req_en),
        .req_pc            (bp_req_pc),
        .resp_btb_hit      (bp_btb_hit),
        .resp_btb_way      (bp_btb_way),
        .resp_btb_off      (bp_btb_off),
        .resp_btb_is_rvc   (bp_btb_is_rvc),
        .resp_btb_type     (bp_btb_type),
        .resp_btb_target   (bp_btb_target),
        .resp_dir_taken    (bp_dir_taken),
        .resp_prov         (bp_prov),
        .resp_t0_cnt       (bp_t0_cnt),
        .resp_t1_cnt       (bp_t1_cnt),
        .resp_t2_cnt       (bp_t2_cnt),
        .resp_t3_cnt       (),
        .resp_ghr          (bp_ghr),
        .resp_ras_sp       (bp_ras_sp),
        .f1_pred_fire      (f1_bp_fire),
        .f1_pred_is_cond   (f1_bp_is_cond),
        .f1_pred_taken     (f1_bp_taken),
        .f1_pred_type      (f1_bp_type),
        .f1_pred_link_pc   (f1_bp_link_pc),
        .upd_valid         (wb_br_valid && !flush_all),
        .upd_pc            (wb_br_pc),
        .upd_is_rvc        (wb_br_is_rvc),
        .upd_is_cond       (wb_br_is_cond),
        .upd_type          (wb_br_type),
        .upd_taken         (wb_br_taken),
        .upd_target        (wb_br_target),
        .upd_mispredict    (wb_br_mispred),
        .upd_btb_hit       (wb_br_btb_hit),
        .upd_btb_way       (wb_br_btb_way),
        .upd_prov          (wb_br_prov),
        .upd_t0_cnt        (wb_br_t0_cnt),
        .upd_t1_cnt        (wb_br_t1_cnt),
        .upd_t2_cnt        (wb_br_t2_cnt),
        .upd_t3_cnt        (3'd3),
        .upd_ghr           (wb_br_ghr),
        .upd_ras_sp        (wb_br_ras_sp),
        .commit_br_valid   (cm_br_valid),
        .commit_br_is_cond (cm_br_is_cond),
        .commit_br_taken   (cm_br_taken),
        .commit_br_type    (cm_br_type),
        .flush_all         (flush_all)
    );

    // =========================================================================
    // Stage F0 / F1: 128-bit Fetch, 16-Halfword Line Buffer, Prefetch Buffer & 3-Wide FQ
    // =========================================================================
    // Compact branch prediction metadata carried per instruction
    typedef struct packed {
        logic [GHR_W-1:0] ghr;       // 20b
        logic [3:0]       ras_sp;    // 4b
        logic [2:0]       t2_cnt;    // 3b
        logic [2:0]       t1_cnt;    // 3b
        logic [1:0]       t0_cnt;    // 2b
        logic [1:0]       prov;      // 2b
        logic             btb_hit;   // 1b
        logic             btb_way;   // 1b
        logic             pred_taken;// 1b
        logic             is_rvc;    // 1b
        logic             fault;     // 1b
        logic             fault_hi;  // 1b
    } bp_meta_t;

    // Fetch Queue (16 entries, separate 32b arrays for Verilator 5.020 safety & fast synth)
    logic [31:0]    fq_pc          [0:FQ_N-1];
    logic [31:0]    fq_raw         [0:FQ_N-1];
    logic [31:0]    fq_pred_target [0:FQ_N-1];
    bp_meta_t       fq_meta        [0:FQ_N-1];
    logic [FQ_W:0]  fq_head;
    logic [FQ_W:0]  fq_tail;
    logic [FQ_W:0]  fq_count;
    logic [FQ_W:0]  fq_free;

    assign fq_count = fq_tail - fq_head;
    assign fq_free  = (FQ_W+1)'(FQ_N) - fq_count;

    // F0 state
    logic        f0_halt_fetch; // Stops fetch during WFI / HALT / FENCE.I invalidate
    logic [31:0] f0_pc;
    logic        f1_ic_inflight;
    logic [31:0] f1_ic_pc;      // Start PC (byte-aligned within 16B block) of in-flight fetch

    // 16-byte Block Metadata (stored per 8-halfword half of the 16-hw ring buffer)
    typedef struct packed {
        logic [31:0]      base_pc;    // 16B-aligned block base PC
        logic [31:0]      btb_target; // Predicted target for BTB hit in this block
        logic [GHR_W-1:0] ghr;
        logic [3:0]       ras_sp;
        logic [2:0]       t2_cnt;
        logic [2:0]       t1_cnt;
        logic [1:0]       t0_cnt;
        logic [1:0]       prov;
        logic [2:0]       btb_off;
        logic [1:0]       btb_type;
        logic             btb_hit;
        logic             btb_way;
        logic             btb_is_rvc;
        logic             pred_taken;
        logic             fault;
    } blk_meta_t;

    // 16-halfword (2 x 16B) line buffer + 2-entry 16B prefetch FIFO (pb0 -> pb1)
    logic [15:0]  lb_hw    [0:15];
    blk_meta_t    lb_meta  [0:1];  // Indexed by hw_idx[3] (0 = slots 0..7, 1 = slots 8..15)
    logic [3:0]   lb_head;         // Next halfword index to extract (0..15)
    logic [4:0]   lb_cnt;          // Valid halfwords in lb (0..16)
    logic         lb_wr_half;      // Next 8-hw half (0 or 1) to receive an incoming 16B block

    logic         pb0_valid;
    logic [127:0] pb0_data;
    logic [2:0]   pb0_start_off;
    logic [3:0]   pb0_num_hw;
    blk_meta_t    pb0_meta;

    logic         pb1_valid;
    logic [127:0] pb1_data;
    logic [2:0]   pb1_start_off;
    logic [3:0]   pb1_num_hw;
    blk_meta_t    pb1_meta;

    // F1 incoming response evaluation (L1I + BP complete together on this cycle!)
    logic        f1_resp_valid;
    logic        f1_btb_valid_off;
    logic        f1_btb_straddle;
    logic        f1_take_pred;
    logic [2:0]  f1_start_off;
    logic [2:0]  f1_end_off;
    logic [3:0]  f1_num_hw;
    blk_meta_t   f1_in_meta;

    assign f1_resp_valid    = f1_ic_inflight && icache.resp_valid && !frontend_redirect;
    assign f1_start_off     = f1_ic_pc[3:1];
    assign f1_btb_straddle  = !bp_btb_is_rvc && (bp_btb_off == 3'd7);
    assign f1_btb_valid_off = bp_btb_hit && !icache.resp_fault && (bp_btb_off >= f1_start_off) && !f1_btb_straddle;
    assign f1_take_pred     = f1_resp_valid && f1_btb_valid_off &&
                              ((bp_btb_type != 2'b00) || bp_dir_taken);
    assign f1_end_off       = f1_take_pred ? (bp_btb_off + (bp_btb_is_rvc ? 3'd0 : 3'd1)) : 3'd7;
    assign f1_num_hw        = {1'b0, f1_end_off} - {1'b0, f1_start_off} + 4'd1;

    always_comb begin
        f1_in_meta            = '0;
        f1_in_meta.base_pc    = {f1_ic_pc[31:4], 4'd0};
        f1_in_meta.btb_target = bp_btb_target;
        f1_in_meta.ghr        = bp_ghr;
        f1_in_meta.ras_sp     = bp_ras_sp;
        f1_in_meta.t2_cnt     = bp_t2_cnt;
        f1_in_meta.t1_cnt     = bp_t1_cnt;
        f1_in_meta.t0_cnt     = bp_t0_cnt;
        f1_in_meta.prov       = bp_prov;
        f1_in_meta.btb_off    = bp_btb_off;
        f1_in_meta.btb_type   = bp_btb_type;
        f1_in_meta.btb_hit    = f1_btb_valid_off;
        f1_in_meta.btb_way    = bp_btb_way;
        f1_in_meta.btb_is_rvc = bp_btb_is_rvc;
        f1_in_meta.pred_taken = f1_take_pred;
        f1_in_meta.fault      = icache.resp_fault;
    end

    assign f1_bp_fire    = f1_resp_valid && f1_btb_valid_off;
    assign f1_bp_is_cond = (bp_btb_type == 2'b00);
    assign f1_bp_taken   = f1_take_pred;
    assign f1_bp_type    = bp_btb_type;
    assign f1_bp_link_pc = {f1_ic_pc[31:4], bp_btb_off, 1'b0} + (bp_btb_is_rvc ? 32'd2 : 32'd4);

    // Parallel 6-halfword window extraction from lb_hw (replaces 3 serial 16:1 muxes -> 4 LUT levels!)
    logic [15:0] win_hw   [0:5];
    logic [2:0]  win_off  [0:5];
    blk_meta_t   win_meta [0:5];
    logic [5:0]  win_rvc;
    logic [5:0]  win_btb;
    logic [5:0]  win_ptak;

    always_comb begin
        for (int k = 0; k < 6; k++) begin
            logic [3:0] wi;
            wi          = lb_head + 4'(k);
            win_hw[k]   = lb_hw[wi];
            win_off[k]  = wi[2:0];
            win_meta[k] = lb_meta[wi[3]];
            win_rvc[k]  = (win_hw[k][1:0] != 2'b11) || win_meta[k].fault;
            win_btb[k]  = win_meta[k].btb_hit && (wi[2:0] == win_meta[k].btb_off);
            win_ptak[k] = win_btb[k] && win_meta[k].pred_taken;
        end
    end

    logic        ext_v       [0:2];
    logic [31:0] ext_pc      [0:2];
    logic [31:0] ext_raw     [0:2];
    logic [31:0] ext_ptgt    [0:2];
    bp_meta_t    ext_meta    [0:2];
    logic [1:0]  ext_cnt;
    logic [2:0]  ext_hw_used;

    always_comb begin
        logic [2:0] o0, o1, o2;
        logic [2:0] n0, n1, n2;
        logic [2:0] e0, e1, e2;
        logic       f0, f1, f2;
        logic       v0, v1, v2;
        logic       stop0, stop1;
        logic [2:0] os [0:2];

        o0 = 3'd0;
        n0 = win_rvc[0] ? 3'd1 : 3'd2;
        e0 = n0;

        o1 = n0;
        n1 = ((o1 == 3'd1) ? win_rvc[1] : win_rvc[2]) ? 3'd1 : 3'd2;
        e1 = o1 + n1;

        o2 = e1;
        n2 = ((o2 == 3'd2) ? win_rvc[2] : ((o2 == 3'd3) ? win_rvc[3] : win_rvc[4])) ? 3'd1 : 3'd2;
        e2 = o2 + n2;

        f0    = win_meta[0].fault || (!win_rvc[0] && win_meta[1].fault);
        v0    = ({2'b0, e0} <= lb_cnt) && (fq_free > (FQ_W+1)'(0));
        stop0 = !v0 || win_ptak[0] || f0;

        f1    = win_meta[o1].fault || (!win_rvc[o1] && win_meta[o1 + 3'd1].fault);
        v1    = !stop0 && ({2'b0, e1} <= lb_cnt) && (fq_free > (FQ_W+1)'(1));
        stop1 = !v1 || win_ptak[o1] || f1;

        f2    = win_meta[o2].fault || (!win_rvc[o2] && win_meta[o2 + 3'd1].fault);
        v2    = !stop1 && ({2'b0, e2} <= lb_cnt) && (fq_free > (FQ_W+1)'(2));

        os[0] = o0;
        os[1] = o1;
        os[2] = o2;

        ext_v[0] = v0;
        ext_v[1] = v1;
        ext_v[2] = v2;

        if (v2) begin
            ext_cnt     = 2'd3;
            ext_hw_used = e2;
        end
        else if (v1) begin
            ext_cnt     = 2'd2;
            ext_hw_used = e1;
        end
        else if (v0) begin
            ext_cnt     = 2'd1;
            ext_hw_used = e0;
        end
        else begin
            ext_cnt     = 2'd0;
            ext_hw_used = 3'd0;
        end

        for (int s = 0; s < 3; s++) begin
            logic [2:0] k;
            blk_meta_t  m0, m1;
            logic       rvc, ptaken;
            k      = os[s];
            m0     = win_meta[k];
            m1     = win_meta[k + 3'd1];
            rvc    = win_rvc[k];
            ptaken = win_ptak[k];

            ext_pc[s]             = {m0.base_pc[31:4], win_off[k], 1'b0};
            ext_raw[s]            = rvc ? {16'd0, win_hw[k]} : {win_hw[k + 3'd1], win_hw[k]};
            ext_ptgt[s]           = ptaken ? m0.btb_target : (ext_pc[s] + (rvc ? 32'd2 : 32'd4));
            ext_meta[s].ghr       = m0.ghr;
            ext_meta[s].ras_sp    = m0.ras_sp;
            ext_meta[s].t2_cnt    = m0.t2_cnt;
            ext_meta[s].t1_cnt    = m0.t1_cnt;
            ext_meta[s].t0_cnt    = m0.t0_cnt;
            ext_meta[s].prov      = m0.prov;
            ext_meta[s].btb_hit   = win_btb[k];
            ext_meta[s].btb_way   = m0.btb_way;
            ext_meta[s].pred_taken= ptaken;
            ext_meta[s].is_rvc    = rvc;
            ext_meta[s].fault     = m0.fault || (!rvc && m1.fault);
            ext_meta[s].fault_hi  = !m0.fault && !rvc && m1.fault;
        end
    end

    // Line-buffer / 2-entry Prefetch FIFO occupancy:
    // - lb loading uses lb_cnt_after == 0 so tight loop/call/ret targets load with ZERO bubble!
    // - f0_want_fetch depends ONLY on registered pb0_valid/pb1_valid (2 LUT levels, zero drops!).
    logic [4:0]  lb_cnt_after;
    logic [3:0]  lb_head_after;
    logic [3:0]  lb_tail_after;
    logic        lb_other_half_only;
    logic        lb_can_load_pb0;
    logic        lb_can_load_ic;

    assign lb_cnt_after  = lb_cnt - {2'b0, ext_hw_used};
    assign lb_head_after = lb_head + {1'b0, ext_hw_used};
    assign lb_tail_after = lb_head_after + lb_cnt_after[3:0] - 4'd1;

    assign lb_other_half_only = (lb_cnt_after > 5'd0) && (lb_cnt_after <= 5'd8) &&
                                (lb_head_after[3] != lb_wr_half) && (lb_tail_after[3] != lb_wr_half) &&
                                (lb_tail_after[2:0] == 3'd7);

    assign lb_can_load_pb0 = pb0_valid && ((lb_cnt_after == 5'd0) || (lb_other_half_only && (pb0_start_off == 3'd0)));
    assign lb_can_load_ic  = !pb0_valid && f1_resp_valid &&
                             ((lb_cnt_after == 5'd0) || (lb_other_half_only && (f1_start_off == 3'd0)));

    // Issue next 128-bit fetch from F0 whenever pb1 is guaranteed free after this cycle (zero drops, zero bubble!)
    logic        f0_want_fetch;
    logic [31:0] f0_issue_pc;
    assign f0_issue_pc   = f1_take_pred ? bp_btb_target : f0_pc;
    assign f0_want_fetch = !frontend_redirect && !f0_halt_fetch && !icache.invalidate &&
                           !(pb1_valid || (pb0_valid && f1_resp_valid)) &&
                           (!f1_ic_inflight || f1_resp_valid);

    assign icache.req_valid  = f0_want_fetch;
    assign icache.req_addr   = f0_issue_pc;
    assign icache.req_cancel = frontend_redirect || (f1_take_pred && 1'b0); // F0 only launches on f1_resp_valid -> no wrong-path in flight!

    // Read u_bp whenever F1 is not stalled on an I$ miss (decouples u_bp from frontend_redirect/icache.req_ready!)
    assign bp_req_en = !(f1_ic_inflight && !icache.resp_valid);
    assign bp_req_pc = f0_issue_pc;

    // Decode Stage -> Rename Buffer (3-slot skid register decouples Decode from Rename for >200 MHz!)
    logic [2:0]     fq_avail;
    logic [15:0]    dec_parcel [0:2];
    logic [31:0]    dec_exp    [0:2];
    logic           dec_ill    [0:2];
    nova_uop_t      dec_uop    [0:2];

    logic           csr_fs_off;
    logic [2:0]     csr_frm;

    assign fq_avail = (fq_count >= 5'd3) ? 3'd3 : fq_count[2:0];

    for (genvar d = 0; d < 3; d++) begin : gen_dec
        logic [FQ_W-1:0] fidx;
        assign fidx       = fq_head[FQ_W-1:0] + FQ_W'(d);
        assign dec_parcel[d] = fq_raw[fidx][15:0];

        nova_decomp u_decomp (
            .parcel  (dec_parcel[d]),
            .instr   (dec_exp[d]),
            .illegal (dec_ill[d])
        );

        nova_decode u_dec (
            .instr          (fq_meta[fidx].is_rvc ? dec_exp[d] : fq_raw[fidx]),
            .is_compressed  (fq_meta[fidx].is_rvc),
            .decomp_illegal (fq_meta[fidx].is_rvc ? dec_ill[d] : 1'b0),
            .fs_off         (csr_fs_off),
            .fcsr_frm       (csr_frm),
            .uop            (dec_uop[d])
        );
    end

    // Helper: identify branch type for BTB/RAS training (00=cond, 01=uncond, 10=call, 11=ret)
    function automatic logic [1:0] classify_br(input nova_uop_t u);
        logic rd_link, rs1_link;
        rd_link  = (u.rd == 5'd1)  || (u.rd == 5'd5);
        rs1_link = (u.rs1 == 5'd1) || (u.rs1 == 5'd5);
        if (u.br_op == BR_JAL) begin
            return rd_link ? 2'b10 : 2'b01;
        end
        else if (u.br_op == BR_JALR) begin
            if (rd_link && rs1_link && (u.rd == u.rs1)) return 2'b10;
            else if (rd_link)                           return 2'b10;
            else if (rs1_link)                          return 2'b11;
            else                                        return 2'b01;
        end
        else begin
            return 2'b00;
        end
    endfunction

    // Pre-decoded dispatch classification flags registered in RN_BUF (zero decode delay in Stage RN!)
    typedef struct packed {
        logic       is_spec;
        logic       is_iiq;
        logic       is_fiq;
        logic       is_ld;
        logic       is_st;
        logic       is_br;
        logic       need_ip;
        logic       need_fp;
        logic       need_b0;
        logic       need_b1;
        logic [1:0] br_type;
    } rn_flags_t;

    rn_flags_t   dec_fl  [0:2];

    always_comb begin
        for (int d = 0; d < 3; d++) begin
            logic [FQ_W-1:0] fidx;
            logic            spec;
            fidx = fq_head[FQ_W-1:0] + FQ_W'(d);
            spec = fq_meta[fidx].fault || dec_uop[d].illegal ||
                   dec_uop[d].serializing || dec_uop[d].is_atomic;
            dec_fl[d].is_spec = spec;
            dec_fl[d].is_iiq  = !spec && (dec_uop[d].fu inside {FU_ALU, FU_BRANCH, FU_MUL, FU_DIV});
            dec_fl[d].is_fiq  = !spec && (dec_uop[d].fu inside {FU_FP_FAST, FU_FP_CVT, FU_FP_FMA, FU_FP_DIV});
            dec_fl[d].is_ld   = !spec && (dec_uop[d].fu == FU_LSU) && dec_uop[d].is_load;
            dec_fl[d].is_st   = !spec && (dec_uop[d].fu == FU_LSU) && dec_uop[d].is_store;
            dec_fl[d].is_br   = !spec && (dec_uop[d].fu == FU_BRANCH);
            dec_fl[d].need_ip = !fq_meta[fidx].fault && !dec_uop[d].illegal &&
                                dec_uop[d].rd_we && !dec_uop[d].rd_is_fp && (dec_uop[d].rd != 5'd0);
            dec_fl[d].need_fp = !fq_meta[fidx].fault && !dec_uop[d].illegal &&
                                dec_uop[d].rd_we && dec_uop[d].rd_is_fp;
            dec_fl[d].need_b0 = (dec_uop[d].fu == FU_BRANCH) ||
                                ((dec_uop[d].fu == FU_ALU) &&
                                 (dec_uop[d].alu_op inside {ALU_CLMUL, ALU_CLMULH, ALU_CLMULR}));
            dec_fl[d].need_b1 = (dec_uop[d].fu inside {FU_MUL, FU_DIV});
            dec_fl[d].br_type = classify_br(dec_uop[d]);
        end
    end

    // Rename input buffer (3 decoded slots, compact-and-refill)
    logic [1:0]  rn_cnt;
    nova_uop_t   rn_uop  [0:2];
    rn_flags_t   rn_fl   [0:2];
    logic [31:0] rn_pc   [0:2];
    logic [31:0] rn_raw  [0:2];
    logic [31:0] rn_ptgt [0:2];
    bp_meta_t    rn_meta [0:2];

    logic [1:0]  rn_disp_cnt; // Number of slots dispatched from rn_buf this cycle (0..3)
    logic [1:0]  fq_pop_cnt;  // Number of slots popped from fq into rn_buf this cycle (0..3)

    // Refill rn_buf from fq whenever rn_buf completely drains (rn_disp_cnt == rn_cnt)
    assign fq_pop_cnt = (!frontend_redirect && (rn_disp_cnt == rn_cnt)) ? fq_avail[1:0] : 2'd0;

    // Frontend Sequential Update (F0, F1, LB, PB, FQ, RN_BUF)
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f0_pc          <= RESET_PC;
            f1_ic_inflight <= 1'b0;
            f1_ic_pc       <= RESET_PC;
            lb_head        <= 4'd0;
            lb_cnt         <= 5'd0;
            lb_wr_half     <= 1'b0;
            for (int i = 0; i < 16; i++) lb_hw[i] <= 16'd0;
            lb_meta[0]     <= '0;
            lb_meta[1]     <= '0;
            pb0_valid      <= 1'b0;
            pb0_data       <= 128'd0;
            pb0_start_off  <= 3'd0;
            pb0_num_hw     <= 4'd0;
            pb0_meta       <= '0;
            pb1_valid      <= 1'b0;
            pb1_data       <= 128'd0;
            pb1_start_off  <= 3'd0;
            pb1_num_hw     <= 4'd0;
            pb1_meta       <= '0;
            fq_head        <= '0;
            fq_tail        <= '0;
            rn_cnt         <= 2'd0;
        end
        else if (frontend_redirect) begin
            f0_pc          <= frontend_redirect_pc;
            f1_ic_inflight <= 1'b0;
            lb_head        <= 4'd0;
            lb_cnt         <= 5'd0;
            lb_wr_half     <= 1'b0;
            pb0_valid      <= 1'b0;
            pb1_valid      <= 1'b0;
            fq_head        <= '0;
            fq_tail        <= '0;
            rn_cnt         <= 2'd0;
        end
        else begin
            // 1. F0 -> F1 launch
            if (f0_want_fetch && icache.req_ready) begin
                f1_ic_inflight <= 1'b1;
                f1_ic_pc       <= f0_issue_pc;
                f0_pc          <= {f0_issue_pc[31:4] + 28'd1, 4'd0};
            end
            else if (f1_resp_valid) begin
                f1_ic_inflight <= 1'b0;
                if (f1_take_pred) begin
                    f0_pc <= bp_btb_target;
                end
            end

            // 2. Push extracted instructions into FQ
            for (int s = 0; s < 3; s++) begin
                if (ext_v[s]) begin
                    logic [FQ_W-1:0] widx;
                    widx                 = fq_tail[FQ_W-1:0] + FQ_W'(s);
                    fq_pc[widx]          <= ext_pc[s];
                    fq_raw[widx]         <= ext_raw[s];
                    fq_pred_target[widx] <= ext_ptgt[s];
                    fq_meta[widx]        <= ext_meta[s];
                end
            end
            fq_tail <= fq_tail + (FQ_W+1)'(ext_cnt);

            // 3. Update LB & 2-entry Prefetch FIFO (pb0 -> pb1)
            if (lb_can_load_pb0) begin
                logic half_sel;
                half_sel = (lb_cnt_after == 5'd0) ? 1'b0 : lb_wr_half;
                for (int h = 0; h < 8; h++) begin
                    lb_hw[{half_sel, 3'(h)}] <= pb0_data[h*16 +: 16];
                end
                lb_meta[half_sel] <= pb0_meta;
                lb_wr_half        <= !half_sel;
                if (lb_cnt_after == 5'd0) begin
                    lb_head <= {half_sel, pb0_start_off};
                    lb_cnt  <= {1'b0, pb0_num_hw};
                end
                else begin
                    lb_head <= lb_head_after;
                    lb_cnt  <= lb_cnt_after + {1'b0, pb0_num_hw};
                end
                if (pb1_valid) begin
                    pb0_valid     <= 1'b1;
                    pb0_data      <= pb1_data;
                    pb0_start_off <= pb1_start_off;
                    pb0_num_hw    <= pb1_num_hw;
                    pb0_meta      <= pb1_meta;
                    if (f1_resp_valid) begin
                        pb1_valid     <= 1'b1;
                        pb1_data      <= icache.resp_data;
                        pb1_start_off <= f1_start_off;
                        pb1_num_hw    <= f1_num_hw;
                        pb1_meta      <= f1_in_meta;
                    end
                    else begin
                        pb1_valid <= 1'b0;
                    end
                end
                else if (f1_resp_valid) begin
                    pb0_valid     <= 1'b1;
                    pb0_data      <= icache.resp_data;
                    pb0_start_off <= f1_start_off;
                    pb0_num_hw    <= f1_num_hw;
                    pb0_meta      <= f1_in_meta;
                    pb1_valid     <= 1'b0;
                end
                else begin
                    pb0_valid <= 1'b0;
                    pb1_valid <= 1'b0;
                end
            end
            else if (lb_can_load_ic) begin
                logic half_sel;
                half_sel = (lb_cnt_after == 5'd0) ? 1'b0 : lb_wr_half;
                for (int h = 0; h < 8; h++) begin
                    lb_hw[{half_sel, 3'(h)}] <= icache.resp_data[h*16 +: 16];
                end
                lb_meta[half_sel] <= f1_in_meta;
                lb_wr_half        <= !half_sel;
                if (lb_cnt_after == 5'd0) begin
                    lb_head <= {half_sel, f1_start_off};
                    lb_cnt  <= {1'b0, f1_num_hw};
                end
                else begin
                    lb_head <= lb_head_after;
                    lb_cnt  <= lb_cnt_after + {1'b0, f1_num_hw};
                end
            end
            else begin
                lb_head <= lb_head_after;
                lb_cnt  <= lb_cnt_after;
                if (f1_resp_valid) begin
                    if (!pb0_valid) begin
                        pb0_valid     <= 1'b1;
                        pb0_data      <= icache.resp_data;
                        pb0_start_off <= f1_start_off;
                        pb0_num_hw    <= f1_num_hw;
                        pb0_meta      <= f1_in_meta;
                    end
                    else begin
                        pb1_valid     <= 1'b1;
                        pb1_data      <= icache.resp_data;
                        pb1_start_off <= f1_start_off;
                        pb1_num_hw    <= f1_num_hw;
                        pb1_meta      <= f1_in_meta;
                    end
                end
            end

            // 4. Pop FQ into RN_BUF (or shift remaining slots)
            if (rn_disp_cnt == rn_cnt) begin
                fq_head <= fq_head + (FQ_W+1)'(fq_pop_cnt);
                rn_cnt  <= fq_pop_cnt;
                for (int d = 0; d < 3; d++) begin
                    logic [FQ_W-1:0] fidx;
                    fidx       = fq_head[FQ_W-1:0] + FQ_W'(d);
                    rn_uop[d]  <= dec_uop[d];
                    rn_fl[d]   <= dec_fl[d];
                    rn_pc[d]   <= fq_pc[fidx];
                    rn_raw[d]  <= fq_raw[fidx];
                    rn_ptgt[d] <= fq_pred_target[fidx];
                    rn_meta[d] <= fq_meta[fidx];
                end
            end
            else if (rn_disp_cnt != 2'd0) begin
                rn_cnt <= rn_cnt - rn_disp_cnt;
                if (rn_disp_cnt == 2'd1) begin
                    rn_uop[0]  <= rn_uop[1];  rn_fl[0]  <= rn_fl[1];  rn_pc[0]  <= rn_pc[1];  rn_raw[0]  <= rn_raw[1];
                    rn_ptgt[0] <= rn_ptgt[1]; rn_meta[0]<= rn_meta[1];
                    rn_uop[1]  <= rn_uop[2];  rn_fl[1]  <= rn_fl[2];  rn_pc[1]  <= rn_pc[2];  rn_raw[1]  <= rn_raw[2];
                    rn_ptgt[1] <= rn_ptgt[2]; rn_meta[1]<= rn_meta[2];
                end
                else begin
                    rn_uop[0]  <= rn_uop[2];  rn_fl[0]  <= rn_fl[2];  rn_pc[0]  <= rn_pc[2];  rn_raw[0]  <= rn_raw[2];
                    rn_ptgt[0] <= rn_ptgt[2]; rn_meta[0]<= rn_meta[2];
                end
            end
        end
    end

    // =========================================================================
    // Architectural & Speculative Rename State, Checkpoints, Ready Vectors & ROB
    // =========================================================================
    // Speculative & Committed RATs (Int: x1..x31, x0->P0; FP: f0..f31)
    logic [PRF_W-1:0] irat  [0:31];
    logic [PRF_W-1:0] crat  [0:31];
    logic [PRF_W-1:0] frat  [0:31];
    logic [PRF_W-1:0] fcrat [0:31];

    // 32-Entry Circular Free-List FIFOs (ROB_N <= 29 guarantees >= 3 free PRFs every cycle!)
    // Eliminates 64-bit bitmask priority encoders & 64-bit checkpoint free-mask storage.
    logic [PRF_W-1:0] int_fl           [0:31];
    logic [5:0]       int_fl_head;
    logic [5:0]       arch_int_fl_head;
    logic [5:0]       int_fl_tail;

    logic [PRF_W-1:0] fp_fl            [0:31];
    logic [5:0]       fp_fl_head;
    logic [5:0]       arch_fp_fl_head;
    logic [5:0]       fp_fl_tail;

    // Authoritative non-speculative PRF ready bitvectors & 1-cycle-early registered ready bitvectors
    logic [PRF_N-1:0] int_prf_rdy;
    logic [PRF_N-1:0] fp_prf_rdy;
    logic [PRF_N-1:0] int_early_rdy;
    logic [PRF_N-1:0] fp_early_rdy;

    // 2-Entry Branch Checkpoint Stack (stores 6-bit FIFO heads + branch ptgt/meta!)
    logic [CKPT_N-1:0] active_br_mask;
    logic [PRF_W-1:0]  ckpt_irat        [0:CKPT_N-1][0:31];
    logic [PRF_W-1:0]  ckpt_frat        [0:CKPT_N-1][0:31];
    logic [5:0]        ckpt_int_fl_head [0:CKPT_N-1];
    logic [5:0]        ckpt_fp_fl_head  [0:CKPT_N-1];
    logic [ROB_W:0]    ckpt_rob_tail    [0:CKPT_N-1];
    logic [STQ_W:0]    ckpt_stq_tail    [0:CKPT_N-1];
    logic [LDQ_W:0]    ckpt_ldq_tail    [0:CKPT_N-1];
    logic [CKPT_N-1:0] ckpt_br_mask     [0:CKPT_N-1];
    logic [31:0]       ckpt_ptgt        [0:CKPT_N-1];
    bp_meta_t          ckpt_meta        [0:CKPT_N-1];

    // 32-Entry Circular Reorder Buffer (separate arrays -> clean timing & Verilator-safe!)
    logic [ROB_N-1:0] rob_valid;
    logic [ROB_N-1:0] rob_done;
    logic [ROB_N-1:0] rob_trap;
    logic [ROB_N-1:0] rob_replay;     // RVWMO CoRR snoop-hit load replay
    logic [ROB_N-1:0] rob_is_serial;
    logic [ROB_N-1:0] rob_is_store;
    logic [ROB_N-1:0] rob_is_load;
    logic [ROB_N-1:0] rob_is_branch;
    logic [ROB_N-1:0] rob_br_is_cond;
    logic [ROB_N-1:0] rob_br_taken;
    logic [ROB_N-1:0] rob_rd_we;
    logic [ROB_N-1:0] rob_rd_is_fp;
    logic [ROB_N-1:0] rob_fp_dirty;
    logic [ROB_N-1:0] rob_fflags_we;
    logic [ROB_N-1:0] rob_is_rvc;

    logic [3:0]       rob_br_mask   [0:ROB_N-1];
    logic [1:0]       rob_br_type   [0:ROB_N-1];
    logic [4:0]       rob_rd        [0:ROB_N-1];
    logic [PRF_W-1:0] rob_prd       [0:ROB_N-1];
    logic [PRF_W-1:0] rob_old_prd   [0:ROB_N-1];
    logic [4:0]       rob_fflags    [0:ROB_N-1];
    logic [4:0]       rob_tcause    [0:ROB_N-1];
    logic [31:0]      rob_pc        [0:ROB_N-1];
    logic [31:0]      rob_tval      [0:ROB_N-1];

    logic [ROB_W:0]   rob_head;
    logic [ROB_W:0]   rob_tail;
    logic [ROB_W:0]   rob_count;
    logic [ROB_W:0]   rob_free_r;

    assign rob_count = rob_tail - rob_head;

    // 1-Entry Serializing Instruction Buffer (CSR, SYSTEM, FENCE, FENCE.I, WFI, LR/SC/AMO, Fault/Illegal)
    logic             rn_serial_inflight;
    logic [ROB_W-1:0] ser_rob_idx;
    nova_uop_t        ser_uop;
    logic [31:0]      ser_pc;
    logic [31:0]      ser_raw;
    logic [PRF_W-1:0] ser_prs1;
    logic [PRF_W-1:0] ser_prs2;
    logic [PRF_W-1:0] ser_prd;
    logic             ser_fault;
    logic             ser_fault_hi;
    logic             ser_is_rvc;

    // =========================================================================
    // Issue Queues & Load/Store Queues State Declarations
    // =========================================================================
    // 9-Entry 3-Bank Integer Issue Queue (Bank 0={0..2}->Pipe0, Bank 1={3..5}->Pipe1, Bank 2={6..8}->Pipe2)
    logic [INT_IQ_N-1:0] int_iq_v;
    logic [INT_IQ_N-1:0] int_iq_issued;    // 1 while op is in RF waiting to confirm (no load miss)
    logic [3:0]          int_iq_brmask  [0:INT_IQ_N-1];
    fu_kind_t            int_iq_fu      [0:INT_IQ_N-1];
    alu_op_t             int_iq_alu_op  [0:INT_IQ_N-1];
    br_op_t              int_iq_br_op   [0:2]; // Bank 0 only (slots 0..2)
    md_op_t              int_iq_md_op   [0:2]; // Bank 1 only (slots 3..5)
    logic                int_iq_use_pc  [0:INT_IQ_N-1];
    logic                int_iq_use_imm [0:INT_IQ_N-1];
    logic                int_iq_rs1_u   [0:INT_IQ_N-1];
    logic                int_iq_rs2_u   [0:INT_IQ_N-1];
    logic [PRF_W-1:0]    int_iq_prs1    [0:INT_IQ_N-1];
    logic [PRF_W-1:0]    int_iq_prs2    [0:INT_IQ_N-1];
    logic                int_iq_rd_we   [0:INT_IQ_N-1];
    logic [PRF_W-1:0]    int_iq_prd     [0:INT_IQ_N-1];
    logic [ROB_W-1:0]    int_iq_rob     [0:INT_IQ_N-1];
    logic [1:0]          int_iq_cid     [0:2]; // Bank 0 only: Checkpoint ID for FU_BRANCH
    logic [1:0]          int_iq_btype   [0:2]; // Bank 0 only: 00=cond,01=uncond,10=call,11=ret
    logic [31:0]         int_iq_imm     [0:INT_IQ_N-1];
    logic [31:0]         int_iq_pc      [0:INT_IQ_N-1];

    // 10-Entry Floating-Point Issue Queue
    logic [FP_IQ_N-1:0]  fp_iq_v;
    logic [FP_IQ_N-1:0]  fp_iq_issued;
    logic [FP_IQ_N-1:0]  fp_iq_spec_ld0;
    logic [FP_IQ_N-1:0]  fp_iq_spec_ld1;
    logic [3:0]          fp_iq_brmask   [0:FP_IQ_N-1];
    fu_kind_t            fp_iq_fu       [0:FP_IQ_N-1];
    fpu_op_t             fp_iq_fpu_op   [0:FP_IQ_N-1];
    logic                fp_iq_dbl      [0:FP_IQ_N-1];
    logic [2:0]          fp_iq_rm       [0:FP_IQ_N-1];
    logic [4:0]          fp_iq_fli      [0:FP_IQ_N-1];
    logic                fp_iq_rs1_u    [0:FP_IQ_N-1];
    logic                fp_iq_rs1_fp   [0:FP_IQ_N-1];
    logic                fp_iq_rs2_u    [0:FP_IQ_N-1];
    logic                fp_iq_rs2_fp   [0:FP_IQ_N-1];
    logic                fp_iq_rs3_u    [0:FP_IQ_N-1];
    logic [PRF_W-1:0]    fp_iq_prs1     [0:FP_IQ_N-1];
    logic [PRF_W-1:0]    fp_iq_prs2     [0:FP_IQ_N-1];
    logic [PRF_W-1:0]    fp_iq_prs3     [0:FP_IQ_N-1];
    logic                fp_iq_rd_we    [0:FP_IQ_N-1];
    logic                fp_iq_rd_fp    [0:FP_IQ_N-1];
    logic [PRF_W-1:0]    fp_iq_prd      [0:FP_IQ_N-1];
    logic [ROB_W-1:0]    fp_iq_rob      [0:FP_IQ_N-1];

    // 16-Entry Circular Load Queue (in program order: ldq_head .. ldq_tail)
    logic [LDQ_N-1:0]    ldq_v;
    logic [LDQ_N-1:0]    ldq_issued;      // In RF/AGU/M1/MissWait right now
    logic [LDQ_N-1:0]    ldq_done;        // Data produced (or trapped)
    logic [LDQ_N-1:0]    ldq_spec_ld0;
    logic [LDQ_N-1:0]    ldq_spec_ld1;
    logic [LDQ_N-1:0]    ldq_retry_p0;    // Port 1 missed/split -> must use Port 0
    logic [LDQ_N-1:0]    ldq_need_head;   // Uncached/MMIO -> must wait for rob_head & stq_empty
    logic [LDQ_N-1:0]    ldq_in_ram;      // Recorded at AGU for CoRR snoop check
    logic [3:0]          ldq_brmask     [0:LDQ_N-1];
    lsu_op_t             ldq_op         [0:LDQ_N-1];
    logic [PRF_W-1:0]    ldq_prs1       [0:LDQ_N-1];
    logic                ldq_rd_we      [0:LDQ_N-1];
    logic                ldq_rd_fp      [0:LDQ_N-1];
    logic [PRF_W-1:0]    ldq_prd        [0:LDQ_N-1];
    logic [ROB_W-1:0]    ldq_rob        [0:LDQ_N-1];
    logic [STQ_W:0]      ldq_stq_color  [0:LDQ_N-1]; // stq_tail at rename time
    logic [31:0]         ldq_imm        [0:LDQ_N-1];
    logic [31:0]         ldq_addr       [0:LDQ_N-1];
    logic [LDQ_W:0]      ldq_head;
    logic [LDQ_W:0]      ldq_tail;
    logic [LDQ_W:0]      ldq_count;
    logic [LDQ_W:0]      ldq_free_r;

    assign ldq_count = ldq_tail - ldq_head;

    // 8-Entry Circular Store Queue (stq_head .. stq_commit = committed RAM stores;
    //                               stq_commit .. stq_tail = speculative stores)
    logic [STQ_N-1:0]    stq_v;
    logic [STQ_N-1:0]    stq_addr_v;
    logic [STQ_N-1:0]    stq_data_v;
    logic [STQ_N-1:0]    stq_agu_issued;
    logic [STQ_N-1:0]    stq_dat_issued;
    logic [STQ_N-1:0]    stq_committed;
    logic [STQ_N-1:0]    stq_misaligned;
    logic [3:0]          stq_brmask     [0:STQ_N-1];
    lsu_op_t             stq_op         [0:STQ_N-1];
    logic [PRF_W-1:0]    stq_prs1       [0:STQ_N-1];
    logic [PRF_W-1:0]    stq_prs2       [0:STQ_N-1];
    logic                stq_rs2_fp     [0:STQ_N-1];
    logic [ROB_W-1:0]    stq_rob        [0:STQ_N-1];
    logic [31:0]         stq_imm        [0:STQ_N-1];
    logic [31:0]         stq_addr       [0:STQ_N-1];
    logic [63:0]         stq_raw_data   [0:STQ_N-1]; // Raw unshifted store data
    logic [STQ_W:0]      stq_head;
    logic [STQ_W:0]      stq_commit;
    logic [STQ_W:0]      stq_tail;
    logic [STQ_W:0]      stq_count;
    logic [STQ_W:0]      stq_free_r;
    logic                stq_empty;
    logic                stq_has_committed;
    logic [1:0]          alu_bank_rr;

    assign stq_count         = stq_tail - stq_head;
    assign stq_empty         = (stq_head == stq_tail);
    assign stq_has_committed = (stq_head != stq_commit);

    // =========================================================================
    // Stage RN: Parallel 3-Wide Rename, Checkpoint Allocation & Dispatch
    // =========================================================================
    logic [5:0] rn_free_int_id [0:2];
    logic [5:0] rn_free_fp_id  [0:2];

    assign rn_free_int_id[0] = int_fl[int_fl_head[4:0]];
    assign rn_free_int_id[1] = int_fl[int_fl_head[4:0] + 5'd1];
    assign rn_free_int_id[2] = int_fl[int_fl_head[4:0] + 5'd2];

    assign rn_free_fp_id[0]  = fp_fl[fp_fl_head[4:0]];
    assign rn_free_fp_id[1]  = fp_fl[fp_fl_head[4:0] + 5'd1];
    assign rn_free_fp_id[2]  = fp_fl[fp_fl_head[4:0] + 5'd2];

    logic [1:0] rn_free_fiq_cnt;
    logic [3:0] rn_free_fiq_id [0:2];

    logic       rn_ckpt_has_free;
    logic [1:0] rn_ckpt_free_id;

    always_comb begin
        find3_free12({{(12-FP_IQ_N){1'b0}}, ~fp_iq_v}, rn_free_fiq_cnt, rn_free_fiq_id[0], rn_free_fiq_id[1], rn_free_fiq_id[2]);

        rn_ckpt_has_free = 1'b0;
        rn_ckpt_free_id  = 2'd0;
        for (int c = CKPT_N - 1; c >= 0; c--) begin
            if (!active_br_mask[c]) begin
                rn_ckpt_has_free = 1'b1;
                rn_ckpt_free_id  = 2'(c);
            end
        end
    end

    // Per-bank free count and 1st/2nd/3rd free local slot (1 LUT3 per bank, parallel!)
    logic [1:0] bk_cnt [0:2];
    logic [1:0] bk_s0  [0:2];
    logic [1:0] bk_s1  [0:2];
    logic [1:0] bk_s2  [0:2];

    always_comb begin
        for (int b = 0; b < 3; b++) begin
            logic [2:0] fm;
            fm        = ~int_iq_v[3*b +: 3];
            bk_cnt[b] = {1'b0, fm[0]} + {1'b0, fm[1]} + {1'b0, fm[2]};
            case (fm)
                3'b000:  begin bk_s0[b] = 2'd0; bk_s1[b] = 2'd0; bk_s2[b] = 2'd0; end
                3'b001:  begin bk_s0[b] = 2'd0; bk_s1[b] = 2'd0; bk_s2[b] = 2'd0; end
                3'b010:  begin bk_s0[b] = 2'd1; bk_s1[b] = 2'd0; bk_s2[b] = 2'd0; end
                3'b011:  begin bk_s0[b] = 2'd0; bk_s1[b] = 2'd1; bk_s2[b] = 2'd0; end
                3'b100:  begin bk_s0[b] = 2'd2; bk_s1[b] = 2'd0; bk_s2[b] = 2'd0; end
                3'b101:  begin bk_s0[b] = 2'd0; bk_s1[b] = 2'd2; bk_s2[b] = 2'd0; end
                3'b110:  begin bk_s0[b] = 2'd1; bk_s1[b] = 2'd2; bk_s2[b] = 2'd0; end
                default: begin bk_s0[b] = 2'd0; bk_s1[b] = 2'd1; bk_s2[b] = 2'd2; end
            endcase
        end
    end

    logic [2:0]       disp_v;
    logic [PRF_W-1:0] rn_prs1    [0:2];
    logic [PRF_W-1:0] rn_prs2    [0:2];
    logic [PRF_W-1:0] rn_prs3    [0:2];
    logic [PRF_W-1:0] rn_prd     [0:2];
    logic [PRF_W-1:0] rn_old_prd [0:2];
    logic [3:0]       rn_iiq_slot[0:2];
    logic [3:0]       rn_fiq_slot[0:2];
    logic [LDQ_W-1:0] rn_ldq_idx [0:2];
    logic [STQ_W-1:0] rn_stq_idx [0:2];
    logic [STQ_W:0]   rn_stq_col [0:2]; // stq_tail seen by each load
    logic [ROB_W-1:0] rn_rob_idx [0:2];

    logic             rn_disp_serial;
    logic             rn_disp_has_br;
    logic [1:0]       rn_disp_br_slot;
    logic [1:0]       rn_int_alloc_cnt;
    logic [1:0]       rn_fp_alloc_cnt;
    logic [1:0]       rn_ld_alloc_cnt;
    logic [1:0]       rn_st_alloc_cnt;

    // Post-rename speculative RAT (used both for normal update and checkpoint save!)
    logic [PRF_W-1:0] rn_next_irat [0:31];
    logic [PRF_W-1:0] rn_next_frat [0:31];

    // Stall rename if ROB is waiting on a pending interrupt at rob_head
    logic csr_irq_pending;
    logic rn_stall_global;
    assign rn_stall_global = frontend_redirect || rn_serial_inflight || csr_irq_pending;

    // Fully parallel 3-slot rename & dispatch (zero s=0->s=1->s=2 bank-update cascade!)
    always_comb begin
        logic [1:0] pref [0:2];
        logic [1:0] tbank [0:2];
        logic [1:0] k_same [0:2];
        logic [1:0] c_ip_pre [0:2];
        logic [1:0] c_fp_pre [0:2];
        logic [1:0] c_fiq_pre [0:2];
        logic [1:0] c_ld_pre [0:2];
        logic [1:0] c_st_pre [0:2];
        logic [2:0] br_before;
        logic [2:0] ok_iiq;
        logic [2:0] ok_slot;
        logic [PRF_W-1:0] base_p1 [0:2];
        logic [PRF_W-1:0] base_p2 [0:2];
        logic [PRF_W-1:0] base_p3 [0:2];
        logic [PRF_W-1:0] base_old [0:2];

        // Assign each slot's Int IQ bank independently in parallel:
        // keep Bank 0 clear for branches when < 3 ALUs dispatch, while still spreading 3 ALUs across 2, 1, 0!
        pref[0] = 2'd2;
        pref[1] = 2'd1;
        pref[2] = 2'd0;

        for (int s = 0; s < 3; s++) begin
            logic [1:0] p0, p1, p2;
            p0 = pref[s];
            p1 = (s == 0) ? 2'd1 : 2'd2;
            p2 = (s == 0) ? 2'd0 : ((s == 1) ? 2'd0 : 2'd1);
            if (rn_fl[s].need_b0) begin
                tbank[s] = 2'd0;
            end
            else if (rn_fl[s].need_b1) begin
                tbank[s] = 2'd1;
            end
            else if (bk_cnt[p0] != 2'd0) begin
                tbank[s] = p0;
            end
            else if (bk_cnt[p1] != 2'd0) begin
                tbank[s] = p1;
            end
            else begin
                tbank[s] = p2;
            end
        end

        k_same[0] = 2'd0;
        k_same[1] = (rn_fl[0].is_iiq && (tbank[0] == tbank[1])) ? 2'd1 : 2'd0;
        k_same[2] = ((rn_fl[0].is_iiq && (tbank[0] == tbank[2])) ? 2'd1 : 2'd0) +
                    ((rn_fl[1].is_iiq && (tbank[1] == tbank[2])) ? 2'd1 : 2'd0);

        c_ip_pre[0]  = 2'd0;
        c_ip_pre[1]  = {1'b0, rn_fl[0].need_ip};
        c_ip_pre[2]  = {1'b0, rn_fl[0].need_ip} + {1'b0, rn_fl[1].need_ip};

        c_fp_pre[0]  = 2'd0;
        c_fp_pre[1]  = {1'b0, rn_fl[0].need_fp};
        c_fp_pre[2]  = {1'b0, rn_fl[0].need_fp} + {1'b0, rn_fl[1].need_fp};

        c_fiq_pre[0] = 2'd0;
        c_fiq_pre[1] = {1'b0, rn_fl[0].is_fiq};
        c_fiq_pre[2] = {1'b0, rn_fl[0].is_fiq} + {1'b0, rn_fl[1].is_fiq};

        c_ld_pre[0]  = 2'd0;
        c_ld_pre[1]  = {1'b0, rn_fl[0].is_ld};
        c_ld_pre[2]  = {1'b0, rn_fl[0].is_ld} + {1'b0, rn_fl[1].is_ld};

        c_st_pre[0]  = 2'd0;
        c_st_pre[1]  = {1'b0, rn_fl[0].is_st};
        c_st_pre[2]  = {1'b0, rn_fl[0].is_st} + {1'b0, rn_fl[1].is_st};

        br_before[0] = 1'b0;
        br_before[1] = rn_fl[0].is_br;
        br_before[2] = rn_fl[0].is_br || rn_fl[1].is_br;

        for (int s = 0; s < 3; s++) begin
            logic [1:0] loc_s;
            ok_iiq[s]      = !rn_fl[s].is_iiq || (bk_cnt[tbank[s]] > k_same[s]);
            loc_s          = (k_same[s] == 2'd0) ? bk_s0[tbank[s]] :
                             ((k_same[s] == 2'd1) ? bk_s1[tbank[s]] : bk_s2[tbank[s]]);
            rn_iiq_slot[s] = (tbank[s] == 2'd0) ? {2'd0, loc_s} :
                             ((tbank[s] == 2'd1) ? (4'd3 + {2'd0, loc_s}) : (4'd6 + {2'd0, loc_s}));
            rn_fiq_slot[s] = rn_free_fiq_id[c_fiq_pre[s]];
            rn_prd[s]      = rn_fl[s].need_ip ? rn_free_int_id[c_ip_pre[s]] :
                             (rn_fl[s].need_fp ? rn_free_fp_id[c_fp_pre[s]] : 6'd0);
            rn_ldq_idx[s]  = ldq_tail[LDQ_W-1:0] + LDQ_W'(c_ld_pre[s]);
            rn_stq_idx[s]  = stq_tail[STQ_W-1:0] + STQ_W'(c_st_pre[s]);
            rn_stq_col[s]  = stq_tail + (STQ_W+1)'(c_st_pre[s]);
            rn_rob_idx[s]  = rob_tail[ROB_W-1:0] + ROB_W'(s);
            base_p1[s]     = rn_uop[s].rs1_is_fp ? frat[rn_uop[s].rs1] : irat[rn_uop[s].rs1];
            base_p2[s]     = rn_uop[s].rs2_is_fp ? frat[rn_uop[s].rs2] : irat[rn_uop[s].rs2];
            base_p3[s]     = frat[rn_uop[s].rs3];
            base_old[s]    = rn_fl[s].need_fp ? frat[rn_uop[s].rd] : irat[rn_uop[s].rd];

            ok_slot[s]     = !rn_stall_global && (2'(s) < rn_cnt) &&
                             !rn_fl[0].is_spec && !rn_fl[s].is_spec && !br_before[s] &&
                             (rob_free_r > (ROB_W+1)'(s)) &&
                             ok_iiq[s] &&
                             (!rn_fl[s].is_fiq || (c_fiq_pre[s] < rn_free_fiq_cnt)) &&
                             (!rn_fl[s].is_ld  || ((LDQ_W+1)'(c_ld_pre[s]) < ldq_free_r)) &&
                             (!rn_fl[s].is_st  || ((STQ_W+1)'(c_st_pre[s]) < stq_free_r)) &&
                             (!rn_fl[s].is_br  || rn_ckpt_has_free);
        end

        rn_disp_serial   = !rn_stall_global && (rn_cnt != 2'd0) && rn_fl[0].is_spec && (rob_free_r >= (ROB_W+1)'(1));
        disp_v[0]        = rn_disp_serial || ok_slot[0];
        disp_v[1]        = ok_slot[0] && ok_slot[1];
        disp_v[2]        = ok_slot[0] && ok_slot[1] && ok_slot[2];
        rn_disp_cnt      = disp_v[2] ? 2'd3 : (disp_v[1] ? 2'd2 : (disp_v[0] ? 2'd1 : 2'd0));

        rn_int_alloc_cnt = {1'b0, disp_v[0] && rn_fl[0].need_ip} +
                           {1'b0, disp_v[1] && rn_fl[1].need_ip} +
                           {1'b0, disp_v[2] && rn_fl[2].need_ip};
        rn_fp_alloc_cnt  = {1'b0, disp_v[0] && rn_fl[0].need_fp} +
                           {1'b0, disp_v[1] && rn_fl[1].need_fp} +
                           {1'b0, disp_v[2] && rn_fl[2].need_fp};
        rn_ld_alloc_cnt  = rn_disp_serial ? 2'd0 : (
                           {1'b0, disp_v[0] && rn_fl[0].is_ld} +
                           {1'b0, disp_v[1] && rn_fl[1].is_ld} +
                           {1'b0, disp_v[2] && rn_fl[2].is_ld});
        rn_st_alloc_cnt  = rn_disp_serial ? 2'd0 : (
                           {1'b0, disp_v[0] && rn_fl[0].is_st} +
                           {1'b0, disp_v[1] && rn_fl[1].is_st} +
                           {1'b0, disp_v[2] && rn_fl[2].is_st});
        rn_disp_has_br   = !rn_disp_serial &&
                           ((disp_v[0] && rn_fl[0].is_br) ||
                            (disp_v[1] && rn_fl[1].is_br) ||
                            (disp_v[2] && rn_fl[2].is_br));
        rn_disp_br_slot  = (disp_v[0] && rn_fl[0].is_br) ? 2'd0 :
                           ((disp_v[1] && rn_fl[1].is_br) ? 2'd1 : 2'd2);

        // Parallel RAT read + tiny intra-group bypass (independent of disp_v!)
        rn_prs1[0]    = base_p1[0];
        rn_prs2[0]    = base_p2[0];
        rn_prs3[0]    = base_p3[0];
        rn_old_prd[0] = base_old[0];

        rn_prs1[1]    = (!rn_uop[1].rs1_is_fp && rn_fl[0].need_ip && (rn_uop[1].rs1 == rn_uop[0].rd)) ? rn_prd[0] :
                        ( rn_uop[1].rs1_is_fp && rn_fl[0].need_fp && (rn_uop[1].rs1 == rn_uop[0].rd)) ? rn_prd[0] : base_p1[1];
        rn_prs2[1]    = (!rn_uop[1].rs2_is_fp && rn_fl[0].need_ip && (rn_uop[1].rs2 == rn_uop[0].rd)) ? rn_prd[0] :
                        ( rn_uop[1].rs2_is_fp && rn_fl[0].need_fp && (rn_uop[1].rs2 == rn_uop[0].rd)) ? rn_prd[0] : base_p2[1];
        rn_prs3[1]    = (rn_fl[0].need_fp && (rn_uop[1].rs3 == rn_uop[0].rd)) ? rn_prd[0] : base_p3[1];
        rn_old_prd[1] = (rn_fl[1].need_ip && rn_fl[0].need_ip && (rn_uop[1].rd == rn_uop[0].rd)) ? rn_prd[0] :
                        (rn_fl[1].need_fp && rn_fl[0].need_fp && (rn_uop[1].rd == rn_uop[0].rd)) ? rn_prd[0] : base_old[1];

        rn_prs1[2]    = (!rn_uop[2].rs1_is_fp && rn_fl[1].need_ip && (rn_uop[2].rs1 == rn_uop[1].rd)) ? rn_prd[1] :
                        ( rn_uop[2].rs1_is_fp && rn_fl[1].need_fp && (rn_uop[2].rs1 == rn_uop[1].rd)) ? rn_prd[1] :
                        (!rn_uop[2].rs1_is_fp && rn_fl[0].need_ip && (rn_uop[2].rs1 == rn_uop[0].rd)) ? rn_prd[0] :
                        ( rn_uop[2].rs1_is_fp && rn_fl[0].need_fp && (rn_uop[2].rs1 == rn_uop[0].rd)) ? rn_prd[0] : base_p1[2];
        rn_prs2[2]    = (!rn_uop[2].rs2_is_fp && rn_fl[1].need_ip && (rn_uop[2].rs2 == rn_uop[1].rd)) ? rn_prd[1] :
                        ( rn_uop[2].rs2_is_fp && rn_fl[1].need_fp && (rn_uop[2].rs2 == rn_uop[1].rd)) ? rn_prd[1] :
                        (!rn_uop[2].rs2_is_fp && rn_fl[0].need_ip && (rn_uop[2].rs2 == rn_uop[0].rd)) ? rn_prd[0] :
                        ( rn_uop[2].rs2_is_fp && rn_fl[0].need_fp && (rn_uop[2].rs2 == rn_uop[0].rd)) ? rn_prd[0] : base_p2[2];
        rn_prs3[2]    = (rn_fl[1].need_fp && (rn_uop[2].rs3 == rn_uop[1].rd)) ? rn_prd[1] :
                        (rn_fl[0].need_fp && (rn_uop[2].rs3 == rn_uop[0].rd)) ? rn_prd[0] : base_p3[2];
        rn_old_prd[2] = (rn_fl[2].need_ip && rn_fl[1].need_ip && (rn_uop[2].rd == rn_uop[1].rd)) ? rn_prd[1] :
                        (rn_fl[2].need_fp && rn_fl[1].need_fp && (rn_uop[2].rd == rn_uop[1].rd)) ? rn_prd[1] :
                        (rn_fl[2].need_ip && rn_fl[0].need_ip && (rn_uop[2].rd == rn_uop[0].rd)) ? rn_prd[0] :
                        (rn_fl[2].need_fp && rn_fl[0].need_fp && (rn_uop[2].rd == rn_uop[0].rd)) ? rn_prd[0] : base_old[2];

        for (int r = 0; r < 32; r++) begin
            if (disp_v[2] && rn_fl[2].need_ip && (rn_uop[2].rd == 5'(r)))      rn_next_irat[r] = rn_prd[2];
            else if (disp_v[1] && rn_fl[1].need_ip && (rn_uop[1].rd == 5'(r))) rn_next_irat[r] = rn_prd[1];
            else if (disp_v[0] && rn_fl[0].need_ip && (rn_uop[0].rd == 5'(r))) rn_next_irat[r] = rn_prd[0];
            else                                                               rn_next_irat[r] = irat[r];

            if (disp_v[2] && rn_fl[2].need_fp && (rn_uop[2].rd == 5'(r)))      rn_next_frat[r] = rn_prd[2];
            else if (disp_v[1] && rn_fl[1].need_fp && (rn_uop[1].rd == 5'(r))) rn_next_frat[r] = rn_prd[1];
            else if (disp_v[0] && rn_fl[0].need_fp && (rn_uop[0].rd == 5'(r))) rn_next_frat[r] = rn_prd[0];
            else                                                               rn_next_frat[r] = frat[r];
        end
    end

    // =========================================================================
    // Execution Pipeline Stage Registers (RF, EX, M1, WB) & Multi-Cycle Tracking
    // =========================================================================
    // Writeback buses (registered results -> drive PRF writes & EX-stage bypass!)
    logic [4:0]       wb_int_we;
    logic [PRF_W-1:0] wb_int_prd  [0:4];
    logic [31:0]      wb_int_val  [0:4];

    logic [3:0]       wb_fp_we;
    logic [PRF_W-1:0] wb_fp_prd   [0:3];
    logic [63:0]      wb_fp_val   [0:3];

    // Pipe 0 (ALU0 + Branch): RF -> EX
    logic             rf_a0_v, rf_a0_spec_ld0, rf_a0_spec_ld1;
    logic [3:0]       rf_a0_iq, rf_a0_brmask;
    fu_kind_t         rf_a0_fu;
    alu_op_t          rf_a0_alu_op;
    br_op_t           rf_a0_br_op;
    logic             rf_a0_use_pc, rf_a0_use_imm, rf_a0_rd_we;
    logic [PRF_W-1:0] rf_a0_prs1, rf_a0_prs2, rf_a0_prd;
    logic [ROB_W-1:0] rf_a0_rob;
    logic [1:0]       rf_a0_cid, rf_a0_btype;
    logic [31:0]      rf_a0_imm, rf_a0_pc, rf_a0_ptgt;
    bp_meta_t         rf_a0_meta;

    logic             ex_a0_v;
    logic [3:0]       ex_a0_brmask;
    fu_kind_t         ex_a0_fu;
    alu_op_t          ex_a0_alu_op;
    br_op_t           ex_a0_br_op;
    logic             ex_a0_use_pc, ex_a0_use_imm, ex_a0_rd_we;
    logic [PRF_W-1:0] ex_a0_prs1, ex_a0_prs2, ex_a0_prd;
    logic [ROB_W-1:0] ex_a0_rob;
    logic [1:0]       ex_a0_cid, ex_a0_btype;
    logic [31:0]      ex_a0_imm, ex_a0_pc, ex_a0_ptgt, ex_a0_v1, ex_a0_v2;
    bp_meta_t         ex_a0_meta;

    // Pipe 1 (ALU1 + MUL + DIV): RF -> EX
    logic             rf_a1_v, rf_a1_spec_ld0, rf_a1_spec_ld1;
    logic [3:0]       rf_a1_iq, rf_a1_brmask;
    fu_kind_t         rf_a1_fu;
    alu_op_t          rf_a1_alu_op;
    md_op_t           rf_a1_md_op;
    logic             rf_a1_use_pc, rf_a1_use_imm, rf_a1_rd_we;
    logic [PRF_W-1:0] rf_a1_prs1, rf_a1_prs2, rf_a1_prd;
    logic [ROB_W-1:0] rf_a1_rob;
    logic [31:0]      rf_a1_imm, rf_a1_pc;

    logic             ex_a1_v;
    logic [3:0]       ex_a1_brmask;
    fu_kind_t         ex_a1_fu;
    alu_op_t          ex_a1_alu_op;
    md_op_t           ex_a1_md_op;
    logic             ex_a1_use_pc, ex_a1_use_imm, ex_a1_rd_we;
    logic [PRF_W-1:0] ex_a1_prs1, ex_a1_prs2, ex_a1_prd;
    logic [ROB_W-1:0] ex_a1_rob;
    logic [31:0]      ex_a1_imm, ex_a1_pc, ex_a1_v1, ex_a1_v2;

    // Pipe 2 (ALU2): RF -> EX
    logic             rf_a2_v, rf_a2_spec_ld0, rf_a2_spec_ld1;
    logic [3:0]       rf_a2_iq, rf_a2_brmask;
    alu_op_t          rf_a2_alu_op;
    logic             rf_a2_use_pc, rf_a2_use_imm, rf_a2_rd_we;
    logic [PRF_W-1:0] rf_a2_prs1, rf_a2_prs2, rf_a2_prd;
    logic [ROB_W-1:0] rf_a2_rob;
    logic [31:0]      rf_a2_imm, rf_a2_pc;

    logic             ex_a2_v;
    logic [3:0]       ex_a2_brmask;
    alu_op_t          ex_a2_alu_op;
    logic             ex_a2_use_pc, ex_a2_use_imm, ex_a2_rd_we;
    logic [PRF_W-1:0] ex_a2_prs1, ex_a2_prs2, ex_a2_prd;
    logic [ROB_W-1:0] ex_a2_rob;
    logic [31:0]      ex_a2_imm, ex_a2_pc, ex_a2_v1, ex_a2_v2;

    // Pipe 5 (FPU0: FMA/CVT/FDIV): RF -> EX
    logic             rf_f0_v, rf_f0_spec_ld0, rf_f0_spec_ld1;
    logic [3:0]       rf_f0_iq, rf_f0_brmask;
    fu_kind_t         rf_f0_fu;
    fpu_op_t          rf_f0_op;
    logic             rf_f0_dbl, rf_f0_rs1_fp, rf_f0_rd_we, rf_f0_rd_fp;
    logic [2:0]       rf_f0_rm;
    logic [PRF_W-1:0] rf_f0_prs1, rf_f0_prs2, rf_f0_prs3, rf_f0_prd;
    logic [ROB_W-1:0] rf_f0_rob;

    logic             ex_f0_v;
    logic [3:0]       ex_f0_brmask;
    fu_kind_t         ex_f0_fu;
    fpu_op_t          ex_f0_op;
    logic             ex_f0_dbl, ex_f0_rs1_fp, ex_f0_rd_we, ex_f0_rd_fp;
    logic [2:0]       ex_f0_rm;
    logic [PRF_W-1:0] ex_f0_prs1, ex_f0_prs2, ex_f0_prs3, ex_f0_prd;
    logic [ROB_W-1:0] ex_f0_rob;
    logic [31:0]      ex_f0_iv1;
    logic [63:0]      ex_f0_fv1, ex_f0_fv2, ex_f0_fv3;

    // Pipe 6 (FPU1: Fast 1-cyc FP): RF -> EX
    logic             rf_f1_v, rf_f1_spec_ld0, rf_f1_spec_ld1, rf_f1_uses_int;
    logic [3:0]       rf_f1_iq, rf_f1_brmask;
    fpu_op_t          rf_f1_op;
    logic             rf_f1_dbl, rf_f1_rs1_fp, rf_f1_rs2_fp, rf_f1_rd_we, rf_f1_rd_fp;
    logic [4:0]       rf_f1_fli;
    logic [PRF_W-1:0] rf_f1_prs1, rf_f1_prs2, rf_f1_prd;
    logic [ROB_W-1:0] rf_f1_rob;

    logic             ex_f1_v;
    logic [3:0]       ex_f1_brmask;
    fpu_op_t          ex_f1_op;
    logic             ex_f1_dbl, ex_f1_rs1_fp, ex_f1_rs2_fp, ex_f1_rd_we, ex_f1_rd_fp;
    logic [4:0]       ex_f1_fli;
    logic [PRF_W-1:0] ex_f1_prs1, ex_f1_prs2, ex_f1_prd;
    logic [ROB_W-1:0] ex_f1_rob;
    logic [31:0]      ex_f1_iv1, ex_f1_iv2;
    logic [63:0]      ex_f1_fv1, ex_f1_fv2;

    // LSU Pipes: Load 0 (Port 0), Load 1 (Port 1), Store AGU, Store Data
    logic             rf_ld0_v, rf_ld0_spec_ld0, rf_ld0_spec_ld1;
    logic [LDQ_W-1:0] rf_ld0_idx;
    logic [3:0]       rf_ld0_brmask;
    lsu_op_t          rf_ld0_op;
    logic             rf_ld0_rd_we, rf_ld0_rd_fp;
    logic [PRF_W-1:0] rf_ld0_prs1, rf_ld0_prd;
    logic [ROB_W-1:0] rf_ld0_rob;
    logic [STQ_W:0]   rf_ld0_stq_col;
    logic [31:0]      rf_ld0_imm;

    logic             ex_ld0_v;
    logic [LDQ_W-1:0] ex_ld0_idx;
    logic [3:0]       ex_ld0_brmask;
    lsu_op_t          ex_ld0_op;
    logic             ex_ld0_rd_we, ex_ld0_rd_fp;
    logic [PRF_W-1:0] ex_ld0_prs1, ex_ld0_prd;
    logic [ROB_W-1:0] ex_ld0_rob;
    logic [STQ_W:0]   ex_ld0_stq_col;
    logic [31:0]      ex_ld0_imm, ex_ld0_base;

    logic             rf_ld1_v, rf_ld1_spec_ld0, rf_ld1_spec_ld1;
    logic [LDQ_W-1:0] rf_ld1_idx;
    logic [3:0]       rf_ld1_brmask;
    lsu_op_t          rf_ld1_op;
    logic             rf_ld1_rd_we, rf_ld1_rd_fp;
    logic [PRF_W-1:0] rf_ld1_prs1, rf_ld1_prd;
    logic [ROB_W-1:0] rf_ld1_rob;
    logic [STQ_W:0]   rf_ld1_stq_col;
    logic [31:0]      rf_ld1_imm;

    logic             ex_ld1_v;
    logic [LDQ_W-1:0] ex_ld1_idx;
    logic [3:0]       ex_ld1_brmask;
    lsu_op_t          ex_ld1_op;
    logic             ex_ld1_rd_we, ex_ld1_rd_fp;
    logic [PRF_W-1:0] ex_ld1_prs1, ex_ld1_prd;
    logic [ROB_W-1:0] ex_ld1_rob;
    logic [STQ_W:0]   ex_ld1_stq_col;
    logic [31:0]      ex_ld1_imm, ex_ld1_base;

    logic             rf_st_agu_v, rf_st_agu_spec_ld0, rf_st_agu_spec_ld1;
    logic [STQ_W-1:0] rf_st_agu_idx;
    logic [3:0]       rf_st_agu_brmask;
    lsu_op_t          rf_st_agu_op;
    logic [PRF_W-1:0] rf_st_agu_prs1;
    logic [ROB_W-1:0] rf_st_agu_rob;
    logic [31:0]      rf_st_agu_imm;

    logic             ex_st_agu_v;
    logic [STQ_W-1:0] ex_st_agu_idx;
    logic [3:0]       ex_st_agu_brmask;
    lsu_op_t          ex_st_agu_op;
    logic [PRF_W-1:0] ex_st_agu_prs1;
    logic [ROB_W-1:0] ex_st_agu_rob;
    logic [31:0]      ex_st_agu_imm, ex_st_agu_base;

    logic             rf_st_dat_v, rf_st_dat_spec_ld0, rf_st_dat_spec_ld1;
    logic [STQ_W-1:0] rf_st_dat_idx;
    logic [3:0]       rf_st_dat_brmask;
    logic             rf_st_dat_fp;
    logic [PRF_W-1:0] rf_st_dat_prs2;

    logic             ex_st_dat_v;
    logic [STQ_W-1:0] ex_st_dat_idx;
    logic [3:0]       ex_st_dat_brmask;
    logic             ex_st_dat_fp;
    logic [PRF_W-1:0] ex_st_dat_prs2;
    logic [31:0]      ex_st_dat_iv;
    logic [63:0]      ex_st_dat_fv;

    // M1 Load Pipeline Registers (check_stq_fwd runs here in parallel with L1D BRAM read!)
    logic             m1_ld0_v;
    logic             m1_ld0_replay;     // 1 = AGU could not launch -> replay in M1
    logic             m1_ld0_misaligned; // 1 = Misaligned trap in AGU
    logic             m1_ld0_in_ram;
    logic             m1_ld0_squashed;   // 1 = Squashed mid-refill, drain dcache silently
    logic             m1_ld0_miss_wait;  // 1 = Waiting for multi-cycle L1D refill
    logic [LDQ_W-1:0] m1_ld0_idx;
    logic [3:0]       m1_ld0_brmask;
    lsu_op_t          m1_ld0_op;
    logic             m1_ld0_rd_we, m1_ld0_rd_fp;
    logic [PRF_W-1:0] m1_ld0_prd;
    logic [ROB_W-1:0] m1_ld0_rob;
    logic [STQ_W:0]   m1_ld0_stq_col;
    logic [31:0]      m1_ld0_addr;

    logic             m1_ld1_v;
    logic             m1_ld1_replay;
    logic [LDQ_W-1:0] m1_ld1_idx;
    logic [3:0]       m1_ld1_brmask;
    lsu_op_t          m1_ld1_op;
    logic             m1_ld1_rd_we, m1_ld1_rd_fp;
    logic [PRF_W-1:0] m1_ld1_prd;
    logic [ROB_W-1:0] m1_ld1_rob;
    logic [STQ_W:0]   m1_ld1_stq_col;
    logic [31:0]      m1_ld1_addr;

    // Load 0 / Load 1 miss/replay pulses evaluated in M1 (squash spec children in RF!)
    logic             m1_ld0_miss;
    logic             m1_ld1_miss;
    logic             m1_ld0_hit_now;
    logic             m1_ld1_hit_now;

    // Multi-cycle unit sideband trackers (carry {rob_idx, prd, br_mask, rd_fp, rd_we})
    logic             mul_s1_v, mul_s2_v;
    logic [3:0]       mul_s1_brm, mul_s2_brm;
    logic [PRF_W-1:0] mul_s1_prd, mul_s2_prd;
    logic [ROB_W-1:0] mul_s1_rob, mul_s2_rob;
    logic             mul_s1_we,  mul_s2_we;

    logic             div_busy;
    logic [3:0]       div_brm;
    logic [PRF_W-1:0] div_prd;
    logic [ROB_W-1:0] div_rob;
    logic             div_we;
    logic             div_in_ready;
    logic             div_out_valid;
    logic [31:0]      div_out_res;

    logic             cvt_s1_v, cvt_s2_v, cvt_s3_v, cvt_s4_v, cvt_s5_v;
    logic [3:0]       cvt_s1_brm, cvt_s2_brm, cvt_s3_brm, cvt_s4_brm, cvt_s5_brm;
    logic [PRF_W-1:0] cvt_s1_prd, cvt_s2_prd, cvt_s3_prd, cvt_s4_prd, cvt_s5_prd;
    logic [ROB_W-1:0] cvt_s1_rob, cvt_s2_rob, cvt_s3_rob, cvt_s4_rob, cvt_s5_rob;
    logic             cvt_s1_we,  cvt_s2_we,  cvt_s3_we,  cvt_s4_we,  cvt_s5_we;
    logic             cvt_s1_rfp, cvt_s2_rfp, cvt_s3_rfp, cvt_s4_rfp, cvt_s5_rfp;

    logic             fma_s1_v, fma_s2_v, fma_s3_v, fma_s4_v, fma_s5_v, fma_s6_v, fma_s7_v, fma_s8_v, fma_s9_v, fma_s10_v, fma_s11_v;
    logic [3:0]       fma_s1_brm, fma_s2_brm, fma_s3_brm, fma_s4_brm, fma_s5_brm, fma_s6_brm, fma_s7_brm, fma_s8_brm, fma_s9_brm, fma_s10_brm, fma_s11_brm;
    logic [PRF_W-1:0] fma_s1_prd, fma_s2_prd, fma_s3_prd, fma_s4_prd, fma_s5_prd, fma_s6_prd, fma_s7_prd, fma_s8_prd, fma_s9_prd, fma_s10_prd, fma_s11_prd;
    logic [ROB_W-1:0] fma_s1_rob, fma_s2_rob, fma_s3_rob, fma_s4_rob, fma_s5_rob, fma_s6_rob, fma_s7_rob, fma_s8_rob, fma_s9_rob, fma_s10_rob, fma_s11_rob;

    logic             fdiv_busy;
    logic [3:0]       fdiv_brm;
    logic [PRF_W-1:0] fdiv_prd;
    logic [ROB_W-1:0] fdiv_rob;
    logic             fdiv_in_ready;
    logic             fdiv_out_valid;
    logic [63:0]      fdiv_out_res;
    logic [4:0]       fdiv_out_fflags;

    // =========================================================================
    // Fast Registered Early-Ready + Direct 6-Tag/3-Tag Same-Cycle Wakeup
    // =========================================================================
    // int_early_rdy/fp_early_rdy flip-flops are set 1 cycle before WB (RF->EX,
    // mul_in, cvt_s1->s2, fma_s5->s6, ex_ld->m1), so same-cycle wakeup only
    // compares against the 6 (int) / 3 (fp) live RF/AGU producer tags directly!
    logic wake_rf_a0, wake_rf_a1, wake_rf_a2, wake_rf_f1_int, wake_rf_f1_fp;
    logic wake_ld0_int, wake_ld0_fp, wake_ld1_int, wake_ld1_fp;

    assign wake_rf_a0     = rf_a0_v && rf_a0_rd_we && (rf_a0_prd != 6'd0);
    assign wake_rf_a1     = rf_a1_v && (rf_a1_fu == FU_ALU) && rf_a1_rd_we && (rf_a1_prd != 6'd0);
    assign wake_rf_a2     = rf_a2_v && rf_a2_rd_we && (rf_a2_prd != 6'd0);
    assign wake_rf_f1_int = rf_f1_v && rf_f1_rd_we && !rf_f1_rd_fp && (rf_f1_prd != 6'd0);
    assign wake_rf_f1_fp  = rf_f1_v && rf_f1_rd_we &&  rf_f1_rd_fp;
    assign wake_ld0_int   = ex_ld0_v && !m1_ld0_miss_wait && ex_ld0_rd_we && !ex_ld0_rd_fp && (ex_ld0_prd != 6'd0);
    assign wake_ld0_fp    = ex_ld0_v && !m1_ld0_miss_wait && ex_ld0_rd_we &&  ex_ld0_rd_fp;
    assign wake_ld1_int   = ex_ld1_v && ex_ld1_rd_we && !ex_ld1_rd_fp && (ex_ld1_prd != 6'd0);
    assign wake_ld1_fp    = ex_ld1_v && ex_ld1_rd_we &&  ex_ld1_rd_fp;

    function automatic logic is_int_rdy(input logic [PRF_W-1:0] prs);
        return int_early_rdy[prs] ||
               (wake_rf_a0     && (prs == rf_a0_prd))  ||
               (wake_rf_a1     && (prs == rf_a1_prd))  ||
               (wake_rf_a2     && (prs == rf_a2_prd))  ||
               (wake_rf_f1_int && (prs == rf_f1_prd))  ||
               (wake_ld0_int   && (prs == ex_ld0_prd)) ||
               (wake_ld1_int   && (prs == ex_ld1_prd));
    endfunction

    function automatic logic is_fp_rdy(input logic [PRF_W-1:0] prs);
        return fp_early_rdy[prs] ||
               (wake_rf_f1_fp && (prs == rf_f1_prd))  ||
               (wake_ld0_fp   && (prs == ex_ld0_prd)) ||
               (wake_ld1_fp   && (prs == ex_ld1_prd));
    endfunction

    // Helper: check if a source physical register is currently being speculatively woken by ex_ld0/ex_ld1
    function automatic logic dep_ex_ld0(input logic used, input logic is_fp, input logic [PRF_W-1:0] prs);
        return used && (is_fp ? (wake_ld0_fp && (prs == ex_ld0_prd)) : (wake_ld0_int && (prs == ex_ld0_prd)));
    endfunction

    function automatic logic dep_ex_ld1(input logic used, input logic is_fp, input logic [PRF_W-1:0] prs);
        return used && (is_fp ? (wake_ld1_fp && (prs == ex_ld1_prd)) : (wake_ld1_int && (prs == ex_ld1_prd)));
    endfunction

    // =========================================================================
    // Stage IQ: Out-of-Order Issue Selection (3-Bank Parallel Int IQ, FP IQ, STQ, LDQ)
    // =========================================================================
    // Inhibit all new IQ->RF selections on the rare cycle a speculative load misses in M1
    logic iq_global_hold;
    assign iq_global_hold = frontend_redirect || m1_ld0_miss || m1_ld1_miss;

    // 1. Int IQ Selection: 3 disjoint 3-entry banks selected in parallel (ZERO pipe cascade!)
    logic       sel_a0_v, sel_a1_v, sel_a2_v;
    logic [3:0] sel_a0_idx, sel_a1_idx, sel_a2_idx;
    logic [INT_IQ_N-1:0] iiq_spec_ld0, iiq_spec_ld1;
    logic [FP_IQ_N-1:0]  fiq_spec_ld0, fiq_spec_ld1;
    logic       sel_f1_uses_int; // Declared early: inhibits ALU2 on rare FMVP.D.X / FMV.W.X!
    logic       sel_f1_int_wb;   // Declared early: inhibits ALU2 when FPU1->Int writes Int Port 2!

    // Structural port guards (prevent WB port collisions cleanly!)
    logic p1_alu_blocked; // MUL finishing next cycle or DIV busy/finishing
    logic p1_mul_blocked; // DIV busy/finishing
    logic p1_div_blocked; // DIV busy or MUL in RF/EX/S1
    logic p2_alu_blocked; // FPU1->Int or 3-cyc CVT->Int writing Int Port 2 on same cycle, or FPU1 using Int RF 4..5
    logic a0_br_blocked;  // At most 1 branch in EX_ALU0 at a time

    assign p1_alu_blocked = mul_s1_v || (rf_a1_v && (rf_a1_fu == FU_MUL)) ||
                            (ex_a1_v && (ex_a1_fu == FU_MUL)) ||
                            div_busy || (rf_a1_v && (rf_a1_fu == FU_DIV)) ||
                            (ex_a1_v && (ex_a1_fu == FU_DIV));
    assign p1_mul_blocked = div_busy || (rf_a1_v && (rf_a1_fu == FU_DIV)) ||
                            (ex_a1_v && (ex_a1_fu == FU_DIV));
    assign p1_div_blocked = div_busy || !div_in_ready || mul_s1_v || mul_s2_v ||
                            (rf_a1_v && (rf_a1_fu inside {FU_MUL, FU_DIV})) ||
                            (ex_a1_v && (ex_a1_fu inside {FU_MUL, FU_DIV}));
    assign p2_alu_blocked = sel_f1_uses_int || sel_f1_int_wb ||
                            (cvt_s3_v && !cvt_s3_rfp);
    assign a0_br_blocked  = (rf_a0_v && (rf_a0_fu == FU_BRANCH)) ||
                            (ex_a0_v && (ex_a0_fu == FU_BRANCH));

    // FP IQ Selection: Pipe 5 (FPU0: 11-cyc FMA / 5-cyc CVT / FDIV), Pipe 6 (FPU1: Fast FP)
    logic       sel_f0_v, sel_f1_v;
    logic [3:0] sel_f0_idx, sel_f1_idx;

    logic f0_fma_blocked, f0_cvt_blocked, f0_fdiv_blocked;
    logic f1_int_wb_blocked;

    assign f0_fma_blocked  = fdiv_busy || (rf_f0_v && (rf_f0_fu == FU_FP_DIV)) ||
                             (ex_f0_v && (ex_f0_fu == FU_FP_DIV));
    assign f0_cvt_blocked  = fdiv_busy || (rf_f0_v && (rf_f0_fu == FU_FP_DIV)) ||
                             (ex_f0_v && (ex_f0_fu == FU_FP_DIV)) ||
                             fma_s4_v;
    assign f0_fdiv_blocked = fdiv_busy || !fdiv_in_ready ||
                             fma_s1_v || fma_s2_v || fma_s3_v || fma_s4_v || fma_s5_v ||
                             fma_s6_v || fma_s7_v || fma_s8_v || fma_s9_v || fma_s10_v ||
                             cvt_s1_v || cvt_s2_v || cvt_s3_v || cvt_s4_v ||
                             (rf_f0_v && (rf_f0_fu inside {FU_FP_FMA, FU_FP_CVT, FU_FP_DIV})) ||
                             (ex_f0_v && (ex_f0_fu inside {FU_FP_FMA, FU_FP_CVT, FU_FP_DIV}));
    assign f1_int_wb_blocked = (cvt_s3_v && !cvt_s3_rfp);

    always_comb begin
        logic [FP_IQ_N-1:0] fiq_rdy;
        sel_f0_v        = 1'b0;
        sel_f0_idx      = 4'd0;
        sel_f1_v        = 1'b0;
        sel_f1_idx      = 4'd0;
        sel_f1_uses_int = 1'b0;
        sel_f1_int_wb   = 1'b0;

        for (int i = 0; i < FP_IQ_N; i++) begin
            logic r1, r2, r3;
            r1 = !fp_iq_rs1_u[i] || (fp_iq_rs1_fp[i] ? is_fp_rdy(fp_iq_prs1[i]) : is_int_rdy(fp_iq_prs1[i]));
            r2 = !fp_iq_rs2_u[i] || (fp_iq_rs2_fp[i] ? is_fp_rdy(fp_iq_prs2[i]) : is_int_rdy(fp_iq_prs2[i]));
            r3 = !fp_iq_rs3_u[i] || is_fp_rdy(fp_iq_prs3[i]);
            fiq_rdy[i]      = fp_iq_v[i] && !fp_iq_issued[i] && r1 && r2 && r3;
            fiq_spec_ld0[i] = dep_ex_ld0(fp_iq_rs1_u[i], fp_iq_rs1_fp[i], fp_iq_prs1[i]) ||
                              dep_ex_ld0(fp_iq_rs2_u[i], fp_iq_rs2_fp[i], fp_iq_prs2[i]) ||
                              dep_ex_ld0(fp_iq_rs3_u[i], 1'b1,            fp_iq_prs3[i]);
            fiq_spec_ld1[i] = dep_ex_ld1(fp_iq_rs1_u[i], fp_iq_rs1_fp[i], fp_iq_prs1[i]) ||
                              dep_ex_ld1(fp_iq_rs2_u[i], fp_iq_rs2_fp[i], fp_iq_prs2[i]) ||
                              dep_ex_ld1(fp_iq_rs3_u[i], 1'b1,            fp_iq_prs3[i]);
        end

        if (!iq_global_hold) begin
            // Pipe 5: FPU0 (FMA / CVT / FDIV)
            for (int i = 0; i < FP_IQ_N; i++) begin
                if (!sel_f0_v && fiq_rdy[i]) begin
                    if ((fp_iq_fu[i] == FU_FP_FMA && !f0_fma_blocked) ||
                        (fp_iq_fu[i] == FU_FP_CVT && !f0_cvt_blocked) ||
                        (fp_iq_fu[i] == FU_FP_DIV && !f0_fdiv_blocked)) begin
                        sel_f0_v   = 1'b1;
                        sel_f0_idx = 4'(i);
                    end
                end
            end

            // Pipe 6: FPU1 (Fast FP 1-cyc)
            for (int i = 0; i < FP_IQ_N; i++) begin
                if (!sel_f1_v && fiq_rdy[i] && (fp_iq_fu[i] == FU_FP_FAST)) begin
                    if (!(!fp_iq_rd_fp[i] && f1_int_wb_blocked)) begin
                        sel_f1_v        = 1'b1;
                        sel_f1_idx      = 4'(i);
                        sel_f1_uses_int = (fp_iq_rs1_u[i] && !fp_iq_rs1_fp[i]) ||
                                          (fp_iq_rs2_u[i] && !fp_iq_rs2_fp[i]);
                        sel_f1_int_wb   = !fp_iq_rd_fp[i];
                    end
                end
            end
        end
    end

    always_comb begin
        logic [INT_IQ_N-1:0] iiq_rdy;
        sel_a0_v   = 1'b0;
        sel_a0_idx = 4'd0;
        sel_a1_v   = 1'b0;
        sel_a1_idx = 4'd3;
        sel_a2_v   = 1'b0;
        sel_a2_idx = 4'd6;

        for (int i = 0; i < INT_IQ_N; i++) begin
            logic r1, r2;
            r1 = !int_iq_rs1_u[i] || is_int_rdy(int_iq_prs1[i]);
            r2 = !int_iq_rs2_u[i] || is_int_rdy(int_iq_prs2[i]);
            iiq_rdy[i]      = int_iq_v[i] && !int_iq_issued[i] && r1 && r2;
            iiq_spec_ld0[i] = dep_ex_ld0(int_iq_rs1_u[i], 1'b0, int_iq_prs1[i]) ||
                              dep_ex_ld0(int_iq_rs2_u[i], 1'b0, int_iq_prs2[i]);
            iiq_spec_ld1[i] = dep_ex_ld1(int_iq_rs1_u[i], 1'b0, int_iq_prs1[i]) ||
                              dep_ex_ld1(int_iq_rs2_u[i], 1'b0, int_iq_prs2[i]);
        end

        if (!iq_global_hold) begin
            // Pipe 0 (Bank 0 = slots 0..2): prioritize ready BRANCH, else ALU/CLMUL
            for (int i = 0; i < 3; i++) begin
                if (!sel_a0_v && iiq_rdy[i] && (int_iq_fu[i] == FU_BRANCH) && !a0_br_blocked) begin
                    sel_a0_v   = 1'b1;
                    sel_a0_idx = 4'(i);
                end
            end
            for (int i = 0; i < 3; i++) begin
                if (!sel_a0_v && iiq_rdy[i] && (int_iq_fu[i] == FU_ALU)) begin
                    sel_a0_v   = 1'b1;
                    sel_a0_idx = 4'(i);
                end
            end

            // Pipe 1 (Bank 1 = slots 3..5): independent parallel select for DIV/MUL/ALU
            for (int i = 3; i < 6; i++) begin
                if (!sel_a1_v && iiq_rdy[i]) begin
                    if ((int_iq_fu[i] == FU_DIV && !p1_div_blocked) ||
                        (int_iq_fu[i] == FU_MUL && !p1_mul_blocked) ||
                        (int_iq_fu[i] == FU_ALU && !p1_alu_blocked)) begin
                        sel_a1_v   = 1'b1;
                        sel_a1_idx = 4'(i);
                    end
                end
            end

            // Pipe 2 (Bank 2 = slots 6..8): independent parallel select for ALU
            if (!p2_alu_blocked) begin
                for (int i = 6; i < 9; i++) begin
                    if (!sel_a2_v && iiq_rdy[i]) begin
                        sel_a2_v   = 1'b1;
                        sel_a2_idx = 4'(i);
                    end
                end
            end
        end
    end

    // 2. LSU Selection: parallel STQ AGU/Data + parallel LDQ Load 0 (oldest) & Load 1 (youngest)
    logic             sel_st_agu_v, sel_st_dat_v;
    logic [STQ_W-1:0] sel_st_agu_idx, sel_st_dat_idx;
    logic             sel_ld0_v, sel_ld1_v;
    logic [LDQ_W-1:0] sel_ld0_idx, sel_ld1_idx;
    logic [LDQ_N-1:0] ldq_spec_ld0_c, ldq_spec_ld1_c;
    logic [STQ_N-1:0] stq_agu_spec_ld0_c, stq_agu_spec_ld1_c;
    logic [STQ_N-1:0] stq_dat_spec_ld0_c, stq_dat_spec_ld1_c;

    // Port 0 busy check: don't issue a new Load 0 while M1_LD0 is waiting for a miss refill
    // or a serial atomic/fence or committed store drain is actively holding Port 0!
    logic p0_busy_for_ld0;
    logic st_drain_active;
    logic ser_dcache_busy;

    assign p0_busy_for_ld0 = m1_ld0_miss_wait || st_drain_active || ser_dcache_busy ||
                             stq_has_committed || (ex_ld0_v && !dcache.req_ready);

    // Precompute prefix of resolved STQ addresses ONCE (eliminates 16-port LDQ CAM!)
    logic [STQ_N:0] stq_prefix_ok;
    always_comb begin
        logic ok_acc;
        ok_acc           = 1'b1;
        stq_prefix_ok[0] = 1'b1;
        for (int k = 0; k < STQ_N; k++) begin
            logic [STQ_W-1:0] sidx;
            sidx               = stq_head[STQ_W-1:0] + STQ_W'(k);
            ok_acc             = ok_acc && (((STQ_W+1)'(k) >= stq_count) || stq_addr_v[sidx]);
            stq_prefix_ok[k+1] = ok_acc;
        end
    end

    always_comb begin
        logic [STQ_W-1:0] si;
        logic [LDQ_W-1:0] li;
        logic [STQ_W:0]   l_stq_cnt;
        logic [LDQ_N-1:0] ldq_rdy_v;
        logic             cand_ld0_v, cand_ld1_v;
        logic [LDQ_W-1:0] cand_ld0_idx, cand_ld1_idx;
        logic             at_head_ok;

        sel_st_agu_v   = 1'b0;
        sel_st_agu_idx = '0;
        sel_st_dat_v   = 1'b0;
        sel_st_dat_idx = '0;
        cand_ld0_v     = 1'b0;
        cand_ld0_idx   = '0;
        cand_ld1_v     = 1'b0;
        cand_ld1_idx   = '0;
        sel_ld0_v      = 1'b0;
        sel_ld0_idx    = '0;
        sel_ld1_v      = 1'b0;
        sel_ld1_idx    = '0;
        si             = '0;
        li             = '0;
        l_stq_cnt      = '0;
        ldq_rdy_v      = '0;
        at_head_ok     = 1'b0;

        for (int i = 0; i < STQ_N; i++) begin
            stq_agu_spec_ld0_c[i] = dep_ex_ld0(1'b1, 1'b0,          stq_prs1[i]);
            stq_agu_spec_ld1_c[i] = dep_ex_ld1(1'b1, 1'b0,          stq_prs1[i]);
            stq_dat_spec_ld0_c[i] = dep_ex_ld0(1'b1, stq_rs2_fp[i], stq_prs2[i]);
            stq_dat_spec_ld1_c[i] = dep_ex_ld1(1'b1, stq_rs2_fp[i], stq_prs2[i]);
        end

        for (int i = 0; i < LDQ_N; i++) begin
            ldq_spec_ld0_c[i] = dep_ex_ld0(1'b1, 1'b0, ldq_prs1[i]);
            ldq_spec_ld1_c[i] = dep_ex_ld1(1'b1, 1'b0, ldq_prs1[i]);
        end

        if (!iq_global_hold) begin
            // Store AGU & Store Data (in parallel with LDQ!)
            for (int k = 0; k < STQ_N; k++) begin
                si = stq_head[STQ_W-1:0] + STQ_W'(k);
                if ((STQ_W+1)'(k) < stq_count) begin
                    if (!sel_st_agu_v && stq_v[si] && !stq_addr_v[si] && !stq_agu_issued[si] &&
                        is_int_rdy(stq_prs1[si])) begin
                        sel_st_agu_v   = 1'b1;
                        sel_st_agu_idx = si;
                    end
                    if (!sel_st_dat_v && stq_v[si] && !stq_data_v[si] && !stq_dat_issued[si] &&
                        (stq_rs2_fp[si] ? is_fp_rdy(stq_prs2[si]) : is_int_rdy(stq_prs2[si]))) begin
                        sel_st_dat_v   = 1'b1;
                        sel_st_dat_idx = si;
                    end
                end
            end

            // Parallel LDQ readiness evaluation
            for (int k = 0; k < LDQ_N; k++) begin
                li         = ldq_head[LDQ_W-1:0] + LDQ_W'(k);
                l_stq_cnt  = ldq_stq_color[li] - stq_head;
                at_head_ok = !ldq_need_head[li] || ((ldq_rob[li] == rob_head[ROB_W-1:0]) && !stq_has_committed);
                ldq_rdy_v[k] = ((LDQ_W+1)'(k) < ldq_count) && ldq_v[li] && !ldq_done[li] && !ldq_issued[li] &&
                               is_int_rdy(ldq_prs1[li]) && stq_prefix_ok[l_stq_cnt] && at_head_ok;
            end

            // Parallel oldest (Port 0) & youngest (Port 1) selection — decoupled from sel_st_agu_v!
            for (int k = 0; k < LDQ_N; k++) begin
                if (!cand_ld0_v && ldq_rdy_v[k]) begin
                    cand_ld0_v   = 1'b1;
                    cand_ld0_idx = ldq_head[LDQ_W-1:0] + LDQ_W'(k);
                end
            end
            for (int k = LDQ_N - 1; k >= 0; k--) begin
                li = ldq_head[LDQ_W-1:0] + LDQ_W'(k);
                if (!cand_ld1_v && ldq_rdy_v[k] && !ldq_retry_p0[li] && !ldq_need_head[li]) begin
                    cand_ld1_v   = 1'b1;
                    cand_ld1_idx = li;
                end
            end

            sel_ld0_v   = cand_ld0_v && !sel_st_agu_v && !p0_busy_for_ld0;
            sel_ld0_idx = cand_ld0_idx;
            sel_ld1_v   = cand_ld1_v && !(sel_ld0_v && (cand_ld1_idx == cand_ld0_idx));
            sel_ld1_idx = cand_ld1_idx;
        end
    end

    // =========================================================================
    // Physical Register File Instance (10R5W Int + 6R4W FP)
    // =========================================================================
    logic [PRF_W-1:0] prf_int_ra [0:9];
    logic [31:0]      prf_int_rd [0:9];
    logic [PRF_W-1:0] prf_fp_ra  [0:5];
    logic [63:0]      prf_fp_rd  [0:5];

    logic             ser_rf_active; // Serial FSM uses Int read ports 0 & 1 when ROB head is serializing

    assign prf_int_ra[0] = ser_rf_active ? ser_prs1 : rf_a0_prs1;
    assign prf_int_ra[1] = ser_rf_active ? ser_prs2 : rf_a0_prs2;
    assign prf_int_ra[2] = rf_a1_prs1;
    assign prf_int_ra[3] = rf_a1_prs2;
    assign prf_int_ra[4] = (rf_f1_v && rf_f1_uses_int) ? rf_f1_prs1 : rf_a2_prs1;
    assign prf_int_ra[5] = (rf_f1_v && rf_f1_uses_int) ? rf_f1_prs2 : rf_a2_prs2;
    assign prf_int_ra[6] = rf_st_agu_v ? rf_st_agu_prs1 : rf_ld0_prs1;
    assign prf_int_ra[7] = rf_st_dat_prs2;
    assign prf_int_ra[8] = rf_ld1_prs1;
    assign prf_int_ra[9] = rf_f0_prs1;

    assign prf_fp_ra[0]  = rf_f0_prs1;
    assign prf_fp_ra[1]  = rf_f0_prs2;
    assign prf_fp_ra[2]  = rf_f0_prs3;
    assign prf_fp_ra[3]  = rf_f1_prs1;
    assign prf_fp_ra[4]  = rf_f1_prs2;
    assign prf_fp_ra[5]  = rf_st_dat_prs2;

    nova_big_prf u_prf (
        .clk       (clk),
        .n_rst     (n_rst),
        .int_raddr (prf_int_ra),
        .int_rdata (prf_int_rd),
        .int_we    (wb_int_we),
        .int_waddr (wb_int_prd),
        .int_wdata (wb_int_val),
        .fp_raddr  (prf_fp_ra),
        .fp_rdata  (prf_fp_rd),
        .fp_we     (wb_fp_we),
        .fp_waddr  (wb_fp_prd),
        .fp_wdata  (wb_fp_val)
    );

    // =========================================================================
    // EX-Stage Bypass Helpers (reads ONLY registered wb_* flip-flops -> >180 MHz!)
    // =========================================================================
    function automatic logic [31:0] byp_int(input logic [PRF_W-1:0] prs, input logic [31:0] rfv);
        if (prs == 6'd0)                               return 32'd0;
        else if (wb_int_we[0] && (wb_int_prd[0] == prs)) return wb_int_val[0];
        else if (wb_int_we[1] && (wb_int_prd[1] == prs)) return wb_int_val[1];
        else if (wb_int_we[2] && (wb_int_prd[2] == prs)) return wb_int_val[2];
        else if (wb_int_we[3] && (wb_int_prd[3] == prs)) return wb_int_val[3];
        else if (wb_int_we[4] && (wb_int_prd[4] == prs)) return wb_int_val[4];
        else                                           return rfv;
    endfunction

    function automatic logic [63:0] byp_fp(input logic [PRF_W-1:0] prs, input logic [63:0] rfv);
        if (wb_fp_we[0] && (wb_fp_prd[0] == prs))      return wb_fp_val[0];
        else if (wb_fp_we[1] && (wb_fp_prd[1] == prs)) return wb_fp_val[1];
        else if (wb_fp_we[2] && (wb_fp_prd[2] == prs)) return wb_fp_val[2];
        else if (wb_fp_we[3] && (wb_fp_prd[3] == prs)) return wb_fp_val[3];
        else                                           return rfv;
    endfunction

    // =========================================================================
    // Stage EX: Functional Unit Instantiations (Reusing verified nova_common!)
    // =========================================================================
    // Pipe 0: ALU0 + Branch + CLMUL
    logic [31:0] a0_op_a, a0_op_b, a0_rs1, a0_rs2;
    logic [31:0] a0_res, a0_br_target;
    logic        a0_br_taken;

    assign a0_rs1       = byp_int(ex_a0_prs1, ex_a0_v1);
    assign a0_rs2       = byp_int(ex_a0_prs2, ex_a0_v2);
    assign a0_op_a      = ex_a0_use_pc  ? ex_a0_pc  : a0_rs1;
    assign a0_op_b      = ex_a0_use_imm ? ex_a0_imm : a0_rs2;
    assign a0_br_target = (ex_a0_br_op == BR_JALR) ? ((a0_rs1 + ex_a0_imm) & 32'hffff_fffe)
                                                   : (ex_a0_pc + ex_a0_imm);

    nova_alu #(.WITH_CLMUL(1'b0), .WITH_BRANCH(1'b1)) u_alu0 (
        .alu_op       (ex_a0_alu_op),
        .br_op        (ex_a0_br_op),
        .a            ((ex_a0_fu == FU_BRANCH) ? a0_rs1 : a0_op_a),
        .b            ((ex_a0_fu == FU_BRANCH) ? a0_rs2 : a0_op_b),
        .result       (a0_res),
        .branch_taken (a0_br_taken)
    );

    logic [31:0] a0_link_pc;
    logic [31:0] a0_actual_next_pc;
    logic [31:0] a0_final_res;
    logic        a0_mispred;

    assign a0_link_pc        = ex_a0_pc + (ex_a0_meta.is_rvc ? 32'd2 : 32'd4);
    assign a0_actual_next_pc = a0_br_taken ? a0_br_target : a0_link_pc;
    assign a0_final_res      = (ex_a0_fu == FU_BRANCH) ? a0_link_pc : a0_res;
    assign a0_mispred        = (ex_a0_fu == FU_BRANCH) &&
                               ((a0_br_taken != ex_a0_meta.pred_taken) ||
                                (a0_br_taken && (a0_br_target != ex_a0_ptgt)));

    // Pipe 1: ALU1 + MUL (2-cyc) + DIV (radix-4)
    logic [31:0] a1_op_a, a1_op_b, a1_rs1, a1_rs2;
    logic [31:0] a1_res;
    logic        a1_unused_bt;

    assign a1_rs1  = byp_int(ex_a1_prs1, ex_a1_v1);
    assign a1_rs2  = byp_int(ex_a1_prs2, ex_a1_v2);
    assign a1_op_a = ex_a1_use_pc  ? ex_a1_pc  : a1_rs1;
    assign a1_op_b = ex_a1_use_imm ? ex_a1_imm : a1_rs2;

    nova_alu #(.WITH_CLMUL(1'b0), .WITH_BRANCH(1'b0)) u_alu1 (
        .alu_op       (ex_a1_alu_op),
        .br_op        (BR_NONE),
        .a            (a1_op_a),
        .b            (a1_op_b),
        .result       (a1_res),
        .branch_taken (a1_unused_bt)
    );

    logic        ex_a1_alive;
    logic        mul_in_v, div_in_v;
    logic        mul_out_v;
    logic [31:0] mul_out_res;
    logic [1:0]  mul_unused_tag, div_unused_tag;
    logic        div_flush_now;

    assign ex_a1_alive   = ex_a1_v && !flush_all && !((ex_a1_brmask & br_squash_mask) != 4'b0);
    assign mul_in_v      = ex_a1_alive && (ex_a1_fu == FU_MUL);
    assign div_in_v      = ex_a1_alive && (ex_a1_fu == FU_DIV);
    assign div_flush_now = flush_all || (div_busy && ((div_brm & br_squash_mask) != 4'b0));

    nova_mul #(.TAG_W(2)) u_mul (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (flush_all),
        .in_valid   (mul_in_v),
        .in_op      (ex_a1_md_op),
        .in_a       (a1_rs1),
        .in_b       (a1_rs2),
        .in_tag     (2'd0),
        .out_valid  (mul_out_v),
        .out_result (mul_out_res),
        .out_tag    (mul_unused_tag)
    );

    nova_div #(.TAG_W(2)) u_div (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (div_flush_now),
        .in_valid   (div_in_v),
        .in_ready   (div_in_ready),
        .in_op      (ex_a1_md_op),
        .in_a       (a1_rs1),
        .in_b       (a1_rs2),
        .in_tag     (2'd0),
        .out_valid  (div_out_valid),
        .out_result (div_out_res),
        .out_tag    (div_unused_tag)
    );

    // Pipe 2: ALU2
    logic [31:0] a2_op_a, a2_op_b, a2_rs1, a2_rs2;
    logic [31:0] a2_res;
    logic        a2_unused_bt;

    assign a2_rs1  = byp_int(ex_a2_prs1, ex_a2_v1);
    assign a2_rs2  = byp_int(ex_a2_prs2, ex_a2_v2);
    assign a2_op_a = ex_a2_use_pc  ? ex_a2_pc  : a2_rs1;
    assign a2_op_b = ex_a2_use_imm ? ex_a2_imm : a2_rs2;

    nova_alu #(.WITH_CLMUL(1'b0), .WITH_BRANCH(1'b0)) u_alu2 (
        .alu_op       (ex_a2_alu_op),
        .br_op        (BR_NONE),
        .a            (a2_op_a),
        .b            (a2_op_b),
        .result       (a2_res),
        .branch_taken (a2_unused_bt)
    );

    // Pipe 5: FPU0 (4-cyc FMA, 2-cyc CVT, radix-4 FDIV/FSQRT)
    logic        ex_f0_alive;
    logic [31:0] f0_iv1;
    logic [63:0] f0_fv1, f0_fv2, f0_fv3;
    logic        fma_in_v, cvt_in_v, fdiv_in_v;
    logic        fma_out_v, cvt_out_v;
    logic [63:0] fma_out_res, cvt_out_fp;
    logic [31:0] cvt_out_int;
    logic [4:0]  fma_out_fflags, cvt_out_fflags;
    logic [1:0]  fma_unused_tag, cvt_unused_tag, fdiv_unused_tag;
    logic        fdiv_flush_now;

    assign ex_f0_alive    = ex_f0_v && !flush_all && !((ex_f0_brmask & br_squash_mask) != 4'b0);
    assign f0_iv1         = byp_int(ex_f0_prs1, ex_f0_iv1);
    assign f0_fv1         = byp_fp(ex_f0_prs1, ex_f0_fv1);
    assign f0_fv2         = byp_fp(ex_f0_prs2, ex_f0_fv2);
    assign f0_fv3         = byp_fp(ex_f0_prs3, ex_f0_fv3);
    assign fma_in_v       = ex_f0_alive && (ex_f0_fu == FU_FP_FMA);
    assign cvt_in_v       = ex_f0_alive && (ex_f0_fu == FU_FP_CVT);
    assign fdiv_in_v      = ex_f0_alive && (ex_f0_fu == FU_FP_DIV);
    assign fdiv_flush_now = flush_all || (fdiv_busy && ((fdiv_brm & br_squash_mask) != 4'b0));

    nova_fpu_fma #(.TAG_W(2)) u_fma (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (flush_all),
        .in_valid   (fma_in_v),
        .in_op      (ex_f0_op),
        .in_double  (ex_f0_dbl),
        .in_rm      (ex_f0_rm),
        .in_a       (f0_fv1),
        .in_b       (f0_fv2),
        .in_c       (f0_fv3),
        .in_tag     (2'd0),
        .out_valid  (fma_out_v),
        .out_result (fma_out_res),
        .out_fflags (fma_out_fflags),
        .out_tag    (fma_unused_tag)
    );

    nova_fpu_cvt #(.TAG_W(2)) u_cvt (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (flush_all),
        .in_valid   (cvt_in_v),
        .in_op      (ex_f0_op),
        .in_double  (ex_f0_dbl),
        .in_rm      (ex_f0_rm),
        .in_fs1     (f0_fv1),
        .in_rs1     (f0_iv1),
        .in_tag     (2'd0),
        .out_valid  (cvt_out_v),
        .out_fp     (cvt_out_fp),
        .out_int    (cvt_out_int),
        .out_fflags (cvt_out_fflags),
        .out_tag    (cvt_unused_tag)
    );

    nova_fpu_divsqrt #(.TAG_W(2)) u_fdiv (
        .clk        (clk),
        .n_rst      (n_rst),
        .flush      (fdiv_flush_now),
        .in_valid   (fdiv_in_v),
        .in_ready   (fdiv_in_ready),
        .in_op      (ex_f0_op),
        .in_double  (ex_f0_dbl),
        .in_rm      (ex_f0_rm),
        .in_a       (f0_fv1),
        .in_b       (f0_fv2),
        .in_tag     (2'd0),
        .out_valid  (fdiv_out_valid),
        .out_result (fdiv_out_res),
        .out_fflags (fdiv_out_fflags),
        .out_tag    (fdiv_unused_tag)
    );

    // Pipe 6: FPU1 (1-cyc Fast FP)
    logic [31:0] f1_iv1, f1_iv2, f1_int_res;
    logic [63:0] f1_fv1, f1_fv2, f1_fp_res;
    logic [4:0]  f1_fflags;

    assign f1_iv1 = byp_int(ex_f1_prs1, ex_f1_iv1);
    assign f1_iv2 = byp_int(ex_f1_prs2, ex_f1_iv2);
    assign f1_fv1 = byp_fp(ex_f1_prs1, ex_f1_fv1);
    assign f1_fv2 = byp_fp(ex_f1_prs2, ex_f1_fv2);

    nova_fpu_fast #(.PIPELINED(1'b0)) u_fp_fast (
        .clk        (clk),
        .n_rst      (n_rst),
        .in_en      (1'b1),
        .op         (ex_f1_op),
        .is_double  (ex_f1_dbl),
        .fs1        (f1_fv1),
        .fs2        (f1_fv2),
        .rs1        (f1_iv1),
        .rs2        (f1_iv2),
        .fli_idx    (ex_f1_fli),
        .fp_result  (f1_fp_res),
        .int_result (f1_int_res),
        .fflags     (f1_fflags)
    );

    // =========================================================================
    // Stage EX/M1: LSU (Store AGU, Store Data, Dual-Load AGU + STQ Forwarding + L1D)
    // =========================================================================
    // Store AGU & Store Data EX computation
    logic        ex_st_agu_alive;
    logic [31:0] ex_st_agu_addr;
    logic        ex_st_agu_misal;
    logic        ex_st_dat_alive;
    logic [63:0] ex_st_dat_val;

    assign ex_st_agu_alive = ex_st_agu_v && !flush_all && !((ex_st_agu_brmask & br_squash_mask) != 4'b0);
    assign ex_st_agu_addr  = byp_int(ex_st_agu_prs1, ex_st_agu_base) + ex_st_agu_imm;
    assign ex_st_agu_misal = is_addr_misaligned(ex_st_agu_op, ex_st_agu_addr);

    assign ex_st_dat_alive = ex_st_dat_v && !flush_all && !((ex_st_dat_brmask & br_squash_mask) != 4'b0);
    assign ex_st_dat_val   = ex_st_dat_fp ? byp_fp(ex_st_dat_prs2, ex_st_dat_fv)
                                          : {32'd0, byp_int(ex_st_dat_prs2, ex_st_dat_iv)};

    // Helper: check load against all older STQ entries [stq_head .. stq_col)
    // Outputs: has_hazard (partial overlap / unknown data / split overlap -> replay!),
    //          fwd_hit (exact youngest covering store -> forward!), fwd_data (formatted 64b)
    function automatic void check_stq_fwd(
        input  logic [31:0]    ld_addr,
        input  lsu_op_t        ld_op,
        input  logic [STQ_W:0] stq_col,
        output logic           has_hazard,
        output logic           fwd_hit,
        output logic [63:0]    fwd_data
    );
        logic [1:0]     ld_sz;
        logic           ld_split;
        logic [7:0]     ld_m8;
        logic [STQ_W:0] cnt;
        logic [63:0]    raw_dw;

        ld_sz      = lsu_size(ld_op);
        ld_split   = (ld_sz == 2'b11) && ld_addr[2];
        ld_m8      = calc_mask8(ld_addr[2:0], ld_sz);
        cnt        = stq_col - stq_head;
        has_hazard = 1'b0;
        fwd_hit    = 1'b0;
        fwd_data   = 64'd0;
        raw_dw     = 64'd0;

        for (int k = 0; k < STQ_N; k++) begin
            if ((STQ_W+1)'(k) < cnt) begin
                logic [STQ_W-1:0] si;
                logic [31:0]      sa;
                logic [1:0]       ssz;
                logic             ssplit;
                logic [7:0]       sm8;
                logic             same_dw;
                logic             near_dw;

                si     = stq_head[STQ_W-1:0] + STQ_W'(k);
                sa     = stq_addr[si];
                ssz    = lsu_size(stq_op[si]);
                ssplit = (ssz == 2'b11) && sa[2];
                sm8    = calc_mask8(sa[2:0], ssz);
                same_dw = (ld_addr[31:3] == sa[31:3]);
                near_dw = same_dw || ((ld_addr[31:3] + 29'd1) == sa[31:3]) ||
                          ((sa[31:3] + 29'd1) == ld_addr[31:3]);

                if (!stq_addr_v[si]) begin
                    has_hazard = 1'b1;
                    fwd_hit    = 1'b0;
                end
                else if (ld_split || ssplit) begin
                    if (near_dw) begin
                        has_hazard = 1'b1;
                        fwd_hit    = 1'b0;
                    end
                end
                else if (same_dw && ((ld_m8 & sm8) != 8'd0)) begin
                    // Youngest overlapping older store (k increases oldest -> youngest!)
                    if (((ld_m8 & ~sm8) == 8'd0) && stq_data_v[si]) begin
                        has_hazard = 1'b0;
                        fwd_hit    = 1'b1;
                        raw_dw     = pack_st_data(sa[2:0], ssz, stq_raw_data[si]) >> {ld_addr[2:0], 3'b000};
                    end
                    else begin
                        has_hazard = 1'b1;
                        fwd_hit    = 1'b0;
                    end
                end
            end
        end
        if (fwd_hit) begin
            fwd_data = format_load_data(ld_op, raw_dw);
        end
    endfunction

    // Port 0 ownership flags & arbitration
    logic        m1_ld0_dc_active;  // 1 if Load 0 has an active L1D Port 0 lookup/miss
    logic        st_mmio_active;    // 1 if ROB-head uncached store is active on L1D Port 0
    logic        ser_atomic_active; // 1 if ROB-head LR/SC/AMO is active on L1D Port 0

    // Serial FSM & MMIO Store request signals (driven below)
    logic        ser_dc_req;
    logic        ser_dc_write;
    logic        ser_dc_atomic;
    lsu_op_t     ser_dc_op;
    logic [31:0] ser_dc_addr;
    logic [63:0] ser_dc_wdata;
    logic        st_mmio_req;

    // Port 0 busy right now (cannot accept a new non-load-hit request)
    logic p0_in_use_not_finishing;
    assign p0_in_use_not_finishing = (m1_ld0_dc_active && !dcache.resp_valid) ||
                                     st_drain_active || st_mmio_active || ser_atomic_active;

    // Committed RAM Store Drain request (independent of dcache.req_ready -> breaks ready->valid loop!)
    logic             st_drain_req;
    logic [STQ_W-1:0] st_head_idx;
    assign st_head_idx  = stq_head[STQ_W-1:0];
    assign st_drain_req = stq_has_committed && !m1_ld0_dc_active && !st_drain_active &&
                          !st_mmio_active && !ser_atomic_active && !ser_dc_req;

    // Load 0 AGU Evaluation (check_stq_fwd deferred to M1_LD0 in parallel with L1D BRAM read!)
    logic        ex_ld0_alive;
    logic        ex_ld0_not_br_sq;
    logic [31:0] ex_ld0_addr;
    logic        ex_ld0_misal;
    logic        ex_ld0_in_ram;
    logic        ex_ld0_need_hd_now;
    logic        ex_ld0_dc_req;
    logic        ex_ld0_dc_launch;
    logic        ex_ld0_do_replay;

    always_comb begin
        ex_ld0_not_br_sq   = ex_ld0_v && !((ex_ld0_brmask & br_squash_mask) != 4'b0);
        ex_ld0_alive       = ex_ld0_not_br_sq && !flush_all;
        ex_ld0_addr        = byp_int(ex_ld0_prs1, ex_ld0_base) + ex_ld0_imm;
        ex_ld0_misal       = is_addr_misaligned(ex_ld0_op, ex_ld0_addr);
        ex_ld0_in_ram      = in_installed_ram(ex_ld0_addr);
        ex_ld0_need_hd_now = !ex_ld0_in_ram &&
                             !((ex_ld0_rob == rob_head[ROB_W-1:0]) && !stq_has_committed && !csr_irq_pending);
        ex_ld0_dc_req      = ex_ld0_not_br_sq && !ex_ld0_misal &&
                             !ex_ld0_need_hd_now && !ser_dc_req && !st_mmio_req && !st_drain_req &&
                             !st_drain_active && !st_mmio_active && !ser_atomic_active && !m1_ld0_miss_wait;
        ex_ld0_dc_launch   = ex_ld0_dc_req && !flush_all && !p0_in_use_not_finishing && dcache.req_ready;
        ex_ld0_do_replay   = ex_ld0_alive && !ex_ld0_misal && !ex_ld0_dc_launch;
    end

    // Lightweight address-only STQ overlap check for Port 1 (runs in M1_LD1 in parallel with L1D Port 1!)
    function automatic logic check_stq_overlap_only(
        input logic [31:0]    ld_addr,
        input logic [STQ_W:0] stq_col
    );
        logic [STQ_W:0] cnt;
        logic           hit;
        cnt = stq_col - stq_head;
        hit = 1'b0;
        for (int k = 0; k < STQ_N; k++) begin
            if ((STQ_W+1)'(k) < cnt) begin
                logic [STQ_W-1:0] si;
                logic [31:0]      sa;
                si = stq_head[STQ_W-1:0] + STQ_W'(k);
                sa = stq_addr[si];
                if (!stq_addr_v[si] ||
                    (ld_addr[31:3] == sa[31:3]) ||
                    ((sa[31:3] + 29'd1) == ld_addr[31:3])) begin
                    hit = 1'b1;
                end
            end
        end
        return hit;
    endfunction

    // Load 1 AGU Evaluation (STQ overlap deferred to M1_LD1 in parallel with L1D Port 1!)
    logic        ex_ld1_alive;
    logic        ex_ld1_dc_req;
    logic [31:0] ex_ld1_addr;
    logic        ex_ld1_misal;
    logic        ex_ld1_in_ram;
    logic        ex_ld1_split;
    logic        ex_ld1_dc_launch;
    logic        ex_ld1_do_replay;

    always_comb begin
        ex_ld1_alive     = ex_ld1_v && !flush_all && !((ex_ld1_brmask & br_squash_mask) != 4'b0);
        ex_ld1_addr      = byp_int(ex_ld1_prs1, ex_ld1_base) + ex_ld1_imm;
        ex_ld1_misal     = is_addr_misaligned(ex_ld1_op, ex_ld1_addr);
        ex_ld1_in_ram    = in_installed_ram(ex_ld1_addr);
        ex_ld1_split     = (lsu_size(ex_ld1_op) == 2'b11) && ex_ld1_addr[2];
        ex_ld1_dc_req    = ex_ld1_v && !((ex_ld1_brmask & br_squash_mask) != 4'b0) &&
                           !ex_ld1_misal && ex_ld1_in_ram && !ex_ld1_split;
        ex_ld1_dc_launch = ex_ld1_dc_req && !flush_all;
        ex_ld1_do_replay = ex_ld1_alive && !ex_ld1_dc_launch;
    end

    // Drive L1D Port 0 & Port 1 requests!
    always_comb begin
        dcache.req_valid  = 1'b0;
        dcache.req_write  = 1'b0;
        dcache.req_atomic = 1'b0;
        dcache.req_lsu_op = 5'd0;
        dcache.req_addr   = 32'd0;
        dcache.req_size   = 2'b10;
        dcache.req_wdata  = 64'd0;

        if (ser_dc_req) begin
            dcache.req_valid  = 1'b1;
            dcache.req_write  = ser_dc_write;
            dcache.req_atomic = ser_dc_atomic;
            dcache.req_lsu_op = ser_dc_op;
            dcache.req_addr   = ser_dc_addr;
            dcache.req_size   = 2'b10;
            dcache.req_wdata  = ser_dc_wdata;
        end
        else if (st_mmio_req) begin
            dcache.req_valid  = 1'b1;
            dcache.req_write  = 1'b1;
            dcache.req_atomic = 1'b0;
            dcache.req_lsu_op = stq_op[st_cm_idx];
            dcache.req_addr   = stq_addr[st_cm_idx];
            dcache.req_size   = lsu_size(stq_op[st_cm_idx]);
            dcache.req_wdata  = stq_raw_data[st_cm_idx];
        end
        else if (st_drain_req) begin
            dcache.req_valid  = 1'b1;
            dcache.req_write  = 1'b1;
            dcache.req_atomic = 1'b0;
            dcache.req_lsu_op = stq_op[st_head_idx];
            dcache.req_addr   = stq_addr[st_head_idx];
            dcache.req_size   = lsu_size(stq_op[st_head_idx]);
            dcache.req_wdata  = stq_raw_data[st_head_idx];
        end
        else if (ex_ld0_dc_req) begin
            dcache.req_valid  = 1'b1;
            dcache.req_write  = 1'b0;
            dcache.req_atomic = 1'b0;
            dcache.req_lsu_op = ex_ld0_op;
            dcache.req_addr   = ex_ld0_addr;
            dcache.req_size   = lsu_size(ex_ld0_op);
            dcache.req_wdata  = 64'd0;
        end
    end

    // Port 1 (DUAL_READ)
    assign dcache.squash_miss = 1'b0;
    assign dcache.req2_valid  = ex_ld1_dc_req;
    assign dcache.req2_addr  = ex_ld1_addr;
    assign dcache.req2_size  = lsu_size(ex_ld1_op);

    // M1 Load Completion, Parallel STQ Forwarding & Miss/Replay Pulse Evaluation
    logic        m1_ld0_alive;
    logic        m1_ld0_dc_done;
    logic        m1_ld0_stq_haz;
    logic        m1_ld0_fwd_hit;
    logic [63:0] m1_ld0_fwd_data;
    logic        m1_ld0_fault;
    logic [63:0] m1_ld0_result;

    logic        m1_ld1_alive;
    logic        m1_ld1_stq_haz;
    logic        m1_ld1_dc_hit;
    logic [63:0] m1_ld1_result;

    always_comb begin
        check_stq_fwd(m1_ld0_addr, m1_ld0_op, m1_ld0_stq_col, m1_ld0_stq_haz, m1_ld0_fwd_hit, m1_ld0_fwd_data);
    end

    assign m1_ld0_alive   = m1_ld0_v && !m1_ld0_squashed && !flush_all &&
                            !((m1_ld0_brmask & br_squash_mask) != 4'b0);
    assign m1_ld0_dc_done = m1_ld0_dc_active && dcache.resp_valid;
    assign m1_ld0_fault   = m1_ld0_alive && (m1_ld0_misaligned ||
                            (!m1_ld0_stq_haz && !m1_ld0_fwd_hit && m1_ld0_dc_done && dcache.resp_fault));
    assign m1_ld0_hit_now = m1_ld0_alive && !m1_ld0_replay && !m1_ld0_misaligned && !m1_ld0_stq_haz &&
                            (m1_ld0_fwd_hit || (m1_ld0_dc_done && !dcache.resp_fault));
    assign m1_ld0_result  = m1_ld0_fwd_hit ? m1_ld0_fwd_data : format_load_data(m1_ld0_op, dcache.resp_rdata);

    // Pulse m1_ld0_miss on the FIRST M1 cycle if Load 0 did not produce valid hit data!
    assign m1_ld0_miss    = m1_ld0_v && !m1_ld0_miss_wait && !m1_ld0_squashed &&
                            (m1_ld0_replay || m1_ld0_misaligned || m1_ld0_stq_haz ||
                             (!m1_ld0_fwd_hit && m1_ld0_dc_active && (!dcache.resp_valid || dcache.resp_fault)));

    assign m1_ld1_alive   = m1_ld1_v && !flush_all && !((m1_ld1_brmask & br_squash_mask) != 4'b0);
    assign m1_ld1_stq_haz = check_stq_overlap_only(m1_ld1_addr, m1_ld1_stq_col);
    assign m1_ld1_dc_hit  = m1_ld1_alive && !m1_ld1_replay && !m1_ld1_stq_haz &&
                            dcache.resp2_valid && dcache.resp2_hit;
    assign m1_ld1_hit_now = m1_ld1_dc_hit;
    assign m1_ld1_result  = format_load_data(m1_ld1_op, dcache.resp2_rdata);
    assign m1_ld1_miss    = m1_ld1_v && !m1_ld1_hit_now;

    // =========================================================================
    // CSR File & Non-Speculative Serializing FSM (at ROB head)
    // =========================================================================
    typedef enum logic [3:0] {
        SER_IDLE       = 4'd0,
        SER_CSR_EXEC   = 4'd1,
        SER_FENCE      = 4'd2,
        SER_FENCE_I_DC = 4'd3,
        SER_FENCE_I_IC = 4'd4,
        SER_ATOMIC_REQ = 4'd5,
        SER_ATOMIC_WAIT= 4'd6,
        SER_WFI        = 4'd7,
        SER_HALT_FLUSH = 4'd8,
        SER_HALTED     = 4'd9
    } ser_state_t;

    ser_state_t  ser_state;
    logic        ser_fence_clean_r;
    logic [31:0] ser_wfi_next_pc;
    logic [31:0] ser_amo_addr_r;
    logic [31:0] ser_amo_wdata_r;
    logic        halt_r;

    assign halted        = halt_r;
    assign flushed       = dcache.flushed;
    assign f0_halt_fetch = (ser_state inside {SER_FENCE_I_IC, SER_WFI, SER_HALT_FLUSH, SER_HALTED});

    // CSR interface signals
    logic        csr_req_v;
    logic [31:0] csr_wdata;
    logic [31:0] csr_rdata;
    logic        csr_illegal;
    logic        csr_trap_take;
    logic [31:0] csr_trap_pc;
    logic [31:0] csr_trap_cause;
    logic [31:0] csr_trap_val;
    logic        csr_mret_take;
    logic [31:0] csr_mtvec;
    logic [31:0] csr_mepc;
    logic        csr_mie_global;
    logic        csr_mie_any_local;
    logic        csr_wfi_wake;
    logic [31:0] csr_irq_cause;
    logic [31:0] csr_irq_tval;

    // Commit retirement count & FP updates to CSR
    logic [2:0]  cm_retire_cnt;
    logic        cm_fp_dirty;
    logic        cm_fflags_we;
    logic [4:0]  cm_fflags;

    nova_csr #(
        .HART_ID    (32'(HART_ID)),
        .MISA_EXT   (NOVA_MISA_EXT),
        .MAX_RETIRE (3)
    ) u_csr (
        .clk           (clk),
        .n_rst         (n_rst),
        .soft_irq      (soft_irq),
        .timer_irq     (timer_irq),
        .external_irq  (external_irq),
        .wb_err_pulse  (dcache.wb_failed),
        .wb_err_line   (dcache.wb_failed_line),
        .retire_count  (cm_retire_cnt),
        .fp_dirty_set  (cm_fp_dirty),
        .fflags_we     (cm_fflags_we),
        .fflags_set    (cm_fflags),
        .csr_valid     (csr_req_v),
        .csr_op        (ser_uop.sys_op),
        .csr_addr      (ser_uop.csr_addr),
        .csr_rs1       (ser_uop.rs1),
        .csr_wdata     (csr_wdata),
        .csr_rdata     (csr_rdata),
        .csr_illegal   (csr_illegal),
        .trap_take     (csr_trap_take),
        .trap_pc       (csr_trap_pc),
        .trap_cause    (csr_trap_cause),
        .trap_val      (csr_trap_val),
        .mret_take     (csr_mret_take),
        .mtvec_out     (csr_mtvec),
        .mepc_out      (csr_mepc),
        .fs_off        (csr_fs_off),
        .fcsr_frm      (csr_frm),
        .mie_global    (csr_mie_global),
        .mie_any_local (csr_mie_any_local),
        .wfi_wake      (csr_wfi_wake),
        .irq_pending   (csr_irq_pending),
        .irq_cause     (csr_irq_cause),
        .irq_tval      (csr_irq_tval)
    );

    // =========================================================================
    // 3-Wide In-Order Commit, Serial Execution & Trap / Interrupt Control
    // =========================================================================
    logic [ROB_W-1:0] rh0, rh1, rh2;
    assign rh0 = rob_head[ROB_W-1:0];
    assign rh1 = rob_head[ROB_W-1:0] + ROB_W'(1);
    assign rh2 = rob_head[ROB_W-1:0] + ROB_W'(2);

    logic        ser_at_head;
    logic        ser_ready_to_run;
    assign ser_at_head      = rob_valid[rh0] && rob_is_serial[rh0];
    assign ser_ready_to_run = ser_at_head && !stq_has_committed && !m1_ld0_dc_active && !st_drain_active && !st_mmio_active;

    assign ser_rf_active    = (ser_state == SER_IDLE) && ser_at_head;
    assign ser_dcache_busy  = (ser_state == SER_FENCE) || (ser_state == SER_FENCE_I_DC) ||
                              (ser_state == SER_ATOMIC_REQ) || (ser_state == SER_ATOMIC_WAIT) ||
                              (ser_state == SER_HALT_FLUSH) || (ser_state == SER_HALTED) ||
                              ser_ready_to_run;

    assign dcache.fence_req = (ser_state == SER_FENCE) && !ser_fence_clean_r;
    assign dcache.clean_req = ((ser_state == SER_FENCE) && ser_fence_clean_r) || (ser_state == SER_FENCE_I_DC);
    assign dcache.halt_req  = (ser_state == SER_HALT_FLUSH) || (ser_state == SER_HALTED);
    assign icache.invalidate = (ser_state == SER_FENCE_I_IC);

    // Serial WB port signals (muxed onto Int PRF Port 3 since L1D Port 0 is idle during serial ops!)
    logic             ser_wb_int_we;
    logic [PRF_W-1:0] ser_wb_int_prd;
    logic [31:0]      ser_wb_int_val;

    // Commit control outputs
    logic [1:0]       cm_pop_cnt;
    logic             cm_pop_store;
    logic             cm_pop_mmio_store;
    logic [1:0]       cm_pop_loads;
    logic             ser_complete_retire;
    logic             ser_clear_inflight;

    // Branch resolution outputs from WB_BR
    logic             wb_br_live;
    logic [1:0]       wb_br_cid;
    logic [3:0]       wb_br_brmask;

    assign br_mispred_fire = wb_br_valid && wb_br_mispred;
    assign br_mispred_cid  = wb_br_cid;
    assign br_mispred_pc   = wb_br_target;
    assign br_resolve_ok   = wb_br_valid && !wb_br_mispred;
    assign br_resolve_cid  = wb_br_cid;

    // Pending MMIO store at rob_head (independent of dcache.req_ready)
    logic             rh0_is_mmio_store;
    logic [STQ_W-1:0] st_cm_idx;
    assign st_cm_idx         = stq_commit[STQ_W-1:0];
    assign rh0_is_mmio_store = rob_valid[rh0] && rob_done[rh0] &&
                               !rob_trap[rh0] && rob_is_store[rh0] &&
                               !in_installed_ram(stq_addr[st_cm_idx]);
    assign st_mmio_req       = rh0_is_mmio_store && !stq_has_committed && !m1_ld0_dc_active &&
                               !st_drain_active && !st_mmio_active && !ser_atomic_active &&
                               !ser_dc_req && (ser_state == SER_IDLE) && !csr_irq_pending;

    // CSR request & write data (uses registered ser_amo_addr_r captured in SER_IDLE -> breaks u_prf path!)
    assign csr_req_v = (ser_state == SER_CSR_EXEC);
    assign csr_wdata = ser_uop.use_imm ? {27'd0, ser_uop.rs1} : ser_amo_addr_r;

    always_comb begin
        logic             seen_st, seen_br, stop_cm;
        logic [ROB_W-1:0] ridx;
        logic             c_is_mmio_st;

        flush_all           = 1'b0;
        flush_pc            = 32'd0;
        csr_trap_take       = 1'b0;
        csr_trap_pc         = 32'd0;
        csr_trap_cause      = 32'd0;
        csr_trap_val        = 32'd0;
        csr_mret_take       = 1'b0;
        cm_pop_cnt          = 2'd0;
        cm_retire_cnt       = 3'd0;
        cm_pop_store        = 1'b0;
        cm_pop_mmio_store   = 1'b0;
        cm_pop_loads        = 2'd0;
        cm_fp_dirty         = 1'b0;
        cm_fflags_we        = 1'b0;
        cm_fflags           = 5'd0;
        cm_br_valid         = 1'b0;
        cm_br_is_cond       = 1'b0;
        cm_br_taken         = 1'b0;
        cm_br_type          = 2'b00;
        ser_wb_int_we       = 1'b0;
        ser_wb_int_prd      = ser_prd;
        ser_wb_int_val      = 32'd0;
        ser_complete_retire = 1'b0;
        ser_clear_inflight  = 1'b0;
        ser_dc_req          = 1'b0;
        ser_dc_write        = 1'b0;
        ser_dc_atomic       = 1'b0;
        ser_dc_op           = ser_uop.lsu_op;
        ser_dc_addr         = ser_amo_addr_r;
        ser_dc_wdata        = {32'd0, ser_amo_wdata_r};
        seen_st             = 1'b0;
        seen_br             = 1'b0;
        stop_cm             = 1'b0;
        ridx                = '0;
        c_is_mmio_st        = 1'b0;

        // 1. Active Serial FSM states
        if (ser_state == SER_WFI) begin
            if (csr_wfi_wake) begin
                if (csr_mie_global) begin
                    csr_trap_take  = 1'b1;
                    csr_trap_pc    = ser_wfi_next_pc;
                    csr_trap_cause = csr_irq_cause;
                    csr_trap_val   = csr_irq_tval;
                    flush_all      = 1'b1;
                    flush_pc       = csr_mtvec;
                end
                else begin
                    flush_all = 1'b1;
                    flush_pc  = ser_wfi_next_pc;
                end
            end
        end
        else if (ser_state == SER_HALT_FLUSH || ser_state == SER_HALTED) begin
            // Hold halted
        end
        else if (ser_state == SER_CSR_EXEC) begin
            if (csr_illegal) begin
                csr_trap_take      = 1'b1;
                csr_trap_pc        = ser_pc;
                csr_trap_cause     = CAUSE_ILLEGAL_INSN;
                csr_trap_val       = ser_raw;
                flush_all          = 1'b1;
                flush_pc           = csr_mtvec;
                ser_clear_inflight = 1'b1;
            end
            else begin
                ser_wb_int_we       = ser_uop.rd_we && (ser_uop.rd != 5'd0);
                ser_wb_int_prd      = ser_prd;
                ser_wb_int_val      = csr_rdata;
                cm_pop_cnt          = 2'd1;
                cm_retire_cnt       = 3'd1;
                ser_complete_retire = 1'b1;
                ser_clear_inflight  = 1'b1;
                // Redirect frontend so younger insns re-decode with updated mstatus.FS / fcsr.frm!
                flush_all           = 1'b1;
                flush_pc            = ser_pc + (ser_is_rvc ? 32'd2 : 32'd4);
            end
        end
        else if (ser_state == SER_FENCE) begin
            if (ser_fence_clean_r ? dcache.clean_done : dcache.fence_done) begin
                cm_pop_cnt          = 2'd1;
                cm_retire_cnt       = 3'd1;
                ser_complete_retire = 1'b1;
                ser_clear_inflight  = 1'b1;
            end
        end
        else if (ser_state == SER_FENCE_I_IC) begin
            if (icache.invalidate_done) begin
                cm_pop_cnt          = 2'd1;
                cm_retire_cnt       = 3'd1;
                ser_complete_retire = 1'b1;
                ser_clear_inflight  = 1'b1;
                flush_all           = 1'b1;
                flush_pc            = ser_pc + (ser_is_rvc ? 32'd2 : 32'd4);
            end
        end
        else if (ser_state == SER_ATOMIC_REQ) begin
            if (ser_amo_addr_r[1:0] != 2'b00) begin
                csr_trap_take      = 1'b1;
                csr_trap_pc        = ser_pc;
                csr_trap_cause     = (ser_uop.lsu_op == LSU_LR) ? CAUSE_LOAD_MISALIGNED : CAUSE_STORE_MISALIGNED;
                csr_trap_val       = ser_amo_addr_r;
                flush_all          = 1'b1;
                flush_pc           = csr_mtvec;
                ser_clear_inflight = 1'b1;
            end
            else begin
                ser_dc_req    = 1'b1;
                ser_dc_write  = (ser_uop.lsu_op != LSU_LR);
                ser_dc_atomic = 1'b1;
                ser_dc_op     = ser_uop.lsu_op;
                ser_dc_addr   = ser_amo_addr_r;
                ser_dc_wdata  = {32'd0, ser_amo_wdata_r};
            end
        end
        else if (ser_state == SER_ATOMIC_WAIT) begin
            // Check purely registered dcache.resp_fault first to sever BRAM tag -> flush_all!
            if (dcache.resp_fault) begin
                csr_trap_take      = 1'b1;
                csr_trap_pc        = ser_pc;
                csr_trap_cause     = (ser_uop.lsu_op == LSU_LR) ? CAUSE_LOAD_ACCESS_FAULT : CAUSE_STORE_ACCESS_FAULT;
                csr_trap_val       = ser_amo_addr_r;
                flush_all          = 1'b1;
                flush_pc           = csr_mtvec;
                ser_clear_inflight = 1'b1;
            end
            else if (dcache.resp_valid) begin
                ser_wb_int_we       = ser_uop.rd_we && (ser_uop.rd != 5'd0);
                ser_wb_int_prd      = ser_prd;
                ser_wb_int_val      = dcache.resp_rdata[31:0];
                cm_pop_cnt          = 2'd1;
                cm_retire_cnt       = 3'd1;
                ser_complete_retire = 1'b1;
                ser_clear_inflight  = 1'b1;
            end
        end
        // 2. Active MMIO store at ROB head completing
        else if (st_mmio_active) begin
            if (dcache.resp_fault) begin
                csr_trap_take  = 1'b1;
                csr_trap_pc    = rob_pc[rh0];
                csr_trap_cause = CAUSE_STORE_ACCESS_FAULT;
                csr_trap_val   = stq_addr[st_cm_idx];
                flush_all      = 1'b1;
                flush_pc       = csr_mtvec;
            end
            else if (dcache.resp_valid) begin
                cm_pop_cnt        = 2'd1;
                cm_retire_cnt     = 3'd1;
                cm_pop_store      = 1'b1;
                cm_pop_mmio_store = 1'b1;
            end
        end
        // 3. Pending external/timer/software interrupt at clean ROB-head / idle boundary!
        else if (csr_irq_pending && !stq_has_committed && !m1_ld0_dc_active && !st_drain_active &&
                 (rob_valid[rh0] || (rn_cnt != 2'd0))) begin
            csr_trap_take      = 1'b1;
            csr_trap_pc        = rob_valid[rh0] ? rob_pc[rh0] : rn_pc[0];
            csr_trap_cause     = csr_irq_cause;
            csr_trap_val       = csr_irq_tval;
            flush_all          = 1'b1;
            flush_pc           = csr_mtvec;
            ser_clear_inflight = 1'b1;
        end
        // 4. Serializing instruction at ROB head ready to start
        else if (ser_ready_to_run) begin
            if (ser_fault) begin
                csr_trap_take      = 1'b1;
                csr_trap_pc        = ser_pc;
                csr_trap_cause     = CAUSE_INSN_ACCESS_FAULT;
                csr_trap_val       = ser_fault_hi ? (ser_pc + 32'd2) : ser_pc;
                flush_all          = 1'b1;
                flush_pc           = csr_mtvec;
                ser_clear_inflight = 1'b1;
            end
            else if (ser_uop.illegal) begin
                csr_trap_take      = 1'b1;
                csr_trap_pc        = ser_pc;
                csr_trap_cause     = CAUSE_ILLEGAL_INSN;
                csr_trap_val       = ser_raw;
                flush_all          = 1'b1;
                flush_pc           = csr_mtvec;
                ser_clear_inflight = 1'b1;
            end
            else if (ser_uop.fu == FU_SYSTEM) begin
                case (ser_uop.sys_op)
                    SYS_ECALL: begin
                        csr_trap_take      = 1'b1;
                        csr_trap_pc        = ser_pc;
                        csr_trap_cause     = CAUSE_ECALL_M;
                        csr_trap_val       = 32'd0;
                        flush_all          = 1'b1;
                        flush_pc           = csr_mtvec;
                        ser_clear_inflight = 1'b1;
                    end

                    SYS_EBREAK: begin
                        csr_trap_take      = 1'b1;
                        csr_trap_pc        = ser_pc;
                        csr_trap_cause     = CAUSE_BREAKPOINT;
                        csr_trap_val       = ser_pc;
                        flush_all          = 1'b1;
                        flush_pc           = csr_mtvec;
                        ser_clear_inflight = 1'b1;
                    end

                    SYS_MRET: begin
                        csr_mret_take       = 1'b1;
                        cm_pop_cnt          = 2'd1;
                        cm_retire_cnt       = 3'd1;
                        ser_complete_retire = 1'b1;
                        ser_clear_inflight  = 1'b1;
                        flush_all           = 1'b1;
                        flush_pc            = csr_mepc;
                    end

                    SYS_WFI: begin
                        cm_pop_cnt          = 2'd1;
                        cm_retire_cnt       = 3'd1;
                        ser_complete_retire = 1'b1;
                        ser_clear_inflight  = 1'b1;
                        // Transition to SER_WFI or SER_HALT_FLUSH happens in always_ff if !csr_wfi_wake
                    end

                    default: begin
                        // SYS_FENCE / SYS_FENCE_I transition in always_ff
                    end
                endcase
            end
            else if (ser_uop.is_atomic) begin
                // Capture prf_int_rd[0..1] into ser_amo_*_r and check alignment in SER_ATOMIC_REQ!
            end
        end
        // 5. Normal 3-wide In-Order ROB Commit!
        else if (rob_valid[rh0] && rob_done[rh0] && !rob_is_serial[rh0]) begin
            if (rob_trap[rh0]) begin
                // Wait for committed RAM stores to stay intact while flushing younger ops!
                csr_trap_take  = 1'b1;
                csr_trap_pc    = rob_pc[rh0];
                csr_trap_cause = {27'd0, rob_tcause[rh0]};
                csr_trap_val   = rob_tval[rh0];
                flush_all      = 1'b1;
                flush_pc       = csr_mtvec;
            end
            else if (rob_replay[rh0]) begin
                // RVWMO CoRR snoop-hit load replay: restart cleanly from this load PC!
                flush_all = 1'b1;
                flush_pc  = rob_pc[rh0];
            end
            else if (rh0_is_mmio_store) begin
                // Wait for st_mmio_req to launch and complete on L1D Port 0
            end
            else begin
                // Commit up to 3 consecutive done, non-trapping, non-serializing ROB entries!
                // Cap at 1 store and 1 branch per commit cycle for simple bookkeeping.
                for (int c = 0; c < 3; c++) begin
                    ridx = rob_head[ROB_W-1:0] + ROB_W'(c);
                    c_is_mmio_st = rob_is_store[ridx] && !in_installed_ram(stq_addr[st_cm_idx]);

                    if (!stop_cm && rob_valid[ridx] && rob_done[ridx] &&
                        !rob_trap[ridx] && !rob_replay[ridx] && !rob_is_serial[ridx] &&
                        ((rob_br_mask[ridx] & ({2'b00, active_br_mask} & ~(wb_br_valid && !wb_br_mispred ? (4'b1 << wb_br_cid) : 4'b0))) == 4'b0) &&
                        !(rob_is_store[ridx] && (seen_st || c_is_mmio_st)) &&
                        !(rob_is_branch[ridx] && seen_br)) begin
                        cm_pop_cnt    = 2'(c + 1);
                        cm_retire_cnt = 3'(c + 1);
                        if (rob_is_store[ridx]) begin
                            seen_st      = 1'b1;
                            cm_pop_store = 1'b1;
                        end
                        if (rob_is_load[ridx]) begin
                            cm_pop_loads = cm_pop_loads + 2'd1;
                        end
                        if (rob_is_branch[ridx]) begin
                            seen_br       = 1'b1;
                            cm_br_valid   = 1'b1;
                            cm_br_is_cond = rob_br_is_cond[ridx];
                            cm_br_taken   = rob_br_taken[ridx];
                            cm_br_type    = rob_br_type[ridx];
                        end
                        if (rob_fp_dirty[ridx]) cm_fp_dirty  = 1'b1;
                        if (rob_fflags_we[ridx]) begin
                            cm_fflags_we = 1'b1;
                            cm_fflags    = cm_fflags | rob_fflags[ridx];
                        end
                    end
                    else begin
                        stop_cm = 1'b1;
                    end
                end
            end
        end
    end

    // =========================================================================
    // Post-Commit Architectural RAT & Circular Free-List FIFO Push Vectors
    // =========================================================================
    logic [PRF_W-1:0] next_crat  [0:31];
    logic [PRF_W-1:0] next_fcrat [0:31];
    logic [1:0]       cm_int_free_cnt;
    logic [PRF_W-1:0] cm_int_old [0:2];
    logic [1:0]       cm_fp_free_cnt;
    logic [PRF_W-1:0] cm_fp_old  [0:2];

    always_comb begin
        logic [ROB_W-1:0] ridx;
        for (int r = 0; r < 32; r++) begin
            next_crat[r]  = crat[r];
            next_fcrat[r] = fcrat[r];
        end
        cm_int_free_cnt = 2'd0;
        cm_fp_free_cnt  = 2'd0;
        for (int k = 0; k < 3; k++) begin
            cm_int_old[k] = 6'd0;
            cm_fp_old[k]  = 6'd0;
        end
        ridx = '0;

        for (int c = 0; c < 3; c++) begin
            ridx = rob_head[ROB_W-1:0] + ROB_W'(c);
            if (2'(c) < cm_pop_cnt) begin
                if (rob_rd_we[ridx] && !rob_rd_is_fp[ridx] && (rob_rd[ridx] != 5'd0)) begin
                    next_crat[rob_rd[ridx]]     = rob_prd[ridx];
                    cm_int_old[cm_int_free_cnt] = rob_old_prd[ridx];
                    cm_int_free_cnt             = cm_int_free_cnt + 2'd1;
                end
                else if (rob_rd_we[ridx] && rob_rd_is_fp[ridx]) begin
                    next_fcrat[rob_rd[ridx]]    = rob_prd[ridx];
                    cm_fp_old[cm_fp_free_cnt]   = rob_old_prd[ridx];
                    cm_fp_free_cnt              = cm_fp_free_cnt + 2'd1;
                end
            end
        end
    end

    // =========================================================================
    // Main Sequential State Update (Commit, WB, EX, RF, IQ, ROB, RAT, Checkpoints)
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int r = 0; r < 32; r++) begin
                irat[r]   <= PRF_W'(r);
                crat[r]   <= PRF_W'(r);
                frat[r]   <= PRF_W'(r);
                fcrat[r]  <= PRF_W'(r);
                int_fl[r] <= PRF_W'(32 + r);
                fp_fl[r]  <= PRF_W'(32 + r);
            end
            int_fl_head        <= 6'd0;
            arch_int_fl_head   <= 6'd0;
            int_fl_tail        <= 6'd32;
            fp_fl_head         <= 6'd0;
            arch_fp_fl_head    <= 6'd0;
            fp_fl_tail         <= 6'd32;
            int_prf_rdy        <= 64'h0000_0000_ffff_ffff;
            fp_prf_rdy         <= 64'h0000_0000_ffff_ffff;
            int_early_rdy      <= 64'h0000_0000_ffff_ffff;
            fp_early_rdy       <= 64'h0000_0000_ffff_ffff;
            active_br_mask     <= '0;
            for (int c = 0; c < CKPT_N; c++) begin
                ckpt_int_fl_head[c] <= 6'd0;
                ckpt_fp_fl_head[c]  <= 6'd0;
                ckpt_rob_tail[c]    <= '0;
                ckpt_stq_tail[c]    <= '0;
                ckpt_ldq_tail[c]    <= '0;
                ckpt_br_mask[c]     <= '0;
                ckpt_ptgt[c]        <= 32'd0;
                ckpt_meta[c]        <= '0;
                for (int r = 0; r < 32; r++) begin
                    ckpt_irat[c][r] <= '0;
                    ckpt_frat[c][r] <= '0;
                end
            end
            rob_valid          <= '0;
            rob_done           <= '0;
            rob_trap           <= '0;
            rob_replay         <= '0;
            rob_is_serial      <= '0;
            rob_is_store       <= '0;
            rob_is_load        <= '0;
            rob_is_branch      <= '0;
            rob_br_is_cond     <= '0;
            rob_br_taken       <= '0;
            rob_rd_we          <= '0;
            rob_rd_is_fp       <= '0;
            rob_fp_dirty       <= '0;
            rob_fflags_we      <= '0;
            rob_is_rvc         <= '0;
            rob_head           <= '0;
            rob_tail           <= '0;
            rob_free_r         <= (ROB_W+1)'(ROB_N);
            rn_serial_inflight <= 1'b0;
            ser_rob_idx        <= '0;
            ser_uop            <= '0;
            ser_pc             <= 32'd0;
            ser_raw            <= 32'd0;
            ser_prs1           <= '0;
            ser_prs2           <= '0;
            ser_prd            <= '0;
            ser_fault          <= 1'b0;
            ser_fault_hi       <= 1'b0;
            ser_is_rvc         <= 1'b0;
            int_iq_v           <= '0;
            int_iq_issued      <= '0;
            fp_iq_v            <= '0;
            fp_iq_issued       <= '0;
            ldq_v              <= '0;
            ldq_issued         <= '0;
            ldq_done           <= '0;
            ldq_spec_ld0       <= '0;
            ldq_spec_ld1       <= '0;
            ldq_retry_p0       <= '0;
            ldq_need_head      <= '0;
            ldq_in_ram         <= '0;
            ldq_head           <= '0;
            ldq_tail           <= '0;
            ldq_free_r         <= (LDQ_W+1)'(LDQ_N);
            stq_v              <= '0;
            stq_addr_v         <= '0;
            stq_data_v         <= '0;
            stq_agu_issued     <= '0;
            stq_dat_issued     <= '0;
            stq_committed      <= '0;
            stq_misaligned     <= '0;
            stq_head           <= '0;
            stq_commit         <= '0;
            stq_tail           <= '0;
            stq_free_r         <= (STQ_W+1)'(STQ_N);
            alu_bank_rr        <= 2'd2;
            st_drain_active    <= 1'b0;
            st_mmio_active     <= 1'b0;
            ser_atomic_active  <= 1'b0;
            ser_state          <= SER_IDLE;
            ser_fence_clean_r  <= 1'b0;
            ser_wfi_next_pc    <= 32'd0;
            ser_amo_addr_r     <= 32'd0;
            ser_amo_wdata_r    <= 32'd0;
            halt_r             <= 1'b0;
            wb_int_we          <= 5'd0;
            wb_fp_we           <= 4'd0;
            for (int p = 0; p < 5; p++) begin
                wb_int_prd[p] <= '0;
                wb_int_val[p] <= 32'd0;
            end
            for (int p = 0; p < 4; p++) begin
                wb_fp_prd[p] <= '0;
                wb_fp_val[p] <= 64'd0;
            end
            wb_br_valid        <= 1'b0;
            wb_br_mispred      <= 1'b0;
            wb_br_cid          <= 2'd0;
            wb_br_brmask       <= 4'd0;
            rf_a0_v <= 1'b0; ex_a0_v <= 1'b0;
            rf_a1_v <= 1'b0; ex_a1_v <= 1'b0;
            rf_a2_v <= 1'b0; ex_a2_v <= 1'b0;
            rf_f0_v <= 1'b0; ex_f0_v <= 1'b0;
            rf_f1_v <= 1'b0; ex_f1_v <= 1'b0;
            rf_ld0_v <= 1'b0; ex_ld0_v <= 1'b0;
            rf_ld1_v <= 1'b0; ex_ld1_v <= 1'b0;
            rf_st_agu_v <= 1'b0; ex_st_agu_v <= 1'b0;
            rf_st_dat_v <= 1'b0; ex_st_dat_v <= 1'b0;
            m1_ld0_v <= 1'b0; m1_ld0_dc_active <= 1'b0; m1_ld0_miss_wait <= 1'b0; m1_ld0_squashed <= 1'b0;
            m1_ld1_v <= 1'b0;
            mul_s1_v <= 1'b0; mul_s2_v <= 1'b0;
            div_busy <= 1'b0;
            cvt_s1_v <= 1'b0; cvt_s2_v <= 1'b0; cvt_s3_v <= 1'b0; cvt_s4_v <= 1'b0; cvt_s5_v <= 1'b0;
            fma_s1_v <= 1'b0; fma_s2_v <= 1'b0; fma_s3_v <= 1'b0;
            fma_s4_v <= 1'b0; fma_s5_v <= 1'b0; fma_s6_v <= 1'b0; fma_s7_v <= 1'b0;
            fma_s8_v <= 1'b0; fma_s9_v <= 1'b0; fma_s10_v <= 1'b0; fma_s11_v <= 1'b0;
            fdiv_busy <= 1'b0;
        end
        else begin
            // Default single-cycle pulses
            wb_int_we        <= 5'd0;
            wb_fp_we         <= 4'd0;
            wb_br_valid      <= 1'b0;
            int_prf_rdy[0]   <= 1'b1;
            int_early_rdy[0] <= 1'b1;

            // =================================================================
            // 1. Committed RAM Store Drain (runs independently of flushes!)
            // =================================================================
            if (st_drain_active) begin
                if (dcache.resp_valid) begin
                    st_drain_active     <= 1'b0;
                    stq_v[st_head_idx]  <= 1'b0;
                    stq_committed[st_head_idx] <= 1'b0;
                    stq_head            <= stq_head + (STQ_W+1)'(1);
                end
            end
            else if (st_drain_req && dcache.req_ready) begin
                st_drain_active <= 1'b1;
            end

            // MMIO Store tracking
            if (st_mmio_active) begin
                if (dcache.resp_valid) begin
                    st_mmio_active <= 1'b0;
                end
            end
            else if (st_mmio_req && dcache.req_ready) begin
                st_mmio_active <= 1'b1;
            end

            // =================================================================
            // 2. Architectural Commit Updates (crat, fcrat, free-list FIFOs, rob_head, stq_commit, ldq_head)
            // =================================================================
            if (cm_pop_cnt != 2'd0) begin
                if (cm_int_free_cnt != 2'd0) begin
                    for (int k = 0; k < 3; k++) begin
                        if (2'(k) < cm_int_free_cnt) begin
                            int_fl[int_fl_tail[4:0] + 5'(k)] <= cm_int_old[k];
                        end
                    end
                    int_fl_tail      <= int_fl_tail + {4'd0, cm_int_free_cnt};
                    arch_int_fl_head <= arch_int_fl_head + {4'd0, cm_int_free_cnt};
                end
                if (cm_fp_free_cnt != 2'd0) begin
                    for (int k = 0; k < 3; k++) begin
                        if (2'(k) < cm_fp_free_cnt) begin
                            fp_fl[fp_fl_tail[4:0] + 5'(k)] <= cm_fp_old[k];
                        end
                    end
                    fp_fl_tail      <= fp_fl_tail + {4'd0, cm_fp_free_cnt};
                    arch_fp_fl_head <= arch_fp_fl_head + {4'd0, cm_fp_free_cnt};
                end
                for (int r = 0; r < 32; r++) begin
                    crat[r]  <= next_crat[r];
                    fcrat[r] <= next_fcrat[r];
                end
                for (int c = 0; c < 3; c++) begin
                    if (2'(c) < cm_pop_cnt) begin
                        logic [ROB_W-1:0] ridx;
                        ridx            = rob_head[ROB_W-1:0] + ROB_W'(c);
                        rob_valid[ridx] <= 1'b0;
                    end
                end
                rob_head <= rob_head + (ROB_W+1)'(cm_pop_cnt);

                if (cm_pop_loads != 2'd0) begin
                    for (int l = 0; l < 3; l++) begin
                        if (2'(l) < cm_pop_loads) begin
                            logic [LDQ_W-1:0] li;
                            li         = ldq_head[LDQ_W-1:0] + LDQ_W'(l);
                            ldq_v[li]  <= 1'b0;
                        end
                    end
                    ldq_head <= ldq_head + (LDQ_W+1)'(cm_pop_loads);
                end

                if (cm_pop_store) begin
                    stq_commit <= stq_commit + (STQ_W+1)'(1);
                    if (cm_pop_mmio_store) begin
                        stq_v[st_cm_idx] <= 1'b0;
                        stq_head         <= stq_head + (STQ_W+1)'(1);
                    end
                    else begin
                        stq_committed[st_cm_idx] <= 1'b1;
                    end
                end
            end

            // Serial WB write into Int PRF Port 3 (even when CSR sets flush_all!)
            if (ser_wb_int_we) begin
                wb_int_we[3]                 <= 1'b1;
                wb_int_prd[3]                <= ser_wb_int_prd;
                wb_int_val[3]                <= ser_wb_int_val;
                int_prf_rdy[ser_wb_int_prd]  <= 1'b1;
                int_early_rdy[ser_wb_int_prd]<= 1'b1;
            end

            if (ser_clear_inflight) begin
                rn_serial_inflight <= 1'b0;
            end

            // =================================================================
            // 3. Serial FSM State Transitions
            // =================================================================
            case (ser_state)
                SER_IDLE: begin
                    if (ser_ready_to_run && !csr_irq_pending && !st_mmio_active) begin
                        if (!ser_fault && !ser_uop.illegal) begin
                            if (ser_uop.fu == FU_CSR) begin
                                ser_amo_addr_r <= prf_int_rd[0];
                                ser_state      <= SER_CSR_EXEC;
                            end
                            else if (ser_uop.fu == FU_SYSTEM) begin
                                if (ser_uop.sys_op == SYS_FENCE) begin
                                    ser_fence_clean_r <= ser_raw[26] || ser_raw[22];
                                    ser_state         <= SER_FENCE;
                                end
                                else if (ser_uop.sys_op == SYS_FENCE_I) begin
                                    ser_state <= SER_FENCE_I_DC;
                                end
                                else if (ser_uop.sys_op == SYS_WFI && !csr_wfi_wake) begin
                                    ser_wfi_next_pc <= ser_pc + (ser_is_rvc ? 32'd2 : 32'd4);
                                    if (!csr_mie_any_local) begin
                                        ser_state <= SER_HALT_FLUSH;
                                    end
                                    else begin
                                        ser_state <= SER_WFI;
                                    end
                                end
                            end
                            else if (ser_uop.is_atomic) begin
                                ser_amo_addr_r  <= prf_int_rd[0];
                                ser_amo_wdata_r <= prf_int_rd[1];
                                ser_state       <= SER_ATOMIC_REQ;
                            end
                        end
                    end
                end

                SER_CSR_EXEC: begin
                    ser_state <= SER_IDLE;
                end

                SER_FENCE: begin
                    if (ser_fence_clean_r ? dcache.clean_done : dcache.fence_done) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_FENCE_I_DC: begin
                    if (dcache.clean_done) begin
                        ser_state <= SER_FENCE_I_IC;
                    end
                end

                SER_FENCE_I_IC: begin
                    if (icache.invalidate_done) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_ATOMIC_REQ: begin
                    if (ser_amo_addr_r[1:0] != 2'b00) begin
                        ser_state <= SER_IDLE;
                    end
                    else if (dcache.req_ready) begin
                        ser_atomic_active <= 1'b1;
                        ser_state         <= SER_ATOMIC_WAIT;
                    end
                end

                SER_ATOMIC_WAIT: begin
                    if (dcache.resp_valid) begin
                        ser_atomic_active <= 1'b0;
                        ser_state         <= SER_IDLE;
                    end
                end

                SER_WFI: begin
                    if (csr_wfi_wake) begin
                        ser_state <= SER_IDLE;
                    end
                end

                SER_HALT_FLUSH: begin
                    if (dcache.flushed) begin
                        halt_r    <= 1'b1;
                        ser_state <= SER_HALTED;
                    end
                end

                SER_HALTED: begin
                    halt_r <= 1'b1;
                end

                default: begin
                    ser_state <= SER_IDLE;
                end
            endcase

            // =================================================================
            // 4. Full Flush (Trap / IRQ / MRET / CSR / FENCE.I / CoRR Replay)
            // =================================================================
            if (flush_all) begin
                for (int r = 0; r < 32; r++) begin
                    irat[r] <= next_crat[r];
                    frat[r] <= next_fcrat[r];
                end
                int_fl_head        <= arch_int_fl_head + {4'd0, cm_int_free_cnt};
                fp_fl_head         <= arch_fp_fl_head  + {4'd0, cm_fp_free_cnt};
                int_prf_rdy        <= 64'hffff_ffff_ffff_ffff;
                fp_prf_rdy         <= 64'hffff_ffff_ffff_ffff;
                int_early_rdy      <= 64'hffff_ffff_ffff_ffff;
                fp_early_rdy       <= 64'hffff_ffff_ffff_ffff;
                active_br_mask     <= '0;
                rob_valid          <= '0;
                rob_done           <= '0;
                rob_trap           <= '0;
                rob_replay         <= '0;
                rob_head           <= '0;
                rob_tail           <= '0;
                rob_free_r         <= (ROB_W+1)'(ROB_N);
                rn_serial_inflight <= 1'b0;
                int_iq_v           <= '0;
                int_iq_issued      <= '0;
                fp_iq_v            <= '0;
                fp_iq_issued       <= '0;
                ldq_v              <= '0;
                ldq_issued         <= '0;
                ldq_done           <= '0;
                ldq_head           <= '0;
                ldq_tail           <= '0;
                ldq_free_r         <= (LDQ_W+1)'(LDQ_N);
                // Keep ONLY already-committed RAM stores draining in STQ!
                for (int s = 0; s < STQ_N; s++) begin
                    if (!stq_committed[s]) begin
                        stq_v[s]          <= 1'b0;
                        stq_addr_v[s]     <= 1'b0;
                        stq_data_v[s]     <= 1'b0;
                        stq_agu_issued[s] <= 1'b0;
                        stq_dat_issued[s] <= 1'b0;
                    end
                end
                begin
                    logic [STQ_W:0] st_h_nxt, st_t_nxt;
                    st_h_nxt   = stq_head + (STQ_W+1)'((st_drain_active && dcache.resp_valid) ||
                                                       ((cm_pop_cnt != 2'd0) && cm_pop_store && cm_pop_mmio_store));
                    st_t_nxt   = stq_commit + (STQ_W+1)'(cm_pop_store);
                    stq_tail   <= st_t_nxt;
                    stq_free_r <= (STQ_W+1)'(STQ_N) - (st_t_nxt - st_h_nxt);
                end
                rf_a0_v <= 1'b0; ex_a0_v <= 1'b0;
                rf_a1_v <= 1'b0; ex_a1_v <= 1'b0;
                rf_a2_v <= 1'b0; ex_a2_v <= 1'b0;
                rf_f0_v <= 1'b0; ex_f0_v <= 1'b0;
                rf_f1_v <= 1'b0; ex_f1_v <= 1'b0;
                rf_ld0_v <= 1'b0; ex_ld0_v <= 1'b0;
                rf_ld1_v <= 1'b0; ex_ld1_v <= 1'b0;
                rf_st_agu_v <= 1'b0; ex_st_agu_v <= 1'b0;
                rf_st_dat_v <= 1'b0; ex_st_dat_v <= 1'b0;
                m1_ld1_v <= 1'b0;
                mul_s1_v <= 1'b0; mul_s2_v <= 1'b0;
                div_busy <= 1'b0;
                cvt_s1_v <= 1'b0; cvt_s2_v <= 1'b0; cvt_s3_v <= 1'b0; cvt_s4_v <= 1'b0; cvt_s5_v <= 1'b0;
                fma_s1_v <= 1'b0; fma_s2_v <= 1'b0; fma_s3_v <= 1'b0;
                fma_s4_v <= 1'b0; fma_s5_v <= 1'b0; fma_s6_v <= 1'b0; fma_s7_v <= 1'b0;
                fma_s8_v <= 1'b0; fma_s9_v <= 1'b0; fma_s10_v <= 1'b0; fma_s11_v <= 1'b0;
                fdiv_busy <= 1'b0;

                // If an L1D Port 0 refill is in flight OR a decoupled RAM read just launched on this cycle, drain it silently!
                if ((m1_ld0_dc_active && !dcache.resp_valid) || (ex_ld0_dc_req && dcache.req_ready)) begin
                    m1_ld0_v         <= 1'b1;
                    m1_ld0_dc_active <= 1'b1;
                    m1_ld0_squashed  <= 1'b1;
                    m1_ld0_miss_wait <= 1'b1;
                end
                else begin
                    m1_ld0_v         <= 1'b0;
                    m1_ld0_dc_active <= 1'b0;
                    m1_ld0_miss_wait <= 1'b0;
                    m1_ld0_squashed  <= 1'b0;
                end
            end
            else begin
                // =============================================================
                // 5. Normal Execution + 1-Cycle Branch Mispredict Recovery
                // =============================================================
                // 5a. Update checkpoints on branch resolve
                if (br_resolve_ok) begin
                    for (int c = 0; c < CKPT_N; c++) begin
                        ckpt_br_mask[c] <= ckpt_br_mask[c] & ~br_clear_mask;
                    end
                end

                // Clear resolved branch bit from all live queues & pipelines
                if (br_resolve_ok) begin
                    for (int i = 0; i < ROB_N; i++)    rob_br_mask[i]   <= rob_br_mask[i]   & ~br_clear_mask;
                    for (int i = 0; i < INT_IQ_N; i++) int_iq_brmask[i] <= int_iq_brmask[i] & ~br_clear_mask;
                    for (int i = 0; i < FP_IQ_N; i++)  fp_iq_brmask[i]  <= fp_iq_brmask[i]  & ~br_clear_mask;
                    for (int i = 0; i < LDQ_N; i++)    ldq_brmask[i]    <= ldq_brmask[i]    & ~br_clear_mask;
                    for (int i = 0; i < STQ_N; i++)    stq_brmask[i]    <= stq_brmask[i]    & ~br_clear_mask;
                end

                // 5b. EX -> WB Completions (Non-squashed instructions write PRF & ROB done!)
                // Pipe 0 (ALU0 / Branch)
                if (ex_a0_v && !((ex_a0_brmask & br_squash_mask) != 4'b0)) begin
                    if (ex_a0_rd_we && (ex_a0_prd != 6'd0)) begin
                        wb_int_we[0]          <= 1'b1;
                        wb_int_prd[0]         <= ex_a0_prd;
                        wb_int_val[0]         <= a0_final_res;
                        int_prf_rdy[ex_a0_prd]<= 1'b1;
                    end
                    rob_done[ex_a0_rob] <= 1'b1;
                    if (ex_a0_fu == FU_BRANCH) begin
                        rob_br_taken[ex_a0_rob] <= a0_br_taken;
                        wb_br_valid             <= 1'b1;
                        wb_br_pc                <= ex_a0_pc;
                        wb_br_is_rvc            <= ex_a0_meta.is_rvc;
                        wb_br_is_cond           <= (ex_a0_btype == 2'b00);
                        wb_br_type              <= ex_a0_btype;
                        wb_br_taken             <= a0_br_taken;
                        wb_br_target            <= a0_actual_next_pc;
                        wb_br_mispred           <= a0_mispred;
                        wb_br_btb_hit           <= ex_a0_meta.btb_hit;
                        wb_br_btb_way           <= ex_a0_meta.btb_way;
                        wb_br_prov              <= ex_a0_meta.prov;
                        wb_br_t0_cnt            <= ex_a0_meta.t0_cnt;
                        wb_br_t1_cnt            <= ex_a0_meta.t1_cnt;
                        wb_br_t2_cnt            <= ex_a0_meta.t2_cnt;
                        wb_br_ghr               <= ex_a0_meta.ghr;
                        wb_br_ras_sp            <= ex_a0_meta.ras_sp;
                        wb_br_cid               <= ex_a0_cid;
                        wb_br_brmask            <= ex_a0_brmask & ~br_clear_mask;
                    end
                end

                // Pipe 1 (ALU1 / MUL / DIV -> Int Port 1)
                if (div_busy && div_out_valid && !((div_brm & br_squash_mask) != 4'b0)) begin
                    if (div_we && (div_prd != 6'd0)) begin
                        wb_int_we[1]          <= 1'b1;
                        wb_int_prd[1]         <= div_prd;
                        wb_int_val[1]         <= div_out_res;
                        int_prf_rdy[div_prd]  <= 1'b1;
                        int_early_rdy[div_prd]<= 1'b1;
                    end
                    rob_done[div_rob] <= 1'b1;
                end
                else if (mul_s2_v && mul_out_v && !((mul_s2_brm & br_squash_mask) != 4'b0)) begin
                    if (mul_s2_we && (mul_s2_prd != 6'd0)) begin
                        wb_int_we[1]          <= 1'b1;
                        wb_int_prd[1]         <= mul_s2_prd;
                        wb_int_val[1]         <= mul_out_res;
                        int_prf_rdy[mul_s2_prd]<= 1'b1;
                    end
                    rob_done[mul_s2_rob] <= 1'b1;
                end
                else if (ex_a1_alive && (ex_a1_fu == FU_ALU)) begin
                    if (ex_a1_rd_we && (ex_a1_prd != 6'd0)) begin
                        wb_int_we[1]          <= 1'b1;
                        wb_int_prd[1]         <= ex_a1_prd;
                        wb_int_val[1]         <= a1_res;
                        int_prf_rdy[ex_a1_prd]<= 1'b1;
                    end
                    rob_done[ex_a1_rob] <= 1'b1;
                end

                // Pipe 2 (ALU2 / FP1->Int / 5-cyc CVT->Int -> Int Port 2)
                if (cvt_s5_v && cvt_out_v && !cvt_s5_rfp && !((cvt_s5_brm & br_squash_mask) != 4'b0)) begin
                    if (cvt_s5_we && (cvt_s5_prd != 6'd0)) begin
                        wb_int_we[2]          <= 1'b1;
                        wb_int_prd[2]         <= cvt_s5_prd;
                        wb_int_val[2]         <= cvt_out_int;
                        int_prf_rdy[cvt_s5_prd]<= 1'b1;
                    end
                    rob_done[cvt_s5_rob]      <= 1'b1;
                    rob_fflags_we[cvt_s5_rob] <= 1'b1;
                    rob_fflags[cvt_s5_rob]    <= cvt_out_fflags;
                end
                else if (ex_f1_v && !ex_f1_rd_fp && !((ex_f1_brmask & br_squash_mask) != 4'b0)) begin
                    if (ex_f1_rd_we && (ex_f1_prd != 6'd0)) begin
                        wb_int_we[2]          <= 1'b1;
                        wb_int_prd[2]         <= ex_f1_prd;
                        wb_int_val[2]         <= f1_int_res;
                        int_prf_rdy[ex_f1_prd]<= 1'b1;
                    end
                    rob_done[ex_f1_rob]      <= 1'b1;
                    rob_fflags_we[ex_f1_rob] <= 1'b1;
                    rob_fflags[ex_f1_rob]    <= f1_fflags;
                end
                else if (ex_a2_v && !((ex_a2_brmask & br_squash_mask) != 4'b0)) begin
                    if (ex_a2_rd_we && (ex_a2_prd != 6'd0)) begin
                        wb_int_we[2]          <= 1'b1;
                        wb_int_prd[2]         <= ex_a2_prd;
                        wb_int_val[2]         <= a2_res;
                        int_prf_rdy[ex_a2_prd]<= 1'b1;
                    end
                    rob_done[ex_a2_rob] <= 1'b1;
                end

                // Pipe 5 (FPU0: FDIV / 9-cyc FMA / 3-cyc CVT->FP -> FP Port 0)
                if (fdiv_busy && fdiv_out_valid && !((fdiv_brm & br_squash_mask) != 4'b0)) begin
                    wb_fp_we[0]             <= 1'b1;
                    wb_fp_prd[0]            <= fdiv_prd;
                    wb_fp_val[0]            <= fdiv_out_res;
                    fp_prf_rdy[fdiv_prd]    <= 1'b1;
                    fp_early_rdy[fdiv_prd]  <= 1'b1;
                    rob_done[fdiv_rob]      <= 1'b1;
                    rob_fflags_we[fdiv_rob] <= 1'b1;
                    rob_fflags[fdiv_rob]    <= fdiv_out_fflags;
                end
                else if (fma_s11_v && fma_out_v && !((fma_s11_brm & br_squash_mask) != 4'b0)) begin
                    wb_fp_we[0]                <= 1'b1;
                    wb_fp_prd[0]               <= fma_s11_prd;
                    wb_fp_val[0]               <= fma_out_res;
                    fp_prf_rdy[fma_s11_prd]    <= 1'b1;
                    rob_done[fma_s11_rob]      <= 1'b1;
                    rob_fflags_we[fma_s11_rob] <= 1'b1;
                    rob_fflags[fma_s11_rob]    <= fma_out_fflags;
                end
                else if (cvt_s5_v && cvt_out_v && cvt_s5_rfp && !((cvt_s5_brm & br_squash_mask) != 4'b0)) begin
                    wb_fp_we[0]               <= 1'b1;
                    wb_fp_prd[0]              <= cvt_s5_prd;
                    wb_fp_val[0]              <= cvt_out_fp;
                    fp_prf_rdy[cvt_s5_prd]    <= 1'b1;
                    rob_done[cvt_s5_rob]      <= 1'b1;
                    rob_fflags_we[cvt_s5_rob] <= 1'b1;
                    rob_fflags[cvt_s5_rob]    <= cvt_out_fflags;
                end

                // Pipe 6 (FPU1 -> FP Port 1)
                if (ex_f1_v && ex_f1_rd_fp && !((ex_f1_brmask & br_squash_mask) != 4'b0)) begin
                    if (ex_f1_rd_we) begin
                        wb_fp_we[1]            <= 1'b1;
                        wb_fp_prd[1]           <= ex_f1_prd;
                        wb_fp_val[1]           <= f1_fp_res;
                        fp_prf_rdy[ex_f1_prd]  <= 1'b1;
                    end
                    rob_done[ex_f1_rob]      <= 1'b1;
                    rob_fflags_we[ex_f1_rob] <= 1'b1;
                    rob_fflags[ex_f1_rob]    <= f1_fflags;
                end

                // Multi-cycle sideband shift registers (+ early-ready wakeup updates!)
                mul_s1_v   <= mul_in_v;
                mul_s1_brm <= ex_a1_brmask & ~br_clear_mask;
                mul_s1_prd <= ex_a1_prd;
                mul_s1_rob <= ex_a1_rob;
                mul_s1_we  <= ex_a1_rd_we;
                if (mul_in_v && ex_a1_rd_we && (ex_a1_prd != 6'd0)) begin
                    int_early_rdy[ex_a1_prd] <= 1'b1;
                end

                mul_s2_v   <= mul_s1_v && !((mul_s1_brm & br_squash_mask) != 4'b0);
                mul_s2_brm <= mul_s1_brm & ~br_clear_mask;
                mul_s2_prd <= mul_s1_prd;
                mul_s2_rob <= mul_s1_rob;
                mul_s2_we  <= mul_s1_we;

                if (div_flush_now || (div_busy && div_out_valid)) begin
                    div_busy <= 1'b0;
                end
                else if (div_in_v) begin
                    div_busy <= 1'b1;
                    div_brm  <= ex_a1_brmask & ~br_clear_mask;
                    div_prd  <= ex_a1_prd;
                    div_rob  <= ex_a1_rob;
                    div_we   <= ex_a1_rd_we;
                end
                else if (div_busy && br_resolve_ok) begin
                    div_brm <= div_brm & ~br_clear_mask;
                end

                cvt_s1_v   <= cvt_in_v;
                cvt_s1_brm <= ex_f0_brmask & ~br_clear_mask;
                cvt_s1_prd <= ex_f0_prd;
                cvt_s1_rob <= ex_f0_rob;
                cvt_s1_we  <= ex_f0_rd_we;
                cvt_s1_rfp <= ex_f0_rd_fp;

                cvt_s2_v   <= cvt_s1_v && !((cvt_s1_brm & br_squash_mask) != 4'b0);
                cvt_s2_brm <= cvt_s1_brm & ~br_clear_mask;
                cvt_s2_prd <= cvt_s1_prd;
                cvt_s2_rob <= cvt_s1_rob;
                cvt_s2_we  <= cvt_s1_we;
                cvt_s2_rfp <= cvt_s1_rfp;

                cvt_s3_v   <= cvt_s2_v && !((cvt_s2_brm & br_squash_mask) != 4'b0);
                cvt_s3_brm <= cvt_s2_brm & ~br_clear_mask;
                cvt_s3_prd <= cvt_s2_prd;
                cvt_s3_rob <= cvt_s2_rob;
                cvt_s3_we  <= cvt_s2_we;
                cvt_s3_rfp <= cvt_s2_rfp;

                cvt_s4_v   <= cvt_s3_v && !((cvt_s3_brm & br_squash_mask) != 4'b0);
                cvt_s4_brm <= cvt_s3_brm & ~br_clear_mask;
                cvt_s4_prd <= cvt_s3_prd;
                cvt_s4_rob <= cvt_s3_rob;
                cvt_s4_we  <= cvt_s3_we;
                cvt_s4_rfp <= cvt_s3_rfp;
                if (cvt_s3_v && !((cvt_s3_brm & br_squash_mask) != 4'b0) && cvt_s3_we) begin
                    if (cvt_s3_rfp)                   fp_early_rdy[cvt_s3_prd]  <= 1'b1;
                    else if (cvt_s3_prd != 6'd0)      int_early_rdy[cvt_s3_prd] <= 1'b1;
                end

                cvt_s5_v   <= cvt_s4_v && !((cvt_s4_brm & br_squash_mask) != 4'b0);
                cvt_s5_brm <= cvt_s4_brm & ~br_clear_mask;
                cvt_s5_prd <= cvt_s4_prd;
                cvt_s5_rob <= cvt_s4_rob;
                cvt_s5_we  <= cvt_s4_we;
                cvt_s5_rfp <= cvt_s4_rfp;

                fma_s1_v   <= fma_in_v;
                fma_s1_brm <= ex_f0_brmask & ~br_clear_mask;
                fma_s1_prd <= ex_f0_prd;
                fma_s1_rob <= ex_f0_rob;

                fma_s2_v   <= fma_s1_v && !((fma_s1_brm & br_squash_mask) != 4'b0);
                fma_s2_brm <= fma_s1_brm & ~br_clear_mask;
                fma_s2_prd <= fma_s1_prd;
                fma_s2_rob <= fma_s1_rob;

                fma_s3_v   <= fma_s2_v && !((fma_s2_brm & br_squash_mask) != 4'b0);
                fma_s3_brm <= fma_s2_brm & ~br_clear_mask;
                fma_s3_prd <= fma_s2_prd;
                fma_s3_rob <= fma_s2_rob;

                fma_s4_v   <= fma_s3_v && !((fma_s3_brm & br_squash_mask) != 4'b0);
                fma_s4_brm <= fma_s3_brm & ~br_clear_mask;
                fma_s4_prd <= fma_s3_prd;
                fma_s4_rob <= fma_s3_rob;

                fma_s5_v   <= fma_s4_v && !((fma_s4_brm & br_squash_mask) != 4'b0);
                fma_s5_brm <= fma_s4_brm & ~br_clear_mask;
                fma_s5_prd <= fma_s4_prd;
                fma_s5_rob <= fma_s4_rob;

                fma_s6_v   <= fma_s5_v && !((fma_s5_brm & br_squash_mask) != 4'b0);
                fma_s6_brm <= fma_s5_brm & ~br_clear_mask;
                fma_s6_prd <= fma_s5_prd;
                fma_s6_rob <= fma_s5_rob;

                fma_s7_v   <= fma_s6_v && !((fma_s6_brm & br_squash_mask) != 4'b0);
                fma_s7_brm <= fma_s6_brm & ~br_clear_mask;
                fma_s7_prd <= fma_s6_prd;
                fma_s7_rob <= fma_s6_rob;

                fma_s8_v   <= fma_s7_v && !((fma_s7_brm & br_squash_mask) != 4'b0);
                fma_s8_brm <= fma_s7_brm & ~br_clear_mask;
                fma_s8_prd <= fma_s7_prd;
                fma_s8_rob <= fma_s7_rob;

                fma_s9_v   <= fma_s8_v && !((fma_s8_brm & br_squash_mask) != 4'b0);
                fma_s9_brm <= fma_s8_brm & ~br_clear_mask;
                fma_s9_prd <= fma_s8_prd;
                fma_s9_rob <= fma_s8_rob;

                fma_s10_v   <= fma_s9_v && !((fma_s9_brm & br_squash_mask) != 4'b0);
                fma_s10_brm <= fma_s9_brm & ~br_clear_mask;
                fma_s10_prd <= fma_s9_prd;
                fma_s10_rob <= fma_s9_rob;
                if (fma_s9_v && !((fma_s9_brm & br_squash_mask) != 4'b0)) begin
                    fp_early_rdy[fma_s9_prd] <= 1'b1;
                end

                fma_s11_v   <= fma_s10_v && !((fma_s10_brm & br_squash_mask) != 4'b0);
                fma_s11_brm <= fma_s10_brm & ~br_clear_mask;
                fma_s11_prd <= fma_s10_prd;
                fma_s11_rob <= fma_s10_rob;

                if (fdiv_flush_now || (fdiv_busy && fdiv_out_valid)) begin
                    fdiv_busy <= 1'b0;
                end
                else if (fdiv_in_v) begin
                    fdiv_busy <= 1'b1;
                    fdiv_brm  <= ex_f0_brmask & ~br_clear_mask;
                    fdiv_prd  <= ex_f0_prd;
                    fdiv_rob  <= ex_f0_rob;
                end
                else if (fdiv_busy && br_resolve_ok) begin
                    fdiv_brm <= fdiv_brm & ~br_clear_mask;
                end

                // 5c. Store AGU & Store Data Completions
                if (ex_st_agu_alive) begin
                    stq_addr_v[ex_st_agu_idx]     <= 1'b1;
                    stq_addr[ex_st_agu_idx]       <= ex_st_agu_addr;
                    stq_misaligned[ex_st_agu_idx] <= ex_st_agu_misal;
                    if (ex_st_agu_misal) begin
                        rob_trap[ex_st_agu_rob]   <= 1'b1;
                        rob_tcause[ex_st_agu_rob] <= CAUSE_STORE_MISALIGNED[4:0];
                        rob_tval[ex_st_agu_rob]   <= ex_st_agu_addr;
                        rob_done[ex_st_agu_rob]   <= 1'b1;
                    end
                    else if (stq_data_v[ex_st_agu_idx] ||
                             (ex_st_dat_alive && (ex_st_dat_idx == ex_st_agu_idx))) begin
                        rob_done[ex_st_agu_rob] <= 1'b1;
                    end
                end
                if (ex_st_dat_alive) begin
                    stq_data_v[ex_st_dat_idx]   <= 1'b1;
                    stq_raw_data[ex_st_dat_idx] <= ex_st_dat_val;
                    if (stq_addr_v[ex_st_dat_idx] && !stq_misaligned[ex_st_dat_idx]) begin
                        rob_done[stq_rob[ex_st_dat_idx]] <= 1'b1;
                    end
                end

                // 5d. M1 Load 0 & Load 1 Completions + AGU -> M1 Advance
                // Handle M1_LD0 current resident
                if (m1_ld0_v) begin
                    if (m1_ld0_squashed) begin
                        if (!m1_ld0_dc_active || dcache.resp_valid) begin
                            m1_ld0_v         <= 1'b0;
                            m1_ld0_dc_active <= 1'b0;
                            m1_ld0_miss_wait <= 1'b0;
                            m1_ld0_squashed  <= 1'b0;
                        end
                    end
                    else if ((m1_ld0_brmask & br_squash_mask) != 4'b0) begin
                        // Squashed by branch mispredict!
                        if (m1_ld0_dc_active && !dcache.resp_valid) begin
                            m1_ld0_squashed  <= 1'b1;
                            m1_ld0_miss_wait <= 1'b1;
                        end
                        else begin
                            m1_ld0_v         <= 1'b0;
                            m1_ld0_dc_active <= 1'b0;
                            m1_ld0_miss_wait <= 1'b0;
                        end
                    end
                    else if (m1_ld0_replay) begin
                        ldq_issued[m1_ld0_idx] <= 1'b0;
                        if (m1_ld0_rd_we && !m1_ld0_rd_fp && (m1_ld0_prd != 6'd0)) int_early_rdy[m1_ld0_prd] <= 1'b0;
                        else if (m1_ld0_rd_we && m1_ld0_rd_fp)                      fp_early_rdy[m1_ld0_prd]  <= 1'b0;
                        m1_ld0_v               <= 1'b0;
                        m1_ld0_dc_active       <= 1'b0;
                        m1_ld0_miss_wait       <= 1'b0;
                    end
                    else if (m1_ld0_misaligned) begin
                        ldq_done[m1_ld0_idx]     <= 1'b1;
                        ldq_issued[m1_ld0_idx]   <= 1'b0;
                        if (m1_ld0_rd_we && !m1_ld0_rd_fp && (m1_ld0_prd != 6'd0)) int_early_rdy[m1_ld0_prd] <= 1'b0;
                        else if (m1_ld0_rd_we && m1_ld0_rd_fp)                      fp_early_rdy[m1_ld0_prd]  <= 1'b0;
                        rob_trap[m1_ld0_rob]     <= 1'b1;
                        rob_tcause[m1_ld0_rob]   <= CAUSE_LOAD_MISALIGNED[4:0];
                        rob_tval[m1_ld0_rob]     <= m1_ld0_addr;
                        rob_done[m1_ld0_rob]     <= 1'b1;
                        m1_ld0_v                 <= 1'b0;
                        m1_ld0_dc_active         <= 1'b0;
                        m1_ld0_miss_wait         <= 1'b0;
                    end
                    else if (m1_ld0_stq_haz) begin
                        ldq_issued[m1_ld0_idx]   <= 1'b0;
                        ldq_retry_p0[m1_ld0_idx] <= 1'b1;
                        if (m1_ld0_rd_we && !m1_ld0_rd_fp && (m1_ld0_prd != 6'd0)) int_early_rdy[m1_ld0_prd] <= 1'b0;
                        else if (m1_ld0_rd_we && m1_ld0_rd_fp)                      fp_early_rdy[m1_ld0_prd]  <= 1'b0;
                        if (m1_ld0_dc_active && !dcache.resp_valid) begin
                            m1_ld0_squashed  <= 1'b1;
                            m1_ld0_miss_wait <= 1'b1;
                        end
                        else begin
                            m1_ld0_v         <= 1'b0;
                            m1_ld0_dc_active <= 1'b0;
                            m1_ld0_miss_wait <= 1'b0;
                        end
                    end
                    else if (m1_ld0_fault) begin
                        ldq_done[m1_ld0_idx]     <= 1'b1;
                        ldq_issued[m1_ld0_idx]   <= 1'b0;
                        if (m1_ld0_rd_we && !m1_ld0_rd_fp && (m1_ld0_prd != 6'd0)) int_early_rdy[m1_ld0_prd] <= 1'b0;
                        else if (m1_ld0_rd_we && m1_ld0_rd_fp)                      fp_early_rdy[m1_ld0_prd]  <= 1'b0;
                        rob_trap[m1_ld0_rob]     <= 1'b1;
                        rob_tcause[m1_ld0_rob]   <= CAUSE_LOAD_ACCESS_FAULT[4:0];
                        rob_tval[m1_ld0_rob]     <= m1_ld0_addr;
                        rob_done[m1_ld0_rob]     <= 1'b1;
                        m1_ld0_v                 <= 1'b0;
                        m1_ld0_dc_active         <= 1'b0;
                        m1_ld0_miss_wait         <= 1'b0;
                    end
                    else if (m1_ld0_hit_now) begin
                        ldq_done[m1_ld0_idx]   <= 1'b1;
                        ldq_issued[m1_ld0_idx] <= 1'b0;
                        ldq_addr[m1_ld0_idx]   <= m1_ld0_addr;
                        ldq_in_ram[m1_ld0_idx] <= m1_ld0_in_ram;
                        rob_done[m1_ld0_rob]   <= 1'b1;
                        if (m1_ld0_rd_we && !m1_ld0_rd_fp && (m1_ld0_prd != 6'd0)) begin
                            wb_int_we[3]               <= 1'b1;
                            wb_int_prd[3]              <= m1_ld0_prd;
                            wb_int_val[3]              <= m1_ld0_result[31:0];
                            int_prf_rdy[m1_ld0_prd]    <= 1'b1;
                            int_early_rdy[m1_ld0_prd]  <= 1'b1;
                        end
                        else if (m1_ld0_rd_we && m1_ld0_rd_fp) begin
                            wb_fp_we[2]                <= 1'b1;
                            wb_fp_prd[2]               <= m1_ld0_prd;
                            wb_fp_val[2]               <= m1_ld0_result;
                            fp_prf_rdy[m1_ld0_prd]     <= 1'b1;
                            fp_early_rdy[m1_ld0_prd]   <= 1'b1;
                        end
                        if (m1_ld0_dc_active && !dcache.resp_valid) begin
                            // STQ forwarded while L1D missed -> complete load now and drain refill silently!
                            m1_ld0_squashed  <= 1'b1;
                            m1_ld0_miss_wait <= 1'b1;
                        end
                        else begin
                            m1_ld0_v         <= 1'b0;
                            m1_ld0_dc_active <= 1'b0;
                            m1_ld0_miss_wait <= 1'b0;
                        end
                    end
                    else if (m1_ld0_dc_active && !dcache.resp_valid) begin
                        // Cache miss in progress: hold m1_ld0 until refill finishes!
                        m1_ld0_miss_wait <= 1'b1;
                        m1_ld0_brmask    <= m1_ld0_brmask & ~br_clear_mask;
                        if (m1_ld0_rd_we && !m1_ld0_rd_fp && (m1_ld0_prd != 6'd0)) int_early_rdy[m1_ld0_prd] <= 1'b0;
                        else if (m1_ld0_rd_we && m1_ld0_rd_fp)                      fp_early_rdy[m1_ld0_prd]  <= 1'b0;
                    end
                end

                // Advance EX_LD0 -> M1_LD0 (ONLY if M1_LD0 is not holding a miss!)
                if (ex_ld0_alive) begin
                    logic m1_ld0_holding;
                    m1_ld0_holding = m1_ld0_v && m1_ld0_dc_active && !dcache.resp_valid;
                    if (ex_ld0_need_hd_now) begin
                        ldq_need_head[ex_ld0_idx] <= 1'b1;
                    end
                    if (m1_ld0_holding) begin
                        // M1_LD0 held a miss on this cycle -> immediately retry EX_LD0!
                        ldq_issued[ex_ld0_idx] <= 1'b0;
                    end
                    else begin
                        m1_ld0_v          <= 1'b1;
                        m1_ld0_dc_active  <= ex_ld0_dc_launch;
                        m1_ld0_replay     <= ex_ld0_do_replay;
                        m1_ld0_misaligned <= ex_ld0_misal;
                        m1_ld0_in_ram     <= ex_ld0_in_ram;
                        m1_ld0_squashed   <= 1'b0;
                        m1_ld0_miss_wait  <= 1'b0;
                        m1_ld0_idx        <= ex_ld0_idx;
                        m1_ld0_brmask     <= ex_ld0_brmask & ~br_clear_mask;
                        m1_ld0_op         <= ex_ld0_op;
                        m1_ld0_rd_we      <= ex_ld0_rd_we;
                        m1_ld0_rd_fp      <= ex_ld0_rd_fp;
                        m1_ld0_prd        <= ex_ld0_prd;
                        m1_ld0_rob        <= ex_ld0_rob;
                        m1_ld0_stq_col    <= ex_ld0_stq_col;
                        m1_ld0_addr       <= ex_ld0_addr;
                        if (ex_ld0_dc_launch) begin
                            if (ex_ld0_rd_we && !ex_ld0_rd_fp && (ex_ld0_prd != 6'd0)) int_early_rdy[ex_ld0_prd] <= 1'b1;
                            else if (ex_ld0_rd_we && ex_ld0_rd_fp)                      fp_early_rdy[ex_ld0_prd]  <= 1'b1;
                        end
                    end
                end

                // Handle M1_LD1 (Port 1 DUAL_READ) completion
                if (m1_ld1_alive) begin
                    if (m1_ld1_hit_now) begin
                        ldq_done[m1_ld1_idx]   <= 1'b1;
                        ldq_issued[m1_ld1_idx] <= 1'b0;
                        ldq_addr[m1_ld1_idx]   <= m1_ld1_addr;
                        ldq_in_ram[m1_ld1_idx] <= 1'b1;
                        rob_done[m1_ld1_rob]   <= 1'b1;
                        if (m1_ld1_rd_we && !m1_ld1_rd_fp && (m1_ld1_prd != 6'd0)) begin
                            wb_int_we[4]              <= 1'b1;
                            wb_int_prd[4]             <= m1_ld1_prd;
                            wb_int_val[4]             <= m1_ld1_result[31:0];
                            int_prf_rdy[m1_ld1_prd]   <= 1'b1;
                            int_early_rdy[m1_ld1_prd] <= 1'b1;
                        end
                        else if (m1_ld1_rd_we && m1_ld1_rd_fp) begin
                            wb_fp_we[3]               <= 1'b1;
                            wb_fp_prd[3]              <= m1_ld1_prd;
                            wb_fp_val[3]              <= m1_ld1_result;
                            fp_prf_rdy[m1_ld1_prd]    <= 1'b1;
                            fp_early_rdy[m1_ld1_prd]  <= 1'b1;
                        end
                    end
                    else begin
                        // Port 1 miss / STQ hazard / split -> retry cleanly on Port 0!
                        ldq_issued[m1_ld1_idx]   <= 1'b0;
                        ldq_retry_p0[m1_ld1_idx] <= 1'b1;
                        if (m1_ld1_rd_we && !m1_ld1_rd_fp && (m1_ld1_prd != 6'd0)) int_early_rdy[m1_ld1_prd] <= 1'b0;
                        else if (m1_ld1_rd_we && m1_ld1_rd_fp)                      fp_early_rdy[m1_ld1_prd]  <= 1'b0;
                    end
                end

                // Advance EX_LD1 -> M1_LD1
                if (ex_ld1_alive) begin
                    m1_ld1_v        <= 1'b1;
                    m1_ld1_replay   <= ex_ld1_do_replay;
                    m1_ld1_idx      <= ex_ld1_idx;
                    m1_ld1_brmask   <= ex_ld1_brmask & ~br_clear_mask;
                    m1_ld1_op       <= ex_ld1_op;
                    m1_ld1_rd_we    <= ex_ld1_rd_we;
                    m1_ld1_rd_fp    <= ex_ld1_rd_fp;
                    m1_ld1_prd      <= ex_ld1_prd;
                    m1_ld1_rob      <= ex_ld1_rob;
                    m1_ld1_stq_col  <= ex_ld1_stq_col;
                    m1_ld1_addr     <= ex_ld1_addr;
                    if (ex_ld1_dc_launch) begin
                        if (ex_ld1_rd_we && !ex_ld1_rd_fp && (ex_ld1_prd != 6'd0)) int_early_rdy[ex_ld1_prd] <= 1'b1;
                        else if (ex_ld1_rd_we && ex_ld1_rd_fp)                      fp_early_rdy[ex_ld1_prd]  <= 1'b1;
                    end
                end
                else begin
                    m1_ld1_v <= 1'b0;
                end

                // 5e. RVWMO CoRR Snoop Monitor (flag out-of-order completed load if invalidated while older load pending!)
                if (snoop_cmd == SNOOP_INVALIDATE) begin
                    logic seen_older_undone;
                    seen_older_undone = 1'b0;
                    for (int k = 0; k < LDQ_N; k++) begin
                        if ((LDQ_W+1)'(k) < ldq_count) begin
                            logic [LDQ_W-1:0] li;
                            li = ldq_head[LDQ_W-1:0] + LDQ_W'(k);
                            if (ldq_v[li]) begin
                                if (!ldq_done[li]) begin
                                    seen_older_undone = 1'b1;
                                end
                                else if (seen_older_undone && ldq_in_ram[li] &&
                                         (ldq_addr[li][31:5] == snoop_addr[31:5])) begin
                                    rob_replay[ldq_rob[li]] <= 1'b1;
                                end
                            end
                        end
                    end
                end

                // 5f. Stage RF -> Stage EX (squash any RF op dependent on a missing M1 load, else free IQ slot!)
                // Pipe 0 (ALU0)
                if (rf_a0_v && !((rf_a0_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_a0_spec_ld0 && m1_ld0_miss) || (rf_a0_spec_ld1 && m1_ld1_miss)) begin
                        ex_a0_v               <= 1'b0;
                        int_iq_issued[rf_a0_iq]<= 1'b0;
                    end
                    else begin
                        ex_a0_v               <= 1'b1;
                        ex_a0_brmask          <= rf_a0_brmask & ~br_clear_mask;
                        ex_a0_fu              <= rf_a0_fu;
                        ex_a0_alu_op          <= rf_a0_alu_op;
                        ex_a0_br_op           <= rf_a0_br_op;
                        ex_a0_use_pc          <= rf_a0_use_pc;
                        ex_a0_use_imm         <= rf_a0_use_imm;
                        ex_a0_rd_we           <= rf_a0_rd_we;
                        ex_a0_prs1            <= rf_a0_prs1;
                        ex_a0_prs2            <= rf_a0_prs2;
                        ex_a0_prd             <= rf_a0_prd;
                        ex_a0_rob             <= rf_a0_rob;
                        ex_a0_cid             <= rf_a0_cid;
                        ex_a0_btype           <= rf_a0_btype;
                        ex_a0_imm             <= rf_a0_imm;
                        ex_a0_pc              <= rf_a0_pc;
                        ex_a0_ptgt            <= rf_a0_ptgt;
                        ex_a0_meta            <= rf_a0_meta;
                        ex_a0_v1              <= prf_int_rd[0];
                        ex_a0_v2              <= prf_int_rd[1];
                        int_iq_v[rf_a0_iq]    <= 1'b0;
                        int_iq_issued[rf_a0_iq]<= 1'b0;
                        if (rf_a0_rd_we && (rf_a0_prd != 6'd0)) begin
                            int_early_rdy[rf_a0_prd] <= 1'b1;
                        end
                    end
                end
                else begin
                    ex_a0_v <= 1'b0;
                end

                // Pipe 1 (ALU1/MUL/DIV)
                if (rf_a1_v && !((rf_a1_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_a1_spec_ld0 && m1_ld0_miss) || (rf_a1_spec_ld1 && m1_ld1_miss)) begin
                        ex_a1_v               <= 1'b0;
                        int_iq_issued[rf_a1_iq]<= 1'b0;
                    end
                    else begin
                        ex_a1_v               <= 1'b1;
                        ex_a1_brmask          <= rf_a1_brmask & ~br_clear_mask;
                        ex_a1_fu              <= rf_a1_fu;
                        ex_a1_alu_op          <= rf_a1_alu_op;
                        ex_a1_md_op           <= rf_a1_md_op;
                        ex_a1_use_pc          <= rf_a1_use_pc;
                        ex_a1_use_imm         <= rf_a1_use_imm;
                        ex_a1_rd_we           <= rf_a1_rd_we;
                        ex_a1_prs1            <= rf_a1_prs1;
                        ex_a1_prs2            <= rf_a1_prs2;
                        ex_a1_prd             <= rf_a1_prd;
                        ex_a1_rob             <= rf_a1_rob;
                        ex_a1_imm             <= rf_a1_imm;
                        ex_a1_pc              <= rf_a1_pc;
                        ex_a1_v1              <= prf_int_rd[2];
                        ex_a1_v2              <= prf_int_rd[3];
                        int_iq_v[rf_a1_iq]    <= 1'b0;
                        int_iq_issued[rf_a1_iq]<= 1'b0;
                        if ((rf_a1_fu == FU_ALU) && rf_a1_rd_we && (rf_a1_prd != 6'd0)) begin
                            int_early_rdy[rf_a1_prd] <= 1'b1;
                        end
                    end
                end
                else begin
                    ex_a1_v <= 1'b0;
                end

                // Pipe 2 (ALU2)
                if (rf_a2_v && !((rf_a2_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_a2_spec_ld0 && m1_ld0_miss) || (rf_a2_spec_ld1 && m1_ld1_miss)) begin
                        ex_a2_v               <= 1'b0;
                        int_iq_issued[rf_a2_iq]<= 1'b0;
                    end
                    else begin
                        ex_a2_v               <= 1'b1;
                        ex_a2_brmask          <= rf_a2_brmask & ~br_clear_mask;
                        ex_a2_alu_op          <= rf_a2_alu_op;
                        ex_a2_use_pc          <= rf_a2_use_pc;
                        ex_a2_use_imm         <= rf_a2_use_imm;
                        ex_a2_rd_we           <= rf_a2_rd_we;
                        ex_a2_prs1            <= rf_a2_prs1;
                        ex_a2_prs2            <= rf_a2_prs2;
                        ex_a2_prd             <= rf_a2_prd;
                        ex_a2_rob             <= rf_a2_rob;
                        ex_a2_imm             <= rf_a2_imm;
                        ex_a2_pc              <= rf_a2_pc;
                        ex_a2_v1              <= prf_int_rd[4];
                        ex_a2_v2              <= prf_int_rd[5];
                        int_iq_v[rf_a2_iq]    <= 1'b0;
                        int_iq_issued[rf_a2_iq]<= 1'b0;
                        if (rf_a2_rd_we && (rf_a2_prd != 6'd0)) begin
                            int_early_rdy[rf_a2_prd] <= 1'b1;
                        end
                    end
                end
                else begin
                    ex_a2_v <= 1'b0;
                end

                // Pipe 5 (FPU0)
                if (rf_f0_v && !((rf_f0_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_f0_spec_ld0 && m1_ld0_miss) || (rf_f0_spec_ld1 && m1_ld1_miss)) begin
                        ex_f0_v              <= 1'b0;
                        fp_iq_issued[rf_f0_iq]<= 1'b0;
                    end
                    else begin
                        ex_f0_v              <= 1'b1;
                        ex_f0_brmask         <= rf_f0_brmask & ~br_clear_mask;
                        ex_f0_fu             <= rf_f0_fu;
                        ex_f0_op             <= rf_f0_op;
                        ex_f0_dbl            <= rf_f0_dbl;
                        ex_f0_rm             <= rf_f0_rm;
                        ex_f0_rs1_fp         <= rf_f0_rs1_fp;
                        ex_f0_rd_we          <= rf_f0_rd_we;
                        ex_f0_rd_fp          <= rf_f0_rd_fp;
                        ex_f0_prs1           <= rf_f0_prs1;
                        ex_f0_prs2           <= rf_f0_prs2;
                        ex_f0_prs3           <= rf_f0_prs3;
                        ex_f0_prd            <= rf_f0_prd;
                        ex_f0_rob            <= rf_f0_rob;
                        ex_f0_iv1            <= prf_int_rd[9];
                        ex_f0_fv1            <= prf_fp_rd[0];
                        ex_f0_fv2            <= prf_fp_rd[1];
                        ex_f0_fv3            <= prf_fp_rd[2];
                        fp_iq_v[rf_f0_iq]    <= 1'b0;
                        fp_iq_issued[rf_f0_iq]<= 1'b0;
                    end
                end
                else begin
                    ex_f0_v <= 1'b0;
                end

                // Pipe 6 (FPU1)
                if (rf_f1_v && !((rf_f1_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_f1_spec_ld0 && m1_ld0_miss) || (rf_f1_spec_ld1 && m1_ld1_miss)) begin
                        ex_f1_v              <= 1'b0;
                        fp_iq_issued[rf_f1_iq]<= 1'b0;
                    end
                    else begin
                        ex_f1_v              <= 1'b1;
                        ex_f1_brmask         <= rf_f1_brmask & ~br_clear_mask;
                        ex_f1_op             <= rf_f1_op;
                        ex_f1_dbl            <= rf_f1_dbl;
                        ex_f1_rs1_fp         <= rf_f1_rs1_fp;
                        ex_f1_rs2_fp         <= rf_f1_rs2_fp;
                        ex_f1_rd_we          <= rf_f1_rd_we;
                        ex_f1_rd_fp          <= rf_f1_rd_fp;
                        ex_f1_fli            <= rf_f1_fli;
                        ex_f1_prs1           <= rf_f1_prs1;
                        ex_f1_prs2           <= rf_f1_prs2;
                        ex_f1_prd            <= rf_f1_prd;
                        ex_f1_rob            <= rf_f1_rob;
                        ex_f1_iv1            <= prf_int_rd[4];
                        ex_f1_iv2            <= prf_int_rd[5];
                        ex_f1_fv1            <= prf_fp_rd[3];
                        ex_f1_fv2            <= prf_fp_rd[4];
                        fp_iq_v[rf_f1_iq]    <= 1'b0;
                        fp_iq_issued[rf_f1_iq]<= 1'b0;
                        if (rf_f1_rd_we) begin
                            if (rf_f1_rd_fp)                 fp_early_rdy[rf_f1_prd]  <= 1'b1;
                            else if (rf_f1_prd != 6'd0)      int_early_rdy[rf_f1_prd] <= 1'b1;
                        end
                    end
                end
                else begin
                    ex_f1_v <= 1'b0;
                end

                // LSU RF -> EX (Load 0, Load 1, Store AGU, Store Data)
                if (rf_ld0_v && !((rf_ld0_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_ld0_spec_ld0 && m1_ld0_miss) || (rf_ld0_spec_ld1 && m1_ld1_miss) ||
                        m1_ld0_miss || m1_ld0_miss_wait) begin
                        ex_ld0_v               <= 1'b0;
                        ldq_issued[rf_ld0_idx] <= 1'b0;
                    end
                    else begin
                        ex_ld0_v       <= 1'b1;
                        ex_ld0_idx     <= rf_ld0_idx;
                        ex_ld0_brmask  <= rf_ld0_brmask & ~br_clear_mask;
                        ex_ld0_op      <= rf_ld0_op;
                        ex_ld0_rd_we   <= rf_ld0_rd_we;
                        ex_ld0_rd_fp   <= rf_ld0_rd_fp;
                        ex_ld0_prs1    <= rf_ld0_prs1;
                        ex_ld0_prd     <= rf_ld0_prd;
                        ex_ld0_rob     <= rf_ld0_rob;
                        ex_ld0_stq_col <= rf_ld0_stq_col;
                        ex_ld0_imm     <= rf_ld0_imm;
                        ex_ld0_base    <= prf_int_rd[6];
                    end
                end
                else begin
                    ex_ld0_v <= 1'b0;
                end

                if (rf_ld1_v && !((rf_ld1_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_ld1_spec_ld0 && m1_ld0_miss) || (rf_ld1_spec_ld1 && m1_ld1_miss)) begin
                        ex_ld1_v               <= 1'b0;
                        ldq_issued[rf_ld1_idx] <= 1'b0;
                    end
                    else begin
                        ex_ld1_v       <= 1'b1;
                        ex_ld1_idx     <= rf_ld1_idx;
                        ex_ld1_brmask  <= rf_ld1_brmask & ~br_clear_mask;
                        ex_ld1_op      <= rf_ld1_op;
                        ex_ld1_rd_we   <= rf_ld1_rd_we;
                        ex_ld1_rd_fp   <= rf_ld1_rd_fp;
                        ex_ld1_prs1    <= rf_ld1_prs1;
                        ex_ld1_prd     <= rf_ld1_prd;
                        ex_ld1_rob     <= rf_ld1_rob;
                        ex_ld1_stq_col <= rf_ld1_stq_col;
                        ex_ld1_imm     <= rf_ld1_imm;
                        ex_ld1_base    <= prf_int_rd[8];
                    end
                end
                else begin
                    ex_ld1_v <= 1'b0;
                end

                if (rf_st_agu_v && !((rf_st_agu_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_st_agu_spec_ld0 && m1_ld0_miss) || (rf_st_agu_spec_ld1 && m1_ld1_miss)) begin
                        ex_st_agu_v                  <= 1'b0;
                        stq_agu_issued[rf_st_agu_idx]<= 1'b0;
                    end
                    else begin
                        ex_st_agu_v      <= 1'b1;
                        ex_st_agu_idx    <= rf_st_agu_idx;
                        ex_st_agu_brmask <= rf_st_agu_brmask & ~br_clear_mask;
                        ex_st_agu_op     <= rf_st_agu_op;
                        ex_st_agu_prs1   <= rf_st_agu_prs1;
                        ex_st_agu_rob    <= rf_st_agu_rob;
                        ex_st_agu_imm    <= rf_st_agu_imm;
                        ex_st_agu_base   <= prf_int_rd[6];
                    end
                end
                else begin
                    ex_st_agu_v <= 1'b0;
                end

                if (rf_st_dat_v && !((rf_st_dat_brmask & br_squash_mask) != 4'b0)) begin
                    if ((rf_st_dat_spec_ld0 && m1_ld0_miss) || (rf_st_dat_spec_ld1 && m1_ld1_miss)) begin
                        ex_st_dat_v                  <= 1'b0;
                        stq_dat_issued[rf_st_dat_idx]<= 1'b0;
                    end
                    else begin
                        ex_st_dat_v      <= 1'b1;
                        ex_st_dat_idx    <= rf_st_dat_idx;
                        ex_st_dat_brmask <= rf_st_dat_brmask & ~br_clear_mask;
                        ex_st_dat_fp     <= rf_st_dat_fp;
                        ex_st_dat_prs2   <= rf_st_dat_prs2;
                        ex_st_dat_iv     <= prf_int_rd[7];
                        ex_st_dat_fv     <= prf_fp_rd[5];
                    end
                end
                else begin
                    ex_st_dat_v <= 1'b0;
                end

                // 5g. Stage IQ -> Stage RF (inhibited on iq_global_hold = redirect / M1 load miss!)
                if (sel_a0_v) begin
                    logic [1:0] a0_loc;
                    logic [$clog2(CKPT_N)-1:0] a0_cid_idx;
                    a0_loc     = sel_a0_idx[1:0];
                    a0_cid_idx = int_iq_cid[a0_loc][$clog2(CKPT_N)-1:0];
                    rf_a0_v        <= 1'b1;
                    rf_a0_iq       <= sel_a0_idx;
                    rf_a0_spec_ld0 <= iiq_spec_ld0[sel_a0_idx];
                    rf_a0_spec_ld1 <= iiq_spec_ld1[sel_a0_idx];
                    rf_a0_brmask   <= int_iq_brmask[sel_a0_idx] & ~br_clear_mask;
                    rf_a0_fu       <= int_iq_fu[sel_a0_idx];
                    rf_a0_alu_op   <= int_iq_alu_op[sel_a0_idx];
                    rf_a0_br_op    <= int_iq_br_op[a0_loc];
                    rf_a0_use_pc   <= int_iq_use_pc[sel_a0_idx];
                    rf_a0_use_imm  <= int_iq_use_imm[sel_a0_idx];
                    rf_a0_rd_we    <= int_iq_rd_we[sel_a0_idx];
                    rf_a0_prs1     <= int_iq_prs1[sel_a0_idx];
                    rf_a0_prs2     <= int_iq_prs2[sel_a0_idx];
                    rf_a0_prd      <= int_iq_prd[sel_a0_idx];
                    rf_a0_rob      <= int_iq_rob[sel_a0_idx];
                    rf_a0_cid      <= int_iq_cid[a0_loc];
                    rf_a0_btype    <= int_iq_btype[a0_loc];
                    rf_a0_imm      <= int_iq_imm[sel_a0_idx];
                    rf_a0_pc       <= int_iq_pc[sel_a0_idx];
                    rf_a0_ptgt     <= ckpt_ptgt[a0_cid_idx];
                    rf_a0_meta     <= ckpt_meta[a0_cid_idx];
                    int_iq_issued[sel_a0_idx] <= 1'b1;
                end
                else begin
                    rf_a0_v <= 1'b0;
                end

                if (sel_a1_v) begin
                    rf_a1_v        <= 1'b1;
                    rf_a1_iq       <= sel_a1_idx;
                    rf_a1_spec_ld0 <= iiq_spec_ld0[sel_a1_idx];
                    rf_a1_spec_ld1 <= iiq_spec_ld1[sel_a1_idx];
                    rf_a1_brmask   <= int_iq_brmask[sel_a1_idx] & ~br_clear_mask;
                    rf_a1_fu       <= int_iq_fu[sel_a1_idx];
                    rf_a1_alu_op   <= int_iq_alu_op[sel_a1_idx];
                    rf_a1_md_op    <= int_iq_md_op[sel_a1_idx - 4'd3];
                    rf_a1_use_pc   <= int_iq_use_pc[sel_a1_idx];
                    rf_a1_use_imm  <= int_iq_use_imm[sel_a1_idx];
                    rf_a1_rd_we    <= int_iq_rd_we[sel_a1_idx];
                    rf_a1_prs1     <= int_iq_prs1[sel_a1_idx];
                    rf_a1_prs2     <= int_iq_prs2[sel_a1_idx];
                    rf_a1_prd      <= int_iq_prd[sel_a1_idx];
                    rf_a1_rob      <= int_iq_rob[sel_a1_idx];
                    rf_a1_imm      <= int_iq_imm[sel_a1_idx];
                    rf_a1_pc       <= int_iq_pc[sel_a1_idx];
                    int_iq_issued[sel_a1_idx] <= 1'b1;
                end
                else begin
                    rf_a1_v <= 1'b0;
                end

                if (sel_a2_v) begin
                    rf_a2_v        <= 1'b1;
                    rf_a2_iq       <= sel_a2_idx;
                    rf_a2_spec_ld0 <= iiq_spec_ld0[sel_a2_idx];
                    rf_a2_spec_ld1 <= iiq_spec_ld1[sel_a2_idx];
                    rf_a2_brmask   <= int_iq_brmask[sel_a2_idx] & ~br_clear_mask;
                    rf_a2_alu_op   <= int_iq_alu_op[sel_a2_idx];
                    rf_a2_use_pc   <= int_iq_use_pc[sel_a2_idx];
                    rf_a2_use_imm  <= int_iq_use_imm[sel_a2_idx];
                    rf_a2_rd_we    <= int_iq_rd_we[sel_a2_idx];
                    rf_a2_prs1     <= int_iq_prs1[sel_a2_idx];
                    rf_a2_prs2     <= int_iq_prs2[sel_a2_idx];
                    rf_a2_prd      <= int_iq_prd[sel_a2_idx];
                    rf_a2_rob      <= int_iq_rob[sel_a2_idx];
                    rf_a2_imm      <= int_iq_imm[sel_a2_idx];
                    rf_a2_pc       <= int_iq_pc[sel_a2_idx];
                    int_iq_issued[sel_a2_idx] <= 1'b1;
                end
                else begin
                    rf_a2_v <= 1'b0;
                end

                if (sel_f0_v) begin
                    rf_f0_v        <= 1'b1;
                    rf_f0_iq       <= sel_f0_idx;
                    rf_f0_spec_ld0 <= fiq_spec_ld0[sel_f0_idx];
                    rf_f0_spec_ld1 <= fiq_spec_ld1[sel_f0_idx];
                    rf_f0_brmask   <= fp_iq_brmask[sel_f0_idx] & ~br_clear_mask;
                    rf_f0_fu       <= fp_iq_fu[sel_f0_idx];
                    rf_f0_op       <= fp_iq_fpu_op[sel_f0_idx];
                    rf_f0_dbl      <= fp_iq_dbl[sel_f0_idx];
                    rf_f0_rm       <= fp_iq_rm[sel_f0_idx];
                    rf_f0_rs1_fp   <= fp_iq_rs1_fp[sel_f0_idx];
                    rf_f0_rd_we    <= fp_iq_rd_we[sel_f0_idx];
                    rf_f0_rd_fp    <= fp_iq_rd_fp[sel_f0_idx];
                    rf_f0_prs1     <= fp_iq_prs1[sel_f0_idx];
                    rf_f0_prs2     <= fp_iq_prs2[sel_f0_idx];
                    rf_f0_prs3     <= fp_iq_prs3[sel_f0_idx];
                    rf_f0_prd      <= fp_iq_prd[sel_f0_idx];
                    rf_f0_rob      <= fp_iq_rob[sel_f0_idx];
                    fp_iq_issued[sel_f0_idx] <= 1'b1;
                end
                else begin
                    rf_f0_v <= 1'b0;
                end

                if (sel_f1_v) begin
                    rf_f1_v        <= 1'b1;
                    rf_f1_iq       <= sel_f1_idx;
                    rf_f1_uses_int <= sel_f1_uses_int;
                    rf_f1_spec_ld0 <= fiq_spec_ld0[sel_f1_idx];
                    rf_f1_spec_ld1 <= fiq_spec_ld1[sel_f1_idx];
                    rf_f1_brmask   <= fp_iq_brmask[sel_f1_idx] & ~br_clear_mask;
                    rf_f1_op       <= fp_iq_fpu_op[sel_f1_idx];
                    rf_f1_dbl      <= fp_iq_dbl[sel_f1_idx];
                    rf_f1_rs1_fp   <= fp_iq_rs1_fp[sel_f1_idx];
                    rf_f1_rs2_fp   <= fp_iq_rs2_fp[sel_f1_idx];
                    rf_f1_rd_we    <= fp_iq_rd_we[sel_f1_idx];
                    rf_f1_rd_fp    <= fp_iq_rd_fp[sel_f1_idx];
                    rf_f1_fli      <= fp_iq_fli[sel_f1_idx];
                    rf_f1_prs1     <= fp_iq_prs1[sel_f1_idx];
                    rf_f1_prs2     <= fp_iq_prs2[sel_f1_idx];
                    rf_f1_prd      <= fp_iq_prd[sel_f1_idx];
                    rf_f1_rob      <= fp_iq_rob[sel_f1_idx];
                    fp_iq_issued[sel_f1_idx] <= 1'b1;
                end
                else begin
                    rf_f1_v <= 1'b0;
                end

                if (sel_ld0_v) begin
                    rf_ld0_v        <= 1'b1;
                    rf_ld0_idx      <= sel_ld0_idx;
                    rf_ld0_spec_ld0 <= ldq_spec_ld0_c[sel_ld0_idx];
                    rf_ld0_spec_ld1 <= ldq_spec_ld1_c[sel_ld0_idx];
                    rf_ld0_brmask   <= ldq_brmask[sel_ld0_idx] & ~br_clear_mask;
                    rf_ld0_op       <= ldq_op[sel_ld0_idx];
                    rf_ld0_rd_we    <= ldq_rd_we[sel_ld0_idx];
                    rf_ld0_rd_fp    <= ldq_rd_fp[sel_ld0_idx];
                    rf_ld0_prs1     <= ldq_prs1[sel_ld0_idx];
                    rf_ld0_prd      <= ldq_prd[sel_ld0_idx];
                    rf_ld0_rob      <= ldq_rob[sel_ld0_idx];
                    rf_ld0_stq_col  <= ldq_stq_color[sel_ld0_idx];
                    rf_ld0_imm      <= ldq_imm[sel_ld0_idx];
                    ldq_issued[sel_ld0_idx] <= 1'b1;
                end
                else begin
                    rf_ld0_v <= 1'b0;
                end

                if (sel_ld1_v) begin
                    rf_ld1_v        <= 1'b1;
                    rf_ld1_idx      <= sel_ld1_idx;
                    rf_ld1_spec_ld0 <= ldq_spec_ld0_c[sel_ld1_idx];
                    rf_ld1_spec_ld1 <= ldq_spec_ld1_c[sel_ld1_idx];
                    rf_ld1_brmask   <= ldq_brmask[sel_ld1_idx] & ~br_clear_mask;
                    rf_ld1_op       <= ldq_op[sel_ld1_idx];
                    rf_ld1_rd_we    <= ldq_rd_we[sel_ld1_idx];
                    rf_ld1_rd_fp    <= ldq_rd_fp[sel_ld1_idx];
                    rf_ld1_prs1     <= ldq_prs1[sel_ld1_idx];
                    rf_ld1_prd      <= ldq_prd[sel_ld1_idx];
                    rf_ld1_rob      <= ldq_rob[sel_ld1_idx];
                    rf_ld1_stq_col  <= ldq_stq_color[sel_ld1_idx];
                    rf_ld1_imm      <= ldq_imm[sel_ld1_idx];
                    ldq_issued[sel_ld1_idx] <= 1'b1;
                end
                else begin
                    rf_ld1_v <= 1'b0;
                end

                if (sel_st_agu_v) begin
                    rf_st_agu_v        <= 1'b1;
                    rf_st_agu_idx      <= sel_st_agu_idx;
                    rf_st_agu_spec_ld0 <= stq_agu_spec_ld0_c[sel_st_agu_idx];
                    rf_st_agu_spec_ld1 <= stq_agu_spec_ld1_c[sel_st_agu_idx];
                    rf_st_agu_brmask   <= stq_brmask[sel_st_agu_idx] & ~br_clear_mask;
                    rf_st_agu_op       <= stq_op[sel_st_agu_idx];
                    rf_st_agu_prs1     <= stq_prs1[sel_st_agu_idx];
                    rf_st_agu_rob      <= stq_rob[sel_st_agu_idx];
                    rf_st_agu_imm      <= stq_imm[sel_st_agu_idx];
                    stq_agu_issued[sel_st_agu_idx] <= 1'b1;
                end
                else begin
                    rf_st_agu_v <= 1'b0;
                end

                if (sel_st_dat_v) begin
                    rf_st_dat_v        <= 1'b1;
                    rf_st_dat_idx      <= sel_st_dat_idx;
                    rf_st_dat_spec_ld0 <= stq_dat_spec_ld0_c[sel_st_dat_idx];
                    rf_st_dat_spec_ld1 <= stq_dat_spec_ld1_c[sel_st_dat_idx];
                    rf_st_dat_brmask   <= stq_brmask[sel_st_dat_idx] & ~br_clear_mask;
                    rf_st_dat_fp       <= stq_rs2_fp[sel_st_dat_idx];
                    rf_st_dat_prs2     <= stq_prs2[sel_st_dat_idx];
                    stq_dat_issued[sel_st_dat_idx] <= 1'b1;
                end
                else begin
                    rf_st_dat_v <= 1'b0;
                end

                // 5h. Branch Mispredict 1-Cycle Recovery vs Normal 3-Wide Rename Dispatch!
                if (br_mispred_fire) begin
                    logic [$clog2(CKPT_N)-1:0] mcid;
                    mcid = br_mispred_cid[$clog2(CKPT_N)-1:0];
                    // Restore RAT, free-list FIFO heads, queue tails & active branch mask from Checkpoint!
                    for (int r = 0; r < 32; r++) begin
                        irat[r] <= ckpt_irat[mcid][r];
                        frat[r] <= ckpt_frat[mcid][r];
                    end
                    int_fl_head        <= ckpt_int_fl_head[mcid];
                    fp_fl_head         <= ckpt_fp_fl_head[mcid];
                    rob_tail           <= ckpt_rob_tail[mcid];
                    stq_tail           <= ckpt_stq_tail[mcid];
                    ldq_tail           <= ckpt_ldq_tail[mcid];
                    begin
                        logic [ROB_W:0] rh_nxt;
                        logic [LDQ_W:0] lh_nxt;
                        logic [STQ_W:0] sh_nxt;
                        rh_nxt     = rob_head + (ROB_W+1)'(cm_pop_cnt);
                        lh_nxt     = ldq_head + (LDQ_W+1)'(cm_pop_loads);
                        sh_nxt     = stq_head + (STQ_W+1)'((st_drain_active && dcache.resp_valid) ||
                                                           ((cm_pop_cnt != 2'd0) && cm_pop_store && cm_pop_mmio_store));
                        rob_free_r <= (ROB_W+1)'(ROB_N) - (ckpt_rob_tail[mcid] - rh_nxt);
                        ldq_free_r <= (LDQ_W+1)'(LDQ_N) - (ckpt_ldq_tail[mcid] - lh_nxt);
                        stq_free_r <= (STQ_W+1)'(STQ_N) - (ckpt_stq_tail[mcid] - sh_nxt);
                    end
                    active_br_mask     <= ckpt_br_mask[mcid] & ~(CKPT_N'(1) << mcid);
                    rn_serial_inflight <= 1'b0;

                    // Squash all younger entries across ROB, Int IQ, FP IQ, LDQ, STQ!
                    for (int i = 0; i < ROB_N; i++) begin
                        if ((rob_br_mask[i] & br_squash_mask) != 4'b0) begin
                            rob_valid[i] <= 1'b0;
                        end
                    end
                    for (int i = 0; i < INT_IQ_N; i++) begin
                        if ((int_iq_brmask[i] & br_squash_mask) != 4'b0) begin
                            int_iq_v[i]      <= 1'b0;
                            int_iq_issued[i] <= 1'b0;
                        end
                    end
                    for (int i = 0; i < FP_IQ_N; i++) begin
                        if ((fp_iq_brmask[i] & br_squash_mask) != 4'b0) begin
                            fp_iq_v[i]      <= 1'b0;
                            fp_iq_issued[i] <= 1'b0;
                        end
                    end
                    for (int i = 0; i < LDQ_N; i++) begin
                        if ((ldq_brmask[i] & br_squash_mask) != 4'b0) begin
                            ldq_v[i]      <= 1'b0;
                            ldq_issued[i] <= 1'b0;
                            ldq_done[i]   <= 1'b0;
                        end
                    end
                    for (int i = 0; i < STQ_N; i++) begin
                        if (!stq_committed[i] && ((stq_brmask[i] & br_squash_mask) != 4'b0)) begin
                            stq_v[i]          <= 1'b0;
                            stq_addr_v[i]     <= 1'b0;
                            stq_data_v[i]     <= 1'b0;
                            stq_agu_issued[i] <= 1'b0;
                            stq_dat_issued[i] <= 1'b0;
                        end
                    end
                end
                else begin
                    // Normal Rename / Dispatch & Active Branch Mask update
                    logic [3:0] disp_brmask;
                    disp_brmask = {{(4-CKPT_N){1'b0}}, active_br_mask} & ~br_clear_mask;

                    int_fl_head <= int_fl_head + {4'd0, rn_int_alloc_cnt};
                    fp_fl_head  <= fp_fl_head  + {4'd0, rn_fp_alloc_cnt};

                    begin
                        logic [ROB_W:0] rh_nxt, rt_nxt;
                        logic [LDQ_W:0] lh_nxt, lt_nxt;
                        logic [STQ_W:0] sh_nxt, st_nxt;
                        rh_nxt     = rob_head + (ROB_W+1)'(cm_pop_cnt);
                        rt_nxt     = rob_tail + (ROB_W+1)'(rn_disp_cnt);
                        lh_nxt     = ldq_head + (LDQ_W+1)'(cm_pop_loads);
                        lt_nxt     = ldq_tail + (LDQ_W+1)'(rn_ld_alloc_cnt);
                        sh_nxt     = stq_head + (STQ_W+1)'((st_drain_active && dcache.resp_valid) ||
                                                           ((cm_pop_cnt != 2'd0) && cm_pop_store && cm_pop_mmio_store));
                        st_nxt     = stq_tail + (STQ_W+1)'(rn_st_alloc_cnt);
                        rob_free_r <= (ROB_W+1)'(ROB_N) - (rt_nxt - rh_nxt);
                        ldq_free_r <= (LDQ_W+1)'(LDQ_N) - (lt_nxt - lh_nxt);
                        stq_free_r <= (STQ_W+1)'(STQ_N) - (st_nxt - sh_nxt);
                    end

                    if (disp_v[0]) begin
                        if (!rn_disp_serial) begin
                            alu_bank_rr <= (alu_bank_rr == 2'd2) ? 2'd0 : (alu_bank_rr + 2'd1);
                        end
                        for (int r = 0; r < 32; r++) begin
                            irat[r] <= rn_next_irat[r];
                            frat[r] <= rn_next_frat[r];
                        end
                        // Clear PRF & early ready bits for newly allocated physical destination registers!
                        for (int s = 0; s < 3; s++) begin
                            if (disp_v[s]) begin
                                if (rn_fl[s].need_ip) begin
                                    int_prf_rdy[rn_prd[s]]   <= 1'b0;
                                    int_early_rdy[rn_prd[s]] <= 1'b0;
                                end
                                if (rn_fl[s].need_fp) begin
                                    fp_prf_rdy[rn_prd[s]]    <= 1'b0;
                                    fp_early_rdy[rn_prd[s]]  <= 1'b0;
                                end
                            end
                        end

                        // Allocate ROB entries
                        for (int s = 0; s < 3; s++) begin
                            if (disp_v[s]) begin
                                logic [ROB_W-1:0] ri;
                                ri = rn_rob_idx[s];
                                rob_valid[ri]      <= 1'b1;
                                rob_done[ri]       <= 1'b0;
                                rob_trap[ri]       <= 1'b0;
                                rob_replay[ri]     <= 1'b0;
                                rob_is_serial[ri]  <= rn_disp_serial && (s == 0);
                                rob_is_store[ri]   <= rn_fl[s].is_st;
                                rob_is_load[ri]    <= rn_fl[s].is_ld;
                                rob_is_branch[ri]  <= rn_fl[s].is_br;
                                rob_br_is_cond[ri] <= (rn_fl[s].br_type == 2'b00);
                                rob_br_taken[ri]   <= 1'b0;
                                rob_br_type[ri]    <= rn_fl[s].br_type;
                                rob_br_mask[ri]    <= disp_brmask;
                                rob_rd_we[ri]      <= rn_fl[s].need_ip || rn_fl[s].need_fp;
                                rob_rd_is_fp[ri]   <= rn_fl[s].need_fp;
                                rob_rd[ri]         <= rn_uop[s].rd;
                                rob_prd[ri]        <= rn_prd[s];
                                rob_old_prd[ri]    <= rn_old_prd[s];
                                rob_fp_dirty[ri]   <= rn_fl[s].need_fp;
                                rob_fflags_we[ri]  <= 1'b0;
                                rob_fflags[ri]     <= 5'd0;
                                rob_tcause[ri]     <= 5'd0;
                                rob_pc[ri]         <= rn_pc[s];
                                rob_tval[ri]       <= 32'd0;
                                rob_is_rvc[ri]     <= rn_meta[s].is_rvc;
                            end
                        end
                        rob_tail <= rob_tail + (ROB_W+1)'(rn_disp_cnt);

                        if (rn_disp_serial) begin
                            rn_serial_inflight <= 1'b1;
                            ser_rob_idx        <= rn_rob_idx[0];
                            ser_uop            <= rn_uop[0];
                            ser_pc             <= rn_pc[0];
                            ser_raw            <= rn_raw[0];
                            ser_prs1           <= rn_prs1[0];
                            ser_prs2           <= rn_prs2[0];
                            ser_prd            <= rn_prd[0];
                            ser_fault          <= rn_meta[0].fault;
                            ser_fault_hi       <= rn_meta[0].fault_hi;
                            ser_is_rvc         <= rn_meta[0].is_rvc;
                            active_br_mask     <= disp_brmask[CKPT_N-1:0];
                        end
                        else begin
                            // Allocate Int IQ, FP IQ, LDQ, STQ entries
                            for (int s = 0; s < 3; s++) begin
                                if (disp_v[s]) begin
                                    if (rn_fl[s].is_iiq) begin
                                        logic [3:0] ii;
                                        ii = rn_iiq_slot[s];
                                        int_iq_v[ii]       <= 1'b1;
                                        int_iq_issued[ii]  <= 1'b0;
                                        int_iq_brmask[ii]  <= disp_brmask;
                                        int_iq_fu[ii]      <= rn_uop[s].fu;
                                        int_iq_alu_op[ii]  <= rn_uop[s].alu_op;
                                        int_iq_use_pc[ii]  <= rn_uop[s].use_pc;
                                        int_iq_use_imm[ii] <= rn_uop[s].use_imm;
                                        int_iq_rs1_u[ii]   <= rn_uop[s].rs1_used;
                                        int_iq_rs2_u[ii]   <= rn_uop[s].rs2_used;
                                        int_iq_prs1[ii]    <= rn_prs1[s];
                                        int_iq_prs2[ii]    <= rn_prs2[s];
                                        int_iq_rd_we[ii]   <= rn_fl[s].need_ip;
                                        int_iq_prd[ii]     <= rn_prd[s];
                                        int_iq_rob[ii]     <= rn_rob_idx[s];
                                        int_iq_imm[ii]     <= rn_uop[s].imm;
                                        int_iq_pc[ii]      <= rn_pc[s];
                                        if (ii < 4'd3) begin
                                            int_iq_br_op[ii[1:0]] <= rn_uop[s].br_op;
                                            int_iq_cid[ii[1:0]]   <= rn_ckpt_free_id;
                                            int_iq_btype[ii[1:0]] <= rn_fl[s].br_type;
                                        end
                                        else if (ii < 4'd6) begin
                                            int_iq_md_op[ii - 4'd3] <= rn_uop[s].md_op;
                                        end
                                    end
                                    else if (rn_fl[s].is_fiq) begin
                                        logic [3:0] fi;
                                        fi = rn_fiq_slot[s];
                                        fp_iq_v[fi]       <= 1'b1;
                                        fp_iq_issued[fi]  <= 1'b0;
                                        fp_iq_brmask[fi]  <= disp_brmask;
                                        fp_iq_fu[fi]      <= rn_uop[s].fu;
                                        fp_iq_fpu_op[fi]  <= rn_uop[s].fpu_op;
                                        fp_iq_dbl[fi]     <= rn_uop[s].fp_double;
                                        fp_iq_rm[fi]      <= rn_uop[s].fp_rm;
                                        fp_iq_fli[fi]     <= rn_uop[s].rs1;
                                        fp_iq_rs1_u[fi]   <= rn_uop[s].rs1_used;
                                        fp_iq_rs1_fp[fi]  <= rn_uop[s].rs1_is_fp;
                                        fp_iq_rs2_u[fi]   <= rn_uop[s].rs2_used;
                                        fp_iq_rs2_fp[fi]  <= rn_uop[s].rs2_is_fp;
                                        fp_iq_rs3_u[fi]   <= rn_uop[s].rs3_used;
                                        fp_iq_prs1[fi]    <= rn_prs1[s];
                                        fp_iq_prs2[fi]    <= rn_prs2[s];
                                        fp_iq_prs3[fi]    <= rn_prs3[s];
                                        fp_iq_rd_we[fi]   <= rn_fl[s].need_ip || rn_fl[s].need_fp;
                                        fp_iq_rd_fp[fi]   <= rn_fl[s].need_fp;
                                        fp_iq_prd[fi]     <= rn_prd[s];
                                        fp_iq_rob[fi]     <= rn_rob_idx[s];
                                    end
                                    else if (rn_fl[s].is_ld) begin
                                        logic [LDQ_W-1:0] li;
                                        li = rn_ldq_idx[s];
                                        ldq_v[li]         <= 1'b1;
                                        ldq_issued[li]    <= 1'b0;
                                        ldq_done[li]      <= 1'b0;
                                        ldq_retry_p0[li]  <= 1'b0;
                                        ldq_need_head[li] <= 1'b0;
                                        ldq_in_ram[li]    <= 1'b0;
                                        ldq_brmask[li]    <= disp_brmask;
                                        ldq_op[li]        <= rn_uop[s].lsu_op;
                                        ldq_prs1[li]      <= rn_prs1[s];
                                        ldq_rd_we[li]     <= rn_fl[s].need_ip || rn_fl[s].need_fp;
                                        ldq_rd_fp[li]     <= rn_fl[s].need_fp;
                                        ldq_prd[li]       <= rn_prd[s];
                                        ldq_rob[li]       <= rn_rob_idx[s];
                                        ldq_stq_color[li] <= rn_stq_col[s];
                                        ldq_imm[li]       <= rn_uop[s].imm;
                                    end
                                    else if (rn_fl[s].is_st) begin
                                        logic [STQ_W-1:0] si;
                                        si = rn_stq_idx[s];
                                        stq_v[si]          <= 1'b1;
                                        stq_addr_v[si]     <= 1'b0;
                                        stq_data_v[si]     <= 1'b0;
                                        stq_agu_issued[si] <= 1'b0;
                                        stq_dat_issued[si] <= 1'b0;
                                        stq_committed[si]  <= 1'b0;
                                        stq_misaligned[si] <= 1'b0;
                                        stq_brmask[si]     <= disp_brmask;
                                        stq_op[si]         <= rn_uop[s].lsu_op;
                                        stq_prs1[si]       <= rn_prs1[s];
                                        stq_prs2[si]       <= rn_prs2[s];
                                        stq_rs2_fp[si]     <= rn_uop[s].rs2_is_fp;
                                        stq_rob[si]        <= rn_rob_idx[s];
                                        stq_imm[si]        <= rn_uop[s].imm;
                                    end
                                end
                            end

                            ldq_tail <= ldq_tail + (LDQ_W+1)'(rn_ld_alloc_cnt);
                            stq_tail <= stq_tail + (STQ_W+1)'(rn_st_alloc_cnt);

                            // Save Branch Checkpoint (captures post-branch RAT/FIFO heads/tails!)
                            if (rn_disp_has_br) begin
                                logic [$clog2(CKPT_N)-1:0] fcid;
                                fcid = rn_ckpt_free_id[$clog2(CKPT_N)-1:0];
                                for (int r = 0; r < 32; r++) begin
                                    ckpt_irat[fcid][r] <= rn_next_irat[r];
                                    ckpt_frat[fcid][r] <= rn_next_frat[r];
                                end
                                ckpt_int_fl_head[fcid] <= int_fl_head + {4'd0, rn_int_alloc_cnt};
                                ckpt_fp_fl_head[fcid]  <= fp_fl_head  + {4'd0, rn_fp_alloc_cnt};
                                ckpt_rob_tail[fcid]    <= rob_tail + (ROB_W+1)'(rn_disp_cnt);
                                ckpt_stq_tail[fcid] <= stq_tail + (STQ_W+1)'(rn_st_alloc_cnt);
                                ckpt_ldq_tail[fcid] <= ldq_tail + (LDQ_W+1)'(rn_ld_alloc_cnt);
                                ckpt_br_mask[fcid]  <= disp_brmask[CKPT_N-1:0] | (CKPT_N'(1) << fcid);
                                ckpt_ptgt[fcid]     <= rn_ptgt[rn_disp_br_slot];
                                ckpt_meta[fcid]     <= rn_meta[rn_disp_br_slot];
                                active_br_mask      <= disp_brmask[CKPT_N-1:0] | (CKPT_N'(1) << fcid);
                            end
                            else begin
                                active_br_mask <= disp_brmask[CKPT_N-1:0];
                            end
                        end
                    end
                    else begin
                        active_br_mask <= disp_brmask[CKPT_N-1:0];
                    end
                end
            end
        end
    end

endmodule
