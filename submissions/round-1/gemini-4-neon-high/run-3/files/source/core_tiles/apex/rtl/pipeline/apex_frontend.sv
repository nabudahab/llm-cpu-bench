`ifndef APEX_FRONTEND_SV
`define APEX_FRONTEND_SV
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"

// High-Fmax 3-stage fetch frontend (F0 Request -> F1 I-cache/BTB Hit -> F2 Align -> IQ):
//   - 64-bit BRAM instruction cache (apex_icache)
//   - BTB (BRAM) + gshare PHT (LUTRAM) + Return Address Stack (FF)
//   - Registered F1->F2 boundary breaks I-cache BRAM tag/data lookup off RVC alignment
//   - 16-bit / 32-bit RVC parcel alignment (including cross-64-bit straddles)
//   - 8-entry decoupled instruction queue delivering 1 or 2 instructions/cycle
module apex_frontend #(
    parameter logic [31:0] RESET_PC       = 32'h0000_0000,
    parameter bit          DUAL_ISSUE     = 1'b1,
    parameter int          ICACHE_SETS    = 256,
    parameter int          BTB_ENTRIES    = 512,
    parameter int          GSHARE_ENTRIES = 2048
) (
    input  logic        clk,
    input  logic        n_rst,
    // Backend redirect (branch mispredict, JALR, trap, MRET, FENCE.I)
    input  logic        redirect_valid,
    input  logic [31:0] redirect_pc,
    // Branch predictor update from EX
    input  logic        bp_update_valid,
    input  logic [31:0] bp_update_pc,
    input  logic        bp_update_taken,
    input  logic [31:0] bp_update_target,
    input  logic        bp_update_is_cond,
    input  logic        bp_update_is_call,
    input  logic        bp_update_is_ret,
    input  logic [11:0] bp_update_ghr,
    // FENCE.I invalidation
    input  logic        icache_inv,
    output logic        icache_inv_done,
    // Halt fetch (during WFI or simulation stop)
    input  logic        fetch_hold,
    // Decoded-ready instruction queue outputs (iq1 unused when DUAL_ISSUE=0)
    output logic        iq0_valid,
    output logic [31:0] iq0_pc,
    output logic [31:0] iq0_instr,
    output logic [31:0] iq0_raw_instr,
    output logic        iq0_is_comp,
    output logic        iq0_rvc_illegal,
    output logic        iq0_fault,
    output logic [31:0] iq0_fault_addr,
    output logic        iq0_pred_taken,
    output logic [31:0] iq0_pred_target,
    output logic [11:0] iq0_ghr,

    output logic        iq1_valid,
    output logic [31:0] iq1_pc,
    output logic [31:0] iq1_instr,
    output logic [31:0] iq1_raw_instr,
    output logic        iq1_is_comp,
    output logic        iq1_rvc_illegal,
    output logic        iq1_fault,
    output logic [31:0] iq1_fault_addr,
    output logic        iq1_pred_taken,
    output logic [31:0] iq1_pred_target,
    output logic [11:0] iq1_ghr,

    input  logic [1:0]  iq_pop_count,
    cache_fabric_if.icache ibus
);
    localparam int BTB_BANKS = DUAL_ISSUE ? 2 : 1;
    localparam int BTB_WORDS = BTB_ENTRIES / BTB_BANKS;
    localparam int BTB_IDX_W = $clog2(BTB_WORDS);
    localparam int BTB_TAG_W = 32 - BTB_IDX_W - 3;
    localparam int PHT_IDX_W = $clog2(GSHARE_ENTRIES);
    localparam int BIM_IDX_W = PHT_IDX_W - 1;
    localparam int IQ_DEPTH  = DUAL_ISSUE ? 16 : 8;
    localparam int IQ_PTR_W  = DUAL_ISSUE ? 4 : 3;
    localparam int RAS_DEPTH = DUAL_ISSUE ? 16 : 4;
    localparam int RAS_PTR_W = $clog2(RAS_DEPTH);

    // -------------------------------------------------------------------------
    // Fetch Pipeline State: F0 (PC) -> F1 (I-cache/BTB lookup) -> F2 (Align)
    // -------------------------------------------------------------------------
    logic [31:0] f0_pc;
    logic        f1_valid;
    logic [31:0] f1_pc;
    logic [11:0] f1_ghr;

    logic        f2_valid;
    logic [31:0] f2_pc;
    logic [11:0] f2_ghr;
    logic [63:0] f2_data;
    logic        f2_fault;
    logic        f2_btb_hit_raw;
    logic [1:0]  f2_btb_off;
    logic [30:0] f2_btb_target;
    logic        f2_btb_is_cond;
    logic        f2_btb_is_call;
    logic        f2_btb_is_ret;
    logic        f2_pht_taken;
    logic        f2_f1_redir;
    logic [31:0] f2_f1_target;

    // 2-entry skid buffer between F1 and F2 (decouples F0/F1 completely from
    // F2 RVC alignment & IQ full backpressure, cutting F2->F0/F1 timing in half).
    typedef struct packed {
        logic [31:0] pc;
        logic [11:0] ghr;
        logic [63:0] data;
        logic        fault;
        logic        btb_hit_raw;
        logic [1:0]  btb_off;
        logic [30:0] btb_target;
        logic        btb_is_cond;
        logic        btb_is_call;
        logic        btb_is_ret;
        logic        pht_taken;
        logic        f1_redir;
        logic [31:0] f1_target;
    } skid_entry_t;

    skid_entry_t skid_mem [2];
    logic        skid_head;
    logic        skid_tail;
    logic [1:0]  skid_count;

    logic        ic_req_valid;
    logic        ic_req_ready;
    logic [31:0] ic_req_addr;
    logic        ic_resp_valid;
    logic [63:0] ic_resp_data;
    logic        ic_resp_fault;

    // Cross-64-bit straddle buffer (owned by F2).
    logic        straddle_valid;
    logic [15:0] straddle_lo;
    logic [31:0] straddle_pc;
    logic        straddle_fault;

    // Compact Instruction Queue in LUTRAM (126 bits/entry, pre-expanded RVC):
    // DUAL_ISSUE=1 uses two even/odd banks (2W2R); DUAL_ISSUE=0 uses one bank (1W1R).
    typedef struct packed {
        logic [30:0] pc_hi;
        logic [31:0] instr;
        logic [15:0] comp_raw;
        logic        is_comp;
        logic        rvc_illegal;
        logic        fault;
        logic        fault_hi;
        logic        pred_taken;
        logic [30:0] pred_tgt_hi;
        logic [11:0] ghr;
    } iq_entry_t;

    localparam int IQ_ENT_W  = $bits(iq_entry_t);
    localparam int IQ_BANK_W = IQ_PTR_W - 1;

    logic [IQ_PTR_W-1:0]  iq_head;
    logic [IQ_BANK_W-1:0] iq_b0_raddr_r;
    logic [IQ_PTR_W-1:0]  iq_tail;
    logic [IQ_PTR_W:0]    iq_count;

    logic        f1_stalled;
    logic        f2_can_push;
    logic        f2_stay;
    logic        f2_hold;
    logic        f2_block_done;
    logic        f2_redirect;
    logic        f1_take_branch;
    logic [31:0] f1_branch_target;
    logic        ic_cancel_any;

    assign f2_can_push   = DUAL_ISSUE ? (iq_count <= (IQ_PTR_W + 1)'(IQ_DEPTH - 2))
                                      : (iq_count <= (IQ_PTR_W + 1)'(IQ_DEPTH - 1));
    assign f1_stalled    = f1_valid && !ic_resp_valid;
    assign ic_cancel_any = redirect_valid || f2_redirect;
    // Pure-FF F0 issue condition: ZERO dependency on f2_data, f2_hold, or f2_redirect!
    // When skid_count == 0, at most 1 block in F1 + 1 in F0 can ever enter skid_mem[2].
    assign ic_req_valid  = !redirect_valid && !fetch_hold && !icache_inv && !f1_stalled && (skid_count == 2'd0);
    assign ic_req_addr   = {f0_pc[31:3], 3'b000};

    apex_icache #(.SETS(ICACHE_SETS)) u_icache (
        .clk(clk),
        .n_rst(n_rst),
        .req_valid(ic_req_valid),
        .req_ready(ic_req_ready),
        .req_addr(ic_req_addr),
        .req_cancel(ic_cancel_any),
        .req_cancel_s0(f1_take_branch),
        .resp_valid(ic_resp_valid),
        .resp_data(ic_resp_data),
        .resp_fault(ic_resp_fault),
        .invalidate(icache_inv),
        .invalidate_done(icache_inv_done),
        .bus(ibus)
    );

    // -------------------------------------------------------------------------
    // Branch Predictor: Dual-Bank BTB (BRAM) + Tournament PHT (LUTRAM) + RAS
    // -------------------------------------------------------------------------
    typedef struct packed {
        logic                 valid;
        logic [BTB_TAG_W-1:0] tag;
        logic [1:0]           parcel_off;
        logic [30:0]          target;
        logic                 is_cond;
        logic                 is_call;
        logic                 is_ret;
    } btb_entry_t;

    localparam int BTB_W = $bits(btb_entry_t);

    logic [BTB_IDX_W-1:0] btb_rd_idx;
    logic [BTB_IDX_W-1:0] btb_wr_idx;
    btb_entry_t           btb_wr_data;
    btb_entry_t           btb_sel_data;
    logic                 btb_we;
    logic                 btb0_we;
    logic                 btb1_we;
    logic [BTB_WORDS-1:0] btb0_valid_ff;
    logic [BTB_WORDS-1:0] btb1_valid_ff;

    assign btb_rd_idx = f0_pc[3 +: BTB_IDX_W];
    assign btb_wr_idx = bp_update_pc[3 +: BTB_IDX_W];
    assign btb_we     = bp_update_valid && bp_update_taken;
    assign btb0_we    = btb_we && (!DUAL_ISSUE || !bp_update_pc[2]);
    assign btb1_we    = btb_we && ( DUAL_ISSUE &&  bp_update_pc[2]);
    assign btb_wr_data = '{
        valid:      1'b1,
        tag:        bp_update_pc[31 -: BTB_TAG_W],
        parcel_off: bp_update_pc[2:1],
        target:     bp_update_target[31:1],
        is_cond:    bp_update_is_cond,
        is_call:    bp_update_is_call,
        is_ret:     bp_update_is_ret
    };

    // Tournament predictor: Gshare (PHT) + Bimodal (BIM) + Choice (CHO) in LUTRAM.
    // All counters XOR bit 1 so power-up 00 acts as weakly taken / weakly prefer Gshare.
    logic [11:0]          ghr_r;
    logic [PHT_IDX_W-1:0] pht_wr_idx;
    logic [1:0]           pht_wr_cnt;
    logic [1:0]           pht_upd_raw;
    logic [1:0]           pht_old_eff;
    logic                 pht_we;

    logic [BIM_IDX_W-1:0] bim_wr_idx;
    logic [1:0]           bim_wr_cnt;
    logic [1:0]           bim_upd_raw;
    logic [1:0]           bim_old_eff;

    logic [1:0]           cho_wr_cnt;
    logic [1:0]           cho_upd_raw;
    logic [1:0]           cho_old_eff;
    logic                 cho_we;
    logic                 g_ok;
    logic                 b_ok;

    assign pht_wr_idx = (DUAL_ISSUE
                         ? {bp_update_pc[3 +: (PHT_IDX_W - 1)], bp_update_pc[2]}
                         :  bp_update_pc[3 +: PHT_IDX_W]) ^ bp_update_ghr[PHT_IDX_W-1:0];
    assign bim_wr_idx = DUAL_ISSUE
                        ? {bp_update_pc[3 +: (BIM_IDX_W - 1)], bp_update_pc[2]}
                        :  bp_update_pc[3 +: BIM_IDX_W];
    assign pht_we     = bp_update_valid && bp_update_is_cond;

    lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(PHT_IDX_W)) pht_ram (
        .clk(clk),
        .write_enable(pht_we),
        .write_address(pht_wr_idx),
        .write_data(pht_wr_cnt ^ 2'b10),
        .read_address(pht_wr_idx),
        .read_data(pht_upd_raw)
    );

    lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BIM_IDX_W)) bim_ram (
        .clk(clk),
        .write_enable(pht_we),
        .write_address(bim_wr_idx),
        .write_data(bim_wr_cnt ^ 2'b10),
        .read_address(bim_wr_idx),
        .read_data(bim_upd_raw)
    );

    lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BIM_IDX_W)) cho_ram (
        .clk(clk),
        .write_enable(cho_we),
        .write_address(bim_wr_idx),
        .write_data(cho_wr_cnt ^ 2'b10),
        .read_address(bim_wr_idx),
        .read_data(cho_upd_raw)
    );

    assign pht_old_eff = pht_upd_raw ^ 2'b10;
    assign bim_old_eff = bim_upd_raw ^ 2'b10;
    assign cho_old_eff = cho_upd_raw ^ 2'b10;
    assign g_ok        = (pht_old_eff[1] == bp_update_taken);
    assign b_ok        = (bim_old_eff[1] == bp_update_taken);
    assign cho_we      = pht_we && (g_ok != b_ok);

    always_comb begin
        if (bp_update_taken) begin
            pht_wr_cnt = (pht_old_eff == 2'b11) ? 2'b11 : (pht_old_eff + 2'd1);
            bim_wr_cnt = (bim_old_eff == 2'b11) ? 2'b11 : (bim_old_eff + 2'd1);
        end
        else begin
            pht_wr_cnt = (pht_old_eff == 2'b00) ? 2'b00 : (pht_old_eff - 2'd1);
            bim_wr_cnt = (bim_old_eff == 2'b00) ? 2'b00 : (bim_old_eff - 2'd1);
        end
        if (g_ok) begin
            cho_wr_cnt = (cho_old_eff == 2'b11) ? 2'b11 : (cho_old_eff + 2'd1);
        end
        else begin
            cho_wr_cnt = (cho_old_eff == 2'b00) ? 2'b00 : (cho_old_eff - 2'd1);
        end
    end

    // Return Address Stack (RAS).
    logic [31:0]          ras_mem [RAS_DEPTH];
    logic [RAS_PTR_W-1:0] ras_sp;

    // F1 BTB lookup & 1-cycle direct branch/jump redirect.
    // DUAL_ISSUE=1 splits BTB + PHT/BIM/CHO into lo-word (pc[2]=0) and hi-word
    // (pc[2]=1) banks so two branches in one 8-byte block never evict each other.
    logic f1_btb_match;
    logic f1_pred_taken;

    if (DUAL_ISSUE) begin : gen_btb_dual
        btb_entry_t           btb0_rd, btb1_rd;
        logic [1:0]           pht0_raw, pht1_raw;
        logic [1:0]           bim0_raw, bim1_raw;
        logic [1:0]           cho0_raw, cho1_raw;
        logic [PHT_IDX_W-1:0] pht0_ridx, pht1_ridx;
        logic [BIM_IDX_W-1:0] bim0_ridx, bim1_ridx;
        logic                 pred0_taken, pred1_taken;
        logic                 lo_match, hi_match, lo_take, hi_take, use_hi;

        block_ram #(.WIDTH(BTB_W), .WORDS(BTB_WORDS), .READ_PORTS(1), .WRITE_LANES(1)) btb0_ram (
            .clk(clk),
            .write_enable(btb0_we),
            .write_address(btb_wr_idx),
            .write_data(btb_wr_data),
            .read_enable(ic_req_valid && ic_req_ready),
            .read_address(btb_rd_idx),
            .read_data(btb0_rd)
        );

        block_ram #(.WIDTH(BTB_W), .WORDS(BTB_WORDS), .READ_PORTS(1), .WRITE_LANES(1)) btb1_ram (
            .clk(clk),
            .write_enable(btb1_we),
            .write_address(btb_wr_idx),
            .write_data(btb_wr_data),
            .read_enable(ic_req_valid && ic_req_ready),
            .read_address(btb_rd_idx),
            .read_data(btb1_rd)
        );

        assign pht0_ridx = {f1_pc[3 +: (PHT_IDX_W - 1)], 1'b0} ^ f1_ghr[PHT_IDX_W-1:0];
        assign pht1_ridx = {f1_pc[3 +: (PHT_IDX_W - 1)], 1'b1} ^ f1_ghr[PHT_IDX_W-1:0];
        assign bim0_ridx = {f1_pc[3 +: (BIM_IDX_W - 1)], 1'b0};
        assign bim1_ridx = {f1_pc[3 +: (BIM_IDX_W - 1)], 1'b1};

        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(PHT_IDX_W)) pht_pred0_ram (
            .clk(clk), .write_enable(pht_we), .write_address(pht_wr_idx),
            .write_data(pht_wr_cnt ^ 2'b10), .read_address(pht0_ridx), .read_data(pht0_raw)
        );
        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(PHT_IDX_W)) pht_pred1_ram (
            .clk(clk), .write_enable(pht_we), .write_address(pht_wr_idx),
            .write_data(pht_wr_cnt ^ 2'b10), .read_address(pht1_ridx), .read_data(pht1_raw)
        );
        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BIM_IDX_W)) bim_pred0_ram (
            .clk(clk), .write_enable(pht_we), .write_address(bim_wr_idx),
            .write_data(bim_wr_cnt ^ 2'b10), .read_address(bim0_ridx), .read_data(bim0_raw)
        );
        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BIM_IDX_W)) bim_pred1_ram (
            .clk(clk), .write_enable(pht_we), .write_address(bim_wr_idx),
            .write_data(bim_wr_cnt ^ 2'b10), .read_address(bim1_ridx), .read_data(bim1_raw)
        );
        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BIM_IDX_W)) cho_pred0_ram (
            .clk(clk), .write_enable(cho_we), .write_address(bim_wr_idx),
            .write_data(cho_wr_cnt ^ 2'b10), .read_address(bim0_ridx), .read_data(cho0_raw)
        );
        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BIM_IDX_W)) cho_pred1_ram (
            .clk(clk), .write_enable(cho_we), .write_address(bim_wr_idx),
            .write_data(cho_wr_cnt ^ 2'b10), .read_address(bim1_ridx), .read_data(cho1_raw)
        );

        assign pred0_taken  = (!cho0_raw[1]) ? (!pht0_raw[1]) : (!bim0_raw[1]);
        assign pred1_taken  = (!cho1_raw[1]) ? (!pht1_raw[1]) : (!bim1_raw[1]);
        assign lo_match     = btb0_valid_ff[f1_pc[3 +: BTB_IDX_W]] && btb0_rd.valid &&
                              (btb0_rd.tag == f1_pc[31 -: BTB_TAG_W]) &&
                              (btb0_rd.parcel_off >= f1_pc[2:1]);
        assign hi_match     = btb1_valid_ff[f1_pc[3 +: BTB_IDX_W]] && btb1_rd.valid &&
                              (btb1_rd.tag == f1_pc[31 -: BTB_TAG_W]) &&
                              (btb1_rd.parcel_off >= f1_pc[2:1]);
        assign lo_take      = lo_match && (!btb0_rd.is_cond || pred0_taken);
        assign hi_take      = hi_match && (!btb1_rd.is_cond || pred1_taken);
        assign use_hi       = !lo_take && (hi_take || (!lo_match && hi_match));
        assign f1_btb_match = lo_match || hi_match;
        assign btb_sel_data = use_hi ? btb1_rd : btb0_rd;
        assign f1_pred_taken = use_hi ? pred1_taken : pred0_taken;
    end
    else begin : gen_btb_single
        btb_entry_t btb_rd_data;
        logic [1:0] pht_pred_raw;
        logic [1:0] bim_pred_raw;
        logic [1:0] cho_pred_raw;

        block_ram #(.WIDTH(BTB_W), .WORDS(BTB_WORDS), .READ_PORTS(1), .WRITE_LANES(1)) btb_ram (
            .clk(clk),
            .write_enable(btb0_we),
            .write_address(btb_wr_idx),
            .write_data(btb_wr_data),
            .read_enable(ic_req_valid && ic_req_ready),
            .read_address(btb_rd_idx),
            .read_data(btb_rd_data)
        );

        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(PHT_IDX_W)) pht_pred_ram (
            .clk(clk), .write_enable(pht_we), .write_address(pht_wr_idx),
            .write_data(pht_wr_cnt ^ 2'b10),
            .read_address(f1_pc[3 +: PHT_IDX_W] ^ f1_ghr[PHT_IDX_W-1:0]),
            .read_data(pht_pred_raw)
        );
        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BIM_IDX_W)) bim_pred_ram (
            .clk(clk), .write_enable(pht_we), .write_address(bim_wr_idx),
            .write_data(bim_wr_cnt ^ 2'b10),
            .read_address(f1_pc[3 +: BIM_IDX_W]),
            .read_data(bim_pred_raw)
        );
        lut_ram #(.WIDTH(2), .ADDRESS_WIDTH(BIM_IDX_W)) cho_pred_ram (
            .clk(clk), .write_enable(cho_we), .write_address(bim_wr_idx),
            .write_data(cho_wr_cnt ^ 2'b10),
            .read_address(f1_pc[3 +: BIM_IDX_W]),
            .read_data(cho_pred_raw)
        );

        assign f1_btb_match  = btb0_valid_ff[f1_pc[3 +: BTB_IDX_W]] && btb_rd_data.valid &&
                               (btb_rd_data.tag == f1_pc[31 -: BTB_TAG_W]);
        assign btb_sel_data  = btb_rd_data;
        assign f1_pred_taken = (!cho_pred_raw[1]) ? (!pht_pred_raw[1]) : (!bim_pred_raw[1]);
    end

    assign f1_branch_target = {btb_sel_data.target, 1'b0};
    assign f1_take_branch   = f1_valid && ic_resp_valid && !ic_resp_fault && !redirect_valid &&
                              f1_btb_match && (btb_sel_data.parcel_off >= f1_pc[2:1]) &&
                              !btb_sel_data.is_ret && (!btb_sel_data.is_cond || f1_pred_taken);

    // -------------------------------------------------------------------------
    // F2 Parcel Extraction (100% FF-driven — zero I-cache BRAM on this path!)
    // -------------------------------------------------------------------------
    logic        f2_fire;
    logic [15:0] p0, p1, p2, p3;
    logic [1:0]  start_off;

    assign f2_fire   = f2_valid && !redirect_valid && f2_can_push;
    assign p0        = f2_data[15:0];
    assign p1        = f2_data[31:16];
    assign p2        = f2_data[47:32];
    assign p3        = f2_data[63:48];
    assign start_off = f2_pc[2:1];

    logic        btb_hit;
    logic        bp_pred_taken_blk;
    logic [31:0] bp_pred_target_blk;
    logic [1:0]  bp_pred_off_blk;

    assign btb_hit            = f2_btb_hit_raw && (f2_btb_off >= start_off) && !straddle_valid;
    assign bp_pred_taken_blk  = btb_hit && (!f2_btb_is_cond || f2_pht_taken);
    assign bp_pred_target_blk = f2_btb_is_ret ? ras_mem[ras_sp - RAS_PTR_W'(1)] : {f2_btb_target, 1'b0};
    assign bp_pred_off_blk    = f2_btb_off;

    logic        ext0_valid;
    logic [31:0] ext0_pc;
    logic [31:0] ext0_raw;
    logic        ext0_is_comp;
    logic        ext0_fault;
    logic [31:0] ext0_fault_addr;
    logic        ext0_pred_taken;
    logic [31:0] ext0_pred_target;

    logic        ext1_valid;
    logic [31:0] ext1_pc;
    logic [31:0] ext1_raw;
    logic        ext1_is_comp;
    logic        ext1_fault;
    logic [31:0] ext1_fault_addr;
    logic        ext1_pred_taken;
    logic [31:0] ext1_pred_target;

    logic        next_straddle_valid;
    logic [15:0] next_straddle_lo;
    logic [31:0] next_straddle_pc;
    logic        next_straddle_fault;
    logic [31:0] next_fetch_pc;
    logic        pred_redirect;
    logic        f2_stay_in_blk;
    logic        pred_push_ras;
    logic [31:0] pred_push_ra;
    logic        pred_pop_ras;
    logic        pred_update_ghr;
    logic        pred_ghr_bit;

    logic [15:0] h0_0, h0_1;
    logic [1:0]  off1;
    logic [2:0]  off0_next, off1_next;
    logic        off1_in_blk;
    logic [15:0] h1_0, h1_1;
    logic [31:0] pc_after_0;
    logic [31:0] pc_after_1;
    logic        ext0_is_btb;
    logic        ext1_is_btb;
    logic [31:0] f2_blk_next;

    assign f2_blk_next = {f2_pc[31:3] + 29'd1, 3'b000};

    always_comb begin
        ext0_valid          = 1'b0;
        ext0_pc             = f2_pc;
        ext0_raw            = 32'd0;
        ext0_is_comp        = 1'b0;
        ext0_fault          = 1'b0;
        ext0_fault_addr     = f2_pc;
        ext0_pred_taken     = 1'b0;
        ext0_pred_target    = 32'd0;

        ext1_valid          = 1'b0;
        ext1_pc             = 32'd0;
        ext1_raw            = 32'd0;
        ext1_is_comp        = 1'b0;
        ext1_fault          = 1'b0;
        ext1_fault_addr     = 32'd0;
        ext1_pred_taken     = 1'b0;
        ext1_pred_target    = 32'd0;

        next_straddle_valid = 1'b0;
        next_straddle_lo    = 16'd0;
        next_straddle_pc    = 32'd0;
        next_straddle_fault = 1'b0;
        next_fetch_pc       = f2_blk_next;
        pred_redirect       = 1'b0;
        f2_stay_in_blk      = 1'b0;
        pred_push_ras       = 1'b0;
        pred_push_ra        = 32'd0;
        pred_pop_ras        = 1'b0;
        pred_update_ghr     = 1'b0;
        pred_ghr_bit        = 1'b0;

        h0_0        = 16'd0;
        h0_1        = 16'd0;
        off1        = 2'd0;
        off0_next   = 3'd0;
        off1_next   = 3'd0;
        off1_in_blk = 1'b0;
        h1_0        = 16'd0;
        h1_1        = 16'd0;
        pc_after_0  = 32'd0;
        pc_after_1  = 32'd0;
        ext0_is_btb = 1'b0;
        ext1_is_btb = 1'b0;

        if (straddle_valid) begin
            ext0_valid      = 1'b1;
            ext0_pc         = straddle_pc;
            ext0_is_comp    = 1'b0;
            ext0_raw        = {p0, straddle_lo};
            ext0_fault      = straddle_fault || f2_fault;
            ext0_fault_addr = straddle_fault ? straddle_pc : f2_pc;
            pc_after_0      = {f2_pc[31:3], 3'b010};
            f2_stay_in_blk  = 1'b1;

            if (DUAL_ISSUE && !ext0_fault) begin
                ext1_pc = pc_after_0;
                if (p1[1:0] != 2'b11) begin
                    ext1_valid    = 1'b1;
                    ext1_is_comp  = 1'b1;
                    ext1_raw      = {16'd0, p1};
                    pc_after_1    = {f2_pc[31:3], 3'b100};
                    next_fetch_pc = pc_after_1;
                end
                else begin
                    ext1_valid    = 1'b1;
                    ext1_is_comp  = 1'b0;
                    ext1_raw      = {p2, p1};
                    pc_after_1    = {f2_pc[31:3], 3'b110};
                    next_fetch_pc = pc_after_1;
                end
            end
            else begin
                next_fetch_pc = pc_after_0;
            end
        end
        else begin
            case (start_off)
                2'd0: begin h0_0 = p0; h0_1 = p1; end
                2'd1: begin h0_0 = p1; h0_1 = p2; end
                2'd2: begin h0_0 = p2; h0_1 = p3; end
                2'd3: begin h0_0 = p3; h0_1 = 16'd0; end
            endcase

            if (f2_fault) begin
                ext0_valid      = 1'b1;
                ext0_pc         = f2_pc;
                ext0_fault      = 1'b1;
                ext0_fault_addr = f2_pc;
                off0_next       = {1'b0, start_off} + 3'd2;
                next_fetch_pc   = off0_next[2] ? f2_blk_next : {f2_pc[31:3], off0_next[1:0], 1'b0};
                f2_stay_in_blk  = !off0_next[2];
            end
            else if (start_off == 2'd3 && h0_0[1:0] == 2'b11) begin
                next_straddle_valid = 1'b1;
                next_straddle_lo    = h0_0;
                next_straddle_pc    = f2_pc;
                next_straddle_fault = 1'b0;
                next_fetch_pc       = f2_blk_next;
            end
            else begin
                ext0_valid   = 1'b1;
                ext0_pc      = f2_pc;
                ext0_is_comp = (h0_0[1:0] != 2'b11);
                ext0_raw     = ext0_is_comp ? {16'd0, h0_0} : {h0_1, h0_0};
                off0_next    = {1'b0, start_off} + (ext0_is_comp ? 3'd1 : 3'd2);
                pc_after_0   = off0_next[2] ? f2_blk_next : {f2_pc[31:3], off0_next[1:0], 1'b0};
                ext0_is_btb  = btb_hit && (bp_pred_off_blk == start_off);

                if (ext0_is_btb) begin
                    pred_update_ghr  = f2_btb_is_cond;
                    pred_ghr_bit     = bp_pred_taken_blk;
                    ext0_pred_taken  = bp_pred_taken_blk;
                    ext0_pred_target = bp_pred_target_blk;
                    if (bp_pred_taken_blk) begin
                        pred_redirect = 1'b1;
                        next_fetch_pc = bp_pred_target_blk;
                        pred_push_ras = f2_btb_is_call;
                        pred_push_ra  = pc_after_0;
                        pred_pop_ras  = f2_btb_is_ret;
                    end
                end

                if (!pred_redirect) begin
                    if (!DUAL_ISSUE) begin
                        next_fetch_pc  = pc_after_0;
                        f2_stay_in_blk = !off0_next[2];
                    end
                    else begin
                        off1        = off0_next[1:0];
                        off1_in_blk = !off0_next[2];
                        case (off1)
                            2'd0: begin h1_0 = p0; h1_1 = p1; end
                            2'd1: begin h1_0 = p1; h1_1 = p2; end
                            2'd2: begin h1_0 = p2; h1_1 = p3; end
                            2'd3: begin h1_0 = p3; h1_1 = 16'd0; end
                        endcase

                        if (!off1_in_blk) begin
                            next_fetch_pc = f2_blk_next;
                        end
                        else if (off1 == 2'd3 && h1_0[1:0] == 2'b11) begin
                            next_straddle_valid = 1'b1;
                            next_straddle_lo    = h1_0;
                            next_straddle_pc    = pc_after_0;
                            next_straddle_fault = 1'b0;
                            next_fetch_pc       = f2_blk_next;
                        end
                        else begin
                            ext1_valid   = 1'b1;
                            ext1_pc      = pc_after_0;
                            ext1_is_comp = (h1_0[1:0] != 2'b11);
                            ext1_raw     = ext1_is_comp ? {16'd0, h1_0} : {h1_1, h1_0};
                            off1_next    = {1'b0, off1} + (ext1_is_comp ? 3'd1 : 3'd2);
                            pc_after_1   = off1_next[2] ? f2_blk_next : {f2_pc[31:3], off1_next[1:0], 1'b0};
                            ext1_is_btb  = btb_hit && (bp_pred_off_blk == off1);

                            if (ext1_is_btb) begin
                                pred_update_ghr  = f2_btb_is_cond;
                                pred_ghr_bit     = bp_pred_taken_blk;
                                ext1_pred_taken  = bp_pred_taken_blk;
                                ext1_pred_target = bp_pred_target_blk;
                                if (bp_pred_taken_blk) begin
                                    pred_redirect = 1'b1;
                                    next_fetch_pc = bp_pred_target_blk;
                                    pred_push_ras = f2_btb_is_call;
                                    pred_push_ra  = pc_after_1;
                                    pred_pop_ras  = f2_btb_is_ret;
                                end
                                else begin
                                    next_fetch_pc  = pc_after_1;
                                    f2_stay_in_blk = !off1_next[2];
                                end
                            end
                            else begin
                                next_fetch_pc  = pc_after_1;
                                f2_stay_in_blk = !off1_next[2];
                            end
                        end
                    end
                end
            end
        end
    end

    assign f2_stay       = f2_fire && !pred_redirect && f2_stay_in_blk;
    assign f2_hold       = f2_valid && !redirect_valid && (!f2_can_push || f2_stay);
    assign f2_block_done = f2_fire && (pred_redirect || !f2_stay_in_blk);
    // When f2_f1_redir == 1, f2_btb_is_ret is 0 so f2_f1_target == bp_pred_target_blk == next_fetch_pc.
    assign f2_redirect   = f2_block_done && (pred_redirect ^ f2_f1_redir);

    logic [1:0] push_cnt;
    assign push_cnt = f2_fire ? ({1'b0, ext0_valid} + {1'b0, ext1_valid}) : 2'd0;

    // -------------------------------------------------------------------------
    // F2 RVC Pre-Expansion + LUTRAM Instruction Queue
    // Moving RVC expansion before the IQ removes 7 LUT levels from iq_head -> id0_r.
    // -------------------------------------------------------------------------
    logic [31:0] exp0_instr;
    logic        exp0_illegal;
    apex_rvc_expand u_rvc0 (.cinstr(ext0_raw[15:0]), .instr(exp0_instr), .illegal(exp0_illegal));

    iq_entry_t iq_wdata0;
    assign iq_wdata0 = '{
        pc_hi:       ext0_pc[31:1],
        instr:       ext0_is_comp ? exp0_instr : ext0_raw,
        comp_raw:    ext0_raw[15:0],
        is_comp:     ext0_is_comp,
        rvc_illegal: ext0_is_comp && exp0_illegal,
        fault:       ext0_fault,
        fault_hi:    (ext0_fault_addr != ext0_pc),
        pred_taken:  ext0_pred_taken,
        pred_tgt_hi: ext0_pred_target[31:1],
        ghr:         f2_ghr
    };

    iq_entry_t h0_ent;

    if (DUAL_ISSUE) begin : gen_iq_dual
        logic [31:0] exp1_instr;
        logic        exp1_illegal;
        apex_rvc_expand u_rvc1 (.cinstr(ext1_raw[15:0]), .instr(exp1_instr), .illegal(exp1_illegal));

        iq_entry_t iq_wdata1;
        assign iq_wdata1 = '{
            pc_hi:       ext1_pc[31:1],
            instr:       ext1_is_comp ? exp1_instr : ext1_raw,
            comp_raw:    ext1_raw[15:0],
            is_comp:     ext1_is_comp,
            rvc_illegal: ext1_is_comp && exp1_illegal,
            fault:       ext1_fault,
            fault_hi:    (ext1_fault_addr != ext1_pc),
            pred_taken:  ext1_pred_taken,
            pred_tgt_hi: ext1_pred_target[31:1],
            ghr:         f2_ghr
        };

        logic [IQ_PTR_W-1:0]  iq_tail_p1;
        logic                 iq_b0_we;
        logic                 iq_b1_we;
        logic [IQ_BANK_W-1:0] iq_b0_waddr;
        logic [IQ_BANK_W-1:0] iq_b1_waddr;
        iq_entry_t            iq_b0_wdata;
        iq_entry_t            iq_b1_wdata;
        logic [IQ_BANK_W-1:0] iq_b0_raddr;
        logic [IQ_BANK_W-1:0] iq_b1_raddr;
        iq_entry_t            iq_b0_rdata;
        iq_entry_t            iq_b1_rdata;
        iq_entry_t            h1_ent;

        assign iq_tail_p1  = iq_tail + IQ_PTR_W'(1);
        assign iq_b0_we    = f2_fire && (iq_tail[0] ? ext1_valid : ext0_valid);
        assign iq_b1_we    = f2_fire && (iq_tail[0] ? ext0_valid : ext1_valid);
        assign iq_b0_waddr = iq_tail[0] ? iq_tail_p1[IQ_PTR_W-1:1] : iq_tail[IQ_PTR_W-1:1];
        assign iq_b1_waddr = iq_tail[IQ_PTR_W-1:1];
        assign iq_b0_wdata = iq_tail[0] ? iq_wdata1 : iq_wdata0;
        assign iq_b1_wdata = iq_tail[0] ? iq_wdata0 : iq_wdata1;

        assign iq_b0_raddr = iq_b0_raddr_r;
        assign iq_b1_raddr = iq_head[IQ_PTR_W-1:1];

        lut_ram #(.WIDTH(IQ_ENT_W), .ADDRESS_WIDTH(IQ_BANK_W)) iq_bank0 (
            .clk(clk),
            .write_enable(iq_b0_we),
            .write_address(iq_b0_waddr),
            .write_data(iq_b0_wdata),
            .read_address(iq_b0_raddr),
            .read_data(iq_b0_rdata)
        );

        lut_ram #(.WIDTH(IQ_ENT_W), .ADDRESS_WIDTH(IQ_BANK_W)) iq_bank1 (
            .clk(clk),
            .write_enable(iq_b1_we),
            .write_address(iq_b1_waddr),
            .write_data(iq_b1_wdata),
            .read_address(iq_b1_raddr),
            .read_data(iq_b1_rdata)
        );

        assign h0_ent          = iq_head[0] ? iq_b1_rdata : iq_b0_rdata;
        assign h1_ent          = iq_head[0] ? iq_b0_rdata : iq_b1_rdata;

        assign iq1_valid       = (iq_count >= (IQ_PTR_W + 1)'(2));
        assign iq1_pc          = {h1_ent.pc_hi, 1'b0};
        assign iq1_instr       = h1_ent.instr;
        assign iq1_raw_instr   = h1_ent.is_comp ? {16'd0, h1_ent.comp_raw} : h1_ent.instr;
        assign iq1_is_comp     = h1_ent.is_comp;
        assign iq1_rvc_illegal = h1_ent.rvc_illegal;
        assign iq1_fault       = h1_ent.fault;
        assign iq1_fault_addr  = h1_ent.fault_hi ? ({h1_ent.pc_hi, 1'b0} + 32'd2) : {h1_ent.pc_hi, 1'b0};
        assign iq1_pred_taken  = h1_ent.pred_taken;
        assign iq1_pred_target = {h1_ent.pred_tgt_hi, 1'b0};
        assign iq1_ghr         = h1_ent.ghr;
    end
    else begin : gen_iq_single
        lut_ram #(.WIDTH(IQ_ENT_W), .ADDRESS_WIDTH(IQ_PTR_W)) iq_bank0 (
            .clk(clk),
            .write_enable(f2_fire && ext0_valid),
            .write_address(iq_tail),
            .write_data(iq_wdata0),
            .read_address(iq_head),
            .read_data(h0_ent)
        );

        assign iq1_valid       = 1'b0;
        assign iq1_pc          = 32'd0;
        assign iq1_instr       = 32'd0;
        assign iq1_raw_instr   = 32'd0;
        assign iq1_is_comp     = 1'b0;
        assign iq1_rvc_illegal = 1'b0;
        assign iq1_fault       = 1'b0;
        assign iq1_fault_addr  = 32'd0;
        assign iq1_pred_taken  = 1'b0;
        assign iq1_pred_target = 32'd0;
        assign iq1_ghr         = 12'd0;
    end

    assign iq0_valid       = (iq_count >= (IQ_PTR_W + 1)'(1));
    assign iq0_pc          = {h0_ent.pc_hi, 1'b0};
    assign iq0_instr       = h0_ent.instr;
    assign iq0_raw_instr   = h0_ent.is_comp ? {16'd0, h0_ent.comp_raw} : h0_ent.instr;
    assign iq0_is_comp     = h0_ent.is_comp;
    assign iq0_rvc_illegal = h0_ent.rvc_illegal;
    assign iq0_fault       = h0_ent.fault;
    assign iq0_fault_addr  = h0_ent.fault_hi ? ({h0_ent.pc_hi, 1'b0} + 32'd2) : {h0_ent.pc_hi, 1'b0};
    assign iq0_pred_taken  = h0_ent.pred_taken;
    assign iq0_pred_target = {h0_ent.pred_tgt_hi, 1'b0};
    assign iq0_ghr         = h0_ent.ghr;

    // Sequential update for F0, F1, F2, IQ, BTB valid bits, GHR, RAS.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f0_pc          <= RESET_PC;
            f1_valid       <= 1'b0;
            f1_pc          <= RESET_PC;
            f1_ghr         <= 12'd0;
            f2_valid       <= 1'b0;
            f2_pc          <= RESET_PC;
            f2_ghr         <= 12'd0;
            f2_data        <= 64'd0;
            f2_fault       <= 1'b0;
            f2_btb_hit_raw <= 1'b0;
            f2_btb_off     <= 2'd0;
            f2_btb_target  <= 31'd0;
            f2_btb_is_cond <= 1'b0;
            f2_btb_is_call <= 1'b0;
            f2_btb_is_ret  <= 1'b0;
            f2_pht_taken   <= 1'b0;
            f2_f1_redir    <= 1'b0;
            f2_f1_target   <= 32'd0;
            skid_mem[0]    <= '0;
            skid_mem[1]    <= '0;
            skid_head      <= 1'b0;
            skid_tail      <= 1'b0;
            skid_count     <= 2'd0;
            straddle_valid <= 1'b0;
            straddle_lo    <= 16'd0;
            straddle_pc    <= 32'd0;
            straddle_fault <= 1'b0;
            iq_head        <= '0;
            iq_b0_raddr_r  <= '0;
            iq_tail        <= '0;
            iq_count       <= '0;
            btb0_valid_ff  <= '0;
            btb1_valid_ff  <= '0;
            ghr_r          <= 12'd0;
            ras_sp         <= '0;
            for (int i = 0; i < RAS_DEPTH; i++) begin
                ras_mem[i] <= 32'd0;
            end
        end
        else begin
            if (icache_inv) begin
                btb0_valid_ff <= '0;
                btb1_valid_ff <= '0;
            end
            else begin
                if (btb0_we) begin
                    btb0_valid_ff[btb_wr_idx] <= 1'b1;
                end
                if (btb1_we) begin
                    btb1_valid_ff[btb_wr_idx] <= 1'b1;
                end
            end

            if (redirect_valid) begin
                f0_pc          <= redirect_pc;
                f1_valid       <= 1'b0;
                skid_head      <= 1'b0;
                skid_tail      <= 1'b0;
                skid_count     <= 2'd0;
                f2_valid       <= 1'b0;
                straddle_valid <= 1'b0;
                iq_head        <= '0;
                iq_b0_raddr_r  <= '0;
                iq_tail        <= '0;
                iq_count       <= '0;
                if (bp_update_valid && bp_update_is_cond) begin
                    ghr_r <= {bp_update_ghr[10:0], bp_update_taken};
                end
            end
            else begin
                // IQ push/pop pointer update (pre-registered iq_b0_raddr_r removes
                // the high-fanout mux before iq_bank0 LUTRAM read address).
                begin
                    logic [IQ_PTR_W-1:0] iq_head_next;
                    logic [IQ_PTR_W-1:0] iq_head_p1_next;
                    iq_head_next    = iq_head + IQ_PTR_W'(iq_pop_count);
                    iq_head_p1_next = iq_head_next + IQ_PTR_W'(1);
                    iq_head         <= iq_head_next;
                    iq_b0_raddr_r   <= iq_head_next[0] ? iq_head_p1_next[IQ_PTR_W-1:1]
                                                       : iq_head_next[IQ_PTR_W-1:1];
                end
                iq_tail      <= iq_tail + IQ_PTR_W'(push_cnt);
                iq_count <= iq_count + (IQ_PTR_W + 1)'(push_cnt) - (IQ_PTR_W + 1)'(iq_pop_count);

                if (f2_fire) begin
                    straddle_valid <= next_straddle_valid;
                    straddle_lo    <= next_straddle_lo;
                    straddle_pc    <= next_straddle_pc;
                    straddle_fault <= next_straddle_fault;

                    if (pred_update_ghr) begin
                        ghr_r <= {ghr_r[10:0], pred_ghr_bit};
                    end
                    if (pred_push_ras) begin
                        ras_mem[ras_sp] <= pred_push_ra;
                        ras_sp          <= ras_sp + RAS_PTR_W'(1);
                    end
                    else if (pred_pop_ras) begin
                        ras_sp <= ras_sp - RAS_PTR_W'(1);
                    end
                end

                // F0 / F1 / 2-entry skid / F2 pipeline advance.
                // F0->F1 datapath (f1_pc, f1_ghr) is updated independently of f2_hold/f2_redirect
                // so F2 alignment never drives F1 register clock enables.
                if (f2_redirect) begin
                    f0_pc      <= next_fetch_pc;
                    f1_valid   <= 1'b0;
                    skid_head  <= 1'b0;
                    skid_tail  <= 1'b0;
                    skid_count <= 2'd0;
                    f2_valid   <= 1'b0;
                end
                else begin
                    logic f1_done_now;
                    logic f2_needs_new;
                    logic skid_pop;
                    logic skid_push;
                    skid_entry_t f1_pack;

                    f1_done_now  = f1_valid && ic_resp_valid;
                    f2_needs_new = !f2_hold;
                    skid_pop     = f2_needs_new && (skid_count != 2'd0);
                    // Push F1 into skid when F2 cannot bypass it directly (f2_hold or skid non-empty).
                    skid_push    = f1_done_now && (!f2_needs_new || (skid_count != 2'd0));

                    f1_pack = '{
                        pc:          f1_pc,
                        ghr:         f1_ghr,
                        data:        ic_resp_data,
                        fault:       ic_resp_fault,
                        btb_hit_raw: f1_btb_match,
                        btb_off:     btb_sel_data.parcel_off,
                        btb_target:  btb_sel_data.target,
                        btb_is_cond: btb_sel_data.is_cond,
                        btb_is_call: btb_sel_data.is_call,
                        btb_is_ret:  btb_sel_data.is_ret,
                        pht_taken:   f1_pred_taken,
                        f1_redir:    f1_take_branch,
                        f1_target:   f1_branch_target
                    };

                    if (skid_push) begin
                        skid_mem[skid_tail] <= f1_pack;
                        skid_tail           <= ~skid_tail;
                    end
                    if (skid_pop) begin
                        skid_head <= ~skid_head;
                    end
                    skid_count <= skid_count + {1'b0, skid_push} - {1'b0, skid_pop};

                    if (f2_hold) begin
                        if (f2_stay) begin
                            f2_pc <= next_fetch_pc;
                        end
                    end
                    else if (skid_count != 2'd0) begin
                        skid_entry_t s_ent;
                        s_ent          = skid_mem[skid_head];
                        f2_valid       <= 1'b1;
                        f2_pc          <= s_ent.pc;
                        f2_ghr         <= s_ent.ghr;
                        f2_data        <= s_ent.data;
                        f2_fault       <= s_ent.fault;
                        f2_btb_hit_raw <= s_ent.btb_hit_raw;
                        f2_btb_off     <= s_ent.btb_off;
                        f2_btb_target  <= s_ent.btb_target;
                        f2_btb_is_cond <= s_ent.btb_is_cond;
                        f2_btb_is_call <= s_ent.btb_is_call;
                        f2_btb_is_ret  <= s_ent.btb_is_ret;
                        f2_pht_taken   <= s_ent.pht_taken;
                        f2_f1_redir    <= s_ent.f1_redir;
                        f2_f1_target   <= s_ent.f1_target;
                    end
                    else if (f1_done_now) begin
                        f2_valid       <= 1'b1;
                        f2_pc          <= f1_pack.pc;
                        f2_ghr         <= f1_pack.ghr;
                        f2_data        <= f1_pack.data;
                        f2_fault       <= f1_pack.fault;
                        f2_btb_hit_raw <= f1_pack.btb_hit_raw;
                        f2_btb_off     <= f1_pack.btb_off;
                        f2_btb_target  <= f1_pack.btb_target;
                        f2_btb_is_cond <= f1_pack.btb_is_cond;
                        f2_btb_is_call <= f1_pack.btb_is_call;
                        f2_btb_is_ret  <= f1_pack.btb_is_ret;
                        f2_pht_taken   <= f1_pack.pht_taken;
                        f2_f1_redir    <= f1_pack.f1_redir;
                        f2_f1_target   <= f1_pack.f1_target;
                    end
                    else begin
                        f2_valid <= 1'b0;
                    end

                    // F0 -> F1 advance (or F1 speculative branch redirect).
                    if (f1_take_branch) begin
                        f0_pc    <= f1_branch_target;
                        f1_valid <= 1'b0;
                    end
                    else if (!f1_stalled) begin
                        if (ic_req_valid && ic_req_ready) begin
                            f1_valid <= 1'b1;
                            f1_pc    <= f0_pc;
                            f1_ghr   <= ghr_r;
                            f0_pc    <= {f0_pc[31:3], 3'b000} + 32'd8;
                        end
                        else begin
                            f1_valid <= 1'b0;
                        end
                    end
                end
            end
        end
    end
endmodule
`endif
