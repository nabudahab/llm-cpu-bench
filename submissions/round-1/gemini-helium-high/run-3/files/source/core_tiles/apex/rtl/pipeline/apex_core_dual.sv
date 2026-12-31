`include "apex_pkg.vh"
`include "apex_fpu_pkg.vh"

// Apex v2: Dual-issue in-order superscalar RV32IMAFD + Zba/Zbb/Zbs + Zicond core.
// - 64-bit aligned fetch into a 6-entry decoupled instruction FIFO (zero shift loss).
// - Dual-bundle gshare + PC-tagged BTB + 16-entry RAS branch predictor (IF2 redirect).
// - Dual decode & lockstep issue: ALU+ALU, ALU+BR, ALU+MEM, MEM+ALU, MUL+ALU,
//   FPU+ALU, FPU+MEM, MEM+FPU, FPU+BR (single D-cache port, single FPU, dual ALU).
// - 4R2W FF integer RF + 6R5W FF FP RF (independent write ports for FMA/FDIV/WB).
// - Full MEM1>MEM0>WB1>WB0 forwarding + EX-stall operand capture (never stale).
// - Precise exceptions and interrupts across both slots.
module apex_core_dual #(
    parameter logic [31:0] HART_ID  = 32'd0,
    parameter logic [31:0] RESET_PC = 32'd0
) (
    input  logic        clk,
    input  logic        n_rst,

    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,

    // I-cache interface (64-bit aligned pair per fetch)
    output logic        ic_req_en,
    output logic [31:0] ic_req_pc,
    input  logic        ic_resp_valid,
    input  logic        ic_resp_hit,
    input  logic        ic_resp_fault,
    input  logic [63:0] ic_resp_pair,
    input  logic [31:0] ic_resp_pc,
    input  logic        ic_ready,
    output logic        ic_inv_req,
    input  logic        ic_inv_done,

    // D-cache interface (shared single port for slot 0 or slot 1)
    output logic        dc_req_valid,
    output logic        dc_req_write,
    output logic [31:0] dc_req_addr,
    output logic [7:0]  dc_req_mask,
    output logic [63:0] dc_req_wdata,
    output logic        dc_req_is_amo,
    output apex_pkg::amo_op_t dc_req_amo_op,
    output logic        dc_req_clean,
    output logic        dc_req_halt,
    input  logic        dc_req_taken_q,
    input  logic        dc_resp_done,
    input  logic        dc_resp_error,
    input  logic [63:0] dc_resp_rdata,
    input  logic        dc_clean_done,

    output logic        halted,
    output logic        flushed
);
    import apex_pkg::*;
    import apex_fpu_pkg::*;

    localparam int BHT_BITS = 11;
    localparam int FQ_DEPTH = 8; // power-of-two ring buffer (only 3-bit pointers)
    localparam int FQ_PTR_W = 3;

    // ---- Register files ----
    logic [31:0] gpr [0:31];
    logic [63:0] fpr [0:31];
    logic [31:0] fp_busy;

    // ---- Fetch FIFO entry ----
    typedef struct packed {
        logic [31:0]         pc;
        logic [31:0]         inst;
        logic                fault;
        logic                pred_taken;
        logic [31:0]         pred_target;
        logic [BHT_BITS-1:0] pred_ghr;
        logic [1:0]          pred_cnt;
    } fq_entry_t;

    fq_entry_t           fq [0:FQ_DEPTH-1];
    (* max_fanout = 16 *) logic [FQ_PTR_W-1:0] fq_head;
    (* equivalent_register_removal = "no", max_fanout = 8 *) logic [FQ_PTR_W-1:0] fq_head_fp;
    logic [FQ_PTR_W-1:0] fq_tail;
    logic [FQ_PTR_W:0]   fq_count; // 0 .. FQ_DEPTH

    // ---- Branch predictor ----
    logic [31:0]         pc_f1;
    logic                bp_pred_taken;
    logic                bp_pred_slot;
    logic [31:0]         bp_pred_target;
    logic [BHT_BITS-1:0] bp_pred_ghr;
    logic [1:0]          bp_pred_cnt;
    logic                bp_upd_en;
    logic [31:0]         bp_upd_pc;
    logic                bp_upd_is_cond;
    logic                bp_upd_is_call;
    logic                bp_upd_is_ret;
    logic                bp_upd_is_uncond;
    logic                bp_upd_taken;
    logic [31:0]         bp_upd_target;
    logic [BHT_BITS-1:0] bp_upd_ghr;
    logic [1:0]          bp_upd_cnt;

    apex_bpred_dual #(
        .BHT_BITS(BHT_BITS),
        .BTB_BITS(10),
        .RAS_DEPTH(16)
    ) u_bpred (
        .clk(clk), .n_rst(n_rst),
        .lookup_en(ic_req_en),
        .lookup_pc(ic_req_pc),
        .pred_taken(bp_pred_taken),
        .pred_slot(bp_pred_slot),
        .pred_target(bp_pred_target),
        .pred_ghr(bp_pred_ghr),
        .pred_cnt(bp_pred_cnt),
        .upd_en(bp_upd_en),
        .upd_pc(bp_upd_pc),
        .upd_is_cond(bp_upd_is_cond),
        .upd_is_call(bp_upd_is_call),
        .upd_is_ret(bp_upd_is_ret),
        .upd_is_uncond(bp_upd_is_uncond),
        .upd_taken(bp_upd_taken),
        .upd_target(bp_upd_target),
        .upd_ghr(bp_upd_ghr),
        .upd_cnt(bp_upd_cnt)
    );

    // ---- CSR file ----
    logic [11:0] csr_addr;
    logic        csr_legal;
    logic [31:0] csr_rdata;
    logic        csr_we;
    csr_op_t     csr_op;
    logic [31:0] csr_wdata;
    logic        fflags_we;
    logic [4:0]  fflags_set;
    logic        fp_dirty;
    logic [2:0]  frm_csr;
    logic        fs_enabled;
    logic        irq_pending;
    logic        irq_pending_q;
    logic        irq_ready_q;
    logic        async_iss_q;
    logic        irq_local_pending;
    logic        mie_zero;
    logic [31:0] irq_cause;
    logic        trap_en;
    logic [31:0] trap_pc;
    logic [31:0] trap_cause;
    logic [31:0] trap_val;
    logic        mret_en;
    logic [31:0] mtvec_out;
    logic [31:0] mepc_out;
    logic [1:0]  retire_count;

    apex_csr #(.HART_ID(HART_ID)) u_csr (
        .clk(clk), .n_rst(n_rst),
        .csr_addr(csr_addr), .csr_legal(csr_legal), .csr_rdata(csr_rdata),
        .csr_we(csr_we), .csr_op(csr_op), .csr_wdata(csr_wdata),
        .fflags_we(fflags_we), .fflags_set(fflags_set), .fp_dirty(fp_dirty),
        .frm_out(frm_csr), .fs_enabled(fs_enabled),
        .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .irq_pending(irq_pending), .irq_local_pending(irq_local_pending), .mie_zero(mie_zero), .irq_cause(irq_cause),
        .trap_en(trap_en), .trap_pc(trap_pc), .trap_cause(trap_cause), .trap_val(trap_val),
        .mret_en(mret_en), .mtvec_out(mtvec_out), .mepc_out(mepc_out),
        .retire_count(retire_count)
    );

    // ---- ID stage (reads head and head+1 of FQ) ----
    wire       id0_v = (fq_count >= 4'd1);
    wire       id1_v = (fq_count >= 4'd2);
    fq_entry_t id0_f, id1_f;
    assign id0_f = fq[fq_head];
    assign id1_f = fq[fq_head + 3'd1];
    wire [31:0] id0_fp_inst = fq[fq_head_fp].inst;
    wire [31:0] id1_fp_inst = fq[fq_head_fp + 3'd1].inst;

    uop_t id0_uop, id1_uop;
    apex_decode u_dec0 (.inst(id0_f.inst), .fs_enabled(fs_enabled), .frm_csr(frm_csr), .uop(id0_uop));
    apex_decode u_dec1 (.inst(id1_f.inst), .fs_enabled(fs_enabled), .frm_csr(frm_csr), .uop(id1_uop));

    function automatic logic is_mem_unit(input unit_t u);
        return (u == UNIT_LOAD) || (u == UNIT_STR) || (u == UNIT_AMO);
    endfunction

    // Dual-issue compatibility check (single D$ port, single FPU, dual ALU).
    // Allows predicted-not-taken conditional branch in slot 0 paired with ALU in slot 1.
    wire id0_is_nt_br = (id0_uop.unit == UNIT_BR) && !id0_uop.is_jalr && (id0_uop.br_op != BR_JAL) && !id0_f.pred_taken;
    wire id0_simple   = (id0_uop.unit inside {UNIT_ALU, UNIT_LOAD, UNIT_STR, UNIT_MUL, UNIT_FPU});
    wire id1_simple   = (id1_uop.unit inside {UNIT_ALU, UNIT_BR, UNIT_LOAD, UNIT_STR, UNIT_FPU});
    wire pair_br_alu  = id0_is_nt_br && (id1_uop.unit == UNIT_ALU);
    wire both_mem     = is_mem_unit(id0_uop.unit) && is_mem_unit(id1_uop.unit);
    wire both_fpu     = (id0_uop.unit == UNIT_FPU) && (id1_uop.unit == UNIT_FPU);
    // Single 3R FP operand bus shared by FPU ops and FP stores.
    wire fpu_and_fstr = ((id0_uop.unit == UNIT_FPU) && id1_uop.mem_fp && (id1_uop.unit == UNIT_STR))
                     || ((id1_uop.unit == UNIT_FPU) && id0_uop.mem_fp && (id0_uop.unit == UNIT_STR));
    // Slot-1 ALU omits CLZ/CTZ/CPOP to save area across tiles.
    wire id1_bitcount = (id1_uop.unit == UNIT_ALU) && (id1_uop.alu_op inside {ALU_CLZ, ALU_CTZ, ALU_CPOP});
    wire raw_int      = id0_uop.writes_rd && (id0_uop.rd != 5'd0) &&
                        ((id1_uop.uses_rs1 && id1_uop.rs1 == id0_uop.rd) ||
                         (id1_uop.uses_rs2 && id1_uop.rs2 == id0_uop.rd));
    wire waw_int      = id0_uop.writes_rd && id1_uop.writes_rd && (id0_uop.rd != 5'd0) && (id0_uop.rd == id1_uop.rd);
    wire raw_fp       = id0_uop.fpu_writes_fd &&
                        ((id1_uop.fpu_uses_fs1 && id1_uop.rs1 == id0_uop.rd) ||
                         (id1_uop.fpu_uses_fs2 && id1_uop.rs2 == id0_uop.rd) ||
                         (id1_uop.fpu_uses_fs3 && id1_uop.rs3 == id0_uop.rd));
    wire waw_fp       = id0_uop.fpu_writes_fd && id1_uop.fpu_writes_fd && (id0_uop.rd == id1_uop.rd);

    wire can_dual = id0_v && id1_v && !id0_f.fault && !id1_f.fault && !id0_uop.illegal && !id1_uop.illegal
                    && ((id0_simple && id1_simple) || pair_br_alu)
                    && !both_mem && !both_fpu && !fpu_and_fstr && !id1_bitcount
                    && !raw_int && !waw_int && !raw_fp && !waw_fp
                    && !id0_f.pred_taken;

    // ---- EX stage registers (Slot 0 = older, Slot 1 = younger) ----
    logic        ex0_valid, ex1_valid;
    logic [31:0] ex0_pc, ex1_pc;
    uop_t        ex0_uop, ex1_uop;
    logic        ex0_fault, ex1_fault;
    logic        ex0_pt, ex1_pt;
    logic [31:0] ex0_ptgt, ex1_ptgt;
    logic [BHT_BITS-1:0] ex0_ghr, ex1_ghr;
    logic [1:0]          ex0_cnt, ex1_cnt;
    logic [31:0] ex0_rs1, ex0_rs2, ex1_rs1, ex1_rs2;
    (* max_fanout = 16 *) logic [2:0] ex0_fwd1_sel, ex0_fwd2_sel, ex1_fwd1_sel, ex1_fwd2_sel;
    logic [63:0] ex_fs1, ex_fs2, ex_fs3;
    logic [4:0]  ex_fs1_r, ex_fs2_r, ex_fs3_r;
    logic [31:0] ex_fp_mask_q; // bitmask of FP regs referenced by EX0/EX1 (cuts fpu_slot->32:1 mux)

    function automatic logic [31:0] uop_fp_mask(input logic v, input uop_t u);
        logic [31:0] m;
        m = 32'd0;
        if (v) begin
            if (u.fpu_uses_fs1)                    m[u.rs1] = 1'b1;
            if (u.fpu_uses_fs2)                    m[u.rs2] = 1'b1;
            if (u.fpu_uses_fs3)                    m[u.rs3] = 1'b1;
            if (u.fpu_writes_fd)                   m[u.rd]  = 1'b1;
            if (u.mem_fp && (u.unit == UNIT_LOAD)) m[u.rd]  = 1'b1;
            if (u.mem_fp && (u.unit == UNIT_STR))  m[u.rs2] = 1'b1;
        end
        return m;
    endfunction

    // ---- MEM stage registers ----
    logic        mem0_valid, mem1_valid;
    logic [31:0] mem0_pc, mem1_pc;
    uop_t        mem0_uop, mem1_uop;
    logic        mem0_exc, mem1_exc;
    logic [31:0] mem0_exc_cause, mem1_exc_cause;
    logic [31:0] mem0_exc_val, mem1_exc_val;
    logic [31:0] mem0_res, mem1_res;
    logic [63:0] mem_fpu_res;
    logic [4:0]  mem_fflags;
    logic        mem_fpu_slot; // 0 = slot 0, 1 = slot 1
    logic [31:0] mem_addr;
    logic        mem_waiting_dc;
    logic        mem_dhi_pending; // 4B-aligned FLD/FSD drains MEM1 before launching high word
    logic        mem_dc_slot;  // 0 = slot 0, 1 = slot 1
    logic [7:0]  mem_mask;     // saved byte mask for MEM1 D$ replay
    logic [63:0] mem_wdata;    // saved write data for MEM1 D$ replay
    logic        mem_dhi_phase;
    logic [31:0] mem_fld_lo;
    logic [31:0] mem_fsd_hi;
    logic        mem_csr_legal;
    logic [31:0] mem_csr_wdata;
    logic        mem_is_wfi;
    logic        mem_is_fencei;
    logic        mem_fencei_phase;
    // Registered branch redirect and predictor update cut EX forwarding/compare off global CE/PC.
    logic        mem_br_redir;
    logic        mem_br_slot;
    logic [31:0] mem_br_target;
    logic        mem_bp_upd_en;
    logic [31:0] mem_bp_upd_pc;
    logic        mem_bp_upd_is_cond;
    logic        mem_bp_upd_is_call;
    logic        mem_bp_upd_is_ret;
    logic        mem_bp_upd_is_uncond;
    logic        mem_bp_upd_taken;
    logic [31:0] mem_bp_upd_target;
    logic [BHT_BITS-1:0] mem_bp_upd_ghr;
    logic [1:0]          mem_bp_upd_cnt;

    // ---- MEM2 stage registers (commit / trap / IRQ / registered D$ hit completion) ----
    logic        m20_valid, m21_valid;
    logic [31:0] m20_pc, m21_pc;
    uop_t        m20_uop, m21_uop;
    logic        m20_exc, m21_exc;
    logic [31:0] m20_exc_cause, m21_exc_cause;
    logic [31:0] m20_exc_val, m21_exc_val;
    logic [31:0] m20_res, m21_res;
    logic [63:0] m2_fpu_res;
    logic [4:0]  m2_fflags;
    logic        m2_fpu_slot;
    logic [31:0] m2_addr;
    logic        m2_waiting_dc;
    logic        m2_dc_slot;
    logic        m2_dhi_phase;
    logic [31:0] m2_fld_lo;
    logic [31:0] m2_fsd_hi;
    logic        m2_csr_legal;
    logic [31:0] m2_csr_wdata;
    logic        m2_is_wfi;
    logic        m2_is_fencei;
    logic        m2_fencei_phase;

    // ---- WB stage registers ----
    logic        wb0_valid, wb1_valid;
    logic        wb0_wrd, wb1_wrd;
    logic [4:0]  wb0_rd, wb1_rd;
    (* max_fanout = 24 *) logic [31:0] wb0_rd_val, wb1_rd_val;
    logic        wb0_wfd, wb1_wfd;
    logic [4:0]  wb0_fd, wb1_fd;
    logic [63:0] wb0_fd_val, wb1_fd_val;
    logic        wb_fflags_we;
    logic [4:0]  wb_fflags;
    logic        wb_fp_dirty;

    // ---- Forwarding in EX via pre-registered 3-bit selects (M11 > M10 > WB1 > WB0 > saved) ----
    // M20/M21 results are captured directly from mem0_res/mem1_res to keep sel_fwd_gpr 5:1.
    localparam logic [2:0] FWD_REG = 3'd0;
    localparam logic [2:0] FWD_WB0 = 3'd1;
    localparam logic [2:0] FWD_WB1 = 3'd2;
    localparam logic [2:0] FWD_M10 = 3'd3;
    localparam logic [2:0] FWD_M11 = 3'd4;

    function automatic logic [2:0] fwd_sel_next(
        input logic [4:0] rs,
        input logic       m10_ok, input logic [4:0] m10_rd,
        input logic       m11_ok, input logic [4:0] m11_rd,
        input logic       m20_ok, input logic [4:0] m20_rd,
        input logic       m21_ok, input logic [4:0] m21_rd,
        input logic       w0_ok,  input logic [4:0] w0_rd,
        input logic       w1_ok,  input logic [4:0] w1_rd
    );
        if (rs == 5'd0)             return FWD_REG;
        if (m11_ok && m11_rd == rs) return FWD_M11;
        if (m10_ok && m10_rd == rs) return FWD_M10;
        if (m21_ok && m21_rd == rs) return FWD_REG;
        if (m20_ok && m20_rd == rs) return FWD_REG;
        if (w1_ok  && w1_rd == rs)  return FWD_WB1;
        if (w0_ok  && w0_rd == rs)  return FWD_WB0;
        return FWD_REG;
    endfunction

    function automatic logic [31:0] sel_fwd_gpr(input logic [2:0] sel, input logic [31:0] saved);
        case (sel)
            FWD_WB0: return wb0_rd_val;
            FWD_WB1: return wb1_rd_val;
            FWD_M10: return mem0_res;
            FWD_M11: return mem1_res;
            default: return saved;
        endcase
    endfunction

    wire mem0_fwd_ok = mem0_valid && !mem0_exc && mem0_uop.writes_rd && (mem0_uop.rd != 5'd0)
                       && (mem0_uop.unit inside {UNIT_ALU, UNIT_BR});
    wire mem1_fwd_ok = mem1_valid && !mem1_exc && mem1_uop.writes_rd && (mem1_uop.rd != 5'd0)
                       && (mem1_uop.unit inside {UNIT_ALU, UNIT_BR});

    logic [31:0] f0_rs1, f0_rs2, f1_rs1, f1_rs2;
    always_comb begin
        f0_rs1 = sel_fwd_gpr(ex0_fwd1_sel, ex0_rs1);
        f0_rs2 = sel_fwd_gpr(ex0_fwd2_sel, ex0_rs2);
        f1_rs1 = sel_fwd_gpr(ex1_fwd1_sel, ex1_rs1);
        f1_rs2 = sel_fwd_gpr(ex1_fwd2_sel, ex1_rs2);
    end

    // ---- Dual ALUs ----
    logic [31:0] alu0_y, alu1_y;
    apex_alu u_alu0 (.op(ex0_uop.alu_op), .a(ex0_uop.use_pc_a ? ex0_pc : f0_rs1),
                     .b(ex0_uop.use_imm_b ? ex0_uop.imm : f0_rs2), .y(alu0_y));
    apex_alu #(.ENABLE_BITCOUNT(1'b0)) u_alu1 (.op(ex1_uop.alu_op), .a(ex1_uop.use_pc_a ? ex1_pc : f1_rs1),
                     .b(ex1_uop.use_imm_b ? ex1_uop.imm : f1_rs2), .y(alu1_y));

    // ---- Branch / jump resolution (Slot 0 or Slot 1; at most one is UNIT_BR) ----
    wire br_slot = ex1_valid && (ex1_uop.unit == UNIT_BR);
    wire [31:0] br_pc_in   = br_slot ? ex1_pc   : ex0_pc;
    uop_t       br_uop_in;
    assign      br_uop_in  = br_slot ? ex1_uop  : ex0_uop;
    wire [31:0] br_rs1_in  = br_slot ? f1_rs1   : f0_rs1;
    wire [31:0] br_rs2_in  = br_slot ? f1_rs2   : f0_rs2;
    wire        br_pt_in   = br_slot ? ex1_pt   : ex0_pt;
    wire [31:0] br_ptgt_in = br_slot ? ex1_ptgt : ex0_ptgt;
    wire [BHT_BITS-1:0] br_ghr_in = br_slot ? ex1_ghr : ex0_ghr;
    wire [1:0]          br_cnt_in = br_slot ? ex1_cnt : ex0_cnt;
    wire        br_valid_in = br_slot ? (ex1_valid && !ex1_fault && !ex1_uop.illegal)
                                      : (ex0_valid && !ex0_fault && !ex0_uop.illegal && ex0_uop.unit == UNIT_BR);

    logic        br_taken;
    logic [31:0] br_target;
    always_comb begin
        br_taken  = 1'b0;
        br_target = br_uop_in.is_jalr ? ((br_rs1_in + br_uop_in.imm) & 32'hFFFF_FFFE) : (br_pc_in + br_uop_in.imm);
        case (br_uop_in.br_op)
            BR_EQ:  br_taken = (br_rs1_in == br_rs2_in);
            BR_NE:  br_taken = (br_rs1_in != br_rs2_in);
            BR_LT:  br_taken = ($signed(br_rs1_in) < $signed(br_rs2_in));
            BR_GE:  br_taken = ($signed(br_rs1_in) >= $signed(br_rs2_in));
            BR_LTU: br_taken = (br_rs1_in < br_rs2_in);
            BR_GEU: br_taken = (br_rs1_in >= br_rs2_in);
            BR_JAL: br_taken = 1'b1;
            default: br_taken = 1'b0;
        endcase
    end

    wire br_mispred = br_valid_in && ((br_taken != br_pt_in) || (br_taken && (br_target != br_ptgt_in)));
    wire br_link_rd  = (br_uop_in.rd == 5'd1) || (br_uop_in.rd == 5'd5);
    wire br_link_rs1 = (br_uop_in.rs1 == 5'd1) || (br_uop_in.rs1 == 5'd5);
    wire br_is_call  = (br_uop_in.br_op == BR_JAL) && br_link_rd;
    wire br_is_ret   = br_uop_in.is_jalr && !br_link_rd && br_link_rs1 && (br_uop_in.imm == 32'd0);

    // ---- Forwarding in EX for shared 3R FPR bus (WB1 > WB0 > saved, plus async completions) ----
    logic [63:0] fwd_fs1, fwd_fs2, fwd_fs3;
    always_comb begin
        fwd_fs1 = ex_fs1;
        fwd_fs2 = ex_fs2;
        fwd_fs3 = ex_fs3;

        if (wb0_valid && wb0_wfd && wb0_fd == ex_fs1_r) fwd_fs1 = wb0_fd_val;
        if (wb1_valid && wb1_wfd && wb1_fd == ex_fs1_r) fwd_fs1 = wb1_fd_val;
        if (fpu_fast_valid && !fpu_fast_to_gpr && fpu_fast_rd == ex_fs1_r) fwd_fs1 = fpu_fast_fpu_res;
        if (fma_s_valid && fma_s_rd == ex_fs1_r)        fwd_fs1 = fma_s_res;
        if (fma_d_valid && fma_d_rd == ex_fs1_r)        fwd_fs1 = fma_d_res;
        if (fdiv_s_done && fdiv_s_rd == ex_fs1_r)       fwd_fs1 = fdiv_s_res;
        if (fdiv_d_done && fdiv_d_rd == ex_fs1_r)       fwd_fs1 = fdiv_d_res;

        if (wb0_valid && wb0_wfd && wb0_fd == ex_fs2_r) fwd_fs2 = wb0_fd_val;
        if (wb1_valid && wb1_wfd && wb1_fd == ex_fs2_r) fwd_fs2 = wb1_fd_val;
        if (fpu_fast_valid && !fpu_fast_to_gpr && fpu_fast_rd == ex_fs2_r) fwd_fs2 = fpu_fast_fpu_res;
        if (fma_s_valid && fma_s_rd == ex_fs2_r)        fwd_fs2 = fma_s_res;
        if (fma_d_valid && fma_d_rd == ex_fs2_r)        fwd_fs2 = fma_d_res;
        if (fdiv_s_done && fdiv_s_rd == ex_fs2_r)       fwd_fs2 = fdiv_s_res;
        if (fdiv_d_done && fdiv_d_rd == ex_fs2_r)       fwd_fs2 = fdiv_d_res;

        if (wb0_valid && wb0_wfd && wb0_fd == ex_fs3_r) fwd_fs3 = wb0_fd_val;
        if (wb1_valid && wb1_wfd && wb1_fd == ex_fs3_r) fwd_fs3 = wb1_fd_val;
        if (fpu_fast_valid && !fpu_fast_to_gpr && fpu_fast_rd == ex_fs3_r) fwd_fs3 = fpu_fast_fpu_res;
        if (fma_s_valid && fma_s_rd == ex_fs3_r)        fwd_fs3 = fma_s_res;
        if (fma_d_valid && fma_d_rd == ex_fs3_r)        fwd_fs3 = fma_d_res;
        if (fdiv_s_done && fdiv_s_rd == ex_fs3_r)       fwd_fs3 = fdiv_s_res;
        if (fdiv_d_done && fdiv_d_rd == ex_fs3_r)       fwd_fs3 = fdiv_d_res;
    end

    // ---- Shared MEM port mux (Slot 0 or Slot 1) ----
    wire        mem_slot = ex1_valid && is_mem_unit(ex1_uop.unit);
    uop_t       m_uop;
    assign      m_uop    = mem_slot ? ex1_uop  : ex0_uop;
    wire [31:0] m_rs1    = mem_slot ? f1_rs1   : f0_rs1;
    wire [31:0] m_rs2    = mem_slot ? f1_rs2   : f0_rs2;
    wire [63:0] m_fs2    = fwd_fs2;
    wire        m_valid  = mem_slot ? (ex1_valid && !ex1_fault && !ex1_uop.illegal)
                                    : (ex0_valid && !ex0_fault && !ex0_uop.illegal && is_mem_unit(ex0_uop.unit));
    wire [31:0] eff_addr = m_rs1 + ((m_uop.unit == UNIT_AMO) ? 32'd0 : m_uop.imm);

    logic addr_misaligned;
    always_comb begin
        addr_misaligned = 1'b0;
        if (m_uop.unit == UNIT_AMO) begin
            addr_misaligned = (eff_addr[1:0] != 2'b00);
        end
        else if (m_uop.unit inside {UNIT_LOAD, UNIT_STR}) begin
            case (m_uop.mem_size)
                MEM_HALF, MEM_UHALF: addr_misaligned = eff_addr[0];
                MEM_WORD, MEM_DOUBLE: addr_misaligned = (eff_addr[1:0] != 2'b00);
                default: addr_misaligned = 1'b0;
            endcase
        end
    end

    logic [7:0]  ex_store_mask;
    logic [63:0] ex_store_data;
    always_comb begin
        ex_store_mask = 8'h00;
        ex_store_data = 64'd0;
        if (m_uop.unit == UNIT_AMO) begin
            ex_store_mask = eff_addr[2] ? 8'hF0 : 8'h0F;
            ex_store_data = {m_rs2, m_rs2};
        end
        else if (m_uop.mem_fp && m_uop.mem_size == MEM_DOUBLE) begin
            if (eff_addr[2]) begin
                ex_store_mask = 8'hF0;
                ex_store_data = {m_fs2[31:0], m_fs2[31:0]};
            end
            else begin
                ex_store_mask = 8'hFF;
                ex_store_data = m_fs2;
            end
        end
        else if (m_uop.mem_fp) begin
            ex_store_mask = eff_addr[2] ? 8'hF0 : 8'h0F;
            ex_store_data = {m_fs2[31:0], m_fs2[31:0]};
        end
        else begin
            case (m_uop.mem_size)
                MEM_BYTE: begin ex_store_mask = 8'h01 << eff_addr[2:0]; ex_store_data = {8{m_rs2[7:0]}}; end
                MEM_HALF: begin ex_store_mask = 8'h03 << {eff_addr[2:1], 1'b0}; ex_store_data = {4{m_rs2[15:0]}}; end
                default:  begin ex_store_mask = eff_addr[2] ? 8'hF0 : 8'h0F; ex_store_data = {m_rs2, m_rs2}; end
            endcase
        end
    end

    // ---- Shared FPU mux (Slot 0 or Slot 1) ----
    wire        fpu_slot = ex1_valid && (ex1_uop.unit == UNIT_FPU);
    uop_t       fp_uop;
    assign      fp_uop   = fpu_slot ? ex1_uop : ex0_uop;
    wire [63:0] fp_fs1   = fwd_fs1;
    wire [63:0] fp_fs2   = fwd_fs2;
    wire [63:0] fp_fs3   = fwd_fs3;
    wire [31:0] fp_rs1   = fpu_slot ? f1_rs1  : f0_rs1;
    wire        fp_valid = fpu_slot ? (ex1_valid && !ex1_fault && !ex1_uop.illegal)
                                    : (ex0_valid && !ex0_fault && !ex0_uop.illegal && ex0_uop.unit == UNIT_FPU);

    logic        mul_issue, div_issue, fpu_issue;
    logic        mul_valid_out, div_busy, div_done;
    logic [31:0] mul_res_out, div_res_out;
    logic [4:0]  mul_rd_out, div_rd_out;
    logic        fpu_fast_busy, fpu_fast_valid, fpu_fast_to_gpr;
    logic [31:0] fpu_fast_gpr_res;
    logic [63:0] fpu_fast_fpu_res;
    logic [4:0]  fpu_fast_fflags;
    logic [4:0]  fpu_fast_rd;
    logic        fma_s_valid, fma_d_valid, fma_s_in_busy, fdiv_s_busy, fdiv_s_done, fdiv_d_busy, fdiv_d_done, fdiv_d_cvt_busy;
    logic [63:0] fma_s_res, fma_d_res, fdiv_s_res, fdiv_d_res;
    logic [4:0]  fma_s_fflags, fma_d_fflags, fdiv_s_fflags, fdiv_d_fflags;
    logic [4:0]  fma_s_rd, fma_d_rd, fdiv_s_rd, fdiv_d_rd;

    logic trap_redirect, mret_redirect, fencei_redirect, ex_redirect, any_redirect;
    logic [31:0] redirect_pc;
    wire fpu_flush = trap_redirect || mret_redirect;

    apex_muldiv u_muldiv (
        .clk(clk), .n_rst(n_rst), .flush(fpu_flush),
        .mul_valid_in(mul_issue), .mul_op_in(ex0_uop.mul_op), .mul_a(f0_rs1), .mul_b(f0_rs2), .mul_rd_in(ex0_uop.rd),
        .mul_valid_out(mul_valid_out), .mul_res_out(mul_res_out), .mul_rd_out(mul_rd_out),
        .div_start(div_issue), .div_op_in(ex0_uop.div_op), .div_a(f0_rs1), .div_b(f0_rs2), .div_rd_in(ex0_uop.rd),
        .div_busy(div_busy), .div_done(div_done), .div_res_out(div_res_out), .div_rd_out(div_rd_out)
    );

    apex_fpu u_fpu (
        .clk(clk), .n_rst(n_rst), .flush(fpu_flush),
        .issue_valid(fpu_issue), .op(fp_uop.fpu_op), .is_double(fp_uop.fpu_double),
        .rm(fp_uop.fpu_rm), .rd(fp_uop.rd),
        .fs1(fp_fs1), .fs2(fp_fs2), .fs3(fp_fs3), .rs1(fp_rs1),
        .fast_busy(fpu_fast_busy), .fast_valid(fpu_fast_valid), .fast_to_gpr(fpu_fast_to_gpr),
        .fast_gpr_res(fpu_fast_gpr_res), .fast_fpu_res(fpu_fast_fpu_res), .fast_fflags(fpu_fast_fflags), .fast_rd(fpu_fast_rd),
        .fma_s_valid(fma_s_valid), .fma_s_res(fma_s_res), .fma_s_fflags(fma_s_fflags), .fma_s_rd(fma_s_rd), .fma_s_in_busy(fma_s_in_busy),
        .fma_d_valid(fma_d_valid), .fma_d_res(fma_d_res), .fma_d_fflags(fma_d_fflags), .fma_d_rd(fma_d_rd),
        .div_s_busy(fdiv_s_busy), .div_s_done(fdiv_s_done), .div_s_res(fdiv_s_res), .div_s_fflags(fdiv_s_fflags), .div_s_rd(fdiv_s_rd),
        .div_d_busy(fdiv_d_busy), .div_d_done(fdiv_d_done), .div_d_cvt_busy(fdiv_d_cvt_busy), .div_d_res(fdiv_d_res), .div_d_fflags(fdiv_d_fflags), .div_d_rd(fdiv_d_rd)
    );

    logic mul_pending, div_pending, fgpr_pending;
    logic [4:0] mul_pend_rd, div_pend_rd, fgpr_pend_rd;
    wire fpu_fast_gpr_done  = fpu_fast_valid && fpu_fast_to_gpr;
    wire fpu_fast_fpr_done  = fpu_fast_valid && !fpu_fast_to_gpr;
    wire any_fp_async_busy  = (fp_busy != 32'd0) || fpu_fast_busy || fdiv_s_busy || fdiv_d_busy || fma_s_valid || fma_d_valid;
    wire any_int_async_busy = mul_pending || div_pending || fgpr_pending || mul_valid_out || div_done || fpu_fast_gpr_done;

    // ---- Load data extraction (MEM2 stage) ----
    uop_t mem_dc_uop;
    assign mem_dc_uop = mem_dc_slot ? mem1_uop : mem0_uop;
    uop_t m2_dc_uop;
    assign m2_dc_uop  = m2_dc_slot ? m21_uop : m20_uop;
    wire [63:0] shifted_rdata = dc_resp_rdata >> {m2_addr[2:0], 3'b000};
    wire [31:0] rdata_word    = m2_addr[2] ? dc_resp_rdata[63:32] : dc_resp_rdata[31:0];
    logic [31:0] load_int_val;
    logic [63:0] load_fp_val;
    always_comb begin
        load_int_val = rdata_word;
        case (m2_dc_uop.mem_size)
            MEM_BYTE:  load_int_val = {{24{shifted_rdata[7]}}, shifted_rdata[7:0]};
            MEM_UBYTE: load_int_val = {24'd0, shifted_rdata[7:0]};
            MEM_HALF:  load_int_val = {{16{shifted_rdata[15]}}, shifted_rdata[15:0]};
            MEM_UHALF: load_int_val = {16'd0, shifted_rdata[15:0]};
            default:   load_int_val = rdata_word;
        endcase
        load_fp_val = (m2_dc_uop.mem_size == MEM_DOUBLE)
                    ? (m2_addr[2] ? {dc_resp_rdata[31:0], m2_fld_lo} : dc_resp_rdata)
                    : box_s(rdata_word);
    end

    // ---- Stalls ----
    wire m2_dcache_active   = m2_waiting_dc && (m2_dc_slot ? (m21_valid && !m21_exc) : (m20_valid && !m20_exc));
    wire m2_dc_fault        = m2_dcache_active && dc_resp_done && dc_resp_error;
    wire m2_dhi_need_launch = m2_dcache_active && dc_resp_done && !dc_resp_error
                              && m2_dc_uop.mem_size == MEM_DOUBLE && m2_addr[2] && !m2_dhi_phase;
    wire m2_wfi_hold        = m20_valid && !m20_exc && m2_is_wfi && !irq_local_pending;
    // Keep stalling until phase 1 (ic_inv_done) completes; dc_clean_done only advances phase 0->1.
    wire m2_fencei_hold     = m20_valid && !m20_exc && m2_is_fencei
                              && (!m2_fencei_phase || !ic_inv_done);
    wire mem2_stall         = (m2_dcache_active && !dc_resp_done) || m2_dhi_need_launch || m2_dc_fault || m2_wfi_hold || m2_fencei_hold;

    // ---- Exceptions / Interrupts / Redirects ----
    // Pre-registered irq_fire_ok isolates fp_busy/any_fp_async_busy from mret_redirect/mem1_reissue/ex_stall.
    wire irq_fire_ok    = irq_ready_q && !async_iss_q && irq_pending_q;
    wire m20_take_exc   = m20_valid && !mem2_stall && m20_exc;
    wire m21_take_exc   = !m20_take_exc && m21_valid && !mem2_stall && m21_exc;
    wire m2_irq_here    = m20_valid && !mem2_stall && !m20_take_exc && !m2_waiting_dc && !m2_is_wfi && !m2_is_fencei
                          && !(m20_uop.unit == UNIT_SYS && (m20_uop.sys_op inside {SYS_MRET, SYS_CSR}))
                          && !(m21_valid && m21_uop.unit == UNIT_SYS)
                          && !mem_waiting_dc
                          && irq_fire_ok;
    wire ex_irq_here    = !m20_valid && !m21_valid && !mem0_valid && !mem1_valid
                          && ex0_valid && !ex0_fault && !ex0_uop.illegal
                          && !(ex0_uop.unit == UNIT_SYS && (ex0_uop.sys_op inside {SYS_MRET, SYS_CSR, SYS_WFI}))
                          && irq_fire_ok;
    wire mem_take_irq   = m2_irq_here || ex_irq_here;

    assign trap_en    = m20_take_exc || m21_take_exc || mem_take_irq;
    assign trap_pc    = m20_take_exc ? m20_pc : (m21_take_exc ? m21_pc : (m2_irq_here ? m20_pc : ex0_pc));
    assign trap_cause = m20_take_exc ? m20_exc_cause
                      : m21_take_exc ? m21_exc_cause
                      : irq_cause;
    assign trap_val   = m20_take_exc ? m20_exc_val
                      : m21_take_exc ? m21_exc_val
                      : 32'd0;
    assign mret_en    = m20_valid && !mem2_stall && !m20_take_exc && !m2_irq_here
                        && (m20_uop.unit == UNIT_SYS) && (m20_uop.sys_op == SYS_MRET);

    assign trap_redirect   = trap_en;
    assign mret_redirect   = mret_en;
    assign fencei_redirect = m20_valid && !m20_exc && m2_is_fencei && m2_fencei_phase && ic_inv_done;

    wire pipe_kill    = trap_redirect || mret_redirect || fencei_redirect;
    wire mem1_reissue = mem_waiting_dc && (mem_dc_slot ? (mem1_valid && !mem1_exc) : (mem0_valid && !mem0_exc))
                        && !dc_req_taken_q && !mem2_stall && !pipe_kill;
    wire ex_mem1_dhi_haz  = mem_waiting_dc && mem_dhi_pending && (mem_dc_slot ? (mem1_valid && !mem1_exc) : (mem0_valid && !mem0_exc));
    wire ex_mem1_exc_haz  = (mem0_valid && mem0_exc) || (mem1_valid && mem1_exc);
    wire ex_irq_mem_block = irq_fire_ok && m_valid;

    function automatic logic int_haz(input logic v, input uop_t u, input logic [4:0] prod, input logic prod_valid);
        return v && prod_valid && (prod != 5'd0) &&
               ((u.uses_rs1 && u.rs1 == prod) || (u.uses_rs2 && u.rs2 == prod));
    endfunction

    function automatic logic int_haz_rw(input logic v, input uop_t u, input logic [4:0] prod, input logic prod_valid);
        return v && prod_valid && (prod != 5'd0) &&
               ((u.uses_rs1 && u.rs1 == prod) || (u.uses_rs2 && u.rs2 == prod) || (u.writes_rd && u.rd == prod));
    endfunction

    wire m10_slow = mem0_valid && !mem0_exc && mem0_uop.writes_rd && (mem0_uop.rd != 5'd0)
                    && (mem0_uop.unit inside {UNIT_LOAD, UNIT_AMO, UNIT_SYS});
    wire m11_slow = mem1_valid && !mem1_exc && mem1_uop.writes_rd && (mem1_uop.rd != 5'd0)
                    && (mem1_uop.unit inside {UNIT_LOAD, UNIT_AMO, UNIT_SYS});
    wire m20_slow = m20_valid && !m20_exc && m20_uop.writes_rd && (m20_uop.rd != 5'd0)
                    && (m20_uop.unit inside {UNIT_LOAD, UNIT_AMO, UNIT_SYS});
    wire m21_slow = m21_valid && !m21_exc && m21_uop.writes_rd && (m21_uop.rd != 5'd0)
                    && (m21_uop.unit inside {UNIT_LOAD, UNIT_AMO, UNIT_SYS});

    wire ex_mem_int_haz = int_haz(ex0_valid, ex0_uop, mem0_uop.rd, m10_slow)
                        || int_haz(ex0_valid, ex0_uop, mem1_uop.rd, m11_slow)
                        || int_haz(ex0_valid, ex0_uop, m20_uop.rd, m20_slow)
                        || int_haz(ex0_valid, ex0_uop, m21_uop.rd, m21_slow)
                        || int_haz(ex1_valid, ex1_uop, mem0_uop.rd, m10_slow)
                        || int_haz(ex1_valid, ex1_uop, mem1_uop.rd, m11_slow)
                        || int_haz(ex1_valid, ex1_uop, m20_uop.rd, m20_slow)
                        || int_haz(ex1_valid, ex1_uop, m21_uop.rd, m21_slow);

    wire m10_any_rd = mem0_valid && !mem0_exc && mem0_uop.writes_rd && (mem0_uop.rd != 5'd0);
    wire m11_any_rd = mem1_valid && !mem1_exc && mem1_uop.writes_rd && (mem1_uop.rd != 5'd0);
    wire m20_any_rd = m20_valid && !m20_exc && m20_uop.writes_rd && (m20_uop.rd != 5'd0);
    wire m21_any_rd = m21_valid && !m21_exc && m21_uop.writes_rd && (m21_uop.rd != 5'd0);

    // Block async GPR writers (MUL/DIV/fast-FPU-to-GPR) behind any older writer to the same rd
    // in MEM1 or MEM2 so the faster async port cannot be overwritten by the older WB.
    wire ex_md_waw_mem = (ex0_valid && (ex0_uop.unit inside {UNIT_MUL, UNIT_DIV}) && ex0_uop.writes_rd && (ex0_uop.rd != 5'd0)
                          && ((m10_any_rd && mem0_uop.rd == ex0_uop.rd) || (m11_any_rd && mem1_uop.rd == ex0_uop.rd)
                           || (m20_any_rd && m20_uop.rd == ex0_uop.rd)  || (m21_any_rd && m21_uop.rd == ex0_uop.rd)))
                       || (fp_valid && fp_uop.writes_rd && (fp_uop.rd != 5'd0)
                          && ((m10_any_rd && mem0_uop.rd == fp_uop.rd) || (m11_any_rd && mem1_uop.rd == fp_uop.rd)
                           || (m20_any_rd && m20_uop.rd == fp_uop.rd)  || (m21_any_rd && m21_uop.rd == fp_uop.rd)));

    // Block RAW and WAW against in-flight async MUL/DIV/fast-FPU-to-GPR so younger writes cannot be clobbered.
    wire ex_md_haz = (mul_pending && (int_haz_rw(ex0_valid, ex0_uop, mul_pend_rd, 1'b1) || int_haz_rw(ex1_valid, ex1_uop, mul_pend_rd, 1'b1)))
                   || (div_pending && (int_haz_rw(ex0_valid, ex0_uop, div_pend_rd, 1'b1) || int_haz_rw(ex1_valid, ex1_uop, div_pend_rd, 1'b1)))
                   || (fgpr_pending && (int_haz_rw(ex0_valid, ex0_uop, fgpr_pend_rd, 1'b1) || int_haz_rw(ex1_valid, ex1_uop, fgpr_pend_rd, 1'b1)))
                   || (fgpr_pending && fp_valid && fp_uop.writes_rd)
                   || ex_md_waw_mem;

    wire ex_md_struct = ex0_valid && (ex0_uop.unit inside {UNIT_MUL, UNIT_DIV}) && (mul_pending || div_pending || div_busy || mul_valid_out || div_done);

    wire ex_fp_busy_haz = |(ex_fp_mask_q & fp_busy);
    // Stall FCVT.S.D and FCVT.W/WU.* while single-precision div/sqrt is active (shared fcvt.s.d + rsh54).
    wire ex_fdiv_struct = fp_valid && (((fp_uop.fpu_op inside {FOP_FDIV, FOP_FSQRT}) && fdiv_d_busy)
                                    || ((fp_uop.fpu_op inside {FOP_FCVT_S_D, FOP_FCVT_W_F, FOP_FCVT_WU_F}) && fdiv_d_cvt_busy)
                                    || (fp_uop.fpu_double && (fp_uop.fpu_op inside {FOP_FMADD, FOP_FMSUB, FOP_FNMSUB, FOP_FNMADD, FOP_FADD, FOP_FSUB, FOP_FMUL}) && fma_s_in_busy));

    wire m10_fp_pend = mem0_valid && !mem0_exc && mem0_uop.fpu_writes_fd;
    wire m11_fp_pend = mem1_valid && !mem1_exc && mem1_uop.fpu_writes_fd;
    wire m20_fp_pend = m20_valid && !m20_exc && m20_uop.fpu_writes_fd;
    wire m21_fp_pend = m21_valid && !m21_exc && m21_uop.fpu_writes_fd;
    wire ex_mem_fp_haz =
        (m10_fp_pend && (
            (fp_valid && ((fp_uop.fpu_uses_fs1 && fp_uop.rs1 == mem0_uop.rd)
                       || (fp_uop.fpu_uses_fs2 && fp_uop.rs2 == mem0_uop.rd)
                       || (fp_uop.fpu_uses_fs3 && fp_uop.rs3 == mem0_uop.rd)
                       || (fp_uop.fpu_writes_fd && fp_uop.rd == mem0_uop.rd)))
            || (m_valid && m_uop.mem_fp && m_uop.unit == UNIT_STR && m_uop.rs2 == mem0_uop.rd)))
        || (m11_fp_pend && (
            (fp_valid && ((fp_uop.fpu_uses_fs1 && fp_uop.rs1 == mem1_uop.rd)
                       || (fp_uop.fpu_uses_fs2 && fp_uop.rs2 == mem1_uop.rd)
                       || (fp_uop.fpu_uses_fs3 && fp_uop.rs3 == mem1_uop.rd)
                       || (fp_uop.fpu_writes_fd && fp_uop.rd == mem1_uop.rd)))
            || (m_valid && m_uop.mem_fp && m_uop.unit == UNIT_STR && m_uop.rs2 == mem1_uop.rd)))
        || (m20_fp_pend && (
            (fp_valid && ((fp_uop.fpu_uses_fs1 && fp_uop.rs1 == m20_uop.rd)
                       || (fp_uop.fpu_uses_fs2 && fp_uop.rs2 == m20_uop.rd)
                       || (fp_uop.fpu_uses_fs3 && fp_uop.rs3 == m20_uop.rd)
                       || (fp_uop.fpu_writes_fd && fp_uop.rd == m20_uop.rd)))
            || (m_valid && m_uop.mem_fp && m_uop.unit == UNIT_STR && m_uop.rs2 == m20_uop.rd)))
        || (m21_fp_pend && (
            (fp_valid && ((fp_uop.fpu_uses_fs1 && fp_uop.rs1 == m21_uop.rd)
                       || (fp_uop.fpu_uses_fs2 && fp_uop.rs2 == m21_uop.rd)
                       || (fp_uop.fpu_uses_fs3 && fp_uop.rs3 == m21_uop.rd)
                       || (fp_uop.fpu_writes_fd && fp_uop.rd == m21_uop.rd)))
            || (m_valid && m_uop.mem_fp && m_uop.unit == UNIT_STR && m_uop.rs2 == m21_uop.rd)));

    wire ex_sys_drain   = ex0_valid && (ex0_uop.unit == UNIT_SYS || ex0_uop.illegal || ex0_fault) && (any_fp_async_busy || any_int_async_busy);
    wire ex_mem_sys_haz = (mem0_valid && (mem0_uop.unit == UNIT_SYS))
                       || (m20_valid && (m20_uop.unit == UNIT_SYS));

    (* max_fanout = 24 *) logic ex_stall_int;
    assign ex_stall_int = mem2_stall || mem1_reissue || ex_mem1_dhi_haz || ex_mem1_exc_haz
                          || ex_mem_sys_haz || ex_irq_mem_block
                          || ((ex0_valid || ex1_valid) && (
        ex_mem_int_haz || ex_md_haz || ex_md_struct ||
        ex_fp_busy_haz || ex_fdiv_struct || ex_mem_fp_haz || ex_sys_drain
    ));
    wire ex_stall = ex_stall_int;
    wire id_stall = ex_stall_int;

    wire ex_advances = (ex0_valid || ex1_valid) && !ex_stall;
    assign ex_redirect = !mem2_stall && !pipe_kill && mem_br_redir;
    assign any_redirect = pipe_kill || ex_redirect;
    assign redirect_pc  = trap_redirect   ? mtvec_out :
                          mret_redirect   ? mepc_out :
                          fencei_redirect ? (m20_pc + 32'd4) :
                                            mem_br_target;

    // Branch predictor update (registered from EX)
    assign bp_upd_en        = mem_bp_upd_en && !mem2_stall && !pipe_kill;
    assign bp_upd_pc        = mem_bp_upd_pc;
    assign bp_upd_is_cond   = mem_bp_upd_is_cond;
    assign bp_upd_is_call   = mem_bp_upd_is_call;
    assign bp_upd_is_ret    = mem_bp_upd_is_ret;
    assign bp_upd_is_uncond = mem_bp_upd_is_uncond;
    assign bp_upd_taken     = mem_bp_upd_taken;
    assign bp_upd_target    = mem_bp_upd_target;
    assign bp_upd_ghr       = mem_bp_upd_ghr;
    assign bp_upd_cnt       = mem_bp_upd_cnt;

    // Issue async units; kill wrong-path EX on registered mem_br_redir or MEM2 traps.
    assign mul_issue = ex_advances && ex0_valid && !ex0_fault && !ex0_uop.illegal && (ex0_uop.unit == UNIT_MUL) && !any_redirect;
    assign div_issue = ex_advances && ex0_valid && !ex0_fault && !ex0_uop.illegal && (ex0_uop.unit == UNIT_DIV) && !any_redirect;
    assign fpu_issue = ex_advances && fp_valid && !any_redirect;

    // D-cache request outputs: MEM2 high word > MEM1 replay > EX new launch
    wire ex_mem_op   = ex_advances && m_valid && !addr_misaligned && !any_redirect;
    assign dc_req_valid  = m2_dhi_need_launch || mem1_reissue || ex_mem_op;
    assign dc_req_write  = m2_dhi_need_launch ? (m2_dc_uop.unit == UNIT_STR) : mem1_reissue ? (mem_dc_uop.unit == UNIT_STR) : (m_uop.unit == UNIT_STR);
    assign dc_req_addr   = m2_dhi_need_launch ? (m2_addr + 32'd4) : mem1_reissue ? mem_addr : eff_addr;
    assign dc_req_mask   = m2_dhi_need_launch ? 8'h0F : mem1_reissue ? mem_mask : ex_store_mask;
    assign dc_req_wdata  = m2_dhi_need_launch ? {m2_fsd_hi, m2_fsd_hi} : mem1_reissue ? mem_wdata : ex_store_data;
    assign dc_req_is_amo = m2_dhi_need_launch ? 1'b0 : mem1_reissue ? (mem_dc_uop.unit == UNIT_AMO) : (m_uop.unit == UNIT_AMO);
    assign dc_req_amo_op = mem1_reissue ? mem_dc_uop.amo_op : m_uop.amo_op;
    assign dc_req_clean  = m20_valid && !m20_exc && m2_is_fencei && !m2_fencei_phase;
    logic        verification_halted;
    logic        halt_cleaned;
`ifndef SYNTHESIS
    bit finish_on_wfi;
    initial finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            verification_halted <= 1'b0;
            halt_cleaned        <= 1'b0;
        end
        else begin
            if (finish_on_wfi && m20_valid && !m20_exc && m2_is_wfi && mie_zero) begin
                verification_halted <= 1'b1;
            end
            if (verification_halted && dc_clean_done) begin
                halt_cleaned <= 1'b1;
            end
        end
    end
`else
    assign verification_halted = 1'b0;
    assign halt_cleaned        = 1'b0;
`endif

    assign dc_req_halt   = verification_halted && !halt_cleaned;
    assign ic_inv_req    = m20_valid && !m20_exc && m2_is_fencei && m2_fencei_phase;

    // CSR signals: MEM2 commit owns csr_addr over a stalled younger EX0 SYS op.
    assign csr_addr  = (m20_valid && (m20_uop.unit == UNIT_SYS) && (m20_uop.sys_op == SYS_CSR))
                       ? m20_uop.csr_addr : ex0_uop.csr_addr;
    wire   m2_is_csr = m20_valid && !mem2_stall && !m20_take_exc && !m2_irq_here
                       && (m20_uop.unit == UNIT_SYS) && (m20_uop.sys_op == SYS_CSR);
    assign csr_we    = m2_is_csr && m2_csr_legal && ((m20_uop.csr_op == CSR_RW) || (m20_uop.rs1 != 5'd0));
    assign csr_op    = m20_uop.csr_op;
    assign csr_wdata = m2_csr_wdata;

    // Retire count
    wire commit0 = m20_valid && !mem2_stall && !m20_take_exc && !m2_irq_here;
    wire commit1 = m21_valid && !mem2_stall && !m20_take_exc && !m21_take_exc && !m2_irq_here;
    assign retire_count = {1'b0, commit0} + {1'b0, commit1};

    // FP flags
    assign fflags_we  = (wb_fflags_we && (wb0_valid || wb1_valid))
                      || fpu_fast_valid || fma_s_valid || fma_d_valid || fdiv_s_done || fdiv_d_done;
    assign fflags_set = (wb_fflags_we ? wb_fflags : 5'd0)
                      | (fpu_fast_valid ? fpu_fast_fflags : 5'd0)
                      | (fma_s_valid ? fma_s_fflags : 5'd0)
                      | (fma_d_valid ? fma_d_fflags : 5'd0)
                      | (fdiv_s_done ? fdiv_s_fflags : 5'd0)
                      | (fdiv_d_done ? fdiv_d_fflags : 5'd0);
    assign fp_dirty   = wb0_wfd || wb1_wfd || wb_fp_dirty
                      || fpu_fast_fpr_done || fma_s_valid || fma_d_valid || fdiv_s_done || fdiv_d_done;

    assign halted  = verification_halted;
    assign flushed = verification_halted && halt_cleaned;

    // ---- Fetch engine into 8-entry FQ ----
    // Decoupled IF1: ic_req_en/ic_req_pc never read any_redirect, br_taken, ex_stall,
    // mem_stall, or u_dcache. On redirect, pc_f1 captures redirect_pc and launches
    // on the very next cycle while ic_drop_q drops the 1 stale wrong-path IF2 response.
    logic        ic_drop_q;
    wire if2_miss     = ic_resp_valid && !ic_resp_hit && !ic_resp_fault;
    wire if2_ok       = ic_resp_valid && (ic_resp_hit || ic_resp_fault);
    wire fq_has_space = (fq_count <= 4'd4); // room for 2 in IF2 + 2 in IF1!
    wire if2_take0    = if2_ok && !ic_drop_q && fq_has_space && !ic_resp_fault && bp_pred_taken && !bp_pred_slot && !ic_resp_pc[2];
    wire if2_take1    = if2_ok && !ic_drop_q && fq_has_space && !ic_resp_fault && bp_pred_taken && (bp_pred_slot || ic_resp_pc[2]);
    wire if2_pred_jmp = if2_take0 || if2_take1;
    wire if2_push_two = if2_ok && !ic_resp_pc[2] && !if2_take0;
    wire if2_push_en  = if2_ok && !ic_drop_q && fq_has_space;
    // Speculative FQ slot write omits ic_resp_hit so tag_ram never drives fq_reg/CE;
    // fq_tail and fq_count stay gated by if2_push_en so misses are discarded.
    wire fq_spec_wr   = ic_resp_valid && !ic_drop_q && fq_has_space;
    wire spec_take0   = !ic_resp_fault && bp_pred_taken && !bp_pred_slot && !ic_resp_pc[2];
    wire spec_take1   = !ic_resp_fault && bp_pred_taken && (bp_pred_slot || ic_resp_pc[2]);
    wire [1:0] fq_push_cnt = if2_push_en ? (if2_push_two ? 2'd2 : 2'd1) : 2'd0;
    wire [1:0] fq_pop_cnt  = (!id_stall && !any_redirect && id0_v) ? (can_dual ? 2'd2 : 2'd1) : 2'd0;

    // Track if an IF1 request was just sent and is currently in flight in IF2.
    logic if_inflight;
    wire  if1_can_issue = fq_has_space && ic_ready && !if2_miss && !ic_inv_req;

    logic if2_drop_next;
    assign ic_req_en = if2_pred_jmp ? ic_ready : if1_can_issue;
    assign ic_req_pc = if2_pred_jmp ? bp_pred_target : pc_f1;

    // ---- Register file writes ----
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 0; i < 32; i++) begin
                gpr[i] <= 32'd0;
                fpr[i] <= 64'd0;
            end
            fp_busy <= 32'd0;
        end
        else begin
            if (wb0_valid && wb0_wrd && wb0_rd != 5'd0) gpr[wb0_rd] <= wb0_rd_val;
            if (wb1_valid && wb1_wrd && wb1_rd != 5'd0) gpr[wb1_rd] <= wb1_rd_val;
            if (mul_valid_out && mul_rd_out != 5'd0)    gpr[mul_rd_out] <= mul_res_out;
            if (div_done && div_rd_out != 5'd0)         gpr[div_rd_out] <= div_res_out;
            if (fpu_fast_gpr_done && fpu_fast_rd != 5'd0) gpr[fpu_fast_rd] <= fpu_fast_gpr_res;

            if (wb0_valid && wb0_wfd) fpr[wb0_fd] <= wb0_fd_val;
            if (wb1_valid && wb1_wfd) fpr[wb1_fd] <= wb1_fd_val;
            if (fpu_fast_fpr_done) begin fpr[fpu_fast_rd] <= fpu_fast_fpu_res; fp_busy[fpu_fast_rd] <= 1'b0; end
            if (fma_s_valid) begin fpr[fma_s_rd] <= fma_s_res; fp_busy[fma_s_rd] <= 1'b0; end
            if (fma_d_valid) begin fpr[fma_d_rd] <= fma_d_res; fp_busy[fma_d_rd] <= 1'b0; end
            if (fdiv_s_done) begin fpr[fdiv_s_rd] <= fdiv_s_res; fp_busy[fdiv_s_rd] <= 1'b0; end
            if (fdiv_d_done) begin fpr[fdiv_d_rd] <= fdiv_d_res; fp_busy[fdiv_d_rd] <= 1'b0; end

            if (fpu_issue && fp_uop.fpu_writes_fd) begin
                fp_busy[fp_uop.rd] <= 1'b1;
            end
        end
    end

    // Helper: read GPR/FPR in ID with same-edge WB/async bypass
    function automatic logic [31:0] id_read_gpr(input logic [4:0] r);
        logic [31:0] v;
        if (r == 5'd0) return 32'd0;
        v = gpr[r];
        if (wb0_valid && wb0_wrd && wb0_rd == r) v = wb0_rd_val;
        if (wb1_valid && wb1_wrd && wb1_rd == r) v = wb1_rd_val;
        if (mul_valid_out && mul_rd_out == r)    v = mul_res_out;
        if (div_done && div_rd_out == r)         v = div_res_out;
        if (fpu_fast_gpr_done && fpu_fast_rd == r) v = fpu_fast_gpr_res;
        return v;
    endfunction

    function automatic logic [31:0] id_fwd_gpr(
        input logic [4:0] rs,
        input logic       m20_ok, input logic [4:0] m20_rd,
        input logic       m21_ok, input logic [4:0] m21_rd
    );
        if (rs == 5'd0)             return 32'd0;
        if (m21_ok && m21_rd == rs) return mem1_res;
        if (m20_ok && m20_rd == rs) return mem0_res;
        return id_read_gpr(rs);
    endfunction

    function automatic logic [63:0] id_read_fpr(input logic [4:0] r);
        logic [63:0] v;
        v = fpr[r];
        if (wb0_valid && wb0_wfd && wb0_fd == r) v = wb0_fd_val;
        if (wb1_valid && wb1_wfd && wb1_fd == r) v = wb1_fd_val;
        if (fpu_fast_fpr_done && fpu_fast_rd == r) v = fpu_fast_fpu_res;
        if (fma_s_valid && fma_s_rd == r)        v = fma_s_res;
        if (fma_d_valid && fma_d_rd == r)        v = fma_d_res;
        if (fdiv_s_done && fdiv_s_rd == r)       v = fdiv_s_res;
        if (fdiv_d_done && fdiv_d_rd == r)       v = fdiv_d_res;
        return v;
    endfunction

    // ---- Main sequential logic ----
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            pc_f1         <= RESET_PC;
            ic_drop_q     <= 1'b0;
            if_inflight   <= 1'b0;
            if2_drop_next <= 1'b0;
            fq_head       <= '0;
            fq_head_fp    <= '0;
            fq_tail       <= '0;
            fq_count      <= '0;
            ex0_valid     <= 1'b0;
            ex1_valid     <= 1'b0;
            ex0_pc <= '0; ex1_pc <= '0;
            ex0_uop <= '0; ex1_uop <= '0;
            ex0_fault <= 1'b0; ex1_fault <= 1'b0;
            ex0_pt <= 1'b0; ex1_pt <= 1'b0;
            ex0_ptgt <= '0; ex1_ptgt <= '0;
            ex0_ghr <= '0; ex1_ghr <= '0;
            ex0_cnt <= 2'b01; ex1_cnt <= 2'b01;
            ex0_rs1 <= '0; ex0_rs2 <= '0; ex1_rs1 <= '0; ex1_rs2 <= '0;
            ex0_fwd1_sel <= FWD_REG; ex0_fwd2_sel <= FWD_REG;
            ex1_fwd1_sel <= FWD_REG; ex1_fwd2_sel <= FWD_REG;
            ex_fs1 <= '0; ex_fs2 <= '0; ex_fs3 <= '0;
            ex_fs1_r <= '0; ex_fs2_r <= '0; ex_fs3_r <= '0;
            ex_fp_mask_q <= '0;
            mem0_valid <= 1'b0; mem1_valid <= 1'b0;
            mem0_pc <= '0; mem1_pc <= '0;
            mem0_uop <= '0; mem1_uop <= '0;
            mem0_exc <= 1'b0; mem1_exc <= 1'b0;
            mem0_exc_cause <= '0; mem1_exc_cause <= '0;
            mem0_exc_val <= '0; mem1_exc_val <= '0;
            mem0_res <= '0; mem1_res <= '0;
            mem_fpu_res <= '0; mem_fflags <= '0; mem_fpu_slot <= 1'b0;
            mem_addr <= '0; mem_waiting_dc <= 1'b0; mem_dhi_pending <= 1'b0; mem_dc_slot <= 1'b0;
            mem_mask <= '0; mem_wdata <= '0;
            mem_dhi_phase <= 1'b0; mem_fld_lo <= '0; mem_fsd_hi <= '0;
            mem_csr_legal <= 1'b0; mem_csr_wdata <= '0;
            mem_is_wfi <= 1'b0; mem_is_fencei <= 1'b0; mem_fencei_phase <= 1'b0;
            m20_valid <= 1'b0; m21_valid <= 1'b0;
            m20_pc <= '0; m21_pc <= '0;
            m20_uop <= '0; m21_uop <= '0;
            m20_exc <= 1'b0; m21_exc <= 1'b0;
            m20_exc_cause <= '0; m21_exc_cause <= '0;
            m20_exc_val <= '0; m21_exc_val <= '0;
            m20_res <= '0; m21_res <= '0;
            m2_fpu_res <= '0; m2_fflags <= '0; m2_fpu_slot <= 1'b0;
            m2_addr <= '0; m2_waiting_dc <= 1'b0; m2_dc_slot <= 1'b0;
            m2_dhi_phase <= 1'b0; m2_fld_lo <= '0; m2_fsd_hi <= '0;
            m2_csr_legal <= 1'b0; m2_csr_wdata <= '0;
            m2_is_wfi <= 1'b0; m2_is_fencei <= 1'b0; m2_fencei_phase <= 1'b0;
            irq_pending_q <= 1'b0;
            irq_ready_q   <= 1'b0;
            async_iss_q   <= 1'b0;
            mem_br_redir <= 1'b0; mem_br_slot <= 1'b0; mem_br_target <= '0;
            mem_bp_upd_en <= 1'b0; mem_bp_upd_pc <= '0;
            mem_bp_upd_is_cond <= 1'b0; mem_bp_upd_is_call <= 1'b0;
            mem_bp_upd_is_ret <= 1'b0; mem_bp_upd_is_uncond <= 1'b0;
            mem_bp_upd_taken <= 1'b0; mem_bp_upd_target <= '0;
            mem_bp_upd_ghr <= '0; mem_bp_upd_cnt <= '0;
            wb0_valid <= 1'b0; wb1_valid <= 1'b0;
            wb0_wrd <= 1'b0; wb1_wrd <= 1'b0; wb0_rd <= '0; wb1_rd <= '0;
            wb0_rd_val <= '0; wb1_rd_val <= '0;
            wb0_wfd <= 1'b0; wb1_wfd <= 1'b0; wb0_fd <= '0; wb1_fd <= '0;
            wb0_fd_val <= '0; wb1_fd_val <= '0;
            wb_fflags_we <= 1'b0; wb_fflags <= '0; wb_fp_dirty <= 1'b0;
            mul_pending <= 1'b0; div_pending <= 1'b0; fgpr_pending <= 1'b0;
            mul_pend_rd <= '0; div_pend_rd <= '0; fgpr_pend_rd <= '0;
            for (int i = 0; i < FQ_DEPTH; i++) fq[i] <= '0;
        end
        else begin
            irq_pending_q <= irq_pending;
            irq_ready_q   <= irq_pending && !any_fp_async_busy && !any_int_async_busy && !csr_we && !mret_en && !trap_en;
            async_iss_q   <= fpu_issue || mul_issue || div_issue;
            if (pipe_kill || !mem2_stall) begin
                mem_br_redir  <= 1'b0;
                mem_bp_upd_en <= 1'b0;
            end
            if (mul_valid_out)     mul_pending <= 1'b0;
            if (div_done)          div_pending <= 1'b0;
            if (fpu_fast_gpr_done) fgpr_pending <= 1'b0;
            if (mul_issue) begin mul_pending <= 1'b1; mul_pend_rd <= ex0_uop.rd; end
            if (div_issue) begin div_pending <= 1'b1; div_pend_rd <= ex0_uop.rd; end
            if (fpu_issue && fp_uop.writes_rd) begin fgpr_pending <= 1'b1; fgpr_pend_rd <= fp_uop.rd; end

            // ---- Fetch + FQ ----
            if (any_redirect) begin
                ic_drop_q     <= 1'b1;
                pc_f1         <= redirect_pc;
                if_inflight   <= 1'b0;
                if2_drop_next <= 1'b0;
                fq_head       <= '0;
                fq_head_fp    <= '0;
                fq_tail       <= '0;
                fq_count      <= '0;
                ex0_valid     <= 1'b0;
                ex1_valid     <= 1'b0;
            end
            else begin
                if (ic_drop_q) begin
                    ic_drop_q <= 1'b0;
                end

                // Update pc_f1 (never rewind to a dropped wrong-path ic_resp_pc).
                if (if2_miss) begin
                    if (!ic_drop_q) begin
                        pc_f1 <= ic_resp_pc;
                        if2_drop_next <= 1'b0;
                    end
                end
                else if (!fq_has_space && if2_ok) begin
                    if (!ic_drop_q) begin
                        pc_f1 <= ic_resp_pc;
                    end
                end
                else if (if2_pred_jmp) begin
                    pc_f1 <= ic_ready ? ({bp_pred_target[31:3], 3'b000} + 32'd8) : bp_pred_target;
                end
                else if (if1_can_issue) begin
                    pc_f1 <= {pc_f1[31:3], 3'b000} + 32'd8;
                end

                // Pop FQ on ID -> EX
                if (fq_pop_cnt != 2'd0) begin
                    fq_head    <= fq_head + FQ_PTR_W'(fq_pop_cnt);
                    fq_head_fp <= fq_head_fp + FQ_PTR_W'(fq_pop_cnt);
                end
                fq_count <= fq_count + {2'b00, fq_push_cnt} - {2'b00, fq_pop_cnt};
            end

            // Write FQ entries speculatively (without ic_resp_hit or ex_stall) so tag_ram
            // never drives fq_reg/CE; fq_tail/fq_count discard misses and redirect clears them.
            if (fq_spec_wr) begin
                if (!ic_resp_pc[2]) begin
                    fq[fq_tail].pc          <= ic_resp_pc;
                    fq[fq_tail].inst        <= ic_resp_pair[31:0];
                    fq[fq_tail].fault       <= ic_resp_fault;
                    fq[fq_tail].pred_taken  <= spec_take0;
                    fq[fq_tail].pred_target <= bp_pred_target;
                    fq[fq_tail].pred_ghr    <= bp_pred_ghr;
                    fq[fq_tail].pred_cnt    <= bp_pred_cnt;
                    fq[fq_tail + 3'd1].pc          <= ic_resp_pc + 32'd4;
                    fq[fq_tail + 3'd1].inst        <= ic_resp_pair[63:32];
                    fq[fq_tail + 3'd1].fault       <= ic_resp_fault;
                    fq[fq_tail + 3'd1].pred_taken  <= spec_take1;
                    fq[fq_tail + 3'd1].pred_target <= bp_pred_target;
                    fq[fq_tail + 3'd1].pred_ghr    <= bp_pred_ghr;
                    fq[fq_tail + 3'd1].pred_cnt    <= bp_pred_cnt;
                end
                else begin
                    fq[fq_tail].pc          <= ic_resp_pc;
                    fq[fq_tail].inst        <= ic_resp_pair[63:32];
                    fq[fq_tail].fault       <= ic_resp_fault;
                    fq[fq_tail].pred_taken  <= spec_take1;
                    fq[fq_tail].pred_target <= bp_pred_target;
                    fq[fq_tail].pred_ghr    <= bp_pred_ghr;
                    fq[fq_tail].pred_cnt    <= bp_pred_cnt;
                end
            end
            if (if2_push_en && !any_redirect) begin
                fq_tail <= fq_tail + FQ_PTR_W'(fq_push_cnt);
            end

            // ---- ID -> EX ----
            if (any_redirect) begin
                ex0_valid    <= 1'b0;
                ex1_valid    <= 1'b0;
                ex0_fwd1_sel <= FWD_REG;
                ex0_fwd2_sel <= FWD_REG;
                ex1_fwd1_sel <= FWD_REG;
                ex1_fwd2_sel <= FWD_REG;
                ex_fp_mask_q <= '0;
            end
            else if (!ex_stall) begin
                logic nm10_ok, nm11_ok, nm20_ok, nm21_ok, nw0_ok, nw1_ok;
                // Omit br_taken from nm11_ok: a taken slot-0 branch sets mem_br_redir and kills this EX next cycle.
                nm10_ok = ex0_valid && !ex0_fault && !ex0_uop.illegal && ex0_uop.writes_rd && (ex0_uop.rd != 5'd0)
                          && (ex0_uop.unit inside {UNIT_ALU, UNIT_BR});
                nm11_ok = ex1_valid && !ex1_fault && !ex1_uop.illegal && ex1_uop.writes_rd && (ex1_uop.rd != 5'd0)
                          && (ex1_uop.unit inside {UNIT_ALU, UNIT_BR});
                nm20_ok = mem0_fwd_ok;
                nm21_ok = mem1_fwd_ok;
                nw0_ok  = commit0 && m20_uop.writes_rd && (m20_uop.rd != 5'd0);
                nw1_ok  = commit1 && m21_uop.writes_rd && (m21_uop.rd != 5'd0);

                ex0_valid <= id0_v;
                ex0_pc    <= id0_f.pc;
                ex0_uop   <= id0_uop;
                ex0_fault <= id0_f.fault;
                ex0_pt    <= id0_f.pred_taken;
                ex0_ptgt  <= id0_f.pred_target;
                ex0_ghr   <= id0_f.pred_ghr;
                ex0_cnt   <= id0_f.pred_cnt;
                ex0_rs1   <= id_fwd_gpr(id0_uop.rs1, nm20_ok, mem0_uop.rd, nm21_ok, mem1_uop.rd);
                ex0_rs2   <= id_fwd_gpr(id0_uop.rs2, nm20_ok, mem0_uop.rd, nm21_ok, mem1_uop.rd);
                ex0_fwd1_sel <= fwd_sel_next(id0_uop.rs1, nm10_ok, ex0_uop.rd, nm11_ok, ex1_uop.rd, nm20_ok, mem0_uop.rd, nm21_ok, mem1_uop.rd, nw0_ok, m20_uop.rd, nw1_ok, m21_uop.rd);
                ex0_fwd2_sel <= fwd_sel_next(id0_uop.rs2, nm10_ok, ex0_uop.rd, nm11_ok, ex1_uop.rd, nm20_ok, mem0_uop.rd, nm21_ok, mem1_uop.rd, nw0_ok, m20_uop.rd, nw1_ok, m21_uop.rd);

                ex1_valid <= can_dual;
                ex1_pc    <= id1_f.pc;
                ex1_uop   <= id1_uop;
                ex1_fault <= id1_f.fault;
                ex1_pt    <= id1_f.pred_taken;
                ex1_ptgt  <= id1_f.pred_target;
                ex1_ghr   <= id1_f.pred_ghr;
                ex1_cnt   <= id1_f.pred_cnt;
                ex1_rs1   <= id_fwd_gpr(id1_uop.rs1, nm20_ok, mem0_uop.rd, nm21_ok, mem1_uop.rd);
                ex1_rs2   <= id_fwd_gpr(id1_uop.rs2, nm20_ok, mem0_uop.rd, nm21_ok, mem1_uop.rd);
                ex1_fwd1_sel <= fwd_sel_next(id1_uop.rs1, nm10_ok, ex0_uop.rd, nm11_ok, ex1_uop.rd, nm20_ok, mem0_uop.rd, nm21_ok, mem1_uop.rd, nw0_ok, m20_uop.rd, nw1_ok, m21_uop.rd);
                ex1_fwd2_sel <= fwd_sel_next(id1_uop.rs2, nm10_ok, ex0_uop.rd, nm11_ok, ex1_uop.rd, nm20_ok, mem0_uop.rd, nm21_ok, mem1_uop.rd, nw0_ok, m20_uop.rd, nw1_ok, m21_uop.rd);
                ex_fp_mask_q <= uop_fp_mask(id0_v && !id0_f.fault && !id0_uop.illegal, id0_uop)
                              | uop_fp_mask(can_dual && !id1_f.fault && !id1_uop.illegal, id1_uop);

                // Pick the single slot that needs FPR operands using only slot-0's 7-bit opcode
                // (never can_dual/id1_uop); slot 0 and slot 1 never both need the FPR read port.
                if (!(id0_fp_inst[6:0] inside {OP_OP_FP, OP_MADD, OP_MSUB, OP_NMSUB, OP_NMADD, OP_STORE_FP})) begin
                    ex_fs1   <= id_read_fpr(id1_fp_inst[19:15]);
                    ex_fs2   <= id_read_fpr(id1_fp_inst[24:20]);
                    ex_fs3   <= id_read_fpr(id1_fp_inst[31:27]);
                    ex_fs1_r <= id1_fp_inst[19:15];
                    ex_fs2_r <= id1_fp_inst[24:20];
                    ex_fs3_r <= id1_fp_inst[31:27];
                end
                else begin
                    ex_fs1   <= id_read_fpr(id0_fp_inst[19:15]);
                    ex_fs2   <= id_read_fpr(id0_fp_inst[24:20]);
                    ex_fs3   <= id_read_fpr(id0_fp_inst[31:27]);
                    ex_fs1_r <= id0_fp_inst[19:15];
                    ex_fs2_r <= id0_fp_inst[24:20];
                    ex_fs3_r <= id0_fp_inst[31:27];
                end
            end
            else begin
                // Capture retiring values and track MEM1->MEM2->WB transitions while stalled in EX.
                if (ex0_valid) begin
                    if (!mem2_stall) begin
                        if (ex0_fwd1_sel == FWD_M11) begin
                            if (!mem1_reissue) begin
                                ex0_rs1      <= mem1_res;
                                ex0_fwd1_sel <= FWD_REG;
                            end
                        end
                        else if (ex0_fwd1_sel == FWD_M10) begin
                            if (!mem1_reissue) begin
                                ex0_rs1      <= mem0_res;
                                ex0_fwd1_sel <= FWD_REG;
                            end
                        end
                        else if (commit1 && m21_uop.writes_rd && (m21_uop.rd != 5'd0) && (m21_uop.rd == ex0_uop.rs1)) ex0_fwd1_sel <= FWD_WB1;
                        else if (commit0 && m20_uop.writes_rd && (m20_uop.rd != 5'd0) && (m20_uop.rd == ex0_uop.rs1)) ex0_fwd1_sel <= FWD_WB0;
                        else if (ex0_fwd1_sel == FWD_WB0 || ex0_fwd1_sel == FWD_WB1) begin
                            ex0_rs1      <= (ex0_fwd1_sel == FWD_WB1) ? wb1_rd_val : wb0_rd_val;
                            ex0_fwd1_sel <= FWD_REG;
                        end
                        else if (ex0_fwd1_sel == FWD_REG && ex0_uop.rs1 != 5'd0) begin
                            if (mul_valid_out && mul_rd_out == ex0_uop.rs1) ex0_rs1 <= mul_res_out;
                            if (div_done && div_rd_out == ex0_uop.rs1) ex0_rs1 <= div_res_out;
                            if (fpu_fast_gpr_done && fpu_fast_rd == ex0_uop.rs1) ex0_rs1 <= fpu_fast_gpr_res;
                        end
                    end
                    else if (ex0_fwd1_sel == FWD_WB0 || ex0_fwd1_sel == FWD_WB1) begin
                        ex0_rs1      <= (ex0_fwd1_sel == FWD_WB1) ? wb1_rd_val : wb0_rd_val;
                        ex0_fwd1_sel <= FWD_REG;
                    end
                    else if (ex0_fwd1_sel == FWD_REG && ex0_uop.rs1 != 5'd0) begin
                        if (mul_valid_out && mul_rd_out == ex0_uop.rs1) ex0_rs1 <= mul_res_out;
                        if (div_done && div_rd_out == ex0_uop.rs1) ex0_rs1 <= div_res_out;
                        if (fpu_fast_gpr_done && fpu_fast_rd == ex0_uop.rs1) ex0_rs1 <= fpu_fast_gpr_res;
                    end

                    if (!mem2_stall) begin
                        if (ex0_fwd2_sel == FWD_M11) begin
                            if (!mem1_reissue) begin
                                ex0_rs2      <= mem1_res;
                                ex0_fwd2_sel <= FWD_REG;
                            end
                        end
                        else if (ex0_fwd2_sel == FWD_M10) begin
                            if (!mem1_reissue) begin
                                ex0_rs2      <= mem0_res;
                                ex0_fwd2_sel <= FWD_REG;
                            end
                        end
                        else if (commit1 && m21_uop.writes_rd && (m21_uop.rd != 5'd0) && (m21_uop.rd == ex0_uop.rs2)) ex0_fwd2_sel <= FWD_WB1;
                        else if (commit0 && m20_uop.writes_rd && (m20_uop.rd != 5'd0) && (m20_uop.rd == ex0_uop.rs2)) ex0_fwd2_sel <= FWD_WB0;
                        else if (ex0_fwd2_sel == FWD_WB0 || ex0_fwd2_sel == FWD_WB1) begin
                            ex0_rs2      <= (ex0_fwd2_sel == FWD_WB1) ? wb1_rd_val : wb0_rd_val;
                            ex0_fwd2_sel <= FWD_REG;
                        end
                        else if (ex0_fwd2_sel == FWD_REG && ex0_uop.rs2 != 5'd0) begin
                            if (mul_valid_out && mul_rd_out == ex0_uop.rs2) ex0_rs2 <= mul_res_out;
                            if (div_done && div_rd_out == ex0_uop.rs2) ex0_rs2 <= div_res_out;
                            if (fpu_fast_gpr_done && fpu_fast_rd == ex0_uop.rs2) ex0_rs2 <= fpu_fast_gpr_res;
                        end
                    end
                    else if (ex0_fwd2_sel == FWD_WB0 || ex0_fwd2_sel == FWD_WB1) begin
                        ex0_rs2      <= (ex0_fwd2_sel == FWD_WB1) ? wb1_rd_val : wb0_rd_val;
                        ex0_fwd2_sel <= FWD_REG;
                    end
                    else if (ex0_fwd2_sel == FWD_REG && ex0_uop.rs2 != 5'd0) begin
                        if (mul_valid_out && mul_rd_out == ex0_uop.rs2) ex0_rs2 <= mul_res_out;
                        if (div_done && div_rd_out == ex0_uop.rs2) ex0_rs2 <= div_res_out;
                        if (fpu_fast_gpr_done && fpu_fast_rd == ex0_uop.rs2) ex0_rs2 <= fpu_fast_gpr_res;
                    end
                end
                if (ex1_valid) begin
                    if (!mem2_stall) begin
                        if (ex1_fwd1_sel == FWD_M11) begin
                            if (!mem1_reissue) begin
                                ex1_rs1      <= mem1_res;
                                ex1_fwd1_sel <= FWD_REG;
                            end
                        end
                        else if (ex1_fwd1_sel == FWD_M10) begin
                            if (!mem1_reissue) begin
                                ex1_rs1      <= mem0_res;
                                ex1_fwd1_sel <= FWD_REG;
                            end
                        end
                        else if (commit1 && m21_uop.writes_rd && (m21_uop.rd != 5'd0) && (m21_uop.rd == ex1_uop.rs1)) ex1_fwd1_sel <= FWD_WB1;
                        else if (commit0 && m20_uop.writes_rd && (m20_uop.rd != 5'd0) && (m20_uop.rd == ex1_uop.rs1)) ex1_fwd1_sel <= FWD_WB0;
                        else if (ex1_fwd1_sel == FWD_WB0 || ex1_fwd1_sel == FWD_WB1) begin
                            ex1_rs1      <= (ex1_fwd1_sel == FWD_WB1) ? wb1_rd_val : wb0_rd_val;
                            ex1_fwd1_sel <= FWD_REG;
                        end
                        else if (ex1_fwd1_sel == FWD_REG && ex1_uop.rs1 != 5'd0) begin
                            if (mul_valid_out && mul_rd_out == ex1_uop.rs1) ex1_rs1 <= mul_res_out;
                            if (div_done && div_rd_out == ex1_uop.rs1) ex1_rs1 <= div_res_out;
                            if (fpu_fast_gpr_done && fpu_fast_rd == ex1_uop.rs1) ex1_rs1 <= fpu_fast_gpr_res;
                        end
                    end
                    else if (ex1_fwd1_sel == FWD_WB0 || ex1_fwd1_sel == FWD_WB1) begin
                        ex1_rs1      <= (ex1_fwd1_sel == FWD_WB1) ? wb1_rd_val : wb0_rd_val;
                        ex1_fwd1_sel <= FWD_REG;
                    end
                    else if (ex1_fwd1_sel == FWD_REG && ex1_uop.rs1 != 5'd0) begin
                        if (mul_valid_out && mul_rd_out == ex1_uop.rs1) ex1_rs1 <= mul_res_out;
                        if (div_done && div_rd_out == ex1_uop.rs1) ex1_rs1 <= div_res_out;
                        if (fpu_fast_gpr_done && fpu_fast_rd == ex1_uop.rs1) ex1_rs1 <= fpu_fast_gpr_res;
                    end

                    if (!mem2_stall) begin
                        if (ex1_fwd2_sel == FWD_M11) begin
                            if (!mem1_reissue) begin
                                ex1_rs2      <= mem1_res;
                                ex1_fwd2_sel <= FWD_REG;
                            end
                        end
                        else if (ex1_fwd2_sel == FWD_M10) begin
                            if (!mem1_reissue) begin
                                ex1_rs2      <= mem0_res;
                                ex1_fwd2_sel <= FWD_REG;
                            end
                        end
                        else if (commit1 && m21_uop.writes_rd && (m21_uop.rd != 5'd0) && (m21_uop.rd == ex1_uop.rs2)) ex1_fwd2_sel <= FWD_WB1;
                        else if (commit0 && m20_uop.writes_rd && (m20_uop.rd != 5'd0) && (m20_uop.rd == ex1_uop.rs2)) ex1_fwd2_sel <= FWD_WB0;
                        else if (ex1_fwd2_sel == FWD_WB0 || ex1_fwd2_sel == FWD_WB1) begin
                            ex1_rs2      <= (ex1_fwd2_sel == FWD_WB1) ? wb1_rd_val : wb0_rd_val;
                            ex1_fwd2_sel <= FWD_REG;
                        end
                        else if (ex1_fwd2_sel == FWD_REG && ex1_uop.rs2 != 5'd0) begin
                            if (mul_valid_out && mul_rd_out == ex1_uop.rs2) ex1_rs2 <= mul_res_out;
                            if (div_done && div_rd_out == ex1_uop.rs2) ex1_rs2 <= div_res_out;
                            if (fpu_fast_gpr_done && fpu_fast_rd == ex1_uop.rs2) ex1_rs2 <= fpu_fast_gpr_res;
                        end
                    end
                    else if (ex1_fwd2_sel == FWD_WB0 || ex1_fwd2_sel == FWD_WB1) begin
                        ex1_rs2      <= (ex1_fwd2_sel == FWD_WB1) ? wb1_rd_val : wb0_rd_val;
                        ex1_fwd2_sel <= FWD_REG;
                    end
                    else if (ex1_fwd2_sel == FWD_REG && ex1_uop.rs2 != 5'd0) begin
                        if (mul_valid_out && mul_rd_out == ex1_uop.rs2) ex1_rs2 <= mul_res_out;
                        if (div_done && div_rd_out == ex1_uop.rs2) ex1_rs2 <= div_res_out;
                        if (fpu_fast_gpr_done && fpu_fast_rd == ex1_uop.rs2) ex1_rs2 <= fpu_fast_gpr_res;
                    end
                end
                if (ex0_valid || ex1_valid) begin
                    if (wb0_valid && wb0_wfd && wb0_fd == ex_fs1_r) ex_fs1 <= wb0_fd_val;
                    if (wb1_valid && wb1_wfd && wb1_fd == ex_fs1_r) ex_fs1 <= wb1_fd_val;
                    if (fpu_fast_fpr_done && fpu_fast_rd == ex_fs1_r) ex_fs1 <= fpu_fast_fpu_res;
                    if (fma_s_valid && fma_s_rd == ex_fs1_r) ex_fs1 <= fma_s_res;
                    if (fma_d_valid && fma_d_rd == ex_fs1_r) ex_fs1 <= fma_d_res;
                    if (fdiv_s_done && fdiv_s_rd == ex_fs1_r) ex_fs1 <= fdiv_s_res;
                    if (fdiv_d_done && fdiv_d_rd == ex_fs1_r) ex_fs1 <= fdiv_d_res;

                    if (wb0_valid && wb0_wfd && wb0_fd == ex_fs2_r) ex_fs2 <= wb0_fd_val;
                    if (wb1_valid && wb1_wfd && wb1_fd == ex_fs2_r) ex_fs2 <= wb1_fd_val;
                    if (fpu_fast_fpr_done && fpu_fast_rd == ex_fs2_r) ex_fs2 <= fpu_fast_fpu_res;
                    if (fma_s_valid && fma_s_rd == ex_fs2_r) ex_fs2 <= fma_s_res;
                    if (fma_d_valid && fma_d_rd == ex_fs2_r) ex_fs2 <= fma_d_res;
                    if (fdiv_s_done && fdiv_s_rd == ex_fs2_r) ex_fs2 <= fdiv_s_res;
                    if (fdiv_d_done && fdiv_d_rd == ex_fs2_r) ex_fs2 <= fdiv_d_res;

                    if (wb0_valid && wb0_wfd && wb0_fd == ex_fs3_r) ex_fs3 <= wb0_fd_val;
                    if (wb1_valid && wb1_wfd && wb1_fd == ex_fs3_r) ex_fs3 <= wb1_fd_val;
                    if (fpu_fast_fpr_done && fpu_fast_rd == ex_fs3_r) ex_fs3 <= fpu_fast_fpu_res;
                    if (fma_s_valid && fma_s_rd == ex_fs3_r) ex_fs3 <= fma_s_res;
                    if (fma_d_valid && fma_d_rd == ex_fs3_r) ex_fs3 <= fma_d_res;
                    if (fdiv_s_done && fdiv_s_rd == ex_fs3_r) ex_fs3 <= fdiv_s_res;
                    if (fdiv_d_done && fdiv_d_rd == ex_fs3_r) ex_fs3 <= fdiv_d_res;
                end
            end

            // ---- EX -> MEM1 ----
            if (pipe_kill) begin
                mem0_valid <= 1'b0; mem1_valid <= 1'b0;
                mem_waiting_dc <= 1'b0; mem_dhi_pending <= 1'b0;
                mem_is_wfi <= 1'b0; mem_is_fencei <= 1'b0;
            end
            else if (mem2_stall || mem1_reissue) begin
                // Hold MEM1 in place while MEM2 stalls or MEM1 replays its rejected D$ request.
            end
            else if (!ex_stall && (ex0_valid || ex1_valid) && !ex_redirect) begin
                mem_br_target <= br_taken ? br_target : (br_pc_in + 32'd4);
                if (br_mispred) begin
                    mem_br_redir  <= 1'b1;
                    mem_br_slot   <= br_slot;
                end
                if (br_valid_in) begin
                    mem_bp_upd_en        <= 1'b1;
                    mem_bp_upd_pc        <= br_pc_in;
                    mem_bp_upd_is_cond   <= (br_uop_in.br_op != BR_NONE) && (br_uop_in.br_op != BR_JAL);
                    mem_bp_upd_is_call   <= br_is_call;
                    mem_bp_upd_is_ret    <= br_is_ret;
                    mem_bp_upd_is_uncond <= (br_uop_in.br_op == BR_JAL) && !br_is_call && !br_is_ret;
                    mem_bp_upd_taken     <= br_taken;
                    mem_bp_upd_target    <= br_target;
                    mem_bp_upd_ghr       <= br_ghr_in;
                    mem_bp_upd_cnt       <= br_cnt_in;
                end
                mem0_valid <= ex0_valid; mem0_pc <= ex0_pc; mem0_uop <= ex0_uop;
                // Squash slot-1 ALU paired with a slot-0 branch that resolved taken.
                mem1_valid <= ex1_valid && !(ex0_valid && !ex0_fault && !ex0_uop.illegal && (ex0_uop.unit == UNIT_BR) && br_taken);
                mem1_pc <= ex1_pc; mem1_uop <= ex1_uop;
                mem0_exc <= 1'b0; mem0_exc_cause <= '0; mem0_exc_val <= '0;
                mem1_exc <= 1'b0; mem1_exc_cause <= '0; mem1_exc_val <= '0;
                mem0_res <= alu0_y;
                mem1_res <= alu1_y;
                mem_fpu_res <= 64'd0;
                mem_fflags  <= 5'd0;
                mem_fpu_slot <= fpu_slot;
                mem_addr    <= eff_addr;
                mem_mask    <= ex_store_mask;
                mem_wdata   <= ex_store_data;
                mem_waiting_dc <= 1'b0;
                mem_dhi_pending <= 1'b0;
                mem_dc_slot <= mem_slot;
                mem_dhi_phase <= 1'b0;
                mem_fld_lo <= '0;
                mem_fsd_hi <= m_fs2[63:32];
                mem_csr_legal <= 1'b1;
                mem_csr_wdata <= ex0_uop.csr_imm ? {27'd0, ex0_uop.rs1} : f0_rs1;
                mem_is_wfi <= 1'b0;
                mem_is_fencei <= 1'b0;
                mem_fencei_phase <= 1'b0;

                // Slot 0 special handling
                if (ex0_valid) begin
                    if (ex0_fault) begin
                        mem0_exc <= 1'b1; mem0_exc_cause <= 32'd1; mem0_exc_val <= ex0_pc;
                    end
                    else if (ex0_uop.illegal) begin
                        mem0_exc <= 1'b1; mem0_exc_cause <= 32'd2; mem0_exc_val <= ex0_uop.raw;
                    end
                    else case (ex0_uop.unit)
                        UNIT_BR: begin
                            mem0_res <= ex0_pc + 32'd4;
                        end
                        UNIT_LOAD, UNIT_STR, UNIT_AMO: begin
                            if (addr_misaligned) begin
                                mem0_exc <= 1'b1;
                                mem0_exc_cause <= (ex0_uop.unit == UNIT_LOAD || (ex0_uop.unit == UNIT_AMO && ex0_uop.amo_op == AMO_LR)) ? 32'd4 : 32'd6;
                                mem0_exc_val <= eff_addr;
                            end
                            else begin
                                mem_waiting_dc  <= 1'b1;
                                mem_dhi_pending <= (ex0_uop.mem_fp && ex0_uop.mem_size == MEM_DOUBLE && eff_addr[2]);
                            end
                        end
                        UNIT_FPU: begin
                            mem0_uop.fpu_writes_fd <= 1'b0;
                            mem0_uop.writes_rd     <= 1'b0;
                        end
                        UNIT_MUL, UNIT_DIV: mem0_uop.writes_rd <= 1'b0;
                        UNIT_SYS: begin
                            case (ex0_uop.sys_op)
                                SYS_ECALL:  begin mem0_exc <= 1'b1; mem0_exc_cause <= 32'd11; mem0_exc_val <= 32'd0; end
                                SYS_EBREAK: begin mem0_exc <= 1'b1; mem0_exc_cause <= 32'd3;  mem0_exc_val <= 32'd0; end
                                SYS_WFI:    mem_is_wfi <= 1'b1;
                                SYS_FENCEI: mem_is_fencei <= 1'b1;
                                SYS_CSR: begin
                                    if (!csr_legal || ((ex0_uop.csr_addr[11:10] == 2'b11) && ((ex0_uop.csr_op == CSR_RW) || (ex0_uop.rs1 != 5'd0)))) begin
                                        mem0_exc <= 1'b1; mem0_exc_cause <= 32'd2; mem0_exc_val <= ex0_uop.raw; mem_csr_legal <= 1'b0;
                                    end
                                    else begin
                                        mem0_res <= csr_rdata;
                                    end
                                end
                                default: begin end
                            endcase
                        end
                        default: begin end
                    endcase
                end

                // Slot 1 special handling
                if (ex1_valid) begin
                    case (ex1_uop.unit)
                        UNIT_BR: begin
                            mem1_res <= ex1_pc + 32'd4;
                        end
                        UNIT_LOAD, UNIT_STR: begin
                            if (addr_misaligned) begin
                                mem1_exc <= 1'b1;
                                mem1_exc_cause <= (ex1_uop.unit == UNIT_LOAD) ? 32'd4 : 32'd6;
                                mem1_exc_val <= eff_addr;
                            end
                            else begin
                                mem_waiting_dc  <= 1'b1;
                                mem_dhi_pending <= (ex1_uop.mem_fp && ex1_uop.mem_size == MEM_DOUBLE && eff_addr[2]);
                            end
                        end
                        UNIT_FPU: begin
                            mem1_uop.fpu_writes_fd <= 1'b0;
                            mem1_uop.writes_rd     <= 1'b0;
                        end
                        default: begin end
                    endcase
                end
            end
            else begin
                mem0_valid <= 1'b0; mem1_valid <= 1'b0;
                mem_waiting_dc <= 1'b0; mem_dhi_pending <= 1'b0;
                mem_is_wfi <= 1'b0; mem_is_fencei <= 1'b0;
            end

            // ---- MEM1 -> MEM2 ----
            if (pipe_kill) begin
                m20_valid <= 1'b0; m21_valid <= 1'b0;
                m2_waiting_dc <= 1'b0;
                m2_is_wfi <= 1'b0; m2_is_fencei <= 1'b0;
            end
            else if (mem2_stall) begin
                if (m2_dc_fault) begin
                    m2_waiting_dc <= 1'b0;
                    if (!m2_dc_slot) begin
                        m20_exc       <= 1'b1;
                        m20_exc_cause <= ((m20_uop.unit == UNIT_STR) || (m20_uop.unit == UNIT_AMO && m20_uop.amo_op != AMO_LR))
                                         ? 32'd7 : 32'd5;
                        m20_exc_val   <= m2_addr;
                    end
                    else begin
                        m21_exc       <= 1'b1;
                        m21_exc_cause <= ((m21_uop.unit == UNIT_STR) || (m21_uop.unit == UNIT_AMO && m21_uop.amo_op != AMO_LR))
                                         ? 32'd7 : 32'd5;
                        m21_exc_val   <= m2_addr;
                    end
                end
                if (m2_dhi_need_launch) begin
                    m2_dhi_phase <= 1'b1;
                    m2_fld_lo    <= rdata_word;
                end
                if (m20_valid && !m20_exc && m2_is_fencei && !m2_fencei_phase && dc_clean_done) begin
                    m2_fencei_phase <= 1'b1;
                end
            end
            else if (!mem1_reissue) begin
                m20_valid <= mem0_valid; m20_pc <= mem0_pc; m20_uop <= mem0_uop;
                m21_valid <= mem1_valid; m21_pc <= mem1_pc; m21_uop <= mem1_uop;
                m20_exc <= mem0_exc || (mem0_valid && !mem0_exc && mem_br_redir && !mem_br_slot && (mem_br_target[1:0] != 2'b00));
                m20_exc_cause <= mem0_exc ? mem0_exc_cause : 32'd0;
                m20_exc_val   <= mem0_exc ? mem0_exc_val : mem_br_target;
                m21_exc <= mem1_exc || (mem1_valid && !mem1_exc && mem_br_redir && mem_br_slot && (mem_br_target[1:0] != 2'b00));
                m21_exc_cause <= mem1_exc ? mem1_exc_cause : 32'd0;
                m21_exc_val   <= mem1_exc ? mem1_exc_val : mem_br_target;
                m20_res <= mem0_res; m21_res <= mem1_res;
                m2_fpu_res <= mem_fpu_res; m2_fflags <= mem_fflags; m2_fpu_slot <= mem_fpu_slot;
                m2_addr <= mem_addr;
                m2_waiting_dc <= mem_waiting_dc && (mem_dc_slot ? (mem1_valid && !mem1_exc) : (mem0_valid && !mem0_exc));
                m2_dc_slot <= mem_dc_slot;
                m2_dhi_phase <= mem_dhi_phase;
                m2_fld_lo <= mem_fld_lo;
                m2_fsd_hi <= mem_fsd_hi;
                m2_csr_legal <= mem_csr_legal;
                m2_csr_wdata <= mem_csr_wdata;
                m2_is_wfi <= mem_is_wfi;
                m2_is_fencei <= mem_is_fencei;
                m2_fencei_phase <= mem_fencei_phase;
            end
            else begin
                m20_valid <= 1'b0; m21_valid <= 1'b0;
                m2_waiting_dc <= 1'b0;
                m2_is_wfi <= 1'b0; m2_is_fencei <= 1'b0;
            end

            // ---- MEM2 -> WB ----
            wb0_valid <= commit0;
            wb0_wrd   <= commit0 && m20_uop.writes_rd;
            wb0_rd    <= m20_uop.rd;
            wb0_rd_val <= (m20_uop.unit == UNIT_LOAD || m20_uop.unit == UNIT_AMO) ? load_int_val : m20_res;
            wb0_wfd   <= commit0 && m20_uop.fpu_writes_fd;
            wb0_fd    <= m20_uop.rd;
            wb0_fd_val <= (m20_uop.unit == UNIT_LOAD) ? load_fp_val : m2_fpu_res;

            wb1_valid <= commit1;
            wb1_wrd   <= commit1 && m21_uop.writes_rd;
            wb1_rd    <= m21_uop.rd;
            wb1_rd_val <= (m21_uop.unit == UNIT_LOAD) ? load_int_val : m21_res;
            wb1_wfd   <= commit1 && m21_uop.fpu_writes_fd;
            wb1_fd    <= m21_uop.rd;
            wb1_fd_val <= (m21_uop.unit == UNIT_LOAD) ? load_fp_val : m2_fpu_res;

            wb_fflags_we <= 1'b0;
            wb_fflags    <= 5'd0;
            wb_fp_dirty  <= (commit0 && m20_uop.mem_fp && m20_uop.unit == UNIT_LOAD)
                         || (commit1 && m21_uop.mem_fp && m21_uop.unit == UNIT_LOAD);
        end
    end
endmodule
