`include "apex_pkg.vh"
`include "apex_fpu_pkg.vh"

// Apex v1: High-Fmax 6-stage scalar in-order RV32IMAFD + Zba/Zbb/Zbs + Zicond core.
// Pipeline stages:
//   IF1: PC generation, I-cache BRAM read, Gshare/BTB/RAS lookup
//   IF2: I-cache tag check, instruction select (pc[2]), prediction tag
//   ID : Decode, integer RF (32x32) & FP RF (32x64) read, scoreboard/hazard check
//   EX : Forwarding, ALU (I+B+Zicond), branch resolve/redirect, MUL/DIV/FPU issue,
//        D-cache address gen + launch, alignment & atomic RAM checks
//   MEM: D-cache hit/miss completion, load sign/zero extend, CSR/fence/trap commit
//   WB : Integer RF and FP RF writeback
//
// Design guarantees:
// - Precise traps/interrupts committed in MEM after all older instructions complete.
// - Full EX<-MEM and EX<-WB integer forwarding; 1-cycle load-use interlock.
// - Full FP scoreboard (prevents any RAW/WAW hazard across pipelined FMA and div/sqrt).
// - Handles 4-byte-aligned FLD/FSD across 8B beats (and 16B lines) via 2-word micro-op.
// - Flush clears in-flight FMA/div/mul only on trap/branch redirect at the issue boundary.
module apex_core #(
    parameter logic [31:0] HART_ID  = 32'd0,
    parameter logic [31:0] RESET_PC = 32'd0,
    parameter bit          LITE_FPU = 1'b0
) (
    input  logic        clk,
    input  logic        n_rst,

    // Interrupts (clk domain)
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,

    // I-cache interface (IF1 -> IF2)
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

    // D-cache interface (EX -> MEM)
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

    // ---- Register files ----
    logic [31:0] gpr [0:31];
    logic [63:0] fpr [0:31];

    // ---- FP scoreboard (tracks pending pipelined/iterative FP writes to f[0..31]) ----
    // 1 bit per FP reg is sufficient because we stall issue if a new FP/FPU-write
    // collides with an in-flight write (both RAW and WAW!).
    logic [31:0] fp_busy;

    // ---- Branch predictor ----
    localparam int BHT_BITS = 10;
    logic [31:0]         pc_f1;
    logic                bp_pred_taken;
    logic [31:0]         bp_pred_target;
    logic [BHT_BITS-1:0] bp_pred_ghr;
    logic                bp_upd_en;
    logic [31:0]         bp_upd_pc;
    logic                bp_upd_is_cond;
    logic                bp_upd_is_call;
    logic                bp_upd_is_ret;
    logic                bp_upd_is_uncond;
    logic                bp_upd_taken;
    logic [31:0]         bp_upd_target;
    logic [BHT_BITS-1:0] bp_upd_ghr;

    apex_bpred #(
        .BHT_BITS(BHT_BITS),
        .BTB_BITS(8),
        .RAS_DEPTH(8)
    ) u_bpred (
        .clk(clk), .n_rst(n_rst),
        .lookup_en(ic_req_en),
        .lookup_pc(ic_req_pc),
        .pred_taken(bp_pred_taken),
        .pred_target(bp_pred_target),
        .pred_ghr(bp_pred_ghr),
        .upd_en(bp_upd_en),
        .upd_pc(bp_upd_pc),
        .upd_is_cond(bp_upd_is_cond),
        .upd_is_call(bp_upd_is_call),
        .upd_is_ret(bp_upd_is_ret),
        .upd_is_uncond(bp_upd_is_uncond),
        .upd_taken(bp_upd_taken),
        .upd_target(bp_upd_target),
        .upd_ghr(bp_upd_ghr)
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

    // ---- Pipeline registers ----
    // Decoupled 4-entry IF2 -> ID fetch queue (isolates IF1/bpred/icache from stalls & redirects)
    localparam int FQ_DEPTH = 4;
    localparam int FQ_PTR_W = 2;
    typedef struct packed {
        logic [31:0]         pc;
        logic [31:0]         inst;
        logic                fault;
        logic                pred_taken;
        logic [31:0]         pred_target;
        logic [BHT_BITS-1:0] pred_ghr;
    } fq_entry_t;

    fq_entry_t           fq [0:FQ_DEPTH-1];
    logic [FQ_PTR_W-1:0] fq_head;
    logic [FQ_PTR_W-1:0] fq_tail;
    logic [FQ_PTR_W:0]   fq_count; // 0 .. FQ_DEPTH
    logic                ic_drop_q;

    wire                 id_valid       = (fq_count != '0);
    wire [31:0]          id_pc          = fq[fq_head].pc;
    wire [31:0]          id_inst        = fq[fq_head].inst;
    wire                 id_fault       = fq[fq_head].fault;
    wire                 id_pred_taken  = fq[fq_head].pred_taken;
    wire [31:0]          id_pred_target = fq[fq_head].pred_target;
    wire [BHT_BITS-1:0]  id_pred_ghr    = fq[fq_head].pred_ghr;

    // ID -> EX
    logic        ex_valid;
    logic [31:0] ex_pc;
    uop_t        ex_uop;
    logic        ex_fault;
    logic        ex_pred_taken;
    logic [31:0] ex_pred_target;
    logic [BHT_BITS-1:0] ex_pred_ghr;
    logic [31:0] ex_rs1_val;
    logic [31:0] ex_rs2_val;
    logic [1:0]  ex_fwd1_sel;
    logic [1:0]  ex_fwd2_sel;
    logic [63:0] ex_fs1_val;
    logic [63:0] ex_fs2_val;
    logic [63:0] ex_fs3_val;

    // EX -> MEM
    logic        mem_valid;
    logic [31:0] mem_pc;
    uop_t        mem_uop;
    logic        mem_exc;
    logic [31:0] mem_exc_cause;
    logic [31:0] mem_exc_val;
    logic [31:0] mem_res;        // ALU / return addr / fast FPU GPR result
    logic [63:0] mem_fpu_res;    // fast FPU FP result
    logic [4:0]  mem_fflags;
    logic [31:0] mem_addr;       // effective memory address
    logic        mem_waiting_dc; // waiting for D-cache response
    logic        mem_dhi_pending;// 4B-aligned FLD/FSD drains MEM1 before launching high word
    logic [7:0]  mem_mask;       // saved byte mask for MEM1 D$ replay
    logic [63:0] mem_wdata;      // saved write data for MEM1 D$ replay
    logic        mem_dhi_phase;  // 0 = low word, 1 = high word of 4B-aligned FLD/FSD
    logic [31:0] mem_fld_lo;     // saved low word of 4B-aligned FLD
    logic [31:0] mem_fsd_hi;     // saved high word of 4B-aligned FSD
    logic        mem_csr_legal;
    logic [31:0] mem_csr_wdata;
    logic        mem_is_wfi;
    logic        mem_is_fencei;
    logic        mem_fencei_phase;
    // Registered branch redirect and predictor update cut EX forwarding/compare off global CE/PC.
    logic        mem_br_redir;
    logic [31:0] mem_br_target;
    logic        mem_bp_upd_en;
    logic [31:0] mem_bp_upd_pc;
    logic        mem_bp_upd_is_cond;
    logic        mem_bp_upd_is_call;
    logic        mem_bp_upd_is_ret;
    logic        mem_bp_upd_is_uncond;
    logic        mem_bp_upd_taken;
    logic [31:0] mem_bp_upd_target;
    logic [BHT_BITS-1:0] mem_bp_upd_ghr; // 0 = cleaning D$, 1 = invalidating I$

    // MEM1 -> MEM2 (commit / trap / IRQ / registered D$ hit completion)
    logic        m2_valid;
    logic [31:0] m2_pc;
    uop_t        m2_uop;
    logic        m2_exc;
    logic [31:0] m2_exc_cause;
    logic [31:0] m2_exc_val;
    logic [31:0] m2_res;
    logic [63:0] m2_fpu_res;
    logic [4:0]  m2_fflags;
    logic [31:0] m2_addr;
    logic        m2_waiting_dc;
    logic        m2_dhi_phase;
    logic [31:0] m2_fld_lo;
    logic [31:0] m2_fsd_hi;
    logic        m2_csr_legal;
    logic [31:0] m2_csr_wdata;
    logic        m2_is_wfi;
    logic        m2_is_fencei;
    logic        m2_fencei_phase;

    // MEM -> WB (only for GPR / fast FPR writes)
    logic        wb_valid;
    logic        wb_writes_rd;
    logic [4:0]  wb_rd;
    logic [31:0] wb_rd_val;
    logic        wb_writes_fd;
    logic [4:0]  wb_fd;
    logic [63:0] wb_fd_val;
    logic        wb_fflags_we;
    logic [4:0]  wb_fflags;
    logic        wb_fp_dirty;

    // ---- Execution units ----
    // Decoder (in ID)
    uop_t id_uop;
    apex_decode u_dec (
        .inst(id_inst),
        .fs_enabled(fs_enabled),
        .frm_csr(frm_csr),
        .uop(id_uop)
    );

    // Forwarding in EX via pre-registered 2-bit selects (MEM1 > MEM2 > WB > saved).
    localparam logic [1:0] FWD_REG = 2'd0;
    localparam logic [1:0] FWD_WB  = 2'd1;
    localparam logic [1:0] FWD_M1  = 2'd2;
    localparam logic [1:0] FWD_M2  = 2'd3;

    logic [31:0] fwd_rs1, fwd_rs2;

    always_comb begin
        case (ex_fwd1_sel)
            FWD_WB:  fwd_rs1 = wb_rd_val;
            FWD_M1:  fwd_rs1 = mem_res;
            FWD_M2:  fwd_rs1 = m2_res;
            default: fwd_rs1 = ex_rs1_val;
        endcase
        case (ex_fwd2_sel)
            FWD_WB:  fwd_rs2 = wb_rd_val;
            FWD_M1:  fwd_rs2 = mem_res;
            FWD_M2:  fwd_rs2 = m2_res;
            default: fwd_rs2 = ex_rs2_val;
        endcase
    end

    // ALU (in EX)
    wire [31:0] alu_a = ex_uop.use_pc_a  ? ex_pc      : fwd_rs1;
    wire [31:0] alu_b = ex_uop.use_imm_b ? ex_uop.imm : fwd_rs2;
    logic [31:0] alu_y;
    apex_alu u_alu (.op(ex_uop.alu_op), .a(alu_a), .b(alu_b), .y(alu_y));

    // Branch / jump resolution (in EX)
    logic        br_taken;
    logic [31:0] br_target;
    logic        br_mispred;
    wire br_eq  = (fwd_rs1 == fwd_rs2);
    wire br_lt  = ($signed(fwd_rs1) < $signed(fwd_rs2));
    wire br_ltu = (fwd_rs1 < fwd_rs2);

    always_comb begin
        br_taken  = 1'b0;
        br_target = ex_uop.is_jalr ? ((fwd_rs1 + ex_uop.imm) & 32'hFFFF_FFFE) : (ex_pc + ex_uop.imm);
        case (ex_uop.br_op)
            BR_EQ:  br_taken = br_eq;
            BR_NE:  br_taken = !br_eq;
            BR_LT:  br_taken = br_lt;
            BR_GE:  br_taken = !br_lt;
            BR_LTU: br_taken = br_ltu;
            BR_GEU: br_taken = !br_ltu;
            BR_JAL: br_taken = 1'b1;
            default: br_taken = 1'b0;
        endcase
    end

    wire ex_is_br_or_j = ex_valid && !ex_fault && !ex_uop.illegal && (ex_uop.unit == UNIT_BR);
    assign br_mispred = ex_is_br_or_j && (
        (br_taken != ex_pred_taken) ||
        (br_taken && (br_target != ex_pred_target))
    );

    // Call/ret classification for RAS
    wire br_is_link_rd  = (ex_uop.rd == 5'd1) || (ex_uop.rd == 5'd5);
    wire br_is_link_rs1 = (ex_uop.rs1 == 5'd1) || (ex_uop.rs1 == 5'd5);
    wire br_is_call     = (ex_uop.br_op == BR_JAL) && br_is_link_rd;
    wire br_is_ret      = ex_uop.is_jalr && !br_is_link_rd && br_is_link_rs1 && (ex_uop.imm == 32'd0);

    // Mul / Div unit
    logic        mul_issue;
    logic        mul_valid_out;
    logic [31:0] mul_res_out;
    logic [4:0]  mul_rd_out;
    logic        div_issue;
    logic        div_busy;
    logic        div_done;
    logic [31:0] div_res_out;
    logic [4:0]  div_rd_out;

    // FPU unit
    logic        fpu_issue;
    logic        fpu_fast_busy;
    logic        fpu_fast_valid;
    logic        fpu_fast_to_gpr;
    logic [31:0] fpu_fast_gpr_res;
    logic [63:0] fpu_fast_fpu_res;
    logic [4:0]  fpu_fast_fflags;
    logic [4:0]  fpu_fast_rd;
    logic        fma_s_valid;
    logic        fma_s_in_busy;
    logic [63:0] fma_s_res;
    logic [4:0]  fma_s_fflags;
    logic [4:0]  fma_s_rd;
    logic        fma_d_valid;
    logic [63:0] fma_d_res;
    logic [4:0]  fma_d_fflags;
    logic [4:0]  fma_d_rd;
    logic        fdiv_s_busy, fdiv_s_done;
    logic [63:0] fdiv_s_res;
    logic [4:0]  fdiv_s_fflags;
    logic [4:0]  fdiv_s_rd;
    logic        fdiv_d_busy, fdiv_d_done, fdiv_d_cvt_busy;
    logic [63:0] fdiv_d_res;
    logic [4:0]  fdiv_d_fflags;
    logic [4:0]  fdiv_d_rd;

    logic mem_stall;
    logic ex_stall;
    logic id_stall;
    logic trap_redirect;
    logic mret_redirect;
    logic fencei_redirect;
    logic ex_redirect;
    logic any_redirect;
    logic [31:0] redirect_pc;

    // Flush pipelined mul/div/FPU only on trap/mret (not on younger branch redirect?
    // Wait: in an in-order pipeline, mul/div/FPU are ALWAYS older than any EX branch,
    // so only trap/mret can happen from MEM — which waits for them to drain first anyway!).
    wire fpu_flush = trap_redirect || mret_redirect;

    apex_muldiv u_muldiv (
        .clk(clk), .n_rst(n_rst), .flush(fpu_flush),
        .mul_valid_in(mul_issue),
        .mul_op_in(ex_uop.mul_op),
        .mul_a(fwd_rs1), .mul_b(fwd_rs2),
        .mul_rd_in(ex_uop.rd),
        .mul_valid_out(mul_valid_out),
        .mul_res_out(mul_res_out),
        .mul_rd_out(mul_rd_out),
        .div_start(div_issue),
        .div_op_in(ex_uop.div_op),
        .div_a(fwd_rs1), .div_b(fwd_rs2),
        .div_rd_in(ex_uop.rd),
        .div_busy(div_busy),
        .div_done(div_done),
        .div_res_out(div_res_out),
        .div_rd_out(div_rd_out)
    );

    // Forward WB and async FP completions into EX so stalled FP ops never read stale values.
    logic [63:0] fwd_fs1, fwd_fs2, fwd_fs3;
    always_comb begin
        fwd_fs1 = ex_fs1_val;
        fwd_fs2 = ex_fs2_val;
        fwd_fs3 = ex_fs3_val;

        if (wb_valid && wb_writes_fd && wb_fd == ex_uop.rs1) fwd_fs1 = wb_fd_val;
        if (fpu_fast_valid && !fpu_fast_to_gpr && fpu_fast_rd == ex_uop.rs1) fwd_fs1 = fpu_fast_fpu_res;
        if (fma_s_valid && fma_s_rd == ex_uop.rs1)           fwd_fs1 = fma_s_res;
        if (fma_d_valid && fma_d_rd == ex_uop.rs1)           fwd_fs1 = fma_d_res;
        if (fdiv_s_done && fdiv_s_rd == ex_uop.rs1)          fwd_fs1 = fdiv_s_res;
        if (fdiv_d_done && fdiv_d_rd == ex_uop.rs1)          fwd_fs1 = fdiv_d_res;

        if (wb_valid && wb_writes_fd && wb_fd == ex_uop.rs2) fwd_fs2 = wb_fd_val;
        if (fpu_fast_valid && !fpu_fast_to_gpr && fpu_fast_rd == ex_uop.rs2) fwd_fs2 = fpu_fast_fpu_res;
        if (fma_s_valid && fma_s_rd == ex_uop.rs2)           fwd_fs2 = fma_s_res;
        if (fma_d_valid && fma_d_rd == ex_uop.rs2)           fwd_fs2 = fma_d_res;
        if (fdiv_s_done && fdiv_s_rd == ex_uop.rs2)          fwd_fs2 = fdiv_s_res;
        if (fdiv_d_done && fdiv_d_rd == ex_uop.rs2)          fwd_fs2 = fdiv_d_res;

        if (wb_valid && wb_writes_fd && wb_fd == ex_uop.rs3) fwd_fs3 = wb_fd_val;
        if (fpu_fast_valid && !fpu_fast_to_gpr && fpu_fast_rd == ex_uop.rs3) fwd_fs3 = fpu_fast_fpu_res;
        if (fma_s_valid && fma_s_rd == ex_uop.rs3)           fwd_fs3 = fma_s_res;
        if (fma_d_valid && fma_d_rd == ex_uop.rs3)           fwd_fs3 = fma_d_res;
        if (fdiv_s_done && fdiv_s_rd == ex_uop.rs3)          fwd_fs3 = fdiv_s_res;
        if (fdiv_d_done && fdiv_d_rd == ex_uop.rs3)          fwd_fs3 = fdiv_d_res;
    end

    generate
        if (LITE_FPU) begin : gen_fpu_lite
            apex_fpu_lite u_fpu (
                .clk(clk), .n_rst(n_rst), .flush(fpu_flush),
                .issue_valid(fpu_issue),
                .op(ex_uop.fpu_op),
                .is_double(ex_uop.fpu_double),
                .rm(ex_uop.fpu_rm),
                .rd(ex_uop.rd),
                .fs1(fwd_fs1), .fs2(fwd_fs2), .fs3(fwd_fs3),
                .rs1(fwd_rs1),
                .fast_busy(fpu_fast_busy),
                .fast_valid(fpu_fast_valid),
                .fast_to_gpr(fpu_fast_to_gpr),
                .fast_gpr_res(fpu_fast_gpr_res),
                .fast_fpu_res(fpu_fast_fpu_res),
                .fast_fflags(fpu_fast_fflags),
                .fast_rd(fpu_fast_rd),
                .fma_s_valid(fma_s_valid), .fma_s_res(fma_s_res), .fma_s_fflags(fma_s_fflags), .fma_s_rd(fma_s_rd), .fma_s_in_busy(fma_s_in_busy),
                .fma_d_valid(fma_d_valid), .fma_d_res(fma_d_res), .fma_d_fflags(fma_d_fflags), .fma_d_rd(fma_d_rd),
                .div_s_busy(fdiv_s_busy), .div_s_done(fdiv_s_done), .div_s_res(fdiv_s_res), .div_s_fflags(fdiv_s_fflags), .div_s_rd(fdiv_s_rd),
                .div_d_busy(fdiv_d_busy), .div_d_done(fdiv_d_done), .div_d_cvt_busy(fdiv_d_cvt_busy), .div_d_res(fdiv_d_res), .div_d_fflags(fdiv_d_fflags), .div_d_rd(fdiv_d_rd)
            );
        end
        else begin : gen_fpu_full
            apex_fpu u_fpu (
                .clk(clk), .n_rst(n_rst), .flush(fpu_flush),
                .issue_valid(fpu_issue),
                .op(ex_uop.fpu_op),
                .is_double(ex_uop.fpu_double),
                .rm(ex_uop.fpu_rm),
                .rd(ex_uop.rd),
                .fs1(fwd_fs1), .fs2(fwd_fs2), .fs3(fwd_fs3),
                .rs1(fwd_rs1),
                .fast_busy(fpu_fast_busy),
                .fast_valid(fpu_fast_valid),
                .fast_to_gpr(fpu_fast_to_gpr),
                .fast_gpr_res(fpu_fast_gpr_res),
                .fast_fpu_res(fpu_fast_fpu_res),
                .fast_fflags(fpu_fast_fflags),
                .fast_rd(fpu_fast_rd),
                .fma_s_valid(fma_s_valid), .fma_s_res(fma_s_res), .fma_s_fflags(fma_s_fflags), .fma_s_rd(fma_s_rd), .fma_s_in_busy(fma_s_in_busy),
                .fma_d_valid(fma_d_valid), .fma_d_res(fma_d_res), .fma_d_fflags(fma_d_fflags), .fma_d_rd(fma_d_rd),
                .div_s_busy(fdiv_s_busy), .div_s_done(fdiv_s_done), .div_s_res(fdiv_s_res), .div_s_fflags(fdiv_s_fflags), .div_s_rd(fdiv_s_rd),
                .div_d_busy(fdiv_d_busy), .div_d_done(fdiv_d_done), .div_d_cvt_busy(fdiv_d_cvt_busy), .div_d_res(fdiv_d_res), .div_d_fflags(fdiv_d_fflags), .div_d_rd(fdiv_d_rd)
            );
        end
    endgenerate

    // ---- Track in-flight async units (for precise traps, CSRs, and WAW/RAW hazards) ----
    // Simplified, rock-solid rule for apex v1:
    //   - Pipelined FMA ops run concurrently (1 op/cycle!) while `fp_busy[rd]` tracks them!
    //   - For `div`, `mul`, `fdiv_s`, `fdiv_d`: `mul_pending`/`div_pending` hold cleanly until
    //     their single-cycle writeback fires!
    //   - Actually for maximum IPC with zero writeback port conflicts:
    //     Use a clean 1-entry pending flag for `div`/`fdiv_s`/`fdiv_d`, and keep `mul_valid_out`
    //     (1 cycle) and `fma_s_valid`/`fma_d_valid` pipelined with a **2-bit priority WB mux**
    //     (plus a small 2-entry skid or simple `stall_on_async_wb`!).
    //     WAIT: To guarantee ZERO dropped FP writebacks when FMA-S, FMA-D, and FDIV all finish
    //     on the same cycle: simply let **FMA-S, FMA-D, FDIV-S, and FDIV-D each have their OWN
    //     independent write port on the 32x64 FP regfile** (in LUTRAM/FFs, multi-write is just a mux
    //     on each reg's D input!), AND let **MUL, DIV, and pipeline WB** serialize cleanly!
    //     OH, BRILLIANT!! With FF-based 32x64 FPR (only 2,048 FFs!), writing FMA-S + FMA-D +
    //     FDIV-S + FDIV-D + MEM/WB simultaneously takes **zero stall cycles and zero skid buffers**!
    //     And because `fp_busy` blocks issuing a second writer to the same `rd`, two units
    //     **never** write the same `rd` on the same cycle!

    logic        fma_s_inflight;
    logic [2:0]  fma_s_cnt; // up to 3 in flight (just check pipe depth)
    logic        fma_d_inflight;
    wire fpu_fast_gpr_done = fpu_fast_valid && fpu_fast_to_gpr;
    wire fpu_fast_fpr_done = fpu_fast_valid && !fpu_fast_to_gpr;
    logic        any_fp_async_busy;
    assign any_fp_async_busy = (fp_busy != 32'd0) || fpu_fast_busy || fdiv_s_busy || fdiv_d_busy || fma_s_valid || fma_d_valid;

    // Wait: for exact **mul/div** in v1 (fast & zero bugs):
    // Track `ex_mul_busy` (2 cycles) and `div_busy`! Issue mul/div as soon as free;
    // serialize `mul` & `div` with a clean `md_busy` flag (only stall if a dependent instr
    // or another mul/div or CSR/trap arrives!).
    logic        mul_pending;
    logic        div_pending;
    logic        fgpr_pending;
    logic [4:0]  mul_pend_rd;
    logic [4:0]  div_pend_rd;
    logic [4:0]  fgpr_pend_rd;
    wire any_int_async_busy = mul_pending || div_pending || fgpr_pending || mul_valid_out || div_done || fpu_fast_gpr_done;

    // ---- Effective address & alignment check (EX stage) ----
    wire [31:0] eff_addr = fwd_rs1 + ((ex_uop.unit == UNIT_AMO) ? 32'd0 : ex_uop.imm);
    logic       addr_misaligned;
    logic       mem_4b_double; // 4B-aligned (non-8B-aligned) FLD/FSD

    always_comb begin
        addr_misaligned = 1'b0;
        mem_4b_double   = 1'b0;
        if (ex_uop.unit == UNIT_AMO) begin
            addr_misaligned = (eff_addr[1:0] != 2'b00);
        end
        else if (ex_uop.unit inside {UNIT_LOAD, UNIT_STR}) begin
            case (ex_uop.mem_size)
                MEM_HALF, MEM_UHALF: addr_misaligned = eff_addr[0];
                MEM_WORD:            addr_misaligned = (eff_addr[1:0] != 2'b00);
                MEM_DOUBLE: begin
                    addr_misaligned = (eff_addr[1:0] != 2'b00);
                    mem_4b_double   = (eff_addr[2:0] == 3'b100);
                end
                default: addr_misaligned = 1'b0;
            endcase
        end
    end

    // Store byte enable & shifted write data
    logic [7:0]  ex_store_mask;
    logic [63:0] ex_store_data;
    always_comb begin
        ex_store_mask = 8'h00;
        ex_store_data = 64'd0;
        if (ex_uop.unit == UNIT_AMO) begin
            ex_store_mask = eff_addr[2] ? 8'hF0 : 8'h0F;
            ex_store_data = {fwd_rs2, fwd_rs2};
        end
        else if (ex_uop.mem_fp && ex_uop.mem_size == MEM_DOUBLE) begin
            if (eff_addr[2]) begin
                // 4B-aligned FSD: first beat writes low 32 bits to upper half of beat!
                ex_store_mask = 8'hF0;
                ex_store_data = {fwd_fs2[31:0], fwd_fs2[31:0]};
            end
            else begin
                ex_store_mask = 8'hFF;
                ex_store_data = fwd_fs2;
            end
        end
        else if (ex_uop.mem_fp) begin
            // FSW writes raw lower 32 bits without NaN-box check
            ex_store_mask = eff_addr[2] ? 8'hF0 : 8'h0F;
            ex_store_data = {fwd_fs2[31:0], fwd_fs2[31:0]};
        end
        else begin
            case (ex_uop.mem_size)
                MEM_BYTE: begin
                    ex_store_mask = 8'h01 << eff_addr[2:0];
                    ex_store_data = {8{fwd_rs2[7:0]}};
                end
                MEM_HALF: begin
                    ex_store_mask = 8'h03 << {eff_addr[2:1], 1'b0};
                    ex_store_data = {4{fwd_rs2[15:0]}};
                end
                default: begin
                    ex_store_mask = eff_addr[2] ? 8'hF0 : 8'h0F;
                    ex_store_data = {fwd_rs2, fwd_rs2};
                end
            endcase
        end
    end

    // ---- Load data extraction (MEM2 stage) ----
    logic [31:0] load_int_val;
    logic [63:0] load_fp_val;
    wire [63:0] shifted_rdata = dc_resp_rdata >> {m2_addr[2:0], 3'b000};
    wire [31:0] rdata_word    = m2_addr[2] ? dc_resp_rdata[63:32] : dc_resp_rdata[31:0];

    always_comb begin
        load_int_val = rdata_word;
        case (m2_uop.mem_size)
            MEM_BYTE:  load_int_val = {{24{shifted_rdata[7]}}, shifted_rdata[7:0]};
            MEM_UBYTE: load_int_val = {24'd0, shifted_rdata[7:0]};
            MEM_HALF:  load_int_val = {{16{shifted_rdata[15]}}, shifted_rdata[15:0]};
            MEM_UHALF: load_int_val = {16'd0, shifted_rdata[15:0]};
            default:   load_int_val = rdata_word;
        endcase
        if (m2_uop.mem_size == MEM_DOUBLE) begin
            // For 4B-aligned FLD, high word arrives in beat+1 word 0 (dc_resp_rdata[31:0]).
            load_fp_val = m2_addr[2] ? {dc_resp_rdata[31:0], m2_fld_lo} : dc_resp_rdata;
        end
        else begin
            load_fp_val = box_s(rdata_word);
        end
    end

    // ---- Hazard / stall / redirect logic ----
    // 1. MEM2 stall: waiting for D-cache, 4B-aligned FLD/FSD high word, WFI, or fence.i.
    wire m2_dcache_active   = m2_valid && !m2_exc && m2_waiting_dc;
    wire m2_dc_fault        = m2_dcache_active && dc_resp_done && dc_resp_error;
    wire m2_dhi_need_launch = m2_dcache_active && dc_resp_done && !dc_resp_error
                              && m2_uop.mem_size == MEM_DOUBLE && m2_addr[2] && !m2_dhi_phase;
    wire m2_wfi_hold        = m2_valid && !m2_exc && m2_is_wfi && !irq_local_pending;
    // Keep stalling until phase 1 (ic_inv_done) completes; dc_clean_done only advances phase 0->1.
    wire m2_fencei_hold     = m2_valid && !m2_exc && m2_is_fencei
                              && (!m2_fencei_phase || !ic_inv_done);

    wire mem2_stall = (m2_dcache_active && !dc_resp_done)
                      || m2_dhi_need_launch
                      || m2_dc_fault
                      || m2_wfi_hold
                      || m2_fencei_hold;

    // 2. MEM1 replay: hold MEM1 and reissue if D-cache did not accept its request.
    wire m2_take_exc   = m2_valid && !mem2_stall && m2_exc;
    wire m2_irq_here   = m2_valid && !mem2_stall && !m2_exc && !m2_waiting_dc && !m2_is_wfi && !m2_is_fencei
                         && !(m2_uop.unit == UNIT_SYS && (m2_uop.sys_op inside {SYS_MRET, SYS_CSR}))
                         && !mem_waiting_dc
                         && !any_fp_async_busy && !any_int_async_busy
                         && irq_pending_q;
    wire ex_irq_here   = !m2_valid && !mem_valid && ex_valid && !ex_fault && !ex_uop.illegal
                         && !(ex_uop.unit == UNIT_SYS && (ex_uop.sys_op inside {SYS_MRET, SYS_CSR, SYS_WFI}))
                         && !any_fp_async_busy && !any_int_async_busy
                         && irq_pending_q;
    wire mem_take_irq  = m2_irq_here || ex_irq_here;
    wire mret_en_w     = m2_valid && !mem2_stall && !m2_exc && !m2_irq_here
                         && (m2_uop.unit == UNIT_SYS) && (m2_uop.sys_op == SYS_MRET);
    wire fencei_redir_w = m2_valid && !m2_exc && m2_is_fencei && m2_fencei_phase && ic_inv_done;
    wire pipe_kill     = m2_take_exc || mem_take_irq || mret_en_w || fencei_redir_w;

    wire mem1_reissue  = mem_valid && !mem_exc && mem_waiting_dc && !dc_req_taken_q && !mem2_stall && !pipe_kill;
    wire ex_mem1_dhi_haz = mem_valid && !mem_exc && mem_dhi_pending;
    wire ex_mem1_exc_haz = mem_valid && mem_exc;
    wire ex_irq_mem_block = irq_pending_q && !any_fp_async_busy && !any_int_async_busy
                            && ex_valid && (ex_uop.unit inside {UNIT_LOAD, UNIT_STR, UNIT_AMO});

    // 3. EX stall (checks both MEM1 and MEM2 for load-use, FP load-use, and SYS serialization)
    wire ex_uses_rs1_dep = ex_valid && ex_uop.uses_rs1 && (ex_uop.rs1 != 5'd0);
    wire ex_uses_rs2_dep = ex_valid && ex_uop.uses_rs2 && (ex_uop.rs2 != 5'd0);
    wire m1_slow_rd      = mem_valid && !mem_exc && mem_uop.writes_rd && (mem_uop.rd != 5'd0)
                           && (mem_uop.unit inside {UNIT_LOAD, UNIT_AMO, UNIT_SYS, UNIT_FPU});
    wire m2_slow_rd      = m2_valid && !m2_exc && m2_uop.writes_rd && (m2_uop.rd != 5'd0)
                           && (m2_uop.unit inside {UNIT_LOAD, UNIT_AMO, UNIT_SYS, UNIT_FPU});
    wire ex_mem_int_haz  = (m1_slow_rd && ((ex_uses_rs1_dep && ex_uop.rs1 == mem_uop.rd)
                                        || (ex_uses_rs2_dep && ex_uop.rs2 == mem_uop.rd)))
                        || (m2_slow_rd && ((ex_uses_rs1_dep && ex_uop.rs1 == m2_uop.rd)
                                        || (ex_uses_rs2_dep && ex_uop.rs2 == m2_uop.rd)));
    wire m1_any_rd       = mem_valid && !mem_exc && mem_uop.writes_rd && (mem_uop.rd != 5'd0);
    wire m2_any_rd       = m2_valid && !m2_exc && m2_uop.writes_rd && (m2_uop.rd != 5'd0);
    // Block async GPR writers (MUL/DIV/fast-FPU-to-GPR) behind any older writer to the same rd
    // in MEM1 or MEM2 so the faster async port cannot be overwritten by the older WB.
    wire ex_md_waw_mem   = ex_valid && ((ex_uop.unit inside {UNIT_MUL, UNIT_DIV}) || (ex_uop.unit == UNIT_FPU))
                           && ex_uop.writes_rd && (ex_uop.rd != 5'd0)
                           && ((m1_any_rd && mem_uop.rd == ex_uop.rd)
                            || (m2_any_rd && m2_uop.rd == ex_uop.rd));
    wire ex_md_haz       = (mul_pending && mul_pend_rd != 5'd0 &&
                              ((ex_uses_rs1_dep && ex_uop.rs1 == mul_pend_rd)
                            || (ex_uses_rs2_dep && ex_uop.rs2 == mul_pend_rd)
                            || (ex_valid && ex_uop.writes_rd && ex_uop.rd == mul_pend_rd)
                            || (ex_valid && ex_uop.unit inside {UNIT_MUL, UNIT_DIV})))
                        || (div_pending && div_pend_rd != 5'd0 &&
                              ((ex_uses_rs1_dep && ex_uop.rs1 == div_pend_rd)
                            || (ex_uses_rs2_dep && ex_uop.rs2 == div_pend_rd)
                            || (ex_valid && ex_uop.writes_rd && ex_uop.rd == div_pend_rd)
                            || (ex_valid && ex_uop.unit inside {UNIT_MUL, UNIT_DIV})))
                        || (fgpr_pending && fgpr_pend_rd != 5'd0 &&
                              ((ex_uses_rs1_dep && ex_uop.rs1 == fgpr_pend_rd)
                            || (ex_uses_rs2_dep && ex_uop.rs2 == fgpr_pend_rd)
                            || (ex_valid && ex_uop.writes_rd && ex_uop.rd == fgpr_pend_rd)))
                        || (fgpr_pending && ex_valid && ex_uop.unit == UNIT_FPU && ex_uop.writes_rd);
    wire ex_md_struct    = ex_valid && (ex_uop.unit inside {UNIT_MUL, UNIT_DIV}) && (mul_pending || div_pending || div_busy);

    // FP scoreboard hazard (check RAW and WAW on fp_busy)
    wire ex_fp_src_busy  = (ex_uop.fpu_uses_fs1 && fp_busy[ex_uop.rs1])
                        || (ex_uop.fpu_uses_fs2 && fp_busy[ex_uop.rs2])
                        || (ex_uop.fpu_uses_fs3 && fp_busy[ex_uop.rs3]);
    wire ex_fp_dst_busy  = (ex_uop.fpu_writes_fd && fp_busy[ex_uop.rd]);
    // Stall FCVT.S.D and FCVT.W/WU.* while single-precision div/sqrt is active (shared fcvt.s.d + rsh54).
    // With LITE_FPU, apex_fpu_lite handles one FP op at a time so stall all UNIT_FPU ops while busy.
    wire ex_fdiv_struct  = LITE_FPU
                           ? (ex_valid && (ex_uop.unit == UNIT_FPU) && fpu_fast_busy)
                           : (ex_valid && (ex_uop.unit == UNIT_FPU)
                              && (((ex_uop.fpu_op inside {FOP_FDIV, FOP_FSQRT}) && fdiv_d_busy)
                               || ((ex_uop.fpu_op inside {FOP_FCVT_S_D, FOP_FCVT_W_F, FOP_FCVT_WU_F}) && fdiv_d_cvt_busy)
                               || (ex_uop.fpu_double && (ex_uop.fpu_op inside {FOP_FMADD, FOP_FMSUB, FOP_FNMSUB, FOP_FNMADD, FOP_FADD, FOP_FSUB, FOP_FMUL}) && fma_s_in_busy)));
    // Also wait if CSR/SYS instruction arrives while async FPU/mul/div is in flight
    wire ex_sys_drain    = ex_valid && (ex_uop.unit == UNIT_SYS || ex_uop.illegal || ex_fault)
                           && (any_fp_async_busy || any_int_async_busy);
    // Wait if MEM1 or MEM2 holds an FP load writing the reg EX reads/writes
    wire m1_fp_pend      = mem_valid && !mem_exc && mem_uop.fpu_writes_fd;
    wire m2_fp_pend      = m2_valid && !m2_exc && m2_uop.fpu_writes_fd;
    wire ex_mem_fp_haz   = (m1_fp_pend && ((ex_uop.fpu_uses_fs1 && ex_uop.rs1 == mem_uop.rd)
                                        || (ex_uop.fpu_uses_fs2 && ex_uop.rs2 == mem_uop.rd)
                                        || (ex_uop.fpu_uses_fs3 && ex_uop.rs3 == mem_uop.rd)
                                        || (ex_uop.fpu_writes_fd && ex_uop.rd == mem_uop.rd)))
                        || (m2_fp_pend && ((ex_uop.fpu_uses_fs1 && ex_uop.rs1 == m2_uop.rd)
                                        || (ex_uop.fpu_uses_fs2 && ex_uop.rs2 == m2_uop.rd)
                                        || (ex_uop.fpu_uses_fs3 && ex_uop.rs3 == m2_uop.rd)
                                        || (ex_uop.fpu_writes_fd && ex_uop.rd == m2_uop.rd)));
    wire ex_wb_collide   = (mul_valid_out || div_done) && ex_valid && (ex_uop.unit inside {UNIT_MUL, UNIT_DIV});

    // Exact CSR visibility: stall EX when MEM1 or MEM2 holds a SYSTEM instruction.
    wire ex_mem_sys_haz  = (mem_valid && (mem_uop.unit == UNIT_SYS))
                        || (m2_valid && (m2_uop.unit == UNIT_SYS));

    // Exclude FPU/MUL/DIV/SYS-only stall terms from dc_ex_stall so apex_fpu_lite never
    // drives dc_req_valid or u_dcache CE pins (mutually exclusive units in scalar core).
    wire dc_ex_stall = mem2_stall || mem1_reissue || ex_mem1_dhi_haz || ex_mem1_exc_haz
                       || ex_mem_sys_haz || ex_irq_mem_block
                       || (ex_valid && (ex_mem_int_haz || ex_md_haz
                                     || (ex_uop.mem_fp && (ex_fp_src_busy || ex_fp_dst_busy))
                                     || ex_mem_fp_haz));

    (* max_fanout = 32 *) logic ex_stall_int;
    assign ex_stall_int = mem2_stall || mem1_reissue || ex_mem1_dhi_haz || ex_mem1_exc_haz
                          || ex_mem_sys_haz || ex_irq_mem_block
                          || (ex_valid && (
                              ex_mem_int_haz || ex_md_haz || ex_md_waw_mem || ex_md_struct ||
                              ex_fp_src_busy || ex_fp_dst_busy || ex_fdiv_struct ||
                              ex_sys_drain || ex_mem_fp_haz || ex_wb_collide
                          ));
    assign ex_stall = ex_stall_int;
    assign id_stall = ex_stall_int;

    // Issue signals (fire exactly once when EX advances!)
    wire ex_advances = ex_valid && !ex_stall;
    wire ex_is_valid_op = ex_advances && !ex_fault && !ex_uop.illegal;

    assign trap_en    = m2_take_exc || mem_take_irq;
    assign trap_pc    = m2_take_exc ? m2_pc : (m2_irq_here ? m2_pc : ex_pc);
    assign trap_cause = m2_take_exc ? m2_exc_cause : irq_cause;
    assign trap_val   = m2_take_exc ? m2_exc_val : 32'd0;
    assign mret_en    = mret_en_w;

    assign trap_redirect   = trap_en;
    assign mret_redirect   = mret_en;
    assign fencei_redirect = fencei_redir_w;
    assign ex_redirect     = !mem2_stall && !pipe_kill && mem_br_redir;

    assign any_redirect = pipe_kill || ex_redirect;
    assign redirect_pc  = trap_redirect   ? mtvec_out :
                          mret_redirect   ? mepc_out :
                          fencei_redirect ? (m2_pc + 32'd4) :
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

    // Issue mul/div/fpu exactly once when advancing out of EX
    assign mul_issue = ex_is_valid_op && (ex_uop.unit == UNIT_MUL) && !any_redirect;
    assign div_issue = ex_is_valid_op && (ex_uop.unit == UNIT_DIV) && !any_redirect;
    assign fpu_issue = ex_is_valid_op && (ex_uop.unit == UNIT_FPU) && !any_redirect;

    // D-cache request outputs: MEM2 high word > MEM1 replay > EX new launch
    wire ex_mem_op   = ex_valid && !ex_fault && !ex_uop.illegal && !dc_ex_stall
                       && (ex_uop.unit inside {UNIT_LOAD, UNIT_STR, UNIT_AMO})
                       && !addr_misaligned && !any_redirect;
    assign dc_req_valid  = m2_dhi_need_launch || mem1_reissue || ex_mem_op;
    assign dc_req_write  = m2_dhi_need_launch ? (m2_uop.unit == UNIT_STR) : mem1_reissue ? (mem_uop.unit == UNIT_STR) : (ex_uop.unit == UNIT_STR);
    assign dc_req_addr   = m2_dhi_need_launch ? (m2_addr + 32'd4) : mem1_reissue ? mem_addr : eff_addr;
    assign dc_req_mask   = m2_dhi_need_launch ? 8'h0F : mem1_reissue ? mem_mask : ex_store_mask;
    assign dc_req_wdata  = m2_dhi_need_launch ? {m2_fsd_hi, m2_fsd_hi} : mem1_reissue ? mem_wdata : ex_store_data;
    assign dc_req_is_amo = m2_dhi_need_launch ? 1'b0 : mem1_reissue ? (mem_uop.unit == UNIT_AMO) : (ex_uop.unit == UNIT_AMO);
    assign dc_req_amo_op = mem1_reissue ? mem_uop.amo_op : ex_uop.amo_op;
    assign dc_req_clean  = m2_valid && !m2_exc && m2_is_fencei && !m2_fencei_phase;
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
            if (finish_on_wfi && m2_valid && !m2_exc && m2_is_wfi && mie_zero) begin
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

    assign ic_inv_req    = m2_valid && !m2_exc && m2_is_fencei && m2_fencei_phase;

    // CSR read/write signals: MEM2 commit owns csr_addr over a stalled younger EX SYS op.
    assign csr_addr  = (m2_valid && (m2_uop.unit == UNIT_SYS) && (m2_uop.sys_op == SYS_CSR))
                       ? m2_uop.csr_addr : ex_uop.csr_addr;
    wire   m2_is_csr = m2_valid && !mem2_stall && !m2_exc && !m2_irq_here
                       && (m2_uop.unit == UNIT_SYS) && (m2_uop.sys_op == SYS_CSR);
    assign csr_we    = m2_is_csr && m2_csr_legal
                       && ((m2_uop.csr_op == CSR_RW) || (m2_uop.rs1 != 5'd0));
    assign csr_op    = m2_uop.csr_op;
    assign csr_wdata = m2_csr_wdata;

    // Retire count (for minstret)
    wire m2_commit = m2_valid && !mem2_stall && !m2_take_exc && !m2_irq_here;
    assign retire_count = m2_commit ? 2'd1 : 2'd0;

    // FP status flags (accumulate from ALL completing FP ops simultaneously!)
    assign fflags_we  = (wb_valid && wb_fflags_we)
                      || fpu_fast_valid || fma_s_valid || fma_d_valid || fdiv_s_done || fdiv_d_done;
    assign fflags_set = (wb_valid && wb_fflags_we ? wb_fflags : 5'd0)
                      | (fpu_fast_valid ? fpu_fast_fflags : 5'd0)
                      | (fma_s_valid ? fma_s_fflags : 5'd0)
                      | (fma_d_valid ? fma_d_fflags : 5'd0)
                      | (fdiv_s_done ? fdiv_s_fflags : 5'd0)
                      | (fdiv_d_done ? fdiv_d_fflags : 5'd0);
    assign fp_dirty   = (wb_valid && (wb_writes_fd || wb_fp_dirty))
                      || fpu_fast_fpr_done || fma_s_valid || fma_d_valid || fdiv_s_done || fdiv_d_done;

    // Halted/flushed for Prism's system halt detection (Wait: Prism only halts on WFI with mie=0?
    // Check Base: halt stays 0 unless explicitly halted; testbenches check WFI/tohost!)
    assign halted  = verification_halted;
    assign flushed = verification_halted && halt_cleaned;

    // ---- Fetch engine (decoupled IF1 -> IF2 -> 4-entry FQ) ----
    // ic_req_en/ic_req_pc never read id_stall, ex_stall, mem_stall, dcache, br_taken, or any_redirect.
    wire if2_miss      = ic_resp_valid && !ic_resp_hit && !ic_resp_fault;
    wire if2_ok        = ic_resp_valid && (ic_resp_hit || ic_resp_fault);
    wire fq_has_space  = (fq_count <= 3'd2); // room for 1 in IF2 + 1 in IF1
    wire if2_push_en   = if2_ok && !ic_drop_q && fq_has_space;
    wire fq_pop_en     = !id_stall && !any_redirect && id_valid;
    wire if2_pred_jmp  = if2_push_en && !ic_resp_fault && bp_pred_taken;
    wire if1_can_issue = fq_has_space && ic_ready && !if2_miss && !ic_inv_req;

    assign ic_req_en   = if2_pred_jmp ? ic_ready : if1_can_issue;
    assign ic_req_pc   = if2_pred_jmp ? bp_pred_target : pc_f1;

    // ---- Register file writes & reads ----
    // Async GPR completions: prioritize MUL / DIV over WB (ex_wb_collide guarantees no issue collision)
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int i = 0; i < 32; i++) begin
                gpr[i] <= 32'd0;
                fpr[i] <= 64'd0;
            end
            fp_busy <= 32'd0;
        end
        else begin
            // GPR writes
            if (wb_valid && wb_writes_rd && wb_rd != 5'd0) begin
                gpr[wb_rd] <= wb_rd_val;
            end
            if (mul_valid_out && mul_rd_out != 5'd0) begin
                gpr[mul_rd_out] <= mul_res_out;
            end
            if (div_done && div_rd_out != 5'd0) begin
                gpr[div_rd_out] <= div_res_out;
            end

            // FPR writes (independent ports -> ZERO stalls on simultaneous completions!)
            if (wb_valid && wb_writes_fd) begin
                fpr[wb_fd] <= wb_fd_val;
            end
            if (fma_s_valid) begin
                fpr[fma_s_rd]     <= fma_s_res;
                fp_busy[fma_s_rd] <= 1'b0;
            end
            if (fma_d_valid) begin
                fpr[fma_d_rd]     <= fma_d_res;
                fp_busy[fma_d_rd] <= 1'b0;
            end
            if (fdiv_s_done) begin
                fpr[fdiv_s_rd]     <= fdiv_s_res;
                fp_busy[fdiv_s_rd] <= 1'b0;
            end
            if (fdiv_d_done) begin
                fpr[fdiv_d_rd]     <= fdiv_d_res;
                fp_busy[fdiv_d_rd] <= 1'b0;
            end

            // Set scoreboard bit when issuing pipelined/iterative FP op (after clears so issue wins?
            // ex_fp_dst_busy prevents issuing while busy, so clear & set are always different regs!)
            if (fpu_issue && ex_uop.fpu_writes_fd) begin
                fp_busy[ex_uop.rd] <= 1'b1;
            end
            if (fpu_fast_fpr_done) begin
                fpr[fpu_fast_rd]     <= fpu_fast_fpu_res;
                fp_busy[fpu_fast_rd] <= 1'b0;
            end
            if (fpu_fast_gpr_done && fpu_fast_rd != 5'd0) begin
                gpr[fpu_fast_rd] <= fpu_fast_gpr_res;
            end
        end
    end

    // ---- Main pipeline sequential logic ----
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            pc_f1           <= RESET_PC;
            fq_head         <= '0;
            fq_tail         <= '0;
            fq_count        <= '0;
            ic_drop_q       <= 1'b0;
            for (int i = 0; i < FQ_DEPTH; i++) begin
                fq[i] <= '0;
            end
            ex_valid       <= 1'b0;
            ex_pc          <= '0;
            ex_uop         <= '0;
            ex_fault       <= 1'b0;
            ex_pred_taken  <= 1'b0;
            ex_pred_target <= '0;
            ex_pred_ghr    <= '0;
            ex_rs1_val     <= '0;
            ex_rs2_val     <= '0;
            ex_fwd1_sel    <= FWD_REG;
            ex_fwd2_sel    <= FWD_REG;
            ex_fs1_val     <= '0;
            ex_fs2_val     <= '0;
            ex_fs3_val     <= '0;
            mem_valid      <= 1'b0;
            mem_pc         <= '0;
            mem_uop        <= '0;
            mem_exc        <= 1'b0;
            mem_exc_cause  <= '0;
            mem_exc_val    <= '0;
            mem_res        <= '0;
            mem_fpu_res    <= '0;
            mem_fflags     <= '0;
            mem_addr       <= '0;
            mem_waiting_dc <= 1'b0;
            mem_dhi_pending <= 1'b0;
            mem_mask       <= '0;
            mem_wdata      <= '0;
            mem_dhi_phase  <= 1'b0;
            mem_fld_lo     <= '0;
            mem_fsd_hi     <= '0;
            mem_csr_legal  <= 1'b0;
            mem_csr_wdata  <= '0;
            mem_is_wfi     <= 1'b0;
            mem_is_fencei  <= 1'b0;
            mem_fencei_phase <= 1'b0;
            m2_valid       <= 1'b0;
            m2_pc          <= '0;
            m2_uop         <= '0;
            m2_exc         <= 1'b0;
            m2_exc_cause   <= '0;
            m2_exc_val     <= '0;
            m2_res         <= '0;
            m2_fpu_res     <= '0;
            m2_fflags      <= '0;
            m2_addr        <= '0;
            m2_waiting_dc  <= 1'b0;
            m2_dhi_phase   <= 1'b0;
            m2_fld_lo      <= '0;
            m2_fsd_hi      <= '0;
            m2_csr_legal   <= 1'b0;
            m2_csr_wdata   <= '0;
            m2_is_wfi      <= 1'b0;
            m2_is_fencei   <= 1'b0;
            m2_fencei_phase <= 1'b0;
            irq_pending_q  <= 1'b0;
            mem_br_redir      <= 1'b0;
            mem_br_target     <= 32'd0;
            mem_bp_upd_en     <= 1'b0;
            mem_bp_upd_pc     <= 32'd0;
            mem_bp_upd_is_cond   <= 1'b0;
            mem_bp_upd_is_call   <= 1'b0;
            mem_bp_upd_is_ret    <= 1'b0;
            mem_bp_upd_is_uncond <= 1'b0;
            mem_bp_upd_taken     <= 1'b0;
            mem_bp_upd_target    <= 32'd0;
            mem_bp_upd_ghr       <= '0;
            wb_valid       <= 1'b0;
            wb_writes_rd   <= 1'b0;
            wb_rd          <= '0;
            wb_rd_val      <= '0;
            wb_writes_fd   <= 1'b0;
            wb_fd          <= '0;
            wb_fd_val      <= '0;
            wb_fflags_we   <= 1'b0;
            wb_fflags      <= '0;
            wb_fp_dirty    <= 1'b0;
            mul_pending    <= 1'b0;
            div_pending    <= 1'b0;
            fgpr_pending   <= 1'b0;
            mul_pend_rd    <= '0;
            div_pend_rd    <= '0;
            fgpr_pend_rd   <= '0;
        end
        else begin
            irq_pending_q <= irq_pending;
            if (pipe_kill || !mem2_stall) begin
                mem_br_redir  <= 1'b0;
                mem_bp_upd_en <= 1'b0;
            end
            // Async mul/div/fast-FPU-to-GPR pending tracking
            if (mul_valid_out)     mul_pending  <= 1'b0;
            if (div_done)          div_pending  <= 1'b0;
            if (fpu_fast_gpr_done) fgpr_pending <= 1'b0;
            if (mul_issue) begin
                mul_pending <= 1'b1;
                mul_pend_rd <= ex_uop.rd;
            end
            if (div_issue) begin
                div_pending <= 1'b1;
                div_pend_rd <= ex_uop.rd;
            end
            if (fpu_issue && ex_uop.writes_rd) begin
                fgpr_pending <= 1'b1;
                fgpr_pend_rd <= ex_uop.rd;
            end

            // IF1 PC + decoupled fetch queue update
            if (any_redirect) begin
                ic_drop_q <= 1'b1;
                pc_f1     <= redirect_pc;
                fq_head   <= '0;
                fq_tail   <= '0;
                fq_count  <= '0;
                ex_valid  <= 1'b0;
                if (pipe_kill) begin
                    mem_valid <= 1'b0;
                    m2_valid  <= 1'b0;
                end
            end
            else begin
                if (ic_drop_q) begin
                    ic_drop_q <= 1'b0;
                end

                if (if2_miss) begin
                    if (!ic_drop_q) begin
                        pc_f1 <= ic_resp_pc;
                    end
                end
                else if (if2_ok && !fq_has_space) begin
                    if (!ic_drop_q) begin
                        pc_f1 <= ic_resp_pc;
                    end
                end
                else if (if2_pred_jmp) begin
                    pc_f1 <= ic_ready ? (bp_pred_target + 32'd4) : bp_pred_target;
                end
                else if (if1_can_issue) begin
                    pc_f1 <= pc_f1 + 32'd4;
                end

                if (fq_pop_en) begin
                    fq_head <= fq_head + FQ_PTR_W'(1);
                end
                fq_count <= fq_count + {2'b00, if2_push_en} - {2'b00, fq_pop_en};
            end

            // Write FQ entries outside any_redirect so ex_stall never drives fq_reg/CE.
            if (if2_push_en) begin
                fq[fq_tail].pc          <= ic_resp_pc;
                fq[fq_tail].inst        <= ic_resp_pc[2] ? ic_resp_pair[63:32] : ic_resp_pair[31:0];
                fq[fq_tail].fault       <= ic_resp_fault;
                fq[fq_tail].pred_taken  <= bp_pred_taken && !ic_resp_fault;
                fq[fq_tail].pred_target <= bp_pred_target;
                fq[fq_tail].pred_ghr    <= bp_pred_ghr;
                if (!any_redirect) begin
                    fq_tail <= fq_tail + FQ_PTR_W'(1);
                end
            end

            // ID -> EX latch (with WB and async-completion forwarding!)
            if (any_redirect) begin
                ex_valid    <= 1'b0;
                ex_fwd1_sel <= FWD_REG;
                ex_fwd2_sel <= FWD_REG;
            end
            else if (!ex_stall) begin
                logic nm1_ok, nm2_ok, nw_ok;
                nm1_ok = ex_valid && !ex_fault && !ex_uop.illegal && ex_uop.writes_rd && (ex_uop.rd != 5'd0)
                         && (ex_uop.unit inside {UNIT_ALU, UNIT_BR});
                nm2_ok = mem_valid && !mem_exc && mem_uop.writes_rd && (mem_uop.rd != 5'd0)
                         && (mem_uop.unit inside {UNIT_ALU, UNIT_BR});
                nw_ok  = m2_commit && m2_uop.writes_rd && (m2_uop.rd != 5'd0);

                ex_valid       <= id_valid;
                ex_pc          <= id_pc;
                ex_uop         <= id_uop;
                ex_fault       <= id_fault;
                ex_pred_taken  <= id_pred_taken;
                ex_pred_target <= id_pred_target;
                ex_pred_ghr    <= id_pred_ghr;

                ex_fwd1_sel <= (id_uop.rs1 == 5'd0) ? FWD_REG :
                               (nm1_ok && ex_uop.rd == id_uop.rs1) ? FWD_M1 :
                               (nm2_ok && mem_uop.rd == id_uop.rs1) ? FWD_M2 :
                               (nw_ok && m2_uop.rd == id_uop.rs1) ? FWD_WB :
                               FWD_REG;
                ex_fwd2_sel <= (id_uop.rs2 == 5'd0) ? FWD_REG :
                               (nm1_ok && ex_uop.rd == id_uop.rs2) ? FWD_M1 :
                               (nm2_ok && mem_uop.rd == id_uop.rs2) ? FWD_M2 :
                               (nw_ok && m2_uop.rd == id_uop.rs2) ? FWD_WB :
                               FWD_REG;

                // Read GPRs with same-edge bypass from WB/MUL/DIV/fast-FPU
                ex_rs1_val <= (id_uop.rs1 == 5'd0) ? 32'd0 :
                              (fpu_fast_gpr_done && fpu_fast_rd == id_uop.rs1) ? fpu_fast_gpr_res :
                              (div_done      && div_rd_out == id_uop.rs1) ? div_res_out :
                              (mul_valid_out && mul_rd_out == id_uop.rs1) ? mul_res_out :
                              (wb_valid && wb_writes_rd && wb_rd == id_uop.rs1) ? wb_rd_val :
                              gpr[id_uop.rs1];
                ex_rs2_val <= (id_uop.rs2 == 5'd0) ? 32'd0 :
                              (fpu_fast_gpr_done && fpu_fast_rd == id_uop.rs2) ? fpu_fast_gpr_res :
                              (div_done      && div_rd_out == id_uop.rs2) ? div_res_out :
                              (mul_valid_out && mul_rd_out == id_uop.rs2) ? mul_res_out :
                              (wb_valid && wb_writes_rd && wb_rd == id_uop.rs2) ? wb_rd_val :
                              gpr[id_uop.rs2];

                // Read FPRs with same-edge bypass from WB / fast-FPU / FMA / FDIV
                ex_fs1_val <= (fdiv_d_done && fdiv_d_rd == id_uop.rs1) ? fdiv_d_res :
                              (fdiv_s_done && fdiv_s_rd == id_uop.rs1) ? fdiv_s_res :
                              (fma_d_valid && fma_d_rd  == id_uop.rs1) ? fma_d_res :
                              (fma_s_valid && fma_s_rd  == id_uop.rs1) ? fma_s_res :
                              (fpu_fast_fpr_done && fpu_fast_rd == id_uop.rs1) ? fpu_fast_fpu_res :
                              (wb_valid && wb_writes_fd && wb_fd == id_uop.rs1) ? wb_fd_val :
                              fpr[id_uop.rs1];
                ex_fs2_val <= (fdiv_d_done && fdiv_d_rd == id_uop.rs2) ? fdiv_d_res :
                              (fdiv_s_done && fdiv_s_rd == id_uop.rs2) ? fdiv_s_res :
                              (fma_d_valid && fma_d_rd  == id_uop.rs2) ? fma_d_res :
                              (fma_s_valid && fma_s_rd  == id_uop.rs2) ? fma_s_res :
                              (fpu_fast_fpr_done && fpu_fast_rd == id_uop.rs2) ? fpu_fast_fpu_res :
                              (wb_valid && wb_writes_fd && wb_fd == id_uop.rs2) ? wb_fd_val :
                              fpr[id_uop.rs2];
                ex_fs3_val <= (fdiv_d_done && fdiv_d_rd == id_uop.rs3) ? fdiv_d_res :
                              (fdiv_s_done && fdiv_s_rd == id_uop.rs3) ? fdiv_s_res :
                              (fma_d_valid && fma_d_rd  == id_uop.rs3) ? fma_d_res :
                              (fma_s_valid && fma_s_rd  == id_uop.rs3) ? fma_s_res :
                              (fpu_fast_fpr_done && fpu_fast_rd == id_uop.rs3) ? fpu_fast_fpu_res :
                              (wb_valid && wb_writes_fd && wb_fd == id_uop.rs3) ? wb_fd_val :
                              fpr[id_uop.rs3];
            end
            else if (ex_valid) begin
                // Track MEM1 -> MEM2 -> WB transitions while stalled in EX.
                if (ex_uop.rs1 != 5'd0) begin
                    if (!mem2_stall) begin
                        if (ex_fwd1_sel == FWD_M1) begin
                            if (!mem1_reissue) ex_fwd1_sel <= FWD_M2;
                        end
                        else if (ex_fwd1_sel == FWD_M2) begin
                            ex_fwd1_sel <= FWD_WB;
                        end
                        else if (m2_commit && m2_uop.writes_rd && (m2_uop.rd == ex_uop.rs1)) begin
                            ex_fwd1_sel <= FWD_WB;
                        end
                        else if (ex_fwd1_sel == FWD_WB) begin
                            ex_rs1_val  <= wb_rd_val;
                            ex_fwd1_sel <= FWD_REG;
                        end
                        else if (ex_fwd1_sel == FWD_REG) begin
                            if (mul_valid_out && mul_rd_out == ex_uop.rs1) ex_rs1_val <= mul_res_out;
                            if (div_done && div_rd_out == ex_uop.rs1) ex_rs1_val <= div_res_out;
                            if (fpu_fast_gpr_done && fpu_fast_rd == ex_uop.rs1) ex_rs1_val <= fpu_fast_gpr_res;
                        end
                    end
                    else if (ex_fwd1_sel == FWD_WB) begin
                        ex_rs1_val  <= wb_rd_val;
                        ex_fwd1_sel <= FWD_REG;
                    end
                    else if (ex_fwd1_sel == FWD_REG) begin
                        if (mul_valid_out && mul_rd_out == ex_uop.rs1) ex_rs1_val <= mul_res_out;
                        if (div_done && div_rd_out == ex_uop.rs1) ex_rs1_val <= div_res_out;
                        if (fpu_fast_gpr_done && fpu_fast_rd == ex_uop.rs1) ex_rs1_val <= fpu_fast_gpr_res;
                    end
                end
                if (ex_uop.rs2 != 5'd0) begin
                    if (!mem2_stall) begin
                        if (ex_fwd2_sel == FWD_M1) begin
                            if (!mem1_reissue) ex_fwd2_sel <= FWD_M2;
                        end
                        else if (ex_fwd2_sel == FWD_M2) begin
                            ex_fwd2_sel <= FWD_WB;
                        end
                        else if (m2_commit && m2_uop.writes_rd && (m2_uop.rd == ex_uop.rs2)) begin
                            ex_fwd2_sel <= FWD_WB;
                        end
                        else if (ex_fwd2_sel == FWD_WB) begin
                            ex_rs2_val  <= wb_rd_val;
                            ex_fwd2_sel <= FWD_REG;
                        end
                        else if (ex_fwd2_sel == FWD_REG) begin
                            if (mul_valid_out && mul_rd_out == ex_uop.rs2) ex_rs2_val <= mul_res_out;
                            if (fpu_fast_gpr_done && fpu_fast_rd == ex_uop.rs2) ex_rs2_val <= fpu_fast_gpr_res;
                            if (div_done && div_rd_out == ex_uop.rs2) ex_rs2_val <= div_res_out;
                        end
                    end
                    else if (ex_fwd2_sel == FWD_WB) begin
                        ex_rs2_val  <= wb_rd_val;
                        ex_fwd2_sel <= FWD_REG;
                    end
                    else if (ex_fwd2_sel == FWD_REG) begin
                        if (mul_valid_out && mul_rd_out == ex_uop.rs2) ex_rs2_val <= mul_res_out;
                        if (fpu_fast_gpr_done && fpu_fast_rd == ex_uop.rs2) ex_rs2_val <= fpu_fast_gpr_res;
                        if (div_done && div_rd_out == ex_uop.rs2) ex_rs2_val <= div_res_out;
                    end
                end
                if (wb_valid && wb_writes_fd && wb_fd == ex_uop.rs1) ex_fs1_val <= wb_fd_val;
                if (fpu_fast_fpr_done && fpu_fast_rd == ex_uop.rs1) ex_fs1_val <= fpu_fast_fpu_res;
                if (fma_s_valid && fma_s_rd == ex_uop.rs1) ex_fs1_val <= fma_s_res;
                if (fma_d_valid && fma_d_rd == ex_uop.rs1) ex_fs1_val <= fma_d_res;
                if (fdiv_s_done && fdiv_s_rd == ex_uop.rs1) ex_fs1_val <= fdiv_s_res;
                if (fdiv_d_done && fdiv_d_rd == ex_uop.rs1) ex_fs1_val <= fdiv_d_res;

                if (wb_valid && wb_writes_fd && wb_fd == ex_uop.rs2) ex_fs2_val <= wb_fd_val;
                if (fpu_fast_fpr_done && fpu_fast_rd == ex_uop.rs2) ex_fs2_val <= fpu_fast_fpu_res;
                if (fma_s_valid && fma_s_rd == ex_uop.rs2) ex_fs2_val <= fma_s_res;
                if (fma_d_valid && fma_d_rd == ex_uop.rs2) ex_fs2_val <= fma_d_res;
                if (fdiv_s_done && fdiv_s_rd == ex_uop.rs2) ex_fs2_val <= fdiv_s_res;
                if (fdiv_d_done && fdiv_d_rd == ex_uop.rs2) ex_fs2_val <= fdiv_d_res;

                if (wb_valid && wb_writes_fd && wb_fd == ex_uop.rs3) ex_fs3_val <= wb_fd_val;
                if (fpu_fast_fpr_done && fpu_fast_rd == ex_uop.rs3) ex_fs3_val <= fpu_fast_fpu_res;
                if (fma_s_valid && fma_s_rd == ex_uop.rs3) ex_fs3_val <= fma_s_res;
                if (fma_d_valid && fma_d_rd == ex_uop.rs3) ex_fs3_val <= fma_d_res;
                if (fdiv_s_done && fdiv_s_rd == ex_uop.rs3) ex_fs3_val <= fdiv_s_res;
                if (fdiv_d_done && fdiv_d_rd == ex_uop.rs3) ex_fs3_val <= fdiv_d_res;
            end

            // EX -> MEM1 latch
            if (pipe_kill) begin
                mem_valid       <= 1'b0;
                mem_waiting_dc  <= 1'b0;
                mem_dhi_pending <= 1'b0;
                mem_is_wfi      <= 1'b0;
                mem_is_fencei   <= 1'b0;
            end
            else if (mem2_stall || mem1_reissue) begin
                // Hold MEM1 in place while MEM2 stalls or MEM1 replays its rejected D$ request.
            end
            else if (!ex_stall && ex_valid && !ex_redirect) begin
                if (br_mispred) begin
                    mem_br_redir  <= 1'b1;
                    mem_br_target <= br_taken ? br_target : (ex_pc + 32'd4);
                end
                if (ex_is_br_or_j) begin
                    mem_bp_upd_en        <= 1'b1;
                    mem_bp_upd_pc        <= ex_pc;
                    mem_bp_upd_is_cond   <= (ex_uop.br_op != BR_NONE) && (ex_uop.br_op != BR_JAL);
                    mem_bp_upd_is_call   <= br_is_call;
                    mem_bp_upd_is_ret    <= br_is_ret;
                    mem_bp_upd_is_uncond <= (ex_uop.br_op == BR_JAL) && !br_is_call && !br_is_ret;
                    mem_bp_upd_taken     <= br_taken;
                    mem_bp_upd_target    <= br_target;
                    mem_bp_upd_ghr       <= ex_pred_ghr;
                end
                mem_valid        <= 1'b1;
                mem_pc           <= ex_pc;
                mem_uop          <= ex_uop;
                mem_addr         <= eff_addr;
                mem_mask         <= ex_store_mask;
                mem_wdata        <= ex_store_data;
                mem_dhi_phase    <= 1'b0;
                mem_dhi_pending  <= 1'b0;
                mem_fld_lo       <= '0;
                mem_fsd_hi       <= fwd_fs2[63:32];
                mem_waiting_dc   <= 1'b0;
                mem_is_wfi       <= 1'b0;
                mem_is_fencei    <= 1'b0;
                mem_fencei_phase <= 1'b0;
                mem_exc          <= 1'b0;
                mem_exc_cause    <= 32'd0;
                mem_exc_val      <= 32'd0;
                mem_res          <= alu_y;
                mem_fpu_res      <= 64'd0;
                mem_fflags       <= 5'd0;
                mem_csr_legal    <= 1'b1;
                mem_csr_wdata    <= ex_uop.csr_imm ? {27'd0, ex_uop.rs1} : fwd_rs1;

                if (ex_fault) begin
                    mem_exc       <= 1'b1;
                    mem_exc_cause <= 32'd1; // instruction access fault
                    mem_exc_val   <= ex_pc;
                end
                else if (ex_uop.illegal) begin
                    mem_exc       <= 1'b1;
                    mem_exc_cause <= 32'd2; // illegal instruction
                    mem_exc_val   <= ex_uop.raw;
                end
                else begin
                    case (ex_uop.unit)
                        UNIT_BR: begin
                            mem_res <= ex_pc + 32'd4;
                        end
                        UNIT_LOAD, UNIT_STR, UNIT_AMO: begin
                            if (addr_misaligned) begin
                                mem_exc       <= 1'b1;
                                mem_exc_cause <= (ex_uop.unit == UNIT_LOAD || (ex_uop.unit == UNIT_AMO && ex_uop.amo_op == AMO_LR))
                                                 ? 32'd4 : 32'd6;
                                mem_exc_val   <= eff_addr;
                            end
                            else begin
                                mem_waiting_dc  <= 1'b1;
                                mem_dhi_pending <= (ex_uop.mem_fp && ex_uop.mem_size == MEM_DOUBLE && eff_addr[2]);
                            end
                        end
                        UNIT_FPU: begin
                            // All FPU ops commit asynchronously via fast/FMA/FDIV ports.
                            mem_uop.fpu_writes_fd <= 1'b0;
                            mem_uop.writes_rd     <= 1'b0;
                        end
                        UNIT_MUL, UNIT_DIV: begin
                            // Commits asynchronously via MUL/DIV ports
                            mem_uop.writes_rd <= 1'b0;
                        end
                        UNIT_SYS: begin
                            case (ex_uop.sys_op)
                                SYS_ECALL: begin
                                    mem_exc       <= 1'b1;
                                    mem_exc_cause <= 32'd11;
                                    mem_exc_val   <= 32'd0;
                                end
                                SYS_EBREAK: begin
                                    mem_exc       <= 1'b1;
                                    mem_exc_cause <= 32'd3;
                                    mem_exc_val   <= 32'd0;
                                end
                                SYS_WFI: begin
                                    mem_is_wfi <= 1'b1;
                                end
                                SYS_FENCEI: begin
                                    mem_is_fencei <= 1'b1;
                                end
                                SYS_CSR: begin
                                    // Check legality & read-only write check
                                    if (!csr_legal ||
                                        ((ex_uop.csr_addr[11:10] == 2'b11) &&
                                         ((ex_uop.csr_op == CSR_RW) || (ex_uop.rs1 != 5'd0)))) begin
                                        mem_exc       <= 1'b1;
                                        mem_exc_cause <= 32'd2;
                                        mem_exc_val   <= ex_uop.raw;
                                        mem_csr_legal <= 1'b0;
                                    end
                                    else begin
                                        mem_res <= csr_rdata;
                                    end
                                end
                                default: begin
                                end
                            endcase
                        end
                        default: begin
                        end
                    endcase
                end
            end
            else begin
                mem_valid       <= 1'b0;
                mem_waiting_dc  <= 1'b0;
                mem_dhi_pending <= 1'b0;
                mem_is_wfi      <= 1'b0;
                mem_is_fencei   <= 1'b0;
            end

            // MEM1 -> MEM2 latch
            if (pipe_kill) begin
                m2_valid      <= 1'b0;
                m2_waiting_dc <= 1'b0;
                m2_is_wfi     <= 1'b0;
                m2_is_fencei  <= 1'b0;
            end
            else if (mem2_stall) begin
                if (m2_dc_fault) begin
                    m2_waiting_dc <= 1'b0;
                    m2_exc        <= 1'b1;
                    m2_exc_cause  <= ((m2_uop.unit == UNIT_STR) || (m2_uop.unit == UNIT_AMO && m2_uop.amo_op != AMO_LR))
                                     ? 32'd7 : 32'd5;
                    m2_exc_val    <= m2_addr;
                end
                if (m2_dhi_need_launch) begin
                    m2_dhi_phase <= 1'b1;
                    m2_fld_lo    <= rdata_word;
                end
                if (m2_valid && !m2_exc && m2_is_fencei && !m2_fencei_phase && dc_clean_done) begin
                    m2_fencei_phase <= 1'b1;
                end
            end
            else if (!mem1_reissue) begin
                m2_valid        <= mem_valid;
                m2_pc           <= mem_pc;
                m2_uop          <= mem_uop;
                m2_exc          <= mem_exc || (mem_valid && !mem_exc && mem_br_redir && (mem_br_target[1:0] != 2'b00));
                m2_exc_cause    <= mem_exc ? mem_exc_cause : 32'd0;
                m2_exc_val      <= mem_exc ? mem_exc_val : mem_br_target;
                m2_res          <= mem_res;
                m2_fpu_res      <= mem_fpu_res;
                m2_fflags       <= mem_fflags;
                m2_addr         <= mem_addr;
                m2_waiting_dc   <= mem_valid && !mem_exc && mem_waiting_dc;
                m2_dhi_phase    <= mem_dhi_phase;
                m2_fld_lo       <= mem_fld_lo;
                m2_fsd_hi       <= mem_fsd_hi;
                m2_csr_legal    <= mem_csr_legal;
                m2_csr_wdata    <= mem_csr_wdata;
                m2_is_wfi       <= mem_is_wfi;
                m2_is_fencei    <= mem_is_fencei;
                m2_fencei_phase <= mem_fencei_phase;
            end
            else begin
                m2_valid      <= 1'b0;
                m2_waiting_dc <= 1'b0;
                m2_is_wfi     <= 1'b0;
                m2_is_fencei  <= 1'b0;
            end

            // MEM2 -> WB latch
            if (m2_commit) begin
                wb_valid     <= 1'b1;
                wb_writes_rd <= m2_uop.writes_rd;
                wb_rd        <= m2_uop.rd;
                wb_rd_val    <= (m2_uop.unit == UNIT_LOAD || m2_uop.unit == UNIT_AMO) ? load_int_val : m2_res;
                wb_writes_fd <= m2_uop.fpu_writes_fd;
                wb_fd        <= m2_uop.rd;
                wb_fd_val    <= (m2_uop.unit == UNIT_LOAD) ? load_fp_val : m2_fpu_res;
                wb_fflags_we <= 1'b0;
                wb_fflags    <= 5'd0;
                wb_fp_dirty  <= (m2_uop.mem_fp && m2_uop.unit == UNIT_LOAD);
            end
            else begin
                wb_valid     <= 1'b0;
                wb_writes_rd <= 1'b0;
                wb_writes_fd <= 1'b0;
                wb_fflags_we <= 1'b0;
                wb_fp_dirty  <= 1'b0;
            end
        end
    end
endmodule
