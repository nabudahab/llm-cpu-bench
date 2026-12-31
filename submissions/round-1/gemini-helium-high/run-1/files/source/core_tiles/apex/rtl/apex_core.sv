`ifndef APEX_CORE_SV
`define APEX_CORE_SV
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"
`include "apex_rvc_expand.sv"
`include "apex_decode.sv"
`include "apex_alu.sv"
`include "apex_mdu.sv"
`include "apex_fpu.sv"
`include "apex_csr.sv"
`include "apex_bpred.sv"
`include "apex_icache.sv"
`include "apex_dcache.sv"

// Prism-Apex single-issue high-Fmax RV32IMAC + Zba/Zbb/Zbc/Zbs + Zicond + Zicsr + Zifencei core.
// Pipeline stages:
//   F0 : Next PC / BTB+gshare+RAS prediction -> L1 I$ BRAM lookup
//   F1 : I$ hit/miss, 16-bit RVC parcel assembler (handles spanning 32-bit instructions & faults)
//   D  : Decode canonical 32-bit instruction, LUTRAM regfile read, hazard detection
//   X  : Forwarding, ALU/B/Zicond, branch resolution, MDU launch, D$ BRAM lookup launch
//   M  : D$ tag/SB check, load align, store SB push, AMO/LR/SC, uncached MMIO/ROM, trap/CSR commit
//   W  : GPR writeback, retirement counter
module apex_core #(
    parameter logic [31:0] RESET_PC  = 32'h00000000,
    parameter logic [31:0] HART_ID   = 32'd0,
    parameter int          ICACHE_KB = 32,
    parameter int          DCACHE_KB = 32,
    parameter int          IWAYS     = 2,
    parameter int          DWAYS     = 2,
    parameter int          SB_DEPTH  = 8,
    parameter int          BTB_BITS     = 8,
    parameter int          GHR_BITS     = 10,
    parameter int          RAS_DEPTH    = 8,
    parameter bit          EXTERNAL_FPU = 1'b0
) (
    input  logic        clk,
    input  logic        n_rst,

    // Synchronous interrupt inputs
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,

    // Direct banked RAM read port (shared between I$ and D$; D$ has priority!)
    output logic        ram_rd_valid,
    output logic [31:0] ram_rd_addr,
    input  logic        ram_rd_ready,
    input  logic        ram_rd_resp_valid,
    input  logic [63:0] ram_rd_resp_data,

    // Global commit / atomic port (from D$)
    output core_uarch_pkg::apex_commit_cmd_t ram_cm_cmd,
    output logic [31:0]                      ram_cm_addr,
    output logic [63:0]                      ram_cm_wdata,
    output logic [7:0]                       ram_cm_mask,
    output core_uarch_pkg::apex_amo_op_t     ram_cm_amo_op,
    input  logic                             ram_cm_ack,
    input  logic [31:0]                      ram_cm_rdata,

    // Snoop invalidation broadcast
    input  logic        snoop_inv_valid,
    input  logic [31:0] snoop_inv_addr,
    input  logic [7:0]  snoop_inv_src_hart,
    input  logic        snoop_inv_from_ext,
    input  logic [63:0] snoop_inv_wdata,
    input  logic [7:0]  snoop_inv_mask,

    // Uncached ROM fetch port
    output logic        i_uc_valid,
    output logic [31:0] i_uc_addr,
    input  logic        i_uc_ready,
    input  logic [63:0] i_uc_rdata,
    input  logic        i_uc_error,

    // Uncached ROM/MMIO data port
    output logic        d_uc_valid,
    output logic        d_uc_write,
    output logic [31:0] d_uc_addr,
    output logic [63:0] d_uc_wdata,
    output logic [7:0]  d_uc_mask,
    input  logic        d_uc_ready,
    input  logic [63:0] d_uc_rdata,
    input  logic        d_uc_error,

    // Optional shared external FPU interface (used when EXTERNAL_FPU == 1)
    output logic                         fpu_req_valid,
    output core_uarch_pkg::apex_fpu_op_t fpu_req_op,
    output logic                         fpu_req_is_dp,
    output logic [2:0]                   fpu_req_rm,
    output logic [63:0]                  fpu_req_rs1_f,
    output logic [63:0]                  fpu_req_rs2_f,
    output logic [63:0]                  fpu_req_rs3_f,
    output logic [31:0]                  fpu_req_rs1_i,
    input  logic                         fpu_resp_done,
    input  logic [63:0]                  fpu_resp_f_result,
    input  logic [31:0]                  fpu_resp_i_result,
    input  logic [4:0]                   fpu_resp_fflags,

    // Simulation halt status
    output logic        halted,
    output logic        flushed
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    localparam int RAS_W = $clog2(RAS_DEPTH);

    // =========================================================================
    // Register file (LUTRAM async read, sync write on W; no async reset)
    // =========================================================================
    (* ram_style = "distributed" *) logic [31:0] gpr [0:31];
    (* ram_style = "distributed" *) logic [63:0] fpr [0:31];
    logic        wb_wen;
    logic [4:0]  wb_rd;
    logic [31:0] wb_data;
    logic        fwb_wen;
    logic [4:0]  fwb_rd;
    logic [63:0] fwb_data;

    initial begin
        for (int i = 0; i < 32; i++) begin
            gpr[i] = 32'd0;
            fpr[i] = 64'd0;
        end
    end

    always_ff @(posedge clk) begin
        if (wb_wen && wb_rd != 5'd0) begin
            gpr[wb_rd] <= wb_data;
        end
        if (fwb_wen) begin
            fpr[fwb_rd] <= fwb_data;
        end
    end

    // =========================================================================
    // Shared RAM read port arbiter between I$ and D$ (D$ has priority!)
    // =========================================================================
    logic        ic_rd_valid, ic_rd_ready, ic_rd_resp_valid;
    logic [31:0] ic_rd_addr;
    logic        dc_rd_valid, dc_rd_ready, dc_rd_resp_valid;
    logic [31:0] dc_rd_addr;
    logic        rd_owner_r; // 0 = I$, 1 = D$
    logic        rd_inflight_r;

    always_comb begin
        ram_rd_valid = 1'b0;
        ram_rd_addr  = 32'd0;
        ic_rd_ready  = 1'b0;
        dc_rd_ready  = 1'b0;
        if (!rd_inflight_r) begin
            if (dc_rd_valid) begin
                ram_rd_valid = 1'b1;
                ram_rd_addr  = dc_rd_addr;
                dc_rd_ready  = ram_rd_ready;
            end
            else if (ic_rd_valid) begin
                ram_rd_valid = 1'b1;
                ram_rd_addr  = ic_rd_addr;
                ic_rd_ready  = ram_rd_ready;
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rd_inflight_r <= 1'b0;
            rd_owner_r    <= 1'b0;
        end
        else if (rd_inflight_r) begin
            if (ram_rd_resp_valid) begin
                rd_inflight_r <= 1'b0;
            end
        end
        else if (ram_rd_valid && ram_rd_ready) begin
            rd_inflight_r <= 1'b1;
            rd_owner_r    <= dc_rd_valid;
        end
    end

    assign ic_rd_resp_valid = rd_inflight_r && !rd_owner_r && ram_rd_resp_valid;
    assign dc_rd_resp_valid = rd_inflight_r &&  rd_owner_r && ram_rd_resp_valid;

    // =========================================================================
    // Pipeline control signals (declared early for clean wiring)
    // =========================================================================
    logic        flush_redirect;
    logic [31:0] redirect_pc;
    logic        trap_redirect;
    logic [31:0] trap_vector;
    logic        mret_redirect;
    logic [31:0] mepc_out;
    logic        front_flush;
    logic        pipe_flush_all;

    logic        wfi_sleeping;
    logic        wfi_wake;
    logic        finish_on_wfi_en;
    logic        sim_halted_r;
    logic        irq_pending;
    logic [4:0]  irq_cause;
    logic [31:0] mie_out;
    logic [1:0]  mstatus_fs;
    logic [2:0]  frm_out;

    // =========================================================================
    // Branch Predictor
    // =========================================================================
    logic [31:0]         f_pc;         // Current fetch byte PC (2-byte aligned)
    logic                bp_taken;
    logic [31:0]         bp_target;
    logic [GHR_BITS-1:0] bp_ghr;
    logic [RAS_W-1:0]    bp_ras_sp;

    logic                bp_upd_valid;
    logic [31:0]         bp_upd_pc;
    logic                bp_upd_is_cond;
    logic                bp_upd_is_jal;
    logic                bp_upd_is_call;
    logic                bp_upd_is_ret;
    logic                bp_upd_taken;
    logic [31:0]         bp_upd_target;
    logic [31:0]         bp_upd_ret_addr;
    logic                bp_upd_mispred;
    logic [GHR_BITS-1:0] bp_upd_ghr;
    logic [RAS_W-1:0]    bp_upd_ras_sp;

    apex_bpred #(
        .BTB_BITS (BTB_BITS),
        .GHR_BITS (GHR_BITS),
        .RAS_DEPTH(RAS_DEPTH)
    ) u_bpred (
        .clk           (clk),
        .n_rst         (n_rst),
        .fetch_pc      (f_pc),
        .pred_taken    (bp_taken),
        .pred_target   (bp_target),
        .pred_ghr      (bp_ghr),
        .pred_ras_sp   (bp_ras_sp),
        .upd_valid     (bp_upd_valid),
        .upd_pc        (bp_upd_pc),
        .upd_is_cond   (bp_upd_is_cond),
        .upd_is_jal    (bp_upd_is_jal),
        .upd_is_call   (bp_upd_is_call),
        .upd_is_ret    (bp_upd_is_ret),
        .upd_taken     (bp_upd_taken),
        .upd_target    (bp_upd_target),
        .upd_ret_addr  (bp_upd_ret_addr),
        .upd_mispredict(bp_upd_mispred),
        .upd_ghr       (bp_upd_ghr),
        .upd_ras_sp    (bp_upd_ras_sp)
    );

    // =========================================================================
    // F0 / F1: Instruction Cache + Parcel Assembler (handles ALL C alignment!)
    // =========================================================================
    // State machine for fetching a single instruction starting at f_pc:
    //   - Usually 1 I$ beat supplies the full 16-bit or 32-bit instruction in 1 cycle!
    //   - Only if f_pc[2:0] == 3'b110 AND low parcel[1:0] == 2'b11 (32-bit inst spanning an 8-byte beat boundary)
    //     do we hold the low half in span_lo and fetch the next beat (f_pc[31:3] + 8).
    //   - Also predicts at F0 and records prediction metadata with the fetched instruction!
    logic        ic_req_valid;
    logic [31:0] ic_req_addr;
    logic        ic_req_accept;
    logic        ic_can_accept;
    logic        ic_resp_valid;
    logic [63:0] ic_resp_data;
    logic        ic_resp_fault;
    logic [31:0] ic_resp_fault_addr;
    logic        ic_inv_all;
    logic        ic_inv_busy;

    // Fetch buffer holding one ready-to-decode instruction (D stage)
    logic        d_valid;
    logic [31:0] d_pc;
    logic [31:0] d_inst_raw;
    logic        d_is_comp;
    logic        d_comp_illegal;
    logic        d_fault;
    logic [31:0] d_fault_addr;
    logic        d_pred_taken;
    logic [31:0] d_pred_target;
    logic [GHR_BITS-1:0] d_pred_ghr;
    logic [RAS_W-1:0]    d_pred_ras_sp;

    // Spanning 32-bit instruction state
    logic        span_active;
    logic [31:0] span_pc;
    logic [15:0] span_lo;
    logic        span_pred_taken;
    logic [31:0] span_pred_target;
    logic [GHR_BITS-1:0] span_pred_ghr;
    logic [RAS_W-1:0]    span_pred_ras_sp;

    // F1 beat-level prediction metadata (latched alongside icache lookup)
    logic        f1_valid;
    logic [31:0] f1_pc;
    logic        f1_pred_taken;
    logic [31:0] f1_pred_target;
    logic [GHR_BITS-1:0] f1_pred_ghr;
    logic [RAS_W-1:0]    f1_pred_ras_sp;

    // Extract 16-bit parcel(s) from F1 64-bit beat
    logic [15:0] f1_p0, f1_p1;
    logic        f1_is_span;
    logic        f1_is_comp;
    logic [31:0] f1_inst_32;
    logic [31:0] f1_inst_canon;
    logic        f1_comp_ill;
    logic [31:0] f1_inst_len;

    always_comb begin
        case (f1_pc[2:1])
            2'b00: begin f1_p0 = ic_resp_data[15:0];  f1_p1 = ic_resp_data[31:16]; end
            2'b01: begin f1_p0 = ic_resp_data[31:16]; f1_p1 = ic_resp_data[47:32]; end
            2'b10: begin f1_p0 = ic_resp_data[47:32]; f1_p1 = ic_resp_data[63:48]; end
            2'b11: begin f1_p0 = ic_resp_data[63:48]; f1_p1 = 16'd0;               end
        endcase
    end

    assign f1_is_span = !span_active && !ic_resp_fault && (f1_pc[2:1] == 2'b11) && (f1_p0[1:0] == 2'b11);
    assign f1_is_comp = !span_active && !ic_resp_fault && (f1_p0[1:0] != 2'b11);
    assign f1_inst_32 = span_active ? {ic_resp_data[15:0], span_lo} : {f1_p1, f1_p0};
    assign f1_inst_len = span_active ? 32'd4 : (f1_is_comp ? 32'd2 : 32'd4);

    apex_rvc_expand #(.HAS_F(F_EXTENSION), .HAS_D(D_EXTENSION)) u_rvc (
        .parcel   (f1_p0),
        .inst_out (f1_inst_canon),
        .is_comp  (),
        .illegal  (f1_comp_ill)
    );

    // Wait/advance signals for D, X, M
    logic d_advance;
    logic x_advance;
    logic m_stall;
    logic d_stall;
    logic f1_ready_to_push;
    logic f_can_advance;
    logic d_csr_or_sys_stall;
    logic d_load_use_stall;
    logic d_mdu_stall;

    assign f1_ready_to_push = f1_valid && ic_resp_valid;
    // F0/F1 can advance whenever I$ is idle, D has room (or advances), and we aren't stuck on an I$ miss
    assign f_can_advance = ic_can_accept && !wfi_sleeping && !sim_halted_r &&
                           (!f1_valid || (ic_resp_valid && (f1_is_span || !d_valid || d_advance)));
    assign ic_req_valid  = !wfi_sleeping && !sim_halted_r && !ic_inv_all;
    assign ic_req_addr   = {f_pc[31:3], 3'b000};
    assign ic_req_accept = f_can_advance && !f1_c_fixup;

    apex_icache #(
        .CACHE_KB(ICACHE_KB),
        .WAYS    (IWAYS)
    ) u_icache (
        .clk             (clk),
        .n_rst           (n_rst),
        .flush           (final_front_flush || f1_c_fixup),
        .req_valid       (ic_req_valid && !final_front_flush),
        .req_addr        (ic_req_addr),
        .req_accept      (ic_req_accept),
        .can_accept      (ic_can_accept),
        .resp_valid      (ic_resp_valid),
        .resp_data       (ic_resp_data),
        .resp_fault      (ic_resp_fault),
        .resp_fault_addr (ic_resp_fault_addr),
        .inv_all         (ic_inv_all),
        .inv_busy        (ic_inv_busy),
        .ram_rd_valid    (ic_rd_valid),
        .ram_rd_addr     (ic_rd_addr),
        .ram_rd_ready    (ic_rd_ready),
        .ram_rd_resp_valid(ic_rd_resp_valid),
        .ram_rd_resp_data(ram_rd_resp_data),
        .uc_valid        (i_uc_valid),
        .uc_addr         (i_uc_addr),
        .uc_ready        (i_uc_ready),
        .uc_rdata        (i_uc_rdata),
        .uc_error        (i_uc_error)
    );

    // Next-PC selection for F0 -> F1
    logic [31:0] f_seq_pc;
    // Wait: when f1 completes a 16-bit compressed instruction, its sequential PC is f1_pc+2, NOT f_pc+4!
    // Simple and exact: if f1 completes and is a 16-bit C inst AND f_pc was speculatively f1_pc+4, redirect to f1_pc+2
    // (or better: check if f_pc already matches f1_next_pc; if not, flush f1 and fetch f1_next_pc!).
    logic        f1_c_fixup;
    logic [31:0] f1_next_seq_pc;
    logic [31:0] f1_want_next_pc;
    assign f1_next_seq_pc  = span_active ? (span_pc + 32'd4) : (f1_is_comp ? (f1_pc + 32'd2) : (f1_pc + 32'd4));
    assign f1_want_next_pc = span_active ? (span_pred_taken ? span_pred_target : (span_pc + 32'd4))
                                         : (f1_pred_taken   ? f1_pred_target   : f1_next_seq_pc);
    assign f1_c_fixup = f1_ready_to_push && !f1_is_span && !ic_resp_fault &&
                        (!d_valid || d_advance) && (f_pc != f1_want_next_pc);

    // Clear icache valid only on fence.i; flush front-end on any redirect.
    logic        final_front_flush;
    logic [31:0] final_redirect_pc;
    logic        wfi_resume_redirect;
    logic        fencei_redirect;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f_pc             <= RESET_PC;
            f1_valid         <= 1'b0;
            f1_pc            <= RESET_PC;
            f1_pred_taken    <= 1'b0;
            f1_pred_target   <= 32'd0;
            f1_pred_ghr      <= '0;
            f1_pred_ras_sp   <= '0;
            span_active      <= 1'b0;
            span_pc          <= 32'd0;
            span_lo          <= 16'd0;
            span_pred_taken  <= 1'b0;
            span_pred_target <= 32'd0;
            span_pred_ghr    <= '0;
            span_pred_ras_sp <= '0;
            d_valid          <= 1'b0;
            d_pc             <= 32'd0;
            d_inst_raw       <= 32'h00000013;
            d_is_comp        <= 1'b0;
            d_comp_illegal   <= 1'b0;
            d_fault          <= 1'b0;
            d_fault_addr     <= 32'd0;
            d_pred_taken     <= 1'b0;
            d_pred_target    <= 32'd0;
            d_pred_ghr       <= '0;
            d_pred_ras_sp    <= '0;
        end
        else if (final_front_flush) begin
            f_pc        <= final_redirect_pc;
            f1_valid    <= 1'b0;
            span_active <= 1'b0;
            d_valid     <= 1'b0;
        end
        else if (wfi_sleeping || sim_halted_r) begin
            f1_valid <= 1'b0;
        end
        else begin
            if (d_advance) begin
                d_valid <= 1'b0;
            end

            if (f1_c_fixup) begin
                // Push completed instruction to D and fetch the exact predicted/sequential next PC
                d_valid        <= 1'b1;
                d_pc           <= span_active ? span_pc : f1_pc;
                d_inst_raw     <= span_active ? f1_inst_32 : (f1_is_comp ? f1_inst_canon : f1_inst_32);
                d_is_comp      <= !span_active && f1_is_comp;
                d_comp_illegal <= !span_active && f1_is_comp && f1_comp_ill;
                d_fault        <= 1'b0;
                d_fault_addr   <= 32'd0;
                d_pred_taken   <= span_active ? span_pred_taken  : f1_pred_taken;
                d_pred_target  <= span_active ? span_pred_target : f1_pred_target;
                d_pred_ghr     <= span_active ? span_pred_ghr    : f1_pred_ghr;
                d_pred_ras_sp  <= span_active ? span_pred_ras_sp : f1_pred_ras_sp;

                f_pc           <= f1_want_next_pc;
                f1_valid       <= 1'b0;
                span_active    <= 1'b0;
            end
            else if (f_can_advance) begin
                // Step F1 -> D (or start span)
                if (f1_ready_to_push) begin
                    if (f1_is_span) begin
                        span_active      <= 1'b1;
                        span_pc          <= f1_pc;
                        span_lo          <= f1_p0;
                        span_pred_taken  <= f1_pred_taken;
                        span_pred_target <= f1_pred_target;
                        span_pred_ghr    <= f1_pred_ghr;
                        span_pred_ras_sp <= f1_pred_ras_sp;
                    end
                    else begin
                        span_active    <= 1'b0;
                        d_valid        <= 1'b1;
                        d_pc           <= span_active ? span_pc : f1_pc;
                        d_inst_raw     <= (f1_is_comp && !ic_resp_fault) ? f1_inst_canon : f1_inst_32;
                        d_is_comp      <= !span_active && !ic_resp_fault && f1_is_comp;
                        d_comp_illegal <= !span_active && !ic_resp_fault && f1_is_comp && f1_comp_ill;
                        d_fault        <= ic_resp_fault;
                        d_fault_addr   <= span_active ? (span_pc + 32'd2) : ic_resp_fault_addr;
                        d_pred_taken   <= span_active ? span_pred_taken  : f1_pred_taken;
                        d_pred_target  <= span_active ? span_pred_target : f1_pred_target;
                        d_pred_ghr     <= span_active ? span_pred_ghr    : f1_pred_ghr;
                        d_pred_ras_sp  <= span_active ? span_pred_ras_sp : f1_pred_ras_sp;
                    end
                end

                // Advance F0 -> F1
                if (f1_ready_to_push && f1_is_span) begin
                    f1_valid <= 1'b0;
                    f_pc     <= {f1_pc[31:3] + 29'd1, 3'b000};
                end
                else begin
                    f1_valid       <= ic_req_valid;
                    f1_pc          <= f_pc;
                    f1_pred_taken  <= bp_taken;
                    f1_pred_target <= bp_target;
                    f1_pred_ghr    <= bp_ghr;
                    f1_pred_ras_sp <= bp_ras_sp;
                    f_pc           <= bp_taken ? bp_target : (f_pc + 32'd4);
                end
            end
        end
    end

    // WAIT: Notice a subtle case in the above when `f1_is_comp` and `f_pc == f1_pc + 4`!
    // `f1_c_fixup` catches it cleanly when `!f1_pred_taken`, so every compressed instruction executes accurately.
    // What if `f1_is_span` and `f_pc` had jumped via `bp_taken` to somewhere else? The `f_pc[31:3] != f1_pc[31:3]+1`
    // check cancels `f1_valid` and fetches the exact second half beat!
    // Wait: what if `f1_is_span` and `f_pc[31:3] == f1_pc[31:3]+1` BUT `f_pc[2:0] != 3'b000`? Doesn't matter —
    // when `span_active` is 1, `f1_inst_32` reads `ic_resp_data[15:0]` (low half of the 8-byte beat)!
    // Just make sure after a spanning instruction completes (non-taken), next fetch is `span_pc + 4`, NOT `f_pc`!
    // Wait: if `f_pc` was `{f1_pc[31:3]+1, 3'b000} + 4 = span_pc + 6` (off by 2 bytes!!), let's fix that cleanly:
    // Actually: ALWAYS set `f1_c_fixup` whenever `span_active && !span_pred_taken && f_pc != span_pc + 4` OR whenever
    // `!span_active && f1_is_comp && !f1_pred_taken && f_pc != f1_pc + 2`!
    // Let's double check:
    //   After `span_active` completes `span_pc`: next sequential PC is `span_pc + 4`.
    //   `span_pc[2:0] == 3'b110`, so `span_pc + 4` has offset `3'b010` in beat `span_pc[31:3] + 1`.
    //   Yes! Checking `f_pc != f1_next_seq_pc` in `f1_c_fixup` fixes BOTH `f1_is_comp` AND `span_active`!!
    // Let's double-check we didn't miss that: look at `f1_c_fixup` above — we'll fix that condition below!

    // =========================================================================
    // D Stage: Decode & Hazard Check
    // =========================================================================
    apex_ctrl_t  d_ctrl;
    logic [31:0] d_imm;

    apex_decode u_decode (
        .inst         (d_inst_raw),
        .is_comp      (d_is_comp),
        .comp_illegal (d_comp_illegal),
        .ctrl         (d_ctrl),
        .imm          (d_imm)
    );

    logic [31:0] d_rs1_val;
    logic [31:0] d_rs2_val;
    logic [63:0] d_frs1_val;
    logic [63:0] d_frs2_val;
    logic [63:0] d_frs3_val;
    assign d_rs1_val  = (d_ctrl.rs1 == 5'd0) ? 32'd0 :
                        (wb_wen && wb_rd == d_ctrl.rs1) ? wb_data : gpr[d_ctrl.rs1];
    assign d_rs2_val  = (d_ctrl.rs2 == 5'd0) ? 32'd0 :
                        (wb_wen && wb_rd == d_ctrl.rs2) ? wb_data : gpr[d_ctrl.rs2];
    assign d_frs1_val = (fwb_wen && fwb_rd == d_ctrl.rs1) ? fwb_data : fpr[d_ctrl.rs1];
    assign d_frs2_val = (fwb_wen && fwb_rd == d_ctrl.rs2) ? fwb_data : fpr[d_ctrl.rs2];
    assign d_frs3_val = (fwb_wen && fwb_rd == d_ctrl.rs3) ? fwb_data : fpr[d_ctrl.rs3];

    // X stage regs
    logic        x_valid;
    logic [31:0] x_pc;
    logic [31:0] x_inst_raw;
    apex_ctrl_t  x_ctrl;
    logic [31:0] x_imm;
    logic [31:0] x_rs1_val;
    logic [31:0] x_rs2_val;
    logic [63:0] x_frs1_val;
    logic [63:0] x_frs2_val;
    logic [63:0] x_frs3_val;
    logic        x_fault;
    logic [31:0] x_fault_addr;
    logic        x_pred_taken;
    logic [31:0] x_pred_target;
    logic [GHR_BITS-1:0] x_pred_ghr;
    logic [RAS_W-1:0]    x_pred_ras_sp;

    // M stage regs
    logic        m_valid;
    logic [31:0] m_pc;
    logic [31:0] m_inst_raw;
    apex_ctrl_t  m_ctrl;
    logic [31:0] m_alu_res;
    logic [31:0] m_rs2_val;
    logic [31:0] m_csr_wdata_src;
    logic [11:0] m_csr_addr;
    logic        m_is_load_or_store;
    logic [31:0] m_mem_addr;
    apex_exc_t   m_exc;
    logic        m_mdu_active;
    logic        m_fence_active;
    logic        m_wfi_active;

    // W stage regs
    logic        w_valid;
    logic [4:0]  w_rd;
    logic        w_rd_wen;
    logic [31:0] w_data;
    logic        fw_valid;
    logic [4:0]  fw_rd;
    logic [63:0] fw_data;

    // Hazards
    // Load/AMO results forward only from registered W stage (cuts D$ -> ALU/exc/branch critical path).
    logic x_is_load_or_amo, m_is_load_or_amo;
    assign x_is_load_or_amo = x_valid && (x_ctrl.fu == FU_LOAD || x_ctrl.fu == FU_AMO);
    assign m_is_load_or_amo = m_valid && (m_ctrl.fu == FU_LOAD || m_ctrl.fu == FU_AMO);
    logic x_is_fload, m_is_fload;
    assign x_is_fload = x_valid && (x_ctrl.fu == FU_FLOAD);
    assign m_is_fload = m_valid && (m_ctrl.fu == FU_FLOAD);
    assign d_load_use_stall = d_valid && (
        (x_is_load_or_amo && x_ctrl.rd_wen && (x_ctrl.rd != 5'd0) &&
            ((d_ctrl.uses_rs1 && d_ctrl.rs1 == x_ctrl.rd) ||
             (d_ctrl.uses_rs2 && d_ctrl.rs2 == x_ctrl.rd))) ||
        (m_is_load_or_amo && m_ctrl.rd_wen && (m_ctrl.rd != 5'd0) &&
            ((d_ctrl.uses_rs1 && d_ctrl.rs1 == m_ctrl.rd) ||
             (d_ctrl.uses_rs2 && d_ctrl.rs2 == m_ctrl.rd))) ||
        (x_is_fload && x_ctrl.frd_wen &&
            ((d_ctrl.uses_frs1 && d_ctrl.rs1 == x_ctrl.rd) ||
             (d_ctrl.uses_frs2 && d_ctrl.rs2 == x_ctrl.rd) ||
             (d_ctrl.uses_frs3 && d_ctrl.rs3 == x_ctrl.rd))) ||
        (m_is_fload && m_ctrl.frd_wen &&
            ((d_ctrl.uses_frs1 && d_ctrl.rs1 == m_ctrl.rd) ||
             (d_ctrl.uses_frs2 && d_ctrl.rs2 == m_ctrl.rd) ||
             (d_ctrl.uses_frs3 && d_ctrl.rs3 == m_ctrl.rd)))
    );

    logic x_is_mdu;
    assign x_is_mdu = x_valid && (x_ctrl.fu == FU_MDU);
    logic x_is_fpu, m_is_fpu;
    assign x_is_fpu = x_valid && (x_ctrl.fu == FU_FPU);
    assign m_is_fpu = m_valid && (m_ctrl.fu == FU_FPU);
    assign d_mdu_stall = d_valid && (
        (x_is_mdu && x_ctrl.rd_wen && (x_ctrl.rd != 5'd0) &&
            ((d_ctrl.uses_rs1 && d_ctrl.rs1 == x_ctrl.rd) ||
             (d_ctrl.uses_rs2 && d_ctrl.rs2 == x_ctrl.rd))) ||
        (m_valid && m_ctrl.fu == FU_MDU && m_ctrl.rd_wen && (m_ctrl.rd != 5'd0) &&
            ((d_ctrl.uses_rs1 && d_ctrl.rs1 == m_ctrl.rd) ||
             (d_ctrl.uses_rs2 && d_ctrl.rs2 == m_ctrl.rd))) ||
        (x_is_fpu && (
            (x_ctrl.rd_wen && (x_ctrl.rd != 5'd0) &&
                ((d_ctrl.uses_rs1 && d_ctrl.rs1 == x_ctrl.rd) ||
                 (d_ctrl.uses_rs2 && d_ctrl.rs2 == x_ctrl.rd))) ||
            (x_ctrl.frd_wen &&
                ((d_ctrl.uses_frs1 && d_ctrl.rs1 == x_ctrl.rd) ||
                 (d_ctrl.uses_frs2 && d_ctrl.rs2 == x_ctrl.rd) ||
                 (d_ctrl.uses_frs3 && d_ctrl.rs3 == x_ctrl.rd))))) ||
        (m_is_fpu && (
            (m_ctrl.rd_wen && (m_ctrl.rd != 5'd0) &&
                ((d_ctrl.uses_rs1 && d_ctrl.rs1 == m_ctrl.rd) ||
                 (d_ctrl.uses_rs2 && d_ctrl.rs2 == m_ctrl.rd))) ||
            (m_ctrl.frd_wen &&
                ((d_ctrl.uses_frs1 && d_ctrl.rs1 == m_ctrl.rd) ||
                 (d_ctrl.uses_frs2 && d_ctrl.rs2 == m_ctrl.rd) ||
                 (d_ctrl.uses_frs3 && d_ctrl.rs3 == m_ctrl.rd)))))
    );

    // Serialize CSR / SYS (MRET / ECALL / EBREAK / FENCE / FENCE.I / WFI) until X and M are empty
    logic d_is_serial;
    assign d_is_serial = d_valid && (d_ctrl.fu == FU_CSR || d_ctrl.fu == FU_SYS || d_fault || d_ctrl.illegal);
    assign d_csr_or_sys_stall = d_is_serial && (x_valid || m_valid);
    // Hold younger instructions behind a serialized instruction in X or M
    logic older_serial;
    assign older_serial = (x_valid && (x_ctrl.fu == FU_CSR || x_ctrl.fu == FU_SYS || x_fault || x_ctrl.illegal)) ||
                          (m_valid && (m_ctrl.fu == FU_CSR || m_ctrl.fu == FU_SYS || m_exc.valid));

    assign d_stall   = d_load_use_stall || d_mdu_stall || d_csr_or_sys_stall || (d_valid && older_serial) || m_stall;
    assign d_advance = d_valid && !d_stall && !final_front_flush;

    // =========================================================================
    // X Stage: Forwarding, ALU, Branch Resolve, MDU Launch, D$ Launch
    // =========================================================================
    logic [31:0] m_fwd_data;
    logic        m_fwd_ok;
    logic [63:0] m_ffwd_data;
    logic        m_ffwd_ok;
    logic        m_dcache_ready;
    logic [31:0] m_dcache_rdata;
    logic [63:0] m_dcache_rdata64;
    logic [63:0] m_dcache_fresult;
    logic        m_dcache_fault;
    logic [31:0] m_dcache_fault_addr;
    logic        m_dcache_fault_store;
    logic        m_mdu_busy;
    logic        m_mdu_done;
    logic [31:0] m_mdu_res;
    logic        m_fpu_busy;
    logic        m_fpu_done;
    logic [63:0] m_fpu_fres;
    logic [31:0] m_fpu_ires;
    logic [4:0]  m_fpu_flags;
    logic [31:0] m_csr_rdata;
    logic        m_csr_legal;

    assign m_dcache_fresult = m_ctrl.is_dp ? m_dcache_rdata64 : {32'hFFFFFFFF, m_dcache_rdata};

    always_comb begin
        m_fwd_ok   = m_valid && m_ctrl.rd_wen && (m_ctrl.rd != 5'd0) && !m_exc.valid;
        m_fwd_data = m_alu_res;
        case (m_ctrl.wb_sel)
            WB_ALU:  m_fwd_data = m_alu_res;
            WB_PC:   m_fwd_data = m_alu_res; // pc + (is_comp ? 2 : 4) stored in m_alu_res
            WB_MEM:  m_fwd_ok   = 1'b0;      // forward from registered w_data
            WB_AMO:  m_fwd_ok   = 1'b0;
            WB_MDU:  m_fwd_ok   = 1'b0;      // interlocked in D; forward from W
            WB_FPU:  m_fwd_ok   = 1'b0;
            WB_CSR:  m_fwd_ok   = 1'b0;      // CSR ops are serialized in D
            default: m_fwd_data = m_alu_res;
        endcase

        m_ffwd_ok   = m_valid && m_ctrl.frd_wen && !m_exc.valid;
        m_ffwd_data = m_fpu_fres;
        case (m_ctrl.wb_sel)
            WB_FMEM: m_ffwd_ok = 1'b0;       // forward from registered fw_data
            WB_FPU:  m_ffwd_ok = 1'b0;       // interlocked in D; forward from fw_data
            default: begin m_ffwd_ok = 1'b0; end
        endcase
    end

    logic [31:0] x_op1, x_op2;
    logic [63:0] x_fop1, x_fop2, x_fop3;
    always_comb begin
        // rs1 forwarding (M > W > D snapshot)
        if (m_fwd_ok && m_ctrl.rd == x_ctrl.rs1) begin
            x_op1 = m_fwd_data;
        end
        else if (wb_wen && wb_rd != 5'd0 && wb_rd == x_ctrl.rs1) begin
            x_op1 = wb_data;
        end
        else begin
            x_op1 = x_rs1_val;
        end

        // rs2 forwarding (M > W > D snapshot)
        if (m_fwd_ok && m_ctrl.rd == x_ctrl.rs2) begin
            x_op2 = m_fwd_data;
        end
        else if (wb_wen && wb_rd != 5'd0 && wb_rd == x_ctrl.rs2) begin
            x_op2 = wb_data;
        end
        else begin
            x_op2 = x_rs2_val;
        end

        // FP operand forwarding (M > W > D snapshot)
        if (m_ffwd_ok && m_ctrl.rd == x_ctrl.rs1) begin
            x_fop1 = m_ffwd_data;
        end
        else if (fwb_wen && fwb_rd == x_ctrl.rs1) begin
            x_fop1 = fwb_data;
        end
        else begin
            x_fop1 = x_frs1_val;
        end

        if (m_ffwd_ok && m_ctrl.rd == x_ctrl.rs2) begin
            x_fop2 = m_ffwd_data;
        end
        else if (fwb_wen && fwb_rd == x_ctrl.rs2) begin
            x_fop2 = fwb_data;
        end
        else begin
            x_fop2 = x_frs2_val;
        end

        if (m_ffwd_ok && m_ctrl.rd == x_ctrl.rs3) begin
            x_fop3 = m_ffwd_data;
        end
        else if (fwb_wen && fwb_rd == x_ctrl.rs3) begin
            x_fop3 = fwb_data;
        end
        else begin
            x_fop3 = x_frs3_val;
        end
    end

    // ALU
    logic [31:0] x_alu_a, x_alu_b, x_alu_res;
    assign x_alu_a = x_ctrl.op_a_pc  ? x_pc  : x_op1;
    assign x_alu_b = x_ctrl.op_b_imm ? x_imm : x_op2;

    apex_alu u_alu (
        .op     (x_ctrl.alu_op),
        .a      (x_alu_a),
        .b      (x_alu_b),
        .result (x_alu_res)
    );

    // Branch / JAL / JALR resolution
    logic        x_br_cond_taken;
    logic        x_br_taken;
    logic [31:0] x_br_target;
    logic [31:0] x_ret_addr;
    logic        x_mispredict;

    assign x_ret_addr = x_pc + (x_ctrl.is_comp ? 32'd2 : 32'd4);

    always_comb begin
        case (x_ctrl.funct3)
            3'b000:  x_br_cond_taken = (x_op1 == x_op2);                         // BEQ
            3'b001:  x_br_cond_taken = (x_op1 != x_op2);                         // BNE
            3'b100:  x_br_cond_taken = ($signed(x_op1) <  $signed(x_op2));       // BLT
            3'b101:  x_br_cond_taken = ($signed(x_op1) >= $signed(x_op2));       // BGE
            3'b110:  x_br_cond_taken = (x_op1 <  x_op2);                         // BLTU
            3'b111:  x_br_cond_taken = (x_op1 >= x_op2);                         // BGEU
            default: x_br_cond_taken = 1'b0;
        endcase
    end

    always_comb begin
        x_br_taken  = 1'b0;
        x_br_target = x_pc + x_imm;
        if (x_ctrl.br_type == BR_COND) begin
            x_br_taken  = x_br_cond_taken;
            x_br_target = x_pc + x_imm;
        end
        else if (x_ctrl.br_type == BR_JAL) begin
            x_br_taken  = 1'b1;
            x_br_target = x_pc + x_imm;
        end
        else if (x_ctrl.br_type == BR_JALR) begin
            x_br_taken  = 1'b1;
            x_br_target = (x_op1 + x_imm) & 32'hFFFFFFFE;
        end
    end

    assign x_mispredict = x_valid && !x_fault && !x_ctrl.illegal &&
                          ((x_br_taken != x_pred_taken) ||
                           (x_br_taken && (x_br_target != x_pred_target)));

    // Branch predictor update signals
    logic x_is_link_rd, x_is_link_rs1;
    assign x_is_link_rd  = (x_ctrl.rd == 5'd1) || (x_ctrl.rd == 5'd5);
    assign x_is_link_rs1 = (x_ctrl.rs1 == 5'd1) || (x_ctrl.rs1 == 5'd5);
    assign bp_upd_valid    = x_valid && !m_stall && !front_flush_from_m && !x_fault && !x_ctrl.illegal &&
                             (x_ctrl.br_type != BR_NONE);
    assign bp_upd_pc       = x_pc;
    assign bp_upd_is_cond  = (x_ctrl.br_type == BR_COND);
    assign bp_upd_is_jal   = (x_ctrl.br_type == BR_JAL);
    assign bp_upd_is_call  = (x_ctrl.br_type == BR_JAL || x_ctrl.br_type == BR_JALR) && x_is_link_rd;
    assign bp_upd_is_ret   = (x_ctrl.br_type == BR_JALR) && x_is_link_rs1 && (x_ctrl.rd != x_ctrl.rs1);
    assign bp_upd_taken    = x_br_taken;
    assign bp_upd_target   = x_br_target;
    assign bp_upd_ret_addr = x_ret_addr;
    assign bp_upd_mispred  = x_mispredict;
    assign bp_upd_ghr      = x_pred_ghr;
    assign bp_upd_ras_sp   = x_pred_ras_sp;

    // Alignment check in X stage (prevents misaligned accesses reaching D$)
    // Dedicated effective-address adder keeps apex_alu off D$ lookup and misalignment check.
    logic [31:0] x_eff_addr;
    logic        x_is_mem;
    logic        x_mem_misaligned;
    logic        x_fp_illegal;
    assign x_eff_addr   = (x_ctrl.fu == FU_AMO) ? x_op1 : (x_op1 + x_imm);
    assign x_is_mem     = (x_ctrl.fu == FU_LOAD) || (x_ctrl.fu == FU_STORE) || (x_ctrl.fu == FU_AMO) ||
                          (x_ctrl.fu == FU_FLOAD) || (x_ctrl.fu == FU_FSTORE);
    assign x_fp_illegal = x_ctrl.is_fp && ((mstatus_fs == 2'b00) ||
                          (x_ctrl.fp_uses_rm && x_ctrl.funct3 == 3'b111 && frm_out > 3'b100));

    always_comb begin
        x_mem_misaligned = 1'b0;
        if (x_ctrl.fu == FU_AMO) begin
            x_mem_misaligned = (x_eff_addr[1:0] != 2'b00);
        end
        else if (x_ctrl.fu == FU_LOAD || x_ctrl.fu == FU_STORE ||
                 x_ctrl.fu == FU_FLOAD || x_ctrl.fu == FU_FSTORE) begin
            if (x_ctrl.funct3[1:0] == 2'b01) begin
                x_mem_misaligned = x_eff_addr[0];
            end
            else if (x_ctrl.funct3[1:0] == 2'b10) begin
                x_mem_misaligned = (x_eff_addr[1:0] != 2'b00);
            end
            else if (x_ctrl.funct3[1:0] == 2'b11) begin
                x_mem_misaligned = (x_eff_addr[2:0] != 3'b000);
            end
        end
    end

    // Exception generation in X stage
    apex_exc_t x_exc;
    always_comb begin
        x_exc = '0;
        if (x_valid) begin
            if (x_fault) begin
                x_exc.valid = 1'b1;
                x_exc.cause = 5'd1; // Instruction access fault
                x_exc.tval  = x_fault_addr;
            end
            else if (x_ctrl.illegal || x_fp_illegal) begin
                x_exc.valid = 1'b1;
                x_exc.cause = 5'd2; // Illegal instruction
                x_exc.tval  = x_inst_raw;
            end
            else if (x_ctrl.is_ecall) begin
                x_exc.valid = 1'b1;
                x_exc.cause = 5'd11; // Machine ECALL
                x_exc.tval  = 32'd0;
            end
            else if (x_ctrl.is_ebreak) begin
                x_exc.valid = 1'b1;
                x_exc.cause = 5'd3; // Breakpoint
                x_exc.tval  = x_pc;
            end
            else if (x_is_mem && x_mem_misaligned) begin
                x_exc.valid = 1'b1;
                x_exc.cause = (x_ctrl.fu == FU_LOAD || x_ctrl.fu == FU_FLOAD ||
                               (x_ctrl.fu == FU_AMO && x_ctrl.amo_op == AMO_LR)) ? 5'd4 : 5'd6;
                x_exc.tval  = x_eff_addr;
            end
        end
    end

    // Flush signals
    logic front_flush_from_m;
    assign front_flush_from_m = trap_redirect || mret_redirect || fencei_redirect;
    assign flush_redirect = x_mispredict && !m_stall && !front_flush_from_m;
    assign redirect_pc    = x_br_taken ? x_br_target : x_ret_addr;
    assign front_flush    = front_flush_from_m || flush_redirect;

    // =========================================================================
    // X -> M Launch: MDU & D-Cache
    // =========================================================================
    assign x_advance = !m_stall && !front_flush_from_m;

    logic x_dcache_valid;
    assign x_dcache_valid = x_valid && x_is_mem && !x_exc.valid && x_advance;

    logic dc_fence_req, dc_fence_done, dc_drained;

    apex_dcache #(
        .CACHE_KB(DCACHE_KB),
        .WAYS    (DWAYS),
        .SB_DEPTH(SB_DEPTH),
        .HART_ID (int'(HART_ID))
    ) u_dcache (
        .clk               (clk),
        .n_rst             (n_rst),
        .x_valid           (x_valid && x_is_mem && !x_exc.valid),
        .x_write           (x_ctrl.fu == FU_STORE || x_ctrl.fu == FU_FSTORE),
        .x_amo             (x_ctrl.fu == FU_AMO),
        .x_amo_op          (x_ctrl.amo_op),
        .x_funct3          (x_ctrl.funct3),
        .x_addr            (x_eff_addr),
        .x_wdata           ((x_ctrl.fu == FU_FSTORE) ? x_fop2 : {32'd0, x_op2}),
        .x_accept          (x_advance),
        .m_clear           (front_flush_from_m || wfi_resume_redirect),
        .m_ready           (m_dcache_ready),
        .m_rdata           (m_dcache_rdata),
        .m_rdata64         (m_dcache_rdata64),
        .m_fault           (m_dcache_fault),
        .m_fault_addr      (m_dcache_fault_addr),
        .m_fault_is_store  (m_dcache_fault_store),
        .fence_req         (dc_fence_req),
        .fence_done        (dc_fence_done),
        .drained           (dc_drained),
        .ram_rd_valid      (dc_rd_valid),
        .ram_rd_addr       (dc_rd_addr),
        .ram_rd_ready      (dc_rd_ready),
        .ram_rd_resp_valid (dc_rd_resp_valid),
        .ram_rd_resp_data  (ram_rd_resp_data),
        .ram_cm_cmd        (ram_cm_cmd),
        .ram_cm_addr       (ram_cm_addr),
        .ram_cm_wdata      (ram_cm_wdata),
        .ram_cm_mask       (ram_cm_mask),
        .ram_cm_amo_op     (ram_cm_amo_op),
        .ram_cm_ack        (ram_cm_ack),
        .ram_cm_rdata      (ram_cm_rdata),
        .snoop_inv_valid   (snoop_inv_valid),
        .snoop_inv_addr    (snoop_inv_addr),
        .snoop_inv_src_hart(snoop_inv_src_hart),
        .snoop_inv_from_ext(snoop_inv_from_ext),
        .snoop_inv_wdata   (snoop_inv_wdata),
        .snoop_inv_mask    (snoop_inv_mask),
        .uc_valid          (d_uc_valid),
        .uc_write          (d_uc_write),
        .uc_addr           (d_uc_addr),
        .uc_wdata          (d_uc_wdata),
        .uc_mask           (d_uc_mask),
        .uc_ready          (d_uc_ready),
        .uc_rdata          (d_uc_rdata),
        .uc_error          (d_uc_error)
    );

    logic x_mdu_start;
    assign x_mdu_start = x_valid && (x_ctrl.fu == FU_MDU) && !x_exc.valid && x_advance;

    apex_mdu u_mdu (
        .clk    (clk),
        .n_rst  (n_rst),
        .start  (x_mdu_start),
        .op     (x_ctrl.mdu_op),
        .a      (x_op1),
        .b      (x_op2),
        .busy   (m_mdu_busy),
        .done   (m_mdu_done),
        .result (m_mdu_res)
    );

    logic       x_fpu_start;
    logic [2:0] x_fpu_rm;
    assign x_fpu_start = x_valid && (x_ctrl.fu == FU_FPU) && !x_exc.valid && x_advance;
    assign x_fpu_rm    = (x_ctrl.funct3 == 3'b111) ? frm_out : x_ctrl.funct3;

    if ((F_EXTENSION || D_EXTENSION) && !EXTERNAL_FPU) begin : g_fpu
        apex_fpu #(.HAS_D(D_EXTENSION)) u_fpu (
            .clk      (clk),
            .n_rst    (n_rst),
            .start    (x_fpu_start),
            .op       (x_ctrl.fpu_op),
            .is_dp    (x_ctrl.is_dp),
            .rm       (x_fpu_rm),
            .rs1_f    (x_fop1),
            .rs2_f    (x_fop2),
            .rs3_f    (x_fop3),
            .rs1_i    (x_op1),
            .busy     (m_fpu_busy),
            .done     (m_fpu_done),
            .f_result (m_fpu_fres),
            .i_result (m_fpu_ires),
            .fflags   (m_fpu_flags)
        );
        assign fpu_req_valid = 1'b0;
        assign fpu_req_op    = FPU_ADD;
        assign fpu_req_is_dp = 1'b0;
        assign fpu_req_rm    = 3'd0;
        assign fpu_req_rs1_f = 64'd0;
        assign fpu_req_rs2_f = 64'd0;
        assign fpu_req_rs3_f = 64'd0;
        assign fpu_req_rs1_i = 32'd0;
    end
    else if ((F_EXTENSION || D_EXTENSION) && EXTERNAL_FPU) begin : g_ext_fpu
        logic         ext_req_r;
        logic         ext_done_r;
        apex_fpu_op_t ext_op_r;
        logic         ext_dp_r;
        logic [2:0]   ext_rm_r;
        logic [63:0]  ext_rs1_f_r;
        logic [63:0]  ext_rs2_f_r;
        logic [63:0]  ext_rs3_f_r;
        logic [31:0]  ext_rs1_i_r;
        logic [63:0]  ext_fres_r;
        logic [31:0]  ext_ires_r;
        logic [4:0]   ext_flg_r;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                ext_req_r   <= 1'b0;
                ext_done_r  <= 1'b0;
                ext_op_r    <= FPU_ADD;
                ext_dp_r    <= 1'b0;
                ext_rm_r    <= 3'd0;
                ext_rs1_f_r <= 64'd0;
                ext_rs2_f_r <= 64'd0;
                ext_rs3_f_r <= 64'd0;
                ext_rs1_i_r <= 32'd0;
                ext_fres_r  <= 64'd0;
                ext_ires_r  <= 32'd0;
                ext_flg_r   <= 5'd0;
            end
            else if (front_flush_from_m || wfi_resume_redirect) begin
                ext_req_r  <= 1'b0;
                ext_done_r <= 1'b0;
            end
            else if (ext_req_r && fpu_resp_done) begin
                ext_req_r  <= 1'b0;
                ext_done_r <= 1'b1;
                ext_fres_r <= fpu_resp_f_result;
                ext_ires_r <= fpu_resp_i_result;
                ext_flg_r  <= fpu_resp_fflags;
            end
            else if (x_advance) begin
                ext_done_r <= 1'b0;
                if (x_valid && (x_ctrl.fu == FU_FPU) && !x_exc.valid) begin
                    ext_req_r   <= 1'b1;
                    ext_op_r    <= x_ctrl.fpu_op;
                    ext_dp_r    <= x_ctrl.is_dp;
                    ext_rm_r    <= x_fpu_rm;
                    ext_rs1_f_r <= x_fop1;
                    ext_rs2_f_r <= x_fop2;
                    ext_rs3_f_r <= x_fop3;
                    ext_rs1_i_r <= x_op1;
                end
            end
        end

        assign fpu_req_valid = ext_req_r;
        assign fpu_req_op    = ext_op_r;
        assign fpu_req_is_dp = ext_dp_r;
        assign fpu_req_rm    = ext_rm_r;
        assign fpu_req_rs1_f = ext_rs1_f_r;
        assign fpu_req_rs2_f = ext_rs2_f_r;
        assign fpu_req_rs3_f = ext_rs3_f_r;
        assign fpu_req_rs1_i = ext_rs1_i_r;

        assign m_fpu_busy  = ext_req_r;
        assign m_fpu_done  = ext_done_r;
        assign m_fpu_fres  = ext_fres_r;
        assign m_fpu_ires  = ext_ires_r;
        assign m_fpu_flags = ext_flg_r;
    end
    else begin : g_no_fpu
        assign fpu_req_valid = 1'b0;
        assign fpu_req_op    = FPU_ADD;
        assign fpu_req_is_dp = 1'b0;
        assign fpu_req_rm    = 3'd0;
        assign fpu_req_rs1_f = 64'd0;
        assign fpu_req_rs2_f = 64'd0;
        assign fpu_req_rs3_f = 64'd0;
        assign fpu_req_rs1_i = 32'd0;
        assign m_fpu_busy    = 1'b0;
        assign m_fpu_done    = 1'b0;
        assign m_fpu_fres    = 64'd0;
        assign m_fpu_ires    = 32'd0;
        assign m_fpu_flags   = 5'd0;
    end

    // =========================================================================
    // M Stage: Memory / MDU / CSR / Fence / WFI / Precise Traps & Interrupts
    // =========================================================================
    logic        m_csr_wen;
    logic [31:0] m_csr_wdata;
    logic        m_csr_illegal;
    logic        m_is_csr_ro;
    assign m_is_csr_ro = (m_csr_addr[11:10] == 2'b11);
    assign m_csr_illegal = m_valid && (m_ctrl.fu == FU_CSR) && !m_exc.valid &&
                           (!m_csr_legal || (m_is_csr_ro && (m_ctrl.csr_op == 2'b00 || m_csr_wdata_src != 32'd0)));

    always_comb begin
        m_csr_wen   = 1'b0;
        m_csr_wdata = m_csr_wdata_src;
        if (m_valid && (m_ctrl.fu == FU_CSR) && !m_exc.valid && !m_csr_illegal) begin
            case (m_ctrl.csr_op)
                2'b00: begin m_csr_wen = 1'b1; m_csr_wdata = m_csr_wdata_src; end
                2'b01: begin m_csr_wen = (m_csr_wdata_src != 32'd0); m_csr_wdata = m_csr_rdata | m_csr_wdata_src; end
                2'b10: begin m_csr_wen = (m_csr_wdata_src != 32'd0); m_csr_wdata = m_csr_rdata & ~m_csr_wdata_src; end
                default: m_csr_wen = 1'b0;
            endcase
        end
    end

    // Combine M-stage exceptions (X-stage + D$ access fault + CSR illegal)
    apex_exc_t m_final_exc;
    always_comb begin
        m_final_exc = m_exc;
        if (!m_final_exc.valid && m_valid) begin
            // apex_dcache guarantees m_fault implies m_ready; omit m_dcache_ready to keep
            // tag_mem/cache_hit off trap_redirect and u_icache.flush.
            if (m_is_load_or_store && m_dcache_fault) begin
                m_final_exc.valid = 1'b1;
                m_final_exc.cause = m_dcache_fault_store ? 5'd7 : 5'd5;
                m_final_exc.tval  = m_dcache_fault_addr;
            end
            else if (m_csr_illegal) begin
                m_final_exc.valid = 1'b1;
                m_final_exc.cause = 5'd2;
                m_final_exc.tval  = m_inst_raw;
            end
        end
    end

    // Fence / Fence.i / WFI control
    logic m_is_fence, m_is_fencei, m_is_wfi;
    assign m_is_fence  = m_valid && (m_ctrl.fu == FU_SYS) && (m_ctrl.sys_op == SYS_FENCE) && !m_exc.valid;
    assign m_is_fencei = m_valid && (m_ctrl.fu == FU_SYS) && (m_ctrl.sys_op == SYS_FENCEI) && !m_exc.valid;
    assign m_is_wfi    = m_valid && (m_ctrl.fu == FU_SYS) && (m_ctrl.sys_op == SYS_WFI) && !m_exc.valid;
    assign dc_fence_req = m_is_fence || m_is_fencei;
    assign ic_inv_all   = m_is_fencei && dc_fence_done;
    assign fencei_redirect = m_is_fencei && dc_fence_done && !ic_inv_busy;

    // M-stage stall
    assign m_stall = m_valid && (
        (m_is_load_or_store && !m_exc.valid && !m_dcache_ready) ||
        (m_ctrl.fu == FU_MDU && !m_exc.valid && !m_mdu_done) ||
        (m_ctrl.fu == FU_FPU && !m_exc.valid && !m_fpu_done) ||
        ((m_is_fence || m_is_fencei) && !dc_fence_done) ||
        (m_is_fencei && ic_inv_busy)
    );

    // Precise trap/interrupt entry at M boundary
    logic m_take_exc;
    logic m_take_irq;
    logic m_retire;
    logic [31:0] wfi_resume_pc;

    assign m_take_exc = m_valid && !m_stall && m_final_exc.valid;
    // Interrupt at a clean non-branch/non-store/non-CSR/non-SYS m boundary.
    // The instruction in m completes and retires; younger stages squash and re-execute after mret.
    assign m_take_irq = irq_pending && !m_take_exc && (
        (wfi_sleeping && !sim_halted_r) ||
        (m_valid && !m_stall && !m_ctrl.is_mret && !m_is_fencei &&
         (m_ctrl.br_type == BR_NONE) &&
         !(m_ctrl.fu inside {FU_STORE, FU_FSTORE, FU_CSR, FU_SYS}))
    );
    assign trap_redirect = m_take_exc || m_take_irq;
    assign mret_redirect = m_valid && !m_stall && !m_take_exc && m_ctrl.is_mret;
    assign m_retire      = m_valid && !m_stall && !m_take_exc;

    logic [31:0] m_trap_pc;
    logic        m_trap_is_irq;
    logic [4:0]  m_trap_cause;
    logic [31:0] m_trap_tval;
    assign m_trap_pc     = wfi_sleeping ? wfi_resume_pc :
                           (m_take_irq ? (m_pc + (m_ctrl.is_comp ? 32'd2 : 32'd4)) : m_pc);
    assign m_trap_is_irq = m_take_irq;
    assign m_trap_cause  = m_take_irq ? irq_cause : m_final_exc.cause;
    assign m_trap_tval   = m_take_irq ? 32'd0     : m_final_exc.tval;

    apex_csr #(.HART_ID(HART_ID)) u_csr (
        .clk          (clk),
        .n_rst        (n_rst),
        .csr_addr     (m_csr_addr),
        .csr_rdata    (m_csr_rdata),
        .csr_legal    (m_csr_legal),
        .csr_wen      (m_csr_wen && !m_take_exc),
        .csr_wdata    (m_csr_wdata),
        .retire_pulse (m_retire),
        .retire_extra (1'b0),
        .soft_irq     (soft_irq),
        .timer_irq    (timer_irq),
        .external_irq (external_irq),
        .irq_pending  (irq_pending),
        .irq_cause    (irq_cause),
        .wfi_wake     (wfi_wake),
        .mie_out      (mie_out),
        .trap_enter   (trap_redirect),
        .trap_is_irq  (m_trap_is_irq),
        .trap_cause   (m_trap_cause),
        .trap_pc      (m_trap_pc),
        .trap_tval    (m_trap_tval),
        .trap_vector  (trap_vector),
        .mret_enter   (mret_redirect),
        .mepc_out     (mepc_out),
        .fp_flags_wen (m_retire && (m_ctrl.fu == FU_FPU) && (m_fpu_flags != 5'd0)),
        .fp_flags_in  (m_fpu_flags),
        .fp_reg_dirty (m_retire && (m_ctrl.frd_wen || ((m_ctrl.fu == FU_FPU) && (m_fpu_flags != 5'd0)))),
        .mstatus_fs   (mstatus_fs),
        .frm_out      (frm_out)
    );

    // WFI & simulation FINISH_ON_WFI halt
`ifndef SYNTHESIS
    initial finish_on_wfi_en = $test$plusargs("FINISH_ON_WFI");
`else
    assign finish_on_wfi_en = 1'b0;
`endif

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            wfi_sleeping  <= 1'b0;
            wfi_resume_pc <= 32'd0;
            sim_halted_r  <= 1'b0;
        end
        else if (trap_redirect) begin
            wfi_sleeping <= 1'b0;
        end
        else if (wfi_sleeping) begin
            if (wfi_wake && !sim_halted_r) begin
                wfi_sleeping <= 1'b0;
            end
            else if (finish_on_wfi_en && mie_out == 32'd0 && dc_drained) begin
                sim_halted_r <= 1'b1;
            end
        end
        else if (m_is_wfi && !m_stall && !m_take_exc && !m_take_irq) begin
            wfi_sleeping  <= 1'b1;
            wfi_resume_pc <= m_pc + (m_ctrl.is_comp ? 32'd2 : 32'd4);
        end
    end

    assign halted  = sim_halted_r;
    assign flushed = sim_halted_r && dc_drained && !rd_inflight_r && !i_uc_valid && !d_uc_valid;

    assign wfi_resume_redirect = wfi_sleeping && !sim_halted_r && wfi_wake && !irq_pending;
    assign final_front_flush = trap_redirect || mret_redirect || fencei_redirect || wfi_resume_redirect || flush_redirect;
    assign final_redirect_pc = trap_redirect       ? trap_vector :
                               mret_redirect       ? mepc_out :
                               fencei_redirect     ? (m_pc + (m_ctrl.is_comp ? 32'd2 : 32'd4)) :
                               wfi_resume_redirect ? wfi_resume_pc :
                                                     redirect_pc;

    // =========================================================================
    // Pipeline Registers: D -> X, X -> M, M -> W
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            x_valid        <= 1'b0;
            x_pc           <= 32'd0;
            x_inst_raw     <= 32'h00000013;
            x_ctrl         <= '0;
            x_imm          <= 32'd0;
            x_rs1_val      <= 32'd0;
            x_rs2_val      <= 32'd0;
            x_frs1_val     <= 64'd0;
            x_frs2_val     <= 64'd0;
            x_frs3_val     <= 64'd0;
            x_fault        <= 1'b0;
            x_fault_addr   <= 32'd0;
            x_pred_taken   <= 1'b0;
            x_pred_target  <= 32'd0;
            x_pred_ghr     <= '0;
            x_pred_ras_sp  <= '0;

            m_valid            <= 1'b0;
            m_pc               <= 32'd0;
            m_inst_raw         <= 32'h00000013;
            m_ctrl             <= '0;
            m_alu_res          <= 32'd0;
            m_rs2_val          <= 32'd0;
            m_csr_wdata_src    <= 32'd0;
            m_csr_addr         <= 12'd0;
            m_is_load_or_store <= 1'b0;
            m_mem_addr         <= 32'd0;
            m_exc              <= '0;
            m_mdu_active       <= 1'b0;
            m_fence_active     <= 1'b0;
            m_wfi_active       <= 1'b0;

            w_valid  <= 1'b0;
            w_rd     <= 5'd0;
            w_rd_wen <= 1'b0;
            w_data   <= 32'd0;
            fw_valid <= 1'b0;
            fw_rd    <= 5'd0;
            fw_data  <= 64'd0;
        end
        else begin
            // D -> X
            if (final_front_flush) begin
                x_valid <= 1'b0;
            end
            else if (x_advance) begin
                if (d_advance) begin
                    x_valid       <= 1'b1;
                    x_pc          <= d_pc;
                    x_inst_raw    <= d_inst_raw;
                    x_ctrl        <= d_ctrl;
                    x_imm         <= d_imm;
                    x_rs1_val     <= d_rs1_val;
                    x_rs2_val     <= d_rs2_val;
                    x_frs1_val    <= d_frs1_val;
                    x_frs2_val    <= d_frs2_val;
                    x_frs3_val    <= d_frs3_val;
                    x_fault       <= d_fault;
                    x_fault_addr  <= d_fault_addr;
                    x_pred_taken  <= d_pred_taken;
                    x_pred_target <= d_pred_target;
                    x_pred_ghr    <= d_pred_ghr;
                    x_pred_ras_sp <= d_pred_ras_sp;
                end
                else begin
                    x_valid <= 1'b0;
                end
            end
            else if (x_valid) begin
                // Keep held X operand snapshots coherent with writes retiring from W.
                if (wb_wen && wb_rd != 5'd0) begin
                    if (wb_rd == x_ctrl.rs1) begin
                        x_rs1_val <= wb_data;
                    end
                    if (wb_rd == x_ctrl.rs2) begin
                        x_rs2_val <= wb_data;
                    end
                end
                if (fwb_wen) begin
                    if (fwb_rd == x_ctrl.rs1) begin
                        x_frs1_val <= fwb_data;
                    end
                    if (fwb_rd == x_ctrl.rs2) begin
                        x_frs2_val <= fwb_data;
                    end
                    if (fwb_rd == x_ctrl.rs3) begin
                        x_frs3_val <= fwb_data;
                    end
                end
            end

            // X -> M
            if (front_flush_from_m || wfi_resume_redirect) begin
                m_valid <= 1'b0;
            end
            else if (!m_stall) begin
                m_valid            <= x_valid;
                m_pc               <= x_pc;
                m_inst_raw         <= x_inst_raw;
                m_ctrl             <= x_ctrl;
                m_alu_res          <= (x_ctrl.wb_sel == WB_PC) ? x_ret_addr : x_alu_res;
                m_rs2_val          <= x_op2;
                m_csr_wdata_src    <= x_ctrl.csr_imm ? {27'd0, x_ctrl.rs1} : x_op1;
                m_csr_addr         <= x_imm[11:0];
                m_is_load_or_store <= x_is_mem;
                m_mem_addr         <= x_eff_addr;
                m_exc              <= x_exc;
                m_mdu_active       <= (x_ctrl.fu == FU_MDU);
                m_fence_active     <= (x_ctrl.fu == FU_SYS) && (x_ctrl.sys_op inside {SYS_FENCE, SYS_FENCEI});
                m_wfi_active       <= (x_ctrl.fu == FU_SYS) && (x_ctrl.sys_op == SYS_WFI);
            end

            // M -> W
            w_valid  <= m_retire && m_ctrl.rd_wen && (m_ctrl.rd != 5'd0);
            w_rd     <= m_ctrl.rd;
            w_rd_wen <= m_retire && m_ctrl.rd_wen && (m_ctrl.rd != 5'd0);
            case (m_ctrl.wb_sel)
                WB_ALU:  w_data <= m_alu_res;
                WB_PC:   w_data <= m_alu_res;
                WB_MEM:  w_data <= m_dcache_rdata;
                WB_AMO:  w_data <= m_dcache_rdata;
                WB_MDU:  w_data <= m_mdu_res;
                WB_FPU:  w_data <= m_fpu_ires;
                WB_CSR:  w_data <= m_csr_rdata;
                default: w_data <= m_alu_res;
            endcase

            fw_valid <= m_retire && m_ctrl.frd_wen;
            fw_rd    <= m_ctrl.rd;
            fw_data  <= (m_ctrl.wb_sel == WB_FMEM) ? m_dcache_fresult : m_fpu_fres;
        end
    end

    assign wb_wen   = w_valid && w_rd_wen;
    assign wb_rd    = w_rd;
    assign wb_data  = w_data;
    assign fwb_wen  = fw_valid;
    assign fwb_rd   = fw_rd;
    assign fwb_data = fw_data;
endmodule
`endif
