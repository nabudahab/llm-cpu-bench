`ifndef NOVA_LITE_CORE_SV
`define NOVA_LITE_CORE_SV
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "memory_map_pkg.vh"
`include "coherence_pkg.vh"
`include "core_uarch_pkg.vh"
`include "datapath_report_pkg.vh"
`include "nova_pkg.vh"
`include "nova_icache_if.vh"
`include "nova_dcache_if.vh"

// Clean, high-Fmax pipelined RV32IMAFDCB_Zbc_Zbkb_Zcb_Zicond_Zicsr_Zifencei core.
// Pipeline:
//  - Fetch (F0/F1 + 2x64-bit Line Buffer): zero-stall RVC straddling, streaming BRAM I$.
//  - ID: decompress (Zca/Zcf/Zcd/Zcb), decode, Int+FP LUTRAM RF read, GShare+RAS early branch redirect.
//  - EX: 1-cycle ALU/Bitmanip/Zicond, branch resolution, 2-cycle DSP MUL/CLMUL, radix-4 DIV,
//        IEEE-754 F+D FPU, and D-cache M0 issue (including locked LR/SC/AMO FSM).
//  - MEM: D-cache M1 response, load sign-extend/NaN-box, precise trap/IRQ entry, FENCE/FENCE.I/WFI.
//  - WB: Int/FP RF + CSR commit, fflags accumulation, and retirement record publication.
module nova_lite_core #(
    parameter logic [31:0] PC_INIT    = 32'd0,
    parameter logic [31:0] HART_ID    = 32'd0,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS,
    parameter bit          SHARED_FPU = core_uarch_pkg::SHARED_FPU
) (
    input  logic clk,
    input  logic n_rst,
    nova_icache_if.hart icache,
    nova_dcache_if.hart dcache,
    input  logic soft_irq,
    input  logic timer_irq,
    input  logic external_irq,
    output datapath_report_pkg::retirement_t retired,
    output logic halted,
    output logic [233:0] sfpu_req,
    input  logic [102:0] sfpu_resp
);
    import riscv_pkg::*;
    import trap_causes_pkg::*;
    import core_uarch_pkg::*;
    import datapath_report_pkg::*;
    import nova_pkg::*;

    // =========================================================================
    // Simulation-only +FINISH_ON_WFI detection
    // =========================================================================
    logic wfi_sleeping;
    logic wfi_sim_stop;
    logic sim_halted;
    word_t csr_mie;

`ifndef SYNTHESIS
    bit finish_on_wfi;
    initial finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    assign wfi_sim_stop = finish_on_wfi && wfi_sleeping && !(|csr_mie);
`else
    assign wfi_sim_stop = 1'b0;
`endif

    // =========================================================================
    // Register Files (32x32 Int RF, 32x64 FP RF) in LUTRAM/Registers
    // =========================================================================
    (* ram_style = "distributed" *) logic [31:0] int_rf [0:31];
    (* ram_style = "distributed" *) logic [63:0] fp_rf  [0:31];

    initial begin
        for (int i = 0; i < 32; i++) begin
            int_rf[i] = 32'd0;
            fp_rf[i]  = 64'd0;
        end
    end

    // Forward declarations of pipeline stages & control signals.
    logic        pipe_flush_ex;
    logic        pipe_flush_mem;
    logic        id_redirect;
    word_t       id_redirect_pc;
    word_t       ex_redirect_pc;
    word_t       mem_redirect_pc;
    logic        stall_ex;
    logic        stall_id;
    logic        frontend_hold;

    // WB commit signals
    logic        wb_valid;
    logic        wb_rd_en;
    logic        wb_rd_fp;
    regidx_t     wb_rd;
    logic [31:0] wb_int_val;
    logic [63:0] wb_fp_val;
    logic        wb_fflags_we;
    logic [4:0]  wb_fflags;
    logic        wb_fp_dirty;
    logic        wb_csr_we;
    csridx_t     wb_csr_addr;
    word_t       wb_csr_wdata;
    logic        wb_is_mret;
    logic        wb_is_wfi;
    logic        wb_terminal_wfi;
    word_t       wb_seq_pc;
    logic        wb_csr_flush;
    assign wb_csr_flush = wb_valid && wb_csr_we;

    // Retirement tracking
    word_t       wb_pc;
    word_t       wb_raw_instr;
    word_t       wb_pc_after;
    logic        wb_mem_done;
    word_t       wb_mem_addr;
    logic [3:0]  wb_mem_rmask;
    logic [3:0]  wb_mem_wmask;
    word_t       wb_mem_rval;
    word_t       wb_mem_wval;
    logic [63:0] retire_order;
    logic        retire_stopped;

    // =========================================================================
    // CSR File
    // =========================================================================
    csridx_t csr_raddr;
    word_t   csr_rdata;
    word_t   csr_mstatus;
    word_t   csr_mip;
    word_t   csr_mtvec;
    word_t   csr_mepc;
    logic [2:0] csr_frm;
    logic [1:0] csr_fs;
    logic    csr_irq_global;
    logic    csr_irq_any;
    word_t   csr_irq_cause;

    logic    mem_trap_enter;
    word_t   mem_trap_pc;
    word_t   mem_trap_cause;
    word_t   mem_trap_val;
    word_t   mem_trap_instr;

    nova_csr #(.HART_ID(HART_ID), .EXTENSIONS(EXTENSIONS)) u_csr (
        .clk(clk),
        .n_rst(n_rst),
        .read_addr(csr_raddr),
        .read_data(csr_rdata),
        .write_en(wb_valid && wb_csr_we),
        .write_addr(wb_csr_addr),
        .write_data(wb_csr_wdata),
        .fp_dirty_set(wb_valid && wb_fp_dirty),
        .fflags_we(wb_valid && wb_fflags_we),
        .fflags_in(wb_fflags),
        .trap_enter(mem_trap_enter),
        .trap_pc(mem_trap_pc),
        .trap_cause(mem_trap_cause),
        .trap_val(mem_trap_val),
        .mret_enter(wb_valid && wb_is_mret),
        .retire_count({2'd0, wb_valid}),
        .soft_irq(soft_irq),
        .timer_irq(timer_irq),
        .external_irq(external_irq),
        .wb_err_pulse(dcache.writeback_failed),
        .wb_err_line(dcache.writeback_failed_line),
        .mstatus_out(csr_mstatus),
        .mie_out(csr_mie),
        .mip_out(csr_mip),
        .mtvec_out(csr_mtvec),
        .mepc_out(csr_mepc),
        .frm_out(csr_frm),
        .fs_out(csr_fs),
        .irq_pending_global(csr_irq_global),
        .irq_pending_any(csr_irq_any),
        .irq_cause(csr_irq_cause)
    );

    // =========================================================================
    // Fetch Engine: F0/F1 + 2-Entry 64-Bit Line Buffer (Zero-Stall RVC Straddle)
    // =========================================================================
    logic        f_redirect;
    word_t       f_redirect_pc;
    assign f_redirect    = pipe_flush_mem || pipe_flush_ex || wb_csr_flush || id_redirect;
    assign f_redirect_pc = pipe_flush_mem ? mem_redirect_pc :
                           wb_csr_flush   ? wb_seq_pc       :
                           pipe_flush_ex  ? ex_redirect_pc  : id_redirect_pc;

    // 2-entry 64-bit buffer holding consecutive 8-byte-aligned instruction beats.
    logic        lbuf_valid [2];
    word_t       lbuf_addr  [2]; // 8-byte aligned beat address
    logic [63:0] lbuf_data  [2];
    logic        lbuf_fault [2];

    word_t       f_req_pc;       // Next 8-byte-aligned beat address to request from I-cache
    word_t       f_read_pc;      // Current instruction PC being extracted from lbuf[0]
    logic        f_inflight;     // One F0->F1 lookup currently in I-cache
    logic        f_drop_resp;    // A redirect occurred while I-cache was in-flight; discard its response

    // Extract current 16-bit or 32-bit instruction from lbuf[0] (and lbuf[1] if straddling).
    logic [1:0]  hw_off;
    logic [15:0] hw0;
    logic [15:0] hw1;
    logic        is_comp;
    logic        is_straddle;
    logic        f_inst_ready;
    logic [31:0] f_raw_instr;
    logic        f_inst_fault;
    word_t       f_fault_mtval;
    word_t       f_seq_pc;
    logic        f_consume;
    logic        f_pop_line0;

    assign hw_off = f_read_pc[2:1];
    always_comb begin
        case (hw_off)
            2'd0: begin
                hw0 = lbuf_data[0][15:0];
                hw1 = lbuf_data[0][31:16];
            end

            2'd1: begin
                hw0 = lbuf_data[0][31:16];
                hw1 = lbuf_data[0][47:32];
            end

            2'd2: begin
                hw0 = lbuf_data[0][47:32];
                hw1 = lbuf_data[0][63:48];
            end

            default: begin
                hw0 = lbuf_data[0][63:48];
                hw1 = lbuf_data[1][15:0];
            end
        endcase
    end

    assign is_comp     = (hw0[1:0] != 2'b11);
    assign is_straddle = !is_comp && (hw_off == 2'd3);

    always_comb begin
        f_inst_ready  = 1'b0;
        f_inst_fault  = 1'b0;
        f_fault_mtval = f_read_pc;
        f_raw_instr   = 32'd0;
        f_seq_pc      = f_read_pc + 32'd4;

        if (lbuf_valid[0]) begin
            if (lbuf_fault[0]) begin
                f_inst_ready  = 1'b1;
                f_inst_fault  = 1'b1;
                f_fault_mtval = f_read_pc;
            end
            else if (is_comp) begin
                f_inst_ready = 1'b1;
                f_raw_instr  = {16'd0, hw0};
                f_seq_pc     = f_read_pc + 32'd2;
            end
            else if (!is_straddle) begin
                f_inst_ready = 1'b1;
                f_raw_instr  = {hw1, hw0};
                f_seq_pc     = f_read_pc + 32'd4;
            end
            else if (lbuf_valid[1]) begin
                f_inst_ready = 1'b1;
                if (lbuf_fault[1]) begin
                    f_inst_fault  = 1'b1;
                    f_fault_mtval = f_read_pc + 32'd2;
                end
                else begin
                    f_raw_instr = {hw1, hw0};
                    f_seq_pc    = f_read_pc + 32'd4;
                end
            end
        end
    end

    // Number of occupied + in-flight slots determines if F0 can issue a new I-cache lookup.
    logic [1:0] lbuf_count;
    assign lbuf_count = {1'b0, lbuf_valid[0]} + {1'b0, lbuf_valid[1]};

    logic resp_arriving;
    assign resp_arriving = (icache.resp_valid || icache.resp_fault);
    logic resp_usable;
    assign resp_usable   = resp_arriving && !f_drop_resp && !f_redirect;

    // Issue next I-cache beat purely from FFs (never gated by EX branch redirect!).
    logic can_issue_fetch;
    logic [1:0] pending_slots;
    assign pending_slots   = lbuf_count + {1'b0, f_inflight};
    assign can_issue_fetch = !frontend_hold && !f_drop_resp && (pending_slots < 2'd2);

    assign icache.req_valid = can_issue_fetch;
    assign icache.req_addr  = f_req_pc;

    // Pure-FF consume/pop for line-buffer payload registers (never gated by f_redirect!).
    logic f_consume_raw;
    logic f_pop_line0_raw;
    assign f_consume_raw   = f_inst_ready && !stall_id && !frontend_hold;
    assign f_pop_line0_raw = f_consume_raw && (f_inst_fault || (f_seq_pc[31:3] != lbuf_addr[0][31:3]));
    assign f_consume       = f_consume_raw && !f_redirect;
    assign f_pop_line0     = f_pop_line0_raw && !f_redirect;

    // Fetch control & valid bits (updated on f_redirect).
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            f_req_pc      <= {PC_INIT[31:3], 3'b000};
            f_read_pc     <= PC_INIT;
            f_inflight    <= 1'b0;
            f_drop_resp   <= 1'b0;
            lbuf_valid[0] <= 1'b0;
            lbuf_valid[1] <= 1'b0;
        end
        else begin
            // Track in-flight I-cache transaction across redirects and FENCE.I invalidations.
            logic issue_fire;
            issue_fire = icache.req_valid && icache.req_ready;

            if (f_redirect) begin
                f_req_pc      <= {f_redirect_pc[31:3], 3'b000};
                f_read_pc     <= f_redirect_pc;
                lbuf_valid[0] <= 1'b0;
                lbuf_valid[1] <= 1'b0;
                if (mem_fence_i_done) begin
                    // I-cache invalidate aborts any prior F1 lookup, so nothing remains in-flight.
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
            else begin
                // Update in-flight flag
                if (resp_arriving) begin
                    f_drop_resp <= 1'b0;
                    f_inflight  <= issue_fire;
                end
                else if (issue_fire) begin
                    f_inflight <= 1'b1;
                end

                if (issue_fire) begin
                    f_req_pc <= f_req_pc + 32'd8;
                end

                if (f_consume) begin
                    f_read_pc <= f_seq_pc;
                end

                // Update 2-entry line buffer valid bits (payloads live in a separate block without f_redirect).
                if (f_pop_line0) begin
                    if (lbuf_valid[1]) begin
                        lbuf_valid[0] <= 1'b1;
                        lbuf_valid[1] <= resp_usable;
                    end
                    else if (resp_usable) begin
                        lbuf_valid[0] <= 1'b1;
                        lbuf_valid[1] <= 1'b0;
                    end
                    else begin
                        lbuf_valid[0] <= 1'b0;
                        lbuf_valid[1] <= 1'b0;
                    end
                end
                else if (resp_usable) begin
                    if (!lbuf_valid[0]) begin
                        lbuf_valid[0] <= 1'b1;
                    end
                    else if (!lbuf_valid[1]) begin
                        lbuf_valid[1] <= 1'b1;
                    end
                end
            end
        end
    end

    // Separate line-buffer payload registers so id_redirect / f_redirect never gates 192b lbuf CEs.
    logic resp_usable_raw;
    assign resp_usable_raw = resp_arriving && !f_drop_resp;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            lbuf_addr[0]  <= 32'd0;
            lbuf_addr[1]  <= 32'd0;
            lbuf_data[0]  <= 64'd0;
            lbuf_data[1]  <= 64'd0;
            lbuf_fault[0] <= 1'b0;
            lbuf_fault[1] <= 1'b0;
        end
        else begin
            if (f_pop_line0_raw) begin
                if (lbuf_valid[1]) begin
                    lbuf_addr[0]  <= lbuf_addr[1];
                    lbuf_data[0]  <= lbuf_data[1];
                    lbuf_fault[0] <= lbuf_fault[1];
                    if (resp_usable_raw) begin
                        lbuf_addr[1]  <= icache.resp_addr;
                        lbuf_data[1]  <= icache.resp_data;
                        lbuf_fault[1] <= icache.resp_fault;
                    end
                end
                else if (resp_usable_raw) begin
                    lbuf_addr[0]  <= icache.resp_addr;
                    lbuf_data[0]  <= icache.resp_data;
                    lbuf_fault[0] <= icache.resp_fault;
                end
            end
            else if (resp_usable_raw) begin
                if (!lbuf_valid[0]) begin
                    lbuf_addr[0]  <= icache.resp_addr;
                    lbuf_data[0]  <= icache.resp_data;
                    lbuf_fault[0] <= icache.resp_fault;
                end
                else if (!lbuf_valid[1]) begin
                    lbuf_addr[1]  <= icache.resp_addr;
                    lbuf_data[1]  <= icache.resp_data;
                    lbuf_fault[1] <= icache.resp_fault;
                end
            end
        end
    end

    // =========================================================================
    // IF-Stage Decompress & Decode -> IF/ID Pipeline Register
    // Running decompress/decode in IF keeps them off ID hazard -> stall_id -> lbuf.
    // =========================================================================
    logic [31:0] f_decomp_instr32;
    logic        f_decomp_illegal;
    nova_decompress u_decomp (
        .parcel(f_raw_instr[15:0]),
        .instr32(f_decomp_instr32),
        .illegal(f_decomp_illegal)
    );

    logic        f_is_comp;
    logic [31:0] f_instr32;
    logic        f_decomp_ill;
    assign f_is_comp    = is_comp && !f_inst_fault;
    assign f_instr32    = f_is_comp ? f_decomp_instr32 : f_raw_instr;
    assign f_decomp_ill = f_is_comp && f_decomp_illegal;

    nova_uop_t f_uop;
    nova_decode u_decode (
        .instr(f_instr32),
        .decomp_illegal(f_decomp_ill),
        .mstatus_fs(csr_fs),
        .frm(csr_frm),
        .uop(f_uop)
    );

    logic        id_valid;
    word_t       id_pc;
    word_t       id_seq_pc;
    logic [31:0] id_raw_instr;
    logic        id_is_comp;
    logic        id_fetch_fault;
    word_t       id_fault_mtval;
    nova_uop_t   id_uop;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            id_valid <= 1'b0;
        end
        else if (pipe_flush_mem || pipe_flush_ex || wb_csr_flush || id_redirect) begin
            id_valid <= 1'b0;
        end
        else if (!stall_id) begin
            id_valid <= f_consume;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            id_pc          <= 32'd0;
            id_seq_pc      <= 32'd0;
            id_raw_instr   <= 32'd0;
            id_is_comp     <= 1'b0;
            id_fetch_fault <= 1'b0;
            id_fault_mtval <= 32'd0;
            id_uop         <= '0;
        end
        else if (!stall_id && f_consume_raw) begin
            id_pc          <= f_read_pc;
            id_seq_pc      <= f_seq_pc;
            id_raw_instr   <= f_raw_instr;
            id_is_comp     <= f_is_comp;
            id_fetch_fault <= f_inst_fault;
            id_fault_mtval <= f_fault_mtval;
            id_uop         <= f_uop;
        end
    end

    // =========================================================================
    // ID Stage: GShare+RAS Early Predict, RF Read, Hazard Detection
    // =========================================================================

    // Lightweight GShare PHT + RAS queried in ID for 1-bubble taken branches/JAL/RET.
    localparam int GSHARE_ENTRIES = 1 << BHT_INDEX_W;
    localparam int RAS_PTR_W      = (RAS_DEPTH > 1) ? $clog2(RAS_DEPTH) : 1;

    (* ram_style = "distributed" *) logic [1:0] pht [0:GSHARE_ENTRIES-1];
    logic [11:0] ghr_r;
    logic [30:0] ras [0:RAS_DEPTH-1];
    logic [RAS_PTR_W-1:0] ras_tos;

    initial begin
        for (int i = 0; i < GSHARE_ENTRIES; i++) begin
            pht[i] = 2'b01;
        end
    end

    logic [BHT_INDEX_W-1:0] id_pht_idx;
    logic [1:0]             id_pht_cnt;
    logic                   id_is_cond;
    logic                   id_is_jal;
    logic                   id_is_jalr;
    logic                   id_is_call;
    logic                   id_is_ret;
    logic                   id_pred_taken;
    word_t                  id_pred_target;

    assign id_pht_idx = id_pc[1 +: BHT_INDEX_W] ^ ghr_r[BHT_INDEX_W-1:0];
    assign id_pht_cnt = pht[id_pht_idx];
    assign id_is_cond = (id_uop.fu == FU_BRANCH) && (id_uop.br_op inside {BR_BEQ, BR_BNE, BR_BLT, BR_BGE, BR_BLTU, BR_BGEU});
    assign id_is_jal  = (id_uop.fu == FU_BRANCH) && (id_uop.br_op == BR_JAL);
    assign id_is_jalr = (id_uop.fu == FU_BRANCH) && (id_uop.br_op == BR_JALR);
    assign id_is_call = (id_is_jal || id_is_jalr) && (id_uop.rd == 5'd1 || id_uop.rd == 5'd5);
    assign id_is_ret  = id_is_jalr && (id_uop.rs1 == 5'd1 || id_uop.rs1 == 5'd5) && (id_uop.rd != id_uop.rs1);

    always_comb begin
        id_pred_taken  = 1'b0;
        id_pred_target = id_seq_pc;
        if (id_valid && !id_fetch_fault && !id_uop.illegal) begin
            if (id_is_jal) begin
                id_pred_taken  = 1'b1;
                id_pred_target = id_pc + id_uop.imm;
            end
            else if (id_is_cond) begin
                id_pred_taken  = id_pht_cnt[1];
                id_pred_target = id_pc + id_uop.imm;
            end
            else if (id_is_ret) begin
                id_pred_taken  = 1'b1;
                id_pred_target = {ras[ras_tos], 1'b0};
            end
        end
    end

    assign id_redirect    = id_pred_taken && !stall_id && !pipe_flush_ex && !pipe_flush_mem;
    assign id_redirect_pc = id_pred_target;

    // Register file reads with WB bypass.
    logic [31:0] id_rs1_int;
    logic [31:0] id_rs2_int;
    logic [63:0] id_rs1_fp;
    logic [63:0] id_rs2_fp;
    logic [63:0] id_rs3_fp;

    assign id_rs1_int = (id_uop.rs1 == 5'd0) ? 32'd0 :
                        (wb_valid && wb_rd_en && !wb_rd_fp && wb_rd == id_uop.rs1) ? wb_int_val : int_rf[id_uop.rs1];
    assign id_rs2_int = (id_uop.rs2 == 5'd0) ? 32'd0 :
                        (wb_valid && wb_rd_en && !wb_rd_fp && wb_rd == id_uop.rs2) ? wb_int_val : int_rf[id_uop.rs2];
    assign id_rs1_fp  = (wb_valid && wb_rd_en && wb_rd_fp && wb_rd == id_uop.rs1) ? wb_fp_val : fp_rf[id_uop.rs1];
    assign id_rs2_fp  = (wb_valid && wb_rd_en && wb_rd_fp && wb_rd == id_uop.rs2) ? wb_fp_val : fp_rf[id_uop.rs2];
    assign id_rs3_fp  = (wb_valid && wb_rd_en && wb_rd_fp && wb_rd == id_uop.rs3) ? wb_fp_val : fp_rf[id_uop.rs3];

    // =========================================================================
    // Pipeline State Declarations for EX & MEM
    // =========================================================================
    logic        ex_valid;
    word_t       ex_pc;
    word_t       ex_seq_pc;
    logic [31:0] ex_raw_instr;
    logic        ex_is_comp;
    nova_uop_t   ex_uop;
    logic        ex_fault;
    word_t       ex_fault_cause;
    word_t       ex_fault_mtval;
    logic [31:0] ex_rs1_int;
    logic [31:0] ex_rs2_int;
    logic [63:0] ex_rs1_fp;
    logic [63:0] ex_rs2_fp;
    logic [63:0] ex_rs3_fp;
    logic        ex_pred_taken;
    word_t       ex_pred_target;
    logic [11:0] ex_ghr;
    logic        ex_is_cond;
    logic        ex_is_call;
    logic        ex_is_ret;

    logic        mem_valid;
    word_t       mem_pc;
    word_t       mem_seq_pc;
    word_t       mem_pc_after;
    logic [31:0] mem_raw_instr;
    nova_uop_t   mem_uop;
    logic        mem_fault;
    word_t       mem_fault_cause;
    word_t       mem_fault_mtval;
    logic [31:0] mem_int_val;
    logic [63:0] mem_fp_val;
    logic        mem_fflags_we;
    logic [4:0]  mem_fflags;
    word_t       mem_addr;
    logic        mem_dcache_inflight;
    logic        mem_csr_we;
    word_t       mem_csr_wdata;
    logic        mem_is_sc_fail;
    logic [31:0] mem_amo_wdata;
    logic        mem_amo_did_rw;

    // Stall & hazard detection in ID.
    logic id_needs_serialize;
    assign id_needs_serialize = id_valid && !id_fetch_fault && !id_uop.illegal &&
                                (id_uop.fu == FU_CSR || id_uop.fu == FU_SYSTEM);

    // Wait in ID if older CSR/system/serialize op is in flight, OR if EX has a non-EX-bypassable producer
    // (Load, MUL, CLMUL, DIV, FPU, AMO, CSR) whose destination matches ID's source.
    logic ex_non_bypassable;
    assign ex_non_bypassable = ex_valid && !ex_fault && ex_uop.rd_en &&
                               (ex_uop.fu != FU_ALU && ex_uop.fu != FU_BRANCH);

    logic id_ex_int_haz;
    logic id_ex_fp_haz;
    assign id_ex_int_haz = ex_non_bypassable && !ex_uop.rd_fp && (ex_uop.rd != 5'd0) &&
                           ((id_uop.rs1_en && !id_uop.rs1_fp && id_uop.rs1 == ex_uop.rd) ||
                            (id_uop.rs2_en && !id_uop.rs2_fp && id_uop.rs2 == ex_uop.rd));
    assign id_ex_fp_haz  = ex_non_bypassable && ex_uop.rd_fp &&
                           ((id_uop.rs1_en && id_uop.rs1_fp && id_uop.rs1 == ex_uop.rd) ||
                            (id_uop.rs2_en && id_uop.rs2_fp && id_uop.rs2 == ex_uop.rd) ||
                            (id_uop.rs3_en && id_uop.rs3 == ex_uop.rd));

    // Also stall ID for 1 cycle on a MEM-stage load dependency so loads forward from WB FFs
    // (breaking D-cache M1 hit -> EX ALU -> branch redirect!).
    logic mem_is_load_prod;
    logic id_mem_int_haz;
    logic id_mem_fp_haz;
    assign mem_is_load_prod = mem_valid && !mem_fault && mem_dcache_inflight && mem_uop.mem_load && mem_uop.rd_en;
    assign id_mem_int_haz   = mem_is_load_prod && !mem_uop.rd_fp && (mem_uop.rd != 5'd0) &&
                              ((id_uop.rs1_en && !id_uop.rs1_fp && id_uop.rs1 == mem_uop.rd) ||
                               (id_uop.rs2_en && !id_uop.rs2_fp && id_uop.rs2 == mem_uop.rd));
    assign id_mem_fp_haz    = mem_is_load_prod && mem_uop.rd_fp &&
                              ((id_uop.rs1_en && id_uop.rs1_fp && id_uop.rs1 == mem_uop.rd) ||
                               (id_uop.rs2_en && id_uop.rs2_fp && id_uop.rs2 == mem_uop.rd) ||
                               (id_uop.rs3_en && id_uop.rs3 == mem_uop.rd));

    // Also stall ID if MEM is waiting on a multi-cycle op (e.g., D-cache miss) or if a serializing op is active.
    logic serialize_wait;
    assign serialize_wait = (id_needs_serialize && (ex_valid || mem_valid || wb_valid)) ||
                            (ex_valid && (ex_uop.fu == FU_CSR || ex_uop.fu == FU_SYSTEM)) ||
                            (mem_valid && (mem_uop.fu == FU_CSR || mem_uop.fu == FU_SYSTEM)) ||
                            (wb_valid && (wb_csr_we || wb_is_mret || wb_is_wfi));

    logic stall_mem;
    assign stall_id = stall_ex || id_ex_int_haz || id_ex_fp_haz || id_mem_int_haz || id_mem_fp_haz ||
                      serialize_wait || wfi_sleeping || sim_halted;

    // ID -> EX valid register (kept separate from data registers so pipe_flush_ex never gates EX operand CEs).
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ex_valid <= 1'b0;
        end
        else if (pipe_flush_mem || pipe_flush_ex) begin
            ex_valid <= 1'b0;
        end
        else if (!stall_ex) begin
            ex_valid <= id_valid && !stall_id;
        end
    end

    // Pre-decoded EX forwarding select FFs (eliminates 5-bit rd/rs comparators from EX critical paths).
    logic ex_fwd_rs1_mem, ex_fwd_rs1_wb;
    logic ex_fwd_rs2_mem, ex_fwd_rs2_wb;
    logic ex_fwd_fp1_mem, ex_fwd_fp1_wb;
    logic ex_fwd_fp2_mem, ex_fwd_fp2_wb;
    logic ex_fwd_fp3_mem, ex_fwd_fp3_wb;

    logic ex_next_mem_int_v, ex_next_mem_fp_v;
    logic mem_next_wb_int_v, mem_next_wb_fp_v;
    assign ex_next_mem_int_v = ex_valid && !ex_fault && !(ex_uop.fu == FU_LSU && ex_uop.mem_load) &&
                               ex_uop.rd_en && !ex_uop.rd_fp && (ex_uop.rd != 5'd0);
    assign ex_next_mem_fp_v  = ex_valid && !ex_fault && !(ex_uop.fu == FU_LSU && ex_uop.mem_load) &&
                               ex_uop.rd_en &&  ex_uop.rd_fp;
    assign mem_next_wb_int_v = mem_valid && !mem_fault && !(mem_dcache_inflight && mem_uop.mem_load) &&
                               mem_uop.rd_en && !mem_uop.rd_fp && (mem_uop.rd != 5'd0);
    assign mem_next_wb_fp_v  = mem_valid && !mem_fault && !(mem_dcache_inflight && mem_uop.mem_load) &&
                               mem_uop.rd_en &&  mem_uop.rd_fp;

    // ID -> EX payload registers (updated whenever EX advances, independent of pipe_flush_ex).
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ex_pc          <= 32'd0;
            ex_seq_pc      <= 32'd0;
            ex_raw_instr   <= 32'd0;
            ex_is_comp     <= 1'b0;
            ex_uop         <= '0;
            ex_fault       <= 1'b0;
            ex_fault_cause <= 32'd0;
            ex_fault_mtval <= 32'd0;
            ex_rs1_int     <= 32'd0;
            ex_rs2_int     <= 32'd0;
            ex_rs1_fp      <= 64'd0;
            ex_rs2_fp      <= 64'd0;
            ex_rs3_fp      <= 64'd0;
            ex_pred_taken  <= 1'b0;
            ex_pred_target <= 32'd0;
            ex_ghr         <= 12'd0;
            ex_is_cond     <= 1'b0;
            ex_is_call     <= 1'b0;
            ex_is_ret      <= 1'b0;
            ex_fwd_rs1_mem <= 1'b0;
            ex_fwd_rs1_wb  <= 1'b0;
            ex_fwd_rs2_mem <= 1'b0;
            ex_fwd_rs2_wb  <= 1'b0;
            ex_fwd_fp1_mem <= 1'b0;
            ex_fwd_fp1_wb  <= 1'b0;
            ex_fwd_fp2_mem <= 1'b0;
            ex_fwd_fp2_wb  <= 1'b0;
            ex_fwd_fp3_mem <= 1'b0;
            ex_fwd_fp3_wb  <= 1'b0;
        end
        else if (!stall_ex) begin
            if (id_valid && !stall_id) begin
                ex_pc          <= id_pc;
                ex_seq_pc      <= id_seq_pc;
                ex_raw_instr   <= id_raw_instr;
                ex_is_comp     <= id_is_comp;
                ex_uop         <= id_uop;
                ex_rs1_int     <= id_rs1_int;
                ex_rs2_int     <= id_rs2_int;
                ex_rs1_fp      <= id_rs1_fp;
                ex_rs2_fp      <= id_rs2_fp;
                ex_rs3_fp      <= id_rs3_fp;
                ex_pred_taken  <= id_pred_taken;
                ex_pred_target <= id_pred_target;
                ex_ghr         <= ghr_r;
                ex_is_cond     <= id_is_cond;
                ex_is_call     <= id_is_call;
                ex_is_ret      <= id_is_ret;

                ex_fwd_rs1_mem <= ex_next_mem_int_v && (id_uop.rs1 == ex_uop.rd);
                ex_fwd_rs1_wb  <= mem_next_wb_int_v && (id_uop.rs1 == mem_uop.rd);
                ex_fwd_rs2_mem <= ex_next_mem_int_v && (id_uop.rs2 == ex_uop.rd);
                ex_fwd_rs2_wb  <= mem_next_wb_int_v && (id_uop.rs2 == mem_uop.rd);
                ex_fwd_fp1_mem <= ex_next_mem_fp_v  && (id_uop.rs1 == ex_uop.rd);
                ex_fwd_fp1_wb  <= mem_next_wb_fp_v  && (id_uop.rs1 == mem_uop.rd);
                ex_fwd_fp2_mem <= ex_next_mem_fp_v  && (id_uop.rs2 == ex_uop.rd);
                ex_fwd_fp2_wb  <= mem_next_wb_fp_v  && (id_uop.rs2 == mem_uop.rd);
                ex_fwd_fp3_mem <= ex_next_mem_fp_v  && (id_uop.rs3 == ex_uop.rd);
                ex_fwd_fp3_wb  <= mem_next_wb_fp_v  && (id_uop.rs3 == mem_uop.rd);

                if (id_fetch_fault) begin
                    ex_fault       <= 1'b1;
                    ex_fault_cause <= INSTRUCTION_ACCESS_FAULT;
                    ex_fault_mtval <= id_fault_mtval;
                end
                else if (id_uop.illegal) begin
                    ex_fault       <= 1'b1;
                    ex_fault_cause <= ILLEGAL_INSTRUCTION;
                    ex_fault_mtval <= id_raw_instr;
                end
                else if (id_uop.fu == FU_SYSTEM && id_uop.sys_op == NSYS_ECALL) begin
                    ex_fault       <= 1'b1;
                    ex_fault_cause <= ENVIRONMENT_CALL;
                    ex_fault_mtval <= 32'd0;
                end
                else if (id_uop.fu == FU_SYSTEM && id_uop.sys_op == NSYS_EBREAK) begin
                    ex_fault       <= 1'b1;
                    ex_fault_cause <= BREAKPOINT;
                    ex_fault_mtval <= 32'd0;
                end
                else begin
                    ex_fault       <= 1'b0;
                    ex_fault_cause <= 32'd0;
                    ex_fault_mtval <= 32'd0;
                end
            end
        end
        else if (ex_valid) begin
            // Capture draining WB results into stalled EX operand latches and shift MEM->WB flags.
            if (ex_fwd_rs1_wb) begin
                ex_rs1_int <= wb_int_val;
            end
            if (ex_fwd_rs2_wb) begin
                ex_rs2_int <= wb_int_val;
            end
            if (ex_fwd_fp1_wb) begin
                ex_rs1_fp <= wb_fp_val;
            end
            if (ex_fwd_fp2_wb) begin
                ex_rs2_fp <= wb_fp_val;
            end
            if (ex_fwd_fp3_wb) begin
                ex_rs3_fp <= wb_fp_val;
            end

            if (!stall_mem) begin
                ex_fwd_rs1_wb  <= ex_fwd_rs1_mem;
                ex_fwd_rs2_wb  <= ex_fwd_rs2_mem;
                ex_fwd_fp1_wb  <= ex_fwd_fp1_mem;
                ex_fwd_fp2_wb  <= ex_fwd_fp2_mem;
                ex_fwd_fp3_wb  <= ex_fwd_fp3_mem;
                ex_fwd_rs1_mem <= 1'b0;
                ex_fwd_rs2_mem <= 1'b0;
                ex_fwd_fp1_mem <= 1'b0;
                ex_fwd_fp2_mem <= 1'b0;
                ex_fwd_fp3_mem <= 1'b0;
            end
            else begin
                ex_fwd_rs1_wb <= 1'b0;
                ex_fwd_rs2_wb <= 1'b0;
                ex_fwd_fp1_wb <= 1'b0;
                ex_fwd_fp2_wb <= 1'b0;
                ex_fwd_fp3_wb <= 1'b0;
            end
        end
    end

    // =========================================================================
    // EX Stage: Forwarding + ALU + Branch + MUL/CLMUL/DIV + FPU + LSU/AMO
    // =========================================================================
    logic [31:0] mem_fwd_int;
    logic [63:0] mem_fwd_fp;

    logic [31:0] fwd_rs1_int;
    logic [31:0] fwd_rs2_int;
    logic [63:0] fwd_rs1_fp;
    logic [63:0] fwd_rs2_fp;
    logic [63:0] fwd_rs3_fp;

    always_comb begin
        if (ex_fwd_rs1_mem) begin
            fwd_rs1_int = mem_fwd_int;
        end
        else if (ex_fwd_rs1_wb) begin
            fwd_rs1_int = wb_int_val;
        end
        else begin
            fwd_rs1_int = ex_rs1_int;
        end

        if (ex_fwd_rs2_mem) begin
            fwd_rs2_int = mem_fwd_int;
        end
        else if (ex_fwd_rs2_wb) begin
            fwd_rs2_int = wb_int_val;
        end
        else begin
            fwd_rs2_int = ex_rs2_int;
        end

        if (ex_fwd_fp1_mem) begin
            fwd_rs1_fp = mem_fwd_fp;
        end
        else if (ex_fwd_fp1_wb) begin
            fwd_rs1_fp = wb_fp_val;
        end
        else begin
            fwd_rs1_fp = ex_rs1_fp;
        end

        if (ex_fwd_fp2_mem) begin
            fwd_rs2_fp = mem_fwd_fp;
        end
        else if (ex_fwd_fp2_wb) begin
            fwd_rs2_fp = wb_fp_val;
        end
        else begin
            fwd_rs2_fp = ex_rs2_fp;
        end

        if (ex_fwd_fp3_mem) begin
            fwd_rs3_fp = mem_fwd_fp;
        end
        else if (ex_fwd_fp3_wb) begin
            fwd_rs3_fp = wb_fp_val;
        end
        else begin
            fwd_rs3_fp = ex_rs3_fp;
        end
    end

    // Integer ALU + Branch Comparator
    logic [31:0] alu_op_a;
    logic [31:0] alu_op_b;
    logic [31:0] alu_res;
    logic        br_taken;

    assign alu_op_a = ex_uop.use_pc  ? ex_pc      : fwd_rs1_int;
    assign alu_op_b = ex_uop.use_imm ? ex_uop.imm : fwd_rs2_int;

    nova_alu u_alu (
        .alu_op(ex_uop.alu_op),
        .br_op(ex_uop.br_op),
        .op_a(alu_op_a),
        .op_b(alu_op_b),
        .result(alu_res),
        .branch_taken(br_taken)
    );

    // Branch target & mispredict resolution in EX (registered into MEM to break EX->Fetch critical path).
    word_t ex_jalr_sum;
    word_t ex_actual_target;
    logic  ex_br_mispredict;
    logic  ex_branch_exec;
    logic  mem_br_mispredict;
    word_t mem_br_target;

    assign ex_jalr_sum      = fwd_rs1_int + ex_uop.imm;
    assign ex_actual_target = !br_taken ? ex_seq_pc :
                              (ex_uop.br_op == BR_JALR) ? {ex_jalr_sum[31:1], 1'b0} :
                              (ex_pc + ex_uop.imm);
    assign ex_branch_exec   = ex_valid && !ex_fault && (ex_uop.fu == FU_BRANCH) && !stall_mem && !pipe_flush_mem;
    assign ex_br_mispredict = ex_branch_exec && ((br_taken != ex_pred_taken) || (ex_actual_target != ex_pred_target));
    assign pipe_flush_ex    = 1'b0;
    assign ex_redirect_pc   = 32'd0;

    // Registered 1-cycle PHT update decouples pht LUTRAM WE from dcache stall_mem and br_taken.
    logic                   pht_upd_v;
    logic [BHT_INDEX_W-1:0] pht_upd_idx;
    logic                   pht_upd_taken;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            pht_upd_v     <= 1'b0;
            pht_upd_idx   <= '0;
            pht_upd_taken <= 1'b0;
        end
        else begin
            pht_upd_v     <= ex_branch_exec && ex_is_cond;
            pht_upd_idx   <= ex_pc[1 +: BHT_INDEX_W] ^ ex_ghr[BHT_INDEX_W-1:0];
            pht_upd_taken <= br_taken;
        end
    end

    // Update GShare PHT in a dedicated synchronous block so Vivado infers LUTRAM.
    always_ff @(posedge clk) begin
        if (pht_upd_v) begin
            logic [1:0] oc;
            oc = pht[pht_upd_idx];
            if (pht_upd_taken) begin
                pht[pht_upd_idx] <= (oc == 2'b11) ? 2'b11 : (oc + 2'b01);
            end
            else begin
                pht[pht_upd_idx] <= (oc == 2'b00) ? 2'b00 : (oc - 2'b01);
            end
        end
    end

    // Update GHR and RAS on resolved branches in EX.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ghr_r   <= 12'd0;
            ras_tos <= '0;
            for (int i = 0; i < RAS_DEPTH; i++) begin
                ras[i] <= 31'd0;
            end
        end
        else if (ex_branch_exec) begin
            if (ex_is_cond) begin
                ghr_r <= {ex_ghr[10:0], br_taken};
            end
            if (ex_is_call) begin
                logic [RAS_PTR_W-1:0] ntos;
                ntos      = ras_tos + RAS_PTR_W'(1);
                ras_tos   <= ntos;
                ras[ntos] <= ex_seq_pc[31:1];
            end
            else if (ex_is_ret) begin
                ras_tos <= ras_tos - RAS_PTR_W'(1);
            end
        end
    end

    // Multi-cycle execution units in EX: MUL, CLMUL, DIV, FPU.
    logic        ex_unit_started;
    logic        ex_mul_req, ex_clmul_req, ex_div_req, ex_fpu_req;
    logic        mul_done, clmul_done, div_busy, div_done;
    logic [31:0] mul_res, clmul_res, div_res;

    logic        fpu_ds_busy;
    logic        fpu_misc_v, fpu_cvt_v, fpu_fma_v, fpu_ds_v;
    logic [5:0]  fpu_misc_t, fpu_cvt_t, fpu_fma_t, fpu_ds_t;
    logic [63:0] fpu_misc_fp, fpu_cvt_fp, fpu_fma_fp, fpu_ds_fp;
    logic [31:0] fpu_misc_int, fpu_cvt_int;
    logic [4:0]  fpu_misc_ff, fpu_cvt_ff, fpu_fma_ff, fpu_ds_ff;

    logic ex_active_ok;
    logic ex_mc_start_ok;
    assign ex_active_ok   = ex_valid && !ex_fault && !pipe_flush_mem && !stall_mem;
    // Pure-FF multi-cycle start qualification (omits dcache.resp_valid so D-cache tag BRAM
    // never drives u_div/u_fpu/u_mul/u_clmul CEs; stalls 1 cycle only right behind a MEM load/store).
    assign ex_mc_start_ok = ex_valid && !ex_fault && !mem_flush_no_dc && !mem_dcache_inflight;

    assign ex_mul_req   = ex_mc_start_ok && (ex_uop.fu == FU_MUL)   && !ex_unit_started;
    assign ex_clmul_req = ex_mc_start_ok && (ex_uop.fu == FU_CLMUL) && !ex_unit_started;
    assign ex_div_req   = ex_mc_start_ok && (ex_uop.fu == FU_DIV)   && !ex_unit_started && !div_busy;
    assign ex_fpu_req   = ex_mc_start_ok && (ex_uop.fu == FU_FPU)   && !ex_unit_started && !fpu_ds_busy;

    nova_mul u_mul (
        .clk(clk), .n_rst(n_rst),
        .valid_in(ex_mul_req), .op_in(ex_uop.mul_op),
        .op_a(fwd_rs1_int), .op_b(fwd_rs2_int),
        .valid_out(mul_done), .result(mul_res)
    );

    nova_clmul u_clmul (
        .clk(clk), .n_rst(n_rst),
        .valid_in(ex_clmul_req), .op_in(ex_uop.clmul_op),
        .op_a(fwd_rs1_int), .op_b(fwd_rs2_int),
        .valid_out(clmul_done), .result(clmul_res)
    );

    nova_div u_div (
        .clk(clk), .n_rst(n_rst), .flush(pipe_flush_mem),
        .start(ex_div_req), .op_in(ex_uop.div_op),
        .dividend(fwd_rs1_int), .divisor(fwd_rs2_int),
        .busy(div_busy), .done(div_done), .result(div_res)
    );

    logic        fpu_any_done;
    logic [63:0] fpu_done_fp;
    logic [31:0] fpu_done_int;
    logic [4:0]  fpu_done_ff;

    if (SHARED_FPU) begin : gen_shared_fpu
        logic         sfpu_req_v;
        nova_fpu_op_t sfpu_op_r;
        logic         sfpu_dbl_r;
        logic [2:0]   sfpu_rm_r;
        logic [63:0]  sfpu_rs1_fp_r;
        logic [63:0]  sfpu_rs2_fp_r;
        logic [63:0]  sfpu_rs3_fp_r;
        logic [31:0]  sfpu_rs1_int_r;

        wire sfpu_grant = sfpu_resp[102];

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                sfpu_req_v     <= 1'b0;
                sfpu_op_r      <= NFPU_NONE;
                sfpu_dbl_r     <= 1'b0;
                sfpu_rm_r      <= 3'd0;
                sfpu_rs1_fp_r  <= 64'd0;
                sfpu_rs2_fp_r  <= 64'd0;
                sfpu_rs3_fp_r  <= 64'd0;
                sfpu_rs1_int_r <= 32'd0;
            end
            else if (ex_fpu_req) begin
                sfpu_req_v     <= 1'b1;
                sfpu_op_r      <= ex_uop.fpu_op;
                sfpu_dbl_r     <= ex_uop.fp_double;
                sfpu_rm_r      <= ex_uop.fp_rm;
                sfpu_rs1_fp_r  <= fwd_rs1_fp;
                sfpu_rs2_fp_r  <= fwd_rs2_fp;
                sfpu_rs3_fp_r  <= fwd_rs3_fp;
                sfpu_rs1_int_r <= fwd_rs1_int;
            end
            else if (sfpu_grant) begin
                sfpu_req_v <= 1'b0;
            end
        end

        assign sfpu_req     = {sfpu_req_v, sfpu_op_r, sfpu_dbl_r, sfpu_rm_r,
                               sfpu_rs1_fp_r, sfpu_rs2_fp_r, sfpu_rs3_fp_r, sfpu_rs1_int_r};
        assign fpu_ds_busy  = 1'b0;
        assign fpu_any_done = sfpu_resp[101];
        assign fpu_done_fp  = sfpu_resp[100:37];
        assign fpu_done_int = sfpu_resp[36:5];
        assign fpu_done_ff  = sfpu_resp[4:0];
        assign fpu_misc_v   = 1'b0;
        assign fpu_cvt_v    = 1'b0;
        assign fpu_fma_v    = 1'b0;
        assign fpu_ds_v     = 1'b0;
        assign fpu_misc_t   = 6'd0;
        assign fpu_cvt_t    = 6'd0;
        assign fpu_fma_t    = 6'd0;
        assign fpu_ds_t     = 6'd0;
        assign fpu_misc_fp  = 64'd0;
        assign fpu_cvt_fp   = 64'd0;
        assign fpu_fma_fp   = 64'd0;
        assign fpu_ds_fp    = 64'd0;
        assign fpu_misc_int = 32'd0;
        assign fpu_cvt_int  = 32'd0;
        assign fpu_misc_ff  = 5'd0;
        assign fpu_cvt_ff   = 5'd0;
        assign fpu_fma_ff   = 5'd0;
        assign fpu_ds_ff    = 5'd0;
    end
    else begin : gen_private_fpu
        assign sfpu_req = 234'd0;

        nova_fpu #(.TAG_W(6)) u_fpu (
            .clk(clk), .n_rst(n_rst), .flush(pipe_flush_mem),
            .req_valid(ex_fpu_req), .req_tag(6'd1), .req_op(ex_uop.fpu_op),
            .req_double(ex_uop.fp_double), .req_rm(ex_uop.fp_rm),
            .req_rs1_fp(fwd_rs1_fp), .req_rs2_fp(fwd_rs2_fp), .req_rs3_fp(fwd_rs3_fp),
            .req_rs1_int(fwd_rs1_int), .divsqrt_busy(fpu_ds_busy),
            .misc_valid(fpu_misc_v), .misc_tag(fpu_misc_t), .misc_fp_res(fpu_misc_fp), .misc_int_res(fpu_misc_int), .misc_fflags(fpu_misc_ff),
            .cvt_valid(fpu_cvt_v), .cvt_tag(fpu_cvt_t), .cvt_fp_res(fpu_cvt_fp), .cvt_int_res(fpu_cvt_int), .cvt_fflags(fpu_cvt_ff),
            .fma_valid(fpu_fma_v), .fma_tag(fpu_fma_t), .fma_fp_res(fpu_fma_fp), .fma_fflags(fpu_fma_ff),
            .ds_valid(fpu_ds_v), .ds_tag(fpu_ds_t), .ds_fp_res(fpu_ds_fp), .ds_fflags(fpu_ds_ff)
        );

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
    end

    // =========================================================================
    // LSU Address Generation, Alignment/Atomic Faults, LR/SC Reservation, AMO FSM
    // =========================================================================
    word_t ex_lsu_addr;
    logic  ex_lsu_misaligned;
    logic  ex_amo_out_of_ram;
    logic  ex_lsu_fault;
    word_t ex_lsu_fault_cause;

    // Compute low 3 bits independently of the 32-bit carry chain and check AMO range directly on fwd_rs1_int
    // (AMOs have zero immediate offset), keeping ex_lsu_fault off the 32-bit adder -> dcache.req_valid path.
    logic [2:0] ex_lsu_addr_lo;
    assign ex_lsu_addr    = (ex_uop.amo_op != NAMO_NONE) ? fwd_rs1_int : (fwd_rs1_int + ex_uop.imm);
    assign ex_lsu_addr_lo = (ex_uop.amo_op != NAMO_NONE) ? fwd_rs1_int[2:0] : (fwd_rs1_int[2:0] + ex_uop.imm[2:0]);

    always_comb begin
        case (ex_uop.mem_size)
            MEM_HALF: begin
                ex_lsu_misaligned = ex_lsu_addr_lo[0];
            end

            MEM_WORD: begin
                ex_lsu_misaligned = |ex_lsu_addr_lo[1:0];
            end

            MEM_DOUBLE: begin
                ex_lsu_misaligned = |ex_lsu_addr_lo[2:0];
            end

            default: begin
                ex_lsu_misaligned = 1'b0;
            end
        endcase
    end

    assign ex_amo_out_of_ram = (ex_uop.amo_op != NAMO_NONE) && !memory_map_pkg::is_reservable(fwd_rs1_int);

    always_comb begin
        ex_lsu_fault       = 1'b0;
        ex_lsu_fault_cause = 32'd0;
        if (ex_valid && !ex_fault && (ex_uop.fu == FU_LSU)) begin
            if (ex_lsu_misaligned) begin
                ex_lsu_fault       = 1'b1;
                ex_lsu_fault_cause = (ex_uop.mem_store) ? STORE_MISALIGNED : LOAD_MISALIGNED;
            end
            else if (ex_amo_out_of_ram) begin
                ex_lsu_fault       = 1'b1;
                ex_lsu_fault_cause = (ex_uop.amo_op == NAMO_LR) ? LOAD_ACCESS_FAULT : STORE_ACCESS_FAULT;
            end
        end
    end

    // LR/SC reservation tracker.
    localparam int RES_SHIFT = $clog2(RESERVATION_BYTES);
    logic               res_valid;
    logic [31:RES_SHIFT] res_addr;
    logic               res_match;
    assign res_match = res_valid && (res_addr == fwd_rs1_int[31:RES_SHIFT]);

    // Locked atomic sub-FSM in EX (handles SC.W and all AMOs cleanly under dcache.lock).
    typedef enum logic [2:0] {
        AMO_IDLE,
        AMO_LOCK_WAIT,
        AMO_READ_WAIT,
        AMO_COMPUTE,
        AMO_WRITE_REQ,
        AMO_WRITE_WAIT,
        AMO_DONE
    } amo_state_t;

    amo_state_t  amo_state;
    logic [31:0] amo_old_val;
    logic [31:0] amo_new_val;
    logic [31:0] amo_write_val;
    logic        amo_sc_succeeded;
    logic        amo_access_fault;

    nova_amo u_amo (
        .amo_op(ex_uop.amo_op),
        .mem_val(amo_old_val),
        .rs2_val(fwd_rs2_int),
        .write_val(amo_write_val)
    );

    logic ex_is_locked_atomic;
    assign ex_is_locked_atomic = ex_active_ok && (ex_uop.fu == FU_LSU) && !ex_lsu_fault &&
                                 (ex_uop.amo_op != NAMO_NONE) && (ex_uop.amo_op != NAMO_LR);

    // Pure-FF ordinary LSU request qualification (no dependency on dcache.resp_valid or
    // stall_mem): dcache.req_ready is already 0 during mem_dcache_wait and dcache.resp_fault.
    logic mem_flush_no_dc;
    assign mem_flush_no_dc = (mem_valid && mem_fault) ||
                             (mem_valid && mem_br_mispredict) ||
                             (csr_irq_global && mem_valid && !mem_fault && !mem_dcache_inflight &&
                              !wb_valid && (sys_state == SYS_IDLE)) ||
                             (mem_valid && !mem_fault && (mem_uop.fu == FU_SYSTEM)) ||
                             (sys_state != SYS_IDLE);

    logic ex_is_ordinary_lsu;
    assign ex_is_ordinary_lsu = ex_valid && !ex_fault && !ex_lsu_fault && !mem_flush_no_dc &&
                                (ex_uop.fu == FU_LSU) &&
                                (ex_uop.amo_op == NAMO_NONE || ex_uop.amo_op == NAMO_LR);

    // D-cache request mux: ordinary LSU (from EX) vs locked atomic FSM.
    // Keep req_wdata independent of res_match/ex_is_locked_atomic and use independent
    // 3-bit ex_lsu_addr_lo for req_addr[2:0] so m1_wdata byte-shift has no 32-bit carry chain.
    always_comb begin
        dcache.req_valid = 1'b0;
        dcache.req_write = 1'b0;
        dcache.req_size  = ex_uop.mem_size;
        dcache.req_addr  = {ex_lsu_addr[31:3], ex_lsu_addr_lo};
        dcache.req_wdata = (amo_state == AMO_WRITE_REQ)
            ? {32'd0, amo_new_val}
            : (ex_uop.rs2_fp ? fwd_rs2_fp : {32'd0, fwd_rs2_int});
        dcache.lock      = 1'b0;
        dcache.lock_addr = fwd_rs1_int;

        if (ex_is_locked_atomic) begin
            case (amo_state)
                AMO_LOCK_WAIT: begin
                    dcache.lock = 1'b1;
                    if (!dcache.lock_wait) begin
                        if (ex_uop.amo_op == NAMO_SC) begin
                            if (res_match) begin
                                dcache.req_valid = 1'b1;
                                dcache.req_write = 1'b1;
                                dcache.req_size  = MEM_WORD;
                            end
                        end
                        else begin
                            // AMO: issue read first
                            dcache.req_valid = 1'b1;
                            dcache.req_write = 1'b0;
                            dcache.req_size  = MEM_WORD;
                        end
                    end
                end

                AMO_READ_WAIT, AMO_COMPUTE: begin
                    dcache.lock = 1'b1;
                end

                AMO_WRITE_REQ: begin
                    dcache.lock      = 1'b1;
                    dcache.req_valid = 1'b1;
                    dcache.req_write = 1'b1;
                    dcache.req_size  = MEM_WORD;
                end

                AMO_WRITE_WAIT: begin
                    dcache.lock = 1'b1;
                end

                default: begin
                end
            endcase
        end
        else if (ex_is_ordinary_lsu) begin
            dcache.req_valid = 1'b1;
            dcache.req_write = ex_uop.mem_store;
        end
    end

    // Track multi-cycle unit completion and locked atomic FSM in EX.
    logic ex_multi_busy;
    always_comb begin
        ex_multi_busy = 1'b0;
        if (ex_valid && !ex_fault) begin
            case (ex_uop.fu)
                FU_MUL: begin
                    ex_multi_busy = !mul_done;
                end

                FU_CLMUL: begin
                    ex_multi_busy = !clmul_done;
                end

                FU_DIV: begin
                    ex_multi_busy = !div_done;
                end

                FU_FPU: begin
                    ex_multi_busy = !fpu_any_done;
                end

                FU_LSU: begin
                    if (!ex_lsu_fault) begin
                        if (ex_uop.amo_op != NAMO_NONE && ex_uop.amo_op != NAMO_LR) begin
                            ex_multi_busy = (amo_state != AMO_DONE);
                        end
                        else begin
                            ex_multi_busy = !dcache.req_ready;
                        end
                    end
                end

                default: begin
                    ex_multi_busy = 1'b0;
                end
            endcase
        end
    end

    assign stall_ex = stall_mem || ex_multi_busy;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ex_unit_started  <= 1'b0;
            amo_state        <= AMO_IDLE;
            amo_old_val      <= 32'd0;
            amo_new_val      <= 32'd0;
            amo_sc_succeeded <= 1'b0;
            amo_access_fault <= 1'b0;
            res_valid        <= 1'b0;
            res_addr         <= '0;
        end
        else begin
            // Snoop invalidation clears LR reservation if overlapping the snooped line.
            if (dcache.snooped && res_valid &&
                (dcache.snooped_addr[31:coherence_pkg::LINE_OFFSET_W] ==
                 res_addr[31:coherence_pkg::LINE_OFFSET_W])) begin
                res_valid <= 1'b0;
            end

            // LR.W sets reservation when its load completes cleanly in MEM.
            if (mem_valid && !mem_fault && (mem_uop.amo_op == NAMO_LR) &&
                mem_dcache_inflight && dcache.resp_valid) begin
                res_valid <= 1'b1;
                res_addr  <= mem_addr[31:RES_SHIFT];
            end

            if (pipe_flush_mem || !stall_ex) begin
                ex_unit_started <= 1'b0;
            end
            else if (ex_mul_req || ex_clmul_req || ex_div_req || ex_fpu_req) begin
                ex_unit_started <= 1'b1;
            end

            // Locked atomic FSM
            if (pipe_flush_mem) begin
                amo_state <= AMO_IDLE;
            end
            else begin
                case (amo_state)
                    AMO_IDLE: begin
                        if (ex_is_locked_atomic && !mem_valid) begin
                            // Wait for MEM to be empty before locking so no older load/store is active.
                            if (ex_uop.amo_op == NAMO_SC && !res_match) begin
                                // Fast fail without taking bus lock.
                                amo_sc_succeeded <= 1'b0;
                                amo_access_fault <= 1'b0;
                                res_valid        <= 1'b0;
                                amo_state        <= AMO_DONE;
                            end
                            else begin
                                amo_access_fault <= 1'b0;
                                amo_state        <= AMO_LOCK_WAIT;
                            end
                        end
                    end

                    AMO_LOCK_WAIT: begin
                        if (!dcache.lock_wait) begin
                            if (ex_uop.amo_op == NAMO_SC) begin
                                if (!res_match) begin
                                    amo_sc_succeeded <= 1'b0;
                                    res_valid        <= 1'b0;
                                    amo_state        <= AMO_DONE;
                                end
                                else if (dcache.req_ready) begin
                                    amo_sc_succeeded <= 1'b1;
                                    res_valid        <= 1'b0;
                                    amo_state        <= AMO_WRITE_WAIT;
                                end
                            end
                            else if (dcache.req_ready) begin
                                amo_state <= AMO_READ_WAIT;
                            end
                        end
                    end

                    AMO_READ_WAIT: begin
                        if (dcache.resp_valid) begin
                            amo_old_val <= dcache.resp_rdata[31:0];
                            amo_state   <= AMO_COMPUTE;
                        end
                        else if (dcache.resp_fault) begin
                            amo_access_fault <= 1'b1;
                            amo_state        <= AMO_DONE;
                        end
                    end

                    AMO_COMPUTE: begin
                        amo_new_val <= amo_write_val;
                        amo_state   <= AMO_WRITE_REQ;
                    end

                    AMO_WRITE_REQ: begin
                        if (dcache.req_ready) begin
                            amo_state <= AMO_WRITE_WAIT;
                        end
                    end

                    AMO_WRITE_WAIT: begin
                        if (dcache.resp_valid) begin
                            amo_state <= AMO_DONE;
                        end
                        else if (dcache.resp_fault) begin
                            amo_access_fault <= 1'b1;
                            amo_state        <= AMO_DONE;
                        end
                    end

                    AMO_DONE: begin
                        if (!stall_mem) begin
                            amo_state <= AMO_IDLE;
                        end
                    end

                    default: begin
                        amo_state <= AMO_IDLE;
                    end
                endcase
            end
        end
    end

    // CSR read/write computation in EX (pipeline is serialized before CSR reaches EX).
    assign csr_raddr = ex_uop.csr_addr;
    word_t ex_csr_operand;
    word_t ex_csr_wdata;
    logic  ex_csr_we;

    assign ex_csr_operand = ex_uop.csr_imm ? ex_uop.imm : fwd_rs1_int;
    always_comb begin
        ex_csr_we    = 1'b0;
        ex_csr_wdata = csr_rdata;
        if (ex_valid && !ex_fault && ex_uop.fu == FU_CSR) begin
            case (ex_uop.csr_op)
                NCSR_RW: begin
                    ex_csr_we    = 1'b1;
                    ex_csr_wdata = ex_csr_operand;
                end

                NCSR_RS: begin
                    ex_csr_we    = (ex_uop.rs1 != 5'd0);
                    ex_csr_wdata = csr_rdata | ex_csr_operand;
                end

                NCSR_RC: begin
                    ex_csr_we    = (ex_uop.rs1 != 5'd0);
                    ex_csr_wdata = csr_rdata & ~ex_csr_operand;
                end

                default: begin
                end
            endcase
        end
    end

    // EX -> MEM Pipeline Register
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mem_valid           <= 1'b0;
            mem_pc              <= 32'd0;
            mem_seq_pc          <= 32'd0;
            mem_pc_after        <= 32'd0;
            mem_raw_instr       <= 32'd0;
            mem_uop             <= '0;
            mem_fault           <= 1'b0;
            mem_fault_cause     <= 32'd0;
            mem_fault_mtval     <= 32'd0;
            mem_int_val         <= 32'd0;
            mem_fp_val          <= 64'd0;
            mem_fflags_we       <= 1'b0;
            mem_fflags          <= 5'd0;
            mem_addr            <= 32'd0;
            mem_dcache_inflight <= 1'b0;
            mem_csr_we          <= 1'b0;
            mem_csr_wdata       <= 32'd0;
            mem_is_sc_fail      <= 1'b0;
            mem_amo_wdata       <= 32'd0;
            mem_amo_did_rw      <= 1'b0;
            mem_br_mispredict   <= 1'b0;
            mem_br_target       <= 32'd0;
        end
        else if (pipe_flush_mem) begin
            mem_valid           <= 1'b0;
            mem_dcache_inflight <= 1'b0;
            mem_br_mispredict   <= 1'b0;
        end
        else if (!stall_mem) begin
            if (!ex_valid || ex_multi_busy) begin
                mem_valid           <= 1'b0;
                mem_dcache_inflight <= 1'b0;
                mem_br_mispredict   <= 1'b0;
            end
            else begin
                mem_valid           <= 1'b1;
                mem_br_mispredict   <= ex_br_mispredict;
                mem_br_target       <= ex_actual_target;
                mem_pc              <= ex_pc;
                mem_seq_pc          <= ex_seq_pc;
                mem_pc_after        <= (ex_uop.fu == FU_BRANCH) ? ex_actual_target : ex_seq_pc;
                mem_raw_instr       <= ex_raw_instr;
                mem_uop             <= ex_uop;
                mem_addr            <= ex_lsu_addr;
                mem_csr_we          <= ex_csr_we;
                mem_csr_wdata       <= ex_csr_wdata;
                mem_fflags_we       <= 1'b0;
                mem_fflags          <= 5'd0;
                mem_dcache_inflight <= 1'b0;
                mem_is_sc_fail      <= 1'b0;
                mem_amo_wdata       <= fwd_rs2_int;
                mem_amo_did_rw      <= 1'b0;

                if (ex_fault) begin
                    mem_fault       <= 1'b1;
                    mem_fault_cause <= ex_fault_cause;
                    mem_fault_mtval <= ex_fault_mtval;
                end
                else if (ex_lsu_fault) begin
                    mem_fault       <= 1'b1;
                    mem_fault_cause <= ex_lsu_fault_cause;
                    mem_fault_mtval <= ex_lsu_addr;
                end
                else if (ex_is_locked_atomic && amo_access_fault) begin
                    mem_fault       <= 1'b1;
                    mem_fault_cause <= STORE_ACCESS_FAULT;
                    mem_fault_mtval <= ex_lsu_addr;
                end
                else begin
                    mem_fault       <= 1'b0;
                    mem_fault_cause <= 32'd0;
                    mem_fault_mtval <= 32'd0;
                end

                // Select execution result
                case (ex_uop.fu)
                    FU_ALU: begin
                        mem_int_val <= alu_res;
                    end

                    FU_BRANCH: begin
                        mem_int_val <= ex_seq_pc;
                    end

                    FU_MUL: begin
                        mem_int_val <= mul_res;
                    end

                    FU_CLMUL: begin
                        mem_int_val <= clmul_res;
                    end

                    FU_DIV: begin
                        mem_int_val <= div_res;
                    end

                    FU_FPU: begin
                        mem_int_val   <= fpu_done_int;
                        mem_fp_val    <= fpu_done_fp;
                        mem_fflags_we <= 1'b1;
                        mem_fflags    <= fpu_done_ff;
                    end

                    FU_CSR: begin
                        mem_int_val <= csr_rdata;
                    end

                    FU_LSU: begin
                        if (!ex_lsu_fault) begin
                            if (ex_uop.amo_op == NAMO_SC) begin
                                mem_int_val    <= amo_sc_succeeded ? 32'd0 : 32'd1;
                                mem_is_sc_fail <= !amo_sc_succeeded;
                                mem_amo_wdata  <= fwd_rs2_int;
                                mem_amo_did_rw <= amo_sc_succeeded;
                            end
                            else if (ex_uop.amo_op != NAMO_NONE && ex_uop.amo_op != NAMO_LR) begin
                                mem_int_val    <= amo_old_val;
                                mem_amo_wdata  <= amo_new_val;
                                mem_amo_did_rw <= 1'b1;
                            end
                            else begin
                                mem_dcache_inflight <= 1'b1;
                                mem_amo_wdata       <= fwd_rs2_int;
                            end
                        end
                    end

                    default: begin
                    end
                endcase
            end
        end
    end

    // =========================================================================
    // MEM Stage: D-Cache M1 Response, Maintenance FSM, Traps & Interrupts
    // =========================================================================
    typedef enum logic [2:0] {
        SYS_IDLE,
        SYS_FENCE_SQ,
        SYS_FENCEI_CLEAN,
        SYS_FENCEI_INV,
        SYS_WFI_SLEEP,
        SYS_HALT_FLUSH
    } sys_state_t;

    sys_state_t sys_state;

    // Format load result from D-cache M1 response.
    logic [31:0] mem_load_int;
    logic [63:0] mem_load_fp;
    always_comb begin
        case (mem_uop.mem_size)
            MEM_BYTE: begin
                mem_load_int = mem_uop.mem_unsigned
                    ? {24'd0, dcache.resp_rdata[7:0]}
                    : {{24{dcache.resp_rdata[7]}}, dcache.resp_rdata[7:0]};
            end

            MEM_HALF: begin
                mem_load_int = mem_uop.mem_unsigned
                    ? {16'd0, dcache.resp_rdata[15:0]}
                    : {{16{dcache.resp_rdata[15]}}, dcache.resp_rdata[15:0]};
            end

            default: begin
                mem_load_int = dcache.resp_rdata[31:0];
            end
        endcase
        // FLW NaN-boxes into 64-bit FP register; FLD takes full 64 bits.
        mem_load_fp = mem_uop.fp_double ? dcache.resp_rdata : {32'hffff_ffff, dcache.resp_rdata[31:0]};
    end

    logic mem_dcache_wait;
    logic mem_dcache_fault;
    assign mem_dcache_wait  = mem_valid && mem_dcache_inflight && !(dcache.resp_valid || dcache.resp_fault);
    assign mem_dcache_fault = mem_valid && mem_dcache_inflight && dcache.resp_fault;

    logic mem_is_fence;
    logic mem_is_fence_i;
    logic mem_is_wfi;
    logic mem_is_mret;
    assign mem_is_fence   = mem_valid && !mem_fault && (mem_uop.fu == FU_SYSTEM) && (mem_uop.sys_op == NSYS_FENCE);
    assign mem_is_fence_i = mem_valid && !mem_fault && (mem_uop.fu == FU_SYSTEM) && (mem_uop.sys_op == NSYS_FENCE_I);
    assign mem_is_wfi     = mem_valid && !mem_fault && (mem_uop.fu == FU_SYSTEM) && (mem_uop.sys_op == NSYS_WFI);
    assign mem_is_mret    = mem_valid && !mem_fault && (mem_uop.fu == FU_SYSTEM) && (mem_uop.sys_op == NSYS_MRET);

    // Maintenance signals driven to caches.
    assign dcache.drain_sq   = (sys_state == SYS_FENCE_SQ);
    assign dcache.clean      = (sys_state == SYS_FENCEI_CLEAN);
    assign icache.invalidate = (sys_state == SYS_FENCEI_INV);
    assign dcache.halt       = (sys_state == SYS_HALT_FLUSH);
    assign wfi_sleeping      = (sys_state == SYS_WFI_SLEEP);
    assign sim_halted        = (sys_state == SYS_HALT_FLUSH);
    assign halted            = sim_halted;

    logic mem_maint_busy;
    assign mem_maint_busy = (mem_is_fence   && !(sys_state == SYS_FENCE_SQ && dcache.drain_sq_done)) ||
                            (mem_is_fence_i && !(sys_state == SYS_FENCEI_INV && icache.invalidate_done)) ||
                            (sys_state == SYS_WFI_SLEEP) || (sys_state == SYS_HALT_FLUSH);

    // Interrupt delivery: take an enabled interrupt on any valid non-faulting MEM instruction
    // (before it performs a D-cache access or once WB is clear) OR when waking from WFI!
    logic take_irq_in_mem;
    logic take_irq_on_wake;
    logic take_sync_trap;

    // Wait for WB to be clear before taking a trap so retirement order stays strictly monotonic!
    assign take_sync_trap   = mem_valid && (mem_fault || mem_dcache_fault) && !wb_valid;
    assign take_irq_in_mem  = csr_irq_global && mem_valid && !mem_fault && !mem_dcache_inflight &&
                              !wb_valid && (sys_state == SYS_IDLE);
    assign take_irq_on_wake = csr_irq_global && (sys_state == SYS_WFI_SLEEP) && !wb_valid;

    assign mem_trap_enter = take_sync_trap || take_irq_in_mem || take_irq_on_wake;

    word_t wfi_resume_pc;
    always_comb begin
        if (take_sync_trap) begin
            mem_trap_pc    = mem_pc;
            mem_trap_cause = mem_dcache_fault
                             ? (mem_uop.mem_store ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT)
                             : mem_fault_cause;
            mem_trap_val   = mem_dcache_fault ? mem_addr : mem_fault_mtval;
            mem_trap_instr = (mem_fault && mem_fault_cause == INSTRUCTION_ACCESS_FAULT) ? 32'd0 : mem_raw_instr;
        end
        else if (take_irq_on_wake) begin
            mem_trap_pc    = wfi_resume_pc;
            mem_trap_cause = csr_irq_cause;
            mem_trap_val   = 32'd0;
            mem_trap_instr = 32'd0;
        end
        else begin
            mem_trap_pc    = mem_pc;
            mem_trap_cause = csr_irq_cause;
            mem_trap_val   = 32'd0;
            mem_trap_instr = 32'd0;
        end
    end

    logic mem_br_flush;
    logic mem_fence_i_done;
    logic mem_mret_fire;
    logic wfi_wake_normal;
    assign mem_br_flush     = mem_valid && mem_br_mispredict && !mem_trap_enter;
    assign mem_fence_i_done = mem_is_fence_i && (sys_state == SYS_FENCEI_INV) && icache.invalidate_done;
    assign mem_mret_fire    = mem_is_mret && !take_irq_in_mem;
    assign wfi_wake_normal  = (sys_state == SYS_WFI_SLEEP) && csr_irq_any && !csr_irq_global;

    assign pipe_flush_mem  = mem_trap_enter || mem_br_flush || mem_fence_i_done || mem_mret_fire || wfi_wake_normal;
    assign mem_redirect_pc = mem_trap_enter   ? csr_mtvec     :
                             mem_br_flush     ? mem_br_target :
                             mem_mret_fire    ? csr_mepc      :
                             wfi_wake_normal  ? wfi_resume_pc : mem_seq_pc;

    assign frontend_hold = (sys_state != SYS_IDLE) || mem_is_fence_i || mem_is_wfi || mem_is_mret;
    assign stall_mem     = mem_dcache_wait || mem_maint_busy ||
                           (mem_valid && (mem_fault || mem_dcache_fault) && wb_valid);

    // Pure-FF forwarding outputs from MEM to EX.
    assign mem_fwd_int = mem_int_val;
    assign mem_fwd_fp  = mem_fp_val;

    // System / Maintenance FSM
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sys_state     <= SYS_IDLE;
            wfi_resume_pc <= 32'd0;
        end
        else begin
            case (sys_state)
                SYS_IDLE: begin
                    if (mem_is_fence && !take_irq_in_mem) begin
                        sys_state <= SYS_FENCE_SQ;
                    end
                    else if (mem_is_fence_i && !take_irq_in_mem) begin
                        sys_state <= SYS_FENCEI_CLEAN;
                    end
                    else if (mem_is_wfi && !take_irq_in_mem) begin
                        wfi_resume_pc <= mem_seq_pc;
                        sys_state     <= SYS_WFI_SLEEP;
                    end
                end

                SYS_FENCE_SQ: begin
                    if (dcache.drain_sq_done) begin
                        sys_state <= SYS_IDLE;
                    end
                end

                SYS_FENCEI_CLEAN: begin
                    if (dcache.clean_done) begin
                        sys_state <= SYS_FENCEI_INV;
                    end
                end

                SYS_FENCEI_INV: begin
                    if (icache.invalidate_done) begin
                        sys_state <= SYS_IDLE;
                    end
                end

                SYS_WFI_SLEEP: begin
                    if (wfi_sim_stop && !wb_valid) begin
                        sys_state <= SYS_HALT_FLUSH;
                    end
                    else if (take_irq_on_wake || wfi_wake_normal) begin
                        sys_state <= SYS_IDLE;
                    end
                end

                SYS_HALT_FLUSH: begin
                    // Terminal simulation halt state; stay here until reset.
                end

                default: begin
                    sys_state <= SYS_IDLE;
                end
            endcase
        end
    end

    // =========================================================================
    // MEM -> WB Pipeline Register & Register File Writeback + Retirement Report
    // =========================================================================
    logic mem_retire_ok;
    assign mem_retire_ok = mem_valid && !mem_fault && !mem_dcache_fault && !mem_dcache_wait &&
                           !mem_maint_busy && !take_irq_in_mem;

    // Memory retirement metadata formatting (matches Prism datapath_report_pkg.vh).
    logic [3:0] mem_rep_mask;
    logic [31:0] mem_rep_val_mask;
    always_comb begin
        case (mem_uop.mem_size)
            MEM_BYTE: begin
                mem_rep_mask = 4'b0001 << mem_addr[1:0];
            end

            MEM_HALF: begin
                mem_rep_mask = 4'b0011 << mem_addr[1:0];
            end

            default: begin
                mem_rep_mask = 4'b1111;
            end
        endcase
        for (int b = 0; b < 4; b++) begin
            mem_rep_val_mask[8*b +: 8] = {8{mem_rep_mask[b]}};
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            wb_valid        <= 1'b0;
            wb_rd_en        <= 1'b0;
            wb_rd_fp        <= 1'b0;
            wb_rd           <= 5'd0;
            wb_int_val      <= 32'd0;
            wb_fp_val       <= 64'd0;
            wb_fflags_we    <= 1'b0;
            wb_fflags       <= 5'd0;
            wb_fp_dirty     <= 1'b0;
            wb_csr_we       <= 1'b0;
            wb_csr_addr     <= 12'd0;
            wb_csr_wdata    <= 32'd0;
            wb_is_mret      <= 1'b0;
            wb_is_wfi       <= 1'b0;
            wb_terminal_wfi <= 1'b0;
            wb_seq_pc       <= 32'd0;
            wb_pc           <= 32'd0;
            wb_raw_instr    <= 32'd0;
            wb_pc_after     <= 32'd0;
            wb_mem_done     <= 1'b0;
            wb_mem_addr     <= 32'd0;
            wb_mem_rmask    <= 4'd0;
            wb_mem_wmask    <= 4'd0;
            wb_mem_rval     <= 32'd0;
            wb_mem_wval     <= 32'd0;
        end
        else begin
            wb_valid <= mem_retire_ok;
            if (mem_retire_ok) begin
                wb_rd_en        <= mem_uop.rd_en;
                wb_rd_fp        <= mem_uop.rd_fp;
                wb_rd           <= mem_uop.rd;
                wb_int_val      <= (mem_dcache_inflight && mem_uop.mem_load) ? mem_load_int : mem_int_val;
                wb_fp_val       <= (mem_dcache_inflight && mem_uop.mem_load) ? mem_load_fp  : mem_fp_val;
                wb_fflags_we    <= mem_fflags_we;
                wb_fflags       <= mem_fflags;
                wb_fp_dirty     <= mem_uop.rd_en && mem_uop.rd_fp;
                wb_csr_we       <= mem_csr_we;
                wb_csr_addr     <= mem_uop.csr_addr;
                wb_csr_wdata    <= mem_csr_wdata;
                wb_is_mret      <= mem_is_mret;
                wb_is_wfi       <= mem_is_wfi;
                wb_terminal_wfi <= mem_is_wfi && !(|csr_mie);
                wb_seq_pc       <= mem_seq_pc;
                wb_pc           <= mem_pc;
                wb_raw_instr    <= mem_raw_instr;
                wb_pc_after     <= mem_is_mret ? csr_mepc : mem_pc_after;
                wb_mem_done     <= (mem_uop.fu == FU_LSU);
                wb_mem_addr     <= mem_addr;
                if (mem_uop.fu == FU_LSU) begin
                    if (mem_is_sc_fail) begin
                        wb_mem_rmask <= 4'd0;
                        wb_mem_wmask <= 4'd0;
                        wb_mem_rval  <= 32'd0;
                        wb_mem_wval  <= 32'd0;
                    end
                    else if (mem_amo_did_rw) begin
                        wb_mem_rmask <= (mem_uop.amo_op == NAMO_SC) ? 4'd0 : 4'b1111;
                        wb_mem_wmask <= 4'b1111;
                        wb_mem_rval  <= (mem_uop.amo_op == NAMO_SC) ? 32'd0 : mem_int_val;
                        wb_mem_wval  <= mem_amo_wdata;
                    end
                    else begin
                        wb_mem_rmask <= mem_uop.mem_load  ? mem_rep_mask : 4'd0;
                        wb_mem_wmask <= mem_uop.mem_store ? mem_rep_mask : 4'd0;
                        wb_mem_rval  <= mem_uop.mem_load
                            ? ((dcache.resp_rdata[31:0] << (8 * mem_addr[1:0])) & mem_rep_val_mask)
                            : 32'd0;
                        wb_mem_wval  <= mem_uop.mem_store
                            ? ((mem_amo_wdata << (8 * mem_addr[1:0])) & mem_rep_val_mask)
                            : 32'd0;
                    end
                end
                else begin
                    wb_mem_rmask <= 4'd0;
                    wb_mem_wmask <= 4'd0;
                    wb_mem_rval  <= 32'd0;
                    wb_mem_wval  <= 32'd0;
                end
            end
        end
    end

    // Commit writes to Integer and FP Register Files in a pure synchronous block so Vivado infers LUTRAM.
    always_ff @(posedge clk) begin
        if (wb_valid && wb_rd_en) begin
            if (wb_rd_fp) begin
                fp_rf[wb_rd] <= wb_fp_val;
            end
            else if (wb_rd != 5'd0) begin
                int_rf[wb_rd] <= wb_int_val;
            end
        end
    end

    // Publish retirement record (datapath_report_pkg::retirement_t).
    always_ff @(posedge clk or negedge n_rst) begin
        retirement_t rec;
        if (!n_rst) begin
            retired        <= '0;
            retire_order   <= 64'd0;
            retire_stopped <= 1'b0;
        end
        else begin
            retired <= '0;
            if (wb_valid && !retire_stopped) begin
                logic term;
`ifndef SYNTHESIS
                term = finish_on_wfi && wb_terminal_wfi;
`else
                term = 1'b0;
`endif
                rec                  = '0;
                rec.valid            = 1'b1;
                rec.order            = retire_order;
                rec.pc               = wb_pc;
                rec.instruction      = wb_raw_instr;
                rec.pc_after         = wb_pc_after;
                rec.rd_write         = wb_rd_en && !wb_rd_fp && (wb_rd != 5'd0);
                rec.rd               = rec.rd_write ? wb_rd : 5'd0;
                rec.rd_value         = rec.rd_write ? wb_int_val : 32'd0;
                rec.memory_completed = wb_mem_done;
                rec.memory_address   = wb_mem_done ? wb_mem_addr : 32'd0;
                rec.read_mask        = wb_mem_rmask;
                rec.write_mask       = wb_mem_wmask;
                rec.read_value       = wb_mem_rval;
                rec.write_value      = wb_mem_wval;
                rec.halt             = term;
                retired              <= rec;
                retire_order         <= retire_order + 64'd1;
                retire_stopped       <= term;
            end
            else if (mem_trap_enter && !retire_stopped) begin
                rec             = '0;
                rec.valid       = 1'b1;
                rec.order       = retire_order;
                rec.pc          = mem_trap_pc;
                rec.instruction = mem_trap_instr;
                rec.pc_after    = csr_mtvec;
                rec.trap        = 1'b1;
                rec.cause       = mem_trap_cause;
                retired         <= rec;
                retire_order    <= retire_order + 64'd1;
            end
        end
    end
endmodule
`endif
