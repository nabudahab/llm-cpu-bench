`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "datapath_report_pkg.vh"
`include "vortex_pkg.vh"

// Vortex-S: high-Fmax 6-stage pipelined scalar RV32IMAFDC + Zicsr + Zifencei +
// Zba + Zbb + Zbc + Zbs + Zbkb + Zicond + Zfa + Zcb + Zihintpause core.
//
// Pipeline stages:
//   F0/F1 : 2-slot 128-bit prefetch buffer fed by vortex_icache + GShare/BTB/RAS BPU
//   ID    : C/Zcb + 32-bit decode, 2R1W Int RF + 3R1W FP RF, hazard detection
//   EX    : Forwarding, ALU/Bitmanip/Zicond, Branch, FPU Misc, CLMUL (1 cyc),
//           MUL (2 cyc pipelined), FPU Cvt (2 cyc pipelined), FMA32/FMA64/DIV/DivSqrt,
//           LSU address + alignment check, serialized CSR/SYS/Traps/Interrupts
//   MEM   : L1 D$ response (1-cycle hit + Store Buffer), CLMUL result capture
//   WB    : MUL/FPU_CVT result capture, Int/FP RF writeback, CSR fflags/FS/minstret,
//           in-order retirement_t publication
module vortex_s_core #(
    parameter logic [31:0] RESET_PC     = 32'h0000_0000,
    parameter logic [31:0] HART_ID      = 32'd0,
    parameter logic [25:0] EXTENSIONS   = 26'h000112d,
    parameter bit          EXTERNAL_FPU   = 1'b0,
    parameter bit          SIMPLE_BPU     = 1'b0,
    parameter bit          RADIX2_DIV     = 1'b0,
    parameter bit          FAST_STORE_ACK = 1'b0
) (
    input  logic        clk,
    input  logic        n_rst,

    // Interrupt inputs (synchronous to clk)
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,

    // L1 I-cache interface
    output logic        ic_req_valid,
    output logic [31:0] ic_req_pc,
    output logic        ic_stall,
    output logic        ic_flush,
    output logic        ic_inv_all,
    input  logic        ic_req_ready,
    input  logic        ic_resp_valid,
    input  logic [31:0] ic_resp_pc,
    input  logic [127:0] ic_resp_data,
    input  logic [3:0]  ic_resp_halfwords,
    input  logic        ic_resp_err,

    // L1 D-cache interface
    output logic                    dc_req_valid,
    output vortex_pkg::lsu_op_t     dc_req_op,
    output vortex_pkg::lsu_size_t   dc_req_size,
    output logic                    dc_req_unsigned,
    output vortex_pkg::amo_op_t     dc_req_amo_op,
    output logic [31:0]             dc_req_addr,
    output logic [63:0]             dc_req_wdata,
    output logic                    dc_fence,
    output logic                    dc_fence_clean,
    output logic                    dc_halt,
    output logic                    dc_lr_clear,
    input  logic                    dc_req_ready,
    input  logic                    dc_resp_valid,
    input  logic [63:0]             dc_resp_rdata,
    input  logic                    dc_resp_error,
    input  logic                    dc_fence_done,

    // Optional cluster-shared FPU offload channel (used when EXTERNAL_FPU == 1)
    output logic                    fpu_req_valid,
    output logic [2:0]              fpu_req_kind,
    output logic [4:0]              fpu_req_subop,
    output logic                    fpu_req_double,
    output logic [2:0]              fpu_req_rm,
    output logic [63:0]             fpu_req_fs1,
    output logic [63:0]             fpu_req_fs2,
    output logic [63:0]             fpu_req_fs3,
    output logic [31:0]             fpu_req_rs1,
    input  logic                    fpu_req_ready,
    input  logic                    fpu_resp_valid,
    input  logic [63:0]             fpu_resp_fp,
    input  logic [31:0]             fpu_resp_int,
    input  logic [4:0]              fpu_resp_fflags,

    // Terminal halt status and simulation retirement stream
    output logic                        halted,
    output datapath_report_pkg::retirement_t retired
);
    import memory_map_pkg::*;
    import soc_config_pkg::*;
    import riscv_pkg::*;

    localparam bit          RAM_POW2_ALIGNED = (RAM_BYTES > 0) &&
                                               ((RAM_BYTES & (RAM_BYTES - 1)) == 0) &&
                                               ((RAM_BASE  & (32'(RAM_BYTES) - 32'd1)) == 32'd0);
    localparam logic [31:0] RAM_ADDR_MASK    = ~(32'(RAM_BYTES) - 32'd1);
    import trap_causes_pkg::*;
    import datapath_report_pkg::*;
    import vortex_pkg::*;

    // ---- +FINISH_ON_WFI simulation opt-in (disabled in synthesis) ----
    logic finish_on_wfi;
`ifndef SYNTHESIS
    bit sim_finish_on_wfi;
    initial begin
        sim_finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    end
    assign finish_on_wfi = sim_finish_on_wfi;
`else
    assign finish_on_wfi = 1'b0;
`endif

    // ---- Architectural Register Files (dedicated synchronous block -> Vivado RAM32M LUTRAM!) ----
    (* ram_style = "distributed" *)
    logic [31:0] xreg [32];
    (* ram_style = "distributed" *)
    logic [63:0] freg [32];
`ifndef SYNTHESIS
    initial begin
        for (int i = 0; i < 32; i++) begin
            xreg[i] = 32'd0;
            freg[i] = 64'd0;
        end
    end
`endif

    always_ff @(posedge clk) begin
        if (wb_commit_normal && wb_r.rd_wr) begin
            if (wb_r.rd_fp) begin
                freg[wb_r.rd] <= wb_final_fp;
            end
            else if (wb_r.rd != 5'd0) begin
                xreg[wb_r.rd] <= wb_final_int;
            end
        end
    end

    // ---- Core halt / WFI sleep state ----
    logic        halted_r;
    logic        wfi_sleep_r;
    logic [31:0] wfi_resume_pc_r;

    assign halted  = halted_r;
    assign dc_halt = halted_r;

    // ---- CSR File ----
    logic [11:0] csr_addr;
    logic        csr_write_req;
    logic [31:0] csr_wdata;
    logic [31:0] csr_rdata;
    logic        csr_illegal;
    logic        csr_fp_dirty_set;
    logic        csr_fp_fflags_we;
    logic [4:0]  csr_fp_fflags_or;
    logic        csr_trap_enter;
    logic [31:0] csr_trap_pc;
    logic [31:0] csr_trap_cause;
    logic [31:0] csr_trap_val;
    logic        csr_mret_exec;
    logic [1:0]  csr_retire_count;

    logic [1:0]  mstatus_fs;
    logic [2:0]  frm_out;
    logic        mstatus_mie;
    logic [31:0] mie_out;
    logic [31:0] mip_out;
    logic [31:0] mtvec_out;
    logic [31:0] mepc_out;
    logic        irq_pending;
    logic        irq_pending_r;
    logic [31:0] irq_cause;
    logic        wfi_wakeup;

    vortex_csr #(
        .HART_ID    (HART_ID),
        .EXTENSIONS (EXTENSIONS)
    ) u_csr (
        .clk            (clk),
        .n_rst          (n_rst),
        .csr_addr       (csr_addr),
        .csr_write_req  (csr_write_req),
        .csr_wdata      (csr_wdata),
        .csr_rdata      (csr_rdata),
        .csr_illegal    (csr_illegal),
        .fp_dirty_set   (csr_fp_dirty_set),
        .fp_fflags_we   (csr_fp_fflags_we),
        .fp_fflags_or   (csr_fp_fflags_or),
        .trap_enter     (csr_trap_enter),
        .trap_pc        (csr_trap_pc),
        .trap_cause     (csr_trap_cause),
        .trap_val       (csr_trap_val),
        .mret_exec      (csr_mret_exec),
        .retire_count   (csr_retire_count),
        .soft_irq       (soft_irq),
        .timer_irq      (timer_irq),
        .external_irq   (external_irq),
        .wb_error_pulse (1'b0),
        .wb_error_line  (32'd0),
        .mstatus_fs     (mstatus_fs),
        .frm_out        (frm_out),
        .mstatus_mie    (mstatus_mie),
        .mie_out        (mie_out),
        .mip_out        (mip_out),
        .mtvec_out      (mtvec_out),
        .mepc_out       (mepc_out),
        .irq_pending    (irq_pending),
        .irq_cause      (irq_cause),
        .wfi_wakeup     (wfi_wakeup)
    );

    // =========================================================================
    // Pipeline Registers & Control Signals
    // =========================================================================
    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic [31:0] raw_inst;
        logic        is_comp;
        logic [2:0]  inst_len;
        logic        fetch_err;
        logic [31:0] fetch_err_addr;
        logic        pred_taken;
        logic [31:0] pred_target;
        logic [7:0]  bpu_ghr;
    } if_id_t;

    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic [31:0] raw_inst;
        logic [2:0]  inst_len;
        logic        fetch_err;
        logic [31:0] fetch_err_addr;
        logic        pred_taken;
        logic [31:0] pred_target;
        logic [7:0]  bpu_ghr;
        uop_t        uop;
    } dec_id_t;

    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic [31:0] raw_inst;
        logic [2:0]  inst_len;
        logic        fetch_err;
        logic [31:0] fetch_err_addr;
        logic        pred_taken;
        logic [31:0] pred_target;
        logic [7:0]  bpu_ghr;
        uop_t        uop;
        logic        fwd_mem_rs1;
        logic        fwd_mem_rs2;
        logic        fwd_wb_rs1;
        logic        fwd_wb_rs2;
        logic [31:0] rs1_i;
        logic [31:0] rs2_i;
        logic [63:0] fs1;
        logic [63:0] fs2;
        logic [63:0] fs3;
    } id_ex_t;

    typedef struct packed {
        logic        valid;
        logic [31:0] pc;
        logic        rd_wr;
        logic        rd_fp;
        logic [4:0]  rd;
        logic        modifies_fp;
        logic        is_lsu;
        logic        is_clmul;
        logic        is_mul;
        logic        is_local_cvt;
        logic        lsu_req_pend;
        logic        lsu_is_load_like;
        logic        lsu_is_size_w;
        logic        lsu_is_ram;
        logic        lsu_misaligned;
        lsu_op_t     lsu_op;
        lsu_size_t   lsu_size;
        logic        lsu_unsigned;
        amo_op_t     amo_op;
        logic [31:0] lsu_addr;
        logic [63:0] lsu_wdata;
        logic [31:0] int_res;
        logic [63:0] fp_res;
        logic [4:0]  fflags;
        logic        fp_fflags_we;
        logic        is_wb_only; // Result arrives from pipelined MUL/FPU_CVT in WB
`ifndef SYNTHESIS
        logic [31:0] raw_inst;
        logic [31:0] pc_after;
`endif
    } ex_mem_t;

    typedef struct packed {
        logic        valid;
        logic        is_trap;
        logic [31:0] trap_cause;
        logic [31:0] trap_val;
        logic [31:0] pc;
        logic        rd_wr;
        logic        rd_fp;
        logic [4:0]  rd;
        logic        modifies_fp;
        logic        is_mul;
        logic        is_local_cvt;
        logic [31:0] int_res;
        logic [63:0] fp_res;
        logic [4:0]  fflags;
        logic        fp_fflags_we;
`ifndef SYNTHESIS
        logic [31:0] raw_inst;
        logic [31:0] pc_after;
        logic        mem_completed;
        logic [31:0] mem_addr;
        logic [3:0]  mem_rmask;
        logic [3:0]  mem_wmask;
        logic [31:0] mem_rval;
        logic [31:0] mem_wval;
`endif
    } mem_wb_t;

    if_id_t  skid_r;
    if_id_t  dec_r;
    dec_id_t id_r;
    id_ex_t  ex_r;
    ex_mem_t mem_r;
    mem_wb_t wb_r;

    // Pipeline control signals
    logic        backend_redirect;
    logic [31:0] backend_redirect_pc;
    logic        flush_if_id;
    logic        flush_ex;
    logic        mem_stall;
    logic        mem_trap;
    logic        ex_stall;
    logic        id_stall;

    // =========================================================================
    // STAGE 1: IF — 2-Slot 128-bit Fetch Buffer + vortex_icache + vortex_bpu
    // =========================================================================
    logic        fb0_valid_r;
    logic [31:0] fb0_pc_r;
    logic [127:0] fb0_data_r;
    logic [3:0]  fb0_hw_r;
    logic        fb0_err_r;

    logic        fb1_valid_r;
    logic [31:0] fb1_pc_r;
    logic [127:0] fb1_data_r;
    logic [3:0]  fb1_hw_r;
    logic        fb1_err_r;

    logic [31:0] fetch_pc_r;
    logic        ic_inflight_r;
    logic        pred_redir_r;
    logic [31:0] pred_redir_pc_r;
    logic        dc_r_valid_r;
    logic [63:0] dc_r_data_r;
    logic        dc_r_err_r;
    logic        fetch_need_req;

    // Effective front instruction assembled from fb0 (+ fb1 if straddling 32-bit inst)
    logic        if_inst_valid;
    logic [31:0] if_inst_pc;
    logic [31:0] if_inst_raw;
    logic        if_inst_comp;
    logic [2:0]  if_inst_len;
    logic        if_inst_err;
    logic [31:0] if_inst_err_addr;
    logic        if_straddle_consume;

    always_comb begin
        logic [15:0] lo_hw;
        lo_hw               = 16'd0;
        if_inst_valid       = 1'b0;
        if_inst_pc          = fb0_pc_r;
        if_inst_raw         = 32'd0;
        if_inst_comp        = 1'b0;
        if_inst_len         = 3'd4;
        if_inst_err         = 1'b0;
        if_inst_err_addr    = fb0_pc_r;
        if_straddle_consume = 1'b0;

        if (fb0_valid_r && (fb0_hw_r != 4'd0) && !wfi_sleep_r && !halted_r) begin
            if (fb0_err_r) begin
                if_inst_valid    = 1'b1;
                if_inst_err      = 1'b1;
                if_inst_err_addr = fb0_pc_r;
            end
            else begin
                lo_hw = fb0_data_r[15:0];
                if (lo_hw[1:0] != 2'b11) begin
                    if_inst_valid = 1'b1;
                    if_inst_comp  = 1'b1;
                    if_inst_len   = 3'd2;
                    if_inst_raw   = {16'd0, lo_hw};
                end
                else if (fb0_hw_r >= 4'd2) begin
                    if_inst_valid = 1'b1;
                    if_inst_comp  = 1'b0;
                    if_inst_len   = 3'd4;
                    if_inst_raw   = fb0_data_r[31:0];
                end
                else if (fb1_valid_r && (fb1_hw_r != 4'd0)) begin
                    // 32-bit instruction straddles fb0 (last halfword) and fb1 (first halfword)
                    if_inst_valid       = 1'b1;
                    if_inst_comp        = 1'b0;
                    if_inst_len         = 3'd4;
                    if_straddle_consume = 1'b1;
                    if (fb1_err_r) begin
                        if_inst_err      = 1'b1;
                        if_inst_err_addr = fb1_pc_r;
                    end
                    else begin
                        if_inst_raw = {fb1_data_r[15:0], lo_hw};
                    end
                end
            end
        end
    end

    // Branch Predictor lookup in IF
    logic        bpu_pred_taken;
    logic [31:0] bpu_pred_target;
    logic [7:0]  bpu_pred_ghr;
    logic        if_advance;

    logic        bpu_upd_valid;
    logic        bpu_upd_is_cond;
    logic        bpu_upd_is_jalr;
    logic [31:0] bpu_upd_pc;
    logic        bpu_upd_taken;
    logic [31:0] bpu_upd_target;
    logic [7:0]  bpu_upd_ghr;
    logic        bpu_upd_mispredict;

    assign if_advance = if_inst_valid && !skid_r.valid && !flush_if_id && !pred_redir_r;

    vortex_bpu #(
        .SIMPLE_BPU (SIMPLE_BPU)
    ) u_bpu (
        .clk            (clk),
        .n_rst          (n_rst),
        .if_valid       (if_inst_valid && !if_inst_err),
        .if_pc          (if_inst_pc),
        .if_inst_raw    (if_inst_raw),
        .if_is_comp     (if_inst_comp),
        .if_advance     (if_advance),
        .pred_taken     (bpu_pred_taken),
        .pred_target    (bpu_pred_target),
        .pred_ghr       (bpu_pred_ghr),
        .upd_valid      (bpu_upd_valid),
        .upd_is_cond    (bpu_upd_is_cond),
        .upd_is_jalr    (bpu_upd_is_jalr),
        .upd_pc         (bpu_upd_pc),
        .upd_taken      (bpu_upd_taken),
        .upd_target     (bpu_upd_target),
        .upd_ghr        (bpu_upd_ghr),
        .upd_mispredict (bpu_upd_mispredict)
    );

    logic if_pred_redirect;
    assign if_pred_redirect = if_advance && !if_inst_err && bpu_pred_taken;

    // Drive I-cache requests from registered pred_redir_r (isolates BPU from I$/PLRU!)
    logic fb_has_room;
    assign fb_has_room  = !fb0_valid_r || !fb1_valid_r;
    assign ic_flush     = backend_redirect || pred_redir_r;
    assign ic_stall     = 1'b0;
    assign ic_req_valid = !halted_r && !wfi_sleep_r && !ic_inv_all &&
                          (ic_flush ? 1'b1 : (fb_has_room && !ic_inflight_r));
    assign ic_req_pc    = backend_redirect ? backend_redirect_pc :
                          (pred_redir_r ? pred_redir_pc_r : fetch_pc_r);

    // Fetch Buffer sequential management
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fb0_valid_r     <= 1'b0;
            fb0_pc_r        <= RESET_PC;
            fb0_data_r      <= '0;
            fb0_hw_r        <= 4'd0;
            fb0_err_r       <= 1'b0;
            fb1_valid_r     <= 1'b0;
            fb1_pc_r        <= RESET_PC;
            fb1_data_r      <= '0;
            fb1_hw_r        <= 4'd0;
            fb1_err_r       <= 1'b0;
            fetch_pc_r      <= RESET_PC;
            ic_inflight_r   <= 1'b0;
            pred_redir_r    <= 1'b0;
            pred_redir_pc_r <= RESET_PC;
        end
        else if (backend_redirect) begin
            fb0_valid_r   <= 1'b0;
            fb1_valid_r   <= 1'b0;
            fetch_pc_r    <= backend_redirect_pc;
            ic_inflight_r <= ic_req_valid && ic_req_ready;
            pred_redir_r  <= 1'b0;
        end
        else if (pred_redir_r) begin
            fb0_valid_r   <= 1'b0;
            fb1_valid_r   <= 1'b0;
            fetch_pc_r    <= pred_redir_pc_r;
            ic_inflight_r <= ic_req_valid && ic_req_ready;
            pred_redir_r  <= 1'b0;
        end
        else begin
            // Compute post-consumption state of fb0 and fb1
            logic        n_fb0_v;
            logic [31:0] n_fb0_pc;
            logic [127:0] n_fb0_d;
            logic [3:0]  n_fb0_hw;
            logic        n_fb0_err;

            logic        n_fb1_v;
            logic [31:0] n_fb1_pc;
            logic [127:0] n_fb1_d;
            logic [3:0]  n_fb1_hw;
            logic        n_fb1_err;

            pred_redir_r    <= if_pred_redirect;
            pred_redir_pc_r <= bpu_pred_target;

            n_fb0_v   = fb0_valid_r;
            n_fb0_pc  = fb0_pc_r;
            n_fb0_d   = fb0_data_r;
            n_fb0_hw  = fb0_hw_r;
            n_fb0_err = fb0_err_r;

            n_fb1_v   = fb1_valid_r;
            n_fb1_pc  = fb1_pc_r;
            n_fb1_d   = fb1_data_r;
            n_fb1_hw  = fb1_hw_r;
            n_fb1_err = fb1_err_r;

            // Step A: Consume instruction leaving IF -> ID
            if (if_advance) begin
                if (if_inst_err) begin
                    n_fb0_v = 1'b0;
                    n_fb1_v = 1'b0;
                end
                else if (if_straddle_consume) begin
                    // Consumed last halfword of fb0 and first halfword of fb1 -> promote remaining fb1 to fb0
                    if (n_fb1_hw > 4'd1) begin
                        n_fb0_v   = 1'b1;
                        n_fb0_pc  = n_fb1_pc + 32'd2;
                        n_fb0_d   = {16'd0, n_fb1_d[127:16]};
                        n_fb0_hw  = n_fb1_hw - 4'd1;
                        n_fb0_err = n_fb1_err;
                    end
                    else begin
                        n_fb0_v = 1'b0;
                    end
                    n_fb1_v = 1'b0;
                end
                else begin
                    logic [3:0] used_hw;
                    used_hw = if_inst_comp ? 4'd1 : 4'd2;
                    if (n_fb0_hw > used_hw) begin
                        n_fb0_pc = n_fb0_pc + (if_inst_comp ? 32'd2 : 32'd4);
                        n_fb0_d  = if_inst_comp ? {16'd0, n_fb0_d[127:16]} : {32'd0, n_fb0_d[127:32]};
                        n_fb0_hw = n_fb0_hw - used_hw;
                    end
                    else if (n_fb1_v) begin
                        // fb0 emptied: promote fb1 -> fb0 with 0 bubbles!
                        n_fb0_v   = 1'b1;
                        n_fb0_pc  = n_fb1_pc;
                        n_fb0_d   = n_fb1_d;
                        n_fb0_hw  = n_fb1_hw;
                        n_fb0_err = n_fb1_err;
                        n_fb1_v   = 1'b0;
                    end
                    else begin
                        n_fb0_v = 1'b0;
                    end
                end
            end

            // Step B: Accept returning I$ response into earliest empty slot
            if (ic_resp_valid) begin
                ic_inflight_r <= 1'b0;
                if (!n_fb0_v) begin
                    n_fb0_v   = 1'b1;
                    n_fb0_pc  = ic_resp_pc;
                    n_fb0_d   = ic_resp_data;
                    n_fb0_hw  = ic_resp_halfwords;
                    n_fb0_err = ic_resp_err;
                end
                else if (!n_fb1_v) begin
                    n_fb1_v   = 1'b1;
                    n_fb1_pc  = ic_resp_pc;
                    n_fb1_d   = ic_resp_data;
                    n_fb1_hw  = ic_resp_halfwords;
                    n_fb1_err = ic_resp_err;
                end
                // Advance fetch_pc_r by the exact number of bytes returned
                fetch_pc_r <= ic_resp_pc + {27'd0, ic_resp_halfwords, 1'b0};
            end
            else if (ic_req_valid && ic_req_ready) begin
                ic_inflight_r <= 1'b1;
            end

            fb0_valid_r <= n_fb0_v;
            fb0_pc_r    <= n_fb0_pc;
            fb0_data_r  <= n_fb0_d;
            fb0_hw_r    <= n_fb0_hw;
            fb0_err_r   <= n_fb0_err;
            fb1_valid_r <= n_fb1_v;
            fb1_pc_r    <= n_fb1_pc;
            fb1_data_r  <= n_fb1_d;
            fb1_hw_r    <= n_fb1_hw;
            fb1_err_r   <= n_fb1_err;
        end
    end

    // =========================================================================
    // STAGE 2A: DEC — Compressed Expansion + Decode (dec_r -> id_r.uop FFs!)
    // STAGE 2B: ID  — Pure-FF Hazard Control + Register File Read (0 decode in id_stall!)
    // =========================================================================
    logic [31:0] c_exp_inst;
    logic        c_illegal;
    logic [31:0] dec_final_inst;
    uop_t        dec_uop;
    uop_t        id_uop;

    vortex_c_decode u_cdec (
        .inst16  (dec_r.raw_inst[15:0]),
        .inst32  (c_exp_inst),
        .illegal (c_illegal)
    );

    assign dec_final_inst = dec_r.is_comp ? c_exp_inst : dec_r.raw_inst;

    vortex_decode u_dec (
        .inst          (dec_final_inst),
        .is_compressed (dec_r.is_comp),
        .c_illegal     (dec_r.is_comp && c_illegal),
        .mstatus_fs    (mstatus_fs),
        .frm           (frm_out),
        .uop           (dec_uop)
    );

    assign id_uop = id_r.uop;

    // WB-stage final writeback values (for RF write & WB->ID bypass)
    logic        wb_commit_normal;
    logic [31:0] wb_final_int;
    logic [63:0] wb_final_fp;
    logic [4:0]  wb_final_fflags;
    logic        wb_final_fflags_we;

    // Register reads with pure-FF WB -> ID bypass (wb_r.is_mul stalls via id_haz_wb_mul!)
    logic [31:0] id_rs1_i;
    logic [31:0] id_rs2_i;
    logic [63:0] id_fs1;
    logic [63:0] id_fs2;
    logic [63:0] id_fs3;

    always_comb begin
        id_rs1_i = (id_uop.rs1 == 5'd0) ? 32'd0 : xreg[id_uop.rs1];
        id_rs2_i = (id_uop.rs2 == 5'd0) ? 32'd0 : xreg[id_uop.rs2];
        id_fs1   = freg[id_uop.rs1];
        id_fs2   = freg[id_uop.rs2];
        id_fs3   = freg[id_uop.rs3];

        if (wb_commit_normal && wb_r.rd_wr && !wb_r.rd_fp && (wb_r.rd != 5'd0)) begin
            if (wb_r.rd == id_uop.rs1) begin id_rs1_i = wb_r.int_res; end
            if (wb_r.rd == id_uop.rs2) begin id_rs2_i = wb_r.int_res; end
        end
        if (!EXTERNAL_FPU && wb_commit_normal && wb_r.rd_wr && wb_r.rd_fp) begin
            if (wb_r.rd == id_uop.rs1) begin id_fs1 = wb_final_fp; end
            if (wb_r.rd == id_uop.rs2) begin id_fs2 = wb_final_fp; end
            if (wb_r.rd == id_uop.rs3) begin id_fs3 = wb_final_fp; end
        end
    end

    // Hazard detection in ID (operates purely on FFs id_r.uop, ex_r, mem_r, wb_r!)
    logic ex_produces_delayed;
    logic id_haz_ex_int;
    logic id_haz_ex_fp;
    logic id_haz_ext_fp_raw;
    logic id_haz_mem_wb_only;
    logic id_haz_wb_mul;
    logic id_haz_csr_sys;

    assign ex_produces_delayed = ex_r.valid && ex_r.uop.rd_wr &&
                                 (EXTERNAL_FPU ? (ex_r.uop.unit inside {EU_LSU, EU_CLMUL, EU_MUL})
                                               : (ex_r.uop.unit inside {EU_LSU, EU_CLMUL, EU_MUL, EU_FPU_CVT}));

    assign id_haz_ex_int = ex_produces_delayed && !ex_r.uop.rd_fp && (ex_r.uop.rd != 5'd0) &&
                           ((id_uop.use_rs1 && !id_uop.rs1_fp && (id_uop.rs1 == ex_r.uop.rd)) ||
                            (id_uop.use_rs2 && !id_uop.rs2_fp && (id_uop.rs2 == ex_r.uop.rd)));

    assign id_haz_ex_fp  = ex_produces_delayed && ex_r.uop.rd_fp &&
                           ((id_uop.use_rs1 && id_uop.rs1_fp && (id_uop.rs1 == ex_r.uop.rd)) ||
                            (id_uop.use_rs2 && id_uop.rs2_fp && (id_uop.rs2 == ex_r.uop.rd)) ||
                            (id_uop.use_rs3 && id_uop.rs3_fp && (id_uop.rs3 == ex_r.uop.rd)));

    assign id_haz_ext_fp_raw = EXTERNAL_FPU && (
        (ex_r.valid && ex_r.uop.rd_wr && ex_r.uop.rd_fp &&
            ((id_uop.use_rs1 && id_uop.rs1_fp && (id_uop.rs1 == ex_r.uop.rd)) ||
             (id_uop.use_rs2 && id_uop.rs2_fp && (id_uop.rs2 == ex_r.uop.rd)) ||
             (id_uop.use_rs3 && id_uop.rs3_fp && (id_uop.rs3 == ex_r.uop.rd)))) ||
        (mem_r.valid && mem_r.rd_wr && mem_r.rd_fp &&
            ((id_uop.use_rs1 && id_uop.rs1_fp && (id_uop.rs1 == mem_r.rd)) ||
             (id_uop.use_rs2 && id_uop.rs2_fp && (id_uop.rs2 == mem_r.rd)) ||
             (id_uop.use_rs3 && id_uop.rs3_fp && (id_uop.rs3 == mem_r.rd)))) ||
        (wb_r.valid && wb_r.rd_wr && wb_r.rd_fp &&
            ((id_uop.use_rs1 && id_uop.rs1_fp && (id_uop.rs1 == wb_r.rd)) ||
             (id_uop.use_rs2 && id_uop.rs2_fp && (id_uop.rs2 == wb_r.rd)) ||
             (id_uop.use_rs3 && id_uop.rs3_fp && (id_uop.rs3 == wb_r.rd))))
    );

    assign id_haz_mem_wb_only = mem_r.valid && mem_r.is_wb_only && mem_r.rd_wr && (
        (!mem_r.rd_fp && (mem_r.rd != 5'd0) &&
            ((id_uop.use_rs1 && !id_uop.rs1_fp && (id_uop.rs1 == mem_r.rd)) ||
             (id_uop.use_rs2 && !id_uop.rs2_fp && (id_uop.rs2 == mem_r.rd)))) ||
        (!EXTERNAL_FPU && mem_r.rd_fp &&
            ((id_uop.use_rs1 && id_uop.rs1_fp && (id_uop.rs1 == mem_r.rd)) ||
             (id_uop.use_rs2 && id_uop.rs2_fp && (id_uop.rs2 == mem_r.rd)) ||
             (id_uop.use_rs3 && id_uop.rs3_fp && (id_uop.rs3 == mem_r.rd))))
    );

    assign id_haz_wb_mul = wb_r.valid && !wb_r.is_trap && wb_r.is_mul && wb_r.rd_wr && !wb_r.rd_fp && (wb_r.rd != 5'd0) &&
                           ((id_uop.use_rs1 && !id_uop.rs1_fp && (id_uop.rs1 == wb_r.rd)) ||
                            (id_uop.use_rs2 && !id_uop.rs2_fp && (id_uop.rs2 == wb_r.rd)));

    assign id_haz_csr_sys = (ex_r.valid && ((ex_r.uop.unit inside {EU_CSR, EU_SYS}) || ex_r.uop.illegal || ex_r.fetch_err));

    assign id_stall = ex_stall || mem_stall ||
                      (id_r.valid && !id_r.fetch_err && (id_haz_ex_int || id_haz_ex_fp || id_haz_ext_fp_raw || id_haz_mem_wb_only || id_haz_wb_mul || id_haz_csr_sys));

    // =========================================================================
    // STAGE 3: EX — Pre-Decoded 1-LUT4 Forwarding + Execution Units + Branch + AGU
    // =========================================================================
    logic [31:0] mem_fwd_int;
    logic [63:0] mem_fwd_fp;
    logic        mem_can_fwd;

    assign mem_can_fwd = mem_r.valid && mem_r.rd_wr && !mem_r.is_wb_only &&
                         !mem_r.is_lsu && !mem_r.is_clmul;

    // Integer EX forwarding uses pre-decoded 1-bit FFs (0 register compares in EX!)
    logic [31:0] ex_rs1_fwd;
    logic [31:0] ex_rs2_fwd;
    logic [63:0] ex_fs1_fwd;
    logic [63:0] ex_fs2_fwd;
    logic [63:0] ex_fs3_fwd;

    always_comb begin
        ex_rs1_fwd = ex_r.fwd_mem_rs1 ? mem_fwd_int : (ex_r.fwd_wb_rs1 ? wb_r.int_res : ex_r.rs1_i);
        ex_rs2_fwd = ex_r.fwd_mem_rs2 ? mem_fwd_int : (ex_r.fwd_wb_rs2 ? wb_r.int_res : ex_r.rs2_i);
        ex_fs1_fwd = ex_r.fs1;
        ex_fs2_fwd = ex_r.fs2;
        ex_fs3_fwd = ex_r.fs3;

        if (!EXTERNAL_FPU && wb_commit_normal && wb_r.rd_wr && wb_r.rd_fp) begin
            if (wb_r.rd == ex_r.uop.rs1) begin ex_fs1_fwd = wb_final_fp; end
            if (wb_r.rd == ex_r.uop.rs2) begin ex_fs2_fwd = wb_final_fp; end
            if (wb_r.rd == ex_r.uop.rs3) begin ex_fs3_fwd = wb_final_fp; end
        end
        if (!EXTERNAL_FPU && mem_can_fwd && mem_r.rd_fp) begin
            if (mem_r.rd == ex_r.uop.rs1) begin ex_fs1_fwd = mem_fwd_fp; end
            if (mem_r.rd == ex_r.uop.rs2) begin ex_fs2_fwd = mem_fwd_fp; end
            if (mem_r.rd == ex_r.uop.rs3) begin ex_fs3_fwd = mem_fwd_fp; end
        end
    end

    // ---- Single-Cycle Units (ALU, Branch, FPU Misc) ----
    logic [31:0] alu_a;
    logic [31:0] alu_b;
    logic [31:0] alu_res;
    logic        br_taken;
    logic [31:0] br_target;
    logic [63:0] fmisc_fp;
    logic [31:0] fmisc_int;
    logic [4:0]  fmisc_fflags;

    assign alu_a = ex_r.uop.op_a_pc ? ex_r.pc : ex_rs1_fwd;
    assign alu_b = ex_r.uop.use_imm ? ex_r.uop.imm : ex_rs2_fwd;

    vortex_alu u_alu (
        .op     (ex_r.uop.alu_op),
        .a      (alu_a),
        .b      (alu_b),
        .result (alu_res)
    );

    vortex_branch u_br (
        .op      (ex_r.uop.br_op),
        .pc      (ex_r.pc),
        .rs1_val (ex_rs1_fwd),
        .rs2_val (ex_rs2_fwd),
        .imm     (ex_r.uop.imm),
        .taken   (br_taken),
        .target  (br_target)
    );

    // ---- Pipelined Units (CLMUL 1 cyc -> MEM; MUL 2 cyc -> WB; local FPU_CVT 2 cyc -> WB) ----
    logic        ex_advance_normal;
    logic        clmul_valid;
    logic [31:0] clmul_res;
    logic        mul_valid;
    logic [31:0] mul_res;
    logic        cvt_valid;
    logic [63:0] cvt_fp;
    logic [31:0] cvt_int;
    logic [4:0]  cvt_fflags;

    vortex_clmul u_clmul (
        .clk       (clk),
        .n_rst     (n_rst),
        .in_valid  (ex_advance_normal && (ex_r.uop.unit == EU_CLMUL)),
        .op        (ex_r.uop.clmul_op),
        .a         (ex_rs1_fwd),
        .b         (ex_rs2_fwd),
        .out_valid (clmul_valid),
        .result    (clmul_res)
    );

    vortex_mul u_mul (
        .clk       (clk),
        .n_rst     (n_rst),
        .in_valid  (ex_advance_normal && (ex_r.uop.unit == EU_MUL)),
        .op        (ex_r.uop.mul_op),
        .a         (ex_rs1_fwd),
        .b         (ex_rs2_fwd),
        .out_valid (mul_valid),
        .result    (mul_res)
    );

    // ---- Multi-Cycle Units Held in EX (DIV + local or shared FPU) ----
    logic        ex_is_mc;
    logic        ex_is_ext_fpu;
    logic        ex_mc_started_r;
    logic        ex_mc_done_r;
    logic [31:0] ex_mc_int_r;
    logic [63:0] ex_mc_fp_r;
    logic [4:0]  ex_mc_fflags_r;

    logic        div_busy, div_done;
    logic [31:0] div_res;
    logic        fma32_valid;
    logic [63:0] fma32_fp;
    logic [4:0]  fma32_fflags;
    logic        fma64_valid;
    logic [63:0] fma64_fp;
    logic [4:0]  fma64_fflags;
    logic        fdiv_busy, fdiv_done;
    logic [63:0] fdiv_fp;
    logic [4:0]  fdiv_fflags;

    logic        ex_needs_drain;
    logic        ex_irq_take;
    logic        ex_sync_trap;
    logic        ex_live_v;

    // Registered 1-cycle branch & control redirect (isolates EX/WB/D$ from I$/FB/BPU!)
    logic        br_misp_r;
    logic [31:0] br_misp_pc_r;
    logic        ctrl_redir_r;
    logic [31:0] ctrl_redir_pc_r;
    logic        ctrl_inv_ic_r;
    logic        br_upd_valid_r;
    logic        br_upd_is_cond_r;
    logic        br_upd_is_jalr_r;
    logic [31:0] br_upd_pc_r;
    logic        br_upd_taken_r;
    logic [31:0] br_upd_target_r;
    logic [7:0]  br_upd_ghr_r;

    assign ex_live_v     = ex_r.valid && !br_misp_r && !ctrl_redir_r && !halted_r;
    assign ex_is_ext_fpu = EXTERNAL_FPU && ex_live_v && !ex_r.fetch_err && !ex_r.uop.illegal &&
                           (ex_r.uop.unit inside {EU_FPU_MISC, EU_FPU_CVT, EU_FPU_FMA32, EU_FPU_FMA64, EU_FPU_DIVSQRT});

    assign ex_is_mc = ex_live_v && !ex_r.fetch_err && !ex_r.uop.illegal && (
        EXTERNAL_FPU
            ? (ex_r.uop.unit inside {EU_DIV, EU_FPU_MISC, EU_FPU_CVT, EU_FPU_FMA32, EU_FPU_FMA64, EU_FPU_DIVSQRT})
            : (ex_r.uop.unit inside {EU_DIV, EU_FPU_FMA32, EU_FPU_FMA64, EU_FPU_DIVSQRT})
    );

    logic ex_mc_start;
    assign ex_mc_start = ex_is_mc && !ex_mc_started_r && !ex_mc_done_r &&
                         !mem_trap && !wb_r.is_trap && !irq_pending_r;

    vortex_div #(
        .RADIX2 (RADIX2_DIV)
    ) u_div (
        .clk    (clk),
        .n_rst  (n_rst),
        .flush  (mem_trap),
        .start  (ex_mc_start && (ex_r.uop.unit == EU_DIV)),
        .op     (ex_r.uop.div_op),
        .a      (ex_rs1_fwd),
        .b      (ex_rs2_fwd),
        .busy   (div_busy),
        .done   (div_done),
        .result (div_res)
    );

    generate
        if (!EXTERNAL_FPU) begin : g_local_fpu
            vortex_fpu_misc u_fmisc (
                .op         (ex_r.uop.fpu_op),
                .fp_double  (ex_r.uop.fp_double),
                .fs1        (ex_fs1_fwd),
                .fs2        (ex_fs2_fwd),
                .rs1_int    (ex_rs1_fwd),
                .rs2_int    (ex_rs2_fwd),
                .fli_idx    (ex_r.uop.rs1),
                .fp_result  (fmisc_fp),
                .int_result (fmisc_int),
                .fflags     (fmisc_fflags)
            );

            vortex_fpu_cvt u_fcvt (
                .clk        (clk),
                .n_rst      (n_rst),
                .in_valid   (ex_advance_normal && (ex_r.uop.unit == EU_FPU_CVT)),
                .op         (ex_r.uop.fpu_op),
                .fp_double  (ex_r.uop.fp_double),
                .rm         (ex_r.uop.fp_rm),
                .fs1        (ex_fs1_fwd),
                .rs1_int    (ex_rs1_fwd),
                .out_valid  (cvt_valid),
                .fp_result  (cvt_fp),
                .int_result (cvt_int),
                .fflags     (cvt_fflags)
            );

            vortex_fma32 u_fma32 (
                .clk       (clk),
                .n_rst     (n_rst),
                .in_valid  (ex_mc_start && (ex_r.uop.unit == EU_FPU_FMA32)),
                .op        (ex_r.uop.fma_op),
                .rm        (ex_r.uop.fp_rm),
                .fs1       (ex_fs1_fwd),
                .fs2       (ex_fs2_fwd),
                .fs3       (ex_fs3_fwd),
                .out_valid (fma32_valid),
                .fp_result (fma32_fp),
                .fflags    (fma32_fflags)
            );

            vortex_fma64 u_fma64 (
                .clk       (clk),
                .n_rst     (n_rst),
                .in_valid  (ex_mc_start && (ex_r.uop.unit == EU_FPU_FMA64)),
                .op        (ex_r.uop.fma_op),
                .rm        (ex_r.uop.fp_rm),
                .fs1       (ex_fs1_fwd),
                .fs2       (ex_fs2_fwd),
                .fs3       (ex_fs3_fwd),
                .out_valid (fma64_valid),
                .fp_result (fma64_fp),
                .fflags    (fma64_fflags)
            );

            vortex_fpu_divsqrt u_fdivsqrt (
                .clk       (clk),
                .n_rst     (n_rst),
                .flush     (mem_trap),
                .start     (ex_mc_start && (ex_r.uop.unit == EU_FPU_DIVSQRT)),
                .is_sqrt   (ex_r.uop.fma_op == FMA_SQRT),
                .fp_double (ex_r.uop.fp_double),
                .rm        (ex_r.uop.fp_rm),
                .fs1       (ex_fs1_fwd),
                .fs2       (ex_fs2_fwd),
                .busy      (fdiv_busy),
                .done      (fdiv_done),
                .fp_result (fdiv_fp),
                .fflags    (fdiv_fflags)
            );

            assign fpu_req_valid  = 1'b0;
            assign fpu_req_kind   = 3'd0;
            assign fpu_req_subop  = 5'd0;
            assign fpu_req_double = 1'b0;
            assign fpu_req_rm     = 3'd0;
            assign fpu_req_fs1    = 64'd0;
            assign fpu_req_fs2    = 64'd0;
            assign fpu_req_fs3    = 64'd0;
            assign fpu_req_rs1    = 32'd0;
        end
        else begin : g_ext_fpu
            assign fmisc_fp     = 64'd0;
            assign fmisc_int    = 32'd0;
            assign fmisc_fflags = 5'd0;
            assign cvt_valid    = 1'b0;
            assign cvt_fp       = 64'd0;
            assign cvt_int      = 32'd0;
            assign cvt_fflags   = 5'd0;
            assign fma32_valid  = 1'b0;
            assign fma32_fp     = 64'd0;
            assign fma32_fflags = 5'd0;
            assign fma64_valid  = 1'b0;
            assign fma64_fp     = 64'd0;
            assign fma64_fflags = 5'd0;
            assign fdiv_busy    = 1'b0;
            assign fdiv_done    = 1'b0;
            assign fdiv_fp      = 64'd0;
            assign fdiv_fflags  = 5'd0;

            // Wait until no older LSU op in MEM can raise mem_trap before launching
            // to the shared cluster FPU, guaranteeing zero orphaned requests.
            assign fpu_req_valid  = ex_is_ext_fpu && !ex_mc_started_r && !ex_mc_done_r &&
                                    !(mem_r.valid && mem_r.is_lsu) && !wb_r.is_trap && !irq_pending_r;
            assign fpu_req_double = ex_r.uop.fp_double;
            assign fpu_req_rm     = ex_r.uop.fp_rm;
            assign fpu_req_fs1    = ex_fs1_fwd;
            assign fpu_req_fs2    = ex_fs2_fwd;
            assign fpu_req_fs3    = (ex_r.uop.unit == EU_FPU_MISC)
                                    ? {27'd0, ex_r.uop.rs1, ex_rs2_fwd}
                                    : ex_fs3_fwd;
            assign fpu_req_rs1    = ex_rs1_fwd;

            always_comb begin
                fpu_req_kind  = 3'd0;
                fpu_req_subop = 5'd0;
                case (ex_r.uop.unit)
                    EU_FPU_CVT: begin
                        fpu_req_kind  = 3'd0;
                        fpu_req_subop = ex_r.uop.fpu_op;
                    end
                    EU_FPU_FMA32: begin
                        fpu_req_kind  = 3'd1;
                        fpu_req_subop = {2'b00, ex_r.uop.fma_op};
                    end
                    EU_FPU_FMA64: begin
                        fpu_req_kind  = 3'd2;
                        fpu_req_subop = {2'b00, ex_r.uop.fma_op};
                    end
                    EU_FPU_DIVSQRT: begin
                        fpu_req_kind  = 3'd3;
                        fpu_req_subop = {4'd0, (ex_r.uop.fma_op == FMA_SQRT)};
                    end
                    EU_FPU_MISC: begin
                        fpu_req_kind  = 3'd4;
                        fpu_req_subop = ex_r.uop.fpu_op;
                    end
                    default: begin
                    end
                endcase
            end
        end
    endgenerate

    logic        mc_valid_now;
    logic [31:0] mc_int_now;
    logic [63:0] mc_fp_now;
    logic [4:0]  mc_fflags_now;

    always_comb begin
        mc_valid_now  = 1'b0;
        mc_int_now    = 32'd0;
        mc_fp_now     = 64'd0;
        mc_fflags_now = 5'd0;
        if (ex_r.uop.unit == EU_DIV) begin
            mc_valid_now = div_done;
            mc_int_now   = div_res;
        end
        else if (EXTERNAL_FPU) begin
            mc_valid_now  = fpu_resp_valid;
            mc_int_now    = fpu_resp_int;
            mc_fp_now     = fpu_resp_fp;
            mc_fflags_now = fpu_resp_fflags;
        end
        else begin
            case (ex_r.uop.unit)
                EU_FPU_FMA32: begin
                    mc_valid_now  = fma32_valid;
                    mc_fp_now     = fma32_fp;
                    mc_fflags_now = fma32_fflags;
                end
                EU_FPU_FMA64: begin
                    mc_valid_now  = fma64_valid;
                    mc_fp_now     = fma64_fp;
                    mc_fflags_now = fma64_fflags;
                end
                EU_FPU_DIVSQRT: begin
                    mc_valid_now  = fdiv_done;
                    mc_fp_now     = fdiv_fp;
                    mc_fflags_now = fdiv_fflags;
                end
                default: begin end
            endcase
        end
    end

    logic ex_mc_ready;
    assign ex_mc_ready = !ex_is_mc || ex_mc_done_r || (ex_mc_started_r && mc_valid_now);

    // ---- LSU Address & Alignment Check ----
    logic        ex_is_lsu;
    logic [31:0] ex_lsu_addr;
    logic        ex_lsu_is_ram;
    logic        ex_lsu_misaligned;
    logic        ex_lsu_is_load_like;

    assign ex_is_lsu          = ex_live_v && !ex_r.fetch_err && !ex_r.uop.illegal && (ex_r.uop.unit == EU_LSU);
    assign ex_lsu_addr        = ex_rs1_fwd + ex_r.uop.imm;
    assign ex_lsu_is_ram      = RAM_POW2_ALIGNED
                                ? ((ex_lsu_addr & RAM_ADDR_MASK) == RAM_BASE)
                                : ((ex_lsu_addr >= RAM_BASE) &&
                                   ((ex_lsu_addr - RAM_BASE) < 32'(RAM_BYTES)));
    assign ex_lsu_is_load_like = (ex_r.uop.lsu_op == LSU_LOAD) || (ex_r.uop.lsu_op == LSU_LR);

    always_comb begin
        ex_lsu_misaligned = 1'b0;
        if (ex_is_lsu) begin
            case (ex_r.uop.lsu_size)
                SIZE_H:  begin ex_lsu_misaligned = ex_lsu_addr[0]; end
                SIZE_W:  begin ex_lsu_misaligned = (ex_lsu_addr[1:0] != 2'b00); end
                SIZE_D:  begin ex_lsu_misaligned = (ex_lsu_addr[2:0] != 3'b000); end
                default: begin ex_lsu_misaligned = 1'b0; end
            endcase
        end
    end

    // ---- CSR Operation & Legality ----
    logic        ex_is_csr;
    logic [31:0] ex_csr_src;
    logic        ex_csr_do_wr;
    logic [31:0] ex_csr_new_val;

    assign ex_is_csr    = ex_live_v && !ex_r.fetch_err && !ex_r.uop.illegal && (ex_r.uop.unit == EU_CSR);
    assign ex_csr_src   = ex_r.uop.csr_imm ? ex_r.uop.imm : ex_rs1_fwd;
    assign ex_csr_do_wr = ex_is_csr && ((ex_r.uop.sys_op == SYS_CSRRW) || (ex_r.uop.rs1 != 5'd0));

    assign csr_addr      = ex_r.uop.csr_addr;
    assign csr_write_req = ex_csr_do_wr && !ex_needs_drain && !ex_irq_take;

    always_comb begin
        case (ex_r.uop.sys_op)
            SYS_CSRRW: begin ex_csr_new_val = ex_csr_src; end
            SYS_CSRRS: begin ex_csr_new_val = csr_rdata | ex_csr_src; end
            SYS_CSRRC: begin ex_csr_new_val = csr_rdata & ~ex_csr_src; end
            default:   begin ex_csr_new_val = csr_rdata; end
        endcase
    end
    assign csr_wdata = ex_csr_new_val;

    // ---- Traps, Interrupts, SYS (FENCE, FENCE.I, MRET, WFI) ----
    logic ex_is_sys;
    logic ex_is_ecall;
    logic ex_is_ebreak;
    logic ex_is_mret;
    logic ex_is_wfi;
    logic ex_is_fence;
    logic ex_is_fence_i;
    logic ex_is_csr_illegal;
    logic pipe_drained; // MEM and WB are empty (so all prior FP fflags, stores, retirements settled!)

    assign pipe_drained      = !mem_r.valid && !wb_r.valid;
    assign ex_is_sys         = ex_live_v && !ex_r.fetch_err && !ex_r.uop.illegal && (ex_r.uop.unit == EU_SYS);
    assign ex_is_ecall       = ex_is_sys && (ex_r.uop.sys_op == SYS_ECALL);
    assign ex_is_ebreak      = ex_is_sys && (ex_r.uop.sys_op == SYS_EBREAK);
    assign ex_is_mret        = ex_is_sys && (ex_r.uop.sys_op == SYS_MRET);
    assign ex_is_wfi         = ex_is_sys && (ex_r.uop.sys_op == SYS_WFI);
    assign ex_is_fence       = ex_is_sys && (ex_r.uop.sys_op == SYS_FENCE);
    assign ex_is_fence_i     = ex_is_sys && (ex_r.uop.sys_op == SYS_FENCE_I);
    assign ex_is_csr_illegal = ex_is_csr && csr_illegal;

    assign ex_sync_trap = ex_live_v && (ex_r.fetch_err || ex_r.uop.illegal ||
                          ex_is_csr_illegal || ex_is_ecall || ex_is_ebreak);

    // Serialize CSR, SYS, Traps, and Interrupts until MEM & WB are empty
    // (LSU misalignment traps cleanly in MEM alongside access faults, decoupling
    // ex_rs1_fwd/ex_lsu_addr from ex_stall and ex_r/CE!)
    assign ex_needs_drain = !pipe_drained && (ex_is_csr || ex_is_sys ||
                            (ex_live_v && (ex_r.fetch_err || ex_r.uop.illegal || irq_pending_r)));

    // Take asynchronous interrupt on valid instruction in EX (when pipe drained & not mid-MC)
    // OR while waking from WFI!
    logic wfi_wake_irq;
    logic wfi_wake_resume;
    assign wfi_wake_irq    = !ctrl_redir_r && wfi_sleep_r && !halted_r && irq_pending_r && pipe_drained;
    assign wfi_wake_resume = !ctrl_redir_r && wfi_sleep_r && !halted_r && wfi_wakeup && !irq_pending_r && pipe_drained;

    assign ex_irq_take = !ctrl_redir_r && !wfi_sleep_r && !halted_r && ex_live_v && irq_pending_r && pipe_drained && !ex_mc_started_r;

    // Synchronous trap cause & mtval in EX
    logic [31:0] ex_trap_cause;
    logic [31:0] ex_trap_val;

    always_comb begin
        ex_trap_cause = 32'd0;
        ex_trap_val   = 32'd0;
        if (ex_r.fetch_err) begin
            ex_trap_cause = INSTRUCTION_ACCESS_FAULT;
            ex_trap_val   = ex_r.fetch_err_addr;
        end
        else if (ex_r.uop.illegal || ex_is_csr_illegal) begin
            ex_trap_cause = ILLEGAL_INSTRUCTION;
            ex_trap_val   = ex_r.raw_inst;
        end
        else if (ex_is_ebreak) begin
            ex_trap_cause = BREAKPOINT;
            ex_trap_val   = ex_r.pc;
        end
        else if (ex_is_ecall) begin
            ex_trap_cause = ENVIRONMENT_CALL;
            ex_trap_val   = 32'd0;
        end
    end

    // Branch / Jump Resolution in EX
    logic        ex_is_br_op;
    logic        ex_actual_taken;
    logic [31:0] ex_actual_target;
    logic        ex_mispredict;

    assign ex_is_br_op      = ex_live_v && !ex_r.fetch_err && !ex_r.uop.illegal && (ex_r.uop.unit == EU_BR);
    assign ex_actual_taken  = ex_is_br_op && br_taken;
    assign ex_actual_target = ex_actual_taken ? br_target : (ex_r.pc + {29'd0, ex_r.inst_len});
    assign ex_mispredict    = ex_live_v && !ex_sync_trap && !ex_irq_take && !ex_needs_drain &&
                              ((ex_actual_taken != ex_r.pred_taken) ||
                               (ex_actual_taken && (ex_actual_target != ex_r.pred_target)));

    // Registered BPU update (1 cycle after EX)
    assign bpu_upd_valid      = br_upd_valid_r;
    assign bpu_upd_is_cond    = br_upd_is_cond_r;
    assign bpu_upd_is_jalr    = br_upd_is_jalr_r;
    assign bpu_upd_pc         = br_upd_pc_r;
    assign bpu_upd_taken      = br_upd_taken_r;
    assign bpu_upd_target     = br_upd_target_r;
    assign bpu_upd_ghr        = br_upd_ghr_r;
    assign bpu_upd_mispredict = br_misp_r;

    // FENCE / FENCE.I / WFI / MRET execution controls
    logic ex_fence_wait;
    logic ex_fence_i_fire;
    logic ex_mret_fire;
    logic ex_wfi_fire;
    logic ex_wfi_terminal_halt;
    logic ex_csr_flush;

    assign ex_fence_wait        = (ex_is_fence || ex_is_fence_i) && !ex_irq_take && (!pipe_drained || !dc_fence_done);
    assign ex_fence_i_fire      = ex_is_fence_i && !ex_irq_take && pipe_drained && dc_fence_done;
    assign ex_mret_fire         = ex_is_mret && !ex_irq_take && pipe_drained;
    assign ex_wfi_fire          = ex_is_wfi && !ex_irq_take && pipe_drained;
    assign ex_wfi_terminal_halt = ex_wfi_fire && finish_on_wfi && (mie_out == 32'd0) && !wfi_wakeup;
    assign ex_csr_flush         = ex_is_csr && !ex_is_csr_illegal && !ex_irq_take && pipe_drained &&
                                  ex_csr_do_wr && (ex_r.uop.csr_addr inside {CSR_MSTATUS, 12'h002, 12'h003});

    assign dc_fence       = (ex_is_fence || ex_is_fence_i) && pipe_drained && !ex_irq_take;
    assign dc_fence_clean = ex_is_fence && (ex_r.uop.imm[7:0] == 8'hff) && pipe_drained && !ex_irq_take;
    assign ic_inv_all     = ctrl_inv_ic_r;

    // D-cache issue runs from PURE FFs in MEM (severs EX AGU/forwarding from D$ BRAMs & ex_stall!)
    assign dc_req_valid    = mem_r.valid && mem_r.is_lsu && !mem_r.lsu_misaligned && mem_r.lsu_req_pend && !wb_r.is_trap;
    assign dc_req_op       = mem_r.lsu_op;
    assign dc_req_size     = mem_r.lsu_size;
    assign dc_req_unsigned = mem_r.lsu_unsigned;
    assign dc_req_amo_op   = mem_r.amo_op;
    assign dc_req_addr     = mem_r.lsu_addr;
    assign dc_req_wdata    = mem_r.lsu_wdata;

    // EX stall & normal advancement (0 dependency on D$ or ex_lsu_addr!)
    assign ex_stall          = ex_live_v && (ex_needs_drain || ex_fence_wait || !ex_mc_ready);

    // Normal advancement into MEM (excludes traps, IRQs, WFI terminal halt, MRET)
    assign ex_advance_normal = ex_live_v && !ex_stall && !mem_stall && !mem_trap && !wb_r.is_trap &&
                               !ex_irq_take && !ex_sync_trap && !ex_wfi_terminal_halt;

    // =========================================================================
    // STAGE 4: MEM — Pure-FF D$ Launch + Registered D$ Response + Extract + CLMUL
    // =========================================================================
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

    logic mem_fast_store;
    assign mem_fast_store = FAST_STORE_ACK && mem_r.lsu_is_ram && (mem_r.lsu_op == LSU_STORE);
    assign mem_stall      = mem_r.valid && mem_r.is_lsu && !mem_r.lsu_misaligned &&
                            (mem_fast_store ? !dc_req_ready : (mem_r.lsu_req_pend || !dc_r_valid_r));
    assign mem_trap       = mem_r.valid && mem_r.is_lsu &&
                            (mem_r.lsu_misaligned || (!mem_fast_store && dc_r_valid_r && dc_r_err_r));

    logic [63:0] mem_lsu_ext_dw;
    logic [63:0] mem_lsu_val_dw;
    assign mem_lsu_ext_dw = extract_load_dw(dc_r_data_r, mem_r.lsu_size, mem_r.lsu_unsigned, mem_r.lsu_addr[2:0]);
    assign mem_lsu_val_dw = (mem_r.lsu_op == LSU_LOAD) ? mem_lsu_ext_dw : dc_r_data_r;

    logic [31:0] mem_int_res;
    logic [63:0] mem_fp_res;

    always_comb begin
        mem_int_res = mem_r.int_res;
        mem_fp_res  = mem_r.fp_res;
        if (mem_r.is_lsu) begin
            if (mem_r.rd_fp) begin
                mem_fp_res = mem_r.lsu_is_size_w ? box_f32(mem_lsu_val_dw[31:0]) : mem_lsu_val_dw;
            end
            else begin
                mem_int_res = mem_lsu_val_dw[31:0];
            end
        end
        else if (mem_r.is_clmul) begin
            mem_int_res = clmul_res;
        end
    end

    assign mem_fwd_int = mem_r.int_res;
    assign mem_fwd_fp  = mem_r.fp_res;

    // =========================================================================
    // STAGE 5: WB — MUL/FPU_CVT Capture + RF Write + CSR Commit + Retirement
    // =========================================================================
    logic wb_mem_trap_commit;
    assign wb_mem_trap_commit = wb_r.valid && wb_r.is_trap;
    assign wb_commit_normal   = wb_r.valid && !wb_r.is_trap;

    always_comb begin
        wb_final_int       = wb_r.int_res;
        wb_final_fp        = wb_r.fp_res;
        wb_final_fflags    = wb_r.fflags;
        wb_final_fflags_we = wb_r.fp_fflags_we;

        if (wb_r.is_mul) begin
            wb_final_int = mul_res;
        end
        else if (!EXTERNAL_FPU && wb_r.is_local_cvt) begin
            wb_final_int       = cvt_int;
            wb_final_fp        = cvt_fp;
            wb_final_fflags    = cvt_fflags;
            wb_final_fflags_we = 1'b1;
        end
    end

    // ---- Unified Trap / MRET / Redirect Control ----
    logic        ex_trap_fire;
    logic        any_trap_commit;
    logic [31:0] commit_trap_pc;
    logic [31:0] commit_trap_cause;
    logic [31:0] commit_trap_val;
`ifndef SYNTHESIS
    logic [31:0] commit_trap_inst;
`endif

    assign ex_trap_fire = (ex_sync_trap && pipe_drained && !ex_irq_take && !mem_trap && !wb_r.is_trap);

    always_comb begin
        any_trap_commit   = 1'b0;
        commit_trap_pc    = 32'd0;
        commit_trap_cause = 32'd0;
        commit_trap_val   = 32'd0;
`ifndef SYNTHESIS
        commit_trap_inst  = 32'd0;
`endif

        if (wb_mem_trap_commit) begin
            any_trap_commit   = 1'b1;
            commit_trap_pc    = wb_r.pc;
            commit_trap_cause = wb_r.trap_cause;
            commit_trap_val   = wb_r.trap_val;
`ifndef SYNTHESIS
            commit_trap_inst  = wb_r.raw_inst;
`endif
        end
        else if (wfi_wake_irq) begin
            any_trap_commit   = 1'b1;
            commit_trap_pc    = wfi_resume_pc_r;
            commit_trap_cause = irq_cause;
            commit_trap_val   = 32'd0;
        end
        else if (ex_irq_take) begin
            any_trap_commit   = 1'b1;
            commit_trap_pc    = ex_r.pc;
            commit_trap_cause = irq_cause;
            commit_trap_val   = 32'd0;
        end
        else if (ex_trap_fire) begin
            any_trap_commit   = 1'b1;
            commit_trap_pc    = ex_r.pc;
            commit_trap_cause = ex_trap_cause;
            commit_trap_val   = ex_trap_val;
`ifndef SYNTHESIS
            commit_trap_inst  = ex_r.fetch_err ? 32'd0 : ex_r.raw_inst;
`endif
        end
    end

    assign csr_trap_enter   = any_trap_commit;
    assign csr_trap_pc      = commit_trap_pc;
    assign csr_trap_cause   = commit_trap_cause;
    assign csr_trap_val     = commit_trap_val;
    assign csr_mret_exec    = ex_mret_fire && !wb_mem_trap_commit;
    assign dc_lr_clear      = any_trap_commit || csr_mret_exec;

    logic [1:0]  csr_retire_count_r;
    assign csr_fp_dirty_set = wb_commit_normal && wb_r.modifies_fp;
    assign csr_fp_fflags_we = wb_commit_normal && wb_final_fflags_we;
    assign csr_fp_fflags_or = wb_final_fflags;
    assign csr_retire_count = csr_retire_count_r;

    // Combinational rare control redirect request (registered into ctrl_redir_r so IF/I$/FB see pure FFs!)
    logic        ctrl_redir_req;
    logic [31:0] ctrl_redir_pc_c;
    logic        ctrl_inv_ic_c;

    always_comb begin
        ctrl_redir_req  = 1'b0;
        ctrl_redir_pc_c = RESET_PC;
        ctrl_inv_ic_c   = 1'b0;

        if (any_trap_commit) begin
            ctrl_redir_req  = 1'b1;
            ctrl_redir_pc_c = mtvec_out;
        end
        else if (wfi_wake_resume) begin
            ctrl_redir_req  = 1'b1;
            ctrl_redir_pc_c = wfi_resume_pc_r;
        end
        else if (ex_mret_fire) begin
            ctrl_redir_req  = 1'b1;
            ctrl_redir_pc_c = mepc_out;
        end
        else if (ex_fence_i_fire || ex_csr_flush) begin
            ctrl_redir_req  = 1'b1;
            ctrl_redir_pc_c = ex_r.pc + {29'd0, ex_r.inst_len};
            ctrl_inv_ic_c   = ex_fence_i_fire;
        end
        else if (ex_wfi_fire && !ex_wfi_terminal_halt) begin
            ctrl_redir_req  = 1'b1;
            ctrl_redir_pc_c = ex_r.pc + {29'd0, ex_r.inst_len};
        end
    end

    // Pure-FF frontend redirect / flush; combinational flush_ex suppresses wrong-path EX entry immediately
    assign backend_redirect    = ctrl_redir_r || br_misp_r;
    assign backend_redirect_pc = ctrl_redir_r ? ctrl_redir_pc_r : br_misp_pc_r;
    assign flush_if_id         = ctrl_redir_r || br_misp_r;
    assign flush_ex            = any_trap_commit || mem_trap || wfi_wake_resume || ctrl_redir_r || br_misp_r;

    // ---- Retirement Stream Publication (Simulation Only) ----
`ifndef SYNTHESIS
    logic [63:0] ret_order_r;
    retirement_t ret_r;

    assign retired = ret_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ret_order_r <= 64'd0;
            ret_r       <= '0;
        end
        else begin
            ret_r <= '0;
            if (any_trap_commit) begin
                ret_r.valid       <= 1'b1;
                ret_r.order       <= ret_order_r;
                ret_r.pc          <= commit_trap_pc;
                ret_r.instruction <= commit_trap_inst;
                ret_r.pc_after    <= mtvec_out;
                ret_r.trap        <= 1'b1;
                ret_r.cause       <= commit_trap_cause;
                ret_order_r       <= ret_order_r + 64'd1;
            end
            else if (ex_wfi_terminal_halt) begin
                ret_r.valid       <= 1'b1;
                ret_r.order       <= ret_order_r;
                ret_r.pc          <= ex_r.pc;
                ret_r.instruction <= ex_r.raw_inst;
                ret_r.pc_after    <= ex_r.pc + {29'd0, ex_r.inst_len};
                ret_r.halt        <= 1'b1;
                ret_order_r       <= ret_order_r + 64'd1;
            end
            else if (wb_commit_normal) begin
                ret_r.valid            <= 1'b1;
                ret_r.order            <= ret_order_r;
                ret_r.pc               <= wb_r.pc;
                ret_r.instruction      <= wb_r.raw_inst;
                ret_r.pc_after         <= wb_r.pc_after;
                ret_r.rd_write         <= wb_r.rd_wr && !wb_r.rd_fp && (wb_r.rd != 5'd0);
                ret_r.rd               <= (wb_r.rd_wr && !wb_r.rd_fp && (wb_r.rd != 5'd0)) ? wb_r.rd : 5'd0;
                ret_r.rd_value         <= (wb_r.rd_wr && !wb_r.rd_fp && (wb_r.rd != 5'd0)) ? wb_final_int : 32'd0;
                ret_r.memory_completed <= wb_r.mem_completed;
                ret_r.memory_address   <= wb_r.mem_addr;
                ret_r.read_mask        <= wb_r.mem_rmask;
                ret_r.write_mask       <= wb_r.mem_wmask;
                ret_r.read_value       <= wb_r.mem_rval;
                ret_r.write_value      <= wb_r.mem_wval;
                ret_order_r            <= ret_order_r + 64'd1;
            end
        end
    end
`else
    assign retired = '0;
`endif

`ifndef SYNTHESIS
    // ---- Helper for 32-bit retirement memory mask/value ----
    function automatic logic [3:0] ret_byte_mask(input lsu_size_t sz, input logic [1:0] off);
        case (sz)
            SIZE_B:  return 4'h1 << off;
            SIZE_H:  return 4'h3 << {off[1], 1'b0};
            default: return 4'hf;
        endcase
    endfunction

    function automatic logic [31:0] mask_word_bytes(input logic [31:0] val, input logic [3:0] m);
        logic [31:0] r;
        r = 32'd0;
        for (int b = 0; b < 4; b++) begin
            if (m[b]) begin
                r[8*b +: 8] = val[8*b +: 8];
            end
        end
        return r;
    endfunction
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

    // =========================================================================
    // Sequential Pipeline State & Register File Updates
    // =========================================================================
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            skid_r          <= '0;
            dec_r           <= '0;
            id_r            <= '0;
            ex_r            <= '0;
            mem_r           <= '0;
            wb_r            <= '0;
            halted_r        <= 1'b0;
            wfi_sleep_r     <= 1'b0;
            wfi_resume_pc_r <= RESET_PC;
            ex_mc_started_r <= 1'b0;
            ex_mc_done_r    <= 1'b0;
            ex_mc_int_r      <= 32'd0;
            ex_mc_fp_r       <= 64'd0;
            ex_mc_fflags_r   <= 5'd0;
            br_misp_r        <= 1'b0;
            br_misp_pc_r     <= RESET_PC;
            ctrl_redir_r     <= 1'b0;
            ctrl_redir_pc_r  <= RESET_PC;
            ctrl_inv_ic_r    <= 1'b0;
            irq_pending_r    <= 1'b0;
            dc_r_valid_r     <= 1'b0;
            dc_r_data_r      <= 64'd0;
            dc_r_err_r       <= 1'b0;
            csr_retire_count_r <= 2'd0;
            br_upd_valid_r   <= 1'b0;
            br_upd_is_cond_r <= 1'b0;
            br_upd_is_jalr_r <= 1'b0;
            br_upd_pc_r      <= RESET_PC;
            br_upd_taken_r   <= 1'b0;
            br_upd_target_r  <= RESET_PC;
            br_upd_ghr_r     <= 8'd0;
        end
        else begin
            // ---- Registered Branch & Control Redirect + BPU Update ----
            br_misp_r        <= ex_advance_normal && ex_mispredict;
            br_misp_pc_r     <= ex_actual_target;
            ctrl_redir_r       <= ctrl_redir_req;
            ctrl_redir_pc_r    <= ctrl_redir_pc_c;
            ctrl_inv_ic_r      <= ctrl_inv_ic_c;
            irq_pending_r      <= irq_pending;
            if (mem_r.valid && mem_r.is_lsu && !mem_r.lsu_misaligned && !mem_stall) begin
                dc_r_valid_r <= 1'b0;
            end
            else if (dc_resp_valid) begin
                dc_r_valid_r <= 1'b1;
                dc_r_data_r  <= dc_resp_rdata;
                dc_r_err_r   <= dc_resp_error;
            end
            csr_retire_count_r <= (wb_commit_normal || ex_wfi_terminal_halt) ? 2'd1 : 2'd0;
            br_upd_valid_r   <= ex_advance_normal && ex_is_br_op;
            br_upd_is_cond_r <= (ex_r.uop.br_op inside {BR_BEQ, BR_BNE, BR_BLT, BR_BGE, BR_BLTU, BR_BGEU});
            br_upd_is_jalr_r <= (ex_r.uop.br_op == BR_JALR);
            br_upd_pc_r      <= ex_r.pc;
            br_upd_taken_r   <= ex_actual_taken;
            br_upd_target_r  <= ex_actual_target;
            br_upd_ghr_r     <= ex_r.bpu_ghr;
            // ---- WFI Sleep & Terminal Halt State ----
            if (ex_wfi_terminal_halt) begin
                halted_r    <= 1'b1;
                wfi_sleep_r <= 1'b0;
            end
            else if (ex_wfi_fire && !wfi_wakeup) begin
                wfi_sleep_r     <= 1'b1;
                wfi_resume_pc_r <= ex_r.pc + {29'd0, ex_r.inst_len};
            end
            else if (wfi_wake_irq || wfi_wake_resume) begin
                wfi_sleep_r <= 1'b0;
            end

            // ---- Multi-cycle EX state ----
            if (flush_ex || ex_advance_normal || ex_irq_take || ex_trap_fire) begin
                ex_mc_started_r <= 1'b0;
                ex_mc_done_r    <= 1'b0;
            end
            else if ((ex_mc_start && !ex_is_ext_fpu) || (fpu_req_valid && fpu_req_ready)) begin
                ex_mc_started_r <= 1'b1;
            end
            else if (ex_mc_started_r && mc_valid_now) begin
                ex_mc_done_r   <= 1'b1;
                ex_mc_int_r    <= mc_int_now;
                ex_mc_fp_r     <= mc_fp_now;
                ex_mc_fflags_r <= mc_fflags_now;
            end

            // ---- IF -> Skid -> DEC -> ID (decouples decode from hazard/id_stall!) ----
            if (flush_if_id) begin
                skid_r.valid <= 1'b0;
                dec_r.valid  <= 1'b0;
                id_r.valid   <= 1'b0;
            end
            else if (!id_stall) begin
                id_r.valid          <= dec_r.valid;
                id_r.pc             <= dec_r.pc;
                id_r.raw_inst       <= dec_r.raw_inst;
                id_r.inst_len       <= dec_r.inst_len;
                id_r.fetch_err      <= dec_r.fetch_err;
                id_r.fetch_err_addr <= dec_r.fetch_err_addr;
                id_r.pred_taken     <= dec_r.pred_taken;
                id_r.pred_target    <= dec_r.pred_target;
                id_r.bpu_ghr        <= dec_r.bpu_ghr;
                id_r.uop            <= dec_uop;

                if (skid_r.valid) begin
                    dec_r        <= skid_r;
                    skid_r.valid <= 1'b0;
                end
                else begin
                    dec_r.valid          <= if_inst_valid && !pred_redir_r;
                    dec_r.pc             <= if_inst_pc;
                    dec_r.raw_inst       <= if_inst_raw;
                    dec_r.is_comp        <= if_inst_comp;
                    dec_r.inst_len       <= if_inst_len;
                    dec_r.fetch_err      <= if_inst_err;
                    dec_r.fetch_err_addr <= if_inst_err_addr;
                    dec_r.pred_taken     <= bpu_pred_taken;
                    dec_r.pred_target    <= bpu_pred_target;
                    dec_r.bpu_ghr        <= bpu_pred_ghr;
                end
            end
            else if (if_advance) begin
                skid_r.valid          <= 1'b1;
                skid_r.pc             <= if_inst_pc;
                skid_r.raw_inst       <= if_inst_raw;
                skid_r.is_comp        <= if_inst_comp;
                skid_r.inst_len       <= if_inst_len;
                skid_r.fetch_err      <= if_inst_err;
                skid_r.fetch_err_addr <= if_inst_err_addr;
                skid_r.pred_taken     <= bpu_pred_taken;
                skid_r.pred_target    <= bpu_pred_target;
                skid_r.bpu_ghr        <= bpu_pred_ghr;
            end

            // ---- ID -> EX (pre-computes 1-bit MEM/WB forward selects; 0 compares in EX!) ----
            if (flush_ex || ex_mret_fire || ex_fence_i_fire || ex_csr_flush || ex_wfi_fire || halted_r) begin
                ex_r.valid       <= 1'b0;
                ex_r.fwd_mem_rs1 <= 1'b0;
                ex_r.fwd_mem_rs2 <= 1'b0;
                ex_r.fwd_wb_rs1  <= 1'b0;
                ex_r.fwd_wb_rs2  <= 1'b0;
            end
            else if (!ex_stall && !mem_stall) begin
                logic ex_wr_mem_fwd;
                logic mem_wr_wb_fwd;
                ex_wr_mem_fwd = ex_advance_normal && ex_r.uop.rd_wr && !ex_r.uop.rd_fp && (ex_r.uop.rd != 5'd0) &&
                                !(ex_r.uop.unit inside {EU_LSU, EU_CLMUL, EU_MUL});
                mem_wr_wb_fwd = mem_r.valid && mem_r.rd_wr && !mem_r.rd_fp && (mem_r.rd != 5'd0) && !mem_r.is_wb_only;

                ex_r.valid          <= id_r.valid && !id_stall;
                ex_r.pc             <= id_r.pc;
                ex_r.raw_inst       <= id_r.raw_inst;
                ex_r.inst_len       <= id_r.inst_len;
                ex_r.fetch_err      <= id_r.fetch_err;
                ex_r.fetch_err_addr <= id_r.fetch_err_addr;
                ex_r.pred_taken     <= id_r.pred_taken;
                ex_r.pred_target    <= id_r.pred_target;
                ex_r.bpu_ghr        <= id_r.bpu_ghr;
                ex_r.uop            <= id_uop;
                ex_r.fwd_mem_rs1    <= ex_wr_mem_fwd && (ex_r.uop.rd == id_uop.rs1);
                ex_r.fwd_mem_rs2    <= ex_wr_mem_fwd && (ex_r.uop.rd == id_uop.rs2);
                ex_r.fwd_wb_rs1     <= mem_wr_wb_fwd && (mem_r.rd == id_uop.rs1);
                ex_r.fwd_wb_rs2     <= mem_wr_wb_fwd && (mem_r.rd == id_uop.rs2);
                ex_r.rs1_i          <= id_rs1_i;
                ex_r.rs2_i          <= id_rs2_i;
                ex_r.fs1            <= id_fs1;
                ex_r.fs2            <= id_fs2;
                ex_r.fs3            <= id_fs3;
            end
            else if (ex_r.valid) begin
                // Capture live forwarded values while EX is stalled and clear one-shot selects
                ex_r.rs1_i       <= ex_rs1_fwd;
                ex_r.rs2_i       <= ex_rs2_fwd;
                ex_r.fwd_mem_rs1 <= 1'b0;
                ex_r.fwd_mem_rs2 <= 1'b0;
                ex_r.fwd_wb_rs1  <= 1'b0;
                ex_r.fwd_wb_rs2  <= 1'b0;
                ex_r.fs1         <= ex_fs1_fwd;
                ex_r.fs2         <= ex_fs2_fwd;
                ex_r.fs3         <= ex_fs3_fwd;
            end

            // ---- EX -> MEM ----
            if (mem_trap || wb_mem_trap_commit) begin
                mem_r.valid        <= 1'b0;
                mem_r.lsu_req_pend <= 1'b0;
            end
            else if (mem_stall) begin
                if (dc_req_valid && dc_req_ready) begin
                    mem_r.lsu_req_pend <= 1'b0;
                end
            end
            else begin
                if (ex_advance_normal) begin
                    logic [31:0] res_i;
                    logic [63:0] res_f;
                    logic [4:0]  flg;
                    logic        flg_we;
                    logic [31:0] next_pc_v;

                    res_i     = alu_res;
                    res_f     = 64'd0;
                    flg       = 5'd0;
                    flg_we    = 1'b0;
                    next_pc_v = ex_r.pc + {29'd0, ex_r.inst_len};

                    case (ex_r.uop.unit)
                        EU_ALU: begin
                            res_i = alu_res;
                        end
                        EU_BR: begin
                            res_i     = ex_r.pc + {29'd0, ex_r.inst_len};
                            next_pc_v = ex_actual_target;
                        end
                        EU_CSR: begin
                            res_i = csr_rdata;
                        end
                        EU_SYS: begin
                            if (ex_is_mret) begin
                                next_pc_v = mepc_out;
                            end
                        end
                        EU_FPU_MISC: begin
                            if (EXTERNAL_FPU) begin
                                res_i  = ex_mc_done_r ? ex_mc_int_r : mc_int_now;
                                res_f  = ex_mc_done_r ? ex_mc_fp_r : mc_fp_now;
                                flg    = ex_mc_done_r ? ex_mc_fflags_r : mc_fflags_now;
                                flg_we = 1'b1;
                            end
                            else begin
                                res_i  = fmisc_int;
                                res_f  = fmisc_fp;
                                flg    = fmisc_fflags;
                                flg_we = 1'b1;
                            end
                        end
                        EU_FPU_CVT: begin
                            if (EXTERNAL_FPU) begin
                                res_i  = ex_mc_done_r ? ex_mc_int_r : mc_int_now;
                                res_f  = ex_mc_done_r ? ex_mc_fp_r : mc_fp_now;
                                flg    = ex_mc_done_r ? ex_mc_fflags_r : mc_fflags_now;
                                flg_we = 1'b1;
                            end
                        end
                        EU_DIV: begin
                            res_i = ex_mc_done_r ? ex_mc_int_r : mc_int_now;
                        end
                        EU_FPU_FMA32, EU_FPU_FMA64, EU_FPU_DIVSQRT: begin
                            res_f  = ex_mc_done_r ? ex_mc_fp_r : mc_fp_now;
                            flg    = ex_mc_done_r ? ex_mc_fflags_r : mc_fflags_now;
                            flg_we = 1'b1;
                        end
                        default: begin end
                    endcase

                    mem_r.valid            <= 1'b1;
                    mem_r.pc               <= ex_r.pc;
                    mem_r.rd_wr            <= ex_r.uop.rd_wr;
                    mem_r.rd_fp            <= ex_r.uop.rd_fp;
                    mem_r.rd               <= ex_r.uop.rd;
                    mem_r.modifies_fp      <= ex_r.uop.modifies_fp;
                    mem_r.is_lsu           <= ex_is_lsu;
                    mem_r.is_clmul         <= (ex_r.uop.unit == EU_CLMUL);
                    mem_r.is_mul           <= (ex_r.uop.unit == EU_MUL);
                    mem_r.is_local_cvt     <= !EXTERNAL_FPU && (ex_r.uop.unit == EU_FPU_CVT);
                    mem_r.lsu_req_pend     <= ex_is_lsu && !ex_lsu_misaligned;
                    mem_r.lsu_is_load_like <= ex_lsu_is_load_like;
                    mem_r.lsu_is_size_w    <= (ex_r.uop.lsu_size == SIZE_W);
                    mem_r.lsu_is_ram       <= ex_lsu_is_ram;
                    mem_r.lsu_misaligned   <= ex_lsu_misaligned;
                    mem_r.lsu_op           <= ex_r.uop.lsu_op;
                    mem_r.lsu_size         <= ex_r.uop.lsu_size;
                    mem_r.lsu_unsigned     <= ex_r.uop.lsu_unsigned;
                    mem_r.amo_op           <= ex_r.uop.amo_op;
                    mem_r.lsu_addr         <= ex_lsu_addr;
                    mem_r.lsu_wdata        <= ex_r.uop.rs2_fp ? ex_fs2_fwd : {32'd0, ex_rs2_fwd};
                    mem_r.int_res          <= res_i;
                    mem_r.fp_res           <= res_f;
                    mem_r.fflags           <= flg;
                    mem_r.fp_fflags_we     <= flg_we;
                    mem_r.is_wb_only       <= (ex_r.uop.unit == EU_MUL) || (!EXTERNAL_FPU && (ex_r.uop.unit == EU_FPU_CVT));
`ifndef SYNTHESIS
                    mem_r.raw_inst         <= ex_r.raw_inst;
                    mem_r.pc_after         <= next_pc_v;
`endif
                end
                else begin
                    mem_r.valid        <= 1'b0;
                    mem_r.lsu_req_pend <= 1'b0;
                end
            end

            // ---- MEM -> WB ----
            if (mem_stall || !mem_r.valid) begin
                wb_r.valid   <= 1'b0;
                wb_r.is_trap <= 1'b0;
            end
            else if (mem_trap) begin
                wb_r.valid      <= 1'b1;
                wb_r.is_trap    <= 1'b1;
                wb_r.trap_cause <= mem_r.lsu_misaligned
                                   ? (mem_r.lsu_is_load_like ? LOAD_MISALIGNED : STORE_MISALIGNED)
                                   : (mem_r.lsu_is_load_like ? LOAD_ACCESS_FAULT : STORE_ACCESS_FAULT);
                wb_r.trap_val   <= mem_r.lsu_addr;
                wb_r.pc         <= mem_r.pc;
`ifndef SYNTHESIS
                wb_r.raw_inst   <= mem_r.raw_inst;
                wb_r.pc_after   <= mtvec_out;
`endif
            end
            else begin
`ifndef SYNTHESIS
                logic [3:0]  m_rmask;
                logic [3:0]  m_wmask;
                logic [31:0] m_rval;
                logic [31:0] m_wval;
                logic [3:0]  bm;

                bm      = ret_byte_mask(mem_r.lsu_size, mem_r.lsu_addr[1:0]);
                m_rmask = 4'd0;
                m_wmask = 4'd0;
                m_rval  = 32'd0;
                m_wval  = 32'd0;

                if (mem_r.is_lsu) begin
                    case (mem_r.lsu_op)
                        LSU_LOAD, LSU_LR: begin
                            m_rmask = bm;
                            m_rval  = mask_word_bytes(mem_lsu_val_dw[31:0] << {mem_r.lsu_addr[1:0], 3'b000}, bm);
                        end
                        LSU_STORE: begin
                            m_wmask = bm;
                            m_wval  = mask_word_bytes(mem_r.lsu_wdata[31:0] << {mem_r.lsu_addr[1:0], 3'b000}, bm);
                        end
                        LSU_SC: begin
                            if (mem_lsu_val_dw[31:0] == 32'd0) begin
                                m_wmask = 4'hf;
                                m_wval  = mem_r.lsu_wdata[31:0];
                            end
                        end
                        LSU_AMO: begin
                            m_rmask = 4'hf;
                            m_wmask = 4'hf;
                            m_rval  = mem_lsu_val_dw[31:0];
                            m_wval  = calc_amo_wval(mem_r.amo_op, mem_lsu_val_dw[31:0], mem_r.lsu_wdata[31:0]);
                        end
                        default: begin end
                    endcase
                end
`endif

                wb_r.valid         <= 1'b1;
                wb_r.is_trap       <= 1'b0;
                wb_r.pc            <= mem_r.pc;
                wb_r.rd_wr         <= mem_r.rd_wr;
                wb_r.rd_fp         <= mem_r.rd_fp;
                wb_r.rd            <= mem_r.rd;
                wb_r.modifies_fp   <= mem_r.modifies_fp;
                wb_r.is_mul        <= mem_r.is_mul;
                wb_r.is_local_cvt  <= mem_r.is_local_cvt;
                wb_r.int_res       <= mem_int_res;
                wb_r.fp_res        <= mem_fp_res;
                wb_r.fflags        <= mem_r.fflags;
                wb_r.fp_fflags_we  <= mem_r.fp_fflags_we;
`ifndef SYNTHESIS
                wb_r.raw_inst      <= mem_r.raw_inst;
                wb_r.pc_after      <= mem_r.pc_after;
                wb_r.mem_completed <= mem_r.is_lsu;
                wb_r.mem_addr      <= mem_r.is_lsu ? mem_r.lsu_addr : 32'd0;
                wb_r.mem_rmask     <= m_rmask;
                wb_r.mem_wmask     <= m_wmask;
                wb_r.mem_rval      <= m_rval;
                wb_r.mem_wval      <= m_wval;
`endif
            end
        end
    end
endmodule
