`include "nova_pkg.vh"

// Machine-mode CSR file for Nova cores.
// Implements M-mode trap/interrupt CSRs, 64-bit mcycle/minstret (plus user
// read-only aliases cycle/instret), mcountinhibit, mhartid, mstatus (with FS
// dirty tracking and SD bit), misa, fcsr/frm/fflags, and Prism's MWBERR
// (0x7c0) with interrupt 16 for lost cache write-backs.
// Counter retire_count supports retiring 0..MAX_RETIRE instructions per cycle.
module nova_csr #(
    parameter logic [31:0] HART_ID = 32'd0,
    parameter logic [25:0] MISA_EXT = nova_pkg::NOVA_MISA_EXT,
    parameter int MAX_RETIRE = 4,
    parameter bit REGISTERED_WRITE = 1'b0
) (
    input  logic        clk,
    input  logic        n_rst,

    // Synchronous external interrupt levels
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,

    // Lost write-back report from data cache
    input  logic        wb_err_pulse,
    input  logic [31:0] wb_err_line,

    // Committed retirement count & FP state updates (from commit stage)
    input  logic [2:0]  retire_count,
    input  logic        fp_dirty_set,
    input  logic        fflags_we,
    input  logic [4:0]  fflags_set,

    // CSR instruction interface (executed non-speculatively at commit)
    input  logic        csr_valid,
    input  nova_pkg::sys_op_t csr_op,
    input  logic [11:0] csr_addr,
    input  logic [4:0]  csr_rs1,       // rs1 or uimm for write suppression check
    input  logic [31:0] csr_wdata,     // rs1 value or zero-extended uimm
    output logic [31:0] csr_rdata,
    output logic        csr_illegal,

    // Trap / MRET commits
    input  logic        trap_take,
    input  logic [31:0] trap_pc,
    input  logic [31:0] trap_cause,
    input  logic [31:0] trap_val,
    input  logic        mret_take,

    // Live CSR outputs to pipeline
    output logic [31:0] mtvec_out,
    output logic [31:0] mepc_out,
    output logic        fs_off,        // mstatus.FS == 2'b00
    output logic [2:0]  fcsr_frm,
    output logic        mie_global,    // mstatus.MIE
    output logic        mie_any_local, // |mie (for WFI halt check)
    output logic        wfi_wake,      // |(mip & mie) (ignores mstatus.MIE)
    output logic        irq_pending,   // mstatus.MIE && |(mip & mie)
    output logic [31:0] irq_cause,
    output logic [31:0] irq_tval
);
    import nova_pkg::*;

    // CSR addresses
    localparam logic [11:0] CSR_FFLAGS        = 12'h001;
    localparam logic [11:0] CSR_FRM           = 12'h002;
    localparam logic [11:0] CSR_FCSR          = 12'h003;
    localparam logic [11:0] CSR_MSTATUS       = 12'h300;
    localparam logic [11:0] CSR_MISA          = 12'h301;
    localparam logic [11:0] CSR_MIE           = 12'h304;
    localparam logic [11:0] CSR_MTVEC         = 12'h305;
    localparam logic [11:0] CSR_MCOUNTEREN    = 12'h306;
    localparam logic [11:0] CSR_MENVCFG       = 12'h30a;
    localparam logic [11:0] CSR_MSTATUSH      = 12'h310;
    localparam logic [11:0] CSR_MENVCFGH      = 12'h31a;
    localparam logic [11:0] CSR_MCOUNTINHIBIT = 12'h320;
    localparam logic [11:0] CSR_MSCRATCH      = 12'h340;
    localparam logic [11:0] CSR_MEPC          = 12'h341;
    localparam logic [11:0] CSR_MCAUSE        = 12'h342;
    localparam logic [11:0] CSR_MTVAL         = 12'h343;
    localparam logic [11:0] CSR_MIP           = 12'h344;
    localparam logic [11:0] CSR_MWBERR        = 12'h7c0;
    localparam logic [11:0] CSR_MCYCLE        = 12'hb00;
    localparam logic [11:0] CSR_MINSTRET      = 12'hb02;
    localparam logic [11:0] CSR_MCYCLEH       = 12'hb80;
    localparam logic [11:0] CSR_MINSTRETH     = 12'hb82;
    localparam logic [11:0] CSR_CYCLE         = 12'hc00;
    localparam logic [11:0] CSR_INSTRET       = 12'hc02;
    localparam logic [11:0] CSR_CYCLEH        = 12'hc80;
    localparam logic [11:0] CSR_INSTRETH      = 12'hc82;
    localparam logic [11:0] CSR_MVENDORID     = 12'hf11;
    localparam logic [11:0] CSR_MARCHID       = 12'hf12;
    localparam logic [11:0] CSR_MIMPID        = 12'hf13;
    localparam logic [11:0] CSR_MHARTID       = 12'hf14;
    localparam logic [11:0] CSR_MCONFIGPTR    = 12'hf15;

    // Architectural CSR state
    logic        mstatus_mie;
    logic        mstatus_mpie;
    logic [1:0]  mstatus_fs;
    logic [31:0] mie_r;
    logic [31:0] mtvec_r;
    logic [31:0] mscratch_r;
    logic [31:0] mepc_r;
    logic [31:0] mcause_r;
    logic [31:0] mtval_r;
    logic [2:0]  mcountinhibit_r; // bit 0 = CY, bit 2 = IR
    logic [31:0] mcycle_lo_r;
    logic [31:0] mcycle_hi_r;
    logic        mcycle_lo_max_r;
    logic [31:0] minstret_lo_r;
    logic [31:0] minstret_hi_r;
    logic        minstret_carry_r;
    logic [4:0]  fflags_r;
    logic [2:0]  frm_r;
    logic [31:0] mwberr_r;        // [31:2] line addr, [1] overflow, [0] valid

    // Local 1-stage interrupt pin registers (dont_touch prevents Vivado from merging across tiles!)
    (* dont_touch = "true" *) logic soft_irq_r;
    (* dont_touch = "true" *) logic timer_irq_r;
    (* dont_touch = "true" *) logic external_irq_r;

    // Registered interrupt decision outputs (used when REGISTERED_WRITE=1 -> 0-level FFs into core!)
    (* dont_touch = "true" *) logic wfi_wake_r;
    (* dont_touch = "true" *) logic irq_pending_r;
    logic [31:0] irq_cause_r;
    logic [31:0] irq_tval_r;

    // Optional registered CSR write pipeline (used when caller has a 1-cycle ST_SYS_COMMIT stage)
    logic                            wr_en_r;
    (* max_fanout = 16 *) logic [11:0] wr_addr_r;
    logic [31:0] wr_val_r;

    // Derived mstatus, mip, misa
    logic [31:0] mstatus_val;
    logic [31:0] mip_val;
    logic [31:0] misa_val;

    assign mstatus_val = {
        (mstatus_fs == 2'b11), // SD (bit 31)
        16'd0,
        mstatus_fs,            // FS (bits 14:13)
        2'b11,                 // MPP = M-mode (bits 12:11)
        3'd0,
        mstatus_mpie,          // MPIE (bit 7)
        3'd0,
        mstatus_mie,           // MIE (bit 3)
        3'd0
    };

    assign mip_val = {
        15'd0,
        mwberr_r[0],           // Bit 16: lost write-back IRQ
        4'd0,
        external_irq_r,        // Bit 11: MEIP
        3'd0,
        timer_irq_r,           // Bit 7: MTIP
        3'd0,
        soft_irq_r,            // Bit 3: MSIP
        3'd0
    };

    assign misa_val = {2'b01, 4'd0, MISA_EXT}; // MXL=1 (32-bit)

    assign mtvec_out     = {mtvec_r[31:2], 2'b00};
    assign mepc_out      = {mepc_r[31:1], 1'b0};
    assign fs_off        = (mstatus_fs == 2'b00);
    assign fcsr_frm      = frm_r;
    assign mie_global    = mstatus_mie;
    assign mie_any_local = (mie_r[16] || mie_r[11] || mie_r[7] || mie_r[3]);

    // Interrupt priority: lost write-back (16) > external (11) > software (3) > timer (7)
    logic [3:0]  active_irqs_4;
    logic        wfi_wake_c;
    logic        irq_pending_c;
    logic [31:0] irq_cause_c;
    logic [31:0] irq_tval_c;

    assign active_irqs_4 = {mwberr_r[0] & mie_r[16], external_irq_r & mie_r[11],
                            soft_irq_r & mie_r[3], timer_irq_r & mie_r[7]};
    assign wfi_wake_c    = |active_irqs_4;
    assign irq_pending_c = mstatus_mie && wfi_wake_c;

    always_comb begin
        irq_cause_c = 32'd0;
        irq_tval_c  = 32'd0;
        if (active_irqs_4[3]) begin
            irq_cause_c = CAUSE_IRQ_WB_ERROR;
            irq_tval_c  = mwberr_r;
        end
        else if (active_irqs_4[2]) begin
            irq_cause_c = CAUSE_IRQ_EXTERNAL;
        end
        else if (active_irqs_4[1]) begin
            irq_cause_c = CAUSE_IRQ_SOFTWARE;
        end
        else if (active_irqs_4[0]) begin
            irq_cause_c = CAUSE_IRQ_TIMER;
        end
    end

    assign wfi_wake    = REGISTERED_WRITE ? wfi_wake_r    : wfi_wake_c;
    assign irq_pending = REGISTERED_WRITE ? irq_pending_r : irq_pending_c;
    assign irq_cause   = REGISTERED_WRITE ? irq_cause_r   : irq_cause_c;
    assign irq_tval    = REGISTERED_WRITE ? irq_tval_r    : irq_tval_c;

    // CSR read and legality check
    logic is_csr_write;
    logic is_read_only;
    logic is_fp_csr;
    logic known_csr;

    assign is_csr_write = (csr_op == SYS_CSRRW) || (csr_op == SYS_CSRRWI) || (csr_rs1 != 5'd0);
    assign is_read_only = (csr_addr[11:10] == 2'b11);
    assign is_fp_csr    = (csr_addr == CSR_FFLAGS) || (csr_addr == CSR_FRM) || (csr_addr == CSR_FCSR);

    always_comb begin
        csr_rdata = 32'd0;
        known_csr = 1'b1;

        case (csr_addr)
            CSR_FFLAGS:        csr_rdata = {27'd0, fflags_r};
            CSR_FRM:           csr_rdata = {29'd0, frm_r};
            CSR_FCSR:          csr_rdata = {24'd0, frm_r, fflags_r};
            CSR_MSTATUS:       csr_rdata = mstatus_val;
            CSR_MISA:          csr_rdata = misa_val;
            CSR_MIE:           csr_rdata = mie_r;
            CSR_MTVEC:         csr_rdata = mtvec_r;
            CSR_MCOUNTEREN:    csr_rdata = 32'd0;
            CSR_MENVCFG:       csr_rdata = 32'd0;
            CSR_MSTATUSH:      csr_rdata = 32'd0;
            CSR_MENVCFGH:      csr_rdata = 32'd0;
            CSR_MCOUNTINHIBIT: csr_rdata = {29'd0, mcountinhibit_r[2], 1'b0, mcountinhibit_r[0]};
            CSR_MSCRATCH:      csr_rdata = mscratch_r;
            CSR_MEPC:          csr_rdata = mepc_r;
            CSR_MCAUSE:        csr_rdata = mcause_r;
            CSR_MTVAL:         csr_rdata = mtval_r;
            CSR_MIP:           csr_rdata = mip_val;
            CSR_MWBERR:        csr_rdata = mwberr_r;
            CSR_MCYCLE,
            CSR_CYCLE:         csr_rdata = mcycle_lo_r;
            CSR_MINSTRET,
            CSR_INSTRET:       csr_rdata = minstret_lo_r;
            CSR_MCYCLEH,
            CSR_CYCLEH:        csr_rdata = mcycle_hi_r;
            CSR_MINSTRETH,
            CSR_INSTRETH:      csr_rdata = REGISTERED_WRITE ? minstret_hi_r
                                                            : (minstret_hi_r + {31'd0, minstret_carry_r});
            CSR_MVENDORID:     csr_rdata = 32'd0;
            CSR_MARCHID:       csr_rdata = 32'd0;
            CSR_MIMPID:        csr_rdata = 32'd0;
            CSR_MHARTID:       csr_rdata = HART_ID;
            CSR_MCONFIGPTR:    csr_rdata = 32'd0;
            default: begin
                known_csr = 1'b0;
                csr_rdata = 32'd0;
            end
        endcase
    end

    assign csr_illegal = csr_valid && (!known_csr || (is_csr_write && is_read_only) || (is_fp_csr && fs_off));

    // Next CSR write value
    logic [31:0] new_val;
    always_comb begin
        case (csr_op)
            SYS_CSRRW, SYS_CSRRWI: begin
                new_val = csr_wdata;
            end

            SYS_CSRRS, SYS_CSRRSI: begin
                new_val = csr_rdata | csr_wdata;
            end

            SYS_CSRRC, SYS_CSRRCI: begin
                new_val = csr_rdata & ~csr_wdata;
            end

            default: begin
                new_val = csr_rdata;
            end
        endcase
    end

    logic        do_write;
    logic        eff_wr;
    logic [11:0] eff_addr;
    logic [31:0] eff_val;

    assign do_write = csr_valid && !csr_illegal && is_csr_write;
    assign eff_wr   = REGISTERED_WRITE ? wr_en_r   : do_write;
    assign eff_addr = REGISTERED_WRITE ? wr_addr_r : csr_addr;
    assign eff_val  = REGISTERED_WRITE ? wr_val_r  : new_val;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mstatus_mie      <= 1'b0;
            mstatus_mpie     <= 1'b0;
            mstatus_fs       <= 2'b00; // RISC-V reset: FS=Off; boot ROM & runner enable FS
            mie_r            <= 32'd0;
            mtvec_r          <= 32'd0;
            mscratch_r       <= 32'd0;
            mepc_r           <= 32'd0;
            mcause_r         <= 32'd0;
            mtval_r          <= 32'd0;
            mcountinhibit_r  <= 3'd0;
            mcycle_lo_r      <= 32'd0;
            mcycle_hi_r      <= 32'd0;
            mcycle_lo_max_r  <= 1'b0;
            minstret_lo_r    <= 32'd0;
            minstret_hi_r    <= 32'd0;
            minstret_carry_r <= 1'b0;
            fflags_r         <= 5'd0;
            frm_r            <= 3'd0;
            mwberr_r         <= 32'd0;
            soft_irq_r       <= 1'b0;
            timer_irq_r      <= 1'b0;
            external_irq_r   <= 1'b0;
            wfi_wake_r       <= 1'b0;
            irq_pending_r    <= 1'b0;
            irq_cause_r      <= 32'd0;
            irq_tval_r       <= 32'd0;
            wr_en_r          <= 1'b0;
            wr_addr_r        <= 12'd0;
            wr_val_r         <= 32'd0;
        end
        else begin
            soft_irq_r     <= soft_irq;
            timer_irq_r    <= timer_irq;
            external_irq_r <= external_irq;

            wfi_wake_r     <= wfi_wake_c && !(eff_wr && (eff_addr == CSR_MIE || eff_addr == CSR_MWBERR));
            irq_pending_r  <= irq_pending_c && !trap_take &&
                              !(eff_wr && (eff_addr == CSR_MSTATUS || eff_addr == CSR_MIE || eff_addr == CSR_MWBERR));
            irq_cause_r    <= irq_cause_c;
            irq_tval_r     <= irq_tval_c;

            wr_en_r   <= do_write;
            wr_addr_r <= csr_addr;
            wr_val_r  <= new_val;

            // Split 32-bit + 32-bit mcycle counter with pre-detected wrap flag (0-adder csr_rdata!)
            if (!mcountinhibit_r[0] && !(eff_wr && (eff_addr == CSR_MCYCLE || eff_addr == CSR_MCYCLEH))) begin
                mcycle_lo_r     <= mcycle_lo_r + 32'd1;
                mcycle_lo_max_r <= (mcycle_lo_r == 32'hffff_fffe);
                if (mcycle_lo_max_r) begin
                    mcycle_hi_r <= mcycle_hi_r + 32'd1;
                end
            end

            minstret_carry_r <= 1'b0;
            if (minstret_carry_r) begin
                minstret_hi_r <= minstret_hi_r + 32'd1;
            end
            if (!mcountinhibit_r[2] && (retire_count != 3'd0) &&
                !(eff_wr && (eff_addr == CSR_MINSTRET || eff_addr == CSR_MINSTRETH))) begin
                logic [32:0] ir_next;
                ir_next          = {1'b0, minstret_lo_r} + {30'd0, retire_count};
                minstret_lo_r    <= ir_next[31:0];
                minstret_carry_r <= ir_next[32];
            end

            // FP dirty and fflags accumulation from retiring FP instructions
            if (fp_dirty_set) begin
                mstatus_fs <= 2'b11;
            end
            if (fflags_we && (fflags_set != 5'd0)) begin
                fflags_r   <= fflags_r | fflags_set;
                mstatus_fs <= 2'b11;
            end

            // Lost write-back capture
            if (wb_err_pulse) begin
                if (mwberr_r[0]) begin
                    mwberr_r <= {wb_err_line[31:2], 1'b1, 1'b1};
                end
                else begin
                    mwberr_r <= {wb_err_line[31:2], 1'b0, 1'b1};
                end
            end

            // Explicit CSR write (non-trapping; from 0-level FFs when REGISTERED_WRITE=1)
            if (eff_wr) begin
                case (eff_addr)
                    CSR_FFLAGS: begin
                        fflags_r   <= eff_val[4:0];
                        mstatus_fs <= 2'b11;
                    end

                    CSR_FRM: begin
                        frm_r      <= eff_val[2:0];
                        mstatus_fs <= 2'b11;
                    end

                    CSR_FCSR: begin
                        fflags_r   <= eff_val[4:0];
                        frm_r      <= eff_val[7:5];
                        mstatus_fs <= 2'b11;
                    end

                    CSR_MSTATUS: begin
                        mstatus_mie  <= eff_val[3];
                        mstatus_mpie <= eff_val[7];
                        mstatus_fs   <= eff_val[14:13];
                    end

                    CSR_MIE: begin
                        // Only bits 3 (MSIE), 7 (MTIE), 11 (MEIE), 16 (WBERR) are writable
                        mie_r <= eff_val & 32'h0001_0888;
                    end

                    CSR_MTVEC: begin
                        // Direct mode only: bits [1:0] hardwired 0
                        mtvec_r <= {eff_val[31:2], 2'b00};
                    end

                    CSR_MCOUNTINHIBIT: begin
                        mcountinhibit_r <= {eff_val[2], 1'b0, eff_val[0]};
                    end

                    CSR_MSCRATCH: begin
                        mscratch_r <= eff_val;
                    end

                    CSR_MEPC: begin
                        // C extension: bit 0 hardwired 0, bit 1 preserved
                        mepc_r <= {eff_val[31:1], 1'b0};
                    end

                    CSR_MCAUSE: begin
                        mcause_r <= eff_val;
                    end

                    CSR_MTVAL: begin
                        mtval_r <= eff_val;
                    end

                    CSR_MWBERR: begin
                        // Allow clearing VALID/OVERFLOW (preserving concurrent pulse if any)
                        if (!wb_err_pulse) begin
                            mwberr_r <= eff_val;
                        end
                    end

                    CSR_MCYCLE: begin
                        mcycle_lo_r     <= eff_val;
                        mcycle_lo_max_r <= (eff_val == 32'hffff_ffff);
                    end

                    CSR_MCYCLEH: begin
                        mcycle_hi_r <= eff_val;
                    end

                    CSR_MINSTRET: begin
                        minstret_lo_r    <= eff_val;
                        minstret_carry_r <= 1'b0;
                    end

                    CSR_MINSTRETH: begin
                        minstret_hi_r    <= eff_val;
                        minstret_carry_r <= 1'b0;
                    end

                    default: begin
                    end
                endcase
            end

            // Trap entry / MRET have highest priority on trap CSRs
            if (trap_take) begin
                mepc_r       <= {trap_pc[31:1], 1'b0};
                mcause_r     <= trap_cause;
                mtval_r      <= trap_val;
                mstatus_mpie <= mstatus_mie;
                mstatus_mie  <= 1'b0;
            end
            else if (mret_take) begin
                mstatus_mie  <= mstatus_mpie;
                mstatus_mpie <= 1'b1;
            end
        end
    end
endmodule
