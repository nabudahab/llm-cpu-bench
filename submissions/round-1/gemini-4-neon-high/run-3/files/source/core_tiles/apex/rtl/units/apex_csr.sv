`ifndef APEX_CSR_SV
`define APEX_CSR_SV
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "core_uarch_pkg.vh"

// Machine-mode + Floating-Point CSR file for Apex.
// Implements mstatus (MIE/MPIE/MPP/FS/SD), misa, mie, mtvec (direct+vectored),
// mscratch, mepc, mcause, mtval, mip, mcycle(h), minstret(h), mcountinhibit,
// fflags, frm, fcsr, mwberr and read-only machine/counter aliases.
module apex_csr #(
    parameter logic [31:0] HART_ID = 32'd0
) (
    input  logic        clk,
    input  logic        n_rst,
    // Synchronous interrupt inputs
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,
    // Writeback error event from D-cache
    input  logic        mwberr_event,
    input  logic [31:0] mwberr_addr,
    // CSR instruction access (guaranteed serialized when scoreboard is empty)
    input  logic [11:0] csr_addr,
    input  logic        csr_we,
    input  logic [31:0] csr_wdata,
    output logic [31:0] csr_rdata,
    // Floating-point state updates from retiring/completing FP instructions
    input  logic        fp_dirty_set,
    input  logic        fp_flags_we,
    input  logic [4:0]  fp_flags_or,
    // Trap entry & MRET
    input  logic        trap_enter,
    input  logic [31:0] trap_pc,
    input  logic [31:0] trap_cause,
    input  logic [31:0] trap_val,
    input  logic        mret_exec,
    // Instruction retirement count (0, 1 or 2 per cycle)
    input  logic [1:0]  retire_count,
    // Exposed state for core control
    output logic [1:0]  mstatus_fs,
    output logic        mstatus_mie,
    output logic [2:0]  fcsr_frm,
    output logic [31:0] mtvec_target,
    output logic [31:0] mepc_out,
    output logic        irq_pending,
    output logic [31:0] irq_cause,
    output logic        wfi_wake,
    output logic        mie_is_zero
);
    import core_uarch_pkg::*;
    import trap_causes_pkg::*;

    logic        mie_r;
    logic        mpie_r;
    logic [1:0]  fs_r;
    logic [31:0] mie_reg;
    logic [31:0] mtvec_r;
    logic [31:0] mscratch_r;
    logic [31:0] mepc_r;
    logic [31:0] mcause_r;
    logic [31:0] mtval_r;
    logic [31:0] mwberr_r;
    logic [2:0]  frm_r;
    logic [4:0]  fflags_r;
    logic [31:0] mcycle_lo_r;
    logic [31:0] mcycle_hi_r;
    logic [31:0] minstret_lo_r;
    logic [31:0] minstret_hi_r;
    logic [1:0]  retire_count_r;
    logic        fp_dirty_set_r;
    logic        fp_flags_we_r;
    logic [4:0]  fp_flags_or_r;
    logic        inhibit_cy_r;
    logic        inhibit_ir_r;
    logic        irq_active_r;
    logic [31:0] irq_cause_r;
    logic [31:0] irq_cause_comb;

    logic [4:0]  fflags_eff;
    logic [1:0]  fs_eff;
    logic [31:0] mstatus_val;
    logic [31:0] mip_val;
    logic [31:0] active_irqs;

    // Effective FP flags/status reflect the 1-cycle pipelined FP updates so
    // back-to-back CSR reads observe exact state without lengthenings EX->CSR.
    assign fflags_eff = fflags_r | (fp_flags_we_r ? fp_flags_or_r : 5'd0);
    assign fs_eff     = (fp_dirty_set_r || (fp_flags_we_r && (fp_flags_or_r != 5'd0))) ? 2'b11 : fs_r;

    // MSTATUS layout: SD[31]=(FS==11), FS[14:13], MPP[12:11]=2'b11, MPIE[7], MIE[3].
    assign mstatus_val = {
        (fs_eff == 2'b11), // [31] SD
        16'd0,             // [30:15]
        fs_eff,            // [14:13] FS
        2'b11,             // [12:11] MPP (M-mode only)
        3'd0,              // [10:8]
        mpie_r,            // [7] MPIE
        3'd0,              // [6:4]
        mie_r,             // [3] MIE
        3'd0               // [2:0]
    };

    assign mip_val = {
        15'd0,
        mwberr_r[0],     // [16] WBEIP
        4'd0,
        external_irq,    // [11] MEIP
        3'd0,
        timer_irq,       // [7] MTIP
        3'd0,
        soft_irq,        // [3] MSIP
        3'd0
    };

    assign active_irqs = mip_val & mie_reg;
    // Register active_irqs and irq_cause inside the tile to sever cross-chip
    // interrupt_crossing routes from irq_take -> trap_enter -> scoreboard.
    assign wfi_wake    = irq_active_r;
    assign irq_pending = mie_r && irq_active_r;
    assign irq_cause   = irq_cause_r;
    assign mie_is_zero = (mie_reg == 32'd0);

    // Priority: writeback error (16) > external (11) > software (3) > timer (7).
    always_comb begin
        irq_cause_comb = INTERRUPT_BIT | IRQ_TIMER;
        if (active_irqs[16]) begin
            irq_cause_comb = INTERRUPT_BIT | IRQ_WRITEBACK_ERROR;
        end
        else if (active_irqs[11]) begin
            irq_cause_comb = INTERRUPT_BIT | IRQ_EXTERNAL;
        end
        else if (active_irqs[3]) begin
            irq_cause_comb = INTERRUPT_BIT | IRQ_SOFTWARE;
        end
        else if (active_irqs[7]) begin
            irq_cause_comb = INTERRUPT_BIT | IRQ_TIMER;
        end
    end

    // Direct or vectored mtvec target for trap_enter.
    assign mtvec_target = (mtvec_r[1:0] == 2'b01 && trap_cause[31])
                        ? ({mtvec_r[31:2], 2'b00} + {trap_cause[29:0], 2'b00})
                        : {mtvec_r[31:2], 2'b00};
    assign mepc_out    = mepc_r;
    assign mstatus_fs  = fs_eff;
    assign mstatus_mie = mie_r;
    assign fcsr_frm    = frm_r;

    // Read multiplexer.
    always_comb begin
        csr_rdata = 32'd0;
        case (csr_addr)
            12'h001: csr_rdata = {27'd0, fflags_eff};
            12'h002: csr_rdata = {29'd0, frm_r};
            12'h003: csr_rdata = {24'd0, frm_r, fflags_eff};
            12'h300: csr_rdata = mstatus_val;
            12'h301: csr_rdata = {2'b01, 4'd0, ISA_EXTENSIONS};
            12'h304: csr_rdata = mie_reg;
            12'h305: csr_rdata = mtvec_r;
            12'h320: csr_rdata = {29'd0, inhibit_ir_r, 1'b0, inhibit_cy_r};
            12'h340: csr_rdata = mscratch_r;
            12'h341: csr_rdata = mepc_r;
            12'h342: csr_rdata = mcause_r;
            12'h343: csr_rdata = mtval_r;
            12'h344: csr_rdata = mip_val;
            12'h7C0: csr_rdata = mwberr_r;
            12'hB00, 12'hC00: csr_rdata = mcycle_lo_r;
            12'hB80, 12'hC80: csr_rdata = mcycle_hi_r;
            12'hB02, 12'hC02: csr_rdata = minstret_lo_r;
            12'hB82, 12'hC82: csr_rdata = minstret_hi_r;
            12'hF14: csr_rdata = HART_ID;
            default: csr_rdata = 32'd0;
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mie_r        <= 1'b0;
            mpie_r       <= 1'b0;
            fs_r         <= 2'b00;
            mie_reg      <= 32'd0;
            mtvec_r      <= 32'd0;
            mscratch_r   <= 32'd0;
            mepc_r       <= 32'd0;
            mcause_r     <= 32'd0;
            mtval_r      <= 32'd0;
            mwberr_r     <= 32'd0;
            frm_r        <= 3'd0;
            fflags_r     <= 5'd0;
            mcycle_lo_r    <= 32'd0;
            mcycle_hi_r    <= 32'd0;
            minstret_lo_r  <= 32'd0;
            minstret_hi_r  <= 32'd0;
            retire_count_r <= 2'd0;
            fp_dirty_set_r <= 1'b0;
            fp_flags_we_r  <= 1'b0;
            fp_flags_or_r  <= 5'd0;
            inhibit_cy_r   <= 1'b0;
            inhibit_ir_r   <= 1'b0;
            irq_active_r   <= 1'b0;
            irq_cause_r    <= INTERRUPT_BIT | IRQ_TIMER;
        end
        else begin
            irq_active_r <= |active_irqs;
            irq_cause_r  <= irq_cause_comb;
            // Pipeline retire_count by 1 cycle off the 64-bit minstret adder
            // (suppress on explicit minstret/minstreth write so csrw is exact).
            retire_count_r <= (inhibit_ir_r || (csr_we && (csr_addr == 12'hB02 || csr_addr == 12'hB82)))
                            ? 2'd0 : retire_count;

            // Pipeline FP dirty/flag updates by 1 cycle off EX->CSR critical path.
            fp_dirty_set_r <= fp_dirty_set;
            fp_flags_we_r  <= fp_flags_we;
            fp_flags_or_r  <= fp_flags_or;

            // Default counter increments split into 32-bit halves (zero lo->hi carry chain).
            if (!inhibit_cy_r) begin
                mcycle_lo_r <= mcycle_lo_r + 32'd1;
                if (mcycle_lo_r == 32'hFFFF_FFFF) begin
                    mcycle_hi_r <= mcycle_hi_r + 32'd1;
                end
            end
            if (retire_count_r != 2'd0) begin
                minstret_lo_r <= minstret_lo_r + {30'd0, retire_count_r};
                if ((minstret_lo_r[31:1] == 31'h7FFF_FFFF) &&
                        (({1'b0, minstret_lo_r[0]} + retire_count_r) >= 2'd2)) begin
                    minstret_hi_r <= minstret_hi_r + 32'd1;
                end
            end

            // FP dirty bit & exception flag accumulation (explicit csr_we below wins).
            if (fp_dirty_set_r) begin
                fs_r <= 2'b11;
            end
            if (fp_flags_we_r && (fp_flags_or_r != 5'd0)) begin
                fflags_r <= fflags_r | fp_flags_or_r;
                fs_r     <= 2'b11;
            end

            // D-cache writeback error capture (sticky until W1C).
            if (mwberr_event) begin
                if (!mwberr_r[0]) begin
                    mwberr_r <= {mwberr_addr[31:2], 1'b0, 1'b1};
                end
                else begin
                    mwberr_r[1] <= 1'b1; // overflow
                end
            end

            if (trap_enter) begin
                mpie_r   <= mie_r;
                mie_r    <= 1'b0;
                mepc_r   <= {trap_pc[31:1], 1'b0};
                mcause_r <= trap_cause;
                mtval_r  <= trap_val;
            end
            else if (mret_exec) begin
                mie_r  <= mpie_r;
                mpie_r <= 1'b1;
            end
            else if (csr_we) begin
                case (csr_addr)
                    12'h001: begin
                        fflags_r <= csr_wdata[4:0];
                        fs_r     <= 2'b11;
                    end
                    12'h002: begin
                        frm_r <= csr_wdata[2:0];
                        fs_r  <= 2'b11;
                    end
                    12'h003: begin
                        fflags_r <= csr_wdata[4:0];
                        frm_r    <= csr_wdata[7:5];
                        fs_r     <= 2'b11;
                    end
                    12'h300: begin
                        mie_r  <= csr_wdata[3];
                        mpie_r <= csr_wdata[7];
                        fs_r   <= csr_wdata[14:13];
                    end
                    12'h304: begin
                        mie_reg <= csr_wdata & 32'h0001_0888; // WBEIE, MEIE, MTIE, MSIE
                    end
                    12'h305: begin
                        // Support direct (00) and vectored (01); reserved modes clamp to 00.
                        mtvec_r <= {csr_wdata[31:2], 1'b0, (csr_wdata[1:0] == 2'b01)};
                    end
                    12'h320: begin
                        inhibit_cy_r <= csr_wdata[0];
                        inhibit_ir_r <= csr_wdata[2];
                    end
                    12'h340: begin
                        mscratch_r <= csr_wdata;
                    end
                    12'h341: begin
                        mepc_r <= {csr_wdata[31:1], 1'b0};
                    end
                    12'h342: begin
                        mcause_r <= csr_wdata;
                    end
                    12'h343: begin
                        mtval_r <= csr_wdata;
                    end
                    12'h7C0: begin
                        if (csr_wdata[0]) begin
                            mwberr_r <= 32'd0;
                        end
                    end
                    12'hB00: begin
                        mcycle_lo_r <= csr_wdata;
                    end
                    12'hB80: begin
                        mcycle_hi_r <= csr_wdata;
                    end
                    12'hB02: begin
                        minstret_lo_r <= csr_wdata;
                    end
                    12'hB82: begin
                        minstret_hi_r <= csr_wdata;
                    end
                    default: begin
                    end
                endcase
            end
        end
    end
endmodule
`endif
