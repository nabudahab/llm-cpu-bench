`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Machine-mode and floating-point CSR file for Vortex.
// Implements MSTATUS (MIE, MPIE, MPP=3, FS, SD), MISA, MIE, MTVEC, MSCRATCH,
// MEPC, MCAUSE, MTVAL, MIP, MCYCLE/H, MINSTRET/H, MHARTID, MWBERR, and
// FCSR/FRM/FFLAGS. Supports 0, 1 or 2 instructions retiring per cycle.
module vortex_csr #(
    parameter logic [31:0] HART_ID = 32'd0
) (
    input  logic             clk,
    input  logic             n_rst,
    input  logic             csr_read_en,
    input  riscv_pkg::csridx_t csr_addr,
    output riscv_pkg::word_t csr_rdata,
    input  logic             csr_write_en,
    input  riscv_pkg::word_t csr_wdata,
    input  logic [1:0]       retired_count,
    input  logic             trap_enter,
    input  riscv_pkg::word_t trap_pc,
    input  riscv_pkg::word_t trap_cause,
    input  riscv_pkg::word_t trap_val,
    input  logic             mret_exec,
    input  logic             fp_dirty_set,
    input  logic             fflags_we,
    input  logic [4:0]       fflags_set,
    input  logic             soft_irq,
    input  logic             timer_irq,
    input  logic             external_irq,
    input  logic             wb_error,
    input  riscv_pkg::word_t wb_error_line,
    output logic             irq_pending,
    output logic             wfi_wake,
    output logic [31:0]      irq_cause,
    output riscv_pkg::word_t mtvec_out,
    output riscv_pkg::word_t mepc_out,
    output logic [1:0]       mstatus_fs,
    output logic [2:0]       frm_out,
    output logic             mie_nonzero
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    localparam word_t MISA_VAL = {2'b01, 4'b0, ISA_EXTENSIONS};

    logic        mstatus_mie;
    logic        mstatus_mpie;
    logic [1:0]  fs_r;
    word_t       mie_r;
    word_t       mtvec_r;
    word_t       mscratch_r;
    word_t       mepc_r;
    word_t       mcause_r;
    word_t       mtval_r;
    word_t       mwberr_r;
    word_t       mcycle_lo;
    word_t       mcycle_hi;
    word_t       minstret_lo;
    word_t       minstret_hi;
    logic [2:0]  frm_r;
    logic [4:0]  fflags_r;
    logic        mip_msip_r;
    logic        mip_mtip_r;
    logic        mip_meip_r;

    word_t mstatus_val;
    word_t mip_val;
    assign mstatus_val = {
        (fs_r == 2'b11), // SD
        16'b0,
        fs_r,            // FS [14:13]
        2'b11,           // MPP [12:11] = M
        3'b0,
        mstatus_mpie,    // MPIE [7]
        3'b0,
        mstatus_mie,     // MIE [3]
        3'b0
    };
    assign mip_val = (word_t'(mwberr_r[0]) << MIP_WBEIP_BIT) |
                     (word_t'(mip_meip_r)  << MIP_MEIP_BIT)  |
                     (word_t'(mip_mtip_r)  << MIP_MTIP_BIT)  |
                     (word_t'(mip_msip_r)  << MIP_MSIP_BIT);

    assign mtvec_out = mtvec_r;
    assign mepc_out = mepc_r;
    assign mstatus_fs = fs_r;
    assign frm_out = frm_r;
    assign mie_nonzero = |(mie_r & MIE_MACHINE_MASK);

    // Interrupt priority: lost write-back (16), external (11), software (3), timer (7).
    word_t enabled_pending;
    assign enabled_pending = mie_r & mip_val & MIE_MACHINE_MASK;
    assign wfi_wake = |enabled_pending;
    assign irq_pending = mstatus_mie && wfi_wake;

    always_comb begin
        irq_cause = 32'h80000007;
        if (enabled_pending[MIP_WBEIP_BIT]) begin
            irq_cause = 32'h80000010;
        end
        else if (enabled_pending[MIP_MEIP_BIT]) begin
            irq_cause = 32'h8000000b;
        end
        else if (enabled_pending[MIP_MSIP_BIT]) begin
            irq_cause = 32'h80000003;
        end
        else begin
            irq_cause = 32'h80000007;
        end
    end

    // Combinational CSR read.
    always_comb begin
        csr_rdata = 32'b0;
        if (csr_read_en) begin
            case (csr_addr)
                CSR_FFLAGS: begin
                    csr_rdata = {27'b0, fflags_r};
                end

                CSR_FRM: begin
                    csr_rdata = {29'b0, frm_r};
                end

                CSR_FCSR: begin
                    csr_rdata = {24'b0, frm_r, fflags_r};
                end

                CSR_MSTATUS: begin
                    csr_rdata = mstatus_val;
                end

                CSR_MISA: begin
                    csr_rdata = MISA_VAL;
                end

                CSR_MIE: begin
                    csr_rdata = mie_r;
                end

                CSR_MTVEC: begin
                    csr_rdata = mtvec_r;
                end

                CSR_MSCRATCH: begin
                    csr_rdata = mscratch_r;
                end

                CSR_MEPC: begin
                    csr_rdata = mepc_r;
                end

                CSR_MCAUSE: begin
                    csr_rdata = mcause_r;
                end

                CSR_MTVAL: begin
                    csr_rdata = mtval_r;
                end

                CSR_MIP: begin
                    csr_rdata = mip_val;
                end

                CSR_MWBERR: begin
                    csr_rdata = mwberr_r;
                end

                CSR_MHARTID: begin
                    csr_rdata = HART_ID;
                end

                CSR_MCYCLE, 12'hC00: begin
                    csr_rdata = mcycle_lo;
                end

                CSR_MCYCLEH, 12'hC80: begin
                    csr_rdata = mcycle_hi;
                end

                CSR_MINSTRET, 12'hC02: begin
                    csr_rdata = minstret_lo;
                end

                CSR_MINSTRETH, 12'hC82: begin
                    csr_rdata = minstret_hi;
                end

                default: begin
                    csr_rdata = 32'b0;
                end
            endcase
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mstatus_mie <= 1'b0;
            mstatus_mpie <= 1'b0;
            fs_r <= 2'b00;
            mie_r <= 32'b0;
            mtvec_r <= 32'b0;
            mscratch_r <= 32'b0;
            mepc_r <= 32'b0;
            mcause_r <= 32'b0;
            mtval_r <= 32'b0;
            mwberr_r <= 32'b0;
            mcycle_lo <= 32'b0;
            mcycle_hi <= 32'b0;
            minstret_lo <= 32'b0;
            minstret_hi <= 32'b0;
            frm_r <= 3'b000;
            fflags_r <= 5'b00000;
            mip_msip_r <= 1'b0;
            mip_mtip_r <= 1'b0;
            mip_meip_r <= 1'b0;
        end
        else begin
            mip_msip_r <= soft_irq;
            mip_mtip_r <= timer_irq;
            mip_meip_r <= external_irq;

            // Split 32-bit counter increments (no 64-bit carry chain).
            if (!(csr_write_en && (csr_addr == CSR_MCYCLE || csr_addr == CSR_MCYCLEH))) begin
                mcycle_lo <= mcycle_lo + 32'd1;
                if (mcycle_lo == 32'hffff_ffff) begin
                    mcycle_hi <= mcycle_hi + 32'd1;
                end
            end
            if (!(csr_write_en && (csr_addr == CSR_MINSTRET || csr_addr == CSR_MINSTRETH))) begin
                minstret_lo <= minstret_lo + {30'b0, retired_count};
                if ((&minstret_lo[31:1]) && (({1'b0, minstret_lo[0]} + retired_count) >= 2'd2)) begin
                    minstret_hi <= minstret_hi + 32'd1;
                end
            end

            // Hardware FP flag and FS dirty updates.
            if (fflags_we) begin
                fflags_r <= fflags_r | fflags_set;
                if (|fflags_set) begin
                    fs_r <= 2'b11;
                end
            end
            if (fp_dirty_set) begin
                fs_r <= 2'b11;
            end

            // Software CSR writes.
            if (csr_write_en) begin
                case (csr_addr)
                    CSR_FFLAGS: begin
                        fflags_r <= csr_wdata[4:0];
                        fs_r <= 2'b11;
                    end

                    CSR_FRM: begin
                        frm_r <= csr_wdata[2:0];
                        fs_r <= 2'b11;
                    end

                    CSR_FCSR: begin
                        fflags_r <= csr_wdata[4:0];
                        frm_r <= csr_wdata[7:5];
                        fs_r <= 2'b11;
                    end

                    CSR_MSTATUS: begin
                        mstatus_mie <= csr_wdata[MSTATUS_MIE_BIT];
                        mstatus_mpie <= csr_wdata[MSTATUS_MPIE_BIT];
                        fs_r <= csr_wdata[MSTATUS_FS_MSB:MSTATUS_FS_LSB];
                    end

                    CSR_MIE: begin
                        mie_r <= csr_wdata & MIE_MACHINE_MASK;
                    end

                    CSR_MTVEC: begin
                        mtvec_r <= {csr_wdata[31:2], 2'b00};
                    end

                    CSR_MSCRATCH: begin
                        mscratch_r <= csr_wdata;
                    end

                    CSR_MEPC: begin
                        mepc_r <= {csr_wdata[31:2], 2'b00};
                    end

                    CSR_MCAUSE: begin
                        mcause_r <= csr_wdata;
                    end

                    CSR_MTVAL: begin
                        mtval_r <= csr_wdata;
                    end

                    CSR_MWBERR: begin
                        mwberr_r <= {mwberr_r[31:2], mwberr_r[1:0] & csr_wdata[1:0]};
                    end

                    CSR_MCYCLE: begin
                        mcycle_lo <= csr_wdata;
                    end

                    CSR_MCYCLEH: begin
                        mcycle_hi <= csr_wdata;
                    end

                    CSR_MINSTRET: begin
                        minstret_lo <= csr_wdata;
                    end

                    CSR_MINSTRETH: begin
                        minstret_hi <= csr_wdata;
                    end

                    default: begin
                    end
                endcase
            end

            // Write-back error recording (takes precedence over same-cycle clear).
            if (wb_error) begin
                if (mwberr_r[0] && !(csr_write_en && csr_addr == CSR_MWBERR && !csr_wdata[0])) begin
                    mwberr_r[1] <= 1'b1;
                end
                else begin
                    mwberr_r <= {wb_error_line[31:2], 1'b0, 1'b1};
                end
            end

            // Trap entry / MRET state transitions.
            if (trap_enter) begin
                mepc_r <= {trap_pc[31:2], 2'b00};
                mcause_r <= trap_cause;
                mtval_r <= trap_val;
                mstatus_mpie <= mstatus_mie;
                mstatus_mie <= 1'b0;
            end
            else if (mret_exec) begin
                mstatus_mie <= mstatus_mpie;
                mstatus_mpie <= 1'b1;
            end
        end
    end
endmodule
