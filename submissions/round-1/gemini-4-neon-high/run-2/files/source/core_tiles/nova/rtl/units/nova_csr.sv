`ifndef NOVA_CSR_SV
`define NOVA_CSR_SV
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "core_uarch_pkg.vh"
`include "nova_pkg.vh"

// Machine and floating-point CSR file for Nova cores.
// Supports multi-retire minstret increments, mstatus.FS/SD tracking,
// fflags accumulation from committed FP ops, MWBERR writeback-error recording,
// and exact trap/MRET/software-write priority.
module nova_csr #(
    parameter logic [31:0] HART_ID = 32'd0,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS
) (
    input  logic                  clk,
    input  logic                  n_rst,

    // Read port (combinational)
    input  riscv_pkg::csridx_t    read_addr,
    output riscv_pkg::word_t      read_data,

    // Software CSR write (at commit)
    input  logic                  write_en,
    input  riscv_pkg::csridx_t    write_addr,
    input  riscv_pkg::word_t      write_data,

    // Committed FP state updates (independent of CSR write)
    input  logic                  fp_dirty_set,
    input  logic                  fflags_we,
    input  logic [4:0]            fflags_in,

    // Trap and MRET updates (at commit)
    input  logic                  trap_enter,
    input  riscv_pkg::word_t      trap_pc,
    input  riscv_pkg::word_t      trap_cause,
    input  riscv_pkg::word_t      trap_val,
    input  logic                  mret_enter,

    // Retirement count for minstret (0..ISSUE_LANES)
    input  logic [2:0]            retire_count,

    // Synchronous interrupt levels
    input  logic                  soft_irq,
    input  logic                  timer_irq,
    input  logic                  external_irq,

    // D-cache writeback error pulse
    input  logic                  wb_err_pulse,
    input  riscv_pkg::word_t      wb_err_line,

    // Exposed live machine state
    output riscv_pkg::word_t      mstatus_out,
    output riscv_pkg::word_t      mie_out,
    output riscv_pkg::word_t      mip_out,
    output riscv_pkg::word_t      mtvec_out,
    output riscv_pkg::word_t      mepc_out,
    output logic [2:0]            frm_out,
    output logic [1:0]            fs_out,
    output logic                  irq_pending_global,
    output logic                  irq_pending_any,
    output riscv_pkg::word_t      irq_cause
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;
    import trap_causes_pkg::*;

    localparam word_t MISA = {2'b01, 4'b0, EXTENSIONS};

    word_t       mstatus;
    word_t       mie;
    word_t       mtvec;
    word_t       mscratch;
    word_t       mepc;
    word_t       mcause;
    word_t       mtval;
    word_t       mwberr;
    logic [2:0]  frm;
    logic [4:0]  fflags;
    logic [63:0] mcycle;
    logic [63:0] minstret;
    logic        soft_irq_r;
    logic        timer_irq_r;
    logic        external_irq_r;

    word_t mip;
    assign mip = (word_t'(soft_irq_r) << MIP_MSIP_BIT) |
                 (word_t'(timer_irq_r) << MIP_MTIP_BIT) |
                 (word_t'(external_irq_r) << MIP_MEIP_BIT) |
                 (word_t'(mwberr[0]) << MIP_WBEIP_BIT);

    assign mstatus_out = mstatus;
    assign mie_out     = mie;
    assign mip_out     = mip;
    assign mtvec_out   = mtvec;
    assign mepc_out    = mepc;
    assign frm_out     = frm;
    assign fs_out      = mstatus[MSTATUS_FS_MSB:MSTATUS_FS_LSB];

    // Interrupt priority: lost writeback (16) > external (11) > software (3) > timer (7).
    word_t active_irqs;
    assign active_irqs = mie & mip & MIE_MACHINE_MASK;
    assign irq_pending_any = |active_irqs;
    assign irq_pending_global = mstatus[MSTATUS_MIE_BIT] && irq_pending_any;

    always_comb begin
        if (active_irqs[MIP_WBEIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_WRITEBACK_ERROR;
        end
        else if (active_irqs[MIP_MEIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_EXTERNAL;
        end
        else if (active_irqs[MIP_MSIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_SOFTWARE;
        end
        else begin
            irq_cause = INTERRUPT_BIT | IRQ_TIMER;
        end
    end

    // Combinational CSR read mux.
    always_comb begin
        read_data = 32'd0;
        case (read_addr)
            CSR_FFLAGS: begin
                read_data = {27'd0, fflags};
            end

            CSR_FRM: begin
                read_data = {29'd0, frm};
            end

            CSR_FCSR: begin
                read_data = {24'd0, frm, fflags};
            end

            CSR_MSTATUS: begin
                read_data = mstatus;
            end

            CSR_MISA: begin
                read_data = MISA;
            end

            CSR_MIE: begin
                read_data = mie;
            end

            CSR_MTVEC: begin
                read_data = mtvec;
            end

            CSR_MSCRATCH: begin
                read_data = mscratch;
            end

            CSR_MEPC: begin
                read_data = mepc;
            end

            CSR_MCAUSE: begin
                read_data = mcause;
            end

            CSR_MTVAL: begin
                read_data = mtval;
            end

            CSR_MIP: begin
                read_data = mip;
            end

            CSR_MHARTID: begin
                read_data = HART_ID;
            end

            CSR_MWBERR: begin
                read_data = mwberr;
            end

            CSR_MCYCLE, 12'hC00: begin
                read_data = mcycle[31:0];
            end

            CSR_MCYCLEH, 12'hC80: begin
                read_data = mcycle[63:32];
            end

            CSR_MINSTRET, 12'hC02: begin
                read_data = minstret[31:0];
            end

            CSR_MINSTRETH, 12'hC82: begin
                read_data = minstret[63:32];
            end

            default: begin
                read_data = 32'd0;
            end
        endcase
    end

    // State update on rising clk.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mstatus        <= MSTATUS_MPP_MASK;
            mie            <= 32'd0;
            mtvec          <= 32'd0;
            mscratch       <= 32'd0;
            mepc           <= 32'd0;
            mcause         <= 32'd0;
            mtval          <= 32'd0;
            mwberr         <= 32'd0;
            frm            <= 3'd0;
            fflags         <= 5'd0;
            mcycle         <= 64'd0;
            minstret       <= 64'd0;
            soft_irq_r     <= 1'b0;
            timer_irq_r    <= 1'b0;
            external_irq_r <= 1'b0;
        end
        else begin
            word_t next_mstatus;
            word_t next_mwberr;
            logic  writes_mcycle;
            logic  writes_minstret;

            soft_irq_r     <= soft_irq;
            timer_irq_r    <= timer_irq;
            external_irq_r <= external_irq;

            next_mstatus = mstatus;
            next_mwberr  = mwberr;

            writes_mcycle   = write_en && (write_addr == CSR_MCYCLE || write_addr == CSR_MCYCLEH);
            writes_minstret = write_en && (write_addr == CSR_MINSTRET || write_addr == CSR_MINSTRETH);

            // Software CSR writes
            if (write_en) begin
                case (write_addr)
                    CSR_MSTATUS: begin
                        next_mstatus = csr_apply_write(CSR_MSTATUS, mstatus, write_data);
                    end

                    CSR_MIE: begin
                        mie <= csr_apply_write(CSR_MIE, mie, write_data);
                    end

                    CSR_MTVEC: begin
                        mtvec <= csr_apply_write(CSR_MTVEC, mtvec, write_data);
                    end

                    CSR_MSCRATCH: begin
                        mscratch <= write_data;
                    end

                    CSR_MEPC: begin
                        mepc <= csr_apply_write(CSR_MEPC, mepc, write_data);
                    end

                    CSR_MCAUSE: begin
                        mcause <= write_data;
                    end

                    CSR_MTVAL: begin
                        mtval <= write_data;
                    end

                    CSR_MWBERR: begin
                        next_mwberr = csr_apply_write(CSR_MWBERR, mwberr, write_data);
                    end

                    CSR_FFLAGS: begin
                        fflags <= write_data[4:0];
                        next_mstatus[MSTATUS_FS_MSB:MSTATUS_FS_LSB] = 2'b11;
                        next_mstatus[MSTATUS_SD_BIT] = 1'b1;
                    end

                    CSR_FRM: begin
                        frm <= write_data[2:0];
                        next_mstatus[MSTATUS_FS_MSB:MSTATUS_FS_LSB] = 2'b11;
                        next_mstatus[MSTATUS_SD_BIT] = 1'b1;
                    end

                    CSR_FCSR: begin
                        fflags <= write_data[4:0];
                        frm    <= write_data[7:5];
                        next_mstatus[MSTATUS_FS_MSB:MSTATUS_FS_LSB] = 2'b11;
                        next_mstatus[MSTATUS_SD_BIT] = 1'b1;
                    end

                    CSR_MCYCLE: begin
                        mcycle[31:0] <= write_data;
                    end

                    CSR_MCYCLEH: begin
                        mcycle[63:32] <= write_data;
                    end

                    CSR_MINSTRET: begin
                        minstret[31:0] <= write_data;
                    end

                    CSR_MINSTRETH: begin
                        minstret[63:32] <= write_data;
                    end

                    default: begin
                    end
                endcase
            end

            // FP instruction commit updates fflags and marks mstatus.FS dirty.
            if (fflags_we) begin
                fflags <= fflags | fflags_in;
            end
            if (fp_dirty_set) begin
                next_mstatus[MSTATUS_FS_MSB:MSTATUS_FS_LSB] = 2'b11;
                next_mstatus[MSTATUS_SD_BIT] = 1'b1;
            end

            // Hardware writeback error recording overrides software clear on same edge.
            if (wb_err_pulse) begin
                if (next_mwberr[0]) begin
                    next_mwberr[1] = 1'b1;
                end
                else begin
                    next_mwberr = {wb_err_line[31:2], 1'b0, 1'b1};
                end
            end
            mwberr <= next_mwberr;

            // Counter increments when not explicitly overwritten.
            if (!writes_mcycle) begin
                mcycle <= mcycle + 64'd1;
            end
            if (!writes_minstret) begin
                minstret <= minstret + {61'd0, retire_count};
            end

            // Trap entry and MRET.
            if (trap_enter) begin
                mepc   <= {trap_pc[31:PC_ZERO_BITS], PC_ZERO_BITS'(0)};
                mcause <= trap_cause;
                mtval  <= trap_val;
                next_mstatus[MSTATUS_MPIE_BIT] = next_mstatus[MSTATUS_MIE_BIT];
                next_mstatus[MSTATUS_MIE_BIT]  = 1'b0;
                next_mstatus[MSTATUS_MPP_MSB:MSTATUS_MPP_LSB] = 2'b11;
            end
            else if (mret_enter) begin
                next_mstatus[MSTATUS_MIE_BIT]  = next_mstatus[MSTATUS_MPIE_BIT];
                next_mstatus[MSTATUS_MPIE_BIT] = 1'b1;
                next_mstatus[MSTATUS_MPP_MSB:MSTATUS_MPP_LSB] = 2'b11;
            end

            mstatus <= next_mstatus;
        end
    end
endmodule
`endif
