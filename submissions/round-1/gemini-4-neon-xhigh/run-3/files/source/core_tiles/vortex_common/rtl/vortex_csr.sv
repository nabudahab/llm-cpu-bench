`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "vortex_pkg.vh"

// Machine-mode CSR file for Vortex cores with RV32IMAFDCB + Zicsr + Zifencei +
// Zba/Zbb/Zbc/Zbs/Zbkb/Zicond/Zfa/Zcb/Zihintpause.
// Supports mstatus (MIE, MPIE, MPP=11, FS, SD), misa, mie, mtvec, mscratch,
// mepc, mcause, mtval, mip, fflags/frm/fcsr, mcycle/mcycleh, minstret/minstreth,
// cycle/cycleh, instret/instreth, mhartid, mwberr, and zero-read standard CSRs.
module vortex_csr #(
    parameter logic [31:0] HART_ID = 32'd0,
    parameter logic [25:0] EXTENSIONS = 26'h000112d // I, M, A, F, D, C, B
) (
    input  logic        clk,
    input  logic        n_rst,

    // CSR instruction interface (read combinational, write at commit)
    input  logic [11:0] csr_addr,
    input  logic        csr_write_req,
    input  logic [31:0] csr_wdata,
    output logic [31:0] csr_rdata,
    output logic        csr_illegal,

    // FP status updates at commit
    input  logic        fp_dirty_set,
    input  logic        fp_fflags_we,
    input  logic [4:0]  fp_fflags_or,

    // Trap / MRET commit interface
    input  logic        trap_enter,
    input  logic [31:0] trap_pc,
    input  logic [31:0] trap_cause,
    input  logic [31:0] trap_val,
    input  logic        mret_exec,

    // Retirement counter increment (supports 0..3 retired instructions/cycle)
    input  logic [1:0]  retire_count,

    // External interrupt levels and write-back error event
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,
    input  logic        wb_error_pulse,
    input  logic [31:0] wb_error_line,

    // Outputs to core
    output logic [1:0]  mstatus_fs,
    output logic [2:0]  frm_out,
    output logic        mstatus_mie,
    output logic [31:0] mie_out,
    output logic [31:0] mip_out,
    output logic [31:0] mtvec_out,
    output logic [31:0] mepc_out,
    output logic        irq_pending,
    output logic [31:0] irq_cause,
    output logic        wfi_wakeup
);
    import riscv_pkg::*;
    import trap_causes_pkg::*;

    localparam logic [11:0] CSR_FFLAGS = 12'h001;
    localparam logic [11:0] CSR_FRM    = 12'h002;
    localparam logic [11:0] CSR_FCSR   = 12'h003;

    // Architectural CSR state
    logic        mstatus_mie_r;
    logic        mstatus_mpie_r;
    logic [1:0]  mstatus_fs_r;
    logic [31:0] mie_r;
    logic [31:0] mtvec_r;
    logic [31:0] mscratch_r;
    logic [31:0] mepc_r;
    logic [31:0] mcause_r;
    logic [31:0] mtval_r;
    logic [31:0] mwberr_r;
    logic [4:0]  fflags_r;
    logic [2:0]  frm_r;
    logic [63:0] mcycle_r;
    logic [63:0] minstret_r;

    logic [31:0] mstatus_val;
    logic [31:0] mip_val;
    logic [31:0] misa_val;
    logic        mstatus_sd;

    assign mstatus_sd  = (mstatus_fs_r == 2'b11);
    assign mstatus_val = {mstatus_sd, 16'd0, mstatus_fs_r, 2'b11, 3'd0,
                          mstatus_mpie_r, 3'd0, mstatus_mie_r, 3'd0};
    assign misa_val    = {2'b01, 4'd0, EXTENSIONS};

    assign mip_val = (mwberr_r[0]   ? MIP_WBEIP_MASK : 32'd0) |
                     (external_irq  ? MIP_MEIP_MASK  : 32'd0) |
                     (timer_irq     ? MIP_MTIP_MASK  : 32'd0) |
                     (soft_irq      ? MIP_MSIP_MASK  : 32'd0);

    assign mstatus_fs  = mstatus_fs_r;
    assign frm_out     = frm_r;
    assign mstatus_mie = mstatus_mie_r;
    assign mie_out     = mie_r;
    assign mip_out     = mip_val;
    assign mtvec_out   = mtvec_r;
    assign mepc_out    = mepc_r;

    // Interrupt priority: lost write-back > external > software > timer (matches Prism Base).
    logic [31:0] enabled_pending;
    assign enabled_pending = mip_val & mie_r;
    assign wfi_wakeup      = |enabled_pending;
    assign irq_pending     = mstatus_mie_r && wfi_wakeup;

    always_comb begin
        if (enabled_pending[MIP_WBEIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_WRITEBACK_ERROR;
        end
        else if (enabled_pending[MIP_MEIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_EXTERNAL;
        end
        else if (enabled_pending[MIP_MSIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_SOFTWARE;
        end
        else begin
            irq_cause = INTERRUPT_BIT | IRQ_TIMER;
        end
    end

    // CSR read & legality check
    logic implemented;
    logic read_only;
    assign read_only = (csr_addr[11:10] == 2'b11);

    always_comb begin
        implemented = 1'b1;
        csr_rdata   = 32'd0;

        case (csr_addr)
            CSR_FFLAGS:    begin csr_rdata = {27'd0, fflags_r}; end
            CSR_FRM:       begin csr_rdata = {29'd0, frm_r}; end
            CSR_FCSR:      begin csr_rdata = {24'd0, frm_r, fflags_r}; end
            CSR_MSTATUS:   begin csr_rdata = mstatus_val; end
            CSR_MISA:      begin csr_rdata = misa_val; end
            CSR_MIE:       begin csr_rdata = mie_r; end
            CSR_MTVEC:     begin csr_rdata = mtvec_r; end
            CSR_MSTATUSH:  begin csr_rdata = 32'd0; end
            CSR_MSCRATCH:  begin csr_rdata = mscratch_r; end
            CSR_MEPC:      begin csr_rdata = mepc_r; end
            CSR_MCAUSE:    begin csr_rdata = mcause_r; end
            CSR_MTVAL:     begin csr_rdata = mtval_r; end
            CSR_MIP:       begin csr_rdata = mip_val; end
            CSR_MWBERR:    begin csr_rdata = mwberr_r; end
            CSR_MCYCLE:    begin csr_rdata = mcycle_r[31:0]; end
            CSR_MCYCLEH:   begin csr_rdata = mcycle_r[63:32]; end
            CSR_MINSTRET:  begin csr_rdata = minstret_r[31:0]; end
            CSR_MINSTRETH: begin csr_rdata = minstret_r[63:32]; end
            12'hC00:       begin csr_rdata = mcycle_r[31:0]; end
            12'hC80:       begin csr_rdata = mcycle_r[63:32]; end
            12'hC02:       begin csr_rdata = minstret_r[31:0]; end
            12'hC82:       begin csr_rdata = minstret_r[63:32]; end
            CSR_MHARTID:   begin csr_rdata = HART_ID; end
            12'h306, 12'h30A, 12'h31A, 12'h320,
            12'hF11, 12'hF12, 12'hF13, 12'hF15: begin
                csr_rdata = 32'd0;
            end
            default: begin
                implemented = 1'b0;
                csr_rdata   = 32'd0;
            end
        endcase
    end

    // FP CSRs also trap if mstatus.FS == 0
    logic fp_csr_disabled;
    assign fp_csr_disabled = (csr_addr inside {CSR_FFLAGS, CSR_FRM, CSR_FCSR}) && (mstatus_fs_r == 2'b00);
    assign csr_illegal     = !implemented || (csr_write_req && read_only) || fp_csr_disabled;

    // Sequential updates
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mstatus_mie_r  <= 1'b0;
            mstatus_mpie_r <= 1'b0;
            mstatus_fs_r   <= 2'b00;
            mie_r          <= 32'd0;
            mtvec_r        <= 32'd0;
            mscratch_r     <= 32'd0;
            mepc_r         <= 32'd0;
            mcause_r       <= 32'd0;
            mtval_r        <= 32'd0;
            mwberr_r       <= 32'd0;
            fflags_r       <= 5'd0;
            frm_r          <= 3'd0;
            mcycle_r       <= 64'd0;
            minstret_r     <= 64'd0;
        end
        else begin
            // Hardware counters update independently of trap/mret priority; explicit
            // legal CSR writes override only the targeted 32-bit half.
            if (csr_write_req && !csr_illegal && (csr_addr == CSR_MCYCLE)) begin
                mcycle_r[31:0]  <= csr_wdata;
                mcycle_r[63:32] <= mcycle_r[63:32];
            end
            else if (csr_write_req && !csr_illegal && (csr_addr == CSR_MCYCLEH)) begin
                mcycle_r[31:0]  <= mcycle_r[31:0] + 32'd1;
                mcycle_r[63:32] <= csr_wdata;
            end
            else begin
                mcycle_r <= mcycle_r + 64'd1;
            end

            if (csr_write_req && !csr_illegal && (csr_addr == CSR_MINSTRET)) begin
                minstret_r[31:0]  <= csr_wdata;
                minstret_r[63:32] <= minstret_r[63:32];
            end
            else if (csr_write_req && !csr_illegal && (csr_addr == CSR_MINSTRETH)) begin
                minstret_r[31:0]  <= minstret_r[31:0] + {30'd0, retire_count};
                minstret_r[63:32] <= csr_wdata;
            end
            else begin
                minstret_r <= minstret_r + {62'd0, retire_count};
            end

            // Record lost write-back line
            if (wb_error_pulse) begin
                if (!mwberr_r[0]) begin
                    mwberr_r <= {wb_error_line[31:2], 1'b0, 1'b1};
                end
                else begin
                    mwberr_r[1] <= 1'b1;
                end
            end

            // FP execution state updates
            if (fp_dirty_set) begin
                mstatus_fs_r <= 2'b11;
            end
            if (fp_fflags_we) begin
                fflags_r <= fflags_r | fp_fflags_or;
                if (|fp_fflags_or) begin
                    mstatus_fs_r <= 2'b11;
                end
            end

            // Trap entry / MRET / explicit CSR write
            if (trap_enter) begin
                mstatus_mpie_r <= mstatus_mie_r;
                mstatus_mie_r  <= 1'b0;
                mepc_r         <= {trap_pc[31:1], 1'b0};
                mcause_r       <= trap_cause;
                mtval_r        <= trap_val;
            end
            else if (mret_exec) begin
                mstatus_mie_r  <= mstatus_mpie_r;
                mstatus_mpie_r <= 1'b1;
            end
            else if (csr_write_req && !csr_illegal) begin
                case (csr_addr)
                    CSR_FFLAGS: begin
                        fflags_r     <= csr_wdata[4:0];
                        mstatus_fs_r <= 2'b11;
                    end
                    CSR_FRM: begin
                        frm_r        <= csr_wdata[2:0];
                        mstatus_fs_r <= 2'b11;
                    end
                    CSR_FCSR: begin
                        fflags_r     <= csr_wdata[4:0];
                        frm_r        <= csr_wdata[7:5];
                        mstatus_fs_r <= 2'b11;
                    end
                    CSR_MSTATUS: begin
                        mstatus_mie_r  <= csr_wdata[MSTATUS_MIE_BIT];
                        mstatus_mpie_r <= csr_wdata[MSTATUS_MPIE_BIT];
                        mstatus_fs_r   <= csr_wdata[MSTATUS_FS_MSB:MSTATUS_FS_LSB];
                    end
                    CSR_MIE:       begin mie_r         <= csr_wdata & MIE_MACHINE_MASK; end
                    CSR_MTVEC:     begin mtvec_r       <= {csr_wdata[31:2], 2'b00}; end
                    CSR_MSCRATCH:  begin mscratch_r    <= csr_wdata; end
                    CSR_MEPC:      begin mepc_r        <= {csr_wdata[31:1], 1'b0}; end
                    CSR_MCAUSE:    begin mcause_r      <= csr_wdata; end
                    CSR_MTVAL:     begin mtval_r       <= csr_wdata; end
                    CSR_MWBERR:    begin mwberr_r[1:0] <= mwberr_r[1:0] & csr_wdata[1:0]; end
                    default:       begin end
                endcase
            end
        end
    end
endmodule
