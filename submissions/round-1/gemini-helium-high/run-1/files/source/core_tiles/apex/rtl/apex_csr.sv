`ifndef APEX_CSR_SV
`define APEX_CSR_SV
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Machine-mode CSR file for Prism-Apex. Supports direct and vectored mtvec,
// mcycle/minstret 64-bit counters, mcountinhibit, interrupt pending/enable,
// and optional floating-point CSRs (fflags/frm/fcsr + mstatus.FS/SD).
module apex_csr #(
    parameter logic [31:0] HART_ID = 32'd0
) (
    input  logic        clk,
    input  logic        n_rst,

    // Read/write port (M/W boundary, serialized)
    input  logic [11:0] csr_addr,
    output logic [31:0] csr_rdata,
    output logic        csr_legal,
    input  logic        csr_wen,
    input  logic [31:0] csr_wdata,

    // Counters
    input  logic        retire_pulse,
    input  logic        retire_extra,

    // External synchronous IRQ lines
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,

    // Interrupt query (to pipeline)
    output logic        irq_pending,
    output logic [4:0]  irq_cause,
    output logic        wfi_wake,
    output logic [31:0] mie_out,

    // Trap entry / return
    input  logic        trap_enter,
    input  logic        trap_is_irq,
    input  logic [4:0]  trap_cause,
    input  logic [31:0] trap_pc,
    input  logic [31:0] trap_tval,
    output logic [31:0] trap_vector,

    input  logic        mret_enter,
    output logic [31:0] mepc_out,

    // FP status (used when F/D enabled)
    input  logic        fp_flags_wen,
    input  logic [4:0]  fp_flags_in,
    input  logic        fp_reg_dirty,
    output logic [1:0]  mstatus_fs,
    output logic [2:0]  frm_out
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic [31:0] mstatus;
    logic [31:0] mie;
    logic [31:0] mtvec;
    logic [31:0] mscratch;
    logic [31:0] mepc;
    logic [31:0] mcause;
    logic [31:0] mtval;
    logic [31:0] mcountinhibit;
    logic [63:0] mcycle;
    logic [63:0] minstret;
    logic [1:0]  retire_inc_r; // Registered retire count breaks dcache -> 64-bit adder path
    logic [63:0] minstret_view;
    logic [7:0]  fcsr; // [7:5] frm, [4:0] fflags

    // Register external interrupt lines to break peripheral -> core flush paths.
    logic soft_irq_r;
    logic timer_irq_r;
    logic external_irq_r;
    logic [31:0] mip;
    assign mip = {20'd0, external_irq_r, 3'b000, timer_irq_r, 3'b000, soft_irq_r, 3'b000};
    assign mie_out = mie;
    assign mepc_out = mepc;
    assign mstatus_fs = mstatus[14:13];
    assign frm_out = fcsr[7:5];

    // mstatus.SD is read-only: high when FS == 2'b11.
    logic [31:0] mstatus_view;
    assign mstatus_view = {(mstatus[14:13] == 2'b11), mstatus[30:0]};

    // Interrupt priority: MEI (11) > MSI (3) > MTI (7)
    logic [31:0] enabled_pending;
    assign enabled_pending = mip & mie;
    assign wfi_wake = |enabled_pending;

    always_comb begin
        irq_pending = 1'b0;
        irq_cause   = 5'd0;
        if (mstatus[3]) begin // mstatus.MIE
            if (enabled_pending[11]) begin
                irq_pending = 1'b1;
                irq_cause   = 5'd11;
            end
            else if (enabled_pending[3]) begin
                irq_pending = 1'b1;
                irq_cause   = 5'd3;
            end
            else if (enabled_pending[7]) begin
                irq_pending = 1'b1;
                irq_cause   = 5'd7;
            end
        end
    end

    // Vectored mtvec applies only to interrupts (MODE == 2'b01).
    assign trap_vector = (trap_is_irq && mtvec[1:0] == 2'b01) ?
                         ({mtvec[31:2], 2'b00} + {25'd0, trap_cause, 2'b00}) :
                         {mtvec[31:2], 2'b00};

    // CSR read mux and legality check
    always_comb begin
        csr_rdata = 32'd0;
        csr_legal = 1'b1;
        case (csr_addr)
            CSR_MSTATUS:    csr_rdata = mstatus_view;
            CSR_MISA:       csr_rdata = {2'b01, 4'd0, ISA_EXTENSIONS}; // MXL=1 (RV32)
            CSR_MIE:        csr_rdata = mie;
            CSR_MTVEC:      csr_rdata = mtvec;
            CSR_MSTATUSH:   csr_rdata = 32'd0;
            CSR_MCOUNTEREN: csr_rdata = 32'd0;
            CSR_MENVCFG:    csr_rdata = 32'd0;
            CSR_MENVCFGH:   csr_rdata = 32'd0;
            CSR_MCOUNTINH:  csr_rdata = mcountinhibit;
            CSR_MSCRATCH:   csr_rdata = mscratch;
            CSR_MEPC:       csr_rdata = mepc;
            CSR_MCAUSE:     csr_rdata = mcause;
            CSR_MTVAL:      csr_rdata = mtval;
            CSR_MIP:        csr_rdata = mip;
            CSR_MWBERR:     csr_rdata = 32'd0;
            CSR_MCYCLE:     csr_rdata = mcycle[31:0];
            CSR_MCYCLEH:    csr_rdata = mcycle[63:32];
            CSR_MINSTRET:   csr_rdata = minstret_view[31:0];
            CSR_MINSTRETH:  csr_rdata = minstret_view[63:32];
            CSR_CYCLE:      csr_rdata = mcycle[31:0];
            CSR_CYCLEH:     csr_rdata = mcycle[63:32];
            CSR_TIME:       csr_rdata = mcycle[31:0];
            CSR_TIMEH:      csr_rdata = mcycle[63:32];
            CSR_INSTRET:    csr_rdata = minstret_view[31:0];
            CSR_INSTRETH:   csr_rdata = minstret_view[63:32];
            CSR_MHARTID:    csr_rdata = HART_ID;
            CSR_MVENDORID:  csr_rdata = 32'd0;
            CSR_MARCHID:    csr_rdata = 32'd0;
            CSR_MIMPID:     csr_rdata = 32'd0;
            CSR_MCONFIGPTR: csr_rdata = 32'd0;

            CSR_FFLAGS: begin
                if (F_EXTENSION || D_EXTENSION) begin
                    csr_rdata = {27'd0, fcsr[4:0]};
                    if (mstatus[14:13] == 2'b00) begin
                        csr_legal = 1'b0;
                    end
                end
                else begin
                    csr_legal = 1'b0;
                end
            end

            CSR_FRM: begin
                if (F_EXTENSION || D_EXTENSION) begin
                    csr_rdata = {29'd0, fcsr[7:5]};
                    if (mstatus[14:13] == 2'b00) begin
                        csr_legal = 1'b0;
                    end
                end
                else begin
                    csr_legal = 1'b0;
                end
            end

            CSR_FCSR: begin
                if (F_EXTENSION || D_EXTENSION) begin
                    csr_rdata = {24'd0, fcsr};
                    if (mstatus[14:13] == 2'b00) begin
                        csr_legal = 1'b0;
                    end
                end
                else begin
                    csr_legal = 1'b0;
                end
            end

            default: begin
                csr_legal = 1'b0;
            end
        endcase
    end

    assign minstret_view = minstret + 64'(retire_inc_r);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mstatus       <= MSTATUS_MPP_MASK; // MPP = M (2'b11), MIE = 0, FS = 0
            mie           <= 32'd0;
            mtvec         <= 32'd0;
            mscratch      <= 32'd0;
            mepc          <= 32'd0;
            mcause        <= 32'd0;
            mtval         <= 32'd0;
            mcountinhibit <= 32'd0;
            mcycle        <= 64'd0;
            minstret      <= 64'd0;
            retire_inc_r  <= 2'd0;
            fcsr          <= 8'd0;
            soft_irq_r    <= 1'b0;
            timer_irq_r   <= 1'b0;
            external_irq_r <= 1'b0;
        end
        else begin
            soft_irq_r     <= soft_irq;
            timer_irq_r    <= timer_irq;
            external_irq_r <= external_irq;
            if (!mcountinhibit[0]) begin
                mcycle <= mcycle + 64'd1;
            end
            if (!mcountinhibit[2] && retire_inc_r != 2'd0) begin
                minstret <= minstret + 64'(retire_inc_r);
            end
            if (csr_wen && (csr_addr == CSR_MINSTRET || csr_addr == CSR_MINSTRETH)) begin
                retire_inc_r <= 2'd0;
            end
            else if (!mcountinhibit[2]) begin
                retire_inc_r <= 2'(retire_pulse) + 2'(retire_extra);
            end
            else begin
                retire_inc_r <= 2'd0;
            end

            if (fp_flags_wen) begin
                fcsr[4:0] <= fcsr[4:0] | fp_flags_in;
            end
            if (fp_reg_dirty && mstatus[14:13] != 2'b00) begin
                mstatus[14:13] <= 2'b11;
            end

            if (trap_enter) begin
                mepc        <= {trap_pc[31:PC_ZERO_BITS], {PC_ZERO_BITS{1'b0}}};
                mcause      <= {trap_is_irq, 26'd0, trap_cause};
                mtval       <= trap_tval;
                mstatus[7]  <= mstatus[3]; // MPIE <= MIE
                mstatus[3]  <= 1'b0;       // MIE <= 0
                mstatus[12:11] <= 2'b11;   // MPP <= M
            end
            else if (mret_enter) begin
                mstatus[3]     <= mstatus[7]; // MIE <= MPIE
                mstatus[7]     <= 1'b1;       // MPIE <= 1
                mstatus[12:11] <= 2'b11;      // MPP <= M
            end
            else if (csr_wen) begin
                case (csr_addr)
                    CSR_MSTATUS: begin
                        mstatus <= (csr_wdata & (MSTATUS_MIE_MASK | MSTATUS_MPIE_MASK |
                                    ((F_EXTENSION || D_EXTENSION) ? MSTATUS_FS_MASK : 32'd0))) |
                                   MSTATUS_MPP_MASK;
                    end

                    CSR_MIE: begin
                        mie <= csr_wdata & (MIE_MSIE_MASK | MIE_MTIE_MASK | MIE_MEIE_MASK);
                    end

                    CSR_MTVEC: begin
                        // Support direct (00) and vectored (01).
                        mtvec <= {csr_wdata[31:2], 1'b0, csr_wdata[0]};
                    end

                    CSR_MSCRATCH:      mscratch <= csr_wdata;
                    CSR_MEPC:          mepc <= {csr_wdata[31:PC_ZERO_BITS], {PC_ZERO_BITS{1'b0}}};
                    CSR_MCAUSE:        mcause <= csr_wdata;
                    CSR_MTVAL:         mtval <= csr_wdata;
                    CSR_MCOUNTINH:     mcountinhibit <= csr_wdata & 32'h00000005;
                    CSR_MCYCLE:        mcycle[31:0]    <= csr_wdata;
                    CSR_MCYCLEH:       mcycle[63:32]   <= csr_wdata;
                    CSR_MINSTRET:      minstret[31:0]  <= csr_wdata;
                    CSR_MINSTRETH:     minstret[63:32] <= csr_wdata;
                    CSR_FFLAGS: if (F_EXTENSION || D_EXTENSION) begin
                        fcsr[4:0] <= csr_wdata[4:0];
                        mstatus[14:13] <= 2'b11;
                    end
                    CSR_FRM: if (F_EXTENSION || D_EXTENSION) begin
                        fcsr[7:5] <= csr_wdata[2:0];
                        mstatus[14:13] <= 2'b11;
                    end
                    CSR_FCSR: if (F_EXTENSION || D_EXTENSION) begin
                        fcsr <= csr_wdata[7:0];
                        mstatus[14:13] <= 2'b11;
                    end
                    default: begin
                    end
                endcase
            end
        end
    end
endmodule
`endif
