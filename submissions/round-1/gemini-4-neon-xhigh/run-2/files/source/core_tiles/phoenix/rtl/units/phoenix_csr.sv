`ifndef PHOENIX_CSR_SV
`define PHOENIX_CSR_SV
`include "phoenix_pkg.vh"
`include "core_uarch_pkg.vh"

// Machine-mode + FP CSR file for Phoenix cores.
// Implements MSTATUS (with FS and SD), MISA, MIE, MTVEC, MSCRATCH, MEPC,
// MCAUSE, MTVAL, MIP, MWBERR, MCYCLE/H, MINSTRET/H (supporting multi-retire
// counts), user counter aliases, FFLAGS, FRM, FCSR, MHARTID and read-zero IDs.
module phoenix_csr #(
    parameter logic [31:0] HART_ID = 32'd0,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS
) (
    input  logic        clk,
    input  logic        n_rst,
    // Combinational CSR read
    input  logic [11:0] read_addr,
    output logic [31:0] read_data,
    // Committed CSR write
    input  logic        write_en,
    input  logic [11:0] write_addr,
    input  logic [31:0] write_data,
    // FP state updates on retirement
    input  logic        fp_flags_we,
    input  logic [4:0]  fp_flags_set,
    input  logic        fp_dirty_set,
    // Retirement count (0..2 instructions committed this edge)
    input  logic [1:0]  retire_count,
    // Trap entry and MRET
    input  logic        trap_enter,
    input  logic [31:0] trap_pc,
    input  logic [31:0] trap_cause,
    input  logic [31:0] trap_val,
    input  logic        mret_exec,
    // Asynchronous write-back error event
    input  logic        wb_err_valid,
    input  logic [31:0] wb_err_line,
    // Interrupt lines (level-sensitive, synchronous to clk)
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,
    // Live CSR outputs for decode/trap/IRQ control
    output logic [31:0] mstatus_out,
    output logic [31:0] mtvec_out,
    output logic [31:0] mepc_out,
    output logic [31:0] mie_out,
    output logic [31:0] mip_out,
    output logic        fs_enabled_out,
    output logic [2:0]  frm_out,
    output logic        irq_pending_out,
    output logic [31:0] irq_cause_out,
    output logic        wfi_wake_out
);
    import phoenix_pkg::*;
    import trap_causes_pkg::*;

    localparam logic [31:0] MISA_VAL = {2'b01, 4'b0, EXTENSIONS};
    localparam logic [31:0] MIE_MASK = (32'd1 << 3) | (32'd1 << 7) | (32'd1 << 11) | (32'd1 << 16);

    logic        mie_bit;
    logic        mpie_bit;
    logic [1:0]  fs_bits;
    logic [31:0] mie_r;
    logic [31:0] mtvec_r;
    logic [31:0] mscratch_r;
    logic [31:0] mepc_r;
    logic [31:0] mcause_r;
    logic [31:0] mtval_r;
    logic [31:0] mwberr_r;
    logic [31:0] mcycle_lo;
    logic [31:0] mcycle_hi;
    logic [31:0] minstret_lo;
    logic [31:0] minstret_hi;
    logic [4:0]  fflags_r;
    logic [2:0]  frm_r;

    // Parallel 32-bit counter increments keep CSR write_data off the carry chain.
    (* keep = "true" *) logic [32:0] mcycle_lo_inc;
    (* keep = "true" *) logic [31:0] mcycle_hi_inc;
    (* keep = "true" *) logic [32:0] minstret_lo_inc;
    (* keep = "true" *) logic [31:0] minstret_hi_inc;

    assign mcycle_lo_inc   = {1'b0, mcycle_lo}   + 33'd1;
    assign mcycle_hi_inc   = mcycle_hi           + 32'd1;
    assign minstret_lo_inc = {1'b0, minstret_lo} + {31'd0, retire_count};
    assign minstret_hi_inc = minstret_hi         + 32'd1;

    logic [31:0] mstatus_val;
    logic [31:0] mip_val;

    assign mstatus_val = {
        (fs_bits == 2'b11), // [31] SD
        16'd0,              // [30:15]
        fs_bits,            // [14:13] FS
        2'b11,              // [12:11] MPP (M-mode only)
        3'b000,             // [10:8]
        mpie_bit,           // [7] MPIE
        3'b000,             // [6:4]
        mie_bit,            // [3] MIE
        3'b000              // [2:0]
    };

    assign mip_val = (32'(mwberr_r[0]) << 16) |
                     (32'(external_irq) << 11) |
                     (32'(timer_irq)    << 7)  |
                     (32'(soft_irq)     << 3);

    assign mstatus_out    = mstatus_val;
    assign mtvec_out      = mtvec_r;
    assign mepc_out       = mepc_r;
    assign mie_out        = mie_r;
    assign mip_out        = mip_val;
    assign fs_enabled_out = (fs_bits != 2'b00);
    assign frm_out        = frm_r;

    // Enabled pending interrupts (for both trap entry and WFI wakeup).
    logic [31:0] active_irqs;
    assign active_irqs     = mie_r & mip_val & MIE_MASK;
    assign wfi_wake_out    = |active_irqs;
    assign irq_pending_out = mie_bit && (|active_irqs);

    // Priority: write-back error (16) > external (11) > software (3) > timer (7) (matches Prism Base).
    always_comb begin
        if (active_irqs[16]) begin
            irq_cause_out = INTERRUPT_BIT | IRQ_WRITEBACK_ERROR;
        end
        else if (active_irqs[11]) begin
            irq_cause_out = INTERRUPT_BIT | IRQ_EXTERNAL;
        end
        else if (active_irqs[3]) begin
            irq_cause_out = INTERRUPT_BIT | IRQ_SOFTWARE;
        end
        else begin
            irq_cause_out = INTERRUPT_BIT | IRQ_TIMER;
        end
    end

    // Combinational read mux.
    always_comb begin
        case (read_addr)
            PCSR_FFLAGS:                 read_data = {27'd0, fflags_r};
            PCSR_FRM:                    read_data = {29'd0, frm_r};
            PCSR_FCSR:                   read_data = {24'd0, frm_r, fflags_r};
            PCSR_MSTATUS:                read_data = mstatus_val;
            PCSR_MISA:                   read_data = MISA_VAL;
            PCSR_MIE:                    read_data = mie_r;
            PCSR_MTVEC:                  read_data = mtvec_r;
            PCSR_MSCRATCH:               read_data = mscratch_r;
            PCSR_MEPC:                   read_data = mepc_r;
            PCSR_MCAUSE:                 read_data = mcause_r;
            PCSR_MTVAL:                  read_data = mtval_r;
            PCSR_MIP:                    read_data = mip_val;
            PCSR_MWBERR:                 read_data = mwberr_r;
            PCSR_MCYCLE, PCSR_CYCLE:     read_data = mcycle_lo;
            PCSR_MCYCLEH, PCSR_CYCLEH:   read_data = mcycle_hi;
            PCSR_MINSTRET, PCSR_INSTRET: read_data = minstret_lo;
            PCSR_MINSTRETH, PCSR_INSTRETH: read_data = minstret_hi;
            PCSR_MHARTID:                read_data = HART_ID;
            default:                     read_data = 32'd0;
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mie_bit    <= 1'b0;
            mpie_bit   <= 1'b0;
            fs_bits    <= 2'b00; // Off at reset per RISC-V spec (Spike default)
            mie_r      <= 32'd0;
            mtvec_r    <= 32'd0;
            mscratch_r <= 32'd0;
            mepc_r     <= 32'd0;
            mcause_r   <= 32'd0;
            mtval_r     <= 32'd0;
            mwberr_r    <= 32'd0;
            mcycle_lo   <= 32'd0;
            mcycle_hi   <= 32'd0;
            minstret_lo <= 32'd0;
            minstret_hi <= 32'd0;
            fflags_r    <= 5'd0;
            frm_r       <= 3'd0;
        end
        else begin
            logic w_mcycle_lo, w_mcycle_hi, w_minstret_lo, w_minstret_hi;
            w_mcycle_lo   = write_en && (write_addr == PCSR_MCYCLE);
            w_mcycle_hi   = write_en && (write_addr == PCSR_MCYCLEH);
            w_minstret_lo = write_en && (write_addr == PCSR_MINSTRET);
            w_minstret_hi = write_en && (write_addr == PCSR_MINSTRETH);

            // Counters
            if (w_mcycle_lo) begin
                mcycle_lo <= write_data;
            end
            else if (!w_mcycle_hi) begin
                mcycle_lo <= mcycle_lo_inc[31:0];
            end

            if (w_mcycle_hi) begin
                mcycle_hi <= write_data;
            end
            else if (!w_mcycle_lo && mcycle_lo_inc[32]) begin
                mcycle_hi <= mcycle_hi_inc;
            end

            if (w_minstret_lo) begin
                minstret_lo <= write_data;
            end
            else if (!w_minstret_hi) begin
                minstret_lo <= minstret_lo_inc[31:0];
            end

            if (w_minstret_hi) begin
                minstret_hi <= write_data;
            end
            else if (!w_minstret_lo && minstret_lo_inc[32]) begin
                minstret_hi <= minstret_hi_inc;
            end

            // FP retirement flags & dirty tracking
            if (fp_flags_we) begin
                fflags_r <= fflags_r | fp_flags_set;
                if (|fp_flags_set) begin
                    fs_bits <= 2'b11;
                end
            end
            if (fp_dirty_set) begin
                fs_bits <= 2'b11;
            end

            // Software CSR writes
            if (write_en) begin
                case (write_addr)
                    PCSR_FFLAGS: begin
                        fflags_r <= write_data[4:0];
                        fs_bits  <= 2'b11;
                    end

                    PCSR_FRM: begin
                        frm_r   <= write_data[2:0];
                        fs_bits <= 2'b11;
                    end

                    PCSR_FCSR: begin
                        fflags_r <= write_data[4:0];
                        frm_r    <= write_data[7:5];
                        fs_bits  <= 2'b11;
                    end

                    PCSR_MSTATUS: begin
                        mie_bit  <= write_data[PMSTATUS_MIE_BIT];
                        mpie_bit <= write_data[PMSTATUS_MPIE_BIT];
                        fs_bits  <= write_data[PMSTATUS_FS_LSB +: 2];
                    end

                    PCSR_MIE: begin
                        mie_r <= write_data & MIE_MASK;
                    end

                    PCSR_MTVEC: begin
                        mtvec_r <= {write_data[31:2], 2'b00};
                    end

                    PCSR_MSCRATCH: begin
                        mscratch_r <= write_data;
                    end

                    PCSR_MEPC: begin
                        mepc_r <= {write_data[31:1], 1'b0};
                    end

                    PCSR_MCAUSE: begin
                        mcause_r <= write_data;
                    end

                    PCSR_MTVAL: begin
                        mtval_r <= write_data;
                    end

                    PCSR_MWBERR: begin
                        mwberr_r[1:0] <= mwberr_r[1:0] & write_data[1:0];
                    end

                    default: begin
                    end
                endcase
            end

            // Async write-back error recording takes priority after software clear
            if (wb_err_valid) begin
                logic cur_valid;
                cur_valid = (write_en && write_addr == PCSR_MWBERR) ? (mwberr_r[0] & write_data[0]) : mwberr_r[0];
                if (cur_valid) begin
                    mwberr_r[1] <= 1'b1;
                end
                else begin
                    mwberr_r <= {wb_err_line[31:2], 1'b0, 1'b1};
                end
            end

            // Trap entry / MRET (override software MSTATUS writes if simultaneous)
            if (trap_enter) begin
                mepc_r   <= {trap_pc[31:1], 1'b0};
                mcause_r <= trap_cause;
                mtval_r  <= trap_val;
                mpie_bit <= (write_en && write_addr == PCSR_MSTATUS) ? write_data[PMSTATUS_MIE_BIT] : mie_bit;
                mie_bit  <= 1'b0;
            end
            else if (mret_exec) begin
                mie_bit  <= (write_en && write_addr == PCSR_MSTATUS) ? write_data[PMSTATUS_MPIE_BIT] : mpie_bit;
                mpie_bit <= 1'b1;
            end
        end
    end
endmodule
`endif
