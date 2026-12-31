`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"
`include "core_uarch_pkg.vh"

// Machine-mode state for HART_ID on clk with asynchronous low n_rst.
// Read at the oldest instruction, after prior retirements. Trap entry,
// MRET and a software write are mutually exclusive. Locally enabled IRQs
// wake WFI even when the global enable masks trap entry.
module velocity_csrs #(
    parameter logic [31:0] HART_ID = 0
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    input logic [31:0] insn,
    input logic [31:0] operand,
    input logic csr, // CSR operation after interrupt and prior fault checks
    input logic retire,
    input logic pair, // two or more instructions retire
    input logic triple, // three or more instructions retire
    input logic quad, // four instructions retire
    input logic mret, // retiring return
    input logic fp_retire,
    input logic [4:0] raised,
    output logic fp_enabled,
    output logic [2:0] frm,
    input logic trap,
    input logic [31:0] trap_pc,
    input logic [31:0] trap_cause,
    input logic [31:0] trap_value,
    output logic illegal,
    output logic [31:0] value,
    output logic [31:0] mtvec,
    output logic [31:0] mepc,
    output logic interrupt,
    output logic [31:0] irq_cause,
    output logic wake,
    output logic masked
);
    import riscv_pkg::*;
    import trap_causes_pkg::*;
    localparam csridx_t FFLAGS = 12'h001;
    localparam csridx_t FRM = 12'h002;
    localparam csridx_t FCSR = 12'h003;
    logic [1:0] fs;
    logic [4:0] fflags;
    logic mie_global;
    logic mpie;
    word_t mie;
    word_t mip;
    word_t enabled;
    word_t mcause;
    word_t mtval;
    word_t mscratch;
    logic [63:0] mcycle;
    logic [63:0] minstret;
    csridx_t address;
    word_t source;
    word_t replacement;
    logic known;
    logic write_intent;
    logic write;

    // Sample interrupt levels before prioritizing external, software, timer.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mip <= '0;
        end
        else begin
            mip[MIP_MEIP_BIT] <= external_irq;
            mip[MIP_MSIP_BIT] <= soft_irq;
            mip[MIP_MTIP_BIT] <= timer_irq;
        end
    end
    assign enabled = mie & mip;
    assign wake = |enabled;
    assign masked = mie == 0;
    assign interrupt = mie_global && wake;
    always_comb begin
        irq_cause = INTERRUPT_BIT | IRQ_TIMER;
        if (enabled[MIP_MEIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_EXTERNAL;
        end
        else if (enabled[MIP_MSIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_SOFTWARE;
        end
    end

    assign fp_enabled = fs != 0;
    assign address = insn[31:20];
    assign source = insn[14] ? {27'b0, insn[19:15]} : operand;
    assign write_intent = insn[13:12] == 1 || insn[19:15] != 0;
    assign illegal = !known || (write_intent && address[11:10] == 3);
    assign write = csr && !illegal && write_intent;

    always_comb begin
        case (insn[13:12])
            2'b10: begin
                replacement = value | source;
            end

            2'b11: begin
                replacement = value & ~source;
            end

            default: begin
                replacement = source;
            end
        endcase
    end

    always_comb begin
        known = 1'b1;
        value = 0;
        case (address)
            FFLAGS, FRM, FCSR: begin
                known = fp_enabled;
                if (address == FFLAGS) begin
                    value[4:0] = fflags;
                end
                else if (address == FRM) begin
                    value[2:0] = frm;
                end
                else begin
                    value[7:0] = {frm, fflags};
                end
            end

            CSR_MSTATUS: begin
                value = MSTATUS_MPP_MASK;
                value[14:13] = fs;
                value[31] = &fs; // SD summarizes dirty extension state.
                value[MSTATUS_MIE_BIT] = mie_global;
                value[MSTATUS_MPIE_BIT] = mpie;
            end

            CSR_MISA: begin
                value = {2'b01, 4'd0, core_uarch_pkg::ISA_EXTENSIONS};
            end

            CSR_MHARTID: begin
                value = HART_ID;
            end

            CSR_MIE: begin
                value = mie;
            end

            CSR_MIP: begin
                value = mip;
            end

            CSR_MTVEC: begin
                value = mtvec;
            end

            CSR_MEPC: begin
                value = mepc;
            end

            CSR_MCAUSE: begin
                value = mcause;
            end

            CSR_MTVAL: begin
                value = mtval;
            end

            CSR_MSCRATCH: begin
                value = mscratch;
            end

            CSR_MCYCLE, 12'hc00: begin
                value = mcycle[31:0];
            end

            CSR_MCYCLEH, 12'hc80: begin
                value = mcycle[63:32];
            end

            CSR_MINSTRET, 12'hc02: begin
                value = minstret[31:0];
            end

            CSR_MINSTRETH, 12'hc82: begin
                value = minstret[63:32];
            end

            // mcounteren, menvcfg(h), mcountinhibit, IDs and the infallible
            // on-chip writeback path expose constant zero fields.
            CSR_MSTATUSH, CSR_MWBERR, 12'h306, 12'h30a, 12'h31a,
            12'h320, 12'hf11, 12'hf12, 12'hf13, 12'hf15: begin
                value = 0;
            end

            default: begin
                known = 1'b0;
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mie_global <= 1'b0;
            mpie <= 1'b0;
            mie <= '0;
            mepc <= '0;
            mtvec <= '0;
            mcause <= '0;
            mtval <= '0;
            mscratch <= '0;
        end
        else if (trap) begin
            mepc <= trap_pc;
            mcause <= trap_cause;
            mtval <= trap_value;
            mpie <= mie_global;
            mie_global <= 1'b0;
        end
        else if (mret) begin
            mie_global <= mpie;
            mpie <= 1'b1;
        end
        else if (write) begin
            case (address)
                CSR_MSTATUS: begin
                    mie_global <= replacement[MSTATUS_MIE_BIT];
                    mpie <= replacement[MSTATUS_MPIE_BIT];
                end

                CSR_MIE: begin
                    mie <= replacement & MIE_MACHINE_MASK;
                end

                CSR_MTVEC: begin
                    mtvec <= {replacement[31:2], 2'b00}; // direct mode
                end

                CSR_MEPC: begin
                    mepc <= {replacement[31:2], 2'b00}; // IALIGN=32
                end

                CSR_MCAUSE: begin
                    mcause <= replacement;
                end

                CSR_MTVAL: begin
                    mtval <= replacement;
                end

                CSR_MSCRATCH: begin
                    mscratch <= replacement;
                end

                default: begin
                end
            endcase
        end
    end

    // Arithmetic can finish alongside an independent short operation.
    // Accrue both sets of flags. CSR instructions wait for all earlier
    // results, so explicit writes cannot race an implicit flag update.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fs <= 0;
            frm <= 0;
            fflags <= 0;
        end
        else begin
            if (write && address == CSR_MSTATUS) begin
                fs <= replacement[14:13];
            end
            else if (fp_retire || (write && (address inside {FFLAGS, FRM, FCSR}))) begin
                fs <= 2'b11; // conservatively mark the FP context dirty
            end
            if (write && address == FRM) begin
                frm <= replacement[2:0];
            end
            else if (write && address == FCSR) begin
                frm <= replacement[7:5];
            end
            if (write && (address == FFLAGS || address == FCSR)) begin
                fflags <= replacement[4:0];
            end
            else begin
                fflags <= fflags | raised;
            end
        end
    end

    // Retiring four instructions preserves the low bits and always
    // increments the high part. Smaller groups can also carry into it.
    logic [2:0] retired_low;
    logic [2:0] group_size;
    assign group_size = quad ? 3'd4 : {1'b0, pair, triple || !pair};
    assign retired_low = {1'b0, minstret[1:0]} + group_size;

    // A write to either half suppresses the entire implicit increment.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mcycle <= '0;
            minstret <= '0;
        end
        else begin
            if (write && address == CSR_MCYCLE) begin
                mcycle[31:0] <= replacement;
            end
            else if (write && address == CSR_MCYCLEH) begin
                mcycle[63:32] <= replacement;
            end
            else begin
                mcycle <= mcycle + 1'b1;
            end
            if (write && address == CSR_MINSTRET) begin
                minstret[31:0] <= replacement;
            end
            else if (write && address == CSR_MINSTRETH) begin
                minstret[63:32] <= replacement;
            end
            else if (retire) begin
                minstret[1:0] <= retired_low[1:0];
                if (retired_low[2]) begin
                    minstret[63:2] <= minstret[63:2] + 1'b1;
                end
            end
        end
    end
endmodule
