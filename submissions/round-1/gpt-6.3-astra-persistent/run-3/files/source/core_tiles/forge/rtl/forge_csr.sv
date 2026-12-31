`include "core_uarch_pkg.vh"
`include "trap_causes_pkg.vh"

// Machine-mode state for HART_ID. Read the old CSR value combinationally,
// commit each CSR, MRET or trap once at the rising clk edge. Count excludes
// trap entries. Asynchronous low n_rst masks interrupts and clears counters.
// WFI uses wake independently of mstatus.MIE.
module forge_csr #(
    parameter logic [31:0] HART_ID = 0
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    input logic [1:0] count,
    input logic fp_write,
    input logic [4:0] accrued,
    output logic [2:0] frm,
    output logic fp_enabled,
    input logic csr_commit,
    input riscv_pkg::word_t instruction,
    input riscv_pkg::word_t a,
    input logic mret,
    input logic trap,
    input riscv_pkg::word_t fault_pc,
    input riscv_pkg::word_t cause,
    input riscv_pkg::word_t value,
    output riscv_pkg::word_t result,
    output logic illegal,
    output riscv_pkg::word_t mtvec,
    output riscv_pkg::word_t mepc,
    output logic wake,
    output logic irq,
    output riscv_pkg::word_t irq_cause,
    output logic masked
);
    import riscv_pkg::*;
    import trap_causes_pkg::*;

    // Floating-point CSR addresses from the unprivileged specification.
    localparam csridx_t FFLAGS = 12'h001;
    localparam csridx_t FRM = 12'h002;
    localparam csridx_t FCSR = 12'h003;
    logic [4:0] fflags;
    logic [1:0] fs;
    logic mie_global;
    logic mpie;
    word_t mie;
    word_t mip;
    word_t pending;
    word_t mcause;
    word_t mtval;
    word_t mscratch;
    logic [63:0] cycles;
    logic [63:0] instret;
    logic [63:2] upper;
    logic [63:2] incremented;
    logic [1:0] low;
    logic carry;

    csridx_t address;
    logic [1:0] action;
    word_t operand;
    logic write_intent;
    logic write_enable;
    word_t replacement;
    logic present;

    assign fp_enabled = fs != 0;
    assign address = instruction[31:20];
    assign action = instruction[13:12];
    assign operand = instruction[14] ? {27'b0, instruction[19:15]} : a;
    assign write_intent = action == 1 || instruction[19:15] != '0;
    assign illegal = !present || (address[11:10] == 2'b11 && write_intent);
    assign write_enable = csr_commit && write_intent;

    always_comb begin
        mip = '0;
        mip[MIP_MSIP_BIT] = soft_irq;
        mip[MIP_MTIP_BIT] = timer_irq;
        mip[MIP_MEIP_BIT] = external_irq;
        pending = mip & mie;
        masked = mie == '0;
        wake = |pending;
        irq = wake && mie_global;
        irq_cause = INTERRUPT_BIT | IRQ_TIMER;
        if (pending[MIP_MEIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_EXTERNAL;
        end
        else if (pending[MIP_MSIP_BIT]) begin
            irq_cause = INTERRUPT_BIT | IRQ_SOFTWARE;
        end
    end

    always_comb begin
        result = '0;
        present = 1'b1;
        case (address)
            CSR_MSTATUS: begin
                result = MSTATUS_MPP_MASK;
                result[MSTATUS_MIE_BIT] = mie_global;
                result[MSTATUS_MPIE_BIT] = mpie;
                result[MSTATUS_FS_MSB:MSTATUS_FS_LSB] = fs;
                result[MSTATUS_SD_BIT] = fs == 2'b11;
            end

            FFLAGS: begin
                present = fp_enabled;
                result[4:0] = fflags;
            end

            FRM: begin
                present = fp_enabled;
                result[2:0] = frm;
            end

            FCSR: begin
                present = fp_enabled;
                result[7:0] = {frm, fflags};
            end

            CSR_MISA: begin
                result = {2'b01, 4'b0, core_uarch_pkg::ISA_EXTENSIONS};
            end

            CSR_MIE: begin
                result = mie;
            end

            CSR_MTVEC: begin
                result = mtvec;
            end

            CSR_MIP: begin
                result = mip;
            end

            CSR_MSCRATCH: begin
                result = mscratch;
            end

            CSR_MEPC: begin
                result = mepc;
            end

            CSR_MCAUSE: begin
                result = mcause;
            end

            CSR_MTVAL: begin
                result = mtval;
            end

            CSR_MHARTID: begin
                result = HART_ID;
            end

            CSR_MCYCLE, 12'hc00: begin // cycle
                result = cycles[31:0];
            end

            CSR_MCYCLEH, 12'hc80: begin // cycleh
                result = cycles[63:32];
            end

            CSR_MINSTRET, 12'hc02: begin // instret
                result = instret[31:0];
            end

            CSR_MINSTRETH, 12'hc82: begin // instreth
                result = instret[63:32];
            end

            // mcounteren, menvcfg(h), mcountinhibit and implementation IDs.
            CSR_MSTATUSH, CSR_MWBERR, 12'h306, 12'h30a, 12'h31a, 12'h320,
            12'hf11, 12'hf12, 12'hf13, 12'hf15: begin
                result = '0;
            end

            default: begin
                present = 1'b0;
            end
        endcase

        case (action)
            2'd2: begin
                replacement = result | operand;
            end

            2'd3: begin
                replacement = result & ~operand;
            end

            default: begin
                replacement = operand;
            end
        endcase
    end

    // The caller drains older FP results before a CSR commit. An exception
    // flag can arrive while a later integer instruction enters a trap.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fs <= '0;
            frm <= '0;
            fflags <= '0;
        end
        else begin
            fflags <= fflags | accrued;
            if (fp_write || |accrued) begin
                fs <= 2'b11;
            end
            if (write_enable) begin
                case (address)
                    CSR_MSTATUS: begin
                        fs <= replacement[MSTATUS_FS_MSB:MSTATUS_FS_LSB];
                    end

                    FFLAGS: begin
                        fflags <= replacement[4:0];
                        fs <= 2'b11;
                    end

                    FRM: begin
                        frm <= replacement[2:0];
                        fs <= 2'b11;
                    end

                    FCSR: begin
                        fflags <= replacement[4:0];
                        frm <= replacement[7:5];
                        fs <= 2'b11;
                    end

                    default: begin
                        // Unrelated CSRs preserve accrued flags.
                    end
                endcase
            end
        end
    end

    // Register the two possible upper values together. The late
    // retirement count drives only the low digit and its carry.
    // On a counter write the carry clears, so the speculative
    // increment is unused until it reflects the written value.
    assign instret[63:2] = carry ? incremented : upper;
    assign instret[1:0] = low;
    always_ff @(posedge clk) begin
        incremented <= instret[63:2] + 1'b1;
    end

    // A write to either half replaces this instruction's increment.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            cycles <= '0;
            upper <= '0;
            carry <= 1'b0;
            low <= '0;
        end
        else begin
            if (write_enable && address == CSR_MCYCLE) begin
                cycles[31:0] <= replacement;
            end
            else if (write_enable && address == CSR_MCYCLEH) begin
                cycles[63:32] <= replacement;
            end
            else begin
                cycles <= cycles + 1'b1;
            end
            if (write_enable && address == CSR_MINSTRET) begin
                upper <= {instret[63:32], replacement[31:2]};
                low <= replacement[1:0];
                carry <= 1'b0;
            end
            else if (write_enable && address == CSR_MINSTRETH) begin
                upper <= {replacement, instret[31:2]};
                carry <= 1'b0;
            end
            else begin
                upper <= instret[63:2];
                {carry, low} <= {1'b0, low} + {1'b0, count};
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mie_global <= 1'b0;
            mpie <= 1'b0;
            mie <= '0;
            mtvec <= '0;
            mepc <= '0;
            mcause <= '0;
            mtval <= '0;
            mscratch <= '0;
        end
        else if (trap) begin
            mie_global <= 1'b0;
            mpie <= mie_global;
            mepc <= fault_pc;
            mcause <= cause;
            mtval <= value;
        end
        else if (mret) begin
            mie_global <= mpie;
            mpie <= 1'b1;
        end
        else if (write_enable) begin
            case (address)
                CSR_MSTATUS: begin
                    mie_global <= replacement[MSTATUS_MIE_BIT];
                    mpie <= replacement[MSTATUS_MPIE_BIT];
                end

                CSR_MIE: begin
                    mie <= replacement & MIE_MACHINE_MASK;
                end

                CSR_MTVEC: begin
                    mtvec <= {replacement[31:2], 2'b0};
                end

                CSR_MEPC: begin
                    mepc <= {replacement[31:2], 2'b0};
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
                    // WARL constants and live interrupt levels have no storage.
                end
            endcase
        end
    end
endmodule
