`include "core_uarch_pkg.vh"
`include "trap_causes_pkg.vh"

// Machine-mode CSRs for one HART_ID. The memory stage presents one SYSTEM
// instruction alone after an empty group. Its writes, trap entry and return
// apply on the commit edge. Count gives the retirements on that edge.
// IRQ inputs are levels synchronous to clk. Active-low asynchronous n_rst
// masks interrupts, clears counters and selects machine mode.
module swift_machine #(
    parameter logic [31:0] HART_ID = 0
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    input logic [31:0] instruction,
    input logic [31:0] operand,
    input logic [1:0] count,
    input logic system_commit,
    input logic fp_write,
    input logic [4:0] flags,
    output logic [2:0] rounding_mode,
    output logic fp_enabled,
    input logic enter,
    input logic [31:0] trap_pc,
    input logic [31:0] trap_value,
    input logic [31:0] trap_cause,
    output logic [31:0] read_value,
    output logic [31:0] mtvec,
    output logic [31:0] mepc,
    output logic illegal,
    output logic ecall,
    output logic ebreak,
    output logic mret,
    output logic wfi,
    output logic masked,
    output logic wake,
    output logic interrupt,
    output logic [31:0] interrupt_cause
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;
    import trap_causes_pkg::*;

    word_t mscratch;
    word_t mcause;
    word_t mtval;
    word_t mie;
    word_t mip;
    word_t enabled;
    logic global_enable;
    logic previous_enable;
    logic [63:0] mcycle;
    logic [63:0] minstret;
    logic [1:0] retired;
    csridx_t address;
    logic [2:0] fn;
    logic implemented;
    logic writing;
    logic write;
    word_t source;
    word_t replacement;
    logic [1:0] fs;
    logic [4:0] accrued;
    localparam csridx_t FFLAGS = 12'h001;
    localparam csridx_t FRM = 12'h002;
    localparam csridx_t FCSR = 12'h003;
    assign fp_enabled = |fs;

    // WFI observes the local enables independently of MSTATUS.MIE.
    // Priority among machine interrupts is external, software, timer.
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

    assign enabled = mip & mie;
    assign masked = mie == 0;
    assign wake = |enabled;
    assign interrupt = wake && global_enable;
    always_comb begin
        interrupt_cause = INTERRUPT_BIT | IRQ_TIMER;
        if (enabled[MIP_MEIP_BIT]) begin
            interrupt_cause = INTERRUPT_BIT | IRQ_EXTERNAL;
        end
        else if (enabled[MIP_MSIP_BIT]) begin
            interrupt_cause = INTERRUPT_BIT | IRQ_SOFTWARE;
        end
    end

    assign address = instruction[31:20];
    assign fn = instruction[14:12];
    assign ecall = instruction == 32'h00000073; // ecall
    assign ebreak = instruction == 32'h00100073; // ebreak
    assign mret = instruction == 32'h30200073; // mret
    assign wfi = instruction == 32'h10500073; // wfi

    // Read-only aliases share the two machine counters. The RAM has no
    // delayed writeback failures, so MWBERR always reads zero.
    always_comb begin
        implemented = 1'b1;
        read_value = '0;
        case (address)
            FFLAGS, FRM, FCSR: begin
                implemented = fp_enabled;
                if (address == FFLAGS) begin
                    read_value[4:0] = accrued;
                end
                else if (address == FRM) begin
                    read_value[2:0] = rounding_mode;
                end
                else begin
                    read_value[7:0] = {rounding_mode, accrued};
                end
            end

            CSR_MSTATUS: begin
                read_value = MSTATUS_MPP_MASK;
                read_value[14:13] = fs;
                read_value[31] = &fs; // SD summarizes dirty floating-point state.
                read_value[MSTATUS_MIE_BIT] = global_enable;
                read_value[MSTATUS_MPIE_BIT] = previous_enable;
            end

            CSR_MISA: begin
                read_value = {2'b01, 4'b0, ISA_EXTENSIONS}; // MXL=1 for RV32
            end

            CSR_MIE: begin
                read_value = mie;
            end

            CSR_MTVEC: begin
                read_value = mtvec;
            end

            CSR_MSCRATCH: begin
                read_value = mscratch;
            end

            CSR_MEPC: begin
                read_value = mepc;
            end

            CSR_MCAUSE: begin
                read_value = mcause;
            end

            CSR_MTVAL: begin
                read_value = mtval;
            end

            CSR_MIP: begin
                read_value = mip;
            end

            CSR_MHARTID: begin
                read_value = HART_ID;
            end

            CSR_MCYCLE, 12'hc00: begin // cycle
                read_value = mcycle[31:0];
            end

            CSR_MCYCLEH, 12'hc80: begin // cycleh
                read_value = mcycle[63:32];
            end

            CSR_MINSTRET, 12'hc02: begin // instret
                read_value = minstret[31:0];
            end

            CSR_MINSTRETH, 12'hc82: begin // instreth
                read_value = minstret[63:32];
            end

            CSR_MSTATUSH, CSR_MWBERR,
            12'h306, 12'h30a, 12'h31a, 12'h320, // mcounteren, menvcfg(h), mcountinhibit
            12'hf11, 12'hf12, 12'hf13, 12'hf15: begin // vendor, arch, impl, config IDs
                read_value = '0;
            end

            default: begin
                implemented = 1'b0;
            end
        endcase
    end

    // CSRRS/C with a zero register index or zero zimm only reads the CSR.
    // CSRRW writes even when the source or destination is x0.
    assign writing = fn[1:0] == 2'b01 || instruction[19:15] != 0;
    assign illegal = fn == PRIV ? !(ecall || ebreak || wfi || mret) :
        (fn == 3'b100 || !implemented || (writing && address[11:10] == 2'b11));
    assign write = system_commit && fn != PRIV && writing;
    assign source = fn[2] ? {27'b0, instruction[19:15]} : operand;
    always_comb begin
        case (fn[1:0])
            2'b10: begin
                replacement = read_value | source;
            end

            2'b11: begin
                replacement = read_value & ~source;
            end

            default: begin
                replacement = source;
            end
        endcase
    end

    // Trap entry and MRET move MIE through MPIE exactly once. MPP
    // always reads M and the trap vector uses direct mode.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mie <= '0;
            mtvec <= '0;
            mepc <= '0;
            mscratch <= '0;
            mcause <= '0;
            mtval <= '0;
            global_enable <= 1'b0;
            previous_enable <= 1'b0;
        end
        else if (enter) begin
            mepc <= trap_pc;
            mcause <= trap_cause;
            mtval <= trap_value;
            previous_enable <= global_enable;
            global_enable <= 1'b0;
        end
        else if (system_commit && mret) begin
            global_enable <= previous_enable;
            previous_enable <= 1'b1;
        end
        else if (write) begin
            case (address)
                CSR_MSTATUS: begin
                    global_enable <= replacement[MSTATUS_MIE_BIT];
                    previous_enable <= replacement[MSTATUS_MPIE_BIT];
                end

                CSR_MIE: begin
                    mie <= replacement & MIE_MACHINE_MASK;
                end

                CSR_MTVEC: begin
                    mtvec <= {replacement[31:2], 2'b00};
                end

                CSR_MSCRATCH: begin
                    mscratch <= replacement;
                end

                CSR_MEPC: begin
                    mepc <= {replacement[31:2], 2'b00};
                end

                CSR_MCAUSE: begin
                    mcause <= replacement;
                end

                CSR_MTVAL: begin
                    mtval <= replacement;
                end

                default: begin
                end
            endcase
        end
    end

    // FS=0 traps all floating-point operations, including FCSR accesses.
    // Every floating register write or accrued exception makes FS dirty.
    // SYSTEM waits for pending arithmetic flags before it can write a CSR.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            fs <= '0;
            accrued <= '0;
            rounding_mode <= '0;
        end
        else if (write && address == CSR_MSTATUS) begin
            fs <= replacement[14:13];
        end
        else if (write && address inside {FFLAGS, FRM, FCSR}) begin
            fs <= 2'b11;
            if (address != FRM) begin
                accrued <= replacement[4:0];
            end
            if (address != FFLAGS) begin
                rounding_mode <= address == FRM ? replacement[2:0] : replacement[7:5];
            end
        end
        else begin
            // Quiet register writes change FS independently of FFLAGS.
            accrued <= accrued | flags;
            if (fp_write || |flags) begin
                fs <= 2'b11;
            end
        end
    end

    // With at most three retirements, the upper 62 bits can advance
    // only once per group. Keep count off the long carry path.
    logic [2:0] low_sum;
    assign low_sum = {1'b0, minstret[1:0]} + {1'b0, retired};

    // Register the count before driving the upper enables. The
    // bubble before SYSTEM applies the final count before a CSR read.
    // A counter write replaces its increment, including the retirement
    // of a CSRRW to minstret itself.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mcycle <= 0;
            minstret <= 0;
            retired <= '0;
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

            retired <= count;
            if (write && address == CSR_MINSTRET) begin
                retired <= '0;
                minstret[31:0] <= replacement;
            end
            else if (write && address == CSR_MINSTRETH) begin
                retired <= '0;
                minstret[63:32] <= replacement;
            end
            else begin
                minstret[1:0] <= low_sum[1:0];
                if (low_sum[2]) begin
                    minstret[63:2] <= minstret[63:2] + 1'b1;
                end
            end
        end
    end
endmodule
