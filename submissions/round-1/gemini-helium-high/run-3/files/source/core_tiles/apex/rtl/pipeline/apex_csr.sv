`include "apex_pkg.vh"

// Machine + FP CSR file for RV32IMAFD_Zicsr_Zifencei_Zba_Zbb_Zbs_Zicond.
// Supports M-mode traps, interrupts (external > software > timer), MRET,
// mcycle/minstret (+ user aliases cycle/instret), mstatus.FS/SD, fflags/frm/fcsr.
module apex_csr #(
    parameter logic [31:0] HART_ID = 32'd0
) (
    input  logic        clk,
    input  logic        n_rst,

    // CSR read/write port (in MEM/WB when committed)
    input  logic [11:0] csr_addr,
    output logic        csr_legal,
    output logic [31:0] csr_rdata,
    input  logic        csr_we,
    input  apex_pkg::csr_op_t csr_op,
    input  logic [31:0] csr_wdata,

    // FP status updates
    input  logic        fflags_we,
    input  logic [4:0]  fflags_set,
    input  logic        fp_dirty,
    output logic [2:0]  frm_out,
    output logic        fs_enabled,

    // Interrupt inputs (clk domain)
    input  logic        soft_irq,
    input  logic        timer_irq,
    input  logic        external_irq,
    output logic        irq_pending,        // globally enabled & locally enabled
    output logic        irq_local_pending,  // locally enabled (wakes WFI)
    output logic        mie_zero,           // all interrupt enables cleared (terminal WFI)
    output logic [31:0] irq_cause,

    // Trap / MRET entry
    input  logic        trap_en,
    input  logic [31:0] trap_pc,
    input  logic [31:0] trap_cause,
    input  logic [31:0] trap_val,
    input  logic        mret_en,
    output logic [31:0] mtvec_out,
    output logic [31:0] mepc_out,

    // Performance counters
    input  logic [1:0]  retire_count
);
    import apex_pkg::*;

    // MISA: MXL=1 (RV32), A(0) | D(3) | F(5) | I(8) | M(12)
    // Note: Zba/Zbb/Zbs = B(1)! Wait: core_uarch_pkg declares B bit 1 when Zba+Zbb+Zbs all present.
    localparam logic [31:0] MISA_VAL = 32'h4000_0000
                                     | (32'd1 << 0)   // A
                                     | (32'd1 << 1)   // B (Zba+Zbb+Zbs)
                                     | (32'd1 << 3)   // D
                                     | (32'd1 << 5)   // F
                                     | (32'd1 << 8)   // I
                                     | (32'd1 << 12); // M

    localparam logic [31:0] MSTATUS_MIE_MASK  = 32'h0000_0008;
    localparam logic [31:0] MSTATUS_MPIE_MASK = 32'h0000_0080;
    localparam logic [31:0] MSTATUS_MPP_MASK  = 32'h0000_1800;
    localparam logic [31:0] MSTATUS_FS_MASK   = 32'h0000_6000;
    localparam logic [31:0] MIE_MASK          = 32'h0000_0888; // MEIE(11), MTIE(7), MSIE(3)

    logic [31:0] mstatus;
    logic [31:0] mie;
    logic [31:0] mtvec;
    logic [31:0] mscratch;
    logic [31:0] mepc;
    logic [31:0] mcause;
    logic [31:0] mtval;
    logic [4:0]  fflags;
    logic [2:0]  frm;
    logic [63:0] mcycle;
    logic [31:0] minstret_lo;
    logic [31:0] minstret_hi;
    logic        minstret_carry_q;    // deferred carry cuts lo->hi adder chain and csr_we path
    logic [1:0]  retire_count_q;      // registered retire count keeps dcache/stall off the adder
    logic        soft_irq_q;          // local copies isolate cross-chip IRQ sync flops from WFI/dcache
    logic        timer_irq_q;
    logic        external_irq_q;
    logic        irq_local_pending_q;

    wire [32:0] minstret_lo_sum = {1'b0, minstret_lo} + {31'd0, retire_count_q};
    wire [31:0] minstret_hi_eff = minstret_hi + {31'd0, minstret_carry_q};

    wire [31:0] mip_val = {20'd0, external_irq_q, 3'd0, timer_irq_q, 3'd0, soft_irq_q, 3'd0};
    wire [31:0] mstatus_sd = (mstatus[14:13] == 2'b11) ? 32'h8000_0000 : 32'd0;
    wire [31:0] mstatus_eff = mstatus_sd | (mstatus & (MSTATUS_MIE_MASK | MSTATUS_MPIE_MASK | MSTATUS_FS_MASK)) | MSTATUS_MPP_MASK;

    assign frm_out    = frm;
    assign fs_enabled = (mstatus[14:13] != 2'b00);
    assign mtvec_out  = {mtvec[31:2], 2'b00};
    assign mepc_out   = {mepc[31:2], 2'b00};

    // Interrupt priority: external (11) > software (3) > timer (7)
    wire ext_p = external_irq_q && mie[11];
    wire sw_p  = soft_irq_q     && mie[3];
    wire tmr_p = timer_irq_q    && mie[7];
    wire irq_local_pending_next = ext_p || sw_p || tmr_p;
    assign irq_local_pending = irq_local_pending_q;
    assign irq_pending       = irq_local_pending_next && mstatus[3];
    assign mie_zero          = (mie == 32'd0);
    assign irq_cause = ext_p ? 32'h8000_000B :
                       sw_p  ? 32'h8000_0003 :
                               32'h8000_0007;

    // CSR read decode & legality check
    always_comb begin
        csr_legal = 1'b1;
        csr_rdata = 32'd0;
        case (csr_addr)
            12'h001: begin // fflags
                csr_legal = fs_enabled;
                csr_rdata = {27'd0, fflags};
            end
            12'h002: begin // frm
                csr_legal = fs_enabled;
                csr_rdata = {29'd0, frm};
            end
            12'h003: begin // fcsr
                csr_legal = fs_enabled;
                csr_rdata = {24'd0, frm, fflags};
            end
            12'h300: csr_rdata = mstatus_eff;
            12'h301: csr_rdata = MISA_VAL;
            12'h304: csr_rdata = mie;
            12'h305: csr_rdata = {mtvec[31:2], 2'b00};
            12'h306, 12'h30A, 12'h310, 12'h31A, 12'h320: csr_rdata = 32'd0; // mcounteren, menvcfg(h), mstatush, mcountinhibit
            12'h340: csr_rdata = mscratch;
            12'h341: csr_rdata = {mepc[31:2], 2'b00};
            12'h342: csr_rdata = mcause;
            12'h343: csr_rdata = mtval;
            12'h344: csr_rdata = mip_val;
            12'h7C0: csr_rdata = 32'd0; // mwberr (no lost writebacks)
            12'hB00, 12'hC00: csr_rdata = mcycle[31:0];
            12'hB80, 12'hC80: csr_rdata = mcycle[63:32];
            12'hB02, 12'hC02: csr_rdata = minstret_lo_sum[31:0];
            12'hB82, 12'hC82: csr_rdata = minstret_hi_eff;
            12'hF11, 12'hF12, 12'hF13, 12'hF15: csr_rdata = 32'd0;
            12'hF14: csr_rdata = HART_ID;
            default: begin
                csr_legal = 1'b0;
                csr_rdata = 32'd0;
            end
        endcase
    end

    logic [31:0] new_val;
    always_comb begin
        case (csr_op)
            CSR_RW:  new_val = csr_wdata;
            CSR_RS:  new_val = csr_rdata | csr_wdata;
            CSR_RC:  new_val = csr_rdata & ~csr_wdata;
            default: new_val = csr_rdata;
        endcase
    end

    wire writing_mcycle_lo   = csr_we && (csr_addr == 12'hB00);
    wire writing_mcycle_hi   = csr_we && (csr_addr == 12'hB80);
    wire writing_minstret_lo = csr_we && (csr_addr == 12'hB02);
    wire writing_minstret_hi = csr_we && (csr_addr == 12'hB82);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mstatus  <= MSTATUS_MPP_MASK;
            mie      <= 32'd0;
            mtvec    <= 32'd0;
            mscratch <= 32'd0;
            mepc     <= 32'd0;
            mcause   <= 32'd0;
            mtval    <= 32'd0;
            fflags   <= 5'd0;
            frm      <= 3'd0;
            mcycle              <= 64'd0;
            minstret_lo         <= 32'd0;
            minstret_hi         <= 32'd0;
            minstret_carry_q    <= 1'b0;
            retire_count_q      <= 2'd0;
            soft_irq_q          <= 1'b0;
            timer_irq_q         <= 1'b0;
            external_irq_q      <= 1'b0;
            irq_local_pending_q <= 1'b0;
        end
        else begin
            soft_irq_q          <= soft_irq;
            timer_irq_q         <= timer_irq;
            external_irq_q      <= external_irq;
            irq_local_pending_q <= irq_local_pending_next;
            if (!writing_mcycle_lo && !writing_mcycle_hi) begin
                mcycle <= mcycle + 64'd1;
            end
            // Split minstret into independent 32-bit halves with a registered carry bit so
            // m20_uop/csr_we never drives a 64-bit carry chain.
            if (writing_minstret_lo || writing_minstret_hi) begin
                retire_count_q   <= 2'd0;
                minstret_carry_q <= 1'b0;
                minstret_lo      <= writing_minstret_lo ? new_val : minstret_lo_sum[31:0];
                minstret_hi      <= writing_minstret_hi ? new_val : minstret_hi_eff;
            end
            else begin
                retire_count_q   <= retire_count;
                minstret_lo      <= minstret_lo_sum[31:0];
                minstret_carry_q <= minstret_lo_sum[32];
                if (minstret_carry_q) begin
                    minstret_hi <= minstret_hi + 32'd1;
                end
            end

            if (fflags_we) begin
                fflags <= fflags | fflags_set;
            end
            if (fp_dirty && fs_enabled) begin
                mstatus[14:13] <= 2'b11;
            end

            if (trap_en) begin
                mepc   <= {trap_pc[31:2], 2'b00};
                mcause <= trap_cause;
                mtval  <= trap_val;
                mstatus[7] <= mstatus[3]; // MPIE <= MIE
                mstatus[3] <= 1'b0;       // MIE  <= 0
                mstatus[12:11] <= 2'b11;  // MPP  <= M
            end
            else if (mret_en) begin
                mstatus[3] <= mstatus[7]; // MIE  <= MPIE
                mstatus[7] <= 1'b1;       // MPIE <= 1
                mstatus[12:11] <= 2'b11;  // MPP  <= M
            end
            else if (csr_we) begin
                case (csr_addr)
                    12'h001: begin
                        fflags <= new_val[4:0];
                        mstatus[14:13] <= 2'b11;
                    end
                    12'h002: begin
                        frm <= new_val[2:0];
                        mstatus[14:13] <= 2'b11;
                    end
                    12'h003: begin
                        fflags <= new_val[4:0];
                        frm    <= new_val[7:5];
                        mstatus[14:13] <= 2'b11;
                    end
                    12'h300: begin
                        mstatus <= (new_val & (MSTATUS_MIE_MASK | MSTATUS_MPIE_MASK | MSTATUS_FS_MASK)) | MSTATUS_MPP_MASK;
                    end
                    12'h304: mie      <= new_val & MIE_MASK;
                    12'h305: mtvec    <= {new_val[31:2], 2'b00};
                    12'h340: mscratch <= new_val;
                    12'h341: mepc     <= {new_val[31:2], 2'b00};
                    12'h342: mcause   <= new_val;
                    12'h343: mtval    <= new_val;
                    12'hB00: mcycle[31:0]   <= new_val;
                    12'hB80: mcycle[63:32]  <= new_val;
                    12'hB02: begin
                    end
                    12'hB82: begin
                    end
                    default: begin
                    end
                endcase
            end
        end
    end
endmodule
