`include "core_uarch_pkg.vh"

// Machine-mode CSRs, counters and trap state. read_data and read_valid are
// combinational; write_enable, trap_enter and mret act on the rising edge and never
// coincide. The core accesses CSRs only while its pipeline is empty.
module csr_file #(
    parameter logic [31:0] HART_ID = 0
) (
    input logic clk,
    input logic rst,

    input logic [11:0] address,
    output logic read_valid,    // address names a CSR
    output logic [31:0] read_data,
    input logic write_enable,
    input logic [31:0] write_data,

    input logic trap_enter,
    input logic [31:0] trap_cause,
    input logic [31:0] trap_value,
    input logic [31:2] trap_pc,
    input logic mret,
    output logic [31:2] trap_target, // follows trap_cause
    output logic [31:2] mepc,

    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    output logic wake,              // an enabled interrupt is pending, whatever mstatus.MIE
    output logic interrupt_pending,
    output logic [3:0] interrupt_cause,
    output logic none_enabled,      // mie is zero

    input logic [1:0] retired,
    input logic fp_dirty,
    input logic [4:0] fp_flags,     // accrued into fflags
    output logic fp_off,            // mstatus.FS is off
    output logic [2:0] frm,
    output logic frm_reserved       // frm holds no rounding mode
);
    import core_uarch_pkg::*;

    localparam logic [31:0] MISA = {2'b01, 4'b0, ISA_EXTENSIONS};

    logic mstatus_mie;
    logic mstatus_mpie;
    logic [1:0] mstatus_fs;
    logic [2:0] enabled;       // external, timer, software
    logic [2:0] pending;
    logic [31:0] mtvec;
    logic [31:0] mscratch;
    logic [31:0] mcause;
    logic [31:0] mtval;
    logic [63:0] mcycle;
    logic [63:0] minstret;
    logic stop_cycle;          // mcountinhibit bits 0 and 2
    logic stop_instret;
    logic [1:0] retired_q;
    logic [4:0] fflags;

    assign none_enabled = enabled == '0;
    // Vectored mode adds four times the cause of an interrupt.
    assign trap_target = mtvec[31:2] + ((mtvec[0] && trap_cause[31]) ? 30'(trap_cause[3:0]) : 30'd0);

    always_comb begin
        read_valid = 1'b1;
        read_data = '0;
        case (address)
            12'h001: begin
                read_data = 32'(fflags);
                read_valid = !fp_off;
            end

            12'h002: begin
                read_data = 32'(frm);
                read_valid = !fp_off;
            end

            12'h003: begin
                read_data = 32'({frm, fflags});
                read_valid = !fp_off;
            end

            12'h300: begin // mstatus; MPP is always machine mode
                read_data = {mstatus_fs == 2'd3, 16'b0, mstatus_fs, 2'b11, 3'b0, mstatus_mpie, 3'b0, mstatus_mie, 3'b0};
            end

            12'h301: begin
                read_data = MISA;
            end

            12'h304: begin
                read_data = {20'b0, enabled[2], 3'b0, enabled[1], 3'b0, enabled[0], 3'b0};
            end

            12'h305: begin
                read_data = mtvec;
            end

            12'h320: begin
                read_data = {29'b0, stop_instret, 1'b0, stop_cycle};
            end

            12'h340: begin
                read_data = mscratch;
            end

            12'h341: begin
                read_data = {mepc, 2'b00};
            end

            12'h342: begin
                read_data = mcause;
            end

            12'h343: begin
                read_data = mtval;
            end

            12'h344: begin
                read_data = {20'b0, pending[2], 3'b0, pending[1], 3'b0, pending[0], 3'b0};
            end

            12'hb00, 12'hc00: begin
                read_data = mcycle[31:0];
            end

            12'hb80, 12'hc80: begin
                read_data = mcycle[63:32];
            end

            12'hb02, 12'hc02: begin
                read_data = minstret[31:0];
            end

            12'hb82, 12'hc82: begin
                read_data = minstret[63:32];
            end

            12'hf14: begin
                read_data = HART_ID;
            end

            // mstatush, mcounteren, menvcfg, menvcfgh, mvendorid, marchid, mimpid and
            // mconfigptr read zero.
            12'h310, 12'h306, 12'h30a, 12'h31a, 12'hf11, 12'hf12, 12'hf13, 12'hf15: begin
                read_data = '0;
            end

            // mhpmevent3..31, and mhpmcounter3..31 with their upper halves, read zero.
            default: begin
                read_valid = (address[11:5] == 7'h19 || address[11:5] == 7'h58 || address[11:5] == 7'h5c) &&
                    address[4:0] >= 5'd3;
            end
        endcase
    end

    always_ff @(posedge clk) begin
        pending <= {external_irq, timer_irq, soft_irq};
        wake <= |(pending & enabled);
        interrupt_pending <= |(pending & enabled) && mstatus_mie;
        interrupt_cause <= (pending[2] && enabled[2]) ? 4'd11 : (pending[0] && enabled[0]) ? 4'd3 : 4'd7;

        if (!stop_cycle) begin
            mcycle <= mcycle + 64'd1;
        end
        // Counted one cycle late. A write to the counter replaces the count of its own
        // instruction.
        retired_q <= (stop_instret || (write_enable && address inside {12'hb02, 12'hb82})) ? 2'd0 : retired;
        minstret <= minstret + 64'(retired_q);
        fflags <= fflags | fp_flags;
        if (fp_dirty || fp_flags != '0) begin
            mstatus_fs <= 2'd3;
            fp_off <= 1'b0;
        end

        if (write_enable) begin
            case (address)
                12'h001: begin
                    fflags <= write_data[4:0];
                    mstatus_fs <= 2'd3;
                    fp_off <= 1'b0;
                end

                12'h002: begin
                    frm <= write_data[2:0];
                    frm_reserved <= write_data[2:0] > 3'd4;
                    mstatus_fs <= 2'd3;
                    fp_off <= 1'b0;
                end

                12'h003: begin
                    frm <= write_data[7:5];
                    frm_reserved <= write_data[7:5] > 3'd4;
                    fflags <= write_data[4:0];
                    mstatus_fs <= 2'd3;
                    fp_off <= 1'b0;
                end

                12'h300: begin
                    mstatus_mie <= write_data[3];
                    mstatus_mpie <= write_data[7];
                    mstatus_fs <= write_data[14:13];
                    fp_off <= write_data[14:13] == 2'd0;
                end

                12'h304: begin
                    enabled <= {write_data[11], write_data[7], write_data[3]};
                end

                12'h305: begin
                    mtvec <= {write_data[31:2], 1'b0, write_data[0]};
                end

                12'h320: begin
                    stop_cycle <= write_data[0];
                    stop_instret <= write_data[2];
                end

                12'h340: begin
                    mscratch <= write_data;
                end

                12'h341: begin
                    mepc <= write_data[31:2];
                end

                12'h342: begin
                    mcause <= write_data;
                end

                12'h343: begin
                    mtval <= write_data;
                end

                12'hb00: begin
                    mcycle <= {mcycle[63:32], write_data};
                end

                12'hb80: begin
                    mcycle <= {write_data, mcycle[31:0]};
                end

                12'hb02: begin
                    minstret <= {minstret[63:32], write_data};
                end

                12'hb82: begin
                    minstret <= {write_data, minstret[31:0]};
                end

                default: begin
                end
            endcase
        end
        if (trap_enter) begin
            mepc <= trap_pc;
            mcause <= trap_cause;
            mtval <= trap_value;
            mstatus_mpie <= mstatus_mie;
            mstatus_mie <= 1'b0;
        end
        if (mret) begin
            mstatus_mie <= mstatus_mpie;
            mstatus_mpie <= 1'b1;
        end

        if (rst) begin
            mstatus_mie <= 1'b0;
            mstatus_mpie <= 1'b0;
            mstatus_fs <= 2'd0;
            fp_off <= 1'b1;
            enabled <= '0;
            pending <= '0;
            wake <= 1'b0;
            interrupt_pending <= 1'b0;
            mtvec <= '0;
            mscratch <= '0;
            mepc <= '0;
            mcause <= '0;
            mtval <= '0;
            mcycle <= '0;
            minstret <= '0;
            retired_q <= '0;
            stop_cycle <= 1'b0;
            stop_instret <= 1'b0;
            fflags <= '0;
            frm <= '0;
            frm_reserved <= 1'b0;
        end
    end
endmodule
