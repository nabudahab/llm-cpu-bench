`include "riscv_pkg.vh"

// Machine CSRs of one hart. slow_unit owns the only access port and uses it
// while the pipeline is empty, so reads and writes need no forwarding.
//
// read_data and exists follow address by one clk edge. write replaces the CSR
// at address; it wins over the counter increment of the same edge. trap_enter
// saves the interrupted state, mret restores it. irq inputs are synchronous
// levels. interrupt and wake are registered: interrupt means that an enabled
// interrupt must be taken, wake that one is pending whatever mstatus.MIE says.
//
// Fixed values: MPP is 3 (machine mode only), mtvec keeps direct and vectored
// mode, and the ID, environment and hardware-performance registers read zero.
module tandem_csr #(
    parameter logic [31:0] HART_ID = 0,
    parameter logic [25:0] EXTENSIONS = 0
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,

    input logic [11:0] address,
    output logic [31:0] read_data,
    output logic exists,
    input logic write,
    input logic [31:0] write_data,

    input logic trap_enter,
    input logic [31:0] trap_pc,
    input logic [31:0] trap_cause,
    input logic [31:0] trap_value,
    input logic mret,
    output logic [31:0] mepc,
    output logic [31:0] trap_vector, // handler address for trap_cause
    output logic interrupt,
    output logic wake,
    output logic [31:0] interrupt_cause,

    input logic [1:0] retired,   // instructions retired this cycle
    input logic [4:0] raised,    // fflags set by completed fp instructions
    input logic fp_written,      // an f register was written
    output logic fp_off,
    output logic [2:0] frm
);
    logic mie_global;
    logic mpie;
    logic [1:0] fs; // floating-point state: 0 off, 3 dirty
    logic [2:0] enable; // external, timer, software
    logic [2:0] pending;
    logic [31:2] mtvec_base;
    logic mtvec_vectored;
    logic [31:0] mscratch;
    logic [31:0] mcause;
    logic [31:0] mtval;
    logic inhibit_cycle;
    logic inhibit_instret;
    logic [63:0] mcycle;
    logic [63:0] minstret;
    logic [4:0] fflags;
    assign fp_off = fs == 2'd0;
    assign trap_vector = {mtvec_base, 2'b00} +
        (mtvec_vectored && trap_cause[31] ? {26'b0, trap_cause[3:0], 2'b00} : 32'd0);

    always_ff @(posedge clk) begin
        exists <= 1'b1;
        read_data <= '0;
        case (address)
            12'h001: begin
                read_data[4:0] <= fflags;
                exists <= !fp_off;
            end

            12'h002: begin
                read_data[2:0] <= frm;
                exists <= !fp_off;
            end

            12'h003: begin
                read_data[7:0] <= {frm, fflags};
                exists <= !fp_off;
            end

            12'h300: begin // mstatus: SD, FS, MPP, MPIE, MIE
                read_data <= {&fs, 16'b0, fs, 2'b11, 3'b0, mpie, 3'b0, mie_global, 3'b0};
            end

            12'h301: begin // misa
                read_data <= {2'b01, 4'b0, EXTENSIONS};
            end

            12'h304: begin // mie
                read_data <= {20'b0, enable[2], 3'b0, enable[1], 3'b0, enable[0], 3'b0};
            end

            12'h305: begin // mtvec
                read_data <= {mtvec_base, 1'b0, mtvec_vectored};
            end

            12'h320: begin // mcountinhibit
                read_data <= {29'b0, inhibit_instret, 1'b0, inhibit_cycle};
            end

            12'h340: begin // mscratch
                read_data <= mscratch;
            end

            12'h341: begin // mepc
                read_data <= mepc;
            end

            12'h342: begin // mcause
                read_data <= mcause;
            end

            12'h343: begin // mtval
                read_data <= mtval;
            end

            12'h344: begin // mip
                read_data <= {20'b0, pending[2], 3'b0, pending[1], 3'b0, pending[0], 3'b0};
            end

            12'hb00, 12'hc00: begin // mcycle, cycle
                read_data <= mcycle[31:0];
            end

            12'hb80, 12'hc80: begin // mcycleh, cycleh
                read_data <= mcycle[63:32];
            end

            12'hb02, 12'hc02: begin // minstret, instret
                read_data <= minstret[31:0];
            end

            12'hb82, 12'hc82: begin // minstreth, instreth
                read_data <= minstret[63:32];
            end

            12'hf14: begin // mhartid
                read_data <= HART_ID;
            end

            // mcounteren, menvcfg, mstatush, menvcfgh, the write-back error
            // record of cached cores, mvendorid, marchid, mimpid, mconfigptr
            12'h306, 12'h30a, 12'h310, 12'h31a, 12'h7c0, 12'hf11, 12'hf12, 12'hf13, 12'hf15: begin
                read_data <= '0;
            end

            default: begin
                // mhpmevent3-31, mhpmcounter3-31 and mhpmcounter3h-31h
                exists <= address[4:0] >= 5'd3 && address[11:5] inside {7'h19, 7'h58, 7'h5c};
            end
        endcase
    end

    logic [63:0] cycle_next;
    logic [63:0] instret_next;
    assign cycle_next = mcycle + 64'(!inhibit_cycle);
    assign instret_next = minstret + (inhibit_instret ? 64'd0 : 64'(retired));
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mie_global <= 1'b0;
            mpie <= 1'b0;
            fs <= 2'd3;
            enable <= '0;
            pending <= '0;
            mtvec_base <= '0;
            mtvec_vectored <= 1'b0;
            mscratch <= '0;
            mepc <= '0;
            mcause <= '0;
            mtval <= '0;
            inhibit_cycle <= 1'b0;
            inhibit_instret <= 1'b0;
            mcycle <= '0;
            minstret <= '0;
            fflags <= '0;
            frm <= '0;
            interrupt <= 1'b0;
            wake <= 1'b0;
            interrupt_cause <= '0;
        end
        else begin
            pending <= {external_irq, timer_irq, soft_irq};
            wake <= |(pending & enable);
            interrupt <= mie_global && |(pending & enable);
            interrupt_cause <= {1'b1, 27'b0, pending[2] && enable[2] ? 4'd11 : pending[0] && enable[0] ? 4'd3 : 4'd7};
            mcycle <= cycle_next;
            minstret <= instret_next;
            fflags <= fflags | raised;
            if (fp_written || raised != '0) begin
                fs <= 2'd3;
            end
            if (write) begin
                case (address)
                    12'h001: begin
                        fflags <= write_data[4:0];
                        fs <= 2'd3;
                    end

                    12'h002: begin
                        frm <= write_data[2:0];
                        fs <= 2'd3;
                    end

                    12'h003: begin
                        {frm, fflags} <= write_data[7:0];
                        fs <= 2'd3;
                    end

                    12'h300: begin
                        mie_global <= write_data[3];
                        mpie <= write_data[7];
                        fs <= write_data[14:13];
                    end

                    12'h304: begin
                        enable <= {write_data[11], write_data[7], write_data[3]};
                    end

                    12'h305: begin
                        mtvec_base <= write_data[31:2];
                        mtvec_vectored <= write_data[0];
                    end

                    12'h320: begin
                        inhibit_cycle <= write_data[0];
                        inhibit_instret <= write_data[2];
                    end

                    12'h340: begin
                        mscratch <= write_data;
                    end

                    12'h341: begin
                        mepc <= {write_data[31:2], 2'b00};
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
                        ;
                    end
                endcase
            end
            if (trap_enter) begin
                mepc <= {trap_pc[31:2], 2'b00};
                mcause <= trap_cause;
                mtval <= trap_value;
                mpie <= mie_global;
                mie_global <= 1'b0;
            end
            if (mret) begin
                mie_global <= mpie;
                mpie <= 1'b1;
            end
        end
    end
endmodule
