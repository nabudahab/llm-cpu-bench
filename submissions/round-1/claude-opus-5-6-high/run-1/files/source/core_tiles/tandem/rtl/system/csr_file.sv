// Machine-mode CSRs of a hart with F and D. read_data and exists answer for
// address combinationally; write applies write_data at the clock edge, below
// trap and mret in priority. Fields outside those listed read zero:
//   mstatus  MIE, MPIE, MPP (fixed at machine), FS and SD
//   mie, mip  MSI, MTI, MEI
//   mtvec    direct mode
// mcounteren, menvcfg, mcountinhibit and the ID registers read zero.
module csr_file #(
    parameter logic [31:0] HART_ID = 0,
    parameter logic [25:0] EXTENSIONS = 0 // misa
) (
    input logic clk,
    input logic n_rst,
    input logic [11:0] address,
    output logic [31:0] read_data,
    output logic exists, // the address is implemented and accessible
    input logic write,
    input logic [31:0] write_data,
    input logic trap,
    input logic [31:0] trap_cause,
    input logic [31:2] trap_pc,
    input logic [31:0] trap_value,
    input logic mret,
    input logic [1:0] retired, // instructions to add to minstret
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    input logic float_dirty, // a floating-point register or flag changed
    input logic [4:0] float_flags, // to accumulate
    output logic interrupt, // an enabled interrupt is pending and MIE is set
    output logic wake, // an enabled interrupt is pending
    output logic any_enabled, // mie is not zero
    output logic [31:0] interrupt_cause,
    output logic [31:2] trap_vector,
    output logic [31:2] return_pc,
    output logic float_off,
    output logic [2:0] rounding
);
    logic mie_bit;
    logic mpie_bit;
    logic [1:0] fs;
    logic [2:0] enables; // external, timer, software
    logic [2:0] pending;
    logic [31:2] mtvec;
    logic [31:0] mscratch;
    logic [31:2] mepc;
    logic [31:0] mcause;
    logic [31:0] mtval;
    logic [63:0] mcycle;
    logic [63:0] minstret;
    logic [4:0] fflags;
    logic [2:0] frm;

    assign trap_vector = mtvec;
    assign return_pc = mepc;
    assign rounding = frm;
    assign float_off = fs == 2'd0;
    assign wake = |(enables & pending);
    assign interrupt = mie_bit && wake;
    assign any_enabled = |enables;
    always_comb begin
        if (enables[2] && pending[2]) begin
            interrupt_cause = 32'h8000000b;
        end
        else if (enables[0] && pending[0]) begin
            interrupt_cause = 32'h80000003;
        end
        else begin
            interrupt_cause = 32'h80000007;
        end
    end

    always_comb begin
        exists = 1'b1;
        read_data = '0;
        case (address)
            12'h001: begin
                read_data = {27'b0, fflags};
                exists = !float_off;
            end

            12'h002: begin
                read_data = {29'b0, frm};
                exists = !float_off;
            end

            12'h003: begin
                read_data = {24'b0, frm, fflags};
                exists = !float_off;
            end

            12'h300: begin
                read_data = {&fs, 16'b0, fs, 2'b11, 3'b0, mpie_bit, 3'b0, mie_bit, 3'b0};
            end

            12'h301: begin
                read_data = {2'b01, 4'b0, EXTENSIONS};
            end

            12'h304: begin
                read_data = {20'b0, enables[2], 3'b0, enables[1], 3'b0, enables[0], 3'b0};
            end

            12'h305: begin
                read_data = {mtvec, 2'b00};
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

            // mstatush, mcounteren, menvcfg, menvcfgh, mcountinhibit,
            // mvendorid, marchid, mimpid, mconfigptr
            12'h310, 12'h306, 12'h30a, 12'h31a, 12'h320, 12'hf11, 12'hf12, 12'hf13, 12'hf15: begin
                read_data = '0;
            end

            default: begin
                exists = 1'b0;
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mie_bit <= 1'b0;
            mpie_bit <= 1'b0;
            fs <= 2'd0;
            enables <= '0;
            pending <= '0;
            mtvec <= '0;
            fflags <= '0;
            frm <= '0;
        end
        else begin
            pending <= {external_irq, timer_irq, soft_irq};
            fflags <= fflags | float_flags;
            if (float_dirty) begin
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
                        fflags <= write_data[4:0];
                        frm <= write_data[7:5];
                        fs <= 2'd3;
                    end

                    12'h300: begin
                        mie_bit <= write_data[3];
                        mpie_bit <= write_data[7];
                        fs <= write_data[14:13];
                    end

                    12'h304: begin
                        enables <= {write_data[11], write_data[7], write_data[3]};
                    end

                    12'h305: begin
                        mtvec <= write_data[31:2];
                    end

                    default: begin
                    end
                endcase
            end
            if (trap) begin
                mie_bit <= 1'b0;
                mpie_bit <= mie_bit;
            end
            else if (mret) begin
                mie_bit <= mpie_bit;
                mpie_bit <= 1'b1;
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mscratch <= '0;
            mepc <= '0;
            mcause <= '0;
            mtval <= '0;
        end
        else if (trap) begin
            mepc <= trap_pc;
            mcause <= trap_cause;
            mtval <= trap_value;
        end
        else if (write) begin
            case (address)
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

                default: begin
                end
            endcase
        end
    end

    // The counters carry between halves through a register, which a software
    // write of either half clears.
    logic cycle_carry;
    logic instret_carry;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mcycle <= '0;
            minstret <= '0;
            cycle_carry <= 1'b0;
            instret_carry <= 1'b0;
        end
        else begin
            {cycle_carry, mcycle[31:0]} <= {1'b0, mcycle[31:0]} + 33'd1;
            {instret_carry, minstret[31:0]} <= {1'b0, minstret[31:0]} + 33'(retired);
            mcycle[63:32] <= mcycle[63:32] + 32'(cycle_carry);
            minstret[63:32] <= minstret[63:32] + 32'(instret_carry);
            if (write && address == 12'hb00) begin
                {cycle_carry, mcycle[31:0]} <= {1'b0, write_data};
            end
            if (write && address == 12'hb80) begin
                mcycle[63:32] <= write_data;
            end
            if (write && address == 12'hb02) begin
                {instret_carry, minstret[31:0]} <= {1'b0, write_data};
            end
            if (write && address == 12'hb82) begin
                minstret[63:32] <= write_data;
            end
        end
    end
endmodule
