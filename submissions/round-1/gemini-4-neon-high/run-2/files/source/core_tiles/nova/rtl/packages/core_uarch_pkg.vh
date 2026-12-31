`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "riscv_pkg.vh"
`include "core_memory_pkg.vh"
`include "core_config.vh"

// Nova core ISA declaration, microarchitecture configuration and machine CSR helpers.
package core_uarch_pkg;
    import riscv_pkg::*;

    localparam bit M_EXTENSION = 1'b1;
    localparam bit A_EXTENSION = 1'b1;
    localparam bit F_EXTENSION = 1'b1;
    localparam bit D_EXTENSION = 1'b1;
    localparam bit C_EXTENSION = 1'b1;
    localparam bit B_EXTENSION = 1'b1;
    localparam int REGISTER_COUNT = 32;
    localparam int PC_ZERO_BITS = 1;
    localparam int RESERVATION_BYTES = `PRISM_CORE_RESERVATION_BYTES;
    localparam int ISSUE_LANES = `PRISM_CORE_ISSUE_WIDTH;
    localparam bit OOO_ENABLED = `PRISM_CORE_OOO_ENABLED;
    localparam bit SHARED_FPU = `PRISM_CORE_SHARED_FPU;
    localparam int BHT_INDEX_W = `PRISM_CORE_BHT_INDEX_W;
    localparam int BTB_INDEX_W = `PRISM_CORE_BTB_INDEX_W;
    localparam int RAS_DEPTH = `PRISM_CORE_RAS_DEPTH;
    localparam int ROB_SIZE = `PRISM_CORE_ROB_SIZE;

    // MISA bits: A(0), B(1), C(2), D(3), F(5), I(8), M(12).
    localparam logic [25:0] ISA_EXTENSIONS =
        (26'd1 << 0)  | // A
        (26'd1 << 1)  | // B
        (26'd1 << 2)  | // C
        (26'd1 << 3)  | // D
        (26'd1 << 5)  | // F
        (26'd1 << 8)  | // I
        (26'd1 << 12);  // M

    localparam string ISA_MARCH = "rv32imafdcb_zbc_zbkb_zcb_zicond_zicsr_zifencei";
    localparam string ISA_CUSTOM_EXTENSIONS = "";

    // Floating-point CSR addresses.
    localparam csridx_t CSR_FFLAGS = 12'h001;
    localparam csridx_t CSR_FRM    = 12'h002;
    localparam csridx_t CSR_FCSR   = 12'h003;

    // Machine-mode writable/readable CSR addresses implemented by Nova.
    function automatic logic csr_implemented(input csridx_t address);
        case (address)
            CSR_FFLAGS, CSR_FRM, CSR_FCSR,
            CSR_MSTATUS, CSR_MISA, CSR_MIE, CSR_MTVEC, CSR_MSTATUSH,
            CSR_MSCRATCH, CSR_MEPC, CSR_MCAUSE, CSR_MTVAL, CSR_MIP,
            CSR_MCYCLE, CSR_MINSTRET, CSR_MCYCLEH, CSR_MINSTRETH,
            CSR_MHARTID, CSR_MWBERR,
            12'h306, 12'h30A, 12'h31A, 12'h320, // mcounteren, menvcfg(h), mcountinhibit
            12'hC00, 12'hC02, 12'hC80, 12'hC82, // cycle, instret and high halves
            12'hF11, 12'hF12, 12'hF13, 12'hF15: begin // mvendorid, marchid, mimpid, mconfigptr
                return 1'b1;
            end

            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    function automatic logic csr_is_fp(input csridx_t address);
        return address == CSR_FFLAGS || address == CSR_FRM || address == CSR_FCSR;
    endfunction

    function automatic word_t csr_apply_write(
        input csridx_t address,
        input word_t old_value,
        input word_t write_value
    );
        logic [1:0] fs;
        logic sd;
        case (address)
            CSR_MSTATUS: begin
                fs = write_value[MSTATUS_FS_MSB:MSTATUS_FS_LSB];
                sd = (fs == 2'b11);
                return (write_value & (MSTATUS_MIE_MASK | MSTATUS_MPIE_MASK | MSTATUS_FS_MASK)) |
                       MSTATUS_MPP_MASK | (sd ? MSTATUS_SD_MASK : 32'd0);
            end

            CSR_MSTATUSH: begin
                return 32'd0;
            end

            CSR_MIE: begin
                return write_value & MIE_MACHINE_MASK;
            end

            CSR_MTVEC: begin
                return {write_value[31:2], 2'b00};
            end

            CSR_MEPC: begin
                return {write_value[31:PC_ZERO_BITS], PC_ZERO_BITS'(0)};
            end

            CSR_FFLAGS: begin
                return {27'd0, write_value[4:0]};
            end

            CSR_FRM: begin
                return {29'd0, write_value[2:0]};
            end

            CSR_FCSR: begin
                return {24'd0, write_value[7:0]};
            end

            CSR_MSCRATCH, CSR_MCAUSE, CSR_MTVAL,
            CSR_MCYCLE, CSR_MCYCLEH, CSR_MINSTRET, CSR_MINSTRETH: begin
                return write_value;
            end

            CSR_MWBERR: begin
                return {old_value[31:2], old_value[1:0] & write_value[1:0]};
            end

            default: begin
                return old_value;
            end
        endcase
    endfunction
endpackage
`endif
