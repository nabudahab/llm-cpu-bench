`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "core_config.vh"

// Architectural ISA constants exported to Prism's software/ISA validation.
package core_uarch_pkg;
    localparam string ISA_MARCH =
        "rv32imafdc_zba_zbb_zbc_zbkb_zbs_zcb_zfa_zicond_zicsr_zifencei";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    // MISA bits: A(0), C(2), D(3), F(5), I(8), M(12) = 26'h000112d
    localparam logic [25:0] ISA_EXTENSIONS = 26'h000112d;
    localparam int RESERVATION_BYTES = 4;
endpackage
`endif
