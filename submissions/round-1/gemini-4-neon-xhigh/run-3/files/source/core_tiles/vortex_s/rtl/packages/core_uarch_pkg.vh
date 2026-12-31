`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "core_config.vh"

// Vortex-S microarchitecture and ISA package consumed by Prism's build system.
package core_uarch_pkg;
    localparam string ISA_MARCH = "rv32imafdc_zicsr_zifencei_zba_zbb_zbc_zbs_zbkb_zicond_zfa_zcb_zihintpause";
    // Single-letter MISA bits: I(8), M(12), A(0), F(5), D(3), C(2) -> 26'h000112d
    localparam logic [25:0] ISA_EXTENSIONS = 26'h000112d;
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam int RESERVATION_BYTES = 32;
endpackage
`endif
