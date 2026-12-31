`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "core_memory_pkg.vh"
package core_uarch_pkg;
    // MISA: A(0) | B(1) | D(3) | F(5) | I(8) | M(12)
    localparam logic [25:0] ISA_EXTENSIONS = (26'd1 << 0) | (26'd1 << 1) |
                                             (26'd1 << 3) | (26'd1 << 5) |
                                             (26'd1 << 8) | (26'd1 << 12);
    localparam string ISA_MARCH = "rv32imafdb_zicsr_zifencei_zicond";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
endpackage
`endif
