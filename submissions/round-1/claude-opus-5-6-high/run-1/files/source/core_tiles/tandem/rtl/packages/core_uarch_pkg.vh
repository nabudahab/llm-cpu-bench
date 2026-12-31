`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "core_config.vh"

// Architecture that Tandem implements. The RTL fixes every constant here; the
// core manifest's isa may request a subset for the compiler.
package core_uarch_pkg;
    localparam string ISA_MARCH = "rv32imafd_zicsr_zifencei_zicond_zba_zbb_zbs";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    // MISA bits of A, D, F, I and M.
    localparam logic [25:0] ISA_EXTENSIONS =
        (26'd1 << 0) | (26'd1 << 3) | (26'd1 << 5) | (26'd1 << 8) | (26'd1 << 12);
endpackage
`endif
