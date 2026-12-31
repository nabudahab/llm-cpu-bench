`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "riscv_pkg.vh"
`include "core_memory_pkg.vh"
`include "core_config.vh"

// Phoenix core ISA and microarchitecture configuration package.
// Consumes generated core_config.vh macros and exposes Prism's ISA derivation
// constants (ISA_MARCH, ISA_EXTENSIONS, ISA_CUSTOM_EXTENSIONS, RESERVATION_BYTES).
package core_uarch_pkg;
    import riscv_pkg::*;

    localparam string ISA_MARCH = "rv32imafdcb_zicsr_zifencei_zicond_zcb_zfa";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    // MISA bits: I(8) M(12) A(0) F(5) D(3) C(2) B(1) = 0x000112F
    localparam logic [25:0] ISA_EXTENSIONS = 26'h000112F;

    localparam bit C_EXTENSION = 1'b1;
    localparam bit M_EXTENSION = 1'b1;
    localparam bit A_EXTENSION = 1'b1;
    localparam bit F_EXTENSION = 1'b1;
    localparam bit D_EXTENSION = 1'b1;
    localparam bit B_EXTENSION = 1'b1;
    localparam bit ZICOND_EXTENSION = 1'b1;
    localparam bit ZCB_EXTENSION = 1'b1;
    localparam bit ZFA_EXTENSION = 1'b1;

    localparam int RESERVATION_BYTES = 32;

`ifdef PRISM_CORE_BTB_BITS
    localparam int BTB_BITS = `PRISM_CORE_BTB_BITS;
`else
    localparam int BTB_BITS = 9;
`endif

`ifdef PRISM_CORE_BASE_BITS
    localparam int BASE_BITS = `PRISM_CORE_BASE_BITS;
`else
    localparam int BASE_BITS = 11;
`endif

`ifdef PRISM_CORE_TAG_BITS
    localparam int TAG_BITS = `PRISM_CORE_TAG_BITS;
`else
    localparam int TAG_BITS = 10;
`endif

`ifdef PRISM_CORE_OOO_MODE
    localparam bit OOO_MODE = `PRISM_CORE_OOO_MODE;
`else
    localparam bit OOO_MODE = 1'b0;
`endif

`ifdef PRISM_CORE_DUAL_ISSUE
    localparam bit DUAL_ISSUE = `PRISM_CORE_DUAL_ISSUE;
`else
    localparam bit DUAL_ISSUE = 1'b1;
`endif

`ifdef PRISM_CORE_SHARED_FPU
    localparam bit SHARED_FPU = `PRISM_CORE_SHARED_FPU;
`else
    localparam bit SHARED_FPU = 1'b0;
`endif

`ifdef PRISM_CORE_RAS_DEPTH
    localparam int RAS_DEPTH = `PRISM_CORE_RAS_DEPTH;
`else
    localparam int RAS_DEPTH = 16;
`endif

`ifdef PRISM_CORE_DIV_RADIX2
    localparam bit DIV_RADIX2 = `PRISM_CORE_DIV_RADIX2;
`else
    localparam bit DIV_RADIX2 = 1'b0;
`endif

`ifdef PRISM_CORE_SIMPLE_BPU
    localparam bit SIMPLE_BPU = `PRISM_CORE_SIMPLE_BPU;
`else
    localparam bit SIMPLE_BPU = 1'b0;
`endif
endpackage
`endif
