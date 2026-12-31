`ifndef NOVA_MINI_CORE_UARCH_PKG_VH
`define NOVA_MINI_CORE_UARCH_PKG_VH
`include "core_config.vh"

package core_uarch_pkg;
    localparam string ISA_MARCH =
        "rv32imafdc_zba_zbb_zbc_zbkb_zbs_zcb_zfa_zicond_zicsr_zifencei";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam logic [25:0] ISA_EXTENSIONS = 26'h000112d;
    localparam int RESERVATION_BYTES = 4;
endpackage

`endif
