`ifndef NOVA_BIG_CORE_UARCH_PKG_VH
`define NOVA_BIG_CORE_UARCH_PKG_VH
`include "core_config.vh"

package core_uarch_pkg;
    localparam string ISA_MARCH =
        "rv32imafdc_zba_zbb_zbc_zbkb_zbs_zcb_zfa_zicond_zicsr_zifencei";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam logic [25:0] ISA_EXTENSIONS = 26'h000112d;
    localparam int RESERVATION_BYTES = 4;

    // 3-wide Out-of-Order Superscalar Core parameters (Hart 0), right-sized for XC7A200T
    localparam int ROB_W    = 4;  // 16-entry Reorder Buffer
    localparam int ROB_N    = 1 << ROB_W;
    localparam int PRF_W    = 6;  // 64-entry Integer & FP Physical Register Files (RAM64M)
    localparam int PRF_N    = 1 << PRF_W;
    localparam int INT_IQ_N = 9;  // 9-entry 3-bank Integer/Branch/MulDiv Issue Queue (3x3)
    localparam int FP_IQ_N  = 6;  // 6-entry Floating-Point Issue Queue
    localparam int LDQ_W    = 3;  // 8-entry circular Load Queue (dual-load capable)
    localparam int LDQ_N    = 1 << LDQ_W;
    localparam int STQ_W    = 2;  // 4-entry circular Store Queue
    localparam int STQ_N    = 1 << STQ_W;
    localparam int CKPT_N   = 2;  // 2-entry Branch Checkpoint Stack
    localparam int FQ_W     = 3;  // 8-entry Fetch Queue
    localparam int FQ_N     = 1 << FQ_W;
    localparam int BTB_W    = 8;  // 2-way x 256-set = 512-entry BTB (2 RAMB18E1)
    localparam int GHR_W    = 20; // 20-bit Global History Register for TAGE-lite
endpackage

`endif
