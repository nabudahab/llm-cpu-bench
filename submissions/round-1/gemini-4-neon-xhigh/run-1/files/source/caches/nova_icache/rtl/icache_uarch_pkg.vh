`ifndef ICACHE_UARCH_PKG_VH
`define ICACHE_UARCH_PKG_VH
`include "icache_config.vh"

package icache_uarch_pkg;
    parameter int IIDX_W      = `PRISM_ICACHE_IIDX_W;
    parameter int IWAYS       = `PRISM_ICACHE_IWAYS;
    parameter int ILINE_BYTES = `PRISM_ICACHE_ILINE_BYTES;
    localparam int IBYT_W     = 2;
    localparam int IBLK_W     = $clog2(ILINE_BYTES) - IBYT_W;
    localparam int ITAG_W     = 32 - IIDX_W - $clog2(ILINE_BYTES);
    localparam int NUM_SETS   = 1 << IIDX_W;
endpackage
`endif
