`ifndef PHOENIX_ICACHE_UARCH_PKG_VH
`define PHOENIX_ICACHE_UARCH_PKG_VH
`include "icache_config.vh"

package icache_uarch_pkg;
`ifdef PRISM_ICACHE_IIDX_W
    localparam int IIDX_W = `PRISM_ICACHE_IIDX_W;
`else
    localparam int IIDX_W = 9;
`endif

`ifdef PRISM_ICACHE_IWAYS
    localparam int IWAYS = `PRISM_ICACHE_IWAYS;
`else
    localparam int IWAYS = 2;
`endif

`ifdef PRISM_ICACHE_ILINE_BYTES
    localparam int ILINE_BYTES = `PRISM_ICACHE_ILINE_BYTES;
`else
    localparam int ILINE_BYTES = 32;
`endif
endpackage
`endif
