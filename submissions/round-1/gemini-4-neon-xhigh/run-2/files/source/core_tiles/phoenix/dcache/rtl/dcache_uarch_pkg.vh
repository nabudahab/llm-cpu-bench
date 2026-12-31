`ifndef PHOENIX_DCACHE_UARCH_PKG_VH
`define PHOENIX_DCACHE_UARCH_PKG_VH
`include "dcache_config.vh"

package dcache_uarch_pkg;
`ifdef PRISM_DCACHE_DIDX_W
    localparam int DIDX_W = `PRISM_DCACHE_DIDX_W;
`else
    localparam int DIDX_W = 9;
`endif

`ifdef PRISM_DCACHE_DWAYS
    localparam int DWAYS = `PRISM_DCACHE_DWAYS;
`else
    localparam int DWAYS = 2;
`endif

`ifdef PRISM_DCACHE_DLINE_BYTES
    localparam int DLINE_BYTES = `PRISM_DCACHE_DLINE_BYTES;
`else
    localparam int DLINE_BYTES = 32;
`endif

`ifdef PRISM_DCACHE_SB_DEPTH
    localparam int SB_DEPTH = `PRISM_DCACHE_SB_DEPTH;
`else
    localparam int SB_DEPTH = 8;
`endif
endpackage
`endif
