`ifndef NOVA_ICACHE_PKG_VH
`define NOVA_ICACHE_PKG_VH
`include "icache_config.vh"

package nova_icache_pkg;
    localparam int IIDX_W      = `PRISM_ICACHE_IIDX_W;
    localparam int IWAYS       = `PRISM_ICACHE_IWAYS;
    localparam int ILINE_BYTES = `PRISM_ICACHE_ILINE_BYTES;
endpackage
`endif
