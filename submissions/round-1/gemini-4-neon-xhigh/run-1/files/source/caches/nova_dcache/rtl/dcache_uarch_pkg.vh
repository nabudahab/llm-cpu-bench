`ifndef DCACHE_UARCH_PKG_VH
`define DCACHE_UARCH_PKG_VH
`include "coherence_pkg.vh"
`include "dcache_config.vh"

package dcache_uarch_pkg;
    parameter int DIDX_W      = `PRISM_DCACHE_DIDX_W;
    parameter int DWAYS       = `PRISM_DCACHE_DWAYS;
    parameter int DLINE_BYTES = `PRISM_DCACHE_DLINE_BYTES;
    parameter bit DUAL_READ   = `PRISM_DCACHE_DUAL_READ;
    parameter coherence_pkg::coherence_protocol_t COHERENCE_PROTOCOL =
        coherence_pkg::`PRISM_DCACHE_COHERENCE_PROTOCOL;
    localparam int DBYT_W     = 2;
    localparam int DBLK_W     = $clog2(DLINE_BYTES) - DBYT_W;
    localparam int DTAG_W     = 32 - DIDX_W - $clog2(DLINE_BYTES);
    localparam int NUM_SETS   = 1 << DIDX_W;
endpackage
`endif
