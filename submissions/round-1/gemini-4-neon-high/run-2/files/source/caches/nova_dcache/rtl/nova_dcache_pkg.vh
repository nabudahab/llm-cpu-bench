`ifndef NOVA_DCACHE_PKG_VH
`define NOVA_DCACHE_PKG_VH
`include "dcache_config.vh"
`include "coherence_pkg.vh"

package nova_dcache_pkg;
    localparam int DIDX_W      = `PRISM_DCACHE_DIDX_W;
    localparam int DWAYS       = `PRISM_DCACHE_DWAYS;
    localparam int DLINE_BYTES = `PRISM_DCACHE_DLINE_BYTES;
    localparam coherence_pkg::coherence_protocol_t COHERENCE_PROTOCOL = coherence_pkg::`PRISM_DCACHE_COHERENCE_PROTOCOL;
endpackage
`endif
