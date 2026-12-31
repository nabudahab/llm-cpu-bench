`ifndef FAST_SNOOP_UARCH_PKG_VH
`define FAST_SNOOP_UARCH_PKG_VH
`include "fabric_config.vh"

package fast_snoop_uarch_pkg;
    typedef enum logic {
        FROM_MEMORY,
        FROM_PEER
    } clean_line_source_t;

    localparam clean_line_source_t CLEAN_LINE_SOURCE = `PRISM_FABRIC_CLEAN_LINE_SOURCE;
    localparam bit REGISTERED_REQUEST  = `PRISM_FABRIC_REGISTERED_REQUEST;
    localparam bit REGISTERED_RESPONSE = `PRISM_FABRIC_REGISTERED_RESPONSE;
endpackage
`endif
