`ifndef VORTEX_BUS_PKG_VH
`define VORTEX_BUS_PKG_VH

// Shared types and constants for the Vortex 256-bit 4-bank directory-coherent memory fabric.
package vortex_bus_pkg;
    localparam int VLINE_BYTES = 32;
    localparam int VLINE_BITS  = 256;
    localparam int VBANK_COUNT = 4;

    typedef enum logic [2:0] {
        VREQ_NONE        = 3'd0,
        VREQ_IFETCH      = 3'd1, // 32B instruction line fill (RAM or ROM)
        VREQ_GET_S       = 3'd2, // 32B coherent shared read (may return E or S)
        VREQ_GET_M       = 3'd3, // 32B coherent exclusive/modified read
        VREQ_UPGR        = 3'd4, // S->M ownership upgrade (auto-promotes to GET_M on race)
        VREQ_WB          = 3'd5, // 32B dirty writeback to RAM
        VREQ_UNCACHED_RD = 3'd6, // 64-bit uncached read (MMIO / ROM / fault)
        VREQ_UNCACHED_WR = 3'd7  // 64-bit uncached write (MMIO / fault)
    } vreq_op_t;

    typedef enum logic [1:0] {
        VSNOOP_NONE = 2'd0,
        VSNOOP_RD   = 2'd1, // Downgrade M/E->S; supply dirty line if M
        VSNOOP_INV  = 2'd2  // Invalidate M/E/S->I; supply dirty line if M
    } vsnoop_cmd_t;

    typedef enum logic [1:0] {
        MESI_I = 2'd0,
        MESI_S = 2'd1,
        MESI_E = 2'd2,
        MESI_M = 2'd3
    } mesi_state_t;
endpackage
`endif
