`ifndef HART_MEMORY_PKG_VH
`define HART_MEMORY_PKG_VH

// Connection between a hart and its RAM copy in hart_memory.sv.
package hart_memory_pkg;
    // Byte offsets within RAM have 18 bits, so RAM holds at most 256 KiB.
    typedef struct packed {
        logic valid;
        logic [17:2] address;
        logic [63:0] data; // doubleword; a narrower value is on every lane that mask may select
        logic [7:0] mask; // byte lanes; both halves only for a doubleword
        logic reserve; // write nothing and reserve the addressed word for this hart
        logic conditional; // write only if the hart's reservation has survived
    } hart_store_t;
endpackage
`endif
