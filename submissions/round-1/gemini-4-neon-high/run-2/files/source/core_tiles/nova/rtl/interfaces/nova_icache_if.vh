`ifndef NOVA_ICACHE_IF_VH
`define NOVA_ICACHE_IF_VH
`include "riscv_pkg.vh"

// Synchronous 64-bit pipelined instruction cache interface.
// Stage F0 drives req_valid and 8-byte-aligned req_addr on rising clk.
// Stage F1 (next cycle) receives resp_valid (hit), resp_data (64-bit), or resp_fault.
// While resp_stall is high (miss refill in progress), the requester holds req_addr
// or cancels by asserting req_kill (redirect during miss finishes the bus beat
// without installing a stale response for the cancelled lookup).
// invalidate flushes all valid bits in one cycle once any in-flight refill beat ends.
interface nova_icache_if;
    import riscv_pkg::*;

    logic        req_valid;
    word_t       req_addr;       // 8-byte aligned fetch beat address
    logic        req_ready;      // Cache can accept a new F0 lookup this edge
    logic        resp_valid;     // F1 lookup hit and resp_data is valid
    logic        resp_fault;     // F1 lookup faulted (access error)
    logic [63:0] resp_data;      // 64-bit aligned instruction beat
    word_t       resp_addr;      // 8-byte aligned address of F1 response
    logic        invalidate;
    logic        invalidate_done;

    modport hart (
        output req_valid, req_addr, invalidate,
        input  req_ready, resp_valid, resp_fault, resp_data, resp_addr, invalidate_done
    );

    modport cache (
        input  req_valid, req_addr, invalidate,
        output req_ready, resp_valid, resp_fault, resp_data, resp_addr, invalidate_done
    );
endinterface
`endif
