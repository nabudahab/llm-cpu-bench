`ifndef NOVA_ICACHE_IF_VH
`define NOVA_ICACHE_IF_VH

// High-bandwidth 128-bit instruction cache interface (1-cycle synchronous BRAM hit).
// The core drives req_valid and req_addr[31:0] (16-byte aligned block req_addr[31:4]).
// On a rising clk edge with req_valid && req_ready, the cache captures the lookup
// and returns resp_valid with 128 bits of instruction data (or resp_fault) on the
// following cycle for a hit, or after refilling the 32-byte line on a miss.
// Raising req_cancel aborts an in-flight miss response (any active fabric beat
// still completes cleanly per cache_fabric_if.vh before accepting the next lookup).
// Hold invalidate until invalidate_done, then release for at least one cycle.
interface nova_icache_if;
    logic         req_valid;
    logic         req_ready;
    logic [31:0]  req_addr;
    logic         req_cancel;      // Redirect discards pending miss reply
    logic         resp_valid;
    logic         resp_fault;
    logic [127:0] resp_data;
    logic         invalidate;
    logic         invalidate_done;

    modport hart (
        output req_valid, req_addr, req_cancel, invalidate,
        input  req_ready, resp_valid, resp_fault, resp_data, invalidate_done
    );
    modport cache (
        input  req_valid, req_addr, req_cancel, invalidate,
        output req_ready, resp_valid, resp_fault, resp_data, invalidate_done
    );
endinterface
`endif
