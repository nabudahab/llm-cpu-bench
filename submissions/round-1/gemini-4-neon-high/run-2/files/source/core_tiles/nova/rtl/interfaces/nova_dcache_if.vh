`ifndef NOVA_DCACHE_IF_VH
`define NOVA_DCACHE_IF_VH
`include "riscv_pkg.vh"
`include "nova_pkg.vh"

// Synchronous 64-bit coherent data cache interface.
// Supports 1, 2, 4, and 8-byte loads and stores (LB/LH/LW/FLD, SB/SH/SW/FSD),
// line locking for atomic sequences (LR/SC/AMO), snoop notifications for
// reservation invalidation, store-queue drain (fence), dirty clean (fence.i),
// and terminal halt cleanup.
// Request channel: raise req_valid with req_write, req_size, req_addr, req_wdata.
// Hold stable until resp_valid or resp_fault rises on a clk edge (1-cycle hit
// latency from accepted request: request presented in cycle T -> BRAM read at
// edge T -> hit/data returned in cycle T+1, pipelined 1/cycle!).
interface nova_dcache_if;
    import riscv_pkg::*;
    import nova_pkg::*;

    // Request presentation (Stage M0)
    logic           req_valid;
    logic           req_write;
    nova_mem_size_t req_size;
    word_t          req_addr;      // Byte address (naturally aligned)
    logic [63:0]    req_wdata;     // Low-aligned write data
    logic           req_ready;     // Cache accepts M0 request at this rising edge

    // Response (Stage M1, 1 cycle after accepted M0 for hit, or after miss refill)
    logic           resp_valid;    // Accepted request completed cleanly
    logic           resp_fault;    // Accepted request completed with access fault
    logic [63:0]    resp_rdata;    // Low-aligned zero-extended read data

    // Atomic line lock (same semantics as Prism dcache_if)
    logic           lock;
    word_t          lock_addr;
    logic           lock_wait;

    // Coherence snoop observation for LR/SC reservation invalidation
    logic           snooped;
    word_t          snooped_addr;

    // Maintenance and errors
    logic           drain_sq;      // FENCE: drain private store queue into D-cache
    logic           drain_sq_done;
    logic           clean;         // FENCE.I: drain SQ and writeback all dirty lines
    logic           clean_done;
    logic           halt;          // Terminal flush on simulation WFI stop
    logic           flushed;
    logic           writeback_failed;
    word_t          writeback_failed_line;

    modport hart (
        output req_valid, req_write, req_size, req_addr, req_wdata,
               lock, lock_addr, drain_sq, clean, halt,
        input  req_ready, resp_valid, resp_fault, resp_rdata,
               lock_wait, snooped, snooped_addr,
               drain_sq_done, clean_done, flushed,
               writeback_failed, writeback_failed_line
    );

    modport cache (
        input  req_valid, req_write, req_size, req_addr, req_wdata,
               lock, lock_addr, drain_sq, clean, halt,
        output req_ready, resp_valid, resp_fault, resp_rdata,
               lock_wait, snooped, snooped_addr,
               drain_sq_done, clean_done, flushed,
               writeback_failed, writeback_failed_line
    );
endinterface
`endif
