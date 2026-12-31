`ifndef NOVA_DCACHE_IF_VH
`define NOVA_DCACHE_IF_VH

// High-performance 64-bit coherent data cache interface with optional 2nd
// read-only hit port for superscalar / OoO cores.
//
// Primary port (Port 0):
//   - req_valid & req_ready handshake captures a load, store, atomic (LR/SC/AMO),
//     FENCE (drain store buffer), clean (FENCE.I: write back dirty lines to RAM),
//     or halt (terminal write-back scan).
//   - On a cache hit, resp_valid asserts on the next rising edge (1-cycle BRAM hit).
//   - On a miss, uncached MMIO/ROM, or atomic, req_ready stays low until resp_valid.
//   - size: 2'b00=byte, 2'b01=half, 2'b10=word, 2'b11=dword (64-bit).
//   - req_wdata / resp_rdata are low-packed (byte in [7:0], half in [15:0],
//     word in [31:0], dword in [63:0]; resp_rdata is zero-extended).
//
// Secondary fast read-only hit port (Port 1, active when DUAL_READ=1):
//   - Presents req2_valid, req2_addr, req2_size on edge T.
//   - On edge T+1: resp2_valid=1 if accepted; resp2_hit=1 with resp2_rdata if L1D hit
//     without store-buffer conflict, else resp2_hit=0 (core replays on Port 0).
interface nova_dcache_if;
    logic        req_valid;
    logic        req_ready;
    logic        req_write;
    logic        req_atomic;
    logic [4:0]  req_lsu_op;   // nova_pkg::lsu_op_t
    logic [31:0] req_addr;
    logic [1:0]  req_size;
    logic [63:0] req_wdata;
    logic        squash_miss;  // Registered Slot-0 branch mispredict squash for speculative Slot-1 LSU

    logic        resp_valid;
    logic        resp_fault;
    logic [63:0] resp_rdata;

    logic        fence_req;    // Ordinary FENCE: drain store buffer into coherent L1D
    logic        fence_done;
    logic        clean_req;    // FENCE.I: drain SB + write back all dirty lines to RAM
    logic        clean_done;
    logic        halt_req;     // Terminal flush: drain SB + write back all dirty lines
    logic        flushed;

    logic        wb_failed;
    logic [31:0] wb_failed_line;

    // Optional second read-only hit port (for nova_big dual-load)
    logic        req2_valid;
    logic [31:0] req2_addr;
    logic [1:0]  req2_size;
    logic        resp2_valid;
    logic        resp2_hit;
    logic [63:0] resp2_rdata;

    modport hart (
        output req_valid, req_write, req_atomic, req_lsu_op, req_addr, req_size, req_wdata,
               squash_miss, fence_req, clean_req, halt_req,
               req2_valid, req2_addr, req2_size,
        input  req_ready, resp_valid, resp_fault, resp_rdata,
               fence_done, clean_done, flushed, wb_failed, wb_failed_line,
               resp2_valid, resp2_hit, resp2_rdata
    );
    modport cache (
        input  req_valid, req_write, req_atomic, req_lsu_op, req_addr, req_size, req_wdata,
               squash_miss, fence_req, clean_req, halt_req,
               req2_valid, req2_addr, req2_size,
        output req_ready, resp_valid, resp_fault, resp_rdata,
               fence_done, clean_done, flushed, wb_failed, wb_failed_line,
               resp2_valid, resp2_hit, resp2_rdata
    );
endinterface
`endif
