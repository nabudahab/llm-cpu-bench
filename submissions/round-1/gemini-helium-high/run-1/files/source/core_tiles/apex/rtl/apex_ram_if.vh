`ifndef APEX_RAM_IF_VH
`define APEX_RAM_IF_VH
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Direct banked coherent RAM interface between apex_cluster (harts) and apex_ram.
//
// Read channel (per hart, independent per-bank arbitration, 1 beat/cycle/bank):
//   req_valid    : hart requests a 64-bit aligned beat inside installed RAM.
//   req_addr     : 8-byte aligned byte address (relative to RAM_BASE or physical).
//   req_ready    : bank accepted the request on this rising edge.
//   resp_valid   : 64-bit data arrives 1 cycle after req_valid && req_ready.
//   resp_data    : 64-bit beat data.
//
// Commit channel (per hart, single global serialization arbiter):
//   cmd          : COMMIT_IDLE, COMMIT_WRITE (64-bit masked store), or COMMIT_ATOMIC (LR/SC/AMO).
//   addr         : 8-byte aligned byte address for WRITE, 4-byte aligned for ATOMIC.
//   wdata        : 64-bit write payload (for WRITE) or 32-bit rs2 in [31:0] (for ATOMIC).
//   mask         : 8-bit byte enables (for WRITE).
//   amo_op       : apex_amo_op_t (for ATOMIC).
//   hart_id      : implied by port index.
//   ack          : high for 1 cycle when the command is globally serialized and applied to RAM.
//   rdata        : 32-bit result (old value for LR/AMO, 0=ok/1=fail for SC).
//
// Snoop invalidation broadcast (from apex_ram to ALL harts, 1 per cycle):
//   inv_valid    : high when a COMMIT_WRITE, successful SC, AMO, or external/test_port write commits.
//   inv_addr     : line-aligned (or byte) address of the modified line.
//   inv_src_hart : port index of owning hart (so owner can commit-update instead of invalidate).
//   inv_from_ext : 1 if write came from external/test_port (invalidates ALL harts).
//   inv_wdata    : 64-bit write beat (so owning hart can update resident line in place).
//   inv_mask     : 8-bit byte mask of the write beat.
interface apex_ram_if #(parameter int NUM_HARTS = 8);
    import core_uarch_pkg::*;

    // Per-hart read ports (banked BRAM read access, 1-cycle latency after accept).
    logic [NUM_HARTS-1:0]        rd_valid;
    logic [NUM_HARTS-1:0][31:0]  rd_addr;
    logic [NUM_HARTS-1:0]        rd_ready;
    logic [NUM_HARTS-1:0]        rd_resp_valid;
    logic [NUM_HARTS-1:0][63:0]  rd_resp_data;

    // Per-hart commit ports (strictly serialized writes, LR, SC, AMO).
    apex_commit_cmd_t [NUM_HARTS-1:0] cm_cmd;
    logic [NUM_HARTS-1:0][31:0]       cm_addr;
    logic [NUM_HARTS-1:0][63:0]       cm_wdata;
    logic [NUM_HARTS-1:0][7:0]        cm_mask;
    apex_amo_op_t [NUM_HARTS-1:0]     cm_amo_op;
    logic [NUM_HARTS-1:0]             cm_ack;
    logic [NUM_HARTS-1:0][31:0]       cm_rdata;

    // Global snoop invalidation / commit-update broadcast.
    logic        inv_valid;
    logic [31:0] inv_addr;
    logic [7:0]  inv_src_hart;
    logic        inv_from_ext;
    logic [63:0] inv_wdata;
    logic [7:0]  inv_mask;

    modport cluster (
        output rd_valid, rd_addr, cm_cmd, cm_addr, cm_wdata, cm_mask, cm_amo_op,
        input  rd_ready, rd_resp_valid, rd_resp_data, cm_ack, cm_rdata,
               inv_valid, inv_addr, inv_src_hart, inv_from_ext, inv_wdata, inv_mask
    );

    modport ram (
        input  rd_valid, rd_addr, cm_cmd, cm_addr, cm_wdata, cm_mask, cm_amo_op,
        output rd_ready, rd_resp_valid, rd_resp_data, cm_ack, cm_rdata,
               inv_valid, inv_addr, inv_src_hart, inv_from_ext, inv_wdata, inv_mask
    );
endinterface
`endif
