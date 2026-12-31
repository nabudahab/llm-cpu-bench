`ifndef VORTEX_BUS_IF_VH
`define VORTEX_BUS_IF_VH
`include "vortex_bus_pkg.vh"

// Tile-to-fabric 256-bit coherent request/response + independent snoop channel.
// Request channel: tile holds req_valid and payload stable until resp_valid pulses
// for one rising clk edge. Snoop channel: completely independent of request channel;
// tile always answers snoop_valid with a one-cycle snoop_ack pulse in bounded cycles.
interface vortex_tile_bus_if;
    import vortex_bus_pkg::*;

    // Channel A: Tile -> Fabric Request / Fabric -> Tile Response
    logic                 req_valid;
    vreq_op_t             req_op;
    logic [31:0]          req_addr;
    logic [VLINE_BITS-1:0] req_wdata;
    logic [7:0]           req_mask;

    logic                 resp_valid;
    logic [VLINE_BITS-1:0] resp_data;
    logic                 resp_shared;
    logic                 resp_refill;
    logic                 resp_error;

    // Channel B: Fabric -> Tile Snoop / Tile -> Fabric Snoop Ack
    logic                 snoop_valid;
    vsnoop_cmd_t          snoop_cmd;
    logic [31:0]          snoop_addr;

    logic                 snoop_ack;
    logic                 snoop_dirty;
    logic [VLINE_BITS-1:0] snoop_data;

    modport tile (
        output req_valid, req_op, req_addr, req_wdata, req_mask,
               snoop_ack, snoop_dirty, snoop_data,
        input  resp_valid, resp_data, resp_shared, resp_refill, resp_error,
               snoop_valid, snoop_cmd, snoop_addr
    );

    modport fabric (
        input  req_valid, req_op, req_addr, req_wdata, req_mask,
               snoop_ack, snoop_dirty, snoop_data,
        output resp_valid, resp_data, resp_shared, resp_refill, resp_error,
               snoop_valid, snoop_cmd, snoop_addr
    );
endinterface

// Direct 256-bit bank port between one vortex_dir_bank and one bank of vortex_ram.
// Read latency is 2 clk edges (BRAM array read + registered output stage for 200+ MHz).
interface vortex_ram_bank_if;
    import vortex_bus_pkg::*;

    logic                  en;
    logic                  we;
    logic [12:0]           row;
    logic [VLINE_BITS-1:0] wdata;
    logic [VLINE_BITS-1:0] rdata;

    modport requester (
        output en, we, row, wdata,
        input  rdata
    );

    modport target (
        input  en, we, row, wdata,
        output rdata
    );
endinterface

// Cluster-shared FPU channel connecting all tiles to vortex_shared_fpu.
// Worker tiles (req_direct = 0) use the req_valid/req_ready handshake and
// receive a 1-cycle resp_valid pulse. A direct-priority OoO tile (req_direct = 1,
// client 0) drives the shared CVT/FMA32/FMA64/DIVSQRT units directly with zero
// arbitration latency and reads their pipelined outputs via cvt_*/f32_*/f64_*/fdiv_*.
interface vortex_fpu_if;
    logic        req_direct;       // 1 = zero-latency direct priority client (Hart 0); 0 = arbitrated worker
    logic        req_valid;
    logic        req_ready;
    logic        req_flush;        // Direct client only: flush in-flight DIVSQRT owned by client 0
    logic        req_fdiv_reserve; // Direct client only: client 0 is issuing DIVSQRT next cycle
    logic [2:0]  req_kind;         // 0=CVT, 1=FMA32, 2=FMA64, 3=DIVSQRT, 4=MISC
    logic [4:0]  req_subop;        // fpu_subop_t, fma_op_t, or [0]=is_sqrt
    logic        req_double;
    logic [2:0]  req_rm;
    logic [63:0] req_fs1;
    logic [63:0] req_fs2;
    logic [63:0] req_fs3;          // For MISC: [31:0]=rs2_int, [36:32]=fli_idx
    logic [31:0] req_rs1;

    // Arbitrated worker response channel
    logic        resp_valid;
    logic [63:0] resp_fp;
    logic [31:0] resp_int;
    logic [4:0]  resp_fflags;

    // Direct client pipelined unit outputs
    logic [63:0] cvt_fp;
    logic [31:0] cvt_int;
    logic [4:0]  cvt_fflags;
    logic [63:0] f32_fp;
    logic [4:0]  f32_fflags;
    logic [63:0] f64_fp;
    logic [4:0]  f64_fflags;
    logic        fdiv_busy;
    logic        fdiv_done;
    logic [63:0] fdiv_fp;
    logic [4:0]  fdiv_fflags;

    modport tile (
        output req_direct, req_valid, req_flush, req_fdiv_reserve,
               req_kind, req_subop, req_double, req_rm,
               req_fs1, req_fs2, req_fs3, req_rs1,
        input  req_ready, resp_valid, resp_fp, resp_int, resp_fflags,
               cvt_fp, cvt_int, cvt_fflags, f32_fp, f32_fflags, f64_fp, f64_fflags,
               fdiv_busy, fdiv_done, fdiv_fp, fdiv_fflags
    );

    modport fpu (
        input  req_direct, req_valid, req_flush, req_fdiv_reserve,
               req_kind, req_subop, req_double, req_rm,
               req_fs1, req_fs2, req_fs3, req_rs1,
        output req_ready, resp_valid, resp_fp, resp_int, resp_fflags,
               cvt_fp, cvt_int, cvt_fflags, f32_fp, f32_fflags, f64_fp, f64_fflags,
               fdiv_busy, fdiv_done, fdiv_fp, fdiv_fflags
    );
endinterface
`endif
