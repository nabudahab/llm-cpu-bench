`ifndef COHERENT_BUS_IF_VH
`define COHERENT_BUS_IF_VH
`include "riscv_pkg.vh"
`include "memory_bus_pkg.vh"
`include "coherence_pkg.vh"

// Coherence sideband for one tile's cache_fabric_if data channel. Both ports
// share rising clk and asynchronous active-low n_rst with the tile's
// cache_fabric_if.vh channels and the bus. A tile in another clock domain
// connects through tile_fabric_cdc.sv, whose fabric half is the requester here.
// Every data beat, including uncached accesses, uses cache_fabric_if.vh.
//
// An allocating cache drives request to qualify its registered data beat. COHERENT_READ
// (BusRd) and COHERENT_READ_EXCLUSIVE (BusRdX) read LINE_BEATS beats in
// ascending address order, starting at the line base. COHERENT_WRITEBACK
// writes in the same order. Hold request stable for the whole transaction.
// After a nonfinal write-back beat, a requester may hold both data enables
// low until it presents the next beat with data_write. A bus whose manifest
// declares paced_line_beats waits for data_write while it holds the line
// transaction. On other buses, present the next beat immediately.
// COHERENT_NONE identifies a nonallocating data beat or an idle data channel.
// For a nonallocating beat inside cacheable memory, the bus snoops peers and
// writes any dirty line to memory before completing the masked beat there.
// Outside cacheable memory, that beat runs without snoops.
// COHERENT_UPGRADE (BusUpgr) holds both data enables low and
// uses data_address to name a resident line; it completes at the rising edge
// with upgrade_wait = 0. Hold request and address until that edge.
// The bus drives shared on each successful refill completion edge: 1 means
// another cache holds the line. It drives upgrade_wait for ownership requests.
// Tie ALL bus-to-cache inputs to zero in a system with no peer: shared = 0,
// upgrade_wait = 0, lock_wait = 0, snoop_command = SNOOP_NONE and snoop_address = 0. A private
// MSI cache therefore acquires ownership immediately without a data beat.
//
// A bus serves each line transaction atomically through its last beat. No
// snoop reaches its requester between beats. A beat error ends the line
// transaction. A cache may withdraw a request before its first completion
// only on an edge where it handles a snoop; the bus grants it nothing then.
// The bus leaves an idle cycle after each transaction so a held hart access
// or queue drain can complete before another snoop reaches the requester.
//
// The bus drives snoop_command and snoop_address to every peer of a requester.
// SNOOP_READ and SNOOP_INVALIDATE request a lookup of the containing line.
// A peer answers from registers at least one cycle later, even while waiting
// for its own request, and drives SNOOP_PENDING until then. Its lookup edge
// makes a resident line SHARED or INVALID, respectively. It reports the state
// before that edge in snoop_response, holding the answer while the bus holds
// the command. A peer that answers SNOOP_CLEAN or SNOOP_DIRTY presents that
// line in snoop_line with its answer; snoop_line[0] is the low beat and stays
// valid until the peer's next lookup. The bus waits until every peer answers
// other than SNOOP_PENDING, then selects a supplier internally. At most one
// peer may answer SNOOP_DIRTY.
// A cache drives lock with lock_address to keep other requesters' data
// transactions on that line from starting; their write-backs still run. The
// bus drives lock_wait = 0 once no other requester's transaction on the line
// is in progress and no other lock holds it; the lock then lasts until lock
// falls. The holder's own transactions on the line run as usual. Hold
// lock_address while lock is high, and drop lock for at least one cycle
// before locking another line. A cache locks only when it has no queued
// store waiting for the bus, so that a holder never waits for another holder's line.
// Tie lock_wait to zero in a system with no peer.
// A nonallocating participant holds request = COHERENT_NONE,
// snoop_response = SNOOP_MISS and snoop_line = 0; it owns no resident line and
// may answer combinationally, including during reset.
// Requesters include allocating caches, nonallocating tiles and bus masters.
// A nonallocating read inside a cacheable line arrives as SNOOP_READ and a
// write as SNOOP_INVALIDATE. The bus writes a SNOOP_DIRTY line to memory before
// the masked beat. Peers use the same lookup and response rules for these requests.
//
// SNOOP_WRITE_FAILED lasts one cycle and reaches only the dirty supplier
// whose line failed to reach memory. It drops that resident line, reports the
// loss to its hart and owes no response. Commands reach a cache only during
// another requester's transaction, with a SNOOP_NONE cycle between lookups.
// Reset drives COHERENT_NONE/SNOOP_PENDING with lock low from allocating
// caches and SNOOP_NONE from the bus, discarding pending transactions. Reset all tiles and the bus
// together. Progress requires every snooped peer to answer and memory to
// complete every beat; the bus determines arbitration order. The atomic_snoop
// bus makes a fresh lock yield to requests kept waiting on its line by a held
// lock. Waiting locks remain in the round-robin rotation.
interface coherent_bus_if;
    import riscv_pkg::*;
    import memory_bus_pkg::*;
    import coherence_pkg::*;

    coherent_request_t request;
    logic shared;
    logic upgrade_wait;
    snoop_command_t snoop_command;
    word_t snoop_address; // Any byte address inside the snooped line.
    snoop_response_t snoop_response;
    beat_t [LINE_BEATS-1:0] snoop_line;
    logic lock;
    word_t lock_address; // Any byte of the locked line; meaningful only with lock.
    logic lock_wait; // Bus to cache: the lock is not in effect yet; meaningful only with lock.
    // Optional single-cycle full-line wide transfer sideband (used by dir_mesh_bus).
    // Legacy 64-bit buses drive wide_*_valid = 0 so caches fall back to beat transfers.
    logic wide_inst_valid;
    beat_t [LINE_BEATS-1:0] wide_inst_line;
    logic wide_data_valid;
    beat_t [LINE_BEATS-1:0] wide_data_rdata;
    beat_t [LINE_BEATS-1:0] wide_data_wdata;
    // Optional shared FPU offload sideband (used by worker tiles on dir_mesh_bus).
    logic        fpu_req_valid;
    logic [2:0]  fpu_req_unit;
    logic [4:0]  fpu_req_op;
    logic [2:0]  fpu_req_sub;
    logic        fpu_req_dbl;
    logic [2:0]  fpu_req_rm;
    logic [63:0] fpu_req_a;
    logic [63:0] fpu_req_b;
    logic [63:0] fpu_req_c;
    logic [10:0] fpu_req_tag;
    logic        fpu_req_ready;
    logic        fpu_resp_valid;
    logic [63:0] fpu_resp_data;
    logic [4:0]  fpu_resp_fflags;
    logic [10:0] fpu_resp_tag;

    modport cache(output request, snoop_response, snoop_line, lock, lock_address, wide_data_wdata,
                         fpu_req_valid, fpu_req_unit, fpu_req_op, fpu_req_sub, fpu_req_dbl,
                         fpu_req_rm, fpu_req_a, fpu_req_b, fpu_req_c, fpu_req_tag,
                  input shared, upgrade_wait, snoop_command, snoop_address, lock_wait,
                        wide_inst_valid, wide_inst_line, wide_data_valid, wide_data_rdata,
                        fpu_req_ready, fpu_resp_valid, fpu_resp_data, fpu_resp_fflags, fpu_resp_tag);
    modport bus(input request, snoop_response, snoop_line, lock, lock_address, wide_data_wdata,
                      fpu_req_valid, fpu_req_unit, fpu_req_op, fpu_req_sub, fpu_req_dbl,
                      fpu_req_rm, fpu_req_a, fpu_req_b, fpu_req_c, fpu_req_tag,
                output shared, upgrade_wait, snoop_command, snoop_address, lock_wait,
                       wide_inst_valid, wide_inst_line, wide_data_valid, wide_data_rdata,
                       fpu_req_ready, fpu_resp_valid, fpu_resp_data, fpu_resp_fflags, fpu_resp_tag);
endinterface
`endif
