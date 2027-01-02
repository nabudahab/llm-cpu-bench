`include "dcache_config.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// A full RAM replica on clk. Probe one cycle before valid, then hold
// valid and the aligned access until ready. The completion edge can
// also probe the next address. Present early_address two or three
// cycles before valid. Sample early_data on the next edge only when
// early_sampled is high. A concurrent write can take the port. DEDICATED
// gives that port a private copy of each installed row and lets
// x_address use the shared port two cycles before valid. Otherwise
// present the X address on early_address and use the same port for
// both stages. Sample x_data on the edge following x_ready.
// Assert check_early on the first valid cycle for a speculative load.
// Alternatively take recent_data on the probe edge when recent_hit is
// high and assert check_recent on the first valid cycle. Replay either
// source on any stall or fault.
// For an independent second port, capture early_data one edge after
// the early read and early_verified one edge later. A verified value
// includes all visible and local stores through its data capture edge.
// Validate the address and alignment and interlock older CPU stores
// that can still reach this cache after data capture.
// write_value is low packed. size is log2(bytes). read_value supplies
// the containing word, doubleword or SC status. error qualifies ready.
// A RAM store retires into a FIFO. For a deferred FP store, present
// write_tag with defer_write, then supply the low-packed value on a
// later matching completion. If stalled through writeback, present the
// value directly and clear defer_write. MMIO waits for this transition.
// store_room[i] reports space for i+1 stores before this edge's
// enqueue and grant. ordered covers queued and in-flight updates.
// Hold clean with valid low through ready to synchronize with RAM, or assert
// drain for a terminal synchronization. The update and lock edges
// follow coherent_bus_if.vh. Asynchronous low n_rst drops queued work
// and begins a cold sweep of the installed-line bitmap.
module velocity_dcache #(
    parameter bit DEDICATED = 1'b0
) (
    input logic clk,
    input logic n_rst,
    input logic [31:0] early_address,
    output logic [63:0] early_data,
    output logic early_sampled,
    output logic early_verified,
    input logic [31:0] x_address,
    output logic [63:0] x_data,
    output logic x_ready,
    input logic [31:0] probe_address,
    input logic valid,
    input logic check_early,
    output logic recent_hit,
    output logic [63:0] recent_data,
    input logic check_recent,
    input logic [31:0] address,
    input logic cacheable,
    input logic [1:0] size,
    input logic write,
    input logic [63:0] write_value,
    input logic defer_write,
    input logic [4:0] write_tag,
    input logic completion,
    input logic [4:0] completed_tag,
    input logic [63:0] completed_value,
    input logic lr,
    input logic sc,
    input logic amo,
    input logic [4:0] amo_op,
    input logic clear_reservation,
    output logic [63:0] read_value,
    output logic ready,
    output logic error,
    output logic [3:0] store_room,
    output logic ordered,
    input logic clean,
    input logic drain,
    output logic drained,
    cache_fabric_if.dcache cache_bus,
    coherent_bus_if.cache coherent
);
    import coherence_pkg::*;
    import memory_map_pkg::*;
    localparam int ROWS = soc_config_pkg::RAM_BYTES / 8;
    localparam int INDEX = $clog2(ROWS);
    localparam int GROUP_BITS = 9; // 512 writes to clear all live bits
    localparam int GROUP_SIZE = 1 << (INDEX - GROUP_BITS);
    // Low address bits index every RAM replica and reconstruct the
    // physical byte address on a queued write.
    if (INDEX <= GROUP_BITS || (RAM_BASE & ((1 << (INDEX+3)) - 1)) != 0) begin : invalid_map
        $error("Velocity needs at least 8 KiB of RAM aligned to its rounded capacity");
    end

    localparam int DEPTH = `PRISM_DCACHE_STORE_DEPTH;
    localparam int PIPE = 2; // data completion to visibility on coherent_bus_if
    typedef logic [INDEX-1:0] index_t;
    typedef logic [GROUP_BITS-1:0] group_t;
    typedef logic [GROUP_SIZE-1:0] bitmap_t;
    typedef struct packed {
        index_t row;
        logic [63:0] data;
        logic [7:0] mask;
        logic deferred;
        logic [4:0] tag;
    } entry_t;

    // RUN accepts read hits and RAM stores. REPROBE restores
    // a held request after a conflict or FILL. IO waits for the
    // uncached access. QUIESCE drains earlier writes before a blocking
    // transaction. ACQUIRE through VISIBILITY hold the atomic lock.
    // PUBLISH waits for physical RAM before DONE or the terminal STOPPED.
    // A pending queue drains in every state.
    typedef enum logic [3:0] {
        COLD, RUN, REPROBE, QUIESCE, FILL, IO, ACQUIRE, MODIFY, SEND,
        VISIBILITY, PUBLISH, DONE, STOPPED
    } state_t;
    state_t state;
    group_t sweep;
    index_t index;
    index_t read_index;
    index_t early_index;
    index_t checking;
    index_t shared_index;
    logic [7:0] mask;
    logic [63:0] aligned_store;
    logic [63:0] atomic_line;
    logic [31:0] atomic_old;
    logic [31:0] atomic_value;
    logic [31:0] atomic_operand;
    logic [63:0] response;
    logic [63:0] replacement;
    logic io_error;
    logic reservation;
    logic [31:2] reserved_word;
    logic sc_failed;
    logic invalidating;
    logic [1:0] touched;
    logic complete_lr;
    logic [63:0] main_data;
    logic [63:0] local_value;
    logic hit;
    logic complete_row;
    logic forwarded_row;
    logic [7:0] changed;
    logic [7:0] recent_mask[PIPE];
    logic [63:0] bypass_value;
    logic [7:0] bypass_mask;
    logic [7:0] newest_mask;
    logic [63:0] newest_data;
    logic [63:0] loaded;
    logic conflict;
    logic writing;
    logic space;
    logic accept;
    logic launched;
    logic append;
    // Slot zero also holds the store granted on the last edge.
    // It remains a bypass source until the update reaches main_data.
    localparam int PENDING = DEPTH + 1;
    logic [PENDING-1:0] queued;
    entry_t queue[PENDING];
    entry_t input_store;
    entry_t completed[PENDING];
    entry_t head;
    logic have_store;
    logic available;
    logic [7:0] pending_bytes;
    logic [7:0] deferred_mask;
    logic [PIPE-1:0] sending;
    index_t sent_row;
    logic [PIPE-1:0] received;
    index_t updated_row[PIPE];
    index_t update_index;
    index_t landing_index;
    logic landing_write;
    logic [63:0] landing_data;
    logic [63:0] previous_data;
    logic forward;
    logic writing_row;
    logic current_probe;
    index_t probed_index;
    logic [7:0] forwarded_mask;
    logic collision;

    assign index = address[3 +: INDEX];
    // A held request can finish on the same edge that probes the
    // following one. Once the result is buffered, release the RAM port.
    assign read_index = (state inside {RUN, VISIBILITY, DONE}) ? probe_address[3 +: INDEX] : index;
    assign early_index = early_address[3 +: INDEX];
    assign shared_index = DEDICATED ? x_address[3 +: INDEX] : early_index;
    assign update_index = coherent.update.address[3 +: INDEX];
    assign landing_index = updated_row[0];
    assign landing_write = received[0];

    always_comb begin
        case (size)
            2'b00: begin
                mask = 8'h01 << address[2:0];
                aligned_store = {8{write_value[7:0]}};
            end

            2'b01: begin
                mask = 8'h03 << address[2:0];
                aligned_store = {4{write_value[15:0]}};
            end

            2'b10: begin
                mask = address[2] ? 8'hf0 : 8'h0f;
                aligned_store = {2{write_value[31:0]}};
            end

            default: begin
                mask = 8'hff;
                aligned_store = write_value;
            end
        endcase
    end

    // The old word stays available to rd while the modify step computes
    // the replacement. funct5 is the instruction's AMO operation field.
    assign atomic_operand = write_value[31:0];
    assign atomic_old = address[2] ? atomic_line[63:32] : atomic_line[31:0];
    always_comb begin
        case (amo_op)
            5'b00000: begin
                atomic_value = atomic_old + atomic_operand;
            end

            5'b00100: begin
                atomic_value = atomic_old ^ atomic_operand;
            end

            5'b01000: begin
                atomic_value = atomic_old | atomic_operand;
            end

            5'b01100: begin
                atomic_value = atomic_old & atomic_operand;
            end

            5'b10000: begin
                atomic_value = $signed(atomic_old) < $signed(atomic_operand) ? atomic_old : atomic_operand;
            end

            5'b10100: begin
                atomic_value = $signed(atomic_old) > $signed(atomic_operand) ? atomic_old : atomic_operand;
            end

            5'b11000: begin
                atomic_value = atomic_old < atomic_operand ? atomic_old : atomic_operand;
            end

            5'b11100: begin
                atomic_value = atomic_old > atomic_operand ? atomic_old : atomic_operand;
            end

            default: begin
                atomic_value = atomic_operand; // AMOSWAP
            end
        endcase
    end

    // A grant frees FIFO space immediately. Delay the physical shift
    // one cycle to keep bus arbitration off the data registers.
    // During that cycle slot one already owns the request port.
    assign input_store = {index, state == SEND ? replacement : aligned_store, mask, defer_write, write_tag};
    assign head = sending[0] ? queue[1] : queue[0];
    assign have_store = sending[0] ? queued[1] : queued[0];
    assign available = have_store && !head.deferred;
    for (genvar i = 0; i < 4; i++) begin : capacity
        assign store_room[i] = sending[0] ? !queued[DEPTH-i] : !queued[DEPTH-1-i];
    end
    assign space = store_room[0];
    assign launched = (available || state == SEND) && !cache_bus.data_wait;
    // A locked write uses the empty FIFO to track its visibility.
    assign append = accept || (state == SEND && !cache_bus.data_wait);
    assign ordered = !(|queued) && !(|sending);
    assign writing = write && !amo && !sc;
    assign accept = valid && ready && state == RUN && writing;

    // Only entries already in the FIFO observe this edge's completion.
    // A simultaneous insertion can depend on a later use of the tag.
    // A single-precision store places the low word on either half.
    always_comb begin
        pending_bytes = accept && defer_write && index == read_index ? mask : '0;
        for (int i = 0; i < PENDING; i++) begin
            completed[i] = queue[i];
            if (queue[i].deferred) begin
                if (queued[i] && queue[i].row == read_index) begin
                    pending_bytes |= queue[i].mask;
                end
                if (completion && queue[i].tag == completed_tag) begin
                    completed[i].deferred = 1'b0;
                    completed[i].data = {queue[i].mask == 8'hf0 ?
                        completed_value[31:0] : completed_value[63:32], completed_value[31:0]};
                end
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            queued <= '0;
            sending <= '0;
            received <= '0;
        end
        else begin
            sending <= {sending[PIPE-2:0], launched};
            received <= {received[PIPE-2:0], coherent.update.valid};
            if (append && !sending[0]) begin
                queued <= {queued[PENDING-2:0], 1'b1};
            end
            else if (sending[0] && !append) begin
                queued <= queued >> 1;
            end
        end
    end

    // Empty slots sample the incoming store. A shift on the insertion
    // edge places it directly behind the youngest surviving store.
    always_ff @(posedge clk) begin
        for (int i = 0; i < PENDING-1; i++) begin
            if (sending[0]) begin
                queue[i] <= queued[i+1] ? completed[i+1] : input_store;
            end
            else begin
                queue[i] <= queued[i] ? completed[i] : input_store;
            end
        end
        queue[PENDING-1] <= (!queued[PENDING-1] || sending[0]) ? input_store : completed[PENDING-1];
        sent_row <= queue[0].row;
        updated_row[0] <= update_index;
        recent_mask[0] <= coherent.update.mask;
        for (int i = 1; i < PIPE; i++) begin
            recent_mask[i] <= recent_mask[i-1];
            updated_row[i] <= updated_row[i-1];
        end
    end

    // For each byte use the youngest matching local store. The store
    // reaching visibility on the probe edge is already in main_data.
    // The one retiring on that edge has a separate bypass for store data
    // arriving late from the floating-point bank.
    logic [7:0] match[PENDING];
    logic [63:0] pending_data;
    logic [7:0] pending_mask;

    for (genvar i = 0; i < PENDING; i++) begin : address_match
        assign match[i] = queued[i] && queue[i].row == read_index ? queue[i].mask : 0;
    end
    // Resolve priority on the masks before selecting the data bytes.
    // Each pair of store inputs can share a LUT with its select bits.
    for (genvar b = 0; b < 8; b++) begin : byte_bypass
        logic [PENDING-1:0] candidates;
        logic [PENDING-1:0] winner;
        for (genvar i = 0; i < PENDING; i++) begin : priority_mask
            assign candidates[i] = match[i][b];
            assign winner[i] = candidates[i] && !(|(candidates >> (i + 1)));
        end
        assign pending_mask[b] = |candidates;
        always_comb begin
            pending_data[8*b +: 8] = '0;
            for (int i = 0; i < PENDING; i++) begin
                pending_data[8*b +: 8] |= {8{winner[i]}} & queue[i].data[8*b +: 8];
            end
        end
    end
    always_ff @(posedge clk) begin
        // Only bytes awaiting a value can invalidate the main port.
        // Retry the probe to use the regular bypass after completion.
        deferred_mask <= pending_bytes;
        bypass_mask <= pending_mask;
        bypass_value <= pending_data;
        newest_mask <= accept && index == read_index ? mask : '0;
        newest_data <= aligned_store;
    end
    always_comb begin
        loaded = main_data;
        for (int i = 0; i < 8; i++) begin
            if (newest_mask[i]) begin
                loaded[8*i +: 8] = newest_data[8*i +: 8];
            end
            else if (bypass_mask[i]) begin
                loaded[8*i +: 8] = bypass_value[8*i +: 8];
            end
        end
    end

    // Only early consumers need a retry after a conflicting multicast.
    // A replay uses the primary probe with the store bypasses above.
    // Match the multicast history to the probe so its addresses stay
    // off the pipeline stall path. Include the update on the probe edge.
    logic [7:0] modified;
    always_comb begin
        changed = coherent.update.valid && update_index == read_index ? coherent.update.mask : '0;
        // An early consumer can read in R or X, up to two edges
        // before this probe. Cover both earlier multicast edges.
        for (int i = 0; i < PIPE; i++) begin
            if (received[i] && updated_row[i] == read_index) begin
                changed |= recent_mask[i];
            end
        end
    end
    always_ff @(posedge clk) begin
        modified <= changed;
    end
    // An update may cover only part of a beat. A consumer taking its
    // data needs every requested byte. A newer multicast or a pending
    // local store can supersede even those bytes on the main port.
    // Keep one more opportunity after the write edge. An early
    // lookup can lose its port on the write itself. A second update
    // to this row takes priority with its own coverage mask.
    assign writing_row = landing_write && landing_index == read_index;
    // The issue interlock samples the public probe, independently
    // of any internal retry using the primary RAM port.
    assign probed_index = probe_address[3 +: INDEX];
    assign current_probe = landing_write && landing_index == probed_index;
    assign recent_hit = current_probe || (received[1] && updated_row[1] == probed_index);
    assign recent_data = current_probe ? landing_data : previous_data;
    assign conflict = |(deferred_mask & mask) || (check_early && |((modified | newest_mask | bypass_mask) & mask)) ||
        (check_recent && (forward || |((~forwarded_mask | newest_mask | bypass_mask) & mask)));

    // Consecutive rows alternate banks. The primary port runs every
    // cycle. The other port writes arriving lines in its bank, with
    // priority over the optional speculative read.
    logic [63:0] primary[2];
    logic [63:0] secondary[2];
    logic primary_bank;
    logic shared_bank;
    assign x_ready = !landing_write || landing_index[0] != shared_index[0];
    assign x_data = secondary[shared_bank];
    if (DEDICATED) begin : private_port
        // Keep the write address off the early read path. A landing
        // on this exact row makes the mixed-port read unusable.
        (* ram_style = "block" *) logic [63:0] mirror[ROWS];
        // Compare after the RAM read. The second history entry
        // records the write on that same edge.
        assign early_sampled = !received[1] || updated_row[1] != checking;

        always_ff @(posedge clk) begin
            if (32'(early_index) < ROWS) begin
                early_data <= mirror[early_index];
            end
        end
        always_ff @(posedge clk) begin
            for (int i = 0; i < 8; i++) begin
                if (landing_write && recent_mask[0][i]) begin
                    mirror[landing_index][8*i +: 8] <= landing_data[8*i +: 8];
                end
            end
        end
    end
    else begin : shared_port
        always_ff @(posedge clk) begin
            early_sampled <= x_ready;
        end
        assign early_data = x_data;
    end

    for (genvar b = 0; b < 2; b++) begin : banks
        localparam int WORDS = (ROWS + 1) / 2;
        (* ram_style = "block" *) logic [63:0] storage[WORDS];
        logic installing;
        index_t second;

        assign installing = landing_write && landing_index[0] == 1'(b);
        assign second = installing ? landing_index : shared_index;
        always_ff @(posedge clk) begin
            if (32'(read_index[INDEX-1:1]) < WORDS) begin
                primary[b] <= storage[read_index[INDEX-1:1]];
            end
        end
        always_ff @(posedge clk) begin
            if (32'(second[INDEX-1:1]) < WORDS) begin
                secondary[b] <= storage[second[INDEX-1:1]];
                for (int i = 0; i < 8; i++) begin
                    if (installing && recent_mask[0][i]) begin
                        storage[second[INDEX-1:1]][8*i +: 8] <= landing_data[8*i +: 8];
                    end
                end
            end
        end
    end
    always_ff @(posedge clk) begin
        primary_bank <= read_index[0];
        shared_bank <= shared_index[0];
        landing_data <= coherent.update.data;
        previous_data <= landing_data;
        forward <= coherent.update.valid && update_index == read_index;
        collision <= writing_row;
        forwarded_mask <= writing_row ? recent_mask[0] : recent_mask[1];
    end
    // On a collision take the pre-write value from the writing port
    // itself. Merge each byte from that write and the newer multicast
    // before the local queue overlays its still-pending stores.
    always_comb begin
        main_data = collision ? secondary[primary_bank] : primary[primary_bank];
        for (int i = 0; i < 8; i++) begin
            if (forward && recent_mask[0][i]) begin
                main_data[8*i +: 8] = landing_data[8*i +: 8];
            end
            else if (collision && recent_mask[1][i]) begin
                main_data[8*i +: 8] = previous_data[8*i +: 8];
            end
        end
    end

    // A fill or up to two successive writes can supply every byte
    // of a missing row. A partial update always writes the selected
    // bytes. A cold load waits for the queue and fills the row
    // from RAM if the multicast history left any bytes unknown.
    (* ram_style = "distributed" *) bitmap_t live[1 << GROUP_BITS];
    group_t write_group;
    bitmap_t probe_group;
    bitmap_t probe_slot;
    assign write_group = state == COLD ? sweep : update_index[GROUP_BITS-1:0];
    assign complete_row = &coherent.update.mask || (landing_write && landing_index == update_index &&
        &(coherent.update.mask | recent_mask[0]));
    always_ff @(posedge clk) begin
        probe_group <= live[read_index[GROUP_BITS-1:0]];
        probe_slot <= bitmap_t'(1) << read_index[INDEX-1:GROUP_BITS];
        forwarded_row <= complete_row;
        if (state == COLD || (coherent.update.valid && complete_row)) begin
            live[write_group] <= state == COLD ? '0 :
                live[write_group] | (bitmap_t'(1) << update_index[INDEX-1:GROUP_BITS]);
        end
    end
    assign hit = (forward && forwarded_row) || |(probe_group & probe_slot);

    // A second load can use the primary port while the earlier one
    // reads the speculative port. Reject any pending local write or
    // intervening multicast to the speculative row. A write arriving
    // on the read edge suppresses early_sampled on a collision.
    logic modified_row;
    logic installed;
    assign installed = live[checking[GROUP_BITS-1:0]][checking[INDEX-1:GROUP_BITS]];
    always_comb begin
        modified_row = (coherent.update.valid && update_index == checking) ||
            (received[0] && updated_row[0] == checking) ||
            (valid && write && index == checking);
        for (int i = 0; i < PENDING; i++) begin
            modified_row |= queued[i] && queue[i].row == checking;
        end
    end
    always_ff @(posedge clk) begin
        checking <= early_index;
        early_verified <= state == RUN && early_sampled && installed && !modified_row;
    end

    // An LR samples the value before a coincident multicast. A peer's
    // write to the reserved word on that edge therefore wins over LR.
    assign touched = {|coherent.update.mask[7:4], |coherent.update.mask[3:0]};
    assign invalidating = coherent.update.valid && !coherent.update.fill && !sending[PIPE-1];
    assign sc_failed = !reservation || reserved_word != address[31:2];
    assign complete_lr = lr && state == RUN && ready;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reservation <= 1'b0;
            reserved_word <= '0;
        end
        else if (clear_reservation || (state == MODIFY && sc)) begin
            reservation <= 1'b0;
        end
        else if (complete_lr) begin
            reservation <= !(invalidating && index == update_index &&
                touched[address[2]]);
            reserved_word <= address[31:2];
        end
        else if (invalidating && reserved_word[INDEX+2:3] == update_index &&
            touched[reserved_word[2]]) begin
            reservation <= 1'b0;
        end
    end

    assign coherent.request = state == FILL ? COHERENT_READ : COHERENT_NONE;
    assign coherent.snoop_response = SNOOP_PENDING;
    assign coherent.snoop_line = '0;
    assign coherent.lock = state inside {ACQUIRE, MODIFY, SEND, VISIBILITY};
    assign coherent.lock_address = address;
    assign coherent.publish = state == PUBLISH;
    assign cache_bus.data_read = state == FILL || (state == IO && !write);
    assign cache_bus.data_write = available || state == SEND || (state == IO && write);
    assign cache_bus.data_address = have_store ?
        RAM_BASE + 32'({head.row, 3'b000}) : {address[31:3], 3'b000};
    assign cache_bus.data_mask = have_store ? head.mask : (state == FILL ? 8'hff : mask);
    assign cache_bus.data_write_data = have_store ? head.data :
        (state == SEND ? replacement : aligned_store);
    assign local_value = size == 3 ? loaded :
        {32'b0, address[2] ? loaded[63:32] : loaded[31:0]};
    // The AMO return word or SC status is buffered before SEND. The
    // write becomes visible to every hart on the last update edge,
    // so the request can finish on that edge with the lock still held.
    logic responding;
    logic atomic_probe;
    assign responding = state == DONE || (state == VISIBILITY && sending[PIPE-1]);
    assign read_value = responding ? response : local_value;
    assign error = state == DONE && io_error;
    assign drained = state == STOPPED;

    always_comb begin
        ready = responding;
        if (state == RUN && valid && cacheable && (hit || writing)) begin
            if (writing) begin
                ready = space;
            end
            else if (!amo && !sc) begin
                ready = !conflict && (!lr || ordered);
            end
        end
    end

    always_ff @(posedge clk) begin
        // On entering ACQUIRE the RAM output can still belong to the
        // following probe. Sample the held address for at least one
        // edge, including when the fabric grants the lock immediately.
        atomic_probe <= state == ACQUIRE;
        if (state == RUN) begin
            io_error <= 1'b0;
        end
        if (state == ACQUIRE) begin
            atomic_line <= main_data;
        end
        if (state == MODIFY) begin
            response <= sc ? {63'b0, sc_failed} : {32'b0, atomic_old};
            replacement <= sc ? aligned_store : {2{atomic_value}};
        end
        if ((state == IO || state == FILL) && !cache_bus.data_wait) begin
            io_error <= cache_bus.data_error;
            response <= size == 3 ? cache_bus.data_read_data :
                {32'b0, address[2] ? cache_bus.data_read_data[63:32] : cache_bus.data_read_data[31:0]};
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= COLD;
            sweep <= '0;
        end
        else begin
            case (state)
                COLD: begin
                    sweep <= sweep + 1'b1;
                    if (&sweep) begin
                        state <= REPROBE;
                    end
                end

                RUN: begin
                    if (clean || drain) begin
                        state <= ordered ? PUBLISH : QUIESCE;
                    end
                    else if (valid && !ready) begin
                        if (cacheable && hit && !write && !lr) begin
                            state <= REPROBE;
                        end
                        else if (!ordered) begin
                            state <= QUIESCE;
                        end
                        else if (!cacheable) begin
                            if (!defer_write) begin
                                state <= IO;
                            end
                        end
                        else if (!hit) begin
                            state <= FILL;
                        end
                        else if (sc || amo) begin
                            state <= ACQUIRE;
                        end
                        else begin
                            state <= REPROBE;
                        end
                    end
                end

                QUIESCE: begin
                    if (ordered) begin
                        state <= REPROBE;
                    end
                end

                REPROBE: begin
                    state <= RUN;
                end

                FILL: begin
                    if (!cache_bus.data_wait) begin
                        state <= cache_bus.data_error ? DONE : REPROBE;
                    end
                end

                IO: begin
                    if (!cache_bus.data_wait) begin
                        state <= DONE;
                    end
                end

                ACQUIRE: begin
                    if (atomic_probe && !coherent.lock_wait) begin
                        state <= MODIFY;
                    end
                end

                MODIFY: begin
                    state <= sc && sc_failed ? DONE : SEND;
                end

                SEND: begin
                    if (!cache_bus.data_wait) begin
                        state <= VISIBILITY;
                    end
                end

                VISIBILITY: begin
                    if (sending[PIPE-1]) begin
                        state <= RUN;
                    end
                end

                PUBLISH: begin
                    if (!coherent.publish_wait) begin
                        state <= drain ? STOPPED : DONE;
                    end
                end

                DONE: begin
                    state <= RUN;
                end

                STOPPED: begin
                    state <= STOPPED;
                end

                default: begin
                    state <= COLD;
                end
            endcase
        end
    end

`ifndef SYNTHESIS
    always @(posedge clk) begin
        if (n_rst && sending[PIPE-1]) begin
            assert (coherent.update.valid && !coherent.update.fill &&
                sent_row == update_index);
        end
        if (n_rst && sending[0]) begin
            assert (queued[0] && !queue[0].deferred);
        end
        if (n_rst && queued[PENDING-1]) begin
            assert (sending[0]);
        end
        if (n_rst && launched) begin
            assert (!cache_bus.data_error);
        end
    end
`endif
endmodule
