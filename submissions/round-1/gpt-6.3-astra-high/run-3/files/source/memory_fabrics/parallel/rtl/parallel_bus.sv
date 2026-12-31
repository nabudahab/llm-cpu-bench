`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_port_if.vh"
`include "memory_map_pkg.vh"

// NUM_TILES nonallocating data ports share one masked writer and each get a
// synchronous RAM reader. Fetches and non-RAM data use the blocking port.
// All channels share clk. Asynchronous active-low n_rst cancels pending work.
// A store completes at arbitration. A load uses the previous RAM lookup
// or waits one cycle to repeat it. Within an edge, loads precede the store.
// Lock requests compete with stores and reserve the writer until release.
module parallel_bus #(
    parameter int NUM_TILES = 4
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if.fabric cache_bus[NUM_TILES],
    coherent_bus_if.bus coherent[NUM_TILES],
    memory_port_if.requester ramif
);
    import memory_bus_pkg::*;
    import coherence_pkg::*;
    import memory_map_pkg::*;
    import riscv_pkg::*;

    typedef logic [NUM_TILES-1:0] ports_t;
    ports_t writes;
    ports_t stores;
    ports_t locks;
    ports_t locked;
    ports_t contenders;
    ports_t grant;
    ports_t winner;
    ports_t priority_mask;
    ports_t read_done;
    ports_t peripherals;
    ports_t fetches;
    ports_t slow_owner;
    ports_t slow_priority;
    ports_t slow_grant;
    logic fetching;
    word_t [NUM_TILES-1:0] addresses;
    word_t [NUM_TILES-1:0] pcs;
    beat_t [NUM_TILES-1:0] payloads;
    byte_mask_t [NUM_TILES-1:0] masks;

    // The mask selects slots above the last winner. Wrap only if none ask.
    function automatic ports_t arbitrate(input ports_t requests, input ports_t mask);
        ports_t preferred;
        preferred = requests & mask;
        if (|preferred) begin
            return preferred & -preferred;
        end
        return requests & -requests;
    endfunction

    function automatic ports_t following(input ports_t selected);
        return ~(selected | (selected - 1'b1));
    endfunction

    // Keep the current writer while uncontested. The next grant comes
    // from registers so peer requests stay off the pipeline stall path.
    // A lock holds this grant across the read, ALU and write phases.
    assign contenders = (stores | locks) & ~grant;
    assign winner = grant & stores;
    assign priority_mask = following(grant);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            locked <= '0;
            grant <= ports_t'(1);
        end
        else begin
            locked <= grant & locks;
            if (!(|(grant & locks)) && |contenders) begin
                grant <= arbitrate(contenders, priority_mask);
            end
        end
    end

    word_t write_address;
    beat_t write_data;
    byte_mask_t write_mask;
    ports_t write_owner;
    word_t broadcast_address;
    beat_t bypass_data;

    always_comb begin
        write_address = '0;
        write_data = '0;
        write_mask = '0;
        for (int i = 0; i < NUM_TILES; i++) begin
            if (winner[i]) begin
                write_address |= addresses[i];
                write_data |= payloads[i];
                write_mask |= masks[i];
            end
        end
    end

    // The physical write follows the grant by one edge. Notify peers on
    // that edge so a simultaneous LR (ordered before this store) reserves
    // first and then observes the invalidation through uncached_data.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ramif.store_mask <= '0;
            write_owner <= '0;
        end
        else begin
            ramif.store_mask <= write_mask;
            write_owner <= winner;
        end
    end

    always_ff @(posedge clk) begin
        ramif.store_address <= write_address - RAM_BASE;
        ramif.store_data <= write_data;
        broadcast_address <= write_address;
        bypass_data <= ramif.store_data;
    end

    // A separate round robin captures one slow request. Within a tile the
    // data channel goes first. The tile holds both requests until completion.
    assign slow_grant = arbitrate(peripherals | fetches, slow_priority);
    assign ramif.valid = |slow_owner;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            slow_owner <= '0;
            slow_priority <= '1;
            fetching <= 1'b0;
            ramif.operation <= MEMORY_INVALID;
            ramif.address <= '0;
            ramif.byte_enable <= '0;
            ramif.write_data <= '0;
        end
        else if (ramif.valid) begin
            if (ramif.complete) begin
                slow_owner <= '0;
            end
        end
        else if (|slow_grant) begin
            slow_owner <= slow_grant;
            slow_priority <= following(slow_grant);
            for (int i = 0; i < NUM_TILES; i++) begin
                if (slow_grant[i]) begin
                    fetching <= !peripherals[i];
                    ramif.write_data <= payloads[i];
                    if (peripherals[i]) begin
                        ramif.operation <= writes[i] ? MEMORY_WRITE : MEMORY_READ;
                        ramif.address <= addresses[i];
                        ramif.byte_enable <= masks[i];
                    end
                    else begin
                        ramif.operation <= MEMORY_FETCH;
                        ramif.address <= pcs[i];
                        ramif.byte_enable <= '1;
                    end
                end
            end
        end
    end

    for (genvar i = 0; i < NUM_TILES; i++) begin : clients
        logic installed;
        logic load;
        logic slow_done;
        byte_mask_t forward_mask;
        beat_t forwarded;

        assign pcs[i] = cache_bus[i].instruction_address;
        assign fetches[i] = cache_bus[i].instruction_read;
        assign addresses[i] = cache_bus[i].data_address;
        assign writes[i] = cache_bus[i].data_write;
        assign payloads[i] = cache_bus[i].data_write_data;
        assign masks[i] = cache_bus[i].data_mask;
        assign installed = is_reservable(addresses[i]);
        assign peripherals[i] = !installed && (cache_bus[i].data_read || writes[i]);
        assign stores[i] = installed && writes[i];
        assign locks[i] = coherent[i].lock;
        // The captured preview is usable only for the addressed beat.
        // A store granted alongside that preview has yet to reach RAM.
        // Reissue on either conflict and order the load at the retry edge,
        // before any simultaneous store. The guaranteed response on the
        // next cycle lets a reader progress under repeated writes.
        word_t lookup;
        word_t snapshot;
        logic collision;
        logic current;
        logic retry;
        assign load = installed && cache_bus[i].data_read && (!(|locked) || locked[i]);
        assign collision = (|write_owner) && addresses[i] == broadcast_address;
        assign current = snapshot[31:3] == addresses[i][31:3] && !collision;
        assign retry = load && !current && !read_done[i];
        assign lookup = retry ? addresses[i] : cache_bus[i].data_preview;
        assign ramif.load_address[i] = lookup - RAM_BASE;

        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                read_done[i] <= 1'b0;
            end
            else begin
                read_done[i] <= retry;
            end
        end

        // A simultaneous physical write was granted one cycle earlier.
        // Overlay precisely those lanes on the read-first RAM result.
        always_ff @(posedge clk) begin
            snapshot <= lookup;
            forward_mask <= lookup[31:3] == broadcast_address[31:3] ? ramif.store_mask : '0;
        end
        for (genvar lane = 0; lane < BEAT_BYTES; lane++) begin : lanes
            assign forwarded[lane*8 +: 8] = forward_mask[lane] ?
                bypass_data[lane*8 +: 8] : ramif.loads[i][lane*8 +: 8];
        end

        assign slow_done = slow_owner[i] && ramif.complete;
        assign cache_bus[i].instruction_wait = !(slow_done && fetching);
        assign cache_bus[i].instruction_error = ramif.error;
        assign cache_bus[i].instruction_data = ramif.read_data;
        assign cache_bus[i].data_wait = !(winner[i] || read_done[i] ||
            (load && current) || (slow_done && !fetching));
        assign cache_bus[i].data_read_data = installed ? forwarded : ramif.read_data;
        assign cache_bus[i].data_error = slow_done && !fetching && ramif.error;

        assign coherent[i].shared = 1'b0;
        assign coherent[i].upgrade_wait = 1'b1;
        assign coherent[i].lock_wait = !locked[i];
        assign coherent[i].snoop_command = (|write_owner) && !write_owner[i] ? SNOOP_INVALIDATE : SNOOP_NONE;
        assign coherent[i].snoop_address = broadcast_address;
    end
endmodule
