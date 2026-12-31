// Queue of retired stores on their way to memory, with forwarding to younger
// loads of the same hart. Entries are 64-bit words with byte masks.
//
// A memory operation presents its byte address, as the sum of lookup_base and
// lookup_offset, one cycle before the cycle that calls push for a store or
// uses forward_* for a load. push
// writes the store looked up in the previous cycle. room allows one more store
// to issue; the core counts issued stores that have not pushed yet in pending.
//
// memory_valid with its address, data and mask holds until memory_ready.
// landing is high in the cycle whose closing clk edge writes the oldest
// accepted store into this hart's memory copy; the store forwards until then
// and to a load whose own memory read shares that edge.
module tandem_store_buffer #(
    parameter int ADDRESS_W = 15 // 64-bit words
) (
    input logic clk,
    input logic n_rst,
    input logic [31:0] lookup_base,
    input logic [31:0] lookup_offset,
    input logic push,
    input logic [7:0] push_mask,
    input logic [63:0] push_data,
    output logic [7:0] forward_hit,
    output logic [63:0] forward_data,
    input logic [1:0] pending,
    output logic room,
    output logic empty, // every store has landed
    output logic sent,  // every store has been accepted by memory

    output logic memory_valid,
    output logic [ADDRESS_W-1:0] memory_address,
    output logic [63:0] memory_data,
    output logic [7:0] memory_mask,
    input logic memory_ready,
    input logic landing
);
    localparam int ENTRIES = 8;
    logic [2:0] tail;  // next entry to write
    logic [2:0] head;  // next entry to send
    logic [2:0] first; // oldest entry that has not landed
    logic [3:0] unsent;
    logic [3:0] used;
    logic [ENTRIES-1:0] valid;
    logic [ADDRESS_W-1:0] addresses [ENTRIES];
    // latest[e][b]: no younger entry holds byte b of entry e's word.
    logic [7:0] latest [ENTRIES];
    logic [ADDRESS_W-1:0] address_q;
    logic [ENTRIES-1:0] match;
    logic [ENTRIES-1:0] next_match;
    logic [7:0] next_latest [ENTRIES];
    logic [7:0] hit [ENTRIES]; // match and latest: entry e supplies byte b

    // Whether base + offset == key, without the carry chain of a sum: where the
    // bits below i agree, key gives the sum's bit i - 1 and so the carry into i.
    function automatic logic sum_matches(
        input logic [ADDRESS_W-1:0] base, input logic [ADDRESS_W-1:0] offset, input logic carry,
        input logic [ADDRESS_W-1:0] key
    );
        logic [ADDRESS_W-1:0] carries;
        carries = {(base[ADDRESS_W-2:0] & offset[ADDRESS_W-2:0]) |
            ((base[ADDRESS_W-2:0] | offset[ADDRESS_W-2:0]) & ~key[ADDRESS_W-2:0]), carry};
        return (base ^ offset ^ carries) == key;
    endfunction

    logic [ADDRESS_W-1:0] word_base;
    logic [ADDRESS_W-1:0] word_offset;
    logic [3:0] byte_sum;
    logic same_as_last;
    assign word_base = lookup_base[ADDRESS_W+2:3];
    assign word_offset = lookup_offset[ADDRESS_W+2:3];
    assign byte_sum = {1'b0, lookup_base[2:0]} + {1'b0, lookup_offset[2:0]};
    assign same_as_last = sum_matches(word_base, word_offset, byte_sum[3], address_q);
    always_comb begin
        for (int e = 0; e < ENTRIES; e++) begin
            next_match[e] = valid[e] && sum_matches(word_base, word_offset, byte_sum[3], addresses[e]);
            next_latest[e] = latest[e];
            if (push) begin
                if (tail == 3'(e)) begin
                    next_match[e] = same_as_last;
                    next_latest[e] = push_mask;
                end
                else if (match[e]) begin
                    next_latest[e] = latest[e] & ~push_mask;
                end
            end
        end
    end
    always_ff @(posedge clk) begin
        address_q <= word_base + word_offset + ADDRESS_W'(byte_sum[3]);
        match <= next_match;
        latest <= next_latest;
        for (int e = 0; e < ENTRIES; e++) begin
            hit[e] <= next_latest[e] & {8{next_match[e]}};
            if (push && tail == 3'(e)) begin
                addresses[e] <= address_q;
            end
        end
    end

    // Each byte lane selects its own forwarding entry, by a one-hot match.
    // Without a hit its data is zero.
    for (genvar b = 0; b < 8; b++) begin : lanes
        logic [7:0] forward_bytes [ENTRIES];
        (* ram_style = "distributed" *) logic [7:0] send_bytes [ENTRIES];
        always_comb begin
            forward_hit[b] = 1'b0;
            forward_data[8*b +: 8] = '0;
            for (int e = 0; e < ENTRIES; e++) begin
                if (hit[e][b]) begin
                    forward_hit[b] = 1'b1;
                    forward_data[8*b +: 8] = forward_data[8*b +: 8] | forward_bytes[e];
                end
            end
        end
        always_ff @(posedge clk) begin
            if (push) begin
                forward_bytes[tail] <= push_data[8*b +: 8];
                send_bytes[tail] <= push_data[8*b +: 8];
            end
        end
        always_ff @(posedge clk) begin
            if (memory_ready || !memory_valid) begin
                memory_data[8*b +: 8] <= send_bytes[head];
            end
        end
    end

    // ---- Send in order through an output register ----
    (* ram_style = "distributed" *) logic [7:0] masks [ENTRIES];
    logic send;
    assign send = unsent != '0 && (memory_ready || !memory_valid);
    always_ff @(posedge clk) begin
        if (push) begin
            masks[tail] <= push_mask;
        end
        if (memory_ready || !memory_valid) begin
            memory_mask <= masks[head];
            memory_address <= addresses[head];
        end
    end

    assign empty = used == '0;
    assign sent = unsent == '0 && !memory_valid;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            tail <= '0;
            head <= '0;
            first <= '0;
            unsent <= '0;
            used <= '0;
            valid <= '0;
            memory_valid <= 1'b0;
            room <= 1'b1;
        end
        else begin
            if (push) begin
                tail <= tail + 3'd1;
                valid[tail] <= 1'b1;
            end
            if (send) begin
                head <= head + 3'd1;
            end
            if (landing) begin
                first <= first + 3'd1;
                valid[first] <= 1'b0;
            end
            if (memory_ready || !memory_valid) begin
                memory_valid <= unsent != '0;
            end
            unsent <= unsent + 4'(push) - 4'(send);
            used <= used + 4'(push) - 4'(landing);
            // One more store may issue in this very cycle.
            room <= used + 4'(pending) < 4'(ENTRIES - 1);
        end
    end
endmodule
