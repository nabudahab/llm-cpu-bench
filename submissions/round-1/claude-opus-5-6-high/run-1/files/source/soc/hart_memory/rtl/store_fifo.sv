`include "hart_memory_pkg.vh"

// Queue of one hart's stores in front of the broadcast. head is registered; a
// store written into an empty queue is at the head in the next cycle. needs
// tells which words of the broadcast, even and odd, the valid head occupies.
// The hart limits its outstanding stores to DEPTH, so there is no full
// indication.
module store_fifo #(
    parameter int DEPTH = 8
) (
    input logic clk,
    input logic n_rst,
    input hart_memory_pkg::hart_store_t store,
    input logic pop,
    output hart_memory_pkg::hart_store_t head,
    output logic [1:0] needs
);
    import hart_memory_pkg::*;

    localparam int INDEX_W = $clog2(DEPTH);

    typedef struct packed {
        logic [1:0] needs;
        hart_store_t store;
    } entry_t;

    entry_t entering;
    entry_t next;
    assign entering.store = store;
    assign entering.needs[0] = |store.mask[3:0] || (store.reserve && !store.address[2]);
    assign entering.needs[1] = |store.mask[7:4] || (store.reserve && store.address[2]);

    (* ram_style = "distributed" *) logic [$bits(entry_t)-1:0] waiting [DEPTH];
    logic [INDEX_W-1:0] read_index;
    logic [INDEX_W-1:0] write_index;
    logic none_waiting;
    logic load; // the head register takes the next store
    logic enqueue;
    assign none_waiting = read_index == write_index;
    assign load = !head.valid || pop;
    assign enqueue = store.valid && !(load && none_waiting);
    assign next = none_waiting ? entering : waiting[read_index];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            head <= '0;
            needs <= '0;
            read_index <= '0;
            write_index <= '0;
        end
        else begin
            if (load) begin
                head <= next.store;
                needs <= next.needs & {2{next.store.valid}};
                if (!none_waiting) begin
                    read_index <= read_index + 1'b1;
                end
            end
            if (enqueue) begin
                write_index <= write_index + 1'b1;
            end
        end
    end
    // The entry at write_index is free, so a store that goes straight to the
    // head may leave a copy there.
    always_ff @(posedge clk) begin
        if (store.valid) begin
            waiting[write_index] <= entering;
        end
    end
endmodule
