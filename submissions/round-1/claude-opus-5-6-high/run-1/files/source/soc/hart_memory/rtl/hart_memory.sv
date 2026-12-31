`include "hart_memory_pkg.vh"

// Main memory with one full copy for each hart. Every hart reads its own copy
// each cycle without waiting. Stores of all harts pass through one ordered
// broadcast that writes up to one even and one odd word per cycle into every
// copy at the same clock edge, so all harts see one global order of stores, and
// each hart's stores stay in program order.
//
// A read captures read_address at the clock edge and returns read_data in the
// next cycle. landed[h] is high in the cycle whose closing edge performs hart
// h's oldest outstanding store; the first read that sees it is captured one
// edge later. A hart may have STORE_DEPTH stores outstanding.
//
// A reservation is made, and a conditional store decided, at one point of the
// broadcast. Another hart's store to the reserved word that passes this point
// in between makes the conditional store fail: it writes nothing and
// landed_failed accompanies its landed.
//
// A beat from the fabric takes one cycle of the same broadcast ahead of the
// harts' stores. beat_valid and the request stay stable until beat_done, four
// edges after presentation, which accompanies beat_read_data. Its write ends
// the reservations of the words it changes.
module hart_memory #(
    parameter int HARTS = 4,
    parameter int BYTES = 131072,
    parameter int STORE_DEPTH = 8
) (
    input logic clk,
    input logic n_rst,
    input logic [HARTS-1:0] read,
    input logic [HARTS-1:0][17:3] read_address,
    output logic [HARTS-1:0][63:0] read_data,
    input hart_memory_pkg::hart_store_t [HARTS-1:0] store,
    output logic [HARTS-1:0] landed,
    output logic [HARTS-1:0] landed_failed,
    input logic beat_valid,
    input logic beat_write,
    input logic [17:3] beat_address,
    input logic [7:0] beat_mask,
    input logic [63:0] beat_write_data,
    output logic beat_done,
    output logic [63:0] beat_read_data
);
    import hart_memory_pkg::*;

    localparam int HART_W = HARTS > 1 ? $clog2(HARTS) : 1;

    // The even and the odd word of the broadcast travel separately. A
    // doubleword store occupies both in one cycle.
    typedef struct packed {
        logic valid;
        logic [17:3] address;
        logic [31:0] data;
        logic [3:0] mask;
        logic reserve;
        logic conditional;
        logic beat; // belongs to the fabric; hart is meaningless
        logic [HART_W-1:0] hart;
    } half_t;

    typedef struct packed {
        logic [17:3] address;
        logic [63:0] data;
        logic [7:0] mask; // zero for a read
    } beat_request_t;

    // One bit for each step of a beat: picked, ordered, landing, done.
    logic [3:0] beat_step;
    beat_request_t beat_request;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            beat_step <= '0;
        end
        else begin
            beat_step <= {beat_step[2:0], beat_valid && beat_step == '0};
        end
    end
    always_ff @(posedge clk) begin
        beat_request.address <= beat_address;
        beat_request.data <= beat_write_data;
        beat_request.mask <= beat_mask & {8{beat_write}};
    end
    assign beat_done = beat_step[3];

    hart_store_t [HARTS-1:0] head;
    logic [HARTS-1:0] pop;
    logic [1:0][HARTS-1:0] wants;
    logic [HARTS-1:0][1:0] needs;
    for (genvar h = 0; h < HARTS; h++) begin : queue
        store_fifo #(.DEPTH(STORE_DEPTH)) fifo (
            .clk(clk), .n_rst(n_rst), .store(store[h]), .pop(pop[h]), .head(head[h]), .needs(needs[h])
        );
        assign wants[0][h] = needs[h][0] && !beat_step[0];
        assign wants[1][h] = needs[h][1] && !beat_step[0];
    end

    // Both words choose the first requesting hart from the same rotating
    // position, so a doubleword store is served at the latest when its hart is
    // first.
    logic [HARTS-1:0] mask_first; // harts at or after the rotating position
    logic [1:0][HARTS-1:0] chosen;
    logic [1:0][HARTS-1:0] granted;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            mask_first <= '1;
        end
        else begin
            mask_first <= mask_first << 1 == '0 ? '1 : mask_first << 1;
        end
    end
    always_comb begin
        for (int s = 0; s < 2; s++) begin
            logic [HARTS-1:0] preferred;
            preferred = wants[s] & mask_first;
            if (preferred != '0) begin
                chosen[s] = preferred & -preferred;
            end
            else begin
                chosen[s] = wants[s] & -wants[s];
            end
        end
        granted[0] = chosen[0] & (chosen[1] | ~wants[1]);
        granted[1] = chosen[1] & (chosen[0] | ~wants[0]);
        pop = granted[0] | granted[1];
    end

    half_t [1:0] picked;
    half_t [1:0] ordered; // the point that orders reservations and stores
    half_t [1:0] landing; // written to every copy at the end of this cycle
    logic [HARTS-1:0] reserved;
    logic [HARTS-1:0][17:2] reserved_address;
    logic [1:0] performed;
    always_comb begin
        for (int s = 0; s < 2; s++) begin
            picked[s] = '0;
            for (int h = 0; h < HARTS; h++) begin
                if (granted[s][h]) begin
                    picked[s].valid = 1'b1;
                    picked[s].address |= head[h].address[17:3];
                    picked[s].data |= head[h].data[32*s+:32];
                    picked[s].mask |= head[h].mask[4*s+:4];
                    picked[s].reserve |= head[h].reserve;
                    picked[s].conditional |= head[h].conditional;
                    picked[s].hart |= HART_W'(h);
                end
            end
            if (beat_step[0]) begin
                picked[s].valid = |beat_request.mask[4*s+:4];
                picked[s].beat = 1'b1;
                picked[s].address |= beat_request.address;
                picked[s].data |= beat_request.data[32*s+:32];
                picked[s].mask |= beat_request.mask[4*s+:4];
            end
            performed[s] = ordered[s].valid && !ordered[s].reserve &&
                (!ordered[s].conditional || reserved[ordered[s].hart]);
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            ordered <= '0;
            reserved <= '0;
            landed <= '0;
            landed_failed <= '0;
        end
        else begin
            ordered <= picked;
            landed <= '0;
            landed_failed <= '0;
            for (int s = 0; s < 2; s++) begin
                if (ordered[s].valid && !ordered[s].beat) begin
                    landed[ordered[s].hart] <= 1'b1;
                    landed_failed[ordered[s].hart] <= ordered[s].conditional && !performed[s];
                end
            end
            // A hart's own reservation in this cycle replaces the one that
            // another hart's store ends.
            for (int h = 0; h < HARTS; h++) begin
                for (int s = 0; s < 2; s++) begin
                    if (performed[s] && (ordered[s].beat || ordered[s].hart != HART_W'(h)) &&
                            reserved_address[h] == {ordered[s].address, s[0]}) begin
                        reserved[h] <= 1'b0;
                    end
                end
                for (int s = 0; s < 2; s++) begin
                    if (ordered[s].valid && !ordered[s].beat && ordered[s].hart == HART_W'(h)) begin
                        if (ordered[s].reserve) begin
                            reserved[h] <= 1'b1;
                            reserved_address[h] <= {ordered[s].address, s[0]};
                        end
                        else if (ordered[s].conditional) begin
                            reserved[h] <= 1'b0;
                        end
                    end
                end
            end
        end
    end

    // The block RAMs' write inputs change only at clock edges, also when n_rst
    // falls; ordered is clear by the next edge.
    always_ff @(posedge clk) begin
        landing <= ordered;
        for (int s = 0; s < 2; s++) begin
            if (!performed[s]) begin
                landing[s].mask <= '0;
            end
        end
    end

`ifdef SYNTHESIS
    // Beats read through the write port of the first copy.
    logic [HARTS-1:0][63:0] written_row;
    assign beat_read_data = written_row[0];
    for (genvar h = 0; h < HARTS; h++) begin : copy
        ram_copy #(.BYTES(BYTES), .READ_WRITE_PORT(h == 0)) ram (
            .clk(clk), .read(read[h]), .read_address(read_address[h]), .read_data(read_data[h]),
            .write({landing[1].mask, landing[0].mask}), .write_address({landing[1].address, landing[0].address}),
            .write_data({landing[1].data, landing[0].data}), .written_row(written_row[h])
        );
    end
`else
    // Every copy always holds the same contents, so simulation keeps one array.
    localparam int ROWS = BYTES / 8;
    localparam int ROW_W = $clog2(ROWS);
    logic [63:0] storage [ROWS];
    always_ff @(posedge clk) begin
        for (int h = 0; h < HARTS; h++) begin
            if (read[h]) begin
                read_data[h] <= int'(read_address[h]) < ROWS ? storage[ROW_W'(read_address[h])] : '0;
            end
        end
        beat_read_data <= int'(landing[0].address) < ROWS ? storage[ROW_W'(landing[0].address)] : '0;
        for (int s = 0; s < 2; s++) begin
            for (int b = 0; b < 4; b++) begin
                if (landing[s].mask[b] && int'(landing[s].address) < ROWS) begin
                    storage[ROW_W'(landing[s].address)][32*s+8*b+:8] <= landing[s].data[8*b+:8];
                end
            end
        end
    end
`endif

`ifdef TANDEM_TRACE
    import "DPI-C" function void trace_landing(input int hart, input int address, input int data, input int mask);
    always_ff @(posedge clk) begin
        for (int s = 0; s < 2; s++) begin
            if (landing[s].mask != '0) begin
                trace_landing(int'(landing[s].hart), {14'b0, landing[s].address, s[0], 2'b00}, landing[s].data, int'(landing[s].mask));
            end
        end
    end
`endif
endmodule
