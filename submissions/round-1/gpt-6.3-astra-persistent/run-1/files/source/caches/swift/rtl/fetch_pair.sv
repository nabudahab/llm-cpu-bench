`include "cache_fabric_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "icache_config.vh"

// Direct-mapped instruction cache, one aligned 64-bit beat per line.
// Sample a word address on launch && ready. Return the containing
// 16-byte block, low address in bits 31:0. Fault bit i belongs to line i.
// The core maps each 64-bit refill to two EXTRA_W fields combinationally.
// Read_extra follows the fetched word order and validity. Preview
// the fill address one cycle before asserting instruction_read.
// Hold the result until consume or redirect. A redirect can replace
// the lookup on the same edge. A pending fabric beat drains before
// the replacement can launch.
// Invalidate accompanies a redirect and clears all valid bits before the
// next launch. Rising clk advances the port, asynchronous low n_rst
// restarts the validity sweep.
module fetch_pair #(
    parameter int EXTRA_W = 8
) (
    input logic clk,
    input logic n_rst,
    input logic launch,
    input logic [31:0] address,
    output logic ready,
    output logic valid,
    output logic [127:0] instructions,
    output logic [63:0] refill,
    input logic [1:0][EXTRA_W-1:0] write_extra,
    output logic [3:0][EXTRA_W-1:0] read_extra,
    output logic [1:0] fault,
    input logic consume,
    input logic redirect,
    input logic invalidate,
    cache_fabric_if.icache cache_bus
);
    import memory_bus_pkg::*;
    import memory_map_pkg::*;
    import soc_config_pkg::*;

    localparam int INDEX_W = `PRISM_ICACHE_IIDX_W;
    localparam int SETS = 1 << INDEX_W;
    localparam int STORAGE_BITS = $clog2(RAM_BYTES > BOOT_ROM_BYTES ? RAM_BYTES : BOOT_ROM_BYTES);
    localparam int HIGH_BITS = STORAGE_BITS > INDEX_W + 3 ? STORAGE_BITS - INDEX_W - 3 : 1;
    localparam int TAG_W = HIGH_BITS + 1; // RAM/ROM and the address bits above the index
    localparam int ROW_W = INDEX_W - 6; // 64 valid bits per distributed RAM word

    typedef logic [INDEX_W-1:0] index_t;
    typedef logic [TAG_W-1:0] tag_t;
    typedef enum logic [1:0] {SWEEP, LOOKUP, FILL, INSTALL} state_t;
    state_t state;
    logic [ROW_W-1:0] row;
    logic [63:0] validity[1 << ROW_W];
    logic [63:0] inserted;
    logic [31:0] saved_address;
    logic [31:0] fill_address;
    logic [31:0] next_fill;
    logic both_missing;
    index_t fill_index;
    tag_t fill_tag;
    logic present;
    logic [1:0] mapped;
    logic [1:0] resident;
    logic [1:0] hit;
    logic [1:0] missing;
    logic [1:0] filled;
    logic [1:0] rejected;
    logic [1:0] fill_mask;
    logic clearing;
    logic complete;
    logic install;
    logic refill_error;

    // The compact tag distinguishes memory regions and all addresses
    // within a region. Exclude unmapped addresses before using it.
    function automatic tag_t tag(input logic [31:0] location);
        return {location - RAM_BASE < RAM_BYTES, location[INDEX_W+3 +: HIGH_BITS]};
    endfunction

    assign missing = mapped & ~(hit | filled);
    assign valid = present && state == LOOKUP && missing == 0;
    assign fault = ~mapped | (filled & rejected);
    assign ready = state == LOOKUP && !invalidate && (redirect || !present || (valid && consume));

    // Expose the next miss while the local read port can sample it.
    // For two misses, the low beat installs while the high beat starts.
    // Keep each address and bank select through its own installation.
    assign next_fill = {saved_address[31:4], state == INSTALL || !missing[0], 3'b0};
    always_ff @(posedge clk) begin
        if (state == LOOKUP || state == INSTALL) begin
            fill_address <= next_fill;
            fill_mask <= next_fill[3] ? 2'b10 : 2'b01;
            both_missing <= state == LOOKUP && &missing;
        end
    end
    assign fill_index = fill_address[3 +: INDEX_W];
    assign fill_tag = tag(fill_address);
    assign cache_bus.instruction_read = state == FILL;
    assign cache_bus.instruction_address = state == FILL ? fill_address : next_fill;
    assign complete = state == FILL && !cache_bus.instruction_wait;
    assign install = state == INSTALL && !refill_error && !invalidate;
    always_ff @(posedge clk) begin
        if (complete) begin
            refill <= cache_bus.instruction_data;
            refill_error <= cache_bus.instruction_error;
        end
    end

    for (genvar bank = 0; bank < 2; bank++) begin : banks
        logic [31:0] location;
        index_t index;
        tag_t saved_tag;
        tag_t read_tag;
        beat_t read_line;
        beat_t returned;
        logic [1:0][EXTRA_W-1:0] metadata;
        logic [1:0][EXTRA_W-1:0] returned_extra;
        assign location = {address[31:4], 1'(bank), 3'b0};
        assign index = location[3 +: INDEX_W];
        assign hit[bank] = resident[bank] && read_tag == saved_tag;
        assign instructions[64*bank +: 64] = filled[bank] ? returned : read_line;
        assign read_extra[2*bank +: 2] = filled[bank] ? returned_extra : metadata;

        block_ram #(.WIDTH(64 + TAG_W + 2*EXTRA_W), .WORDS(SETS/2)) lines (
            .clk(clk),
            .write_enable(install && fill_mask[bank]),
            .write_address(fill_index[INDEX_W-1:1]),
            .write_data({fill_tag, write_extra, refill}),
            .read_enable(ready && launch),
            .read_address(index[INDEX_W-1:1]),
            .read_data({read_tag, metadata, read_line})
        );

        always_ff @(posedge clk) begin
            if (ready && launch) begin
                saved_tag <= tag(location);
                mapped[bank] <= location - RAM_BASE < RAM_BYTES ||
                    location - BOOT_ROM_BASE < BOOT_ROM_BYTES;
                resident[bank] <= validity[index[INDEX_W-1:6]][index[5:0]];
            end
            if (state == INSTALL && fill_mask[bank]) begin
                returned <= refill;
                returned_extra <= write_extra;
                rejected[bank] <= refill_error;
            end
        end
    end

    // Both words of the line install together. Only one fill can update
    // a row, so the read-modify-write is exclusive to this installation.
    assign inserted = validity[fill_index[INDEX_W-1:6]] | (64'b1 << fill_index[5:0]);
    always_ff @(posedge clk) begin
        if (state == SWEEP) begin
            validity[row] <= '0;
        end
        else if (install) begin
            validity[fill_index[INDEX_W-1:6]] <= inserted;
        end
        if (ready && launch) begin
            saved_address <= address;
        end
    end

    // SWEEP excludes reads after reset and FENCE.I. LOOKUP can replace
    // a consumed block on the same edge. FILL holds the miss address until
    // completion. INSTALL gives the core one cycle to predecode the local
    // copy before bypassing both the word and its metadata to the lookup.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= SWEEP;
            row <= '0;
            present <= 1'b0;
            filled <= '0;
            clearing <= 1'b0;
        end
        else begin
            if (ready) begin
                present <= launch;
            end
            else if (redirect) begin
                present <= 1'b0;
            end
            case (state)
                SWEEP: begin
                    row <= row + 1'b1;
                    if (&row) begin
                        state <= LOOKUP;
                    end
                end

                LOOKUP: begin
                    if (ready || redirect) begin
                        filled <= '0;
                    end
                    if (invalidate) begin
                        state <= SWEEP;
                    end
                    else if (present && !valid && !redirect) begin
                        state <= FILL;
                    end
                end

                FILL: begin
                    if (invalidate) begin
                        clearing <= 1'b1;
                    end
                    if (complete) begin
                        state <= (clearing || invalidate) ? SWEEP : INSTALL;
                        clearing <= 1'b0;
                    end
                end

                INSTALL: begin
                    if (invalidate) begin
                        state <= SWEEP;
                    end
                    else if (both_missing && present && !redirect) begin
                        state <= FILL;
                    end
                    else begin
                        state <= LOOKUP;
                    end
                    filled <= present && !redirect ? filled | fill_mask : '0;
                end
            endcase
        end
    end
endmodule
