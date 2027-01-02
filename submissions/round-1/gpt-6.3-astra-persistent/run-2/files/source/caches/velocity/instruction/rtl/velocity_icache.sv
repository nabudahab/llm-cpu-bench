`include "icache_config.vh"
`include "cache_fabric_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// Direct-mapped, synchronous instruction pairs on clk. probe accepts one
// word-aligned PC when ready. Hold the resulting line and PC until take or
// discard. A refill survives discard, but invalidate clears every row after
// the outstanding beat drains. Asynchronous low n_rst starts a cold sweep.
// A lookup outside installed RAM and ROM returns a fault without bus traffic.
// When extra_valid accompanies valid, extra holds the next sequential pair
// from the opposite bank. At least one pair contains no branch or jump.
// Consume through the first predicted transfer or discard the extension.
// The caller encodes the fabric beat into PAIR_BITS bits on the refill
// completion edge. Both hits and bypasses return this representation.
module velocity_icache #(
    parameter int PAIR_BITS = 64
) (
    input logic clk,
    input logic n_rst,
    input logic probe,
    input logic [31:0] probe_pc,
    output logic ready,
    input logic discard,
    input logic invalidate,
    output logic valid,
    output logic fault,
    output logic [31:0] pc,
    input logic [PAIR_BITS-1:0] encoded,
    output logic [PAIR_BITS-1:0] line,
    output logic extra_valid,
    output logic [PAIR_BITS-1:0] extra,
    input logic take,
    cache_fabric_if.icache cache_bus
);
    import memory_map_pkg::*;
    localparam int INDEX = `PRISM_ICACHE_IIDX_W;
    localparam int RAM_BITS = $clog2(soc_config_pkg::RAM_BYTES);
    localparam int ROM_BITS = $clog2(soc_config_pkg::BOOT_ROM_BYTES);
    localparam int UPPER = RAM_BITS > ROM_BITS ? RAM_BITS : ROM_BITS;
    localparam int TAG = UPPER > INDEX + 3 ? UPPER - INDEX - 3 : 1;
    localparam int COLD_BITS = 8; // 256 writes to invalidate the whole cache
    localparam int GROUP = 1 << (INDEX - COLD_BITS);
    typedef logic [COLD_BITS-1:0] group_id_t;
    typedef logic [GROUP-1:0] bitmap_t;

    // High bits identify the region. Low address bits plus that region bit
    // uniquely identify an installed beat, including for non-power-of-two RAM.
    typedef struct packed {
        logic linear;
        logic ram;
        logic [TAG-1:0] tag;
        logic [PAIR_BITS-1:0] data;
    } row_t;
    row_t row[2];
    row_t requested;
    row_t subsequent;
    row_t write_row;
    (* ram_style = "block" *) bitmap_t installed[1 << COLD_BITS];
    group_id_t sweep;
    group_id_t write_group;
    bitmap_t write_bits;
    bitmap_t probed_group;
    bitmap_t probed_slot;
    bitmap_t subsequent_group;
    logic [3:0] next_pair;
    logic [INDEX-2:0] even_address;
    logic install;
    logic live;
    logic [TAG-1:0] tag;
    logic occupied;
    logic fetch_ram;
    logic legal;
    logic hit;
    logic pending_clear;
    logic refill_error;
    logic returned;
    logic advance;

    // Clear the validity bitmap, stream hits or hold pc while a miss
    // refills. Bypass the returned beat until the consumer accepts it.
    typedef enum logic [1:0] {CLEAR, LOOKUP, REFILL} state_t;
    state_t state;
    logic [PAIR_BITS-1:0] fill_data;

    assign tag = pc[INDEX+3 +: TAG];
    assign live = |(probed_group & probed_slot);
    assign requested = row[pc[3]];
    assign hit = live && requested.ram == fetch_ram && requested.tag == tag;
    assign line = returned ? fill_data : requested.data;
    // Extend inside a 128-byte region. The four-bit increment stays
    // within a validity slot and never carries into the cache tag.
    // An odd probe reads the next even row in parallel.
    assign next_pair = probe_pc[6:3] + 1'b1;
    assign even_address = {probe_pc[INDEX+2:7], next_pair[3:1]};
    assign subsequent = row[~pc[3]];
    assign extra_valid = !(&pc[6:3]) && |(subsequent_group & probed_slot) &&
        subsequent.ram == fetch_ram && subsequent.tag == tag &&
        (subsequent.linear || (requested.linear && !returned));
    assign extra = subsequent.data;
    assign fault = !legal || (returned && refill_error);
    assign valid = occupied && state == LOOKUP && (returned || !legal || hit);
    assign ready = state == LOOKUP && (!occupied || (valid && take));
    assign advance = ready && probe;
    assign cache_bus.instruction_read = state == REFILL;
    assign cache_bus.instruction_address = {pc[31:3], 3'b000};

    // Limit the prediction to one of the two pairs. When a
    // refill bypasses a bank, only the other bank has a usable
    // linear bit. A serialized instruction or fault restarts fetch.
    function automatic logic straight(input logic [6:0] opcode);
        return !(opcode inside {7'h63, 7'h67, 7'h6f}); // branch, JALR, JAL
    endfunction

    logic linear;
    assign linear = straight(cache_bus.instruction_data[6:0]) && straight(cache_bus.instruction_data[38:32]);
    assign install = state == REFILL && !cache_bus.instruction_wait && !cache_bus.instruction_error;
    assign write_row = {linear, fetch_ram, tag, encoded};
    for (genvar i = 0; i < 2; i++) begin : banks
        block_ram #(.WIDTH($bits(row_t)), .WORDS(1 << (INDEX-1))) row_memory (
            .clk(clk), .read_enable(advance),
            .read_address(i == 0 ? even_address : probe_pc[4 +: INDEX-1]), .read_data(row[i]),
            .write_enable(install && pc[3] == 1'(i)),
            .write_address(pc[4 +: INDEX-1]), .write_data(write_row)
        );
    end

    assign write_group = state == CLEAR ? sweep : pc[3 +: COLD_BITS];
    // A miss keeps the bitmap and slot of its initial lookup until
    // the refill writes them. Discard cancels the response but cannot
    // start another probe during REFILL. CLEAR owns the write port.
    assign write_bits = probed_group | probed_slot;
    always_ff @(posedge clk) begin
        if (advance) begin
            probed_group <= installed[probe_pc[3 +: COLD_BITS]];
            subsequent_group <= installed[{probe_pc[7 +: COLD_BITS-4], next_pair}];
            probed_slot <= bitmap_t'(1) << probe_pc[INDEX+2:COLD_BITS+3];
        end
        if (state == CLEAR || install) begin
            installed[write_group] <= state == CLEAR ? '0 : write_bits;
        end
    end

    always_ff @(posedge clk) begin
        if (advance) begin
            pc <= probe_pc;
            fetch_ram <= is_reservable(probe_pc);
            legal <= is_reservable(probe_pc) || probe_pc - BOOT_ROM_BASE < soc_config_pkg::BOOT_ROM_BYTES;
        end
        if (state == REFILL) begin
            fill_data <= encoded;
            refill_error <= cache_bus.instruction_error;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= CLEAR;
            sweep <= '0;
            occupied <= 1'b0;
            pending_clear <= 1'b0;
            returned <= 1'b0;
        end
        else begin
            if (discard || invalidate) begin
                occupied <= 1'b0;
            end
            else if (ready) begin
                occupied <= probe;
            end
            case (state)
                CLEAR: begin
                    sweep <= sweep + 1'b1;
                    if (&sweep) begin
                        state <= LOOKUP;
                    end
                end

                LOOKUP: begin
                    if (invalidate) begin
                        state <= CLEAR;
                        returned <= 1'b0;
                    end
                    else if (ready || discard) begin
                        returned <= 1'b0;
                    end
                    else if (occupied && !valid) begin
                        state <= REFILL;
                    end
                end

                REFILL: begin
                    // A redirect cannot cancel a fabric beat already issued.
                    if (invalidate) begin
                        pending_clear <= 1'b1;
                    end
                    if (!cache_bus.instruction_wait) begin
                        state <= pending_clear || invalidate ? CLEAR : LOOKUP;
                        pending_clear <= 1'b0;
                        returned <= occupied && !discard && !invalidate;
                    end
                end

                default: begin
                    state <= CLEAR;
                end
            endcase
        end
    end
endmodule
