`include "cache_fabric_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// Present next_pc on each rising clk edge with advance. While valid,
// current_pc identifies the outstanding window. Hold it until ready, or
// discard it on a redirect. A discarded ROM miss still fills the buffer.
// Return instructions in PC order with the first in bits 31:0. Consume
// words only within the same ROM beat or inside installed RAM.
// Asynchronous low n_rst invalidates the buffer and request.
module stream_fetch (
    input logic clk,
    input logic n_rst,
    input logic advance,
    input riscv_pkg::word_t next_pc,
    input logic valid,
    input riscv_pkg::word_t current_pc,
    output logic ready,
    output logic error,
    output riscv_pkg::word_t [2:0] instructions,
    cache_fabric_if fabric
);
    import memory_map_pkg::*;
    import riscv_pkg::*;
    import memory_bus_pkg::*;

    // Only the ROM needs buffering. Each entry holds one aligned pair,
    // indexed by the low six beat bits. An error belongs to that pair.
    typedef struct packed {
        logic [31:9] tag;
        logic error;
        beat_t pair;
    } entry_t;
    entry_t entries[64];
    logic [63:0] present;
    entry_t entry;
    entry_t incoming;
    logic [5:0] index_pc;
    logic [5:0] lookup;
    logic filling;
    word_t pending_address;
    logic pending;
    logic ram;
    logic rom;
    logic hit;
    word_t [3:0] banks;
    word_t [1:0] rom_pair;

    assign fabric.fetch_enable = advance;
    assign fabric.fetch_offset = next_pc - RAM_BASE;
    assign fabric.instruction_read = pending;
    assign fabric.instruction_address = pending_address;

    assign index_pc = current_pc[8:3];
    assign lookup = advance ? next_pc[8:3] : index_pc;
    assign filling = pending && !fabric.instruction_wait;
    assign incoming = {pending_address[31:9], fabric.instruction_error, fabric.instruction_data};
    assign hit = present[index_pc] && entry.tag == current_pc[31:9];
    assign ram = is_reservable(current_pc);
    assign rom = current_pc - BOOT_ROM_BASE < soc_config_pkg::BOOT_ROM_BYTES;
    assign ready = !rom || hit;
    assign error = !ram && (!rom || entry.error);
    assign banks = fabric.fetch_beats;
    assign rom_pair = entry.pair;

    // Register the source of the first word with the read request.
    // A stall keeps those selects with the RAM response. The ROM pair
    // can arrive later, after its outstanding fill completes.
    logic next_ram;
    logic [3:0] first_bank;
    logic [1:0] first_rom;
    assign next_ram = is_reservable(next_pc);
    always_ff @(posedge clk) begin
        if (advance) begin
            first_bank <= next_ram ? 4'b1 << next_pc[3:2] : '0;
            first_rom <= next_ram ? '0 : 2'b1 << next_pc[2];
        end
    end

    // RAM supplies four word positions. The even beat follows the
    // odd one on a row crossing. ROM uses only the matching pair.
    for (genvar i = 0; i < 3; i++) begin : reorder
        assign instructions[i] = ({32{first_bank[0]}} & banks[i]) |
            ({32{first_bank[1]}} & banks[(i+1)%4]) |
            ({32{first_bank[2]}} & banks[(i+2)%4]) |
            ({32{first_bank[3]}} & banks[(i+3)%4]) |
            ({32{first_rom[0]}} & rom_pair[i%2]) |
            ({32{first_rom[1]}} & rom_pair[(i+1)%2]);
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            pending <= 1'b0;
            present <= '0;
        end
        else if (pending) begin
            if (!fabric.instruction_wait) begin
                present[pending_address[8:3]] <= 1'b1;
                pending <= 1'b0;
            end
        end
        // The restart overlay replaces the reset pair only until all harts
        // fetch the restart entry. Recheck this pair on every later visit.
        else if (valid && advance && current_pc == BOOT_ROM_BASE) begin
            present[index_pc] <= 1'b0;
        end
        else if (valid && rom && !hit) begin
            pending <= 1'b1;
        end
    end

    always_ff @(posedge clk) begin
        if (!pending) begin
            pending_address <= {current_pc[31:3], 3'b0};
        end
        // Read the ROM buffer in parallel with RAM. A redirect can
        // start a lookup on the return edge of a discarded miss. Use
        // the returning line for that index and compare its tag after
        // the edge, just as for a held miss receiving its own fill.
        if (filling) begin
            entries[pending_address[8:3]] <= incoming;
        end
        if (filling && pending_address[8:3] == lookup) begin
            entry <= incoming;
        end
        else begin
            entry <= entries[lookup];
        end
    end
endmodule
