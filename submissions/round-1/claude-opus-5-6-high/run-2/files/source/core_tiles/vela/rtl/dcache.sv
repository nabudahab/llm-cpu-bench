`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// 32-KiB direct-mapped write-through data cache of RAM lines, with store
// forwarding. The core's stage numbers name the ports.
//
// X1 presents x1_address. In X2, x2_hit says whether the line is present and
// x2_word and x2_beat return data with every older store merged. x2_word is the
// addressed 32-bit word and x2_beat the aligned 8 bytes. The core announces its
// stores through x2_store, x3_store and x4_store. x4_store writes the cache by index, so
// raise it only for a store whose line was present in X2. While x2_replay is high the
// read returns replay_data instead of cache data.
//
// fill installs fill_data in a cycle without an invalidation. It drops the line
// when that line is invalidated first or no cycle is free soon. Present fill only
// while no load or store is in X1 to X4; the next one may leave the issue stage
// once fill_busy is low.
// An invalidation applied in the cycle of a read affects later reads only.
module dcache (
    input logic clk,
    input logic rst,
    output logic busy, // clearing tags after reset

    input logic [31:0] x1_address,
    output logic x2_hit,
    output logic [31:0] x2_word,
    output logic [63:0] x2_beat,
    input logic x2_replay,
    input logic [63:0] replay_data,

    input logic x2_store,
    input logic x3_store,
    input logic [31:3] x3_address,
    input logic [63:0] x3_store_data,
    input logic [7:0] x3_store_mask,
    input logic x4_store,
    input logic [31:3] x4_address,
    input logic [63:0] x4_store_data,
    input logic [7:0] x4_store_mask,

    input logic fill,
    input logic [31:5] fill_line,
    input logic [255:0] fill_data,
    input logic fill_data_changes, // fill_data holds another line from the next cycle
    output logic fill_busy,
    input logic invalidate,
    input logic [31:5] invalidate_line
);
    localparam int RAM_W = $clog2(soc_config_pkg::RAM_BYTES);
    localparam int TAG_W = RAM_W - 15;
    localparam int LINES = soc_config_pkg::RAM_BYTES / 32;

    logic [31:0] x2_address;
    logic [63:0] ram_data;

    // The tag names the line that owns an index. present holds one bit per RAM line,
    // so an invalidation clears its bit without reading a tag.
    (* ram_style = "block" *) logic [TAG_W:0] tag_ram [1024];
    (* ram_style = "block" *) logic present [LINES];
    logic [TAG_W:0] x2_tag;
    logic x2_present;
    logic clearing;
    logic [9:0] clear_index;

    logic pending;        // a line waits for an idle write cycle
    logic [31:5] pending_line;
    logic [31:5] fill_line_now;
    logic [2:0] attempts;
    logic install;
    logic drop;           // give up on a line that cannot be installed this cycle

    assign busy = clearing;
    assign fill_line_now = fill ? fill_line : pending_line;
    assign install = (fill || pending) && !invalidate;
    assign drop = invalidate_line == fill_line_now || fill_data_changes || (!fill && attempts == 3'd7);
    assign fill_busy = (fill || pending) && invalidate;

    always_ff @(posedge clk) begin
        pending <= fill_busy && !drop;
        pending_line <= fill_line_now;
        attempts <= fill ? 3'd0 : attempts + 3'd1;
        if (clearing) begin
            clear_index <= clear_index + 10'd1;
            clearing <= clear_index != 10'h3ff;
        end
        if (rst) begin
            pending <= 1'b0;
            clearing <= 1'b1;
            clear_index <= '0;
        end
    end

    always_ff @(posedge clk) begin
        x2_tag <= tag_ram[x1_address[14:5]];
        if (clearing || install) begin
            tag_ram[clearing ? clear_index : fill_line_now[14:5]] <=
                clearing ? '0 : {1'b1, fill_line_now[RAM_W-1:15]};
        end
    end
    always_ff @(posedge clk) begin
        x2_present <= present[x1_address[RAM_W-1:5]];
        if (invalidate || install) begin
            present[invalidate ? invalidate_line[RAM_W-1:5] : fill_line_now[RAM_W-1:5]] <= install;
        end
    end

    dcache_ram data_ram (
        .clk(clk), .read_beat(x1_address[14:3]), .read_data(ram_data),
        .write_enable(install ? '1 : x4_store ? 32'(x4_store_mask) << {x4_address[4:3], 3'b0} : '0),
        .write_line(install ? fill_line_now[14:5] : x4_address[14:5]),
        .write_data(install ? fill_data : {4{x4_store_data}})
    );

    // A load can meet stores one, two and three stages ahead of it. Their
    // addresses are compared in X1; in X2 those stores are in X3, X4 and X5.
    logic match_x3;
    logic match_x4;
    logic match_x5;
    logic [63:0] x5_store_data;
    logic [7:0] x5_store_mask;
    logic [63:0] forward_data;
    logic [7:0] forward_mask;
    logic [31:0] forward_word;
    logic [3:0] forward_word_mask;

    always_ff @(posedge clk) begin
        x2_address <= x1_address;
        match_x3 <= x2_store && x2_address[RAM_W-1:3] == x1_address[RAM_W-1:3];
        match_x4 <= x3_store && x3_address[RAM_W-1:3] == x1_address[RAM_W-1:3];
        match_x5 <= x4_store && x4_address[RAM_W-1:3] == x1_address[RAM_W-1:3];
        x5_store_data <= x4_store_data;
        x5_store_mask <= x4_store_mask;
    end

    always_comb begin
        for (int lane = 0; lane < 8; lane++) begin
            logic from_x3;
            logic from_x4;
            logic from_x5;
            from_x3 = match_x3 && x3_store_mask[lane];
            from_x4 = match_x4 && x4_store_mask[lane];
            from_x5 = match_x5 && x5_store_mask[lane];
            forward_mask[lane] = from_x3 || from_x4 || from_x5 || x2_replay;
            forward_data[8*lane +: 8] = x2_replay ? replay_data[8*lane +: 8] :
                from_x3 ? x3_store_data[8*lane +: 8] :
                from_x4 ? x4_store_data[8*lane +: 8] : x5_store_data[8*lane +: 8];
            x2_beat[8*lane +: 8] = forward_mask[lane] ? forward_data[8*lane +: 8] : ram_data[8*lane +: 8];
        end
        forward_word = x2_address[2] ? forward_data[63:32] : forward_data[31:0];
        forward_word_mask = x2_address[2] ? forward_mask[7:4] : forward_mask[3:0];
        for (int lane = 0; lane < 4; lane++) begin
            x2_word[8*lane +: 8] = forward_word_mask[lane] ? forward_word[8*lane +: 8] :
                x2_address[2] ? ram_data[32+8*lane +: 8] : ram_data[8*lane +: 8];
        end
    end

    assign x2_hit = x2_tag == {1'b1, x2_address[RAM_W-1:15]} && x2_present;
endmodule
