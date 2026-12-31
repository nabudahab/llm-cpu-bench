`include "tandem_pkg.vh"

// Loads and stores of lane A. Everything advances one stage per cycle.
//
// address is valid in E1 and goes straight to this hart's RAM copy, whose
// doubleword returns on ram_data in E2. Stores leave through store_out from W
// and wait in an eight-entry buffer until landed says that every RAM copy
// holds the oldest one; loads take the bytes of older stores from the buffer.
// Issue a store only while store_ok is set.
//
// redo in E2 asks for the instruction to be issued again: REDO_ALONE for an
// address outside RAM or a misaligned one, REDO_AGAIN when a load follows a
// store to the same bytes whose data is still being computed.
module load_store_unit #(
    parameter logic [31:0] RAM_BASE = 32'h80000000,
    parameter logic [31:0] RAM_BYTES = 32'h20000
) (
    input logic clk,
    input logic n_rst,
    input logic [31:0] base,
    input logic [11:0] offset,
    input logic [31:0] address, // base plus the sign-extended offset
    input logic valid, // a load or store occupies E1
    input logic store,
    input logic [1:0] size, // log2 of bytes
    input logic is_unsigned,
    input logic float,
    input logic bypass_buffer, // E1: return the RAM's data even if a store is buffered
    input logic kill_1, // the instruction in E1, E2, E3 or W must have no effect
    input logic kill_2,
    input logic kill_3,
    input logic kill_4,
    input logic [31:0] store_word, // E2
    input logic [63:0] store_float, // E2
    input logic late_data, // E2: the word arrives on late_word in E3 instead
    input logic [31:0] late_word,
    input tandem_pkg::store_t system_store, // performed as if in W; the pipeline must be empty
    input logic [63:0] ram_data,
    input logic landed,
    output logic [31:0] word, // E2, aligned word load
    output logic [31:0] extended, // E2, sign- or zero-extended load of any size
    output logic [63:0] double, // E2
    output tandem_pkg::redo_t redo, // E2
    output logic [31:0] address_2,
    output tandem_pkg::store_t store_out, // W
    output logic store_ok,
    output logic empty // no store was in flight or buffered in the previous cycle, nor sent by system_store
);
    import tandem_pkg::*;

    localparam int ENTRIES = 8;
    localparam int ENTRY_W = $clog2(ENTRIES);

    typedef struct packed {
        logic valid;
        logic store;
        logic [1:0] size;
        logic is_unsigned;
        logic float;
        logic [31:0] address;
    } access_t;

    access_t a2;
    store_t s3; // data lacks a late word
    logic late_3;
    logic [1:0] size_3;
    store_t s4;
    assign address_2 = a2.address;

    // Buffer. coverage[i] keeps the bytes that no younger entry replaces, so at
    // most one entry supplies each byte.
    logic [ENTRY_W:0] oldest;
    logic [ENTRY_W:0] tail;
    logic [ENTRIES-1:0] occupied;
    logic [ENTRIES-1:0][14:0] entry_address;
    logic [ENTRIES-1:0][63:0] entry_data;
    logic [ENTRIES-1:0][7:0] coverage;
    logic [ENTRIES-1:0][7:0] next_coverage; // after the store in W joins
    logic push;
    assign store_out.valid = s4.valid && !kill_4;
    assign store_out.address = s4.address;
    assign store_out.data = s4.data;
    assign store_out.mask = s4.mask;
    assign store_out.reserve = s4.reserve;
    assign store_out.conditional = s4.conditional;
    assign push = store_out.valid;
    always_comb begin
        for (int i = 0; i < ENTRIES; i++) begin
            next_coverage[i] = coverage[i];
            if (s4.valid && entry_address[i] == s4.address[17:3]) begin
                next_coverage[i] = coverage[i] & ~s4.mask;
            end
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            oldest <= '0;
            tail <= '0;
            occupied <= '0;
        end
        else begin
            if (landed) begin
                oldest <= oldest + 1'b1;
                occupied[oldest[ENTRY_W-1:0]] <= 1'b0;
            end
            if (push) begin
                tail <= tail + 1'b1;
                occupied[tail[ENTRY_W-1:0]] <= 1'b1;
            end
        end
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < ENTRIES; i++) begin
            // A killed store leaves its bytes in a slot that stays free.
            if (s4.valid && tail[ENTRY_W-1:0] == ENTRY_W'(i)) begin
                entry_address[i] <= s4.address[17:3];
                entry_data[i] <= s4.data;
                coverage[i] <= s4.mask;
            end
            else if (push) begin
                coverage[i] <= next_coverage[i];
            end
        end
    end

    // Older stores to the doubleword of the load entering E2. Every store moves
    // on by one stage before the load uses the match, and the one in W enters
    // the buffer. A store that is killed meanwhile needs no attention:
    // whatever kills it also kills the younger load.
    //
    // The doubleword addresses are compared before the address sum is known:
    // carry is the sum's carry into bit 3.
    logic carry;
    logic [3:0] low_sum;
    assign low_sum = {1'b0, base[2:0]} + {1'b0, offset[2:0]};
    assign carry = low_sum[3];
    function automatic logic is_at(
        input logic [17:3] a, input logic [17:3] b, input logic carry_in, input logic [17:3] c
    );
        logic [17:3] sums;
        logic [17:3] carries;
        sums = a ^ b ^ c;
        carries = (a & b) | ((a | b) & ~c);
        return sums == {carries[16:3], carry_in};
    endfunction

    logic at_2;
    logic at_3;
    logic at_4;
    logic [ENTRIES-1:0] at_entry;
    logic [17:3] offset_high;
    assign offset_high = {{6{offset[11]}}, offset[11:3]};
    always_comb begin
        at_2 = is_at(base[17:3], offset_high, carry, a2.address[17:3]);
        at_3 = is_at(base[17:3], offset_high, carry, s3.address[17:3]);
        at_4 = is_at(base[17:3], offset_high, carry, s4.address[17:3]);
        for (int i = 0; i < ENTRIES; i++) begin
            at_entry[i] = is_at(base[17:3], offset_high, carry, entry_address[i]);
        end
    end

    logic match_3;
    logic match_4;
    logic [ENTRIES-1:0][7:0] from_entry; // bytes that the load takes from each buffered store
    logic [7:0] mask_2; // bytes of the access in E2
    always_ff @(posedge clk) begin
        match_3 <= !bypass_buffer && a2.valid && a2.store && at_2;
        match_4 <= !bypass_buffer && s3.valid && at_3;
        for (int i = 0; i < ENTRIES; i++) begin
            if (s4.valid && tail[ENTRY_W-1:0] == ENTRY_W'(i)) begin
                from_entry[i] <= s4.mask & {8{!bypass_buffer && at_4}};
            end
            else begin
                from_entry[i] <= next_coverage[i] & {8{!bypass_buffer && occupied[i] && at_entry[i]}};
            end
        end
    end

    logic [7:0] from_3;
    logic [7:0] from_4;
    always_comb begin
        from_3 = s3.mask & {8{match_3}};
        from_4 = s4.mask & {8{match_4}};
    end

    // Bytes from older stores; the youngest store wins. A byte that none supplies
    // is zero in forward_data.
    logic [7:0] forwarded;
    logic [7:0][7:0] forward_data;
    always_comb begin
        for (int b = 0; b < 8; b++) begin
            logic [7:0] low;
            logic [7:0] middle;
            logic [7:0] high;
            logic any_entry;
            low = '0;
            middle = '0;
            high = '0;
            any_entry = 1'b0;
            for (int i = 0; i < 3; i++) begin
                low |= {8{from_entry[i][b]}} & entry_data[i][8*b+:8];
                middle |= {8{from_entry[i+3][b]}} & entry_data[i+3][8*b+:8];
            end
            for (int i = 6; i < ENTRIES; i++) begin
                high |= {8{from_entry[i][b]}} & entry_data[i][8*b+:8];
            end
            for (int i = 0; i < ENTRIES; i++) begin
                any_entry |= from_entry[i][b];
            end
            if (from_4[b]) begin
                high = s4.data[8*b+:8];
            end
            if (from_3[b]) begin
                forward_data[b] = s3.data[8*b+:8];
            end
            else if (from_4[b]) begin
                forward_data[b] = high;
            end
            else begin
                forward_data[b] = low | middle | high;
            end
            forwarded[b] = from_3[b] || from_4[b] || any_entry;
        end
    end

    // Load data. The RAM's data arrives last, so everything that selects its
    // bytes is ready before it: lane[r][k] puts byte k of the doubleword into
    // byte r of the result, and sign[k] copies its top bit into the bytes above.
    logic [3:0][7:0] lane;
    logic [7:0] sign;
    (* keep = "true" *) logic [3:0][7:0] ram_lane; // for bytes that come from the RAM
    (* keep = "true" *) logic [7:0] ram_sign;
    (* keep = "true" *) logic [31:0] stored; // the result's bytes from older stores
    (* keep = "true" *) logic stored_sign;
    logic fill;
    logic [7:0][7:0] ram_byte;
    assign ram_byte = ram_data;
    always_comb begin
        lane = '0;
        sign = '0;
        case (a2.size)
            2'd0: begin
                lane[0][a2.address[2:0]] = 1'b1;
                sign[a2.address[2:0]] = !a2.is_unsigned;
            end

            2'd1: begin
                lane[0][{a2.address[2:1], 1'b0}] = 1'b1;
                lane[1][{a2.address[2:1], 1'b1}] = 1'b1;
                sign[{a2.address[2:1], 1'b1}] = !a2.is_unsigned;
            end

            default: begin
                for (int r = 0; r < 4; r++) begin
                    lane[r][{a2.address[2], 2'(r)}] = 1'b1;
                end
            end
        endcase
        stored = '0;
        stored_sign = 1'b0;
        for (int k = 0; k < 8; k++) begin
            for (int r = 0; r < 4; r++) begin
                ram_lane[r][k] = lane[r][k] && !forwarded[k];
                stored[8*r+:8] |= forward_data[k] & {8{lane[r][k]}};
            end
            ram_sign[k] = sign[k] && !forwarded[k];
            stored_sign |= forward_data[k][7] && sign[k];
        end
    end
    always_comb begin
        extended = stored;
        fill = stored_sign;
        for (int k = 0; k < 8; k++) begin
            for (int r = 0; r < 4; r++) begin
                extended[8*r+:8] |= ram_byte[k] & {8{ram_lane[r][k]}};
            end
            fill |= ram_byte[k][7] && ram_sign[k];
        end
        if (!a2.size[1]) begin
            extended[31:16] = {16{fill}};
            if (!a2.size[0]) begin
                extended[15:8] = {8{fill}};
            end
        end
    end

    // The aligned word is separate because it is bypassed in the same cycle.
    (* keep = "true" *) logic [3:0] ram_low; // bytes that come from the RAM's lower word
    (* keep = "true" *) logic [3:0] ram_high;
    (* keep = "true" *) logic [31:0] stored_word;
    always_comb begin
        for (int b = 0; b < 8; b++) begin
            double[8*b+:8] = (ram_byte[b] & {8{!forwarded[b]}}) | forward_data[b];
        end
        for (int b = 0; b < 4; b++) begin
            ram_low[b] = !a2.address[2] && !forwarded[b];
            ram_high[b] = a2.address[2] && !forwarded[b+4];
            stored_word[8*b+:8] = a2.address[2] ? forward_data[b+4] : forward_data[b];
            word[8*b+:8] = (ram_byte[b] & {8{ram_low[b]}}) | (ram_byte[b+4] & {8{ram_high[b]}}) | stored_word[8*b+:8];
        end
    end

    // Address checks.
    logic [31:0] ram_offset;
    logic misaligned;
    assign ram_offset = a2.address - RAM_BASE;
    always_comb begin
        case (a2.size)
            2'd0: begin
                misaligned = 1'b0;
            end

            2'd1: begin
                misaligned = a2.address[0];
            end

            2'd2: begin
                misaligned = |a2.address[1:0];
            end

            default: begin
                misaligned = |a2.address[2:0];
            end
        endcase
        redo = REDO_NONE;
        if (a2.valid && (misaligned || ram_offset >= RAM_BYTES)) begin
            redo = REDO_ALONE;
        end
        else if (a2.valid && !a2.store && late_3 && (from_3 & mask_2) != '0) begin
            redo = REDO_AGAIN;
        end
    end

    function automatic logic [31:0] spread(input logic [31:0] value, input logic [1:0] width);
        case (width)
            2'd0: begin
                return {4{value[7:0]}};
            end

            2'd1: begin
                return {2{value[15:0]}};
            end

            default: begin
                return value;
            end
        endcase
    endfunction

    always_comb begin
        case (a2.size)
            2'd0: begin
                mask_2 = 8'h01 << a2.address[2:0];
            end

            2'd1: begin
                mask_2 = 8'h03 << {a2.address[2:1], 1'b0};
            end

            2'd2: begin
                mask_2 = 8'h0f << {a2.address[2], 2'b00};
            end

            default: begin
                mask_2 = 8'hff;
            end
        endcase
    end

    logic [31:0] late_spread;
    assign late_spread = spread(late_word, size_3);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            a2 <= '0;
            s3 <= '0;
            s4 <= '0;
        end
        else begin
            a2.valid <= valid && !kill_1;
            a2.store <= store;
            a2.size <= size;
            a2.is_unsigned <= is_unsigned;
            a2.float <= float;
            a2.address <= address;

            s3.valid <= a2.valid && a2.store && !kill_2 && redo == REDO_NONE;
            s3.address <= a2.address[17:2];
            s3.mask <= mask_2;
            if (!a2.float) begin
                s3.data <= {2{spread(store_word, a2.size)}};
            end
            else begin
                s3.data <= a2.size == 2'd3 ? store_float : {2{store_float[31:0]}};
            end

            if (system_store.valid) begin
                s4 <= system_store;
            end
            else begin
                s4 <= s3;
                s4.valid <= s3.valid && !kill_3;
                s4.data <= late_3 ? {2{late_spread}} : s3.data;
            end
        end
    end
    always_ff @(posedge clk) begin
        size_3 <= a2.size;
        late_3 <= late_data && !a2.float;
    end

    // Room for every store in flight, one that issues now and one more.
    logic [ENTRY_W:0] used;
    assign used = tail - oldest;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            store_ok <= 1'b0;
        end
        else begin
            store_ok <= 5'(used) + 5'(valid && store) + 5'(a2.valid && a2.store) + 5'(s3.valid) + 5'(s4.valid) < 5'(ENTRIES - 1);
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            empty <= 1'b0;
        end
        else begin
            empty <= used == '0 && !system_store.valid && !s4.valid && !s3.valid && !(a2.valid && a2.store) &&
                !(valid && store);
        end
    end
endmodule
