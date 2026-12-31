`include "tandem_pkg.vh"

// Extracts a load's value from the 64-bit memory word and the store buffer.
// forward_hit selects bytes of forward_data, which is zero in every other
// byte, over memory_data. lanes comes from load_lanes; its one-hot selects let
// memory_data reach value through two gates.
//
// value is final for every load but a signed byte. Its extension, in extended,
// takes one more gate; extended equals value for all other loads.
module tandem_load_align import tandem_pkg::*; (
    input load_lanes_t lanes,
    input logic [63:0] memory_data,
    input logic [63:0] forward_data,
    input logic [7:0] forward_hit,
    output logic [31:0] value,
    output logic [31:0] extended,
    output logic [31:0] high  // upper half of a 64-bit load; ones otherwise
);
    function automatic logic [31:0] gather(input logic [63:0] data);
        logic [31:0] result;
        logic sign;
        result = '0;
        sign = 1'b0;
        for (int b = 0; b < 8; b++) begin
            result[7:0] = result[7:0] | (data[8*b +: 8] & {8{lanes.byte0[b]}});
        end
        for (int h = 0; h < 4; h++) begin
            result[15:8] = result[15:8] | (data[16*h + 8 +: 8] & {8{lanes.byte1[h]}});
            sign = sign | (data[16*h + 15] & lanes.sign[h]);
        end
        for (int w = 0; w < 2; w++) begin
            result[31:16] = result[31:16] | (data[32*w + 16 +: 16] & {16{lanes.upper[w]}});
        end
        result[31:16] = result[31:16] | {16{sign}};
        return result;
    endfunction

    // The source of each result byte, seen as data whose bits all say "forwarded".
    logic [63:0] hit_mask;
    logic [31:0] forwarded;
    always_comb begin
        for (int b = 0; b < 8; b++) begin
            hit_mask[8*b +: 8] = {8{forward_hit[b]}};
        end
    end
    assign forwarded = gather(hit_mask);
    assign value = gather(forward_data) | (gather(memory_data) & ~forwarded);
    assign extended = value | {{24{lanes.signed_byte && value[7]}}, 8'b0};
    always_comb begin
        for (int i = 0; i < 32; i++) begin
            high[i] = !lanes.double || forward_data[32 + i] || (!forward_hit[4 + i / 8] && memory_data[32 + i]);
        end
    end
endmodule
