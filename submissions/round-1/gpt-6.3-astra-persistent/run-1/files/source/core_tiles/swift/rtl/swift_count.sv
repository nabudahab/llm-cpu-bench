// Combinational population or leading/trailing zero count on one register.
// A zero input has 32 leading and 32 trailing zeros.
module swift_count (
    input logic [31:0] data,
    input logic trailing,
    input logic population,
    output logic [5:0] count
);
    logic [31:0] ordered;
    logic [2:0] groups[8];
    logic [3:0] bytes_set[4];
    logic [4:0] halves[2];
    logic [2:0] zeros[4];
    logic [5:0] distance;

    for (genvar i = 0; i < 32; i++) begin : order
        assign ordered[i] = trailing ? data[31-i] : data[i];
    end

    // One four-input sum per nibble, then reduce independent pairs.
    for (genvar i = 0; i < 8; i++) begin : nibbles
        assign groups[i] = 3'(data[4*i]) + 3'(data[4*i+1]) + 3'(data[4*i+2]) + 3'(data[4*i+3]);
    end
    for (genvar i = 0; i < 4; i++) begin : octets
        assign bytes_set[i] = {1'b0, groups[2*i]} + {1'b0, groups[2*i+1]};
        always_comb begin
            zeros[i] = 0;
            for (int j = 0; j < 8; j++) begin
                if (ordered[8*i+j]) begin
                    zeros[i] = 3'(7-j);
                end
            end
        end
    end
    for (genvar i = 0; i < 2; i++) begin : halfwords
        assign halves[i] = {1'b0, bytes_set[2*i]} + {1'b0, bytes_set[2*i+1]};
    end

    // Prefer the most significant nonempty byte after optional reversal.
    always_comb begin
        distance = 32;
        for (int i = 0; i < 4; i++) begin
            if (|ordered[8*i+:8]) begin
                distance = {3'(3-i), zeros[i]};
            end
        end
        count = population ? {1'b0, halves[0]} + {1'b0, halves[1]} : distance;
    end
endmodule
