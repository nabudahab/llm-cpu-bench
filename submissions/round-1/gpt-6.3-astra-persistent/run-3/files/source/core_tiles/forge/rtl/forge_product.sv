// Unsigned 53 x 53 significand product with three register stages on clk.
// The signed total output on the same edge adds or subtracts c << shift
// exactly. The caller pipelines validity alongside the partial products.
// The 17-bit slices leave the signed DSP input's high bit clear.
module forge_product (
    input logic clk,
    input logic [52:0] a,
    input logic [52:0] b,
    input logic [52:0] c,
    input logic [5:0] shift,
    input logic subtract,
    output logic [105:0] product,
    output logic [117:0] total
);
    logic [53:0] padded;
    logic [70:0] rows[3];
    assign padded = {1'b0, a};

    for (genvar i = 0; i < 3; i++) begin : row
        logic [17:0] factor;
        logic [34:0] p0;
        logic [34:0] p1;
        logic [34:0] p2;
        logic [19:0] p3;
        logic [70:0] even_terms;
        logic [70:0] odd_terms;
        logic [70:0] overlap;

        assign factor = padded[18*i +: 18];
        // Adjacent terms are 17 places apart. Interleave the low
        // 34 bits of each pair and add the two overlapping bits
        // at their original weights on the same edge.
        assign even_terms = {2'b0, p2, p0[33:0]};
        assign odd_terms = {p3, p1[33:0], 17'b0};
        assign overlap = {19'b0, p1[34], 16'b0, p0[34], 34'b0};
        always_ff @(posedge clk) begin
            p0 <= factor * b[16:0];
            p1 <= factor * b[33:17];
            p2 <= factor * b[50:34];
            p3 <= factor * b[52:51];
            rows[i] <= even_terms + odd_terms + overlap;
        end
    end

    // Compress three rows to two before propagating the carries.
    logic [105:0] left;
    logic [105:0] middle;
    logic [105:0] right;
    logic [105:0] sum;
    logic [105:0] carry;
    assign left = 106'(rows[0]);
    assign middle = {17'b0, rows[1], 18'b0};
    assign right = {rows[2][69:0], 36'b0};
    assign sum = left ^ middle ^ right;
    assign carry = (left & middle) | ((left | middle) & right);
    // C can reach bit 115 after the largest shift. Reserve one
    // more bit for a carry and one for the sign of a difference.
    logic [52:0] addend;
    logic [5:0] amount;
    logic negate;
    logic [117:0] aligned;
    logic subtracting;
    always_ff @(posedge clk) begin
        addend <= c;
        amount <= shift;
        negate <= subtract;
        aligned <= (118'(addend) << amount) ^ {118{negate}};
        subtracting <= negate;
    end

    // The carry vector starts in column one. Column zero supplies
    // the increment in the two's complement of C on subtraction.
    always_ff @(posedge clk) begin
        product <= sum + (carry << 1);
        total <= 118'(sum) + 118'({carry, subtracting}) + aligned;
    end
endmodule
