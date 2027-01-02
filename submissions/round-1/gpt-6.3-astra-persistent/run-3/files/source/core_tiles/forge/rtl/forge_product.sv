// Accept a 53 x 53 significand multiply on each rising clk edge.
// The second edge delivers total = a*b +/- (c << shift), including
// the sign. The third edge delivers the unsigned product alone.
// The caller pipelines validity alongside the partial products.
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
    logic [34:0] partial[3][4];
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
        assign partial[i][0] = p0;
        assign partial[i][1] = p1;
        assign partial[i][2] = p2;
        assign partial[i][3] = {15'b0, p3};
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

    always_ff @(posedge clk) begin
        product <= sum + (carry << 1);
    end

    // Along one diagonal the factors advance by 18 and 17 bits.
    // The next term starts just beyond the 35 bits of its predecessor.
    // Grouping by column minus row puts all twelve terms on six wires
    // per bit position. Only the total output needs this reduction.
    typedef logic [117:0] wide_t;
    wide_t diagonal[6];
    always_comb begin
        for (int d = 0; d < 6; d++) begin
            diagonal[d] = '0;
        end
        for (int i = 0; i < 3; i++) begin
            for (int j = 0; j < 4; j++) begin
                diagonal[2+j-i] |= wide_t'(partial[i][j]) << (18*i + 17*j);
            end
        end
    end

    // Each column has at most six bits. In each group of three,
    // parity has weight one and majority has weight two. Combining
    // both parities yields one more carry of weight two. Each final
    // bit plane depends on only the six bits of its own column.
    function automatic wide_t majority(input wide_t x, input wide_t y, input wide_t z);
        return (x & y) | ((x | y) & z);
    endfunction

    wide_t parity_low;
    wide_t parity_high;
    wide_t pairs_low;
    wide_t pairs_high;
    wide_t paired_parity;
    wide_t ones;
    wide_t twos;
    wide_t fours;
    assign parity_low = diagonal[0] ^ diagonal[1] ^ diagonal[2];
    assign parity_high = diagonal[3] ^ diagonal[4] ^ diagonal[5];
    assign pairs_low = majority(diagonal[0], diagonal[1], diagonal[2]);
    assign pairs_high = majority(diagonal[3], diagonal[4], diagonal[5]);
    assign paired_parity = parity_low & parity_high;
    assign ones = parity_low ^ parity_high;
    assign twos = pairs_low ^ pairs_high ^ paired_parity;
    assign fours = majority(pairs_low, pairs_high, paired_parity);

    wide_t middle_bits;
    wide_t upper_bits;
    wide_t reduced;
    wide_t transferred;
    assign middle_bits = twos << 1;
    assign upper_bits = fours << 2;
    assign reduced = ones ^ middle_bits ^ upper_bits;
    assign transferred = majority(ones, middle_bits, upper_bits);

    // The largest shift puts bit 52 of C at 115. The two remaining
    // bits cover a carry and the sign of a difference. Feed the
    // two's-complement increment into bit zero below the carries.
    logic [52:0] addend;
    logic [5:0] amount;
    logic negate;
    wide_t aligned;
    assign aligned = (wide_t'(addend) << amount) ^ {118{negate}};

    always_ff @(posedge clk) begin
        addend <= c;
        amount <= shift;
        negate <= subtract;
        total <= reduced + {transferred[116:0], negate} + aligned;
    end
endmodule
