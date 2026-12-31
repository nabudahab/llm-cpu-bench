// Counts zeros above the highest set bit of value; WIDTH when value is zero.
module leading_zeros #(
    parameter int WIDTH = 32,
    localparam int COUNT_W = $clog2(WIDTH + 1)
) (
    input logic [WIDTH-1:0] value,
    output logic [COUNT_W-1:0] count
);
    // Each level merges four groups of the level below, so the depth is logarithmic.
    localparam int LEVELS = ($clog2(WIDTH) + 1) / 2;
    localparam int SPAN = 1 << (2 * LEVELS);
    logic [LEVELS:0][SPAN-1:0] nonzero;             // [level][group], group 0 on top
    logic [LEVELS:0][SPAN-1:0][2*LEVELS-1:0] zeros; // zeros above the first set bit of the group
    always_comb begin
        nonzero = '0;
        zeros = '0;
        for (int i = 0; i < WIDTH; i++) begin
            nonzero[0][i] = value[WIDTH-1-i];
        end
        for (int level = 0; level < LEVELS; level++) begin
            for (int group = 0; group < (SPAN >> (2 * level + 2)); group++) begin
                logic [3:0] part;
                logic [1:0] first;
                part = nonzero[level][4*group +: 4];
                first = part[0] ? 2'd0 : part[1] ? 2'd1 : part[2] ? 2'd2 : 2'd3;
                nonzero[level+1][group] = |part;
                zeros[level+1][group] = zeros[level][4 * group + 32'(first)] |
                    ((2 * LEVELS)'(first) << (2 * level));
            end
        end
        count = nonzero[LEVELS][0] ? COUNT_W'(zeros[LEVELS][0]) : COUNT_W'(WIDTH);
    end
endmodule
