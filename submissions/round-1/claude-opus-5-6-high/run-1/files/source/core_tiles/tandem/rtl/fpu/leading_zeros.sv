// Combinational count of the zeros above the highest set bit. An all-zero
// value counts WIDTH, or WIDTH - 1 when WIDTH is a power of two.
module leading_zeros #(
    parameter int WIDTH = 54,
    localparam int COUNT_W = $clog2(WIDTH)
) (
    input logic [WIDTH-1:0] value,
    output logic [COUNT_W-1:0] count
);
    localparam int FULL = 2**COUNT_W;

    // Each level halves the span: any[l][i] covers 2**l bits from the top, and
    // zeros[l][i] counts the leading zeros inside that span.
    logic [FULL-1:0] any [0:COUNT_W];
    logic [COUNT_W-1:0] zeros [0:COUNT_W][0:FULL-1];

    always_comb begin
        any[0] = {value, {(FULL-WIDTH){1'b1}}};
        for (int i = 0; i < FULL; i++) begin
            zeros[0][i] = '0;
        end
        for (int l = 1; l <= COUNT_W; l++) begin
            any[l] = '0;
            for (int i = 0; i < FULL; i++) begin
                zeros[l][i] = '0;
            end
            for (int i = 0; i < (FULL >> l); i++) begin
                any[l][i] = any[l-1][2*i+1] || any[l-1][2*i];
                zeros[l][i] = any[l-1][2*i+1] ? zeros[l-1][2*i+1] : zeros[l-1][2*i];
                zeros[l][i][l-1] = !any[l-1][2*i+1];
            end
        end
        count = zeros[COUNT_W][0];
    end
endmodule
