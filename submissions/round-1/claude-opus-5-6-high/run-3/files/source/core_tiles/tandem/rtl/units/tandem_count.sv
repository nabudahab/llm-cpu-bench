// Combinational clz (operation 0), ctz (1) and cpop (2).
module tandem_count (
    input logic [1:0] operation,
    input logic [31:0] a,
    output logic [5:0] result
);
    logic [31:0] reversed;
    logic [5:0] zeros;
    logic [5:0] ones;
    logic [1:0] pairs [16];
    logic [2:0] nibbles [8];
    logic [3:0] bytes [4];
    always_comb begin
        for (int i = 0; i < 32; i++) begin
            reversed[i] = operation[0] ? a[31-i] : a[i];
        end
        zeros = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (reversed[i]) begin
                zeros = 6'(31 - i);
            end
        end
        for (int i = 0; i < 16; i++) begin
            pairs[i] = 2'(a[2*i]) + 2'(a[2*i+1]);
        end
        for (int i = 0; i < 8; i++) begin
            nibbles[i] = 3'(pairs[2*i]) + 3'(pairs[2*i+1]);
        end
        for (int i = 0; i < 4; i++) begin
            bytes[i] = 4'(nibbles[2*i]) + 4'(nibbles[2*i+1]);
        end
        ones = 6'(bytes[0]) + 6'(bytes[1]) + 6'(bytes[2]) + 6'(bytes[3]);
        result = operation[1] ? ones : zeros;
    end
endmodule
