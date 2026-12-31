// Both Velocity divider radices with signed and unsigned operands.
// Compare DIV, DIVU, REM and REMU with wider arithmetic, including zero
// divisors, signed overflow and leading zero quotient digits.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_divider_tb
module velocity_divider_tb;
    // Prefix comparisons span both digit sizes and the byte boundaries.
    localparam logic [31:0] CASES[18] = '{
        0, 1, 2, 3, 4, 255, 256, 65535, 65536, 32'h00ff_ffff, 32'h0100_0000,
        32'h3fff_ffff, 32'h4000_0000, 32'h7fff_ffff, 32'h8000_0000, 32'h8000_0001,
        32'hffff_fffe, 32'hffff_ffff
    };

    logic clk = 0;
    logic n_rst = 0;
    logic [1:0] request = 0;
    logic [1:0] op;
    logic [31:0] a;
    logic [31:0] b;
    logic [1:0] ready;
    logic [31:0] value[2];

    // Trial 0 brings down two bits at once. Trial 1 brings down three.
    for (genvar i = 0; i < 2; i++) begin : trials
        velocity_divider #(.RADIX8(i != 0)) dut (
            .clk(clk), .n_rst(n_rst), .request(request[i]), .op(op),
            .a(a), .b(b), .ready(ready[i]), .value(value[i])
        );
    end

    always #5 begin
        clk = !clk;
    end

    task automatic check(input logic [31:0] left, input logic [31:0] right);
        logic signed [63:0] x;
        logic signed [63:0] y;
        logic [31:0] expected;
        logic [1:0] finished;
        for (int i = 0; i < 4; i++) begin
            a = left;
            b = right;
            op = i[1:0];
            x = {{32{!op[0] && a[31]}}, a};
            y = {{32{!op[0] && b[31]}}, b};
            if (b == 0) begin
                expected = op[1] ? a : '1;
            end
            else if (op[1]) begin
                expected = 32'(x % y);
            end
            else begin
                expected = 32'(x / y);
            end
            request = '1;
            do begin
                @(posedge clk);
                finished = request & ready;
                for (int j = 0; j < 2; j++) begin
                    if (finished[j] && value[j] !== expected) begin
                        $fatal(1, "Divide trial %0d op %b %08x %08x expected %08x got %08x",
                            j, op, a, b, expected, value[j]);
                    end
                end
                @(negedge clk);
                request &= ~finished;
            end while (|request);
        end
    endtask

    initial begin
        repeat (2000000) begin
            @(posedge clk);
        end
        $fatal(1, "Divider progress timeout");
    end

    initial begin
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        foreach (CASES[i]) begin
            foreach (CASES[j]) begin
                check(CASES[i], CASES[j]);
            end
        end
        repeat (10000) begin
            check($urandom, $urandom);
            check($urandom, $urandom_range(0, 65535));
        end
        $display("PASS velocity_divider_tb");
        $finish;
    end
endmodule
