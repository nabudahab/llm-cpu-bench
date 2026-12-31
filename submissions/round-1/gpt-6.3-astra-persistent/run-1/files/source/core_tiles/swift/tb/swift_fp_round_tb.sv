`timescale 1ns/1ps

// Drive the finite rounder at both precisions. Sweep rounding modes,
// signs, low-bit parity and the discarded fraction around a tie. Check
// carries into normal numbers and overflow to infinity or a finite bound.
// Run: make sim configs/swift.toml BENCH=swift_fp_round_tb.sv
module swift_fp_round_tb;
    logic wide;
    logic sign;
    logic signed [12:0] exponent;
    logic [55:0] magnitude;
    logic tiny;
    logic [2:0] mode;
    logic [63:0] result;
    logic [4:0] flags;
    logic rounds_zero;
    logic rounds_infinite;
    logic implicit_bit;

    swift_fp_round dut (.*);

    task automatic check(input logic [63:0] unsigned_bits, input logic [4:0] status);
        logic [63:0] expected;
        expected = wide ? {sign, unsigned_bits[62:0]} : {32'hffff_ffff, sign, unsigned_bits[30:0]};
        #1;
        if (rounds_zero !== (unsigned_bits == 0) ||
                rounds_infinite !== (wide ? &unsigned_bits[62:52] : &unsigned_bits[30:23]) ||
                implicit_bit !== (wide ? |unsigned_bits[62:52] : |unsigned_bits[30:23])) begin
            $fatal(1, "Feedback classification disagrees with %h", expected);
        end
        if (result !== expected || flags !== status) begin
            $fatal(1, "Mode %0d magnitude %h gave %h/%h expected %h/%h",
                mode, magnitude, result, flags, expected, status);
        end
    endtask

    initial begin
        for (int format = 0; format < 4; format++) begin
            int shift;
            logic [63:0] one;
            logic [63:0] infinity;
            logic [63:0] min_normal;
            wide = format[0];
            sign = format[1];
            shift = wide ? 3 : 32; // magnitude bit carrying one unit in the last place
            one = wide ? 64'h3ff0_0000_0000_0000 : 64'h3f80_0000;
            infinity = wide ? 64'h7ff0_0000_0000_0000 : 64'h7f80_0000;
            min_normal = wide ? 64'h0010_0000_0000_0000 : 64'h0080_0000;
            for (int rm = 0; rm < 5; rm++) begin
                logic outward;
                logic nearest;
                mode = rm[2:0];
                outward = (sign && rm == 2) || (!sign && rm == 3);
                nearest = rm == 0 || rm == 4;
                exponent = 0;
                tiny = 0;
                // Each low nibble represents zero to fifteen eighths.
                for (int step = 0; step < 16; step++) begin
                    int rounded;
                    magnitude = (56'd1 << 55) | (56'(step) << (shift - 3));
                    if (rm == 0 && step % 8 == 4) begin
                        rounded = step < 8 ? 0 : 2;
                    end
                    else begin
                        rounded = (step + (nearest ? 4 : outward ? 7 : 0)) / 8;
                    end
                    check(one + 64'(rounded), 5'(step % 8 != 0));
                end

                exponent = wide ? -13'sd1022 : -13'sd126;
                tiny = 1;
                magnitude = 56'd1 << shift;
                check(1, 0);
                magnitude = 1; // only sticky, below half the least subnormal
                check(64'(outward), 5'b00011); // UF and NX
                magnitude = (56'd1 << 55) - 1'b1;
                tiny = !nearest && !outward;
                check(tiny ? min_normal - 1 : min_normal, tiny ? 5'b00011 : 5'b00001);

                exponent = wide ? 13'sd1024 : 13'sd128;
                magnitude = 56'd1 << 55;
                tiny = 0;
                check((outward || nearest) ? infinity : infinity - 1, 5'b00101); // OF and NX
                exponent = exponent - 1;
                magnitude = '1;
                check((outward || nearest) ? infinity : infinity - 1, (outward || nearest) ? 5'b00101 : 5'b00001);
            end
        end
        $display("PASS swift_fp_round_tb");
        $finish;
    end
endmodule
