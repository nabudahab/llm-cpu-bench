// Divide magnitudes with sign correction. RADIX8 chooses three quotient
// bits per iteration. Otherwise two bits share three trial subtractors.
// Hold request, op, a and b through the rising clk edge with ready.
// funct3[1:0] selects signed or unsigned quotient or remainder.
// Asynchronous low n_rst cancels a run.
module velocity_divider #(
    parameter bit RADIX8 = 1'b1
) (
    input logic clk,
    input logic n_rst,
    input logic request,
    input logic [1:0] op,
    input logic [31:0] a,
    input logic [31:0] b,
    output logic ready,
    output logic [31:0] value
);
    logic prepared;
    localparam int RADIX = RADIX8 ? 8 : 4;
    logic [4:0] remaining; // up to sixteen base-four digits
    logic [31:0] dividend;
    logic [31:0] magnitude_b;
    logic [31:0] previous;
    logic [31:0] divisor;
    logic [32:0] quotient;
    logic [31:0] remainder;
    logic [34:0] partial;
    logic [34:0] multiple[1:7];
    logic [34:0] triple;
    logic [35:0] trial[RADIX];
    logic [RADIX:0] fits;
    logic [2:0] digit;
    logic [31:0] residue;
    logic [31:0] magnitude;
    logic negate;
    logic signed_a;
    logic signed_b;

    assign signed_a = !op[0] && a[31];
    assign signed_b = !op[0] && b[31];
    always_ff @(posedge clk) begin
        dividend <= signed_a ? -a : a;
        magnitude_b <= signed_b ? -b : b;
    end
    assign magnitude = op[1] ? remainder : quotient[31:0];
    assign value = negate ? -magnitude : magnitude;

    // Bringing down one digit bounds the partial dividend below
    // RADIX times the divisor. The last successful subtraction
    // picks a single quotient digit and remainder.
    assign partial = RADIX8 ? {remainder, quotient[32:30]} : {1'b0, remainder, quotient[31:30]};
    assign trial[0] = {1'b0, partial};
    assign fits[0] = 1'b1;
    assign fits[RADIX] = 1'b0;
    for (genvar i = 1; i < RADIX; i++) begin : subtract
        assign trial[i] = {1'b0, partial} - {1'b0, multiple[i]};
        assign fits[i] = !trial[i][35];
    end
    always_comb begin
        digit = 0;
        residue = 0;
        for (int i = 0; i < RADIX; i++) begin
            if (fits[i] && !fits[i+1]) begin
                digit |= i[2:0];
                residue |= trial[i][31:0];
            end
        end
    end

    // Prepare odd multiples once. The even trials share their shifts.
    always_ff @(posedge clk) begin
        if (prepared) begin
            previous <= dividend;
            triple <= {3'b0, magnitude_b} + {2'b0, magnitude_b, 1'b0};
            multiple[5] <= {3'b0, magnitude_b} + {1'b0, magnitude_b, 2'b0};
            multiple[7] <= {magnitude_b, 3'b0} - {3'b0, magnitude_b};
        end
    end
    assign multiple[1] = {3'b0, divisor};
    assign multiple[2] = {2'b0, divisor, 1'b0};
    assign multiple[3] = triple;
    assign multiple[4] = {1'b0, divisor, 2'b0};
    assign multiple[6] = triple << 1;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            prepared <= 1'b0;
            remaining <= 0;
            ready <= 0;
            divisor <= 0;
            quotient <= 0;
            remainder <= 0;
            negate <= 0;
        end
        else if (ready) begin
            ready <= 0;
        end
        else if (remaining != 0) begin
            quotient <= RADIX8 ? {quotient[29:0], digit} : {1'b0, quotient[29:0], digit[1:0]};
            remainder <= residue;
            remaining <= remaining - 1'b1;
            ready <= remaining == 1;
        end
        else if (request && !prepared) begin
            prepared <= 1'b1;
        end
        else if (prepared) begin
            prepared <= 1'b0;
            divisor <= magnitude_b;
            negate <= op[1] ? signed_a : (signed_a != signed_b);
            if (magnitude_b == 0) begin
                quotient <= '1;
                remainder <= a;
                negate <= 0;
                ready <= 1;
            end
            else if (dividend == previous && magnitude_b == divisor) begin
                // Both magnitudes survive a read. DIV and REM can share
                // the work even when the signs of their inputs differ.
                ready <= 1;
            end
            else if (magnitude_b == 1) begin
                quotient <= {1'b0, dividend};
                remainder <= 0;
                ready <= 1;
            end
            else if (dividend < magnitude_b) begin
                quotient <= 0;
                remainder <= dividend;
                ready <= 1;
            end
            else if (!RADIX8) begin
                // A worker uses byte boundaries to skip the leading
                // zero digits. Keep the next digit in bits 31 and 30.
                if ((dividend >> 8) < magnitude_b) begin
                    quotient <= {1'b0, dividend[7:0], 24'd0};
                    remainder <= dividend >> 8;
                    remaining <= 4;
                end
                else if ((dividend >> 16) < magnitude_b) begin
                    quotient <= {1'b0, dividend[15:0], 16'd0};
                    remainder <= dividend >> 16;
                    remaining <= 8;
                end
                else begin
                    quotient <= {1'b0, dividend};
                    remainder <= 0;
                    remaining <= 16;
                end
            end
            else begin
                // A high prefix below the divisor is the remainder after
                // skipping its zero quotient digits. Keep an integral
                // number of three-bit groups left-aligned for iteration.
                if ((dividend >> 3) < magnitude_b) begin
                    quotient <= {dividend[2:0], 30'd0};
                    remainder <= dividend >> 3;
                    remaining <= 1;
                end
                else if ((dividend >> 9) < magnitude_b) begin
                    quotient <= {dividend[8:0], 24'd0};
                    remainder <= dividend >> 9;
                    remaining <= 3;
                end
                else if ((dividend >> 15) < magnitude_b) begin
                    quotient <= {dividend[14:0], 18'd0};
                    remainder <= dividend >> 15;
                    remaining <= 5;
                end
                else if ((dividend >> 21) < magnitude_b) begin
                    quotient <= {dividend[20:0], 12'd0};
                    remainder <= dividend >> 21;
                    remaining <= 7;
                end
                else if ((dividend >> 27) < magnitude_b) begin
                    quotient <= {dividend[26:0], 6'd0};
                    remainder <= dividend >> 27;
                    remaining <= 9;
                end
                else begin
                    quotient <= {1'b0, dividend};
                    remainder <= 0;
                    remaining <= 11;
                end
            end
        end
    end
endmodule
