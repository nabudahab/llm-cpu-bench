// Radix-8 divide or square root of normalized significands in [1, 2).
// Scale an odd-exponent radicand by two. Pulse start for one rising clk
// edge and wait for done. Result bit 55 has weight one. Sticky includes
// the residual beyond the generated bits. Asynchronous n_rst aborts work.
module forge_fraction (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic square_root,
    input logic odd,
    input logic single_precision,
    input logic [52:0] a,
    input logic [52:0] b,
    output logic done,
    output logic [55:0] result,
    output logic sticky
);
    logic running;
    logic root;
    logic single_op;
    logic [4:0] left;
    logic [113:0] radicand;
    logic [52:0] denominator;
    logic [56:0] digits;
    logic [57:0] residue;
    logic [61:0] dividend;
    logic [61:0] factor;
    logic [61:0] trial[8];
    logic [8:0] fits;
    logic [7:0] selected;
    logic [57:0] difference;
    logic [2:0] digit;

    // Each root step takes six radicand bits. Extending q with digit k
    // costs (8q+k)^2 - (8q)^2 = 16q*k + k^2. Before the last step q
    // has at most 54 bits and the residue is at most 2q. Bit 61 above
    // the 55+6 dividend bits captures the borrow.
    // Division starts at 4a/b. Doubling each remainder supplies the
    // factor of eight for subsequent digits.
    assign dividend = root ? {1'b0, residue[54:0], radicand[113:108]} : {5'b0, residue[54:0], 2'b0};
    assign factor = root ? {4'b0, digits[53:0], 4'b0} : 62'(denominator);

    // Put k^2 in the low zeros of a shifted term so each trial
    // needs at most three adder inputs. Use 8 - 1 for the last digit.
    assign trial[0] = dividend;
    assign trial[1] = dividend - (factor | 62'(root));
    assign trial[2] = dividend - ((factor << 1) | (root ? 62'd4 : '0));
    assign trial[3] = dividend - (factor << 1) - (factor | (root ? 62'd9 : '0));
    assign trial[4] = dividend - ((factor << 2) | (root ? 62'd16 : '0));
    assign trial[5] = dividend - ((factor << 2) | (root ? 62'd25 : '0)) - factor;
    assign trial[6] = dividend - ((factor << 2) | (root ? 62'd36 : '0)) - (factor << 1);
    assign trial[7] = dividend - ((factor << 3) | (root ? 62'd49 : '0)) + factor;

    // Only the largest nonnegative trial contributes to the next step.
    assign fits[8] = 1'b0;
    for (genvar i = 0; i < 8; i++) begin : compare
        assign fits[i] = !trial[i][61];
        assign selected[i] = fits[i] && !fits[i+1];
    end

    always_comb begin
        digit = '0;
        difference = '0;
        for (int i = 0; i < 8; i++) begin
            digit |= {3{selected[i]}} & 3'(i);
            difference |= {58{selected[i]}} & trial[i][57:0];
        end
    end

    // The single-precision result uses all 27 generated bits. For
    // double precision jam bit 57 of the expansion into sticky.
    assign result = single_op ? {digits[26:0], 29'b0} : digits[56:1];
    assign sticky = |residue || (!single_op && digits[0]);

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            running <= 1'b0;
            done <= 1'b0;
        end
        else begin
            done <= running && left == 1;
            if (start) begin
                running <= 1'b1;
            end
            else if (left == 1) begin
                running <= 1'b0;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (start) begin
            root <= square_root;
            single_op <= single_precision;
            // Nine and nineteen digits yield 27 and 57 bits. A quotient
            // below one needs a left shift before rounding.
            left <= single_precision ? 5'd9 : 5'd19;
            denominator <= b;
            digits <= '0;
            residue <= square_root ? '0 : 58'(a);
            radicand <= odd ? {a, 61'b0} : {1'b0, a, 60'b0};
        end
        else if (running) begin
            left <= left - 1'b1;
            radicand <= radicand << 6;
            digits <= {digits[53:0], digit};
            residue <= root ? difference : difference << 1;
        end
    end
endmodule
