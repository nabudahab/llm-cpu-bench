`include "velocity_float_pkg.vh"

// Radix-four square root and division share three trial subtractors.
// RADIX8 adds four trials for division. Present normalized operands on
// start and wait for done before starting another operation. Each clk
// edge after start produces two or three bits. Keep 26 bits for single
// precision or 55 for double, with the rest jammed into a sticky bit.
// Asynchronous low n_rst aborts the operation.
module velocity_root_divide #(
    parameter bit RADIX8 = 1'b0
) (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic square_root,
    input velocity_float_pkg::control_t op,
    input velocity_float_pkg::exponent_t ax,
    input velocity_float_pkg::exponent_t bx,
    input logic [52:0] a,
    input logic [52:0] b,
    output logic done,
    output velocity_float_pkg::normalized_t result
);
    import velocity_float_pkg::*;
    control_t retained;
    exponent_t exponent;
    logic [4:0] remaining; // digits
    logic root;
    logic [52:0] divisor;
    logic [109:0] radicand;
    logic [56:0] remainder;
    logic [56:0] digits;
    logic octal;
    logic [54:0] aligned;
    logic sticky;
    logic [55:0] triple;
    logic [59:0] partial;
    logic [59:0] trial_one;
    logic [59:0] trial_two;
    logic [59:0] trial_three;
    logic [59:0] subtract_one;
    logic [59:0] subtract_two;
    logic [59:0] subtract_three;
    logic [55:0] five;
    logic [55:0] seven;
    logic [59:0] subtract_four;
    logic [59:0] subtract_five;
    logic [59:0] subtract_six;
    logic [59:0] subtract_seven;
    logic [2:0] digit;
    logic [56:0] residue;
    logic [6:0] fits;
    logic [7:0] choose;

    // Division chooses d to leave 2R - dB (4R - dB for radix eight)
    // in [0,B), then doubles this remainder. The root step takes four
    // radicand bits and subtracts (4q+d)^2 - (4q)^2 = 8qd + d^2.
    // q has at most 54 bits before a trial, and its remainder is <= 2q.
    assign octal = RADIX8 && !root;
    always_comb begin
        partial = {2'd0, remainder, 1'b0};
        if (root) begin
            partial = {1'b0, remainder[54:0], radicand[109:106]};
        end
        else if (octal) begin
            partial = {1'b0, remainder, 2'b0};
        end
    end
    assign trial_one = root ? {3'd0, digits[53:0], 3'd1} : {7'd0, divisor};
    assign trial_two = root ? {2'd0, digits[53:0], 4'd4} : {6'd0, divisor, 1'b0};
    assign trial_three = root ? {1'b0, triple, 3'd1} : {4'd0, triple};
    assign subtract_one = partial - trial_one;
    assign subtract_two = partial - trial_two;
    assign subtract_three = partial - trial_three;
    assign subtract_four = partial - {5'd0, divisor, 2'd0};
    assign subtract_five = partial - {4'd0, five};
    assign subtract_six = partial - {3'd0, triple, 1'b0};
    assign subtract_seven = partial - {4'd0, seven};

    // The trial multiples are strictly increasing for every finite,
    // nonzero divisor. Adjacent sign bits suffice to select the largest
    // subtraction that leaves a nonnegative remainder.
    assign fits[2:0] = {~subtract_three[59], ~subtract_two[59], ~subtract_one[59]};
    assign fits[6:3] = octal ? {~subtract_seven[59], ~subtract_six[59],
        ~subtract_five[59], ~subtract_four[59]} : '0;
    assign choose = {fits, 1'b1} & ~{1'b0, fits};
    assign digit[2] = |choose[7:4];
    assign digit[1] = choose[7] || choose[6] || choose[3] || choose[2];
    assign digit[0] = choose[7] || choose[5] || choose[3] || choose[1];
    assign residue = ({57{choose[0]}} & partial[56:0]) |
        ({57{choose[1]}} & subtract_one[56:0]) | ({57{choose[2]}} & subtract_two[56:0]) |
        ({57{choose[3]}} & subtract_three[56:0]) | ({57{choose[4]}} & subtract_four[56:0]) |
        ({57{choose[5]}} & subtract_five[56:0]) | ({57{choose[6]}} & subtract_six[56:0]) |
        ({57{choose[7]}} & subtract_seven[56:0]);

    // Radix eight produces 57 or 27 bits. Radix four gives 56 or
    // 26. The 13 root steps consume all binary32 radicand bits.
    always_comb begin
        aligned = retained.wide ? digits[55:1] : {digits[25:0], 29'b0};
        sticky = (|remainder) || (retained.wide && digits[0]);
        if (octal) begin
            aligned = retained.wide ? digits[56:2] : {digits[26:1], 29'b0};
            sticky = (|remainder) || digits[0] || (retained.wide && digits[1]);
        end
    end
    assign result = {retained, retained.sign, exponent, aligned, sticky};

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            remaining <= 0;
            done <= 0;
        end
        else begin
            done <= remaining == 1;
            if (start) begin
                remaining <= divide_steps(op.wide, RADIX8 && !square_root);
            end
            else if (remaining != 0) begin
                remaining <= remaining - 1'b1;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (start) begin
            root <= square_root;
            retained <= op;
            divisor <= b;
            digits <= 0;
            if (square_root) begin
                // Double the significand of an odd exponent. Each shift
                // appends zeros, including the final two radicand bits.
                exponent <= $signed(ax) >>> 1;
                radicand <= ax[0] ? {a, 57'd0} : {1'b0, a, 56'd0};
                remainder <= 0;
                triple <= 1;
            end
            else begin
                exponent <= ax - bx - (a < b ? 13'sd1 : 13'sd0);
                remainder <= a < b ? {3'd0, a, 1'b0} : {4'd0, a};
                triple <= {3'd0, b} + {2'd0, b, 1'b0};
                five <= {3'd0, b} + {1'd0, b, 2'b00};
                seven <= {b, 3'd0} - {3'd0, b};
            end
        end
        else if (remaining != 0) begin
            radicand <= {radicand[105:0], 4'b0000};
            digits <= octal ? {digits[53:0], digit} : {1'b0, digits[53:0], digit[1:0]};
            remainder <= root ? residue : {residue[55:0], 1'b0};
            // Maintain T = 3q + 1 separately so the third trial is
            // simply 8T + 1. After appending d, T' = 4T + 3d - 3.
            if (root) begin
                case (digit[1:0])
                    0: begin
                        triple <= {triple[53:0] - 1'b1, 2'b01};
                    end

                    1: begin
                        triple <= {triple[53:0], 2'b00};
                    end

                    2: begin
                        triple <= {triple[53:0], 2'b11};
                    end

                    default: begin
                        triple <= {triple[53:0] + 1'b1, 2'b10};
                    end
                endcase
            end
        end
    end
endmodule
