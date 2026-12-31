`include "forge_fp_pkg.vh"

// Convert an unpacked binary32 or binary64 operand to a signed or
// unsigned word. Present the resolved rounding mode with the operand.
// Sample result and {NV,DZ,OF,UF,NX} two rising clk edges later.
// The caller tracks validity and discards any in-flight result on reset.
module forge_word (
    input logic clk,
    input forge_fp_pkg::number_t operand,
    input logic unsigned_word,
    input logic [2:0] mode,
    output logic [31:0] result,
    output logic [4:0] flags
);
    // Put weight 2^31 at bit 32 and reserve bit zero for the guard.
    // In the range -1..31 the low six bits of 31 - exponent equal
    // {exponent[5], ~exponent[4:0]}. Smaller magnitudes are below
    // half a unit. Larger ones overflow even an unsigned word.
    logic [5:0] distance;
    logic [32:0] aligned;
    logic [32:0] mask;
    logic tiny;
    assign distance = {operand.exponent[5], ~operand.exponent[4:0]};
    assign aligned = operand.fraction[52:20] >> distance;
    assign mask = ~(33'h1ffffffff << distance);
    assign tiny = operand.exponent < -1;

    logic [31:0] magnitude;
    logic guard;
    logic rest;
    logic negative;
    logic invalid_input;
    logic unsigned_result;
    logic [2:0] rounding;
    always_ff @(posedge clk) begin
        magnitude <= tiny ? '0 : aligned[32:1];
        guard <= !tiny && aligned[0];
        rest <= tiny ? !operand.zero : |operand.fraction[19:0] || |(operand.fraction[52:20] & mask);
        negative <= operand.sign_bit && !operand.nan;
        invalid_input <= operand.nan || operand.infinite || operand.exponent > 31;
        unsigned_result <= unsigned_word;
        rounding <= mode;
    end

    logic increment;
    logic inexact;
    logic out_of_range;
    logic invalid;
    logic [31:0] limit;
    logic [31:0] rounded;
    assign inexact = guard || rest;
    always_comb begin
        case (rounding)
            3'd0: begin // nearest, ties to even
                increment = guard && (magnitude[0] || rest);
            end

            3'd2: begin // toward minus infinity
                increment = negative && inexact;
            end

            3'd3: begin // toward plus infinity
                increment = !negative && inexact;
            end

            3'd4: begin // nearest, ties away from zero
                increment = guard;
            end

            default: begin // toward zero
                increment = 1'b0;
            end
        endcase
    end

    // Test the post-rounding bounds in parallel with the adder. A
    // negative input rounding to zero is valid for both destinations.
    // For a negative integer -(magnitude + increment) is the complement
    // of magnitude plus the complement of the single increment bit.
    always_comb begin
        if (unsigned_result) begin
            limit = {32{!negative}};
            out_of_range = negative ? (|magnitude || increment) : (&magnitude && increment);
        end
        else begin
            limit = {negative, {31{!negative}}};
            if (negative) begin
                out_of_range = magnitude[31] && (|magnitude[30:0] || increment);
            end
            else begin
                out_of_range = magnitude[31] || (&magnitude[30:0] && increment);
            end
        end
    end
    assign invalid = invalid_input || out_of_range;
    assign rounded = (magnitude ^ {32{negative}}) + {31'b0, negative ^ increment};
    always_ff @(posedge clk) begin
        result <= invalid ? limit : rounded;
        flags <= {invalid, 3'b0, !invalid && inexact};
    end
endmodule
