`include "tandem_pkg.vh"

// Only a synthesis tool has the device primitives: Verilator can also elaborate
// the synthesis view.
`ifdef SYNTHESIS
`ifndef VERILATOR
`define TANDEM_DEVICE_MULTIPLEXERS
`endif
`endif

// Combinational integer unit for RV32I, Zba, Zbs, Zicond and the single-cycle
// part of Zbb except MIN and MAX, which take their choice from less one stage
// later. less and equal compare a with b for branches, signed when
// compare_signed is set. Tandem places one in E1 and one in E3 of each lane.
module alu (
    input tandem_pkg::alu_control_t control,
    input logic compare_signed,
    input logic [31:0] a,
    input logic [31:0] b,
    output logic [31:0] result,
    output logic less,
    output logic equal
);
    import tandem_pkg::*;

    logic [31:0] sum;
    logic [31:0] scaled;
    always_comb begin
        scaled = a << control.scale;
        sum = scaled + (b ^ {32{control.subtract}}) + 32'(control.subtract);
    end

    // Every shift is a right rotation, by the negated amount for a left shift,
    // whose vacated bits are then replaced by fill. kept[i] marks a bit that
    // comes from the operand. The negation would delay the first step, so that
    // step selects directly by the direction and the two lowest bits of b.
    logic [4:0] amount;
    logic [31:0] rotated_4;
    logic [31:0] rotated_2;
    logic [31:0] rotated;
    logic [31:0] kept;
    (* keep = "true" *) logic [31:0] shifted;
    logic fill;
`ifdef TANDEM_DEVICE_MULTIPLEXERS
    // Synthesis maps the step to two levels of LUTs unless it is told to use the
    // multiplexer beside them. 64'hff00f0f0ccccaaaa makes {I5, I4} select I3 to I0.
    for (genvar i = 0; i < 32; i++) begin : first_step
        logic right;
        logic left;
        LUT6 #(.INIT(64'hff00f0f0ccccaaaa)) right_bit (
            .O(right), .I0(a[i]), .I1(a[(i+1)%32]), .I2(a[(i+2)%32]), .I3(a[(i+3)%32]), .I4(b[0]), .I5(b[1])
        );
        LUT6 #(.INIT(64'hff00f0f0ccccaaaa)) left_bit (
            .O(left), .I0(a[i]), .I1(a[(i+3)%32]), .I2(a[(i+2)%32]), .I3(a[(i+1)%32]), .I4(b[0]), .I5(b[1])
        );
        MUXF7 direction (.O(rotated_4[i]), .I0(right), .I1(left), .S(control.shift_left));
    end
`else
    always_comb begin
        case ({control.shift_left, b[1:0]})
            3'b001, 3'b111: begin
                rotated_4 = {a[0], a[31:1]};
            end

            3'b010, 3'b110: begin
                rotated_4 = {a[1:0], a[31:2]};
            end

            3'b011, 3'b101: begin
                rotated_4 = {a[2:0], a[31:3]};
            end

            default: begin
                rotated_4 = a;
            end
        endcase
    end
`endif
    always_comb begin
        fill = control.shift_arithmetic && a[31];
        amount = control.shift_left ? -b[4:0] : b[4:0];
        case (amount[3:2])
            2'd0: begin
                rotated_2 = rotated_4;
            end

            2'd1: begin
                rotated_2 = {rotated_4[3:0], rotated_4[31:4]};
            end

            2'd2: begin
                rotated_2 = {rotated_4[7:0], rotated_4[31:8]};
            end

            default: begin
                rotated_2 = {rotated_4[11:0], rotated_4[31:12]};
            end
        endcase
        rotated = amount[4] ? {rotated_2[15:0], rotated_2[31:16]} : rotated_2;
        for (int i = 0; i < 32; i++) begin
            kept[i] = control.shift_left ? 5'(i) >= b[4:0] : 5'(31 - i) >= b[4:0];
            shifted[i] = (i == 0 ? control.shift : control.shift_all) && (control.rotate || kept[i] ? rotated[i] : fill);
        end
    end

    logic [31:0] logic_b;
    logic [31:0] logical;
    always_comb begin
        logic_b = (control.single_bit ? 32'b1 << b[4:0] : b) ^ {32{control.invert_b}};
        case (control.logic_op)
            LOGIC_AND: begin
                logical = a & logic_b;
            end

            LOGIC_OR: begin
                logical = a | logic_b;
            end

            LOGIC_XOR: begin
                logical = a ^ logic_b;
            end

            default: begin
                logical = logic_b;
            end
        endcase
    end

    assign less = {a[31] ^ compare_signed, a[30:0]} < {b[31] ^ compare_signed, b[30:0]};
    assign equal = a == b;

    // The zero check is the slowest input of Zicond's result, so it only drives
    // the select take_a.
    logic [31:0] plain; // logical and byte operations, zero for the others
    (* keep = "true" *) logic [31:0] other; // kept, like shifted, so that one LUT joins them with sum
    logic b_zero;
    logic take_a;
    logic set; // SLT and SLTU
    logic misc;
    always_comb begin
        b_zero = b == '0;
        misc = control.select == ALU_MISC;
        take_a = 1'b0;
        set = 1'b0;
        plain = control.select == ALU_LOGIC ? logical : '0;
        case (control.misc)
            MISC_SLT, MISC_SLTU: begin
                set = misc && less;
            end

            MISC_SEXT_B: begin
                if (misc) begin
                    plain = {{24{a[7]}}, a[7:0]};
                end
            end

            MISC_SEXT_H: begin
                if (misc) begin
                    plain = {{16{a[15]}}, a[15:0]};
                end
            end

            MISC_ZEXT_H: begin
                if (misc) begin
                    plain = {16'b0, a[15:0]};
                end
            end

            MISC_REV8: begin
                if (misc) begin
                    plain = {a[7:0], a[15:8], a[23:16], a[31:24]};
                end
            end

            MISC_ORC_B: begin
                if (misc) begin
                    plain = {{8{|a[31:24]}}, {8{|a[23:16]}}, {8{|a[15:8]}}, {8{|a[7:0]}}};
                end
            end

            MISC_CZERO_EQZ: begin
                take_a = misc && !b_zero;
            end

            default: begin
                take_a = misc && b_zero;
            end
        endcase
        other = plain | {31'b0, set};
    end

    assign result = (sum & {32{control.add}}) | shifted | other | (a & {32{take_a}});
endmodule
