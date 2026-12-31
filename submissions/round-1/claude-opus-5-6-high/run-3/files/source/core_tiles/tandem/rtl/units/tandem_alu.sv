`include "tandem_pkg.vh"

// Combinational integer ALU for the base operations, Zba, Zbs, Zicond and the
// parts of Zbb that are not counts.
//
// min/max and czero (RES_SELECT) take two stages: the first ALU decides with
// pick, and the ALU of the next stage, which has SELECT set and the same
// operands, receives that decision as picked and forms the result.
module tandem_alu import tandem_pkg::*; #(
    parameter bit SELECT = 0
) (
    input alu_control_t control,
    input logic [31:0] a,
    input logic [31:0] b,
    input logic [1:0] picked,
    output logic [1:0] pick, // [0]: the result keeps a, [1]: it keeps b
    output logic [31:0] result
);
    logic [31:0] shifted_a;
    logic [31:0] sum;
    always_comb begin
        case (control.pre_shift)
            2'd1: begin
                shifted_a = {a[30:0], 1'b0};
            end

            2'd2: begin
                shifted_a = {a[29:0], 2'b0};
            end

            2'd3: begin
                shifted_a = {a[28:0], 3'b0};
            end

            default: begin
                shifted_a = a;
            end
        endcase
    end
    assign sum = shifted_a + (b ^ {32{control.subtract}}) + 32'(control.subtract);

    logic [31:0] logic_b;
    logic [31:0] logic_result;
    always_comb begin
        logic_b = control.one_hot_b ? 32'd1 << b[4:0] : b;
        logic_b = logic_b ^ {32{control.invert_b}};
        case (control.sub_op[1:0])
            2'd0: begin
                logic_result = a & logic_b;
            end

            2'd1: begin
                logic_result = a | logic_b;
            end

            2'd2: begin
                logic_result = a ^ logic_b;
            end

            default: begin
                logic_result = logic_b;
            end
        endcase
    end

    // A left shift rotates right by 32 - amount; the mask then clears or sign
    // fills the bits that a rotation brings around.
    logic [4:0] rotation;
    logic [31:0] rotated;
    logic [31:0] keep;
    logic fill;
    logic [31:0] shift_result;
    assign rotation = control.left ? -b[4:0] : b[4:0];
    assign fill = control.arithmetic && a[31];
    always_comb begin
        logic [31:0] first;
        logic [31:0] second;
        first = 32'({a, a} >> {rotation[1:0]});
        second = 32'({first, first} >> {rotation[3:2], 2'b00});
        rotated = rotation[4] ? {second[15:0], second[31:16]} : second;
        for (int i = 0; i < 32; i++) begin
            if (control.rotate) begin
                keep[i] = 1'b1;
            end
            else if (control.single_bit) begin
                keep[i] = i == 0;
            end
            else if (control.left) begin
                keep[i] = 5'(i) >= b[4:0];
            end
            else begin
                keep[i] = 5'(31 - i) >= b[4:0];
            end
        end
        shift_result = (rotated & keep) | ({32{fill}} & ~keep);
    end

    logic less;
    logic b_zero;
    assign less = control.is_unsigned ? a < b : $signed(a) < $signed(b);
    assign b_zero = b == '0;
    always_comb begin
        if (control.sub_op[1]) begin
            pick = {1'b0, b_zero == control.sub_op[0]};
        end
        else begin
            pick = less == control.sub_op[0] ? 2'b10 : 2'b01;
        end
    end

    logic [31:0] extend_result;
    always_comb begin
        case (control.sub_op)
            3'd0: begin // sext.b
                extend_result = {{24{a[7]}}, a[7:0]};
            end

            3'd1: begin // sext.h
                extend_result = {{16{a[15]}}, a[15:0]};
            end

            3'd2: begin // zext.h
                extend_result = {16'b0, a[15:0]};
            end

            3'd3: begin // rev8
                extend_result = {a[7:0], a[15:8], a[23:16], a[31:24]};
            end

            default: begin // orc.b
                extend_result = {{8{|a[31:24]}}, {8{|a[23:16]}}, {8{|a[15:8]}}, {8{|a[7:0]}}};
            end
        endcase
    end

    logic [31:0] short_result; // everything but the adder and the shifter
    always_comb begin
        case (control.result)
            RES_LOGIC: begin
                short_result = logic_result;
            end

            RES_COMPARE: begin
                short_result = {31'b0, less};
            end

            RES_SELECT: begin
                short_result = SELECT ? (a & {32{picked[0]}}) | (b & {32{picked[1]}}) : '0;
            end

            default: begin
                short_result = extend_result;
            end
        endcase
        case (control.result)
            RES_ADD: begin
                result = sum;
            end

            RES_SHIFT: begin
                result = shift_result;
            end

            default: begin
                result = short_result;
            end
        endcase
    end
endmodule
