`include "core_uarch_pkg.vh"

// Combinational integer ALU. equal and less compare a with b for branches; less
// follows op.is_unsigned. quick settles earlier than result and equals it after sums,
// extensions and the logic operations that take b as it is.
module alu (
    input core_uarch_pkg::alu_op_t op,
    input logic [31:0] a,
    input logic [31:0] b,
    output logic [31:0] result,
    output logic [31:0] quick,
    output logic equal,
    output logic less
);
    import core_uarch_pkg::*;

    // How the operations other than sums, extensions and plain logic form a result bit.
    typedef enum logic [2:0] {
        TAKE_SHIFT,
        TAKE_A,
        TAKE_B,
        TAKE_ZERO,
        SET_BIT,        // these three change the bit of a that shifted marks
        CLEAR_BIT,
        INVERT_BIT
    } slow_t;

    logic [31:0] shifted_a;
    logic [31:0] sum;
    logic [31:0] quick_b;
    logic [31:0] quick_logic;
    logic [31:0] extend_result;
    logic is_quick;
    logic shift_left;
    logic rotate;
    logic marks_bit;
    logic fill;
    logic [62:0] funnel;
    logic [4:0] funnel_amount;
    logic [31:0] shifted;
    slow_t slow_kind;
    logic [31:0] slow_result;

    // ALU_ADD: fn[1:0] is the left shift of a for sh1add..sh3add.
    always_comb begin
        case (op.fn[1:0])
            2'd0: begin
                shifted_a = a;
            end

            2'd1: begin
                shifted_a = {a[30:0], 1'b0};
            end

            2'd2: begin
                shifted_a = {a[29:0], 2'b0};
            end

            default: begin
                shifted_a = {a[28:0], 3'b0};
            end
        endcase
    end
    assign sum = shifted_a + (b ^ {32{op.sub}}) + 32'(op.sub);

    assign equal = a == b;
    assign less = {a[31] ^ !op.is_unsigned, a[30:0]} < {b[31] ^ !op.is_unsigned, b[30:0]};

    // ALU_LOGIC: fn[1:0] selects xor, or, and, or the minimum or maximum. For the first
    // three fn[2] replaces b by 1 << b[4:0], and for the last it selects the maximum.
    assign quick_b = b ^ {32{op.sub}};
    always_comb begin
        case (op.fn[1:0])
            2'd0: begin
                quick_logic = a ^ quick_b;
            end

            2'd1: begin
                quick_logic = a | quick_b;
            end

            default: begin
                quick_logic = a & quick_b;
            end
        endcase
    end

    // ALU_SHIFT: fn[0] left, fn[1] rotate, fn[2] arithmetic, or bext when
    // fn[2:1] is 2'b11. A left shift by s is a right shift of {a, 31'b0} by 31 - s. The
    // bit operations of ALU_LOGIC shift a one to the left.
    always_comb begin
        marks_bit = op.group == ALU_LOGIC;
        shift_left = op.fn[0] || marks_bit;
        rotate = op.fn[2:1] == 2'b01 && !marks_bit;
        fill = op.fn[2] && a[31];
        if (marks_bit) begin
            funnel = {31'b0, 1'b1, 31'b0};
        end
        else if (shift_left) begin
            funnel = {a, a[31:1] & {31{rotate}}};
        end
        else begin
            funnel = {rotate ? a[30:0] : {31{fill}}, a};
        end
        funnel_amount = b[4:0] ^ {5{shift_left}};
        shifted = 32'(funnel >> funnel_amount);
    end

    always_comb begin
        case (op.group)
            ALU_SHIFT: begin
                slow_kind = op.fn[2:1] == 2'b11 ? TAKE_ZERO : TAKE_SHIFT;
            end

            ALU_LOGIC: begin
                case (op.fn[1:0])
                    2'd0: begin
                        slow_kind = INVERT_BIT;
                    end

                    2'd1: begin
                        slow_kind = SET_BIT;
                    end

                    2'd2: begin
                        slow_kind = CLEAR_BIT;
                    end

                    default: begin
                        slow_kind = (less ^ op.fn[2]) ? TAKE_A : TAKE_B;
                    end
                endcase
            end

            default: begin
                slow_kind = TAKE_ZERO;
            end
        endcase
        case (slow_kind)
            TAKE_SHIFT: begin
                slow_result = shifted;
            end

            TAKE_A: begin
                slow_result = a;
            end

            TAKE_B: begin
                slow_result = b;
            end

            SET_BIT: begin
                slow_result = a | shifted;
            end

            CLEAR_BIT: begin
                slow_result = a & ~shifted;
            end

            INVERT_BIT: begin
                slow_result = a ^ shifted;
            end

            default: begin
                slow_result = '0;
            end
        endcase
        // slt and bext give one bit.
        if (slow_kind == TAKE_ZERO) begin
            slow_result[0] = op.group == ALU_SHIFT ? shifted[0] : less;
        end
    end

    // ALU_OTHER without is_slt: sext.b, sext.h, zext.h, rev8, orc.b
    always_comb begin
        case (op.fn)
            3'd0: begin
                extend_result = {{24{a[7]}}, a[7:0]};
            end

            3'd1: begin
                extend_result = {{16{a[15]}}, a[15:0]};
            end

            3'd2: begin
                extend_result = {16'b0, a[15:0]};
            end

            3'd3: begin
                extend_result = {a[7:0], a[15:8], a[23:16], a[31:24]};
            end

            default: begin // orc.b
                extend_result = {{8{|a[31:24]}}, {8{|a[23:16]}}, {8{|a[15:8]}}, {8{|a[7:0]}}};
            end
        endcase
    end

    assign quick = op.group == ALU_ADD ? sum : op.group == ALU_LOGIC ? quick_logic : extend_result;
    assign is_quick = op.group == ALU_ADD || (op.group == ALU_LOGIC && !op.fn[2] && op.fn[1:0] != 2'd3) ||
        (op.group == ALU_OTHER && !op.is_slt);
    assign result = is_quick ? quick : slow_result;
endmodule
