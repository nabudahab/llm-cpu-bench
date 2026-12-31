`timescale 1ns/1ps
`include "tandem_pkg.vh"

// Both forms of the ALU, chained as in stages X and Y, against a model of every
// ALU instruction: base operations, Zba, Zbs, Zicond and the Zbb operations
// other than counts. tandem_decoder supplies the control fields from encoded
// instructions, so the bench also covers that pairing.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/units/tandem_alu_tb.sv
module tandem_alu_tb;
    import tandem_pkg::*;

    typedef enum int {
        ADD, SUB, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND,
        SH1ADD, SH2ADD, SH3ADD, BCLR, BEXT, BINV, BSET,
        ANDN, ORN, XNOR, MAX, MAXU, MIN, MINU, ROL, ROR, CZEQZ, CZNEZ,
        ZEXTH, SEXTB, SEXTH, REV8, ORCB, OPERATIONS
    } operation_t;
    logic [31:0] instruction;
    predecoded_t predecoded;
    fetched_t fetched;
    uop_t uop;
    logic [31:0] a;
    logic [31:0] b;
    logic [31:0] operand_b;
    logic [1:0] pick;
    logic [1:0] unused_pick;
    logic [31:0] early;
    logic [31:0] late;
    int checked = 0;
    tandem_predecoder predecoder (
        .instruction(instruction), .address('0), .predecoded(predecoded)
    );
    always_comb begin
        fetched = '0;
        fetched.instruction = instruction;
        fetched.predecoded = predecoded;
    end
    tandem_decoder decoder (.fetched(fetched), .interrupt(1'b0), .fp_off(1'b0), .frm(3'd0), .uop(uop));
    assign operand_b = uop.b_imm ? uop.imm : uop.use2 ? b : '0;
    tandem_alu #(.SELECT(0)) first (
        .control(uop.alu), .a(a), .b(operand_b), .picked(2'b00), .pick(pick), .result(early)
    );
    tandem_alu #(.SELECT(1)) DUT (
        .control(uop.alu), .a(a), .b(operand_b), .picked(pick), .pick(unused_pick), .result(late)
    );

    // Register form with rs1 = x1, rs2 = x2 and rd = x3; the last five have one source.
    function automatic logic [31:0] encode(input operation_t op);
        logic [6:0] funct7;
        logic [2:0] funct3;
        case (op)
            ADD: {funct7, funct3} = {7'h00, 3'd0};
            SUB: {funct7, funct3} = {7'h20, 3'd0};
            SLL: {funct7, funct3} = {7'h00, 3'd1};
            SLT: {funct7, funct3} = {7'h00, 3'd2};
            SLTU: {funct7, funct3} = {7'h00, 3'd3};
            XOR: {funct7, funct3} = {7'h00, 3'd4};
            SRL: {funct7, funct3} = {7'h00, 3'd5};
            SRA: {funct7, funct3} = {7'h20, 3'd5};
            OR: {funct7, funct3} = {7'h00, 3'd6};
            AND: {funct7, funct3} = {7'h00, 3'd7};
            SH1ADD: {funct7, funct3} = {7'h10, 3'd2};
            SH2ADD: {funct7, funct3} = {7'h10, 3'd4};
            SH3ADD: {funct7, funct3} = {7'h10, 3'd6};
            BCLR: {funct7, funct3} = {7'h24, 3'd1};
            BEXT: {funct7, funct3} = {7'h24, 3'd5};
            BINV: {funct7, funct3} = {7'h34, 3'd1};
            BSET: {funct7, funct3} = {7'h14, 3'd1};
            ANDN: {funct7, funct3} = {7'h20, 3'd7};
            ORN: {funct7, funct3} = {7'h20, 3'd6};
            XNOR: {funct7, funct3} = {7'h20, 3'd4};
            MIN: {funct7, funct3} = {7'h05, 3'd4};
            MINU: {funct7, funct3} = {7'h05, 3'd5};
            MAX: {funct7, funct3} = {7'h05, 3'd6};
            MAXU: {funct7, funct3} = {7'h05, 3'd7};
            ROL: {funct7, funct3} = {7'h30, 3'd1};
            ROR: {funct7, funct3} = {7'h30, 3'd5};
            CZEQZ: {funct7, funct3} = {7'h07, 3'd5};
            CZNEZ: {funct7, funct3} = {7'h07, 3'd7};
            ZEXTH: return {7'h04, 5'd0, 5'd1, 3'd4, 5'd3, 7'h33};
            SEXTB: return {12'h604, 5'd1, 3'd1, 5'd3, 7'h13};
            SEXTH: return {12'h605, 5'd1, 3'd1, 5'd3, 7'h13};
            REV8: return {12'h698, 5'd1, 3'd5, 5'd3, 7'h13};
            default: return {12'h287, 5'd1, 3'd5, 5'd3, 7'h13}; // orc.b
        endcase
        return {funct7, 5'd2, 5'd1, funct3, 5'd3, 7'h33};
    endfunction

    function automatic logic [31:0] model(input operation_t op, input logic [31:0] x, input logic [31:0] y);
        logic [4:0] n;
        n = y[4:0];
        case (op)
            ADD: return x + y;
            SUB: return x - y;
            SLL: return x << n;
            SLT: return 32'($signed(x) < $signed(y));
            SLTU: return 32'(x < y);
            XOR: return x ^ y;
            SRL: return x >> n;
            SRA: return $signed(x) >>> n;
            OR: return x | y;
            AND: return x & y;
            SH1ADD: return (x << 1) + y;
            SH2ADD: return (x << 2) + y;
            SH3ADD: return (x << 3) + y;
            BCLR: return x & ~(32'd1 << n);
            BEXT: return 32'(x[n]);
            BINV: return x ^ (32'd1 << n);
            BSET: return x | (32'd1 << n);
            ANDN: return x & ~y;
            ORN: return x | ~y;
            XNOR: return ~(x ^ y);
            MAX: return $signed(x) > $signed(y) ? x : y;
            MAXU: return x > y ? x : y;
            MIN: return $signed(x) < $signed(y) ? x : y;
            MINU: return x < y ? x : y;
            ROL: return (x << n) | (x >> (6'd32 - 6'(n)));
            ROR: return (x >> n) | (x << (6'd32 - 6'(n)));
            CZEQZ: return y == '0 ? '0 : x;
            CZNEZ: return y != '0 ? '0 : x;
            ZEXTH: return {16'b0, x[15:0]};
            SEXTB: return {{24{x[7]}}, x[7:0]};
            SEXTH: return {{16{x[15]}}, x[15:0]};
            REV8: return {x[7:0], x[15:8], x[23:16], x[31:24]};
            default: return {{8{|x[31:24]}}, {8{|x[23:16]}}, {8{|x[15:8]}}, {8{|x[7:0]}}};
        endcase
    endfunction

    function automatic logic [31:0] operand();
        case ($urandom % 5)
            0: return 32'($signed(6'($urandom)));
            1: return 32'd1 << ($urandom % 32);
            2: return $urandom & $urandom & $urandom;
            default: return $urandom;
        endcase
    endfunction

    task automatic check(input operation_t op, input logic [31:0] expected);
        #1;
        if (uop.slow != SLOW_NONE || !uop.alu_result || !uop.write || uop.rd != 6'd3) begin
            $fatal(1, "%s (%h) is not decoded as an ALU instruction", op.name(), instruction);
        end
        if (late !== expected || (uop.alu.result != RES_SELECT && early !== expected)) begin
            $fatal(1, "%s of %h and %h: %h then %h, expected %h", op.name(), a, operand_b, early, late, expected);
        end
        checked++;
    endtask

    initial begin
        for (int i = 0; i < OPERATIONS; i++) begin
            for (int n = 0; n < 1500; n++) begin
                a = operand();
                b = $urandom % 8 == 0 ? a : operand();
                instruction = encode(operation_t'(i));
                check(operation_t'(i), model(operation_t'(i), a, b));
            end
        end
        // The immediate forms differ from the register forms in bit 5 only.
        for (int i = 0; i < OPERATIONS; i++) begin
            if (operation_t'(i) inside {ADD, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND, BCLR, BEXT, BINV, BSET, ROR}) begin
                for (int n = 0; n < 500; n++) begin
                    logic [31:0] immediate;
                    a = operand();
                    instruction = encode(operation_t'(i));
                    instruction[5] = 1'b0;
                    instruction[24:20] = 5'($urandom);
                    if (instruction[13:12] != 2'b01) begin // not a shift
                        instruction[31:25] = 7'($urandom);
                    end
                    immediate = 32'($signed(instruction[31:20]));
                    check(operation_t'(i), model(operation_t'(i), a, immediate));
                end
            end
        end
        $display("PASS tandem_alu_tb: %0d results of %0d operations", checked, int'(OPERATIONS));
        $finish;
    end
endmodule
