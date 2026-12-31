`include "tandem_pkg.vh"

// Combinational classification of an instruction word on its way into the
// instruction cache, so that the decoder need not repeat it at every
// execution. predecoded_t gives the meaning of each output.
module tandem_predecoder import tandem_pkg::*; (
    input logic [31:0] instruction,
    input cpc_t address,
    output predecoded_t predecoded
);
    logic [6:0] opcode;
    logic [2:0] funct3;
    logic [6:0] funct7;
    logic zero_rs2;
    assign opcode = instruction[6:0];
    assign funct3 = instruction[14:12];
    assign funct7 = instruction[31:25];
    assign zero_rs2 = instruction[24:20] == 5'd0;

    logic [31:0] pc;
    logic [31:0] offset;
    logic [31:0] target;
    logic far; // the target of a branch or jal does not fit cpc_t
    assign pc = full_pc(address);
    assign offset = opcode[2] ?
        {{12{instruction[31]}}, instruction[19:12], instruction[20], instruction[30:21], 1'b0} :
        {{20{instruction[31]}}, instruction[7], instruction[30:25], instruction[11:8], 1'b0};
    assign target = pc + offset;
    assign far = target[31] != pc[31] || target[30:PC_W+1] != '0 || target[1:0] != 2'b00;

    logic legal;
    logic unreachable; // a legal branch or jal that slow_unit executes
    logic reads_float1;
    logic reads_float2;
    logic writes_float;
    assign reads_float1 = float_rs1(instruction);
    assign reads_float2 = float_rs2(instruction);
    assign writes_float = float_rd(instruction);
    logic register_form;
    logic static_rounding; // the rounding field is dynamic or names a mode
    assign register_form = opcode[5];
    assign static_rounding = funct3 <= 3'd4 || funct3 == 3'd7;
    always_comb begin
        legal = 1'b0;
        unreachable = 1'b0;
        predecoded = '0;
        case (opcode)
            OP_LUI, OP_AUIPC: begin
                legal = 1'b1;
                predecoded.write = 1'b1;
            end

            OP_JAL: begin
                legal = 1'b1;
                unreachable = far;
                predecoded.lane1 = 1'b1;
                predecoded.write = 1'b1;
            end

            OP_JALR: begin
                legal = funct3 == 3'd0;
                predecoded.lane1 = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.write = 1'b1;
            end

            OP_BRANCH: begin
                legal = funct3[2:1] != 2'b01;
                unreachable = far;
                predecoded.lane1 = 1'b1;
                predecoded.late = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.use2 = 1'b1;
            end

            OP_LOAD: begin
                legal = funct3[1:0] != 2'd3 && funct3 != 3'd6;
                predecoded.lane0 = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.write = 1'b1;
            end

            OP_STORE: begin
                legal = funct3 <= 3'd2;
                predecoded.lane0 = 1'b1;
                predecoded.late = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.use2 = 1'b1;
            end

            OP_FP_LOAD, OP_FP_STORE: begin
                legal = funct3 == 3'd2 || funct3 == 3'd3;
                predecoded.lane0 = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.use2 = opcode[5];
                predecoded.write = !opcode[5];
            end

            OP_IMMEDIATE, OP_REGISTER: begin
                predecoded.late = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.use2 = register_form;
                predecoded.write = 1'b1;
                case (funct3)
                    3'd0, 3'd4, 3'd6, 3'd7: begin
                        legal = !register_form || funct7 == 7'h00 || funct7 == 7'h20;
                    end

                    3'd2, 3'd3: begin
                        legal = !register_form || funct7 == 7'h00;
                    end

                    default: begin
                        legal = funct7 == 7'h00 || (funct3[2] && funct7 == 7'h20);
                    end
                endcase
                if ((funct3 == 3'd1 || funct3 == 3'd5) && funct7 == 7'h24) begin // bclr, bext
                    legal = 1'b1;
                end
                if (funct3 == 3'd1 && (funct7 == 7'h34 || funct7 == 7'h14)) begin // binv, bset
                    legal = 1'b1;
                end
                if (funct7 == 7'h30 && (funct3 == 3'd5 || (funct3 == 3'd1 && register_form))) begin // rotations
                    legal = 1'b1;
                end
                if (!register_form) begin
                    if (funct3 == 3'd1 && funct7 == 7'h30) begin // counts, sext.b, sext.h
                        legal = instruction[24:20] <= 5'd5 && instruction[24:20] != 5'd3;
                        predecoded.lane1 = !instruction[22];
                        predecoded.late = instruction[22];
                    end
                    if (funct3 == 3'd5 && (instruction[31:20] == 12'h698 || instruction[31:20] == 12'h287)) begin
                        legal = 1'b1; // rev8, orc.b
                    end
                end
                else begin
                    if (funct7 == 7'h01) begin // multiply, divide
                        legal = 1'b1;
                        predecoded.lane1 = 1'b1;
                        predecoded.late = 1'b0;
                    end
                    if (funct7 == 7'h10) begin // shNadd
                        legal = funct3 == 3'd2 || funct3 == 3'd4 || funct3 == 3'd6;
                    end
                    if (funct7 == 7'h05) begin // min, max
                        legal = funct3[2];
                        predecoded.late = 1'b0;
                    end
                    if (funct7 == 7'h07) begin // czero
                        legal = funct3 == 3'd5 || funct3 == 3'd7;
                        predecoded.late = 1'b0;
                    end
                    if (funct7 == 7'h04) begin // zext.h
                        legal = funct3 == 3'd4 && zero_rs2;
                    end
                end
            end

            OP_FENCE: begin
                legal = funct3[2:1] == 2'b00;
                // The fences that slow_unit executes: FENCE.I, and one that
                // orders earlier writes before later reads. TSO keeps every
                // other order.
                predecoded.lane0 = funct3[0] ||
                    (instruction[24] && instruction[21] && instruction[31:28] != 4'b1000);
            end

            OP_SYSTEM: begin // slow_unit checks CSR numbers
                predecoded.lane0 = 1'b1;
                predecoded.use1 = !funct3[2];
                predecoded.write = 1'b1;
                if (funct3 == 3'd0) begin
                    predecoded.use1 = 1'b0;
                    predecoded.write = 1'b0;
                    legal = instruction[31:7] inside {{12'h000, 13'b0}, {12'h001, 13'b0}, {12'h302, 13'b0},
                        {12'h105, 13'b0}};
                end
                else begin
                    legal = funct3 != 3'd4;
                end
            end

            OP_ATOMIC: begin
                predecoded.lane0 = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.use2 = instruction[31:27] != 5'h02;
                predecoded.write = 1'b1;
                legal = funct3 == 3'd2 && (instruction[31:27] == 5'h02 ? zero_rs2 :
                    instruction[31:27] inside {5'h00, 5'h01, 5'h03, 5'h04, 5'h08, 5'h0c, 5'h10, 5'h14, 5'h18, 5'h1c});
            end

            OP_MADD, OP_MSUB, OP_NMSUB, OP_NMADD: begin
                legal = !instruction[26] && static_rounding;
                predecoded.lane1 = 1'b1;
                predecoded.special = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.use2 = 1'b1;
                predecoded.use3 = 1'b1;
                predecoded.write = 1'b1;
            end

            OP_FP: begin
                predecoded.lane1 = 1'b1;
                predecoded.use1 = 1'b1;
                predecoded.write = 1'b1;
                case (instruction[31:27])
                    5'h00, 5'h01: begin // add, sub: the second operand is the addend
                        legal = static_rounding;
                        predecoded.special = 1'b1;
                        predecoded.use3 = 1'b1;
                    end

                    5'h02, 5'h03: begin // mul, div
                        legal = static_rounding;
                        predecoded.special = 1'b1;
                        predecoded.use2 = 1'b1;
                    end

                    5'h0b: begin // sqrt
                        legal = static_rounding && zero_rs2;
                        predecoded.special = 1'b1;
                    end

                    5'h04, 5'h14: begin // sign injection, comparison
                        legal = funct3 <= 3'd2;
                        predecoded.use2 = 1'b1;
                    end

                    5'h05: begin // min, max
                        legal = funct3 <= 3'd1;
                        predecoded.use2 = 1'b1;
                    end

                    5'h08: begin // between formats: the operand is the addend
                        legal = static_rounding && instruction[24:20] == {4'b0, !instruction[25]};
                        predecoded.special = 1'b1;
                        predecoded.use1 = 1'b0;
                        predecoded.use3 = 1'b1;
                    end

                    5'h18, 5'h1a: begin // to and from integers
                        legal = static_rounding && instruction[24:21] == 4'd0;
                        predecoded.special = 1'b1;
                        predecoded.late = instruction[28];
                    end

                    5'h1c: begin // fmv.x.w, fclass
                        legal = zero_rs2 && (funct3 == 3'd1 || (funct3 == 3'd0 && !instruction[25]));
                    end

                    5'h1e: begin // fmv.w.x
                        legal = zero_rs2 && funct3 == 3'd0 && !instruction[25];
                        predecoded.late = 1'b1;
                    end

                    default: begin
                        legal = 1'b0;
                    end
                endcase
                if (instruction[26]) begin
                    legal = 1'b0;
                end
            end

            default: begin
                legal = 1'b0;
            end
        endcase
        // x0 is a constant: it is neither awaited nor written.
        if (!reads_float1 && instruction[19:15] == 5'd0) begin
            predecoded.use1 = 1'b0;
        end
        if (!reads_float2 && zero_rs2) begin
            predecoded.use2 = 1'b0;
        end
        if (!writes_float && instruction[11:7] == 5'd0) begin
            predecoded.write = 1'b0;
        end
        if (!legal) begin
            predecoded = '0;
        end
        if (!legal || unreachable) begin
            predecoded.lane0 = 1'b1;
            predecoded.lane1 = 1'b0;
            predecoded.special = 1'b1;
            predecoded.late = 1'b0;
        end
    end
endmodule
