// Combinational 16-bit RV32C (Zca, Zcf, Zcd) + Zcb instruction expander.
// Produces an equivalent 32-bit instruction when inst16[1:0] != 2'b11, or
// asserts illegal for reserved/unallocated encodings.
module vortex_c_decode (
    input  logic [15:0] inst16,
    output logic [31:0] inst32,
    output logic        illegal
);
    logic [1:0] quad;
    logic [2:0] f3;
    logic [4:0] rd_full;
    logic [4:0] rs2_full;
    logic [4:0] rd_p;
    logic [4:0] rs1_p;
    logic [4:0] rs2_p;

    assign quad     = inst16[1:0];
    assign f3       = inst16[15:13];
    assign rd_full  = inst16[11:7];
    assign rs2_full = inst16[6:2];
    assign rd_p     = {2'b01, inst16[4:2]};
    assign rs1_p    = {2'b01, inst16[9:7]};
    assign rs2_p    = {2'b01, inst16[4:2]};

    always_comb begin
        logic [11:0] imm12;
        logic [19:0] imm20;
        logic [12:0] b_off;
        logic [20:0] j_off;
        logic [11:0] s_off;

        inst32  = 32'h0000_0000;
        illegal = 1'b1;
        imm12   = '0;
        imm20   = '0;
        b_off   = '0;
        j_off   = '0;
        s_off   = '0;

        case (quad)
            2'b00: begin
                case (f3)
                    3'b000: begin
                        // C.ADDI4SPN: addi rd', x2, nzuimm
                        imm12 = {2'b00, inst16[10:7], inst16[12:11], inst16[5], inst16[6], 2'b00};
                        if (imm12 != 12'd0) begin
                            inst32  = {imm12, 5'd2, 3'b000, rd_p, 7'b0010011};
                            illegal = 1'b0;
                        end
                    end

                    3'b001: begin
                        // C.FLD: fld rd', uimm(rs1')
                        imm12   = {4'b0000, inst16[6:5], inst16[12:10], 3'b000};
                        inst32  = {imm12, rs1_p, 3'b011, rd_p, 7'b0000111};
                        illegal = 1'b0;
                    end

                    3'b010: begin
                        // C.LW: lw rd', uimm(rs1')
                        imm12   = {5'b00000, inst16[5], inst16[12:10], inst16[6], 2'b00};
                        inst32  = {imm12, rs1_p, 3'b010, rd_p, 7'b0000011};
                        illegal = 1'b0;
                    end

                    3'b011: begin
                        // C.FLW (RV32): flw rd', uimm(rs1')
                        imm12   = {5'b00000, inst16[5], inst16[12:10], inst16[6], 2'b00};
                        inst32  = {imm12, rs1_p, 3'b010, rd_p, 7'b0000111};
                        illegal = 1'b0;
                    end

                    3'b100: begin
                        // Zcb loads and stores: inst16[12:10] selects op
                        case (inst16[12:10])
                            3'b000: begin
                                // C.LBU: lbu rd', uimm(rs1'), uimm = {inst[5], inst[6]}
                                imm12   = {10'd0, inst16[5], inst16[6]};
                                inst32  = {imm12, rs1_p, 3'b100, rd_p, 7'b0000011};
                                illegal = 1'b0;
                            end

                            3'b001: begin
                                // C.LHU (bit 6 == 0) / C.LH (bit 6 == 1), uimm = {inst[5], 1'b0}
                                imm12   = {10'd0, inst16[5], 1'b0};
                                inst32  = {imm12, rs1_p, inst16[6] ? 3'b001 : 3'b101, rd_p, 7'b0000011};
                                illegal = 1'b0;
                            end

                            3'b010: begin
                                // C.SB: sb rs2', uimm(rs1'), uimm = {inst[5], inst[6]}
                                s_off   = {10'd0, inst16[5], inst16[6]};
                                inst32  = {s_off[11:5], rs2_p, rs1_p, 3'b000, s_off[4:0], 7'b0100011};
                                illegal = 1'b0;
                            end

                            3'b011: begin
                                // C.SH (bit 6 == 0): sh rs2', uimm(rs1'), uimm = {inst[5], 1'b0}
                                if (!inst16[6]) begin
                                    s_off   = {10'd0, inst16[5], 1'b0};
                                    inst32  = {s_off[11:5], rs2_p, rs1_p, 3'b001, s_off[4:0], 7'b0100011};
                                    illegal = 1'b0;
                                end
                            end

                            default: begin
                            end
                        endcase
                    end

                    3'b101: begin
                        // C.FSD: fsd rs2', uimm(rs1')
                        s_off   = {4'b0000, inst16[6:5], inst16[12:10], 3'b000};
                        inst32  = {s_off[11:5], rs2_p, rs1_p, 3'b011, s_off[4:0], 7'b0100111};
                        illegal = 1'b0;
                    end

                    3'b110: begin
                        // C.SW: sw rs2', uimm(rs1')
                        s_off   = {5'b00000, inst16[5], inst16[12:10], inst16[6], 2'b00};
                        inst32  = {s_off[11:5], rs2_p, rs1_p, 3'b010, s_off[4:0], 7'b0100011};
                        illegal = 1'b0;
                    end

                    3'b111: begin
                        // C.FSW (RV32): fsw rs2', uimm(rs1')
                        s_off   = {5'b00000, inst16[5], inst16[12:10], inst16[6], 2'b00};
                        inst32  = {s_off[11:5], rs2_p, rs1_p, 3'b010, s_off[4:0], 7'b0100111};
                        illegal = 1'b0;
                    end
                endcase
            end

            2'b01: begin
                case (f3)
                    3'b000: begin
                        // C.NOP / C.ADDI (rd=0 with nzimm!=0 is HINT -> valid NOP)
                        imm12   = {{7{inst16[12]}}, inst16[6:2]};
                        inst32  = {imm12, rd_full, 3'b000, rd_full, 7'b0010011};
                        illegal = 1'b0;
                    end

                    3'b001: begin
                        // C.JAL (RV32): jal x1, offset
                        j_off   = {{10{inst16[12]}}, inst16[8], inst16[10:9], inst16[6],
                                   inst16[7], inst16[2], inst16[11], inst16[5:3], 1'b0};
                        inst32  = {j_off[20], j_off[10:1], j_off[11], j_off[19:12], 5'd1, 7'b1101111};
                        illegal = 1'b0;
                    end

                    3'b010: begin
                        // C.LI: addi rd, x0, imm (rd=0 is HINT)
                        imm12   = {{7{inst16[12]}}, inst16[6:2]};
                        inst32  = {imm12, 5'd0, 3'b000, rd_full, 7'b0010011};
                        illegal = 1'b0;
                    end

                    3'b011: begin
                        if (rd_full == 5'd2) begin
                            // C.ADDI16SP: addi x2, x2, nzimm
                            imm12 = {{3{inst16[12]}}, inst16[4:3], inst16[5], inst16[2], inst16[6], 4'b0000};
                            if (imm12 != 12'd0) begin
                                inst32  = {imm12, 5'd2, 3'b000, 5'd2, 7'b0010011};
                                illegal = 1'b0;
                            end
                        end
                        else begin
                            // C.LUI: lui rd, nzimm (rd=0 is HINT; nzimm==0 is reserved)
                            if ({inst16[12], inst16[6:2]} != 6'd0) begin
                                imm20   = {{15{inst16[12]}}, inst16[6:2]};
                                inst32  = {imm20, rd_full, 7'b0110111};
                                illegal = 1'b0;
                            end
                        end
                    end

                    3'b100: begin
                        case (inst16[11:10])
                            2'b00: begin
                                // C.SRLI (RV32 requires inst16[12] == 0)
                                if (!inst16[12]) begin
                                    inst32  = {7'b0000000, inst16[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                                    illegal = 1'b0;
                                end
                            end

                            2'b01: begin
                                // C.SRAI (RV32 requires inst16[12] == 0)
                                if (!inst16[12]) begin
                                    inst32  = {7'b0100000, inst16[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                                    illegal = 1'b0;
                                end
                            end

                            2'b10: begin
                                // C.ANDI
                                imm12   = {{7{inst16[12]}}, inst16[6:2]};
                                inst32  = {imm12, rs1_p, 3'b111, rs1_p, 7'b0010011};
                                illegal = 1'b0;
                            end

                            2'b11: begin
                                if (!inst16[12]) begin
                                    case (inst16[6:5])
                                        2'b00: begin
                                            inst32  = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011}; // C.SUB
                                            illegal = 1'b0;
                                        end

                                        2'b01: begin
                                            inst32  = {7'b0000000, rs2_p, rs1_p, 3'b100, rs1_p, 7'b0110011}; // C.XOR
                                            illegal = 1'b0;
                                        end

                                        2'b10: begin
                                            inst32  = {7'b0000000, rs2_p, rs1_p, 3'b110, rs1_p, 7'b0110011}; // C.OR
                                            illegal = 1'b0;
                                        end

                                        2'b11: begin
                                            inst32  = {7'b0000000, rs2_p, rs1_p, 3'b111, rs1_p, 7'b0110011}; // C.AND
                                            illegal = 1'b0;
                                        end
                                    endcase
                                end
                                else begin
                                    // Zcb arithmetic (inst16[12] == 1)
                                    case (inst16[6:5])
                                        2'b10: begin
                                            // C.MUL: mul rd', rd', rs2'
                                            inst32  = {7'b0000001, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011};
                                            illegal = 1'b0;
                                        end

                                        2'b11: begin
                                            case (inst16[4:2])
                                                3'b000: begin
                                                    // C.ZEXT.B: andi rd', rd', 255
                                                    inst32  = {12'h0ff, rs1_p, 3'b111, rs1_p, 7'b0010011};
                                                    illegal = 1'b0;
                                                end

                                                3'b001: begin
                                                    // C.SEXT.B: sext.b rd', rd'
                                                    inst32  = {7'b0110000, 5'b00100, rs1_p, 3'b001, rs1_p, 7'b0010011};
                                                    illegal = 1'b0;
                                                end

                                                3'b010: begin
                                                    // C.ZEXT.H: pack rd', rd', x0 (RV32 zext.h)
                                                    inst32  = {7'b0000100, 5'b00000, rs1_p, 3'b100, rs1_p, 7'b0110011};
                                                    illegal = 1'b0;
                                                end

                                                3'b011: begin
                                                    // C.SEXT.H: sext.h rd', rd'
                                                    inst32  = {7'b0110000, 5'b00101, rs1_p, 3'b001, rs1_p, 7'b0010011};
                                                    illegal = 1'b0;
                                                end

                                                3'b101: begin
                                                    // C.NOT: xori rd', rd', -1
                                                    inst32  = {12'hfff, rs1_p, 3'b100, rs1_p, 7'b0010011};
                                                    illegal = 1'b0;
                                                end

                                                default: begin
                                                end
                                            endcase
                                        end

                                        default: begin
                                        end
                                    endcase
                                end
                            end
                        endcase
                    end

                    3'b101: begin
                        // C.J: jal x0, offset
                        j_off   = {{10{inst16[12]}}, inst16[8], inst16[10:9], inst16[6],
                                   inst16[7], inst16[2], inst16[11], inst16[5:3], 1'b0};
                        inst32  = {j_off[20], j_off[10:1], j_off[11], j_off[19:12], 5'd0, 7'b1101111};
                        illegal = 1'b0;
                    end

                    3'b110: begin
                        // C.BEQZ: beq rs1', x0, offset
                        b_off   = {{5{inst16[12]}}, inst16[6:5], inst16[2], inst16[11:10], inst16[4:3], 1'b0};
                        inst32  = {b_off[12], b_off[10:5], 5'd0, rs1_p, 3'b000, b_off[4:1], b_off[11], 7'b1100011};
                        illegal = 1'b0;
                    end

                    3'b111: begin
                        // C.BNEZ: bne rs1', x0, offset
                        b_off   = {{5{inst16[12]}}, inst16[6:5], inst16[2], inst16[11:10], inst16[4:3], 1'b0};
                        inst32  = {b_off[12], b_off[10:5], 5'd0, rs1_p, 3'b001, b_off[4:1], b_off[11], 7'b1100011};
                        illegal = 1'b0;
                    end
                endcase
            end

            2'b10: begin
                case (f3)
                    3'b000: begin
                        // C.SLLI (RV32 requires inst16[12] == 0; rd=0 is HINT)
                        if (!inst16[12]) begin
                            inst32  = {7'b0000000, inst16[6:2], rd_full, 3'b001, rd_full, 7'b0010011};
                            illegal = 1'b0;
                        end
                    end

                    3'b001: begin
                        // C.FLDSP: fld rd, uimm(x2)
                        imm12   = {3'b000, inst16[4:2], inst16[12], inst16[6:5], 3'b000};
                        inst32  = {imm12, 5'd2, 3'b011, rd_full, 7'b0000111};
                        illegal = 1'b0;
                    end

                    3'b010: begin
                        // C.LWSP: lw rd, uimm(x2) (rd == 0 is reserved)
                        if (rd_full != 5'd0) begin
                            imm12   = {4'b0000, inst16[3:2], inst16[12], inst16[6:4], 2'b00};
                            inst32  = {imm12, 5'd2, 3'b010, rd_full, 7'b0000011};
                            illegal = 1'b0;
                        end
                    end

                    3'b011: begin
                        // C.FLWSP (RV32): flw rd, uimm(x2)
                        imm12   = {4'b0000, inst16[3:2], inst16[12], inst16[6:4], 2'b00};
                        inst32  = {imm12, 5'd2, 3'b010, rd_full, 7'b0000111};
                        illegal = 1'b0;
                    end

                    3'b100: begin
                        if (!inst16[12]) begin
                            if (rs2_full == 5'd0) begin
                                // C.JR: jalr x0, 0(rs1) (rs1 == 0 is reserved)
                                if (rd_full != 5'd0) begin
                                    inst32  = {12'd0, rd_full, 3'b000, 5'd0, 7'b1100111};
                                    illegal = 1'b0;
                                end
                            end
                            else begin
                                // C.MV: add rd, x0, rs2 (rd == 0 is HINT)
                                inst32  = {7'b0000000, rs2_full, 5'd0, 3'b000, rd_full, 7'b0110011};
                                illegal = 1'b0;
                            end
                        end
                        else begin
                            if (rd_full == 5'd0 && rs2_full == 5'd0) begin
                                // C.EBREAK
                                inst32  = 32'h0010_0073;
                                illegal = 1'b0;
                            end
                            else if (rs2_full == 5'd0) begin
                                // C.JALR: jalr x1, 0(rs1)
                                inst32  = {12'd0, rd_full, 3'b000, 5'd1, 7'b1100111};
                                illegal = 1'b0;
                            end
                            else begin
                                // C.ADD: add rd, rd, rs2 (rd == 0 is HINT)
                                inst32  = {7'b0000000, rs2_full, rd_full, 3'b000, rd_full, 7'b0110011};
                                illegal = 1'b0;
                            end
                        end
                    end

                    3'b101: begin
                        // C.FSDSP: fsd rs2, uimm(x2)
                        s_off   = {3'b000, inst16[9:7], inst16[12:10], 3'b000};
                        inst32  = {s_off[11:5], rs2_full, 5'd2, 3'b011, s_off[4:0], 7'b0100111};
                        illegal = 1'b0;
                    end

                    3'b110: begin
                        // C.SWSP: sw rs2, uimm(x2)
                        s_off   = {4'b0000, inst16[8:7], inst16[12:9], 2'b00};
                        inst32  = {s_off[11:5], rs2_full, 5'd2, 3'b010, s_off[4:0], 7'b0100011};
                        illegal = 1'b0;
                    end

                    3'b111: begin
                        // C.FSWSP (RV32): fsw rs2, uimm(x2)
                        s_off   = {4'b0000, inst16[8:7], inst16[12:9], 2'b00};
                        inst32  = {s_off[11:5], rs2_full, 5'd2, 3'b010, s_off[4:0], 7'b0100111};
                        illegal = 1'b0;
                    end
                endcase
            end

            default: begin
            end
        endcase
    end
endmodule
