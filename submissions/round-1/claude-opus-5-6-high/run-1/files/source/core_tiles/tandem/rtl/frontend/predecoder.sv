`include "tandem_pkg.vh"

// Classifies one RV32IMAFD_Zicond_Zba_Zbb_Zbs instruction for pairing and
// dependency checks. Combinational; it runs on the instruction-cache refill
// path. Every encoding outside the ISA returns illegal, with the other fields
// meaningless; legal_only of tandem_pkg clears them.
module predecoder (
    input logic [31:0] instruction,
    output tandem_pkg::predecode_t pre
);
    import tandem_pkg::*;

    logic [6:0] opcode;
    logic [2:0] funct3;
    logic [6:0] funct7;
    logic [4:0] rs2;
    logic legal;
    logic static_rm_ok;
    logic format_ok; // single or double
    assign opcode = instruction[6:0];
    assign funct3 = instruction[14:12];
    assign funct7 = instruction[31:25];
    assign rs2 = instruction[24:20];
    assign static_rm_ok = funct3 <= 3'd4 || funct3 == 3'd7;
    assign format_ok = !funct7[1];

    always_comb begin
        pre = '0;
        pre.place = PLACE_ANY;
        pre.ready = READY_E1;
        legal = 1'b0;
        case (opcode)
            7'b0110111, 7'b0010111: begin // LUI, AUIPC
                legal = 1'b1;
                pre.late_ok = 1'b1;
                pre.writes_rd = 1'b1;
            end

            7'b1101111: begin // JAL
                legal = 1'b1;
                pre.control = 1'b1;
                pre.writes_rd = 1'b1;
            end

            7'b1100111: begin // JALR
                legal = funct3 == 3'd0;
                pre.place = PLACE_A; // the address adder computes its target
                pre.control = 1'b1;
                pre.uses_rs1 = 1'b1;
                pre.writes_rd = 1'b1;
            end

            7'b1100011: begin // branches
                legal = funct3[2:1] != 2'b01;
                pre.control = 1'b1;
                pre.uses_rs1 = 1'b1;
                pre.uses_rs2 = 1'b1;
                pre.late_ok = !instruction[8]; // E1 detects a misaligned target
            end

            7'b0000011: begin // integer loads
                legal = funct3 inside {3'd0, 3'd1, 3'd2, 3'd4, 3'd5};
                pre.place = PLACE_A;
                pre.uses_rs1 = 1'b1;
                pre.writes_rd = 1'b1;
                pre.ready = funct3 == 3'd2 ? READY_E2 : READY_E3;
            end

            7'b0100011: begin // integer stores
                legal = funct3 <= 3'd2;
                pre.place = PLACE_A;
                pre.uses_rs1 = 1'b1;
                pre.uses_rs2 = 1'b1;
            end

            7'b0010011: begin // OP-IMM
                pre.late_ok = 1'b1;
                pre.uses_rs1 = 1'b1;
                pre.writes_rd = 1'b1;
                case (funct3)
                    3'd1: begin
                        case (funct7)
                            7'b0000000, 7'b0010100, 7'b0100100, 7'b0110100: begin // SLLI, BSETI, BCLRI, BINVI
                                legal = 1'b1;
                            end

                            7'b0110000: begin // CLZ, CTZ, CPOP, SEXT.B, SEXT.H
                                legal = rs2 inside {5'd0, 5'd1, 5'd2, 5'd4, 5'd5};
                                if (!rs2[2]) begin
                                    pre.place = PLACE_B;
                                    pre.late_ok = 1'b0;
                                    pre.ready = READY_E3;
                                end
                            end

                            default: begin
                                legal = 1'b0;
                            end
                        endcase
                    end

                    3'd5: begin
                        legal = funct7 inside {7'b0000000, 7'b0100000, 7'b0110000, 7'b0100100} || // SRLI, SRAI, RORI, BEXTI
                            instruction[31:20] == 12'h287 || instruction[31:20] == 12'h698; // ORC.B, REV8
                    end

                    default: begin
                        legal = 1'b1;
                    end
                endcase
            end

            7'b0110011: begin // OP
                pre.late_ok = 1'b1;
                pre.uses_rs1 = 1'b1;
                pre.uses_rs2 = 1'b1;
                pre.writes_rd = 1'b1;
                case (funct7)
                    7'b0000000: begin
                        legal = 1'b1;
                    end

                    7'b0100000: begin // SUB, SRA, XNOR, ORN, ANDN
                        legal = funct3 inside {3'd0, 3'd4, 3'd5, 3'd6, 3'd7};
                    end

                    7'b0000001: begin
                        legal = 1'b1;
                        pre.late_ok = 1'b0;
                        if (funct3[2]) begin
                            pre.place = PLACE_ALONE;
                        end
                        else begin
                            pre.place = PLACE_B;
                            pre.ready = READY_E3;
                        end
                    end

                    7'b0010000: begin // SH1ADD, SH2ADD, SH3ADD
                        legal = funct3 inside {3'd2, 3'd4, 3'd6};
                    end

                    7'b0000101: begin // MIN, MINU, MAX, MAXU
                        legal = funct3[2];
                        pre.ready = READY_E3;
                    end

                    7'b0000100: begin // ZEXT.H
                        legal = funct3 == 3'd4 && rs2 == 5'd0;
                        pre.uses_rs2 = 1'b0;
                    end

                    7'b0110000: begin // ROL, ROR
                        legal = funct3 inside {3'd1, 3'd5};
                    end

                    7'b0010100, 7'b0110100: begin // BSET, BINV
                        legal = funct3 == 3'd1;
                    end

                    7'b0100100: begin // BCLR, BEXT
                        legal = funct3 inside {3'd1, 3'd5};
                    end

                    7'b0000111: begin // CZERO.EQZ, CZERO.NEZ
                        legal = funct3 inside {3'd5, 3'd7};
                    end

                    default: begin
                        legal = 1'b0;
                    end
                endcase
            end

            7'b0000111: begin // FLW, FLD
                legal = funct3 inside {3'd2, 3'd3};
                pre.place = PLACE_A;
                pre.uses_rs1 = 1'b1;
                pre.writes_fd = 1'b1;
                pre.is_float = 1'b1;
            end

            7'b0100111: begin // FSW, FSD
                legal = funct3 inside {3'd2, 3'd3};
                pre.place = PLACE_A;
                pre.uses_rs1 = 1'b1;
                pre.uses_fx = 1'b1;
                pre.is_float = 1'b1;
            end

            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin // fused multiply-add
                legal = format_ok && static_rm_ok;
                pre.place = PLACE_B;
                pre.uses_fs1 = 1'b1;
                pre.uses_fs2 = 1'b1;
                pre.uses_fx = 1'b1;
                pre.writes_fd = 1'b1;
                pre.is_float = 1'b1;
                pre.dynamic_rm = funct3 == 3'd7;
            end

            7'b1010011: begin // OP-FP
                pre.place = PLACE_B;
                pre.uses_fs1 = 1'b1;
                pre.uses_fs2 = 1'b1;
                pre.writes_fd = 1'b1;
                pre.is_float = 1'b1;
                case (funct7[6:2])
                    5'b00000, 5'b00001, 5'b00010, 5'b00011: begin // FADD, FSUB, FMUL, FDIV
                        legal = static_rm_ok;
                        pre.dynamic_rm = funct3 == 3'd7;
                    end

                    5'b01011: begin // FSQRT
                        legal = static_rm_ok && rs2 == 5'd0;
                        pre.dynamic_rm = funct3 == 3'd7;
                        pre.uses_fs2 = 1'b0;
                    end

                    5'b00100: begin // FSGNJ
                        legal = funct3 <= 3'd2;
                    end

                    5'b00101: begin // FMIN, FMAX
                        legal = funct3 <= 3'd1;
                    end

                    5'b01000: begin // FCVT.S.D, FCVT.D.S
                        legal = static_rm_ok && rs2 == {4'b0, !funct7[0]};
                        pre.dynamic_rm = funct3 == 3'd7;
                        pre.uses_fs2 = 1'b0;
                    end

                    5'b10100: begin // FEQ, FLT, FLE
                        legal = funct3 <= 3'd2;
                        pre.writes_fd = 1'b0;
                        pre.writes_rd = 1'b1;
                        pre.ready = READY_E3;
                    end

                    5'b11000: begin // FCVT.W, FCVT.WU
                        legal = static_rm_ok && rs2 <= 5'd1;
                        pre.dynamic_rm = funct3 == 3'd7;
                        pre.uses_fs2 = 1'b0;
                        pre.writes_fd = 1'b0;
                        pre.writes_rd = 1'b1;
                        pre.ready = READY_W;
                    end

                    5'b11010: begin // FCVT from W, WU
                        legal = static_rm_ok && rs2 <= 5'd1;
                        pre.dynamic_rm = funct3 == 3'd7;
                        pre.uses_fs1 = 1'b0;
                        pre.uses_fs2 = 1'b0;
                        pre.uses_rs1 = 1'b1;
                    end

                    5'b11100: begin // FMV.X.W, FCLASS
                        legal = rs2 == 5'd0 && (funct3 == 3'd1 || (funct3 == 3'd0 && !funct7[0]));
                        pre.uses_fs2 = 1'b0;
                        pre.writes_fd = 1'b0;
                        pre.writes_rd = 1'b1;
                        pre.ready = READY_E3;
                    end

                    5'b11110: begin // FMV.W.X
                        legal = rs2 == 5'd0 && funct3 == 3'd0 && !funct7[0];
                        pre.uses_fs1 = 1'b0;
                        pre.uses_fs2 = 1'b0;
                        pre.uses_rs1 = 1'b1;
                    end

                    default: begin
                        legal = 1'b0;
                    end
                endcase
                legal = legal && format_ok;
            end

            7'b0101111: begin // atomics
                pre.place = PLACE_ALONE;
                pre.uses_rs1 = 1'b1;
                pre.uses_rs2 = 1'b1;
                pre.writes_rd = 1'b1;
                legal = funct3 == 3'd2 && (funct7[6:2] inside {5'b00001, 5'b00000, 5'b00011, 5'b00100, 5'b01100,
                    5'b01000, 5'b10000, 5'b10100, 5'b11000, 5'b11100} || (funct7[6:2] == 5'b00010 && rs2 == 5'd0));
            end

            7'b0001111: begin // FENCE, FENCE.I
                legal = funct3 <= 3'd1;
                // Harts read their RAM copies in order and stores leave in
                // order, so only a store followed by a load, or a device
                // access, needs the store buffer to drain.
                if (funct3 != 3'd0 || (|{instruction[26], instruction[24]} && |{instruction[23], instruction[21]})) begin
                    pre.place = PLACE_ALONE;
                end
            end

            7'b1110011: begin // SYSTEM
                pre.place = PLACE_ALONE;
                if (funct3 == 3'd0) begin
                    legal = instruction[31:7] inside {25'h0000000, 25'h0002000, 25'h0604000, 25'h020a000};
                end
                else begin
                    legal = funct3 != 3'd4; // the system unit checks the CSR address
                    pre.uses_rs1 = !funct3[2];
                    pre.writes_rd = 1'b1;
                end
            end

            default: begin
                legal = 1'b0;
            end
        endcase
        if (instruction[11:7] == 5'd0) begin
            pre.writes_rd = 1'b0;
        end
        pre.illegal = !legal;
    end
endmodule
