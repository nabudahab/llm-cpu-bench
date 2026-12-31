// Combinational RV32C (Zca + Zcf + Zcd + Zcb) 16-bit decompressor.
// Expands any valid 16-bit compressed encoding (parcel[1:0] != 2'b11) into its
// equivalent 32-bit RISC-V instruction word. Sets illegal=1 for reserved or
// unallocated 16-bit encodings. All standard RV32C HINTs expand to legal NOPs.
module nova_decomp (
    input  logic [15:0] parcel,
    output logic [31:0] instr,
    output logic        illegal
);
    logic [1:0] op;
    logic [2:0] funct3;
    logic [4:0] rs1_p;
    logic [4:0] rd_p;
    logic [4:0] rs2_p;
    logic [4:0] rd_full;
    logic [4:0] rs2_full;

    assign op = parcel[1:0];
    assign funct3 = parcel[15:13];
    assign rs1_p = {2'b01, parcel[9:7]};
    assign rd_p = {2'b01, parcel[4:2]};
    assign rs2_p = {2'b01, parcel[4:2]};
    assign rd_full = parcel[11:7];
    assign rs2_full = parcel[6:2];

    // Pre-computed immediates for compressed formats
    logic [11:0] addi4spn_imm;
    logic [11:0] lw_sw_imm;
    logic [11:0] fld_fsd_imm;
    logic [11:0] ci_imm;
    logic [11:0] addi16sp_imm;
    logic [19:0] lui_imm;
    logic [20:0] cj_imm;
    logic [12:0] cb_imm;
    logic [11:0] lwsp_imm;
    logic [11:0] fldsp_imm;
    logic [11:0] swsp_imm;
    logic [11:0] fsdsp_imm;
    logic [11:0] lbu_sb_imm;
    logic [11:0] lh_sh_imm;

    assign addi4spn_imm = {2'b0, parcel[10:7], parcel[12:11], parcel[5], parcel[6], 2'b00};
    assign lw_sw_imm = {5'b0, parcel[5], parcel[12:10], parcel[6], 2'b00};
    assign fld_fsd_imm = {4'b0, parcel[6:5], parcel[12:10], 3'b000};
    assign ci_imm = {{7{parcel[12]}}, parcel[6:2]};
    assign addi16sp_imm = {{3{parcel[12]}}, parcel[4:3], parcel[5], parcel[2], parcel[6], 4'b0000};
    assign lui_imm = {{15{parcel[12]}}, parcel[6:2]};
    assign cj_imm = {{10{parcel[12]}}, parcel[8], parcel[10:9], parcel[6], parcel[7], parcel[2], parcel[11], parcel[5:3], 1'b0};
    assign cb_imm = {{5{parcel[12]}}, parcel[6:5], parcel[2], parcel[11:10], parcel[4:3], 1'b0};
    assign lwsp_imm = {4'b0, parcel[3:2], parcel[12], parcel[6:4], 2'b00};
    assign fldsp_imm = {3'b0, parcel[4:2], parcel[12], parcel[6:5], 3'b000};
    assign swsp_imm = {4'b0, parcel[8:7], parcel[12:9], 2'b00};
    assign fsdsp_imm = {3'b0, parcel[9:7], parcel[12:10], 3'b000};
    assign lbu_sb_imm = {10'b0, parcel[5], parcel[6]};
    assign lh_sh_imm = {10'b0, parcel[5], 1'b0};

    always_comb begin
        instr = 32'h0000_0013; // NOP default
        illegal = 1'b0;

        case (op)
            2'b00: begin
                case (funct3)
                    3'b000: begin
                        // C.ADDI4SPN (imm == 0 is illegal / C.UNIMP)
                        if (addi4spn_imm == 12'd0) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr = {addi4spn_imm, 5'd2, 3'b000, rd_p, 7'b0010011};
                        end
                    end

                    3'b001: begin
                        // C.FLD
                        instr = {fld_fsd_imm, rs1_p, 3'b011, rd_p, 7'b0000111};
                    end

                    3'b010: begin
                        // C.LW
                        instr = {lw_sw_imm, rs1_p, 3'b010, rd_p, 7'b0000011};
                    end

                    3'b011: begin
                        // C.FLW (RV32F)
                        instr = {lw_sw_imm, rs1_p, 3'b010, rd_p, 7'b0000111};
                    end

                    3'b100: begin
                        // Zcb byte/halfword loads and stores
                        case (parcel[12:10])
                            3'b000: begin
                                // C.LBU
                                instr = {lbu_sb_imm, rs1_p, 3'b100, rd_p, 7'b0000011};
                            end

                            3'b001: begin
                                // C.LHU (bit 6 = 0) / C.LH (bit 6 = 1)
                                instr = {lh_sh_imm, rs1_p, parcel[6] ? 3'b001 : 3'b101, rd_p, 7'b0000011};
                            end

                            3'b010: begin
                                // C.SB
                                instr = {lbu_sb_imm[11:5], rs2_p, rs1_p, 3'b000, lbu_sb_imm[4:0], 7'b0100011};
                            end

                            3'b011: begin
                                // C.SH (bit 6 must be 0)
                                if (parcel[6]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr = {lh_sh_imm[11:5], rs2_p, rs1_p, 3'b001, lh_sh_imm[4:0], 7'b0100011};
                                end
                            end

                            default: begin
                                illegal = 1'b1;
                            end
                        endcase
                    end

                    3'b101: begin
                        // C.FSD
                        instr = {fld_fsd_imm[11:5], rs2_p, rs1_p, 3'b011, fld_fsd_imm[4:0], 7'b0100111};
                    end

                    3'b110: begin
                        // C.SW
                        instr = {lw_sw_imm[11:5], rs2_p, rs1_p, 3'b010, lw_sw_imm[4:0], 7'b0100011};
                    end

                    3'b111: begin
                        // C.FSW (RV32F)
                        instr = {lw_sw_imm[11:5], rs2_p, rs1_p, 3'b010, lw_sw_imm[4:0], 7'b0100111};
                    end
                endcase
            end

            2'b01: begin
                case (funct3)
                    3'b000: begin
                        // C.NOP / C.ADDI (rd=0 with nzimm!=0 and rd!=0 with nzimm=0 are HINTs -> NOP/addi x0)
                        instr = {ci_imm, rd_full, 3'b000, rd_full, 7'b0010011};
                    end

                    3'b001: begin
                        // C.JAL (RV32: links ra)
                        instr = {cj_imm[20], cj_imm[10:1], cj_imm[11], cj_imm[19:12], 5'd1, 7'b1101111};
                    end

                    3'b010: begin
                        // C.LI (rd=0 is HINT -> addi x0, x0, imm)
                        instr = {ci_imm, 5'd0, 3'b000, rd_full, 7'b0010011};
                    end

                    3'b011: begin
                        // C.ADDI16SP (rd=2) / C.LUI (rd!=2); imm == 0 is reserved/illegal
                        if ({parcel[12], parcel[6:2]} == 6'd0) begin
                            illegal = 1'b1;
                        end
                        else if (rd_full == 5'd2) begin
                            instr = {addi16sp_imm, 5'd2, 3'b000, 5'd2, 7'b0010011};
                        end
                        else begin
                            // rd=0 with nzimm!=0 is HINT -> lui x0, imm
                            instr = {lui_imm, rd_full, 7'b0110111};
                        end
                    end

                    3'b100: begin
                        case (parcel[11:10])
                            2'b00: begin
                                // C.SRLI (RV32 requires bit 12 == 0; shamt == 0 is HINT)
                                if (parcel[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr = {7'b0000000, parcel[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                                end
                            end

                            2'b01: begin
                                // C.SRAI (RV32 requires bit 12 == 0; shamt == 0 is HINT)
                                if (parcel[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr = {7'b0100000, parcel[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                                end
                            end

                            2'b10: begin
                                // C.ANDI
                                instr = {ci_imm, rs1_p, 3'b111, rs1_p, 7'b0010011};
                            end

                            2'b11: begin
                                if (!parcel[12]) begin
                                    case (parcel[6:5])
                                        2'b00: begin
                                            // C.SUB
                                            instr = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011};
                                        end

                                        2'b01: begin
                                            // C.XOR
                                            instr = {7'b0000000, rs2_p, rs1_p, 3'b100, rs1_p, 7'b0110011};
                                        end

                                        2'b10: begin
                                            // C.OR
                                            instr = {7'b0000000, rs2_p, rs1_p, 3'b110, rs1_p, 7'b0110011};
                                        end

                                        2'b11: begin
                                            // C.AND
                                            instr = {7'b0000000, rs2_p, rs1_p, 3'b111, rs1_p, 7'b0110011};
                                        end
                                    endcase
                                end
                                else begin
                                    // Zcb unary and C.MUL encodings (parcel[12] == 1)
                                    case (parcel[6:5])
                                        2'b10: begin
                                            // C.MUL
                                            instr = {7'b0000001, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011};
                                        end

                                        2'b11: begin
                                            case (parcel[4:2])
                                                3'b000: begin
                                                    // C.ZEXT.B -> andi rs1', rs1', 255
                                                    instr = {12'h0ff, rs1_p, 3'b111, rs1_p, 7'b0010011};
                                                end

                                                3'b001: begin
                                                    // C.SEXT.B -> sext.b rs1', rs1'
                                                    instr = {12'h604, rs1_p, 3'b001, rs1_p, 7'b0010011};
                                                end

                                                3'b010: begin
                                                    // C.ZEXT.H -> zext.h rs1', rs1' (RV32 encoding)
                                                    instr = {7'b0000100, 5'd0, rs1_p, 3'b100, rs1_p, 7'b0110011};
                                                end

                                                3'b011: begin
                                                    // C.SEXT.H -> sext.h rs1', rs1'
                                                    instr = {12'h605, rs1_p, 3'b001, rs1_p, 7'b0010011};
                                                end

                                                3'b101: begin
                                                    // C.NOT -> xori rs1', rs1', -1
                                                    instr = {12'hfff, rs1_p, 3'b100, rs1_p, 7'b0010011};
                                                end

                                                default: begin
                                                    illegal = 1'b1;
                                                end
                                            endcase
                                        end

                                        default: begin
                                            illegal = 1'b1;
                                        end
                                    endcase
                                end
                            end
                        endcase
                    end

                    3'b101: begin
                        // C.J
                        instr = {cj_imm[20], cj_imm[10:1], cj_imm[11], cj_imm[19:12], 5'd0, 7'b1101111};
                    end

                    3'b110: begin
                        // C.BEQZ
                        instr = {cb_imm[12], cb_imm[10:5], 5'd0, rs1_p, 3'b000, cb_imm[4:1], cb_imm[11], 7'b1100011};
                    end

                    3'b111: begin
                        // C.BNEZ
                        instr = {cb_imm[12], cb_imm[10:5], 5'd0, rs1_p, 3'b001, cb_imm[4:1], cb_imm[11], 7'b1100011};
                    end
                endcase
            end

            2'b10: begin
                case (funct3)
                    3'b000: begin
                        // C.SLLI (RV32 requires bit 12 == 0; rd=0 or shamt=0 are HINTs)
                        if (parcel[12]) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr = {7'b0000000, parcel[6:2], rd_full, 3'b001, rd_full, 7'b0010011};
                        end
                    end

                    3'b001: begin
                        // C.FLDSP
                        instr = {fldsp_imm, 5'd2, 3'b011, rd_full, 7'b0000111};
                    end

                    3'b010: begin
                        // C.LWSP (rd == 0 is reserved/illegal)
                        if (rd_full == 5'd0) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr = {lwsp_imm, 5'd2, 3'b010, rd_full, 7'b0000011};
                        end
                    end

                    3'b011: begin
                        // C.FLWSP (RV32F)
                        instr = {lwsp_imm, 5'd2, 3'b010, rd_full, 7'b0000111};
                    end

                    3'b100: begin
                        if (!parcel[12]) begin
                            if (rs2_full == 5'd0) begin
                                // C.JR (rs1 == 0 is reserved/illegal)
                                if (rd_full == 5'd0) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr = {12'd0, rd_full, 3'b000, 5'd0, 7'b1100111};
                                end
                            end
                            else begin
                                // C.MV (rd=0 with rs2!=0 is HINT -> add x0, x0, rs2)
                                instr = {7'b0000000, rs2_full, 5'd0, 3'b000, rd_full, 7'b0110011};
                            end
                        end
                        else begin
                            if (rd_full == 5'd0 && rs2_full == 5'd0) begin
                                // C.EBREAK
                                instr = 32'h0010_0073;
                            end
                            else if (rs2_full == 5'd0) begin
                                // C.JALR
                                instr = {12'd0, rd_full, 3'b000, 5'd1, 7'b1100111};
                            end
                            else begin
                                // C.ADD (rd=0 with rs2!=0 is HINT -> add x0, x0, rs2)
                                instr = {7'b0000000, rs2_full, rd_full, 3'b000, rd_full, 7'b0110011};
                            end
                        end
                    end

                    3'b101: begin
                        // C.FSDSP
                        instr = {fsdsp_imm[11:5], rs2_full, 5'd2, 3'b011, fsdsp_imm[4:0], 7'b0100111};
                    end

                    3'b110: begin
                        // C.SWSP
                        instr = {swsp_imm[11:5], rs2_full, 5'd2, 3'b010, swsp_imm[4:0], 7'b0100011};
                    end

                    3'b111: begin
                        // C.FSWSP (RV32F)
                        instr = {swsp_imm[11:5], rs2_full, 5'd2, 3'b010, swsp_imm[4:0], 7'b0100111};
                    end
                endcase
            end

            default: begin
                // Not a compressed parcel (bits 1:0 == 2'b11)
                illegal = 1'b1;
            end
        endcase
    end
endmodule
