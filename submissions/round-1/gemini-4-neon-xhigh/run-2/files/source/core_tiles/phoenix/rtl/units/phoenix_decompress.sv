`ifndef PHOENIX_DECOMPRESS_SV
`define PHOENIX_DECOMPRESS_SV

// Combinational 16-bit RV32C (Zca + Zcf + Zcd + Zcb) decompressor.
// Expands valid 16-bit parcels into canonical 32-bit RISC-V instructions.
// Invalid/reserved 16-bit encodings assert illegal=1.
module phoenix_decompress (
    input  logic [15:0] parcel,
    output logic [31:0] instr32,
    output logic        illegal
);
    logic [1:0] op;
    logic [2:0] funct3;
    logic [4:0] rd_rs1;
    logic [4:0] rs2;
    logic [4:0] rd_p;
    logic [4:0] rs1_p;
    logic [4:0] rs2_p;

    assign op     = parcel[1:0];
    assign funct3 = parcel[15:13];
    assign rd_rs1 = parcel[11:7];
    assign rs2    = parcel[6:2];
    assign rd_p   = {2'b01, parcel[4:2]};
    assign rs1_p  = {2'b01, parcel[9:7]};
    assign rs2_p  = {2'b01, parcel[4:2]};

    // Immediate builders for each RVC format.
    logic [31:0] imm_addi4spn;
    logic [31:0] imm_lw_sw;
    logic [31:0] imm_ld_sd;
    logic [31:0] imm_ci;
    logic [31:0] imm_addi16sp;
    logic [31:0] imm_lui;
    logic [31:0] imm_cj;
    logic [31:0] imm_cb;
    logic [31:0] imm_lwsp;
    logic [31:0] imm_ldsp;
    logic [31:0] imm_swsp;
    logic [31:0] imm_sdsp;
    logic [31:0] imm_zcb_b;
    logic [31:0] imm_zcb_h;

    assign imm_addi4spn = {22'b0, parcel[10:7], parcel[12:11], parcel[5], parcel[6], 2'b00};
    assign imm_lw_sw    = {25'b0, parcel[5], parcel[12:10], parcel[6], 2'b00};
    assign imm_ld_sd    = {24'b0, parcel[6:5], parcel[12:10], 3'b000};
    assign imm_ci       = {{27{parcel[12]}}, parcel[6:2]};
    assign imm_addi16sp = {{23{parcel[12]}}, parcel[4:3], parcel[5], parcel[2], parcel[6], 4'b0000};
    assign imm_lui      = {{15{parcel[12]}}, parcel[6:2], 12'b0};
    assign imm_cj       = {{21{parcel[12]}}, parcel[8], parcel[10:9], parcel[6], parcel[7], parcel[2], parcel[11], parcel[5:3], 1'b0};
    assign imm_cb       = {{24{parcel[12]}}, parcel[6:5], parcel[2], parcel[11:10], parcel[4:3], 1'b0};
    assign imm_lwsp     = {24'b0, parcel[3:2], parcel[12], parcel[6:4], 2'b00};
    assign imm_ldsp     = {23'b0, parcel[4:2], parcel[12], parcel[6:5], 3'b000};
    assign imm_swsp     = {24'b0, parcel[8:7], parcel[12:9], 2'b00};
    assign imm_sdsp     = {23'b0, parcel[9:7], parcel[12:10], 3'b000};
    assign imm_zcb_b    = {30'b0, parcel[5], parcel[6]};
    assign imm_zcb_h    = {30'b0, parcel[5], 1'b0};

    // Helper functions to pack canonical 32-bit encodings.
    function automatic logic [31:0] enc_i(input logic [11:0] imm, input logic [4:0] r1, input logic [2:0] f3, input logic [4:0] rd, input logic [6:0] opc);
        return {imm, r1, f3, rd, opc};
    endfunction

    function automatic logic [31:0] enc_s(input logic [11:0] imm, input logic [4:0] r2, input logic [4:0] r1, input logic [2:0] f3, input logic [6:0] opc);
        return {imm[11:5], r2, r1, f3, imm[4:0], opc};
    endfunction

    function automatic logic [31:0] enc_r(input logic [6:0] f7, input logic [4:0] r2, input logic [4:0] r1, input logic [2:0] f3, input logic [4:0] rd, input logic [6:0] opc);
        return {f7, r2, r1, f3, rd, opc};
    endfunction

    function automatic logic [31:0] enc_b(input logic [12:0] imm, input logic [4:0] r2, input logic [4:0] r1, input logic [2:0] f3);
        return {imm[12], imm[10:5], r2, r1, f3, imm[4:1], imm[11], 7'b1100011};
    endfunction

    function automatic logic [31:0] enc_j(input logic [20:0] imm, input logic [4:0] rd);
        return {imm[20], imm[10:1], imm[11], imm[19:12], rd, 7'b1101111};
    endfunction

    always_comb begin
        instr32 = 32'h0000_0013;
        illegal = 1'b0;

        case (op)
            // Quadrant 0
            2'b00: begin
                case (funct3)
                    // C.ADDI4SPN (imm==0 is illegal/UNIMP)
                    3'b000: begin
                        if (imm_addi4spn == 32'd0) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr32 = enc_i(imm_addi4spn[11:0], 5'd2, 3'b000, rd_p, 7'b0010011);
                        end
                    end

                    // C.FLD (Zcd)
                    3'b001: begin
                        instr32 = enc_i(imm_ld_sd[11:0], rs1_p, 3'b011, rd_p, 7'b0000111);
                    end

                    // C.LW
                    3'b010: begin
                        instr32 = enc_i(imm_lw_sw[11:0], rs1_p, 3'b010, rd_p, 7'b0000011);
                    end

                    // C.FLW (Zcf)
                    3'b011: begin
                        instr32 = enc_i(imm_lw_sw[11:0], rs1_p, 3'b010, rd_p, 7'b0000111);
                    end

                    // Zcb loads/stores: C.LBU, C.LHU, C.LH, C.SB, C.SH
                    3'b100: begin
                        case (parcel[12:10])
                            3'b000: begin // C.LBU
                                instr32 = enc_i(imm_zcb_b[11:0], rs1_p, 3'b100, rd_p, 7'b0000011);
                            end

                            3'b001: begin // C.LHU (bit 6 == 0) / C.LH (bit 6 == 1)
                                instr32 = enc_i(imm_zcb_h[11:0], rs1_p, parcel[6] ? 3'b001 : 3'b101, rd_p, 7'b0000011);
                            end

                            3'b010: begin // C.SB
                                instr32 = enc_s(imm_zcb_b[11:0], rs2_p, rs1_p, 3'b000, 7'b0100011);
                            end

                            3'b011: begin // C.SH (bit 6 must be 0)
                                if (parcel[6]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr32 = enc_s(imm_zcb_h[11:0], rs2_p, rs1_p, 3'b001, 7'b0100011);
                                end
                            end

                            default: begin
                                illegal = 1'b1;
                            end
                        endcase
                    end

                    // C.FSD (Zcd)
                    3'b101: begin
                        instr32 = enc_s(imm_ld_sd[11:0], rs2_p, rs1_p, 3'b011, 7'b0100111);
                    end

                    // C.SW
                    3'b110: begin
                        instr32 = enc_s(imm_lw_sw[11:0], rs2_p, rs1_p, 3'b010, 7'b0100011);
                    end

                    // C.FSW (Zcf)
                    3'b111: begin
                        instr32 = enc_s(imm_lw_sw[11:0], rs2_p, rs1_p, 3'b010, 7'b0100111);
                    end
                endcase
            end

            // Quadrant 1
            2'b01: begin
                case (funct3)
                    // C.NOP / C.ADDI (HINTs with rd==0 or imm==0 execute as valid addi)
                    3'b000: begin
                        instr32 = enc_i(imm_ci[11:0], rd_rs1, 3'b000, rd_rs1, 7'b0010011);
                    end

                    // C.JAL (RV32)
                    3'b001: begin
                        instr32 = enc_j(imm_cj[20:0], 5'd1);
                    end

                    // C.LI
                    3'b010: begin
                        instr32 = enc_i(imm_ci[11:0], 5'd0, 3'b000, rd_rs1, 7'b0010011);
                    end

                    // C.ADDI16SP (rd==2) / C.LUI (rd!=2)
                    3'b011: begin
                        if (rd_rs1 == 5'd2) begin
                            if (imm_addi16sp == 32'd0) begin
                                illegal = 1'b1;
                            end
                            else begin
                                instr32 = enc_i(imm_addi16sp[11:0], 5'd2, 3'b000, 5'd2, 7'b0010011);
                            end
                        end
                        else begin
                            if (imm_lui == 32'd0) begin
                                illegal = 1'b1;
                            end
                            else begin
                                instr32 = {imm_lui[31:12], rd_rs1, 7'b0110111};
                            end
                        end
                    end

                    // Arithmetic / Zcb ALU
                    3'b100: begin
                        case (parcel[11:10])
                            2'b00: begin // C.SRLI (bit 12 must be 0 on RV32)
                                if (parcel[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr32 = enc_i({7'b0000000, parcel[6:2]}, rs1_p, 3'b101, rs1_p, 7'b0010011);
                                end
                            end

                            2'b01: begin // C.SRAI (bit 12 must be 0 on RV32)
                                if (parcel[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr32 = enc_i({7'b0100000, parcel[6:2]}, rs1_p, 3'b101, rs1_p, 7'b0010011);
                                end
                            end

                            2'b10: begin // C.ANDI
                                instr32 = enc_i(imm_ci[11:0], rs1_p, 3'b111, rs1_p, 7'b0010011);
                            end

                            2'b11: begin
                                if (!parcel[12]) begin
                                    case (parcel[6:5])
                                        2'b00: begin // C.SUB
                                            instr32 = enc_r(7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011);
                                        end

                                        2'b01: begin // C.XOR
                                            instr32 = enc_r(7'b0000000, rs2_p, rs1_p, 3'b100, rs1_p, 7'b0110011);
                                        end

                                        2'b10: begin // C.OR
                                            instr32 = enc_r(7'b0000000, rs2_p, rs1_p, 3'b110, rs1_p, 7'b0110011);
                                        end

                                        2'b11: begin // C.AND
                                            instr32 = enc_r(7'b0000000, rs2_p, rs1_p, 3'b111, rs1_p, 7'b0110011);
                                        end
                                    endcase
                                end
                                else begin
                                    // Zcb: C.MUL, C.ZEXT.B, C.SEXT.B, C.ZEXT.H, C.SEXT.H, C.NOT
                                    case (parcel[6:5])
                                        2'b10: begin // C.MUL
                                            instr32 = enc_r(7'b0000001, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011);
                                        end

                                        2'b11: begin
                                            case (parcel[4:2])
                                                3'b000: begin // C.ZEXT.B -> andi rd', rd', 255
                                                    instr32 = enc_i(12'h0ff, rs1_p, 3'b111, rs1_p, 7'b0010011);
                                                end

                                                3'b001: begin // C.SEXT.B (Zbb)
                                                    instr32 = enc_i(12'h604, rs1_p, 3'b001, rs1_p, 7'b0010011);
                                                end

                                                3'b010: begin // C.ZEXT.H (Zbb on RV32: pack rd, rs1, x0)
                                                    instr32 = enc_r(7'b0000100, 5'd0, rs1_p, 3'b100, rs1_p, 7'b0110011);
                                                end

                                                3'b011: begin // C.SEXT.H (Zbb)
                                                    instr32 = enc_i(12'h605, rs1_p, 3'b001, rs1_p, 7'b0010011);
                                                end

                                                3'b101: begin // C.NOT -> xori rd', rd', -1
                                                    instr32 = enc_i(12'hfff, rs1_p, 3'b100, rs1_p, 7'b0010011);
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

                    // C.J
                    3'b101: begin
                        instr32 = enc_j(imm_cj[20:0], 5'd0);
                    end

                    // C.BEQZ
                    3'b110: begin
                        instr32 = enc_b(imm_cb[12:0], 5'd0, rs1_p, 3'b000);
                    end

                    // C.BNEZ
                    3'b111: begin
                        instr32 = enc_b(imm_cb[12:0], 5'd0, rs1_p, 3'b001);
                    end
                endcase
            end

            // Quadrant 2
            2'b10: begin
                case (funct3)
                    // C.SLLI (bit 12 must be 0 on RV32)
                    3'b000: begin
                        if (parcel[12]) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr32 = enc_i({7'b0000000, parcel[6:2]}, rd_rs1, 3'b001, rd_rs1, 7'b0010011);
                        end
                    end

                    // C.FLDSP (Zcd)
                    3'b001: begin
                        instr32 = enc_i(imm_ldsp[11:0], 5'd2, 3'b011, rd_rs1, 7'b0000111);
                    end

                    // C.LWSP (rd==0 is reserved)
                    3'b010: begin
                        if (rd_rs1 == 5'd0) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr32 = enc_i(imm_lwsp[11:0], 5'd2, 3'b010, rd_rs1, 7'b0000011);
                        end
                    end

                    // C.FLWSP (Zcf)
                    3'b011: begin
                        instr32 = enc_i(imm_lwsp[11:0], 5'd2, 3'b010, rd_rs1, 7'b0000111);
                    end

                    // C.JR / C.MV / C.EBREAK / C.JALR / C.ADD
                    3'b100: begin
                        if (!parcel[12]) begin
                            if (rs2 == 5'd0) begin
                                if (rd_rs1 == 5'd0) begin
                                    illegal = 1'b1;
                                end
                                else begin // C.JR
                                    instr32 = enc_i(12'd0, rd_rs1, 3'b000, 5'd0, 7'b1100111);
                                end
                            end
                            else begin // C.MV
                                instr32 = enc_r(7'b0000000, rs2, 5'd0, 3'b000, rd_rs1, 7'b0110011);
                            end
                        end
                        else begin
                            if (rs2 == 5'd0) begin
                                if (rd_rs1 == 5'd0) begin // C.EBREAK
                                    instr32 = 32'h0010_0073;
                                end
                                else begin // C.JALR
                                    instr32 = enc_i(12'd0, rd_rs1, 3'b000, 5'd1, 7'b1100111);
                                end
                            end
                            else begin // C.ADD
                                instr32 = enc_r(7'b0000000, rs2, rd_rs1, 3'b000, rd_rs1, 7'b0110011);
                            end
                        end
                    end

                    // C.FSDSP (Zcd)
                    3'b101: begin
                        instr32 = enc_s(imm_sdsp[11:0], rs2, 5'd2, 3'b011, 7'b0100111);
                    end

                    // C.SWSP
                    3'b110: begin
                        instr32 = enc_s(imm_swsp[11:0], rs2, 5'd2, 3'b010, 7'b0100011);
                    end

                    // C.FSWSP (Zcf)
                    3'b111: begin
                        instr32 = enc_s(imm_swsp[11:0], rs2, 5'd2, 3'b010, 7'b0100111);
                    end
                endcase
            end

            default: begin
                illegal = 1'b1;
            end
        endcase
    end
endmodule
`endif
