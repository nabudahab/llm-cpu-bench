`ifndef APEX_RVC_EXPAND_SV
`define APEX_RVC_EXPAND_SV

// Combinational RV32C decompressor covering Zca, Zcf and Zcd.
// Expands a 16-bit parcel (bits [1:0] != 2'b11) into its equivalent 32-bit
// RV32IFD instruction. Sets illegal=1 for reserved or invalid encodings;
// valid HINT encodings expand to NOP (addi x0, x0, 0).
module apex_rvc_expand (
    input  logic [15:0] cinstr,
    output logic [31:0] instr,
    output logic        illegal
);
    localparam logic [31:0] NOP = 32'h0000_0013;

    logic [4:0]  rd_full;
    logic [4:0]  rs2_full;
    logic [4:0]  rd_p;
    logic [4:0]  rs1_p;
    logic [4:0]  rs2_p;
    logic [9:0]  nzuimm_4spn;
    logic [7:0]  uimm_fld;
    logic [6:0]  uimm_lw;
    logic [11:0] uimm_fsd;
    logic [11:0] uimm_sw;
    logic [11:0] imm_ci;
    logic [20:1] off_cj;
    logic [11:0] imm_16sp;
    logic [5:0]  raw_lui;
    logic [12:1] off_cb;
    logic [11:0] uimm_fldsp;
    logic [11:0] uimm_lwsp;
    logic [11:0] uimm_fsdsp;
    logic [11:0] uimm_swsp;

    assign rd_full     = cinstr[11:7];
    assign rs2_full    = cinstr[6:2];
    assign rd_p        = {2'b01, cinstr[4:2]};
    assign rs1_p       = {2'b01, cinstr[9:7]};
    assign rs2_p       = {2'b01, cinstr[4:2]};
    assign nzuimm_4spn = {cinstr[10:7], cinstr[12:11], cinstr[5], cinstr[6], 2'b00};
    assign uimm_fld    = {cinstr[6:5], cinstr[12:10], 3'b000};
    assign uimm_lw     = {cinstr[5], cinstr[12:10], cinstr[6], 2'b00};
    assign uimm_fsd    = {4'b0000, cinstr[6:5], cinstr[12:10], 3'b000};
    assign uimm_sw     = {5'b00000, cinstr[5], cinstr[12:10], cinstr[6], 2'b00};
    assign imm_ci      = {{7{cinstr[12]}}, cinstr[6:2]};
    assign off_cj      = {{9{cinstr[12]}}, cinstr[12], cinstr[8], cinstr[10:9],
                          cinstr[6], cinstr[7], cinstr[2], cinstr[11], cinstr[5:3]};
    assign imm_16sp    = {{3{cinstr[12]}}, cinstr[4:3], cinstr[5], cinstr[2], cinstr[6], 4'b0000};
    assign raw_lui     = {cinstr[12], cinstr[6:2]};
    assign off_cb      = {{4{cinstr[12]}}, cinstr[12], cinstr[6:5], cinstr[2],
                          cinstr[11:10], cinstr[4:3]};
    assign uimm_fldsp  = {3'b000, cinstr[4:2], cinstr[12], cinstr[6:5], 3'b000};
    assign uimm_lwsp   = {4'b0000, cinstr[3:2], cinstr[12], cinstr[6:4], 2'b00};
    assign uimm_fsdsp  = {3'b000, cinstr[9:7], cinstr[12:10], 3'b000};
    assign uimm_swsp   = {4'b0000, cinstr[8:7], cinstr[12:9], 2'b00};

    always_comb begin
        instr   = NOP;
        illegal = 1'b0;

        case (cinstr[1:0])
            2'b00: begin
                case (cinstr[15:13])
                    3'b000: begin
                        if (nzuimm_4spn == 10'd0) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr = {2'b00, nzuimm_4spn, 5'd2, 3'b000, rd_p, 7'b0010011};
                        end
                    end

                    3'b001: begin
                        instr = {4'b0000, uimm_fld, rs1_p, 3'b011, rd_p, 7'b0000111};
                    end

                    3'b010: begin
                        instr = {5'b00000, uimm_lw, rs1_p, 3'b010, rd_p, 7'b0000011};
                    end

                    3'b011: begin
                        instr = {5'b00000, uimm_lw, rs1_p, 3'b010, rd_p, 7'b0000111};
                    end

                    3'b100: begin
                        illegal = 1'b1;
                    end

                    3'b101: begin
                        instr = {uimm_fsd[11:5], rs2_p, rs1_p, 3'b011, uimm_fsd[4:0], 7'b0100111};
                    end

                    3'b110: begin
                        instr = {uimm_sw[11:5], rs2_p, rs1_p, 3'b010, uimm_sw[4:0], 7'b0100011};
                    end

                    3'b111: begin
                        instr = {uimm_sw[11:5], rs2_p, rs1_p, 3'b010, uimm_sw[4:0], 7'b0100111};
                    end
                endcase
            end

            2'b01: begin
                case (cinstr[15:13])
                    3'b000: begin
                        instr = (rd_full == 5'd0) ? NOP : {imm_ci, rd_full, 3'b000, rd_full, 7'b0010011};
                    end

                    3'b001: begin
                        instr = {off_cj[20], off_cj[10:1], off_cj[11], off_cj[19:12], 5'd1, 7'b1101111};
                    end

                    3'b010: begin
                        instr = (rd_full == 5'd0) ? NOP : {imm_ci, 5'd0, 3'b000, rd_full, 7'b0010011};
                    end

                    3'b011: begin
                        if (rd_full == 5'd2) begin
                            if (imm_16sp == 12'd0) begin
                                illegal = 1'b1;
                            end
                            else begin
                                instr = {imm_16sp, 5'd2, 3'b000, 5'd2, 7'b0010011};
                            end
                        end
                        else begin
                            if (raw_lui == 6'd0) begin
                                illegal = 1'b1;
                            end
                            else begin
                                instr = (rd_full == 5'd0) ? NOP :
                                    {{{15{cinstr[12]}}, cinstr[6:2]}, rd_full, 7'b0110111};
                            end
                        end
                    end

                    3'b100: begin
                        case (cinstr[11:10])
                            2'b00: begin
                                if (cinstr[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr = {7'b0000000, cinstr[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                                end
                            end

                            2'b01: begin
                                if (cinstr[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr = {7'b0100000, cinstr[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                                end
                            end

                            2'b10: begin
                                instr = {imm_ci, rs1_p, 3'b111, rs1_p, 7'b0010011};
                            end

                            2'b11: begin
                                if (cinstr[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    case (cinstr[6:5])
                                        2'b00: begin
                                            instr = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011};
                                        end
                                        2'b01: begin
                                            instr = {7'b0000000, rs2_p, rs1_p, 3'b100, rs1_p, 7'b0110011};
                                        end
                                        2'b10: begin
                                            instr = {7'b0000000, rs2_p, rs1_p, 3'b110, rs1_p, 7'b0110011};
                                        end
                                        2'b11: begin
                                            instr = {7'b0000000, rs2_p, rs1_p, 3'b111, rs1_p, 7'b0110011};
                                        end
                                    endcase
                                end
                            end
                        endcase
                    end

                    3'b101: begin
                        instr = {off_cj[20], off_cj[10:1], off_cj[11], off_cj[19:12], 5'd0, 7'b1101111};
                    end

                    3'b110: begin
                        instr = {off_cb[12], off_cb[10:5], 5'd0, rs1_p, 3'b000, off_cb[4:1], off_cb[11], 7'b1100011};
                    end

                    3'b111: begin
                        instr = {off_cb[12], off_cb[10:5], 5'd0, rs1_p, 3'b001, off_cb[4:1], off_cb[11], 7'b1100011};
                    end
                endcase
            end

            2'b10: begin
                case (cinstr[15:13])
                    3'b000: begin
                        if (cinstr[12]) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr = (rd_full == 5'd0) ? NOP :
                                {7'b0000000, cinstr[6:2], rd_full, 3'b001, rd_full, 7'b0010011};
                        end
                    end

                    3'b001: begin
                        instr = {uimm_fldsp, 5'd2, 3'b011, rd_full, 7'b0000111};
                    end

                    3'b010: begin
                        if (rd_full == 5'd0) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr = {uimm_lwsp, 5'd2, 3'b010, rd_full, 7'b0000011};
                        end
                    end

                    3'b011: begin
                        instr = {uimm_lwsp, 5'd2, 3'b010, rd_full, 7'b0000111};
                    end

                    3'b100: begin
                        if (!cinstr[12]) begin
                            if (rs2_full == 5'd0) begin
                                if (rd_full == 5'd0) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr = {12'd0, rd_full, 3'b000, 5'd0, 7'b1100111};
                                end
                            end
                            else begin
                                instr = (rd_full == 5'd0) ? NOP :
                                    {7'b0000000, rs2_full, 5'd0, 3'b000, rd_full, 7'b0110011};
                            end
                        end
                        else begin
                            if (rs2_full == 5'd0) begin
                                if (rd_full == 5'd0) begin
                                    instr = 32'h0010_0073;
                                end
                                else begin
                                    instr = {12'd0, rd_full, 3'b000, 5'd1, 7'b1100111};
                                end
                            end
                            else begin
                                instr = (rd_full == 5'd0) ? NOP :
                                    {7'b0000000, rs2_full, rd_full, 3'b000, rd_full, 7'b0110011};
                            end
                        end
                    end

                    3'b101: begin
                        instr = {uimm_fsdsp[11:5], rs2_full, 5'd2, 3'b011, uimm_fsdsp[4:0], 7'b0100111};
                    end

                    3'b110: begin
                        instr = {uimm_swsp[11:5], rs2_full, 5'd2, 3'b010, uimm_swsp[4:0], 7'b0100011};
                    end

                    3'b111: begin
                        instr = {uimm_swsp[11:5], rs2_full, 5'd2, 3'b010, uimm_swsp[4:0], 7'b0100111};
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
