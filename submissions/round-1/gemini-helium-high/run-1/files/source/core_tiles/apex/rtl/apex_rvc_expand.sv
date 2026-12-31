`ifndef APEX_RVC_EXPAND_SV
`define APEX_RVC_EXPAND_SV
`include "riscv_pkg.vh"

// Combinational RV32C (16-bit compressed) to canonical RV32IMAFDC 32-bit expander.
// When parcel[1:0] == 2'b11, is_comp is 0 and inst_out/illegal are unused.
// Expanding early lets decode, issue, execute, and dual-issue treat all instructions uniformly.
module apex_rvc_expand #(
    parameter bit HAS_F = 1'b0,
    parameter bit HAS_D = 1'b0
) (
    input  logic [15:0] parcel,
    output logic [31:0] inst_out,
    output logic        is_comp,
    output logic        illegal
);
    logic [1:0] op;
    logic [2:0] funct3;
    logic [4:0] rd_full;
    logic [4:0] rs2_full;
    logic [4:0] rd_prime;
    logic [4:0] rs2_prime;
    logic [5:0] ci_imm6;

    assign op       = parcel[1:0];
    assign funct3   = parcel[15:13];
    assign rd_full  = parcel[11:7];
    assign rs2_full = parcel[6:2];
    assign rd_prime = {2'b01, parcel[9:7]};
    assign rs2_prime = {2'b01, parcel[4:2]};
    assign ci_imm6  = {parcel[12], parcel[6:2]};
    assign is_comp  = (op != 2'b11);

    always_comb begin
        inst_out = 32'h00000013; // NOP default
        illegal  = 1'b0;

        case ({op, funct3})
            // Quadrant 0
            // C.ADDI4SPN: addi rd', x2, nzuimm
            5'b00_000: begin
                logic [9:0] nzuimm;
                nzuimm = {parcel[10:7], parcel[12:11], parcel[5], parcel[6], 2'b00};
                if (nzuimm == 10'd0) begin
                    illegal = 1'b1;
                end
                inst_out = {2'b00, nzuimm, 5'd2, 3'b000, rs2_prime, 7'b0010011};
            end

            // C.FLD: fld frd', uimm(rs1')
            5'b00_001: begin
                if (HAS_D) begin
                    logic [7:0] uimm;
                    uimm = {parcel[6:5], parcel[12:10], 3'b000};
                    inst_out = {4'b0000, uimm, rd_prime, 3'b011, rs2_prime, 7'b0000111};
                end
                else begin
                    illegal = 1'b1;
                end
            end

            // C.LW: lw rd', uimm(rs1')
            5'b00_010: begin
                logic [6:0] uimm;
                uimm = {parcel[5], parcel[12:10], parcel[6], 2'b00};
                inst_out = {5'b00000, uimm, rd_prime, 3'b010, rs2_prime, 7'b0000011};
            end

            // C.FLW: flw frd', uimm(rs1')
            5'b00_011: begin
                if (HAS_F) begin
                    logic [6:0] uimm;
                    uimm = {parcel[5], parcel[12:10], parcel[6], 2'b00};
                    inst_out = {5'b00000, uimm, rd_prime, 3'b010, rs2_prime, 7'b0000111};
                end
                else begin
                    illegal = 1'b1;
                end
            end

            // C.FSD: fsd frs2', uimm(rs1')
            5'b00_101: begin
                if (HAS_D) begin
                    logic [7:0] uimm;
                    uimm = {parcel[6:5], parcel[12:10], 3'b000};
                    inst_out = {4'b0000, uimm[7:5], rs2_prime, rd_prime, 3'b011, uimm[4:0], 7'b0100111};
                end
                else begin
                    illegal = 1'b1;
                end
            end

            // C.SW: sw rs2', uimm(rs1')
            5'b00_110: begin
                logic [6:0] uimm;
                uimm = {parcel[5], parcel[12:10], parcel[6], 2'b00};
                inst_out = {5'b00000, uimm[6:5], rs2_prime, rd_prime, 3'b010, uimm[4:0], 7'b0100011};
            end

            // C.FSW: fsw frs2', uimm(rs1')
            5'b00_111: begin
                if (HAS_F) begin
                    logic [6:0] uimm;
                    uimm = {parcel[5], parcel[12:10], parcel[6], 2'b00};
                    inst_out = {5'b00000, uimm[6:5], rs2_prime, rd_prime, 3'b010, uimm[4:0], 7'b0100111};
                end
                else begin
                    illegal = 1'b1;
                end
            end

            // Quadrant 1
            // C.ADDI / C.NOP: addi rd, rd, imm
            5'b01_000: begin
                logic [11:0] imm;
                imm = {{6{parcel[12]}}, ci_imm6};
                inst_out = {imm, rd_full, 3'b000, rd_full, 7'b0010011};
            end

            // C.JAL: jal x1, offset
            5'b01_001: begin
                logic [20:0] imm;
                imm = {{10{parcel[12]}}, parcel[8], parcel[10:9], parcel[6], parcel[7],
                       parcel[2], parcel[11], parcel[5:3], 1'b0};
                inst_out = {imm[20], imm[10:1], imm[11], imm[19:12], 5'd1, 7'b1101111};
            end

            // C.LI: addi rd, x0, imm
            5'b01_010: begin
                logic [11:0] imm;
                imm = {{6{parcel[12]}}, ci_imm6};
                inst_out = {imm, 5'd0, 3'b000, rd_full, 7'b0010011};
            end

            // C.ADDI16SP (rd==2) / C.LUI (rd!=2)
            5'b01_011: begin
                if (ci_imm6 == 6'd0) begin
                    illegal = 1'b1;
                end
                if (rd_full == 5'd2) begin
                    logic [11:0] imm;
                    imm = {{3{parcel[12]}}, parcel[4:3], parcel[5], parcel[2], parcel[6], 4'b0000};
                    inst_out = {imm, 5'd2, 3'b000, 5'd2, 7'b0010011};
                end
                else begin
                    logic [19:0] imm;
                    imm = {{14{parcel[12]}}, ci_imm6};
                    inst_out = {imm, rd_full, 7'b0110111};
                end
            end

            // C.SRLI, C.SRAI, C.ANDI, C.SUB, C.XOR, C.OR, C.AND
            5'b01_100: begin
                case (parcel[11:10])
                    2'b00: begin // C.SRLI
                        if (parcel[12]) begin
                            illegal = 1'b1;
                        end
                        inst_out = {7'b0000000, parcel[6:2], rd_prime, 3'b101, rd_prime, 7'b0010011};
                    end

                    2'b01: begin // C.SRAI
                        if (parcel[12]) begin
                            illegal = 1'b1;
                        end
                        inst_out = {7'b0100000, parcel[6:2], rd_prime, 3'b101, rd_prime, 7'b0010011};
                    end

                    2'b10: begin // C.ANDI
                        logic [11:0] imm;
                        imm = {{6{parcel[12]}}, ci_imm6};
                        inst_out = {imm, rd_prime, 3'b111, rd_prime, 7'b0010011};
                    end

                    default: begin // C.SUB / C.XOR / C.OR / C.AND
                        if (parcel[12]) begin
                            illegal = 1'b1;
                        end
                        case (parcel[6:5])
                            2'b00: begin // C.SUB
                                inst_out = {7'b0100000, rs2_prime, rd_prime, 3'b000, rd_prime, 7'b0110011};
                            end

                            2'b01: begin // C.XOR
                                inst_out = {7'b0000000, rs2_prime, rd_prime, 3'b100, rd_prime, 7'b0110011};
                            end

                            2'b10: begin // C.OR
                                inst_out = {7'b0000000, rs2_prime, rd_prime, 3'b110, rd_prime, 7'b0110011};
                            end

                            default: begin // C.AND
                                inst_out = {7'b0000000, rs2_prime, rd_prime, 3'b111, rd_prime, 7'b0110011};
                            end
                        endcase
                    end
                endcase
            end

            // C.J: jal x0, offset
            5'b01_101: begin
                logic [20:0] imm;
                imm = {{10{parcel[12]}}, parcel[8], parcel[10:9], parcel[6], parcel[7],
                       parcel[2], parcel[11], parcel[5:3], 1'b0};
                inst_out = {imm[20], imm[10:1], imm[11], imm[19:12], 5'd0, 7'b1101111};
            end

            // C.BEQZ / C.BNEZ
            5'b01_110, 5'b01_111: begin
                logic [12:0] imm;
                imm = {{5{parcel[12]}}, parcel[6:5], parcel[2], parcel[11:10], parcel[4:3], 1'b0};
                inst_out = {imm[12], imm[10:5], 5'd0, rd_prime, {2'b00, parcel[13]}, imm[4:1], imm[11], 7'b1100011};
            end

            // Quadrant 2
            // C.SLLI: slli rd, rd, shamt
            5'b10_000: begin
                if (parcel[12]) begin
                    illegal = 1'b1;
                end
                inst_out = {7'b0000000, parcel[6:2], rd_full, 3'b001, rd_full, 7'b0010011};
            end

            // C.FLDSP: fld frd, uimm(x2)
            5'b10_001: begin
                if (HAS_D) begin
                    logic [8:0] uimm;
                    uimm = {parcel[4:2], parcel[12], parcel[6:5], 3'b000};
                    inst_out = {3'b000, uimm, 5'd2, 3'b011, rd_full, 7'b0000111};
                end
                else begin
                    illegal = 1'b1;
                end
            end

            // C.LWSP: lw rd, uimm(x2)
            5'b10_010: begin
                logic [7:0] uimm;
                uimm = {parcel[3:2], parcel[12], parcel[6:4], 2'b00};
                if (rd_full == 5'd0) begin
                    illegal = 1'b1;
                end
                inst_out = {4'b0000, uimm, 5'd2, 3'b010, rd_full, 7'b0000011};
            end

            // C.FLWSP: flw frd, uimm(x2)
            5'b10_011: begin
                if (HAS_F) begin
                    logic [7:0] uimm;
                    uimm = {parcel[3:2], parcel[12], parcel[6:4], 2'b00};
                    inst_out = {4'b0000, uimm, 5'd2, 3'b010, rd_full, 7'b0000111};
                end
                else begin
                    illegal = 1'b1;
                end
            end

            // C.JR, C.MV, C.EBREAK, C.JALR, C.ADD
            5'b10_100: begin
                if (rs2_full == 5'd0) begin
                    if (parcel[12] && rd_full == 5'd0) begin
                        // C.EBREAK
                        inst_out = 32'h00100073;
                    end
                    else begin
                        if (rd_full == 5'd0) begin
                            illegal = 1'b1;
                        end
                        // C.JR (rd=0) / C.JALR (rd=1)
                        inst_out = {12'd0, rd_full, 3'b000, {4'b0000, parcel[12]}, 7'b1100111};
                    end
                end
                else begin
                    if (!parcel[12]) begin
                        // C.MV: add rd, x0, rs2
                        inst_out = {7'b0000000, rs2_full, 5'd0, 3'b000, rd_full, 7'b0110011};
                    end
                    else begin
                        // C.ADD: add rd, rd, rs2
                        inst_out = {7'b0000000, rs2_full, rd_full, 3'b000, rd_full, 7'b0110011};
                    end
                end
            end

            // C.FSDSP: fsd frs2, uimm(x2)
            5'b10_101: begin
                if (HAS_D) begin
                    logic [8:0] uimm;
                    uimm = {parcel[9:7], parcel[12:10], 3'b000};
                    inst_out = {3'b000, uimm[8:5], rs2_full, 5'd2, 3'b011, uimm[4:0], 7'b0100111};
                end
                else begin
                    illegal = 1'b1;
                end
            end

            // C.SWSP: sw rs2, uimm(x2)
            5'b10_110: begin
                logic [7:0] uimm;
                uimm = {parcel[8:7], parcel[12:9], 2'b00};
                inst_out = {4'b0000, uimm[7:5], rs2_full, 5'd2, 3'b010, uimm[4:0], 7'b0100011};
            end

            // C.FSWSP: fsw frs2, uimm(x2)
            5'b10_111: begin
                if (HAS_F) begin
                    logic [7:0] uimm;
                    uimm = {parcel[8:7], parcel[12:9], 2'b00};
                    inst_out = {4'b0000, uimm[7:5], rs2_full, 5'd2, 3'b010, uimm[4:0], 7'b0100111};
                end
                else begin
                    illegal = 1'b1;
                end
            end

            default: begin
                illegal = 1'b1;
            end
        endcase
    end
endmodule
`endif
