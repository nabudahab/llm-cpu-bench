`ifndef NOVA_DECOMPRESS
`define NOVA_DECOMPRESS
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Combinational RV32C + Zcb + Zcf + Zcd decompressor. Maps a 16-bit parcel to
// its exact 32-bit instruction encoding (plus illegal/ebreak flags).
module nova_decompress #(
    parameter bit E_EXTENSION = core_uarch_pkg::E_EXTENSION,
    parameter bit M_EXTENSION = core_uarch_pkg::M_EXTENSION,
    parameter bit B_EXTENSION = core_uarch_pkg::B_EXTENSION,
    parameter bit ZCB_EXTENSION = core_uarch_pkg::ZCB_EXTENSION,
    parameter bit F_EXTENSION = core_uarch_pkg::F_EXTENSION,
    parameter bit D_EXTENSION = core_uarch_pkg::D_EXTENSION
) (
    input  logic [15:0] parcel,
    output riscv_pkg::word_t expanded,
    output logic illegal,
    output logic ebreak
);
    import riscv_pkg::*;

    localparam regidx_t RA = 5'd1;
    localparam regidx_t SP = 5'd2;

    function automatic word_t enc_r(input logic [6:0] f7, input regidx_t rs2, input regidx_t rs1, input logic [2:0] f3, input regidx_t rd, input logic [6:0] opc);
        return {f7, rs2, rs1, f3, rd, opc};
    endfunction
    function automatic word_t enc_i(input logic [11:0] imm, input regidx_t rs1, input logic [2:0] f3, input regidx_t rd, input logic [6:0] opc);
        return {imm, rs1, f3, rd, opc};
    endfunction
    function automatic word_t enc_s(input logic [11:0] imm, input regidx_t rs2, input regidx_t rs1, input logic [2:0] f3, input logic [6:0] opc);
        return {imm[11:5], rs2, rs1, f3, imm[4:0], opc};
    endfunction
    function automatic word_t enc_b(input logic [12:0] imm, input regidx_t rs2, input regidx_t rs1, input logic [2:0] f3);
        return {imm[12], imm[10:5], rs2, rs1, f3, imm[4:1], imm[11], 7'b1100011};
    endfunction
    function automatic word_t enc_j(input logic [20:0] imm, input regidx_t rd);
        return {imm[20], imm[10:1], imm[11], imm[19:12], rd, 7'b1101111};
    endfunction

    regidx_t full_rd;
    regidx_t full_rs2;
    regidx_t prime_rs1;
    regidx_t prime_rs2;
    logic [5:0] ci_imm;
    logic [11:0] ci_sext;
    logic [20:0] cj_imm;
    logic [12:0] cb_imm;
    logic uses_full_rd;
    logic uses_full_rs2;

    assign full_rd   = parcel[11:7];
    assign full_rs2  = parcel[6:2];
    assign prime_rs1 = {2'b01, parcel[9:7]};
    assign prime_rs2 = {2'b01, parcel[4:2]};
    assign ci_imm    = {parcel[12], parcel[6:2]};
    assign ci_sext   = {{7{parcel[12]}}, parcel[6:2]};
    assign cj_imm    = {{10{parcel[12]}}, parcel[8], parcel[10:9], parcel[6], parcel[7], parcel[2], parcel[11], parcel[5:3], 1'b0};
    assign cb_imm    = {{5{parcel[12]}}, parcel[6:5], parcel[2], parcel[11:10], parcel[4:3], 1'b0};

    always_comb begin
        expanded      = 32'h00000013; // nop default
        illegal       = 1'b0;
        ebreak        = 1'b0;
        uses_full_rd  = 1'b0;
        uses_full_rs2 = 1'b0;

        case ({parcel[1:0], parcel[15:13]})
            // c.addi4spn
            5'b00_000: begin
                illegal  = (parcel[12:5] == 8'b0);
                expanded = enc_i({2'b00, parcel[10:7], parcel[12:11], parcel[5], parcel[6], 2'b00}, SP, 3'b000, prime_rs2, 7'b0010011);
            end

            // c.fld (Zcd / D+C)
            5'b00_001: begin
                illegal  = !D_EXTENSION;
                expanded = enc_i({4'b0000, parcel[6:5], parcel[12:10], 3'b000}, prime_rs1, 3'b011, prime_rs2, 7'b0000111);
            end

            // c.lw
            5'b00_010: begin
                expanded = enc_i({5'b00000, parcel[5], parcel[12:10], parcel[6], 2'b00}, prime_rs1, 3'b010, prime_rs2, 7'b0000011);
            end

            // c.flw (Zcf / F+C)
            5'b00_011: begin
                illegal  = !F_EXTENSION;
                expanded = enc_i({5'b00000, parcel[5], parcel[12:10], parcel[6], 2'b00}, prime_rs1, 3'b010, prime_rs2, 7'b0000111);
            end

            // Zcb load/store byte/half
            5'b00_100: begin
                if (!ZCB_EXTENSION) begin
                    illegal = 1'b1;
                end
                else begin
                    case (parcel[12:10])
                        3'b000: expanded = enc_i({10'b0, parcel[5], parcel[6]}, prime_rs1, 3'b100, prime_rs2, 7'b0000011); // c.lbu
                        3'b001: expanded = enc_i({10'b0, parcel[5], 1'b0}, prime_rs1, parcel[6] ? 3'b001 : 3'b101, prime_rs2, 7'b0000011); // c.lh / c.lhu
                        3'b010: expanded = enc_s({10'b0, parcel[5], parcel[6]}, prime_rs2, prime_rs1, 3'b000, 7'b0100011); // c.sb
                        3'b011: begin
                            illegal  = parcel[6];
                            expanded = enc_s({10'b0, parcel[5], 1'b0}, prime_rs2, prime_rs1, 3'b001, 7'b0100011); // c.sh
                        end
                        default: illegal = 1'b1;
                    endcase
                end
            end

            // c.fsd (Zcd / D+C)
            5'b00_101: begin
                illegal  = !D_EXTENSION;
                expanded = enc_s({4'b0000, parcel[6:5], parcel[12:10], 3'b000}, prime_rs2, prime_rs1, 3'b011, 7'b0100111);
            end

            // c.sw
            5'b00_110: begin
                expanded = enc_s({5'b00000, parcel[5], parcel[12:10], parcel[6], 2'b00}, prime_rs2, prime_rs1, 3'b010, 7'b0100011);
            end

            // c.fsw (Zcf / F+C)
            5'b00_111: begin
                illegal  = !F_EXTENSION;
                expanded = enc_s({5'b00000, parcel[5], parcel[12:10], parcel[6], 2'b00}, prime_rs2, prime_rs1, 3'b010, 7'b0100111);
            end

            // c.addi / c.nop
            5'b01_000: begin
                uses_full_rd = 1'b1;
                expanded     = enc_i(ci_sext, full_rd, 3'b000, full_rd, 7'b0010011);
            end

            // c.jal
            5'b01_001: begin
                expanded = enc_j(cj_imm, RA);
            end

            // c.li
            5'b01_010: begin
                uses_full_rd = 1'b1;
                expanded     = enc_i(ci_sext, 5'd0, 3'b000, full_rd, 7'b0010011);
            end

            // c.addi16sp / c.lui
            5'b01_011: begin
                uses_full_rd = 1'b1;
                illegal      = (ci_imm == 6'b0);
                if (full_rd == SP) begin
                    expanded = enc_i({{3{parcel[12]}}, parcel[4:3], parcel[5], parcel[2], parcel[6], 4'b0000}, SP, 3'b000, SP, 7'b0010011);
                end
                else begin
                    expanded = {{15{parcel[12]}}, parcel[6:2], full_rd, 7'b0110111};
                end
            end

            // c.srli, c.srai, c.andi, c.sub/xor/or/and, Zcb unary/c.mul
            5'b01_100: begin
                case (parcel[11:10])
                    2'b00: begin
                        illegal  = parcel[12];
                        expanded = enc_i({7'b0000000, parcel[6:2]}, prime_rs1, 3'b101, prime_rs1, 7'b0010011); // c.srli
                    end
                    2'b01: begin
                        illegal  = parcel[12];
                        expanded = enc_i({7'b0100000, parcel[6:2]}, prime_rs1, 3'b101, prime_rs1, 7'b0010011); // c.srai
                    end
                    2'b10: begin
                        expanded = enc_i(ci_sext, prime_rs1, 3'b111, prime_rs1, 7'b0010011); // c.andi
                    end
                    default: begin
                        if (!parcel[12]) begin
                            case (parcel[6:5])
                                2'b00: expanded = enc_r(7'b0100000, prime_rs2, prime_rs1, 3'b000, prime_rs1, 7'b0110011); // c.sub
                                2'b01: expanded = enc_r(7'b0000000, prime_rs2, prime_rs1, 3'b100, prime_rs1, 7'b0110011); // c.xor
                                2'b10: expanded = enc_r(7'b0000000, prime_rs2, prime_rs1, 3'b110, prime_rs1, 7'b0110011); // c.or
                                default: expanded = enc_r(7'b0000000, prime_rs2, prime_rs1, 3'b111, prime_rs1, 7'b0110011); // c.and
                            endcase
                        end
                        else if (!ZCB_EXTENSION) begin
                            illegal = 1'b1;
                        end
                        else begin
                            case (parcel[6:5])
                                2'b10: begin
                                    illegal  = !M_EXTENSION;
                                    expanded = enc_r(7'b0000001, prime_rs2, prime_rs1, 3'b000, prime_rs1, 7'b0110011); // c.mul
                                end
                                2'b11: begin
                                    case (parcel[4:2])
                                        3'b000: expanded = enc_i(12'h0ff, prime_rs1, 3'b111, prime_rs1, 7'b0010011); // c.zext.b
                                        3'b001: begin
                                            illegal  = !B_EXTENSION;
                                            expanded = enc_i(12'h604, prime_rs1, 3'b001, prime_rs1, 7'b0010011); // c.sext.b
                                        end
                                        3'b010: begin
                                            illegal  = !B_EXTENSION;
                                            expanded = enc_r(7'b0000100, 5'd0, prime_rs1, 3'b100, prime_rs1, 7'b0110011); // c.zext.h (RV32)
                                        end
                                        3'b011: begin
                                            illegal  = !B_EXTENSION;
                                            expanded = enc_i(12'h605, prime_rs1, 3'b001, prime_rs1, 7'b0010011); // c.sext.h
                                        end
                                        3'b101: expanded = enc_i(12'hfff, prime_rs1, 3'b100, prime_rs1, 7'b0010011); // c.not
                                        default: illegal = 1'b1;
                                    endcase
                                end
                                default: illegal = 1'b1;
                            endcase
                        end
                    end
                endcase
            end

            // c.j
            5'b01_101: begin
                expanded = enc_j(cj_imm, 5'd0);
            end

            // c.beqz / c.bnez
            5'b01_110, 5'b01_111: begin
                expanded = enc_b(cb_imm, 5'd0, prime_rs1, {2'b00, parcel[13]});
            end

            // c.slli
            5'b10_000: begin
                uses_full_rd = 1'b1;
                illegal      = parcel[12];
                expanded     = enc_i({7'b0000000, parcel[6:2]}, full_rd, 3'b001, full_rd, 7'b0010011);
            end

            // c.fldsp (Zcd / D+C)
            5'b10_001: begin
                illegal  = !D_EXTENSION;
                expanded = enc_i({3'b000, parcel[4:2], parcel[12], parcel[6:5], 3'b000}, SP, 3'b011, full_rd, 7'b0000111);
            end

            // c.lwsp
            5'b10_010: begin
                uses_full_rd = 1'b1;
                illegal      = (full_rd == 5'd0);
                expanded     = enc_i({4'b0000, parcel[3:2], parcel[12], parcel[6:4], 2'b00}, SP, 3'b010, full_rd, 7'b0000011);
            end

            // c.flwsp (Zcf / F+C)
            5'b10_011: begin
                illegal  = !F_EXTENSION;
                expanded = enc_i({4'b0000, parcel[3:2], parcel[12], parcel[6:4], 2'b00}, SP, 3'b010, full_rd, 7'b0000111);
            end

            // c.jr, c.mv, c.ebreak, c.jalr, c.add
            5'b10_100: begin
                uses_full_rd = 1'b1;
                if (full_rs2 == 5'd0) begin
                    if (parcel[12] && full_rd == 5'd0) begin
                        ebreak   = 1'b1;
                        expanded = 32'h00100073; // ebreak
                    end
                    else begin
                        illegal  = (full_rd == 5'd0);
                        expanded = enc_i(12'd0, full_rd, 3'b000, {4'b0000, parcel[12]}, 7'b1100111);
                    end
                end
                else begin
                    uses_full_rs2 = 1'b1;
                    expanded      = enc_r(7'b0000000, full_rs2, parcel[12] ? full_rd : 5'd0, 3'b000, full_rd, 7'b0110011);
                end
            end

            // c.fsdsp (Zcd / D+C)
            5'b10_101: begin
                illegal  = !D_EXTENSION;
                expanded = enc_s({3'b000, parcel[9:7], parcel[12:10], 3'b000}, full_rs2, SP, 3'b011, 7'b0100111);
            end

            // c.swsp
            5'b10_110: begin
                uses_full_rs2 = 1'b1;
                expanded      = enc_s({4'b0000, parcel[8:7], parcel[12:9], 2'b00}, full_rs2, SP, 3'b010, 7'b0100011);
            end

            // c.fswsp (Zcf / F+C)
            5'b10_111: begin
                illegal  = !F_EXTENSION;
                expanded = enc_s({4'b0000, parcel[8:7], parcel[12:9], 2'b00}, full_rs2, SP, 3'b010, 7'b0100111);
            end

            default: begin
                illegal = 1'b1;
            end
        endcase

        if (E_EXTENSION && ((uses_full_rd && full_rd[4]) || (uses_full_rs2 && full_rs2[4]))) begin
            illegal = 1'b1;
        end
    end
endmodule
`endif
