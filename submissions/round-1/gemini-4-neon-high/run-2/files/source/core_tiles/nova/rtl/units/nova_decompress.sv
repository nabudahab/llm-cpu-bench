`ifndef NOVA_DECOMPRESS_SV
`define NOVA_DECOMPRESS_SV
`include "riscv_pkg.vh"
`include "nova_pkg.vh"

// Combinational 16-bit RVC (Zca + Zcf + Zcd + Zcb) to 32-bit RV32 expander.
// Illegal parcels assert illegal=1; c.ebreak expands to EBREAK (32'h00100073)
// so downstream decode handles it uniformly with mtval=0.
module nova_decompress (
    input  logic [15:0] parcel,
    output logic [31:0] instr32,
    output logic        illegal
);
    import riscv_pkg::*;
    import nova_pkg::*;

    logic [1:0] op;
    logic [2:0] funct3;
    logic [4:0] rs1_full;
    logic [4:0] rs2_full;
    logic [4:0] rd_prime;
    logic [4:0] rs1_prime;
    logic [4:0] rs2_prime;

    assign op        = parcel[1:0];
    assign funct3    = parcel[15:13];
    assign rs1_full  = parcel[11:7];
    assign rs2_full  = parcel[6:2];
    assign rd_prime  = {2'b01, parcel[4:2]};
    assign rs1_prime = {2'b01, parcel[9:7]};
    assign rs2_prime = {2'b01, parcel[4:2]};

    // Immediate extractions for compressed formats.
    logic [9:0]  ciw_uimm;
    logic [6:0]  cl_w_uimm;
    logic [7:0]  cl_d_uimm;
    logic [11:0] ci_simm;
    logic [19:0] clui_imm;
    logic [9:0]  caddi16sp_simm;
    logic [11:0] cj_simm;
    logic [8:0]  cb_simm;
    logic [7:0]  clwsp_uimm;
    logic [8:0]  cldsp_uimm;
    logic [7:0]  cswsp_uimm;
    logic [8:0]  csdsp_uimm;
    logic [1:0]  zcb_uimm;

    assign ciw_uimm       = {parcel[10:7], parcel[12:11], parcel[5], parcel[6], 2'b00};
    assign cl_w_uimm      = {parcel[5], parcel[12:10], parcel[6], 2'b00};
    assign cl_d_uimm      = {parcel[6:5], parcel[12:10], 3'b000};
    assign ci_simm        = {{7{parcel[12]}}, parcel[6:2]};
    assign clui_imm       = {{15{parcel[12]}}, parcel[6:2]};
    assign caddi16sp_simm = {parcel[12], parcel[4:3], parcel[5], parcel[2], parcel[6], 4'b0000};
    assign cj_simm        = {parcel[12], parcel[8], parcel[10:9], parcel[6], parcel[7], parcel[2], parcel[11], parcel[5:3], 1'b0};
    assign cb_simm        = {parcel[12], parcel[6:5], parcel[2], parcel[11:10], parcel[4:3], 1'b0};
    assign clwsp_uimm     = {parcel[3:2], parcel[12], parcel[6:4], 2'b00};
    assign cldsp_uimm     = {parcel[4:2], parcel[12], parcel[6:5], 3'b000};
    assign cswsp_uimm     = {parcel[8:7], parcel[12:9], 2'b00};
    assign csdsp_uimm     = {parcel[9:7], parcel[12:10], 3'b000};
    assign zcb_uimm       = {parcel[5], parcel[6]};

    // Helper functions to assemble standard 32-bit RISC-V encodings.
    function automatic logic [31:0] enc_i(
        input logic [11:0] imm,
        input logic [4:0]  rs1,
        input logic [2:0]  f3,
        input logic [4:0]  rd,
        input logic [6:0]  opcode
    );
        return {imm, rs1, f3, rd, opcode};
    endfunction

    function automatic logic [31:0] enc_s(
        input logic [11:0] imm,
        input logic [4:0]  rs2,
        input logic [4:0]  rs1,
        input logic [2:0]  f3,
        input logic [6:0]  opcode
    );
        return {imm[11:5], rs2, rs1, f3, imm[4:0], opcode};
    endfunction

    function automatic logic [31:0] enc_r(
        input logic [6:0] f7,
        input logic [4:0] rs2,
        input logic [4:0] rs1,
        input logic [2:0] f3,
        input logic [4:0] rd,
        input logic [6:0] opcode
    );
        return {f7, rs2, rs1, f3, rd, opcode};
    endfunction

    function automatic logic [31:0] enc_b(
        input logic [12:0] imm,
        input logic [4:0]  rs2,
        input logic [4:0]  rs1,
        input logic [2:0]  f3
    );
        return {imm[12], imm[10:5], rs2, rs1, f3, imm[4:1], imm[11], BTYPE};
    endfunction

    function automatic logic [31:0] enc_j(
        input logic [20:0] imm,
        input logic [4:0]  rd
    );
        return {imm[20], imm[10:1], imm[11], imm[19:12], rd, JAL};
    endfunction

    always_comb begin
        instr32 = 32'h0000_0013; // NOP default
        illegal = 1'b0;

        case (op)
            // Quadrant 0
            2'b00: begin
                case (funct3)
                    3'b000: begin // C.ADDI4SPN
                        if (ciw_uimm == 10'd0) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr32 = enc_i({2'b00, ciw_uimm}, 5'd2, 3'b000, rd_prime, ITYPE);
                        end
                    end

                    3'b001: begin // C.FLD (Zcd)
                        instr32 = enc_i({4'b0000, cl_d_uimm}, rs1_prime, 3'b011, rd_prime, OP_LOAD_FP);
                    end

                    3'b010: begin // C.LW
                        instr32 = enc_i({5'b00000, cl_w_uimm}, rs1_prime, 3'b010, rd_prime, LOAD);
                    end

                    3'b011: begin // C.FLW (Zcf)
                        instr32 = enc_i({5'b00000, cl_w_uimm}, rs1_prime, 3'b010, rd_prime, OP_LOAD_FP);
                    end

                    3'b100: begin // Zcb sub-word loads/stores
                        case (parcel[12:10])
                            3'b000: begin // C.LBU
                                instr32 = enc_i({10'b0, zcb_uimm}, rs1_prime, 3'b100, rd_prime, LOAD);
                            end

                            3'b001: begin // C.LHU (bit6=0) / C.LH (bit6=1)
                                instr32 = enc_i({10'b0, parcel[5], 1'b0}, rs1_prime,
                                                parcel[6] ? 3'b001 : 3'b101, rd_prime, LOAD);
                            end

                            3'b010: begin // C.SB
                                instr32 = enc_s({10'b0, zcb_uimm}, rs2_prime, rs1_prime, 3'b000, STYPE);
                            end

                            3'b011: begin // C.SH (bit6=0 only)
                                if (parcel[6]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr32 = enc_s({10'b0, parcel[5], 1'b0}, rs2_prime, rs1_prime, 3'b001, STYPE);
                                end
                            end

                            default: begin
                                illegal = 1'b1;
                            end
                        endcase
                    end

                    3'b101: begin // C.FSD (Zcd)
                        instr32 = enc_s({4'b0000, cl_d_uimm}, rs2_prime, rs1_prime, 3'b011, OP_STORE_FP);
                    end

                    3'b110: begin // C.SW
                        instr32 = enc_s({5'b00000, cl_w_uimm}, rs2_prime, rs1_prime, 3'b010, STYPE);
                    end

                    3'b111: begin // C.FSW (Zcf)
                        instr32 = enc_s({5'b00000, cl_w_uimm}, rs2_prime, rs1_prime, 3'b010, OP_STORE_FP);
                    end
                endcase
            end

            // Quadrant 1
            2'b01: begin
                case (funct3)
                    3'b000: begin // C.NOP / C.ADDI (HINTs with rd=0 or imm=0 map cleanly to ADDI)
                        instr32 = enc_i(ci_simm, rs1_full, 3'b000, rs1_full, ITYPE);
                    end

                    3'b001: begin // C.JAL (RV32)
                        instr32 = enc_j({{9{cj_simm[11]}}, cj_simm}, 5'd1);
                    end

                    3'b010: begin // C.LI (HINT when rd=0 maps to ADDI x0, x0, imm)
                        instr32 = enc_i(ci_simm, 5'd0, 3'b000, rs1_full, ITYPE);
                    end

                    3'b011: begin // C.ADDI16SP (rd=2) / C.LUI (rd!=2)
                        if (rs1_full == 5'd2) begin
                            if (caddi16sp_simm == 10'd0) begin
                                illegal = 1'b1;
                            end
                            else begin
                                instr32 = enc_i({{2{caddi16sp_simm[9]}}, caddi16sp_simm}, 5'd2, 3'b000, 5'd2, ITYPE);
                            end
                        end
                        else begin
                            if (clui_imm == 20'd0) begin
                                illegal = 1'b1;
                            end
                            else begin
                                instr32 = {clui_imm, rs1_full, LUI};
                            end
                        end
                    end

                    3'b100: begin
                        case (parcel[11:10])
                            2'b00: begin // C.SRLI
                                if (parcel[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr32 = enc_i({7'b0000000, parcel[6:2]}, rs1_prime, 3'b101, rs1_prime, ITYPE);
                                end
                            end

                            2'b01: begin // C.SRAI
                                if (parcel[12]) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr32 = enc_i({7'b0100000, parcel[6:2]}, rs1_prime, 3'b101, rs1_prime, ITYPE);
                                end
                            end

                            2'b10: begin // C.ANDI
                                instr32 = enc_i(ci_simm, rs1_prime, 3'b111, rs1_prime, ITYPE);
                            end

                            2'b11: begin
                                if (!parcel[12]) begin
                                    case (parcel[6:5])
                                        2'b00: begin // C.SUB
                                            instr32 = enc_r(7'b0100000, rs2_prime, rs1_prime, 3'b000, rs1_prime, RTYPE);
                                        end

                                        2'b01: begin // C.XOR
                                            instr32 = enc_r(7'b0000000, rs2_prime, rs1_prime, 3'b100, rs1_prime, RTYPE);
                                        end

                                        2'b10: begin // C.OR
                                            instr32 = enc_r(7'b0000000, rs2_prime, rs1_prime, 3'b110, rs1_prime, RTYPE);
                                        end

                                        2'b11: begin // C.AND
                                            instr32 = enc_r(7'b0000000, rs2_prime, rs1_prime, 3'b111, rs1_prime, RTYPE);
                                        end
                                    endcase
                                end
                                else begin
                                    // Zcb arithmetic operations
                                    case (parcel[6:5])
                                        2'b10: begin // C.MUL
                                            instr32 = enc_r(7'b0000001, rs2_prime, rs1_prime, 3'b000, rs1_prime, RTYPE);
                                        end

                                        2'b11: begin
                                            case (parcel[4:2])
                                                3'b000: begin // C.ZEXT.B -> ANDI rd', rd', 255
                                                    instr32 = enc_i(12'h0ff, rs1_prime, 3'b111, rs1_prime, ITYPE);
                                                end

                                                3'b001: begin // C.SEXT.B -> SEXT.B rd', rd'
                                                    instr32 = enc_i(12'h604, rs1_prime, 3'b001, rs1_prime, ITYPE);
                                                end

                                                3'b010: begin // C.ZEXT.H -> ZEXT.H rd', rd' (RV32)
                                                    instr32 = enc_r(7'b0000100, 5'd0, rs1_prime, 3'b100, rs1_prime, RTYPE);
                                                end

                                                3'b011: begin // C.SEXT.H -> SEXT.H rd', rd'
                                                    instr32 = enc_i(12'h605, rs1_prime, 3'b001, rs1_prime, ITYPE);
                                                end

                                                3'b101: begin // C.NOT -> XORI rd', rd', -1
                                                    instr32 = enc_i(12'hfff, rs1_prime, 3'b100, rs1_prime, ITYPE);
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

                    3'b101: begin // C.J
                        instr32 = enc_j({{9{cj_simm[11]}}, cj_simm}, 5'd0);
                    end

                    3'b110: begin // C.BEQZ
                        instr32 = enc_b({{4{cb_simm[8]}}, cb_simm}, 5'd0, rs1_prime, 3'b000);
                    end

                    3'b111: begin // C.BNEZ
                        instr32 = enc_b({{4{cb_simm[8]}}, cb_simm}, 5'd0, rs1_prime, 3'b001);
                    end
                endcase
            end

            // Quadrant 2
            2'b10: begin
                case (funct3)
                    3'b000: begin // C.SLLI (HINT when rd=0 or shamt=0; bit12=1 illegal in RV32)
                        if (parcel[12]) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr32 = enc_i({7'b0000000, parcel[6:2]}, rs1_full, 3'b001, rs1_full, ITYPE);
                        end
                    end

                    3'b001: begin // C.FLDSP (Zcd; rd=0 is legal for f0)
                        instr32 = enc_i({3'b000, cldsp_uimm}, 5'd2, 3'b011, rs1_full, OP_LOAD_FP);
                    end

                    3'b010: begin // C.LWSP (rd=0 is illegal)
                        if (rs1_full == 5'd0) begin
                            illegal = 1'b1;
                        end
                        else begin
                            instr32 = enc_i({4'b0000, clwsp_uimm}, 5'd2, 3'b010, rs1_full, LOAD);
                        end
                    end

                    3'b011: begin // C.FLWSP (Zcf; rd=0 is legal for f0)
                        instr32 = enc_i({4'b0000, clwsp_uimm}, 5'd2, 3'b010, rs1_full, OP_LOAD_FP);
                    end

                    3'b100: begin
                        if (!parcel[12]) begin
                            if (rs2_full == 5'd0) begin // C.JR
                                if (rs1_full == 5'd0) begin
                                    illegal = 1'b1;
                                end
                                else begin
                                    instr32 = enc_i(12'd0, rs1_full, 3'b000, 5'd0, JALR);
                                end
                            end
                            else begin // C.MV (HINT when rd=0 maps to ADD x0, x0, rs2)
                                instr32 = enc_r(7'b0000000, rs2_full, 5'd0, 3'b000, rs1_full, RTYPE);
                            end
                        end
                        else begin
                            if (rs2_full == 5'd0) begin
                                if (rs1_full == 5'd0) begin // C.EBREAK
                                    instr32 = 32'h0010_0073;
                                end
                                else begin // C.JALR
                                    instr32 = enc_i(12'd0, rs1_full, 3'b000, 5'd1, JALR);
                                end
                            end
                            else begin // C.ADD (HINT when rd=0 maps to ADD x0, x0, rs2)
                                instr32 = enc_r(7'b0000000, rs2_full, rs1_full, 3'b000, rs1_full, RTYPE);
                            end
                        end
                    end

                    3'b101: begin // C.FSDSP (Zcd)
                        instr32 = enc_s({3'b000, csdsp_uimm}, rs2_full, 5'd2, 3'b011, OP_STORE_FP);
                    end

                    3'b110: begin // C.SWSP
                        instr32 = enc_s({4'b0000, cswsp_uimm}, rs2_full, 5'd2, 3'b010, STYPE);
                    end

                    3'b111: begin // C.FSWSP (Zcf)
                        instr32 = enc_s({4'b0000, cswsp_uimm}, rs2_full, 5'd2, 3'b010, OP_STORE_FP);
                    end
                endcase
            end

            // Quadrant 3 is 32-bit, never compressed.
            default: begin
                illegal = 1'b1;
            end
        endcase
    end
endmodule
`endif
