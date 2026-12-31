`include "core_uarch_pkg.vh"

// Decode a returning RV32 instruction for the instruction cache.
// Register qualifiers hide fields that encode immediates or functions.
module velocity_decode (
    input logic [31:0] insn,
    output core_uarch_pkg::cached_t word
);
    import core_uarch_pkg::*;
    decoded_t d;
    format_t shape;
    logic [6:0] f7;
    logic [4:0] f5;
    logic [2:0] f3;
    reg_id_t ra;
    reg_id_t rb;
    reg_id_t rd;

    assign f7 = insn[31:25];
    assign f5 = insn[31:27];
    assign f3 = insn[14:12];
    assign ra = insn[19:15];
    assign rb = insn[24:20];
    assign rd = insn[11:7];

    always_comb begin
        d = '0;
        d.op = ADD;
        shape = '{basic: 1'b1, default: 1'b0};
        case (insn[6:0])
            riscv_pkg::LUI, riscv_pkg::AUIPC: begin
                d.rd = rd;
                shape = '{upper: 1'b1, default: 1'b0};
                d.immediate = 1'b1;
                d.use_pc = insn[6:0] == riscv_pkg::AUIPC;
                d.literal = insn[6:0] == riscv_pkg::LUI;
            end

            riscv_pkg::JAL: begin
                d.jump = 1'b1;
                d.rd = rd;
                d.op = LINK;
                shape = '{jump: 1'b1, default: 1'b0};
            end

            riscv_pkg::JALR: begin
                d.jump = 1'b1;
                d.indirect = 1'b1;
                d.rs1 = ra;
                d.rd = rd;
                d.op = LINK;
                d.illegal = f3 != 0;
            end

            riscv_pkg::BTYPE: begin
                d.branch = 1'b1;
                d.rs1 = ra;
                d.rs2 = rb;
                shape = '{branch: 1'b1, default: 1'b0};
                d.illegal = f3[2:1] == 2'b01;
            end

            riscv_pkg::LOAD: begin
                d.memory = 1'b1;
                d.immediate = 1'b1;
                d.rs1 = ra;
                d.rd = rd;
                d.illegal = !(f3 inside {0, 1, 2, 4, 5});
            end

            riscv_pkg::STYPE: begin
                d.memory = 1'b1;
                d.store = 1'b1;
                d.rs1 = ra;
                d.rs2 = rb;
                shape = '{store: 1'b1, default: 1'b0};
                d.illegal = f3 > 2;
            end

            7'b0000111: begin // FLW or FLD
                d.fp = 1'b1;
                d.memory = 1'b1;
                d.rs1 = ra;
                d.writes_frd = 1'b1;
                d.illegal = !(f3 inside {2, 3});
            end

            7'b0100111: begin // FSW or FSD
                d.fp = 1'b1;
                d.memory = 1'b1;
                d.store = 1'b1;
                d.rs1 = ra;
                shape = '{store: 1'b1, default: 1'b0};
                d.reads_frs2 = 1'b1;
                d.illegal = !(f3 inside {2, 3});
            end

            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin
                // R4 fused operations use all three FP sources.
                d.fp = 1'b1;
                d.arithmetic = 1'b1;
                d.reads_frs1 = 1'b1;
                d.reads_frs2 = 1'b1;
                d.reads_frs3 = 1'b1;
                d.writes_frd = 1'b1;
                d.illegal = insn[26];
            end

            7'b1010011: begin
                // fmt 00 and 01 select single and double precision.
                d.fp = 1'b1;
                d.illegal = insn[26];
                case (f5)
                    0, 1, 2, 3: begin // FADD, FSUB, FMUL and FDIV
                        d.arithmetic = 1'b1;
                        d.reads_frs1 = 1'b1;
                        d.reads_frs2 = 1'b1;
                    end

                    4, 5: begin // FSGNJ variants and FMIN/FMAX
                        d.reads_frs1 = 1'b1;
                        d.reads_frs2 = 1'b1;
                        d.illegal |= f3 > (f5 == 4 ? 2 : 1);
                    end

                    8: begin // FCVT.S.D or FCVT.D.S
                        d.arithmetic = 1'b1;
                        d.reads_frs1 = 1'b1;
                        d.illegal |= rb != {4'd0, !insn[25]};
                    end

                    11: begin // FSQRT
                        d.arithmetic = 1'b1;
                        d.reads_frs1 = 1'b1;
                        d.illegal |= rb != 0;
                    end

                    20: begin // FLE, FLT and FEQ
                        d.fp_integer = 1'b1;
                        d.reads_frs1 = 1'b1;
                        d.reads_frs2 = 1'b1;
                        d.illegal |= f3 > 2;
                    end

                    24: begin // FCVT.W[U] from single or double
                        d.arithmetic = 1'b1;
                        d.fp_integer = 1'b1;
                        d.reads_frs1 = 1'b1;
                        d.illegal |= rb > 1;
                    end

                    26: begin // FCVT from a signed or unsigned integer
                        d.arithmetic = 1'b1;
                        d.rs1 = ra;
                        d.illegal |= rb > 1;
                    end

                    28: begin // FMV.X.W or FCLASS
                        d.fp_integer = 1'b1;
                        d.reads_frs1 = 1'b1;
                        d.illegal |= rb != 0 || f3 > 1 || (insn[25] && f3 == 0);
                    end

                    30: begin // FMV.W.X
                        d.rs1 = ra;
                        d.illegal |= insn[25] || rb != 0 || f3 != 0;
                    end

                    default: begin
                        d.illegal = 1'b1;
                    end
                endcase
                if (d.fp_integer) begin
                    d.rd = rd;
                end
                else begin
                    d.writes_frd = 1'b1;
                end
            end

            riscv_pkg::AMO: begin
                d.memory = 1'b1;
                d.rs1 = ra;
                d.rs2 = rb;
                d.rd = rd;
                shape = '0;
                d.lr = f5 == riscv_pkg::LR;
                d.sc = f5 == riscv_pkg::SC;
                d.store = !d.lr;
                d.amo = !d.lr && !d.sc;
                // funct5 selects ADD, SWAP, LR, SC, XOR, OR, AND or MIN/MAX.
                d.illegal = f3 != 2 || (d.lr && rb != 0) ||
                    !(f5 inside {0, 1, 2, 3, 4, 8, 12, 16, 20, 24, 28});
            end

            riscv_pkg::ITYPE: begin
                d.rs1 = ra;
                d.literal = f3 == 0 && ra == 0;
                d.rd = rd;
                d.immediate = 1'b1;
                case (f3)
                    0: begin
                        d.op = ADD;
                    end

                    1: begin
                        case (f7)
                            7'h00: begin
                                d.op = SLL;
                            end

                            7'h04: begin
                                d.op = ZIP;
                                d.illegal = rb != 15;
                            end

                            7'h14: begin
                                d.op = BSET;
                            end

                            7'h24: begin
                                d.op = BCLR;
                            end

                            7'h34: begin
                                d.op = BINV;
                            end

                            7'h30: begin
                                case (rb)
                                    0, 1, 2: begin
                                        d.count = 1'b1;
                                    end

                                    4: begin
                                        d.op = SEXT_B;
                                    end

                                    5: begin
                                        d.op = SEXT_H;
                                    end

                                    default: begin
                                        d.illegal = 1'b1;
                                    end
                                endcase
                            end

                            default: begin
                                d.illegal = 1'b1;
                            end
                        endcase
                    end

                    2: begin
                        d.op = SLT;
                    end

                    3: begin
                        d.op = SLTU;
                    end

                    4: begin
                        d.op = XOR_OP;
                    end

                    5: begin
                        case (f7)
                            7'h00: begin
                                d.op = SRL;
                            end

                            7'h04: begin
                                d.op = UNZIP;
                                d.illegal = rb != 15;
                            end

                            7'h20: begin
                                d.op = SRA;
                            end

                            7'h24: begin
                                d.op = BEXT;
                            end

                            7'h30: begin
                                d.op = ROR;
                            end

                            7'h14: begin
                                d.op = ORC_B;
                                d.illegal = rb != 7;
                            end

                            7'h34: begin
                                d.op = rb == 7 ? BREV8 : REV8;
                                d.illegal = !(rb inside {7, 24});
                            end

                            default: begin
                                d.illegal = 1'b1;
                            end
                        endcase
                    end

                    6: begin
                        d.op = OR_OP;
                    end

                    7: begin
                        d.op = AND_OP;
                    end
                endcase
            end

            riscv_pkg::RTYPE: begin
                d.rs1 = ra;
                d.rs2 = rb;
                d.rd = rd;
                if (f7 == 7'h01) begin
                    d.multiply = !f3[2];
                    d.divide = f3[2];
                end
                else begin
                    case ({f7, f3})
                        10'h000: begin
                            d.op = ADD;
                        end

                        10'h001: begin
                            d.op = SLL;
                        end

                        10'h002: begin
                            d.op = SLT;
                        end

                        10'h003: begin
                            d.op = SLTU;
                        end

                        10'h004: begin
                            d.op = XOR_OP;
                        end

                        10'h005: begin
                            d.op = SRL;
                        end

                        10'h006: begin
                            d.op = OR_OP;
                        end

                        10'h007: begin
                            d.op = AND_OP;
                        end

                        10'h100: begin
                            d.op = SUB;
                        end

                        10'h104: begin
                            d.op = XNOR_OP;
                        end

                        10'h105: begin
                            d.op = SRA;
                        end

                        10'h106: begin
                            d.op = ORN;
                        end

                        10'h107: begin
                            d.op = ANDN;
                        end

                        10'h082: begin
                            d.op = SH1ADD;
                        end

                        10'h084: begin
                            d.op = SH2ADD;
                        end

                        10'h086: begin
                            d.op = SH3ADD;
                        end

                        10'h181: begin
                            d.op = ROL;
                        end

                        10'h185: begin
                            d.op = ROR;
                        end

                        10'h02c, 10'h02d, 10'h02e, 10'h02f: begin
                            d.op = MINMAX;
                        end

                        10'h024: begin
                            // PACK with x0 as the upper half is ZEXT.H.
                            d.op = rb == 0 ? ZEXT_H : PACK;
                        end

                        10'h027: begin
                            d.op = PACKH;
                        end

                        10'h0a1: begin
                            d.op = BSET;
                        end

                        10'h121: begin
                            d.op = BCLR;
                        end

                        10'h1a1: begin
                            d.op = BINV;
                        end

                        10'h125: begin
                            d.op = BEXT;
                        end

                        10'h03d: begin
                            d.op = CZERO_EQZ;
                        end

                        10'h03f: begin
                            d.op = CZERO_NEZ;
                        end

                        default: begin
                            d.illegal = 1'b1;
                        end
                    endcase
                end
            end

            7'b0001111: begin
                // Loads sample in order and the FIFO publishes stores in
                // order. For ordinary RAM fences only W before R needs
                // to drain the FIFO. Keep IO and special modes blocking.
                d.fence_i = f3 == 1;
                d.barrier = d.fence_i || insn[31:26] != 0 || insn[23:22] != 0 ||
                    (insn[24] && insn[21]);
                // W before O also waits for the physical RAM port.
                d.clean = f3 == 0 && insn[24] && insn[22];
                d.illegal = f3 > 1;
            end

            riscv_pkg::SYSTEM: begin
                if (f3 == 0) begin
                    case (insn[31:20])
                        12'h000: begin
                            d.ecall = 1'b1;
                        end

                        12'h001: begin
                            d.ebreak = 1'b1;
                        end

                        12'h105: begin
                            d.wfi = 1'b1;
                        end

                        12'h302: begin
                            d.mret = 1'b1;
                        end

                        default: begin
                            d.illegal = 1'b1;
                        end
                    endcase
                    d.illegal |= ra != 0 || rd != 0;
                end
                else begin
                    d.csr = 1'b1;
                    d.rd = rd;
                    d.rs1 = f3[2] ? '0 : ra;
                    d.illegal = f3 == 4;
                end
            end

            default: begin
                d.illegal = 1'b1;
            end
        endcase
    end

    assign word.insn = insn;
    assign word.shape = shape;
    assign word.reads_rs1 = d.rs1 != 0;
    assign word.reads_rs2 = d.rs2 != 0;
    assign word.writes_rd = d.rd != 0;
    assign word.controls = controls_t'(d);
endmodule
