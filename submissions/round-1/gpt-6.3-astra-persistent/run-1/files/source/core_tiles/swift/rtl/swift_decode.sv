`include "core_uarch_pkg.vh"

// Two independent combinational paths. Decode the aligned refill
// word into insert. Expand a fetched word and its matching metadata
// into a queue entry using this lookup's prediction and fault.
module swift_decode (
    input riscv_pkg::word_t bits,
    output core_uarch_pkg::predecode_t insert,
    input core_uarch_pkg::fetch_t fetch,
    input core_uarch_pkg::predecode_t stored,
    output core_uarch_pkg::decoded_t decoded
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic [2:0] fn;
    logic [6:0] upper;
    regidx_t rs2;
    word_t word;
    assign fn = bits[14:12];
    assign upper = bits[31:25];
    assign rs2 = bits[24:20];
    assign word = fetch.instruction;

    always_comb begin
        insert = '0;
        insert.op = OP_ADD;
        insert.format = OFFSET_I;

        case (bits[6:0])
            LUI, AUIPC: begin
                insert.write_rd = 1'b1;
                insert.format = UPPER;
                insert.immediate = 1'b1;
            end

            JAL: begin
                insert.jump = 1'b1;
                insert.write_rd = 1'b1;
                insert.op = OP_LINK;
                insert.format = OFFSET_J;
            end

            JALR: begin
                insert.jump = 1'b1;
                insert.indirect = 1'b1;
                insert.write_rd = 1'b1;
                insert.use_a = 1'b1;
                insert.op = OP_LINK;
                insert.illegal = fn != 3'b000;
            end

            BTYPE: begin
                insert.use_a = 1'b1;
                insert.use_b = 1'b1;
                insert.branch = 1'b1;
                insert.format = OFFSET_B;
                insert.illegal = fn inside {3'b010, 3'b011};
            end

            LOAD: begin
                insert.write_rd = 1'b1;
                insert.use_a = 1'b1;
                insert.load = 1'b1;
                insert.illegal = !(fn inside {LB, LH, LW, LBU, LHU});
            end

            STYPE: begin
                insert.use_a = 1'b1;
                insert.use_b = 1'b1;
                insert.store = 1'b1;
                insert.format = OFFSET_S;
                insert.illegal = !(fn inside {SB, SH, SW});
            end

            RTYPE: begin
                insert.write_rd = 1'b1;
                insert.use_a = 1'b1;
                insert.use_b = 1'b1;
                if (upper == MULDIV) begin
                    insert.mul = !fn[2];
                    insert.mul_high = !fn[2] && fn[1:0] != 0;
                    insert.div = fn[2];
                end
                else begin
                    case ({upper, fn})
                        10'b0000000_000: begin
                            insert.op = OP_ADD;
                        end

                        10'b0100000_000: begin
                            insert.op = OP_SUB;
                        end

                        10'b0000000_001: begin
                            insert.op = OP_SLL;
                        end

                        10'b0000000_010: begin
                            insert.op = OP_SLT;
                        end

                        10'b0000000_011: begin
                            insert.op = OP_SLTU;
                        end

                        10'b0000000_100: begin
                            insert.op = OP_XOR;
                        end

                        10'b0000000_101: begin
                            insert.op = OP_SRL;
                        end

                        10'b0100000_101: begin
                            insert.op = OP_SRA;
                        end

                        10'b0000000_110: begin
                            insert.op = OP_OR;
                        end

                        10'b0000000_111: begin
                            insert.op = OP_AND;
                        end

                        10'b0010000_010: begin
                            insert.op = OP_SH1ADD;
                        end

                        10'b0010000_100: begin
                            insert.op = OP_SH2ADD;
                        end

                        10'b0010000_110: begin
                            insert.op = OP_SH3ADD;
                        end

                        10'b0100000_111: begin
                            insert.op = OP_ANDN;
                        end

                        10'b0100000_110: begin
                            insert.op = OP_ORN;
                        end

                        10'b0100000_100: begin
                            insert.op = OP_XNOR;
                        end

                        10'b0110000_001: begin
                            insert.op = OP_ROL;
                        end

                        10'b0110000_101: begin
                            insert.op = OP_ROR;
                        end

                        10'b0000101_001: begin
                            insert.op = OP_CLMUL;
                        end

                        10'b0000101_010: begin
                            insert.op = OP_CLMULR;
                        end

                        10'b0000101_011: begin
                            insert.op = OP_CLMULH;
                        end

                        10'b0000101_100: begin
                            insert.op = OP_MIN;
                        end

                        10'b0000101_101: begin
                            insert.op = OP_MINU;
                        end

                        10'b0000101_110: begin
                            insert.op = OP_MAX;
                        end

                        10'b0000101_111: begin
                            insert.op = OP_MAXU;
                        end

                        10'b0010100_001: begin
                            insert.op = OP_BSET;
                        end

                        10'b0100100_001: begin
                            insert.op = OP_BCLR;
                        end

                        10'b0110100_001: begin
                            insert.op = OP_BINV;
                        end

                        10'b0100100_101: begin
                            insert.op = OP_BEXT;
                        end

                        10'b0000111_101: begin
                            insert.op = OP_CZERO_EQZ;
                        end

                        10'b0000111_111: begin
                            insert.op = OP_CZERO_NEZ;
                        end

                        10'b0000100_100: begin
                            insert.op = OP_ZEXTH;
                            insert.illegal = rs2 != 0;
                        end

                        default: begin
                            insert.illegal = 1'b1;
                        end
                    endcase
                end
            end

            ITYPE: begin
                insert.write_rd = 1'b1;
                insert.use_a = 1'b1;
                insert.immediate = 1'b1;
                case (fn)
                    3'b000: begin
                        insert.op = OP_ADD;
                    end

                    3'b010: begin
                        insert.op = OP_SLT;
                    end

                    3'b011: begin
                        insert.op = OP_SLTU;
                    end

                    3'b100: begin
                        insert.op = OP_XOR;
                    end

                    3'b110: begin
                        insert.op = OP_OR;
                    end

                    3'b111: begin
                        insert.op = OP_AND;
                    end

                    SLLI: begin
                        case (upper)
                            7'b0000000: begin
                                insert.op = OP_SLL;
                            end

                            7'b0010100: begin
                                insert.op = OP_BSET;
                            end

                            7'b0100100: begin
                                insert.op = OP_BCLR;
                            end

                            7'b0110100: begin
                                insert.op = OP_BINV;
                            end

                            7'b0110000: begin
                                case (rs2)
                                    5'b00000: begin
                                        insert.op = OP_CLZ;
                                    end

                                    5'b00001: begin
                                        insert.op = OP_CTZ;
                                    end

                                    5'b00010: begin
                                        insert.op = OP_CPOP;
                                    end

                                    5'b00100: begin
                                        insert.op = OP_SEXTB;
                                    end

                                    5'b00101: begin
                                        insert.op = OP_SEXTH;
                                    end

                                    default: begin
                                        insert.illegal = 1'b1;
                                    end
                                endcase
                            end

                            default: begin
                                insert.illegal = 1'b1;
                            end
                        endcase
                    end

                    SRLI_SRAI: begin
                        case (upper)
                            7'b0000000: begin
                                insert.op = OP_SRL;
                            end

                            7'b0100000: begin
                                insert.op = OP_SRA;
                            end

                            7'b0110000: begin
                                insert.op = OP_ROR;
                            end

                            7'b0100100: begin
                                insert.op = OP_BEXT;
                            end

                            7'b0010100: begin
                                insert.op = OP_ORCB;
                                insert.illegal = rs2 != 5'd7;
                            end

                            7'b0110100: begin
                                insert.op = OP_REV8;
                                insert.illegal = rs2 != 5'd24;
                            end

                            default: begin
                                insert.illegal = 1'b1;
                            end
                        endcase
                    end
                endcase
            end

            7'b0000111: begin // FLW, FLD
                insert.use_a = 1'b1;
                insert.floating = 1'b1;
                insert.fp_write = 1'b1;
                insert.load = 1'b1;
                insert.illegal = !(fn inside {3'b010, 3'b011});
            end

            7'b0100111: begin // FSW, FSD
                insert.use_a = 1'b1;
                insert.floating = 1'b1;
                insert.store = 1'b1;
                insert.format = OFFSET_S;
                insert.illegal = !(fn inside {3'b010, 3'b011});
            end

            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111, 7'b1010011: begin
                // Fused operations always use the floating register file.
                // Conversions, comparisons and moves can also name a GPR.
                insert.floating = 1'b1;
                insert.fp_compute = 1'b1;
                insert.pipelined = !bits[26] &&
                    (!bits[4] || bits[31:27] inside {5'd0, 5'd1, 5'd2});
                insert.fp_write = 1'b1;
                if (bits[4] && bits[31:27] inside {5'd20, 5'd24, 5'd28}) begin
                    insert.write_rd = 1'b1;
                    insert.fp_write = 1'b0;
                end
                if (bits[4] && bits[31:27] inside {5'd26, 5'd30}) begin
                    insert.use_a = 1'b1;
                end
            end

            AMO: begin
                insert.use_a = 1'b1;
                insert.use_b = 1'b1;
                insert.write_rd = 1'b1;
                insert.format = NO_OFFSET;
                insert.atomic = 1'b1;
                insert.load = bits[31:27] != SC;
                insert.store = bits[31:27] != LR;
                insert.illegal = fn != 3'b010 || (bits[31:27] == LR && rs2 != 0) ||
                    !(bits[31:27] inside {LR, SC, 5'b00001, 5'b00000, 5'b00100, 5'b01000,
                        5'b01100, 5'b10000, 5'b10100, 5'b11000, 5'b11100});
            end

            7'b0001111: begin // FENCE orders through in-order memory issue.
                insert.fence_i = fn == 3'b001;
                insert.illegal = !(fn inside {3'b000, 3'b001});
            end

            SYSTEM: begin
                insert.system_op = 1'b1;
                if (fn != PRIV) begin
                    insert.write_rd = 1'b1;
                    insert.use_a = !fn[2];
                end
            end

            default: begin
                insert.illegal = 1'b1;
            end
        endcase

        // Serial operations and malformed words always use lane 0.
        // Only a data access may fault after entering lane 1.
        insert.needs_late_alu = !insert.immediate && insert.op inside {
            OP_MIN, OP_MAX, OP_MINU, OP_MAXU, OP_SLL, OP_SRL, OP_SRA,
            OP_ROL, OP_ROR, OP_BSET, OP_BCLR, OP_BINV, OP_BEXT};
        insert.reduction = insert.op inside {OP_CLZ, OP_CTZ, OP_CPOP, OP_CLMUL, OP_CLMULH, OP_CLMULR};
        insert.late = insert.reduction || insert.fp_compute || insert.load ||
            insert.atomic || insert.mul || insert.div || insert.system_op;
        insert.first = !insert.branch && !insert.jump && !insert.system_op && !insert.fence_i &&
            !insert.atomic && !insert.div && !insert.illegal;
        // Bit one of a branch displacement is bit eight in the
        // instruction. For JAL it is bit 21. Either may cause a trap.
        insert.second = !insert.reduction && !insert.floating && !insert.load && !insert.store &&
            !insert.mul && !insert.div && !insert.system_op && !insert.fence_i && !insert.indirect &&
            !insert.illegal && !(insert.branch && bits[8]) && !(insert.jump && bits[21]);
        // The assembler encodes ZEXT.B as ANDI with a byte mask.
        insert.extend_source = insert.op inside {OP_SEXTB, OP_SEXTH, OP_ZEXTH} ||
            (insert.op == OP_AND && insert.immediate && bits[31:20] == 12'h0ff);
        insert.index_add = insert.first && insert.second && !insert.immediate &&
            insert.op inside {OP_ADD, OP_SH2ADD};
    end

    // Mask unused registers before issue so x0 denotes no dependency.
    // The cache holds no prediction state. A predicted exit, even if
    // stale, must end the group unless it is itself a control transfer.
    always_comb begin
        decoded = '0;
        decoded.fetch = fetch;
        decoded.rs1 = stored.use_a ? word[19:15] : '0;
        decoded.rs2 = stored.use_b ? word[24:20] : '0;
        decoded.rd = stored.write_rd ? word[11:7] : '0;
        decoded.pc_relative = stored.format == UPPER && !word[5]; // AUIPC, distinguished from LUI
        case (stored.format)
            OFFSET_S: begin
                decoded.imm = {{20{word[31]}}, word[31:25], word[11:7]};
            end

            OFFSET_B: begin
                decoded.imm = {{20{word[31]}}, word[7], word[30:25], word[11:8], 1'b0};
            end

            UPPER: begin
                decoded.imm = {word[31:12], 12'b0};
            end

            OFFSET_J: begin
                decoded.imm = {{12{word[31]}}, word[19:12], word[20], word[30:21], 1'b0};
            end

            NO_OFFSET: begin
                decoded.imm = '0;
            end

            default: begin
                decoded.imm = {{20{word[31]}}, word[31:20]};
            end
        endcase

        decoded.op = stored.op;
        decoded.immediate = stored.immediate;
        decoded.needs_late_alu = stored.needs_late_alu;
        decoded.illegal = stored.illegal;
        decoded.branch = stored.branch;
        decoded.jump = stored.jump;
        decoded.indirect = stored.indirect;
        decoded.load = stored.load;
        decoded.store = stored.store;
        decoded.atomic = stored.atomic;
        decoded.mul = stored.mul;
        decoded.mul_high = stored.mul_high;
        decoded.div = stored.div;
        decoded.system_op = stored.system_op;
        decoded.floating = stored.floating;
        decoded.fp_compute = stored.fp_compute;
        decoded.pipelined = stored.pipelined;
        decoded.fp_write = stored.fp_write;
        decoded.fence_i = stored.fence_i;
        decoded.reduction = stored.reduction;
        decoded.late = stored.late;
        decoded.first = stored.first && !fetch.fault && !fetch.predicted;
        decoded.second = stored.second && !fetch.fault;
        decoded.simple = decoded.first && decoded.second;
        decoded.base_add = decoded.simple && stored.op == OP_ADD && stored.immediate && !decoded.pc_relative;
        decoded.index_add = stored.index_add && decoded.simple;
        decoded.extend_source = stored.extend_source && decoded.simple;
        decoded.mask_source = decoded.simple && (stored.extend_source ||
            (stored.immediate && stored.op inside {OP_AND, OP_OR, OP_XOR, OP_BCLR, OP_BSET, OP_BINV}));
        decoded.control = (stored.branch || stored.jump) && !stored.illegal && !fetch.fault;
        decoded.ordinary_memory = (stored.load || stored.store) && !stored.floating && !stored.atomic &&
            !stored.illegal && !fetch.fault;
    end
endmodule
