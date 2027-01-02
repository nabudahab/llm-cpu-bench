`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "riscv_pkg.vh"
`include "core_config.vh"

package core_uarch_pkg;
    import riscv_pkg::*;

    // The decoder implements the full profile even when the compiler
    // targets a subset. MISA bits 0, 1, 3, 5, 8 and 12 are A, B, D, F, I and M.
    localparam logic [25:0] ISA_EXTENSIONS = 26'h112b;
    localparam string ISA_MARCH = "rv32imafdb_zbkb_zicond_zicsr_zifencei";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam int RESERVATION_BYTES = 4; // broadcast fabric compares word addresses

    localparam int FAST_HARTS = `PRISM_CORE_FAST_HARTS; // hart IDs below this use private FP
    localparam int WIDE_HARTS = `PRISM_CORE_WIDE_HARTS; // hart IDs below this can issue triples

    // Floating-point CSR addresses from the unprivileged specification.
    localparam csridx_t CSR_FFLAGS = 12'h001;
    localparam csridx_t CSR_FRM = 12'h002;
    localparam csridx_t CSR_FCSR = 12'h003;

    // X selects a single source for the CSR read in M. The selection
    // stays with the instruction while the CSR value can still change.
    typedef struct packed {
        logic mstatus;
        logic fflags;
        logic frm;
        logic fcsr;
        logic misa;
        logic mie;
        logic mtvec;
        logic mip;
        logic mscratch;
        logic mepc;
        logic mcause;
        logic mtval;
        logic mhartid;
        logic cycle_lo;
        logic cycle_hi;
        logic instret_lo;
        logic instret_hi;
        logic zero;
    } csr_read_t;

    function automatic csr_read_t decode_csr(input csridx_t address);
        csr_read_t reads;
        reads.mstatus = address == CSR_MSTATUS;
        reads.fflags = address == CSR_FFLAGS;
        reads.frm = address == CSR_FRM;
        reads.fcsr = address == CSR_FCSR;
        reads.misa = address == CSR_MISA;
        reads.mie = address == CSR_MIE;
        reads.mtvec = address == CSR_MTVEC;
        reads.mip = address == CSR_MIP;
        reads.mscratch = address == CSR_MSCRATCH;
        reads.mepc = address == CSR_MEPC;
        reads.mcause = address == CSR_MCAUSE;
        reads.mtval = address == CSR_MTVAL;
        reads.mhartid = address == CSR_MHARTID;
        // The read-only counter aliases share the machine counters.
        reads.cycle_lo = address inside {CSR_MCYCLE, 12'hc00};
        reads.cycle_hi = address inside {CSR_MCYCLEH, 12'hc80};
        reads.instret_lo = address inside {CSR_MINSTRET, 12'hc02};
        reads.instret_hi = address inside {CSR_MINSTRETH, 12'hc82};
        // The remaining WARL fields and identification registers read
        // zero, including mcounteren, menvcfg(h) and mcountinhibit.
        reads.zero = address inside {CSR_MSTATUSH, CSR_MWBERR, 12'h306, 12'h30a, 12'h31a, 12'h320,
            12'hf11, 12'hf12, 12'hf13, 12'hf15};
        return reads;
    endfunction

    typedef enum logic [5:0] {
        OP_ADD, OP_SUB, OP_SLL, OP_SRL, OP_SRA, OP_SLT, OP_SLTU,
        OP_AND, OP_OR, OP_XOR, OP_ANDN, OP_ORN, OP_XNOR,
        OP_SH1ADD, OP_SH2ADD, OP_SH3ADD,
        OP_SEXTB, OP_SEXTH, OP_ZEXTH, OP_ROL, OP_ROR,
        OP_MAX, OP_MAXU, OP_MIN, OP_MINU, OP_CLZ, OP_CTZ, OP_CPOP,
        OP_REV8, OP_ORCB, OP_BSET, OP_BCLR, OP_BINV, OP_BEXT,
        OP_CZEQ, OP_CZNE, OP_PACK, OP_PACKH, OP_BREV8, OP_ZIP, OP_UNZIP
    } operation_t;

    // Both auxiliary lanes take shift counts from the instruction.
    // Register shifts, rotates and bit indices use the primary ALU.
    function automatic logic auxiliary_alu(input operation_t op, input logic immediate);
        return !(op inside {OP_CZEQ, OP_CZNE, OP_BINV, OP_BSET, OP_BCLR, OP_ORCB,
            OP_ROL, OP_CLZ, OP_CTZ, OP_CPOP}) &&
            (immediate || !(op inside {OP_SLL, OP_SRL, OP_SRA, OP_ROR, OP_BEXT}));
    endfunction

    // T omits comparisons, scaled additions and permutations.
    function automatic logic tail_alu(input operation_t op, input logic immediate);
        return op inside {OP_ADD, OP_SUB, OP_AND, OP_OR, OP_XOR, OP_ANDN, OP_ORN, OP_XNOR,
            OP_SEXTB, OP_SEXTH, OP_ZEXTH} ||
            (immediate && op inside {OP_SLL, OP_SRL, OP_SRA, OP_ROR, OP_BEXT});
    endfunction

    // Each bit of an operand pair {a, b} indexes a four-entry truth
    // table. A zero table lets the ALU OR this path with other results.
    function automatic logic [3:0] logic_values(input operation_t op);
        case (op)
            OP_AND: begin
                return 4'b1000;
            end

            OP_OR, OP_BSET: begin
                return 4'b1110;
            end

            OP_XOR, OP_BINV: begin
                return 4'b0110;
            end

            OP_XNOR: begin
                return 4'b1001;
            end

            OP_ANDN, OP_BCLR: begin
                return 4'b0100;
            end

            OP_ORN: begin
                return 4'b1101;
            end

            default: begin
                return '0;
            end
        endcase
    endfunction

    typedef struct packed {
        operation_t op;
        regidx_t a;
        regidx_t b;
        regidx_t rd; // x0 suppresses both forwarding and writeback
        word_t imm;
        logic use_imm;
        logic use_pc;
        logic simple; // legal encodings in this class can use the auxiliary lane
        logic solo; // requires a group of one for serialization
        logic jump;
        logic indirect;
        logic branch;
        logic load;
        logic store;
        logic atomic_access;
        logic mul;
        logic count_bits;
        logic divide;
        logic fp;
        logic fp_write; // FPR destination, including a floating-point load
        logic fp_a;
        logic fp_b;
        logic fp_c;
        logic uses_rm;
        logic csr;
        logic ecall;
        logic ebreak;
        logic mret;
        logic wfi;
        logic fence_op;
        logic fence_i;
        logic illegal;
    } decode_t;

    // Early dependency classes for a fetch slot. Only ordinary memory
    // operations use base_only and solo instructions use no bypass.
    typedef struct packed {
        logic simple;
        logic tail_eligible;
        logic solo;
        logic illegal;
        logic jump;
        logic branch;
        logic aligned_branch;
        logic ordinary_memory;
        logic floating_load;
        logic floating_alu;
        logic load;
        logic store;
        logic literal;
        logic sum;
        logic immediate;
        logic base_only;
        logic plain_add;
        logic bitwise_op;
        logic post_logic;
        logic mask;
        logic extension;
        logic uses_a;
        logic uses_b;
        logic writes;
    } pairing_t;

    // Unused inputs name x0. This keeps immediate bits out of dependency
    // comparisons. The caller suppresses all controls for illegal words
    // after pairing so dependency checks run in parallel with validation.
    function automatic decode_t decode(input word_t insn);
        decode_t d;
        logic [2:0] f3;
        logic [6:0] f7;
        regidx_t rs1;
        regidx_t rs2;
        regidx_t rd;

        d = '0;
        d.op = OP_ADD;
        rs1 = insn[19:15];
        rs2 = insn[24:20];
        rd = insn[11:7];
        f3 = insn[14:12];
        f7 = insn[31:25];
        d.imm = {{20{insn[31]}}, insn[31:20]};
        case (insn[6:0])
            LUI, AUIPC: begin
                d.simple = 1'b1;
                d.use_pc = insn[6:0] == AUIPC;
                d.use_imm = 1'b1;
                d.imm = {insn[31:12], 12'b0};
                d.rd = rd;
            end

            JAL: begin
                d.jump = 1'b1;
                d.rd = rd;
                d.imm = {{12{insn[31]}}, insn[19:12], insn[20], insn[30:21], 1'b0};
            end

            JALR: begin
                d.jump = 1'b1;
                d.indirect = 1'b1;
                d.rd = rd;
                d.a = rs1;
                d.illegal = f3 != 0;
            end

            BTYPE: begin
                d.branch = 1'b1;
                d.a = rs1;
                d.b = rs2;
                d.imm = {{20{insn[31]}}, insn[7], insn[30:25], insn[11:8], 1'b0};
                d.illegal = f3 inside {3'd2, 3'd3};
            end

            LOAD: begin
                d.load = 1'b1;
                d.a = rs1;
                d.rd = rd;
                d.illegal = !(f3 inside {LB, LH, LW, LBU, LHU});
            end

            STYPE: begin
                d.store = 1'b1;
                d.a = rs1;
                d.b = rs2;
                d.imm = {{20{insn[31]}}, insn[31:25], insn[11:7]};
                d.illegal = !(f3 inside {SB, SH, SW});
            end

            7'h07, 7'h27: begin // FLW, FLD, FSW, FSD
                d.fp = 1'b1;
                d.a = rs1;
                d.load = !insn[5];
                d.store = insn[5];
                d.fp_write = d.load;
                d.fp_b = d.store;
                d.illegal = !(f3 inside {3'd2, 3'd3});
                if (d.store) begin
                    d.imm = {{20{insn[31]}}, insn[31:25], insn[11:7]};
                end
            end

            7'h43, 7'h47, 7'h4b, 7'h4f: begin // fused multiply-add family
                d.fp = 1'b1;
                d.fp_write = 1'b1;
                d.uses_rm = 1'b1;
                d.fp_a = 1'b1;
                d.fp_b = 1'b1;
                d.fp_c = 1'b1;
                d.illegal = insn[26];
            end

            7'h53: begin // OP-FP
                d.fp = 1'b1;
                d.fp_write = 1'b1;
                d.fp_a = 1'b1;
                d.uses_rm = 1'b1;
                d.illegal = insn[26];
                case (insn[31:27])
                    5'h00, 5'h01, 5'h02, 5'h03: begin // add, subtract, multiply, divide
                        d.fp_b = 1'b1;
                    end

                    5'h04: begin // sign injection
                        d.fp_b = 1'b1;
                        d.uses_rm = 1'b0;
                        d.illegal |= f3 > 2;
                    end

                    5'h05: begin // minimum and maximum
                        d.fp_b = 1'b1;
                        d.uses_rm = 1'b0;
                        d.illegal |= f3 > 1;
                    end

                    5'h08: begin // FCVT.S.D and FCVT.D.S
                        d.illegal |= rs2 != {4'b0, !insn[25]};
                    end

                    5'h0b: begin // square root
                        d.illegal |= rs2 != 0;
                    end

                    5'h14: begin // FLE, FLT, FEQ
                        d.fp_b = 1'b1;
                        d.fp_write = 1'b0;
                        d.rd = rd;
                        d.uses_rm = 1'b0;
                        d.illegal |= f3 > 2;
                    end

                    5'h18: begin // convert to W or WU
                        d.fp_write = 1'b0;
                        d.rd = rd;
                        d.illegal |= rs2 > 1;
                    end

                    5'h1a: begin // convert from W or WU
                        d.fp_a = 1'b0;
                        d.a = rs1;
                        d.illegal |= rs2 > 1;
                    end

                    5'h1c: begin // FMV.X.W and FCLASS
                        d.uses_rm = 1'b0;
                        d.fp_write = 1'b0;
                        d.rd = rd;
                        d.illegal |= rs2 != 0 || f3 > 1 || (f3 == 0 && insn[25]);
                    end

                    5'h1e: begin // FMV.W.X
                        d.uses_rm = 1'b0;
                        d.fp_a = 1'b0;
                        d.a = rs1;
                        d.illegal |= rs2 != 0 || f3 != 0 || insn[25];
                    end

                    default: begin
                        d.illegal = 1'b1;
                    end
                endcase
            end

            AMO: begin
                d.solo = 1'b1;
                d.atomic_access = 1'b1;
                d.a = rs1;
                d.b = rs2;
                d.rd = rd;
                d.imm = '0;
                d.load = insn[31:27] == LR;
                d.store = !d.load;
                // Word LR/SC, swap, add, xor, or, and, signed and unsigned min/max.
                d.illegal = f3 != LW || (d.load && rs2 != '0) ||
                    !(insn[31:27] inside {LR, SC, 5'h01, 5'h00, 5'h04, 5'h08,
                        5'h0c, 5'h10, 5'h14, 5'h18, 5'h1c});
            end

            ITYPE: begin
                d.a = rs1;
                d.rd = rd;
                d.use_imm = 1'b1;
                case (f3)
                    ADDI: begin
                        d.op = OP_ADD;
                    end

                    SLTI: begin
                        d.op = OP_SLT;
                    end

                    SLTIU: begin
                        d.op = OP_SLTU;
                    end

                    XORI: begin
                        d.op = OP_XOR;
                    end

                    ORI: begin
                        d.op = OP_OR;
                    end

                    ANDI: begin
                        d.op = OP_AND;
                    end

                    SLLI: begin
                        case (f7)
                            7'h00: begin
                                d.op = OP_SLL;
                            end

                            7'h04: begin
                                d.op = OP_ZIP;
                                d.illegal = rs2 != 15;
                            end

                            // Expand an immediate bit index here so the
                            // ALU and its forwarding paths use the same mask.
                            7'h14: begin // BSETI
                                d.op = OP_OR;
                                d.imm = 32'd1 << rs2;
                            end

                            7'h24: begin // BCLRI
                                d.op = OP_AND;
                                d.imm = ~(32'd1 << rs2);
                            end

                            7'h34: begin // BINVI
                                d.op = OP_XOR;
                                d.imm = 32'd1 << rs2;
                            end

                            7'h30: begin
                                case (rs2)
                                    0: begin
                                        d.op = OP_CLZ;
                                    end

                                    1: begin
                                        d.op = OP_CTZ;
                                    end

                                    2: begin
                                        d.op = OP_CPOP;
                                    end

                                    4: begin
                                        d.op = OP_SEXTB;
                                    end

                                    5: begin
                                        d.op = OP_SEXTH;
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

                    default: begin // Right shifts, rotates and byte permutations share funct3.
                        case (f7)
                            7'h00: begin
                                d.op = OP_SRL;
                            end

                            7'h20: begin
                                d.op = OP_SRA;
                            end

                            7'h30: begin
                                d.op = OP_ROR;
                            end

                            7'h24: begin
                                d.op = OP_BEXT;
                            end

                            7'h04: begin
                                d.op = OP_UNZIP;
                                d.illegal = rs2 != 15;
                            end

                            7'h14: begin
                                d.op = OP_ORCB;
                                d.illegal = rs2 != 7;
                            end

                            7'h34: begin
                                d.op = rs2 == 7 ? OP_BREV8 : OP_REV8;
                                d.illegal = !(rs2 inside {5'd7, 5'd24});
                            end

                            default: begin
                                d.illegal = 1'b1;
                            end
                        endcase
                    end
                endcase
                d.count_bits = d.op inside {OP_CLZ, OP_CTZ, OP_CPOP};
                d.simple = !d.count_bits;
            end

            RTYPE: begin
                d.a = rs1;
                d.b = rs2;
                d.rd = rd;
                d.simple = f7 != MULDIV;
                if (f7 == MULDIV) begin
                    d.mul = !f3[2];
                    d.divide = f3[2];
                end
                else begin
                    case ({f7, f3})
                        {7'h00, ADD_SUB}: begin
                            d.op = OP_ADD;
                        end

                        {7'h20, ADD_SUB}: begin
                            d.op = OP_SUB;
                        end

                        {7'h00, SLL}: begin
                            d.op = OP_SLL;
                        end

                        {7'h00, SLT}: begin
                            d.op = OP_SLT;
                        end

                        {7'h00, SLTU}: begin
                            d.op = OP_SLTU;
                        end

                        {7'h00, XOR}: begin
                            d.op = OP_XOR;
                        end

                        {7'h00, SRL_SRA}: begin
                            d.op = OP_SRL;
                        end

                        {7'h20, SRL_SRA}: begin
                            d.op = OP_SRA;
                        end

                        {7'h00, OR}: begin
                            d.op = OP_OR;
                        end

                        {7'h00, AND}: begin
                            d.op = OP_AND;
                        end

                        {7'h20, XOR}: begin
                            d.op = OP_XNOR;
                        end

                        {7'h20, OR}: begin
                            d.op = OP_ORN;
                        end

                        {7'h20, AND}: begin
                            d.op = OP_ANDN;
                        end

                        {7'h10, 3'h2}: begin
                            d.op = OP_SH1ADD;
                        end

                        {7'h10, 3'h4}: begin
                            d.op = OP_SH2ADD;
                        end

                        {7'h10, 3'h6}: begin
                            d.op = OP_SH3ADD;
                        end

                        {7'h05, 3'h4}: begin
                            d.op = OP_MIN;
                        end

                        {7'h05, 3'h5}: begin
                            d.op = OP_MINU;
                        end

                        {7'h05, 3'h6}: begin
                            d.op = OP_MAX;
                        end

                        {7'h05, 3'h7}: begin
                            d.op = OP_MAXU;
                        end

                        {7'h04, 3'h4}: begin
                            // PACK with a zero high half is the ZEXT.H encoding.
                            d.op = rs2 == 0 ? OP_ZEXTH : OP_PACK;
                        end

                        {7'h04, 3'h7}: begin
                            d.op = OP_PACKH;
                        end

                        {7'h30, 3'h1}: begin
                            d.op = OP_ROL;
                        end

                        {7'h30, 3'h5}: begin
                            d.op = OP_ROR;
                        end

                        {7'h14, 3'h1}: begin
                            d.op = OP_BSET;
                        end

                        {7'h24, 3'h1}: begin
                            d.op = OP_BCLR;
                        end

                        {7'h34, 3'h1}: begin
                            d.op = OP_BINV;
                        end

                        {7'h24, 3'h5}: begin
                            d.op = OP_BEXT;
                        end

                        {7'h07, 3'h5}: begin
                            d.op = OP_CZEQ;
                        end

                        {7'h07, 3'h7}: begin
                            d.op = OP_CZNE;
                        end

                        default: begin
                            d.illegal = 1'b1;
                        end
                    endcase
                end
            end

            7'h0f: begin // FENCE and FENCE.I
                d.solo = 1'b1;
                d.fence_op = 1'b1;
                d.fence_i = f3 == 1;
                d.illegal = f3 > 1;
            end

            SYSTEM: begin
                d.solo = 1'b1;
                if (f3 == PRIV) begin
                    d.ecall = insn == 32'h00000073; // ecall
                    d.ebreak = insn == 32'h00100073; // ebreak
                    d.mret = insn == 32'h30200073; // mret
                    d.wfi = insn == 32'h10500073; // wfi
                    d.illegal = !(d.ecall || d.ebreak || d.mret || d.wfi);
                end
                else begin
                    d.csr = 1'b1;
                    d.illegal = f3 == 4;
                    d.a = f3[2] ? '0 : rs1;
                    d.rd = rd;
                end
            end

            default: begin
                d.illegal = 1'b1;
            end
        endcase
        d.solo |= d.illegal;
        return d;
    endfunction
endpackage
`endif
