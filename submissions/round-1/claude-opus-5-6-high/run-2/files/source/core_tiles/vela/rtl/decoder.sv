`include "core_uarch_pkg.vh"

// Combinational RV32IMAFD_Zba_Zbb_Zbs decoder. An encoding outside the ISA or a failed
// fetch raises stops and sets uop.system_op; the other fields are then arbitrary, so the
// core treats the instruction as a system instruction. CSR addresses and mstatus.FS are
// checked at execution.
module decoder #(
    parameter logic [31:0] HART_ID = 0
) (
    input logic [31:0] instruction,
    input logic fetch_fault,
    output core_uarch_pkg::uop_t uop,
    output logic stops
);
    import core_uarch_pkg::*;

    logic [6:0] opcode;
    logic [2:0] funct3;
    logic [6:0] funct7;
    logic [4:0] rd;
    logic [4:0] rs1;
    logic [4:0] rs2;
    logic [31:0] imm_i;
    logic [31:0] imm_s;
    logic [31:0] imm_b;
    logic [31:0] imm_j;
    logic illegal;
    logic format_ok;      // S or D
    logic rounding_ok;
    logic is_fused;       // one of the four fused multiply-add opcodes

    assign opcode = instruction[6:0];
    assign funct3 = instruction[14:12];
    assign funct7 = instruction[31:25];
    assign rd = instruction[11:7];
    assign rs1 = instruction[19:15];
    assign rs2 = instruction[24:20];
    assign imm_i = {{20{instruction[31]}}, instruction[31:20]};
    assign imm_s = {{20{instruction[31]}}, instruction[31:25], instruction[11:7]};
    assign imm_b = {{20{instruction[31]}}, instruction[7], instruction[30:25], instruction[11:8], 1'b0};
    assign imm_j = {{12{instruction[31]}}, instruction[19:12], instruction[20], instruction[30:21], 1'b0};
    assign format_ok = !instruction[26];
    assign rounding_ok = funct3 != 3'd5 && funct3 != 3'd6;

    always_comb begin
        uop = '0;
        uop.rd = rd;
        uop.rs1 = rs1;
        uop.rs2 = rs2;
        uop.fs1 = rs1;
        uop.fs2 = rs2;
        uop.fs3 = instruction[31:27];
        uop.funct3 = funct3;
        uop.funct5 = instruction[31:27];
        uop.is_double = instruction[25];
        uop.fma_op = instruction[3:2];
        uop.imm = imm_i;
        illegal = 1'b0;

        case (opcode)
            7'b0110111: begin // lui
                uop.writes_int = 1'b1;
                uop.rs1 = 5'd0;
                uop.b_is_imm = 1'b1;
                uop.imm = {instruction[31:12], 12'b0};
            end

            7'b0010111: begin // auipc
                uop.writes_int = 1'b1;
                uop.a_is_pc = 1'b1;
                uop.b_is_imm = 1'b1;
                uop.imm = {instruction[31:12], 12'b0};
            end

            7'b1101111: begin // jal; the ALU computes the link
                uop.unit = UNIT_BRANCH;
                uop.is_jal = 1'b1;
                uop.a_is_pc = 1'b1;
                uop.writes_int = 1'b1;
                uop.imm = imm_j;
                uop.target_misaligned = imm_j[1];
            end

            7'b1100111: begin // jalr
                uop.unit = UNIT_JALR;
                uop.writes_int = 1'b1;
                illegal = funct3 != 3'd0;
            end

            7'b1100011: begin
                uop.unit = UNIT_BRANCH;
                uop.imm = imm_b;
                uop.target_misaligned = imm_b[1];
                uop.alu.is_unsigned = funct3[1];
                illegal = funct3[2:1] == 2'b01;
            end

            7'b0000011: begin
                uop.unit = UNIT_MEMORY;
                uop.memory_op = MEM_LOAD;
                uop.writes_int = 1'b1;
                illegal = funct3 == 3'd3 || funct3[2:1] == 2'b11;
            end

            7'b0100011: begin
                uop.unit = UNIT_MEMORY;
                uop.memory_op = MEM_STORE;
                uop.imm = imm_s;
                illegal = funct3 > 3'd2;
            end

            7'b0000111: begin // flw, fld
                uop.unit = UNIT_MEMORY;
                uop.memory_op = MEM_LOAD;
                uop.is_fp_memory = 1'b1;
                uop.is_fp = 1'b1;
                uop.writes_fp = 1'b1;
                illegal = funct3[2:1] != 2'b01;
            end

            7'b0100111: begin // fsw, fsd
                uop.unit = UNIT_MEMORY;
                uop.memory_op = MEM_STORE;
                uop.is_fp_memory = 1'b1;
                uop.is_fp = 1'b1;
                uop.imm = imm_s;
                illegal = funct3[2:1] != 2'b01;
            end

            7'b0101111: begin
                uop.unit = UNIT_MEMORY;
                uop.writes_int = 1'b1;
                uop.imm = '0;
                illegal = funct3 != 3'd2;
                case (instruction[31:27])
                    5'b00010: begin
                        uop.memory_op = MEM_LR;
                        illegal = funct3 != 3'd2 || rs2 != 5'd0;
                    end

                    5'b00011: begin
                        uop.memory_op = MEM_SC;
                    end

                    5'b00001, 5'b00000, 5'b00100, 5'b01100, 5'b01000, 5'b10000, 5'b10100, 5'b11000, 5'b11100: begin
                        uop.memory_op = MEM_AMO;
                    end

                    default: begin
                        illegal = 1'b1;
                    end
                endcase
            end

            7'b0010011: begin
                uop.writes_int = 1'b1;
                uop.b_is_imm = 1'b1;
                case (funct3)
                    3'd0: begin
                        uop.alu.group = ALU_ADD;
                    end

                    3'd2, 3'd3: begin
                        uop.alu.group = ALU_OTHER;
                        uop.alu.is_slt = 1'b1;
                        uop.alu.is_unsigned = funct3[0];
                    end

                    3'd4, 3'd6, 3'd7: begin
                        uop.alu.group = ALU_LOGIC;
                        uop.alu.fn = funct3 == 3'd4 ? 3'd0 : funct3 == 3'd6 ? 3'd1 : 3'd2;
                    end

                    3'd1: begin
                        case (funct7)
                            7'h00: begin // slli
                                uop.alu.group = ALU_SHIFT;
                                uop.alu.fn = 3'b001;
                            end

                            7'h14: begin // bseti
                                uop.alu.group = ALU_LOGIC;
                                uop.alu.fn = 3'b101;
                            end

                            7'h24: begin // bclri
                                uop.alu.group = ALU_LOGIC;
                                uop.alu.fn = 3'b110;
                                uop.alu.sub = 1'b1;
                            end

                            7'h34: begin // binvi
                                uop.alu.group = ALU_LOGIC;
                                uop.alu.fn = 3'b100;
                            end

                            7'h30: begin
                                case (rs2)
                                    5'd0, 5'd1, 5'd2: begin // clz, ctz, cpop
                                        uop.unit = UNIT_MULTIPLY;
                                        uop.funct5 = {3'b100, rs2[1:0]};
                                    end

                                    5'd4, 5'd5: begin // sext.b, sext.h
                                        uop.alu.group = ALU_OTHER;
                                        uop.alu.fn = {2'b00, rs2[0]};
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

                    default: begin // funct3 5
                        uop.alu.group = ALU_SHIFT;
                        case (funct7)
                            7'h00: begin // srli
                                uop.alu.fn = 3'b000;
                            end

                            7'h20: begin // srai
                                uop.alu.fn = 3'b100;
                            end

                            7'h30: begin // rori
                                uop.alu.fn = 3'b010;
                            end

                            7'h24: begin // bexti
                                uop.alu.fn = 3'b110;
                            end

                            7'h34: begin // rev8
                                uop.alu.group = ALU_OTHER;
                                uop.alu.fn = 3'd3;
                                illegal = rs2 != 5'h18;
                            end

                            7'h14: begin // orc.b
                                uop.alu.group = ALU_OTHER;
                                uop.alu.fn = 3'd4;
                                illegal = rs2 != 5'd7;
                            end

                            default: begin
                                illegal = 1'b1;
                            end
                        endcase
                    end
                endcase
            end

            7'b0110011: begin
                uop.writes_int = 1'b1;
                case ({funct7, funct3})
                    {7'h00, 3'd0}: begin
                        uop.alu.group = ALU_ADD;
                    end

                    {7'h20, 3'd0}: begin // sub
                        uop.alu.sub = 1'b1;
                    end

                    {7'h10, 3'd2}, {7'h10, 3'd4}, {7'h10, 3'd6}: begin // sh1add, sh2add, sh3add
                        uop.alu.fn = {1'b0, funct3[2:1]};
                    end

                    {7'h00, 3'd2}, {7'h00, 3'd3}: begin
                        uop.alu.group = ALU_OTHER;
                        uop.alu.is_slt = 1'b1;
                        uop.alu.is_unsigned = funct3[0];
                    end

                    {7'h00, 3'd4}, {7'h00, 3'd6}, {7'h00, 3'd7},
                    {7'h20, 3'd4}, {7'h20, 3'd6}, {7'h20, 3'd7}: begin // funct7[5] inverts b
                        uop.alu.group = ALU_LOGIC;
                        uop.alu.fn = funct3 == 3'd4 ? 3'd0 : funct3 == 3'd6 ? 3'd1 : 3'd2;
                        uop.alu.sub = funct7[5];
                    end

                    {7'h00, 3'd1}: begin // sll
                        uop.alu.group = ALU_SHIFT;
                        uop.alu.fn = 3'b001;
                    end

                    {7'h00, 3'd5}: begin // srl
                        uop.alu.group = ALU_SHIFT;
                    end

                    {7'h20, 3'd5}: begin // sra
                        uop.alu.group = ALU_SHIFT;
                        uop.alu.fn = 3'b100;
                    end

                    {7'h30, 3'd1}: begin // rol
                        uop.alu.group = ALU_SHIFT;
                        uop.alu.fn = 3'b011;
                    end

                    {7'h30, 3'd5}: begin // ror
                        uop.alu.group = ALU_SHIFT;
                        uop.alu.fn = 3'b010;
                    end

                    {7'h24, 3'd5}: begin // bext
                        uop.alu.group = ALU_SHIFT;
                        uop.alu.fn = 3'b110;
                    end

                    {7'h14, 3'd1}: begin // bset
                        uop.alu.group = ALU_LOGIC;
                        uop.alu.fn = 3'b101;
                    end

                    {7'h24, 3'd1}: begin // bclr
                        uop.alu.group = ALU_LOGIC;
                        uop.alu.fn = 3'b110;
                        uop.alu.sub = 1'b1;
                    end

                    {7'h34, 3'd1}: begin // binv
                        uop.alu.group = ALU_LOGIC;
                        uop.alu.fn = 3'b100;
                    end

                    {7'h05, 3'd4}, {7'h05, 3'd5}, {7'h05, 3'd6}, {7'h05, 3'd7}: begin // min, minu, max, maxu
                        uop.alu.group = ALU_LOGIC;
                        uop.alu.fn = {funct3[1], 2'd3};
                        uop.alu.is_unsigned = funct3[0];
                    end

                    {7'h04, 3'd4}: begin // zext.h
                        uop.alu.group = ALU_OTHER;
                        uop.alu.fn = 3'd2;
                        illegal = rs2 != 5'd0;
                    end

                    {7'h01, 3'd0}, {7'h01, 3'd1}, {7'h01, 3'd2}, {7'h01, 3'd3}: begin
                        uop.unit = UNIT_MULTIPLY;
                        uop.funct5 = '0;
                    end

                    {7'h01, 3'd4}, {7'h01, 3'd5}, {7'h01, 3'd6}, {7'h01, 3'd7}: begin
                        uop.unit = UNIT_DIVIDE;
                    end

                    default: begin
                        illegal = 1'b1;
                    end
                endcase
            end

            7'b1000011, 7'b1000111, 7'b1001011, 7'b1001111: begin // fused multiply-add
                uop.unit = UNIT_FMA;
                uop.is_fused = 1'b1;
                uop.is_fp = 1'b1;
                uop.writes_fp = 1'b1;
                illegal = !format_ok || !rounding_ok;
            end

            7'b1010011: begin
                uop.is_fp = 1'b1;
                illegal = !format_ok;
                case (instruction[31:27])
                    5'h00, 5'h01, 5'h02: begin // fadd, fsub, fmul
                        uop.unit = UNIT_FMA;
                        uop.writes_fp = 1'b1;
                        illegal = !format_ok || !rounding_ok;
                    end

                    5'h03: begin
                        uop.unit = UNIT_FDIV;
                        uop.writes_fp = 1'b1;
                        illegal = !format_ok || !rounding_ok;
                    end

                    5'h0b: begin // fsqrt
                        uop.unit = UNIT_FDIV;
                        uop.writes_fp = 1'b1;
                        illegal = !format_ok || !rounding_ok || rs2 != 5'd0;
                    end

                    5'h04: begin // fsgnj
                        uop.unit = UNIT_FMISC;
                        uop.writes_fp = 1'b1;
                        illegal = !format_ok || funct3 > 3'd2;
                    end

                    5'h05: begin // fmin, fmax
                        uop.unit = UNIT_FMISC;
                        uop.writes_fp = 1'b1;
                        illegal = !format_ok || funct3 > 3'd1;
                    end

                    5'h08: begin // fcvt.s.d, fcvt.d.s
                        uop.unit = UNIT_FMA;
                        uop.writes_fp = 1'b1;
                        illegal = !format_ok || !rounding_ok || rs2 != {4'b0, !instruction[25]};
                    end

                    5'h14: begin // fle, flt, feq
                        uop.unit = UNIT_FMISC;
                        uop.writes_int = 1'b1;
                        illegal = !format_ok || funct3 > 3'd2;
                    end

                    5'h18: begin // fcvt.w, fcvt.wu
                        uop.unit = UNIT_FMISC;
                        uop.writes_int = 1'b1;
                        illegal = !format_ok || !rounding_ok || rs2 > 5'd1;
                    end

                    5'h1a: begin // fcvt from w, wu
                        uop.unit = UNIT_FMA;
                        uop.writes_fp = 1'b1;
                        illegal = !format_ok || !rounding_ok || rs2 > 5'd1;
                    end

                    5'h1c: begin // fmv.x.w, fclass
                        uop.unit = UNIT_FMISC;
                        uop.writes_int = 1'b1;
                        illegal = !format_ok || rs2 != 5'd0 || funct3 > 3'd1 || (funct3 == 3'd0 && instruction[25]);
                    end

                    5'h1e: begin // fmv.w.x
                        uop.unit = UNIT_FMISC;
                        uop.writes_fp = 1'b1;
                        illegal = instruction[26:25] != 2'b00 || rs2 != 5'd0 || funct3 != 3'd0;
                    end

                    default: begin
                        illegal = 1'b1;
                    end
                endcase
            end

            7'b0001111: begin
                uop.unit = UNIT_SYSTEM;
                case (funct3)
                    3'd0: begin
                        // Accesses leave a hart in order, except that a load can pass an older
                        // store. Only a fence with W or O before R or I has to wait.
                        if (|(instruction[27:24] & 4'b0101) && |(instruction[23:20] & 4'b1010)) begin
                            uop.system_op = SYS_FENCE;
                        end
                        else begin
                            uop.unit = UNIT_ALU;
                            uop.rs1 = 5'd0;
                            uop.b_is_imm = 1'b1;
                        end
                    end

                    3'd1: begin
                        uop.system_op = SYS_FENCE_I;
                    end

                    default: begin
                        illegal = 1'b1;
                    end
                endcase
            end

            7'b1110011: begin
                uop.unit = UNIT_SYSTEM;
                if (funct3 == 3'd2 && instruction[31:20] == 12'hf14 && rs1 == 5'd0) begin // csrr rd, mhartid
                    uop.unit = UNIT_ALU;
                    uop.b_is_imm = 1'b1;
                    uop.imm = HART_ID;
                    uop.writes_int = 1'b1;
                end
                else if (funct3 == 3'd0) begin
                    case (instruction)
                        32'h00000073: begin
                            uop.system_op = SYS_ECALL;
                        end

                        32'h00100073: begin
                            uop.system_op = SYS_EBREAK;
                        end

                        32'h30200073: begin
                            uop.system_op = SYS_MRET;
                        end

                        32'h10500073: begin
                            uop.system_op = SYS_WFI;
                        end

                        default: begin
                            illegal = 1'b1;
                        end
                    endcase
                end
                else begin
                    uop.system_op = SYS_CSR;
                    uop.writes_int = 1'b1;
                    illegal = funct3 == 3'd4;
                end
            end

            default: begin
                illegal = 1'b1;
            end
        endcase

        // The registers read depend on few bits once the encoding is legal. A
        // source can count as read although its field is zero, as rs2 of lr.w.
        is_fused = opcode[6:4] == 3'b100;
        case (opcode[6:2])
            5'b01101, 5'b00101, 5'b11011, 5'b00011, 5'b10000, 5'b10001, 5'b10010, 5'b10011: begin
                uop.reads_a = 1'b0;
            end

            5'b10100: begin // conversions and moves from an integer
                uop.reads_a = instruction[31] && instruction[30] && instruction[28];
            end

            5'b11100: begin
                uop.reads_a = !funct3[2];
            end

            default: begin
                uop.reads_a = 1'b1;
            end
        endcase
        uop.reads_b = opcode[6:2] == 5'b11000 || opcode[6:2] == 5'b01000 || opcode[6:2] == 5'b01011 ||
            opcode[6:2] == 5'b01100;
        uop.reads_fa = is_fused || (opcode[6:2] == 5'b10100 && !(instruction[31] && instruction[30] && instruction[28]));
        uop.reads_fb = is_fused || (opcode[6:2] == 5'b10100 && !instruction[30]) || opcode[6:2] == 5'b01001;
        uop.reads_fc = is_fused;

        stops = illegal || fetch_fault;
        if (stops) begin
            uop.system_op = fetch_fault ? SYS_FETCH_FAULT : SYS_ILLEGAL;
        end
        if (rd == 5'd0) begin
            uop.writes_int = 1'b0;
        end
        if (!uop.reads_a) begin
            uop.rs1 = 5'd0;
        end
        if (!uop.reads_b) begin
            uop.rs2 = 5'd0;
        end

        uop.can_be_late = uop.unit == UNIT_ALU || uop.unit == UNIT_BRANCH;
        uop.early_a = uop.reads_a && !uop.can_be_late;
        uop.early_b = uop.reads_b && !uop.can_be_late && !(uop.unit == UNIT_MEMORY && uop.memory_op == MEM_STORE);
        uop.result_early = uop.unit == UNIT_ALU || uop.unit == UNIT_BRANCH;
        uop.result_quick = uop.result_early && uop.alu.group != ALU_SHIFT &&
            !(uop.alu.group == ALU_OTHER && uop.alu.is_slt) &&
            !(uop.alu.group == ALU_LOGIC && (uop.alu.fn[2] || uop.alu.fn[1:0] == 2'd3));
        uop.result_word = uop.unit == UNIT_MEMORY && uop.memory_op != MEM_STORE && funct3 == 3'd2;
        uop.result_slow = uop.unit == UNIT_FMISC && uop.funct5 == 5'h18;
        uop.is_control = uop.unit == UNIT_BRANCH || uop.unit == UNIT_JALR;
        uop.is_call = (uop.is_jal || uop.unit == UNIT_JALR) && (rd == 5'd1 || rd == 5'd5);
        uop.is_return = uop.unit == UNIT_JALR && !uop.is_call && (rs1 == 5'd1 || rs1 == 5'd5);
        uop.is_fp_arithmetic = uop.unit == UNIT_FMA || uop.unit == UNIT_FMISC || uop.unit == UNIT_FDIV;
        uop.uses_rounding = uop.unit == UNIT_FMA || uop.unit == UNIT_FDIV ||
            (uop.unit == UNIT_FMISC && uop.funct5 == 5'h18);
    end
endmodule
