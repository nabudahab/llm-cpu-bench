`ifndef VELOCITY_UARCH_PKG_VH
`define VELOCITY_UARCH_PKG_VH
`include "core_config.vh"
`include "riscv_pkg.vh"
// Array benches share this header across all tile instances.
`include "velocity_float_pkg.vh"

package core_uarch_pkg;
    // The decoder implements this complete profile. Each LR reserves its word.
    localparam logic [25:0] ISA_EXTENSIONS = 26'h000112b; // I, M, A, F, D and B
    localparam string ISA_MARCH = "rv32imafdb_zbkb_zicond_zicsr_zifencei";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam int RESERVATION_BYTES = 4;
    localparam int BTB_INDEX_W = `PRISM_CORE_BTB_INDEX_W;
    localparam int ISSUE_LANES = `PRISM_CORE_ISSUE_LANES;
    localparam int WORKER_LANES = `PRISM_CORE_WORKER_LANES;

    typedef logic [31:0] value_t;
    typedef logic [4:0] reg_id_t;
    typedef enum logic [5:0] {
        ADD, SUB, XOR_OP, OR_OP, AND_OP, XNOR_OP, ORN, ANDN, SLT, SLTU,
        SLL, SRL, SRA, ROL, ROR, SH1ADD, SH2ADD, SH3ADD,
        SEXT_B, SEXT_H, ZEXT_H, ORC_B, REV8,
        BSET, BCLR, BINV, BEXT, CZERO_EQZ, CZERO_NEZ, LINK,
        PACK, PACKH, BREV8, ZIP, UNZIP, MINMAX
    } operation_t;

    // Reference to a fetch record in the direction predictor.
    typedef logic [4:0] history_t;
    typedef struct packed {
        history_t history;
        value_t pc;
        value_t guess; // predicted taken target
        logic predicted;
        logic fetch_fault;
        value_t insn; // unmodified word for traps, funct fields and debug
        value_t imm;
        reg_id_t rs1; // zero for an unused operand
        reg_id_t rs2;
        reg_id_t rd; // zero suppresses dependency checks and writeback
        // Cache the remaining fields verbatim.
        logic illegal;
        operation_t op;
        logic immediate;
        logic literal; // result is imm before execution
        logic use_pc;
        logic memory;
        logic store; // includes SC and read-modify-write operations
        logic lr;
        logic sc;
        logic amo;
        logic multiply;
        logic divide;
        logic count; // CLZ, CTZ or CPOP
        logic fp;
        logic arithmetic; // pipelined floating-point arithmetic or conversion
        logic fp_integer; // integer destination, including a discarded x0 result
        logic reads_frs1;
        logic reads_frs2;
        logic reads_frs3;
        logic writes_frd;
        logic branch;
        logic jump;
        logic indirect;
        logic csr;
        logic ecall;
        logic ebreak;
        logic mret;
        logic wfi;
        logic barrier; // order earlier stores before this fence
        logic fence_i;
        logic clean; // publish dirty data before output to devices
    } decoded_t;

    // Only one format contributes bits to the immediate. An atomic
    // instruction has no displacement and selects none.
    typedef struct packed {
        logic upper;
        logic jump;
        logic branch;
        logic store;
        logic basic;
    } format_t;

    // Exclude the probe's predictor index, PC, predicted target and
    // two status bits, then the instruction, immediate and three
    // register numbers. The raw encoding supplies these latter fields.
    localparam int PROBE_BITS = $bits(history_t) + 2*$bits(value_t) + 2;
    localparam int OPERAND_BITS = 2*$bits(value_t) + 3*$bits(reg_id_t);
    typedef logic [$bits(decoded_t)-PROBE_BITS-OPERAND_BITS-1:0] controls_t;
    typedef struct packed {
        value_t insn;
        format_t shape;
        logic reads_rs1;
        logic reads_rs2;
        logic writes_rd;
        controls_t controls;
    } cached_t;

    function automatic decoded_t expand_word(
        input cached_t word,
        input value_t pc,
        input history_t history,
        input logic predicted,
        input value_t guess,
        input logic fault
    );
        decoded_t d;
        value_t insn;
        insn = word.insn;
        d = decoded_t'(word.controls);
        d.history = history;
        d.pc = pc;
        d.guess = guess;
        d.predicted = predicted;
        d.fetch_fault = fault;
        d.insn = insn;
        d.rs1 = word.reads_rs1 ? insn[19:15] : '0;
        d.rs2 = word.reads_rs2 ? insn[24:20] : '0;
        d.rd = word.writes_rd ? insn[11:7] : '0;
        d.imm = ({32{word.shape.basic}} & {{20{insn[31]}}, insn[31:20]}) |
            ({32{word.shape.upper}} & {insn[31:12], 12'd0}) |
            ({32{word.shape.jump}} & {{12{insn[31]}}, insn[19:12], insn[20], insn[30:21], 1'b0}) |
            ({32{word.shape.branch}} & {{20{insn[31]}}, insn[7], insn[30:25], insn[11:8], 1'b0}) |
            ({32{word.shape.store}} & {{20{insn[31]}}, insn[31:25], insn[11:7]});
        return d;
    endfunction

    function automatic value_t extend_load(
        input value_t word,
        input logic [1:0] offset,
        input logic [2:0] kind
    );
        value_t shifted;
        shifted = word >> (8 * offset);
        case (kind[1:0])
            0: begin
                return {{24{shifted[7] && !kind[2]}}, shifted[7:0]};
            end

            1: begin
                return {{16{shifted[15] && !kind[2]}}, shifted[15:0]};
            end

            default: begin
                return word;
            end
        endcase
    endfunction

    function automatic logic control_flow(input decoded_t d);
        return d.branch || d.jump;
    endfunction

    function automatic logic serial(input decoded_t d);
        return d.csr || d.ecall || d.ebreak || d.wfi || d.mret || d.fence_i || d.clean ||
            d.illegal || d.fetch_fault || d.divide;
    endfunction

    function automatic logic late(input decoded_t d);
        return d.memory || d.multiply || d.count || d.fp_integer;
    endfunction

    function automatic logic [31:0] fp_writes(input decoded_t d);
        if (d.fp && !d.fp_integer && !d.store) begin
            return 32'd1 << d.insn[11:7];
        end
        return 0;
    endfunction

    // Expand only the ports used by the instruction. Overlapping
    // sources and destinations share a bit in the interlock.
    function automatic logic [31:0] fp_access(input decoded_t d);
        return (d.reads_frs1 ? 32'd1 << d.insn[19:15] : 0) |
            (d.reads_frs2 ? 32'd1 << d.insn[24:20] : 0) |
            (d.reads_frs3 ? 32'd1 << d.insn[31:27] : 0) |
            (d.writes_frd ? 32'd1 << d.insn[11:7] : 0);
    endfunction

    function automatic logic depends(input decoded_t consumer, input reg_id_t rd);
        return rd != 0 && (consumer.rs1 == rd || consumer.rs2 == rd);
    endfunction

    // A late second operation takes the primary port in M. The older
    // instruction must be free of synchronous faults. A direct transfer
    // can annul the younger operation before it reaches memory.
    function automatic logic simple(input decoded_t d);
        return !late(d) && !d.fp && !d.indirect && !(control_flow(d) && d.imm[1]);
    endfunction

    function automatic logic store_bypass(input decoded_t first, input decoded_t second);
        return second.store && first.rd != 0 && first.rd == second.rs2;
    endfunction

    // The pair {rs1 bit, rs2 bit} indexes the result for one output bit.
    function automatic logic [3:0] boolean_table(input operation_t op);
        case (op)
            XOR_OP: begin
                return 4'b0110;
            end

            OR_OP: begin
                return 4'b1110;
            end

            AND_OP: begin
                return 4'b1000;
            end

            XNOR_OP: begin
                return 4'b1001;
            end

            ORN: begin
                return 4'b1101;
            end

            ANDN: begin
                return 4'b0100;
            end

            default: begin
                return 0;
            end
        endcase
    endfunction

    // BREV8 reverses the eight bits within each byte.
    function automatic value_t reverse_bits_in_bytes(input value_t source);
        value_t result;
        for (int i = 0; i < 32; i++) begin
            result[i] = source[i ^ 7];
        end
        return result;
    endfunction

    function automatic logic foldable(input decoded_t first, input decoded_t second);
        logic independent_bits;
        independent_bits = |boolean_table(second.op) || (second.op inside {SEXT_B, SEXT_H, ZEXT_H, REV8, BREV8});
        return (!late(first) || (first.memory && !first.store && !first.fp)) && independent_bits;
    endfunction

    function automatic logic chain_add(input decoded_t first, input decoded_t second);
        return !late(first) && !late(second) && !first.literal &&
            (first.op == ADD || |boolean_table(first.op)) && second.op == ADD &&
            (second.insn[6:0] inside {riscv_pkg::RTYPE, riscv_pkg::ITYPE}) &&
            second.rs1 != second.rs2;
    endfunction

    // FEQ, FLT and FLE write one Boolean bit. A following equality
    // branch against zero can test that bit at retirement.
    function automatic logic compare_branch(input decoded_t first, input decoded_t second);
        return first.fp_integer && first.insn[31:27] == 20 && first.rd != 0 && !first.predicted &&
            second.branch && second.insn[14:13] == 0 && !second.imm[1] &&
            ((first.rd == second.rs1 && second.rs2 == 0) ||
            (first.rd == second.rs2 && second.rs1 == 0));
    endfunction

    // A branch against zero can test the original byte or halfword.
    // Both lanes use the same input without a second ALU in series.
    function automatic logic test_extension(input decoded_t first, input decoded_t second);
        logic check_sign;
        logic check_zero;
        check_sign = second.insn[14:13] == 2 && first.rd == second.rs1 && second.rs2 == 0;
        check_zero = second.insn[14:13] == 0 && ((first.rd == second.rs1 && second.rs2 == 0) ||
            (first.rd == second.rs2 && second.rs1 == 0));
        return second.branch && first.rd != 0 && (check_zero || check_sign) &&
            (first.op inside {SEXT_B, SEXT_H, ZEXT_H});
    endfunction

    // Neighboring SWs can share one RAM beat when their common base is
    // aligned to eight bytes. The primary lane checks that condition in M.
    function automatic logic store_pair(input decoded_t first, input decoded_t second);
        return first.insn[6:0] == riscv_pkg::STYPE && second.insn[6:0] == riscv_pkg::STYPE &&
            first.insn[14:12] == 2 && second.insn[14:12] == 2 &&
            !first.fetch_fault && !second.fetch_fault && first.rs1 == second.rs1 &&
            first.imm[11:3] == second.imm[11:3] && first.imm[2:0] == 0 && second.imm[2:0] == 4;
    endfunction

    // When neither instruction can redirect or fault on its own,
    // both writes retire at one boundary. Keep the first value inside
    // the pair and forward only the second to later groups.
    function automatic logic coalesce(input decoded_t first, input decoded_t second);
        return !late(first) && !first.fp && !late(second) && !second.fp &&
            !control_flow(first) && !control_flow(second) && !first.predicted && !second.predicted;
    endfunction

    function automatic logic pairable(input decoded_t first, input decoded_t second);
        return !serial(first) && !serial(second) && !first.barrier && !second.barrier &&
            ((!late(second) && !second.fp) || simple(first)) &&
            (first.rd == 0 || ((first.rd != second.rd || coalesce(first, second)) &&
            (first.literal || foldable(first, second) ||
            chain_add(first, second) || compare_branch(first, second) || test_extension(first, second) ||
            (first.rd != second.rs1 && (first.rd != second.rs2 || second.store)))));
    endfunction

    typedef struct packed {
        history_t history;
        logic transfer;
        logic conditional;
        logic call;
        logic ret;
        logic taken;
        logic predicted;
        value_t pc;
        value_t target;
    } training_t;

    function automatic training_t train_branch(input decoded_t d, input logic taken, input value_t target);
        training_t t;
        t.history = d.history;
        t.transfer = control_flow(d);
        t.conditional = d.branch;
        t.call = d.jump && (d.rd == 1 || d.rd == 5);
        t.ret = d.indirect && d.rd == 0 && (d.rs1 == 1 || d.rs1 == 5) && d.imm == 0;
        t.taken = taken;
        t.predicted = d.predicted;
        t.pc = d.pc;
        t.target = target;
        return t;
    endfunction

    // R prepares a one-hot forwarding choice. Each execution lane
    // and the multiplier use the same priority and the same data ports.
    typedef struct packed {
        value_t value;
        logic saved;
        logic primary;
        logic secondary;
        logic third;
        logic fourth;
        logic history;
        logic writeback;
    } operand_t;

    function automatic value_t bypass(
        input operand_t source,
        input value_t m0,
        input value_t m1,
        input value_t m2,
        input value_t m3,
        input value_t h0,
        input value_t w0
    );
        return ({32{source.saved}} & source.value) |
            ({32{source.primary}} & m0) | ({32{source.secondary}} & m1) |
            ({32{source.third}} & m2) | ({32{source.fourth}} & m3) |
            ({32{source.history}} & h0) | ({32{source.writeback}} & w0);
    endfunction

    // Predecode the controls that drive an entire word before X.
    typedef struct packed {
        logic left;
        logic right;
        logic rotate;
        logic extend_sign;
        logic subtract;
        logic use_adder;
        logic extremum;
        logic [1:0] scale;
        logic [3:0] truth;
    } mode_t;

    function automatic mode_t lane_mode(input operation_t op);
        mode_t mode;
        mode.left = op inside {SLL, ROL};
        mode.right = op inside {SRL, SRA, ROR};
        mode.rotate = op inside {ROL, ROR};
        mode.extend_sign = op == SRA;
        mode.subtract = op == SUB;
        mode.extremum = op == MINMAX;
        mode.use_adder = op inside {ADD, SUB, SH1ADD, SH2ADD, SH3ADD};
        mode.scale[1] = op inside {SH2ADD, SH3ADD};
        mode.scale[0] = op inside {SH1ADD, SH3ADD};
        mode.truth = boolean_table(op);
        return mode;
    endfunction

    typedef struct packed {
        decoded_t d;
        mode_t mode;
        operand_t a;
        operand_t b;
        value_t relative; // PC plus the sign-extended displacement
        value_t even_base; // rs1 producing the predicted JALR sum
        value_t odd_base; // rs1 producing that sum plus one
    } execute_t;

    typedef struct packed {
        decoded_t d;
        value_t result;
        value_t a;
        value_t b;
        value_t address;
        value_t target;
        logic taken;
        logic miss;
        value_t sequential;
    } result_t;

    function automatic value_t following_pc(input result_t r);
        return r.taken ? r.target : r.sequential;
    endfunction
endpackage
`endif
