`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH

// Native ISA of the Vela core and the micro-operation types its units share.
// The RTL fixes the ISA; no manifest setting changes it.
package core_uarch_pkg;
    // MISA bits A, D, F, I and M. B is the set Zba, Zbb and Zbs.
    localparam logic [25:0] ISA_EXTENSIONS = 26'h000112b;
    localparam string ISA_MARCH = "rv32imafdb_zicsr_zifencei";
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam int RESERVATION_BYTES = 32;

    // Result group of the single-cycle ALU.
    typedef enum logic [1:0] {
        ALU_ADD,     // add, sub, sh1add..sh3add
        ALU_LOGIC,   // and, or, xor, their inverted forms, Zbs bit updates, minimum and maximum
        ALU_SHIFT,   // shifts, rotates and bext
        ALU_OTHER    // slt, sltu, sext.b, sext.h, zext.h, rev8, orc.b
    } alu_group_t;

    typedef struct packed {
        alu_group_t group;
        logic is_slt;        // within ALU_OTHER
        logic [2:0] fn;      // meaning depends on group; see alu.sv
        logic sub;           // subtract; also inverts operand b of ALU_LOGIC
        logic is_unsigned;   // compare as unsigned
    } alu_op_t;

    // Unit that executes an instruction.
    typedef enum logic [3:0] {
        UNIT_ALU,
        UNIT_BRANCH,  // conditional branch and jal
        UNIT_JALR,
        UNIT_MEMORY,
        UNIT_MULTIPLY, // mul family, clz, ctz, cpop
        UNIT_DIVIDE,
        UNIT_FMA,     // floating-point add, multiply, fused and conversions to floating point
        UNIT_FMISC,   // three-stage floating-point moves, compares and conversions to integer
        UNIT_FDIV,    // fdiv and fsqrt
        UNIT_SYSTEM   // executes alone in the drained pipeline
    } unit_t;

    typedef enum logic [3:0] {
        SYS_CSR,
        SYS_FENCE,
        SYS_FENCE_I,
        SYS_WFI,
        SYS_MRET,
        SYS_ECALL,
        SYS_EBREAK,
        SYS_ILLEGAL,
        SYS_FETCH_FAULT
    } system_op_t;

    typedef enum logic [2:0] {
        MEM_LOAD,
        MEM_STORE,
        MEM_LR,
        MEM_SC,
        MEM_AMO
    } memory_op_t;

    typedef struct packed {
        unit_t unit;
        alu_op_t alu;
        logic [2:0] funct3;
        logic [4:0] funct5;   // instruction[31:27]
        logic is_double;      // floating-point format is D
        logic [1:0] fma_op;   // instruction[3:2] of the fused opcodes
        logic is_fused;
        logic [4:0] rd;
        logic [4:0] rs1;      // integer sources; x0 when the instruction has none
        logic [4:0] rs2;
        logic [4:0] fs1;      // raw source fields, used as floating-point sources
        logic [4:0] fs2;
        logic [4:0] fs3;
        logic writes_int;
        logic writes_fp;
        logic reads_a;        // integer rs1
        logic reads_b;        // integer rs2
        logic reads_fa;
        logic reads_fb;
        logic reads_fc;
        logic a_is_pc;
        logic b_is_imm;
        logic is_jal;
        logic target_misaligned; // branch or jal offset is not a multiple of four
        memory_op_t memory_op;
        logic is_fp_memory;
        system_op_t system_op;
        logic is_fp;          // illegal while mstatus.FS is off
        logic uses_rounding;  // funct3 is a rounding mode
        logic early_a;        // a must be available at issue
        logic early_b;
        logic can_be_late;    // executes in X3 when an operand is not available at issue
        logic result_early;   // the ALU supplies the result
        logic result_quick;   // and its quick output has it in time to bypass it
        logic result_word;    // the result is a word read from memory
        logic result_slow;    // a conversion to integer; the result is ready in X4
        logic is_control;
        logic is_call;
        logic is_return;
        logic is_fp_arithmetic; // uses the floating-point issue port
        logic [31:0] imm;
    } uop_t;

    // The part of a micro-operation that decides whether it can issue. The field names
    // that uop_t also has mean the same.
    typedef struct packed {
        logic [4:0] rd;
        logic [4:0] fs1;         // integer sources as well
        logic [4:0] fs2;
        logic [4:0] fs3;
        logic writes_int;
        logic writes_fp;
        logic reads_a;
        logic reads_b;
        logic reads_fa;
        logic reads_fb;
        logic reads_fc;
        logic a_is_pc;
        logic is_jal;
        logic target_misaligned;
        logic early_a;
        logic early_b;
        logic can_be_late;
        logic result_early;
        logic result_quick;
        logic result_word;
        logic result_slow;
        logic is_control;
        logic is_jalr;
        logic is_memory;
        logic is_store;
        logic is_multiply;       // uses the multiplier's or divider's operand path
        logic is_divide;
        logic is_fdivide;
        logic is_fp_arithmetic;
        logic is_fp;
        logic is_system;         // or illegal, or not fetched
        logic dynamic_rounding;  // rounds as frm says
        logic writes_p1;         // writes the floating-point registers from X4
        logic uses_special;      // its integer result comes from a unit other than the ALU
    } issue_t;

    function automatic issue_t issue_part(input uop_t u, input logic stops);
        issue_t i;
        i.rd = u.rd;
        i.fs1 = u.fs1;
        i.fs2 = u.fs2;
        i.fs3 = u.fs3;
        i.writes_int = u.writes_int;
        i.writes_fp = u.writes_fp;
        i.reads_a = u.reads_a;
        i.reads_b = u.reads_b;
        i.reads_fa = u.reads_fa;
        i.reads_fb = u.reads_fb;
        i.reads_fc = u.reads_fc;
        i.a_is_pc = u.a_is_pc;
        i.is_jal = u.is_jal;
        i.target_misaligned = u.target_misaligned;
        i.early_a = u.early_a;
        i.early_b = u.early_b;
        i.can_be_late = u.can_be_late;
        i.result_early = u.result_early;
        i.result_quick = u.result_quick;
        i.result_word = u.result_word;
        i.result_slow = u.result_slow;
        i.is_control = u.is_control;
        i.is_jalr = u.unit == UNIT_JALR;
        i.is_memory = u.unit == UNIT_MEMORY;
        i.is_store = u.unit == UNIT_MEMORY && u.memory_op == MEM_STORE;
        i.is_multiply = u.unit == UNIT_MULTIPLY || u.unit == UNIT_DIVIDE;
        i.is_divide = u.unit == UNIT_DIVIDE;
        i.is_fdivide = u.unit == UNIT_FDIV;
        i.is_fp_arithmetic = u.is_fp_arithmetic;
        i.is_fp = u.is_fp;
        i.is_system = u.unit == UNIT_SYSTEM || stops;
        i.dynamic_rounding = u.uses_rounding && u.funct3 == 3'd7;
        i.writes_p1 = u.writes_fp && u.unit != UNIT_FMA && u.unit != UNIT_FDIV;
        i.uses_special = u.writes_int && !u.result_early && !u.result_word && u.unit != UNIT_JALR;
        return i;
    endfunction

    // Position of an instruction in the fetch stream.
    typedef struct packed {
        logic [3:0] group;    // fetch-group identifier
        logic [1:0] slot;     // word within the 16-byte group
        logic predicted_taken;
    } tag_t;

    // Predictor state read with a fetch group and returned at branch resolution.
    typedef struct packed {
        logic [11:0] index_history; // selected the global counters; can lack the preceding group
        logic [11:0] history;       // before the group
        logic [1:0] conditional; // the half holds a conditional branch known to the target buffer
        logic [1:0] conditional_slot; // its word within the half
        logic [1:0][1:0] global_counter;
        logic [1:0][1:0] local_counter;
        logic [1:0][1:0] chooser;
        logic [2:0] ras_pointer;
    } prediction_t;

    // Speculative history before the instruction in slot, which was reached because
    // the older branches of its group were not taken.
    function automatic logic [11:0] history_before(input prediction_t p, input logic [1:0] slot);
        logic low;
        logic high;
        low = p.conditional[0] && {1'b0, p.conditional_slot[0]} < slot;
        high = p.conditional[1] && {1'b1, p.conditional_slot[1]} < slot;
        return (low && high) ? {p.history[9:0], 2'b00} : (low || high) ? {p.history[10:0], 1'b0} : p.history;
    endfunction

    // Final direction of a branch or jump, sent from execution to the predictor.
    typedef struct packed {
        logic valid;
        logic conditional;
        logic taken;
        logic allocate;       // write the target buffer
        logic is_call;
        logic is_return;
        logic is_indirect;
        logic [31:2] pc;
        logic [31:2] target;
        prediction_t prediction;
    } resolution_t;
endpackage
`endif
