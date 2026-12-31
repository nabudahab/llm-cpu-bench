`ifndef TANDEM_PKG_VH
`define TANDEM_PKG_VH
`include "hart_memory_pkg.vh"

// Types shared by Tandem's pipeline. Stage names: D (decode and pairing), R
// (register read and issue), E1 (early ALU, address, FPU stage 1), E2 (RAM
// data), E3 (late ALU) and W (commit). Instructions that enter E1 never stall.
package tandem_pkg;
    localparam int RAS_W = 3;
    localparam int HISTORY_W = 12;
    localparam int ROW_W = 12; // index of the rows of history-based direction counters
    localparam int BLOCK_ID_W = 4;
    localparam int LINE_W = 10; // index of the instruction cache's 16-byte lines and of the target table
    localparam int TAG_LOW = LINE_W + 4; // lowest address bit above that index
    localparam int TAG_W = 19 - TAG_LOW; // with bit 31, what near_pc_t keeps above the index

    // Lane A holds memory operations and lane B multi-cycle arithmetic; either
    // takes simple integer operations and control transfers.
    typedef enum logic [1:0] {
        PLACE_ANY,
        PLACE_A,
        PLACE_B,
        PLACE_ALONE // serialized through the system unit
    } place_t;

    // Earliest point at which another instruction can take an integer result.
    typedef enum logic [1:0] {
        READY_E1, // end of E1: simple ALU
        READY_E2, // end of E2: word load
        READY_E3, // start of E3: other loads, slow_alu, MIN and MAX, floating-point compare
        READY_W // start of W: late ALU, float-to-integer conversion
    } ready_t;

    // Stored with each instruction in the instruction cache.
    typedef struct packed {
        place_t place;
        logic control; // branch, JAL or JALR
        logic late_ok; // may execute in the late ALU
        logic uses_rs1;
        logic uses_rs2;
        logic writes_rd; // an integer register other than x0
        ready_t ready; // of rd, when the instruction executes early
        logic uses_fs1;
        logic uses_fs2;
        logic uses_fx; // float store data (rs2 field) or fused addend (rs3 field)
        logic writes_fd;
        logic is_float; // needs mstatus.FS on
        logic dynamic_rm;
        logic illegal;
    } predecode_t;

    // An illegal instruction goes to the system unit alone and names no register.
    function automatic predecode_t legal_only(input predecode_t pre);
        predecode_t checked;
        checked = pre;
        if (pre.illegal) begin
            checked = '0;
            checked.place = PLACE_ALONE;
            checked.illegal = 1'b1;
        end
        return checked;
    endfunction

    // One instruction in the instruction buffer.
    typedef struct packed {
        logic [31:0] instruction;
        predecode_t pre;
        logic pair; // may issue in the same cycle as its predecessor
        logic fault; // the fetch failed; instruction is meaningless
        logic [1:0] position; // within its 16-byte fetch block
        logic [BLOCK_ID_W-1:0] block;
    } slot_t;

    // Two-bit direction counters for the four positions of a fetch block.
    typedef struct packed {
        logic [3:0][1:0] by_history; // the row depends on the recent outcomes
        logic [3:0][1:0] by_address;
        logic [3:0][1:0] choice; // upper half: trust by_history
    } counters_t;

    // State of the predictor before a fetch block, kept for the instructions in it.
    typedef struct packed {
        logic [31:4] pc;
        logic [ROW_W-1:0] row; // of by_history
        logic [HISTORY_W-1:0] history;
        logic [RAS_W-1:0] ras_pointer;
    } block_t;

    // Where a fetch block ends, by half and undecoded because it arrives last. The
    // first half with taken set ends the block; without one it extends to
    // position 3.
    typedef struct packed {
        logic [1:0] taken;
        logic [1:0] last; // position of the taken instruction within the half
    } block_end_t;

    // The prediction for a fetch block, which arrives late in the cycle of the check.
    typedef struct packed {
        logic taken; // it ends with an instruction predicted taken
        logic [1:0] taken_position; // of that instruction
        logic [31:2] target; // of that instruction
        counters_t counters;
        logic early_branch; // a known branch at position 0 or 1 shifted into the history
    } prediction_t;

    // Restart of fetch at pc. The history and return-stack pointer are the
    // state after the last instruction kept.
    typedef struct packed {
        logic valid;
        logic [31:2] pc;
        logic [HISTORY_W-1:0] history;
        logic [RAS_W-1:0] ras_pointer;
        logic push; // the last instruction kept is a call returning to link
        logic [31:2] link;
    } redirect_t;

    typedef enum logic [1:0] {
        BRANCH_CONDITIONAL,
        BRANCH_JUMP,
        BRANCH_CALL,
        BRANCH_RETURN
    } branch_t;

    // Outcome of one control transfer for the predictor.
    typedef struct packed {
        logic valid;
        branch_t kind;
        logic taken;
        logic insert; // write or replace its target entry
        logic [31:2] pc;
        logic [31:2] target;
        logic [ROW_W-1:0] row;
        counters_t counters;
    } train_t;

    // Tandem caches and predicts only instructions in RAM and ROM, whose
    // addresses these 17 bits distinguish.
    typedef logic [16:0] near_pc_t;

    function automatic near_pc_t near_pc(input logic [31:2] pc);
        return {pc[31], pc[17:2]};
    endfunction

    function automatic logic [31:2] far_pc(input near_pc_t pc);
        return {pc[16], 13'b0, pc[15:0]};
    endfunction

    typedef enum logic [1:0] {
        ALU_ADD,
        ALU_SHIFT,
        ALU_LOGIC,
        ALU_MISC
    } alu_select_t;

    typedef enum logic [1:0] {
        LOGIC_AND,
        LOGIC_OR,
        LOGIC_XOR,
        LOGIC_B
    } logic_op_t;

    typedef enum logic [3:0] {
        MISC_SLT,
        MISC_SLTU,
        MISC_SEXT_B,
        MISC_SEXT_H,
        MISC_ZEXT_H,
        MISC_REV8,
        MISC_ORC_B,
        MISC_CZERO_EQZ,
        MISC_CZERO_NEZ
    } misc_op_t;

    typedef struct packed {
        alu_select_t select;
        logic add; // select is ALU_ADD
        logic shift; // select is ALU_SHIFT
        logic shift_all; // likewise, and bits 31 to 1 of the result are kept
        logic subtract;
        logic [1:0] scale; // SHnADD shift of operand a
        logic_op_t logic_op;
        logic invert_b;
        logic single_bit; // operand b becomes 1 << b[4:0]
        logic shift_left;
        logic shift_arithmetic;
        logic rotate;
        logic extract; // keep only bit 0 of the shift result
        misc_op_t misc;
    } alu_control_t;

    typedef enum logic [2:0] {
        MULDIV_MUL,
        MULDIV_MULH,
        MULDIV_MULHSU,
        MULDIV_MULHU,
        MULDIV_CLZ,
        MULDIV_CTZ,
        MULDIV_CPOP
    } slow_op_t;

    // Operations that the system unit executes at commit.
    typedef enum logic [3:0] {
        SYS_NONE,
        SYS_CSR,
        SYS_FENCE,
        SYS_FENCE_I,
        SYS_ECALL,
        SYS_EBREAK,
        SYS_MRET,
        SYS_WFI,
        SYS_ATOMIC,
        SYS_DIVIDE,
        SYS_ILLEGAL,
        SYS_FETCH_FAULT,
        SYS_INTERRUPT
    } sys_op_t;

    // Why an instruction that reached W must be fetched and issued again.
    typedef enum logic [1:0] {
        REDO_NONE,
        REDO_AGAIN, // a store ahead of this load had no data to forward yet
        REDO_ALONE, // needs the system unit: a device access or an exception
        REDO_ASSIST // floating-point operation for the fused unit
    } redo_t;

    // Location of an integer source operand's producer while its consumer
    // waits in R. stage 0 is the register file and 1 to 4 are E1 to W.
    typedef struct packed {
        logic same; // produced by the older instruction of the same packet
        logic [2:0] stage;
        logic lane; // 1 for lane B
        ready_t ready;
        logic has; // R can bypass the value
        logic can; // the value can be captured on the way to E3
    } int_source_t;

    // The same for a floating-point operand. Arithmetic results continue past
    // W, up to stage FP_WRITE.
    typedef struct packed {
        logic [2:0] stage;
        logic from_load;
        logic is_double;
        logic has; // R can bypass the value
    } fp_source_t;

    localparam logic [2:0] FP_WRITE = 3'd5; // the FPU's register write follows E1 by four cycles

    // Controls that execution needs from one instruction.
    typedef struct packed {
        alu_control_t alu;
        logic compare_signed;
        logic min_max; // selected in E2
        logic maximum;
        slow_op_t slow_op;
        logic is_slow; // result from slow_alu
        logic a_is_pc;
        logic b_is_immediate;
        logic load;
        logic store;
        logic branch;
        logic jump;
        logic jump_register;
        logic [1:0] size; // log2 of the access's bytes
        logic is_unsigned;
        logic float; // floating-point access or operation
    } execute_t;

    // The packet's control transfer. A packet holds at most one.
    typedef struct packed {
        logic valid;
        logic lane_b;
        logic conditional;
        logic jump_register;
        branch_t kind;
        logic predicted;
        logic target_matches; // the prediction's target is right
        logic late; // resolves in E3
        logic [31:2] pc;
        logic [31:1] target;
        logic [31:2] link; // the next sequential instruction
        block_t block;
        prediction_t prediction;
    } control_t;

    typedef hart_memory_pkg::hart_store_t store_t;

    // True when a + b == c, without a carry chain.
    function automatic logic sum_is(input logic [31:0] a, input logic [31:0] b, input logic [31:0] c);
        logic [31:0] x;
        logic [31:0] y;
        x = a ^ b ^ c;
        y = (a & b) | ((a | b) & ~c);
        return x == {y[30:0], 1'b0};
    endfunction
endpackage
`endif
