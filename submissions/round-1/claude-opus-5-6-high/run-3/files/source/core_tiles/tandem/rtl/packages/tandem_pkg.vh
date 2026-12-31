`ifndef TANDEM_PKG_VH
`define TANDEM_PKG_VH

// Micro-operation and control types shared by the Tandem pipeline's modules.
package tandem_pkg;

    // Compact word address of an instruction: bit 16 selects RAM (1) or boot
    // ROM (0); bits 15:0 are the word offset inside that storage.
    localparam int PC_W = 17;
    typedef logic [PC_W-1:0] cpc_t;

    // Outcomes of the latest fetch cycles that held a conditional branch.
    localparam int HISTORY_W = 5;
    typedef logic [HISTORY_W-1:0] history_t;

    // Major opcodes, bits [6:0] of an instruction.
    localparam logic [6:0] OP_LUI = 7'h37;
    localparam logic [6:0] OP_AUIPC = 7'h17;
    localparam logic [6:0] OP_JAL = 7'h6f;
    localparam logic [6:0] OP_JALR = 7'h67;
    localparam logic [6:0] OP_BRANCH = 7'h63;
    localparam logic [6:0] OP_LOAD = 7'h03;
    localparam logic [6:0] OP_STORE = 7'h23;
    localparam logic [6:0] OP_IMMEDIATE = 7'h13;
    localparam logic [6:0] OP_REGISTER = 7'h33;
    localparam logic [6:0] OP_FENCE = 7'h0f;
    localparam logic [6:0] OP_SYSTEM = 7'h73;
    localparam logic [6:0] OP_ATOMIC = 7'h2f;
    localparam logic [6:0] OP_FP_LOAD = 7'h07;
    localparam logic [6:0] OP_FP_STORE = 7'h27;
    localparam logic [6:0] OP_MADD = 7'h43;
    localparam logic [6:0] OP_MSUB = 7'h47;
    localparam logic [6:0] OP_NMSUB = 7'h4b;
    localparam logic [6:0] OP_NMADD = 7'h4f;
    localparam logic [6:0] OP_FP = 7'h53;

    // What the instruction cache stores beside each instruction word. It
    // depends on nothing but the word and its address.
    typedef struct packed {
        logic lane0;   // needs lane 0: memory and slow operations
        logic lane1;   // needs lane 1: transfers, multiply, divide, count, fp
        logic special; // with lane0: an illegal encoding or an unreachable branch or jal target
                       // with lane1: rounds, so an illegal frm can make it illegal
        logic late;    // rs1 and rs2 may arrive one stage late; for a store, only rs2
        logic use1;    // reads rs1, other than x0; likewise use2, use3 and write
        logic use2;
        logic use3;
        logic write;
    } predecoded_t;

    // Register file of rs1, rs2 and rd of a legal instruction: 1 for f. Among
    // the OP_FP operations, bit 31 marks those with an x register on one side
    // and bit 28 tells which side.
    function automatic logic float_rs1(input logic [31:0] instruction);
        return instruction[6:4] == 3'b100 ||
            (instruction[6:4] == 3'b101 && !(instruction[31] && instruction[28]));
    endfunction

    function automatic logic float_rs2(input logic [31:0] instruction);
        return instruction[6:5] == 2'b10 || instruction[6:2] == OP_FP_STORE[6:2];
    endfunction

    function automatic logic float_rd(input logic [31:0] instruction);
        return instruction[6:4] == 3'b100 || instruction[6:2] == OP_FP_LOAD[6:2] ||
            (instruction[6:4] == 3'b101 && !(instruction[31] && !instruction[28]));
    endfunction

    typedef enum logic [2:0] {
        RES_ADD,     // adder, including shNadd and lui/auipc/link values
        RES_LOGIC,   // and/or/xor with optional inverted or one-hot operand b
        RES_SHIFT,   // shifts, rotates and bext
        RES_COMPARE, // slt/sltu
        RES_SELECT,  // min/max and czero, ready after stage Y
        RES_EXTEND   // sext.b, sext.h, zext.h, rev8, orc.b
    } alu_result_t;

    typedef struct packed {
        alu_result_t result;
        logic [1:0] pre_shift; // shNadd shift of operand a
        logic subtract;
        logic is_unsigned;     // compare as unsigned
        logic [2:0] sub_op;    // logic: 0 and, 1 or, 2 xor, 3 pass b; select: 0 min, 1 max,
                               // 2 czero.eqz, 3 czero.nez; extend: see tandem_alu
        logic invert_b;        // logic: use ~b
        logic one_hot_b;       // logic: use 1 << b[4:0]
        logic left;            // shift: left
        logic arithmetic;      // shift: sign fill
        logic rotate;          // shift: no fill
        logic single_bit;      // shift: keep bit 0 (bext)
    } alu_control_t;

    // Operations that leave the pipeline and run alone in slow_unit.
    typedef enum logic [3:0] {
        SLOW_NONE,
        SLOW_ILLEGAL,
        SLOW_FETCH_FAULT,
        SLOW_ECALL,
        SLOW_EBREAK,
        SLOW_MRET,
        SLOW_WFI,
        SLOW_CSR,
        SLOW_FENCE,      // waits until this hart's stores are visible
        SLOW_FENCE_I,
        SLOW_ATOMIC,
        SLOW_FAR_BRANCH, // branch or jump whose taken target is misaligned or outside ROM and RAM
        SLOW_INTERRUPT,
        SLOW_REPLAY,     // fetch and execute the same instruction again
        SLOW_BUS,        // load or store outside RAM
        SLOW_MISALIGNED
    } slow_t;

    typedef enum logic [4:0] {
        FP_ADD, FP_SUB, FP_MUL, FP_MADD, FP_MSUB, FP_NMSUB, FP_NMADD,
        FP_CVT_FI, // integer to floating point
        FP_CVT_FF, // between formats
        FP_DIV, FP_SQRT,
        FP_SGNJ, FP_SGNJN, FP_SGNJX, FP_MIN, FP_MAX, FP_MV_FX,
        FP_LE, FP_LT, FP_EQ, FP_CLASS, FP_MV_XF, FP_CVT_IF
    } fp_op_t;

    typedef struct packed {
        fp_op_t op;
        logic double_format;  // result format, or operand format for results in x registers
        logic source_double;  // operand format of FP_CVT_FF
        logic is_unsigned;    // integer side of a conversion
        logic [2:0] rounding; // resolved rounding mode
    } fp_control_t;

    typedef enum logic [1:0] {KIND_BRANCH, KIND_JUMP, KIND_CALL, KIND_RETURN} transfer_kind_t;

    // Register names carry the file in bit 5: 0 for x, 1 for f registers.
    typedef logic [5:0] register_t;

    typedef struct packed {
        cpc_t pc;
        logic [31:0] imm; // ALU operand b, memory offset or link value; the instruction word for slow operations
        register_t rs1;
        register_t rs2;
        register_t rs3;   // addend of an fp operation, read one stage after rs1 and rs2
        register_t rd;
        logic use1;
        logic use2;
        logic use3;
        logic write;      // writes rd; clear for x0
        logic late1;      // rs1 may arrive one stage late
        logic late2;      // rs2 may arrive one stage late
        logic b_imm;      // operand b is imm
        logic alu_result; // rd comes from the ALU
        alu_control_t alu;
        logic lane0;      // needs lane 0 (memory and slow operations)
        logic lane1;      // needs lane 1 (branch, multiply, divide, count, fp)
        logic load;
        logic store;
        logic [1:0] size; // log2 bytes
        logic load_unsigned;
        logic branch;     // conditional
        logic jump;       // jal or jalr
        logic jalr;       // the offset is in target[11:0]
        logic [2:0] condition; // funct3 of a conditional branch
        cpc_t target;     // taken target of a conditional branch or jal
        transfer_kind_t kind;
        logic mul;
        logic count;      // clz, ctz or cpop
        logic div;
        logic [1:0] mul_op; // funct3[1:0] of multiply or divide
        logic fp;           // fp arithmetic
        logic fp_misc;      // executed by fpu_misc
        logic fp_div;       // executed by fpu_divider
        fp_control_t fpc;
        slow_t slow;
        logic predicted;    // fetch continued at predicted_target
        cpc_t predicted_target;
        logic btb_hit;
        logic [1:0] counter; // direction counter read at prediction
        history_t history;   // selected that counter
        logic [2:0] ras;     // return-stack pointer before this instruction
        logic [31:0] instruction; // observed in simulation only
    } uop_t;

    // Source of an operand that an instruction reads in stage R. Each value in
    // flight moves through these names as its instruction advances.
    typedef enum logic [2:0] {
        FROM_BASE,  // register file, immediate or zero
        FROM_X0,
        FROM_X1,
        FROM_Y0,    // second ALU of lane 0
        FROM_LOAD,
        FROM_Y1,
        FROM_W0,
        FROM_W1
    } bypass_t;

    // One operand of a waiting instruction, for the cycle in which it could
    // issue. An operand without a producer in flight is all zero.
    typedef struct packed {
        bypass_t source;     // where stage R finds it once nothing below holds it back
        logic late;          // it is ready only for a late operand
        logic load;          // with FROM_X0: the producer is a load
        logic [4:0] blocked; // [i]: not ready i cycles from this one
        logic divide;        // comes from the integer divider
        logic fp_divide;     // comes from the floating-point divider
    } hazard_t;

    // The same operand one cycle later.
    function automatic hazard_t advance(input hazard_t now);
        hazard_t next;
        next = now;
        next.late = 1'b0;
        next.blocked = now.blocked >> 1;
        if (!now.blocked[0]) begin
            case (now.source)
                FROM_X0: begin
                    next.source = now.load ? FROM_LOAD : FROM_Y0;
                end

                FROM_X1: begin
                    next.source = FROM_Y1;
                end

                FROM_Y0, FROM_LOAD: begin
                    next.source = FROM_W0;
                end

                FROM_Y1: begin
                    next.source = FROM_W1;
                end

                default: begin
                    next.source = FROM_BASE;
                end
            endcase
        end
        return next;
    endfunction

    // One fetched instruction with its prediction.
    typedef struct packed {
        logic [31:0] instruction;
        predecoded_t predecoded;
        cpc_t pc;
        logic fault;        // outside ROM and RAM
        logic predicted;
        cpc_t predicted_target;
        logic btb_hit;
        logic [1:0] counter;
        history_t history;   // selected counter
        logic [2:0] ras;
    } fetched_t;

    // Resolved control transfer: a new fetch address after a misprediction and
    // the entry for the branch target buffer.
    typedef struct packed {
        logic redirect;
        cpc_t next_pc;
        logic [2:0] ras;     // return-stack pointer after the transfer
        logic push;          // the return stack receives link
        logic update;        // write the buffer entry of pc
        logic remove;        // delete that entry instead
        cpc_t pc;
        cpc_t target;
        transfer_kind_t kind;
        logic [1:0] counter;
        history_t history;   // selects the counter to write
        history_t next_history;
    } transfer_t;

    // One-hot selects of the memory bytes that form a load's value.
    typedef struct packed {
        logic [7:0] byte0; // source of value[7:0]
        logic [3:0] byte1; // [h]: upper byte of halfword h goes to value[15:8]
        logic [1:0] upper; // [w]: upper half of word w goes to value[31:16]
        logic [3:0] sign;  // [h]: the sign of halfword h fills value[31:16]
        logic signed_byte;
        logic double;
    } load_lanes_t;

    function automatic load_lanes_t load_lanes(input logic [2:0] address, input logic [1:0] size, input logic is_unsigned);
        load_lanes_t lanes;
        lanes.byte0 = 8'd1 << address;
        lanes.byte1 = size == 2'd0 ? 4'd0 : 4'd1 << address[2:1];
        lanes.upper = size[1] ? 2'd1 << address[2] : 2'd0;
        lanes.sign = size == 2'd1 && !is_unsigned ? 4'd1 << address[2:1] : 4'd0;
        lanes.signed_byte = size == 2'd0 && !is_unsigned;
        lanes.double = size == 2'd3;
        return lanes;
    endfunction

    // Facts about an f register's value that its readers need early. The
    // register file stores them beside the value.
    typedef struct packed {
        logic boxed;        // bits 63:32 are all ones
        logic double_small; // the exponent field of a double is zero
        logic single_small; // the exponent field of a single is zero
    } float_facts_t;

    function automatic float_facts_t float_facts(input logic [63:0] value);
        float_facts_t facts;
        facts.boxed = &value[63:32];
        facts.double_small = value[62:52] == '0;
        facts.single_small = value[30:23] == '0;
        return facts;
    endfunction

    // What an operand's fields say about its value. The parts are registered
    // before float_nan and the others combine them.
    typedef struct packed {
        logic usable;        // a double or a NaN-boxed single; anything else is the canonical NaN
        logic exponent_zero; // exponent field zero
        logic exponent_ones; // exponent field all ones
        logic low_zero;      // fraction bits 22:0 are zero
        logic high_zero;     // the other fraction bits of the format are zero
        logic quiet;         // top fraction bit
    } float_class_t;

    function automatic float_class_t float_class(input logic [63:0] value, input float_facts_t facts, input logic is_double);
        float_class_t result;
        result.usable = is_double || facts.boxed;
        result.exponent_zero = is_double ? facts.double_small : facts.single_small;
        result.exponent_ones = is_double ? &value[62:52] : &value[30:23];
        result.low_zero = value[22:0] == '0;
        result.high_zero = !is_double || value[51:23] == '0;
        result.quiet = is_double ? value[51] : value[22];
        return result;
    endfunction

    function automatic logic float_nan(input float_class_t operand);
        return !operand.usable || (operand.exponent_ones && !(operand.low_zero && operand.high_zero));
    endfunction

    function automatic logic float_signaling(input float_class_t operand);
        return operand.usable && operand.exponent_ones && !(operand.low_zero && operand.high_zero) && !operand.quiet;
    endfunction

    function automatic logic float_infinity(input float_class_t operand);
        return operand.usable && operand.exponent_ones && operand.low_zero && operand.high_zero;
    endfunction

    function automatic logic float_zero(input float_class_t operand);
        return operand.usable && operand.exponent_zero && operand.low_zero && operand.high_zero;
    endfunction

    // Work for slow_unit, captured when its instruction leaves stage Y.
    typedef struct packed {
        slow_t code;
        cpc_t pc;
        logic [31:0] instruction;
        logic [31:0] a;        // x[rs1]
        logic [63:0] b;        // x[rs2], or store data placed in its byte lanes
        logic [31:0] address;  // memory address or jalr target
        logic [7:0] mask;      // byte lanes of a memory access
        logic in_ram;          // address lies in RAM
        register_t rd;         // 0: no destination
        logic store;
        logic [1:0] size;
        logic load_unsigned;
        logic [2:0] ras;
    } slow_request_t;

    function automatic logic [31:0] full_pc(input cpc_t pc);
        return {pc[PC_W-1], 13'b0, pc[PC_W-2:0], 2'b00};
    endfunction
endpackage
`endif // TANDEM_PKG_VH
