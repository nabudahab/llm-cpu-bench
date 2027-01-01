`ifndef CORE_UARCH_PKG_VH
`define CORE_UARCH_PKG_VH
`include "riscv_pkg.vh"
`include "core_config.vh"

package core_uarch_pkg;
    import riscv_pkg::*;

    // Fixed-width instructions allow all four words of a fetch to decode in parallel.
    localparam string ISA_MARCH = "rv32imafd_zicsr_zifencei_zba_zbb_zbc_zbs_zicond";
    localparam logic [25:0] ISA_EXTENSIONS = 26'h1129; // MISA.M, I, F, D and A
    localparam string ISA_CUSTOM_EXTENSIONS = "";
    localparam int RESERVATION_BYTES = 4;
    localparam int BTB_INDEX_W = `PRISM_CORE_BTB_INDEX_W;

    // Each bank has twice as many history counters as target entries.
    localparam int HISTORY_W = BTB_INDEX_W + 1;
    typedef struct packed {
        logic [HISTORY_W-1:0] index;
        logic [1:0] pattern;
        logic [1:0] bimodal;
        logic [1:0] chooser;
    } prediction_state_t;

    typedef struct packed {
        word_t pc;
        word_t instruction;
        logic fault;
        logic predicted; // Last word of a predicted-taken fetch.
        word_t target;
        prediction_state_t prediction;
    } fetch_t;

    typedef struct packed {
        logic valid;
        word_t pc;
        word_t target;
        prediction_state_t prediction;
        logic taken;
        logic conditional;
        logic call;
        logic ret;
    } feedback_t;

    typedef enum logic [5:0] {
        OP_ADD, OP_SUB, OP_AND, OP_OR, OP_XOR, OP_SLT, OP_SLTU,
        OP_SLL, OP_SRL, OP_SRA, OP_ROL, OP_ROR,
        OP_ANDN, OP_ORN, OP_XNOR, OP_MIN, OP_MAX, OP_MINU, OP_MAXU,
        OP_SH1ADD, OP_SH2ADD, OP_SH3ADD, OP_CLZ, OP_CTZ, OP_CPOP,
        OP_SEXTB, OP_SEXTH, OP_ZEXTH, OP_ORCB, OP_REV8,
        OP_BSET, OP_BCLR, OP_BINV, OP_BEXT, OP_CZERO_EQZ, OP_CZERO_NEZ,
        OP_CLMUL, OP_CLMULH, OP_CLMULR,
        OP_LINK // Sequential PC for a link register.
    } aluop_t;

    // The instruction cache stores the static decisions. The word
    // itself supplies register numbers and the immediate payload.
    typedef enum logic [2:0] {
        OFFSET_I, OFFSET_S, OFFSET_B, UPPER, OFFSET_J, NO_OFFSET
    } immediate_format_t;

    typedef struct packed {
        immediate_format_t format;
        logic use_a;
        logic use_b;
        logic write_rd;
        aluop_t op;
        logic immediate;
        logic needs_late_alu;
        logic illegal;
        logic branch;
        logic jump;
        logic indirect;
        logic load;
        logic store;
        logic atomic;
        logic mul;
        logic mul_high;
        logic div;
        logic system_op;
        logic floating;
        logic fp_compute;
        logic pipelined;
        logic fp_write;
        logic fence_i;
        logic reduction;
        logic late;
        logic first;
        logic second;
        logic index_add;
        logic extend_source;
    } predecode_t;

    typedef struct packed {
        fetch_t fetch;
        regidx_t rs1; // Unused sources select x0.
        regidx_t rs2;
        regidx_t rd; // x0 also denotes no integer write.
        word_t imm;
        aluop_t op;
        logic immediate;
        logic needs_late_alu; // Register distance or minimum/maximum.
        logic pc_relative;
        logic illegal;
        logic branch;
        logic jump;
        logic indirect;
        logic load;
        logic store;
        logic atomic;
        logic mul;
        logic mul_high; // The upper word needs a second addition stage.
        logic div;
        logic system_op;
        logic floating;
        logic fp_compute;
        logic pipelined; // Add, subtract, multiply or fused operation.
        logic fp_write;
        logic fence_i;
        logic reduction; // Counts and carry-less products in memory.
        logic late; // Bypass from the memory stage would be premature.
        logic first; // May precede another instruction in this group.
        logic second; // Fits the second ALU.
        logic simple; // Integer operation eligible for any ALU slot.
        logic control; // Branch or jump with a speculative successor.
        logic base_add; // Can combine its offset with the next address.
        logic index_add; // Register base plus optionally scaled index.
        logic ordinary_memory; // Integer load or store eligible for lane 1.
        logic extend_source; // Can use a second copy of the load formatter.
        logic mask_source; // One source followed by a mask, bit change or extension.
    } decoded_t;

    // Forwarding selects are computed during issue. The latest older writer
    // supplies a source even when another bypass matches the same register.
    typedef struct packed {
        logic [2:0] memory;
        logic [2:0] response;
        logic [2:0] writeback;
        logic saved;
    } select_t;

    typedef struct packed {
        decoded_t insn;
        word_t a;
        word_t b;
        select_t select_a;
        select_t select_b;
        logic use_index; // Address from the preceding group's late adder.
    } issued_t;

    typedef struct packed {
        regidx_t rd;
        word_t value;
    } result_t;

    typedef struct packed {
        word_t value;
        word_t address;
        word_t operand;
        word_t next_pc;
        word_t target;
        logic taken;
    } execution_t;
endpackage
`endif
