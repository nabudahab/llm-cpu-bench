`include "tile_selection.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"
`include "trap_causes_pkg.vh"

// In-order hart with up to three issue slots. RESET_PC is word aligned. HART_ID supplies mhartid.
// All ports share clk. Asserting n_rst low resets the hart asynchronously.
// The first rising edge after release clears the local hold. The stream ports use the
// parallel RAM protocol in cache_fabric_if.vh. IRQ inputs are levels.
// M resolves the group before any side effect. L and W drain even while M
// waits. Publish surviving instructions and traps in program order on report.
// The simulation stop on masked WFI raises halted, then flushed after drain.
module forge #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = CORE_ID,
    parameter logic [25:0] EXTENSIONS = core_uarch_pkg::ISA_EXTENSIONS
) (
    input logic clk,
    input logic n_rst,
    cache_fabric_if cache_bus,
    coherent_bus_if.cache coherent,
    datapath_report_if.producer report,
    output logic halted,
    output logic flushed,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;
    import memory_bus_pkg::*;
    import trap_causes_pkg::*;

    // Keep reset distribution local to each hart. This register uses the
    // synchronized tile release and drives the asynchronous controls.
    (* keep = "true", max_fanout = 96 *) logic reset_hold = 1'b1;
    logic core_n_rst;
    assign core_n_rst = !reset_hold;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reset_hold <= 1'b1;
        end
        else begin
            reset_hold <= 1'b0;
        end
    end

    localparam bit WIDE = HART_ID < WIDE_HARTS;

    if (EXTENSIONS != ISA_EXTENSIONS) begin : invalid_extensions
        $error("Forge requires the ISA in core_uarch_pkg");
    end

    typedef struct packed {
        word_t pc;
        word_t predicted;
        logic [1:0] words;
    } fetch_t;
    typedef struct packed {
        fetch_t fetch;
        word_t second_pc;
        word_t third_pc;
        pairing_t low;
        pairing_t high;
        pairing_t tail;
        beat_t pair;
        word_t last;
        logic fault;
    } pair_t;
    typedef struct packed {
        decode_t p; // primary lane, handles every potentially faulting operation
        decode_t s; // auxiliary ALU, aligned branch or floating-point arithmetic before a load
        decode_t t; // independent ALU or final aligned branch
        word_t pc;
        word_t instruction;
        word_t simple_pc;
        word_t simple_instruction;
        word_t third_pc;
        word_t third_instruction;
        word_t predicted; // address after the entire group
        logic paired;
        logic triplet;
        logic third_early; // both ALUs precede the primary
        logic third_first; // T, S, P order instead of S, T, P
        logic swapped; // auxiliary instruction precedes the primary
        logic [1:0] position; // transfer index in the original prediction window
        logic across_target; // second instruction follows a predicted transfer
        logic fault;
    } group_t;
    typedef struct packed {
        group_t g;
        word_t a;
        word_t b;
        word_t alu;
        word_t transformed;
        word_t simple;
        word_t third;
        word_t response;
        logic primary_response;
        logic simple_response;
        word_t response_mask; // third lane mask on the returning value
        word_t primary_mask;
        word_t simple_mask;
        word_t address;
        word_t target;
        word_t fallthrough;
        word_t after_primary;
        word_t side_target;
        word_t side_fallthrough;
        logic side_taken;
        word_t trailing_a;
        word_t trailing_b;
        logic [2:0] trailing_kind;
        logic [1:0] trailing_primary;
        logic [1:0] trailing_simple;
        logic [1:0] trailing_response;
        logic [1:0] trailing_external;
        logic side_missed_target;
        logic side_missed_fallthrough;
        logic trailing_missed_target;
        logic trailing_missed_next;
        logic sequential_miss;
        logic local_a;
        logic local_b;
        logic local_a_response;
        logic local_b_response;
        logic ram;
        logic misaligned;
        logic extend_load;
        logic dynamic_rm;
        logic reserved_rm;
        logic calculate;
        csr_read_t csr_read;
        word_t calculation; // FP operand indices and operation, including paired arithmetic
    } memory_t;
    typedef struct packed {
        word_t value;
        word_t simple;
        word_t third;
    } results_t;

    logic f_valid;
    logic d_valid;
    logic r_valid;
    logic x_valid;
    logic m_valid;
    fetch_t f;
    pair_t d;
    pair_t stalled_pair;
    (* max_fanout = 40 *) logic holding_pair;
    pair_t replay;
    group_t r;
    group_t x;
    memory_t m;
    results_t executed;
    results_t completing;
    results_t l;
    results_t w;
    // The writer tags persist through reset. Start with every port
    // idle even if local reset is already low at the first clock.
    regidx_t l_rd = '0;
    regidx_t l_simple_rd = '0;
    regidx_t l_third_rd = '0;

    regidx_t w_rd;
    regidx_t w_simple_rd;
    regidx_t w_third_rd;

    // Give each wide pipeline boundary local copies of its enable.
    // The memory-stage advance also controls the operand registers.
    (* max_fanout = 80 *) logic advance;
    logic issue;
    (* max_fanout = 80 *) logic dispatch;
    (* max_fanout = 80 *) logic fetch;
    (* max_fanout = 80 *) logic consume;
    (* max_fanout = 80 *) logic accept_group;
    pair_t held_pair;
    group_t arriving_group;
    group_t held_group;
    (* max_fanout = 40 *) logic parked;
    (* max_fanout = 64 *) logic pair_full;
    (* max_fanout = 64 *) logic group_full;
    (* max_fanout = 80 *) logic redirect;
    word_t restart;
    logic sleeping;
    logic train;
    logic taken;
    logic retire_primary;
    logic retire_simple;
    logic retire_third;
    logic trap;
    logic interrupt;
    logic terminal;
    logic drained;
    logic waiting;
    logic hazard;

    // The PC and predicted successor travel with the synchronous read.
    (* max_fanout = 32 *) word_t pc;
    word_t next_fetch;
    word_t restart_pc;
    logic redirected;
    word_t predicted;
    logic [1:0] words;
    logic [1:0] limit;
    logic fetched;
    logic fetch_error;
    word_t [2:0] instructions;
    logic retire_jump;
    logic call;
    logic ret;
    logic link_a;
    logic link_rd;
    logic annul_memory;
    logic leading_branch;
    logic trailing_branch;
    logic auxiliary_branch;
    logic branch_taken;
    logic trailing_taken;
    word_t branch_pc;
    word_t branch_successor;

    // Only a leading branch can cancel a memory operation. X resolves
    // both possible successor matches in time to suppress MMIO and faults.
    assign leading_branch = m.g.s.branch && m.g.swapped;
    assign trailing_branch = (m.g.s.branch && !m.g.swapped) || m.g.t.branch;
    assign auxiliary_branch = m.g.s.branch || m.g.t.branch;
    assign branch_pc = m.g.t.branch ? m.g.third_pc : m.g.simple_pc;
    assign annul_memory = m.side_taken ? m.side_missed_target : m.side_missed_fallthrough;
    assign branch_successor = branch_taken ? m.side_target : m.side_fallthrough;
    assign link_a = m.g.p.a inside {5'd1, 5'd5};
    assign link_rd = m.g.p.rd inside {5'd1, 5'd5};
    // Only a retired jump changes the return stack. Its target
    // alignment and any pending interrupt are known independently
    // of branch direction, memory backpressure and register hazards.
    assign retire_jump = m_valid && !interrupt && m.g.p.jump && !m.target[1];
    assign call = retire_jump && link_rd;
    assign ret = retire_jump && m.g.p.indirect && link_a && (!link_rd || m.g.p.rd != m.g.p.a);
    // A leading branch becomes irrevocable on the first M edge, even
    // if its partner stalls. A trailing branch waits for the primary.
    assign train = (m_valid && !interrupt && ((leading_branch && !waiting) ||
        ((m.g.p.branch || m.g.p.jump) && !(taken && m.target[1])))) ||
        (retire_primary && trailing_branch);

    // Stop at the end of RAM or the end of a ROM beat. A sequential
    // fetch past the last installed word faults at its own PC.
    localparam int FETCH_BYTES = WIDE ? 12 : 8;
    assign limit = pc - memory_map_pkg::RAM_BASE <= soc_config_pkg::RAM_BYTES - FETCH_BYTES ?
        (WIDE ? 2'd3 : 2'd2) : (pc[2] ? 2'd1 : 2'd2);
    forge_predictor #(.COMPACT(HART_ID != 0)) predictor (
        .clk, .n_rst(core_n_rst), .pc, .limit, .fetch, .redirect, .next_pc(predicted), .words,
        .train, .origin(auxiliary_branch ? branch_pc : m.g.pc), .position(m.g.position),
        .target(auxiliary_branch ? m.side_target : m.target), .taken(auxiliary_branch ? branch_taken : taken),
        .unconditional(m.g.p.jump || m.g.s.jump || m.g.t.jump), .call, .ret
    );
    `PRISM_ICACHE_MODULE instruction_cache (
        .clk, .n_rst(core_n_rst), .advance(fetch), .next_pc(pc), .valid(f_valid),
        .current_pc(f.pc), .ready(fetched), .error(fetch_error),
        .instructions, .fabric(cache_bus)
    );

    // Up to two words left from a fetch precede D. The saved slot
    // holds the last word, prefix_slot the penultimate word. Only a
    // transfer in the last slot can lead directly into a predicted target.
    typedef struct packed {
        decode_t control;
        word_t pc;
        word_t instruction;
    } slot_t;
    slot_t low_slot;
    slot_t high_slot;
    slot_t last_slot;
    slot_t saved;
    slot_t prefix_slot;
    logic [1:0] saved_position;
    word_t low_prediction;
    word_t pair_prediction;
    word_t saved_prediction;
    logic saved_valid;
    logic sequential;
    logic d_two;
    logic d_three;
    logic same_three;
    logic cross_three;
    logic take_pair;
    logic take_low;
    logic prefix_valid;
    logic prefix_pair;
    logic prefix_swap;
    logic prefix_group;
    logic prefix_three;
    logic tail_memory;
    logic tail_pair;
    pairing_t prefix_rules;
    pairing_t saved_rules;
    pair_t arriving;
    logic in_pair;
    logic cross_low;
    logic same_group;
    logic cross_group;
    logic same_eligible;
    logic cross_eligible;
    logic same_pairable;
    logic cross_pairable;
    logic together;
    logic triplet;
    logic memory_same;
    logic memory_cross;
    logic branch_same;
    logic branch_cross;
    logic swap_same;
    logic swap_cross;
    logic swap_prefix;
    logic [4:0] primary_slots;
    logic [4:0] simple_slots;
    logic [4:0] third_slots;
    logic [1:0] prefix_choices;
    logic early_prefix;
    logic first_prefix;
    logic [1:0] same_choices;
    logic [1:0] cross_choices;
    logic early_same;
    logic early_cross;
    logic first_same;
    logic first_cross;
    group_t decoded;

    assign d_two = d.fetch.words[1] && !d.fault;
    assign d_three = WIDE && d.fetch.words == 3 && !d.fault;
    assign low_prediction = d_two ? d.second_pc : d.fetch.predicted;
    assign pair_prediction = d_three ? d.third_pc : d.fetch.predicted;

    function automatic logic extension(input decode_t op);
        return op.op inside {OP_SEXTB, OP_SEXTH, OP_ZEXTH} || (op.use_imm && op.op == OP_AND);
    endfunction

    function automatic logic mask_op(input decode_t op);
        return (op.op == OP_AND && op.use_imm) || op.op == OP_ZEXTH;
    endfunction

    function automatic logic combines(input decode_t op);
        return op.op inside {OP_XOR, OP_OR, OP_XNOR, OP_ORN, OP_ANDN} ||
            (op.op == OP_AND && !op.use_imm);
    endfunction

    // Capture the facts needed for pairing on the RAM return edge.
    // D can decide to keep a word before the full operands are decoded.
    function automatic pairing_t classify(input word_t instruction);
        decode_t op;
        pairing_t flags;
        logic [6:0] opcode;
        logic [6:0] f7;
        logic [2:0] f3;
        logic left_imm;
        logic logic_code;
        logic bit_index;
        logic shifted_add;
        logic clear_mask;
        logic zero_extend;

        opcode = instruction[6:0];
        f7 = instruction[31:25];
        f3 = instruction[14:12];
        op = decode(instruction);
        // The auxiliary opcode check runs alongside legality. Ignore
        // unused encodings here, since every illegal word issues alone.
        flags.simple = opcode inside {LUI, AUIPC} ||
            (opcode == RTYPE && !(f7 inside {MULDIV, 7'h07}) &&
            f3 != SLL && (f3 != SRL_SRA || f7 == 7'h05)) || // MINU shares funct3 with SRL
            (opcode == ITYPE &&
            !(f3 == SLLI && f7 == 7'h30 && !instruction[22]) &&
            !(f3 == SRLI_SRAI && f7 == 7'h14));
        flags.solo = op.solo;
        flags.illegal = op.illegal;
        flags.jump = op.jump;
        flags.branch = op.branch;
        // Displacement bit one occupies bit 8 of B and bit 21 of J.
        // The side comparator can take a direct jump with no link
        // write. A misaligned target always needs the primary lane.
        flags.aligned_branch = (op.branch && !instruction[8]) ||
            (opcode == JAL && !instruction[21] && instruction[11:7] == 0);
        flags.ordinary_memory = (op.load || op.store) && !op.atomic_access;
        flags.floating_load = op.fp && op.load;
        flags.floating_alu = op.fp && op.fp_write && op.fp_a;
        flags.load = op.load;
        flags.store = op.store;
        flags.uses_a = op.a != 0;
        flags.uses_b = op.b != 0;
        flags.writes = op.rd != 0;

        // LUI and ADDI from zero supply a literal in R. A memory
        // operation can share a register sum only with zero offset.
        flags.literal = instruction[6:0] == LUI ||
            (instruction[6:0] == ITYPE && instruction[19:15] == 0 && instruction[14:12] == ADDI);
        flags.immediate = op.use_imm;
        // Only ordinary loads and stores use this test. Check the raw
        // I and S fields without the immediate expansion multiplexer.
        flags.base_only = f7 == 0 && (instruction[5] ?
            instruction[11:7] == 0 : instruction[24:20] == 0);

        // Decode bypass permissions directly from the instruction in
        // parallel with legality. A solo instruction ignores these bits.
        shifted_add = opcode == RTYPE && f7 == 7'h10 && f3 inside {3'd2, 3'd4, 3'd6};
        flags.plain_add = opcode inside {LUI, AUIPC} || (opcode == ITYPE && f3 == ADDI) ||
            (opcode == RTYPE && f7 == 0 && f3 == ADD_SUB);
        flags.sum = flags.plain_add || shifted_add;

        left_imm = opcode == ITYPE && f3 == SLLI;
        bit_index = left_imm && f7 inside {7'h14, 7'h24, 7'h34}; // BSETI, BCLRI, BINVI
        clear_mask = opcode == ITYPE && (f3 == ANDI || (left_imm && f7 == 7'h24));
        zero_extend = opcode == RTYPE && f7 == 7'h04 && f3 == XOR && instruction[24:20] == 0;
        flags.mask = clear_mask || zero_extend;
        flags.extension = flags.mask ||
            (left_imm && f7 == 7'h30 && instruction[24:21] == 4'd2); // SEXT.B and SEXT.H

        logic_code = f3 inside {XOR, OR, AND};
        flags.bitwise_op = bit_index || (logic_code &&
            (opcode == ITYPE || (opcode == RTYPE && f7 == 0)));
        flags.post_logic = (flags.bitwise_op && !clear_mask) ||
            (opcode == RTYPE && f7 == 7'h20 && logic_code); // XNOR, ORN, ANDN
        // T implements immediate shifts and the bit operations that
        // decode to a constant mask. A register shift uses P.
        flags.tail_eligible = flags.plain_add || flags.extension || flags.post_logic ||
            (opcode == RTYPE && f7 == 7'h20 && f3 == ADD_SUB) ||
            (left_imm && f7 == 0) ||
            (opcode == ITYPE && f3 == SRLI_SRAI && f7 inside {7'h00, 7'h20, 7'h24, 7'h30});
        return flags;
    endfunction

    assign arriving.fetch = f;
    assign arriving.second_pc = f.pc + 32'd4;
    assign arriving.third_pc = f.pc + 32'd8;
    assign arriving.pair = instructions[1:0];
    assign arriving.last = instructions[2];
    assign arriving.fault = fetch_error;
    assign arriving.low = classify(instructions[0]);
    assign arriving.high = classify(instructions[1]);
    assign arriving.tail = classify(instructions[2]);

    // A branch consumes both operands in M. A store needs just its
    // address in X. Either can use its partner's ALU result. A mask
    // or byte/halfword extension can follow the ALU or load aligner.
    function automatic logic compatible(
        input word_t first_bits,
        input word_t second_bits,
        input pairing_t older,
        input pairing_t younger
    );
        logic conflict_a;
        logic conflict_b;
        logic same_destination;
        logic allow_extension;
        logic allow_sum;
        logic add_address;

        conflict_a = first_bits[11:7] == second_bits[19:15] && younger.uses_a;
        conflict_b = first_bits[11:7] == second_bits[24:20] && younger.uses_b;
        // A non-simple first writer can pair only with a simple writer,
        // whose destination always comes from bits 11 through 7.
        same_destination = first_bits[11:7] == second_bits[11:7];
        add_address = (younger.load || younger.store) && older.sum &&
            (younger.base_only || older.immediate);
        allow_extension = (younger.extension && older.load && !same_destination) ||
            (older.simple && (HART_ID == 0 ? younger.extension : younger.mask));
        // A dependent add can supply one free operand for a ternary sum.
        allow_sum = (older.sum || older.bitwise_op) && younger.plain_add && !(conflict_a && conflict_b);
        return !older.writes || younger.branch || older.literal || add_address || allow_extension || allow_sum ||
            (older.simple && younger.post_logic) ||
            (!conflict_a && (!conflict_b || younger.store) && (!same_destination || older.simple));
    endfunction

    // An illegal instruction carries its bits to mtval with every side
    // effect disabled. A fetch fault instead carries a zero instruction.
    function automatic slot_t slot(
        input word_t pc_value,
        input word_t instruction,
        input logic illegal,
        input logic fault
    );
        slot_t value;
        value.pc = pc_value;
        value.instruction = fault ? '0 : instruction;
        value.control = '0;
        if (!fault) begin
            if (illegal) begin
                value.control.illegal = 1'b1;
            end
            else begin
                value.control = decode(instruction);
            end
        end
        return value;
    endfunction

    // A trailing branch can pair with a long operation only if
    // neither operand needs that result. The corresponding fields
    // of a direct jump hold displacement bits.
    function automatic logic following_branch(
        input word_t first_bits,
        input pairing_t first_rules,
        input word_t branch_bits,
        input pairing_t branch_rules
    );
        return branch_rules.aligned_branch && !first_rules.branch && !first_rules.jump &&
            (!first_rules.writes || branch_rules.jump || (first_bits[11:7] != branch_bits[19:15] &&
            first_bits[11:7] != branch_bits[24:20]));
    endfunction

    // A floating-point load uses the memory port and one integer
    // operand. Arithmetic ahead of it uses only the FPR read ports.
    // Distinct destinations let both results arrive on the same edge.
    function automatic logic float_pair(
        input word_t first_bits,
        input pairing_t first_rules,
        input word_t last_bits,
        input pairing_t last_rules
    );
        return HART_ID == 0 && first_rules.floating_alu && last_rules.floating_load &&
            first_bits[11:7] != last_bits[11:7];
    endfunction

    // For FLW or FLD first, compare the destination against the
    // following operation's sources as well as its destination.
    // Treat unused fields as sources to keep this on the decode edge.
    function automatic logic load_first(
        input word_t first_bits,
        input pairing_t first_rules,
        input word_t last_bits,
        input pairing_t last_rules
    );
        return HART_ID == 0 && first_rules.floating_load && last_rules.floating_alu &&
            first_bits[11:7] != last_bits[11:7] && first_bits[11:7] != last_bits[19:15] &&
            first_bits[11:7] != last_bits[24:20] && first_bits[11:7] != last_bits[31:27];
    endfunction

    // Check all three alignments independently. For two saved words,
    // compute pairing and lane order before saving them. The following
    // cycle checks only whether the next fetch can add a third word.
    assign low_slot = slot(d.fetch.pc, d.pair[31:0], d.low.illegal, d.fault);
    assign high_slot = slot(d.second_pc, d.pair[63:32], d.high.illegal, 1'b0);
    assign last_slot = slot(d.third_pc, d.last, d.tail.illegal, 1'b0);
    assign in_pair = compatible(d.pair[31:0], d.pair[63:32], d.low, d.high);
    assign cross_low = compatible(saved.instruction, d.pair[31:0], saved_rules, d.low);
    assign memory_same = (d.low.aligned_branch && d.high.ordinary_memory) ||
        float_pair(d.pair[31:0], d.low, d.pair[63:32], d.high);
    assign memory_cross = (saved_rules.branch && saved_rules.aligned_branch && d.low.ordinary_memory) ||
        float_pair(saved.instruction, saved_rules, d.pair[31:0], d.low);
    assign branch_same = following_branch(d.pair[31:0], d.low, d.pair[63:32], d.high);
    assign branch_cross = following_branch(saved.instruction, saved_rules, d.pair[31:0], d.low);
    assign same_eligible = !saved_valid && d_valid && d_two && !d.low.solo && !d.high.solo &&
        !d.low.jump;
    assign cross_eligible = !prefix_valid && saved_valid && d_valid && !d.fault &&
        (sequential || saved_rules.branch || saved_rules.jump) && !saved_rules.solo && !d.low.solo;
    // A trailing transfer ends the group. Check its operands in
    // parallel with selecting the swap and any third instruction.
    assign same_pairable = same_eligible && in_pair && (d.low.simple || d.high.simple || memory_same);
    assign cross_pairable = cross_eligible && cross_low && (saved_rules.simple || d.low.simple || memory_cross);
    assign same_group = same_pairable || (same_eligible && ((branch_same && in_pair) ||
        load_first(d.pair[31:0], d.low, d.pair[63:32], d.high)));
    assign cross_group = cross_pairable || (cross_eligible && ((branch_cross && cross_low) ||
        load_first(saved.instruction, saved_rules, d.pair[31:0], d.low)));
    assign tail_memory = (d.high.aligned_branch && d.tail.ordinary_memory) ||
        float_pair(d.pair[63:32], d.high, d.last, d.tail);
    assign tail_pair = compatible(d.pair[63:32], d.last, d.high, d.tail) &&
        !d.high.solo && !d.tail.solo && !d.high.jump &&
        (d.high.simple || d.tail.simple || tail_memory ||
        load_first(d.pair[63:32], d.high, d.last, d.tail) ||
        following_branch(d.pair[63:32], d.high, d.last, d.tail));
    assign prefix_group = prefix_valid && prefix_pair;
    assign swap_prefix = prefix_group && prefix_swap;
    assign together = same_group || cross_group || prefix_group;
    assign swap_same = same_eligible && in_pair && (d.low.simple || memory_same);
    assign swap_cross = cross_eligible && cross_low && (saved_rules.simple || memory_cross);

    // An independent ALU operation can share the group's register
    // file reads and writebacks without forwarding inside the group.
    function automatic logic independent(
        input word_t first_bits,
        input pairing_t first_rules,
        input word_t last_bits,
        input pairing_t last_rules
    );
        return !first_rules.writes || ((!last_rules.writes || first_bits[11:7] != last_bits[11:7]) &&
            (!last_rules.uses_a || first_bits[11:7] != last_bits[19:15]) &&
            (!last_rules.uses_b || first_bits[11:7] != last_bits[24:20]));
    endfunction

    // For two independent ALU instructions followed by a primary
    // operation, the S lane can feed either result to the primary.
    // Bit zero assigns T the first ALU instruction, bit one the second.
    function automatic logic [1:0] preceding(
        input word_t first_bits,
        input word_t second_bits,
        input word_t final_bits,
        input pairing_t first_rules,
        input pairing_t second_rules,
        input pairing_t final_rules
    );
        logic eligible;

        eligible = first_rules.simple && second_rules.simple && !final_rules.aligned_branch &&
            !first_rules.solo && !second_rules.solo && !final_rules.solo &&
            independent(first_bits, first_rules, second_bits, second_rules);
        preceding[0] = eligible && first_rules.tail_eligible &&
            independent(first_bits, first_rules, final_bits, final_rules) &&
            compatible(second_bits, final_bits, second_rules, final_rules);
        preceding[1] = eligible && second_rules.tail_eligible &&
            independent(second_bits, second_rules, final_bits, final_rules) &&
            compatible(first_bits, final_bits, first_rules, final_rules);
    endfunction

    assign prefix_choices = preceding(prefix_slot.instruction, saved.instruction, d.pair[31:0],
        prefix_rules, saved_rules, d.low);
    assign same_choices = preceding(d.pair[31:0], d.pair[63:32], d.last, d.low, d.high, d.tail);
    assign cross_choices = preceding(saved.instruction, d.pair[31:0], d.pair[63:32],
        saved_rules, d.low, d.high);
    // Two independent ALU instructions already form a legal pair.
    // Check the final slot in parallel with the ordinary issue rules.
    // Give the later ALU first use of S and its late-result bypass.
    assign early_same = WIDE && !saved_valid && d_valid && d_three && |same_choices;
    assign early_cross = WIDE && !prefix_valid && saved_valid && sequential && d_valid && d_two && |cross_choices;
    assign early_prefix = WIDE && prefix_valid && sequential && d_valid && !d.fault && |prefix_choices;
    assign first_prefix = early_prefix && prefix_choices[0];
    assign first_same = early_same && same_choices[0];
    assign first_cross = early_cross && cross_choices[0];

    // A trailing mask can consume either earlier ALU result. A
    // load with an extension can publish both results late. Keep
    // those destinations out of this same-cycle forwarding path.
    function automatic logic masks(
        input word_t first_bits,
        input word_t second_bits,
        input word_t last_bits,
        input pairing_t first_rules,
        input pairing_t second_rules,
        input pairing_t last_rules
    );
        return last_rules.mask && !(first_rules.load && second_rules.extension) &&
            (!first_rules.writes || (first_bits[11:7] != last_bits[11:7] &&
                (first_rules.simple || first_bits[11:7] != last_bits[19:15]))) &&
            (!second_rules.writes || (second_bits[11:7] != last_bits[11:7] &&
                (second_rules.simple || second_bits[11:7] != last_bits[19:15])));
    endfunction

    // Either earlier ALU result can feed the closing branch. Exclude
    // the load-and-extension pair whose second result can arrive late.
    function automatic logic close_group(
        input word_t first_bits,
        input word_t second_bits,
        input word_t final_bits,
        input pairing_t first_rules,
        input pairing_t second_rules,
        input pairing_t final_rules
    );
        return final_rules.aligned_branch && !(first_rules.load && second_rules.extension) &&
            (first_rules.simple || following_branch(first_bits, first_rules, final_bits, final_rules)) &&
            (second_rules.simple || following_branch(second_bits, second_rules, final_bits, final_rules));
    endfunction

    assign prefix_three = early_prefix || (WIDE && prefix_group && sequential && d_valid && !d.fault &&
        !d.low.solo && !(saved_rules.branch || saved_rules.jump) &&
        !(prefix_rules.floating_load && saved_rules.floating_alu) &&
        ((d.low.tail_eligible && independent(prefix_slot.instruction, prefix_rules, d.pair[31:0], d.low) &&
        independent(saved.instruction, saved_rules, d.pair[31:0], d.low)) ||
        masks(prefix_slot.instruction, saved.instruction, d.pair[31:0], prefix_rules, saved_rules, d.low) ||
        close_group(prefix_slot.instruction, saved.instruction, d.pair[31:0],
            prefix_rules, saved_rules, d.low)));
    assign cross_three = early_cross || (WIDE && cross_pairable && d_two && !d.high.solo &&
        !(d.low.branch || d.low.jump) &&
        ((d.high.tail_eligible && independent(saved.instruction, saved_rules, d.pair[63:32], d.high) &&
        independent(d.pair[31:0], d.low, d.pair[63:32], d.high)) ||
        masks(saved.instruction, d.pair[31:0], d.pair[63:32], saved_rules, d.low, d.high) ||
        close_group(saved.instruction, d.pair[31:0], d.pair[63:32], saved_rules, d.low, d.high)));
    assign same_three = early_same || (WIDE && same_pairable && d_three && !d.tail.solo &&
        !(d.high.branch || d.high.jump) &&
        ((d.tail.tail_eligible && independent(d.pair[31:0], d.low, d.last, d.tail) &&
        independent(d.pair[63:32], d.high, d.last, d.tail)) ||
        masks(d.pair[31:0], d.pair[63:32], d.last, d.low, d.high, d.tail) ||
        close_group(d.pair[31:0], d.pair[63:32], d.last, d.low, d.high, d.tail)));
    assign triplet = prefix_three || cross_three || same_three;

    // Draining just the prefix leaves the final word live. When D
    // contributes at least one word, its unused suffix replaces both
    // saved slots on the edge that accepts the next fetch.
    assign take_low = !saved_valid || cross_group || prefix_three;
    assign take_pair = same_group || cross_three;

    // Bits 0..3 select the last saved word and the three words of D.
    // Bit 4 selects the earlier saved word. One-hot selection clears
    // the controls in unused lanes without a separate validity mux.
    assign primary_slots[4] = prefix_valid && !swap_prefix;
    assign primary_slots[0] = (!prefix_valid && saved_valid && !swap_cross) || (swap_prefix && !early_prefix);
    assign primary_slots[1] = (!saved_valid && !swap_same) || (swap_cross && !early_cross) || early_prefix;
    assign primary_slots[2] = (swap_same && !early_same) || early_cross;
    assign primary_slots[3] = early_same;
    assign simple_slots[4] = swap_prefix && !first_prefix;
    assign simple_slots[0] = (swap_cross && !first_cross) || first_prefix || (prefix_group && !swap_prefix);
    assign simple_slots[1] = (swap_same && !first_same) || first_cross || (cross_group && !swap_cross);
    assign simple_slots[2] = first_same || (same_group && !swap_same);
    assign simple_slots[3] = 1'b0;
    assign third_slots[4] = first_prefix;
    assign third_slots[0] = first_cross || (early_prefix && !first_prefix);
    assign third_slots[1] = first_same || (early_cross && !first_cross) || (prefix_three && !early_prefix);
    assign third_slots[2] = (early_same && !first_same) || (cross_three && !early_cross);
    assign third_slots[3] = same_three && !early_same;

    // Two adjacent groups can choose the same positions in different
    // fetches. Pass the words with the mask so that both participate in
    // the combinational lookup, even when the mask stays constant.
    slot_t [4:0] candidates;
    assign candidates = {prefix_slot, last_slot, high_slot, low_slot, saved};

    function automatic slot_t select_slot(input logic [4:0] mask, input slot_t [4:0] entries);
        return ({$bits(slot_t){mask[4]}} & entries[4]) | ({$bits(slot_t){mask[0]}} & entries[0]) |
            ({$bits(slot_t){mask[1]}} & entries[1]) | ({$bits(slot_t){mask[2]}} & entries[2]) |
            ({$bits(slot_t){mask[3]}} & entries[3]);
    endfunction

    // A direct jump in a side slot follows the branch path. Preserve
    // its jump flag for predictor training and the original J immediate.
    function automatic slot_t side_slot(input slot_t selected_slot);
        slot_t slot_value;

        slot_value = selected_slot;
        slot_value.control.branch |= slot_value.control.jump;
        return slot_value;
    endfunction

    assign {decoded.p, decoded.pc, decoded.instruction} = select_slot(primary_slots, candidates);
    assign {decoded.s, decoded.simple_pc, decoded.simple_instruction} = side_slot(select_slot(simple_slots, candidates));
    assign {decoded.t, decoded.third_pc, decoded.third_instruction} = side_slot(select_slot(third_slots, candidates));
    assign decoded.third_early = early_same || early_cross || early_prefix;
    assign decoded.third_first = first_same || first_cross || first_prefix;
    always_comb begin
        decoded.predicted = low_prediction;
        if (prefix_valid && !prefix_group) begin
            decoded.predicted = saved.pc;
        end
        else if (!take_low) begin
            decoded.predicted = saved_prediction;
        end
        else if (same_three) begin
            decoded.predicted = d.fetch.predicted;
        end
        else if (take_pair) begin
            decoded.predicted = pair_prediction;
        end
    end
    assign decoded.triplet = triplet;
    assign decoded.paired = together;
    assign decoded.swapped = swap_same || swap_cross || swap_prefix;

    // Train at the start of the fetch containing the transfer. In a
    // group crossing a boundary either fetch can contain that transfer.
    always_comb begin
        decoded.position = 2'd0;
        if (same_three && (d.tail.branch || d.tail.jump)) begin
            decoded.position = 2'd2;
        end
        else if (take_pair && (d.high.branch || d.high.jump)) begin
            decoded.position = 2'd1;
        end
        else if (take_low && (d.low.branch || d.low.jump)) begin
            decoded.position = 2'd0;
        end
        else if (prefix_valid && (prefix_rules.branch || prefix_rules.jump)) begin
            decoded.position = 2'd1;
        end
        else if (saved_valid) begin
            decoded.position = saved_position;
        end
    end
    assign decoded.across_target = !prefix_valid && saved_valid && !sequential;
    assign decoded.fault = !saved_valid && d.fault;

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            prefix_valid <= 1'b0;
            saved_valid <= 1'b0;
        end
        else if (redirect) begin
            prefix_valid <= 1'b0;
            saved_valid <= 1'b0;
        end
        else if (dispatch) begin
            prefix_valid <= take_low && d_valid && d_three && !take_pair;
            saved_valid <= (prefix_valid && !prefix_group) ||
                (take_low && d_valid && d_two && (d_three ? !same_three : !take_pair));
        end
    end

    always_ff @(posedge clk) begin
        if (dispatch && take_low) begin
            prefix_slot <= high_slot;
            prefix_rules <= d.high;
            prefix_pair <= tail_pair;
            prefix_swap <= d.high.simple || tail_memory;
            saved <= d_three ? last_slot : high_slot;
            saved_rules <= d_three ? d.tail : d.high;
            saved_position <= d_three ? 2'd2 : 2'd1;
            saved_prediction <= d.fetch.predicted;
            sequential <= d.fetch.predicted == d.fetch.pc + (d_three ? 32'd12 : 32'd8);
        end
    end

    // Save RAM instructions for the other side of a branch.
    // X reads the alternative while fetching continues. On an exact
    // match to the resolved PC, replay up to two fetches. Stop before
    // the first transfer so prediction uses the current history.
    typedef struct packed {
        fetch_t fetch;
        beat_t pair;
        word_t last;
    } packet_t;
    typedef struct packed {
        packet_t first;
        packet_t second;
        logic longer;
    } window_t;
    localparam int WINDOW_BITS = HART_ID == 0 ? 7 : 6;
    localparam int WINDOWS = 1 << WINDOW_BITS;
    (* ram_style = "block" *) logic [$bits(window_t)-1:0] windows[WINDOWS];
    logic [WINDOWS-1:0] occupied;
    logic eligible_packet;
    logic fill;
    logic append;
    logic install;
    packet_t previous;
    packet_t sequential_packet;
    logic [WINDOW_BITS-1:0] fill_index;
    logic [WINDOW_BITS-1:0] query_index;
    logic available;
    logic try_target;
    logic x_try_target;
    logic m_try_target;
    window_t window;
    word_t alternative;
    word_t lookup_pc;
    word_t resume_pc;
    logic hit;
    logic recover_taken;
    logic recover_fallthrough;
    logic recover;
    (* max_fanout = 48 *) logic recovering;
    logic have_next;
    pair_t recovered;
    pair_t continuation;
    word_t fetch_restart;

    // Truncate a packet before storing it. A stale target prediction
    // on a non-branch can also be discarded here.
    always_comb begin
        sequential_packet.fetch = d.fetch;
        sequential_packet.pair = d.pair;
        sequential_packet.last = d.last;
        if (d_two && (d.high.branch || d.high.jump)) begin
            sequential_packet.fetch.words = 1;
        end
        else if (d_three && (d.tail.branch || d.tail.jump)) begin
            sequential_packet.fetch.words = 2;
        end
        sequential_packet.fetch.predicted = d.fetch.pc + {28'b0, sequential_packet.fetch.words, 2'b0};
    end

    // Recreate the per-word addresses and pairing fields on the read
    // edge. Both packets came from successful, aligned RAM fetches.
    function automatic pair_t expand(input packet_t packet);
        pair_t value;
        value.fetch = packet.fetch;
        value.pair = packet.pair;
        value.last = packet.last;
        value.second_pc = packet.fetch.pc + 32'd4;
        value.third_pc = packet.fetch.pc + 32'd8;
        value.low = classify(packet.pair[31:0]);
        value.high = classify(packet.pair[63:32]);
        value.tail = classify(packet.last);
        value.fault = 1'b0;
        return value;
    endfunction

    // D can supply a second packet even if a stall holds it. Require
    // its address to match the stored successor of the first.
    assign eligible_packet = d_valid && !d.fault && memory_map_pkg::is_reservable(d.fetch.pc) &&
        !d.low.branch && !d.low.jump;
    assign fill = consume && eligible_packet;
    assign append = eligible_packet && d.fetch.pc == previous.fetch.predicted;
    assign fill_index = previous.fetch.pc[2 +: WINDOW_BITS];
    assign query_index = alternative[2 +: WINDOW_BITS];
    always_comb begin
        alternative = x.pc + (x_try_target ? x.p.imm : 32'd4);
        if (x.s.branch) begin
            alternative = x.simple_pc + (x_try_target ? x.s.imm : 32'd4);
        end
        else if (x.t.branch) begin
            alternative = x.third_pc + (x_try_target ? x.t.imm : 32'd4);
        end
        try_target = r.predicted == r.pc + 32'd4;
        if (r.t.branch) begin
            try_target = r.predicted == r.third_pc + 32'd4;
        end
        else if (r.s.branch && !r.swapped) begin
            try_target = r.predicted == r.simple_pc + 32'd4;
        end
        else if ((r.paired && !r.swapped) || r.s.branch) begin
            try_target = !r.across_target;
        end
    end

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            occupied <= '0;
            install <= 1'b0;
            recovering <= 1'b0;
        end
        else begin
            recovering <= redirect && recover;
            install <= !redirect && fill;
            // A stalled FENCE.I can safely discard all windows before
            // the stores drain. Keep discarding until M releases it.
            if (m_valid && m.g.p.fence_i) begin
                occupied <= '0;
            end
            else if (install) begin
                occupied[fill_index] <= 1'b1;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (fill) begin
            previous <= sequential_packet;
        end
        if (install) begin
            windows[fill_index] <= {previous, sequential_packet, append};
        end
        if (advance) begin
            x_try_target <= try_target;
            m_try_target <= x_try_target;
            lookup_pc <= alternative;
            window <= windows[query_index];
            // Discard a simultaneous read and write to one table entry.
            available <= occupied[query_index] && !(install && fill_index == query_index);
        end
        have_next <= window.longer;
        continuation <= expand(window.second);
    end

    assign resume_pc = window.longer ? window.second.fetch.predicted : window.first.fetch.predicted;
    assign recovered = expand(window.first);

    // A load-use interlock holds R and injects a bubble into X. Each of
    // the two upstream boundaries has room for one item after a stall.
    // This lets the RAM and decoder use local enables. On the first stall
    // save the input, then drain that copy before accepting another one.
    assign issue = advance && !hazard;
    assign accept_group = !r_valid || issue;
    assign dispatch = !group_full;
    assign consume = !d_valid || (dispatch && take_low);
    assign fetch = !sleeping && !halted && !pair_full && (!f_valid || fetched);

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            pair_full <= 1'b0;
            group_full <= 1'b0;
        end
        else if (redirect) begin
            pair_full <= 1'b0;
            group_full <= 1'b0;
        end
        else begin
            if (consume) begin
                pair_full <= 1'b0;
            end
            else if (f_valid && fetched) begin
                pair_full <= 1'b1;
            end
            if (accept_group) begin
                group_full <= 1'b0;
            end
            else if (d_valid || saved_valid) begin
                group_full <= 1'b1;
            end
        end
    end

    // D writes only the arriving group and sees a registered stall.
    // Preserve R on a first stall, then hold that copy while D's
    // final dispatch waits in the arrival slot. The hazard decision
    // selects a slot on the next cycle without driving a wide enable.
    assign r = parked ? held_group : arriving_group;
    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            parked <= 1'b0;
        end
        else begin
            parked <= !redirect && !accept_group;
        end
    end

    always_ff @(posedge clk) begin
        if (!pair_full) begin
            held_pair <= arriving;
        end
        if (!group_full) begin
            arriving_group <= decoded;
        end
        if (!parked) begin
            held_group <= arriving_group;
        end
    end

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            f_valid <= 1'b0;
            d_valid <= 1'b0;
            r_valid <= 1'b0;
            x_valid <= 1'b0;
            m_valid <= 1'b0;
        end
        else if (redirect) begin
            f_valid <= 1'b0;
            d_valid <= recover;
            r_valid <= 1'b0;
            x_valid <= 1'b0;
            m_valid <= 1'b0;
        end
        else begin
            if (fetch) begin
                f_valid <= 1'b1;
            end
            if (consume) begin
                d_valid <= (recovering && have_next) || pair_full || (f_valid && fetched);
            end
            if (accept_group) begin
                r_valid <= group_full || d_valid || saved_valid;
            end
            if (advance) begin
                x_valid <= r_valid && !hazard;
                m_valid <= x_valid;
            end
        end
    end

    // Capture both fetch addresses before selecting the resolved
    // path. With fetch stopped, copy the restart PC into next_fetch
    // on the following edge so a sleeping hart keeps its wakeup PC.
    assign pc = redirected ? restart_pc : next_fetch;
    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            redirected <= 1'b0;
            next_fetch <= RESET_PC;
        end
        else begin
            redirected <= redirect;
            next_fetch <= fetch ? predicted : pc;
        end
    end

    always_ff @(posedge clk) begin
        restart_pc <= fetch_restart;
    end

    // The RAM drives only held_pair. On the first stalled cycle,
    // copy its contents so held_pair can capture the final fetch.
    // Recovery owns D for one cycle and uses the stall slot to
    // inject a second packet before the fetch stream resumes.
    assign d = recovering ? replay : (holding_pair ? stalled_pair : held_pair);
    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            holding_pair <= 1'b0;
        end
        else begin
            holding_pair <= !consume || (recovering && have_next);
        end
    end

    always_ff @(posedge clk) begin
        if (fetch) begin
            f.pc <= pc;
            f.predicted <= predicted;
            f.words <= words;
        end
        replay <= recovered;
        if (recovering) begin
            stalled_pair <= continuation;
        end
        else if (!holding_pair) begin
            stalled_pair <= held_pair;
        end
        if (advance) begin
            x <= r;
        end
    end

    // The response adder starts on a RAM or multiplier output. Capture
    // its result separately so the carry chain ends at a register. Join
    // it with the selected lane before bypassing or comparing in M.
    word_t primary_result;
    assign primary_result = m.alu | m.transformed;
    assign executed.value = primary_result | ({32{m.primary_response}} & m.response);
    assign executed.simple = m.simple | ({32{m.simple_response}} & m.response);
    assign executed.third = WIDE ? (m.third | (m.response_mask & m.response) |
        (m.primary_mask & primary_result) | (m.simple_mask & m.simple)) : '0;

    // One LUT RAM per write lane. The owner bits select the latest bank.
    // Decode bypass choices a stage early in R. A younger writer shadows
    // older values even when its own data will require an interlock.
    // With all tags initially zero, unwritten sources select this
    // bank. Give speculative reads a defined value from power-up.
    word_t primary_bank[32] = '{default: '0};
    word_t simple_bank[32];
    word_t third_bank[32];
    // The XOR of three tags names the lane holding the latest write.
    // Each lane changes only its own tag and can use single-writer LUT
    // RAM for it. Tags keep the same lifetime as the register contents.
    localparam logic [1:0] PRIMARY_TAG = 2'd0;
    localparam logic [1:0] SIMPLE_TAG = 2'd1;
    localparam logic [1:0] THIRD_TAG = 2'd2;
    logic [1:0] primary_tags[32] = '{default: '0};
    logic [1:0] simple_tags[32] = '{default: '0};
    logic [1:0] third_tags[32] = '{default: '0};
    regidx_t [5:0] sources;
    logic [5:0] local_input;
    word_t [5:0] operands;
    word_t [5:0] substituted;
    logic [5:0] blocked;
    logic [5:0] blocked_aux;
    logic extend_load;
    logic extend_alu;
    logic pair_load;
    logic primary_extension;
    logic bypass_extension_primary;
    logic bypass_extension_simple;
    logic extend_previous_primary;
    logic extend_previous_simple;
    beat_t probe_data;
    beat_t blocking_data;
    logic direct_read;
    word_t aligned_load;
    word_t blocking_load;
    word_t registered_load;
    word_t extended_response;
    typedef struct packed {
        word_t mask;
        logic sign_byte;
        logic sign_half;
    } extension_t;
    extension_t x_extension;
    extension_t m_extension;
    decode_t post_op;

    function automatic word_t extend_value(input word_t bits, input extension_t control);
        return (control.mask & bits) |
            {{24{control.sign_byte && bits[7]}}, 8'b0} |
            {{16{control.sign_half && bits[15]}}, 16'b0};
    endfunction

    logic [1:0] may_delay;
    logic [1:0] delayed;
    logic [1:0] delayed_aux;
    logic [1:0] trailing_main;
    logic [1:0] trailing_aux;
    logic can_delay_simple;
    logic [1:0] needs_primary;
    logic [1:0] needs_simple;
    logic allow_primary;
    logic allow_simple;
    logic allow_base;
    logic allow_extension_primary;
    logic allow_extension_simple;
    logic pair_comparison;
    logic word_base;
    logic forwarded_base;
    word_t pointer;
    word_t pointer_address;
    word_t regular_address;
    word_t probe_address;
    logic beat_changed;
    logic probe_miss;
    logic retry_probe;
    logic [1:0] forward_compare;
    word_t comparison_load;
    word_t side_left;
    word_t side_right;
    logic third_mask;
    logic third_dependent;
    logic native_third;
    word_t third_bits;
    word_t mask_primary;
    word_t mask_auxiliary;
    word_t mask_response;
    logic [1:0] third_primary;
    logic [1:0] third_simple;
    logic [1:0] x_third_primary;
    logic [1:0] x_third_simple;
    logic x_late;
    logic low_product;
    logic forwardable;
    logic word_or_unsigned;
    logic full_word;
    logic add_response;
    logic late_partner;
    logic forward_primary;
    logic forward_simple;
    logic accumulate_primary;
    logic accumulate_simple;
    logic [3:0] addend_port;
    operation_t response_op;
    logic partner_a;
    logic partner_b;
    logic indexed;
    logic chained;
    logic chained_logic;
    logic apply_logic;
    logic [3:0] truth;
    word_t combined_value;
    word_t displacement;
    word_t memory_offset;
    word_t index_base;
    logic [5:3] index_select;
    logic [4:0] index_bypass;
    logic add_pair;
    logic add_b;
    logic add_bitwise;
    logic native_primary;
    logic native_simple;
    logic sum_primary;
    assign partner_a = r.swapped && r.s.rd != 0 && r.s.rd == r.p.a;
    assign partner_b = r.swapped && r.s.rd != 0 && r.s.rd == r.p.b;
    assign indexed = partner_a && (r.p.load || r.p.store);
    assign chained = r.p.simple && r.p.op == OP_ADD && (partner_a ^ partner_b);
    assign chained_logic = r.p.simple && combines(r.p) && (partner_a || partner_b);
    // A paired load has a younger, nonfaulting consumer. For two ALU
    // operations, the main lane instead consumes the auxiliary result.
    assign pair_load = r.paired && !r.swapped && r.p.load && r.p.rd != 0 && r.p.rd == r.s.a;
    assign primary_extension = r.p.simple && (HART_ID == 0 ? extension(r.p) : mask_op(r.p));
    assign post_op = primary_extension ? r.p : r.s;
    // Start the file reads before resolving in-group dependencies.
    assign sources = {r.t.b, r.t.a, r.s.b, r.s.a, r.p.b, r.p.a};
    assign third_mask = !r.third_early && mask_op(r.t);
    assign third_bits = r.t.op == OP_ZEXTH ? 32'hffff : r.t.imm;
    assign third_dependent = WIDE && (third_mask || r.t.branch);
    assign mask_response = ({32{accumulate_primary}} & mask_primary) |
        ({32{accumulate_simple}} & mask_auxiliary);
    assign third_primary = {2{third_dependent && r.p.rd != 0}} & {r.t.b == r.p.rd, r.t.a == r.p.rd};
    assign third_simple = {2{third_dependent && r.s.rd != 0}} & {r.t.b == r.s.rd, r.t.a == r.s.rd};
    assign local_input = {third_primary | third_simple, 1'b0, pair_load, partner_b, partner_a};
    // Immediate and PC operands already name x0 in the dependency checks.
    // Capture them in R so they use the regular bypass mux in X.
    assign substituted[0] = partner_a ? r.s.imm : (r.p.use_pc ? r.pc : '0);
    assign substituted[1] = partner_b ? r.s.imm : (r.p.use_imm ? r.p.imm : '0);
    assign substituted[2] = r.s.use_pc ? r.simple_pc : '0;
    assign substituted[3] = r.s.use_imm ? r.s.imm : '0;
    assign substituted[4] = r.t.use_pc ? r.third_pc : '0;
    assign substituted[5] = r.t.use_imm ? r.t.imm : '0;
    assign x_late = x.p.load || x.p.atomic_access || x.p.mul || x.p.count_bits ||
        x.p.divide || x.p.csr || x.p.fp;
    assign may_delay[0] = r.p.branch;
    assign may_delay[1] = r.p.branch || (r.p.store && !r.p.atomic_access);
    // Either lane can consume a returning result. ANDI already uses
    // the separate extension path when its input comes from a load.
    function automatic logic uses_response(input decode_t op, input logic from_a);
        logic arithmetic;

        // Keep the sign extender and the optional inversion off the
        // returning carry input. SUB inverts the register operand only.
        arithmetic = word_or_unsigned && (op.op == OP_ADD || (op.op == OP_SUB && from_a));
        return op.simple && (arithmetic || op.op inside {OP_OR, OP_XOR} || (op.op == OP_AND && !op.use_imm));
    endfunction

    // A branch or store consuming the result in M can still share
    // the group. Primary priority leaves only one late operation.
    assign low_product = x.p.mul && x.instruction[13:12] == 0;
    // Hart 0 can start an ALU operation on the incoming load or
    // product edge. Other harts wait for the regular L bypass.
    assign forwardable = HART_ID == 0 && (low_product || (x.p.load && !x.p.atomic_access));
    assign full_word = low_product || x.instruction[14:12] == LW;
    assign word_or_unsigned = full_word || x.instruction[14:12] inside {LBU, LHU};
    assign late_partner = !(partner_a || partner_b) || r.p.branch || (r.p.store && !partner_a);
    assign needs_primary = blocked[1:0] & ~may_delay;
    assign needs_simple = blocked[3:2] & {2{!can_delay_simple && !pair_comparison}};
    // The response path replaces one operand. Equal source names
    // would need both adder inputs, so test them in parallel with
    // the producer checks. The consumer may subtract only from A.
    assign allow_primary = forwardable && uses_response(r.p, x.p.rd == r.p.a) && !chained_logic &&
        (!chained || full_word) && r.p.a != r.p.b;
    assign allow_simple = forwardable && uses_response(r.s, x.p.rd == r.s.a) && r.s.a != r.s.b &&
        late_partner && !(|needs_primary);
    assign forward_primary = allow_primary && |blocked[1:0];
    assign forward_simple = allow_simple && |blocked[3:2];
    // A mask or extension can run on a preceding load's return edge.
    // Its partner must either be independent or wait until M to use it.
    // The two lanes share extension control, with primary priority.
    assign allow_extension_primary = x.p.load && !x.p.atomic_access && primary_extension;
    assign allow_extension_simple = x.p.load && !x.p.atomic_access &&
        r.s.simple && extension(r.s) && !primary_extension && late_partner;
    assign bypass_extension_primary = blocked[0] && allow_extension_primary;
    assign bypass_extension_simple = blocked[2] && allow_extension_simple;
    // A leading branch can compare a returning load in X. Other
    // late results use the regular interlock in this position.
    assign pair_comparison = r.s.branch && r.swapped && x.p.load && !x.p.atomic_access &&
        (HART_ID == 0 || x.instruction[14:12] == LW);
    assign can_delay_simple = r.s.branch && !r.swapped;
    // A returning LW supplies a complete base without a byte shifter.
    // Each address is still checked for alignment and range in order.
    assign allow_base = x.p.load && !x.p.atomic_access && x.instruction[14:12] == LW &&
        (r.p.load || r.p.store) && !r.p.atomic_access;
    assign word_base = blocked[0] && allow_base;
    assign hazard = (WIDE && !r.t.branch && |(blocked[5:4] | blocked_aux[5:4])) ||
        (!can_delay_simple && |blocked_aux[3:2]) || |(blocked_aux[1:0] & ~may_delay) ||
        (!allow_simple && (needs_simple[1] || (needs_simple[0] && !allow_extension_simple))) ||
        (!allow_primary && (needs_primary[1] || (needs_primary[0] && !allow_base && !allow_extension_primary)));

    always_ff @(posedge clk) begin
        if (advance) begin
            extend_load <= pair_load;
            extend_alu <= partner_a && primary_extension;
            extend_previous_primary <= bypass_extension_primary;
            extend_previous_simple <= bypass_extension_simple;
            x_extension.sign_byte <= post_op.op == OP_SEXTB;
            x_extension.sign_half <= post_op.op == OP_SEXTH;
            case (post_op.op)
                OP_SEXTB: begin
                    x_extension.mask <= 32'hff;
                end

                OP_SEXTH, OP_ZEXTH: begin
                    x_extension.mask <= 32'hffff;
                end

                default: begin // ANDI
                    x_extension.mask <= post_op.imm;
                end
            endcase
            m_extension <= x_extension;
        end
    end

    // Each table entry gives one output bit for {partner, other}.
    // Swapping the inputs handles the noncommutative operations.
    // A tied input uses the diagonal entries for both possible indices.
    function automatic logic [3:0] combine_table(input operation_t op, input logic use_a, input logic use_b);
        logic [3:0] bits;

        bits = logic_values(op);
        if (use_a && use_b) begin
            return {bits[3], bits[3], bits[0], bits[0]};
        end
        if (use_b) begin
            return {bits[3], bits[1], bits[2], bits[0]};
        end
        return bits;
    endfunction

    always_ff @(posedge clk) begin
        if (advance) begin
            delayed <= blocked[1:0] & may_delay;
            delayed_aux <= blocked_aux[1:0] & may_delay;
            native_third <= !third_mask || !(third_primary[0] || third_simple[0]);
            mask_primary <= {32{third_mask && third_primary[0]}} & third_bits;
            mask_auxiliary <= {32{third_mask && !third_primary[0] && third_simple[0]}} & third_bits;
            x_third_primary <= third_primary;
            x_third_simple <= third_simple & ~third_primary;
            m.trailing_primary <= x_third_primary;
            m.trailing_simple <= x_third_simple;
            m.trailing_response <= (x_third_primary & {2{accumulate_primary}}) |
                (x_third_simple & {2{accumulate_simple}});
            m.trailing_external <= ~(x_third_primary | x_third_simple);
            forwarded_base <= word_base;
            forward_compare <= {2{pair_comparison}} & blocked[3:2];
            trailing_main <= r.t.branch ? blocked[5:4] : blocked[3:2];
            trailing_aux <= r.t.branch ? blocked_aux[5:4] : blocked_aux[3:2];
            accumulate_primary <= forward_primary;
            accumulate_simple <= forward_simple;
            add_response <= x.p.load;
            addend_port <= {forward_simple && blocked[2], forward_simple && blocked[3],
                forward_primary && blocked[0], forward_primary && blocked[1]};
            response_op <= forward_simple ? r.s.op : r.p.op;
            add_pair <= chained;
            sum_primary <= chained && !forward_primary;
            apply_logic <= chained_logic;
            truth <= chained_logic ? combine_table(r.p.op, partner_a, partner_b) : '0;
            native_primary <= r.p.simple && !(partner_a && primary_extension) &&
                !chained && !chained_logic && !forward_primary && !bypass_extension_primary;
            native_simple <= !pair_load && !bypass_extension_simple && !forward_simple;
            add_b <= partner_a;
            add_bitwise <= r.s.op inside {OP_XOR, OP_OR, OP_AND};
        end
    end

    always_ff @(posedge clk) begin
        if (l_rd != '0) begin
            primary_bank[l_rd] <= l.value;
        end
        if (l_simple_rd != '0) begin
            simple_bank[l_simple_rd] <= l.simple;
        end
        if (l_third_rd != '0) begin
            third_bank[l_third_rd] <= l.third;
        end
    end

    always_ff @(posedge clk) begin
        if (l_rd != '0) begin
            primary_tags[l_rd] <= PRIMARY_TAG ^ simple_tags[l_rd] ^ third_tags[l_rd];
        end
        // If two lanes write one name, the primary is always younger.
        if (l_simple_rd != '0 && l_simple_rd != l_rd) begin
            simple_tags[l_simple_rd] <= SIMPLE_TAG ^ primary_tags[l_simple_rd] ^ third_tags[l_simple_rd];
        end
        if (l_third_rd != '0) begin
            third_tags[l_third_rd] <= THIRD_TAG ^ primary_tags[l_third_rd] ^ simple_tags[l_third_rd];
        end
    end

`ifndef SYNTHESIS
    // A direct map checks all names after writes, including those that
    // a younger bypass would hide from the next register read.
    logic [1:0] latest[32] = '{default: PRIMARY_TAG};

    always_ff @(posedge clk) begin
        assert (!core_n_rst || l_third_rd == '0 || (l_third_rd != l_rd && l_third_rd != l_simple_rd));
        for (int i = 0; i < 32; i++) begin
            assert ((primary_tags[i] ^ simple_tags[i] ^ third_tags[i]) == latest[i]);
        end
        if (l_simple_rd != '0) begin
            latest[l_simple_rd] <= SIMPLE_TAG;
        end
        if (l_rd != '0) begin
            latest[l_rd] <= PRIMARY_TAG;
        end
        if (l_third_rd != '0) begin
            latest[l_third_rd] <= THIRD_TAG;
        end
    end
`endif

    // Keep the T forwarding inputs and read ports out of dual-issue
    // harts even when the pipeline registers hold an invalid group.
    localparam int PORTS = WIDE ? 6 : 4;
    if (!WIDE) begin : unused_tail
        assign operands[5:4] = '0;
        assign blocked[5:4] = '0;
        assign blocked_aux[5:4] = '0;
    end
    for (genvar i = 0; i < PORTS; i++) begin : operand
        regidx_t source_reg;
        word_t file_data;
        word_t read_data;
        word_t captured;
        logic [5:0] select;
        logic [4:0] bypass;
        logic [4:0] next_bypass;
        logic [4:0] chosen;
        word_t primary_bits;
        word_t simple_bits;
        word_t response_bits;
        word_t early_operand;
        word_t late_operand;

        logic [1:0] owner;
        logic [5:0] producer_match;
        logic use_register;

        assign source_reg = sources[i];
        assign use_register = !local_input[i] && source_reg != 0;
        assign owner = primary_tags[source_reg] ^ simple_tags[source_reg] ^ third_tags[source_reg];
        assign file_data = ({32{owner == PRIMARY_TAG}} & primary_bank[source_reg]) |
            ({32{owner == SIMPLE_TAG}} & simple_bank[source_reg]) |
            ({32{WIDE && owner == THIRD_TAG}} & third_bank[source_reg]);

        assign producer_match[0] = x_valid && x.p.rd == source_reg;
        assign producer_match[1] = x_valid && x.s.rd == source_reg;
        assign producer_match[2] = WIDE && x_valid && x.t.rd == source_reg;
        assign producer_match[3] = m_valid && m.g.p.rd == source_reg;
        assign producer_match[4] = m_valid && m.g.s.rd == source_reg;
        assign producer_match[5] = WIDE && m_valid && m.g.t.rd == source_reg;
        for (genvar j = 0; j < 6; j++) begin : youngest
            assign select[j] = use_register && producer_match[j] && (producer_match << (6-j)) == '0;
        end
        assign blocked[i] = select[0] && x_late;
        // A load and its extension arrive together on the way into L.
        assign blocked_aux[i] = select[1] && extend_load;

        // Capture M as it completes and L as it writes the register
        // file. Only the producers still in X need a bypass in
        // the execution cycle. A younger match suppresses older data.
        word_t file_operand;
        logic [2:0] write_match;
        logic read_bank;
        assign write_match[0] = l_rd == source_reg;
        assign write_match[1] = l_simple_rd == source_reg && l_simple_rd != l_rd;
        assign write_match[2] = WIDE && l_third_rd == source_reg;
        assign read_bank = use_register && write_match == '0;

        assign file_operand = ({32{read_bank}} & file_data) |
            ({32{!use_register}} & substituted[i]) |
            ({32{use_register && write_match[0]}} & l.value) |
            ({32{use_register && write_match[1]}} & l.simple) |
            ({32{use_register && write_match[2]}} & l.third);
        // Choose which address to forward before M completes. One
        // path from the completing data can serve either base register.
        logic [5:3] from_completion;
        word_t base_operand;

        assign from_completion = i == 0 && indexed ? index_select : select[5:3];
        assign base_operand = i == 0 && indexed ? index_base : file_operand;
        assign read_data = ({32{from_completion[3]}} & completing.value) |
            ({32{from_completion[4]}} & completing.simple) |
            ({32{from_completion[5]}} & completing.third) |
            ({32{from_completion == '0}} & base_operand);

        // X already identifies the lane using the response adder.
        // Fold its selection into the R match so M can forward the
        // adder output directly to either input of a dependent ALU.
        assign next_bypass[0] = select[0] && !accumulate_primary;
        assign next_bypass[1] = select[1] && !accumulate_simple;
        assign next_bypass[2] = select[2];
        assign next_bypass[3] = select[2:0] == '0;
        assign next_bypass[4] = (select[0] && accumulate_primary) || (select[1] && accumulate_simple);

        // Fold the producer's immediate and the memory offset in R.
        // A register pair already occupies both inputs of the address
        // adder, so D permits that pair only with zero memory offset.
        if (i == 3) begin : shared_base
            assign index_base = r.s.use_imm ? r.s.imm + r.p.imm : file_operand;
            assign index_select = r.s.use_imm ? '0 : select[5:3];
            assign index_bypass = next_bypass;
        end

        // Fold the bypass choice and scale into the same select.
        // The scaled index replaces the immediate for memory and
        // supplies the partner's first term for a dependent addition.
        if (i == 2) begin : scaled_source
            logic [3:0] shifts;
            logic [3:0] from_primary;
            logic [3:0] from_simple;
            logic [3:0] from_third;
            logic [3:0] from_file;
            logic [3:0] from_response;

            function automatic word_t scaled(input logic [3:0] mask, input word_t value);
                return ({32{mask[0]}} & value) | ({32{mask[1]}} & (value << 1)) |
                    ({32{mask[2]}} & (value << 2)) | ({32{mask[3]}} & (value << 3));
            endfunction

            assign shifts = {4{indexed || chained}} & {r.s.op == OP_SH3ADD, r.s.op == OP_SH2ADD,
                r.s.op == OP_SH1ADD, r.s.op == OP_ADD};
            always_ff @(posedge clk) begin
                if (advance) begin
                    memory_offset <= indexed || chained ? '0 : r.p.imm;
                    from_primary <= shifts & {4{next_bypass[0]}};
                    from_simple <= shifts & {4{next_bypass[1]}};
                    from_third <= shifts & {4{next_bypass[2]}};
                    from_file <= shifts & {4{next_bypass[3]}};
                    from_response <= shifts & {4{next_bypass[4]}};
                end
            end
            assign displacement = memory_offset | scaled(from_primary, primary_result) | scaled(from_simple, m.simple) |
                scaled(from_third, executed.third) | scaled(from_file, captured) | scaled(from_response, m.response);
        end

        // A dependent mask in T selects bits of its producer at the
        // bypass mux. R knows those bits before the producer finishes
        // in X. A stall holds both the selection and M's results.
        assign chosen = i == 0 && indexed ? index_bypass : next_bypass;
        always_ff @(posedge clk) begin
            if (advance) begin
                captured <= read_data;
                bypass <= chosen;
                primary_bits <= {32{chosen[0]}} | ({32{chosen[2]}} & mask_primary);
                simple_bits <= {32{chosen[1]}} | ({32{chosen[2]}} & mask_auxiliary);
                response_bits <= {32{chosen[4]}} | ({32{chosen[2]}} & mask_response);
            end
        end

        assign early_operand = (primary_bits & m.alu) | (simple_bits & m.simple) |
            ({32{bypass[3]}} & captured);
        assign late_operand = ({32{bypass[2]}} & m.third) | (response_bits & m.response) |
            (primary_bits & m.transformed);
        assign operands[i] = early_operand | late_operand;

`ifndef SYNTHESIS
        always_ff @(posedge clk) begin
            if (core_n_rst && x_valid) begin
                assert ($onehot(bypass));
                if (bypass[2]) begin
                    assert (operands[i] == executed.third);
                end
                assert (!(bypass[0] && m.primary_response));
                assert (!(bypass[1] && m.simple_response));
                assert (!bypass[4] || m.primary_response || m.simple_response);
            end
        end
`endif
    end

    word_t a;
    word_t b;
    word_t [1:0] alu;
    word_t simple_result;
    word_t third_result;
    word_t address;
    word_t target;
    word_t fallthrough;
    word_t side_target;
    word_t side_next;
    logic side_taken;
    word_t compare_a;
    word_t compare_b;
    logic x_local_a;
    logic x_local_b;
    word_t trailing_left;
    word_t trailing_right;
    logic misaligned;
    byte_mask_t lanes;
    byte_mask_t probe_lanes;
    assign a = operands[0];
    assign b = operands[1];
    forge_alu primary_alu (
        .op(x.p.op), .a, .b, .shift_count(b[4:0]), .value(alu)
    );
    forge_alu #(.PRIMARY(1'b0)) simple_alu (
        .op(x.s.op), .a(operands[2]), .b(operands[3]), .shift_count(x.s.imm[4:0]), .value(simple_result)
    );

    forge_alu #(.PRIMARY(1'b0), .TAIL(1'b1)) third_alu (
        .op(x.t.op), .a(operands[4]), .b(operands[5]), .shift_count(x.t.imm[4:0]), .value(third_result)
    );

    // Keep just one four-entry lookup after the first ALU.
    for (genvar i = 0; i < 32; i++) begin : partner_logic
        logic other;
        assign other = add_b ? b[i] : a[i];
        assign combined_value[i] = truth[{simple_result[i], other}];
    end

    // The dependent sum runs beside the first ALU, so both register
    // results are available on the next edge. A logical producer uses
    // just one of the three adder inputs.
    word_t bitwise_result;
    word_t add_left;
    word_t add_right;
    word_t paired_sum;
    assign bitwise_result = ({32{x.s.op == OP_AND}} & (operands[2] & operands[3])) |
        ({32{x.s.op == OP_OR}} & (operands[2] | operands[3])) |
        ({32{x.s.op == OP_XOR}} & (operands[2] ^ operands[3]));
    assign add_left = add_bitwise ? bitwise_result : displacement;
    assign add_right = add_bitwise ? '0 : operands[3];
    assign paired_sum = add_left + add_right + (add_b ? b : a);

    // Commutative operations share one port for the independent
    // operand. Keep the incoming load or low product on its own input.
    logic [63:0] product;
    word_t addend;
    word_t accumulated;
    word_t incoming_addend;
    word_t incoming_bits;
    word_t sum;
    word_t triple_sum;
    word_t bitwise_response;
    logic arithmetic_response;
    logic subtract_response;

    assign addend = ({32{addend_port[0]}} & a) | ({32{addend_port[1]}} & b) |
        ({32{addend_port[2]}} & operands[2]) | ({32{addend_port[3]}} & operands[3]);
    assign incoming_bits = add_response ? aligned_load : product[31:0];
    assign subtract_response = response_op == OP_SUB;
    assign sum = incoming_addend + (addend ^ {32{subtract_response}}) + 32'(subtract_response);
    assign arithmetic_response = subtract_response || (response_op == OP_ADD && !add_pair);

    // A chain through the partner's adder has three inputs. The full
    // word selector bypasses byte alignment on this path. A narrower
    // load waits for the register stage if both adders would be used.
    assign triple_sum = (add_response ? pointer : product[31:0]) + add_left + add_right;
    assign bitwise_response = ({32{response_op == OP_AND}} & (incoming_bits & addend)) |
        ({32{response_op == OP_OR}} & (incoming_bits | addend)) |
        ({32{response_op == OP_XOR}} & (incoming_bits ^ addend));
    assign accumulated = ({32{arithmetic_response}} & sum) |
        ({32{add_pair}} & triple_sum) | bitwise_response;

    function automatic logic condition(input word_t left, input word_t right, input logic [2:0] kind);
        word_t left_key;
        word_t right_key;
        logic predicate;

        // Bias signed operands into unsigned order before comparison.
        left_key = {left[31] ^ !kind[1], left[30:0]};
        right_key = {right[31] ^ !kind[1], right[30:0]};
        predicate = kind[2] ? left_key < right_key : left == right;
        return predicate ^ kind[0];
    endfunction

    // Resolve a leading branch in X to gate the memory request.
    // A trailing branch can instead capture a completing load on
    // the way into M, just like the primary branch.
    assign side_target = x.t.branch ? x.third_pc + x.t.imm : x.simple_pc + x.s.imm;
    assign side_next = (x.t.branch ? x.third_pc : x.simple_pc) + 32'd4;
    // Worker comparisons take a whole word before byte alignment.
    assign comparison_load = HART_ID == 0 ? aligned_load : pointer;
    assign side_left = forward_compare[0] ? comparison_load : operands[2];
    assign side_right = forward_compare[1] ? comparison_load : operands[3];
    assign side_taken = condition(side_left, side_right, x.simple_instruction[14:12]);
    // A comparison sees the adder directly. The lane using the
    // adder leaves its early contribution zero, so both paths can
    // join at the same level as inputs from previous groups.
    assign trailing_left = ({32{m.trailing_primary[0]}} & primary_result) |
        ({32{m.trailing_simple[0]}} & m.simple) | ({32{m.trailing_response[0]}} & m.response) |
        ({32{m.trailing_external[0]}} & m.trailing_a);
    assign trailing_right = ({32{m.trailing_primary[1]}} & primary_result) |
        ({32{m.trailing_simple[1]}} & m.simple) | ({32{m.trailing_response[1]}} & m.response) |
        ({32{m.trailing_external[1]}} & m.trailing_b);
    assign trailing_taken = condition(trailing_left, trailing_right, m.trailing_kind);
    assign branch_taken = trailing_branch ? trailing_taken : m.side_taken;
    assign x_local_a = x.swapped && x.s.rd != 0 && x.s.rd == x.p.a;
    assign x_local_b = x.swapped && x.s.rd != 0 && x.s.rd == x.p.b;
    assign compare_a = (m.local_a ? m.simple : m.a) | ({32{m.local_a_response}} & m.response);
    assign compare_b = (m.local_b ? m.simple : m.b) | ({32{m.local_b_response}} & m.response);
    assign taken = m.g.p.jump || (m.g.p.branch && condition(compare_a, compare_b, m.g.instruction[14:12]));

    typedef struct packed {
        logic [7:0] first;
        logic [3:0] second;
        logic [1:0] upper;
        logic [7:0] sign_byte;
        logic [3:0] sign_half;
    } load_selection_t;
    load_selection_t selection;

    // Decode the byte lanes on the probe edge. A natural alignment
    // places the second byte in an odd lane, and the upper half in
    // lanes 2 and 3 of one word. The sign has its own reduction.
    function automatic load_selection_t select_load(
        input logic [2:0] offset,
        input logic [2:0] kind
    );
        load_selection_t enabled;

        enabled.first = 8'b1 << offset;
        enabled.second = (kind inside {LH, LHU, LW}) ? 4'b1 << offset[2:1] : '0;
        enabled.upper = kind == LW ? 2'b1 << offset[2] : '0;
        enabled.sign_byte = kind == LB ? enabled.first : '0;
        enabled.sign_half = kind == LH ? enabled.second : '0;
        return enabled;
    endfunction

    function automatic word_t load_value(
        input beat_t data,
        input load_selection_t enabled
    );
        logic [7:0] low_byte;
        logic [7:0] high_byte;
        logic [15:0] upper;
        logic byte_sign;
        logic half_sign;

        low_byte = '0;
        high_byte = '0;
        byte_sign = 1'b0;
        half_sign = 1'b0;
        for (int i = 0; i < 8; i++) begin
            low_byte |= {8{enabled.first[i]}} & data[8*i +: 8];
            byte_sign |= enabled.sign_byte[i] && data[8*i + 7];
        end
        for (int i = 0; i < 4; i++) begin
            high_byte |= {8{enabled.second[i]}} & data[16*i+8 +: 8];
            half_sign |= enabled.sign_half[i] && data[16*i + 15];
        end
        upper = ({16{enabled.upper[0]}} & data[31:16]) |
            ({16{enabled.upper[1]}} & data[63:48]);
        return {upper | {16{byte_sign || half_sign}}, high_byte | {8{byte_sign}}, low_byte};
    endfunction

    // Fold the port choice into the byte enables in parallel with the
    // RAM probe. Arithmetic accepts LW, LBU, LHU or a low product, so
    // high bytes selected here never depend on a returning sign bit.
    if (HART_ID == 0) begin : return_adder
        logic from_probe;
        logic [7:0] first;
        logic [3:0] second;
        logic [1:0] upper;
        word_t other;

        assign from_probe = add_response && direct_read;
        assign first = {8{from_probe}} & selection.first;
        assign second = {4{from_probe}} & selection.second;
        assign upper = {2{from_probe}} & selection.upper;
        assign other = ({32{!add_response}} & product[31:0]) |
            ({32{add_response}} & registered_load);

        // Three enabled bits fit a six-input LUT. Keep these reductions
        // independent of the regular sign-extending load path.
        (* keep = "true" *) logic [7:0] low_0_to_2;
        (* keep = "true" *) logic [7:0] low_3_to_5;
        (* keep = "true" *) logic [7:0] low_6_to_7;
        assign low_0_to_2 = ({8{first[0]}} & probe_data[7:0]) |
            ({8{first[1]}} & probe_data[15:8]) | ({8{first[2]}} & probe_data[23:16]);
        assign low_3_to_5 = ({8{first[3]}} & probe_data[31:24]) |
            ({8{first[4]}} & probe_data[39:32]) | ({8{first[5]}} & probe_data[47:40]);
        assign low_6_to_7 = ({8{first[6]}} & probe_data[55:48]) |
            ({8{first[7]}} & probe_data[63:56]);

        assign incoming_addend[7:0] = other[7:0] | low_0_to_2 | low_3_to_5 | low_6_to_7;
        assign incoming_addend[15:8] = other[15:8] |
            ({8{second[0]}} & probe_data[15:8]) | ({8{second[1]}} & probe_data[31:24]) |
            ({8{second[2]}} & probe_data[47:40]) | ({8{second[3]}} & probe_data[63:56]);
        assign incoming_addend[31:16] = other[31:16] |
            ({16{upper[0]}} & probe_data[31:16]) | ({16{upper[1]}} & probe_data[63:48]);
    end
    else begin : interlocked_return
        assign incoming_addend = '0;
    end

    // Only the edge completing M samples this sum. During a wait the
    // data port keeps probing M, including after an older store drains.
    assign pointer = ({32{direct_read && !m.address[2]}} & probe_data[31:0]) |
        ({32{direct_read && m.address[2]}} & probe_data[63:32]) |
        ({32{!direct_read && !m.address[2]}} & blocking_data[31:0]) |
        ({32{!direct_read && m.address[2]}} & blocking_data[63:32]);
    assign pointer_address = pointer + x.p.imm;

    // Start a read directly from the forwarded pointer while adding
    // the displacement. Hold M for a fresh probe if the sum leaves
    // this beat. The byte offset never drives a RAM address pin.
    assign regular_address = a + displacement;
    assign probe_address = forwarded_base ? {pointer[31:3], pointer_address[2:0]} : regular_address;
    assign beat_changed = pointer_address[31:3] != pointer[31:3];
    always_ff @(posedge clk) begin
        probe_miss <= advance && forwarded_base && x.p.load && beat_changed;
    end

    always_comb begin
        address = forwarded_base ? pointer_address : regular_address;
        target = x.p.indirect ? {address[31:1], 1'b0} : x.pc + x.p.imm;
        fallthrough = (x.paired && !x.swapped ? x.simple_pc : x.pc) + 32'd4;
        if (x.triplet && !x.third_early) begin
            fallthrough = x.third_pc + 32'd4;
        end
        case (x.instruction[13:12])
            2'd0: begin
                probe_lanes = 8'h01 << address[2:0];
                misaligned = 1'b0;
            end

            2'd1: begin
                probe_lanes = 8'h03 << {address[2:1], 1'b0};
                misaligned = address[0];
            end

            2'd2: begin
                probe_lanes = address[2] ? 8'hf0 : 8'h0f;
                misaligned = |address[1:0];
            end

            default: begin
                probe_lanes = '1;
                misaligned = |address[2:0];
            end
        endcase
    end

    // A lane consuming the response adder contributes zero here.
    // Keep the mask separate through M so a dependent T instruction
    // adds no logic between either ALU and its result register.
    word_t primary_value;
    word_t auxiliary_value;
    word_t transformed;
    word_t partner_extension;

    // All harts can mask the ALU result on this edge. Only hart 0
    // also has the path for sign extension from this ALU.
    assign partner_extension = HART_ID == 0 ? extend_value(simple_result, x_extension) :
        (simple_result & x_extension.mask);

    assign primary_value = ({32{native_primary}} & alu[0]) | ({32{x.p.jump}} & (x.pc + 32'd4)) |
        ({32{extend_previous_primary}} & extended_response) |
        ({32{sum_primary}} & paired_sum);
    // An operation on S can use the last output of its ALU. Share
    // this register with the mutually exclusive upper ALU result.
    // The truth table is zero for every instruction except chained logic.
    assign transformed = combined_value | ({32{extend_alu}} & partner_extension) |
        ({32{native_primary}} & alu[1]);
    assign auxiliary_value = ({32{native_simple}} & simple_result) |
        ({32{extend_previous_simple}} & extended_response);

    // Choose operands in X to keep a selector off the FPR read path.
    // A paired load in the primary lane always writes an FPR.
    word_t fp_instruction;
    logic uses_rounding;
    assign fp_instruction = x.s.fp ? x.simple_instruction : x.instruction;
    assign uses_rounding = x.s.uses_rm || x.p.uses_rm;

    always_ff @(posedge clk) begin
        if (advance) begin
            m.g <= x;
            m.csr_read <= decode_csr(x.instruction[31:20]);
            // A CSR may write frm on this edge. Capture just the
            // instruction's choices and test the live mode in M.
            m.dynamic_rm <= uses_rounding && fp_instruction[14:12] == 7;
            m.reserved_rm <= uses_rounding && fp_instruction[14:12] inside {3'd5, 3'd6};
            m.calculate <= x.s.fp || (x.p.fp && !(x.p.load || x.p.store));
            m.calculation <= fp_instruction;
            // Branch operands and store data can wait through X.
            // Capture either completion as M advances, so a subsequent
            // stall retains the value even after the writer has drained.
            m.a <= delayed[0] ? completing.value : (delayed_aux[0] ? completing.simple : a);
            m.b <= delayed[1] ? completing.value : (delayed_aux[1] ? completing.simple : b);
            m.extend_load <= extend_load;
            m.response <= HART_ID == 0 ? accumulated : '0;
            m.primary_response <= accumulate_primary;
            m.simple_response <= accumulate_simple;
            m.response_mask <= mask_response;
            m.primary_mask <= mask_primary;
            m.simple_mask <= mask_auxiliary;
            m.alu <= primary_value;
            m.transformed <= transformed;
            m.simple <= auxiliary_value;
            m.third <= {32{native_third}} & third_result;
            m.address <= address;
            lanes <= probe_lanes;
            selection <= select_load(address[2:0], x.instruction[14:12]);
            m.target <= target;
            m.fallthrough <= fallthrough;
            m.after_primary <= x.pc + 32'd4;
            m.side_taken <= side_taken;
            m.trailing_a <= trailing_main[0] ? completing.value : (trailing_aux[0] ?
                completing.simple : (x.t.branch ? operands[4] : operands[2]));
            m.trailing_b <= trailing_main[1] ? completing.value : (trailing_aux[1] ?
                completing.simple : (x.t.branch ? operands[5] : operands[3]));
            // JAL has two zero source indices. BEQ makes its transfer
            // unconditional without another mux after the comparison.
            if (x.s.jump || x.t.jump) begin
                m.trailing_kind <= BEQ;
            end
            else begin
                m.trailing_kind <= x.t.branch ? x.third_instruction[14:12] : x.simple_instruction[14:12];
            end
            m.side_target <= side_target;
            m.side_fallthrough <= side_next;
            // Compare both successors in X. A trailing branch can then
            // redirect on its M comparison without a second subtraction.
            m.trailing_missed_target <= side_target != x.predicted;
            m.trailing_missed_next <= side_next != x.predicted;
            m.sequential_miss <= fallthrough != x.predicted;
            m.side_missed_target <= x.s.branch && x.swapped && side_target != x.pc;
            m.side_missed_fallthrough <= x.s.branch && x.swapped && x.across_target;
            m.local_a <= x_local_a;
            m.local_b <= x_local_b;
            m.local_a_response <= x_local_a && accumulate_simple;
            m.local_b_response <= x_local_b && accumulate_simple;
            m.ram <= memory_map_pkg::is_reservable(address);
            m.misaligned <= misaligned;
        end
    end

    // A group owns M until all its operations can complete. Interrupts
    // preempt the whole group only on its first edge. Once an MMIO request
    // starts, it runs exactly once even if an interrupt becomes pending.
    logic memory_op;
    logic request;
    logic memory_ready;
    logic memory_error;
    logic bad_address;
    logic divide_prepare;
    logic divide_request;
    logic divide_done;
    word_t divide_result;
    beat_t read_data;
    word_t raw;
    beat_t write_data;
    logic irq;
    logic wake;
    logic masked;
    logic bad_csr;
    logic other_fault;
    logic finish_on_wfi;
    word_t irq_cause;
    word_t cause;
    word_t fault_pc;
    word_t fault_value;
    word_t csr_result;
    word_t mtvec;
    word_t mepc;
    logic [1:0] count;

    // Floating-point memory returns and arithmetic results have separate
    // write ports. The owner bit selects the last writer. An arithmetic
    // destination stays pending until the result reaches its bank.
    beat_t fp_loaded[32];
    // Untouched registers hold boxed quiet NaNs at power-up. A trap
    // can save every register before the first arithmetic instruction.
    beat_t fp_calculated[32] = '{default: '1};
    logic [31:0] fp_owner;
    logic [31:0] fp_pending;
    logic fp_early;
    word_t fp_early_result;
    logic [4:0] fp_early_flags;
    logic l_fp_load;
    regidx_t l_fp_rd;
    beat_t l_fp_data;
    regidx_t fa;
    regidx_t fb;
    regidx_t fc;
    regidx_t fd;
    beat_t fp_a;
    beat_t fp_b;
    beat_t fp_c;
    logic fp_enabled;
    logic [2:0] frm;
    logic [2:0] rounding;
    logic fp_illegal;
    logic invalid_rounding;
    logic later_calculation;
    logic replay_calculation;
    logic fp_hazard;
    logic fp_issue;
    logic fp_accept;
    logic fp_ready;
    logic fp_started;
    logic fp_complete;
    logic fp_writeback;
    logic fp_blocked;
    logic fp_ordered;
    logic fp_arithmetic;
    logic fp_access;
    regidx_t fp_rd;
    beat_t fp_result;
    logic [4:0] fp_flags;
    logic [4:0] accrued;

    assign fa = m.calculation[19:15];
    assign fb = m.calculation[24:20];
    assign fc = m.calculation[31:27];
    assign fd = m.calculation[11:7];
    // A dependent instruction or store can consume either write port on
    // the write edge. A same-edge arithmetic issue then owns that name
    // until its own result arrives, including consecutive writes to fd.
    function automatic beat_t fp_operand(input regidx_t id);
        logic from_load;
        logic from_arithmetic;
        logic from_file;
        from_load = l_fp_load && id == l_fp_rd;
        from_arithmetic = fp_writeback && id == fp_rd;
        from_file = !from_load && !from_arithmetic;
        return ({64{from_load}} & l_fp_data) | ({64{from_arithmetic}} & fp_result) |
            ({64{from_file && fp_owner[id]}} & fp_loaded[id]) |
            ({64{from_file && !fp_owner[id]}} & fp_calculated[id]);
    endfunction

    function automatic logic pending(input regidx_t id);
        return fp_pending[id] && !(fp_writeback && id == fp_rd);
    endfunction

    // Look up three sources and up to two destinations in X. A
    // returning value leaves the pending set on this edge unless
    // the issuing instruction takes that name again. During a stall
    // M waits only for names written by older instructions.
    logic [4:0] fp_waiting;
    logic [4:0] fp_busy;
    function automatic logic pending_after(input regidx_t id);
        return pending(id) || (fp_accept && m.g.p.fp_write && fd == id);
    endfunction

    assign fp_busy[0] = fp_waiting[0] && !(fp_writeback && fa == fp_rd);
    assign fp_busy[1] = fp_waiting[1] && !(fp_writeback && fb == fp_rd);
    assign fp_busy[2] = fp_waiting[2] && !(fp_writeback && fc == fp_rd);
    assign fp_busy[3] = fp_waiting[3] && !(fp_writeback && fd == fp_rd);
    assign fp_busy[4] = fp_waiting[4] && !(fp_writeback && m.g.instruction[11:7] == fp_rd);

    always_ff @(posedge clk) begin
        if (advance) begin
            fp_waiting[0] <= (x.p.fp_a || x.s.fp_a) && pending_after(fp_instruction[19:15]);
            fp_waiting[1] <= (x.p.fp_b || x.s.fp_b) && pending_after(fp_instruction[24:20]);
            fp_waiting[2] <= (x.p.fp_c || x.s.fp_c) && pending_after(fp_instruction[31:27]);
            fp_waiting[3] <= x.p.fp_write && pending_after(fp_instruction[11:7]);
            fp_waiting[4] <= x.s.fp && pending_after(x.instruction[11:7]);
        end
        else begin
            fp_waiting <= fp_busy;
        end
    end

    // Read the banks in X, including both writes at the end of X. A
    // stalled M keeps a write seen during the stall even if the writer
    // leaves the bypass path before the operation can issue.
    beat_t saved_a;
    beat_t saved_b;
    beat_t saved_c;
    logic [2:0] load_match;

    always_ff @(posedge clk) begin
        load_match[0] <= fp_instruction[19:15] == m.g.instruction[11:7];
        load_match[1] <= fp_instruction[24:20] == m.g.instruction[11:7];
        load_match[2] <= fp_instruction[31:27] == m.g.instruction[11:7];
        if (advance) begin
            saved_a <= fp_operand(fp_instruction[19:15]);
            saved_b <= fp_operand(fp_instruction[24:20]);
            saved_c <= fp_operand(fp_instruction[31:27]);
        end
        else begin
            saved_a <= fp_a;
            saved_b <= fp_b;
            saved_c <= fp_c;
        end
    end

    // A load can retire only as M advances, so load_match belongs
    // to this group whenever l_fp_load is high. A pending operand
    // can be consumed only on its own arithmetic completion edge.
    // Select between the two registered sources before adding the
    // returning value to the direct path through the arbiter.
    (* keep = "true" *) beat_t prepared_a;
    (* keep = "true" *) beat_t prepared_b;
    (* keep = "true" *) beat_t prepared_c;

    assign prepared_a = {64{!fp_waiting[0]}} & (l_fp_load && load_match[0] ? l_fp_data : saved_a);
    assign prepared_b = {64{!fp_waiting[1]}} & (l_fp_load && load_match[1] ? l_fp_data : saved_b);
    assign prepared_c = {64{!fp_waiting[2]}} & (l_fp_load && load_match[2] ? l_fp_data : saved_c);
    assign fp_a = prepared_a | ({64{fp_waiting[0]}} & fp_result);
    assign fp_b = prepared_b | ({64{fp_waiting[1]}} & fp_result);
    assign fp_c = prepared_c | ({64{fp_waiting[2]}} & fp_result);
    assign rounding = m.calculation[14:12] == 7 ? frm : m.calculation[14:12];
    // A mispredicted FP access neither observes FS nor allocates a
    // pending destination. The auxiliary branch can retire on its own.
    assign invalid_rounding = m.reserved_rm || (m.dynamic_rm && frm > 4);
    // With the load first, a device wait can outlast an available
    // arithmetic slot. In that case and for a reserved rounding mode,
    // finish the load alone and fetch its successor as a fresh group.
    assign later_calculation = m.g.s.fp && !m.g.swapped;
    assign replay_calculation = later_calculation && (!m.ram || invalid_rounding);
    assign fp_illegal = !annul_memory && m.g.p.fp &&
        (!fp_enabled || (invalid_rounding && !later_calculation));
    assign fp_hazard = |fp_busy;
    assign fp_access = m_valid && !interrupt && !annul_memory && m.g.p.fp && !fp_illegal;
    // An older calculation survives a load fault. A younger one
    // becomes irrevocable only on a successful RAM read.
    assign fp_arithmetic = m_valid && !interrupt && m.calculate && fp_enabled && !invalid_rounding &&
        (!later_calculation || (m.ram && !bad_address && !retry_probe && memory_ready));
    assign fp_issue = fp_arithmetic && !fp_hazard && !fp_started;
    assign fp_accept = fp_issue && fp_ready;
    assign fp_writeback = fp_complete;
    assign accrued = (fp_complete ? fp_flags : '0) | (fp_early ? fp_early_flags : '0);

    // Integer results keep M until the response arrives. Other FP work
    // becomes irrevocable on acceptance and can overlap independent issue.
    // Drain before observing or replacing fflags, and before sleeping.
    assign fp_ordered = m_valid && !interrupt && (m.g.p.csr || m.g.p.wfi) &&
        (|fp_pending || l_fp_load);
    assign fp_blocked = fp_ordered || (fp_access && fp_hazard) ||
        (fp_arithmetic && (m.g.p.fp_write ? !fp_started && !fp_ready : !fp_early));

    if (HART_ID < FAST_HARTS) begin : private_arithmetic
        assign cache_bus.fp_request = '0;

        forge_fpu fpu (
            .clk, .n_rst(core_n_rst), .valid(fp_issue), .ready(fp_ready), .instruction(m.calculation),
            .rounding, .operand_a(fp_a), .operand_b(fp_b), .operand_c(fp_c),
            .integer_a(m.a), .early(fp_early), .early_result(fp_early_result),
            .early_flags(fp_early_flags), .complete(fp_complete), .destination(fp_rd),
            .result(fp_result), .flags(fp_flags)
        );
    end
    else begin : shared_arithmetic
        assign cache_bus.fp_request.valid = fp_issue;
        assign cache_bus.fp_request.data.instruction = m.calculation;
        assign cache_bus.fp_request.data.rounding = rounding;
        assign cache_bus.fp_request.data.fp_write = m.g.p.fp_write;
        assign cache_bus.fp_request.data.integer_a = m.a;
        assign cache_bus.fp_request.data.a = fp_a;
        assign cache_bus.fp_request.data.b = fp_b;
        assign cache_bus.fp_request.data.c = fp_c;
        assign fp_ready = cache_bus.fp_response.ready;
        assign fp_early = cache_bus.fp_response.early;
        assign fp_early_result = cache_bus.fp_response.early_result;
        assign fp_early_flags = cache_bus.fp_response.early_flags;
        assign fp_complete = cache_bus.fp_response.complete;
        assign fp_rd = cache_bus.fp_response.destination;
        assign fp_result = cache_bus.fp_response.result;
        assign fp_flags = cache_bus.fp_response.flags;
    end

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            fp_owner <= '0;
            fp_pending <= '0;
            fp_started <= 1'b0;
            l_fp_load <= 1'b0;
        end
        else begin
            l_fp_load <= retire_primary && m.g.p.fp && m.g.p.load;
            if (l_fp_load) begin
                fp_owner[l_fp_rd] <= 1'b1;
            end
            if (fp_writeback) begin
                fp_owner[fp_rd] <= 1'b0;
                fp_pending[fp_rd] <= 1'b0;
            end
            if (fp_accept && m.g.p.fp_write) begin
                fp_pending[fd] <= 1'b1;
            end
            if (advance) begin
                fp_started <= 1'b0;
            end
            else if (fp_accept) begin
                fp_started <= 1'b1;
            end
        end
    end

    always_ff @(posedge clk) begin
        l_fp_rd <= m.g.instruction[11:7];
        l_fp_data <= m.g.instruction[12] ? read_data : {32'hffffffff, raw};
        if (l_fp_load) begin
            fp_loaded[l_fp_rd] <= l_fp_data;
        end
        if (fp_writeback) begin
            fp_calculated[fp_rd] <= fp_result;
        end
    end

    assign memory_op = (m.g.p.load || m.g.p.store) && !annul_memory;
    assign bad_address = m.misaligned || (m.g.p.atomic_access && !m.ram);
    assign interrupt = m_valid && !waiting && irq;
    assign retry_probe = m.ram && probe_miss;
    // RAM can accept both operations together. Blocking reads
    // use separate cycles so the request stays stable until ready.
    logic pair_ready;
    assign pair_ready = !m.g.s.fp || fp_started || replay_calculation || (m.ram && fp_ready);
    assign request = m_valid && !interrupt && memory_op && !retry_probe &&
        !bad_address && !fp_illegal && !fp_hazard && pair_ready;
    // Capture magnitudes from the forwarded X operands. A flush or an
    // interrupt cancels this preparation by suppressing the M request.
    assign divide_prepare = advance && x_valid && x.p.divide;
    assign divide_request = m_valid && !interrupt && m.g.p.divide;

    always_comb begin
        case (m.g.instruction[13:12])
            2'd0: begin
                write_data = {8{compare_b[7:0]}};
            end

            2'd1: begin
                write_data = {4{compare_b[15:0]}};
            end

            2'd2: begin
                write_data = m.g.p.fp ? {2{fp_b[31:0]}} : {2{compare_b}};
            end

            default: begin // FSD
                write_data = fp_b;
            end
        endcase
    end

    // A load waiting in M has to repeat its probe. An atomic needs
    // that same port throughout arbitration. Other stalls can leave
    // the next address on the RAM pins until X advances.
    logic hold_probe;
    logic wait_destination;
    assign wait_destination = fp_busy[3] || (m.g.s.fp && (fp_hazard || !pair_ready));
    assign hold_probe = m_valid && (((m.g.p.load || m.g.p.store) && !memory_ready) ||
        (m.g.p.load && (retry_probe || wait_destination)));

    `PRISM_DCACHE_MODULE data_cache (
        .clk, .n_rst(core_n_rst), .advance(!hold_probe),
        .probe_address, .probe_lanes, .probe_data, .blocking_data,
        .request, .ram(m.ram), .store(m.g.p.store),
        .atomic_access(m.g.p.atomic_access), .atomic_op(m.g.instruction[31:27]),
        .address(m.address), .lanes, .data(write_data),
        .ready(memory_ready), .error(memory_error), .read_data, .drained,
        .fabric(cache_bus), .coherent
    );

    forge_divider #(.COMPACT(HART_ID != 0)) divider (
        .clk, .n_rst(core_n_rst), .prepare(divide_prepare), .request(divide_request),
        .kind(x.instruction[13:12]), .dividend(a), .divisor(b),
        .done(divide_done), .result(divide_result)
    );

    // Sample pending levels locally before prioritizing them. The synchronizers
    // can be far from the tile and the winner controls every side effect in M.
    logic [2:0] levels;
    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            levels <= '0;
        end
        else begin
            levels <= {external_irq, timer_irq, soft_irq};
        end
    end

    // SYSTEM instructions occupy M alone. Their commit controls can
    // bypass the branch comparison and the RAM response. A trap instead
    // writes its CSRs in the empty cycle following the redirect. This
    // captures even a transient interrupt level with its original PC.
    logic commit_csr;
    logic commit_return;
    logic enter_trap;
    word_t saved_fault_pc;
    word_t saved_cause;
    word_t saved_fault_value;
    assign commit_csr = m_valid && !interrupt && m.g.p.csr && !bad_csr && !fp_ordered;
    assign commit_return = m_valid && !interrupt && m.g.p.mret;

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            enter_trap <= 1'b0;
        end
        else begin
            enter_trap <= trap;
        end
    end

    always_ff @(posedge clk) begin
        saved_fault_pc <= fault_pc;
        saved_cause <= cause;
        saved_fault_value <= fault_value;
    end

    forge_csr #(.HART_ID(HART_ID)) csrs (
        .clk, .n_rst(core_n_rst), .soft_irq(levels[0]), .timer_irq(levels[1]), .external_irq(levels[2]),
        .fp_write((retire_primary && m.g.p.fp_write) || (retire_simple && m.g.s.fp)),
        .accrued, .frm, .fp_enabled,
        .count, .csr_commit(commit_csr), .reads(m.csr_read),
        .instruction(m.g.instruction), .a(m.a), .mret(commit_return),
        .trap(enter_trap), .fault_pc(saved_fault_pc), .cause(saved_cause),
        .value(saved_fault_value), .result(csr_result),
        .illegal(bad_csr), .mtvec, .mepc, .wake, .irq, .irq_cause, .masked
    );

    // With FS off the first FP instruction traps. The primary
    // slot carries the load in either instruction order.
    logic arithmetic_fault;
    assign arithmetic_fault = m.g.s.fp && m.g.swapped && fp_illegal;

    always_comb begin
        other_fault = 1'b1;
        cause = irq_cause;
        fault_value = '0;
        fault_pc = m.g.pc;
        if (interrupt) begin
            fault_pc = m.g.third_first ? m.g.third_pc : (m.g.swapped ? m.g.simple_pc : m.g.pc);
        end
        else if (m.g.fault) begin
            cause = INSTRUCTION_ACCESS_FAULT;
            fault_value = m.g.pc;
        end
        else if (m.g.p.illegal || fp_illegal || (m.g.p.csr && bad_csr)) begin
            cause = ILLEGAL_INSTRUCTION;
            if (arithmetic_fault) begin
                fault_pc = m.g.simple_pc;
                fault_value = m.g.simple_instruction;
            end
            else begin
                fault_value = m.g.instruction;
            end
        end
        else if (m.g.p.ebreak) begin
            cause = BREAKPOINT;
        end
        else if (m.g.p.ecall) begin
            cause = ENVIRONMENT_CALL;
        end
        else if (memory_op && m.misaligned) begin
            cause = m.g.p.store ? STORE_MISALIGNED : LOAD_MISALIGNED;
            fault_value = m.address;
        end
        else if (memory_op && (bad_address || memory_error)) begin
            cause = m.g.p.store ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;
            fault_value = m.address;
        end
        else begin
            // A transfer uses this cause only if it takes an unaligned
            // target. Its operands can still be arriving from the partner.
            cause = INSTRUCTION_MISALIGNED;
            fault_value = m.target;
            other_fault = 1'b0;
        end
    end

    // Evaluate memory backpressure in parallel with the FPR interlock.
    // The interlock alone holds M while a store awaits its source.
    logic memory_wait;
    logic serialize;
    assign memory_wait = memory_op && !bad_address && !fp_illegal && (retry_probe || !memory_ready);
    assign serialize = (m.g.p.divide && !divide_done) || (m.g.p.fence_op && !drained);
    assign advance = !fp_blocked && !(m_valid && !interrupt && (memory_wait || serialize));
    // Resolve both paths before the direction is known. Taken transfers
    // are single-cycle M operations. Only an interrupt or a misaligned
    // target can prevent their retirement.
    logic primary_first;
    logic on_target;
    logic wrong_fallthrough;
    logic trailing_miss;
    logic redirect_trailing;
    logic missed_target;
    logic missed_fallthrough;
    word_t if_taken;
    word_t if_fallthrough;
    logic redirect_taken;
    logic redirect_fallthrough;
    word_t restart_taken;
    word_t restart_fallthrough;
    logic trap_taken;
    logic trap_fallthrough;
    logic simple_taken;
    logic simple_fallthrough;

    assign primary_first = m.g.paired && !m.g.swapped;
    assign on_target = m.target == m.g.simple_pc;
    assign wrong_fallthrough = (primary_first && m.g.across_target) || replay_calculation;
    assign missed_target = primary_first ? (!on_target || m.sequential_miss) : m.target != m.g.predicted;
    assign missed_fallthrough = wrong_fallthrough || (!trailing_branch && m.sequential_miss) || annul_memory;
    assign if_taken = primary_first && on_target ? m.fallthrough : m.target;
    assign if_fallthrough = annul_memory || trailing_branch ? branch_successor :
        (wrong_fallthrough ? m.after_primary : m.fallthrough);

    // An annul flushes every younger use of the partner's result even
    // when the prediction beyond the group happened to be correct.
    assign trap_taken = interrupt || m.target[1];
    assign trap_fallthrough = other_fault;
    assign redirect_taken = m_valid && (trap_taken || missed_target);
    assign redirect_fallthrough = m_valid && advance && (trap_fallthrough || missed_fallthrough ||
        m.g.p.mret || m.g.p.fence_i || m.g.p.wfi);
    // A trailing branch excludes a transfer in the primary lane.
    // Its comparison can run in parallel with both primary choices.
    assign trailing_miss = trailing_taken ? m.trailing_missed_target : m.trailing_missed_next;
    assign redirect_trailing = m_valid && advance && trailing_branch && trailing_miss;
    assign redirect = (taken ? redirect_taken : redirect_fallthrough) || redirect_trailing;
    assign restart_taken = trap_taken ? mtvec : if_taken;
    assign restart_fallthrough = trap_fallthrough ? mtvec : (m.g.p.mret ? mepc : if_fallthrough);
    assign restart = taken ? restart_taken : restart_fallthrough;

    assign hit = !interrupt && available && window.first.fetch.pc == lookup_pc;
    // A surviving younger partner already executes the first word at
    // the target. In that case any restart is beyond this window.
    assign recover_taken = m.g.p.branch && hit && m_try_target && !m.target[1] && !(primary_first && on_target);
    // With a stale nonsequential target the branch can redirect without
    // changing direction. The saved alternative is then the wrong PC.
    assign recover_fallthrough = hit && ((m.g.p.branch && !m_try_target) ||
        ((annul_memory || (trailing_branch && !other_fault)) && m_try_target == branch_taken));
    assign recover = taken ? recover_taken : recover_fallthrough;
    assign fetch_restart = taken ? (recover_taken ? resume_pc : restart_taken) :
        (recover_fallthrough ? resume_pc : restart_fallthrough);

    // An older auxiliary instruction survives a synchronous fault of the
    // primary. A younger one must be at the resolved successor PC.
    assign simple_taken = m_valid && m.g.paired && !interrupt &&
        (m.g.swapped || (!m.target[1] && on_target));
    assign simple_fallthrough = m_valid && advance && m.g.paired && !interrupt && !arithmetic_fault &&
        (m.g.swapped || (!other_fault && !wrong_fallthrough));
    assign trap = m_valid && advance && (taken ? trap_taken : trap_fallthrough);
    assign retire_primary = m_valid && advance && !annul_memory && !(taken ? trap_taken : trap_fallthrough);
    assign retire_simple = taken ? simple_taken : simple_fallthrough;
    assign retire_third = retire_simple && m.g.triplet && (retire_primary || m.g.third_early);
    // T can retire without P only when both auxiliary instructions
    // precede a fault. Decode the count directly from the two commit
    // enables so the counter carry can start on the same edge.
    assign count[1] = retire_simple && (retire_primary || (m.g.triplet && m.g.third_early));
    assign count[0] = retire_simple ?
        (retire_primary ? m.g.triplet : !(m.g.triplet && m.g.third_early)) : retire_primary;
    assign terminal = retire_primary && m.g.p.wfi && masked && finish_on_wfi;

`ifdef SYNTHESIS
    assign finish_on_wfi = 1'b0;
`else
    initial begin
        finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    end
`endif

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            waiting <= 1'b0;
            halted <= 1'b0;
            sleeping <= 1'b0;
        end
        else begin
            waiting <= !advance;
            if (terminal) begin
                halted <= 1'b1;
            end
            if (wake) begin
                sleeping <= 1'b0;
            end
            else if (retire_primary && m.g.p.wfi) begin
                sleeping <= 1'b1;
            end
        end
    end

    // Four signed 17-bit products fit the DSP inputs. The low halves
    // always have a zero sign bit. MUL discards the upper 32 result bits.
    logic signed [16:0] a_high;
    logic signed [16:0] b_high;
    logic signed [16:0] a_low;
    logic signed [16:0] b_low;
    logic signed [33:0] high_high;
    logic signed [33:0] high_low;
    logic signed [33:0] low_high;
    logic signed [33:0] low_low;
    assign a_high = {a[31] && x.instruction[13:12] != 3, a[31:16]};
    assign b_high = {b[31] && x.instruction[13:12] == 1, b[31:16]};
    assign a_low = {1'b0, a[15:0]};
    assign b_low = {1'b0, b[15:0]};
    always_ff @(posedge clk) begin
        if (advance) begin
            high_high <= a_high * b_high;
            high_low <= a_high * b_low;
            low_high <= a_low * b_high;
            low_low <= a_low * b_low;
        end
    end
    assign product = {high_high[31:0], low_low[31:0]} +
        {{14{high_low[33]}}, high_low, 16'b0} + {{14{low_high[33]}}, low_high, 16'b0};

    // The same four byte groups support all three bit counts. For CTZ,
    // reverse the input so the first one is always at the high end.
    word_t scan;
    logic [3:0][3:0] populations;
    logic [3:0][3:0] prefixes;
    logic [5:0] leading_count;
    logic [5:0] population_count;
    logic [5:0] bit_count;
    for (genvar i = 0; i < 32; i++) begin : count_order
        assign scan[i] = x.p.op == OP_CTZ ? a[31-i] : a[i];
    end
    for (genvar i = 0; i < 4; i++) begin : byte_counts
        logic [7:0] octet;
        logic [3:0] prefix_length;
        assign octet = scan[8*i +: 8];
        always_comb begin
            prefix_length = 8;
            for (int bit_index = 0; bit_index < 8; bit_index++) begin
                if (octet[bit_index]) begin
                    prefix_length = 4'(7 - bit_index);
                end
            end
        end
        always_ff @(posedge clk) begin
            if (advance) begin
                populations[i] <= 4'($countones(a[8*i +: 8]));
                prefixes[i] <= prefix_length;
            end
        end
    end

    always_comb begin
        leading_count = 6'd32;
        for (int i = 0; i < 4; i++) begin
            if (!prefixes[i][3]) begin
                leading_count = {1'b0, 2'(3-i), prefixes[i][2:0]};
            end
        end
        population_count = (6'(populations[0]) + 6'(populations[1])) +
            (6'(populations[2]) + 6'(populations[3]));
        bit_count = m.g.p.op == OP_CPOP ? population_count : leading_count;
    end

    assign raw = m.address[2] ? read_data[63:32] : read_data[31:0];

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            l_rd <= '0;
            l_simple_rd <= '0;
            w_rd <= '0;
            w_simple_rd <= '0;
            l_third_rd <= '0;
            w_third_rd <= '0;
        end
        else begin
            l_rd <= retire_primary ? m.g.p.rd : '0;
            l_simple_rd <= retire_simple ? m.g.s.rd : '0;
            w_rd <= l_rd;
            l_third_rd <= WIDE && retire_third ? m.g.t.rd : '0;
            w_simple_rd <= l_simple_rd;
            w_third_rd <= l_third_rd;
        end
    end

    logic l_complete;
    logic w_complete;
    // Decode the port with the byte enables so RAM data only
    // crosses a one-hot reduction. Atomics, MMIO and ROM reads
    // use the registered response on the other port.
    (* keep = "true" *) load_selection_t probe_selection;
    assign direct_read = m.ram && !m.g.p.atomic_access;
    assign probe_selection = {$bits(load_selection_t){direct_read}} & selection;
    assign blocking_load = load_value(blocking_data, selection);
    assign registered_load = {32{!direct_read}} & blocking_load;
    assign aligned_load = load_value(probe_data, probe_selection) | registered_load;
    assign extended_response = extend_value(aligned_load, x_extension);

    logic result_load;
    logic result_alu;
    logic result_fp;
    logic result_low;
    assign result_load = m.g.p.load || m.g.p.atomic_access;
    assign result_alu = m.g.p.simple || m.g.p.jump;
    assign result_fp = m.g.p.fp && !memory_op;
    assign result_low = m.g.instruction[13:12] == 0;

    // Select by producer class in parallel. A simple lane using the
    // load's return data can be forwarded on this same edge.
    assign completing.simple = m.extend_load ?
        extend_value(aligned_load, m_extension) : executed.simple;
    assign completing.third = executed.third;
    assign completing.value = ({32{result_alu}} & executed.value) |
        ({32{result_load}} & aligned_load) | ({32{m.g.p.csr}} & csr_result) |
        ({32{m.g.p.mul && result_low}} & product[31:0]) |
        ({32{m.g.p.mul && !result_low}} & product[63:32]) |
        ({32{m.g.p.divide}} & divide_result) |
        ({32{result_fp}} & fp_early_result) |
        {26'b0, {6{m.g.p.count_bits}} & bit_count};

    always_ff @(posedge clk) begin
        l <= completing;
        w.simple <= l.simple;
        w.value <= l.value;
        w.third <= l.third;
        l_complete <= m_valid && advance;
        w_complete <= l_complete;
    end

    assign flushed = halted && drained && !cache_bus.instruction_read && !l_complete && !w_complete;

`ifdef SYNTHESIS
    assign report.retired = '0;
`else
    import datapath_report_pkg::*;

    // Keep the observer off the synthesis path. Tag M's decision, then
    // attach the returned memory bytes and final register values in W.
    typedef struct packed {
        retirement_t primary;
        retirement_t auxiliary;
        retirement_t third;
        logic swapped;
        logic third_early;
        logic third_first;
        logic atomic_access;
        logic [4:0] op;
        word_t source_data;
        logic [3:0] mask;
        logic doubleword;
        word_t upper;
        logic load;
        logic store;
    } metadata_t;
    metadata_t publication;
    metadata_t l_meta;
    metadata_t w_meta;
    word_t l_raw;
    word_t w_raw;

    function automatic logic valid_packet(input pair_t packet);
        return packet.second_pc == packet.fetch.pc + 32'd4 && packet.third_pc == packet.fetch.pc + 32'd8 &&
            packet.low == classify(packet.pair[31:0]) && packet.high == classify(packet.pair[63:32]) &&
            packet.tail == classify(packet.last) &&
            !packet.fault && packet.fetch.words != 0 && memory_map_pkg::is_reservable(packet.fetch.pc) &&
            !packet.low.branch && !packet.low.jump &&
            (packet.fetch.words < 2 || (memory_map_pkg::is_reservable(packet.second_pc) &&
                !packet.high.branch && !packet.high.jump)) &&
            (packet.fetch.words < 3 || (WIDE && memory_map_pkg::is_reservable(packet.third_pc) &&
                !packet.tail.branch && !packet.tail.jump)) &&
            packet.fetch.predicted == packet.fetch.pc + {28'b0, packet.fetch.words, 2'b0};
    endfunction

    // A stalled decode sees a stable packet. On the edge before a
    // fresh packet, remember which source the pipeline accepted.
    pair_t expected_pair;
    always_ff @(posedge clk) begin
        if (redirect) begin
            expected_pair <= recovered;
        end
        else if (consume) begin
            expected_pair <= recovering && have_next ? continuation : (pair_full ? held_pair : arriving);
        end
        if (core_n_rst && d_valid) begin
            assert (d === expected_pair);
        end
    end

    always_ff @(posedge clk) begin
        if (core_n_rst) begin
            if (m_valid && taken) begin
                assert (advance && other_fault == interrupt);
            end
            if (m_valid) begin
                assert (m.sequential_miss == (m.fallthrough != m.g.predicted));
            end
            assert (!enter_trap || !m_valid);
            assert (!group_full || parked);
            assert (!parked || r_valid);
            assert (count == 2'(retire_primary) + 2'(retire_simple) + 2'(retire_third));
            // A load waits for every earlier write to the same FPR.
            assert (!(l_fp_load && fp_writeback && l_fp_rd == fp_rd));
            if (fp_issue || (request && m.g.p.fp && m.g.p.store)) begin
                if (m.g.p.fp_a || m.g.s.fp_a) begin
                    assert (fp_a == fp_operand(fa));
                end
                if (m.g.p.fp_b || m.g.s.fp_b) begin
                    assert (fp_b == fp_operand(fb));
                end
                if (m.g.p.fp_c || m.g.s.fp_c) begin
                    assert (fp_c == fp_operand(fc));
                end
            end
            if (m_valid) begin
                assert (m.csr_read == decode_csr(m.g.instruction[31:20]));
            end
            assert (!(fp_accept && m.g.p.fp_write) || advance || m.g.s.fp);
            if (m_valid && m.g.s.fp) begin
                assert (m.g.p.fp && m.g.p.load && fd != m.g.instruction[11:7]);
                if (later_calculation) begin
                    assert (!m.g.triplet && !fp_started);
                    assert (retire_simple == fp_accept);
                    assert (!retire_simple || (retire_primary && m.ram && request && memory_ready));
                end
                assert (!retire_simple || fp_started || fp_accept);
                assert (!request || fp_started || later_calculation || (m.ram && fp_accept));
                assert (!fp_started || (!fp_accept && !interrupt && !fp_hazard));
            end
            if (m_valid && !fp_started) begin
                assert (fp_busy == {m.g.s.fp && pending(m.g.instruction[11:7]),
                    m.g.p.fp_write && pending(fd), (m.g.p.fp_c || m.g.s.fp_c) && pending(fc),
                    (m.g.p.fp_b || m.g.s.fp_b) && pending(fb), (m.g.p.fp_a || m.g.s.fp_a) && pending(fa)});
            end
            assert (commit_csr == (retire_primary && m.g.p.csr));
            assert (commit_return == (retire_primary && m.g.p.mret));
            assert (retire_jump == (retire_primary && m.g.p.jump));
            assert (train == ((retire_primary && (m.g.p.branch || m.g.p.jump)) ||
                (m_valid && !interrupt && !waiting && leading_branch) || (retire_third && m.g.t.branch) ||
                (retire_simple && !m.g.swapped && m.g.s.branch)));
            if (m_valid) begin
                assert (compare_a == (m.local_a ? executed.simple : m.a));
                assert (compare_b == (m.local_b ? executed.simple : m.b));
            end
            if (m_valid && (m.g.s.jump || m.g.t.jump)) begin
                assert (trailing_branch && trailing_taken);
                assert (m.g.s.jump ? m.g.s.rd == 0 && !m.g.s.indirect : m.g.t.rd == 0 && !m.g.t.indirect);
            end
            if (m_valid && trailing_branch) begin
                assert (trailing_left == (m.trailing_primary[0] ? executed.value :
                    (m.trailing_simple[0] ? executed.simple : m.trailing_a)));
                assert (trailing_right == (m.trailing_primary[1] ? executed.value :
                    (m.trailing_simple[1] ? executed.simple : m.trailing_b)));
                assert (!(leading_branch || m.g.p.branch || m.g.p.jump || annul_memory));
                assert (m.side_target[1:0] == 0);
                assert (trailing_miss == (branch_successor != m.g.predicted));
            end
            if (m_valid && leading_branch) begin
                assert (m.g.swapped && m.g.paired && m.side_target[1:0] == 0);
                assert (annul_memory == (branch_successor != m.g.pc));
                assert (!annul_memory || (!request && !retire_primary && !fp_accept && redirect));
            end
        end
        if (core_n_rst && recovering) begin
            assert (consume && !f_valid && !pair_full && d_valid && !saved_valid);
            assert (pc == (have_next ? continuation.fetch.predicted : d.fetch.predicted));
            assert (valid_packet(d));
            if (have_next) begin
                assert (d.fetch.predicted == continuation.fetch.pc);
                assert (valid_packet(continuation));
            end
        end
        if (core_n_rst && redirect && recover) begin
            assert (!trap && restart == lookup_pc && lookup_pc[1:0] == 0);
        end
        if (core_n_rst && dispatch && (saved_valid || d_valid)) begin
            assert (!prefix_valid || (saved_valid && prefix_slot.pc + 4 == saved.pc));
            assert (!early_prefix || swap_prefix);
            assert (!early_same || swap_same);
            assert (!early_cross || swap_cross);
            assert ($onehot(primary_slots));
            assert (together ? $onehot(simple_slots) : simple_slots == 0);
            assert (triplet ? $onehot(third_slots) : third_slots == 0);
            assert ((primary_slots & simple_slots) == 0);
            assert ((third_slots & (primary_slots | simple_slots)) == 0);
        end
        if (core_n_rst && r_valid && issue) begin
            // Every source needed in X has its own path. The response
            // adder accepts one late input and subtraction requires A.
            assert (!(forward_primary && forward_simple));
            if (forward_primary) begin
                assert ($onehot(blocked[1:0]));
                assert (r.p.op != OP_SUB || blocked[0]);
                assert (!chained || low_product || (x.p.load && x.instruction[14:12] == LW));
            end
            if (forward_simple) begin
                assert ($onehot(blocked[3:2]));
                assert (r.s.op != OP_SUB || blocked[2]);
            end
            if (|needs_primary) begin
                assert (word_base || forward_primary || bypass_extension_primary);
            end
            if (|needs_simple) begin
                assert (forward_simple || bypass_extension_simple);
            end
        end
        if (core_n_rst && x_valid && x.paired) begin
            assert (x.s.branch || x.s.fp || (x.s.simple && auxiliary_alu(x.s.op, x.s.use_imm)));
            if (x.s.fp) begin
                assert (HART_ID == 0 && x.s.fp_write && x.s.fp_a &&
                    x.s.rd == 0 && x.s.a == 0 && x.s.b == 0 && !x.s.illegal);
            end
            assert (!x.triplet || x.t.branch || (x.t.simple && tail_alu(x.t.op, x.t.use_imm)));
        end
        if (core_n_rst && x_valid && HART_ID != 0 && extend_alu) begin
            assert (mask_op(x.p));
        end
        if (core_n_rst && x_valid && !WIDE) begin
            assert (!x.triplet && x.t == '0);
        end
        if (core_n_rst && x_valid && x.triplet) begin
            assert (x.paired && (x.t.simple || x.t.branch) && !x.t.illegal);
            if (x.third_early) begin
                assert (x.swapped && x.s.simple && x.t.simple);
                assert (x.pc == x.third_pc + (x.third_first ? 8 : 4));
                assert (x.pc == x.simple_pc + (x.third_first ? 4 : 8));
                assert (x.t.rd == 0 || (x.t.rd != x.p.rd && x.t.rd != x.p.a && x.t.rd != x.p.b));
                assert (x.s.rd == 0 || x.s.rd != x.t.rd);
            end
            else begin
                assert (x.third_pc == (x.swapped ? x.pc : x.simple_pc) + 4);
            end
            if (!native_third) begin
                assert (mask_op(x.t) && !x.third_early);
                assert (x.t.rd == 0 || (x.t.rd != x.p.rd && x.t.rd != x.s.rd));
            end
            if ((x.t.branch || !native_third) && |(x_third_primary | x_third_simple)) begin
                assert (!(|x_third_primary) || x.p.simple);
                assert (!(|x_third_simple) || (x.s.simple && !extend_load));
            end
            else if (!x.third_early) begin
                assert (x.p.rd == 0 || (x.p.rd != x.t.a && x.p.rd != x.t.b && x.p.rd != x.t.rd));
                assert (x.s.rd == 0 || (x.s.rd != x.t.a && x.s.rd != x.t.b && x.s.rd != x.t.rd));
            end
        end
        if (core_n_rst && x_valid && x.swapped && (x.p.load || x.p.store) &&
                x.s.rd != 0 && x.s.rd == x.p.a) begin
            assert (address == simple_result + x.p.imm)
            else begin
                $fatal(1, "Indexed address %h, expected %h", address, simple_result + x.p.imm);
            end
        end
        if (core_n_rst && x_valid && (extend_previous_primary || extend_previous_simple)) begin
            assert (m_valid && m.g.p.load && !m.g.p.atomic_access);
            assert (!(extend_previous_primary && extend_previous_simple));
        end
        if (core_n_rst && x_valid) begin
            assert ($onehot0({native_primary, x.p.load, x.p.jump, extend_previous_primary,
                accumulate_primary, sum_primary, extend_alu, apply_logic}));
            assert ($onehot({native_simple, extend_previous_simple, accumulate_simple, extend_load}));
            assert (apply_logic || combined_value == '0);
            assert (transformed == '0 || primary_value == '0);
        end
        if (core_n_rst && x_valid && advance && !redirect) begin
            assert (!hold_probe);
        end
        if (core_n_rst && m_valid && !advance && (m.g.p.load || m.g.p.atomic_access)) begin
            assert (hold_probe);
        end
        if (core_n_rst && x_valid && subtract_response && (accumulate_primary || accumulate_simple)) begin
            assert (addend_port == (accumulate_primary ? 4'b0010 : 4'b1000));
        end
        if (core_n_rst && x_valid && add_response && response_op inside {OP_ADD, OP_SUB} &&
                (accumulate_primary || accumulate_simple)) begin
            assert (m_valid && m.g.p.load && m.g.instruction[14:12] inside {LW, LBU, LHU});
            assert (incoming_addend == aligned_load);
        end
        if (core_n_rst && request && memory_ready && !memory_error && result_load) begin
            assert (aligned_load == load_value(read_data, selection));
            assert (pointer == raw);
        end
        if (core_n_rst && x_valid && HART_ID != 0 && |forward_compare && advance && !redirect) begin
            assert (retire_primary && m.g.p.load && m.g.instruction[14:12] == LW);
            assert (pointer == aligned_load);
        end
        if (core_n_rst && x_valid && forwarded_base && advance && !redirect) begin
            assert (retire_primary && m.g.p.load && !m.g.p.atomic_access);
            assert (m.g.p.rd == x.p.a && x.p.a != 0);
            assert (address == completing.value + x.p.imm);
            assert (beat_changed == (probe_address != address));
        end
        if (core_n_rst && m_valid && retry_probe && memory_op) begin
            assert (!request && m.g.p.load && !m.g.p.atomic_access);
            assert (!advance || interrupt || bad_address || fp_illegal);
        end
        if (core_n_rst && m_valid) begin
            if (!later_calculation) begin
                assert (fp_arithmetic == (fp_access && (m.g.s.fp || !memory_op)));
            end
            assert (invalid_rounding == ((m.g.p.uses_rm || m.g.s.uses_rm) && rounding > 4));
        end
        if (core_n_rst && m_valid && m.g.p.rd != 0) begin
            assert ($onehot({result_alu, result_load, m.g.p.csr, m.g.p.mul,
                m.g.p.divide, result_fp, m.g.p.count_bits}));
        end
    end

    logic [63:0] sequence_number;
    word_t mask_value;
    word_t written;
    logic read_event;
    logic write_event;
    retirement_t pro;
    retirement_t aux;
    retirement_t third;

    always_comb begin
        publication = '0;
        publication.swapped = retire_simple && m.g.swapped;
        publication.third_early = retire_third && m.g.third_early;
        publication.third_first = retire_third && m.g.third_first;
        publication.primary.valid = retire_primary || trap;
        publication.primary.order = sequence_number + 64'(publication.swapped) + 64'(publication.third_early);
        publication.primary.pc = trap ? fault_pc : m.g.pc;
        publication.primary.instruction = interrupt ? '0 : m.g.instruction;
        if (!interrupt && arithmetic_fault) begin
            publication.primary.instruction = m.g.simple_instruction;
        end
        publication.primary.pc_after = retire_simple && !m.g.swapped ? m.g.simple_pc : restart;
        if (retire_third && m.g.swapped && !m.g.third_early) begin
            publication.primary.pc_after = m.g.third_pc;
        end
        publication.primary.trap = trap;
        publication.primary.cause = trap ? cause : '0;
        publication.primary.halt = terminal;
        if (retire_primary && memory_op) begin
            publication.primary.memory_completed = 1'b1;
            publication.primary.memory_address = m.address;
            publication.mask = m.address[2] ? lanes[7:4] : lanes[3:0];
            publication.load = m.g.p.load;
            publication.store = m.g.p.store;
            publication.atomic_access = m.g.p.atomic_access;
            publication.op = m.g.instruction[31:27];
            publication.source_data = write_data[31:0];
            publication.doubleword = &lanes;
            publication.upper = m.g.p.store ? write_data[63:32] : read_data[63:32];
        end
        publication.auxiliary.valid = retire_simple;
        publication.auxiliary.order = sequence_number + 64'(!publication.swapped || publication.third_first);
        publication.auxiliary.pc = m.g.simple_pc;
        publication.auxiliary.instruction = m.g.simple_instruction;
        publication.auxiliary.pc_after = m.g.s.branch ? branch_successor : m.g.simple_pc + 4;
        publication.third.valid = retire_third;
        publication.third.order = sequence_number + 64'd2;
        publication.third.pc = m.g.third_pc;
        publication.third.instruction = m.g.third_instruction;
        publication.third.pc_after = restart;
        if (publication.third_early) begin
            publication.third.order = sequence_number + 64'(!publication.third_first);
            publication.third.pc_after = m.g.third_pc + 4;
        end
    end

    always_ff @(posedge clk or negedge core_n_rst) begin
        if (!core_n_rst) begin
            sequence_number <= '0;
            l_meta <= '0;
            w_meta <= '0;
            l_raw <= '0;
            w_raw <= '0;
        end
        else begin
            sequence_number <= sequence_number + 64'(count) + 64'(trap);
            l_meta <= publication;
            w_meta <= l_meta;
            l_raw <= raw;
            w_raw <= l_raw;
        end
    end

    // The AMO response carries the prior word. Reconstruct the write
    // value using the operand and that response for the trace serializer.
    always_comb begin
        read_event = w_meta.load || (w_meta.atomic_access && w_meta.op != SC);
        write_event = w_meta.store && !(w_meta.atomic_access && w_meta.op == SC && w_raw != 0);
        written = w_meta.source_data;
        if (w_meta.atomic_access) begin
            case (w_meta.op)
                5'h00: begin // AMOADD
                    written = w_raw + w_meta.source_data;
                end

                5'h04: begin // AMOXOR
                    written = w_raw ^ w_meta.source_data;
                end

                5'h08: begin // AMOOR
                    written = w_raw | w_meta.source_data;
                end

                5'h0c: begin // AMOAND
                    written = w_raw & w_meta.source_data;
                end

                5'h10: begin // AMOMIN
                    written = $signed(w_raw) < $signed(w_meta.source_data) ? w_raw : w_meta.source_data;
                end

                5'h14: begin // AMOMAX
                    written = $signed(w_raw) > $signed(w_meta.source_data) ? w_raw : w_meta.source_data;
                end

                5'h18: begin // AMOMINU
                    written = w_raw < w_meta.source_data ? w_raw : w_meta.source_data;
                end

                5'h1c: begin // AMOMAXU
                    written = w_raw > w_meta.source_data ? w_raw : w_meta.source_data;
                end

                default: begin
                    written = w_meta.source_data;
                end
            endcase
        end
        for (int n = 0; n < 4; n++) begin
            mask_value[n*8 +: 8] = {8{w_meta.mask[n]}};
        end
    end

    always_comb begin
        pro = w_meta.primary;
        aux = w_meta.auxiliary;
        pro.rd = w_rd;
        pro.rd_write = w_rd != '0;
        pro.rd_value = pro.rd_write ? w.value : '0;
        if (read_event) begin
            pro.read_mask = w_meta.doubleword ? 8'hff : {4'b0, w_meta.mask};
            pro.read_value = {w_meta.doubleword ? w_meta.upper : 32'b0, w_raw & mask_value};
        end
        if (write_event) begin
            pro.write_mask = w_meta.doubleword ? 8'hff : {4'b0, w_meta.mask};
            pro.write_value = {w_meta.doubleword ? w_meta.upper : 32'b0, written & mask_value};
        end
        aux.rd = w_simple_rd;
        aux.rd_write = w_simple_rd != '0;
        aux.rd_value = aux.rd_write ? w.simple : '0;
        third = w_meta.third;
        third.rd = w_third_rd;
        third.rd_write = w_third_rd != '0;
        third.rd_value = third.rd_write ? w.third : '0;
        report.retired = '0;
        report.retired[0] = w_meta.swapped ? aux : pro;
        report.retired[1] = w_meta.swapped ? pro : aux;
        report.retired[2] = third;
        if (w_meta.third_early) begin
            report.retired[0] = w_meta.third_first ? third : aux;
            report.retired[1] = w_meta.third_first ? aux : third;
            report.retired[2] = pro;
        end
    end
`endif
endmodule
