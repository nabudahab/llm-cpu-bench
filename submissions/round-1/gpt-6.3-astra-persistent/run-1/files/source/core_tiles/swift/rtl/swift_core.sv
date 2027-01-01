`include "tile_selection.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "memory_map_pkg.vh"
`include "trap_causes_pkg.vh"

// Three-wide in-order RV32 pipeline. All stages and memory ports use clk.
// Asynchronous low n_rst discards the pipeline and restarts at RESET_PC.
// HART_ID identifies this hart to machine software. Interrupts are levels.
// Instruction fills borrow idle RAM read slots. Execute presents each
// data address one edge before use. Memory retires a group
// once and formats its loads. RAM stores can wait in a local buffer.
// Response completes high products. Writeback publishes up to three
// retirement records, oldest first.
module swift_core #(
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = 0
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    cache_fabric_if cache_bus,
    coherent_bus_if.cache coherent,
    datapath_report_if.producer report,
    output logic halted,
    output logic flushed
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;
    import trap_causes_pkg::*;
    import memory_bus_pkg::*;

    // The queue presents adjacent words. Leave an empty group before
    // SYSTEM for the retirement counter and one after it so the next
    // interrupt decision sees the resulting status and enables.
    logic [2:0] available;
    decoded_t head[3];
    logic [1:0] take;
    logic [2:0] issue;
    logic [2:0] deferred;
    logic [2:0] x_deferred;
    logic [2:0] m_deferred;
    logic enable;
    issued_t packet[3];
    feedback_t feedback;
    logic redirect;
    logic invalidate;
    logic restart;
    word_t destination;
    logic stopped;

    logic [2:0] x_valid;
    issued_t x[3];
    word_t a[3];
    word_t b[3];
    execution_t executed[3];
    regidx_t x_rd[3];
    regidx_t m_rd[3];
    regidx_t p_rd[3];
    result_t wb[3];

    logic [2:0] m_valid;
    decoded_t m[3];
    execution_t calculated[3];
    execution_t result[3];
    logic m_interrupt;
    word_t m_interrupt_cause;
    word_t system_operand;
    logic active;
    (* MAX_FANOUT = 96 *) logic advance;
    logic commit;
    logic dual;
    logic triple;
    logic keep_second;
    logic keep_third;
    logic correction;
    logic first_only;
    logic second_trap;
    word_t trap_pc;
    logic terminal;
    logic enter;
    logic [1:0] count;
    logic p_terminal;
    word_t p_value[3];
    word_t value[3];

    cache_fabric_if fetch_bus();
    logic ram_fill;
    logic fill_window;
    logic fill_response;
    logic sampled;
    word_t sampled_address;

    // The cache holds its request through completion. Addresses in
    // RAM select the private synchronous read port.
    // Only the blocking fabric can supply ROM or report a bus error.
    assign ram_fill = memory_map_pkg::is_reservable(fetch_bus.instruction_address);
    assign cache_bus.instruction_read = fetch_bus.instruction_read && !ram_fill;
    assign cache_bus.instruction_address = fetch_bus.instruction_address;
    assign fetch_bus.instruction_data = ram_fill ? coherent.parallel_reply.data : cache_bus.instruction_data;
    assign fetch_bus.instruction_error = !ram_fill && cache_bus.instruction_error;
    // A matching sample from the last idle slot can answer immediately.
    // A busy port delays completion until a fresh sample of this address.
    assign fill_response = sampled && sampled_address == fetch_bus.instruction_address;
    assign fetch_bus.instruction_wait = ram_fill ? !fill_response : cache_bus.instruction_wait;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sampled <= 1'b0;
        end
        else begin
            sampled <= fill_window;
        end
    end
    always_ff @(posedge clk) begin
        sampled_address <= fetch_bus.instruction_address;
    end

    swift_frontend #(.RESET_PC(RESET_PC)) frontend (
        .clk(clk), .n_rst(n_rst), .stop(stopped), .hold(!advance),
        .redirect(redirect), .invalidate(invalidate), .restart_pc(destination), .feedback(feedback),
        .take(take), .available(available), .head(head), .cache_bus(fetch_bus)
    );

    // Compute the candidates while the memory stage checks completion.
    // The same advance edge shifts the queue and accepts these candidates.
    assign enable = !redirect && !stopped &&
        !(x_valid[0] && (x[0].insn.system_op || head[0].system_op));
    swift_issue dispatch (
        .clk(clk), .n_rst(n_rst), .enable(enable), .available(available),
        .head(head), .x_rd(x_rd), .m_rd(m_rd), .p_rd(p_rd),
        .x_late({x[2].insn.late, x[1].insn.late, x[0].insn.late} | x_deferred),
        .x_mul_high(x[0].insn.mul_high),
        .m_mul_high(m[0].mul_high),
        .x_index({x[2].insn.index_add, x[1].insn.index_add, x[0].insn.index_add} & x_deferred), .wb(wb),
        .take(take), .issue(issue), .deferred(deferred), .packet(packet)
    );

    function automatic word_t bypass(input select_t select_source, input word_t saved);
        word_t data;
        data = saved & {32{select_source.saved}};
        for (int lane = 0; lane < 3; lane++) begin
            data |= result[lane].value & {32{select_source.memory[lane]}};
            data |= p_value[lane] & {32{select_source.response[lane]}};
            data |= wb[lane].value & {32{select_source.writeback[lane]}};
        end
        return data;
    endfunction

    // For a left shift by k the barrel rotates right by 31-k.
    // Selecting the next bit of its output supplies the remaining step.
    function automatic logic [4:0] rotation(input aluop_t op, input logic [4:0] distance);
        return op inside {OP_SLL, OP_ROL} ? ~distance : distance;
    endfunction

    for (genvar lane = 0; lane < 3; lane++) begin : execute
        logic [4:0] immediate_rotation;
        always_ff @(posedge clk) begin
            if (advance) begin
                immediate_rotation <= rotation(head[lane].op, head[lane].imm[4:0]);
            end
        end

        // Register the dependency tags with validity folded in. A
        // redirect disables issue and also kills the group leaving
        // execute. The older stages drain independently on a stall.
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                x_rd[lane] <= '0;
                m_rd[lane] <= '0;
            end
            else if (advance) begin
                x_rd[lane] <= issue[lane] ? head[lane].rd : '0;
                m_rd[lane] <= redirect || stopped ? '0 : x_rd[lane];
            end
        end

        assign a[lane] = bypass(x[lane].select_a, x[lane].a);
        assign b[lane] = bypass(x[lane].select_b, x[lane].b);

        swift_alu alu (
            .d(x[lane].insn), .source_a(a[lane]), .source_b(b[lane]),
            .rotation(immediate_rotation), .result(executed[lane])
        );

        // Response and writeback drain during a memory stall. Capture
        // their forwarded operands before the selected producers leave.
        always_ff @(posedge clk) begin
            if (advance) begin
                x[lane] <= packet[lane];
                m[lane] <= x[lane].insn;
                calculated[lane] <= executed[lane];
            end
            else begin
                x[lane].a <= a[lane];
                x[lane].b <= b[lane];
                x[lane].select_a <= '{saved: 1'b1, default: '0};
                x[lane].select_b <= '{saved: 1'b1, default: '0};
            end
        end
    end

    // A branch compares either a preceding response or the registered
    // result of an earlier execute lane in this group.
    logic [1:0] branch_lane;
    logic [2:0] branch_function;
    logic [5:0] branch_select_a;
    logic [5:0] branch_select_b;
    word_t saved_a;
    word_t saved_b;
    word_t compare_a;
    word_t compare_b;
    logic target_fault;
    logic branch_taken;
    assign branch_lane = {x_valid[2] && x[2].insn.branch, x_valid[1] && x[1].insn.branch};

    // Younger matching producers take priority. A producer already in
    // memory advances to response on this edge.
    function automatic logic [5:0] memory_source(input logic [1:0] lane, input regidx_t src);
        if (lane == 2 && src != 0 && src == x_rd[1]) begin
            return 6'b100000;
        end
        if (lane != 0 && src != 0 && src == x_rd[0]) begin
            return 6'b010000;
        end
        if (src != 0 && src == m_rd[2]) begin
            return 6'b001000;
        end
        if (src != 0 && src == m_rd[1]) begin
            return 6'b000100;
        end
        if (src != 0 && src == m_rd[0]) begin
            return 6'b000010;
        end
        return 6'b000001;
    endfunction

    function automatic word_t memory_operand(input logic [5:0] pick, input word_t saved);
        return ({32{pick[0]}} & saved) |
            ({32{pick[1]}} & p_value[0]) |
            ({32{pick[2]}} & p_value[1]) |
            ({32{pick[3]}} & p_value[2]) |
            ({32{pick[4]}} & calculated[0].value) |
            ({32{pick[5]}} & calculated[1].value);
    endfunction

    // The oldest deferred word owns the late ALU. A second
    // deferred word can only transform its result before response.
    logic [1:0] late_lane;
    logic [5:0] late_select_a;
    logic [5:0] late_select_b;
    word_t late_saved_a;
    word_t late_saved_b;
    word_t late_a;
    word_t late_b;
    logic [4:0] late_rotation;
    decoded_t late_insn;
    execution_t late_result;
    assign late_lane = x_deferred[0] ? 0 : (x_deferred[1] ? 1 : 2);

    always_ff @(posedge clk) begin
        if (advance) begin
            x_deferred <= deferred;
            m_deferred <= x_deferred;
            late_insn <= x[late_lane].insn;
            late_saved_a <= a[late_lane];
            late_saved_b <= b[late_lane];
            late_select_a <= memory_source(late_lane, x[late_lane].insn.rs1);
            late_select_b <= memory_source(late_lane, x[late_lane].insn.rs2);
        end
        else begin
            // A stall can drain the response that this ALU consumes.
            late_saved_a <= late_a;
            late_saved_b <= late_b;
            late_select_a <= 6'b000001;
            late_select_b <= 6'b000001;
        end
    end

    assign late_a = memory_operand(late_select_a, late_saved_a);
    assign late_b = memory_operand(late_select_b, late_saved_b);
    // The distance can use the same response or intra-group
    // forwarding as the input word, including through a stall.
    assign late_rotation = rotation(late_insn.op, late_b[4:0]);
    swift_alu late_alu (
        .d(late_insn), .source_a(late_a), .source_b(late_b),
        .rotation(late_rotation), .result(late_result)
    );

    always_ff @(posedge clk) begin
        if (advance) begin
            saved_a <= a[branch_lane];
            saved_b <= b[branch_lane];
            branch_select_a <= memory_source(branch_lane, x[branch_lane].insn.rs1);
            branch_select_b <= memory_source(branch_lane, x[branch_lane].insn.rs2);
            branch_function <= x[branch_lane].insn.fetch.instruction[14:12];
        end
        else begin
            // A waiting load can hold a trailing branch in memory.
            saved_a <= compare_a;
            saved_b <= compare_b;
            branch_select_a <= 6'b000001;
            branch_select_b <= 6'b000001;
        end
    end
    assign compare_a = memory_operand(branch_select_a, saved_a);
    assign compare_b = memory_operand(branch_select_b, saved_b);

    // Funct3 bit zero inverts EQ, LT or LTU.
    function automatic logic taken(input word_t left, input word_t right, input logic [2:0] fn);
        logic condition;
        case (fn[2:1])
            2'b10: begin
                condition = $signed(left) < $signed(right);
            end

            2'b11: begin
                condition = left < right;
            end

            default: begin
                condition = left == right;
            end
        endcase
        return condition ^ fn[0];
    endfunction
    assign branch_taken = taken(compare_a, compare_b, branch_function);

    // Issue puts every potentially misaligned transfer in lane 0 and
    // waits for both of its operands. The trap decision is then independent
    // of memory-stage forwarding for ordinary word-aligned branches.
    always_ff @(posedge clk) begin
        if (advance) begin
            target_fault <= (x[0].insn.jump && executed[0].target[1]) ||
                (x[0].insn.branch && x[0].insn.imm[1] &&
                    taken(a[0], b[0], x[0].insn.fetch.instruction[14:12]));
        end
    end

    for (genvar lane = 0; lane < 3; lane++) begin : resolve
        always_comb begin
            result[lane] = calculated[lane];
            if (m[lane].branch && branch_taken) begin
                result[lane].taken = 1'b1;
                result[lane].next_pc = calculated[lane].target;
            end
        end
    end

    logic interrupt;
    word_t interrupt_cause;
    logic wake;
    logic masked;
    logic sys_illegal;
    logic system_selected;
    logic system_commit;
    logic ecall;
    logic ebreak;
    logic mret;
    logic wfi;
    logic wait_for_irq;
    word_t mepc;
    word_t mtvec;
    word_t csr_value;
    word_t cause;
    word_t trap_value;
    logic finish_on_wfi;

`ifdef SYNTHESIS
    assign finish_on_wfi = 1'b0;
`else
    initial begin
        finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    end
`endif

    logic fp_enabled;
    logic [2:0] rounding_mode;
    logic [4:0] fp_flags;
    logic [4:0] retired_flags;
    logic arithmetic_start;
    logic double_precision;
    logic double_complete;
    logic [4:0] double_flags;
    logic [63:0] double_result;
    regidx_t double_rd;
    logic single_complete;
    logic [4:0] single_flags;
    logic [63:0] single_result;
    regidx_t single_rd;
    logic arithmetic_wait;
    logic p_arithmetic_write;
    logic [63:0] p_arithmetic_result;
    regidx_t p_arithmetic_rd;
    logic [63:0] fp_result;
    logic fp_request;
    logic fp_ready;
    logic fp_illegal;
    logic fp_fault;
    logic p_fp_write;
    regidx_t p_fp_rd;
    logic [63:0] p_fp_result;
    logic [63:0] fp_operand[3];
    regidx_t fp_index[3];

    swift_machine #(.HART_ID(HART_ID)) machine (
        .clk(clk), .n_rst(n_rst), .soft_irq(soft_irq), .timer_irq(timer_irq),
        .external_irq(external_irq), .instruction(m[0].fetch.instruction),
        .operand(system_operand), .count(count), .system_commit(system_commit),
        .fp_enabled(fp_enabled), .rounding_mode(rounding_mode), .fp_write(commit && m[0].fp_write),
        .flags(retired_flags),
        .enter(enter), .trap_pc(trap_pc), .trap_value(trap_value),
        .trap_cause(cause), .read_value(csr_value), .mtvec(mtvec), .mepc(mepc),
        .illegal(sys_illegal), .ecall(ecall), .ebreak(ebreak), .mret(mret), .wfi(wfi),
        .masked(masked), .wake(wake), .interrupt(interrupt), .interrupt_cause(interrupt_cause)
    );

    // The decision precedes all possible side effects. An interrupt which
    // arrives after a memory request starts waits for the next group.
    always_ff @(posedge clk) begin
        if (advance) begin
            m_interrupt <= interrupt;
            m_interrupt_cause <= interrupt_cause;
            system_operand <= a[0];
        end
    end

    logic x_second_memory;
    logic combined;
    logic next_second_memory;
    logic second_base;
    logic first_base;
    logic x_scale_index;
    word_t scaled_index;
    logic x_use_index;
    logic x_first_base;
    logic x_second_base;
    word_t x_offset;
    logic second_memory;
    logic speculative_read;
    logic replay_read;
    logic two_words;
    logic combined_beat;
    logic replay_pair;
    logic replay_second;
    logic [5:0] other_select;
    word_t other_source;
    word_t other_payload;
    word_t other_word;
    logic memory_load;
    logic memory_store;
    logic [5:0] store_select;
    word_t lookahead;
    word_t store_source;
    word_t store_payload;
    logic [2:0] function_code;
    logic [4:0] atomic_op;
    word_t address;
    logic bad_alignment;
    logic in_ram;
    logic memory_op;
    logic memory_candidate;
    logic memory_request;
    logic next_store;
    logic memory_ready;
    logic posted;
    logic wait_for_store;
    logic access_error;
    logic sc_failed;
    byte_mask_t lanes;
    beat_t write_data;
    beat_t read_data;
    logic division_request;
    logic division_ready;
    word_t division_result;
    word_t product_low;
    word_t product_high;
    logic admissible;
    logic memory_selected;
    logic fp_selected;
    logic arithmetic_selected;
    logic divide_selected;
    logic sleep_selected;
    logic next_writer;
    logic retained_writer;

    assign active = m_valid[0] && !redirect && !stopped;
    // Determine potential stalls on entry to memory. A preceding trap
    // or misprediction can still squash them with redirect. The bubble
    // after SYSTEM makes FS and the interrupt state current at this edge.
    assign admissible = !interrupt && !x[0].insn.fetch.fault && !x[0].insn.illegal &&
        (!x[0].insn.floating || fp_enabled);
    always_ff @(posedge clk) begin
        if (advance) begin
            memory_selected <= admissible && (x[0].insn.load || x[0].insn.store ||
                (x_second_memory && !x[0].insn.control));
            fp_fault <= x[0].insn.floating && (!fp_enabled || (x[0].insn.fp_compute && fp_illegal));
            fp_selected <= admissible && x[0].insn.fp_compute && !x[0].insn.pipelined;
            arithmetic_selected <= admissible && x[0].insn.pipelined && !fp_illegal;
            system_selected <= admissible && x[0].insn.system_op;
            divide_selected <= admissible && x[0].insn.div;
            sleep_selected <= admissible && x[0].insn.fetch.instruction == 32'h10500073; // wfi
        end
    end

    assign terminal = m[0].system_op && wfi && masked && finish_on_wfi;
    assign wait_for_irq = active && sleep_selected && !wake && !(masked && finish_on_wfi);
    assign division_request = active && divide_selected;
    // A predicted-path load uses only the side-effect-free RAM lookup.
    // On a correct prediction, retry an unaligned or non-RAM access as
    // the first instruction so faults and device requests occur in order.
    assign x_second_memory = x_valid[1] && x[1].insn.ordinary_memory && !x[0].insn.ordinary_memory;

    // Register a one-hot choice of address adders before execute.
    // An older write in this group overrides a matching result from
    // the preceding group. A constant displacement combines at issue.
    assign combined = head[0].rd != 0 && head[0].rd == head[1].rs1;
    assign next_second_memory = issue[1] && head[1].ordinary_memory && !head[0].ordinary_memory;
    assign second_base = next_second_memory && !combined;
    assign first_base = !second_base;
    always_ff @(posedge clk) begin
        if (advance) begin
            x_offset <= head[0].imm + (head[0].base_add ? head[1].imm : 32'b0);
            x_first_base <= first_base && !packet[0].use_index;
            x_second_base <= second_base && !packet[1].use_index;
            x_scale_index <= x[late_lane].insn.op == OP_SH2ADD;
            x_use_index <= (first_base && packet[0].use_index) || (second_base && packet[1].use_index);
        end
    end

    // The late adder can supply the entire address for a byte or
    // word index. Choose the scale while its operands are in execute.
    assign scaled_index = x_scale_index ? late_a << 2 : late_a;
    assign lookahead = ({32{x_first_base}} & (a[0] + x_offset)) |
        ({32{x_second_base}} & executed[1].address) |
        ({32{x_use_index}} & (scaled_index + late_b));

    always_ff @(posedge clk) begin
        if (advance) begin
            two_words <= x_valid[1] && x[0].insn.ordinary_memory && x[1].insn.ordinary_memory;
            other_select <= memory_source(2'd1, x[1].insn.rs2);
            other_source <= b[1];
            second_memory <= x_second_memory;
            address <= lookahead;
            function_code <= x_second_memory ? x[1].insn.fetch.instruction[14:12] :
                x[0].insn.fetch.instruction[14:12];
            memory_load <= x[0].insn.load || (x_second_memory && x[1].insn.load);
            memory_store <= x[0].insn.store || (x_second_memory && x[1].insn.store);
            store_source <= x_second_memory ? b[1] : b[0];
            store_select <= memory_source({1'b0, x_second_memory},
                x_second_memory ? x[1].insn.rs2 : x[0].insn.rs2);
        end
        else begin
            // Keep the first forwarded payload until a stalled store
            // completes, even as the response and writeback stages drain.
            store_source <= store_payload;
            store_select <= 6'b000001;
            other_source <= other_payload;
            other_select <= 6'b000001;
        end
    end
    assign store_payload = memory_operand(store_select, store_source);
    assign other_payload = memory_operand(other_select, other_source);
    assign atomic_op = m[0].fetch.instruction[31:27];

    swift_product multiplier (
        .clk(clk), .advance(advance), .a(a[0]), .b(b[0]),
        .operation(x[0].insn.fetch.instruction[13:12]),
        .low(product_low), .high(product_high)
    );
    swift_divide divider (
        .clk(clk), .n_rst(n_rst), .request(division_request), .operation(function_code[1:0]),
        .a(system_operand), .b(result[0].operand), .ready(division_ready), .result(division_result)
    );

    // A legal pipelined operation retires when it enters the arithmetic
    // unit. It cannot raise a synchronous trap. Its register and accrued
    // flags become available together, even during a memory stall or a
    // redirect. CSR accesses and WFI drain all pending results.

    // Slot zero returns on this edge. Slots three, four and six on
    // the next edge are the possible write times for a fresh operation.
    localparam int LAST = 6;
    logic [LAST:0] reserved;
    logic [LAST:0] delivery;
    regidx_t producer[LAST+1];
    logic [LAST:0] conflicts;
    logic [LAST:0] waiting;
    logic issuing_match;
    logic same_pipe;
    logic defer_store;
    logic early_valid;
    logic early_consumer;
    logic [31:0] early_value;
    logic p_early;
    logic [31:0] p_early_value;
    beat_t pending_payload;
    logic collision;
    word_t x_instruction;
    logic fused;
    logic read_second;
    assign x_instruction = x[0].insn.fetch.instruction;
    assign fp_index[0] = x_instruction[19:15];
    assign fp_index[1] = x_instruction[24:20];
    assign fp_index[2] = x_instruction[31:27];
    assign fused = !x_instruction[4];
    assign read_second = fused || fp_index[2] <= 5 || fp_index[2] == 20;

    // Include the destination so an older multiply and a younger load
    // cannot publish to the same register in reverse order.
    function automatic logic needs_result(input regidx_t index);
        logic write_match;
        logic match_one;
        logic match_two;
        logic match_three;
        write_match = x[0].insn.fp_write && index == x_instruction[11:7];
        match_one = x[0].insn.fp_compute && index == fp_index[0] &&
            (fused || !(fp_index[2] inside {5'd26, 5'd30}));
        match_two = (x[0].insn.store || (x[0].insn.fp_compute && read_second)) &&
            index == fp_index[1];
        match_three = x[0].insn.fp_compute && fused && index == fp_index[2];
        return x[0].insn.system_op || (x[0].insn.floating &&
            (write_match || match_one || match_two || match_three));
    endfunction

    // The pipelines share a write port. Single-precision addition
    // takes three cycles if slot 3 is free before this edge's shift.
    // Otherwise it can use the four-cycle product path. Double addition
    // skips two stages of the seven-cycle multiplication path.
    assign double_precision = m[0].fetch.instruction[25];
    always_comb begin
        delivery = '0;
        if (!double_precision) begin
            if (m[0].fetch.instruction[4] && !m[0].fetch.instruction[28] && !reserved[3]) begin
                delivery[2] = 1'b1;
            end
            else begin
                delivery[3] = 1'b1;
            end
        end
        else if (m[0].fetch.instruction[4] && !m[0].fetch.instruction[28]) begin
            delivery[4] = 1'b1;
        end
        else begin
            delivery[6] = 1'b1;
        end
    end
    assign collision = m[0].pipelined && |(delivery & (reserved >> 1));

    // A trap squashes its reader, so execute can compare the incoming
    // destination before the commit decision. Prior reservations shift
    // toward zero even while memory holds an unrelated instruction.
    assign issuing_match = m_valid[0] && m[0].pipelined && needs_result(m[0].fetch.instruction[11:7]);
    for (genvar slot = 0; slot <= LAST; slot++) begin : pending
        assign conflicts[slot] = reserved[slot] && needs_result(producer[slot]);
    end

    always_ff @(posedge clk) begin
        producer[LAST] <= m[0].fetch.instruction[11:7];
        for (int slot = 0; slot < LAST; slot++) begin
            // An older delivery owns this slot. Otherwise the index
            // matters only when a retiring operation reserves it.
            producer[slot] <= reserved[slot+1] ? producer[slot+1] : m[0].fetch.instruction[11:7];
        end
        if (advance) begin
            waiting <= (conflicts >> 1) | (issuing_match ? delivery : '0);
        end
        else begin
            waiting <= waiting >> 1;
        end
    end

    // On the completion edge the arithmetic unit can feed its own
    // input registers. A store can also post its address on this edge.
    // Its only floating source is the operand about to reach response.
    assign same_pipe = m[0].pipelined && (double_precision ? double_complete : single_complete);
    // A result with a short normalization can feed another binary32
    // operation or a store one cycle before completion. Only one
    // producer can bypass into a group, so two pending matches wait.
    assign early_consumer = early_valid && !waiting[0] &&
        ((m[0].pipelined && !double_precision) || (m[0].floating && m[0].store));
    assign defer_store = |waiting[1:0] && m[0].floating && m[0].store;
    assign arithmetic_wait = active && (|waiting[LAST:2] || (waiting[1] && !early_consumer) ||
        (waiting[0] && !same_pipe && !defer_store) || collision);
    // These groups exclude memory accesses and divide. Once admitted,
    // arithmetic waits only for operands and its write slot. SYSTEM
    // additionally drains posted stores and handles WFI and traps.
    assign arithmetic_start = active && arithmetic_selected && !arithmetic_wait;
    assign system_commit = active && system_selected && !(|waiting) && !posted &&
        !wait_for_irq && !sys_illegal && !ecall && !ebreak;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reserved <= '0;
            p_arithmetic_write <= 1'b0;
        end
        else begin
            reserved <= (reserved >> 1) | (arithmetic_start ? delivery : '0);
            p_arithmetic_write <= single_complete || double_complete;
        end
    end
    always_ff @(posedge clk) begin
        p_arithmetic_rd <= double_complete ? double_rd : single_rd;
        p_arithmetic_result <= double_complete ? double_result : single_result;
        p_early <= waiting[1];
        p_early_value <= early_value;
    end
    assign pending_payload = p_early ? {32'hffff_ffff, p_early_value} : p_arithmetic_result;
    assign retired_flags = (single_complete ? single_flags : 5'b0) |
        (double_complete ? double_flags : 5'b0) |
        (fp_request && fp_ready && !fp_fault ? fp_flags : 5'b0);

    swift_single arithmetic (
        .clk(clk), .n_rst(n_rst), .start(arithmetic_start && !double_precision),
        .short_add(delivery[2]), .forward_result(waiting[0]), .forward_early(waiting[1]),
        .early_valid(early_valid), .early_value(early_value),
        .instruction(m[0].fetch.instruction), .dynamic_mode(rounding_mode),
        .f1(fp_operand[0]), .f2(fp_operand[1]), .f3(fp_operand[2]),
        .complete(single_complete), .destination(single_rd), .result(single_result), .flags(single_flags)
    );
    swift_double arithmetic_double (
        .clk(clk), .n_rst(n_rst), .start(arithmetic_start && double_precision),
        .forward_result(waiting[0]),
        .instruction(m[0].fetch.instruction), .dynamic_mode(rounding_mode),
        .f1(fp_operand[0]), .f2(fp_operand[1]), .f3(fp_operand[2]),
        .complete(double_complete), .destination(double_rd), .result(double_result), .flags(double_flags)
    );

    // The two response ports write separate banks. The last completing
    // writer owns the register. The early path can start a write to
    // the same register since its delivery is strictly later. A load
    // or serial operation waits through the last matching completion.
    (* ram_style = "distributed" *) logic [63:0] fp_bank[32];
    (* ram_style = "distributed" *) logic [63:0] arithmetic_bank[32];
    logic [31:0] fp_initialized;
    logic [31:0] arithmetic_owner;
    function automatic logic [63:0] fp_read(input regidx_t index);
        // Unwritten floating registers read as boxed NaNs, matching Spike.
        if (!fp_initialized[index]) begin
            return '1;
        end
        if (arithmetic_owner[index]) begin
            return arithmetic_bank[index];
        end
        return fp_bank[index];
    endfunction

    // Bypass at the execute read edge and again in memory. The second
    // bypass must stay live while the reader waits for other sources.
    for (genvar port = 0; port < 3; port++) begin : floating_sources
        logic [63:0] saved;
        regidx_t index;
        logic match;
        logic forward;
        logic late_forward;
        regidx_t reader;
        assign forward = match && p_fp_write;
        // Match the returning arithmetic result before its bypass edge.
        // A held operand continues to listen for each later completion.
        assign reader = advance ? fp_index[port] : index;
        always_ff @(posedge clk) begin
            late_forward <= (single_complete && single_rd == reader) ||
                (double_complete && double_rd == reader);
        end
        always_comb begin
            fp_operand[port] = saved;
            if (forward) begin
                fp_operand[port] = p_fp_result;
            end
            if (late_forward) begin
                fp_operand[port] = p_arithmetic_result;
            end
        end

        always_ff @(posedge clk) begin
            if (advance) begin
                index <= fp_index[port];
                match <= m[0].fetch.instruction[11:7] == fp_index[port];
                saved <= fp_read(fp_index[port]);
                if (p_fp_write && p_fp_rd == fp_index[port]) begin
                    saved <= p_fp_result;
                end
                if (p_arithmetic_write && p_arithmetic_rd == fp_index[port]) begin
                    saved <= p_arithmetic_result;
                end
            end
            else if (forward || late_forward) begin
                saved <= fp_operand[port];
            end
        end
    end

    // Serial operations read their sources only after all matching
    // reservations complete. The arithmetic bypass feeds its own unit.
    assign fp_request = active && fp_selected && !(|waiting);
    swift_fp floating_point (
        .clk(clk), .n_rst(n_rst), .request(fp_request), .candidate(x_instruction),
        .instruction(m[0].fetch.instruction), .dynamic_mode(rounding_mode),
        .integer_source(system_operand), .f1(fp_operand[0]), .f2(fp_operand[1]),
        .illegal(fp_illegal), .ready(fp_ready), .result(fp_result), .flags(fp_flags)
    );

    // The two signed displacements differ only at bit 2. If the
    // first effective address preserves that bit, toggling it gives
    // the second address within this same beat. Otherwise issue only
    // the first word and restart at the second PC. The same rule
    // serializes device accesses, including reads with side effects.
    assign combined_beat = two_words && in_ram && address[2] == m[0].imm[2];
    assign replay_pair = two_words && !combined_beat;
    assign replay_second = replay_read || replay_pair;
    assign other_word = address[2] ? read_data[31:0] : read_data[63:32];

    // Byte strobes select a subword of a 64-bit beat. Replication keeps
    // store data independent of the high address bits.
    // Misaligned and non-RAM atomic operations fault
    // before asserting either port.
    assign speculative_read = second_memory && m[0].control;
    assign replay_read = speculative_read && (!in_ram || bad_alignment);
    assign memory_op = memory_load || memory_store;
    assign in_ram = memory_map_pkg::is_reservable(address);
    // Arbitrate before the full address or fault is known. Only the
    // surviving request can use its slot. A held writer keeps contending.
    assign next_writer = (x_valid[0] && (x[0].insn.store || x[0].insn.atomic)) ||
        (x_valid[1] && x[1].insn.store);
    // A floating store can receive a grant before its data. On
    // the final wait cycle, contend for the cycle of the bypass.
    assign retained_writer = m_valid[0] && (memory_store || m[0].atomic) &&
        (!coherent.parallel_reply.grant || waiting[0]);
    assign next_store = next_writer || retained_writer;
    assign memory_candidate = active && memory_selected && !bad_alignment && (!m[0].atomic || in_ram);
    assign memory_request = memory_candidate && !arithmetic_wait;

    always_comb begin
        case (function_code[1:0])
            2'b00: begin
                bad_alignment = 1'b0;
                lanes = 8'h01 << address[2:0];
                write_data = {8{store_payload[7:0]}};
            end

            2'b01: begin
                bad_alignment = address[0];
                lanes = 8'h03 << {address[2:1], 1'b0};
                write_data = {4{store_payload[15:0]}};
            end

            2'b11: begin // FLD and FSD span the entire fabric beat.
                bad_alignment = |address[2:0];
                lanes = 8'hff;
                write_data = fp_operand[1];
            end

            default: begin
                bad_alignment = |address[1:0];
                lanes = address[2] ? 8'hf0 : 8'h0f;
                write_data = {2{m[0].floating ? fp_operand[1][31:0] : store_payload}};
                if (combined_beat) begin
                    lanes = 8'hff;
                    write_data = address[2] ? {store_payload, other_payload} : {other_payload, store_payload};
                end
            end
        endcase
    end

    // A speculative load paired with a branch bypasses memory_request.
    // Apply the buffer interlock to that load too. An independent RAM
    // read can complete on the store's grant. SYSTEM and FENCE.I drain
    // the buffer before proceeding.
    assign wait_for_store = active && posted &&
        ((memory_load && !memory_ready) || m[0].system_op || m[0].fence_i);

    // A load may also wait to overwrite a pending floating destination.
    // Resample the held address to see every intervening store.
    word_t next_read;
    logic repeat_read;
    logic atomic_wait;
    // A grant that drains an older store cannot also finish an atomic
    // operation. Keep sampling its beat until its own grant, when the
    // next instruction can send a different address.
    assign atomic_wait = m_valid[0] && m[0].atomic && (posted || !coherent.parallel_reply.grant);
    assign repeat_read = arithmetic_wait || wait_for_store || atomic_wait;
    // Data has priority, including speculative reads and retries.
    // A cache miss eventually drains the finite issue queue.
    assign fill_window = !(x_valid[0] && (x[0].insn.load || x[0].insn.store)) &&
        !x_second_memory && !(m_valid[0] && (memory_load || m[0].atomic));
    assign next_read = ({32{fill_window}} & fetch_bus.instruction_address) |
        ({32{!fill_window && repeat_read}} & address) |
        ({32{!fill_window && !repeat_read}} & lookahead);

    `PRISM_DCACHE_MODULE data_port (
        .clk(clk), .n_rst(n_rst), .lookahead_address(next_read),
        .next_store(next_store), .valid(memory_request), .in_ram(in_ram),
        .store(memory_store), .atomic(m[0].atomic), .operation(atomic_op),
        .address(address), .write_data(write_data), .lanes(lanes), .ready(memory_ready),
        .defer_data(defer_store), .response_data(pending_payload),
        .posted(posted), .fault(access_error), .sc_failed(sc_failed), .read_data(read_data),
        .cache_bus(cache_bus), .coherent(coherent)
    );

    // An interrupt precedes the group. A synchronous lane 1 fault
    // retires the older integer instruction and traps at the access itself.
    logic exception;
    always_comb begin
        exception = 1'b1;
        cause = ILLEGAL_INSTRUCTION;
        trap_value = m[0].fetch.instruction;
        if (m_interrupt) begin
            cause = m_interrupt_cause;
            trap_value = '0;
        end
        else if (m[0].fetch.fault) begin
            cause = INSTRUCTION_ACCESS_FAULT;
            trap_value = m[0].fetch.pc;
        end
        else if (m[0].illegal || fp_fault || (m[0].system_op && sys_illegal)) begin
            cause = ILLEGAL_INSTRUCTION;
        end
        else if (m[0].system_op && (ecall || ebreak)) begin
            cause = ecall ? ENVIRONMENT_CALL : BREAKPOINT;
            trap_value = '0;
        end
        else if (target_fault) begin
            cause = INSTRUCTION_MISALIGNED;
            trap_value = result[0].target;
        end
        else if (memory_op && !speculative_read && bad_alignment) begin
            cause = memory_store ? STORE_MISALIGNED : LOAD_MISALIGNED;
            trap_value = address;
        end
        else if ((m[0].atomic && !in_ram) || access_error) begin
            cause = memory_store ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;
            trap_value = address;
        end
        else begin
            exception = 1'b0;
        end
    end

    // Test readiness in parallel with arithmetic_wait. That interlock
    // already prevents advance whenever it suppresses a candidate.
    assign advance = !(memory_candidate && !memory_ready) && !(division_request && !division_ready) &&
        !wait_for_irq && !arithmetic_wait && !wait_for_store && !(fp_request && !fp_ready);
    assign enter = active && advance && exception;
    assign commit = active && advance && !exception;
    // A wrong prediction or a replay cancels every younger result.
    // An exception on a second-slot access also kills the third slot.
    assign keep_second = m_valid[1] && !(m[0].control && correction) && !replay_second;
    assign keep_third = keep_second && m_valid[2] && !(m[1].control && correction);
    assign dual = commit && keep_second;
    assign triple = commit && keep_third;
    assign second_trap = enter && second_memory && !speculative_read && !m_interrupt;
    assign first_only = (commit && !keep_second) || second_trap;
    assign trap_pc = second_trap ? m[1].fetch.pc : m[0].fetch.pc;
    assign count = {dual, first_only || triple};

    // At most one word carries a prediction or changes the PC. A stale
    // taken prediction on an ordinary word redirects to its successor.
    decoded_t last;
    execution_t resolved;
    logic [1:0] resolve_lane;
    logic returning;
    logic taken_branch;
    logic taken_transfer;

    // Select the transfer or final ordinary word before the memory
    // edge. A stale taken prediction can occur on that final word.
    // The RAM address check can run in parallel with target matching.
    always_ff @(posedge clk) begin
        if (advance) begin
            if (x_valid[1] && !x[0].insn.control) begin
                resolve_lane <= x_valid[2] && !x[1].insn.control ? 2 : 1;
            end
            else begin
                resolve_lane <= 0;
            end
        end
    end
    assign last = m[resolve_lane];
    assign resolved = calculated[resolve_lane];
    assign taken_branch = last.branch && branch_taken;
    assign taken_transfer = resolved.taken || taken_branch;
    assign returning = m[0].system_op && mret;
    // Compare the target in parallel with the branch operands.
    logic target_matches;
    assign target_matches = last.fetch.predicted && resolved.target == last.fetch.target;
    assign correction = taken_transfer ? !target_matches : last.fetch.predicted;
    always_comb begin
        destination = resolved.next_pc;
        if (enter) begin
            destination = mtvec;
        end
        else if (returning) begin
            destination = mepc;
        end
        else if (replay_pair) begin
            // A split pair retires only its first access. Ignore
            // any prediction or transfer in the discarded suffix.
            destination = calculated[0].next_pc;
        end
        else if (taken_branch) begin
            destination = resolved.target;
        end
    end

    assign feedback.valid = commit && !replay_pair && (last.branch || last.jump || last.fetch.predicted);
    assign feedback.pc = last.fetch.pc;
    assign feedback.target = resolved.target;
    assign feedback.taken = taken_transfer;
    assign feedback.conditional = last.branch;
    assign feedback.prediction = last.fetch.prediction;
    assign feedback.call = last.jump && (last.rd inside {5'd1, 5'd5});
    assign feedback.ret = last.indirect && last.rd == 0 && (last.rs1 inside {5'd1, 5'd5});

    // Fetch captures the destination in parallel with the restart
    // decision. Redirect selects that PC and squashes the younger group
    // already in memory.
    // Invalidation also drains any outstanding fetch before refill.
    assign restart = enter || (commit && (correction || returning || m[0].fence_i || replay_second));
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            redirect <= 1'b0;
            invalidate <= 1'b0;
            x_valid <= '0;
            m_valid <= '0;
            stopped <= 1'b0;
        end
        else begin
            redirect <= restart;
            invalidate <= commit && m[0].fence_i;
            if (commit && terminal) begin
                stopped <= 1'b1;
            end
            if (redirect || stopped) begin
                x_valid <= '0;
                m_valid <= '0;
            end
            else if (advance) begin
                x_valid <= issue;
                m_valid <= x_valid;
            end
        end
    end

    // Zbc uses the parity of each column of partial products. Combine
    // four neighboring rows before the final reduction. The highest
    // possible degree is 62, so CLMULH has a zero MSB.
    function automatic logic [63:0] carryless(input word_t left, input word_t right);
        logic [63:0] groups[8];
        for (int i = 0; i < 8; i++) begin
            groups[i] = '0;
            for (int j = 0; j < 4; j++) begin
                groups[i] ^= {32'b0, left & {32{right[4*i+j]}}} << (4*i+j);
            end
        end
        return (groups[0] ^ groups[1] ^ groups[2] ^ groups[3]) ^
            (groups[4] ^ groups[5] ^ groups[6] ^ groups[7]);
    endfunction

    // One comparison can serve any lane. Signed and unsigned
    // ordering differ only when the signs differ.
    logic signed_pair;
    logic maximum;
    logic smaller;
    logic compare_pair;
    word_t selected_operand;
    word_t late_value;
    assign signed_pair = late_insn.op inside {OP_MIN, OP_MAX};
    assign maximum = late_insn.op inside {OP_MAX, OP_MAXU};
    assign compare_pair = signed_pair || late_insn.op inside {OP_MINU, OP_MAXU};
    assign smaller = (late_a < late_b) ^ (signed_pair && late_a[31] != late_b[31]);
    assign selected_operand = smaller != maximum ? late_a : late_b;
    assign late_value = compare_pair ? selected_operand : late_result.value;

    // A dependent immediate operation can draw from the same ALU
    // as its producer. Derive keep and toggle bits in execute. Only
    // the sign of an extension needs to cross byte lanes in memory.
    typedef struct packed {
        word_t keep;
        word_t toggle;
        logic sign_byte;
        logic sign_half;
    } mask_t;

    function automatic mask_t modifier(input decoded_t insn);
        mask_t mask;
        word_t single_bit;
        single_bit = 32'b1 << insn.imm[4:0];
        mask = '{keep: '1, default: '0};
        case (insn.op)
            OP_AND: begin
                mask.keep = insn.imm;
            end

            OP_OR: begin
                mask.keep = ~insn.imm;
                mask.toggle = insn.imm;
            end

            OP_XOR: begin
                mask.toggle = insn.imm;
            end

            OP_BCLR: begin
                mask.keep = ~single_bit;
            end

            OP_BSET: begin
                mask.keep = ~single_bit;
                mask.toggle = single_bit;
            end

            OP_BINV: begin
                mask.toggle = single_bit;
            end

            OP_SEXTB: begin
                mask.keep = 32'hff;
                mask.sign_byte = 1'b1;
            end

            OP_SEXTH, OP_ZEXTH: begin
                mask.keep = 32'hffff;
                mask.sign_half = insn.op == OP_SEXTH;
            end

            default: begin
            end
        endcase
        return mask;
    endfunction

    word_t late_output[1:2];
    for (genvar lane = 1; lane <= 2; lane++) begin : dependent
        mask_t mask;
        word_t fill;
        // An earlier deferred operation changes the input of this
        // slot from the ALU operands to the ALU result itself.
        always_ff @(posedge clk) begin
            if (advance) begin
                if (|x_deferred[lane-1:0]) begin
                    mask <= modifier(x[lane].insn);
                end
                else begin
                    mask <= '{keep: '1, default: '0};
                end
            end
        end
        assign fill = {{24{mask.sign_byte && late_value[7]}}, 8'b0} |
            {{16{mask.sign_half && late_value[15]}}, 16'b0};
        assign late_output[lane] = ((late_value & mask.keep) ^ mask.toggle) | fill;
    end

    logic [63:0] polynomial;
    logic [5:0] bit_count;
    word_t reduction;
    assign polynomial = carryless(system_operand, result[0].operand);
    always_comb begin
        case (m[0].op)
            OP_CLMUL: begin
                reduction = polynomial[31:0];
            end

            OP_CLMULH: begin
                reduction = polynomial[63:32];
            end

            OP_CLMULR: begin
                reduction = polynomial[62:31];
            end

            default: begin
                reduction = {26'b0, bit_count};
            end
        endcase
    end

    swift_count counter (
        .data(system_operand), .trailing(m[0].op == OP_CTZ),
        .population(m[0].op == OP_CPOP), .count(bit_count)
    );

    // Loads and low products forward from response. The high word
    // of a multiply waits for the final sum at writeback.
    logic p_mul_high;
    logic [7:0] load_byte;
    logic [15:0] load_half;
    word_t load_word;
    word_t loaded;
    logic extend_load;
    logic x_extend;
    logic extend_byte;
    logic sign_extend;
    word_t extended_load;

    // Issue allows a direct dependence on the first load only for
    // byte and halfword extensions. Format the second result from
    // the architectural load value, which may itself extend a byte.
    always_ff @(posedge clk) begin
        if (advance) begin
            extend_load <= x_extend;
            extend_byte <= x[1].insn.op inside {OP_SEXTB, OP_AND};
            sign_extend <= x[1].insn.op inside {OP_SEXTB, OP_SEXTH};
        end
    end
    assign extended_load = extend_byte ? {{24{sign_extend && loaded[7]}}, loaded[7:0]} :
        {{16{sign_extend && loaded[15]}}, loaded[15:0]};

    // A single-precision load boxes the selected word. Double precision
    // consumes all eight lanes, already aligned by the bus.
    always_ff @(posedge clk) begin
        p_fp_result <= fp_result;
        if (m[0].load) begin
            p_fp_result <= function_code[0] ? read_data : {32'hffff_ffff, load_word};
        end
        p_fp_rd <= m[0].fetch.instruction[11:7];
        if (p_fp_write) begin
            fp_bank[p_fp_rd] <= p_fp_result;
            arithmetic_owner[p_fp_rd] <= 1'b0;
        end
        if (p_arithmetic_write) begin
            arithmetic_bank[p_arithmetic_rd] <= p_arithmetic_result;
            arithmetic_owner[p_arithmetic_rd] <= 1'b1;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            p_fp_write <= 1'b0;
            fp_initialized <= '0;
        end
        else begin
            p_fp_write <= commit && m[0].fp_write && !m[0].pipelined;
            if (p_arithmetic_write) begin
                fp_initialized[p_arithmetic_rd] <= 1'b1;
            end
            if (p_fp_write) begin
                fp_initialized[p_fp_rd] <= 1'b1;
            end
        end
    end

    // A misaligned access traps before writeback. Select each natural
    // width independently so only the byte path needs all three low bits.
    assign load_byte = read_data[8*address[2:0] +: 8];
    assign load_half = read_data[16*address[2:1] +: 16];
    assign load_word = address[2] ? read_data[63:32] : read_data[31:0];
    always_comb begin
        case (function_code)
            LB, LBU: begin
                loaded = {{24{load_byte[7] && function_code == LB}}, load_byte};
            end

            LH, LHU: begin
                loaded = {{16{load_half[15] && function_code == LH}}, load_half};
            end

            default: begin
                loaded = load_word;
            end
        endcase
        value[0] = p_mul_high ? product_high : p_value[0];
        value[1] = p_value[1];
        value[2] = p_value[2];
    end

    // The ordinary first-lane result and each long operation have
    // disjoint enables. Register the former beside the decode bits so
    // the product, load and ALU can all reach response in parallel.
    logic early_alu;
    logic early_second;
    logic late_second;
    logic status_sc;
    assign x_extend = x_valid[1] && x[0].insn.load && x_rd[0] != 0 && x_rd[0] == x[1].insn.rs1;
    always_ff @(posedge clk) begin
        if (advance) begin
            early_alu <= !x[0].insn.late && !x_deferred[0];
            early_second <= !x[1].insn.load && !x_deferred[1];
            late_second <= x_deferred[1] && !x_extend;
            status_sc <= x[0].insn.atomic && x[0].insn.fetch.instruction[31:27] == SC;
        end
    end

    always_ff @(posedge clk) begin
        p_mul_high <= m[0].mul_high;
        p_value[2] <= m_deferred[2] ? late_output[2] : result[2].value;
        p_value[0] <= (result[0].value & {32{early_alu}}) |
            (late_value & {32{m_deferred[0]}}) |
            (loaded & {32{m[0].load}}) |
            (csr_value & {32{m[0].system_op}}) |
            (reduction & {32{m[0].reduction}}) |
            (fp_result[31:0] & {32{m[0].fp_compute}}) |
            (division_result & {32{m[0].div}}) |
            {31'b0, status_sc && sc_failed} |
            (product_low & {32{m[0].mul}});
        p_value[1] <= (result[1].value & {32{early_second}}) |
            (late_output[1] & {32{late_second}}) |
            (loaded & {32{second_memory && memory_load}}) |
            (other_word & {32{two_words && memory_load}}) |
            (extended_load & {32{extend_load}});
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            p_terminal <= 1'b0;
            halted <= 1'b0;
            for (int lane = 0; lane < 3; lane++) begin
                p_rd[lane] <= '0;
                wb[lane] <= '0;
            end
        end
        else begin
            p_terminal <= commit && terminal;
            if (p_terminal) begin
                halted <= 1'b1;
            end
            p_rd[0] <= commit || second_trap ? m[0].rd : '0;
            p_rd[1] <= dual ? m[1].rd : '0;
            p_rd[2] <= triple ? m[2].rd : '0;
            for (int lane = 0; lane < 3; lane++) begin
                wb[lane].rd <= p_rd[lane];
                wb[lane].value <= value[lane];
            end
        end
    end

    assign flushed = halted && !posted && !fetch_bus.instruction_read;

`ifdef SYNTHESIS
    assign report.retired = '0;
`else
    `include "swift_report.svh"
`endif
endmodule
