`include "core_uarch_pkg.vh"

// In-order three-wide issue with a bank per write port. Destination x0
// denotes an absent write at any pipeline stage. Issue and take apply
// only on a pipeline advance. Writeback and register file reads share
// the rising edge with explicit bypass. Asynchronous low n_rst masks
// all three banks.
module swift_issue (
    input logic clk,
    input logic n_rst,
    input logic enable,
    input logic [2:0] available,
    input core_uarch_pkg::decoded_t head[3],
    input riscv_pkg::regidx_t x_rd[3],
    input riscv_pkg::regidx_t m_rd[3],
    input riscv_pkg::regidx_t p_rd[3],
    input logic [2:0] x_late,
    input logic x_mul_high,
    input logic [2:0] x_index,
    input logic m_mul_high,
    input core_uarch_pkg::result_t wb[3],
    output logic [1:0] take,
    output logic [2:0] issue,
    output logic [2:0] deferred,
    output core_uarch_pkg::issued_t packet[3]
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    (* ram_style = "distributed" *) word_t bank_a[32];
    (* ram_style = "distributed" *) word_t bank_b[32];
    (* ram_style = "distributed" *) word_t bank_c[32];
    logic [2:0] owner[32]; // One hot, zero for x0 or an unwritten register.
    logic [2:0] blocked;
    logic [2:0] pending;
    logic linked;
    logic dependency;
    logic allow_second;
    logic allow_third;
    logic issue_first;
    logic issue_second;
    logic issue_third;
    logic pair;
    logic memory_pair;
    logic neighboring_words;
    logic upper_base[32];
    logic speculative_load;
    logic fold_base;
    logic extend_load;
    logic mask_second;
    logic mask_third;
    logic forward_store;
    logic forward_branch;
    logic third_link_first;
    logic third_link_second;
    logic third_link;
    logic third_collision;
    logic third_slot;

    always_ff @(posedge clk) begin
        bank_a[wb[0].rd] <= wb[0].value;
        bank_b[wb[1].rd] <= wb[1].value;
        bank_c[wb[2].rd] <= wb[2].value;
    end

    // A younger write wins even when all three lanes name the same
    // destination. The same priority applies to the read-edge bypass.
    assign owner[0] = 0;
    assign upper_base[0] = 0;
    for (genvar r = 1; r < 32; r++) begin : owners
        always_ff @(posedge clk or negedge n_rst) begin
            if (!n_rst) begin
                owner[r] <= 0;
                upper_base[r] <= 0;
            end
            else if (wb[2].rd == r) begin
                owner[r] <= 3'b100;
                upper_base[r] <= wb[2].value[2];
            end
            else if (wb[1].rd == r) begin
                owner[r] <= 3'b010;
                upper_base[r] <= wb[1].value[2];
            end
            else if (wb[0].rd == r) begin
                owner[r] <= 3'b001;
                upper_base[r] <= wb[0].value[2];
            end
        end
    end

    function automatic logic [2:0] youngest(input logic [2:0] writers);
        return {writers[2], writers[1] && !writers[2], writers[0] && !(|writers[2:1])};
    endfunction

    function automatic word_t read_register(input regidx_t src);
        logic [2:0] writes;
        logic [2:0] direct;
        logic [2:0] stored;
        for (int i = 0; i < 3; i++) begin
            writes[i] = src != 0 && src == wb[i].rd;
        end
        direct = youngest(writes);
        stored = owner[src] & {3{!(|writes)}};
        return (bank_a[src] & {32{stored[0]}}) | (bank_b[src] & {32{stored[1]}}) |
            (bank_c[src] & {32{stored[2]}}) | (wb[0].value & {32{direct[0]}}) |
            (wb[1].value & {32{direct[1]}}) | (wb[2].value & {32{direct[2]}});
    endfunction

    // Compare before the execute edge. The selected result advances one
    // stage on that same edge. The highest matching lane wins in each group.
    function automatic select_t bypass(input regidx_t src);
        select_t pick;
        logic [2:0] x;
        logic [2:0] m;
        logic [2:0] p;
        for (int lane = 0; lane < 3; lane++) begin
            x[lane] = src != 0 && src == x_rd[lane];
            m[lane] = src != 0 && src == m_rd[lane];
            p[lane] = src != 0 && src == p_rd[lane];
        end
        pick.memory = youngest(x);
        pick.response = youngest(m) & {3{!(|x)}};
        pick.writeback = youngest(p) & {3{!(|x) && !(|m)}};
        pick.saved = !(|x) && !(|m) && !(|p);
        return pick;
    endfunction

    function automatic logic uses_reg(input decoded_t d, input regidx_t rd);
        return rd != 0 && (rd == d.rs1 || rd == d.rs2);
    endfunction

    for (genvar lane = 0; lane < 3; lane++) begin : candidates
        // The memory-stage ALU and branch comparator consume a load
        // or low product directly from response. Only the high product
        // requires a wait until writeback.
        logic reads_first;
        logic reads_second;
        logic reads_third;
        logic base_first;
        logic base_second;
        logic base_third;
        logic base_pending;
        logic use_index;
        logic later;
        assign reads_first = uses_reg(head[lane], x_rd[0]);
        assign reads_second = uses_reg(head[lane], x_rd[1]);
        assign reads_third = uses_reg(head[lane], x_rd[2]);
        assign pending[lane] = (x_late[0] && reads_first) || (x_late[1] && reads_second) ||
            (x_late[2] && reads_third);
        // Stores can take their data in memory. A dependent address
        // needs a ready base or the preceding late adder's exact output.
        // The younger write wins if several slots name the same register.
        assign base_first = x_rd[0] != 0 && head[lane].rs1 == x_rd[0];
        assign base_second = x_rd[1] != 0 && head[lane].rs1 == x_rd[1];
        assign base_third = x_rd[2] != 0 && head[lane].rs1 == x_rd[2];
        assign base_pending = (base_first && x_late[0]) || (base_second && x_late[1]) ||
            (base_third && x_late[2]);
        // An ordinary memory instruction has a 12-bit displacement.
        assign use_index = head[lane].ordinary_memory && head[lane].imm[11:0] == 0 &&
            (base_third ? x_index[2] : (base_second ? x_index[1] : base_first && x_index[0]));
        // A halfword target can fault. Resolve that branch in execute
        // before the memory stage chooses the trap or a retirement.
        assign later = head[lane].simple || (head[lane].branch && !head[lane].imm[1]) ||
            use_index || (head[lane].ordinary_memory && head[lane].store && !base_pending);
        assign blocked[lane] = (pending[lane] && !later) ||
            (x_mul_high && reads_first) || (m_mul_high && uses_reg(head[lane], m_rd[0]));
        assign packet[lane].insn = head[lane];
        assign packet[lane].use_index = use_index;
        assign packet[lane].a = read_register(head[lane].rs1);
        // An immediate has rs2 = x0 and always selects the saved input.
        // Its value can take the register's place before forwarding.
        assign packet[lane].b = head[lane].immediate ? head[lane].imm : read_register(head[lane].rs2);
        assign packet[lane].select_a = bypass(head[lane].rs1);
        assign packet[lane].select_b = bypass(head[lane].rs2);
    end

    // A memory pair can combine constant offsets or take the
    // store payload from the older ALU.
    assign memory_pair = head[0].first && (head[0].simple || head[0].mul || head[0].reduction) &&
        head[1].ordinary_memory;
    assign fold_base = head[1].ordinary_memory && head[0].base_add;
    assign forward_store = head[0].simple && head[1].store && head[1].rs1 != head[0].rd;
    // The control transfer owns the prediction. Its companion must
    // have no independent prediction and no irrevocable side effects.
    assign speculative_load = head[1].ordinary_memory && head[1].load && !head[1].fetch.predicted;
    // Try two words of one beat, in either order. A bypass can
    // supersede the recorded base alignment. Memory checks the full
    // address before either combining the words or replaying lane 1.
    assign neighboring_words = head[0].first && head[0].ordinary_memory && head[1].ordinary_memory &&
        head[0].store == head[1].store && head[0].fetch.instruction[14:12] == LW &&
        head[1].fetch.instruction[14:12] == LW && head[0].rs1 == head[1].rs1 &&
        head[0].imm[11:3] == head[1].imm[11:3] && head[0].imm[2] != head[1].imm[2] &&
        head[0].imm[1:0] == 0 && head[1].imm[1:0] == 0 && !upper_base[head[0].rs1];
    assign pair = (head[0].first && head[1].second) || memory_pair || neighboring_words ||
        (head[0].control && (head[1].simple || speculative_load));
    assign forward_branch = head[0].simple && head[1].branch;
    // A load can supply two differently extended results from
    // the same beat. A late ALU can also supply two destinations
    // when the dependent word applies a mask to its output.
    assign extend_load = head[0].ordinary_memory && head[0].load && head[1].extend_source;
    assign linked = uses_reg(head[1], head[0].rd);
    assign deferred[0] = head[0].needs_late_alu || (head[0].simple && pending[0]);
    assign deferred[1] = head[1].needs_late_alu || (head[1].simple && (pending[1] || linked));
    assign mask_second = linked && head[0].simple && head[1].mask_source;
    assign dependency = (deferred[0] && (linked || deferred[1]) && !mask_second) ||
        (linked && !fold_base && !forward_store && !forward_branch && !extend_load &&
            !(head[0].simple && head[1].simple));
    assign issue_first = available[0] && enable && !blocked[0];
    assign allow_second = available[1] && pair && !blocked[1] && !dependency;
    assign issue_second = issue_first && allow_second;

    // The third slot accepts an ALU operation or the only control
    // transfer. A mask can follow either late ALU producer. Admit
    // just one mask per group and reject multiply written sources.
    // A load extension uses the formatter and cannot feed this path.
    assign third_link_first = uses_reg(head[2], head[0].rd);
    assign third_link_second = uses_reg(head[2], head[1].rd);
    assign third_link = third_link_first || third_link_second;
    assign deferred[2] = head[2].needs_late_alu || (head[2].simple && (pending[2] || third_link));
    assign mask_third = head[2].mask_source &&
        ((third_link_first && !third_link_second && head[0].simple && deferred[0] && !deferred[1]) ||
        (third_link_second && !third_link_first && head[1].simple && deferred[1] && !deferred[0] &&
            !(extend_load && linked)));
    assign third_collision = !mask_third && ((deferred[2] && (deferred[0] || deferred[1])) ||
        (third_link_first && (!head[0].simple || deferred[0])) ||
        (third_link_second && (!head[1].simple || deferred[1])));
    // A stale prediction in slot one also ends the group. Otherwise
    // execution could skip checking that prediction on retirement.
    assign third_slot = !(head[1].fetch.predicted && !head[1].control) &&
        (head[2].simple || (head[2].second && head[2].control && !head[0].control && !head[1].control));
    assign allow_third = available[2] && third_slot && !blocked[2] && !third_collision;
    assign issue_third = issue_second && allow_third;
    assign issue = {issue_third, issue_second, issue_first};
    // Compute both shift controls directly from the slot checks.
    // A nonempty group has odd size if the second slot fails or all pass.
    assign take = {issue_second, issue_first && (!allow_second || allow_third)};
endmodule
