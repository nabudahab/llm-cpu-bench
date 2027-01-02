`include "tile_selection.vh"
`include "core_uarch_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"
`include "memory_map_pkg.vh"
`include "trap_causes_pkg.vh"

// In-order RV32 tile, up to four issue lanes on clk and asynchronous low n_rst.
// HART_ID supplies mhartid. RESET_PC selects the first aligned fetch.
// IRQ inputs are synchronized levels. Instructions retire in program order.
// The primary lane in M and H handles memory, faults and machine state.
// If the second instruction faults, the first still retires.
// On a long operation hold the oldest packet, discard younger work
// and fetch its resolved successor. Issue resumes after completion.
// The Velocity bus serves both caches in this clock.
// halted marks the optional simulation stop, flushed its completed drain.
module core_tile #(
    parameter int CORE_ID = 0,
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = CORE_ID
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
    import core_uarch_pkg::*;
    import trap_causes_pkg::*;

    // Release locally one edge after the SoC leaf. The cache sweeps start
    // together, before the first request from this hart reaches the bus.
    (* MAX_FANOUT = 128 *) logic tile_n_rst;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            tile_n_rst <= 1'b0;
        end
        else begin
            tile_n_rst <= 1'b1;
        end
    end

    // Each stage has a primary valid bit and qualifiers for younger lanes.
    // R holds decoded words. X executes and redirects on a branch.
    // M probes the cache and resolves other transfers. H decides
    // retirement and W writes the register banks.
    logic [31:0] fp_pending;
    logic [31:0] fp_releasing;
    logic short_slot;
    logic retry_fp;
    logic [31:0] fp_in_use;
    logic x_arithmetic_fp;
    logic fp_conflict;
    logic [31:0] access_mask[6];
    logic [31:0] selected_mask[2];
    logic [31:0] x_access[2];
    logic fp_enabled;
    logic [2:0] frm;
    logic [2:0] m_rm;
    logic [2:0] fp_rm;
    logic fp_illegal;
    logic fp_valid;
    logic combine_math;
    logic math_first;
    logic store_result;
    logic load_after;
    logic retry_math;
    logic m_paired_math;
    logic h_paired_math;
    logic claim_second;
    logic fp_pair_ready;
    logic m_launch_math;
    logic [2:0] encoded_rm;
    logic fp_stall;
    logic [4:0] raised;
    logic [63:0] fp_store;
    logic fp_deferred;
    logic fp_completion;
    reg_id_t fp_completed_rd;
    logic [63:0] fp_completed_value;
    value_t fp_result;

    logic ordered;
    logic [3:0] store_room;
    logic [1:0] stores_in_flight;
    logic reserve_store;
    logic [31:0] upper_base; // alignment hint from the last committed register write
    logic m_cacheable;
    logic m_store_pair;
    logic h_store_pair;
    logic r_valid;
    logic r_second;
    logic r_pair;
    // Keep capacity for a four-word fetch behind a partial issue.
    localparam int LANES = HART_ID == 0 ? ISSUE_LANES : WORKER_LANES;
    localparam bit WIDE = LANES >= 3;
    localparam int SLOTS = WIDE ? 10 : 6;
    logic [SLOTS-1:0] occupied;
    logic [SLOTS-1:0] extended_valid;
    logic [SLOTS-1:0] packed_slots;
    decoded_t packet[SLOTS];
    decoded_t extended[SLOTS];
    decoded_t window[SLOTS+4];
    logic can_pair;
    logic can_triple;
    logic can_quad;
    localparam int PACKET_BITS = $bits(decoded_t);
    logic [3:0] group_size; // one-hot candidate for one to four lanes
    logic move_one;
    logic move_two;
    logic move_three;
    (* max_fanout = 64 *) logic skip_none;
    (* max_fanout = 64 *) logic skip_one;
    (* max_fanout = 64 *) logic skip_two;
    decoded_t r0;
    decoded_t r1;
    decoded_t r2;
    decoded_t r3;
    (* max_fanout = 64 *) logic skip_three;
    (* max_fanout = 64 *) logic skip_four;
    logic x_valid;
    logic x_pair;
    logic x_triple;
    logic x_quad;
    logic x_reverse; // lane 1 takes the primary port in M
    logic x_store_bypass;
    // Two ALU writes to one destination retire together. Preserve
    // both instructions through H but hide the older write on every
    // bypass path and suppress its register write.
    logic x_shadow;
    logic m_shadow;
    logic h_shadow;
    execute_t x0;
    execute_t x1;
    execute_t x2;
    execute_t x3;
    logic m_valid;
    logic m_pair;
    logic m_triple;
    logic m_quad;
    logic m_reverse;
    result_t m0;
    result_t m1;
    result_t m2;
    result_t m3;
    logic h_valid;
    logic h_pair;
    logic h_triple;
    logic h_quad;
    logic h_reverse;
    logic partial; // only the older instruction of a reversed packet retires
    result_t h0;
    result_t h1;
    result_t h2;
    result_t h3;
    reg_id_t w0_rd;
    reg_id_t w1_rd;
    reg_id_t w2_rd;
    reg_id_t w3_rd;
    value_t w0;
    value_t w1;
    value_t w2;
    value_t w3;

    logic issue;
    logic issue_pair;
    logic issue_triple;
    logic issue_quad;
    logic r_ready;
    logic annul_second;
    logic retry_second;
    logic dual_access;
    logic x_dual;
    logic m_dual;
    logic [63:0] m_speculative_fp;
    logic [63:0] h_speculative_fp;
    logic write_speculative_fp;
    logic early_verified;
    logic first_legal;
    logic retry_access;
    logic split_access;
    logic h_annul; // only the older instruction in the secondary lane survives
    logic correct;
    value_t correction;
    logic kill_execute;
    logic x_repair;
    logic x_direction;
    logic m_repaired;
    value_t alternate_pc;
    logic sleeping;
    logic waiting; // H has started an operation that cannot be interrupted
    logic hold;
    logic restart;
    logic redirect;
    value_t resume_pc;
    logic discard;
    logic retire;
    logic trap;
    logic invalidate;
    logic wake;
    logic masked;
    logic drained;
    logic stop_wfi;

    assign report.retired = '0;
    assign flushed = drained && !cache_bus.instruction_read;
`ifndef SYNTHESIS
    initial begin
        stop_wfi = $test$plusargs("FINISH_ON_WFI");
    end
`else
    assign stop_wfi = 1'b0;
`endif

    value_t fetch_pc;
    value_t next_fetch_pc;
    logic advance_pc;
    history_t history;
    logic need_probe;
    logic probe;
    logic cancel_fetch;
    history_t decode_history;
    value_t line_pc;
    cached_t [1:0] line;
    cached_t [1:0] extra;
    cached_t [1:0] refill;
    logic extra_valid;
    logic fetch_ready;
    logic fetch_valid;
    logic fetch_fault;
    logic predict;
    logic position;
    value_t prediction;
    logic predicted;
    logic predicted_position;
    value_t guess;
    logic decode_valid;
    value_t decode_pc;
    logic expand_group;
    logic wide;
    logic beyond;
    logic stop_at_third;
    logic split_first;
    logic first_transfers;
    logic extra_transfers;
    (* keep = "true" *) value_t sequential_pc;
    logic split_extra;
    logic omit_last;
    logic decode_fault;
    training_t train;
    training_t feedback;
    training_t earlier;
    training_t later;
    training_t earlier_record;
    training_t later_record;
    logic choose_earlier;
    logic update;
    logic resolve;
    logic execute_head;
    logic x_compare;
    logic x_test;
    logic operand_negative;
    logic operand_zero;
    logic test_taken;
    logic m_compare;
    logic h_compare;
    logic compare_valid;
    logic compare_taken;
    logic compare_miss;

    // A three-cycle prediction lets a consumer issue before the FPU
    // classifies its operands. A pending source or destination in X
    // means the operation took a longer path. Replay the whole packet
    // before any part of it reaches M. Stores can wait in the FIFO.
    assign retry_fp = WIDE && x_valid &&
        ((x0.d.fp && !x0.d.store && |(x_access[0] & fp_pending)) ||
        (x_pair && x1.d.fp && !x1.d.store && |(x_access[1] & fp_pending)));
    // An X correction clears only the front end. An older correction
    // or a replay drops X as well and takes precedence on the PC mux.
    assign kill_execute = correct || redirect || sleeping || retry_fp;
    assign discard = kill_execute || x_repair;
    velocity_predictor #(.USE_HISTORY(WIDE)) predictor (
        .clk(clk), .n_rst(tile_n_rst), .pc(fetch_pc), .predict(predict),
        .advance(advance_pc), .discard(discard || need_probe), .next_pc(next_fetch_pc), .history(history),
        .repair(x_repair && !kill_execute), .direction_taken(x_direction),
        .extend_group(expand_group), .beyond(beyond),
        .position(position), .target(prediction), .update(update), .train(train),
        .resolve(resolve), .resolved(feedback)
    );

    // Cache the immediate format and register qualifiers to avoid
    // duplicating instruction bits. Each hit expands two or four words.
    for (genvar i = 0; i < 2; i++) begin : fill_words
        velocity_decode decode (
            .insn(cache_bus.instruction_data[32*i +: 32]), .word(refill[i])
        );
    end

    `PRISM_ICACHE_MODULE #(.PAIR_BITS($bits(refill))) instruction_cache (
        .encoded(refill),
        .clk(clk), .n_rst(tile_n_rst), .probe(probe), .probe_pc(next_fetch_pc),
        .ready(fetch_ready), .discard(cancel_fetch), .invalidate(invalidate),
        .valid(fetch_valid), .fault(fetch_fault), .pc(line_pc), .line(line),
        // When R is full the X correction cancels the response.
        // The pending PC then starts its probe after the discard.
        .extra(extra), .extra_valid(extra_valid), .take(r_ready || kill_execute), .cache_bus(cache_bus)
    );

    // Predict and probe in parallel. On a correction, discard the old
    // response and start the corrected pair on the same edge if possible.
    // Preserve the target while a refill, invalidation or WFI delays it.
    assign probe = !sleeping && !invalidate;
    assign advance_pc = probe && fetch_ready;
    assign cancel_fetch = discard && !advance_pc;

    // Compute the fall-through PC in parallel with the tagged predictor.
    // A taken prediction overrides either split as well as a whole block.
    always_comb begin
        sequential_pc = {fetch_pc[31:3] + 1'b1, 3'b000};
        if (expand_group) begin
            sequential_pc = {fetch_pc[31:3] + 29'd2, 3'b000};
        end
        if (first_transfers) begin
            sequential_pc = {fetch_pc[31:3], 3'b100};
        end
        else if (extra_transfers) begin
            sequential_pc = {fetch_pc[31:3] + 1'b1, 3'b100};
        end
    end
    always_comb begin
        next_fetch_pc = predict ? prediction : sequential_pc;
        if (redirect) begin
            next_fetch_pc = resume_pc;
        end
        else if (correct) begin
            next_fetch_pc = correction;
        end
        else if (retry_fp) begin
            next_fetch_pc = x0.d.pc;
        end
        else if (x_repair && !sleeping) begin
            next_fetch_pc = alternate_pc;
        end
        else if (need_probe || sleeping) begin
            next_fetch_pc = fetch_pc;
        end
    end
    always_ff @(posedge clk or negedge tile_n_rst) begin
        if (!tile_n_rst) begin
            fetch_pc <= RESET_PC;
            need_probe <= 1'b1;
        end
        else if (advance_pc || redirect || correct || retry_fp || x_repair) begin
            fetch_pc <= next_fetch_pc;
            need_probe <= !advance_pc;
        end
    end

    // Consumption advances the predictor with the cache. While full,
    // keep the response in the cache until R can take the whole group.
    assign decode_valid = fetch_valid;
    assign decode_history = history;
    assign decode_pc = line_pc;
    assign wide = expand_group && !split_first && (!predict || beyond);
    assign stop_at_third = beyond && !position;
    assign decode_fault = fetch_fault;
    assign predicted = predict && !beyond;
    assign predicted_position = position;
    assign guess = prediction;

    decoded_t lower;
    decoded_t upper;
    decoded_t next_lower;
    decoded_t next_upper;
    logic [3:0] following_pair;
    assign following_pair = decode_pc[6:3] + 1'b1;
    assign lower = expand_word(line[0], {decode_pc[31:3], 3'b000}, decode_history,
        predicted && !predicted_position, guess, decode_fault);
    assign upper = expand_word(line[1], {decode_pc[31:3], 3'b100}, decode_history,
        predicted && predicted_position, guess, decode_fault);
    assign next_lower = expand_word(extra[0], {decode_pc[31:7], following_pair, 3'b000}, decode_history,
        stop_at_third, guess, decode_fault);
    assign next_upper = expand_word(extra[1], {decode_pc[31:7], following_pair, 3'b100}, decode_history,
        beyond && position, guess, decode_fault);

    // A second transfer in the same pair needs its own prediction.
    // After a not-taken first branch, fetch the second word alone.
    // A predicted target always controls the end of the group.
    assign first_transfers = !line_pc[2] && control_flow(lower) && control_flow(upper);
    assign extra_transfers = expand_group && control_flow(next_lower) && control_flow(next_upper);
    assign split_first = !predict && first_transfers;
    assign split_extra = !predict && extra_transfers;
    assign omit_last = stop_at_third || split_extra;

    logic [63:0] early_data;
    logic early_sampled;
    value_t x_address;
    logic [63:0] x_data;
    logic x_ready;
    logic m_sample; // early port available in R or X
    value_t early_word;
    value_t multiply_result;
    value_t count_result;
    // Cover retirement to grant, the two update stages and the
    // replica write. The final probe checks for longer arbitration stalls.
    localparam int RECENT = 4;
    logic [11:0] quick_row; // eight-byte rows, alias every 32 KiB
    logic [RECENT:0][11:0] hazard_row;
    logic [RECENT:0] hazard_valid;
    logic forwarded_safely;
    logic x_safe;
    logic product_available;
    reg_id_t product_rd;
    logic accumulate;
    logic x_accumulate;
    logic x_factor_left;
    value_t low_product;
    value_t addend;
    logic quick_available;
    logic sampled_load;
    logic early_load;
    logic h_early;
    logic recent_hit;
    logic [63:0] recent_data;
    logic recent_load;
    logic m_delayed;
    logic h_recent;
    value_t recent_word;
    logic x_requested; // R issued a speculative read
    logic x_quick; // the port accepted that read
    logic m_quick;
    logic x_reads;
    logic r_reads;
    logic available;
    logic r_reverse;
    logic [2:0] quick_kind;
    logic [2:0] quick_offset;
    value_t quick_result;
    value_t early_address;

    // Store tags delay likely conflicts. The main port checks all
    // address bits at H. Recording a held store multiple times can
    // delay a load but cannot make it observe stale bytes.
    always_ff @(posedge clk or negedge tile_n_rst) begin
        if (!tile_n_rst) begin
            hazard_valid <= '0;
        end
        else begin
            hazard_valid <= {hazard_valid[RECENT-1:1],
                h_valid && h0.d.store, m_valid && m0.d.store};
        end
    end
    always_ff @(posedge clk) begin
        hazard_row <= {hazard_row[RECENT-1:1], h0.address[14:3], m0.address[14:3]};
    end

    function automatic logic matches_store(input logic [11:0] row);
        logic [RECENT:0] conflict;
        for (int i = 0; i <= RECENT; i++) begin
            conflict[i] = hazard_valid[i] && hazard_row[i] == row;
        end
        return |conflict;
    endfunction

    always_ff @(posedge clk) begin
        forwarded_safely <= x_safe;
        quick_row <= early_address[14:3];
    end

    // The store in M has yet to enter the tag array.
    assign x_quick = x_requested && early_sampled;
    assign x_safe = x_quick && !matches_store(quick_row) &&
        !(m_valid && m0.d.store && m0.address[14:3] == quick_row);

    // Preserve a value already forwarded in X. A later sample has
    // no consumers yet, so prefer a recent update on the same row.
    // Both sources need the cache's byte and store checks in H.
    assign sampled_load = m0.d.memory && !m0.d.store && !m0.d.fp && m_sample;
    assign quick_available = sampled_load && m_quick && forwarded_safely;
    assign early_load = quick_available || (sampled_load && !m_quick && !recent_hit);
    assign early_word = m0.address[2] ? x_data[63:32] : x_data[31:0];

    // If the speculative port lost a race with a store, the multicast
    // can still supply the operand to a consumer issuing during M.
    assign recent_load = m0.d.memory && !m0.d.store && !m0.d.fp && !early_load && recent_hit;
    assign recent_word = m0.address[2] ? recent_data[63:32] : recent_data[31:0];

    // Either successful sample makes the load available. Bypass
    // source priority matters only when capturing its value in H.
    assign m_delayed = m0.d.fp_integer || (m0.d.memory &&
        (m0.d.store || m0.d.fp || ((!m_sample || (m_quick && !forwarded_safely)) && !recent_hit)));

    // Counts and products forward from H. Only an immediate hit keeps
    // load consumers in the pipeline. A miss refetches them while H waits.
    function automatic logic blocked(input decoded_t d, input logic consume_product);
        return (x_valid && late(x0.d) && !x_safe && !consume_product && depends(d, x0.d.rd)) ||
            (x_valid && x_reverse && (!x_safe || x_dual) && !consume_product && depends(d, x1.d.rd)) ||
            (m_valid && m_delayed && depends(d, m0.d.rd));
    endfunction
    decoded_t incoming[4];
    logic incoming_pair;
    logic incoming_three;
    logic incoming_four;
    assign incoming[0] = decode_pc[2] ? upper : lower;
    assign incoming[1] = decode_pc[2] ? next_lower : upper;
    assign incoming[2] = decode_pc[2] ? next_upper : next_lower;
    assign incoming[3] = next_upper;
    assign incoming_pair = (!decode_pc[2] && !lower.predicted && !split_first) || wide;
    // Count the words left after a start on the second word
    // and a possible end on the third.
    assign incoming_three = wide && (!decode_pc[2] || !omit_last);
    assign incoming_four = wide && !decode_pc[2] && !omit_last;

    // Register each FP access mask alongside the unshifted window.
    // Check adjacent entries for overlap before the shift selects the
    // pair so the FP register decoder stays off the issue path.
    logic [4:0] overlap;
    logic pair_overlap;
    for (genvar i = 0; i < 6; i++) begin : expand_ports
        always_ff @(posedge clk) begin
            access_mask[i] <= fp_access(extended[i]);
        end
        if (i < 5) begin : adjacent
            assign overlap[i] = |(access_mask[i] & access_mask[i+1]);
        end
    end
    assign pair_overlap = |(overlap & {skip_four, skip_three, skip_two, skip_one, skip_none});
    for (genvar i = 0; i < 2; i++) begin : active_ports
        assign selected_mask[i] = ({32{skip_none}} & access_mask[i]) |
            ({32{skip_one}} & access_mask[i+1]) |
            ({32{skip_two}} & access_mask[i+2]) |
            ({32{skip_three}} & access_mask[i+3]) |
            ({32{skip_four}} & access_mask[i+4]);
        always_ff @(posedge clk) begin
            x_access[i] <= selected_mask[i];
        end
    end

    // FP consumers bypass both write ports in H. A CSR instruction
    // waits one additional edge to observe all accrued exception flags.
    logic [31:0] first_claim;
    logic [31:0] second_claim;
    logic [31:0] x_fp_claim;
    logic [31:0] m_fp_claim;
    logic [31:0] h_fp_claim;
    // Capture the possible claims before selecting the issuing lanes.
    // Only the arithmetic claim can block the next FP operation.
    assign claim_second = !x0.d.arithmetic && (x_reverse || (x_pair && x1.d.arithmetic));
    assign x_fp_claim = claim_second ? second_claim : first_claim;
    assign x_arithmetic_fp = claim_second ? x1.d.arithmetic : x0.d.arithmetic;
    always_ff @(posedge clk) begin
        // A load can publish on the immediate port while the second
        // instruction claims the independent arithmetic destination.
        first_claim <= fp_writes(r0);
        second_claim <= fp_writes(r1);
        m_fp_claim <= x_arithmetic_fp ? x_fp_claim : 0;
        if (!hold) begin
            h_fp_claim <= m_fp_claim;
        end
    end
    logic fp_busy;
    assign fp_in_use = (fp_pending & ~fp_releasing) |
        ((x_valid && x_arithmetic_fp) ? x_fp_claim : 0) |
        (m_valid ? m_fp_claim : 0) |
        ((h_valid && !short_slot) ? h_fp_claim : 0);
    assign fp_busy = |fp_pending || (x_valid && |x_fp_claim) ||
        (m_valid && |m_fp_claim) || (h_valid && |h_fp_claim);
    // A store uses the destination tag of the sole outstanding producer
    // if its value is still in flight at retirement.
    assign fp_conflict = (!r0.store && |(selected_mask[0] & fp_in_use)) ||
        ((r0.csr || r0.wfi) && fp_busy);
    // Reserve one slot for each older store between issue and enqueue.
    // Squashes and writes that bypass the queue free their slots when
    // they leave these stages. Five slots sustain one store per cycle
    // with three stores in flight and a fourth at the fabric port.
    assign stores_in_flight = 2'(x_valid && (x0.d.store || (x_pair && x1.d.store))) +
        2'(m_valid && m0.d.store) + 2'(h_valid && h0.d.store);
    assign reserve_store = store_room[stores_in_flight];

    // A fence cannot see an empty queue until every preceding packet
    // has passed H. Keep the fence alone through that edge.
    assign issue = r_valid && !waiting && !blocked(r0, 1'b0) && !fp_conflict &&
        (!r0.store || reserve_store) &&
        !(r0.barrier && (!ordered || x_valid || m_valid || h_valid));
    // MUL's low word can feed a second-lane addition in parallel with
    // M. Exclude an intervening write to the product register. Leave
    // high-word multiplies and consumers of both operands on the H bypass.
    assign product_available = x_valid && (x_reverse ?
        (x1.d.multiply && x1.d.insn[13:12] == 0) : (x0.d.multiply && x0.d.insn[13:12] == 0));
    assign product_rd = x_reverse ? x1.d.rd : x0.d.rd;
    assign accumulate = WIDE && product_available && product_rd != r0.rd && depends(r1, product_rd) &&
        r1.rs1 != r1.rs2 && r1.op == ADD && !late(r1) &&
        (r1.insn[6:0] inside {riscv_pkg::RTYPE, riscv_pkg::ITYPE});

    // A load can feed a bitwise operation in its pair only with the R
    // port. A failed speculation reissues that operation after the load.
    assign can_pair = r_pair && !blocked(r1, accumulate) && (r1.store || !(|(selected_mask[1] & fp_in_use))) &&
        (!r1.store || reserve_store) && (!r0.memory || !depends(r1, r0.rd) || available);
    // The third lane can combine a simple transform with one producer.
    // When lane one already uses the chained or product result, only
    // lane zero has a result available for another transform in X.
    logic third_first;
    logic third_second;
    logic third_ready;
    logic byte_shift;
    assign byte_shift = r2.insn[6:0] == riscv_pkg::ITYPE && r2.insn[22:20] == 0 &&
        (r2.op inside {SLL, SRL, ROR});
    assign third_first = depends(r2, r0.rd);
    assign third_second = depends(r2, r1.rd);
    // A load that feeds lane two can replay all younger lanes.
    // Keep paired FP arithmetic out of that group so the FP operation
    // always commits exactly once with the load.
    assign third_ready = (!third_first && !third_second) ||
        (!dual_access && third_first && !third_second &&
        (foldable(r0, r2) || (byte_shift && !late(r0))) &&
        (!r0.memory || (available && !combine_math))) ||
        (!third_first && third_second && (foldable(r1, r2) || byte_shift) && !late(r1) &&
        !depends(r1, r0.rd) && !accumulate);

    // Defer a dependent branch to M when all producers can forward
    // by then. A load in the first slot either passes validation or
    // replays its consumers. In a double access it replays both slots.
    function automatic logic delay_branch(input decoded_t branch);
        logic need_first;
        logic need_second;
        logic load_ready;
        logic reversed_load;
        need_first = depends(branch, r0.rd);
        need_second = depends(branch, r1.rd);
        load_ready = r0.memory && !r0.store && !r0.lr && !r0.fp && available && !combine_math;
        // The primary port can also sample a second-slot load if
        // the preceding instruction leaves the address port free.
        reversed_load = !r0.memory && !r0.fp && r1.memory && !r1.store &&
            !r1.lr && !r1.fp && available;
        return branch.branch && (!need_first || !late(r0) || load_ready) &&
            (!need_second || !late(r1) || reversed_load);
    endfunction

    logic defer_third;
    logic defer_fourth;
    logic x_defer_third;
    logic x_defer_fourth;
    logic m_defer_third;
    logic m_defer_fourth;
    assign defer_third = (third_first || third_second) && delay_branch(r2);
    assign defer_fourth = (depends(r3, r0.rd) || depends(r3, r1.rd) || depends(r3, r2.rd)) &&
        delay_branch(r3);

    // Lanes two and three take ALU instructions and aligned transfers.
    // A deferred branch must end the packet. Its direction is still
    // unknown on the edge that admits the packet to M.
    assign can_triple = WIDE && occupied[2] && simple(r2) && !serial(r2) && !r2.barrier &&
        !blocked(r2, 1'b0) && (third_ready || defer_third) &&
        (r2.rd == 0 || (r2.rd != r0.rd && r2.rd != r1.rd)) && !compare_branch(r0, r1);
    // The last two lanes can form a second dependent ALU pair.
    // Only a standalone third instruction can supply that result in X.
    logic fourth_ready;
    assign fourth_ready = !depends(r3, r2.rd) || (!third_first && !third_second &&
        (chain_add(r2, r3) || foldable(r2, r3)));
    assign can_quad = LANES == 4 && occupied[3] && simple(r3) && !serial(r3) && !r3.barrier &&
        !blocked(r3, 1'b0) && !defer_third &&
        (defer_fourth || (!depends(r3, r0.rd) && !depends(r3, r1.rd) && fourth_ready)) &&
        (r3.rd == 0 || (r3.rd != r0.rd && r3.rd != r1.rd && r3.rd != r2.rd));
    assign issue_pair = issue && can_pair;
    assign issue_triple = issue_pair && can_triple;
    assign issue_quad = issue_triple && can_quad;

    // Decide decode capacity from registered occupancy. Issue consumes
    // up to four words independently of that decision. The valid
    // bits always form a contiguous prefix, even after a singleton fetch.
    assign r_valid = occupied[0];
    assign r_second = occupied[1];
    assign r0 = packet[0];
    assign r1 = packet[1];
    assign r2 = packet[2];
    assign r3 = packet[3];
    // An ordinary load can supply the address lane beside a fused
    // operation, add, subtract or multiply. These consume only FP sources.
    // Bit 4 of the FP opcode distinguishes OP-FP from fused operations.
    assign combine_math = WIDE && !serial(r0) && r0.memory && !r0.store && !r0.lr &&
        !serial(r1) && r1.arithmetic && !r1.fp_integer &&
        (!r1.insn[4] || r1.insn[31:27] <= 2) && !pair_overlap;

    // Arithmetic can share H with a following RAM load or a store
    // of the result. M checks the address and result schedule before
    // committing to the pair. Keep both write ports on distinct registers.
    assign store_result = r1.fp && r1.store && r0.insn[11:7] == r1.insn[24:20];
    assign load_after = r1.memory && !r1.store && !r1.lr && !pair_overlap;
    assign math_first = WIDE && !split_access && !serial(r0) && !serial(r1) &&
        r0.arithmetic && !r0.fp_integer && (!r0.insn[4] || r0.insn[31:27] <= 2) &&
        (store_result || load_after) && !r0.predicted && !r1.predicted;

    function automatic logic pair_load(input decoded_t d);
        return d.memory && !d.store && (WIDE || !d.fp);
    endfunction

    // R supplies the older load. The younger load or store owns the
    // primary port from M. A store can take its data from the load,
    // but its address must be independent. A failed validation cancels
    // the whole group before any access reaches H.
    assign dual_access = !split_access && available && pair_load(r0) &&
        (pair_load(r1) || r1.insn[6:0] == riscv_pkg::STYPE) &&
        (!WIDE || !pair_overlap) &&
        !r0.lr && !r1.lr && !r0.barrier && !r1.barrier &&
        !serial(r0) && !serial(r1) && !r0.predicted && !r1.predicted &&
        (r0.rd == 0 || (r0.rd != r1.rd && r0.rd != r1.rs1));
    assign r_pair = LANES >= 2 && r_second && (dual_access || combine_math ||
        math_first || pairable(r0, r1) ||
        (store_pair(r0, r1) && !upper_base[r0.rs1]));
    // Reserve the rest of the first pair before accepting the response.
    // If the next pair does not fit as well, probe that pair separately.
    // The starting PC and the queue occupancy are both registered.
    assign r_ready = !occupied[SLOTS-1] && (line_pc[2] || !occupied[SLOTS-2]);
    assign expand_group = WIDE && extra_valid && !(&line_pc[6:3]) && !occupied[SLOTS-3] &&
        (line_pc[2] || !occupied[SLOTS-4]);
    always_comb begin
        extended_valid = occupied;
        if (decode_valid && r_ready) begin
            if (incoming_four) begin
                extended_valid = {occupied[SLOTS-5:0], 4'hf};
            end
            else if (incoming_three) begin
                extended_valid = {occupied[SLOTS-4:0], 3'b111};
            end
            else if (incoming_pair) begin
                extended_valid = {occupied[SLOTS-3:0], 2'b11};
            end
            else begin
                extended_valid = {occupied[SLOTS-2:0], 1'b1};
            end
        end
        packed_slots = ({SLOTS{!issue}} & extended_valid) |
            ({SLOTS{move_one}} & (extended_valid >> 1)) |
            ({SLOTS{move_two}} & (extended_valid >> 2)) |
            ({SLOTS{move_three}} & (extended_valid >> 3)) |
            ({SLOTS{issue_quad}} & (extended_valid >> 4));
    end
    always_ff @(posedge clk or negedge tile_n_rst) begin
        if (!tile_n_rst) begin
            occupied <= '0;
        end
        else begin
            occupied <= discard ? '0 : packed_slots;
        end
    end

    // A fetch shares its 128-byte PC region and prediction across the
    // queue. The history index advances once per accepted response.
    // A full queue stops fetch, so the 32-entry table cannot wrap past
    // the oldest of at most SLOTS live responses.
    typedef struct packed {
        logic [31:7] region;
        value_t target;
    } fetch_record_t;
    (* ram_style = "distributed" *) logic [$bits(fetch_record_t)-1:0] records[1 << $bits(history_t)];
    always_ff @(posedge clk) begin
        if (decode_valid && r_ready) begin
            records[decode_history] <= {decode_pc[31:7], guess};
        end
    end

    // Store the window before shifting it. A registered count selects
    // the surviving words in parallel with issue. Only the issue
    // controls and the first two displacements need to shift on that
    // edge. This keeps the shift count off the RAM address path.

    // Prepare the shifted controls without waiting for the head's
    // interlocks. A stall selects the unshifted window on the next
    // cycle. Only issued words leave the queue.
    assign group_size[0] = !can_pair;
    assign group_size[1] = can_pair && !can_triple;
    assign group_size[2] = can_pair && can_triple && !can_quad;
    assign group_size[3] = can_pair && can_triple && can_quad;
    assign move_one = issue && group_size[0];
    assign move_two = issue && group_size[1];
    assign move_three = issue && group_size[2];
    always_ff @(posedge clk) begin
        skip_none <= !issue;
        skip_one <= move_one;
        skip_two <= move_two;
        skip_three <= move_three;
        skip_four <= issue_quad;
    end
    assign window[SLOTS] = '0;
    assign window[SLOTS+1] = '0;
    assign window[SLOTS+2] = '0;
    assign window[SLOTS+3] = '0;
    for (genvar i = 0; i < SLOTS; i++) begin : queue_slots
        // The first empty slot and the position in the incoming group
        // determine a single source per newly occupied slot.
        decoded_t shifted;
        always_comb begin
            extended[i] = '0;
            if (occupied[i]) begin
                extended[i] = packet[i];
            end
            for (int j = 0; j <= i && j < 4; j++) begin
                if (!occupied[i-j] && (i == j || occupied[i-j-1])) begin
                    extended[i] |= incoming[j];
                end
            end
        end
        always_ff @(posedge clk) begin
            window[i] <= extended[i];
        end
        assign shifted = ({PACKET_BITS{skip_none}} & window[i]) |
            ({PACKET_BITS{skip_one}} & window[i+1]) |
            ({PACKET_BITS{skip_two}} & window[i+2]) |
            ({PACKET_BITS{skip_three}} & window[i+3]) |
            ({PACKET_BITS{skip_four}} & window[i+4]);

        if (i < LANES) begin : head
            decoded_t candidate;
            decoded_t selected;
            fetch_record_t record;
            assign selected = skip_none ? window[i] : candidate;
            assign record = records[selected.history];
            always_ff @(posedge clk) begin
                candidate <= ({PACKET_BITS{group_size[0]}} & extended[i+1]) |
                    ({PACKET_BITS{group_size[1]}} & extended[i+2]) |
                    ({PACKET_BITS{group_size[2]}} & extended[i+3]) |
                    ({PACKET_BITS{group_size[3]}} & extended[i+4]);
            end
            always_comb begin
                packet[i] = selected;
                packet[i].pc = {record.region, shifted.pc[6:0]};
                packet[i].insn = shifted.insn;
                packet[i].guess = record.target;
                packet[i].reads_frs1 = shifted.reads_frs1;
                packet[i].reads_frs2 = shifted.reads_frs2;
                packet[i].reads_frs3 = shifted.reads_frs3;
                packet[i].writes_frd = shifted.writes_frd;
                packet[i].sc = shifted.sc;
                packet[i].amo = shifted.amo;
                packet[i].immediate = shifted.immediate;
                packet[i].use_pc = shifted.use_pc;
                if (i >= 2) begin
                    packet[i].imm = shifted.imm;
                    // Eligibility of a transfer depends on IALIGN.
                    packet[i].imm[1] = selected.imm[1];
                end
            end
`ifndef SYNTHESIS
            always @(posedge clk or negedge tile_n_rst) begin
                if (tile_n_rst && occupied[i]) begin
                    assert (selected == shifted);
                end
            end
`endif
        end
        else begin : tail
            assign packet[i] = shifted;
        end
    end

    // One LUTRAM bank per write port. The last writer of each nonzero
    // register selects the live copy. W bypasses same-edge reads in R.
    (* ram_style = "distributed" *) value_t regs0[32];
    (* ram_style = "distributed" *) value_t regs1[32];
    (* ram_style = "distributed" *) value_t regs2[32];
    (* ram_style = "distributed" *) value_t regs3[32];
    logic [31:0] last_third;
    logic [31:0] last_fourth;
    logic [31:0] owner;
    initial begin
        for (int i = 0; i < 32; i++) begin
            regs0[i] = '0;
            regs1[i] = '0;
            regs2[i] = '0;
            regs3[i] = '0;
        end
    end
    always_ff @(posedge clk) begin
        if (w0_rd != 0) begin
            regs0[w0_rd] <= w0;
        end
        if (w1_rd != 0) begin
            regs1[w1_rd] <= w1;
        end
        if (w2_rd != 0) begin
            regs2[w2_rd] <= w2;
        end
        if (w3_rd != 0) begin
            regs3[w3_rd] <= w3;
        end
    end
    always_ff @(posedge clk or negedge tile_n_rst) begin
        if (!tile_n_rst) begin
            owner <= '0;
            upper_base <= '0;
            last_third <= '0;
            last_fourth <= '0;
        end
        else begin
            if (w0_rd != 0) begin
                owner[w0_rd] <= 1'b0;
                last_third[w0_rd] <= 1'b0;
                last_fourth[w0_rd] <= 1'b0;
                upper_base[w0_rd] <= w0[2];
            end
            if (w1_rd != 0) begin
                owner[w1_rd] <= 1'b1;
                last_third[w1_rd] <= 1'b0;
                last_fourth[w1_rd] <= 1'b0;
                upper_base[w1_rd] <= w1[2];
            end
            if (w2_rd != 0) begin
                last_third[w2_rd] <= 1'b1;
                last_fourth[w2_rd] <= 1'b0;
                upper_base[w2_rd] <= w2[2];
            end
            if (w3_rd != 0) begin
                last_third[w3_rd] <= 1'b0;
                last_fourth[w3_rd] <= 1'b1;
                upper_base[w3_rd] <= w3[2];
            end
        end
    end

    function automatic operand_t read_operand(input reg_id_t src);
        operand_t o;
        logic from_x;
        logic from_primary;
        logic from_history;
        logic from_m;
        logic from_h;
        logic saved_m1;
        logic saved_h1;
        logic from_x2;
        logic saved_m2;
        logic saved_h2;
        logic from_x3;
        logic saved_m3;
        logic saved_h3;
        logic in_execute;
        o = '0;
        from_x = x_valid && src != 0 && (src == x0.d.rd || (x_pair && src == x1.d.rd));
        from_m = m_valid && src != 0 && (src == m0.d.rd ||
            (m_pair && src == m1.d.rd) || (m_triple && src == m2.d.rd) ||
            (m_quad && src == m3.d.rd));
        // A branch in the secondary slot can redirect in X. While it
        // retires, R already sees its successor. The annulled primary
        // instruction has no writeback for that successor to consume.
        from_h = h_valid && !h_annul && !h_shadow && src != 0 && src == h0.d.rd;
        from_x2 = x_valid && x_triple && src != 0 && src == x2.d.rd;
        saved_m2 = m_valid && m_triple && src == m2.d.rd;
        saved_h2 = h_valid && h_triple && src == h2.d.rd;
        from_x3 = x_valid && x_quad && src != 0 && src == x3.d.rd;
        saved_m3 = m_valid && m_quad && src == m3.d.rd;
        saved_h3 = h_valid && h_quad && src == h3.d.rd;
        in_execute = from_x || from_x2 || from_x3;
        // A saved M result takes priority over an older H write.
        // Only the primary result can still be pending in H.
        saved_m1 = m_valid && m_pair && src == m1.d.rd;
        saved_h1 = h_valid && h_pair && src == h1.d.rd;
        from_primary = (src == x0.d.rd && !x_shadow) ^ x_reverse;
        from_history = from_m && !saved_m1 && !saved_m2 && !saved_m3;
        o.primary = from_x && from_primary;
        o.secondary = from_x && !from_primary;
        o.third = from_x2;
        o.fourth = from_x3;
        o.history = !in_execute && from_history;
        o.writeback = !in_execute && !from_m && from_h;
        o.saved = !in_execute && !from_history && (from_m || !from_h);
        if (src == 0) begin
            o.value = 0;
        end
        else if (saved_m1) begin
            o.value = m1.result;
        end
        else if (saved_m2) begin
            o.value = m2.result;
        end
        else if (saved_m3) begin
            o.value = m3.result;
        end
        else if (saved_h1) begin
            o.value = h1.result;
        end
        else if (saved_h2) begin
            o.value = h2.result;
        end
        else if (saved_h3) begin
            o.value = h3.result;
        end
        else if (src == w0_rd) begin
            o.value = w0;
        end
        else if (src == w1_rd) begin
            o.value = w1;
        end
        else if (src == w2_rd) begin
            o.value = w2;
        end
        else if (src == w3_rd) begin
            o.value = w3;
        end
        else if (last_fourth[src]) begin
            o.value = regs3[src];
        end
        else if (last_third[src]) begin
            o.value = regs2[src];
        end
        else begin
            o.value = owner[src] ? regs1[src] : regs0[src];
        end
        return o;
    endfunction

    // LUI and ADDI from x0 provide a constant in R. Substitute that
    // constant for either source of the next instruction before X.
    function automatic logic literal_source(input reg_id_t src);
        return r0.literal && r0.rd != 0 && r0.rd == src;
    endfunction

    // PC and immediate operands have register number zero. Pass them
    // through the saved-value input of the X bypass mux.
    function automatic operand_t read_source(input decoded_t d, input logic right, input logic second);
        operand_t operand;
        reg_id_t src;
        src = right ? d.rs2 : d.rs1;
        operand = read_operand(src);
        if (second && literal_source(src)) begin
            operand = '0;
            operand.saved = 1'b1;
            operand.value = r0.imm;
        end
        else if (!right && d.use_pc) begin
            operand.value = d.pc;
        end
        else if (right && d.immediate) begin
            operand.value = d.imm;
        end
        return operand;
    endfunction

    // X takes the bank for loads that still need an effective address.
    // Otherwise R can use a committed base, literal, zero-offset
    // address calculation in X or a completed older result.
    // Store interlocks remain active for every source of a speculative read.
    function automatic logic load_candidate(input decoded_t d);
        return d.memory && !d.store && !d.fp;
    endfunction

    function automatic logic indexed_add(input decoded_t d, input logic allow_scaled);
        logic add_base;
        add_base = d.op == ADD || (allow_scaled && d.op inside {SH1ADD, SH2ADD, SH3ADD});
        return add_base && !late(d) && !d.divide && !d.csr;
    endfunction

    result_t executed0;
    result_t executed1;
    result_t executed2;
    result_t executed3;

    // For a dependent bitwise operation, compute both candidate bits
    // in parallel with lane 0. Only a mux waits for the producer result.
    logic x_fold;
    logic x_chain;
    logic x_arithmetic;
    value_t first_logic;
    // Keep each sum separate. Sharing a carry chain across these
    // alternatives can put a shifted or folded result ahead of it.
    (* keep = "true" *) value_t chain_sum;
    (* keep = "true" *) value_t chain_logic;
    (* keep = "true" *) value_t accumulated;
    logic x_depends_left;
    logic [3:0] x_table;
    value_t other_input;
    value_t when_clear;
    value_t when_set;
    value_t folded;
    value_t producer;
    logic x_transform;
    logic x_permute;
    logic [3:0] x_route[4];
    logic [1:0] rotate_bytes;
    logic [3:0] byte_enabled;
    value_t permuted;
    logic x_use_second;
    logic [3:0] x_third_table;
    logic x_third_left;
    value_t third_clear;
    value_t third_set;
    value_t third_other;
    value_t third_input;

    logic x_fourth_fold;
    logic x_fourth_chain;
    logic x_fourth_left;
    logic x_fourth_arithmetic;
    logic [3:0] x_fourth_table;
    value_t fourth_other;
    value_t fourth_clear;
    value_t fourth_set;
    value_t third_logic;
    (* keep = "true" *) value_t fourth_sum;
    (* keep = "true" *) value_t fourth_logic;

    logic m_load_fold;
    logic h_load_fold;

    assign operand_negative = (x0.d.op == SEXT_B && executed0.a[7]) ||
        (x0.d.op == SEXT_H && executed0.a[15]);
    assign operand_zero = executed0.a[7:0] == 0 && (x0.d.op == SEXT_B || executed0.a[15:8] == 0);
    assign test_taken = (x1.d.insn[14] ? operand_negative : operand_zero) ^ x1.d.insn[12];

    // Index by {producer bit, other bit}. If both inputs use that
    // producer, keep the two diagonal values regardless of the other bit.
    function automatic logic [3:0] transformation(input decoded_t consumer, input reg_id_t rd);
        logic [3:0] truth;
        truth = boolean_table(consumer.op);
        if (consumer.rs1 == consumer.rs2) begin
            return {{2{truth[3]}}, {2{truth[0]}}};
        end
        if (consumer.rs1 == rd) begin
            return truth;
        end
        return {truth[3], truth[1], truth[2], truth[0]};
    endfunction

    always_ff @(posedge clk) begin
        x_fold <= foldable(r0, r1) && depends(r1, r0.rd);
        x_chain <= chain_add(r0, r1) && depends(r1, r0.rd);
        x_arithmetic <= r0.op == ADD;
        x_accumulate <= accumulate;
        x_factor_left <= r1.rs1 == product_rd;
        x_depends_left <= r0.rd == r1.rs1;
        x_table <= transformation(r1, r0.rd);
        x_defer_third <= issue_triple && defer_third;
        x_defer_fourth <= issue_quad && defer_fourth;
        m_defer_third <= x_defer_third;
        m_defer_fourth <= x_defer_fourth;
        x_transform <= (third_first || third_second) && !defer_third;
        x_permute <= byte_shift;
        for (int b = 0; b < 4; b++) begin
            x_route[b] <= byte_enabled[b] ? (4'b1 << (2'(b) + rotate_bytes)) : 0;
        end
        x_use_second <= third_second;
        x_third_left <= (third_second ? r1.rd : r0.rd) == r2.rs1;
        x_third_table <= transformation(r2, third_second ? r1.rd : r0.rd);
        x_fourth_fold <= depends(r3, r2.rd) && foldable(r2, r3);
        x_fourth_chain <= depends(r3, r2.rd) && chain_add(r2, r3);
        x_fourth_left <= r2.rd == r3.rs1;
        x_fourth_arithmetic <= r2.op == ADD;
        x_fourth_table <= transformation(r3, r2.rd);
    end
    assign other_input = x_depends_left ? executed1.b : executed1.a;
    assign third_input = x_use_second ? executed1.result : producer;
    // Predecode a one-hot source for each output byte. A logical
    // shift fills a vacated byte by disabling all four sources.
    assign rotate_bytes = r2.op == SLL ? -r2.insn[24:23] : r2.insn[24:23];
    always_comb begin
        if (r2.op == SLL) begin
            byte_enabled = 4'hf << r2.insn[24:23];
        end
        else if (r2.op == ROR) begin
            byte_enabled = 4'hf;
        end
        else begin
            byte_enabled = 4'hf >> r2.insn[24:23];
        end
    end
    always_comb begin
        permuted = 0;
        for (int b = 0; b < 4; b++) begin
            for (int i = 0; i < 4; i++) begin
                permuted[8*b +: 8] |= {8{x_route[b][i]}} & third_input[8*i +: 8];
            end
        end
    end
    assign third_other = x_third_left ? executed2.b : executed2.a;
    assign fourth_other = x_fourth_left ? executed3.b : executed3.a;
    for (genvar i = 0; i < 32; i++) begin : logic_inputs
        assign first_logic[i] = x0.mode.truth[{executed0.a[i], executed0.b[i]}];
        assign when_clear[i] = other_input[i] ? x_table[1] : x_table[0];
        assign when_set[i] = other_input[i] ? x_table[3] : x_table[2];
        assign third_clear[i] = third_other[i] ? x_third_table[1] : x_third_table[0];
        assign third_set[i] = third_other[i] ? x_third_table[3] : x_third_table[2];
        assign third_logic[i] = x2.mode.truth[{executed2.a[i], executed2.b[i]}];
        assign fourth_clear[i] = fourth_other[i] ? x_fourth_table[1] : x_fourth_table[0];
        assign fourth_set[i] = fourth_other[i] ? x_fourth_table[3] : x_fourth_table[2];
    end
    // Compute (a+b)+c with one carry propagation. A bitwise producer
    // can supply the adder directly without waiting for the ALU mux.
    assign chain_sum = executed0.a + executed0.b + other_input;
    assign chain_logic = first_logic + other_input;
    assign fourth_sum = executed2.a + executed2.b + fourth_other;
    assign fourth_logic = third_logic + fourth_other;
    assign accumulated = low_product + addend;
    assign producer = x0.d.memory ? quick_result : executed0.result;
    function automatic value_t transform(
        input operation_t op,
        input value_t value,
        input value_t if_clear,
        input value_t if_set
    );
        case (op)
            SEXT_B: begin
                return {{24{value[7]}}, value[7:0]};
            end

            SEXT_H: begin
                return {{16{value[15]}}, value[15:0]};
            end

            ZEXT_H: begin
                return {16'b0, value[15:0]};
            end

            REV8: begin
                return {value[7:0], value[15:8], value[23:16], value[31:24]};
            end

            BREV8: begin
                return reverse_bits_in_bytes(value);
            end

            default: begin
                return (value & if_set) | (~value & if_clear);
            end
        endcase
    endfunction
    assign folded = transform(x1.d.op, producer, when_clear, when_set);

    (* max_fanout = 48 *) reg_id_t base_reg;
    logic literal_base;
    logic zero_offset;
    logic base_x0;
    logic base_x1;
    logic base_m0;
    logic base_m1;
    logic base_m2;
    logic base_m3;
    logic base_h0;
    logic base_h1;
    logic base_h2;
    logic base_h3;
    logic base_w0;
    logic base_w1;
    logic base_w2;
    logic base_w3;
    logic skip_m;
    logic skip_h;
    logic m_available;
    logic h_available;
    value_t displacement;
    logic base_ready;
    logic older_ready;
    logic forward_m;
    logic computed_base;

    logic base_x2;
    logic base_x3;
    logic newer_base;
    logic from_bank;
    logic take_bank;
    logic take_forward;
    logic select_first;
    logic select_second;
    logic pointer;
    logic [26:0] select_address;
    value_t address_choice[27];

    assign r_reverse = issue_pair && (dual_access || (!r0.memory && (late(r1) || r1.fp)));
    // The leader uses both lookups on the same edge. Workers
    // reserve the shared port for X when a load missed the R port
    // or the second load in a pair still needs to read.
    assign x_address = x_reverse ? executed1.address : executed0.address;
    assign x_reads = !WIDE && x_valid && ((x_dual && !x1.d.store) || (!x_quick && !x_dual &&
        (load_candidate(x0.d) || (x_reverse && load_candidate(x1.d)))));
    // Preselect the first memory operand at each possible head of
    // the queue. The issue count advances the probe and both heads
    // together. A pair of loads always probes the older load in R.
    logic [4:0] advance;
    reg_id_t next_base;
    value_t next_offset;
    assign advance = {issue_quad, move_three, move_two, move_one, !issue};
    always_comb begin
        next_base = '0;
        next_offset = '0;
        for (int i = 0; i <= 4; i++) begin
            if (advance[i]) begin
                next_base |= extended[i].memory ? extended[i].rs1 : extended[i+1].rs1;
                next_offset |= extended[i].memory ? extended[i].imm : extended[i+1].imm;
            end
        end
    end
    always_ff @(posedge clk) begin
        base_reg <= next_base;
        displacement <= next_offset;
    end
    assign literal_base = !r0.memory && literal_source(base_reg);
    assign zero_offset = displacement == 0;
    // X has priority even if the address will be ready only in H.
    // The first two results can cross on the way to M. Check the tags
    // in their destination stages so they follow those lane changes.
    function automatic logic base_match(input reg_id_t rd);
        return base_reg != 0 && base_reg == rd;
    endfunction

    assign base_x0 = x_valid && !x_shadow && base_match(x0.d.rd);
    assign base_x1 = x_valid && x_pair && base_match(x1.d.rd);
    assign base_x2 = x_valid && x_triple && base_match(x2.d.rd);
    assign base_x3 = x_valid && x_quad && base_match(x3.d.rd);
    assign newer_base = base_x0 || base_x1 || base_x2 || base_x3;
    assign base_m0 = m_valid && !m_shadow && base_match(m0.d.rd);
    assign base_m1 = m_valid && m_pair && base_match(m1.d.rd);
    assign base_m2 = m_valid && m_triple && base_match(m2.d.rd);
    assign base_m3 = m_valid && m_quad && base_match(m3.d.rd);
    // Compare all tags in parallel. A primary load in M must already
    // hold its result, including the store interlock. H can also
    // supply a product or an operand from the multicast bypass.
    assign skip_m = !newer_base && !base_m0 && !base_m1 && !base_m2 && !base_m3;
    assign base_h0 = h_valid && !h_annul && !h_shadow && base_match(h0.d.rd);
    assign base_h1 = h_valid && h_pair && base_match(h1.d.rd);
    assign base_h2 = h_valid && h_triple && base_match(h2.d.rd);
    assign base_h3 = h_valid && h_quad && base_match(h3.d.rd);
    assign skip_h = skip_m && !base_h0 && !base_h1 && !base_h2 && !base_h3;
    assign base_w0 = base_match(w0_rd);
    assign base_w1 = base_match(w1_rd);
    assign base_w2 = base_match(w2_rd);
    assign base_w3 = base_match(w3_rd);
    assign from_bank = skip_h && !base_w0 && !base_w1 && !base_w2 && !base_w3;
    assign m_available = (!late(m0.d) && !m0.d.divide && !m0.d.csr) || quick_available;
    assign h_available = !h0.d.fp_integer && !h0.d.divide && !h0.d.csr &&
        (!h0.d.memory || h_early || h_recent);
    assign computed_base = (base_x0 && indexed_add(x0.d, 1'b1)) ||
        (base_x1 && (!x_chain || x_arithmetic) && !x_accumulate && indexed_add(x1.d, 1'b0)) ||
        (base_x2 && !x_transform && indexed_add(x2.d, 1'b0)) ||
        (base_x3 && !x_fourth_chain && indexed_add(x3.d, 1'b0));
    // A word loaded through R can be the base of the next load.
    // Select its word in parallel with the port collision check.
    // blocked() holds a dependent instruction if the check fails,
    // so a speculative address using that word cannot issue.
    assign pointer = WIDE && x_requested && quick_kind == 2 &&
        (x_reverse && !x_dual ? base_x1 : base_x0);
    // Compute M and H eligibility in parallel with the X tag match.
    // Only the primary lane in either stage can have a delayed value.
    assign older_ready = base_m1 || base_m2 || base_m3 ||
        (base_m0 ? m_available : !base_h0 || h_available);
    assign base_ready = literal_base || pointer || (zero_offset && computed_base) ||
        (!newer_base && older_ready);
    assign available = !x_reads && base_ready;
    assign r_reads = available && (load_candidate(r0) ||
        (r_reverse && (r0.memory || load_candidate(r1))));
    assign take_forward = !x_reads && !literal_base;
    assign take_bank = take_forward && from_bank;

    // Look up the base in every bank in parallel with the live-copy
    // tag and the search for an in-flight writer. A literal in the
    // first lane takes priority over all those sources in R.
    assign select_address[0] = take_bank && !last_third[base_reg] && !last_fourth[base_reg] && !owner[base_reg];
    assign select_address[1] = take_bank && !last_third[base_reg] && !last_fourth[base_reg] && owner[base_reg];
    assign select_address[2] = take_bank && last_third[base_reg];
    assign select_address[3] = take_bank && last_fourth[base_reg];
    assign select_address[4] = !x_reads && literal_base;
    assign address_choice[0] = regs0[base_reg] + displacement;
    assign address_choice[1] = regs1[base_reg] + displacement;
    assign address_choice[2] = regs2[base_reg] + displacement;
    assign address_choice[3] = regs3[base_reg] + displacement;
    assign address_choice[4] = r0.imm + displacement;

    assign forward_m = take_forward && !newer_base;
    assign select_address[5] = forward_m && base_m0;
    assign select_address[6] = forward_m && base_m1;
    assign select_address[7] = forward_m && base_m2;
    assign select_address[8] = forward_m && base_m3;
    assign address_choice[5] = m0.result + displacement;
    assign address_choice[6] = m1.result + displacement;
    assign address_choice[7] = m2.result + displacement;
    assign address_choice[8] = m3.result + displacement;

    assign select_address[9] = take_forward && skip_m && base_h0;
    assign select_address[10] = take_forward && skip_m && base_h1;
    assign select_address[11] = take_forward && skip_m && base_h2;
    assign select_address[12] = take_forward && skip_m && base_h3;
    assign address_choice[9] = h0.result + displacement;
    assign address_choice[10] = h1.result + displacement;
    assign address_choice[11] = h2.result + displacement;
    assign address_choice[12] = h3.result + displacement;

    assign select_address[13] = take_forward && skip_h && base_w0;
    assign select_address[14] = take_forward && skip_h && base_w1;
    assign select_address[15] = take_forward && skip_h && base_w2;
    assign select_address[16] = take_forward && skip_h && base_w3;
    assign address_choice[13] = w0 + displacement;
    assign address_choice[14] = w1 + displacement;
    assign address_choice[15] = w2 + displacement;
    assign address_choice[16] = w3 + displacement;

    // A pointer from the early RAM port can use either word.
    assign select_address[17] = take_forward && pointer && !quick_offset[2];
    assign select_address[18] = take_forward && pointer && quick_offset[2];
    assign address_choice[17] = early_data[31:0] + displacement;
    assign address_choice[18] = early_data[63:32] + displacement;

    // A chained addition substitutes the first lane's result for
    // one source. The second lane's own adder sees the stale source.
    // Only the three-operand sum forwards in X. A sum following
    // a Boolean operation can feed an address from M.
    assign select_address[19] = take_forward && base_x1 && x_chain && x_arithmetic;
    assign address_choice[19] = chain_sum;

    // X supplies an indexed address for a zero-offset load in R.
    // X loads put their displacement on operand B, so both kinds of
    // address can use the same adders. A legal LR has rs2 = x0.
    // The first lane also bypasses scaled adds. Compute the four sums
    // in parallel to keep the scale selector off the carry path.
    // The other lanes forward a scaled result from M.
    assign select_first = (take_forward && base_x0 && !pointer) || (x_reads && !x_reverse);
    assign select_second = (take_forward && base_x1 && !pointer && !x_chain) || (x_reads && x_reverse);
    for (genvar i = 0; i < 4; i++) begin : scale_options
        assign select_address[20+i] = select_first && x0.mode.scale == 2'(i);
        assign address_choice[20+i] = (executed0.a << i) + executed0.b;
    end
    assign select_address[24] = select_second;
    assign select_address[25] = take_forward && base_x2;
    assign select_address[26] = take_forward && base_x3;
    assign address_choice[24] = executed1.a + executed1.b;
    assign address_choice[25] = executed2.a + executed2.b;
    assign address_choice[26] = executed3.a + executed3.b;
    always_comb begin
        early_address = 0;
        for (int i = 0; i < $size(address_choice); i++) begin
            early_address |= address_choice[i] & {32{select_address[i]}};
        end
    end

    // The early port feeds the next ALU on this edge. Select the low
    // bytes and their sign bits in parallel as the RAM outputs arrive.
    // Word loads use both bytes at the start of their selected word.
    logic [7:0] choose_byte;
    logic [7:0] choose_next;
    logic [7:0] extend_byte;
    logic [7:0] extend_half;
    logic [7:0] negative;
    logic [7:0] first_byte;
    logic [7:0] second_byte;
    logic [15:0] top_half;
    assign choose_byte = 8'd1 << {quick_offset[2], quick_kind[1] ? 2'b00 : quick_offset[1:0]};
    // The shifted selector stops at a word boundary. Offsets crossing
    // that boundary take the misalignment trap in H.
    assign choose_next = quick_kind[1:0] == 0 ? 0 : (choose_byte << 1) & 8'b1110_1110;
    assign extend_byte = quick_kind == 0 ? choose_byte : 0;
    assign extend_half = quick_kind == 1 ? choose_next : 0;

    always_comb begin
        first_byte = 0;
        second_byte = 0;
        for (int i = 0; i < 8; i++) begin
            first_byte |= {8{choose_byte[i]}} & early_data[8*i +: 8];
            second_byte |= {8{choose_next[i]}} & early_data[8*i +: 8];
            negative[i] = early_data[8*i+7];
        end
    end
    assign top_half = quick_offset[2] ? early_data[63:48] : early_data[31:16];
    assign quick_result[7:0] = first_byte;
    assign quick_result[15:8] = second_byte | {8{|(extend_byte & negative)}};
    assign quick_result[31:16] = (top_half & {16{quick_kind[1]}}) |
        {16{|((extend_half | extend_byte) & negative)}};

    always_ff @(posedge clk) begin
        x0.d <= r0;
        x0.mode <= lane_mode(r0.op);
        x0.a <= read_source(r0, 1'b0, 1'b0);
        x0.b <= read_source(r0, 1'b1, 1'b0);
        x0.relative <= r0.pc + r0.imm;
        x0.even_base <= r0.guess - r0.imm;
        x0.odd_base <= {r0.guess[31:1], 1'b1} - r0.imm;
        x1.d <= r1;
        x1.mode <= lane_mode(r1.op);
        x1.a <= read_source(r1, 1'b0, 1'b1);
        x1.b <= read_source(r1, 1'b1, 1'b1);
        x1.relative <= r1.pc + r1.imm;
        x1.even_base <= r1.guess - r1.imm;
        x1.odd_base <= {r1.guess[31:1], 1'b1} - r1.imm;

        // All lanes read in program order. Cross the first two outputs only for
        // a late second instruction. Its integer result is produced in
        // H or W, so the M bypass always uses the ordinary ALU output.
        // An arriving write can take the R port. Retry in X and
        // wait for H if a second arrival takes the X port.
        x_requested <= r_reads;
        x_dual <= issue_pair && dual_access;
        m_dual <= x_dual;
        // FLD consumes the whole beat. FLW uses the same word select
        // as LW and sets the NaN-boxing bits before writeback.
        m_speculative_fp <= x0.d.insn[12] ? early_data : {32'hffff_ffff, quick_result};
        m_sample <= (x_quick && !x_dual) || x_ready;
        quick_offset <= early_address[2:0];
        quick_kind <= r0.memory ? r0.insn[14:12] : r1.insn[14:12];
        m_quick <= x_quick && !x_dual;
        // If an early load feeds another lane, replay the younger
        // instructions together whenever its data needs a retry.
        m_load_fold <= !x_dual && ((x0.d.memory &&
            (x_fold || (x_triple && x_transform && !x_use_second) ||
            (x_defer_third && depends(x2.d, x0.d.rd)) ||
            (x_defer_fourth && depends(x3.d, x0.d.rd)))) ||
            (x1.d.memory && x_reverse && ((x_defer_third && depends(x2.d, x1.d.rd)) ||
            (x_defer_fourth && depends(x3.d, x1.d.rd)))));
        x_reverse <= r_reverse;
        x_shadow <= issue_pair && r0.rd != 0 && r0.rd == r1.rd;
        m_shadow <= x_shadow;
        x_store_bypass <= store_bypass(r0, r1);
        x_compare <= compare_branch(r0, r1);
        x_test <= test_extension(r0, r1);
        m_compare <= x_compare;
        m_reverse <= x_reverse;
        m0 <= x_reverse ? executed1 : executed0;
        m0.result <= x_quick && !x_dual ? quick_result : executed0.result;
        m1 <= x_reverse ? executed0 : executed1;
        if (x_dual) begin
            m1.result <= quick_result;
        end
        if (x_test) begin
            m1.taken <= test_taken;
            m1.miss <= test_taken != x1.d.predicted || (test_taken && x1.relative != x1.d.guess);
        end
        else if (x_compare) begin
            // Defer the direction decision to H. Retry a stale target in
            // M so a later direction miss always selects the other path.
            m1.taken <= x1.d.predicted;
            m1.miss <= x1.d.predicted && x1.relative != x1.d.guess;
        end
        if (x_accumulate) begin
            m1.result <= accumulated;
        end
        else if (x_fold) begin
            m1.result <= folded;
        end
        else if (x_chain) begin
            m1.result <= x_arithmetic ? chain_sum : chain_logic;
        end
        if (x_reverse && x_store_bypass) begin
            m0.b <= producer;
        end
    end

    velocity_execute primary_lane (
        .x(x0), .m0(m0.result), .m1(m1.result), .m2(m2.result), .m3(m3.result), .h0(h0.result), .w0(w0),
        .result(executed0)
    );
    velocity_execute secondary_lane (
        .x(x1), .m0(m0.result), .m1(m1.result), .m2(m2.result), .m3(m3.result), .h0(h0.result), .w0(w0),
        .result(executed1)
    );

    // X and M feed the bypass network even for a shorter issue
    // group. Tie off absent lanes at elaboration so their forwarding
    // paths cannot form a feedback loop through other ALUs.
    if (LANES >= 3) begin : third_lane
        velocity_execute execute (
            .x(x2), .m0(m0.result), .m1(m1.result), .m2(m2.result), .m3(m3.result), .h0(h0.result), .w0(w0),
            .result(executed2)
        );

        always_ff @(posedge clk) begin
            x2.d <= r2;
            x2.mode <= lane_mode(r2.op);
            x2.a <= read_source(r2, 1'b0, 1'b0);
            x2.b <= read_source(r2, 1'b1, 1'b0);
            x2.relative <= r2.pc + r2.imm;
            x2.even_base <= '0;
            x2.odd_base <= '0;

            m2 <= executed2;
            if (x_defer_third) begin
                m2.miss <= 1'b0;
            end
            if (x_transform && x_permute) begin
                m2.result <= permuted;
            end
            else if (x_transform) begin
                m2.result <= transform(x2.d.op, third_input, third_clear, third_set);
            end
        end
    end
    else begin : no_third_lane
        assign x2 = '0;
        assign executed2 = '0;
        assign m2 = '0;
    end

    if (LANES >= 4) begin : fourth_lane
        velocity_execute execute (
            .x(x3), .m0(m0.result), .m1(m1.result), .m2(m2.result), .m3(m3.result), .h0(h0.result), .w0(w0),
            .result(executed3)
        );

        always_ff @(posedge clk) begin
            x3.d <= r3;
            x3.mode <= lane_mode(r3.op);
            x3.a <= read_source(r3, 1'b0, 1'b0);
            x3.b <= read_source(r3, 1'b1, 1'b0);
            x3.relative <= r3.pc + r3.imm;
            x3.even_base <= '0;
            x3.odd_base <= '0;

            m3 <= executed3;
            if (x_defer_fourth) begin
                m3.miss <= 1'b0;
            end
            if (x_fourth_fold) begin
                m3.result <= transform(x3.d.op, executed2.result, fourth_clear, fourth_set);
            end
            else if (x_fourth_chain) begin
                m3.result <= x_fourth_arithmetic ? fourth_sum : fourth_logic;
            end
        end
    end
    else begin : no_fourth_lane
        assign x3 = '0;
        assign executed3 = '0;
        assign m3 = '0;
    end

    // Predictions resolve in program order even when the physical lanes
    // have crossed. The older instruction alone can redirect a wrong pair.
    assign annul_second = m_reverse && m1.miss;

    // Validate the older value before either instruction enters H.
    // A conflict or invalid address replays both in program order.
    // Force a singleton first access so a cold row always gets filled
    // and an exception or device read always uses its own PC.
    assign first_legal = memory_map_pkg::is_reservable(m1.address) &&
        (!m1.d.insn[12] || !m1.address[0]) && (!m1.d.insn[13] || m1.address[1:0] == 0) &&
        (!m1.d.fp || (fp_enabled && (!m1.d.insn[12] || !m1.address[2])));
    // Retrying both instructions also preserves individual fault PCs
    // for a disabled unit, invalid rounding mode or non-RAM address.
    assign retry_math = m_reverse && m_paired_math &&
        (!m_cacheable || misaligned || !fp_enabled || m_rm > 4 || !fp_pair_ready);
    assign retry_access = retry_math || (m_dual && (!early_verified || !forwarded_safely || !first_legal));
    always_ff @(posedge clk or negedge tile_n_rst) begin
        if (!tile_n_rst) begin
            split_access <= 1'b0;
        end
        else if (m_valid && retry_access) begin
            split_access <= 1'b1;
        end
        else if (issue && !discard) begin
            split_access <= 1'b0;
        end
    end

    // The lead hart can redirect the first branch before M. Compute
    // its alternate PC and expected comparison in R. Flipping both
    // sign bits orders the words as signed values with unsigned comparisons.
    logic x_equal_test;
    logic x_signed_test;
    logic x_expected;
    logic [2:0] direct_order;
    logic [2:0] reverse_order;
    logic [2:0] early_miss;
    value_t compare_left[3];
    value_t compare_right[3];
    always_ff @(posedge clk) begin
        x_equal_test <= !r0.insn[14];
        x_signed_test <= r0.insn[14:13] == 2;
        x_expected <= r0.predicted ^ r0.insn[12];
        alternate_pc <= r0.pc + (r0.predicted ? 32'd4 : r0.imm);
        x_direction <= !r0.predicted;
        m_repaired <= x_repair;
    end
    // Compare two saved operands or recent primary-lane results
    // in parallel with forwarding. Other input combinations use the
    // ordinary branch result in M. The bypasses can arrive in either order.
    assign compare_left[0] = x0.a.value;
    assign compare_right[0] = x0.b.value;
    assign direct_order[0] = x0.a.saved && x0.b.saved;
    assign reverse_order[0] = 1'b0;
    assign compare_left[1] = m0.result;
    assign compare_right[1] = h0.result;
    assign direct_order[1] = x0.a.primary && x0.b.history;
    assign reverse_order[1] = x0.b.primary && x0.a.history;
    assign compare_left[2] = m0.result;
    assign compare_right[2] = w0;
    assign direct_order[2] = x0.a.primary && x0.b.writeback;
    assign reverse_order[2] = x0.b.primary && x0.a.writeback;
    for (genvar i = 0; i < 3; i++) begin : branch_tests
        value_t left;
        value_t right;
        logic below;
        logic above;
        logic equal;
        logic condition_met;
        assign left = {compare_left[i][31] ^ x_signed_test, compare_left[i][30:0]};
        assign right = {compare_right[i][31] ^ x_signed_test, compare_right[i][30:0]};
        assign below = left < right;
        assign above = right < left;
        assign equal = compare_left[i] == compare_right[i];
        assign condition_met = (x_equal_test && equal) ||
            (!x_equal_test && ((direct_order[i] && below) || (reverse_order[i] && above)));
        assign early_miss[i] = (direct_order[i] || reverse_order[i]) && condition_met != x_expected;
    end
    assign x_repair = WIDE && x_valid && x0.d.branch && |early_miss;

    // A transfer in the younger lane may compute a halfword-aligned
    // target. Reissue it alone for precise instruction-address trapping.
    // Its predecessor commits first and can still take its own fault.
    // An in-flight write to the base register can change its alignment.
    // Retry the second word on an upper-half address or outside RAM so
    // each device operation and each access fault keeps its own PC.
    assign m_store_pair = m_pair && m0.d.store && m1.d.store;
    assign m_paired_math = WIDE && m_pair && m1.d.arithmetic;
    // Register reads and their forwarding selectors must follow the
    // instruction entering H even when a divide makes its partner retry.
    assign m_launch_math = m_paired_math && !m0.miss && !retry_second;
    assign retry_second = m_pair && !m_reverse &&
        ((m1.taken && m1.target[1]) || (m_compare && m1.miss) ||
        (m_store_pair && (!m_cacheable || m0.address[2])) ||
        (m_paired_math && (!fp_pair_ready || !fp_enabled || m_rm > 4)));

    // Select operands before M. Slots zero and one can cross.
    // A coalesced pair exposes only the second result.
    function automatic logic [4:0] branch_sources(input reg_id_t src);
        logic first;
        logic second;
        logic third;
        logic saved;
        third = x_defer_fourth && src != 0 && x2.d.rd == src;
        second = !third && src != 0 && x1.d.rd == src;
        first = !third && !second && src != 0 && x0.d.rd == src;
        saved = !first && !second && !third;
        return {saved && x_defer_fourth, saved && !x_defer_fourth, third,
            x_reverse ? first : second, x_reverse ? second : first};
    endfunction

    function automatic value_t branch_operand(
        input logic [4:0] choose,
        input value_t from_third,
        input value_t from_fourth
    );
        return ({32{choose[0]}} & m0.result) | ({32{choose[1]}} & m1.result) |
            ({32{choose[2]}} & m2.result) | ({32{choose[3]}} & from_third) |
            ({32{choose[4]}} & from_fourth);
    endfunction

    logic [4:0] left_sources;
    logic [4:0] right_sources;
    decoded_t x_tail;
    result_t tail_branch;
    value_t branch_a;
    value_t branch_b;
    logic branch_equal;
    logic branch_signed;
    logic branch_expected;
    logic branch_condition;
    logic branch_taken;
    logic stale_target;
    logic branch_miss;

    assign x_tail = x_defer_fourth ? x3.d : x2.d;
    always_ff @(posedge clk) begin
        left_sources <= branch_sources(x_tail.rs1);
        right_sources <= branch_sources(x_tail.rs2);
        branch_equal <= !x_tail.insn[14];
        branch_signed <= x_tail.insn[14:13] == 2;
        branch_expected <= x_tail.predicted ^ x_tail.insn[12];
        stale_target <= x_tail.predicted && x_tail.guess !=
            (x_defer_fourth ? x3.relative : x2.relative);
    end

    assign tail_branch = m_defer_fourth ? m3 : m2;
    assign branch_a = branch_operand(left_sources, m2.a, m3.a);
    assign branch_b = branch_operand(right_sources, m2.b, m3.b);
    assign branch_condition = branch_equal ? branch_a == branch_b :
        {branch_a[31] ^ branch_signed, branch_a[30:0]} < {branch_b[31] ^ branch_signed, branch_b[30:0]};
    assign branch_taken = branch_condition ^ tail_branch.d.insn[12];
    assign branch_miss = (m_defer_third || m_defer_fourth) &&
        (branch_condition != branch_expected || stale_target);

    // Resolve one transfer per edge. A correct prediction for an FP
    // comparison can coincide with an M miss on every loop iteration.
    // Favor the miss so that the younger branch can learn its direction.
    assign compare_valid = h_valid && h_pair && h_compare;
    assign compare_taken = fp_result[0] == h1.d.insn[12];
    assign compare_miss = compare_valid && compare_taken != h1.d.predicted;
    // A deferred FP comparison has no memory operation or long-latency
    // result to wait for. Train it only if the pair executes in H.
    logic train_compare;
    assign train_compare = compare_valid && (compare_miss || !correct);
    assign resolve = compare_valid ? execute_head : m_valid && !redirect && !waiting && !(m_pair && m_compare);
    logic keep_third;
    logic keep_fourth;
    assign keep_third = m_triple && !m0.miss && !m1.miss && !retry_second;
    assign keep_fourth = m_quad && keep_third && !m2.miss;
    // A retry can still supersede an X correction.
    assign correct = m_valid && (retry_access || retry_second ||
        (!m_repaired && (m0.miss || (m_pair && m1.miss) ||
        (m_triple && m2.miss) || (m_quad && m3.miss) || branch_miss)));
    always_comb begin
        correction = following_pc(m0);
        if (annul_second || (m_pair && !m_reverse && !m0.miss)) begin
            correction = retry_second ? m1.d.pc : following_pc(m1);
        end
        if (keep_third && m2.miss) begin
            correction = following_pc(m2);
        end
        if (keep_fourth && m3.miss) begin
            correction = following_pc(m3);
        end
        if ((m_defer_third && keep_third) || (m_defer_fourth && keep_fourth)) begin
            correction = branch_taken ? tail_branch.target : tail_branch.sequential;
        end
        if (retry_access) begin
            correction = m1.d.pc;
        end
        if ((m_defer_third && keep_third) || (m_defer_fourth && keep_fourth)) begin
            later = train_branch(tail_branch.d, branch_taken, tail_branch.target);
        end
        else if (keep_fourth && (m3.miss ||
            (!control_flow(m0.d) && !control_flow(m1.d) && !control_flow(m2.d)))) begin
            later = train_branch(m3.d, m3.taken, m3.target);
        end
        else if (keep_third && (m2.miss || (!control_flow(m0.d) && !control_flow(m1.d)))) begin
            later = train_branch(m2.d, m2.taken, m2.target);
        end
        else if (annul_second || (m_pair && !m0.miss &&
            (m1.miss || (!control_flow(m0.d) && !m0.d.predicted)))) begin
            later = train_branch(m1.d, m1.taken, m1.target);
        end
        else begin
            later = train_branch(m0.d, m0.taken, m0.target);
        end
    end

    // Each correction preserves its own packet. An H restart squashes M as well.
    always_ff @(posedge clk or negedge tile_n_rst) begin
        if (!tile_n_rst) begin
            x_valid <= 1'b0;
            x_pair <= 1'b0;
            x_triple <= 1'b0;
            x_quad <= 1'b0;
            m_valid <= 1'b0;
            m_pair <= 1'b0;
            m_triple <= 1'b0;
            m_quad <= 1'b0;
            update <= 1'b0;
        end
        else begin
            x_valid <= issue && !discard;
            x_pair <= issue_pair;
            x_triple <= issue_triple;
            x_quad <= issue_quad;
            m_valid <= x_valid && !kill_execute;
            m_pair <= x_pair;
            m_triple <= x_triple;
            m_quad <= x_quad;
            update <= resolve && (feedback.transfer || feedback.predicted);
        end
    end
    // Recovery needs the outcome immediately. Register the competing
    // training records in parallel so the late FP result only has to
    // select the PC and target on the following cycle.
    assign earlier = train_branch(h1.d, compare_taken, h1.target);
    assign feedback = train_compare ? earlier : later;
    always_ff @(posedge clk) begin
        choose_earlier <= train_compare;
        earlier_record <= earlier;
        later_record <= later;
    end
    assign train = choose_earlier ? earlier_record : later_record;

    logic h_cacheable;
    logic h_exception;
    value_t h_cause;
    value_t h_tval;
    logic misaligned;
    logic m_exception;
    value_t m_cause;
    value_t m_tval;

    // A disabled FP instruction is illegal before effective-address
    // checks. Writes to FS and frm serialize, so both are stable in M.
    assign encoded_rm = m_paired_math ? m1.d.insn[14:12] : m0.d.insn[14:12];
    assign m_rm = encoded_rm == 7 ? frm : encoded_rm;
    assign fp_illegal = m0.d.fp && (!fp_enabled || (m0.d.arithmetic && m_rm > 4));

    // Alignment faults precede address-range checks. A not-taken branch
    // ignores its target. Retry a younger misaligned transfer in this lane.
    assign m_cacheable = memory_map_pkg::is_reservable(m0.address);
    assign misaligned = (m0.d.insn[13:12] == 1 && m0.address[0]) ||
        (m0.d.insn[13:12] == 2 && |m0.address[1:0]) ||
        (m0.d.insn[13:12] == 3 && |m0.address[2:0]);
    always_comb begin
        m_exception = 1'b1;
        m_tval = 0;
        if (m0.d.fetch_fault) begin
            m_cause = INSTRUCTION_ACCESS_FAULT;
            m_tval = m0.d.pc;
        end
        else if (m0.d.illegal || fp_illegal) begin
            m_cause = ILLEGAL_INSTRUCTION;
            m_tval = m0.d.insn;
        end
        else if (m0.d.ecall) begin
            m_cause = ENVIRONMENT_CALL;
        end
        else if (m0.d.ebreak) begin
            m_cause = BREAKPOINT;
        end
        else if (m0.taken && m0.target[1]) begin
            m_cause = INSTRUCTION_MISALIGNED;
            m_tval = m0.target;
        end
        else if (m0.d.memory && misaligned) begin
            m_cause = m0.d.store ? STORE_MISALIGNED : LOAD_MISALIGNED;
            m_tval = m0.address;
        end
        else if ((m0.d.amo || m0.d.sc || m0.d.lr) && !m_cacheable) begin
            m_cause = m0.d.store ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;
            m_tval = m0.address;
        end
        else begin
            m_cause = 0;
            m_exception = 1'b0;
        end
    end

    always_ff @(posedge clk) begin
        if (!hold) begin
            h0 <= m0;
            h_early <= early_load && !annul_second;
            h_recent <= recent_load && !annul_second;
            if (m0.d.multiply) begin
                h0.result <= multiply_result;
            end
            else if (m0.d.count) begin
                h0.result <= count_result;
            end
            else if (recent_load) begin
                h0.result <= extend_load(recent_word, m0.address[1:0], m0.d.insn[14:12]);
            end
            else if (early_load && !m_quick) begin
                h0.result <= extend_load(early_word, m0.address[1:0], m0.d.insn[14:12]);
            end
            h1 <= m1;
            h2 <= m2;
            h3 <= m3;
            // A memory wait resumes at the resolved successor.
            if (m_defer_third) begin
                h2.taken <= branch_taken;
            end
            if (m_defer_fourth) begin
                h3.taken <= branch_taken;
            end
            h_triple <= keep_third && (!m_load_fold || quick_available);
            h_quad <= keep_fourth && (!m_load_fold || quick_available);
            h_compare <= m_compare;
            h_store_pair <= m_store_pair && !m0.miss && !retry_second;
            h_paired_math <= m_launch_math;
            h_speculative_fp <= m_speculative_fp;
            h_load_fold <= m_load_fold && m_pair && !m0.miss;
            h_pair <= m_pair && (m_reverse || (!m0.miss && !retry_second && (!m_load_fold || quick_available)));
            h_annul <= annul_second;
            h_reverse <= m_reverse;
            h_shadow <= m_shadow;
            h_cacheable <= m_cacheable;
            h_exception <= m_exception && !annul_second;
            fp_rm <= m_rm;
            h_cause <= m_cause;
            h_tval <= m_tval;
        end
        else if (h_load_fold) begin
            // On a refill or snoop stall the forwarded bits can be stale.
            // Keep the older partner of a second-slot load. In
            // either order refetch everything following the load.
            h_pair <= h_reverse;
            h_triple <= 1'b0;
            h_quad <= 1'b0;
        end
    end

    // The four 16-bit partial products are parallel. Only upper halves
    // require signed extension, independently for MULH, MULHSU and MULHU.
    logic signed [16:0] a_high;
    logic signed [16:0] b_high;
    logic signed [16:0] a_low;
    logic signed [16:0] b_low;
    logic signed [33:0] hh;
    logic signed [33:0] hl;
    logic signed [33:0] lh;
    logic signed [33:0] ll;
    logic [63:0] product;
    value_t factor_a;
    value_t factor_b;
    logic [1:0] mul_op;

    // Select the multiplying instruction in R. Registers hold a one-hot
    // bypass choice so X can drive all four DSP inputs in parallel.
    operand_t left;
    operand_t right;

    always_ff @(posedge clk) begin
        if (r0.multiply) begin
            left <= read_source(r0, 1'b0, 1'b0);
            right <= read_source(r0, 1'b1, 1'b0);
            mul_op <= r0.insn[13:12];
        end
        else begin
            left <= read_source(r1, 1'b0, 1'b1);
            right <= read_source(r1, 1'b1, 1'b1);
            mul_op <= r1.insn[13:12];
        end
    end
    assign factor_a = bypass(left, m0.result, m1.result, m2.result, m3.result, h0.result, w0);
    assign factor_b = bypass(right, m0.result, m1.result, m2.result, m3.result, h0.result, w0);

    // The high product has no weight below bit 32. When the other
    // input is also produced in this pair, take it from lane zero.
    assign low_product = {ll[31:16] + hl[15:0] + lh[15:0], ll[15:0]};
    always_comb begin
        addend = x_factor_left ? executed1.b : executed1.a;
        if (x_chain) begin
            addend = x_arithmetic ? executed0.a + executed0.b : first_logic;
        end
    end
    assign a_high = {factor_a[31] && mul_op != 3, factor_a[31:16]};
    assign b_high = {factor_b[31] && mul_op == 1, factor_b[31:16]};
    assign a_low = {1'b0, factor_a[15:0]};
    assign b_low = {1'b0, factor_b[15:0]};
    always_ff @(posedge clk) begin
        hh <= a_high * b_high;
        hl <= a_high * b_low;
        lh <= a_low * b_high;
        ll <= a_low * b_low;
    end
    assign product = {hh[31:0], ll[31:0]} + {{14{hl[33]}}, hl, 16'b0} + {{14{lh[33]}}, lh, 16'b0};
    assign multiply_result = m0.d.insn[13:12] == 0 ? product[31:0] : product[63:32];

    // Count and find a set bit within each byte in parallel. Combine the
    // four byte indices and partial counts in a second level.
    logic [3:0] pop[4];
    logic [3:0] hi[4];
    logic [3:0] lo[4];
    logic [5:0] population;
    logic [5:0] leading;
    logic [5:0] trailing;
    for (genvar i = 0; i < 4; i++) begin : counts
        always_comb begin
            pop[i] = 0;
            hi[i] = 8;
            lo[i] = 8;
            for (int j = 0; j < 8; j++) begin
                pop[i] = pop[i] + m0.a[8*i+j];
                if (m0.a[8*i+j]) begin
                    hi[i] = 4'(7 - j);
                end
                if (m0.a[8*i+7-j]) begin
                    lo[i] = 4'(7 - j);
                end
            end
        end
    end
    always_comb begin
        population = (pop[0] + pop[1]) + (pop[2] + pop[3]);
        leading = 32;
        trailing = 32;
        for (int i = 0; i < 4; i++) begin
            if (hi[i] != 8) begin
                leading = {2'(3 - i), hi[i][2:0]};
            end
            if (lo[3-i] != 8) begin
                trailing = {2'(3 - i), lo[3-i][2:0]};
            end
        end
    end
    always_comb begin
        case (m0.d.insn[21:20])
            0: begin
                count_result = {26'b0, leading};
            end

            1: begin
                count_result = {26'b0, trailing};
            end

            default: begin
                count_result = {26'b0, population};
            end
        endcase
    end

    logic data_valid;
    logic data_clean;
    logic data_ready;
    logic data_error;
    logic [63:0] data_read;
    value_t word_read;
    value_t load_result;
    logic div_request;
    logic div_ready;
    value_t quotient;
    logic interrupt;
    logic take_irq;
    value_t irq_cause;
    value_t mtvec;
    value_t mepc;
    value_t csr_value;
    logic csr_illegal;
    value_t cause;
    value_t tval;
    value_t wb_data;
    value_t successor;

    // Memory is non-speculative. A pending IRQ stops the operation before
    // it starts. Once held, it finishes or faults before any interrupt.
    assign take_irq = interrupt && !waiting;
    assign execute_head = h_valid && !h_annul && !h_exception && !take_irq;
    // Launch paired arithmetic at memory completion. If a load
    // faults, only arithmetic preceding the load survives the trap.
    // A store queues the pending destination on its completion edge.
    assign fp_valid = execute_head && (h_paired_math ?
        data_ready && (h_reverse || !data_error) : h0.d.fp);
    assign data_valid = execute_head && h0.d.memory;
    assign data_clean = execute_head && h0.d.clean;
    assign div_request = execute_head && h0.d.divide;
    assign hold = ((data_valid || data_clean) && !data_ready) || (div_request && !div_ready) || fp_stall;

    // In a reversed pair h1 is the older instruction. Its FP load
    // survives a synchronous fault on the second access. An interrupt
    // can precede both instructions only before the second access starts.
    assign write_speculative_fp = WIDE && h_reverse && h1.d.fp && h1.d.memory && (retire || partial);

    velocity_fregs #(.LOW_LATENCY(WIDE)) floating (
        .clk(clk), .n_rst(tile_n_rst),
        .read_insn(m_launch_math ? m1.d.insn : m0.d.insn), .hold(hold),
        .paired(h_paired_math), .companion(h1.d), .pair_ready(fp_pair_ready),
        .probe_store(m0.d.store), .probe_tag(m0.d.insn[24:20]),
        .extra_write(write_speculative_fp), .extra_loaded(h_speculative_fp),
        .d(h0.d), .operand(h0.a), .rm(fp_rm),
        .execute(fp_valid), .retire(retire), .loaded(data_read), .store_value(fp_store),
        .store_pending(fp_deferred), .completion(fp_completion),
        .completed_rd(fp_completed_rd), .completed_value(fp_completed_value),
        .integer_result(fp_result), .pending(fp_pending), .releasing(fp_releasing),
        .short_slot(short_slot), .stall(fp_stall), .raised(raised)
    );

    `PRISM_DCACHE_MODULE #(.DEDICATED(WIDE)) data_cache (
        .clk(clk), .n_rst(tile_n_rst), .early_address(early_address),
        .early_data(early_data), .early_sampled(early_sampled), .early_verified(early_verified),
        .x_address(x_address), .x_data(x_data), .x_ready(x_ready),
        .probe_address(m0.address),
        .valid(data_valid), .check_early(h_early && !waiting),
        .recent_hit(recent_hit), .recent_data(recent_data), .check_recent(h_recent && !waiting),
        .address(h0.address), .cacheable(h_cacheable),
        .size(h_store_pair ? 2'b11 : h0.d.insn[13:12]), .write(h0.d.store),
        .write_value(h0.d.fp ? fp_store : {h1.b, h0.b}),
        .defer_write(fp_deferred), .write_tag(h0.d.insn[24:20]), .completion(fp_completion),
        .completed_tag(fp_completed_rd), .completed_value(fp_completed_value),
        .lr(h0.d.lr), .sc(h0.d.sc), .amo(h0.d.amo), .amo_op(h0.d.insn[31:27]),
        .clear_reservation(trap), .read_value(data_read), .ready(data_ready),
        .store_room(store_room), .error(data_error), .ordered(ordered), .clean(data_clean), .drain(halted), .drained(drained),
        .cache_bus(cache_bus), .coherent(coherent)
    );

    velocity_divider #(.RADIX8(WIDE)) divider (
        .clk(clk), .n_rst(tile_n_rst), .request(div_request), .op(h0.d.insn[13:12]),
        .a(h0.a), .b(h0.b), .ready(div_ready), .value(quotient)
    );

    assign word_read = data_read[31:0];
    assign load_result = extend_load(word_read, h0.address[1:0], h0.d.insn[14:12]);

`ifndef SYNTHESIS
    function automatic logic valid_bypass(input execute_t lane);
        return (!lane.a.writeback || (w0_rd != 0 && w0_rd == lane.d.rs1)) &&
            (!lane.b.writeback || (w0_rd != 0 && w0_rd == lane.d.rs2));
    endfunction

    value_t issued_address;
    value_t expected_address;
    value_t repaired_pc;
    always_ff @(posedge clk) begin
        repaired_pc <= alternate_pc;
    end
    assign expected_address = x_reverse && !x_dual ? executed1.address : executed0.address;

    always_ff @(posedge clk) begin
        issued_address <= early_address;
    end

    // Check the full speculative sum even if different addresses hold
    // equal data. On a restart H can stall instead of accepting its
    // next bypass value, so the discarded X packet has stale sources.
    always @(posedge clk or negedge tile_n_rst) begin
        if (tile_n_rst && issue && !discard && r_reads && pointer && !literal_base) begin
            assert (x_safe);
        end
        if (tile_n_rst && x_reads && !x0.d.illegal && !redirect) begin
            assert (early_address == x_address);
        end
        if (tile_n_rst && x_valid && x_quick && !redirect && !x0.d.illegal) begin
            assert (quick_result == extend_load(quick_offset[2] ? early_data[63:32] : early_data[31:0],
                quick_offset[1:0], quick_kind));
            assert (issued_address == expected_address)
            else begin
                $fatal(1, "PC %08x speculative address %08x expected %08x",
                    x0.d.pc, issued_address, expected_address);
            end
        end
    end

    always @(posedge clk or negedge tile_n_rst) begin
        if (tile_n_rst && x_valid && !redirect) begin
            assert (valid_bypass(x0));
            if (x_pair) begin
                assert (valid_bypass(x1));
            end
            if (x_triple) begin
                assert (valid_bypass(x2));
            end
            if (x_quad) begin
                assert (x_triple && valid_bypass(x3));
                assert (!x_defer_third);
                assert (x_defer_fourth || depends(x3.d, x2.d.rd) == (x_fourth_fold || x_fourth_chain));
                if (x_fourth_fold || x_fourth_chain) begin
                    assert (!x_transform);
                end
            end
        end
        if (tile_n_rst && h_valid && h_shadow) begin
            assert (h_pair && !h_reverse && !h_annul && !h_exception && h0.d.rd == h1.d.rd);
            assert (coalesce(h0.d, h1.d));
        end
        if (tile_n_rst && x_valid && WIDE && x0.d.branch) begin
            assert ($onehot0({direct_order, reverse_order}));
            assert (x_repair == ((|direct_order || |reverse_order) && executed0.taken != x0.d.predicted));
        end
        if (tile_n_rst && m_valid && m_repaired && !retry_second && !retry_access) begin
            assert (m0.miss || (m_pair && m1.miss) || (m_triple && m2.miss));
            assert (repaired_pc == correction);
        end
        if (tile_n_rst && m_valid && (m_defer_third || m_defer_fourth)) begin
            assert (m_defer_third ? m_triple && !m_quad : m_quad);
            assert (tail_branch.d.branch && !tail_branch.d.imm[1] && !tail_branch.miss);
            assert ($onehot(left_sources) && $onehot(right_sources));
            assert (branch_miss == (branch_taken != tail_branch.d.predicted ||
                (branch_taken && tail_branch.d.guess != tail_branch.target)));
            if (depends(tail_branch.d, m0.d.rd)) begin
                assert (!late(m0.d) || (m_load_fold && m0.d.memory && !m0.d.store));
            end
        end
        if (tile_n_rst && m_valid && m_dual) begin
            assert (m_pair && m_reverse && !m0.miss && !m1.miss);
            if (m_triple) begin
                assert (!depends(m2.d, m0.d.rd) && (m_defer_third || !depends(m2.d, m1.d.rd)));
            end
            assert (pair_load(m1.d) && !m1.d.lr && !m0.d.lr);
            assert (pair_load(m0.d) || m0.d.insn[6:0] == riscv_pkg::STYPE);
            assert (!(|(fp_access(m1.d) & fp_access(m0.d))));
            assert (m1.d.rd == 0 || m1.d.rd != m0.d.rs1);
            if (store_bypass(m1.d, m0.d)) begin
                assert (m0.b == m1.result);
            end
        end
        if (tile_n_rst && h_valid && h_reverse && h_paired_math) begin
            assert (h_pair && h0.d.memory && !h_exception && h_cacheable);
            assert (h1.d.arithmetic && !h1.d.fp_integer);
            if (h0.d.store) begin
                assert (h0.d.fp && h0.d.insn[24:20] == h1.d.insn[11:7]);
                assert (fp_deferred && !data_error);
            end
        end
        if (tile_n_rst && write_speculative_fp) begin
            assert (h_pair && h1.d.memory && !h1.d.store && fp_enabled);
        end
        if (tile_n_rst && r_valid) begin
            assert (selected_mask[0] == fp_access(r0));
            if (r0.memory || r_second) begin
                assert (base_reg == (r0.memory ? r0.rs1 : r1.rs1));
                assert (displacement == (r0.memory ? r0.imm : r1.imm));
            end
            if (r_second) begin
                assert (selected_mask[1] == fp_access(r1));
                assert (pair_overlap == (|(fp_access(r0) & fp_access(r1))));
            end
        end
        if (tile_n_rst && data_valid && h_store_pair) begin
            assert (h_pair && h_cacheable && h0.address[2:0] == 0 && h1.address == h0.address + 4);
        end
        if (tile_n_rst && data_valid && h0.d.store && !h0.d.amo && !h0.d.sc) begin
            assert (store_room[0]);
        end
        if (tile_n_rst && retire && !waiting && (h_early || h_recent)) begin
            assert (h0.result == load_result)
            else begin
                $fatal(1, "PC %08x address %08x early value %08x committed %08x",
                    h0.d.pc, h0.address, h0.result, load_result);
            end
        end
    end
`endif

    always_comb begin
        wb_data = h0.result;
        if (h0.d.memory) begin
            wb_data = load_result;
        end
        else if (h0.d.fp_integer) begin
            wb_data = fp_result;
        end
        else if (h0.d.divide) begin
            wb_data = quotient;
        end
        else if (h0.d.csr) begin
            wb_data = csr_value;
        end
    end

    velocity_csrs #(.HART_ID(HART_ID)) csrs (
        .clk(clk), .n_rst(tile_n_rst), .soft_irq(soft_irq), .timer_irq(timer_irq),
        .external_irq(external_irq), .insn(h0.d.insn), .operand(h0.a),
        .csr(execute_head && h0.d.csr), .retire(retire || partial),
        .pair(h_pair && !h_annul && !trap), .triple(h_triple && !trap),
        .quad(h_quad && !trap), .mret(execute_head && h0.d.mret),
        .fp_retire((retire && h0.d.fp) || ((retire || partial) && h_paired_math) || write_speculative_fp),
        .raised(raised), .fp_enabled(fp_enabled), .frm(frm),
        .trap(trap), .trap_pc(h_reverse && take_irq ? h1.d.pc : h0.d.pc), .trap_cause(cause), .trap_value(tval),
        .illegal(csr_illegal), .value(csr_value), .mtvec(mtvec), .mepc(mepc),
        .interrupt(interrupt), .irq_cause(irq_cause), .wake(wake), .masked(masked)
    );

    always_comb begin
        trap = h_valid;
        cause = h_cause;
        tval = h_tval;
        if (take_irq) begin
            cause = irq_cause;
            tval = 0;
        end
        else if (!h_exception) begin
            if (h0.d.csr && csr_illegal) begin
                cause = ILLEGAL_INSTRUCTION;
                tval = h0.d.insn;
            end
            // Cache faults are reported only on an uncached or failed
            // refill completion. A stalled access cannot raise this error.
            else if (data_valid && data_error) begin
                cause = h0.d.store ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;
                tval = h0.address;
            end
            else begin
                trap = 1'b0;
            end
        end
    end
    assign retire = h_valid && !h_annul && !trap && !hold;
    // An interrupt precedes the whole group. A prediction miss in the
    // older lane annuls the younger operation, including its exceptions.
    // A synchronous fault in the younger lane preserves the older write.
    assign partial = h_valid && h_reverse && !take_irq && (trap || h_annul);
    assign invalidate = execute_head && h0.d.fence_i;
    // An unavailable sample suppresses all lanes after the load.
    // A second-slot load can feed only the third or fourth lane.
    logic replay_load;
    assign replay_load = h_load_fold && !(h_reverse ? h_triple : h_pair);
    assign restart = trap || (retire && !waiting &&
        (compare_miss || serial(h0.d) || replay_load));
    // A stall cancels an early load's dependent operation, so restart
    // after that load even when later instructions were independent.
    always_comb begin
        successor = following_pc(h0);
        if (h_quad && !h_load_fold) begin
            successor = following_pc(h3);
        end
        else if (h_triple && !h_load_fold) begin
            successor = following_pc(h2);
        end
        else if (h_pair && !h_reverse && !h_load_fold) begin
            successor = following_pc(h1);
        end
    end

    always_ff @(posedge clk or negedge tile_n_rst) begin
        if (!tile_n_rst) begin
            h_valid <= 1'b0;
            waiting <= 1'b0;
            redirect <= 1'b0;
            sleeping <= 1'b0;
            halted <= 1'b0;
            w0_rd <= '0;
            w1_rd <= '0;
            w2_rd <= '0;
            w3_rd <= '0;
        end
        else begin
            waiting <= hold;
            // Flush the speculative consumers just once on entry to a
            // wait. Fetch and decode can then refill the queue. A fault
            // on completion redirects again to the trap vector.
            redirect <= restart || (hold && !waiting);
            if (!hold) begin
                h_valid <= m_valid && !retry_access && !waiting && !restart && !redirect && !sleeping;
            end
            w0_rd <= retire && !h_shadow ? h0.d.rd : '0;
            w1_rd <= (retire && h_pair) || partial ? h1.d.rd : '0;
            w2_rd <= retire && h_triple ? h2.d.rd : '0;
            w3_rd <= retire && h_quad ? h3.d.rd : '0;
            if (execute_head && h0.d.wfi) begin
                sleeping <= !wake;
                halted <= stop_wfi && masked;
            end
            else if (wake && !halted) begin
                sleeping <= 1'b0;
            end
        end
    end
    always_ff @(posedge clk) begin
        w0 <= wb_data;
        w1 <= h1.result;
        w2 <= h2.result;
        w3 <= h3.result;
        if (trap) begin
            resume_pc <= mtvec;
        end
        else if (compare_valid) begin
            resume_pc <= h1.d.predicted ? h1.sequential : h1.target;
        end
        else if (h0.d.mret) begin
            resume_pc <= mepc;
        end
        else begin
            resume_pc <= successor;
        end
    end
endmodule
