    // Local enables bypass the common exception mux. Check each
    // against the retirement of its instruction, even on a squash.
    always @(posedge clk or negedge n_rst) begin
        if (n_rst && active) begin
            if (system_commit !== (commit && m[0].system_op)) begin
                $fatal(1, "SYSTEM retirement mismatch at %h", m[0].fetch.pc);
            end
            if (arithmetic_start !== (commit && m[0].pipelined)) begin
                $fatal(1, "Arithmetic retirement mismatch at %h", m[0].fetch.pc);
            end
            if ((fp_request && fp_ready && !fp_fault) !==
                    (commit && m[0].fp_compute && !m[0].pipelined)) begin
                $fatal(1, "Serial FP retirement mismatch at %h", m[0].fetch.pc);
            end
        end
    end

    // Except for trap entry and MRET, every restart resumes after
    // the youngest surviving instruction. This includes replays that
    // discard a younger control transfer or stale prediction.
    always @(posedge clk or negedge n_rst) begin
        word_t expected_pc;
        expected_pc = result[0].next_pc;
        if (triple) begin
            expected_pc = result[2].next_pc;
        end
        else if (dual) begin
            expected_pc = result[1].next_pc;
        end
        if (n_rst && restart && commit && !returning && destination !== expected_pc) begin
            $fatal(1, "Restart at %h expected %h, got %h", m[0].fetch.pc, expected_pc, destination);
        end
    end

    // A denied atomic request must keep sampling its beat so the
    // eventual grant sees stores from intervening cycles.
    always @(posedge clk or negedge n_rst) begin
        if (n_rst && coherent.parallel_request.valid && coherent.parallel_request.atomic &&
                !coherent.parallel_reply.grant &&
                coherent.lookahead_address[31:3] !== coherent.parallel_request.address[31:3]) begin
            $fatal(1, "Atomic retry left beat %h for %h",
                coherent.parallel_request.address, coherent.lookahead_address);
        end
    end

    // The first deferred slot produces a value. A second must have
    // one matching integer input and a supported transformation.
    // A redirect blocks issue. Until the squash edge the execute
    // tag still names the destination of the younger instruction.
    for (genvar lane = 1; lane <= 2; lane++) begin : check_mask
        always @(posedge clk or negedge n_rst) begin
            if (n_rst && x_valid[lane] && x_deferred[lane] && |x_deferred[lane-1:0]) begin
                if (!x[lane].insn.mask_source || x[lane].insn.rs1 == 0 ||
                        x[lane].insn.rs1 != x[late_lane].insn.rd || x[lane].insn.rs2 != 0 ||
                        x_rd[late_lane] != x[late_lane].insn.rd ||
                        (x_extend && late_lane == 1)) begin
                    $fatal(1, "Invalid dependent mask at %h", x[lane].insn.fetch.pc);
                end
            end
        end
    end

    // Capture effects at retirement, including stores accepted into the
    // buffer. Writeback supplies register values, including high products.
    datapath_report_pkg::retirement_t [2:0] ordered;
    datapath_report_pkg::retirement_t [2:0] response;
    datapath_report_pkg::retirement_t [2:0] completed;
    logic [63:0] sequence_number;
    logic [2:0] event_valid;
    assign event_valid = {triple, dual || second_trap, commit || enter};
    byte_mask_t effect_mask;
    beat_t store_value;
    beat_t read_value;

    function automatic beat_t keep_bytes(input beat_t data, input byte_mask_t mask);
        for (int i = 0; i < BEAT_BYTES; i++) begin
            keep_bytes[8*i+:8] = data[8*i+:8] & {8{mask[i]}};
        end
    endfunction

    // An upper word moves down four lanes in the retirement format.
    // An aligned doubleword already starts at lane zero.
    assign effect_mask = combined_beat ? 8'h0f : (address[2] ? {4'b0, lanes[7:4]} : lanes);
    // A floating store can post its address with an early result or
    // a completion. Report the payload the buffer takes in response.
    always_comb begin
        store_value = address[2] ? {32'b0, write_data[63:32]} : write_data;
        if (m[0].atomic) begin
            store_value = {32'b0, coherent.parallel_reply.replacement};
        end
        else if (defer_store && waiting[1]) begin
            store_value = {32'hffff_ffff, early_value};
        end
        else if (defer_store) begin
            store_value = double_complete ? double_result : single_result;
        end
    end
    assign read_value = address[2] ? {32'b0, read_data[63:32]} : read_data;

    always_comb begin
        ordered = '0;
        for (int lane = 0; lane < 3; lane++) begin
            if (event_valid[lane]) begin
                ordered[lane].valid = 1'b1;
                ordered[lane].order = sequence_number + 64'(lane);
                ordered[lane].pc = m[lane].fetch.pc;
                ordered[lane].instruction = m[lane].fetch.instruction;
                ordered[lane].pc_after = result[lane].next_pc;
                if ((commit || (second_trap && lane == 0)) && m[lane].rd != 0) begin
                    ordered[lane].rd_write = 1'b1;
                    ordered[lane].rd = m[lane].rd;
                end
            end
        end
        if (enter) begin
            ordered[{1'b0, second_trap}].trap = 1'b1;
            ordered[{1'b0, second_trap}].cause = cause;
            ordered[{1'b0, second_trap}].pc_after = mtvec;
            if (m_interrupt || m[0].fetch.fault) begin
                ordered[0].instruction = '0;
            end
        end
        else if (commit) begin
            ordered[0].halt = terminal;
            if (returning) begin
                ordered[0].pc_after = mepc;
            end
            // Two instructions that share a beat still retire with
            // separate word addresses and four-byte effects.
            if (combined_beat) begin
                ordered[1].memory_completed = 1'b1;
                ordered[1].memory_address = address ^ 32'd4;
                if (memory_load) begin
                    ordered[1].read_mask = effect_mask;
                    ordered[1].read_value = {32'b0, other_word};
                end
                else begin
                    ordered[1].write_mask = effect_mask;
                    ordered[1].write_value = {32'b0, other_payload};
                end
            end
            if (memory_op && (!second_memory || dual)) begin
                ordered[{1'b0, second_memory}].memory_completed = 1'b1;
                ordered[{1'b0, second_memory}].memory_address = address;
                if (memory_load) begin
                    ordered[{1'b0, second_memory}].read_mask = effect_mask;
                    ordered[{1'b0, second_memory}].read_value = keep_bytes(read_value, effect_mask);
                end
                if (memory_store && !(m[0].atomic && atomic_op == SC && sc_failed)) begin
                    ordered[{1'b0, second_memory}].write_mask = effect_mask;
                    ordered[{1'b0, second_memory}].write_value = keep_bytes(store_value, effect_mask);
                end
            end
        end
        completed = response;
        for (int lane = 0; lane < 3; lane++) begin
            if (response[lane].rd_write) begin
                completed[lane].rd_value = value[lane];
            end
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            sequence_number <= '0;
            response <= '0;
            report.retired <= '0;
        end
        else begin
            sequence_number <= sequence_number + 64'(count) + 64'(enter);
            response <= ordered;
            report.retired <= completed;
        end
    end
