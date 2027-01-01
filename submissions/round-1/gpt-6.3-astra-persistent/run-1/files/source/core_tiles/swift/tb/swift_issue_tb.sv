`timescale 1ns/1ps
`include "core_uarch_pkg.vh"

// Drive three issue slots with synthetic decoded operands. Exercise
// the register file against a single logical array, then vary pipeline
// destinations and producer readiness to check priority and interlocks.
// Run: make sim configs/swift.toml BENCH=swift_issue_tb.sv
module swift_issue_tb;
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic clk = 0;
    logic n_rst = 0;
    logic enable = 0;
    logic [2:0] available = 0;
    decoded_t [2:0] head;
    regidx_t [2:0] x_rd;
    regidx_t [2:0] m_rd;
    regidx_t [2:0] p_rd;
    logic [2:0] x_late = 0;
    logic x_mul_high = 0;
    logic [2:0] x_index = 0;
    logic m_mul_high = 0;
    result_t [2:0] wb;
    logic [1:0] take;
    logic [2:0] issue;
    logic [2:0] deferred;
    issued_t packet[3];

    word_t model[32];

    always #5 clk = !clk;

    decoded_t queue[3];
    result_t writeback[3];
    regidx_t execute[3];
    regidx_t memory[3];
    regidx_t response[3];

    // Model the queue and the four pipeline stages driving the
    // combinational read and bypass on the same edge.
    for (genvar lane = 0; lane < 3; lane++) begin : sources
        always_ff @(posedge clk) begin
            queue[lane] <= head[lane];
            writeback[lane] <= wb[lane];
            execute[lane] <= x_rd[lane];
            memory[lane] <= m_rd[lane];
            response[lane] <= p_rd[lane];
        end
    end
    swift_issue dut (
        .head(queue), .wb(writeback), .x_rd(execute), .m_rd(memory), .p_rd(response), .*
    );

    task automatic check(input logic [1:0] expected, input logic [2:0] late);
        @(negedge clk);
        if (take != expected || issue !== {expected == 3, expected >= 2, expected != 0} || (deferred & issue) !== late) begin
            $fatal(1, "Issue %b take %d deferred %b expected %0d deferred %b", issue, take, deferred, expected, late);
        end
    endtask

    initial begin
        for (int i = 0; i < 32; i++) begin
            model[i] = 0;
        end
        for (int lane = 0; lane < 3; lane++) begin
            head[lane] = '0;
            x_rd[lane] = 0;
            m_rd[lane] = 0;
            p_rd[lane] = 0;
            wb[lane] = '0;
        end
        @(negedge clk);
        n_rst = 1;
        // Read alongside all three writes, including WAW and x0 collisions.
        repeat (4096) begin
            for (int lane = 0; lane < 3; lane++) begin
                wb[lane].rd = 5'($urandom());
                wb[lane].value = $urandom();
                if (wb[lane].rd != 0) begin
                    model[wb[lane].rd] = wb[lane].value;
                end
                head[lane].rs1 = wb[lane].rd;
                head[lane].rs2 = 5'($urandom());
            end
            @(negedge clk);
            for (int lane = 0; lane < 3; lane++) begin
                if (packet[lane].a !== model[head[lane].rs1] || packet[lane].b !== model[head[lane].rs2]) begin
                    $fatal(1, "Lane %0d x%0d and x%0d gave %h and %h expected %h and %h",
                        lane, head[lane].rs1, head[lane].rs2, packet[lane].a, packet[lane].b,
                        model[head[lane].rs1], model[head[lane].rs2]);
                end
            end
        end
        for (int lane = 0; lane < 3; lane++) begin
            wb[lane] = '0;
            head[lane] = '0;
            head[lane].first = 1;
            head[lane].second = 1;
            head[lane].simple = 1;
        end
        available = 3;
        head[0].rd = 3;
        head[0].rs1 = 1;
        head[1].rs1 = 3;
        check(0, 0);
        enable = 1;
        check(2, 2'b10); // dependent ALU uses the late slot
        head[1].needs_late_alu = 1;
        head[1].rs2 = 3;
        check(2, 2'b10); // Both inputs can take lane zero's result.
        head[1].needs_late_alu = 0;
        head[1].rs2 = 0;

        // All nine pending destinations can name the same GPR. Removing
        // the younger writer exposes the one before it.
        for (int lane = 0; lane < 3; lane++) begin
            x_rd[lane] = 1;
            m_rd[lane] = 1;
            p_rd[lane] = 1;
        end
        x_late = 2'b10;
        check(1, 1); // no room for a second dependent ALU
        if (packet[0].select_a !== select_t'({3'b100, 3'b000, 3'b000, 1'b0})) begin
            $fatal(1, "Younger execute producer lost priority");
        end
        x_mul_high = 1;
        check(0, 0);
        x_mul_high = 0;
        x_late = 0;
        x_rd[1] = 0;
        x_rd[2] = 0;
        check(2, 2'b10);
        if (packet[0].select_a.memory != 1) begin
            $fatal(1, "Older execute producer lost priority");
        end
        x_rd[0] = 0;
        m_mul_high = 1;
        check(0, 0);
        m_mul_high = 0;
        check(2, 2'b10);
        if (packet[0].select_a.response != 4) begin
            $fatal(1, "Younger memory producer lost priority");
        end
        m_rd[0] = 0;
        m_rd[1] = 0;
        m_rd[2] = 0;
        check(2, 2'b10);
        if (packet[0].select_a.writeback != 4) begin
            $fatal(1, "Younger response producer lost priority");
        end

        // A third operation can depend on either early producer.
        // Competing users of the late ALU split at the second use.
        available = 7;
        head[1].rd = 6;
        check(3, 3'b010);
        head[2].rs1 = 6;
        check(2, 3'b010);
        // Lane two can mask lane one's late result. A second mask
        // after a masked producer instead starts another group.
        head[2].mask_source = 1;
        check(3, 3'b110);
        head[0].needs_late_alu = 1;
        head[1].mask_source = 1;
        check(2, 3'b011);
        head[1].mask_source = 0;
        head[1].rs1 = 0;
        head[2].rs1 = 3;
        check(3, 3'b101);
        head[2].rs1 = 6;
        check(2, 3'b001);
        head[0].needs_late_alu = 0;
        head[2].mask_source = 0;
        head[2].rs2 = 3;
        check(3, 3'b100);
        head[2].needs_late_alu = 1;
        check(3, 3'b100);
        head[1].needs_late_alu = 1;
        check(2, 3'b010);
        head[1].needs_late_alu = 0;
        head[2].needs_late_alu = 0;
        // A stale taken prediction on a dependent ordinary word
        // prevents simple issue. Its operands still need forwarding.
        head[2].simple = 0;
        head[2].first = 0;
        head[2].fetch.predicted = 1;
        check(2, 0);
        head[2].fetch.predicted = 0;
        head[2].branch = 1;
        head[2].control = 1;
        check(3, 0);
        head[1].simple = 0;
        head[1].control = 1;
        head[1].branch = 1;
        check(2, 0);
        head[1].control = 0;
        head[1].branch = 0;
        head[1].simple = 1;
        head[1].rs1 = 3;
        head[1].rd = 0;
        available = 3;

        // Only a zero-displacement access can use a preceding late
        // register sum directly as its effective address.
        head[0].load = 1;
        head[0].simple = 0;
        head[0].second = 0;
        head[0].ordinary_memory = 1;
        x_rd[0] = 1;
        x_late = 1;
        x_index = 1;
        check(1, 0);
        if (!packet[0].use_index) begin
            $fatal(1, "Lost a forwarded address");
        end
        // The dependent extension can produce a second result
        // alongside the load. An ordinary dependent ALU must wait.
        head[1].extend_source = 1;
        check(2, 2'b10);
        head[1].extend_source = 0;
        head[0].imm = 4;
        check(0, 0);
        // Two opposite halves can share a beat. A writeback to the
        // base can inhibit the next candidate even if the memory
        // calculation itself would have to wait for a bypass.
        x_late = 0;
        x_index = 0;
        for (int lane = 0; lane < 2; lane++) begin
            x_rd[lane] = 0;
            p_rd[lane] = 0;
            head[lane] = '0;
            head[lane].ordinary_memory = 1;
            head[lane].first = 1;
            head[lane].store = 1;
            head[lane].rs1 = 9;
            head[lane].imm = lane * 4;
            head[lane].fetch.instruction[14:12] = SW;
        end
        wb[0].rd = 9;
        wb[0].value = 8;
        @(negedge clk);
        wb[0].value = 12;
        check(2, 0);
        wb[0].value = 16;
        check(1, 0);
        wb[0].rd = 0;
        check(2, 0);
        head[1].imm = 8;
        check(1, 0);
        head[1].imm = 4;
        head[0].store = 0;
        head[0].load = 1;
        check(1, 0);
        head[1].store = 0;
        head[1].load = 1;
        check(2, 0);
        head[0].rd = 9;
        check(1, 0);
        // A third branch can accompany two loads only if it has
        // no dependence on either result.
        head[0].rd = 6;
        head[1].rd = 7;
        head[2] = '0;
        head[2].second = 1;
        head[2].control = 1;
        head[2].branch = 1;
        available = 7;
        check(3, 0);
        head[2].rs1 = 7;
        check(2, 0);
        head[2].rs1 = 6;
        check(2, 0);
        head[2].rs1 = 0;
        head[1].fetch.predicted = 1;
        check(2, 0);

        n_rst = 0;
        #1;
        if (packet[0].a != 0 || packet[1].a != 0 || packet[2].a != 0) begin
            $fatal(1, "Reset exposed a stale register");
        end
        $display("PASS swift_issue_tb");
        $finish;
    end
endmodule
