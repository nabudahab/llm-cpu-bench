`include "core_uarch_pkg.vh"

// Commit adjacent loads, their sum and a dependent store on both
// pipelines. Check the store's pending tag, completion value, later
// read from the slow bank and bypass of a boxed single-precision load.
// Run: make sim source/core_tiles/velocity/core.toml BENCH=velocity_fregs_tb
module velocity_fregs_tb;
    import core_uarch_pkg::*;

    localparam logic [31:0] LOAD_A = 32'h0000_b087; // fld f1,0(x1)
    localparam logic [31:0] LOAD_B = 32'h0000_b107; // fld f2,0(x1)
    localparam logic [31:0] ADD_DOUBLE = 32'h0220_81d3; // fadd.d f3,f1,f2,rne
    localparam logic [31:0] STORE = 32'h0030_b027; // fsd f3,0(x1)
    localparam logic [31:0] LOAD_SINGLE = 32'h0000_a187; // flw f3,0(x1)
    localparam logic [63:0] SUM = 64'h4010_0000_0000_0000; // 4.0

    logic clk = 0;
    logic n_rst = 0;
    logic [31:0] read_insn;
    logic hold = 0;
    decoded_t d;
    logic paired = 0;
    decoded_t companion = '0;
    logic extra_write = 0;
    logic [63:0] extra_loaded = 0;
    logic probe_store = 0;
    logic [4:0] probe_tag = 0;
    logic [31:0] operand = 0;
    logic [2:0] rm = 0;
    logic execute = 0;
    logic retire = 0;
    logic [63:0] loaded;
    logic [63:0] store_value[2];
    logic [1:0] store_pending;
    logic [1:0] completion;
    logic [4:0] completed_rd[2];
    logic [63:0] completed_value[2];
    logic [1:0] stall;
    logic [4:0] raised[2];
    logic [1:0] seen;

    // Trial zero uses the shared pipeline. Trial one enables shorter paths.
    for (genvar i = 0; i < 2; i++) begin : trials
        velocity_fregs #(.LOW_LATENCY(i != 0)) dut (
            .stall(stall[i]), .store_pending(store_pending[i]), .store_value(store_value[i]),
            .raised(raised[i]), .completion(completion[i]), .completed_rd(completed_rd[i]),
            .completed_value(completed_value[i]), .pair_ready(), .short_slot(),
            .pending(), .releasing(), .integer_result(), .*
        );
    end

    always #5 clk = !clk;

    task automatic commit(input logic [31:0] bits, input logic [31:0] following);
        read_insn = following;
        d = '0;
        d.insn = bits;
        d.fp = 1;
        d.arithmetic = bits == ADD_DOUBLE;
        d.memory = bits != ADD_DOUBLE;
        d.store = bits == STORE;
        execute = 1;
        retire = 1;
        #1;
        assert (!stall);
        assert (!raised[0] && !raised[1]);
    endtask

    initial begin
        d = '0;
        seen = 0;
        read_insn = LOAD_A;
        repeat (2) begin
            @(negedge clk);
        end
        n_rst = 1;
        @(negedge clk);
        loaded = 64'h3ff8_0000_0000_0000; // 1.5
        commit(LOAD_A, LOAD_B);
        @(negedge clk);
        loaded = 64'h4004_0000_0000_0000; // 2.5
        commit(LOAD_B, ADD_DOUBLE);
        @(negedge clk);
        commit(ADD_DOUBLE, STORE);
        @(negedge clk);
        commit(STORE, STORE);
        assert (&store_pending);
        // Allow both add pipelines to drain before reading the sum.
        repeat (24) begin
            @(negedge clk);
            retire = 0;
            execute = 0;
            d = '0;
            for (int i = 0; i < 2; i++) begin
                assert (!raised[i]);
                if (completion[i]) begin
                    assert (!seen[i] && completed_rd[i] == 3 && completed_value[i] == SUM);
                    seen[i] = 1;
                end
            end
        end
        assert (&seen);
        commit(STORE, LOAD_SINGLE);
        assert (!store_pending && store_value[0] == SUM && store_value[1] == SUM);
        @(negedge clk);
        loaded = 64'h0000_0000_bf80_0000; // -1.0f with the upper half clear
        commit(LOAD_SINGLE, STORE);
        @(negedge clk);
        commit(STORE, 0);
        assert (!store_pending);
        for (int i = 0; i < 2; i++) begin
            assert (store_value[i] == 64'hffff_ffff_bf80_0000);
        end
        @(negedge clk);
        $display("PASS velocity_fregs_tb");
        $finish;
    end
endmodule
