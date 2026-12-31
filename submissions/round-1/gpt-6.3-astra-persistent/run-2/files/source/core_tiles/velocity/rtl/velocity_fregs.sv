`include "core_uarch_pkg.vh"
`include "velocity_float_pkg.vh"

// Floating-point register file and execution at the head of retirement.
// Present the instruction in read_insn one edge before d, then hold
// the operands while hold is high. Use pending at issue, two edges before
// the register read. An FP consumer can use a preceding short write
// or a releasing result on the same edge as its producer's write-back.
// store_pending marks a store waiting for a slow result. The matching
// completion arrives on the cycle after register writeback. Earlier
// completions with the same destination belong to older instructions.
// execute qualifies a legal instruction after IRQ arbitration. Hold it while
// stall is high. retire commits fast operations and successful loads.
// When pair_ready permits it, paired selects the independent arithmetic
// instruction in companion behind a load in d. Supply its instruction
// at the read edge. Qualify execute only at successful load completion.
// A consumer that issues just after release reads the arithmetic result
// on its write edge. Forward both write ports on a matching read.
// A consumer using short_slot must check pending again in X. The
// three-cycle path can reject operands after the issue decision.
// Asynchronous low n_rst on clk invalidates outstanding arithmetic.
// LOW_LATENCY selects shorter double adds and multiplies and the
// radix-eight FP divider, with an early fused single-precision result.
module velocity_fregs #(
    parameter bit LOW_LATENCY = 1'b1
) (
    input logic clk,
    input logic n_rst,
    input logic [31:0] read_insn,
    input logic hold,
    input core_uarch_pkg::decoded_t d,
    input logic paired,
    input core_uarch_pkg::decoded_t companion,
    output logic pair_ready,
    input logic [31:0] operand,
    input logic [2:0] rm,
    input logic execute,
    input logic retire,
    input logic [63:0] loaded,
    output logic [63:0] store_value,
    output logic store_pending,
    output logic completion,
    output logic [4:0] completed_rd,
    output logic [63:0] completed_value,
    output logic [31:0] integer_result,
    output logic [31:0] pending,
    output logic [31:0] releasing,
    output logic short_slot,
    output logic stall,
    output logic [4:0] raised
);
    import velocity_float_pkg::*;
    typedef logic [4:0] index_t;

    // Independent banks allow a short operation and an older arithmetic
    // result to write on the same edge. latest selects the live copy.
    (* ram_style = "distributed" *) float_t fast[32];
    (* ram_style = "distributed" *) float_t slow[32];
    logic [31:0] latest;
    logic [31:0] live; // from arithmetic acceptance through writeback
    index_t rd;
    index_t math_rd;
    logic [31:0] math_insn;
    float_t a;
    float_t b;
    float_t c;
    float_t direct;
    logic [31:0] direct_integer;
    float_t immediate;
    flags_t direct_flags;
    logic fast_write;
    logic publish; // previous short write reaches LUTRAM
    index_t write_index;
    float_t write_value;
    logic request;
    logic ready;
    logic accepted;
    logic int_pending;
    logic complete;
    index_t destination;
    logic to_int;
    float_t result;
    flags_t flags;
    logic slow_write;
    logic launch_release;
    logic release_fp;
    index_t release_rd;
    index_t due_rd[2];
    logic [1:0] due;
    logic [2:0] use_fast;
    logic [2:0] use_slow;
    float_t input_a;
    float_t input_b;
    float_t input_c;

    function automatic float_t read_reg(input index_t index);
        if (slow_write && index == destination) begin
            return result;
        end
        if (publish && index == write_index) begin
            return write_value;
        end
        return latest[index] ? slow[index] : fast[index];
    endfunction

    // The immediate port takes the load, including its bypass to the
    // following instruction. Only the arithmetic port can outlive H.
    assign rd = d.insn[11:7];
    assign math_rd = math_insn[11:7];
    // The release arrives three edges ahead of the write. At the
    // second intervening edge the consumer enters H. Capture the mux
    // control there so the execution inputs need only a data select.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            due <= '0;
        end
        else begin
            due <= {due[0], release_fp || launch_release};
        end
    end

    function automatic logic [2:0] matches_source(input index_t index);
        return {read_insn[31:27] == index, read_insn[24:20] == index, read_insn[19:15] == index};
    endfunction
    function automatic float_t forwarded(input float_t saved, input int source);
        if (use_slow[source]) begin
            return result;
        end
        if (use_fast[source]) begin
            return write_value;
        end
        return saved;
    endfunction

    assign input_a = forwarded(a, 0);
    assign input_b = forwarded(b, 1);
    assign input_c = forwarded(c, 2);
    always_ff @(posedge clk) begin
        due_rd[0] <= launch_release ? math_rd : release_rd;
        due_rd[1] <= due_rd[0];
        use_slow <= (!hold && due[1]) ? matches_source(due_rd[1]) : '0;
        use_fast <= (!hold && fast_write) ? matches_source(rd) : '0;
        if (!hold) begin
            // Resolve pairing before H so the reservation check starts
            // directly from the operation bits on the next cycle.
            math_insn <= read_insn;
            a <= read_reg(read_insn[19:15]);
            b <= read_reg(read_insn[24:20]);
            c <= read_reg(read_insn[31:27]);
        end
        else if (d.fp || paired) begin
            // A divide or memory stall can outlast the bypass cycle.
            a <= input_a;
            if (d.store && slow_write && d.insn[24:20] == destination) begin
                b <= result;
            end
            else begin
                b <= input_b;
            end
            c <= input_c;
        end
    end
    assign store_value = input_b;
    assign store_pending = d.fp && d.store && live[d.insn[24:20]] && !use_slow[1];

    // Register the result bus to the store queue. Queue entries start
    // listening on the edge after insertion, so back-to-back producers
    // can reuse the same destination.
    always_ff @(posedge clk) begin
        completion <= slow_write;
        completed_rd <= destination;
        completed_value <= result;
    end

    velocity_float_fast simple_operation (
        .insn(d.insn), .operand(operand), .a(input_a), .b(input_b), .result(direct),
        .integer_result(direct_integer), .flags(direct_flags)
    );

    assign request = execute && (d.arithmetic || paired) && !int_pending;
    assign accepted = request && ready;
    velocity_float #(.LOW_LATENCY(LOW_LATENCY)) arithmetic (
        .clk(clk), .n_rst(n_rst), .valid(request), .ready(ready),
        .insn(math_insn), .pair_ready(pair_ready), .operand(operand), .rm(rm), .a(input_a), .b(input_b), .c(input_c),
        .short_slot(short_slot), .launch_release(launch_release),
        .release_fp(release_fp), .release_rd(release_rd), .release_mask(releasing),
        .complete(complete), .destination(destination), .to_int(to_int),
        .result(result), .flags(flags)
    );

    // A conversion to a GPR keeps H until writeback. Other arithmetic
    // retires when accepted and contributes flags when the result arrives.
    assign stall = execute && d.arithmetic && (d.fp_integer ? !(complete && to_int) : !ready);
    assign integer_result = d.arithmetic ? result[31:0] : direct_integer;
    assign slow_write = complete && !to_int;
    assign fast_write = retire && d.fp && !d.fp_integer && !d.arithmetic && !d.store;
    assign raised = (complete ? flags : 5'd0) |
        ((retire && d.fp && !d.arithmetic && !d.memory) ? direct_flags : 5'd0);
    always_comb begin
        immediate = direct;
        if (d.memory) begin
            immediate = d.insn[12] ? loaded : {32'hffff_ffff, loaded[31:0]};
        end
    end

    // Keep the BRAM output and the compare/minimum paths off the
    // LUTRAM write port. A simultaneous read sees the published value.
    always_ff @(posedge clk) begin
        write_index <= rd;
        write_value <= immediate;
        if (publish) begin
            fast[write_index] <= write_value;
        end
        if (slow_write) begin
            slow[destination] <= result;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            int_pending <= 1'b0;
            pending <= '0;
            live <= '0;
            latest <= '0;
            publish <= 1'b0;
        end
        else begin
            publish <= fast_write;
            if (complete && to_int) begin
                int_pending <= 1'b0;
            end
            if (release_fp) begin
                pending[release_rd] <= 1'b0;
            end
            if (slow_write) begin
                latest[destination] <= 1'b1;
                live[destination] <= 1'b0;
            end
            if (accepted && d.fp_integer) begin
                int_pending <= 1'b1;
            end
            if (accepted && !d.fp_integer) begin
                // A three-cycle operation announces its write on this
                // same edge. live still covers its full execution.
                pending[math_rd] <= !launch_release;
                live[math_rd] <= 1'b1;
            end
            if (publish) begin
                latest[write_index] <= 1'b0;
            end
        end
    end

`ifndef SYNTHESIS
    function automatic logic [2:0] matches_current(input index_t index);
        return {math_insn[31:27] == index, math_insn[24:20] == index, math_insn[19:15] == index};
    endfunction

    logic [31:0] used;
    assign used = core_uarch_pkg::fp_access(d) | (paired ? core_uarch_pkg::fp_access(companion) : 0);

    // Check scheduling against the complete lifetime of each result.
    always @(posedge clk) begin
        if (n_rst) begin
            if (slow_write) begin
                assert (live[destination]);
            end
            if (execute) begin
                assert (math_insn == (paired ? companion.insn : d.insn));
            end
            if (execute && !store_pending) begin
                if (paired) begin
                    assert (accepted && retire && d.memory && !d.store);
                    assert (companion.arithmetic && !companion.fp_integer);
                    assert (!(|(core_uarch_pkg::fp_access(d) & core_uarch_pkg::fp_access(companion))));
                end
                if (|use_slow) begin
                    assert (slow_write && use_slow == matches_current(destination));
                end
                if (|use_fast) begin
                    assert (publish && use_fast == matches_current(write_index));
                end
                if (slow_write) begin
                    assert ((used & live & ~(32'd1 << destination)) == 0);
                    if (|(used & live)) begin
                        assert (use_slow == matches_current(destination));
                    end
                end
                else begin
                    assert ((used & live) == 0);
                end
            end
        end
        if (n_rst && complete && to_int) begin
            assert (int_pending && retire);
        end
    end
`endif
endmodule
