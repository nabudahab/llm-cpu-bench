`include "fp_channel_pkg.vh"

// CLIENTS synchronous tiles share one F/D pipeline. Client zero connects
// directly when selected. Other clients have one request slot each and
// register the reply before forwarding it to the tile.
// Requests and responses follow cache_fabric_if.vh. Each reply is a pulse
// in clk. Asynchronous active-low n_rst cancels queued and executing work.
module fp_arbiter #(
    parameter int CLIENTS = 4
) (
    input logic clk,
    input logic n_rst,
    input fp_channel_pkg::fp_request_t [CLIENTS-1:0] requests,
    output fp_channel_pkg::fp_response_t [CLIENTS-1:0] responses
);
    import fp_channel_pkg::*;

    typedef logic [CLIENTS-1:0] mask_t;
    mask_t waiting;
    mask_t priority_mask;
    mask_t next_priority;
    mask_t next_waiting;
    // Select in cyclic order by searching the suffix and then the full ring.
    typedef logic [2*CLIENTS-1:0] ring_t;
    ring_t choices;
    ring_t first;
    (* max_fanout = 48 *) mask_t grant;
    operands_t [CLIENTS-1:0] candidates;
    operands_t packet;
    fp_response_t pipeline;
    logic dispatch;
    logic push;

    // Floating-point results stay in dispatch order. A tag survives
    // through complete, including cycles that return an integer too.
    // The pipeline has 16 stages and stops issue during division.
    typedef logic [4:0] index_t;
    mask_t owners[32];
    index_t head;
    index_t tail;
    index_t next_head;
    mask_t active_owner;
    mask_t integer_owner;

    // Compute the grant while each new packet enters its queue.
    // The operand mux starts with registered selects. Client zero
    // can dispatch directly if the previous edge left no requests.
    assign next_priority = dispatch ? ~(grant | (grant - mask_t'(1))) : priority_mask;
    assign choices = {next_waiting, next_waiting & next_priority};
    assign first = choices & (~choices + ring_t'(1));
    assign dispatch = pipeline.ready && (!grant[0] || requests[0].valid);
    assign push = dispatch && packet.fp_write;

    // Select registered requests separately so the direct client's
    // result bypass crosses only the final choice before the multiplier.
    (* keep = "true" *) operands_t queued_inputs;
    always_comb begin
        queued_inputs = '0;
        for (int h = 1; h < CLIENTS; h++) begin
            queued_inputs |= candidates[h] & {$bits(operands_t){grant[h]}};
        end
    end
    assign packet = queued_inputs | (candidates[0] & {$bits(operands_t){grant[0]}});

    mask_t early;
    mask_t complete;
    fp_response_t reply;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            early <= '0;
            complete <= '0;
        end
        else begin
            early <= pipeline.early ? integer_owner : '0;
            complete <= pipeline.complete ? active_owner : '0;
        end
    end

    always_ff @(posedge clk) begin
        reply <= pipeline;
    end

    // Client zero holds its operands through dispatch. Record a
    // blocked request for arbitration without extending its data path.
    assign candidates[0] = requests[0].data;
    assign next_waiting[0] = requests[0].valid && !responses[0].ready;

    always_comb begin
        responses[0] = pipeline;
        responses[0].ready = grant[0] && pipeline.ready;
        responses[0].early = pipeline.early && integer_owner[0];
        responses[0].complete = pipeline.complete && active_owner[0];
    end

    for (genvar h = 1; h < CLIENTS; h++) begin : client
        logic accept;
        operands_t queued;

        assign candidates[h] = queued;
        assign accept = requests[h].valid && !waiting[h];

        assign next_waiting[h] = accept || (waiting[h] && !(grant[h] && pipeline.ready));

        always_ff @(posedge clk) begin
            if (accept) begin
                queued <= requests[h].data;
            end
        end

        always_comb begin
            responses[h] = reply;
            responses[h].ready = !waiting[h];
            responses[h].early = early[h];
            responses[h].complete = complete[h];
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            waiting <= '0;
            grant <= mask_t'(1);
            priority_mask <= '0;
            head <= '0;
            tail <= '0;
        end
        else begin
            waiting <= next_waiting;
            grant <= |next_waiting ? first[CLIENTS-1:0] | first[2*CLIENTS-1:CLIENTS] : mask_t'(1);
            priority_mask <= next_priority;
            if (push) begin
                tail <= tail + 1'b1;
            end
            head <= next_head;
        end
    end

    // Read the next tag before dispatching the result. When the last
    // tag leaves, a simultaneous push supplies the next owner directly.
    // An empty queue ignores active_owner until a push.
    assign next_head = head + index_t'(pipeline.complete);
    always_ff @(posedge clk) begin
        active_owner <= next_head == tail ? grant : owners[next_head];
        if (push) begin
            owners[tail] <= grant;
        end
        // Comparisons return in one cycle. A word conversion blocks
        // further dispatch through the cycle before its response.
        if (dispatch && !packet.fp_write) begin
            integer_owner <= grant;
        end
    end

    forge_fpu fpu (
        .clk, .n_rst, .valid(dispatch), .ready(pipeline.ready),
        .instruction(packet.instruction), .rounding(packet.rounding),
        .operand_a(packet.a), .operand_b(packet.b), .operand_c(packet.c),
        .integer_a(packet.integer_a), .early(pipeline.early),
        .early_result(pipeline.early_result), .early_flags(pipeline.early_flags),
        .complete(pipeline.complete), .destination(pipeline.destination),
        .result(pipeline.result), .flags(pipeline.flags)
    );

`ifndef SYNTHESIS
    logic integer_pending;
    always_ff @(posedge clk or negedge n_rst) begin
        // The first clock edge can coincide with reset assertion.
        // Check the grant only after observing reset deasserted.
        if (n_rst) begin
            assert ($onehot(grant));
            assert (|waiting ? |(grant & waiting) : grant[0]);
            assert (!waiting[0] || requests[0].valid);
            assert (!pipeline.complete || head != tail);
            if (pipeline.complete) begin
                assert (active_owner == owners[head]);
            end
            assert (!push || tail + 5'd1 != head);
            assert (!pipeline.early || integer_pending);
            assert (!dispatch || packet.fp_write || !integer_pending || pipeline.early);
            integer_pending <= (integer_pending && !pipeline.early) || (dispatch && !packet.fp_write);
        end
        else begin
            integer_pending <= 1'b0;
        end
    end
`endif
endmodule
