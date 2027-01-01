`include "coherent_bus_if.vh"
`include "cache_fabric_if.vh"

// Memory stage adapter for the parallel RAM and blocking MMIO/ROM ports.
// Present lookahead_address one clk edge before valid. Hold the request
// through ready. Repeat the read address while a posted store blocks a
// load or an atomic instruction waits for its grant.
// A word or doubleword store can assert defer_data until its data
// arrives. If accepted while deferred, put the value in the low bits
// of response_data one cycle later. Otherwise drop defer_data when
// write_data becomes available and hold that payload through ready.
// Sample read_data with ready and no fault. A store can complete locally
// before its grant. Use ready for speculative RAM loads too. Wait for
// posted to clear before invalidation. See coherent_bus_if.vh for next_store.
// Asynchronous low n_rst discards the buffered store and resets the fabric.
module parallel_access (
    input logic clk,
    input logic n_rst,
    input logic [31:0] lookahead_address,
    input logic next_store,
    input logic valid,
    input logic in_ram,
    input logic store,
    input logic atomic,
    input logic [4:0] operation,
    input logic [31:0] address,
    input logic [63:0] write_data,
    input logic defer_data,
    input logic [63:0] response_data,
    input logic [7:0] lanes,
    output logic ready,
    output logic posted,
    output logic fault,
    output logic sc_failed,
    output logic [63:0] read_data,
    cache_fabric_if.dcache cache_bus,
    coherent_bus_if.cache coherent
);
    import coherence_pkg::*;

    parallel_request_t current;
    parallel_request_t saved;
    parallel_request_t buffered;
    logic use_response;
    logic grant;
    logic ordinary;
    logic capture;
    logic disjoint;
    logic blocking;

    // An uncontended store with data uses the port directly. A store
    // waiting for data always takes the buffer. Only an ordinary RAM
    // store can replace a buffered store on its grant edge.
    assign grant = coherent.parallel_reply.grant;
    assign ordinary = in_ram && store && !atomic;
    assign capture = valid && ordinary && (posted ? grant : (!grant || defer_data));
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            posted <= 1'b0;
        end
        else if (capture || grant) begin
            posted <= capture;
        end
    end
    // Publish the arriving data for one cycle. Save it on a stall,
    // since the next response may belong to a different instruction.
    always_comb begin
        buffered = saved;
        if (use_response) begin
            buffered.data = &saved.lanes ? response_data : {2{response_data[31:0]}};
        end
    end
    always_ff @(posedge clk) begin
        use_response <= capture && defer_data;
        if (capture) begin
            saved <= current;
        end
        else if (use_response) begin
            saved.data <= buffered.data;
        end
    end

    assign current.valid = valid && in_ram && (store || atomic);
    assign current.atomic = atomic;
    assign current.operation = operation;
    assign current.address = address;
    assign current.data = write_data;
    assign current.lanes = lanes;
    assign coherent.lookahead_address = lookahead_address;
    assign coherent.next_store = next_store || (posted && !grant) ||
        (current.valid && (posted || !grant || defer_data));
    always_comb begin
        coherent.parallel_request = posted ? buffered : current;
        if (!posted && defer_data) begin
            coherent.parallel_request.valid = 1'b0;
        end
    end
    assign sc_failed = coherent.parallel_reply.sc_failed;
    assign coherent.request = COHERENT_NONE;
    assign coherent.snoop_response = SNOOP_MISS;
    assign coherent.snoop_line = '0;
    assign coherent.lock = 1'b0;
    assign coherent.lock_address = '0;

    assign blocking = valid && !posted && !in_ram && !defer_data;
    assign cache_bus.data_read = blocking && !store;
    assign cache_bus.data_write = blocking && store;
    assign cache_bus.data_address = {address[31:3], 3'b0};
    assign cache_bus.data_mask = lanes;
    assign cache_bus.data_write_data = write_data;
    // A different low beat index proves that the grant cannot change
    // this read. Three bits per address fit a single LUT comparison.
    // Equal indices wait for forwarding, including aliases 64 bytes apart.
    assign disjoint = address[5:3] != saved.address[5:3];
    always_comb begin
        if (posted) begin
            ready = grant && in_ram && !atomic && (store || disjoint);
        end
        else if (in_ram) begin
            ready = !atomic || grant;
        end
        else begin
            ready = !defer_data && !cache_bus.data_wait;
        end
    end
    assign fault = blocking && !cache_bus.data_wait && cache_bus.data_error;

    assign read_data = in_ram ? coherent.parallel_reply.data : cache_bus.data_read_data;
endmodule
