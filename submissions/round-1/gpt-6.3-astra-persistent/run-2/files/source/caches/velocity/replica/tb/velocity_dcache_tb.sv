`include "dcache_config.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "memory_map_pkg.vh"

// Velocity RAM replicas with scripted two-cycle updates and
// store backpressure. Check LR/SC across local and peer byte writes,
// cold partial and full stores, early read validation, a probe
// on the AMO response edge, deferred store data and publication.
// Run: make sim source/caches/velocity/replica/component.toml
module velocity_dcache_tb;
    logic [1:0] done;

    // Trial 0 shares each write port. Trial 1 has an independent read copy.
    for (genvar i = 0; i < 2; i++) begin : trials
        velocity_dcache_trial #(.DEDICATED(i != 0)) trial (.done(done[i]));
    end

    initial begin
        wait (&done);
        $display("PASS velocity_dcache_tb");
        $finish;
    end
endmodule

// Exercise one port arrangement until every publication reaches memory.
module velocity_dcache_trial #(
    parameter bit DEDICATED = 1'b0
) (
    output bit done
);
    import coherence_pkg::*;
    import memory_map_pkg::*;

    localparam logic [31:0] A = RAM_BASE;
    localparam logic [31:0] B = A + 4096; // shares a validity group with A
    typedef enum logic [2:0] {READ_WORD, WRITE_WORD, WRITE_BYTE, RESERVE, CONDITIONAL, ADD, READ_PAIR, WRITE_PAIR} access_t;

    logic clk = 0;
    logic n_rst = 0;
    logic [31:0] probe_address;
    logic valid = 0;
    logic [31:0] address;
    logic [1:0] size;
    logic write;
    logic [63:0] write_value;
    logic defer_write = 0;
    logic [4:0] write_tag;
    logic completion = 0;
    logic [4:0] completed_tag;
    logic [63:0] completed_value;
    logic lr;
    logic sc;
    logic amo;
    logic [63:0] read_value;
    logic ready;
    logic early_sampled;
    logic early_verified;
    logic check_early = 0;
    logic recent_hit;
    logic [63:0] recent_data;
    logic check_recent = 0;
    logic [63:0] early_data;
    logic [63:0] x_data;
    logic x_ready;
    logic error;
    logic clean = 0;
    logic drain = 0;
    logic drained;
    cache_fabric_if cache_bus();
    coherent_bus_if coherent();
    logic [63:0] line_a;
    logic [63:0] line_b;

    logic [3:0] store_room;
    logic ordered;
    logic pause_writes = 0;
    logic allow_fill = 0;
    logic [7:0] peer_mask = 0;
    logic [63:0] peer_value;
    logic [63:0] replacement;
    coherent_update_t accepted;
    coherent_update_t pipeline[2];

    velocity_dcache #(.DEDICATED(DEDICATED)) dut (
        .clk(clk), .n_rst(n_rst), .early_address(probe_address),
        .early_data(early_data), .early_sampled(early_sampled), .early_verified(early_verified),
        .x_address(A), .x_data(x_data), .x_ready(x_ready),
        .probe_address(probe_address),
        .recent_hit(recent_hit), .recent_data(recent_data), .check_recent(check_recent),
        .valid(valid), .check_early(check_early), .address(address), .cacheable(1'b1),
        .size(size), .write(write), .write_value(write_value),
        .defer_write(defer_write), .write_tag(write_tag), .completion(completion),
        .completed_tag(completed_tag), .completed_value(completed_value),
        .lr(lr), .sc(sc), .amo(amo), .amo_op(5'b00000), // AMOADD.W
        .clear_reservation(1'b0), .read_value(read_value), .ready(ready),
        .store_room(store_room), .error(error), .ordered(ordered), .clean(clean), .drain(drain), .drained(drained),
        .cache_bus(cache_bus), .coherent(coherent)
    );

    always #5 begin
        clk = !clk;
    end

    assign cache_bus.data_wait = pause_writes;
    assign cache_bus.data_error = 0;
    assign cache_bus.data_read_data = cache_bus.data_address == A ? line_a : line_b;
    assign coherent.shared = 1;
    assign coherent.lock_wait = 0;
    assign coherent.upgrade_wait = 1;
    assign coherent.publish_wait = 0;
    assign coherent.snoop_command = SNOOP_NONE;
    assign coherent.snoop_address = 0;
    assign coherent.update = pipeline[1];

    // Keep the reference beat at grant time. Drive only the selected
    // lanes on a write so a cache must preserve the other bytes.
    always_comb begin
        replacement = cache_bus.data_read_data;
        for (int i = 0; i < 8; i++) begin
            if (cache_bus.data_write && cache_bus.data_mask[i]) begin
                replacement[8*i +: 8] = cache_bus.data_write_data[8*i +: 8];
            end
        end
        accepted.valid = (cache_bus.data_read || cache_bus.data_write) && !cache_bus.data_wait;
        accepted.fill = cache_bus.data_read;
        accepted.address = cache_bus.data_address;
        accepted.mask = cache_bus.data_mask;
        accepted.data = cache_bus.data_read ? replacement : cache_bus.data_write_data;
        if (|peer_mask) begin
            accepted = {1'b1, 1'b0, A, peer_value, peer_mask};
            for (int i = 0; i < 8; i++) begin
                if (!peer_mask[i]) begin
                    accepted.data[8*i +: 8] = '1;
                end
            end
            replacement = peer_value;
        end
    end

    always @(posedge clk) begin
        pipeline[0] <= n_rst ? accepted : '0;
        pipeline[1] <= n_rst ? pipeline[0] : '0;
        if (n_rst && accepted.valid) begin
            assert (accepted.address == A || accepted.address == B);
            assert (!accepted.fill || allow_fill);
            // B starts with a full store. Its readers must hit even
            // though the old contents never reach the replica.
            assert (accepted.address != B || !accepted.fill);
            if (accepted.address == A) begin
                line_a <= replacement;
            end
            else begin
                line_b <= replacement;
            end
        end
        if (n_rst && coherent.publish) begin
            assert (ordered);
        end
    end

    task automatic access_line(
        input access_t kind,
        input logic [31:0] location,
        input logic [63:0] operand,
        input logic [63:0] expected,
        input bit follow_with_b = 0
    );
        probe_address = location;
        @(negedge clk);
        valid = 1;
        address = location;
        size = kind == WRITE_BYTE ? 0 : 2;
        if (kind == READ_PAIR || kind == WRITE_PAIR) begin
            size = 3;
        end
        write = kind inside {WRITE_WORD, WRITE_PAIR, WRITE_BYTE, CONDITIONAL, ADD};
        write_value = operand;
        lr = kind == RESERVE;
        sc = kind == CONDITIONAL;
        amo = kind == ADD;
        if (follow_with_b) begin
            probe_address = B;
        end
        do begin
            @(posedge clk);
        end while (!ready);
        assert (!error);
        if (kind != WRITE_WORD && kind != WRITE_PAIR && kind != WRITE_BYTE && read_value !== expected) begin
            $fatal(1, "%s at %08x expected %016x got %016x", kind.name(), location, expected, read_value);
        end
        @(negedge clk);
        if (follow_with_b) begin
            // The last held cycle also probes the next address. The new
            // read can stall, but must select B even with no idle cycle.
            address = B;
            size = 2;
            write = 0;
            lr = 0;
            sc = 0;
            amo = 0;
            do begin
                @(posedge clk);
            end while (!ready);
            assert (!error && read_value == 11)
            else begin
                $fatal(1, "Read after %s expected B = 11, got %016x, error %b", kind.name(), read_value, error);
            end
            @(negedge clk);
        end
        valid = 0;
    endtask

    task automatic intervene(input logic [63:0] value, input logic [7:0] touched);
        assert (ordered);
        peer_mask = touched;
        peer_value = value;
        @(negedge clk);
        peer_mask = 0;
        repeat (3) begin
            @(negedge clk);
        end
    endtask

    // Launch a peer byte write so that its update coincides with
    // the main probe. A consumer of the early copy must retry.
    task automatic stale_load;
        assert (ordered);
        probe_address = A;
        peer_value = {32'd100, 32'd81};
        peer_mask = 8'h01;
        @(negedge clk);
        peer_mask = 0;
        @(negedge clk);
        assert (early_sampled && early_data == {32'd100, 32'd52});
        @(negedge clk);
        assert (!early_verified);
        address = A;
        write = 0;
        size = 2;
        valid = 1;
        check_early = 1;
        @(posedge clk);
        assert (!ready);
        @(negedge clk);
        // The write reached the array together with the repeated read.
        assert (!early_sampled);
        check_early = 0;
        do begin
            @(posedge clk);
        end while (!ready);
        assert (!error && read_value == 81);
        @(negedge clk);
        valid = 0;
    endtask

    // Forward a multicast already present at the probe. Either a
    // byte-only first write or a second write requires a fresh read.
    task automatic recent_read(input logic overwrite, input logic byte_only, input logic late_probe);
        probe_address = A;
        peer_value = {32'd100, 32'd89};
        peer_mask = byte_only ? 8'h01 : 8'h0f;
        @(negedge clk);
        peer_mask = overwrite ? 8'h01 : 0;
        peer_value = {32'd100, 32'd81};
        @(negedge clk);
        peer_mask = 0;
        @(negedge clk);
        if (late_probe) begin
            @(negedge clk);
        end
        assert (recent_hit && recent_data[7:0] == 89);
        if (!byte_only) begin
            assert (recent_data[31:0] == 89);
        end
        @(negedge clk);
        address = A;
        write = 0;
        size = 2;
        valid = 1;
        check_recent = 1;
        @(posedge clk);
        assert (ready != (overwrite || byte_only));
        if (overwrite || byte_only) begin
            @(negedge clk);
            check_recent = 0;
            do begin
                @(posedge clk);
            end while (!ready);
        end
        assert (!error && read_value == (overwrite ? 81 : 89));
        @(negedge clk);
        valid = 0;
        check_recent = 0;
    endtask

    initial begin
        repeat (5000) begin
            @(posedge clk);
        end
        $fatal(1, "Data cache progress timeout");
    end

    initial begin
        line_a = {32'd99, 32'h1234_5611};
        line_b = '1;
        repeat (3) begin
            @(negedge clk);
        end
        n_rst = 1;
        // A byte update alone cannot supply the rest of the row.
        // Check the fill preserves the byte and returns untouched data.
        access_line(WRITE_BYTE, A, 23, 0);
        allow_fill = 1;
        access_line(READ_PAIR, A, 0, {32'd99, 32'h1234_5617});
        access_line(WRITE_WORD, A, 17, 0);
        access_line(RESERVE, A, 0, 17);
        access_line(CONDITIONAL, A, 22, 0);
        access_line(CONDITIONAL, A, 23, 1);
        access_line(RESERVE, A, 0, 22);
        intervene({32'd99, 32'd24}, 8'h01);
        access_line(CONDITIONAL, A, 30, 1);
        access_line(RESERVE, A, 0, 24);
        access_line(WRITE_PAIR, B, 11, 0);
        access_line(READ_PAIR, B, 0, 11);
        repeat (4) begin
            @(negedge clk);
        end
        assert (early_data == 11 && early_verified);
        assert (x_ready && x_data == (DEDICATED ? {32'd99, 32'd24} : 64'd11));

        // The reservation covers a word. A byte change within it ends
        // the reservation, but a write to the adjacent word leaves it.
        intervene({32'd99, 32'h1200_0018}, 8'h08);
        access_line(CONDITIONAL, A, 32, 1, 1);
        access_line(RESERVE, A, 0, 32'h1200_0018);
        intervene({32'd98, 32'h1200_0018}, 8'h10);
        access_line(CONDITIONAL, A, 31, 0);
        access_line(ADD, A + 4, 2, 98, 1);
        access_line(WRITE_BYTE, A + 1, 1, 0);
        access_line(READ_PAIR, A, 0, {32'd100, 32'h0000_011f});

        // Both halves of a local doubleword store keep the reservation.
        access_line(RESERVE, A, 0, 32'h11f);
        access_line(WRITE_PAIR, A, {32'd99, 32'd44}, 0);
        access_line(CONDITIONAL, A, 45, 0);
        access_line(RESERVE, A + 4, 0, 99);
        access_line(WRITE_PAIR, A, {32'd45, 32'd44}, 0);
        access_line(CONDITIONAL, A + 4, 100, 0);

        // Block the fabric until every queue entry is occupied. Read
        // the last byte through the older writes to the same beat.
        pause_writes = 1;
        for (int i = `PRISM_DCACHE_STORE_DEPTH; i > 0; i--) begin
            for (int j = 0; j < 4; j++) begin
                assert (store_room[j] == (j < i));
            end
            if (i > 4) begin
                access_line(WRITE_BYTE, A, 0, 0);
            end
            else begin
                access_line(WRITE_BYTE, A + 4 - i, 7 - i, 0);
            end
        end
        assert (!ordered && store_room == 0 && !early_verified);
        access_line(READ_PAIR, A, 0, {32'd100, 32'h0605_0403});
        pause_writes = 0;
        access_line(READ_WORD, A, 0, 32'h0605_0403);
        access_line(WRITE_WORD, A, 52, 0);
        clean = 1;
        do begin
            @(posedge clk);
        end while (!ready);
        @(negedge clk);
        clean = 0;
        assert (line_a == {32'd100, 32'd52});
        stale_load();
        recent_read(0, 1, 0);
        recent_read(0, 1, 1);
        recent_read(0, 0, 0);
        recent_read(0, 0, 1);
        recent_read(1, 0, 0);
        // Let the younger value arrive first. A load of the upper
        // word must wait for its producer and see the low 32 bits.
        defer_write = 1;
        write_tag = 7;
        access_line(WRITE_WORD, B + 4, 0, 0);
        write_tag = 2;
        access_line(WRITE_WORD, B, 0, 0);
        defer_write = 0;
        completion = 1;
        completed_tag = 2;
        completed_value = 64'd21;
        @(negedge clk);
        completion = 0;
        assert (!cache_bus.data_write && !ordered);
        fork
            begin
                access_line(READ_PAIR, B, 0, {32'd18, 32'd21});
            end
            begin
                repeat (4) begin
                    @(negedge clk);
                end
                assert (valid && !ready && !cache_bus.data_write);
                completion = 1;
                completed_tag = 7;
                completed_value = {32'd9, 32'd18};
                @(negedge clk);
                completion = 0;
            end
        join
        access_line(WRITE_PAIR, B, {32'd19, 32'd63}, 0);
        access_line(READ_PAIR, B, 0, {32'd19, 32'd63});
        clean = 1;
        do begin
            @(posedge clk);
        end while (!ready);
        @(negedge clk);
        clean = 0;

        assert (line_b == {32'd19, 32'd63});
        // Rebuild B from two consecutive masked writes. Hold both
        // grants until the queue can deliver them without a gap.
        n_rst = 0;
        @(negedge clk);
        n_rst = 1;
        allow_fill = 0;
        pause_writes = 1;
        access_line(WRITE_WORD, B, 82, 0);
        access_line(WRITE_WORD, B + 4, 31, 0);
        pause_writes = 0;
        access_line(READ_PAIR, B, 0, {32'd31, 32'd82});
        drain = 1;
        wait (drained);
        assert (line_a == {32'd100, 32'd81});
        assert (line_b == {32'd31, 32'd82});
        done = 1'b1;
    end
endmodule
