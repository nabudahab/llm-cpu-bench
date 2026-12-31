`timescale 1ns/1ps
`include "memory_bus_pkg.vh"
`include "cache_fabric_if.vh"
`include "datapath_report_if.vh"

// core_tile on a 100 MHz clock with a model of the line port: RAM, a queue that puts
// stores in order at random times, and a device outside RAM. Trials: 0 SLOWEST = 2, replies
// after 2 or 3 cycles; 1 SLOWEST = 40, replies after 2 to 40 cycles.
// The program takes the software, timer and external interrupt after a WFI each, accesses
// single bytes of the device, meets a load fault, replaces code and runs it again, runs
// AMO, LR and SC, and ends in a WFI with every interrupt disabled.
// Checks: requests stay stable until they complete; the device sees each access once with
// its byte lanes; the log of mcause and mtval; results in RAM; and, with +FINISH_ON_WFI,
// halted, flushed after the last store, and no younger store.
// Run: make sim source/core_tiles/vela/core.toml BENCH=core_tile_tb
module core_tile_tb;
    logic [1:0] done;
    core_tile_trial #(.SLOWEST(2)) fast(done[0]);
    core_tile_trial #(.SLOWEST(40)) slow(done[1]);

    initial begin
        wait (&done);
        $display("PASS: core_tile_tb");
        $finish;
    end
endmodule

// One tile and its memory. SLOWEST bounds the random reply time in cycles.
// Run: make sim source/core_tiles/vela/core.toml BENCH=core_tile_tb
module core_tile_trial #(
    parameter int SLOWEST = 2
) (
    output logic done
);
    import memory_bus_pkg::*;

    typedef struct packed {
        logic [31:3] address;
        logic [63:0] data;
        logic [7:0] mask;
    } store_t;

    localparam logic [31:0] DEVICE = 32'h40010000;

    logic clk = 1'b0;
    logic n_rst = 1'b0;
    logic [31:0] memory [1024];        // 4 KiB at 0x80000000
    logic [2:0] levels = '0;           // external, timer, software
    store_t stores [$];
    int device_writes = 0;
    int byte_writes = 0;
    int half_reads = 0;
    int cycles = 0;
    int fetch_left = 0;                // cycles to the fetch reply, 0 without a request
    int data_left = 0;
    logic reserved = 1'b0;
    logic halted;
    logic flushed;
    cache_fabric_if bus();
    datapath_report_if report();

    core_tile #(.CORE_ID(5), .RESET_PC(32'h80000000)) DUT (
        .clk(clk), .n_rst(n_rst), .cache_bus(bus), .report(report), .halted(halted), .flushed(flushed),
        .soft_irq(levels[0]), .timer_irq(levels[1]), .external_irq(levels[2])
    );

    always #5 begin
        if (!done) begin
            clk = !clk;
        end
    end

    function automatic logic [255:0] line_at(input logic [31:0] address);
        for (int word = 0; word < 8; word++) begin
            line_at[32*word +: 32] = memory[{address[11:5], 3'(word)}];
        end
    endfunction

    function automatic void write(input logic [31:3] address, input logic [63:0] data, input logic [7:0] mask);
        for (int lane = 0; lane < 8; lane++) begin
            if (mask[lane]) begin
                memory[{address[11:3], lane[2]}][8*(lane % 4) +: 8] = data[8*lane +: 8];
            end
        end
    endfunction

    // The AMO of the program is amoadd.w. SC succeeds once after LR.
    function automatic logic [255:0] serve();
        logic [63:0] beat;
        logic [31:0] old;
        old = memory[bus.data_address[11:2]];
        beat = {2{old}};
        case (bus.line_kind)
            REQUEST_LINE: begin
                return line_at(bus.data_address);
            end

            REQUEST_LR: begin
                reserved = 1'b1;
            end

            REQUEST_SC: begin
                beat = {2{31'b0, !reserved}};
                if (reserved) begin
                    write(bus.data_address[31:3], bus.data_write_data, bus.data_mask);
                end
                reserved = 1'b0;
            end

            REQUEST_AMO: begin
                assert (bus.line_function == 5'b00000)
                else begin
                    $fatal(1, "AMO function %b, expected amoadd", bus.line_function);
                end
                memory[bus.data_address[11:2]] = old + bus.data_write_data[32*bus.data_address[2] +: 32];
            end

            REQUEST_BUS_READ: begin
                beat = 64'hbeef_0000_0000_0000 >> (bus.data_address[3] ? 32 : 0);
                if (bus.data_address[31:3] == DEVICE[31:3] + 29'd1) begin
                    half_reads++;
                end
            end

            default: begin // REQUEST_BUS_WRITE
                assert (bus.data_address[31:3] == DEVICE[31:3])
                else begin
                    $fatal(1, "device write at %x", bus.data_address);
                end
                if (bus.data_mask == 8'h0f) begin
                    levels = bus.data_write_data[2:0];
                    device_writes++;
                end
                else begin
                    assert (bus.data_mask == 8'h20 && bus.data_write_data[47:40] == 8'h5a)
                    else begin
                        $fatal(1, "device bytes %b %x, expected 5a in lane 5", bus.data_mask, bus.data_write_data);
                    end
                    byte_writes++;
                end
            end
        endcase
        return {4{beat}};
    endfunction

    // Replies change on the falling edge and last one cycle. A data request waits for the
    // stores before it; line_soon precedes its reply by two cycles.
    always @(negedge clk) begin
        bus.instruction_wait = 1'b1;
        bus.data_wait = 1'b1;
        bus.line_soon = 1'b0;
        bus.line_valid = 1'b0;
        bus.line_is_fetch = 1'b0;
        bus.line_error = 1'b0;
        bus.line_data = {8{$urandom()}};
        bus.store_credit = 1'b0;
        bus.invalidate_valid = 1'b0;
        bus.invalidate_line = '0;
        if (n_rst) begin
            if (stores.size() != 0 && $urandom_range(SLOWEST) == 0) begin
                write(stores[0].address, stores[0].data, stores[0].mask);
                void'(stores.pop_front());
                bus.store_credit = 1'b1;
            end
            if (bus.data_read || bus.data_write) begin
                if (data_left != 0) begin
                    data_left--;
                end
                else if (stores.size() == 0 && !bus.store_push) begin
                    data_left = $urandom_range(SLOWEST, 2) + 1;
                end
                if (data_left == 3) begin
                    bus.line_soon = 1'b1;
                end
                if (data_left == 1) begin
                    bus.data_wait = 1'b0;
                    bus.line_valid = 1'b1;
                    bus.line_error = bus.data_address[31:28] == 4'h9;
                    bus.line_data = serve();
                    data_left = 0;
                end
            end
            // Both channels share line_data, so a fetch reply gives way to a data reply.
            if (bus.instruction_read) begin
                if (fetch_left == 0) begin
                    fetch_left = $urandom_range(SLOWEST, 2);
                end
                else if (fetch_left != 1) begin
                    fetch_left--;
                end
                if (fetch_left == 1 && !bus.line_valid) begin
                    bus.instruction_wait = 1'b0;
                    bus.line_valid = 1'b1;
                    bus.line_is_fetch = 1'b1;
                    bus.line_data = line_at(bus.instruction_address);
                    fetch_left = 0;
                end
            end
        end
    end

    logic [31:0] held_fetch;
    logic [113:0] held_data;
    wire [113:0] data_command = {bus.data_read, bus.data_write, bus.line_kind, bus.line_function, bus.data_address,
        bus.data_write_data, bus.data_mask};
    logic fetch_open = 1'b0;
    logic data_open = 1'b0;
    always @(posedge clk) begin
        if (n_rst) begin
            cycles++;
            assert (cycles < 200 * (SLOWEST + 10))
            else begin
                $fatal(1, "the program does not end, SLOWEST = %0d", SLOWEST);
            end
            assert ((!fetch_open || (bus.instruction_read && bus.instruction_address == held_fetch)) &&
                (!data_open || data_command == held_data))
            else begin
                $fatal(1, "a request changed before it completed");
            end
            fetch_open <= bus.instruction_read && bus.instruction_wait;
            data_open <= (bus.data_read || bus.data_write) && bus.data_wait;
            held_fetch <= bus.instruction_address;
            held_data <= data_command;
            if (bus.store_push) begin
                stores.push_back({bus.store_address, bus.store_data, bus.store_mask});
            end
            assert (stores.size() <= 32)
            else begin
                $fatal(1, "more than 32 stores without a place in the order");
            end
        end
    end

    function automatic void expect_word(input int offset, input logic [31:0] value, input string what);
        assert (memory[offset / 4] == value)
        else begin
            $fatal(1, "%s: RAM + 0x%x holds %x, expected %x", what, offset, memory[offset / 4], value);
        end
    endfunction

    initial begin
        done = 1'b0;
        memory = '{default: 32'h0};
        memory[0] = 32'h80000437; // lui x8,0x80000
        memory[1] = 32'h73040993; // addi x19,x8,1840
        memory[2] = 32'h400104b7; // lui x9,0x40010
        memory[3] = 32'h20040293; // addi x5,x8,512
        memory[4] = 32'h30529073; // csrrw x0,mtvec,x5
        memory[5] = 32'h00001337; // lui x6,0x1
        memory[6] = 32'h88830313; // addi x6,x6,-1912
        memory[7] = 32'h30431073; // csrrw x0,mie,x6
        memory[8] = 32'h00100913; // addi x18,x0,1
        memory[9] = 32'h0124a023; // sw x18,0(x9)
        memory[10] = 32'h10500073; // wfi
        memory[11] = 32'h30046073; // csrrsi x0,mstatus,8
        memory[12] = 32'h30047073; // csrrci x0,mstatus,8
        memory[13] = 32'h00200913; // addi x18,x0,2
        memory[14] = 32'h0124a023; // sw x18,0(x9)
        memory[15] = 32'h10500073; // wfi
        memory[16] = 32'h30046073; // csrrsi x0,mstatus,8
        memory[17] = 32'h30047073; // csrrci x0,mstatus,8
        memory[18] = 32'h00400913; // addi x18,x0,4
        memory[19] = 32'h0124a023; // sw x18,0(x9)
        memory[20] = 32'h10500073; // wfi
        memory[21] = 32'h30046073; // csrrsi x0,mstatus,8
        memory[22] = 32'h30047073; // csrrci x0,mstatus,8
        memory[23] = 32'h05a00393; // addi x7,x0,90
        memory[24] = 32'h007482a3; // sb x7,5(x9)
        memory[25] = 32'h00a4de03; // lhu x28,10(x9)
        memory[26] = 32'h71c42023; // sw x28,1792(x8)
        memory[27] = 32'h90000eb7; // lui x29,0x90000
        memory[28] = 32'h004eaf03; // lw x30,4(x29)
        memory[29] = 32'h17c000ef; // jal x1,800001f0
        memory[30] = 32'h70a42223; // sw x10,1796(x8)
        memory[31] = 32'h1f842303; // lw x6,504(x8)
        memory[32] = 32'h1e642823; // sw x6,496(x8)
        memory[33] = 32'h0000100f; // fence.i
        memory[34] = 32'h168000ef; // jal x1,800001f0
        memory[35] = 32'h70a42423; // sw x10,1800(x8)
        memory[36] = 32'h70c40293; // addi x5,x8,1804
        memory[37] = 32'h00500313; // addi x6,x0,5
        memory[38] = 32'h0062a023; // sw x6,0(x5)
        memory[39] = 32'h0062a3af; // amoadd.w x7,x6,(x5)
        memory[40] = 32'h70742823; // sw x7,1808(x8)
        memory[41] = 32'h1002a3af; // lr.w x7,(x5)
        memory[42] = 32'h1862ae2f; // sc.w x28,x6,(x5)
        memory[43] = 32'h71c42a23; // sw x28,1812(x8)
        memory[44] = 32'h1872ae2f; // sc.w x28,x7,(x5)
        memory[45] = 32'h71c42c23; // sw x28,1816(x8)
        memory[46] = 32'h30401073; // csrrw x0,mie,x0
        memory[47] = 32'h10500073; // wfi
        memory[48] = 32'h70842e23; // sw x8,1820(x8)
        memory[124] = 32'h00100513; // addi x10,x0,1
        memory[125] = 32'h00008067; // jalr x0,0(x1)
        memory[126] = 32'h00200513; // addi x10,x0,2
        memory[128] = 32'h342025f3; // csrrs x11,mcause,x0
        memory[129] = 32'h34302673; // csrrs x12,mtval,x0
        memory[130] = 32'h00b9a023; // sw x11,0(x19)
        memory[131] = 32'h00c9a223; // sw x12,4(x19)
        memory[132] = 32'h00898993; // addi x19,x19,8
        memory[133] = 32'h0005ca63; // blt x11,x0,80000228
        memory[134] = 32'h341026f3; // csrrs x13,mepc,x0
        memory[135] = 32'h00468693; // addi x13,x13,4
        memory[136] = 32'h34169073; // csrrw x0,mepc,x13
        memory[137] = 32'h30200073; // mret
        memory[138] = 32'h0004a023; // sw x0,0(x9)
        memory[139] = 32'h0004a703; // lw x14,0(x9)
        memory[140] = 32'h30200073; // mret
        repeat (4) begin
            @(negedge clk);
        end
        n_rst = 1'b1;
        if ($test$plusargs("FINISH_ON_WFI")) begin
            wait (flushed);
            assert (halted && stores.size() == 0)
            else begin
                $fatal(1, "flushed without halted or with %0d stores on their way", stores.size());
            end
        end
        else begin
            wait (memory[454] != 0); // the last store before the final WFI
        end
        repeat (100) begin
            @(negedge clk);
        end
        assert (halted == ($test$plusargs("FINISH_ON_WFI") != 0))
        else begin
            $fatal(1, "halted is %b", halted);
        end
        expect_word('h700, 32'h0000beef, "lhu from the device");
        expect_word('h704, 32'd1, "code before the change");
        expect_word('h708, 32'd2, "code after the change and fence.i");
        expect_word('h70c, 32'd5, "atomic word");
        expect_word('h710, 32'd5, "amoadd.w result");
        expect_word('h714, 32'd0, "sc.w with a reservation");
        expect_word('h718, 32'd1, "sc.w without a reservation");
        expect_word('h71c, 32'd0, "store after the final WFI");
        expect_word('h730, 32'h80000003, "mcause of the software interrupt");
        expect_word('h734, 32'd0, "mtval of an interrupt");
        expect_word('h738, 32'h80000007, "mcause of the timer interrupt");
        expect_word('h740, 32'h8000000b, "mcause of the external interrupt");
        expect_word('h748, 32'd5, "mcause of the load access fault");
        expect_word('h74c, 32'h90000004, "mtval of the load access fault");
        expect_word('h750, 32'd0, "end of the trap log");
        assert (device_writes == 6 && byte_writes == 1 && half_reads == 1) // three levels raised, three cleared
        else begin
            $fatal(1, "device saw %0d level writes, %0d byte writes, %0d reads", device_writes, byte_writes, half_reads);
        end
        done = 1'b1;
    end
endmodule
