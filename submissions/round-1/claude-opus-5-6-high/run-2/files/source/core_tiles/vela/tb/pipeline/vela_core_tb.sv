`timescale 1ns/1ps
`include "memory_bus_pkg.vh"

// vela_core with its caches on a 100 MHz clock and a model of memory with random reply
// times. The bench writes PROGRAMS random programs: a loop of integer, multiply, divide,
// load, store, branch and D instructions on few registers, so that most instructions depend
// on their neighbors. A model hart in the bench executes the same instruction words one at
// a time. Lines are invalidated at random, as if another hart had written them.
// Checks: address, data and byte lanes of every store in program order, the last of
// which store all registers; aligned fetches of program lines only; and at most 32 stores
// without a place in the order.
// +programs=<n> sets the number of programs (default 60).
// Run: make sim source/core_tiles/vela/core.toml BENCH=vela_core_tb
module vela_core_tb;
    import memory_bus_pkg::*;

    typedef struct packed {
        logic [31:3] address;
        logic [63:0] data;
        logic [7:0] mask;
    } store_t;

    localparam logic [31:0] CODE = 32'h80000000;
    localparam logic [31:0] DATA = 32'h80004000;
    localparam int CODE_WORDS = 1024;
    localparam int DATA_WORDS = 512;  // 2 KiB, reached by the 12-bit offsets from x31
    localparam int BODY = 200;        // instructions in the loop
    localparam int REGISTERS = 8;     // x1 to x8 and f0 to f7 take part
    localparam logic [31:0] JUMP_TO_SELF = 32'h0000006f; // jal x0,0
    localparam logic [63:0] QUIET_NAN = 64'h7ff8000000000000;

    logic clk = 1'b0;
    logic rst = 1'b1;
    logic [31:0] code [CODE_WORDS];
    logic [31:0] data [DATA_WORDS];   // RAM as the global order of stores defines it
    logic [31:0] model_data [DATA_WORDS];
    store_t expected [$];
    store_t pushed [$];               // stores without a place in the order
    int length;
    int slowest;
    int stores_checked = 0;

    logic fetch_request;
    logic [31:5] fetch_address;
    logic data_sample;
    logic data_request;
    line_kind_t data_kind;
    logic [31:0] data_address;
    logic store_push;
    logic [31:3] store_address;
    logic [63:0] store_data;
    logic [7:0] store_mask;
    logic store_credit = 1'b0;
    logic line_soon = 1'b0;
    logic line_valid = 1'b0;
    logic line_is_fetch = 1'b0;
    logic [255:0] line_data = '0;
    logic invalidate_valid = 1'b0;
    logic [31:5] invalidate_line = '0;

    vela_core #(.RESET_PC(CODE)) DUT (
        .clk(clk), .rst(rst), .soft_irq(1'b0), .timer_irq(1'b0), .external_irq(1'b0),
        .fetch_request(fetch_request), .fetch_address(fetch_address), .data_sample(data_sample),
        .data_request(data_request), .data_kind(data_kind), .data_function(), .data_address(data_address),
        .data_payload(), .data_mask(), .store_push(store_push), .store_address(store_address),
        .store_data(store_data), .store_mask(store_mask), .store_credit(store_credit), .line_soon(line_soon),
        .line_valid(line_valid), .line_is_fetch(line_is_fetch), .line_error(1'b0), .line_data(line_data),
        .invalidate_valid(invalidate_valid), .invalidate_line(invalidate_line), .halted(), .flushed()
    );

    always #5 begin
        clk = !clk;
    end

    // Program text. x31 holds DATA + 1024 and x30 counts the loop down.
    function automatic logic [4:0] any_register();
        return 5'($urandom_range(REGISTERS, 1));
    endfunction

    function automatic logic [31:0] random_instruction(input int position);
        logic [4:0] rd;
        logic [4:0] rs1;
        logic [4:0] rs2;
        logic [2:0] funct3;
        logic [11:0] offset;
        int skip;
        rd = any_register();
        rs1 = any_register();
        rs2 = any_register();
        funct3 = 3'($urandom());
        offset = 12'($urandom_range(2047)) - 12'd1024;
        skip = 4 * $urandom_range((BODY - position) < 6 ? BODY - position : 6, 1);
        case ($urandom_range(15))
            0, 1, 2: begin // add to and, sub, sra
                return {1'b0, funct3 inside {3'b000, 3'b101} ? 1'($urandom()) : 1'b0, 5'b0, rs2, rs1, funct3, rd, 7'h33};
            end

            3, 4: begin // addi to andi; the shifts take a 5-bit amount
                if (funct3 == 3'b001) begin
                    offset[11:5] = 7'b0;
                end
                else if (funct3 == 3'b101) begin
                    offset[11:5] = {1'b0, 1'($urandom()), 5'b0};
                end
                return {offset[11:1], offset[0], rs1, funct3, rd, 7'h13};
            end

            5: begin // mul to remu
                return {7'b0000001, rs2, rs1, funct3, rd, 7'h33};
            end

            6, 7, 8: begin // lb, lh, lw, lbu, lhu
                funct3 = funct3[1:0] == 2'b11 ? 3'b010 : funct3 == 3'b110 ? 3'b010 : funct3;
                offset = offset & ~((12'd1 << funct3[1:0]) - 12'd1);
                return {offset, 5'd31, funct3, rd, 7'h03};
            end

            9, 10: begin // sb, sh, sw
                funct3 = funct3[1:0] == 2'b11 ? 3'b010 : {1'b0, funct3[1:0]};
                offset = offset & ~((12'd1 << funct3[1:0]) - 12'd1);
                return {offset[11:5], rs2, 5'd31, funct3, offset[4:0], 7'h23};
            end

            11, 12: begin // beq, bne, blt, bge, bltu, bgeu over up to five instructions
                funct3 = funct3[2:1] == 2'b01 ? {2'b10, funct3[0]} : funct3;
                return {1'b0, 6'(skip >> 5), rs2, rs1, funct3, 4'(skip >> 1), 1'b0, 7'h63};
            end

            13: begin // fld, fsd
                offset[2:0] = 3'b0;
                return funct3[0] ? {offset, 5'd31, 3'b011, rd, 7'h07} :
                    {offset[11:5], rs2, 5'd31, 3'b011, offset[4:0], 7'h27};
            end

            14: begin // fadd.d, fsub.d, fmul.d, fdiv.d with rm = rne
                return {3'b000, funct3[1:0], 2'b01, rs2, rs1, 3'b000, rd, 7'h53};
            end

            default: begin // fcvt.d.w
                return {7'b1101001, 5'b0, rs1, 3'b000, rd, 7'h53};
            end
        endcase
    endfunction

    function automatic void append(input logic [31:0] instruction);
        code[length] = instruction;
        length++;
    endfunction

    function automatic void write_program();
        int back;
        code = '{default: JUMP_TO_SELF};
        length = 0;
        append({20'd6, 5'd30, 7'h37});                               // lui x30,6
        append({12'h300, 5'd30, 3'b010, 5'd0, 7'h73});               // csrrs x0,mstatus,x30: FS on
        append({DATA[31:12], 5'd31, 7'h37});                         // lui x31,DATA
        append({12'd1024, 5'd31, 3'b000, 5'd31, 7'h13});              // addi x31,x31,1024
        append({12'($urandom_range(6, 2)), 5'd0, 3'b000, 5'd30, 7'h13}); // addi x30,x0,<trips>
        for (int index = 1; index <= REGISTERS; index++) begin
            append({20'($urandom()), 5'(index), 7'h37});             // lui x<index>,<random>
            append({7'b1101001, 5'b0, 5'(index), 3'b000, 5'(index), 7'h53}); // fcvt.d.w f<index>,x<index>
        end
        for (int index = 0; index < BODY; index++) begin
            append(random_instruction(index));
        end
        append({12'hfff, 5'd30, 3'b000, 5'd30, 7'h13});               // addi x30,x30,-1
        back = -4 * (BODY + 1);
        append({back[12], back[10:5], 5'd0, 5'd30, 3'b001, back[4:1], back[11], 7'h63}); // bne x30,x0,<loop>
        for (int index = 1; index <= REGISTERS; index++) begin
            append({7'b0, 5'(index), 5'd31, 3'b010, 5'(4 * (index % 8)), 7'h23}); // sw x<index>
            append({7'b0, 5'(index), 5'd31, 3'b011, 5'(8 * (index % 4)), 7'h27}); // fsd f<index>
        end
    endfunction

    // The model hart.
    logic [31:0] x [32];
    logic [63:0] f [32];

    function automatic logic [31:0] compute(input logic [31:0] a, input logic [31:0] b, input logic [2:0] funct3,
        input logic alternate);
        case (funct3)
            3'b000: begin
                return alternate ? a - b : a + b;
            end

            3'b001: begin
                return a << b[4:0];
            end

            3'b010: begin
                return 32'($signed(a) < $signed(b));
            end

            3'b011: begin
                return 32'(a < b);
            end

            3'b100: begin
                return a ^ b;
            end

            3'b101: begin
                return alternate ? 32'($signed(a) >>> b[4:0]) : a >> b[4:0];
            end

            3'b110: begin
                return a | b;
            end

            default: begin
                return a & b;
            end
        endcase
    endfunction

    function automatic logic [31:0] multiply_divide(input logic [31:0] a, input logic [31:0] b, input logic [2:0] funct3);
        logic signed [65:0] product;
        logic overflow;
        product = $signed({{33{a[31] && funct3 != 3'b011}}, a}) * $signed({{33{b[31] && funct3 == 3'b001}}, b});
        overflow = a == 32'h80000000 && b == 32'hffffffff;
        case (funct3)
            3'b000: begin
                return a * b;
            end

            3'b001, 3'b010, 3'b011: begin
                return product[63:32];
            end

            3'b100: begin
                return b == 0 ? '1 : overflow ? a : 32'($signed(a) / $signed(b));
            end

            3'b101: begin
                return b == 0 ? '1 : a / b;
            end

            3'b110: begin
                return b == 0 ? a : overflow ? '0 : 32'($signed(a) % $signed(b));
            end

            default: begin
                return b == 0 ? a : a % b;
            end
        endcase
    endfunction

    function automatic logic [63:0] arithmetic(input logic [63:0] a, input logic [63:0] b, input logic [1:0] operation);
        real left;
        real right;
        real result;
        logic [63:0] bits;
        left = $bitstoreal(a);
        right = $bitstoreal(b);
        case (operation)
            2'b00: begin
                result = left + right;
            end

            2'b01: begin
                result = left - right;
            end

            2'b10: begin
                result = left * right;
            end

            default: begin
                result = left / right;
            end
        endcase
        bits = $realtobits(result);
        return bits[62:52] == '1 && bits[51:0] != 0 ? QUIET_NAN : bits;
    endfunction

    function automatic void model_store(input logic [31:0] address, input logic [63:0] value, input logic [7:0] lanes);
        store_t store;
        logic [63:0] merged;
        int word;
        word = int'((address - DATA) >> 3) * 2;
        store.address = address[31:3];
        store.mask = lanes << address[2:0];
        store.data = value << (8 * address[2:0]);
        merged = {model_data[word + 1], model_data[word]};
        for (int lane = 0; lane < 8; lane++) begin
            if (store.mask[lane]) begin
                merged[8*lane +: 8] = store.data[8*lane +: 8];
            end
        end
        {model_data[word + 1], model_data[word]} = merged;
        expected.push_back(store);
    endfunction

    // Execute the program from the first word to the jump to itself.
    function automatic void run_model();
        logic [31:0] pc;
        logic [31:0] word;
        logic [31:0] a;
        logic [31:0] b;
        logic [31:0] address;
        logic [63:0] beat;
        logic [31:0] value;
        logic [2:0] funct3;
        logic taken;
        logic writes;
        int steps;
        x = '{default: '0};
        f = '{default: '0};
        pc = CODE;
        steps = 0;
        while (code[(pc - CODE) >> 2] != JUMP_TO_SELF && steps < 100000) begin
            word = code[(pc - CODE) >> 2];
            steps++;
            a = x[word[19:15]];
            b = x[word[24:20]];
            funct3 = word[14:12];
            taken = 1'b0;
            writes = 1'b0;
            value = '0;
            address = a + (word[5] ? 32'($signed({word[31:25], word[11:7]})) : 32'($signed(word[31:20])));
            beat = {model_data[((address - DATA) >> 3) * 2 + 1], model_data[((address - DATA) >> 3) * 2]};
            beat = beat >> (8 * address[2:0]);
            case (word[6:0])
                7'h37: begin
                    writes = 1'b1;
                    value = {word[31:12], 12'b0};
                end

                7'h13: begin
                    writes = 1'b1;
                    value = compute(a, 32'($signed(word[31:20])), funct3, funct3 == 3'b101 && word[30]);
                end

                7'h33: begin
                    writes = 1'b1;
                    value = word[25] ? multiply_divide(a, b, funct3) : compute(a, b, funct3, word[30]);
                end

                7'h03: begin
                    writes = 1'b1;
                    case (funct3)
                        3'b000: begin
                            value = 32'($signed(beat[7:0]));
                        end

                        3'b001: begin
                            value = 32'($signed(beat[15:0]));
                        end

                        3'b100: begin
                            value = 32'(beat[7:0]);
                        end

                        3'b101: begin
                            value = 32'(beat[15:0]);
                        end

                        default: begin
                            value = beat[31:0];
                        end
                    endcase
                end

                7'h23: begin
                    model_store(address, 64'(b), 8'((1 << (1 << funct3)) - 1));
                end

                7'h07: begin
                    f[word[11:7]] = beat;
                end

                7'h27: begin
                    model_store(address, f[word[24:20]], 8'hff);
                end

                7'h53: begin
                    f[word[11:7]] = word[31] ? $realtobits($itor($signed(a))) :
                        arithmetic(f[word[19:15]], f[word[24:20]], word[28:27]);
                end

                7'h73: begin
                    // mstatus.FS has no effect on the model.
                end

                default: begin // 7'h63
                    case (funct3[2:1])
                        2'b00: begin
                            taken = a == b;
                        end

                        2'b10: begin
                            taken = $signed(a) < $signed(b);
                        end

                        default: begin
                            taken = a < b;
                        end
                    endcase
                    taken = taken != funct3[0];
                end
            endcase
            if (writes && word[11:7] != 0) begin
                x[word[11:7]] = value;
            end
            pc = pc + (taken ? 32'($signed({word[31], word[7], word[30:25], word[11:8], 1'b0})) : 32'd4);
        end
    endfunction

    // Memory. Replies change on the falling edge and last one cycle.
    logic fetch_open = 1'b0;
    logic data_open = 1'b0;
    logic [31:5] fetch_line;
    logic [31:0] request_address;
    line_kind_t request_kind;
    int fetch_left = 0; // cycles to the reply, 0 while none is planned
    int data_left = 0;

    always @(negedge clk) begin
        store_credit = 1'b0;
        line_soon = 1'b0;
        line_valid = 1'b0;
        line_is_fetch = 1'b0;
        line_data = {8{$urandom()}};
        invalidate_valid = !rst && $urandom_range(15) == 0;
        invalidate_line = DATA[31:5] + 27'($urandom_range(DATA_WORDS / 8 - 1));
        if (rst) begin
            pushed.delete();
            fetch_open = 1'b0;
            data_open = 1'b0;
            fetch_left = 0;
            data_left = 0;
        end
        else begin
            if (pushed.size() != 0 && $urandom_range(slowest) == 0) begin
                for (int lane = 0; lane < 8; lane++) begin
                    if (pushed[0].mask[lane]) begin
                        data[{pushed[0].address[10:3], lane[2]}][8*(lane % 4) +: 8] = pushed[0].data[8*lane +: 8];
                    end
                end
                void'(pushed.pop_front());
                store_credit = 1'b1;
            end
            if (data_open) begin
                if (data_left != 0) begin
                    data_left--;
                end
                else if (pushed.size() == 0) begin
                    data_left = $urandom_range(slowest, 3);
                end
                line_soon = data_left == 3;
                if (data_left == 1) begin
                    line_valid = 1'b1;
                    for (int word = 0; word < 8; word++) begin
                        line_data[32*word +: 32] = data[{request_address[10:5], 3'(word)}];
                    end
                    data_open = 1'b0;
                    data_left = 0;
                end
            end
            if (fetch_open) begin
                if (fetch_left == 0) begin
                    fetch_left = $urandom_range(slowest, 2);
                end
                else if (fetch_left != 1) begin
                    fetch_left--;
                end
                if (fetch_left == 1 && !line_valid) begin
                    line_valid = 1'b1;
                    line_is_fetch = 1'b1;
                    for (int word = 0; word < 8; word++) begin
                        line_data[32*word +: 32] = code[{fetch_line[11:5], 3'(word)}];
                    end
                    fetch_open = 1'b0;
                    fetch_left = 0;
                end
            end
            // Sampled after the replies, so that a request of this cycle starts in the next.
            if (store_push) begin
                check_store();
                pushed.push_back({store_address, store_data, store_mask});
                assert (pushed.size() <= 32)
                else begin
                    $fatal(1, "more than 32 stores without a place in the order");
                end
            end
            if (data_sample) begin
                request_address = data_address;
                request_kind = data_kind;
            end
            if (data_request) begin
                assert (!data_open && request_kind == REQUEST_LINE && request_address[31:11] == DATA[31:11])
                else begin
                    $fatal(1, "data request of kind %0d at %x while open = %b", request_kind, request_address, data_open);
                end
                data_open = 1'b1;
            end
            if (fetch_request) begin
                assert (!fetch_open && fetch_address[31:12] == CODE[31:12])
                else begin
                    $fatal(1, "fetch at %x while open = %b", {fetch_address, 5'b0}, fetch_open);
                end
                fetch_open = 1'b1;
                fetch_line = fetch_address;
            end
        end
    end

    function automatic void check_store();
        store_t store;
        logic same;
        assert (expected.size() != 0)
        else begin
            $fatal(1, "store at %x after the last one", {store_address, 3'b0});
        end
        store = expected.pop_front();
        same = store.address == store_address && store.mask == store_mask;
        for (int lane = 0; lane < 8; lane++) begin
            if (store_mask[lane] && store.data[8*lane +: 8] != store_data[8*lane +: 8]) begin
                same = 1'b0;
            end
        end
        assert (same)
        else begin
            $fatal(1, "store %0d: %x lanes %b data %x, expected %x lanes %b data %x", stores_checked,
                {store_address, 3'b0}, store_mask, store_data, {store.address, 3'b0}, store.mask, store.data);
        end
        stores_checked++;
    endfunction

    int programs;
    int cycles;
    initial begin
        if (!$value$plusargs("programs=%d", programs)) begin
            programs = 60;
        end
        for (int trial = 0; trial < programs; trial++) begin
            write_program();
            for (int word = 0; word < DATA_WORDS; word++) begin
                data[word] = $urandom();
            end
            model_data = data;
            slowest = trial % 2 == 0 ? 4 : 30;
            run_model();
            repeat (4) begin
                @(negedge clk);
            end
            #1 rst = 1'b0;
            cycles = 0;
            while (expected.size() != 0) begin
                @(negedge clk);
                #1 cycles++;
                assert (cycles < 200000)
                else begin
                    $fatal(1, "program %0d stops with %0d stores left", trial, expected.size());
                end
            end
            repeat (50) begin
                @(negedge clk);
            end
            #1 rst = 1'b1;
        end
        $display("PASS: vela_core_tb, %0d programs, %0d stores", programs, stores_checked);
        $finish;
    end
endmodule
