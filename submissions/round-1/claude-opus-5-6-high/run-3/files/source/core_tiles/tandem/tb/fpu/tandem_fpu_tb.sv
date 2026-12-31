`timescale 1ns/1ps
`include "tandem_pkg.vh"

// Floating-point unit driven at stages X and Y, as tandem_core drives it, with
// operands loaded through the load port.
// arithmetic: seeded double-precision add, subtract, multiply, divide and square
//   root against the simulator's real arithmetic, which rounds to nearest;
//   fused operations with a zero or unit operand; bypassed operands.
// shared_port: fused, short and divide operations issued in consecutive cycles
//   under tandem_core's rules. Each result must reach its own register, which
//   fails when two operations write in one cycle.
// integer_results: comparisons, classes, moves and conversions to x registers
//   in back-to-back cycles, x0 among the destinations. The result port is
//   checked in every cycle: it must be zero whenever no x register receives a
//   result, because tandem_core combines it with lane 1's other results.
// Run: make sim configs/tandem.toml BENCH=source/core_tiles/tandem/tb/fpu/tandem_fpu_tb.sv
module tandem_fpu_tb;
    import tandem_pkg::*;

    localparam int CYCLES = 20000;
    logic clk = 1'b0;
    logic n_rst = 1'b0;
    always #5 clk = !clk;

    typedef struct packed {
        logic valid;
        logic misc;
        logic divide;
        logic float_result;
        fp_control_t control;
        logic [4:0] rs1;
        logic [4:0] rs2;
        logic [4:0] rs3;
        logic [4:0] rd;
    } operation_t;
    operation_t r = '0; // in stage R; only shared_port fills it
    operation_t x = '0; // in stage X
    operation_t y = '0;
    logic [31:0] y_integer = '0;
    logic [4:0] store_rs2 = '0;
    logic [63:0] y_store_data;
    logic y_load = 1'b0;
    logic [4:0] y_load_rd = '0;
    logic load_write = 1'b0;
    logic [4:0] load_rd = '0;
    logic [63:0] load_data = '0;
    logic port_taken;
    logic divide_finished;
    logic integer_valid;
    logic [4:0] integer_rd;
    logic [31:0] integer_result;
    logic [4:0] raised;
    logic written;
    logic idle;
    int checked = 0;
    tandem_fpu DUT (
        .clk(clk), .n_rst(n_rst), .r_short(r.valid && r.misc && r.float_result),
        .x_fused(x.valid && !x.misc && !x.divide), .x_rs1(x.rs1), .x_rs2(x.rs2), .x_store_rs2(store_rs2), .y_valid(y.valid),
        .y_misc(y.misc), .y_divide(y.divide), .y_float_result(y.float_result), .y_control(y.control),
        .y_rs3(y.rs3), .y_rd(y.rd), .y_integer(y_integer), .y_store_data(y_store_data), .f1_kill(1'b0),
        .y_load(y_load), .y_load_older(1'b1), .y_load_rd(y_load_rd), .load_write(load_write),
        .load_rd(load_rd), .load_data(load_data), .port_taken(port_taken), .divide_finished(divide_finished),
        .integer_valid(integer_valid), .integer_rd(integer_rd), .integer_result(integer_result),
        .raised(raised), .written(written), .idle(idle)
    );

    // Moves the pipeline by one cycle and puts next into stage X. Inputs change
    // just after the clk edge.
    task automatic step(input operation_t next);
        @(posedge clk);
        #1;
        y = x;
        x = next;
    endtask

    task automatic load(input logic [4:0] rd, input logic [63:0] value);
        y_load = 1'b1;
        y_load_rd = rd;
        step('0);
        y_load = 1'b0;
        load_write = 1'b1;
        load_rd = rd;
        load_data = value;
        step('0);
        load_write = 1'b0;
    endtask

    // Reads an f register through the store port.
    task automatic check_register(input logic [4:0] register, input logic [63:0] expected, input string name);
        store_rs2 = register;
        step('0);
        #1;
        if (y_store_data !== expected) begin
            $fatal(1, "%s: %h, expected %h", name, y_store_data, expected);
        end
        checked++;
    endtask

    function automatic real operand();
        logic [63:0] bits;
        // Exponents within 2^40 of one keep every result a normal number.
        bits = {1'($urandom), 11'(1023 - 40 + $urandom % 80), 20'($urandom), $urandom};
        return $bitstoreal($urandom % 16 == 0 ? {bits[63:52], 52'b0} : bits);
    endfunction

    task automatic arithmetic(input fp_op_t op, input real a, input real b, input real c, input real expected);
        operation_t operation;
        load(5'd1, $realtobits(a));
        load(5'd2, $realtobits(b));
        load(5'd3, $realtobits(c));
        operation = '0;
        operation.valid = 1'b1;
        operation.divide = op inside {FP_DIV, FP_SQRT};
        operation.float_result = 1'b1;
        operation.control.op = op;
        operation.control.double_format = 1'b1;
        operation.rs1 = 5'd1;
        operation.rs2 = 5'd2;
        operation.rs3 = op inside {FP_ADD, FP_SUB} ? 5'd2 : 5'd3;
        operation.rd = 5'd4;
        step(operation);
        repeat (3) begin
            step('0);
        end
        while (!idle) begin
            step('0);
        end
        check_register(5'd4, $realtobits(expected), op.name());
    endtask

    localparam int BURST = 20;
    localparam int BURSTS = 500;

    task automatic shared_port();
        for (int burst = 0; burst < BURSTS; burst++) begin
            real a;
            real b;
            real expected [BURST];
            logic divided;
            int issued;
            a = operand();
            b = operand();
            load(5'd1, $realtobits(a));
            load(5'd2, $realtobits(b));
            divided = 1'b0;
            issued = 0;
            while (issued < BURST || r.valid) begin
                operation_t next;
                logic hold;
                next = '0;
                next.valid = issued < BURST && $urandom % 8 != 0;
                next.float_result = 1'b1;
                next.control.double_format = 1'b1;
                next.rs1 = 5'd1;
                next.rs2 = 5'd2;
                next.rs3 = 5'd2;
                next.rd = 5'(8 + issued);
                hold = 1'b0;
                if (next.valid) begin
                    case ($urandom % 4)
                        0: begin
                            next.control.op = FP_MIN;
                            next.misc = 1'b1;
                            expected[issued] = a < b ? a : b;
                            hold = port_taken;
                        end

                        1: begin
                            next.control.op = FP_MUL;
                            expected[issued] = a * b;
                        end

                        2: begin
                            next.control.op = FP_DIV;
                            next.divide = 1'b1;
                            expected[issued] = a / b;
                            hold = divided; // one division for each burst
                        end

                        default: begin
                            next.control.op = FP_ADD;
                            expected[issued] = a + b;
                        end
                    endcase
                end
                if (hold) begin
                    next = '0;
                end
                if (next.valid) begin
                    issued++;
                    divided = divided || next.divide;
                end
                @(posedge clk);
                #1;
                y = x;
                x = r;
                r = next;
            end
            repeat (4) begin
                step('0);
            end
            while (!idle) begin
                step('0);
            end
            for (int i = 0; i < BURST; i++) begin
                check_register(5'(8 + i), $realtobits(expected[i]), "shared_port");
            end
        end
    endtask

    typedef struct packed {
        logic valid;
        logic [4:0] rd;
        logic [31:0] value;
    } integer_t;
    integer_t due [0:7] = '{default: '0}; // [n]: on the result port in n cycles

    task automatic integer_results();
        real a;
        real b;
        // Values whose conversion is exact, so that no rounding enters.
        a = -1234567.0;
        b = 98765.0;
        load(5'd1, $realtobits(a));
        load(5'd2, $realtobits(b));
        load(5'd5, 64'hffffffff_80000000); // -0.0 in single precision
        for (int cycle = 0; cycle < CYCLES; cycle++) begin
            operation_t next;
            integer_t expected;
            int delay;
            next = '0;
            next.valid = 1'b1;
            next.misc = 1'b1;
            next.control.double_format = 1'b1;
            next.rs1 = 5'd1;
            next.rs2 = 5'd2;
            next.rd = $urandom % 3 == 0 ? 5'd0 : 5'($urandom);
            expected.valid = next.rd != 5'd0;
            expected.rd = next.rd;
            delay = 4; // X to F2
            case ($urandom % 6)
                0: begin
                    next.control.op = FP_LT;
                    expected.value = 32'd1;
                end

                1: begin
                    next.control.op = FP_EQ;
                    expected.value = 32'd0;
                end

                2: begin
                    next.control.op = FP_CLASS;
                    expected.value = 32'd1 << 1; // negative normal number
                end

                3: begin
                    next.control.op = FP_MV_XF;
                    next.control.double_format = 1'b0;
                    next.rs1 = 5'd5;
                    expected.value = 32'h80000000;
                end

                4: begin
                    next.control.op = FP_CVT_IF;
                    expected.value = -32'd1234567;
                    delay = 6; // X to F4
                end

                default: begin
                    next = '0;
                    expected = '0;
                end
            endcase
            // Issue keeps two results for x registers out of one cycle.
            if (!expected.valid || !due[delay-1].valid) begin
                if (expected.valid) begin
                    due[delay-1] = expected;
                end
            end
            else begin
                next = '0;
            end
            step(next);
            #1;
            if (integer_valid !== due[0].valid || (due[0].valid && integer_rd !== due[0].rd) ||
                integer_result !== (due[0].valid ? due[0].value : '0)) begin
                $fatal(1, "result port %b x%0d %h, expected %b x%0d %h", integer_valid, integer_rd, integer_result,
                    due[0].valid, due[0].rd, due[0].value);
            end
            checked += int'(due[0].valid);
            for (int n = 0; n < 7; n++) begin
                due[n] = due[n+1];
            end
            due[7] = '0;
        end
    endtask

    initial begin
        repeat (2) begin
            step('0);
        end
        n_rst = 1'b1;
        for (int i = 0; i < 600; i++) begin
            real a;
            real b;
            a = operand();
            b = $urandom % 8 == 0 ? a * (1.0 + 2.0 ** -40) : operand();
            arithmetic(FP_ADD, a, b, 0.0, a + b);
            arithmetic(FP_SUB, a, b, 0.0, a - b);
            arithmetic(FP_MUL, a, b, 0.0, a * b);
            arithmetic(FP_DIV, a, b, 0.0, a / b);
            arithmetic(FP_SQRT, a * a, b, 0.0, $sqrt(a * a));
            arithmetic(FP_MADD, a, 1.0, b, a + b);
            arithmetic(FP_NMSUB, a, 1.0, b, b - a);
        end
        shared_port();
        integer_results();
        $display("PASS tandem_fpu_tb: %0d results", checked);
        $finish;
    end
endmodule
