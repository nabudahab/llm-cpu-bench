`timescale 1ns/1ps

// multiplier on a 100 MHz clock with a new operation every cycle, so each result
// overlaps two others. Stimulus: all pairs of corner operands with all seven
// operations, one-hot operands, and random operands. References: 66-bit products of
// extended operands and bit scans. Checks that result belongs to the operation taken
// two edges earlier.
// Run: make sim source/core_tiles/vela/core.toml BENCH=multiplier_tb
module multiplier_tb;
    // funct3 values 0 to 3, then the counts
    typedef enum int {MUL, MULH, MULHSU, MULHU, CLZ, CTZ, CPOP} operation_t;

    localparam int CORNER_COUNT = 16;
    localparam logic [31:0] CORNERS [CORNER_COUNT] = '{
        32'h00000000, 32'h00000001, 32'hffffffff, 32'h80000000, 32'h7fffffff, 32'h80000001, 32'hfffffffe,
        32'h0001ffff, 32'h00020000, 32'hfffe0000, 32'h00ffffff, 32'h01000000, 32'hff000000, 32'h0000ffff,
        32'haaaaaaaa, 32'h55555555
    };

    logic clk = 1'b0;
    logic is_count = 1'b0;
    logic [1:0] count_op = '0;
    logic [1:0] funct3 = '0;
    logic [31:0] a = '0;
    logic [31:0] b = '0;
    logic [31:0] result;

    typedef struct {
        bit valid;
        operation_t operation;
        logic [31:0] a;
        logic [31:0] b;
        logic [31:0] result;
    } expected_t;
    expected_t stage [2]; // [1] is due
    int checked = 0;

    multiplier DUT (
        .clk(clk), .is_count(is_count), .count_op(count_op), .funct3(funct3), .a(a), .b(b), .result(result)
    );
    always #5 clk = !clk;

    function automatic logic [31:0] reference_result(
        input operation_t operation,
        input logic [31:0] x,
        input logic [31:0] y
    );
        logic signed [65:0] wide_x;
        logic signed [65:0] wide_y;
        logic signed [65:0] product;
        int count;
        wide_x = operation == MULHU ? 66'(x) : 66'(signed'(x));
        wide_y = (operation == MULHU || operation == MULHSU) ? 66'(y) : 66'(signed'(y));
        product = wide_x * wide_y;
        count = 0;
        case (operation)
            MUL: begin
                return product[31:0];
            end

            MULH, MULHSU, MULHU: begin
                return product[63:32];
            end

            CLZ: begin
                while (count < 32 && !x[31-count]) begin
                    count++;
                end
                return count;
            end

            CTZ: begin
                while (count < 32 && !x[count]) begin
                    count++;
                end
                return count;
            end

            default: begin // CPOP
                return $countones(x);
            end
        endcase
    endfunction

    // Checks the operation that is due and starts another one.
    task automatic start(input operation_t operation, input logic [31:0] x, input logic [31:0] y);
        @(negedge clk);
        if (stage[1].valid) begin
            assert (result === stage[1].result)
                else begin
                    $fatal(1, "%s a %h b %h: result %h, expected %h", stage[1].operation.name(), stage[1].a,
                        stage[1].b, result, stage[1].result);
                end
            checked++;
        end
        stage[1] = stage[0];
        stage[0].valid = 1'b1;
        stage[0].operation = operation;
        stage[0].a = x;
        stage[0].b = y;
        stage[0].result = reference_result(operation, x, y);
        is_count = operation >= CLZ;
        count_op = is_count ? 2'(operation - CLZ) : 2'($urandom);
        funct3 = is_count ? 2'($urandom) : 2'(operation);
        a = x;
        b = y;
    endtask

    initial begin
        for (int i = 0; i < CORNER_COUNT; i++) begin
            for (int j = 0; j < CORNER_COUNT; j++) begin
                for (int operation = 0; operation < 7; operation++) begin
                    start(operation_t'(operation), CORNERS[i], CORNERS[j]);
                end
            end
        end
        for (int i = 0; i < 32; i++) begin
            for (int operation = 0; operation < 7; operation++) begin
                start(operation_t'(operation), 32'd1 << i, $urandom);
                start(operation_t'(operation), 32'hffffffff << i, 32'd1 << $urandom_range(31));
                start(operation_t'(operation), $urandom >> i, $urandom >> $urandom_range(31));
            end
        end
        repeat (300000) begin
            start(operation_t'($urandom_range(6)), $urandom, $urandom);
        end
        repeat (2) begin
            start(MUL, '0, '0); // brings out the last two results
        end
        assert (checked > 300000)
            else begin
                $fatal(1, "only %0d results checked", checked);
            end
        $display("PASS: multiplier_tb");
        $finish;
    end
endmodule
