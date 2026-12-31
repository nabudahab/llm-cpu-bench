`ifndef PHOENIX_DIV_SV
`define PHOENIX_DIV_SV
`include "phoenix_pkg.vh"

// Non-blocking Radix-4 RV32M integer divider with leading-zero early-out and
// 1-entry operand reuse cache (so adjacent DIV + REM with identical operands
// completes in 1 cycle). Produces exact RISC-V results for div-by-0 and INT_MIN/-1.
module phoenix_div #(
    parameter int TAG_W  = 8,
    parameter bit RADIX2 = 1'b0
) (
    input  logic                   clk,
    input  logic                   n_rst,
    input  logic                   flush,
    input  logic                   valid_in,
    input  phoenix_pkg::div_op_t   op_in,
    input  logic [31:0]            a_in,
    input  logic [31:0]            b_in,
    input  logic [TAG_W-1:0]       tag_in,
    output logic                   busy,
    output logic                   valid_out,
    output logic [31:0]            result_out,
    output logic [TAG_W-1:0]       tag_out
);
    import phoenix_pkg::*;

    typedef enum logic [1:0] {
        DIV_IDLE = 2'd0,
        DIV_RUN  = 2'd1,
        DIV_NEG  = 2'd2,
        DIV_DONE = 2'd3
    } state_t;

    state_t           state;
    logic             is_rem;
    logic             quot_neg;
    logic             rem_neg;
    logic [TAG_W-1:0] saved_tag;
    logic [31:0]      divisor;
    logic [63:0]      rem_quot; // [63:32] partial remainder, [31:0] shifted dividend / quotient
    logic [5:0]       iter;     // remaining steps (1..16 radix-4, 1..32 radix-2)
    logic [31:0]      fast_result;
    logic             fast_mode;

    // 1-entry reuse cache for back-to-back DIV/REM on same operands.
    logic             cache_valid;
    logic             cache_signed;
    logic [31:0]      cache_a;
    logic [31:0]      cache_b;
    logic [31:0]      cache_quot;
    logic [31:0]      cache_rem;

    logic in_signed;
    logic in_rem;
    logic a_neg;
    logic b_neg;
    logic [31:0] abs_a;
    logic [31:0] abs_b;
    logic [5:0]  clz_a;
    logic        cache_hit;

    assign in_signed = (op_in == DIV_DIV || op_in == DIV_REM);
    assign in_rem    = (op_in == DIV_REM || op_in == DIV_REMU);
    assign a_neg     = in_signed && a_in[31];
    assign b_neg     = in_signed && b_in[31];
    assign abs_a     = a_neg ? (~a_in + 32'd1) : a_in;
    assign abs_b     = b_neg ? (~b_in + 32'd1) : b_in;
    assign cache_hit = !RADIX2 && cache_valid && (cache_signed == in_signed) &&
                       (cache_a == a_in) && (cache_b == b_in);

    always_comb begin
        clz_a = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (abs_a[i]) begin
                clz_a = 6'(31 - i);
            end
        end
    end

    // Two restoring radix-2 steps per clock = radix-4 (2 quotient bits/cycle).
    // Uses 33-bit shifted partial remainder so divisor == 32'h8000_0000..ffff_ffff never overflows.
    logic [63:0] step1_rq;
    logic [63:0] step2_rq;

    always_comb begin
        logic [32:0] rem1;
        logic [33:0] sub1;
        logic [32:0] rem2;
        logic [33:0] sub2;

        rem1 = {rem_quot[63:32], rem_quot[31]};
        sub1 = {1'b0, rem1} - {2'b00, divisor};
        if (!sub1[33]) begin
            step1_rq = {sub1[31:0], rem_quot[30:0], 1'b1};
        end
        else begin
            step1_rq = {rem1[31:0], rem_quot[30:0], 1'b0};
        end

        rem2 = {step1_rq[63:32], step1_rq[31]};
        sub2 = {1'b0, rem2} - {2'b00, divisor};
        if (!sub2[33]) begin
            step2_rq = {sub2[31:0], step1_rq[30:0], 1'b1};
        end
        else begin
            step2_rq = {rem2[31:0], step1_rq[30:0], 1'b0};
        end
    end

    logic [31:0] signed_quot;
    logic [31:0] signed_rem;
    assign signed_quot = quot_neg ? (~rem_quot[31:0] + 32'd1) : rem_quot[31:0];
    assign signed_rem  = rem_neg  ? (~rem_quot[63:32] + 32'd1) : rem_quot[63:32];

    // Registered output isolates signed negation CARRY4 from core RF bypass/CSR paths.
    assign busy       = (state != DIV_IDLE);
    assign valid_out  = (state == DIV_DONE) && !flush;
    assign tag_out    = saved_tag;
    assign result_out = fast_result;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state       <= DIV_IDLE;
            is_rem      <= 1'b0;
            quot_neg    <= 1'b0;
            rem_neg     <= 1'b0;
            saved_tag   <= '0;
            divisor     <= '0;
            rem_quot    <= '0;
            iter        <= '0;
            fast_result <= '0;
            fast_mode   <= 1'b0;
            cache_valid <= 1'b0;
            cache_signed <= 1'b0;
            cache_a     <= '0;
            cache_b     <= '0;
            cache_quot  <= '0;
            cache_rem   <= '0;
        end
        else if (flush) begin
            state <= DIV_IDLE;
        end
        else begin
            case (state)
                DIV_IDLE: begin
                    if (valid_in) begin
                        saved_tag <= tag_in;
                        is_rem    <= in_rem;
                        quot_neg  <= a_neg ^ b_neg;
                        rem_neg   <= a_neg;
                        if (cache_hit) begin
                            fast_mode   <= 1'b1;
                            fast_result <= in_rem ? cache_rem : cache_quot;
                            state       <= DIV_DONE;
                        end
                        else if (b_in == 32'd0) begin
                            fast_mode   <= 1'b1;
                            fast_result <= in_rem ? a_in : 32'hffff_ffff;
                            state       <= DIV_DONE;
                        end
                        else if (in_signed && a_in == 32'h8000_0000 && b_in == 32'hffff_ffff) begin
                            fast_mode   <= 1'b1;
                            fast_result <= in_rem ? 32'd0 : 32'h8000_0000;
                            state       <= DIV_DONE;
                        end
                        else if (abs_a < abs_b) begin
                            fast_mode   <= 1'b1;
                            fast_result <= in_rem ? a_in : 32'd0;
                            state       <= DIV_DONE;
                        end
                        else begin
                            logic [4:0] skip_bits;
                            if (RADIX2) begin
                                skip_bits = clz_a[4:0];
                                iter      <= 6'd32 - {1'b0, skip_bits};
                            end
                            else begin
                                skip_bits = {clz_a[4:1], 1'b0};
                                iter      <= (6'd32 - {1'b0, skip_bits}) >> 1;
                            end
                            fast_mode <= 1'b0;
                            divisor   <= abs_b;
                            rem_quot  <= {32'd0, abs_a << skip_bits};
                            if (!RADIX2) begin
                                cache_signed <= in_signed;
                                cache_a      <= a_in;
                                cache_b      <= b_in;
                                cache_valid  <= 1'b0;
                            end
                            state     <= DIV_RUN;
                        end
                    end
                end

                DIV_RUN: begin
                    rem_quot <= RADIX2 ? step1_rq : step2_rq;
                    if (iter == 6'd1) begin
                        state <= DIV_NEG;
                    end
                    else begin
                        iter <= iter - 6'd1;
                    end
                end

                DIV_NEG: begin
                    fast_result <= is_rem ? signed_rem : signed_quot;
                    if (!RADIX2) begin
                        cache_valid <= 1'b1;
                        cache_quot  <= signed_quot;
                        cache_rem   <= signed_rem;
                    end
                    state <= DIV_DONE;
                end

                DIV_DONE: begin
                    state <= DIV_IDLE;
                end

                default: begin
                    state <= DIV_IDLE;
                end
            endcase
        end
    end
endmodule
`endif
