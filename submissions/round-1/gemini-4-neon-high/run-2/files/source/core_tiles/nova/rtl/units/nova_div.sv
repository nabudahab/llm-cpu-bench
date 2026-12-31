`ifndef NOVA_DIV_SV
`define NOVA_DIV_SV
`include "nova_pkg.vh"

// Iterative radix-4 (2 quotient bits/cycle) RV32M divider with leading-zero skip
// and 1-cycle fast paths for divide-by-zero and signed overflow (INT_MIN / -1).
// Non-pipelined: accepts a new request when !busy; pulses done for 1 cycle with result.
// flush cancels any in-progress division on a branch mispredict or trap.
module nova_div (
    input  logic                   clk,
    input  logic                   n_rst,
    input  logic                   flush,
    input  logic                   start,
    input  nova_pkg::nova_div_op_t op_in,
    input  logic [31:0]            dividend,
    input  logic [31:0]            divisor,
    output logic                   busy,
    output logic                   done,
    output logic [31:0]            result
);
    import nova_pkg::*;

    typedef enum logic [1:0] {DIV_IDLE, DIV_RUN, DIV_SIGN} div_state_t;
    div_state_t state;

    logic        is_signed_in;
    logic        is_rem_in;
    logic        a_neg_in;
    logic        b_neg_in;
    logic [31:0] a_mag_in;
    logic [31:0] b_mag_in;
    logic        div_zero_in;
    logic        overflow_in;

    assign is_signed_in = (op_in == NDIV_DIV) || (op_in == NDIV_REM);
    assign is_rem_in    = (op_in == NDIV_REM) || (op_in == NDIV_REMU);
    assign a_neg_in     = is_signed_in && dividend[31];
    assign b_neg_in     = is_signed_in && divisor[31];
    assign a_mag_in     = a_neg_in ? (32'd0 - dividend) : dividend;
    assign b_mag_in     = b_neg_in ? (32'd0 - divisor)  : divisor;
    assign div_zero_in  = (divisor == 32'd0);
    assign overflow_in  = is_signed_in && (dividend == 32'h8000_0000) && (divisor == 32'hffff_ffff);

    // Count leading zero 2-bit pairs in a_mag_in to skip empty iterations.
    logic [3:0] lz_pairs;
    always_comb begin
        lz_pairs = 4'd15; // At least 1 iteration even if dividend == 0
        for (int p = 0; p < 16; p++) begin
            if (|a_mag_in[2*p +: 2]) begin
                lz_pairs = 4'(15 - p);
            end
        end
    end

    logic [31:0] rem_r;
    logic [31:0] quot_r;
    logic [31:0] div_r;
    logic [3:0]  iters_left;
    logic        rem_sel_r;
    logic        q_neg_r;
    logic        r_neg_r;
    logic        fast_done_r;
    logic [31:0] fast_result_r;

    // Two restoring steps per clock cycle (radix-4).
    logic [32:0] rem_s1;
    logic [32:0] diff_s1;
    logic        qbit_1;
    logic [31:0] rem_after_1;

    logic [32:0] rem_s2;
    logic [32:0] diff_s2;
    logic        qbit_0;
    logic [31:0] rem_after_2;

    always_comb begin
        rem_s1      = {rem_r, quot_r[31]};
        diff_s1     = rem_s1 - {1'b0, div_r};
        qbit_1      = !diff_s1[32];
        rem_after_1 = qbit_1 ? diff_s1[31:0] : rem_s1[31:0];

        rem_s2      = {rem_after_1, quot_r[30]};
        diff_s2     = rem_s2 - {1'b0, div_r};
        qbit_0      = !diff_s2[32];
        rem_after_2 = qbit_0 ? diff_s2[31:0] : rem_s2[31:0];
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state         <= DIV_IDLE;
            rem_r         <= 32'd0;
            quot_r        <= 32'd0;
            div_r         <= 32'd0;
            iters_left    <= 4'd0;
            rem_sel_r     <= 1'b0;
            q_neg_r       <= 1'b0;
            r_neg_r       <= 1'b0;
            fast_done_r   <= 1'b0;
            fast_result_r <= 32'd0;
        end
        else if (flush) begin
            state       <= DIV_IDLE;
            fast_done_r <= 1'b0;
        end
        else begin
            fast_done_r <= 1'b0;
            case (state)
                DIV_IDLE: begin
                    if (start) begin
                        if (div_zero_in) begin
                            fast_done_r   <= 1'b1;
                            fast_result_r <= is_rem_in ? dividend : 32'hffff_ffff;
                        end
                        else if (overflow_in) begin
                            fast_done_r   <= 1'b1;
                            fast_result_r <= is_rem_in ? 32'd0 : 32'h8000_0000;
                        end
                        else begin
                            rem_r      <= 32'd0;
                            quot_r     <= a_mag_in << (lz_pairs * 2);
                            div_r      <= b_mag_in;
                            iters_left <= 4'd15 - lz_pairs;
                            rem_sel_r  <= is_rem_in;
                            q_neg_r    <= a_neg_in ^ b_neg_in;
                            r_neg_r    <= a_neg_in;
                            state      <= DIV_RUN;
                        end
                    end
                end

                DIV_RUN: begin
                    rem_r  <= rem_after_2;
                    quot_r <= {quot_r[29:0], qbit_1, qbit_0};
                    if (iters_left == 4'd0) begin
                        state <= DIV_SIGN;
                    end
                    else begin
                        iters_left <= iters_left - 4'd1;
                    end
                end

                DIV_SIGN: begin
                    state <= DIV_IDLE;
                end

                default: begin
                    state <= DIV_IDLE;
                end
            endcase
        end
    end

    logic [31:0] signed_quot;
    logic [31:0] signed_rem;
    assign signed_quot = q_neg_r ? (32'd0 - quot_r) : quot_r;
    assign signed_rem  = r_neg_r ? (32'd0 - rem_r)  : rem_r;

    assign busy   = (state != DIV_IDLE);
    assign done   = fast_done_r || (state == DIV_SIGN);
    assign result = fast_done_r ? fast_result_r : (rem_sel_r ? signed_rem : signed_quot);
endmodule
`endif
