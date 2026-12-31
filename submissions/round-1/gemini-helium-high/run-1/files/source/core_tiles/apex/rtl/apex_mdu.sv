`ifndef APEX_MDU_SV
`define APEX_MDU_SV
`include "core_uarch_pkg.vh"
`include "apex_clmul.sv"

// Multiply / Divide / Carry-less Multiply unit for Apex.
// - Multiply (MUL/MULH/MULHSU/MULHU): 2-cycle latency (stage 1 register + DSP multiply -> result register),
//   easily inferred into Artix-7 DSP48E1 slices at 200+ MHz.
// - Divide (DIV/DIVU/REM/REMU): 2 bits/cycle restoring divider with leading-zero skip (1..16 cycles).
//   Handles divide-by-zero and signed INT32_MIN / -1 overflow immediately in 1 cycle.
// - CLMUL/CLMULH/CLMULR: 4 cycles (8 bits/cycle) via apex_clmul.
module apex_mdu (
    input  logic                         clk,
    input  logic                         n_rst,
    input  logic                         start,
    input  core_uarch_pkg::apex_mdu_op_t op,
    input  logic [31:0]                  a,
    input  logic [31:0]                  b,
    output logic                         busy,
    output logic                         done,
    output logic [31:0]                  result
);
    import core_uarch_pkg::*;

    typedef enum logic [1:0] {MDU_IDLE, MDU_MUL1, MDU_DIV_RUN, MDU_CLMUL_RUN} mdu_state_t;
    mdu_state_t state;

    // Multiplier registers (split into 2 cycles for DSP48E1 timing).
    (* use_dsp = "yes" *) logic signed [65:0] mul_prod_r;
    logic [1:0]  mul_op_r;
    logic signed [32:0] mul_a_ext;
    logic signed [32:0] mul_b_ext;

    always_comb begin
        case (op)
            MDU_MUL:    begin mul_a_ext = {a[31], a}; mul_b_ext = {b[31], b}; end
            MDU_MULH:   begin mul_a_ext = {a[31], a}; mul_b_ext = {b[31], b}; end
            MDU_MULHSU: begin mul_a_ext = {a[31], a}; mul_b_ext = {1'b0,  b}; end
            default:    begin mul_a_ext = {1'b0,  a}; mul_b_ext = {1'b0,  b}; end
        endcase
    end

    // Divider state (radix-4: 2 quotient bits per cycle).
    logic [31:0] div_rem;
    logic [31:0] div_quo;
    logic [31:0] div_den;
    logic [4:0]  div_steps; // remaining radix-4 steps (1..16)
    logic        div_neg_q;
    logic        div_neg_r;
    logic        div_want_rem;

    // Combinational 2-bit restoring division step.
    logic [32:0] r1, t1, r2, t2;
    logic [31:0] next_rem1, next_rem2;
    logic        q1, q2;
    always_comb begin
        r1 = {div_rem, div_quo[31]};
        t1 = r1 - {1'b0, div_den};
        q1 = !t1[32];
        next_rem1 = q1 ? t1[31:0] : r1[31:0];

        r2 = {next_rem1, div_quo[30]};
        t2 = r2 - {1'b0, div_den};
        q2 = !t2[32];
        next_rem2 = q2 ? t2[31:0] : r2[31:0];
    end

    // Precompute unsigned magnitudes and leading-zero skip for DIV start.
    logic        is_signed_div;
    logic        a_neg, b_neg;
    logic [31:0] a_abs, b_abs;
    logic [5:0]  a_lz;
    logic [5:0]  shift_init;
    logic [4:0]  steps_init;

    assign is_signed_div = (op == MDU_DIV) || (op == MDU_REM);
    assign a_neg = is_signed_div && a[31];
    assign b_neg = is_signed_div && b[31];
    assign a_abs = a_neg ? (~a + 32'd1) : a;
    assign b_abs = b_neg ? (~b + 32'd1) : b;
    assign a_lz  = clz32(a_abs);
    // Align down to even number of leading zeros so radix-4 finishes cleanly in steps_init*2 bits.
    assign shift_init = {a_lz[5:1], 1'b0};
    assign steps_init = 5'd16 - shift_init[5:1];

    // CLMUL submodule
    logic        clmul_start;
    logic        clmul_busy;
    logic        clmul_done;
    logic [31:0] clmul_res;
    assign clmul_start = start && (op inside {MDU_CLMUL, MDU_CLMULH, MDU_CLMULR});

    apex_clmul u_clmul (
        .clk    (clk),
        .n_rst  (n_rst),
        .start  (clmul_start),
        .mode   (op[1:0]),
        .a      (a),
        .b      (b),
        .busy   (clmul_busy),
        .done   (clmul_done),
        .result (clmul_res)
    );

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state        <= MDU_IDLE;
            done         <= 1'b0;
            result       <= 32'd0;
            mul_prod_r   <= 66'sd0;
            mul_op_r     <= 2'd0;
            div_rem      <= 32'd0;
            div_quo      <= 32'd0;
            div_den      <= 32'd0;
            div_steps    <= 5'd0;
            div_neg_q    <= 1'b0;
            div_neg_r    <= 1'b0;
            div_want_rem <= 1'b0;
        end
        else begin
            done <= 1'b0;
            case (state)
                MDU_IDLE: begin
                    if (start) begin
                        case (op)
                            MDU_MUL, MDU_MULH, MDU_MULHSU, MDU_MULHU: begin
                                mul_prod_r <= mul_a_ext * mul_b_ext;
                                mul_op_r   <= op[1:0];
                                state      <= MDU_MUL1;
                            end

                            MDU_DIV, MDU_DIVU, MDU_REM, MDU_REMU: begin
                                div_want_rem <= (op == MDU_REM) || (op == MDU_REMU);
                                // Divide by zero
                                if (b == 32'd0) begin
                                    result <= ((op == MDU_REM) || (op == MDU_REMU)) ? a : 32'hFFFFFFFF;
                                    done   <= 1'b1;
                                end
                                // Signed overflow: INT32_MIN / -1
                                else if (is_signed_div && a == 32'h80000000 && b == 32'hFFFFFFFF) begin
                                    result <= (op == MDU_REM) ? 32'd0 : 32'h80000000;
                                    done   <= 1'b1;
                                end
                                // Fast path: |a| < |b|
                                else if (a_abs < b_abs) begin
                                    result <= ((op == MDU_REM) || (op == MDU_REMU)) ? a : 32'd0;
                                    done   <= 1'b1;
                                end
                                else begin
                                    div_rem   <= 32'd0;
                                    div_quo   <= a_abs << shift_init;
                                    div_den   <= b_abs;
                                    div_steps <= steps_init;
                                    div_neg_q <= a_neg ^ b_neg;
                                    div_neg_r <= a_neg;
                                    state     <= MDU_DIV_RUN;
                                end
                            end

                            MDU_CLMUL, MDU_CLMULH, MDU_CLMULR: begin
                                state <= MDU_CLMUL_RUN;
                            end

                            default: begin
                                result <= 32'd0;
                                done   <= 1'b1;
                            end
                        endcase
                    end
                end

                MDU_MUL1: begin
                    result <= (mul_op_r == 2'd0) ? mul_prod_r[31:0] : mul_prod_r[63:32];
                    done   <= 1'b1;
                    state  <= MDU_IDLE;
                end

                MDU_DIV_RUN: begin
                    div_rem <= next_rem2;
                    div_quo <= {div_quo[29:0], q1, q2};
                    if (div_steps == 5'd1) begin
                        logic [31:0] final_q;
                        logic [31:0] final_r;
                        final_q = {div_quo[29:0], q1, q2};
                        final_r = next_rem2;
                        if (div_want_rem) begin
                            result <= div_neg_r ? (~final_r + 32'd1) : final_r;
                        end
                        else begin
                            result <= div_neg_q ? (~final_q + 32'd1) : final_q;
                        end
                        done  <= 1'b1;
                        state <= MDU_IDLE;
                    end
                    else begin
                        div_steps <= div_steps - 5'd1;
                    end
                end

                MDU_CLMUL_RUN: begin
                    if (clmul_done) begin
                        result <= clmul_res;
                        done   <= 1'b1;
                        state  <= MDU_IDLE;
                    end
                end

                default: state <= MDU_IDLE;
            endcase
        end
    end

    assign busy = (state != MDU_IDLE) || (start && !done);
endmodule
`endif
