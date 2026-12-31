`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Two-cycle pipelined integer multiplier (RV32M) and carryless multiplier (Zbc).
// Stage 1 splits the signed 33x33 product into four independent 17x17 DSP48E1
// PREG=1 partial products (no DSP cascade in E1); Stage 2 sums them and
// selects the 32-bit result. Accepts one operation per cycle when not stalled.
module vortex_mul (
    input  logic                    clk,
    input  logic                    n_rst,
    input  logic                    stall,
    input  logic                    valid_in,
    input  core_uarch_pkg::mul_op_t op_in,
    input  riscv_pkg::word_t        a_in,
    input  riscv_pkg::word_t        b_in,
    output logic                    valid_out,
    output riscv_pkg::word_t        result_out
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic a_signed;
    logic b_signed;
    assign a_signed = op_in inside {MUL_HSS, MUL_HSU};
    assign b_signed = (op_in == MUL_HSS);

    // Split signed 33-bit operands into unsigned 16-bit low and signed 17-bit high:
    //   A = a_hi * 2^16 + a_lo,  B = b_hi * 2^16 + b_lo.
    logic signed [17:0] a_lo_s, b_lo_s;
    logic signed [16:0] a_hi_s, b_hi_s;
    assign a_lo_s = $signed({2'b00, a_in[15:0]});
    assign b_lo_s = $signed({2'b00, b_in[15:0]});
    assign a_hi_s = $signed({a_signed & a_in[31], a_in[31:16]});
    assign b_hi_s = $signed({b_signed & b_in[31], b_in[31:16]});

    // Zbc carryless multiply: split 32 XOR terms into 4 groups of 8 in stage 1.
    logic [62:0] cl_g0, cl_g1, cl_g2, cl_g3;
    always_comb begin
        cl_g0 = 63'b0;
        cl_g1 = 63'b0;
        cl_g2 = 63'b0;
        cl_g3 = 63'b0;
        for (int i = 0; i < 8; i++) begin
            if (b_in[i]) begin
                cl_g0 ^= ({31'b0, a_in} << i);
            end
            if (b_in[i + 8]) begin
                cl_g1 ^= ({31'b0, a_in} << (i + 8));
            end
            if (b_in[i + 16]) begin
                cl_g2 ^= ({31'b0, a_in} << (i + 16));
            end
            if (b_in[i + 24]) begin
                cl_g3 ^= ({31'b0, a_in} << (i + 24));
            end
        end
    end

    logic               s1_valid;
    mul_op_t            s1_op;
    logic signed [35:0] s1_pll;
    logic signed [34:0] s1_plh;
    logic signed [34:0] s1_phl;
    logic signed [33:0] s1_phh;
    logic [62:0]        s1_cl0, s1_cl1, s1_cl2, s1_cl3;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid <= 1'b0;
            s1_op <= MUL_LOW;
        end
        else if (!stall) begin
            s1_valid <= valid_in;
            s1_op <= op_in;
        end
    end

    always_ff @(posedge clk) begin
        if (!stall) begin
            s1_pll <= a_lo_s * b_lo_s;
            s1_plh <= a_lo_s * b_hi_s;
            s1_phl <= a_hi_s * b_lo_s;
            s1_phh <= a_hi_s * b_hi_s;
            s1_cl0 <= cl_g0;
            s1_cl1 <= cl_g1;
            s1_cl2 <= cl_g2;
            s1_cl3 <= cl_g3;
        end
    end

    // Stage 2: 1-LUT 48-bit 3:2 CSA + single 48-bit adder.
    // s1_pll is unsigned 16x16 <= 32 bits, so s1_pll[31:16] and s1_phh[31:0] are disjoint.
    logic [47:0] csa_op0, csa_op1, csa_op2;
    logic [47:0] csa_s, csa_c;
    logic [63:0] full_prod;
    logic [62:0] cl_prod;

    assign csa_op0   = {s1_phh[31:0], s1_pll[31:16]};
    assign csa_op1   = {{13{s1_plh[34]}}, s1_plh};
    assign csa_op2   = {{13{s1_phl[34]}}, s1_phl};
    assign csa_s     = csa_op0 ^ csa_op1 ^ csa_op2;
    assign csa_c     = ((csa_op0 & csa_op1) | (csa_op0 & csa_op2) | (csa_op1 & csa_op2)) << 1;
    assign full_prod = {csa_s + csa_c, s1_pll[15:0]};
    assign cl_prod   = s1_cl0 ^ s1_cl1 ^ s1_cl2 ^ s1_cl3;
    assign valid_out = s1_valid;

    always_comb begin
        case (s1_op)
            MUL_LOW: begin
                result_out = full_prod[31:0];
            end

            MUL_HSS, MUL_HSU, MUL_HUU: begin
                result_out = full_prod[63:32];
            end

            MUL_CLMUL: begin
                result_out = cl_prod[31:0];
            end

            MUL_CLMULH: begin
                result_out = {1'b0, cl_prod[62:32]};
            end

            MUL_CLMULR: begin
                result_out = cl_prod[62:31];
            end

            default: begin
                result_out = 32'b0;
            end
        endcase
    end
endmodule

// Non-blocking Radix-4 (2 bits/cycle) RV32M integer divider with precomputed
// 3*divisor and leading-zero pair skip. Compact and fast on Artix-7 (>200 MHz).
module vortex_div (
    input  logic                    clk,
    input  logic                    n_rst,
    input  logic                    flush,
    input  logic                    start,
    input  core_uarch_pkg::div_op_t op,
    input  riscv_pkg::word_t        a,
    input  riscv_pkg::word_t        b,
    input  logic [4:0]              rd_in,
    input  logic                    ack,
    output logic                    busy,
    output logic                    done,
    output logic [4:0]              rd_out,
    output riscv_pkg::word_t        result
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    typedef enum logic [2:0] {ST_IDLE, ST_PREP, ST_ALIGN, ST_BUSY, ST_FIN, ST_DONE} state_t;
    state_t      state;
    logic [4:0]  steps_left;
    word_t       remainder;
    word_t       quotient;
    word_t       divisor;
    logic [33:0] div3_r; // Precomputed 3 * divisor
    logic        select_rem;
    logic        negate_res;
    logic [4:0]  rd_r;
    word_t       res_r;
    logic        busy_r;
    logic        done_r;

    // Register inputs in ST_IDLE -> ST_PREP -> ST_ALIGN so E1 bypass, magnitude,
    // and LZC/shift each live in short single-cycle stages.
    word_t       a_r;
    word_t       b_r;
    div_op_t     op_r;
    word_t       a_mag_r;
    word_t       b_mag_r;

    logic  signed_op;
    logic  a_neg;
    logic  b_neg;
    word_t a_mag;
    word_t b_mag;
    logic  b_zero;
    assign signed_op = !op_r[0];
    assign a_neg     = signed_op && a_r[31];
    assign b_neg     = signed_op && b_r[31];
    assign a_mag     = a_neg ? -a_r : a_r;
    assign b_mag     = b_neg ? -b_r : b_r;
    assign b_zero    = (b_r == 32'b0);

    // Balanced 16-input binary tree counting leading zero 2-bit pairs in a_mag_r.
    logic [4:0] zero_pairs;
    word_t      aligned_div;
    always_comb begin
        logic [15:0] p;
        logic [7:0]  v8;
        logic [3:0]  v4;
        logic [1:0]  v2;
        logic [3:0]  zp;
        v8 = 8'b0;
        v4 = 4'b0;
        v2 = 2'b0;
        zp = 4'b0;
        for (int g = 0; g < 16; g++) begin
            p[g] = |a_mag_r[g * 2 +: 2];
        end
        if (p == 16'b0) begin
            zero_pairs = 5'd16;
        end
        else begin
            zp[3] = ~(|p[15:8]);
            v8    = zp[3] ? p[7:0] : p[15:8];
            zp[2] = ~(|v8[7:4]);
            v4    = zp[2] ? v8[3:0] : v8[7:4];
            zp[1] = ~(|v4[3:2]);
            v2    = zp[1] ? v4[1:0] : v4[3:2];
            zp[0] = ~v2[1];
            zero_pairs = {1'b0, zp};
        end
        aligned_div = a_mag_r << {zero_pairs[3:0], 1'b0};
    end

    // Radix-4 restoring subtraction step using precomputed 3 * divisor.
    logic [33:0] partial;
    logic [34:0] d1_diff, d2_diff, d3_diff;
    logic [1:0]  digit;
    word_t       next_rem;
    word_t       next_quot;

    assign partial = {remainder, quotient[31:30]};
    assign d1_diff = {1'b0, partial} - {3'b0, divisor};
    assign d2_diff = {1'b0, partial} - {2'b0, divisor, 1'b0};
    assign d3_diff = {1'b0, partial} - {1'b0, div3_r};

    always_comb begin
        if (!d3_diff[34]) begin
            digit    = 2'd3;
            next_rem = d3_diff[31:0];
        end
        else if (!d2_diff[34]) begin
            digit    = 2'd2;
            next_rem = d2_diff[31:0];
        end
        else if (!d1_diff[34]) begin
            digit    = 2'd1;
            next_rem = d1_diff[31:0];
        end
        else begin
            digit    = 2'd0;
            next_rem = partial[31:0];
        end
    end
    assign next_quot = {quotient[29:0], digit};

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state      <= ST_IDLE;
            steps_left <= 5'd0;
            remainder  <= 32'b0;
            quotient   <= 32'b0;
            divisor    <= 32'b0;
            div3_r     <= 34'b0;
            select_rem <= 1'b0;
            negate_res <= 1'b0;
            rd_r       <= 5'd0;
            res_r      <= 32'b0;
            busy_r     <= 1'b0;
            done_r     <= 1'b0;
            a_r        <= 32'b0;
            b_r        <= 32'b0;
            op_r       <= DIV_S;
            a_mag_r    <= 32'b0;
            b_mag_r    <= 32'b0;
        end
        else if (flush) begin
            state  <= ST_IDLE;
            busy_r <= 1'b0;
            done_r <= 1'b0;
        end
        else begin
            case (state)
                ST_IDLE: begin
                    if (start) begin
                        a_r    <= a;
                        b_r    <= b;
                        op_r   <= op;
                        rd_r   <= rd_in;
                        busy_r <= 1'b1;
                        state  <= ST_PREP;
                    end
                end

                ST_PREP: begin
                    select_rem <= op_r[1];
                    negate_res <= op_r[1] ? a_neg : ((a_neg ^ b_neg) && !b_zero);
                    a_mag_r    <= a_mag;
                    b_mag_r    <= b_mag;
                    divisor    <= b_mag;
                    if (b_zero) begin
                        remainder <= a_mag;
                        quotient  <= 32'hffff_ffff;
                        state     <= ST_FIN;
                    end
                    else begin
                        state <= ST_ALIGN;
                    end
                end

                ST_ALIGN: begin
                    div3_r <= {1'b0, b_mag_r, 1'b0} + {2'b0, b_mag_r};
                    if (zero_pairs == 5'd16) begin
                        remainder <= 32'b0;
                        quotient  <= 32'b0;
                        state     <= ST_FIN;
                    end
                    else begin
                        remainder  <= 32'b0;
                        quotient   <= aligned_div;
                        steps_left <= 5'd16 - zero_pairs;
                        state      <= ST_BUSY;
                    end
                end

                ST_BUSY: begin
                    remainder <= next_rem;
                    quotient  <= next_quot;
                    if (steps_left == 5'd1) begin
                        state <= ST_FIN;
                    end
                    else begin
                        steps_left <= steps_left - 5'd1;
                    end
                end

                ST_FIN: begin
                    res_r  <= negate_res ? -(select_rem ? remainder : quotient)
                                         :  (select_rem ? remainder : quotient);
                    done_r <= 1'b1;
                    state  <= ST_DONE;
                end

                ST_DONE: begin
                    if (ack) begin
                        done_r <= 1'b0;
                        busy_r <= 1'b0;
                        state  <= ST_IDLE;
                    end
                end

                default: begin
                    busy_r <= 1'b0;
                    done_r <= 1'b0;
                    state  <= ST_IDLE;
                end
            endcase
        end
    end

    assign result  = res_r;
    assign rd_out  = rd_r;
    assign done    = done_r;
    assign busy    = busy_r;
endmodule
