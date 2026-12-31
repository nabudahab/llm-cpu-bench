`include "apex_pkg.vh"

// Integer multiply (2-cycle pipelined, DSP48-friendly) and radix-4 restoring
// divider with fast zero/overflow/early-exit paths (2..18 cycles).
module apex_muldiv (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              flush,

    // Pipelined multiplier
    input  logic              mul_valid_in,
    input  apex_pkg::mul_op_t mul_op_in,
    input  logic [31:0]       mul_a,
    input  logic [31:0]       mul_b,
    input  logic [4:0]        mul_rd_in,
    output logic              mul_valid_out,
    output logic [31:0]       mul_res_out,
    output logic [4:0]        mul_rd_out,

    // Iterative divider
    input  logic              div_start,
    input  apex_pkg::div_op_t div_op_in,
    input  logic [31:0]       div_a,
    input  logic [31:0]       div_b,
    input  logic [4:0]        div_rd_in,
    output logic              div_busy,
    output logic              div_done,
    output logic [31:0]       div_res_out,
    output logic [4:0]        div_rd_out
);
    import apex_pkg::*;

    // ---- 2-stage signed 33x33 multiplier (Vivado maps cleanly to 4 DSP48E1s) ----
    logic signed [32:0] m_a_ext;
    logic signed [32:0] m_b_ext;
    logic signed [65:0] m_prod_r;
    logic               m_high_r;
    logic               m_valid_r;
    logic [4:0]         m_rd_r;

    always_comb begin
        case (mul_op_in)
            MUL_MULH: begin
                m_a_ext = {mul_a[31], mul_a};
                m_b_ext = {mul_b[31], mul_b};
            end
            MUL_MULHSU: begin
                m_a_ext = {mul_a[31], mul_a};
                m_b_ext = {1'b0, mul_b};
            end
            default: begin
                // MUL and MULHU: unsigned (low 32 bits match signed/unsigned)
                m_a_ext = {1'b0, mul_a};
                m_b_ext = {1'b0, mul_b};
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            m_valid_r <= 1'b0;
            m_prod_r  <= '0;
            m_high_r  <= 1'b0;
            m_rd_r    <= '0;
        end
        else if (flush) begin
            m_valid_r <= 1'b0;
        end
        else begin
            m_valid_r <= mul_valid_in;
            m_prod_r  <= m_a_ext * m_b_ext;
            m_high_r  <= (mul_op_in != MUL_MUL);
            m_rd_r    <= mul_rd_in;
        end
    end

    assign mul_valid_out = m_valid_r;
    assign mul_res_out   = m_high_r ? m_prod_r[63:32] : m_prod_r[31:0];
    assign mul_rd_out    = m_rd_r;

    // ---- Radix-4 (2 bits/cycle) restoring unsigned divider with early exit ----
    typedef enum logic [1:0] {
        D_IDLE = 2'd0,
        D_PREP = 2'd1,
        D_RUN  = 2'd2,
        D_FIN  = 2'd3
    } dstate_t;

    dstate_t     dstate;
    logic [31:0] denom;
    logic [31:0] quot;
    logic [32:0] rem;
    logic [4:0]  steps;
    logic        q_neg;
    logic        r_neg;
    logic        want_rem;
    logic [4:0]  d_rd;
    div_op_t     d_op_r;
    logic [31:0] d_a_r;
    logic [31:0] d_b_r;

    logic        is_signed;
    logic        a_neg;
    logic        b_neg;
    logic [31:0] abs_a;
    logic [31:0] abs_b;

    // Two radix-2 steps per cycle (radix-4 restoring)
    logic [32:0] s1_rem, s1_sub, r1;
    logic [32:0] s2_rem, s2_sub, r2;
    logic        q1, q2;

    always_comb begin
        s1_rem = {rem[31:0], quot[31]};
        s1_sub = s1_rem - {1'b0, denom};
        q1     = !s1_sub[32];
        r1     = q1 ? s1_sub : s1_rem;

        s2_rem = {r1[31:0], quot[30]};
        s2_sub = s2_rem - {1'b0, denom};
        q2     = !s2_sub[32];
        r2     = q2 ? s2_sub : s2_rem;
    end

    assign is_signed = (d_op_r == DIV_DIV) || (d_op_r == DIV_REM);
    assign a_neg     = is_signed && d_a_r[31];
    assign b_neg     = is_signed && d_b_r[31];
    assign abs_a     = a_neg ? (32'd0 - d_a_r) : d_a_r;
    assign abs_b     = b_neg ? (32'd0 - d_b_r) : d_b_r;

    assign div_busy = (dstate != D_IDLE);

    // Leading-zero helper for fast early exit on small dividends (common in C!)
    function automatic logic [4:0] skip_pairs(input logic [31:0] x);
        logic [5:0] lz;
        lz = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (x[i]) begin
                lz = 6'(31 - i);
            end
        end
        return lz[5:1]; // pairs of leading zero bits (0..15)
    endfunction

    logic [4:0] sp;
    logic [31:0] abs_a_shifted;
    always_comb begin
        sp = skip_pairs(abs_a);
        abs_a_shifted = abs_a;
        if (sp[0]) abs_a_shifted = {abs_a_shifted[29:0], 2'b0};
        if (sp[1]) abs_a_shifted = {abs_a_shifted[27:0], 4'b0};
        if (sp[2]) abs_a_shifted = {abs_a_shifted[23:0], 8'b0};
        if (sp[3]) abs_a_shifted = {abs_a_shifted[15:0], 16'b0};
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            dstate      <= D_IDLE;
            denom       <= '0;
            quot        <= '0;
            rem         <= '0;
            steps       <= '0;
            q_neg       <= 1'b0;
            r_neg       <= 1'b0;
            want_rem    <= 1'b0;
            d_rd        <= '0;
            d_op_r      <= DIV_DIV;
            d_a_r       <= '0;
            d_b_r       <= '0;
            div_done    <= 1'b0;
            div_res_out <= '0;
            div_rd_out  <= '0;
        end
        else if (flush) begin
            dstate   <= D_IDLE;
            div_done <= 1'b0;
        end
        else begin
            div_done <= 1'b0;
            case (dstate)
                D_IDLE: begin
                    if (div_start) begin
                        d_rd   <= div_rd_in;
                        d_op_r <= div_op_in;
                        d_a_r  <= div_a;
                        d_b_r  <= div_b;
                        dstate <= D_PREP;
                    end
                end

                // Compute abs/CLZ/shift from registered operands so EX forwarding never drives quot_reg.
                D_PREP: begin
                    want_rem <= (d_op_r == DIV_REM) || (d_op_r == DIV_REMU);
                    if (d_b_r == 32'd0) begin
                        div_done    <= 1'b1;
                        div_rd_out  <= d_rd;
                        div_res_out <= ((d_op_r == DIV_REM) || (d_op_r == DIV_REMU)) ? d_a_r : 32'hFFFF_FFFF;
                        dstate      <= D_IDLE;
                    end
                    else if (is_signed && d_a_r == 32'h8000_0000 && d_b_r == 32'hFFFF_FFFF) begin
                        div_done    <= 1'b1;
                        div_rd_out  <= d_rd;
                        div_res_out <= (d_op_r == DIV_REM) ? 32'd0 : 32'h8000_0000;
                        dstate      <= D_IDLE;
                    end
                    else if (abs_a < abs_b) begin
                        div_done    <= 1'b1;
                        div_rd_out  <= d_rd;
                        div_res_out <= ((d_op_r == DIV_REM) || (d_op_r == DIV_REMU)) ? d_a_r : 32'd0;
                        dstate      <= D_IDLE;
                    end
                    else begin
                        denom  <= abs_b;
                        quot   <= abs_a_shifted;
                        rem    <= '0;
                        steps  <= 5'd16 - sp;
                        q_neg  <= a_neg ^ b_neg;
                        r_neg  <= a_neg;
                        dstate <= D_RUN;
                    end
                end

                D_RUN: begin
                    rem  <= r2;
                    quot <= {quot[29:0], q1, q2};
                    if (steps == 5'd1) begin
                        dstate <= D_FIN;
                    end
                    else begin
                        steps <= steps - 5'd1;
                    end
                end

                D_FIN: begin
                    div_done    <= 1'b1;
                    div_rd_out  <= d_rd;
                    if (want_rem) begin
                        div_res_out <= r_neg ? (32'd0 - rem[31:0]) : rem[31:0];
                    end
                    else begin
                        div_res_out <= q_neg ? (32'd0 - quot) : quot;
                    end
                    dstate <= D_IDLE;
                end

                default: begin
                    dstate <= D_IDLE;
                end
            endcase
        end
    end
endmodule
