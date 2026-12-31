`include "vortex_pkg.vh"

// Restoring RV32M divider with leading-zero skip.
//   RADIX2 == 0: Radix-4 (2-bit/cycle, 3 parallel subtractors, 2..17 cycles).
//   RADIX2 == 1: Radix-2 (1-bit/cycle, 1 subtractor, 2..33 cycles, ~300 fewer LUTs).
module vortex_div #(
    parameter bit RADIX2 = 1'b0
) (
    input  logic               clk,
    input  logic               n_rst,
    input  logic               flush,
    input  logic               start,
    input  vortex_pkg::div_op_t op,
    input  logic [31:0]        a,
    input  logic [31:0]        b,
    output logic               busy,
    output logic               done,
    output logic [31:0]        result
);
    import vortex_pkg::*;

    typedef enum logic [1:0] {
        S_IDLE = 2'd0,
        S_RUN  = 2'd1,
        S_SIGN = 2'd2
    } state_t;

    state_t      state;
    logic [5:0]  steps_left;
    logic [31:0] rem;
    logic [31:0] quot;
    logic [31:0] div_mag;
    logic        sel_rem;
    logic        neg_res;
    logic        done_r;
    logic [31:0] res_r;

    // Input sign/magnitude conversion
    logic        is_signed;
    logic        a_neg;
    logic        b_neg;
    logic [31:0] a_mag;
    logic [31:0] b_mag;
    logic        b_zero;

    assign is_signed = !op[0];
    assign a_neg     = is_signed && a[31];
    assign b_neg     = is_signed && b[31];
    assign a_mag     = a_neg ? (~a + 32'd1) : a;
    assign b_mag     = b_neg ? (~b + 32'd1) : b;
    assign b_zero    = (b == 32'd0);

    logic        a_is_zero;
    logic [31:0] aligned_a;
    logic [5:0]  init_steps;
    logic [31:0] next_rem;
    logic [31:0] next_quot;

    generate
        if (RADIX2) begin : g_radix2
            logic [5:0]  zero_bits;
            logic [32:0] partial1;
            logic [33:0] diff1;

            always_comb begin
                zero_bits = 6'd32;
                for (int i = 0; i < 32; i++) begin
                    if (a_mag[i]) begin
                        zero_bits = 6'(31 - i);
                    end
                end
                a_is_zero  = (zero_bits == 6'd32);
                aligned_a  = a_mag << zero_bits[4:0];
                init_steps = 6'd32 - zero_bits;
            end

            assign partial1 = {rem, quot[31]};
            assign diff1    = {1'b0, partial1} - {2'b00, div_mag};

            always_comb begin
                if (!diff1[33]) begin
                    next_rem  = diff1[31:0];
                    next_quot = {quot[30:0], 1'b1};
                end
                else begin
                    next_rem  = partial1[31:0];
                    next_quot = {quot[30:0], 1'b0};
                end
            end
        end
        else begin : g_radix4
            logic [33:0] div_x3;
            logic [4:0]  zero_pairs;
            logic [33:0] partial;
            logic [34:0] diff1;
            logic [34:0] diff2;
            logic [34:0] diff3;
            logic [1:0]  q_digit;

            always_ff @(posedge clk or negedge n_rst) begin
                if (!n_rst) begin
                    div_x3 <= '0;
                end
                else if ((state == S_IDLE) && start && !b_zero && !a_is_zero) begin
                    div_x3 <= {2'b00, b_mag} + {1'b0, b_mag, 1'b0};
                end
            end

            always_comb begin
                zero_pairs = 5'd16;
                for (int g = 0; g < 16; g++) begin
                    if (a_mag[2*g +: 2] != 2'b00) begin
                        zero_pairs = 5'(15 - g);
                    end
                end
                a_is_zero  = (zero_pairs == 5'd16);
                aligned_a  = a_mag << (zero_pairs << 1);
                init_steps = {1'b0, (5'd16 - zero_pairs)};
            end

            assign partial = {rem, quot[31:30]};
            assign diff1   = {1'b0, partial} - {3'b000, div_mag};
            assign diff2   = {1'b0, partial} - {2'b00, div_mag, 1'b0};
            assign diff3   = {1'b0, partial} - {1'b0, div_x3};

            always_comb begin
                if (!diff3[34]) begin
                    q_digit  = 2'd3;
                    next_rem = diff3[31:0];
                end
                else if (!diff2[34]) begin
                    q_digit  = 2'd2;
                    next_rem = diff2[31:0];
                end
                else if (!diff1[34]) begin
                    q_digit  = 2'd1;
                    next_rem = diff1[31:0];
                end
                else begin
                    q_digit  = 2'd0;
                    next_rem = partial[31:0];
                end
                next_quot = {quot[29:0], q_digit};
            end
        end
    endgenerate

    assign busy   = (state != S_IDLE);
    assign done   = done_r;
    assign result = res_r;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state      <= S_IDLE;
            steps_left <= '0;
            rem        <= '0;
            quot       <= '0;
            div_mag    <= '0;
            sel_rem    <= 1'b0;
            neg_res    <= 1'b0;
            done_r     <= 1'b0;
            res_r      <= '0;
        end
        else if (flush) begin
            state  <= S_IDLE;
            done_r <= 1'b0;
        end
        else begin
            done_r <= 1'b0;
            case (state)
                S_IDLE: begin
                    if (start) begin
                        sel_rem <= op[1];
                        neg_res <= op[1] ? a_neg : ((a_neg ^ b_neg) && !b_zero);
                        if (b_zero) begin
                            quot  <= 32'hffff_ffff;
                            rem   <= a_mag;
                            state <= S_SIGN;
                        end
                        else if (a_is_zero) begin
                            quot  <= 32'd0;
                            rem   <= 32'd0;
                            state <= S_SIGN;
                        end
                        else begin
                            quot       <= aligned_a;
                            rem        <= 32'd0;
                            div_mag    <= b_mag;
                            steps_left <= init_steps;
                            state      <= S_RUN;
                        end
                    end
                end

                S_RUN: begin
                    rem  <= next_rem;
                    quot <= next_quot;
                    if (steps_left == 6'd1) begin
                        state <= S_SIGN;
                    end
                    else begin
                        steps_left <= steps_left - 6'd1;
                    end
                end

                S_SIGN: begin
                    logic [31:0] mag;
                    mag    = sel_rem ? rem : quot;
                    res_r  <= neg_res ? (~mag + 32'd1) : mag;
                    done_r <= 1'b1;
                    state  <= S_IDLE;
                end

                default: begin
                    state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
