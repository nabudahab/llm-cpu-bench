`ifndef APEX_MULDIV_SV
`define APEX_MULDIV_SV
`include "core_uarch_pkg.vh"

// Pipelined 2-cycle 32x32 multiplier (1 op/cycle throughput, DSP48E1 friendly)
// and iterative radix-4 restoring divider with leading-zero skip (1-17 cycles).
// Supports flush for speculative cancellation.
module apex_mul #(
    parameter int TAG_W = 8
) (
    input  logic                     clk,
    input  logic                     n_rst,
    input  logic                     flush,
    input  logic                     req_valid,
    input  core_uarch_pkg::muldiv_op_t req_op,
    input  logic [31:0]              req_a,
    input  logic [31:0]              req_b,
    input  logic [TAG_W-1:0]         req_tag,
    output logic                     s1_valid_out,
    output logic [TAG_W-1:0]         s1_tag_out,
    output logic                     resp_valid,
    output logic [31:0]              resp_data,
    output logic [TAG_W-1:0]         resp_tag
);
    import core_uarch_pkg::*;

    // Stage 1: 4 independent 17x17 DSP48E1 partial products (A_lo*B_lo, A_lo*B_hi,
    // A_hi*B_lo, A_hi*B_hi) in parallel with 4x 8-bit Zbc carry-less XOR partial
    // products; Stage 2: combine into plain 32-bit FF s2_res.
    logic             s1_valid;
    logic [2:0]       s1_sel; // 0=MUL, 1=MULH*, 2=CLMUL, 3=CLMULH, 4=CLMULR
    logic [TAG_W-1:0] s1_tag;
    logic signed [34:0] p00_r;
    logic signed [34:0] p01_r;
    logic signed [34:0] p10_r;
    logic signed [34:0] p11_r;
    logic [38:0]        cl0_r;
    logic [38:0]        cl1_r;
    logic [38:0]        cl2_r;
    logic [38:0]        cl3_r;

    logic             s2_valid;
    logic [TAG_W-1:0] s2_tag;
    logic [31:0]      s2_res;

    logic a_signed;
    logic b_signed;
    logic signed [17:0] a_lo_s, b_lo_s;
    logic signed [17:0] a_hi_s, b_hi_s;
    logic [38:0] cl0_c, cl1_c, cl2_c, cl3_c;
    logic [2:0]  req_sel;

    assign a_signed = (req_op == MD_MULH) || (req_op == MD_MULHSU);
    assign b_signed = (req_op == MD_MULH);
    assign a_lo_s   = $signed({2'b00, req_a[15:0]});
    assign b_lo_s   = $signed({2'b00, req_b[15:0]});
    assign a_hi_s   = $signed({a_signed ? {2{req_a[31]}} : 2'b00, req_a[31:16]});
    assign b_hi_s   = $signed({b_signed ? {2{req_b[31]}} : 2'b00, req_b[31:16]});

    always_comb begin
        cl0_c = 39'd0;
        cl1_c = 39'd0;
        cl2_c = 39'd0;
        cl3_c = 39'd0;
        for (int i = 0; i < 8; i++) begin
            if (req_b[i])      cl0_c ^= ({7'd0, req_a} << i);
            if (req_b[8 + i])  cl1_c ^= ({7'd0, req_a} << i);
            if (req_b[16 + i]) cl2_c ^= ({7'd0, req_a} << i);
            if (req_b[24 + i]) cl3_c ^= ({7'd0, req_a} << i);
        end
        case (req_op)
            MD_MUL:    req_sel = 3'd0;
            MD_CLMUL:  req_sel = 3'd2;
            MD_CLMULH: req_sel = 3'd3;
            MD_CLMULR: req_sel = 3'd4;
            default:   req_sel = 3'd1;
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            s1_valid <= 1'b0;
            s1_sel   <= 3'd0;
            s1_tag   <= '0;
            s2_valid <= 1'b0;
            s2_tag   <= '0;
        end
        else if (flush) begin
            s1_valid <= 1'b0;
            s2_valid <= 1'b0;
        end
        else begin
            s1_valid <= req_valid;
            s1_sel   <= req_sel;
            s1_tag   <= req_tag;
            s2_valid <= s1_valid;
            s2_tag   <= s1_tag;
        end
    end

    // No async reset on datapath registers so Vivado maps p00..p11 to 4 DSP48E1 PREGs
    // and s2_res to plain 32-bit FFs (zero post-FF high/low mux!).
    always_ff @(posedge clk) begin
        logic signed [65:0] mid_sum;
        logic signed [65:0] full_sum;
        logic [63:0]        cl_full;
        p00_r    <= a_lo_s * b_lo_s;
        p01_r    <= a_lo_s * b_hi_s;
        p10_r    <= a_hi_s * b_lo_s;
        p11_r    <= a_hi_s * b_hi_s;
        cl0_r    <= cl0_c;
        cl1_r    <= cl1_c;
        cl2_r    <= cl2_c;
        cl3_r    <= cl3_c;
        mid_sum  = {{31{p01_r[34]}}, p01_r} + {{31{p10_r[34]}}, p10_r};
        full_sum = {{31{p00_r[34]}}, p00_r} + (mid_sum <<< 16) + ({{31{p11_r[34]}}, p11_r} <<< 32);
        cl_full  = {25'd0, cl0_r} ^ ({17'd0, cl1_r, 8'd0}) ^ ({9'd0, cl2_r, 16'd0}) ^ ({1'b0, cl3_r, 24'd0});
        case (s1_sel)
            3'd0:    s2_res <= full_sum[31:0];
            3'd1:    s2_res <= full_sum[63:32];
            3'd2:    s2_res <= cl_full[31:0];
            3'd3:    s2_res <= cl_full[63:32];
            3'd4:    s2_res <= cl_full[62:31];
            default: s2_res <= full_sum[31:0];
        endcase
    end

    assign s1_valid_out = s1_valid;
    assign s1_tag_out   = s1_tag;
    assign resp_valid   = s2_valid;
    assign resp_data    = s2_res;
    assign resp_tag     = s2_tag;
endmodule

module apex_div #(
    parameter int TAG_W  = 8,
    parameter bit RADIX4 = 1'b1
) (
    input  logic                       clk,
    input  logic                       n_rst,
    input  logic                       flush,
    input  logic                       req_valid,
    output logic                       req_ready,
    input  core_uarch_pkg::muldiv_op_t req_op,
    input  logic [31:0]                req_a,
    input  logic [31:0]                req_b,
    input  logic [TAG_W-1:0]           req_tag,
    output logic                       resp_valid,
    output logic [31:0]                resp_data,
    output logic [TAG_W-1:0]           resp_tag
);
    import core_uarch_pkg::*;

    typedef enum logic [1:0] {DIV_IDLE, DIV_PREP, DIV_RUN, DIV_DONE} div_state_t;

    div_state_t state;
    logic [TAG_W-1:0] tag_r;
    logic [31:0] a_r;
    logic [31:0] b_r;
    muldiv_op_t  op_r;
    logic        is_rem_r;
    logic        neg_q_r;
    logic        neg_r_r;
    logic        special_r;
    logic [31:0] special_res_r;

    logic [31:0] divisor_r;
    logic [33:0] divisor3_r;
    logic [31:0] rem_r;
    logic [31:0] quot_r;
    logic [5:0]  steps_left_r; // radix-4: 1..16; radix-2: 1..32

    // Leading-zero count for unsigned dividend magnitude from registered DIV_PREP inputs.
    logic        prep_signed;
    logic        prep_rem;
    logic [31:0] abs_a;
    logic [31:0] abs_b;
    logic [4:0]  lz_a;

    assign prep_signed = (op_r == MD_DIV) || (op_r == MD_REM);
    assign prep_rem    = (op_r == MD_REM) || (op_r == MD_REMU);
    assign abs_a       = (prep_signed && a_r[31]) ? (~a_r + 32'd1) : a_r;
    assign abs_b       = (prep_signed && b_r[31]) ? (~b_r + 32'd1) : b_r;

    always_comb begin
        lz_a = 5'd0;
        if (RADIX4) begin
            logic [7:0] nz;
            logic [1:0] sub [8];
            logic [2:0] hi;
            for (int n = 0; n < 8; n++) begin
                logic [3:0] nib;
                nib    = abs_a[31 - n*4 -: 4];
                nz[n]  = |nib;
                sub[n] = nib[3] ? 2'd0 : (nib[2] ? 2'd1 : (nib[1] ? 2'd2 : 2'd3));
            end
            hi   = nz[0] ? 3'd0 : (nz[1] ? 3'd1 : (nz[2] ? 3'd2 : (nz[3] ? 3'd3 :
                  (nz[4] ? 3'd4 : (nz[5] ? 3'd5 : (nz[6] ? 3'd6 : 3'd7))))));
            lz_a = (|nz) ? {hi, sub[hi]} : 5'd31;
        end
    end

    // Radix-4 (2 bits/cycle) or Radix-2 (1 bit/cycle) restoring step.
    logic [1:0]  q_bits;
    logic        q_bit1;
    logic [31:0] next_rem;
    logic [4:0]  skip_bits;

    if (RADIX4) begin : gen_r4
        logic [34:0] rem_shift;
        logic [34:0] d1, d2, d3;
        logic [34:0] sub1, sub2, sub3;
        assign rem_shift = {1'b0, rem_r, quot_r[31:30]};
        assign d1        = {3'b000, divisor_r};
        assign d2        = {2'b00, divisor_r, 1'b0};
        assign d3        = {1'b0, divisor3_r};
        assign sub1      = rem_shift - d1;
        assign sub2      = rem_shift - d2;
        assign sub3      = rem_shift - d3;
        assign skip_bits = {lz_a[4:1], 1'b0};
        assign q_bit1    = 1'b0;
        always_comb begin
            if (!sub3[34]) begin
                q_bits   = 2'd3;
                next_rem = sub3[31:0];
            end
            else if (!sub2[34]) begin
                q_bits   = 2'd2;
                next_rem = sub2[31:0];
            end
            else if (!sub1[34]) begin
                q_bits   = 2'd1;
                next_rem = sub1[31:0];
            end
            else begin
                q_bits   = 2'd0;
                next_rem = rem_shift[31:0];
            end
        end
    end
    else begin : gen_r2
        logic [33:0] rem_shift;
        logic [33:0] sub1;
        assign rem_shift = {1'b0, rem_r, quot_r[31]};
        assign sub1      = rem_shift - {2'b00, divisor_r};
        assign skip_bits = 5'd0;
        assign q_bit1    = !sub1[33];
        assign q_bits    = 2'd0;
        assign next_rem  = q_bit1 ? sub1[31:0] : rem_shift[31:0];
    end

    assign req_ready  = (state == DIV_IDLE);
    assign resp_valid = (state == DIV_DONE);
    assign resp_tag   = tag_r;

    always_comb begin
        if (special_r) begin
            resp_data = special_res_r;
        end
        else if (is_rem_r) begin
            resp_data = neg_r_r ? (~rem_r + 32'd1) : rem_r;
        end
        else begin
            resp_data = neg_q_r ? (~quot_r + 32'd1) : quot_r;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state         <= DIV_IDLE;
            tag_r         <= '0;
            a_r           <= 32'd0;
            b_r           <= 32'd0;
            op_r          <= MD_DIV;
            is_rem_r      <= 1'b0;
            neg_q_r       <= 1'b0;
            neg_r_r       <= 1'b0;
            special_r     <= 1'b0;
            special_res_r <= '0;
            divisor_r     <= '0;
            divisor3_r    <= '0;
            rem_r         <= '0;
            quot_r        <= '0;
            steps_left_r  <= '0;
        end
        else if (flush) begin
            state <= DIV_IDLE;
        end
        else begin
            case (state)
                DIV_IDLE: begin
                    if (req_valid) begin
                        tag_r <= req_tag;
                        a_r   <= req_a;
                        b_r   <= req_b;
                        op_r  <= req_op;
                        state <= DIV_PREP;
                    end
                end

                DIV_PREP: begin
                    is_rem_r <= prep_rem;
                    neg_q_r  <= prep_signed && (a_r[31] ^ b_r[31]);
                    neg_r_r  <= prep_signed && a_r[31];

                    if (b_r == 32'd0) begin
                        // Divide by zero: DIV -> -1, REM -> dividend
                        special_r     <= 1'b1;
                        special_res_r <= prep_rem ? a_r : 32'hffff_ffff;
                        state         <= DIV_DONE;
                    end
                    else if (prep_signed && a_r == 32'h8000_0000 && b_r == 32'hffff_ffff) begin
                        // Signed overflow: DIV -> -2^31, REM -> 0
                        special_r     <= 1'b1;
                        special_res_r <= prep_rem ? 32'd0 : 32'h8000_0000;
                        state         <= DIV_DONE;
                    end
                    else if (abs_a < abs_b) begin
                        // Early exit when |a| < |b|
                        special_r     <= 1'b1;
                        special_res_r <= prep_rem ? a_r : 32'd0;
                        state         <= DIV_DONE;
                    end
                    else begin
                        // Skip even number of leading zeros in |a|.
                        special_r    <= 1'b0;
                        divisor_r    <= abs_b;
                        divisor3_r   <= {2'b00, abs_b} + {1'b0, abs_b, 1'b0};
                        rem_r        <= 32'd0;
                        quot_r       <= RADIX4 ? (abs_a << skip_bits) : abs_a;
                        steps_left_r <= RADIX4 ? (6'd16 - {2'b00, lz_a[4:1]})
                                               : 6'd32;
                        state        <= DIV_RUN;
                    end
                end

                DIV_RUN: begin
                    rem_r  <= next_rem;
                    quot_r <= RADIX4 ? {quot_r[29:0], q_bits} : {quot_r[30:0], q_bit1};
                    if (steps_left_r == 6'd1) begin
                        state <= DIV_DONE;
                    end
                    else begin
                        steps_left_r <= steps_left_r - 6'd1;
                    end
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
