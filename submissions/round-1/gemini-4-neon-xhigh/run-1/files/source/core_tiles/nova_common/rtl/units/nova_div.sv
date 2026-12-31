`include "nova_pkg.vh"

// Radix-2 (1 bit/cycle) iterative integer divider (DIV, DIVU, REM, REMU) with
// registered input prep and CLZ early start so small dividends finish quickly
// while keeping the Artix-7 restoring step to a single 33-bit subtraction (<5 ns).
// Handles divide-by-zero and signed INT_MIN / -1 overflow per RISC-V spec.
module nova_div #(
    parameter int TAG_W = 8
) (
    input  logic              clk,
    input  logic              n_rst,
    input  logic              flush,
    input  logic              in_valid,
    output logic              in_ready,
    input  nova_pkg::md_op_t  in_op,
    input  logic [31:0]       in_a,
    input  logic [31:0]       in_b,
    input  logic [TAG_W-1:0]  in_tag,
    output logic              out_valid,
    output logic [31:0]       out_result,
    output logic [TAG_W-1:0]  out_tag
);
    import nova_pkg::*;

    function automatic logic [4:0] clz32(input logic [31:0] val);
        logic [3:0] grp_nz;
        logic [1:0] grp_idx;
        logic [7:0] sel_byte;
        logic [2:0] bit_lz;

        grp_nz[3] = |val[31:24];
        grp_nz[2] = |val[23:16];
        grp_nz[1] = |val[15:8];
        grp_nz[0] = |val[7:0];

        if (grp_nz[3])      begin grp_idx = 2'd0; sel_byte = val[31:24]; end
        else if (grp_nz[2]) begin grp_idx = 2'd1; sel_byte = val[23:16]; end
        else if (grp_nz[1]) begin grp_idx = 2'd2; sel_byte = val[15:8];  end
        else                begin grp_idx = 2'd3; sel_byte = val[7:0];   end

        if (sel_byte[7])      bit_lz = 3'd0;
        else if (sel_byte[6]) bit_lz = 3'd1;
        else if (sel_byte[5]) bit_lz = 3'd2;
        else if (sel_byte[4]) bit_lz = 3'd3;
        else if (sel_byte[3]) bit_lz = 3'd4;
        else if (sel_byte[2]) bit_lz = 3'd5;
        else if (sel_byte[1]) bit_lz = 3'd6;
        else                  bit_lz = 3'd7;

        return {grp_idx, bit_lz};
    endfunction

    typedef enum logic [2:0] {
        DIV_IDLE  = 3'd0,
        DIV_ABS   = 3'd1,
        DIV_CLZ   = 3'd2,
        DIV_SHIFT = 3'd3,
        DIV_RUN   = 3'd4,
        DIV_DONE  = 3'd5
    } state_t;

    state_t           state;
    md_op_t           op_r;
    logic [31:0]      raw_a_r;
    logic [31:0]      raw_b_r;
    logic             is_rem;
    logic             neg_q;
    logic             neg_r;
    logic             special;
    logic [31:0]      special_res;
    logic [TAG_W-1:0] tag_r;
    logic [31:0]      a_abs_r;
    logic [4:0]       lz_a_r;
    logic [31:0]      divisor;
    logic [31:0]      rem_r;
    logic [31:0]      quot_r;
    logic [5:0]       iters_left;

    assign in_ready = (state == DIV_IDLE);

    // Stage DIV_ABS: sign-normalize registered operands
    logic        is_signed_r;
    logic        a_neg_r;
    logic        b_neg_r;
    logic [31:0] a_abs_c;
    logic [31:0] b_abs_c;

    assign is_signed_r = (op_r == MD_DIV) || (op_r == MD_REM);
    assign a_neg_r     = is_signed_r && raw_a_r[31];
    assign b_neg_r     = is_signed_r && raw_b_r[31];
    assign a_abs_c     = a_neg_r ? (32'd0 - raw_a_r) : raw_a_r;
    assign b_abs_c     = b_neg_r ? (32'd0 - raw_b_r) : raw_b_r;

    // Single radix-2 restoring step per clock (1x 33-bit subtraction -> >220 MHz!)
    logic [32:0] rem_s1;
    logic [32:0] diff_s1;
    logic        q_bit;
    logic [31:0] rem_next;

    always_comb begin
        rem_s1   = {rem_r, quot_r[31]};
        diff_s1  = rem_s1 - {1'b0, divisor};
        q_bit    = !diff_s1[32];
        rem_next = q_bit ? diff_s1[31:0] : rem_s1[31:0];
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state       <= DIV_IDLE;
            op_r        <= MD_DIV;
            raw_a_r     <= 32'd0;
            raw_b_r     <= 32'd0;
            is_rem      <= 1'b0;
            neg_q       <= 1'b0;
            neg_r       <= 1'b0;
            special     <= 1'b0;
            special_res <= 32'd0;
            tag_r       <= '0;
            a_abs_r     <= 32'd0;
            lz_a_r      <= 5'd0;
            divisor     <= 32'd0;
            rem_r       <= 32'd0;
            quot_r      <= 32'd0;
            iters_left  <= 6'd0;
            out_valid   <= 1'b0;
            out_result  <= 32'd0;
            out_tag     <= '0;
        end
        else if (flush) begin
            state     <= DIV_IDLE;
            out_valid <= 1'b0;
        end
        else begin
            out_valid <= 1'b0;

            case (state)
                DIV_IDLE: begin
                    op_r    <= in_op;
                    raw_a_r <= in_a;
                    raw_b_r <= in_b;
                    tag_r   <= in_tag;
                    if (in_valid) begin
                        state <= DIV_ABS;
                    end
                end

                DIV_ABS: begin
                    is_rem  <= (op_r == MD_REM) || (op_r == MD_REMU);
                    neg_q   <= is_signed_r && (raw_a_r[31] ^ raw_b_r[31]);
                    neg_r   <= a_neg_r;
                    a_abs_r <= a_abs_c;
                    divisor <= b_abs_c;

                    if (raw_b_r == 32'd0) begin
                        special     <= 1'b1;
                        special_res <= ((op_r == MD_REM) || (op_r == MD_REMU)) ? raw_a_r : 32'hffff_ffff;
                        state       <= DIV_DONE;
                    end
                    else if (is_signed_r && raw_a_r == 32'h8000_0000 && raw_b_r == 32'hffff_ffff) begin
                        special     <= 1'b1;
                        special_res <= (op_r == MD_REM) ? 32'd0 : 32'h8000_0000;
                        state       <= DIV_DONE;
                    end
                    else begin
                        special <= 1'b0;
                        state   <= DIV_CLZ;
                    end
                end

                DIV_CLZ: begin
                    if (a_abs_r < divisor) begin
                        special     <= 1'b1;
                        special_res <= is_rem ? raw_a_r : 32'd0;
                        state       <= DIV_DONE;
                    end
                    else begin
                        lz_a_r <= clz32(a_abs_r);
                        state  <= DIV_SHIFT;
                    end
                end

                DIV_SHIFT: begin
                    rem_r      <= 32'd0;
                    quot_r     <= a_abs_r << lz_a_r;
                    iters_left <= 6'd32 - {1'b0, lz_a_r};
                    state      <= DIV_RUN;
                end

                DIV_RUN: begin
                    rem_r  <= rem_next;
                    quot_r <= {quot_r[30:0], q_bit};
                    if (iters_left == 6'd1) begin
                        state <= DIV_DONE;
                    end
                    else begin
                        iters_left <= iters_left - 6'd1;
                    end
                end

                DIV_DONE: begin
                    out_valid <= 1'b1;
                    out_tag   <= tag_r;
                    if (special) begin
                        out_result <= special_res;
                    end
                    else if (is_rem) begin
                        out_result <= neg_r ? (32'd0 - rem_r) : rem_r;
                    end
                    else begin
                        out_result <= neg_q ? (32'd0 - quot_r) : quot_r;
                    end
                    state <= DIV_IDLE;
                end

                default: begin
                    state <= DIV_IDLE;
                end
            endcase
        end
    end
endmodule
