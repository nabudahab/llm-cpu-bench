`include "apex_fpu_pkg.vh"

// Area-minimal iterative IEEE-754 RV32F + RV32D execution unit for worker tiles.
// Implements the exact same port contract as apex_fpu while replacing wide
// parallel multipliers, barrel shifters, and CLZ trees with sequential 1-bit/cycle
// shift/add/sub state machines (0 DSPs, single op in flight).
// All results exit registered on fast_valid / fast_rd / fast_*_res / fast_fflags.
module apex_fpu_lite (
    input  logic        clk,
    input  logic        n_rst,
    input  logic        flush,

    input  logic        issue_valid,
    input  apex_fpu_pkg::fpu_op_t op,
    input  logic        is_double,
    input  logic [2:0]  rm,
    input  logic [4:0]  rd,
    input  logic [63:0] fs1,
    input  logic [63:0] fs2,
    input  logic [63:0] fs3,
    input  logic [31:0] rs1,

    output logic        fast_busy,
    output logic        fast_valid,
    output logic        fast_to_gpr,
    output logic [31:0] fast_gpr_res,
    output logic [63:0] fast_fpu_res,
    output logic [4:0]  fast_fflags,
    output logic [4:0]  fast_rd,

    output logic        fma_s_valid,
    output logic [63:0] fma_s_res,
    output logic [4:0]  fma_s_fflags,
    output logic [4:0]  fma_s_rd,
    output logic        fma_s_in_busy,

    output logic        fma_d_valid,
    output logic [63:0] fma_d_res,
    output logic [4:0]  fma_d_fflags,
    output logic [4:0]  fma_d_rd,

    output logic        div_s_busy,
    output logic        div_s_done,
    output logic [63:0] div_s_res,
    output logic [4:0]  div_s_fflags,
    output logic [4:0]  div_s_rd,

    output logic        div_d_busy,
    output logic        div_d_done,
    output logic        div_d_cvt_busy,
    output logic [63:0] div_d_res,
    output logic [4:0]  div_d_fflags,
    output logic [4:0]  div_d_rd
);
    import apex_fpu_pkg::*;

    // Exact 163-bit anchor layout matching apex_fma_pipe (SIG_W=53, PROD_W=106, ALIGN_W=163).
    localparam int ALIGN_W = 163;
    localparam int SIG_W   = 53;
    localparam int Q_W     = 55; // 1.man (53) + guard + round

    typedef enum logic [4:0] {
        ST_IDLE        = 5'd0,
        ST_UNPACK      = 5'd1,
        ST_DISPATCH    = 5'd2,
        ST_FMA_MUL     = 5'd3,
        ST_FMA_ALIGN   = 5'd4,
        ST_FMA_ADD     = 5'd5,
        ST_FMA_NORM    = 5'd6,
        ST_FMA_SUB     = 5'd7,
        ST_FMA_ROUND   = 5'd8,
        ST_FMA_PACK    = 5'd21,
        ST_DIV_INIT    = 5'd9,
        ST_DIV_RUN     = 5'd10,
        ST_SQRT_RUN    = 5'd11,
        ST_DIV_PACK    = 5'd12,
        ST_CVT_SD_SH   = 5'd13,
        ST_CVT_SD_RND  = 5'd14,
        ST_CVT_TI_SH   = 5'd15,
        ST_CVT_TI_RND  = 5'd16,
        ST_CVT_FI_NORM = 5'd17,
        ST_CVT_FI_RND  = 5'd18,
        ST_TRIV        = 5'd19,
        ST_FMA_PREP    = 5'd20
    } state_t;

    state_t state;

    // Tie off unused parallel/async outputs; everything returns on fast_*.
    assign fma_s_valid    = 1'b0;
    assign fma_s_in_busy  = 1'b0;
    assign fma_s_res      = 64'd0;
    assign fma_s_fflags   = 5'd0;
    assign fma_s_rd       = 5'd0;
    assign fma_d_valid    = 1'b0;
    assign fma_d_res      = 64'd0;
    assign fma_d_fflags   = 5'd0;
    assign fma_d_rd       = 5'd0;
    assign div_s_busy     = 1'b0;
    assign div_s_done     = 1'b0;
    assign div_s_res      = 64'd0;
    assign div_s_fflags   = 5'd0;
    assign div_s_rd       = 5'd0;
    logic busy_q;
    assign div_d_busy     = busy_q;
    assign div_d_done     = 1'b0;
    assign div_d_cvt_busy = busy_q;
    assign div_d_res      = 64'd0;
    assign div_d_fflags   = 5'd0;
    assign div_d_rd       = 5'd0;
    assign fast_busy      = busy_q;

    // Latched request metadata
    fpu_op_t     op_r;
    logic        is_d_r;
    logic [2:0]  rm_r;
    logic [4:0]  rd_r;
    logic [31:0] rs1_r;
    logic [63:0] raw_op [0:2];
    logic [1:0]  up_idx;

    // Unpacked operand records (0=a, 1=b, 2=c), normalized to 53-bit 1.xxx significand.
    logic        u_s    [0:2];
    logic        u_z    [0:2];
    logic        u_inf  [0:2];
    logic        u_nan  [0:2];
    logic        u_snan [0:2];
    logic signed [13:0] u_e [0:2];
    logic [52:0] u_m    [0:2];
    logic        u_sub_orig; // operand 0 was originally subnormal (for fclass/fcvt.w)

    // Active sequential normalizer scratch
    logic        un_init;
    logic [52:0] un_sig;
    logic signed [13:0] un_exp;

    // Shared arithmetic datapath registers
    logic [ALIGN_W-1:0] acc;        // 163-bit anchor accumulator / shift register
    logic [ALIGN_W-1:0] c_vec;      // 163-bit secondary vector (aligned c or p)
    logic [105:0]       mul_acc;    // 53x53 shift-add product accumulator
    logic [52:0]        mul_sh;     // multiplier shift register
    logic [56:0]        div_rem;    // restoring divider/sqrt remainder
    logic [Q_W-1:0]     div_q;      // quotient / root bits
    logic [109:0]       sqrt_rad;   // 2*Q_W radicand shift register
    logic [31:0]        int_mag;    // integer conversion magnitude
    logic               g_r;
    logic               st_r;
    logic               res_sign;
    logic               p_sign;
    logic               c_sign;
    logic               p_zero;
    logic               c_zero;
    logic               eff_sub;
    logic               shift_p;
    logic signed [13:0] exp_r;      // working unbiased/biased exponent
    logic signed [13:0] p_exp;
    logic signed [13:0] sh_left;    // remaining shift steps
    logic [7:0]         cnt;
    logic               sub_done;   // distinguishes normal vs subnormal round in ST_FMA_ROUND
    logic               tiny_r;
    logic [52:0]        fma_sig_r;
    logic               fma_g_r;
    logic               fma_st_r;
    logic [53:0]        fma_sig_rn;
    logic               fma_inex_r;

    // Helper: emit final registered result and return to IDLE
    task automatic finish_fpr(input logic [63:0] res, input logic [4:0] fl);
        fast_valid   <= 1'b1;
        fast_to_gpr  <= 1'b0;
        fast_fpu_res <= res;
        fast_fflags  <= fl;
        fast_rd      <= rd_r;
        state        <= ST_IDLE;
        busy_q       <= 1'b0;
    endtask

    task automatic finish_gpr(input logic [31:0] res, input logic [4:0] fl);
        fast_valid   <= 1'b1;
        fast_to_gpr  <= 1'b1;
        fast_gpr_res <= res;
        fast_fflags  <= fl;
        fast_rd      <= rd_r;
        state        <= ST_IDLE;
        busy_q       <= 1'b0;
    endtask

    function automatic logic [9:0] fclass_s(input logic [31:0] x);
        logic s;
        logic [7:0] e;
        logic [22:0] m;
        s = x[31];
        e = x[30:23];
        m = x[22:0];
        if (&e && m != '0) return m[22] ? 10'h200 : 10'h100;
        if (&e && m == '0) return s ? 10'h001 : 10'h080;
        if (e == '0 && m == '0) return s ? 10'h008 : 10'h010;
        if (e == '0 && m != '0) return s ? 10'h004 : 10'h020;
        return s ? 10'h002 : 10'h040;
    endfunction

    function automatic logic [9:0] fclass_d(input logic [63:0] x);
        logic s;
        logic [10:0] e;
        logic [51:0] m;
        s = x[63];
        e = x[62:52];
        m = x[51:0];
        if (&e && m != '0) return m[51] ? 10'h200 : 10'h100;
        if (&e && m == '0) return s ? 10'h001 : 10'h080;
        if (e == '0 && m == '0) return s ? 10'h008 : 10'h010;
        if (e == '0 && m != '0) return s ? 10'h004 : 10'h020;
        return s ? 10'h002 : 10'h040;
    endfunction

    // Shared 164-bit add/sub wire for ST_FMA_ADD
    wire [ALIGN_W:0] fma_sum_w = {1'b0, acc} + {1'b0, eff_sub ? ~c_vec : c_vec} + {{ALIGN_W{1'b0}}, eff_sub};

    // Shared restoring divider/sqrt subtraction wires
    wire [56:0] div_shifted = {div_rem[55:0], mul_sh[52]};
    wire [56:0] div_sub     = div_shifted - {4'd0, u_m[1]};
    wire [56:0] sq_shifted  = {div_rem[54:0], sqrt_rad[109:108]};
    wire [56:0] sq_trial    = {div_q[54:0], 2'b01};
    wire [56:0] sq_sub      = sq_shifted - sq_trial;

    // Shared 54-bit shift-add wire for ST_FMA_MUL
    wire [53:0] mul_hi_sum  = {1'b0, mul_acc[105:53]} + (mul_sh[0] ? {1'b0, u_m[0]} : 54'd0);

    // Pre-unboxed single-precision views (avoids slicing function returns)
    wire [31:0] fs1_s = unbox_s(fs1);
    wire [31:0] fs2_s = unbox_s(fs2);
    wire [31:0] r0_s  = unbox_s(raw_op[0]);
    wire [31:0] r1_s  = unbox_s(raw_op[1]);

    // Current raw operand fields for ST_UNPACK
    wire [63:0] cur_raw = raw_op[up_idx];
    wire [31:0] cur_s   = unbox_s(cur_raw);
    wire        cur_s_sign = cur_s[31];
    wire [7:0]  cur_s_exp  = cur_s[30:23];
    wire [22:0] cur_s_man  = cur_s[22:0];
    wire        cur_d_sign = cur_raw[63];
    wire [10:0] cur_d_exp  = cur_raw[62:52];
    wire [51:0] cur_d_man  = cur_raw[51:0];

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state        <= ST_IDLE;
            busy_q       <= 1'b0;
            fast_valid   <= 1'b0;
            fast_to_gpr  <= 1'b0;
            fast_gpr_res <= 32'd0;
            fast_fpu_res <= 64'd0;
            fast_fflags  <= 5'd0;
            fast_rd      <= 5'd0;
            op_r         <= FOP_NONE;
            is_d_r       <= 1'b0;
            rm_r         <= 3'd0;
            rd_r         <= 5'd0;
            rs1_r        <= 32'd0;
            up_idx       <= 2'd0;
            un_init      <= 1'b0;
            un_sig       <= '0;
            un_exp       <= '0;
            u_sub_orig   <= 1'b0;
            acc          <= '0;
            c_vec        <= '0;
            mul_acc      <= '0;
            mul_sh       <= '0;
            div_rem      <= '0;
            div_q        <= '0;
            sqrt_rad     <= '0;
            int_mag      <= '0;
            g_r          <= 1'b0;
            st_r         <= 1'b0;
            res_sign     <= 1'b0;
            p_sign       <= 1'b0;
            c_sign       <= 1'b0;
            p_zero       <= 1'b0;
            c_zero       <= 1'b0;
            eff_sub      <= 1'b0;
            shift_p      <= 1'b0;
            exp_r        <= '0;
            p_exp        <= '0;
            sh_left      <= '0;
            cnt          <= '0;
            sub_done     <= 1'b0;
            tiny_r       <= 1'b0;
            fma_sig_r    <= 53'd0;
            fma_g_r      <= 1'b0;
            fma_st_r     <= 1'b0;
            fma_sig_rn   <= 54'd0;
            fma_inex_r   <= 1'b0;
            for (int i = 0; i < 3; i++) begin
                raw_op[i] <= 64'd0;
                u_s[i]    <= 1'b0;
                u_z[i]    <= 1'b0;
                u_inf[i]  <= 1'b0;
                u_nan[i]  <= 1'b0;
                u_snan[i] <= 1'b0;
                u_e[i]    <= '0;
                u_m[i]    <= '0;
            end
        end
        else if (flush) begin
            state      <= ST_IDLE;
            busy_q     <= 1'b0;
            fast_valid <= 1'b0;
        end
        else begin
            fast_valid <= 1'b0;

            case (state)
                ST_IDLE: begin
                    if (issue_valid && op != FOP_NONE) begin
                        busy_q    <= 1'b1;
                        op_r      <= op;
                        is_d_r    <= is_double;
                        rm_r      <= rm;
                        rd_r      <= rd;
                        rs1_r     <= rs1;
                        raw_op[0] <= fs1;
                        raw_op[1] <= fs2;
                        raw_op[2] <= fs3;
                        up_idx    <= 2'd0;
                        un_init   <= 1'b0;
                        if (op == FOP_FSGNJ || op == FOP_FSGNJN || op == FOP_FSGNJX ||
                            op == FOP_FMV_X_W || op == FOP_FMV_W_X || op == FOP_FCLASS ||
                            op == FOP_FCVT_F_W || op == FOP_FCVT_F_WU) begin
                            state <= ST_TRIV;
                        end
                        else begin
                            state <= ST_UNPACK;
                        end
                    end
                end

                // Execute trivial 1-cycle ops from captured registers so issue_valid
                // never drives the CE pin of the 64-bit fast_fpu_res/fast_gpr_res registers.
                ST_TRIV: begin
                    case (op_r)
                        FOP_FSGNJ: begin
                            finish_fpr(is_d_r ? {raw_op[1][63], raw_op[0][62:0]} : box_s({r1_s[31], r0_s[30:0]}), 5'd0);
                        end
                        FOP_FSGNJN: begin
                            finish_fpr(is_d_r ? {~raw_op[1][63], raw_op[0][62:0]} : box_s({~r1_s[31], r0_s[30:0]}), 5'd0);
                        end
                        FOP_FSGNJX: begin
                            finish_fpr(is_d_r ? {raw_op[0][63] ^ raw_op[1][63], raw_op[0][62:0]} : box_s({r0_s[31] ^ r1_s[31], r0_s[30:0]}), 5'd0);
                        end
                        FOP_FMV_X_W: begin
                            finish_gpr(raw_op[0][31:0], 5'd0);
                        end
                        FOP_FMV_W_X: begin
                            finish_fpr(box_s(rs1_r), 5'd0);
                        end
                        FOP_FCLASS: begin
                            finish_gpr({22'd0, is_d_r ? fclass_d(raw_op[0]) : fclass_s(r0_s)}, 5'd0);
                        end
                        FOP_FCVT_F_W, FOP_FCVT_F_WU: begin
                            if (rs1_r == 32'd0) begin
                                finish_fpr(is_d_r ? 64'd0 : box_s(32'd0), 5'd0);
                            end
                            else begin
                                res_sign <= (op_r == FOP_FCVT_F_W) && rs1_r[31];
                                int_mag  <= ((op_r == FOP_FCVT_F_W) && rs1_r[31]) ? (32'd0 - rs1_r) : rs1_r;
                                exp_r    <= 14'sd31;
                                state    <= ST_CVT_FI_NORM;
                            end
                        end
                        default: begin
                            state <= ST_IDLE;
                        end
                    endcase
                end

                // Sequentially unpack and normalize operands 0, 1, 2 (handles both F and D).
                ST_UNPACK: begin
                    logic s, z, inf, nan, snan, is_d_op;
                    is_d_op = (op_r == FOP_FCVT_D_S) ? 1'b0 : (op_r == FOP_FCVT_S_D ? 1'b1 : is_d_r);
                    if (!un_init) begin
                        if (is_d_op) begin
                            s    = cur_d_sign;
                            z    = (cur_d_exp == '0) && (cur_d_man == '0);
                            inf  = (&cur_d_exp) && (cur_d_man == '0);
                            nan  = (&cur_d_exp) && (cur_d_man != '0);
                            snan = nan && !cur_d_man[51];
                            u_s[up_idx]    <= s;
                            u_z[up_idx]    <= z;
                            u_inf[up_idx]  <= inf;
                            u_nan[up_idx]  <= nan;
                            u_snan[up_idx] <= snan;
                            if (up_idx == 2'd0) u_sub_orig <= (cur_d_exp == '0) && (cur_d_man != '0);
                            if (cur_d_exp != '0) begin
                                u_e[up_idx] <= $signed(14'(cur_d_exp)) - 14'sd1023;
                                u_m[up_idx] <= {1'b1, cur_d_man};
                                if (up_idx == 2'd2 || (op_r != FOP_FMADD && op_r != FOP_FMSUB && op_r != FOP_FNMSUB && op_r != FOP_FNMADD && up_idx == 2'd1) || (op_r == FOP_FCVT_S_D || op_r == FOP_FCVT_W_F || op_r == FOP_FCVT_WU_F || op_r == FOP_FSQRT)) begin
                                    state <= ST_DISPATCH;
                                end
                                else begin
                                    up_idx <= up_idx + 2'd1;
                                end
                            end
                            else if (cur_d_man != '0) begin
                                un_sig  <= {1'b0, cur_d_man};
                                un_exp  <= -14'sd1022;
                                un_init <= 1'b1;
                            end
                            else begin
                                u_e[up_idx] <= 14'sd0;
                                u_m[up_idx] <= 53'd0;
                                if (up_idx == 2'd2 || (op_r != FOP_FMADD && op_r != FOP_FMSUB && op_r != FOP_FNMSUB && op_r != FOP_FNMADD && up_idx == 2'd1) || (op_r == FOP_FCVT_S_D || op_r == FOP_FCVT_W_F || op_r == FOP_FCVT_WU_F || op_r == FOP_FSQRT)) begin
                                    state <= ST_DISPATCH;
                                end
                                else begin
                                    up_idx <= up_idx + 2'd1;
                                end
                            end
                        end
                        else begin
                            s    = cur_s_sign;
                            z    = (cur_s_exp == '0) && (cur_s_man == '0);
                            inf  = (&cur_s_exp) && (cur_s_man == '0);
                            nan  = (&cur_s_exp) && (cur_s_man != '0);
                            snan = nan && !cur_s_man[22];
                            u_s[up_idx]    <= s;
                            u_z[up_idx]    <= z;
                            u_inf[up_idx]  <= inf;
                            u_nan[up_idx]  <= nan;
                            u_snan[up_idx] <= snan;
                            if (up_idx == 2'd0) u_sub_orig <= (cur_s_exp == '0) && (cur_s_man != '0);
                            if (cur_s_exp != '0) begin
                                u_e[up_idx] <= $signed(14'(cur_s_exp)) - 14'sd127;
                                u_m[up_idx] <= {1'b1, cur_s_man, 29'd0};
                                if (up_idx == 2'd2 || (op_r != FOP_FMADD && op_r != FOP_FMSUB && op_r != FOP_FNMSUB && op_r != FOP_FNMADD && up_idx == 2'd1) || (op_r == FOP_FCVT_D_S || op_r == FOP_FCVT_W_F || op_r == FOP_FCVT_WU_F || op_r == FOP_FSQRT)) begin
                                    state <= ST_DISPATCH;
                                end
                                else begin
                                    up_idx <= up_idx + 2'd1;
                                end
                            end
                            else if (cur_s_man != '0) begin
                                un_sig  <= {1'b0, cur_s_man, 29'd0};
                                un_exp  <= -14'sd126;
                                un_init <= 1'b1;
                            end
                            else begin
                                u_e[up_idx] <= 14'sd0;
                                u_m[up_idx] <= 53'd0;
                                if (up_idx == 2'd2 || (op_r != FOP_FMADD && op_r != FOP_FMSUB && op_r != FOP_FNMSUB && op_r != FOP_FNMADD && up_idx == 2'd1) || (op_r == FOP_FCVT_D_S || op_r == FOP_FCVT_W_F || op_r == FOP_FCVT_WU_F || op_r == FOP_FSQRT)) begin
                                    state <= ST_DISPATCH;
                                end
                                else begin
                                    up_idx <= up_idx + 2'd1;
                                end
                            end
                        end
                    end
                    else begin
                        // Shift subnormal significand left 1 bit/cycle until MSB=1.
                        if (un_sig[52]) begin
                            u_e[up_idx] <= un_exp;
                            u_m[up_idx] <= un_sig;
                            un_init     <= 1'b0;
                            if (up_idx == 2'd2 || (op_r != FOP_FMADD && op_r != FOP_FMSUB && op_r != FOP_FNMSUB && op_r != FOP_FNMADD && up_idx == 2'd1) || (op_r == FOP_FCVT_D_S || op_r == FOP_FCVT_S_D || op_r == FOP_FCVT_W_F || op_r == FOP_FCVT_WU_F || op_r == FOP_FSQRT)) begin
                                state <= ST_DISPATCH;
                            end
                            else begin
                                up_idx <= up_idx + 2'd1;
                            end
                        end
                        else begin
                            un_sig <= {un_sig[51:0], 1'b0};
                            un_exp <= un_exp - 14'sd1;
                        end
                    end
                end

                ST_DISPATCH: begin
                    case (op_r)
                        FOP_FCVT_D_S: begin
                            if (u_nan[0])      finish_fpr(CANON_NAN_D, {u_snan[0], 4'd0});
                            else if (u_inf[0]) finish_fpr({u_s[0], 11'h7FF, 52'd0}, 5'd0);
                            else if (u_z[0])   finish_fpr({u_s[0], 63'd0}, 5'd0);
                            else               finish_fpr({u_s[0], 11'(u_e[0] + 14'sd1023), u_m[0][51:0]}, 5'd0);
                        end

                        FOP_FCVT_S_D: begin
                            if (u_nan[0])           finish_fpr(box_s(CANON_NAN_S), {u_snan[0], 4'd0});
                            else if (u_inf[0])      finish_fpr(box_s({u_s[0], 8'hFF, 23'd0}), 5'd0);
                            else if (u_z[0])        finish_fpr(box_s({u_s[0], 31'd0}), 5'd0);
                            else if (u_sub_orig)    finish_fpr(box_s(((!u_s[0] && rm_r == RM_RUP) || (u_s[0] && rm_r == RM_RDN)) ? {u_s[0], 31'd1} : {u_s[0], 31'd0}), 5'b00011);
                            else begin
                                res_sign <= u_s[0];
                                exp_r    <= u_e[0] + 14'sd127;
                                acc      <= {u_m[0], 1'b0, 109'd0};
                                st_r     <= 1'b0;
                                if ((u_e[0] + 14'sd127) >= 14'sd1) begin
                                    state <= ST_CVT_SD_RND;
                                end
                                else begin
                                    sh_left <= 14'sd1 - (u_e[0] + 14'sd127);
                                    state   <= ST_CVT_SD_SH;
                                end
                            end
                        end

                        FOP_FCVT_W_F, FOP_FCVT_WU_F: begin
                            logic is_u;
                            logic [31:0] max_v, min_v;
                            is_u  = (op_r == FOP_FCVT_WU_F);
                            max_v = is_u ? 32'hFFFF_FFFF : 32'h7FFF_FFFF;
                            min_v = is_u ? 32'h0000_0000 : 32'h8000_0000;
                            if (u_nan[0])               finish_gpr(max_v, 5'b10000);
                            else if (u_inf[0])          finish_gpr(u_s[0] ? min_v : max_v, 5'b10000);
                            else if (u_z[0])            finish_gpr(32'd0, 5'd0);
                            else if (u_e[0] >= 14'sd33) finish_gpr(u_s[0] ? min_v : max_v, 5'b10000);
                            else if (u_e[0] < -14'sd1) begin
                                int_mag  <= 32'd0;
                                g_r      <= 1'b0;
                                st_r     <= 1'b1;
                                res_sign <= u_s[0];
                                acc[0]   <= 1'b0;
                                state    <= ST_CVT_TI_RND;
                            end
                            else if (u_e[0] == -14'sd1) begin
                                int_mag  <= 32'd0;
                                g_r      <= u_m[0][52];
                                st_r     <= |u_m[0][51:0];
                                res_sign <= u_s[0];
                                acc[0]   <= 1'b0;
                                state    <= ST_CVT_TI_RND;
                            end
                            else begin
                                res_sign <= u_s[0];
                                acc[52:0] <= u_m[0];
                                sh_left  <= 14'sd51 - u_e[0];
                                st_r     <= 1'b0;
                                state    <= ST_CVT_TI_SH;
                            end
                        end

                        FOP_FMIN, FOP_FMAX, FOP_FEQ, FOP_FLT, FOP_FLE: begin
                            logic both_z, lt, eq;
                            logic [4:0] fl;
                            logic [63:0] r0, r1;
                            both_z = u_z[0] && u_z[1];
                            eq = both_z || (is_d_r ? (raw_op[0] == raw_op[1]) : (r0_s == r1_s));
                            if (both_z)                lt = 1'b0;
                            else if (u_s[0] != u_s[1]) lt = u_s[0];
                            else if (!u_s[0])          lt = is_d_r ? (raw_op[0][62:0] < raw_op[1][62:0]) : (r0_s[30:0] < r1_s[30:0]);
                            else                       lt = is_d_r ? (raw_op[0][62:0] > raw_op[1][62:0]) : (r0_s[30:0] > r1_s[30:0]);
                            r0 = is_d_r ? raw_op[0] : box_s(r0_s);
                            r1 = is_d_r ? raw_op[1] : box_s(r1_s);
                            fl = 5'd0;
                            case (op_r)
                                FOP_FMIN: begin
                                    fl[FFLAG_NV] = u_snan[0] || u_snan[1];
                                    if (u_nan[0] && u_nan[1]) finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), fl);
                                    else if (u_nan[0])        finish_fpr(r1, fl);
                                    else if (u_nan[1])        finish_fpr(r0, fl);
                                    else if (both_z)          finish_fpr(is_d_r ? ((u_s[0] || u_s[1]) ? 64'h8000_0000_0000_0000 : 64'd0) : box_s((u_s[0] || u_s[1]) ? 32'h8000_0000 : 32'd0), fl);
                                    else                      finish_fpr(lt ? r0 : r1, fl);
                                end
                                FOP_FMAX: begin
                                    fl[FFLAG_NV] = u_snan[0] || u_snan[1];
                                    if (u_nan[0] && u_nan[1]) finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), fl);
                                    else if (u_nan[0])        finish_fpr(r1, fl);
                                    else if (u_nan[1])        finish_fpr(r0, fl);
                                    else if (both_z)          finish_fpr(is_d_r ? ((u_s[0] && u_s[1]) ? 64'h8000_0000_0000_0000 : 64'd0) : box_s((u_s[0] && u_s[1]) ? 32'h8000_0000 : 32'd0), fl);
                                    else                      finish_fpr(lt ? r1 : r0, fl);
                                end
                                FOP_FEQ: begin
                                    fl[FFLAG_NV] = u_snan[0] || u_snan[1];
                                    finish_gpr({31'd0, !u_nan[0] && !u_nan[1] && eq}, fl);
                                end
                                FOP_FLT: begin
                                    fl[FFLAG_NV] = u_nan[0] || u_nan[1];
                                    finish_gpr({31'd0, !u_nan[0] && !u_nan[1] && lt}, fl);
                                end
                                FOP_FLE: begin
                                    fl[FFLAG_NV] = u_nan[0] || u_nan[1];
                                    finish_gpr({31'd0, !u_nan[0] && !u_nan[1] && (lt || eq)}, fl);
                                end
                                default: state <= ST_IDLE;
                            endcase
                        end

                        FOP_FDIV, FOP_FSQRT: begin
                            state <= ST_DIV_INIT;
                        end

                        // FMA / FADD / FSUB / FMUL
                        default: begin
                            logic bs, bz, bi, bn, bsn, cs, cz, ci, cn, csn;
                            logic signed [13:0] be, ce;
                            logic [52:0] bm, cm;
                            logic ps, c_eff_s, mul_inv, p_i, p_z, add_inv;
                            logic is_fnm, is_sub;
                            is_fnm = (op_r == FOP_FNMSUB) || (op_r == FOP_FNMADD);
                            is_sub = (op_r == FOP_FMSUB)  || (op_r == FOP_FNMADD) || (op_r == FOP_FSUB);

                            if (op_r == FOP_FADD || op_r == FOP_FSUB) begin
                                bs = 1'b0; bz = 1'b0; bi = 1'b0; bn = 1'b0; bsn = 1'b0;
                                be = 14'sd0; bm = {1'b1, 52'd0};
                                cs = u_s[1]; cz = u_z[1]; ci = u_inf[1]; cn = u_nan[1]; csn = u_snan[1];
                                ce = u_e[1]; cm = u_m[1];
                            end
                            else if (op_r == FOP_FMUL) begin
                                bs = u_s[1]; bz = u_z[1]; bi = u_inf[1]; bn = u_nan[1]; bsn = u_snan[1];
                                be = u_e[1]; bm = u_m[1];
                                cs = u_s[0] ^ u_s[1]; cz = 1'b1; ci = 1'b0; cn = 1'b0; csn = 1'b0;
                                ce = 14'sd0; cm = 53'd0;
                            end
                            else begin
                                bs = u_s[1]; bz = u_z[1]; bi = u_inf[1]; bn = u_nan[1]; bsn = u_snan[1];
                                be = u_e[1]; bm = u_m[1];
                                cs = u_s[2]; cz = u_z[2]; ci = u_inf[2]; cn = u_nan[2]; csn = u_snan[2];
                                ce = u_e[2]; cm = u_m[2];
                            end

                            ps      = (u_s[0] ^ bs) ^ is_fnm;
                            c_eff_s = cs ^ is_sub;
                            mul_inv = (u_inf[0] && bz) || (u_z[0] && bi);
                            p_i     = (u_inf[0] || bi) && !mul_inv;
                            p_z     = (u_z[0] || bz) && !mul_inv;
                            add_inv = p_i && ci && (ps != c_eff_s);

                            if (u_snan[0] || bsn || csn || mul_inv || add_inv) begin
                                finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), 5'b10000);
                            end
                            else if (u_nan[0] || bn || cn) begin
                                finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), 5'd0);
                            end
                            else if (p_i) begin
                                finish_fpr(is_d_r ? {ps, 11'h7FF, 52'd0} : box_s({ps, 8'hFF, 23'd0}), 5'd0);
                            end
                            else if (ci) begin
                                finish_fpr(is_d_r ? {c_eff_s, 11'h7FF, 52'd0} : box_s({c_eff_s, 8'hFF, 23'd0}), 5'd0);
                            end
                            else if (p_z && cz) begin
                                logic zs;
                                zs = (ps == c_eff_s) ? ps : (rm_r == RM_RDN);
                                finish_fpr(is_d_r ? {zs, 63'd0} : box_s({zs, 31'd0}), 5'd0);
                            end
                            else begin
                                p_sign  <= ps;
                                c_sign  <= c_eff_s;
                                p_zero  <= p_z;
                                c_zero  <= cz;
                                eff_sub <= ps ^ c_eff_s;
                                p_exp   <= u_e[0] + be;
                                u_e[2]  <= ce;
                                u_m[2]  <= cm;
                                mul_acc <= 106'd0;
                                mul_sh  <= p_z ? 53'd0 : bm;
                                cnt     <= 8'd53;
                                state   <= ST_FMA_MUL;
                            end
                        end
                    endcase
                end

                // ---- Iterative 53x53 shift-add multiply (0 DSPs) ----
                ST_FMA_MUL: begin
                    mul_acc <= {mul_hi_sum[53:0], mul_acc[52:1]};
                    mul_sh  <= {1'b0, mul_sh[52:1]};
                    if (cnt == 8'd1) begin
                        logic signed [13:0] ed;
                        logic [105:0] p_fin;
                        p_fin = {mul_hi_sum[53:0], mul_acc[52:1]};
                        ed    = u_e[2] - p_exp;
                        if (p_zero) begin
                            exp_r <= u_e[2];
                            acc   <= 163'd0;
                            c_vec <= {u_m[2], 110'd0};
                            state <= ST_FMA_ADD;
                        end
                        else if (c_zero) begin
                            exp_r <= p_exp + 14'sd1;
                            acc   <= {p_fin, 57'd0};
                            c_vec <= 163'd0;
                            state <= ST_FMA_ADD;
                        end
                        else if (ed >= 14'sd2) begin
                            exp_r   <= u_e[2];
                            shift_p <= 1'b1;
                            acc     <= {p_fin, 57'd0};
                            c_vec   <= {u_m[2], 110'd0};
                            sh_left <= ed - 14'sd1;
                            state   <= ST_FMA_ALIGN;
                        end
                        else begin
                            exp_r   <= p_exp + 14'sd1;
                            shift_p <= 1'b0;
                            acc     <= {p_fin, 57'd0};
                            c_vec   <= {u_m[2], 110'd0};
                            sh_left <= 14'sd1 - ed;
                            state   <= ST_FMA_ALIGN;
                        end
                    end
                    else begin
                        cnt <= cnt - 8'd1;
                    end
                end

                // Shift smaller operand right 1 bit/cycle with sticky bit preserved in bit 0.
                ST_FMA_ALIGN: begin
                    if (sh_left <= 14'sd0) begin
                        state <= ST_FMA_ADD;
                    end
                    else if (sh_left >= 14'sd163) begin
                        if (shift_p) acc   <= {162'd0, |acc};
                        else         c_vec <= {162'd0, |c_vec};
                        state <= ST_FMA_ADD;
                    end
                    else begin
                        if (shift_p) acc   <= {1'b0, acc[162:2], acc[1] | acc[0]};
                        else         c_vec <= {1'b0, c_vec[162:2], c_vec[1] | c_vec[0]};
                        sh_left <= sh_left - 14'sd1;
                    end
                end

                ST_FMA_ADD: begin
                    if (!eff_sub) begin
                        if (fma_sum_w[ALIGN_W]) begin
                            acc   <= {fma_sum_w[ALIGN_W:2], fma_sum_w[1] | fma_sum_w[0]};
                            exp_r <= exp_r + 14'sd1;
                        end
                        else begin
                            acc <= fma_sum_w[ALIGN_W-1:0];
                        end
                        res_sign <= p_sign;
                    end
                    else if (fma_sum_w[ALIGN_W]) begin
                        acc      <= fma_sum_w[ALIGN_W-1:0];
                        res_sign <= p_sign;
                    end
                    else begin
                        acc      <= ~fma_sum_w[ALIGN_W-1:0] + 163'd1;
                        res_sign <= c_sign;
                    end
                    state <= ST_FMA_NORM;
                end

                ST_FMA_NORM: begin
                    if (acc == '0) begin
                        finish_fpr(is_d_r ? {(rm_r == RM_RDN), 63'd0} : box_s({(rm_r == RM_RDN), 31'd0}), 5'd0);
                    end
                    else if (acc[162]) begin
                        logic signed [13:0] eb;
                        eb = exp_r + (is_d_r ? 14'sd1023 : 14'sd127);
                        exp_r    <= eb;
                        sub_done <= 1'b0;
                        state    <= ST_FMA_PREP;
                    end
                    else begin
                        acc   <= {acc[161:0], 1'b0};
                        exp_r <= exp_r - 14'sd1;
                    end
                end

                // Pre-register 138-bit sticky OR reduction before rounding and finish_fpr CE.
                ST_FMA_PREP: begin
                    if (!is_d_r) begin
                        fma_sig_r <= {29'd0, acc[162 -: 24]};
                        fma_g_r   <= acc[162 - 24];
                        fma_st_r  <= |acc[162 - 25 : 0];
                    end
                    else begin
                        fma_sig_r <= acc[162 -: 53];
                        fma_g_r   <= acc[162 - 53];
                        fma_st_r  <= |acc[162 - 54 : 0];
                    end
                    state <= ST_FMA_ROUND;
                end

                ST_FMA_ROUND: begin
                    logic inc_n;
                    inc_n      = round_up(res_sign, fma_sig_r[0], fma_g_r, fma_st_r, rm_r);
                    fma_sig_rn <= {1'b0, fma_sig_r} + {53'd0, inc_n};
                    fma_inex_r <= fma_g_r | fma_st_r;
                    state      <= ST_FMA_PACK;
                end

                ST_FMA_PACK: begin
                    logic ovf_n;
                    logic signed [13:0] e_unb_rnd, max_e;
                    logic [4:0] fl;

                    max_e     = is_d_r ? 14'sd2047 : 14'sd255;
                    ovf_n     = is_d_r ? fma_sig_rn[53] : fma_sig_rn[24];
                    e_unb_rnd = ovf_n ? (exp_r + 14'sd1) : exp_r;
                    fl        = 5'd0;

                    if (!sub_done) begin
                        if (e_unb_rnd >= max_e) begin
                            fl[FFLAG_OF] = 1'b1;
                            fl[FFLAG_NX] = 1'b1;
                            if (is_d_r) finish_fpr(overflow_to_inf(res_sign, rm_r) ? {res_sign, 11'h7FF, 52'd0} : {res_sign, 11'h7FE, 52'hF_FFFF_FFFF_FFFF}, fl);
                            else        finish_fpr(overflow_to_inf(res_sign, rm_r) ? box_s({res_sign, 8'hFF, 23'd0}) : box_s({res_sign, 8'hFE, 23'h7FFFFF}), fl);
                        end
                        else if (exp_r >= 14'sd1) begin
                            fl[FFLAG_NX] = fma_inex_r;
                            if (is_d_r) finish_fpr(ovf_n ? {res_sign, e_unb_rnd[10:0], fma_sig_rn[52:1]} : {res_sign, exp_r[10:0], fma_sig_rn[51:0]}, fl);
                            else        finish_fpr(ovf_n ? box_s({res_sign, e_unb_rnd[7:0], fma_sig_rn[23:1]}) : box_s({res_sign, exp_r[7:0], fma_sig_rn[22:0]}), fl);
                        end
                        else begin
                            tiny_r  <= (e_unb_rnd < 14'sd1);
                            sh_left <= 14'sd1 - exp_r;
                            state   <= ST_FMA_SUB;
                        end
                    end
                    else begin
                        fl[FFLAG_NX] = fma_inex_r;
                        fl[FFLAG_UF] = tiny_r & fma_inex_r;
                        if (is_d_r) finish_fpr(fma_sig_rn[52] ? {res_sign, 11'd1, fma_sig_rn[51:0]} : {res_sign, 11'd0, fma_sig_rn[51:0]}, fl);
                        else        finish_fpr(fma_sig_rn[23] ? box_s({res_sign, 8'd1, fma_sig_rn[22:0]}) : box_s({res_sign, 8'd0, fma_sig_rn[22:0]}), fl);
                    end
                end

                ST_FMA_SUB: begin
                    if (sh_left <= 14'sd0) begin
                        sub_done <= 1'b1;
                        state    <= ST_FMA_PREP;
                    end
                    else if (sh_left >= 14'sd163) begin
                        acc      <= {162'd0, |acc};
                        sub_done <= 1'b1;
                        state    <= ST_FMA_PREP;
                    end
                    else begin
                        acc     <= {1'b0, acc[162:2], acc[1] | acc[0]};
                        sh_left <= sh_left - 14'sd1;
                    end
                end

                // ---- Iterative restoring FDIV / FSQRT ----
                ST_DIV_INIT: begin
                    if (op_r == FOP_FSQRT) begin
                        res_sign <= u_s[0];
                        if (u_snan[0])              finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), 5'b10000);
                        else if (u_nan[0])          finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), 5'd0);
                        else if (u_z[0])            finish_fpr(is_d_r ? {u_s[0], 63'd0} : box_s({u_s[0], 31'd0}), 5'd0);
                        else if (u_s[0])            finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), 5'b10000);
                        else if (u_inf[0])          finish_fpr(is_d_r ? {1'b0, 11'h7FF, 52'd0} : box_s({1'b0, 8'hFF, 23'd0}), 5'd0);
                        else begin
                            exp_r    <= u_e[0] >>> 1;
                            sqrt_rad <= u_e[0][0] ? {u_m[0], 57'd0} : {1'b0, u_m[0], 56'd0};
                            div_rem  <= 57'd0;
                            div_q    <= 55'd0;
                            cnt      <= is_d_r ? 8'd55 : 8'd26;
                            state    <= ST_SQRT_RUN;
                        end
                    end
                    else begin
                        res_sign <= u_s[0] ^ u_s[1];
                        if (u_snan[0] || u_snan[1])                   finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), 5'b10000);
                        else if (u_nan[0] || u_nan[1])                finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), 5'd0);
                        else if ((u_inf[0] && u_inf[1]) || (u_z[0] && u_z[1])) finish_fpr(is_d_r ? CANON_NAN_D : box_s(CANON_NAN_S), 5'b10000);
                        else if (u_z[1])                              finish_fpr(is_d_r ? {u_s[0] ^ u_s[1], 11'h7FF, 52'd0} : box_s({u_s[0] ^ u_s[1], 8'hFF, 23'd0}), {!u_inf[0] ? 5'b01000 : 5'd0});
                        else if (u_inf[0])                            finish_fpr(is_d_r ? {u_s[0] ^ u_s[1], 11'h7FF, 52'd0} : box_s({u_s[0] ^ u_s[1], 8'hFF, 23'd0}), 5'd0);
                        else if (u_z[0] || u_inf[1])                  finish_fpr(is_d_r ? {u_s[0] ^ u_s[1], 63'd0} : box_s({u_s[0] ^ u_s[1], 31'd0}), 5'd0);
                        else begin
                            if (u_m[0] < u_m[1]) begin
                                exp_r   <= (u_e[0] - u_e[1]) - 14'sd1;
                                div_rem <= {3'd0, u_m[0], 1'b0} - {4'd0, u_m[1]};
                            end
                            else begin
                                exp_r   <= u_e[0] - u_e[1];
                                div_rem <= {4'd0, u_m[0]} - {4'd0, u_m[1]};
                            end
                            mul_sh <= 53'd0;
                            div_q  <= 55'd1;
                            cnt    <= is_d_r ? 8'd54 : 8'd25;
                            state  <= ST_DIV_RUN;
                        end
                    end
                end

                ST_DIV_RUN: begin
                    if (!div_sub[56]) begin
                        div_rem <= div_sub;
                        div_q   <= {div_q[53:0], 1'b1};
                    end
                    else begin
                        div_rem <= div_shifted;
                        div_q   <= {div_q[53:0], 1'b0};
                    end
                    if (cnt == 8'd1) state <= ST_DIV_PACK;
                    else             cnt   <= cnt - 8'd1;
                end

                ST_SQRT_RUN: begin
                    sqrt_rad <= {sqrt_rad[107:0], 2'b00};
                    if (!sq_sub[56]) begin
                        div_rem <= sq_sub;
                        div_q   <= {div_q[53:0], 1'b1};
                    end
                    else begin
                        div_rem <= sq_shifted;
                        div_q   <= {div_q[53:0], 1'b0};
                    end
                    if (cnt == 8'd1) state <= ST_DIV_PACK;
                    else             cnt   <= cnt - 8'd1;
                end

                ST_DIV_PACK: begin
                    // Reuse FMA's normal/subnormal rounder by placing quotient into acc MSB.
                    logic st_rem;
                    st_rem = (div_rem != 57'd0);
                    if (is_d_r) acc <= {div_q, st_rem, 107'd0};
                    else        acc <= {div_q[25:0], st_rem, 136'd0};
                    exp_r    <= exp_r + (is_d_r ? 14'sd1023 : 14'sd127);
                    sub_done <= 1'b0;
                    state    <= ST_FMA_PREP;
                end

                // ---- fcvt.s.d ----
                ST_CVT_SD_SH: begin
                    if (sh_left <= 14'sd0) begin
                        state <= ST_CVT_SD_RND;
                    end
                    else if (sh_left >= 14'sd55) begin
                        acc   <= 163'd0;
                        st_r  <= 1'b1;
                        state <= ST_CVT_SD_RND;
                    end
                    else begin
                        acc     <= {1'b0, acc[162:1]};
                        st_r    <= st_r | acc[109];
                        sh_left <= sh_left - 14'sd1;
                    end
                end

                ST_CVT_SD_RND: begin
                    logic [23:0] sig_n;
                    logic g_n, st_n, inc_n;
                    logic [24:0] sig_rn;
                    logic signed [13:0] e_unb_rnd;
                    logic [4:0] fl;

                    sig_n = acc[162 -: 24];
                    g_n   = acc[162 - 24];
                    st_n  = (|acc[162 - 25 : 109]) | st_r;
                    inc_n = round_up(res_sign, sig_n[0], g_n, st_n, rm_r);
                    sig_rn = {1'b0, sig_n} + {24'd0, inc_n};
                    e_unb_rnd = sig_rn[24] ? (exp_r + 14'sd1) : exp_r;
                    fl = 5'd0;

                    if (e_unb_rnd >= 14'sd255) begin
                        fl[FFLAG_OF] = 1'b1;
                        fl[FFLAG_NX] = 1'b1;
                        finish_fpr(overflow_to_inf(res_sign, rm_r) ? box_s({res_sign, 8'hFF, 23'd0}) : box_s({res_sign, 8'hFE, 23'h7FFFFF}), fl);
                    end
                    else if (exp_r >= 14'sd1) begin
                        fl[FFLAG_NX] = g_n | st_n;
                        finish_fpr(sig_rn[24] ? box_s({res_sign, e_unb_rnd[7:0], sig_rn[23:1]}) : box_s({res_sign, exp_r[7:0], sig_rn[22:0]}), fl);
                    end
                    else begin
                        // Recompute tininess-after-rounding on unshifted magnitude.
                        logic [23:0] su;
                        logic gu, stu, incu;
                        logic [24:0] rnu;
                        su   = u_m[0][52:29];
                        gu   = u_m[0][28];
                        stu  = |u_m[0][27:0];
                        incu = round_up(res_sign, su[0], gu, stu, rm_r);
                        rnu  = {1'b0, su} + {24'd0, incu};
                        fl[FFLAG_NX] = g_n | st_n;
                        fl[FFLAG_UF] = ((rnu[24] ? (exp_r + 14'sd1) : exp_r) < 14'sd1) & (g_n | st_n);
                        finish_fpr(sig_rn[23] ? box_s({res_sign, 8'd1, sig_rn[22:0]}) : box_s({res_sign, 8'd0, sig_rn[22:0]}), fl);
                    end
                end

                // ---- fcvt.{w,wu}.{s,d} ----
                ST_CVT_TI_SH: begin
                    if (sh_left <= 14'sd0) begin
                        int_mag <= acc[32:1];
                        acc[0]  <= acc[33];
                        g_r     <= acc[0];
                        state   <= ST_CVT_TI_RND;
                    end
                    else begin
                        st_r      <= st_r | acc[0];
                        acc[52:0] <= {1'b0, acc[52:1]};
                        sh_left   <= sh_left - 14'sd1;
                    end
                end

                ST_CVT_TI_RND: begin
                    logic inc, is_u;
                    logic [32:0] int_rnd;
                    logic [4:0] fl;
                    is_u    = (op_r == FOP_FCVT_WU_F);
                    inc     = round_up(res_sign, int_mag[0], g_r, st_r, rm_r);
                    int_rnd = {acc[0], int_mag} + {32'd0, inc};
                    fl      = 5'd0;
                    if (is_u) begin
                        if (res_sign && int_rnd != '0)       finish_gpr(32'd0, 5'b10000);
                        else if (!res_sign && int_rnd[32])   finish_gpr(32'hFFFF_FFFF, 5'b10000);
                        else                                 finish_gpr(int_rnd[31:0], {4'd0, g_r | st_r});
                    end
                    else if (res_sign) begin
                        if (int_rnd > 33'h0_8000_0000)       finish_gpr(32'h8000_0000, 5'b10000);
                        else                                 finish_gpr(32'd0 - int_rnd[31:0], {4'd0, g_r | st_r});
                    end
                    else begin
                        if (int_rnd > 33'h0_7FFF_FFFF)       finish_gpr(32'h7FFF_FFFF, 5'b10000);
                        else                                 finish_gpr(int_rnd[31:0], {4'd0, g_r | st_r});
                    end
                end

                // ---- fcvt.{s,d}.{w,wu} ----
                ST_CVT_FI_NORM: begin
                    if (int_mag[31]) begin
                        state <= ST_CVT_FI_RND;
                    end
                    else begin
                        int_mag <= {int_mag[30:0], 1'b0};
                        exp_r   <= exp_r - 14'sd1;
                    end
                end

                ST_CVT_FI_RND: begin
                    if (is_d_r) begin
                        finish_fpr({res_sign, 11'(exp_r + 14'sd1023), int_mag[30:0], 21'd0}, 5'd0);
                    end
                    else begin
                        logic [23:0] sig_s;
                        logic g_s, st_s, inc_s;
                        logic [24:0] rnd_s;
                        logic [7:0] exp_s;
                        exp_s = 8'(exp_r + 14'sd127);
                        sig_s = int_mag[31:8];
                        g_s   = int_mag[7];
                        st_s  = |int_mag[6:0];
                        inc_s = round_up(res_sign, sig_s[0], g_s, st_s, rm_r);
                        rnd_s = {1'b0, sig_s} + {24'd0, inc_s};
                        finish_fpr(rnd_s[24] ? box_s({res_sign, exp_s + 8'd1, rnd_s[23:1]}) : box_s({res_sign, exp_s, rnd_s[22:0]}), {4'd0, g_s | st_s});
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
