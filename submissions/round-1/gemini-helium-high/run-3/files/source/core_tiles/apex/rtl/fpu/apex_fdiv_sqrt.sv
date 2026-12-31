`include "apex_fpu_pkg.vh"

// Parameterized IEEE-754 iterative floating-point divider and square root.
// Uses exact restoring bit-at-a-time recurrence with exact sticky bit from
// nonzero final remainder, supporting all 5 rounding modes and RISC-V
// tininess-after-rounding UF flag.
module apex_fdiv_sqrt #(
    parameter int EXP_W = 8,
    parameter int MAN_W = 23
) (
    input  logic                 clk,
    input  logic                 n_rst,
    input  logic                 flush,
    input  logic                 start,
    input  logic                 is_sqrt,
    input  logic                 is_single,
    input  logic [EXP_W+MAN_W:0] a_in,
    input  logic [EXP_W+MAN_W:0] b_in,
    input  logic [2:0]           rm_in,
    input  logic [4:0]           rd_in,
    output logic                 busy,
    output logic                 done,
    output logic                 pack_active,
    output logic [EXP_W+MAN_W:0] pack_res_comb,
    output logic [4:0]           pack_flags_comb,
    output logic [EXP_W+MAN_W:0] res_out,
    output logic [4:0]           fflags_out,
    output logic [4:0]           rd_out
);
    import apex_fpu_pkg::*;

    localparam int W       = EXP_W + MAN_W + 1;
    localparam int SIG_W   = MAN_W + 1;              // 24 (F) or 53 (D)
    localparam int BIAS    = (1 << (EXP_W - 1)) - 1; // 127 (F) or 1023 (D)
    localparam int MAX_EXP = (1 << EXP_W) - 1;       // 255 (F) or 2047 (D)
    localparam int EXP_EXT_W = EXP_W + 3;
    localparam int Q_W     = SIG_W + 2;              // 1.man + guard + round (26 or 55 bits)
    localparam int R_W     = SIG_W + 4;              // remainder width with sign/carry
    localparam logic [W-1:0] CANON_NAN = {1'b0, {EXP_W{1'b1}}, 1'b1, {(MAN_W-1){1'b0}}};

    typedef enum logic [2:0] {
        ST_IDLE     = 3'd0,
        ST_UNPACK   = 3'd1,
        ST_INIT     = 3'd2,
        ST_DIV      = 3'd3,
        ST_SQRT     = 3'd4,
        ST_PACK     = 3'd5,
        ST_PACK_RND = 3'd6
    } state_t;

    state_t state;
    logic [6:0] cnt;
    logic res_sign;
    logic is_sqrt_r;
    logic is_single_r;
    logic [2:0] rm_r;
    logic [4:0] rd_r;
    logic signed [EXP_EXT_W-1:0] exp_r;

    // Registered raw operands (breaks forwarding/S->D->CLZ->sub timing chain)
    logic [W-1:0] a_raw_r;
    logic [W-1:0] b_raw_r;

    // Registered normalized operands (populated in ST_UNPACK, consumed in ST_INIT)
    logic a_s_r, a_z_r, a_inf_r, a_nan_r, a_snan_r;
    logic b_s_r, b_z_r, b_inf_r, b_nan_r, b_snan_r;
    logic signed [EXP_EXT_W-1:0] a_e_r, b_e_r;
    logic [SIG_W-1:0] a_m_r, b_m_r;

    // Divider state: sig_a, sig_b normalized in [1, 2) represented as SIG_W-bit ints.
    logic [SIG_W-1:0] div_d;
    logic [R_W-1:0]   rem_r;
    logic [Q_W-1:0]   q_r;

    // Sqrt state: radicand shifted left 1 if unbiased exponent is odd.
    // Radicand value in [1, 4) with bit positions:
    //   Take 2 bits per iteration starting from MSB.
    logic [2*Q_W-1:0] rad_r;
    logic [Q_W+1:0]   sq_rem;
    logic [Q_W-1:0]   sq_q;

    // Special result bypass (finishes in 1 cycle).
    logic special_r;
    logic [W-1:0] special_res_r;
    logic [4:0] special_flags_r;

    // Registered ST_PACK -> ST_PACK_RND intermediates (cuts subnormal shifter out of res_out_reg/D).
    logic                        pk_sticky_rem_r;
    logic signed [EXP_EXT_W-1:0] pk_e_biased_r;
    logic [Q_W:0]                pk_sub_vec_r;
    logic                        pk_tiny_r;

    function automatic void unpack_norm(
        input  logic [W-1:0]                x,
        output logic                        sign,
        output logic                        is_zero,
        output logic                        is_inf,
        output logic                        is_nan,
        output logic                        is_snan,
        output logic signed [EXP_EXT_W-1:0] exp_unb,
        output logic [SIG_W-1:0]            sig
    );
        logic [EXP_W-1:0] e;
        logic [MAN_W-1:0] m;
        int unsigned sh;
        sign    = x[W-1];
        e       = x[W-2 -: EXP_W];
        m       = x[MAN_W-1:0];
        is_zero = (e == '0) && (m == '0);
        is_inf  = (&e) && (m == '0);
        is_nan  = (&e) && (m != '0);
        is_snan = is_nan && !m[MAN_W-1];
        if (e != '0) begin
            exp_unb = $signed(EXP_EXT_W'(e)) - $signed(EXP_EXT_W'(BIAS));
            sig     = {1'b1, m};
        end
        else if (m != '0) begin
            logic [SIG_W-1:0] mv;
            sh = MAN_W;
            for (int i = 0; i < MAN_W; i++) begin
                if (m[i]) begin
                    sh = MAN_W - 1 - i;
                end
            end
            // Logarithmic left shift avoids dynamic shift chains.
            mv = {m, 1'b0};
            if (sh[0]) mv = {mv[SIG_W-2:0],  1'b0};
            if (sh[1]) mv = {mv[SIG_W-3:0],  2'b0};
            if (sh[2]) mv = {mv[SIG_W-5:0],  4'b0};
            if (sh[3]) mv = {mv[SIG_W-9:0],  8'b0};
            if (sh[4]) mv = {mv[SIG_W-17:0], 16'b0};
            if (SIG_W > 32 && sh[5]) mv = mv << 32;
            exp_unb = $signed(EXP_EXT_W'(1 - BIAS)) - $signed(EXP_EXT_W'(sh + 1));
            sig     = mv;
        end
        else begin
            exp_unb = '0;
            sig     = '0;
        end
    endfunction

    // Combinational ST_PACK shift helper + ST_PACK_RND rounding/pack stage
    logic                        c_pk_sticky_rem;
    logic signed [EXP_EXT_W-1:0] c_pk_e_biased;
    logic [Q_W:0]                c_pk_sub_vec;
    logic                        c_pk_tiny;

    always_comb begin
        logic [Q_W:0]                mag_full;
        logic [SIG_W-1:0]            sig_n;
        logic                        g_n, st_n, inc_n;
        logic [SIG_W:0]              sig_rn;
        logic signed [EXP_EXT_W-1:0] e_unb_rnd;
        int unsigned                 sub_sh;
        logic [5:0]                  sh6;
        logic                        st_lost;
        logic [Q_W:0]                sv;

        c_pk_sticky_rem = (rem_r != '0);
        mag_full        = {q_r, c_pk_sticky_rem};
        c_pk_e_biased   = exp_r + $signed(EXP_EXT_W'(BIAS));

        sig_n     = q_r[Q_W-1 : 2];
        g_n       = q_r[1];
        st_n      = q_r[0] | c_pk_sticky_rem;
        inc_n     = round_up(res_sign, sig_n[0], g_n, st_n, rm_r);
        sig_rn    = {1'b0, sig_n} + {{SIG_W{1'b0}}, inc_n};
        e_unb_rnd = sig_rn[SIG_W] ? (c_pk_e_biased + $signed(EXP_EXT_W'(1))) : c_pk_e_biased;
        c_pk_tiny = (e_unb_rnd < $signed(EXP_EXT_W'(1)));

        sub_sh  = 0;
        sh6     = '0;
        st_lost = 1'b0;
        sv      = mag_full;
        if (c_pk_e_biased >= $signed(EXP_EXT_W'(1))) begin
            c_pk_sub_vec = mag_full;
        end
        else begin
            sub_sh = int'($signed(EXP_EXT_W'(1)) - c_pk_e_biased);
            if (sub_sh >= Q_W + 1) begin
                c_pk_sub_vec = {{Q_W{1'b0}}, |mag_full};
            end
            else begin
                sh6 = 6'(sub_sh);
                if (sh6[0]) begin st_lost |= |sv[0:0];  sv = {1'b0,  sv[Q_W:1]};  end
                if (sh6[1]) begin st_lost |= |sv[1:0];  sv = {2'b0,  sv[Q_W:2]};  end
                if (sh6[2]) begin st_lost |= |sv[3:0];  sv = {4'b0,  sv[Q_W:4]};  end
                if (sh6[3]) begin st_lost |= |sv[7:0];  sv = {8'b0,  sv[Q_W:8]};  end
                if (sh6[4]) begin st_lost |= |sv[15:0]; sv = {16'b0, sv[Q_W:16]}; end
                if (sh6[5]) begin
                    st_lost |= |(sv & (((Q_W + 1)'(1) << 32) - (Q_W + 1)'(1)));
                    sv       = sv >> 32;
                end
                sv[0]        = sv[0] | st_lost;
                c_pk_sub_vec = sv;
            end
        end
    end

    logic [W-1:0] pack_res;
    logic [4:0]   pack_flags;
    assign pack_active     = (state == ST_PACK_RND);
    assign pack_res_comb   = pack_res;
    assign pack_flags_comb = pack_flags;

    always_comb begin
        logic [SIG_W-1:0]            sig_n;
        logic                        g_n, st_n, inc_n;
        logic [SIG_W:0]              sig_rn;
        logic signed [EXP_EXT_W-1:0] e_unb_rnd;
        logic [SIG_W-1:0]            sig_sub;
        logic                        g_sub, st_sub, inc_sub;
        logic [SIG_W:0]              sig_rsub;

        pack_res   = '0;
        pack_flags = '0;
        sig_n      = '0;
        g_n        = 1'b0;
        st_n       = 1'b0;
        inc_n      = 1'b0;
        sig_rn     = '0;
        e_unb_rnd  = '0;
        sig_sub    = '0;
        g_sub      = 1'b0;
        st_sub     = 1'b0;
        inc_sub    = 1'b0;
        sig_rsub   = '0;

        if (special_r) begin
            pack_res   = special_res_r;
            pack_flags = special_flags_r;
        end
        else if (is_single_r && (MAN_W == 52)) begin
            pack_res   = {res_sign, pk_e_biased_r[EXP_W-1:0], q_r[24:2], q_r[1], q_r[0], 26'd0, pk_sticky_rem_r};
            pack_flags = '0;
        end
        else begin
            sig_n     = q_r[Q_W-1 : 2];
            g_n       = q_r[1];
            st_n      = q_r[0] | pk_sticky_rem_r;
            inc_n     = round_up(res_sign, sig_n[0], g_n, st_n, rm_r);
            sig_rn    = {1'b0, sig_n} + {{SIG_W{1'b0}}, inc_n};
            e_unb_rnd = sig_rn[SIG_W] ? (pk_e_biased_r + $signed(EXP_EXT_W'(1))) : pk_e_biased_r;

            if (e_unb_rnd >= $signed(EXP_EXT_W'(MAX_EXP))) begin
                pack_flags[FFLAG_OF] = 1'b1;
                pack_flags[FFLAG_NX] = 1'b1;
                if (overflow_to_inf(res_sign, rm_r)) begin
                    pack_res = {res_sign, {EXP_W{1'b1}}, {MAN_W{1'b0}}};
                end
                else begin
                    pack_res = {res_sign, {(EXP_W-1){1'b1}}, 1'b0, {MAN_W{1'b1}}};
                end
            end
            else if (pk_e_biased_r >= $signed(EXP_EXT_W'(1))) begin
                pack_flags[FFLAG_NX] = g_n | st_n;
                if (sig_rn[SIG_W]) begin
                    pack_res = {res_sign, e_unb_rnd[EXP_W-1:0], sig_rn[SIG_W-1:1]};
                end
                else begin
                    pack_res = {res_sign, pk_e_biased_r[EXP_W-1:0], sig_rn[MAN_W-1:0]};
                end
            end
            else begin
                sig_sub  = pk_sub_vec_r[Q_W -: SIG_W];
                g_sub    = pk_sub_vec_r[2];
                st_sub   = pk_sub_vec_r[1] | pk_sub_vec_r[0];
                inc_sub  = round_up(res_sign, sig_sub[0], g_sub, st_sub, rm_r);
                sig_rsub = {1'b0, sig_sub} + {{SIG_W{1'b0}}, inc_sub};

                pack_flags[FFLAG_NX] = g_sub | st_sub;
                pack_flags[FFLAG_UF] = pk_tiny_r & (g_sub | st_sub);
                if (sig_rsub[MAN_W]) begin
                    pack_res = {res_sign, EXP_W'(1), sig_rsub[MAN_W-1:0]};
                end
                else begin
                    pack_res = {res_sign, {EXP_W{1'b0}}, sig_rsub[MAN_W-1:0]};
                end
            end
        end
    end

    // Start unpack wires
    logic a_s, a_z, a_inf, a_nan, a_snan;
    logic b_s, b_z, b_inf, b_nan, b_snan;
    logic signed [EXP_EXT_W-1:0] a_e, b_e;
    logic [SIG_W-1:0] a_m, b_m;

    // Next-step combinational wires for restoring div and sqrt
    logic [R_W-1:0]   div_shifted;
    logic [R_W-1:0]   div_sub;
    logic [Q_W+1:0]   sq_shifted;
    logic [Q_W+1:0]   sq_trial;
    logic [Q_W+1:0]   sq_sub;

    always_comb begin
        unpack_norm(a_raw_r, a_s, a_z, a_inf, a_nan, a_snan, a_e, a_m);
        unpack_norm(b_raw_r, b_s, b_z, b_inf, b_nan, b_snan, b_e, b_m);

        div_shifted = rem_r << 1;
        div_sub     = div_shifted - R_W'(div_d);

        sq_shifted  = {sq_rem[Q_W-1:0], rad_r[2*Q_W-1 -: 2]};
        sq_trial    = {sq_q, 2'b01};
        sq_sub      = sq_shifted - sq_trial;
    end

    logic busy_q;
    assign busy = busy_q;

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state           <= ST_IDLE;
            busy_q          <= 1'b0;
            cnt             <= '0;
            res_sign        <= 1'b0;
            is_sqrt_r       <= 1'b0;
            is_single_r     <= 1'b0;
            rm_r            <= '0;
            rd_r            <= '0;
            exp_r           <= '0;
            a_raw_r         <= '0;
            b_raw_r         <= '0;
            a_s_r           <= 1'b0;
            a_z_r           <= 1'b0;
            a_inf_r         <= 1'b0;
            a_nan_r         <= 1'b0;
            a_snan_r        <= 1'b0;
            b_s_r           <= 1'b0;
            b_z_r           <= 1'b0;
            b_inf_r         <= 1'b0;
            b_nan_r         <= 1'b0;
            b_snan_r        <= 1'b0;
            a_e_r           <= '0;
            b_e_r           <= '0;
            a_m_r           <= '0;
            b_m_r           <= '0;
            div_d           <= '0;
            rem_r           <= '0;
            q_r             <= '0;
            rad_r           <= '0;
            sq_rem          <= '0;
            sq_q            <= '0;
            special_r       <= 1'b0;
            special_res_r   <= '0;
            special_flags_r <= '0;
            pk_sticky_rem_r <= 1'b0;
            pk_e_biased_r   <= '0;
            pk_sub_vec_r    <= '0;
            pk_tiny_r       <= 1'b0;
            done            <= 1'b0;
            res_out         <= '0;
            fflags_out      <= '0;
            rd_out          <= '0;
        end
        else if (flush) begin
            state  <= ST_IDLE;
            busy_q <= 1'b0;
            done   <= 1'b0;
        end
        else begin
            done <= 1'b0;
            case (state)
                ST_IDLE: begin
                    if (start) begin
                        busy_q      <= 1'b1;
                        is_sqrt_r   <= is_sqrt;
                        is_single_r <= is_single;
                        rm_r        <= rm_in;
                        rd_r        <= rd_in;
                        a_raw_r     <= a_in;
                        b_raw_r     <= b_in;
                        state       <= ST_UNPACK;
                    end
                end

                ST_UNPACK: begin
                    a_s_r    <= a_s;
                    a_z_r    <= a_z;
                    a_inf_r  <= a_inf;
                    a_nan_r  <= a_nan;
                    a_snan_r <= a_snan;
                    a_e_r    <= a_e;
                    a_m_r    <= a_m;
                    b_s_r    <= b_s;
                    b_z_r    <= b_z;
                    b_inf_r  <= b_inf;
                    b_nan_r  <= b_nan;
                    b_snan_r <= b_snan;
                    b_e_r    <= b_e;
                    b_m_r    <= b_m;
                    state    <= ST_INIT;
                end

                ST_INIT: begin
                    special_r       <= 1'b0;
                    special_flags_r <= '0;
                    if (is_sqrt_r) begin
                        res_sign <= a_s_r;
                        if (a_snan_r) begin
                            special_r                 <= 1'b1;
                            special_res_r             <= CANON_NAN;
                            special_flags_r[FFLAG_NV] <= 1'b1;
                            state                     <= ST_PACK;
                        end
                        else if (a_nan_r) begin
                            special_r     <= 1'b1;
                            special_res_r <= CANON_NAN;
                            state         <= ST_PACK;
                        end
                        else if (a_z_r) begin
                            special_r     <= 1'b1;
                            special_res_r <= {a_s_r, {(W-1){1'b0}}};
                            state         <= ST_PACK;
                        end
                        else if (a_s_r) begin
                            special_r                 <= 1'b1;
                            special_res_r             <= CANON_NAN;
                            special_flags_r[FFLAG_NV] <= 1'b1;
                            state                     <= ST_PACK;
                        end
                        else if (a_inf_r) begin
                            special_r     <= 1'b1;
                            special_res_r <= {1'b0, {EXP_W{1'b1}}, {MAN_W{1'b0}}};
                            state         <= ST_PACK;
                        end
                        else begin
                            exp_r <= a_e_r >>> 1;
                            if (a_e_r[0]) begin
                                rad_r <= {a_m_r, {(2*Q_W - SIG_W){1'b0}}};
                            end
                            else begin
                                rad_r <= {1'b0, a_m_r, {(2*Q_W - SIG_W - 1){1'b0}}};
                            end
                            sq_rem <= '0;
                            sq_q   <= '0;
                            cnt    <= (is_single_r && (MAN_W == 52)) ? 7'd26 : 7'(Q_W);
                            state  <= ST_SQRT;
                        end
                    end
                    else begin
                        res_sign <= a_s_r ^ b_s_r;
                        if (a_snan_r || b_snan_r) begin
                            special_r                 <= 1'b1;
                            special_res_r             <= CANON_NAN;
                            special_flags_r[FFLAG_NV] <= 1'b1;
                            state                     <= ST_PACK;
                        end
                        else if (a_nan_r || b_nan_r) begin
                            special_r     <= 1'b1;
                            special_res_r <= CANON_NAN;
                            state         <= ST_PACK;
                        end
                        else if ((a_inf_r && b_inf_r) || (a_z_r && b_z_r)) begin
                            special_r                 <= 1'b1;
                            special_res_r             <= CANON_NAN;
                            special_flags_r[FFLAG_NV] <= 1'b1;
                            state                     <= ST_PACK;
                        end
                        else if (b_z_r) begin
                            special_r                 <= 1'b1;
                            special_res_r             <= {a_s_r ^ b_s_r, {EXP_W{1'b1}}, {MAN_W{1'b0}}};
                            special_flags_r[FFLAG_DZ] <= !a_inf_r;
                            state                     <= ST_PACK;
                        end
                        else if (a_inf_r) begin
                            special_r     <= 1'b1;
                            special_res_r <= {a_s_r ^ b_s_r, {EXP_W{1'b1}}, {MAN_W{1'b0}}};
                            state         <= ST_PACK;
                        end
                        else if (a_z_r || b_inf_r) begin
                            special_r     <= 1'b1;
                            special_res_r <= {a_s_r ^ b_s_r, {(W-1){1'b0}}};
                            state         <= ST_PACK;
                        end
                        else begin
                            if (a_m_r < b_m_r) begin
                                exp_r <= (a_e_r - b_e_r) - $signed(EXP_EXT_W'(1));
                                rem_r <= R_W'({a_m_r, 1'b0}) - R_W'(b_m_r);
                            end
                            else begin
                                exp_r <= a_e_r - b_e_r;
                                rem_r <= R_W'(a_m_r) - R_W'(b_m_r);
                            end
                            div_d <= b_m_r;
                            q_r   <= {{(Q_W-1){1'b0}}, 1'b1};
                            cnt   <= (is_single_r && (MAN_W == 52)) ? 7'd25 : 7'(Q_W - 1);
                            state <= ST_DIV;
                        end
                    end
                end

                ST_DIV: begin
                    if (!div_sub[R_W-1]) begin
                        rem_r <= div_sub;
                        q_r   <= {q_r[Q_W-2:0], 1'b1};
                    end
                    else begin
                        rem_r <= div_shifted;
                        q_r   <= {q_r[Q_W-2:0], 1'b0};
                    end
                    if (cnt == 7'd1) begin
                        state <= ST_PACK;
                    end
                    else begin
                        cnt <= cnt - 7'd1;
                    end
                end

                ST_SQRT: begin
                    rad_r <= rad_r << 2;
                    if (!sq_sub[Q_W+1]) begin
                        sq_rem <= sq_sub;
                        sq_q   <= {sq_q[Q_W-2:0], 1'b1};
                    end
                    else begin
                        sq_rem <= sq_shifted;
                        sq_q   <= {sq_q[Q_W-2:0], 1'b0};
                    end
                    if (cnt == 7'd1) begin
                        q_r   <= !sq_sub[Q_W+1] ? {sq_q[Q_W-2:0], 1'b1} : {sq_q[Q_W-2:0], 1'b0};
                        rem_r <= R_W'(!sq_sub[Q_W+1] ? (sq_sub != '0) : (sq_shifted != '0));
                        state <= ST_PACK;
                    end
                    else begin
                        cnt <= cnt - 7'd1;
                    end
                end

                ST_PACK: begin
                    pk_sticky_rem_r <= c_pk_sticky_rem;
                    pk_e_biased_r   <= c_pk_e_biased;
                    pk_sub_vec_r    <= c_pk_sub_vec;
                    pk_tiny_r       <= c_pk_tiny;
                    state           <= ST_PACK_RND;
                end

                ST_PACK_RND: begin
                    done       <= 1'b1;
                    res_out    <= pack_res;
                    fflags_out <= pack_flags;
                    rd_out     <= rd_r;
                    busy_q     <= 1'b0;
                    state      <= ST_IDLE;
                end

                default: begin
                    busy_q <= 1'b0;
                    state  <= ST_IDLE;
                end
            endcase
        end
    end
endmodule
