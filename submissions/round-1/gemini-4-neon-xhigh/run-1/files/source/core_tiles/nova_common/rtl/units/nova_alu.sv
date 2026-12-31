`include "nova_pkg.vh"

// Single-cycle 32-bit integer ALU supporting RV32I + Zba + Zbb + Zbc + Zbkb +
// Zbs + Zicond, plus optional branch condition comparator.
module nova_alu #(
    parameter bit WITH_CLMUL = 1,
    parameter bit WITH_BRANCH = 1
) (
    input  nova_pkg::alu_op_t alu_op,
    input  nova_pkg::br_op_t  br_op,
    input  logic [31:0]       a,
    input  logic [31:0]       b,
    output logic [31:0]       result,
    output logic              branch_taken
);
    import nova_pkg::*;

    logic [4:0]  shamt;
    logic [31:0] add_a;
    logic [31:0] add_b;
    logic        sub_mode;
    logic [32:0] sum_ext;
    logic [31:0] sum;
    logic [32:0] cmp_sub;
    logic        eq;
    logic        cmp_lt_u;
    logic        cmp_lt_s;

    assign shamt    = b[4:0];
    assign sub_mode = (alu_op == ALU_SUB);

    // 32-bit adder/subtractor for ADD, SUB, and SH1/2/3ADD
    always_comb begin
        case (alu_op)
            ALU_SH1ADD: begin
                add_a = {a[30:0], 1'b0};
            end

            ALU_SH2ADD: begin
                add_a = {a[29:0], 2'b00};
            end

            ALU_SH3ADD: begin
                add_a = {a[28:0], 3'b000};
            end

            default: begin
                add_a = a;
            end
        endcase
    end

    assign add_b   = sub_mode ? ~b : b;
    assign sum_ext = {1'b0, add_a} + {1'b0, add_b} + {32'd0, sub_mode};
    assign sum     = sum_ext[31:0];

    // Dedicated direct subtractor (0 pre-muxes before CARRY4) shared by SLT/U, MIN/MAX/U, and branches
    assign cmp_sub  = {1'b0, a} + {1'b0, ~b} + 33'd1;
    assign eq       = (a == b);
    assign cmp_lt_u = ~cmp_sub[32];
    assign cmp_lt_s = (a[31] ^ b[31]) ? a[31] : ~cmp_sub[32];

    // Unified 32-bit funnel right-shifter/rotator (shared by SLL, SRL, SRA, ROL, ROR, BEXT)
    function automatic logic [31:0] rev32(input logic [31:0] x);
        logic [31:0] r;
        for (int i = 0; i < 32; i++) begin
            r[i] = x[31 - i];
        end
        return r;
    endfunction

    logic        sh_is_left;
    logic        sh_is_rot;
    logic        sh_is_arith;
    logic [31:0] sh_in;
    logic [30:0] sh_hi;
    logic [62:0] sh_shifted;
    logic [31:0] sh_out;
    logic [31:0] shift_res;

    assign sh_is_left  = (alu_op == ALU_SLL) || (alu_op == ALU_ROL);
    assign sh_is_rot   = (alu_op == ALU_ROL) || (alu_op == ALU_ROR);
    assign sh_is_arith = (alu_op == ALU_SRA);
    assign sh_in       = sh_is_left ? rev32(a) : a;
    assign sh_hi       = sh_is_rot   ? sh_in[30:0] :
                         sh_is_arith ? {31{a[31]}} : 31'd0;
    assign sh_shifted  = {sh_hi, sh_in} >> shamt;
    assign sh_out      = sh_shifted[31:0];
    assign shift_res   = sh_is_left ? rev32(sh_out) : sh_out;

    // Shared 2-level tree CLZ/CTZ and 3-level tree CPOP
    logic [31:0] clz_in;
    logic [5:0]  clz_ctz_cnt;
    logic [5:0]  cpop_cnt;

    assign clz_in = (alu_op == ALU_CTZ) ? rev32(a) : a;

    always_comb begin
        logic [3:0] grp_nz;
        logic [1:0] grp_idx;
        logic [7:0] sel_byte;
        logic [2:0] bit_lz;
        logic [2:0] c4 [0:7];
        logic [3:0] c8 [0:3];
        logic [4:0] c16 [0:1];

        grp_nz[3] = |clz_in[31:24];
        grp_nz[2] = |clz_in[23:16];
        grp_nz[1] = |clz_in[15:8];
        grp_nz[0] = |clz_in[7:0];

        if (grp_nz == 4'd0) begin
            grp_idx     = 2'd0;
            sel_byte    = 8'd0;
            bit_lz      = 3'd0;
            clz_ctz_cnt = 6'd32;
        end
        else begin
            if (grp_nz[3]) begin
                grp_idx  = 2'd0;
                sel_byte = clz_in[31:24];
            end
            else if (grp_nz[2]) begin
                grp_idx  = 2'd1;
                sel_byte = clz_in[23:16];
            end
            else if (grp_nz[1]) begin
                grp_idx  = 2'd2;
                sel_byte = clz_in[15:8];
            end
            else begin
                grp_idx  = 2'd3;
                sel_byte = clz_in[7:0];
            end

            if (sel_byte[7])      bit_lz = 3'd0;
            else if (sel_byte[6]) bit_lz = 3'd1;
            else if (sel_byte[5]) bit_lz = 3'd2;
            else if (sel_byte[4]) bit_lz = 3'd3;
            else if (sel_byte[3]) bit_lz = 3'd4;
            else if (sel_byte[2]) bit_lz = 3'd5;
            else if (sel_byte[1]) bit_lz = 3'd6;
            else                  bit_lz = 3'd7;

            clz_ctz_cnt = {1'b0, grp_idx, bit_lz};
        end

        for (int i = 0; i < 8; i++) begin
            c4[i] = {2'b0, a[4*i]} + {2'b0, a[4*i + 1]} + {2'b0, a[4*i + 2]} + {2'b0, a[4*i + 3]};
        end
        for (int i = 0; i < 4; i++) begin
            c8[i] = {1'b0, c4[2*i]} + {1'b0, c4[2*i + 1]};
        end
        c16[0]   = {1'b0, c8[0]} + {1'b0, c8[1]};
        c16[1]   = {1'b0, c8[2]} + {1'b0, c8[3]};
        cpop_cnt = {1'b0, c16[0]} + {1'b0, c16[1]};
    end

    // ORC.B, REV8, BREV8, ZIP, UNZIP
    logic [31:0] orc_b_res;
    logic [31:0] rev8_res;
    logic [31:0] brev8_res;
    logic [31:0] zip_res;
    logic [31:0] unzip_res;

    always_comb begin
        for (int bidx = 0; bidx < 4; bidx++) begin
            orc_b_res[8*bidx +: 8] = {8{|a[8*bidx +: 8]}};
            rev8_res[8*bidx +: 8] = a[8*(3 - bidx) +: 8];
            for (int bit_i = 0; bit_i < 8; bit_i++) begin
                brev8_res[8*bidx + bit_i] = a[8*bidx + (7 - bit_i)];
            end
        end
        for (int i = 0; i < 16; i++) begin
            zip_res[2*i]     = a[i];
            zip_res[2*i + 1] = a[i + 16];
            unzip_res[i]      = a[2*i];
            unzip_res[i + 16] = a[2*i + 1];
        end
    end

    // Carry-less multiply (Zbc: CLMUL, CLMULH, CLMULR)
    logic [63:0] clmul_prod;

    generate
        if (WITH_CLMUL) begin : gen_clmul
            always_comb begin
                clmul_prod = 64'd0;
                for (int i = 0; i < 32; i++) begin
                    if (b[i]) begin
                        clmul_prod = clmul_prod ^ ({32'd0, a} << i);
                    end
                end
            end
        end
        else begin : gen_no_clmul
            assign clmul_prod = 64'd0;
        end
    endgenerate

    // Single-bit mask for Zbs
    logic [31:0] bit_mask;
    assign bit_mask = 32'd1 << shamt;

    // Single-LUT final result mux: fast_res supplies a for MIN/MAX/U and 0 for SLT/U,
    // leaving 1 LUT5/LUT6 after sum, fast_res, pick_b, and slt_one.
    logic [31:0] fast_res;
    logic        res_is_sum;
    logic        res_is_minmax;
    logic        res_is_slt;
    logic        cmp_is_signed;
    logic        cmp_invert;
    logic        cmp_sign_diff;
    logic        cmp_lt;
    (* max_fanout = 8 *) logic pick_b;
    logic        slt_one;

    assign res_is_sum    = (alu_op == ALU_ADD) || (alu_op == ALU_SUB) ||
                           (alu_op == ALU_SH1ADD) || (alu_op == ALU_SH2ADD) || (alu_op == ALU_SH3ADD);
    assign res_is_minmax = (alu_op == ALU_MAX) || (alu_op == ALU_MAXU) ||
                           (alu_op == ALU_MIN) || (alu_op == ALU_MINU);
    assign res_is_slt    = (alu_op == ALU_SLT) || (alu_op == ALU_SLTU);
    assign cmp_is_signed = (alu_op == ALU_SLT) || (alu_op == ALU_MIN) || (alu_op == ALU_MAX);
    assign cmp_invert    = (alu_op == ALU_MIN) || (alu_op == ALU_MINU);
    assign cmp_sign_diff = a[31] ^ b[31];
    assign cmp_lt        = (cmp_is_signed && cmp_sign_diff) ? a[31] : ~cmp_sub[32];
    assign pick_b        = res_is_minmax && (cmp_lt ^ cmp_invert);
    assign slt_one       = res_is_slt && cmp_lt;

    always_comb begin
        case (alu_op)
            ALU_LUI:       fast_res = b;
            ALU_MIN, ALU_MAX, ALU_MINU, ALU_MAXU: fast_res = a;
            ALU_SLL, ALU_SRL, ALU_SRA, ALU_ROL, ALU_ROR: fast_res = shift_res;
            ALU_XOR:       fast_res = a ^ b;
            ALU_OR:        fast_res = a | b;
            ALU_AND:       fast_res = a & b;
            ALU_ANDN:      fast_res = a & ~b;
            ALU_ORN:       fast_res = a | ~b;
            ALU_XNOR:      fast_res = ~(a ^ b);
            ALU_CLZ, ALU_CTZ: fast_res = {26'd0, clz_ctz_cnt};
            ALU_CPOP:      fast_res = {26'd0, cpop_cnt};
            ALU_SEXT_B:    fast_res = {{24{a[7]}}, a[7:0]};
            ALU_SEXT_H:    fast_res = {{16{a[15]}}, a[15:0]};
            ALU_ZEXT_H:    fast_res = {16'd0, a[15:0]};
            ALU_ORC_B:     fast_res = orc_b_res;
            ALU_REV8:      fast_res = rev8_res;
            ALU_BCLR:      fast_res = a & ~bit_mask;
            ALU_BEXT:      fast_res = {31'd0, sh_out[0]};
            ALU_BINV:      fast_res = a ^ bit_mask;
            ALU_BSET:      fast_res = a | bit_mask;
            ALU_CLMUL:     fast_res = clmul_prod[31:0];
            ALU_CLMULH:    fast_res = clmul_prod[63:32];
            ALU_CLMULR:    fast_res = clmul_prod[62:31];
            ALU_PACK:      fast_res = {b[15:0], a[15:0]};
            ALU_PACKH:     fast_res = {16'd0, b[7:0], a[7:0]};
            ALU_BREV8:     fast_res = brev8_res;
            ALU_ZIP:       fast_res = zip_res;
            ALU_UNZIP:     fast_res = unzip_res;
            ALU_CZERO_EQZ: fast_res = (b == 32'd0) ? 32'd0 : a;
            ALU_CZERO_NEZ: fast_res = (b != 32'd0) ? 32'd0 : a;
            default:       fast_res = 32'd0;
        endcase
    end

    assign result[31:1] = res_is_sum ? sum[31:1] : (pick_b ? b[31:1] : fast_res[31:1]);
    assign result[0]    = res_is_sum ? sum[0]    : (pick_b ? b[0]    : (fast_res[0] | slt_one));

    // Branch resolution reuses cmp_lt_s / cmp_lt_u from the direct subtractor
    generate
        if (WITH_BRANCH) begin : gen_branch
            always_comb begin
                case (br_op)
                    BR_BEQ: begin
                        branch_taken = eq;
                    end

                    BR_BNE: begin
                        branch_taken = !eq;
                    end

                    BR_BLT: begin
                        branch_taken = cmp_lt_s;
                    end

                    BR_BGE: begin
                        branch_taken = !cmp_lt_s;
                    end

                    BR_BLTU: begin
                        branch_taken = cmp_lt_u;
                    end

                    BR_BGEU: begin
                        branch_taken = !cmp_lt_u;
                    end

                    BR_JAL, BR_JALR: begin
                        branch_taken = 1'b1;
                    end

                    default: begin
                        branch_taken = 1'b0;
                    end
                endcase
            end
        end
        else begin : gen_no_branch
            assign branch_taken = 1'b0;
        end
    endgenerate
endmodule
