`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Combinational RV32I + Zba + Zbb + Zbs + Zicond integer ALU.
// Computes result in one cycle using a shared adder, shared comparator,
// shared funnel shifter, and balanced binary-tree CLZ/CTZ/CPOP for high
// Artix-7 Fmax.
module vortex_alu (
    input  core_uarch_pkg::alu_op_t op,
    input  riscv_pkg::word_t        a,
    input  riscv_pkg::word_t        b,
    output riscv_pkg::word_t        y
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    // Shifted A for Zba address generation.
    word_t add_a;
    word_t add_b;
    logic  sub_en;
    word_t add_res;

    always_comb begin
        sub_en = (op == ALU_SUB);
        case (op)
            ALU_SH1ADD: begin
                add_a = {a[30:0], 1'b0};
                add_b = b;
            end

            ALU_SH2ADD: begin
                add_a = {a[29:0], 2'b00};
                add_b = b;
            end

            ALU_SH3ADD: begin
                add_a = {a[28:0], 3'b000};
                add_b = b;
            end

            default: begin
                add_a = a;
                add_b = b;
            end
        endcase
        add_res = sub_en ? (add_a - add_b) : (add_a + add_b);
    end

    // Shared signed / unsigned less-than comparator for SLT/SLTU/MIN/MAX.
    logic cmp_signed;
    logic a_lt_b;
    assign cmp_signed = op inside {ALU_SLT, ALU_MIN, ALU_MAX};
    assign a_lt_b = ($signed({cmp_signed & a[31], a}) < $signed({cmp_signed & b[31], b}));

    // Parallel direct shifters (no pre-mux or post-reversal on SLL/SRL/SRA/ROR/BEXT)
    // to minimize E1 ALU LUT depth and routing fanout.
    logic [4:0]  shamt;
    word_t       a_rev;
    word_t       sll_res;
    word_t       srl_hi;
    logic [63:0] srl_raw;
    logic [63:0] rol_raw;
    word_t       rol_res;

    assign shamt   = b[4:0];
    assign sll_res = a << shamt;

    always_comb begin
        for (int i = 0; i < 32; i++) begin
            a_rev[i] = a[31 - i];
        end
    end

    always_comb begin
        if (op == ALU_ROR) begin
            srl_hi = a;
        end
        else if (op == ALU_SRA) begin
            srl_hi = {32{a[31]}};
        end
        else begin
            srl_hi = 32'b0;
        end
        srl_raw = {srl_hi, a} >> shamt;
        rol_raw = {a_rev, a_rev} >> shamt;
        for (int i = 0; i < 32; i++) begin
            rol_res[i] = rol_raw[31 - i];
        end
    end

    // Single-bit mask for Zbs operations.
    word_t bit_mask;
    assign bit_mask = 32'd1 << shamt;

    // Balanced binary-tree CLZ, CTZ, and LUT6-friendly CPOP.
    function automatic logic [4:0] lzc16_u(input logic [15:0] v);
        logic [3:0] g_nz;
        logic [1:0] g_cnt [4];
        for (int g = 0; g < 4; g++) begin
            logic [3:0] nib;
            nib = v[g * 4 +: 4];
            g_nz[g] = |nib;
            if (nib[3]) begin
                g_cnt[g] = 2'd0;
            end
            else if (nib[2]) begin
                g_cnt[g] = 2'd1;
            end
            else if (nib[1]) begin
                g_cnt[g] = 2'd2;
            end
            else begin
                g_cnt[g] = 2'd3;
            end
        end
        if (g_nz[3]) begin
            return {1'b0, 2'd0, g_cnt[3]};
        end
        else if (g_nz[2]) begin
            return {1'b0, 2'd1, g_cnt[2]};
        end
        else if (g_nz[1]) begin
            return {1'b0, 2'd2, g_cnt[1]};
        end
        else if (g_nz[0]) begin
            return {1'b0, 2'd3, g_cnt[0]};
        end
        else begin
            return 5'd16;
        end
    endfunction

    function automatic logic [2:0] pop6(input logic [5:0] v);
        return {2'b0, v[0]} + {2'b0, v[1]} + {2'b0, v[2]} +
               {2'b0, v[3]} + {2'b0, v[4]} + {2'b0, v[5]};
    endfunction

    logic [5:0] clz_val;
    logic [5:0] ctz_val;
    logic [5:0] cpop_val;

    always_comb begin
        logic [4:0] clz_hi, clz_lo;
        logic [4:0] ctz_hi, ctz_lo;
        logic [2:0] p0, p1, p2, p3, p4, p5;
        logic [3:0] s01, s23, s45;

        clz_hi = lzc16_u(a[31:16]);
        clz_lo = lzc16_u(a[15:0]);
        if (!clz_hi[4]) begin
            clz_val = {2'b00, clz_hi[3:0]};
        end
        else if (!clz_lo[4]) begin
            clz_val = {2'b01, clz_lo[3:0]};
        end
        else begin
            clz_val = 6'd32;
        end

        ctz_hi = lzc16_u(a_rev[31:16]);
        ctz_lo = lzc16_u(a_rev[15:0]);
        if (!ctz_hi[4]) begin
            ctz_val = {2'b00, ctz_hi[3:0]};
        end
        else if (!ctz_lo[4]) begin
            ctz_val = {2'b01, ctz_lo[3:0]};
        end
        else begin
            ctz_val = 6'd32;
        end

        p0 = pop6(a[5:0]);
        p1 = pop6(a[11:6]);
        p2 = pop6(a[17:12]);
        p3 = pop6(a[23:18]);
        p4 = pop6(a[29:24]);
        p5 = {1'b0, {1'b0, a[30]} + {1'b0, a[31]}};
        s01 = {1'b0, p0} + {1'b0, p1};
        s23 = {1'b0, p2} + {1'b0, p3};
        s45 = {1'b0, p4} + {1'b0, p5};
        cpop_val = {2'b0, s01} + {2'b0, s23} + {2'b0, s45};
    end

    // Byte operations: ORC.B and REV8.
    word_t orc_b_val;
    word_t rev8_val;
    assign orc_b_val = {
        {8{|a[31:24]}},
        {8{|a[23:16]}},
        {8{|a[15:8]}},
        {8{|a[7:0]}}
    };
    assign rev8_val = {a[7:0], a[15:8], a[23:16], a[31:24]};

    // Bitwise logic with optional operand B inversion (ANDN, ORN, XNOR).
    word_t b_logic;
    assign b_logic = (op inside {ALU_ANDN, ALU_ORN, ALU_XNOR}) ? ~b : b;

    always_comb begin
        case (op)
            ALU_ADD, ALU_SUB, ALU_SH1ADD, ALU_SH2ADD, ALU_SH3ADD: begin
                y = add_res;
            end

            ALU_SLL: begin
                y = sll_res;
            end

            ALU_SRL, ALU_SRA, ALU_ROR: begin
                y = srl_raw[31:0];
            end

            ALU_ROL: begin
                y = rol_res;
            end

            ALU_SLT, ALU_SLTU: begin
                y = {31'b0, a_lt_b};
            end

            ALU_MIN, ALU_MINU: begin
                y = a_lt_b ? a : b;
            end

            ALU_MAX, ALU_MAXU: begin
                y = a_lt_b ? b : a;
            end

            ALU_AND, ALU_ANDN: begin
                y = a & b_logic;
            end

            ALU_OR, ALU_ORN: begin
                y = a | b_logic;
            end

            ALU_XOR, ALU_XNOR: begin
                y = a ^ b_logic;
            end

            ALU_PASS_B: begin
                y = b;
            end

            ALU_SEXT_B: begin
                y = {{24{a[7]}}, a[7:0]};
            end

            ALU_SEXT_H: begin
                y = {{16{a[15]}}, a[15:0]};
            end

            ALU_ZEXT_H: begin
                y = {16'b0, a[15:0]};
            end

            ALU_ORC_B: begin
                y = orc_b_val;
            end

            ALU_REV8: begin
                y = rev8_val;
            end

            ALU_CLZ: begin
                y = {26'b0, clz_val};
            end

            ALU_CTZ: begin
                y = {26'b0, ctz_val};
            end

            ALU_CPOP: begin
                y = {26'b0, cpop_val};
            end

            ALU_BSET: begin
                y = a | bit_mask;
            end

            ALU_BCLR: begin
                y = a & ~bit_mask;
            end

            ALU_BINV: begin
                y = a ^ bit_mask;
            end

            ALU_BEXT: begin
                y = {31'b0, srl_raw[0]};
            end

            ALU_CZERO_EQZ: begin
                y = (b == 32'b0) ? 32'b0 : a;
            end

            ALU_CZERO_NEZ: begin
                y = (b != 32'b0) ? 32'b0 : a;
            end

            default: begin
                y = 32'b0;
            end
        endcase
    end
endmodule
