`ifndef NOVA_BITMANIP
`define NOVA_BITMANIP
`include "riscv_pkg.vh"
`include "core_uarch_pkg.vh"

// Combinational single-cycle Zba, Zbb, Zbc, Zbs and Zicond unit.
module bitmanip (
    input  core_uarch_pkg::bm_op_t op,
    input  riscv_pkg::word_t       a,
    input  riscv_pkg::word_t       b,
    output riscv_pkg::word_t       out
);
    import riscv_pkg::*;
    import core_uarch_pkg::*;

    logic [4:0] shamt;
    word_t bit_mask;
    word_t clmul_lo;
    word_t clmul_rev;
    logic [5:0] clz_cnt;
    logic [5:0] ctz_cnt;
    logic [5:0] pop_cnt;

    assign shamt = b[4:0];
    assign bit_mask = 32'd1 << shamt;

    // Count leading zeros.
    always_comb begin
        clz_cnt = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (a[i]) begin
                clz_cnt = 6'(31 - i);
            end
        end
    end

    // Count trailing zeros.
    always_comb begin
        ctz_cnt = 6'd32;
        for (int i = 31; i >= 0; i--) begin
            if (a[i]) begin
                ctz_cnt = 6'(i);
            end
        end
    end

    // Population count.
    always_comb begin
        pop_cnt = 6'd0;
        for (int i = 0; i < 32; i++) begin
            pop_cnt = pop_cnt + 6'(a[i]);
        end
    end

    // Carry-less multiply (Zbc). Only built when ZBC_EXTENSION is enabled.
    generate
        if (ZBC_EXTENSION) begin : gen_zbc
            always_comb begin
                clmul_lo = 32'd0;
                clmul_rev = 32'd0;
                for (int i = 0; i < 32; i++) begin
                    if (b[i]) begin
                        clmul_lo = clmul_lo ^ (a << i);
                        clmul_rev = clmul_rev ^ (a >> (31 - i));
                    end
                end
            end
        end
        else begin : gen_no_zbc
            assign clmul_lo = 32'd0;
            assign clmul_rev = 32'd0;
        end
    endgenerate

    always_comb begin
        case (op)
            // Zba
            BM_SH1ADD: out = (a << 1) + b;
            BM_SH2ADD: out = (a << 2) + b;
            BM_SH3ADD: out = (a << 3) + b;

            // Zbb logical
            BM_ANDN: out = a & ~b;
            BM_ORN:  out = a | ~b;
            BM_XNOR: out = ~(a ^ b);

            // Zbb count/extend/byte
            BM_CLZ:    out = {26'b0, clz_cnt};
            BM_CTZ:    out = {26'b0, ctz_cnt};
            BM_CPOP:   out = {26'b0, pop_cnt};
            BM_MAX:    out = ($signed(a) < $signed(b)) ? b : a;
            BM_MAXU:   out = (a < b) ? b : a;
            BM_MIN:    out = ($signed(a) < $signed(b)) ? a : b;
            BM_MINU:   out = (a < b) ? a : b;
            BM_SEXTB:  out = {{24{a[7]}}, a[7:0]};
            BM_SEXTH:  out = {{16{a[15]}}, a[15:0]};
            BM_ZEXTH:  out = {16'b0, a[15:0]};
            BM_ORCB:   out = {{8{|a[31:24]}}, {8{|a[23:16]}}, {8{|a[15:8]}}, {8{|a[7:0]}}};
            BM_REV8:   out = {a[7:0], a[15:8], a[23:16], a[31:24]};

            // Zbb rotate (32-bit barrel rotate handles shamt==0 cleanly via masking)
            BM_ROL: out = (a << shamt) | (a >> (5'd0 - shamt));
            BM_ROR: out = (a >> shamt) | (a << (5'd0 - shamt));

            // Zbs
            BM_BCLR: out = a & ~bit_mask;
            BM_BEXT: out = {31'b0, a[shamt]};
            BM_BINV: out = a ^ bit_mask;
            BM_BSET: out = a | bit_mask;

            // Zbc
            BM_CLMUL:  out = clmul_lo;
            BM_CLMULH: out = clmul_rev >> 1;
            BM_CLMULR: out = clmul_rev;

            // Zicond
            BM_CZERO_EQZ: out = (b == 32'd0) ? 32'd0 : a;
            BM_CZERO_NEZ: out = (b != 32'd0) ? 32'd0 : a;

            default: out = 32'd0;
        endcase
    end
endmodule
`endif
