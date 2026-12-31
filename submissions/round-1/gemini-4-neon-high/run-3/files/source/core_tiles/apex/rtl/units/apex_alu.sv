`ifndef APEX_ALU_SV
`define APEX_ALU_SV
`include "core_uarch_pkg.vh"

// Single-cycle combinational ALU implementing RV32I + Zba + Zbb + Zbs + Zicond.
// Carry-less multiply (Zbc) executes in the 2-cycle apex_mul unit.
module apex_alu (
    input  core_uarch_pkg::alu_op_t op,
    input  logic [31:0]             a,
    input  logic [31:0]             b,
    output logic [31:0]             result
);
    import core_uarch_pkg::*;

    logic [4:0]  shamt;
    logic [31:0] bit_mask;
    logic        lt_signed;
    logic        lt_unsigned;
    logic [5:0]  clz_val;
    logic [5:0]  ctz_val;
    logic [5:0]  cpop_val;
    logic [31:0] orcb_val;
    logic [31:0] rev8_val;

    assign shamt       = b[4:0];
    assign bit_mask    = 32'd1 << shamt;
    assign lt_signed   = ($signed(a) < $signed(b));
    assign lt_unsigned = (a < b);

    // Balanced tree CLZ, CTZ, CPOP (3 LUT levels instead of 32-step serial loops).
    always_comb begin
        logic [7:0] clz_nz, ctz_nz;
        logic [1:0] clz_sub [8], ctz_sub [8];
        logic [2:0] clz_hi, ctz_hi;
        logic [2:0] pop4 [8];
        logic [3:0] pop8 [4];
        logic [4:0] pop16 [2];

        for (int n = 0; n < 8; n++) begin
            logic [3:0] nib_h, nib_l;
            nib_h = a[31 - n*4 -: 4];
            clz_nz[n] = |nib_h;
            clz_sub[n] = nib_h[3] ? 2'd0 : (nib_h[2] ? 2'd1 : (nib_h[1] ? 2'd2 : 2'd3));

            nib_l = a[n*4 +: 4];
            ctz_nz[n] = |nib_l;
            ctz_sub[n] = nib_l[0] ? 2'd0 : (nib_l[1] ? 2'd1 : (nib_l[2] ? 2'd2 : 2'd3));

            pop4[n] = {2'b0, nib_l[0]} + {2'b0, nib_l[1]} + {2'b0, nib_l[2]} + {2'b0, nib_l[3]};
        end

        clz_hi = clz_nz[0] ? 3'd0 : (clz_nz[1] ? 3'd1 : (clz_nz[2] ? 3'd2 : (clz_nz[3] ? 3'd3 :
                 (clz_nz[4] ? 3'd4 : (clz_nz[5] ? 3'd5 : (clz_nz[6] ? 3'd6 : 3'd7))))));
        clz_val = (|clz_nz) ? {1'b0, clz_hi, clz_sub[clz_hi]} : 6'd32;

        ctz_hi = ctz_nz[0] ? 3'd0 : (ctz_nz[1] ? 3'd1 : (ctz_nz[2] ? 3'd2 : (ctz_nz[3] ? 3'd3 :
                 (ctz_nz[4] ? 3'd4 : (ctz_nz[5] ? 3'd5 : (ctz_nz[6] ? 3'd6 : 3'd7))))));
        ctz_val = (|ctz_nz) ? {1'b0, ctz_hi, ctz_sub[ctz_hi]} : 6'd32;

        for (int k = 0; k < 4; k++) begin
            pop8[k] = {1'b0, pop4[2*k]} + {1'b0, pop4[2*k + 1]};
        end
        pop16[0] = {1'b0, pop8[0]} + {1'b0, pop8[1]};
        pop16[1] = {1'b0, pop8[2]} + {1'b0, pop8[3]};
        cpop_val = {1'b0, pop16[0]} + {1'b0, pop16[1]};
    end

    // ORC.B and REV8.
    assign orcb_val = {{8{|a[31:24]}}, {8{|a[23:16]}}, {8{|a[15:8]}}, {8{|a[7:0]}}};
    assign rev8_val = {a[7:0], a[15:8], a[23:16], a[31:24]};

    always_comb begin
        result = 32'd0;
        case (op)
            ALU_ADD: begin
                result = a + b;
            end
            ALU_SUB: begin
                result = a - b;
            end
            ALU_SLL: begin
                result = a << shamt;
            end
            ALU_SLT: begin
                result = {31'd0, lt_signed};
            end
            ALU_SLTU: begin
                result = {31'd0, lt_unsigned};
            end
            ALU_XOR: begin
                result = a ^ b;
            end
            ALU_SRL: begin
                result = a >> shamt;
            end
            ALU_SRA: begin
                result = $unsigned($signed(a) >>> shamt);
            end
            ALU_OR: begin
                result = a | b;
            end
            ALU_AND: begin
                result = a & b;
            end
            ALU_LUI: begin
                result = b;
            end

            // Zba
            ALU_SH1ADD: begin
                result = {a[30:0], 1'b0} + b;
            end
            ALU_SH2ADD: begin
                result = {a[29:0], 2'b00} + b;
            end
            ALU_SH3ADD: begin
                result = {a[28:0], 3'b000} + b;
            end

            // Zbb
            ALU_ANDN: begin
                result = a & ~b;
            end
            ALU_ORN: begin
                result = a | ~b;
            end
            ALU_XNOR: begin
                result = ~(a ^ b);
            end
            ALU_CLZ: begin
                result = {26'd0, clz_val};
            end
            ALU_CTZ: begin
                result = {26'd0, ctz_val};
            end
            ALU_CPOP: begin
                result = {26'd0, cpop_val};
            end
            ALU_MAX: begin
                result = lt_signed ? b : a;
            end
            ALU_MAXU: begin
                result = lt_unsigned ? b : a;
            end
            ALU_MIN: begin
                result = lt_signed ? a : b;
            end
            ALU_MINU: begin
                result = lt_unsigned ? a : b;
            end
            ALU_SEXTB: begin
                result = {{24{a[7]}}, a[7:0]};
            end
            ALU_SEXTH: begin
                result = {{16{a[15]}}, a[15:0]};
            end
            ALU_ZEXTH: begin
                result = {16'd0, a[15:0]};
            end
            ALU_ROL: begin
                result = (shamt == 5'd0) ? a : ((a << shamt) | (a >> (6'd32 - {1'b0, shamt})));
            end
            ALU_ROR: begin
                result = (shamt == 5'd0) ? a : ((a >> shamt) | (a << (6'd32 - {1'b0, shamt})));
            end
            ALU_ORCB: begin
                result = orcb_val;
            end
            ALU_REV8: begin
                result = rev8_val;
            end

            // Zbs
            ALU_BCLR: begin
                result = a & ~bit_mask;
            end
            ALU_BEXT: begin
                result = {31'd0, a[shamt]};
            end
            ALU_BINV: begin
                result = a ^ bit_mask;
            end
            ALU_BSET: begin
                result = a | bit_mask;
            end

            // Zicond
            ALU_CZERO_EQZ: begin
                result = (b == 32'd0) ? 32'd0 : a;
            end
            ALU_CZERO_NEZ: begin
                result = (b != 32'd0) ? 32'd0 : a;
            end

            default: begin
                result = 32'd0;
            end
        endcase
    end
endmodule
`endif
