`ifndef APEX_ALU_SV
`define APEX_ALU_SV
`include "core_uarch_pkg.vh"

// Single-cycle ALU covering RV32I + Zba + Zbb + Zbs + Zicond.
module apex_alu (
    input  core_uarch_pkg::apex_alu_op_t op,
    input  logic [31:0]                  a,
    input  logic [31:0]                  b,
    output logic [31:0]                  result
);
    import core_uarch_pkg::*;

    logic [4:0]  shamt;
    logic [31:0] one_hot;
    logic        lt_s;
    logic        lt_u;
    logic [31:0] rol_res;
    logic [31:0] ror_res;
    logic [31:0] orcb_res;

    assign shamt   = b[4:0];
    assign one_hot = 32'd1 << shamt;
    assign lt_s    = $signed(a) < $signed(b);
    assign lt_u    = a < b;
    assign rol_res = (shamt == 5'd0) ? a : ((a << shamt) | (a >> (6'd32 - {1'b0, shamt})));
    assign ror_res = (shamt == 5'd0) ? a : ((a >> shamt) | (a << (6'd32 - {1'b0, shamt})));

    always_comb begin
        for (int i = 0; i < 4; i++) begin
            orcb_res[8*i +: 8] = (|a[8*i +: 8]) ? 8'hFF : 8'h00;
        end
    end

    always_comb begin
        case (op)
            ALU_ADD:      result = a + b;
            ALU_SUB:      result = a - b;
            ALU_SLL:      result = a << shamt;
            ALU_SRL:      result = a >> shamt;
            ALU_SRA:      result = $signed(a) >>> shamt;
            ALU_SLT:      result = {31'd0, lt_s};
            ALU_SLTU:     result = {31'd0, lt_u};
            ALU_XOR:      result = a ^ b;
            ALU_OR:       result = a | b;
            ALU_AND:      result = a & b;
            ALU_PASS_B:   result = b;

            ALU_SH1ADD:   result = (a << 1) + b;
            ALU_SH2ADD:   result = (a << 2) + b;
            ALU_SH3ADD:   result = (a << 3) + b;

            ALU_ANDN:     result = a & ~b;
            ALU_ORN:      result = a | ~b;
            ALU_XNOR:     result = ~(a ^ b);
            ALU_MIN:      result = lt_s ? a : b;
            ALU_MINU:     result = lt_u ? a : b;
            ALU_MAX:      result = lt_s ? b : a;
            ALU_MAXU:     result = lt_u ? b : a;
            ALU_ROL:      result = rol_res;
            ALU_ROR:      result = ror_res;
            ALU_SEXTB:    result = {{24{a[7]}}, a[7:0]};
            ALU_SEXTH:    result = {{16{a[15]}}, a[15:0]};
            ALU_ZEXTH:    result = {16'd0, a[15:0]};
            ALU_CLZ:      result = {26'd0, clz32(a)};
            ALU_CTZ:      result = {26'd0, ctz32(a)};
            ALU_CPOP:     result = {26'd0, cpop32(a)};
            ALU_ORCB:     result = orcb_res;
            ALU_REV8:     result = {a[7:0], a[15:8], a[23:16], a[31:24]};

            ALU_BSET:     result = a | one_hot;
            ALU_BCLR:     result = a & ~one_hot;
            ALU_BINV:     result = a ^ one_hot;
            ALU_BEXT:     result = {31'd0, a[shamt]};

            ALU_CZERO_EQ: result = (b == 32'd0) ? 32'd0 : a;
            ALU_CZERO_NE: result = (b != 32'd0) ? 32'd0 : a;

            default:      result = 32'd0;
        endcase
    end
endmodule
`endif
