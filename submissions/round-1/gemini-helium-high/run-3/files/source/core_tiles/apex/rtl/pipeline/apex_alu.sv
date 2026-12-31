`include "apex_pkg.vh"

// Single-cycle RV32I + Zba + Zbb + Zbs + Zicond ALU with shared adder and funnel right-shifter.
module apex_alu #(
    parameter bit ENABLE_BITCOUNT = 1'b1
) (
    input  apex_pkg::alu_op_t op,
    input  logic [31:0]       a,
    input  logic [31:0]       b,
    output logic [31:0]       y
);
    import apex_pkg::*;

    function automatic logic [31:0] bit_rev32(input logic [31:0] v);
        for (int i = 0; i < 32; i++) begin
            bit_rev32[i] = v[31 - i];
        end
    endfunction

    logic [4:0]  shamt;
    logic [31:0] add_a;
    logic [31:0] add_b;
    logic        sub_mode;
    logic [31:0] add_res;
    logic        lt_u;
    logic        lt_s;
    logic [31:0] bit_mask;
    logic [31:0] a_rev;
    logic        sh_left;
    logic        sh_rot;
    logic        sh_arith;
    logic [63:0] sh_in;
    logic [31:0] sh_out;
    logic [31:0] sh_out_rev;
    logic [5:0]  clz_val;
    logic [5:0]  ctz_val;
    logic [5:0]  cpop_val;

    assign shamt    = b[4:0];
    assign bit_mask = 32'd1 << shamt;

    // Shared adder/subtractor for ADD, SUB, and SH*ADD; keep lt_u direct so SH*ADD muxing stays off compares.
    always_comb begin
        add_a    = a;
        add_b    = b;
        sub_mode = 1'b0;
        case (op)
            ALU_SUB: begin
                sub_mode = 1'b1;
                add_b    = ~b;
            end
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
            end
        endcase
    end

    assign add_res = add_a + add_b + {31'd0, sub_mode};
    assign lt_u    = a < b;
    assign lt_s    = (a[31] != b[31]) ? a[31] : lt_u;

    // Single 64->32 funnel right-shifter for SLL, SRL, SRA, ROL, ROR, and BEXT.
    assign a_rev    = bit_rev32(a);
    assign sh_left  = (op == ALU_SLL) || (op == ALU_ROL);
    assign sh_rot   = (op == ALU_ROL) || (op == ALU_ROR);
    assign sh_arith = (op == ALU_SRA);
    always_comb begin
        logic [31:0] sh_lo;
        logic [31:0] sh_hi;
        sh_lo = sh_left ? a_rev : a;
        if (sh_rot) begin
            sh_hi = sh_lo;
        end
        else if (sh_arith) begin
            sh_hi = {32{a[31]}};
        end
        else begin
            sh_hi = 32'd0;
        end
        sh_in      = {sh_hi, sh_lo} >> shamt;
        sh_out     = sh_in[31:0];
        sh_out_rev = bit_rev32(sh_out);
    end

    // Count leading zeros, trailing zeros, popcount (optional for slot-1 ALU).
    generate
        if (ENABLE_BITCOUNT) begin : gen_bitcount
            always_comb begin
                clz_val = 6'd32;
                for (int i = 0; i < 32; i++) begin
                    if (a[i]) begin
                        clz_val = 6'(31 - i);
                    end
                end
                ctz_val = 6'd32;
                for (int i = 31; i >= 0; i--) begin
                    if (a[i]) begin
                        ctz_val = 6'(i);
                    end
                end
                cpop_val = 6'd0;
                for (int i = 0; i < 32; i++) begin
                    cpop_val = cpop_val + {5'd0, a[i]};
                end
            end
        end
        else begin : gen_no_bitcount
            assign clz_val  = 6'd0;
            assign ctz_val  = 6'd0;
            assign cpop_val = 6'd0;
        end
    endgenerate

    always_comb begin
        y = '0;
        case (op)
            ALU_ADD, ALU_SUB, ALU_SH1ADD, ALU_SH2ADD, ALU_SH3ADD: begin
                y = add_res;
            end
            ALU_SLL, ALU_ROL: begin
                y = sh_out_rev;
            end
            ALU_SRL, ALU_SRA, ALU_ROR: begin
                y = sh_out;
            end
            ALU_SLT: begin
                y = {31'd0, lt_s};
            end
            ALU_SLTU: begin
                y = {31'd0, lt_u};
            end
            ALU_XOR: begin
                y = a ^ b;
            end
            ALU_OR: begin
                y = a | b;
            end
            ALU_AND: begin
                y = a & b;
            end
            ALU_ANDN: begin
                y = a & ~b;
            end
            ALU_ORN: begin
                y = a | ~b;
            end
            ALU_XNOR: begin
                y = ~(a ^ b);
            end
            ALU_CLZ: begin
                y = {26'd0, clz_val};
            end
            ALU_CTZ: begin
                y = {26'd0, ctz_val};
            end
            ALU_CPOP: begin
                y = {26'd0, cpop_val};
            end
            ALU_MAX: begin
                y = lt_s ? b : a;
            end
            ALU_MAXU: begin
                y = lt_u ? b : a;
            end
            ALU_MIN: begin
                y = lt_s ? a : b;
            end
            ALU_MINU: begin
                y = lt_u ? a : b;
            end
            ALU_SEXT_B: begin
                y = {{24{a[7]}}, a[7:0]};
            end
            ALU_SEXT_H: begin
                y = {{16{a[15]}}, a[15:0]};
            end
            ALU_ZEXT_H: begin
                y = {16'd0, a[15:0]};
            end
            ALU_ORC_B: begin
                y = {
                    {8{|a[31:24]}},
                    {8{|a[23:16]}},
                    {8{|a[15:8]}},
                    {8{|a[7:0]}}
                };
            end
            ALU_REV8: begin
                y = {a[7:0], a[15:8], a[23:16], a[31:24]};
            end
            ALU_BCLR: begin
                y = a & ~bit_mask;
            end
            ALU_BEXT: begin
                y = {31'd0, sh_out[0]};
            end
            ALU_BINV: begin
                y = a ^ bit_mask;
            end
            ALU_BSET: begin
                y = a | bit_mask;
            end
            ALU_CZERO_EQZ: begin
                y = (b == 32'd0) ? 32'd0 : a;
            end
            ALU_CZERO_NEZ: begin
                y = (b != 32'd0) ? 32'd0 : a;
            end
            ALU_PASS_B: begin
                y = b;
            end
            default: begin
                y = '0;
            end
        endcase
    end
endmodule
