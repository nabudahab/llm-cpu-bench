`include "vortex_pkg.vh"

// Single-cycle combinational ALU implementing RV32I + Zba + Zbb + Zbs + Zbkb + Zicond.
// Shares one 33-bit adder/subtractor across ADD/SUB/SH{1,2,3}ADD/SLT/MIN/MAX and
// separates fast bit-permutation and bit-count trees for high Artix-7 Fmax.
module vortex_alu (
    input  vortex_pkg::alu_op_t op,
    input  logic [31:0]         a,
    input  logic [31:0]         b,
    output logic [31:0]         result
);
    import vortex_pkg::*;

    logic [4:0]  shamt;
    logic [31:0] bit_mask;

    // Shared adder/comparator operands
    logic        is_sub_cmp;
    logic [31:0] add_a;
    logic [31:0] add_b;
    logic [32:0] add_res;
    logic        cmp_lt_s;
    logic        cmp_lt_u;

    // Unified 64->32 funnel right-shifter (replaces 5 separate SLL/SRL/SRA/ROL/ROR shifters)
    logic        shift_is_left;
    logic [4:0]  shift_r_amt;
    logic [31:0] shift_hi;
    logic [31:0] shift_lo;
    logic [63:0] shift_wide;
    logic [31:0] shift_res;

    // Bit-count results
    logic [5:0]  clz_res;
    logic [5:0]  ctz_res;
    logic [5:0]  cpop_res;

    // Bit-permutation results
    logic [31:0] orc_b_res;
    logic [31:0] rev8_res;
    logic [31:0] brev8_res;
    logic [31:0] zip_res;
    logic [31:0] unzip_res;

    assign shamt    = b[4:0];
    assign bit_mask = 32'd1 << shamt;

    // Shared add/sub/sh*add/compare path
    assign is_sub_cmp = (op == ALU_SUB) || (op == ALU_SLT) || (op == ALU_SLTU) ||
                        (op == ALU_MIN) || (op == ALU_MINU) || (op == ALU_MAX) || (op == ALU_MAXU);

    always_comb begin
        case (op)
            ALU_SH1ADD: begin add_a = {a[30:0], 1'b0};  end
            ALU_SH2ADD: begin add_a = {a[29:0], 2'b00}; end
            ALU_SH3ADD: begin add_a = {a[28:0], 3'b000}; end
            default:    begin add_a = a; end
        endcase
    end

    assign add_b   = is_sub_cmp ? ~b : b;
    assign add_res = {1'b0, add_a} + {1'b0, add_b} + {32'd0, is_sub_cmp};

    // Unsigned a < b iff borrow (carry-out == 0). Signed flips MSB comparison when signs differ.
    assign cmp_lt_u = !add_res[32];
    assign cmp_lt_s = (a[31] != b[31]) ? a[31] : add_res[31];

    // Unified 64->32 funnel right-shifter for SLL, SRL, SRA, ROL, ROR, and BEXT
    assign shift_is_left = (op == ALU_SLL) || (op == ALU_ROL);
    assign shift_r_amt   = shift_is_left ? (5'd0 - shamt) : shamt;

    always_comb begin
        case (op)
            ALU_SRA: begin
                shift_hi = {32{a[31]}};
                shift_lo = a;
            end
            ALU_ROL, ALU_ROR: begin
                shift_hi = a;
                shift_lo = a;
            end
            ALU_SLL: begin
                shift_hi = a;
                shift_lo = 32'd0;
            end
            default: begin
                // ALU_SRL and ALU_BEXT
                shift_hi = 32'd0;
                shift_lo = a;
            end
        endcase
    end

    assign shift_wide = {shift_hi, shift_lo} >> shift_r_amt;
    assign shift_res  = (shamt == 5'd0) ? a : shift_wide[31:0];

    // CLZ, CTZ, CPOP built as balanced Artix-7 LUT6 trees (3 LUT levels vs 32-step chain)
    always_comb begin : bit_counts
        logic [3:0] byte_nz;
        logic [2:0] clz_b [4];
        logic [2:0] ctz_b [4];
        logic [2:0] pop4 [8];
        logic [3:0] pop8 [4];
        logic [4:0] pop16 [2];

        for (int i = 0; i < 4; i++) begin
            logic [7:0] by;
            by         = a[8*i +: 8];
            byte_nz[i] = |by;

            if (by[7])      begin clz_b[i] = 3'd0; end
            else if (by[6]) begin clz_b[i] = 3'd1; end
            else if (by[5]) begin clz_b[i] = 3'd2; end
            else if (by[4]) begin clz_b[i] = 3'd3; end
            else if (by[3]) begin clz_b[i] = 3'd4; end
            else if (by[2]) begin clz_b[i] = 3'd5; end
            else if (by[1]) begin clz_b[i] = 3'd6; end
            else            begin clz_b[i] = 3'd7; end

            if (by[0])      begin ctz_b[i] = 3'd0; end
            else if (by[1]) begin ctz_b[i] = 3'd1; end
            else if (by[2]) begin ctz_b[i] = 3'd2; end
            else if (by[3]) begin ctz_b[i] = 3'd3; end
            else if (by[4]) begin ctz_b[i] = 3'd4; end
            else if (by[5]) begin ctz_b[i] = 3'd5; end
            else if (by[6]) begin ctz_b[i] = 3'd6; end
            else            begin ctz_b[i] = 3'd7; end
        end

        if (byte_nz[3])      begin clz_res = {3'd0, clz_b[3]}; end
        else if (byte_nz[2]) begin clz_res = {3'd1, clz_b[2]}; end
        else if (byte_nz[1]) begin clz_res = {3'd2, clz_b[1]}; end
        else if (byte_nz[0]) begin clz_res = {3'd3, clz_b[0]}; end
        else                 begin clz_res = 6'd32; end

        if (byte_nz[0])      begin ctz_res = {3'd0, ctz_b[0]}; end
        else if (byte_nz[1]) begin ctz_res = {3'd1, ctz_b[1]}; end
        else if (byte_nz[2]) begin ctz_res = {3'd2, ctz_b[2]}; end
        else if (byte_nz[3]) begin ctz_res = {3'd3, ctz_b[3]}; end
        else                 begin ctz_res = 6'd32; end

        for (int i = 0; i < 8; i++) begin
            pop4[i] = {2'd0, a[4*i]} + {2'd0, a[4*i + 1]} + {2'd0, a[4*i + 2]} + {2'd0, a[4*i + 3]};
        end
        for (int i = 0; i < 4; i++) begin
            pop8[i] = {1'b0, pop4[2*i]} + {1'b0, pop4[2*i + 1]};
        end
        pop16[0] = {1'b0, pop8[0]} + {1'b0, pop8[1]};
        pop16[1] = {1'b0, pop8[2]} + {1'b0, pop8[3]};
        cpop_res = {1'b0, pop16[0]} + {1'b0, pop16[1]};
    end

    // Byte / bit permutations
    always_comb begin : bit_perms
        for (int i = 0; i < 4; i++) begin
            orc_b_res[8*i +: 8] = {8{|a[8*i +: 8]}};
            rev8_res[8*i +: 8]  = a[8*(3 - i) +: 8];
            for (int j = 0; j < 8; j++) begin
                brev8_res[8*i + j] = a[8*i + (7 - j)];
            end
        end

        for (int i = 0; i < 16; i++) begin
            zip_res[2*i]     = a[i];
            zip_res[2*i + 1] = a[i + 16];
            unzip_res[i]     = a[2*i];
            unzip_res[i + 16] = a[2*i + 1];
        end
    end

    always_comb begin : result_mux
        case (op)
            ALU_ADD, ALU_SUB, ALU_SH1ADD, ALU_SH2ADD, ALU_SH3ADD: begin
                result = add_res[31:0];
            end

            ALU_LUI:  begin result = b; end
            ALU_SLL, ALU_SRL, ALU_SRA, ALU_ROL, ALU_ROR: begin
                result = shift_res;
            end
            ALU_SLT:  begin result = {31'd0, cmp_lt_s}; end
            ALU_SLTU: begin result = {31'd0, cmp_lt_u}; end
            ALU_XOR:  begin result = a ^ b; end
            ALU_OR:   begin result = a | b; end
            ALU_AND:  begin result = a & b; end
            ALU_ANDN: begin result = a & ~b; end
            ALU_ORN:  begin result = a | ~b; end
            ALU_XNOR: begin result = ~(a ^ b); end
            ALU_CLZ:  begin result = {26'd0, clz_res}; end
            ALU_CTZ:  begin result = {26'd0, ctz_res}; end
            ALU_CPOP: begin result = {26'd0, cpop_res}; end
            ALU_MIN:  begin result = cmp_lt_s ? a : b; end
            ALU_MAX:  begin result = cmp_lt_s ? b : a; end
            ALU_MINU: begin result = cmp_lt_u ? a : b; end
            ALU_MAXU: begin result = cmp_lt_u ? b : a; end
            ALU_SEXT_B: begin result = {{24{a[7]}}, a[7:0]}; end
            ALU_SEXT_H: begin result = {{16{a[15]}}, a[15:0]}; end
            ALU_ORC_B:  begin result = orc_b_res; end
            ALU_REV8:   begin result = rev8_res; end
            ALU_BREV8:  begin result = brev8_res; end
            ALU_ZIP:    begin result = zip_res; end
            ALU_UNZIP:  begin result = unzip_res; end
            ALU_BCLR:   begin result = a & ~bit_mask; end
            ALU_BSET:   begin result = a | bit_mask; end
            ALU_BINV:   begin result = a ^ bit_mask; end
            ALU_BEXT:   begin result = {31'd0, shift_res[0]}; end
            ALU_PACK:   begin result = {b[15:0], a[15:0]}; end
            ALU_PACKH:  begin result = {16'd0, b[7:0], a[7:0]}; end
            ALU_CZERO_EQZ: begin result = (b == 32'd0) ? 32'd0 : a; end
            ALU_CZERO_NEZ: begin result = (b != 32'd0) ? 32'd0 : a; end
            default:    begin result = 32'd0; end
        endcase
    end
endmodule
