`ifndef PHOENIX_ALU_SV
`define PHOENIX_ALU_SV
`include "phoenix_pkg.vh"

// Single-cycle RV32I + B (Zba, Zbb, Zbs) + Zicond integer ALU.
// Shares one 32-bit adder/subtractor across ADD/SUB/SLT/MIN/MAX/SHnADD and
// one bit-reversal 3-stage radix-4 right-shifter across SLL/SRL/SRA/ROL/ROR.
module phoenix_alu (
    input  phoenix_pkg::alu_op_t op,
    input  logic [31:0]          a,
    input  logic [31:0]          b,
    input  logic [31:0]          pc,
    output logic [31:0]          result
);
    import phoenix_pkg::*;

    // Direct bit-decoded adder/subtractor using phoenix_pkg::alu_op_t encoding.
    logic [5:0]  op_bits;
    logic        is_sub;
    logic        use_special_a;
    logic [31:0] special_a;
    logic [31:0] add_a;
    logic [31:0] add_b;
    logic [32:0] add_ext;
    logic [31:0] add_res;
    logic        lt_sel;
    logic        pick_a;

    assign op_bits       = op;
    assign is_sub        = op_bits[3];
    assign use_special_a = !op_bits[3] && op_bits[2];

    always_comb begin
        case (op_bits[1:0])
            2'b00:   special_a = pc;
            2'b01:   special_a = {a[30:0], 1'b0};
            2'b10:   special_a = {a[29:0], 2'b00};
            default: special_a = {a[28:0], 3'b000};
        endcase
        add_a = use_special_a ? special_a : a;
        add_b = is_sub ? ~b : b;
    end

    assign add_ext = {1'b0, add_a} + {1'b0, add_b} + {32'b0, is_sub};
    assign add_res = add_ext[31:0];
    // Single LUT6 directly from CARRY4 outputs: for SLT/SLTU op_bits[1]=0 so
    // pick_a == lt_sel; for MIN/MAX/MINU/MAXU pick_a selects a vs b.
    assign lt_sel  = op_bits[0] ? ((a[31] != b[31]) ? a[31] : add_res[31]) : !add_ext[32];
    assign pick_a  = op_bits[1] ^ lt_sel;

    // Unified 3-stage radix-4 right-shifter with wire bit-reversal for SLL/ROL.
    // Avoids 5'd0 - shamt subtraction and shamt==0 special cases; shamt reaches
    // shift_res in 3 LUT6 levels.
    logic [4:0]  shamt;
    logic        sh_left;
    logic        sh_rot;
    logic        sh_sra;
    logic [31:0] sh_a;
    logic [30:0] sh_hi;
    logic [62:0] sh_in;
    logic [59:0] sh_s1;
    logic [47:0] sh_s2;
    logic [31:0] shift_res;

    assign shamt   = b[4:0];
    assign sh_left = op_bits[2];
    assign sh_rot  = op_bits[1];
    assign sh_sra  = op_bits[0];

    always_comb begin
        for (int i = 0; i < 32; i++) begin
            sh_a[i] = sh_left ? a[31 - i] : a[i];
        end
        for (int i = 0; i < 31; i++) begin
            sh_hi[i] = sh_rot ? sh_a[i] : (sh_sra ? a[31] : 1'b0);
        end
        sh_in = {sh_hi, sh_a};

        for (int k = 0; k < 60; k++) begin
            case (shamt[1:0])
                2'd0:    sh_s1[k] = sh_in[k];
                2'd1:    sh_s1[k] = sh_in[k + 1];
                2'd2:    sh_s1[k] = sh_in[k + 2];
                default: sh_s1[k] = sh_in[k + 3];
            endcase
        end

        for (int k = 0; k < 48; k++) begin
            case (shamt[3:2])
                2'd0:    sh_s2[k] = sh_s1[k];
                2'd1:    sh_s2[k] = sh_s1[k + 4];
                2'd2:    sh_s2[k] = sh_s1[k + 8];
                default: sh_s2[k] = sh_s1[k + 12];
            endcase
        end

        // Final stage combines shamt[4] and sh_left bit-reversal into 1 LUT6/bit.
        for (int i = 0; i < 32; i++) begin
            case ({sh_left, shamt[4]})
                2'b00:   shift_res[i] = sh_s2[i];
                2'b01:   shift_res[i] = sh_s2[i + 16];
                2'b10:   shift_res[i] = sh_s2[31 - i];
                default: shift_res[i] = sh_s2[47 - i];
            endcase
        end
    end

    // Single-bit mask for Zbs BSET/BCLR/BINV/BEXT (1 LUT5 per bit).
    logic [31:0] bit_mask;
    always_comb begin
        for (int i = 0; i < 32; i++) begin
            bit_mask[i] = (shamt == 5'(i));
        end
    end

    // CLZ, CTZ, CPOP (Zbb) using 3-LUT nibble-parallel encoders.
    logic [5:0] clz_val;
    logic [5:0] ctz_val;
    logic [5:0] cpop_val;

    function automatic logic [2:0] pop6(input logic [5:0] v);
        return {2'b0, v[0]} + {2'b0, v[1]} + {2'b0, v[2]} + {2'b0, v[3]} + {2'b0, v[4]} + {2'b0, v[5]};
    endfunction

    function automatic logic [1:0] clz4(input logic [3:0] n);
        if (n[3])      return 2'd0;
        else if (n[2]) return 2'd1;
        else if (n[1]) return 2'd2;
        else           return 2'd3;
    endfunction

    function automatic logic [1:0] ctz4(input logic [3:0] n);
        if (n[0])      return 2'd0;
        else if (n[1]) return 2'd1;
        else if (n[2]) return 2'd2;
        else           return 2'd3;
    endfunction

    always_comb begin
        logic [7:0] nib_nz;
        logic [1:0] nib_lz [0:7];
        logic [1:0] nib_tz [0:7];
        logic [2:0] p0, p1, p2, p3, p4;
        logic [1:0] p5;
        logic [3:0] s0, s1, s2;

        for (int n = 0; n < 8; n++) begin
            nib_nz[n] = |a[4*n +: 4];
            nib_lz[n] = clz4(a[4*n +: 4]);
            nib_tz[n] = ctz4(a[4*n +: 4]);
        end

        if (nib_nz[7])      clz_val = {1'b0, 3'd0, nib_lz[7]};
        else if (nib_nz[6]) clz_val = {1'b0, 3'd1, nib_lz[6]};
        else if (nib_nz[5]) clz_val = {1'b0, 3'd2, nib_lz[5]};
        else if (nib_nz[4]) clz_val = {1'b0, 3'd3, nib_lz[4]};
        else if (nib_nz[3]) clz_val = {1'b0, 3'd4, nib_lz[3]};
        else if (nib_nz[2]) clz_val = {1'b0, 3'd5, nib_lz[2]};
        else if (nib_nz[1]) clz_val = {1'b0, 3'd6, nib_lz[1]};
        else if (nib_nz[0]) clz_val = {1'b0, 3'd7, nib_lz[0]};
        else                clz_val = 6'd32;

        if (nib_nz[0])      ctz_val = {1'b0, 3'd0, nib_tz[0]};
        else if (nib_nz[1]) ctz_val = {1'b0, 3'd1, nib_tz[1]};
        else if (nib_nz[2]) ctz_val = {1'b0, 3'd2, nib_tz[2]};
        else if (nib_nz[3]) ctz_val = {1'b0, 3'd3, nib_tz[3]};
        else if (nib_nz[4]) ctz_val = {1'b0, 3'd4, nib_tz[4]};
        else if (nib_nz[5]) ctz_val = {1'b0, 3'd5, nib_tz[5]};
        else if (nib_nz[6]) ctz_val = {1'b0, 3'd6, nib_tz[6]};
        else if (nib_nz[7]) ctz_val = {1'b0, 3'd7, nib_tz[7]};
        else                ctz_val = 6'd32;

        p0 = pop6(a[5:0]);
        p1 = pop6(a[11:6]);
        p2 = pop6(a[17:12]);
        p3 = pop6(a[23:18]);
        p4 = pop6(a[29:24]);
        p5 = {1'b0, a[30]} + {1'b0, a[31]};
        s0 = {1'b0, p0} + {1'b0, p1};
        s1 = {1'b0, p2} + {1'b0, p3};
        s2 = {1'b0, p4} + {2'b0, p5};
        cpop_val = {2'b0, s0} + {2'b0, s1} + {2'b0, s2};
    end

    // ORC.B and REV8.
    logic [31:0] orc_b_val;
    logic [31:0] rev8_val;
    assign orc_b_val = {{8{|a[31:24]}}, {8{|a[23:16]}}, {8{|a[15:8]}}, {8{|a[7:0]}}};
    assign rev8_val  = {a[7:0], a[15:8], a[23:16], a[31:24]};

    // Timing-partitioned output mux: shift_res resolves in parallel with
    // other_res and CARRY4; sel_shift/sel_add/sel_minmax merge in 2 LUTs.
    logic        sel_add;
    logic        sel_shift;
    logic        sel_slt;
    logic        sel_minmax;
    logic [31:0] other_res;
    logic [31:0] fast_res;
    logic [31:0] add_or_fast;

    assign sel_add    = (op_bits[5:3] == 3'b000) || (op == ALU_SUB);
    assign sel_shift  = (op_bits[5:3] == 3'b010);
    assign sel_slt    = (op_bits[5:1] == 5'b00100);
    assign sel_minmax = (op_bits[5:2] == 4'b0011);

    always_comb begin
        case (op)
            ALU_LUI:                            other_res = b;
            ALU_AND:                            other_res = a & b;
            ALU_OR:                             other_res = a | b;
            ALU_XOR:                            other_res = a ^ b;
            ALU_ANDN:                           other_res = a & ~b;
            ALU_ORN:                            other_res = a | ~b;
            ALU_XNOR:                           other_res = ~(a ^ b);
            ALU_CLZ:                            other_res = {26'b0, clz_val};
            ALU_CTZ:                            other_res = {26'b0, ctz_val};
            ALU_CPOP:                           other_res = {26'b0, cpop_val};
            ALU_SEXT_B:                         other_res = {{24{a[7]}}, a[7:0]};
            ALU_SEXT_H:                         other_res = {{16{a[15]}}, a[15:0]};
            ALU_ZEXT_H:                         other_res = {16'b0, a[15:0]};
            ALU_ORC_B:                          other_res = orc_b_val;
            ALU_REV8:                           other_res = rev8_val;
            ALU_BCLR:                           other_res = a & ~bit_mask;
            ALU_BEXT:                           other_res = {31'b0, a[shamt]};
            ALU_BINV:                           other_res = a ^ bit_mask;
            ALU_BSET:                           other_res = a | bit_mask;
            ALU_CZERO_EQZ:                      other_res = (b == 32'd0) ? 32'd0 : a;
            ALU_CZERO_NEZ:                      other_res = (b != 32'd0) ? 32'd0 : a;
            default:                            other_res = 32'd0;
        endcase
    end

    assign fast_res     = sel_shift ? shift_res : other_res;
    assign add_or_fast  = sel_add ? add_res : fast_res;
    assign result[31:1] = sel_minmax ? (pick_a ? a[31:1] : b[31:1]) : add_or_fast[31:1];
    assign result[0]    = sel_slt ? pick_a : (sel_minmax ? (pick_a ? a[0] : b[0]) : add_or_fast[0]);
endmodule
`endif
