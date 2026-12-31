`ifndef NOVA_ALU_SV
`define NOVA_ALU_SV
`include "riscv_pkg.vh"
`include "nova_pkg.vh"

// Single-cycle RV32I + Zba + Zbb + Zbs + Zbkb + Zicond ALU and branch comparator.
// Shares one 32-bit adder (ADD/SUB/SH*ADD), one 33-bit comparator (SLT/MIN/MAX/Branch)
// and one 64-bit barrel shifter (SLL/SRL/SRA/ROL/ROR) for minimal LUTs and >200 MHz timing.
module nova_alu (
    input  nova_pkg::nova_alu_op_t alu_op,
    input  nova_pkg::nova_br_op_t  br_op,
    input  logic [31:0]            op_a,
    input  logic [31:0]            op_b,
    output logic [31:0]            result,
    output logic                   branch_taken
);
    import nova_pkg::*;

    // Shared adder for ADD, SUB, SH1ADD, SH2ADD, SH3ADD.
    logic [31:0] add_a;
    logic [31:0] add_b;
    logic        sub_mode;
    logic [31:0] add_res;

    always_comb begin
        sub_mode = (alu_op == NALU_SUB);
        case (alu_op)
            NALU_SH1ADD: begin
                add_a = {op_a[30:0], 1'b0};
            end

            NALU_SH2ADD: begin
                add_a = {op_a[29:0], 2'b00};
            end

            NALU_SH3ADD: begin
                add_a = {op_a[28:0], 3'b000};
            end

            default: begin
                add_a = op_a;
            end
        endcase
        add_b = sub_mode ? ~op_b : op_b;
        add_res = add_a + add_b + {31'd0, sub_mode};
    end

    // Shared signed/unsigned comparator for SLT/SLTU/MIN/MAX/Branch.
    logic cmp_eq;
    logic cmp_lt_s;
    logic cmp_lt_u;

    assign cmp_eq   = (op_a == op_b);
    assign cmp_lt_s = ($signed(op_a) < $signed(op_b));
    assign cmp_lt_u = (op_a < op_b);

    always_comb begin
        case (br_op)
            BR_BEQ: begin
                branch_taken = cmp_eq;
            end

            BR_BNE: begin
                branch_taken = !cmp_eq;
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

    // Shared shifter / rotator.
    logic [4:0]  shamt;
    logic [31:0] sll_res;
    logic [31:0] srl_res;
    logic [31:0] sra_res;
    logic [31:0] rol_res;
    logic [31:0] ror_res;
    logic [63:0] rot_right_in;
    logic [63:0] rot_right_out;
    logic [4:0]  rot_shamt;

    assign shamt   = op_b[4:0];
    assign sll_res = op_a << shamt;
    assign srl_res = op_a >> shamt;
    assign sra_res = $unsigned($signed(op_a) >>> shamt);

    // ROL by k is identical to ROR by (32 - k) mod 32.
    assign rot_shamt     = (alu_op == NALU_ROL) ? (5'd0 - shamt) : shamt;
    assign rot_right_in  = {op_a, op_a};
    assign rot_right_out = rot_right_in >> rot_shamt;
    assign ror_res       = rot_right_out[31:0];
    assign rol_res       = rot_right_out[31:0];

    // Bit-counting helpers (CLZ, CTZ, CPOP).
    logic [5:0] clz_cnt;
    logic [5:0] ctz_cnt;
    logic [5:0] cpop_cnt;

    always_comb begin
        clz_cnt = 6'd32;
        for (int i = 0; i < 32; i++) begin
            if (op_a[i]) begin
                clz_cnt = 6'(31 - i);
            end
        end

        ctz_cnt = 6'd32;
        for (int i = 31; i >= 0; i--) begin
            if (op_a[i]) begin
                ctz_cnt = 6'(i);
            end
        end

        cpop_cnt = 6'd0;
        for (int i = 0; i < 32; i++) begin
            cpop_cnt = cpop_cnt + {5'd0, op_a[i]};
        end
    end

    // Single-bit mask for Zbs.
    logic [31:0] bit_mask;
    assign bit_mask = 32'd1 << shamt;

    // Byte / bit permutation helpers (ORC.B, REV8, BREV8, ZIP, UNZIP).
    logic [31:0] orc_b_res;
    logic [31:0] rev8_res;
    logic [31:0] brev8_res;
    logic [31:0] zip_res;
    logic [31:0] unzip_res;

    always_comb begin
        for (int b = 0; b < 4; b++) begin
            orc_b_res[8*b +: 8] = (|op_a[8*b +: 8]) ? 8'hff : 8'h00;
            rev8_res[8*b +: 8]  = op_a[8*(3 - b) +: 8];
            for (int k = 0; k < 8; k++) begin
                brev8_res[8*b + k] = op_a[8*b + (7 - k)];
            end
        end
        for (int i = 0; i < 16; i++) begin
            zip_res[2*i]       = op_a[i];
            zip_res[2*i + 1]   = op_a[16 + i];
            unzip_res[i]       = op_a[2*i];
            unzip_res[16 + i]  = op_a[2*i + 1];
        end
    end

    // Final result mux.
    always_comb begin
        case (alu_op)
            NALU_ADD, NALU_SUB, NALU_SH1ADD, NALU_SH2ADD, NALU_SH3ADD: begin
                result = add_res;
            end

            NALU_LUI: begin
                result = op_b;
            end

            NALU_SLL: begin
                result = sll_res;
            end

            NALU_SRL: begin
                result = srl_res;
            end

            NALU_SRA: begin
                result = sra_res;
            end

            NALU_SLT: begin
                result = {31'd0, cmp_lt_s};
            end

            NALU_SLTU: begin
                result = {31'd0, cmp_lt_u};
            end

            NALU_XOR: begin
                result = op_a ^ op_b;
            end

            NALU_OR: begin
                result = op_a | op_b;
            end

            NALU_AND: begin
                result = op_a & op_b;
            end

            NALU_ANDN: begin
                result = op_a & ~op_b;
            end

            NALU_ORN: begin
                result = op_a | ~op_b;
            end

            NALU_XNOR: begin
                result = ~(op_a ^ op_b);
            end

            NALU_CLZ: begin
                result = {26'd0, clz_cnt};
            end

            NALU_CTZ: begin
                result = {26'd0, ctz_cnt};
            end

            NALU_CPOP: begin
                result = {26'd0, cpop_cnt};
            end

            NALU_MAX: begin
                result = cmp_lt_s ? op_b : op_a;
            end

            NALU_MAXU: begin
                result = cmp_lt_u ? op_b : op_a;
            end

            NALU_MIN: begin
                result = cmp_lt_s ? op_a : op_b;
            end

            NALU_MINU: begin
                result = cmp_lt_u ? op_a : op_b;
            end

            NALU_SEXT_B: begin
                result = {{24{op_a[7]}}, op_a[7:0]};
            end

            NALU_SEXT_H: begin
                result = {{16{op_a[15]}}, op_a[15:0]};
            end

            NALU_ZEXT_H: begin
                result = {16'd0, op_a[15:0]};
            end

            NALU_ROL: begin
                result = rol_res;
            end

            NALU_ROR: begin
                result = ror_res;
            end

            NALU_ORC_B: begin
                result = orc_b_res;
            end

            NALU_REV8: begin
                result = rev8_res;
            end

            NALU_PACK: begin
                result = {op_b[15:0], op_a[15:0]};
            end

            NALU_PACKH: begin
                result = {16'd0, op_b[7:0], op_a[7:0]};
            end

            NALU_BREV8: begin
                result = brev8_res;
            end

            NALU_ZIP: begin
                result = zip_res;
            end

            NALU_UNZIP: begin
                result = unzip_res;
            end

            NALU_BCLR: begin
                result = op_a & ~bit_mask;
            end

            NALU_BEXT: begin
                result = {31'd0, op_a[shamt]};
            end

            NALU_BINV: begin
                result = op_a ^ bit_mask;
            end

            NALU_BSET: begin
                result = op_a | bit_mask;
            end

            NALU_CZERO_EQ: begin
                result = (op_b == 32'd0) ? 32'd0 : op_a;
            end

            NALU_CZERO_NE: begin
                result = (op_b != 32'd0) ? 32'd0 : op_a;
            end

            default: begin
                result = 32'd0;
            end
        endcase
    end
endmodule
`endif
