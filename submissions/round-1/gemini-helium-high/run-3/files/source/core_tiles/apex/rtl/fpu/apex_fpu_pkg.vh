`ifndef APEX_FPU_PKG_VH
`define APEX_FPU_PKG_VH

package apex_fpu_pkg;
    typedef enum logic [4:0] {
        FOP_NONE      = 5'd0,
        FOP_FMADD     = 5'd1,
        FOP_FMSUB     = 5'd2,
        FOP_FNMSUB    = 5'd3,
        FOP_FNMADD    = 5'd4,
        FOP_FADD      = 5'd5,
        FOP_FSUB      = 5'd6,
        FOP_FMUL      = 5'd7,
        FOP_FDIV      = 5'd8,
        FOP_FSQRT     = 5'd9,
        FOP_FSGNJ     = 5'd10,
        FOP_FSGNJN    = 5'd11,
        FOP_FSGNJX    = 5'd12,
        FOP_FMIN      = 5'd13,
        FOP_FMAX      = 5'd14,
        FOP_FCVT_W_F  = 5'd15,
        FOP_FCVT_WU_F = 5'd16,
        FOP_FCVT_F_W  = 5'd17,
        FOP_FCVT_F_WU = 5'd18,
        FOP_FCVT_S_D  = 5'd19,
        FOP_FCVT_D_S  = 5'd20,
        FOP_FMV_X_W   = 5'd21,
        FOP_FMV_W_X   = 5'd22,
        FOP_FCLASS    = 5'd23,
        FOP_FEQ       = 5'd24,
        FOP_FLT       = 5'd25,
        FOP_FLE       = 5'd26
    } fpu_op_t;

    // Rounding modes (RISC-V encoding).
    localparam logic [2:0] RM_RNE = 3'b000;
    localparam logic [2:0] RM_RTZ = 3'b001;
    localparam logic [2:0] RM_RDN = 3'b010;
    localparam logic [2:0] RM_RUP = 3'b011;
    localparam logic [2:0] RM_RMM = 3'b100;
    localparam logic [2:0] RM_DYN = 3'b111;

    // fflags bit positions.
    localparam int FFLAG_NX = 0;
    localparam int FFLAG_UF = 1;
    localparam int FFLAG_OF = 2;
    localparam int FFLAG_DZ = 3;
    localparam int FFLAG_NV = 4;

    localparam logic [31:0] CANON_NAN_S = 32'h7FC0_0000;
    localparam logic [63:0] CANON_NAN_D = 64'h7FF8_0000_0000_0000;

    function automatic logic [31:0] unbox_s(input logic [63:0] v);
        return (&v[63:32]) ? v[31:0] : CANON_NAN_S;
    endfunction

    function automatic logic [63:0] box_s(input logic [31:0] v);
        return {32'hFFFF_FFFF, v};
    endfunction

    // Round decision from sign, LSB of kept significand, guard (round) bit, sticky bit, and rm.
    function automatic logic round_up(
        input logic       sign,
        input logic       lsb,
        input logic       guard,
        input logic       sticky,
        input logic [2:0] rm
    );
        logic inexact;
        inexact = guard | sticky;
        case (rm)
            RM_RNE: begin
                return guard & (sticky | lsb);
            end
            RM_RTZ: begin
                return 1'b0;
            end
            RM_RDN: begin
                return sign & inexact;
            end
            RM_RUP: begin
                return (~sign) & inexact;
            end
            RM_RMM: begin
                return guard;
            end
            default: begin
                return 1'b0;
            end
        endcase
    endfunction

    // Overflow result when magnitude exceeds MAX_FINITE.
    // Returns 1 if result overflows to +/-inf, 0 if clamped to +/-MAX_FINITE.
    function automatic logic overflow_to_inf(input logic sign, input logic [2:0] rm);
        case (rm)
            RM_RNE, RM_RMM: begin
                return 1'b1;
            end
            RM_RTZ: begin
                return 1'b0;
            end
            RM_RDN: begin
                return sign;
            end
            RM_RUP: begin
                return ~sign;
            end
            default: begin
                return 1'b1;
            end
        endcase
    endfunction
endpackage

`endif
