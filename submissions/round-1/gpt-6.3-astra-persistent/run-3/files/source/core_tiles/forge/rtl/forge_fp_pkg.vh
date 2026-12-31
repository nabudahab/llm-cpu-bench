`ifndef FORGE_FP_PKG_VH
`define FORGE_FP_PKG_VH

package forge_fp_pkg;
    typedef logic signed [12:0] exponent_t;
    typedef struct packed {
        logic sign_bit;
        logic zero;
        logic infinite;
        logic nan;
        logic signaling;
        logic subnormal;
        exponent_t exponent;
        logic [52:0] fraction; // includes the implicit bit
    } number_t;

    // Align the operand to bit 111 and pad at the low end. Each byte
    // computes its own shift while the nonzero bytes select the highest
    // one. Zero is handled separately and uses a shift of zero.
    function automatic logic [6:0] leading(input logic [111:0] bits);
        logic [13:0] nonzero;
        logic [6:0] count;
        count = '0;
        for (int i = 0; i < 14; i++) begin
            nonzero[i] = |bits[i*8 +: 8];
        end
        for (int i = 0; i < 14; i++) begin
            logic [7:0] octet;
            logic [3:0] nibble;
            logic lower;
            logic [2:0] offset;
            octet = bits[i*8 +: 8];
            lower = octet[7:4] == 0;
            nibble = lower ? octet[3:0] : octet[7:4];
            offset = {lower, nibble[3:2] == 0, !nibble[3] && (nibble[2] || !nibble[1])};
            if (nonzero[i] && (nonzero >> (i+1)) == 0) begin
                count |= {4'(13-i), offset};
            end
        end
        return count;
    endfunction
endpackage
`endif
