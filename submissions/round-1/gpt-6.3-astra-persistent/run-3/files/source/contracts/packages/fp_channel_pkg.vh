`ifndef FP_CHANNEL_PKG_VH
`define FP_CHANNEL_PKG_VH
`include "riscv_pkg.vh"

// Arithmetic channel of cache_fabric_if. One accepted instruction
// produces either an integer response or a floating-point response.
package fp_channel_pkg;
    import riscv_pkg::*;

    typedef struct packed {
        word_t instruction;
        logic [2:0] rounding; // resolves dynamic rounding at the requester
        logic fp_write; // result belongs to the floating-point register file
        word_t integer_a;
        logic [63:0] a;
        logic [63:0] b;
        logic [63:0] c;
    } operands_t;

    typedef struct packed {
        logic valid;
        operands_t data;
    } fp_request_t;

    typedef struct packed {
        logic ready;
        logic early; // integer return
        word_t early_result;
        logic [4:0] early_flags;
        logic complete; // floating-point return
        regidx_t destination;
        logic [63:0] result;
        logic [4:0] flags;
    } fp_response_t;
endpackage
`endif
