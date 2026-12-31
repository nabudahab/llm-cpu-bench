`ifndef BRANCH_PRED_IF_VH
`define BRANCH_PRED_IF_VH
`include "core_uarch_pkg.vh"
`include "datapath_packets_pkg.vh"
`include "riscv_pkg.vh"

// The datapath supplies the fetch PC and instruction. The predictor responds
// combinationally on every lookup. The caller decides when to consume the word.
// Assert feedback.enable on the edge that consumes the EX instruction.
// Tables accept BTYPE and JAL feedback, and the trained BTB also accepts JALR.
// Lookups see each update after the following edge.
// CONTINUE selects fall-through. In the decoded modes, only BTYPE and JAL
// lookups can select BRANCH. In the trained mode, the requested PC alone
// identifies a candidate, so EX must resolve even a taken prediction for
// an instruction that falls through after code has changed.
// With C, use the instruction's halfword PC and place its first parcel in
// bits [15:0]. Report a compressed branch or jump using the opcode of its
// expansion. Asynchronous active-low n_rst discards buffered feedback and
// makes every table entry cold.
interface branch_pred_if;
    import riscv_pkg::*;
    import core_uarch_pkg::*;
    import datapath_packets_pkg::*;

    branch_fetch_t fetch;
    branch_feedback_t feedback;
    // Target is meaningful only when action is BRANCH.
    branch_prediction_t prediction;

    modport bp (
        input fetch, feedback,
        output prediction
    );

    modport tb (
        output fetch, feedback,
        input prediction
    );

endinterface

`endif // BRANCH_PRED_IF_VH
