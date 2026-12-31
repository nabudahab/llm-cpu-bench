`ifndef BRANCH_PRED_IF_VH
`define BRANCH_PRED_IF_VH
`include "core_uarch_pkg.vh"
`include "datapath_packets_pkg.vh"
`include "riscv_pkg.vh"

// The datapath supplies the fetch PC and instruction. The predictor responds
// combinationally on every lookup. The caller decides when to consume the word.
// Report resolved control transfers on the edge they leave EX, using the
// expanded opcode for compressed instructions. Each table accepts one result
// per edge. The direction table uses BTYPE and JAL. An indirect target table
// also accepts JALR.
// Lookups see the update after the following edge. A predictor with both
// tables disabled ignores feedback.
// CONTINUE selects fall-through. BTYPE and JAL can select BRANCH. JALR
// selects BRANCH only when indirect prediction is enabled and the PC tag
// matches. EX checks the predicted target against the resolved register
// target. With C, use the instruction's halfword PC and place its first
// parcel in bits [15:0]. Asynchronous active-low n_rst discards buffered
// feedback and makes every table entry cold.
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
