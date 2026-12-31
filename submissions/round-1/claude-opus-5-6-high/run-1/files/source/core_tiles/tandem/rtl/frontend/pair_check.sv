`include "tandem_pkg.vh"

// Decides whether two instructions, adjacent in program order, may issue in
// the same cycle. Combinational. A younger instruction may depend on an older
// one only when the result reaches the younger one's late operands in E3.
module pair_check (
    input logic [31:0] older,
    input tandem_pkg::predecode_t older_pre,
    input logic [31:0] younger,
    input tandem_pkg::predecode_t younger_pre,
    output logic pair
);
    import tandem_pkg::*;

    logic lane_conflict;
    logic int_match_1;
    logic int_match_2;
    logic int_conflict;
    logic fd_match;
    logic float_conflict;
    logic early; // the older result comes from an ALU, in E1 if its operands are there
    logic ends_late; // the younger is a branch, which loses nothing by resolving in E3
    logic forwards_late; // a word load or comparison, whose result the younger captures in E2
    logic same_rd;

    always_comb begin
        lane_conflict = older_pre.illegal || younger_pre.illegal ||
            older_pre.place == PLACE_ALONE || younger_pre.place == PLACE_ALONE ||
            (older_pre.place != PLACE_ANY && older_pre.place == younger_pre.place) ||
            (older_pre.control && younger_pre.control) ||
            (older_pre.uses_fx && younger_pre.uses_fx);
        int_match_1 = older_pre.writes_rd && younger_pre.uses_rs1 && older[11:7] == younger[19:15];
        int_match_2 = older_pre.writes_rd && younger_pre.uses_rs2 && older[11:7] == younger[24:20];
        forwards_late = older_pre.ready == READY_E2 || (older_pre.ready == READY_E3 && older_pre.is_float);
        early = older_pre.ready == READY_E1 && older_pre.late_ok;
        ends_late = younger_pre.control && younger_pre.late_ok;
        // A store captures rs2 in E3, but needs its address in E1.
        int_conflict = (int_match_1 && !(forwards_late && younger_pre.late_ok) && !(early && ends_late)) ||
            (int_match_2 && !(forwards_late && (younger_pre.late_ok || younger_pre.place == PLACE_A)) &&
            !(early && (ends_late || younger_pre.place == PLACE_A)));
        same_rd = older[11:7] == younger[11:7] &&
            ((older_pre.writes_rd && younger_pre.writes_rd) || (older_pre.writes_fd && younger_pre.writes_fd));
        fd_match = older_pre.writes_fd && (
            (younger_pre.uses_fs1 && older[11:7] == younger[19:15]) ||
            (younger_pre.uses_fs2 && older[11:7] == younger[24:20]) ||
            (younger_pre.uses_fx && older[11:7] == (younger_pre.place == PLACE_A ? younger[24:20] : younger[31:27])));
        float_conflict = fd_match;
        pair = !(lane_conflict || int_conflict || same_rd || float_conflict);
    end
endmodule
