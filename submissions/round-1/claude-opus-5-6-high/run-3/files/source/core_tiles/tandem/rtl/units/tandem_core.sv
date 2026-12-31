`include "tandem_pkg.vh"
`include "riscv_pkg.vh"
`include "datapath_report_if.vh"

// Dual-issue in-order pipeline of one hart.
//
//   F  fetch          cache and branch target buffer lookup (tandem_fetch)
//   D  decode         two instructions per cycle into the issue heads, with
//                     their hazards against everything in flight
//   I  issue          one or both heads leave
//   R  read           register file and bypass multiplexers
//   X  execute        first ALUs, load/store address, early branches
//   Y  execute late   second ALUs, load data, late branches, store data
//   W  write          register files; slow_unit starts
//
// Lane 0 executes loads, stores and slow operations; lane 1 executes branches,
// multiplies, divides and floating point; both have an ALU in X and in Y. An
// ALU instruction, branch or store whose operand is a load, a late ALU result
// or its own partner's result in X takes that operand between X and Y. A
// plain ALU instruction computes in both stages, so its result is available
// after X and Y carries no copy of it.
//
// older1 marks a pair whose lane 1 instruction comes first in program order.
//
// Discarding younger work:
//   early.redirect  registered from X; discards stages up to X
//   late_redirect   registered from Y; discards stages up to Y and a younger
//                   partner in W
//   slow_start      the same for an instruction that slow_unit takes over
// Each acts in the cycle after the stage that raised it. A partner younger
// than a mispredicted branch in X is dropped at the start of Y.
//
// No stage behind I ever stalls, so the cycle in which a result can be read is
// known when its instruction issues. Each operand of a waiting instruction
// carries that knowledge as a hazard_t. Dividers are the exception: at most
// one division of each kind is in flight, and its readers wait for its end.
// An integer quotient takes lane 0's write port in a cycle that lane 0 does not
// use; floating-point results for x registers take lane 1's port in a cycle
// that issue keeps free.
//
// The memory ports are described in coherent_bus_if.vh.
module tandem_core import tandem_pkg::*; #(
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = 0,
    parameter logic [25:0] EXTENSIONS = 0,
    parameter int RAM_BYTES = 131072,
    parameter int ROM_BYTES = 8192,
    localparam int ADDRESS_W = PC_W - 2 // 64-bit words of the RAM window
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,

    output logic [ADDRESS_W-1:0] load_address,
    input logic [63:0] load_data,

    output logic store_valid,
    output logic [ADDRESS_W-1:0] store_address,
    output logic [63:0] store_data,
    output logic [7:0] store_mask,
    input logic store_ready,
    input logic store_landing,

    output logic fill_valid,
    output logic [ADDRESS_W-1:0] fill_address,
    input logic fill_ready,
    input logic fill_data_valid,
    input logic [63:0] fill_data,

    output logic lock,
    input logic locked,
    input logic observed_write,
    input logic [ADDRESS_W-1:0] observed_address,
    input logic [7:0] observed_mask,

    output logic instruction_read,
    output logic [31:0] instruction_address,
    input logic instruction_wait,
    input logic [63:0] instruction_data,
    output logic data_read,
    output logic data_write,
    output logic [31:0] data_address,
    output logic [63:0] data_write_data,
    output logic [7:0] data_mask,
    input logic data_wait,
    input logic data_error,
    input logic [63:0] data_read_data,

    datapath_report_if.producer report,
    output logic halted,  // the simulation stop of tandem_reporter
    output logic flushed
);
    // ---- Discard control ----
    transfer_t early;       // registered from X
    transfer_t late;        // registered from Y
    transfer_t late_q;
    transfer_t restart;
    logic late_redirect_raw;
    logic slow_raw;         // W holds an instruction for slow_unit
    logic slow_start;
    logic slow_active;
    logic w_older1;
    logic kill_front;       // discards everything up to and including X
    logic kill_y;           // discards Y as well
    logic [1:0] w_kill;     // discards one instruction in W
    logic w_slow_from1;
    assign kill_front = early.redirect || late_redirect_raw || slow_raw;
    assign kill_y = late_redirect_raw || slow_raw;
    // When both lanes of W ask for a flush, the older instruction decides.
    assign slow_start = slow_raw && !(late_redirect_raw && w_older1);
    assign w_kill[0] = late_redirect_raw && w_older1;
    assign w_kill[1] = slow_raw && !w_slow_from1 && !w_older1;
    // fetch follows a late redirect that an older slow instruction discards: it
    // halts in the same cycle and restarts at another address with other state.
    assign late = late_q;

    // ---- F and D ----
    logic [1:0] available;
    fetched_t fetched [2];
    logic [1:0] taken;
    logic fetch_idle;
    logic fetch_invalidate;
    logic fetch_fill_request;
    logic [PC_W-1:1] fetch_fill_address;
    logic fetch_fill_ready;
    logic fetch_fill_valid;
    logic [63:0] fetch_fill_data;
    tandem_fetch #(.RAM_WORDS(RAM_BYTES / 4), .ROM_WORDS(ROM_BYTES / 4)) fetch (
        .clk(clk), .n_rst(n_rst), .early(early), .late(late), .restart(restart),
        .halt(slow_start || slow_active), .invalidate(fetch_invalidate), .idle(fetch_idle),
        .available(available), .front(fetched), .taken(taken),
        .fill_request(fetch_fill_request), .fill_address(fetch_fill_address),
        .fill_ready(fetch_fill_ready), .fill_valid(fetch_fill_valid), .fill_data(fetch_fill_data)
    );

    logic fp_off;
    logic [2:0] frm;
    logic interrupt;
    uop_t decoded [2];
    for (genvar k = 0; k < 2; k++) begin : decoders
        tandem_decoder decoder (
            .fetched(fetched[k]), .interrupt(interrupt), .fp_off(fp_off), .frm(frm), .uop(decoded[k])
        );
    end

    // ---- Issue heads; head[0] is older ----
    // Operands of a head: 0 rs1, 1 rs2, 2 rs3, 3 rd. An instruction waits for an
    // earlier writer of its rd as for a source, which keeps writes in order.
    typedef hazard_t [3:0] hazards_t;

    // What the instruction that issues along with, or right after, another one
    // must know about the pair.
    typedef struct packed {
        logic allowed;    // both may issue in one cycle
        logic if_settled; // provided that the older one takes no late operand
        logic needs1;     // the younger one reads the older one's rd as rs1
        logic needs2;
        logic needs3;
        logic same_rd;
    } pairing_t;

    uop_t head [2];
    hazards_t head_hazards [2];
    logic [1:0] stuck;       // some operand is not available
    logic [1:0] awaits;      // some operand arrives between X and Y
    pairing_t pairing;       // head[1] with head[0]
    logic swap;              // head[0] goes to lane 1
    logic writes_port1;      // head[0] would write an x register from lane 1
    logic [1:0] head_valid;
    logic [1:0] issue;       // issue[1] implies issue[0]

    // ---- Stage registers ----
    uop_t r_uop [2];
    logic [1:0] r_valid;
    logic [1:0] r_late;    // takes an operand between X and Y
    logic r_older1;
    uop_t x_uop [2];
    logic [1:0] x_valid;
    logic [1:0] x_late;
    logic x_older1;
    uop_t y_uop [2];
    logic [1:0] y_present;
    logic [1:0] y_valid;   // without the partner behind a branch that redirected in X
    logic y_late_branch;
    logic y_older1;

    typedef enum logic [2:0] {
        KEEP,         // operand already captured in R
        LATE_Y0,
        LATE_Y1,
        LATE_PARTNER, // the other lane's result in X
        LATE_LOAD
    } late_source_t;
    bypass_t r_bypass_a [2];
    bypass_t r_bypass_b [2];
    late_source_t r_late_a [2];
    late_source_t r_late_b [2];
    late_source_t x_late_a [2];
    late_source_t x_late_b [2];

    // ---- Results in flight ----
    // The hazard that an instruction creates for one that could issue in the
    // cycle after it. waited: it took a late operand itself.
    function automatic hazard_t created(input uop_t uop, input logic lane, input logic waited);
        hazard_t result;
        result = '0;
        if (uop.write) begin
            if (uop.load && uop.size == 2'd0 && !uop.load_unsigned) begin
                // The sign extension of a byte is ready in stage W.
                result.source = FROM_W0;
                result.blocked = 5'b00011;
            end
            else if (uop.load) begin
                result.source = uop.rd[5] ? FROM_BASE : FROM_X0;
                result.load = 1'b1;
                result.late = !uop.rd[5];
            end
            else if (uop.alu_result) begin
                result.source = lane ? FROM_X1 : FROM_X0;
                result.late = waited || uop.alu.result == RES_SELECT;
            end
            else if (uop.mul || uop.count) begin
                result.source = FROM_W1;
                result.blocked = 5'b00011;
            end
            else if (uop.div) begin
                result.divide = 1'b1;
            end
            else if (uop.fp_div) begin
                result.fp_divide = 1'b1;
            end
            else if (uop.fp_misc) begin
                if (uop.rd[5]) begin
                    result.blocked = 5'b00011;
                end
                else begin
                    result.source = FROM_W1;
                    result.blocked = uop.fpc.op == FP_CVT_IF ? 5'b11111 : 5'b00111;
                end
            end
            else if (uop.fp) begin
                result.blocked = 5'b11111;
            end
        end
        return result;
    endfunction

    // An addend is read one stage after the other operands.
    function automatic hazard_t for_operand(input hazard_t hazard, input int operand);
        hazard_t result;
        result = hazard;
        if (operand == 2) begin
            result.blocked = hazard.blocked >> 1;
        end
        return result;
    endfunction

    // flight0[a] and flight1[a] hold the instructions that issued a cycles ago in
    // each lane, with the hazard for a reader that enters the heads at this edge.
    typedef struct packed {
        logic valid;
        register_t rd;
        hazard_t hazard;
    } flight_t;
    flight_t flight0 [1:2];
    flight_t flight1 [1:5];
    hazard_t [1:0] creates; // by head
    assign creates[0] = created(head[0], swap, awaits[0]);
    assign creates[1] = created(head[1], !swap, awaits[1] || pairing.needs1 || pairing.needs2);

    function automatic flight_t age(input flight_t entry, input logic kill);
        flight_t result;
        result = entry;
        result.hazard = advance(entry.hazard);
        result.valid = entry.valid && !kill && (entry.hazard.blocked != '0 || result.hazard.source != FROM_BASE);
        return result;
    endfunction

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            for (int a = 1; a <= 2; a++) begin
                flight0[a] <= '0;
            end
            for (int a = 1; a <= 5; a++) begin
                flight1[a] <= '0;
            end
        end
        else begin
            flight0[1].valid <= (swap ? issue[1] && head[1].write : issue[0] && head[0].write) && !kill_front;
            flight0[1].rd <= swap ? head[1].rd : head[0].rd;
            flight0[1].hazard <= advance(swap ? creates[1] : creates[0]);
            flight0[2] <= age(flight0[1], kill_front);
            flight1[1].valid <= (swap ? issue[0] && head[0].write : issue[1] && head[1].write) && !kill_front;
            flight1[1].rd <= swap ? head[0].rd : head[1].rd;
            flight1[1].hazard <= advance(swap ? creates[0] : creates[1]);
            flight1[2] <= age(flight1[1], kill_front);
            flight1[3] <= age(flight1[2], kill_front);
            flight1[4] <= age(flight1[3], kill_y);
            flight1[5] <= age(flight1[4], w_kill[1]);
        end
    end

    // Divisions. An entry stays pending until its result can be read from the
    // register file or its instruction is discarded.
    logic divide_pending;
    logic divide_taken;     // the quotient takes the write port
    logic [4:0] divide_rd;
    logic divide_issued;
    logic divide_dropped;
    logic fp_divide_pending;
    logic fp_divide_finished;
    logic [4:0] fp_divide_rd;
    logic fp_divide_issued;
    logic fp_divide_dropped;
    assign divide_issued = (issue[0] && head[0].div && head[0].write) || (issue[1] && head[1].div && head[1].write);
    assign divide_dropped = (kill_front && ((r_valid[1] && r_uop[1].div) || (x_valid[1] && x_uop[1].div))) ||
        (kill_y && y_valid[1] && y_uop[1].div);
    assign fp_divide_issued = (issue[0] && head[0].fp_div) || (issue[1] && head[1].fp_div);
    assign fp_divide_dropped = (kill_front && ((r_valid[1] && r_uop[1].fp_div) || (x_valid[1] && x_uop[1].fp_div))) ||
        (kill_y && y_valid[1] && y_uop[1].fp_div);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            divide_pending <= 1'b0;
            fp_divide_pending <= 1'b0;
        end
        else begin
            if (divide_issued && !kill_front) begin
                divide_pending <= 1'b1;
            end
            else if (divide_dropped || divide_taken) begin
                divide_pending <= 1'b0;
            end
            if (fp_divide_issued && !kill_front) begin
                fp_divide_pending <= 1'b1;
            end
            else if (fp_divide_dropped || fp_divide_finished) begin
                fp_divide_pending <= 1'b0;
            end
        end
    end
    always_ff @(posedge clk) begin
        if (divide_issued) begin
            divide_rd <= issue[0] && head[0].div ? head[0].rd[4:0] : head[1].rd[4:0];
        end
        if (fp_divide_issued) begin
            fp_divide_rd <= issue[0] && head[0].fp_div ? head[0].rd[4:0] : head[1].rd[4:0];
        end
    end

    // Lane 1's write port in stage W belongs to a floating-point result for an x
    // register four cycles after a comparison issues, two more for a conversion.
    logic [3:1] conversion_issued; // that many cycles ago
    logic port1_reserved;          // for what issues now
    logic [1:0] moves_to_x;
    for (genvar k = 0; k < 2; k++) begin : results_for_x
        assign moves_to_x[k] = issue[k] && head[k].fp_misc && head[k].write && !head[k].rd[5];
    end
    logic converts;
    assign converts = (moves_to_x[0] && head[0].fpc.op == FP_CVT_IF) || (moves_to_x[1] && head[1].fpc.op == FP_CVT_IF);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            conversion_issued <= '0;
            port1_reserved <= 1'b0;
        end
        else begin
            conversion_issued <= {conversion_issued[2:1], converts};
            port1_reserved <= (|moves_to_x && !converts) || conversion_issued[1] || conversion_issued[2];
        end
    end

    // ---- D: hazards of the instructions that enter the heads ----
    register_t [3:0] decoded_names [2];
    register_t [3:0] head_names [2];
    logic [1:0][1:0][3:0] reads_head; // [d][h][s]: operand s of decoded[d] is the rd of head[h]
    hazards_t decoded_hazards [2][3]; // [d][n]: with n of the present heads issuing
    hazards_t head1_hazards;          // head[1] after head[0] has issued alone
    hazards_t held_hazards [2];
    always_comb begin
        for (int k = 0; k < 2; k++) begin
            decoded_names[k] = {decoded[k].rd, decoded[k].rs3, decoded[k].rs2, decoded[k].rs1};
            head_names[k] = {head[k].rd, head[k].rs3, head[k].rs2, head[k].rs1};
        end
        for (int d = 0; d < 2; d++) begin
            for (int o = 0; o < 4; o++) begin
                hazard_t recent;
                hazard_t earlier;
                logic [1:0] youngest;
                recent = '0;
                earlier = '0;
                for (int h = 0; h < 2; h++) begin
                    reads_head[d][h][o] = head[h].write && head[h].rd == decoded_names[d][o];
                end
                youngest[0] = flight0[1].valid && flight0[1].rd == decoded_names[d][o];
                youngest[1] = flight1[1].valid && flight1[1].rd == decoded_names[d][o];
                recent = ({$bits(hazard_t){youngest[0]}} & flight0[1].hazard) |
                    ({$bits(hazard_t){youngest[1]}} & flight1[1].hazard);
                if (flight0[2].valid && flight0[2].rd == decoded_names[d][o]) begin
                    earlier = earlier | flight0[2].hazard;
                end
                for (int a = 2; a <= 5; a++) begin
                    if (flight1[a].valid && flight1[a].rd == decoded_names[d][o]) begin
                        earlier = earlier | flight1[a].hazard;
                    end
                end
                if (|youngest) begin
                    earlier = recent;
                end
                earlier.divide = divide_pending && !divide_taken && decoded_names[d][o] == {1'b0, divide_rd};
                earlier.fp_divide = fp_divide_pending && !fp_divide_finished &&
                    decoded_names[d][o] == {1'b1, fp_divide_rd};
                decoded_hazards[d][0][o] = for_operand(earlier, o);
                decoded_hazards[d][1][o] = reads_head[d][0][o] ? for_operand(creates[0], o) : decoded_hazards[d][0][o];
                decoded_hazards[d][2][o] = reads_head[d][1][o] ? for_operand(creates[1], o) : decoded_hazards[d][1][o];
            end
        end
        for (int h = 0; h < 2; h++) begin
            for (int o = 0; o < 4; o++) begin
                held_hazards[h][o] = advance(head_hazards[h][o]);
                if (divide_taken) begin
                    held_hazards[h][o].divide = 1'b0;
                end
                if (fp_divide_finished) begin
                    held_hazards[h][o].fp_divide = 1'b0;
                end
            end
        end
        head1_hazards = held_hazards[1];
        if (pairing.needs1) begin
            head1_hazards[0] = creates[0];
        end
        if (pairing.needs2) begin
            head1_hazards[1] = creates[0];
        end
        if (pairing.needs3) begin
            head1_hazards[2] = for_operand(creates[0], 2);
        end
        if (pairing.same_rd) begin
            head1_hazards[3] = creates[0];
        end
    end

    // Rules for issuing two instructions in one cycle. reads tells which
    // operands of younger are older's rd.
    function automatic pairing_t pair_up(input uop_t older, input uop_t younger, input logic [3:0] reads);
        pairing_t result;
        result.needs1 = reads[0] && younger.use1;
        result.needs2 = reads[1] && younger.use2;
        result.needs3 = reads[2] && younger.use3;
        result.same_rd = reads[3] && younger.write;
        result.allowed = 1'b1;
        if (({older.lane1, older.lane0} & {younger.lane1, younger.lane0}) != 2'b00) begin
            result.allowed = 1'b0;
        end
        if (older.slow != SLOW_NONE || younger.slow != SLOW_NONE || result.same_rd) begin
            result.allowed = 1'b0;
        end
        // Only the first ALU's result reaches the partner, as a late operand.
        if ((result.needs1 && !younger.late1) || (result.needs2 && !younger.late2) ||
            ((result.needs1 || result.needs2) && (!older.alu_result || older.alu.result == RES_SELECT))) begin
            result.allowed = 1'b0;
        end
        // A loaded addend reaches the floating-point unit just in time.
        if (result.needs3 && !older.load) begin
            result.allowed = 1'b0;
        end
        // A division starts in Y, before slow_unit can discard it.
        if (older.lane0 && younger.div) begin
            result.allowed = 1'b0;
        end
        // The store buffer accepts a store in Y, before a branch there resolves.
        result.if_settled = result.needs1 || result.needs2 || (older.branch && younger.store);
        return result;
    endfunction

    // ---- D: whether those instructions could issue ----
    // stuck and awaits are formed beside the hazards rather than from them, to
    // keep the path short. A register that an issuing head writes also counts its
    // earlier writers. These are readable by then, or late for one more cycle,
    // which makes the reader wait or take the operand late without need.
    typedef logic [3:0] by_operand_t;
    by_operand_t flight_waits [2]; // operands of decoded[d] that instructions beyond the heads hold back
    by_operand_t flight_late [2];
    by_operand_t held_waits [2];   // the same for the heads
    by_operand_t creates_waits [2]; // [h][o]: the rd of head[h] holds back a reader in the next cycle
    logic [1:0] creates_late;
    logic [1:0] stuck_flight;       // decoded[d], if no head issues
    logic [1:0] awaits_flight;
    logic [1:0][1:0] stuck_behind;  // [d][h]: decoded[d], if head[h] issues
    logic [1:0][1:0] awaits_behind;
    logic [1:0] stuck_held;         // head[h], if it stays
    logic stuck_moved;              // head[1], if head[0] issues alone
    logic awaits_moved;

    function automatic logic holds_back(input hazard_t hazard, input int operand);
        return (operand == 2 ? hazard.blocked[1] : hazard.blocked[0]) || hazard.divide || hazard.fp_divide;
    endfunction

    function automatic by_operand_t uses(input uop_t uop);
        return {uop.write, uop.use3, uop.use2, uop.use1};
    endfunction

    // Operands that must be ready when the instruction reaches X.
    function automatic by_operand_t early_uses(input uop_t uop);
        return {2'b00, uop.use2 && !uop.late2, uop.use1 && !uop.late1};
    endfunction

    always_comb begin
        for (int h = 0; h < 2; h++) begin
            creates_late[h] = creates[h].late;
            for (int o = 0; o < 4; o++) begin
                creates_waits[h][o] = holds_back(creates[h], o);
                held_waits[h][o] = head_hazards[h][o].blocked[1] || (head_hazards[h][o].divide && !divide_taken) ||
                    (head_hazards[h][o].fp_divide && !fp_divide_finished);
            end
            stuck_held[h] = (uses(head[h]) & held_waits[h]) != '0;
        end
        stuck_moved = stuck_held[1] ||
            ({pairing.same_rd, pairing.needs3, pairing.needs2, pairing.needs1} & creates_waits[0]) != '0 ||
            (creates_late[0] && ((pairing.needs1 && !head[1].late1) || (pairing.needs2 && !head[1].late2)));
        awaits_moved = creates_late[0] && (pairing.needs1 || pairing.needs2);
        for (int d = 0; d < 2; d++) begin
            for (int o = 0; o < 4; o++) begin
                logic on_flight0;
                logic on_flight1;
                on_flight0 = flight0[1].valid && flight0[1].rd == decoded_names[d][o];
                on_flight1 = flight1[1].valid && flight1[1].rd == decoded_names[d][o];
                flight_late[d][o] = (on_flight0 && flight0[1].hazard.late) || (on_flight1 && flight1[1].hazard.late);
                flight_waits[d][o] = (divide_pending && !divide_taken && decoded_names[d][o] == {1'b0, divide_rd}) ||
                    (fp_divide_pending && !fp_divide_finished && decoded_names[d][o] == {1'b1, fp_divide_rd});
                if (on_flight0 && holds_back(flight0[1].hazard, o)) begin
                    flight_waits[d][o] = 1'b1;
                end
                for (int a = 1; a <= 5; a++) begin
                    if (flight1[a].valid && flight1[a].rd == decoded_names[d][o] && holds_back(flight1[a].hazard, o)) begin
                        flight_waits[d][o] = 1'b1;
                    end
                end
            end
            stuck_flight[d] = ((uses(decoded[d]) & flight_waits[d]) | (early_uses(decoded[d]) & flight_late[d])) != '0;
            awaits_flight[d] = (uses(decoded[d]) & flight_late[d] & 4'b0011) != '0;
            for (int h = 0; h < 2; h++) begin
                stuck_behind[d][h] = (reads_head[d][h] & ((uses(decoded[d]) & creates_waits[h]) |
                    (early_uses(decoded[d]) & {4{creates_late[h]}}))) != '0;
                awaits_behind[d][h] = creates_late[h] && (reads_head[d][h] & uses(decoded[d]) & 4'b0011) != '0;
            end
        end
    end

    // ---- Next heads ----
    logic refill_both;
    logic refill_one;
    logic [1:0] next_valid;
    uop_t next_head [2];
    hazards_t next_hazards [2];
    pairing_t next_pairing;
    logic next_swap;
    logic [1:0] next_stuck;
    logic [1:0] next_awaits;
    logic [1:0] issued_count;
    assign refill_both = !head_valid[0] || issue[1] || (issue[0] && !head_valid[1]);
    assign refill_one = !refill_both && (issue[0] || !head_valid[1]);
    assign issued_count = issue[1] ? 2'd2 : issue[0] ? 2'd1 : 2'd0;
    always_comb begin
        taken = 2'd0;
        next_valid = 2'b11;
        next_head = head;
        next_hazards = held_hazards;
        next_stuck = stuck_held;
        next_awaits = 2'b00; // an operand is late for one cycle only
        next_pairing = pairing;
        if (refill_both) begin
            taken = {available[1], available[0] && !available[1]};
            next_valid = available;
            next_head = decoded;
            for (int k = 0; k < 2; k++) begin
                next_hazards[k] = decoded_hazards[k][issued_count];
                next_stuck[k] = stuck_flight[k] || (issue & stuck_behind[k]) != 2'b00;
                next_awaits[k] = awaits_flight[k] || (issue & awaits_behind[k]) != 2'b00;
            end
            next_pairing = pair_up(decoded[0], decoded[1], names_match(decoded[0], decoded_names[1]));
        end
        else if (refill_one) begin
            taken = {1'b0, available[0]};
            next_valid = {available[0], 1'b1};
            next_head[1] = decoded[0];
            next_hazards[1] = decoded_hazards[0][{1'b0, issue[0]}];
            next_stuck[1] = stuck_flight[0] || (issue[0] && stuck_behind[0][0]);
            next_awaits[1] = awaits_flight[0] || (issue[0] && awaits_behind[0][0]);
            if (issue[0]) begin
                next_head[0] = head[1];
                next_hazards[0] = head1_hazards;
                next_stuck[0] = stuck_moved;
                next_awaits[0] = awaits_moved;
                next_pairing = pair_up(head[1], decoded[0], reads_head[0][1]);
            end
            else begin
                next_pairing = pair_up(head[0], decoded[0], reads_head[0][0]);
            end
        end
        next_swap = next_head[0].lane1 || (next_valid[1] && next_head[1].lane0 && !next_head[0].lane0);
    end

    function automatic logic [3:0] names_match(input uop_t older, input register_t [3:0] names);
        logic [3:0] result;
        for (int o = 0; o < 4; o++) begin
            result[o] = older.write && older.rd == names[o];
        end
        return result;
    endfunction

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            head_valid <= 2'b00;
        end
        else if (kill_front) begin
            head_valid <= 2'b00;
        end
        else begin
            head_valid <= next_valid;
        end
    end
    always_ff @(posedge clk) begin
        head <= next_head;
        head_hazards <= next_hazards;
        stuck <= next_stuck;
        awaits <= next_awaits;
        pairing <= next_pairing;
        swap <= next_swap;
        writes_port1 <= next_swap && next_head[0].write && !next_head[0].rd[5];
    end

    // ---- I ----
    logic store_room;
    logic fp_port_taken; // an fp_misc instruction issuing now would lose the f write port
    logic [1:0] ready;
    always_comb begin
        for (int k = 0; k < 2; k++) begin
            ready[k] = !stuck[k] && !(head[k].store && !store_room) && !(head[k].div && divide_pending) &&
                !(head[k].fp_div && fp_divide_pending) && !(head[k].fp_misc && head[k].rd[5] && fp_port_taken);
        end
    end
    logic alone;   // head[0] may issue
    logic together; // head[1] may go along
    assign alone = head_valid[0] && ready[0] && !(writes_port1 && port1_reserved);
    assign together = head_valid[1] && ready[1] && pairing.allowed && !(pairing.if_settled && awaits[0]) &&
        !port1_reserved;
    assign issue = {alone && together, alone};

    late_source_t late_source [2][2];
    bypass_t bypass [2][2];
    always_comb begin
        for (int k = 0; k < 2; k++) begin
            bypass[k][0] = head[k].use1 ? head_hazards[k][0].source : FROM_BASE;
            bypass[k][1] = head[k].use2 ? head_hazards[k][1].source : FROM_BASE;
            for (int o = 0; o < 2; o++) begin
                late_source[k][o] = KEEP;
                if (head_hazards[k][o].late && (o == 0 ? head[k].use1 : head[k].use2)) begin
                    late_source[k][o] = head_hazards[k][o].source == FROM_X1 ? LATE_Y1 :
                        head_hazards[k][o].load ? LATE_LOAD : LATE_Y0;
                end
            end
        end
        if (pairing.needs1) begin
            late_source[1][0] = LATE_PARTNER;
        end
        if (pairing.needs2) begin
            late_source[1][1] = LATE_PARTNER;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            r_valid <= 2'b00;
            x_valid <= 2'b00;
        end
        else begin
            r_valid[0] <= (swap ? issue[1] : issue[0]) && !kill_front;
            r_valid[1] <= (swap ? issue[0] : issue[1]) && !kill_front;
            x_valid <= r_valid & {2{!kill_front}};
        end
    end
    always_ff @(posedge clk) begin
        r_older1 <= swap;
        for (int l = 0; l < 2; l++) begin
            r_uop[l] <= head[swap ^ l[0]];
            r_bypass_a[l] <= bypass[swap ^ l[0]][0];
            r_bypass_b[l] <= bypass[swap ^ l[0]][1];
            r_late_a[l] <= late_source[swap ^ l[0]][0];
            r_late_b[l] <= late_source[swap ^ l[0]][1];
        end
        r_late[0] <= swap ? awaits[1] || pairing.needs1 || pairing.needs2 : awaits[0];
        r_late[1] <= swap ? awaits[0] : awaits[1] || pairing.needs1 || pairing.needs2;
    end

    // ---- R: operands ----
    logic [31:0] x_result [2];
    logic [31:0] y_alu [2];
    logic [31:0] load_value;
    logic [31:0] load_extended;
    logic [31:0] load_high;
    logic [31:0] w_result [2];
    logic [1:0] register_write;
    logic [4:0] register_write_address [2];
    logic [4:0] register_next_address [4];
    logic [31:0] register_read_data [4];
    tandem_regfile #(.WIDTH(32), .READ_PORTS(4)) registers (
        .clk(clk), .write(register_write), .write_address(register_write_address), .write_data(w_result),
        .next_address(register_next_address), .read_data(register_read_data)
    );
    assign register_next_address[0] = head[swap].rs1[4:0];
    assign register_next_address[1] = head[swap].rs2[4:0];
    assign register_next_address[2] = head[!swap].rs1[4:0];
    assign register_next_address[3] = head[!swap].rs2[4:0];

    function automatic logic [31:0] choose(
        input bypass_t source, input logic [31:0] base,
        input logic [31:0] x0, input logic [31:0] x1, input logic [31:0] y0, input logic [31:0] load,
        input logic [31:0] y1, input logic [31:0] w0, input logic [31:0] w1
    );
        case (source)
            FROM_X0: begin
                return x0;
            end

            FROM_X1: begin
                return x1;
            end

            FROM_Y0: begin
                return y0;
            end

            FROM_LOAD: begin
                return load;
            end

            FROM_Y1: begin
                return y1;
            end

            FROM_W0: begin
                return w0;
            end

            FROM_W1: begin
                return w1;
            end

            default: begin
                return base;
            end
        endcase
    endfunction

    logic [31:0] r_a [2];
    logic [31:0] r_b [2];
    // Kept in the fabric: synthesis would move lane 1's into the multiplier's DSP
    // blocks, and the bypass paths would end that far away.
    (* keep = "true" *) logic [31:0] x_a [2];
    (* keep = "true" *) logic [31:0] x_b [2];
    logic [31:0] x_offset;
    logic x_direct_match;
    slow_request_t slow_current;
    for (genvar l = 0; l < 2; l++) begin : operands
        logic [31:0] base_a;
        logic [31:0] base_b;
        assign base_a = r_uop[l].use1 ? register_read_data[2*l] : '0;
        assign base_b = r_uop[l].b_imm ? r_uop[l].imm : r_uop[l].use2 ? register_read_data[2*l+1] : '0;
        assign r_a[l] = choose(r_bypass_a[l], base_a, x_result[0], x_result[1], y_alu[0], load_value,
            y_alu[1], w_result[0], w_result[1]);
        assign r_b[l] = choose(r_bypass_b[l], base_b, x_result[0], x_result[1], y_alu[0], load_value,
            y_alu[1], w_result[0], w_result[1]);
    end
    always_ff @(posedge clk) begin
        x_uop <= r_uop;
        x_older1 <= r_older1;
        x_late <= r_late;
        x_late_a <= r_late_a;
        x_late_b <= r_late_b;
        x_a <= r_a;
        x_b <= r_b;
        x_offset <= r_uop[0].slow != SLOW_NONE ? '0 : r_uop[0].imm;
        x_direct_match <= r_uop[1].predicted && r_uop[1].predicted_target == r_uop[1].target;
        if (slow_active) begin
            // slow_unit uses the address path for an atomic's store.
            x_a[0] <= '0;
            x_offset <= slow_current.address;
        end
    end

    // ---- X ----
    logic [31:0] x_address;
    transfer_t x_transfer;
    logic [31:0] x_indirect;
    logic x_unusual;
    logic [1:0] x_pick [2];
    logic [1:0] y_pick [2];
    logic [31:0] y_a [2];
    logic [31:0] y_b [2];
    for (genvar l = 0; l < 2; l++) begin : early_alus
        tandem_alu #(.SELECT(0)) alu (
            .control(x_uop[l].alu), .a(x_a[l]), .b(x_b[l]), .picked(2'b00), .pick(x_pick[l]), .result(x_result[l])
        );
    end
    assign x_address = x_a[0] + x_offset;
    assign load_address = x_address[ADDRESS_W+2:3];

    tandem_branch_unit #(.JUMPS(1)) early_branch (
        .uop(x_uop[1]), .valid(x_valid[1] && (x_uop[1].jump || (x_uop[1].branch && !x_late[1])) && !kill_front),
        .direct_match(x_direct_match), .a(x_a[1]), .b(x_b[1]), .transfer(x_transfer),
        .indirect(x_indirect), .unusual(x_unusual)
    );

    logic [31:0] multiply_result;
    tandem_multiplier multiplier (
        .clk(clk), .valid(x_valid[1] && x_uop[1].write && x_uop[1].mul), .operation(x_uop[1].mul_op), .a(x_a[1]), .b(x_b[1]), .result(multiply_result)
    );

    logic [5:0] x_count;
    logic [5:0] y_count;
    tandem_count count (.operation(x_uop[1].mul_op), .a(x_a[1]), .result(x_count));

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            y_present <= 2'b00;
            early <= '0;
        end
        else begin
            y_present[0] <= x_valid[0] && !kill_front;
            y_present[1] <= x_valid[1] && !kill_front;
            early <= x_transfer;
        end
    end
    assign y_valid = {y_present[1], y_present[0] && !(early.redirect && y_older1)};
    logic [31:0] y_address; // memory address of lane 0
    logic [31:0] y_indirect;
    logic y_unusual;
    logic y_direct_match;
    always_ff @(posedge clk) begin
        y_uop <= x_uop;
        y_older1 <= x_older1;
        y_late_branch <= x_uop[1].branch && x_late[1];
        y_address <= x_address;
        y_indirect <= x_indirect;
        y_unusual <= x_unusual;
        y_direct_match <= x_direct_match;
        y_count <= x_count;
        y_pick <= x_pick;
        for (int l = 0; l < 2; l++) begin
            case (x_late_a[l])
                LATE_Y0: begin
                    y_a[l] <= y_alu[0];
                end

                LATE_Y1: begin
                    y_a[l] <= y_alu[1];
                end

                LATE_PARTNER: begin
                    y_a[l] <= x_result[1-l];
                end

                LATE_LOAD: begin
                    y_a[l] <= load_value;
                end

                default: begin
                    y_a[l] <= x_a[l];
                end
            endcase
            case (x_late_b[l])
                LATE_Y0: begin
                    y_b[l] <= y_alu[0];
                end

                LATE_Y1: begin
                    y_b[l] <= y_alu[1];
                end

                LATE_PARTNER: begin
                    y_b[l] <= x_result[1-l];
                end

                LATE_LOAD: begin
                    y_b[l] <= load_value;
                end

                default: begin
                    y_b[l] <= x_b[l];
                end
            endcase
        end
    end

    // ---- Y ----
    for (genvar l = 0; l < 2; l++) begin : late_alus
        logic [1:0] unused_pick;
        tandem_alu #(.SELECT(1)) alu (
            .control(y_uop[l].alu), .a(y_a[l]), .b(y_b[l]), .picked(y_pick[l]), .pick(unused_pick), .result(y_alu[l])
        );
    end

    transfer_t y_transfer;
    logic [31:0] unused_indirect;
    logic unused_unusual;
    tandem_branch_unit #(.JUMPS(0)) late_branch (
        .uop(y_uop[1]), .valid(y_valid[1] && y_late_branch && !kill_y), .direct_match(y_direct_match),
        .a(y_a[1]), .b(y_b[1]), .transfer(y_transfer), .indirect(unused_indirect), .unusual(unused_unusual)
    );

    // Memory access checks. An access outside RAM belongs to slow_unit.
    logic y_memory;
    logic x_misaligned;
    logic y_misaligned;
    logic y_in_ram;
    load_lanes_t y_lanes;
    slow_t y_slow_code;
    logic y_slow0;
    logic y_slow1;
    assign y_memory = y_uop[0].load || y_uop[0].store;
    always_ff @(posedge clk) begin
        y_in_ram <= x_address[31] && x_address[30:PC_W+1] == '0 && 32'(x_address[PC_W:0]) < RAM_BYTES;
        y_misaligned <= x_misaligned;
        y_lanes <= load_lanes(x_address[2:0], x_uop[0].size, x_uop[0].load_unsigned);
    end
    always_comb begin
        case (x_uop[0].size)
            2'd1: begin
                x_misaligned = x_address[0];
            end

            2'd2: begin
                x_misaligned = |x_address[1:0];
            end

            2'd3: begin
                x_misaligned = |x_address[2:0];
            end

            default: begin
                x_misaligned = 1'b0;
            end
        endcase
        y_slow_code = y_uop[0].slow;
        if (y_memory && y_misaligned) begin
            y_slow_code = SLOW_MISALIGNED;
        end
        else if (y_memory && !y_in_ram) begin
            y_slow_code = SLOW_BUS;
        end
    end
    assign y_slow0 = y_valid[0] && (y_uop[0].slow != SLOW_NONE || (y_memory && (y_misaligned || !y_in_ram)));
    assign y_slow1 = y_valid[1] && y_uop[1].jalr && y_unusual;

    // Store data in every lane that the size allows; the mask selects. The f
    // register arrives late and passes one selection by y_store_from. While
    // slow_unit is active, its data takes the place of the x register's.
    typedef struct packed {
        logic float_low;  // fsw, or the lower half of fsd
        logic float_high; // the upper half of fsd
    } store_from_t;
    store_from_t y_store_low;  // into bits 31:0
    store_from_t y_store_high; // into bits 63:32
    logic [31:0] slow_store_data;
    logic [31:0] y_integer_store;
    logic [63:0] y_float_store;
    logic [63:0] y_store_data;
    logic [7:0] y_store_mask;
    always_ff @(posedge clk) begin
        y_store_low.float_low <= x_uop[0].rs2[5] && !slow_active;
        y_store_low.float_high <= 1'b0;
        y_store_high.float_low <= x_uop[0].rs2[5] && x_uop[0].size == 2'd2 && !slow_active;
        y_store_high.float_high <= x_uop[0].rs2[5] && x_uop[0].size == 2'd3 && !slow_active;
    end
    always_comb begin
        case (y_uop[0].size)
            2'd0: begin
                y_integer_store = {4{y_b[0][7:0]}};
                y_store_mask = 8'h01 << y_address[2:0];
            end

            2'd1: begin
                y_integer_store = {2{y_b[0][15:0]}};
                y_store_mask = 8'h03 << {y_address[2:1], 1'b0};
            end

            2'd2: begin
                y_integer_store = y_b[0];
                y_store_mask = y_address[2] ? 8'hf0 : 8'h0f;
            end

            default: begin
                y_integer_store = y_b[0];
                y_store_mask = 8'hff;
            end
        endcase
        if (slow_active) begin
            y_integer_store = slow_store_data;
        end
        y_store_data = {
            choose_store(y_store_high, y_float_store, y_integer_store),
            choose_store(y_store_low, y_float_store, y_integer_store)
        };
    end

    function automatic logic [31:0] choose_store(
        input store_from_t from, input logic [63:0] float_value, input logic [31:0] integer_value
    );
        return ({32{from.float_low}} & float_value[31:0]) | ({32{from.float_high}} & float_value[63:32]) |
            ({32{!from.float_low && !from.float_high}} & integer_value);
    endfunction

    logic slow_push;
    logic push;
    logic [7:0] forward_hit;
    logic [63:0] forward_data;
    logic stores_empty;
    logic stores_sent;
    logic [1:0] pending_stores;
    assign push = (y_valid[0] && y_uop[0].store && !kill_y && !y_slow0) || slow_push;
    assign pending_stores = 2'(r_valid[0] && r_uop[0].store) + 2'(x_valid[0] && x_uop[0].store) +
        2'(y_valid[0] && y_uop[0].store);
    tandem_store_buffer #(.ADDRESS_W(ADDRESS_W)) store_buffer (
        .clk(clk), .n_rst(n_rst), .lookup_base(x_a[0]), .lookup_offset(x_offset), .push(push),
        .push_mask(slow_active ? slow_current.mask : y_store_mask),
        .push_data(y_store_data),
        .forward_hit(forward_hit), .forward_data(forward_data), .pending(pending_stores),
        .room(store_room), .empty(stores_empty), .sent(stores_sent), .memory_valid(store_valid),
        .memory_address(store_address), .memory_data(store_data), .memory_mask(store_mask),
        .memory_ready(store_ready), .landing(store_landing)
    );
    tandem_load_align load_align (
        .lanes(y_lanes), .memory_data(load_data), .forward_data(forward_data), .forward_hit(forward_hit),
        .value(load_value), .extended(load_extended), .high(load_high)
    );

    // ---- Dividers and floating point ----
    logic divide_start;
    logic divide_done;
    logic [4:0] unused_divide_rd;
    logic unused_divide_ready;
    logic [31:0] divide_result;
    assign divide_start = y_valid[1] && y_uop[1].div && y_uop[1].write && !kill_y;
    tandem_divider divider (
        .clk(clk), .n_rst(n_rst), .start(divide_start), .ready(unused_divide_ready), .operation(y_uop[1].mul_op),
        .rd(y_uop[1].rd[4:0]), .a(y_a[1]), .b(y_b[1]), .done(divide_done), .taken(divide_taken),
        .done_rd(unused_divide_rd), .result(divide_result)
    );

    logic w_float_load;
    logic [31:0] w_high;
    logic [4:0] w_rd [2];
    logic fp_integer_valid;
    logic [4:0] fp_integer_rd;
    logic [31:0] fp_integer_result;
    logic [4:0] raised;
    logic fp_idle;
    logic fp_written;
    tandem_fpu fpu (
        .clk(clk), .n_rst(n_rst), .r_short(r_valid[1] && r_uop[1].fp_misc && r_uop[1].rd[5]),
        .x_fused(x_valid[1] && x_uop[1].fp && !x_uop[1].fp_misc && !x_uop[1].fp_div), .x_rs1(x_uop[1].rs1[4:0]), .x_rs2(x_uop[1].rs2[4:0]),
        .x_store_rs2(x_uop[0].rs2[4:0]), .y_valid(y_valid[1] && y_uop[1].fp && !kill_y),
        .y_misc(y_uop[1].fp_misc), .y_divide(y_uop[1].fp_div), .y_float_result(y_uop[1].rd[5]),
        .y_control(y_uop[1].fpc), .y_rs3(y_uop[1].rs3[4:0]), .y_rd(y_uop[1].rd[4:0]), .y_integer(y_a[1]),
        .y_store_data(y_float_store), .f1_kill(w_kill[1]),
        .y_load(y_valid[0] && y_uop[0].load && y_uop[0].rd[5]), .y_load_older(!y_older1),
        .y_load_rd(y_uop[0].rd[4:0]), .load_write(w_float_load && !w_kill[0]), .load_rd(w_rd[0]),
        .load_data({w_high, w_result[0]}), .port_taken(fp_port_taken),
        .divide_finished(fp_divide_finished),
        .integer_valid(fp_integer_valid), .integer_rd(fp_integer_rd), .integer_result(fp_integer_result),
        .raised(raised), .written(fp_written), .idle(fp_idle)
    );

    // Lane 0's write port serves a division or slow_unit when lane 0 does not
    // write in the next cycle.
    logic port_free;
    logic slow_result_valid;
    register_t slow_result_rd;
    logic [63:0] slow_result_data;
    assign port_free = !(y_valid[0] && y_uop[0].write);
    assign divide_taken = divide_done && port_free && !slow_result_valid;

    // ---- W ----
    logic [1:0] w_retires;
    logic [1:0] w_write;
    logic w_completion;     // lane 0's port carries a quotient or a slow result
    logic [31:0] w_data [2];
    logic [1:0] retired;
    slow_request_t w_request;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            w_retires <= 2'b00;
            w_write <= 2'b00;
            w_completion <= 1'b0;
            w_float_load <= 1'b0;
            late_q <= '0;
            slow_raw <= 1'b0;
            retired <= 2'd0;
        end
        else begin
            w_retires[0] <= y_valid[0] && !kill_y && !y_slow0;
            w_retires[1] <= y_valid[1] && !kill_y && !y_slow1;
            w_write[0] <= y_valid[0] && !kill_y && !y_slow0 && y_uop[0].write && !y_uop[0].rd[5];
            w_write[1] <= y_valid[1] && !kill_y && !y_slow1 && y_uop[1].write && !y_uop[1].rd[5] &&
                !y_uop[1].div && !y_uop[1].fp;
            w_completion <= divide_taken || (slow_result_valid && port_free && !slow_result_rd[5]);
            w_float_load <= (y_valid[0] && !kill_y && !y_slow0 && y_uop[0].load && y_uop[0].rd[5]) ||
                (slow_result_valid && port_free && slow_result_rd[5]);
            late_q <= y_transfer;
            slow_raw <= (y_slow0 || y_slow1) && !kill_y;
            retired <= 2'(w_retires[0] && !w_kill[0]) + 2'(w_retires[1] && !w_kill[1]);
        end
    end
    assign late_redirect_raw = late_q.redirect;
    always_ff @(posedge clk) begin
        w_older1 <= y_older1;
        w_slow_from1 <= !y_slow0;
        w_rd[1] <= y_uop[1].rd[4:0];
        // Lane 1's port combines its sources, of which all but one are zero.
        w_data[1] <= '0;
        if (y_valid[1] && y_uop[1].write && y_uop[1].alu_result) begin
            w_data[1] <= y_alu[1];
        end
        else if (y_valid[1] && y_uop[1].write && y_uop[1].count) begin
            w_data[1] <= 32'(y_count);
        end
        if (!port_free) begin
            w_rd[0] <= y_uop[0].rd[4:0];
            w_data[0] <= y_uop[0].load ? load_extended : y_alu[0];
            w_high <= load_high;
        end
        else if (slow_result_valid) begin
            w_rd[0] <= slow_result_rd[4:0];
            w_data[0] <= slow_result_data[31:0];
            w_high <= slow_result_data[63:32];
        end
        else begin
            w_rd[0] <= divide_rd;
            w_data[0] <= divide_result;
        end

        w_request.code <= y_slow0 ? y_slow_code : SLOW_FAR_BRANCH;
        w_request.pc <= y_slow0 ? y_uop[0].pc : y_uop[1].pc;
        // slow_unit only needs to recognize the jalr from lane 1.
        w_request.instruction <= y_slow0 ? y_uop[0].imm : 32'h00000067;
        w_request.a <= y_a[0];
        w_request.b <= y_memory ? y_store_data : {32'b0, y_b[0]};
        w_request.address <= y_slow0 ? y_address : y_indirect;
        w_request.mask <= y_store_mask;
        w_request.in_ram <= y_in_ram;
        w_request.store <= y_uop[0].store && y_slow0;
        w_request.size <= y_uop[0].size;
        w_request.load_unsigned <= y_uop[0].load_unsigned;
        if (y_slow0) begin
            w_request.rd <= y_uop[0].write ? y_uop[0].rd : '0;
            w_request.ras <= y_uop[0].ras;
        end
        else begin
            w_request.rd <= y_uop[1].write ? y_uop[1].rd : '0;
            w_request.ras <= y_uop[1].ras;
        end
    end
    assign w_result[0] = w_data[0];
    assign w_result[1] = w_data[1] | multiply_result | fp_integer_result;
    assign register_write[0] = (w_write[0] && !w_kill[0]) || w_completion;
    assign register_write[1] = (w_write[1] && !w_kill[1]) || fp_integer_valid;
    assign register_write_address[0] = w_rd[0];
    assign register_write_address[1] = fp_integer_valid ? fp_integer_rd : w_rd[1];

    // ---- Slow operations ----
    logic slow_read;
    logic slow_completed;
    logic slow_trapped;
    logic [31:0] slow_cause;
    logic [31:0] slow_next_pc;
    logic slow_waiting;
    tandem_slow_unit #(.HART_ID(HART_ID), .RESET_PC(RESET_PC), .EXTENSIONS(EXTENSIONS)) slow_unit (
        .clk(clk), .n_rst(n_rst), .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .start(slow_start), .request(w_request), .active(slow_active), .current(slow_current),
        .restart(restart), .result_valid(slow_result_valid), .result_rd(slow_result_rd),
        .result_data(slow_result_data), .result_ready(port_free), .stores_empty(stores_empty),
        .stores_sent(stores_sent), .fp_idle(fp_idle), .fetch_idle(fetch_idle),
        .fetch_invalidate(fetch_invalidate), .lock(lock), .locked(locked), .read_request(slow_read),
        .read_ready(fill_ready), .read_valid(fill_data_valid), .read_data(fill_data),
        .store_push(slow_push), .store_data(slow_store_data), .observed_write(observed_write),
        .observed_address(observed_address), .observed_mask(observed_mask), .bus_read(data_read),
        .bus_write(data_write), .bus_wait(data_wait), .bus_error(data_error), .bus_read_data(data_read_data),
        .retired(retired), .raised(raised), .fp_written(fp_written), .fp_off(fp_off), .frm(frm),
        .interrupt(interrupt), .completed(slow_completed), .trapped(slow_trapped), .trap_cause(slow_cause),
        .next_pc(slow_next_pc), .waiting(slow_waiting)
    );
    assign data_address = {slow_current.address[31:3], 3'b000};
    assign data_write_data = slow_current.b;
    assign data_mask = slow_current.mask;

    // ---- Second port of the memory copy and the ROM channel ----
    // slow_unit reads only while fetch is idle, so a response needs no tag.
    logic rom_valid;
    logic [63:0] rom_data;
    assign fill_valid = slow_read || (fetch_fill_request && fetch_fill_address[PC_W-1]);
    assign fill_address = slow_read ? slow_current.address[ADDRESS_W+2:3] : fetch_fill_address[ADDRESS_W:1];
    assign instruction_read = fetch_fill_request && !fetch_fill_address[PC_W-1];
    assign instruction_address = full_pc({fetch_fill_address, 1'b0});
    assign fetch_fill_ready = fetch_fill_address[PC_W-1] ? fill_ready : !instruction_wait;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            rom_valid <= 1'b0;
        end
        else begin
            rom_valid <= instruction_read && !instruction_wait;
        end
    end
    always_ff @(posedge clk) begin
        rom_data <= instruction_data;
    end
    assign fetch_fill_valid = rom_valid || (fill_data_valid && !fetch_idle);
    assign fetch_fill_data = rom_valid ? rom_data : fill_data;

`ifdef SYNTHESIS
    assign report.retired = '0;
    assign halted = 1'b0;
    assign flushed = 1'b0;
`else
    logic [63:0] y_load_word;
    datapath_report_pkg::retirement_t [1:0] records;
    always_comb begin
        for (int b = 0; b < 8; b++) begin
            y_load_word[8*b +: 8] = forward_hit[b] ? forward_data[8*b +: 8] : load_data[8*b +: 8];
        end
        report.retired = '0;
        report.retired[1:0] = records;
    end
    tandem_reporter reporter (
        .clk(clk), .n_rst(n_rst), .y_uop(y_uop), .y_a(y_a), .y_b(y_b), .y_address(y_address),
        .y_load_word(y_load_word), .y_store_data(y_store_data), .y_store_mask(y_store_mask),
        .y_older1(y_older1), .w_retires(w_retires & ~w_kill), .w_result(w_result), .w_long(w_completion),
        .w_long_rd(w_rd[0]), .w_fp_integer(fp_integer_valid), .w_fp_integer_rd(fp_integer_rd), .slow_start(slow_start), .slow_from1(w_slow_from1), .slow_current(slow_current),
        .slow_result(slow_result_valid && port_free), .slow_result_data(slow_result_data[31:0]),
        .slow_read((data_read && !data_wait) || (slow_active && fetch_idle && fill_data_valid)),
        .slow_read_word(data_read ? data_read_data : fill_data),
        .slow_write(slow_push || (data_write && !data_wait)),
        .slow_write_word(slow_push ? {2{slow_store_data}} : data_write_data),
        .completed(slow_completed), .trapped(slow_trapped), .trap_pc(slow_unit.mepc), .trap_cause(slow_cause),
        .next_pc(slow_next_pc), .waiting(slow_waiting), .interrupts_disabled(slow_unit.csr.enable == '0),
        .stores_empty(stores_empty), .retired(records), .halted(halted), .flushed(flushed)
    );
`endif
endmodule
