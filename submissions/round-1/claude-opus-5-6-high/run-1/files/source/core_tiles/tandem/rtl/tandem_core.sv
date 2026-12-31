`include "tandem_pkg.vh"
`include "fpu_pkg.vh"

// Tandem: an in-order RV32IMAFD_Zicond_Zba_Zbb_Zbs hart that issues up to two
// instructions per cycle.
//
//   P   take one or two instructions from the buffer and assign their lanes
//   D   decode, read registers, locate the producers of operands still in flight
//   R   wait for operands, bypass, issue
//   E1  ALU, address, early branches, FPU stage 1
//   E2  RAM data
//   E3  second ALU for operands that E1 lacked, late branches
//   W   commit
//
// An instruction waits only in R. From E1 on, every stage advances each cycle,
// and an instruction that cannot complete is marked with a redo that flushes the
// pipeline when it reaches W and fetches it again. Flush priority follows age:
// W, then the system unit (which runs with the pipeline empty), then E1. Lane A
// executes memory operations and JALR, lane B multiplication, bit counts and
// floating point; a_older tells which lane holds the earlier instruction.
//
// The RAM port reads ram_address at the clock edge and returns the doubleword
// in the next cycle. store and landed follow load_store_unit; landed_failed
// marks a conditional store that lost its reservation. The instruction and
// device ports hold a request until its ack.
module tandem_core #(
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [31:0] HART_ID = 0,
    parameter logic [25:0] EXTENSIONS = 0,
    parameter logic [31:0] RAM_BASE = 32'h80000000,
    parameter logic [31:0] RAM_BYTES = 32'h20000,
    parameter logic [31:0] ROM_BASE = 0,
    parameter logic [31:0] ROM_BYTES = 32'h1000
) (
    input logic clk,
    input logic n_rst,
    output logic [17:3] ram_address,
    output logic ram_read,
    input logic [63:0] ram_data,
    output tandem_pkg::store_t store,
    input logic landed,
    input logic landed_failed,
    output logic rom_request,
    output logic [31:3] rom_address,
    input logic rom_ack,
    input logic rom_error,
    input logic [63:0] rom_data,
    output logic device_request,
    output logic device_write,
    output logic [31:0] device_address,
    output logic [31:0] device_write_data,
    output logic [3:0] device_mask,
    input logic device_ack,
    input logic device_error,
    input logic [31:0] device_read_data,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    output logic waiting_masked, // in WFI with every interrupt disabled
    output logic stores_empty
);
    import tandem_pkg::*;
    import fpu_pkg::*;

    typedef struct packed {
        logic valid;
        logic alone; // for the system unit
        logic interrupt; // take an interrupt before this instruction
        logic fault;
        logic assist;
        logic [31:0] instruction;
        predecode_t pre;
        logic [31:2] pc;
    } issue_t;

    // Operand multiplexer of R, in the order of arrival of its inputs. early
    // is {W rather than E3, lane}.
    typedef enum logic [1:0] {
        MIDDLE_HELD, // registers, immediate or PC
        MIDDLE_EARLY,
        MIDDLE_A2,
        MIDDLE_B2
    } middle_t;

    typedef enum logic [1:0] {
        LAST_MIDDLE,
        LAST_A1,
        LAST_B1,
        LAST_LOAD
    } last_t;

    typedef struct packed {
        logic [1:0] early;
        middle_t middle;
        last_t last;
    } bypass_t;

    // Operand multiplexer at the end of E2, for the ALUs of E3.
    typedef enum logic [2:0] {
        SETTLED_HELD,
        SETTLED_A3,
        SETTLED_B3,
        SETTLED_VALUE_A,
        SETTLED_VALUE_B,
        SETTLED_COMPARE, // the floating-point comparison of the same packet
        SETTLED_A2, // the early ALUs of the same packet
        SETTLED_B2
    } settled_t;

    typedef enum logic [1:0] {
        CAPTURE_SETTLED,
        CAPTURE_LATE_A, // the late ALUs
        CAPTURE_LATE_B,
        CAPTURE_LOAD // the word load of the same packet
    } last_capture_t;

    typedef struct packed {
        settled_t settled;
        last_capture_t last;
    } capture_t;

    typedef struct packed {
        fp_op_t op;
        logic is_double;
        logic source_double;
        logic is_unsigned;
        logic negate_product;
        logic negate_addend;
        logic needs_encoding; // reads IEEE encodings
        logic is_long;
    } fp_control_t;

    // Where an operand comes from when it was missing at issue.
    typedef struct packed {
        logic same; // result that the other lane has at the end of E2
        logic [1:0] stage; // E1 or E2, at the end of which it is captured; 0 when not missing
        logic from_w; // the producer has reached W by then, not E3
        logic lane;
    } missing_t;

    typedef struct packed {
        logic valid;
        logic late; // executes in the ALU of E3
        execute_t x;
        logic [31:0] instruction;
        logic [31:2] pc;
        logic [4:0] rd;
        logic writes_rd;
        logic writes_fd;
        ready_t ready;
        missing_t missing_1;
        missing_t missing_2;
        redo_t redo;
        logic long_op; // holds the long unit
        logic system; // result of the system unit
    } lane_t;

    // Fetch: address, instruction cache and buffer.
    redirect_t redirect;
    redirect_t held_redirect; // every restart but that of a late branch
    train_t train;
    logic [1:0] take;
    logic [1:0] head_valid;
    slot_t [1:0] head;
    logic head_pair;
    block_t [1:0] head_block;
    logic [BLOCK_ID_W-1:0] d_block_id; // of the packet's control transfer
    prediction_t d_prediction;
    logic refill_request;
    logic refill_ram;
    logic [31:3] refill_address;
    logic refill_accept;
    logic refill_valid;
    logic refill_error;
    logic [63:0] refill_data;
    logic invalidate;
    logic invalidate_busy;
    fetch_unit #(
        .RESET_PC(RESET_PC), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES), .ROM_BASE(ROM_BASE), .ROM_BYTES(ROM_BYTES)
    ) fetch (
        .clk(clk), .n_rst(n_rst), .redirect(redirect), .train(train),
        .invalidate(invalidate), .busy(invalidate_busy),
        .refill_request(refill_request), .refill_ram(refill_ram), .refill_address(refill_address),
        .refill_accept(refill_accept), .refill_valid(refill_valid), .refill_error(refill_error), .refill_data(refill_data),
        .take(take), .valid(head_valid), .head(head), .pair(head_pair), .head_block(head_block),
        .prediction_id(d_block_id), .taken_prediction(d_prediction)
    );

    // Pipeline registers.
    issue_t d_a;
    issue_t d_b;
    logic d_a_older;
    control_t d_control; // valid, lane_b, predicted and block
    logic [1:0] d_same_a; // source takes the result of the other lane's older instruction
    logic [1:0] d_same_b;
    issue_t r_a;
    issue_t r_b;
    logic r_a_older;
    control_t r_control; // valid, lane_b, predicted and block; R computes the rest
    fp_source_t r_fs1; // of lane B
    fp_source_t r_fs2;
    fp_source_t r_fx; // of the lane that uses the third floating-point operand
    lane_t e1_a;
    lane_t e1_b;
    lane_t e2_a;
    lane_t e2_b;
    lane_t e3_a;
    lane_t e3_b;
    lane_t w_a;
    lane_t w_b;
    logic a_older_1;
    logic a_older_2;
    logic a_older_3;
    logic a_older_w;
    control_t control_1;
    control_t control_2;
    control_t control_3;
    logic wrong_1; // the early control transfer in E1 was mispredicted
    logic flush_2; // the same, one cycle later, while redirect restarts fetch
    logic flush_w;
    logic flush;
    logic system_done;
    logic system_trapped;
    logic system_restart;
    logic issue_a;
    logic issue_b;
    logic r_ready; // R is empty in the next cycle
    lane_t issued_a;
    lane_t issued_b;
    logic is_long;
    logic float_off;
    logic [2:0] rounding;
    logic interrupt;

    // D: decode, register read and choice of bypasses.
    // A redo returns here through the buffer; resume applies to its instruction.
    redo_t resume;
    logic [1:0] float_illegal;
    logic may_pair; // no redo pending, and mstatus.FS and frm allow every floating-point instruction
    logic pairing;
    logic swap; // the older instruction goes to lane B
    issue_t [1:0] decoded;
    assign flush = flush_2 || flush_w || system_restart;

    // Producer of register source among the instructions ahead of D, as the
    // consumer will see it in the next cycle, when each has moved one stage on.
    function automatic int_source_t locate(input logic uses, input logic [4:0] source);
        int_source_t s;
        s = '0;
        s.has = 1'b1;
        s.can = 1'b1;
        if (uses) begin
            if (r_a.valid && r_a.pre.writes_rd && r_a.instruction[11:7] == source) begin
                s = '{same: 1'b0, stage: 3'd1, lane: 1'b0, ready: issued_a.ready,
                    has: issued_a.ready == READY_E1, can: !(issued_a.late && x_a.min_max)};
            end
            else if (r_b.valid && r_b.pre.writes_rd && r_b.instruction[11:7] == source) begin
                s = '{same: 1'b0, stage: 3'd1, lane: 1'b1, ready: issued_b.ready,
                    has: issued_b.ready == READY_E1, can: !(r_b.pre.is_float ? r_b.pre.ready == READY_W : issued_b.late && x_b.min_max)};
            end
            else if (e1_a.valid && e1_a.writes_rd && e1_a.rd == source) begin
                s = '{same: 1'b0, stage: 3'd2, lane: 1'b0, ready: e1_a.ready,
                    has: e1_a.ready inside {READY_E1, READY_E2}, can: 1'b1};
            end
            else if (e1_b.valid && e1_b.writes_rd && e1_b.rd == source) begin
                s = '{same: 1'b0, stage: 3'd2, lane: 1'b1, ready: e1_b.ready,
                    has: e1_b.ready inside {READY_E1, READY_E2}, can: 1'b1};
            end
            else if (e2_a.valid && e2_a.writes_rd && e2_a.rd == source) begin
                s = '{same: 1'b0, stage: 3'd3, lane: 1'b0, ready: e2_a.ready,
                    has: e2_a.ready != READY_W, can: 1'b1};
            end
            else if (e2_b.valid && e2_b.writes_rd && e2_b.rd == source) begin
                s = '{same: 1'b0, stage: 3'd3, lane: 1'b1, ready: e2_b.ready,
                    has: e2_b.ready != READY_W, can: 1'b1};
            end
            else if (e3_a.valid && e3_a.writes_rd && e3_a.rd == source) begin
                s = '{same: 1'b0, stage: 3'd4, lane: 1'b0, ready: e3_a.ready,
                    has: 1'b1, can: 1'b1};
            end
            else if (e3_b.valid && e3_b.writes_rd && e3_b.rd == source) begin
                s = '{same: 1'b0, stage: 3'd4, lane: 1'b1, ready: e3_b.ready,
                    has: 1'b1, can: 1'b1};
            end
        end
        return s;
    endfunction

    // Lane A writes a floating-point register only by a load. A long operation
    // is left out: issue checks its destination separately.
    //
    // An arithmetic or load result can enter E1 in unpacked form one cycle
    // before its encoding can be read, if the consumer reads the same format
    // and not the encoding. A third operand is read in E2.
    function automatic fp_source_t locate_float(
        input logic uses, input logic [4:0] source, input logic third, input logic encoding, input logic is_double
    );
        fp_source_t s;
        s = '0;
        s.has = 1'b1;
        if (uses) begin
            if (r_a.valid && r_a.pre.writes_fd && r_a.instruction[11:7] == source) begin
                s = '{stage: 3'd1, from_load: 1'b1, is_double: r_a.instruction[12],
                    has: third};
            end
            else if (r_b.valid && r_b.pre.writes_fd && !is_long && r_b.instruction[11:7] == source) begin
                s = '{stage: 3'd1, from_load: 1'b0, is_double: r_b.instruction[25],
                    has: 1'b0};
            end
            else if (e1_a.valid && e1_a.writes_fd && e1_a.rd == source) begin
                s = '{stage: 3'd2, from_load: 1'b1, is_double: e1_a.x.size[0],
                    has: third || (!encoding && e1_a.x.size[0] == is_double)};
            end
            else if (e1_b.valid && e1_b.writes_fd && !e1_b.long_op && e1_b.rd == source) begin
                s = '{stage: 3'd2, from_load: 1'b0, is_double: e1_b.instruction[25],
                    has: 1'b0};
            end
            else if (e2_a.valid && e2_a.writes_fd && e2_a.rd == source) begin
                s = '{stage: 3'd3, from_load: 1'b1, is_double: e2_a.x.size[0],
                    has: 1'b1};
            end
            else if (e2_b.valid && e2_b.writes_fd && !e2_b.long_op && e2_b.rd == source) begin
                s = '{stage: 3'd3, from_load: 1'b0, is_double: e2_b.instruction[25],
                    has: third};
            end
            else if (e3_a.valid && e3_a.writes_fd && e3_a.rd == source) begin
                s = '{stage: 3'd4, from_load: 1'b1, is_double: e3_a.x.size[0],
                    has: 1'b1};
            end
            else if (e3_b.valid && e3_b.writes_fd && !e3_b.long_op && e3_b.rd == source) begin
                s = '{stage: 3'd4, from_load: 1'b0, is_double: e3_b.instruction[25],
                    has: third || (!encoding && e3_b.instruction[25] == is_double)};
            end
            else if (w_b.valid && w_b.writes_fd && !w_b.long_op && w_b.rd == source) begin
                s = '{stage: 3'd5, from_load: 1'b0, is_double: w_b.instruction[25],
                    has: 1'b1};
            end
        end
        return s;
    endfunction

    // P: pairing and lanes.
    // The CSRs change only with the pipeline empty, several cycles before the
    // next instruction reaches P.
    logic no_float;
    logic bad_rounding;
    always_ff @(posedge clk) begin
        no_float <= float_off;
        bad_rounding <= rounding > 3'd4;
    end

    logic d_ready; // D is empty in the next cycle
    always_comb begin
        for (int i = 0; i < 2; i++) begin
            float_illegal[i] = (head[i].pre.is_float && no_float) || (head[i].pre.dynamic_rm && bad_rounding);
            decoded[i] = '0;
            decoded[i].instruction = head[i].instruction;
            decoded[i].pre = head[i].pre;
            decoded[i].pc = {head_block[i].pc, head[i].position};
            decoded[i].fault = head[i].fault;
            decoded[i].alone = head[i].pre.place == PLACE_ALONE || float_illegal[i];
            decoded[i].pre.illegal = head[i].pre.illegal || float_illegal[i];
        end
        decoded[0].alone = decoded[0].alone || resume == REDO_ALONE;
        decoded[0].assist = resume == REDO_ASSIST;
        pairing = head_valid[1] && head_pair && may_pair;
        swap = (head[0].pre.place == PLACE_B && !decoded[0].alone) || (pairing && head[1].pre.place == PLACE_A);
        d_ready = !(d_a.valid || d_b.valid) || r_ready;
        if (!d_ready || redirect.valid || !head_valid[0]) begin
            take = 2'd0;
        end
        else begin
            take = pairing ? 2'd2 : 2'd1;
        end
    end

    logic pick; // the instruction of the pair that goes to lane A
    logic use_control_1; // the younger instruction is the packet's control transfer
    logic [1:0] depends; // sources of the younger instruction that the older one produces
    assign pick = swap;
    assign use_control_1 = pairing && head[1].pre.control;
    assign depends[0] = pairing && head[0].pre.writes_rd && head[1].pre.uses_rs1 &&
        head[0].instruction[11:7] == head[1].instruction[19:15];
    assign depends[1] = pairing && head[0].pre.writes_rd && head[1].pre.uses_rs2 &&
        head[0].instruction[11:7] == head[1].instruction[24:20];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            d_a <= '0;
            d_b <= '0;
            d_control <= '0;
        end
        else begin
            if (d_ready) begin
                d_a <= decoded[pick];
                d_b <= decoded[!pick];
                d_a.valid <= take != '0 && (pairing || !swap);
                d_b.valid <= take != '0 && (pairing || swap);
                d_control.valid <= take != '0 && (use_control_1 || (head[0].pre.control && !decoded[0].alone));
                d_control.lane_b <= use_control_1 ? !swap : swap;
                d_control.block <= use_control_1 ? head_block[1] : head_block[0];
            end
            if (flush || redirect.valid) begin
                d_a.valid <= 1'b0;
                d_b.valid <= 1'b0;
                d_control.valid <= 1'b0;
            end
        end
    end
    // The packet's control transfer, or the only instruction of a packet without
    // one, was predicted taken.
    logic d_predicted;
    assign d_predicted = d_prediction.taken &&
        d_prediction.taken_position == (d_control.lane_b ? d_b.pc[3:2] : d_a.pc[3:2]);
    always_ff @(posedge clk) begin
        if (d_ready) begin
            d_block_id <= use_control_1 ? head[1].block : head[0].block;
            d_a_older <= pairing ? !swap : 1'b1;
            d_same_a <= swap ? depends : '0;
            d_same_b <= swap ? '0 : depends;
        end
    end

    // Moves an operand's producer on by one stage.
    function automatic int_source_t follow(input int_source_t s, input logic other_issues, input logic other_lane, input lane_t other);
        int_source_t next;
        next = s;
        if (s.same) begin
            if (other_issues) begin
                next.same = 1'b0;
                next.stage = 3'd1;
                next.lane = other_lane;
                next.ready = other.ready;
                next.has = other.ready == READY_E1;
                next.can = !(other.late && other.x.min_max);
            end
        end
        else begin
            next.has = s.stage == 3'd0 || s.stage >= {1'b0, s.ready};
            next.can = 1'b1;
            next.stage = s.stage == 3'd0 || s.stage == 3'd4 ? 3'd0 : s.stage + 3'd1;
        end
        return next;
    endfunction

    function automatic fp_source_t follow_float(
        input fp_source_t s, input logic third, input logic encoding, input logic is_double
    );
        fp_source_t next;
        logic direct;
        direct = third || (!encoding && s.is_double == is_double);
        next = s;
        case (s.stage)
            3'd1: begin
                next.has = s.from_load && direct;
            end

            3'd2: begin
                next.has = s.from_load || third;
            end

            3'd3: begin
                next.has = s.from_load || direct;
            end

            default: begin
                next.has = 1'b1;
            end
        endcase
        next.stage = s.stage == 3'd0 || s.stage == (s.from_load ? 3'd4 : FP_WRITE) ? 3'd0 : s.stage + 3'd1;
        return next;
    endfunction

    // Source of an operand for its first cycle in R.
    function automatic int_source_t find(input logic same, input ready_t ready, input int_source_t located);
        int_source_t s;
        s = located;
        if (same) begin
            s = '0;
            s.same = 1'b1;
            s.ready = ready;
            s.can = 1'b1;
        end
        return s;
    endfunction

    // Bypass controls for the cycle in which a source is s.
    function automatic bypass_t choose(input int_source_t s);
        bypass_t c;
        c.early = {s.stage[2], s.lane};
        c.middle = MIDDLE_HELD;
        c.last = LAST_MIDDLE;
        case (s.stage)
            3'd1: begin
                c.last = s.lane ? LAST_B1 : LAST_A1;
            end

            3'd2: begin
                c.middle = s.lane ? MIDDLE_B2 : MIDDLE_A2;
                if (s.ready == READY_E2) begin
                    c.last = LAST_LOAD;
                end
            end

            3'd3, 3'd4: begin
                c.middle = MIDDLE_EARLY;
            end

            default: begin
            end
        endcase
        return c;
    endfunction

    // Sources and register numbers by operand: a1, a2, b1, b2.
    int_source_t [3:0] r_source;
    int_source_t [3:0] next_source;
    bypass_t [3:0] r_bypass;
    logic [3:0][4:0] d_register;
    logic [3:0][4:0] r_register;
    logic [3:0] d_uses;
    logic [3:0] r_uses;
    always_comb begin
        d_register = {d_b.instruction[24:20], d_b.instruction[19:15], d_a.instruction[24:20], d_a.instruction[19:15]};
        r_register = {r_b.instruction[24:20], r_b.instruction[19:15], r_a.instruction[24:20], r_a.instruction[19:15]};
        d_uses = {d_b.pre.uses_rs2, d_b.pre.uses_rs1, d_a.pre.uses_rs2, d_a.pre.uses_rs1};
        r_uses = {r_b.pre.uses_rs2, r_b.pre.uses_rs1, r_a.pre.uses_rs2, r_a.pre.uses_rs1};
        for (int i = 0; i < 4; i++) begin
            if (!r_ready) begin
                next_source[i] = follow(r_source[i], i < 2 ? issue_b : issue_a, i < 2, i < 2 ? issued_b : issued_a);
            end
            else if (i < 2) begin
                next_source[i] = find(d_same_a[i%2], d_b.pre.ready, locate(d_uses[i], d_register[i]));
            end
            else begin
                next_source[i] = find(d_same_b[i%2], d_a.pre.ready, locate(d_uses[i], d_register[i]));
            end
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            r_source <= '0;
            r_bypass <= '0;
        end
        else begin
            r_source <= next_source;
            for (int i = 0; i < 4; i++) begin
                r_bypass[i] <= choose(next_source[i]);
            end
        end
    end

    // Decoding.
    execute_t d_x_a;
    execute_t d_x_b;
    execute_t x_a;
    execute_t x_b;
    logic [31:0] immediate_a;
    logic [31:0] immediate_b;
    logic [11:0] d_offset_a;
    logic [11:0] offset_a;
    logic [31:0] branch_offset_a;
    logic [31:0] branch_offset_b;
    logic [31:2] link_a;
    logic [31:2] link_b;
    assign link_a = d_a.pc + 30'd1;
    assign link_b = d_b.pc + 30'd1;
    execute_decoder decode_a (
        .instruction(d_a.instruction), .link(link_a), .control(d_x_a),
        .immediate(immediate_a), .offset(d_offset_a), .branch_offset(branch_offset_a)
    );
    execute_decoder decode_b (
        .instruction(d_b.instruction), .link(link_b), .control(d_x_b),
        .immediate(immediate_b), .offset(), .branch_offset(branch_offset_b)
    );
    fp_control_t d_fp;
    fp_control_t r_fp;
    fp_decoder decode_float (
        .instruction(d_b.instruction), .assist(d_b.assist), .op(d_fp.op), .is_double(d_fp.is_double),
        .source_double(d_fp.source_double), .is_unsigned(d_fp.is_unsigned), .negate_product(d_fp.negate_product),
        .negate_addend(d_fp.negate_addend), .needs_encoding(d_fp.needs_encoding), .is_long(d_fp.is_long)
    );
    assign is_long = r_b.pre.is_float && r_fp.is_long;

    // The control transfer's own fields, whichever lane it is in.
    logic [31:0] control_instruction;
    logic [31:0] control_offset;
    logic [31:0] control_pc;
    logic [31:2] control_link;
    always_ff @(posedge clk) begin
        if (r_ready) begin
            x_a <= d_x_a;
            x_b <= d_x_b;
            offset_a <= d_offset_a;
            r_fp <= d_fp;
            control_instruction <= d_control.lane_b ? d_b.instruction : d_a.instruction;
            control_offset <= d_control.lane_b ? branch_offset_b : branch_offset_a;
            control_pc <= {d_control.lane_b ? d_b.pc : d_a.pc, 2'b00};
            control_link <= d_control.lane_b ? link_b : link_a;
        end
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            r_a <= '0;
            r_b <= '0;
            r_control <= '0;
        end
        else begin
            if (r_ready) begin
                r_a <= d_a;
                r_b <= d_b;
                r_control <= d_control;
                r_control.predicted <= d_predicted;
                r_control.prediction <= d_prediction;
                if (interrupt && (d_a.valid || d_b.valid)) begin
                    // The system unit takes the interrupt before the oldest instruction.
                    r_a.valid <= 1'b1;
                    r_a.alone <= 1'b1;
                    r_a.interrupt <= 1'b1;
                    r_a.pc <= d_a.valid && d_a_older ? d_a.pc : d_b.pc;
                    r_b.valid <= 1'b0;
                    r_control.valid <= 1'b0;
                end
            end
            else begin
                if (issue_a || system_done) begin
                    r_a.valid <= 1'b0;
                end
                if (issue_b) begin
                    r_b.valid <= 1'b0;
                end
                if (r_control.lane_b ? issue_b : issue_a) begin
                    r_control.valid <= 1'b0;
                end
            end
            if (flush || redirect.valid) begin
                r_a.valid <= 1'b0;
                r_b.valid <= 1'b0;
                r_control.valid <= 1'b0;
            end
        end
    end
    logic fx_in_a; // the third floating-point operand belongs to lane A
    logic d_fx_in_a;
    assign fx_in_a = r_a.valid && r_a.pre.uses_fx;
    assign d_fx_in_a = d_a.valid && d_a.pre.uses_fx;
    always_ff @(posedge clk) begin
        r_fs1 <= follow_float(r_fs1, 1'b0, r_fp.needs_encoding, r_fp.source_double);
        r_fs2 <= follow_float(r_fs2, 1'b0, r_fp.needs_encoding, r_fp.source_double);
        r_fx <= follow_float(r_fx, 1'b1, 1'b0, 1'b0);
        if (r_ready) begin
            r_a_older <= d_a_older;
            r_fs1 <= locate_float(d_b.pre.uses_fs1, d_b.instruction[19:15], 1'b0,
                d_fp.needs_encoding, d_fp.source_double);
            r_fs2 <= locate_float(d_b.pre.uses_fs2, d_b.instruction[24:20], 1'b0,
                d_fp.needs_encoding, d_fp.source_double);
            r_fx <= locate_float(d_fx_in_a || d_b.pre.uses_fx,
                d_fx_in_a ? d_a.instruction[24:20] : d_b.instruction[31:27], 1'b1, 1'b0, 1'b0);
        end
    end

    // R: operands, hazards and issue.
    logic a_has_1;
    logic a_has_2;
    logic b_has_1;
    logic b_has_2;
    logic late_a; // the instruction executes in E3
    logic late_b;
    logic ok_a;
    logic ok_b;
    logic [3:0] can;
    logic store_ok;
    logic long_busy;
    logic long_match_a; // the instruction in R names the long operation's destination
    logic long_match_b;
    logic long_waiting;
    logic long_done;
    logic long_conflict_a;
    logic long_conflict_b;
    logic [4:0] fx_register;
    assign fx_register = fx_in_a ? r_a.instruction[24:20] : r_b.instruction[31:27];
    always_comb begin
        a_has_1 = r_source[0].has;
        a_has_2 = r_source[1].has;
        b_has_1 = r_source[2].has;
        b_has_2 = r_source[3].has;
        late_a = r_a.pre.late_ok && !(a_has_1 && a_has_2);
        late_b = r_b.pre.late_ok && !(b_has_1 && b_has_2);
        long_conflict_a = long_busy && long_match_a;
        long_conflict_b = long_busy && (is_long || long_match_b);
        // The older instruction of a packet forwards within it only from E1.
        can = '0;
        for (int i = 0; i < 4; i++) begin
            can[i] = r_source[i].can && !(r_source[i].same && (i < 2 ? late_b : late_a));
        end
        ok_a = r_a.valid && !r_a.alone && (a_has_1 || (r_a.pre.late_ok && can[0])) &&
            (a_has_2 || ((r_a.pre.late_ok || x_a.store) && can[1])) && (!x_a.store || store_ok) &&
            (!r_a.pre.uses_fx || r_fx.has) && !long_conflict_a;
        ok_b = r_b.valid && (b_has_1 || (r_b.pre.late_ok && can[2])) &&
            (b_has_2 || (r_b.pre.late_ok && can[3]));
        if (r_b.pre.is_float) begin
            ok_b = ok_b && !long_waiting && !long_conflict_b && r_fs1.has && r_fs2.has &&
                (!r_b.pre.uses_fx || r_fx.has);
        end
        issue_a = ok_a && (r_a_older || !r_b.valid || ok_b);
        issue_b = ok_b && (!r_a_older || !r_a.valid || ok_a);
        r_ready = (!r_a.valid || issue_a) && (!r_b.valid || issue_b);
    end

    // Long unit occupancy, up to and including the cycle of its register write.
    logic long_killed;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            long_busy <= 1'b0;
        end
        else if (issue_b && is_long && !flush) begin
            long_busy <= 1'b1;
        end
        else if (long_done || long_killed) begin
            long_busy <= 1'b0;
        end
    end
    // The long operation of R issues before or while D moves to R. One that
    // issues ahead of its companion never shares a register with it.
    logic [4:0] long_rd;
    logic [4:0] next_long_rd;
    assign next_long_rd = r_b.valid && is_long ? r_b.instruction[11:7] : long_rd;
    always_ff @(posedge clk) begin
        if (issue_b && is_long) begin
            long_rd <= r_b.instruction[11:7];
        end
        if (r_ready) begin
            long_match_a <= (d_a.pre.uses_fx && d_a.instruction[24:20] == next_long_rd) ||
                (d_a.pre.writes_fd && d_a.instruction[11:7] == next_long_rd);
            long_match_b <= (d_b.pre.uses_fs1 && d_b.instruction[19:15] == next_long_rd) ||
                (d_b.pre.uses_fs2 && d_b.instruction[24:20] == next_long_rd) ||
                (d_b.pre.uses_fx && d_b.instruction[31:27] == next_long_rd) ||
                (d_b.pre.writes_fd && d_b.instruction[11:7] == next_long_rd);
        end
    end

    // Integer registers and bypasses.
    logic [3:0][31:0] register_value;
    logic [3:0][31:0] held_value; // by operand: register, immediate or PC of the instruction in R
    logic [1:0] int_write;
    logic [31:0] result_a1;
    logic [31:0] result_b1;
    logic [31:0] result_a2;
    logic [31:0] result_b2;
    logic [31:0] result_a3;
    logic [31:0] result_b3;
    logic [31:0] value_a;
    logic [31:0] value_b;
    logic [31:0] load_word;
    int_register_file registers (
        .clk(clk), .write(int_write), .write_address({w_b.rd, w_a.rd}), .write_data({value_b, value_a}),
        .read_address(d_register),
        .read_data(register_value)
    );

    // An operand in R follows the writes to its register, so that it is the
    // register's value once its producer has left W. A write that is cancelled
    // in W also flushes R.
    logic [1:0] w_writes;
    logic [1:0][4:0] w_register;
    logic [1:0][31:0] w_value;
    assign w_writes = {w_b.valid && w_b.writes_rd, w_a.valid && w_a.writes_rd};
    assign w_register = {w_b.rd, w_a.rd};
    assign w_value = {value_b, value_a};
    logic [3:0][31:0] entering_value; // for the instruction that leaves D
    logic [3:0][31:0] waiting_value; // for the one that stays in R
    logic [3:0] waiting_hit;
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            entering_value[i] = register_value[i];
            waiting_value[i] = w_value[0];
            waiting_hit[i] = 1'b0;
            for (int w = 0; w < 2; w++) begin
                if (w_writes[w] && w_register[w] == d_register[i]) begin
                    entering_value[i] = w_value[w];
                end
                if (w_writes[w] && r_uses[i] && w_register[w] == r_register[i]) begin
                    waiting_value[i] = w_value[w];
                    waiting_hit[i] = 1'b1;
                end
            end
        end
        if (d_x_a.a_is_pc) begin
            entering_value[0] = {d_a.pc, 2'b00};
        end
        if (d_x_a.b_is_immediate) begin
            entering_value[1] = immediate_a;
        end
        if (d_x_b.a_is_pc) begin
            entering_value[2] = {d_b.pc, 2'b00};
        end
        if (d_x_b.b_is_immediate) begin
            entering_value[3] = immediate_b;
        end
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) begin
            if (r_ready || waiting_hit[i]) begin
                held_value[i] <= r_ready ? entering_value[i] : waiting_value[i];
            end
        end
    end

    function automatic logic [31:0] bypass(input bypass_t c, input logic [31:0] held);
        logic [31:0] early;
        logic [31:0] middle;
        case (c.early)
            2'b00: begin
                early = result_a3;
            end

            2'b01: begin
                early = result_b3;
            end

            2'b10: begin
                early = value_a;
            end

            default: begin
                early = value_b;
            end
        endcase
        case (c.middle)
            MIDDLE_HELD: begin
                middle = held;
            end

            MIDDLE_EARLY: begin
                middle = early;
            end

            MIDDLE_A2: begin
                middle = result_a2;
            end

            default: begin
                middle = result_b2;
            end
        endcase
        case (c.last)
            LAST_MIDDLE: begin
                return middle;
            end

            LAST_A1: begin
                return result_a1;
            end

            LAST_B1: begin
                return result_b1;
            end

            default: begin
                return load_word;
            end
        endcase
    endfunction

    // Lane A also carries the RAM reads of the fetch unit and the system unit.
    logic inject;
    logic inject_refill;
    logic system_read;
    logic [31:0] system_read_address;
    logic system_read_accept;
    logic refill_from_ram;
    logic inject_1;
    logic inject_refill_1;
    logic [31:0] inject_address;
    assign refill_from_ram = refill_request && refill_ram;
    assign inject = (system_read || refill_from_ram) && (!r_a.valid || r_a.alone);
    assign inject_refill = inject && !system_read;
    assign system_read_accept = system_read && inject;
    assign inject_address = system_read ? system_read_address : {refill_address, 3'b000};

    // Kept, so that inject changes the selection rather than the selected value.
    (* keep = "true" *) bypass_t bypass_a1;
    logic [31:0] operand_a1;
    logic [31:0] operand_a2;
    logic [31:0] operand_b1;
    logic [31:0] operand_b2;
    always_comb begin
        bypass_a1 = inject ? '0 : r_bypass[0];
        operand_a1 = bypass(bypass_a1, inject ? inject_address : held_value[0]);
        operand_a2 = bypass(r_bypass[1], held_value[1]);
        operand_b1 = bypass(r_bypass[2], held_value[2]);
        operand_b2 = bypass(r_bypass[3], held_value[3]);
    end

    function automatic missing_t find_missing(input int_source_t s, input logic present, input logic lane);
        missing_t m;
        m = '0;
        if (!present) begin
            m.same = s.same;
            // The producer moves on with the consumer: it reaches E3 after
            // 3 - stage cycles and W after 4 - stage cycles.
            m.from_w = s.ready == READY_W && s.stage != 3'd1;
            if (!s.same) begin
                m.stage = (m.from_w ? 2'd0 : 2'd3) - s.stage[1:0];
            end
            m.lane = s.same ? lane : s.lane;
        end
        return m;
    endfunction

    always_comb begin
        issued_a = '0;
        issued_a.valid = issue_a && !kill_1;
        issued_a.late = late_a;
        issued_a.x = x_a;
        issued_a.instruction = r_a.instruction;
        issued_a.pc = r_a.pc;
        issued_a.rd = r_a.instruction[11:7];
        issued_a.writes_rd = r_a.pre.writes_rd;
        issued_a.writes_fd = r_a.pre.writes_fd;
        issued_a.ready = issued_a.late ? READY_W : r_a.pre.ready;
        issued_a.missing_1 = find_missing(r_source[0], a_has_1, 1'b1);
        issued_a.missing_2 = find_missing(r_source[1], a_has_2, 1'b1);
        if (inject) begin
            issued_a.x.size = 2'd2;
        end

        issued_b = '0;
        issued_b.valid = issue_b && !kill_1;
        issued_b.late = late_b;
        issued_b.x = x_b;
        issued_b.instruction = r_b.instruction;
        issued_b.pc = r_b.pc;
        issued_b.rd = r_b.instruction[11:7];
        issued_b.writes_rd = r_b.pre.writes_rd;
        issued_b.writes_fd = r_b.pre.writes_fd;
        issued_b.ready = issued_b.late ? READY_W : r_b.pre.ready;
        issued_b.missing_1 = find_missing(r_source[2], b_has_1, 1'b0);
        issued_b.missing_2 = find_missing(r_source[3], b_has_2, 1'b0);
        issued_b.long_op = is_long;
    end

    // The packet's control transfer.
    control_t issued_control;
    logic [31:0] control_target;
    logic links; // rd is ra or t0
    logic returns; // rs1 is ra or t0
    always_comb begin
        control_target = control_pc + control_offset;
        links = control_instruction[11:7] inside {5'd1, 5'd5};
        returns = control_instruction[19:15] inside {5'd1, 5'd5};
        issued_control = r_control;
        issued_control.valid = r_control.valid && (r_control.lane_b ? issue_b : issue_a) && !kill_1;
        issued_control.conditional = !control_instruction[2];
        issued_control.jump_register = control_instruction[3:2] == 2'b01;
        issued_control.late = issued_control.conditional && (r_control.lane_b ? issued_b.late : issued_a.late);
        issued_control.target_matches = sum_is(control_pc, control_offset, {r_control.prediction.target, 2'b00});
        issued_control.pc = control_pc[31:2];
        issued_control.target = control_target[31:1];
        issued_control.link = control_link;
        if (issued_control.conditional) begin
            issued_control.kind = BRANCH_CONDITIONAL;
        end
        else if (links) begin
            issued_control.kind = BRANCH_CALL;
        end
        else if (issued_control.jump_register && returns) begin
            issued_control.kind = BRANCH_RETURN;
        end
        else begin
            issued_control.kind = BRANCH_JUMP;
        end
    end

    // Floating-point registers. fx is read one stage after issue, in E2.
    logic [2:0][63:0] float_value;
    logic [1:0] float_write;
    logic [4:0] fx_register_1;
    logic [4:0] fx_register_2;
    fp_source_t fx_1;
    fp_source_t fx_2;
    logic fp_write;
    logic [4:0] fp_write_rd;
    logic fp_write_double;
    logic [63:0] fp_write_value;
    fp_num_t fp_write_number;
    logic [63:0] load_float_3;
    logic [63:0] load_float_w;
    fp_partial_t load_number_3;
    fp_register_file float_registers (
        .clk(clk), .write(float_write), .write_address({fp_write_rd, w_a.rd}),
        .write_data({fp_write_value, load_float_w}),
        .read_address({fx_register_2, d_b.instruction[24:20], d_b.instruction[19:15]}), .read_data(float_value)
    );

    function automatic logic [63:0] bypass_float(input fp_source_t s, input logic [63:0] stored);
        if (s.stage == 3'd5 && !s.from_load) begin
            return fp_write_value;
        end
        else if (s.from_load && s.stage == 3'd3) begin
            return load_float_3;
        end
        else if (s.from_load && s.stage == 3'd4) begin
            return load_float_w;
        end
        else begin
            return stored;
        end
    endfunction

    // Floating-point operands of the instruction in R follow their registers
    // like the integer ones.
    logic [1:0][63:0] held_float;
    logic [63:0] raw_1;
    logic [63:0] raw_2;
    logic [1:0] float_writes; // the FPU and a load in W, which is the younger
    logic [1:0][4:0] float_register;
    logic [1:0][63:0] float_result;
    logic [1:0][63:0] entering_float;
    logic [1:0][63:0] waiting_float;
    logic [1:0] waiting_float_hit;
    assign float_writes = {w_a.valid && w_a.writes_fd, fp_write};
    assign float_register = {w_a.rd, fp_write_rd};
    assign float_result = {load_float_w, fp_write_value};
    always_comb begin
        for (int i = 0; i < 2; i++) begin
            entering_float[i] = float_value[i];
            waiting_float[i] = float_result[0];
            waiting_float_hit[i] = 1'b0;
            for (int w = 0; w < 2; w++) begin
                if (float_writes[w] && float_register[w] == d_register[2+i]) begin
                    entering_float[i] = float_result[w];
                end
                if (float_writes[w] && float_register[w] == r_register[2+i]) begin
                    waiting_float[i] = float_result[w];
                    waiting_float_hit[i] = 1'b1;
                end
            end
        end
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < 2; i++) begin
            if (r_ready || waiting_float_hit[i]) begin
                held_float[i] <= r_ready ? entering_float[i] : waiting_float[i];
            end
        end
    end
    assign raw_1 = bypass_float(r_fs1, held_float[0]);
    assign raw_2 = bypass_float(r_fs2, held_float[1]);

    // E1: early ALUs, addresses and early branches.
    logic [31:0] a1;
    logic [31:0] a2;
    logic [31:0] b1;
    logic [31:0] b2;
    logic [11:0] offset_1;
    logic [31:0] address;
    logic less_a;
    logic less_b;
    logic equal_a;
    logic equal_b;
    logic fp_valid_1;
    logic fp_assist;
    fp_op_t fp_op_1;
    logic fp_is_double_1;
    fp_round_t fp_rounding_1;
    logic fp_is_unsigned_1;
    logic fp_assist_1;
    logic fp_negate_product_1;
    logic fp_negate_addend_1;
    fp_partial_t number_1;
    fp_partial_t number_2;
    logic [63:0] raw_1_1;
    logic [63:0] raw_2_1;
    logic [1:0] direct_1; // operand from the FPU's (bit 0) or the load's (bit 1) result register
    logic [1:0] direct_2;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            e1_a <= '0;
            e1_b <= '0;
            control_1 <= '0;
            fp_valid_1 <= 1'b0;
            inject_1 <= 1'b0;
        end
        else begin
            e1_a <= issued_a;
            e1_b <= issued_b;
            control_1 <= issued_control;
            fp_valid_1 <= issued_b.valid && r_b.pre.is_float;
            inject_1 <= inject;
        end
    end
    always_ff @(posedge clk) begin
        a_older_1 <= r_a_older;
        inject_refill_1 <= inject_refill;
        a1 <= operand_a1;
        a2 <= operand_a2;
        b1 <= operand_b1;
        b2 <= operand_b2;
        offset_1 <= inject ? '0 : offset_a;
        fp_op_1 <= r_fp.op;
        fp_is_double_1 <= r_fp.is_double;
        fp_rounding_1 <= fp_round_t'(r_b.instruction[14:12] == 3'd7 ? rounding : r_b.instruction[14:12]);
        fp_is_unsigned_1 <= r_fp.is_unsigned;
        fp_assist_1 <= r_b.assist;
        fp_negate_product_1 <= r_fp.negate_product;
        fp_negate_addend_1 <= r_fp.negate_addend;
        number_1 <= unpack_partial(raw_1, r_fp.source_double);
        number_2 <= unpack_partial(raw_2, r_fp.source_double);
        raw_1_1 <= raw_1;
        raw_2_1 <= raw_2;
        direct_1 <= {r_fs1.from_load && r_fs1.stage == 3'd2, !r_fs1.from_load && r_fs1.stage == 3'd4};
        direct_2 <= {r_fs2.from_load && r_fs2.stage == 3'd2, !r_fs2.from_load && r_fs2.stage == 3'd4};
        fx_register_1 <= fx_register;
        fx_1 <= r_fx;
        fx_1.stage <= r_fx.stage == 3'd0 ? 3'd0 : r_fx.stage + 3'd1;
    end

    alu alu_a1 (
        .control(e1_a.x.alu), .compare_signed(e1_a.x.compare_signed), .a(a1), .b(a2),
        .result(result_a1), .less(less_a), .equal(equal_a)
    );
    alu alu_b1 (
        .control(e1_b.x.alu), .compare_signed(e1_b.x.compare_signed), .a(b1), .b(b2),
        .result(result_b1), .less(less_b), .equal(equal_b)
    );
    logic [31:0] slow_result;
    slow_alu slow (
        .clk(clk), .next_op(x_b.slow_op), .a(b1), .b(b2), .result(slow_result)
    );

    assign address = a1 + {{20{offset_1[11]}}, offset_1};
    assign ram_address = address[17:3];
    assign ram_read = inject_1 || (e1_a.valid && e1_a.x.load);

    // A conditional branch that is late, or whose predicted target is wrong,
    // resolves in E3. With a wrong target it continues on the fall-through path
    // until then. So a misprediction in E1 has one place to go, and the
    // comparison only decides whether to go there.
    function automatic logic condition(input logic [2:0] funct3, input logic less, input logic equal);
        return (funct3[2] ? less : equal) ^ funct3[0];
    endfunction

    function automatic redirect_t restart_after(
        input control_t c, input logic taken, input logic [31:2] pc
    );
        redirect_t r;
        logic [HISTORY_W-1:0] base;
        r = '0;
        base = c.pc[3] && c.prediction.early_branch ? {c.block.history[HISTORY_W-2:0], 1'b0} : c.block.history;
        r.pc = pc;
        r.history = c.conditional ? {base[HISTORY_W-2:0], taken} : base;
        r.push = c.kind == BRANCH_CALL;
        r.link = c.link;
        r.ras_pointer = c.block.ras_pointer;
        if (c.kind == BRANCH_CALL) begin
            r.ras_pointer = c.block.ras_pointer + RAS_W'(1);
        end
        else if (c.kind == BRANCH_RETURN) begin
            r.ras_pointer = c.block.ras_pointer - RAS_W'(1);
        end
        return r;
    endfunction

    logic outcome_1; // of a conditional branch
    logic defer_1;
    logic taken_1;
    logic matches_1;
    logic misaligned_1;
    logic [31:1] target_1;
    logic [2:0] control_funct3_1;
    redirect_t redirect_1;
    always_comb begin
        control_funct3_1 = control_1.lane_b ? e1_b.instruction[14:12] : e1_a.instruction[14:12];
        outcome_1 = condition(control_funct3_1, control_1.lane_b ? less_b : less_a, control_1.lane_b ? equal_b : equal_a);
        defer_1 = control_1.late || (control_1.conditional && control_1.predicted && !control_1.target_matches);
        taken_1 = !control_1.conditional || (outcome_1 && !defer_1);
        matches_1 = control_1.target_matches;
        target_1 = control_1.target;
        if (control_1.jump_register) begin
            matches_1 = sum_is(a1, {{20{offset_1[11]}}, offset_1}, {control_1.prediction.target, 2'b00});
            target_1 = address[31:1];
        end
        if (defer_1 || !control_1.conditional) begin
            wrong_1 = control_1.valid && (control_1.predicted ? !matches_1 : !defer_1);
        end
        else begin
            wrong_1 = control_1.valid && outcome_1 != control_1.predicted;
        end
        // A branch whose target can be misaligned always has its operands in E1.
        misaligned_1 = control_1.valid && !control_1.late &&
            (!control_1.conditional || outcome_1) && target_1[1];
        if (control_1.conditional && control_1.predicted) begin
            redirect_1 = restart_after(control_1, 1'b0, control_1.link);
        end
        else begin
            redirect_1 = restart_after(control_1, 1'b1, target_1[31:2]);
        end
    end

    // A mispredicted early control transfer kills what follows it one cycle
    // later: the packet in E1 and a younger companion in E2.
    logic kill_1;
    logic kill_a2;
    logic kill_b2;
    logic wrong_2;
    assign flush_2 = control_2.valid && wrong_2;
    assign kill_1 = flush_w || flush_2;
    assign kill_a2 = flush_w || (flush_2 && control_2.lane_b && !a_older_2);
    assign kill_b2 = flush_w || (flush_2 && !control_2.lane_b && a_older_2);

    // Floating-point operands that bypass the registers in unpacked form.
    function automatic fp_num_t direct_number(input logic [1:0] direct, input fp_partial_t stored);
        if (direct[0]) begin
            return fp_write_number;
        end
        else if (direct[1]) begin
            return classify(load_number_3);
        end
        else begin
            return classify(stored);
        end
    endfunction

    logic [31:0] fp_int_result;
    logic [31:0] fp_converted;
    logic fp_flags_valid;
    logic [4:0] fp_flags;
    logic fp_idle;
    logic [63:0] fx_3;
    logic [4:1] fp_kill;
    fp_unit float_unit (
        .clk(clk), .n_rst(n_rst), .valid(fp_valid_1), .op(fp_op_1), .is_double(fp_is_double_1),
        .funct3(e1_b.instruction[14:12]), .rm(fp_rounding_1), .is_unsigned(fp_is_unsigned_1),
        .assist_replay(fp_assist_1), .negate_product(fp_negate_product_1), .negate_addend(fp_negate_addend_1),
        .rd(e1_b.rd), .a(direct_number(direct_1, number_1)), .b(direct_number(direct_2, number_2)),
        .raw_a(raw_1_1), .raw_b(raw_2_1), .int_value(b1), .raw_c(fx_3), .kill(fp_kill),
        .assist(fp_assist), .int_result(fp_int_result), .converted(fp_converted),
        .write_enable(fp_write), .write_rd(fp_write_rd), .write_double(fp_write_double),
        .write_value(fp_write_value), .write_number(fp_write_number),
        .long_waiting(long_waiting), .long_done(long_done),
        .flags_valid(fp_flags_valid), .flags(fp_flags), .idle(fp_idle)
    );

    // E2: load data and second multiply cycle.
    logic [31:0] held_a1; // operands of late instructions, and store data
    logic [31:0] held_a2;
    logic [31:0] held_b1;
    logic [31:0] held_b2;
    logic inject_2;
    logic inject_refill_2;
    logic [63:0] load_double;
    logic [31:0] load_extended;
    redo_t access_redo;
    logic [31:0] address_2;
    logic [63:0] fx_value;
    store_t system_store;

    // A missing operand is captured in the stage that find_missing chose.
    function automatic logic [31:0] catch_up(input missing_t m, input logic [1:0] stage, input logic [31:0] held);
        if (m.stage != stage) begin
            return held;
        end
        else if (m.from_w) begin
            return m.lane ? value_b : value_a;
        end
        else begin
            return m.lane ? result_b3 : result_a3;
        end
    endfunction

    // Selection of an ALU operand for E3, made in E1 for the end of E2. The
    // producer of a missing operand is then one stage ahead of its use.
    function automatic capture_t plan(input missing_t m, input logic load, input logic compare);
        capture_t c;
        c = '0;
        if (m.same) begin
            if (m.lane) begin
                c.settled = compare ? SETTLED_COMPARE : SETTLED_B2;
            end
            else begin
                c.settled = SETTLED_A2;
                c.last = load ? CAPTURE_LOAD : CAPTURE_SETTLED;
            end
        end
        else if (m.stage == 2'd2 && m.from_w) begin
            c.settled = m.lane ? SETTLED_VALUE_B : SETTLED_VALUE_A;
        end
        else if (m.stage == 2'd2) begin
            c.settled = m.lane ? SETTLED_B3 : SETTLED_A3;
            if (m.lane ? e2_b.late : e2_a.late) begin
                c.last = m.lane ? CAPTURE_LATE_B : CAPTURE_LATE_A;
            end
        end
        return c;
    endfunction

    logic [31:0] late_result_a;
    logic [31:0] late_result_b;
    function automatic logic [31:0] capture(input capture_t c, input logic [31:0] held);
        logic [31:0] settled;
        case (c.settled)
            SETTLED_A3: begin
                settled = result_a3;
            end

            SETTLED_B3: begin
                settled = result_b3;
            end

            SETTLED_VALUE_A: begin
                settled = value_a;
            end

            SETTLED_VALUE_B: begin
                settled = value_b;
            end

            SETTLED_COMPARE: begin
                settled = fp_int_result;
            end

            SETTLED_A2: begin
                settled = result_a2;
            end

            SETTLED_B2: begin
                settled = result_b2;
            end

            default: begin
                settled = held;
            end
        endcase
        case (c.last)
            CAPTURE_LATE_A: begin
                return late_result_a;
            end

            CAPTURE_LATE_B: begin
                return late_result_b;
            end

            CAPTURE_LOAD: begin
                return load_word;
            end

            default: begin
                return settled;
            end
        endcase
    endfunction

    capture_t capture_a1;
    capture_t capture_a2;
    capture_t capture_b1;
    capture_t capture_b2;
    always_ff @(posedge clk) begin
        capture_a1 <= plan(e1_a.missing_1, e1_a.x.load, e1_b.x.float);
        capture_a2 <= plan(e1_a.missing_2, e1_a.x.load, e1_b.x.float);
        capture_b1 <= plan(e1_b.missing_1, e1_a.x.load, e1_b.x.float);
        capture_b2 <= plan(e1_b.missing_2, e1_a.x.load, e1_b.x.float);
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            e2_a <= '0;
            e2_b <= '0;
            control_2 <= '0;
            inject_2 <= 1'b0;
        end
        else begin
            e2_a <= e1_a;
            e2_a.valid <= e1_a.valid && !kill_1;
            if (system_done) begin // the pipeline is empty
                e2_a <= '0;
                e2_a.valid <= !system_trapped;
                e2_a.system <= 1'b1;
                e2_a.instruction <= r_a.instruction;
                e2_a.pc <= r_a.pc;
                e2_a.rd <= r_a.instruction[11:7];
                e2_a.writes_rd <= system_write;
            end
            e2_b <= e1_b;
            e2_b.valid <= e1_b.valid && !kill_1;
            if (misaligned_1 && !control_1.lane_b) begin
                e2_a.redo <= REDO_ALONE;
            end
            if (misaligned_1 && control_1.lane_b) begin
                e2_b.redo <= REDO_ALONE;
            end
            control_2 <= control_1;
            control_2.valid <= control_1.valid && !kill_1;
            control_2.predicted <= control_1.predicted && !wrong_1;
            control_2.late <= defer_1;
            control_2.target <= target_1;
            inject_2 <= inject_1;
        end
    end
    logic [31:0] system_result; // enters lane A in E2
    logic system_write;
    logic taken_2; // outcome of an early control transfer
    logic first_wins_a; // MIN or MAX selects its first operand
    logic first_wins_b;
    always_ff @(posedge clk) begin
        a_older_2 <= a_older_1;
        inject_refill_2 <= inject_refill_1;
        taken_2 <= taken_1;
        wrong_2 <= wrong_1;
        result_a2 <= system_done ? system_result : result_a1;
        result_b2 <= result_b1;
        first_wins_a <= less_a ^ e1_a.x.maximum;
        first_wins_b <= less_b ^ e1_b.x.maximum;
        held_a1 <= catch_up(e1_a.missing_1, 2'd1, a1);
        held_a2 <= catch_up(e1_a.missing_2, 2'd1, a2);
        held_b1 <= catch_up(e1_b.missing_1, 2'd1, b1);
        held_b2 <= catch_up(e1_b.missing_2, 2'd1, b2);
        fx_register_2 <= fx_register_1;
        fx_2 <= fx_1;
        fx_2.stage <= fx_1.stage == 3'd0 ? 3'd0 : fx_1.stage + 3'd1;
    end
    assign fx_value = bypass_float(fx_2, float_value[2]);

    // Store data of the same packet, or from a late ALU, reaches the store in E3.
    logic store_waits;
    assign store_waits = capture_a2.last != CAPTURE_SETTLED || capture_a2.settled inside {SETTLED_COMPARE, SETTLED_B2};

    logic commit_a;
    logic commit_b;
    load_store_unit #(.RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)) memory (
        .clk(clk), .n_rst(n_rst), .base(a1), .offset(offset_1), .address(address),
        .valid(e1_a.valid && (e1_a.x.load || e1_a.x.store)), .store(e1_a.x.store), .size(e1_a.x.size),
        .is_unsigned(e1_a.x.is_unsigned), .float(e1_a.x.float), .bypass_buffer(inject_refill_1),
        .kill_1(kill_1), .kill_2(kill_a2), .kill_3(flush_w), .kill_4(w_a.valid && !commit_a),
        .store_word(catch_up(e2_a.missing_2, 2'd2, held_a2)), .store_float(fx_value),
        .late_data(store_waits), .late_word(operand_3_a2),
        .system_store(system_store), .ram_data(ram_data), .landed(landed),
        .word(load_word), .extended(load_extended), .double(load_double), .redo(access_redo), .address_2(address_2),
        .store_out(store), .store_ok(store_ok), .empty(stores_empty)
    );

    // E3: late ALUs, late branches and traps.
    logic [31:0] operand_3_a1;
    logic [31:0] operand_3_a2;
    logic [31:0] operand_3_b1;
    logic [31:0] operand_3_b2;
    logic inject_3;
    logic inject_refill_3;
    logic taken_3;
    logic wrong_3;
    logic [63:0] load_raw_3;
    logic address_high_3;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            e3_a <= '0;
            e3_b <= '0;
            control_3 <= '0;
            inject_3 <= 1'b0;
        end
        else begin
            e3_a <= e2_a;
            e3_a.valid <= e2_a.valid && !kill_a2;
            if (access_redo != REDO_NONE) begin
                e3_a.redo <= access_redo;
            end
            e3_b <= e2_b;
            e3_b.valid <= e2_b.valid && !kill_b2;
            if (fp_assist) begin
                e3_b.redo <= REDO_ASSIST;
            end
            control_3 <= control_2;
            control_3.valid <= control_2.valid && !flush_w;
            inject_3 <= inject_2;
        end
    end
    always_ff @(posedge clk) begin
        a_older_3 <= a_older_2;
        inject_refill_3 <= inject_refill_2;
        taken_3 <= taken_2;
        wrong_3 <= wrong_2;
        address_high_3 <= address_2[2];
        load_raw_3 <= load_double;
        if (e2_a.x.load) begin
            result_a3 <= load_extended;
        end
        else if (e2_a.x.min_max) begin
            result_a3 <= first_wins_a ? held_a1 : held_a2;
        end
        else begin
            result_a3 <= result_a2;
        end
        if (e2_b.x.is_slow) begin
            result_b3 <= slow_result;
        end
        else if (e2_b.x.float) begin
            result_b3 <= fp_int_result;
        end
        else if (e2_b.x.min_max) begin
            result_b3 <= first_wins_b ? held_b1 : held_b2;
        end
        else begin
            result_b3 <= result_b2;
        end
        if (e2_a.x.size[0]) begin
            load_float_3 <= load_double;
        end
        else begin
            load_float_3 <= {32'hffffffff, load_word};
        end
        load_number_3 <= unpack_partial(e2_a.x.size[0] ? load_double : {32'hffffffff, load_word}, e2_a.x.size[0]);
        operand_3_a1 <= capture(capture_a1, held_a1);
        operand_3_a2 <= capture(capture_a2, held_a2);
        operand_3_b1 <= capture(capture_b1, held_b1);
        operand_3_b2 <= capture(capture_b2, held_b2);
        fx_3 <= fx_value;
    end
    assign refill_valid = (inject_3 && inject_refill_3) || rom_ack;
    assign refill_error = rom_ack && rom_error;
    assign refill_data = rom_ack ? rom_data : load_raw_3;
    assign rom_request = refill_request && !refill_ram;
    assign rom_address = refill_address;
    assign refill_accept = inject_refill || rom_ack;

    logic late_less_a;
    logic late_less_b;
    logic late_equal_a;
    logic late_equal_b;
    alu alu_a3 (
        .control(e3_a.x.alu), .compare_signed(e3_a.x.compare_signed), .a(operand_3_a1), .b(operand_3_a2),
        .result(late_result_a), .less(late_less_a), .equal(late_equal_a)
    );
    alu alu_b3 (
        .control(e3_b.x.alu), .compare_signed(e3_b.x.compare_signed), .a(operand_3_b1), .b(operand_3_b2),
        .result(late_result_b), .less(late_less_b), .equal(late_equal_b)
    );

    // A mispredicted late branch flushes and restarts fetch from W, when its
    // outcome is registered.
    logic late_taken_3;
    logic late_wrong_3;
    logic [2:0] control_funct3_3;
    redirect_t redirect_3;
    always_comb begin
        control_funct3_3 = control_3.lane_b ? e3_b.instruction[14:12] : e3_a.instruction[14:12];
        late_taken_3 = condition(control_funct3_3, control_3.lane_b ? late_less_b : late_less_a,
            control_3.lane_b ? late_equal_b : late_equal_a);
        late_wrong_3 = control_3.valid && control_3.late && late_taken_3 != control_3.predicted;
        // The other outcome is the only place a mispredicted late branch can go.
        redirect_3 = restart_after(control_3, !control_3.predicted,
            control_3.predicted ? control_3.link : control_3.target[31:2]);
    end

    // W: commit.
    logic redo_a;
    logic redo_b;
    logic event_a; // lane A flushes what follows it: a redo or a mispredicted late branch
    logic event_b;
    logic a_first; // lane A's event is the oldest
    control_t control_w;
    redirect_t redirect_w; // where a mispredicted late branch continues
    logic late_wrong_w;
    logic taken_w;
    logic wrong_w;
    logic [31:2] system_restart_pc;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            w_a <= '0;
            w_b <= '0;
        end
        else begin
            w_a <= e3_a;
            w_a.valid <= e3_a.valid && !flush_w;
            w_b <= e3_b;
            w_b.valid <= e3_b.valid && !flush_w;
        end
    end
    always_ff @(posedge clk) begin
        a_older_w <= a_older_3;
        load_float_w <= load_float_3;
        if (e3_a.late && e3_a.x.min_max) begin
            value_a <= late_less_a ^ e3_a.x.maximum ? operand_3_a1 : operand_3_a2;
        end
        else begin
            value_a <= e3_a.late ? late_result_a : result_a3;
        end
        if (e3_b.late && e3_b.x.min_max) begin
            value_b <= late_less_b ^ e3_b.x.maximum ? operand_3_b1 : operand_3_b2;
        end
        else if (e3_b.late) begin
            value_b <= late_result_b;
        end
        else if (e3_b.x.float && e3_b.ready == READY_W) begin
            value_b <= fp_converted;
        end
        else begin
            value_b <= result_b3;
        end
    end

    assign redo_a = w_a.valid && w_a.redo != REDO_NONE;
    assign redo_b = w_b.valid && w_b.redo != REDO_NONE;
    assign event_a = redo_a || (late_wrong_w && !control_w.lane_b);
    assign event_b = redo_b || (late_wrong_w && control_w.lane_b);
    assign flush_w = event_a || event_b;
    assign a_first = event_a && (!event_b || a_older_w);
    assign commit_a = w_a.valid && !redo_a && !(event_b && !a_older_w);
    assign commit_b = w_b.valid && !redo_b && !(event_a && a_older_w);
    assign int_write = {commit_b && w_b.writes_rd, commit_a && w_a.writes_rd};
    assign float_write = {fp_write, commit_a && w_a.writes_fd};
    assign fp_kill = {w_b.valid && !commit_b, flush_w, kill_b2, kill_1};
    assign long_killed = (e1_b.valid && e1_b.long_op && kill_1) || (e2_b.valid && e2_b.long_op && kill_b2) ||
        (e3_b.valid && e3_b.long_op && flush_w) || (w_b.valid && w_b.long_op && !commit_b);

    // Restart of fetch, oldest cause first. A mispredicted late branch restarts
    // it from W. If a redo in the other lane is older, its own restart follows
    // one cycle later.
    logic first_redo;
    assign first_redo = a_first ? redo_a : redo_b;
    always_comb begin
        redirect = held_redirect;
        if (late_wrong_w) begin
            redirect = redirect_w;
            redirect.valid = 1'b1;
        end
    end
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            held_redirect <= '0;
            resume <= REDO_NONE;
            may_pair <= 1'b0;
        end
        else begin
            held_redirect <= redirect_1;
            if (first_redo) begin
                held_redirect.pc <= a_first ? w_a.pc : w_b.pc;
                held_redirect.history <= control_w.block.history;
                held_redirect.ras_pointer <= control_w.block.ras_pointer;
                held_redirect.push <= 1'b0;
            end
            else if (system_restart) begin
                held_redirect.pc <= system_restart_pc;
                held_redirect.history <= r_control.block.history;
                held_redirect.ras_pointer <= r_control.block.ras_pointer;
                held_redirect.push <= 1'b0;
            end
            held_redirect.valid <= (wrong_1 && !flush_2 && !flush_w) || first_redo || system_restart;
            if (flush_w) begin // no redo when a branch comes first
                resume <= a_first ? w_a.redo : w_b.redo;
            end
            else if (flush || take != '0) begin
                resume <= REDO_NONE;
            end
            may_pair <= !float_off && rounding <= 3'd4 && !first_redo && (resume == REDO_NONE || take != '0);
        end
    end

    // Predictor training, one control transfer at a time in commit order.
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            control_w <= '0;
            late_wrong_w <= 1'b0;
        end
        else begin
            control_w <= control_3;
            control_w.valid <= control_3.valid && !flush_w;
            late_wrong_w <= late_wrong_3 && !flush_w;
        end
    end
    always_ff @(posedge clk) begin
        taken_w <= control_3.late ? late_taken_3 : taken_3;
        wrong_w <= control_3.late ? late_wrong_3 : wrong_3;
        redirect_w <= redirect_3;
    end
    always_comb begin
        train.valid = control_w.valid && (control_w.lane_b ? commit_b : commit_a);
        train.kind = control_w.kind;
        train.taken = taken_w;
        train.insert = taken_w && wrong_w;
        train.pc = control_w.pc;
        train.target = control_w.target[31:2];
        train.row = control_w.block.row;
        train.counters = control_w.prediction.counters;
    end

    // System unit: CSRs, traps, atomics and fences.
    logic pipeline_empty;
    logic system_busy;
    logic system_start;
    logic [1:0] retired;
    logic [1:0] retired_q;
    logic float_dirty;
    assign pipeline_empty = !(e1_a.valid || e1_b.valid || e2_a.valid || e2_b.valid || e3_a.valid || e3_b.valid ||
        w_a.valid || w_b.valid) && fp_idle;
    assign system_start = r_a.valid && r_a.alone && pipeline_empty && !system_busy && !redirect.valid;
    assign retired = 2'(commit_a && !w_a.system) + 2'(commit_b);
    assign float_dirty = fp_write || float_write[0] || (fp_flags_valid && fp_flags != '0);
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            system_busy <= 1'b0;
            retired_q <= '0;
        end
        else begin
            retired_q <= retired;
            if (system_start) begin
                system_busy <= 1'b1;
            end
            else if (system_done) begin
                system_busy <= 1'b0;
            end
        end
    end
    system_unit #(
        .HART_ID(HART_ID), .EXTENSIONS(EXTENSIONS), .RAM_BASE(RAM_BASE), .RAM_BYTES(RAM_BYTES)
    ) system (
        .clk(clk), .n_rst(n_rst), .start(system_start), .instruction(r_a.instruction), .pre(r_a.pre), .pc(r_a.pc),
        .fetch_fault(r_a.fault), .take_interrupt(r_a.interrupt), .predicted_taken(r_control.predicted),
        .rs1(held_value[0]), .rs2(held_value[1]),
        .done(system_done), .trapped(system_trapped), .write_register(system_write), .result(system_result),
        .restart(system_restart), .restart_pc(system_restart_pc),
        .invalidate(invalidate), .invalidate_busy(invalidate_busy),
        .stores_empty(stores_empty), .read_request(system_read), .read_address(system_read_address),
        .read_accept(system_read_accept), .read_valid(inject_3 && !inject_refill_3),
        .read_data(address_high_3 ? load_raw_3[63:32] : load_raw_3[31:0]),
        .store(system_store), .landed(landed), .landed_failed(landed_failed),
        .device_request(device_request), .device_write(device_write), .device_address(device_address),
        .device_write_data(device_write_data), .device_mask(device_mask), .device_ack(device_ack),
        .device_error(device_error), .device_read_data(device_read_data),
        .retired(retired_q), .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .float_dirty(float_dirty), .float_flags(fp_flags_valid ? fp_flags : '0),
        .interrupt(interrupt), .float_off(float_off), .rounding(rounding), .waiting_masked(waiting_masked)
    );

`ifdef TANDEM_TRACE
    // Commit stream for the lockstep comparison with Spike.
    import "DPI-C" function void trace_commit(
        input int hart, input int pc, input int instruction, input int writes_rd, input int value
    );
    import "DPI-C" function void trace_float(input int hart, input int rd, input longint value);
    always_ff @(posedge clk) begin
        if (commit_b && !a_older_w) begin
            trace_commit(HART_ID, {w_b.pc, 2'b00}, w_b.instruction, int'(w_b.writes_rd), value_b);
        end
        if (commit_a) begin
            trace_commit(HART_ID, {w_a.pc, 2'b00}, w_a.instruction, int'(w_a.writes_rd), value_a);
        end
        if (commit_b && a_older_w) begin
            trace_commit(HART_ID, {w_b.pc, 2'b00}, w_b.instruction, int'(w_b.writes_rd), value_b);
        end
        if (float_write[1]) begin
            trace_float(HART_ID, int'(fp_write_rd), fp_write_value);
        end
        if (float_write[0]) begin
            trace_float(HART_ID, int'(w_a.rd), load_float_w);
        end
    end
`endif
endmodule
