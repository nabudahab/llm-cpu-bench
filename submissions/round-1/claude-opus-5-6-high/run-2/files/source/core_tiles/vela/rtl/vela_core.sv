`include "core_uarch_pkg.vh"
`include "memory_bus_pkg.vh"
`include "memory_map_pkg.vh"
`include "soc_config_pkg.vh"

// Two-issue in-order RV32IMAFD_Zba_Zbb_Zbs hart with its level-one caches.
//
// Stages: F0, F1 (frontend.sv), decode, IS (issue: register read and bypass), X1 to X4.
// Nothing stalls after issue. An instruction that cannot finish is discarded with all
// younger ones and fetched again. Each stage signal carries its stage's prefix; lane 0
// is older than lane 1.
//
// An integer result becomes available to IS at the end of X1 (sums, plain logic and
// extensions), X2 (the other ALU operations, word loads and links), X3 or, for a
// floating-point value converted to an integer, X4. An ALU operation or branch whose
// operands come too late for X1 executes in X3 instead ("late"), as store data does, so
// these never wait for an operand. A late branch that was predicted wrongly acts one
// cycle after X3, in X4, and discards everything younger, including lane 1 of its own
// cycle.
//
// The line port follows cache_fabric_if.vh. One data request is outstanding at a time.
// It leaves in X3, when no older instruction can stop it, and discards its own
// instruction; the instruction is issued again and completes with the response.
module vela_core #(
    parameter logic [31:0] HART_ID = 0,
    parameter logic [31:0] RESET_PC = 0
) (
    input logic clk,
    input logic rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,

    output logic fetch_request,
    output logic [31:5] fetch_address,
    output logic data_sample,           // the request's operands are valid
    output logic data_request,          // with data_sample or one cycle later
    output memory_bus_pkg::line_kind_t data_kind,
    output logic [4:0] data_function,   // instruction[31:27] of an AMO
    output logic [31:0] data_address,
    output logic [63:0] data_payload,
    output logic [7:0] data_mask,
    output logic store_push,
    output logic [31:3] store_address,
    output logic [63:0] store_data,
    output logic [7:0] store_mask,
    input logic store_credit,
    input logic line_soon,              // a data response follows in two cycles
    input logic line_valid,
    input logic line_is_fetch,
    input logic line_error,
    input logic [255:0] line_data,
    input logic invalidate_valid,
    input logic [31:5] invalidate_line,

    output logic halted,                // simulation stop: WFI with every interrupt disabled
    output logic flushed
);
    import core_uarch_pkg::*;
    import memory_bus_pkg::*;
    import memory_map_pkg::*;

    localparam int RAM_W = $clog2(soc_config_pkg::RAM_BYTES);
    localparam int STORE_QUEUE_DEPTH = 32;

    typedef struct packed {
        uop_t uop;
        logic [31:0] raw;
        logic [1:0] slot;       // from tag_t
        logic predicted_taken;
    } entry_t;

    // capture_1 can take the results in X4 and capture_2 those in X3 and X4 and lane 0's in X2.
    typedef enum logic [2:0] {KEEP, TAKE_X3_0, TAKE_X3_1, TAKE_X4_0, TAKE_X4_1, TAKE_X2_0} capture_t;
    typedef enum logic [1:0] {X3_RESULT, X3_WORD, X3_SPECIAL, X3_LATE} x3_source_t; // where a result is in X3
    typedef enum logic [1:0] {FP_KEEP, FP_TAKE_FMA, FP_TAKE_P1} fp_capture_t;

    // Stage and lane of the youngest older instruction that writes an operand. All bits
    // are clear when the register file holds the value.
    typedef struct packed {
        logic x1_1;
        logic x1_0;
        logic x2_1;
        logic x2_0;
        logic x3_1;
        logic x3_0;
        logic x4_1;
        logic x4_0;
        logic divide;           // the integer divider holds it; its injection moves it to X1
    } origin_t;

    // An operand that is not ready at issue is picked up by capture_1 or capture_2 at the
    // end of X1 or X2.
    typedef struct packed {
        logic ready;
        capture_t capture_1;
        capture_t capture_2;
    } operand_t;

    // cycles has one bit set for each further cycle in which a floating-point operand
    // cannot be read or captured, beginning with bit 0 for the present one.
    typedef struct packed {
        logic [4:0] cycles;
        logic divide;           // the floating-point divider holds it
    } fp_wait_t;

    // The register fields of an instruction that name the destination of another one.
    typedef struct packed {
        logic rs1;
        logic rs2;
        logic rs3;
        logic rd;
    } match_t;

    typedef struct packed {
        logic [3:0] group;      // finds the pc and the prediction
        issue_t part;
        origin_t a;
        origin_t b;
        fp_wait_t fp;           // for the floating-point operand that takes longest
        match_t follows;        // matches with the instruction before it
        logic a_unready;        // the operand comes from beyond X1 and is not ready
        logic b_unready;
        logic blocked;          // an operand is out of reach even for a late instruction
    } waiting_t;

    // Frontend
    logic [1:0] out_valid;
    logic [1:0][31:0] out_instruction;
    tag_t [1:0] out_tag;
    logic out_fault;
    logic [1:0] consume;
    logic [1:0][3:0] lookup_group;
    logic [1:0][31:4] pc_lookup;
    prediction_t [1:0] prediction_lookup;
    logic [31:2] indirect_target;
    logic indirect_pop;
    logic [2:0] redirect;       // any bit restarts fetch; bits 1 and 0 are x1_redirect
    logic [31:2] redirect_pc;
    logic [11:0] redirect_history;
    logic [2:0] redirect_ras_pointer;
    logic redirect_ras_push;
    logic [31:2] redirect_link;
    resolution_t resolution;
    logic flush_caches;
    logic frontend_busy;

    // Response registers
    logic line_q_valid;
    // Every hart registers the same broadcast; separate registers keep the harts apart on the FPGA.
    (* equivalent_register_removal = "no" *) logic line_q_is_fetch;
    (* equivalent_register_removal = "no" *) logic line_q_error;
    logic [255:0] line_q;
    logic invalidate_q;
    (* equivalent_register_removal = "no" *) logic [31:5] invalidate_line_q;
    logic reply_valid;          // reply_data waits for its instruction to reach X2
    logic reply_error;
    logic [63:0] reply_data;
    logic reply_waiting;        // the outstanding response has not arrived
    logic reply_is_line;        // it is a RAM line for the data cache
    logic [31:3] request_address;

    // Issue stage
    waiting_t [3:0] buffer;
    logic [2:0] buffered;
    entry_t [1:0] decoded;
    entry_t [1:0] is_entry;
    issue_t [1:0] is_part;
    logic [1:0] stops;
    logic [1:0] accepted;
    uop_t [1:0] is_uop;
    logic [1:0] is_valid;
    logic [1:0][31:2] is_pc;
    logic [1:0][11:0] is_history;
    operand_t [1:0] is_a;
    operand_t [1:0] is_b;
    logic [1:0][31:0] is_a_value;
    logic [1:0][31:0] is_b_value;
    logic [1:0] is_late;
    logic [1:0] issue;
    logic inject;

    // X1
    logic [1:0] x1_valid;
    logic [1:0] x1_counts;      // counted by minstret; clear for injected results
    uop_t [1:0] x1_uop;
    logic [1:0] x1_late;
    logic [1:0] x1_quick;       // x1_out can be bypassed
    logic [1:0] x1_predicted;
    logic [1:0][31:2] x1_pc;
    logic [1:0][11:0] x1_history;
    prediction_t [1:0] x1_prediction;
    logic [1:0][31:0] x1_a;
    logic [1:0][31:0] x1_b;
    capture_t [1:0] x1_a_capture_1;
    capture_t [1:0] x1_a_capture_2;
    capture_t [1:0] x1_b_capture_1;
    capture_t [1:0] x1_b_capture_2;
    logic [1:0][31:0] x1_out;   // the quick output of the ALU
    logic [1:0][31:0] x1_result;
    logic [1:0] x1_equal;
    logic [1:0] x1_less;
    logic x1_control_lane;
    logic x1_memory_lane;       // lane of a memory instruction or jalr
    (* max_fanout = 32 *) logic x1_multiply_lane;
    logic [2:0] x1_multiply_funct3;
    logic [4:0] x1_multiply_funct5;
    logic x1_fp_lane;
    logic [31:0] x1_address;
    logic [31:2] x1_alternative; // the path not predicted
    logic x1_taken;
    (* keep = "true" *) logic [1:0] x1_redirect; // the early branch of this lane went the other way
    logic [1:0] x1_dead;
    logic x1_inject;
    logic x1_fdivide;           // a floating-point division or root is in X1

    // X2
    logic [1:0] x2_valid;
    logic [1:0] x2_counts;
    uop_t [1:0] x2_uop;
    logic [1:0] x2_late;
    logic [1:0] x2_ready;       // x2_word or x2_result is the result
    logic [1:0] x2_predicted;
    logic [1:0][31:2] x2_pc;
    logic [1:0][11:0] x2_history;
    prediction_t [1:0] x2_prediction;
    logic [1:0][31:0] x2_a;
    logic [1:0][31:0] x2_b;
    capture_t [1:0] x2_a_capture;
    capture_t [1:0] x2_b_capture;
    logic [1:0][31:0] x2_result;
    logic x2_control_lane;
    logic x2_memory_lane;
    logic [31:0] x2_address;
    logic [31:2] x2_alternative;
    logic [31:2] x2_restart_pc;
    logic x2_taken;
    logic x2_inject;
    logic x2_redirected;         // the control instruction restarted fetch from X1
    logic [1:0] x2_dead;
    logic x2_hit;
    logic [31:0] x2_word;
    logic [63:0] x2_beat;
    logic x2_is_memory;
    logic x2_is_store;
    logic x2_in_ram;
    logic x2_replay;
    logic x2_misaligned;
    logic x2_store;

    // X3
    logic [1:0] x3_valid;
    logic [1:0] x3_counts;
    uop_t [1:0] x3_uop;
    logic [1:0] x3_late;
    logic [1:0] x3_ready;       // x3_other, or x3_quick if late, is the result
    logic [1:0] x3_predicted;
    logic [1:0][31:2] x3_pc;
    logic [1:0][11:0] x3_history;
    prediction_t [1:0] x3_prediction;
    logic [1:0][31:0] x3_a;
    logic [1:0][31:0] x3_b;
    logic [1:0][31:0] x3_result;
    logic x3_control_lane;
    logic x3_memory_lane;
    logic x3_inject;
    logic [31:0] x3_address;
    logic [31:2] x3_alternative;
    logic x3_early_taken;
    logic x3_target_wrong;       // jalr went to the wrong address
    logic x3_request;
    line_kind_t x3_kind;
    logic x3_store;
    logic x3_hit;
    logic x3_memory_fault;
    logic x3_jump_fault;
    logic [3:0] x3_cause;
    logic [63:0] x3_beat;
    logic [1:0][31:0] x3_alu;
    logic [1:0][31:0] x3_quick;
    logic [1:0] x3_equal;
    logic [1:0] x3_less;
    logic [1:0][31:0] x3_other;  // the result of an instruction that is not late
    logic [1:0][31:0] x3_fast;   // the result, if x3_ready
    logic [1:0][31:0] x3_out;
    logic [31:0] x3_special;     // from the lane that uses_special
    x3_source_t [1:0] x3_source;
    logic x3_from_load;
    logic x3_from_multiplier;
    logic [31:0] x3_word;        // x2_word, whichever lane read it
    logic [2:0] x3_load_funct3;
    logic [31:0] x3_loaded;
    logic x3_taken;
    logic x3_mispredicted;
    logic x3_branch_late;        // resolved by the late ALU
    logic x3_jump_stop;
    logic [1:0] x3_incomplete;   // the instruction itself does not finish
    logic [1:0] x3_stop;         // younger instructions are discarded
    logic x3_flush;
    // redirect restarts fetch; one cycle later redirected discards what the buffer and X1
    // hold and what issues then.
    logic redirected;
    logic [1:0] x3_dead;
    logic [1:0] x3_live;
    logic [63:0] x3_store_data;
    logic [7:0] x3_mask;

    // X4
    logic late_redirect;         // a late branch went the other way or faults
    logic late_lane;
    logic late_fault;
    logic [1:0] x4_dead;
    logic x4_memory_lane;
    logic x4_memory_fault;
    logic x4_jump_fault;
    logic [3:0] x4_cause;
    logic [1:0][31:2] x4_pc;
    logic x4_control_lane;
    logic [31:2] x4_target;
    logic [1:0] x4_writes;
    logic [1:0][4:0] x4_rd;
    logic [1:0][31:0] x4_value;
    logic [1:0] x4_counts;
    logic x4_store;
    logic x4_store_live;
    logic x4_hit;
    logic [31:0] x4_address;
    logic [63:0] x4_store_data;
    logic [7:0] x4_store_mask;

    // Floating point
    logic [7:1] fma_valid;      // the result leaves F6 and its flags F7
    logic [6:1][4:0] fma_rd;
    logic [4:1] fma_lane;
    logic [63:0] fma_result;
    logic [4:0] fma_flags;
    logic is_fp_lane;           // lane of the floating-point arithmetic instruction
    logic is_store_lane;
    logic [3:0][4:0] fp_index;  // a, b, c, store data
    logic [3:0][63:0] fp_read;
    logic [3:0][63:0] fp_operand;
    logic [3:0] fp_from_x3;     // port 1's result in X3 is the operand
    logic [3:0] fp_use_extra;   // it is that one or the one in X4
    fp_capture_t fp_store_capture_1;
    fp_capture_t fp_store_capture_2;
    logic [63:0] x1_fa;
    logic [63:0] x1_fb;
    logic [63:0] x1_fc;
    logic [2:0] x1_rounding;
    logic [63:0] x1_fs;
    logic [63:0] x2_fs;
    logic [63:0] x3_fs;
    fp_capture_t x1_fs_capture_1;
    fp_capture_t x1_fs_capture_2;
    fp_capture_t x2_fs_capture;
    // Loads, moves, compares and injected quotients write the register file from X4
    // through port 1.
    logic x1_p1;
    logic x2_p1;
    logic x3_p1;
    logic x4_p1;
    logic x4_p1_live;
    logic x4_p1_lane;
    logic x4_fmisc_lane;
    logic x1_p1_lane;
    logic x2_p1_lane;
    logic x3_p1_lane;
    logic [4:0] x1_p1_rd;
    logic [4:0] x2_p1_rd;
    logic [4:0] x3_p1_rd;
    logic [4:0] x4_p1_rd;
    logic [63:0] x3_p1_value;
    logic [63:0] x4_p1_value;
    logic x1_fmisc;
    logic x2_fmisc;
    logic x3_fmisc;
    logic x3_fmisc_lane;
    logic x2_fmisc_lane;
    logic [63:0] fmisc_result;
    logic [31:0] converted;
    logic [4:0] fmisc_flags;
    logic [4:0] x4_flags;

    // Iterative units
    logic idiv_busy;            // from issue until the result is injected
    logic idiv_committed;       // the instruction has passed X3
    logic [4:0] idiv_rd;
    logic idiv_cancel;
    logic idiv_finishing;
    logic idiv_done;
    logic idiv_take;
    logic [31:0] idiv_result;
    logic fdiv_busy;
    logic fdiv_committed;
    logic [4:0] fdiv_rd;
    logic fdiv_cancel;
    logic fdiv_finishing;
    logic fdiv_done;
    logic fdiv_take;
    logic [63:0] fdiv_result;
    logic [4:0] fdiv_flags;
    logic [63:0] inject_value;
    logic [4:0] inject_flags;

    // System
    typedef enum logic [2:0] {SYS_IDLE, SYS_EXECUTE, SYS_COMMIT, SYS_WAIT, SYS_TRAP, SYS_REDIRECT, SYS_STOPPED} sys_state_t;
    sys_state_t sys_state;
    logic sys_done;             // the instruction in lane 0 leaves the issue stage
    logic sys_inject;
    logic sys_retire;
    logic quiet;
    logic quiet_q;
    logic empty;                // no instruction or side effect is in flight
    logic illegal_fp;
    logic interrupt_hold;       // stops issue so that the pipeline drains
    logic [31:2] slow_pc;
    logic slow_flush;
    logic [31:0] trap_cause;
    logic [31:0] trap_value;
    logic [31:2] trap_pc;
    logic [31:2] trap_target;
    logic [31:2] mepc;
    logic csr_valid;
    logic [31:0] csr_read;
    logic [31:0] csr_write;
    logic csr_write_enable;
    logic wake;
    logic interrupt_pending;
    logic [3:0] interrupt_cause;
    logic none_enabled;
    logic fp_off;
    logic [2:0] frm;
    logic frm_reserved;

    typedef enum logic [1:0] {
        MEMORY_IDLE,
        MEMORY_WAIT,    // a request is outstanding; no memory instruction may issue
        MEMORY_REPLAY,  // the response is near; the discarded instruction may issue
        MEMORY_DRAIN    // others wait until the response is stored
    } memory_state_t;
    memory_state_t memory_state;
    logic memory_open;
    logic fill;
    logic fill_busy;
    logic dcache_busy;
    logic [5:0] stores_outstanding;
    logic store_room;

    // Fetch, decode and the issue buffer
    frontend #(.RESET_PC(RESET_PC)) fetch (
        .clk(clk), .rst(rst), .out_valid(out_valid), .out_instruction(out_instruction), .out_tag(out_tag),
        .out_fault(out_fault), .consume(consume), .lookup_group(lookup_group), .pc_lookup(pc_lookup),
        .prediction_lookup(prediction_lookup), .indirect_target(indirect_target), .indirect_pop(indirect_pop),
        .redirect(redirect), .redirect_pc(redirect_pc), .redirect_history(redirect_history),
        .redirect_ras_pointer(redirect_ras_pointer), .redirect_ras_push(redirect_ras_push),
        .redirect_link(redirect_link), .resolution(resolution), .flush_caches(flush_caches), .busy(frontend_busy),
        .line_request(fetch_request), .line_address(fetch_address), .line_valid(line_q_valid && line_q_is_fetch),
        .line_error(line_q_error), .line_data(line_q)
    );

    for (genvar lane = 0; lane < 2; lane++) begin : decoders
        decoder #(.HART_ID(HART_ID)) decode (
            .instruction(out_instruction[lane]), .fetch_fault(lane == 0 && out_fault), .uop(decoded[lane].uop),
            .stops(stops[lane])
        );
        assign decoded[lane].raw = out_instruction[lane];
        assign decoded[lane].slot = out_tag[lane].slot;
        assign decoded[lane].predicted_taken = out_tag[lane].predicted_taken;
    end

    // The buffer accepts what fits without regard to this cycle's issue, which keeps
    // issue out of the frontend's paths. Four entries sustain two per cycle.
    always_comb begin
        accepted = 2'd0;
        if (buffered <= 3'd2) begin
            accepted = out_valid[1] ? 2'd2 : 2'(out_valid[0]);
        end
        else if (buffered == 3'd3) begin
            accepted = 2'(out_valid[0]);
        end
    end
    assign consume = accepted;

    // buffer holds what issue decides on, oldest first. upcoming is the buffer in the next
    // cycle if nothing leaves, followed by what moves in otherwise. The rest stays in two RAM banks that hold alternate
    // instructions, and bank_swap says that the odd bank holds the oldest.
    waiting_t [5:0] upcoming;
    logic [1:0] leaving;
    (* ram_style = "distributed" *) entry_t even_bank [4];
    (* ram_style = "distributed" *) entry_t odd_bank [4];
    entry_t even_entry;
    entry_t odd_entry;
    logic [2:0] head;
    logic [2:0] head_1;         // head + 1 and head + 2
    logic [2:0] head_2;
    logic [2:0] next_head;
    logic [2:0] tail;
    logic [2:0] tail_1;
    (* max_fanout = 40 *) logic [1:0] even_index;
    (* max_fanout = 40 *) logic [1:0] odd_index;
    (* max_fanout = 60 *) logic bank_swap;
    assign tail_1 = tail + 3'd1;
    assign head_1 = head + 3'd1;
    assign head_2 = head + 3'd2;
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            upcoming[i] = 3'(i) < buffered ? moved[i] : 3'(i) == buffered ? moved[4] : moved[5];
        end
        upcoming[4] = buffered[2] ? moved[4] : moved[5];
        upcoming[5] = moved[5];
        leaving = sys_done ? 2'd1 : issue[1] ? 2'd2 : 2'(issue[0]);
        next_head = leaving[1] ? head_2 : leaving[0] ? head_1 : head;
    end
    always_ff @(posedge clk) begin
        for (int i = 0; i < 4; i++) begin
            buffer[i] <= leaving[1] ? upcoming[i + 2] : leaving[0] ? upcoming[i + 1] : upcoming[i];
        end
        buffered <= buffered + 3'(accepted) - 3'(leaving);
        head <= next_head;
        tail <= tail + 3'(accepted);
        if (accepted != 2'd0) begin
            newest_rd <= accepted[1] ? out_instruction[1][11:7] : out_instruction[0][11:7];
        end
        even_index <= 2'((next_head + 3'd1) >> 1);
        odd_index <= next_head[2:1];
        bank_swap <= next_head[0];
        if (redirected || rst) begin
            buffered <= '0;
            head <= '0;
            tail <= '0;
            even_index <= '0;
            odd_index <= '0;
            bank_swap <= 1'b0;
        end
    end
    // At most four of the eight places are in use, so the two after tail are free.
    always_ff @(posedge clk) begin
        even_bank[tail[0] ? tail_1[2:1] : tail[2:1]] <= decoded[tail[0]];
        odd_bank[tail[2:1]] <= decoded[!tail[0]];
    end
    assign even_entry = even_bank[even_index];
    assign odd_entry = odd_bank[odd_index];
    assign is_entry = bank_swap ? {even_entry, odd_entry} : {odd_entry, even_entry};

    always_comb begin
        for (int lane = 0; lane < 2; lane++) begin
            is_part[lane] = buffer[lane].part;
            is_uop[lane] = is_entry[lane].uop;
            // Fields that are plain instruction bits come from raw, which spares RAM.
            is_uop[lane].rd = is_entry[lane].raw[11:7];
            is_uop[lane].fs1 = is_entry[lane].raw[19:15];
            is_uop[lane].fs2 = is_entry[lane].raw[24:20];
            is_uop[lane].fs3 = is_entry[lane].raw[31:27];
            is_uop[lane].funct3 = is_entry[lane].raw[14:12];
            is_uop[lane].fma_op = is_entry[lane].raw[3:2];
            is_uop[lane].is_double = is_entry[lane].raw[25];
            is_valid[lane] = buffered > 3'(lane);
            lookup_group[lane] = buffer[lane].group;
            is_pc[lane] = {pc_lookup[lane], is_entry[lane].slot};
            is_history[lane] = history_before(prediction_lookup[lane], is_entry[lane].slot);
        end
    end

    // Dependencies. An instruction meets the register numbers of those in flight when it
    // enters the buffer and of the two oldest in the buffer when they leave. In between
    // its origins and waits follow the pipeline, which never stalls. A redirect empties
    // the buffer one cycle later, so instructions that it discards need no regard.
    waiting_t [1:0] arriving;
    waiting_t [5:0] aged;       // the buffer, then arriving, as they are if nothing issues
    waiting_t [5:0] moved;      // in the next cycle
    logic [1:0] writes_int;
    logic [1:0] writes_fp;
    logic [4:0] newest_rd;      // of the youngest instruction accepted
    logic [1:0] x1_writes;
    logic [1:0] x2_writes;
    logic [1:0] x3_writes;

    // The youngest writer of a register hides the older ones in flight. Destinations are
    // compared at issue, whether or not the instructions issue, and each bit follows its
    // pair. same_xy[i][j]: lane i of stage x and lane j of stage y name one register.
    logic same_1;               // lanes 1 and 0 of X1
    logic same_2;
    logic same_3;
    logic [1:0][1:0] same_12;
    logic [1:0][1:0] same_13;
    logic [1:0][1:0] same_23;
    logic [1:0] x1_newest;      // writes, and no younger instruction in X1 to X3 writes the same
    logic [1:0] x2_newest;
    logic [1:0] x3_newest;
    always_ff @(posedge clk) begin
        for (int i = 0; i < 2; i++) begin
            for (int j = 0; j < 2; j++) begin
                same_12[i][j] <= is_part[i].rd == x1_uop[j].rd;
                same_13[i][j] <= is_part[i].rd == x2_uop[j].rd;
            end
        end
        same_1 <= buffer[1].follows.rd;
        same_2 <= same_1;
        same_3 <= same_2;
        same_23 <= same_12;
        // An injected result names another register, which nothing in flight writes.
        if (inject) begin
            same_1 <= 1'b0;
            same_12 <= '0;
            same_13 <= '0;
        end
    end
    always_comb begin
        x1_newest = x1_writes & ~{1'b0, x1_writes[1] && same_1};
        x2_newest = x2_writes & ~{1'b0, x2_writes[1] && same_2};
        x3_newest = x3_writes & ~{1'b0, x3_writes[1] && same_3};
        for (int i = 0; i < 2; i++) begin
            for (int j = 0; j < 2; j++) begin
                if (x1_writes[i] && same_12[i][j]) begin
                    x2_newest[j] = 1'b0;
                end
                if ((x1_writes[i] && same_13[i][j]) || (x2_writes[i] && same_23[i][j])) begin
                    x3_newest[j] = 1'b0;
                end
            end
        end
    end

    logic [1:0] x2_ready_next;
    logic [1:0] x3_ready_next;
    always_comb begin
        for (int lane = 0; lane < 2; lane++) begin
            x2_ready_next[lane] = (x1_uop[lane].result_early && !x1_late[lane]) || x1_uop[lane].result_word ||
                x1_uop[lane].unit == UNIT_JALR;
            x3_ready_next[lane] = x2_late[lane] ? x2_uop[lane].result_quick : !x2_uop[lane].result_slow;
        end
    end

    // The next cycle's unready bit and share of blocked for an operand with origin o in that
    // cycle, unless one of the instructions that issue writes it. A slow result passes X1
    // and X2 before anything can capture it.
    function automatic logic awaits(input origin_t o, input logic writer_0, input logic writer_1);
        return writer_1 ? is_part[1].is_divide : writer_0 ? is_part[0].is_divide :
            (o.x2_1 && !x2_ready_next[1]) || (o.x2_0 && !x2_ready_next[0]) ||
            (o.x3_1 && !x3_ready_next[1]) || (o.x3_0 && !x3_ready_next[0]) || o.divide;
    endfunction

    function automatic logic out_of_reach(input origin_t o, input logic writer_0, input logic writer_1);
        return writer_1 ? (is_part[1].is_divide || is_part[1].result_slow) :
            writer_0 ? (is_part[0].is_divide || is_part[0].result_slow) :
            (o.x2_1 && x1_uop[1].result_slow) || (o.x2_0 && x1_uop[0].result_slow) || o.divide;
    endfunction

    // The share of blocked of the floating-point operands.
    function automatic logic fp_out_of_reach(
        input fp_wait_t w, input logic writer_0, input logic writer_1, input logic for_store
    );
        return w.cycles[0] || w.divide || (writer_1 && !(for_store && is_part[1].writes_p1)) ||
            (writer_0 && !(for_store && is_part[0].writes_p1));
    endfunction

    function automatic match_t match(input issue_t part, input logic [4:0] rd);
        match_t m;
        m.rs1 = part.fs1 == rd;
        m.rs2 = part.fs2 == rd;
        m.rs3 = part.fs3 == rd;
        m.rd = part.rd == rd;
        return m;
    endfunction

    function automatic origin_t origin_age(input origin_t o);
        origin_t next;
        next = '0;
        next.x1_0 = o.divide && idiv_take;
        next.divide = o.divide && !idiv_take;
        next.x2_1 = o.x1_1;
        next.x2_0 = o.x1_0;
        next.x3_1 = o.x2_1;
        next.x3_0 = o.x2_0;
        next.x4_1 = o.x3_1;
        next.x4_0 = o.x3_0;
        return next;
    endfunction

    // A divide hides older writers of its register; no younger one passes it.
    function automatic origin_t origin_in_flight(input logic [4:0] index);
        origin_t o;
        logic hidden;
        o = '0;
        hidden = idiv_busy && idiv_rd == index;
        o.divide = hidden && index != '0;
        o.x1_1 = x1_newest[1] && x1_uop[1].rd == index && !hidden;
        o.x1_0 = x1_newest[0] && x1_uop[0].rd == index && !hidden;
        o.x2_1 = x2_newest[1] && x2_uop[1].rd == index && !hidden;
        o.x2_0 = x2_newest[0] && x2_uop[0].rd == index && !hidden;
        o.x3_1 = x3_newest[1] && x3_uop[1].rd == index && !hidden;
        o.x3_0 = x3_newest[0] && x3_uop[0].rd == index && !hidden;
        return origin_age(o);
    endfunction

    // Origin after the instructions that write the register leave the buffer.
    function automatic origin_t origin_after(input origin_t o, input logic writer_0, input logic writer_1);
        origin_t next;
        next = o;
        if (writer_1) begin
            next = '0;
            next.divide = is_part[1].is_divide;
            next.x1_1 = !is_part[1].is_divide;
        end
        else if (writer_0) begin
            next = '0;
            next.divide = is_part[0].is_divide;
            next.x1_0 = !is_part[0].is_divide;
        end
        return next;
    endfunction

    function automatic logic reads_fp(input issue_t part, input logic [4:0] rd);
        return (part.reads_fa && part.fs1 == rd) || (part.reads_fb && part.fs2 == rd) || (part.reads_fc && part.fs3 == rd);
    endfunction

    // A result of the fused unit can be read six cycles after issue and one that port 1
    // writes three cycles after. Store data can be captured two cycles later than read.
    function automatic fp_wait_t fp_age(input fp_wait_t w, input logic for_store);
        fp_wait_t next;
        next.cycles = w.cycles >> 1;
        next.divide = w.divide && !fdiv_take;
        if (w.divide && fdiv_take && !for_store) begin
            next.cycles |= 5'b00011;
        end
        return next;
    endfunction

    function automatic fp_wait_t fp_in_flight(input issue_t part);
        fp_wait_t w;
        w.cycles = '0;
        w.divide = fdiv_busy && reads_fp(part, fdiv_rd);
        for (int stage = 1; stage <= 4; stage++) begin
            if (fma_valid[stage] && reads_fp(part, fma_rd[stage])) begin
                w.cycles |= (part.is_memory ? 5'b00111 : 5'b11111) >> (stage - 1);
            end
        end
        if (x1_p1 && reads_fp(part, x1_p1_rd) && !part.is_memory) begin
            w.cycles |= 5'b00011;
        end
        return fp_age(w, part.is_memory);
    endfunction

    // The wait for a result that issues now.
    function automatic fp_wait_t fp_begin(input issue_t writer, input logic for_store);
        fp_wait_t w;
        w.divide = writer.is_fdivide;
        w.cycles = writer.is_fdivide ? '0 : for_store ? (writer.writes_p1 ? '0 : 5'b00111) :
            writer.writes_p1 ? 5'b00011 : 5'b11111;
        return w;
    endfunction

    function automatic fp_wait_t fp_after(
        input fp_wait_t w, input logic writer_0, input logic writer_1, input logic for_store
    );
        return w | ({6{writer_1}} & fp_begin(is_part[1], for_store)) | ({6{writer_0}} & fp_begin(is_part[0], for_store));
    endfunction

    always_comb begin
        for (int lane = 0; lane < 2; lane++) begin
            arriving[lane].group = out_tag[lane].group;
            arriving[lane].part = issue_part(decoded[lane].uop, stops[lane]);
            arriving[lane].part.rd = out_instruction[lane][11:7];
            arriving[lane].part.fs1 = out_instruction[lane][19:15];
            arriving[lane].part.fs2 = out_instruction[lane][24:20];
            arriving[lane].part.fs3 = out_instruction[lane][31:27];
            arriving[lane].a = origin_in_flight(arriving[lane].part.fs1);
            arriving[lane].b = origin_in_flight(arriving[lane].part.fs2);
            arriving[lane].fp = fp_in_flight(arriving[lane].part);
            arriving[lane].a_unready = 1'b0; // these three follow in moved
            arriving[lane].b_unready = 1'b0;
            arriving[lane].blocked = 1'b0;
            arriving[lane].follows = match(arriving[lane].part, lane == 0 ? newest_rd : out_instruction[0][11:7]);

            // Without the operand these stay clear for good.
            if (!arriving[lane].part.reads_a) begin
                arriving[lane].a = '0;
            end
            if (!arriving[lane].part.reads_b) begin
                arriving[lane].b = '0;
            end
        end

        aged[5:4] = arriving;
        for (int i = 0; i < 4; i++) begin
            aged[i] = buffer[i];
            aged[i].a = origin_age(buffer[i].a);
            aged[i].b = origin_age(buffer[i].b);
            aged[i].fp = fp_age(buffer[i].fp, buffer[i].part.is_memory);
        end

        // The instructions in IS count as issued. If one stays, it meets the same matches
        // again before anything behind it can issue.
        writes_int = {is_part[1].writes_int, is_part[0].writes_int};
        writes_fp = {is_part[1].writes_fp, is_part[0].writes_fp};
        for (int i = 0; i < 6; i++) begin
            match_t matches_0;
            match_t matches_1;
            logic [1:0] writer;     // bit n: the instruction in lane n is older
            logic [1:0] a;          // and it writes this operand
            logic [1:0] b;
            logic [1:0] fp;
            matches_0 = i == 1 ? buffer[1].follows : match(aged[i].part, is_part[0].rd);
            matches_1 = i == 2 ? buffer[2].follows : match(aged[i].part, is_part[1].rd);
            writer = is_valid & {i > 1, i > 0};
            a = writer & writes_int & {matches_1.rs1, matches_0.rs1} & {2{aged[i].part.reads_a}};
            b = writer & writes_int & {matches_1.rs2, matches_0.rs2} & {2{aged[i].part.reads_b}};
            fp = writer & writes_fp & (({matches_1.rs1, matches_0.rs1} & {2{aged[i].part.reads_fa}}) |
                ({matches_1.rs2, matches_0.rs2} & {2{aged[i].part.reads_fb}}) |
                ({matches_1.rs3, matches_0.rs3} & {2{aged[i].part.reads_fc}}));
            moved[i] = aged[i];
            moved[i].a = origin_after(aged[i].a, a[0], a[1]);
            moved[i].b = origin_after(aged[i].b, b[0], b[1]);
            moved[i].fp = fp_after(aged[i].fp, fp[0], fp[1], aged[i].part.is_memory);
            moved[i].a_unready = awaits(aged[i].a, a[0], a[1]);
            moved[i].b_unready = awaits(aged[i].b, b[0], b[1]);
            moved[i].blocked = out_of_reach(aged[i].a, a[0], a[1]) || out_of_reach(aged[i].b, b[0], b[1]) ||
                fp_out_of_reach(aged[i].fp, fp[0], fp[1], aged[i].part.is_memory);
        end
    end

    // Integer operands
    logic [1:0] x2_from_word;
    always_comb begin
        for (int lane = 0; lane < 2; lane++) begin
            x1_writes[lane] = x1_valid[lane] && x1_uop[lane].writes_int;
            x2_writes[lane] = x2_valid[lane] && x2_uop[lane].writes_int;
            x3_writes[lane] = x3_valid[lane] && x3_uop[lane].writes_int;
            x2_from_word[lane] = x2_uop[lane].result_word;
        end
    end

    function automatic operand_t resolve(input origin_t o, input logic unready);
        operand_t r;
        r.capture_1 = (o.x3_1 && !x3_ready[1]) ? TAKE_X4_1 : (o.x3_0 && !x3_ready[0]) ? TAKE_X4_0 : KEEP;
        r.capture_2 = (o.x1_1 && !x1_quick[1]) ? TAKE_X3_1 : (o.x1_0 && !x1_quick[0]) ? TAKE_X3_0 :
            (o.x2_1 && !x2_ready[1]) ? TAKE_X4_1 : (o.x2_0 && !x2_ready[0]) ? TAKE_X4_0 : KEEP;
        r.ready = !((o.x1_1 && !x1_quick[1]) || (o.x1_0 && !x1_quick[0]) || unready);
        return r;
    endfunction

    // An operand that does not come from the pipeline is a register, or the pc or zero for
    // a, or the immediate or four for b. jal adds four to its pc for the link.
    logic [3:0][4:0] int_index;
    logic [3:0] int_use_extra;
    logic [3:0] int_extra_index;
    logic [3:0][1:0][31:0] int_extra;
    logic [3:0][31:0] int_read;
    always_comb begin
        for (int lane = 0; lane < 2; lane++) begin
            int_index[2*lane] = is_part[lane].fs1;
            int_use_extra[2*lane] = !is_part[lane].reads_a;
            int_extra_index[2*lane] = !is_part[lane].a_is_pc;
            int_extra[2*lane] = {32'd0, is_pc[lane], 2'b00};
            int_index[2*lane+1] = is_part[lane].fs2;
            int_use_extra[2*lane+1] = !is_part[lane].reads_b;
            int_extra_index[2*lane+1] = is_part[lane].is_jal;
            int_extra[2*lane+1] = {32'd4, is_uop[lane].imm};
        end
    end
    regfile #(.WIDTH(32)) int_registers (
        .clk(clk), .write_enable(x4_writes & ~x4_dead), .write_index(x4_rd), .write_data(x4_value),
        .read_index(int_index), .use_extra(int_use_extra), .extra_index(int_extra_index), .extra(int_extra),
        .read_data(int_read)
    );

    // The last gate joins the sources that settle last: the ALUs of X1 and the word that
    // the data cache reads. The select signals are kept, so that each bit of the other
    // sources costs one 8:1 multiplexer.
    typedef struct packed {
        logic [2:0] source;
        logic [1:0] last;
    } pick_t;
    (* keep = "true" *) pick_t [1:0] is_a_pick;
    (* keep = "true" *) pick_t [1:0] is_b_pick;

    function automatic pick_t choose(input origin_t o);
        pick_t p;
        logic from_word;
        from_word = (o.x2_1 && x2_from_word[1]) || (o.x2_0 && x2_from_word[0]);
        p.source = {o.x2_1 || o.x2_0 || o.x3_1 || o.x3_0, o.x2_1 || o.x2_0 || o.x4_1 || o.x4_0,
            o.x2_1 || o.x3_1 || o.x4_1};
        p.last = {o.x1_1 || from_word, o.x1_0 || from_word};
        return p;
    endfunction

    function automatic logic [31:0] pick(input pick_t p, input logic [31:0] older);
        logic [31:0] value;
        case (p.source)
            3'b010: begin
                value = x4_value[0];
            end

            3'b011: begin
                value = x4_value[1];
            end

            3'b100: begin
                value = x3_fast[0];
            end

            3'b101: begin
                value = x3_fast[1];
            end

            3'b110: begin
                value = x2_result[0];
            end

            3'b111: begin
                value = x2_result[1];
            end

            default: begin
                value = older;
            end
        endcase
        case (p.last)
            2'b00: begin
                return value;
            end

            2'b01: begin
                return x1_out[0];
            end

            2'b10: begin
                return x1_out[1];
            end

            default: begin
                return x2_word;
            end
        endcase
    endfunction

    always_comb begin
        for (int lane = 0; lane < 2; lane++) begin
            is_a[lane] = resolve(buffer[lane].a, buffer[lane].a_unready);
            is_b[lane] = resolve(buffer[lane].b, buffer[lane].b_unready);
            is_a_pick[lane] = choose(buffer[lane].a);
            is_b_pick[lane] = choose(buffer[lane].b);
            is_a_value[lane] = pick(is_a_pick[lane], int_read[2*lane]);
            is_b_value[lane] = pick(is_b_pick[lane], int_read[2*lane+1]);
        end
    end

    // Floating-point operands
    assign is_fp_lane = !is_part[0].is_fp_arithmetic;
    assign is_store_lane = !is_part[0].is_memory;
    assign fp_index = {is_part[is_store_lane].fs2, is_part[is_fp_lane].fs3, is_part[is_fp_lane].fs2, is_part[is_fp_lane].fs1};
    regfile #(.WIDTH(64)) fp_registers (
        .clk(clk), .write_enable({x4_p1_live, fma_valid[6]}), .write_index({x4_p1_rd, fma_rd[6]}),
        .write_data({x4_p1_value, fma_result}), .read_index(fp_index), .use_extra(fp_use_extra),
        .extra_index(fp_from_x3), .extra({4{x3_p1_value, x4_p1_value}}), .read_data(fp_read)
    );
    always_comb begin
        for (int i = 0; i < 4; i++) begin
            fp_from_x3[i] = x3_p1 && x3_p1_rd == fp_index[i];
            fp_use_extra[i] = fp_from_x3[i] || (x4_p1 && x4_p1_rd == fp_index[i]);
        end
    end
    always_comb begin
        fp_store_capture_1 = FP_KEEP;
        fp_store_capture_2 = FP_KEEP;
        for (int i = 0; i < 4; i++) begin
            fp_operand[i] = (fma_valid[6] && fma_rd[6] == fp_index[i] && !fp_use_extra[i]) ? fma_result : fp_read[i];
        end

        // Store data can also be captured on the way to X3. Of several writers in
        // flight the youngest counts; the others finish before it.
        if (x1_p1 && x1_p1_rd == fp_index[3]) begin
            fp_store_capture_2 = FP_TAKE_P1;
        end
        else if (x2_p1 && x2_p1_rd == fp_index[3]) begin
            fp_store_capture_1 = FP_TAKE_P1;
        end
        else if (!(x3_p1 && x3_p1_rd == fp_index[3])) begin
            if (fma_valid[4] && fma_rd[4] == fp_index[3]) begin
                fp_store_capture_2 = FP_TAKE_FMA;
            end
            else if (fma_valid[5] && fma_rd[5] == fp_index[3]) begin
                fp_store_capture_1 = FP_TAKE_FMA;
            end
        end
    end

    // Issue
    logic [1:0] sources_ready;
    logic [1:0] units_ready;
    logic [10:0] conflicts;
    logic pair_allowed;
    logic a_on_first;       // lane 1 reads the result of lane 0
    logic b_on_first;
    assign a_on_first = is_part[0].writes_int && is_part[1].reads_a && buffer[1].follows.rs1;
    assign b_on_first = is_part[0].writes_int && is_part[1].reads_b && buffer[1].follows.rs2;
    always_comb begin
        for (int lane = 0; lane < 2; lane++) begin
            is_late[lane] = is_part[lane].can_be_late &&
                (!is_a[lane].ready || !is_b[lane].ready || is_part[lane].target_misaligned);
            sources_ready[lane] = !buffer[lane].blocked && (is_a[lane].ready || !is_part[lane].early_a) &&
                (is_b[lane].ready || !is_part[lane].early_b);
            units_ready[lane] = (memory_open || !is_part[lane].is_memory) &&
                (store_room || !is_part[lane].is_store) &&
                !(idiv_busy && (is_part[lane].is_divide || (is_part[lane].writes_int && is_part[lane].rd == idiv_rd))) &&
                !(fdiv_busy && (is_part[lane].is_fdivide || (is_part[lane].writes_fp && is_part[lane].rd == fdiv_rd))) &&
                // Port 1 writes four cycles after issue, so an older fused result with
                // the same destination must already have passed its second stage.
                !(is_part[lane].writes_p1 && ((fma_valid[1] && fma_rd[1] == is_part[lane].rd) ||
                    (fma_valid[2] && fma_rd[2] == is_part[lane].rd))) &&
                !is_part[lane].is_system && !(is_part[lane].is_fp && fp_off) &&
                !(is_part[lane].dynamic_rounding && frm_reserved);
        end

        // One bit for each reason why lane 1 cannot join lane 0.
        conflicts[0] = is_part[0].is_memory && is_part[1].is_memory;
        conflicts[1] = is_part[0].is_control && is_part[1].is_control;
        conflicts[2] = (is_part[0].is_jalr && is_part[1].is_memory) || (is_part[0].is_memory && is_part[1].is_jalr);
        conflicts[3] = is_part[0].is_multiply && is_part[1].is_multiply;
        conflicts[4] = is_part[0].is_fp_arithmetic && is_part[1].is_fp_arithmetic;
        conflicts[5] = is_part[0].writes_fp && ((is_part[1].reads_fa && buffer[1].follows.rs1) ||
            (is_part[1].reads_fb && buffer[1].follows.rs2) || (is_part[1].reads_fc && buffer[1].follows.rs3) ||
            (is_part[1].writes_fp && buffer[1].follows.rd));
        // x3_special and port 1 each serve one lane.
        conflicts[6] = is_part[0].writes_p1 && is_part[1].writes_p1;
        conflicts[7] = is_part[0].uses_special && is_part[1].uses_special;
        conflicts[8] = is_part[0].is_divide && (a_on_first || b_on_first ||
            (is_part[1].writes_int && buffer[1].follows.rd));
        // Lane 1 can take an X2 result of lane 0 at the end of X2.
        conflicts[9] = (a_on_first || b_on_first) &&
            (is_late[0] || !(is_part[0].result_early || is_part[0].result_word || is_part[0].is_jalr));
        conflicts[10] = (a_on_first && is_part[1].early_a) || (b_on_first && is_part[1].early_b);
    end
    assign pair_allowed = conflicts == '0;

    function automatic logic uses_special(input uop_t u);
        return u.writes_int && !u.result_early && !u.result_word && u.unit != UNIT_JALR;
    endfunction

    logic blocked;
    assign blocked = sys_state != SYS_IDLE || interrupt_hold || inject;
    logic issue_first;
    logic issue_second;
    assign issue_first = is_valid[0] && !blocked && sources_ready[0] && units_ready[0];
    assign issue_second = issue_first && is_valid[1] && sources_ready[1] && units_ready[1] && pair_allowed;
    assign issue = {issue_second, issue_first};

    // Memory instructions wait while a request is outstanding.
    assign memory_open = !dcache_busy && (memory_state == MEMORY_IDLE || memory_state == MEMORY_REPLAY ||
        (memory_state == MEMORY_DRAIN && !reply_waiting && !fill_busy));
    always_ff @(posedge clk) begin
        case (memory_state)
            MEMORY_WAIT: begin
                if (line_soon) begin
                    memory_state <= MEMORY_REPLAY;
                end
            end

            MEMORY_REPLAY: begin
                if ((issue[0] && is_part[0].is_memory) || (issue[1] && is_part[1].is_memory)) begin
                    memory_state <= MEMORY_DRAIN;
                end
            end

            MEMORY_DRAIN: begin
                if (!reply_waiting && !fill_busy) begin
                    memory_state <= MEMORY_IDLE;
                end
            end

            default: begin
            end
        endcase
        if (data_request) begin
            memory_state <= MEMORY_WAIT;
        end
        if (rst) begin
            memory_state <= MEMORY_IDLE;
        end
    end

    // IS to X1
    logic is_multiply_first;
    assign is_multiply_first = is_part[0].is_multiply;
    always_ff @(posedge clk) begin
        for (int lane = 0; lane < 2; lane++) begin
            x1_uop[lane] <= is_uop[lane];
            if (is_part[lane].is_divide) begin
                x1_uop[lane].writes_int <= 1'b0; // the injected result writes
            end
            x1_late[lane] <= is_late[lane];
            x1_quick[lane] <= is_part[lane].result_quick && !is_late[lane];
            x1_predicted[lane] <= is_entry[lane].predicted_taken;
            x1_pc[lane] <= is_pc[lane];
            x1_history[lane] <= is_history[lane];
            x1_prediction[lane] <= prediction_lookup[lane];
            x1_a[lane] <= is_a_value[lane];
            x1_b[lane] <= is_b_value[lane];
            x1_a_capture_1[lane] <= is_a[lane].capture_1;
            x1_a_capture_2[lane] <= is_a[lane].capture_2;
            x1_b_capture_1[lane] <= is_b[lane].capture_1;
            x1_b_capture_2[lane] <= is_b[lane].capture_2;
            x1_valid[lane] <= issue[lane] && !redirected;
            x1_counts[lane] <= issue[lane] && !redirected;
        end
        if (a_on_first) begin
            x1_a_capture_1[1] <= KEEP;
            x1_a_capture_2[1] <= TAKE_X2_0;
            x1_late[1] <= is_part[1].can_be_late;
            x1_quick[1] <= 1'b0;
        end
        if (b_on_first) begin
            x1_b_capture_1[1] <= KEEP;
            x1_b_capture_2[1] <= TAKE_X2_0;
            x1_late[1] <= is_part[1].can_be_late;
            x1_quick[1] <= 1'b0;
        end
        x1_control_lane <= !is_part[0].is_control;
        x1_memory_lane <= !(is_part[0].is_memory || is_part[0].is_jalr);
        x1_multiply_lane <= !is_multiply_first;
        x1_fp_lane <= is_fp_lane;
        x1_multiply_funct3 <= is_multiply_first ? is_uop[0].funct3 : is_uop[1].funct3;
        x1_multiply_funct5 <= is_multiply_first ? is_uop[0].funct5 : is_uop[1].funct5;

        // An injected result travels as an X3 result of lane 0.
        x1_inject <= inject;
        x1_fdivide <= 1'b0;
        for (int lane = 0; lane < 2; lane++) begin
            if (issue[lane] && !redirected && is_part[lane].is_fdivide) begin
                x1_fdivide <= 1'b1;
            end
        end
        if (inject) begin
            x1_uop[0] <= '0;
            x1_uop[0].unit <= UNIT_FMISC;
            x1_uop[0].rd <= idiv_take ? idiv_rd : fdiv_take ? fdiv_rd : is_part[0].rd;
            x1_uop[0].writes_int <= idiv_take ? idiv_rd != '0 : !fdiv_take;
            x1_valid[0] <= 1'b1;
            x1_late[0] <= 1'b0;
            x1_quick[0] <= 1'b0;
        end
        if (rst) begin
            x1_valid <= '0;
            x1_counts <= '0;
            x1_inject <= 1'b0;
            x1_fdivide <= 1'b0;
        end
    end

    // An operand that a waiting instruction picks up at the end of X1 or X2.
    function automatic logic [31:0] capture_at_x1(input capture_t kind, input logic [31:0] held);
        return kind == TAKE_X4_1 ? x4_value[1] : kind == TAKE_X4_0 ? x4_value[0] : held;
    endfunction

    // The outputs of the late ALUs join last.
    function automatic logic [31:0] capture_at_x2(input capture_t kind, input logic [31:0] held);
        logic [31:0] value;
        case (kind)
            TAKE_X3_0: begin
                value = x3_other[0];
            end

            TAKE_X3_1: begin
                value = x3_other[1];
            end

            TAKE_X4_0: begin
                value = x4_value[0];
            end

            TAKE_X4_1: begin
                value = x4_value[1];
            end

            TAKE_X2_0: begin
                value = x2_from_word[0] ? x2_word : x2_result[0];
            end

            default: begin
                value = held;
            end
        endcase
        return (kind == TAKE_X3_0 && x3_late[0]) ? x3_alu[0] : (kind == TAKE_X3_1 && x3_late[1]) ? x3_alu[1] : value;
    endfunction

    // X1: early ALUs, address, branch resolution
    for (genvar lane = 0; lane < 2; lane++) begin : early_alus
        alu execute (
            .op(x1_uop[lane].alu), .a(x1_a[lane]), .b(x1_b[lane]),
            .result(x1_result[lane]), .quick(x1_out[lane]), .equal(x1_equal[lane]), .less(x1_less[lane])
        );
    end

    function automatic logic condition(input uop_t u, input logic equal, input logic less);
        return u.is_jal || ((u.funct3[2] ? less : equal) ^ u.funct3[0]);
    endfunction

    // if_taken or if_not_taken by the direction of a branch. The comparison settles last
    // and passes one gate.
    function automatic logic outcome(
        input uop_t u, input logic equal, input logic less, input logic if_taken, input logic if_not_taken
    );
        logic if_true;
        logic if_false;
        if_true = (u.funct3[0] && !u.is_jal) ? if_not_taken : if_taken;
        if_false = (u.funct3[0] || u.is_jal) ? if_taken : if_not_taken;
        return (u.funct3[2] ? less : equal) ? if_true : if_false;
    endfunction

    assign x1_address = x1_a[x1_memory_lane] + x1_uop[x1_memory_lane].imm;
    always_comb begin
        logic [31:2] step;
        // For jalr the sum is the link; its target comes from the address adder.
        step = (x1_predicted[x1_control_lane] || x1_uop[x1_control_lane].unit == UNIT_JALR) ? 30'd1 :
            x1_uop[x1_control_lane].imm[31:2];
        x1_alternative = x1_pc[x1_control_lane] + step;
        x1_taken = condition(x1_uop[x1_control_lane], x1_equal[x1_control_lane], x1_less[x1_control_lane]);
        for (int lane = 0; lane < 2; lane++) begin
            logic resolves;
            resolves = x1_valid[lane] && !redirected && x1_control_lane == 1'(lane) &&
                x1_uop[lane].unit == UNIT_BRANCH && !x1_late[lane];
            x1_redirect[lane] = outcome(x1_uop[lane], x1_equal[lane], x1_less[lane],
                resolves && !x1_predicted[lane], resolves && x1_predicted[lane]);
        end
        // An injected result belongs to an instruction that has already passed X3.
        x1_dead[0] = (x3_flush || late_redirect || redirected) && !x1_inject;
        x1_dead[1] = x3_flush || late_redirect || redirected;
    end

    always_ff @(posedge clk) begin
        for (int lane = 0; lane < 2; lane++) begin
            x2_valid[lane] <= x1_valid[lane] && !x1_dead[lane];
            x2_counts[lane] <= x1_counts[lane];
            x2_uop[lane] <= x1_uop[lane];
            x2_late[lane] <= x1_late[lane];
            x2_ready[lane] <= x2_ready_next[lane];
            x2_predicted[lane] <= x1_predicted[lane];
            x2_pc[lane] <= x1_pc[lane];
            x2_history[lane] <= x1_history[lane];
            x2_prediction[lane] <= x1_prediction[lane];
            x2_a[lane] <= capture_at_x1(x1_a_capture_1[lane], x1_a[lane]);
            x2_b[lane] <= capture_at_x1(x1_b_capture_1[lane], x1_b[lane]);
            x2_a_capture[lane] <= x1_a_capture_2[lane];
            x2_b_capture[lane] <= x1_b_capture_2[lane];
            x2_result[lane] <= x1_uop[lane].unit == UNIT_JALR ? {x1_alternative, 2'b00} : x1_result[lane];
        end
        x2_control_lane <= x1_control_lane;
        x2_memory_lane <= x1_memory_lane;
        x2_address <= x1_address;
        x2_alternative <= x1_alternative;
        x2_taken <= x1_taken;
        x2_inject <= x1_inject;
        x2_redirected <= x1_redirect != '0;
        redirected <= redirect != '0;
        if (rst) begin
            x2_valid <= '0;
            x2_inject <= 1'b0;
            x2_redirected <= 1'b0;
            redirected <= 1'b0;
        end
    end

    // X2: data cache output and exception detection
    uop_t x2_memory;
    logic [1:0][31:0] x2_a_next;
    logic [1:0][31:0] x2_b_next;
    logic x2_exclusive;     // LR, SC or AMO
    logic x2_writes_memory; // reported as a store fault
    always_comb begin
        x2_memory = x2_uop[x2_memory_lane];
        x2_is_memory = x2_valid[x2_memory_lane] && x2_memory.unit == UNIT_MEMORY;
        x2_is_store = x2_memory.memory_op == MEM_STORE;
        x2_exclusive = x2_memory.memory_op != MEM_LOAD && !x2_is_store;
        x2_writes_memory = x2_memory.memory_op != MEM_LOAD && x2_memory.memory_op != MEM_LR;
        x2_in_ram = x2_address[31:RAM_W] == RAM_BASE[31:RAM_W];
        x2_replay = x2_is_memory && reply_valid;
        x2_store = x2_is_memory && x2_is_store && x2_in_ram;
        case (x2_memory.funct3[1:0])
            2'd0: begin
                x2_misaligned = 1'b0;
            end

            2'd1: begin
                x2_misaligned = x2_address[0];
            end

            2'd2: begin
                x2_misaligned = |x2_address[1:0];
            end

            default: begin
                x2_misaligned = |x2_address[2:0];
            end
        endcase

        for (int lane = 0; lane < 2; lane++) begin
            x2_a_next[lane] = capture_at_x2(x2_a_capture[lane], x2_a[lane]);
            x2_b_next[lane] = capture_at_x2(x2_b_capture[lane], x2_b[lane]);
        end
    end
    // The second term discards lane 1 behind a branch that x1_redirect resolved.
    assign x2_dead = {x3_flush || late_redirect || (x2_redirected && !x2_control_lane), (x3_flush || late_redirect) && !x2_inject};
    // The path to follow if the control instruction was predicted wrongly.
    assign x2_restart_pc = x2_uop[x2_control_lane].unit == UNIT_JALR ? x2_address[31:2] : x2_alternative;
    assign indirect_pop = x2_valid[x2_control_lane] && x2_uop[x2_control_lane].unit == UNIT_JALR &&
        x2_predicted[x2_control_lane];

    always_ff @(posedge clk) begin
        for (int lane = 0; lane < 2; lane++) begin
            x3_valid[lane] <= x2_valid[lane] && !x2_dead[lane];
            x3_counts[lane] <= x2_counts[lane];
            x3_uop[lane] <= x2_uop[lane];
            x3_late[lane] <= x2_late[lane];
            x3_ready[lane] <= x3_ready_next[lane];
            x3_predicted[lane] <= x2_predicted[lane];
            x3_pc[lane] <= x2_pc[lane];
            x3_history[lane] <= x2_history[lane];
            x3_prediction[lane] <= x2_prediction[lane];
            x3_a[lane] <= x2_a_next[lane];
            x3_b[lane] <= x2_b_next[lane];
            x3_result[lane] <= x2_result[lane];
            x3_source[lane] <= x2_late[lane] ? X3_LATE : uses_special(x2_uop[lane]) ? X3_SPECIAL :
                x2_from_word[lane] ? X3_WORD : X3_RESULT;
        end
        x3_from_load <= x2_uop[!uses_special(x2_uop[0])].unit == UNIT_MEMORY;
        x3_from_multiplier <= x2_uop[!uses_special(x2_uop[0])].unit == UNIT_MULTIPLY;
        x3_word <= x2_word;
        x3_load_funct3 <= x2_memory.funct3;
        x3_control_lane <= x2_control_lane;
        x3_memory_lane <= x2_memory_lane;
        x3_inject <= x2_inject;
        x3_address <= x2_address;
        x3_early_taken <= x2_taken;
        x3_beat <= x2_beat;
        x3_hit <= x2_hit;
        x3_store <= x2_store && !x2_replay && !x2_misaligned;

        x3_alternative <= x2_restart_pc;
        x3_target_wrong <= x2_uop[x2_control_lane].unit == UNIT_JALR &&
            (!x2_predicted[x2_control_lane] || indirect_target != x2_address[31:2]);
        x3_jump_fault <= x2_uop[x2_control_lane].unit == UNIT_JALR && x2_address[1];

        x3_kind <= x2_memory.memory_op == MEM_LR ? REQUEST_LR : x2_memory.memory_op == MEM_SC ? REQUEST_SC :
            x2_memory.memory_op == MEM_AMO ? REQUEST_AMO : x2_in_ram ? REQUEST_LINE :
            x2_is_store ? REQUEST_BUS_WRITE : REQUEST_BUS_READ;
        x3_request <= x2_is_memory && !x2_misaligned && !x2_replay && (x2_in_ram ?
            (x2_exclusive || (!x2_is_store && !x2_hit)) : !x2_exclusive);
        x3_memory_fault <= x2_is_memory && (x2_misaligned || (x2_replay && reply_error) || (x2_exclusive && !x2_in_ram));
        x3_cause <= {2'b01, x2_writes_memory, !x2_misaligned};
        if (rst) begin
            x3_valid <= '0;
            x3_inject <= 1'b0;
            x3_request <= 1'b0;
            x3_memory_fault <= 1'b0;
            x3_store <= 1'b0;
        end
    end

    // X3: late ALUs, results, completion
    for (genvar lane = 0; lane < 2; lane++) begin : late_alus
        alu execute (
            .op(x3_uop[lane].alu), .a(x3_a[lane]), .b(x3_b[lane]),
            .result(x3_alu[lane]), .quick(x3_quick[lane]), .equal(x3_equal[lane]), .less(x3_less[lane])
        );
    end

    logic [31:0] multiply_result;
    multiplier multiply (
        .clk(clk), .is_count(x1_multiply_funct5[4]), .count_op(x1_multiply_funct5[1:0]),
        .funct3(x1_multiply_funct3[1:0]), .a(x1_a[x1_multiply_lane]), .b(x1_b[x1_multiply_lane]),
        .result(multiply_result)
    );

    uop_t x3_memory;
    uop_t x3_control;
    always_comb begin
        logic [15:0] half;
        logic [7:0] byte_value;
        x3_memory = x3_uop[x3_memory_lane];
        x3_control = x3_uop[x3_control_lane];

        half = x3_address[1] ? x3_word[31:16] : x3_word[15:0];
        byte_value = x3_address[0] ? half[15:8] : half[7:0];
        x3_loaded = x3_load_funct3[0] ? {{16{half[15] && !x3_load_funct3[2]}}, half} :
            {{24{byte_value[7] && !x3_load_funct3[2]}}, byte_value};

        x3_special = x3_from_load ? x3_loaded : x3_from_multiplier ? multiply_result :
            x3_inject ? inject_value[31:0] : fmisc_result[31:0];
        for (int lane = 0; lane < 2; lane++) begin
            case (x3_source[lane])
                X3_SPECIAL: begin
                    x3_other[lane] = x3_special;
                end

                X3_WORD: begin
                    x3_other[lane] = x3_word;
                end

                default: begin
                    x3_other[lane] = x3_result[lane];
                end
            endcase
            x3_fast[lane] = x3_source[lane] == X3_LATE ? x3_quick[lane] : x3_other[lane];
            x3_out[lane] = x3_source[lane] == X3_LATE ? x3_alu[lane] : x3_other[lane];
        end
    end

    // Everything that x3_flush depends on is known at the start of X3.
    always_comb begin
        x3_live = x3_valid & ~{late_redirect, late_redirect && !x3_inject};
        x3_taken = x3_control.unit == UNIT_JALR ||
            (x3_late[x3_control_lane] ? condition(x3_control, x3_equal[x3_control_lane], x3_less[x3_control_lane]) :
            x3_early_taken);
        x3_branch_late = x3_control.unit == UNIT_BRANCH && x3_late[x3_control_lane];
        x3_jump_stop = x3_control.unit == UNIT_JALR && (x3_target_wrong || x3_jump_fault);
        for (int lane = 0; lane < 2; lane++) begin
            x3_incomplete[lane] = x3_live[lane] && (
                (x3_memory_lane == 1'(lane) && (x3_request || x3_memory_fault)) ||
                (x3_control_lane == 1'(lane) && x3_control.unit == UNIT_JALR && x3_jump_fault));
            x3_stop[lane] = x3_incomplete[lane] || (x3_live[lane] && x3_control_lane == 1'(lane) && x3_jump_stop);
        end
        x3_flush = |x3_stop;
        x3_dead[0] = !x3_live[0] || x3_incomplete[0];
        x3_dead[1] = !x3_live[1] || x3_incomplete[1] || x3_stop[0];
    end

    always_comb begin
        logic [31:0] value;
        logic [7:0] size_mask;
        value = x3_b[x3_memory_lane];
        case (x3_memory.funct3[1:0])
            2'd0: begin
                x3_store_data = {8{value[7:0]}};
                size_mask = 8'h01;
            end

            2'd1: begin
                x3_store_data = {4{value[15:0]}};
                size_mask = 8'h03;
            end

            2'd2: begin
                x3_store_data = {2{x3_memory.is_fp_memory ? x3_fs[31:0] : value}};
                size_mask = 8'h0f;
            end

            default: begin
                x3_store_data = x3_fs;
                size_mask = 8'hff;
            end
        endcase
        x3_mask = size_mask << x3_address[2:0];
    end

    // A request that follows a late branch in lane 0 waits one cycle for its outcome.
    logic request_ready;
    logic request_waits;
    logic request_held;
    assign data_sample = x3_request && x3_live[x3_memory_lane] && !(x3_memory_lane && x3_stop[0]);
    assign request_waits = x3_memory_lane && !x3_control_lane && x3_live[0] && x3_branch_late;
    assign request_ready = data_sample && !request_waits;
    assign data_request = request_ready || (request_held && !late_redirect);
    always_ff @(posedge clk) begin
        request_held <= data_sample && request_waits;
        if (rst) begin
            request_held <= 1'b0;
        end
    end
    assign data_kind = x3_kind;
    assign data_function = x3_memory.funct5;
    assign data_address = x3_address;
    assign data_payload = x3_store_data;
    assign data_mask = x3_mask;

    // The predictor trains on instructions that complete.
    always_comb begin
        resolution.valid = x3_control.is_control && !x3_dead[x3_control_lane] && !x3_control.target_misaligned;
        resolution.conditional = x3_control.unit == UNIT_BRANCH && !x3_control.is_jal;
        resolution.taken = x3_taken;
        resolution.allocate = x3_taken && (!x3_predicted[x3_control_lane] || x3_target_wrong);
        resolution.is_call = x3_control.is_call;
        resolution.is_return = x3_control.is_return;
        resolution.is_indirect = x3_control.unit == UNIT_JALR;
        resolution.pc = x3_pc[x3_control_lane];
        resolution.target = x3_alternative;
        resolution.prediction = x3_prediction[x3_control_lane];
    end

    // Restart. X3 is older than X1, and a slow redirect happens in an empty pipeline.
    // A late branch redirects from X4, which keeps its comparison out of the fetch
    // paths and overrides what the frontend did meanwhile.
    typedef struct packed {
        logic [31:2] pc;
        logic [11:0] history;
        logic [2:0] ras_pointer;
        logic ras_push;
    } restart_t;
    restart_t x1_restart;
    restart_t x3_restart;
    restart_t late_restart;
    restart_t restart;
    restart_t x3_memory_restart;  // to the memory instruction itself
    restart_t x3_control_restart; // to the path that the control instruction takes
    logic x3_memory_stops;

    // Restart after a control instruction that went the way not predicted.
    function automatic restart_t follow(
        input uop_t u, input prediction_t p, input logic [11:0] before_branch, input logic predicted,
        input logic [31:2] pc
    );
        restart_t r;
        r.pc = pc;
        r.history = (u.unit == UNIT_BRANCH && !u.is_jal) ? {before_branch[10:0], !predicted} : before_branch;
        r.ras_pointer = p.ras_pointer - 3'(u.is_return);
        r.ras_push = u.is_call;
        return r;
    endfunction

    always_comb begin
        x1_restart = follow(x1_uop[x1_control_lane], x1_prediction[x1_control_lane], x1_history[x1_control_lane],
            x1_predicted[x1_control_lane], x1_alternative);

        // The older of the instructions that stop decides.
        x3_memory_stops = x3_live[x3_memory_lane] && (x3_request || x3_memory_fault) &&
            !(x3_memory_lane && x3_stop[0]);
        x3_restart = x3_memory_stops ? x3_memory_restart : x3_control_restart;

        redirect = {late_redirect || x3_flush || sys_state == SYS_REDIRECT, x1_redirect};
        restart = late_redirect ? late_restart : x3_flush ? x3_restart : x1_restart;
        redirect_pc = sys_state == SYS_REDIRECT ? slow_pc : restart.pc;
        redirect_history = restart.history;
        redirect_ras_pointer = restart.ras_pointer;
        redirect_ras_push = restart.ras_push && sys_state != SYS_REDIRECT;
    end
    logic [1:0] late_resolution; // a late branch in this lane restarts fetch or faults
    always_comb begin
        for (int lane = 0; lane < 2; lane++) begin
            logic resolves;
            resolves = x3_control_lane == 1'(lane) && x3_uop[lane].unit == UNIT_BRANCH && x3_late[lane] &&
                !x3_dead[lane];
            late_resolution[lane] = outcome(x3_uop[lane], x3_equal[lane], x3_less[lane],
                resolves && (!x3_predicted[lane] || x3_uop[lane].target_misaligned),
                resolves && x3_predicted[lane]);
        end
    end
    assign x4_dead = {late_redirect && (!late_lane || late_fault), late_redirect && !late_lane && late_fault};

    // The link that a restart pushes follows one cycle after redirect.
    logic x3_flushed;
    assign redirect_link = x3_flushed ? x4_value[x4_control_lane][31:2] : x2_result[x2_control_lane][31:2];
    always_ff @(posedge clk) begin
        x3_flushed <= x3_flush;
        x3_memory_restart.pc <= x2_pc[x2_memory_lane];
        x3_memory_restart.history <= x2_history[x2_memory_lane];
        x3_memory_restart.ras_pointer <= x2_prediction[x2_memory_lane].ras_pointer;
        x3_memory_restart.ras_push <= 1'b0;
        x3_control_restart <= follow(x2_uop[x2_control_lane], x2_prediction[x2_control_lane], x2_history[x2_control_lane],
            x2_predicted[x2_control_lane], x2_restart_pc);
        late_redirect <= late_resolution != 2'b00;
        late_fault <= x3_control.target_misaligned && x3_taken;
        late_lane <= x3_control_lane;
        late_restart <= x3_control_restart;
        if (rst) begin
            late_redirect <= 1'b0;
        end
    end

    // X4: register and cache write, store queue
    always_ff @(posedge clk) begin
        for (int lane = 0; lane < 2; lane++) begin
            x4_writes[lane] <= x3_uop[lane].writes_int && !x3_dead[lane];
            x4_rd[lane] <= x3_uop[lane].rd;
            x4_value[lane] <= x3_uop[lane].result_slow ? converted : x3_out[lane];
            x4_counts[lane] <= x3_counts[lane] && !x3_dead[lane];
            x4_pc[lane] <= x3_pc[lane];
        end
        x4_store <= x3_store && !x3_dead[x3_memory_lane];
        x4_hit <= x3_hit;
        x4_address <= x3_address;
        x4_memory_lane <= x3_memory_lane;
        x4_control_lane <= x3_control_lane;
        x4_target <= x3_alternative;
        x4_cause <= x3_cause;
        x4_memory_fault <= x3_memory_fault && x3_live[x3_memory_lane] && !(x3_memory_lane && x3_stop[0]);
        x4_jump_fault <= x3_control.unit == UNIT_JALR && x3_jump_fault && x3_live[x3_control_lane] &&
            !(x3_control_lane && x3_stop[0]);
        x4_store_data <= x3_store_data;
        x4_store_mask <= x3_mask;
        if (rst) begin
            x4_writes <= '0;
            x4_counts <= '0;
            x4_store <= 1'b0;
            x4_memory_fault <= 1'b0;
            x4_jump_fault <= 1'b0;
        end
    end
    assign x4_store_live = x4_store && !x4_dead[x4_memory_lane];
    assign store_push = x4_store_live;
    assign store_address = x4_address[31:3];
    assign store_data = x4_store_data;
    assign store_mask = x4_store_mask;

    always_ff @(posedge clk) begin
        stores_outstanding <= stores_outstanding + 6'(x4_store_live) - 6'(store_credit);
        // Up to five stores can be past this check or in it.
        store_room <= stores_outstanding < 6'(STORE_QUEUE_DEPTH - 6);
        if (rst) begin
            stores_outstanding <= '0;
            store_room <= 1'b0;
        end
    end

    // Data cache and line responses
    always_ff @(posedge clk) begin
        line_q_valid <= line_valid;
        line_q_is_fetch <= line_is_fetch;
        line_q_error <= line_error;
        if (line_valid) begin
            line_q <= line_data;
        end
        invalidate_q <= invalidate_valid;
        invalidate_line_q <= invalidate_line;
        if (data_sample) begin
            request_address <= data_address[31:3];
            reply_is_line <= data_kind == REQUEST_LINE;
        end
        if (data_request) begin
            reply_waiting <= 1'b1;
        end
        if (x2_replay) begin
            reply_valid <= 1'b0;
        end
        if (line_valid && !line_is_fetch) begin
            reply_valid <= 1'b1;
            reply_waiting <= 1'b0;
            reply_error <= line_error;
            reply_data <= line_data[64*request_address[4:3] +: 64];
        end
        if (rst) begin
            line_q_valid <= 1'b0;
            invalidate_q <= 1'b0;
            reply_valid <= 1'b0;
            reply_waiting <= 1'b0;
        end
    end
    assign fill = line_q_valid && !line_q_is_fetch && !line_q_error && reply_is_line;

    dcache data_cache (
        .clk(clk), .rst(rst), .busy(dcache_busy), .x1_address(x1_address), .x2_hit(x2_hit), .x2_word(x2_word),
        .x2_beat(x2_beat), .x2_replay(x2_replay), .replay_data(reply_data), .x2_store(x2_store),
        .x3_store(x3_store), .x3_address(x3_address[31:3]), .x3_store_data(x3_store_data), .x3_store_mask(x3_mask),
        .x4_store(x4_store_live && x4_hit), .x4_address(x4_address[31:3]), .x4_store_data(x4_store_data),
        .x4_store_mask(x4_store_mask), .fill(fill), .fill_line(request_address[31:5]), .fill_data(line_q),
        .fill_data_changes(line_valid), .fill_busy(fill_busy), .invalidate(invalidate_q),
        .invalidate_line(invalidate_line_q)
    );

    // Floating point
    uop_t x1_fp;
    always_ff @(posedge clk) begin
        x1_fp <= is_uop[is_fp_lane];
        x1_fa <= fp_operand[0];
        x1_fb <= fp_operand[1];
        x1_fc <= fp_operand[2];
        x1_rounding <= is_uop[is_fp_lane].funct3 == 3'd7 ? frm : is_uop[is_fp_lane].funct3;
        x1_fs <= fp_operand[3];
        x1_fs_capture_1 <= fp_store_capture_1;
        x1_fs_capture_2 <= fp_store_capture_2;
        x2_fs <= x1_fs_capture_1 == FP_TAKE_FMA ? fma_result : x1_fs_capture_1 == FP_TAKE_P1 ? x3_p1_value : x1_fs;
        x2_fs_capture <= x1_fs_capture_2;
        x3_fs <= x2_fs_capture == FP_TAKE_FMA ? fma_result : x2_fs_capture == FP_TAKE_P1 ? x3_p1_value : x2_fs;

        fma_valid[1] <= issue[is_fp_lane] && is_uop[is_fp_lane].unit == UNIT_FMA && !redirected;
        fma_valid[2] <= fma_valid[1] && !x1_dead[fma_lane[1]];
        fma_valid[3] <= fma_valid[2] && !x2_dead[fma_lane[2]];
        fma_valid[4] <= fma_valid[3] && !x3_dead[fma_lane[3]];
        fma_valid[5] <= fma_valid[4] && !x4_dead[fma_lane[4]];
        fma_valid[7:6] <= fma_valid[6:5];
        fma_rd <= {fma_rd[5:1], is_part[is_fp_lane].rd};
        fma_lane <= {fma_lane[3:1], is_fp_lane};

        x1_p1 <= 1'b0;
        x1_p1_lane <= 1'b0;
        x1_p1_rd <= is_part[0].rd;
        x1_fmisc <= issue[is_fp_lane] && is_uop[is_fp_lane].unit == UNIT_FMISC && !redirected;
        if (is_part[0].writes_p1) begin
            x1_p1 <= issue[0] && !redirected;
        end
        else if (is_part[1].writes_p1) begin
            x1_p1 <= issue[1] && !redirected;
            x1_p1_lane <= 1'b1;
            x1_p1_rd <= is_part[1].rd;
        end
        if (inject) begin
            x1_p1 <= fdiv_take;
            x1_p1_lane <= 1'b0;
            x1_p1_rd <= fdiv_rd;
        end
        x2_p1 <= x1_p1 && !x1_dead[x1_p1_lane];
        x2_p1_lane <= x1_p1_lane;
        x2_p1_rd <= x1_p1_rd;
        x2_fmisc <= x1_fmisc && !x1_dead[x1_fp_lane];
        x2_fmisc_lane <= x1_fp_lane;
        x3_p1 <= x2_p1 && !x2_dead[x2_p1_lane];
        x3_p1_lane <= x2_p1_lane;
        x3_p1_rd <= x2_p1_rd;
        x3_fmisc <= x2_fmisc && !x2_dead[x2_fmisc_lane];
        x3_fmisc_lane <= x2_fmisc_lane;
        x4_p1 <= x3_p1 && !x3_dead[x3_p1_lane];
        x4_p1_lane <= x3_p1_lane;
        x4_p1_rd <= x3_p1_rd;
        x4_fmisc_lane <= x3_fmisc_lane;
        x4_p1_value <= x3_p1_value;
        x4_flags <= (x3_fmisc && !x3_dead[x3_fmisc_lane]) ? fmisc_flags : '0;
        if (rst) begin
            fma_valid <= '0;
            x1_p1 <= 1'b0;
            x2_p1 <= 1'b0;
            x3_p1 <= 1'b0;
            x4_p1 <= 1'b0;
            x1_fmisc <= 1'b0;
            x2_fmisc <= 1'b0;
            x3_fmisc <= 1'b0;
            x4_flags <= '0;
        end
    end
    assign x4_p1_live = x4_p1 && !x4_dead[x4_p1_lane];
    assign x3_p1_value = x3_inject ? inject_value : (x3_fmisc && x3_fmisc_lane == x3_p1_lane) ? fmisc_result :
        x3_load_funct3[0] ? x3_beat : {32'hffffffff, x3_word};

    fma fused (
        .clk(clk), .next_funct5(is_uop[is_fp_lane].funct5), .next_is_fused(is_uop[is_fp_lane].is_fused),
        .next_fused_op(is_uop[is_fp_lane].fma_op), .next_is_double(is_uop[is_fp_lane].is_double),
        .next_is_unsigned(is_uop[is_fp_lane].fs2[0]), .rounding(x1_rounding), .operand_a(x1_fa), .operand_b(x1_fb), .operand_c(x1_fc), .operand_integer(x1_a[x1_fp_lane]), .result(fma_result),
        .flags(fma_flags)
    );
    fmisc miscellaneous (
        .clk(clk), .funct5(x1_fp.funct5), .funct3(x1_fp.funct3), .rounding(x1_rounding), .is_double(x1_fp.is_double),
        .is_unsigned(x1_fp.fs2[0]), .operand_a(x1_fa), .operand_b(x1_fb), .operand_integer(x1_a[x1_fp_lane]),
        .result(fmisc_result), .converted(converted), .flags(fmisc_flags)
    );

    // Dividers. They start in X1; their result is injected into lane 0 when the
    // instruction is certain to complete.
    logic x1_idiv;
    logic idiv_killed;
    logic fdiv_killed;
    logic [1:0] x4_divide;
    logic [1:0] x4_fdivide;
    logic idiv_passes;
    logic fdiv_passes;
    always_comb begin
        x1_idiv = x1_valid[x1_multiply_lane] && x1_uop[x1_multiply_lane].unit == UNIT_DIVIDE;
        idiv_killed = 1'b0;
        fdiv_killed = 1'b0;
        idiv_passes = 1'b0;
        fdiv_passes = 1'b0;
        for (int lane = 0; lane < 2; lane++) begin
            idiv_killed |= (x1_valid[lane] && x1_uop[lane].unit == UNIT_DIVIDE && x1_dead[lane]) ||
                (x2_valid[lane] && x2_uop[lane].unit == UNIT_DIVIDE && x2_dead[lane]) ||
                (x3_valid[lane] && x3_uop[lane].unit == UNIT_DIVIDE && x3_dead[lane]) ||
                (x4_divide[lane] && x4_dead[lane]);
            fdiv_killed |= (x1_valid[lane] && x1_uop[lane].unit == UNIT_FDIV && x1_dead[lane]) ||
                (x2_valid[lane] && x2_uop[lane].unit == UNIT_FDIV && x2_dead[lane]) ||
                (x3_valid[lane] && x3_uop[lane].unit == UNIT_FDIV && x3_dead[lane]) ||
                (x4_fdivide[lane] && x4_dead[lane]);
            idiv_passes |= x4_divide[lane] && !x4_dead[lane];
            fdiv_passes |= x4_fdivide[lane] && !x4_dead[lane];
        end
    end

    divider divide (
        .clk(clk), .rst(rst), .start(x1_idiv), .funct3(x1_multiply_funct3[1:0]),
        .a(x1_a[x1_multiply_lane]), .b(x1_b[x1_multiply_lane]), .cancel(idiv_cancel), .take(idiv_take),
        .finishing(idiv_finishing), .done(idiv_done), .result(idiv_result)
    );
    logic unused_busy;
    fdiv fp_divide (
        .clk(clk), .rst(rst), .start(x1_fdivide), .is_sqrt(x1_fp.funct5[3]), .is_double(x1_fp.is_double),
        .rounding(x1_rounding), .operand_a(x1_fa), .operand_b(x1_fb), .cancel(fdiv_cancel), .take(fdiv_take),
        .busy(unused_busy), .finishing(fdiv_finishing), .done(fdiv_done), .result(fdiv_result),
        .flags(fdiv_flags)
    );

    // The takes come from registers because they stop issue. inject_value has to hold until
    // its result has left X3. A system instruction injects only while no division is under
    // way.
    logic inject_free;
    logic idiv_ready;
    logic fdiv_ready;
    assign inject_free = !inject && !x1_inject && sys_state == SYS_IDLE;
    assign idiv_ready = (idiv_finishing || idiv_done) && idiv_committed && inject_free;
    assign fdiv_ready = (fdiv_finishing || fdiv_done) && fdiv_committed && inject_free && !idiv_ready;
    always_ff @(posedge clk) begin
        idiv_take <= idiv_ready;
        fdiv_take <= fdiv_ready;
        if (rst) begin
            idiv_take <= 1'b0;
            fdiv_take <= 1'b0;
        end
    end
    assign inject = idiv_take || fdiv_take || sys_inject;
    always_ff @(posedge clk) begin
        for (int lane = 0; lane < 2; lane++) begin
            x4_divide[lane] <= x3_uop[lane].unit == UNIT_DIVIDE && !x3_dead[lane];
            x4_fdivide[lane] <= x3_uop[lane].unit == UNIT_FDIV && !x3_dead[lane];
        end
        idiv_cancel <= idiv_killed;
        fdiv_cancel <= fdiv_killed;
        if (idiv_passes) begin
            idiv_committed <= 1'b1;
        end
        if (fdiv_passes) begin
            fdiv_committed <= 1'b1;
        end
        if (idiv_take || idiv_killed) begin
            idiv_busy <= 1'b0;
            idiv_committed <= 1'b0;
        end
        if (fdiv_take || fdiv_killed) begin
            fdiv_busy <= 1'b0;
            fdiv_committed <= 1'b0;
        end
        for (int lane = 0; lane < 2; lane++) begin
            if (issue[lane] && !redirected && is_part[lane].is_divide) begin
                idiv_busy <= 1'b1;
            end
            if (issue[lane] && !redirected && is_part[lane].is_fdivide) begin
                fdiv_busy <= 1'b1;
            end
        end
        // The destination follows the instruction that could issue until one does.
        if (!idiv_busy) begin
            idiv_rd <= is_part[0].is_divide ? (is_part[0].writes_int ? is_part[0].rd : 5'd0) :
                (is_part[1].writes_int ? is_part[1].rd : 5'd0);
        end
        if (!fdiv_busy) begin
            fdiv_rd <= is_part[0].is_fdivide ? is_part[0].rd : is_part[1].rd;
        end
        if (inject) begin
            inject_value <= idiv_take ? 64'(idiv_result) : fdiv_take ? fdiv_result : 64'(csr_read_q);
        end
        inject_flags <= fdiv_take ? fdiv_flags : '0;
        if (rst) begin
            idiv_busy <= 1'b0;
            fdiv_busy <= 1'b0;
            idiv_committed <= 1'b0;
            fdiv_committed <= 1'b0;
            idiv_cancel <= 1'b0;
            x4_divide <= '0;
            x4_fdivide <= '0;
            fdiv_cancel <= 1'b0;
            inject_flags <= '0;
        end
    end

    // System instructions, traps and interrupts
    // SYS_IDLE accepts a system instruction or an interrupt in lane 0 once the
    // pipeline is empty. SYS_EXECUTE reads the CSR and finds
    // the operand in x1_a[0], which follows the waiting instruction. SYS_COMMIT writes it and completes
    // the instruction, SYS_WAIT holds a fence or WFI, SYS_TRAP enters the handler and
    // SYS_REDIRECT restarts fetch at slow_pc.
    system_op_t sys_op;
    logic [31:0] sys_instruction;
    logic [31:0] csr_read_q;
    logic [31:0] csr_write_q;
    logic csr_writes;
    logic finish_on_wfi;
`ifndef SYNTHESIS
    initial begin
        finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    end
`else
    assign finish_on_wfi = 1'b0;
`endif

    assign illegal_fp = (is_part[0].is_fp && fp_off) || (is_part[0].dynamic_rounding && frm_reserved);
    assign quiet = x1_valid == '0 && x2_valid == '0 && x3_valid == '0 && x4_counts == '0 && x4_writes == '0 &&
        fma_valid == '0 && !x4_p1 && !request_held && !idiv_busy && !fdiv_busy && !x1_fmisc && memory_state == MEMORY_IDLE && !reply_valid;
    assign empty = quiet_q && x1_valid == '0;

    always_comb begin
        csr_write = sys_instruction[14] ? 32'(sys_instruction[19:15]) : x1_a[0];
        case (sys_instruction[13:12])
            2'd2: begin
                csr_write = csr_read | csr_write;
            end

            2'd3: begin
                csr_write = csr_read & ~csr_write;
            end

            default: begin
            end
        endcase
        csr_writes = sys_instruction[13:12] == 2'd1 || sys_instruction[19:15] != '0;
        sys_inject = sys_state == SYS_COMMIT && sys_op == SYS_CSR && is_part[0].writes_int;
        csr_write_enable = sys_state == SYS_COMMIT && sys_op == SYS_CSR && csr_writes;
        sys_done = sys_state == SYS_COMMIT;
        sys_retire = sys_state == SYS_COMMIT;
        flush_caches = sys_state == SYS_REDIRECT && slow_flush && !frontend_busy;
    end

    always_ff @(posedge clk) begin
        quiet_q <= quiet && !redirected && !late_redirect;
        interrupt_hold <= interrupt_pending && memory_state == MEMORY_IDLE;
        csr_read_q <= csr_read;
        csr_write_q <= csr_write;
        case (sys_state)
            SYS_IDLE: begin
                slow_flush <= 1'b0;
                sys_op <= is_uop[0].system_op;
                sys_instruction <= is_entry[0].raw;
                trap_pc <= is_pc[0];
                trap_value <= '0;
                if (x4_memory_fault && !x4_dead[x4_memory_lane]) begin
                    sys_state <= SYS_TRAP;
                    trap_pc <= x4_pc[x4_memory_lane];
                    trap_cause <= 32'(x4_cause);
                    trap_value <= x4_address;
                end
                else if (x4_jump_fault || (late_redirect && late_fault)) begin
                    sys_state <= SYS_TRAP;
                    trap_pc <= x4_pc[x4_control_lane];
                    trap_cause <= 32'd0;
                    trap_value <= {x4_target, 2'b10};
                end
                else if (is_valid[0] && !redirected && empty && interrupt_hold && interrupt_pending) begin
                    sys_state <= SYS_TRAP;
                    trap_cause <= {1'b1, 27'b0, interrupt_cause};
                end
                else if (is_valid[0] && !redirected && empty && (is_part[0].is_system || illegal_fp)) begin
                    sys_state <= SYS_EXECUTE;
                    if (illegal_fp) begin
                        sys_op <= SYS_ILLEGAL;
                    end
                end
            end

            SYS_EXECUTE: begin
                sys_state <= SYS_TRAP;
                case (sys_op)
                    SYS_CSR: begin
                        trap_cause <= 32'd2;
                        trap_value <= sys_instruction;
                        if (csr_valid && !(csr_writes && sys_instruction[31:30] == 2'b11)) begin
                            sys_state <= SYS_COMMIT;
                        end
                    end

                    SYS_FENCE, SYS_FENCE_I, SYS_WFI: begin
                        sys_state <= SYS_WAIT;
                    end

                    SYS_MRET: begin
                        sys_state <= SYS_COMMIT;
                    end

                    SYS_ECALL: begin
                        trap_cause <= 32'd11;
                    end

                    SYS_EBREAK: begin
                        trap_cause <= 32'd3;
                        trap_value <= {trap_pc, 2'b00};
                    end

                    SYS_FETCH_FAULT: begin
                        trap_cause <= 32'd1;
                        trap_value <= {trap_pc, 2'b00};
                    end

                    default: begin
                        trap_cause <= 32'd2;
                        trap_value <= sys_instruction;
                    end
                endcase
            end

            SYS_WAIT: begin
                if (sys_op == SYS_WFI) begin
                    if (wake) begin
                        sys_state <= SYS_COMMIT;
                    end
                    else if (finish_on_wfi && none_enabled) begin
                        sys_state <= SYS_STOPPED;
                    end
                end
                else if (stores_outstanding == '0 && (sys_op == SYS_FENCE || !frontend_busy)) begin
                    sys_state <= SYS_COMMIT;
                end
            end

            SYS_COMMIT: begin
                sys_state <= SYS_IDLE;
                slow_pc <= sys_op == SYS_MRET ? mepc : trap_pc + 30'd1;
                slow_flush <= sys_op == SYS_FENCE_I;
                if (sys_op == SYS_MRET || sys_op == SYS_FENCE_I) begin
                    sys_state <= SYS_REDIRECT;
                end
            end

            SYS_TRAP: begin
                slow_pc <= trap_target;
                sys_state <= SYS_REDIRECT;
            end

            SYS_REDIRECT: begin
                // A fetch miss that began meanwhile has to finish before the caches clear.
                if (!slow_flush || !frontend_busy) begin
                    sys_state <= SYS_IDLE;
                    slow_flush <= 1'b0;
                end
            end

            default: begin // SYS_STOPPED until reset
            end
        endcase
        if (rst) begin
            sys_state <= SYS_IDLE;
            quiet_q <= 1'b0;
            slow_flush <= 1'b0;
        end
    end

    csr_file #(.HART_ID(HART_ID)) csrs (
        .clk(clk), .rst(rst), .address(sys_instruction[31:20]), .read_valid(csr_valid), .read_data(csr_read),
        .write_enable(csr_write_enable), .write_data(csr_write_q), .trap_enter(sys_state == SYS_TRAP),
        .trap_cause(trap_cause), .trap_value(trap_value), .trap_pc(trap_pc),
        .mret(sys_state == SYS_COMMIT && sys_op == SYS_MRET), .trap_target(trap_target), .mepc(mepc),
        .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq), .wake(wake),
        .interrupt_pending(interrupt_pending), .interrupt_cause(interrupt_cause), .none_enabled(none_enabled),
        .retired(2'(x4_counts[0] && !x4_dead[0]) + 2'(x4_counts[1] && !x4_dead[1]) + 2'(sys_retire)), .fp_dirty(fma_valid[6] || x4_p1_live),
        .fp_flags((fma_valid[7] ? fma_flags : '0) | (x4_dead[x4_fmisc_lane] ? '0 : x4_flags) | inject_flags), .fp_off(fp_off), .frm(frm),
        .frm_reserved(frm_reserved)
    );

    assign halted = sys_state == SYS_STOPPED;
    assign flushed = halted && stores_outstanding == '0 && !frontend_busy;
endmodule
