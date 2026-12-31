`include "tandem_pkg.vh"
`include "riscv_pkg.vh"
`include "trap_causes_pkg.vh"

// Executes, one at a time and with an otherwise empty pipeline, everything
// that is not a plain register, RAM or branch instruction: CSR accesses,
// traps, interrupts, MRET, WFI, fences, atomics, accesses outside RAM and
// transfers to unusual addresses. It also starts the hart after reset.
//
// start hands over a request; its younger instructions have been discarded.
// active rises in the next cycle and stays high until the cycle of restart.redirect, which resumes fetch.
// Older instructions may still complete long operations meanwhile.
//
// An atomic holds the global write lock (lock, locked) from before its read
// until its write is ordered. While locked is high no other hart's store is
// on its way to any memory copy.
module tandem_slow_unit import tandem_pkg::*; #(
    parameter logic [31:0] HART_ID = 0,
    parameter logic [31:0] RESET_PC = 0,
    parameter logic [25:0] EXTENSIONS = 0
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,

    input logic start,
    input slow_request_t request,
    output logic active,
    output slow_request_t current, // the request being executed
    output transfer_t restart,

    // Result for rd, held until result_ready
    output logic result_valid,
    output register_t result_rd,
    output logic [63:0] result_data,
    input logic result_ready,

    // Facts that some requests wait for
    input logic stores_empty,  // every store of this hart has landed
    input logic stores_sent,   // every store of this hart is ordered
    input logic fp_idle,
    input logic fetch_idle,
    output logic fetch_invalidate,

    // Atomics
    output logic lock,
    input logic locked,
    output logic read_request, // 64-bit word of RAM at current.address
    input logic read_ready,
    input logic read_valid,
    input logic [63:0] read_data,
    output logic store_push,
    output logic [31:0] store_data,
    input logic observed_write, // another hart's store lands
    input logic [PC_W-2:1] observed_address,
    input logic [7:0] observed_mask,

    // Accesses outside RAM, cache_fabric_if.vh data channel
    output logic bus_read,
    output logic bus_write,
    input logic bus_wait,
    input logic bus_error,
    input logic [63:0] bus_read_data,

    // CSR side effects of the pipeline
    input logic [1:0] retired,
    input logic [4:0] raised,
    input logic fp_written,
    output logic fp_off,
    output logic [2:0] frm,
    output logic interrupt,

    // Simulation observation: the request's outcome in its restart cycle
    output logic completed, // the request itself retires
    output logic trapped,
    output logic [31:0] trap_cause,
    output logic [31:0] next_pc,
    output logic waiting // a WFI finds no pending interrupt
);
    import trap_causes_pkg::*;

    typedef enum logic [4:0] {
        IDLE,
        DISPATCH,     // wait for older work the request depends on
        TARGET,       // far branch: decide and check the target
        CSR_READ,
        CSR_WRITE,
        BUS,
        BUS_RESULT,
        LOCKING,
        READ,
        READ_DATA,
        MODIFY,       // operand selection registers settle
        STORE,
        ORDERED,      // the store takes its place in the global order
        WAIT_IRQ,
        INVALIDATE,
        CLEARING,
        TRAP,
        RESULT,       // write rd
        RESTART
    } state_t;
    state_t state;
    logic [31:0] pc;
    logic [31:0] cause;
    logic [31:0] trap_value;
    logic [31:0] target;        // address of the next instruction
    logic [31:0] value;         // CSR operand, memory word or rd value
    logic [31:0] value_high;    // upper half for f registers
    logic is_trap;
    logic retires;              // the request itself counts in minstret
    logic remove_prediction;
    assign pc = full_pc(current.pc);
    assign active = state != IDLE;

    // The first pass through CLEARING and RESTART belongs to reset and serves
    // no request.
    logic reset_start;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reset_start <= 1'b1;
        end
        else if (state == RESTART) begin
            reset_start <= 1'b0;
        end
    end

    // ---- CSR file ----
    logic [31:0] csr_read_data;
    logic csr_exists;
    logic csr_write;
    logic [31:0] csr_write_data;
    logic csr_writes;           // the encoding requests a write
    logic [31:0] csr_operand;
    logic trap_enter;
    logic mret;
    logic [31:0] mepc;
    logic [31:0] trap_vector;
    logic wake;
    logic [31:0] interrupt_cause;
    logic [1:0] retired_total;
    assign csr_operand = current.instruction[14] ? {27'b0, current.instruction[19:15]} : current.a;
    assign csr_writes = current.instruction[13:12] == 2'b01 || current.instruction[19:15] != '0;
    always_comb begin
        case (current.instruction[13:12])
            2'b01: begin
                csr_write_data = csr_operand;
            end

            2'b10: begin
                csr_write_data = csr_read_data | csr_operand;
            end

            default: begin
                csr_write_data = csr_read_data & ~csr_operand;
            end
        endcase
    end
    assign trap_enter = state == TRAP;
    assign mret = state == RESTART && current.code == SLOW_MRET && !is_trap && !reset_start;
    // retired counts what left stage W in the previous cycle. The last older
    // instruction leaves with the request, two cycles before RESTART at the latest.
    assign retired_total = retired | {1'b0, completed};
    // The counter write of a CSR instruction replaces the instruction's own
    // increment, so the write and the increment share RESTART.
    assign csr_write = state == RESTART && current.code == SLOW_CSR && !is_trap && csr_writes &&
        !reset_start;
    tandem_csr #(.HART_ID(HART_ID), .EXTENSIONS(EXTENSIONS)) csr (
        .clk(clk), .n_rst(n_rst), .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .address(current.instruction[31:20]), .read_data(csr_read_data), .exists(csr_exists),
        .write(csr_write), .write_data(value_high), .trap_enter(trap_enter), .trap_pc(target),
        .trap_cause(cause), .trap_value(trap_value), .mret(mret), .mepc(mepc), .trap_vector(trap_vector),
        .interrupt(interrupt), .wake(wake), .interrupt_cause(interrupt_cause), .retired(retired_total),
        .raised(raised), .fp_written(fp_written), .fp_off(fp_off), .frm(frm)
    );

    // ---- Far branch and jump targets ----
    logic [31:0] offset;
    logic branch_taken;
    always_comb begin
        if (current.instruction[3]) begin // jal
            offset = {{12{current.instruction[31]}}, current.instruction[19:12], current.instruction[20],
                current.instruction[30:21], 1'b0};
        end
        else begin
            offset = {{20{current.instruction[31]}}, current.instruction[7], current.instruction[30:25],
                current.instruction[11:8], 1'b0};
        end
        case (current.instruction[14:13])
            2'b00: begin
                branch_taken = current.a == current.b[31:0];
            end

            2'b10: begin
                branch_taken = $signed(current.a) < $signed(current.b[31:0]);
            end

            default: begin
                branch_taken = current.a < current.b[31:0];
            end
        endcase
        branch_taken = branch_taken ^ current.instruction[12];
    end

    // ---- Loads outside RAM ----
    logic [63:0] bus_shifted;
    assign bus_read = state == BUS && !current.store;
    assign bus_write = state == BUS && current.store;
    assign bus_shifted = {value_high, value} >> {current.address[2:0], 3'b000};

    // ---- Atomics ----
    logic load_reserved;
    logic store_conditional;
    logic reservation_valid;
    logic [31:2] reservation;
    logic [31:0] memory_word;
    logic [31:0] modified;
    logic memory_less;
    assign load_reserved = current.instruction[31:27] == 5'h02;
    assign store_conditional = current.instruction[31:27] == 5'h03;
    assign lock = state inside {LOCKING, READ, READ_DATA, MODIFY, STORE, ORDERED} && !load_reserved;
    assign read_request = state == READ && !store_conditional;
    assign memory_word = value;
    assign memory_less = current.instruction[30] ? memory_word < current.b[31:0] :
        $signed(memory_word) < $signed(current.b[31:0]);
    always_comb begin
        case (current.instruction[31:27])
            5'h00: begin
                modified = memory_word + current.b[31:0];
            end

            5'h04: begin
                modified = memory_word ^ current.b[31:0];
            end

            5'h08: begin
                modified = memory_word | current.b[31:0];
            end

            5'h0c: begin
                modified = memory_word & current.b[31:0];
            end

            5'h10, 5'h18: begin // min, minu
                modified = memory_less ? memory_word : current.b[31:0];
            end

            5'h14, 5'h1c: begin // max, maxu
                modified = memory_less ? current.b[31:0] : memory_word;
            end

            default: begin // swap, sc
                modified = current.b[31:0];
            end
        endcase
    end
    assign store_push = state == STORE;
    assign store_data = value_high;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reservation_valid <= 1'b0;
        end
        else if (state == LOCKING && load_reserved) begin
            reservation_valid <= 1'b1;
        end
        else if (state == RESULT && current.code == SLOW_ATOMIC && store_conditional) begin
            reservation_valid <= 1'b0;
        end
        else if (observed_write && observed_address == reservation[PC_W:3] &&
            |(reservation[2] ? observed_mask[7:4] : observed_mask[3:0])) begin
            reservation_valid <= 1'b0;
        end
    end
    always_ff @(posedge clk) begin
        if (state == LOCKING && load_reserved) begin
            reservation <= current.address[31:2];
        end
    end

    // ---- Control ----
    logic needs_stores;
    logic ready_to_run;
    assign needs_stores = current.code inside {SLOW_BUS, SLOW_ATOMIC, SLOW_FENCE, SLOW_FENCE_I};
    // An atomic reads through the port that refills the instruction cache, and
    // the data of both carry no tag.
    assign ready_to_run = (!needs_stores || stores_empty) && (current.code != SLOW_CSR || fp_idle) &&
        (current.code != SLOW_ATOMIC || fetch_idle);
    logic settled; // the pipeline's last retirements have reached minstret
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= CLEARING;
            settled <= 1'b0;
        end
        else begin
            settled <= state == DISPATCH;
            case (state)
                IDLE: begin
                    if (start) begin
                        state <= DISPATCH;
                    end
                end

                DISPATCH: begin
                    if (settled && ready_to_run) begin
                        case (current.code)
                            SLOW_CSR: begin
                                state <= CSR_READ;
                            end

                            SLOW_BUS: begin
                                state <= BUS;
                            end

                            SLOW_ATOMIC: begin
                                state <= current.address[1:0] != '0 || !current.in_ram ? TRAP : LOCKING;
                            end

                            SLOW_FENCE_I: begin
                                state <= INVALIDATE;
                            end

                            SLOW_WFI: begin
                                state <= WAIT_IRQ;
                            end

                            SLOW_FAR_BRANCH: begin
                                state <= TARGET;
                            end

                            SLOW_INTERRUPT: begin
                                state <= interrupt ? TRAP : RESTART;
                            end

                            SLOW_FENCE, SLOW_MRET, SLOW_REPLAY: begin
                                state <= RESTART;
                            end

                            default: begin
                                state <= TRAP;
                            end
                        endcase
                    end
                end

                TARGET: begin
                    // A misaligned target traps at the branch. Any other
                    // address reached this way has no instruction behind it.
                    if (value_high[0]) begin
                        state <= value[1:0] != '0 ? TRAP : RESULT;
                    end
                    else begin
                        state <= RESTART;
                    end
                end

                CSR_READ: begin
                    state <= CSR_WRITE;
                end

                CSR_WRITE: begin
                    if (!csr_exists || (csr_writes && current.instruction[31:30] == 2'b11)) begin
                        state <= TRAP;
                    end
                    else begin
                        state <= RESULT;
                    end
                end

                BUS: begin
                    if (!bus_wait) begin
                        state <= bus_error ? TRAP : current.store ? RESTART : BUS_RESULT;
                    end
                end

                BUS_RESULT: begin
                    state <= RESULT;
                end

                LOCKING: begin
                    if (load_reserved || locked) begin
                        state <= READ;
                    end
                end

                READ: begin
                    if (store_conditional) begin
                        state <= reservation_valid && reservation == current.address[31:2] ? MODIFY : RESULT;
                    end
                    else if (read_ready) begin
                        state <= READ_DATA;
                    end
                end

                READ_DATA: begin
                    if (read_valid) begin
                        state <= load_reserved ? RESULT : MODIFY;
                    end
                end

                MODIFY: begin
                    state <= STORE;
                end

                STORE: begin
                    state <= ORDERED;
                end

                ORDERED: begin
                    if (stores_sent) begin
                        state <= RESULT;
                    end
                end

                WAIT_IRQ: begin
                    if (wake) begin
                        state <= RESTART;
                    end
                end

                INVALIDATE: begin
                    if (fetch_idle) begin
                        state <= CLEARING;
                    end
                end

                CLEARING: begin
                    if (fetch_idle && !fetch_invalidate) begin
                        state <= RESTART;
                    end
                end

                TRAP: begin
                    state <= RESTART;
                end

                RESULT: begin
                    if (!result_valid || result_ready) begin
                        // A far jump writes its link and then faults at the target.
                        state <= current.code == SLOW_FAR_BRANCH ? TRAP : RESTART;
                    end
                end

                default: begin // RESTART
                    state <= IDLE;
                end
            endcase
        end
    end

    assign fetch_invalidate = state == INVALIDATE && fetch_idle;
    assign result_valid = state == RESULT && current.rd != '0 && !current.store;
    assign result_rd = current.rd;
    assign result_data = {value_high, value};
    assign waiting = state == WAIT_IRQ && !wake;

    always_ff @(posedge clk) begin
        case (state)
            IDLE: begin
                current <= request;
                is_trap <= 1'b0;
                retires <= 1'b1;
                remove_prediction <= 1'b0;
            end

            DISPATCH: begin
                target <= pc;
                trap_value <= '0;
                case (current.code)
                    SLOW_ILLEGAL: begin
                        cause <= ILLEGAL_INSTRUCTION;
                        trap_value <= current.instruction;
                    end

                    SLOW_FETCH_FAULT: begin
                        cause <= INSTRUCTION_ACCESS_FAULT;
                        trap_value <= pc;
                    end

                    SLOW_ECALL: begin
                        cause <= ENVIRONMENT_CALL;
                    end

                    SLOW_EBREAK: begin
                        cause <= BREAKPOINT;
                    end

                    SLOW_MISALIGNED: begin
                        cause <= current.store ? STORE_MISALIGNED : LOAD_MISALIGNED;
                        trap_value <= current.address;
                    end

                    SLOW_ATOMIC: begin
                        if (current.address[1:0] != '0) begin
                            cause <= load_reserved ? LOAD_MISALIGNED : STORE_MISALIGNED;
                        end
                        else begin
                            cause <= load_reserved ? LOAD_ACCESS_FAULT : STORE_ACCESS_FAULT;
                        end
                        trap_value <= current.address;
                    end

                    SLOW_BUS: begin
                        cause <= current.store ? STORE_ACCESS_FAULT : LOAD_ACCESS_FAULT;
                        trap_value <= current.address;
                    end

                    SLOW_FAR_BRANCH: begin
                        cause <= INSTRUCTION_MISALIGNED;
                        value <= current.instruction[6:2] == 5'b11001 ? {current.address[31:1], 1'b0} : pc + offset;
                        value_high <= {31'b0, current.instruction[2] || branch_taken};
                    end

                    SLOW_INTERRUPT: begin
                        cause <= interrupt_cause;
                    end

                    default: begin
                        ;
                    end
                endcase
                if (current.code inside {SLOW_INTERRUPT, SLOW_REPLAY}) begin
                    retires <= 1'b0;
                    remove_prediction <= current.code == SLOW_REPLAY;
                end
                else if (settled && ready_to_run && current.code == SLOW_MRET) begin
                    target <= mepc;
                end
                else if (settled && ready_to_run && current.code inside {SLOW_FENCE}) begin
                    target <= pc + 32'd4;
                end
            end

            TARGET: begin
                trap_value <= value;
                target <= pc;
                if (value_high[0] && value[1:0] == '0) begin
                    cause <= INSTRUCTION_ACCESS_FAULT;
                    target <= value;
                    value <= pc + 32'd4; // link
                end
                else if (!value_high[0]) begin
                    target <= pc + 32'd4;
                end
            end

            CSR_WRITE: begin
                value <= csr_read_data;
                value_high <= csr_write_data;
                cause <= ILLEGAL_INSTRUCTION;
                trap_value <= current.instruction;
                if (csr_exists && !(csr_writes && current.instruction[31:30] == 2'b11)) begin
                    target <= pc + 32'd4;
                end
            end

            BUS: begin
                {value_high, value} <= bus_read_data;
                if (!bus_wait && !bus_error) begin
                    target <= pc + 32'd4;
                end
            end

            BUS_RESULT: begin
                {value_high, value} <= bus_shifted;
                case (current.size)
                    2'd0: begin
                        value <= {{24{bus_shifted[7] && !current.load_unsigned}}, bus_shifted[7:0]};
                    end

                    2'd1: begin
                        value <= {{16{bus_shifted[15] && !current.load_unsigned}}, bus_shifted[15:0]};
                    end

                    2'd2: begin
                        value_high <= '1; // NaN-boxed single
                    end

                    default: begin
                        ;
                    end
                endcase
            end

            READ: begin
                target <= pc + 32'd4;
                value <= 32'd1; // a store-conditional without a reservation fails
            end

            READ_DATA: begin
                value <= current.address[2] ? read_data[63:32] : read_data[31:0];
            end

            MODIFY: begin
                value_high <= modified;
                if (store_conditional) begin
                    value <= '0;
                end
            end

            WAIT_IRQ, CLEARING: begin
                target <= pc + 32'd4;
            end

            TRAP: begin
                is_trap <= 1'b1;
                retires <= current.code == SLOW_FAR_BRANCH && cause == INSTRUCTION_ACCESS_FAULT;
                target <= trap_vector;
            end

            default: begin
                ;
            end
        endcase
        if (reset_start) begin
            target <= RESET_PC;
        end
    end

    always_comb begin
        restart = '0;
        restart.redirect = state == RESTART;
        restart.next_pc = {target[31], target[PC_W:2]};
        restart.ras = current.ras;
        restart.history = '0;
        restart.next_history = '0;
        restart.update = state == RESTART && remove_prediction && !reset_start;
        restart.remove = 1'b1;
        restart.pc = current.pc;
    end
    assign completed = state == RESTART && retires && !reset_start;
    assign trapped = state == RESTART && is_trap && !reset_start;
    assign trap_cause = cause;
    assign next_pc = target;
endmodule
