`include "tandem_pkg.vh"

// Executes one serialized instruction at a time: CSR accesses, traps and
// returns, fences, WFI, atomics, division, device accesses, and any instruction
// that must raise an exception. Assert start for one cycle with the operands
// when no other instruction is in flight; the instruction stays in R until
// done. In the cycle of done, write_register says whether result goes to rd and
// restart whether fetch continues at restart_pc instead of the next instruction
// in the buffer.
//
// An AMO sends a reservation for its word behind this hart's earlier stores.
// When that has landed it reads this hart's RAM copy through lane A (read_*)
// and sends a conditional store, starting over if another hart's store to the
// word came first. LR is the first half of this sequence and SC the second.
//
// Device reads and writes hold device_request and its fields until device_ack.
module system_unit #(
    parameter logic [31:0] HART_ID = 0,
    parameter logic [25:0] EXTENSIONS = 0,
    parameter logic [31:0] RAM_BASE = 32'h80000000,
    parameter logic [31:0] RAM_BYTES = 32'h20000
) (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic [31:0] instruction,
    input tandem_pkg::predecode_t pre,
    input logic [31:2] pc,
    input logic fetch_fault,
    input logic take_interrupt, // handle a pending interrupt instead of the instruction
    input logic predicted_taken, // the buffer does not hold the next sequential instruction
    input logic [31:0] rs1,
    input logic [31:0] rs2,
    output logic done,
    output logic trapped, // with done: the instruction does not retire
    output logic write_register,
    output logic [31:0] result,
    output logic restart,
    output logic [31:2] restart_pc,
    // Fetch unit
    output logic invalidate,
    input logic invalidate_busy,
    // Memory
    input logic stores_empty,
    output logic read_request,
    output logic [31:0] read_address,
    input logic read_accept,
    input logic read_valid,
    input logic [31:0] read_data,
    output tandem_pkg::store_t store,
    input logic landed, // the oldest store has been decided
    input logic landed_failed, // it was conditional and wrote nothing
    // Devices
    output logic device_request,
    output logic device_write,
    output logic [31:0] device_address,
    output logic [31:0] device_write_data,
    output logic [3:0] device_mask,
    input logic device_ack,
    input logic device_error,
    input logic [31:0] device_read_data,
    // CSR state
    input logic [1:0] retired,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    input logic float_dirty,
    input logic [4:0] float_flags,
    output logic interrupt,
    output logic float_off,
    output logic [2:0] rounding,
    output logic waiting_masked // in WFI with every interrupt disabled
);
    import tandem_pkg::*;

    typedef enum logic [4:0] {
        IDLE,
        DISPATCH,
        CSR_READ,
        CSR_WRITE,
        DIVIDE,
        DRAIN, // fences: wait for the store buffer
        INVALIDATE,
        SLEEP, // WFI
        ACCESS, // choose device, atomic or fault once the address is known
        DEVICE,
        ATOMIC_RESERVE,
        ATOMIC_READ,
        ATOMIC_WAIT,
        ATOMIC_WRITE,
        ATOMIC_LAND,
        TRAP,
        RETURN,
        REFETCH, // the instruction does not need this unit
        FINISH
    } state_t;

    state_t state;
    logic [31:0] inst;
    predecode_t kind;
    logic [31:2] inst_pc;
    logic fault;
    logic is_interrupt;
    logic leave_line; // finish with a restart at the next instruction
    logic [31:0] a;
    logic [31:0] b;
    logic [31:0] value; // result, or memory operand of an AMO
    logic [31:0] target;
    logic [31:0] cause;
    logic [31:0] trap_value;

    logic [6:0] opcode;
    logic [2:0] funct3;
    logic [4:0] funct5;
    assign opcode = inst[6:0];
    assign funct3 = inst[14:12];
    assign funct5 = inst[31:27];

    logic is_store;
    logic is_control;
    logic is_atomic;
    logic is_lr;
    logic is_sc;
    assign is_control = opcode inside {7'b1100011, 7'b1100111, 7'b1101111};
    assign is_store = opcode == 7'b0100011 || opcode == 7'b0100111;
    assign is_atomic = opcode == 7'b0101111;
    assign is_lr = is_atomic && funct5 == 5'b00010;
    assign is_sc = is_atomic && funct5 == 5'b00011;

    // Address of a memory access, or target of a control transfer.
    logic [31:0] base;
    logic [31:0] displacement;
    always_comb begin
        base = opcode[6] && opcode[3:2] != 2'b01 ? {inst_pc, 2'b00} : a;
        case (opcode)
            7'b1101111: begin
                displacement = {{12{inst[31]}}, inst[19:12], inst[20], inst[30:21], 1'b0};
            end

            7'b1100011: begin
                displacement = {{20{inst[31]}}, inst[7], inst[30:25], inst[11:8], 1'b0};
            end

            7'b0101111: begin
                displacement = '0;
            end

            7'b0100011, 7'b0100111: begin
                displacement = {{20{inst[31]}}, inst[31:25], inst[11:7]};
            end

            default: begin
                displacement = {{20{inst[31]}}, inst[31:20]};
            end
        endcase
    end

    // CSRs.
    logic [31:0] csr_value;
    logic csr_exists;
    logic [31:0] csr_read_data;
    logic csr_found;
    logic csr_write;
    logic csr_writes; // this instruction writes the CSR
    logic [31:0] csr_operand;
    logic [31:0] csr_next;
    logic [31:0] interrupt_cause;
    logic [31:2] trap_vector;
    logic [31:2] return_pc;
    logic wake;
    logic any_enabled;
    logic [1:0] retired_total;
    always_ff @(posedge clk) begin
        csr_value <= csr_read_data;
        csr_exists <= csr_found;
    end
    assign csr_operand = funct3[2] ? {27'b0, inst[19:15]} : a;
    assign csr_writes = funct3[1:0] == 2'b01 || inst[19:15] != '0;
    always_comb begin
        case (funct3[1:0])
            2'b01: begin
                csr_next = csr_operand;
            end

            2'b10: begin
                csr_next = value | csr_operand;
            end

            default: begin
                csr_next = value & ~csr_operand;
            end
        endcase
    end
    assign csr_write = state == CSR_WRITE && csr_writes;
    // An instruction that writes minstret does not count itself.
    assign retired_total = retired + 2'(done && !trapped && !(csr_write && inst[30:20] == 11'h302));
    csr_file #(.HART_ID(HART_ID), .EXTENSIONS(EXTENSIONS)) csrs (
        .clk(clk), .n_rst(n_rst), .address(inst[31:20]), .read_data(csr_read_data), .exists(csr_found),
        .write(csr_write), .write_data(csr_next),
        .trap(state == TRAP), .trap_cause(cause), .trap_pc(inst_pc), .trap_value(trap_value),
        .mret(state == RETURN), .retired(retired_total),
        .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq),
        .float_dirty(float_dirty), .float_flags(float_flags),
        .interrupt(interrupt), .wake(wake), .any_enabled(any_enabled), .interrupt_cause(interrupt_cause),
        .trap_vector(trap_vector), .return_pc(return_pc), .float_off(float_off), .rounding(rounding)
    );

    logic divide_done;
    logic [31:0] quotient;
    divider divide (
        .clk(clk), .n_rst(n_rst), .start(state == DISPATCH), .is_signed(!funct3[0]), .is_remainder(funct3[1]),
        .dividend(a), .divisor(b), .done(divide_done), .result(quotient)
    );

    logic [31:0] amo_result;
    amo_alu amo (.operation(funct5), .memory(value), .operand(b), .result(amo_result));

    // Word reserved by LR. The RAM decides whether the reservation survived;
    // this copy only checks that SC names the same word.
    logic reserved;
    logic [31:2] reserved_address;
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            reserved <= 1'b0;
        end
        else if (state == ATOMIC_RESERVE) begin
            reserved <= is_lr;
        end
        else if (state == ATOMIC_LAND) begin
            reserved <= 1'b0;
        end
    end
    always_ff @(posedge clk) begin
        if (state == ATOMIC_RESERVE) begin
            reserved_address <= target[31:2];
        end
    end

    logic misaligned;
    logic in_ram;
    logic [31:0] ram_offset;
    assign ram_offset = target - RAM_BASE;
    assign in_ram = ram_offset < RAM_BYTES;
    always_comb begin
        case (funct3[1:0])
            2'd0: begin
                misaligned = 1'b0;
            end

            2'd1: begin
                misaligned = target[0];
            end

            2'd2: begin
                misaligned = |target[1:0];
            end

            default: begin
                misaligned = |target[2:0];
            end
        endcase
    end

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            state <= IDLE;
        end
        else begin
            case (state)
                IDLE: begin
                    if (start) begin
                        state <= DISPATCH;
                    end
                end

                DISPATCH: begin
                    if (is_interrupt) begin
                        state <= interrupt ? TRAP : REFETCH;
                    end
                    else if (fault || kind.illegal) begin
                        state <= TRAP;
                    end
                    else begin
                        case (opcode)
                            7'b1110011: begin
                                if (funct3 != '0) begin
                                    state <= CSR_READ;
                                end
                                else if (inst[28]) begin
                                    state <= inst[29] ? RETURN : SLEEP;
                                end
                                else begin
                                    state <= TRAP;
                                end
                            end

                            7'b0001111: begin
                                state <= DRAIN;
                            end

                            7'b0110011: begin
                                state <= DIVIDE;
                            end

                            7'b0000011, 7'b0000111, 7'b0100011, 7'b0100111, 7'b0101111: begin
                                state <= ACCESS;
                            end

                            7'b1101111, 7'b1100111, 7'b1100011: begin
                                state <= TRAP;
                            end

                            default: begin
                                state <= REFETCH;
                            end
                        endcase
                        // Floating-point instructions reach this unit only when mstatus.FS or frm forbids them.
                        if (kind.is_float && (float_off || opcode[6])) begin
                            state <= TRAP;
                        end
                    end
                end

                CSR_READ: begin
                    state <= !csr_exists || (csr_writes && inst[31:30] == 2'b11) ? TRAP : CSR_WRITE;
                end

                CSR_WRITE: begin
                    state <= IDLE;
                end

                DIVIDE: begin
                    if (divide_done) begin
                        state <= FINISH;
                    end
                end

                DRAIN: begin
                    if (stores_empty) begin
                        state <= funct3[0] ? INVALIDATE : FINISH;
                    end
                end

                INVALIDATE: begin
                    if (!invalidate_busy) begin
                        state <= FINISH;
                    end
                end

                SLEEP: begin
                    if (wake) begin
                        state <= FINISH;
                    end
                end

                ACCESS: begin
                    if (misaligned) begin
                        state <= TRAP;
                    end
                    else if (is_sc && in_ram) begin
                        if (!reserved || reserved_address != target[31:2]) begin
                            state <= FINISH;
                        end
                        else if (stores_empty) begin
                            state <= ATOMIC_WRITE;
                        end
                    end
                    else if (is_atomic) begin
                        state <= in_ram ? ATOMIC_RESERVE : TRAP;
                    end
                    else if (in_ram) begin
                        state <= REFETCH;
                    end
                    else if (stores_empty) begin
                        state <= opcode[2] ? TRAP : DEVICE;
                    end
                end

                DEVICE: begin
                    if (device_ack) begin
                        state <= device_error ? TRAP : FINISH;
                    end
                end

                ATOMIC_RESERVE: begin
                    state <= ATOMIC_READ;
                end

                ATOMIC_READ: begin
                    if (read_accept) begin
                        state <= ATOMIC_WAIT;
                    end
                end

                ATOMIC_WAIT: begin
                    if (read_valid) begin
                        state <= is_lr ? FINISH : ATOMIC_WRITE;
                    end
                end

                ATOMIC_WRITE: begin
                    state <= ATOMIC_LAND;
                end

                ATOMIC_LAND: begin
                    if (landed) begin
                        state <= landed_failed && !is_sc ? ATOMIC_RESERVE : FINISH;
                    end
                end

                default: begin // TRAP, RETURN, REFETCH, FINISH
                    state <= IDLE;
                end
            endcase
        end
    end

    always_ff @(posedge clk) begin
        if (start) begin
            inst <= instruction;
            kind <= pre;
            inst_pc <= pc;
            fault <= fetch_fault;
            is_interrupt <= take_interrupt;
            leave_line <= predicted_taken;
            a <= rs1;
            b <= rs2;
        end
        if (state == DISPATCH) begin
            target <= base + displacement;
            if (is_interrupt) begin
                cause <= interrupt_cause;
            end
            else if (fault) begin
                cause <= 32'd1;
            end
            else if (opcode == 7'b1110011 && funct3 == '0 && !kind.illegal) begin
                cause <= inst[20] ? 32'd3 : 32'd11; // EBREAK, ECALL from machine mode
            end
            else if (is_control && !kind.illegal) begin
                cause <= 32'd0; // misaligned target of a taken control transfer
            end
            else begin
                cause <= 32'd2;
            end
        end
        if (state == ACCESS) begin
            cause <= {29'b0, 1'b1, is_store || (is_atomic && !is_lr), !misaligned}; // 4 to 7
        end
        if (state == DEVICE) begin
            cause <= {29'b0, 1'b1, is_store, 1'b1};
        end
        if (state == CSR_READ) begin
            cause <= 32'd2;
        end
    end
    always_comb begin
        if (cause[31] || cause == 32'd3 || cause == 32'd11) begin
            trap_value = '0;
        end
        else if (cause == 32'd1) begin
            trap_value = {inst_pc, 2'b00};
        end
        else if (cause == 32'd2) begin
            trap_value = inst;
        end
        else begin
            trap_value = target;
        end
    end

    // Device access. Bytes outside the mask are ignored in both directions.
    logic [31:0] device_shifted;
    logic [31:0] device_extended;
    assign device_request = state == DEVICE;
    assign device_write = is_store;
    assign device_address = {target[31:2], 2'b00};
    always_comb begin
        case (funct3[1:0])
            2'd0: begin
                device_mask = 4'b0001 << target[1:0];
                device_write_data = {4{b[7:0]}};
            end

            2'd1: begin
                device_mask = 4'b0011 << target[1:0];
                device_write_data = {2{b[15:0]}};
            end

            default: begin
                device_mask = 4'b1111;
                device_write_data = b;
            end
        endcase
        device_shifted = device_read_data >> {target[1:0], 3'b000};
        case (funct3[1:0])
            2'd0: begin
                device_extended = {{24{device_shifted[7] && !funct3[2]}}, device_shifted[7:0]};
            end

            2'd1: begin
                device_extended = {{16{device_shifted[15] && !funct3[2]}}, device_shifted[15:0]};
            end

            default: begin
                device_extended = device_shifted;
            end
        endcase
    end

    // The reservation has landed, behind every earlier store of this hart,
    // when the store buffer is empty again.
    assign read_request = state == ATOMIC_READ && stores_empty;
    assign read_address = target;
    always_comb begin
        store.valid = state == ATOMIC_RESERVE || state == ATOMIC_WRITE;
        store.address = target[17:2];
        store.data = {2{amo_result}};
        store.mask = target[2] ? 8'hf0 : 8'h0f;
        store.reserve = state == ATOMIC_RESERVE;
        store.conditional = state == ATOMIC_WRITE;
        if (store.reserve) begin
            store.mask = '0;
        end
    end

    always_ff @(posedge clk) begin
        case (state)
            CSR_READ: begin
                value <= csr_value;
            end

            DIVIDE: begin
                value <= quotient;
            end

            DEVICE: begin
                value <= device_extended;
            end

            ATOMIC_WAIT: begin
                value <= read_data;
            end

            ACCESS: begin
                value <= 32'd1; // result of an SC that fails at once
            end

            ATOMIC_LAND: begin
                if (is_sc) begin
                    value <= {31'b0, landed_failed};
                end
            end

            default: begin
            end
        endcase
    end

    assign invalidate = state == DRAIN && stores_empty && funct3[0];
    assign waiting_masked = state == SLEEP && !any_enabled;
    assign result = value;
    assign done = state inside {CSR_WRITE, TRAP, RETURN, REFETCH, FINISH};
    assign trapped = state == TRAP || state == REFETCH;
    assign write_register = done && !trapped && kind.writes_rd;
    // Instructions already taken from the buffer were decoded with the old
    // mstatus.FS and frm, so a write of either fetches them again.
    logic float_mode_written;
    assign float_mode_written = csr_write && inst[31:20] inside {12'h002, 12'h003, 12'h300};
    assign restart = done && (trapped || state == RETURN || leave_line || float_mode_written ||
        (opcode == 7'b0001111 && funct3[0]));
    always_comb begin
        if (state == TRAP) begin
            restart_pc = trap_vector;
        end
        else if (state == REFETCH) begin
            restart_pc = inst_pc;
        end
        else if (state == RETURN) begin
            restart_pc = return_pc;
        end
        else begin
            restart_pc = inst_pc + 30'd1;
        end
    end

`ifdef TANDEM_TRACE
    import "DPI-C" function void trace_trap(input int hart, input int pc, input int trap_cause, input int trap_tval);
    always_ff @(posedge clk) begin
        if (state == TRAP) begin
            trace_trap(HART_ID, {inst_pc, 2'b00}, cause, trap_value);
        end
    end
`endif
endmodule
