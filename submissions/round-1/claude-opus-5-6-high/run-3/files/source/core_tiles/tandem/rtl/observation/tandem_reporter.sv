`include "tandem_pkg.vh"
`include "datapath_report_pkg.vh"

// Simulation observer of one hart's retirements (datapath_report_pkg.vh). It
// follows both lanes from stage Y, recomputes every branch target from the
// instruction word and queues records in program order. A record whose
// register value comes from a long operation waits for that value, and the
// records behind it wait with it. Two records leave per clk cycle.
//
// Inputs prefixed y_ belong to stage Y and w_ to stage W, one cycle later.
// slow_ inputs describe the instruction in tandem_slow_unit; completed and
// trapped are high in its last cycle.
//
// With +FINISH_ON_WFI, a WFI that waits with every interrupt disabled ends the
// report: halted rises after its record, and stays until n_rst.
module tandem_reporter import tandem_pkg::*; (
    input logic clk,
    input logic n_rst,
    input uop_t y_uop [2],
    input logic [31:0] y_a [2],
    input logic [31:0] y_b [2],
    input logic [31:0] y_address,
    input logic [63:0] y_load_word,
    input logic [63:0] y_store_data,
    input logic [7:0] y_store_mask,
    input logic y_older1,
    input logic [1:0] w_retires,
    input logic [31:0] w_result [2],
    input logic w_long,           // lane 0's port writes a long or slow result
    input logic [4:0] w_long_rd,
    input logic w_fp_integer,     // lane 1's port writes a floating-point unit's result
    input logic [4:0] w_fp_integer_rd,
    input logic slow_start,
    input logic slow_from1,
    input slow_request_t slow_current,
    input logic slow_result,      // slow_result_data is written to slow_current.rd
    input logic [31:0] slow_result_data,
    input logic slow_read,        // slow_read_word answers a load or atomic
    input logic [63:0] slow_read_word,
    input logic slow_write,       // the store or atomic writes slow_write_word
    input logic [63:0] slow_write_word,
    input logic completed,
    input logic trapped,
    input logic [31:0] trap_pc,
    input logic [31:0] trap_cause,
    input logic [31:0] next_pc,
    input logic waiting,
    input logic interrupts_disabled,
    input logic stores_empty,
    output datapath_report_pkg::retirement_t [1:0] retired,
    output logic halted,
    output logic flushed
);
    import datapath_report_pkg::*;

    typedef struct {
        retirement_t entry;
        logic awaits; // rd_value is not known yet
    } pending_t;
    pending_t records [$];
    retirement_t w_entry [2];
    logic [1:0] w_awaits;
    logic w_older1;
    logic [31:0] w_instruction [2];
    logic [31:0] slow_instruction;
    logic [31:0] slow_value;
    logic slow_did_read;
    logic slow_did_write;
    logic [63:0] slow_read_q;
    logic [63:0] slow_write_q;
    logic [63:0] order;
    logic stopped;
    bit finish_on_wfi;
    initial begin
        finish_on_wfi = $test$plusargs("FINISH_ON_WFI");
    end

    // Bytes of a 64-bit word moved to the 32-bit word that holds address.
    function automatic logic [7:0] place_mask(input logic [31:0] address, input logic [7:0] mask);
        return address[2] ? {4'b0, mask[7:4]} : mask;
    endfunction

    function automatic logic [63:0] place(input logic [31:0] address, input logic [7:0] mask, input logic [63:0] data);
        logic [63:0] kept;
        for (int b = 0; b < 8; b++) begin
            kept[8*b +: 8] = mask[b] ? data[8*b +: 8] : 8'h00;
        end
        return address[2] ? {32'b0, kept[63:32]} : kept;
    endfunction

    function automatic logic [31:0] successor(
        input logic [31:0] pc, input logic [31:0] instruction, input logic [31:0] a, input logic [31:0] b
    );
        logic taken;
        case (instruction[6:0])
            7'h6f: begin // jal
                return pc + {{12{instruction[31]}}, instruction[19:12], instruction[20], instruction[30:21], 1'b0};
            end

            7'h67: begin // jalr
                return (a + {{20{instruction[31]}}, instruction[31:20]}) & ~32'd1;
            end

            7'h63: begin // conditional branches
                case (instruction[14:12])
                    3'd0: begin
                        taken = a == b;
                    end

                    3'd1: begin
                        taken = a != b;
                    end

                    3'd4: begin
                        taken = $signed(a) < $signed(b);
                    end

                    3'd5: begin
                        taken = $signed(a) >= $signed(b);
                    end

                    3'd6: begin
                        taken = a < b;
                    end

                    default: begin
                        taken = a >= b;
                    end
                endcase
                return taken ? pc + {{20{instruction[31]}}, instruction[7], instruction[30:25], instruction[11:8], 1'b0} :
                    pc + 32'd4;
            end

            default: begin
                return pc + 32'd4;
            end
        endcase
    endfunction

    always_ff @(posedge clk) begin
        w_older1 <= y_older1;
        for (int l = 0; l < 2; l++) begin
            w_instruction[l] <= y_uop[l].instruction;
            w_entry[l] <= '0;
            w_entry[l].valid <= 1'b1;
            w_entry[l].pc <= full_pc(y_uop[l].pc);
            w_entry[l].instruction <= y_uop[l].instruction;
            w_entry[l].pc_after <= successor(full_pc(y_uop[l].pc), y_uop[l].instruction, y_a[l], y_b[l]);
            w_entry[l].rd_write <= y_uop[l].write && !y_uop[l].rd[5];
            w_entry[l].rd <= y_uop[l].write && !y_uop[l].rd[5] ? y_uop[l].rd[4:0] : 5'd0;
            w_awaits[l] <= (y_uop[l].div || y_uop[l].fp) && y_uop[l].write && !y_uop[l].rd[5];
        end
        if (y_uop[0].load || y_uop[0].store) begin
            w_entry[0].memory_completed <= 1'b1;
            w_entry[0].memory_address <= y_address;
        end
        if (y_uop[0].load) begin
            w_entry[0].read_mask <= place_mask(y_address, y_store_mask);
            w_entry[0].read_value <= place(y_address, y_store_mask, y_load_word);
        end
        if (y_uop[0].store) begin
            w_entry[0].write_mask <= place_mask(y_address, y_store_mask);
            w_entry[0].write_value <= place(y_address, y_store_mask, y_store_data);
        end
        if (slow_start) begin
            slow_instruction <= w_instruction[slow_from1];
            slow_value <= '0;
            slow_did_read <= 1'b0;
            slow_did_write <= 1'b0;
        end
        if (slow_result) begin
            slow_value <= slow_result_data;
        end
        if (slow_read) begin
            slow_did_read <= 1'b1;
            slow_read_q <= slow_read_word;
        end
        if (slow_write) begin
            slow_did_write <= 1'b1;
            slow_write_q <= slow_write_word;
        end
    end

    function automatic pending_t slow_entry();
        pending_t result;
        logic access;
        result.awaits = 1'b0;
        result.entry = '0;
        result.entry.valid = 1'b1;
        result.entry.pc = full_pc(slow_current.pc);
        result.entry.instruction = slow_instruction;
        // A jump to an address without instructions retires, then traps there.
        result.entry.pc_after = trapped ? trap_pc : next_pc;
        result.entry.rd_write = slow_current.rd != '0 && !slow_current.rd[5] && !slow_current.store;
        if (result.entry.rd_write) begin
            result.entry.rd = slow_current.rd[4:0];
            result.entry.rd_value = slow_value;
        end
        access = slow_current.code == SLOW_ATOMIC || slow_current.code == SLOW_BUS;
        if (access) begin
            result.entry.memory_completed = 1'b1;
            result.entry.memory_address = slow_current.address;
        end
        if (slow_did_read) begin
            result.entry.read_mask = place_mask(slow_current.address, slow_current.mask);
            result.entry.read_value = place(slow_current.address, slow_current.mask, slow_read_q);
        end
        if (slow_did_write) begin
            result.entry.write_mask = place_mask(slow_current.address, slow_current.mask);
            result.entry.write_value = place(slow_current.address, slow_current.mask, slow_write_q);
        end
        return result;
    endfunction

    function automatic pending_t trap_entry();
        pending_t result;
        result.awaits = 1'b0;
        result.entry = '0;
        result.entry.valid = 1'b1;
        result.entry.trap = 1'b1;
        result.entry.pc = trap_pc;
        result.entry.cause = trap_cause;
        result.entry.pc_after = next_pc;
        if (!trap_cause[31] && slow_current.code != SLOW_FETCH_FAULT && !completed) begin
            result.entry.instruction = slow_instruction;
        end
        return result;
    endfunction

    // records is a simulation queue that every statement below updates in turn.
    /* verilator lint_off BLKSEQ */
    always @(posedge clk or negedge n_rst) begin
        pending_t incoming;
        int lane;
        if (!n_rst) begin
            records.delete();
            retired <= '0;
            order <= '0;
            stopped <= 1'b0;
        end
        else begin
            for (int l = 0; l < 2; l++) begin
                lane = 32'(l) ^ 32'(w_older1);
                if (w_retires[lane]) begin
                    incoming.entry = w_entry[lane];
                    incoming.awaits = w_awaits[lane];
                    if (w_entry[lane].rd_write && !w_awaits[lane]) begin
                        incoming.entry.rd_value = w_result[lane];
                    end
                    records.push_back(incoming);
                end
            end
            for (int l = 0; l < 2; l++) begin
                for (int i = 0; i < records.size(); i++) begin
                    if ((l == 0 ? w_long : w_fp_integer) && records[i].awaits &&
                        records[i].entry.rd == (l == 0 ? w_long_rd : w_fp_integer_rd)) begin
                        records[i].awaits = 1'b0;
                        records[i].entry.rd_value = w_result[l];
                        break;
                    end
                end
            end
            if (completed) begin
                records.push_back(slow_entry());
            end
            if (trapped) begin
                records.push_back(trap_entry());
            end
            if (finish_on_wfi && waiting && interrupts_disabled && !stopped) begin
                incoming.awaits = 1'b0;
                incoming.entry = '0;
                incoming.entry.valid = 1'b1;
                incoming.entry.halt = 1'b1;
                incoming.entry.pc = full_pc(slow_current.pc);
                incoming.entry.instruction = slow_instruction;
                incoming.entry.pc_after = incoming.entry.pc + 32'd4;
                records.push_back(incoming);
                stopped <= 1'b1;
            end

            retired <= '0;
            for (int l = 0; l < 2; l++) begin
                if (records.size() != 0 && !records[0].awaits) begin
                    incoming = records.pop_front();
                    incoming.entry.order = order + 64'(l);
                    retired[l] <= incoming.entry;
                    order <= order + 64'(l) + 64'd1;
                end
            end
        end
    end
    /* verilator lint_on BLKSEQ */
    assign halted = stopped && records.size() == 0;
    assign flushed = halted && stores_empty;
endmodule
