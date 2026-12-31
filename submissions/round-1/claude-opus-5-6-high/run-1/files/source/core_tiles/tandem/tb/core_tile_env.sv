`include "tile_selection.vh"
`include "memory_map_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// One Tandem tile, its RAM copy, and a model of ROM and one device page behind
// the fabric channels. Words written to the page's first word are results; the
// other words are signals to the case, which samples stored and stored_offset.
// Load the program into memory.storage while n_rst is low.
module core_tile_env #(
    parameter int LATENCY = 3 // cycles from a request to its completion
) (
    input logic clk,
    input logic n_rst,
    input logic soft_irq,
    input logic timer_irq,
    input logic external_irq,
    output logic stored, // a device write completes at this edge
    output logic [3:0] stored_offset,
    output logic [31:0] stored_data,
    output logic halted,
    output logic flushed
);
    localparam logic [31:0] DEVICE = 32'h40000000;

    cache_fabric_if bus();
    coherent_bus_if link();
    datapath_report_if observed();
    core_tile #(.RESET_PC(memory_map_pkg::RAM_BASE)) dut (
        .clk(clk), .n_rst(n_rst), .cache_bus(bus), .coherent(link), .report(observed), .halted(halted), .flushed(flushed),
        .soft_irq(soft_irq), .timer_irq(timer_irq), .external_irq(external_irq)
    );
    hart_memory #(.HARTS(1), .BYTES(`PRISM_RAM_BYTES)) memory (
        .clk(clk), .n_rst(n_rst), .read(link.hart_read), .read_address(link.hart_read_address),
        .read_data(link.hart_read_data), .store(link.hart_store), .landed(link.hart_landed),
        .landed_failed(link.hart_landed_failed)
    );
    assign link.shared = 1'b0;
    assign link.upgrade_wait = 1'b0;
    assign link.lock_wait = 1'b0;
    assign link.snoop_command = coherence_pkg::SNOOP_NONE;
    assign link.snoop_address = '0;

    int instruction_age;
    int data_age;
    logic instruction_done;
    logic data_active;
    logic data_done;
    logic data_known;
    assign data_active = bus.data_read || bus.data_write;
    assign instruction_done = bus.instruction_read && instruction_age == LATENCY;
    assign data_done = data_active && data_age == LATENCY;
    assign data_known = bus.data_address[31:4] == DEVICE[31:4];
    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            instruction_age <= 0;
            data_age <= 0;
        end
        else begin
            instruction_age <= bus.instruction_read && !instruction_done ? instruction_age + 1 : 0;
            data_age <= data_active && !data_done ? data_age + 1 : 0;
            assert (!bus.instruction_read || bus.instruction_address < 32'(`PRISM_BOOT_ROM_BYTES))
            else begin
                $fatal(1, "Fabric fetch outside ROM at %08x", bus.instruction_address);
            end
        end
    end
    // ROM repeats: addi x28, x28, 1; jalr x0, 0(x1).
    assign bus.instruction_wait = !instruction_done;
    assign bus.instruction_error = 1'b0;
    assign bus.instruction_data = 64'h00008067_001e0e13;
    assign bus.data_wait = !data_done;
    assign bus.data_error = data_done && !data_known;
    assign bus.data_read_data = '0;
    assign stored = data_done && data_known && bus.data_write;
    assign stored_offset = {bus.data_address[3], bus.data_mask[4], 2'b00};
    assign stored_data = bus.data_mask[4] ? bus.data_write_data[63:32] : bus.data_write_data[31:0];

    initial begin
        for (int i = 0; i < `PRISM_RAM_BYTES / 8; i++) begin
            memory.storage[i] = '0;
        end
    end
endmodule
