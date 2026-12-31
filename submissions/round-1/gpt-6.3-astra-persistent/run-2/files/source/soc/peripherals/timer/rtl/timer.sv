`include "mmio_if.vh"
`include "memory_map_pkg.vh"

// Machine timer: 64-bit MTIME counter and MTIMECMP compare register in
// bus.clk's domain (mmio_if.vh). MTIME advances once per bus.clk edge and
// wraps at 2^64.
//
// Offset  Name           Access  Fields and side effects
// 0x00    MTIME_LOW      RW      [31:0] counter bits [31:0]
// 0x04    MTIME_HIGH     RW      [31:0] counter bits [63:32]
// 0x08    MTIMECMP_LOW   RW      [31:0] compare bits [31:0]
// 0x0C    MTIMECMP_HIGH  RW      [31:0] compare bits [63:32]
//
// MTIME and MTIMECMP each occupy one 64-bit beat, at BASE_ADDRESS (8-byte
// aligned) and BASE_ADDRESS + 0x08; the 32-bit halves in the table are the
// software registers. Any nonempty byte mask is legal, including one that
// spans both halves: a write replaces each enabled byte, and a read returns
// the whole 64-bit value. A write to MTIME suppresses that edge's increment, so
// bytes outside the mask keep their pre-edge value. ready is always high, so
// every access completes in the cycle it is presented. Any other address or an
// empty mask completes with error, writes nothing and reads 0.
//
// timer_irq registers the next MTIME >= MTIMECMP comparison (unsigned).
// Reset clears both registers and irq; the first running edge raises the level;
// software lowers it by raising MTIMECMP above MTIME. With
// ASYNC_PERIPHERALS=1, system.sv passes it through a two-flop synchronizer
// into the CPU clock domain; otherwise it connects directly.
module timer #(
    parameter logic [31:0] BASE_ADDRESS = memory_map_pkg::TIMER_BASE
) (
    mmio_if.device bus, // bus.clk and asynchronous active-low bus.n_rst
    output logic timer_irq // level, in bus.clk's domain
);
    logic [63:0] mtime; // MTIME_HIGH/LOW counter
    logic [63:0] incremented;
    logic [63:0] written_mtime;
    logic [63:0] mtimecmp; // MTIMECMP_HIGH/LOW comparison value
    logic [63:0] written_mtimecmp;
    logic write_mtime;
    logic write_mtimecmp;
    (* keep = "yes" *) logic irq_tick;
    (* keep = "yes" *) logic irq_write_time;
    (* keep = "yes" *) logic irq_write_compare;
    logic select_mtime; // address selects the counter beat
    logic select_mtimecmp; // address selects the compare beat

    // The address selects an entire 64-bit register and byte enables select its
    // bytes: the upper word of an RV32 access arrives at the same beat address
    // with byte_enable[7:4]. Both halves may be enabled in a single beat.
    assign select_mtime = bus.address == BASE_ADDRESS;
    assign select_mtimecmp = bus.address == BASE_ADDRESS + 32'h8;

    assign bus.ready = 1'b1;
    assign bus.error = bus.address[2:0] != 0 ||
                       !(select_mtime || select_mtimecmp) || !(|bus.byte_enable);

    // Read multiplexer: the address selects the register whose value drives
    // bus.read_data (device to CPU, the value returned to a load). The CPU
    // samples it when a load completes.
    assign bus.read_data = bus.error ? 64'b0 :
                           (select_mtime ? mtime : mtimecmp);

    // Independently compare all three possible outcomes. The bus decode
    // selects one bit after the comparisons so it drives no carry chain.
    // Disabled bytes on an MTIME write retain their pre-increment value.
    assign incremented = mtime + 64'd1;
    assign write_mtime = bus.valid && bus.write && select_mtime && !bus.error;
    assign write_mtimecmp = bus.valid && bus.write && select_mtimecmp && !bus.error;
    for (genvar lane = 0; lane < 8; lane++) begin : merge
        assign written_mtime[8*lane +: 8] = bus.byte_enable[lane] ?
            bus.write_data[8*lane +: 8] : mtime[8*lane +: 8];
        assign written_mtimecmp[8*lane +: 8] = bus.byte_enable[lane] ?
            bus.write_data[8*lane +: 8] : mtimecmp[8*lane +: 8];
    end
    assign irq_tick = incremented >= mtimecmp;
    assign irq_write_time = written_mtime >= mtimecmp;
    assign irq_write_compare = incremented >= written_mtimecmp;

    // An MTIMECMP write still advances time. The intermediate value
    // between two word stores can raise the interrupt.
    always_ff @(posedge bus.clk or negedge bus.n_rst) begin
        if (!bus.n_rst) begin
            mtime <= 64'b0;
            mtimecmp <= 64'b0;
            timer_irq <= 1'b0;
        end
        else begin
            mtime <= write_mtime ? written_mtime : incremented;
            if (write_mtimecmp) begin
                mtimecmp <= written_mtimecmp;
            end
            if (write_mtime) begin
                timer_irq <= irq_write_time;
            end
            else if (write_mtimecmp) begin
                timer_irq <= irq_write_compare;
            end
            else begin
                timer_irq <= irq_tick;
            end
        end
    end
endmodule
