`timescale 1ns/1ps
`include "tile_selection.vh"
`include "memory_map_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Tandem core_tile with its RAM copy and a delayed ROM and device model. Each
// case is a short program in RAM that writes its results to a device, where the
// case compares them in order.
//   execution  forwarding, late operands, multiplication, division, Zba, Zbb,
//              Zicond, floating point, calls, a ROM fetch, FENCE.I and atomics
//   traps      every exception cause, the three interrupts, masked WFI and the
//              terminal stop of +FINISH_ON_WFI
// The model answers a beat after LATENCY cycles and reports an error for any
// address outside ROM and its device page.
// Run: make sim configs/tandem.toml BENCH=core_tile_tb.sv
module core_tile_tb #(
    parameter bit PROGRAM = 0,
    parameter string CASE = ""
);
    if (1) begin : execution
        `include "core_tile_tb_execution.svh"
    end

    if (1) begin : traps
        `include "core_tile_tb_traps.svh"
    end

    initial begin
        assert (!PROGRAM && CASE == "")
        else begin
            $fatal(1, "The tile reports no retirement, so programs run in system_tb");
        end
        wait (execution.done && traps.done);
        $display("PASS core_tile_tb: execution and traps");
        $finish;
    end
endmodule
