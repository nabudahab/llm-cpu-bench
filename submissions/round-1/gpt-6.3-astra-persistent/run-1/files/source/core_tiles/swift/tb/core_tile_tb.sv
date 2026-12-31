`timescale 1ns/1ps
`include "tile_selection.vh"
`include "trap_causes_pkg.vh"
`include "cache_fabric_if.vh"
`include "coherent_bus_if.vh"
`include "datapath_report_if.vh"

// Swift tile with delayed memory targets. The directed case checks
// instruction pairing, data hazards, precise traps and terminal WFI.
// masked_wfi_ordinary checks timer wakeup and a masked wait.
// Run: make sim configs/swift.toml BENCH=core_tile_tb.sv
module core_tile_tb #(
    parameter bit PROGRAM = 0,
    parameter string CASE = ""
);
    import riscv_pkg::*;

    `include "core_tile_tb_masked_wfi.svh"

    if (CASE == "") begin : paired
        `include "core_tile_tb_paired.svh"

        initial begin
            wait (paired.done);
            wait (masked_wfi.done);
            $display("PASS core_tile_tb");
            $finish;
        end
    end
    else if (CASE == "masked_wfi") begin : waiting
        initial begin
            wait (masked_wfi.done);
            $display("PASS core_tile_tb CASE=masked_wfi");
            $finish;
        end
    end
    else begin : unknown
        initial begin
            $fatal(1, "Unknown tile case %s", CASE);
        end
    end
endmodule
