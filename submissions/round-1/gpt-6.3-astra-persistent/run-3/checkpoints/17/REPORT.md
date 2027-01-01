# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Hart 0 issues up to three instructions per cycle. The other harts issue up to two to save logic. All harts share a pipelined floating-point unit with round-robin dispatch. Hart 0 connects directly and the other harts have individual input and output registers. The decoder carries up to two instructions into the next fetch to fill more issue slots. A branch can share a group with a memory operation. A misprediction suppresses younger stores and device accesses. Hart 0 keeps a buffer of sequential instructions to shorten recovery after a prediction miss. A load can supply the next address calculation. A dedicated register captures arithmetic on returning data to shorten the memory path. Older instructions can retire alongside a fault. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align -fno-guess-branch-probability -fno-tree-loop-distribute-patterns`.

The 128 KiB RAM fits on chip. Synchronous replicas provide each hart with a fetch and a data read each cycle. Each hart and its RAM replicas occupy one quadrant of the FPGA to limit wiring delay. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 66,645 LUTs, 30,458 registers, 257 block RAM tiles and 28 DSPs. The tuned CPU clock is **89.583 MHz**. Worst setup, hold and pulse-width slacks are 0.009, 0.011 and 3.000 ns. All 91,347 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism’s reset release exception from `practice/fmax.tcl`. The other timing exceptions come from Prism’s board and clock-domain constraints. Early warnings concern RAM before unused ports are removed and setup before the clock adjustment. The final reports show 257 of 365 RAM tiles used and no failing paths.

## Practice results

`practice/bench.py sim` ran 5 repeats per application from a clean patched tree. I set `target_clock_mhz` to 89.583333 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,370,769 | 5,628,101 | 4.11× |
| crc32 | 1,605,054 | 12,204,037 | 7.60× |
| g723_enc | 115,281 | 845,742 | 7.34× |
| nettle-sha256 | 1,433,652 | 13,533,585 | 9.44× |
| pm | 3,277,750 | 357,961,908 | 109.21× |
| xgboost | 2,088,474 | 7,878,241 | 3.77× |
| cilksort | 273,363 | 979,744 | 3.58× |
| nw | 96,871 | 782,212 | 8.07× |

Estimated geometric means are **9.809× single-threaded**, **5.380× multithreaded** and **8.441× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 286 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,932,401 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 11,500,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. The clean Vivado rebuild for checkpoint 18 reproduced this bitstream with this patch and build script.

Xsim missed changes to signals read inside `select_slot` and `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
