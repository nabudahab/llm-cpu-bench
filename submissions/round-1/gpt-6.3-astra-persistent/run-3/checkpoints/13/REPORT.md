# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Hart 0 issues up to three instructions per cycle. The other harts issue up to two to save logic. All harts share a pipelined floating-point unit with round-robin dispatch. Hart 0 connects directly and the other harts have individual input and output registers. The decoder carries up to two instructions into the next fetch to fill more issue slots. A branch can share a group with a memory operation. A misprediction suppresses younger stores and device accesses. A small buffer of sequential instructions shortens recovery on a prediction miss. A load can forward a pointer directly to the next address calculation. Older instructions can retire alongside a fault. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align -fno-guess-branch-probability -fno-tree-loop-distribute-patterns`.

The 128 KiB RAM fits on chip. Synchronous replicas provide each hart with a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 68,514 LUTs, 30,800 registers, 257 block RAM tiles and 28 DSPs. The tuned CPU clock is **82.474 MHz**. Worst setup, hold and pulse-width slacks are 0.032, 0.011 and 3.000 ns. All 92,221 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran 4 repeats per application from a clean patched tree. I set `target_clock_mhz` to 82.474227 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,521,930 | 5,628,101 | 3.70× |
| crc32 | 1,743,615 | 12,204,037 | 7.00× |
| g723_enc | 126,563 | 845,742 | 6.68× |
| nettle-sha256 | 1,557,248 | 13,533,585 | 8.69× |
| pm | 3,585,152 | 357,961,908 | 99.85× |
| xgboost | 2,389,164 | 7,878,241 | 3.30× |
| cilksort | 313,039 | 979,744 | 3.13× |
| nw | 106,113 | 782,212 | 7.37× |

Estimated geometric means are **8.894× single-threaded**, **4.803× multithreaded** and **7.624× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All eight practice results, 284 random programs and 108 pressure tests matched Spike. Separate retirement comparisons checked 6,915,355 instruction and trap records in 320 runs, including interrupt injection. The PlatformIO device and interrupt test, RAM sweep, atomic contention, memory ordering and instruction visibility tests passed. Synthesis initially counted unused RAM ports. The routed design fits and meets timing after clock adjustment. On a clean tree, `practice/check.py` passed all five stages and reproduced the bitstream.

Xsim missed changes to signals read inside `select_slot` and `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
