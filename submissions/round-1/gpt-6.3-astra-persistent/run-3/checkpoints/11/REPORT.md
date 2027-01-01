# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart issues up to three instructions per cycle. Hart 0 has private floating-point hardware. The remaining harts share a pipelined unit with round-robin dispatch. The decoder carries up to two instructions into the next fetch to fill more issue slots. A branch can share a group with a memory operation. A misprediction suppresses younger stores and device accesses. A small buffer of sequential instructions shortens recovery on a prediction miss. A load can forward a pointer directly to the next address calculation. Older instructions can retire alongside a fault. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align -fno-guess-branch-probability -fno-tree-loop-distribute-patterns`.

The 128 KiB RAM fits on chip. Synchronous replicas provide each hart with a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 95,834 LUTs, 40,406 registers, 257 block RAM tiles and 40 DSPs. The tuned CPU clock is **76.923 MHz**. Worst setup, hold and pulse-width slacks are 0.123, 0.050 and 3.000 ns. All 127,135 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,229,508 | 5,628,101 | 3.52× |
| crc32 | 1,438,121 | 12,204,037 | 6.53× |
| g723_enc | 101,180 | 845,742 | 6.43× |
| nettle-sha256 | 1,284,628 | 13,533,585 | 8.10× |
| pm | 2,936,441 | 357,961,908 | 93.77× |
| xgboost | 1,874,129 | 7,878,241 | 3.23× |
| cilksort | 221,216 | 979,744 | 3.41× |
| nw | 80,128 | 782,212 | 7.51× |

Estimated geometric means are **8.447× single-threaded**, **5.058× multithreaded** and **7.430× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 448 random programs and 216 pressure tests matched Spike. Instruction traces agreed over 6,567,859 retirements in 320 runs with interrupts and traps. The FPU passed 66.5 million SoftFloat comparisons. The RAM sweep, PlatformIO device and interrupt checks, atomic contention and four-hart memory ordering tests passed. On a clean tree, `practice/check.py` passed all five stages and reproduced the bitstream.

Xsim missed changes to signals read inside `select_slot` and `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
