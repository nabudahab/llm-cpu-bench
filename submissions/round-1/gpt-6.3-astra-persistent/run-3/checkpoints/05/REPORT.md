# Forge on Nexys Video

Four identical two-issue in-order harts run `rv32imafdb_zicond_zicsr_zifencei` with the `ilp32d` ABI. The primary lane handles memory, control transfers, CSRs and long operations. The second lane handles integer ALU work. A rolling buffer pairs instructions across adjacent 64-bit fetches. Older operations can retire alongside a fault in the second slot. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align -fno-guess-branch-probability -fno-tree-loop-distribute-patterns`.

The 128 KiB RAM fits on chip. Synchronous replicas provide every hart a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 61,256 LUTs, 33,656 registers, 289 block RAM tiles and 60 DSPs. The tuned CPU clock is **86.957 MHz**. Worst setup, hold and pulse-width slacks are 0.010, 0.016 and 3.000 ns. All 88,527 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,650,194 | 5,628,101 | 2.97× |
| crc32 | 2,178,471 | 12,204,037 | 4.87× |
| g723_enc | 123,339 | 845,742 | 5.96× |
| nettle-sha256 | 1,758,365 | 13,533,585 | 6.69× |
| pm | 5,377,273 | 357,961,908 | 57.89× |
| xgboost | 2,533,243 | 7,878,241 | 2.70× |
| cilksort | 289,186 | 979,744 | 2.95× |
| nw | 99,484 | 782,212 | 6.84× |

Estimated geometric means are **6.697× single-threaded**, **4.488× multithreaded** and **6.060× over eight programs**.

## Verification and limits

The full Prism SoC suite passed with no skips or coverage warnings. All 224 random cases (seeds 19300–19523) and 72 directed pressure tests matched Spike. Additional runs passed the tile, stream and fabric benches, a PlatformIO device and trap test, a memory-order stress test and 19 million floating-point comparisons with SoftFloat. Clean rebuild equivalence is pending for this revision.

Xsim missed changes to signals read inside `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
