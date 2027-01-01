# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Hart 0 issues up to three instructions per cycle. The other harts issue up to two to save logic. All harts share a pipelined floating-point unit with round-robin dispatch. Hart 0 connects directly and the other harts have individual input and output registers. The decoder carries up to two instructions into the next fetch to fill more issue slots. A branch can share a group with a memory operation. A misprediction suppresses younger stores and device accesses. Hart 0 keeps a buffer of sequential instructions to shorten recovery after a prediction miss. A load can forward a pointer directly to the next address calculation. Older instructions can retire alongside a fault. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align -fno-guess-branch-probability -fno-tree-loop-distribute-patterns`.

The 128 KiB RAM fits on chip. Synchronous replicas provide each hart with a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 69,567 LUTs, 30,569 registers, 257 block RAM tiles and 28 DSPs. The tuned CPU clock is **82.051 MHz**. Worst setup, hold and pulse-width slacks are 0.001, 0.008 and 3.000 ns. All 93,685 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran 4 repeats per application from a clean patched tree. I set `target_clock_mhz` to 82.051282 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,496,941 | 5,628,101 | 3.76× |
| crc32 | 1,752,601 | 12,204,037 | 6.96× |
| g723_enc | 125,930 | 845,742 | 6.72× |
| nettle-sha256 | 1,565,450 | 13,533,585 | 8.65× |
| pm | 3,579,110 | 357,961,908 | 100.01× |
| xgboost | 2,280,801 | 7,878,241 | 3.45× |
| cilksort | 297,891 | 979,744 | 3.29× |
| nw | 105,818 | 782,212 | 7.39× |

Estimated geometric means are **8.982× single-threaded**, **4.931× multithreaded** and **7.731× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 360 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 7,074,804 records in 320 runs, including interrupt injection. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. The comparison used a fresh simulation run after a shell quoting error stopped the first test command. On a clean tree, `practice/check.py` passed all five stages and reproduced the bitstream.

Xsim missed changes to signals read inside `select_slot` and `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
