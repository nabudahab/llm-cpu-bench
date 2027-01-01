# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart issues up to two instructions per cycle. The decoder can pair a saved instruction with the first word of the next fetch. A branch can share a group with a memory operation. A misprediction suppresses younger stores and device accesses. A small buffer of sequential instructions shortens recovery on a prediction miss. The register stage starts a RAM load early when the port is free and older writes have drained. Older instructions can retire alongside a fault. Tagged branch predictions and a return stack hide taken transfers on a hit. A scoreboard lets integer work overlap pipelined floating-point arithmetic. Each application uses `-O3 -funroll-loops -mstrict-align -fno-guess-branch-probability -fno-tree-loop-distribute-patterns`.

The 128 KiB RAM fits on chip. Synchronous replicas provide each hart with a fetch and a data read each cycle. A shared writer broadcasts posted stores to all copies in the same order. Loads check the local store queue. MMIO, fences and atomics drain older stores. The fabric serializes read-modify-write operations and tracks four-byte reservations. The UART boot service, 100 MHz timer and board I/O use Prism's memory map.

## Implementation

`bash submission/build.sh output` from the patched repository builds `configs/forge_system.toml` with Vivado 2025.2. The XC7A200T-1 uses 87,669 LUTs, 43,012 registers, 257 block RAM tiles and 60 DSPs. The tuned CPU clock is **89.888 MHz**. Worst setup, hold and pulse-width slacks are 0.028, 0.006 and 3.000 ns. All 121,107 routable nets are routed. No clockless registers or unconstrained internal endpoints were reported. The build uses Prism's inter-domain reset release exception from `practice/fmax.tcl`.

## Practice results

`practice/bench.py sim` ran 4 repeats per application from a clean patched tree. I set `target_clock_mhz` to 89.887640 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,555,410 | 5,628,101 | 3.62× |
| crc32 | 1,963,042 | 12,204,037 | 6.22× |
| g723_enc | 126,851 | 845,742 | 6.67× |
| nettle-sha256 | 1,838,611 | 13,533,585 | 7.36× |
| pm | 3,742,655 | 357,961,908 | 95.64× |
| xgboost | 2,267,066 | 7,878,241 | 3.48× |
| cilksort | 283,596 | 979,744 | 3.45× |
| nw | 100,981 | 782,212 | 7.75× |

Estimated geometric means are **8.461× single-threaded**, **5.173× multithreaded** and **7.482× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 320 random programs and 216 pressure tests matched Spike. The integer divider passed 30 million operand checks. The RAM sweep, PlatformIO device and interrupt checks, atomic tests, four-hart memory ordering and code visibility tests passed. Synthesis reported a preliminary BRAM excess. The routed design uses 257 of 365 tiles. On a clean tree, `practice/check.py` passed all five stages and reproduced the bitstream.

An extra `make gls` run for `multihart_memory` reached the five-million-cycle limit in the Xsim RTL reference before gate simulation started. Related Xsim runs missed changes to inputs read inside `select_slot` and `fp_operand` in `forge.sv`. This checkpoint uses both call patterns.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
