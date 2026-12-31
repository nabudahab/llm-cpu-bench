# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Hart 0 can issue three instructions per cycle. The other harts can issue two. I prioritized hart 0 because it runs all 20 single-threaded programs. Its branch predictor and buffer of recent instructions reduce stalls after a branch.

The decoder groups instructions across fetch boundaries and checks dependencies. A branch can issue with a memory operation. A misprediction cancels younger side effects. On hart 0, a load can supply an address or an arithmetic operand as data returns from RAM. Hart 0 has a private floating-point unit. The other harts share a second unit with round-robin arbitration. A scoreboard lets integer execution overlap floating-point arithmetic.

All 128 KiB of RAM is on chip. Each hart has independent instruction and data reads. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual memory map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` for the XC7A200T-1 and tunes the MMCM to **88.889 MHz**. The design uses 77,874 LUTs, 36,738 registers, 257 block RAM tiles and 58 DSPs.

Worst setup, hold and pulse-width slacks are 0.066, 0.003 and 3.000 ns. All 107,631 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. Vivado’s capacity warning precedes port trimming. Its timing warning precedes clock tuning.

GCC 15.2 uses one line in `flags.txt`. The narrower workers save logic for a second floating-point unit. Against checkpoint 19 with identical GCC options, the routed clock rose 2.5% and estimated throughput on 18 additional workloads rose 2.8% by geometric mean.

## Practice results

The Verilator test harnesses ran one repeat, with hart 0 for the first six programs and all harts for the last two. The harnesses supply UART and timer responses. All eight CRCs matched Spike. Estimates scale CPU cycles by the routed clock. The reference times are the four-hart board measurements in `practice/README.md`, in 100 MHz timer ticks. Full SoC measurements with the selected flags are pending.

| Program | CPU cycles | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,140,432 | 5,628,101 | 4.39× |
| crc32 | 1,416,500 | 12,204,037 | 7.66× |
| g723_enc | 104,698 | 845,742 | 7.18× |
| nettle-sha256 | 1,285,144 | 13,533,585 | 9.36× |
| pm | 2,653,009 | 357,961,908 | 119.93× |
| xgboost | 1,809,793 | 7,878,241 | 3.87× |
| cilksort | 241,798 | 979,744 | 3.60× |
| nw | 86,475 | 782,212 | 8.04× |

Estimated geometric means are **10.078× single-threaded**, **5.381× multithreaded** and **8.615× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 336 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 7,122,767 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 11,500,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. A clean rebuild is pending.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
