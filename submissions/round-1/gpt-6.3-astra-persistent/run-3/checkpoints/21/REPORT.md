# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart can issue three instructions per cycle. I prioritized hart 0 because it runs all 20 single-threaded programs. Its branch predictor and buffer of recent instructions reduce stalls after a branch.

The decoder groups instructions across fetch boundaries and checks dependencies. A branch can issue with a memory operation. A misprediction cancels younger side effects. On hart 0, a load can supply an address or an arithmetic operand as data returns from RAM. All harts share a floating-point unit with round-robin arbitration. Hart 0 connects directly and the others have registered request and return paths. A scoreboard lets integer execution overlap floating-point arithmetic.

All 144 KiB of RAM is on chip. Each hart has independent instruction and data reads. The synthesis RAM budget includes unused ports that disappear before placement. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual memory map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` for the XC7A200T-1 and tunes the MMCM to **88.462 MHz**. The design uses 78,067 LUTs, 36,693 registers, 297.5 block RAM tiles and 37 DSPs.

Worst setup, hold and pulse-width slacks are 0.008, 0.016 and 3.000 ns. All 110,134 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. Vivado’s timing warning precedes clock tuning.

GCC 15.2 uses one line in `flags.txt`. I widened all three workers for parallel throughput. With these flags the threaded pair gains 7.2% over checkpoint 20 by geometric mean. The single-threaded mean falls 1.4%.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,227,806 | 5,628,101 | 4.05× |
| crc32 | 1,438,131 | 12,204,037 | 7.51× |
| g723_enc | 103,427 | 845,742 | 7.23× |
| nettle-sha256 | 1,289,118 | 13,533,585 | 9.29× |
| pm | 2,627,633 | 357,961,908 | 120.51× |
| xgboost | 1,781,969 | 7,878,241 | 3.91× |
| cilksort | 220,344 | 979,744 | 3.93× |
| nw | 81,712 | 782,212 | 8.47× |

Estimated geometric means are **9.939× single-threaded**, **5.771× multithreaded** and **8.676× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 352 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,633,460 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 11,500,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. A clean rebuild is pending.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
