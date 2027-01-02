# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart can issue three instructions per cycle. I prioritized hart 0 because it runs all 20 single-threaded programs. Its branch predictor and buffer of recent instructions reduce stalls after a branch.

The decoder groups instructions across fetch boundaries and checks dependencies. A branch can issue with a memory operation. A misprediction cancels younger side effects. On hart 0, a load can supply an address or an arithmetic operand as data returns from RAM. All harts share a floating-point unit with round-robin arbitration. Hart 0 connects directly and the others have registered request and return paths. A scoreboard lets integer execution overlap floating-point arithmetic.

All 128 KiB of RAM is on chip. Each hart has independent instruction and data reads. The synthesis RAM budget includes unused ports that disappear before placement. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual memory map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` for the XC7A200T-1 and tunes the MMCM to **96.250 MHz**. The design uses 86,295 LUTs, 39,488 registers, 277 block RAM tiles and 37 DSPs.

Worst setup, hold and pulse-width slacks are 0.007, 0.006 and 3.000 ns. All 118,560 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. The build reopens the routed checkpoint to optimize shortfalls at three tighter clock targets.

GCC 15.2 uses one line in `flags.txt`. An extra physical optimization pass after routing reduced the critical path. The MMCM multiplies the 100 MHz board input by 9.625 and divides by 10. This raises the CPU clock 0.26% over checkpoint 29 with identical RTL.

## Practice results

`practice/bench.py sim` ran one repeat per application on `configs/forge.toml`. All eight CRCs matched Spike. Both time columns use 100 MHz timer ticks. The reference column comes from the four-hart board measurements in `practice/README.md`. The RTL simulation used a 100 MHz CPU. Speedups scale the RTL ticks to the routed clock, so interrupt timing and thread scheduling on hardware can differ.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,146,435 | 5,628,101 | 4.73× |
| crc32 | 1,416,533 | 12,204,037 | 8.29× |
| g723_enc | 105,075 | 845,742 | 7.75× |
| nettle-sha256 | 1,275,048 | 13,533,585 | 10.22× |
| pm | 2,409,472 | 357,961,908 | 142.99× |
| xgboost | 1,808,893 | 7,878,241 | 4.19× |
| cilksort | 224,510 | 979,744 | 4.20× |
| nw | 79,547 | 782,212 | 9.46× |

Estimated geometric means are **11.089× single-threaded**, **6.305× multithreaded** and **9.629× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 464 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,582,742 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 97,000,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. A clean rebuild is pending.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
