# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart can issue three instructions per cycle. I prioritized hart 0 because it runs all 20 single-threaded programs. Its branch predictor and buffer of recent instructions reduce stalls after a branch.

The decoder groups instructions across fetch boundaries and checks dependencies. A branch can issue with a memory operation. A misprediction cancels younger side effects. On hart 0, a load can supply an address or an arithmetic operand as data returns from RAM. All harts share a floating-point unit with round-robin arbitration. Hart 0 connects directly and the others have registered request and return paths. A scoreboard lets integer execution overlap floating-point arithmetic.

All 128 KiB of RAM is on chip. Each hart has independent instruction and data reads. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual memory map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` for the XC7A200T-1 and tunes the MMCM to **88.889 MHz**. The design uses 77,354 LUTs, 36,083 registers, 257 block RAM tiles and 37 DSPs.

Worst setup, hold and pulse-width slacks are 0.051, 0.007 and 3.000 ns. All 105,897 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. Vivado’s capacity warning precedes port trimming. Its timing warning precedes clock tuning.

GCC 15.2 uses one line in `flags.txt`. I chose a branch cost of one and limited wide-type splitting and function cloning after timing common compiler options on 26 programs. This 128 KiB implementation runs slightly faster than checkpoint 21 on the practice mix.

## Practice results

`practice/bench.py sim` ran 5 repeats per application from a clean patched tree. I set `target_clock_mhz` to 88.888889 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,293,603 | 5,628,101 | 4.35× |
| crc32 | 1,593,418 | 12,204,037 | 7.66× |
| g723_enc | 117,169 | 845,742 | 7.22× |
| nettle-sha256 | 1,449,371 | 13,533,585 | 9.34× |
| pm | 2,987,039 | 357,961,908 | 119.84× |
| xgboost | 2,034,706 | 7,878,241 | 3.87× |
| cilksort | 254,123 | 979,744 | 3.86× |
| nw | 89,661 | 782,212 | 8.72× |

Estimated geometric means are **10.069× single-threaded**, **5.800× multithreaded** and **8.772× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 416 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,805,227 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 97,000,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. On a clean tree, `practice/check.py` passed all five stages and reproduced the bitstream.

This design shares `forge.sv`’s `select_slot` function with checkpoint 21. Its Xsim RTL issue can also affect this checkpoint.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
