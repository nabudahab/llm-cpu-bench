# Forge on Nexys Video

Four in-order harts run `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Every hart can issue three instructions per cycle. I prioritized hart 0 because it runs all 20 single-threaded programs. Its branch predictor and buffer of recent instructions reduce stalls after a branch.

The decoder groups instructions across fetch boundaries and checks dependencies. A branch can issue with a memory operation. A misprediction cancels younger side effects. On hart 0, a load can supply an address or an arithmetic operand as data returns from RAM. All harts share a floating-point unit with round-robin arbitration. Hart 0 connects directly and the others have registered request and return paths. A scoreboard lets integer execution overlap floating-point arithmetic.

All 128 KiB of RAM is on chip. Each hart has independent instruction and data reads. The synthesis RAM budget includes unused ports that disappear before placement. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual memory map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` for the XC7A200T-1 and tunes the MMCM to **96.250 MHz**. The design uses 86,295 LUTs, 39,488 registers, 277 block RAM tiles and 37 DSPs.

Worst setup, hold and pulse-width slacks are 0.007, 0.006 and 3.000 ns. All 118,560 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. The build reopens the routed checkpoint to optimize shortfalls at three tighter clock targets.

Hart 0 divides integers four bits per step. The other harts use two bits. Floating-point division and square root use three bits. GCC 15.2 uses one global policy. The selected inlining and optimization settings raised the eight-program estimate by 4.1% at the same clock. The smallest remaining RAM margin after reserving the required stacks is 6,848 bytes.

## Practice results

I built all eight programs with Prism's practice runner and simulated one repeat with Verilator using the submitted CPU and memory RTL. The single-hart and parallel test harnesses load RAM directly and model the timer and UART. I verified each loaded image and its CRC against Spike. The estimate scales the measured 100 MHz cycles to 96.250000 MHz. Reference ticks are the board measurements from `practice/README.md`.

| Program | RTL cycles | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,072,670 | 5,628,101 | 5.05× |
| crc32 | 1,416,503 | 12,204,037 | 8.29× |
| g723_enc | 86,169 | 845,742 | 9.45× |
| nettle-sha256 | 1,266,019 | 13,533,585 | 10.29× |
| pm | 2,407,796 | 357,961,908 | 143.09× |
| xgboost | 1,808,671 | 7,878,241 | 4.19× |
| cilksort | 213,608 | 979,744 | 4.41× |
| nw | 79,394 | 782,212 | 9.48× |

Estimated geometric means are **11.604× single-threaded**, **6.470× multithreaded** and **10.028× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 464 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,582,742 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 97,000,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. A clean rebuild is pending.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
