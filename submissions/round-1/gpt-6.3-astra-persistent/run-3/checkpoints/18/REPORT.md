# Forge on Nexys Video

Four in-order harts implement `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Hart 0 issues up to three instructions per cycle to accelerate the 20 single-threaded programs. Two-wide workers leave space for short routes. A shared pipelined FPU uses round-robin dispatch. Hart 0 connects directly to cut dependency latency. A scoreboard lets independent integer work continue.

The decoder can issue across fetch boundaries. It pairs branches with memory operations and cancels wrong-path side effects. A tagged predictor, return stack and hart 0’s buffer of sequential instructions reduce branch delays. Returning loads can feed the next address calculation or an adder with its own result register.

All 128 KiB of RAM is on chip. Each hart and its replicas occupy one quadrant for local instruction and data reads. The writer broadcasts queued stores to every copy in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual map.

## Implementation

Run `bash submission/build.sh output` on the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` at **89.583 MHz**. The XC7A200T-1 uses 66,645 LUTs, 30,458 registers, 257 of 365 block RAM tiles and 28 DSPs. Setup, hold and pulse-width slacks are 0.009, 0.011 and 3.000 ns. All 91,347 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. Initial capacity and timing warnings precede port trimming and clock tuning.

GCC 15.2 uses one line in `flags.txt` for all programs. I tested 119 settings. Compared with checkpoint 17 on the same bitstream, these flags improved the geometric mean by 1.73% on the five-repeat practice runs and 2.36% on 18 other workloads in shorter simulations.

## Practice results

`practice/bench.py sim` ran 5 repeats per application from a clean patched tree. I set `target_clock_mhz` to 89.583333 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,285,084 | 5,628,101 | 4.38× |
| crc32 | 1,580,954 | 12,204,037 | 7.72× |
| g723_enc | 117,213 | 845,742 | 7.22× |
| nettle-sha256 | 1,434,268 | 13,533,585 | 9.44× |
| pm | 3,024,611 | 357,961,908 | 118.35× |
| xgboost | 2,121,931 | 7,878,241 | 3.71× |
| cilksort | 273,301 | 979,744 | 3.58× |
| nw | 95,931 | 782,212 | 8.15× |

Estimated geometric means are **10.019× single-threaded**, **5.407× multithreaded** and **8.587× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. All 286 random programs and 108 pressure tests matched Spike across the harts. Separate retirement comparisons checked 6,932,401 records in 320 runs, including interrupt injection. Floating-point tests matched SoftFloat on 11,500,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. On a clean tree, `practice/check.py` passed all five stages and reproduced the bitstream.

Xsim missed changes to signals read inside `select_slot` and `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
