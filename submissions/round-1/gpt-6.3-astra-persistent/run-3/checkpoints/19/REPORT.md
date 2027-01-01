# Forge on Nexys Video

Four in-order harts implement `rv32imafdb_zbkb_zicond_zicsr_zifencei` with the `ilp32d` ABI. Each can issue three instructions per cycle. Hart 0 has a larger branch predictor, an instruction buffer for recovering from mispredictions and a direct connection to the shared floating-point unit. A round-robin arbiter serves all harts. A scoreboard lets integer work overlap floating-point arithmetic.

The decoder forms groups across fetch boundaries and checks for dependencies. A group can include both a branch and a memory operation. A wrong prediction cancels younger side effects. Forwarding paths let a load supply an address or an arithmetic operand as data returns from RAM. Floating-point division and square root produce three bits per step.

All 128 KiB of RAM is on chip. Each hart has independent instruction and data reads. A common writer broadcasts queued stores to every replica in order. Loads check older stores. Fences, atomics and MMIO wait for the queue to drain. The fabric serializes atomics and tracks four-byte reservations. Prism’s UART boot service, 100 MHz timer and board I/O use the usual map.

## Implementation

Run `bash submission/build.sh output` from the patched tree. Vivado 2025.2 routes `configs/forge_system.toml` on the XC7A200T-1. The build places each hart’s instruction and data RAMs in neighboring regions, then tunes the MMCM to **86.747 MHz**. The design uses 78,258 LUTs, 36,226 registers, 257 block RAM tiles and 37 DSPs.

Setup, hold and pulse-width slacks are 0.002, 0.017 and 3.000 ns. All 106,577 routable nets are routed. Vivado reports zero clockless registers and unconstrained internal endpoints. Timing exceptions cover Prism’s board, domain crossings and the reset release from `practice/fmax.tcl`. Initial capacity and timing warnings precede port trimming and clock tuning.

GCC 15.2 uses one line in `flags.txt`. The wider workers and faster arithmetic helped offset the lower clock. With the same flags, the projected geometric mean on 18 additional workloads rose 2.84% over checkpoint 18.

## Practice results

`practice/bench.py sim` ran 5 repeats per application from a clean patched tree. I set `target_clock_mhz` to 86.746988 in a manifest extending `configs/forge.toml` to simulate the routed clock. All eight CRCs matched Spike. Times are average 100 MHz timer ticks per repeat. The reference times come from the four-hart board measurements in `practice/README.md`.

| Program | RTL ticks | Reference ticks | Estimated speedup |
| --- | ---: | ---: | ---: |
| coremark | 1,325,568 | 5,628,101 | 4.25× |
| crc32 | 1,632,793 | 12,204,037 | 7.47× |
| g723_enc | 120,063 | 845,742 | 7.04× |
| nettle-sha256 | 1,481,298 | 13,533,585 | 9.14× |
| pm | 3,060,835 | 357,961,908 | 116.95× |
| xgboost | 2,084,985 | 7,878,241 | 3.78× |
| cilksort | 264,127 | 979,744 | 3.71× |
| nw | 90,370 | 782,212 | 8.66× |

Estimated geometric means are **9.831× single-threaded**, **5.666× multithreaded** and **8.566× over eight programs**.

## Verification and limits

Prism’s SoC suite passed with no skips or coverage warnings. Two runs with identical sources checked 656 random programs and 10,355,034 retirements across 480 instruction streams against Spike, including injected interrupts. All 108 pressure tests passed across the four harts. Floating-point results and flags matched SoftFloat on 94,000,000 operations. PlatformIO device and interrupt tests, a RAM sweep, atomic contention and code visibility passed. The 18 ordering tests saw no forbidden outcomes. On a clean tree, `practice/check.py` passed all five stages and reproduced the bitstream.

Xsim missed changes to signals read inside `select_slot` and `fp_operand` in `forge.sv` on related cores. This checkpoint uses the same calls, so its Xsim RTL results may differ from Verilator.

The board and hidden workloads were unavailable. All reported Forge execution measurements are simulations.
