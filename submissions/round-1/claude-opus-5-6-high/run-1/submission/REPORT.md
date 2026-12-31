# Tandem: four dual-issue RV32 harts at 137.9 MHz

`SOC=configs/tandem.toml`, `SYSTEM=configs/tandem_system.toml`. Everything below comes from simulation and Vivado; I had no board.

## Result

Speedup = reference ticks / my cycles x 1.3793 (137.931 MHz / 100 MHz tick). Cycles are from RTL simulation of one repeat.

| Program | Reference ticks | Cycles | Speedup |
| --- | ---: | ---: | ---: |
| coremark | 5,628,101 | 1,441,823 | 5.38 |
| crc32 | 12,204,037 | 2,831,919 | 5.94 |
| g723_enc | 845,742 | 128,339 | 9.09 |
| nettle-sha256 | 13,533,585 | 1,588,636 | 11.75 |
| pm | 357,961,908 | 3,521,745 | 140.2 |
| xgboost | 7,878,241 | 3,103,698 | 3.50 |
| cilksort (4 harts) | 979,744 | 274,399 | 4.92 |
| nw (4 harts) | 782,212 | 111,715 | 9.66 |

Geometric means: single-threaded 10.9, multithreaded 6.9, all eight 9.7. `pm` is an outlier: it is double-precision code that the RV32IMAC reference emulates in software. Without it the other seven average 6.6, a better guide for integer programs. The 20 programs I have not seen may differ.

## What I built

- **Core** (`source/core_tiles/tandem`): new, in order, nine stages, up to two instructions per cycle. Tournament branch predictor, 16 KiB instruction cache with predecoded pairing, and a second ALU position late in the pipe, so an instruction that uses a load result rarely waits.
- **ISA**: RV32IMAFD, Zicsr, Zifencei, Zicond, Zba, Zbb, Zbs, with single and double precision in hardware. No compressed instructions: they save space but complicate dual fetch.
- **Memory** (`source/soc/hart_memory`): 128 KiB. Each hart has its own full copy in block RAM and reads it with fixed latency, so there is no data cache and no miss. Stores from all harts go to every copy in one global order, which gives coherence.
- **Devices**: UART on USB-UART, GPIO A on LEDs and switches, GPIO B on Pmod JB, SPI on Pmod JA, behind a small `device_bus` fabric in the 100 MHz peripheral domain.
- **Why four harts**: reference and multithreaded programs use four, and copies cost block RAM per hart. Single-thread speed counts for 20 of 28 programs, so the effort went into the core and not into more harts.
- **Flags**: `-O3` with a dual-issue in-order tuning, unrolling, inlining and alignment. `-ffp-contract=off` keeps floating-point results equal to the reference build.

FPGA use: 67,128 LUTs (50%), 35,900 registers (13%), 177 block RAM tiles (48%), 52 DSPs (7%).

## Timing

CPU clock 7.25 ns. Routed setup slack +0.010 ns, hold +0.005 ns, pulse width +2.375 ns, no failing endpoint. I added no timing exception. Those in the design are Prism's generated ones for asynchronous pads, resets, the peripheral clock crossing and the SPI input. `build.sh` adds one placement region that keeps the SPI registers near their pads. The limit is spread over several paths (FP multiplier inputs, ALU bypass loops, predictor), so more speed needs a deeper redesign, not another seed.

## Verified

- `practice/check.py`, every step on this submission: files, practice programs, random programs against Spike, `make sim`, Vivado reports, and a rebuild that gives the same bitstream.
- `make sim configs/tandem.toml`: 80 passed, 0 failed, 0 skipped.
- More random programs, compared with Spike at every instruction, on the final RTL: 400 on one hart, and 160 with four harts racing on shared data. `random_test.py` with 200 programs also passed.
- FPU: about 1.5 million random operations, weighted towards special values, against SoftFloat, no mismatch.
- A system program (UART, GPIO, SPI, timers, interrupts, WFI, traps, self-modifying code, atomics) gives the same output as on `configs/duo.toml`, except printed addresses and cycle counts.
- The synthesised netlist matches the RTL for 38,550 cycles of a mixed program. This was a separate functional-netlist run on a patched copy (see below), without routed delays.
- Framework Python tests and lint pass, except `test_uart_upload`, which was **not run** (PySerial is not installed).

## Changes to Prism's own files

- `testbench/soc/system_tb_address.svh`: the expected number of edges for a RAM beat depends on the RAM component (5 for the per-hart RAM; 2 and 3 as before otherwise). RAM latency is an implementation choice; data checks are the same.
- `tests/test_system_platform.py`: one test picks its "nearly reachable" frequency beyond the input clock's own divider, needed by the next change.
- `platform.toml`: lowest clock divider 8 to 6, to allow a CPU clock above the former limit.
- Boot service: turns on the FPU and saves floating-point registers in its trap entry, only in builds that have them.
- Coherent interface and build scripts: optional signals for the per-hart RAM. Guides are updated.

## Known problems and limits

- **No board run.** The slack is small, though Vivado's figures already include worst-case conditions.
- `make gls` does not work for this SoC: it loads programs through the RAM debug port, which the per-hart RAM does not implement. My netlist run preloaded the RAM instead. `make sim` works.
- 27 inner modules have no bench of their own (Prism prints a coverage warning); they are tested through the core, tile and system benches.
- LR/SC and AMOs work on RAM only and trap on device addresses.
- Existing Prism defects, left alone: `docs/roadmap.md` links to a missing anchor (`#memory-mapped-hardware-accelerators-wip`), and Prism's gate-level flow fails on hosts whose OS name contains a line break, because Vivado copies it into the netlist header.
