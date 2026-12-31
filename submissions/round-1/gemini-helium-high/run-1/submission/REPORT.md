# Prism-Apex Submission Report

## Architecture

Prism-Apex (`configs/apex.toml`, `configs/apex_system.toml`) is an 8-hart coherent RV32IMAFDC+Zba+Zbb+Zbc+Zbs+Zicond+Zicsr+Zifencei (`ilp32d`) system built for the Nexys Video (`xc7a200tsbg484-1`) FPGA. It preserves Prism's boot service, UART upload protocol, `software-target.json` contract, memory-map style, PlatformIO compatibility, and built-in peripherals (`uart`, `gpio_a`, `gpio_b`, `spi`, `irq`, `timer`).

**Memory system:** `apex_ram.sv` provides 256 KiB of shared RAM (above the 160 KiB requirement for 8 harts) across 4 interleaved 64-bit true-dual-port BRAM banks. Port A serves cache refill reads via a per-bank round-robin crossbar with read-during-write forwarding; Port B serializes global stores, LR/SC reservations, AMOs, `ramif` uncached/test accesses, and debug reads/writes, broadcasting snoop invalidations (`snoop_inv_*`) to all harts on every store, successful SC, AMO, and external write.

**Heterogeneous 8-hart cluster (`apex_cluster.sv`):**
- **Hart 0 (`apex_core_dual.sv`):** 2-wide in-order dual-issue core optimized for the 20 single-threaded programs. Pipe 0 executes ALU/B/Zicond, branches, memory/AMO, MDU, FPU, CSR, and SYS; Pipe 1 executes ALU/B/Zicond or branches, with ALU+Mem/MDU/FPU instruction swapping. Front end: 32 KiB 2-way I$ (16-byte lines, 64-bit fetch beats), `F1 -> F2` beat register, 4-bank parcel-interleaved tournament branch predictor (`BTB=10`, `GHR=13`, `RAS=8`) probed in F1 with parallel per-parcel direct target adders, 16-parcel decoupled fetch queue (`apex_fetch_queue.sv`), registered 2-wide RVC expander (`exp0_r`/`exp1_r`), and 4-entry pre-decoded queue (`dq`). Back end: 32 KiB 2-way write-through D$ with 4-entry shift-down store buffer and read-only snoop Port B, dedicated effective-address adder, W-stage load/AMO/MDU/FPU/CSR forwarding, and a dedicated pipelined IEEE-754 SP+DP `apex_fpu.sv` (split partial-product multiply, separated align/add/CLZ/shift/subnormal-shift/round stages).
- **Worker harts 1–7 (`apex_core.sv`):** Compact single-issue cores for multithreaded scaling. Each has 8 KiB direct-mapped I$/D$, 2-entry shift-down store buffer, LUTRAM GPR/FPR and branch predictor (`BTB=7`, `GHR=9`), and shares one pipelined `u_worker_fpu` via round-robin arbitration so every hart executes the exact same `-march` binary.

**Why this design:** Single-threaded programs benefit heavily from hart 0's dual-issue width, large 32 KiB 2-way caches, banked tournament predictor, bit-manipulation/Zicond instructions, and dedicated DP/SP FPU, while multithreaded programs scale across 8 coherent harts (a power of two). Keeping workers single-issue with direct-mapped caches, distributed-RAM register files/predictors, and one shared FPU leaves ~25% LUT headroom for clean routing and higher Fmax.

**Compiler flags (`flags.txt`):**
```
-O3 -funroll-loops -fpeel-loops -ftracer -falign-functions=16 -falign-loops=16 -falign-jumps=16
```
Only `-O` and `-f` options are used (no banned flags). Loop peeling, tracing, and 16-byte alignment align hot loops to the 64-bit fetch beats and 16-byte I$ lines.

## Implementation & Timing

Synthesized with `configs/apex_system.toml` (`cpu = 75` MHz target, `peripheral = 100` MHz) and routed with `practice/fmax.tcl` strategy `netdelay` (`build.sh` invokes `netdelay` directly for deterministic rebuilds). No timing exceptions are added inside the CPU or memory system (only `practice/fmax.tcl`'s existing `domain_*_release_reg[2]` false path).

| Resource | Used | Available | Util% |
| --- | ---: | ---: | ---: |
| Slice LUTs (Logic / LUTRAM) | 101,481 (96,235 / 5,246) | 134,600 | 75.4% |
| Slice Registers (FFs) | 40,135 | 269,200 | 14.9% |
| Block RAM Tiles (RAMB36 / RAMB18) | 137.5 (98 / 79) | 365 | 37.7% |
| DSP48E1 | 64 | 740 | 8.6% |

| Clock | Frequency | Setup WNS | Hold WHS | WPWS | Failing Endpoints |
| --- | ---: | ---: | ---: | ---: | ---: |
| `clock_raw[0]` (CPU) | **61.147 MHz** | +0.092 ns | +0.050 ns | +6.927 ns | 0 / 132,678 |
| `board_clk` (peripheral) | 100.000 MHz | +0.594 ns | +0.054 ns | +3.000 ns | 0 / 1,999 |

Total endpoints timed: 172,075 setup, 171,908 hold, 47,315 pulse-width; **0 violations**.

## Measured Practice Results

Simulated with `practice/bench.py sim` using `flags.txt` and scaled to the routed CPU clock (`61.147 MHz`) vs. the reference 4-core Base (`RV32IMAC`) timer ticks (100 MHz basis):

| Program | Mode | Ref Ticks | Apex Ticks | Spike CRC | Speedup @ 61.147 MHz |
| --- | --- | ---: | ---: | --- | ---: |
| `coremark` | ST | 5,628,101 | 1,706,094 | ok | 2.02x |
| `crc32` | ST | 12,204,037 | 2,208,161 | ok | 3.38x |
| `g723_enc` | ST | 845,742 | 164,191 | ok | 3.15x |
| `nettle-sha256` | ST | 13,533,585 | 1,434,179 | ok | 5.77x |
| `pm` | ST | 357,961,908 | 6,944,394 | ok | 31.52x |
| `xgboost` | ST | 7,878,241 | 2,543,574 | ok | 1.89x |
| `cilksort` | MT | 979,744 | 222,689 | ok | 2.69x |
| `nw` | MT | 782,212 | 152,976 | ok | 3.13x |

- **ST geomean (6 programs):** 4.41x
- **MT geomean (2 programs):** 2.90x
- **All 8 practice programs geomean:** **3.97x** (20-ST / 8-MT weighted: 3.92x)

## Verification

- `make check configs/apex.toml`, `make check configs/apex_system.toml`, and `make lint configs/apex.toml`: passed cleanly with Verilator.
- `make sim configs/apex.toml`: passed (`0 skipped`), covering Prism's SoC, UART/GPIO/SPI/timer/IRQ, trap, coherence, and peripheral integration tests.
- `practice/bench.py sim` with `flags.txt`: 8/8 match Spike CRCs with 0 failures.
- `practice/random_test.py configs/apex.toml`: 360/360 programs match Spike across all 8 harts and all 6 instruction mixes (120 programs at seed 2000 + 240 programs at seed 5000).
- `practice/check.py` (all 5 steps: `files`, `programs`, `random`, `prism`, `vivado` clean rebuild from `start` + `source.patch`): **all 5 passed** (byte-for-byte bitstream match, 0 timing/DRC/routing violations).

## Known Limitations & Trade-offs

- **No unit-level benches for new Apex modules:** `make sim configs/apex.toml` reports 17 inventory warnings noting no standalone unit testbenches for the new `apex_*` modules; they are exercised together through `make sim`, `bench.py`, and `random_test.py`.
- **Single-threaded vs. Fmax trade-off:** The final pipeline cuts (`F1 -> F2`, `exp0_r`/`exp1_r`, `dq`, `FP_FMA_SUB`, `FP_CVT_RND`, `FP_PACK_S`, W-stage load forwarding) trade small cycle increases (~2–9% on individual kernels) for a 32% post-route Fmax increase (46.15 MHz in Checkpoint 01 to 61.15 MHz in Checkpoint 03).
- **Worker refill arbitration:** A registered `apex_ram` Port A request/response experiment (`M21b`) added +8–9% latency on `cilksort`/`nw` while gaining only ~0.4 MHz under `explore`, so it was reverted to keep the faster M20 design.
- **No board hardware access:** All results are from Vivado 2025.2 routed timing signoff and Verilator RTL simulation; no real Nexys Video board test was run.
