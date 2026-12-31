# Apex: High-Frequency Heterogeneous RV32IMAFDCB SoC for XC7A200T

## 1. Architecture and Design Rationale

**Apex** (`configs/apex.toml`, `configs/apex_system.toml`) is a 4-hart heterogeneous, cache-coherent RISC-V SoC built from scratch inside Prism for the Xilinx XC7A200T (`xc7a200tsbg484-1`, Nexys Video). All four harts implement the identical ISA **`rv32imafdcb_zbc_zicond_zicsr_zifencei`** (`-mabi=ilp32d`, ratified extensions supported by unmodified GCC 15.2.0 and Spike), run at **`95.238 MHz`** (`10.500 ns` period), and share **256 KiB of coherent BRAM RAM** (`fast_ram.sv`, direct BRAM addressing) over Prism's `atomic_snoop` MESI fabric (`coherent_line_bytes = 64`, `REGISTERED_RESPONSE = true`) along with the full Prism peripheral suite (`uart`, `gpio_a`, `gpio_b`, `spi`, `timer`, `irq_controller`) and `prism_ram_app_v4` boot service.

Because 20 of the 28 scored workloads (71.4%) are single-threaded on Hart 0 while 8 (28.6%, including one power-of-two workload) run across all harts, Apex allocates silicon asymmetrically to maximize both single-thread IPC and whole-chip clock frequency without routing congestion:

- **Hart 0 (Big Dual-Issue Superscalar Core)**:
  - **Front-end**: 16 KiB 2-way BRAM I-cache (64-byte lines), 8-byte fetch with RVC expansion, Dual-Bank 4-byte-granularity BTB (1024 entries = 2×512 banks so two branches in one 8-byte fetch block never alias), 12-bit Tournament Branch Predictor (4096-entry Gshare + 2048-entry Bimodal + 2048-entry Choice), 16-entry RAS, and 8-entry decoupled instruction queue.
  - **Execution & Register Files**: 2-wide in-order superscalar issue with 2× RV32I+Zba+Zbb+Zbs+Zicond ALUs, 4R3W Live-Value-Table (LVT) LUTRAM integer register file (cutting routing congestion and ~10k LUTs vs FF register files), 3R1W LUTRAM 64-bit FP register file, 2-cycle speculative load-use and mul-use bypass, 2-cycle pipelined DSP48E1 multiplier/CLMUL (`Zbc`), radix-4 integer divider (`DIV_PREP` + precomputed `3×divisor`), and dedicated IEEE-754 F/D units (single-cycle `apex_fpu_fast` with parallel NaN-box check, 12-stage pipelined FMA, 4-stage FCVT, and iterative FDIV/FSQRT).
  - **Memory**: 64 KiB 2-way MESI write-back D-cache (64-byte lines, 1 op/cycle pipelined hit path, parallel per-way load extraction, 2-entry skid buffer, LUTRAM MESI state arrays with pure-FF write-address decode, and `DC_UNCACHED_PREP` for clean MMIO timing).
- **Harts 1–3 (Compact Single-Issue Coherent Workers)**:
  - Single-issue 2R1W LUTRAM integer cores with 8 KiB I-cache, 32 KiB 2-way MESI D-cache (64-byte lines), 256-entry BTB, Tournament BP (512-entry Gshare + 256-entry Bimodal + 256-entry Choice), local ALU/MUL/DIV/FPU-fast, and a shared `apex_shared_fpu_hub` for FMA/FCVT/FDIV/FSQRT. Using 1 Big + 3 Small cores instead of 4× Big cores improved routed Fmax by >7% and reduced congestion while matching multithreaded throughput.
- **Compiler Flags (`flags.txt`)**: `-O3 -funroll-all-loops -finline-limit=1500 -mbranch-cost=2` (all legal `-O`/`-f`/`-m` options; swept across branch-cost, unroll, and inline-limit settings).

## 2. Routed Implementation and Resource Utilization

Synthesized at `125 MHz` (`8.0 ns`) and routed via `practice/fmax.tcl` (`netdelay` strategy) in Vivado 2025.2:

| Metric | Value | Notes |
|---|---|---|
| Achieved CPU Clock | **95.238 MHz** | `CLKOUT0_DIVIDE_F = 10.500` (`10.500 ns` period) |
| Setup / Hold / Pulse-Width Slack | **+0.047 ns / +0.000 ns / +3.000 ns** | 0 failing endpoints across 130,754 setup & 130,586 hold paths |
| Routing & Constraints | **95,393 / 95,393 nets routed** | 0 unconstrained internal endpoints; only standard `fmax.tcl` reset-release exemption |
| Logic & Memory Resources | **64,254 LUTs (47.7%)**, **35,127 FFs (13.0%)** | **160 RAMB36 + 28 RAMB18 (47.7%)**, **48 DSP48E1 (6.5%)** |

## 3. Measured Practice Results

All 8 practice benchmarks were compiled with `flags.txt`, simulated in Verilator via `practice/bench.py sim` (at `target_clock_mhz = 160`), verified bit-exact against Spike, and scaled to the routed **`95.238 MHz`** clock against the reference 4-core Prism Base system (`103.9 MHz`, `-O2`):

| Program | Type | Ref Ticks (100 MHz) | Apex Sim Ticks (160 MHz) | Apex Scaled Ticks (95.238 MHz) | Speedup |
|---|---|---:|---:|---:|---:|
| `coremark` | ST | 5,628,101 | 1,180,709 | 1,983,591 | **2.84×** |
| `crc32` | ST | 12,204,037 | 2,015,347 | 3,385,783 | **3.60×** |
| `g723_enc` | ST | 845,742 | 107,131 | 179,980 | **4.70×** |
| `nettle-sha256` | ST | 13,533,585 | 1,475,882 | 2,479,482 | **5.46×** |
| `pm` | ST | 357,961,908 | 5,595,002 | 9,399,603 | **38.08×** |
| `xgboost` | ST | 7,878,241 | 2,165,059 | 3,637,299 | **2.17×** |
| `cilksort` | MT (4 harts) | 979,744 | 342,099 | 574,726 | **1.70×** |
| `nw` | MT (4 harts) | 782,212 | 172,212 | 289,316 | **2.70×** |
| **Single-Threaded Geomean (6)** | ST | — | — | — | **5.28×** |
| **Multithreaded Geomean (2)** | MT | — | — | — | **2.15×** |
| **Practice Overall Geomean (8)** | All | — | — | — | **4.22×** |

*(Projected 28-program weighted geomean for 20 ST + 8 MT: **4.08×**; progressive checkpoints: CP01 3.10× @ 74.1 MHz -> CP02 3.55× @ 85.1 MHz -> CP03 4.01× @ 93.0 MHz -> CP04 4.03× @ 90.9 MHz -> CP05 4.22× @ 95.2 MHz.)*

## 4. Verification and Known Limitations

- **Practice programs**: 8/8 match Spike CRCs with 0 failures (`practice/bench.py sim`).
- **Random instruction testing**: 200/200 `llvm-snippy` programs (`practice/random_test.py`, seeds 4000–4199 across all 4 harts and all 6 mixes covering all 252 instruction names in `-march`) match Spike with zero mismatches or hangs, in addition to 48/48 local seeds and 200/200 on the prior checkpoint.
- **Prism full SoC suite**: `make sim configs/apex.toml` passed 100% (`0 skipped`), covering UART/GPIO/SPI/timer/IRQ peripherals, `prism_ram_app_v4` UART boot loading, traps/WFI/CSR/FENCE.I, and 4-hart RVWMO coherence litmus, atomic, and parallel workloads.
- **End-to-end submission rehearsal**: Verified with `practice/check.py` (clean checkout of `start` + `source.patch`, manifest/flag/RAM/peripheral checks, 8 practice programs, random Spike tests, full `make sim`, `timing.tcl`, and bit-for-bit bitstream reproducibility of `build.sh` vs `system.bit`/`routed.dcp`).
- **Known limitations**: Harts 1–3 share one pipelined/iterative FP compute hub (`apex_shared_fpu_hub`), so FP-heavy multithreaded loops serialize multi-cycle FP ops across worker harts (while Hart 0 runs a dedicated full-throughput FPU). Two new internal helper modules (`core_tile_shared`, `fast_ram`) are exercised through SoC integration benches rather than standalone unit benches (`make sim` reports 2 coverage warnings, 0 failures).
