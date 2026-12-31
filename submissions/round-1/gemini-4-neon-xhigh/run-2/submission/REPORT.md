# Phoenix Spark-2W Quad-Core RISC-V SoC Report

## 1. Architecture Overview

We designed and implemented **Phoenix Spark-2W**, a 4-hart coherent dual-issue in-order superscalar RISC-V SoC targeting the Xilinx Artix-7 XC7A200T (`xc7a200tsbg484-1`, Nexys Video). All four harts implement the exact same ratified ISA supported by GCC 15.2.0 and Spike:

`rv32imafdcb_zicsr_zifencei_zicond_zcb_zfa` (`ilp32d` ABI, 277 `llvm-snippy` opcodes).

### Core Microarchitecture (`phoenix_spark_core`)
- **Frontend**: 64 KiB 2-way set-associative instruction cache (`phoenix_icache`, 64-bit fetch bandwidth), 16-entry halfword fetch queue supporting RVC/Zcb compressed instructions and 32-bit straddle handling, and a 3-table TAGE + 512-entry BTB + 16-entry RAS branch predictor (`phoenix_bpu`) with 1-cycle registered BTB/TAGE/RAS training updates and immediate GHR/RAS-TOS recovery.
- **Decode & Dual-Issue**: 2-wide decompress + decode (`D1`/`D2`) into a 4-entry shift-down issue buffer (`is_q[0..3]`) where `is_q[0]` and `is_q[1]` drive the register files directly without head-pointer muxing. Paired lanes issue in order with full single-cycle ALU-to-ALU/LSU/MUL/FPU bypass across two independent single-cycle ALUs (`phoenix_alu`), a branch unit with carry-free `A + B == C` target mismatch detection, a 3-cycle DSP48E1 multiplier (`phoenix_mul`), a radix-2 divider (`phoenix_div`), and an LSU backed by a 64 KiB 2-way MESI data cache (`phoenix_dcache`, 1-entry store buffer with parallel per-way forwarding merge).
- **Asymmetric FPU Provisioning**: Hart 0 (`tile_spark_loc.toml`) instantiates dedicated local pipelined IEEE-754 single/double FPU units (`phoenix_fpu_fma`, `phoenix_fpu_cvt`, `phoenix_fpu_fast`, `phoenix_fpu_divsqrt`) and local `phoenix_div` for maximum single-threaded throughput on the 20 single-threaded benchmarks. Harts 1–3 (`tile_spark_sh.toml`) execute the identical ISA through a coherent shared FPU/DIV pool (`phoenix_fpu_pool`) inside the fabric, cutting area and routing congestion by ~25% while keeping full 4-hart scalability on multithreaded integer/memory workloads.

### Memory System, Coherence & Peripherals
- **Coherent Directory Fabric (`dir_mesh_bus`) & Wide RAM (`bram_wide`)**: Directory-based MESI coherence across all four 64 KiB D$ and I$ instances (RVWMO + `A` extension with line-locked LR/SC/AMO), connected to **256 KiB** of 256-bit-wide BRAM (`bram_wide`) providing full cache-line reads and writes in a single transfer with speculative directory-parallel reads.
- **Prism Software Contract & Peripherals**: Preserves the `prism_ram_app_v4` UART boot service, memory map (`RAM_BASE = 0x1000_0000`, `256 KiB`), PlatformIO/SDK generation, timer, interrupt controller, UART (USB-UART), two GPIOs (`gpio_a`, `gpio_b`), and SPI (`spi`, with a dedicated IOB `sck_out` flip-flop for clean 25 MHz `board_spi_0 -> board_clk` timing).

## 2. Key Design Decisions & Implementation Results

Early exploration of an 8-hart heterogeneous configuration (1× 2-wide OoO + 7× 1-wide Spark) filled 88–92% of the XC7A200T and topped out at 50.0–53.3 MHz (`2.53×` projected 28-program geometric mean), penalizing the 20 single-threaded programs (71.4% of score weight). Pivoting to 4 identical-ISA dual-issue Spark-2W harts cut LUT utilization to ~65% and raised routed Fmax from 53.3 MHz to **89.888 MHz** (`+68.5%` clock, `+42%` overall score).

Key timing optimizations that closed Fmax cleanly at **89.888 MHz** (11.125 ns) with zero CPU/memory timing exceptions:
- 2-stage nibble-parallel FP unpack (`fp_preunpack` / `fp_finish_unpack`) and Stage-5 parallel rounding incrementers in `phoenix_fpu_fma`.
- Direct bit-decoded `alu_op_t` with a 3-stage radix-4 bit-reversal unified shifter (`phoenix_alu`) and 1-LUT5 E1 bypass muxing.
- Shift-down `is_q[0..3]` with precomputed FF-driven per-consume-count write enables and speculative `is_consume_spec` decoupling branch/LSU traps from queue clock enables.
- Registered AMO preparation (`DC_ATOM_PREP`), FF-only snoop data-port ownership (`snp_uses_data_port`), and 1-cycle dirty snoop line capture (`DM_SNOOP_CAP`) in `phoenix_dcache` / `dir_mesh_bus`.
- Dedicated IOB `sck_out` flop in `spi.sv` (`+4.511 ns` slack on `board_spi_0 -> board_clk`).

### Post-Route Resource & Timing Summary (`routed.dcp`, Vivado 2025.2, `explore`)

| Metric | Achieved | Available / Limit | Status |
| --- | --- | --- | --- |
| CPU Clock (`clock_raw[0]`) | **89.888 MHz** (11.125 ns) | WNS `+0.099 ns`, WHS `+0.003 ns`, WPWS `+4.312 ns` | MET |
| Peripheral / SPI Clocks | 100.0 MHz / 25.0 MHz | `board_clk` `+0.461 ns`, `board_spi_0->board_clk` `+4.511 ns` | MET |
| Slice LUTs / Registers | 87,267 (`64.83%`) / 39,244 (`14.58%`) | 134,600 LUTs / 269,200 FFs (0 latches) | Fits |
| Block RAM / DSP48E1 | 220 (`60.27%`) / 34 (`4.59%`) | 365 RAMB36 tiles / 740 DSP48E1 | Fits |
| Routing & `check_timing` | 120,218 / 120,218 nets routed | 0 unrouted nets, 0 loops, 0 unconstrained clocks/paths | Clean |

## 3. Compiler Flags (`flags.txt`)

```text
-O3 -funroll-all-loops -ftracer -fpeel-loops -fmodulo-sched -fmodulo-sched-allow-regmoves -frename-registers -fgcse-sm -fgcse-las -fweb -falign-jumps=8 -falign-loops=8 -falign-functions=8 -mbranch-cost=6 -fomit-frame-pointer
```

These standard GCC 15.2.0 flags expose instruction-level parallelism for the 2-wide in-order pipeline (`-funroll-all-loops`, `-fpeel-loops`, `-fmodulo-sched`, `-frename-registers`, `-fweb`), align hot branch/loop targets to the 8-byte fetch packet boundary (`-falign-*-=8`), prefer branchless `Zicond`/`Zbb` `min`/`max` sequences (`-mbranch-cost=6`), and reduce stack traffic (`-fomit-frame-pointer`) while keeping strict IEEE-754 compliance.

## 4. Measured Practice Benchmark Results

Simulated in Verilator (`practice/bench.py sim`) at 100 MHz timer ticks and scaled to achieved routed frequency (**89.888 MHz**); all 8 CRCs match Spike exactly (`0` failures):

| Program | Mode | Reference Ticks | Spark-2W @ 100 MHz | Spark-2W @ 89.888 MHz | Real Speedup |
| --- | --- | ---: | ---: | ---: | ---: |
| `coremark` | ST | 5,628,101 | 2,506,490 | 2,788,470 | **2.018×** |
| `crc32` | ST | 12,204,037 | 4,051,421 | 4,507,206 | **2.708×** |
| `g723_enc` | ST | 845,742 | 213,554 | 237,579 | **3.560×** |
| `nettle-sha256` | ST | 13,533,585 | 2,390,495 | 2,659,426 | **5.089×** |
| `pm` | ST | 357,961,908 | 8,097,056 | 9,007,975 | **39.738×** |
| `xgboost` | ST | 7,878,241 | 4,062,176 | 4,519,171 | **1.743×** |
| `cilksort` | MT (4h) | 979,744 | 448,793 | 499,282 | **1.962×** |
| `nw` | MT (4h) | 782,212 | 278,978 | 310,363 | **2.520×** |
| **Summary** | **6 ST / 2 MT** | **ST GM: 4.359×** | **MT GM: 2.224×** | **Practice GM (8): 3.684×** | **Proj. 28-prog GM: 3.596×** |

## 5. Verification Summary & Known Notes

- **Manifests & Lint**: `make check configs/phoenix.toml`, `make check configs/phoenix_system.toml`, and `make lint configs/phoenix.toml` pass with 0 errors and 0 warnings.
- **Prism Test Suite**: Full `make sim configs/phoenix.toml` passes completely (all peripheral benches, CDC benches, `system_tb` directed/program/coherent/multi-hart/interrupt/trap/WFI/self-modifying-code tests).
- **Random Instruction Fuzzing vs. Spike**: `practice/random_test.py configs/phoenix.toml --count 240 --jobs 4` passed **240 / 240** programs across all 4 harts and all 6 mixes (`even`, `ordinary`, `integer`, `floating`, `memory`, `branches`), covering every instruction in our `-march`.
- **Practice Programs vs. Spike**: All 8 practice programs built with `submission/flags.txt` match Spike CRCs bit-for-bit in RTL simulation.
- **End-to-End Rehearsal (`practice/check.py`)**: Verified clean checkout from `start` + `source.patch`, `files`, `programs`, `random`, `prism`, and `vivado` (`timing.tcl` + full rebuild via `build.sh` matching `submission/system.bit` byte-for-byte after `0xaa995566`).
- **Known Limitations / Notes**: No custom timing exceptions were added inside the CPU or memory system (only Prism's standard CDC/SPI constraints and `fmax.tcl`'s reset-release rule). Harts 1–3 share one pipelined FPU/DIV pool (`phoenix_fpu_pool`), so multithreaded FP-heavy workloads experience modest FPU arbitration latency compared to Hart 0 while remaining architecturally identical.
