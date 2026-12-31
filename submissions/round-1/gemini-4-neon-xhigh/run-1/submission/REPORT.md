# Nova SoC — Final Submission Report

## 1. What We Built and Why

Nova (`configs/nova.toml`, `configs/nova_system.toml`) is an asymmetric 4-hart coherent RV32IMAFDC+Zba+Zbb+Zbc+Zbkb+Zbs+Zcb+Zfa+Zicond+Zicsr+Zifencei SoC built on Prism for the Digilent Nexys Video (`xc7a200tsbg484-1`). Because 20 of the 28 scored programs run single-threaded on Hart 0 and 8 run across all harts, the design concentrates superscalar issue, branch-prediction capacity, and L1 cache size on Hart 0 while using three compact single-issue cores for Harts 1–3, keeping FPGA utilization at 63.4% LUTs so timing closes above 100 MHz.

### Core Microarchitecture
- **Hart 0 (`nova_lite`, 2-wide in-order superscalar, 6-stage pipeline)**:
  - **Frontend**: 16-byte fetch bundles with line/prefetch buffers, early BTB redirect/prefetch, 2-wide RVC decompressor + decode (`F2`/`F2D`), 8-entry fetch queue, 4-table TAGE predictor (1024-entry bimodal T0 + three 256-entry tagged tables with registered folded GHR), 2-way 512-entry BRAM BTB, and 16-entry RAS.
  - **Execution & Issue**: Dual ALU (`u_alu0`/`u_alu1` with dedicated direct compare subtractor and single-LUT final output mux), M1 late-ALU (`u_late_alu0`/`u_late_alu1`) eliminating Load->ALU and ALU0->ALU1 bubbles, dual-issue pairing for Branch + ALU/FP_FAST/non-atomic LSU and ALU+ALU WAW, 3W LUTRAM+LVT register files (`nova_regfile`), 2-cycle DSP48E1 integer/carry-less multiplier (`nova_mul`), radix-2 divider (`nova_div`), and full IEEE-754 single/double FPU + Zfa (`nova_fpu_fast`, 5-cycle `nova_fpu_cvt`, 12-cycle DSP48E1 carry-select `nova_fpu_fma`, radix-2 `nova_fpu_divsqrt`).
  - **L1 Caches**: 64 KiB 2-way L1I (`nova_icache_64k`) and 64 KiB 2-way MESI L1D (`nova_dcache_64k`) with 32-byte lines, 64-bit native data path, 1-entry Store Commit Buffer (`stb`) for back-to-back load/store hit throughput, and split 4-byte-aligned 64-bit `FLD`/`FSD` support.
- **Harts 1–3 (`nova_mini`, 1-wide in-order, 6-stage pipeline)**:
  - Implements the identical ISA and shared execution/FPU units with single-write-port LUTRAM register files, 16-byte fetch + Gshare/BRAM-BTB/8-RAS predictor, 16 KiB 2-way L1I, and 16 KiB 2-way MESI L1D with `stb`.
- **Memory & Coherence**:
  - **Coherent Bus (`nova_snoop`)**: 64-bit MESI snooping crossbar with hardware line locking for RV32A `LR`/`SC`/`AMO` (RVWMO-compliant).
  - **Storage & Peripherals**: 256 KiB BRAM RAM (`memory_256k.toml`, double the 128 KiB minimum), Prism UART boot service (`boot/service.toml`), 1 UART (USB-UART), 2 GPIOs (`gpio_a`, `gpio_b`), 1 SPI (Pmod JA), machine timer, and interrupt controller on a 50 MHz peripheral clock.
- **Compiler Flags (`flags.txt`)**:
  `-O3 -mbranch-cost=1 -funroll-all-loops -finline-limit=1000 -falign-functions=16 -falign-loops=16 -fmodulo-sched -fmodulo-sched-allow-regmoves`
  Selected across >25 legal flag sweeps: aligns function entries and loop headers to Nova's 16-byte fetch bundle without padding branch targets inside branch-heavy trees (dropping `-falign-jumps=16` accelerated `xgboost` by 9.1%), unrolls loops to feed dual-issue, and enables modulo scheduling for FP/DSP loops (max practice ELF footprint 96.3 KiB vs. 256 KiB RAM).

## 2. Implementation, Utilization & Timing (Vivado 2025.2)

- **Routed CPU Clock**: **101.266 MHz** (`9.875 ns` period, single strategy `extratiming` via `practice/fmax.tcl`; peripheral clock `50.000 MHz`).
- **Timing Closure**: Setup WNS **`+0.066 ns`**, Hold WHS **`+0.050 ns`**, Pulse-Width WPWS clean, 0 unconstrained clocks/internal endpoints, 0 unrouted nets, 0 DRC errors, and zero timing exceptions added inside the CPU or memory system (only Prism's standard CDC/reset constraints and `fmax.tcl`'s `domain_*_release` false path).
- **Resource Utilization (`xc7a200tsbg484-1`)**:
  - **Slice LUTs**: `85,348 / 134,600` (`63.4%`, incl. `2,404` LUTRAMs, `69` SRLs) — `tile_0`: `30,060`, `tile_1..3`: `17,147–17,551`, `fabric`: `1,261`
  - **Flip-Flops**: `51,274 / 269,200` (`19.0%`)
  - **Block RAM**: `134 RAMB36` + `8 RAMB18` (`138 / 365 = 37.8%`, incl. `64 RAMB36` for 256 KiB RAM)
  - **DSP48E1**: `52 / 740` (`7.0%`, 13 per hart: 4 in `nova_mul`, 9 in `nova_fpu_fma`)

## 3. Measured Practice Results (at 101.266 MHz)

All 8 practice programs match Spike CRCs with 0 failures. Real-time speedup against the 4-hart Base RV32IMAC reference (`103.9 MHz`, `-O2`) is `(ref_ticks / sim_ticks) * (101.266 / 142.857)`:

| Program | Mode | Reference Ticks | Nova Sim Ticks (@142.857 MHz) | True Speedup (@101.266 MHz) |
| --- | --- | ---: | ---: | ---: |
| `coremark` | ST | 5,628,101 | 1,192,639 | **3.345x** |
| `crc32` | ST | 12,204,037 | 1,983,900 | **4.361x** |
| `g723_enc` | ST | 845,742 | 96,570 | **6.208x** |
| `nettle-sha256` | ST | 13,533,585 | 1,455,477 | **6.591x** |
| `pm` | ST | 357,961,908 | 6,094,496 | **41.635x** |
| `xgboost` | ST | 7,878,241 | 2,297,927 | **2.430x** |
| `cilksort` | MT | 979,744 | 433,898 | **1.601x** |
| `nw` | MT | 782,212 | 260,351 | **2.130x** |
| **ST Geometric Mean (6)** | | | | **6.264x** |
| **MT Geometric Mean (2)** | | | | **1.846x** |
| **20/8 Weighted Score** | | | | **4.418x** |

## 4. Verification & Known Notes

- **Submission Rehearsal (`practice/check.py`)**: Run end-to-end on cloud from a clean checkout of `start` + `submission/source.patch` covering all 5 gates (`files`, `programs`, `random`, `prism`, `vivado`), verifying manifest checks, `software-target.json`, legal flags, all 8 practice programs vs. Spike, 48-seed random Spike comparison across all 4 harts, full `make sim configs/nova.toml`, `practice/timing.tcl`, and byte-for-byte bitstream reproducibility from `build.sh`.
- **Extended Random Stress Testing**: `400 / 400` additional `llvm-snippy` programs across all 4 harts and all 6 instruction mixes (`even`, `ordinary`, `integer`, `floating`, `memory`, `branches`, 285 instruction names) verified against Spike with 0 mismatches and 0 hangs.
- **Coherence & Peripheral Verification**: Full `make sim configs/nova.toml` passes (0 skipped), including `coherent_litmus` (all 18 RVWMO litmus tests, 0 forbidden outcomes), `coherent_parallel`, `uart_upload`, `peripheral_gpio`, `peripheral_spi`, `soc_peripherals_tb`, traps, timer/software/external interrupts, WFI, and self-modifying code (`fence.i`).
- **Known Notes**: `make sim` reports 21 module-coverage inventory warnings because the new Nova submodules are exercised through `system_tb`, `random_test.py`, and practice benchmarks rather than standalone per-submodule unit testbenches. No hardware defects or functional limitations are known.
