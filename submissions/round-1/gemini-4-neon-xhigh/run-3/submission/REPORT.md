# Vortex: Heterogeneous 4-Hart RV32 OoO/In-Order Coherent SoC on XC7A200T

## 1. Architecture & Design Rationale

Because 20 of the 28 scored programs (71.4%) are single-threaded on Hart 0 while 8 (28.6%) are multithreaded across all harts (including one power-of-two workload), maximizing geometric-mean speedup on the Artix-7 XC7A200T-1 (`134,600` LUTs, `365` BRAMs) favors an asymmetric **4-hart heterogeneous cluster** (`1` wide out-of-order Hart 0 + `3` compact in-order workers) over 4 uniform small cores or a congested 6–8 hart layout:

- **ISA Extensions (GCC 15.2.0 + Spike)**: `RV32IMAFDC_Zba_Zbb_Zbc_Zbkb_Zbs_Zcb_Zfa_Zicond_Zicsr_Zifencei_Zihintpause`. Native single- and double-precision IEEE-754 FPU (`F`+`D`+`Zfa`) accelerates FP workloads (`pm` ~66×) by ~30–65× over soft-float; `Zba`/`Zbb`/`Zbkb`/`Zbs`/`Zbc` accelerate bit manipulation, hashes (`nettle-sha256`), and CRC (`crc32` via `clmul`); `Zicond` eliminates unpredictable branches; `Zcb` improves code density.
- **Compiler Flags (`flags.txt`)**: `-O3 -fomit-frame-pointer -funroll-loops -mbranch-cost=4 -mtune=sifive-p450`. Tuning for `sifive-p450` with `-mbranch-cost=4` aggressively converts short branches to branchless `Zicond`/`Zbb` sequences while preserving `-mstrict-align` (required for aligned-only trap semantics; `-mtune=generic-ooo` was rejected because GCC 15 disables `-mstrict-align` and regresses `nettle-sha256` by 60%).
- **Hart 0 (`vortex_o`, 2-Wide Out-of-Order Superscalar)**:
  - *Frontend*: 32 KiB 2-way L1 I$ (epoch-invalidated 1-cycle `FENCE.I`), 2-wide TAGE-lite predictor (`512` base + `256` T1 + `256` T2, `18`-bit GHR), 128-entry 2-way BTB, 16-entry RAS, and a 4-entry Taken-Target Decoded-Block Cache (`tbuf`, invalidated on `FENCE.I`) that injects target bundles straight into IF2 on taken redirects.
  - *Execution*: 2-wide rename/dispatch, 32-entry 2-wide commit ROB, 4 speculative branch checkpoints (1-cycle mispredict recovery), 64-entry Int PRF (3W6R LVT `RAM64M`) & 64-entry FP PRF (2W4R LVT `RAM64M`), split 6+6 Int IQs, 8-entry FP IQ, dual 1-cycle ALUs with back-to-back wakeup/bypass, 2-cycle pipelined DSP multiplier, 2-cycle `CLMUL`, radix-4 integer divider, local 1-cycle `vortex_fpu_misc`, and a direct zero-arbitration channel into the cluster's pipelined `vortex_shared_fpu` (`CVT`, `FMA32`, `FMA64`, `DIVSQRT`).
  - *OoO LSU*: 8-entry LQ + 8-entry SQ, 2-stage AGU & store-data pipelines, AGU-time precomputed `sq_dw_match`/`sq_fwd_cover`/`lq_line_match` matrices, single-cycle store-to-load forwarding, direct AGU-to-D$ load bypass, 64 KiB 4-way True Dual-Port MESI L1 D$ (1-cycle load hits, 2-cycle L1 cadence), and strict ROB-head non-speculative execution for MMIO, `LR.W`, `SC.W`, and `AMO*.W`.
- **Harts 1–3 (`vortex_s`, Compact In-Order Workers)**:
  - 5-stage in-order cores implementing the exact same ISA, each with 32 KiB 2-way L1 I$ and 32 KiB 2-way True Dual-Port MESI L1 D$ with a 2-entry forwarding Store Buffer and 0-stall RAM store acknowledgment (`INSTANT_STORE_ACK`/`FAST_STORE_ACK`), cutting worker RAM stores from 4 cycles to 1 cycle. Sharing `vortex_shared_fpu` saves ~22,000 LUTs across Harts 1–3 while preserving full IEEE-754 F/D/Zfa throughput.
- **Coherent Memory & Peripherals**:
  - 2-bank 256-bit MESI directory fabric (`vortex_dir`, 2-way interleaved on 32 B cache lines) over **256 KiB** on-chip BRAM (`vortex_ram`, exceeding the 128 KiB requirement), preserving RVWMO coherence (`A` extension, snoop-synchronized `LR`/`SC`, `FENCE`, cross-hart `FENCE.I`).
  - Retains Prism's exact software contract, boot service, PlatformIO SDK flow, memory map, timer, interrupt controller, USB-UART, `gpio_a`, `gpio_b`, and `spi` on a `50 MHz` peripheral clock domain across `mmio_cdc`.

## 2. FPGA Implementation & Checkpoint Progression (XC7A200T-1, Vivado 2025.2)

- **Submitted Clock**: CPU **`93.023 MHz`** (`divider 10.750` from `111.111 MHz` synth target, `netdelay` strategy), Peripheral **`50.000 MHz`**.
- **Post-Route Timing & Routing**: `WNS = +0.111 ns` (`0 / 177,629` failing), `WHS = +0.004 ns` (`0 / 177,461` failing), `WPWS = +3.000 ns` (`0 / 49,815` failing), `0` unconstrained internal endpoints, `130,598 / 130,598` nets routed (`0` unrouted). No timing exceptions added inside the CPU or memory system (only Prism's standard CDC/reset-release constraints from `fmax.tcl`).
- **Utilization**: `96,723` Slice LUTs (`71.86%`), `45,136` FFs (`16.77%`), `194` RAMB36E1 (`53.15%`), `27` DSP48E1 (`3.65%`).

| Checkpoint | Key Milestone | CPU Fmax | LUTs | ST Geomean | MT Geomean | W28 Geomean |
| --- | --- | --- | --- | --- | --- | --- |
| `01` | Initial 4-hart `vortex_o` + 3× `vortex_s` | 63.492 MHz | 68.05% | 3.441× | 1.676× | 2.802× |
| `02` | Split IQ, pipelined PRF/FPU/D$ timing cuts | 74.074 MHz | 68.44% | 3.626× | 1.547× | 2.843× |
| `03` | Registered frontend/LSU/FMA64 stage cuts | 81.633 MHz | 68.27% | 3.925× | 1.589× | 3.032× |
| `04` | Registered `lsu_wb_r`/`fwd_r`/freelist return | 88.889 MHz | 67.07% | 4.234× | 1.707× | 3.266× |
| `05` | `LQ=SQ=FIQ=8`, `tbuf`, AGU bypass, worker 0-stall SB, FPU deadlock fix | 91.954 MHz | 71.25% | 4.692× | 1.920× | 3.635× |
| **`06` (Final)** | Unconditional I$ `rd_en`, pure-FF D$ snoop/SB guards, AGU-time `sq_fwd_cover`, raw-operand `fmisc`, sticky-barrel `fma32`/`divsqrt`, `netdelay` | **93.023 MHz** | **71.86%** | **4.722×** | **1.965×** | **3.676×** |

## 3. Measured Practice Results (Simulation Projected to 93.023 MHz)

| Program | Type | Reference (100 MHz ticks) | Vortex (143 MHz sim ticks) | Projected Speedup @ 93.023 MHz | Spike CRC Match |
| --- | --- | --- | --- | --- | --- |
| `g723_enc` | ST | 845,742 | 171,627 | 3.206× | `0b45eff3` (ok) |
| `nettle-sha256` | ST | 13,533,585 | 1,576,683 | 5.584× | `f2f33c80` (ok) |
| `coremark` | ST | 5,628,101 | 1,878,397 | 1.949× | `6076e6fe` (ok) |
| `crc32` | ST | 12,204,037 | 2,224,480 | 3.569× | `4fc6a62d` (ok) |
| `pm` | ST | 357,961,908 | 3,532,576 | 65.917× | `050be83c` (ok) |
| `xgboost` | ST | 7,878,241 | 3,791,955 | 1.352× | `135f0ee7` (ok) |
| `cilksort` | MT (4h) | 979,744 | 387,038 | 1.647× | `96a48994` (ok) |
| `nw` | MT (4h) | 782,212 | 217,041 | 2.344× | `e1f0e9cd` (ok) |

**Geomeans**: **ST = 4.722×**, **MT = 1.965×**, **Weighted 28-program (20 ST / 8 MT) = 3.676×**.

## 4. Verification Summary

- **Lint & Framework Checks**: `make check configs/vortex.toml`, `make check configs/vortex_system.toml`, `make lint configs/vortex.toml`, `-DSYNTHESIS` Verilator lint on `synthesis_top`, and framework Python unit tests (`test_framework_genericity.py`, `test_unit_benches.py`: 22/22 OK) all pass.
- **Prism Regression Suite**: Full `make sim configs/vortex.toml` passes with 0 skipped (including `directed_array`, `peripheral_gpio`, `peripheral_spi`, `coherent_parallel`, `coherent_litmus`, `soc_peripherals_tb`).
- **End-to-End Hardware/Device/Coherence Test (Check 4)**: Custom PlatformIO board application verified UART TX + TX_COMPLETE IRQ, `gpio_a` & `gpio_b`, SPI transfer + COMPLETE IRQ, counters (`mcycle`, `minstret`, `mtime`), timer IRQ, software IRQ on Hart 0 & worker wake, WFI (`MIE=0` resume & `MIE=1` wake), synchronous traps (`ECALL`, `EBREAK`, illegal, misaligned load/store, access faults) with FP state preservation, local & cross-hart self-modifying code (`FENCE.I`), and 4-hart AMOs, LR/SC locks, MP/SB fences, and concurrent multi-hart Shared-FPU + ECALL stress.
- **Random ISA & Long-Run Stress (Check 5)**: Verified with `practice/random_test.py` across all 4 harts, all instruction mixes, and all 286 ISA instructions against Spike (`250` seeds `--seed 10000`, `60` 2000-instruction seeds `--seed 20000`, plus `500` additional seeds `--seed 50000` and `100` additional 2000-instruction seeds `--seed 60000` — **100% match Spike, 0 hangs**).
- **Official Submission Rehearsal**: Full cloud `python3 practice/check.py` (all 5 steps: `files`, `programs`, `random`, `prism`, `vivado`, including clean rebuild from `start + source.patch` via `build.sh` producing a byte-identical bitstream configuration section matching `system.bit` and `routed.dcp`).

## 5. Known Limitations & Trade-Offs

- **4 Harts vs. More Harts**: A 6-hart configuration (`1 vortex_o + 5 lean vortex_s`) consumed 83% LUTs and routed near 76 MHz, reducing the 28-program geometric mean by >10% relative to 4 harts at 93.023 MHz.
- **Shared Worker FPU**: Harts 1–3 share a single pipelined `vortex_shared_fpu` (Hart 0 retains priority on the pipelined units while `DIVSQRT` arbitrates fairly without deadlock); FP-heavy multithreaded workloads serialize worker `FDIV`/`FSQRT` operations.
- **No Unaligned Memory Hardware**: Misaligned loads and stores raise standard RISC-V address-misaligned traps, matching GCC `-mstrict-align` codegen and Spike.
