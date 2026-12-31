# Vortex 4-Hart Heterogeneous Coherent RISC-V System — Checkpoint 01

## Architecture
- **ISA**: `rv32imafdc_zba_zbb_zbc_zbkb_zbs_zcb_zfa_zicond_zicsr_zifencei_zihintpause` (`ilp32d`).
- **Hart 0 (`vortex_o`)**: 2-wide out-of-order superscalar core (ROB=32, PRF=64 int/FP, IIQ=12, FIQ=6, LQ=4, SQ=4, 4 branch checkpoints), 32 KiB 2-way I$, 64 KiB 4-way D$, TAGE-lite + 128-entry 2-way BTB + 8-entry RAS predictor, 2 integer pipes (`IS->RR->EX->WB` with 0-bubble EX->EX bypass), pipelined 2-stage AGU, direct-priority port into the cluster shared FPU.
- **Harts 1–3 (`vortex_s`)**: 5-stage scalar workers (32 KiB 2-way I$, 32 KiB 2-way D$, GShare+BTB+RAS BPU, Radix-4 divider) sharing the cluster FPU (`vortex_shared_fpu`).
- **Coherent Memory**: 256 KiB 2-bank 256-bit BRAM (`vortex_ram`) behind a MESI directory-coherent fabric (`vortex_dir_fabric`), plus UART, `gpio_a`, `gpio_b`, SPI, timer, and interrupt controller on Prism's peripheral bridge.

## FPGA Implementation (XC7A200T-1, Vivado 2025.2)
- **Routed CPU Clock**: `63.492 MHz` (`15.750 ns` period; `WNS = +0.002 ns`, `WHS = +0.005 ns`, `WPWS = +3.000 ns`).
- **Route / Timing Checks**: `121,055 / 121,055` nets routed (`0` errors), `0` unconstrained internal endpoints, `0` loops, `0` no_clock.
- **Utilization**: `91,591` Slice LUTs (`68.05%`), `35,478` Registers (`13.18%`), `194` BRAM tiles (`53.15%`), `27` DSP48E1 (`3.65%`).

## Practice Results & Speedup vs Reference (4× Base @ 103.9 MHz)
Compiler flags: `-O3 -fomit-frame-pointer -funroll-loops -mbranch-cost=4 -mtune=sifive-p450`

| Program | Type | Ticks @ 142.86 MHz | Scaled @ 63.492 MHz | Reference | Speedup |
| --- | --- | ---: | ---: | ---: | ---: |
| `g723_enc` | ST | 158,629 | 356,915 | 845,742 | 2.370× |
| `nettle-sha256` | ST | 1,473,643 | 3,315,697 | 13,533,585 | 4.082× |
| `coremark` | ST | 1,794,710 | 4,038,098 | 5,628,101 | 1.394× |
| `crc32` | ST | 1,981,171 | 4,457,635 | 12,204,037 | 2.738× |
| `pm` | ST | 3,164,836 | 7,120,881 | 357,961,908 | 50.269× |
| `xgboost` | ST | 3,915,349 | 8,809,535 | 7,878,241 | 0.894× |
| `cilksort` | MT | 329,658 | 741,731 | 979,744 | 1.321× |
| `nw` | MT | 163,399 | 367,648 | 782,212 | 2.128× |

- **ST Geomean**: `3.441×` | **MT Geomean**: `1.676×` | **Weighted 28-Program Geomean**: **`2.802×`**.

## Verification
- `make check configs/vortex.toml` & `make check configs/vortex_system.toml`: PASS.
- `make lint configs/vortex.toml` & `-DSYNTHESIS` Verilator lint: PASS (0 warnings).
- `make sim configs/vortex.toml JOBS=4`: PASS (`0 skipped`, including `multihart_memory` and `multihart_atomics`).
- `practice/random_test.py`: `160 / 160` random programs matched Spike across all 4 harts.
- `practice/bench.py sim`: `8 / 8` practice programs matched Spike CRCs with 0 failures.
- 4-hart Check-4 app (UART, `gpio_a`, `gpio_b`, SPI, counters, timer/SW/ext IRQs, WFI, traps, SMC `fence.i`, atomics/coherence): `CHECK4 PASS`.
- Framework Python unit tests (`test_unit_benches.py`, `test_framework_genericity.py`): 22 / 22 OK.
