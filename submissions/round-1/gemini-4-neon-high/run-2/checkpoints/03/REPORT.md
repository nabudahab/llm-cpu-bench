# Nova Heterogeneous RV32GCB+Zbc+Zbkb+Zcb+Zicond SoC — Checkpoint 03

## Architecture & Improvements over Checkpoint 02
- **4-hart heterogeneous SoC (`configs/nova.toml` + `configs/nova_system.toml`)**: `1x nova_ooo` (Hart 0) + `3x nova_lite` (Harts 1–3) on 64-bit `fast_snoop` coherent fabric with 256 KiB BRAM RAM, 32 KiB 2-way 64B-line L1D, and 16 KiB 2-way 64B-line L1I per tile.
- **Pipelined STLF & IQ Wakeup Decoupling (`nova_ooo_core.sv`)**:
  - Pre-aligned store-queue payloads (`sq[].wdata` stored shifted to the 64-bit beat on SQ write) to eliminate the read-time 64-bit left shifter.
  - Added a 1-cycle registered `stlf_m1` pipeline stage separating the 8-entry STLF CAM from the 64-bit right extract and `format_load_val`, cutting the 18-level STLF path in half with zero IPC regression.
  - Decoupled `lsu_iq[*].rs1_rdy`/`rs2_rdy` wakeup from `lsu_d0_fire`.
- **Routed with Vivado `netdelay` strategy**: **75.472 MHz** (+0.096 ns setup, +0.006 ns hold) — **+11.3% Fmax** over CP02.

## Measured Practice Results (at 75.472 MHz vs Reference 4x Base @ 103.9 MHz)
| Program | Type | Reference ticks | Nova CP03 ticks | Speedup |
| --- | --- | ---: | ---: | ---: |
| `coremark` | ST | 5,628,101 | 3,287,792 | 1.712x |
| `crc32` | ST | 12,204,037 | 4,820,064 | 2.532x |
| `g723_enc` | ST | 845,742 | 233,239 | 3.626x |
| `nettle-sha256` | ST | 13,533,585 | 3,972,069 | 3.407x |
| `pm` | ST | 357,961,908 | 10,807,369 | 33.122x |
| `xgboost` | ST | 7,878,241 | 6,523,285 | 1.208x |
| `cilksort` | MT | 979,744 | 993,874 | 0.986x |
| `nw` | MT | 782,212 | 477,381 | 1.639x |

- **ST geomean**: **3.590x** | **MT geomean**: **1.271x** | **8-program geomean**: **2.769x** | **Weighted 28-program estimate**: **2.669x** (+11.3% over CP02, +20.2% over CP01).

## Verification
- `make check`, `make lint`, `make sim configs/nova.toml`: PASS (0 skipped).
- `practice/random_test.py configs/nova.toml --count 64`: 64/64 match Spike across all 4 harts.
- `practice/bench.py sim` on all 8 practice programs with `flags.txt`: 8/8 match Spike with 0 failures.
- Vivado 2025.2 post-route (`netdelay`): 0 setup/hold/PW violations at 75.472 MHz.
