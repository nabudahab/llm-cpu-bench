# Nova Heterogeneous RV32GCB+Zbc+Zbkb+Zcb+Zicond SoC — Checkpoint 02

## Architecture & Improvements over Checkpoint 01
- **4-hart heterogeneous SoC (`configs/nova.toml` + `configs/nova_system.toml`)**: `1x nova_ooo` (Hart 0) + `3x nova_lite` (Harts 1–3) on 64-bit `fast_snoop` coherent fabric with 256 KiB BRAM RAM.
- **32 KiB 2-way L1D with 64-byte coherent lines (`DIDX_W=8, DWAYS=2, DLINE_BYTES=64`)**: Doubles L1D capacity using spare BRAM36 tiles at zero extra `valid_mem` LUT cost, cutting `xgboost` ticks by 25% and improving `nw` and `cilksort`.
- **16 KiB 2-way L1I with 64-byte lines (`IIDX_W=7, IWAYS=2, ILINE_BYTES=64`)**: Halves I-cache set metadata LUTs across all 4 tiles while preserving 16 KiB capacity.
- **Post-route timing & area optimizations**:
  - `nova_ooo_core.sv`: non-stalling LSU pipeline (`lsu_iq -> lsu_rf -> lsu_ag -> lsu_d0`), parallel `cov_vec` STLF check, registered serial WB state (`SER_WB`), `br_mispred`/`br_resolve_ok` decoupled from `full_flush`, pure-FF PRF write enables, compact ROB/IQ storage, and flattened 2-wide dispatch.
  - `nova_lite_core.sv`: moved `nova_decompress` + `nova_decode` into IF (registering `id_uop` into IF/ID with `wb_csr_flush` on CSR writes), removing decode delay from `stall_id -> lbuf`.
- **Routed CPU clock**: **67.797 MHz** (+0.090 ns setup, +0.008 ns hold); Slice LUTs reduced from 82.21% to **78.63%** (105,837 / 134,600).

## Measured Practice Results (at 67.797 MHz vs Reference 4x Base @ 103.9 MHz)
| Program | Type | Reference ticks | Nova CP02 ticks | Speedup |
| --- | --- | ---: | ---: | ---: |
| `coremark` | ST | 5,628,101 | 3,659,893 | 1.538x |
| `crc32` | ST | 12,204,037 | 5,365,722 | 2.274x |
| `g723_enc` | ST | 845,742 | 259,643 | 3.257x |
| `nettle-sha256` | ST | 13,533,585 | 4,421,730 | 3.061x |
| `pm` | ST | 357,961,908 | 12,030,824 | 29.754x |
| `xgboost` | ST | 7,878,241 | 7,263,583 | 1.085x |
| `cilksort` | MT | 979,744 | 1,106,386 | 0.886x |
| `nw` | MT | 782,212 | 531,423 | 1.472x |

- **ST geomean**: **3.225x** | **MT geomean**: **1.142x** | **8-program geomean**: **2.488x** | **Weighted 28-program estimate**: **2.397x** (+8.0% over CP01).

## Verification
- `make check`, `make lint`, `make sim configs/nova.toml`: PASS (0 skipped).
- `practice/random_test.py configs/nova.toml --count 64`: 64/64 match Spike across all 4 harts.
- `practice/bench.py sim` on all 8 practice programs with `flags.txt`: 8/8 match Spike with 0 failures.
- Vivado 2025.2 post-route: 105,837/134,600 Slice LUTs (78.63%), 47,803 FFs (17.76%), 157 BRAM tiles (43.01%), 52 DSPs, 0 setup/hold/PW violations at 67.797 MHz.
