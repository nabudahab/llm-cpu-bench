# Phoenix SoC — Checkpoint 02 (`v10b`)

## Architecture
- **Heterogeneous 8-hart RV32IMAFDCB_Zicsr_Zifencei_Zicond_Zcb_Zfa SoC** on XC7A200T (`xc7a200tsbg484-1`, Nexys Video).
- **Hart 0 (`tile_ooo`)**: 2-wide out-of-order superscalar (`Phoenix-OoO`, 32-entry ROB, 64 Int/FP PRFs, 3-table TAGE, 64 KiB 2-way I$/D$ with `SB_DEPTH=1`, 4-entry SQ with store-to-load forwarding).
- **Harts 1–7 (`tile_worker`)**: 7× 1-wide in-order `Spark-1W` workers (16 KiB 1-way I$/D$) sharing 1 pipelined FPU+DIV pool (`u_fpu_pool0` with Hart 0 priority).
- **Timing Improvements over Checkpoint 01 (`v6`)**:
  - Split `u_fma` into 8 pipelined stages (1.00 FMA/cycle), `u_cvt` into 3 stages, and `u_divsqrt` into 6 FSM states; replaced `dir_mesh_bus` daisy-chain arbiter with 2-level 4-way tree.
  - Registered `cm0_trap_r`, pre-registered `ser_atom_ready_r`, registered `retire_inc_r`, replaced `sfpu_free_cnt` scan with FF counter, decoupled wakeup tags and `ex_lsu_live` from `br_mispredict`/`all_ooo_empty`, and separated `dcache` `meta_a_addr` into a pure-FF state mux.
  - Reduced post-route Slice LUTs by 5,531 (`123,303 -> 117,772`).

## Implementation & Timing Results (`checkpoints/02`)
- **Routed CPU Fmax**: **53.333 MHz** (`18.750 ns`, `WNS = +0.095 ns`, `WHS = +0.013 ns`, `WPWS = +3.000 ns`).
- **Routing & Checks**: `156,889 / 156,889` nets routed (`0` errors, `0` loops, `0` unconstrained internal endpoints, `0` DRC errors).
- **Utilization**: `117,772` Slice LUTs (`87.50%`), `44,803` FFs (`16.64%`), `186.5` BRAMs (`51.10%`), `41` DSP48E1s (`5.54%`).

## Practice Results (Measured RTL Simulation Scaled to 53.333 MHz)
Flags: `-O3 -funroll-loops -mbranch-cost=6 -fomit-frame-pointer -falign-loops=8 -falign-functions=8`

| Program | Group | Sim Ticks (@166 MHz) | Scaled Ticks (@53.333 MHz) | Ref Ticks | Speedup |
| --- | --- | ---: | ---: | ---: | ---: |
| `coremark` | ST | 1,224,288 | 3,810,602 | 5,628,101 | 1.48× |
| `crc32` | ST | 1,693,131 | 5,269,878 | 12,204,037 | 2.32× |
| `g723_enc` | ST | 99,794 | 310,609 | 845,742 | 2.72× |
| `nettle-sha256` | ST | 1,142,058 | 3,554,661 | 13,533,585 | 3.81× |
| `pm` | ST | 4,992,827 | 15,540,204 | 357,961,908 | 23.03× |
| `xgboost` | ST | 2,031,922 | 6,324,369 | 7,878,241 | 1.25× |
| `cilksort` | MT | 228,697 | 711,819 | 979,744 | 1.38× |
| `nw` | MT | 167,596 | 521,644 | 782,212 | 1.50× |

- **ST Geomean**: `3.17×` | **MT Geomean**: `1.44×` | **8-Program Geomean**: **`2.60×`** (28-Program Weighted: **`2.53×`**)

## Verification
- `make check configs/phoenix.toml`, `make lint configs/phoenix.toml`: PASS
- `make sim configs/phoenix.toml`: PASS (`0` skipped)
- `practice/random_test.py configs/phoenix.toml --count 96`: 96/96 match Spike across all 8 harts and 6 mixes
- `practice/bench.py sim --soc configs/phoenix.toml`: 8/8 exact Spike CRC match
- `practice/timing.tcl` on `routed.dcp`: PASS (0 setup/hold/PW violations, 0 unrouted nets)
