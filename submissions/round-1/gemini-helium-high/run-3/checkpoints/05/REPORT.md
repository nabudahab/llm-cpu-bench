# Checkpoint 05: apex_het4 v14

- SoC: `configs/apex_het4.toml` (1x `apex_dual` + 3x `apex_worker`, `apex_coherent` with `CLEAN_LINE_SOURCE="FROM_PEER"`, `REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`, 256 KiB `apex_ram`)
- System: `configs/apex_het4_system.toml` (`cpu` target 120 MHz, `peripheral` 60 MHz)
- Achieved CPU clock: **74.422 MHz** (`CLKOUT0_DIVIDE_F = 16.125`, WNS `+0.086 ns`, WHS `+0.006 ns`, WPWS `+3.000 ns`, 0 failing endpoints, 0 unrouted nets)
- Changes vs checkpoint 04:
  - `apex_dcache.sv`: registered fast-hit completion (`fast_hit_q`, `hit_rdata_q`) so `dc_resp_done` and `dc_resp_rdata` come straight from flip-flops.
  - `apex_core_dual.sv` & `apex_core.sv`: decoupled `fq` data writes from `any_redirect`; registered branch redirect (`mem_br_redir`/`mem_br_target`), branch target misalignment check, and branch predictor update (`mem_bp_upd_*`); added `(* max_fanout = 64 *)` on `ex_stall` in `apex_core_dual.sv`.
  - `apex_core_dual.sv`: pre-registered 3-bit GPR forwarding selects (`ex0_fwd1_sel`, `ex0_fwd2_sel`, `ex1_fwd1_sel`, `ex1_fwd2_sel`) at `ID -> EX` and during `ex_stall`.
  - `apex_fpu.sv`: reused registered `f0_fs*` before `fcvt_d_s`; native `fcmp_mag_s`/`fcmp_mag_d` for `FMIN`/`FMAX`/`FCMP`; split 54-bit right-shifter across `f1` (bits `2:0`) and `f2` (bits `5:3`).
  - `apex_fpu_lite.sv`: added `ST_FMA_PREP` to pre-register the 138-bit sticky OR reduction before `ST_FMA_ROUND` (including `ST_DIV_PACK`).
  - `apex_fdiv_sqrt.sv`: split `ST_PACK` into `ST_PACK` (subnormal right-shift) and `ST_PACK_RND` (round/pack).
  - `apex_muldiv.sv`: added `D_PREP` to register divider inputs before abs/CLZ/shift.
- Speedups vs `ref4` (Job 128 ticks scaled from 120 MHz to 74.422 MHz):
  - **Geomean: 2.728x** (ST: 3.882x, MT: 0.948x)

| Benchmark | `ref4` ticks | `v14` ticks @ 74.422 MHz | Speedup |
| --- | ---: | ---: | ---: |
| g723_enc (ST) | 845,742 | 229,113 | 3.691x |
| coremark (ST) | 5,628,101 | 3,325,692 | 1.692x |
| nettle-sha256 (ST) | 13,533,585 | 2,933,165 | 4.614x |
| crc32 (ST) | 12,204,037 | 4,390,123 | 2.780x |
| xgboost (ST) | 7,878,241 | 5,879,974 | 1.340x |
| pm (ST) | 357,961,908 | 11,236,505 | 31.857x |
| cilksort (MT) | 979,744 | 1,219,822 | 0.803x |
| nw (MT) | 782,212 | 699,658 | 1.118x |

## Verification
- Differential FPU test (`apex_fpu_lite` vs `apex_fpu`): 11,600/11,600 passed.
- `bench8` (Job 128): 8/8 exact Spike CRCs.
- `random_test.py --count 120 --seed 13` (Job 130): 120/120 match Spike across all 4 harts.
- `make sim configs/apex_het4.toml` (Job 128): PASS.
- Vivado post-route (Job 129): WNS +0.086 ns, WHS +0.006 ns, WPWS +3.000 ns, 0 unconstrained endpoints, 0 routing errors.
