# Checkpoint 04: apex_het4 v8

- SoC: `configs/apex_het4.toml` (1x `apex_dual` + 3x `apex_worker`, `apex_coherent` with `CLEAN_LINE_SOURCE="FROM_PEER"`, `REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`, 256 KiB `apex_ram`)
- System: `configs/apex_het4_system.toml` (`cpu` target 150 MHz, `peripheral` 60 MHz)
- Achieved CPU clock: **61.143 MHz** (`CLKOUT0_DIVIDE_F = 19.625`, WNS `+0.053 ns`, WHS `+0.042 ns`, WPWS `+3.000 ns`, 0 failing endpoints, 0 unrouted nets)
- Changes vs checkpoint 03:
  - `apex_dcache.sv`: split `fast_write_hit_resp` (max_fanout 16) from BRAM `portb_we` and added `resp_done_int` (max_fanout 16).
  - `apex_fpu_lite.sv`: added `ST_TRIV` so `issue_valid` does not drive CE on 64-bit `fast_fpu_res_reg` / `fast_gpr_res_reg`.
  - `apex_core_dual.sv` & `apex_core.sv`: registered `mem_dc_fault` into `mem_exc`/`mem0_exc`/`mem1_exc` on a stalled cycle.
- Speedups vs `ref4` (Job 102 ticks scaled from 120 MHz to 61.143 MHz):
  - **Geomean: 2.690x** (ST: 3.944x, MT: 0.854x)

| Benchmark | `ref4` ticks | `v8` ticks @ 61.143 MHz | Speedup |
| --- | ---: | ---: | ---: |
| g723_enc (ST) | 845,742 | 233,019 | 3.629x |
| coremark (ST) | 5,628,101 | 3,099,310 | 1.816x |
| nettle-sha256 (ST) | 13,533,585 | 2,985,938 | 4.532x |
| crc32 (ST) | 12,204,037 | 4,453,577 | 2.740x |
| xgboost (ST) | 7,878,241 | 5,308,790 | 1.484x |
| pm (ST) | 357,961,908 | 11,554,679 | 30.980x |
| cilksort (MT) | 979,744 | 1,368,586 | 0.716x |
| nw (MT) | 782,212 | 768,512 | 1.018x |

## Verification
- Differential FPU test (`apex_fpu_lite` vs `apex_fpu`): 11,600/11,600 passed.
- `bench8` (Job 102): 8/8 exact Spike CRCs.
- `random_test.py --count 120 --seed 7` (Job 99): 120/120 match Spike across all 4 harts.
- `make sim configs/apex_het4.toml` (Job 101): PASS.
- Vivado post-route (Job 100): WNS +0.053 ns, WHS +0.042 ns, WPWS +3.000 ns, 0 unconstrained endpoints, 0 routing errors.
