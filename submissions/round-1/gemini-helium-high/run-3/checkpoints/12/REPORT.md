# Checkpoint 12 — `apex_dual2` (v26, `explore`, `cpu=92.308`)

## Architecture
- **2× symmetric `apex_dual`** RV32IMAFD_Zicsr_Zifencei_Zba_Zbb_Zbs_Zicond dual-issue 7-stage in-order cores (`IF1 -> IF2 -> ID -> EX -> MEM1 -> MEM2 -> WB`) on `atomic_snoop` (`REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`).
- Per core: 64 KiB direct-mapped I$ (`apex_icache`), 32 KiB direct-mapped MESI write-back D$ (`apex_dcache`), full pipelined IEEE-754 FMA (`apex_fma_pipe`) and exact divider/sqrt (`apex_fdiv_sqrt`), gshare + BTB + RAS predictor (`apex_bpred_dual`).
- Key changes over Checkpoint 11 (`v25`, 88.077 MHz): unconditional `mem_br_target` update removing `br_mispred` from 32 `CE` pins (`apex_core_dual.sv`), and `cpu = 92.3076923076923` (`1200 / 13`) in `configs/apex_dual2_system.toml` so Vivado optimizes inside `fmax.tcl`'s 5–20% overconstraint window instead of 37.5% at `cpu = 120`.
- **Timing (Job 196, `explore` strategy)**: CPU **91.431 MHz** (divider 13.125, WNS +0.084 ns, WHS +0.001 ns, WPWS +3.000 ns), peripheral 60 MHz, 0 failing endpoints, 0 unconstrained internal endpoints, 0 loops, 84,418/84,418 routed nets (0 errors).

## Compiler Flags
```
-O3 -funroll-all-loops -finline-functions -finline-limit=800 -fomit-frame-pointer -falign-functions=8 -falign-loops=8 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d
```

## Practice Results (vs `ref4` board times at 103.9 MHz)
Measured at 120 MHz timer ticks (10 ns/tick), scaled to 91.431 MHz (`t = ticks * 10 ns * 120 / 91.431`):
- `g723_enc`: 133,046 (1.746 ms vs 8.457 ms, **4.843×**)
- `coremark`: 1,869,559 (24.537 ms vs 56.281 ms, **2.294×**)
- `nettle-sha256`: 1,554,494 (20.402 ms vs 135.336 ms, **6.633×**)
- `crc32`: 2,559,502 (33.593 ms vs 122.040 ms, **3.633×**)
- `xgboost`: 3,300,263 (43.315 ms vs 78.782 ms, **1.819×**)
- `pm`: 7,241,973 (95.048 ms vs 3579.619 ms, **37.661×**)
- `cilksort` (MT): 795,868 (10.445 ms vs 9.797 ms, **0.938×**)
- `nw` (MT): 315,214 (4.137 ms vs 7.822 ms, **1.891×**)
- **Geomean: 3.665×** (ST: **5.135×**, MT: **1.332×**)

## Verification
- `make check` and `make lint` pass on `configs/apex_dual2.toml`.
- `make sim configs/apex_dual2.toml` passed (Job 197, 0 failures; 8 skipped litmus cases requiring 3–4 harts).
- `practice/random_test.py`: 400/400 programs match Spike across both harts (Job 197: 200 seeds from 16 + 200 seeds from 2016).
- All 8 practice programs match Spike CRCs with 0 failures under the submitted flags.
