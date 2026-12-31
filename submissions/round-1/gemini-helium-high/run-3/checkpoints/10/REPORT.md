# Checkpoint 10 — `apex_dual2` (v20, `explore`)

## Architecture
- **2× symmetric `apex_dual`** RV32IMAFD_Zicsr_Zifencei_Zba_Zbb_Zbs_Zicond dual-issue 7-stage in-order cores (`IF1 -> IF2 -> ID -> EX -> MEM1 -> MEM2 -> WB`) on `atomic_snoop` (`REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`).
- Per core: 64 KiB direct-mapped I$ (`apex_icache`), 32 KiB direct-mapped MESI write-back D$ (`apex_dcache`, registered fabric outputs, speculative BRAM reads), full pipelined IEEE-754 FMA (`apex_fma_pipe`, zero-cycle `sig_p1` Stage 4a) and exact divider/sqrt (`apex_fdiv_sqrt`), gshare + BTB + RAS predictor (`apex_bpred_dual`).
- Key timing improvements over Checkpoint 09 (`v16e`, 83.478 MHz): speculative FQ writes (`v17`), `apex_fpu` `f2->f3` register stage (`v17`), Stage 4a `sig_p1` pre-compute (`v18`), pre-registered `irq_fire_ok` and 5:1 `sel_fwd_gpr` (`v19`), split 32+32 `minstret` with registered carry bit (`v20`), duplicated `fq_head_fp` reading FPR indices directly from `fq` (`v20`), rebalanced `f1`/`f2` 54-bit right-shifter (`v20`).
- **Timing (Job 174, `explore` strategy)**: CPU **87.276 MHz** (WNS +0.080 ns, WHS +0.050 ns, WPWS +3.000 ns), peripheral 60 MHz, 0 failing endpoints, 85,384/85,384 routed nets (0 errors).

## Compiler Flags
```
-O3 -funroll-all-loops -finline-functions -finline-limit=800 -fomit-frame-pointer -falign-functions=8 -falign-loops=8 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d
```

## Practice Results (vs `ref4` board times at 103.9 MHz)
Measured at 120 MHz timer ticks (10 ns/tick), scaled to 87.276 MHz (`t = ticks * 10 ns * 120 / 87.276`):
- `g723_enc`: 133,046 (1.829 ms vs 8.457 ms, **4.623×**)
- `coremark`: 1,869,559 (25.706 ms vs 56.281 ms, **2.189×**)
- `nettle-sha256`: 1,554,494 (21.374 ms vs 135.336 ms, **6.332×**)
- `crc32`: 2,559,502 (35.192 ms vs 122.040 ms, **3.468×**)
- `xgboost`: 3,300,263 (45.377 ms vs 78.782 ms, **1.736×**)
- `pm`: 7,241,973 (99.574 ms vs 3579.619 ms, **35.949×**)
- `cilksort` (MT): 795,868 (10.943 ms vs 9.797 ms, **0.895×**)
- `nw` (MT): 315,214 (4.334 ms vs 7.822 ms, **1.805×**)
- **Geomean: 3.498×** (ST: **4.902×**, MT: **1.271×**)

## Verification
- `make check` and `make lint` pass on `configs/apex_dual2.toml`.
- Differential FPU test (`apex_fpu` vs `apex_fpu_lite`): 11,600/11,600 passed on `v20`.
- `make sim`, `bench8` (8/8 exact Spike CRCs, identical ticks), and `random_test` (400/400 across both harts) passed on `v19` (Job 168/170) and `v21` (Job 177).
