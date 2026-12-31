# Checkpoint 11 — `apex_dual2` (v25, `extratiming`)

## Architecture
- **2× symmetric `apex_dual`** RV32IMAFD_Zicsr_Zifencei_Zba_Zbb_Zbs_Zicond dual-issue 7-stage in-order cores (`IF1 -> IF2 -> ID -> EX -> MEM1 -> MEM2 -> WB`) on `atomic_snoop` (`REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`).
- Per core: 64 KiB direct-mapped I$ (`apex_icache`), 32 KiB direct-mapped MESI write-back D$ (`apex_dcache`), full pipelined IEEE-754 FMA (`apex_fma_pipe`) and exact divider/sqrt (`apex_fdiv_sqrt`), gshare + BTB + RAS predictor (`apex_bpred_dual`).
- Key timing improvements over Checkpoint 10 (`v20`, 87.276 MHz): pre-computed normal-path `fcvt.s.d` rounding in `apex_fpu` (`v21`), unconditional `f0` operand capture (`v22`), 7-bit opcode `!id0_needs_fp` FPR-port select replacing `can_dual` (`v23`), registered `soft_irq_q`/`timer_irq_q`/`external_irq_q` and `irq_local_pending_q` in `apex_csr` (`v24`), unified 64→32 funnel right-shifter in `apex_alu` (`v24`) with `lt_u = a < b` decoupled from `SH*ADD` (`v25`), and `max_fanout = 24` on `wb0_rd_val`/`wb1_rd_val` (`v25`).
- **Timing (Job 194, `extratiming` strategy)**: CPU **88.077 MHz** (WNS +0.028 ns, WHS +0.007 ns, WPWS +3.000 ns), peripheral 60 MHz, 0 failing endpoints, 84,929/84,929 routed nets (0 errors).
- **Utilization (XC7A200T)**: 71,596 LUTs (53.19%), 26,672 FFs (9.91%), 124 BRAM tiles (33.97%), 26 DSPs (3.51%).

## Compiler Flags
```
-O3 -funroll-all-loops -finline-functions -finline-limit=800 -fomit-frame-pointer -falign-functions=8 -falign-loops=8 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d
```

## Practice Results (vs `ref4` board times at 103.9 MHz)
Measured at 120 MHz timer ticks (10 ns/tick), scaled to 88.077 MHz (`t = ticks * 10 ns * 120 / 88.077`):
- `g723_enc`: 133,046 (1.813 ms vs 8.457 ms, **4.666×**)
- `coremark`: 1,869,559 (25.472 ms vs 56.281 ms, **2.210×**)
- `nettle-sha256`: 1,554,494 (21.179 ms vs 135.336 ms, **6.390×**)
- `crc32`: 2,559,502 (34.872 ms vs 122.040 ms, **3.500×**)
- `xgboost`: 3,300,263 (44.964 ms vs 78.782 ms, **1.752×**)
- `pm`: 7,241,973 (98.668 ms vs 3579.619 ms, **36.279×**)
- `cilksort` (MT): 795,868 (10.843 ms vs 9.797 ms, **0.904×**)
- `nw` (MT): 315,214 (4.295 ms vs 7.822 ms, **1.821×**)
- **Geomean: 3.530×** (ST: **4.947×**, MT: **1.283×**)

## Verification
- `make check` and `make lint` pass on `configs/apex_dual2.toml`.
- Differential ALU test (`apex_alu` unified funnel shifter vs original): 78,884/78,884 passed.
- `make sim`, `bench8` (8/8 exact Spike CRCs, identical ticks), and `random_test` (400/400 across both harts) passed on `v26` (Job 197), which shares `v25`'s RTL plus unconditional `mem_br_target` update.
