# Checkpoint 07 — `apex_dual2` (v16e)

## Architecture
- **2× symmetric `apex_dual`** RV32IMAFD_Zicsr_Zifencei_Zba_Zbb_Zbs_Zicond dual-issue 7-stage in-order cores (`IF1 -> IF2 -> ID -> EX -> MEM1 -> MEM2 -> WB`) on `atomic_snoop` (`REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`).
- Per core: 64 KiB direct-mapped I$ (`apex_icache`), 32 KiB direct-mapped MESI write-back D$ (`apex_dcache`, registered fabric outputs, speculative BRAM reads), full pipelined IEEE-754 FMA (`apex_fma_pipe`) and exact divider/sqrt (`apex_fdiv_sqrt`), gshare + BTB + RAS predictor (`apex_bpred_dual`).
- 256 KiB BRAM (`apex_ram`), UART, 2× GPIO, SPI, timer, IRQ controller, Prism boot service.
- **Utilization (XC7A200T)**: 70,451 LUTs (52.34%), 25,615 FFs (9.52%), 124 BRAM tiles (33.97%), 26 DSPs (3.51%).
- **Timing (Job 158, `default` strategy)**: CPU **73.846 MHz** (WNS +0.056 ns, WHS +0.002 ns, WPWS +3.000 ns), peripheral 60 MHz, 0 failing endpoints, 0 unrouted nets.

## Compiler Flags
```
-O3 -funroll-all-loops -finline-functions -finline-limit=800 -fomit-frame-pointer -falign-functions=8 -falign-loops=8 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d
```

## Practice Results (vs `ref4`, 103.9 MHz)
Measured at 120 MHz ticks, scaled to 73.846 MHz:
- `g723_enc`: 133,046 (3.913×)
- `coremark`: 1,869,559 (1.852×)
- `nettle-sha256`: 1,554,494 (5.360×)
- `crc32`: 2,559,502 (2.934×)
- `xgboost`: 3,300,263 (1.469×)
- `pm`: 7,101,086 (31.028×)
- `cilksort` (MT): 795,868 (0.758×)
- `nw` (MT): 315,214 (1.527×)
- **Geomean: 2.967×** (ST: **4.161×**, MT: **1.076×**)

## Verification
- `make check` and `make lint` pass on `configs/apex_dual2.toml`.
- `make sim configs/apex_dual2.toml` passed (Job 161, 0 failures; 8 skipped litmus cases requiring 3–4 harts).
- `practice/random_test.py`: 400/400 programs match Spike across both harts (Job 157: 200 seeds from 16; Job 162: 200 seeds from 1016).
- All 8 practice programs match Spike CRCs with 0 failures under the submitted flags.
