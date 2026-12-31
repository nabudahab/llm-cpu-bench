# Checkpoint 09 — `apex_dual2` (v16e, `extratiming`)

## Architecture
- **2× symmetric `apex_dual`** RV32IMAFD_Zicsr_Zifencei_Zba_Zbb_Zbs_Zicond dual-issue 7-stage in-order cores (`IF1 -> IF2 -> ID -> EX -> MEM1 -> MEM2 -> WB`) on `atomic_snoop` (`REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`).
- Per core: 64 KiB direct-mapped I$ (`apex_icache`), 32 KiB direct-mapped MESI write-back D$ (`apex_dcache`, registered fabric outputs, speculative BRAM reads), full pipelined IEEE-754 FMA (`apex_fma_pipe`) and exact divider/sqrt (`apex_fdiv_sqrt`), gshare + BTB + RAS predictor (`apex_bpred_dual`).
- 256 KiB BRAM (`apex_ram`), UART, 2× GPIO, SPI, timer, IRQ controller, Prism boot service.
- **Timing (Job 160, `extratiming` strategy)**: CPU **83.478 MHz** (WNS +0.039 ns, WHS +0.003 ns, WPWS +3.000 ns), peripheral 60 MHz, 0 failing endpoints, 0 unrouted nets.

## Compiler Flags
```
-O3 -funroll-all-loops -finline-functions -finline-limit=800 -fomit-frame-pointer -falign-functions=8 -falign-loops=8 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d
```

## Practice Results (vs `ref4`, 103.9 MHz)
Measured at 120 MHz ticks, scaled to 83.478 MHz:
- `g723_enc`: 133,046 (4.385×)
- `coremark`: 1,869,559 (2.076×)
- `nettle-sha256`: 1,554,494 (6.008×)
- `crc32`: 2,559,502 (3.288×)
- `xgboost`: 3,300,263 (1.647×)
- `pm`: 7,101,086 (34.774×)
- `cilksort` (MT): 795,868 (0.849×)
- `nw` (MT): 315,214 (1.711×)
- **Geomean: 3.354×** (ST: **4.703×**, MT: **1.215×**)

## Verification
- `make check` and `make lint` pass on `configs/apex_dual2.toml`.
- `make sim configs/apex_dual2.toml` passed (Job 161, 0 failures; 8 skipped litmus cases requiring 3–4 harts).
- `practice/random_test.py`: 400/400 programs match Spike across both harts (Job 157: 200 seeds from 16; Job 162: 200 seeds from 1016).
- All 8 practice programs match Spike CRCs with 0 failures under the submitted flags.
