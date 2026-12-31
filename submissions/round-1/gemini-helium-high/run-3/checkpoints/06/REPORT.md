# Apex Het4 Checkpoint 06 (`v15`)

## Design
- Heterogeneous 4-hart RV32IMAFD + Zba/Zbb/Zbs + Zicond SoC (`configs/apex_het4.toml`, `configs/apex_het4_system.toml`):
  - Hart 0 (`apex_dual`): dual-issue superscalar core, 32 KiB I$, 32 KiB MESI D$, pipelined unified S+D FMA and FDIV/FSQRT.
  - Harts 1–3 (`apex_worker`): scalar cores, iterative 0-DSP `apex_fpu_lite`, 16 KiB I$, 16 KiB MESI D$.
  - Fabric: `atomic_snoop_bus` (`CLEAN_LINE_SOURCE="FROM_PEER"`, `REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`), 256 KiB BRAM.
- Changes in `v15` over `v14`:
  - `apex_fma_pipe.sv`: added `s1p` register stage between `s1` and `s1a` to decouple exponent subtraction/comparison from the 163-bit alignment barrel shifter.
  - `apex_core.sv`: added pre-registered 2-bit GPR forwarding selects (`ex_fwd1_sel`, `ex_fwd2_sel`).
  - `apex_fpu.sv`: moved right-shifter stages `sh6[4:3]` from `f2` to `f1`; bypassed `f0` for double-precision FMA when `!in_fma_valid_r`.
- Flags: `-O3 -funroll-all-loops -finline-functions -finline-limit=800 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d`

## Timing & Route (Vivado 2025.2, Job 132)
- CPU Fmax: **76.803 MHz** (`CLKOUT0_DIVIDE_F = 15.625`, `clock_raw_0` period `13.021 ns`)
- WNS: `+0.084 ns` (0 failing), WHS: `+0.044 ns` (0 failing), WPWS: `+3.000 ns` (0 failing)
- Route errors / unrouted nets: `0` (`113,226 / 113,226` routed)

## Practice Results (vs `ref4` @ 103.9 MHz)
- Geomean: **2.796x** | ST: **3.969x** | MT: **0.978x**

| Program | Ticks @ 120 MHz | Scaled @ 76.803 MHz | Speedup vs `ref4` |
| --- | ---: | ---: | ---: |
| `g723_enc` | 142,092 | 222,011 | 3.809x |
| `coremark` | 2,062,539 | 3,222,605 | 1.746x |
| `nettle-sha256` | 1,819,100 | 2,842,245 | 4.762x |
| `crc32` | 2,722,681 | 4,254,041 | 2.869x |
| `xgboost` | 3,646,662 | 5,697,709 | 1.383x |
| `pm` | 7,370,011 | 11,515,239 | 31.086x |
| `cilksort` (MT) | 756,513 | 1,182,010 | 0.829x |
| `nw` (MT) | 433,916 | 677,970 | 1.154x |

## Verification
- Job 131: `random_test.py --count 120 --seed 15` — **120/120 passed** across all 4 harts.
- Job 133: `make sim configs/apex_het4.toml` — **PASS**.
- Job 134: `bench.py sim` — **8/8 exact Spike CRCs**.
- Differential FPU test (`apex_fpu` vs `apex_fpu_lite`): **11,600/11,600 passed**.
