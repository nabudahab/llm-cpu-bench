# Apex Het4 v5 (Checkpoint 02)

Heterogeneous 4-hart RV32IMAFD + Zba/Zbb/Zbs + Zicond SoC:
- `apex_fma_pipe.sv`: split Stage 2 into `s1a` (align right-shift) + `s2` (parallel `p+c`/`p-c`/`c-p`); split Stage 4 into `s4a` (normal round + subnormal right-shift) + `s4b` (subnormal round + pack).
- `apex_coherent/fabric.toml`: `REGISTERED_REQUEST = false`, `REGISTERED_RESPONSE = true`.
- Clocks: CPU **57.485 MHz** (`divider 20.875`, setup slack `+0.004 ns`, hold slack `+0.006 ns`), peripheral 60 MHz.
- Flags: `-O3 -funroll-all-loops -finline-functions -finline-limit=800 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d`.

## Practice Results vs ref4 (103.9 MHz)
- Overall geomean: **2.590x** (ST: **3.822x**, MT: **0.805x**)
- g723_enc: 3.548x | coremark: 1.813x | nettle-sha256: 4.271x | crc32: 2.597x | xgboost: 1.483x | pm: 29.459x | cilksort: 0.672x | nw: 0.965x.

## Verification
- `make check` and `make lint`: pass.
- `apex_fpu_lite` vs `apex_fpu` differential test: 11,600 / 11,600 pass.
- `make sim configs/apex_het4.toml`: pass (0 skipped).
- `random_test.py` (120 seeds across all 4 harts, seed 4): 120 / 120 match Spike.
- `bench.py sim`: 8 / 8 exact Spike CRCs.
