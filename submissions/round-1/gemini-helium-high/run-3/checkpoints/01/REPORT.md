# Apex Het4 v4 (Checkpoint 01)

Heterogeneous 4-hart RV32IMAFD + Zba/Zbb/Zbs + Zicond SoC:
- Hart 0 (`apex_dual`): dual-issue 64-bit fetch, unified S+D pipelined FMA + iterative FDIV/FSQRT (single-precision early-stop), 64 KiB I$, 32 KiB MESI D$, 2048 BHT / 1024 BTB / 16 RAS.
- Harts 1-3 (`apex_worker`): scalar `apex_core` with iterative `apex_fpu_lite` (0 DSPs), 16 KiB I$, 16 KiB MESI D$.
- Fabric: `apex_coherent` (`atomic_snoop_bus`, `CLEAN_LINE_SOURCE="FROM_PEER"`, `REGISTERED_REQUEST=true`, `REGISTERED_RESPONSE=true`), 256 KiB `apex_ram`.
- Clocks: CPU **45.498 MHz** (`divider 26.375`, setup slack `+0.076 ns`, hold slack `+0.007 ns`), peripheral 60 MHz.
- Flags: `-O3 -funroll-all-loops -finline-functions -finline-limit=800 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d`.

## Practice Results vs ref4 (103.9 MHz)
- Overall geomean: **2.020x** (ST: **3.093x**, MT: **0.563x**)
- g723_enc: 2.781x | coremark: 1.431x | nettle-sha256: 3.378x | crc32: 2.055x | xgboost: 1.169x | pm: 27.096x | cilksort: 0.476x | nw: 0.665x.

## Verification
- `make check` and `make lint`: pass.
- `apex_fpu_lite` vs `apex_fpu` differential test: 11,600 / 11,600 pass.
- `make sim configs/apex_het4.toml`: pass (0 skipped).
- `random_test.py` (120 seeds across all 4 harts): 120 / 120 match Spike.
- `bench.py sim`: 8 / 8 exact Spike CRCs.
