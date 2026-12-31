# Apex Het4 v7 (Checkpoint 03)

Heterogeneous 4-hart RV32IMAFD + Zba/Zbb/Zbs + Zicond SoC:
- `apex_csr.sv`: delayed `minstret` increment by 1 cycle via registered `retire_count_q` (exact CSR reads via `minstret_eff`).
- `apex_core_dual.sv` & `apex_core.sv`: decoupled `IF1` (`u_bpred`/`u_icache`) from stalls and redirects using 1-cycle `ic_drop_q` drain (plus 4-entry `fq` in `apex_core.sv`).
- Clocks: CPU **59.624 MHz** (`divider 20.125`, setup slack `+0.039 ns`, hold slack `+0.003 ns`), peripheral 60 MHz.
- Flags: `-O3 -funroll-all-loops -finline-functions -finline-limit=800 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d`.

## Practice Results vs ref4 (103.9 MHz)
- Overall geomean: **2.623x** (ST: **3.846x**, MT: **0.832x**)
- g723_enc: 3.539x | coremark: 1.771x | nettle-sha256: 4.420x | crc32: 2.672x | xgboost: 1.447x | pm: 30.210x | cilksort: 0.698x | nw: 0.993x.

## Verification
- `make check` and `make lint`: pass.
- `make sim configs/apex_het4.toml`: pass (0 skipped).
- `random_test.py` (120 seeds across all 4 harts, seed 6): 120 / 120 match Spike.
- `bench.py sim`: 8 / 8 exact Spike CRCs.
