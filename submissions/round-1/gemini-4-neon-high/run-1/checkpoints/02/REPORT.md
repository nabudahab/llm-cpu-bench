# Vortex Checkpoint 02

4-hart 2-wide superscalar RV32IMAFDB_Zicsr_Zifencei_Zbc_Zicond SoC (`configs/vortex.toml`, `configs/vortex_system.toml`) with 32 KiB 2-way BRAM I$, 64 KiB 2-way BRAM coherent MESI D$, 128 KiB RAM, banked even/odd `lut_ram` 8-entry Fetch Queue, registered snoop receiver, registered FPU U0/U1/2-stage rounder/carry-select 164-bit FMA, and 1-cycle CSA integer multiplier.

- **Routed Fmax (default strategy)**: 75.472 MHz (+37.7% vs Checkpoint 01's 54.795 MHz; setup slack +0.076 ns, hold slack +0.005 ns).
- **Utilization**: 80,596 Slice LUTs (59.9%), 27,953 FFs (10.4%), 154 RAMB36 (42.2%), 52 DSP48E1 (7.0%).
- **Verified**: `make sim configs/vortex.toml` (PASS, 0 skipped), `random_test.py --count 64` (64/64 match Spike), `bench.py sim` (8/8 match Spike).
- **Projected practice geomean vs Reference**: +16.6% faster than Checkpoint 01 across all 8 practice benchmarks.
