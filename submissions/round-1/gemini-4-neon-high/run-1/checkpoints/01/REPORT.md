# Vortex Checkpoint 01

4-hart 2-wide superscalar RV32IMAFDB_Zicsr_Zifencei_Zbc_Zicond SoC (`configs/vortex.toml`, `configs/vortex_system.toml`) with 32 KiB 2-way BRAM I$, 64 KiB 2-way BRAM coherent MESI D$, 256 KiB RAM, and full IEEE-754 single/double FPU.

- **Routed Fmax (default strategy)**: 54.795 MHz (setup slack +0.078 ns, hold slack +0.035 ns, 0 timing/check_timing violations).
- **Verified**: `make sim configs/vortex.toml` (PASS, 0 skipped), `random_test.py --count 64` (64/64 match Spike), `bench.py sim` (8/8 match Spike).
- **Projected practice geomean vs Reference**: ~4.45x (baseline before Checkpoint 02 timing closure).
