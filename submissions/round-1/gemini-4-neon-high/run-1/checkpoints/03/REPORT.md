# Vortex v3.8 (Checkpoint 03)

Four-hart 2-wide in-order superscalar RV32IMAFDB_Zicsr_Zifencei_Zbc_Zicond SoC on Xilinx XC7A200T (`xc7a200tsbg484-1`).

- **Clock**: **82.474 MHz** CPU (`+0.062 ns` setup slack, `+0.003 ns` hold slack, `+3.000 ns` pulse-width slack, 0 failing endpoints, 0 unconstrained paths; Vivado `default explore`).
- **Utilization**: 81,276 LUTs (60.4%), 28,546 FFs (10.6%), 162 BRAM36 (44.4%), 52 DSP48E1 (7.0%).
- **Key improvements over Checkpoint 02 (75.472 MHz)**:
  - Pre-computed E1 integer bypass selectors, removing 5-bit `rd==rs` comparators from E1->ALU.
  - Bit-reversal single right-shifter in `vortex_alu` and 1-LUT CSA in `vortex_mul`.
  - Split FPU `S3` (2-way 54-bit carry-select) -> `S3b` (registered `lzc164`) -> `S4`.
  - Registered `retired_count_r` for `minstret`, `lut_ram` RAS in `vortex_bpred`, and `fq_ridx` shadow in `vortex_core`.
  - Added `-mmovcc -mbranch-cost=4` in `flags.txt` (+2.3% geomean).
- **Verification**: `make sim configs/vortex.toml` PASS (0 skipped), `random_test.py` 64/64 PASS across all 4 harts, `bench.py sim` 8/8 exact CRC match vs Spike.
