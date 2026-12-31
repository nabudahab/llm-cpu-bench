# Vortex v4.0 (Checkpoint 05)

Four-hart 2-wide in-order superscalar RV32IMAFDB_Zicsr_Zifencei_Zbc_Zicond SoC on Xilinx XC7A200T (`xc7a200tsbg484-1`).

- **Clock**: **94.118 MHz** CPU (`+0.063 ns` setup slack, `+0.018 ns` hold slack, `+3.000 ns` pulse-width slack, 0 failing endpoints, 0 unconstrained paths; Vivado `explore`).
- **Utilization**: 86,063 LUTs (63.9%), 29,475 FFs (11.0%), 162 BRAM36 (44.4%), 52 DSP48E1 (7.0%).
- **Key improvements over Checkpoint 04 (88.889 MHz)**:
  - Moved branch mispredict and misaligned-target checks from E1 to pure E2 FFs with shallow 1-LUT E1 `br_taken`.
  - Separated `can_pop_cnt` (`_run`) from final 1-LUT `e1_stall` 2:1 mux on `d0_iss_r`/`d1_iss_r`/`fq_*`, with `(* max_fanout = 64 *)` on `e1_stall`/`e2_stall`.
  - Folded MESI permission bits into the `vortex_dcache` tag-compare `CARRY4`.
  - Pre-folded single-precision sticky tail bits and all-ones increment flags in `vortex_fpu` `RND1`.
  - Removed `valid_in` from `vortex_mul` Stage-1 data register enables.
- **Verification**: `make sim configs/vortex.toml` PASS (0 skipped), `random_test.py` 200/200 PASS across all 4 harts, standalone FPU 31,792/31,792 PASS, PlatformIO board-contract selftest PASS, `bench.py sim` 8/8 exact CRC match vs Spike.
