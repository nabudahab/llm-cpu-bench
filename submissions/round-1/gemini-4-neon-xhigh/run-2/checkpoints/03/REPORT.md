# Checkpoint 03 — Phoenix Spark-2W 4-Hart (`v18`, 86.957 MHz)

- **Architecture**: 4-hart dual-issue in-order superscalar RV32IMAFDCB + Zicsr + Zifencei + Zicond + Zcb + Zfa (`configs/phoenix.toml`). Hart 0 has local pipelined FPU/DIV; harts 1–3 share a pooled FPU/DIV (`phoenix_fpu_pool`) over `dir_mesh_bus` with 256-bit wide RAM (`bram_wide`, 256 KiB). Each hart has 64 KiB 2-way I$ + 64 KiB 2-way MESI D$ (`SB_DEPTH=1`) and a 3-table TAGE + BTB + RAS branch predictor.
- **Routed Implementation (`netdelay`)**: **86.957 MHz** (divider 11.500, setup slack `+0.020 ns`, hold slack `+0.007 ns`, pulse width `+4.500 ns`, SPI `board_spi_0 -> board_clk` `+2.582 ns`, 0 unconstrained paths, 0 unrouted nets). Utilization: `86,405` Slice LUTs (`64.19%`), `38,396` FFs (`14.26%`), `220` RAMB36 (`60.27%`), `34` DSP48E1 (`4.59%`).
- **Practice Results (scaled to 86.957 MHz vs Reference)**:
  - ST GM: `4.217×`, MT GM: `2.150×`, GM8: `3.564×`, **Estimated GM28: `3.479×`** (up `+37.6%` from Checkpoint 02's `2.529×`).
- **Verification**: `make sim configs/phoenix.toml` 100% pass (`0 skipped`), `144/144` `random_test.py` seeds match Spike across all 4 harts and 6 mixes, `8/8` practice programs match Spike CRCs.
