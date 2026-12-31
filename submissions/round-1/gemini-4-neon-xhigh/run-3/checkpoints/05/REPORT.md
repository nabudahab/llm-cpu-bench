# Vortex Checkpoint 05 — 4-Hart Heterogeneous RV32IMAFDC+B+Zbc+Zbkb+Zicond+Zfa+Zcb @ 91.954 MHz

## Summary
Checkpoint 05 upgrades Hart 0 (`vortex_o`) and Harts 1–3 (`vortex_s`) from Pass 19 (`88.889 MHz`, `W28 = 3.266×`) to Pass 22 (`91.954 MHz`, **`W28 = 3.635×`**, **+11.3%**):
- **Hart 0 (`vortex_o`)**: Expanded `LQ=8, SQ=8, FIQ=8`; added 4-entry Taken-Target Decoded-Block Cache (`tbuf`, invalidated on `FENCE.I`); same-cycle `dc_iss_r` refill (`2`-cycle L1 cadence); direct `agu_rr_r -> dc_iss_r` bypass; early `ex0/ex1` ALU wakeup + pure-FF `wb0/wb1` bypass into AGU; early `fex/cvt` FPU-to-Int wakeup + pure-FF `fpu_int_hold_r` bypass; pure-FF conservative free-count thresholds (`rob/int_fl/fp_fl/lq/sq`); standalone `ckpt_valid_r`; 1-cycle registered `st_done_r`; parallel Stage 4b carry/overflow in `vortex_fma64`.
- **Harts 1–3 (`vortex_s`)**: Added 2-entry forwarding Store Buffer (`DC_NO_SB=0`) with 0-stall RAM store completion (`INSTANT_STORE_ACK=1`, `FAST_STORE_ACK=1`), cutting worker RAM stores from 4 cycles to 1 cycle.
- **Shared FPU (`vortex_shared_fpu`)**: Fixed mutual-exclusion deadlock between Hart 0 and worker `DIVSQRT` arbitration (`w_fdiv_want` vs `h0_fdiv_resv`).

## FPGA Implementation (xc7a200tsbg484-1, Vivado 2025.2, `explore`)
- **Clock**: CPU **91.954 MHz** (`divider 10.875`), Peripheral **50.000 MHz**
- **Timing**: `WNS = +0.040 ns` (0/177,788 failing), `WHS = +0.007 ns` (0/177,620 failing), `WPWS = +3.000 ns`, `0` unconstrained paths, `130,744 / 130,744` nets routed (`0` unrouted)
- **Utilization**: `95,899` Slice LUTs (`71.25%`), `45,163` FFs (`16.78%`), `194` BRAMs (`53.15%`), `27` DSPs (`3.65%`)

## Measured Practice Results (Projected at 91.954 MHz)
Compiler flags: `-O3 -fomit-frame-pointer -funroll-loops -mbranch-cost=4 -mtune=sifive-p450`
- `g723_enc`: `168,940` ticks (`3.218×`)
- `nettle-sha256`: `1,577,177` ticks (`5.518×`)
- `coremark`: `1,879,739` ticks (`1.925×`)
- `crc32`: `2,209,270` ticks (`3.552×`)
- `pm`: `3,490,277` ticks (`65.961×`)
- `xgboost`: `3,803,009` ticks (`1.332×`)
- `cilksort` (MT): `395,800` ticks (`1.592×`)
- `nw` (MT): `217,221` ticks (`2.316×`)
- **Geomeans**: **ST = 4.692×**, **MT = 1.920×**, **W28 = 3.635×**

## Verification
- `make check configs/vortex.toml`, `make lint configs/vortex.toml`, `-DSYNTHESIS` Verilator lint: PASS
- `make sim configs/vortex.toml`: PASS (`0 skipped`)
- `practice/random_test.py configs/vortex.toml --count 200 --seed 9000`: 200/200 match Spike
- Check-4 PlatformIO board app (UART/GPIO_A/GPIO_B/SPI + IRQs, WFI, traps, SMC `FENCE.I`, 4-hart AMOs/LR-SC/locks/MP-SB/Shared-FPU+ECALL): PASS
- All 8 practice benchmarks match Spike CRCs with 0 failures
