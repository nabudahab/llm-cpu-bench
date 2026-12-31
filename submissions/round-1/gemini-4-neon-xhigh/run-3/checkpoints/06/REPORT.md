# Vortex Checkpoint 06 — 4-Hart Heterogeneous RV32IMAFDC+B+Zbc+Zbkb+Zicond+Zfa+Zcb @ 93.023 MHz

## Summary
Checkpoint 06 upgrades Pass 22 (`91.954 MHz`, `W28 = 3.635×`) to Pass 23 (**`93.023 MHz`**, **`W28 = 3.676×`**, **+1.13%**):
- **I-Cache & Frontend (`vortex_icache`, `vortex_o_frontend`)**: Unconditional `rd_en` in `IC_IDLE` (decoupled from `cpu_req_valid`/`cpu_flush`/`inv_all`/`f1_hit`), severed `tbuf_use_any` from `ic_req_pc`, and 18-bit `tbuf` address tag with range guard.
- **OoO LSU (`vortex_o_lsu`, `vortex_o_pkg`)**: AGU-time precomputed `sq_fwd_cover` & `is_nonspec`, factored shared per-entry SQ/LQ state vectors, decoupled `sq_head_urgent` from `lq_dc_hit`, and conservative low-bit hash for `agu_bypass_to_dc`.
- **Coherent D-Cache (`vortex_dcache`)**: Pure-FF address compares for `sn_hits_sb_way`/`sb_snooped_r`/`amo_snooped_r`/`DC_AMO_READ`, unconditional `pb_en`/`pb_idx` in `DC_SB_WRITE`, and moved `m1_load_miss` override after `case (dc_state)`.
- **FPU & Core (`vortex_fpu_misc`, `vortex_fma32`, `vortex_fpu_divsqrt`, `vortex_o_core`)**: Raw-operand magnitude compare in parallel with NaN-box check in `vortex_fpu_misc`; parallel sticky right-shifter and precomputed carry/overflow flags in `vortex_fma32` and `vortex_fpu_divsqrt`; decoupled ARAT/freelist commit CE from non-CSR serial ops; domain-isolated `d_int_prd`/`d_fp_prd` with parallel freelist head reads; `111.111 MHz` (`9.000 ns`) synth target with `netdelay` strategy.

## FPGA Implementation (xc7a200tsbg484-1, Vivado 2025.2, `netdelay`)
- **Clock**: CPU **93.023 MHz** (`divider 10.750`), Peripheral **50.000 MHz**
- **Timing**: `WNS = +0.111 ns` (`0/177,629` failing), `WHS = +0.004 ns` (`0/177,461` failing), `WPWS = +3.000 ns` (`0/49,815`), `0` unconstrained paths, `130,598 / 130,598` nets routed (`0` unrouted)
- **Utilization**: `96,723` Slice LUTs (`71.86%`), `45,136` FFs (`16.77%`), `194` BRAMs (`53.15%`), `27` DSPs (`3.65%`)

## Measured Practice Results (Projected at 93.023 MHz)
Compiler flags: `-O3 -fomit-frame-pointer -funroll-loops -mbranch-cost=4 -mtune=sifive-p450`
- `g723_enc`: `171,627` ticks (`3.206×`)
- `nettle-sha256`: `1,576,683` ticks (`5.584×`)
- `coremark`: `1,878,397` ticks (`1.949×`)
- `crc32`: `2,224,480` ticks (`3.569×`)
- `pm`: `3,532,576` ticks (`65.917×`)
- `xgboost`: `3,791,955` ticks (`1.352×`)
- `cilksort` (MT): `387,038` ticks (`1.647×`)
- `nw` (MT): `217,041` ticks (`2.344×`)
- **Geomeans**: **ST = 4.722×**, **MT = 1.965×**, **W28 = 3.676×**

## Verification
- `make check configs/vortex.toml`, `make lint configs/vortex.toml`, `-DSYNTHESIS` Verilator lint: PASS
- `make sim configs/vortex.toml`: PASS (`0 skipped`)
- `practice/random_test.py`: 250/250 normal (`--seed 10000`) + 60/60 long 2000-instruction (`--seed 20000`) = 310/310 match Spike
- Check-4 PlatformIO board app (UART/GPIO_A/GPIO_B/SPI + IRQs, WFI, traps, SMC `FENCE.I`, 4-hart AMOs/LR-SC/locks/MP-SB/Shared-FPU+ECALL): PASS
- All 8 practice benchmarks match Spike CRCs with 0 failures
- Framework Python tests (`test_framework_genericity.py`, `test_unit_benches.py`): 22/22 OK
