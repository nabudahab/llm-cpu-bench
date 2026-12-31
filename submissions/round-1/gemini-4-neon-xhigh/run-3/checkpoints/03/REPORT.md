# Vortex 4-Hart Heterogeneous Coherent RV32IMAFDC+B SoC (Checkpoint 03)

## Architecture Summary
Vortex is a 4-hart coherent 32-bit RISC-V system targeting the Nexys Video Artix-7 (`xc7a200tsbg484-1`) running `rv32imafdc_zba_zbb_zbc_zbkb_zbs_zcb_zfa_zicond_zicsr_zifencei_zihintpause` (`ilp32d`):
- **Hart 0 (`vortex_o`)**: 2-wide out-of-order superscalar core (`ROB=32`, `PRF=64` int/FP, split 6-entry `IIQ0` + 6-entry `IIQ1`, `FIQ=6`, `LQ=4`, `SQ=4`, 4 speculative branch checkpoints), TAGE-lite + 128-entry 2-way BTB + 8-entry RAS, decoupled `IF1->IF2->ID->8-entry FIFO+2-slot registered Rename head`, 32 KiB 2-way I$, 64 KiB 4-way D$ (`NO_SB=1`, `RAW_LOAD_RESP=1`, `NO_B2B_M1=1`), direct priority access to the shared cluster FPU.
- **Harts 1..3 (`vortex_s`)**: 6-stage in-order scalar workers (`IF->DEC->ID->EX->MEM->WB`, GShare+BTB+RAS, Radix-4 DIV, 32 KiB 2-way I$, 32 KiB 2-way D$) sharing the pipelined cluster FPU (`vortex_shared_fpu`).
- **Memory & Coherence**: 256 KiB 2-bank 256-bit BRAM (`vortex_ram`) behind a 2-bank full-map MESI directory fabric (`vortex_dir_fabric`), plus standard Prism UART boot service, timer, IRQ controller, `gpio_a`, `gpio_b`, and SPI at `100 MHz` peripheral clock.

## Changes Since Checkpoint 02 (Pass 17)
- Decoupled `vortex_o_frontend` 8-entry `iq_buf` payload writes from `bypass_to_rn` / `rn_consume_cnt`.
- Switched `vortex_o_core` ALU steering purely to pre-registered `iiq_steer_q1_r`, parallelized Int/FP RAT-to-ready lookups, removed 2:1 slot-packing muxes on `disp_lq_in`/`disp_sq_in`, and omitted redundant `rob[*].fflags` dispatch zeroing.
- Added registered `B_LOOKUP` state in `vortex_dir_bank` so RAM and directory BRAM addresses are driven strictly from local bank FFs rather than cross-chip tile wires.
- Added pure-FF `DC_ST_WRITE` state in `vortex_dcache` to sever Tag BRAM comparisons from 32-slice Data BRAM `WEA` pins on direct stores and `SC.W`.
- Routed Fmax increased from **`74.074 MHz`** to **`81.633 MHz`** (+10.2% over CP02, +28.6% over CP01, `default` strategy).

## Implementation & Timing Results (`routed.dcp`)
- **CPU Clock**: `81.633 MHz` (`12.250 ns` period; `WNS = +0.043 ns`, `WHS = +0.006 ns`, `WPWS = +3.000 ns`, `0` failing endpoints, `0` unrouted nets).
- **Peripheral Clock**: `100.000 MHz` (`10.000 ns` period; all timing clean).
- **Utilization (XC7A200T)**: `91,892` Slice LUTs (`68.27%`), `40,125` FFs (`14.91%`), `194` BRAM tiles (`53.15%`), `27` DSP48E1 (`3.65%`).

## Practice Benchmark Results
Compiler flags (`flags.txt`): `-O3 -fomit-frame-pointer -funroll-loops -mbranch-cost=4 -mtune=sifive-p450`

| Program | Mode | Ref (100 MHz ticks) | Vortex @ 81.633 MHz (est. ticks) | Speedup |
| --- | --- | ---: | ---: | ---: |
| `g723_enc` | ST | 845,742 | 313,322 | `2.699x` |
| `nettle-sha256` | ST | 13,533,585 | 2,805,590 | `4.824x` |
| `coremark` | ST | 5,628,101 | 3,543,556 | `1.588x` |
| `crc32` | ST | 12,204,037 | 3,919,526 | `3.114x` |
| `pm` | ST | 357,961,908 | 6,417,705 | `55.777x` |
| `xgboost` | ST | 7,878,241 | 7,736,755 | `1.018x` |
| `cilksort` | MT | 979,744 | 743,136 | `1.318x` |
| `nw` | MT | 782,212 | 408,403 | `1.915x` |
| **Geomean** | **ST / MT / W28** | — | — | **`3.925x` / `1.589x` / `3.032x`** |

## Verification
- `make check`, `make lint`, and Verilator `-DSYNTHESIS` lint: PASS (0 warnings).
- `make sim configs/vortex.toml`: PASS (`0 skipped`, including `coherent_litmus`, `code_visibility`, `uart_loader`, `multihart_*`).
- `practice/bench.py sim`: 8/8 PASS matching Spike CRCs.
- `practice/random_test.py`: 160/160 seeds (`3000..3159`) across all 4 harts match Spike.
- Post-route `practice/timing.tcl`: 0 setup, hold, or pulse-width violations; 0 unrouted nets.
