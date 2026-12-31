# Vortex 4-Hart Heterogeneous Coherent RV32IMAFDC+B SoC (Checkpoint 02)

## Architecture Summary
Vortex is a 4-hart coherent 32-bit RISC-V system targeting the Nexys Video Artix-7 (`xc7a200tsbg484-1`) running `rv32imafdc_zba_zbb_zbc_zbkb_zbs_zcb_zfa_zicond_zicsr_zifencei_zihintpause` (`ilp32d`):
- **Hart 0 (`vortex_o`)**: 2-wide out-of-order superscalar core (`ROB=32`, `PRF=64` int/FP, split 6-entry `IIQ0` + 6-entry `IIQ1`, `FIQ=6`, `LQ=4`, `SQ=4`, 4 speculative branch checkpoints), TAGE-lite + 128-entry 2-way BTB + 8-entry RAS, decoupled `IF1->IF2->ID->8-entry FIFO+2-slot registered Rename head`, 32 KiB 2-way I$, 64 KiB 4-way D$ (`NO_SB=1`, `RAW_LOAD_RESP=1`, `NO_B2B_M1=1`), direct priority access to the shared cluster FPU.
- **Harts 1..3 (`vortex_s`)**: 6-stage in-order scalar workers (`IF->DEC->ID->EX->MEM->WB`, GShare+BTB+RAS, Radix-4 DIV, 32 KiB 2-way I$, 32 KiB 2-way D$) sharing the pipelined cluster FPU (`vortex_shared_fpu`).
- **Memory & Coherence**: 256 KiB 2-bank 256-bit BRAM (`vortex_ram`) behind a 2-bank full-map MESI directory fabric (`vortex_dir_fabric`), plus standard Prism UART boot service, timer, IRQ controller, `gpio_a`, `gpio_b`, and SPI at `100 MHz` peripheral clock.

## Changes Since Checkpoint 01 (Passes 12–16)
- Split `vortex_o` IIQ into independent parallel `IIQ0`/`IIQ1`, added registered 2-slot Rename head with pre-decoded classification flags, pipelined store-to-load forwarding (`fwd_r`), overlapped `dc_iss_r` D$ prefetch, pipelined D$ PLRU writes, registered `pred_redir_r`, and blocked dispatch behind in-flight serial instructions (`FENCE`/`CSR`/`MRET`/`WFI`) for strict RVWMO `SB_fence` ordering.
- Split `vortex_s` decode (`DEC->ID`), precomputed 1-bit EX forwarding selects in ID, and moved D$ launch to pure-FF MEM.
- Split `vortex_fma32` Stage 1 and `vortex_fma64` Stage 4; registered `vortex_icache` refill commit and `vortex_dir_bank` snoop writeback commit.
- Routed Fmax increased from **`63.492 MHz`** to **`74.074 MHz`** (+16.7%, `default` strategy).

## Implementation & Timing Results (`routed.dcp`)
- **CPU Clock**: `74.074 MHz` (`13.500 ns` period; `WNS = +0.017 ns`, `WHS = +0.005 ns`, `WPWS = +3.000 ns`, `0` failing endpoints, `0` unrouted nets).
- **Peripheral Clock**: `100.000 MHz` (`10.000 ns` period; all timing clean).
- **Utilization (XC7A200T)**: `92,125` Slice LUTs (`68.44%`), `40,051` FFs (`14.88%`), `194` BRAM tiles (`53.15%`), `27` DSP48E1 (`3.65%`).

## Practice Benchmark Results
Compiler flags (`flags.txt`): `-O3 -fomit-frame-pointer -funroll-loops -mbranch-cost=4 -mtune=sifive-p450`

| Program | Mode | Ref (100 MHz ticks) | Vortex @ 74.074 MHz (est. ticks) | Speedup |
| --- | --- | ---: | ---: | ---: |
| `g723_enc` | ST | 845,742 | 335,660 | `2.520x` |
| `nettle-sha256` | ST | 13,533,585 | 2,981,164 | `4.540x` |
| `coremark` | ST | 5,628,101 | 3,902,250 | `1.442x` |
| `crc32` | ST | 12,204,037 | 4,319,337 | `2.825x` |
| `pm` | ST | 357,961,908 | 6,876,254 | `52.058x` |
| `xgboost` | ST | 7,878,241 | 8,407,480 | `0.937x` |
| `cilksort` | MT | 979,744 | 812,087 | `1.206x` |
| `nw` | MT | 782,212 | 394,119 | `1.985x` |
| **Geomean** | **ST / MT / W28** | — | — | **`3.626x` / `1.547x` / `2.843x`** |

## Verification
- `make check`, `make lint`, and Verilator `-DSYNTHESIS` lint: PASS (0 warnings).
- `make sim configs/vortex.toml`: PASS (`0 skipped`, including `coherent_litmus`, `code_visibility`, `uart_loader`, `multihart_*`).
- `practice/bench.py sim`: 8/8 PASS matching Spike CRCs.
- `practice/random_test.py`: 160/160 seeds (`2800..2959`) across all 4 harts match Spike.
- Post-route `practice/timing.tcl`: 0 setup, hold, or pulse-width violations; 0 unrouted nets.
