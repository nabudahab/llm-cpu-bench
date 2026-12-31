# Nova Heterogeneous RV32GCB+Zbc+Zbkb+Zcb+Zicond SoC — Checkpoint 01

## Architecture
- **4-hart heterogeneous SoC (`configs/nova.toml` + `configs/nova_system.toml`)**:
  - **Hart 0 (`nova_ooo`)**: 2-wide out-of-order superscalar RV32IMAFDC_Zba_Zbb_Zbc_Zbs_Zbkb_Zcb_Zicond_Zicsr_Zifencei core with 2-wide fetch/decode/rename/commit, 32-entry ROB, 4-entry branch checkpoint table, 64-entry 4W/8R LVT integer PRF, 64-entry 2W/4R FP PRF, 2 ALU pipes (`IS->RF->EX->WB` with 1-cycle back-to-back ALU bypass), pipelined MDU/FPU (1-cycle DSP multiply/CLMUL, 2-cycle FP misc, 4-cycle FP convert, 8-cycle pipelined IEEE-754 SP/DP FMA, non-blocking FP div/sqrt), and 3-stage LSU with 8-entry store queue and store-to-load forwarding.
  - **Harts 1–3 (`nova_lite`)**: 5-stage in-order scalar cores implementing the identical ISA and hardware FPU/MDU/bitmanip extensions for multithreaded scaling.
  - **Caches & Coherent Fabric**: 16 KiB 2-way L1I (`nova_icache`) and 16 KiB 2-way write-back MESI L1D (`nova_dcache`) per tile on a 64-bit `fast_snoop` coherent fabric with 256 KiB on-chip BRAM RAM (`configs/nova_memory.toml`).
  - **Clocks & Peripherals**: Routed CPU clock **65.041 MHz** (+0.003 ns setup, +0.006 ns hold); peripheral clock 50 MHz; USB-UART, 2 GPIOs, SPI, timer, and interrupt controller preserving Prism's `prism_ram_app_v4` contract.

## Measured Practice Results (at 65.041 MHz vs Reference 4x Base @ 103.9 MHz)
| Program | Type | Reference ticks | Nova CP01 ticks | Speedup |
| --- | --- | ---: | ---: | ---: |
| `coremark` | ST | 5,628,101 | 3,761,869 | 1.496x |
| `crc32` | ST | 12,204,037 | 5,592,928 | 2.182x |
| `g723_enc` | ST | 845,742 | 269,766 | 3.135x |
| `nettle-sha256` | ST | 13,533,585 | 4,581,608 | 2.954x |
| `pm` | ST | 357,961,908 | 12,296,586 | 29.111x |
| `xgboost` | ST | 7,878,241 | 10,086,319 | 0.781x |
| `cilksort` | MT | 979,744 | 1,175,182 | 0.834x |
| `nw` | MT | 782,212 | 566,960 | 1.380x |

- **ST geomean**: 2.971x | **MT geomean**: 1.072x | **8-program geomean**: 2.303x | **Weighted 28-program estimate**: 2.220x.

## Verification
- `make check configs/nova.toml`, `make check configs/nova_system.toml`, `make lint configs/nova.toml`: PASS.
- `make sim configs/nova.toml`: PASS (0 skipped).
- `practice/random_test.py configs/nova.toml --count 64`: 64/64 match Spike across all 4 harts.
- `practice/bench.py sim` on all 8 practice programs with `flags.txt`: 8/8 match Spike with 0 failures.
- Vivado 2025.2 post-route: 110,652/134,600 Slice LUTs (82.21%), 48,668 FFs (18.08%), 125 BRAMs (34.25%), 0 setup/hold/PW violations at 65.041 MHz.

## Known Bottlenecks (Targeted for Checkpoint 02)
- High Slice LUT utilization (82.21%) increases routing delay (~80% of critical path).
- Top post-route critical paths are `rob[rhead0] -> full_flush -> disp0_ok -> id0_r`, `dcache.resp_valid -> ser_wb_int_v -> u_int_prf/lvt`, and `lsu_d0 -> STLF -> lsu_d0_free -> lsu_rf/CE`.
