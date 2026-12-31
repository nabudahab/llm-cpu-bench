# Nova SoC Checkpoint 03 Report

## Architecture
- **Configuration**: Asymmetric 4-hart coherent RV32IMAFDC+Zba+Zbb+Zbc+Zbkb+Zbs+Zcb+Zfa+Zicond+Zicsr+Zifencei SoC (`configs/nova.toml`, `configs/nova_system.toml`) with 256 KiB BRAM RAM, 1 UART, 2 GPIOs (`gpio_a`, `gpio_b`), 1 SPI, timer, and interrupt controller.
- **Hart 0 (`nova_lite`)**: 6-stage, 2-wide in-order superscalar core with 16B fetch + early BTB prefetch, 4-table TAGE (256-entry T1/T2/T3 with registered folded GHR, 1024-entry T0) + 2-way 512-entry BRAM BTB + 16-entry RAS, M1 late-ALU (`u_late_alu0`/`u_late_alu1`), BR+LSU/ALU/FP_FAST dual-issue, 64 KiB 2-way L1I (`nova_icache_64k`), 64 KiB 2-way MESI L1D (`nova_dcache_64k`) with 1-entry Store Commit Buffer (`stb`), 2-cycle DSP MUL/Zbc, radix-2 DIV, and full IEEE-754 RV32FD+Zfa FPU.
- **Harts 1–3 (`nova_mini`)**: Compact 6-stage single-issue cores implementing the identical ISA, 16 KiB L1I + 16 KiB MESI L1D with `stb`, Gshare+BRAM BTB+RAS predictor, and shared `nova_snoop` 64-bit coherent bus.
- **Phase 15 Timing Improvements**: In-place split-access address/data updates + pure state-based BRAM Port A address decode in `nova_dcache`, dedicated direct comparator subtractor + single-LUT final output mux in `nova_alu`, and flat `CE=1` `f_pc` mux + `max_fanout` on `flush_frontend`/`m2_stall` in `nova_mini_core` and `nova_lite_core`.

## Implementation & Timing (Vivado 2025.2, xc7a200tsbg484-1)
- **Routed Clock**: **101.266 MHz** (`extratiming`, period `9.875 ns`, WNS `+0.066 ns`, WHS `+0.050 ns`, WPWS clean, 0 unrouted nets, 0 DRC errors).
- **Utilization**: `85,348 LUTs (63.4%)`, `2,404 LUTRAMs`, `51,274 FFs`, `134 RAMB36`, `8 RAMB18`, `52 DSP48E1`.

## Measured Practice Speedups (at 101.266 MHz)
Flags: `-O3 -mbranch-cost=1 -funroll-all-loops -finline-limit=1000 -falign-functions=16 -falign-loops=16 -fmodulo-sched -fmodulo-sched-allow-regmoves`

| Program | Type | Sim Ticks (@142.857 MHz) | True Speedup (@101.266 MHz) |
| --- | --- | ---: | ---: |
| `coremark` | ST | 1,192,639 | 3.345x |
| `crc32` | ST | 1,983,900 | 4.361x |
| `g723_enc` | ST | 96,570 | 6.208x |
| `nettle-sha256` | ST | 1,455,477 | 6.591x |
| `pm` | ST | 6,094,496 | 41.635x |
| `xgboost` | ST | 2,297,927 | 2.430x |
| `cilksort` | MT | 433,898 | 1.601x |
| `nw` | MT | 260,351 | 2.130x |
| **ST Geomean** | | | **6.264x** |
| **MT Geomean** | | | **1.846x** |
| **20/8 Weighted** | | | **4.418x** |
