# Nova SoC Checkpoint 02 Report

## Architecture
- **Configuration**: Asymmetric 4-hart coherent RV32IMAFDC+Zba+Zbb+Zbc+Zbkb+Zbs+Zcb+Zfa+Zicond+Zicsr+Zifencei SoC (`configs/nova.toml`, `configs/nova_system.toml`) with 256 KiB BRAM RAM, 1 UART, 2 GPIOs (`gpio_a`, `gpio_b`), 1 SPI, timer, and interrupt controller.
- **Hart 0 (`nova_lite`)**: 6-stage, 2-wide in-order superscalar core with 16B fetch + early BTB prefetch, 4-table TAGE (256-entry T1/T2/T3 with registered folded GHR, 1024-entry T0) + 2-way 512-entry BRAM BTB + 16-entry RAS, M1 late-ALU (`u_late_alu0`/`u_late_alu1`) eliminating Load->ALU and ALU0->ALU1 bubbles, BR+LSU/ALU/FP_FAST dual-issue, 64 KiB 2-way L1I (`nova_icache_64k`), 64 KiB 2-way MESI L1D (`nova_dcache_64k`) with 1-entry Store Commit Buffer (`stb`), 2-cycle DSP MUL/Zbc, radix-2 DIV, and full IEEE-754 RV32FD+Zfa FPU (fast, 5-cycle CVT, 12-cycle DSP48E1 carry-select FMA, radix-2 FDIV/FSQRT).
- **Harts 1–3 (`nova_mini`)**: Compact 6-stage single-issue cores implementing the identical ISA, 16 KiB L1I + 16 KiB MESI L1D with `stb`, Gshare+BRAM BTB+RAS predictor, and shared `nova_snoop` 64-bit coherent bus.

## Implementation & Timing (Vivado 2025.2, xc7a200tsbg484-1)
- **Routed Clock**: **98.765 MHz** (`explore`, WNS `+0.089 ns`, WHS `+0.045 ns`, WPWS clean, 0 unrouted nets, 0 DRC errors).
- **Utilization**: `84,413 LUTs (62.7%)`, `2,404 LUTRAMs`, `50,120 FFs`, `134 RAMB36`, `8 RAMB18`, `52 DSP48E1`.

## Measured Practice Speedups (at 98.765 MHz)
Flags: `-O3 -mbranch-cost=1 -funroll-loops -finline-limit=1000 -falign-functions=16 -falign-loops=16 -falign-jumps=16 -fmodulo-sched -fmodulo-sched-allow-regmoves`

| Program | Type | Sim Ticks (@142.857 MHz) | True Speedup (@98.765 MHz) |
| --- | --- | ---: | ---: |
| `coremark` | ST | 1,236,874 | 3.146x |
| `crc32` | ST | 1,983,869 | 4.253x |
| `g723_enc` | ST | 97,838 | 5.977x |
| `nettle-sha256` | ST | 1,455,435 | 6.428x |
| `pm` | ST | 6,096,507 | 40.591x |
| `xgboost` | ST | 2,507,029 | 2.173x |
| `cilksort` | MT | 438,175 | 1.546x |
| `nw` | MT | 254,107 | 2.128x |
| **ST Geomean** | | | **5.971x** |
| **MT Geomean** | | | **1.814x** |
| **20/8 Weighted** | | | **4.248x** |
