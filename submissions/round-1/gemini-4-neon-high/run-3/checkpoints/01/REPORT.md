# Apex Checkpoint 01 Report

## Architecture
Apex-v11 is an 8-hart heterogeneous RV32IMAFDCB_Zicsr_Zifencei_Zicond_Zbc (`ilp32d`) SoC with 256 KiB low-latency BRAM (`fast_ram.sv`), Prism's coherent `atomic_snoop_bus` (32-byte lines), and all required peripherals (UART, GPIO A, GPIO B, SPI, IRQ controller, timer):
- **Hart 0 (Primary)**: 2-wide in-order superscalar (`DUAL_ISSUE=1`), 16 KiB 2-way I$, 32 KiB 2-way D$ (1.00 mem op/cycle pipelined hit path), 512-entry BTB, 2048-entry gshare, 16-entry RAS, 4R3W FF Int RF, 3R1W LUTRAM FP RF, dedicated 9-stage pipelined FMA (1 op/cycle), 3-stage FCVT, iterative FDIV/FSQRT, and radix-4 integer divider.
- **Harts 1–7 (Workers)**: Single-issue (`DUAL_ISSUE=0`), 4 KiB I$, 4 KiB D$, 128-entry BTB, 256-entry gshare, 4-entry RAS, 2R1W LUTRAM Int RF, radix-2 divider, and a **cluster-shared pipelined FPU hub** (`apex_shared_fpu_hub.sv`) via `shared_fpu_if.vh` (saves ~21k LUTs vs per-worker FPUs while providing 1 FMA/cycle across workers).

## Implementation & Timing (XC7A200T-1)
- **Routed Fmax**: **74.074 MHz** (`CLKOUT0_DIVIDE_F = 13.500`, `WNS = +0.026 ns`, `WHS = +0.012 ns`, `WPWS = +3.000 ns`, 0 failing endpoints, 147,918 / 147,918 nets routed, 0 DRC errors).
- **Utilization**: 99,167 LUTs (73.7%), 47,904 FFs (17.8%), 135 RAMB36 + 48 RAMB18 (43.6%), 64 DSP48E1 (8.6%).
- **Compiler flags**: `-O3 -funroll-loops -finline-limit=1000`.

## Practice Results (Scaled to 74.074 MHz Routed Clock)
| Program | Ref (100MHz ticks) | Apex-v11 @ 74.074 MHz | Speedup |
| --- | ---: | ---: | ---: |
| `g723_enc` | 845,742 | 223,305 | 3.79x |
| `coremark` | 5,628,101 | 3,394,660 | 1.66x |
| `nettle-sha256` | 13,533,585 | 3,163,895 | 4.28x |
| `crc32` | 12,204,037 | 4,973,031 | 2.45x |
| `xgboost` | 7,878,241 | 5,436,947 | 1.45x |
| `pm` | 357,961,908 | 10,159,370 | 35.23x |
| `cilksort` (MT) | 979,744 | 656,908 | 1.49x |
| `nw` (MT) | 782,212 | 516,197 | 1.52x |
| **Geomean (8)** | | | **3.10x** |

## Verification
- Full `make sim configs/apex.toml`: PASS (0 skipped).
- `random_test.py`: 48/48 seeds across all 8 harts match Spike (plus 64/64 pre-CSR-pipeline).
- `bench.py sim`: 8/8 practice programs bit-exact CRC vs Spike.
- SoftFloat unit suite: 68,000/68,000 vectors, 0 errors.
- Vivado `timing.tcl`: 0 setup/hold/pulse-width violations, 0 unrouted nets.
