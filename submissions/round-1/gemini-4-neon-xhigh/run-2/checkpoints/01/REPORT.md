# Phoenix SoC — Checkpoint 01 (`v6`)

## Architecture
- **Heterogeneous 8-hart RV32IMAFDCB_Zicsr_Zifencei_Zicond_Zcb_Zfa SoC** on XC7A200T (`xc7a200tsbg484-1`, Nexys Video).
- **Hart 0 (`tile_ooo`)**: 2-wide out-of-order superscalar (`Phoenix-OoO`, 32-entry ROB, 64 Int/FP PRFs, 3-table TAGE branch predictor, 64 KiB 2-way I$ and D$, 4-entry SQ with store-to-load forwarding).
- **Harts 1–7 (`tile_worker`)**: 7× 1-wide in-order `Spark-1W` workers (16 KiB 1-way I$ and D$) sharing 1 pipelined FPU+DIV pool (`u_fpu_pool0` with Hart 0 priority).
- **Memory & Coherence**: Directory-based MESI coherent mesh (`dir_mesh_bus`) over 256 KiB wide 64-bit BRAM (`bram_wide`).
- **Peripherals**: Prism UART (USB-UART), `gpio_a`, `gpio_b`, SPI, timer, IRQ controller, `prism_ram_app_v4` boot service.

## Implementation & Timing Results (`checkpoints/01`)
- **Routed CPU Fmax**: **50.000 MHz** (`20.000 ns`, `WNS = +0.033 ns`, `WHS = +0.001 ns`, `WPWS = +3.000 ns`).
- **Routing & Checks**: `162,681 / 162,681` nets routed (`0` errors, `0` loops, `0` unconstrained internal endpoints, `0` DRC errors).
- **Utilization**: `123,303` Slice LUTs (`91.61%`), `44,109` FFs (`16.39%`), `186.5` BRAMs (`51.10%`), `41` DSP48E1s (`5.54%`).

## Practice Results (Measured RTL Simulation Scaled to 50.000 MHz)
Flags: `-O3 -funroll-loops -mbranch-cost=6 -fomit-frame-pointer -falign-loops=8 -falign-functions=8`

| Program | Group | Sim Ticks (@166 MHz) | Scaled Ticks (@50 MHz) | Ref Ticks | Speedup |
| --- | --- | ---: | ---: | ---: | ---: |
| `coremark` | ST | 1,144,714 | 3,800,450 | 5,628,101 | 1.48× |
| `crc32` | ST | 1,693,133 | 5,621,202 | 12,204,037 | 2.17× |
| `g723_enc` | ST | 98,576 | 327,272 | 845,742 | 2.58× |
| `nettle-sha256` | ST | 1,111,915 | 3,691,558 | 13,533,585 | 3.67× |
| `pm` | ST | 3,666,161 | 12,171,655 | 357,961,908 | 29.41× |
| `xgboost` | ST | 1,949,165 | 6,471,228 | 7,878,241 | 1.22× |
| `cilksort` | MT | 228,300 | 757,956 | 979,744 | 1.29× |
| `nw` | MT | 166,741 | 553,580 | 782,212 | 1.41× |

- **ST Geomean**: `3.21×` | **MT Geomean**: `1.35×` | **8-Program Geomean**: **`2.59×`**

## Verification
- `make check configs/phoenix.toml`, `make lint configs/phoenix.toml`: PASS
- `make sim configs/phoenix.toml`: PASS (`0` skipped)
- `practice/random_test.py configs/phoenix.toml --count 96`: 96/96 match Spike across all 8 harts and 6 mixes
- `practice/bench.py sim --soc configs/phoenix.toml`: 8/8 exact Spike CRC match
- `practice/timing.tcl` on `routed.dcp`: PASS (0 setup/hold/PW violations, 0 unrouted nets)
