# Checkpoint 04 — Vortex Pass 19 (88.889 MHz)

- Architecture: 4-hart heterogeneous coherent RV32IMAFDC+Zba+Zbb+Zbc+Zbkb+Zbs+Zcb+Zfa+Zicond+Zicsr+Zifencei+Zihintpause (`1 x Vortex-O` 2-wide OoO + `3 x Vortex-S` 6-stage scalar + shared FPU + 256 KiB 2-bank 256-bit MESI directory RAM).
- Pass 19 timing fixes: pre-registered dispatch free-count flags, moved `vortex_c_decode` into `IF2` parallel with BPU, registered tile-boundary `vortex_tile_arb` Channel A requests, pure-FF `lsu_wb_rf_valid` wakeup, `peripheral = 50` MHz.
- Routed Vivado 2025.2 (`default` strategy): **88.889 MHz** (`11.250 ns`, `WNS = +0.100 ns`, `WHS = +0.030 ns`, `WPWS = +3.000 ns`, `0` unrouted nets).
- Utilization: `90,272` Slice LUTs (`67.07%`), `40,481` FFs (`15.04%`), `194` BRAMs (`53.15%`), `27` DSPs (`3.65%`).
- Measured practice score @ `88.889 MHz`: **ST = 4.234x, MT = 1.707x, W28 = 3.266x** (up from Checkpoint 03 `3.032x`).
