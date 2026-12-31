# Nova SoC — Checkpoint 01 Report

## Architecture

Checkpoint 01 is a 4-hart heterogeneous coherent RISC-V SoC (`configs/nova.toml`, `configs/nova_system.toml`) targeting the XC7A200T-1 Nexys Video board with 256 KiB shared BRAM (`source/soc/memory_256k.toml`), UART, dual GPIO (`gpio_a`, `gpio_b`), SPI, timer, and interrupt controller:

- **ISA (`-march`)**: `rv32imafdc_zba_zbb_zbc_zbkb_zbs_zfa_zicond_zicsr_zifencei` (`-mabi=ilp32d`), matching unmodified GCC 15.2.0 and Spike.
- **Hart 0 (`nova_lite` + 64 KiB L1I / 64 KiB L1D)**: 2-wide in-order superscalar RV32 core (`F1 -> F2 -> ID -> IS -> E1 -> M1 -> M2 -> W`) with 128-bit fetch, 2-way BTB + GShare + RAS branch predictor, dual ALU, pipelined multiplier, 1-cycle FP fast unit, 4-cycle FP converter, 11-cycle IEEE-754 double/single FMA, iterative integer divider and FP div/sqrt, and pipelined 2-way MESI data cache (`PIPE_MODE=1`).
- **Harts 1–3 (`nova_mini` + 16 KiB L1I / 16 KiB L1D)**: Compact single-issue RV32 cores executing the identical full ISA with pipelined 2-way MESI data caches and 128-bit instruction caches.
- **Coherent Fabric (`nova_snoop`)**: MESI snooping bus with `CLEAN_LINE_SOURCE="FROM_PEER"`, `REGISTERED_REQUEST=true`, and `REGISTERED_RESPONSE=true`.

## Measured Practice Results (Routed @ 86.022 MHz vs Reference @ 103.9 MHz)

Flags: `-O3 -funroll-loops -finline-limit=1000`

| Program | Type | Ref Cycles | Nova Cycles | Cycle Ratio | Real Speedup @ 86.022 MHz |
| --- | --- | ---: | ---: | ---: | ---: |
| `coremark` | ST | 5,628,101 | 1,601,308 | 3.515x | 2.910x |
| `crc32` | ST | 12,204,037 | 2,576,488 | 4.737x | 3.922x |
| `g723_enc` | ST | 845,742 | 116,176 | 7.280x | 6.027x |
| `nettle-sha256` | ST | 13,533,585 | 1,396,973 | 9.688x | 8.021x |
| `pm` | ST | 357,961,908 | 5,493,298 | 65.163x | 53.950x |
| `xgboost` | ST | 7,878,241 | 2,819,856 | 2.794x | 2.313x |
| `cilksort` | MT | 979,744 | 418,756 | 2.340x | 1.937x |
| `nw` | MT | 782,212 | 253,899 | 3.081x | 2.551x |

- **Single-threaded geomean**: **5.87x** (7.09x cycle reduction)
- **Multithreaded geomean**: **2.22x** (2.685x cycle reduction)
- **20/8-weighted overall score**: **4.45x**

## Verification

- **Vivado timing (`practice/timing.tcl` on `routed.dcp`)**: 86.022 MHz (`setup slack +0.099 ns`, `hold slack +0.001 ns`, zero unconstrained clocks/endpoints, zero unrouted nets, zero congestion above level 5).
- **Random tests (`practice/random_test.py`)**: 48/48 seeds matching Spike across all 4 harts.
- **Practice programs (`practice/bench.py sim`)**: 8/8 PASS with exact Spike CRCs.
- **Prism SoC test suite (`make sim configs/nova.toml`)**: PASS (0 skipped, all peripheral, interrupt, trap, UART loader, SMC/`fence.i`, and RVWMO coherence litmus tests passing).
