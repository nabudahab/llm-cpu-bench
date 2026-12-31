# Nova Heterogeneous 4-Hart RV32IMAFDCB SoC (Checkpoint 04)

## Architecture
- **4 heterogeneous harts** on a 64-byte-line MESI snooping coherent bus (`fast_snoop_bus`, `REGISTERED_RESPONSE = true`), 256 KiB BRAM RAM, UART, `gpio_a`, `gpio_b`, SPI, Timer, and Interrupt Controller.
- **Hart 0 (`nova_ooo_core`)**: 2-wide superscalar out-of-order RV32IMAFDCB_Zbc_Zbkb_Zcb_Zicond_Zicsr_Zifencei core with parallel F0 BTB+Tournament BPU+RAS, 32-entry ROB, 64-entry LVT integer & FP PRFs, dual ALU + MDU + non-stalling LSU with store-to-load forwarding + private pipelined IEEE-754 F+D FPU, 16 KiB 2-way L1I, and 32 KiB 2-way L1D.
- **Harts 1–3 (`nova_lite_core` + `nova_shared_fpu`)**: 5-stage pipelined in-order RV32IMAFDCB cores with pre-decoded EX bypass select FFs, 8 KiB 1-way L1I, 32 KiB 2-way L1D, and a registered round-robin cluster-shared `nova_fpu` (saving ~21k LUTs vs private FPUs).
- **Clock & Implementation**: Routed on `xc7a200tsbg484-1` with Vivado 2025.2 (`explore` strategy via `practice/fmax.tcl`): **82.474 MHz** CPU clock (`+0.029 ns` setup slack, `+0.009 ns` hold slack), 50 MHz peripheral clock, **83,769 Slice LUTs (62.24%)**, **42,415 FFs (15.76%)**, 0 unrouted nets.

## Measured Practice Results (vs Reference 4x Base @ 103.9 MHz)
| Program | Type | Nova Ticks @ 82.474 MHz | Ref Ticks | Speedup |
|---|---:|---:|---:|---:|
| `coremark` | ST | 3,216,184 | 5,628,101 | 1.750x |
| `crc32` | ST | 5,467,701 | 12,204,037 | 2.232x |
| `g723_enc` | ST | 218,894 | 845,742 | 3.864x |
| `nettle-sha256` | ST | 3,640,336 | 13,533,585 | 3.718x |
| `pm` | ST | 10,094,026 | 357,961,908 | 35.463x |
| `xgboost` | ST | 6,349,043 | 7,878,241 | 1.241x |
| `cilksort` | MT | 954,623 | 979,744 | 1.026x |
| `nw` | MT | 442,021 | 782,212 | 1.770x |

- **ST geomean**: **3.676x** | **MT geomean**: **1.348x** | **Weighted-28 estimate**: **2.760x**

## Verification
- `make check configs/nova.toml`, `make lint configs/nova.toml`: PASS
- `make sim configs/nova.toml`: PASS
- `practice/bench.py sim` (8/8 practice programs, `-O3` flags): 8/8 CRC match Spike, 0 failures
- `practice/random_test.py configs/nova.toml --count 200 --seed 3000`: 200/200 match Spike across all 4 harts and all mixes
