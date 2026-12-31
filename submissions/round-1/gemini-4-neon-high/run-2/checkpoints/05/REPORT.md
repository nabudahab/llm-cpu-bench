# Nova: Heterogeneous 4-Hart RV32IMAFDCB SoC for XC7A200T

## 1. Architecture and Design Rationale

To maximize geometric-mean speedup across 20 single-threaded (Hart 0) and 8 multithreaded (all harts) C programs under the Artix-7 XC7A200T LUT and routing budget, we designed **Nova**, a heterogeneous 4-hart coherent RISC-V SoC (`configs/nova.toml`, `configs/nova_system.toml`) implementing `rv32imafdcb_zbc_zbkb_zcb_zicond_zicsr_zifencei` (`-mabi=ilp32d`):

- **Hart 0 (`nova_ooo_core`, 2-wide out-of-order superscalar)**: Dedicated to single-threaded performance (~71% of the 28-program score). Features a 2-wide fetch/decompress/decode/rename frontend with a parallel F0 BTB + Tournament (1024-entry Bimodal, 2048-entry GShare, 1024-entry Choice) + 8-entry RAS predictor (`nova_bpu_f0`), 32-entry ROB, 64-entry LVT integer and FP physical register files (`nova_prf_lvt`), dual integer ALU pipelines, 2-cycle DSP multiplier/CLMUL and radix-4 divider, non-stalling LSU pipeline with a 16-entry store queue and registered 2-stage store-to-load forwarding, and a private pipelined IEEE-754 single/double FPU (`nova_fpu` with carry-select 166-bit FMA adder and radix-4 div/sqrt). Paired with a 16 KiB 2-way 64 B-line L1I and 32 KiB 2-way 64 B-line coherent L1D.
- **Harts 1–3 (`nova_lite_core` + cluster-shared `nova_shared_fpu`)**: Clean 5-stage pipelined in-order RV32IMAFDCB cores with IF-stage decompression/decode, pre-decoded EX bypass select flip-flops, registered PHT updates, 8 KiB direct-mapped 64 B-line L1I, and 32 KiB 2-way 64 B-line coherent L1D (2-way associativity avoids conflict-miss thrashing on merge workloads like `cilksort`). Because secondary harts share one cluster-level `nova_fpu` through registered round-robin request/response ports (`nova_shared_fpu`), total FPGA LUT usage drops by ~21k LUTs (78% -> 62%), relieving Artix-7 routing congestion and boosting Fmax by >15 MHz over our first routed checkpoint.
- **Coherent Memory System & Peripherals**: 64-byte-line MESI snooping coherent bus (`fast_snoop_bus`) with speculative beat-0 RAM prefetch during snoop and `REGISTERED_RESPONSE = true` for timing closure, 2-stage pipelined snoop tag lookup/commit in `nova_dcache`, and 256 KiB BRAM RAM (`configs/nova_memory.toml`). Keeps Prism's `prism_ram_app_v4` software contract, UART boot service, USB-UART, `gpio_a`, `gpio_b`, SPI, Timer, and Interrupt Controller.
- **Compiler Flags (`flags.txt`)**: Single uniform flag line targeting `rv32imafdcb_zbc_zbkb_zcb_zicond_zicsr_zifencei`: `-O3 -funroll-loops -fomit-frame-pointer -falign-functions=8 -falign-loops=8 -falign-jumps=8 -fpeel-loops -mbranch-cost=4 -fipa-pta -fgcse-sm -fgcse-las -finline-limit=1000 -fsched-pressure -fmodulo-sched -fmodulo-sched-allow-regmoves -malign-data=natural`.

## 2. Implementation Results (Vivado 2025.2, `xc7a200tsbg484-1`)

Routed deterministically with `practice/fmax.tcl` (`explore` strategy, no timing exceptions added inside the CPU or memory system):

| Metric | Value | Available / Spec | Utilization / Margin |
|---|---:|---:|---:|
| CPU Clock (`clk`) | **80.808 MHz** | — | **+0.091 ns** setup, **+0.004 ns** hold |
| Peripheral Clock | **50.000 MHz** | — | Met, 0 unrouted nets |
| Slice LUTs | 83,753 | 134,600 | 62.22% |
| Slice Registers | 42,479 | 269,200 | 15.78% |
| Block RAM Tiles | 149.5 | 365 | 40.96% |
| DSP48E1 | 34 | 740 | 4.59% |

## 3. Measured Practice Benchmark Results

Simulated with Verilator (`practice/bench.py sim`) using `flags.txt` and scaled from the 125 MHz simulation clock to the routed **80.808 MHz** CPU clock (all 8 programs verified bit-exact CRC against Spike, 0 failures):

| Program | Type | Nova Ticks @ 80.808 MHz | Reference Ticks (103.9 MHz) | Speedup |
|---|---:|---:|---:|---:|
| `coremark` | ST | 3,281,013 | 5,628,101 | **1.715x** |
| `crc32` | ST | 4,501,819 | 12,204,037 | **2.711x** |
| `g723_enc` | ST | 223,409 | 845,742 | **3.786x** |
| `nettle-sha256` | ST | 3,712,618 | 13,533,585 | **3.645x** |
| `pm` | ST | 10,305,683 | 357,961,908 | **34.734x** |
| `xgboost` | ST | 6,479,437 | 7,878,241 | **1.216x** |
| `cilksort` | MT | 959,025 | 979,744 | **1.022x** |
| `nw` | MT | 449,991 | 782,212 | **1.738x** |

- **Single-threaded geometric mean (6 programs)**: **3.734x**
- **Multithreaded geometric mean (2 programs)**: **1.333x**
- **8-program geometric mean**: **2.886x**
- **28-program weighted estimate** ($ST^{20/28} \cdot MT^{8/28}$): **2.782x** (progression across checkpoints: `01` 2.220x -> `02` 2.397x -> `03` 2.669x -> `04` 2.760x -> `05` **2.782x**)

## 4. Verification Summary

- **Manifest & Lint**: `make check configs/nova.toml`, `make check configs/nova_system.toml`, and `make lint configs/nova.toml` pass cleanly with zero warnings.
- **Prism Regression Suite**: `make sim configs/nova.toml` passes all component, fabric, peripheral, interrupt, trap, self-modifying code (`fence.i`), and multi-hart coherence/atomic/RVWMO tests.
- **Practice Programs**: All 8 practice programs build with `flags.txt` and match Spike CRCs with 0 failures.
- **Random ISA Stress (`llvm-snippy` vs Spike)**: 200/200 random programs across all 4 harts and all mixes (`even`, `ordinary`, `integer`, `floating`, `memory`, `branches`, covering all 268 ISA instructions) match Spike without hangs or mismatches.
- **Clean-Checkout Submission Rehearsal**: Rehearsed end-to-end with `practice/check.py` (files, programs, random, prism, and clean-tree Vivado rebuild verifying timing, routing, `routed.dcp` equivalence, and byte-identical bitstream reproduction).

## 5. Known Limitations

- Secondary harts (1–3) share one serialized `nova_fpu` arbiter; multithreaded floating-point-intensive workloads contend on this shared unit, while single-threaded FP workloads on Hart 0 use its private pipelined FPU without contention.
- Hardware execution was not measured on a physical Nexys Video board; all functional checks rely on Verilator simulation against Spike and post-route Vivado static timing/route analysis.
