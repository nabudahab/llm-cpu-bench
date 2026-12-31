# `apex_dual2` Submission Report

## Architecture
`apex_dual2` (`configs/apex_dual2.toml`, `configs/apex_dual2_system.toml`) is a symmetric **2-hart RV32IMAFD_Zicsr_Zifencei_Zba_Zbb_Zbs_Zicond** system targeting the Nexys Video (`xc7a200tsbg484-1`) in Vivado 2025.2.

- **Cores (`apex_dual`, 2×)**: 7-stage in-order dual-issue pipeline (`IF1 -> IF2 -> ID -> EX -> MEM1 -> MEM2 -> WB`) with dual ALUs (unified 64→32 funnel right-shifter; direct `lt_u = a < b` compare path decoupled from `SH*ADD` adder; slot-1 omits CLZ/CTZ/CPOP), gshare + 1024-entry BTB + 16-entry RAS predictor (`apex_bpred_dual`), pipelined multiplier and iterative divider (`apex_muldiv`), 5:1 pre-selected EX forwarding, and full IEEE-754 F+D execution (`apex_fpu`: 6-cycle unified S+D FMA pipeline `apex_fma_pipe`, exact iterative S+D divide/sqrt `apex_fdiv_sqrt`, 4-stage `f0->f1->f2->f3` fast/convert pipeline).
- **Caches & Coherence**: Per hart, 64 KiB direct-mapped I$ (`apex_icache`) and 32 KiB direct-mapped MESI write-back D$ (`apex_dcache`, registered fabric outputs, speculative BRAM reads) connected over `atomic_snoop` (`REGISTERED_REQUEST=false`, `REGISTERED_RESPONSE=true`) for RVWMO coherence and `A`-extension atomics.
- **Memory & Peripherals**: 256 KiB dual-port BRAM (`apex_ram`), UART (USB-UART), 2× GPIO, SPI, machine timer, interrupt controller, and the unmodified Prism boot service protocol (`boot/loader.c` clears and flushes `app->magic` with `fence` + `fence.i` before sending `'H'`).
- **Clocks**: MMCME2_BASE with `vco_hz = 1200 MHz` (`source/platform/nexys_video/platform.toml`), synthesized at `cpu = 92.3076923076923 MHz` (`1200/13`) and `peripheral = 60 MHz` (`1200/20`). `practice/fmax.tcl` (`explore` strategy) sets the routed CPU clock to **91.431 MHz** (`CLKOUT0_DIVIDE_F = 13.125`). No timing exceptions are added inside the CPU or memory system (only `practice/fmax.tcl`'s existing `domain_*_release_reg[2]` rule).

## Why This Design
- **Symmetric 2× `apex_dual` vs 4× heterogeneous (`apex_het4` / `apex_het4b`)**: On identical RTL and base flags, `apex_dual2` beat `apex_het4` by +5.8% MT cycle geomean (`nw` 339,287 vs 414,193 ticks, −18.1%; `cilksort` 786,351 vs 721,589 ticks), lowered bus contention on ST workloads, cut LUTs from ~90.6k (67%) to **70.2k (52%)**, eliminated the lite FPU bottleneck for FP multithreaded workloads, and keeps a power-of-two hart count.
- **Timing closure & microarchitecture**: Key optimizations moving `apex_dual2` from 73.8 MHz (`v16e default`) to **91.431 MHz** include: speculative FQ writes removing `tag_ram -> fq_reg/CE`; adding `f2->f3` in `apex_fpu` with rebalanced right-shifter and pre-computed Stage 2/4a normal-path rounding (`sig_p1` and `sd2_norm_res`); pre-registering `irq_fire_ok` and local `soft_irq_q`/`timer_irq_q`/`external_irq_q`/`irq_local_pending_q` to cut cross-chip interrupt paths into `u_dcache`; shrinking EX forwarding from 7:1 to 5:1; splitting `minstret` into 32+32 halves with a registered carry bit; duplicating `fq_head_fp` and replacing `can_dual` with a 7-bit `!id0_needs_fp` opcode select; unconditional `f0` and `mem_br_target` register updates; unified ALU funnel shifter; and synthesizing at `cpu = 92.308 MHz` so Vivado optimizes inside `fmax.tcl`'s 5–20% overconstraint window.
- **Utilization (XC7A200T)**: 70,237 LUTs (**52.18%**), 26,607 FFs (**9.88%**), 124 BRAM tiles (**33.97%**), 26 DSPs (**3.51%**).
- **Post-route timing**: WNS **+0.084 ns** (0/81,959 failing), WHS **+0.001 ns** (0/81,792 failing), WPWS **+3.000 ns** (0/27,006 failing), 0 `no_clock`, 0 `constant_clock`, 0 `unconstrained_internal_endpoints`, 0 loops, **84,418/84,418** routable nets routed (0 errors).

## Compiler Flags
```
-O3 -funroll-all-loops -finline-functions -finline-limit=800 -fomit-frame-pointer -falign-functions=8 -falign-loops=8 -march=rv32imafd_zicsr_zifencei_zba_zbb_zbs_zicond -mabi=ilp32d
```
All flags are accepted by `practice/bench.py` (`check_flags`).

## Measured Practice Results (vs `ref4`, 4× Base @ 103.9 MHz)
Simulated with `practice/bench.py sim` at `target_clock_mhz = 120` (10 ns/tick), scaled to routed **91.431 MHz** (`t = ticks * 10 ns * 120 / 91.431`):

| Program | Type | `ref4` (ms) | `apex_dual2` ticks | `apex_dual2` (ms) | Speedup |
| --- | --- | ---: | ---: | ---: | ---: |
| `g723_enc` | ST | 8.457 | 133,046 | 1.746 | **4.843×** |
| `coremark` | ST | 56.281 | 1,869,559 | 24.537 | **2.294×** |
| `nettle-sha256` | ST | 135.336 | 1,554,494 | 20.402 | **6.633×** |
| `crc32` | ST | 122.040 | 2,559,502 | 33.593 | **3.633×** |
| `xgboost` | ST | 78.782 | 3,300,263 | 43.315 | **1.819×** |
| `pm` | ST | 3579.619 | 7,241,973 | 95.048 | **37.661×** |
| `cilksort` | MT | 9.797 | 795,868 | 10.445 | **0.938×** |
| `nw` | MT | 7.822 | 315,214 | 4.137 | **1.891×** |

- **Overall geomean: 3.665×** | **Single-threaded geomean: 5.135×** | **Multithreaded geomean: 1.332×**

## Verification & Known Limitations
- **`make check` / `make lint`**: Pass on `configs/apex_dual2.toml`.
- **`make sim configs/apex_dual2.toml`** (Job 197): PASS with 0 failures. Covers boot, UART/GPIO/SPI, timer/SW/ext interrupts, WFI, traps, `fence.i`, atomics, and 2-hart RVWMO tests. **Known limitation**: 8 litmus tests (`WRC`, `WRC_fence`, `IRIW`, `IRIW_fence`) are skipped because they require 3–4 harts and `apex_dual2` has 2 harts; 12 inventory warnings note that internal `apex_*` submodules are exercised through `core_tile_tb` rather than standalone per-submodule benches.
- **Practice programs** (Job 197): 8/8 match Spike CRCs with 0 failures under `submission/flags.txt`.
- **Random instruction tests** (Job 197): 400/400 `llvm-snippy` programs match Spike across both harts (200 seeds from 16 and 200 seeds from 2016, covering all mixes including `even`, `memory`, `floating`, `integer`, `ordinary`, and `branches`).
- **Unit differential tests**: `apex_fpu` vs `apex_fpu_lite` 11,600/11,600; `apex_alu` funnel shifter vs original 78,884/78,884.
- **Clean rebuild & timing check**: Verified via `practice/check.py` (clean patch apply from `start`, `software-target.json` match, `flags.txt`, `programs`, `random`, `prism`, and `vivado` bitstream match + timing/route checks).
