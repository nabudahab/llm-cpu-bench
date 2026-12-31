# Vortex: Four-Hart Dual-Issue RV32IMAFDB SoC for XC7A200T

## 1. Architecture and Design Rationale

Vortex replaces Prism's scalar Base core with a custom 4-hart, 2-wide in-order superscalar RV32 processor (`source/core_tiles/vortex/`, `configs/vortex.toml`, `configs/vortex_system.toml`) while preserving Prism's software contract (`prism_ram_app_v4`, UART boot loader, PlatformIO SDK, memory map, interrupts, traps, and RVWMO coherence).

- **ISA (`rv32imafdb_zicsr_zifencei_zbc_zicond`, ABI `ilp32d`)**: Hardware single/double-precision IEEE-754 floating-point (`F`/`D`) accelerates FP workloads by >40x vs soft-float; bit-manipulation (`Zba`/`Zbb`/`Zbs`) and carryless multiply (`Zbc`) accelerate hashing, CRC, and bit-level C code; conditional-zero (`Zicond`) enables branchless code via `-mmovcc -mbranch-cost=4`. Omitting `C` (16-bit compressed instructions) keeps every instruction 32-bit aligned, enabling a clean 64-bit aligned 2-wide fetch with zero cross-parcel alignment logic.
- **2-Wide Superscalar Core (`vortex_core.sv`)**:
  - `F0 -> F1 (64-bit I$) -> F2 (Dual Decode) -> 8-entry Even/Odd banked LUTRAM Fetch Queue -> D (Dual Issue + 4R3W LVT Int RF + 3R2W LVT FP RF) -> E1 (Dual ALU + Branch + AGU + Mul0 + Div/FPU issue) -> E2 (64-bit D$ + Mul1 + Branch Resolution + Trap) -> WB`.
  - Branch prediction (`vortex_bpred.sv`): 256-entry BTB, 512-entry Gshare BHT, and an 8-entry LUTRAM RAS with 1-cycle staged speculative push (0-cycle predicted-taken bubble, 5-cycle mispredict penalty).
  - Execution units: Dual single-cycle RV32I+Zba+Zbb+Zbs+Zicond ALUs (`vortex_alu.sv`) with direct parallel shifters; 2-cycle pipelined DSP48E1 `vortex_mul` (`17x17` `PREG=1` partial products + 1-LUT 3:2 CSA + pipelined `Zbc` carryless multiply); non-blocking Radix-4 `vortex_div` with leading-zero pair skip; fully pipelined IEEE-754 F+D `vortex_fpu` (9x DSP48E1 `PREG=1` FMA, 2-way 54-bit carry-select adder, registered LZC, Radix-4 FDIV/FSQRT, 2-stage shared rounder with parallel 26+27-bit increment).
  - Timing-closure architecture: Pure-FF `fq_iss` issue metadata shadow bypassing FQ LUTRAM, pre-computed E1 integer bypass selectors, early-clearing `fp_sb` eliminating E1 FP bypass, pre-muxed `use_pc`/`use_imm` in D, E2 pure-FF branch mispredict/misalignment resolution, and pre-decoded scoreboard/FQ stall muxes.
- **Memory System and Coherence**:
  - Per-hart 32 KiB 2-way 64-bit I-cache (`vortex_icache.sv`) and 64 KiB 2-way 64-bit coherent MESI D-cache (`vortex_dcache.sv`) with registered snoop receiver, 1.0-IPC back-to-back store/load hits, and 64-group dirty-set tracking for fast `FENCE.I` cleaning.
  - Shared 128 KiB RAM and 8 KiB boot ROM connected through Prism's `atomic_snoop` fabric (`CLEAN_LINE_SOURCE = "FROM_PEER"`, `REGISTERED_REQUEST = true`, `REGISTERED_RESPONSE = true`, dead IDLE `arbitration_beat` preload removed to break the arbitration-to-`request_r` critical path).
  - Memory-only `FENCE` instructions (no I/O bits in `pred`/`succ`) retire in 1 cycle without flushing dirty D-cache lines, because Vortex's in-order blocking coherent MESI LSU already guarantees RVWMO ordering; I/O fences (`fence iorw, iorw`) and `FENCE.I` clean dirty lines as required.
- **Boot Service & Board Integration**: `boot/start.S` enables `mstatus.FS = Initial` and clears `fcsr`; `boot/trap_entry.S` conditionally saves/restores the 20 caller-saved FP registers and `fcsr` when `mstatus.FS != 0`. Peripheral clock is 100 MHz (`board_clk`) with SPI `min_divider = 4` (`configs/vortex_system.toml`, `source/platform/nexys_video/platform.toml`) for clean I/O timing.

## 2. Implementation Results (XC7A200T, Vivado 2025.2)

- **Achieved CPU Clock**: **96.386 MHz** (`CLKOUT0_DIVIDE_F = 10.375`, `netdelay` strategy from 125 MHz synth target).
- **Timing Summary**: WNS `+0.048 ns` (0 failing / 128,911 endpoints), WHS `+0.004 ns` (0 failing / 128,743 endpoints), WPWS `+3.000 ns` (0 failing / 38,509 endpoints); 0 unconstrained clocks/endpoints, 0 loops, 0 unrouted nets. No CPU/memory timing exceptions added.
- **Resource Utilization**: 85,945 Slice LUTs (63.9%), 29,399 Slice Registers (10.9%), 162 BRAM36 tiles (44.4%), 52 DSP48E1 slices (7.0%).
- **Compiler Flags (`flags.txt`)**: `-O3 -funroll-loops -fpeel-loops -fomit-frame-pointer -finline-limit=2000 -fgcse-sm -fgcse-las -fsplit-loops -mmovcc -mbranch-cost=4 -fipa-pta`

### Practice Program Results (vs Reference: 4 Base RV32IMAC harts @ 103.9 MHz, `-O2`)

RTL simulation ticks (`bench.py sim`) are measured at `target_clock_mhz = 150` (100 MHz timer) and scaled to the routed 96.386 MHz board clock (`projected = sim_ticks * 150 / 96.386`):

| Program | Reference Ticks | Sim Ticks (150 MHz) | Projected Board Ticks (96.386 MHz) | Speedup |
| --- | ---: | ---: | ---: | ---: |
| `coremark` (ST) | 5,628,101 | 1,205,188 | 1,875,574 | **3.00x** |
| `crc32` (ST) | 12,204,037 | 1,758,140 | 2,736,105 | **4.46x** |
| `g723_enc` (ST) | 845,742 | 103,844 | 161,607 | **5.23x** |
| `nettle-sha256` (ST) | 13,533,585 | 1,321,785 | 2,057,028 | **6.58x** |
| `pm` (ST) | 357,961,908 | 5,083,358 | 7,910,976 | **45.25x** |
| `xgboost` (ST) | 7,878,241 | 2,342,039 | 3,644,798 | **2.16x** |
| `cilksort` (MT, 4h) | 979,744 | 336,823 | 524,181 | **1.87x** |
| `nw` (MT, 4h) | 782,212 | 245,170 | 381,546 | **2.05x** |

**Geometric Mean Speedups**: Single-threaded (6): **5.97x** | Multithreaded (2): **1.96x** | All 8 practice: **4.52x** | 20 ST / 8 MT weighted: **4.34x**.

## 3. Verification and Known Limitations

- **Prism Full Suite**: `make check configs/vortex_system.toml`, `make lint configs/vortex.toml` (0 warnings), `tests/test_framework_genericity.py` (OK), and `make sim configs/vortex.toml` (PASS, 0 skipped — including `atomic_snoop_bus_tb`, `coherent_litmus`, `coherent_atomics`, `coherent_parallel`, `code_visibility`, `multihart_memory`, `uart_loader_25/50`, `peripheral_gpio/spi`, `soc_peripherals_tb`).
- **Practice & Random Instruction Verification**: All 8 practice programs match Spike CRCs identically with `flags.txt`; 200/200 `random_test.py` programs across all 4 harts and all 205 ISA instructions match Spike; standalone IEEE-754 FPU testbench passes 31,792/31,792 tests (0 errors).
- **Board-Contract & PlatformIO Selftest**: Built with `make sdk` + `pio run` and verified in RTL simulation covering UART, `gpio_a`, `gpio_b`, SPI + external IRQ claim/complete, `mcycle`/`minstret`/`mtime`, `csrrw` same-register hazard, 7 synchronous traps (ECALL, EBREAK, illegal, load/store misaligned, misaligned `jalr`, load access fault), timer/software IRQs with `wfi` and FP context save/restore, self-modifying code (`fence.i`), and 4-hart MSIP wake/atomics/message passing.
- **Submission Rehearsal**: Full `practice/check.py` (files, programs, random, prism, and Vivado timing + byte-for-byte `build.sh` bitstream reproduction) run on a clean `start` checkout with `source.patch`.
- **Known Limitations**: Vortex omits the `C` extension (requiring 32-bit aligned code, reflected in `software-target.json`) and does not publish Prism's scalar retirement stream (`retirement_stream = false`).
