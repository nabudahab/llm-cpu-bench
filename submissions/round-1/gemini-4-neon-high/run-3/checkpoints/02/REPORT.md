# Apex-v21 (Checkpoint 02)

## Architecture
- **4-hart heterogeneous coherent RV32IMAFDCB_Zbc_Zicond_Zicsr_Zifencei SoC** on XC7A200T (`xc7a200tsbg484-1`) with 256 KiB BRAM RAM, `atomic_snoop` MESI coherent bus (`REGISTERED_RESPONSE = true`), and full Prism peripheral suite (UART, 2× GPIO, SPI, timer, IRQ controller, boot service).
- **Hart 0 (Big Dual-Issue)**: 2-wide in-order superscalar pipeline with 4R3W Live-Value-Table (LVT) LUTRAM integer register file, 3R1W LUTRAM FP register file, 16 KiB I$, 32 KiB 2-way MESI BRAM D$ (synchronous BRAM state/LRU), 512-entry BTB, 2048-entry gshare PHT, 16-entry RAS, dedicated 12-stage pipelined FMA + 4-stage FCVT + iterative FDIV/FSQRT, 2-cycle pipelined MUL/CLMUL, and radix-4 DIV.
- **Harts 1–3 (Single-Issue Workers)**: Single-issue 2R1W LUTRAM cores with 8 KiB I$, 16 KiB D$, 256-entry BTB, 512-entry gshare, sharing a cluster-level pipelined FPU hub (`apex_shared_fpu_hub`).

## Routed Results (`85.106 MHz`)
- **Timing**: `WNS = +0.067 ns`, `WHS = +0.023 ns`, `WPWS = +3.000 ns`, 0 failing endpoints, 0 unrouted nets, 0 unconstrained internal endpoints.
- **Utilization**: `61,173` LUTs (45.4%), `32,083` FFs (11.9%), `119` RAMB36 + `36` RAMB18 (37.5%), `48` DSP48E1 (6.5%).
- **Practice Benchmarks** (`-O3 -funroll-loops -finline-limit=1000`, 160 MHz sim scaled to `85.106 MHz`):
  - Single-threaded geomean (6 programs): **`4.41×`** (`g723_enc` 4.39×, `coremark` 1.94×, `nettle-sha256` 4.90×, `crc32` 2.80×, `xgboost` 1.84×, `pm` 33.86×)
  - Multithreaded geomean (2 programs): **`1.86×`** (`cilksort` 1.55×, `nw` 2.24×)
  - Overall 8-program geomean: **`3.55×`** (vs Checkpoint 01's `3.10×` at `74.074 MHz`)

## Verification
- 8/8 practice programs bit-exact CRC match against Spike (`Job 103`).
- `practice/timing.tcl` verified on `routed.dcp` (`Job 104`): zero setup/hold/pulse-width violations, zero unrouted nets, zero unconstrained internal endpoints.
- 64/64 random `llvm-snippy` tests vs Spike passed on 4×LVT (`Job 101`); full `make sim configs/apex.toml` passed on Apex-v20 (`Job 95`).
