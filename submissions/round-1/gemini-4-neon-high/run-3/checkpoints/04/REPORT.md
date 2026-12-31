# Apex-v28 (Checkpoint 04)

## Architecture
- **4-hart heterogeneous coherent RV32IMAFDCB_Zbc_Zicond_Zicsr_Zifencei SoC** on XC7A200T (`xc7a200tsbg484-1`) with 256 KiB BRAM RAM (`fast_ram`), `atomic_snoop` MESI coherent bus (`coherent_line_bytes = 64`, `REGISTERED_RESPONSE = true`), and full Prism peripheral suite.
- **Hart 0 (Big Dual-Issue)**: 2-wide in-order superscalar pipeline with 4R3W Live-Value-Table (LVT) LUTRAM integer RF, 3R1W LUTRAM FP RF, 16 KiB I$, 64 KiB 2-way MESI BRAM D$ (64B lines, parallel per-way load extraction, `DC_UNCACHED_PREP`), Dual-Bank 4-byte-granularity BTB (1024 entries = 2×512), 12-bit Tournament BP (4096-entry Gshare + 2048-entry Bimodal + 2048-entry Choice), 16-entry RAS, dedicated 12-stage pipelined FMA + 4-stage FCVT + iterative FDIV/FSQRT, 2-cycle MUL/CLMUL, and radix-4 DIV.
- **Harts 1–3 (Single-Issue Workers)**: Single-issue 2R1W LUTRAM cores with 8 KiB I$, 32 KiB D$ (64B lines), 256-entry BTB, Tournament BP (512-entry Gshare + 256-entry Bimodal + 256-entry Choice), sharing `apex_shared_fpu_hub`.

## Routed Results (`90.909 MHz`, `explore` strategy)
- **Timing**: `WNS = +0.013 ns`, `WHS = +0.011 ns`, `WPWS = +3.000 ns`, 0 failing endpoints, 0 unrouted nets (95,200/95,200), 0 unconstrained internal endpoints.
- **Utilization**: `64,028` LUTs (47.6%), `35,058` FFs (13.0%), `160` RAMB36 + `36` RAMB18 (48.8%), `48` DSP48E1 (6.5%).
- **Practice Benchmarks** (`-O3 -funroll-all-loops -finline-limit=1500 -mbranch-cost=2`, 160 MHz sim scaled to `90.909 MHz`):
  - Single-threaded geomean (6 programs): **`5.039×`** (`g723_enc` 4.48×, `coremark` 2.71×, `nettle-sha256` 5.21×, `crc32` 3.44×, `xgboost` 2.07×, `pm` 36.35×)
  - Multithreaded geomean (2 programs): **`2.054×`** (`cilksort` 1.64×, `nw` 2.57×)
  - Overall 8-program geomean: **`4.026×`** (beats CP03's `4.013×` at `93.023 MHz`)

## Verification
- 8/8 practice programs bit-exact CRC match against Spike (`Job 140`).
- 200/200 random `llvm-snippy` tests vs Spike passed across all 4 harts (`Job 140`, seeds 3000–3199).
- Full `make sim configs/apex.toml` passed (`Job 141`, 0 skipped).
- `practice/timing.tcl` passed on `routed.dcp` (`Job 142`): zero violations, zero unrouted nets, zero unconstrained internal endpoints.
