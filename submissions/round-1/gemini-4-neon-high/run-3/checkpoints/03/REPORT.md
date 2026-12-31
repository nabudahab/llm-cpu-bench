# Apex-v23 (Checkpoint 03)

## Architecture
- **4-hart heterogeneous coherent RV32IMAFDCB_Zbc_Zicond_Zicsr_Zifencei SoC** on XC7A200T (`xc7a200tsbg484-1`) with 256 KiB BRAM RAM (`fast_ram` direct BRAM addressing), `atomic_snoop` MESI coherent bus (`REGISTERED_RESPONSE = true`), and full Prism peripheral suite.
- **Hart 0 (Big Dual-Issue)**: 2-wide in-order superscalar pipeline with 4R3W Live-Value-Table (LVT) LUTRAM integer register file, 3R1W LUTRAM FP register file, 16 KiB I$, 64 KiB 2-way MESI BRAM D$, 1024-entry BTB, 2048-entry gshare PHT, 16-entry RAS, dedicated 12-stage pipelined FMA + 4-stage FCVT + iterative FDIV/FSQRT, 2-cycle pipelined MUL/CLMUL, and radix-4 DIV with `DIV_PREP` + precomputed `3*divisor`.
- **Harts 1–3 (Single-Issue Workers)**: Single-issue 2R1W LUTRAM cores with 8 KiB I$, 32 KiB D$, 256-entry BTB, 512-entry gshare, sharing `apex_shared_fpu_hub`, with tile-local registered IRQ pending/cause (`apex_csr.sv`).

## Routed Results (`93.023 MHz`, `explore` strategy)
- **Timing**: `WNS = +0.085 ns`, `WHS = +0.019 ns`, `WPWS = +3.000 ns`, 0 failing endpoints, 0 unrouted nets, 0 unconstrained internal endpoints.
- **Utilization**: `61,226` LUTs (45.5%), `32,751` FFs (12.2%), `160` RAMB36 + `36` RAMB18 (48.8%), `48` DSP48E1 (6.5%).
- **Practice Benchmarks** (`-O3 -funroll-all-loops -finline-limit=1500 -mbranch-cost=2`, 160 MHz sim scaled to `93.023 MHz`):
  - Single-threaded geomean (6 programs): **`5.02×`** (`g723_enc` 4.42×, `coremark` 2.55×, `nettle-sha256` 5.33×, `crc32` 3.52×, `xgboost` 2.03×, `pm` 37.05×)
  - Multithreaded geomean (2 programs): **`2.06×`** (`cilksort` 1.65×, `nw` 2.56×)
  - Overall 8-program geomean: **`4.01×`** (vs CP02's `3.55×` at `85.106 MHz`, CP01's `3.10×` at `74.074 MHz`)

## Verification
- 8/8 practice programs bit-exact CRC match against Spike (`Job 112`).
- 64/64 random `llvm-snippy` tests vs Spike passed (`Job 112`, seed 2100).
- Full `make sim configs/apex.toml` passed (`Job 107`, 0 skipped) + 64/64 random tests (seed 2000).
- `practice/timing.tcl` passed on `routed.dcp` (`Job 113`): zero violations, zero unrouted nets, zero unconstrained internal endpoints.
