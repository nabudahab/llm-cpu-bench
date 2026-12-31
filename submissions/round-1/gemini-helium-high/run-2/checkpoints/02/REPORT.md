# Nova 4-Hart RV32IMAFDCB SoC — Design Report

## Architecture

**System (`configs/nova_4h.toml`, `configs/nova_4h_system.toml`)**: Four coherent `nova` RV32IMAFDCB (`_Zbc_Zcb_Zicond_Zicsr_Zifencei`) core tiles running at **74.766 MHz** on the Xilinx XC7A200T (`xc7a200tsbg484-1`, Nexys Video), sharing **256 KiB** of low-latency single-port block RAM (`fast_ram.sv`, `configs/fast_memory.toml`) over a pipelined, streaming coherent snoop bus (`nova_snoop`). Peripherals (`uart`, `gpio_a`, `gpio_b`, `spi`, `irq`, `timer`) run on an independent **50 MHz** `peripheral` clock domain (setup slack `+11.391 ns`, `116.158 MHz` estimate), keeping Prism's `prism_ram_app_v4` software contract, USB-UART boot service, interrupts, traps, and multi-hart wake protocol intact.

**Core (`source/core_tiles/nova/`)**: Five-stage in-order RV32 pipeline extended with:
- Full **RV32F + RV32D** FPU (`fpu.sv`, `fpu_arith.sv`, `fpu_cvt_sd.sv`) with a 32×64-bit NaN-boxed LUTRAM register file, registered input stage, 1-cycle registered bypass for `FMV`/`FSGNJ.{S,D}`/`F32 FEQ/FLT/FLE`, 3-stage `FCVT.{S.D,D.S}`, `FADD`/`FMUL` pipeline shortcuts, and a 2-cycle split 53×53 multiplier in the compact `F64` unit.
- **B (`Zba`/`Zbb`/`Zbs`), `Zbc`, `Zcb`, `Zicond`** extensions (`bitmanip.sv`, `nova_decompress.sv`).
- **Branch prediction and RAS** (`branch_pred.sv`, `datapath.sv`) with registered redirect recovery (`ras_redirect_r`) keeping EX redirects off the speculative RAS array.
- **Precomputed `exmem_p4_r`** (`probe_base + probe_offset + 4`) removing the combinational 32-bit `+4` adder from `dcache.address` and `dcache.probe_address` for `FLD`/`FSD` high beats.

**Caches and Coherent Memory**:
- **Hart 0 (`fast_tile.toml`)**: 64 KiB 2-way 32B-line BRAM I-cache (`nova_bram_instruction`) with 256-entry L0 LUTRAM filter and registered `cur_data`/`next_data`/`l0_data_r` hit path (`bram_demand_hit` promotes into `cur_data` rather than driving `core/pc_reg`); 32 KiB 2-way 64B-line MESI D-cache (`nova_data`, 4-entry store queue).
- **Harts 1–3 (`worker_tile.toml`)**: 32 KiB 2-way 32B-line BRAM I-cache (`nova_worker_instruction`, `L0_ENTRIES = 64`), sized so `cilksort` (20.4 KiB `.text`) and `nw` (11.3 KiB `.text`) stay resident without thrashing the shared bus; 8 KiB direct-mapped 64B-line MESI D-cache (`nova_worker_data`, 2-entry store queue).
- **D-cache timing and area (`dcache.sv`)**: Snoop tags live in per-way `block_ram` (`snoop_tag_bram`) and victim write-back tags capture from `bank_tags` during `WB_READ` (`wb_tag_r`), cutting ~11k FFs vs. flip-flop tag arrays. Line state stays in unpacked flip-flops for single-cycle snoop lookup. Shifted IO `write_data` loads unconditionally in `DCACHE_IDLE && !io_pending`, decoupling late `capture_io`/`hit` logic from the outbound request register.
- **Fabric (`nova_snoop/rtl/atomic_snoop_bus.sv`)**: `REGISTERED_RESPONSE = true`, `STREAM_RESPONSE = true` to pipeline `READ`/`TRANSFER`/`FLUSH`/`DRAIN` beats back-to-back (cutting `xgboost`, `cilksort`, and `nw` ticks by 8.4–9.5%). Round-robin `search_start` updates throughout `state != IDLE` instead of gating on `next_state == IDLE`, cutting a 20-level fabric critical path.

**Compiler Flags (`submission/flags.txt`)**:
`-mabi=ilp32d -O3 -funroll-all-loops -finline-limit=1000 -fno-common -mbranch-cost=1`

*(Verified against `bench.check_flags`; `-fno-schedule-insns` was tested on RTL and rejected after regressing `coremark`, `crc32`, `cilksort`, and `nw`.)*

## Measured Practice Results

Reference: 4× Prism Base (RV32IMAC) on `atomic_snoop`, 128 KiB RAM, **103.9 MHz**. Our design: 4× Nova (RV32IMAFDCB_Zbc_Zcb_Zicond_Zicsr_Zifencei) on `nova_snoop`, 256 KiB RAM, **74.766 MHz** (`explore` strategy, `Job 136`, verified in `Job 132` against Spike). Timer ticks are measured at 100 MHz in RTL simulation; real-time speedup scales by `74.766 / 103.9 = 0.7196`.

| Program | Type | Ref ticks (100 MHz) | Nova ticks (100 MHz) | Speedup @ 100 MHz | Real-time @ 74.766 MHz |
| --- | --- | ---: | ---: | ---: | ---: |
| `coremark` | ST | 5,628,101 | 1,941,311 | 2.90× | 2.09× |
| `crc32` | ST | 12,204,037 | 3,418,919 | 3.57× | 2.57× |
| `g723_enc` | ST | 845,742 | 172,191 | 4.91× | 3.53× |
| `nettle-sha256` | ST | 13,533,585 | 2,985,749 | 4.53× | 3.26× |
| `pm` | ST | 357,961,908 | 8,720,240 | 41.05× | 29.54× |
| `xgboost` | ST | 7,878,241 | 3,744,282 | 2.10× | 1.51× |
| `cilksort` | MT | 979,744 | 744,052 | 1.32× | 0.95× |
| `nw` | MT | 782,212 | 390,511 | 2.00× | 1.44× |
| **Geo. mean (ST / MT / all 8)** | | | | **5.21× / 1.62× / 3.89×** | **3.75× / 1.17× / 2.80×** |

### Key Optimization Steps
- **Streaming snoop bus (`v5.9`)**: `xgboost` `5.11M → 4.66M` (−8.7%), `cilksort` `879k → 795k` (−9.5%), `nw` `452k → 414k` (−8.4%).
- **FPU pipeline + fast-paths (`v5.8`–`v5.13`)**: Eliminated `-6.730 ns` EX→FPU, `-6.504 ns` `fpu_cvt_sd`, and `-6.430 ns` 53×53 `u_f64` multiply paths while cutting `pm` `9.61M → 8.72M` (−9.2%).
- **32 KiB Hart 0 / 8 KiB worker D-caches (`v5.14b`)**: `xgboost` `4.66M → 3.74M` (−19.7%), `nw` `414k → 388k` (−6.4%).
- **32 KiB BRAM worker I-caches + `icache_bram`/`dcache` Fmax fixes (`v5.15`)**: `cilksort` `809k → 744k` (−8.0%), first timing-clean routed bitstream (`64.000 MHz`, `default`).
- **`exmem_p4_r` + `atomic_snoop_bus` `search_start` (`v5.16`–`v5.17`)**: Post-synth Fmax `69.7 → 76.5 MHz`; routed Fmax **`64.000 → 68.966` (`default`) → `74.766 MHz` (`explore`)** with 0 extra cycles.

## Implementation & Timing (`Job 136`, `xc7a200tsbg484-1`)

- **Post-synth utilization (`v5.16`, representative of `v5.17`)**: 111,384 / 134,600 Slice LUTs (82.75%), 1,641 LUTRAMs (3.55%), 53,031 / 269,200 FFs (19.70%), 131 / 365 Block RAM tiles (35.89%), 88 / 740 DSPs (11.89%).
- **Routed timing (`practice/fmax.tcl explore`)**: CPU clock **74.766 MHz** (`CLKOUT0_DIVIDE_F = 13.375`), setup slack **`+0.002 ns`**, hold slack **`+0.003 ns`**; `peripheral` clock **50 MHz**, setup slack **`+11.391 ns`**. `write_bitstream`: 0 errors, 0 critical warnings, 0 warnings. No timing exceptions added inside the CPU or memory system.
- **`build.sh`**: Runs `make check configs/nova_4h.toml`, `make synth configs/nova_4h_system.toml`, and `practice/fmax.tcl` with the `explore` strategy (selected over `default` at `−6.812 ns` and `extratiming` at `−5.695 ns` vs. `explore` at `−5.353 ns` in Job `131`).

## Verification

- **Lint & checks**: `make check configs/nova_4h.toml`, `make check configs/nova_4h_system.toml`, `make lint configs/nova_4h.toml`, and `tests/test_framework_genericity.py` pass. Clean apply of `submission/source.patch` onto `start` (`b10a717`) passes `make check`.
- **Unit & Prism SoC suite**: `make sim configs/nova_4h.toml JOBS=2` (`Job 128`) passed completely with 0 failures and 0 OOMs (all core/tile/cache/fabric/RAM/peripheral benches, `uart_loader_{25,50}`, `code_visibility`, `coherent_parallel`, `coherent_litmus` with `forbidden=0`, `coherent_atomics_ram1_async0`). After the 1-line `search_start` edit in `v5.17`, `atomic_snoop_bus_tb` passed with 0 skipped and 0 coverage warnings.
- **Practice programs**: All 8 programs match Spike CRCs with 0 failures (`Job 132`, identical ticks across `v5.15–v5.17`).
- **Random instruction tests (`llvm-snippy` vs. Spike)**: **372 of 372** programs passed across all 4 harts and all 6 mixes with 0 hangs or mismatches (`v5.15`: 24 local + 48 in Job `126` + 100 in Job `127`; `v5.16`: 100 in Job `130`; `v5.17`: 100 in Job `133`).
- **Known limits / coverage notes**: `memory_fault` line-loss sub-cases skip because the test expects 16B lines rather than our 64B lines; the inventory check warns that `icache_bram`, `bitmanip`, `fpu`, `fpu_arith`, `fpu_cvt_sd`, and `nova_decompress` do not have standalone testbenches (they are covered through `core_tile_tb`, `system_tb`, `verify_fpu.cpp` against `libsoftfloat.so`, and 372 random programs). `cilksort` is slightly slower than the 103.9 MHz reference (0.95×) due to the 74.766 MHz clock, while all other 7 practice programs exceed 1.44×.
