# Prism on Nexys Video

Four RV32IMAC harts share 128 KiB of on-chip RAM on Prism’s atomic snooping fabric. The CPU uses the Prism boot service, memory map and PlatformIO runtime. The Nexys Video wiring uses the USB-UART at J13, GPIO A on the switches and LEDs, GPIO B on Pmod JC, and SPI and QSPI on Pmod JA.

Each hart has a direct-mapped 4 KiB instruction cache with 16-byte lines and a two-way 2 KiB data cache with 32-byte lines. The data cache queues two stores and skips groups of clean sets during cache maintenance. The 256-entry branch target buffer learns conditional branches, direct jumps and indirect jumps. The execute stage checks the target and direction. These changes reduce shared-bus refills, clean scan cycles and pipeline flushes.

`build.sh` uses `configs/bench.toml` and `configs/bench_system.toml`. The board manifest requests 111.11 MHz for CPU implementation and 83.33 MHz for peripherals. Vivado 2025.2 routed the CPU at 80.808 MHz. The peripheral clock gives SPI return paths enough setup margin with the board’s divider minimum of two. The worst SPI input setup slack is 0.226 ns. The boot service programs the UART for 115200 baud. The supplied clock search exempts reset release between clock domains.

## Verification

- Vivado reports worst setup, hold and pulse-width slack of 0.037 ns, 0.006 ns and 3.000 ns. All 67,542 routable nets are routed, and check_timing reports no unclocked registers or unconstrained internal endpoints. The bitstream exported from the checkpoint has the same configuration payload as the submission. The design uses 48,715 slice LUTs, 49 block RAM tiles and 16 DSPs. The tightest setup path crosses between the harts’ data caches during a coherence probe.
- The trained predictor unit bench and the self-modifying code retirement comparison passed on the core used by both cache variants. The code changes a JALR target and replaces the instruction with an ADDI. The fixture restores the original word before halt because the tile bench compares instruction cache lines with the loaded image.
- The standard files and Vivado rehearsal passed from a clean checkout of the starting commit and source patch. The builder reproduced the submitted configuration payload. Verilator lint and the PlatformIO SDK build also passed in the clean checkout.
- All 48 randomized RTL programs matched Spike across four harts. Half requested 6,000 instructions per seed. The board system reset simulation passed, with three fixture-specific cases skipped.
- The full Prism suite passed from the clean checkout. The line-loss fixture skipped the 32-byte data cache because it requires 16-byte lines. The suite reported zero coverage warnings.
- All eight practice RTL runs matched their Spike CRCs and reported zero workload failures. The board and hidden workloads are unavailable in this environment.

## Practice programs

GCC 15.2.0 compiled every program with `-O3` and the target’s `rv32imac_zicsr_zifencei` profile. The RTL simulation uses a 111.11 MHz CPU clock and a 100 MHz machine timer.

| Program | RTL timer ticks per repeat |
| --- | ---: |
| coremark | 2,422,685 |
| crc32 | 3,606,005 |
| g723_enc | 220,456 |
| nettle-sha256 | 5,559,719 |
| pm | 100,988,015 |
| xgboost | 5,654,440 |
| cilksort | 656,239 |
| nw | 463,067 |

Scaling the eight RTL measurements to 80.808 MHz and comparing with the published reference times gives a 1.71× geometric mean. The estimates are 1.94× for the six single-threaded programs and 1.15× for the two multithreaded programs. The speedup estimates use the same nominal simulation clock for each workload. These estimates use simulation. Board measurements are pending.
