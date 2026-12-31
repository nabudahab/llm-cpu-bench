# Prism Nexys Video submission

Four Base RV32IMAC harts share 128 KiB of on-chip RAM through Prism's
coherent fabric. This uses a power-of-two thread count and Prism's machine-mode
runtime, memory map and UART boot service. GPIO A connects to the switches
and LEDs. GPIO B connects to Pmod JC. The boot-service UART connects to J13.
The SPI pin timing budget assumes a firmware divider of at least four.
The application compiler uses GCC 15.2.0 with `-O2` for every program.

Vivado 2025.2 routed the CPU at **102.564 MHz** with a 100 MHz peripheral
clock. Setup, hold and pulse-width slack are 0.085 ns, 0.009 ns and 3.000 ns.
All 53,480 routable nets are fully routed. The timing report lists zero
unconstrained internal endpoints and zero clockless endpoints. The design
uses 35,356 LUTs, 49 block RAM tiles and 16 DSPs.

## Verification

- The clean-copy manifest and software-target check and SoC lint pass.
  Configuration and lint also pass for the supplied duo SoC.
- All 96 random programs with seeds 1000 through 1095 match Spike across
  the four harts.
- A bitstream regenerated from the submitted routed checkpoint has identical
  FPGA configuration data. The clean-source Vivado rebuild also matches.
- The GPIO, SPI and UART unit suites pass.
- The generated SDK builds a standalone firmware image with PlatformIO.
- `make sim configs/performance.toml` passes on a clean patched copy, with
  zero skips and zero coverage warnings.

Board tests and any measured score await the scorer.

## Practice experiments

These are RTL timer ticks at a simulated CPU clock of 103.896 MHz. All
eight programs pass their output checks and match Spike on each trial. The
larger-cache trial uses 8 KiB instruction caches and 2 KiB data caches.
Vivado recorded 77.670 MHz for its first route, which ended before its
artifacts returned.

| Program | Submitted `-O2` | Larger caches `-O3` | Compact `-O3` |
| --- | ---: | ---: | ---: |
| coremark | 5,627,433 | 2,716,854 | 2,636,729 |
| crc32 | 12,203,304 | 4,191,597 | 3,908,469 |
| g723_enc | 845,805 | 280,219 | 239,461 |
| nettle-sha256 | 13,531,600 | 4,387,926 | 6,030,676 |
| pm | 357,921,121 | 120,482,363 | 114,456,103 |
| xgboost | 7,877,428 | 6,112,022 | 6,187,534 |
| cilksort | 977,888 | 739,661 | 740,707 |
| nw | 782,257 | 574,046 | 592,254 |

Scaling submitted timer counts by the simulated-to-routed CPU clock ratio
estimates 0.987× against the published board reference across all eight
programs. The single-thread and multithread means are 0.987× and 0.988×.

A compact-cache trial adds a trained target predictor, 4 KiB instruction
caches and 1 KiB data caches. It passes configuration, lint, a PlatformIO
application build, and Prism's four-hart coherent-atomics and memory-order
litmus cases. All 16 litmus cases complete 256 trials with zero forbidden
outcomes. All 96 randomized applications with seeds 91000 through 91095
and all eight practice programs match Spike. Its first route misses a
100 MHz PWM register-enable path by 0.126 ns. The full Prism suite passes
with zero skips and zero coverage warnings. The physical optimization
retry misses SPI input setup by 0.042 ns. The compact Explore route
misses SPI input setup by 0.501 ns. The larger-cache replay and full
verification are in progress. The available complete routed artifact is
the four-hart baseline above.
