# Prism Throughput

This Nexys Video design targets `xc7a200tsbg484-1` and uses four five-stage
Base harts on Prism's `atomic_snoop` fabric. Each hart has a 4 KiB
direct-mapped instruction cache and a 4 KiB two-way MESI data cache, both
with 32-byte lines. The system has 128 KiB of on-chip RAM. It uses Prism's
boot service over the USB-UART on J13, GPIO A on the switches and LEDs,
GPIO B on JC, and SPI on JA.

The larger caches reduce repeated instruction and data refills. A 64-entry
branch history table and a 64-entry PC-tagged target buffer predict branches,
calls and register-relative jumps. EX checks a predicted register target against
the resolved address. Data-cache maintenance skips groups of clean sets while
completing each dirty writeback. Maintenance waits for queued stores. The
distributed tag RAM gives snoops and writeback addresses independent reads
alongside the tags packed with the core's data words.

The ISA is RV32IMAC with Zba, Zbb, Zicsr and Zifencei, using the `ilp32` ABI.
The single compiler flag is `-O3`. Zba provides scaled address arithmetic.
Zbb provides rotates, byte operations, counts and min/max using the normal
register forwarding path.

## Verification and measurements

Prism generated the software target and a PlatformIO SDK. PlatformIO built
the SDK application with GCC 15.2.0. All eight practice programs built with
`-O3`, returned zero failures in RTL simulation and matched Spike's CRC.
The practice runner measures one repeat at a simulated 100 MHz CPU and timer
clock. Reference board times come from `practice/README.md`.

| Practice program | Spike CRC | RTL timer ticks | Reference board ms |
| --- | --- | ---: | ---: |
| coremark | `d3fbe73e` | 2,701,661 | 56.28 |
| crc32 | `4fc6a62d` | 3,832,600 | 122.04 |
| g723_enc | `0b45eff3` | 244,462 | 8.46 |
| nettle-sha256 | `f2f33c80` | 3,401,761 | 135.34 |
| pm | `7c767962` | 117,933,044 | 3579.62 |
| xgboost | `135f0ee7` | 5,879,463 | 78.78 |
| cilksort (four harts) | `96a48994` | 700,469 | 9.80 |
| nw (four harts) | `e1f0e9cd` | 443,543 | 7.82 |

Scaling the simulated cycle counts to the 89.888 MHz routed CPU gives a
geometric-mean practice speedup estimate of 2.11× overall, 2.41× for the six
single-threaded runs and 1.41× for the two threaded runs. The board determines
the measured score.

The 76.923 MHz peripheral clock closes the board's SPI return timing with
the stock divider of two and the 5 ns external input budget. CPU frequency
is tuned after routing on the MMCM's fractional divider grid.
The routed CPU clock is 89.888 MHz and the peripheral clock is
76.923 MHz. Vivado 2025.2 reports setup slack of 0.050 ns,
hold slack of 0.007 ns and pulse-width slack of 3.0 ns.
The audited nets are fully routed. Exporting the submitted checkpoint
reproduced the bitstream configuration frames.
This bitstream was built in a clean checkout of `start` with `source.patch`.
The independent clean-checkout `practice/check.py --only files vivado`
rehearsal reproduced the submitted configuration frames in Vivado 2025.2.
The design uses 49,654 LUTs, 25,814 registers, 49 block RAM tiles and
16 DSP slices. Vivado reports zero unconstrained internal endpoints and
zero unclocked registers. Timing exceptions cover board I/O, reset and
clock-domain crossings. `practice/fmax.tcl` exempts the board reset-release
synchronizers on their paths to the other clock domain. CPU, cache and
fabric datapaths are timed.

All 68 random programs matched Spike across all four harts. The 48-program
`compute` run used `practice/random_test.py` with seeds 6100–6147 and all six
mixes. The local run covered 20 additional seeds across four mixes. Each test
requested 3,000 generated instructions.
`make sim configs/throughput.toml` passed, including both GPIOs, SPI, timer,
interrupts, WFI, traps, rewritten code, UART uploads at 25 and 50 MHz, and
coherence litmus and atomic tests with shared and separate tile clocks.
The line-loss fixture requires 16-byte lines and skipped this 32-byte cache.
The suite flagged the bit-manipulation unit for a dedicated bench. The added
bench passed all 183 checks on the standard Base and the final SoC, and the
final coverage inventory reported zero warnings. Directed tests also passed
31 predictor checks, 5,120 ALU comparisons, and the data-cache bench with
store-queue depths zero and four. The decoder test uses a reserved encoding
for its illegal-instruction check because Zbb assigns its old word to `andn`.
Physical board checks and hidden benchmarks require the scoring board.
