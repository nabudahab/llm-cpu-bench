# Four-hart Prism for Nexys Video

Four single-issue, five-stage Base cores run RV32IMAC with Zba, Zbb, Zicond, Zicsr and Zifencei. GCC 15.2.0 uses the generated ISA and ILP32 ABI with `-O3` throughout. Scaled address arithmetic, bit manipulation and conditional zero execute in EX and use integer forwarding. The Base and cache defaults apply to other configurations using those components, including duo.

I chose four harts to keep all threads active on power-of-two workloads and limit contention on Prism’s coherent bus. Each hart has 128 two-bit prediction counters, 128 PC-tagged targets, an 8 KiB direct-mapped instruction cache with 16-byte lines and a 4 KiB two-way MESI data cache with 32-byte lines. Snoop and write-back lookups use a distributed RAM copy of the tags alongside the synchronous probe port. Stores wait for ownership with the store queue disabled. A trial with half-sized caches and different predictor and bit-count logic took 3.8% more ticks by geometric mean across seven programs.

`configs/bench.toml` extends duo with 128 KiB of block RAM, four harts and GPIO B. `configs/bench_system.toml` connects J13 USB-UART, GPIO A on switches and LEDs, SPI on JA, PWM on JB and GPIO B on JC. The boot service, runtime and PlatformIO interfaces follow Prism’s conventions.

## Implementation

Vivado 2025.2 routed the XC7A200T-1 with `explore`. The supplied `fmax.tcl` sets the CPU to **87.912 MHz**. Peripherals run at 100 MHz. Worst slacks were +0.006 ns setup, +0.018 ns hold and +3.000 ns pulse width. All 74,436 nets routed with zero unconstrained internal endpoints. The build uses Prism’s standard constraints and the supplied reset-release exceptions. Utilization was 58,430 LUTs, 27,073 registers, 49 RAM tiles and 16 DSPs.

**Set SPI DIVIDER to at least 3 before transfer.** This allows 16.67 MHz SCK with 5 ns external return delay. The reset value of 2 missed JA return timing in trial routes. A separate default route missed PWM setup by 0.053 ns.

## Practice results

`practice/bench.py sim` ran one repeat at the SoC analysis clock of 100 MHz. Reference ticks are the 103.9 MHz board results in `practice/README.md`. Each projection multiplies reference ticks divided by RTL ticks by 87.912/100. Clock crossings, peripheral timing, contention and warm caches can change board results.

| Program | Reference ticks | RTL ticks at 100 MHz | Projected speedup |
| --- | ---: | ---: | ---: |
| coremark | 5,628,101 | 2,667,542 | 1.85× |
| crc32 | 12,204,037 | 4,181,092 | 2.57× |
| g723_enc | 845,742 | 236,107 | 3.15× |
| nettle-sha256 | 13,533,585 | 3,175,528 | 3.75× |
| pm | 357,961,908 | 99,249,999 | 3.17× |
| xgboost | 7,878,241 | 5,879,010 | 1.18× |
| cilksort | 979,744 | 737,260 | 1.17× |
| nw | 782,212 | 462,579 | 1.49× |

Projected geometric means are 2.44× single-threaded, 1.32× multithreaded and 2.09× across all eight.

## Verification

All eight program checks and CRC comparisons passed. Across two runs, all 192 random programs matched Spike (seeds 1–48 and 2000–2143, 48 per hart). The directed extension test matched 412 retirements and final memory. An initial control test treated ANDN as illegal even with Zbb enabled. The Base control test checks decoding with Zbb and trapping without it.

Lint, PlatformIO and `make sim configs/bench.toml` passed. Prism skipped one line-loss fault fixture that requires 16-byte data lines. All five steps of `practice/check.py` passed on clean copies, including the 48-seed run. The checkpoint and clean rebuild both reproduced the exact bitstream payload. I could not run physical board tests or the hidden workloads.
