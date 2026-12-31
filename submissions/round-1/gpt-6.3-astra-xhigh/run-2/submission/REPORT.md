# Rapid on Nexys Video

Rapid runs four five-stage, single-issue harts at **93.023 MHz**. All four run
`rv32imac_zba_zbb_zbs_zicond_zicsr_zifencei` with the ILP32 ABI. GCC 15.2.0
uses `-O3` for every program.

## Design choices

Base harts 0–3 share 128 KiB of block RAM over Prism's atomic snoop bus.
I kept Duo's UART boot service, traps and interrupts. A two-hart trial with
1 KiB data caches matched checkpoint 02's 89.888 MHz but lost time on both
parallel programs, so I kept four harts.

To reduce bus traffic, each hart has a 4 KiB direct-mapped instruction cache
and a 2 KiB two-way MESI data cache with 16-byte lines. Stores block until
the hart owns the line. Distributed RAM gives snoops and write-back separate
tag read ports.

A predictor with 64 two-bit counters and 256 untagged targets falls through
on a cold lookup, removing the target adder from fetch. EX corrects mispredictions.
GCC can use shift-add, rotates, bit operations and conditional zero directly.
Bit counts and min/max finish in MEM to shorten the forwarding path.
Immediate consumers of these results wait one cycle.

## Implementation and board use

`build.sh` synthesizes `configs/rapid_system.toml` targeting 111.111 MHz,
then runs Vivado 2025.2 with the supplied `fmax.tcl` netdelay strategy.
The final CPU period is 10.750 ns. Worst setup, hold and pulse-width slacks
are +0.029, +0.006 and +3.000 ns. All 68,730 routable nets are routed.
Vivado reports no missing clocks or unconstrained internal endpoints.
The build uses Prism's I/O and crossing constraints and the supplied
reset-release exception. No exception was added inside the CPU or memory.
Usage is 54,320 LUTs, 25,160 registers, 49 block RAM tiles and 16 DSPs.

Peripherals run at 100 MHz. USB-UART uses J13. GPIO A uses the switches and
LEDs, GPIO B uses JC, PWM uses JB and SPI uses JA. **Write SPI DIVIDER ≥ 4**
before the first transfer and keep it there. The return path is timed for
12.5 MHz SCK with 5 ns input delay. DIVIDER resets to 2.

## Practice measurements

I ran one repeat per program with `practice/bench.py sim` at the SoC default,
then with `target_clock_mhz = 93.023256`. Both use a 100 MHz timer. Speedups
compare reference board times with RTL times at the routed clock.

| Program | Ticks at 100 MHz CPU | ms at 93.023 MHz CPU | Speedup |
|:--|--:|--:|--:|
| coremark | 2,736,080 | 29.413 | 1.913× |
| crc32 | 4,007,182 | 43.077 | 2.833× |
| g723_enc | 252,174 | 2.711 | 3.120× |
| nettle-sha256 | 3,356,727 | 36.085 | 3.750× |
| pm | 111,878,787 | 1202.697 | 2.976× |
| xgboost | 6,106,352 | 65.643 | 1.200× |
| cilksort | 766,710 | 8.242 | 1.189× |
| nw | 552,522 | 5.940 | 1.317× |

Geometric means were **2.469×** single-threaded, **1.251×** multithreaded
and **2.083×** overall. All eight matched Spike at both clock settings.

## Verification

Manifest checks, lint and a PlatformIO SDK build passed. Directed Spike
tests exercise all 31 added instruction forms, every register shift count
and dependent operations at two memory latencies. All **192 random programs**
(seeds 1–48 and 800–943) matched Spike across all four harts.

All five `practice/check.py` steps passed on clean copies. Prism tested
the UART loader, peripherals, traps, interrupts, code visibility, atomics
and shared memory with zero skips and zero coverage warnings.
Both the rebuild and the routed checkpoint reproduced the submitted bitstream
configuration. I had no board or hidden programs. Hardware timing of the
workloads and the full 28-program score remain unmeasured.
