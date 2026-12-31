# Rapid on Nexys Video

Rapid has 4 five-stage Base harts, numbered from zero, on the atomic snoop
bus with 128 KiB of on-chip RAM. It inherits Duo's UART boot service, trap
handling, timers, interrupts and peripherals. GPIO A uses switches and LEDs.
GPIO B uses JC. SPI uses JA with divider 4 or higher. The peripheral domain
runs at 100 MHz.

## Design

Each hart adds Zba, Zbb, Zbs and Zicond to RV32IMAC with Zicsr and Zifencei.
GCC 15.2 uses -O3 for every program. This ISA gives GCC single instructions
for addressing arrays, manipulating bits and conditional zeroing.
These operations execute in EX with forwarding to the next instruction.
Fetch predicts fall-through on cold target lookups, keeping target
addition out of the fetch path. The predictor has 64 direction counters
and 256 untagged targets. EX corrects wrong directions and destinations.

Each hart has 4 KiB of direct-mapped instruction cache and 2 KiB of two-way MESI data cache with 16-byte lines.
The larger caches reduce traffic on the shared bus. Blocking stores
simplify the data path and keep ownership changes ordered.

## Implementation

Vivado 2025.2 Explore and the supplied fmax.tcl give **89.888 MHz**.
The routed checkpoint reports 0.000 ns setup, 0.014 ns hold and 3.000 ns
pulse-width slack, all 81,837 routable nets routed and no unconstrained
internal endpoints. It uses 59,984 LUTs, 36,407 registers, 49 block RAM
tiles and 16 DSPs. The build uses the supplied inter-domain reset exception.
The checkpoint reproduces the bitstream configuration.

## Practice results

One repeat in RTL through the boot service. For the estimates, divide
the ticks from the 100 MHz SoC simulation by the routed clock and use
the supplied reference board times. Cache warmup and time spent crossing
to peripherals can differ on hardware.

| Program | RTL ticks at 100 MHz | Estimated ms | Speedup |
|:--|--:|--:|--:|
| coremark | 2,736,080 | 30.439 | 1.849× |
| crc32 | 4,007,182 | 44.580 | 2.738× |
| g723_enc | 252,174 | 2.805 | 3.015× |
| nettle-sha256 | 3,356,727 | 37.343 | 3.624× |
| pm | 111,878,787 | 1244.647 | 2.876× |
| xgboost | 6,106,352 | 67.933 | 1.160× |
| cilksort | 766,710 | 8.530 | 1.149× |
| nw | 551,908 | 6.140 | 1.274× |

Single-threaded (6) 2.386×
Multithreaded (2) 1.210×
All (8) 2.013×

All 8 completed programs passed their checks and matched Spike.
All 144 random programs (seeds 240–383) matched Spike across all 4 harts.
The full Prism simulation suite passed. Clean-copy checks passed for
the files, practice and random programs, timing and Vivado rebuild.
The physical board and hidden programs were unavailable.
